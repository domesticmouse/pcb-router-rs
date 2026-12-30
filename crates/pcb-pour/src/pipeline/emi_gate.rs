//! Shared pipeline error mapping, observer locked-copper diff emission, and Stage 3b EMI
//! connectivity non-regression gate with bounded suspect-via `ddmin` bisection.

use pcb_core::observe::{
    TrackMultiKey, ViaMultiKey, check_cancelled, emit_event, track_multi_key, via_multi_key,
    wants_events,
};
use pcb_core::{
    Board, LayerId, NetId, Nm, Rect, RouteError, RouteEvent, RouteObserver, RoutePhase, Track, Via,
};
use rustc_hash::{FxHashMap, FxHashSet};

use crate::PourError;
use crate::emi::{EmiStitchOutcome, TaggedEmiVia};
use crate::filler::{PourContext, PourState};
use crate::geom::{CIRCLE_SIDES, ceil_half_i64, circumscribed_radius};
use crate::recovery::missing_pad_connections;

/// Maximum additional `refill_for_changes` evaluations during Stage 3b suspect-via bisection.
pub(super) const MAX_EMI_BISECT_REFILLS: usize = 8;

pub(crate) fn pour_err_to_route_err(err: PourError) -> RouteError {
    RouteError::RoutingFailed(format!("pour failed: {err}"))
}

/// Multiset of immutable copper already emitted via [`RouteEvent::LockedCopperAdded`] so
/// Tier 1–3 per-net diffs never double-count locked copper.
#[derive(Default)]
pub(super) struct EmittedLockedCopper {
    tracks: FxHashMap<TrackMultiKey, usize>,
    vias: FxHashMap<ViaMultiKey, usize>,
}

impl EmittedLockedCopper {
    pub(super) fn record(&mut self, tracks: &[Track], vias: &[Via]) {
        for tr in tracks {
            *self.tracks.entry(track_multi_key(tr)).or_insert(0) += 1;
        }
        for v in vias {
            *self.vias.entry(via_multi_key(v)).or_insert(0) += 1;
        }
    }

    pub(super) fn non_locked_by_net(
        &self,
        tracks: &[Track],
        vias: &[Via],
    ) -> FxHashMap<NetId, (Vec<Track>, Vec<Via>)> {
        let mut rem_tracks = self.tracks.clone();
        let mut rem_vias = self.vias.clone();
        let mut by_net: FxHashMap<NetId, (Vec<Track>, Vec<Via>)> = FxHashMap::default();
        for tr in tracks {
            let key = track_multi_key(tr);
            if let Some(cnt) = rem_tracks.get_mut(&key)
                && *cnt > 0
            {
                *cnt -= 1;
                continue;
            }
            by_net.entry(tr.net).or_default().0.push(tr.clone());
        }
        for v in vias {
            let key = via_multi_key(v);
            if let Some(cnt) = rem_vias.get_mut(&key)
                && *cnt > 0
            {
                *cnt -= 1;
                continue;
            }
            by_net.entry(v.net).or_default().1.push(v.clone());
        }
        by_net
    }
}

pub(super) fn emit_non_locked_net_diffs(
    observer: &mut Option<&mut (dyn RouteObserver + '_)>,
    before: &FxHashMap<NetId, (Vec<Track>, Vec<Via>)>,
    after: &FxHashMap<NetId, (Vec<Track>, Vec<Via>)>,
) -> Result<(), RouteError> {
    let mut nets: Vec<NetId> = before
        .keys()
        .chain(after.keys())
        .copied()
        .collect::<FxHashSet<_>>()
        .into_iter()
        .collect();
    nets.sort_unstable();

    let empty = (Vec::new(), Vec::new());
    for net in nets {
        let prev = before.get(&net).unwrap_or(&empty);
        let cur = after.get(&net).unwrap_or(&empty);
        if prev != cur {
            if cur.0.is_empty() && cur.1.is_empty() {
                emit_event(observer, RouteEvent::NetRippedUp { net })?;
            } else {
                emit_event(
                    observer,
                    RouteEvent::NetRouted {
                        net,
                        tracks: cur.0.clone(),
                        vias: cur.1.clone(),
                    },
                )?;
            }
        }
    }
    Ok(())
}

/// Partition newly placed EMI vias into `(innocent, suspects)` where a suspect is foreign to
/// at least one net in `regressed_nets` and its circumscribed **Anti-Pad** bounding box
/// intersects that net's pre-Stage-3b pour/zone on a dirty layer spanned by the via.
pub(super) fn partition_emi_suspects(
    board: &Board,
    ctx: &PourContext,
    baseline_state: &PourState,
    placed: &[TaggedEmiVia],
    batch_dirty: &[bool],
    regressed_nets: &[NetId],
) -> (Vec<TaggedEmiVia>, Vec<TaggedEmiVia>) {
    let dirty_layers: FxHashSet<LayerId> = board
        .layers
        .iter()
        .enumerate()
        .filter(|&(li, _)| batch_dirty.get(li).copied().unwrap_or(false))
        .map(|(_, l)| l.id)
        .collect();
    let regressed_set: FxHashSet<NetId> = regressed_nets.iter().copied().collect();

    let mut zone_clr_by_net_layer: FxHashMap<(NetId, LayerId), i64> = FxHashMap::default();
    for zo in &board.zones {
        zone_clr_by_net_layer
            .entry((zo.net, zo.layer))
            .and_modify(|c| *c = (*c).max(zo.clearance.0.max(0)))
            .or_insert(zo.clearance.0.max(0));
    }

    let mut regressed_records: Vec<(NetId, LayerId, Rect, i64)> = Vec::new();
    let mut covered_net_layers: FxHashSet<(NetId, LayerId)> = FxHashSet::default();
    for fz in &baseline_state.result.zones {
        if !regressed_set.contains(&fz.net) || !dirty_layers.contains(&fz.layer) {
            continue;
        }
        let clr = zone_clr_by_net_layer
            .get(&(fz.net, fz.layer))
            .copied()
            .unwrap_or_else(|| fz.clearance.map_or(0, |c| c.0.max(0)));
        for poly in &fz.polygons {
            if let Some(bb) = poly.bbox() {
                regressed_records.push((fz.net, fz.layer, bb, clr));
                covered_net_layers.insert((fz.net, fz.layer));
            }
        }
    }
    // Fallback to declared ZoneOutline bboxes if a regressed net had no pre-Stage-3b polygons on a dirty layer.
    for zo in &board.zones {
        if regressed_set.contains(&zo.net)
            && dirty_layers.contains(&zo.layer)
            && !covered_net_layers.contains(&(zo.net, zo.layer))
            && let Some(bb) = zo.outline.bbox()
        {
            let clr = zone_clr_by_net_layer
                .get(&(zo.net, zo.layer))
                .copied()
                .unwrap_or(zo.clearance.0.max(0));
            regressed_records.push((zo.net, zo.layer, bb, clr));
        }
    }

    let mut innocent = Vec::new();
    let mut suspects = Vec::new();
    for tv in placed {
        let via_copper_r = ceil_half_i64(tv.via.diameter.max(tv.via.drill).0.max(0));
        let is_suspect = regressed_records
            .iter()
            .any(|&(rn, layer, poly_bb, zone_clr)| {
                if tv.via.net == rn || !tv.via.spans_layer(layer) {
                    return false;
                }
                let eff_clr = ctx
                    .legality
                    .net_clearances()
                    .effective_clearance(Some(rn), Some(tv.via.net))
                    .0
                    .max(zone_clr);
                let antipad_r =
                    circumscribed_radius(via_copper_r.saturating_add(eff_clr), CIRCLE_SIDES);
                let antipad_bb = Rect::new(tv.via.position, tv.via.position).expand(Nm(antipad_r));
                antipad_bb.intersects(poly_bb)
            });
        if is_suspect {
            suspects.push(tv.clone());
        } else {
            innocent.push(tv.clone());
        }
    }
    (innocent, suspects)
}

struct EmiEvalResult {
    vias: Vec<Via>,
    state: PourState,
    regressed_nets: Vec<NetId>,
    dirty_layers: Vec<bool>,
}

#[expect(clippy::too_many_arguments)]
fn evaluate_emi_subset(
    board: &Board,
    ctx: &PourContext,
    base_state: &PourState,
    tracks: &[Track],
    base_vias: &[Via],
    subset: &[TaggedEmiVia],
    before_missing: &[(NetId, usize)],
    fill_calls: &mut u32,
    observer: &Option<&mut (dyn RouteObserver + '_)>,
) -> Result<EmiEvalResult, RouteError> {
    check_cancelled(observer)?;
    let mut cand_vias = Vec::with_capacity(base_vias.len() + subset.len());
    cand_vias.extend_from_slice(base_vias);
    cand_vias.extend(subset.iter().map(|t| t.via.clone()));
    let dirty_layers = ctx.dirty_layers_for_copper(board, &[], &cand_vias[base_vias.len()..]);
    let (cand_state, did_fill) = ctx
        .refill_for_changes(board, base_state, &dirty_layers, tracks, &cand_vias)
        .map_err(pour_err_to_route_err)?;
    if did_fill {
        *fill_calls += 1;
    }
    let regressed_nets: Vec<NetId> = before_missing
        .iter()
        .filter_map(|&(n, prev)| {
            (missing_pad_connections(board, n, tracks, &cand_vias, &cand_state.result) > prev)
                .then_some(n)
        })
        .collect();
    Ok(EmiEvalResult {
        vias: cand_vias,
        state: cand_state,
        regressed_nets,
        dirty_layers,
    })
}

/// Gate newly placed Stage 3b EMI vias against per-net `missing_pad_connections` across all
/// poured nets (`ordered_poured`), running bounded suspect-via `ddmin` bisection (capped at
/// [`MAX_EMI_BISECT_REFILLS`]) on regression and deferring `LockedCopperAdded` / `PoursUpdated`
/// emission until after the verified subset is committed.
#[expect(clippy::too_many_arguments)]
pub(super) fn gate_and_commit_emi_vias(
    board: &Board,
    ctx: &PourContext,
    ordered_poured: &[NetId],
    tracks: &[Track],
    vias: &mut Vec<Via>,
    state: &mut PourState,
    placed_tagged: Vec<TaggedEmiVia>,
    fill_calls: &mut u32,
    mut emitted_locked: Option<&mut EmittedLockedCopper>,
    observer: &mut Option<&mut (dyn RouteObserver + '_)>,
) -> Result<EmiStitchOutcome, RouteError> {
    if placed_tagged.is_empty() {
        return Ok(EmiStitchOutcome::default());
    }

    let before_missing: Vec<(NetId, usize)> = ordered_poured
        .iter()
        .map(|&n| {
            (
                n,
                missing_pad_connections(board, n, tracks, vias, &state.result),
            )
        })
        .collect();

    // Fast path: evaluate the full Stage 3b batch first.
    let batch = evaluate_emi_subset(
        board,
        ctx,
        state,
        tracks,
        vias,
        &placed_tagged,
        &before_missing,
        fill_calls,
        observer,
    )?;

    let committed: Option<(Vec<TaggedEmiVia>, Vec<Via>, PourState)> =
        if batch.regressed_nets.is_empty() {
            Some((placed_tagged, batch.vias, batch.state))
        } else {
            let batch_regressed = batch.regressed_nets;
            let batch_dirty = batch.dirty_layers;
            drop(batch.vias);
            drop(batch.state);

            let (mut innocent, mut suspects) = partition_emi_suspects(
                board,
                ctx,
                state,
                &placed_tagged,
                &batch_dirty,
                &batch_regressed,
            );
            if suspects.is_empty() {
                innocent.clear();
                suspects = placed_tagged.clone();
            }

            let mut bisect_refills_left = MAX_EMI_BISECT_REFILLS;
            let mut best_verified: Option<(Vec<TaggedEmiVia>, Vec<Via>, PourState)> = None;
            let mut kept: Vec<TaggedEmiVia> = Vec::new();

            // Verify `innocent` alone when non-empty; fall back to all placed vias if it still regresses.
            if !innocent.is_empty() {
                bisect_refills_left -= 1;
                let inn = evaluate_emi_subset(
                    board,
                    ctx,
                    state,
                    tracks,
                    vias,
                    &innocent,
                    &before_missing,
                    fill_calls,
                    observer,
                )?;
                if inn.regressed_nets.is_empty() {
                    kept = innocent;
                    best_verified = Some((kept.clone(), inn.vias, inn.state));
                } else {
                    suspects = placed_tagged;
                }
            }

            // Bounded ddmin binary bisection over `suspects` on top of verified-clean `kept`.
            let mut work: Vec<(Vec<TaggedEmiVia>, bool)> = vec![(suspects, true)];
            while let Some((chunk, known_failing)) = work.pop() {
                if chunk.is_empty() {
                    continue;
                }
                if known_failing {
                    if chunk.len() == 1 {
                        continue;
                    }
                    if bisect_refills_left == 0 {
                        break;
                    }
                    let mid = chunk.len() / 2;
                    let mut left = chunk;
                    let right = left.split_off(mid);

                    let mut trial = kept.clone();
                    trial.extend(left.iter().cloned());
                    bisect_refills_left -= 1;
                    let eval = evaluate_emi_subset(
                        board,
                        ctx,
                        state,
                        tracks,
                        vias,
                        &trial,
                        &before_missing,
                        fill_calls,
                        observer,
                    )?;
                    if eval.regressed_nets.is_empty() {
                        kept = trial;
                        best_verified = Some((kept.clone(), eval.vias, eval.state));
                        work.push((right, true));
                    } else {
                        work.push((right, false));
                        work.push((left, true));
                    }
                } else {
                    if bisect_refills_left == 0 {
                        break;
                    }
                    let mut trial = kept.clone();
                    trial.extend(chunk.iter().cloned());
                    bisect_refills_left -= 1;
                    let eval = evaluate_emi_subset(
                        board,
                        ctx,
                        state,
                        tracks,
                        vias,
                        &trial,
                        &before_missing,
                        fill_calls,
                        observer,
                    )?;
                    if eval.regressed_nets.is_empty() {
                        kept = trial;
                        best_verified = Some((kept.clone(), eval.vias, eval.state));
                    } else {
                        work.push((chunk, true));
                    }
                }
            }

            best_verified
        };

    let Some((kept_tagged, kept_vias, kept_state)) = committed else {
        return Ok(EmiStitchOutcome::default());
    };
    if kept_tagged.is_empty() {
        return Ok(EmiStitchOutcome::default());
    }

    *vias = kept_vias;
    *state = kept_state;
    if wants_events(observer) {
        let added_vias: Vec<Via> = kept_tagged.iter().map(|t| t.via.clone()).collect();
        if let Some(ref mut emitted) = emitted_locked {
            emitted.record(&[], &added_vias);
        }
        emit_event(
            observer,
            RouteEvent::PhaseStarted {
                phase: RoutePhase::PourStitch,
            },
        )?;
        emit_event(
            observer,
            RouteEvent::LockedCopperAdded {
                tracks: Vec::new(),
                vias: added_vias,
            },
        )?;
        emit_event(
            observer,
            RouteEvent::PoursUpdated {
                zones: state.result.zones.clone(),
            },
        )?;
    }

    Ok(EmiStitchOutcome::from_tagged(&kept_tagged))
}
