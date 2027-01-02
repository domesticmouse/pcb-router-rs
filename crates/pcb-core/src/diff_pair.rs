//! Shared zero-dependency Tier-0 **Differential Pair** geometry kernel (ADR 0025, ADR 0026, ADR 0027).
//!
//! Provides one exact geometric contract shared across `pcb-router-grid`, `pcb-router-shape`,
//! `pcb-drc`, and `pcb-tune`:
//!
//! - [`DiffPairCorridor`] & [`dynamic_gather_distance`]: exact integer `Nm` virtual-supertrace
//!   corridor and **Matched Via Pair** dimensions.
//! - [`expand_centerline_to_pair`] & [`verify_expanded_pair_legality`]: exact integer octilinear
//!   dual-track expansion with sub-$2h\tan(22.5^\circ)$ zig-zag simplification, inner-corner
//!   trimming, hairpin `SelfIntersection` detection, symmetric $\pm 45^\circ$ **Matched Via Pair**
//!   synthesis, and post-expansion `pcb_core::legality` verification.
//! - [`decompose_diff_pair_pads`]: deterministic intra-footprint pairing, co-located/interleaved
//!   collapse, cross-footprint pairing, coupled-cluster MST, and single-ended tail classification.
//! - [`match_coupled_runs`] & [`active_coupled_gap_bounds`]: pure same-layer parallel coupled-run
//!   matching with line-of-sight obstacle checking, mutual-nearest interval coalescing, and exact
//!   virtual centerline reconstruction.

mod cluster;
mod coupling;
mod expand;

#[cfg(test)]
mod tests;

pub use cluster::{
    CoupledPadCluster, DiffPairPadDecomposition, INTRA_FOOTPRINT_COLLAPSE_DIST,
    MAX_PAIR_PAD_SEPARATION, decompose_diff_pair_pads,
};
pub use coupling::{
    CoupledGapBounds, CoupledPairAnalysis, CoupledRun, DRC_GAP_EPSILON_NM, MIN_COUPLED_OVERLAP_NM,
    PARALLEL_COS_THRESHOLD, TARGET_ONLY_GAP_TOL_MIN_NM, active_coupled_gap_bounds,
    match_coupled_runs, target_only_gap_tolerance,
};
pub use expand::{
    CenterlineRun, ExpandError, ExpandedDiffPair, PairPolarity, expand_centerline_to_pair,
};

use crate::board::{Board, DiffPair};
use crate::distance::{point_to_board_margin_nm, segment_to_board_margin_nm};
use crate::geom::Point;
use crate::ids::{LayerId, NetId};
use crate::legality::{
    LegalityMargin, NetClearanceIndex, check_board_edge_margin, check_track_copper_graphic,
    check_track_keepout, check_track_pad, check_track_track, check_track_via,
    check_via_copper_graphic, check_via_keepout, check_via_pad, check_via_via,
};
use crate::solution::{Track, Via};
use crate::units::Nm;

/// Default hard cap on dynamic gather distance (`6.0 mm`, ADR 0026).
pub const MAX_GATHER_DISTANCE: Nm = Nm::from_um(6_000);

/// Exact integer virtual-supertrace corridor and **Matched Via Pair** dimensions derived from
/// a [`DiffPair`] and board design rules (ADR 0026).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct DiffPairCorridor {
    /// Coupled trace width `w` for each leg.
    pub trace_width: Nm,
    /// Target **Coupled Gap** `g` between the positive and negative legs.
    pub coupled_gap: Nm,
    /// Centerline-to-centerline coupled pitch `w + g`.
    pub pitch: Nm,
    /// Virtual supertrace width `2 * w + g`.
    pub supertrace_width: Nm,
    /// Individual via outer copper diameter `d_via`.
    pub via_diameter: Nm,
    /// Individual via drill diameter `d_drill`.
    pub via_drill: Nm,
    /// Required center-to-center pitch between **Matched Via Pair** barrels:
    /// `max(d_via + g_via, d_drill + c_h2h, d_via + c_intra)`.
    pub via_pitch: Nm,
    /// Virtual supertrace via outer diameter `via_pitch + d_via`.
    pub supertrace_via_diameter: Nm,
    /// Virtual supertrace via drill diameter `via_pitch + d_drill`.
    pub supertrace_via_drill: Nm,
}

impl DiffPairCorridor {
    /// Compute exact corridor dimensions from explicit design parameters.
    #[inline]
    #[must_use]
    pub fn new(
        trace_width: Nm,
        coupled_gap: Nm,
        via_diameter: Nm,
        via_drill: Nm,
        via_gap: Nm,
        min_hole_to_hole: Nm,
        intra_pair_clearance: Nm,
    ) -> Self {
        let w = trace_width.0.max(0);
        let g = coupled_gap.0.max(0);
        let d_via = via_diameter.0.max(0);
        let d_drill = via_drill.0.max(0);
        let g_via = via_gap.0.max(0);
        let c_h2h = min_hole_to_hole.0.max(0);
        let c_intra = intra_pair_clearance.0.max(0);

        let pitch = w.saturating_add(g);
        let supertrace_width = w.saturating_mul(2).saturating_add(g);
        let via_pitch = d_via
            .saturating_add(g_via)
            .max(d_drill.saturating_add(c_h2h))
            .max(d_via.saturating_add(c_intra));
        let supertrace_via_diameter = via_pitch.saturating_add(d_via);
        let supertrace_via_drill = via_pitch.saturating_add(d_drill);

        Self {
            trace_width: Nm(w),
            coupled_gap: Nm(g),
            pitch: Nm(pitch),
            supertrace_width: Nm(supertrace_width),
            via_diameter: Nm(d_via),
            via_drill: Nm(d_drill),
            via_pitch: Nm(via_pitch),
            supertrace_via_diameter: Nm(supertrace_via_diameter),
            supertrace_via_drill: Nm(supertrace_via_drill),
        }
    }

    /// Compute exact corridor dimensions for `dp` on `board`, resolving per-net via targets,
    /// `min_hole_to_hole`, and downward-only intra-pair clearance from `board`.
    #[must_use]
    pub fn from_board(board: &Board, dp: &DiffPair) -> Self {
        let d_via = board
            .effective_via_diameter(dp.pos)
            .max(board.effective_via_diameter(dp.neg));
        let d_drill = board
            .effective_via_drill(dp.pos)
            .max(board.effective_via_drill(dp.neg));
        let c_h2h = board.rules.effective_min_hole_to_hole();
        let c_intra = board.effective_clearance(Some(dp.pos), Some(dp.neg));
        Self::new(
            dp.trace_width,
            dp.coupled_gap,
            d_via,
            d_drill,
            dp.via_gap,
            c_h2h,
            c_intra,
        )
    }
}

/// Compute the dynamic breakout gather distance for a terminal pad pair (ADR 0026):
///
/// `min_gather = ((perp_sep - (w + g)).max(0) / 2) + pad_clear_margin`,
/// capped by `max_uncoupled_length / 2` (when provided) and [`MAX_GATHER_DISTANCE`] (`6.0 mm`).
#[inline]
#[must_use]
pub fn dynamic_gather_distance(
    perp_sep: Nm,
    pitch: Nm,
    pad_clear_margin: Nm,
    max_uncoupled_length: Option<Nm>,
) -> Nm {
    let excess = (perp_sep.0 - pitch.0).max(0);
    let raw = (excess / 2).saturating_add(pad_clear_margin.0.max(0));
    let cap = match max_uncoupled_length {
        Some(limit) => (limit.0.max(0) / 2).min(MAX_GATHER_DISTANCE.0),
        None => MAX_GATHER_DISTANCE.0,
    };
    Nm(raw.min(cap))
}

/// Structured violation reported by [`verify_expanded_pair_legality`].
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum PairLegalityViolation {
    /// An expanded track violated the **Signed Board Margin** rule.
    TrackBoardEdge {
        /// Net of the offending track.
        net: NetId,
        /// Layer of the offending track.
        layer: LayerId,
        /// Representative witness point.
        location: Point,
    },
    /// An expanded track violated a track **Keepout**.
    TrackKeepout {
        /// Net of the offending track.
        net: NetId,
        /// Layer of the offending track.
        layer: LayerId,
        /// Representative witness point.
        location: Point,
    },
    /// An expanded track violated a foreign pad's copper or hole clearance.
    TrackPad {
        /// Net of the offending track.
        net: NetId,
        /// Layer of the offending track.
        layer: LayerId,
        /// Representative witness point.
        location: Point,
    },
    /// An expanded track violated a netless **Copper Graphic**.
    TrackCopperGraphic {
        /// Net of the offending track.
        net: NetId,
        /// Layer of the offending track.
        layer: LayerId,
        /// Representative witness point.
        location: Point,
    },
    /// An expanded track violated a locked track or its mate-leg track clearance.
    TrackTrack {
        /// Net of the offending track.
        net: NetId,
        /// Layer of the offending track.
        layer: LayerId,
        /// Representative witness point.
        location: Point,
    },
    /// An expanded track violated a locked via or a mate-leg via.
    TrackVia {
        /// Net of the offending track.
        net: NetId,
        /// Layer of the offending track.
        layer: LayerId,
        /// Representative witness point.
        location: Point,
    },
    /// An expanded via violated the **Signed Board Margin** rule.
    ViaBoardEdge {
        /// Net of the offending via.
        net: NetId,
        /// Center position of the offending via.
        location: Point,
    },
    /// An expanded via violated a via **Keepout**.
    ViaKeepout {
        /// Net of the offending via.
        net: NetId,
        /// Layer of the keepout violation.
        layer: LayerId,
        /// Representative witness point.
        location: Point,
    },
    /// An expanded via violated a pad (clearance, hole-to-hole, drill overlap, or via-in-pad).
    ViaPad {
        /// Net of the offending via.
        net: NetId,
        /// Center position of the offending via.
        location: Point,
    },
    /// An expanded via violated a netless **Copper Graphic**.
    ViaCopperGraphic {
        /// Net of the offending via.
        net: NetId,
        /// Center position of the offending via.
        location: Point,
    },
    /// An expanded via violated a locked via or its mate via.
    ViaVia {
        /// Net of the offending via.
        net: NetId,
        /// Center position of the offending via.
        location: Point,
    },
    /// An expanded via violated a locked track.
    ViaTrack {
        /// Net of the offending via.
        net: NetId,
        /// Center position of the offending via.
        location: Point,
    },
}

/// Exact post-expansion legality verification of an [`ExpandedDiffPair`] against board static
/// obstacles (`outline`/`cutouts`, `keepouts`, `pads`, `copper_graphics`), locked copper
/// (`locked_tracks`, `locked_vias`), and mutual P↔N clearances using `pcb_core::legality`.
pub fn verify_expanded_pair_legality(
    board: &Board,
    net_index: &NetClearanceIndex,
    expanded: &ExpandedDiffPair,
    locked_tracks: &[Track],
    locked_vias: &[Via],
    margin: LegalityMargin,
) -> Result<(), PairLegalityViolation> {
    let valid_layers: Vec<LayerId> = board.layers.iter().map(|l| l.id).collect();
    let all_tracks = expanded.tracks_p.iter().chain(expanded.tracks_n.iter());
    let all_vias = expanded.vias_p.iter().chain(expanded.vias_n.iter());

    // 1. Verify every expanded track against static obstacles and locked copper.
    for track in all_tracks {
        let seg = track.segment();
        let half_w = track.width.half_f64();
        let copper_margin = segment_to_board_margin_nm(seg, board) - half_w;
        if check_board_edge_margin(copper_margin, board, margin) {
            return Err(PairLegalityViolation::TrackBoardEdge {
                net: track.net,
                layer: track.layer,
                location: track.start,
            });
        }
        for ko in &board.keepouts {
            if let Some(loc) = check_track_keepout(seg, track.layer, half_w, ko, margin) {
                return Err(PairLegalityViolation::TrackKeepout {
                    net: track.net,
                    layer: track.layer,
                    location: loc,
                });
            }
        }
        for pad in &board.pads {
            let out = check_track_pad(seg, track.layer, track.net, half_w, pad, board, margin);
            if let Some(hit) = out.copper.or(out.hole) {
                return Err(PairLegalityViolation::TrackPad {
                    net: track.net,
                    layer: track.layer,
                    location: hit.location,
                });
            }
        }
        for cg in &board.copper_graphics {
            if check_track_copper_graphic(
                seg,
                track.layer,
                track.net,
                half_w,
                cg,
                net_index,
                margin,
            ) {
                return Err(PairLegalityViolation::TrackCopperGraphic {
                    net: track.net,
                    layer: track.layer,
                    location: track.start,
                });
            }
        }
        for lt in locked_tracks {
            if let Some(hit) =
                check_track_track(seg, track.layer, track.net, half_w, lt, net_index, margin)
            {
                return Err(PairLegalityViolation::TrackTrack {
                    net: track.net,
                    layer: track.layer,
                    location: hit.location,
                });
            }
        }
        for lv in locked_vias {
            let out = check_track_via(
                seg,
                track.layer,
                track.net,
                half_w,
                lv,
                board,
                net_index,
                margin,
            );
            if let Some(hit) = out.copper.or(out.hole) {
                return Err(PairLegalityViolation::TrackVia {
                    net: track.net,
                    layer: track.layer,
                    location: hit.location,
                });
            }
        }
    }

    // 2. Mutual P <-> N track-track and track-via checks.
    for tp in &expanded.tracks_p {
        let seg_p = tp.segment();
        let half_w_p = tp.width.half_f64();
        for tn in &expanded.tracks_n {
            if let Some(hit) =
                check_track_track(seg_p, tp.layer, tp.net, half_w_p, tn, net_index, margin)
            {
                return Err(PairLegalityViolation::TrackTrack {
                    net: tp.net,
                    layer: tp.layer,
                    location: hit.location,
                });
            }
        }
        for vn in &expanded.vias_n {
            let out = check_track_via(
                seg_p, tp.layer, tp.net, half_w_p, vn, board, net_index, margin,
            );
            if let Some(hit) = out.copper.or(out.hole) {
                return Err(PairLegalityViolation::TrackVia {
                    net: tp.net,
                    layer: tp.layer,
                    location: hit.location,
                });
            }
        }
    }
    for tn in &expanded.tracks_n {
        let seg_n = tn.segment();
        let half_w_n = tn.width.half_f64();
        for vp in &expanded.vias_p {
            let out = check_track_via(
                seg_n, tn.layer, tn.net, half_w_n, vp, board, net_index, margin,
            );
            if let Some(hit) = out.copper.or(out.hole) {
                return Err(PairLegalityViolation::TrackVia {
                    net: tn.net,
                    layer: tn.layer,
                    location: hit.location,
                });
            }
        }
    }

    // 3. Verify every expanded via against static obstacles, locked copper, and mate vias.
    let has_vias = !expanded.vias_p.is_empty() || !expanded.vias_n.is_empty();
    if has_vias {
        let thermal_flags = board.exposed_thermal_pad_flags();
        let top_layer = board.top_layer();
        let bottom_layer = board.bottom_layer();

        for via in all_vias {
            let via_r = via.diameter.max(via.drill).half_f64();
            let copper_margin = point_to_board_margin_nm(via.position, board) - via_r;
            if check_board_edge_margin(copper_margin, board, margin) {
                return Err(PairLegalityViolation::ViaBoardEdge {
                    net: via.net,
                    location: via.position,
                });
            }
            for ko in &board.keepouts {
                if let Some((layer, loc)) = check_via_keepout(via, &valid_layers, ko, margin) {
                    return Err(PairLegalityViolation::ViaKeepout {
                        net: via.net,
                        layer,
                        location: loc,
                    });
                }
            }
            for (pad_idx, pad) in board.pads.iter().enumerate() {
                let out = check_via_pad(
                    via,
                    pad,
                    thermal_flags[pad_idx],
                    &valid_layers,
                    board,
                    top_layer,
                    bottom_layer,
                    margin,
                );
                if out.drill.is_some()
                    || matches!(
                        out.via_in_pad,
                        Some(crate::legality::ViaInPadViolation::PolicyDisallowed { .. })
                    )
                    || out.primary.has_violation()
                    || out.secondary.has_violation()
                {
                    return Err(PairLegalityViolation::ViaPad {
                        net: via.net,
                        location: via.position,
                    });
                }
            }
            for cg in &board.copper_graphics {
                if check_via_copper_graphic(via, cg, board, net_index, margin) {
                    return Err(PairLegalityViolation::ViaCopperGraphic {
                        net: via.net,
                        location: via.position,
                    });
                }
            }
            for lv in locked_vias {
                if check_via_via(via, lv, &valid_layers, board, net_index, margin).has_violation() {
                    return Err(PairLegalityViolation::ViaVia {
                        net: via.net,
                        location: via.position,
                    });
                }
            }
            for lt in locked_tracks {
                let out = check_track_via(
                    lt.segment(),
                    lt.layer,
                    lt.net,
                    lt.width.half_f64(),
                    via,
                    board,
                    net_index,
                    margin,
                );
                if out.has_violation() {
                    return Err(PairLegalityViolation::ViaTrack {
                        net: via.net,
                        location: via.position,
                    });
                }
            }
        }

        // Mutual P <-> N via-via checks (and same-net via-via drill checks).
        for (i, vp) in expanded.vias_p.iter().enumerate() {
            for vp2 in &expanded.vias_p[(i + 1)..] {
                if check_via_via(vp, vp2, &valid_layers, board, net_index, margin).has_violation() {
                    return Err(PairLegalityViolation::ViaVia {
                        net: vp.net,
                        location: vp.position,
                    });
                }
            }
            for vn in &expanded.vias_n {
                if check_via_via(vp, vn, &valid_layers, board, net_index, margin).has_violation() {
                    return Err(PairLegalityViolation::ViaVia {
                        net: vp.net,
                        location: vp.position,
                    });
                }
            }
        }
        for (i, vn) in expanded.vias_n.iter().enumerate() {
            for vn2 in &expanded.vias_n[(i + 1)..] {
                if check_via_via(vn, vn2, &valid_layers, board, net_index, margin).has_violation() {
                    return Err(PairLegalityViolation::ViaVia {
                        net: vn.net,
                        location: vn.position,
                    });
                }
            }
        }
    }

    Ok(())
}
