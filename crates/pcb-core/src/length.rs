//! Shared pure **Effective Net Length** calculation (ADR 0025).
//!
//! Single source of truth consumed by `pcb-drc`, routing engines, and future meander tuning:
//! - Sums matched `Track` centerline lengths with KiCad-aligned in-pad and in-via chord clipping
//!   (`OptimiseTraceInPad` / `OptimiseTraceInVia`, 32-step bisection `< 1 nm` across all pad shapes
//!   including rotated `RoundRect` and `Polygon`).
//! - Adds per-via **Via Transition Height** via [`Board::via_transition_height`] over each via's
//!   signal-transition span (min/max connected copper layers with same-net **Electrical Contact**).
//! - Adds [`Pad::die_length`] for pads on the target net intersecting `layers`.
//! - Contributes `0` length for [`FilledZone`] copper pours.

use std::collections::{BTreeMap, HashMap};

use crate::board::{Board, LayerSet, Pad};
use crate::connectivity::{
    CONTACT_EPS_NM, pad_touches_via, track_touches_via, via_connectivity_bbox,
    via_touches_zone_poly,
};
use crate::distance::point_to_pad_distance_nm;
use crate::geom::Point;
use crate::ids::{LayerId, NetId};
use crate::solution::{FilledZone, Track, Via};
use crate::spatial::IndexedFilledPolygon;
use crate::units::Nm;

/// Number of bisection iterations used to locate the exact exit point of a track leaving a pad
/// or via copper boundary (`2^-32 < 1 nm` for any PCB segment up to 4 meters).
const BISECT_STEPS: usize = 32;

/// Compute the **Effective Net Length** of `net` across `layers` (ADR 0025).
///
/// Sums:
/// 1. Matched `Track` centerline lengths on `layers`, with pad-center and via-center anchored
///    degree-2 chain chord clipping (`OptimiseTraceInPad` / `OptimiseTraceInVia`).
/// 2. Per-via **Via Transition Height** (`board.via_transition_height(first, last)`) for vias on
///    `net` whose signal-transition span `[first, last]` intersects `layers`.
/// 3. [`Pad::die_length`] for pads on `net` whose copper layers intersect `layers`.
///
/// [`FilledZone`] polygons contribute `0` length (they still establish **Electrical Contact** for
/// via signal-transition span detection).
#[must_use]
pub fn effective_net_length(
    board: &Board,
    tracks: &[Track],
    vias: &[Via],
    zones: &[FilledZone],
    net: NetId,
    layers: &LayerSet,
) -> Nm {
    let mut total_nm = 0.0_f64;

    // 1. Track centerline length with per-layer in-pad / in-via chord clipping.
    let mut tracks_by_layer: BTreeMap<LayerId, Vec<&Track>> = BTreeMap::new();
    for track in tracks {
        if track.net == net && layers.contains(track.layer) && track.start != track.end {
            tracks_by_layer.entry(track.layer).or_default().push(track);
        }
    }

    for (layer, layer_tracks) in &tracks_by_layer {
        total_nm += layer_track_length_with_clipping(board, layer_tracks, vias, net, *layer);
    }

    // 2. Per-via signal-transition height (only when enabled on DesignRules).
    if board.rules.use_height_for_length_calcs {
        total_nm += via_transition_height_sum(board, tracks, vias, zones, net, layers) as f64;
    }

    // 3. Pad die_length on matched layers.
    for pad in &board.pads {
        if pad.net == Some(net) && pad.layers.intersects(layers, &board.layers) {
            total_nm += pad.die_length.0.max(0) as f64;
        }
    }

    Nm(total_nm.round() as i64)
}

enum Anchor<'a> {
    Pad(&'a Pad),
    Via { center: Point, radius_nm: f64 },
}

impl Anchor<'_> {
    #[inline]
    fn center(&self) -> Point {
        match *self {
            Self::Pad(pad) => pad.position,
            Self::Via { center, .. } => center,
        }
    }

    #[inline]
    fn contains_f64(&self, x: f64, y: f64) -> bool {
        match *self {
            Self::Pad(pad) => {
                let pt = Point::nm(x.round() as i64, y.round() as i64);
                point_to_pad_distance_nm(pt, pad) <= 0.0
            }
            Self::Via { center, radius_nm } => {
                let dx = x - center.x.0 as f64;
                let dy = y - center.y.0 as f64;
                dx.hypot(dy) <= radius_nm
            }
        }
    }

    #[inline]
    fn contains_point(&self, p: Point) -> bool {
        match *self {
            Self::Pad(pad) => point_to_pad_distance_nm(p, pad) <= 0.0,
            Self::Via { center, radius_nm } => p.distance_nm(center) <= radius_nm,
        }
    }
}

fn layer_track_length_with_clipping(
    board: &Board,
    layer_tracks: &[&Track],
    vias: &[Via],
    net: NetId,
    layer: LayerId,
) -> f64 {
    let n = layer_tracks.len();
    if n == 0 {
        return 0.0;
    }

    // Build endpoint adjacency map for degree-2 chain walking.
    let mut adj: HashMap<Point, Vec<usize>> = HashMap::with_capacity(n * 2);
    for (idx, tr) in layer_tracks.iter().enumerate() {
        adj.entry(tr.start).or_default().push(idx);
        adj.entry(tr.end).or_default().push(idx);
    }

    // Collect pad and via anchors on this (net, layer).
    let mut anchors: Vec<Anchor<'_>> = Vec::new();
    for pad in &board.pads {
        if pad.net == Some(net) && pad.layers.contains(layer) {
            anchors.push(Anchor::Pad(pad));
        }
    }
    for via in vias {
        if via.net == net && via.spans_layer(layer) {
            let radius_nm = via.copper_diameter_on(layer).half_f64();
            anchors.push(Anchor::Via {
                center: via.position,
                radius_nm,
            });
        }
    }

    let mut consumed = vec![false; n];
    let mut trimmed_frac = vec![0.0_f64; n];
    let mut chord_sum = 0.0_f64;

    for anchor in &anchors {
        let center = anchor.center();
        let Some(incident) = adj.get(&center) else {
            continue;
        };

        for &start_seg in incident {
            if consumed[start_seg] {
                continue;
            }
            let mut visited_interior: Vec<usize> = Vec::new();
            let mut curr_seg = start_seg;
            let mut prev_pt = center;
            let mut curr_pt = other_endpoint(layer_tracks[curr_seg], prev_pt);

            loop {
                if !anchor.contains_point(curr_pt) {
                    // `curr_seg` exits `anchor` between `prev_pt` (inside) and `curr_pt` (outside).
                    let (t, exit_x, exit_y) = bisect_exit(anchor, prev_pt, curr_pt);
                    for &s in &visited_interior {
                        consumed[s] = true;
                    }
                    trimmed_frac[curr_seg] += t;
                    chord_sum += (exit_x - center.x.0 as f64).hypot(exit_y - center.y.0 as f64);
                    break;
                }

                // `curr_pt` is still inside `anchor`; continue only along degree-2 chains.
                visited_interior.push(curr_seg);
                let neighbors = &adj[&curr_pt];
                if neighbors.len() == 1 {
                    // Wholly-interior dead-end chain anchored at pad/via center contributes 0.
                    for &s in &visited_interior {
                        consumed[s] = true;
                    }
                    break;
                }
                if neighbors.len() != 2 {
                    // T-junction inside pad/via: leave the stem unclipped so branch lengths are not under-counted.
                    break;
                }
                let next_seg = if neighbors[0] == curr_seg {
                    neighbors[1]
                } else {
                    neighbors[0]
                };
                if visited_interior.contains(&next_seg) {
                    for &s in &visited_interior {
                        consumed[s] = true;
                    }
                    break;
                }
                prev_pt = curr_pt;
                curr_seg = next_seg;
                curr_pt = other_endpoint(layer_tracks[curr_seg], prev_pt);
            }
        }
    }

    let mut total = chord_sum;
    for (idx, tr) in layer_tracks.iter().enumerate() {
        if consumed[idx] {
            continue;
        }
        let frac = (1.0 - trimmed_frac[idx]).max(0.0);
        total += frac * tr.start.distance_nm(tr.end);
    }
    total
}

#[inline]
fn other_endpoint(track: &Track, p: Point) -> Point {
    if track.start == p {
        track.end
    } else {
        track.start
    }
}

/// 32-step bisection along `in_pt -> out_pt` to find the exact boundary crossing parameter `t`
/// and world coordinates `(x, y)` in nanometers (`< 1 nm` error).
fn bisect_exit(anchor: &Anchor<'_>, in_pt: Point, out_pt: Point) -> (f64, f64, f64) {
    let x0 = in_pt.x.0 as f64;
    let y0 = in_pt.y.0 as f64;
    let dx = out_pt.x.0 as f64 - x0;
    let dy = out_pt.y.0 as f64 - y0;

    let mut lo = 0.0_f64;
    let mut hi = 1.0_f64;
    for _ in 0..BISECT_STEPS {
        let mid = 0.5 * (lo + hi);
        if anchor.contains_f64(x0 + dx * mid, y0 + dy * mid) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let t = 0.5 * (lo + hi);
    (t, x0 + dx * t, y0 + dy * t)
}

fn via_transition_height_sum(
    board: &Board,
    tracks: &[Track],
    vias: &[Via],
    zones: &[FilledZone],
    net: NetId,
    layers: &LayerSet,
) -> i64 {
    let net_vias: Vec<&Via> = vias.iter().filter(|v| v.net == net).collect();
    if net_vias.is_empty() {
        return 0;
    }

    let net_tracks: Vec<&Track> = tracks.iter().filter(|t| t.net == net).collect();
    let net_pads: Vec<&Pad> = board.pads.iter().filter(|p| p.net == Some(net)).collect();
    let indexed_zones: Vec<(LayerId, IndexedFilledPolygon<'_>)> = zones
        .iter()
        .filter(|z| z.net == net)
        .flat_map(|z| {
            z.polygons
                .iter()
                .filter(|p| p.is_valid())
                .map(move |p| (z.layer, IndexedFilledPolygon::new(p)))
        })
        .collect();

    let contact_eps = Nm(CONTACT_EPS_NM.ceil() as i64);
    let mut total_height: i64 = 0;

    for via in net_vias {
        let via_bbox = if indexed_zones.is_empty() {
            None
        } else {
            Some(via_connectivity_bbox(via, contact_eps))
        };

        let mut first_idx: Option<usize> = None;
        let mut last_idx: Option<usize> = None;

        for (idx, layer) in board.layers.iter().enumerate() {
            let lid = layer.id;
            if !via.spans_layer(lid) {
                continue;
            }
            let single_layer = [lid];
            let has_contact = net_tracks
                .iter()
                .any(|tr| tr.layer == lid && track_touches_via(tr, via))
                || net_pads
                    .iter()
                    .any(|p| pad_touches_via(p, via, &single_layer))
                || via_bbox.is_some_and(|vbb| {
                    indexed_zones.iter().any(|(zlayer, ipoly)| {
                        *zlayer == lid && via_touches_zone_poly(via, vbb, lid, ipoly)
                    })
                });
            if has_contact {
                if first_idx.is_none() {
                    first_idx = Some(idx);
                }
                last_idx = Some(idx);
            }
        }

        if let (Some(lo), Some(hi)) = (first_idx, last_idx) {
            let span_intersects = (lo..=hi).any(|i| layers.contains(board.layers[i].id));
            if span_intersects {
                let h = board.via_transition_height(board.layers[lo].id, board.layers[hi].id);
                total_height = total_height.saturating_add(h.0);
            }
        }
    }

    total_height
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::{BoardBuilder, DesignRules, Layer, PadShape};
    use crate::geom::{Polygon, Rect};
    use crate::solution::{FilledPolygon, FilledZoneKind};

    #[test]
    fn straight_track_and_pad_edge_unclipped_exact() {
        let mut b = BoardBuilder::new("len", Rect::from_mm(0.0, 0.0, 40.0, 40.0));
        let net = b.add_net("SIG");
        b.add_smd_rect_pad(
            "U1.1",
            Point::mm(10.0, 22.0),
            Nm::from_mm(2.0),
            Nm::from_mm(2.0),
            LayerId::TOP,
            Some(net),
        );
        let board = b.build();

        // Straight track from pad center (10, 22) to (20, 22) => exact 10.0 mm.
        let t_center = Track {
            net,
            layer: LayerId::TOP,
            start: Point::mm(10.0, 22.0),
            end: Point::mm(20.0, 22.0),
            width: Nm::from_mm(0.2),
        };
        assert_eq!(
            effective_net_length(&board, &[t_center], &[], &[], net, &LayerSet::All),
            Nm::from_mm(10.0)
        );

        // Track stopping at pad edge (10.5, 22) -> (20, 22) (not pad center): NOT clipped or extended.
        let t_edge = Track {
            net,
            layer: LayerId::TOP,
            start: Point::mm(10.5, 22.0),
            end: Point::mm(20.0, 22.0),
            width: Nm::from_mm(0.2),
        };
        assert_eq!(
            effective_net_length(&board, &[t_edge], &[], &[], net, &LayerSet::All),
            Nm::from_mm(9.5)
        );
    }

    #[test]
    fn pad_center_detour_clips_to_kicad_worked_example() {
        // Matches KiCad 10.0.9 empirical test from docs/research/kicad-diff-pair-length-skew-rules.md:
        // 2x2 mm SMD pad at (10, 16), detour (10,16)->(10.8,16.8)->(20,16) => 10.3038 mm.
        let mut b = BoardBuilder::new("clip", Rect::from_mm(0.0, 0.0, 30.0, 30.0));
        let net = b.add_net("SIG");
        b.add_smd_rect_pad(
            "U1.1",
            Point::mm(10.0, 16.0),
            Nm::from_mm(2.0),
            Nm::from_mm(2.0),
            LayerId::TOP,
            Some(net),
        );
        let board = b.build();

        let tracks = vec![
            Track {
                net,
                layer: LayerId::TOP,
                start: Point::mm(10.0, 16.0),
                end: Point::mm(10.8, 16.8),
                width: Nm::from_mm(0.2),
            },
            Track {
                net,
                layer: LayerId::TOP,
                start: Point::mm(10.8, 16.8),
                end: Point::mm(20.0, 16.0),
                width: Nm::from_mm(0.2),
            },
        ];
        let len = effective_net_length(&board, &tracks, &[], &[], net, &LayerSet::All);
        // Analytical exit on x = 11.0: t = 0.2/9.2 => y = 16.8 - 0.8*(0.2/9.2) = 16.7826087
        // chord = hypot(1.0, 0.7826087) = 1.269833, exterior = hypot(9.0, 0.7826087) = 9.033962
        // total = 10.303795 mm (~10_303_795 nm)
        assert!(
            (len.0 - 10_303_795).abs() <= 1_000,
            "expected ~10.303795 mm, got {}",
            len
        );
    }

    #[test]
    fn wholly_interior_pad_chain_contributes_zero() {
        let mut b = BoardBuilder::new("interior", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let net = b.add_net("SIG");
        b.add_smd_rect_pad(
            "U1.1",
            Point::mm(10.0, 10.0),
            Nm::from_mm(4.0),
            Nm::from_mm(4.0),
            LayerId::TOP,
            Some(net),
        );
        let board = b.build();
        let tracks = vec![
            Track {
                net,
                layer: LayerId::TOP,
                start: Point::mm(10.0, 10.0),
                end: Point::mm(10.5, 10.5),
                width: Nm::from_mm(0.2),
            },
            Track {
                net,
                layer: LayerId::TOP,
                start: Point::mm(10.5, 10.5),
                end: Point::mm(11.0, 10.5),
                width: Nm::from_mm(0.2),
            },
        ];
        assert_eq!(
            effective_net_length(&board, &tracks, &[], &[], net, &LayerSet::All),
            Nm::ZERO
        );
    }

    #[test]
    fn via_center_detour_clips_and_adds_4l_transition_height() {
        // 4L explicit stackup matching research doc:
        // F.Cu 0.035, prepreg 0.20, In1.Cu 0.035, core 1.00, In2.Cu 0.035, prepreg 0.20, B.Cu 0.035
        let mut b = BoardBuilder::new("via4l", Rect::from_mm(0.0, 0.0, 30.0, 30.0))
            .custom_layers(vec![
                Layer::new(LayerId(0), "F.Cu").with_thickness(Nm::from_um(35)),
                Layer::new(LayerId(1), "In1.Cu").with_thickness(Nm::from_um(35)),
                Layer::new(LayerId(2), "In2.Cu").with_thickness(Nm::from_um(35)),
                Layer::new(LayerId(3), "B.Cu").with_thickness(Nm::from_um(35)),
            ])
            .stackup_dielectrics(vec![Nm::from_um(200), Nm::from_um(1000), Nm::from_um(200)]);
        let net = b.add_net("SIG");
        let board = b.build();

        // Through-via at (10, 10) with diameter 2.0 mm (radius 1.0 mm), signal transitions F.Cu -> In1.Cu.
        let via = Via::standard(
            net,
            Point::mm(10.0, 10.0),
            Nm::from_mm(2.0),
            Nm::from_mm(0.4),
            LayerId(0),
            LayerId(3),
        );
        // Track on F.Cu has a small detour inside the via radius (10,10)->(10.5,10.5)->(15,10).
        // Track on In1.Cu goes straight (10,10)->(5,10) (5.0 mm).
        let tracks = vec![
            Track {
                net,
                layer: LayerId(0),
                start: Point::mm(10.0, 10.0),
                end: Point::mm(10.5, 10.5),
                width: Nm::from_mm(0.2),
            },
            Track {
                net,
                layer: LayerId(0),
                start: Point::mm(10.5, 10.5),
                end: Point::mm(15.0, 10.0),
                width: Nm::from_mm(0.2),
            },
            Track {
                net,
                layer: LayerId(1),
                start: Point::mm(10.0, 10.0),
                end: Point::mm(5.0, 10.0),
                width: Nm::from_mm(0.2),
            },
            // Foreign-net track on B.Cu at the same coordinate must NOT expand `net`'s via transition span.
            Track {
                net: NetId(99),
                layer: LayerId(3),
                start: Point::mm(10.0, 10.0),
                end: Point::mm(12.0, 10.0),
                width: Nm::from_mm(0.2),
            },
        ];

        let with_height = effective_net_length(
            &board,
            &tracks,
            std::slice::from_ref(&via),
            &[],
            net,
            &LayerSet::All,
        );
        // F.Cu -> In1.Cu height = 0.035 + 0.200 + 0.0175 = 0.2525 mm (252_500 nm).
        let mut board_no_h = board.clone();
        board_no_h.rules.use_height_for_length_calcs = false;
        let without_height = effective_net_length(
            &board_no_h,
            &tracks,
            std::slice::from_ref(&via),
            &[],
            net,
            &LayerSet::All,
        );
        assert_eq!(with_height.0 - without_height.0, 252_500);

        // Exact analytical clipped length for via detour (10,10)->(10.5,10.5)->(15,10) in R=1mm via:
        // Solve (0.5+4.5t)^2 + (0.5-0.5t)^2 = 1 => t = (-4 + sqrt(57))/41 = 0.0865813...
        // chord = 1.000000 mm, exterior = hypot(4.110384, 0.456709) = 4.135679 mm,
        // plus 5.000000 mm on In1.Cu => 10.135679 mm (~10_135_679 nm).
        assert!(
            (without_height.0 - 10_135_679).abs() <= 1_000,
            "expected ~10.135679 mm, got {}",
            without_height
        );

        // Foreign-net via or blind via not spanning F.Cu must not clip or add height.
        let other = NetId(99);
        let foreign_via = Via::standard(
            other,
            Point::mm(10.0, 10.0),
            Nm::from_mm(4.0),
            Nm::from_mm(0.4),
            LayerId(0),
            LayerId(3),
        );
        let blind_other_layer = Via::standard(
            net,
            Point::mm(10.0, 10.0),
            Nm::from_mm(4.0),
            Nm::from_mm(0.4),
            LayerId(2),
            LayerId(3),
        );
        let unclipped_fcu = effective_net_length(
            &board_no_h,
            &tracks[..2],
            &[foreign_via, blind_other_layer],
            &[],
            net,
            &LayerSet::Single(LayerId(0)),
        );
        // Raw polyline (10,10)->(10.5,10.5)->(15,10) = hypot(0.5,0.5) + hypot(4.5,0.5) = 5.234799 mm.
        assert!(
            (unclipped_fcu.0 - 5_234_799).abs() <= 1_000,
            "foreign/off-layer vias must not clip F.Cu track, got {unclipped_fcu}"
        );

        // Single track connecting two pad centers (trimmed from both ends on the same segment):
        // verifies trim_start vs trim_end distinction.
        let mut b_two = BoardBuilder::new("two_pads", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
        let n_two = b_two.add_net("N");
        b_two.add_smd_rect_pad(
            "P1",
            Point::mm(10.0, 10.0),
            Nm::from_mm(2.0),
            Nm::from_mm(2.0),
            LayerId::TOP,
            Some(n_two),
        );
        b_two.add_smd_rect_pad(
            "P2",
            Point::mm(14.0, 10.0),
            Nm::from_mm(2.0),
            Nm::from_mm(2.0),
            LayerId::TOP,
            Some(n_two),
        );
        let board_two = b_two.build();
        let seg_two = Track {
            net: n_two,
            layer: LayerId::TOP,
            start: Point::mm(10.0, 10.0),
            end: Point::mm(14.0, 10.0),
            width: Nm::from_mm(0.2),
        };
        assert_eq!(
            effective_net_length(&board_two, &[seg_two], &[], &[], n_two, &LayerSet::All),
            Nm::from_mm(4.0)
        );

        // Foreign-net via with use_height_for_length_calcs = true must not add transition height.
        let foreign_only = effective_net_length(
            &board,
            &tracks,
            &[Via::standard(
                other,
                Point::mm(10.0, 10.0),
                Nm::from_mm(0.6),
                Nm::from_mm(0.3),
                LayerId(0),
                LayerId(3),
            )],
            &[],
            net,
            &LayerSet::All,
        );
        // Raw F.Cu (5.234799 mm) + In1.Cu (5.000000 mm) = 10.234799 mm, no via height added.
        assert!(
            (foreign_only.0 - 10_234_799).abs() <= 1_000,
            "foreign-net via must not add transition height, got {foreign_only}"
        );

        // Layer filtering: In2.Cu only -> no tracks on In2.Cu, and signal transition span [0, 1]
        // does not intersect In2.Cu (layer 2), so length is 0.
        assert_eq!(
            effective_net_length(
                &board,
                &tracks,
                &[via],
                &[],
                net,
                &LayerSet::Single(LayerId(2))
            ),
            Nm::ZERO
        );
    }

    #[test]
    fn off_layer_pad_and_closed_loop_and_same_layer_zone_handled_exactly() {
        let mut b = BoardBuilder::new("edge_cases", Rect::from_mm(0.0, 0.0, 30.0, 30.0))
            .board_thickness(Nm::from_mm(1.6));
        let net = b.add_net("SIG");
        let other = b.add_net("OTHER");
        // Pad on BOTTOM at (10, 10) must NOT clip a TOP track at (10, 10).
        b.add_smd_rect_pad(
            "U1.B",
            Point::mm(10.0, 10.0),
            Nm::from_mm(4.0),
            Nm::from_mm(4.0),
            LayerId::BOTTOM,
            Some(net),
        );
        // Pad on TOP for OTHER net at (10, 10) must NOT clip `net`'s track.
        b.add_smd_rect_pad(
            "U1.O",
            Point::mm(10.0, 10.0),
            Nm::from_mm(4.0),
            Nm::from_mm(4.0),
            LayerId::TOP,
            Some(other),
        );
        let board = b.build();

        let detour = vec![
            Track {
                net,
                layer: LayerId::TOP,
                start: Point::mm(10.0, 10.0),
                end: Point::mm(10.5, 10.5),
                width: Nm::from_mm(0.2),
            },
            Track {
                net,
                layer: LayerId::TOP,
                start: Point::mm(10.5, 10.5),
                end: Point::mm(15.0, 10.0),
                width: Nm::from_mm(0.2),
            },
        ];
        // No TOP pad for `net`, so raw polyline = 5.234799 mm.
        let raw_len = effective_net_length(&board, &detour, &[], &[], net, &LayerSet::All);
        assert!((raw_len.0 - 5_234_799).abs() <= 1_000, "got {raw_len}");

        // Same-layer zone on TOP with track on TOP and via at (15, 10) (away from U1.B on BOTTOM)
        // spanning TOP..BOTTOM => only TOP has contact => no transition height.
        let via = Via::standard(
            net,
            Point::mm(15.0, 10.0),
            Nm::from_mm(0.6),
            Nm::from_mm(0.3),
            LayerId::TOP,
            LayerId::BOTTOM,
        );
        let top_zone = FilledZone {
            net,
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                2.0, 2.0, 28.0, 28.0,
            )))],
        };
        let straight = vec![Track {
            net,
            layer: LayerId::TOP,
            start: Point::mm(10.0, 10.0),
            end: Point::mm(15.0, 10.0),
            width: Nm::from_mm(0.2),
        }];
        assert_eq!(
            effective_net_length(&board, &straight, &[via], &[top_zone], net, &LayerSet::All),
            Nm::from_mm(5.0)
        );

        // Closed loop wholly inside a TOP pad contributes 0.
        let mut b2 = BoardBuilder::new("loop", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let n2 = b2.add_net("L");
        b2.add_smd_rect_pad(
            "P1",
            Point::mm(10.0, 10.0),
            Nm::from_mm(4.0),
            Nm::from_mm(4.0),
            LayerId::TOP,
            Some(n2),
        );
        let board2 = b2.build();
        let loop_tracks = vec![
            Track {
                net: n2,
                layer: LayerId::TOP,
                start: Point::mm(10.0, 10.0),
                end: Point::mm(10.5, 10.0),
                width: Nm::from_mm(0.2),
            },
            Track {
                net: n2,
                layer: LayerId::TOP,
                start: Point::mm(10.5, 10.0),
                end: Point::mm(10.5, 10.5),
                width: Nm::from_mm(0.2),
            },
            Track {
                net: n2,
                layer: LayerId::TOP,
                start: Point::mm(10.5, 10.5),
                end: Point::mm(10.0, 10.0),
                width: Nm::from_mm(0.2),
            },
        ];
        assert_eq!(
            effective_net_length(&board2, &loop_tracks, &[], &[], n2, &LayerSet::All),
            Nm::ZERO
        );
    }

    #[test]
    fn rotated_roundrect_and_polygon_pads_clip_and_sum_die_length_and_ignore_zone_area() {
        let mut b = BoardBuilder::new("shapes", Rect::from_mm(0.0, 0.0, 30.0, 30.0));
        let net = b.add_net("SIG");
        b.add_pad(
            "U1.1",
            Point::mm(10.0, 10.0),
            PadShape::RoundRect {
                width: Nm::from_mm(3.0),
                height: Nm::from_mm(2.0),
                corner_radius: Nm::from_mm(0.4),
            },
            45_000,
            LayerSet::Single(LayerId::TOP),
            Some(net),
            None,
        );
        b.add_pad(
            "U2.1",
            Point::mm(20.0, 10.0),
            PadShape::Polygons(vec![Polygon::new(vec![
                Point::mm(-1.0, -1.0),
                Point::mm(1.5, -1.0),
                Point::mm(1.0, 1.0),
                Point::mm(-1.0, 1.0),
            ])]),
            30_000,
            LayerSet::Single(LayerId::TOP),
            Some(net),
            None,
        );
        let mut board = b.build();
        board.pads[0].die_length = Nm::from_mm(1.25);
        board.pads[1].die_length = Nm::from_mm(0.75);

        let tracks = vec![
            // Detour inside rotated RoundRect at (10, 10)
            Track {
                net,
                layer: LayerId::TOP,
                start: Point::mm(10.0, 10.0),
                end: Point::mm(10.3, 10.4),
                width: Nm::from_mm(0.2),
            },
            Track {
                net,
                layer: LayerId::TOP,
                start: Point::mm(10.3, 10.4),
                end: Point::mm(19.6, 10.3),
                width: Nm::from_mm(0.2),
            },
            // Detour inside rotated Polygon at (20, 10)
            Track {
                net,
                layer: LayerId::TOP,
                start: Point::mm(19.6, 10.3),
                end: Point::mm(20.0, 10.0),
                width: Nm::from_mm(0.2),
            },
        ];

        // A filled zone on the same net must contribute 0 length.
        let zone = FilledZone {
            net,
            layer: LayerId::TOP,
            kind: FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                1.0, 1.0, 29.0, 29.0,
            )))],
        };

        let len_without_zone = effective_net_length(&board, &tracks, &[], &[], net, &LayerSet::All);
        let len_with_zone =
            effective_net_length(&board, &tracks, &[], &[zone], net, &LayerSet::All);
        assert_eq!(len_without_zone, len_with_zone);

        // Raw track sum = hypot(0.3,0.4) + hypot(9.3,0.1) + hypot(0.4,0.3) = 0.5 + 9.3005 + 0.5 = 10.3005 mm
        // Plus die_length 2.00 mm = 12.3005 mm. Clipped length must be strictly less than raw + die,
        // and strictly greater than straight 10.0 mm + 2.0 mm = 12.0 mm.
        assert!(
            len_with_zone > Nm::from_mm(12.0) && len_with_zone < Nm::from_mm(12.30),
            "expected clipped length in (12.0, 12.30) mm, got {len_with_zone}"
        );

        // Layer filtering to BOTTOM excludes both TOP pads' die_length and TOP tracks.
        assert_eq!(
            effective_net_length(
                &board,
                &tracks,
                &[],
                &[],
                net,
                &LayerSet::Single(LayerId::BOTTOM)
            ),
            Nm::ZERO
        );
    }

    #[test]
    fn filled_zone_establishes_via_contact_for_transition_height() {
        let mut b = BoardBuilder::new("zone_via", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
            .rules(DesignRules::default())
            .board_thickness(Nm::from_mm(1.6));
        let net = b.add_net("GND");
        let board = b.build();

        let via = Via::standard(
            net,
            Point::mm(10.0, 10.0),
            Nm::from_mm(0.6),
            Nm::from_mm(0.3),
            LayerId::TOP,
            LayerId::BOTTOM,
        );
        let track = Track {
            net,
            layer: LayerId::TOP,
            start: Point::mm(5.0, 10.0),
            end: Point::mm(10.0, 10.0),
            width: Nm::from_mm(0.25),
        };
        let zone = FilledZone {
            net,
            layer: LayerId::BOTTOM,
            kind: FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                2.0, 2.0, 18.0, 18.0,
            )))],
        };

        // Track on TOP + zone on BOTTOM => via spans TOP..BOTTOM => +1.6 mm transition height.
        let len = effective_net_length(
            &board,
            std::slice::from_ref(&track),
            std::slice::from_ref(&via),
            &[zone],
            net,
            &LayerSet::All,
        );
        assert_eq!(len, Nm::from_mm(6.6));

        // Same-net pad on BOTTOM at via center establishes BOTTOM contact (+1.6 mm);
        // foreign-net pad on TOP does not provide BOTTOM contact.
        let mut b_pad = BoardBuilder::new("pad_via", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
            .rules(DesignRules::default())
            .board_thickness(Nm::from_mm(1.6));
        let p_net = b_pad.add_net("GND");
        let f_net = b_pad.add_net("OTHER");
        b_pad.add_smd_circle_pad(
            "P_BOT",
            Point::mm(10.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::BOTTOM,
            Some(p_net),
        );
        b_pad.add_smd_circle_pad(
            "P_FOREIGN",
            Point::mm(10.0, 10.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(f_net),
        );
        let board_pad = b_pad.build();
        assert_eq!(
            effective_net_length(&board_pad, &[track], &[via], &[], p_net, &LayerSet::All),
            Nm::from_mm(6.6)
        );
    }
}
