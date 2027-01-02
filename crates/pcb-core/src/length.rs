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

    // 2. Per-via signal-transition height (only when enabled on DesignRules and board has >= 2 layers).
    if board.rules.use_height_for_length_calcs && board.layers.len() >= 2 {
        total_nm += via_transition_height_sum(board, tracks, vias, zones, net, layers) as f64;
    }

    // 3. Pad die_length on matched layers.
    for pad in &board.pads {
        if pad.net == Some(net)
            && pad.die_length > Nm::ZERO
            && pad.layers.intersects(layers, &board.layers)
        {
            total_nm += pad.die_length.0 as f64;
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

    // Collect pad and via anchors on this (net, layer) that have at least one track endpoint
    // at exact `Point` equality with their center.
    let mut anchors: Vec<Anchor<'_>> = Vec::new();
    for pad in &board.pads {
        if pad.net == Some(net) && pad.layers.contains(layer) && adj.contains_key(&pad.position) {
            anchors.push(Anchor::Pad(pad));
        }
    }
    for via in vias {
        if via.net == net && via.spans_layer(layer) && adj.contains_key(&via.position) {
            let radius_nm = via.copper_diameter_on(layer).half_f64();
            if radius_nm > 0.0 {
                anchors.push(Anchor::Via {
                    center: via.position,
                    radius_nm,
                });
            }
        }
    }

    let mut consumed = vec![false; n];
    let mut trim_start = vec![0.0_f64; n];
    let mut trim_end = vec![1.0_f64; n];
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
                    let tr = layer_tracks[curr_seg];
                    if prev_pt == tr.start {
                        trim_start[curr_seg] = trim_start[curr_seg].max(t);
                    } else {
                        trim_end[curr_seg] = trim_end[curr_seg].min(1.0 - t);
                    }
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
                if consumed[next_seg] || visited_interior.contains(&next_seg) {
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
        let frac = trim_end[idx] - trim_start[idx];
        if frac > 0.0 {
            total += frac * tr.start.distance_nm(tr.end);
        }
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

        if let (Some(lo), Some(hi)) = (first_idx, last_idx)
            && lo < hi
        {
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

        // Verify via-detour clipping shortened the raw F.Cu polyline (0.7071 + 4.5277 = 5.2348 mm).
        let raw_fcu_plus_in1 = 5_234_800 + 5_000_000;
        assert!(
            without_height.0 < raw_fcu_plus_in1,
            "expected via detour clipping to shorten track (got {})",
            without_height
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
        let len = effective_net_length(&board, &[track], &[via], &[zone], net, &LayerSet::All);
        assert_eq!(len, Nm::from_mm(6.6));
    }
}
