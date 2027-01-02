use std::collections::BinaryHeap;

use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::{
    Board, DesignRules, LayerId, LayerSet, NetId, Nm, PadShape, Point, Polygon, Rect,
    RouteObserver, RouteSeed, Segment, Track, Via,
};
use rustc_hash::{FxHashMap, FxHashSet};

use super::expand::*;
use super::search::*;
use super::*;
use crate::inflation::{DIRS8, OctEnvelope, octilinear_distance_nm, octilinear_doglegs};
use crate::narrowphase::StaticBlocker;
use crate::rails::EscapeRails;
use crate::spatial::{CoarseBinGrid, DEFAULT_BIN_SIZE_NM, DynamicSpatialIndex, StaticIndex};

fn default_params() -> AstarParams {
    AstarParams {
        steiner_pitch_nm: 2_000_000,
        local_steiner_pitch_nm: 500_000,
        via_cost_nm: 2_250_000,
        bend_cost_nm: 50_000,
        layer_bias_factor: 0.15,
        power_layer_surcharge_factor: 2.0,
        heuristic_weight: 1.15,
        max_pops: 20_000,
    }
}

fn two_layer_board() -> (Board, NetId, NetId) {
    let mut b =
        Board::builder("astar_unit", Rect::from_mm(0.0, 0.0, 40.0, 40.0)).rules(DesignRules {
            clearance: Nm(150_000),
            trace_width: Nm(200_000),
            via_diameter: Nm(600_000),
            via_drill: Nm(300_000),
            edge_clearance: Nm(250_000),
            ..DesignRules::default()
        });
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
    (b.build(), n1, n2)
}

fn three_layer_board() -> (Board, NetId, NetId) {
    let mut b = Board::builder("astar_3l", Rect::from_mm(0.0, 0.0, 40.0, 40.0))
        .layers(3)
        .rules(DesignRules {
            clearance: Nm(150_000),
            trace_width: Nm(200_000),
            via_diameter: Nm(600_000),
            via_drill: Nm(300_000),
            edge_clearance: Nm(250_000),
            ..DesignRules::default()
        });
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
    (b.build(), n1, n2)
}

#[test]
fn heap_item_deterministic_tie_breaking_min_f_max_g_min_node_idx() {
    let mut heap = BinaryHeap::new();
    // Same f=100: higher g should pop first; for equal (f, g), lower node_idx pops first.
    heap.push(HeapItem {
        f: 100,
        g: 40,
        node_idx: 2,
    });
    heap.push(HeapItem {
        f: 100,
        g: 60,
        node_idx: 5,
    });
    heap.push(HeapItem {
        f: 100,
        g: 60,
        node_idx: 1,
    });
    heap.push(HeapItem {
        f: 90,
        g: 10,
        node_idx: 9,
    });
    heap.push(HeapItem {
        f: 110,
        g: 100,
        node_idx: 0,
    });

    let popped: Vec<HeapItem> = std::iter::from_fn(|| heap.pop()).collect();
    assert_eq!(
        popped,
        vec![
            HeapItem {
                f: 90,
                g: 10,
                node_idx: 9
            },
            HeapItem {
                f: 100,
                g: 60,
                node_idx: 1
            },
            HeapItem {
                f: 100,
                g: 60,
                node_idx: 5
            },
            HeapItem {
                f: 100,
                g: 40,
                node_idx: 2
            },
            HeapItem {
                f: 110,
                g: 100,
                node_idx: 0
            },
        ]
    );
}

#[test]
fn astar_scratch_soft_shrink_cap_64k_and_heap_bytes_accounting() {
    let mut scratch = AstarScratch::new();
    assert_eq!(scratch.heap_bytes(), 0);

    // Grow beyond the 64_000 soft shrink cap (simulating an outlier 100k-pop search).
    let outlier_n = 80_000usize;
    for i in 0..outlier_n {
        scratch.nodes.push(SearchNode {
            pos: Point::nm(i as i64, 0),
            layer_idx: 0,
            parent: u32::MAX,
            g: i as u64,
            dir: 0,
        });
        scratch.open.push(HeapItem {
            f: i as u64,
            g: i as u64,
            node_idx: i as u32,
        });
        scratch.best_g.insert((i as i64, 0, 0), i as u64);
    }

    let peak_bytes = scratch.heap_bytes();
    assert!(peak_bytes > 0);
    assert!(scratch.nodes_capacity() >= outlier_n);
    assert!(scratch.open_capacity() >= outlier_n);
    assert!(scratch.best_g_capacity() >= outlier_n);

    // Soft shrink brings outlier capacities back down toward 64_000 without dropping to 0.
    scratch.clear_for_next_search();
    assert!(scratch.nodes_capacity() <= ASTAR_SCRATCH_SOFT_SHRINK_CAP);
    assert!(scratch.open_capacity() <= ASTAR_SCRATCH_SOFT_SHRINK_CAP);
    // HashMap::shrink_to(64_000) rounds up to the next power-of-two bucket table,
    // which is strictly less than the 80_000-entry peak table.
    assert!(scratch.heap_bytes() < peak_bytes);
    assert!(
        scratch.heap_bytes() > 0,
        "soft shrink retains reusable capacity"
    );
}

#[test]
fn helpers_can_improve_weighted_heuristic_and_dir_of() {
    let mut best_g: FxHashMap<StateKey, u64> = FxHashMap::default();
    let k = (10, 20, 0);
    assert!(can_improve(&best_g, k, 500));
    best_g.insert(k, 500);
    assert!(can_improve(&best_g, k, 499));
    assert!(!can_improve(&best_g, k, 500));
    assert!(!can_improve(&best_g, k, 501));

    assert_eq!(weighted_heuristic(1_000.0, 2.5), 2_500);
    assert_eq!(weighted_heuristic(1_000.0, 0.0), 0);

    let origin = Point::nm(100, 200);
    for (i, &(dx, dy)) in DIRS8.iter().enumerate() {
        let dst = Point::nm(origin.x.0 + dx * 50, origin.y.0 + dy * 50);
        assert_eq!(dir_of(origin, dst), i as u8);
    }
    assert_eq!(dir_of(origin, origin), 8);
}

#[test]
fn segment_base_cost_bias_power_and_bend_boundaries() {
    let (board, n1, _) = two_layer_board();
    let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let rails = EscapeRails::build(&board);
    let mut dyn_idx = CoarseBinGrid::new(board.outline, board.layers.len(), DEFAULT_BIN_SIZE_NM);
    let mut scratch = AstarScratch::new();
    let mut counters = AstarCounters::default();

    let mut params = default_params();
    params.layer_bias_factor = 0.25;
    params.bend_cost_nm = 75_000;

    let a = Point::nm(1_000_000, 1_000_000);
    let h_dst = Point::nm(2_000_000, 1_000_000);
    let v_dst = Point::nm(1_000_000, 2_000_000);
    let d_dst = Point::nm(2_000_000, 2_000_000);

    // Single-layer: no layer bias regardless of prefer_horiz.
    {
        let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let query = AstarQuery {
            static_idx: &static_idx,
            rails: &rails,
            net: n1,
            active_w: Nm(200_000),
            routable_layers: &[0],
            power_layer_mask: &[false, false],
            sources: &[],
            targets: &[],
            params: &params,
        };
        let mut search =
            AstarSearch::new(&query, &[], &mut scratch, &mut hook, &mut counters, None);
        assert_eq!(search.segment_base_cost(a, v_dst, 0, 8, 2), 1_000_000);
        search.layer_prefer_horiz.to_mut()[0] = false;
        assert_eq!(search.segment_base_cost(a, h_dst, 0, 8, 0), 1_000_000);

        // Bend cost: prev_dir == 8 (root/via) -> no bend; same dir -> no bend; diff dir -> +bend.
        search.layer_prefer_horiz.to_mut()[0] = true;
        assert_eq!(search.segment_base_cost(a, h_dst, 0, 8, 0), 1_000_000);
        assert_eq!(search.segment_base_cost(a, h_dst, 0, 0, 0), 1_000_000);
        assert_eq!(search.segment_base_cost(a, h_dst, 0, 2, 0), 1_075_000);
    }

    // Multi-layer with prefer_horiz=true on layer 0 and prefer_horiz=false on layer 1.
    let diag_len = octilinear_distance_nm(a, d_dst).round() as u64;
    {
        let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let query = AstarQuery {
            static_idx: &static_idx,
            rails: &rails,
            net: n1,
            active_w: Nm(200_000),
            routable_layers: &[0, 1],
            power_layer_mask: &[false, false],
            sources: &[],
            targets: &[],
            params: &params,
        };
        let search = AstarSearch::new(&query, &[], &mut scratch, &mut hook, &mut counters, None);
        // prefer_horiz=true: vertical gets +25%, horizontal & diagonal get 0%.
        assert_eq!(search.segment_base_cost(a, h_dst, 0, 8, 0), 1_000_000);
        assert_eq!(search.segment_base_cost(a, v_dst, 0, 8, 2), 1_250_000);
        assert_eq!(search.segment_base_cost(a, d_dst, 0, 8, 4), diag_len);

        // prefer_horiz=false: horizontal gets +25%, vertical & diagonal get 0%.
        assert_eq!(search.segment_base_cost(a, h_dst, 1, 8, 0), 1_250_000);
        assert_eq!(search.segment_base_cost(a, v_dst, 1, 8, 2), 1_000_000);
        assert_eq!(search.segment_base_cost(a, d_dst, 1, 8, 4), diag_len);
    }

    // Power layer applies 3x multiplier.
    {
        let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let query = AstarQuery {
            static_idx: &static_idx,
            rails: &rails,
            net: n1,
            active_w: Nm(200_000),
            routable_layers: &[0, 1],
            power_layer_mask: &[true, false],
            sources: &[],
            targets: &[],
            params: &params,
        };
        let search = AstarSearch::new(&query, &[], &mut scratch, &mut hook, &mut counters, None);
        assert_eq!(search.segment_base_cost(a, h_dst, 0, 8, 0), 3_000_000);
    }

    // Tall Case-3 dual-pour board with bottom SMD aligns F.Cu (layer 0) vertically and B.Cu (layer 1)
    // horizontally — flipping the default H/V layer bias costs.
    {
        use pcb_core::{Polygon, ZoneOutline};
        let mut b3 = Board::builder("tall_c3_astar", Rect::from_mm(0.0, 0.0, 10.0, 30.0)).layers(2);
        let gnd = b3.add_net("GND");
        let sig = b3.add_net("SIG");
        b3.add_smd_circle_pad(
            "S1",
            Point::mm(2.0, 2.0),
            Nm::from_mm(1.0),
            LayerId::BOTTOM,
            Some(gnd),
        );
        let poly = Polygon::from_rect(Rect::from_mm(0.0, 0.0, 10.0, 30.0));
        b3.add_zone_outline(ZoneOutline::new(
            gnd,
            LayerId::TOP,
            poly.clone(),
            Nm::from_um(400),
        ));
        b3.add_zone_outline(ZoneOutline::new(
            gnd,
            LayerId::BOTTOM,
            poly,
            Nm::from_um(400),
        ));
        let board3 = b3.build();
        let sidx3 = StaticIndex::build(&board3, &RouteSeed::default()).unwrap();
        let rails3 = EscapeRails::build(&board3);
        let mut dyn3 = CoarseBinGrid::with_default_bin_size(board3.outline, 2);
        let mut hook = StrictDynamicEvaluator::new(&sidx3, &mut dyn3);
        let query = AstarQuery {
            static_idx: &sidx3,
            rails: &rails3,
            net: sig,
            active_w: Nm(200_000),
            routable_layers: &[0, 1],
            power_layer_mask: &[false, false],
            sources: &[],
            targets: &[],
            params: &params,
        };
        let search = AstarSearch::new(&query, &[], &mut scratch, &mut hook, &mut counters, None);
        assert_eq!(search.layer_prefer_horiz.as_ref(), &[false, true]);
        assert_eq!(search.segment_base_cost(a, v_dst, 0, 8, 2), 1_000_000);
        assert_eq!(search.segment_base_cost(a, h_dst, 0, 8, 0), 1_250_000);
        assert_eq!(search.segment_base_cost(a, h_dst, 1, 8, 0), 1_000_000);
        assert_eq!(search.segment_base_cost(a, v_dst, 1, 8, 2), 1_250_000);
    }
}

#[test]
fn steiner_step_and_candidate_emission_exact_lattice_behavior() {
    let params = default_params();
    assert_eq!(
        steiner_step_for_dist(LOCAL_STEP_THRESHOLD_NM - 1.0, &params),
        params.local_steiner_pitch_nm
    );
    assert_eq!(
        steiner_step_for_dist(LOCAL_STEP_THRESHOLD_NM, &params),
        params.steiner_pitch_nm
    );
    assert_eq!(
        steiner_step_for_dist(LOCAL_STEP_THRESHOLD_NM + 1.0, &params),
        params.steiner_pitch_nm
    );

    let step = 500_000;

    // 1. On-lattice point emits all 8 lattice neighbors with exact direction indices.
    let mut out = Vec::new();
    emit_steiner_candidates(Point::nm(1_000_000, 1_500_000), 1, step, &mut out);
    assert_eq!(out.len(), 8);
    for (di, &(dx, dy)) in DIRS8.iter().enumerate() {
        let expected = (
            Point::nm(1_000_000 + dx * step, 1_500_000 + dy * step),
            1u8,
            di as u8,
        );
        assert!(
            out.contains(&expected),
            "missing on-lattice neighbor {expected:?} in {out:?}"
        );
    }

    // 2. Off-lattice point with step_x == step_y along NE/SW: (1.1mm, 1.1mm) on 0.5mm grid.
    out.clear();
    let p_off1 = Point::nm(1_100_000, 1_100_000);
    emit_steiner_candidates(p_off1, 0, step, &mut out);
    assert_eq!(out.len(), 6);
    for dst in [
        Point::nm(1_500_000, 1_100_000), // E
        Point::nm(1_000_000, 1_100_000), // W
        Point::nm(1_100_000, 1_500_000), // N
        Point::nm(1_100_000, 1_000_000), // S
        Point::nm(1_500_000, 1_500_000), // NE
        Point::nm(1_000_000, 1_000_000), // SW
    ] {
        assert!(out.contains(&(dst, 0, dir_of(p_off1, dst))));
    }

    // 3. Off-lattice point with step_x == step_y along SE/NW: (1.1mm, 1.4mm) on 0.5mm grid.
    out.clear();
    let p_off2 = Point::nm(1_100_000, 1_400_000);
    emit_steiner_candidates(p_off2, 0, step, &mut out);
    assert_eq!(out.len(), 6);
    for dst in [
        Point::nm(1_500_000, 1_000_000), // SE
        Point::nm(1_000_000, 1_500_000), // NW
    ] {
        assert!(out.contains(&(dst, 0, dir_of(p_off2, dst))));
    }

    // 4. Half-on-lattice (both on_x && !on_y and !on_x && on_y): only 2 snapping cardinal steps.
    out.clear();
    emit_steiner_candidates(Point::nm(1_000_000, 1_200_000), 0, step, &mut out);
    assert_eq!(out.len(), 2);
    assert!(out.contains(&(Point::nm(1_000_000, 1_500_000), 0, 2)));
    assert!(out.contains(&(Point::nm(1_000_000, 1_000_000), 0, 6)));
    out.clear();
    emit_steiner_candidates(Point::nm(1_200_000, 1_000_000), 0, step, &mut out);
    assert_eq!(out.len(), 2);
    assert!(out.contains(&(Point::nm(1_500_000, 1_000_000), 0, 0)));
    assert!(out.contains(&(Point::nm(1_000_000, 1_000_000), 0, 4)));
}

#[test]
fn via_in_pad_escape_points_exact_eight_rays() {
    let cur = Point::nm(1_000_000, 2_500_000);
    let env = OctEnvelope {
        x_min: 600_000,
        x_max: 1_700_000,
        y_min: 1_900_000,
        y_max: 3_300_000,
        u_min: 2_800_000,  // cx+cy = 3_500_000 -> d_sw = ceil(700_000/2) = 350_000
        u_max: 4_400_001,  // d_ne = ceil(900_001/2) = 450_001
        v_min: -2_200_001, // cx-cy = -1_500_000 -> d_nw = ceil(700_001/2) = 350_001
        v_max: -700_000,   // d_se = ceil(800_000/2) = 400_000
    };
    let pts = via_in_pad_escape_points(cur, &env);
    assert_eq!(
        pts,
        [
            Point::nm(1_700_000, 2_500_000),
            Point::nm(600_000, 2_500_000),
            Point::nm(1_000_000, 3_300_000),
            Point::nm(1_000_000, 1_900_000),
            Point::nm(1_450_001, 2_950_001),
            Point::nm(650_000, 2_150_000),
            Point::nm(1_400_000, 2_100_000),
            Point::nm(649_999, 2_850_001),
        ]
    );
}

#[test]
fn strict_dynamic_evaluator_tracks_vias_boundaries_and_counters() {
    let (board, n1, n2) = two_layer_board();
    let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let mut dyn_idx = CoarseBinGrid::new(board.outline, board.layers.len(), DEFAULT_BIN_SIZE_NM);

    // 1. Empty index -> Allow, 0 candidates.
    {
        let mut eval = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let res = eval.eval_segment(
            Segment::new(Point::mm(2.0, 2.0), Point::mm(8.0, 2.0)),
            Nm(200_000),
            0,
            n1,
        );
        assert_eq!(res, DynamicEval::Allow { extra_cost_nm: 0 });
        let res_v = eval.eval_via(Point::mm(5.0, 5.0), Nm(600_000), Nm(300_000), 0, 1, n1);
        assert_eq!(res_v, DynamicEval::Allow { extra_cost_nm: 0 });
        assert_eq!(eval.dyn_candidates, 0);
        assert_eq!(eval.dist_calls, 0);
    }

    // 2. Dynamic tracks only (0 vias): same-net allowed, foreign boundary exact, 2-blocker short-circuit.
    let same_t = dyn_idx.insert_track(
        Segment::new(Point::mm(2.0, 2.0), Point::mm(8.0, 2.0)),
        Nm(200_000),
        0,
        n1,
    );
    {
        let mut eval = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let res = eval.eval_segment(
            Segment::new(Point::mm(2.0, 2.0), Point::mm(8.0, 2.0)),
            Nm(200_000),
            0,
            n1,
        );
        assert_eq!(res, DynamicEval::Allow { extra_cost_nm: 0 });
        assert_eq!(eval.dyn_candidates, 1);
        assert_eq!(eval.dist_calls, 0);
    }
    assert!(dyn_idx.remove_track(same_t));

    // Foreign track at y = 2.0mm, width = 300_000 (hw = 150_000).
    // Query width = 200_000 (hw = 100_000), clr = 150_000 -> required center dist = 400_000.
    let t1 = dyn_idx.insert_track(
        Segment::new(
            Point::nm(2_000_000, 2_000_000),
            Point::nm(8_000_000, 2_000_000),
        ),
        Nm(300_000),
        0,
        n2,
    );
    {
        let mut eval = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        // Exact clearance boundary (400_000 nm): Allowed!
        assert_eq!(
            eval.eval_segment(
                Segment::new(
                    Point::nm(2_000_000, 2_400_000),
                    Point::nm(8_000_000, 2_400_000)
                ),
                Nm(200_000),
                0,
                n1,
            ),
            DynamicEval::Allow { extra_cost_nm: 0 }
        );
        assert_eq!(eval.dyn_candidates, 1);
        assert_eq!(eval.dist_calls, 1);

        // 1 nm inside clearance (399_999 nm): Blocked with exact envelope!
        let res = eval.eval_segment(
            Segment::new(
                Point::nm(2_000_000, 2_399_999),
                Point::nm(8_000_000, 2_399_999),
            ),
            Nm(200_000),
            0,
            n1,
        );
        assert!(matches!(res, DynamicEval::Block(Some(_))));
        assert_eq!(eval.dyn_candidates, 2);
        assert_eq!(eval.dist_calls, 2);

        // Via vs foreign track boundary: via_r = 300_000, track_hw = 150_000, clr = 150_000 -> req = 600_000.
        assert_eq!(
            eval.eval_via(
                Point::nm(5_000_000, 2_600_000),
                Nm(600_000),
                Nm(300_000),
                0,
                1,
                n1
            ),
            DynamicEval::Allow { extra_cost_nm: 0 }
        );
        assert_eq!(
            eval.eval_via(
                Point::nm(5_000_000, 2_599_999),
                Nm(600_000),
                Nm(300_000),
                0,
                1,
                n1
            ),
            DynamicEval::Block(None)
        );
        assert_eq!(eval.dyn_candidates, 4);
        assert_eq!(eval.dist_calls, 4);
    }

    // Two overlapping foreign tracks: second track skipped once blocked_env is set.
    let t2 = dyn_idx.insert_track(
        Segment::new(
            Point::nm(2_000_000, 2_050_000),
            Point::nm(8_000_000, 2_050_000),
        ),
        Nm(300_000),
        0,
        n2,
    );
    {
        let mut eval = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        assert!(matches!(
            eval.eval_segment(
                Segment::new(
                    Point::nm(2_000_000, 2_100_000),
                    Point::nm(8_000_000, 2_100_000)
                ),
                Nm(200_000),
                0,
                n1,
            ),
            DynamicEval::Block(Some(_))
        ));
        assert_eq!(eval.dyn_candidates, 2);
        assert_eq!(eval.dist_calls, 1);

        assert_eq!(
            eval.eval_via(
                Point::nm(5_000_000, 2_100_000),
                Nm(600_000),
                Nm(300_000),
                0,
                1,
                n1
            ),
            DynamicEval::Block(None)
        );
        assert_eq!(eval.dyn_candidates, 4);
        assert_eq!(eval.dist_calls, 2);
    }
    assert!(dyn_idx.remove_track(t1));
    assert!(dyn_idx.remove_track(t2));

    // 3. Dynamic vias only (0 tracks): same-net, non-spanning, drill-overlap, foreign clearance, 2-blocker.
    let same_v = dyn_idx.insert_via(
        Point::nm(10_000_000, 10_000_000),
        Nm(600_000),
        Nm(300_000),
        0,
        1,
        n1,
    );
    {
        let mut eval = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        // Same-net via ignored by eval_segment.
        assert_eq!(
            eval.eval_segment(
                Segment::new(
                    Point::nm(9_000_000, 10_000_000),
                    Point::nm(11_000_000, 10_000_000)
                ),
                Nm(200_000),
                0,
                n1,
            ),
            DynamicEval::Allow { extra_cost_nm: 0 }
        );
        assert_eq!(eval.dyn_candidates, 1);
        assert_eq!(eval.dist_calls, 0);

        // Same-net via drill-overlap boundary: drill_r + drill_r = 150_000 + 150_000 = 300_000.
        // At 300_000 (copper overlaps, drills touch): ALLOWED for same-net!
        assert_eq!(
            eval.eval_via(
                Point::nm(10_300_000, 10_000_000),
                Nm(600_000),
                Nm(300_000),
                0,
                1,
                n1
            ),
            DynamicEval::Allow { extra_cost_nm: 0 }
        );
        // At 299_999 (drills overlap): BLOCKED even for same-net!
        assert_eq!(
            eval.eval_via(
                Point::nm(10_299_999, 10_000_000),
                Nm(600_000),
                Nm(300_000),
                0,
                1,
                n1
            ),
            DynamicEval::Block(None)
        );
        assert_eq!(eval.dyn_candidates, 3);
        assert_eq!(eval.dist_calls, 2);
    }
    assert!(dyn_idx.remove_via(same_v));

    // Foreign blind via on layer 1..=1 only: non-spanning for layer 0 segment & layer 0..=0 via!
    let blind_v = dyn_idx.insert_via(
        Point::nm(10_000_000, 10_000_000),
        Nm(600_000),
        Nm(300_000),
        1,
        1,
        n2,
    );
    {
        let mut eval = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        assert_eq!(
            eval.eval_segment(
                Segment::new(
                    Point::nm(9_000_000, 10_000_000),
                    Point::nm(11_000_000, 10_000_000)
                ),
                Nm(200_000),
                0,
                n1,
            ),
            DynamicEval::Allow { extra_cost_nm: 0 }
        );
        assert_eq!(
            eval.eval_via(
                Point::nm(10_000_000, 10_000_000),
                Nm(600_000),
                Nm(300_000),
                0,
                0,
                n1
            ),
            DynamicEval::Allow { extra_cost_nm: 0 }
        );
        assert_eq!(eval.dyn_candidates, 2);
        assert_eq!(eval.dist_calls, 0);

        // On layer 1: segment vs foreign via exact boundary:
        // seg hw = 100_000, via_r = 300_000, clr = 150_000 -> req = 550_000.
        assert_eq!(
            eval.eval_segment(
                Segment::new(
                    Point::nm(9_000_000, 10_550_000),
                    Point::nm(11_000_000, 10_550_000)
                ),
                Nm(200_000),
                1,
                n1,
            ),
            DynamicEval::Allow { extra_cost_nm: 0 }
        );
        assert!(matches!(
            eval.eval_segment(
                Segment::new(
                    Point::nm(9_000_000, 10_549_999),
                    Point::nm(11_000_000, 10_549_999)
                ),
                Nm(200_000),
                1,
                n1,
            ),
            DynamicEval::Block(Some(_))
        ));

        // Foreign via vs via clearance boundary: via_r + dv_r + clr = 300_000 + 300_000 + 150_000 = 750_000.
        assert_eq!(
            eval.eval_via(
                Point::nm(10_750_000, 10_000_000),
                Nm(600_000),
                Nm(300_000),
                0,
                1,
                n1
            ),
            DynamicEval::Allow { extra_cost_nm: 0 }
        );
        assert_eq!(
            eval.eval_via(
                Point::nm(10_749_999, 10_000_000),
                Nm(600_000),
                Nm(300_000),
                0,
                1,
                n1
            ),
            DynamicEval::Block(None)
        );
        assert_eq!(eval.dyn_candidates, 6);
        assert_eq!(eval.dist_calls, 4);
    }

    // Second overlapping foreign via on layer 1..=1: verify blocked short-circuit.
    let blind_v2 = dyn_idx.insert_via(
        Point::nm(10_050_000, 10_000_000),
        Nm(600_000),
        Nm(300_000),
        1,
        1,
        n2,
    );
    {
        let mut eval = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        assert!(matches!(
            eval.eval_segment(
                Segment::new(
                    Point::nm(9_000_000, 10_000_000),
                    Point::nm(11_000_000, 10_000_000)
                ),
                Nm(200_000),
                1,
                n1,
            ),
            DynamicEval::Block(Some(_))
        ));
        assert_eq!(eval.dyn_candidates, 2);
        assert_eq!(eval.dist_calls, 1);

        assert_eq!(
            eval.eval_via(
                Point::nm(10_000_000, 10_000_000),
                Nm(600_000),
                Nm(300_000),
                0,
                1,
                n1
            ),
            DynamicEval::Block(None)
        );
        assert_eq!(eval.dyn_candidates, 4);
        assert_eq!(eval.dist_calls, 2);
    }
    assert!(dyn_idx.remove_via(blind_v));
    assert!(dyn_idx.remove_via(blind_v2));
}

#[test]
fn walkaround_push_helpers_cover_all_blocker_types_and_deduplicate() {
    let mut b = Board::builder("walkaround_unit", Rect::from_mm(0.0, 0.0, 30.0, 30.0))
        .outline_polygon(Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(30.0, 0.0),
            Point::mm(30.0, 30.0),
            Point::mm(0.0, 30.0),
        ]));
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(5.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n2),
    );
    b.add_keepout(
        "KO_RECT",
        Rect::from_mm(8.0, 8.0, 10.0, 10.0),
        LayerSet::All,
    );
    b.add_polygon_keepout(
        "KO_CONVEX",
        Polygon::new(vec![
            Point::mm(12.0, 8.0),
            Point::mm(14.0, 8.0),
            Point::mm(13.0, 10.0),
        ]),
        LayerSet::All,
    );
    b.add_polygon_keepout(
        "KO_CONCAVE",
        Polygon::new(vec![
            Point::mm(16.0, 8.0),
            Point::mm(20.0, 8.0),
            Point::mm(20.0, 12.0),
            Point::mm(18.0, 12.0),
            Point::mm(18.0, 10.0),
            Point::mm(16.0, 10.0),
        ]),
        LayerSet::All,
    );
    b.add_cutout(Polygon::new(vec![
        Point::mm(8.0, 14.0),
        Point::mm(10.0, 14.0),
        Point::mm(10.0, 16.0),
        Point::mm(8.0, 16.0),
    ]));
    b.add_cutout(Polygon::new(vec![
        Point::mm(12.0, 14.0),
        Point::mm(16.0, 14.0),
        Point::mm(16.0, 18.0),
        Point::mm(14.0, 18.0),
        Point::mm(14.0, 16.0),
        Point::mm(12.0, 16.0),
    ]));
    let board = b.build();
    let seed = RouteSeed {
        locked_tracks: vec![Track {
            start: Point::mm(5.0, 20.0),
            end: Point::mm(10.0, 20.0),
            width: Nm(201_001),
            layer: LayerId::TOP,
            net: n2,
        }],
        locked_vias: vec![Via::standard(
            n2,
            Point::mm(15.0, 20.0),
            Nm(601_001),
            Nm(300_000),
            LayerId::TOP,
            LayerId::BOTTOM,
        )],
        ..RouteSeed::default()
    };
    let static_idx = StaticIndex::build(&board, &seed).unwrap();

    let env = OctEnvelope::from_rect(Rect::from_mm(1.0, 1.0, 2.0, 2.0), Nm(100_000));
    let mut seen = FxHashSet::default();
    let mut out = Vec::new();
    push_envelope_walkaround(&env, 0, &mut seen, &mut out);
    let first_len = out.len();
    assert!(first_len > 0);
    // Pushing the same envelope again must deduplicate.
    push_envelope_walkaround(&env, 0, &mut seen, &mut out);
    assert_eq!(out.len(), first_len);

    for blocker in [
        StaticBlocker::Pad(0),
        StaticBlocker::Keepout(0),
        StaticBlocker::Keepout(1),
        StaticBlocker::Keepout(2),
        StaticBlocker::Cutout(0),
        StaticBlocker::Cutout(1),
        StaticBlocker::BoardEdge,
        StaticBlocker::LockedTrack(0),
        StaticBlocker::LockedVia(0),
    ] {
        let mut s = FxHashSet::default();
        let mut pts = Vec::new();
        push_static_blocker_walkaround(&static_idx, blocker, Nm(201_001), n1, 0, &mut s, &mut pts);
        assert!(
            !pts.is_empty(),
            "expected walkaround points for {blocker:?}"
        );
    }
}

#[test]
fn astar_no_endpoints_pop_cap_single_layer_and_three_layer_bias() {
    let (board, n1, _) = three_layer_board();
    let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let rails = EscapeRails::build(&board);
    let mut scratch = AstarScratch::new();
    let mut dyn_idx = CoarseBinGrid::new(board.outline, board.layers.len(), DEFAULT_BIN_SIZE_NM);
    let mut params = default_params();
    params.layer_bias_factor = 0.25;
    let power_mask = [false, false, false];
    let mut counters = AstarCounters::default();

    let src = AstarEndpoint {
        pos: Point::nm(2_000_000, 2_000_000),
        layer_idx: 0,
        tag: 7,
    };
    let dst = AstarEndpoint {
        pos: Point::nm(2_000_000, 7_000_000),
        layer_idx: 0,
        tag: 11,
    };

    // 1. Empty sources or empty targets -> NoEndpoints.
    {
        let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        assert_eq!(
            run_hybrid_c2_astar(
                &AstarQuery {
                    static_idx: &static_idx,
                    rails: &rails,
                    net: n1,
                    active_w: Nm(200_000),
                    routable_layers: &[0, 1, 2],
                    power_layer_mask: &power_mask,
                    sources: &[],
                    targets: &[dst],
                    params: &params,
                },
                &mut scratch,
                &mut hook,
                &mut counters,
            ),
            Err(AstarFailReason::NoEndpoints)
        );
        assert_eq!(
            run_hybrid_c2_astar(
                &AstarQuery {
                    static_idx: &static_idx,
                    rails: &rails,
                    net: n1,
                    active_w: Nm(200_000),
                    routable_layers: &[0, 1, 2],
                    power_layer_mask: &power_mask,
                    sources: &[src],
                    targets: &[],
                    params: &params,
                },
                &mut scratch,
                &mut hook,
                &mut counters,
            ),
            Err(AstarFailReason::NoEndpoints)
        );
    }

    // 2. Single routable layer: vertical segment has NO layer bias (cost == 5_000_000) and
    //    direct octilinear target completes in 2 pops with non-lattice endpoint!
    {
        let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let mut c = AstarCounters::default();
        let mut p2 = params;
        p2.max_pops = 2;
        let dst_non_lattice = AstarEndpoint {
            pos: Point::nm(2_000_000, 7_123_000),
            layer_idx: 0,
            tag: 11,
        };
        let path = run_hybrid_c2_astar(
            &AstarQuery {
                static_idx: &static_idx,
                rails: &rails,
                net: n1,
                active_w: Nm(200_000),
                routable_layers: &[0],
                power_layer_mask: &power_mask,
                sources: &[src],
                targets: &[dst_non_lattice],
                params: &p2,
            },
            &mut scratch,
            &mut hook,
            &mut c,
        )
        .unwrap();
        assert_eq!(path.total_cost_nm, 5_123_000);
        assert_eq!(c.pops, 2);
        assert!(c.pushes >= 2);
    }

    // 3. Three routable layers [0, 1, 2]:
    //    rank 0 (layer 0) prefers horiz -> vertical costs 1.25x
    //    rank 1 (layer 1) prefers vert  -> horizontal costs 1.25x
    //    rank 2 (layer 2) prefers horiz -> vertical costs 1.25x
    for (layer_idx, start, end, expected_cost) in [
        (
            0u8,
            Point::nm(2_000_000, 2_000_000),
            Point::nm(2_000_000, 4_000_000),
            2_500_000u64,
        ),
        (
            1u8,
            Point::nm(2_000_000, 2_000_000),
            Point::nm(4_000_000, 2_000_000),
            2_500_000u64,
        ),
        (
            2u8,
            Point::nm(2_000_000, 2_000_000),
            Point::nm(2_000_000, 4_000_000),
            2_500_000u64,
        ),
    ] {
        let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let mut c = AstarCounters::default();
        let s = AstarEndpoint {
            pos: start,
            layer_idx,
            tag: 0,
        };
        let t = AstarEndpoint {
            pos: end,
            layer_idx,
            tag: 1,
        };
        let path = run_hybrid_c2_astar(
            &AstarQuery {
                static_idx: &static_idx,
                rails: &rails,
                net: n1,
                active_w: Nm(200_000),
                routable_layers: &[0, 1, 2],
                power_layer_mask: &power_mask,
                sources: &[s],
                targets: &[t],
                params: &params,
            },
            &mut scratch,
            &mut hook,
            &mut c,
        )
        .unwrap();
        assert_eq!(
            path.total_cost_nm, expected_cost,
            "layer {layer_idx} bias mismatch"
        );
    }

    // 4. Same-layer 2-segment dogleg completes in exactly 2 pops (kills t.layer_idx == cur.layer_idx).
    {
        let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let mut c = AstarCounters::default();
        let mut p2 = params;
        p2.max_pops = 2;
        let s = AstarEndpoint {
            pos: Point::nm(2_000_000, 2_000_000),
            layer_idx: 0,
            tag: 0,
        };
        let t = AstarEndpoint {
            pos: Point::nm(3_500_000, 2_300_000),
            layer_idx: 0,
            tag: 1,
        };
        let path = run_hybrid_c2_astar(
            &AstarQuery {
                static_idx: &static_idx,
                rails: &rails,
                net: n1,
                active_w: Nm(200_000),
                routable_layers: &[0],
                power_layer_mask: &power_mask,
                sources: &[s],
                targets: &[t],
                params: &p2,
            },
            &mut scratch,
            &mut hook,
            &mut c,
        )
        .unwrap();
        assert_eq!(path.chain.len(), 3);
        assert_eq!(c.pops, 2);
        assert!(c.pushes >= 2);
    }

    // 5. PopCap returns Err(PopCap) when max_pops == 1 and target != source.
    {
        let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let mut c = AstarCounters::default();
        let mut p1 = params;
        p1.max_pops = 1;
        let res = run_hybrid_c2_astar(
            &AstarQuery {
                static_idx: &static_idx,
                rails: &rails,
                net: n1,
                active_w: Nm(200_000),
                routable_layers: &[0],
                power_layer_mask: &power_mask,
                sources: &[src],
                targets: &[dst],
                params: &p1,
            },
            &mut scratch,
            &mut hook,
            &mut c,
        );
        assert_eq!(res, Err(AstarFailReason::PopCap));
        assert_eq!(c.pops, 1);
    }
}

#[test]
fn astar_walkaround_cross_layer_dogleg_tht_and_via_in_pad_paths() {
    // 1. Static foreign pad blocking direct path forces BOTH dogleg and octilinear walkaround
    //    (pads do not emit corridor rails, and steiner_pitch=50mm disables lattice detours).
    {
        let mut b = Board::builder("walkaround_astar", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(
            DesignRules {
                clearance: Nm(150_000),
                trace_width: Nm(200_000),
                via_diameter: Nm(600_000),
                via_drill: Nm(300_000),
                edge_clearance: Nm(250_000),
                ..DesignRules::default()
            },
        );
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        b.add_smd_rect_pad(
            "BLK_PAD",
            Point::mm(10.0, 10.0),
            Nm::from_mm(4.0),
            Nm::from_mm(4.0),
            LayerId::TOP,
            Some(n2),
        );
        let board = b.build();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let rails = EscapeRails::build(&board);
        let mut scratch = AstarScratch::new();
        let mut dyn_idx =
            CoarseBinGrid::new(board.outline, board.layers.len(), DEFAULT_BIN_SIZE_NM);
        let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let mut params = default_params();
        params.steiner_pitch_nm = 50_000_000;
        params.local_steiner_pitch_nm = 50_000_000;

        // 1a. Dogleg walkaround: (4, 10) -> (16, 10) around pad at (10, 10).
        //     Hugging pad costs < 16mm; detouring to board edge costs > 25mm.
        let mut c = AstarCounters::default();
        let path = run_hybrid_c2_astar(
            &AstarQuery {
                static_idx: &static_idx,
                rails: &rails,
                net: n1,
                active_w: Nm(200_000),
                routable_layers: &[0],
                power_layer_mask: &[false, false],
                sources: &[AstarEndpoint {
                    pos: Point::mm(4.0, 10.0),
                    layer_idx: 0,
                    tag: 0,
                }],
                targets: &[AstarEndpoint {
                    pos: Point::mm(16.0, 10.0),
                    layer_idx: 0,
                    tag: 1,
                }],
                params: &params,
            },
            &mut scratch,
            &mut hook,
            &mut c,
        )
        .unwrap();
        assert!(
            path.total_cost_nm < 16_000_000,
            "expected pad-hugging dogleg walkaround, got cost {}",
            path.total_cost_nm
        );

        // 1b. Octilinear walkaround: source aligned with a corner's exact `x`,
        //     so with max_pops = 1 the vertical segment to that corner MUST be pushed
        //     by the octilinear walkaround branch!
        let pad_env =
            OctEnvelope::from_pad(&board.pads[0], Nm(Nm(200_000).half_ceil().0 + 150_000));
        let oct_corner = pad_env
            .unique_corners()
            .into_iter()
            .find(|p| p.x.0 == pad_env.x_min && p.y.0 < 10_000_000)
            .expect("expected bottom-left corner on pad_env.x_min");
        let mut c2 = AstarCounters::default();
        let mut p_two = params;
        p_two.max_pops = 2;
        let _ = run_hybrid_c2_astar(
            &AstarQuery {
                static_idx: &static_idx,
                rails: &rails,
                net: n1,
                active_w: Nm(200_000),
                routable_layers: &[0],
                power_layer_mask: &[false, false],
                sources: &[AstarEndpoint {
                    pos: Point::nm(oct_corner.x.0, 7_000_000),
                    layer_idx: 0,
                    tag: 0,
                }],
                targets: &[AstarEndpoint {
                    pos: Point::nm(pad_env.x_max, 13_000_000),
                    layer_idx: 0,
                    tag: 1,
                }],
                params: &p_two,
            },
            &mut scratch,
            &mut hook,
            &mut c2,
        );
        assert!(
            scratch
                .best_g
                .contains_key(&(oct_corner.x.0, oct_corner.y.0, 0)),
            "expected octilinear walkaround to push {oct_corner:?}"
        );
    }

    // 2. Cross-layer dogleg where one mid->tp segment is blocked on target layer:
    //    blocked mid must NOT be pushed onto `open`.
    {
        let mut b = Board::builder("cross_layer_dogleg", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        // Block ALL dogleg mid->tp legs on layer 1 (BOTTOM) by placing a foreign pad on (6, 4) -> (10, 6)
        // and (8, 6) -> (10, 6) -> wait: block just one mid (8, 4) -> (10, 6) by placing pad at (9, 5).
        b.add_smd_circle_pad(
            "BLK",
            Point::mm(9.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::BOTTOM,
            Some(n2),
        );
        let board = b.build();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let rails = EscapeRails::build(&board);
        let mut scratch = AstarScratch::new();
        let mut dyn_idx =
            CoarseBinGrid::new(board.outline, board.layers.len(), DEFAULT_BIN_SIZE_NM);
        let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let mut params = default_params();
        params.steiner_pitch_nm = 50_000_000;
        params.local_steiner_pitch_nm = 50_000_000;
        // With max_pops = 1, only the source (4, 4, L0) is expanded.
        // Dogleg mids from (4, 4) to (10, 6) are:
        //   mid0 = (8, 4): (8, 4)->(10, 6) passes through (9, 5) -> BLOCKED on L1!
        //   mid1 = (6, 6): (6, 6)->(10, 6) is CLEAR on L1!
        // Unmutated (`&&`): only mid1 is pushed (plus via + 4 board-edge rails).
        // Mutated (`||`): BOTH mid0 and mid1 are pushed (+1 extra push)!
        let mut c = AstarCounters::default();
        params.max_pops = 2;
        let _ = run_hybrid_c2_astar(
            &AstarQuery {
                static_idx: &static_idx,
                rails: &rails,
                net: n1,
                active_w: Nm(200_000),
                routable_layers: &[0, 1],
                power_layer_mask: &[false, false],
                sources: &[AstarEndpoint {
                    pos: Point::mm(4.0, 4.0),
                    layer_idx: 0,
                    tag: 0,
                }],
                targets: &[AstarEndpoint {
                    pos: Point::mm(10.0, 6.0),
                    layer_idx: 1,
                    tag: 1,
                }],
                params: &params,
            },
            &mut scratch,
            &mut hook,
            &mut c,
        );
        assert!(
            !scratch.best_g.contains_key(&(8_000_000, 4_000_000, 0)),
            "blocked cross-layer dogleg mid (8, 4) should not be emitted"
        );
        assert!(
            scratch.best_g.contains_key(&(6_000_000, 6_000_000, 0)),
            "clear cross-layer dogleg mid (6, 6) should be emitted"
        );
    }

    // 3. THT pad spanning only [TOP, INNER1] on 3-layer board must NOT allow free transition to BOTTOM.
    {
        let mut b =
            Board::builder("tht_partial_span", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(3);
        let n1 = b.add_net("N1");
        b.add_pad(
            "THT1",
            Point::mm(5.0, 5.0),
            PadShape::Circle {
                diameter: Nm::from_mm(1.2),
            },
            0,
            LayerSet::Some(vec![LayerId::TOP, LayerId(1)]),
            Some(n1),
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.6))),
        );
        let board = b.build();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let rails = EscapeRails::build(&board);
        let mut scratch = AstarScratch::new();
        let mut dyn_idx =
            CoarseBinGrid::new(board.outline, board.layers.len(), DEFAULT_BIN_SIZE_NM);
        let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let params = default_params();

        // Free transition TOP -> INNER1 at THT pad: 0 vias, 0 cost!
        let mut c = AstarCounters::default();
        let path_free = run_hybrid_c2_astar(
            &AstarQuery {
                static_idx: &static_idx,
                rails: &rails,
                net: n1,
                active_w: Nm(200_000),
                routable_layers: &[0, 1, 2],
                power_layer_mask: &[false, false, false],
                sources: &[AstarEndpoint {
                    pos: Point::mm(5.0, 5.0),
                    layer_idx: 0,
                    tag: 0,
                }],
                targets: &[AstarEndpoint {
                    pos: Point::mm(5.0, 5.0),
                    layer_idx: 1,
                    tag: 1,
                }],
                params: &params,
            },
            &mut scratch,
            &mut hook,
            &mut c,
        )
        .unwrap();
        assert!(path_free.vias.is_empty());
        assert_eq!(path_free.total_cost_nm, 0);
        assert!(c.pushes >= 2);

        // Transition TOP -> BOTTOM from same THT pad MUST synthesize a via off-pad (cost >= via_cost_nm)!
        let mut c2 = AstarCounters::default();
        let path_via = run_hybrid_c2_astar(
            &AstarQuery {
                static_idx: &static_idx,
                rails: &rails,
                net: n1,
                active_w: Nm(200_000),
                routable_layers: &[0, 1, 2],
                power_layer_mask: &[false, false, false],
                sources: &[AstarEndpoint {
                    pos: Point::mm(5.0, 5.0),
                    layer_idx: 0,
                    tag: 0,
                }],
                targets: &[AstarEndpoint {
                    pos: Point::mm(8.0, 5.0),
                    layer_idx: 2,
                    tag: 1,
                }],
                params: &params,
            },
            &mut scratch,
            &mut hook,
            &mut c2,
        )
        .unwrap();
        assert!(!path_via.vias.is_empty());
        assert!(path_via.total_cost_nm >= params.via_cost_nm);
    }

    // 4. ViaInPad escape: SMD pad with allow_via_in_pad=false must step off pad before dropping via.
    {
        let mut b = Board::builder("via_in_pad_escape", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(
            DesignRules {
                via_in_pad: pcb_core::ViaInPadPolicy::Disallow,
                clearance: Nm(150_000),
                trace_width: Nm(200_000),
                via_diameter: Nm(600_000),
                via_drill: Nm(300_000),
                ..DesignRules::default()
            },
        );
        let n1 = b.add_net("N1");
        b.add_smd_circle_pad(
            "SMD1",
            Point::mm(5.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        let board = b.build();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let rails = EscapeRails::build(&board);
        let mut scratch = AstarScratch::new();
        let mut dyn_idx =
            CoarseBinGrid::new(board.outline, board.layers.len(), DEFAULT_BIN_SIZE_NM);
        let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        let mut params = default_params();
        params.steiner_pitch_nm = 10_000_000;
        params.local_steiner_pitch_nm = 10_000_000;
        let mut c = AstarCounters::default();
        let path = run_hybrid_c2_astar(
            &AstarQuery {
                static_idx: &static_idx,
                rails: &rails,
                net: n1,
                active_w: Nm(200_000),
                routable_layers: &[0, 1],
                power_layer_mask: &[false, false],
                sources: &[AstarEndpoint {
                    pos: Point::mm(5.0, 5.0),
                    layer_idx: 0,
                    tag: 0,
                }],
                targets: &[AstarEndpoint {
                    pos: Point::mm(5.0, 5.0),
                    layer_idx: 1,
                    tag: 1,
                }],
                params: &params,
            },
            &mut scratch,
            &mut hook,
            &mut c,
        )
        .unwrap();
        assert_eq!(path.vias.len(), 1);
        assert_ne!(path.vias[0], Point::mm(5.0, 5.0));
        assert!(c.pushes >= 4);
    }
}

#[test]
fn astar_skips_stale_heap_entries_and_avoids_redundant_via_checks() {
    // 1. Stale heap entry: push (4, 2) with g=7mm (f=11mm), then improve (4, 2) via (4, 4)
    //    to g~4.88mm (f~8.88mm), and penalize reaching (8, 2) so the stale (4, 2) entry
    //    is popped BEFORE (8, 2). With `<`, the stale entry is skipped without incrementing
    //    `counters.pops`.
    struct StaleEntryHook;
    impl DynamicCostHook for StaleEntryHook {
        fn eval_segment(&mut self, seg: Segment, _w: Nm, _l: u8, _net: NetId) -> DynamicEval {
            if seg.start == Point::mm(2.0, 2.0) && seg.end == Point::mm(4.0, 2.0) {
                DynamicEval::Allow {
                    extra_cost_nm: 5_000_000,
                }
            } else if seg.end == Point::mm(8.0, 2.0) {
                DynamicEval::Allow {
                    extra_cost_nm: 10_000_000,
                }
            } else {
                DynamicEval::Allow { extra_cost_nm: 0 }
            }
        }
        fn eval_via(
            &mut self,
            _p: Point,
            _d: Nm,
            _dr: Nm,
            _lo: u8,
            _hi: u8,
            _n: NetId,
        ) -> DynamicEval {
            DynamicEval::Allow { extra_cost_nm: 0 }
        }
    }

    let (board, n1, _) = two_layer_board();
    let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let rails = EscapeRails::build(&board);
    let mut scratch = AstarScratch::new();
    let mut hook = StaleEntryHook;
    let mut params = default_params();
    params.heuristic_weight = 1.0;
    params.steiner_pitch_nm = 2_000_000;
    params.local_steiner_pitch_nm = 2_000_000;
    let mut c = AstarCounters::default();
    let path = run_hybrid_c2_astar(
        &AstarQuery {
            static_idx: &static_idx,
            rails: &rails,
            net: n1,
            active_w: Nm(200_000),
            routable_layers: &[0],
            power_layer_mask: &[false, false],
            sources: &[AstarEndpoint {
                pos: Point::mm(2.0, 2.0),
                layer_idx: 0,
                tag: 0,
            }],
            targets: &[AstarEndpoint {
                pos: Point::mm(8.0, 2.0),
                layer_idx: 0,
                tag: 1,
            }],
            params: &params,
        },
        &mut scratch,
        &mut hook,
        &mut c,
    )
    .unwrap();
    assert_eq!(path.chain.last().copied(), Some((Point::mm(8.0, 2.0), 0)));
    // Every popped state must be unique (stale heap entries skipped), so pops <= best_g.len().
    assert!(
        (c.pops as usize) <= scratch.best_g.len(),
        "stale heap entry was counted as a pop"
    );
    // Tight exact pop count: mutating `<` to `>` pops stale (4, 2) and increments `c.pops`.
    assert_eq!(c.pops, 29);

    // 2. Redundant via check avoidance: block all layer-0 segments so A* MUST drop a via
    //    at (5, 5) to layer 1 and then pop (5, 5, layer 1). Popping (5, 5, layer 1) must
    //    NOT re-invoke `eval_via` at (5, 5) because layer 0 already has lower best_g.
    struct ViaCountHook {
        via_calls_at_src: usize,
    }
    impl DynamicCostHook for ViaCountHook {
        fn eval_segment(
            &mut self,
            _seg: Segment,
            _w: Nm,
            layer_idx: u8,
            _net: NetId,
        ) -> DynamicEval {
            if layer_idx == 0 {
                DynamicEval::Block(None)
            } else {
                DynamicEval::Allow { extra_cost_nm: 0 }
            }
        }
        fn eval_via(
            &mut self,
            pos: Point,
            _d: Nm,
            _dr: Nm,
            _lo: u8,
            _hi: u8,
            _n: NetId,
        ) -> DynamicEval {
            if pos == Point::mm(5.0, 5.0) {
                self.via_calls_at_src += 1;
            }
            DynamicEval::Allow { extra_cost_nm: 0 }
        }
    }

    let mut via_hook = ViaCountHook {
        via_calls_at_src: 0,
    };
    let mut p_via = default_params();
    p_via.steiner_pitch_nm = 50_000_000;
    p_via.local_steiner_pitch_nm = 50_000_000;
    let mut c2 = AstarCounters::default();
    let path_v = run_hybrid_c2_astar(
        &AstarQuery {
            static_idx: &static_idx,
            rails: &rails,
            net: n1,
            active_w: Nm(200_000),
            routable_layers: &[0, 1],
            power_layer_mask: &[false, false],
            sources: &[AstarEndpoint {
                pos: Point::mm(5.0, 5.0),
                layer_idx: 0,
                tag: 0,
            }],
            targets: &[AstarEndpoint {
                pos: Point::mm(7.0, 5.0),
                layer_idx: 1,
                tag: 1,
            }],
            params: &p_via,
        },
        &mut scratch,
        &mut via_hook,
        &mut c2,
    )
    .unwrap();
    assert_eq!(path_v.vias.len(), 1);
    assert_eq!(via_hook.via_calls_at_src, 1);
}

#[test]
fn layer_aware_heuristic_long_range_dogleg_guard_and_via_in_pad_center_guard() {
    use pcb_core::{DesignRules, LayerId, Rect, RouteSeed};

    // 1. Layer-aware heuristic: 2-layer board with sources on L0 & L1 at (2, 5) and target on
    //    L1 at (6, 5). L1 must be popped first (0 vias, 2 pops total).
    let mut b = Board::builder("h_layer", Rect::from_mm(0.0, 0.0, 30.0, 15.0)).rules(DesignRules {
        trace_width: Nm::from_um(200),
        clearance: Nm::from_um(150),
        edge_clearance: Nm::from_um(500),
        via_diameter: Nm::from_um(600),
        via_drill: Nm::from_um(300),
        via_in_pad: pcb_core::ViaInPadPolicy::Disallow,
        ..Default::default()
    });
    let n1 = b.add_net("N1");
    let n_blk = b.add_net("BLK");
    // Put a THT pad at (2, 10) for free-transition heuristic check.
    b.add_tht_pad(
        "T1",
        Point::mm(2.0, 10.0),
        Nm::from_um(1000),
        Nm::from_um(500),
        Some(n1),
    );
    // Put an SMD pad on L0 at (15, 10) for ViaInPad center-guard check.
    b.add_smd_rect_pad(
        "S1",
        Point::mm(15.0, 10.0),
        Nm::from_mm(2.0),
        Nm::from_mm(2.0),
        LayerId::TOP,
        Some(n1),
    );
    // Put a blocking pad at (10, 5) on L0 for long-range dogleg pop>1 check.
    b.add_smd_rect_pad(
        "B1",
        Point::mm(10.0, 5.0),
        Nm::from_mm(1.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n_blk),
    );
    let board = b.build();
    let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let rails = EscapeRails::build(&board);
    let mut scratch = AstarScratch::new();
    let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, 2);
    let params = AstarParams {
        steiner_pitch_nm: 2_000_000,
        local_steiner_pitch_nm: 500_000,
        via_cost_nm: 2_250_000,
        bend_cost_nm: 50_000,
        layer_bias_factor: 0.15,
        power_layer_surcharge_factor: 2.0,
        heuristic_weight: 1.15,
        max_pops: 5_000,
    };

    // 1a. Same-layer target on L1 with sources on L0 & L1: pops L1 first -> 0 vias, 2 pops.
    let mut c1 = AstarCounters::default();
    let mut hook1 = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
    let p1 = run_hybrid_c2_astar(
        &AstarQuery {
            static_idx: &static_idx,
            rails: &rails,
            net: n1,
            active_w: Nm(200_000),
            routable_layers: &[0, 1],
            power_layer_mask: &[false, false],
            sources: &[
                AstarEndpoint {
                    pos: Point::mm(2.0, 5.0),
                    layer_idx: 0,
                    tag: 0,
                },
                AstarEndpoint {
                    pos: Point::mm(2.0, 5.0),
                    layer_idx: 1,
                    tag: 1,
                },
            ],
            targets: &[AstarEndpoint {
                pos: Point::mm(6.0, 5.0),
                layer_idx: 1,
                tag: 0,
            }],
            params: &params,
        },
        &mut scratch,
        &mut hook1,
        &mut c1,
    )
    .unwrap();
    assert!(p1.vias.is_empty());
    assert_eq!(c1.pops, 2);

    // 1b. THT pad at (2, 10) on L0 -> target on L1 at (6, 10): on_tht gives 0 layer penalty
    //     at root, so it transitions immediately at (2, 10) -> 3 pops, 0 vias.
    let mut c1b = AstarCounters::default();
    let mut hook1b = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
    let p1b = run_hybrid_c2_astar(
        &AstarQuery {
            static_idx: &static_idx,
            rails: &rails,
            net: n1,
            active_w: Nm(200_000),
            routable_layers: &[0, 1],
            power_layer_mask: &[false, false],
            sources: &[
                AstarEndpoint {
                    pos: Point::mm(2.0, 10.0),
                    layer_idx: 0,
                    tag: 0,
                },
                AstarEndpoint {
                    pos: Point::mm(2.0, 8.0),
                    layer_idx: 0,
                    tag: 1,
                },
            ],
            targets: &[AstarEndpoint {
                pos: Point::mm(6.0, 10.0),
                layer_idx: 1,
                tag: 0,
            }],
            params: &params,
        },
        &mut scratch,
        &mut hook1b,
        &mut c1b,
    )
    .unwrap();
    assert!(p1b.vias.is_empty());
    assert_eq!(p1b.source_tag, 0);
    assert_eq!(c1b.pops, 3);

    // 2. Long-range (>12 mm) direct dogleg works on pop 1 (2 pops for 20 mm open shot),
    //    and at exact 12.0 mm on pop > 1 is allowed (not skipped by `>`).
    let mut c2 = AstarCounters::default();
    let mut hook2 = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
    let p2 = run_hybrid_c2_astar(
        &AstarQuery {
            static_idx: &static_idx,
            rails: &rails,
            net: n1,
            active_w: Nm(200_000),
            routable_layers: &[1],
            power_layer_mask: &[false, false],
            sources: &[AstarEndpoint {
                pos: Point::mm(2.0, 5.0),
                layer_idx: 1,
                tag: 0,
            }],
            targets: &[AstarEndpoint {
                pos: Point::mm(22.0, 5.0),
                layer_idx: 1,
                tag: 0,
            }],
            params: &params,
        },
        &mut scratch,
        &mut hook2,
        &mut c2,
    )
    .unwrap();
    assert_eq!(p2.chain.len(), 2);
    assert_eq!(c2.pops, 2);

    // Pop 1 blocked at (4, 5) -> (20, 5) (dist 16mm > 12mm); pop 2 at (6, 5) is at 14mm > 12mm
    // so `local_pops > 1` skips long-range dogleg on pop 2 (kills `> -> <` and `> -> ==`).
    let mut c2b = AstarCounters::default();
    let mut hook2b = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
    let p2b = run_hybrid_c2_astar(
        &AstarQuery {
            static_idx: &static_idx,
            rails: &rails,
            net: n1,
            active_w: Nm(200_000),
            routable_layers: &[0],
            power_layer_mask: &[false, false],
            sources: &[AstarEndpoint {
                pos: Point::mm(4.0, 5.0),
                layer_idx: 0,
                tag: 0,
            }],
            targets: &[AstarEndpoint {
                pos: Point::mm(20.0, 5.0),
                layer_idx: 0,
                tag: 0,
            }],
            params: &params,
        },
        &mut scratch,
        &mut hook2b,
        &mut c2b,
    )
    .unwrap();
    assert!(!p2b.chain.is_empty());
    assert_eq!(c2b.pops, 3);

    // Exact 12.0 mm boundary on pop 2: source (4, 3) -> target (18, 5) (dist = 14.828mm > 12mm).
    // Put a single-layer board with a blocker on (4, 3)->(18, 5) doglegs so pop 2 reaches
    // (6, 5) at exact 12.0 mm from (18, 5): `>` allows direct dogleg (3 pops), `>=` skips it!
    let mut b_eq12 =
        Board::builder("eq12", Rect::from_mm(0.0, 0.0, 25.0, 12.0)).rules(DesignRules {
            trace_width: Nm::from_um(200),
            clearance: Nm::from_um(150),
            edge_clearance: Nm::from_um(500),
            via_diameter: Nm::from_um(600),
            via_drill: Nm::from_um(300),
            ..Default::default()
        });
    let neq = b_eq12.add_net("NEQ");
    let nblk2 = b_eq12.add_net("BLK2");
    // Block both doglegs from (4, 3) to (18, 5): dogleg 1 mid=(16, 3), dogleg 2 mid=(6, 5)
    // Put blocker at (10, 3) (blocks (4,3)->(16,3)) and (5, 4) (blocks (4,3)->(6,5)), leaving
    // (4,3)->(4,5)->(6,5) open so (6,5) is at exact 12.0 mm from (18,5)!
    b_eq12.add_smd_rect_pad(
        "X1",
        Point::mm(10.0, 3.0),
        Nm::from_mm(1.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(nblk2),
    );
    b_eq12.add_smd_rect_pad(
        "X2",
        Point::mm(5.0, 4.0),
        Nm::from_um(400),
        Nm::from_um(400),
        LayerId::TOP,
        Some(nblk2),
    );
    let board_eq12 = b_eq12.build();
    let sidx_eq12 = StaticIndex::build(&board_eq12, &RouteSeed::default()).unwrap();
    let rails_eq12 = EscapeRails::build(&board_eq12);
    let mut didx_eq12 = CoarseBinGrid::with_default_bin_size(board_eq12.outline, 2);
    let mut ceq = AstarCounters::default();
    let mut hook_eq = StrictDynamicEvaluator::new(&sidx_eq12, &mut didx_eq12);
    let peq = run_hybrid_c2_astar(
        &AstarQuery {
            static_idx: &sidx_eq12,
            rails: &rails_eq12,
            net: neq,
            active_w: Nm(200_000),
            routable_layers: &[0],
            power_layer_mask: &[false, false],
            sources: &[AstarEndpoint {
                pos: Point::mm(4.0, 3.0),
                layer_idx: 0,
                tag: 0,
            }],
            targets: &[AstarEndpoint {
                pos: Point::mm(18.0, 5.0),
                layer_idx: 0,
                tag: 0,
            }],
            params: &params,
        },
        &mut scratch,
        &mut hook_eq,
        &mut ceq,
    )
    .unwrap();
    assert_eq!(peq.chain.last().copied(), Some((Point::mm(18.0, 5.0), 0)));
    assert_eq!(ceq.pops, 3);

    // 3. ViaInPad center guard: starting at SMD pad S1 center (15.0, 10.0) on L0 with target
    //    directly below at (15.0, 10.0) on L1 uses `via_in_pad_escape_points` in 4 pops;
    //    mutating `!=` to `==` skips `via_in_pad_escape_points` at center and changes pops.
    let mut c3_center = AstarCounters::default();
    let mut hook3c = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
    let vip_params = AstarParams {
        steiner_pitch_nm: 10_000_000,
        local_steiner_pitch_nm: 10_000_000,
        ..params
    };
    let p3c = run_hybrid_c2_astar(
        &AstarQuery {
            static_idx: &static_idx,
            rails: &rails,
            net: n1,
            active_w: Nm(200_000),
            routable_layers: &[0, 1],
            power_layer_mask: &[false, false],
            sources: &[AstarEndpoint {
                pos: Point::mm(15.0, 10.0),
                layer_idx: 0,
                tag: 0,
            }],
            targets: &[AstarEndpoint {
                pos: Point::mm(15.0, 10.0),
                layer_idx: 1,
                tag: 0,
            }],
            params: &vip_params,
        },
        &mut scratch,
        &mut hook3c,
        &mut c3_center,
    )
    .unwrap();
    assert_eq!(p3c.vias.len(), 1);
    // Via-in-pad escape from center puts the via at pad_half(1.0) + via_r(0.3) + 1nm outward snap.
    assert_eq!(
        p3c.vias[0].distance_nm(Point::mm(15.0, 10.0)).round() as i64,
        1_300_001
    );

    // Direct unit checks on dogleg skip & via-in-pad center-escape predicates.
    assert!(!skip_direct_dogleg(
        0,
        Point::mm(0.0, 0.0),
        Point::mm(20.0, 0.0)
    ));
    assert!(!skip_direct_dogleg(
        1,
        Point::mm(0.0, 0.0),
        Point::mm(20.0, 0.0)
    ));
    assert!(!skip_direct_dogleg(
        2,
        Point::mm(0.0, 0.0),
        Point::mm(12.0, 0.0)
    ));
    assert!(skip_direct_dogleg(
        2,
        Point::nm(0, 0),
        Point::nm(12_000_001, 0)
    ));
    assert!(allow_via_in_pad_escape(
        Point::mm(5.0, 5.0),
        Point::mm(5.0, 5.0)
    ));
    assert!(!allow_via_in_pad_escape(
        Point::mm(5.1, 5.0),
        Point::mm(5.0, 5.0)
    ));
}

#[test]
fn trunk_target_helpers_and_astar_plane_trunk_same_layer_and_cross_layer_entry() {
    use pcb_core::{FilledPolygon, Layer, LayerRole};

    // 1. Direct tests for TrunkTarget::contains_point, octilinear_dist_to_rect_nm,
    //    and allow_cross_layer_dogleg_mid.
    let fp = FilledPolygon {
        outer: Polygon::from_rect(Rect::from_mm(10.0, 10.0, 20.0, 20.0)),
        holes: vec![Polygon::from_rect(Rect::from_mm(13.0, 13.0, 17.0, 17.0))],
    };
    let ip = IndexedFilledPolygon::new(&fp);
    let tt = TrunkTarget {
        layer_idx: 1,
        allow_same_layer_entry: false,
        bbox: Rect::from_mm(10.0, 10.0, 20.0, 20.0),
        polys: std::slice::from_ref(&ip),
    };
    assert!(tt.contains_point(Point::mm(11.0, 11.0)));
    assert!(!tt.contains_point(Point::mm(15.0, 15.0))); // inside hole
    assert!(!tt.contains_point(Point::mm(5.0, 5.0))); // outside bbox

    let r = Rect::from_mm(10.0, 10.0, 20.0, 20.0);
    assert_eq!(octilinear_dist_to_rect_nm(Point::mm(15.0, 15.0), r), 0.0);
    assert!((octilinear_dist_to_rect_nm(Point::mm(5.0, 15.0), r) - 5_000_000.0).abs() < 1.0);
    assert!(
        (octilinear_dist_to_rect_nm(Point::mm(5.0, 5.0), r)
            - 5_000_000.0 * std::f64::consts::SQRT_2)
            .abs()
            < 10.0
    );

    assert_eq!(
        trunk_bbox_dist_if_applicable(Point::mm(15.0, 15.0), r, false),
        Some(0.0)
    );
    assert_eq!(
        trunk_bbox_dist_if_applicable(Point::mm(15.0, 15.0), r, true),
        None
    );
    assert!(trunk_bbox_dist_if_applicable(Point::mm(5.0, 15.0), r, true).is_some_and(|d| d > 0.0));
    assert_eq!(
        trunk_heuristic_layer_penalty(1, 1, true, false, 2_250_000),
        0
    );
    assert_eq!(
        trunk_heuristic_layer_penalty(1, 1, false, false, 2_250_000),
        2_250_000
    );
    assert_eq!(
        trunk_heuristic_layer_penalty(1, 0, true, false, 2_250_000),
        2_250_000
    );
    assert_eq!(
        trunk_heuristic_layer_penalty(1, 0, false, true, 2_250_000),
        0
    );

    assert!(is_cross_layer_non_routable_trunk(
        &tt,
        0,
        Point::mm(11.0, 11.0),
        &[0, 2]
    ));
    assert!(!is_cross_layer_non_routable_trunk(
        &tt,
        1,
        Point::mm(11.0, 11.0),
        &[0, 2]
    ));
    assert!(!is_cross_layer_non_routable_trunk(
        &tt,
        0,
        Point::mm(11.0, 11.0),
        &[0, 1, 2]
    ));
    assert!(!is_cross_layer_non_routable_trunk(
        &tt,
        0,
        Point::mm(15.0, 15.0),
        &[0, 2]
    ));

    assert!(allow_cross_layer_dogleg_mid(
        4,
        2,
        0,
        Point::nm(1, 1),
        500_000,
        false
    ));
    assert!(allow_cross_layer_dogleg_mid(
        5,
        1,
        0,
        Point::nm(1, 1),
        500_000,
        true
    ));
    assert!(!allow_cross_layer_dogleg_mid(
        5,
        1,
        0,
        Point::nm(1, 1),
        500_000,
        false
    ));
    assert!(allow_cross_layer_dogleg_mid(
        5,
        2,
        8,
        Point::nm(1, 1),
        500_000,
        true
    ));
    assert!(allow_cross_layer_dogleg_mid(
        5,
        2,
        0,
        Point::nm(500_000, 1_000_000),
        500_000,
        true
    ));
    assert!(!allow_cross_layer_dogleg_mid(
        5,
        2,
        0,
        Point::nm(500_001, 1_000_000),
        500_000,
        true
    ));
    assert!(!allow_cross_layer_dogleg_mid(
        5,
        2,
        0,
        Point::nm(500_000, 1_000_001),
        500_000,
        true
    ));

    // 2. 3-layer board: F.Cu (0, Signal), In1.Cu (1, Power), B.Cu (2, Signal).
    let mut b = Board::builder("astar_trunks", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
        .custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
            Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
        ])
        .rules(DesignRules {
            clearance: Nm(150_000),
            trace_width: Nm(200_000),
            via_diameter: Nm(600_000),
            via_drill: Nm(300_000),
            edge_clearance: Nm(250_000),
            ..Default::default()
        });
    let n1 = b.add_net("N1");
    b.add_tht_pad(
        "T1",
        Point::mm(12.0, 12.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(n1),
    );
    let board = b.build();
    let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let rails = EscapeRails::build(&board);
    let mut dyn_idx = CoarseBinGrid::new(board.outline, 3, DEFAULT_BIN_SIZE_NM);
    let mut scratch = AstarScratch::new();
    let params = default_params();

    // 2a. Cross-layer drop-via into Power PlaneTrunk with empty explicit targets.
    let mut c_drop = AstarCounters::default();
    let mut hook = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
    let p_drop = run_hybrid_c2_astar_with_trunks(
        &AstarQuery {
            static_idx: &static_idx,
            rails: &rails,
            net: n1,
            active_w: Nm(200_000),
            routable_layers: &[0],
            power_layer_mask: &[false, true, false],
            sources: &[AstarEndpoint {
                pos: Point::mm(4.0, 11.0),
                layer_idx: 0,
                tag: 0,
            }],
            targets: &[],
            params: &params,
        },
        std::slice::from_ref(&tt),
        &mut scratch,
        &mut hook,
        &mut c_drop,
    )
    .unwrap();
    assert_eq!(p_drop.target_tag, usize::MAX);
    assert_eq!(p_drop.vias.len(), 1);
    assert!(tt.contains_point(p_drop.vias[0]));
    assert_eq!(p_drop.chain.last().unwrap().1, 1);
    // Must not waste via narrowphase checks on nodes outside the trunk (kills `&&` -> `||`
    // in `any_trunk_beneficial`).
    assert!(
        c_drop.narrowphase.aabb_queries < 40,
        "unexpected extra via queries outside trunk: {}",
        c_drop.narrowphase.aabb_queries
    );

    // 2a-ii. Source inside the hole of `tt` (dist to bbox == 0) with an explicit target
    //        just outside the hole: `has_explicit_targets = !targets.is_empty()` must keep
    //        h_fn guided toward the explicit target (kills `delete !` on `has_explicit_targets`).
    let mut c_hole = AstarCounters::default();
    let mut hook_h = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
    let p_hole = run_hybrid_c2_astar_with_trunks(
        &AstarQuery {
            static_idx: &static_idx,
            rails: &rails,
            net: n1,
            active_w: Nm(200_000),
            routable_layers: &[0],
            power_layer_mask: &[false, true, false],
            sources: &[AstarEndpoint {
                pos: Point::mm(15.0, 15.0),
                layer_idx: 0,
                tag: 0,
            }],
            targets: &[AstarEndpoint {
                pos: Point::mm(18.0, 15.0),
                layer_idx: 1,
                tag: 0,
            }],
            params: &params,
        },
        std::slice::from_ref(&tt),
        &mut scratch,
        &mut hook_h,
        &mut c_hole,
    )
    .unwrap();
    assert_eq!(p_hole.vias.len(), 1);
    assert!(
        c_hole.pops <= 4,
        "expected guided search out of hole in <= 4 pops, got {}",
        c_hole.pops
    );

    // 2a-iii. 5-target cross-layer dogleg where `mid` is a legal non-THT via site
    //         (kills `||` -> `&&` between `tht_layers.contains_key` and `check_via_static`).
    let five_targets = [
        AstarEndpoint {
            pos: Point::mm(9.0, 14.0),
            layer_idx: 2,
            tag: 0,
        },
        AstarEndpoint {
            pos: Point::mm(25.0, 18.0),
            layer_idx: 2,
            tag: 1,
        },
        AstarEndpoint {
            pos: Point::mm(26.0, 18.0),
            layer_idx: 2,
            tag: 2,
        },
        AstarEndpoint {
            pos: Point::mm(27.0, 18.0),
            layer_idx: 2,
            tag: 3,
        },
        AstarEndpoint {
            pos: Point::mm(28.0, 18.0),
            layer_idx: 2,
            tag: 4,
        },
    ];
    let mut c_five = AstarCounters::default();
    let mut hook_5 = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
    let p_five = run_hybrid_c2_astar_with_trunks(
        &AstarQuery {
            static_idx: &static_idx,
            rails: &rails,
            net: n1,
            active_w: Nm(200_000),
            routable_layers: &[0, 2],
            power_layer_mask: &[false, true, false],
            sources: &[AstarEndpoint {
                pos: Point::mm(4.0, 11.0),
                layer_idx: 0,
                tag: 0,
            }],
            targets: &five_targets,
            params: &params,
        },
        &[],
        &mut scratch,
        &mut hook_5,
        &mut c_five,
    )
    .unwrap();
    assert_eq!(p_five.vias.len(), 1);
    assert!(
        c_five.pops <= 4,
        "expected direct cross-layer dogleg mid in <= 4 pops, got {}",
        c_five.pops
    );

    // 2b. Cross-layer non-octilinear dogleg to explicit target on non-routable Power layer 1.
    let mut c_dog = AstarCounters::default();
    let mut hook2 = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
    let p_dog = run_hybrid_c2_astar_with_trunks(
        &AstarQuery {
            static_idx: &static_idx,
            rails: &rails,
            net: n1,
            active_w: Nm(200_000),
            routable_layers: &[0],
            power_layer_mask: &[false, true, false],
            sources: &[AstarEndpoint {
                pos: Point::mm(4.0, 10.5),
                layer_idx: 0,
                tag: 0,
            }],
            targets: &[AstarEndpoint {
                pos: Point::mm(11.0, 12.0),
                layer_idx: 1,
                tag: 7,
            }],
            params: &params,
        },
        std::slice::from_ref(&tt),
        &mut scratch,
        &mut hook2,
        &mut c_dog,
    )
    .unwrap();
    assert_eq!(p_dog.vias.len(), 1);
    assert!(tt.contains_point(p_dog.vias[0]));

    // 2c. Free THT transition from L0 directly into Power PlaneTrunk on L1 (0 vias, 0 cost).
    let mut c_tht = AstarCounters::default();
    let mut hook3 = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
    let p_tht = run_hybrid_c2_astar_with_trunks(
        &AstarQuery {
            static_idx: &static_idx,
            rails: &rails,
            net: n1,
            active_w: Nm(200_000),
            routable_layers: &[0],
            power_layer_mask: &[false, true, false],
            sources: &[AstarEndpoint {
                pos: Point::mm(12.0, 12.0),
                layer_idx: 0,
                tag: 0,
            }],
            targets: &[],
            params: &params,
        },
        std::slice::from_ref(&tt),
        &mut scratch,
        &mut hook3,
        &mut c_tht,
    )
    .unwrap();
    assert!(p_tht.vias.is_empty());
    assert_eq!(p_tht.total_cost_nm, 0);
    assert_eq!(p_tht.chain.last().unwrap().1, 1);

    // 2d. Same-layer direct entry into Signal PlaneTrunk on L0 (0 vias).
    let tt_sig = TrunkTarget {
        layer_idx: 0,
        allow_same_layer_entry: true,
        bbox: Rect::from_mm(10.0, 10.0, 20.0, 20.0),
        polys: std::slice::from_ref(&ip),
    };
    let mut c_same = AstarCounters::default();
    let mut hook4 = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
    let p_same = run_hybrid_c2_astar_with_trunks(
        &AstarQuery {
            static_idx: &static_idx,
            rails: &rails,
            net: n1,
            active_w: Nm(200_000),
            routable_layers: &[0, 2],
            power_layer_mask: &[false, true, false],
            sources: &[AstarEndpoint {
                pos: Point::mm(4.0, 11.0),
                layer_idx: 0,
                tag: 0,
            }],
            targets: &[],
            params: &params,
        },
        &[tt_sig],
        &mut scratch,
        &mut hook4,
        &mut c_same,
    )
    .unwrap();
    assert!(p_same.vias.is_empty());
    assert_eq!(p_same.chain.last().unwrap().1, 0);
    assert!(ip.contains_point(p_same.chain.last().unwrap().0));

    // 2e. Multi-layer (`&[0, 2]`) with both L0 and L2 seeded at (4,4) (so `any_routable_beneficial`
    //     is false) and Power PlaneTrunk `tt` outside (4,4) must NOT run via narrowphase
    //     (kills `is_cross_layer_non_routable_trunk && can_improve` -> `||`).
    let both_src = [
        AstarEndpoint {
            pos: Point::mm(4.0, 4.0),
            layer_idx: 0,
            tag: 0,
        },
        AstarEndpoint {
            pos: Point::mm(4.0, 4.0),
            layer_idx: 2,
            tag: 1,
        },
    ];
    let mut c_no_via = AstarCounters::default();
    let mut hook5 = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
    let p_no_via = run_hybrid_c2_astar_with_trunks(
        &AstarQuery {
            static_idx: &static_idx,
            rails: &rails,
            net: n1,
            active_w: Nm(200_000),
            routable_layers: &[0, 2],
            power_layer_mask: &[false, true, false],
            sources: &both_src,
            targets: &[AstarEndpoint {
                pos: Point::mm(6.0, 4.0),
                layer_idx: 0,
                tag: 0,
            }],
            params: &params,
        },
        std::slice::from_ref(&tt),
        &mut scratch,
        &mut hook5,
        &mut c_no_via,
    )
    .unwrap();
    assert!(p_no_via.vias.is_empty());
    let mut c_base = AstarCounters::default();
    let mut hook5b = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
    let _ = run_hybrid_c2_astar_with_trunks(
        &AstarQuery {
            static_idx: &static_idx,
            rails: &rails,
            net: n1,
            active_w: Nm(200_000),
            routable_layers: &[0, 2],
            power_layer_mask: &[false, true, false],
            sources: &both_src,
            targets: &[AstarEndpoint {
                pos: Point::mm(6.0, 4.0),
                layer_idx: 0,
                tag: 0,
            }],
            params: &params,
        },
        &[],
        &mut scratch,
        &mut hook5b,
        &mut c_base,
    )
    .unwrap();
    assert_eq!(
        c_no_via.narrowphase.aabb_queries,
        c_base.narrowphase.aabb_queries
    );

    // 2f. Multi-target (> 4) cross-layer dogleg mid-point where mid is non-THT but via-legal
    //     (kills `tht_layers.contains_key || check_via_static_counted.is_ok()` -> `&&`).
    let mut bk =
        Board::builder("dogleg_mid_via", Rect::from_mm(0.0, 0.0, 24.0, 24.0)).rules(DesignRules {
            trace_width: Nm::from_um(200),
            clearance: Nm::from_um(150),
            edge_clearance: Nm::from_um(500),
            via_diameter: Nm::from_um(600),
            via_drill: Nm::from_um(300),
            ..Default::default()
        });
    let nk = bk.add_net("K");
    let nb = bk.add_net("BLK");
    // B.Cu pad blocks vias at (2.123, 2.0) while leaving F.Cu clear for dogleg to mid.
    bk.add_smd_rect_pad(
        "BLK_VIA",
        Point::mm(2.123, 2.0),
        Nm::from_um(800),
        Nm::from_um(800),
        LayerId(1),
        Some(nb),
    );
    let board_k = bk.build();
    let si_k = StaticIndex::build(&board_k, &RouteSeed::default()).unwrap();
    let rails_k = EscapeRails::build(&board_k);
    let mut dyn_k = CoarseBinGrid::new(board_k.outline, 2, 1_000_000);
    let mut hook_k = StrictDynamicEvaluator::new(&si_k, &mut dyn_k);
    let mut c_k = AstarCounters::default();
    let params_k = AstarParams {
        max_pops: 5,
        ..params
    };
    let targets_5 = [
        AstarEndpoint {
            pos: Point::mm(6.123, 5.123),
            layer_idx: 1,
            tag: 0,
        },
        AstarEndpoint {
            pos: Point::mm(20.0, 20.0),
            layer_idx: 1,
            tag: 1,
        },
        AstarEndpoint {
            pos: Point::mm(20.0, 21.0),
            layer_idx: 1,
            tag: 2,
        },
        AstarEndpoint {
            pos: Point::mm(21.0, 20.0),
            layer_idx: 1,
            tag: 3,
        },
        AstarEndpoint {
            pos: Point::mm(21.0, 21.0),
            layer_idx: 1,
            tag: 4,
        },
    ];
    let p_k = run_hybrid_c2_astar_with_trunks(
        &AstarQuery {
            static_idx: &si_k,
            rails: &rails_k,
            net: nk,
            active_w: Nm(200_000),
            routable_layers: &[0, 1],
            power_layer_mask: &[false, false],
            sources: &[AstarEndpoint {
                pos: Point::mm(2.123, 2.0),
                layer_idx: 0,
                tag: 0,
            }],
            targets: &targets_5,
            params: &params_k,
        },
        &[],
        &mut scratch,
        &mut hook_k,
        &mut c_k,
    )
    .unwrap();
    assert_eq!(p_k.vias.len(), 1);
}

#[test]
fn partial_layer_tht_walkaround_via_suppression_and_plane_trunk_retention() {
    // 4-layer board: L0(Signal), L1(Power), L2(Signal), L3(Signal)
    let mut b = Board::builder("shape_tht_astar", Rect::from_mm(0.0, 0.0, 24.0, 14.0))
        .custom_layers(vec![
            pcb_core::Layer::with_role(LayerId(0), "F.Cu", pcb_core::LayerRole::Signal),
            pcb_core::Layer::with_role(LayerId(1), "In1.Cu", pcb_core::LayerRole::Power),
            pcb_core::Layer::with_role(LayerId(2), "In2.Cu", pcb_core::LayerRole::Signal),
            pcb_core::Layer::with_role(LayerId(3), "B.Cu", pcb_core::LayerRole::Signal),
        ])
        .rules(DesignRules {
            trace_width: Nm::from_um(200),
            clearance: Nm::from_um(200),
            via_diameter: Nm::from_um(600),
            via_drill: Nm::from_um(300),
            ..Default::default()
        });
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");

    // Same-net partial-layer THT pad on N1 flashed on L0 & L3 only (unflashed on L1 & L2).
    b.add_pad(
        "SELF_THT",
        Point::mm(8.0, 7.0),
        PadShape::Circle {
            diameter: Nm::from_mm(1.2),
        },
        0,
        LayerSet::Some(vec![LayerId(0), LayerId(3)]),
        Some(n1),
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.6))),
    );
    // Foreign partial-layer THT pad on N2 flashed on L0 & L3 only (shape=2.0mm, drill=0.8mm)
    // placed at (14.0, 7.0) right on an In2.Cu (L2) path!
    b.add_pad(
        "FOREIGN_THT",
        Point::mm(14.0, 7.0),
        PadShape::Circle {
            diameter: Nm::from_mm(2.0),
        },
        0,
        LayerSet::Some(vec![LayerId(0), LayerId(3)]),
        Some(n2),
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
    );
    let board = b.build();
    let si = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let rails = EscapeRails::build(&board);
    let mut scratch = AstarScratch::new();
    let mut dyn_grid = CoarseBinGrid::new(board.outline, 4, DEFAULT_BIN_SIZE_NM);
    let params = default_params();

    // 1. Walkaround of FOREIGN_THT on unflashed L2 uses barrel envelope (r=0.4mm + 0.1 + 0.2 = 0.7mm),
    //    succeeds, and never violates narrowphase!
    let mut hook = StrictDynamicEvaluator::new(&si, &mut dyn_grid);
    let mut c1 = AstarCounters::default();
    let p_walk = run_hybrid_c2_astar_with_trunks(
        &AstarQuery {
            static_idx: &si,
            rails: &rails,
            net: n1,
            active_w: Nm::from_um(200),
            routable_layers: &[0, 2, 3],
            power_layer_mask: &[false, true, false, false],
            sources: &[AstarEndpoint {
                pos: Point::mm(11.0, 7.0),
                layer_idx: 2,
                tag: 0,
            }],
            targets: &[AstarEndpoint {
                pos: Point::mm(17.0, 7.0),
                layer_idx: 2,
                tag: 1,
            }],
            params: &params,
        },
        &[],
        &mut scratch,
        &mut hook,
        &mut c1,
    )
    .expect("must walk around foreign unflashed THT barrel on L2");
    assert!(p_walk.vias.is_empty());
    for w in p_walk.chain.windows(2) {
        if w[0].1 == w[1].1 {
            assert!(
                crate::narrowphase::check_segment_static(
                    &si,
                    Segment::new(w[0].0, w[1].0),
                    Nm::from_um(200),
                    w[0].1,
                    n1
                )
                .is_ok(),
                "walkaround segment must clear barrel: {w:?}"
            );
        }
    }

    // 2. Same-net SELF_THT ([L0, L3]): L0 -> L3 transition at SELF_THT is free (0 vias),
    //    whereas L0 -> L2 MUST synthesize a real via (not at SELF_THT)!
    let mut c2 = AstarCounters::default();
    let p_l0_l3 = run_hybrid_c2_astar_with_trunks(
        &AstarQuery {
            static_idx: &si,
            rails: &rails,
            net: n1,
            active_w: Nm::from_um(200),
            routable_layers: &[0, 2, 3],
            power_layer_mask: &[false, true, false, false],
            sources: &[AstarEndpoint {
                pos: Point::mm(8.0, 7.0),
                layer_idx: 0,
                tag: 0,
            }],
            targets: &[AstarEndpoint {
                pos: Point::mm(8.0, 10.0),
                layer_idx: 3,
                tag: 1,
            }],
            params: &params,
        },
        &[],
        &mut scratch,
        &mut hook,
        &mut c2,
    )
    .expect("L0 -> L3 through SELF_THT");
    assert!(
        p_l0_l3.vias.is_empty(),
        "flashed L0 -> L3 through SELF_THT must emit 0 vias: {:?}",
        p_l0_l3
    );

    let mut c3 = AstarCounters::default();
    let p_l0_l2 = run_hybrid_c2_astar_with_trunks(
        &AstarQuery {
            static_idx: &si,
            rails: &rails,
            net: n1,
            active_w: Nm::from_um(200),
            routable_layers: &[0, 2, 3],
            power_layer_mask: &[false, true, false, false],
            sources: &[AstarEndpoint {
                pos: Point::mm(6.0, 7.0),
                layer_idx: 0,
                tag: 0,
            }],
            targets: &[AstarEndpoint {
                pos: Point::mm(8.0, 10.0),
                layer_idx: 2,
                tag: 1,
            }],
            params: &params,
        },
        &[],
        &mut scratch,
        &mut hook,
        &mut c3,
    )
    .expect("L0 -> L2 must route around SELF_THT via real via");
    assert_eq!(
        p_l0_l2.vias.len(),
        1,
        "unflashed L2 cannot transition freely through SELF_THT: {:?}",
        p_l0_l2
    );
    assert_ne!(
        p_l0_l2.vias[0],
        Point::mm(8.0, 7.0),
        "synthesized via must not collide with SELF_THT barrel"
    );

    // 3. Cross-layer PlaneTrunk transition on non-routable Power layer L1 (unflashed on SELF_THT)
    //    is RETAINED: routing from L0 into SELF_THT transitions freely into L1 trunk with 0 vias!
    let trunk_fp =
        pcb_core::FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(4.0, 4.0, 12.0, 10.0)));
    let trunk_ips = [pcb_core::spatial::IndexedFilledPolygon::new(&trunk_fp)];
    let trunk_target = TrunkTarget {
        layer_idx: 1,
        polys: &trunk_ips,
        bbox: Rect::from_mm(4.0, 4.0, 12.0, 10.0),
        allow_same_layer_entry: false,
    };
    let mut c4 = AstarCounters::default();
    let p_trunk = run_hybrid_c2_astar_with_trunks(
        &AstarQuery {
            static_idx: &si,
            rails: &rails,
            net: n1,
            active_w: Nm::from_um(200),
            routable_layers: &[0, 2, 3],
            power_layer_mask: &[false, true, false, false],
            sources: &[AstarEndpoint {
                pos: Point::mm(8.0, 7.0),
                layer_idx: 0,
                tag: 0,
            }],
            targets: &[],
            params: &params,
        },
        &[trunk_target],
        &mut scratch,
        &mut hook,
        &mut c4,
    )
    .expect("flashed L0 -> unflashed Power PlaneTrunk L1 via SELF_THT barrel");
    assert!(
        p_trunk.vias.is_empty(),
        "cross-layer PlaneTrunk transition via SELF_THT must suppress via: {:?}",
        p_trunk
    );
    assert_eq!(p_trunk.chain.last().unwrap().1, 1);

    // 4. Direct truth-table verification of tht_covers_layer_pair & should_suppress_via_at_tht
    //    so unflashed source/target layers and mismatched trunk layers never suppress vias.
    let mut tht_map: FxHashMap<(i64, i64), LayerSet> = FxHashMap::default();
    tht_map.insert(
        (8_000_000, 7_000_000),
        LayerSet::Some(vec![LayerId(0), LayerId(3)]),
    );
    let p_tht = Point::mm(8.0, 7.0);
    let routable = [0u8, 2u8, 3u8];
    // tht_covers_layer_pair requires BOTH layers flashed:
    assert!(tht_covers_layer_pair(&board, &tht_map, p_tht, 0, 3));
    assert!(!tht_covers_layer_pair(&board, &tht_map, p_tht, 0, 2));
    assert!(!tht_covers_layer_pair(&board, &tht_map, p_tht, 2, 0));
    // should_suppress_via_at_tht:
    let trunk_l1 = TrunkTarget {
        layer_idx: 1,
        polys: &trunk_ips,
        bbox: Rect::from_mm(4.0, 4.0, 12.0, 10.0),
        allow_same_layer_entry: false,
    };
    assert!(should_suppress_via_at_tht(
        &board,
        &tht_map,
        &[trunk_l1],
        &routable,
        p_tht,
        0,
        1
    ));
    // Unflashed from_layer (L2) -> flashed to_layer (L0) must NOT suppress via:
    assert!(!should_suppress_via_at_tht(
        &board,
        &tht_map,
        &[],
        &routable,
        p_tht,
        2,
        0
    ));
    // Flashed from_layer (L0) -> unflashed to_layer (L2) when trunk is on L1 (not L2) must NOT suppress:
    let trunk_l1_b = TrunkTarget {
        layer_idx: 1,
        polys: &trunk_ips,
        bbox: Rect::from_mm(4.0, 4.0, 12.0, 10.0),
        allow_same_layer_entry: false,
    };
    assert!(!should_suppress_via_at_tht(
        &board,
        &tht_map,
        &[trunk_l1_b],
        &routable,
        p_tht,
        0,
        2
    ));
}

#[test]
fn astar_inner_pop_loop_polls_cancellation_every_1024_pops() {
    use pcb_core::RouteEvent;
    use std::cell::Cell;
    use std::ops::ControlFlow;

    struct PollCountdownObserver {
        cancel_on_poll: usize,
        polls: Cell<usize>,
    }
    impl RouteObserver for PollCountdownObserver {
        fn on_event(&mut self, _event: RouteEvent) -> ControlFlow<()> {
            ControlFlow::Continue(())
        }
        fn wants_events(&self) -> bool {
            false
        }
        fn is_cancelled(&self) -> bool {
            let n = self.polls.get() + 1;
            self.polls.set(n);
            n >= self.cancel_on_poll
        }
    }

    // Single-layer board with target walled inside a closed keepout ring so A* explores > 2,048 pops.
    let mut b =
        Board::builder("cancel_1024", Rect::from_mm(0.0, 0.0, 60.0, 60.0)).rules(DesignRules {
            trace_width: Nm::from_um(200),
            clearance: Nm::from_um(150),
            edge_clearance: Nm::from_um(300),
            via_diameter: Nm::from_um(600),
            via_drill: Nm::from_um(300),
            ..Default::default()
        });
    let n1 = b.add_net("N1");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(5.0, 30.0),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(55.0, 30.0),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n1),
    );
    // Full-height wall blocking layer 0 completely so search cannot reach P2 on single layer.
    b.add_keepout(
        "WALL",
        Rect::from_mm(30.0, 0.0, 32.0, 60.0),
        LayerSet::Single(LayerId::TOP),
    );
    let board = b.build();
    let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let rails = EscapeRails::build(&board);
    let mut dyn_idx = CoarseBinGrid::new(board.outline, board.layers.len(), DEFAULT_BIN_SIZE_NM);
    let mut scratch = AstarScratch::new();
    let sources = [AstarEndpoint {
        pos: Point::mm(5.0, 30.0),
        layer_idx: 0,
        tag: 0,
    }];
    let targets = [AstarEndpoint {
        pos: Point::mm(55.0, 30.0),
        layer_idx: 0,
        tag: 0,
    }];
    let params = AstarParams {
        steiner_pitch_nm: 500_000,
        local_steiner_pitch_nm: 250_000,
        via_cost_nm: 2_250_000,
        bend_cost_nm: 50_000,
        layer_bias_factor: 0.15,
        power_layer_surcharge_factor: 2.0,
        heuristic_weight: 1.0,
        max_pops: 3_000,
    };

    // 1. Cancelling on the 1st poll triggers at exactly pop 1,024.
    let obs1 = PollCountdownObserver {
        cancel_on_poll: 1,
        polls: Cell::new(0),
    };
    let mut counters1 = AstarCounters::default();
    let mut hook1 = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
    let res1 = run_hybrid_c2_astar_with_trunks_observed(
        &AstarQuery {
            static_idx: &static_idx,
            rails: &rails,
            net: n1,
            active_w: Nm::from_um(200),
            routable_layers: &[0],
            power_layer_mask: &[false, false],
            sources: &sources,
            targets: &targets,
            params: &params,
        },
        &[],
        &mut scratch,
        &mut hook1,
        &mut counters1,
        Some(&obs1),
    );
    assert_eq!(res1, Err(AstarFailReason::Cancelled));
    assert_eq!(counters1.pops, 1_024);
    assert_eq!(obs1.polls.get(), 1);

    // 2. Cancelling on the 2nd poll triggers at exactly pop 2,048.
    let obs2 = PollCountdownObserver {
        cancel_on_poll: 2,
        polls: Cell::new(0),
    };
    let mut counters2 = AstarCounters::default();
    let mut hook2 = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
    let res2 = run_hybrid_c2_astar_with_trunks_observed(
        &AstarQuery {
            static_idx: &static_idx,
            rails: &rails,
            net: n1,
            active_w: Nm::from_um(200),
            routable_layers: &[0],
            power_layer_mask: &[false, false],
            sources: &sources,
            targets: &targets,
            params: &params,
        },
        &[],
        &mut scratch,
        &mut hook2,
        &mut counters2,
        Some(&obs2),
    );
    assert_eq!(res2, Err(AstarFailReason::Cancelled));
    assert_eq!(counters2.pops, 2_048);
    assert_eq!(obs2.polls.get(), 2);

    // 3. Uncancelled observer reaches PopCap (3,000) after 2 polls (1,024 & 2,048).
    let obs_never = PollCountdownObserver {
        cancel_on_poll: usize::MAX,
        polls: Cell::new(0),
    };
    let mut counters3 = AstarCounters::default();
    let mut hook3 = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
    let res3 = run_hybrid_c2_astar_with_trunks_observed(
        &AstarQuery {
            static_idx: &static_idx,
            rails: &rails,
            net: n1,
            active_w: Nm::from_um(200),
            routable_layers: &[0],
            power_layer_mask: &[false, false],
            sources: &sources,
            targets: &targets,
            params: &params,
        },
        &[],
        &mut scratch,
        &mut hook3,
        &mut counters3,
        Some(&obs_never),
    );
    assert_eq!(res3, Err(AstarFailReason::PopCap));
    assert_eq!(counters3.pops, 3_000);
    assert_eq!(obs_never.polls.get(), 2);
}

#[test]
fn walkaround_doglegs_evaluate_both_and_select_cheaper_second_dogleg() {
    // Construct a single-layer board where a static keepout blocks the direct start -> target
    // segment and spawns non-octilinear walkaround corners `wp`. For every walkaround corner,
    // penalize the first `octilinear_doglegs(start, wp)[0]` midpoint heavily while keeping
    // the second midpoint free. Without the early `break;` removed, A* stops after pushing
    // the penalized first dogleg and never evaluates the cheaper second dogleg.
    struct PenalizeFirstDoglegHook {
        start: Point,
        penalized_mids: FxHashSet<Point>,
        penalty_nm: u64,
    }

    impl DynamicCostHook for PenalizeFirstDoglegHook {
        fn eval_segment(
            &mut self,
            seg: Segment,
            _width: Nm,
            _layer_idx: u8,
            _net: NetId,
        ) -> DynamicEval {
            let extra_cost_nm = if (seg.start == self.start
                && self.penalized_mids.contains(&seg.end))
                || self.penalized_mids.contains(&seg.start)
            {
                self.penalty_nm
            } else {
                0
            };
            DynamicEval::Allow { extra_cost_nm }
        }

        fn eval_via(
            &mut self,
            _pos: Point,
            _diameter: Nm,
            _drill: Nm,
            _lo_layer: u8,
            _hi_layer: u8,
            _net: NetId,
        ) -> DynamicEval {
            DynamicEval::Allow { extra_cost_nm: 0 }
        }
    }

    let mut b = Board::builder("both_doglegs", Rect::from_mm(0.0, 0.0, 24.0, 20.0))
        .layers(1)
        .rules(DesignRules {
            trace_width: Nm::from_um(200),
            clearance: Nm::from_um(150),
            edge_clearance: Nm::from_um(300),
            ..Default::default()
        });
    let n1 = b.add_net("N1");
    let start = Point::mm(2.0, 10.0);
    let target = Point::mm(20.0, 10.0);
    b.add_smd_circle_pad("P1", start, Nm::from_um(400), LayerId::TOP, Some(n1));
    b.add_smd_circle_pad("P2", target, Nm::from_um(400), LayerId::TOP, Some(n1));
    b.add_keepout(
        "KO",
        Rect::from_mm(9.0, 8.0, 13.0, 12.0),
        LayerSet::Single(LayerId::TOP),
    );
    let board = b.build();
    let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let rails = EscapeRails::build(&board);

    // Precompute the exact walkaround corners emitted for the keepout and collect every
    // first-dogleg midpoint `octilinear_doglegs(start, wp)[0]` so it incurs a huge surcharge.
    let mut seen = FxHashSet::default();
    let mut walkarounds = Vec::new();
    push_static_blocker_walkaround(
        &static_idx,
        StaticBlocker::Keepout(0),
        Nm::from_um(200),
        n1,
        0,
        &mut seen,
        &mut walkarounds,
    );
    let mut penalized_mids = FxHashSet::default();
    let mut cheap_mids = FxHashSet::default();
    for &(wp, _) in &walkarounds {
        let [m0, m1] = octilinear_doglegs(start, wp);
        if let (Some(first), Some(second)) = (m0, m1) {
            penalized_mids.insert(first);
            cheap_mids.insert(second);
        }
    }
    assert!(
        !penalized_mids.is_empty(),
        "keepout walkaround corners must produce non-octilinear dogleg pairs from start"
    );
    // Ensure the two midpoint sets are disjoint so penalizing first never penalizes second.
    assert!(penalized_mids.is_disjoint(&cheap_mids));

    let penalty_nm = 50_000_000;
    let mut hook = PenalizeFirstDoglegHook {
        start,
        penalized_mids: penalized_mids.clone(),
        penalty_nm,
    };
    let mut scratch = AstarScratch::new();
    let mut counters = AstarCounters::default();
    let params = AstarParams {
        steiner_pitch_nm: 50_000_000,
        local_steiner_pitch_nm: 50_000_000,
        via_cost_nm: 2_250_000,
        bend_cost_nm: 50_000,
        layer_bias_factor: 0.0,
        power_layer_surcharge_factor: 0.0,
        heuristic_weight: 1.0,
        max_pops: 2_000,
    };
    let path = run_hybrid_c2_astar(
        &AstarQuery {
            static_idx: &static_idx,
            rails: &rails,
            net: n1,
            active_w: Nm::from_um(200),
            routable_layers: &[0],
            power_layer_mask: &[false],
            sources: &[AstarEndpoint {
                pos: start,
                layer_idx: 0,
                tag: 0,
            }],
            targets: &[AstarEndpoint {
                pos: target,
                layer_idx: 0,
                tag: 0,
            }],
            params: &params,
        },
        &mut scratch,
        &mut hook,
        &mut counters,
    )
    .expect("walkaround route around keepout must succeed");

    assert!(
        path.total_cost_nm < penalty_nm,
        "A* must pick the unpenalized second walkaround dogleg (cost {} >= penalty {})",
        path.total_cost_nm,
        penalty_nm
    );
    assert!(
        path.chain
            .iter()
            .all(|&(p, _)| !penalized_mids.contains(&p)),
        "winning path must avoid penalized first-dogleg midpoints: {:?}",
        path.chain
    );
    assert!(
        path.chain.iter().any(|&(p, _)| cheap_mids.contains(&p)),
        "winning path should traverse one of the cheaper second-dogleg midpoints: {:?}",
        path.chain
    );
}

#[test]
fn push_static_blocker_walkaround_drill_exceeds_copper_and_locked_via_hole_clr() {
    use pcb_core::{DrillShape, Pad, PadId, PadMaskSides, PadProperty};

    let make_pad =
        |id: u32, layers: LayerSet, copper_offset: Point, diameter_um: i64, drill_um: i64| Pad {
            id: PadId(id),
            name: format!("P{id}"),
            identity: None,
            property: PadProperty::None,
            mask_layers: PadMaskSides::default(),
            position: Point::mm(10.0, 10.0),
            copper_offset,
            shape: PadShape::Circle {
                diameter: Nm::from_um(diameter_um),
            },
            rotation_mdeg: 0,
            layers,
            net: Some(NetId(1)),
            drill: Some(DrillShape::Circle(Nm::from_um(drill_um))),
            zone_connect: None,
            clearance: None,
            die_length: pcb_core::Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        };

    // 1. Pad flashed only on F.Cu (layer 0), queried on B.Cu (layer 1):
    //    `!pad.layers.contains(layer_id)` is true while offset == 0 and drill < copper.
    {
        let (mut board, n1, _) = two_layer_board();
        board.pads.push(make_pad(
            0,
            LayerSet::Single(LayerId::TOP),
            Point::ORIGIN,
            1400,
            800,
        ));
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let mut seen = FxHashSet::default();
        let mut out = Vec::new();
        push_static_blocker_walkaround(
            &static_idx,
            StaticBlocker::Pad(0),
            Nm::from_um(200),
            n1,
            1,
            &mut seen,
            &mut out,
        );
        assert!(
            !out.is_empty(),
            "unflashed THT drill on B.Cu must emit drill walkaround vertices"
        );
    }

    // 2. Pad flashed on F.Cu with non-zero copper_offset and drill_r+drill_clr <= cu_r+clr
    //    (but drill_clr > clr): must emit drill walkaround at drill_clr (kills != -> ==).
    {
        let (mut board, n1, _) = two_layer_board();
        // clr=150um, cu_r=700um -> cu_r+clr=850um.
        // drill_r=400um, min_hole_clr=400um -> drill_r+drill_clr=800um <= 850um (line 987 is false).
        // Without drill_exceeds_copper, from_pad_on_layer inflates drill by clr=150um (x_min ~ 9.35mm).
        // With drill_exceeds_copper, from_pad_drill inflates drill by drill_clr=400um (x_min ~ 9.10mm).
        board.rules.min_hole_clearance = Some(Nm::from_um(400));
        board
            .pads
            .push(make_pad(0, LayerSet::All, Point::mm(2.0, 0.0), 1400, 800));
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let mut seen = FxHashSet::default();
        let mut out = Vec::new();
        push_static_blocker_walkaround(
            &static_idx,
            StaticBlocker::Pad(0),
            Nm::from_um(200),
            n1,
            0,
            &mut seen,
            &mut out,
        );
        let min_x = out.iter().map(|(p, _)| p.x.0).min().unwrap();
        assert!(
            min_x < 9_200_000,
            "offset pad must emit drill walkaround inflated by drill_clr: min_x={min_x}, out={out:?}"
        );
    }

    // 3. Concentric Rect pad on F.Cu: boundary between `drill_r + drill_clr == cu_min_r + clr`
    //    vs `drill_r + drill_clr > cu_min_r + clr` (Rect vs Circle corners distinguish > from >=).
    {
        let (mut board, n1, _) = two_layer_board();
        // clr = 150um, rect height = 1000um -> min_extent/2 = 500um -> cu_min_r + clr = 650um.
        // drill_r = 300um -> min_hole_clr = 350um gives equality (650um == 650um);
        // min_hole_clr = 500um gives strict > (800um > 650um).
        let mut rect_pad = make_pad(0, LayerSet::All, Point::ORIGIN, 1000, 600);
        rect_pad.shape = PadShape::Rect {
            width: Nm::from_um(2000),
            height: Nm::from_um(1000),
        };
        board.pads.push(rect_pad);

        board.rules.min_hole_clearance = Some(Nm::from_um(350));
        let idx_eq = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let mut seen_eq = FxHashSet::default();
        let mut out_eq = Vec::new();
        push_static_blocker_walkaround(
            &idx_eq,
            StaticBlocker::Pad(0),
            Nm::from_um(200),
            n1,
            0,
            &mut seen_eq,
            &mut out_eq,
        );

        board.rules.min_hole_clearance = Some(Nm::from_um(500));
        let idx_gt = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let mut seen_gt = FxHashSet::default();
        let mut out_gt = Vec::new();
        push_static_blocker_walkaround(
            &idx_gt,
            StaticBlocker::Pad(0),
            Nm::from_um(200),
            n1,
            0,
            &mut seen_gt,
            &mut out_gt,
        );

        // At equality only copper envelope (8 corners) is emitted; when strictly > both
        // copper and larger drill envelope are emitted (larger max y along short axis).
        let max_y_eq = out_eq.iter().map(|(p, _)| p.y.0).max().unwrap();
        let max_y_gt = out_gt.iter().map(|(p, _)| p.y.0).max().unwrap();
        assert_eq!(
            out_eq.len(),
            8,
            "equality must not emit extra drill envelope"
        );
        assert!(
            max_y_gt > max_y_eq + 100_000,
            "strictly larger drill clearance must expand walkaround: eq={max_y_eq} gt={max_y_gt}"
        );
    }

    // 4. StaticBlocker::LockedVia with min_hole_clr > 0 vs == 0 (kills > -> ==/< / >=).
    {
        let (mut board, n1, n2) = two_layer_board();
        let seed_via = Via {
            net: n2,
            position: Point::mm(10.0, 10.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(400),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        };
        let mut seed = RouteSeed::default();
        seed.locked_vias.push(seed_via);

        board.rules.min_hole_clearance = Some(Nm::from_um(600));
        let idx_hi = StaticIndex::build(&board, &seed).unwrap();
        let mut seen = FxHashSet::default();
        let mut out = Vec::new();
        push_static_blocker_walkaround(
            &idx_hi,
            StaticBlocker::LockedVia(0),
            Nm::from_um(200),
            n1,
            0,
            &mut seen,
            &mut out,
        );
        // hole_off = 200k + 600k = 800k > cu_off = 300k + 150k = 450k; + half_w=100k -> x_max >= 10.9mm.
        let max_x = out.iter().map(|(p, _)| p.x.0).max().unwrap();
        assert!(
            max_x >= 10_900_000,
            "expected hole_off expansion, got {max_x}"
        );

        // With min_hole_clearance = None (0) and drill > diameter, hole_off must stay 0 (kills > -> >=).
        board.rules.min_hole_clearance = None;
        let mut seed_zero = RouteSeed::default();
        seed_zero.locked_vias.push(Via {
            net: n2,
            position: Point::mm(10.0, 10.0),
            diameter: Nm::ZERO,
            drill: Nm::from_um(800),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        });
        let idx_zero = StaticIndex::build(&board, &seed_zero).unwrap();
        let mut seen0 = FxHashSet::default();
        let mut out0 = Vec::new();
        push_static_blocker_walkaround(
            &idx_zero,
            StaticBlocker::LockedVia(0),
            Nm::from_um(200),
            n1,
            0,
            &mut seen0,
            &mut out0,
        );
        // cu_off = 0 + 150k, + half_w = 100k -> ~10.25mm (if >= 0 were used, hole_off=400k -> ~10.5mm).
        let max_x0 = out0.iter().map(|(p, _)| p.x.0).max().unwrap();
        assert!(
            max_x0 < 10_350_000,
            "min_hole_clr == 0 must not apply hole_off: got {max_x0}"
        );
    }
}

#[test]
fn strict_dynamic_evaluator_hole_clearance_and_hole_to_hole_boundaries() {
    // 1. eval_segment vs dynamic via with min_hole_clearance > 0 and == 0.
    {
        let (mut board, n1, n2) = two_layer_board();
        board.rules.clearance = Nm::from_um(150);
        board.rules.min_hole_clearance = Some(Nm::from_um(500));
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let mut dyn_idx = CoarseBinGrid::new(board.outline, 2, DEFAULT_BIN_SIZE_NM);
        let dv_pos = Point::mm(10.0, 10.0);
        dyn_idx.insert_via(dv_pos, Nm::from_um(600), Nm::from_um(400), 0, 1, n2);
        let mut eval = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);

        // half_w = 100k, dv.r = 300k, dv.drill_r = 200k, clr = 150k, min_hole_clr = 500k.
        // cu_req = 550k, hole_req = 800k.
        let seg_at_800 = Segment::new(
            Point::nm(8_000_000, 10_800_000),
            Point::nm(12_000_000, 10_800_000),
        );
        assert_eq!(
            eval.eval_segment(seg_at_800, Nm::from_um(200), 0, n1),
            DynamicEval::Allow { extra_cost_nm: 0 }
        );
        let seg_at_850 = Segment::new(
            Point::nm(8_000_000, 10_850_000),
            Point::nm(12_000_000, 10_850_000),
        );
        assert_eq!(
            eval.eval_segment(seg_at_850, Nm::from_um(200), 0, n1),
            DynamicEval::Allow { extra_cost_nm: 0 }
        );
        let seg_at_799 = Segment::new(
            Point::nm(8_000_000, 10_799_000),
            Point::nm(12_000_000, 10_799_000),
        );
        let expected_env = OctEnvelope::from_circle(dv_pos, Nm(700_000), Nm(100_000));
        assert_eq!(
            eval.eval_segment(seg_at_799, Nm::from_um(200), 0, n1),
            DynamicEval::Block(Some(expected_env))
        );
    }
    {
        // min_hole_clearance == 0 with drill > diameter (kills > -> >= at lines 133 & 137).
        let (mut board, n1, n2) = two_layer_board();
        board.rules.clearance = Nm::from_um(150);
        board.rules.min_hole_clearance = None;
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let mut dyn_idx = CoarseBinGrid::new(board.outline, 2, DEFAULT_BIN_SIZE_NM);
        let dv_pos = Point::mm(10.0, 10.0);
        dyn_idx.insert_via(dv_pos, Nm::ZERO, Nm::from_um(800), 0, 1, n2);
        let mut eval = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);

        // cu_req = 100k + 0 + 150k = 250k; drill_r + half_w = 500k.
        let seg_ok = Segment::new(
            Point::nm(8_000_000, 10_300_000),
            Point::nm(12_000_000, 10_300_000),
        );
        assert_eq!(
            eval.eval_segment(seg_ok, Nm::from_um(200), 0, n1),
            DynamicEval::Allow { extra_cost_nm: 0 }
        );
        let seg_cu_hit = Segment::new(
            Point::nm(8_000_000, 10_200_000),
            Point::nm(12_000_000, 10_200_000),
        );
        let expected_cu_env = OctEnvelope::from_circle(dv_pos, Nm(150_000), Nm(100_000));
        assert_eq!(
            eval.eval_segment(seg_cu_hit, Nm::from_um(200), 0, n1),
            DynamicEval::Block(Some(expected_cu_env))
        );
    }

    // 2. eval_via vs same-net dynamic via with min_hole_to_hole > 0 (kills line 195 + -> -).
    {
        let (mut board, n1, _) = two_layer_board();
        board.rules.min_hole_to_hole = Some(Nm::from_um(400));
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let mut dyn_idx = CoarseBinGrid::new(board.outline, 2, DEFAULT_BIN_SIZE_NM);
        dyn_idx.insert_via(
            Point::mm(10.0, 10.0),
            Nm::from_um(600),
            Nm::from_um(300),
            0,
            1,
            n1,
        );
        let mut eval = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);

        // min_drill_sep = 150k + 150k + 400k = 700k.
        assert_eq!(
            eval.eval_via(
                Point::nm(10_699_000, 10_000_000),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1
            ),
            DynamicEval::Block(None)
        );
        assert_eq!(
            eval.eval_via(
                Point::nm(10_700_000, 10_000_000),
                Nm::from_um(600),
                Nm::from_um(300),
                0,
                1,
                n1
            ),
            DynamicEval::Allow { extra_cost_nm: 0 }
        );
    }

    // 3. eval_via vs foreign dynamic via: both asymmetric hole-to-copper branches (lines 205-208).
    {
        let (mut board, n1, n2) = two_layer_board();
        board.rules.clearance = Nm::from_um(150);
        board.rules.min_hole_clearance = Some(Nm::from_um(500));
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();

        // Branch A: candidate drill -> foreign via copper dominates (150k + 500k + 500k = 1_150k).
        let mut dyn_a = CoarseBinGrid::new(board.outline, 2, DEFAULT_BIN_SIZE_NM);
        dyn_a.insert_via(
            Point::mm(10.0, 10.0),
            Nm::from_um(1000),
            Nm::from_um(200),
            0,
            1,
            n2,
        );
        let mut eval_a = StrictDynamicEvaluator::new(&static_idx, &mut dyn_a);
        assert_eq!(
            eval_a.eval_via(
                Point::nm(11_149_000, 10_000_000),
                Nm::from_um(400),
                Nm::from_um(300),
                0,
                1,
                n1
            ),
            DynamicEval::Block(None)
        );
        assert_eq!(
            eval_a.eval_via(
                Point::nm(11_150_000, 10_000_000),
                Nm::from_um(400),
                Nm::from_um(300),
                0,
                1,
                n1
            ),
            DynamicEval::Allow { extra_cost_nm: 0 }
        );
        assert_eq!(
            eval_a.eval_via(
                Point::nm(11_200_000, 10_000_000),
                Nm::from_um(400),
                Nm::from_um(300),
                0,
                1,
                n1
            ),
            DynamicEval::Allow { extra_cost_nm: 0 }
        );

        // Branch B: candidate copper -> foreign via drill dominates (500k + 150k + 500k = 1_150k).
        let mut dyn_b = CoarseBinGrid::new(board.outline, 2, DEFAULT_BIN_SIZE_NM);
        dyn_b.insert_via(
            Point::mm(10.0, 10.0),
            Nm::from_um(400),
            Nm::from_um(300),
            0,
            1,
            n2,
        );
        let mut eval_b = StrictDynamicEvaluator::new(&static_idx, &mut dyn_b);
        assert_eq!(
            eval_b.eval_via(
                Point::nm(11_149_000, 10_000_000),
                Nm::from_um(1000),
                Nm::from_um(200),
                0,
                1,
                n1
            ),
            DynamicEval::Block(None)
        );
        assert_eq!(
            eval_b.eval_via(
                Point::nm(11_150_000, 10_000_000),
                Nm::from_um(1000),
                Nm::from_um(200),
                0,
                1,
                n1
            ),
            DynamicEval::Allow { extra_cost_nm: 0 }
        );
    }
    {
        // min_hole_clearance == 0 with candidate drill > diameter (kills line 205 > -> >=).
        let (mut board, n1, n2) = two_layer_board();
        board.rules.clearance = Nm::from_um(150);
        board.rules.min_hole_clearance = None;
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let mut dyn_idx = CoarseBinGrid::new(board.outline, 2, DEFAULT_BIN_SIZE_NM);
        dyn_idx.insert_via(
            Point::mm(10.0, 10.0),
            Nm::from_um(400),
            Nm::from_um(100),
            0,
            1,
            n2,
        );
        let mut eval = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        // drill sep = 300k + 50k = 350k; cu req = 0 + 200k + 150k = 350k; hole term = 300k + 200k = 500k.
        assert_eq!(
            eval.eval_via(
                Point::nm(10_400_000, 10_000_000),
                Nm::ZERO,
                Nm::from_um(600),
                0,
                1,
                n1
            ),
            DynamicEval::Allow { extra_cost_nm: 0 }
        );
    }

    // 4. eval_via vs foreign dynamic track with min_hole_clearance > 0 and == 0 (line 241).
    {
        let (mut board, n1, n2) = two_layer_board();
        board.rules.clearance = Nm::from_um(150);
        board.rules.min_hole_clearance = Some(Nm::from_um(500));
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let mut dyn_idx = CoarseBinGrid::new(board.outline, 2, DEFAULT_BIN_SIZE_NM);
        dyn_idx.insert_track(
            Segment::new(Point::mm(8.0, 10.0), Point::mm(12.0, 10.0)),
            Nm::from_um(200),
            0,
            n2,
        );
        let mut eval = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);

        // dt_hw=100k, via_r=300k, via_drill_r=200k, clr=150k, min_hole_clr=500k.
        // cu_req = 550k, hole_req = 800k.
        assert_eq!(
            eval.eval_via(
                Point::nm(10_000_000, 10_799_000),
                Nm::from_um(600),
                Nm::from_um(400),
                0,
                1,
                n1
            ),
            DynamicEval::Block(None)
        );
        assert_eq!(
            eval.eval_via(
                Point::nm(10_000_000, 10_800_000),
                Nm::from_um(600),
                Nm::from_um(400),
                0,
                1,
                n1
            ),
            DynamicEval::Allow { extra_cost_nm: 0 }
        );
        assert_eq!(
            eval.eval_via(
                Point::nm(10_000_000, 10_850_000),
                Nm::from_um(600),
                Nm::from_um(400),
                0,
                1,
                n1
            ),
            DynamicEval::Allow { extra_cost_nm: 0 }
        );
    }
    {
        // min_hole_clearance == 0 with candidate drill > diameter (kills line 241 > -> >=).
        let (mut board, n1, n2) = two_layer_board();
        board.rules.clearance = Nm::from_um(150);
        board.rules.min_hole_clearance = None;
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let mut dyn_idx = CoarseBinGrid::new(board.outline, 2, DEFAULT_BIN_SIZE_NM);
        dyn_idx.insert_track(
            Segment::new(Point::mm(8.0, 10.0), Point::mm(12.0, 10.0)),
            Nm::from_um(200),
            0,
            n2,
        );
        let mut eval = StrictDynamicEvaluator::new(&static_idx, &mut dyn_idx);
        assert_eq!(
            eval.eval_via(
                Point::nm(10_000_000, 10_300_000),
                Nm::ZERO,
                Nm::from_um(800),
                0,
                1,
                n1
            ),
            DynamicEval::Allow { extra_cost_nm: 0 }
        );
    }
}
