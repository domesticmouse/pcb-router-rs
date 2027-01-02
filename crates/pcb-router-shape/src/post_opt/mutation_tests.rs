use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::{
    Board, DesignRules, FilledPolygon, Layer, LayerId, LayerRole, Nm, Point, Polygon, Rect,
    RouteSeed, Via,
};

use super::cleanup::{merge_collinear_edges, prune_dangling_spurs};
use super::spread::{
    bsearch_slide_limit, run_trace_spreading, triplet_length_nm, triplet_pour_penalty,
    update_edge_endpoints_with_adj,
};
use super::via_min::{
    evaluate_chain_cost_nm, find_promoted_bridge_on_layer, run_via_minimization,
    try_promote_one_via_pair, via_contacts_plane_trunk, via_has_fixed_contact, via_touched_layers,
};
use super::*;

fn test_rules() -> DesignRules {
    DesignRules {
        trace_width: Nm::from_um(200),
        clearance: Nm::from_um(200),
        via_diameter: Nm::from_um(600),
        via_drill: Nm::from_um(300),
        edge_clearance: Nm::from_um(500),
        via_in_pad: pcb_core::ViaInPadPolicy::Disallow,
        ..Default::default()
    }
}

fn opt_cfg<'a>(routable: &'a [u8], power_mask: &'a [bool]) -> PostOptConfig<'a> {
    PostOptConfig {
        enable_via_minimization: true,
        enable_trace_spreading: true,
        via_cost_nm: 2_250_000,
        bend_cost_nm: 50_000,
        layer_bias_factor: 0.15,
        power_layer_surcharge_factor: 2.0,
        steiner_pitch_nm: 2_000_000,
        local_steiner_pitch_nm: 500_000,
        routable_layers: routable,
        power_layer_mask: power_mask,
    }
}

#[test]
fn collinear_negative_coords_and_zero_dot_product() {
    assert!(are_collinear_same_direction(
        Point::mm(5.0, 5.0),
        Point::mm(3.0, 3.0),
        Point::mm(1.0, 1.0)
    ));
    assert!(are_collinear_same_direction(
        Point::mm(0.0, 0.0),
        Point::mm(0.0, 2.0),
        Point::mm(0.0, 5.0)
    ));
    // Zero dot product (p == b) must return false (kills > 0 -> >= 0).
    assert!(!are_collinear_same_direction(
        Point::mm(0.0, 0.0),
        Point::mm(2.0, 0.0),
        Point::mm(2.0, 0.0)
    ));
    // Negative cross / dot check with (a=(1,0), p=(2,0), b=(1,0)).
    assert!(!are_collinear_same_direction(
        Point::mm(1.0, 0.0),
        Point::mm(2.0, 0.0),
        Point::mm(1.0, 0.0)
    ));
}

#[test]
fn bsearch_slide_limit_and_triplet_helpers_exact() {
    // Exact binary search verification (8 steps on 400_000 -> 398_438 when always true).
    let lim = bsearch_slide_limit(400_000, |k| k <= 123_456);
    assert!((121_000..=123_456).contains(&lim), "got {lim}");
    assert_eq!(bsearch_slide_limit(400_000, |_| true), 398_438);
    assert_eq!(bsearch_slide_limit(400_000, |_| false), 0);
    assert_eq!(bsearch_slide_limit(0, |_| true), 0);
    assert_eq!(bsearch_slide_limit(1, |k| k <= 1), 1);

    // triplet_length_nm & triplet_pour_penalty exact sums including zero-length legs.
    let p = Point::mm(2.0, 2.0);
    let a = Point::mm(2.0, 5.0);
    let b = Point::mm(8.0, 5.0);
    let q = Point::mm(8.0, 9.0);
    assert_eq!(triplet_length_nm([p, a, b, q]), 13_000_000);
    assert_eq!(triplet_length_nm([a, a, b, b]), 6_000_000);

    let mut bb = Board::builder("tp", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(test_rules());
    let n1 = bb.add_net("N1");
    let n2 = bb.add_net("N2");
    bb.add_zone(
        n2,
        LayerId::TOP,
        Polygon::new(vec![
            Point::mm(1.0, 1.0),
            Point::mm(10.0, 1.0),
            Point::mm(10.0, 10.0),
            Point::mm(1.0, 10.0),
        ]),
        Nm::from_um(200),
    );
    let board = bb.build();
    let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let pp = PourPenalties::new(&board, &static_idx, 0.40, Nm::ZERO);
    let mut pour_scratch = PourCrossScratch::new();
    // 13mm * 0.40 = 5.2mm = 5_200_000 nm
    assert_eq!(
        triplet_pour_penalty(&pp, &mut pour_scratch, [p, a, b, q], 0, n1),
        5_200_000
    );
    assert_eq!(
        triplet_pour_penalty(&pp, &mut pour_scratch, [a, a, b, b], 0, n1),
        2_400_000
    );
}

#[test]
fn via_plane_trunk_touched_layers_and_fixed_contact_boundaries() {
    let mut bb = Board::builder("via_fixed", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
        .layers(3)
        .rules(test_rules());
    let n1 = bb.add_net("N1");
    let n2 = bb.add_net("N2");
    bb.add_smd_circle_pad(
        "P1",
        Point::mm(4.0, 10.0),
        Nm::from_um(500),
        LayerId(0),
        Some(n1),
    );
    bb.add_smd_circle_pad(
        "P2",
        Point::mm(20.0, 10.0),
        Nm::from_um(500),
        LayerId(0),
        Some(n1),
    );
    let board = bb.build();

    let seed = RouteSeed {
        locked_tracks: vec![
            make_track(
                n1,
                LayerId(1),
                Point::mm(10.0, 10.0),
                Point::mm(14.0, 10.0),
                Nm::from_um(200),
            ),
            make_track(
                n2,
                LayerId(1),
                Point::mm(10.0, 5.0),
                Point::mm(14.0, 5.0),
                Nm::from_um(200),
            ),
        ],
        locked_vias: vec![
            Via {
                net: n1,
                position: Point::mm(16.0, 10.0),
                diameter: Nm::from_um(600),
                drill: Nm::from_um(300),
                start_layer: LayerId(1),
                end_layer: LayerId(2),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            Via {
                net: n2,
                position: Point::mm(16.0, 5.0),
                diameter: Nm::from_um(600),
                drill: Nm::from_um(300),
                start_layer: LayerId(0),
                end_layer: LayerId(2),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ],
        ..Default::default()
    };
    let static_idx = StaticIndex::build(&board, &seed).unwrap();

    let trunk_fp = FilledPolygon::new(
        Polygon::new(vec![
            Point::mm(7.0, 7.0),
            Point::mm(9.0, 7.0),
            Point::mm(9.0, 9.0),
            Point::mm(7.0, 9.0),
        ]),
        Vec::new(),
    );
    let indexed_fp = [IndexedFilledPolygon::new(&trunk_fp)];
    let trunks = [(1u8, indexed_fp.as_slice())];

    // 1. via_contacts_plane_trunk span & containment boundaries.
    assert!(via_contacts_plane_trunk(Point::mm(8.0, 8.0), 0, 2, &trunks));
    assert!(via_contacts_plane_trunk(Point::mm(8.0, 8.0), 1, 1, &trunks));
    assert!(!via_contacts_plane_trunk(
        Point::mm(8.0, 8.0),
        0,
        0,
        &trunks
    ));
    assert!(!via_contacts_plane_trunk(
        Point::mm(8.0, 8.0),
        2,
        2,
        &trunks
    ));
    assert!(!via_contacts_plane_trunk(
        Point::mm(2.0, 2.0),
        0,
        2,
        &trunks
    ));

    // 2. via_touched_layers with locked tracks (same-net vs foreign-net, boundary distance).
    let mk_via = |pos: Point, lo: u8, hi: u8| OptVia {
        via: Via {
            net: n1,
            position: pos,
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId(lo),
            end_layer: LayerId(hi),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        lo_layer: lo,
        hi_layer: hi,
        vid: Some(DynViaId(0)),
    };
    let mut empty_dyn = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
    // At (12, 10) touching same-net locked track on layer 1 (dist = 0 <= 0.4mm).
    let v_lt = mk_via(Point::mm(12.0, 10.0), 0, 2);
    assert_eq!(
        via_touched_layers(&static_idx, &mut empty_dyn, n1, &v_lt),
        vec![1]
    );
    assert!(via_has_fixed_contact(&static_idx, n1, &v_lt, &[]));
    // At (12, 10.39) -> dist = 0.39mm <= 0.1 + 0.3 = 0.4mm -> touches locked track!
    let v_lt_edge = mk_via(Point::mm(12.0, 10.39), 0, 2);
    assert_eq!(
        via_touched_layers(&static_idx, &mut empty_dyn, n1, &v_lt_edge),
        vec![1]
    );
    assert!(via_has_fixed_contact(&static_idx, n1, &v_lt_edge, &[]));
    // At (12, 10.45) -> dist = 0.45mm > 0.4mm -> does NOT touch locked track.
    let v_lt_far = mk_via(Point::mm(12.0, 10.45), 0, 2);
    assert!(via_touched_layers(&static_idx, &mut empty_dyn, n1, &v_lt_far).is_empty());
    assert!(!via_has_fixed_contact(&static_idx, n1, &v_lt_far, &[]));
    // Foreign locked track at (12, 5) -> NOT counted.
    let v_foreign_lt = mk_via(Point::mm(12.0, 5.0), 0, 2);
    assert!(via_touched_layers(&static_idx, &mut empty_dyn, n1, &v_foreign_lt).is_empty());
    assert!(!via_has_fixed_contact(&static_idx, n1, &v_foreign_lt, &[]));
    // Locked track on layer 1 but via span is 0..=0 -> does NOT touch.
    let v_lt_wrong_span = mk_via(Point::mm(12.0, 10.0), 0, 0);
    assert!(!via_has_fixed_contact(
        &static_idx,
        n1,
        &v_lt_wrong_span,
        &[]
    ));
    let v_lt_wrong_span_hi = mk_via(Point::mm(12.0, 10.0), 2, 2);
    assert!(!via_has_fixed_contact(
        &static_idx,
        n1,
        &v_lt_wrong_span_hi,
        &[]
    ));

    // 3. via_has_fixed_contact with same-net pad, PlaneTrunk, and locked via.
    let v_pad = mk_via(Point::mm(4.0, 10.0), 0, 2);
    assert_eq!(
        via_touched_layers(&static_idx, &mut empty_dyn, n1, &v_pad),
        vec![0]
    );
    assert!(via_has_fixed_contact(&static_idx, n1, &v_pad, &[]));

    let v_trunk = mk_via(Point::mm(8.0, 8.0), 0, 2);
    assert!(via_has_fixed_contact(&static_idx, n1, &v_trunk, &trunks));

    // Same-net locked via at (16, 10) spanning 1..=2.
    let v_lv_hit = mk_via(Point::mm(16.5, 10.0), 0, 1); // dist 0.5 <= 0.6, span overlaps at 1
    assert!(via_has_fixed_contact(&static_idx, n1, &v_lv_hit, &[]));
    let v_lv_no_span = mk_via(Point::mm(16.5, 10.0), 0, 0); // span 0..=0 doesn't overlap 1..=2
    assert!(!via_has_fixed_contact(&static_idx, n1, &v_lv_no_span, &[]));
    let v_lv_far = mk_via(Point::mm(16.7, 10.0), 0, 2); // dist 0.7 > 0.6
    assert!(!via_has_fixed_contact(&static_idx, n1, &v_lv_far, &[]));
    // Foreign locked via at (16, 5) -> false.
    let v_lv_foreign = mk_via(Point::mm(16.0, 5.0), 0, 2);
    assert!(!via_has_fixed_contact(&static_idx, n1, &v_lv_foreign, &[]));
}

#[test]
fn shortcutting_dogleg_length_tiebreak_and_multi_segment_via_promotion() {
    // Test:
    // 1) Two-segment L-bend (4,4)->(4,8)->(10,8) has 2 segments; dogleg (4,4)->(8,8)->(10,8)
    //    also has 2 segments (new_segs == old_segs) but strictly shorter wirelength!
    //    A pour zone covers the first dogleg (diag-first vs ortho-first) so the cheaper
    //    second dogleg must win.
    let mut bb =
        Board::builder("dogleg_opt", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).rules(test_rules());
    let n1 = bb.add_net("N1");
    let n2 = bb.add_net("N2");
    bb.add_smd_circle_pad(
        "P1",
        Point::mm(4.0, 4.0),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n1),
    );
    bb.add_smd_circle_pad(
        "P2",
        Point::mm(14.0, 8.0),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n1),
    );
    // Foreign pour covering the ortho-first dogleg (4,4)->(10,4)->(14,8) so diag-first
    // (4,4)->(8,8)->(14,8) has 0 pour penalty while ortho-first has > 0 pour penalty.
    bb.add_zone(
        n2,
        LayerId::TOP,
        Polygon::new(vec![
            Point::mm(6.0, 3.0),
            Point::mm(12.0, 3.0),
            Point::mm(12.0, 5.5),
            Point::mm(6.0, 5.5),
        ]),
        Nm::from_um(200),
    );
    let board = bb.build();
    let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let pp = PourPenalties::new(&board, &static_idx, 0.40, Nm::ZERO);
    let rails = EscapeRails::build(&board);
    let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
    // Insert a foreign dynamic track inside the diagonal shortcut's AABB `[4..8, 4..8]`
    // while staying cleanly clear of `(4,4)->(8,8)->(14,8)` so dyn_candidates & dyn_dist_calls increment.
    let _foreign_tid = grid.insert_track(
        Segment::new(Point::mm(5.0, 7.2), Point::mm(6.0, 7.2)),
        Nm::from_um(200),
        0,
        n2,
    );

    let w = Nm::from_um(200);
    // 2-segment L-bend (4,4)->(4,8)->(14,8): length = 14mm, 0 pour penalty.
    // Diag-first dogleg (4,4)->(8,8)->(14,8): length = 4*sqrt(2)+6 = 11.66mm, 0 pour penalty!
    let mut tracks = vec![
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(4.0, 4.0),
            Point::mm(4.0, 8.0),
            w,
        ),
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(4.0, 8.0),
            Point::mm(14.0, 8.0),
            w,
        ),
    ];
    let mut track_ids: Vec<DynTrackId> = tracks
        .iter()
        .map(|t| grid.insert_track(t.segment(), t.width, 0, n1))
        .collect();
    let mut vias = Vec::new();
    let mut via_ids = Vec::new();
    let mut scratch = AstarScratch::new();
    let mut counters = AstarCounters::default();
    let (mut dc, mut dd) = (0, 0);
    let routable = [0u8, 1u8];
    let power_mask = [false, false];
    let cfg = PostOptConfig {
        enable_via_minimization: false,
        enable_trace_spreading: false,
        ..opt_cfg(&routable, &power_mask)
    };
    let mut ctx = PostOptContext {
        static_idx: &static_idx,
        pour_penalties: &pp,
        rails: &rails,
        dyn_idx: &mut grid,
        scratch: &mut scratch,
        cfg: &cfg,
        counters: &mut counters,
        dyn_candidates: &mut dc,
        dyn_dist_calls: &mut dd,
        observer: None,
    };
    let mut bundle = NetRouteBundle {
        net: n1,
        tracks: &mut tracks,
        track_ids: &mut track_ids,
        vias: &mut vias,
        via_ids: &mut via_ids,
        trunks: &[],
    };
    let stats = optimize_net(&mut ctx, &mut bundle).unwrap();
    assert_eq!(stats.shortcuts_accepted, 1);
    assert_eq!(tracks.len(), 2);
    let wl: f64 = tracks.iter().map(|t| t.length_nm()).sum();
    assert!(
        wl < 12_000_000.0,
        "expected shortened 2-seg dogleg, got {wl}"
    );
    assert!(dc > 0 && dd > 0, "expected dynamic telemetry counters > 0");

    // Now test multi-segment via-pair promotion (bridge on BOT with intermediate vertex)
    // AND direct 2-segment dogleg tie-break in find_promoted_bridge_on_layer, PLUS
    // rejecting promotion when via_cost_nm == 0 and new_cost == old_cost.
    let mut tracks2 = vec![
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(4.0, 4.0),
            Point::mm(4.0, 6.0),
            w,
        ),
        // 2-segment bridge on BOT: (4,6) -> (8,6) -> (14,8) ... make (14,6) -> (14,8)
        make_track(
            n1,
            LayerId::BOTTOM,
            Point::mm(4.0, 6.0),
            Point::mm(10.0, 6.0),
            w,
        ),
        make_track(
            n1,
            LayerId::BOTTOM,
            Point::mm(10.0, 6.0),
            Point::mm(14.0, 10.0),
            w,
        ),
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(14.0, 10.0),
            Point::mm(14.0, 8.0),
            w,
        ),
    ];
    let mut vias2 = vec![
        make_through_via(&board, n1, Point::mm(4.0, 6.0)),
        make_through_via(&board, n1, Point::mm(14.0, 10.0)),
    ];
    let mut grid2 = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
    let mut tids2: Vec<DynTrackId> = tracks2
        .iter()
        .map(|t| {
            let li = resolve_layer_index(&board, t.layer).unwrap();
            grid2.insert_track(t.segment(), t.width, li, n1)
        })
        .collect();
    let mut vids2: Vec<DynViaId> = vias2
        .iter()
        .map(|v| grid2.insert_via(v.position, v.diameter, v.drill, 0, 1, n1))
        .collect();
    let cfg2 = PostOptConfig {
        enable_via_minimization: true,
        enable_trace_spreading: false,
        ..opt_cfg(&routable, &power_mask)
    };
    let mut ctx2 = PostOptContext {
        static_idx: &static_idx,
        pour_penalties: &pp,
        rails: &rails,
        dyn_idx: &mut grid2,
        scratch: &mut scratch,
        cfg: &cfg2,
        counters: &mut counters,
        dyn_candidates: &mut dc,
        dyn_dist_calls: &mut dd,
        observer: None,
    };
    let mut bundle2 = NetRouteBundle {
        net: n1,
        tracks: &mut tracks2,
        track_ids: &mut tids2,
        vias: &mut vias2,
        via_ids: &mut vids2,
        trunks: &[],
    };
    let stats2 = optimize_net(&mut ctx2, &mut bundle2).unwrap();
    assert_eq!(stats2.via_pairs_promoted, 1);
    assert!(vias2.is_empty());
}

#[test]
fn trace_spreading_negative_direction_ubend_rejection_pour_rejection_and_threshold() {
    let w = Nm::from_um(200);
    let routable = [0u8, 1u8];
    let power_mask = [false, false];

    // 1. Negative-direction spreading: obstacle on TOP at y = 5.9mm (min edge 5.4 -> max
    //    legal trace y = 5.1mm), open on BOTTOM down to 4.0mm -> horizontal segment at y = 5.0mm
    //    must slide DOWN to exact midpoint ~4.85mm (d_pos = 100um, d_neg = 400um -> k_mid = -150um).
    {
        let mut bb =
            Board::builder("spread_neg", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).rules(test_rules());
        let n1 = bb.add_net("N1");
        bb.add_smd_circle_pad(
            "P1",
            Point::mm(4.0, 2.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        bb.add_smd_circle_pad(
            "P2",
            Point::mm(16.0, 10.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        // Top obstacle wall at y = 5.9mm (radius 0.5 -> bottom edge 5.4 -> max trace y = 5.1mm)
        bb.add_smd_circle_pad(
            "OBS_T",
            Point::mm(10.0, 5.9),
            Nm::from_mm(1.0),
            LayerId::TOP,
            None,
        );
        // Block diagonal shortcuts so Stage 1 keeps the Z-bend.
        bb.add_smd_circle_pad(
            "OBS_B1",
            Point::mm(6.0, 8.0),
            Nm::from_mm(1.6),
            LayerId::TOP,
            None,
        );
        bb.add_smd_circle_pad(
            "OBS_B2",
            Point::mm(14.0, 2.5),
            Nm::from_mm(1.6),
            LayerId::TOP,
            None,
        );
        let board = bb.build();

        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);
        let rails = EscapeRails::build(&board);
        let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
        let mut edges = vec![
            OptEdge {
                track: make_track(
                    n1,
                    LayerId::TOP,
                    Point::mm(4.0, 2.0),
                    Point::mm(4.0, 5.0),
                    w,
                ),
                layer_idx: 0,
                tid: Some(grid.insert_track(
                    Segment::new(Point::mm(4.0, 2.0), Point::mm(4.0, 5.0)),
                    w,
                    0,
                    n1,
                )),
            },
            OptEdge {
                track: make_track(
                    n1,
                    LayerId::TOP,
                    Point::mm(4.0, 5.0),
                    Point::mm(16.0, 5.0),
                    w,
                ),
                layer_idx: 0,
                tid: Some(grid.insert_track(
                    Segment::new(Point::mm(4.0, 5.0), Point::mm(16.0, 5.0)),
                    w,
                    0,
                    n1,
                )),
            },
            OptEdge {
                track: make_track(
                    n1,
                    LayerId::TOP,
                    Point::mm(16.0, 5.0),
                    Point::mm(16.0, 10.0),
                    w,
                ),
                layer_idx: 0,
                tid: Some(grid.insert_track(
                    Segment::new(Point::mm(16.0, 5.0), Point::mm(16.0, 10.0)),
                    w,
                    0,
                    n1,
                )),
            },
        ];
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let (mut dc, mut dd) = (0, 0);
        let cfg = PostOptConfig {
            enable_via_minimization: false,
            enable_trace_spreading: true,
            ..opt_cfg(&routable, &power_mask)
        };
        let mut ctx = PostOptContext {
            static_idx: &static_idx,
            pour_penalties: &pp,
            rails: &rails,
            dyn_idx: &mut grid,
            scratch: &mut scratch,
            cfg: &cfg,
            counters: &mut counters,
            dyn_candidates: &mut dc,
            dyn_dist_calls: &mut dd,
            observer: None,
        };
        let mut stats = PostOptStats::default();
        run_trace_spreading(&mut ctx, n1, w, &[], &mut edges, &[], &mut stats);
        assert_eq!(stats.spread_moves, 2);
        let horiz = edges
            .iter()
            .find(|e| e.track.start.y == e.track.end.y)
            .unwrap();
        assert!(
            horiz.track.start.y.0 < 4_800_000,
            "expected downward spread < 4_800_000nm across 2 passes, got {}",
            horiz.track.start.y.0
        );
    }

    // 2. Outward U-bend rejection (new_len > old_len) AND pour-penalty regression rejection.
    {
        let mut bb = Board::builder("spread_reject", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
            .rules(test_rules());
        let n1 = bb.add_net("N1");
        let n2 = bb.add_net("N2");
        bb.add_smd_circle_pad(
            "P1",
            Point::mm(4.0, 2.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        bb.add_smd_circle_pad(
            "P2",
            Point::mm(16.0, 2.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        // Obstacle inside the U-bend at (10, 4.1) -> min legal y = 4.9mm; open above ->
        // would want to slide UP, but sliding UP lengthens both vertical legs (U-bend)!
        bb.add_smd_circle_pad(
            "OBS_IN",
            Point::mm(10.0, 4.1),
            Nm::from_mm(1.0),
            LayerId::TOP,
            None,
        );
        // Also add a pour zone just below y = 4.95mm for a second pour-rejection check.
        bb.add_zone(
            n2,
            LayerId::TOP,
            Polygon::new(vec![
                Point::mm(5.0, 5.05),
                Point::mm(15.0, 5.05),
                Point::mm(15.0, 9.0),
                Point::mm(5.0, 9.0),
            ]),
            Nm::from_um(200),
        );
        let board = bb.build();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &static_idx, 0.40, Nm::ZERO);
        let rails = EscapeRails::build(&board);
        let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
        let mut edges = vec![
            OptEdge {
                track: make_track(
                    n1,
                    LayerId::TOP,
                    Point::mm(4.0, 2.0),
                    Point::mm(4.0, 5.0),
                    w,
                ),
                layer_idx: 0,
                tid: Some(grid.insert_track(
                    Segment::new(Point::mm(4.0, 2.0), Point::mm(4.0, 5.0)),
                    w,
                    0,
                    n1,
                )),
            },
            OptEdge {
                track: make_track(
                    n1,
                    LayerId::TOP,
                    Point::mm(4.0, 5.0),
                    Point::mm(16.0, 5.0),
                    w,
                ),
                layer_idx: 0,
                tid: Some(grid.insert_track(
                    Segment::new(Point::mm(4.0, 5.0), Point::mm(16.0, 5.0)),
                    w,
                    0,
                    n1,
                )),
            },
            OptEdge {
                track: make_track(
                    n1,
                    LayerId::TOP,
                    Point::mm(16.0, 5.0),
                    Point::mm(16.0, 2.0),
                    w,
                ),
                layer_idx: 0,
                tid: Some(grid.insert_track(
                    Segment::new(Point::mm(16.0, 5.0), Point::mm(16.0, 2.0)),
                    w,
                    0,
                    n1,
                )),
            },
        ];
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let (mut dc, mut dd) = (0, 0);
        let cfg = opt_cfg(&routable, &power_mask);
        let mut ctx = PostOptContext {
            static_idx: &static_idx,
            pour_penalties: &pp,
            rails: &rails,
            dyn_idx: &mut grid,
            scratch: &mut scratch,
            cfg: &cfg,
            counters: &mut counters,
            dyn_candidates: &mut dc,
            dyn_dist_calls: &mut dd,
            observer: None,
        };
        let mut stats = PostOptStats::default();
        run_trace_spreading(&mut ctx, n1, w, &[], &mut edges, &[], &mut stats);
        assert_eq!(stats.spread_moves, 0, "outward U-bend must not spread");
    }

    // 3. Z-bend blocked from sliding UP purely by ADR-0011 pour-crossing regression.
    {
        let mut bb =
            Board::builder("spread_pour", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).rules(test_rules());
        let n1 = bb.add_net("N1");
        let n2 = bb.add_net("N2");
        bb.add_smd_circle_pad(
            "P1",
            Point::mm(4.0, 2.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        bb.add_smd_circle_pad(
            "P2",
            Point::mm(16.0, 10.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        bb.add_smd_circle_pad(
            "OBS1",
            Point::mm(10.0, 4.1),
            Nm::from_mm(1.0),
            LayerId::TOP,
            None,
        );
        // Penalized pour zone just above y = 5.05mm so sliding UP enters the pour!
        bb.add_zone(
            n2,
            LayerId::TOP,
            Polygon::new(vec![
                Point::mm(5.0, 5.05),
                Point::mm(15.0, 5.05),
                Point::mm(15.0, 9.0),
                Point::mm(5.0, 9.0),
            ]),
            Nm::from_um(200),
        );
        let board = bb.build();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &static_idx, 0.40, Nm::ZERO);
        let rails = EscapeRails::build(&board);
        let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
        let mut edges = vec![
            OptEdge {
                track: make_track(
                    n1,
                    LayerId::TOP,
                    Point::mm(4.0, 2.0),
                    Point::mm(4.0, 5.0),
                    w,
                ),
                layer_idx: 0,
                tid: Some(grid.insert_track(
                    Segment::new(Point::mm(4.0, 2.0), Point::mm(4.0, 5.0)),
                    w,
                    0,
                    n1,
                )),
            },
            OptEdge {
                track: make_track(
                    n1,
                    LayerId::TOP,
                    Point::mm(4.0, 5.0),
                    Point::mm(16.0, 5.0),
                    w,
                ),
                layer_idx: 0,
                tid: Some(grid.insert_track(
                    Segment::new(Point::mm(4.0, 5.0), Point::mm(16.0, 5.0)),
                    w,
                    0,
                    n1,
                )),
            },
            OptEdge {
                track: make_track(
                    n1,
                    LayerId::TOP,
                    Point::mm(16.0, 5.0),
                    Point::mm(16.0, 10.0),
                    w,
                ),
                layer_idx: 0,
                tid: Some(grid.insert_track(
                    Segment::new(Point::mm(16.0, 5.0), Point::mm(16.0, 10.0)),
                    w,
                    0,
                    n1,
                )),
            },
        ];
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let (mut dc, mut dd) = (0, 0);
        let cfg = opt_cfg(&routable, &power_mask);
        let mut ctx = PostOptContext {
            static_idx: &static_idx,
            pour_penalties: &pp,
            rails: &rails,
            dyn_idx: &mut grid,
            scratch: &mut scratch,
            cfg: &cfg,
            counters: &mut counters,
            dyn_candidates: &mut dc,
            dyn_dist_calls: &mut dd,
            observer: None,
        };
        let mut stats = PostOptStats::default();
        run_trace_spreading(&mut ctx, n1, w, &[], &mut edges, &[], &mut stats);
        assert_eq!(
            stats.spread_moves, 0,
            "pour-regressing slide must be rejected"
        );
    }

    // 4. Tiny clearance (< 5um => cap_nm < 10um) early return.
    {
        let mut rules = test_rules();
        rules.clearance = Nm::from_um(4); // cap_nm = 8um < 10um
        let mut bb = Board::builder("tiny_clr", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(rules);
        let n1 = bb.add_net("N1");
        let board = bb.build();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);
        let rails = EscapeRails::build(&board);
        let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
        let mut edges = vec![
            OptEdge {
                track: make_track(
                    n1,
                    LayerId::TOP,
                    Point::mm(4.0, 2.0),
                    Point::mm(4.0, 5.0),
                    w,
                ),
                layer_idx: 0,
                tid: Some(grid.insert_track(
                    Segment::new(Point::mm(4.0, 2.0), Point::mm(4.0, 5.0)),
                    w,
                    0,
                    n1,
                )),
            },
            OptEdge {
                track: make_track(
                    n1,
                    LayerId::TOP,
                    Point::mm(4.0, 5.0),
                    Point::mm(16.0, 5.0),
                    w,
                ),
                layer_idx: 0,
                tid: Some(grid.insert_track(
                    Segment::new(Point::mm(4.0, 5.0), Point::mm(16.0, 5.0)),
                    w,
                    0,
                    n1,
                )),
            },
            OptEdge {
                track: make_track(
                    n1,
                    LayerId::TOP,
                    Point::mm(16.0, 5.0),
                    Point::mm(16.0, 10.0),
                    w,
                ),
                layer_idx: 0,
                tid: Some(grid.insert_track(
                    Segment::new(Point::mm(16.0, 5.0), Point::mm(16.0, 10.0)),
                    w,
                    0,
                    n1,
                )),
            },
        ];
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let (mut dc, mut dd) = (0, 0);
        let cfg = opt_cfg(&routable, &power_mask);
        let mut ctx = PostOptContext {
            static_idx: &static_idx,
            pour_penalties: &pp,
            rails: &rails,
            dyn_idx: &mut grid,
            scratch: &mut scratch,
            cfg: &cfg,
            counters: &mut counters,
            dyn_candidates: &mut dc,
            dyn_dist_calls: &mut dd,
            observer: None,
        };
        let mut stats = PostOptStats::default();
        run_trace_spreading(&mut ctx, n1, w, &[], &mut edges, &[], &mut stats);
        assert_eq!(stats.spread_moves, 0);
    }
}

#[test]
fn evaluate_chain_cost_single_layer_and_three_layer_rank_parity() {
    let mut bb = Board::builder("cost_3l", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
        .custom_layers(vec![
            Layer::new(LayerId(0), "F.Cu"),
            Layer::new(LayerId(1), "In1.Cu"),
            Layer::with_role(LayerId(2), "B.Cu", LayerRole::Power),
        ])
        .rules(test_rules());
    let n1 = bb.add_net("N1");
    let board = bb.build();
    let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);

    // Single-layer: no layer bias surcharge even on vertical segment.
    let r1 = [0u8];
    let p1 = [false];
    let cfg1 = opt_cfg(&r1, &p1);
    let vert = [Point::mm(4.0, 4.0), Point::mm(4.0, 6.0)];
    assert_eq!(evaluate_chain_cost_nm(&cfg1, &pp, &vert, 0, n1), 2_000_000);

    // 3-layer: layer 2 has rank 2 (even -> prefer horiz), so vertical gets +15% bias + 200% power.
    let r3 = [0u8, 1u8, 2u8];
    let p3 = [false, false, true];
    let cfg3 = opt_cfg(&r3, &p3);
    // 2mm * (1 + 0.15 + 2.0) = 6_300_000
    assert_eq!(evaluate_chain_cost_nm(&cfg3, &pp, &vert, 2, n1), 6_300_000);
    // Zero bias & zero power surcharge -> pure 2_000_000.
    let cfg_zero = PostOptConfig {
        layer_bias_factor: 0.0,
        power_layer_surcharge_factor: 0.0,
        ..cfg3
    };
    assert_eq!(
        evaluate_chain_cost_nm(&cfg_zero, &pp, &vert, 2, n1),
        2_000_000
    );

    // Layer 1 (rank 1 = odd -> prefer vertical): horizontal segment gets +15% bias.
    let horiz = [Point::mm(4.0, 4.0), Point::mm(6.0, 4.0)];
    assert_eq!(evaluate_chain_cost_nm(&cfg3, &pp, &horiz, 1, n1), 2_300_000);
}

#[test]
fn mutation_kill_remaining_boundaries() {
    let w = Nm::from_um(200);
    let w_neck = Nm::from_um(120);

    // 1. are_collinear_same_direction: vertical opposite direction kills dy1*dy2 -> dy1+dy2!
    assert!(!are_collinear_same_direction(
        Point::mm(0.0, 0.0),
        Point::mm(0.0, 5.0),
        Point::mm(0.0, 2.0)
    ));

    // 2. bsearch_slide_limit: k <= 4 on max_k = 10 kills hi = mid - 1 -> mid + 1;
    //    k <= 1 on max_k = 257 kills hi = mid - 1 -> mid / 1!
    assert_eq!(bsearch_slide_limit(10, |k| k <= 4), 4);
    assert_eq!(bsearch_slide_limit(257, |k| k <= 1), 1);

    // 2b. compute_net_anchors locked track net filter (kills lt.track.net == net -> !=).
    {
        let mut bb =
            Board::builder("lt_anch", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(test_rules());
        let n1 = bb.add_net("N1");
        let n2 = bb.add_net("N2");
        let board = bb.build();
        let seed = RouteSeed {
            locked_tracks: vec![
                make_track(
                    n1,
                    LayerId::TOP,
                    Point::mm(2.0, 2.0),
                    Point::mm(4.0, 2.0),
                    w,
                ),
                make_track(
                    n2,
                    LayerId::TOP,
                    Point::mm(6.0, 6.0),
                    Point::mm(8.0, 6.0),
                    w,
                ),
            ],
            ..Default::default()
        };
        let si = StaticIndex::build(&board, &seed).unwrap();
        let anchors = compute_net_anchors(&si, n1, w, &[], &[], &[]);
        assert!(anchors.contains(&(Point::mm(2.0, 2.0), 0)));
        assert!(!anchors.contains(&(Point::mm(6.0, 6.0), 0)));
    }

    // 3. compute_net_anchors: PlaneTrunk on layer 1 does NOT anchor an endpoint on layer 0.
    {
        let mut bb =
            Board::builder("trunk_layer", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(test_rules());
        let n1 = bb.add_net("N1");
        let board = bb.build();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let trunk_fp = FilledPolygon::new(
            Polygon::new(vec![
                Point::mm(4.0, 4.0),
                Point::mm(8.0, 4.0),
                Point::mm(8.0, 8.0),
                Point::mm(4.0, 8.0),
            ]),
            Vec::new(),
        );
        let indexed_fp = [IndexedFilledPolygon::new(&trunk_fp)];
        let trunks = [(1u8, indexed_fp.as_slice())]; // layer 1!
        let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
        let tid = dyn_idx.insert_track(
            Segment::new(Point::mm(2.0, 6.0), Point::mm(6.0, 6.0)),
            w,
            0,
            n1,
        );
        let edges = vec![OptEdge {
            track: make_track(
                n1,
                LayerId::TOP,
                Point::mm(2.0, 6.0),
                Point::mm(6.0, 6.0),
                w,
            ),
            layer_idx: 0, // layer 0!
            tid: Some(tid),
        }];
        let anchors = compute_net_anchors(&static_idx, n1, w, &trunks, &edges, &[]);
        assert!(!anchors.contains(&(Point::mm(6.0, 6.0), 0)));
        // Also verify via_touched_layers only returns layer 0 for this edge (kills == -> !=).
        let v = OptVia {
            via: make_through_via(&board, n1, Point::mm(6.0, 6.0)),
            lo_layer: 0,
            hi_layer: 1,
            vid: Some(DynViaId(0)),
        };
        assert_eq!(
            via_touched_layers(&static_idx, &mut dyn_idx, n1, &v),
            vec![0]
        );
    }

    // 4. shortcut_unanchored_chains:
    //    - Already-optimal 2-seg dogleg -> shortcuts_accepted == 0 (kills < -> <= / ==).
    //    - 3-seg same-length chain (4,4)->(4,6)->(8,10)->(12,10) -> 2 segs (kills new_segs < old_segs -> >).
    //    - Chain with blocked i==0, then 2-seg shortcut at i==1, then 2nd shortcut at i==3
    //      (kills i+2 -> i*2, !accepted -> accepted, i += new_segs -> *=, i += 1 -> *=).
    //    - Neckdown stub attached to same pad as chain (kills visited || width != target_width).
    //    - 2-dogleg pour tiebreak where 2nd dogleg beats 1st dogleg (kills key < best -> > / == / <=).
    {
        let mut bb =
            Board::builder("sc_mut", Rect::from_mm(0.0, 0.0, 30.0, 25.0)).rules(test_rules());
        let n1 = bb.add_net("N1");
        let n2 = bb.add_net("N2");
        bb.add_smd_circle_pad(
            "P1",
            Point::mm(4.0, 4.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        bb.add_smd_circle_pad(
            "P2",
            Point::mm(12.0, 10.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        bb.add_smd_circle_pad(
            "P3",
            Point::mm(24.0, 16.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        // Pour zone covering diag-first dogleg (4,4)->(10,10)->(12,10) at (6..8, 6..8)
        // while ortho-first dogleg (4,4)->(4,10)->(12,10) misses it.
        // Wait: octilinear_doglegs((4,4), (12,10)):
        //   diag_first = (10, 10) -> (4,4)->(10,10)->(12,10)
        //   ortho_first = (6, 4) -> (4,4)->(6,4)->(12,10)
        // Put pour covering (8..10, 8..10) so diag_first has pour > 0 and ortho_first has pour == 0!
        bb.add_zone(
            n2,
            LayerId::TOP,
            Polygon::new(vec![
                Point::mm(7.0, 8.0),
                Point::mm(10.0, 8.0),
                Point::mm(10.0, 10.5),
                Point::mm(7.0, 10.5),
            ]),
            Nm::from_um(200),
        );
        let board = bb.build();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &static_idx, 0.40, Nm::ZERO);
        let rails = EscapeRails::build(&board);
        let routable = [0u8, 1u8];
        let power_mask = [false, false];
        let cfg = PostOptConfig {
            enable_via_minimization: false,
            enable_trace_spreading: false,
            ..opt_cfg(&routable, &power_mask)
        };

        // 4a. Already-optimal 2-seg dogleg (4,4)->(6,4)->(12,10): 0 shortcuts accepted!
        {
            let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            let mut tracks = vec![
                make_track(
                    n1,
                    LayerId::TOP,
                    Point::mm(4.0, 4.0),
                    Point::mm(6.0, 4.0),
                    w,
                ),
                make_track(
                    n1,
                    LayerId::TOP,
                    Point::mm(6.0, 4.0),
                    Point::mm(12.0, 10.0),
                    w,
                ),
                // Neckdown stub at P1 (exercises visited || width != target_width).
                make_track(
                    n1,
                    LayerId::TOP,
                    Point::mm(4.0, 4.0),
                    Point::mm(3.0, 4.0),
                    w_neck,
                ),
            ];
            let mut tids: Vec<DynTrackId> = tracks
                .iter()
                .map(|t| grid.insert_track(t.segment(), t.width, 0, n1))
                .collect();
            let (mut vias, mut vids) = (Vec::new(), Vec::new());
            let mut scratch = AstarScratch::new();
            let mut counters = AstarCounters::default();
            let (mut dc, mut dd) = (0, 0);
            let mut ctx = PostOptContext {
                static_idx: &static_idx,
                pour_penalties: &pp,
                rails: &rails,
                dyn_idx: &mut grid,
                scratch: &mut scratch,
                cfg: &cfg,
                counters: &mut counters,
                dyn_candidates: &mut dc,
                dyn_dist_calls: &mut dd,
                observer: None,
            };
            let mut bundle = NetRouteBundle {
                net: n1,
                tracks: &mut tracks,
                track_ids: &mut tids,
                vias: &mut vias,
                via_ids: &mut vids,
                trunks: &[],
            };
            let stats = optimize_net(&mut ctx, &mut bundle).unwrap();
            assert_eq!(stats.shortcuts_accepted, 0);
        }

        // 4b-exact: 3-seg EXACT same-length chain (4,4)->(6,4)->(10,8)->(12,8) -> 2-seg
        //           diag_first (4,4)->(8,8)->(12,8) (kills new_segs < old_segs -> > AND
        //           equal-cost tiebreak key < best -> <=!).
        {
            let mut bb_eq =
                Board::builder("sc_eq", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(test_rules());
            let eq1 = bb_eq.add_net("EQ1");
            bb_eq.add_smd_circle_pad(
                "P1",
                Point::mm(4.0, 4.0),
                Nm::from_um(500),
                LayerId::TOP,
                Some(eq1),
            );
            bb_eq.add_smd_circle_pad(
                "P2",
                Point::mm(12.0, 8.0),
                Nm::from_um(500),
                LayerId::TOP,
                Some(eq1),
            );
            let b_eq = bb_eq.build();
            let si_eq = StaticIndex::build(&b_eq, &RouteSeed::default()).unwrap();
            let pp_eq = PourPenalties::new(&b_eq, &si_eq, 0.0, Nm::ZERO);
            let rails_eq = EscapeRails::build(&b_eq);
            let mut grid = CoarseBinGrid::with_default_bin_size(b_eq.outline, 2);
            let mut tracks = vec![
                make_track(
                    eq1,
                    LayerId::TOP,
                    Point::mm(4.0, 4.0),
                    Point::mm(6.0, 4.0),
                    w,
                ),
                make_track(
                    eq1,
                    LayerId::TOP,
                    Point::mm(6.0, 4.0),
                    Point::mm(10.0, 8.0),
                    w,
                ),
                make_track(
                    eq1,
                    LayerId::TOP,
                    Point::mm(10.0, 8.0),
                    Point::mm(12.0, 8.0),
                    w,
                ),
            ];
            let mut tids: Vec<DynTrackId> = tracks
                .iter()
                .map(|t| grid.insert_track(t.segment(), t.width, 0, eq1))
                .collect();
            let (mut vias, mut vids) = (Vec::new(), Vec::new());
            let mut scratch = AstarScratch::new();
            let mut counters = AstarCounters::default();
            let (mut dc, mut dd) = (0, 0);
            let mut ctx = PostOptContext {
                static_idx: &si_eq,
                pour_penalties: &pp_eq,
                rails: &rails_eq,
                dyn_idx: &mut grid,
                scratch: &mut scratch,
                cfg: &cfg,
                counters: &mut counters,
                dyn_candidates: &mut dc,
                dyn_dist_calls: &mut dd,
                observer: None,
            };
            let mut bundle = NetRouteBundle {
                net: eq1,
                tracks: &mut tracks,
                track_ids: &mut tids,
                vias: &mut vias,
                via_ids: &mut vids,
                trunks: &[],
            };
            let stats = optimize_net(&mut ctx, &mut bundle).unwrap();
            assert_eq!(stats.shortcuts_accepted, 1);
            assert_eq!(tracks.len(), 2);
            // Equal-cost tie-break must pick diag_first midpoint (8,8), NOT ortho_first (8,4)!
            assert!(
                tracks
                    .iter()
                    .any(|t| t.end == Point::mm(8.0, 8.0) || t.start == Point::mm(8.0, 8.0)),
                "expected diag_first midpoint (8,8), got {tracks:?}"
            );
        }

        // 4b. 3-seg same-length chain (4,4)->(4,6)->(8,10)->(12,10) crossing pour on (8,10)->(12,10):
        //     Both doglegs have new_segs=2 < old_segs=3, same length, diag_first has pour > 0
        //     (still <= old_pour), ortho_first (4,4)->(6,4)->(12,10) has pour == 0 -> ortho_first MUST win!
        {
            let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            let mut tracks = vec![
                make_track(
                    n1,
                    LayerId::TOP,
                    Point::mm(4.0, 4.0),
                    Point::mm(4.0, 6.0),
                    w,
                ),
                make_track(
                    n1,
                    LayerId::TOP,
                    Point::mm(4.0, 6.0),
                    Point::mm(8.0, 10.0),
                    w,
                ),
                make_track(
                    n1,
                    LayerId::TOP,
                    Point::mm(8.0, 10.0),
                    Point::mm(12.0, 10.0),
                    w,
                ),
            ];
            let mut tids: Vec<DynTrackId> = tracks
                .iter()
                .map(|t| grid.insert_track(t.segment(), t.width, 0, n1))
                .collect();
            let (mut vias, mut vids) = (Vec::new(), Vec::new());
            let mut scratch = AstarScratch::new();
            let mut counters = AstarCounters::default();
            let (mut dc, mut dd) = (0, 0);
            let mut ctx = PostOptContext {
                static_idx: &static_idx,
                pour_penalties: &pp,
                rails: &rails,
                dyn_idx: &mut grid,
                scratch: &mut scratch,
                cfg: &cfg,
                counters: &mut counters,
                dyn_candidates: &mut dc,
                dyn_dist_calls: &mut dd,
                observer: None,
            };
            let mut bundle = NetRouteBundle {
                net: n1,
                tracks: &mut tracks,
                track_ids: &mut tids,
                vias: &mut vias,
                via_ids: &mut vids,
                trunks: &[],
            };
            let stats = optimize_net(&mut ctx, &mut bundle).unwrap();
            assert_eq!(stats.shortcuts_accepted, 1);
            assert_eq!(tracks.len(), 2);
            let total_pour: u64 = tracks
                .iter()
                .map(|t| pp.pour_cross_penalty_nm(t.segment(), 0, n1))
                .sum();
            assert_eq!(total_pour, 0, "ortho_first (0 pour) must beat diag_first");
        }

        // 4c. Blocked at i==0, then 2-seg shortcut at i==1 (new_segs=2 -> i becomes 3),
        //     then 2nd shortcut at i==3 (exercises !accepted, i+=1, i+=new_segs, i+2).
        {
            let mut bb2 =
                Board::builder("sc_multi", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).rules(test_rules());
            let m1 = bb2.add_net("M1");
            bb2.add_smd_circle_pad(
                "A",
                Point::mm(2.0, 2.0),
                Nm::from_um(500),
                LayerId::TOP,
                Some(m1),
            );
            bb2.add_smd_circle_pad(
                "B",
                Point::mm(24.0, 14.0),
                Nm::from_um(500),
                LayerId::TOP,
                Some(m1),
            );
            // Obstacle wall blocking ALL shortcuts starting from A(2,2) to pts[2..]!
            bb2.add_smd_circle_pad(
                "W1",
                Point::mm(4.5, 4.5),
                Nm::from_mm(2.0),
                LayerId::TOP,
                None,
            );
            bb2.add_smd_circle_pad(
                "W2",
                Point::mm(4.5, 2.0),
                Nm::from_mm(2.0),
                LayerId::TOP,
                None,
            );
            bb2.add_smd_circle_pad(
                "W3",
                Point::mm(7.0, 5.5),
                Nm::from_mm(2.0),
                LayerId::TOP,
                None,
            );
            // Block shortcuts from (2,8) past (12,8) via W4(15,8) & W5(8,14), while allowing
            // i=1: (2,8)->(12,8) (1 seg), then i=2: (12,8)->(18,14)->(24,14) (2 segs)!
            bb2.add_smd_circle_pad(
                "W4",
                Point::mm(8.0, 14.0),
                Nm::from_mm(1.5),
                LayerId::TOP,
                None,
            );
            bb2.add_smd_circle_pad(
                "W5",
                Point::mm(15.0, 8.0),
                Nm::from_mm(1.5),
                LayerId::TOP,
                None,
            );
            let b2 = bb2.build();
            let si2 = StaticIndex::build(&b2, &RouteSeed::default()).unwrap();
            let pp2 = PourPenalties::new(&b2, &si2, 0.0, Nm::ZERO);
            let rails2 = EscapeRails::build(&b2);
            let mut grid = CoarseBinGrid::with_default_bin_size(b2.outline, 2);
            let mut tracks = vec![
                make_track(
                    m1,
                    LayerId::TOP,
                    Point::mm(2.0, 2.0),
                    Point::mm(2.0, 8.0),
                    w,
                ),
                make_track(
                    m1,
                    LayerId::TOP,
                    Point::mm(2.0, 8.0),
                    Point::mm(6.0, 12.0),
                    w,
                ),
                make_track(
                    m1,
                    LayerId::TOP,
                    Point::mm(6.0, 12.0),
                    Point::mm(12.0, 12.0),
                    w,
                ),
                make_track(
                    m1,
                    LayerId::TOP,
                    Point::mm(12.0, 12.0),
                    Point::mm(12.0, 8.0),
                    w,
                ),
                make_track(
                    m1,
                    LayerId::TOP,
                    Point::mm(12.0, 8.0),
                    Point::mm(16.0, 4.0),
                    w,
                ),
                make_track(
                    m1,
                    LayerId::TOP,
                    Point::mm(16.0, 4.0),
                    Point::mm(24.0, 4.0),
                    w,
                ),
                make_track(
                    m1,
                    LayerId::TOP,
                    Point::mm(24.0, 4.0),
                    Point::mm(24.0, 14.0),
                    w,
                ),
            ];
            let mut tids: Vec<DynTrackId> = tracks
                .iter()
                .map(|t| grid.insert_track(t.segment(), t.width, 0, m1))
                .collect();
            let (mut vias, mut vids) = (Vec::new(), Vec::new());
            let mut scratch = AstarScratch::new();
            let mut counters = AstarCounters::default();
            let (mut dc, mut dd) = (0, 0);
            let mut ctx = PostOptContext {
                static_idx: &si2,
                pour_penalties: &pp2,
                rails: &rails2,
                dyn_idx: &mut grid,
                scratch: &mut scratch,
                cfg: &cfg,
                counters: &mut counters,
                dyn_candidates: &mut dc,
                dyn_dist_calls: &mut dd,
                observer: None,
            };
            let mut bundle = NetRouteBundle {
                net: m1,
                tracks: &mut tracks,
                track_ids: &mut tids,
                vias: &mut vias,
                via_ids: &mut vids,
                trunks: &[],
            };
            let stats = optimize_net(&mut ctx, &mut bundle).unwrap();
            assert!(
                stats.shortcuts_accepted >= 2,
                "expected >=2 shortcuts, got {}",
                stats.shortcuts_accepted
            );
        }

        // 4d. Exact i == 3, pts.len() == 6 test: i=0,1,2 are blocked, i=3 shortcuts
        //     (12,12)->(18,12)->(18,18) into 1-seg (12,12)->(18,18).
        //     Since 3+2=5 < 6 while 3*2=6 >= 6, this kills BOTH `i+2 -> i*2` mutants!
        {
            let mut bb3 =
                Board::builder("sc_i3", Rect::from_mm(0.0, 0.0, 30.0, 25.0)).rules(test_rules());
            let k1 = bb3.add_net("K1");
            bb3.add_smd_circle_pad(
                "P1",
                Point::mm(2.0, 2.0),
                Nm::from_um(500),
                LayerId::TOP,
                Some(k1),
            );
            bb3.add_smd_circle_pad(
                "P2",
                Point::mm(18.0, 18.0),
                Nm::from_um(500),
                LayerId::TOP,
                Some(k1),
            );
            // Block shortcuts from i=0 (2,2) and i=1 (2,10).
            bb3.add_smd_circle_pad(
                "B0A",
                Point::mm(5.0, 5.0),
                Nm::from_mm(2.0),
                LayerId::TOP,
                None,
            );
            bb3.add_smd_circle_pad(
                "B0B",
                Point::mm(5.0, 2.0),
                Nm::from_mm(2.0),
                LayerId::TOP,
                None,
            );
            bb3.add_smd_circle_pad(
                "B1A",
                Point::mm(8.0, 10.0),
                Nm::from_mm(2.0),
                LayerId::TOP,
                None,
            );
            bb3.add_smd_circle_pad(
                "B1B",
                Point::mm(6.0, 12.0),
                Nm::from_mm(1.2),
                LayerId::TOP,
                None,
            );
            bb3.add_smd_circle_pad(
                "B1C",
                Point::mm(4.0, 16.0),
                Nm::from_mm(1.2),
                LayerId::TOP,
                None,
            );
            // Block shortcuts from i=2 (8,16) to (18,12) and (18,18), leaving (12,12)->(18,18) clear!
            bb3.add_smd_circle_pad(
                "B2A",
                Point::mm(12.0, 18.0),
                Nm::from_mm(1.0),
                LayerId::TOP,
                None,
            );
            bb3.add_smd_circle_pad(
                "B2B",
                Point::mm(13.5, 16.5),
                Nm::from_mm(1.0),
                LayerId::TOP,
                None,
            );
            let b3 = bb3.build();
            let si3 = StaticIndex::build(&b3, &RouteSeed::default()).unwrap();
            let pp3 = PourPenalties::new(&b3, &si3, 0.0, Nm::ZERO);
            let rails3 = EscapeRails::build(&b3);
            let mut grid = CoarseBinGrid::with_default_bin_size(b3.outline, 2);
            let mut tracks = vec![
                make_track(
                    k1,
                    LayerId::TOP,
                    Point::mm(2.0, 2.0),
                    Point::mm(2.0, 10.0),
                    w,
                ),
                make_track(
                    k1,
                    LayerId::TOP,
                    Point::mm(2.0, 10.0),
                    Point::mm(8.0, 16.0),
                    w,
                ),
                make_track(
                    k1,
                    LayerId::TOP,
                    Point::mm(8.0, 16.0),
                    Point::mm(12.0, 12.0),
                    w,
                ),
                make_track(
                    k1,
                    LayerId::TOP,
                    Point::mm(12.0, 12.0),
                    Point::mm(18.0, 12.0),
                    w,
                ),
                make_track(
                    k1,
                    LayerId::TOP,
                    Point::mm(18.0, 12.0),
                    Point::mm(18.0, 18.0),
                    w,
                ),
            ];
            let mut tids: Vec<DynTrackId> = tracks
                .iter()
                .map(|t| grid.insert_track(t.segment(), t.width, 0, k1))
                .collect();
            let (mut vias, mut vids) = (Vec::new(), Vec::new());
            let mut scratch = AstarScratch::new();
            let mut counters = AstarCounters::default();
            let (mut dc, mut dd) = (0, 0);
            let mut ctx = PostOptContext {
                static_idx: &si3,
                pour_penalties: &pp3,
                rails: &rails3,
                dyn_idx: &mut grid,
                scratch: &mut scratch,
                cfg: &cfg,
                counters: &mut counters,
                dyn_candidates: &mut dc,
                dyn_dist_calls: &mut dd,
                observer: None,
            };
            let mut bundle = NetRouteBundle {
                net: k1,
                tracks: &mut tracks,
                track_ids: &mut tids,
                vias: &mut vias,
                via_ids: &mut vids,
                trunks: &[],
            };
            let stats = optimize_net(&mut ctx, &mut bundle).unwrap();
            assert_eq!(stats.shortcuts_accepted, 1);
            assert!(
                tracks.iter().any(|t| (t.start == Point::mm(12.0, 12.0)
                    && t.end == Point::mm(18.0, 18.0))
                    || (t.start == Point::mm(18.0, 18.0) && t.end == Point::mm(12.0, 12.0))),
                "expected i=3 shortcut (12,12)->(18,18), got {tracks:?}"
            );
        }
    }

    // 5. Via minimization:
    //    - 2 via pairs (4 vias) -> both promoted (kills delete ! in run_via_minimization).
    //    - Equal cost (via_cost_nm == 0, layer_bias == 0) -> NOT promoted (kills < -> <=).
    //    - 2-dogleg direct promotion pour tiebreak (kills < -> ==/<=/> in find_promoted_bridge_on_layer).
    //    - A* fallback promotion with nearby dynamic track -> dc > 0 && dd > 0 (kills += -> *=/-=).
    //    - Non-matching layer pair / b_deg_b == 2 -> NOT promoted (kills || -> && in try_promote_one_via_pair).
    {
        let mut bb = Board::builder("via_mut", Rect::from_mm(0.0, 0.0, 40.0, 20.0))
            .layers(3)
            .rules(test_rules());
        let n1 = bb.add_net("N1");
        let n2 = bb.add_net("N2");
        bb.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 10.0),
            Nm::from_um(500),
            LayerId(0),
            Some(n1),
        );
        bb.add_smd_circle_pad(
            "P2",
            Point::mm(36.0, 10.0),
            Nm::from_um(500),
            LayerId(0),
            Some(n1),
        );
        // Pour covering diag-first dogleg of (4,4)->(12,10) so ortho-first wins in direct promotion.
        bb.add_zone(
            n2,
            LayerId(0),
            Polygon::new(vec![
                Point::mm(7.0, 8.0),
                Point::mm(10.0, 8.0),
                Point::mm(10.0, 10.5),
                Point::mm(7.0, 10.5),
            ]),
            Nm::from_um(200),
        );
        let board = bb.build();
        let si = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &si, 0.40, Nm::ZERO);
        let rails = EscapeRails::build(&board);
        let routable = [0u8, 1u8, 2u8];
        let power_mask = [false, false, false];

        // 5a. Two via pairs promoted in sequence (4 vias -> 0 vias).
        {
            let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 3);
            let mut tracks = vec![
                make_track(
                    n1,
                    LayerId(0),
                    Point::mm(2.0, 10.0),
                    Point::mm(6.0, 10.0),
                    w,
                ),
                make_track(
                    n1,
                    LayerId(1),
                    Point::mm(6.0, 10.0),
                    Point::mm(12.0, 10.0),
                    w,
                ),
                make_track(
                    n1,
                    LayerId(0),
                    Point::mm(12.0, 10.0),
                    Point::mm(20.0, 10.0),
                    w,
                ),
                make_track(
                    n1,
                    LayerId(1),
                    Point::mm(20.0, 10.0),
                    Point::mm(28.0, 10.0),
                    w,
                ),
                make_track(
                    n1,
                    LayerId(0),
                    Point::mm(28.0, 10.0),
                    Point::mm(36.0, 10.0),
                    w,
                ),
            ];
            let mut vias = vec![
                make_through_via(&board, n1, Point::mm(6.0, 10.0)),
                make_through_via(&board, n1, Point::mm(12.0, 10.0)),
                make_through_via(&board, n1, Point::mm(20.0, 10.0)),
                make_through_via(&board, n1, Point::mm(28.0, 10.0)),
            ];
            let mut tids: Vec<DynTrackId> = tracks
                .iter()
                .map(|t| {
                    grid.insert_track(
                        t.segment(),
                        t.width,
                        resolve_layer_index(&board, t.layer).unwrap(),
                        n1,
                    )
                })
                .collect();
            let mut vids: Vec<DynViaId> = vias
                .iter()
                .map(|v| grid.insert_via(v.position, v.diameter, v.drill, 0, 2, n1))
                .collect();
            let mut scratch = AstarScratch::new();
            let mut counters = AstarCounters::default();
            let (mut dc, mut dd) = (0, 0);
            let cfg = PostOptConfig {
                enable_via_minimization: true,
                enable_trace_spreading: false,
                ..opt_cfg(&routable, &power_mask)
            };
            let pp_zero = PourPenalties::new(&board, &si, 0.0, Nm::ZERO);
            let mut ctx = PostOptContext {
                static_idx: &si,
                pour_penalties: &pp_zero,
                rails: &rails,
                dyn_idx: &mut grid,
                scratch: &mut scratch,
                cfg: &cfg,
                counters: &mut counters,
                dyn_candidates: &mut dc,
                dyn_dist_calls: &mut dd,
                observer: None,
            };
            let mut bundle = NetRouteBundle {
                net: n1,
                tracks: &mut tracks,
                track_ids: &mut tids,
                vias: &mut vias,
                via_ids: &mut vids,
                trunks: &[],
            };
            let stats = optimize_net(&mut ctx, &mut bundle).unwrap();
            assert_eq!(stats.via_pairs_promoted, 2);
            assert!(vias.is_empty());
        }

        // 5b. Equal cost (via_cost_nm == 0, layer_bias == 0, y = 14mm outside pour) -> NOT promoted (strict <).
        {
            let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 3);
            let mut tracks = vec![
                make_track(
                    n1,
                    LayerId(0),
                    Point::mm(2.0, 10.0),
                    Point::mm(2.0, 14.0),
                    w,
                ),
                make_track(
                    n1,
                    LayerId(0),
                    Point::mm(2.0, 14.0),
                    Point::mm(6.0, 14.0),
                    w,
                ),
                make_track(
                    n1,
                    LayerId(1),
                    Point::mm(6.0, 14.0),
                    Point::mm(12.0, 14.0),
                    w,
                ),
                make_track(
                    n1,
                    LayerId(0),
                    Point::mm(12.0, 14.0),
                    Point::mm(36.0, 14.0),
                    w,
                ),
                make_track(
                    n1,
                    LayerId(0),
                    Point::mm(36.0, 14.0),
                    Point::mm(36.0, 10.0),
                    w,
                ),
            ];
            let mut vias = vec![
                make_through_via(&board, n1, Point::mm(6.0, 14.0)),
                make_through_via(&board, n1, Point::mm(12.0, 14.0)),
            ];
            let mut tids: Vec<DynTrackId> = tracks
                .iter()
                .map(|t| {
                    grid.insert_track(
                        t.segment(),
                        t.width,
                        resolve_layer_index(&board, t.layer).unwrap(),
                        n1,
                    )
                })
                .collect();
            let mut vids: Vec<DynViaId> = vias
                .iter()
                .map(|v| grid.insert_via(v.position, v.diameter, v.drill, 0, 2, n1))
                .collect();
            let mut scratch = AstarScratch::new();
            let mut counters = AstarCounters::default();
            let (mut dc, mut dd) = (0, 0);
            let cfg = PostOptConfig {
                enable_via_minimization: true,
                enable_trace_spreading: false,
                via_cost_nm: 0,
                layer_bias_factor: 0.0,
                ..opt_cfg(&routable, &power_mask)
            };
            let mut ctx = PostOptContext {
                static_idx: &si,
                pour_penalties: &pp,
                rails: &rails,
                dyn_idx: &mut grid,
                scratch: &mut scratch,
                cfg: &cfg,
                counters: &mut counters,
                dyn_candidates: &mut dc,
                dyn_dist_calls: &mut dd,
                observer: None,
            };
            let mut bundle = NetRouteBundle {
                net: n1,
                tracks: &mut tracks,
                track_ids: &mut tids,
                vias: &mut vias,
                via_ids: &mut vids,
                trunks: &[],
            };
            let stats = optimize_net(&mut ctx, &mut bundle).unwrap();
            assert_eq!(stats.via_pairs_promoted, 0);
            assert_eq!(vias.len(), 2);
        }

        // 5c. Direct 2-dogleg promotion pour tie-break: (4,4)->(12,10) on Layer 0 picks
        //     ortho-first (0 pour) over diag-first (>0 pour), AND mismatched layer pair
        //     v_b on {1,2} is NOT promoted!
        {
            let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 3);
            let mut scratch = AstarScratch::new();
            let mut counters = AstarCounters::default();
            let (mut dc, mut dd) = (0, 0);
            let cfg = opt_cfg(&routable, &power_mask);
            let mut ctx = PostOptContext {
                static_idx: &si,
                pour_penalties: &pp,
                rails: &rails,
                dyn_idx: &mut grid,
                scratch: &mut scratch,
                cfg: &cfg,
                counters: &mut counters,
                dyn_candidates: &mut dc,
                dyn_dist_calls: &mut dd,
                observer: None,
            };
            let (pts, _cost, _pour) = find_promoted_bridge_on_layer(
                &mut ctx,
                n1,
                w,
                Point::mm(4.0, 4.0),
                Point::mm(12.0, 10.0),
                0,
            )
            .unwrap()
            .expect("direct dogleg");
            let pour: u64 = pts
                .windows(2)
                .map(|seg| pp.pour_cross_penalty_nm(Segment::new(seg[0], seg[1]), 0, n1))
                .sum();
            assert_eq!(pour, 0, "second dogleg with 0 pour must beat first dogleg");

            // Equal-cost direct 2-dogleg tiebreak (no pour at y=14..18) picks diag_first (22,18).
            let (pts_eq, _, _) = find_promoted_bridge_on_layer(
                &mut ctx,
                n1,
                w,
                Point::mm(18.0, 14.0),
                Point::mm(26.0, 18.0),
                0,
            )
            .unwrap()
            .expect("equal-cost direct dogleg");
            assert_eq!(pts_eq[1], Point::mm(22.0, 18.0));

            // A* fallback with a static pad blocking the direct segment (so direct check
            // fails statically with dc=0, dd=0) AND a nearby dynamic track hit by A* so
            // 0 *= x stays 0 while 0 += x becomes > 0!
            let mut bb_af =
                Board::builder("af_cnt", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).rules(test_rules());
            let af1 = bb_af.add_net("AF1");
            let af2 = bb_af.add_net("AF2");
            bb_af.add_smd_circle_pad(
                "BLK",
                Point::mm(18.0, 10.0),
                Nm::from_mm(1.2),
                LayerId::TOP,
                None,
            );
            let b_af = bb_af.build();
            let si_af = StaticIndex::build(&b_af, &RouteSeed::default()).unwrap();
            let pp_af = PourPenalties::new(&b_af, &si_af, 0.0, Nm::ZERO);
            let rails_af = EscapeRails::build(&b_af);
            let mut grid_af = CoarseBinGrid::with_default_bin_size(b_af.outline, 2);
            let _dyn_near = grid_af.insert_track(
                Segment::new(Point::mm(15.0, 11.5), Point::mm(21.0, 11.5)),
                w,
                0,
                af2,
            );
            let (mut dc_af, mut dd_af) = (0u64, 0u64);
            let r_af = [0u8, 1u8];
            let p_af = [false, false];
            let cfg_af = opt_cfg(&r_af, &p_af);
            let mut ctx_af = PostOptContext {
                static_idx: &si_af,
                pour_penalties: &pp_af,
                rails: &rails_af,
                dyn_idx: &mut grid_af,
                scratch: &mut scratch,
                cfg: &cfg_af,
                counters: &mut counters,
                dyn_candidates: &mut dc_af,
                dyn_dist_calls: &mut dd_af,
                observer: None,
            };
            let res_astar = find_promoted_bridge_on_layer(
                &mut ctx_af,
                af1,
                w,
                Point::mm(15.0, 10.0),
                Point::mm(21.0, 10.0),
                0,
            )
            .unwrap();
            assert!(res_astar.is_some());
            assert!(dc_af > 0 && dd_af > 0, "expected A* dynamic counters > 0");
        }

        // 5d. Mismatched layer pair: v_a touches {0,1}, v_b touches {1,2} -> NOT promoted!
        {
            let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 3);
            let mut tracks = vec![
                make_track(
                    n1,
                    LayerId(0),
                    Point::mm(2.0, 10.0),
                    Point::mm(6.0, 10.0),
                    w,
                ),
                make_track(
                    n1,
                    LayerId(1),
                    Point::mm(6.0, 10.0),
                    Point::mm(12.0, 10.0),
                    w,
                ),
                make_track(
                    n1,
                    LayerId(2),
                    Point::mm(12.0, 10.0),
                    Point::mm(20.0, 10.0),
                    w,
                ),
            ];
            let mut vias = vec![
                make_through_via(&board, n1, Point::mm(6.0, 10.0)),
                make_through_via(&board, n1, Point::mm(12.0, 10.0)),
            ];
            let mut edges: Vec<OptEdge> = tracks
                .drain(..)
                .map(|t| {
                    let li = resolve_layer_index(&board, t.layer).unwrap();
                    let tid = grid.insert_track(t.segment(), t.width, li, n1);
                    OptEdge {
                        track: t,
                        layer_idx: li,
                        tid: Some(tid),
                    }
                })
                .collect();
            let mut ovias: Vec<OptVia> = vias
                .drain(..)
                .map(|v| {
                    let vid = grid.insert_via(v.position, v.diameter, v.drill, 0, 2, n1);
                    OptVia {
                        via: v,
                        lo_layer: 0,
                        hi_layer: 2,
                        vid: Some(vid),
                    }
                })
                .collect();
            let mut scratch = AstarScratch::new();
            let mut counters = AstarCounters::default();
            let (mut dc, mut dd) = (0, 0);
            let cfg = opt_cfg(&routable, &power_mask);
            let mut ctx = PostOptContext {
                static_idx: &si,
                pour_penalties: &pp,
                rails: &rails,
                dyn_idx: &mut grid,
                scratch: &mut scratch,
                cfg: &cfg,
                counters: &mut counters,
                dyn_candidates: &mut dc,
                dyn_dist_calls: &mut dd,
                observer: None,
            };
            let mut stats = PostOptStats::default();
            assert!(
                !try_promote_one_via_pair(&mut ctx, n1, w, &[], &mut edges, &mut ovias, &mut stats)
                    .unwrap()
            );
        }
    }

    // 6. Trace spreading boundary tests:
    //    - Exact TRACE_SPREAD_MIN_MOVE_NM (10_000nm) accepted vs 5_000nm rejected.
    //    - T-junction at `a` (deg_a == 3) skipped; anchored `a` or anchored `b` skipped.
    {
        let mut rules128 = test_rules();
        rules128.clearance = Nm(128_000); // cap_nm = 256_000 => exact 1_000nm bsearch step!
        let mut bb =
            Board::builder("spread_bnd", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).rules(rules128);
        let n1 = bb.add_net("N1");
        bb.add_smd_circle_pad(
            "P1",
            Point::mm(4.0, 2.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        bb.add_smd_circle_pad(
            "P2",
            Point::mm(16.0, 10.0),
            Nm::from_um(500),
            LayerId::TOP,
            Some(n1),
        );
        // Bottom wall exact at y = 5_000_000nm (d_neg = 0).
        // Top wall exact at y = 5_020_000nm (d_pos = 20_000).
        // Midpoint k_mid = (20_000 - 0) / 2 = 10_000nm == TRACE_SPREAD_MIN_MOVE_NM EXACT!
        bb.add_smd_circle_pad(
            "OBS_B",
            Point::nm(10_000_000, 4_272_000),
            Nm::from_mm(1.0),
            LayerId::TOP,
            None,
        );
        bb.add_smd_circle_pad(
            "OBS_T",
            Point::nm(10_000_000, 5_748_000),
            Nm::from_mm(1.0),
            LayerId::TOP,
            None,
        );
        let board = bb.build();
        let si = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &si, 0.0, Nm::ZERO);
        let rails = EscapeRails::build(&board);
        let routable = [0u8, 1u8];
        let power_mask = [false, false];
        let cfg = opt_cfg(&routable, &power_mask);

        // 6a. Exact 10_000nm shift accepted (kills < -> <=), with an extra track on layer 1
        //     at (16,5) so mutating `oe.tid.is_none() || oe.layer_idx != li` to `&&` would
        //     falsely increment deg_b to 3 and break spread_moves == 1!
        {
            let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            let mut edges = vec![
                OptEdge {
                    track: make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(4.0, 2.0),
                        Point::mm(4.0, 5.0),
                        w,
                    ),
                    layer_idx: 0,
                    tid: Some(grid.insert_track(
                        Segment::new(Point::mm(4.0, 2.0), Point::mm(4.0, 5.0)),
                        w,
                        0,
                        n1,
                    )),
                },
                OptEdge {
                    track: make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(4.0, 5.0),
                        Point::mm(16.0, 5.0),
                        w,
                    ),
                    layer_idx: 0,
                    tid: Some(grid.insert_track(
                        Segment::new(Point::mm(4.0, 5.0), Point::mm(16.0, 5.0)),
                        w,
                        0,
                        n1,
                    )),
                },
                OptEdge {
                    // Oriented (16,10) -> (16,5) so `oe.track.end == b` is the ONLY match for `b`
                    // (kills `oe.track.end == b` -> `!=`!).
                    track: make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(16.0, 10.0),
                        Point::mm(16.0, 5.0),
                        w,
                    ),
                    layer_idx: 0,
                    tid: Some(grid.insert_track(
                        Segment::new(Point::mm(16.0, 10.0), Point::mm(16.0, 5.0)),
                        w,
                        0,
                        n1,
                    )),
                },
                OptEdge {
                    track: make_track(
                        n1,
                        LayerId::BOTTOM,
                        Point::mm(16.0, 5.0),
                        Point::mm(18.0, 5.0),
                        w,
                    ),
                    layer_idx: 1,
                    tid: Some(grid.insert_track(
                        Segment::new(Point::mm(16.0, 5.0), Point::mm(18.0, 5.0)),
                        w,
                        1,
                        n1,
                    )),
                },
            ];
            let mut scratch = AstarScratch::new();
            let mut counters = AstarCounters::default();
            let (mut dc, mut dd) = (0, 0);
            let mut ctx = PostOptContext {
                static_idx: &si,
                pour_penalties: &pp,
                rails: &rails,
                dyn_idx: &mut grid,
                scratch: &mut scratch,
                cfg: &cfg,
                counters: &mut counters,
                dyn_candidates: &mut dc,
                dyn_dist_calls: &mut dd,
                observer: None,
            };
            let mut stats = PostOptStats::default();
            run_trace_spreading(&mut ctx, n1, w, &[], &mut edges, &[], &mut stats);
            assert_eq!(stats.spread_moves, 1);

            // 6b. Now it's centered (k_mid < 10_000nm) -> running again makes 0 moves (kills < -> ==)!
            let mut stats2 = PostOptStats::default();
            run_trace_spreading(&mut ctx, n1, w, &[], &mut edges, &[], &mut stats2);
            assert_eq!(stats2.spread_moves, 0);
        }

        // 6c. T-junction at `a` with vertical branch (4,5)->(4,8) (NOT collinear!) so
        //     deg_a == 3, deg_b == 2 is the ONLY guard blocking slide (kills || -> &&).
        //     Also test a segment where ONLY `a` is anchored (pad at (4,5) with deg_a == 2)
        //     so `anchors.contains(a) || anchors.contains(b)` is the ONLY guard (kills || -> &&).
        {
            let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            let mut edges = vec![
                OptEdge {
                    track: make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(4.0, 2.0),
                        Point::mm(4.0, 5.0),
                        w,
                    ),
                    layer_idx: 0,
                    tid: Some(grid.insert_track(
                        Segment::new(Point::mm(4.0, 2.0), Point::mm(4.0, 5.0)),
                        w,
                        0,
                        n1,
                    )),
                },
                OptEdge {
                    track: make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(4.0, 5.0),
                        Point::mm(16.0, 5.0),
                        w,
                    ),
                    layer_idx: 0,
                    tid: Some(grid.insert_track(
                        Segment::new(Point::mm(4.0, 5.0), Point::mm(16.0, 5.0)),
                        w,
                        0,
                        n1,
                    )),
                },
                OptEdge {
                    // Oriented (16,10) -> (16,5) so `oe.track.end == b` is the ONLY match for `b`
                    // (kills `oe.track.end == b` -> `!=`!).
                    track: make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(16.0, 10.0),
                        Point::mm(16.0, 5.0),
                        w,
                    ),
                    layer_idx: 0,
                    tid: Some(grid.insert_track(
                        Segment::new(Point::mm(16.0, 10.0), Point::mm(16.0, 5.0)),
                        w,
                        0,
                        n1,
                    )),
                },
                // Vertical T-branch at (4,5) -> deg_a == 3, deg_b == 2, non-collinear!
                OptEdge {
                    track: make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(4.0, 5.0),
                        Point::mm(4.0, 8.0),
                        w,
                    ),
                    layer_idx: 0,
                    tid: Some(grid.insert_track(
                        Segment::new(Point::mm(4.0, 5.0), Point::mm(4.0, 8.0)),
                        w,
                        0,
                        n1,
                    )),
                },
            ];
            let mut scratch = AstarScratch::new();
            let mut counters = AstarCounters::default();
            let (mut dc, mut dd) = (0, 0);
            let mut ctx = PostOptContext {
                static_idx: &si,
                pour_penalties: &pp,
                rails: &rails,
                dyn_idx: &mut grid,
                scratch: &mut scratch,
                cfg: &cfg,
                counters: &mut counters,
                dyn_candidates: &mut dc,
                dyn_dist_calls: &mut dd,
                observer: None,
            };
            let mut stats = PostOptStats::default();
            run_trace_spreading(&mut ctx, n1, w, &[], &mut edges, &[], &mut stats);
            assert_eq!(stats.spread_moves, 0);

            // Anchored `a` only (via at (4,5) with deg_a == 2, deg_b == 2) -> must NOT slide!
            let mut grid_a = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            let mut edges_a = vec![
                OptEdge {
                    track: make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(4.0, 2.0),
                        Point::mm(4.0, 5.0),
                        w,
                    ),
                    layer_idx: 0,
                    tid: Some(grid_a.insert_track(
                        Segment::new(Point::mm(4.0, 2.0), Point::mm(4.0, 5.0)),
                        w,
                        0,
                        n1,
                    )),
                },
                OptEdge {
                    track: make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(4.0, 5.0),
                        Point::mm(16.0, 5.0),
                        w,
                    ),
                    layer_idx: 0,
                    tid: Some(grid_a.insert_track(
                        Segment::new(Point::mm(4.0, 5.0), Point::mm(16.0, 5.0)),
                        w,
                        0,
                        n1,
                    )),
                },
                OptEdge {
                    track: make_track(
                        n1,
                        LayerId::TOP,
                        Point::mm(16.0, 5.0),
                        Point::mm(16.0, 10.0),
                        w,
                    ),
                    layer_idx: 0,
                    tid: Some(grid_a.insert_track(
                        Segment::new(Point::mm(16.0, 5.0), Point::mm(16.0, 10.0)),
                        w,
                        0,
                        n1,
                    )),
                },
            ];
            let anchor_via = vec![OptVia {
                via: make_through_via(&board, n1, Point::mm(4.0, 5.0)),
                lo_layer: 0,
                hi_layer: 1,
                vid: Some(grid_a.insert_via(
                    Point::mm(4.0, 5.0),
                    Nm::from_um(600),
                    Nm::from_um(300),
                    0,
                    1,
                    n1,
                )),
            }];
            let mut ctx_a = PostOptContext {
                static_idx: &si,
                pour_penalties: &pp,
                rails: &rails,
                dyn_idx: &mut grid_a,
                scratch: &mut scratch,
                cfg: &cfg,
                counters: &mut counters,
                dyn_candidates: &mut dc,
                dyn_dist_calls: &mut dd,
                observer: None,
            };
            let mut stats_a = PostOptStats::default();
            run_trace_spreading(
                &mut ctx_a,
                n1,
                w,
                &[],
                &mut edges_a,
                &anchor_via,
                &mut stats_a,
            );
            assert_eq!(stats_a.spread_moves, 0);
        }
    }
}

#[test]
fn via_minimization_requires_tht_pad_layers_coverage_and_fixed_contact_shared_layer() {
    let mut b = Board::builder("post_opt_partial_tht", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
        .layers(4)
        .rules(test_rules());
    let n1 = b.add_net("N1");
    // Pad 0: Partial-layer THT flashed on L0 & L3 only.
    b.add_pad(
        "THT_PARTIAL",
        Point::mm(10.0, 10.0),
        pcb_core::PadShape::Circle {
            diameter: Nm::from_mm(1.2),
        },
        0,
        pcb_core::LayerSet::Some(vec![LayerId(0), LayerId(3)]),
        Some(n1),
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.6))),
    );
    // Pad 1: Full-layer THT flashed on all layers.
    b.add_tht_pad(
        "THT_FULL",
        Point::mm(20.0, 10.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(n1),
    );
    let board = b.build();

    let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);
    let rails = EscapeRails::build(&board);
    let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 4);
    let mut scratch = AstarScratch::new();
    let mut counters = AstarCounters::default();
    let (mut dc, mut dd) = (0, 0);
    let w = Nm::from_um(200);

    // Two tracks meeting at THT_PARTIAL on L0 and L1 (L1 is UNFLASHED on THT_PARTIAL!),
    // and two tracks meeting at THT_FULL on L0 and L1 (both FLASHED on THT_FULL).
    let tracks = vec![
        make_track(
            n1,
            LayerId(0),
            Point::mm(4.0, 10.0),
            Point::mm(10.0, 10.0),
            w,
        ),
        make_track(
            n1,
            LayerId(1),
            Point::mm(10.0, 10.0),
            Point::mm(15.0, 10.0),
            w,
        ),
        make_track(
            n1,
            LayerId(0),
            Point::mm(15.0, 10.0),
            Point::mm(20.0, 10.0),
            w,
        ),
        make_track(
            n1,
            LayerId(1),
            Point::mm(20.0, 10.0),
            Point::mm(26.0, 10.0),
            w,
        ),
    ];
    let vias_raw = vec![
        make_through_via(&board, n1, Point::mm(10.0, 10.0)),
        make_through_via(&board, n1, Point::mm(20.0, 10.0)),
    ];
    let mut edges: Vec<OptEdge> = tracks
        .into_iter()
        .map(|track| {
            let layer_idx = track.layer.0;
            let tid = grid.insert_track(track.segment(), track.width, layer_idx, track.net);
            OptEdge {
                track,
                layer_idx,
                tid: Some(tid),
            }
        })
        .collect();
    let mut vias: Vec<OptVia> = vias_raw
        .into_iter()
        .map(|via| {
            let vid = grid.insert_via(via.position, via.diameter, via.drill, 0, 3, via.net);
            OptVia {
                via,
                lo_layer: 0,
                hi_layer: 3,
                vid: Some(vid),
            }
        })
        .collect();

    let routable = [0u8, 1, 2, 3];
    let power_mask = [false, false, false, false];
    let cfg = PostOptConfig {
        routable_layers: &routable,
        power_layer_mask: &power_mask,
        via_cost_nm: 2_250_000,
        bend_cost_nm: 50_000,
        layer_bias_factor: 0.15,
        power_layer_surcharge_factor: 0.5,
        steiner_pitch_nm: 2_000_000,
        local_steiner_pitch_nm: 500_000,
        enable_via_minimization: true,
        enable_trace_spreading: false,
    };
    let mut ctx = PostOptContext {
        static_idx: &static_idx,
        pour_penalties: &pp,
        rails: &rails,
        dyn_idx: &mut grid,
        scratch: &mut scratch,
        cfg: &cfg,
        counters: &mut counters,
        dyn_candidates: &mut dc,
        dyn_dist_calls: &mut dd,
        observer: None,
    };
    let mut stats = PostOptStats::default();
    run_via_minimization(&mut ctx, n1, w, &[], &mut edges, &mut vias, &mut stats).unwrap();

    // Via at THT_FULL MUST be removed (pad covers L0 & L1), while via at THT_PARTIAL MUST stay
    // because THT_PARTIAL is NOT flashed on L1!
    assert_eq!(
        vias.len(),
        1,
        "expected only THT_PARTIAL via to remain: {vias:?}"
    );
    assert_eq!(vias[0].via.position, Point::mm(10.0, 10.0));

    // via_has_fixed_contact must require a shared flashed layer with same-net pads:
    let buried_unflashed = OptVia {
        via: Via {
            net: n1,
            position: Point::mm(10.0, 10.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId(1),
            end_layer: LayerId(2),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        lo_layer: 1,
        hi_layer: 2,
        vid: None,
    };
    assert!(
        !via_has_fixed_contact(&static_idx, n1, &buried_unflashed, &[]),
        "buried via on unflashed L1..=L2 has no fixed pad contact with THT_PARTIAL ([L0, L3])"
    );
    let blind_flashed = OptVia {
        via: Via {
            net: n1,
            position: Point::mm(10.0, 10.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        lo_layer: 0,
        hi_layer: 1,
        vid: None,
    };
    assert!(via_has_fixed_contact(&static_idx, n1, &blind_flashed, &[]));
}

#[test]
fn via_touched_layers_uses_copper_contact_radii_and_live_spatial_indices() {
    use pcb_core::{Layer, LayerRole, LayerSet, RouteSeed};

    let mut b = Board::builder("vtl_copper", Rect::from_mm(0.0, 0.0, 30.0, 30.0))
        .custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
        ])
        .rules(test_rules());
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
    // Flashed circular SMD pad on F.Cu (r = 250_000 nm) at (5, 5).
    b.add_smd_circle_pad(
        "P_SMD",
        Point::mm(5.0, 5.0),
        Nm::from_um(500),
        LayerId(0),
        Some(n1),
    );
    // Partial-layer THT pad flashed on F.Cu + B.Cu only (NOT In1.Cu) at (15, 5).
    b.add_pad(
        "P_THT",
        Point::mm(15.0, 5.0),
        pcb_core::PadShape::Circle {
            diameter: Nm::from_um(1_000),
        },
        0,
        LayerSet::Some(vec![LayerId(0), LayerId(2)]),
        Some(n1),
        Some(pcb_core::DrillShape::Circle(Nm::from_um(500))),
    );
    let board = b.build();

    // Locked same-net track on In1.Cu (layer 1): width = 200_000 nm (half = 100_000).
    let locked_tr = make_track(
        n1,
        LayerId(1),
        Point::mm(20.0, 10.0),
        Point::mm(26.0, 10.0),
        Nm::from_um(200),
    );
    let seed = RouteSeed {
        locked_tracks: vec![locked_tr],
        ..Default::default()
    };
    let static_idx = StaticIndex::build(&board, &seed).unwrap();
    let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());

    // Dynamic same-net track on B.Cu (layer 2): y = 20 mm, width = 200_000 nm (half = 100_000).
    let live_tid = dyn_idx.insert_track(
        Segment::new(Point::mm(5.0, 20.0), Point::mm(12.0, 20.0)),
        Nm::from_um(200),
        2,
        n1,
    );
    // Dynamic foreign-net track on layer 2 at y = 24 mm -> must never count for n1.
    dyn_idx.insert_track(
        Segment::new(Point::mm(5.0, 24.0), Point::mm(12.0, 24.0)),
        Nm::from_um(200),
        2,
        n2,
    );
    // Dynamic same-net track on layer 0 that is subsequently removed -> dead edge must NOT count.
    let dead_tid = dyn_idx.insert_track(
        Segment::new(Point::mm(5.0, 26.0), Point::mm(12.0, 26.0)),
        Nm::from_um(200),
        0,
        n1,
    );
    dyn_idx.remove_track(dead_tid);

    let mk_via = |pos: Point, lo: u8, hi: u8| OptVia {
        via: Via {
            net: n1,
            position: pos,
            diameter: Nm::from_um(600), // via_r = 300_000 nm
            drill: Nm::from_um(300),
            start_layer: LayerId(lo),
            end_layer: LayerId(hi),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        lo_layer: lo,
        hi_layer: hi,
        vid: Some(DynViaId(0)),
    };

    // 1. Dynamic track copper contact radius = 100_000 + 300_000 + 10 = 400_010 nm.
    assert_eq!(
        via_touched_layers(
            &static_idx,
            &mut dyn_idx,
            n1,
            &mk_via(Point::nm(8_000_000, 20_400_010), 0, 2),
        ),
        vec![2]
    );
    // Inside broadphase `q` (`dx = 300_000, dy = 300_000 <= 400_011`) but outside exact
    // Euclidean radius (`hypot(300_000, 300_000) = 424_264 > 400_010`) -> kills `+ -> *`.
    assert!(
        via_touched_layers(
            &static_idx,
            &mut dyn_idx,
            n1,
            &mk_via(Point::nm(12_300_000, 20_300_000), 0, 2),
        )
        .is_empty()
    );
    assert!(
        via_touched_layers(
            &static_idx,
            &mut dyn_idx,
            n1,
            &mk_via(Point::nm(8_000_000, 20_400_012), 0, 2),
        )
        .is_empty()
    );
    // Foreign dynamic track at dist 0 -> empty.
    assert!(
        via_touched_layers(
            &static_idx,
            &mut dyn_idx,
            n1,
            &mk_via(Point::mm(8.0, 24.0), 0, 2),
        )
        .is_empty()
    );
    // Removed dynamic track (e.tid == None) at dist 0 -> empty.
    assert!(
        via_touched_layers(
            &static_idx,
            &mut dyn_idx,
            n1,
            &mk_via(Point::mm(8.0, 26.0), 0, 2),
        )
        .is_empty()
    );

    // 2. Locked track copper contact radius = 100_000 + 300_000 + 10 = 400_010 nm.
    assert_eq!(
        via_touched_layers(
            &static_idx,
            &mut dyn_idx,
            n1,
            &mk_via(Point::nm(23_000_000, 10_400_010), 0, 2),
        ),
        vec![1]
    );
    // Inside broadphase `q` (`dx = 300_000, dy = 300_000`) but outside Euclidean 400_010 nm.
    assert!(
        via_touched_layers(
            &static_idx,
            &mut dyn_idx,
            n1,
            &mk_via(Point::nm(26_300_000, 10_300_000), 0, 2),
        )
        .is_empty()
    );
    assert!(
        via_touched_layers(
            &static_idx,
            &mut dyn_idx,
            n1,
            &mk_via(Point::nm(23_000_000, 10_400_012), 0, 2),
        )
        .is_empty()
    );

    // 3. Flashed SMD pad copper contact radius: pad r (250_000) + via_r (300_000) + eps (10) = 550_010 nm.
    assert_eq!(
        via_touched_layers(
            &static_idx,
            &mut dyn_idx,
            n1,
            &mk_via(Point::nm(5_550_010, 5_000_000), 0, 2),
        ),
        vec![0]
    );
    // Inside broadphase `q` (`dx = 400_000, dy = 400_000 <= 550_011`) but `point_to_pad =
    // hypot(400_000, 400_000) - 250_000 = 315_685 > 300_010` -> kills `+ -> *`.
    assert!(
        via_touched_layers(
            &static_idx,
            &mut dyn_idx,
            n1,
            &mk_via(Point::nm(5_400_000, 5_400_000), 0, 2),
        )
        .is_empty()
    );
    assert!(
        via_touched_layers(
            &static_idx,
            &mut dyn_idx,
            n1,
            &mk_via(Point::nm(5_550_012, 5_000_000), 0, 2),
        )
        .is_empty()
    );
    // Unflashed inner layer (layer 1) of partial-layer THT pad must NOT count.
    assert_eq!(
        via_touched_layers(
            &static_idx,
            &mut dyn_idx,
            n1,
            &mk_via(Point::mm(15.0, 5.0), 0, 2),
        ),
        vec![0, 2]
    );

    // 4. End-to-end run_via_minimization preserves a via that relies on copper-overlap
    //    contact (offset > 1 nm from both pad and routed track centerlines).
    let overlap_pos = Point::nm(5_400_000, 5_000_000); // 150 um outside pad edge (<= 300 um via_r)
    let b_track_tid = dyn_idx.insert_track(
        Segment::new(
            Point::nm(5_400_000, 5_200_000),
            Point::nm(10_000_000, 5_200_000),
        ),
        Nm::from_um(200),
        2,
        n1,
    );
    let overlap_vid = dyn_idx.insert_via(overlap_pos, Nm::from_um(600), Nm::from_um(300), 0, 2, n1);
    let mut edges = vec![
        OptEdge {
            track: make_track(
                n1,
                LayerId(2),
                Point::mm(5.0, 20.0),
                Point::mm(12.0, 20.0),
                Nm::from_um(200),
            ),
            layer_idx: 2,
            tid: Some(live_tid),
        },
        OptEdge {
            track: make_track(
                n1,
                LayerId(2),
                Point::nm(5_400_000, 5_200_000),
                Point::nm(10_000_000, 5_200_000),
                Nm::from_um(200),
            ),
            layer_idx: 2,
            tid: Some(b_track_tid),
        },
    ];
    let mut vias = vec![OptVia {
        via: Via {
            net: n1,
            position: overlap_pos,
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId(0),
            end_layer: LayerId(2),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        lo_layer: 0,
        hi_layer: 2,
        vid: Some(overlap_vid),
    }];
    let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);
    let rails = EscapeRails::build(&board);
    let mut scratch = AstarScratch::new();
    let mut counters = AstarCounters::default();
    let mut dc = 0u64;
    let mut dd = 0u64;
    let routable = [0u8, 1u8, 2u8];
    let power_mask = [false, false, false];
    let cfg = PostOptConfig {
        routable_layers: &routable,
        power_layer_mask: &power_mask,
        via_cost_nm: 2_250_000,
        bend_cost_nm: 50_000,
        layer_bias_factor: 0.15,
        power_layer_surcharge_factor: 0.0,
        steiner_pitch_nm: 2_000_000,
        local_steiner_pitch_nm: 500_000,
        enable_via_minimization: true,
        enable_trace_spreading: false,
    };
    let mut ctx = PostOptContext {
        static_idx: &static_idx,
        pour_penalties: &pp,
        rails: &rails,
        dyn_idx: &mut dyn_idx,
        scratch: &mut scratch,
        cfg: &cfg,
        counters: &mut counters,
        dyn_candidates: &mut dc,
        dyn_dist_calls: &mut dd,
        observer: None,
    };
    let mut stats = PostOptStats::default();
    run_via_minimization(
        &mut ctx,
        n1,
        Nm::from_um(200),
        &[],
        &mut edges,
        &mut vias,
        &mut stats,
    )
    .unwrap();
    assert_eq!(
        vias.len(),
        1,
        "copper-overlap via touching pad on L0 and track on L2 must be preserved"
    );
    assert_eq!(stats.dangling_vias_removed, 0);
}

#[test]
fn try_promote_one_via_pair_excludes_live_candidate_vias_from_antipad_penalty() {
    use crate::pour_penalties::DEFAULT_ANTIPAD_WEB_COST_NM;
    use pcb_core::{Layer, LayerRole, LayerSet, Polygon, RouteSeed, ZoneOutline};

    // 4-layer board with a Power plane on In1.Cu so antipad_web_penalty_nm is active.
    let mut b = Board::builder("promo_no_self_count", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
        .custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
            Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
        ])
        .rules(test_rules());
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(2.0, 10.0),
        Nm::from_um(600),
        LayerId(0),
        Some(sig),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(18.0, 10.0),
        Nm::from_um(600),
        LayerId(0),
        Some(sig),
    );
    let mut z = ZoneOutline::new(
        gnd,
        LayerId(1),
        Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(30.0, 0.0),
            Point::mm(30.0, 20.0),
            Point::mm(0.0, 20.0),
        ]),
        Nm::from_um(300),
    );
    z.min_thickness = Nm::from_um(250);
    b.add_zone_outline(z);
    // Keepout on F.Cu forcing any promoted F.Cu bridge between (6, 10) and (14, 10) to detour
    // by +2.0 mm in Y (2 * 0.6 mm + extra), costing ~9.2 mm instead of 8.0 mm.
    b.add_keepout(
        "KO_DETOUR",
        Rect::from_mm(9.0, 9.2, 11.0, 10.8),
        LayerSet::Single(LayerId(0)),
    );
    let board = b.build();
    let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm(DEFAULT_ANTIPAD_WEB_COST_NM));
    assert!(pp.is_antipad_active());

    let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
    let w = Nm::from_um(200);
    let seg_left = Segment::new(Point::mm(2.0, 10.0), Point::mm(6.0, 10.0));
    let seg_bridge = Segment::new(Point::mm(6.0, 10.0), Point::mm(14.0, 10.0));
    let seg_right = Segment::new(Point::mm(14.0, 10.0), Point::mm(18.0, 10.0));
    let tid_l = dyn_idx.insert_track(seg_left, w, 0, sig);
    let tid_b = dyn_idx.insert_track(seg_bridge, w, 3, sig);
    let tid_r = dyn_idx.insert_track(seg_right, w, 0, sig);
    let vid_a = dyn_idx.insert_via(
        Point::mm(6.0, 10.0),
        Nm::from_um(600),
        Nm::from_um(300),
        0,
        3,
        sig,
    );
    let vid_b = dyn_idx.insert_via(
        Point::mm(14.0, 10.0),
        Nm::from_um(600),
        Nm::from_um(300),
        0,
        3,
        sig,
    );

    let mut edges = vec![
        OptEdge {
            track: make_track(sig, LayerId(0), seg_left.start, seg_left.end, w),
            layer_idx: 0,
            tid: Some(tid_l),
        },
        OptEdge {
            track: make_track(sig, LayerId(3), seg_bridge.start, seg_bridge.end, w),
            layer_idx: 3,
            tid: Some(tid_b),
        },
        OptEdge {
            track: make_track(sig, LayerId(0), seg_right.start, seg_right.end, w),
            layer_idx: 0,
            tid: Some(tid_r),
        },
    ];
    let mut vias = vec![
        OptVia {
            via: Via {
                net: sig,
                position: Point::mm(6.0, 10.0),
                diameter: Nm::from_um(600),
                drill: Nm::from_um(300),
                start_layer: LayerId(0),
                end_layer: LayerId(3),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            lo_layer: 0,
            hi_layer: 3,
            vid: Some(vid_a),
        },
        OptVia {
            via: Via {
                net: sig,
                position: Point::mm(14.0, 10.0),
                diameter: Nm::from_um(600),
                drill: Nm::from_um(300),
                start_layer: LayerId(0),
                end_layer: LayerId(3),
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
            lo_layer: 0,
            hi_layer: 3,
            vid: Some(vid_b),
        },
    ];

    // Choose via_cost_nm so that:
    // - old_bridge_cost = 8_000_000 (on B.Cu, preferred horizontal)
    // - 2 * via_cost_nm = 600_000 => true old_cost = 8_600_000 nm (with 0 antipad neighbors)
    // - promoted F.Cu detour around keepout [9..11, 9.2..10.8] costs ~9_050_000 nm
    // - false self-counted old_cost would be 8_600_000 + 2 * 375_000 = 9_350_000 > 9_050_000!
    // Thus without `exclude_vias`, promotion would falsely fire; with `exclude_vias`, it MUST NOT.
    let rails = EscapeRails::build(&board);
    let mut scratch = AstarScratch::new();
    let mut counters = AstarCounters::default();
    let mut dc = 0u64;
    let mut dd = 0u64;
    let routable = [0u8, 2u8, 3u8];
    let power_mask = [false, true, false, false];
    let cfg = PostOptConfig {
        routable_layers: &routable,
        power_layer_mask: &power_mask,
        via_cost_nm: 300_000,
        bend_cost_nm: 50_000,
        layer_bias_factor: 0.0,
        power_layer_surcharge_factor: 0.0,
        steiner_pitch_nm: 1_000_000,
        local_steiner_pitch_nm: 500_000,
        enable_via_minimization: true,
        enable_trace_spreading: false,
    };
    let mut ctx = PostOptContext {
        static_idx: &static_idx,
        pour_penalties: &pp,
        rails: &rails,
        dyn_idx: &mut dyn_idx,
        scratch: &mut scratch,
        cfg: &cfg,
        counters: &mut counters,
        dyn_candidates: &mut dc,
        dyn_dist_calls: &mut dd,
        observer: None,
    };

    // First verify the promoted F.Cu detour exists and sits strictly in (8_600_000, 9_350_000).
    let (detour_pts, detour_cost, _detour_pour) = find_promoted_bridge_on_layer(
        &mut ctx,
        sig,
        w,
        Point::mm(6.0, 10.0),
        Point::mm(14.0, 10.0),
        0,
    )
    .unwrap()
    .expect("F.Cu detour around keepout should exist");
    assert!(detour_pts.len() >= 3);
    let true_old_cost = 8_000_000 + 2 * 300_000;
    let self_counted_old_cost = true_old_cost + 2 * (DEFAULT_ANTIPAD_WEB_COST_NM as u64);
    assert!(
        detour_cost > true_old_cost && detour_cost < self_counted_old_cost,
        "detour_cost ({detour_cost}) must sit between true ({true_old_cost}) and self-counted ({self_counted_old_cost})"
    );

    let mut stats = PostOptStats::default();
    let promoted =
        try_promote_one_via_pair(&mut ctx, sig, w, &[], &mut edges, &mut vias, &mut stats).unwrap();
    assert!(
        !promoted,
        "promotion must be rejected when live candidate vias are not self-counted"
    );
    assert_eq!(stats.via_pairs_promoted, 0);
    assert_eq!(vias.len(), 2);
}

#[test]
fn post_opt_linear_passes_parity_collinear_spurs_and_multi_edge_spreading() {
    let mut bb = Board::builder(
        "post_opt_linear_parity",
        Rect::from_mm(0.0, 0.0, 40.0, 30.0),
    )
    .layers(2)
    .rules(test_rules());
    let n1 = bb.add_net("N1");
    let n2 = bb.add_net("N2");
    bb.add_smd_circle_pad(
        "P1",
        Point::mm(2.0, 10.0),
        Nm::from_um(400),
        LayerId::TOP,
        Some(n1),
    );
    bb.add_smd_circle_pad(
        "P2",
        Point::mm(26.0, 10.0),
        Nm::from_um(400),
        LayerId::TOP,
        Some(n1),
    );
    // Obstacle pad near the first Z-bend horizontal run so spreading pushes it cleanly.
    bb.add_smd_circle_pad(
        "OBS1",
        Point::mm(8.0, 12.6),
        Nm::from_um(400),
        LayerId::TOP,
        Some(n2),
    );
    // Obstacle pad near the second Z-bend horizontal run on the opposite side.
    bb.add_smd_circle_pad(
        "OBS2",
        Point::mm(18.0, 7.4),
        Nm::from_um(400),
        LayerId::TOP,
        Some(n2),
    );
    let board = bb.build();
    let w = board.rules.trace_width;
    let neck_w = Nm::from_um(150);

    // 1. merge_collinear_edges: out-of-order 5-segment collinear chain merges in a single
    //    O(E log E) pass into 1 edge synchronized with CoarseBinGrid, while mixed-width
    //    pairs do NOT merge even when anchors are empty.
    {
        let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, 2);
        let pts = [
            Point::mm(2.0, 5.0),
            Point::mm(6.0, 5.0),
            Point::mm(10.0, 5.0),
            Point::mm(14.0, 5.0),
            Point::mm(18.0, 5.0),
            Point::mm(22.0, 5.0),
        ];
        // Deliberately scrambled edge order so rebinding `e2_idx -> e1_idx` updates arbitrary
        // slots in `adj[b]`.
        let scrambled = [
            (pts[2], pts[3]),
            (pts[0], pts[1]),
            (pts[4], pts[5]),
            (pts[1], pts[2]),
            (pts[3], pts[4]),
        ];
        let mut edges: Vec<OptEdge> = scrambled
            .iter()
            .map(|&(a, b)| {
                let tid = dyn_idx.insert_track(Segment::new(a, b), w, 0, n1);
                OptEdge {
                    track: make_track(n1, LayerId::TOP, a, b, w),
                    layer_idx: 0,
                    tid: Some(tid),
                }
            })
            .collect();
        let anchors = FxHashSet::default();
        let mut stats = PostOptStats::default();
        merge_collinear_edges(&mut dyn_idx, n1, w, &anchors, &mut edges, &mut stats);

        assert_eq!(stats.collinear_merges, 4);
        assert_eq!(edges.len(), 1);
        let mut merged = edges[0].track.clone();
        normalize_track_endpoints(&mut merged);
        assert_eq!(merged.start, pts[0]);
        assert_eq!(merged.end, pts[5]);
        assert_eq!(dyn_idx.live_track_count(), 1);
        let live_tid = edges[0].tid.expect("surviving edge must have live tid");
        let dt = dyn_idx.track(live_tid).expect("tid must exist in dyn_idx");
        assert_eq!(dt.seg, edges[0].track.segment());

        // Mixed widths (both orders: [target, neck] and [neck, target]) with empty anchors
        // must not merge.
        for (w1, w2) in [(w, neck_w), (neck_w, w)] {
            let mut g = CoarseBinGrid::with_default_bin_size(board.outline, 2);
            let t1 = g.insert_track(Segment::new(pts[0], pts[1]), w1, 0, n1);
            let t2 = g.insert_track(Segment::new(pts[1], pts[2]), w2, 0, n1);
            let mut mw_edges = vec![
                OptEdge {
                    track: make_track(n1, LayerId::TOP, pts[0], pts[1], w1),
                    layer_idx: 0,
                    tid: Some(t1),
                },
                OptEdge {
                    track: make_track(n1, LayerId::TOP, pts[1], pts[2], w2),
                    layer_idx: 0,
                    tid: Some(t2),
                },
            ];
            let mut mw_stats = PostOptStats::default();
            merge_collinear_edges(&mut g, n1, w, &anchors, &mut mw_edges, &mut mw_stats);
            assert_eq!(mw_stats.collinear_merges, 0);
            assert_eq!(mw_edges.len(), 2);
            assert_eq!(g.live_track_count(), 2);
        }
    }

    // 2. prune_dangling_spurs: topological leaf peeling removes a cascading Y-shaped spur,
    //    a floating unanchored 2-edge chain, and a target-width tail off a necked stub, while
    //    preserving anchor-to-anchor backbone and the necked stub itself.
    {
        let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, 2);
        let a0 = Point::mm(2.0, 10.0);
        let a1 = Point::mm(26.0, 10.0);
        let v1 = Point::mm(6.0, 10.0);
        let v2 = Point::mm(6.0, 14.0);
        let v3 = Point::mm(6.0, 18.0);
        let v4 = Point::mm(10.0, 14.0);
        let v5 = Point::mm(14.0, 14.0);
        let u0 = Point::mm(20.0, 20.0);
        let u1 = Point::mm(22.0, 20.0);
        let u2 = Point::mm(24.0, 20.0);
        let w0 = Point::mm(2.0, 20.0);
        let w1 = Point::mm(4.0, 20.0);
        let w2 = Point::mm(6.0, 20.0);

        let specs = [
            (a0, a1, w),      // backbone (anchored at both ends -> keep)
            (a0, v1, w),      // Y-spur stem
            (v1, v2, w),      // Y-spur branch 1a
            (v2, v3, w),      // Y-spur branch 1b
            (v2, v4, w),      // Y-spur branch 2a
            (v4, v5, w),      // Y-spur branch 2b
            (u0, u1, w),      // floating chain 1
            (u1, u2, w),      // floating chain 2
            (w0, w1, neck_w), // necked edge (not target_width -> keep)
            (w1, w2, w),      // target-width tail off necked edge -> prune
        ];
        let mut edges: Vec<OptEdge> = specs
            .iter()
            .map(|&(s, t, ew)| {
                let tid = dyn_idx.insert_track(Segment::new(s, t), ew, 0, n1);
                OptEdge {
                    track: make_track(n1, LayerId::TOP, s, t, ew),
                    layer_idx: 0,
                    tid: Some(tid),
                }
            })
            .collect();
        let mut anchors = FxHashSet::default();
        anchors.insert((a0, 0));
        anchors.insert((a1, 0));
        anchors.insert((w0, 0));
        let mut stats = PostOptStats::default();
        prune_dangling_spurs(&mut dyn_idx, w, &anchors, &mut edges, &mut stats);

        assert_eq!(stats.spurs_pruned, 8);
        assert_eq!(edges.len(), 2);
        assert_eq!(dyn_idx.live_track_count(), 2);
        assert!(
            edges
                .iter()
                .any(|e| e.track.start == a0 && e.track.end == a1)
        );
        assert!(
            edges
                .iter()
                .any(|e| e.track.start == w0 && e.track.end == w1)
        );
    }

    // 3. run_trace_spreading: double Z-bend chain where two horizontal segments share a
    //    vertical riser and both slide in the same pass, verifying in-place adjacency updates
    //    and CoarseBinGrid synchronization across passes.
    {
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);
        let rails = EscapeRails::build(&board);
        let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, 2);
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let mut dc = 0u64;
        let mut dd = 0u64;
        let routable = [0u8, 1u8];
        let power_mask = [false, false];
        let cfg = PostOptConfig {
            routable_layers: &routable,
            power_layer_mask: &power_mask,
            via_cost_nm: 2_250_000,
            bend_cost_nm: 50_000,
            layer_bias_factor: 0.15,
            power_layer_surcharge_factor: 0.0,
            steiner_pitch_nm: 2_000_000,
            local_steiner_pitch_nm: 500_000,
            enable_via_minimization: false,
            enable_trace_spreading: true,
        };

        // Chain: P1(2,10) -> (2,12) -> (12,12) [near OBS1@(8,12.6)]
        //        -> (12,8) -> (26,8) [near OBS2@(18,7.4)] -> P2(26,10)
        let chain_pts = [
            Point::mm(2.0, 10.0),
            Point::mm(2.0, 12.0),
            Point::mm(12.0, 12.0),
            Point::mm(12.0, 8.0),
            Point::mm(26.0, 8.0),
            Point::mm(26.0, 10.0),
        ];
        let mut edges: Vec<OptEdge> = chain_pts
            .windows(2)
            .map(|pair| {
                let tid = dyn_idx.insert_track(Segment::new(pair[0], pair[1]), w, 0, n1);
                OptEdge {
                    track: make_track(n1, LayerId::TOP, pair[0], pair[1], w),
                    layer_idx: 0,
                    tid: Some(tid),
                }
            })
            .collect();

        let mut ctx = PostOptContext {
            static_idx: &static_idx,
            pour_penalties: &pp,
            rails: &rails,
            dyn_idx: &mut dyn_idx,
            scratch: &mut scratch,
            cfg: &cfg,
            counters: &mut counters,
            dyn_candidates: &mut dc,
            dyn_dist_calls: &mut dd,
            observer: None,
        };
        let mut stats = PostOptStats::default();
        run_trace_spreading(&mut ctx, n1, w, &[], &mut edges, &[], &mut stats);

        assert!(
            stats.spread_moves >= 2,
            "both horizontal runs around OBS1/OBS2 must spread (got {} moves)",
            stats.spread_moves
        );
        assert_eq!(ctx.dyn_idx.live_track_count(), edges.len());
        for e in &edges {
            let tid = e.tid.expect("all surviving spread edges must be live");
            let dt = ctx
                .dyn_idx
                .track(tid)
                .expect("each surviving edge tid must match dyn_idx");
            assert_eq!(dt.seg, e.track.segment());
        }
        // Verify horizontal segment 1 moved south away from OBS1 (y < 12.0) and
        // horizontal segment 2 moved north away from OBS2 (y > 8.0).
        let h1 = edges
            .iter()
            .find(|e| e.track.start.y == e.track.end.y && e.track.start.x < Point::mm(10.0, 0.0).x)
            .expect("first horizontal run should survive");
        let h2 = edges
            .iter()
            .find(|e| e.track.start.y == e.track.end.y && e.track.end.x > Point::mm(14.0, 0.0).x)
            .expect("second horizontal run should survive");
        assert!(
            h1.track.start.y < Nm::from_mm(12.0),
            "first horizontal run should slide south away from OBS1, got {:?}",
            h1.track.start.y
        );
        assert!(
            h2.track.start.y > Nm::from_mm(8.0),
            "second horizontal run should slide north away from OBS2, got {:?}",
            h2.track.start.y
        );
    }

    // 4. Direct verification of `update_edge_endpoints_with_adj` exact adjacency removal
    //    at a shared vertex (and collapse-to-zero cleanup).
    {
        let mut dyn_idx = CoarseBinGrid::with_default_bin_size(board.outline, 2);
        let p0 = Point::mm(4.0, 4.0);
        let p1 = Point::mm(8.0, 4.0);
        let p2 = Point::mm(12.0, 4.0);
        let p3 = Point::mm(8.0, 8.0);
        let t0 = dyn_idx.insert_track(Segment::new(p0, p1), w, 0, n1);
        let t1 = dyn_idx.insert_track(Segment::new(p1, p2), w, 0, n1);
        let mut edges = vec![
            OptEdge {
                track: make_track(n1, LayerId::TOP, p0, p1, w),
                layer_idx: 0,
                tid: Some(t0),
            },
            OptEdge {
                track: make_track(n1, LayerId::TOP, p1, p2, w),
                layer_idx: 0,
                tid: Some(t1),
            },
        ];
        let mut adj = build_adjacency(&edges);
        assert_eq!(adj[&(p1, 0)], vec![0, 1]);

        // Moving edge 0 off shared vertex `p1` must remove ONLY `0` from `adj[&(p1, 0)]`.
        update_edge_endpoints_with_adj(&mut dyn_idx, &mut adj, &mut edges, 0, p0, p3, n1);
        assert_eq!(adj[&(p1, 0)], vec![1]);
        assert_eq!(adj[&(p3, 0)], vec![0]);

        // Collapsing edge 1 to zero length must clear both endpoints from `adj`.
        update_edge_endpoints_with_adj(&mut dyn_idx, &mut adj, &mut edges, 1, p2, p2, n1);
        assert!(edges[1].tid.is_none());
        assert!(!adj.contains_key(&(p1, 0)));
        assert!(!adj.contains_key(&(p2, 0)));
    }
}

#[test]
fn compute_net_anchors_includes_both_copper_center_and_position_for_offset_pad() {
    let mut bb =
        Board::builder("offset_anchor", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(test_rules());
    let n1 = bb.add_net("N1");
    let mut board = bb.build();
    let pad_pos = Point::mm(5.0, 5.0);
    let offset = Point::mm(1.0, 0.0);
    board.pads.push(pcb_core::Pad {
        id: pcb_core::PadId(0),
        name: "P1".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: pad_pos,
        copper_offset: offset,
        shape: pcb_core::PadShape::Circle {
            diameter: Nm::from_mm(1.4),
        },
        rotation_mdeg: 0,
        layers: pcb_core::LayerSet::All,
        net: Some(n1),
        drill: Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    let static_idx = StaticIndex::build(&board, &RouteSeed::default()).expect("static index");
    let anchors = compute_net_anchors(&static_idx, n1, Nm::from_um(200), &[], &[], &[]);
    let copper_center = board.pads[0].copper_center();
    assert_ne!(copper_center, pad_pos);
    assert!(anchors.contains(&(copper_center, 0)));
    assert!(anchors.contains(&(pad_pos, 0)));
}
