use super::*;
use crate::GridRouter;
use pcb_core::{LayerId, Router};

#[test]
fn memory_scales_independently_of_net_count_on_fixed_grid() {
    let cfg = GridConfig::default(); // 0.25 mm pitch
    // 99 * 0.25 mm = 24.75 mm -> nx = 100, ny = 100, nl = 2 => 20,000 cells.
    let build_fixed_grid_board = |net_count: usize| -> Board {
        let mut b = Board::builder(
            format!("scale_{net_count}"),
            Rect::from_mm(0.0, 0.0, 24.75, 24.75),
        )
        .layers(2);
        for i in 0..net_count {
            let net = b.add_net(format!("N{i}"));
            let col = (i % 20) as f64;
            let row = (i / 20) as f64;
            let x = 1.0 + col * 1.1;
            let y = 1.0 + row * 2.0;
            b.add_smd_circle_pad(
                format!("P{i}_A"),
                Point::mm(x, y),
                Nm::from_mm(0.4),
                LayerId(0),
                Some(net),
            );
            b.add_smd_circle_pad(
                format!("P{i}_B"),
                Point::mm(x + 0.5, y + 0.5),
                Nm::from_mm(0.4),
                LayerId(1),
                Some(net),
            );
        }
        let board = b.build();
        board
            .validate()
            .expect("synthetic scaling board must validate");
        board
    };

    let board_2 = build_fixed_grid_board(2);
    let board_200 = build_fixed_grid_board(200);
    let engine_2 = GridEngine::new(&board_2, &cfg).expect("engine 2");
    let engine_200 = GridEngine::new(&board_200, &cfg).expect("engine 200");

    assert_eq!(engine_2.geom.nx, 100);
    assert_eq!(engine_2.geom.ny, 100);
    assert_eq!(engine_2.geom.nl, 2);
    assert_eq!(engine_200.geom.nx, 100);
    assert_eq!(engine_200.geom.ny, 100);
    assert_eq!(engine_200.geom.nl, 2);

    let engine_delta = engine_200.heap_bytes() - engine_2.heap_bytes();
    let pad_grid_delta =
        engine_200.pad_obstacles.heap_bytes() - engine_2.pad_obstacles.heap_bytes();
    assert!(
        engine_delta <= 64 * 1024,
        "expected GridEngine 200-vs-2 net delta <= 64 KiB, got {engine_delta} B"
    );
    assert!(
        pad_grid_delta <= 64 * 1024,
        "expected PadObstacleGrid 200-vs-2 net delta <= 64 KiB, got {pad_grid_delta} B"
    );
}

#[test]
fn memory_combined_unit_scale_stays_under_budget() {
    // Synthetic 270x108 mm, 4-layer, 312-net board at default 0.25 mm pitch (~1.87M cells).
    let mut b =
        Board::builder("combined_unit_synth", Rect::from_mm(0.0, 0.0, 270.0, 108.0)).layers(4);
    for i in 0..312usize {
        let net = b.add_net(format!("N{i}"));
        let col = (i % 26) as f64;
        let row = (i / 26) as f64;
        let x = 5.0 + col * 10.0;
        let y = 5.0 + row * 8.0;
        b.add_smd_circle_pad(
            format!("P{i}_A"),
            Point::mm(x, y),
            Nm::from_mm(0.8),
            LayerId(0),
            Some(net),
        );
        b.add_smd_circle_pad(
            format!("P{i}_B"),
            Point::mm(x + 3.0, y + 2.0),
            Nm::from_mm(0.8),
            LayerId(3),
            Some(net),
        );
    }
    let board = b.build();
    board
        .validate()
        .expect("synthetic combined_unit board must validate");

    let cfg = GridConfig::default();
    let engine = GridEngine::new(&board, &cfg).expect("engine init");
    assert_eq!(engine.geom.nx, 1081);
    assert_eq!(engine.geom.ny, 433);
    assert_eq!(engine.geom.nl, 4);

    let pad_bytes = engine.pad_obstacles.heap_bytes();
    let total_bytes = engine.heap_bytes();
    assert!(
        pad_bytes <= 64 * 1024 * 1024,
        "PadObstacleGrid heap_bytes ({pad_bytes} B) exceeded 64 MiB cap"
    );
    assert!(
        total_bytes <= 512 * 1024 * 1024,
        "GridEngine heap_bytes ({total_bytes} B) exceeded 512 MiB cap"
    );
}

#[test]
fn grid_geom_helpers_halo_perimeter_and_router_name() {
    assert_eq!(GridRouter::default().name(), "grid-pathfinder");

    let geom = GridGeom {
        origin_x: 1_000_000,
        origin_y: 2_000_000,
        pitch: 500_000,
        nx: 20,
        ny: 10,
        nl: 2,
    };
    // snap_point rounds to nearest grid cell and clamps to [0, nx-1] x [0, ny-1]
    assert_eq!(geom.snap_point(Point::nm(2_200_000, 3_600_000)), (2, 3));
    assert_eq!(geom.snap_point(Point::nm(0, 0)), (0, 0));
    assert_eq!(geom.snap_point(Point::nm(50_000_000, 50_000_000)), (19, 9));

    // offset_xy checks all 4 boundary conditions
    assert_eq!(geom.offset_xy(5, 4, 2, -1), Some((7, 3)));
    assert_eq!(geom.offset_xy(0, 4, -1, 0), None);
    assert_eq!(geom.offset_xy(5, 0, 0, -1), None);
    assert_eq!(geom.offset_xy(19, 4, 1, 0), None);
    assert_eq!(geom.offset_xy(5, 9, 0, 1), None);

    // bbox_cell_range maps a non-origin Rect + reach into clamped half-open cell ranges
    let rect = Rect::new(
        Point::nm(3_000_000, 3_500_000),
        Point::nm(5_000_000, 4_500_000),
    );
    let (x0, x1, y0, y1) = geom.bbox_cell_range(rect, 500_000.0);
    assert_eq!((x0, x1, y0, y1), (2, 11, 1, 8));

    // build_disk_halo returns symmetric Euclidean disk offsets with strict `< required_nm`
    let halo_exact = build_disk_halo(1_000_000.0, 500_000.0);
    assert!(halo_exact.contains(&(0, 0)));
    assert!(halo_exact.contains(&(1, 1)));
    assert!(!halo_exact.contains(&(2, 0)));
    let halo = build_disk_halo(1_050_000.0, 500_000.0);
    assert!(halo.contains(&(2, 0)));
    assert!(halo.contains(&(-2, 0)));
    assert!(halo.contains(&(0, 2)));
    assert!(!halo.contains(&(2, 1)));
}

#[test]
fn diag_halo_symmetry_and_x_crossing_conflict_detection() {
    // Pitch = 0.50 mm, trace_width = 0.15 mm, clearance = 0.15 mm -> req_tt = 0.30 mm < 0.353 mm (pitch / sqrt(2)).
    // Endpoints do NOT conflict across the square, so only same-square X-crossing catches it!
    let mut b = Board::builder("diag_x", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).layers(1);
    b = b.rules(pcb_core::DesignRules {
        trace_width: Nm::from_mm(0.15),
        clearance: Nm::from_mm(0.15),
        ..Default::default()
    });
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
    let board = b.build();
    let cfg = GridConfig {
        pitch: Nm::from_mm(0.5),
        ..Default::default()
    };
    let mut engine = GridEngine::new(&board, &cfg).expect("engine");

    let sq = engine.idx(6, 6, 0);
    let r_slash = NetRoute {
        net_id: n1,
        rule_idx: engine.rule_index_for_net(n1),
        paths: vec![],
        track_cells: vec![engine.idx(6, 6, 0), engine.idx(7, 7, 0)],
        diag_slash_cells: vec![sq],
        diag_bslash_cells: vec![],
        vias: vec![],
        stub_segments: vec![],
        stub_check_cells: vec![],
        necked_stub_checks: vec![],
        seeded_vias: vec![],
        seeded_geometry: None,
    };
    let r_bslash = NetRoute {
        net_id: n2,
        rule_idx: engine.rule_index_for_net(n2),
        paths: vec![],
        track_cells: vec![engine.idx(7, 6, 0), engine.idx(6, 7, 0)],
        diag_slash_cells: vec![],
        diag_bslash_cells: vec![sq],
        vias: vec![],
        stub_segments: vec![],
        stub_check_cells: vec![],
        necked_stub_checks: vec![],
        seeded_vias: vec![],
        seeded_geometry: None,
    };

    engine.stamp_net(&r_slash, 1);
    assert!(!engine.has_conflict(&r_slash, &[], 0));
    assert_eq!(engine.occ_diag_slash[sq], 1);
    assert_eq!(engine.occ_diag_bslash[sq], 1);

    engine.stamp_net(&r_bslash, 1);
    assert!(
        engine.has_conflict(&r_slash, &[], 0),
        "slash route must detect X-crossing"
    );
    assert!(
        engine.has_conflict(&r_bslash, &[], 1),
        "bslash route must detect X-crossing"
    );

    engine.stamp_net(&r_bslash, -1);
    engine.stamp_net(&r_slash, -1);
    assert_eq!(engine.occ_diag_slash[sq], 0);
    assert_eq!(engine.occ_diag_bslash[sq], 0);

    // Also check stub_check_cells conflict boundary (occ == 1 -> false, occ == 2 -> true)
    // and diag_bslash_cells boundary (occ == 1 -> false, occ == 2 -> true).
    let stub_c = engine.idx(2, 2, 0);
    let r_stub = NetRoute {
        net_id: n1,
        rule_idx: 0,
        paths: vec![],
        track_cells: vec![],
        diag_slash_cells: vec![],
        diag_bslash_cells: vec![],
        vias: vec![],
        stub_segments: vec![],
        stub_check_cells: vec![stub_c],
        necked_stub_checks: vec![],
        seeded_vias: vec![],
        seeded_geometry: None,
    };
    engine.occ_track[stub_c] = 1;
    assert!(!engine.has_conflict(&r_stub, &[], 0));
    engine.occ_track[stub_c] = 2;
    assert!(engine.has_conflict(&r_stub, &[], 0));
    engine.occ_track[stub_c] = 0;

    engine.occ_diag_bslash[sq] = 1;
    assert!(!engine.has_conflict(&r_bslash, &[], 1));
    engine.occ_diag_bslash[sq] = 2;
    assert!(engine.has_conflict(&r_bslash, &[], 1));
    engine.occ_diag_bslash[sq] = 0;
}

#[test]
fn halo_table_is_empty_offset_diag_xy_and_invert_halo() {
    let empty = HaloTable {
        tt: vec![],
        tv: vec![],
        vt: vec![],
        vv: vec![],
        slash_to_track: vec![],
        track_to_slash: vec![],
        bslash_to_track: vec![],
        track_to_bslash: vec![],
        slash_to_via: vec![],
        via_to_slash: vec![],
        bslash_to_via: vec![],
        via_to_bslash: vec![],
    };
    assert!(empty.is_empty());

    let mut cases: Vec<HaloTable> = (0..10)
        .map(|_| HaloTable {
            tt: vec![],
            tv: vec![],
            vt: vec![],
            vv: vec![],
            slash_to_track: vec![],
            track_to_slash: vec![],
            bslash_to_track: vec![],
            track_to_bslash: vec![],
            slash_to_via: vec![],
            via_to_slash: vec![],
            bslash_to_via: vec![],
            via_to_bslash: vec![],
        })
        .collect();
    cases[0].tt.push((0, 0));
    cases[1].tv.push((0, 0));
    cases[2].vt.push((0, 0));
    cases[3].vv.push((0, 0));
    cases[4].slash_to_track.push((0, 0));
    cases[5].bslash_to_track.push((0, 0));
    cases[6].slash_to_via.push((0, 0));
    cases[7].bslash_to_via.push((0, 0));
    cases[8].via_to_slash.push((0, 0));
    cases[9].via_to_bslash.push((0, 0));
    for (i, t) in cases.iter().enumerate() {
        assert!(
            !t.is_empty(),
            "HaloTable field {i} must make is_empty false"
        );
    }

    // GridGeom::offset_diag_xy exact bounds on 4 x 5 grid (valid diag corners: x in 0..=2, y in 0..=3)
    let geom = GridGeom {
        nx: 4,
        ny: 5,
        nl: 1,
        origin_x: 0,
        origin_y: 0,
        pitch: 100_000,
    };
    assert_eq!(geom.offset_diag_xy(1, 1, 1, 1), Some((2, 2)));
    assert_eq!(geom.offset_diag_xy(2, 2, -1, -1), Some((1, 1)));
    assert_eq!(geom.offset_diag_xy(0, 0, 0, 0), Some((0, 0)));
    assert_eq!(geom.offset_diag_xy(2, 3, 0, 0), Some((2, 3)));
    assert_eq!(geom.offset_diag_xy(0, 1, -1, 0), None);
    assert_eq!(geom.offset_diag_xy(1, 0, 0, -1), None);
    assert_eq!(geom.offset_diag_xy(2, 1, 1, 0), None);
    assert_eq!(geom.offset_diag_xy(1, 3, 0, 1), None);

    // invert_halo exact negation
    assert_eq!(invert_halo(&[(2, -3), (-1, 4)]), vec![(-2, 3), (1, -4)]);
}

#[test]
fn annulus_builders_match_exact_euclidean_geometry() {
    let pitch = 10.0f64;
    assert!(build_disk_annulus(20.0, 10.0, pitch).is_empty());
    assert!(build_disk_annulus(10.0, 10.0, pitch).is_empty());
    assert_eq!(build_disk_annulus(0.0, 10.0, pitch), vec![(0, 0)]);
    assert_eq!(
        build_disk_annulus(0.0, 100.5f64.sqrt(), pitch),
        vec![(0, 0)]
    );
    let mut ring = build_disk_annulus(100.5f64.sqrt(), 15.0, pitch);
    ring.sort_unstable();
    let mut expected_ring = vec![
        (-1, -1),
        (-1, 0),
        (-1, 1),
        (0, -1),
        (0, 1),
        (1, -1),
        (1, 0),
        (1, 1),
    ];
    expected_ring.sort_unstable();
    assert_eq!(ring, expected_ring);

    // Brute-force oracle for build_diag_to_point_annulus on both `/` and `\`
    assert!(build_diag_to_point_annulus(20.0, 10.0, pitch, true).is_empty());
    assert!(build_diag_to_point_annulus(10.0, 10.0, pitch, false).is_empty());
    for is_slash in [true, false] {
        let seg = if is_slash {
            Segment::new(Point::nm(0, 0), Point::nm(10, 10))
        } else {
            Segment::new(Point::nm(10, 0), Point::nm(0, 10))
        };
        for (inner, outer) in [(0.0, 15.0), (100.5f64.sqrt(), 22.0), (0.0, 100.5f64.sqrt())] {
            let mut got = build_diag_to_point_annulus(inner, outer, pitch, is_slash);
            got.sort_unstable();
            let mut expected: Vec<(i32, i32)> = Vec::new();
            for dy in -5i32..=6i32 {
                for dx in -5i32..=6i32 {
                    let d = point_to_segment_distance_nm(
                        Point::nm(dx as i64 * 10, dy as i64 * 10),
                        seg,
                    );
                    let dist_sq = d * d;
                    let above_inner = inner <= 0.0 || dist_sq + 1.0 >= inner * inner;
                    if above_inner && dist_sq + 1.0 < outer * outer {
                        expected.push((dx, dy));
                    }
                }
            }
            expected.sort_unstable();
            assert_eq!(
                got, expected,
                "diag annulus mismatch for is_slash={is_slash} [{inner}, {outer})"
            );
        }
    }
}

#[test]
fn rule_halos_annular_deltas_static_checks_and_stub_halo_stamping() {
    use pcb_core::{DesignRules, KeepoutRestrictions, LayerId, LayerSet, Polygon};

    // 1. Multi-rule board with cutout + tracks keepout
    let mut b = Board::builder("grid_unit", Rect::from_mm(0.0, 0.0, 12.0, 12.0))
        .layers(2)
        .rules(DesignRules {
            trace_width: Nm::from_mm(0.2),
            clearance: Nm::from_mm(0.2),
            via_diameter: Nm::from_mm(0.6),
            via_drill: Nm::from_mm(0.3),
            edge_clearance: Nm::from_mm(0.5),
            ..Default::default()
        });
    let n_base = b.add_net("BASE");
    let n_wide = b.add_net_with_rules("WIDE", Some(Nm::from_mm(0.6)), None);
    let n_clr = b.add_net_with_rules("CLR", None, Some(Nm::from_mm(0.6)));
    // Cutout [5.0..6.0, 5.0..6.0]
    b.add_cutout(Polygon::from_rect(Rect::from_mm(5.0, 5.0, 6.0, 6.0)));
    // Tracks-only keepout [8.0..9.0, 2.0..3.0] on layer 0
    b.add_keepout_with_restrictions(
        "KO_T",
        Rect::from_mm(8.0, 2.0, 9.0, 3.0),
        LayerSet::Single(LayerId(0)),
        KeepoutRestrictions {
            tracks: true,
            vias: false,
            copper_pours: false,
        },
    );
    let board = b.build();
    let cfg = GridConfig {
        pitch: Nm::from_mm(0.5),
        ..Default::default()
    };
    let mut engine = GridEngine::new(&board, &cfg).expect("engine");

    // rule_index_for_net & needs_pairwise_delta
    let idx_base = engine.rule_index_for_net(n_base);
    let idx_wide = engine.rule_index_for_net(n_wide);
    let idx_clr = engine.rule_index_for_net(n_clr);
    assert_ne!(idx_wide, idx_base);
    assert_ne!(idx_clr, idx_base);
    assert_ne!(idx_wide, idx_clr);
    assert!(!engine.needs_pairwise_delta(idx_base));
    assert!(engine.needs_pairwise_delta(idx_wide));
    assert!(engine.needs_pairwise_delta(idx_clr));

    // apply_annular_net_deltas & rollback_annular_net_deltas
    let r_base = NetRoute {
        net_id: n_base,
        rule_idx: idx_base,
        paths: vec![],
        track_cells: vec![engine.idx(4, 4, 0)],
        diag_slash_cells: vec![],
        diag_bslash_cells: vec![],
        vias: vec![],
        stub_segments: vec![],
        stub_check_cells: vec![],
        necked_stub_checks: vec![],
        seeded_vias: vec![],
        seeded_geometry: None,
    };
    let routes = vec![Some(r_base), None];
    engine.apply_annular_net_deltas(&routes, 1, idx_base);
    assert!(engine.temp_net_occ_t.is_empty());
    engine.apply_annular_net_deltas(&routes, 1, idx_clr);
    assert!(!engine.temp_net_occ_t.is_empty());
    let outer_cell = engine.idx(5, 4, 0);
    assert!(engine.occ_track[outer_cell] >= 1);
    engine.rollback_annular_net_deltas();
    assert_eq!(engine.occ_track[outer_cell], 0);

    // is_static_diag_blocked
    let free_sq = engine.idx(2, 2, 0);
    let saved = engine.static_flags[free_sq];
    engine.static_flags[free_sq] = 0;
    assert!(!engine.is_static_diag_blocked(free_sq, true));
    assert!(!engine.is_static_diag_blocked(free_sq, false));
    engine.static_flags[free_sq] = STATIC_DIAG_SLASH_BLOCKED;
    assert!(engine.is_static_diag_blocked(free_sq, true));
    assert!(!engine.is_static_diag_blocked(free_sq, false));
    engine.static_flags[free_sq] = STATIC_DIAG_BSLASH_BLOCKED;
    assert!(!engine.is_static_diag_blocked(free_sq, true));
    assert!(engine.is_static_diag_blocked(free_sq, false));
    engine.static_flags[free_sq] = saved;

    // is_track_cell_statically_blocked:
    // Cell (15, 5) = (7.5mm, 2.5mm) is 0.5mm from KO_T (x=8.0):
    // base_w=0.2 (half=0.1) -> false; wide_w=1.2mm (half=0.6) -> true; exact w=1.0mm (half=0.5) -> false
    let c_ko = engine.idx(15, 5, 0);
    assert!(!engine.is_track_cell_statically_blocked(15, 5, 0, c_ko, Nm::from_mm(0.2)));
    assert!(engine.is_track_cell_statically_blocked(15, 5, 0, c_ko, Nm::from_mm(1.2)));
    assert!(!engine.is_track_cell_statically_blocked(15, 5, 0, c_ko, Nm::from_mm(1.0)));
    // Cell (9, 11) = (4.5mm, 5.5mm) is 0.5mm from cutout (x=5.0); edge_clearance=0.5mm ->
    // base edge_t = 0.6mm (blocked), neckdown w=0.0 -> edge_t=0.5mm -> margin == edge_t -> NOT blocked!
    let c_cut = engine.idx(9, 11, 0);
    assert!(engine.is_track_cell_statically_blocked(9, 11, 0, c_cut, Nm::from_mm(0.2)));
    assert!(!engine.is_track_cell_statically_blocked(9, 11, 0, c_cut, Nm::ZERO));

    // is_diag_statically_blocked: both `/` and `\`, base vs wide vs neckdown, cutout + keepout
    // Square (15, 5) spans [7.5..8.0, 2.5..3.0], right edge x=8.0 touches KO_T [8..9, 2..3]:
    // `/` goes (7.5,2.5)->(8.0,3.0) (d=0 -> blocked), `\` goes (8.0,2.5)->(7.5,3.0) (d=0 -> blocked).
    // Square (14, 5) spans [7.0..7.5, 2.5..3.0] -> 0.5mm from KO_T:
    // base (half=0.1) -> false, wide (w=1.2, half=0.6) -> true, exact (w=1.0, half=0.5) -> false!
    let sq_ko = engine.idx(14, 5, 0);
    for is_slash in [true, false] {
        assert!(!engine.is_diag_statically_blocked(14, 5, 0, sq_ko, is_slash, Nm::from_mm(0.2)));
        assert!(engine.is_diag_statically_blocked(14, 5, 0, sq_ko, is_slash, Nm::from_mm(1.2)));
        assert!(!engine.is_diag_statically_blocked(14, 5, 0, sq_ko, is_slash, Nm::from_mm(1.0)));
    }
    // Square (8, 11) spans [4.0..4.5, 5.5..6.0] -> 0.5mm from cutout (x=5.0), edge_clearance=0.5:
    // base (edge_t=0.6) -> blocked; neck (w=0.0, edge_t=0.5) -> NOT blocked!
    let sq_cut = engine.idx(8, 11, 0);
    for is_slash in [true, false] {
        assert!(engine.is_diag_statically_blocked(8, 11, 0, sq_cut, is_slash, Nm::from_mm(0.2)));
        assert!(!engine.is_diag_statically_blocked(8, 11, 0, sq_cut, is_slash, Nm::ZERO));
    }

    // is_segment_board_margin_at_least on cutout board:
    // start fails, end fails, exact boundary passes, midpoint grazes cutout corner fails
    assert!(!engine.is_segment_board_margin_at_least(
        Segment::new(Point::mm(4.6, 5.5), Point::mm(3.0, 5.5)),
        500_000.0
    ));
    assert!(!engine.is_segment_board_margin_at_least(
        Segment::new(Point::mm(3.0, 5.5), Point::mm(4.6, 5.5)),
        500_000.0
    ));
    assert!(engine.is_segment_board_margin_at_least(
        Segment::new(Point::mm(4.5, 5.5), Point::mm(4.5, 4.5)),
        500_000.0
    ));
    // Diagonal whose endpoints are > 0.6mm from cutout [5..6, 5..6] but midpoint passes 0.35mm from (5,5)
    assert!(!engine.is_segment_board_margin_at_least(
        Segment::new(Point::mm(4.0, 5.5), Point::mm(5.5, 4.0)),
        600_000.0
    ));
    assert!(engine.is_segment_board_margin_at_least(
        Segment::new(Point::mm(4.0, 5.5), Point::mm(5.5, 4.0)),
        200_000.0
    ));

    // Rect-only board branch of is_segment_board_margin_at_least and is_track_cell_statically_blocked
    let rect_board = Board::builder("rect_seg", Rect::from_mm(0.0, 0.0, 10.0, 10.0))
        .layers(1)
        .build();
    let rect_eng = GridEngine::new(&rect_board, &cfg).expect("rect_eng");
    assert!(rect_eng.is_segment_board_margin_at_least(
        Segment::new(Point::mm(2.0, 2.0), Point::mm(8.0, 2.0)),
        1_000_000.0
    ));
    assert!(!rect_eng.is_segment_board_margin_at_least(
        Segment::new(Point::mm(0.2, 2.0), Point::mm(8.0, 2.0)),
        1_000_000.0
    ));

    // collect_route_halo_cells stub_segments stamping (zero radius, full disk, and outer annulus)
    let empty_table = HaloTable {
        tt: vec![],
        tv: vec![],
        vt: vec![],
        vv: vec![],
        slash_to_track: vec![],
        track_to_slash: vec![],
        bslash_to_track: vec![],
        track_to_bslash: vec![],
        slash_to_via: vec![],
        via_to_slash: vec![],
        bslash_to_via: vec![],
        via_to_bslash: vec![],
    };
    let stub_seg = Segment::new(engine.cell_point(4, 4), engine.cell_point(6, 4));
    let stub_route = NetRoute {
        net_id: n_base,
        rule_idx: 0,
        paths: vec![],
        track_cells: vec![],
        diag_slash_cells: vec![],
        diag_bslash_cells: vec![],
        vias: vec![],
        stub_segments: vec![StubSegment {
            seg: stub_seg,
            layer: 0,
            width: board.rules.trace_width,
        }],
        stub_check_cells: vec![],
        necked_stub_checks: vec![],
        seeded_vias: vec![],
        seeded_geometry: None,
    };
    let (mut st, mut sv, mut ss, mut sb) = (vec![], vec![], vec![], vec![]);
    collect_route_halo_cells(
        engine.geom,
        &stub_route,
        Some(&empty_table),
        false,
        board.rules.trace_width,
        (0.0, 0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0, 0.0),
        board.rules.via_diameter,
        &mut st,
        &mut sv,
        &mut ss,
        &mut sb,
    );
    assert!(st.is_empty() && sv.is_empty() && ss.is_empty() && sb.is_empty());

    let pitch_f = engine.geom.pitch as f64;
    // Full disk: in = 0.0, out_tt = 1.2 * pitch, out_tv = 1.7 * pitch
    collect_route_halo_cells(
        engine.geom,
        &stub_route,
        Some(&empty_table),
        false,
        board.rules.trace_width,
        (0.0, 1.2 * pitch_f, 0.0, 1.7 * pitch_f),
        (0.0, 0.0, 0.0, 0.0),
        board.rules.via_diameter,
        &mut st,
        &mut sv,
        &mut ss,
        &mut sb,
    );
    assert!(st.contains(&(engine.idx(5, 4, 0) as u32)));
    assert!(st.contains(&(engine.idx(5, 5, 0) as u32)));
    assert!(!st.contains(&(engine.idx(5, 6, 0) as u32)));
    assert!(sv.contains(&(engine.idx(5, 5, 0) as u32)));
    assert!(ss.contains(&(engine.idx(4, 4, 0) as u32)));
    assert!(sb.contains(&(engine.idx(4, 4, 0) as u32)));

    // Proper annulus: in_tt = 0.8 * pitch, out_tt = 1.6 * pitch; in_tv = 1.2 * pitch, out_tv = 2.2 * pitch
    collect_route_halo_cells(
        engine.geom,
        &stub_route,
        Some(&empty_table),
        false,
        board.rules.trace_width,
        (0.8 * pitch_f, 1.6 * pitch_f, 1.2 * pitch_f, 2.2 * pitch_f),
        (0.0, 0.0, 0.0, 0.0),
        board.rules.via_diameter,
        &mut st,
        &mut sv,
        &mut ss,
        &mut sb,
    );
    // On-segment cell (5, 4) has d = 0 < in_tt -> excluded from annulus!
    assert!(!st.contains(&(engine.idx(5, 4, 0) as u32)));
    // Cell (5, 5) has d = 1.0 * pitch in [0.8, 1.6) -> included in st, excluded from sv (d < 1.2)!
    assert!(st.contains(&(engine.idx(5, 5, 0) as u32)));
    assert!(!sv.contains(&(engine.idx(5, 5, 0) as u32)));
    // Cell (5, 6) has d = 2.0 * pitch in [1.2, 2.2) -> included in sv, excluded from st!
    assert!(sv.contains(&(engine.idx(5, 6, 0) as u32)));
    assert!(!st.contains(&(engine.idx(5, 6, 0) as u32)));
    // Diagonal squares at y=5 (distance 1.0*pitch to stub at y=4) lie in [0.8, 1.6)
    assert!(ss.contains(&(engine.idx(4, 5, 0) as u32)));
    assert!(sb.contains(&(engine.idx(4, 5, 0) as u32)));
    // Diagonal squares directly touching stub (y=4, d=0) excluded from annulus
    assert!(!ss.contains(&(engine.idx(4, 4, 0) as u32)));
    assert!(!sb.contains(&(engine.idx(4, 4, 0) as u32)));
}

#[test]
fn grid_engine_rejects_u32_wrapping_board_dimensions() {
    let cfg = GridConfig::default();
    let pitch = cfg.pitch.0;
    let wrap_span = (1_i64 << 32) * pitch;
    let router = GridRouter::new(cfg);

    // (width / pitch) + 1 == 2^32 + 1, which silently wraps to 1 if cast to u32 before checking.
    let wide_board = Board::builder(
        "u32_wrap_x",
        Rect::new(Point::nm(0, 0), Point::nm(wrap_span, 10 * pitch)),
    )
    .layers(2)
    .build();
    assert!(wide_board.validate().is_ok());
    let err_x = router.route(&wide_board).unwrap_err();
    assert!(
        matches!(err_x, RouteError::Unsupported(_)),
        "expected RouteError::Unsupported for u32-wrapping nx, got {err_x:?}"
    );

    // Same wrap along the y-axis: (height / pitch) + 1 == 2^32 + 1.
    let tall_board = Board::builder(
        "u32_wrap_y",
        Rect::new(Point::nm(0, 0), Point::nm(10 * pitch, wrap_span)),
    )
    .layers(2)
    .build();
    assert!(tall_board.validate().is_ok());
    let err_y = router.route(&tall_board).unwrap_err();
    assert!(
        matches!(err_y, RouteError::Unsupported(_)),
        "expected RouteError::Unsupported for u32-wrapping ny, got {err_y:?}"
    );
}

#[test]
fn grid_geom_try_new_enforces_bounds_and_checked_arithmetic() {
    // Non-zero origin at the exact MAX_GRID_CELLS (10_000 x 1_000 x 2 = 20_000_000) boundary.
    let exact_rect = Rect::new(
        Point::nm(100, 200),
        Point::nm(100 + 9_999 * 10, 200 + 999 * 10),
    );
    let geom = GridGeom::try_new(exact_rect, 2, Nm(10)).expect("exact MAX_GRID_CELLS should fit");
    assert_eq!(geom.nx, 10_000);
    assert_eq!(geom.ny, 1_000);
    assert_eq!(geom.nl, 2);
    assert_eq!(geom.origin_x, 100);
    assert_eq!(geom.origin_y, 200);
    assert_eq!(geom.pitch, 10);
    assert_eq!(geom.total_cells(), 20_000_000);

    // One extra column pushes total above MAX_GRID_CELLS.
    let over_rect = Rect::new(
        Point::nm(100, 200),
        Point::nm(100 + 10_000 * 10, 200 + 999 * 10),
    );
    assert!(matches!(
        GridGeom::try_new(over_rect, 2, Nm(10)),
        Err(RouteError::Unsupported(_))
    ));

    // Zero layers -> total == 0 -> Unsupported.
    let unit_rect = Rect::new(Point::nm(0, 0), Point::nm(10, 10));
    assert!(matches!(
        GridGeom::try_new(unit_rect, 0, Nm(10)),
        Err(RouteError::Unsupported(_))
    ));

    // 256 layers exceeds u8::MAX even though total_cells (256 * 2 * 2) <= MAX_GRID_CELLS.
    assert!(matches!(
        GridGeom::try_new(unit_rect, 256, Nm(10)),
        Err(RouteError::Unsupported(_))
    ));

    // u128 multiplication overflow (nx ~ 2^63, ny ~ 2^63, nl = 4 -> > u128::MAX).
    let huge_rect = Rect::new(Point::nm(0, 0), Point::nm(i64::MAX, i64::MAX));
    assert!(matches!(
        GridGeom::try_new(huge_rect, 4, Nm(1)),
        Err(RouteError::Unsupported(_))
    ));

    // Non-positive pitch -> InvalidBoard.
    assert!(matches!(
        GridGeom::try_new(unit_rect, 2, Nm::ZERO),
        Err(RouteError::InvalidBoard(_))
    ));
    assert!(matches!(
        GridGeom::try_new(unit_rect, 2, Nm(-10)),
        Err(RouteError::InvalidBoard(_))
    ));

    // Inverted outline (negative width or height) -> InvalidBoard.
    let neg_w = Rect {
        min: Point::nm(20, 0),
        max: Point::nm(10, 10),
    };
    let neg_h = Rect {
        min: Point::nm(0, 20),
        max: Point::nm(10, 10),
    };
    assert!(matches!(
        GridGeom::try_new(neg_w, 2, Nm(10)),
        Err(RouteError::InvalidBoard(_))
    ));
    assert!(matches!(
        GridGeom::try_new(neg_h, 2, Nm(10)),
        Err(RouteError::InvalidBoard(_))
    ));
}

#[test]
fn new_seeded_power_diag_cost_and_ripup_partitioning() {
    use pcb_core::{Layer, LayerId, LayerRole, RouteSeed, Track, Via};

    let mut b = Board::builder("new_seeded_test", Rect::from_mm(0.0, 0.0, 10.0, 10.0))
        .custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
            Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
        ]);
    let n_skip = b.add_net("SKIP");
    let n_one_pad = b.add_net("ONE_PAD");
    let n_routable = b.add_net("ROUTABLE");

    for (name, net, x) in [
        ("SK1", n_skip, 2.0),
        ("SK2", n_skip, 4.0),
        ("OP1", n_one_pad, 6.0),
        ("R1", n_routable, 2.0),
        ("R2", n_routable, 8.0),
    ] {
        let y = if net == n_routable { 8.0 } else { 2.0 };
        b.add_smd_circle_pad(
            name,
            Point::mm(x, y),
            Nm::from_mm(0.5),
            LayerId(0),
            Some(net),
        );
    }
    let board = b.build();

    let mk_track = |net, y| Track {
        net,
        layer: LayerId(0),
        start: Point::mm(2.0, y),
        end: Point::mm(4.0, y),
        width: Nm::from_um(250),
    };
    let mk_via = |net, x| Via {
        net,
        position: Point::mm(x, 5.0),
        diameter: Nm::from_um(600),
        drill: Nm::from_um(300),
        start_layer: LayerId(0),
        end_layer: LayerId(2),
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    let seed = RouteSeed {
        allow_power_layer_tracks: true,
        allow_ripup: true,
        skip_nets: vec![n_skip],
        existing_tracks: vec![
            mk_track(n_skip, 2.0),
            mk_track(n_one_pad, 3.0),
            mk_track(n_routable, 8.0),
        ],
        existing_vias: vec![
            mk_via(n_skip, 2.0),
            mk_via(n_one_pad, 4.0),
            mk_via(n_routable, 6.0),
        ],
        ..Default::default()
    };

    let cfg = GridConfig {
        ortho_cost: 100,
        diag_cost: 141,
        ..Default::default()
    };
    let engine = GridEngine::new_seeded(&board, &cfg, &seed).unwrap();
    let expected_diag = ((u64::from(cfg.power_layer_track_cost) * 141) / 100) as u32;
    assert_eq!(
        engine.layer_power_penalty_ortho[1],
        cfg.power_layer_track_cost
    );
    assert_eq!(engine.layer_power_penalty_diag[1], expected_diag);
    assert_eq!(engine.fixed_copper.tracks.len(), 2);
    assert_eq!(engine.ripup_tracks.len(), 1);
    assert_eq!(engine.ripup_tracks[0].net, n_routable);
    assert_eq!(engine.fixed_copper.vias.len(), 2);
    assert_eq!(engine.ripup_vias.len(), 1);
    assert_eq!(engine.ripup_vias[0].net, n_routable);

    // ortho_cost == 0 fallback must not divide by zero and must equal power_layer_track_cost.
    let cfg_zero = GridConfig {
        ortho_cost: 0,
        diag_cost: 141,
        ..Default::default()
    };
    let engine_zero = GridEngine::new_seeded(&board, &cfg_zero, &seed).unwrap();
    assert_eq!(
        engine_zero.layer_power_penalty_diag[1],
        cfg_zero.power_layer_track_cost
    );

    // power_layer_track_cost == 0 disables the power-layer surcharge.
    let cfg_free_power = GridConfig {
        power_layer_track_cost: 0,
        ..Default::default()
    };
    let engine_free = GridEngine::new_seeded(&board, &cfg_free_power, &seed).unwrap();
    assert_eq!(engine_free.layer_power_penalty_ortho[1], 0);
    assert_eq!(engine_free.layer_power_penalty_diag[1], 0);

    // apply_annular_net_deltas with a seeded_via on `other` and a wider/higher-clearance active netclass.
    let mut b2 = Board::builder("annular_seeded", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).layers(2);
    let n_base = b2.add_net("BASE");
    let n_wide = b2.add_net_with_rules("WIDE", Some(Nm::from_um(500)), Some(Nm::from_um(400)));
    let board2 = b2.build();
    let mut eng2 = GridEngine::new_seeded(&board2, &cfg, &RouteSeed::default()).unwrap();
    let wide_rule_idx = eng2.rule_index_for_net(n_wide);
    let base_rule_idx = eng2.rule_index_for_net(n_base);
    let other = NetRoute {
        net_id: n_base,
        rule_idx: base_rule_idx,
        paths: Vec::new(),
        track_cells: Vec::new(),
        diag_slash_cells: Vec::new(),
        diag_bslash_cells: Vec::new(),
        vias: Vec::new(),
        stub_segments: Vec::new(),
        stub_check_cells: Vec::new(),
        necked_stub_checks: Vec::new(),
        seeded_vias: vec![(Point::mm(5.0, 5.0), Nm::from_um(600), 0, 1)],
        seeded_geometry: None,
    };
    eng2.apply_annular_net_deltas(&[Some(other.clone())], 99, wide_rule_idx);
    // base r_vt = 300 + 125 + 200 = 625um; req_vt = 300 + 250 + 400 = 950um.
    // Cell at (5.75, 5.0) is 750um in [625, 950) -> occ_track == 1.
    // Cell at (6.00, 5.0) is 1000um >= 950 -> occ_track == 0.
    let (xt_in, yt_in) = eng2.snap_point(Point::mm(5.75, 5.0));
    let (xt_out, yt_out) = eng2.snap_point(Point::mm(6.0, 5.0));
    assert_eq!(eng2.occ_track[eng2.idx(xt_in, yt_in, 0)], 1);
    assert_eq!(eng2.occ_track[eng2.idx(xt_out, yt_out, 0)], 0);
    // base r_vv = 600 + 200 = 800um; req_vv = 600 + 400 = 1000um.
    // Cell at (5.75, 5.5) is sqrt(0.75^2 + 0.5^2) = 901.4um in [800, 1000) -> occ_via == 1.
    // Cell at (6.00, 5.0) is 1000um >= 1000 -> occ_via == 0.
    let (xv_in, yv_in) = eng2.snap_point(Point::mm(5.75, 5.5));
    assert_eq!(eng2.occ_via[eng2.idx(xv_in, yv_in, 0)], 1);
    assert_eq!(eng2.occ_via[eng2.idx(xt_out, yt_out, 0)], 0);
    eng2.rollback_annular_net_deltas();

    // has_conflict on seeded_vias for occ_via = 0, 1, 2.
    let (vx, vy) = eng2.snap_point(Point::mm(5.0, 5.0));
    let via_id = eng2.idx(vx, vy, 0);
    eng2.occ_via[via_id] = 0;
    assert!(!eng2.has_conflict(&other, &[], 0));
    eng2.occ_via[via_id] = 1;
    assert!(!eng2.has_conflict(&other, &[], 0));
    eng2.occ_via[via_id] = 2;
    assert!(eng2.has_conflict(&other, &[], 0));
}

#[test]
fn collect_route_halo_cells_seeded_via_exact_disk_annulus_and_bounds() {
    let geom = GridGeom::try_new(Rect::from_mm(0.0, 0.0, 2.5, 2.5), 2, Nm::from_um(250)).unwrap();
    let empty_table = HaloTable {
        tt: Vec::new(),
        tv: Vec::new(),
        vt: Vec::new(),
        vv: Vec::new(),
        track_to_slash: Vec::new(),
        track_to_bslash: Vec::new(),
        slash_to_track: Vec::new(),
        bslash_to_track: Vec::new(),
        slash_to_via: Vec::new(),
        bslash_to_via: Vec::new(),
        via_to_slash: Vec::new(),
        via_to_bslash: Vec::new(),
    };
    let base_via_d = Nm::from_um(600);
    let mk_route = |pos: Point, diam: Nm| NetRoute {
        net_id: pcb_core::NetId(1),
        rule_idx: 0,
        paths: Vec::new(),
        track_cells: Vec::new(),
        diag_slash_cells: Vec::new(),
        diag_bslash_cells: Vec::new(),
        vias: Vec::new(),
        stub_segments: Vec::new(),
        stub_check_cells: Vec::new(),
        necked_stub_checks: Vec::new(),
        seeded_vias: vec![(pos, diam, 0, 1)],
        seeded_geometry: None,
    };

    let mut st = Vec::new();
    let mut sv = Vec::new();
    let mut ss = Vec::new();
    let mut sb = Vec::new();

    // 1. Zero via_radii must stamp nothing even when diam > base_via_d.
    let r_big = mk_route(Point::mm(1.25, 1.25), Nm::from_um(800));
    collect_route_halo_cells(
        geom,
        &r_big,
        Some(&empty_table),
        false,
        Nm::from_um(250),
        (0.0, 0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0, 0.0),
        base_via_d,
        &mut st,
        &mut sv,
        &mut ss,
        &mut sb,
    );
    assert!(st.is_empty() && sv.is_empty() && ss.is_empty() && sb.is_empty());

    // Helper: brute-force exact expected sets over the entire 11x11 grid.
    let check_exact = |pos: Point, diam: Nm, via_radii: (f64, f64, f64, f64)| {
        let route = mk_route(pos, diam);
        let (mut at, mut av, mut as_, mut ab) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        collect_route_halo_cells(
            geom,
            &route,
            Some(&empty_table),
            false,
            Nm::from_um(250),
            (0.0, 0.0, 0.0, 0.0),
            via_radii,
            base_via_d,
            &mut at,
            &mut av,
            &mut as_,
            &mut ab,
        );
        let (in_vt, out_vt, in_vv, out_vv) = via_radii;
        let extra_r = (diam.half_f64() - base_via_d.half_f64()).max(0.0);
        let eff_in_vt = if in_vt > 0.0 { in_vt + extra_r } else { 0.0 };
        let eff_out_vt = out_vt + extra_r;
        let eff_in_vv = if in_vv > 0.0 { in_vv + extra_r } else { 0.0 };
        let eff_out_vv = out_vv + extra_r;

        let (mut et, mut ev, mut es, mut eb) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        for y in 0..geom.ny {
            for x in 0..geom.nx {
                let pt = geom.cell_point(x, y);
                let d = pt.distance_nm(pos);
                let bt = d >= eff_in_vt && d < eff_out_vt;
                let bv = d >= eff_in_vv && d < eff_out_vv;
                let (bs, bb) = if x + 1 < geom.nx && y + 1 < geom.ny {
                    let p11 = geom.cell_point(x + 1, y + 1);
                    let p10 = geom.cell_point(x + 1, y);
                    let p01 = geom.cell_point(x, y + 1);
                    let ds = point_to_segment_distance_nm(pos, Segment::new(pt, p11));
                    let db = point_to_segment_distance_nm(pos, Segment::new(p10, p01));
                    (
                        ds >= eff_in_vt && ds < eff_out_vt,
                        db >= eff_in_vt && db < eff_out_vt,
                    )
                } else {
                    (false, false)
                };
                for l in 0..=1u8 {
                    let id = geom.idx(x, y, l) as u32;
                    if bt {
                        et.push(id);
                    }
                    if bv {
                        ev.push(id);
                    }
                    if bs {
                        es.push(id);
                    }
                    if bb {
                        eb.push(id);
                    }
                }
            }
        }
        et.sort_unstable();
        ev.sort_unstable();
        es.sort_unstable();
        eb.sort_unstable();
        assert_eq!(at, et, "stamped_t mismatch");
        assert_eq!(av, ev, "stamped_v mismatch");
        assert_eq!(as_, es, "stamped_slash mismatch");
        assert_eq!(ab, eb, "stamped_bslash mismatch");
    };

    // 2. Full disk with exact grid-multiple radii (hits exact d == eff_out_vt, ds == eff_out_vt,
    //    db == eff_out_vt, d == eff_out_vv) and oversized via (extra_r = 100um).
    check_exact(
        Point::mm(1.25, 1.25),
        Nm::from_um(800),
        (0.0, 400_000.0, 0.0, 650_000.0),
    );
    // 3. Annulus (in_vt > 0, in_vv > 0) with exact boundary hits (eff_in_vt = 500um, eff_out_vt = 750um,
    //    eff_in_vv = 750um, eff_out_vv = 1000um) and oversized via (extra_r = 100um).
    check_exact(
        Point::mm(1.25, 1.25),
        Nm::from_um(800),
        (400_000.0, 650_000.0, 650_000.0, 900_000.0),
    );
    // 4. Top-right corner via: exercises x + 1 < geom.nx and y + 1 < geom.ny boundary clamping.
    check_exact(
        Point::mm(2.5, 2.5),
        Nm::from_um(600),
        (0.0, 300_000.0, 0.0, 300_000.0),
    );
    // 5. Tiny radius < pitch: exercises bbox_cell_range(max_r + pitch_f) so square (x-1, y-1)
    //    whose p11 corner hits `pos` is still visited for slash/bslash.
    check_exact(
        Point::mm(1.25, 1.25),
        Nm::from_um(600),
        (0.0, 100_000.0, 0.0, 100_000.0),
    );
}

#[test]
fn lazy_exact_conflict_confirmation_prevents_false_positives_on_necked_stubs() {
    use pcb_core::DesignRules;

    // Board with base signal width 0.2 mm, clearance 0.2 mm, and wide power net 0.8 mm.
    // Wide net B has a necked 0.25 mm stub at y = 5.0 mm (x = 4.0..5.0 mm).
    // Foreign signal net A (0.2 mm) runs parallel at y = 5.5 mm (distance = 0.50 mm):
    //   - Full-width B (0.8 mm) vs A (0.2 mm) requires 0.4 + 0.1 + 0.2 = 0.70 mm -> A's
    //     annular halo inflates onto B's stub check cells (occ_track > 1).
    //   - Necked stub (0.25 mm) vs A (0.2 mm) requires 0.125 + 0.1 + 0.2 = 0.425 mm ->
    //     0.50 mm >= 0.425 mm, so lazy exact confirmation MUST report NO conflict!
    // Moving A to y = 5.25 mm (distance = 0.25 mm < 0.425 mm) MUST report a real conflict.
    let mut b = Board::builder("necked_conflict", Rect::from_mm(0.0, 0.0, 10.0, 10.0))
        .layers(2)
        .rules(DesignRules {
            trace_width: Nm::from_mm(0.2),
            clearance: Nm::from_mm(0.2),
            ..Default::default()
        });
    let n_sig = b.add_net("SIG");
    let n_pwr = b.add_net_with_rules("PWR", Some(Nm::from_mm(0.8)), None);
    let board = b.build();
    let cfg = GridConfig {
        pitch: Nm::from_mm(0.25),
        ..Default::default()
    };
    let mut eng = GridEngine::new(&board, &cfg).expect("engine");

    let sig_rule = eng.rule_index_for_net(n_sig);
    let pwr_rule = eng.rule_index_for_net(n_pwr);

    let stub_seg = Segment::new(Point::mm(4.0, 5.0), Point::mm(5.0, 5.0));
    let check_cell = eng.idx(18, 20, 0); // (4.5 mm, 5.0 mm)
    let r_pwr = NetRoute {
        net_id: n_pwr,
        rule_idx: pwr_rule,
        paths: Vec::new(),
        track_cells: Vec::new(),
        diag_slash_cells: Vec::new(),
        diag_bslash_cells: Vec::new(),
        vias: Vec::new(),
        stub_segments: vec![StubSegment {
            seg: stub_seg,
            layer: 0,
            width: Nm::from_mm(0.25),
        }],
        stub_check_cells: Vec::new(),
        necked_stub_checks: vec![NeckedStubCheck {
            stub_idx: 0,
            cells: vec![check_cell],
        }],
        seeded_vias: Vec::new(),
        seeded_geometry: None,
    };

    // 1. Foreign track at y = 5.5 mm (grid row 22): 0.50 mm away -> false-positive in occ_track,
    //    but lazy exact check confirms clearance (0.50 >= 0.425) -> has_conflict == false.
    let r_sig_clear = NetRoute {
        net_id: n_sig,
        rule_idx: sig_rule,
        paths: vec![vec![
            Cell { x: 16, y: 22, l: 0 },
            Cell { x: 20, y: 22, l: 0 },
        ]],
        track_cells: (16..=20).map(|x| eng.idx(x, 22, 0)).collect(),
        diag_slash_cells: Vec::new(),
        diag_bslash_cells: Vec::new(),
        vias: Vec::new(),
        stub_segments: Vec::new(),
        stub_check_cells: Vec::new(),
        necked_stub_checks: Vec::new(),
        seeded_vias: Vec::new(),
        seeded_geometry: None,
    };

    let routes_clear = vec![Some(r_sig_clear.clone()), Some(r_pwr.clone())];
    eng.stamp_net(&r_sig_clear, 1);
    eng.stamp_net(&r_pwr, 1);
    eng.apply_annular_net_deltas(&routes_clear, 1, pwr_rule);
    assert!(
        eng.occ_track[check_cell] > 1,
        "foreign 0.8mm-inflated annular halo must overlap necked stub check cell"
    );
    assert!(
        !eng.has_conflict(&r_pwr, &routes_clear, 1),
        "lazy exact confirmation must suppress false-positive conflict on necked stub"
    );
    eng.rollback_annular_net_deltas();
    eng.stamp_net(&r_pwr, -1);
    eng.stamp_net(&r_sig_clear, -1);

    // 2. Foreign track at y = 5.25 mm (grid row 21): 0.25 mm away < 0.425 mm -> real conflict!
    let r_sig_close = NetRoute {
        net_id: n_sig,
        rule_idx: sig_rule,
        paths: vec![vec![
            Cell { x: 16, y: 21, l: 0 },
            Cell { x: 20, y: 21, l: 0 },
        ]],
        track_cells: (16..=20).map(|x| eng.idx(x, 21, 0)).collect(),
        diag_slash_cells: Vec::new(),
        diag_bslash_cells: Vec::new(),
        vias: Vec::new(),
        stub_segments: Vec::new(),
        stub_check_cells: Vec::new(),
        necked_stub_checks: Vec::new(),
        seeded_vias: Vec::new(),
        seeded_geometry: None,
    };

    let routes_close = vec![Some(r_sig_close.clone()), Some(r_pwr.clone())];
    eng.stamp_net(&r_sig_close, 1);
    eng.stamp_net(&r_pwr, 1);
    eng.apply_annular_net_deltas(&routes_close, 1, pwr_rule);
    assert!(eng.occ_track[check_cell] > 1);
    assert!(
        eng.has_conflict(&r_pwr, &routes_close, 1),
        "lazy exact confirmation must report genuine clearance violation on necked stub"
    );
    eng.rollback_annular_net_deltas();
    eng.stamp_net(&r_pwr, -1);
    eng.stamp_net(&r_sig_close, -1);

    // 3. When occ_track[check_cell] == 1 (no foreign overlap), has_conflict must return false
    //    even if a close foreign route is in `routes` (kills `> 1 -> >= 1` in has_conflict).
    eng.occ_track[check_cell] = 1;
    assert!(!eng.has_conflict(&r_pwr, &routes_close, 1));
    eng.occ_track[check_cell] = 0;

    // 4. Exhaustive boundary checks on `necked_stub_conflicts_with_routes` for paths (via step +
    //    exact boundary), foreign stubs (layer + exact/inside), vias (span bounds + exact/inside),
    //    and seeded_vias (span bounds + exact/inside).
    let mut b4 = Board::builder("necked_boundaries", Rect::from_mm(0.0, 0.0, 10.0, 10.0))
        .layers(4)
        .rules(DesignRules {
            trace_width: Nm::from_mm(0.2),
            clearance: Nm::from_mm(0.2),
            via_diameter: Nm::from_mm(0.6),
            via_drill: Nm::from_mm(0.3),
            ..Default::default()
        });
    let na = b4.add_net("A");
    let nb = b4.add_net_with_rules("B", Some(Nm::from_mm(0.8)), None);
    let board4 = b4.build();
    let eng4 = GridEngine::new(&board4, &cfg).expect("eng4");
    let rule_a = eng4.rule_index_for_net(na);
    let stub_l1 = StubSegment {
        seg: Segment::new(Point::mm(4.0, 5.0), Point::mm(5.0, 5.0)),
        layer: 1,
        width: Nm::from_mm(0.2), // half = 0.1 mm
    };
    let empty_other = || NetRoute {
        net_id: na,
        rule_idx: rule_a,
        paths: Vec::new(),
        track_cells: Vec::new(),
        diag_slash_cells: Vec::new(),
        diag_bslash_cells: Vec::new(),
        vias: Vec::new(),
        stub_segments: Vec::new(),
        stub_check_cells: Vec::new(),
        necked_stub_checks: Vec::new(),
        seeded_vias: Vec::new(),
        seeded_geometry: None,
    };

    // 4a. Foreign path: cross-layer via step (l=0 -> l=1) right on top of stub is NOT a track
    //     on layer 1 (kills `&& -> ||` on w[0].l == stub.layer && w[1].l == stub.layer).
    let mut other_via_step = empty_other();
    other_via_step.paths.push(vec![
        Cell { x: 18, y: 20, l: 0 },
        Cell { x: 18, y: 20, l: 1 },
    ]);
    assert!(!eng4.necked_stub_conflicts_with_routes(
        nb,
        &stub_l1,
        &[Some(other_via_step), None],
        1
    ));

    // 4b. Foreign path exact boundary: req_track = 0.1 + 0.1 + 0.2 = 0.4 mm.
    //     Use pitch=0.2mm so grid row at +0.4mm hits exact equality (d == req_track -> false).
    let cfg_02 = GridConfig {
        pitch: Nm::from_mm(0.2),
        ..Default::default()
    };
    let eng4_02 = GridEngine::new(&board4, &cfg_02).expect("eng4_02");
    let mut other_exact_path = empty_other();
    // stub_l1 at y=5.0mm (row 25); row 27 is y=5.4mm (exact d = 0.4mm == req_track).
    other_exact_path.paths.push(vec![
        Cell { x: 20, y: 27, l: 1 },
        Cell { x: 25, y: 27, l: 1 },
    ]);
    assert!(!eng4_02.necked_stub_conflicts_with_routes(
        nb,
        &stub_l1,
        &[Some(other_exact_path), None],
        1
    ));

    // 4c. Foreign stub: wrong layer -> false; exact boundary (d = 0.1 + 0.15 + 0.2 = 0.45mm) -> false;
    //     inside (d = 0.449mm) -> true.
    let mut other_stub_wrong_l = empty_other();
    other_stub_wrong_l.stub_segments.push(StubSegment {
        seg: Segment::new(Point::mm(4.0, 5.0), Point::mm(5.0, 5.0)),
        layer: 0,
        width: Nm::from_mm(0.3),
    });
    assert!(!eng4.necked_stub_conflicts_with_routes(
        nb,
        &stub_l1,
        &[Some(other_stub_wrong_l), None],
        1
    ));
    let mut other_stub_exact = empty_other();
    other_stub_exact.stub_segments.push(StubSegment {
        seg: Segment::new(Point::mm(4.0, 5.45), Point::mm(5.0, 5.45)),
        layer: 1,
        width: Nm::from_mm(0.3),
    });
    assert!(!eng4.necked_stub_conflicts_with_routes(
        nb,
        &stub_l1,
        &[Some(other_stub_exact), None],
        1
    ));
    let mut other_stub_close = empty_other();
    other_stub_close.stub_segments.push(StubSegment {
        seg: Segment::new(Point::mm(4.0, 5.449), Point::mm(5.0, 5.449)),
        layer: 1,
        width: Nm::from_mm(0.3),
    });
    assert!(eng4.necked_stub_conflicts_with_routes(
        nb,
        &stub_l1,
        &[Some(other_stub_close), None],
        1
    ));

    // 4d. Foreign grid via: req_via = 0.1 + 0.3 + 0.2 = 0.6 mm.
    //     Disjoint spans (0..=0, 2..=3) right on stub -> false; covering spans (0..=1, 1..=2)
    //     at exact boundary (y = 5.6mm, row 28 on 0.2mm pitch) -> false; inside (y = 5.4mm, row 27) -> true.
    for bad_span in [(0, 0), (2, 3)] {
        let mut o = empty_other();
        o.vias.push((22, 25, bad_span.0, bad_span.1));
        assert!(!eng4_02.necked_stub_conflicts_with_routes(nb, &stub_l1, &[Some(o), None], 1));
    }
    for ok_span in [(0, 1), (1, 2)] {
        let mut o_exact = empty_other();
        o_exact.vias.push((22, 28, ok_span.0, ok_span.1)); // y = 5.6mm -> d == 0.6mm
        assert!(!eng4_02.necked_stub_conflicts_with_routes(
            nb,
            &stub_l1,
            &[Some(o_exact), None],
            1
        ));
        let mut o_close = empty_other();
        o_close.vias.push((22, 27, ok_span.0, ok_span.1)); // y = 5.4mm -> d == 0.4mm < 0.6mm
        assert!(eng4_02.necked_stub_conflicts_with_routes(nb, &stub_l1, &[Some(o_close), None], 1));
    }

    // 4e. Foreign seeded via: diam = 0.8mm (half = 0.4mm) -> req = 0.1 + 0.4 + 0.2 = 0.7mm.
    for bad_span in [(0, 0), (2, 3)] {
        let mut o = empty_other();
        o.seeded_vias.push((
            Point::mm(4.5, 5.0),
            Nm::from_mm(0.8),
            bad_span.0,
            bad_span.1,
        ));
        assert!(!eng4.necked_stub_conflicts_with_routes(nb, &stub_l1, &[Some(o), None], 1));
    }
    for ok_span in [(0, 1), (1, 2)] {
        let mut o_exact = empty_other();
        o_exact
            .seeded_vias
            .push((Point::mm(4.5, 5.7), Nm::from_mm(0.8), ok_span.0, ok_span.1));
        assert!(!eng4.necked_stub_conflicts_with_routes(nb, &stub_l1, &[Some(o_exact), None], 1));
        let mut o_close = empty_other();
        o_close.seeded_vias.push((
            Point::mm(4.5, 5.699),
            Nm::from_mm(0.8),
            ok_span.0,
            ok_span.1,
        ));
        assert!(eng4.necked_stub_conflicts_with_routes(nb, &stub_l1, &[Some(o_close), None], 1));
    }
}

#[test]
fn collect_route_halo_cells_necked_stub_shrink_exact_boundaries_and_grid_edge() {
    // 11x11 grid at 0.25mm pitch (0..=2.5mm).
    let geom = GridGeom::try_new(Rect::from_mm(0.0, 0.0, 2.5, 2.5), 1, Nm::from_um(250)).unwrap();
    let empty_table = HaloTable {
        tt: Vec::new(),
        tv: Vec::new(),
        vt: Vec::new(),
        vv: Vec::new(),
        track_to_slash: Vec::new(),
        track_to_bslash: Vec::new(),
        slash_to_track: Vec::new(),
        bslash_to_track: Vec::new(),
        slash_to_via: Vec::new(),
        bslash_to_via: Vec::new(),
        via_to_slash: Vec::new(),
        via_to_bslash: Vec::new(),
    };

    // Active width = 0.8mm (half = 400um), necked stub width = 0.3mm (half = 150um) -> shrink = 250um.
    // Annulus stub_radii = (500um, 750um, 750um, 1000um) ->
    //   eff_in_tt = 250um, eff_out_tt = 500um; eff_in_tv = 500um, eff_out_tv = 750um.
    let active_w = Nm::from_um(800);
    let stub_w = Nm::from_um(300);
    let stub_seg = Segment::new(Point::mm(1.0, 1.25), Point::mm(1.5, 1.25));
    let route = NetRoute {
        net_id: NetId(1),
        rule_idx: 0,
        paths: Vec::new(),
        track_cells: Vec::new(),
        diag_slash_cells: Vec::new(),
        diag_bslash_cells: Vec::new(),
        vias: Vec::new(),
        stub_segments: vec![StubSegment {
            seg: stub_seg,
            layer: 0,
            width: stub_w,
        }],
        stub_check_cells: Vec::new(),
        necked_stub_checks: Vec::new(),
        seeded_vias: Vec::new(),
        seeded_geometry: None,
    };
    let (mut st, mut sv, mut ss, mut sb) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    collect_route_halo_cells(
        geom,
        &route,
        Some(&empty_table),
        false,
        active_w,
        (500_000.0, 750_000.0, 750_000.0, 1_000_000.0),
        (0.0, 0.0, 0.0, 0.0),
        Nm::from_um(600),
        &mut st,
        &mut sv,
        &mut ss,
        &mut sb,
    );
    // On-segment cell (5, 5) has d=0 < eff_in_tt (250um) -> NOT in st or sv.
    assert!(!st.contains(&(geom.idx(5, 5, 0) as u32)));
    assert!(!sv.contains(&(geom.idx(5, 5, 0) as u32)));
    // Cell (5, 6) has d=250um == eff_in_tt, < eff_out_tt (500um) -> IN st, NOT in sv (d < 500um).
    assert!(st.contains(&(geom.idx(5, 6, 0) as u32)));
    assert!(!sv.contains(&(geom.idx(5, 6, 0) as u32)));
    // Cell (5, 7) has d=500um == eff_out_tt -> NOT in st (kills `< -> <=`), IN sv (d == eff_in_tv).
    assert!(!st.contains(&(geom.idx(5, 7, 0) as u32)));
    assert!(sv.contains(&(geom.idx(5, 7, 0) as u32)));
    // Cell (5, 8) has d=750um == eff_out_tv -> NOT in sv (kills `< -> <=`).
    assert!(!sv.contains(&(geom.idx(5, 8, 0) as u32)));
    // Diagonal squares at row 6 (y=1.5..1.75, ds=db=250um in [250, 500)) -> IN ss & sb.
    assert!(ss.contains(&(geom.idx(4, 6, 0) as u32)));
    assert!(sb.contains(&(geom.idx(4, 6, 0) as u32)));
    // Diagonal squares at row 7 (y=1.75..2.0, ds=db=500um == eff_out_tt) -> NOT in ss or sb (kills `< -> <=`).
    assert!(!ss.contains(&(geom.idx(4, 7, 0) as u32)));
    assert!(!sb.contains(&(geom.idx(4, 7, 0) as u32)));

    // Top-right corner stub at (2.5, 2.5) exercises `x + 1 < geom.nx && y + 1 < geom.ny`
    // (kills `< -> <=` and `+ -> *` on both bounds).
    let corner_route = NetRoute {
        stub_segments: vec![StubSegment {
            seg: Segment::new(Point::mm(2.25, 2.25), Point::mm(2.5, 2.5)),
            layer: 0,
            width: active_w,
        }],
        ..route
    };
    collect_route_halo_cells(
        geom,
        &corner_route,
        Some(&empty_table),
        false,
        active_w,
        (0.0, 300_000.0, 0.0, 300_000.0),
        (0.0, 0.0, 0.0, 0.0),
        Nm::from_um(600),
        &mut st,
        &mut sv,
        &mut ss,
        &mut sb,
    );
    for &sq in ss.iter().chain(&sb) {
        let c = geom.cell_of(sq as usize);
        assert!(c.x + 1 < geom.nx && c.y + 1 < geom.ny);
    }
    // Square (9, 9) IS valid (x+1=10 < 11, y+1=10 < 11) and must be present.
    assert!(ss.contains(&(geom.idx(9, 9, 0) as u32)));
    assert!(sb.contains(&(geom.idx(9, 9, 0) as u32)));

    // Pin-point corner hits on square (5, 5) = [1.25..1.50, 1.25..1.50] with radius 200um < 250um
    // kill `x + 1 -> x * 1` and `y + 1 -> y * 1` on p11, p10, and p01.
    for (p, expect_slash) in [
        (Point::mm(1.50, 1.50), true),  // p11 = (x+1, y+1)
        (Point::mm(1.50, 1.25), false), // p10 = (x+1, y)
        (Point::mm(1.25, 1.50), false), // p01 = (x, y+1)
    ] {
        let pt_route = NetRoute {
            stub_segments: vec![StubSegment {
                seg: Segment::new(p, p),
                layer: 0,
                width: active_w,
            }],
            ..corner_route.clone()
        };
        collect_route_halo_cells(
            geom,
            &pt_route,
            Some(&empty_table),
            false,
            active_w,
            (0.0, 200_000.0, 0.0, 200_000.0),
            (0.0, 0.0, 0.0, 0.0),
            Nm::from_um(600),
            &mut st,
            &mut sv,
            &mut ss,
            &mut sb,
        );
        let sq55 = geom.idx(5, 5, 0) as u32;
        if expect_slash {
            assert!(ss.contains(&sq55), "p11 corner must stamp slash sq(5,5)");
        } else {
            assert!(
                sb.contains(&sq55),
                "p10/p01 corner at {p:?} must stamp bslash sq(5,5)"
            );
        }
    }
}

#[test]
fn collect_route_halo_cells_expands_wider_ripupable_seeded_track_halos() {
    let geom = GridGeom {
        nx: 15,
        ny: 15,
        nl: 1,
        origin_x: 0,
        origin_y: 0,
        pitch: 250_000, // 0.25 mm
    };
    let empty_table = HaloTable::from_annuli((0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), 250_000.0);
    let active_w = Nm::from_um(200); // half = 100 um
    let wide_stub_w = Nm::from_um(800); // half = 400 um -> delta = +300 um
    let route = NetRoute {
        net_id: NetId(1),
        rule_idx: 0,
        paths: Vec::new(),
        track_cells: Vec::new(),
        diag_slash_cells: Vec::new(),
        diag_bslash_cells: Vec::new(),
        vias: Vec::new(),
        stub_segments: vec![StubSegment {
            seg: Segment::new(Point::mm(1.5, 1.5), Point::mm(2.0, 1.5)),
            layer: 0,
            width: wide_stub_w,
        }],
        stub_check_cells: Vec::new(),
        necked_stub_checks: Vec::new(),
        seeded_vias: Vec::new(),
        seeded_geometry: None,
    };
    let (mut st, mut sv, mut ss, mut sb) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());

    // 1. Base stamp (in = 0.0): eff_in must stay 0.0 (no unstamped centerline hole), while
    //    eff_out expands by +delta (+300 um): tt 400 -> 700 um, tv 600 -> 900 um.
    collect_route_halo_cells(
        geom,
        &route,
        Some(&empty_table),
        false,
        active_w,
        (0.0, 400_000.0, 0.0, 600_000.0),
        (0.0, 0.0, 0.0, 0.0),
        Nm::from_um(600),
        &mut st,
        &mut sv,
        &mut ss,
        &mut sb,
    );
    // Centerline (6, 6) at d=0 must be stamped in both track & via halos.
    assert!(st.contains(&(geom.idx(6, 6, 0) as u32)));
    assert!(sv.contains(&(geom.idx(6, 6, 0) as u32)));
    // (6, 8) at dy=500 um (in [400, 700) um) must be stamped in expanded track halo.
    assert!(st.contains(&(geom.idx(6, 8, 0) as u32)));
    // (6, 9) at dy=750 um (>= 700 um, < 900 um): outside track halo, inside via halo.
    assert!(!st.contains(&(geom.idx(6, 9, 0) as u32)));
    assert!(sv.contains(&(geom.idx(6, 9, 0) as u32)));
    // (6, 10) at dy=1000 um (>= 900 um): outside via halo.
    assert!(!sv.contains(&(geom.idx(6, 10, 0) as u32)));

    // 2. Annular stamp (in > 0.0): shifts both inner and outer bounds by +delta (+300 um):
    //    tt [400, 600) -> [700, 900) um; tv [600, 800) -> [900, 1100) um.
    collect_route_halo_cells(
        geom,
        &route,
        Some(&empty_table),
        false,
        active_w,
        (400_000.0, 600_000.0, 600_000.0, 800_000.0),
        (0.0, 0.0, 0.0, 0.0),
        Nm::from_um(600),
        &mut st,
        &mut sv,
        &mut ss,
        &mut sb,
    );
    assert!(!st.contains(&(geom.idx(6, 8, 0) as u32))); // 500 < 700
    assert!(st.contains(&(geom.idx(6, 9, 0) as u32))); // 750 in [700, 900)
    assert!(!st.contains(&(geom.idx(6, 10, 0) as u32))); // 1000 >= 900
    assert!(!sv.contains(&(geom.idx(6, 9, 0) as u32))); // 750 < 900
    assert!(sv.contains(&(geom.idx(6, 10, 0) as u32))); // 1000 in [900, 1100)
    assert!(!sv.contains(&(geom.idx(6, 11, 0) as u32))); // 1250 >= 1100

    // 3. Disabled single channel (`out == in == 0.0`) must NOT stamp even when `delta > 0`
    //    (kills `out_tt > in_tt` and `out_tv > in_tv` `> -> >=` mutants).
    collect_route_halo_cells(
        geom,
        &route,
        None,
        false,
        active_w,
        (0.0, 0.0, 0.0, 600_000.0),
        (0.0, 0.0, 0.0, 0.0),
        Nm::from_um(600),
        &mut st,
        &mut sv,
        &mut ss,
        &mut sb,
    );
    assert!(st.is_empty() && ss.is_empty() && sb.is_empty());
    assert!(!sv.is_empty());

    collect_route_halo_cells(
        geom,
        &route,
        None,
        false,
        active_w,
        (0.0, 400_000.0, 0.0, 0.0),
        (0.0, 0.0, 0.0, 0.0),
        Nm::from_um(600),
        &mut st,
        &mut sv,
        &mut ss,
        &mut sb,
    );
    assert!(!st.is_empty());
    assert!(sv.is_empty());
}

#[test]
fn ortho_static_flags_and_monotonicity_for_cutout_keepout_and_pad_nearby() {
    use pcb_core::{DesignRules, Layer, LayerId, LayerRole, LayerSet, PadShape, Polygon};

    let mut b = Board::builder("ortho_static", Rect::from_mm(0.0, 0.0, 12.0, 12.0))
        .custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "B.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(2), "J.Cu", LayerRole::Jumper),
        ])
        .rules(DesignRules {
            trace_width: Nm::from_mm(0.25),
            clearance: Nm::from_mm(0.20),
            edge_clearance: Nm::from_mm(0.30),
            ..Default::default()
        });
    let n_wide = b.add_net_with_rules("WIDE", Some(Nm::from_mm(0.50)), None);
    let n_obs = b.add_net("OBS");

    // Diamond cutout centered at (5.25, 5.25), tips at +-0.35mm:
    // - East edge (10,12)->(11,12) = (5.0,6.0)->(5.5,6.0): midpoint dist=0.40mm < edge_t=0.425mm,
    //   endpoints dist=0.4717mm >= 0.425mm!
    // - North edge (12,10)->(12,11) = (6.0,5.0)->(6.0,5.5): midpoint dist=0.40mm < 0.425mm,
    //   endpoints dist=0.4717mm >= 0.425mm!
    b.add_cutout(Polygon::new(vec![
        Point::mm(5.25, 4.90),
        Point::mm(5.60, 5.25),
        Point::mm(5.25, 5.60),
        Point::mm(4.90, 5.25),
    ]));

    // Thin L0-only keepout at midpoint of East edge (16,6)->(17,6) = (8.0,3.0)->(8.5,3.0)
    // and another at midpoint of North edge (18,16)->(18,17) = (9.0,8.0)->(9.0,8.5).
    b.add_keepout(
        "KO_E",
        Rect::from_mm(8.20, 2.95, 8.30, 3.05),
        LayerSet::Single(LayerId(0)),
    );
    b.add_keepout(
        "KO_N",
        Rect::from_mm(8.95, 8.20, 9.05, 8.30),
        LayerSet::Single(LayerId(0)),
    );
    // Keepout overlapping ONLY the right half (x in [2.25, 2.50]) of East edge (4,17)->(5,17)
    // at y=8.5 (offset 0.15mm north: clear at base 0.25mm, blocked at wide 0.50mm), and
    // symmetrically a North-edge wide-only keepout overlapping ONLY y in [2.25, 2.50] of
    // North edge (17,4)->(17,5) at x=8.5.
    b.add_keepout(
        "KO_WIDE_E",
        Rect::from_mm(2.25, 8.65, 2.50, 8.85),
        LayerSet::Single(LayerId(0)),
    );
    b.add_keepout(
        "KO_WIDE_N",
        Rect::from_mm(8.65, 2.25, 8.85, 2.50),
        LayerSet::Single(LayerId(0)),
    );

    // Partial-layer THT pad flashed only on L0 (shape d=1.0mm, drill=0.4mm) at (2.0, 2.0):
    // verifies PAD_EDGE_NEARBY on flashed L0 and unflashed barrel L1.
    b.add_pad(
        "P_THT",
        Point::mm(2.0, 2.0),
        PadShape::Circle {
            diameter: Nm::from_mm(1.0),
        },
        0,
        LayerSet::Single(LayerId(0)),
        Some(n_obs),
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.4))),
    );
    let _ = n_wide;
    let board = b.build();
    let cfg = GridConfig {
        pitch: Nm::from_mm(0.5),
        ..Default::default()
    };
    let mut eng = GridEngine::new(&board, &cfg).expect("engine");
    let base_w = board.rules.trace_width;
    let narrow_w = Nm::from_mm(0.15); // edge_t = 0.375mm < 0.40mm
    let wide_w = Nm::from_mm(0.50); // half_t = 0.25mm > 0.15mm

    // 1. Cutout East & North sagitta edges: both endpoints clear, edge blocked at base_w!
    let e_cut = eng.idx(10, 12, 0);
    let e_cut_end = eng.idx(11, 12, 0);
    assert!(!eng.is_static_track_blocked(e_cut));
    assert!(!eng.is_static_track_blocked(e_cut_end));
    assert!(eng.is_static_ortho_blocked(e_cut, true));
    assert!(!eng.is_static_ortho_blocked(e_cut, false));
    assert!(eng.is_ortho_statically_blocked(10, 12, 0, e_cut, true, base_w));
    assert!(!eng.is_ortho_statically_blocked(10, 12, 0, e_cut, true, narrow_w));
    assert!(eng.is_ortho_statically_blocked(10, 12, 0, e_cut, true, wide_w));

    let n_cut = eng.idx(12, 10, 0);
    let n_cut_end = eng.idx(12, 11, 0);
    assert!(!eng.is_static_track_blocked(n_cut));
    assert!(!eng.is_static_track_blocked(n_cut_end));
    assert!(eng.is_static_ortho_blocked(n_cut, false));
    assert!(!eng.is_static_ortho_blocked(n_cut, true));
    assert!(eng.is_ortho_statically_blocked(12, 10, 0, n_cut, false, base_w));
    assert!(!eng.is_ortho_statically_blocked(12, 10, 0, n_cut, false, narrow_w));

    // 2. Keepout East & North sagitta edges on L0 only (L1 clear, Jumper L2 disallowed).
    //    Also verify `active_w < base_w` with `base_flag == true` still returns `true` when
    //    the narrower trace STILL intersects the keepout (kills `Less if !base_flag` mutant!).
    let ko_e_l0 = eng.idx(16, 6, 0);
    let ko_e_l1 = eng.idx(16, 6, 1);
    assert!(!eng.is_static_track_blocked(ko_e_l0));
    assert!(!eng.is_static_track_blocked(eng.idx(17, 6, 0)));
    assert!(eng.is_ortho_statically_blocked(16, 6, 0, ko_e_l0, true, base_w));
    assert!(eng.is_ortho_statically_blocked(16, 6, 0, ko_e_l0, true, narrow_w));
    assert!(!eng.is_ortho_statically_blocked(16, 6, 1, ko_e_l1, true, base_w));
    assert!(eng.is_ortho_statically_blocked(16, 6, 2, eng.idx(16, 6, 2), true, base_w));

    let ko_n_l0 = eng.idx(18, 16, 0);
    let ko_n_l1 = eng.idx(18, 16, 1);
    assert!(!eng.is_static_track_blocked(ko_n_l0));
    assert!(!eng.is_static_track_blocked(eng.idx(18, 17, 0)));
    assert!(eng.is_ortho_statically_blocked(18, 16, 0, ko_n_l0, false, base_w));
    assert!(eng.is_ortho_statically_blocked(18, 16, 0, ko_n_l0, false, narrow_w));
    assert!(!eng.is_ortho_statically_blocked(18, 16, 1, ko_n_l1, false, base_w));

    // 3. Monotonicity on KO_WIDE_E & KO_WIDE_N: base_flag == false at 0.25mm, true at 0.50mm,
    //    false at 0.15mm (kills `ex + 1 -> ex - 1 / ex * 1` and `ey + 1 -> ey - 1 / ey * 1`!).
    let kwe_idx = eng.idx(4, 17, 0);
    assert!(!eng.is_static_ortho_blocked(kwe_idx, true));
    assert!(!eng.is_ortho_statically_blocked(4, 17, 0, kwe_idx, true, base_w));
    assert!(!eng.is_ortho_statically_blocked(4, 17, 0, kwe_idx, true, narrow_w));
    assert!(eng.is_ortho_statically_blocked(4, 17, 0, kwe_idx, true, wide_w));

    let kwn_idx = eng.idx(17, 4, 0);
    assert!(!eng.is_static_ortho_blocked(kwn_idx, false));
    assert!(!eng.is_ortho_statically_blocked(17, 4, 0, kwn_idx, false, base_w));
    assert!(!eng.is_ortho_statically_blocked(17, 4, 0, kwn_idx, false, narrow_w));
    assert!(eng.is_ortho_statically_blocked(17, 4, 0, kwn_idx, false, wide_w));

    // 3b. Wide trace board-margin check on cutout-only board (outline_indexed=None) and
    //     non-rect-outline-only board (cutouts_indexed empty) kills `edge_clearance + half_t`,
    //     `outline_indexed.is_some() || !cutouts_indexed.is_empty()` mutants.
    // Cutout top vertex is at (5.25, 5.60): edge (10,12)->(11,12) at y=6.0 has d=0.40mm.
    // Make a second wide trace test on an edge at y=6.1? With pitch=0.5, let's test wide_w=0.60
    // on a non-rect outline (chamfered corner) with NO cutouts, and cutout with NO outline_polygon!
    let mut b_cut_only = Board::builder("cut_only", Rect::from_mm(0.0, 0.0, 10.0, 10.0))
        .layers(1)
        .rules(DesignRules {
            trace_width: Nm::from_mm(0.20),
            edge_clearance: Nm::from_mm(0.30),
            ..Default::default()
        });
    // Cutout top at y=4.55 -> East edge (8,10)->(9,10) at y=5.0 has margin 0.45mm:
    // base_edge_t = 0.30 + 0.10 = 0.40mm (clear!), wide (0.40mm) edge_t = 0.30 + 0.20 = 0.50mm (blocked!)
    b_cut_only.add_cutout(Polygon::new(vec![
        Point::mm(4.25, 4.0),
        Point::mm(4.60, 4.25),
        Point::mm(4.25, 4.55),
        Point::mm(3.90, 4.25),
    ]));
    let board_cut = b_cut_only.build();
    let eng_cut = GridEngine::new(&board_cut, &cfg).expect("eng_cut");
    let e_cut_wide = eng_cut.idx(8, 10, 0);
    assert!(!eng_cut.is_static_ortho_blocked(e_cut_wide, true));
    assert!(eng_cut.is_ortho_statically_blocked(8, 10, 0, e_cut_wide, true, Nm::from_mm(0.40)));

    // 5-vertex non-rectangular outer polygon spanning [0..10, 0..10] with a recessed bottom
    // notch at y = 0.05 across x in [1.0, 9.0]: East edge (4,1)->(5,1) at y=0.50 has exact
    // margin = 0.45mm -> clear at base_edge_t=0.40mm, blocked at wide (0.40mm) edge_t=0.50mm!
    let b_poly_only = Board::builder("poly_only", Rect::from_mm(0.0, 0.0, 10.0, 10.0))
        .layers(1)
        .rules(DesignRules {
            trace_width: Nm::from_mm(0.20),
            edge_clearance: Nm::from_mm(0.30),
            ..Default::default()
        })
        .outline_polygon(Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(1.0, 0.0),
            Point::mm(1.0, 0.05),
            Point::mm(9.0, 0.05),
            Point::mm(9.0, 0.0),
            Point::mm(10.0, 0.0),
            Point::mm(10.0, 10.0),
            Point::mm(0.0, 10.0),
        ]));
    let board_poly = b_poly_only.build();
    let eng_poly = GridEngine::new(&board_poly, &cfg).expect("eng_poly");
    let e_poly_wide = eng_poly.idx(4, 1, 0);
    assert!(!eng_poly.is_static_ortho_blocked(e_poly_wide, true));
    assert!(eng_poly.is_ortho_statically_blocked(4, 1, 0, e_poly_wide, true, Nm::from_mm(0.40)));

    // 4. Exact edge_nearby_reach_nm arithmetic (kills `+ -> - / *` and `* -> + / /` mutants).
    assert_eq!(
        edge_nearby_reach_nm(Nm(200_000), Nm(150_000), 500_000),
        100_000.0 + 150_000.0 + 353_554.0
    );

    // 4. PAD_EDGE_NEARBY: max_w=0.50 -> half=0.25, max_clr=0.20, pitch/sqrt(2)=0.3536 -> reach=0.8036mm
    //    Flashed L0 (r=0.50mm): total center reach = 1.3036mm -> (6,4) dx=1.0mm stamped, (7,4) dx=1.5mm clear.
    //    Unflashed L1 (drill r=0.20mm): total center reach = 1.0036mm -> (6,4) dx=1.0mm stamped, (7,4) dx=1.5mm clear.
    assert_ne!(eng.static_flags[eng.idx(6, 4, 0)] & PAD_EDGE_NEARBY, 0);
    assert_eq!(eng.static_flags[eng.idx(7, 4, 0)] & PAD_EDGE_NEARBY, 0);
    assert_ne!(eng.static_flags[eng.idx(6, 4, 1)] & PAD_EDGE_NEARBY, 0);
    assert_eq!(eng.static_flags[eng.idx(7, 4, 1)] & PAD_EDGE_NEARBY, 0);
    // Far open cell has neither proximity bit set.
    assert_eq!(
        eng.static_flags[eng.idx(20, 20, 0)] & (PAD_EDGE_NEARBY | FIXED_EDGE_NEARBY),
        0
    );

    // 5. Monotonicity fast-path cache short-circuits in `is_ortho_statically_blocked`:
    //    Synthetically diverge `STATIC_ORTHO_E_BLOCKED` from exact geometry so each
    //    `Ordering::{Equal, Greater if base_flag, Less if !base_flag}` branch is proven active.
    let open_e = eng.idx(20, 20, 0);
    // Clear open cell with `base_flag == false`: `active_w > base_w` must NOT short-circuit to true.
    assert!(!eng.is_ortho_statically_blocked(20, 20, 0, open_e, true, wide_w));
    // Set synthetic flag on open cell (`base_flag == true`, exact geometry == false):
    eng.static_flags[open_e] |= STATIC_ORTHO_E_BLOCKED;
    assert!(eng.is_ortho_statically_blocked(20, 20, 0, open_e, true, base_w));
    assert!(eng.is_ortho_statically_blocked(20, 20, 0, open_e, true, wide_w));
    assert!(!eng.is_ortho_statically_blocked(20, 20, 0, open_e, true, narrow_w));
    eng.static_flags[open_e] &= !STATIC_ORTHO_E_BLOCKED;
    // Clear synthetic flag on keepout-blocked edge (`base_flag == false`, exact geometry == true):
    eng.static_flags[ko_e_l0] &= !STATIC_ORTHO_E_BLOCKED;
    assert!(!eng.is_ortho_statically_blocked(16, 6, 0, ko_e_l0, true, base_w));
    assert!(!eng.is_ortho_statically_blocked(16, 6, 0, ko_e_l0, true, narrow_w));
}

#[test]
fn tighter_netclass_clearance_honored_without_pulling_down_default_anchor() {
    use pcb_core::DesignRules;
    use pcb_harness::{HarnessConfig, Scenario, run_scenario};

    let mut b = Board::builder("tighter_clr", Rect::from_mm(0.0, 0.0, 14.0, 8.0))
        .layers(1)
        .rules(DesignRules {
            trace_width: Nm::from_mm(0.25),
            min_trace_width: Some(Nm::from_mm(0.125)),
            clearance: Nm::from_mm(0.40),
            min_clearance: Some(Nm::from_mm(0.10)),
            edge_clearance: Nm::from_mm(0.30),
            ..Default::default()
        });
    let n_def = b.add_net("DEF");
    let n_t1 = b.add_net_with_rules("TIGHT_1", None, Some(Nm::from_mm(0.10)));
    let n_t2 = b.add_net_with_rules("TIGHT_2", None, Some(Nm::from_mm(0.15)));
    let n_hv = b.add_net_with_rules("HV", None, Some(Nm::from_mm(0.60)));

    // Narrow single-layer corridor [y = 3.60..4.65] (1.05 mm clear) between two keepout walls:
    // Two 0.25 mm tracks at y = 3.75 mm and y = 4.25 mm sit 0.50 mm center-to-center = 0.25 mm
    // edge-to-edge clearance: LEGAL under max(0.10, 0.15) = 0.15 mm, IMPOSSIBLE under clamped
    // rules.clearance = 0.40 mm (which requires 0.65 mm center-to-center, exceeding the 2 legal
    // grid rows y=3.75, 4.00, 4.25, 4.50 -> max separation 0.75 mm wait: tighten wall to
    // [3.60..4.40] so ONLY y=3.75 and y=4.25 (0.50 mm apart) fit inside the corridor!).
    b.add_keepout(
        "WALL_BOT",
        Rect::from_mm(4.0, 0.0, 10.0, 3.60),
        pcb_core::LayerSet::Single(LayerId(0)),
    );
    b.add_keepout(
        "WALL_TOP",
        Rect::from_mm(4.0, 4.40, 10.0, 8.0),
        pcb_core::LayerSet::Single(LayerId(0)),
    );
    b.add_smd_circle_pad(
        "T1_A",
        Point::mm(2.0, 3.75),
        Nm::from_mm(0.30),
        LayerId(0),
        Some(n_t1),
    );
    b.add_smd_circle_pad(
        "T1_B",
        Point::mm(12.0, 3.75),
        Nm::from_mm(0.30),
        LayerId(0),
        Some(n_t1),
    );
    b.add_smd_circle_pad(
        "T2_A",
        Point::mm(2.0, 4.25),
        Nm::from_mm(0.30),
        LayerId(0),
        Some(n_t2),
    );
    b.add_smd_circle_pad(
        "T2_B",
        Point::mm(12.0, 4.25),
        Nm::from_mm(0.30),
        LayerId(0),
        Some(n_t2),
    );
    let board = b.build();
    board.validate().expect("valid board");

    let cfg = GridConfig {
        pitch: Nm::from_mm(0.25),
        ..Default::default()
    };
    let eng = GridEngine::new(&board, &cfg).expect("engine");
    assert_eq!(eng.base_w, board.rules.trace_width);
    assert_eq!(eng.base_c, board.rules.clearance);

    let r_def = eng.rule_index_for_net(n_def);
    let r_t1 = eng.rule_index_for_net(n_t1);
    let r_t2 = eng.rule_index_for_net(n_t2);
    let r_hv = eng.rule_index_for_net(n_hv);
    assert_eq!(eng.rule_halos[r_def].clearance, Nm::from_mm(0.40));
    assert_eq!(eng.rule_halos[r_t1].clearance, Nm::from_mm(0.10));
    assert_eq!(eng.rule_halos[r_t2].clearance, Nm::from_mm(0.15));
    assert_eq!(eng.rule_halos[r_hv].clearance, Nm::from_mm(0.60));
    assert!(!eng.needs_pairwise_delta(r_def));
    assert!(eng.needs_pairwise_delta(r_t1));
    assert!(eng.needs_pairwise_delta(r_t2));
    assert!(eng.needs_pairwise_delta(r_hv));

    // End-to-end GridRouter + DRC must route both tighter-clearance nets through the corridor
    // at <= 0.25 mm edge-to-edge separation (< 0.40 mm default clearance) with 0 DRC violations.
    let router = GridRouter::new(cfg);
    let routed = router.route(&board).expect("tighter-clearance route");
    let outcome = run_scenario(
        &router,
        &Scenario {
            id: "tighter_clr_corridor",
            description: "tighter named netclass clearances route cleanly in tight corridor",
            board,
        },
        &HarnessConfig {
            output_dir: None,
            ..Default::default()
        },
    );
    assert!(outcome.error.is_none(), "error: {:?}", outcome.error);
    assert!(
        outcome.drc.is_clean(),
        "expected clean DRC under tighter netclass clearance, got: {:?}",
        outcome.drc.violations
    );
    let sol = &routed.solution;
    let t1_segs: Vec<Segment> = sol
        .tracks
        .iter()
        .filter(|t| t.net == n_t1)
        .map(Track::segment)
        .collect();
    let t2_segs: Vec<Segment> = sol
        .tracks
        .iter()
        .filter(|t| t.net == n_t2)
        .map(Track::segment)
        .collect();
    let min_edge_gap = t1_segs
        .iter()
        .flat_map(|&s1| {
            t2_segs
                .iter()
                .map(move |&s2| segment_to_segment_distance_nm(s1, s2) - 250_000.0)
        })
        .fold(f64::INFINITY, f64::min);
    assert!(
        (150_000.0 - 1.0..400_000.0).contains(&min_edge_gap),
        "expected tighter gap in [0.15mm, 0.40mm), got {} um",
        min_edge_gap / 1000.0
    );
}

#[test]
fn narrow_and_tight_anchor_minus_core_subtraction_matches_brute_force_oracle() {
    use pcb_core::DesignRules;

    // Board covering ALL quadrants of `(active_w, active_clr)` vs `(base_w=0.40mm, base_c=0.30mm)`:
    // - DEFAULT:       (0.40, 0.30)
    // - NARROW:        (0.10, 0.30)  -> track shrinks, via unchanged
    // - TIGHT:         (0.40, 0.10)  -> track & via both shrink against tight nets
    // - NARROW_TIGHT:  (0.10, 0.10)  -> deep shrink on both track & via
    // - NARROW_HV_MIX: (0.10, 0.40)  -> track shrinks (-0.05mm) while via EXPANDS (+0.10mm) vs DEFAULT!
    // - WIDE_TIGHT_MIX:(0.90, 0.10)  -> track EXPANDS (+0.05mm) while via SHRINKS (-0.20mm) vs TIGHT!
    // - WIDE_HV:       (0.80, 0.50)  -> pure expand on both track & via
    let mut b = Board::builder("sub_oracle", Rect::from_mm(0.0, 0.0, 8.0, 8.0))
        .layers(2)
        .rules(DesignRules {
            trace_width: Nm::from_mm(0.40),
            min_trace_width: Some(Nm::from_mm(0.10)),
            clearance: Nm::from_mm(0.30),
            min_clearance: Some(Nm::from_mm(0.10)),
            via_diameter: Nm::from_mm(0.60),
            via_drill: Nm::from_mm(0.30),
            edge_clearance: Nm::from_mm(0.20),
            ..Default::default()
        });
    let n_def = b.add_net("DEF");
    let n_narrow = b.add_net_with_rules("NARROW", Some(Nm::from_mm(0.10)), None);
    let n_tight = b.add_net_with_rules("TIGHT", None, Some(Nm::from_mm(0.10)));
    let n_nt = b.add_net_with_rules("NT", Some(Nm::from_mm(0.10)), Some(Nm::from_mm(0.10)));
    let n_nhv = b.add_net_with_rules("NHV", Some(Nm::from_mm(0.10)), Some(Nm::from_mm(0.40)));
    let n_wt = b.add_net_with_rules("WT", Some(Nm::from_mm(0.90)), Some(Nm::from_mm(0.10)));
    let n_whv = b.add_net_with_rules("WHV", Some(Nm::from_mm(0.80)), Some(Nm::from_mm(0.50)));
    let all_nets = [n_def, n_narrow, n_tight, n_nt, n_nhv, n_wt, n_whv];
    let board = b.build();
    board.validate().expect("valid oracle board");

    let cfg = GridConfig {
        pitch: Nm::from_mm(0.25),
        ..Default::default()
    };
    let mut eng = GridEngine::new(&board, &cfg).expect("engine");
    let geom = eng.geom;
    let pitch_f = geom.pitch as f64;
    let via_d = board.rules.via_diameter;

    // Build a rich multi-feature route with overlapping adjacent track cells (exercising
    // multi-cell self-overlap!), both `/` and `\` diagonals, a grid via, full & necked stubs,
    // and an oversized off-grid seeded via.
    let make_rich_route = |net_id: NetId, rule_idx: usize, active_w: Nm| NetRoute {
        net_id,
        rule_idx,
        paths: Vec::new(),
        track_cells: vec![
            geom.idx(10, 10, 0),
            geom.idx(11, 10, 0),
            geom.idx(12, 10, 0),
            geom.idx(12, 11, 0),
        ],
        diag_slash_cells: vec![geom.idx(13, 12, 0)],
        diag_bslash_cells: vec![geom.idx(15, 12, 0)],
        vias: vec![(16, 16, 0, 1)],
        stub_segments: vec![
            StubSegment {
                seg: Segment::new(Point::mm(2.5, 2.5), Point::mm(2.12, 2.63)),
                layer: 0,
                width: active_w,
            },
            StubSegment {
                seg: Segment::new(Point::mm(3.0, 2.75), Point::mm(3.38, 2.88)),
                layer: 0,
                width: Nm::from_mm(0.10).min(active_w),
            },
        ],
        stub_check_cells: Vec::new(),
        necked_stub_checks: Vec::new(),
        seeded_vias: vec![(Point::mm(5.12, 5.13), Nm::from_mm(0.80), 0, 1)],
        seeded_geometry: None,
    };

    // Helper: independent exact single-net occupancy bitsets for route A against active rule B.
    let brute_exact_occ = |route_a: &NetRoute, w_a: Nm, c_a: Nm, w_b: Nm, c_b: Nm| {
        let eff_c = c_a.max(c_b).0 as f64;
        let req_tt = w_a.half_f64() + w_b.half_f64() + eff_c;
        let req_tv = w_a.half_f64() + via_d.half_f64() + eff_c;
        let req_vt = via_d.half_f64() + w_b.half_f64() + eff_c;
        let req_vv = via_d.0 as f64 + eff_c;
        let exact_table = HaloTable::from_annuli(
            (0.0, 0.0, 0.0, 0.0),
            (req_tt, req_tv, req_vt, req_vv),
            pitch_f,
        );
        let (mut et, mut ev, mut es, mut eb) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        collect_route_halo_cells(
            geom,
            route_a,
            Some(&exact_table),
            true,
            w_a,
            (0.0, req_tt, 0.0, req_tv),
            (0.0, req_vt, 0.0, req_vv),
            via_d,
            &mut et,
            &mut ev,
            &mut es,
            &mut eb,
        );
        let total = geom.total_cells();
        let to_mask = |v: &[u32]| {
            let mut m = vec![false; total];
            for &id in v {
                m[id as usize] = true;
            }
            m
        };
        (to_mask(&et), to_mask(&ev), to_mask(&es), to_mask(&eb))
    };

    for &net_a in &all_nets {
        let rule_a = eng.rule_index_for_net(net_a);
        let w_a = eng.rule_halos[rule_a].trace_width;
        let c_a = eng.rule_halos[rule_a].clearance;
        let route_a = make_rich_route(net_a, rule_a, w_a);
        eng.stamp_net(&route_a, 1);

        let snap_t = eng.occ_track.clone();
        let snap_v = eng.occ_via.clone();
        let snap_s = eng.occ_diag_slash.clone();
        let snap_b = eng.occ_diag_bslash.clone();
        let routes = vec![Some(route_a.clone()), None];

        for &net_b in &all_nets {
            let rule_b = eng.rule_index_for_net(net_b);
            let w_b = eng.rule_halos[rule_b].trace_width;
            let c_b = eng.rule_halos[rule_b].clearance;

            eng.apply_annular_net_deltas(&routes, 1, rule_b);
            let (exp_t, exp_v, exp_s, exp_b) = brute_exact_occ(&route_a, w_a, c_a, w_b, c_b);

            for id in 0..geom.total_cells() {
                assert_eq!(
                    eng.occ_track[id] > 0,
                    exp_t[id],
                    "occ_track mismatch A={net_a} B={net_b} at {:?} (occ={})",
                    geom.cell_of(id),
                    eng.occ_track[id]
                );
                assert_eq!(
                    eng.occ_via[id] > 0,
                    exp_v[id],
                    "occ_via mismatch A={net_a} B={net_b} at {:?} (occ={})",
                    geom.cell_of(id),
                    eng.occ_via[id]
                );
                assert_eq!(
                    eng.occ_diag_slash[id] > 0,
                    exp_s[id],
                    "occ_diag_slash mismatch A={net_a} B={net_b} at {:?} (occ={})",
                    geom.cell_of(id),
                    eng.occ_diag_slash[id]
                );
                assert_eq!(
                    eng.occ_diag_bslash[id] > 0,
                    exp_b[id],
                    "occ_diag_bslash mismatch A={net_a} B={net_b} at {:?} (occ={})",
                    geom.cell_of(id),
                    eng.occ_diag_bslash[id]
                );
            }

            eng.rollback_annular_net_deltas();
            assert_eq!(eng.occ_track, snap_t);
            assert_eq!(eng.occ_via, snap_v);
            assert_eq!(eng.occ_diag_slash, snap_s);
            assert_eq!(eng.occ_diag_bslash, snap_b);
            assert!(eng.temp_net_occ_t.is_empty());
            assert!(eng.temp_net_occ_v.is_empty());
            assert!(eng.temp_net_occ_slash.is_empty());
            assert!(eng.temp_net_occ_bslash.is_empty());
            assert!(eng.temp_net_sub_t.is_empty());
            assert!(eng.temp_net_sub_v.is_empty());
            assert!(eng.temp_net_sub_slash.is_empty());
            assert!(eng.temp_net_sub_bslash.is_empty());
        }

        eng.stamp_net(&route_a, -1);
        assert!(eng.occ_track.iter().all(|&x| x == 0));
        assert!(eng.occ_via.iter().all(|&x| x == 0));
        assert!(eng.occ_diag_slash.iter().all(|&x| x == 0));
        assert!(eng.occ_diag_bslash.iter().all(|&x| x == 0));
    }
}

#[test]
fn narrow_net_does_not_trigger_default_net_restamping_and_zero_offset_tables_skip_lattice() {
    use pcb_core::DesignRules;

    // Board modeled on fixtures' .kicad_pro rules: default 0.250 mm, clearance 0.200 mm,
    // via 0.600 mm, pitch 0.250 mm, plus 1 narrow net at 0.127 mm (zero discrete shrink
    // offsets: [388.5, 450.0) um crosses no lattice shell!) and 1 slightly wider net at
    // 0.280 mm (zero discrete add offsets: [450.0, 465.0) um crosses no lattice shell!).
    let mut b = Board::builder("no_restamp", Rect::from_mm(0.0, 0.0, 16.0, 14.0))
        .layers(2)
        .rules(DesignRules {
            trace_width: Nm::from_um(250),
            min_trace_width: Some(Nm::from_um(127)),
            clearance: Nm::from_um(200),
            via_diameter: Nm::from_um(600),
            via_drill: Nm::from_um(300),
            edge_clearance: Nm::from_um(300),
            ..Default::default()
        });
    let mut def_nets = Vec::new();
    for i in 0..6 {
        let nid = b.add_net(format!("D{i}"));
        let y = 2.0 + i as f64 * 1.5;
        b.add_smd_circle_pad(
            format!("D{i}_A"),
            Point::mm(2.0, y),
            Nm::from_mm(0.5),
            LayerId(0),
            Some(nid),
        );
        b.add_smd_circle_pad(
            format!("D{i}_B"),
            Point::mm(14.0, y),
            Nm::from_mm(0.5),
            LayerId(0),
            Some(nid),
        );
        def_nets.push(nid);
    }
    let n_narrow = b.add_net_with_rules("NARROW_127", Some(Nm::from_um(127)), None);
    b.add_smd_circle_pad(
        "NK_A",
        Point::mm(2.0, 11.5),
        Nm::from_mm(0.5),
        LayerId(0),
        Some(n_narrow),
    );
    b.add_smd_circle_pad(
        "NK_B",
        Point::mm(14.0, 11.5),
        Nm::from_mm(0.5),
        LayerId(0),
        Some(n_narrow),
    );
    let n_slight_wide = b.add_net_with_rules("SLIGHT_WIDE", Some(Nm::from_um(280)), None);
    let board = b.build();
    board.validate().expect("valid board");

    let cfg = GridConfig {
        pitch: Nm::from_um(250),
        ..Default::default()
    };
    let mut eng = GridEngine::new(&board, &cfg).expect("engine");

    // 1. Default anchor is NOT pulled down by the narrow net.
    assert_eq!(eng.base_w, Nm::from_um(250));
    assert_eq!(eng.base_c, Nm::from_um(200));

    let r_def = eng.rule_index_for_net(def_nets[0]);
    let r_narrow = eng.rule_index_for_net(n_narrow);
    let r_slight = eng.rule_index_for_net(n_slight_wide);
    assert!(!eng.needs_pairwise_delta(r_def));
    assert!(eng.needs_pairwise_delta(r_narrow));
    assert!(eng.needs_pairwise_delta(r_slight));

    // 2. Split discrete-table emptiness vs continuous stub presence:
    let ann_sub = &eng.pairwise_annuli[r_def][r_narrow];
    assert!(ann_sub.sub_track_table_is_empty);
    assert!(ann_sub.has_sub_continuous);
    let ann_add = &eng.pairwise_annuli[r_def][r_slight];
    assert!(ann_add.add_table_is_empty);
    assert!(ann_add.has_add_continuous);

    // 3. Default nets do ZERO annular delta calls; zero-offset narrow & slight-wide nets do
    //    ZERO lattice scans even when routes contain both lattice cells and off-grid stubs!
    //    Also test lattice-only route (0 collect calls!), stub-only route (collects only the
    //    matching add/sub side, never the opposite side), and seeded-via-only route!
    let route_lattice_only = NetRoute {
        net_id: def_nets[0],
        rule_idx: r_def,
        paths: Vec::new(),
        track_cells: vec![eng.idx(8, 8, 0), eng.idx(9, 8, 0)],
        diag_slash_cells: Vec::new(),
        diag_bslash_cells: Vec::new(),
        vias: Vec::new(),
        stub_segments: Vec::new(),
        stub_check_cells: Vec::new(),
        necked_stub_checks: Vec::new(),
        seeded_vias: Vec::new(),
        seeded_geometry: None,
    };
    eng.stamp_net(&route_lattice_only, 1);
    let routes_lat = vec![Some(route_lattice_only.clone()), None];

    // Default net: 0 delta calls, 0 collect calls, 0 lattice scans.
    eng.apply_annular_net_deltas(&routes_lat, 1, r_def);
    assert_eq!(eng.total_annular_delta_calls, 0);
    assert_eq!(eng.total_annular_collect_calls, 0);
    assert_eq!(eng.total_annular_lattice_scans, 0);
    eng.rollback_annular_net_deltas();

    // Narrow 0.127mm and slight-wide 0.280mm against lattice-only route: 0 collect calls, 0 lattice scans!
    eng.apply_annular_net_deltas(&routes_lat, 1, r_narrow);
    assert_eq!(eng.total_annular_delta_calls, 1);
    assert_eq!(eng.total_annular_collect_calls, 0);
    assert_eq!(eng.total_annular_lattice_scans, 0);
    eng.rollback_annular_net_deltas();

    eng.apply_annular_net_deltas(&routes_lat, 1, r_slight);
    assert_eq!(eng.total_annular_collect_calls, 0);
    assert_eq!(eng.total_annular_lattice_scans, 0);
    eng.rollback_annular_net_deltas();
    eng.stamp_net(&route_lattice_only, -1);

    // Stub-only route (no seeded_vias): narrow runs sub-only (1 collect, 0 core scans when
    // stub is centered on grid so [388.5, 450) hits 0 cells); slight-wide runs add-only (1 collect)!
    let stub_seg = Segment::new(Point::mm(6.0, 6.0), Point::mm(6.0, 6.0));
    let route_stub_only = NetRoute {
        stub_segments: vec![StubSegment {
            seg: stub_seg,
            layer: 0,
            width: Nm::from_um(250),
        }],
        ..route_lattice_only.clone()
    };
    eng.stamp_net(&route_stub_only, 1);
    let routes_stub = vec![Some(route_stub_only.clone()), None];

    eng.apply_annular_net_deltas(&routes_stub, 1, r_narrow);
    assert_eq!(eng.total_annular_collect_calls, 1);
    assert_eq!(eng.total_annular_lattice_scans, 0);
    assert_eq!(eng.total_sub_core_scans, 0);
    eng.rollback_annular_net_deltas();

    eng.apply_annular_net_deltas(&routes_stub, 1, r_slight);
    assert_eq!(eng.total_annular_collect_calls, 2);
    assert_eq!(eng.total_annular_lattice_scans, 0);
    eng.rollback_annular_net_deltas();
    eng.stamp_net(&route_stub_only, -1);

    // Off-grid stub placed so ONLY diagonal slash/bslash or track cells land in [388.5, 450):
    // Point (6.0, 6.0) -> (6.0, 6.0) shifted by (0.09, 0.0) so (22, 24) at x=5.50 has d=590um,
    // (26, 24) at x=6.50 has d=410um in [388.5, 450)! That triggers 1 core scan.
    let route_stub_hit = NetRoute {
        stub_segments: vec![StubSegment {
            seg: Segment::new(Point::mm(6.09, 6.0), Point::mm(6.09, 6.0)),
            layer: 0,
            width: Nm::from_um(250),
        }],
        ..route_lattice_only
    };
    eng.stamp_net(&route_stub_hit, 1);
    let routes_hit = vec![Some(route_stub_hit.clone()), None];
    eng.apply_annular_net_deltas(&routes_hit, 1, r_narrow);
    assert_eq!(eng.total_sub_core_scans, 1);
    assert_eq!(eng.occ_track[eng.idx(26, 24, 0)], 0);
    eng.rollback_annular_net_deltas();
    assert_eq!(eng.occ_track[eng.idx(26, 24, 0)], 1);
    eng.stamp_net(&route_stub_hit, -1);

    // 4. Full PathFinder run on 6 default nets + 1 narrow 0.127 mm net:
    //    Only the 1 narrow net ever enters `apply_annular_net_deltas` (2 calls on a 1-iter
    //    converged run: routing pass + convergence pass), with 0 lattice scans!
    let mut eng_run = GridEngine::new(&board, &cfg).expect("engine");
    let outcome = eng_run.run(None).expect("run");
    assert_eq!(outcome.iterations, 1);
    assert_eq!(
        eng_run.total_annular_delta_calls, 2,
        "only the single narrow net (routing + convergence pass) should invoke annular deltas"
    );
    assert_eq!(
        eng_run.total_annular_lattice_scans, 0,
        "0.127 mm narrow net at 0.25 mm pitch has empty discrete table and must skip lattice scans"
    );
}

#[test]
fn clearance_predicates_sorted_diff_and_non_empty_lattice_scan_counters() {
    use pcb_core::DesignRules;

    // 1. Direct unit tests for `can_expand_track_clearance`, `can_expand_any_clearance`, and
    //    `can_shrink_track_clearance` across exact boundaries (kills `-> true`, `> -> >=`,
    //    `+ -> *`, `+ -> -`).
    let bw = Nm::from_um(400); // half = 200
    let bc = Nm::from_um(300); // base sum = 500
    assert!(!can_expand_track_clearance(bw, bc, bw, bc));
    assert!(!can_expand_any_clearance(bw, bc, bw, bc));
    assert!(!can_shrink_track_clearance(bw, bc, bw, bc));
    // Narrow + elevated clearance whose sum == base sum (100/2 + 450 = 500 == 200 + 300):
    assert!(!can_expand_track_clearance(
        Nm::from_um(100),
        Nm::from_um(450),
        bw,
        bc
    ));
    assert!(can_expand_any_clearance(
        Nm::from_um(100),
        Nm::from_um(450),
        bw,
        bc
    ));
    assert!(can_shrink_track_clearance(
        Nm::from_um(100),
        Nm::from_um(450),
        bw,
        bc
    ));
    // Narrow + elevated clearance strictly exceeding base sum (100/2 + 460 = 510 > 500):
    assert!(can_expand_track_clearance(
        Nm::from_um(100),
        Nm::from_um(460),
        bw,
        bc
    ));
    // Pure narrow (100, 300): never expands, shrinks.
    assert!(!can_expand_track_clearance(Nm::from_um(100), bc, bw, bc));
    assert!(!can_expand_any_clearance(Nm::from_um(100), bc, bw, bc));
    assert!(can_shrink_track_clearance(Nm::from_um(100), bc, bw, bc));
    // Pure tight clearance (400, 100): never expands, shrinks.
    assert!(!can_expand_track_clearance(bw, Nm::from_um(100), bw, bc));
    assert!(!can_expand_any_clearance(bw, Nm::from_um(100), bw, bc));
    assert!(can_shrink_track_clearance(bw, Nm::from_um(100), bw, bc));
    // Wide + tight clearance (600, 100): expands (300+300>500) AND shrinks (300+100<500).
    assert!(can_expand_track_clearance(
        Nm::from_um(600),
        Nm::from_um(100),
        bw,
        bc
    ));
    assert!(can_shrink_track_clearance(
        Nm::from_um(600),
        Nm::from_um(100),
        bw,
        bc
    ));

    // 2. Direct unit test for `for_each_sorted_diff`:
    let mut out = Vec::new();
    for_each_sorted_diff(&[1, 3, 5, 7, 9], &[0, 3, 4, 7, 10], |x| out.push(x));
    assert_eq!(out, vec![1, 5, 9]);

    // 3. Non-empty additive and subtractive discrete lattice scans increment
    //    `total_annular_lattice_scans` (kills `+= -> *=` on both add and sub scan counters),
    //    and single-buffer non-empty sub candidates (`v`, `slash`, `bslash`) each trigger
    //    `total_sub_core_scans` (kills `|| -> &&` and `delete !` on `has_sub_cand`).
    let mut b = Board::builder("scan_counts", Rect::from_mm(0.0, 0.0, 8.0, 8.0))
        .layers(2)
        .rules(DesignRules {
            trace_width: Nm::from_um(400),
            min_trace_width: Some(Nm::from_um(100)),
            clearance: Nm::from_um(300),
            min_clearance: Some(Nm::from_um(100)),
            via_diameter: Nm::from_um(600),
            via_drill: Nm::from_um(300),
            ..Default::default()
        });
    let n_def = b.add_net("DEF");
    let n_wide = b.add_net_with_rules("WIDE", Some(Nm::from_um(900)), None);
    let n_tight = b.add_net_with_rules("TIGHT", Some(Nm::from_um(100)), Some(Nm::from_um(100)));
    let n_tight_only = b.add_net_with_rules("TIGHT_V", None, Some(Nm::from_um(100)));
    let n_wide_tight =
        b.add_net_with_rules("WIDE_TIGHT", Some(Nm::from_um(800)), Some(Nm::from_um(100)));
    let board = b.build();
    let cfg = GridConfig {
        pitch: Nm::from_um(250),
        ..Default::default()
    };
    let mut eng = GridEngine::new(&board, &cfg).unwrap();
    let r_def = eng.rule_index_for_net(n_def);
    let r_wide = eng.rule_index_for_net(n_wide);
    let r_tight = eng.rule_index_for_net(n_tight);
    let r_tight_only = eng.rule_index_for_net(n_tight_only);
    let r_wide_tight = eng.rule_index_for_net(n_wide_tight);

    let r_track = NetRoute {
        net_id: n_def,
        rule_idx: r_def,
        paths: Vec::new(),
        track_cells: vec![eng.idx(12, 12, 0)],
        diag_slash_cells: Vec::new(),
        diag_bslash_cells: Vec::new(),
        vias: Vec::new(),
        stub_segments: Vec::new(),
        stub_check_cells: Vec::new(),
        necked_stub_checks: Vec::new(),
        seeded_vias: Vec::new(),
        seeded_geometry: None,
    };
    eng.stamp_net(&r_track, 1);
    let routes = vec![Some(r_track.clone()), None];
    eng.apply_annular_net_deltas(&routes, 1, r_wide);
    assert_eq!(eng.total_annular_lattice_scans, 1);
    eng.rollback_annular_net_deltas();

    eng.apply_annular_net_deltas(&routes, 1, r_tight);
    assert_eq!(eng.total_annular_lattice_scans, 2);
    assert_eq!(eng.total_sub_core_scans, 1);
    eng.rollback_annular_net_deltas();
    eng.stamp_net(&r_track, -1);

    // Mixed-quadrant via-only shrink (`TIGHT_V` vs `WIDE_TIGHT`): track radius delta is 0
    // (700um == 700um) while via radius shrinks (600um < 800um), so `stamped_v` is non-empty
    // while `stamped_t`, `stamped_slash`, and `stamped_bslash` are all EMPTY!
    // Kills `|| -> &&` on `has_sub_cand` (`!stamped_bslash.is_empty()`).
    let r_via_tight = NetRoute {
        net_id: n_tight_only,
        rule_idx: r_tight_only,
        paths: Vec::new(),
        track_cells: vec![eng.idx(12, 12, 0)],
        diag_slash_cells: Vec::new(),
        diag_bslash_cells: Vec::new(),
        vias: Vec::new(),
        stub_segments: Vec::new(),
        stub_check_cells: Vec::new(),
        necked_stub_checks: Vec::new(),
        seeded_vias: Vec::new(),
        seeded_geometry: None,
    };
    eng.stamp_net(&r_via_tight, 1);
    let routes_v = vec![Some(r_via_tight.clone()), None];
    let before_core = eng.total_sub_core_scans;
    eng.apply_annular_net_deltas(&routes_v, 1, r_wide_tight);
    assert!(eng.stamped_t.is_empty());
    assert!(eng.stamped_slash.is_empty());
    assert!(eng.stamped_bslash.is_empty());
    assert!(!eng.stamped_v.is_empty());
    assert!(eng.total_sub_core_scans > before_core);
    eng.rollback_annular_net_deltas();
    eng.stamp_net(&r_via_tight, -1);
}

#[test]
fn static_track_via_diag_and_segment_margin_with_npth_oval_slot_and_custom_rules() {
    use pcb_core::{DrillShape, KeepoutRestrictions, LayerSet, PadShape, Polygon};

    let rect_poly = |x0: i64, y0: i64, x1: i64, y1: i64| {
        Polygon::new(vec![
            Point::nm(x0, y0),
            Point::nm(x1, y0),
            Point::nm(x1, y1),
            Point::nm(x0, y1),
        ])
    };

    // 1. Rectangular board with an NPTH oval slot + keepouts + THT pads + SMD pad.
    let mut b = Board::builder("static_custom_via", Rect::from_mm(0.0, 0.0, 12.0, 12.0)).layers(2);
    let n1 = b.add_net("N1");
    // NPTH oval slot centered at (6.0, 6.0), width=1.0mm, height=0.4mm (y in [5.8, 6.2]).
    b.add_pad(
        "NPTH_SLOT",
        Point::mm(6.0, 6.0),
        PadShape::Oval {
            width: Nm::from_mm(1.0),
            height: Nm::from_mm(0.4),
        },
        0,
        LayerSet::All,
        None,
        Some(DrillShape::Oval {
            width: Nm::from_mm(1.0),
            height: Nm::from_mm(0.4),
        }),
    );
    // Via keepouts for exact half_v = 500_000 nm checks around (2.5, 3.0), (2.5, 8.0), (2.5, 5.5).
    let via_ko = KeepoutRestrictions {
        tracks: false,
        vias: true,
        copper_pours: false,
    };
    let mm = |v: f64| Nm::from_mm(v).0;
    // Horizontal distance = 499_999 nm (< 500_000, > 500_000 - 2).
    b.add_keepout_with_restrictions(
        "KO_X",
        Rect::new(
            Point::nm(mm(2.5) + 499_999, mm(2.5)),
            Point::nm(mm(3.5), mm(3.5)),
        ),
        LayerSet::Single(LayerId(0)),
        via_ko,
    );
    // Vertical distance = 499_999 nm (< 500_000, > 500_000 - 2).
    b.add_keepout_with_restrictions(
        "KO_Y",
        Rect::new(
            Point::nm(mm(2.0), mm(8.0) + 499_999),
            Point::nm(mm(3.0), mm(9.0)),
        ),
        LayerSet::Single(LayerId(0)),
        via_ko,
    );
    // Exact distance = 500_000 nm (== half_v -> NOT blocked).
    b.add_keepout_with_restrictions(
        "KO_EXACT",
        Rect::new(
            Point::nm(mm(2.5) + 500_000, mm(5.0)),
            Point::nm(mm(3.5), mm(6.0)),
        ),
        LayerSet::Single(LayerId(0)),
        via_ko,
    );
    // THT pad 1 at (9.0, 3.0): drill diameter 0.5mm (r = 250_000 nm).
    b.add_pad(
        "THT1",
        Point::mm(9.0, 3.0),
        PadShape::Circle {
            diameter: Nm::from_mm(0.8),
        },
        0,
        LayerSet::All,
        Some(n1),
        Some(DrillShape::Circle(Nm::from_mm(0.5))),
    );
    // THT pad 2 at (9.0, 6.0): drill diameter 0.8mm (r = 400_000 nm).
    b.add_pad(
        "THT2",
        Point::mm(9.0, 6.0),
        PadShape::Circle {
            diameter: Nm::from_mm(1.0),
        },
        0,
        LayerSet::All,
        Some(n1),
        Some(DrillShape::Circle(Nm::from_mm(0.8))),
    );
    // SMD pad at (9.0, 9.0): diameter 0.5mm (r = 250_000 nm), via-in-pad disallowed.
    b.add_smd_circle_pad(
        "SMD1",
        Point::mm(9.0, 9.0),
        Nm::from_mm(0.5),
        LayerId(0),
        Some(n1),
    );

    let mut board = b.build();
    board.rules.edge_clearance = Nm::from_um(250);
    board.rules.trace_width = Nm::from_um(200);
    board.rules.via_diameter = Nm::from_um(600);
    board.rules.via_drill = Nm::from_um(300);

    let cfg = GridConfig::default(); // pitch = 0.25mm
    let eng = GridEngine::new(&board, &cfg).expect("engine");
    assert!(eng.has_npth_oval_slots);

    let base_v = board.rules.via_diameter;
    let base_vdr = board.rules.via_drill;

    // 1a. is_track_cell_statically_blocked near NPTH oval slot:
    // Cell (6.0, 6.75) has distance 0.55mm to slot (edge_base=0.35mm -> unblocked, active_w=0.8mm -> edge=0.65mm -> blocked).
    let (tx, ty) = eng.geom.snap_point(Point::mm(6.0, 6.75));
    let tidx = eng.idx(tx, ty, 0);
    assert!(!eng.is_track_cell_statically_blocked(tx, ty, 0, tidx, board.rules.trace_width));
    assert!(eng.is_track_cell_statically_blocked(tx, ty, 0, tidx, Nm::from_um(800)));

    // 1b. is_via_cell_statically_blocked near NPTH oval slot:
    // Cell (6.0, 7.0) has margin 0.80mm to slot (edge_base=0.55mm -> unblocked).
    let (vx, vy) = eng.geom.snap_point(Point::mm(6.0, 7.0));
    let vidx = eng.idx(vx, vy, 0);
    assert!(!eng.is_via_cell_statically_blocked(vx, vy, 0, vidx, base_v, base_vdr));
    // active_via_d = 1.2mm -> edge_v = 0.85mm > 0.80mm -> blocked.
    assert!(eng.is_via_cell_statically_blocked(vx, vy, 0, vidx, Nm::from_um(1200), base_vdr));
    // Exact boundary: active_via_d = 1.1mm -> edge_v = 0.80mm == margin -> NOT blocked.
    assert!(!eng.is_via_cell_statically_blocked(vx, vy, 0, vidx, Nm::from_um(1100), base_vdr));

    // 1c. active_via_d < base_v unblocks a cell blocked at base_v by board edge:
    // Cell (0.5, 6.0) has margin 0.50mm; base edge_v = 0.55mm (blocked); active_via_d = 0.4mm -> edge_v = 0.45mm (unblocked).
    let (ex, ey) = eng.geom.snap_point(Point::mm(0.5, 6.0));
    let eidx = eng.idx(ex, ey, 0);
    assert!(eng.is_via_cell_statically_blocked(ex, ey, 0, eidx, base_v, base_vdr));
    assert!(!eng.is_via_cell_statically_blocked(ex, ey, 0, eidx, Nm::from_um(400), base_vdr));

    // 1d. Via keepouts (x-extent, y-extent, exact boundary) with active_via_d = 1.0mm (half = 500_000 nm):
    let (kx1, ky1) = eng.geom.snap_point(Point::mm(2.5, 3.0));
    assert!(eng.is_via_cell_statically_blocked(
        kx1,
        ky1,
        0,
        eng.idx(kx1, ky1, 0),
        Nm::from_um(1000),
        base_vdr
    ));
    let (kx2, ky2) = eng.geom.snap_point(Point::mm(2.5, 8.0));
    assert!(eng.is_via_cell_statically_blocked(
        kx2,
        ky2,
        0,
        eng.idx(kx2, ky2, 0),
        Nm::from_um(1000),
        base_vdr
    ));
    let (kx3, ky3) = eng.geom.snap_point(Point::mm(2.5, 5.5));
    assert!(!eng.is_via_cell_statically_blocked(
        kx3,
        ky3,
        0,
        eng.idx(kx3, ky3, 0),
        Nm::from_um(1000),
        base_vdr
    ));

    // 1e. THT pad drill overlap with active_via_drill != base_vdr:
    // Cell (9.5, 3.0) is 500_000 nm from THT1 (drill r=250_000):
    // base_vdr=300um (r=150_000) -> sep=100_000 >= 1.0 (unblocked).
    let (dx1, dy1) = eng.geom.snap_point(Point::mm(9.5, 3.0));
    let didx1 = eng.idx(dx1, dy1, 0);
    assert!(!eng.is_via_cell_statically_blocked(dx1, dy1, 0, didx1, base_v, base_vdr));
    // active_via_drill = 500um (r=250_000) -> sep = 0.0 < 1.0 -> blocked!
    assert!(eng.is_via_cell_statically_blocked(dx1, dy1, 0, didx1, base_v, Nm::from_um(500)));
    // Exact boundary: active_via_drill = 499_998 nm (r=249_999) -> sep = 1.0 (NOT < 1.0) -> unblocked!
    assert!(!eng.is_via_cell_statically_blocked(dx1, dy1, 0, didx1, base_v, Nm(499_998)));
    // Shrink active_via_drill < base_vdr unblocks THT2 at (9.5, 6.0):
    let (dx2, dy2) = eng.geom.snap_point(Point::mm(9.5, 6.0));
    let didx2 = eng.idx(dx2, dy2, 0);
    assert!(eng.is_via_cell_statically_blocked(dx2, dy2, 0, didx2, base_v, base_vdr));
    assert!(!eng.is_via_cell_statically_blocked(dx2, dy2, 0, didx2, base_v, Nm::from_um(100)));

    // 1f. SMD pad via-in-pad disallow with active_via_d != base_v:
    // Cell (9.75, 9.0) has point_to_pad_distance = 500_000 nm from SMD1 (r=250_000).
    let (sx, sy) = eng.geom.snap_point(Point::mm(9.75, 9.0));
    let sidx = eng.idx(sx, sy, 0);
    assert!(!eng.is_via_cell_statically_blocked(sx, sy, 0, sidx, base_v, base_vdr));
    // active_via_d = 1.0mm (half_v = 500_000) -> d = 500_000 < 500_001 -> blocked!
    assert!(eng.is_via_cell_statically_blocked(sx, sy, 0, sidx, Nm::from_um(1000), base_vdr));
    // Exact boundary: active_via_d = 999_998 nm (half_v = 499_999) -> d = 500_000 NOT < 500_000 -> unblocked!
    assert!(!eng.is_via_cell_statically_blocked(sx, sy, 0, sidx, Nm(999_998), base_vdr));

    // 1g. is_segment_board_margin_at_least with NPTH oval slot + non-NPTH THT pad:
    // Segment at y = 6.45mm passes 0.25mm from slot edge (y=6.2mm), min_margin = 0.30mm -> false.
    assert!(!eng.is_segment_board_margin_at_least(
        Segment::new(Point::mm(3.0, 6.45), Point::mm(9.0, 6.45)),
        300_000.0
    ));
    // Exact boundary: y = 6.50mm -> distance = 0.30mm == min_margin -> true.
    assert!(eng.is_segment_board_margin_at_least(
        Segment::new(Point::mm(3.0, 6.50), Point::mm(9.0, 6.50)),
        300_000.0
    ));
    // Passes within 0.15mm of circular THT1 drill at (9.0, 3.0) (NOT an NPTH oval slot) -> true.
    assert!(eng.is_segment_board_margin_at_least(
        Segment::new(Point::mm(7.0, 3.40), Point::mm(11.0, 3.40)),
        300_000.0
    ));

    // 2. is_diag_statically_blocked with cutout-only board (no non-rect outline, no NPTH slots).
    let mut bc = Board::builder("diag_cutout", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).layers(2);
    bc.add_cutout(rect_poly(mm(4.0), mm(4.0), mm(6.0), mm(6.0)));
    let mut board_c = bc.build();
    board_c.rules.edge_clearance = Nm::from_um(250);
    board_c.rules.trace_width = Nm::from_um(200);
    let cfg_c = GridConfig {
        pitch: Nm::from_um(500),
        ..Default::default()
    };
    let eng_c = GridEngine::new(&board_c, &cfg_c).expect("engine_c");
    // Square (7, 7) spans [3.5..4.0, 3.5..4.0]; backslash diagonal (4.0, 3.5)-(3.5, 4.0)
    // has distance sqrt(0.25^2 + 0.25^2) = 353_553 nm from cutout corner (4.0, 4.0).
    // Base edge_t = 250 + 100 = 350um (< 353.55um -> unblocked); active_w = 400um -> edge_t = 450um (> 353.55um -> blocked).
    let sq = eng_c.idx(7, 7, 0);
    assert!(!eng_c.is_diag_statically_blocked(7, 7, 0, sq, false, Nm::from_um(200)));
    assert!(eng_c.is_diag_statically_blocked(7, 7, 0, sq, false, Nm::from_um(400)));
}

#[test]
fn necked_stub_conflicts_with_routes_respects_min_hole_clearance() {
    let mut b =
        Board::builder("necked_stub_hole_clr", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).layers(2);
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
    let mut board = b.build();
    board.rules.clearance = Nm::from_um(150);
    board.rules.trace_width = Nm::from_um(200);
    board.rules.via_diameter = Nm::from_um(600);
    board.rules.via_drill = Nm::from_um(300);
    board.rules.min_hole_clearance = Some(Nm::from_um(600));

    let cfg = GridConfig::default(); // pitch = 0.25mm
    let eng = GridEngine::new(&board, &cfg).expect("engine");
    let (vx, vy) = eng.geom.snap_point(Point::mm(5.0, 5.0));

    let other = NetRoute {
        net_id: n2,
        rule_idx: 0,
        paths: Vec::new(),
        track_cells: Vec::new(),
        diag_slash_cells: Vec::new(),
        diag_bslash_cells: Vec::new(),
        vias: vec![(vx, vy, 0, 1)],
        stub_segments: Vec::new(),
        stub_check_cells: Vec::new(),
        necked_stub_checks: Vec::new(),
        seeded_vias: Vec::new(),
        seeded_geometry: None,
    };
    let routes = vec![None, Some(other)];

    // stub_half=100um, other_via_half=300um, eff_clr=150um => cu_req = 550um.
    // other_via_drill_half=150um, min_hole_clr=600um => hole_req = 100 + 150 + 600 = 850um.
    let stub_conflict = StubSegment {
        seg: Segment::new(Point::mm(4.0, 5.80), Point::mm(6.0, 5.80)),
        layer: 0,
        width: Nm::from_um(200),
    };
    assert!(eng.necked_stub_conflicts_with_routes(n1, &stub_conflict, &routes, 0));

    let stub_clear = StubSegment {
        seg: Segment::new(Point::mm(4.0, 5.90), Point::mm(6.0, 5.90)),
        layer: 0,
        width: Nm::from_um(200),
    };
    assert!(!eng.necked_stub_conflicts_with_routes(n1, &stub_clear, &routes, 0));
}
