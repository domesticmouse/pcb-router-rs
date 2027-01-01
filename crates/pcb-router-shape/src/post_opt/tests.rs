use std::f64::consts::SQRT_2;

use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::{
    Board, DesignRules, FilledPolygon, Layer, LayerId, LayerRole, Nm, Point, Polygon, Rect,
    RouteSeed, Via,
};
use pcb_drc::check_drc;

use super::spread::SlideGeometry;
use super::via_min::evaluate_chain_cost_nm;
use super::*;
use pcb_core::is_octilinear;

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

fn default_opt_cfg<'a>(routable: &'a [u8], power_mask: &'a [bool]) -> PostOptConfig<'a> {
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

fn insert_tracks_into_grid(
    board: &Board,
    grid: &mut CoarseBinGrid,
    tracks: &[Track],
) -> Vec<DynTrackId> {
    tracks
        .iter()
        .map(|t| {
            let li = resolve_layer_index(board, t.layer).unwrap();
            grid.insert_track(t.segment(), t.width, li, t.net)
        })
        .collect()
}

fn insert_vias_into_grid(board: &Board, grid: &mut CoarseBinGrid, vias: &[Via]) -> Vec<DynViaId> {
    vias.iter()
        .map(|v| {
            let (lo, hi) = resolve_via_span_indices(board, v).unwrap();
            grid.insert_via(v.position, v.diameter, v.drill, lo, hi, v.net)
        })
        .collect()
}

#[test]
fn collinear_direction_and_merge_preserves_anchors_and_width_boundaries() {
    // Exact collinear same-direction checks across H, V, 45°, fold-back, and bends.
    assert!(are_collinear_same_direction(
        Point::mm(0.0, 0.0),
        Point::mm(2.0, 0.0),
        Point::mm(5.0, 0.0)
    ));
    assert!(are_collinear_same_direction(
        Point::mm(0.0, 0.0),
        Point::mm(2.0, 2.0),
        Point::mm(5.0, 5.0)
    ));
    assert!(!are_collinear_same_direction(
        Point::mm(0.0, 0.0),
        Point::mm(5.0, 0.0),
        Point::mm(2.0, 0.0)
    ));
    assert!(!are_collinear_same_direction(
        Point::mm(0.0, 0.0),
        Point::mm(2.0, 0.0),
        Point::mm(2.0, 3.0)
    ));
    assert!(!are_collinear_same_direction(
        Point::mm(0.0, 0.0),
        Point::mm(2.0, 0.0),
        Point::mm(4.0, 2.0)
    ));

    let mut b =
        Board::builder("collinear", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).rules(test_rules());
    let n1 = b.add_net("N1");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(2.0, 10.0),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(10.0, 10.0),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "P3",
        Point::mm(22.0, 10.0),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n1),
    );
    let board = b.build();

    let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);
    let rails = EscapeRails::build(&board);
    let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
    let mut scratch = AstarScratch::new();
    let mut counters = AstarCounters::default();
    let mut dyn_cands = 0u64;
    let mut dyn_dist = 0u64;

    let w = Nm::from_um(200);
    let w_neck = Nm::from_um(120);
    // P1(2,10) --neck(120um)--> (4,10) --200um--> (7,10) --200um--> P2(10,10)
    // --200um--> (14,10) --200um--> (18,10) --200um--> P3(22,10)
    // Plus a zero-length track and an exact duplicate track.
    let mut tracks = vec![
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(2.0, 10.0),
            Point::mm(4.0, 10.0),
            w_neck,
        ),
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(4.0, 10.0),
            Point::mm(7.0, 10.0),
            w,
        ),
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(7.0, 10.0),
            Point::mm(10.0, 10.0),
            w,
        ),
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(10.0, 10.0),
            Point::mm(14.0, 10.0),
            w,
        ),
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(14.0, 10.0),
            Point::mm(18.0, 10.0),
            w,
        ),
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(18.0, 10.0),
            Point::mm(22.0, 10.0),
            w,
        ),
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(14.0, 10.0),
            Point::mm(14.0, 10.0),
            w,
        ), // zero-len
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(18.0, 10.0),
            Point::mm(14.0, 10.0),
            w,
        ), // dup reversed
    ];
    let mut track_ids = insert_tracks_into_grid(&board, &mut grid, &tracks);
    let mut vias = Vec::new();
    let mut via_ids = Vec::new();

    let routable = [0u8, 1u8];
    let power_mask = [false, false];
    let cfg = PostOptConfig {
        enable_via_minimization: false,
        enable_trace_spreading: false,
        ..default_opt_cfg(&routable, &power_mask)
    };
    let mut ctx = PostOptContext {
        static_idx: &static_idx,
        pour_penalties: &pp,
        rails: &rails,
        dyn_idx: &mut grid,
        scratch: &mut scratch,
        cfg: &cfg,
        counters: &mut counters,
        dyn_candidates: &mut dyn_cands,
        dyn_dist_calls: &mut dyn_dist,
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

    // Expect: (2,10)->(4,10) neckdown preserved, (4,10)->(10,10) merged (stopped at P2 anchor),
    // (10,10)->(22,10) merged (2 merges). Total 3 tracks, 3 merges.
    assert_eq!(stats.collinear_merges, 3);
    assert_eq!(tracks.len(), 3);
    assert_eq!(grid.live_track_count(), 3);
    assert!(tracks.iter().any(|t| t.width == w_neck));
    // P2(10,10) anchor must NOT be merged across.
    assert!(
        tracks
            .iter()
            .any(|t| t.start == Point::mm(10.0, 10.0) || t.end == Point::mm(10.0, 10.0))
    );
}

#[test]
fn spur_pruning_removes_unanchored_dead_ends_but_preserves_anchors_and_neckdown() {
    let mut b = Board::builder("spurs", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).rules(test_rules());
    let n1 = b.add_net("N1");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(4.0, 10.0),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(20.0, 10.0),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n1),
    );
    let board = b.build();

    // PlaneTrunk polygon on TOP covering (12, 14) to anchor a zone-entry stub.
    let trunk_fp = FilledPolygon::new(
        Polygon::new(vec![
            Point::mm(11.0, 13.0),
            Point::mm(13.0, 13.0),
            Point::mm(13.0, 15.0),
            Point::mm(11.0, 15.0),
        ]),
        Vec::new(),
    );
    let indexed_fp = [IndexedFilledPolygon::new(&trunk_fp)];
    let trunks = [(0u8, indexed_fp.as_slice())];

    let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);
    let rails = EscapeRails::build(&board);
    let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
    let mut scratch = AstarScratch::new();
    let mut counters = AstarCounters::default();
    let mut dyn_cands = 0u64;
    let mut dyn_dist = 0u64;

    let w = Nm::from_um(200);
    let w_neck = Nm::from_um(120);
    let mut tracks = vec![
        // Main path P1 -> (12,10) -> P2
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(4.0, 10.0),
            Point::mm(12.0, 10.0),
            w,
        ),
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(12.0, 10.0),
            Point::mm(20.0, 10.0),
            w,
        ),
        // 2-segment unanchored dangling spur from (12,10) -> (12,6) -> (15,6)
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(12.0, 10.0),
            Point::mm(12.0, 6.0),
            w,
        ),
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(12.0, 6.0),
            Point::mm(15.0, 6.0),
            w,
        ),
        // Anchored PlaneTrunk stub (12,10) -> (12,14) inside trunk_fp
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(12.0, 10.0),
            Point::mm(12.0, 14.0),
            w,
        ),
        // Neckdown stub (4,10) -> (4,8) with narrower width (must not be pruned)
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(4.0, 10.0),
            Point::mm(4.0, 8.0),
            w_neck,
        ),
    ];
    let mut track_ids = insert_tracks_into_grid(&board, &mut grid, &tracks);
    let mut vias = Vec::new();
    let mut via_ids = Vec::new();

    let routable = [0u8, 1u8];
    let power_mask = [false, false];
    let cfg = PostOptConfig {
        enable_via_minimization: false,
        enable_trace_spreading: false,
        ..default_opt_cfg(&routable, &power_mask)
    };
    let mut ctx = PostOptContext {
        static_idx: &static_idx,
        pour_penalties: &pp,
        rails: &rails,
        dyn_idx: &mut grid,
        scratch: &mut scratch,
        cfg: &cfg,
        counters: &mut counters,
        dyn_candidates: &mut dyn_cands,
        dyn_dist_calls: &mut dyn_dist,
        observer: None,
    };
    let mut bundle = NetRouteBundle {
        net: n1,
        tracks: &mut tracks,
        track_ids: &mut track_ids,
        vias: &mut vias,
        via_ids: &mut via_ids,
        trunks: &trunks,
    };
    let stats = optimize_net(&mut ctx, &mut bundle).unwrap();

    assert_eq!(stats.spurs_pruned, 2);
    // Remaining: P1->(12,10), (12,10)->P2, (12,10)->(12,14) trunk stub, (4,10)->(4,8) neckdown.
    assert_eq!(tracks.len(), 4);
    assert_eq!(grid.live_track_count(), 4);
    assert!(
        tracks
            .iter()
            .any(|t| t.end == Point::mm(12.0, 14.0) || t.start == Point::mm(12.0, 14.0))
    );
    assert!(tracks.iter().any(|t| t.width == w_neck));
}

#[test]
fn shortcutting_1seg_2seg_respects_obstacles_and_adr0011_non_regression() {
    // 1. Unobstructed staircase between P1(4,4) and P2(12,12) collapses to a single 45° segment.
    let mut b =
        Board::builder("shortcut_clear", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).rules(test_rules());
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(4.0, 4.0),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(12.0, 12.0),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n1),
    );
    // Foreign zone on TOP covering the direct diagonal (7..9, 7..9) for ADR-0011 test.
    let mut b_pour = b.clone();
    b_pour.add_zone(
        n2,
        LayerId::TOP,
        Polygon::new(vec![
            Point::mm(6.0, 6.0),
            Point::mm(10.0, 6.0),
            Point::mm(10.0, 10.0),
            Point::mm(6.0, 10.0),
        ]),
        Nm::from_um(200),
    );
    let board_clear = b.build();
    let board_pour = b_pour.build();

    let w = Nm::from_um(200);
    let staircase = vec![
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(4.0, 4.0),
            Point::mm(4.0, 12.0),
            w,
        ),
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(4.0, 12.0),
            Point::mm(8.0, 12.0),
            w,
        ),
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(8.0, 12.0),
            Point::mm(8.0, 14.0),
            w,
        ),
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(8.0, 14.0),
            Point::mm(12.0, 14.0),
            w,
        ),
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(12.0, 14.0),
            Point::mm(12.0, 12.0),
            w,
        ),
    ];

    // Case A: Clear board -> collapses to 1 exact 45° segment (4,4)->(12,12).
    {
        let static_idx = StaticIndex::build(&board_clear, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board_clear, &static_idx, 0.40, Nm::from_um(375));
        let rails = EscapeRails::build(&board_clear);
        let mut grid =
            CoarseBinGrid::with_default_bin_size(board_clear.outline, board_clear.layers.len());
        let mut tracks = staircase.clone();
        let mut track_ids = insert_tracks_into_grid(&board_clear, &mut grid, &tracks);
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
            ..default_opt_cfg(&routable, &power_mask)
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
        assert!(stats.shortcuts_accepted >= 1);
        assert_eq!(tracks.len(), 1);
        assert_eq!(tracks[0].start, Point::mm(4.0, 4.0));
        assert_eq!(tracks[0].end, Point::mm(12.0, 12.0));
    }

    // Case B: Penalized pour zone blocks direct diagonal -> must NOT cut through pour;
    // still simplifies the outer detour (8,12)->(8,14)->(12,14)->(12,12) to (8,12)->(12,12)
    // and merges (4,12)->(8,12)->(12,12) into (4,12)->(12,12)!
    {
        let static_idx = StaticIndex::build(&board_pour, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board_pour, &static_idx, 0.40, Nm::from_um(375));
        assert!(pp.is_pour_cross_active());
        let rails = EscapeRails::build(&board_pour);
        let mut grid =
            CoarseBinGrid::with_default_bin_size(board_pour.outline, board_pour.layers.len());
        let mut tracks = staircase;
        let mut track_ids = insert_tracks_into_grid(&board_pour, &mut grid, &tracks);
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
            ..default_opt_cfg(&routable, &power_mask)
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
        assert!(stats.shortcuts_accepted >= 1);
        // Total pour penalty across resulting tracks must remain 0, and wirelength must
        // strictly decrease from the original 20.0 mm staircase.
        let total_pour: u64 = tracks
            .iter()
            .map(|t| pp.pour_cross_penalty_nm(t.segment(), 0, n1))
            .sum();
        let total_wl: f64 = tracks.iter().map(|t| t.length_nm()).sum();
        assert_eq!(total_pour, 0);
        assert!(total_wl < 20_000_000.0);
        assert!(tracks.len() < 5);
    }
}

#[test]
fn via_minimization_dangling_coaxial_tht_and_pair_promotion_direct_and_astar() {
    let mut b = Board::builder("via_min", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).rules(test_rules());
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(3.0, 10.0),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(25.0, 10.0),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n1),
    );
    b.add_tht_pad(
        "THT1",
        Point::mm(25.0, 15.0),
        Nm::from_um(1000),
        Nm::from_um(500),
        Some(n1),
    );
    // Foreign obstacle pad at (14, 10) on TOP to test 500-pop A* fallback during promotion!
    b.add_smd_circle_pad(
        "OBS",
        Point::mm(14.0, 10.0),
        Nm::from_um(1200),
        LayerId::TOP,
        Some(n2),
    );
    let board = b.build();

    let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);
    let rails = EscapeRails::build(&board);
    let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
    let mut scratch = AstarScratch::new();
    let mut counters = AstarCounters::default();
    let (mut dc, mut dd) = (0, 0);

    let w = Nm::from_um(200);
    // Route:
    // P1(3,10) --TOP--> (8,10) [via_a] --BOT--> (20,10) [via_b] --TOP--> P2(25,10)
    // Plus:
    // - Duplicate coaxial via at (8,10)
    // - Dangling via at (5,5) touched on 0 layers
    // - Redundant via on THT1 at (25,15)
    let mut tracks = vec![
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(3.0, 10.0),
            Point::mm(8.0, 10.0),
            w,
        ),
        make_track(
            n1,
            LayerId::BOTTOM,
            Point::mm(8.0, 10.0),
            Point::mm(20.0, 10.0),
            w,
        ),
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(20.0, 10.0),
            Point::mm(25.0, 10.0),
            w,
        ),
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(25.0, 10.0),
            Point::mm(25.0, 15.0),
            w,
        ),
    ];
    let mut vias = vec![
        make_through_via(&board, n1, Point::mm(8.0, 10.0)),
        make_through_via(&board, n1, Point::mm(8.0, 10.0)), // duplicate coaxial
        make_through_via(&board, n1, Point::mm(20.0, 10.0)),
        make_through_via(&board, n1, Point::mm(5.0, 5.0)), // dangling
        make_through_via(&board, n1, Point::mm(25.0, 15.0)), // redundant on THT pad
    ];
    let mut track_ids = insert_tracks_into_grid(&board, &mut grid, &tracks);
    let mut via_ids = insert_vias_into_grid(&board, &mut grid, &vias);

    let routable = [0u8, 1u8];
    let power_mask = [false, false];
    let cfg = PostOptConfig {
        enable_via_minimization: true,
        enable_trace_spreading: false,
        ..default_opt_cfg(&routable, &power_mask)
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

    // Expect: 3 dangling/coaxial/THT vias removed AND via pair (8,10)-(20,10) promoted via
    // 500-pop single-layer A* detouring around OBS(14,10) on TOP!
    assert_eq!(stats.dangling_vias_removed, 3);
    assert_eq!(stats.via_pairs_promoted, 1);
    assert!(vias.is_empty());
    assert_eq!(grid.live_via_count(), 0);
    assert!(tracks.iter().all(|t| t.layer == LayerId::TOP));

    let drc = check_drc(
        &board,
        &pcb_core::RoutingSolution {
            tracks,
            vias,
            zones: Vec::new(),
        },
    );
    assert!(drc.is_clean(), "expected 0 DRC, got {:?}", drc.violations);
    assert_eq!(drc.metrics.routed_nets, drc.metrics.total_nets);
}

#[test]
fn trace_spreading_centers_z_bend_and_45deg_and_respects_threshold_and_pour() {
    // 1. SlideGeometry unit checks for H, V, and 45° diagonal with H/V/perp-45° neighbors.
    let g_h = SlideGeometry::new(
        Point::mm(2.0, 2.0),
        Point::mm(2.0, 5.0),
        Point::mm(10.0, 5.0),
        Point::mm(10.0, 10.0),
        400_000,
    )
    .unwrap();
    let (a1, b1) = g_h.shifted_points(200_000);
    assert_eq!(a1, Point::nm(2_000_000, 5_200_000));
    assert_eq!(b1, Point::nm(10_000_000, 5_200_000));
    assert_eq!(g_h.shift_magnitude_nm(200_000), 200_000);

    let g_v = SlideGeometry::new(
        Point::mm(2.0, 2.0),
        Point::mm(5.0, 2.0),
        Point::mm(5.0, 10.0),
        Point::mm(10.0, 10.0),
        400_000,
    )
    .unwrap();
    let (av, bv) = g_v.shifted_points(-150_000);
    assert_eq!(av, Point::nm(4_850_000, 2_000_000));
    assert_eq!(bv, Point::nm(4_850_000, 10_000_000));

    // 45° diagonal A(5,5)->B(10,10) with H neighbor P(2,5)->A(5,5) and V neighbor B(10,10)->Q(10,14).
    let g_d = SlideGeometry::new(
        Point::mm(2.0, 5.0),
        Point::mm(5.0, 5.0),
        Point::mm(10.0, 10.0),
        Point::mm(10.0, 14.0),
        400_000,
    )
    .unwrap();
    let (ad, bd) = g_d.shifted_points(100_000);
    assert!(is_octilinear(Point::mm(2.0, 5.0), ad));
    assert!(is_octilinear(ad, bd));
    assert!(is_octilinear(bd, Point::mm(10.0, 14.0)));
    assert_eq!(
        g_d.shift_magnitude_nm(100_000),
        (100_000.0 * SQRT_2).round() as i64
    );

    // 2. End-to-end corridor centering: Z-bend horizontal segment at y = 5.0mm sits right
    //    next to a foreign dynamic track at y = 4.6mm (exact 200um clearance on bottom,
    //    wide open on top -> should slide UP toward +cap/2, strictly increasing clearance!).
    let mut b = Board::builder("spread", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).rules(test_rules());
    let n1 = b.add_net("N1");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(4.0, 2.0),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(16.0, 10.0),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n1),
    );
    // Unconnected obstacle pads forming a corridor [4.9mm, 6.2mm] around the horizontal
    // segment at y = 5.0mm, and blocking any diagonal shortcut across the Z-bend:
    // - OBS1 at (10, 4.1) (radius 0.5mm -> min legal trace y = 4.9mm)
    // - OBS2 at (10, 7.0) (radius 0.5mm -> max legal trace y = 6.2mm)
    // - OBS3 at (6, 8.0) and OBS4 at (14, 2.5) to prevent Stage 1 from collapsing the Z-bend.
    b.add_smd_circle_pad(
        "OBS1",
        Point::mm(10.0, 4.1),
        Nm::from_mm(1.0),
        LayerId::TOP,
        None,
    );
    b.add_smd_circle_pad(
        "OBS2",
        Point::mm(10.0, 7.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        None,
    );
    b.add_smd_circle_pad(
        "OBS3",
        Point::mm(6.0, 8.0),
        Nm::from_mm(1.6),
        LayerId::TOP,
        None,
    );
    b.add_smd_circle_pad(
        "OBS4",
        Point::mm(14.0, 2.5),
        Nm::from_mm(1.6),
        LayerId::TOP,
        None,
    );
    let board = b.build();

    let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);
    let rails = EscapeRails::build(&board);
    let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, board.layers.len());
    let mut scratch = AstarScratch::new();
    let mut counters = AstarCounters::default();
    let (mut dc, mut dd) = (0, 0);

    let w = Nm::from_um(200);
    let mut tracks = vec![
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(4.0, 2.0),
            Point::mm(4.0, 5.0),
            w,
        ),
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(4.0, 5.0),
            Point::mm(16.0, 5.0),
            w,
        ),
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(16.0, 5.0),
            Point::mm(16.0, 10.0),
            w,
        ),
    ];
    let mut track_ids = insert_tracks_into_grid(&board, &mut grid, &tracks);
    let mut vias = Vec::new();
    let mut via_ids = Vec::new();

    let routable = [0u8, 1u8];
    let power_mask = [false, false];
    let cfg = PostOptConfig {
        enable_via_minimization: false,
        enable_trace_spreading: true,
        ..default_opt_cfg(&routable, &power_mask)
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
    assert!(stats.spread_moves >= 1);

    // Horizontal segment should have moved upward from y = 5.0mm (more headroom from OBS).
    let horiz = tracks
        .iter()
        .find(|t| t.start.y == t.end.y)
        .expect("horizontal segment");
    assert!(
        horiz.start.y.0 > Nm::from_mm(5.1).0,
        "expected trace to spread upward > 5.1mm, got {}nm",
        horiz.start.y.0
    );
    let drc = check_drc(
        &board,
        &pcb_core::RoutingSolution {
            tracks,
            vias,
            zones: Vec::new(),
        },
    );
    assert!(drc.is_clean(), "expected 0 DRC, got {:?}", drc.violations);
}

#[test]
fn canonicalize_solution_normalizes_newly_routed_and_preserves_verbatim() {
    let n1 = NetId(1);
    let w = Nm::from_um(200);
    let mut newly = vec![
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(10.0, 5.0),
            Point::mm(2.0, 5.0),
            w,
        ),
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(2.0, 5.0),
            Point::mm(10.0, 5.0),
            w,
        ), // dup after norm
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(3.0, 3.0),
            Point::mm(3.0, 3.0),
            w,
        ), // zero-len
    ];
    // Verbatim track with start > end must NOT be flipped!
    let verbatim = vec![make_track(
        NetId(2),
        LayerId::TOP,
        Point::mm(9.0, 7.0),
        Point::mm(4.0, 6.0),
        w,
    )];
    let mut vias = vec![
        Via {
            net: n1,
            position: Point::mm(5.0, 5.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        Via {
            net: n1,
            position: Point::mm(5.0, 5.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
    ];

    let tracks = canonicalize_solution_with_verbatim(&mut newly, &verbatim, &mut vias);
    assert_eq!(tracks.len(), 2);
    assert_eq!(tracks[0].start, Point::mm(2.0, 5.0));
    assert_eq!(tracks[0].end, Point::mm(10.0, 5.0));
    assert_eq!(tracks[1].start, Point::mm(9.0, 7.0));
    assert_eq!(tracks[1].end, Point::mm(4.0, 6.0));
    assert_eq!(vias.len(), 1);
}

#[test]
fn evaluate_chain_cost_accounts_for_bias_power_bends_and_pour() {
    let mut b = Board::builder("cost_eval", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
        .custom_layers(vec![
            Layer::new(LayerId(0), "F.Cu"),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
        ])
        .rules(test_rules());
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
    b.add_zone(
        n2,
        LayerId(0),
        Polygon::new(vec![
            Point::mm(2.0, 2.0),
            Point::mm(8.0, 2.0),
            Point::mm(8.0, 8.0),
            Point::mm(2.0, 8.0),
        ]),
        Nm::from_um(200),
    );
    let board = b.build();
    let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let pp = PourPenalties::new(&board, &static_idx, 0.40, Nm::ZERO);

    let routable = [0u8, 1u8];
    let power_mask = [false, true];
    let cfg = default_opt_cfg(&routable, &power_mask);

    // Layer 0 (even rank -> prefer horiz): 2mm vertical + bend + 2mm horizontal inside pour.
    let pts = [
        Point::mm(4.0, 4.0),
        Point::mm(4.0, 6.0),
        Point::mm(6.0, 6.0),
    ];
    let c0 = evaluate_chain_cost_nm(&cfg, &pp, &pts, 0, n1);
    // Expected: 2mm*(1 + 0.15 + 0.40) + 0.05mm bend + 2mm*(1 + 0.40)
    // = 3_100_000 + 50_000 + 2_800_000 = 5_950_000 nm
    assert_eq!(c0, 5_950_000);

    // Layer 1 (Power, odd rank -> prefer vert): 2mm vertical (power +2x) + bend + 2mm horiz (bias +0.15x + power +2x).
    let c1 = evaluate_chain_cost_nm(&cfg, &pp, &pts, 1, n1);
    // 2mm*(1 + 2.0) + 0.05mm + 2mm*(1 + 0.15 + 2.0) = 6_000_000 + 50_000 + 6_300_000 = 12_350_000
    assert_eq!(c1, 12_350_000);
    assert_eq!(
        evaluate_chain_cost_nm(&cfg, &pp, &[Point::mm(1.0, 1.0)], 0, n1),
        0
    );

    // Case-3 axis override: flipping layer 0 to vertical-preferred (false) swaps which 2mm leg
    // pays the +0.15 layer_bias_factor (vertical 0%, horizontal +0.15x -> same total here, so test
    // a single vertical segment directly).
    use super::via_min::evaluate_chain_cost_nm_with_axis;
    let v_pts = [Point::mm(4.0, 4.0), Point::mm(4.0, 6.0)];
    let c0_default = evaluate_chain_cost_nm_with_axis(&cfg, &pp, None, &v_pts, 0, n1);
    let c0_case3_vert =
        evaluate_chain_cost_nm_with_axis(&cfg, &pp, Some(&[false, true]), &v_pts, 0, n1);
    assert_eq!(c0_default, 3_100_000); // 2mm*(1 + 0.15 + 0.40)
    assert_eq!(c0_case3_vert, 2_800_000); // 2mm*(1 + 0.40)
}

#[test]
fn optimize_net_respects_cooperative_cancellation_across_stages_and_via_pairs() {
    use pcb_core::{RouteError, RouteEvent, RouteObserver};
    use std::cell::Cell;
    use std::ops::ControlFlow;

    struct CountdownObserver {
        remaining: Cell<usize>,
    }

    impl RouteObserver for CountdownObserver {
        fn on_event(&mut self, _event: RouteEvent) -> ControlFlow<()> {
            ControlFlow::Continue(())
        }
        fn wants_events(&self) -> bool {
            false
        }
        fn is_cancelled(&self) -> bool {
            let r = self.remaining.get();
            if r == 0 {
                true
            } else {
                self.remaining.set(r - 1);
                false
            }
        }
    }

    let mut b = Board::builder("cancel_post_opt", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
        .layers(2)
        .rules(test_rules());
    let n1 = b.add_net("N1");
    b.add_smd_rect_pad(
        "P1",
        Point::mm(2.0, 10.0),
        Nm::from_um(500),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_rect_pad(
        "P2",
        Point::mm(22.0, 10.0),
        Nm::from_um(500),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n1),
    );
    let board = b.build();

    let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);
    let rails = EscapeRails::build(&board);
    let routable = [0u8, 1u8];
    let power_mask = [false, false];
    let cfg = default_opt_cfg(&routable, &power_mask);
    let w = board.effective_trace_width(n1);

    // Build a net with a via pair so Stage 2 (via minimization) runs.
    let run_with_countdown = |remaining: usize| -> Result<PostOptStats, RouteError> {
        let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 2);
        let mut tracks = vec![
            Track {
                net: n1,
                layer: LayerId::TOP,
                start: Point::mm(2.0, 10.0),
                end: Point::mm(6.0, 10.0),
                width: w,
            },
            Track {
                net: n1,
                layer: LayerId::BOTTOM,
                start: Point::mm(6.0, 10.0),
                end: Point::mm(16.0, 10.0),
                width: w,
            },
            Track {
                net: n1,
                layer: LayerId::TOP,
                start: Point::mm(16.0, 10.0),
                end: Point::mm(22.0, 10.0),
                width: w,
            },
        ];
        let mut track_ids: Vec<_> = tracks
            .iter()
            .map(|t| {
                let li = resolve_layer_index(&board, t.layer).unwrap();
                grid.insert_track(t.segment(), t.width, li, n1)
            })
            .collect();
        let mut vias = vec![
            Via::standard(
                n1,
                Point::mm(6.0, 10.0),
                Nm::from_um(600),
                Nm::from_um(300),
                LayerId::TOP,
                LayerId::BOTTOM,
            ),
            Via::standard(
                n1,
                Point::mm(16.0, 10.0),
                Nm::from_um(600),
                Nm::from_um(300),
                LayerId::TOP,
                LayerId::BOTTOM,
            ),
        ];
        let mut via_ids: Vec<_> = vias
            .iter()
            .map(|v| grid.insert_via(v.position, v.diameter, v.drill, 0, 1, n1))
            .collect();

        let obs = CountdownObserver {
            remaining: Cell::new(remaining),
        };
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let (mut dc, mut dd) = (0u64, 0u64);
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
            observer: Some(&obs),
        };
        let mut bundle = NetRouteBundle {
            net: n1,
            tracks: &mut tracks,
            track_ids: &mut track_ids,
            vias: &mut vias,
            via_ids: &mut via_ids,
            trunks: &[],
        };
        optimize_net(&mut ctx, &mut bundle)
    };

    // Immediate cancellation at entry.
    assert!(matches!(run_with_countdown(0), Err(RouteError::Cancelled)));
    // Cancellation right before Stage 2 / inside via minimization.
    assert!(matches!(run_with_countdown(2), Err(RouteError::Cancelled)));
    // Cancellation inside via-pair loop.
    assert!(matches!(run_with_countdown(4), Err(RouteError::Cancelled)));
    // Uncancelled run succeeds and promotes the via pair.
    let stats = run_with_countdown(1_000).unwrap();
    assert_eq!(stats.via_pairs_promoted, 1);

    // Direct cancellation inside via-pair promotion A* fallback: block the direct F.Cu
    // segment with a foreign pad so `find_promoted_bridge_on_layer` enters A*, and cancel on
    // the 3rd `is_cancelled()` poll (inside `run_hybrid_c2_astar_with_trunks_observed`).
    let mut b_blk = Board::builder("cancel_via_min_astar", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
        .layers(2)
        .rules(test_rules());
    let nb1 = b_blk.add_net("NB1");
    b_blk.add_smd_circle_pad(
        "BLK",
        Point::mm(15.0, 10.0),
        Nm::from_mm(1.5),
        LayerId::TOP,
        None,
    );
    let board_blk = b_blk.build();
    let si_blk = StaticIndex::build(&board_blk, &RouteSeed::default()).unwrap();
    let pp_blk = PourPenalties::new(&board_blk, &si_blk, 0.0, Nm::ZERO);
    let rails_blk = EscapeRails::build(&board_blk);
    let mut grid_blk = CoarseBinGrid::with_default_bin_size(board_blk.outline, 2);
    let mut scratch_blk = AstarScratch::new();
    let mut counters_blk = AstarCounters::default();
    let (mut dc_blk, mut dd_blk) = (0u64, 0u64);
    let obs_astar = CountdownObserver {
        remaining: Cell::new(2),
    };
    let mut ctx_blk = PostOptContext {
        static_idx: &si_blk,
        pour_penalties: &pp_blk,
        rails: &rails_blk,
        dyn_idx: &mut grid_blk,
        scratch: &mut scratch_blk,
        cfg: &cfg,
        counters: &mut counters_blk,
        dyn_candidates: &mut dc_blk,
        dyn_dist_calls: &mut dd_blk,
        observer: Some(&obs_astar),
    };
    let res_cancel = super::via_min::find_promoted_bridge_on_layer(
        &mut ctx_blk,
        nb1,
        board_blk.effective_trace_width(nb1),
        Point::mm(10.0, 10.0),
        Point::mm(20.0, 10.0),
        0,
    );
    assert!(
        matches!(res_cancel, Err(RouteError::Cancelled)),
        "expected Err(RouteError::Cancelled) from via_min A* fallback, got {res_cancel:?}"
    );
}
