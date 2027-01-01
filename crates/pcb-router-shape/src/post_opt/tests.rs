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

#[test]
fn via_min_rejects_pour_penalty_increasing_promotion_and_allows_neutral_or_improving() {
    // 2-layer board with a full-board GND ZoneOutline on F.Cu (layer 0) and no zone on B.Cu
    // (layer 1), so F.Cu is penalized (`pour_cross_penalty > 0`) and B.Cu is unpenalized (`0`).
    let mut b = Board::builder("via_min_pour_guard", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
        .layers(2)
        .rules(test_rules());
    let gnd = b.add_net("GND");
    let n1 = b.add_net("N1");
    b.add_zone(
        gnd,
        LayerId::TOP,
        Polygon::new(vec![
            Point::mm(0.5, 0.5),
            Point::mm(29.5, 0.5),
            Point::mm(29.5, 19.5),
            Point::mm(0.5, 19.5),
        ]),
        Nm::from_um(200),
    );
    b.add_smd_circle_pad(
        "P1",
        Point::mm(3.0, 10.0),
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
    b.add_smd_circle_pad(
        "P3",
        Point::mm(3.0, 15.0),
        Nm::from_um(500),
        LayerId::BOTTOM,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "P4",
        Point::mm(20.0, 15.0),
        Nm::from_um(500),
        LayerId::BOTTOM,
        Some(n1),
    );
    let board = b.build();

    let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let pp = PourPenalties::new(&board, &static_idx, 0.40, Nm::from_um(375));
    let rails = EscapeRails::build(&board);
    let routable = [0u8, 1u8];
    let power_mask = [false, false];
    let cfg = PostOptConfig {
        enable_via_minimization: true,
        enable_trace_spreading: false,
        ..default_opt_cfg(&routable, &power_mask)
    };
    let w = board.effective_trace_width(n1);

    // Case A: B.Cu (unpenalized) bridge promoted onto F.Cu (penalized).
    // Bridge is 4.0 mm (< 11.25 mm break-even so total cost would be cheaper without guard),
    // but `new_pour_pen > old_pour_pen` (1.6 mm > 0) MUST reject promotion.
    {
        let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 2);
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
        ];
        let mut vias = vec![
            make_through_via(&board, n1, Point::mm(8.0, 10.0)),
            make_through_via(&board, n1, Point::mm(12.0, 10.0)),
        ];
        let mut track_ids = insert_tracks_into_grid(&board, &mut grid, &tracks);
        let mut via_ids = insert_vias_into_grid(&board, &mut grid, &vias);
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
            track_ids: &mut track_ids,
            vias: &mut vias,
            via_ids: &mut via_ids,
            trunks: &[],
        };
        let stats = optimize_net(&mut ctx, &mut bundle).unwrap();
        assert_eq!(
            stats.via_pairs_promoted, 0,
            "promotion onto penalized F.Cu pour layer must be rejected"
        );
        assert_eq!(vias.len(), 2);
    }

    // Case B: F.Cu (penalized) bridge promoted off onto B.Cu (unpenalized).
    // `new_pour_pen == 0 <= old_pour_pen` -> improving promotion MUST be accepted.
    {
        let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 2);
        let mut tracks = vec![
            make_track(
                n1,
                LayerId::BOTTOM,
                Point::mm(3.0, 15.0),
                Point::mm(8.0, 15.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(8.0, 15.0),
                Point::mm(12.0, 15.0),
                w,
            ),
            make_track(
                n1,
                LayerId::BOTTOM,
                Point::mm(12.0, 15.0),
                Point::mm(20.0, 15.0),
                w,
            ),
        ];
        let mut vias = vec![
            make_through_via(&board, n1, Point::mm(8.0, 15.0)),
            make_through_via(&board, n1, Point::mm(12.0, 15.0)),
        ];
        let mut track_ids = insert_tracks_into_grid(&board, &mut grid, &tracks);
        let mut via_ids = insert_vias_into_grid(&board, &mut grid, &vias);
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
            track_ids: &mut track_ids,
            vias: &mut vias,
            via_ids: &mut via_ids,
            trunks: &[],
        };
        let stats = optimize_net(&mut ctx, &mut bundle).unwrap();
        assert_eq!(
            stats.via_pairs_promoted, 1,
            "promotion off penalized F.Cu onto unpenalized B.Cu must be accepted"
        );
        assert!(vias.is_empty());
        assert!(tracks.iter().all(|t| t.layer == LayerId::BOTTOM));
    }

    // Case C: Neutral pour penalty (0 <= 0 when pour penalties disabled) -> MUST be accepted.
    {
        let pp_zero = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);
        let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 2);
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
        ];
        let mut vias = vec![
            make_through_via(&board, n1, Point::mm(8.0, 10.0)),
            make_through_via(&board, n1, Point::mm(12.0, 10.0)),
        ];
        let mut track_ids = insert_tracks_into_grid(&board, &mut grid, &tracks);
        let mut via_ids = insert_vias_into_grid(&board, &mut grid, &vias);
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let (mut dc, mut dd) = (0, 0);
        let mut ctx = PostOptContext {
            static_idx: &static_idx,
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
            track_ids: &mut track_ids,
            vias: &mut vias,
            via_ids: &mut via_ids,
            trunks: &[],
        };
        let stats = optimize_net(&mut ctx, &mut bundle).unwrap();
        assert_eq!(
            stats.via_pairs_promoted, 1,
            "neutral pour-penalty promotion (0 <= 0) must be accepted"
        );
        assert!(vias.is_empty());
        assert!(tracks.iter().all(|t| t.layer == LayerId::TOP));
    }
}

#[test]
fn crosstalk_relief_slides_outward_ubend_and_skips_poured_nets() {
    // Two non-poured signal nets N1 and N2:
    // N1 forms an upward U-bend: (4,2) -> (4,6) -> (14,6) -> (14,2) (horizontal segment at y=6mm, 10mm long).
    // N2 runs parallel right below it at y=5.6mm (centerline dist 0.4mm, width 0.2mm -> edge gap 0.2mm = 1.0 * clearance).
    // General corridor centering would reject sliding N1 upward (y > 6mm) because a U-bend increases wirelength.
    // Targeted crosstalk-relief mode MUST allow bounded outward slide to reach target_gap = 0.4mm (y = 5.8 + 0.4 = 6.2mm? No: 5.6 + 0.2 + 0.4 = 6.2mm).
    let mut b = Board::builder("xtalk_ubend", Rect::from_mm(0.0, 0.0, 24.0, 14.0))
        .layers(2)
        .rules(test_rules());
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
    b.add_smd_circle_pad(
        "P1A",
        Point::mm(4.0, 2.0),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "P1B",
        Point::mm(14.0, 2.0),
        Nm::from_um(500),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "P2A",
        Point::mm(5.0, 5.6),
        Nm::from_um(300),
        LayerId::TOP,
        Some(n2),
    );
    b.add_smd_circle_pad(
        "P2B",
        Point::mm(13.0, 5.6),
        Nm::from_um(300),
        LayerId::TOP,
        Some(n2),
    );
    let board = b.build();

    let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let pp = PourPenalties::new(&board, &static_idx, 0.0, Nm::ZERO);
    let rails = EscapeRails::build(&board);
    let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 2);
    let mut scratch = AstarScratch::new();
    let mut counters = AstarCounters::default();
    let (mut dc, mut dd) = (0, 0);

    let w = Nm::from_um(200);
    let mut n1_tracks = vec![
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(4.0, 2.0),
            Point::mm(4.0, 6.0),
            w,
        ),
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(4.0, 6.0),
            Point::mm(14.0, 6.0),
            w,
        ),
        make_track(
            n1,
            LayerId::TOP,
            Point::mm(14.0, 6.0),
            Point::mm(14.0, 2.0),
            w,
        ),
    ];
    let n2_tracks = vec![make_track(
        n2,
        LayerId::TOP,
        Point::mm(5.0, 5.6),
        Point::mm(13.0, 5.6),
        w,
    )];
    let mut n1_tids = insert_tracks_into_grid(&board, &mut grid, &n1_tracks);
    let _n2_tids = insert_tracks_into_grid(&board, &mut grid, &n2_tracks);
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
        tracks: &mut n1_tracks,
        track_ids: &mut n1_tids,
        vias: &mut vias,
        via_ids: &mut via_ids,
        trunks: &[],
    };
    let stats = optimize_net_spread_pass(&mut ctx, &mut bundle).unwrap();
    assert!(
        stats.spread_moves >= 1,
        "outward U-bend crosstalk slide must be accepted"
    );

    let horiz = n1_tracks
        .iter()
        .find(|t| t.start.y == t.end.y)
        .expect("horizontal U-bend bridge");
    assert!(
        horiz.start.y.0 >= Nm::from_mm(6.15).0 && horiz.start.y.0 <= Nm::from_mm(6.21).0,
        "expected N1 U-bend to slide upward to target_gap (~6.20mm), got {}nm",
        horiz.start.y.0
    );

    let mut all_tracks = n1_tracks.clone();
    all_tracks.extend(n2_tracks.clone());
    let drc = check_drc(
        &board,
        &pcb_core::RoutingSolution {
            tracks: all_tracks,
            vias: Vec::new(),
            zones: Vec::new(),
        },
    );
    assert!(drc.is_clean(), "expected 0 DRC, got {:?}", drc.violations);
    assert_eq!(
        drc.metrics.close_parallel_run_mm, 0.0,
        "close_parallel_run_mm must drop to 0.0mm"
    );

    // Now verify that when N2 is a poured net (has a ZoneOutline), N1's U-bend does NOT slide
    // outward (zero wirelength regression preserved for poured-net adjacency).
    let mut b_poured = Board::builder("xtalk_poured", Rect::from_mm(0.0, 0.0, 24.0, 14.0))
        .layers(2)
        .rules(test_rules());
    let pn1 = b_poured.add_net("N1");
    let pn2 = b_poured.add_net("N2");
    b_poured.add_smd_circle_pad(
        "P1A",
        Point::mm(4.0, 2.0),
        Nm::from_um(500),
        LayerId::TOP,
        Some(pn1),
    );
    b_poured.add_smd_circle_pad(
        "P1B",
        Point::mm(14.0, 2.0),
        Nm::from_um(500),
        LayerId::TOP,
        Some(pn1),
    );
    b_poured.add_smd_circle_pad(
        "P2A",
        Point::mm(5.0, 5.6),
        Nm::from_um(300),
        LayerId::TOP,
        Some(pn2),
    );
    b_poured.add_smd_circle_pad(
        "P2B",
        Point::mm(13.0, 5.6),
        Nm::from_um(300),
        LayerId::TOP,
        Some(pn2),
    );
    b_poured.add_zone(
        pn2,
        LayerId::BOTTOM,
        Polygon::new(vec![
            Point::mm(1.0, 1.0),
            Point::mm(23.0, 1.0),
            Point::mm(23.0, 13.0),
            Point::mm(1.0, 13.0),
        ]),
        Nm::from_um(200),
    );
    let board_poured = b_poured.build();
    let si_p = StaticIndex::build(&board_poured, &RouteSeed::default()).unwrap();
    let pp_p = PourPenalties::new(&board_poured, &si_p, 0.0, Nm::ZERO);
    let rails_p = EscapeRails::build(&board_poured);
    let mut grid_p = CoarseBinGrid::with_default_bin_size(board_poured.outline, 2);
    let mut pn1_tracks = vec![
        make_track(
            pn1,
            LayerId::TOP,
            Point::mm(4.0, 2.0),
            Point::mm(4.0, 6.0),
            w,
        ),
        make_track(
            pn1,
            LayerId::TOP,
            Point::mm(4.0, 6.0),
            Point::mm(14.0, 6.0),
            w,
        ),
        make_track(
            pn1,
            LayerId::TOP,
            Point::mm(14.0, 6.0),
            Point::mm(14.0, 2.0),
            w,
        ),
    ];
    let pn2_tracks = vec![make_track(
        pn2,
        LayerId::TOP,
        Point::mm(5.0, 5.6),
        Point::mm(13.0, 5.6),
        w,
    )];
    let mut pn1_tids = insert_tracks_into_grid(&board_poured, &mut grid_p, &pn1_tracks);
    let _pn2_tids = insert_tracks_into_grid(&board_poured, &mut grid_p, &pn2_tracks);
    let mut vias_p = Vec::new();
    let mut via_ids_p = Vec::new();
    let mut ctx_p = PostOptContext {
        static_idx: &si_p,
        pour_penalties: &pp_p,
        rails: &rails_p,
        dyn_idx: &mut grid_p,
        scratch: &mut scratch,
        cfg: &cfg,
        counters: &mut counters,
        dyn_candidates: &mut dc,
        dyn_dist_calls: &mut dd,
        observer: None,
    };
    let mut bundle_p = NetRouteBundle {
        net: pn1,
        tracks: &mut pn1_tracks,
        track_ids: &mut pn1_tids,
        vias: &mut vias_p,
        via_ids: &mut via_ids_p,
        trunks: &[],
    };
    let stats_p = optimize_net_spread_pass(&mut ctx_p, &mut bundle_p).unwrap();
    assert_eq!(
        stats_p.spread_moves, 0,
        "poured foreign net must not trigger outward U-bend crosstalk slide"
    );
}

#[test]
fn crosstalk_relief_inserts_anchored_octilinear_local_jogs_hv_45deg_stub_collapse_and_pour_guard() {
    let w = Nm::from_um(200);
    let routable = [0u8, 1u8];
    let power_mask = [false, false];
    let cfg = PostOptConfig {
        enable_via_minimization: false,
        enable_trace_spreading: true,
        ..default_opt_cfg(&routable, &power_mask)
    };

    // Case 1: Anchored horizontal segment (pad-to-pad) with full-span parallel foreign track
    // (overlap reaches both endpoints -> zero-length end stubs collapse cleanly).
    {
        let mut b = Board::builder("jog_horiz", Rect::from_mm(0.0, 0.0, 24.0, 14.0))
            .layers(2)
            .rules(test_rules());
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        b.add_smd_circle_pad(
            "P1A",
            Point::mm(4.0, 6.0),
            Nm::from_um(300),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P1B",
            Point::mm(14.0, 6.0),
            Nm::from_um(300),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2A",
            Point::mm(4.0, 5.55),
            Nm::from_um(300),
            LayerId::TOP,
            Some(n2),
        );
        b.add_smd_circle_pad(
            "P2B",
            Point::mm(14.0, 5.55),
            Nm::from_um(300),
            LayerId::TOP,
            Some(n2),
        );
        let board = b.build();

        let si = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &si, 0.0, Nm::ZERO);
        let rails = EscapeRails::build(&board);
        let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 2);
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let (mut dc, mut dd) = (0, 0);

        let mut n1_tracks = vec![make_track(
            n1,
            LayerId::TOP,
            Point::mm(4.0, 6.0),
            Point::mm(14.0, 6.0),
            w,
        )];
        let n2_tracks = vec![make_track(
            n2,
            LayerId::TOP,
            Point::mm(4.0, 5.55),
            Point::mm(14.0, 5.55),
            w,
        )];
        let old_len = n1_tracks[0].length_nm();
        let mut n1_tids = insert_tracks_into_grid(&board, &mut grid, &n1_tracks);
        let _n2_tids = insert_tracks_into_grid(&board, &mut grid, &n2_tracks);
        let mut vias = Vec::new();
        let mut via_ids = Vec::new();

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
            tracks: &mut n1_tracks,
            track_ids: &mut n1_tids,
            vias: &mut vias,
            via_ids: &mut via_ids,
            trunks: &[],
        };
        let stats = optimize_net_spread_pass(&mut ctx, &mut bundle).unwrap();
        assert_eq!(stats.spread_moves, 1);
        // Full-span overlap collapses both end stubs -> exactly 3 segments (45° up, horiz plateau, 45° down).
        assert_eq!(
            n1_tracks.len(),
            3,
            "zero-length end stubs must collapse cleanly, got {:?}",
            n1_tracks
        );
        // Plateau y must be clamped to target_gap (~6.15mm), not overshooting to 6.40mm.
        let plateau = n1_tracks
            .iter()
            .find(|t| t.start.y == t.end.y)
            .expect("jogged horizontal plateau");
        assert!(
            plateau.start.y.0 >= Nm::from_mm(6.14).0 && plateau.start.y.0 <= Nm::from_mm(6.16).0,
            "plateau must stop at target_gap (~6.15mm), got {}nm",
            plateau.start.y.0
        );
        assert!(vias.is_empty());
        assert!(n1_tracks.iter().all(|t| is_octilinear(t.start, t.end)));
        let new_len: f64 = n1_tracks.iter().map(Track::length_nm).sum();
        assert!(
            new_len - old_len <= 2.0 * 400_000.0 * (SQRT_2 - 1.0) + 10.0,
            "wirelength delta {} exceeded bound",
            new_len - old_len
        );

        let mut all_tracks = n1_tracks.clone();
        all_tracks.extend(n2_tracks);
        let drc = check_drc(
            &board,
            &pcb_core::RoutingSolution {
                tracks: all_tracks,
                vias: Vec::new(),
                zones: Vec::new(),
            },
        );
        assert!(drc.is_clean(), "expected 0 DRC, got {:?}", drc.violations);
        assert_eq!(drc.metrics.close_parallel_run_mm, 0.0);
    }

    // Case 2: Anchored 45° diagonal segment (pad-to-pad) with partial parallel overlap in the
    // middle (non-zero end stubs + H/V chamfers).
    {
        let mut b = Board::builder("jog_45deg", Rect::from_mm(0.0, 0.0, 24.0, 24.0))
            .layers(2)
            .rules(test_rules());
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        b.add_smd_circle_pad(
            "P1A",
            Point::mm(4.0, 4.0),
            Nm::from_um(300),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P1B",
            Point::mm(14.0, 14.0),
            Nm::from_um(300),
            LayerId::TOP,
            Some(n1),
        );
        // Parallel 45° track offset by (+0.65mm, 0) -> perpendicular distance = 0.65/sqrt(2) = 0.460mm
        // -> pad clearance = 0.460 - 0.10 - 0.15 = 0.210mm >= 0.200mm (DRC clean),
        // -> track edge gap = 0.460 - 0.200 = 0.260mm < 0.400mm over 5*sqrt(2) = 7.07mm overlap.
        b.add_smd_circle_pad(
            "P2A",
            Point::mm(6.65, 6.0),
            Nm::from_um(300),
            LayerId::TOP,
            Some(n2),
        );
        b.add_smd_circle_pad(
            "P2B",
            Point::mm(11.65, 11.0),
            Nm::from_um(300),
            LayerId::TOP,
            Some(n2),
        );
        let board = b.build();

        let si = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &si, 0.0, Nm::ZERO);
        let rails = EscapeRails::build(&board);
        let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 2);
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let (mut dc, mut dd) = (0, 0);

        let mut n1_tracks = vec![make_track(
            n1,
            LayerId::TOP,
            Point::mm(4.0, 4.0),
            Point::mm(14.0, 14.0),
            w,
        )];
        let n2_tracks = vec![make_track(
            n2,
            LayerId::TOP,
            Point::mm(6.65, 6.0),
            Point::mm(11.65, 11.0),
            w,
        )];
        let mut n1_tids = insert_tracks_into_grid(&board, &mut grid, &n1_tracks);
        let _n2_tids = insert_tracks_into_grid(&board, &mut grid, &n2_tracks);
        let mut vias = Vec::new();
        let mut via_ids = Vec::new();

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
            tracks: &mut n1_tracks,
            track_ids: &mut n1_tids,
            vias: &mut vias,
            via_ids: &mut via_ids,
            trunks: &[],
        };
        let stats = optimize_net_spread_pass(&mut ctx, &mut bundle).unwrap();
        assert_eq!(stats.spread_moves, 1);
        assert_eq!(
            n1_tracks.len(),
            5,
            "mid-span 45° jog should emit 2 stubs + 2 H/V chamfers + 1 plateau, got {:?}",
            n1_tracks
        );
        // 45° plateau must clamp to target_gap (~140um shift, k ~ 99um -> chamfer <= 220um), not overshoot.
        let diag_plateau = n1_tracks
            .iter()
            .find(|t| t.start.x != t.end.x && t.start.y != t.end.y && t.start.x != t.start.y)
            .expect("shifted 45° plateau");
        let perp_shift_nm =
            ((diag_plateau.start.y.0 - diag_plateau.start.x.0).abs() as f64) / SQRT_2;
        assert!(
            (120_000.0..=160_000.0).contains(&perp_shift_nm),
            "45° jog plateau shift must clamp to target_gap (~140um), got {perp_shift_nm}nm"
        );
        assert!(vias.is_empty());
        assert!(n1_tracks.iter().all(|t| is_octilinear(t.start, t.end)));

        let mut all_tracks = n1_tracks.clone();
        all_tracks.extend(n2_tracks);
        let drc = check_drc(
            &board,
            &pcb_core::RoutingSolution {
                tracks: all_tracks,
                vias: Vec::new(),
                zones: Vec::new(),
            },
        );
        assert!(drc.is_clean(), "expected 0 DRC, got {:?}", drc.violations);
        assert_eq!(drc.metrics.close_parallel_run_mm, 0.0);
    }

    // Case 3: Pour-penalty non-regression rejects a local jog that would enter a penalized pour zone.
    {
        let mut b = Board::builder("jog_pour_guard", Rect::from_mm(0.0, 0.0, 24.0, 14.0))
            .layers(2)
            .rules(test_rules());
        let gnd = b.add_net("GND");
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        b.add_smd_circle_pad(
            "P1A",
            Point::mm(4.0, 6.0),
            Nm::from_um(300),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P1B",
            Point::mm(14.0, 6.0),
            Nm::from_um(300),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2A",
            Point::mm(4.0, 5.55),
            Nm::from_um(300),
            LayerId::TOP,
            Some(n2),
        );
        b.add_smd_circle_pad(
            "P2B",
            Point::mm(14.0, 5.55),
            Nm::from_um(300),
            LayerId::TOP,
            Some(n2),
        );
        // Penalized GND pour zone starting just above N1 (y >= 6.05mm), so jogging upward incurs pour penalty.
        b.add_zone(
            gnd,
            LayerId::TOP,
            Polygon::new(vec![
                Point::mm(2.0, 6.05),
                Point::mm(20.0, 6.05),
                Point::mm(20.0, 12.0),
                Point::mm(2.0, 12.0),
            ]),
            Nm::from_um(200),
        );
        let board = b.build();

        let si = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &si, 0.40, Nm::ZERO);
        let rails = EscapeRails::build(&board);
        let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 2);
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let (mut dc, mut dd) = (0, 0);

        let mut n1_tracks = vec![make_track(
            n1,
            LayerId::TOP,
            Point::mm(4.0, 6.0),
            Point::mm(14.0, 6.0),
            w,
        )];
        let n2_tracks = vec![make_track(
            n2,
            LayerId::TOP,
            Point::mm(4.0, 5.55),
            Point::mm(14.0, 5.55),
            w,
        )];
        let mut n1_tids = insert_tracks_into_grid(&board, &mut grid, &n1_tracks);
        let _n2_tids = insert_tracks_into_grid(&board, &mut grid, &n2_tracks);
        let mut vias = Vec::new();
        let mut via_ids = Vec::new();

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
            tracks: &mut n1_tracks,
            track_ids: &mut n1_tids,
            vias: &mut vias,
            via_ids: &mut via_ids,
            trunks: &[],
        };
        let stats = optimize_net_spread_pass(&mut ctx, &mut bundle).unwrap();
        assert_eq!(
            stats.spread_moves, 0,
            "local jog that increases pour penalty must be rejected"
        );
        assert_eq!(n1_tracks.len(), 1);
    }
}

#[test]
fn crosstalk_helpers_cover_parallel_cos_octilinear_frame_and_jog_geometry() {
    use super::spread::{build_octilinear_jog_points, is_parallel_cos, octilinear_frame};

    // 1. is_parallel_cos
    assert!(is_parallel_cos((1.0, 0.0), (1.0, 0.0)));
    assert!(is_parallel_cos((1.0, 0.0), (-1.0, 0.0)));
    assert!(is_parallel_cos((0.0, 1.0), (0.0, -1.0)));
    assert!(!is_parallel_cos((1.0, 0.0), (0.0, 1.0)));
    let inv_s2 = 1.0 / SQRT_2;
    assert!(is_parallel_cos((inv_s2, inv_s2), (inv_s2, inv_s2)));
    assert!(is_parallel_cos((inv_s2, inv_s2), (-inv_s2, -inv_s2)));
    assert!(!is_parallel_cos((inv_s2, inv_s2), (-inv_s2, inv_s2)));
    assert!(!is_parallel_cos((1.0, 0.0), (inv_s2, inv_s2)));

    // 2. octilinear_frame
    assert!(octilinear_frame(Point::mm(1.0, 1.0), Point::mm(1.0, 1.0)).is_none());
    assert!(octilinear_frame(Point::mm(0.0, 0.0), Point::mm(3.0, 1.0)).is_none());
    let fh = octilinear_frame(Point::mm(0.0, 0.0), Point::mm(4.0, 0.0)).unwrap();
    assert_eq!(fh.u, (1.0, 0.0));
    assert_eq!(fh.n, (0.0, 1.0));
    assert!((fh.len_nm - 4_000_000.0).abs() < 1.0);
    let fv = octilinear_frame(Point::mm(0.0, 4.0), Point::mm(0.0, 0.0)).unwrap();
    assert_eq!(fv.u, (0.0, -1.0));
    assert_eq!(fv.n, (1.0, 0.0));
    let fd = octilinear_frame(Point::mm(0.0, 0.0), Point::mm(4.0, 4.0)).unwrap();
    assert!((fd.u.0 - inv_s2).abs() < 1e-9 && (fd.u.1 - inv_s2).abs() < 1e-9);
    assert!((fd.n.0 + inv_s2).abs() < 1e-9 && (fd.n.1 - inv_s2).abs() < 1e-9);
    assert!((fd.len_nm - 4_000_000.0 * SQRT_2).abs() < 1.0);

    // 3. build_octilinear_jog_points boundaries & exact coordinates
    assert!(
        build_octilinear_jog_points(Point::mm(0.0, 0.0), Point::mm(4.0, 0.0), 1, 0, 0.0, 4e6)
            .is_none()
    );
    assert!(
        build_octilinear_jog_points(
            Point::mm(0.0, 0.0),
            Point::mm(0.0, 0.0),
            1,
            100_000,
            0.0,
            4e6
        )
        .is_none()
    );
    assert!(
        build_octilinear_jog_points(
            Point::mm(0.0, 0.0),
            Point::mm(3.0, 1.0),
            1,
            100_000,
            0.0,
            4e6
        )
        .is_none()
    );

    // Horizontal +x, mid-span, away_sign = -1, k = 200_000
    let (ph, sh) = build_octilinear_jog_points(
        Point::mm(0.0, 5.0),
        Point::mm(10.0, 5.0),
        -1,
        200_000,
        2_000_000.0,
        8_000_000.0,
    )
    .unwrap();
    assert_eq!(sh, 200_000.0);
    assert_eq!(ph[0], Point::mm(0.0, 5.0));
    assert_eq!(ph[1], Point::mm(1.8, 5.0));
    assert_eq!(ph[2], Point::mm(2.0, 4.8));
    assert_eq!(ph[3], Point::mm(8.0, 4.8));
    assert_eq!(ph[4], Point::mm(8.2, 5.0));
    assert_eq!(ph[5], Point::mm(10.0, 5.0));
    assert!(
        ph.windows(2)
            .all(|w| w[0] == w[1] || is_octilinear(w[0], w[1]))
    );
    // Horizontal 2*k == seg_len (ok) vs 2*k > seg_len (None)
    assert!(
        build_octilinear_jog_points(
            Point::mm(0.0, 0.0),
            Point::mm(1.0, 0.0),
            1,
            500_000,
            0.0,
            1_000_000.0
        )
        .is_some()
    );
    assert!(
        build_octilinear_jog_points(
            Point::mm(0.0, 0.0),
            Point::mm(1.0, 0.0),
            1,
            500_001,
            0.0,
            1_000_000.0
        )
        .is_none()
    );

    // Horizontal clamp tests: upper clamp `seg_len - 2*k` and lower clamp `p0 + 2*k`.
    let (ph_hi, _) = build_octilinear_jog_points(
        Point::mm(0.0, 5.0),
        Point::mm(10.0, 5.0),
        1,
        200_000,
        9_900_000.0,
        10_000_000.0,
    )
    .unwrap();
    assert_eq!(ph_hi[1], Point::mm(9.6, 5.0));
    assert_eq!(ph_hi[2], Point::mm(9.8, 5.2));
    assert_eq!(ph_hi[3], Point::mm(9.8, 5.2));
    assert_eq!(ph_hi[4], Point::mm(10.0, 5.0));
    let (ph_lo, _) = build_octilinear_jog_points(
        Point::mm(0.0, 5.0),
        Point::mm(10.0, 5.0),
        1,
        200_000,
        0.0,
        0.0,
    )
    .unwrap();
    assert_eq!(ph_lo[1], Point::mm(0.0, 5.0));
    assert_eq!(ph_lo[2], Point::mm(0.2, 5.2));
    assert_eq!(ph_lo[3], Point::mm(0.2, 5.2));
    assert_eq!(ph_lo[4], Point::mm(0.4, 5.0));

    // Vertical -y, mid-span, away_sign = -1, k = 200_000
    let (pv, sv) = build_octilinear_jog_points(
        Point::mm(5.0, 10.0),
        Point::mm(5.0, 0.0),
        -1,
        200_000,
        2_000_000.0,
        8_000_000.0,
    )
    .unwrap();
    assert_eq!(sv, 200_000.0);
    assert_eq!(pv[0], Point::mm(5.0, 10.0));
    assert_eq!(pv[1], Point::mm(5.0, 8.2));
    assert_eq!(pv[2], Point::mm(4.8, 8.0));
    assert_eq!(pv[3], Point::mm(4.8, 2.0));
    assert_eq!(pv[4], Point::mm(5.0, 1.8));
    assert_eq!(pv[5], Point::mm(5.0, 0.0));
    assert!(
        pv.windows(2)
            .all(|w| w[0] == w[1] || is_octilinear(w[0], w[1]))
    );
    assert!(
        build_octilinear_jog_points(
            Point::mm(5.0, 1.0),
            Point::mm(5.0, 0.0),
            1,
            500_000,
            0.0,
            1_000_000.0
        )
        .is_some()
    );
    assert!(
        build_octilinear_jog_points(
            Point::mm(5.0, 1.0),
            Point::mm(5.0, 0.0),
            1,
            500_001,
            0.0,
            1_000_000.0
        )
        .is_none()
    );

    // Vertical clamp tests: upper clamp `seg_len - 2*k` and lower clamp `p0 + 2*k`.
    let (pv_hi, _) = build_octilinear_jog_points(
        Point::mm(5.0, 0.0),
        Point::mm(5.0, 10.0),
        1,
        200_000,
        9_900_000.0,
        10_000_000.0,
    )
    .unwrap();
    assert_eq!(pv_hi[1], Point::mm(5.0, 9.6));
    assert_eq!(pv_hi[2], Point::mm(5.2, 9.8));
    assert_eq!(pv_hi[3], Point::mm(5.2, 9.8));
    assert_eq!(pv_hi[4], Point::mm(5.0, 10.0));
    let (pv_lo, _) = build_octilinear_jog_points(
        Point::mm(5.0, 0.0),
        Point::mm(5.0, 10.0),
        1,
        200_000,
        0.0,
        0.0,
    )
    .unwrap();
    assert_eq!(pv_lo[1], Point::mm(5.0, 0.0));
    assert_eq!(pv_lo[2], Point::mm(5.2, 0.2));
    assert_eq!(pv_lo[3], Point::mm(5.2, 0.2));
    assert_eq!(pv_lo[4], Point::mm(5.0, 0.4));

    // 45° diagonal (+x, +y), away_sign = +1, k = 200_000
    let (pd, sd) = build_octilinear_jog_points(
        Point::mm(0.0, 0.0),
        Point::mm(10.0, 10.0),
        1,
        200_000,
        2_000_000.0 * SQRT_2,
        8_000_000.0 * SQRT_2,
    )
    .unwrap();
    assert!((sd - 200_000.0 * SQRT_2).abs() < 1e-6);
    assert_eq!(pd[0], Point::mm(0.0, 0.0));
    assert_eq!(pd[1], Point::mm(1.8, 1.8));
    assert_eq!(pd[2], Point::mm(1.8, 2.2));
    assert_eq!(pd[3], Point::mm(7.8, 8.2));
    assert_eq!(pd[4], Point::mm(8.2, 8.2));
    assert_eq!(pd[5], Point::mm(10.0, 10.0));
    assert!(
        pd.windows(2)
            .all(|w| w[0] == w[1] || is_octilinear(w[0], w[1]))
    );
    assert!(
        build_octilinear_jog_points(
            Point::mm(0.0, 0.0),
            Point::mm(1.0, 1.0),
            1,
            500_000,
            0.0,
            1_000_000.0 * SQRT_2
        )
        .is_some()
    );
    // 45° clamp tests: upper clamp `m_len - 2*k` and lower clamp `m0 + 2*k`.
    let (pd_hi, _) = build_octilinear_jog_points(
        Point::mm(0.0, 0.0),
        Point::mm(10.0, 10.0),
        1,
        200_000,
        9_900_000.0 * SQRT_2,
        10_000_000.0 * SQRT_2,
    )
    .unwrap();
    assert_eq!(pd_hi[1], Point::mm(9.6, 9.6));
    assert_eq!(pd_hi[2], Point::mm(9.6, 10.0));
    assert_eq!(pd_hi[3], Point::mm(9.6, 10.0));
    assert_eq!(pd_hi[4], Point::mm(10.0, 10.0));
    let (pd_lo, _) = build_octilinear_jog_points(
        Point::mm(0.0, 0.0),
        Point::mm(10.0, 10.0),
        1,
        200_000,
        0.0,
        0.0,
    )
    .unwrap();
    assert_eq!(pd_lo[1], Point::mm(0.0, 0.0));
    assert_eq!(pd_lo[2], Point::mm(0.0, 0.4));
    assert_eq!(pd_lo[3], Point::mm(0.0, 0.4));
    assert_eq!(pd_lo[4], Point::mm(0.4, 0.4));
}

#[test]
fn find_closest_parallel_offender_filters_roles_overlap_clearance_tiebreaks_and_locked() {
    use super::spread::find_closest_parallel_offender;

    let mut b = Board::builder("offender_probe", Rect::from_mm(0.0, 0.0, 30.0, 20.0))
        .custom_layers(vec![
            Layer::new(LayerId(0), "F.Cu"),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
        ])
        .rules(test_rules());
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
    let n3 = b.add_net("N3");
    let gnd = b.add_net("GND");
    b.add_zone(
        gnd,
        LayerId(1),
        Polygon::new(vec![
            Point::mm(1.0, 1.0),
            Point::mm(29.0, 1.0),
            Point::mm(29.0, 19.0),
            Point::mm(1.0, 19.0),
        ]),
        Nm::from_um(200),
    );
    let board = b.build();

    let w = Nm::from_um(200);
    // Add a locked foreign track on F.Cu at y = 10.45mm (above N1 at y=10.0mm -> gap 0.25mm).
    let seed = RouteSeed {
        locked_tracks: vec![make_track(
            n3,
            LayerId(0),
            Point::mm(4.0, 10.45),
            Point::mm(10.0, 10.45),
            w,
        )],
        ..Default::default()
    };
    let si = StaticIndex::build(&board, &seed).unwrap();
    let pp = PourPenalties::new(&board, &si, 0.0, Nm::ZERO);
    let rails = EscapeRails::build(&board);
    let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 2);
    let mut scratch = AstarScratch::new();
    let mut counters = AstarCounters::default();
    let (mut dc, mut dd) = (0, 0);
    let routable = [0u8];
    let power_mask = [false, true];
    let cfg = default_opt_cfg(&routable, &power_mask);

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

    // Power layer -> None; poured net -> None; segment < 2.0mm -> None.
    assert!(
        find_closest_parallel_offender(
            &mut ctx,
            Point::mm(4.0, 10.0),
            Point::mm(10.0, 10.0),
            w,
            1,
            n1,
        )
        .is_none()
    );
    assert!(
        find_closest_parallel_offender(
            &mut ctx,
            Point::mm(4.0, 10.0),
            Point::mm(10.0, 10.0),
            w,
            0,
            gnd,
        )
        .is_none()
    );
    assert!(
        find_closest_parallel_offender(
            &mut ctx,
            Point::mm(4.0, 10.0),
            Point::mm(5.9, 10.0),
            w,
            0,
            n1,
        )
        .is_none()
    );

    // Locked foreign track above at y=10.45mm -> detected, away_sign == -1, gap = 250_000nm.
    let off_locked = find_closest_parallel_offender(
        &mut ctx,
        Point::mm(4.0, 10.0),
        Point::mm(10.0, 10.0),
        w,
        0,
        n1,
    )
    .expect("locked parallel foreign track must be detected");
    assert_eq!(off_locked.away_sign, -1);
    assert!((off_locked.edge_clearance_nm - 250_000.0).abs() < 1.0);
    assert!((off_locked.t_lo - 0.0).abs() < 1.0);
    assert!((off_locked.t_hi - 6_000_000.0).abs() < 1.0);

    // Exact 2.0mm segment length & overlap boundary -> Some; 1.99mm -> None.
    assert!(
        find_closest_parallel_offender(
            &mut ctx,
            Point::mm(4.0, 10.0),
            Point::mm(6.0, 10.0),
            w,
            0,
            n1,
        )
        .is_some()
    );
    assert!(
        find_closest_parallel_offender(
            &mut ctx,
            Point::mm(8.0, 10.0),
            Point::mm(14.0, 10.0),
            w,
            0,
            n1,
        )
        .is_some()
    );
    assert!(
        find_closest_parallel_offender(
            &mut ctx,
            Point::mm(8.01, 10.0),
            Point::mm(14.0, 10.0),
            w,
            0,
            n1,
        )
        .is_none()
    );

    // Add equal-clearance dynamic track on n2 (n2 < n3) BELOW at y=9.55mm -> tiebreak picks n2 (away_sign == +1).
    let _tid_eq = ctx.dyn_idx.insert_track(
        Segment::new(Point::mm(4.0, 9.55), Point::mm(10.0, 9.55)),
        w,
        0,
        n2,
    );
    let off_tie = find_closest_parallel_offender(
        &mut ctx,
        Point::mm(4.0, 10.0),
        Point::mm(10.0, 10.0),
        w,
        0,
        n1,
    )
    .unwrap();
    assert_eq!(off_tie.away_sign, 1, "tiebreak must prefer lower NetId n2");
    // Closer track on n3 (gap 210um < 250um) must beat n2 regardless of NetId, and inserting
    // a farther n2 or higher-NetId equal-clearance n3 must NOT overwrite a closer/lower-NetId winner.
    let tid_closer = ctx.dyn_idx.insert_track(
        Segment::new(Point::mm(4.0, 10.41), Point::mm(10.0, 10.41)),
        w,
        0,
        n3,
    );
    let off_closer = find_closest_parallel_offender(
        &mut ctx,
        Point::mm(4.0, 10.0),
        Point::mm(10.0, 10.0),
        w,
        0,
        n1,
    )
    .unwrap();
    assert_eq!(off_closer.away_sign, -1, "strictly closer n3 must beat n2");
    ctx.dyn_idx.remove_track(tid_closer);

    // Reverse insertion order: n2 (gap 250um, below) first, then n3 (gap 250um, above) -> n2 must still win.
    let mut grid_rev = CoarseBinGrid::with_default_bin_size(board.outline, 2);
    grid_rev.insert_track(
        Segment::new(Point::mm(4.0, 9.55), Point::mm(10.0, 9.55)),
        w,
        0,
        n2,
    );
    grid_rev.insert_track(
        Segment::new(Point::mm(4.0, 10.45), Point::mm(10.0, 10.45)),
        w,
        0,
        n3,
    );
    grid_rev.insert_track(
        Segment::new(Point::mm(4.0, 10.50), Point::mm(10.0, 10.50)),
        w,
        0,
        n2,
    );
    let si_nolock_rev = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let mut scratch_rev = AstarScratch::new();
    let mut counters_rev = AstarCounters::default();
    let (mut dc_rev, mut dd_rev) = (0, 0);
    let mut ctx_rev = PostOptContext {
        static_idx: &si_nolock_rev,
        pour_penalties: &pp,
        rails: &rails,
        dyn_idx: &mut grid_rev,
        scratch: &mut scratch_rev,
        cfg: &cfg,
        counters: &mut counters_rev,
        dyn_candidates: &mut dc_rev,
        dyn_dist_calls: &mut dd_rev,
        observer: None,
    };
    let off_rev = find_closest_parallel_offender(
        &mut ctx_rev,
        Point::mm(4.0, 10.0),
        Point::mm(10.0, 10.0),
        w,
        0,
        n1,
    )
    .unwrap();
    assert_eq!(
        off_rev.away_sign, 1,
        "higher NetId n3 must not overwrite equal-clearance n2"
    );

    // 45° diagonal offender projection checks both u.0 and u.1 components and non-parallel 45° filtering.
    let tid_diag = ctx.dyn_idx.insert_track(
        Segment::new(Point::mm(4.65, 4.0), Point::mm(8.65, 8.0)),
        w,
        0,
        n2,
    );
    let off_diag = find_closest_parallel_offender(
        &mut ctx,
        Point::mm(2.0, 2.0),
        Point::mm(12.0, 12.0),
        w,
        0,
        n1,
    )
    .expect("parallel 45° foreign track must be detected");
    assert_eq!(off_diag.away_sign, 1);
    assert!((off_diag.t_lo - 2_325_000.0 * SQRT_2).abs() < 2_000.0);
    assert!((off_diag.t_hi - 6_325_000.0 * SQRT_2).abs() < 2_000.0);
    ctx.dyn_idx.remove_track(tid_diag);

    // Non-parallel (perp + 45°), collinear (signed_dist==0), short (<2mm), and >= target_gap are ignored.
    let mut grid2 = CoarseBinGrid::with_default_bin_size(board.outline, 2);
    grid2.insert_track(
        Segment::new(Point::mm(6.0, 8.0), Point::mm(6.0, 12.0)),
        w,
        0,
        n2,
    ); // perp
    grid2.insert_track(
        Segment::new(Point::mm(4.0, 9.55), Point::mm(8.0, 13.55)),
        w,
        0,
        n2,
    ); // 45° non-parallel to horizontal
    grid2.insert_track(
        Segment::new(Point::mm(5.5, 9.55), Point::mm(7.0, 9.55)),
        w,
        0,
        n2,
    ); // shifted short overlap: t_lo=1.5mm, t_hi=3.0mm -> t_hi-t_lo=1.5mm < 2.0mm (t_hi+t_lo=4.5mm)
    grid2.insert_track(
        Segment::new(Point::mm(4.0, 10.0), Point::mm(10.0, 10.0)),
        w,
        0,
        n2,
    ); // collinear
    grid2.insert_track(
        Segment::new(Point::mm(4.0, 9.55), Point::mm(5.9, 9.55)),
        w,
        0,
        n2,
    ); // len < 2mm
    grid2.insert_track(
        Segment::new(Point::mm(4.0, 9.40), Point::mm(10.0, 9.40)),
        w,
        0,
        n2,
    ); // gap == 400um == target_gap
    let si_nolock = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
    let mut ctx2 = PostOptContext {
        static_idx: &si_nolock,
        pour_penalties: &pp,
        rails: &rails,
        dyn_idx: &mut grid2,
        scratch: &mut scratch,
        cfg: &cfg,
        counters: &mut counters,
        dyn_candidates: &mut dc,
        dyn_dist_calls: &mut dd,
        observer: None,
    };
    assert!(
        find_closest_parallel_offender(
            &mut ctx2,
            Point::mm(4.0, 10.0),
            Point::mm(10.0, 10.0),
            w,
            0,
            n1,
        )
        .is_none()
    );
    // Vertical N1 vs 45° foreign track exercises vy normalization.
    assert!(
        find_closest_parallel_offender(
            &mut ctx2,
            Point::mm(4.0, 8.0),
            Point::mm(4.0, 14.0),
            w,
            0,
            n1,
        )
        .is_none()
    );
}

#[test]
fn crosstalk_relief_covers_vertical_jog_pinched_corridor_bus_centering_and_diagonal_triplet() {
    let w = Nm::from_um(200);
    let routable = [0u8, 1u8];
    let power_mask = [false, false];
    let cfg = PostOptConfig {
        enable_via_minimization: false,
        enable_trace_spreading: true,
        ..default_opt_cfg(&routable, &power_mask)
    };

    // 1. Pinched corridor: 6.5mm parallel horizontal run with an obstacle pad pinching the middle
    //    (x=10.0mm) so full-span jog is blocked, triggering sub-interval half-jog fallback.
    {
        let mut b = Board::builder("pinched_jog", Rect::from_mm(0.0, 0.0, 24.0, 16.0))
            .layers(2)
            .rules(test_rules());
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        b.add_smd_circle_pad(
            "P1A",
            Point::mm(4.0, 8.0),
            Nm::from_um(300),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P1B",
            Point::mm(16.0, 8.0),
            Nm::from_um(300),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2A",
            Point::mm(6.0, 7.58),
            Nm::from_um(200),
            LayerId::TOP,
            Some(n2),
        );
        b.add_smd_circle_pad(
            "P2B",
            Point::mm(14.0, 7.58),
            Nm::from_um(200),
            LayerId::TOP,
            Some(n2),
        );
        // Obstacle pad right above N1 at x=8.5mm (blocks full span and left half, leaves right half open).
        b.add_smd_circle_pad(
            "PINCH",
            Point::mm(8.5, 8.81),
            Nm::from_mm(1.0),
            LayerId::TOP,
            None,
        );
        let board = b.build();

        let si = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &si, 0.0, Nm::ZERO);
        let rails = EscapeRails::build(&board);
        let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 2);
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let (mut dc, mut dd) = (0, 0);

        let mut n1_tracks = vec![make_track(
            n1,
            LayerId::TOP,
            Point::mm(4.0, 8.0),
            Point::mm(16.0, 8.0),
            w,
        )];
        let n2_tracks = vec![make_track(
            n2,
            LayerId::TOP,
            Point::mm(6.0, 7.58),
            Point::mm(14.0, 7.58),
            w,
        )];
        let mut n1_tids = insert_tracks_into_grid(&board, &mut grid, &n1_tracks);
        let _n2_tids = insert_tracks_into_grid(&board, &mut grid, &n2_tracks);
        let mut vias = Vec::new();
        let mut via_ids = Vec::new();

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
            tracks: &mut n1_tracks,
            track_ids: &mut n1_tids,
            vias: &mut vias,
            via_ids: &mut via_ids,
            trunks: &[],
        };
        let stats = optimize_net_spread_pass(&mut ctx, &mut bundle).unwrap();
        assert_eq!(
            stats.spread_moves, 1,
            "sub-interval half-jog must succeed around middle pinch"
        );
        // Right-half sub-interval starts at t_mid = 6mm -> x = 10.0mm (plateau min_x ~ 10.0mm).
        let plateau = n1_tracks
            .iter()
            .find(|t| t.start.y == t.end.y && t.start.y.0 > Nm::from_mm(8.05).0)
            .expect("right-half jogged plateau");
        let px_lo = plateau.start.x.0.min(plateau.end.x.0);
        assert!(
            px_lo >= Nm::from_mm(9.9).0 && px_lo <= Nm::from_mm(10.3).0,
            "right-half plateau must start near t_mid (x=10.0mm), got {}nm",
            px_lo
        );
        let mut all_tracks = n1_tracks.clone();
        all_tracks.extend(n2_tracks);
        let drc = check_drc(
            &board,
            &pcb_core::RoutingSolution {
                tracks: all_tracks,
                vias: Vec::new(),
                zones: Vec::new(),
            },
        );
        assert!(drc.is_clean(), "expected 0 DRC, got {:?}", drc.violations);
    }

    // 2. Vertical anchored jog + 3-track bus k_best/2 centering fallback:
    //    N1 at x=8.0mm, N2 at x=8.42mm (gap=0.22mm, right -> away_sign=-1), N3 at x=7.48mm (gap=0.32mm, left).
    //    Full jog left to x=7.90mm would hit N3's DRC boundary at x=7.88mm (gap=0.20mm <= 0.22mm),
    //    so k_best/2 fallback centers N1 at ~x=7.95mm (gap ~0.27mm > 0.22mm)!
    {
        let mut b = Board::builder("bus_vert_jog", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
            .layers(2)
            .rules(test_rules());
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        let n3 = b.add_net("N3");
        b.add_smd_circle_pad(
            "P1A",
            Point::mm(8.0, 3.0),
            Nm::from_um(300),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P1B",
            Point::mm(8.0, 15.0),
            Nm::from_um(300),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2A",
            Point::mm(8.42, 4.0),
            Nm::from_um(200),
            LayerId::TOP,
            Some(n2),
        );
        b.add_smd_circle_pad(
            "P2B",
            Point::mm(8.42, 14.0),
            Nm::from_um(200),
            LayerId::TOP,
            Some(n2),
        );
        b.add_smd_circle_pad(
            "P3A",
            Point::mm(7.48, 4.0),
            Nm::from_um(200),
            LayerId::TOP,
            Some(n3),
        );
        b.add_smd_circle_pad(
            "P3B",
            Point::mm(7.48, 14.0),
            Nm::from_um(200),
            LayerId::TOP,
            Some(n3),
        );
        let board = b.build();

        let si = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &si, 0.0, Nm::ZERO);
        let rails = EscapeRails::build(&board);
        let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 2);
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let (mut dc, mut dd) = (0, 0);

        let mut n1_tracks = vec![make_track(
            n1,
            LayerId::TOP,
            Point::mm(8.0, 3.0),
            Point::mm(8.0, 15.0),
            w,
        )];
        let n2_tracks = vec![make_track(
            n2,
            LayerId::TOP,
            Point::mm(8.42, 4.0),
            Point::mm(8.42, 14.0),
            w,
        )];
        let n3_tracks = vec![make_track(
            n3,
            LayerId::TOP,
            Point::mm(7.48, 4.0),
            Point::mm(7.48, 14.0),
            w,
        )];
        let mut n1_tids = insert_tracks_into_grid(&board, &mut grid, &n1_tracks);
        let _n2_tids = insert_tracks_into_grid(&board, &mut grid, &n2_tracks);
        let _n3_tids = insert_tracks_into_grid(&board, &mut grid, &n3_tracks);
        let mut vias = Vec::new();
        let mut via_ids = Vec::new();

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
            tracks: &mut n1_tracks,
            track_ids: &mut n1_tids,
            vias: &mut vias,
            via_ids: &mut via_ids,
            trunks: &[],
        };
        let stats = optimize_net_spread_pass(&mut ctx, &mut bundle).unwrap();
        assert_eq!(
            stats.spread_moves, 1,
            "3-track bus k_best/2 fallback must center vertical jog"
        );
        let mut all_tracks = n1_tracks.clone();
        all_tracks.extend(n2_tracks);
        all_tracks.extend(n3_tracks);
        let drc = check_drc(
            &board,
            &pcb_core::RoutingSolution {
                tracks: all_tracks,
                vias: Vec::new(),
                zones: Vec::new(),
            },
        );
        assert!(drc.is_clean(), "expected 0 DRC, got {:?}", drc.violations);
        assert_eq!(drc.metrics.close_parallel_run_mm, 0.0);
    }

    // 3. Diagonal crosstalk-relief triplet slide (away_sign == -1, foreign track on +n side)
    //    AND 3-track bus d_away/2 fallback on horizontal triplet slide.
    {
        let mut b = Board::builder("diag_triplet_xtalk", Rect::from_mm(0.0, 0.0, 24.0, 24.0))
            .layers(2)
            .rules(test_rules());
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        b.add_smd_circle_pad(
            "P1A",
            Point::mm(3.0, 5.0),
            Nm::from_um(300),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P1B",
            Point::mm(13.0, 17.0),
            Nm::from_um(300),
            LayerId::TOP,
            Some(n1),
        );
        // Foreign 45° track on +n side (top-left of (5,5)->(13,13), offset (-0.65, 0) -> gap=0.26mm).
        b.add_smd_circle_pad(
            "P2A",
            Point::mm(6.35, 7.0),
            Nm::from_um(250),
            LayerId::TOP,
            Some(n2),
        );
        b.add_smd_circle_pad(
            "P2B",
            Point::mm(10.35, 11.0),
            Nm::from_um(250),
            LayerId::TOP,
            Some(n2),
        );
        let board = b.build();

        let si = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &si, 0.0, Nm::ZERO);
        let rails = EscapeRails::build(&board);
        let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 2);
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let (mut dc, mut dd) = (0, 0);

        let mut n1_tracks = vec![
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(3.0, 5.0),
                Point::mm(5.0, 5.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(5.0, 5.0),
                Point::mm(13.0, 13.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(13.0, 13.0),
                Point::mm(13.0, 17.0),
                w,
            ),
        ];
        let n2_tracks = vec![make_track(
            n2,
            LayerId::TOP,
            Point::mm(6.35, 7.0),
            Point::mm(10.35, 11.0),
            w,
        )];
        let mut n1_tids = insert_tracks_into_grid(&board, &mut grid, &n1_tracks);
        let _n2_tids = insert_tracks_into_grid(&board, &mut grid, &n2_tracks);
        let mut vias = Vec::new();
        let mut via_ids = Vec::new();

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
            tracks: &mut n1_tracks,
            track_ids: &mut n1_tids,
            vias: &mut vias,
            via_ids: &mut via_ids,
            trunks: &[],
        };
        let stats = optimize_net_spread_pass(&mut ctx, &mut bundle).unwrap();
        assert_eq!(
            stats.spread_moves, 1,
            "diagonal crosstalk triplet slide must succeed"
        );
        // Verify diagonal triplet clamped to target_gap (~140um shift, not overshooting to 400um).
        let diag = n1_tracks
            .iter()
            .find(|t| t.start.x != t.end.x && t.start.y != t.end.y)
            .expect("diagonal bridge");
        assert!(
            diag.start.x.0 <= Nm::from_mm(5.30).0 && diag.start.x.0 >= Nm::from_mm(5.10).0,
            "diagonal triplet should clamp to target_gap (~5.20mm), got {}nm",
            diag.start.x.0
        );
        let mut all_tracks = n1_tracks.clone();
        all_tracks.extend(n2_tracks);
        let drc = check_drc(
            &board,
            &pcb_core::RoutingSolution {
                tracks: all_tracks,
                vias: Vec::new(),
                zones: Vec::new(),
            },
        );
        assert!(drc.is_clean(), "expected 0 DRC, got {:?}", drc.violations);
        assert_eq!(drc.metrics.close_parallel_run_mm, 0.0);
    }

    // 4. Crosstalk-relief triplet slide: 3-track bus d_away/2 centering fallback,
    //    exact 10um threshold, pour-penalty rejection, and pinched corridor span < 4mm rejection.
    {
        // 4a. 3-track horizontal U-bend bus: N1 at y=6.0mm, N2 at y=5.58mm (gap=0.22mm, below),
        //     N3 at y=6.52mm (gap=0.32mm, above). Full d_away=0.12mm hits N3 (gap=0.20<=0.22),
        //     so d_away/2=0.06mm centers N1 at y=6.06mm (gap=0.26..0.28mm)!
        let mut b = Board::builder("bus_triplet", Rect::from_mm(0.0, 0.0, 24.0, 14.0))
            .layers(2)
            .rules(test_rules());
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        let n3 = b.add_net("N3");
        b.add_smd_circle_pad(
            "P1A",
            Point::mm(4.0, 2.0),
            Nm::from_um(300),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P1B",
            Point::mm(14.0, 2.0),
            Nm::from_um(300),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2A",
            Point::mm(5.0, 5.58),
            Nm::from_um(200),
            LayerId::TOP,
            Some(n2),
        );
        b.add_smd_circle_pad(
            "P2B",
            Point::mm(13.0, 5.58),
            Nm::from_um(200),
            LayerId::TOP,
            Some(n2),
        );
        b.add_smd_circle_pad(
            "P3A",
            Point::mm(5.0, 6.52),
            Nm::from_um(200),
            LayerId::TOP,
            Some(n3),
        );
        b.add_smd_circle_pad(
            "P3B",
            Point::mm(13.0, 6.52),
            Nm::from_um(200),
            LayerId::TOP,
            Some(n3),
        );
        let board = b.build();

        let si = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let pp = PourPenalties::new(&board, &si, 0.0, Nm::ZERO);
        let rails = EscapeRails::build(&board);
        let mut grid = CoarseBinGrid::with_default_bin_size(board.outline, 2);
        let mut scratch = AstarScratch::new();
        let mut counters = AstarCounters::default();
        let (mut dc, mut dd) = (0, 0);

        let mut n1_tracks = vec![
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(4.0, 2.0),
                Point::mm(4.0, 6.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(4.0, 6.0),
                Point::mm(14.0, 6.0),
                w,
            ),
            make_track(
                n1,
                LayerId::TOP,
                Point::mm(14.0, 6.0),
                Point::mm(14.0, 2.0),
                w,
            ),
        ];
        let n2_tracks = vec![make_track(
            n2,
            LayerId::TOP,
            Point::mm(5.0, 5.58),
            Point::mm(13.0, 5.58),
            w,
        )];
        let n3_tracks = vec![make_track(
            n3,
            LayerId::TOP,
            Point::mm(5.0, 6.52),
            Point::mm(13.0, 6.52),
            w,
        )];
        let mut n1_tids = insert_tracks_into_grid(&board, &mut grid, &n1_tracks);
        let _n2_tids = insert_tracks_into_grid(&board, &mut grid, &n2_tracks);
        let _n3_tids = insert_tracks_into_grid(&board, &mut grid, &n3_tracks);
        let mut vias = Vec::new();
        let mut via_ids = Vec::new();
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
            tracks: &mut n1_tracks,
            track_ids: &mut n1_tids,
            vias: &mut vias,
            via_ids: &mut via_ids,
            trunks: &[],
        };
        let stats = optimize_net_spread_pass(&mut ctx, &mut bundle).unwrap();
        assert_eq!(
            stats.spread_moves, 1,
            "3-track bus triplet d_away/2 fallback must center"
        );
        let horiz = n1_tracks.iter().find(|t| t.start.y == t.end.y).unwrap();
        assert!(
            horiz.start.y.0 >= Nm::from_mm(6.04).0 && horiz.start.y.0 <= Nm::from_mm(6.08).0,
            "expected centered y ~6.06mm, got {}nm",
            horiz.start.y.0
        );

        // 4b. Pour-penalty rejection on crosstalk triplet slide: pour starts at y=6.05mm.
        let mut b_p = Board::builder("triplet_pour_rej", Rect::from_mm(0.0, 0.0, 24.0, 14.0))
            .layers(2)
            .rules(test_rules());
        let gnd = b_p.add_net("GND");
        let pn1 = b_p.add_net("N1");
        let pn2 = b_p.add_net("N2");
        b_p.add_smd_circle_pad(
            "P1A",
            Point::mm(4.0, 2.0),
            Nm::from_um(300),
            LayerId::TOP,
            Some(pn1),
        );
        b_p.add_smd_circle_pad(
            "P1B",
            Point::mm(14.0, 2.0),
            Nm::from_um(300),
            LayerId::TOP,
            Some(pn1),
        );
        b_p.add_smd_circle_pad(
            "P2A",
            Point::mm(5.0, 5.58),
            Nm::from_um(200),
            LayerId::TOP,
            Some(pn2),
        );
        b_p.add_smd_circle_pad(
            "P2B",
            Point::mm(13.0, 5.58),
            Nm::from_um(200),
            LayerId::TOP,
            Some(pn2),
        );
        b_p.add_zone(
            gnd,
            LayerId::TOP,
            Polygon::new(vec![
                Point::mm(2.0, 6.05),
                Point::mm(20.0, 6.05),
                Point::mm(20.0, 12.0),
                Point::mm(2.0, 12.0),
            ]),
            Nm::from_um(200),
        );
        let board_p = b_p.build();
        let si_p = StaticIndex::build(&board_p, &RouteSeed::default()).unwrap();
        let pp_p = PourPenalties::new(&board_p, &si_p, 0.40, Nm::ZERO);
        let rails_p = EscapeRails::build(&board_p);
        let mut grid_p = CoarseBinGrid::with_default_bin_size(board_p.outline, 2);
        let mut pn1_tracks = vec![
            make_track(
                pn1,
                LayerId::TOP,
                Point::mm(4.0, 2.0),
                Point::mm(4.0, 6.0),
                w,
            ),
            make_track(
                pn1,
                LayerId::TOP,
                Point::mm(4.0, 6.0),
                Point::mm(14.0, 6.0),
                w,
            ),
            make_track(
                pn1,
                LayerId::TOP,
                Point::mm(14.0, 6.0),
                Point::mm(14.0, 2.0),
                w,
            ),
        ];
        let pn2_tracks = vec![make_track(
            pn2,
            LayerId::TOP,
            Point::mm(5.0, 5.58),
            Point::mm(13.0, 5.58),
            w,
        )];
        let mut pn1_tids = insert_tracks_into_grid(&board_p, &mut grid_p, &pn1_tracks);
        let _pn2_tids = insert_tracks_into_grid(&board_p, &mut grid_p, &pn2_tracks);
        let mut vias_p = Vec::new();
        let mut via_ids_p = Vec::new();
        let mut ctx_p = PostOptContext {
            static_idx: &si_p,
            pour_penalties: &pp_p,
            rails: &rails_p,
            dyn_idx: &mut grid_p,
            scratch: &mut scratch,
            cfg: &cfg,
            counters: &mut counters,
            dyn_candidates: &mut dc,
            dyn_dist_calls: &mut dd,
            observer: None,
        };
        let mut bundle_p = NetRouteBundle {
            net: pn1,
            tracks: &mut pn1_tracks,
            track_ids: &mut pn1_tids,
            vias: &mut vias_p,
            via_ids: &mut via_ids_p,
            trunks: &[],
        };
        let stats_p = optimize_net_spread_pass(&mut ctx_p, &mut bundle_p).unwrap();
        assert_eq!(
            stats_p.spread_moves, 0,
            "pour-increasing crosstalk triplet slide must be rejected"
        );

        // 4c. Pinched corridor with span = 3.5mm (< 4.0mm) must NOT trigger sub-interval fallback,
        //     and shift_cap boundary (9_999nm rejected vs 10_000nm accepted) for local jog.
        let mut b_short = Board::builder("pinch_short", Rect::from_mm(0.0, 0.0, 24.0, 16.0))
            .layers(2)
            .rules(test_rules());
        let sn1 = b_short.add_net("N1");
        let sn2 = b_short.add_net("N2");
        b_short.add_smd_circle_pad(
            "P1A",
            Point::mm(4.0, 8.0),
            Nm::from_um(200),
            LayerId::TOP,
            Some(sn1),
        );
        b_short.add_smd_circle_pad(
            "P1B",
            Point::mm(16.0, 8.0),
            Nm::from_um(200),
            LayerId::TOP,
            Some(sn1),
        );
        b_short.add_smd_circle_pad(
            "P2A",
            Point::mm(6.0, 7.58),
            Nm::from_um(200),
            LayerId::TOP,
            Some(sn2),
        );
        b_short.add_smd_circle_pad(
            "P2B",
            Point::mm(9.5, 7.58),
            Nm::from_um(200),
            LayerId::TOP,
            Some(sn2),
        );
        b_short.add_smd_circle_pad(
            "PINCH",
            Point::mm(6.8, 8.81),
            Nm::from_mm(1.0),
            LayerId::TOP,
            None,
        );
        let board_s = b_short.build();
        let si_s = StaticIndex::build(&board_s, &RouteSeed::default()).unwrap();
        let pp_s = PourPenalties::new(&board_s, &si_s, 0.0, Nm::ZERO);
        let rails_s = EscapeRails::build(&board_s);
        let mut grid_s = CoarseBinGrid::with_default_bin_size(board_s.outline, 2);
        let mut sn1_tracks = vec![make_track(
            sn1,
            LayerId::TOP,
            Point::mm(4.0, 8.0),
            Point::mm(16.0, 8.0),
            w,
        )];
        let sn2_tracks = vec![make_track(
            sn2,
            LayerId::TOP,
            Point::mm(6.0, 7.58),
            Point::mm(9.5, 7.58),
            w,
        )];
        let mut sn1_tids = insert_tracks_into_grid(&board_s, &mut grid_s, &sn1_tracks);
        let _sn2_tids = insert_tracks_into_grid(&board_s, &mut grid_s, &sn2_tracks);
        let mut vias_s = Vec::new();
        let mut via_ids_s = Vec::new();
        let mut ctx_s = PostOptContext {
            static_idx: &si_s,
            pour_penalties: &pp_s,
            rails: &rails_s,
            dyn_idx: &mut grid_s,
            scratch: &mut scratch,
            cfg: &cfg,
            counters: &mut counters,
            dyn_candidates: &mut dc,
            dyn_dist_calls: &mut dd,
            observer: None,
        };
        let mut bundle_s = NetRouteBundle {
            net: sn1,
            tracks: &mut sn1_tracks,
            track_ids: &mut sn1_tids,
            vias: &mut vias_s,
            via_ids: &mut via_ids_s,
            trunks: &[],
        };
        let stats_s = optimize_net_spread_pass(&mut ctx_s, &mut bundle_s).unwrap();
        assert_eq!(
            stats_s.spread_moves, 0,
            "span < 4.0mm pinched corridor must not sub-interval jog"
        );

        // 4d. Exact 10um threshold (accepted) vs 9_999nm (rejected) on BOTH local jog and triplet slide,
        //     plus asymmetric triplet (k_pos_max != k_neg_max) for away_sign > 0.
        let mut run_gap_case = |y_foreign_nm: i64, is_triplet: bool| -> (u64, i64, usize) {
            let mut bt = Board::builder("thresh_case", Rect::from_mm(0.0, 0.0, 24.0, 14.0))
                .layers(2)
                .rules(test_rules());
            let tn1 = bt.add_net("N1");
            let tn2 = bt.add_net("N2");
            if is_triplet {
                // Asymmetric vertical legs: P at y=5.95mm (only 50um below y=6.0mm -> k_neg_max=50um,
                // while k_pos_max=400um), so away_sign > 0 must pick k_pos_max!
                bt.add_smd_circle_pad(
                    "P1A",
                    Point::mm(4.0, 5.95),
                    Nm::from_um(200),
                    LayerId::TOP,
                    Some(tn1),
                );
                bt.add_smd_circle_pad(
                    "P1B",
                    Point::mm(14.0, 5.95),
                    Nm::from_um(200),
                    LayerId::TOP,
                    Some(tn1),
                );
            } else {
                bt.add_smd_circle_pad(
                    "P1A",
                    Point::mm(4.0, 6.0),
                    Nm::from_um(200),
                    LayerId::TOP,
                    Some(tn1),
                );
                bt.add_smd_circle_pad(
                    "P1B",
                    Point::mm(14.0, 6.0),
                    Nm::from_um(200),
                    LayerId::TOP,
                    Some(tn1),
                );
            }
            bt.add_smd_circle_pad(
                "P2A",
                Point::nm(5_000_000, y_foreign_nm),
                Nm::from_um(200),
                LayerId::TOP,
                Some(tn2),
            );
            bt.add_smd_circle_pad(
                "P2B",
                Point::nm(13_000_000, y_foreign_nm),
                Nm::from_um(200),
                LayerId::TOP,
                Some(tn2),
            );
            let bd = bt.build();
            let si_t = StaticIndex::build(&bd, &RouteSeed::default()).unwrap();
            let pp_t = PourPenalties::new(&bd, &si_t, 0.0, Nm::ZERO);
            let rails_t = EscapeRails::build(&bd);
            let mut gr = CoarseBinGrid::with_default_bin_size(bd.outline, 2);
            let mut t1 = if is_triplet {
                vec![
                    make_track(
                        tn1,
                        LayerId::TOP,
                        Point::mm(4.0, 5.95),
                        Point::mm(4.0, 6.0),
                        w,
                    ),
                    make_track(
                        tn1,
                        LayerId::TOP,
                        Point::mm(4.0, 6.0),
                        Point::mm(14.0, 6.0),
                        w,
                    ),
                    make_track(
                        tn1,
                        LayerId::TOP,
                        Point::mm(14.0, 6.0),
                        Point::mm(14.0, 5.95),
                        w,
                    ),
                ]
            } else {
                vec![make_track(
                    tn1,
                    LayerId::TOP,
                    Point::mm(4.0, 6.0),
                    Point::mm(14.0, 6.0),
                    w,
                )]
            };
            let t2 = vec![make_track(
                tn2,
                LayerId::TOP,
                Point::nm(5_000_000, y_foreign_nm),
                Point::nm(13_000_000, y_foreign_nm),
                w,
            )];
            let mut t1_ids = insert_tracks_into_grid(&bd, &mut gr, &t1);
            let _t2_ids = insert_tracks_into_grid(&bd, &mut gr, &t2);
            let mut v = Vec::new();
            let mut vids = Vec::new();
            let mut ctx_t = PostOptContext {
                static_idx: &si_t,
                pour_penalties: &pp_t,
                rails: &rails_t,
                dyn_idx: &mut gr,
                scratch: &mut scratch,
                cfg: &cfg,
                counters: &mut counters,
                dyn_candidates: &mut dc,
                dyn_dist_calls: &mut dd,
                observer: None,
            };
            let mut bdl = NetRouteBundle {
                net: tn1,
                tracks: &mut t1,
                track_ids: &mut t1_ids,
                vias: &mut v,
                via_ids: &mut vids,
                trunks: &[],
            };
            let st = optimize_net_spread_pass(&mut ctx_t, &mut bdl).unwrap();
            let max_y = t1
                .iter()
                .map(|tr| tr.start.y.0.max(tr.end.y.0))
                .max()
                .unwrap_or(0);
            (st.spread_moves, max_y, t1.len())
        };
        // 8-step binary search reaches 10_000nm at max_k=10_039 (ACCEPTED) and 9_999nm at max_k=10_038 (REJECTED).
        assert_eq!(
            run_gap_case(5_410_039, false).0,
            1,
            "exact 10um local jog must be accepted"
        );
        let (tr_moves, _, tr_len) = run_gap_case(5_410_039, true);
        assert_eq!(tr_moves, 1, "exact 10um triplet slide must be accepted");
        assert_eq!(
            tr_len, 3,
            "exact 10um move must be a triplet slide (3 tracks), not local jog fallback"
        );
        assert_eq!(
            run_gap_case(5_410_038, false).0,
            0,
            "9_999nm local jog must be rejected"
        );
        assert_eq!(
            run_gap_case(5_410_038, true).0,
            0,
            "9_999nm triplet slide must be rejected"
        );
        // Asymmetric triplet (k_neg_max=50um, k_pos_max=400um, away_sign=+1, needed=180um): must move > 50um!
        let (asym_moves, asym_y, asym_len) = run_gap_case(5_580_000, true);
        assert_eq!(asym_moves, 1);
        assert_eq!(asym_len, 3);
        assert!(
            asym_y >= 6_150_000,
            "asymmetric triplet away_sign=+1 must use k_pos_max (400um), not k_neg_max (50um), got {asym_y}"
        );

        // 4e. Acute 45° triplet wirelength-bound gate: P=(6,4) -> A=(4,6) -> B=(14,6) -> Q=(12,4).
        //     Sliding +y by k lengthens triplet by (2 + 2*sqrt(2))*k ~= 4.83*k.
        //     With clearance=200um (eff_cap=400um, max delta = 800um), N2 at y=5.60mm (needed=200um):
        //     d_away=200um gives delta=966um > 800um (REJECTED), so d_away/2=100um gives delta=483um <= 800um (ACCEPTED).
        let mut b_acute = Board::builder("acute_triplet", Rect::from_mm(0.0, 0.0, 24.0, 14.0))
            .layers(2)
            .rules(test_rules());
        let an1 = b_acute.add_net("N1");
        let an2 = b_acute.add_net("N2");
        b_acute.add_smd_circle_pad(
            "P1A",
            Point::mm(6.0, 4.0),
            Nm::from_um(200),
            LayerId::TOP,
            Some(an1),
        );
        b_acute.add_smd_circle_pad(
            "P1B",
            Point::mm(12.0, 4.0),
            Nm::from_um(200),
            LayerId::TOP,
            Some(an1),
        );
        b_acute.add_smd_circle_pad(
            "P2A",
            Point::mm(6.0, 5.60),
            Nm::from_um(200),
            LayerId::TOP,
            Some(an2),
        );
        b_acute.add_smd_circle_pad(
            "P2B",
            Point::mm(12.0, 5.60),
            Nm::from_um(200),
            LayerId::TOP,
            Some(an2),
        );
        let bd_acute = b_acute.build();
        let si_a = StaticIndex::build(&bd_acute, &RouteSeed::default()).unwrap();
        let pp_a = PourPenalties::new(&bd_acute, &si_a, 0.0, Nm::ZERO);
        let rails_a = EscapeRails::build(&bd_acute);
        let mut gr_a = CoarseBinGrid::with_default_bin_size(bd_acute.outline, 2);
        let mut a1_tracks = vec![
            make_track(
                an1,
                LayerId::TOP,
                Point::mm(6.0, 4.0),
                Point::mm(4.0, 6.0),
                w,
            ),
            make_track(
                an1,
                LayerId::TOP,
                Point::mm(4.0, 6.0),
                Point::mm(14.0, 6.0),
                w,
            ),
            make_track(
                an1,
                LayerId::TOP,
                Point::mm(14.0, 6.0),
                Point::mm(12.0, 4.0),
                w,
            ),
        ];
        let a2_tracks = vec![make_track(
            an2,
            LayerId::TOP,
            Point::mm(6.0, 5.60),
            Point::mm(12.0, 5.60),
            w,
        )];
        let old_acute_len: u64 = a1_tracks.iter().map(|t| t.length_nm().round() as u64).sum();
        let mut a1_tids = insert_tracks_into_grid(&bd_acute, &mut gr_a, &a1_tracks);
        let _a2_tids = insert_tracks_into_grid(&bd_acute, &mut gr_a, &a2_tracks);
        let mut va = Vec::new();
        let mut va_ids = Vec::new();
        let mut ctx_a = PostOptContext {
            static_idx: &si_a,
            pour_penalties: &pp_a,
            rails: &rails_a,
            dyn_idx: &mut gr_a,
            scratch: &mut scratch,
            cfg: &cfg,
            counters: &mut counters,
            dyn_candidates: &mut dc,
            dyn_dist_calls: &mut dd,
            observer: None,
        };
        let mut bdl_a = NetRouteBundle {
            net: an1,
            tracks: &mut a1_tracks,
            track_ids: &mut a1_tids,
            vias: &mut va,
            via_ids: &mut va_ids,
            trunks: &[],
        };
        let st_a = optimize_net_spread_pass(&mut ctx_a, &mut bdl_a).unwrap();
        assert_eq!(st_a.spread_moves, 1);
        assert_eq!(
            a1_tracks.len(),
            3,
            "acute triplet must accept d_away/2 slide within 2*eff_cap"
        );
        let new_acute_len: u64 = a1_tracks.iter().map(|t| t.length_nm().round() as u64).sum();
        assert!(
            new_acute_len <= old_acute_len + 800_000,
            "acute triplet wirelength delta {} must stay <= 2*eff_cap (800um)",
            new_acute_len - old_acute_len
        );

        // Exact equality boundary: clr=199_990nm -> eff_cap=399_980, max_delta=799_960;
        // y_foreign=5_566_346nm -> needed=166_326 -> d_away=165_677 -> delta == 799_960 == max_delta (ACCEPTED).
        let mut eq_rules = test_rules();
        eq_rules.clearance = Nm(199_990);
        let mut b_eq = Board::builder("acute_eq", Rect::from_mm(0.0, 0.0, 24.0, 14.0))
            .layers(2)
            .rules(eq_rules);
        let en1 = b_eq.add_net("N1");
        let en2 = b_eq.add_net("N2");
        b_eq.add_smd_circle_pad(
            "P1A",
            Point::mm(6.0, 4.0),
            Nm::from_um(200),
            LayerId::TOP,
            Some(en1),
        );
        b_eq.add_smd_circle_pad(
            "P1B",
            Point::mm(12.0, 4.0),
            Nm::from_um(200),
            LayerId::TOP,
            Some(en1),
        );
        b_eq.add_smd_circle_pad(
            "P2A",
            Point::nm(6_000_000, 5_566_346),
            Nm::from_um(200),
            LayerId::TOP,
            Some(en2),
        );
        b_eq.add_smd_circle_pad(
            "P2B",
            Point::nm(12_000_000, 5_566_346),
            Nm::from_um(200),
            LayerId::TOP,
            Some(en2),
        );
        let bd_eq = b_eq.build();
        let si_e = StaticIndex::build(&bd_eq, &RouteSeed::default()).unwrap();
        let pp_e = PourPenalties::new(&bd_eq, &si_e, 0.0, Nm::ZERO);
        let rails_e = EscapeRails::build(&bd_eq);
        let mut gr_e = CoarseBinGrid::with_default_bin_size(bd_eq.outline, 2);
        let mut e1_tracks = vec![
            make_track(
                en1,
                LayerId::TOP,
                Point::mm(6.0, 4.0),
                Point::mm(4.0, 6.0),
                w,
            ),
            make_track(
                en1,
                LayerId::TOP,
                Point::mm(4.0, 6.0),
                Point::mm(14.0, 6.0),
                w,
            ),
            make_track(
                en1,
                LayerId::TOP,
                Point::mm(14.0, 6.0),
                Point::mm(12.0, 4.0),
                w,
            ),
        ];
        let e2_tracks = vec![make_track(
            en2,
            LayerId::TOP,
            Point::nm(6_000_000, 5_566_346),
            Point::nm(12_000_000, 5_566_346),
            w,
        )];
        let mut e1_tids = insert_tracks_into_grid(&bd_eq, &mut gr_e, &e1_tracks);
        let _e2_tids = insert_tracks_into_grid(&bd_eq, &mut gr_e, &e2_tracks);
        let mut ve = Vec::new();
        let mut ve_ids = Vec::new();
        let mut ctx_e = PostOptContext {
            static_idx: &si_e,
            pour_penalties: &pp_e,
            rails: &rails_e,
            dyn_idx: &mut gr_e,
            scratch: &mut scratch,
            cfg: &cfg,
            counters: &mut counters,
            dyn_candidates: &mut dc,
            dyn_dist_calls: &mut dd,
            observer: None,
        };
        let mut bdl_e = NetRouteBundle {
            net: en1,
            tracks: &mut e1_tracks,
            track_ids: &mut e1_tids,
            vias: &mut ve,
            via_ids: &mut ve_ids,
            trunks: &[],
        };
        let st_e = optimize_net_spread_pass(&mut ctx_e, &mut bdl_e).unwrap();
        assert_eq!(st_e.spread_moves, 1);
        let horiz_e = e1_tracks.iter().find(|t| t.start.y == t.end.y).unwrap();
        assert_eq!(
            horiz_e.start.y.0, 6_165_677,
            "exact new_len == max_len boundary must accept full d_away (not fall back to d_away/2)"
        );
    }
}
