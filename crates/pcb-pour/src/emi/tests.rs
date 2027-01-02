use pcb_core::distance::{point_to_board_margin_nm, point_to_segment_distance_nm};
use pcb_core::{Board, Layer, LayerId, LayerRole, Nm, Point, Polygon, Rect, Track, Via};

use super::fence::{
    ClosedLoop, FENCE_SLIDE_STEPS, build_fence_loops, fence_loop_subdivision, fence_slide_deltas,
    normalize_contour_start,
};
use super::return_path::adjacent_reference_layers;
use super::*;
use crate::config::{ReturnPathStitchConfig, SparseStitchFloorConfig, ViaFenceConfig};
use crate::filler::{PourContext, fill_zones};
use crate::geom::{CIRCLE_SIDES, circumscribed_radius};

fn run_emi_stitching(
    board: &Board,
    pour: &PourResult,
    tracks: &[Track],
    vias: &mut Vec<Via>,
    config: &EmiStitchingConfig,
) -> Result<EmiStitchOutcome, PourError> {
    let ctx = PourContext::new(board)?;
    let tagged = run_emi_stitching_tagged(
        board,
        pour,
        tracks,
        vias,
        config,
        &ctx.legality,
        &ctx.via_substrate,
    )?;
    let out = EmiStitchOutcome::from_tagged(&tagged);
    vias.extend(tagged.into_iter().map(|t| t.via));
    Ok(out)
}

fn web_idx_is_safe(
    web_idx: &ForeignPowerZoneIndex<'_>,
    board: &Board,
    cand_net: NetId,
    pos: Point,
    newly_placed: &[Via],
) -> bool {
    let legality = StaticLegalityIndex::new(board);
    let dynamic = DynamicCopperIndex::new(board, &[], newly_placed);
    web_idx.is_safe(board, cand_net, pos, newly_placed, 0, &legality, &dynamic)
}

fn has_same_net_via_or_tht_within(
    board: &Board,
    net_id: NetId,
    pos: Point,
    vias: &[Via],
    dedup_radius_nm: f64,
) -> bool {
    let legality = StaticLegalityIndex::new(board);
    let dynamic = DynamicCopperIndex::new(board, &[], vias);
    let mut all_mask = LayerMask::default();
    all_mask.insert(0);
    all_mask.insert(1);
    let contact_masks = ContactMaskTable {
        via_masks: vec![all_mask.clone(); vias.len()],
        pad_masks: vec![all_mask; board.pads.len()],
    };
    has_same_net_contact_within(
        board,
        net_id,
        pos,
        vias,
        &legality,
        &dynamic,
        &contact_masks,
        dedup_radius_nm,
        |m| m.count() >= 2,
    )
}

fn is_emi_via_legal(
    board: &Board,
    net_id: NetId,
    pos: Point,
    tracks: &[Track],
    vias: &[Via],
    extra_clearance_nm: i64,
) -> bool {
    StaticLegalityIndex::new(board).is_via_legal(
        board,
        net_id,
        pos,
        tracks,
        vias,
        extra_clearance_nm,
    )
}

/// Build a simple 2-layer board with full F.Cu + B.Cu GND pours and 2 GND THT pads
/// at the left edge so the pours are live.
fn make_dual_gnd_board(w_mm: f64, h_mm: f64) -> (Board, NetId) {
    let mut b = Board::builder("dual_gnd", Rect::from_mm(0.0, 0.0, w_mm, h_mm));
    let gnd = b.add_net("GND");
    b.add_tht_pad(
        "G1",
        Point::mm(2.5, 2.5),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd),
    );
    b.add_tht_pad(
        "G2",
        Point::mm(2.5, h_mm - 2.5),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd),
    );
    let zone_poly = Polygon::from_rect(Rect::from_mm(0.4, 0.4, w_mm - 0.4, h_mm - 0.4));
    b.add_zone(gnd, LayerId::TOP, zone_poly.clone(), Nm::from_um(250));
    b.add_zone(gnd, LayerId::BOTTOM, zone_poly, Nm::from_um(250));
    (b.build(), gnd)
}

#[test]
fn disabled_emi_config_is_noop() {
    let (board, _) = make_dual_gnd_board(20.0, 20.0);
    let pour = fill_zones(&board, &[], &[]).expect("fill");
    let mut vias = Vec::new();
    let out = run_emi_stitching(
        &board,
        &pour,
        &[],
        &mut vias,
        &EmiStitchingConfig::disabled(),
    )
    .expect("emi");
    assert_eq!(out.total_placed(), 0);
    assert!(vias.is_empty());
}

#[test]
fn target_nets_defaults_to_multi_layer_pours_and_respects_allowlist() {
    let mut b = Board::builder("target_nets", Rect::from_mm(0.0, 0.0, 24.0, 16.0));
    let gnd = b.add_net("GND");
    let vcc = b.add_net("VCC");
    let aux = b.add_net("AUX");
    b.add_tht_pad(
        "G1",
        Point::mm(3.0, 8.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd),
    );
    b.add_tht_pad(
        "V1",
        Point::mm(12.0, 8.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(vcc),
    );
    b.add_tht_pad(
        "A1",
        Point::mm(21.0, 8.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(aux),
    );

    // GND: 2 layers (eligible)
    b.add_zone(
        gnd,
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(0.5, 0.5, 7.5, 15.5)),
        Nm::from_um(250),
    );
    b.add_zone(
        gnd,
        LayerId::BOTTOM,
        Polygon::from_rect(Rect::from_mm(0.5, 0.5, 7.5, 15.5)),
        Nm::from_um(250),
    );
    // VCC: 1 layer only (NOT eligible)
    b.add_zone(
        vcc,
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(9.0, 0.5, 15.0, 15.5)),
        Nm::from_um(250),
    );
    // AUX: 2 layers (eligible)
    b.add_zone(
        aux,
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(16.5, 0.5, 23.5, 15.5)),
        Nm::from_um(250),
    );
    b.add_zone(
        aux,
        LayerId::BOTTOM,
        Polygon::from_rect(Rect::from_mm(16.5, 0.5, 23.5, 15.5)),
        Nm::from_um(250),
    );

    let mut board = b.build();
    board.rules.via_diameter = Nm::from_um(800);
    board.rules.via_drill = Nm::from_um(400);
    let pour = fill_zones(&board, &[], &[]).expect("fill");

    let default_targets = resolve_target_nets(&board, &pour, &EmiStitchingConfig::default());
    assert_eq!(default_targets, vec![gnd, aux]);

    let filtered = resolve_target_nets(
        &board,
        &pour,
        &EmiStitchingConfig {
            target_nets: Some(vec!["AUX".to_string(), "VCC".to_string()]),
            ..EmiStitchingConfig::disabled()
        },
    );
    assert_eq!(filtered, vec![aux]);
}

#[test]
fn return_path_detects_reference_plane_jumps_clusters_and_skips_shared_plane() {
    // 4-layer Sig(0) - GND(1) - Sig(2) - GND(3)
    // Signal via V_SKIP transitions F.Cu(0) -> In2.Cu(2): both adjacent to In1.Cu(1) GND -> SKIP!
    // Signal vias V_JUMP1 (10, 10) and V_JUMP2 (11.2, 10) transition F.Cu(0) -> B.Cu(3):
    // F.Cu references In1.Cu(1), B.Cu references B.Cu(3) (disjoint!) -> QUALIFY!
    // Because V_JUMP2 is 1.2 mm from V_JUMP1, greedy cluster sharing should satisfy both
    // with 1 companion via (if placed between them or within 2.0 mm of both).
    let mut b = Board::builder("rp_4l", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).custom_layers(vec![
        Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
        Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
        Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Signal),
        Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
    ]);
    let gnd = b.add_net("GND");
    let sig1 = b.add_net("SIG1");
    let sig2 = b.add_net("SIG2");
    let sig3 = b.add_net("SIG3");

    b.add_tht_pad(
        "G1",
        Point::mm(2.0, 2.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd),
    );
    let full = Polygon::from_rect(Rect::from_mm(0.4, 0.4, 29.6, 19.6));
    b.add_zone(gnd, LayerId(1), full.clone(), Nm::from_um(250));
    b.add_zone(gnd, LayerId(3), full, Nm::from_um(250));
    let board = b.build();

    let make_sig_via = |net: NetId, pt: Point| Via {
        net,
        position: pt,
        diameter: board.rules.via_diameter,
        drill: board.rules.via_drill,
        start_layer: LayerId(0),
        end_layer: LayerId(3),
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    let make_tr = |net: NetId, layer: LayerId, a: Point, c: Point| Track {
        net,
        layer,
        start: a,
        end: c,
        width: Nm::from_um(250),
    };

    let p_skip = Point::mm(24.0, 10.0);
    let p_jump1 = Point::mm(10.0, 10.0);
    let p_jump2 = Point::mm(11.0, 10.0); // 1.0 mm away from p_jump1

    let tracks = vec![
        // V_SKIP: F.Cu(0) -> In2.Cu(2) (shares In1.Cu GND reference)
        make_tr(sig1, LayerId(0), Point::mm(22.0, 10.0), p_skip),
        make_tr(sig1, LayerId(2), p_skip, Point::mm(26.0, 10.0)),
        // V_JUMP1: F.Cu(0) -> B.Cu(3) (jumps In1.Cu -> B.Cu)
        make_tr(sig2, LayerId(0), Point::mm(8.0, 10.0), p_jump1),
        make_tr(sig2, LayerId(3), p_jump1, Point::mm(10.0, 12.5)),
        // V_JUMP2: F.Cu(0) -> B.Cu(3) (jumps In1.Cu -> B.Cu, clustered near V_JUMP1)
        make_tr(sig3, LayerId(0), Point::mm(11.0, 7.5), p_jump2),
        make_tr(sig3, LayerId(3), p_jump2, Point::mm(13.0, 10.0)),
    ];
    let mut vias = vec![
        make_sig_via(sig1, p_skip),
        make_sig_via(sig2, p_jump1),
        make_sig_via(sig3, p_jump2),
    ];

    let pour = fill_zones(&board, &tracks, &vias).expect("fill");
    let cfg = EmiStitchingConfig {
        return_path: Some(ReturnPathStitchConfig::default()),
        ..EmiStitchingConfig::disabled()
    };
    let out = run_emi_stitching(&board, &pour, &tracks, &mut vias, &cfg).expect("emi");

    // V_SKIP must get 0 companion vias; V_JUMP1 gets 1 within 2.0 mm, and if it is
    // within 2.0 mm of V_JUMP2 as well, V_JUMP2 shares it (total 1 or at most 2 if
    // placed on the far side of V_JUMP1 > 2.0 mm from V_JUMP2).
    let gnd_vias: Vec<&Via> = vias.iter().filter(|v| v.net == gnd).collect();
    assert_eq!(out.return_path_vias, gnd_vias.len());
    assert!(!gnd_vias.is_empty());
    // No GND via placed near V_SKIP!
    assert!(
        gnd_vias
            .iter()
            .all(|v| v.position.distance_nm(p_skip) > 5_000_000.0),
        "V_SKIP shares In1.Cu reference plane and must not receive a return-path via"
    );
    // Every qualifying jump via has a GND companion within 2.0 mm.
    assert!(
        gnd_vias
            .iter()
            .any(|v| v.position.distance_nm(p_jump1) <= 2_000_000.0)
    );
    assert!(
        gnd_vias
            .iter()
            .any(|v| v.position.distance_nm(p_jump2) <= 2_000_000.0)
    );
    // Cluster sharing: since p_jump1 and p_jump2 are 1.0 mm apart and ring search tries
    // angle 0 (+X) first (or ±Y), the first via near p_jump1 is <= 2.0 mm from p_jump2!
    assert_eq!(
        gnd_vias.len(),
        1,
        "expected greedy cluster sharing to satisfy both 1.0 mm-apart vias with 1 companion via"
    );
}

#[test]
fn via_fence_respects_inset_clamping_spacing_dedup_slide_and_cutouts() {
    let mut b = Board::builder("fence", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    b.add_tht_pad(
        "G1",
        Point::mm(3.0, 10.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd),
    );
    // Add a cutout in the middle of the board (7..13, 7..13).
    b.add_cutout(Polygon::from_rect(Rect::from_mm(7.0, 7.0, 13.0, 13.0)));
    // Place a blocking foreign SMD pad right on the bottom fence line at (3.95, 0.95)
    // to exercise bounded ±spacing/4 local slide!
    b.add_smd_circle_pad(
        "BLK",
        Point::mm(3.95, 0.95),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(sig),
    );
    let zone_poly = Polygon::from_rect(Rect::from_mm(0.4, 0.4, 19.6, 19.6));
    b.add_zone(gnd, LayerId::TOP, zone_poly.clone(), Nm::from_um(250));
    b.add_zone(gnd, LayerId::BOTTOM, zone_poly, Nm::from_um(250));
    let board = b.build();

    let pour = fill_zones(&board, &[], &[]).expect("fill");

    // 1. Default include_cutouts: false, clamped perimeter_offset_nm: Some(0)
    let mut vias_outer_only = Vec::new();
    let cfg_outer = EmiStitchingConfig {
        edge_fence: Some(ViaFenceConfig {
            spacing: Nm(3_000_000),
            perimeter_offset: Some(Nm(0)), // must clamp to legal minimum!
            include_cutouts: false,
            max_vias: None,
        }),
        ..EmiStitchingConfig::disabled()
    };
    let out_outer =
        run_emi_stitching(&board, &pour, &[], &mut vias_outer_only, &cfg_outer).expect("emi");
    assert!(out_outer.fence_vias >= 12);

    // Every placed via must respect edge clearance (clamping worked) and effective_step/2 dedup.
    let loops_outer = build_fence_loops(
        &board,
        NetId(1),
        &cfg_outer,
        cfg_outer.edge_fence.as_ref().unwrap(),
    )
    .expect("loops");
    let (_, _, _, dedup_r_outer) =
        fence_loop_subdivision(loops_outer[0].total_len, 3_000_000.0).expect("subdiv");
    let min_edge_req = board.rules.edge_clearance.0 as f64 + board.rules.via_diameter.half_f64();
    for (i, v) in vias_outer_only.iter().enumerate() {
        assert!(
            point_to_board_margin_nm(v.position, &board) >= min_edge_req,
            "clamped fence via {i} violated board edge clearance"
        );
        for (j, other) in vias_outer_only.iter().enumerate().skip(i + 1) {
            assert!(
                v.position.distance_nm(other.position) >= dedup_r_outer - 1_000.0,
                "fence vias {i} and {j} violated effective_step/2 deduplication"
            );
        }
    }

    // 2. With include_cutouts: true, strictly more fence vias are placed around the cutout.
    let mut vias_with_cutouts = Vec::new();
    let cfg_cutouts = EmiStitchingConfig {
        edge_fence: Some(ViaFenceConfig {
            spacing: Nm(3_000_000),
            perimeter_offset: None,
            include_cutouts: true,
            max_vias: None,
        }),
        ..EmiStitchingConfig::disabled()
    };
    let out_cutouts =
        run_emi_stitching(&board, &pour, &[], &mut vias_with_cutouts, &cfg_cutouts).expect("emi");
    assert!(
        out_cutouts.fence_vias > out_outer.fence_vias,
        "include_cutouts=true should add fence vias around the interior cutout ({} vs {})",
        out_cutouts.fence_vias,
        out_outer.fence_vias
    );
}

#[test]
fn periodic_grid_staggered_vs_orthogonal_pitch_dedup_and_strict_skip() {
    let (board, gnd) = make_dual_gnd_board(20.0, 20.0);
    let pour = fill_zones(&board, &[], &[]).expect("fill");

    // Orthogonal 5.0 mm grid anchored at (0, 0)
    let mut vias_ortho = Vec::new();
    let cfg_ortho = EmiStitchingConfig {
        grid: Some(StitchGridConfig {
            pitch: Nm(5_000_000),
            pattern: GridPattern::Orthogonal,
            max_vias: None,
        }),
        ..EmiStitchingConfig::disabled()
    };
    let out_ortho =
        run_emi_stitching(&board, &pour, &[], &mut vias_ortho, &cfg_ortho).expect("ortho");
    assert!(out_ortho.grid_vias >= 6);
    for v in &vias_ortho {
        assert_eq!(v.net, gnd);
        assert_eq!(
            v.position.x.0 % 5_000_000,
            0,
            "orthogonal x must be on 5mm lattice"
        );
        assert_eq!(
            v.position.y.0 % 5_000_000,
            0,
            "orthogonal y must be on 5mm lattice"
        );
    }

    // Staggered 5.0 mm grid anchored at (0, 0): odd rows (y=5, 15) must have x % 5mm == 2.5mm
    let mut vias_stag = Vec::new();
    let cfg_stag = EmiStitchingConfig {
        grid: Some(StitchGridConfig {
            pitch: Nm(5_000_000),
            pattern: GridPattern::Staggered,
            max_vias: None,
        }),
        ..EmiStitchingConfig::disabled()
    };
    let out_stag = run_emi_stitching(&board, &pour, &[], &mut vias_stag, &cfg_stag).expect("stag");
    assert!(out_stag.grid_vias >= 6);
    let mut saw_staggered_row = false;
    for v in &vias_stag {
        let row = v.position.y.0 / 5_000_000;
        if row % 2 == 1 {
            assert_eq!(
                v.position.x.0 % 5_000_000,
                2_500_000,
                "staggered odd row must be offset by pitch/2 (2.5 mm)"
            );
            saw_staggered_row = true;
        } else {
            assert_eq!(v.position.x.0 % 5_000_000, 0);
        }
    }
    assert!(saw_staggered_row);

    // Strict skip: place a foreign track right through (10, 10) -> (10, 10) must be skipped
    // without sliding off-lattice!
    let sig = NetId(99);
    let blocker = vec![Track {
        net: sig,
        layer: LayerId::TOP,
        start: Point::mm(9.0, 10.0),
        end: Point::mm(11.0, 10.0),
        width: Nm::from_um(300),
    }];
    let mut vias_blocked = Vec::new();
    let _ =
        run_emi_stitching(&board, &pour, &blocker, &mut vias_blocked, &cfg_ortho).expect("blocked");
    assert!(
        vias_blocked
            .iter()
            .all(|v| v.position != Point::mm(10.0, 10.0)),
        "blocked lattice point (10, 10) must be strictly skipped"
    );
    assert!(
        vias_blocked
            .iter()
            .all(|v| v.position.x.0 % 5_000_000 == 0 && v.position.y.0 % 5_000_000 == 0),
        "grid must never slide off lattice points"
    );
}

#[test]
fn max_vias_and_extra_clearance_are_enforced() {
    let (board, _) = make_dual_gnd_board(25.0, 25.0);
    let pour = fill_zones(&board, &[], &[]).expect("fill");

    // Per-sub-config cap
    let mut vias_sub = Vec::new();
    let cfg_sub = EmiStitchingConfig {
        edge_fence: Some(ViaFenceConfig {
            max_vias: Some(3),
            ..ViaFenceConfig::default()
        }),
        grid: Some(StitchGridConfig {
            max_vias: Some(2),
            ..StitchGridConfig::default()
        }),
        ..EmiStitchingConfig::disabled()
    };
    let out_sub = run_emi_stitching(&board, &pour, &[], &mut vias_sub, &cfg_sub).expect("sub cap");
    assert_eq!(out_sub.fence_vias, 3);
    assert_eq!(out_sub.grid_vias, 2);
    assert_eq!(vias_sub.len(), 5);

    // Global cap overrides combined sub-config budgets
    let mut vias_global = Vec::new();
    let cfg_global = EmiStitchingConfig {
        max_vias: Some(4),
        edge_fence: Some(ViaFenceConfig::default()),
        grid: Some(StitchGridConfig::default()),
        ..EmiStitchingConfig::disabled()
    };
    let out_global =
        run_emi_stitching(&board, &pour, &[], &mut vias_global, &cfg_global).expect("global cap");
    assert_eq!(out_global.total_placed(), 4);
    assert_eq!(vias_global.len(), 4);

    // Extra clearance pushes fence inward and blocks candidates near foreign tracks
    let sig = NetId(99);
    let blocker = vec![Track {
        net: sig,
        layer: LayerId::TOP,
        start: Point::mm(10.0, 9.0),
        end: Point::mm(10.0, 11.0),
        width: Nm::from_um(250),
    }];
    // Lattice point (10, 10) is on the track, while (10, 15) is 4 mm away; with
    // extra_clearance = 5 mm, even (10, 15) is blocked!
    let mut vias_extra = Vec::new();
    let cfg_extra = EmiStitchingConfig {
        extra_clearance: Nm(5_000_000),
        grid: Some(StitchGridConfig {
            pitch: Nm(5_000_000),
            pattern: GridPattern::Orthogonal,
            max_vias: None,
        }),
        ..EmiStitchingConfig::disabled()
    };
    let _ =
        run_emi_stitching(&board, &pour, &blocker, &mut vias_extra, &cfg_extra).expect("extra clr");
    assert!(
        vias_extra
            .iter()
            .all(|v| point_to_segment_distance_nm(v.position, blocker[0].segment()) >= 5_000_000.0)
    );
}

#[test]
fn foreign_power_layer_antipad_web_check_rejects_pinch_candidates() {
    // 4-layer board: F.Cu(0) GND, In1.Cu(1) GND Power, In2.Cu(2) +3V3 Power (narrow 2.2 mm
    // strip from y=9..11.2!), B.Cu(3) GND.
    // With via_diameter=0.8 mm (r=0.4), clearance=0.25 mm -> Anti-Pad r ≈ 0.66 mm (diam 1.32 mm).
    // Inside a 2.2 mm wide +3V3 strip (half-width 1.1 mm), a GND via at y=10.0 leaves
    // (1.1 - 0.66) = 0.44 mm web >= 0.25 mm min_thickness -> ALLOWED if alone,
    // whereas at y=10.5 (0.7 mm from strip top edge) it leaves 0.7 - 0.66 = 0.04 mm < 0.25 mm -> REJECTED!
    // And two adjacent GND vias 1.5 mm apart inside the strip have 1.5 - 2*0.66 = 0.18 mm < 0.25 mm -> 2nd REJECTED!
    let mut b =
        Board::builder("web_check", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
            Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Power),
            Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
        ]);
    let gnd = b.add_net("GND");
    let v33 = b.add_net("+3V3");

    b.add_tht_pad(
        "G1",
        Point::mm(2.0, 2.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd),
    );
    b.add_tht_pad(
        "V1",
        Point::mm(2.0, 10.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(v33),
    );

    let full = Polygon::from_rect(Rect::from_mm(0.4, 0.4, 19.6, 19.6));
    b.add_zone(gnd, LayerId(0), full.clone(), Nm::from_um(250));
    b.add_zone(gnd, LayerId(1), full.clone(), Nm::from_um(250));
    b.add_zone(gnd, LayerId(3), full, Nm::from_um(250));

    // Narrow +3V3 Power Layer strip: x=1..19, y=8.9..11.1 (width 2.2 mm, min_thickness 0.25 mm).
    let mut z_v33 = pcb_core::ZoneOutline::new(
        v33,
        LayerId(2),
        Polygon::from_rect(Rect::from_mm(1.0, 8.9, 19.0, 11.1)),
        Nm::from_um(250),
    );
    z_v33.min_thickness = Nm::from_um(250);
    b.add_zone_outline(z_v33);

    let mut board = b.build();
    board.rules.via_diameter = Nm::from_um(800);
    board.rules.via_drill = Nm::from_um(400);
    let pour = fill_zones(&board, &[], &[]).expect("fill");
    let web_idx = ForeignPowerZoneIndex::build(&board, &pour);

    // Center of strip at (10.0, 10.0): distance to top/bottom edge is 1.1 mm > 0.66 + 0.25 = 0.91 mm -> SAFE.
    assert!(
        web_idx_is_safe(&web_idx, &board, gnd, Point::mm(10.0, 10.0), &[]),
        "center of 2.2 mm strip should leave >= 0.25 mm web"
    );
    // Near edge of strip at (10.0, 10.5): distance to top edge is 0.6 mm < 0.91 mm -> REJECTED!
    assert!(
        !web_idx_is_safe(&web_idx, &board, gnd, Point::mm(10.0, 10.5), &[]),
        "candidate leaving < min_thickness web to foreign Power Layer boundary must be rejected"
    );
    // Second EMI via 1.5 mm away at (11.5, 10.0) when (10.0, 10.0) was already placed:
    // web between Anti-Pads is 1.5 - 2*0.66 = 0.18 mm < 0.25 mm -> REJECTED!
    let first_via = make_through_via(&board, gnd, Point::mm(10.0, 10.0)).unwrap();
    assert!(
        !web_idx_is_safe(
            &web_idx,
            &board,
            gnd,
            Point::mm(11.5, 10.0),
            std::slice::from_ref(&first_via)
        ),
        "candidate pinching web between two foreign Anti-Pads must be rejected"
    );
    // Second EMI via 2.0 mm away at (12.0, 10.0): web is 2.0 - 2*0.66 = 0.68 mm >= 0.25 mm -> SAFE!
    assert!(
        web_idx_is_safe(&web_idx, &board, gnd, Point::mm(12.0, 10.0), &[first_via]),
        "candidate leaving >= min_thickness web between Anti-Pads should be allowed"
    );
    // Far outside the +3V3 strip at (10.0, 4.0): does not touch +3V3 at all -> SAFE!
    assert!(web_idx_is_safe(
        &web_idx,
        &board,
        gnd,
        Point::mm(10.0, 4.0),
        &[]
    ));

    // When `min_hole_clearance` dominates `copper_r + clearance`:
    // drill_r = 200um, min_hole_clearance = 700um -> raw_antipad_r = 900um (vs copper_r+clr = 650um).
    // Two GND vias 2.0 mm apart inside the strip now pinch the web (< 2 * ~904um + 250um = 2.058mm).
    let mut board_hole = board.clone();
    board_hole.rules.min_hole_clearance = Some(Nm::from_um(700));
    let first_via2 = make_through_via(&board_hole, gnd, Point::mm(10.0, 10.0)).unwrap();
    assert!(
        !web_idx_is_safe(
            &web_idx,
            &board_hole,
            gnd,
            Point::mm(12.0, 10.0),
            &[first_via2]
        ),
        "min_hole_clearance must enlarge foreign Anti-Pad and reject 2.0 mm spacing"
    );
}

#[test]
fn execution_order_is_return_path_then_fence_then_grid() {
    // 2-layer dual-GND board with a layer-changing signal Through-Via in the interior.
    let (board, _) = make_dual_gnd_board(24.0, 20.0);
    let sig = NetId(42);
    let sig_pos = Point::mm(12.0, 10.0);
    let tracks = vec![
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(10.0, 10.0),
            end: sig_pos,
            width: Nm::from_um(250),
        },
        Track {
            net: sig,
            layer: LayerId::BOTTOM,
            start: sig_pos,
            end: Point::mm(14.0, 10.0),
            width: Nm::from_um(250),
        },
    ];
    let base_vias = vec![Via {
        net: sig,
        position: sig_pos,
        diameter: board.rules.via_diameter,
        drill: board.rules.via_drill,
        start_layer: LayerId::TOP,
        end_layer: LayerId::BOTTOM,
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    }];
    let pour = fill_zones(&board, &tracks, &base_vias).expect("fill");

    // Budget of 1 with all three enabled -> Pass 1 (Return-Path) wins.
    let mut vias1 = base_vias.clone();
    let cfg1 = EmiStitchingConfig {
        max_vias: Some(1),
        ..EmiStitchingConfig::recommended()
    };
    let out1 = run_emi_stitching(&board, &pour, &tracks, &mut vias1, &cfg1).expect("order 1");
    assert_eq!(out1.return_path_vias, 1);
    assert_eq!(out1.fence_vias, 0);
    assert_eq!(out1.grid_vias, 0);

    // Budget of 1 with Return-Path disabled -> Pass 2 (Via Fence) wins over Pass 3 (Grid).
    let mut vias2 = base_vias.clone();
    let cfg2 = EmiStitchingConfig {
        max_vias: Some(1),
        return_path: None,
        edge_fence: Some(ViaFenceConfig::default()),
        grid: Some(StitchGridConfig::default()),
        ..EmiStitchingConfig::disabled()
    };
    let out2 = run_emi_stitching(&board, &pour, &tracks, &mut vias2, &cfg2).expect("order 2");
    assert_eq!(out2.return_path_vias, 0);
    assert_eq!(out2.fence_vias, 1);
    assert_eq!(out2.grid_vias, 0);
}

#[test]
fn via_fence_local_slide_recovers_blocked_station_within_quarter_spacing() {
    // 20x20 mm dual-GND board. With default via_diameter=0.6 mm (r=0.3) and
    // edge_clearance=0.25 mm (or whatever Board::builder default is), compute the exact
    // nominal fence point at station k=1 on the bottom edge and block ONLY that exact
    // nominal point with a small foreign SMD pad. Local slide (±spacing/4 = ±0.75 mm)
    // must still place a fence via within 0.75 mm of that station.
    let mut b = Board::builder("fence_slide", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    b.add_tht_pad(
        "G1",
        Point::mm(10.0, 10.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd),
    );
    let zone_poly = Polygon::from_rect(Rect::from_mm(0.3, 0.3, 19.7, 19.7));
    b.add_zone(gnd, LayerId::TOP, zone_poly.clone(), Nm::from_um(250));
    b.add_zone(gnd, LayerId::BOTTOM, zone_poly, Nm::from_um(250));
    let mut board_probe = b.build();

    let emi_cfg = EmiStitchingConfig {
        edge_fence: Some(ViaFenceConfig::default()),
        ..EmiStitchingConfig::disabled()
    };
    let fence_cfg = emi_cfg.edge_fence.as_ref().unwrap();
    let loops = build_fence_loops(&board_probe, NetId(1), &emi_cfg, fence_cfg).expect("loops");
    let (_, effective_step, max_slide, _) =
        fence_loop_subdivision(loops[0].total_len, fence_cfg.spacing.0 as f64).expect("subdiv");
    let blocked_nom = loops[0].sample(effective_step);

    // Place a small foreign SMD pad right on `blocked_nom` so delta=0 is illegal,
    // while sliding along the perimeter within ±effective_step/4 is legal!
    board_probe.pads.push(pcb_core::Pad {
        id: pcb_core::PadId(99),
        name: "BLK".to_string(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: blocked_nom,
        copper_offset: pcb_core::Point::ORIGIN,
        shape: pcb_core::PadShape::Circle {
            diameter: Nm::from_um(300),
        },
        rotation_mdeg: 0,
        drill: None,
        layers: pcb_core::LayerSet::Single(LayerId::TOP),
        net: Some(sig),
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    let board = board_probe;

    let pour = fill_zones(&board, &[], &[]).expect("fill");
    let mut vias = Vec::new();
    let out = run_emi_stitching(&board, &pour, &[], &mut vias, &emi_cfg).expect("slide");
    assert!(out.fence_vias >= 12);

    // Verify a fence via was slid near `blocked_nom` (not at exact `blocked_nom`, but
    // within ±effective_step/4).
    let nearest = vias
        .iter()
        .map(|v| v.position.distance_nm(blocked_nom))
        .fold(f64::INFINITY, f64::min);
    assert!(
        nearest > 100_000.0 && nearest <= max_slide + 5_000.0,
        "expected slid fence via within (0.1 mm, {:.3} mm] of blocked station, got {:.3} mm",
        max_slide / 1_000_000.0,
        nearest / 1_000_000.0
    );
}

#[test]
fn outcome_total_placed_and_single_layer_and_pour_index_filtering() {
    let out = EmiStitchOutcome {
        return_path_vias: 2,
        fence_vias: 3,
        grid_vias: 5,
        sparse_floor_vias: 7,
    };
    assert_eq!(out.total_placed(), 17);

    // Single-layer board with enabled config -> early return 0
    let mut b1 =
        Board::builder("one_layer", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
        ]);
    let g1 = b1.add_net("GND");
    b1.add_tht_pad(
        "G1",
        Point::mm(5.0, 5.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(g1),
    );
    b1.add_zone(
        g1,
        LayerId(0),
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0)),
        Nm::from_um(250),
    );
    let board1 = b1.build();
    let pour1 = fill_zones(&board1, &[], &[]).expect("fill");
    let mut vias1 = Vec::new();
    let res1 = run_emi_stitching(
        &board1,
        &pour1,
        &[],
        &mut vias1,
        &EmiStitchingConfig::recommended(),
    )
    .expect("emi");
    assert_eq!(res1.total_placed(), 0);

    // resolve_target_nets & NetPourIndex::build filtering:
    // - invalid layer, Teardrop kind, non-target net must be ignored
    // - L-shaped polygon: point inside bbox but outside polygon must return false / count 0
    let (board, gnd) = make_dual_gnd_board(20.0, 20.0);
    let other = NetId(77);
    let l_shape = pcb_core::FilledPolygon::new(
        Polygon::new(vec![
            Point::mm(2.0, 2.0),
            Point::mm(10.0, 2.0),
            Point::mm(10.0, 6.0),
            Point::mm(6.0, 6.0),
            Point::mm(6.0, 10.0),
            Point::mm(2.0, 10.0),
        ]),
        Vec::new(),
    );
    let synth_pour = PourResult {
        zones: vec![
            // Valid Pour on TOP for gnd
            pcb_core::FilledZone {
                net: gnd,
                layer: LayerId::TOP,
                polygons: vec![l_shape.clone()],
                clearance: None,
                kind: FilledZoneKind::Pour,
            },
            // Invalid layer (LayerId(99)) Pour for gnd -> must NOT make gnd 2-layer eligible!
            pcb_core::FilledZone {
                net: gnd,
                layer: LayerId(99),
                polygons: vec![l_shape.clone()],
                clearance: None,
                kind: FilledZoneKind::Pour,
            },
            // Teardrop on BOTTOM for gnd -> must NOT make gnd 2-layer eligible!
            pcb_core::FilledZone {
                net: gnd,
                layer: LayerId::BOTTOM,
                polygons: vec![l_shape.clone()],
                clearance: None,
                kind: FilledZoneKind::Teardrop,
            },
            // Non-target net Pour on TOP
            pcb_core::FilledZone {
                net: other,
                layer: LayerId::TOP,
                polygons: vec![l_shape],
                clearance: None,
                kind: FilledZoneKind::Pour,
            },
        ],
        ..PourResult::default()
    };
    assert!(
        resolve_target_nets(&board, &synth_pour, &EmiStitchingConfig::default()).is_empty(),
        "gnd only has 1 valid Pour layer (LayerId(99) and Teardrop must be ignored)"
    );

    let idx = NetPourIndex::build(&board, &synth_pour, &[gnd]);
    // Inside L-shape at (4, 4) -> true on TOP, false on invalid LayerId(99), false on Teardrop BOTTOM, false for non-target net
    assert!(idx.contains_on_layer(gnd, LayerId::TOP, Point::mm(4.0, 4.0)));
    assert!(!idx.contains_on_layer(gnd, LayerId(99), Point::mm(4.0, 4.0)));
    assert!(!idx.contains_on_layer(gnd, LayerId::BOTTOM, Point::mm(4.0, 4.0)));
    assert!(!idx.contains_on_layer(other, LayerId::TOP, Point::mm(4.0, 4.0)));
    assert_eq!(idx.covered_layer_count(gnd, Point::mm(4.0, 4.0)), 1);

    // Inside L-shape bbox (2..10, 2..10) but OUTSIDE the L-shape notch at (8, 8)
    assert!(!idx.contains_on_layer(gnd, LayerId::TOP, Point::mm(8.0, 8.0)));
    assert_eq!(idx.covered_layer_count(gnd, Point::mm(8.0, 8.0)), 0);
}

#[test]
fn foreign_power_zone_index_exact_boundaries_and_filtering() {
    // 4-layer: F.Cu(0) Signal, In1.Cu(1) Power (+3V3, min_thickness=400um), In2.Cu(2) Signal (+5V), B.Cu(3) Signal
    let mut b =
        Board::builder("web_exact", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
            Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
        ]);
    let gnd = b.add_net("GND");
    let v33 = b.add_net("+3V3");
    let v5 = b.add_net("+5V");
    b.add_tht_pad(
        "V33",
        Point::mm(2.0, 10.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(v33),
    );
    b.add_tht_pad(
        "V5",
        Point::mm(2.0, 4.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(v5),
    );

    // +3V3 Power zone on In1.Cu: x=1..19, y=8..14, clearance=250um, min_thickness=400um (distinct from default 250um!)
    let mut z_v33 = pcb_core::ZoneOutline::new(
        v33,
        LayerId(1),
        Polygon::from_rect(Rect::from_mm(1.0, 8.0, 19.0, 14.0)),
        Nm::from_um(250),
    );
    z_v33.min_thickness = Nm::from_um(400);
    b.add_zone_outline(z_v33);

    // +5V Signal zone on In2.Cu: must NOT be added to ForeignPowerZoneIndex!
    b.add_zone(
        v5,
        LayerId(2),
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 6.0)),
        Nm::from_um(250),
    );

    let mut board = b.build();
    // Odd via_diameter = 800_001 nm so (d + 1)/2 = 400_001 vs (d - 1)/2 = 400_000!
    board.rules.via_diameter = Nm(800_001);
    board.rules.via_drill = Nm(400_000);
    board.rules.clearance = Nm(200_000);

    let pour = fill_zones(&board, &[], &[]).expect("fill");
    let web_idx = ForeignPowerZoneIndex::build(&board, &pour);

    // Signal-layer foreign zone (+5V on In2.Cu) must be ignored -> safe right on its edge (10, 1.1)!
    assert!(web_idx_is_safe(
        &web_idx,
        &board,
        gnd,
        Point::mm(10.0, 1.1),
        &[]
    ));

    // Compute exact thresholds for +3V3 Power zone (top edge at y = 14_000_000, bottom edge at y = 8_000_000):
    // cand_copper_r = (800_001 + 1) / 2 = 400_001
    // eff_clr = max(200_000, 250_000) = 250_000
    let cand_antipad_r = circumscribed_radius(400_001 + 250_000, CIRCLE_SIDES);
    let inside_req = cand_antipad_r + 400_000 + 16;
    let outside_req = cand_antipad_r + 16;

    // Inside +3V3 near top edge y=14_000_000:
    assert!(web_idx_is_safe(
        &web_idx,
        &board,
        gnd,
        Point::nm(10_000_000, 14_000_000 - inside_req),
        &[]
    ));
    assert!(!web_idx_is_safe(
        &web_idx,
        &board,
        gnd,
        Point::nm(10_000_000, 14_000_000 - inside_req + 1),
        &[]
    ));

    // Outside +3V3 above top edge y=14_000_000:
    assert!(web_idx_is_safe(
        &web_idx,
        &board,
        gnd,
        Point::nm(10_000_000, 14_000_000 + outside_req),
        &[]
    ));
    assert!(!web_idx_is_safe(
        &web_idx,
        &board,
        gnd,
        Point::nm(10_000_000, 14_000_000 + outside_req - 1),
        &[]
    ));

    // Newly-placed EMI vias check:
    let base_pt = Point::nm(10_000_000, 11_000_000);
    // Same-net-as-power-plane via right on top of base_pt -> ignored (safe)
    let same_as_power = Via {
        net: v33,
        position: base_pt,
        diameter: Nm(800_001),
        drill: Nm(400_000),
        start_layer: LayerId(0),
        end_layer: LayerId(3),
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    // Foreign blind via NOT spanning In1.Cu(1) right on top of base_pt -> ignored (safe)
    let foreign_non_spanning = Via {
        net: gnd,
        position: base_pt,
        diameter: Nm(800_001),
        drill: Nm(400_000),
        start_layer: LayerId(2),
        end_layer: LayerId(3),
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    assert!(web_idx_is_safe(
        &web_idx,
        &board,
        gnd,
        base_pt,
        &[same_as_power, foreign_non_spanning]
    ));

    // Foreign spanning via with odd diameter 800_001: req_dist = 2*cand_antipad_r + 400_000 + 16
    let foreign_spanning = Via {
        net: gnd,
        position: base_pt,
        diameter: Nm(800_001),
        drill: Nm(400_000),
        start_layer: LayerId(0),
        end_layer: LayerId(3),
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    let req_dist = cand_antipad_r * 2 + 400_000 + 16;
    assert!(web_idx_is_safe(
        &web_idx,
        &board,
        gnd,
        Point::nm(base_pt.x.0 + req_dist, base_pt.y.0),
        std::slice::from_ref(&foreign_spanning)
    ));
    assert!(!web_idx_is_safe(
        &web_idx,
        &board,
        gnd,
        Point::nm(base_pt.x.0 + req_dist - 1, base_pt.y.0),
        std::slice::from_ref(&foreign_spanning)
    ));

    // Explicit `base_vias_len` filter check: baseline via at index 0 (< base_vias_len=1)
    // right on top of `base_pt` must be ignored, whereas newly-placed via at index 1
    // (>= base_vias_len=1) must enforce the web check!
    let legality = StaticLegalityIndex::new(&board);
    let base_only = vec![foreign_spanning.clone()];
    let dyn_base = DynamicCopperIndex::new(&board, &[], &base_only);
    assert!(
        web_idx.is_safe(&board, gnd, base_pt, &base_only, 1, &legality, &dyn_base),
        "baseline via with idx < base_vias_len must be skipped by is_safe"
    );
    let base_plus_new = vec![
        foreign_spanning.clone(),
        Via {
            position: Point::nm(base_pt.x.0 + req_dist - 1, base_pt.y.0),
            ..foreign_spanning
        },
    ];
    let dyn_both = DynamicCopperIndex::new(&board, &[], &base_plus_new);
    assert!(
        !web_idx.is_safe(
            &board,
            gnd,
            base_pt,
            &base_plus_new,
            1,
            &legality,
            &dyn_both
        ),
        "newly placed EMI via with idx >= base_vias_len must be checked by is_safe"
    );
}

#[test]
fn is_emi_via_legal_and_dedup_exact_boundaries() {
    let mut b = Board::builder("emi_leg", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    let mut board = b.build();
    board.rules.edge_clearance = Nm(250_000);
    board.rules.clearance = Nm(200_000);
    board.rules.via_diameter = Nm(600_000); // copper_r = 300_000
    board.rules.via_drill = Nm(300_000); // drill_r = 150_000
    board.rules.via_in_pad = pcb_core::ViaInPadPolicy::Disallow;
    let extra: i64 = 50_000;

    // 1. Board edge margin: edge_clr = max(250k, 50k) = 250k; req = 250k + 300k + 16 = 550_016
    assert!(is_emi_via_legal(
        &board,
        gnd,
        Point::nm(550_016, 10_000_000),
        &[],
        &[],
        extra
    ));
    assert!(!is_emi_via_legal(
        &board,
        gnd,
        Point::nm(550_015, 10_000_000),
        &[],
        &[],
        extra
    ));

    // 2. Keepout: vias=false ignored; vias=true req = 300k + 50k + 16 = 350_016
    board.keepouts.push(pcb_core::Keepout {
        name: "K_NO_VIA".into(),
        rect: Rect::new(
            Point::nm(5_000_000, 9_000_000),
            Point::nm(6_000_000, 11_000_000),
        ),
        polygon: None,
        layers: pcb_core::LayerSet::All,
        restrictions: pcb_core::KeepoutRestrictions {
            tracks: true,
            vias: false,
            copper_pours: false,
        },
    });
    assert!(is_emi_via_legal(
        &board,
        gnd,
        Point::nm(5_500_000, 10_000_000),
        &[],
        &[],
        extra
    ));
    board.keepouts[0].restrictions.vias = true;
    assert!(is_emi_via_legal(
        &board,
        gnd,
        Point::nm(6_350_016, 10_000_000),
        &[],
        &[],
        extra
    ));
    assert!(!is_emi_via_legal(
        &board,
        gnd,
        Point::nm(6_350_015, 10_000_000),
        &[],
        &[],
        extra
    ));
    board.keepouts.clear();

    // 3a. Same-net THT pad: 150k + 300k + 16 = 450_016
    board.pads.push(pcb_core::Pad {
        id: pcb_core::PadId(1),
        name: "STHT".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::nm(10_000_000, 10_000_000),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: pcb_core::PadShape::Circle {
            diameter: Nm(800_000),
        },
        rotation_mdeg: 0,
        drill: Some(pcb_core::DrillShape::Circle(Nm(600_000))),
        layers: pcb_core::LayerSet::All,
        net: Some(gnd),
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    assert!(is_emi_via_legal(
        &board,
        gnd,
        Point::nm(10_450_016, 10_000_000),
        &[],
        &[],
        extra
    ));
    assert!(!is_emi_via_legal(
        &board,
        gnd,
        Point::nm(10_450_015, 10_000_000),
        &[],
        &[],
        extra
    ));

    // Dedup helper on THT pad: strict `<` plus <= 0.0 and non-finite guards
    assert!(!has_same_net_via_or_tht_within(
        &board,
        gnd,
        Point::nm(10_000_000, 10_000_000),
        &[],
        0.0
    ));
    assert!(!has_same_net_via_or_tht_within(
        &board,
        gnd,
        Point::nm(10_000_000, 10_000_000),
        &[],
        f64::NAN
    ));
    assert!(!has_same_net_via_or_tht_within(
        &board,
        gnd,
        Point::nm(10_000_000, 10_000_000),
        &[],
        f64::INFINITY
    ));
    assert!(!has_same_net_via_or_tht_within(
        &board,
        gnd,
        Point::nm(10_500_000, 10_000_000),
        &[],
        500_000.0
    ));
    assert!(has_same_net_via_or_tht_within(
        &board,
        gnd,
        Point::nm(10_499_999, 10_000_000),
        &[],
        500_000.0
    ));
    assert!(!has_same_net_via_or_tht_within(
        &board,
        sig,
        Point::nm(10_000_000, 10_000_000),
        &[],
        500_000.0
    ));
    board.pads.clear();

    // 3b. Same-net SMD pad: allow_via_in_pad=false -> pad_r=500k + 300k + 16 = 800_016; true -> allowed at center
    board.pads.push(pcb_core::Pad {
        id: pcb_core::PadId(2),
        name: "SSMD".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::nm(10_000_000, 10_000_000),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: pcb_core::PadShape::Circle {
            diameter: Nm(1_000_000),
        },
        rotation_mdeg: 0,
        drill: None,
        layers: pcb_core::LayerSet::Single(LayerId::TOP),
        net: Some(gnd),
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    assert!(is_emi_via_legal(
        &board,
        gnd,
        Point::nm(10_800_016, 10_000_000),
        &[],
        &[],
        extra
    ));
    assert!(!is_emi_via_legal(
        &board,
        gnd,
        Point::nm(10_800_015, 10_000_000),
        &[],
        &[],
        extra
    ));
    board.rules.via_in_pad = pcb_core::ViaInPadPolicy::AllowAll;
    assert!(is_emi_via_legal(
        &board,
        gnd,
        Point::nm(10_000_000, 10_000_000),
        &[],
        &[],
        extra
    ));
    board.rules.via_in_pad = pcb_core::ViaInPadPolicy::Disallow;

    // 3c. Foreign SMD pad: pad_r=500k + copper_r=300k + clr=200k + extra=50k + 16 = 1_050_016
    board.pads[0].net = Some(sig);
    assert!(is_emi_via_legal(
        &board,
        gnd,
        Point::nm(11_050_016, 10_000_000),
        &[],
        &[],
        extra
    ));
    assert!(!is_emi_via_legal(
        &board,
        gnd,
        Point::nm(11_050_015, 10_000_000),
        &[],
        &[],
        extra
    ));
    board.pads.clear();

    // 3d. Foreign NPTH drill > copper: drill_r=500k + 300k + 200k + 50k + 16 = 1_050_016
    board.pads.push(pcb_core::Pad {
        id: pcb_core::PadId(3),
        name: "NPTH".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::nm(10_000_000, 10_000_000),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: pcb_core::PadShape::Circle {
            diameter: Nm(200_000),
        },
        rotation_mdeg: 0,
        drill: Some(pcb_core::DrillShape::Circle(Nm(1_000_000))),
        layers: pcb_core::LayerSet::All,
        net: None,
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    assert!(is_emi_via_legal(
        &board,
        gnd,
        Point::nm(11_050_016, 10_000_000),
        &[],
        &[],
        extra
    ));
    assert!(!is_emi_via_legal(
        &board,
        gnd,
        Point::nm(11_050_015, 10_000_000),
        &[],
        &[],
        extra
    ));
    board.pads.clear();

    // 4. Foreign track: copper_r=300k + half_w=100k + clr=200k + extra=50k + 16 = 650_016
    let tr = Track {
        net: sig,
        layer: LayerId::TOP,
        start: Point::nm(10_000_000, 9_000_000),
        end: Point::nm(10_000_000, 11_000_000),
        width: Nm(200_000),
    };
    assert!(is_emi_via_legal(
        &board,
        gnd,
        Point::nm(10_650_016, 10_000_000),
        std::slice::from_ref(&tr),
        &[],
        extra
    ));
    assert!(!is_emi_via_legal(
        &board,
        gnd,
        Point::nm(10_650_015, 10_000_000),
        &[tr],
        &[],
        extra
    ));

    // 5. Existing vias: same-net drill = 150k + 150k + 16 = 300_016; foreign = 300k + 300k + 200k + 50k + 16 = 850_016
    let same_v = Via {
        net: gnd,
        position: Point::nm(10_000_000, 10_000_000),
        diameter: Nm(600_000),
        drill: Nm(300_000),
        start_layer: LayerId::TOP,
        end_layer: LayerId::BOTTOM,
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    assert!(is_emi_via_legal(
        &board,
        gnd,
        Point::nm(10_300_016, 10_000_000),
        &[],
        std::slice::from_ref(&same_v),
        extra
    ));
    assert!(!is_emi_via_legal(
        &board,
        gnd,
        Point::nm(10_300_015, 10_000_000),
        &[],
        std::slice::from_ref(&same_v),
        extra
    ));
    assert!(!has_same_net_via_or_tht_within(
        &board,
        gnd,
        Point::nm(10_500_000, 10_000_000),
        std::slice::from_ref(&same_v),
        500_000.0
    ));
    assert!(has_same_net_via_or_tht_within(
        &board,
        gnd,
        Point::nm(10_499_999, 10_000_000),
        &[same_v],
        500_000.0
    ));

    let foreign_v = Via {
        net: sig,
        position: Point::nm(10_000_000, 10_000_000),
        diameter: Nm(600_000),
        drill: Nm(300_000),
        start_layer: LayerId::TOP,
        end_layer: LayerId::BOTTOM,
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    assert!(is_emi_via_legal(
        &board,
        gnd,
        Point::nm(10_850_016, 10_000_000),
        &[],
        std::slice::from_ref(&foreign_v),
        extra
    ));
    assert!(!is_emi_via_legal(
        &board,
        gnd,
        Point::nm(10_850_015, 10_000_000),
        &[],
        &[foreign_v],
        extra
    ));
}

#[test]
fn adjacent_reference_layers_fallback_selects_nearest_stackup_layers() {
    // 6-layer board with GND pours on L0, L4, L5 (none on L1, L2, L3)
    let mut b = Board::builder("adj_6l", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).custom_layers(vec![
        Layer::with_role(LayerId(0), "L0", LayerRole::Signal),
        Layer::with_role(LayerId(1), "L1", LayerRole::Signal),
        Layer::with_role(LayerId(2), "L2", LayerRole::Signal),
        Layer::with_role(LayerId(3), "L3", LayerRole::Signal),
        Layer::with_role(LayerId(4), "L4", LayerRole::Signal),
        Layer::with_role(LayerId(5), "L5", LayerRole::Signal),
    ]);
    let gnd = b.add_net("GND");
    b.add_tht_pad(
        "G1",
        Point::mm(2.0, 2.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd),
    );
    let full = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0));
    b.add_zone(gnd, LayerId(0), full.clone(), Nm::from_um(250));
    b.add_zone(gnd, LayerId(4), full.clone(), Nm::from_um(250));
    b.add_zone(gnd, LayerId(5), full, Nm::from_um(250));
    let board = b.build();
    let pour = fill_zones(&board, &[], &[]).expect("fill");
    let idx = NetPourIndex::build(&board, &pour, &[gnd]);

    // For sig_idx=2 (L2): L1 and L3 have no pour, L2 has no pour -> fallback picks L0 (d=2) and L4 (d=2), NOT L5 (d=3)
    let refs_2 = adjacent_reference_layers(&board, &idx, gnd, 2, Point::mm(10.0, 10.0), 1_000_000);
    assert_eq!(refs_2, vec![LayerId(0), LayerId(4)]);

    // Now test fallback when a strictly closer layer appears AFTER a farther layer:
    // L0 (d=3) vs L5 (d=2) for sig_idx=3? Wait: L4 is immediate neighbor of L3.
    // Build 6-layer with pours only on L0 and L5, query sig_idx=3 -> L0 (d=3), then L5 (d=2 < 3) replaces L0!
    let mut b2 =
        Board::builder("adj_6l_2", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).custom_layers(vec![
            Layer::with_role(LayerId(0), "L0", LayerRole::Signal),
            Layer::with_role(LayerId(1), "L1", LayerRole::Signal),
            Layer::with_role(LayerId(2), "L2", LayerRole::Signal),
            Layer::with_role(LayerId(3), "L3", LayerRole::Signal),
            Layer::with_role(LayerId(4), "L4", LayerRole::Signal),
            Layer::with_role(LayerId(5), "L5", LayerRole::Signal),
        ]);
    let g2 = b2.add_net("GND");
    b2.add_tht_pad(
        "G1",
        Point::mm(2.0, 2.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(g2),
    );
    let full2 = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0));
    b2.add_zone(g2, LayerId(0), full2.clone(), Nm::from_um(250));
    b2.add_zone(g2, LayerId(5), full2, Nm::from_um(250));
    let board2 = b2.build();
    let pour2 = fill_zones(&board2, &[], &[]).expect("fill");
    let idx2 = NetPourIndex::build(&board2, &pour2, &[g2]);
    let refs_3 = adjacent_reference_layers(&board2, &idx2, g2, 3, Point::mm(10.0, 10.0), 1_000_000);
    assert_eq!(refs_3, vec![LayerId(5)]);
}

#[test]
fn return_path_edge_cases_exact_r_min_angles_budgets_and_dedup() {
    let (mut board, gnd) = make_dual_gnd_board(30.0, 20.0);
    // Odd diameter 700_001 nm (not multiple of 100k ring step!) -> (700_001+1)/2 = 350_001
    board.rules.via_diameter = Nm(700_001);
    board.rules.via_drill = Nm(300_000);
    board.rules.clearance = Nm(200_000);
    let sig1 = NetId(51);
    let sig2 = NetId(52);
    let sig_blind = NetId(53);
    let sig_1layer = NetId(54);

    let p1 = Point::mm(10.0, 10.0);
    let p2 = Point::mm(20.0, 10.0);
    let p_blind = Point::mm(15.0, 15.0);
    let p_1layer = Point::mm(15.0, 5.0);

    // Exact contact_r = 350_000.5 + 100_000 + 16 = 450_016.5 nm
    // Put sig1's BOTTOM track ending at exact distance 450_016 nm from p1 (must connect!),
    // and sig_1layer's BOTTOM track at distance 1_000_000 nm from p_1layer (must NOT connect!).
    let tracks = vec![
        Track {
            net: sig1,
            layer: LayerId::TOP,
            start: Point::mm(8.0, 10.0),
            end: p1,
            width: Nm(200_000),
        },
        Track {
            net: sig1,
            layer: LayerId::BOTTOM,
            start: Point::nm(p1.x.0 + 450_016, p1.y.0),
            end: Point::mm(12.0, 10.0),
            width: Nm(200_000),
        },
        Track {
            net: sig2,
            layer: LayerId::TOP,
            start: Point::mm(18.0, 10.0),
            end: p2,
            width: Nm(200_000),
        },
        Track {
            net: sig2,
            layer: LayerId::BOTTOM,
            start: p2,
            end: Point::mm(22.0, 10.0),
            width: Nm(200_000),
        },
        Track {
            net: sig_blind,
            layer: LayerId::TOP,
            start: Point::mm(13.0, 15.0),
            end: p_blind,
            width: Nm(200_000),
        },
        Track {
            net: sig_blind,
            layer: LayerId::BOTTOM,
            start: p_blind,
            end: Point::mm(17.0, 15.0),
            width: Nm(200_000),
        },
        Track {
            net: sig_1layer,
            layer: LayerId::TOP,
            start: Point::mm(13.0, 5.0),
            end: p_1layer,
            width: Nm(200_000),
        },
        Track {
            net: sig_1layer,
            layer: LayerId::BOTTOM,
            start: Point::nm(p_1layer.x.0 + 1_000_000, p_1layer.y.0),
            end: Point::mm(17.0, 5.0),
            width: Nm(200_000),
        },
    ];
    let base_vias = vec![
        Via {
            net: sig1,
            position: p1,
            diameter: Nm(700_001),
            drill: Nm(300_000),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        Via {
            net: sig2,
            position: p2,
            diameter: Nm(700_001),
            drill: Nm(300_000),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        // Blind via (end_layer != BOTTOM) -> skipped
        Via {
            net: sig_blind,
            position: p_blind,
            diameter: Nm(700_001),
            drill: Nm(300_000),
            start_layer: LayerId::TOP,
            end_layer: LayerId::TOP,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        // Single-layer connected via -> skipped
        Via {
            net: sig_1layer,
            position: p_1layer,
            diameter: Nm(700_001),
            drill: Nm(300_000),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
    ];
    let pour = fill_zones(&board, &tracks, &base_vias).expect("fill");

    // 1. max_distance <= 0 (0 and negative) and max_vias = Some(0) all return 0
    for max_distance_nm in [0, -1, -1_000_000] {
        let mut v_nonpos = base_vias.clone();
        let o_nonpos = run_emi_stitching(
            &board,
            &pour,
            &tracks,
            &mut v_nonpos,
            &EmiStitchingConfig {
                return_path: Some(ReturnPathStitchConfig {
                    max_distance: Nm(max_distance_nm),
                    max_vias: None,
                }),
                ..EmiStitchingConfig::disabled()
            },
        )
        .unwrap();
        assert_eq!(o_nonpos.return_path_vias, 0);
        assert_eq!(v_nonpos.len(), base_vias.len());
    }
    let mut v_zero = base_vias.clone();
    let o_zero_cap = run_emi_stitching(
        &board,
        &pour,
        &tracks,
        &mut v_zero,
        &EmiStitchingConfig {
            return_path: Some(ReturnPathStitchConfig {
                max_distance: Nm(2_000_000),
                max_vias: Some(0),
            }),
            ..EmiStitchingConfig::disabled()
        },
    )
    .unwrap();
    assert_eq!(o_zero_cap.return_path_vias, 0);

    // 2. Exact r_min = 350_001 + 350_001 + 200_000 + 16 = 900_018:
    // With max_distance_nm = 1_500_000 (NOT aligned with r_min!), both sig1 and sig2 MUST
    // place a via on ring 0 at exact radius r_min = 900_018 (kills sig_copper_r / cand_copper_r
    // `(d + 1) / 2` mutations AND exact angle/tie-breaker mutations!).
    let r_min = 900_018;
    let mut v_ring0 = base_vias.clone();
    let o_ring0 = run_emi_stitching(
        &board,
        &pour,
        &tracks,
        &mut v_ring0,
        &EmiStitchingConfig {
            return_path: Some(ReturnPathStitchConfig {
                max_distance: Nm(1_500_000),
                max_vias: None,
            }),
            ..EmiStitchingConfig::disabled()
        },
    )
    .unwrap();
    assert_eq!(
        o_ring0.return_path_vias, 2,
        "only sig1 and sig2 should get return-path vias"
    );
    let placed_gnd: Vec<&Via> = v_ring0.iter().filter(|v| v.net == gnd).collect();
    assert_eq!(placed_gnd.len(), 2);
    // On ring r_min = 900_018 around p2 = (20_000_000, 10_000_000), horizontal tracks block
    // angles near 0 and PI; among the 32 samples, compute the exact expected best point.
    let p2_via = placed_gnd
        .iter()
        .find(|v| v.position.distance_nm(p2) < 2_000_000.0)
        .expect("via near p2");
    let dist_p2 = p2_via.position.distance_nm(p2);
    assert!(
        (dist_p2 - r_min as f64).abs() < 0.6,
        "expected ring 0 placement at exact r_min={r_min}, got dist={dist_p2}"
    );
    // Verify exact angle & tie-breaker: on ring r_min=900_018 around p2=(20_000_000, 10_000_000),
    // k=23 has dx=-175_585, dy=-882_724 (hypot = 900_017.64 < 900_018.0), exercising both
    // cos(angle), sin(angle), exact r_min, and `total_cmp == Ordering::Less`.
    assert_eq!(
        p2_via.position,
        Point::nm(19_824_415, 9_117_276),
        "exact angle/tie-breaker must pick k=23 on ring r_min=900_018"
    );

    // 2b. Exact `d > max_dist_f` boundary (kills `>` -> `==` and `>` -> `>=`):
    // With `max_distance_nm = r_min` and vertical keepouts blocking all angles except +Y/-Y
    // (where `d == max_dist_f` EXACTLY), must still place a via at `(p2.x, p2.y - r_min)`!
    let mut board_narrow = board.clone();
    board_narrow.keepouts.push(pcb_core::Keepout {
        name: "BLK_LEFT".into(),
        rect: Rect::new(
            Point::nm(p2.x.0 - 1_500_000, p2.y.0 - 1_500_000),
            Point::nm(p2.x.0 - 400_000, p2.y.0 + 1_500_000),
        ),
        polygon: None,
        layers: pcb_core::LayerSet::All,
        restrictions: pcb_core::KeepoutRestrictions {
            tracks: false,
            vias: true,
            copper_pours: false,
        },
    });
    board_narrow.keepouts.push(pcb_core::Keepout {
        name: "BLK_RIGHT".into(),
        rect: Rect::new(
            Point::nm(p2.x.0 + 400_000, p2.y.0 - 1_500_000),
            Point::nm(p2.x.0 + 1_500_000, p2.y.0 + 1_500_000),
        ),
        polygon: None,
        layers: pcb_core::LayerSet::All,
        restrictions: pcb_core::KeepoutRestrictions {
            tracks: false,
            vias: true,
            copper_pours: false,
        },
    });
    let mut v_exact = base_vias.clone();
    let o_exact = run_emi_stitching(
        &board_narrow,
        &pour,
        &tracks,
        &mut v_exact,
        &EmiStitchingConfig {
            return_path: Some(ReturnPathStitchConfig {
                max_distance: Nm(r_min),
                max_vias: None,
            }),
            ..EmiStitchingConfig::disabled()
        },
    )
    .unwrap();
    assert!(
        v_exact
            .iter()
            .any(|v| v.net == gnd && v.position == Point::nm(p2.x.0, p2.y.0 - r_min)),
        "exact d == max_dist_f at k=24 must be accepted (placed={})",
        o_exact.return_path_vias
    );

    // 3. Global max_vias = Some(1) with rp_cfg.max_vias = None stops at 1 (kills global_placed_before + placed -> *)
    let mut v_gcap = base_vias.clone();
    let o_gcap = run_emi_stitching(
        &board,
        &pour,
        &tracks,
        &mut v_gcap,
        &EmiStitchingConfig {
            max_vias: Some(1),
            return_path: Some(ReturnPathStitchConfig {
                max_distance: Nm(2_000_000),
                max_vias: None,
            }),
            ..EmiStitchingConfig::disabled()
        },
    )
    .unwrap();
    assert_eq!(o_gcap.return_path_vias, 1);

    // 4. Sub-config rp_cfg.max_vias = Some(1) with global None stops at 1
    let mut v_scap = base_vias.clone();
    let o_scap = run_emi_stitching(
        &board,
        &pour,
        &tracks,
        &mut v_scap,
        &EmiStitchingConfig {
            max_vias: None,
            return_path: Some(ReturnPathStitchConfig {
                max_distance: Nm(2_000_000),
                max_vias: Some(1),
            }),
            ..EmiStitchingConfig::disabled()
        },
    )
    .unwrap();
    assert_eq!(o_scap.return_path_vias, 1);

    // 5. Dedup boundary: existing GND via at diagonal (1mm, 1mm) from p1 (dist = 1_414_213.562 nm)
    // with max_distance_nm = 1_414_213 -> must satisfy p1 via `max_dist_f + 1.0`!
    let mut v_dedup = base_vias.clone();
    v_dedup.push(Via {
        net: gnd,
        position: Point::nm(p1.x.0 + 1_000_000, p1.y.0 + 1_000_000),
        diameter: Nm(700_001),
        drill: Nm(300_000),
        start_layer: LayerId::TOP,
        end_layer: LayerId::BOTTOM,
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    let o_dedup = run_emi_stitching(
        &board,
        &pour,
        &tracks,
        &mut v_dedup,
        &EmiStitchingConfig {
            return_path: Some(ReturnPathStitchConfig {
                max_distance: Nm(1_414_213),
                max_vias: None,
            }),
            ..EmiStitchingConfig::disabled()
        },
    )
    .unwrap();
    assert_eq!(
        o_dedup.return_path_vias, 1,
        "p1 is already satisfied by diagonal GND via; only p2 needs one"
    );
}

#[test]
fn closed_loop_and_build_fence_loops_exact_geometry() {
    use i_overlay::i_float::int::point::IntPoint;

    // normalize_contour_start: min vertex at index 2; duplicate min keeps first occurrence
    let raw = vec![
        IntPoint::new(1000, 2000),
        IntPoint::new(1000, 0),
        IntPoint::new(0, 0),
        IntPoint::new(0, 2000),
    ];
    let norm = normalize_contour_start(&raw);
    assert_eq!(
        norm,
        vec![
            Point::nm(0, 0),
            Point::nm(0, 2000),
            Point::nm(1000, 2000),
            Point::nm(1000, 0),
        ]
    );
    let dup_min = vec![
        IntPoint::new(0, 0),
        IntPoint::new(100, 0),
        IntPoint::new(0, 0),
        IntPoint::new(0, 100),
    ];
    assert_eq!(
        normalize_contour_start(&dup_min),
        vec![
            Point::nm(0, 0),
            Point::nm(100, 0),
            Point::nm(0, 0),
            Point::nm(0, 100),
        ]
    );

    // ClosedLoop::from_contour: < 3 pts -> None; 3 zero-len pts -> None; valid triangle -> Some
    assert!(ClosedLoop::from_contour(&vec![IntPoint::new(0, 0), IntPoint::new(100, 0)]).is_none());
    assert!(
        ClosedLoop::from_contour(&vec![
            IntPoint::new(5, 5),
            IntPoint::new(5, 5),
            IntPoint::new(5, 5),
        ])
        .is_none()
    );
    let tri = ClosedLoop::from_contour(&vec![
        IntPoint::new(0, 0),
        IntPoint::new(3000, 0),
        IntPoint::new(0, 4000),
    ])
    .expect("valid triangle");
    assert!((tri.total_len - 12_000.0).abs() < 1e-6);

    // ClosedLoop::sample on rectangle (0,0)-(1000,0)-(1000,2000)-(0,2000) (total_len = 6000)
    let rect_loop = ClosedLoop::from_contour(&vec![
        IntPoint::new(0, 0),
        IntPoint::new(1000, 0),
        IntPoint::new(1000, 2000),
        IntPoint::new(0, 2000),
    ])
    .expect("rect loop");
    assert_eq!(rect_loop.sample(0.0), Point::nm(0, 0));
    assert_eq!(rect_loop.sample(500.0), Point::nm(500, 0));
    assert_eq!(rect_loop.sample(1500.0), Point::nm(1000, 500));
    assert_eq!(rect_loop.sample(3500.0), Point::nm(500, 2000));
    assert_eq!(rect_loop.sample(5000.0), Point::nm(0, 1000));
    assert_eq!(rect_loop.sample(-500.0), Point::nm(0, 500));
    // Tiny negative s wraps to exact total_len in f64; `.min(self.pts.len() - 1)` prevents OOB
    assert_eq!(rect_loop.sample(-1e-15), Point::nm(0, 0));

    // build_fence_loops with odd via_diameter = 800_001 and perimeter_offset_nm = Some(0):
    // legal_min_inset = 250_000 + 400_001 + 32 = 650_033
    let (mut board, _) = make_dual_gnd_board(20.0, 20.0);
    board.rules.via_diameter = Nm(800_001);
    board.rules.via_drill = Nm(400_000);
    board.rules.edge_clearance = Nm(250_000);
    let emi_cfg = EmiStitchingConfig::disabled();
    let fence_cfg = ViaFenceConfig {
        perimeter_offset: Some(Nm(0)),
        ..ViaFenceConfig::default()
    };
    let loops = build_fence_loops(&board, NetId(1), &emi_cfg, &fence_cfg).expect("loops");
    assert_eq!(loops.len(), 1);
    assert_eq!(
        loops[0].pts,
        vec![
            Point::nm(650_033, 650_033),
            Point::nm(19_349_967, 650_033),
            Point::nm(19_349_967, 19_349_967),
            Point::nm(650_033, 19_349_967),
        ]
    );
}

#[test]
fn fence_and_grid_edge_cases_slide_direction_dedup_and_global_budget() {
    let (mut board, gnd) = make_dual_gnd_board(20.0, 20.0);
    let sig = NetId(88);
    let pour = fill_zones(&board, &[], &[]).expect("fill");

    // Zero spacing / zero pitch / zero max_vias -> 0 placed
    let mut v = Vec::new();
    assert_eq!(
        run_emi_stitching(
            &board,
            &pour,
            &[],
            &mut v,
            &EmiStitchingConfig {
                edge_fence: Some(ViaFenceConfig {
                    spacing: Nm(0),
                    ..ViaFenceConfig::default()
                }),
                grid: Some(StitchGridConfig {
                    pitch: Nm(0),
                    ..StitchGridConfig::default()
                }),
                ..EmiStitchingConfig::disabled()
            }
        )
        .unwrap()
        .total_placed(),
        0
    );
    assert_eq!(
        run_emi_stitching(
            &board,
            &pour,
            &[],
            &mut v,
            &EmiStitchingConfig {
                edge_fence: Some(ViaFenceConfig {
                    max_vias: Some(0),
                    ..ViaFenceConfig::default()
                }),
                grid: Some(StitchGridConfig {
                    max_vias: Some(0),
                    ..StitchGridConfig::default()
                }),
                ..EmiStitchingConfig::disabled()
            }
        )
        .unwrap()
        .total_placed(),
        0
    );

    // Global budget across fence (max 2) + grid with global max 3 -> grid places EXACTLY 1
    // (kills global_placed_before + placed -> * in run_stitch_grid_pass!)
    let mut v_combo = Vec::new();
    let o_combo = run_emi_stitching(
        &board,
        &pour,
        &[],
        &mut v_combo,
        &EmiStitchingConfig {
            max_vias: Some(3),
            edge_fence: Some(ViaFenceConfig {
                max_vias: Some(2),
                ..ViaFenceConfig::default()
            }),
            grid: Some(StitchGridConfig {
                pitch: Nm(5_000_000),
                pattern: GridPattern::Orthogonal,
                max_vias: None,
            }),
            ..EmiStitchingConfig::disabled()
        },
    )
    .unwrap();
    assert_eq!(o_combo.fence_vias, 2);
    assert_eq!(o_combo.grid_vias, 1);

    // Fence negative slide & slid-point dedup using uniform closed-loop subdivision:
    // Block nominal station k=1 AND all +delta up to +max_slide with a foreign track,
    // so fence MUST slide in the NEGATIVE (-delta) direction!
    let fence_cfg = ViaFenceConfig {
        spacing: Nm(3_000_000),
        perimeter_offset: None,
        include_cutouts: false,
        max_vias: None,
    };
    let emi_cfg = EmiStitchingConfig {
        edge_fence: Some(fence_cfg.clone()),
        ..EmiStitchingConfig::disabled()
    };
    let loops = build_fence_loops(&board, NetId(1), &emi_cfg, &fence_cfg).expect("loops");
    let (_, effective_step, max_slide, dedup_r) =
        fence_loop_subdivision(loops[0].total_len, fence_cfg.spacing.0 as f64).expect("subdiv");
    let nom_k1 = loops[0].sample(effective_step);
    let pos_k1 = loops[0].sample(effective_step + 400_000.0);
    // Foreign track covering [nom_k1, nom_k1 + 0.8mm] blocks delta=0 and all +delta!
    let blocker = vec![Track {
        net: sig,
        layer: LayerId::TOP,
        start: nom_k1,
        end: Point::nm(pos_k1.x.0 + 400_000, pos_k1.y.0),
        width: Nm(200_000),
    }];
    // Existing same-net via at s = 3*effective_step + 0.6*effective_step (> dedup_r)
    let nom_k3 = loops[0].sample(3.0 * effective_step);
    let nearby_ok = loops[0].sample(3.6 * effective_step);
    let mut vias_slide = vec![Via {
        net: gnd,
        position: nearby_ok,
        diameter: board.rules.via_diameter,
        drill: board.rules.via_drill,
        start_layer: LayerId::TOP,
        end_layer: LayerId::BOTTOM,
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    }];
    let _ = run_emi_stitching(&board, &pour, &blocker, &mut vias_slide, &emi_cfg).expect("slide");

    // Must have placed a via in the NEGATIVE (-X) direction from nom_k1, within max_slide!
    assert!(
        vias_slide.iter().any(|v| {
            v.position.y == nom_k1.y
                && v.position.x.0 < nom_k1.x.0
                && ((nom_k1.x.0 - v.position.x.0) as f64) <= max_slide + 1.0
        }),
        "expected fence via slid in negative direction within effective_step/4 of nom_k1"
    );
    // Must have placed a via at exact nom_k3 (0.6*effective_step > dedup_r from nearby_ok)
    assert!(
        vias_slide.iter().any(|v| v.position == nom_k3),
        "station 0.6*effective_step from existing via must NOT be deduped when dedup_r = 0.5*effective_step"
    );

    // Also test slid-point dedup (delta != 0.0 && has_same_net_contact_within):
    // Block exact nom_k2 with a tiny foreign pad, and put an existing same-net via at
    // s = 2*effective_step + dedup_r + 100um (so nom_k2 is NOT deduped at delta=0, while
    // +delta moves closer than dedup_r -> MUST be deduped so it slides to -delta instead!).
    let nom_k2 = loops[0].sample(2.0 * effective_step);
    let dedup_v_pos = loops[0].sample(2.0 * effective_step + dedup_r + 100_000.0);
    board.pads.push(pcb_core::Pad {
        id: pcb_core::PadId(99),
        name: "TINY".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: nom_k2,
        copper_offset: pcb_core::Point::ORIGIN,
        shape: pcb_core::PadShape::Circle {
            diameter: Nm(100_000),
        },
        rotation_mdeg: 0,
        drill: None,
        layers: pcb_core::LayerSet::Single(LayerId::TOP),
        net: Some(sig),
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    let pour2 = fill_zones(&board, &[], &[]).expect("fill");
    let mut vias_sd = vec![Via {
        net: gnd,
        position: dedup_v_pos,
        diameter: board.rules.via_diameter,
        drill: board.rules.via_drill,
        start_layer: LayerId::TOP,
        end_layer: LayerId::BOTTOM,
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    }];
    let _ = run_emi_stitching(&board, &pour2, &[], &mut vias_sd, &emi_cfg).expect("slid dedup");
    // Every placed via must respect dedup_r from dedup_v_pos!
    for placed_v in &vias_sd[1..] {
        assert!(
            placed_v.position.distance_nm(dedup_v_pos) >= dedup_r - 1.0,
            "slid fence via must respect effective_step/2 dedup against existing same-net via"
        );
    }

    // Positive-slide preference (+delta before -delta), intermediate slide step (< max_slide),
    // and max_slide = effective_step * 0.25 cap (wide blocker > ±max_slide must NOT slide past):
    let nom_k4 = loops[0].sample(4.0 * effective_step);
    let wide_blk = vec![
        // Wide blocker centered on nom_k4 covering [-0.8mm, +0.8mm] -> blocks entire ±max_slide!
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::nm(nom_k4.x.0 - 800_000, nom_k4.y.0),
            end: Point::nm(nom_k4.x.0 + 800_000, nom_k4.y.0),
            width: Nm(200_000),
        },
    ];
    // Tiny 100um pad on nom_k2 (already in `board.pads`) has NO dedup via now ->
    // both +delta and -delta are legal, and +delta MUST win at an intermediate step < 650um!
    let mut vias_pref = Vec::new();
    let _ = run_emi_stitching(&board, &pour2, &wide_blk, &mut vias_pref, &emi_cfg).expect("pref");
    let slid_k2 = vias_pref
        .iter()
        .min_by(|a, b| {
            a.position
                .distance_nm(nom_k2)
                .total_cmp(&b.position.distance_nm(nom_k2))
        })
        .expect("slid via near nom_k2");
    assert!(
        slid_k2.position.x.0 > nom_k2.x.0,
        "symmetric blocker must prefer +delta over -delta (got {:?} vs nom {:?})",
        slid_k2.position,
        nom_k2
    );
    let slid_k2_dist = slid_k2.position.distance_nm(nom_k2);
    assert!(
        slid_k2_dist < 650_000.0,
        "intermediate slide step must place closer than max_slide={max_slide}, got {slid_k2_dist}"
    );
    // Wide blocker at nom_k4 must prevent ANY via within 1.4mm of nom_k4 (kills max_slide * 0.25 -> + 0.25!)
    assert!(
        vias_pref
            .iter()
            .all(|v| v.position.distance_nm(nom_k4) > 1_400_000.0),
        "wide ±0.8mm blocker must not be bypassed by sliding past effective_step/4={max_slide}"
    );

    // Single-layer coverage rejection in run_via_fence_pass (kills covered_layer_count < 2 -> > 2):
    let mut b_half = Board::builder("half_pour", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let gh = b_half.add_net("GND");
    b_half.add_tht_pad(
        "G1",
        Point::mm(3.0, 10.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gh),
    );
    // TOP pour covers only x=0.4..10.0; BOTTOM pour covers full x=0.4..19.6
    b_half.add_zone(
        gh,
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(0.4, 0.4, 10.0, 19.6)),
        Nm::from_um(250),
    );
    b_half.add_zone(
        gh,
        LayerId::BOTTOM,
        Polygon::from_rect(Rect::from_mm(0.4, 0.4, 19.6, 19.6)),
        Nm::from_um(250),
    );
    let board_half = b_half.build();
    let pour_half = fill_zones(&board_half, &[], &[]).expect("fill");
    let mut vias_half = Vec::new();
    let _ =
        run_emi_stitching(&board_half, &pour_half, &[], &mut vias_half, &emi_cfg).expect("half");
    assert!(!vias_half.is_empty());
    assert!(
        vias_half.iter().all(|v| v.position.x.0 <= 10_000_000),
        "fence must not place vias where only 1 layer has pour coverage"
    );
}

#[test]
fn build_fence_loops_handles_extreme_perimeter_offset_without_overflow() {
    let mut b = Board::builder("fence_overflow", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let _ = b.add_net("GND");
    let board = b.build();

    let emi_cfg = EmiStitchingConfig::disabled();
    let fence_cfg = ViaFenceConfig {
        perimeter_offset: Some(Nm(i64::MAX)),
        ..ViaFenceConfig::default()
    };
    let loops = build_fence_loops(&board, NetId(1), &emi_cfg, &fence_cfg).expect("no overflow");
    assert!(loops.is_empty());
}

#[test]
fn return_path_accepts_reversed_through_via_and_ignores_invalid_track_layers() {
    let (board, gnd) = make_dual_gnd_board(24.0, 20.0);
    let sig = NetId(55);
    let sig_pos = Point::mm(12.0, 10.0);
    let tracks = vec![
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(9.0, 10.0),
            end: sig_pos,
            width: Nm::from_um(250),
        },
        Track {
            net: sig,
            layer: LayerId::BOTTOM,
            start: sig_pos,
            end: Point::mm(15.0, 10.0),
            width: Nm::from_um(250),
        },
        // Invalid layer track should be ignored cleanly.
        Track {
            net: sig,
            layer: LayerId(99),
            start: sig_pos,
            end: Point::mm(12.0, 13.0),
            width: Nm::from_um(250),
        },
    ];
    // Reversed Through-Via: start_layer = BOTTOM, end_layer = TOP!
    let mut vias = vec![Via {
        net: sig,
        position: sig_pos,
        diameter: board.rules.via_diameter,
        drill: board.rules.via_drill,
        start_layer: LayerId::BOTTOM,
        end_layer: LayerId::TOP,
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    }];
    let pour = fill_zones(&board, &tracks, &vias).expect("fill");
    let cfg = EmiStitchingConfig {
        return_path: Some(ReturnPathStitchConfig::default()),
        ..EmiStitchingConfig::disabled()
    };
    let out = run_emi_stitching(&board, &pour, &tracks, &mut vias, &cfg).expect("emi");
    assert_eq!(
        out.return_path_vias, 1,
        "reversed Through-Via (start=BOTTOM, end=TOP) must receive a Return-Path Via"
    );
    let gnd_via = vias.iter().find(|v| v.net == gnd).expect("placed GND via");
    assert!(gnd_via.position.distance_nm(sig_pos) <= 2_000_000.0);
}

#[test]
fn dedup_honors_pad_connection_none_via_spans_unflashed_tht_and_clipped_spokes() {
    // 4-layer stackup: L0(F.Cu) GND, L1(In1.Cu) GND, L2(In2.Cu) Signal, L3(B.Cu) GND
    // Tests:
    // 1. THT pad with PadConnection::None does NOT contact live pours -> MUST NOT deduplicate
    //    Pass 1 (Return-Path), Pass 2 (Fence), or Pass 3 (Grid)!
    // 2. Blind GND via spanning L0..L1 only contacts {L0, L1}, NOT L3 -> MUST NOT deduplicate
    //    a Pass 1 jump between L1 and L3, nor Pass 3 grid site covering {L0, L1, L3}!
    // 3. Unflashed THT pad solid-flooded on L0/L1/L3 DOES make Electrical Contact -> DOES deduplicate!
    // 4. THT pad with Thermal spokes completely clipped on L3 (via copper-pour keepout) contacts
    //    only {L0, L1} -> MUST NOT deduplicate a Pass 3 site covering {L0, L1, L3}!
    let mut b =
        Board::builder("dedup_sound", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
            Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
        ]);
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");

    // Anchor live THT pad far at (2, 2) so all 3 GND pours are live.
    b.add_tht_pad(
        "G_ANCHOR",
        Point::mm(2.0, 2.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd),
    );

    let full = Polygon::from_rect(Rect::from_mm(0.4, 0.4, 29.6, 19.6));
    for layer in [LayerId(0), LayerId(1), LayerId(3)] {
        let mut zo = pcb_core::ZoneOutline::new(gnd, layer, full.clone(), Nm::from_um(250));
        zo.pad_connection = pcb_core::PadConnection::Solid;
        b.add_zone_outline(zo);
    }
    let mut board = b.build();

    // Pad A at (10, 10): GND THT with PadConnection::None (Anti-Pad carved on all 3 layers!).
    board.pads.push(pcb_core::Pad {
        id: pcb_core::PadId(10),
        name: "G_NONE".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(10.0, 10.0),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: pcb_core::PadShape::Circle {
            diameter: Nm::from_mm(1.0),
        },
        rotation_mdeg: 0,
        drill: Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.5))),
        layers: pcb_core::LayerSet::All,
        net: Some(gnd),
        zone_connect: Some(pcb_core::PadConnection::None),
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });

    // Pad B at (20, 10): Unflashed GND THT (flashed on L0 only, drill pierces L1 & L3 with Solid flood!).
    board.pads.push(pcb_core::Pad {
        id: pcb_core::PadId(11),
        name: "G_UNFLASHED".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(20.0, 10.0),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: pcb_core::PadShape::Circle {
            diameter: Nm::from_mm(1.0),
        },
        rotation_mdeg: 0,
        drill: Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.5))),
        layers: pcb_core::LayerSet::Single(LayerId(0)),
        net: Some(gnd),
        zone_connect: Some(pcb_core::PadConnection::Solid),
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });

    // Pad C at (25, 10): GND THT with Thermal spokes clipped on L3 by a local copper_pours keepout.
    board.pads.push(pcb_core::Pad {
        id: pcb_core::PadId(12),
        name: "G_CLIPPED".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(25.0, 10.0),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: pcb_core::PadShape::Circle {
            diameter: Nm::from_mm(1.0),
        },
        rotation_mdeg: 0,
        drill: Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.5))),
        layers: pcb_core::LayerSet::All,
        net: Some(gnd),
        zone_connect: Some(pcb_core::PadConnection::Thermal),
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    board.keepouts.push(pcb_core::Keepout {
        name: "CLIP_L3".into(),
        rect: Rect::from_mm(24.2, 9.2, 25.8, 10.8),
        polygon: None,
        layers: pcb_core::LayerSet::Single(LayerId(3)),
        restrictions: pcb_core::KeepoutRestrictions {
            tracks: false,
            vias: false,
            copper_pours: true,
        },
    });

    // Signal Through-Via at (10.0, 11.4) near G_NONE (dist 1.4 mm < 2.0 mm): jumps F.Cu(0)->B.Cu(3).
    let sig_pos = Point::mm(10.0, 11.4);
    // Blind GND via at (15.0, 10.0) spanning L0..L1 ONLY (misses L3!).
    let blind_pos = Point::mm(15.0, 10.0);
    let tracks = vec![
        Track {
            net: sig,
            layer: LayerId(0),
            start: Point::mm(8.0, 11.4),
            end: sig_pos,
            width: Nm::from_um(250),
        },
        Track {
            net: sig,
            layer: LayerId(3),
            start: sig_pos,
            end: Point::mm(12.0, 11.4),
            width: Nm::from_um(250),
        },
    ];
    let base_vias = vec![
        Via {
            net: sig,
            position: sig_pos,
            diameter: board.rules.via_diameter,
            drill: board.rules.via_drill,
            start_layer: LayerId(0),
            end_layer: LayerId(3),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        Via {
            net: gnd,
            position: blind_pos,
            diameter: board.rules.via_diameter,
            drill: board.rules.via_drill,
            start_layer: LayerId(0),
            end_layer: LayerId(1),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
    ];
    let pour = fill_zones(&board, &tracks, &base_vias).expect("fill");

    // Verify ContactMaskTable precomputation directly:
    let pour_index = NetPourIndex::build(&board, &pour, &[gnd]);
    let masks = ContactMaskTable::build(&board, &base_vias, &pour_index);
    // Blind via contacts L0 & L1 only (count == 2, does NOT contact L3).
    let mut mask_all3 = LayerMask::default();
    mask_all3.insert(0);
    mask_all3.insert(1);
    mask_all3.insert(3);
    assert_eq!(masks.via_masks[1].count(), 2);
    assert!(!masks.via_masks[1].contains_all(&mask_all3));
    // Pad A (G_NONE) has 0 live-pour contacts!
    let idx_none = board.pads.iter().position(|p| p.name == "G_NONE").unwrap();
    assert_eq!(masks.pad_masks[idx_none].count(), 0);
    // Pad B (G_UNFLASHED) contacts all 3 layers via solid-flood barrel!
    let idx_unfl = board
        .pads
        .iter()
        .position(|p| p.name == "G_UNFLASHED")
        .unwrap();
    assert!(masks.pad_masks[idx_unfl].contains_all(&mask_all3));
    // Pad C (G_CLIPPED) contacts L0 & L1 only (L3 clipped by keepout)!
    let idx_clip = board
        .pads
        .iter()
        .position(|p| p.name == "G_CLIPPED")
        .unwrap();
    assert_eq!(masks.pad_masks[idx_clip].count(), 2);
    assert!(!masks.pad_masks[idx_clip].contains_all(&mask_all3));

    // Pass 1 (Return-Path): G_NONE is 1.4 mm from sig_pos, but has 0 contacts -> MUST still place!
    let mut vias_rp = base_vias.clone();
    let out_rp = run_emi_stitching(
        &board,
        &pour,
        &tracks,
        &mut vias_rp,
        &EmiStitchingConfig {
            return_path: Some(ReturnPathStitchConfig::default()),
            ..EmiStitchingConfig::disabled()
        },
    )
    .expect("rp");
    assert_eq!(
        out_rp.return_path_vias, 1,
        "PadConnection::None THT pad must not deduplicate Return-Path Via"
    );

    // Pass 3 (Orthogonal 5mm grid):
    // - Site (15, 10) is offset to (15, 11)? Check lattice (15, 10) vs (15, 5):
    //   Put blind via at (15.0, 11.2) (1.2 mm from lattice (15, 10), < 2.5 mm dedup_r):
    //   blind via only covers {L0, L1} while (15, 10) covers {L0, L1, L3} -> (15, 10) MUST be placed!
    // - Unflashed THT at (20, 10) covers {L0, L1, L3} -> lattice (20, 10) is deduped (and drill-occupied),
    //   and if we shift G_UNFLASHED to (20.0, 11.2), lattice (20, 10) IS deduplicated!
    let mut board_grid = board.clone();
    board_grid
        .pads
        .iter_mut()
        .find(|p| p.name == "G_NONE")
        .unwrap()
        .position = Point::mm(10.0, 11.2);
    board_grid
        .pads
        .iter_mut()
        .find(|p| p.name == "G_UNFLASHED")
        .unwrap()
        .position = Point::mm(20.0, 11.2);
    board_grid
        .pads
        .iter_mut()
        .find(|p| p.name == "G_CLIPPED")
        .unwrap()
        .position = Point::mm(25.0, 11.2);
    board_grid.keepouts[0].rect = Rect::from_mm(24.2, 10.4, 25.8, 12.0);
    let base_grid_vias = vec![Via {
        net: gnd,
        position: Point::mm(15.0, 11.2),
        diameter: board.rules.via_diameter,
        drill: board.rules.via_drill,
        start_layer: LayerId(0),
        end_layer: LayerId(1),
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    }];
    let pour_grid = fill_zones(&board_grid, &[], &base_grid_vias).expect("fill grid");
    let mut vias_grid = base_grid_vias;
    let _ = run_emi_stitching(
        &board_grid,
        &pour_grid,
        &[],
        &mut vias_grid,
        &EmiStitchingConfig {
            grid: Some(StitchGridConfig {
                pitch: Nm(5_000_000),
                pattern: GridPattern::Orthogonal,
                max_vias: None,
            }),
            ..EmiStitchingConfig::disabled()
        },
    )
    .expect("grid");
    assert!(
        vias_grid
            .iter()
            .any(|v| v.position == Point::mm(10.0, 10.0)),
        "PadConnection::None THT pad 1.2mm away must NOT dedup lattice (10, 10)"
    );
    assert!(
        vias_grid
            .iter()
            .any(|v| v.position == Point::mm(15.0, 10.0)),
        "blind via missing L3 1.2mm away must NOT dedup lattice (15, 10)"
    );
    assert!(
        !vias_grid
            .iter()
            .any(|v| v.position == Point::mm(20.0, 10.0)),
        "unflashed THT solid-flooded on all 3 layers 1.2mm away MUST dedup lattice (20, 10)"
    );
    assert!(
        vias_grid
            .iter()
            .any(|v| v.position == Point::mm(25.0, 10.0)),
        "clipped-spoke THT missing L3 1.2mm away must NOT dedup lattice (25, 10)"
    );
}

#[test]
fn via_fence_uniform_subdivision_closes_seam_gap_and_handles_single_station_loop() {
    // 1. Seam gap closure on an unobstructed 20x20 mm dual-GND perimeter with spacing = 3.0 mm:
    //    Place the live anchor THT pad at the center (10, 10) so no perimeter station is
    //    deduplicated by a nearby pad. Every consecutive pair of fence vias around the
    //    perimeter (including wrap-around between last and first!) must have Euclidean
    //    distance <= spacing_nm + 1 um!
    let mut b = Board::builder("seam_closure", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let gnd = b.add_net("GND");
    b.add_tht_pad(
        "G_CENTER",
        Point::mm(10.0, 10.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd),
    );
    let zone_poly = Polygon::from_rect(Rect::from_mm(0.4, 0.4, 19.6, 19.6));
    b.add_zone(gnd, LayerId::TOP, zone_poly.clone(), Nm::from_um(250));
    b.add_zone(gnd, LayerId::BOTTOM, zone_poly, Nm::from_um(250));
    let board = b.build();

    let pour = fill_zones(&board, &[], &[]).expect("fill");
    let fence_cfg = ViaFenceConfig {
        spacing: Nm(3_000_000),
        perimeter_offset: None,
        include_cutouts: false,
        max_vias: None,
    };
    let emi_cfg = EmiStitchingConfig {
        edge_fence: Some(fence_cfg.clone()),
        ..EmiStitchingConfig::disabled()
    };
    let loops = build_fence_loops(&board, NetId(1), &emi_cfg, &fence_cfg).expect("loops");
    let (n, eff_step, _, _) =
        fence_loop_subdivision(loops[0].total_len, 3_000_000.0).expect("subdiv");
    assert!(n >= 24 && eff_step <= 3_000_000.0);

    let mut vias = Vec::new();
    let out = run_emi_stitching(&board, &pour, &[], &mut vias, &emi_cfg).expect("fence");
    assert_eq!(
        out.fence_vias, n,
        "unobstructed uniform closed loop must place all {n} stations with zero seam gap"
    );
    for i in 0..vias.len() {
        let next = (i + 1) % vias.len();
        let d = vias[i].position.distance_nm(vias[next].position);
        assert!(
            d <= 3_000_000.0 + 1_000.0,
            "wrap-around/adjacent fence gap between via {i} and {next} exceeded spacing_nm: {:.3} mm",
            d / 1_000_000.0
        );
    }

    // 2. Single-station tiny loop (n == 1) uses dedup_r = spacing / 2:
    let (n1, eff1, slide1, dedup1) =
        fence_loop_subdivision(1_200_000.0, 3_000_000.0).expect("n==1");
    assert_eq!(n1, 1);
    assert!((eff1 - 1_200_000.0).abs() < 1e-6);
    assert!((slide1 - 300_000.0).abs() < 1e-6);
    assert!((dedup1 - 1_500_000.0).abs() < 1e-6);
    assert!(fence_loop_subdivision(f64::NAN, 3_000_000.0).is_none());
    assert!(fence_loop_subdivision(0.0, 3_000_000.0).is_none());
    assert!(fence_loop_subdivision(usize::MAX as f64, 1.0).is_none());
    assert!(fence_loop_subdivision(1e30, 1.0).is_none());

    // 3. Exact alternating slide deltas order: 0, +1/8, -1/8, +2/8, -2/8, ..., +1, -1
    let deltas = fence_slide_deltas(800_000.0);
    assert_eq!(deltas[0], 0.0);
    for step in 1..=FENCE_SLIDE_STEPS {
        let expected = 100_000.0 * (step as f64);
        assert!((deltas[2 * step - 1] - expected).abs() < 1e-6);
        assert!((deltas[2 * step] + expected).abs() < 1e-6);
    }
}

#[test]
fn layer_mask_supports_more_than_64_layers() {
    let mut a = LayerMask::default();
    a.insert(0);
    a.insert(63);
    a.insert(64); // bit_idx=0 -> word=0, bit=0
    a.insert(65); // bit_idx=1 -> word=0, bit=1 (kills / -> % and / -> *)
    a.insert(130); // bit_idx=66 -> word=1, bit=2 (kills - -> +)
    assert_eq!(a.count(), 5);
    assert_eq!(a.low, 1u64 | (1u64 << 63));
    assert_eq!(a.high, vec![0b11u64, 1u64 << 2]);

    let mut req = LayerMask::default();
    req.insert(63);
    req.insert(130);
    assert!(a.contains_all(&req));
    assert!(a.intersects(&req));

    req.insert(131);
    assert!(!a.contains_all(&req));
    assert!(a.intersects(&req));

    let mut disjoint = LayerMask::default();
    disjoint.insert(66);
    disjoint.insert(131);
    assert!(!a.intersects(&disjoint));
}

#[test]
fn contact_mask_and_pass1_pass2_edge_predicates_are_exact() {
    // 1. ContactMaskTable::build: invalid via layer & inside-bbox-but-outside-L-notch via
    //    must both produce empty contact masks.
    let (board2, gnd2) = make_dual_gnd_board(20.0, 20.0);
    let l_shape = pcb_core::FilledPolygon::new(
        Polygon::new(vec![
            Point::mm(2.0, 2.0),
            Point::mm(10.0, 2.0),
            Point::mm(10.0, 6.0),
            Point::mm(6.0, 6.0),
            Point::mm(6.0, 10.0),
            Point::mm(2.0, 10.0),
        ]),
        Vec::new(),
    );
    let synth_pour = PourResult {
        zones: vec![
            pcb_core::FilledZone {
                net: gnd2,
                layer: LayerId::TOP,
                polygons: vec![l_shape.clone()],
                clearance: None,
                kind: FilledZoneKind::Pour,
            },
            pcb_core::FilledZone {
                net: gnd2,
                layer: LayerId::BOTTOM,
                polygons: vec![l_shape],
                clearance: None,
                kind: FilledZoneKind::Pour,
            },
        ],
        ..PourResult::default()
    };
    let pidx = NetPourIndex::build(&board2, &synth_pour, &[gnd2]);
    let test_vias = vec![
        // Inside L-shape bbox (2..10, 2..10) but in the empty notch at (8, 8):
        Via {
            net: gnd2,
            position: Point::mm(8.0, 8.0),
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
        // Invalid layer LayerId(99) at (4, 4) inside L-shape:
        Via {
            net: gnd2,
            position: Point::mm(4.0, 4.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId::TOP,
            end_layer: LayerId(99),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
    ];
    let masks = ContactMaskTable::build(&board2, &test_vias, &pidx);
    assert_eq!(
        masks.via_masks[0].count(),
        0,
        "via inside polygon bbox notch must not count as contacting"
    );
    assert_eq!(
        masks.via_masks[1].count(),
        0,
        "via with invalid end_layer must not count as contacting"
    );

    // 2. Pass 1 dedup (`intersects(a) && intersects(b)`) & candidate site check
    //    (`!intersects(a) || !intersects(b)`):
    //    4-layer board: L0(Signal), L1(Power GND full), L2(Signal), L3(Signal GND right-half x>=10.6).
    //    Signal via at (10.0, 10.0) jumps L0->L3 (ref_a={L1}, ref_b={L3}).
    //    - Blind GND via at (10.0, 11.2) spans L0..L1 ONLY (touches ref_a={L1}, NOT ref_b={L3}):
    //      must NOT deduplicate the Return-Path Via!
    //    - Candidate points on the left (x < 10.6) touch ONLY ref_a={L1}, NOT ref_b={L3}, so
    //      the placed Return-Path Via MUST land on the right (x >= 10.6) where BOTH layers exist!
    let mut b4 =
        Board::builder("rp_asym", Rect::from_mm(0.0, 0.0, 24.0, 20.0)).custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
            Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
        ]);
    let gnd4 = b4.add_net("GND");
    let sig4 = b4.add_net("SIG");
    b4.add_tht_pad(
        "G1",
        Point::mm(18.0, 10.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd4),
    );
    b4.add_zone(
        gnd4,
        LayerId(1),
        Polygon::from_rect(Rect::from_mm(0.4, 0.4, 23.6, 19.6)),
        Nm::from_um(250),
    );
    b4.add_zone(
        gnd4,
        LayerId(3),
        Polygon::from_rect(Rect::from_mm(10.6, 0.4, 23.6, 19.6)),
        Nm::from_um(250),
    );
    let board4 = b4.build();
    let sig_pt = Point::mm(10.0, 10.0);
    let tracks4 = vec![
        Track {
            net: sig4,
            layer: LayerId(0),
            start: Point::mm(7.0, 10.0),
            end: sig_pt,
            width: Nm::from_um(250),
        },
        Track {
            net: sig4,
            layer: LayerId(3),
            start: sig_pt,
            end: Point::mm(10.0, 13.0),
            width: Nm::from_um(250),
        },
    ];
    let mut vias4 = vec![
        Via {
            net: sig4,
            position: sig_pt,
            diameter: board4.rules.via_diameter,
            drill: board4.rules.via_drill,
            start_layer: LayerId(0),
            end_layer: LayerId(3),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        // Blind GND via 1.2mm away touching L1 ONLY (not L3!):
        Via {
            net: gnd4,
            position: Point::mm(10.0, 8.8),
            diameter: board4.rules.via_diameter,
            drill: board4.rules.via_drill,
            start_layer: LayerId(0),
            end_layer: LayerId(1),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
    ];
    let pour4 = fill_zones(&board4, &tracks4, &vias4).expect("fill4");
    let out4 = run_emi_stitching(
        &board4,
        &pour4,
        &tracks4,
        &mut vias4,
        &EmiStitchingConfig {
            return_path: Some(ReturnPathStitchConfig::default()),
            ..EmiStitchingConfig::disabled()
        },
    )
    .expect("rp4");
    assert_eq!(
        out4.return_path_vias, 1,
        "blind via touching only ref_mask_a must NOT dedup Pass 1"
    );
    let placed_rp = vias4.last().unwrap();
    assert!(
        placed_rp.position.x >= Nm::from_mm(10.6),
        "Return-Path Via must touch BOTH ref_mask_a and ref_mask_b, got {:?}",
        placed_rp.position
    );

    // 3. Pass 2 nominal_pt branch checks (`nom_mask.count() >= 2` vs local gap `m.count() >= 2`):
    //    3-layer board (L0, L1, L2 all GND pours).
    //    - Near station k=1 (3-layer pour), place a blind L0..L1 via 0.8mm away:
    //      nom_mask has 3 layers, blind via only has 2 -> MUST NOT dedup station k=1!
    //    - On station k=3, place a tiny copper_pours keepout so nominal_pt sits in a 0-layer
    //      local gap (`nom_mask.count() == 0 < 2`), while a full 3-layer GND via sits 0.9mm away
    //      from nominal_pt (within dedup_r): `m.count() >= 2` is true so station k=3 MUST skip
    //      sliding (placing NO via within 1.4mm of nominal_pt)!
    let mut b3 =
        Board::builder("fence_masks", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
        ]);
    let gnd3 = b3.add_net("GND");
    b3.add_tht_pad(
        "G_CTR",
        Point::mm(10.0, 10.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd3),
    );
    let full3 = Polygon::from_rect(Rect::from_mm(0.4, 0.4, 19.6, 19.6));
    for lid in [LayerId(0), LayerId(1), LayerId(2)] {
        b3.add_zone(gnd3, lid, full3.clone(), Nm::from_um(250));
    }
    let mut board3 = b3.build();
    let fence_cfg3 = ViaFenceConfig::default();
    let emi_cfg3 = EmiStitchingConfig {
        edge_fence: Some(fence_cfg3.clone()),
        ..EmiStitchingConfig::disabled()
    };
    let loops3 = build_fence_loops(&board3, NetId(1), &emi_cfg3, &fence_cfg3).expect("loops3");
    let (_, eff3, _, _) =
        fence_loop_subdivision(loops3[0].total_len, fence_cfg3.spacing.0 as f64).expect("subdiv3");
    let nom1 = loops3[0].sample(eff3);
    let nom3 = loops3[0].sample(3.0 * eff3);

    // Local copper-pour-only keepout right on nom3 (0.3mm wide -> slides within ±0.73mm still land in copper!)
    board3.keepouts.push(pcb_core::Keepout {
        name: "GAP_NOM3".into(),
        rect: Rect::from_center_size(nom3, Nm::from_um(300), Nm::from_um(300)),
        polygon: None,
        layers: pcb_core::LayerSet::All,
        restrictions: pcb_core::KeepoutRestrictions {
            tracks: false,
            vias: false,
            copper_pours: true,
        },
    });

    let blind_near_nom1 = Via::standard(
        gnd3,
        Point::nm(nom1.x.0, nom1.y.0 + 800_000),
        board3.rules.via_diameter,
        board3.rules.via_drill,
        LayerId(0),
        LayerId(1), // misses LayerId(2)!
    );
    // Place `full_near_nom3` at 1.3 mm along -X from `nom3` (< dedup_r ≈ 1.472 mm so `nom3`
    // is satisfied, while sliding +X by +0.5 mm moves to 1.8 mm > dedup_r!). Thus if the
    // local-gap `m.count() >= 2` predicate fails, station k=3 slides +X and places a via!
    let full_near_nom3 = Via::standard(
        gnd3,
        Point::nm(nom3.x.0 - 1_300_000, nom3.y.0),
        board3.rules.via_diameter,
        board3.rules.via_drill,
        LayerId(0),
        LayerId(2), // covers all 3 layers!
    );
    let mut vias3 = vec![blind_near_nom1, full_near_nom3];
    let pour3 = fill_zones(&board3, &[], &vias3).expect("fill3");
    let _ = run_emi_stitching(&board3, &pour3, &[], &mut vias3, &emi_cfg3).expect("fence3");
    let added3 = &vias3[2..];
    assert!(
        added3.iter().any(|v| v.position == nom1),
        "2-layer blind via near 3-layer nom1 must NOT dedup station k=1"
    );
    assert!(
        added3
            .iter()
            .all(|v| v.position.distance_nm(nom3) > 1_200_000.0),
        "full 3-layer via within dedup_r of local-gap nom3 MUST skip sliding at station k=3"
    );
}

// =============================================================================
// Pass 4: Sparse-Board Stitching Via Floor Tests (ADR-0010 / #419)
// =============================================================================

#[test]
fn default_emi_config_places_sparse_floor_vias_with_5mm_spacing() {
    let (board, gnd) = make_dual_gnd_board(25.0, 25.0);
    let pour = fill_zones(&board, &[], &[]).expect("fill");
    let mut vias = Vec::new();
    let out = run_emi_stitching(
        &board,
        &pour,
        &[],
        &mut vias,
        &EmiStitchingConfig::default(),
    )
    .expect("default emi");

    assert_eq!(out.return_path_vias, 0);
    assert_eq!(out.fence_vias, 0);
    assert_eq!(out.grid_vias, 0);
    assert_eq!(out.sparse_floor_vias, 4);
    assert_eq!(vias.len(), 4);

    let top = board.top_layer().unwrap();
    let bot = board.bottom_layer().unwrap();
    for v in &vias {
        assert_eq!(v.net, gnd);
        assert!(v.is_through(top, bot));
    }
    // Pairwise separation must satisfy default 5.0 mm min_spacing on a spacious board.
    for i in 0..vias.len() {
        for j in (i + 1)..vias.len() {
            let d = vias[i].position.distance_nm(vias[j].position);
            assert!(
                d >= 4_999_000.0,
                "expected >= 5.0 mm spacing between floor vias {i} and {j}, got {:.3} mm",
                d / 1_000_000.0
            );
        }
    }

    let final_pour = fill_zones(&board, &[], &vias).expect("final fill");
    let sol = pcb_core::RoutingSolution {
        tracks: Vec::new(),
        vias,
        zones: final_pour.zones,
    };
    let drc = pcb_drc::check_drc(&board, &sol);
    assert_eq!(drc.error_count(), 0, "DRC errors: {:?}", drc.violations);
}

#[test]
fn sparse_floor_skips_dense_board_and_tops_up_partial_deficit() {
    let (board, gnd) = make_dual_gnd_board(25.0, 25.0);
    let top = board.top_layer().unwrap();
    let bot = board.bottom_layer().unwrap();

    // 1. Already has 4 cross-layer GND Through-Vias -> sparse_floor adds 0.
    let mut dense_vias: Vec<Via> = [
        Point::mm(6.0, 6.0),
        Point::mm(19.0, 6.0),
        Point::mm(6.0, 19.0),
        Point::mm(19.0, 19.0),
    ]
    .into_iter()
    .map(|p| {
        Via::standard(
            gnd,
            p,
            board.rules.via_diameter,
            board.rules.via_drill,
            top,
            bot,
        )
    })
    .collect();
    let pour_dense = fill_zones(&board, &[], &dense_vias).expect("fill dense");
    let floor_only = EmiStitchingConfig {
        sparse_floor: Some(SparseStitchFloorConfig::default()),
        ..EmiStitchingConfig::disabled()
    };
    let out_dense =
        run_emi_stitching(&board, &pour_dense, &[], &mut dense_vias, &floor_only).expect("dense");
    assert_eq!(out_dense.sparse_floor_vias, 0);
    assert_eq!(dense_vias.len(), 4);

    // 2. Partial deficit: 2 existing cross-layer vias -> places exactly 2 more, spaced >= 5.0 mm
    //    from the existing 2 vias.
    let mut partial_vias = dense_vias[..2].to_vec();
    let pour_partial = fill_zones(&board, &[], &partial_vias).expect("fill partial");
    let out_partial = run_emi_stitching(&board, &pour_partial, &[], &mut partial_vias, &floor_only)
        .expect("partial");
    assert_eq!(out_partial.sparse_floor_vias, 2);
    assert_eq!(partial_vias.len(), 4);
    for new_v in &partial_vias[2..] {
        for old_v in &partial_vias[..2] {
            let d = new_v.position.distance_nm(old_v.position);
            assert!(
                d >= 4_999_000.0,
                "new floor via must respect 5.0 mm min_spacing from existing via, got {:.3} mm",
                d / 1_000_000.0
            );
        }
    }

    // 3. Earlier Stage 3b pass (recommended = return_path + fence + grid + sparse_floor)
    //    already places >= 4 vias -> sparse_floor adds 0.
    let mut rec_vias = Vec::new();
    let pour_empty = fill_zones(&board, &[], &[]).expect("fill empty");
    let out_rec = run_emi_stitching(
        &board,
        &pour_empty,
        &[],
        &mut rec_vias,
        &EmiStitchingConfig::recommended(),
    )
    .expect("recommended");
    assert!(out_rec.fence_vias >= 4);
    assert_eq!(out_rec.sparse_floor_vias, 0);
}

#[test]
fn sparse_floor_excludes_tht_pads_blind_vias_and_single_layer_vias() {
    // 4-layer board with F.Cu + B.Cu GND pours and 6 GND THT pads (which must NOT count!).
    let mut b = Board::builder("tht_excl", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).layers(4);
    let gnd = b.add_net("GND");
    for i in 0..6 {
        b.add_tht_pad(
            format!("G{}", i + 1),
            Point::mm(3.0 + (i as f64) * 4.5, 3.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );
    }
    let full = Polygon::new(vec![
        Point::mm(1.0, 1.0),
        Point::mm(29.0, 1.0),
        Point::mm(29.0, 19.0),
        Point::mm(1.0, 19.0),
    ]);
    // F.Cu covers x in [1, 29]; B.Cu covers x in [1, 22] so a via at x=26 only contacts 1 poured layer!
    let partial_bot = Polygon::new(vec![
        Point::mm(1.0, 1.0),
        Point::mm(22.0, 1.0),
        Point::mm(22.0, 19.0),
        Point::mm(1.0, 19.0),
    ]);
    b.add_zone(gnd, LayerId(0), full, Nm::from_um(250));
    b.add_zone(gnd, LayerId(3), partial_bot, Nm::from_um(250));
    let board = b.build();

    // Add 1 blind via (L0..L1, not Through-Via) and 1 Through-Via contacting only F.Cu (x=26).
    let mut vias = vec![
        Via::standard(
            gnd,
            Point::mm(10.0, 10.0),
            board.rules.via_diameter,
            board.rules.via_drill,
            LayerId(0),
            LayerId(1),
        ),
        Via::standard(
            gnd,
            Point::mm(26.0, 10.0),
            board.rules.via_diameter,
            board.rules.via_drill,
            LayerId(0),
            LayerId(3),
        ),
    ];
    let pour = fill_zones(&board, &[], &vias).expect("fill");
    let cfg = EmiStitchingConfig {
        sparse_floor: Some(SparseStitchFloorConfig::default()),
        ..EmiStitchingConfig::disabled()
    };
    let out = run_emi_stitching(&board, &pour, &[], &mut vias, &cfg).expect("sparse floor");
    assert_eq!(
        out.sparse_floor_vias, 4,
        "THT pads, blind vias, and 1-layer vias must not count toward sparse_floor min_vias"
    );
}

#[test]
fn sparse_floor_relaxes_spacing_on_small_boards_and_handles_zero_spacing() {
    // 1. Medium-small board (9.0 x 9.0 mm, pour [1..8] x [1..8], usable ~6.4 x 6.4 mm):
    //    5.0 mm spacing fits < 4 vias, relaxing to 2.5 mm (min_spacing / 2) fits all 4.
    let (board_med, _) = make_dual_gnd_board(9.0, 9.0);
    let pour_med = fill_zones(&board_med, &[], &[]).expect("fill med");
    let cfg_5mm = EmiStitchingConfig {
        sparse_floor: Some(SparseStitchFloorConfig {
            min_vias: 4,
            min_spacing: Nm(5_000_000),
        }),
        ..EmiStitchingConfig::disabled()
    };
    let mut vias_med = Vec::new();
    let out_med =
        run_emi_stitching(&board_med, &pour_med, &[], &mut vias_med, &cfg_5mm).expect("med");
    assert_eq!(out_med.sparse_floor_vias, 4);
    let min_pair_med = (0..vias_med.len())
        .flat_map(|i| ((i + 1)..vias_med.len()).map(move |j| (i, j)))
        .map(|(i, j)| vias_med[i].position.distance_nm(vias_med[j].position))
        .fold(f64::INFINITY, f64::min);
    assert!(
        (2_499_000.0..5_000_000.0).contains(&min_pair_med),
        "expected tier-1 half-spacing relaxation in [2.5mm, 5.0mm), got {:.3} mm",
        min_pair_med / 1_000_000.0
    );

    // 2. Tiny board (4.8 x 4.8 mm, pour [0.5..4.3] x [0.5..4.3]):
    //    even 2.5 mm spacing fits < 4 vias, so tier-2 unconstrained legal overlap finishes placing 4.
    let mut b_tiny = Board::builder("tiny_floor", Rect::from_mm(0.0, 0.0, 4.8, 4.8));
    let gnd_t = b_tiny.add_net("GND");
    b_tiny.add_tht_pad(
        "G1",
        Point::mm(1.2, 1.2),
        Nm::from_mm(1.0),
        Nm::from_mm(0.5),
        Some(gnd_t),
    );
    let poly_t = Polygon::new(vec![
        Point::mm(0.5, 0.5),
        Point::mm(4.3, 0.5),
        Point::mm(4.3, 4.3),
        Point::mm(0.5, 4.3),
    ]);
    b_tiny.add_zone(gnd_t, LayerId::TOP, poly_t.clone(), Nm::from_um(200));
    b_tiny.add_zone(gnd_t, LayerId::BOTTOM, poly_t, Nm::from_um(200));
    let board_tiny = b_tiny.build();
    let pour_tiny = fill_zones(&board_tiny, &[], &[]).expect("fill tiny");
    let mut vias_tiny = Vec::new();
    let out_tiny =
        run_emi_stitching(&board_tiny, &pour_tiny, &[], &mut vias_tiny, &cfg_5mm).expect("tiny");
    assert_eq!(out_tiny.sparse_floor_vias, 4);
    let min_pair_tiny = (0..vias_tiny.len())
        .flat_map(|i| ((i + 1)..vias_tiny.len()).map(move |j| (i, j)))
        .map(|(i, j)| vias_tiny[i].position.distance_nm(vias_tiny[j].position))
        .fold(f64::INFINITY, f64::min);
    assert!(
        min_pair_tiny < 2_500_000.0,
        "expected tier-2 unconstrained relaxation (< 2.5 mm), got {:.3} mm",
        min_pair_tiny / 1_000_000.0
    );
    let final_tiny = fill_zones(&board_tiny, &[], &vias_tiny).expect("final tiny");
    let drc_tiny = pcb_drc::check_drc(
        &board_tiny,
        &pcb_core::RoutingSolution {
            tracks: Vec::new(),
            vias: vias_tiny,
            zones: final_tiny.zones,
        },
    );
    assert_eq!(
        drc_tiny.error_count(),
        0,
        "tiny board DRC errors: {:?}",
        drc_tiny.violations
    );

    // 3. Explicit min_spacing = 0 goes directly to unconstrained legal overlap.
    let cfg_zero_sp = EmiStitchingConfig {
        sparse_floor: Some(SparseStitchFloorConfig {
            min_vias: 4,
            min_spacing: Nm(0),
        }),
        ..EmiStitchingConfig::disabled()
    };
    let mut vias_zero_sp = Vec::new();
    let out_zero_sp = run_emi_stitching(
        &board_tiny,
        &pour_tiny,
        &[],
        &mut vias_zero_sp,
        &cfg_zero_sp,
    )
    .expect("zero spacing");
    assert_eq!(out_zero_sp.sparse_floor_vias, 4);
}

#[test]
fn sparse_floor_respects_min_vias_zero_max_vias_budget_and_non_overlapping_pours() {
    let (board, _) = make_dual_gnd_board(25.0, 25.0);
    let pour = fill_zones(&board, &[], &[]).expect("fill");

    // 1. min_vias == 0 -> early return 0.
    let mut v0 = Vec::new();
    let o0 = run_emi_stitching(
        &board,
        &pour,
        &[],
        &mut v0,
        &EmiStitchingConfig {
            sparse_floor: Some(SparseStitchFloorConfig {
                min_vias: 0,
                min_spacing: Nm(5_000_000),
            }),
            ..EmiStitchingConfig::disabled()
        },
    )
    .expect("min_vias 0");
    assert_eq!(o0.sparse_floor_vias, 0);
    assert!(v0.is_empty());

    // 2. Global emi.max_vias = Some(2) caps placement at 2.
    let mut v2 = Vec::new();
    let o2 = run_emi_stitching(
        &board,
        &pour,
        &[],
        &mut v2,
        &EmiStitchingConfig {
            max_vias: Some(2),
            sparse_floor: Some(SparseStitchFloorConfig::default()),
            ..EmiStitchingConfig::disabled()
        },
    )
    .expect("max_vias 2");
    assert_eq!(o2.sparse_floor_vias, 2);
    assert_eq!(v2.len(), 2);

    // 3. Multi-net budget exhaustion: 2 eligible nets, max_vias = Some(4) -> total capped at 4.
    let mut b2 = Board::builder("two_net_budget", Rect::from_mm(0.0, 0.0, 30.0, 16.0));
    let gnd = b2.add_net("GND");
    let vcc = b2.add_net("VCC");
    b2.add_tht_pad(
        "G1",
        Point::mm(2.5, 2.5),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd),
    );
    b2.add_tht_pad(
        "V1",
        Point::mm(17.5, 2.5),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(vcc),
    );
    let left = Polygon::new(vec![
        Point::mm(1.0, 1.0),
        Point::mm(14.0, 1.0),
        Point::mm(14.0, 15.0),
        Point::mm(1.0, 15.0),
    ]);
    let right = Polygon::new(vec![
        Point::mm(16.0, 1.0),
        Point::mm(29.0, 1.0),
        Point::mm(29.0, 15.0),
        Point::mm(16.0, 15.0),
    ]);
    b2.add_zone(gnd, LayerId::TOP, left.clone(), Nm::from_um(250));
    b2.add_zone(gnd, LayerId::BOTTOM, left, Nm::from_um(250));
    b2.add_zone(vcc, LayerId::TOP, right.clone(), Nm::from_um(250));
    b2.add_zone(vcc, LayerId::BOTTOM, right, Nm::from_um(250));
    let board2 = b2.build();
    let pour2 = fill_zones(&board2, &[], &[]).expect("fill2");
    let mut v4 = Vec::new();
    let o4 = run_emi_stitching(
        &board2,
        &pour2,
        &[],
        &mut v4,
        &EmiStitchingConfig {
            max_vias: Some(4),
            sparse_floor: Some(SparseStitchFloorConfig::default()),
            ..EmiStitchingConfig::disabled()
        },
    )
    .expect("two-net budget");
    assert_eq!(o4.sparse_floor_vias, 4);
    assert!(v4.iter().all(|v| v.net == gnd));

    // 4. Non-overlapping multi-layer pours -> 0 vias placed.
    let mut b_disj = Board::builder("disjoint_pours", Rect::from_mm(0.0, 0.0, 24.0, 12.0));
    let gd = b_disj.add_net("GND");
    b_disj.add_tht_pad(
        "G1",
        Point::mm(3.0, 6.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gd),
    );
    b_disj.add_tht_pad(
        "G2",
        Point::mm(21.0, 6.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gd),
    );
    b_disj.add_zone(
        gd,
        LayerId::TOP,
        Polygon::new(vec![
            Point::mm(1.0, 1.0),
            Point::mm(9.0, 1.0),
            Point::mm(9.0, 11.0),
            Point::mm(1.0, 11.0),
        ]),
        Nm::from_um(250),
    );
    b_disj.add_zone(
        gd,
        LayerId::BOTTOM,
        Polygon::new(vec![
            Point::mm(15.0, 1.0),
            Point::mm(23.0, 1.0),
            Point::mm(23.0, 11.0),
            Point::mm(15.0, 11.0),
        ]),
        Nm::from_um(250),
    );
    let board_disj = b_disj.build();
    let pour_disj = fill_zones(&board_disj, &[], &[]).expect("fill disj");
    let mut v_disj = Vec::new();
    let o_disj = run_emi_stitching(
        &board_disj,
        &pour_disj,
        &[],
        &mut v_disj,
        &EmiStitchingConfig {
            sparse_floor: Some(SparseStitchFloorConfig::default()),
            ..EmiStitchingConfig::disabled()
        },
    )
    .expect("disjoint");
    assert_eq!(o_disj.sparse_floor_vias, 0);
}

#[test]
fn sparse_floor_spacing_tiers_boundaries() {
    use super::sparse_floor::spacing_tiers;

    // Normal 5.0 mm spacing with 0.5 mm drill overlap -> full, half, unconstrained.
    assert_eq!(
        spacing_tiers(5_000_000, 500_000),
        vec![Some(5_000_000), Some(2_500_000), None]
    );
    // Exact boundary: min_spacing == drill_overlap_r -> only unconstrained tier.
    assert_eq!(spacing_tiers(500_000, 500_000), vec![None]);
    // Exact half boundary: min_spacing / 2 == drill_overlap_r -> full + unconstrained (no redundant half).
    assert_eq!(
        spacing_tiers(1_000_000, 500_000),
        vec![Some(1_000_000), None]
    );
    // Zero / negative spacing -> only unconstrained tier.
    assert_eq!(spacing_tiers(0, 500_000), vec![None]);
}

#[test]
fn sparse_floor_ignores_teardrop_zones_when_computing_overlap() {
    use super::sparse_floor::net_pairwise_overlap_area;

    // F.Cu has a real Pour on GND in x in [10, 19]; B.Cu has a real Pour on GND only in
    // x in [1, 4] (disjoint from F.Cu) plus a Teardrop FilledZone on GND covering [10, 19]
    // and a real Pour on VCC covering [10, 19]. Neither the same-net Teardrop nor the
    // foreign-net Pour may contribute to GND's pairwise overlap area.
    let mut b = Board::builder("teardrop_excl", Rect::from_mm(0.0, 0.0, 20.0, 12.0));
    let gnd = b.add_net("GND");
    let vcc = b.add_net("VCC");
    let board = b.build();
    let right_poly = pcb_core::FilledPolygon::new(
        Polygon::new(vec![
            Point::mm(10.0, 1.0),
            Point::mm(19.0, 1.0),
            Point::mm(19.0, 11.0),
            Point::mm(10.0, 11.0),
        ]),
        Vec::new(),
    );
    let left_poly = pcb_core::FilledPolygon::new(
        Polygon::new(vec![
            Point::mm(1.0, 1.0),
            Point::mm(4.0, 1.0),
            Point::mm(4.0, 11.0),
            Point::mm(1.0, 11.0),
        ]),
        Vec::new(),
    );
    let synth_pour = PourResult {
        zones: vec![
            pcb_core::FilledZone {
                net: gnd,
                layer: LayerId::TOP,
                polygons: vec![right_poly.clone()],
                clearance: Some(Nm::from_um(250)),
                kind: FilledZoneKind::Pour,
            },
            pcb_core::FilledZone {
                net: gnd,
                layer: LayerId::BOTTOM,
                polygons: vec![left_poly],
                clearance: Some(Nm::from_um(250)),
                kind: FilledZoneKind::Pour,
            },
            pcb_core::FilledZone {
                net: gnd,
                layer: LayerId::BOTTOM,
                polygons: vec![right_poly.clone()],
                clearance: Some(Nm::from_um(250)),
                kind: FilledZoneKind::Teardrop,
            },
            pcb_core::FilledZone {
                net: vcc,
                layer: LayerId::BOTTOM,
                polygons: vec![right_poly],
                clearance: Some(Nm::from_um(250)),
                kind: FilledZoneKind::Pour,
            },
        ],
        ..PourResult::default()
    };
    let pour_index = NetPourIndex::build(&board, &synth_pour, &[gnd, vcc]);
    assert!(
        net_pairwise_overlap_area(&synth_pour, &pour_index, gnd).is_empty(),
        "Teardrop zones and foreign-net pours must not contribute to pairwise overlap"
    );
}

#[test]
fn sparse_floor_respects_extra_clearance_and_foreign_power_web() {
    // 1. Tight corridor where the initial max-margin interior point at (12, 3.5) is legal at
    //    extra=0 but ILLEGAL at extra=1.5 mm (track at y=4.7 is only 1.2 mm away): forces
    //    is_via_legal_indexed(..., extra) to reject and retry elsewhere!
    let mut b = Board::builder("floor_extra_clr", Rect::from_mm(0.0, 0.0, 24.0, 7.0));
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    b.add_tht_pad(
        "G1",
        Point::mm(2.0, 2.0),
        Nm::from_mm(1.0),
        Nm::from_mm(0.5),
        Some(gnd),
    );
    let full = Polygon::new(vec![
        Point::mm(1.0, 1.0),
        Point::mm(23.0, 1.0),
        Point::mm(23.0, 6.0),
        Point::mm(1.0, 6.0),
    ]);
    b.add_zone(gnd, LayerId::TOP, full.clone(), Nm::from_um(250));
    b.add_zone(gnd, LayerId::BOTTOM, full, Nm::from_um(250));
    let board = b.build();

    // Short track segment near x=12, y=4.7: legal at extra=0, rejected at extra=1.5 mm at (12, 3.5),
    // while left/right wings remain legal!
    let tracks = vec![Track {
        net: sig,
        layer: LayerId::TOP,
        start: Point::mm(10.0, 4.7),
        end: Point::mm(14.0, 4.7),
        width: Nm::from_mm(0.4),
    }];
    let pour = fill_zones(&board, &tracks, &[]).expect("fill");
    let extra = Nm(1_500_000);
    let mut vias = Vec::new();
    let out = run_emi_stitching(
        &board,
        &pour,
        &tracks,
        &mut vias,
        &EmiStitchingConfig {
            extra_clearance: extra,
            sparse_floor: Some(SparseStitchFloorConfig::default()),
            ..EmiStitchingConfig::disabled()
        },
    )
    .expect("extra clr");
    assert_eq!(out.sparse_floor_vias, 4);

    let min_centerline = board.effective_via_diameter(gnd).half_f64()
        + tracks[0].width.half_f64()
        + board.rules.clearance.0 as f64
        + extra.0 as f64;
    for v in &vias {
        let d = point_to_segment_distance_nm(v.position, tracks[0].segment());
        assert!(
            d >= min_centerline,
            "floor via at {:?} violates extra_clearance from track: d={:.3}mm < {:.3}mm",
            v.position,
            d / 1_000_000.0,
            min_centerline / 1_000_000.0
        );
    }

    // 2. Foreign LayerRole::Power narrow strip right across the center y in [3.3, 4.7] of a
    //    24 x 8 mm board: the first max-margin interior point lands at y=4.0 (right inside the
    //    power strip), so ForeignPowerZoneIndex::is_safe MUST reject it and relocate!
    let mut b4 =
        Board::builder("floor_pwr_web", Rect::from_mm(0.0, 0.0, 24.0, 8.0)).custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
            Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Power),
            Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
        ]);
    let g4 = b4.add_net("GND");
    let v33 = b4.add_net("3V3");
    b4.add_tht_pad(
        "G1",
        Point::mm(2.0, 2.0),
        Nm::from_mm(1.0),
        Nm::from_mm(0.5),
        Some(g4),
    );
    b4.add_tht_pad(
        "V1",
        Point::mm(2.0, 4.0),
        Nm::from_mm(1.0),
        Nm::from_mm(0.5),
        Some(v33),
    );
    let full4 = Polygon::new(vec![
        Point::mm(1.0, 1.0),
        Point::mm(23.0, 1.0),
        Point::mm(23.0, 7.0),
        Point::mm(1.0, 7.0),
    ]);
    let pwr_strip = Polygon::new(vec![
        Point::mm(1.0, 3.3),
        Point::mm(23.0, 3.3),
        Point::mm(23.0, 4.7),
        Point::mm(1.0, 4.7),
    ]);
    b4.add_zone(g4, LayerId(0), full4.clone(), Nm::from_um(250));
    b4.add_zone(v33, LayerId(1), pwr_strip, Nm::from_um(250));
    b4.add_zone(g4, LayerId(2), full4.clone(), Nm::from_um(250));
    b4.add_zone(g4, LayerId(3), full4, Nm::from_um(250));
    let board4 = b4.build();
    let pour4 = fill_zones(&board4, &[], &[]).expect("fill4");
    let web_idx = ForeignPowerZoneIndex::build(&board4, &pour4);
    let mut vias4 = Vec::new();
    let out4 = run_emi_stitching(
        &board4,
        &pour4,
        &[],
        &mut vias4,
        &EmiStitchingConfig {
            sparse_floor: Some(SparseStitchFloorConfig::default()),
            ..EmiStitchingConfig::disabled()
        },
    )
    .expect("pwr web");
    assert_eq!(out4.sparse_floor_vias, 4);
    for (i, v) in vias4.iter().enumerate() {
        assert!(
            web_idx_is_safe(&web_idx, &board4, g4, v.position, &vias4[..i]),
            "floor via #{i} at {:?} violated ForeignPowerZoneIndex::is_safe",
            v.position
        );
    }
}
