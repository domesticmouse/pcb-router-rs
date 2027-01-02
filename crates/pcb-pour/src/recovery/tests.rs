use super::*;
use crate::filler::fill_zones;
use pcb_core::{
    DesignRules, FilledPolygon, FilledZone, FilledZoneKind, IslandRemoval, Layer, LayerSet, Net,
    Nm, PadConnection, PadId, PadShape, Polygon, Rect, RouteError, RouteOutput, RouteStats, Router,
    RoutingSolution, ZoneOutline,
};
use std::sync::atomic::{AtomicUsize, Ordering};

fn recover_tier1_dogbone(
    board: &Board,
    net_id: NetId,
    pour: &PourResult,
    tracks: &mut Vec<Track>,
    vias: &mut Vec<Via>,
    config: &PourPipelineConfig,
    stats: &mut RecoveryStats,
) {
    let ctx = PourContext::new(board).expect("pour context");
    let rcx = RecoveryContext::new(board, &ctx, config, None);
    let _ = super::recover_tier1_dogbone(&rcx, net_id, pour, tracks, vias, stats);
}

#[expect(clippy::too_many_arguments)]
fn recover_tier2_pour_aware<R: SeededRouter>(
    inner: &R,
    board: &Board,
    net_id: NetId,
    pour: &mut PourResult,
    tracks: &mut Vec<Track>,
    vias: &mut Vec<Via>,
    config: &PourPipelineConfig,
    stats: &mut RecoveryStats,
) -> Result<(), RouteError> {
    let ctx = PourContext::new(board).map_err(pour_err_to_route_err)?;
    let mut state = if board.zones.is_empty() {
        PourState {
            candidates_by_layer: vec![std::sync::Arc::from([]); board.layers.len()],
            result: pour.clone(),
        }
    } else {
        ctx.fill_initial(board, tracks, vias)
            .map_err(pour_err_to_route_err)?
    };
    let empty_higher = FxHashSet::default();
    super::recover_tier2_pour_aware(
        inner,
        &RecoveryContext::new(board, &ctx, config, None),
        &mut RecoveryState {
            state: &mut state,
            tracks,
            vias,
            stats,
        },
        net_id,
        &empty_higher,
    )?;
    *pour = state.result;
    Ok(())
}

#[expect(clippy::too_many_arguments)]
fn recover_tier3_bounded_ripup<R: SeededRouter>(
    inner: &R,
    board: &Board,
    net_id: NetId,
    pour: &mut PourResult,
    tracks: &mut Vec<Track>,
    vias: &mut Vec<Via>,
    locked_fanout_tracks: &FxHashSet<TrackMultiKey>,
    higher_priority_nets: &FxHashSet<NetId>,
    config: &PourPipelineConfig,
    stats: &mut RecoveryStats,
) -> Result<(), RouteError> {
    let ctx = PourContext::new(board).map_err(pour_err_to_route_err)?;
    let mut state = if board.zones.is_empty() {
        PourState {
            candidates_by_layer: vec![std::sync::Arc::from([]); board.layers.len()],
            result: pour.clone(),
        }
    } else {
        ctx.fill_initial(board, tracks, vias)
            .map_err(pour_err_to_route_err)?
    };
    let empty_locked_vias = FxHashSet::default();
    super::recover_tier3_bounded_ripup(
        inner,
        &RecoveryContext::new(board, &ctx, config, None),
        &mut RecoveryState {
            state: &mut state,
            tracks,
            vias,
            stats,
        },
        net_id,
        locked_fanout_tracks,
        &empty_locked_vias,
        higher_priority_nets,
    )?;
    *pour = state.result;
    Ok(())
}

fn filled_zone(net: NetId, layer: LayerId, polygons: Vec<FilledPolygon>) -> FilledZone {
    FilledZone {
        net,
        layer,
        kind: FilledZoneKind::default(),
        clearance: None,
        polygons,
    }
}

fn rect_poly(x0: i64, y0: i64, x1: i64, y1: i64) -> FilledPolygon {
    FilledPolygon::new(
        Polygon::new(vec![
            Point::nm(x0, y0),
            Point::nm(x1, y0),
            Point::nm(x1, y1),
            Point::nm(x0, y1),
        ]),
        Vec::new(),
    )
}

fn make_zone_outline(
    net: NetId,
    layer: LayerId,
    x0: i64,
    y0: i64,
    x1: i64,
    y1: i64,
) -> ZoneOutline {
    ZoneOutline {
        net,
        layer,
        outline: Polygon::new(vec![
            Point::nm(x0, y0),
            Point::nm(x1, y0),
            Point::nm(x1, y1),
            Point::nm(x0, y1),
        ]),
        priority: 0,
        clearance: Nm(200_000),
        min_thickness: Nm(200_000),
        pad_connection: PadConnection::Thermal,
        thermal_gap: Nm(200_000),
        thermal_bridge_width: Nm(200_000),
        island_removal: IslandRemoval::Always,
        min_resolved_spokes: None,
    }
}

fn two_layer_board(nets: Vec<Net>, pads: Vec<Pad>) -> Board {
    Board {
        name: "recovery-test".into(),
        outline: Rect::new(Point::nm(0, 0), Point::nm(20_000_000, 20_000_000)),
        outline_polygon: None,
        cutouts: Vec::new(),
        layers: vec![
            Layer {
                id: LayerId(0),
                name: "F.Cu".into(),
                role: LayerRole::Signal,
                thickness: None,
            },
            Layer {
                id: LayerId(1),
                name: "B.Cu".into(),
                role: LayerRole::Signal,
                thickness: None,
            },
        ],
        stackup_dielectrics: Vec::new(),
        board_thickness: None,
        nets,
        pads,
        keepouts: Vec::new(),
        copper_graphics: Vec::new(),
        zones: Vec::new(),
        teardrop_pads: Vec::new(),
        diff_pairs: Vec::new(),
        length_rules: Vec::new(),
        skew_rules: Vec::new(),
        rules: DesignRules {
            trace_width: Nm(200_000),
            clearance: Nm(200_000),
            min_clearance: Some(Nm(200_000)),
            via_diameter: Nm(300_000),
            via_drill: Nm(150_000),
            edge_clearance: Nm(300_000),
            via_in_pad: pcb_core::ViaInPadPolicy::Disallow,
            ..DesignRules::default()
        },
    }
}

fn smd_pad(id: u32, net: NetId, layer: LayerId, x: i64, y: i64, d: i64) -> Pad {
    Pad {
        id: PadId(id),
        name: format!("P{id}"),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::nm(x, y),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Circle { diameter: Nm(d) },
        rotation_mdeg: 0,
        layers: LayerSet::Single(layer),
        net: Some(net),
        drill: None,
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    }
}

fn tht_pad(id: u32, net: NetId, x: i64, y: i64, d: i64) -> Pad {
    Pad {
        id: PadId(id),
        name: format!("T{id}"),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::nm(x, y),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Circle { diameter: Nm(d) },
        rotation_mdeg: 0,
        layers: LayerSet::All,
        net: Some(net),
        drill: Some(pcb_core::DrillShape::Circle(Nm(d / 2))),
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    }
}

fn net(id: u32, name: &str) -> Net {
    Net::new(NetId(id), name)
}

struct MockRouter<F>
where
    F: Fn(&Board, &RouteSeed, usize) -> Result<RouteOutput, RouteError> + Send + Sync,
{
    calls: AtomicUsize,
    handler: F,
}

impl<F> MockRouter<F>
where
    F: Fn(&Board, &RouteSeed, usize) -> Result<RouteOutput, RouteError> + Send + Sync,
{
    fn new(handler: F) -> Self {
        Self {
            calls: AtomicUsize::new(0),
            handler,
        }
    }
}

impl<F> Router for MockRouter<F>
where
    F: Fn(&Board, &RouteSeed, usize) -> Result<RouteOutput, RouteError> + Send + Sync,
{
    fn name(&self) -> &str {
        "mock"
    }

    fn route(&self, _board: &Board) -> Result<RouteOutput, RouteError> {
        Ok(RouteOutput::default())
    }
}

impl<F> SeededRouter for MockRouter<F>
where
    F: Fn(&Board, &RouteSeed, usize) -> Result<RouteOutput, RouteError> + Send + Sync,
{
    fn route_seeded(&self, board: &Board, seed: &RouteSeed) -> Result<RouteOutput, RouteError> {
        let idx = self.calls.fetch_add(1, Ordering::SeqCst);
        (self.handler)(board, seed, idx)
    }
}

fn route_out(
    tracks: Vec<Track>,
    vias: Vec<Via>,
    stats: RouteStats,
) -> Result<RouteOutput, RouteError> {
    Ok(RouteOutput {
        solution: RoutingSolution {
            tracks,
            vias,
            zones: Vec::new(),
        },
        stats,
        debug: Default::default(),
    })
}

#[test]
fn recovery_stats_record_heap_tracks_peak() {
    let mut s = RecoveryStats::default();
    s.record_heap(None);
    assert_eq!(s.peak_heap_bytes, None);
    s.record_heap(Some(100));
    assert_eq!(s.peak_heap_bytes, Some(100));
    s.record_heap(Some(250));
    assert_eq!(s.peak_heap_bytes, Some(250));
    s.record_heap(Some(150));
    assert_eq!(s.peak_heap_bytes, Some(250));
}

#[test]
fn plane_trunks_for_net_filters_by_net_id() {
    let pour = PourResult {
        zones: vec![
            filled_zone(
                NetId(0),
                LayerId(0),
                vec![rect_poly(0, 0, 1_000_000, 1_000_000)],
            ),
            filled_zone(
                NetId(1),
                LayerId(1),
                vec![rect_poly(0, 0, 2_000_000, 2_000_000)],
            ),
        ],
        dead_copper: Vec::new(),
        starved_thermals: Vec::new(),
        isolated_thermal_islands: Vec::new(),
    };
    let trunks = plane_trunks_for_net(&pour, NetId(1));
    assert_eq!(trunks.len(), 1);
    assert_eq!(trunks[0].net, NetId(1));
    assert_eq!(trunks[0].layer, LayerId(1));
}

#[test]
fn pad_routable_layers_respects_roles_and_pad_layers() {
    let mut board = two_layer_board(vec![net(0, "GND")], vec![]);
    board.layers = vec![
        Layer {
            id: LayerId(0),
            name: "L0".into(),
            role: LayerRole::Signal,
            thickness: None,
        },
        Layer {
            id: LayerId(1),
            name: "L1".into(),
            role: LayerRole::Power,
            thickness: None,
        },
        Layer {
            id: LayerId(2),
            name: "L2".into(),
            role: LayerRole::Jumper,
            thickness: None,
        },
        Layer {
            id: LayerId(3),
            name: "L3".into(),
            role: LayerRole::Mixed,
            thickness: None,
        },
    ];
    let p_mixed = smd_pad(0, NetId(0), LayerId(3), 5_000_000, 5_000_000, 400_000);
    assert_eq!(
        pad_routable_layers(&board, &p_mixed, false),
        vec![LayerId(3)]
    );

    let p_power = smd_pad(1, NetId(0), LayerId(1), 5_000_000, 5_000_000, 400_000);
    assert!(pad_routable_layers(&board, &p_power, false).is_empty());
    assert_eq!(
        pad_routable_layers(&board, &p_power, true),
        vec![LayerId(1)]
    );

    let p_jumper = smd_pad(2, NetId(0), LayerId(2), 5_000_000, 5_000_000, 400_000);
    assert!(pad_routable_layers(&board, &p_jumper, true).is_empty());

    let p_all = tht_pad(3, NetId(0), 5_000_000, 5_000_000, 800_000);
    assert_eq!(
        pad_routable_layers(&board, &p_all, false),
        vec![LayerId(0), LayerId(3)]
    );
    assert_eq!(
        pad_routable_layers(&board, &p_all, true),
        vec![LayerId(0), LayerId(1), LayerId(3)]
    );
}

#[test]
fn tier1_via_in_pad_and_already_connected_noop() {
    let mut board = two_layer_board(
        vec![net(0, "GND")],
        vec![
            tht_pad(0, NetId(0), 2_000_000, 10_000_000, 600_000),
            smd_pad(1, NetId(0), LayerId(0), 10_000_000, 10_000_000, 400_000),
        ],
    );
    board.rules.via_in_pad = pcb_core::ViaInPadPolicy::AllowAll;
    // Bottom pour covers both pads; pad 0 (THT) is in bottom pour, pad 1 (SMD top) is stranded.
    let pour = PourResult {
        zones: vec![filled_zone(
            NetId(0),
            LayerId(1),
            vec![rect_poly(1_000_000, 8_000_000, 12_000_000, 12_000_000)],
        )],
        dead_copper: Vec::new(),
        starved_thermals: Vec::new(),
        isolated_thermal_islands: Vec::new(),
    };
    let mut tracks = Vec::new();
    let mut vias = Vec::new();
    let mut stats = RecoveryStats::default();
    recover_tier1_dogbone(
        &board,
        NetId(0),
        &pour,
        &mut tracks,
        &mut vias,
        &PourPipelineConfig::default(),
        &mut stats,
    );
    assert_eq!(stats.tier1_vias, 1);
    assert_eq!(stats.tier1_tracks, 0);
    assert!(stats.modified);
    assert_eq!(vias.len(), 1);
    assert_eq!(vias[0].position, Point::nm(10_000_000, 10_000_000));

    // Running again when already connected (pad_bearing_count == 1) must be a no-op.
    let mut stats2 = RecoveryStats::default();
    recover_tier1_dogbone(
        &board,
        NetId(0),
        &pour,
        &mut tracks,
        &mut vias,
        &PourPipelineConfig::default(),
        &mut stats2,
    );
    assert!(!stats2.modified);
    assert_eq!(vias.len(), 1);
}

#[test]
fn tier1_dogbone_ring_radius_angle_union_find_and_primary_comp() {
    // Odd via_diameter = 300_001 with pad_r = 200_000:
    // via_r = (300_001 + 1)/2 = 150_001 -> min_via_r = 375_001 -> skips ring 3 (375_000), uses ring 4 (500_000).
    // Primary comp has 2 pads and SMALLER pour; minority comp has 1 pad (plus a 2nd pad connected to it)
    // or 2 pads? Wait: primary comp has 2 pads (small pour), minority comp has 1 pad (larger pour)
    // so comp_pad_count[c] += 1 is strictly required to choose the 2-pad comp as primary!
    let mut board = two_layer_board(
        vec![net(0, "GND")],
        vec![
            // Comp A: 2 pads on a small L1 pour
            tht_pad(0, NetId(0), 3_000_000, 3_000_000, 400_000),
            tht_pad(1, NetId(0), 4_000_000, 3_000_000, 400_000),
            // Comp B: 1 SMD pad at (10M, 10M) on L0
            smd_pad(2, NetId(0), LayerId(0), 10_000_000, 10_000_000, 400_000),
            // Comp C: 3rd separate pad-bearing component so pad_bearing_count == 3 (> 2)!
            smd_pad(3, NetId(0), LayerId(0), 18_000_000, 2_000_000, 400_000),
        ],
    );
    board.rules.via_diameter = Nm(300_001);
    board.rules.via_drill = Nm(150_000);
    // L1 pour for Comp A extends up to (9_850_000, 9_850_000) so rings 2 (250k), 3 (375k), and 4 (500k)
    // in the SW quadrant all land inside it; with odd via_d = 300_001 (via_r = 150_001 -> min_via_r = 375_001),
    // rings 2 & 3 MUST be skipped and ring 4 (500k) chosen!
    // Also place a PADLESS island on L1 right at (+500_000, 0) from pad 2 so `comp_has_pad` is tested!
    let pour = PourResult {
        zones: vec![
            filled_zone(
                NetId(0),
                LayerId(1),
                vec![
                    // Comp A pour: touches pads 0 & 1 and reaches SW of pad 2 up to (9_850_000, 9_850_000)
                    rect_poly(2_000_000, 2_000_000, 9_850_000, 9_850_000),
                    // Padless island right at +X of pad 2 (must be ignored!)
                    rect_poly(10_200_000, 9_800_000, 11_000_000, 10_200_000),
                ],
            ),
            // Give Comp B a larger pour on L0 covering pad 2 so Comp B has larger area than Comp A,
            // testing that comp_pad_count (2 > 1) beats comp_area!
            filled_zone(
                NetId(0),
                LayerId(0),
                vec![rect_poly(9_900_000, 9_900_000, 19_000_000, 19_000_000)],
            ),
        ],
        dead_copper: Vec::new(),
        starved_thermals: Vec::new(),
        isolated_thermal_islands: Vec::new(),
    };

    let mut tracks = Vec::new();
    let mut vias = Vec::new();
    let mut stats = RecoveryStats::default();
    let cfg = PourPipelineConfig {
        dogbone_max_radius: Some(Nm(1_000_000)),
        ..PourPipelineConfig::default()
    };
    recover_tier1_dogbone(
        &board,
        NetId(0),
        &pour,
        &mut tracks,
        &mut vias,
        &cfg,
        &mut stats,
    );
    assert_eq!(stats.tier1_tracks, 1);
    assert_eq!(stats.tier1_vias, 1);
    assert_eq!(tracks.len(), 1);
    assert_eq!(vias.len(), 1);
    // Must exit from pad 2 (not pad 0 or 1), toward SW (-X, -Y) at radius 500_000 (ring 4, not ring 3).
    assert_eq!(tracks[0].start, Point::nm(10_000_000, 10_000_000));
    let dx = (vias[0].position.x.0 - 10_000_000) as f64;
    let dy = (vias[0].position.y.0 - 10_000_000) as f64;
    assert!(
        dx < 0.0 && dy < 0.0,
        "expected SW quadrant, got ({dx}, {dy})"
    );
    let dist = dx.hypot(dy);
    assert!(
        (dist - 500_000.0).abs() < 2.0,
        "expected ring 4 (500um), got {dist}"
    );
}

#[test]
fn tier1_same_layer_stub_union_skip_and_early_ring_break() {
    // Test 1: Same-layer stub only (no via), plus a second pad in the SAME minority component
    // that must be skipped after union-find merges the component with primary_comp!
    let board = two_layer_board(
        vec![net(0, "GND")],
        vec![
            // Primary comp: 2 pads on L0 pour [1M..5M, 8M..12M]
            smd_pad(0, NetId(0), LayerId(0), 2_000_000, 10_000_000, 400_000),
            smd_pad(1, NetId(0), LayerId(0), 3_000_000, 10_000_000, 400_000),
            // Minority comp: pads 2 and 3 connected by a track; pad 2 is 250um east of the pour.
            smd_pad(2, NetId(0), LayerId(0), 5_250_000, 10_000_000, 200_000),
            smd_pad(3, NetId(0), LayerId(0), 5_250_000, 11_000_000, 200_000),
        ],
    );
    let pour = PourResult {
        zones: vec![filled_zone(
            NetId(0),
            LayerId(0),
            vec![
                rect_poly(1_000_000, 8_000_000, 5_000_000, 12_000_000),
                // Padless island on L0 even closer to pad 2 (+125um east) -> must be ignored!
                rect_poly(5_350_000, 9_500_000, 6_000_000, 10_500_000),
            ],
        )],
        dead_copper: Vec::new(),
        starved_thermals: Vec::new(),
        isolated_thermal_islands: Vec::new(),
    };
    let mut tracks = vec![Track {
        net: NetId(0),
        layer: LayerId(0),
        start: Point::nm(5_250_000, 10_000_000),
        end: Point::nm(5_250_000, 11_000_000),
        width: Nm(200_000),
    }];
    let mut vias = Vec::new();
    let mut stats = RecoveryStats::default();
    recover_tier1_dogbone(
        &board,
        NetId(0),
        &pour,
        &mut tracks,
        &mut vias,
        &PourPipelineConfig::default(),
        &mut stats,
    );
    // Only ONE stub placed (pad 3 skipped because union merged its component with primary_comp!).
    assert_eq!(stats.tier1_tracks, 1);
    assert_eq!(stats.tier1_vias, 0);
    assert_eq!(vias.len(), 0);

    // Test 2: allow_via_in_pad=true on a THT pad must NOT use RING_STEP_NM as min_via_r,
    // and when an inner-layer pour is reachable via dog-bone at ring 3 (375um) while a
    // same-layer pour is only at ring 4 (500um), the loop must break at ring 3 and place a via!
    let mut board2 = two_layer_board(
        vec![net(0, "GND")],
        vec![
            tht_pad(0, NetId(0), 2_000_000, 10_000_000, 400_000),
            tht_pad(1, NetId(0), 10_000_000, 10_000_000, 400_000),
        ],
    );
    board2.rules.via_in_pad = pcb_core::ViaInPadPolicy::AllowAll;
    // Mark L1 as a non-routable Power plane so pad 1 must drop a dog-bone via from L0 to L1
    // rather than placing a direct same-layer stub on L1.
    board2.layers[1].role = LayerRole::Power;
    // pad 1 is THT (r=200k), via_r=150k -> min_via_r = 375k (ring 3).
    // L1 pour covers pad 0 and reaches up to x=9_650_000 (350um west of pad 1 -> ring 3 hits it at 9_625_000).
    // L0 pour covers pad 0 and reaches up to x=9_500_000 (500um west of pad 1 -> ring 4 hits it).
    let pour2 = PourResult {
        zones: vec![
            filled_zone(
                NetId(0),
                LayerId(1),
                vec![rect_poly(1_000_000, 8_000_000, 9_650_000, 12_000_000)],
            ),
            filled_zone(
                NetId(0),
                LayerId(0),
                vec![rect_poly(1_000_000, 8_000_000, 9_500_000, 12_000_000)],
            ),
        ],
        dead_copper: Vec::new(),
        starved_thermals: Vec::new(),
        isolated_thermal_islands: Vec::new(),
    };
    let mut tracks2 = Vec::new();
    let mut vias2 = Vec::new();
    let mut stats2 = RecoveryStats::default();
    recover_tier1_dogbone(
        &board2,
        NetId(0),
        &pour2,
        &mut tracks2,
        &mut vias2,
        &PourPipelineConfig::default(),
        &mut stats2,
    );
    // Must break at ring 3 (via) instead of continuing to ring 4 (same-layer stub),
    // and must NOT place via at ring 1 (125um) on THT pad!
    assert_eq!(stats2.tier1_vias, 1);
    assert_eq!(stats2.tier1_tracks, 1);
    let d = ((vias2[0].position.x.0 - 10_000_000) as f64)
        .hypot((vias2[0].position.y.0 - 10_000_000) as f64);
    assert!(
        (d - 375_000.0).abs() < 2.0,
        "expected ring 3 (375um), got {d}"
    );
    assert_eq!(vias2[0].position, Point::nm(9_625_000, 10_000_000));

    // Test 3: allow_via_in_pad=false on an SMD pad with L1 pour directly underneath (10M, 10M)
    // must NOT use RING_STEP_NM (kills `&&` -> `||` on line 240), and when the pour covers
    // y >= 10_100_000 AND y <= 9_900_000 (excluding k=0 at 0°), the very first hitting angle
    // MUST be k=1 (22.5° -> +dx, +dy), killing angle `*` -> `/` and cx/cy `+` -> `-`!
    let board3 = two_layer_board(
        vec![net(0, "GND")],
        vec![
            tht_pad(0, NetId(0), 2_000_000, 15_000_000, 400_000),
            smd_pad(1, NetId(0), LayerId(0), 10_000_000, 10_000_000, 400_000),
        ],
    );
    let pour3 = PourResult {
        zones: vec![filled_zone(
            NetId(0),
            LayerId(1),
            vec![
                // Covers pad 0 and everything with y >= 10_100_000 (hits k=1 at 22.5 deg on ring 3: y=10_143_506)
                // plus everything with y <= 9_900_000 (so if cy `+` -> `-`, k=1 still hits!).
                rect_poly(1_000_000, 10_100_000, 15_000_000, 16_000_000),
                rect_poly(1_000_000, 5_000_000, 15_000_000, 9_900_000),
            ],
        )],
        dead_copper: Vec::new(),
        starved_thermals: Vec::new(),
        isolated_thermal_islands: Vec::new(),
    };
    // Connect the two L1 pours via a track so both belong to pad 0's component.
    let mut tracks3 = vec![Track {
        net: NetId(0),
        layer: LayerId(1),
        start: Point::nm(2_000_000, 15_000_000),
        end: Point::nm(2_000_000, 8_000_000),
        width: Nm(200_000),
    }];
    let mut vias3 = Vec::new();
    let mut stats3 = RecoveryStats::default();
    recover_tier1_dogbone(
        &board3,
        NetId(0),
        &pour3,
        &mut tracks3,
        &mut vias3,
        &PourPipelineConfig::default(),
        &mut stats3,
    );
    assert_eq!(stats3.tier1_vias, 1);
    let expected_angle = 2.0 * PI / 16.0;
    let exp_x = 10_000_000 + (375_000.0 * expected_angle.cos()).round() as i64;
    let exp_y = 10_000_000 + (375_000.0 * expected_angle.sin()).round() as i64;
    assert_eq!(vias3[0].position, Point::nm(exp_x, exp_y));
}

#[test]
fn tier2_tracks_runs_and_requires_strict_improvement() {
    let board = two_layer_board(
        vec![net(0, "GND")],
        vec![
            smd_pad(0, NetId(0), LayerId(0), 2_000_000, 10_000_000, 400_000),
            smd_pad(1, NetId(0), LayerId(0), 8_000_000, 10_000_000, 400_000),
        ],
    );
    let mut pour = PourResult::default();
    let mut tracks = Vec::new();
    let mut vias = Vec::new();
    let mut stats = RecoveryStats::default();

    // Mock returns a useless track (same missing_pad_connections == 1) -> must NOT modify.
    let noop_router = MockRouter::new(|_, _, _| {
        route_out(
            vec![Track {
                net: NetId(0),
                layer: LayerId(0),
                start: Point::nm(2_000_000, 10_000_000),
                end: Point::nm(3_000_000, 10_000_000),
                width: Nm(200_000),
            }],
            Vec::new(),
            RouteStats {
                iterations: 2,
                estimated_heap_bytes: Some(512),
                ..RouteStats::default()
            },
        )
    });
    recover_tier2_pour_aware(
        &noop_router,
        &board,
        NetId(0),
        &mut pour,
        &mut tracks,
        &mut vias,
        &PourPipelineConfig::default(),
        &mut stats,
    )
    .unwrap();
    assert_eq!(stats.tier2_runs, 1);
    assert!(!stats.modified);
    assert!(tracks.is_empty());
    assert!(
        stats.peak_heap_bytes.unwrap_or(0) >= 512,
        "simultaneous Tier 2 peak heap must include inner router heap + live pour bytes, got {:?}",
        stats.peak_heap_bytes
    );
}

#[test]
fn select_blocking_foreign_nets_filters_self_higher_priority_and_ranks_tracks_and_vias() {
    let board = two_layer_board(
        vec![
            net(0, "GND"),
            net(1, "VCC_HI"),
            net(2, "SIG_TRK"),
            net(3, "SIG_VIA"),
            net(4, "SIG_FAR"),
        ],
        vec![
            // Primary comp of GND: 2 pads connected by track
            smd_pad(0, NetId(0), LayerId(0), 2_000_000, 10_000_000, 400_000),
            smd_pad(1, NetId(0), LayerId(0), 3_000_000, 10_000_000, 400_000),
            // Stranded pad of GND at (10M, 10M)
            smd_pad(2, NetId(0), LayerId(0), 10_000_000, 10_000_000, 400_000),
        ],
    );
    let pour = PourResult::default();
    let tracks = vec![
        // Connects primary comp pads 0 and 1
        Track {
            net: NetId(0),
            layer: LayerId(0),
            start: Point::nm(2_000_000, 10_000_000),
            end: Point::nm(3_000_000, 10_000_000),
            width: Nm(200_000),
        },
        // Higher-priority track very close to stranded pad 2 -> must be excluded
        Track {
            net: NetId(1),
            layer: LayerId(0),
            start: Point::nm(10_000_000, 10_300_000),
            end: Point::nm(11_000_000, 10_300_000),
            width: Nm(200_000),
        },
        // Foreign track of net 2 close to stranded pad 2 -> selected!
        Track {
            net: NetId(2),
            layer: LayerId(0),
            start: Point::nm(10_000_000, 10_600_000),
            end: Point::nm(11_000_000, 10_600_000),
            width: Nm(200_000),
        },
        // Foreign track of net 4 right next to primary-comp pad 0 (far from stranded pad 2):
        // excluded for pad 2, but WOULD be selected if primary_comp or stranded_pads filter were inverted!
        Track {
            net: NetId(4),
            layer: LayerId(0),
            start: Point::nm(2_000_000, 10_250_000),
            end: Point::nm(3_000_000, 10_250_000),
            width: Nm(200_000),
        },
    ];
    let vias = vec![
        // Self-net via close to pad 2 -> must be excluded
        Via {
            net: NetId(0),
            position: Point::nm(10_000_000, 9_800_000),
            diameter: Nm(300_000),
            drill: Nm(150_000),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        // Higher-priority via close to pad 2 -> must be excluded
        Via {
            net: NetId(1),
            position: Point::nm(10_000_000, 9_700_000),
            diameter: Nm(300_000),
            drill: Nm(150_000),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        // Foreign via of net 3 close to pad 2 -> selected!
        Via {
            net: NetId(3),
            position: Point::nm(10_000_000, 9_200_000),
            diameter: Nm(300_000),
            drill: Nm(150_000),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
    ];
    let higher: FxHashSet<NetId> = [NetId(1)].into_iter().collect();
    let selected =
        select_blocking_foreign_nets_per_pad(&board, NetId(0), &pour, &tracks, &vias, &higher, 2);
    assert_eq!(selected, [NetId(2), NetId(3)].into_iter().collect());

    // Connected net (pad_bearing_count == 1) returns empty set.
    let mut connected_tracks = tracks.clone();
    connected_tracks.push(Track {
        net: NetId(0),
        layer: LayerId(0),
        start: Point::nm(3_000_000, 10_000_000),
        end: Point::nm(10_000_000, 10_000_000),
        width: Nm(200_000),
    });
    assert!(
        select_blocking_foreign_nets_per_pad(
            &board,
            NetId(0),
            &pour,
            &connected_tracks,
            &vias,
            &higher,
            2,
        )
        .is_empty()
    );
}

#[test]
fn tier3_seed_partitioning_blocker_accounting_wirelength_tiebreak_and_stitch_repour() {
    // Board with GND (net 0: 3 pads -> initial_missing = 2) and 3 blocking signal nets (1, 2, 3).
    let mut board = two_layer_board(
        vec![net(0, "GND"), net(1, "S1"), net(2, "S2"), net(3, "S3")],
        vec![
            smd_pad(0, NetId(0), LayerId(0), 2_000_000, 10_000_000, 400_000),
            smd_pad(1, NetId(0), LayerId(0), 10_000_000, 10_000_000, 400_000),
            smd_pad(2, NetId(0), LayerId(0), 15_000_000, 10_000_000, 400_000),
            // Blocker net 1 has 2 pads so disconnecting it increases blocker_missing!
            smd_pad(3, NetId(1), LayerId(0), 10_000_000, 12_000_000, 400_000),
            smd_pad(4, NetId(1), LayerId(0), 11_000_000, 12_000_000, 400_000),
        ],
    );
    // Add a foreign zone on L1 for net 3 and two overlapping GND zones on L0/L1 for stitching test.
    board.zones = vec![make_zone_outline(
        NetId(3),
        LayerId(1),
        1_000_000,
        1_000_000,
        5_000_000,
        5_000_000,
    )];

    let locked_fanout = Track {
        net: NetId(0),
        layer: LayerId(0),
        start: Point::nm(2_000_000, 10_000_000),
        end: Point::nm(2_500_000, 10_000_000),
        width: Nm(200_000),
    };
    let unlocked_gnd = Track {
        net: NetId(0),
        layer: LayerId(0),
        start: Point::nm(10_000_000, 10_000_000),
        end: Point::nm(10_500_000, 10_000_000),
        width: Nm(200_000),
    };
    let s1_track = Track {
        net: NetId(1),
        layer: LayerId(0),
        start: Point::nm(10_000_000, 12_000_000),
        end: Point::nm(11_000_000, 12_000_000),
        width: Nm(200_000),
    };
    let s2_track = Track {
        net: NetId(2),
        layer: LayerId(0),
        start: Point::nm(10_000_000, 13_000_000),
        end: Point::nm(11_000_000, 13_000_000),
        width: Nm(200_000),
    };
    let s3_track = Track {
        net: NetId(3),
        layer: LayerId(0),
        start: Point::nm(10_000_000, 18_000_000),
        end: Point::nm(11_000_000, 18_000_000),
        width: Nm(200_000),
    };

    let base_tracks = vec![
        locked_fanout.clone(),
        unlocked_gnd.clone(),
        s1_track.clone(),
        s2_track.clone(),
        s3_track.clone(),
    ];
    let base_pour = fill_zones(&board, &base_tracks, &[]).unwrap();
    let locked_set: FxHashSet<TrackMultiKey> =
        [track_multi_key(&locked_fanout)].into_iter().collect();
    let higher = FxHashSet::default();

    // 1. max_recovery_iterations == 0 must be a no-op.
    {
        let mut tr = base_tracks.clone();
        let mut vs = Vec::new();
        let mut pr = base_pour.clone();
        let mut st = RecoveryStats::default();
        let cfg = PourPipelineConfig {
            max_recovery_iterations: 0,
            ..PourPipelineConfig::default()
        };
        let r = MockRouter::new(|_, _, _| panic!("should not run"));
        recover_tier3_bounded_ripup(
            &r,
            &board,
            NetId(0),
            &mut pr,
            &mut tr,
            &mut vs,
            &locked_set,
            &higher,
            &cfg,
            &mut st,
        )
        .unwrap();
        assert_eq!(st.tier3_iters, 0);
    }

    // 2. initial_missing == 0 must be a no-op.
    {
        let mut tr = base_tracks.clone();
        tr.push(Track {
            net: NetId(0),
            layer: LayerId(0),
            start: Point::nm(2_000_000, 10_000_000),
            end: Point::nm(15_000_000, 10_000_000),
            width: Nm(200_000),
        });
        let mut vs = Vec::new();
        let mut pr = base_pour.clone();
        let mut st = RecoveryStats::default();
        let r = MockRouter::new(|_, _, _| panic!("should not run"));
        recover_tier3_bounded_ripup(
            &r,
            &board,
            NetId(0),
            &mut pr,
            &mut tr,
            &mut vs,
            &locked_set,
            &higher,
            &PourPipelineConfig::default(),
            &mut st,
        )
        .unwrap();
        assert_eq!(st.tier3_iters, 0);
    }

    // 3. Verify iter 0 picks 2 blockers (S1, S2), locks fanout + S3, puts S3 in skip_nets,
    //    rejects a solution that connects GND at the cost of disconnecting S1 (net_missing + blocker_missing),
    //    rejects a solution with equal missing and only 1.0 nm shorter wirelength,
    //    and accepts a solution with equal missing and > 1.0 nm shorter wirelength,
    //    then breaks early once best_missing == 0!
    {
        let mut tr = base_tracks.clone();
        let mut vs = Vec::new();
        let mut pr = base_pour.clone();
        let mut st = RecoveryStats::default();
        let cfg = PourPipelineConfig {
            max_recovery_iterations: 4,
            ..PourPipelineConfig::default()
        };

        let r = MockRouter::new(|_, seed, call_idx| {
            if call_idx == 0 {
                // Iter 0: per_pad_count = (0 + 1) * 2 = 2 -> S1 and S2 selected, S3 skipped!
                assert!(seed.skip_nets.contains(&NetId(3)));
                assert!(!seed.skip_nets.contains(&NetId(0)));
                assert!(!seed.skip_nets.contains(&NetId(1)));
                assert!(!seed.skip_nets.contains(&NetId(2)));
                // Locked fanout and S3 must be in locked_tracks; unlocked GND + S1 + S2 in existing_tracks.
                assert!(
                    seed.locked_tracks
                        .iter()
                        .any(|t| t.net == NetId(0) && t.end == Point::nm(2_500_000, 10_000_000))
                );
                assert!(seed.locked_tracks.iter().any(|t| t.net == NetId(3)));
                assert!(
                    seed.existing_tracks
                        .iter()
                        .any(|t| t.net == NetId(0) && t.start == Point::nm(10_000_000, 10_000_000))
                );
                assert!(seed.existing_tracks.iter().any(|t| t.net == NetId(1)));
                assert!(seed.existing_tracks.iter().any(|t| t.net == NetId(2)));

                // Return a candidate with SAME missing (2) and wirelength shorter by EXACTLY 1.0 nm -> must reject!
                let mut cand = base_tracks.clone();
                cand[1].end = Point::nm(10_499_999, 10_000_000);
                return route_out(cand, Vec::new(), RouteStats::default());
            }
            if call_idx == 1 {
                let mut cand = base_tracks.clone();
                cand.retain(|t| t.net != NetId(1)); // drops 1_000_000 nm track -> much shorter WL, but total_missing = 3!
                return route_out(cand, Vec::new(), RouteStats::default());
            }
            if call_idx == 2 {
                // Partial improvement: connect pad 0 -> pad 1 (net_missing = 1 < 2) even with LONGER wirelength -> must accept!
                let mut cand = base_tracks.clone();
                cand.push(Track {
                    net: NetId(0),
                    layer: LayerId(0),
                    start: Point::nm(2_000_000, 10_000_000),
                    end: Point::nm(10_000_000, 10_000_000),
                    width: Nm(200_000),
                });
                return route_out(cand, Vec::new(), RouteStats::default());
            }
            // call_idx == 3: connect pad 1 -> pad 2 as well (net_missing = 0, blocker_missing = 0) -> must accept & break!
            let mut cand = base_tracks.clone();
            cand.push(Track {
                net: NetId(0),
                layer: LayerId(0),
                start: Point::nm(2_000_000, 10_000_000),
                end: Point::nm(15_000_000, 10_000_000),
                width: Nm(200_000),
            });
            route_out(cand, Vec::new(), RouteStats::default())
        });

        recover_tier3_bounded_ripup(
            &r,
            &board,
            NetId(0),
            &mut pr,
            &mut tr,
            &mut vs,
            &locked_set,
            &higher,
            &cfg,
            &mut st,
        )
        .unwrap();
        assert_eq!(st.tier3_iters, 4);
        assert!(st.modified);
        assert_eq!(missing_pad_connections(&board, NetId(0), &tr, &vs, &pr), 0);
    }

    // 4a. Standalone 1-iter test: equal missing with wirelength shorter by EXACTLY 1.0 nm MUST be rejected!
    {
        let mut tr = base_tracks.clone();
        let mut vs = Vec::new();
        let mut pr = base_pour.clone();
        let mut st = RecoveryStats::default();
        let cfg = PourPipelineConfig {
            max_recovery_iterations: 1,
            ..PourPipelineConfig::default()
        };
        let r = MockRouter::new(|_, _, _| {
            let mut cand = base_tracks.clone();
            cand[1].end = Point::nm(10_499_999, 10_000_000); // exactly 1.0 nm shorter -> cand_wl + 1.0 == best_wirelength
            route_out(cand, Vec::new(), RouteStats::default())
        });
        recover_tier3_bounded_ripup(
            &r,
            &board,
            NetId(0),
            &mut pr,
            &mut tr,
            &mut vs,
            &locked_set,
            &higher,
            &cfg,
            &mut st,
        )
        .unwrap();
        assert!(
            !st.modified,
            "1.0 nm shorter must NOT satisfy cand_wl + 1.0 < best_wirelength"
        );
    }

    // 4b. Test equal total_missing with > 1.0 nm shorter wirelength IS accepted.
    {
        let mut tr = base_tracks.clone();
        let mut vs = Vec::new();
        let mut pr = base_pour.clone();
        let mut st = RecoveryStats::default();
        let cfg = PourPipelineConfig {
            max_recovery_iterations: 1,
            ..PourPipelineConfig::default()
        };
        let r = MockRouter::new(|_, _, _| {
            let mut cand = base_tracks.clone();
            cand[1].end = Point::nm(10_400_000, 10_000_000); // 100_000 nm shorter, same missing = 2
            route_out(cand, Vec::new(), RouteStats::default())
        });
        recover_tier3_bounded_ripup(
            &r,
            &board,
            NetId(0),
            &mut pr,
            &mut tr,
            &mut vs,
            &locked_set,
            &higher,
            &cfg,
            &mut st,
        )
        .unwrap();
        assert!(st.modified);
        assert_eq!(tr[1].end, Point::nm(10_400_000, 10_000_000));
    }

    {
        // Early break when best_missing == 0 on iter 0, AND test `net_missing + blocker_missing` vs `*`
        // by first testing a candidate where net_missing == 0 and blocker_missing == 1 when initial_missing == 1!
        let board_one = two_layer_board(
            vec![net(0, "GND"), net(1, "S1")],
            vec![
                smd_pad(0, NetId(0), LayerId(0), 2_000_000, 10_000_000, 400_000),
                smd_pad(1, NetId(0), LayerId(0), 10_000_000, 10_000_000, 400_000),
                smd_pad(2, NetId(1), LayerId(0), 10_000_000, 12_000_000, 400_000),
                smd_pad(3, NetId(1), LayerId(0), 11_000_000, 12_000_000, 400_000),
            ],
        );
        let mut tr = vec![s1_track.clone()];
        let mut vs = Vec::new();
        let mut pr = PourResult::default();
        let mut st = RecoveryStats::default();
        let cfg = PourPipelineConfig {
            max_recovery_iterations: 3,
            ..PourPipelineConfig::default()
        };
        let r = MockRouter::new(|_, _, call_idx| {
            let gnd_track = Track {
                net: NetId(0),
                layer: LayerId(0),
                start: Point::nm(2_000_000, 10_000_000),
                end: Point::nm(10_000_000, 10_000_000),
                width: Nm(200_000),
            };
            if call_idx == 0 {
                route_out(vec![gnd_track], Vec::new(), RouteStats::default())
            } else {
                route_out(
                    vec![gnd_track, s1_track.clone()],
                    Vec::new(),
                    RouteStats::default(),
                )
            }
        });
        recover_tier3_bounded_ripup(
            &r,
            &board_one,
            NetId(0),
            &mut pr,
            &mut tr,
            &mut vs,
            &FxHashSet::default(),
            &FxHashSet::default(),
            &cfg,
            &mut st,
        )
        .unwrap();
        assert_eq!(st.tier3_iters, 2);
        assert_eq!(st.fill_calls, 0);
        assert!(st.modified);
        assert_eq!(tr.len(), 2);
    }

    // 5. Test stitch_out.placed_vias != 0 triggers re-pour updating cand_pour!
    {
        let mut board_st = two_layer_board(
            vec![net(0, "GND"), net(1, "S1")],
            vec![
                smd_pad(0, NetId(0), LayerId(0), 3_000_000, 10_000_000, 400_000),
                smd_pad(1, NetId(0), LayerId(1), 5_000_000, 10_000_000, 400_000),
            ],
        );
        board_st.layers.push(Layer {
            id: LayerId(2),
            name: "In1.Cu".into(),
            role: LayerRole::Signal,
            thickness: None,
        });
        board_st.pads.push(smd_pad(
            2,
            NetId(1),
            LayerId(2),
            18_000_000,
            18_000_000,
            400_000,
        ));
        board_st.zones = vec![
            make_zone_outline(
                NetId(0),
                LayerId(0),
                2_000_000,
                8_000_000,
                8_000_000,
                12_000_000,
            ),
            make_zone_outline(
                NetId(0),
                LayerId(1),
                2_000_000,
                8_000_000,
                8_000_000,
                12_000_000,
            ),
            make_zone_outline(
                NetId(1),
                LayerId(2),
                1_000_000,
                1_000_000,
                19_000_000,
                19_000_000,
            ),
        ];
        let mut tr = vec![Track {
            net: NetId(1),
            layer: LayerId(0),
            start: Point::nm(6_000_000, 10_000_000),
            end: Point::nm(7_000_000, 10_000_000),
            width: Nm(200_000),
        }];
        let mut vs = Vec::new();
        let mut pr = fill_zones(&board_st, &tr, &vs).unwrap();
        let s1_holes_before: usize = pr
            .zones
            .iter()
            .filter(|z| z.net == NetId(1))
            .flat_map(|z| &z.polygons)
            .map(|p| p.holes.len())
            .sum();
        let mut st = RecoveryStats::default();
        let r = MockRouter::new(|_, _, _| route_out(Vec::new(), Vec::new(), RouteStats::default()));
        recover_tier3_bounded_ripup(
            &r,
            &board_st,
            NetId(0),
            &mut pr,
            &mut tr,
            &mut vs,
            &FxHashSet::default(),
            &FxHashSet::default(),
            &PourPipelineConfig::default(),
            &mut st,
        )
        .unwrap();
        assert!(
            !vs.is_empty(),
            "stitch_net_pours should place a stitching via"
        );
        let s1_holes_after: usize = pr
            .zones
            .iter()
            .filter(|z| z.net == NetId(1))
            .flat_map(|z| &z.polygons)
            .map(|p| p.holes.len())
            .sum();
        assert!(
            s1_holes_after > s1_holes_before,
            "re-pour after stitching must carve clearance hole in foreign L2 zone"
        );
        assert_eq!(
            st.fill_calls, 2,
            "Tier 3 initial fill + post-stitch re-pour must record 2 fill_calls"
        );
    }

    // 6. Test Tier 3 internal Tier 1 dog-bone modification triggers re-pour and increments fill_calls.
    {
        let mut board_t1 = two_layer_board(
            vec![net(0, "GND"), net(1, "S1")],
            vec![
                tht_pad(0, NetId(0), 4_000_000, 10_000_000, 1_200_000),
                smd_pad(1, NetId(0), LayerId(0), 14_000_000, 10_000_000, 1_000_000),
                smd_pad(2, NetId(1), LayerId(0), 14_000_000, 5_000_000, 600_000),
                smd_pad(3, NetId(1), LayerId(0), 14_000_000, 15_000_000, 600_000),
            ],
        );
        board_t1.zones = vec![make_zone_outline(
            NetId(0),
            LayerId(1),
            1_500_000,
            1_500_000,
            18_500_000,
            18_500_000,
        )];
        // S1 track runs right across G2 so Tier 3 selects S1 as blocker; MockRouter moves S1
        // out of the way (away from G2), enabling internal Tier 1 dog-bone to connect G2!
        let blocking_s1 = Track {
            net: NetId(1),
            layer: LayerId(0),
            start: Point::nm(14_000_000, 5_000_000),
            end: Point::nm(14_000_000, 15_000_000),
            width: Nm(200_000),
        };
        let moved_s1 = vec![
            Track {
                net: NetId(1),
                layer: LayerId(0),
                start: Point::nm(14_000_000, 5_000_000),
                end: Point::nm(18_000_000, 5_000_000),
                width: Nm(200_000),
            },
            Track {
                net: NetId(1),
                layer: LayerId(0),
                start: Point::nm(18_000_000, 5_000_000),
                end: Point::nm(18_000_000, 15_000_000),
                width: Nm(200_000),
            },
            Track {
                net: NetId(1),
                layer: LayerId(0),
                start: Point::nm(18_000_000, 15_000_000),
                end: Point::nm(14_000_000, 15_000_000),
                width: Nm(200_000),
            },
        ];
        let mut tr = vec![blocking_s1];
        let mut vs = Vec::new();
        let mut pr = fill_zones(&board_t1, &tr, &vs).unwrap();
        let mut st = RecoveryStats::default();
        let r = MockRouter::new(move |_, _, _| {
            route_out(moved_s1.clone(), Vec::new(), RouteStats::default())
        });
        recover_tier3_bounded_ripup(
            &r,
            &board_t1,
            NetId(0),
            &mut pr,
            &mut tr,
            &mut vs,
            &FxHashSet::default(),
            &FxHashSet::default(),
            &PourPipelineConfig::default(),
            &mut st,
        )
        .unwrap();
        assert!(st.modified);
        assert!(
            !vs.is_empty(),
            "Tier 3 internal Tier 1 dog-bone must place a via"
        );
        assert_eq!(
            st.fill_calls, 0,
            "same-net GND-only Tier 3 + internal Tier 1 uses re_extract_only (0 i_overlay fills)"
        );
    }

    // 7. Verify Tier 2 uses re_extract_only on same-net-only board (0 i_overlay fills).
    {
        let mut board_t2 = two_layer_board(
            vec![net(0, "GND")],
            vec![
                smd_pad(0, NetId(0), LayerId(0), 4_000_000, 10_000_000, 1_000_000),
                smd_pad(1, NetId(0), LayerId(0), 16_000_000, 10_000_000, 1_000_000),
            ],
        );
        board_t2.zones = vec![make_zone_outline(
            NetId(0),
            LayerId(0),
            1_500_000,
            6_000_000,
            8_000_000,
            14_000_000,
        )];
        let mut tr = Vec::new();
        let mut vs = Vec::new();
        let mut pr = fill_zones(&board_t2, &tr, &vs).unwrap();
        let mut st = RecoveryStats::default();
        let r = MockRouter::new(|_, _, _| {
            route_out(
                vec![Track {
                    net: NetId(0),
                    layer: LayerId(0),
                    start: Point::nm(4_000_000, 10_000_000),
                    end: Point::nm(16_000_000, 10_000_000),
                    width: Nm(200_000),
                }],
                Vec::new(),
                RouteStats::default(),
            )
        });
        recover_tier2_pour_aware(
            &r,
            &board_t2,
            NetId(0),
            &mut pr,
            &mut tr,
            &mut vs,
            &PourPipelineConfig::default(),
            &mut st,
        )
        .unwrap();
        assert_eq!(st.tier2_runs, 1);
        assert_eq!(st.fill_calls, 0);
        assert!(st.modified);
    }
}

#[test]
fn tier1_dogbone_necks_down_wide_net_for_flanked_stranded_smd_pad() {
    let pwr = Net {
        id: NetId(0),
        name: "PWR".into(),
        trace_width: Some(Nm::from_mm(0.8)),
        min_trace_width: Some(Nm::from_mm(0.2)),
        clearance: None,
        via_diameter: None,
        via_drill: None,
    };
    let sig = net(1, "SIG");

    // Stranded F.Cu narrow rect pad flanked by foreign pads leaving a 1.10 mm gap:
    // 0.8 mm stub needs 1.20 mm gap (fails); 0.3 mm stub needs 0.70 mm gap (succeeds).
    let stranded = Pad {
        id: PadId(0),
        name: "P_STRANDED".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(10.0, 10.0),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Rect {
            width: Nm::from_mm(0.3),
            height: Nm::from_mm(0.8),
        },
        rotation_mdeg: 0,
        layers: LayerSet::Single(LayerId(0)),
        net: Some(NetId(0)),
        drill: None,
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    let flank_l = Pad {
        id: PadId(1),
        name: "FLANK_L".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(9.30, 10.0),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Rect {
            width: Nm::from_mm(0.3),
            height: Nm::from_mm(2.0),
        },
        rotation_mdeg: 0,
        layers: LayerSet::Single(LayerId(0)),
        net: Some(NetId(1)),
        drill: None,
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    let flank_r = Pad {
        id: PadId(2),
        name: "FLANK_R".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(10.70, 10.0),
        copper_offset: pcb_core::Point::ORIGIN,
        shape: PadShape::Rect {
            width: Nm::from_mm(0.3),
            height: Nm::from_mm(2.0),
        },
        rotation_mdeg: 0,
        layers: LayerSet::Single(LayerId(0)),
        net: Some(NetId(1)),
        drill: None,
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    // Primary pad connected to B.Cu pour.
    let primary = tht_pad(3, NetId(0), 4_000_000, 10_000_000, 1_200_000);

    let mut board = two_layer_board(vec![pwr, sig], vec![stranded, flank_l, flank_r, primary]);
    board.rules.trace_width = Nm::from_mm(0.25);
    board.rules.clearance = Nm::from_mm(0.2);
    board.rules.min_clearance = Some(Nm::from_mm(0.2));
    board.rules.via_diameter = Nm::from_mm(0.5);
    board.rules.via_drill = Nm::from_mm(0.25);
    board.rules.via_in_pad = pcb_core::ViaInPadPolicy::Disallow;

    let pour = PourResult {
        zones: vec![filled_zone(
            NetId(0),
            LayerId(1),
            vec![rect_poly(1_000_000, 1_000_000, 19_000_000, 19_000_000)],
        )],
        dead_copper: Vec::new(),
        starved_thermals: Vec::new(),
        isolated_thermal_islands: Vec::new(),
    };

    let mut tracks = Vec::new();
    let mut vias = Vec::new();
    let mut stats = RecoveryStats::default();
    recover_tier1_dogbone(
        &board,
        NetId(0),
        &pour,
        &mut tracks,
        &mut vias,
        &PourPipelineConfig::default(),
        &mut stats,
    );

    assert!(
        stats.modified,
        "tier-1 dogbone should recover flanked pad via neckdown"
    );
    assert_eq!(stats.tier1_tracks, 1);
    assert_eq!(stats.tier1_vias, 1);
    assert_eq!(tracks.len(), 1);
    assert_eq!(
        tracks[0].width,
        Nm::from_mm(0.3),
        "tier-1 dogbone should pick pad min_extent 0.3 mm on the width-first ladder"
    );
    assert_eq!(
        missing_pad_connections(&board, NetId(0), &tracks, &vias, &pour),
        0
    );
}

#[test]
fn tier2_and_tier3_speculative_rejection_preserves_committed_state_and_tiebreak() {
    // Board with GND (net 0: 2 pads on F.Cu) and a foreign VCC zone on F.Cu + signal blocker net 1.
    let mut board = two_layer_board(
        vec![net(0, "GND"), net(1, "SIG"), net(2, "VCC")],
        vec![
            smd_pad(0, NetId(0), LayerId(0), 2_000_000, 10_000_000, 400_000),
            smd_pad(1, NetId(0), LayerId(0), 10_000_000, 10_000_000, 400_000),
            smd_pad(2, NetId(1), LayerId(0), 10_000_000, 11_000_000, 400_000),
            smd_pad(3, NetId(1), LayerId(0), 12_000_000, 11_000_000, 400_000),
            smd_pad(4, NetId(2), LayerId(0), 17_000_000, 17_000_000, 600_000),
        ],
    );
    // Foreign VCC zone on F.Cu so any GND track on F.Cu dirties F.Cu (`did_fill == true`).
    board.zones = vec![make_zone_outline(
        NetId(2),
        LayerId(0),
        1_000_000,
        1_000_000,
        19_000_000,
        19_000_000,
    )];

    let ctx = PourContext::new(&board).unwrap();
    let initial_tracks = vec![Track {
        net: NetId(1),
        layer: LayerId(0),
        start: Point::nm(10_000_000, 11_000_000),
        end: Point::nm(12_000_000, 11_000_000),
        width: Nm(200_000),
    }];
    let mut state = ctx.fill_initial(&board, &initial_tracks, &[]).unwrap();
    let committed_result_before = state.result.clone();
    let committed_cands_before = state.candidates_by_layer.clone();

    // 1. Tier 2 speculative rejection: router returns a non-improving GND track on F.Cu.
    //    Must increment `fill_calls` (evaluated on dirty F.Cu) yet leave `tracks` and
    //    committed `state` untouched.
    let mut tracks = initial_tracks.clone();
    let mut vias = Vec::new();
    let mut stats = RecoveryStats::default();
    let rejecting_t2 = MockRouter::new(|_, _, _| {
        route_out(
            vec![Track {
                net: NetId(0),
                layer: LayerId(0),
                start: Point::nm(2_000_000, 10_000_000),
                end: Point::nm(4_000_000, 10_000_000),
                width: Nm(200_000),
            }],
            Vec::new(),
            RouteStats::default(),
        )
    });
    super::recover_tier2_pour_aware(
        &rejecting_t2,
        &RecoveryContext::new(&board, &ctx, &PourPipelineConfig::default(), None),
        &mut RecoveryState {
            state: &mut state,
            tracks: &mut tracks,
            vias: &mut vias,
            stats: &mut stats,
        },
        NetId(0),
        &FxHashSet::default(),
    )
    .unwrap();
    assert_eq!(stats.tier2_runs, 1);
    assert_eq!(stats.fill_calls, 1);
    assert!(!stats.modified);
    assert_eq!(tracks, initial_tracks);
    assert_eq!(state.result, committed_result_before);
    assert_eq!(state.candidates_by_layer, committed_cands_before);

    // 2. Tier 3 speculative rejection & wirelength tie-break:
    //    - Attempt 1: connects GND with a 10mm track + preserves SIG (total_missing 1 -> 0 -> ACCEPTED!)
    //      Wait: to test rejection BEFORE acceptance, run 3 iterations where:
    //      - Iter 0: breaks SIG (total_missing stays 1, wirelength longer) -> REJECTED, state unchanged!
    //      - Iter 1: connects SIG only (same total_missing = 1, wirelength 2_000_000 vs 2_000_000 -> NOT > 1.0 nm shorter) -> REJECTED!
    //      - Iter 2: connects SIG with a shorter track? Better: start with a 3 mm SIG track (detour),
    //        Iter 0 worsens missing (2 > 1) -> rejected,
    //        Iter 1 ties missing (1 == 1) with 2_999_999.5 nm (within 1.0 nm) -> rejected,
    //        Iter 2 ties missing (1 == 1) with 2_000_000 nm (> 1.0 nm shorter) -> ACCEPTED and state updated!
    let detour_sig = vec![
        Track {
            net: NetId(1),
            layer: LayerId(0),
            start: Point::nm(10_000_000, 11_000_000),
            end: Point::nm(11_000_000, 12_000_000),
            width: Nm(200_000),
        },
        Track {
            net: NetId(1),
            layer: LayerId(0),
            start: Point::nm(11_000_000, 12_000_000),
            end: Point::nm(12_000_000, 11_000_000),
            width: Nm(200_000),
        },
    ];
    let mut t3_state = ctx.fill_initial(&board, &detour_sig, &[]).unwrap();
    let t3_state_before_res = t3_state.result.clone();
    let t3_state_before_cands = t3_state.candidates_by_layer.clone();
    let mut t3_tracks = detour_sig.clone();
    let mut t3_vias = Vec::new();
    let mut t3_stats = RecoveryStats::default();
    let cfg = PourPipelineConfig {
        max_recovery_iterations: 2,
        ..PourPipelineConfig::default()
    };

    // Case A: Both iterations fail to improve (iter 0 worsens missing; iter 1 ties missing with identical wl).
    let call_a = std::sync::atomic::AtomicUsize::new(0);
    let t3_reject_router = MockRouter::new(move |_, _, _| {
        let idx = call_a.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
        if idx == 0 {
            // Drops SIG completely -> total_missing = 2 (worse than 1) -> REJECTED.
            route_out(Vec::new(), Vec::new(), RouteStats::default())
        } else {
            // Returns exact same detour SIG -> total_missing = 1, wl identical -> REJECTED.
            route_out(detour_sig.clone(), Vec::new(), RouteStats::default())
        }
    });
    super::recover_tier3_bounded_ripup(
        &t3_reject_router,
        &RecoveryContext::new(&board, &ctx, &cfg, None),
        &mut RecoveryState {
            state: &mut t3_state,
            tracks: &mut t3_tracks,
            vias: &mut t3_vias,
            stats: &mut t3_stats,
        },
        NetId(0),
        &FxHashSet::default(),
        &FxHashSet::default(),
        &FxHashSet::default(),
    )
    .unwrap();
    assert_eq!(t3_stats.tier3_iters, 2);
    assert!(t3_stats.fill_calls >= 2);
    assert!(!t3_stats.modified);
    assert_eq!(t3_state.result, t3_state_before_res);
    assert_eq!(t3_state.candidates_by_layer, t3_state_before_cands);

    // Case B: Iter 0 ties missing (1 == 1) with a straight 2 mm SIG track (> 1.0 nm shorter than ~2.828 mm detour)
    // -> ACCEPTED in-place and `t3_state.result` matches uncached `fill_zones`!
    let mut t3_stats_b = RecoveryStats::default();
    let straight_sig = vec![Track {
        net: NetId(1),
        layer: LayerId(0),
        start: Point::nm(10_000_000, 11_000_000),
        end: Point::nm(12_000_000, 11_000_000),
        width: Nm(200_000),
    }];
    let straight_sig_ret = straight_sig.clone();
    let t3_tiebreak_router = MockRouter::new(move |_, _, _| {
        route_out(straight_sig_ret.clone(), Vec::new(), RouteStats::default())
    });
    let cfg_one = PourPipelineConfig {
        max_recovery_iterations: 1,
        ..PourPipelineConfig::default()
    };
    super::recover_tier3_bounded_ripup(
        &t3_tiebreak_router,
        &RecoveryContext::new(&board, &ctx, &cfg_one, None),
        &mut RecoveryState {
            state: &mut t3_state,
            tracks: &mut t3_tracks,
            vias: &mut t3_vias,
            stats: &mut t3_stats_b,
        },
        NetId(0),
        &FxHashSet::default(),
        &FxHashSet::default(),
        &FxHashSet::default(),
    )
    .unwrap();
    assert!(t3_stats_b.modified);
    assert_eq!(t3_tracks, straight_sig);
    assert_eq!(
        t3_state.result,
        crate::fill_zones(&board, &t3_tracks, &t3_vias).unwrap()
    );
}

#[test]
fn tier2_and_tier3_dirty_layer_filtering_and_internal_tier1_fill_calls_are_exact() {
    // Board with GND (0), blocker SIG (1), foreign zone VCC (2), and unrelated locked net AUX (3).
    let mut board = two_layer_board(
        vec![net(0, "GND"), net(1, "SIG"), net(2, "VCC"), net(3, "AUX")],
        vec![
            smd_pad(0, NetId(0), LayerId(0), 2_000_000, 10_000_000, 400_000),
            smd_pad(1, NetId(0), LayerId(0), 10_000_000, 10_000_000, 400_000),
            smd_pad(2, NetId(1), LayerId(0), 10_000_000, 12_000_000, 400_000),
            smd_pad(3, NetId(1), LayerId(0), 12_000_000, 12_000_000, 400_000),
            smd_pad(4, NetId(2), LayerId(1), 17_000_000, 17_000_000, 600_000),
        ],
    );
    // Foreign VCC zone ONLY on Layer 1 (Layer 0 has NO zones).
    board.zones = vec![make_zone_outline(
        NetId(2),
        LayerId(1),
        1_000_000,
        1_000_000,
        19_000_000,
        19_000_000,
    )];
    let ctx = PourContext::new(&board).unwrap();

    let locked_aux_track = Track {
        net: NetId(3),
        layer: LayerId(1),
        start: Point::nm(3_000_000, 3_000_000),
        end: Point::nm(6_000_000, 3_000_000),
        width: Nm(200_000),
    };
    let locked_aux_via = Via {
        net: NetId(3),
        position: Point::nm(3_000_000, 5_000_000),
        diameter: Nm(600_000),
        drill: Nm(300_000),
        start_layer: LayerId(0),
        end_layer: LayerId(1),
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    let sig_l0_track = Track {
        net: NetId(1),
        layer: LayerId(0),
        start: Point::nm(10_000_000, 12_000_000),
        end: Point::nm(12_000_000, 12_000_000),
        width: Nm(200_000),
    };

    // 1. Tier 2 with a locked foreign via (AUX) on L1 and no GND vias -> must NOT dirty L1!
    {
        let mut tracks = Vec::new();
        let mut vias = vec![locked_aux_via.clone()];
        let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
        let mut stats = RecoveryStats::default();
        let ret_vias = vias.clone();
        let t2_router = MockRouter::new(move |_, _, _| {
            route_out(Vec::new(), ret_vias.clone(), RouteStats::default())
        });
        super::recover_tier2_pour_aware(
            &t2_router,
            &RecoveryContext::new(&board, &ctx, &PourPipelineConfig::default(), None),
            &mut RecoveryState {
                state: &mut state,
                tracks: &mut tracks,
                vias: &mut vias,
                stats: &mut stats,
            },
            NetId(0),
            &FxHashSet::default(),
        )
        .unwrap();
        assert_eq!(stats.fill_calls, 0);
    }

    let cfg1 = PourPipelineConfig {
        max_recovery_iterations: 1,
        ..PourPipelineConfig::default()
    };

    // Put AUX in `higher_priority_nets` so `select_blocking_foreign_nets_per_pad` never rips it up.
    let aux_locked: FxHashSet<NetId> = [NetId(3)].into_iter().collect();

    // 2. Tier 3 with locked AUX track on L1 (no AUX via) while SIG only touches L0 -> fill_calls == 0.
    {
        let mut tracks = vec![sig_l0_track.clone(), locked_aux_track.clone()];
        let mut vias = Vec::new();
        let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
        let mut stats = RecoveryStats::default();
        let ret_tracks = tracks.clone();
        let r = MockRouter::new(move |_, _, _| {
            route_out(ret_tracks.clone(), Vec::new(), RouteStats::default())
        });
        super::recover_tier3_bounded_ripup(
            &r,
            &RecoveryContext::new(&board, &ctx, &cfg1, None),
            &mut RecoveryState {
                state: &mut state,
                tracks: &mut tracks,
                vias: &mut vias,
                stats: &mut stats,
            },
            NetId(0),
            &FxHashSet::default(),
            &FxHashSet::default(),
            &aux_locked,
        )
        .unwrap();
        assert_eq!(stats.fill_calls, 0);
    }

    // 3. Tier 3 with locked AUX via on L1 (no AUX track) while SIG only touches L0 -> fill_calls == 0.
    {
        let mut tracks = vec![sig_l0_track.clone()];
        let mut vias = vec![locked_aux_via.clone()];
        let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
        let mut stats = RecoveryStats::default();
        let ret_tracks = tracks.clone();
        let ret_vias = vias.clone();
        let r = MockRouter::new(move |_, _, _| {
            route_out(ret_tracks.clone(), ret_vias.clone(), RouteStats::default())
        });
        super::recover_tier3_bounded_ripup(
            &r,
            &RecoveryContext::new(&board, &ctx, &cfg1, None),
            &mut RecoveryState {
                state: &mut state,
                tracks: &mut tracks,
                vias: &mut vias,
                stats: &mut stats,
            },
            NetId(0),
            &FxHashSet::default(),
            &FxHashSet::default(),
            &aux_locked,
        )
        .unwrap();
        assert_eq!(stats.fill_calls, 0);
    }

    // 4. Tier 3 reroutes SIG blocker from L0 onto L1 (foreign VCC zone on L1) -> fill_calls == 1.
    {
        let mut tracks = vec![sig_l0_track.clone()];
        let mut vias = Vec::new();
        let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
        let mut stats = RecoveryStats::default();
        let rerouted_l1 = vec![Track {
            net: NetId(1),
            layer: LayerId(1),
            start: Point::nm(10_000_000, 12_000_000),
            end: Point::nm(12_000_000, 12_000_000),
            width: Nm(200_000),
        }];
        let r = MockRouter::new(move |_, _, _| {
            route_out(rerouted_l1.clone(), Vec::new(), RouteStats::default())
        });
        super::recover_tier3_bounded_ripup(
            &r,
            &RecoveryContext::new(&board, &ctx, &cfg1, None),
            &mut RecoveryState {
                state: &mut state,
                tracks: &mut tracks,
                vias: &mut vias,
                stats: &mut stats,
            },
            NetId(0),
            &FxHashSet::default(),
            &FxHashSet::default(),
            &FxHashSet::default(),
        )
        .unwrap();
        assert_eq!(stats.fill_calls, 1);
    }

    // 5. Tier 3 keeps SIG on L0 and places a new GND via spanning L0..L1 (foreign VCC on L1) -> fill_calls == 1.
    {
        let mut tracks = vec![sig_l0_track.clone()];
        let mut vias = Vec::new();
        let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
        let mut stats = RecoveryStats::default();
        let ret_tracks = tracks.clone();
        let new_gnd_via = vec![Via {
            net: NetId(0),
            position: Point::nm(6_000_000, 10_000_000),
            diameter: Nm(600_000),
            drill: Nm(300_000),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        }];
        let r = MockRouter::new(move |_, _, _| {
            route_out(
                ret_tracks.clone(),
                new_gnd_via.clone(),
                RouteStats::default(),
            )
        });
        super::recover_tier3_bounded_ripup(
            &r,
            &RecoveryContext::new(&board, &ctx, &cfg1, None),
            &mut RecoveryState {
                state: &mut state,
                tracks: &mut tracks,
                vias: &mut vias,
                stats: &mut stats,
            },
            NetId(0),
            &FxHashSet::default(),
            &FxHashSet::default(),
            &FxHashSet::default(),
        )
        .unwrap();
        assert_eq!(stats.fill_calls, 1);
    }

    // 6. Tier 3 moves a blocking SIG track on L0 (foreign VCC zone on L0, GND zone on L1)
    //    so internal Tier 1 dogbone places a GND stub+via on L0, dirtying L0 a second time
    //    -> `stats.fill_calls == 2` (kills `+=` -> `-=` and `*=` at internal Tier 1 refill!).
    {
        let mut b6 = two_layer_board(
            vec![net(0, "GND"), net(1, "SIG"), net(2, "VCC")],
            vec![
                tht_pad(0, NetId(0), 4_000_000, 10_000_000, 1_200_000),
                smd_pad(1, NetId(0), LayerId(0), 12_000_000, 10_000_000, 400_000),
                smd_pad(2, NetId(1), LayerId(0), 11_000_000, 14_000_000, 400_000),
                smd_pad(3, NetId(1), LayerId(0), 13_000_000, 14_000_000, 400_000),
                smd_pad(4, NetId(2), LayerId(0), 17_000_000, 17_000_000, 600_000),
            ],
        );
        // Foreign VCC zone on L0; GND zone on L1.
        b6.zones = vec![
            make_zone_outline(
                NetId(2),
                LayerId(0),
                1_000_000,
                1_000_000,
                19_000_000,
                19_000_000,
            ),
            make_zone_outline(
                NetId(0),
                LayerId(1),
                1_000_000,
                1_000_000,
                19_000_000,
                19_000_000,
            ),
        ];
        let ctx6 = PourContext::new(&b6).unwrap();
        let blocker_near_pad = Track {
            net: NetId(1),
            layer: LayerId(0),
            start: Point::nm(11_000_000, 10_400_000),
            end: Point::nm(13_000_000, 10_400_000),
            width: Nm(200_000),
        };
        let mut tracks6 = vec![blocker_near_pad];
        let mut vias6 = Vec::new();
        let mut state6 = ctx6.fill_initial(&b6, &tracks6, &vias6).unwrap();
        let mut stats6 = RecoveryStats::default();
        let moved_sig = vec![Track {
            net: NetId(1),
            layer: LayerId(0),
            start: Point::nm(11_000_000, 14_000_000),
            end: Point::nm(13_000_000, 14_000_000),
            width: Nm(200_000),
        }];
        let r6 = MockRouter::new(move |_, _, _| {
            route_out(moved_sig.clone(), Vec::new(), RouteStats::default())
        });
        super::recover_tier3_bounded_ripup(
            &r6,
            &RecoveryContext::new(&b6, &ctx6, &cfg1, None),
            &mut RecoveryState {
                state: &mut state6,
                tracks: &mut tracks6,
                vias: &mut vias6,
                stats: &mut stats6,
            },
            NetId(0),
            &FxHashSet::default(),
            &FxHashSet::default(),
            &FxHashSet::default(),
        )
        .unwrap();
        assert!(stats6.modified);
        assert_eq!(stats6.fill_calls, 2);
        assert_eq!(
            missing_pad_connections(&b6, NetId(0), &tracks6, &vias6, &state6.result),
            0
        );
        assert_eq!(
            state6.result,
            crate::fill_zones(&b6, &tracks6, &vias6).unwrap()
        );
    }
}

#[test]
fn recovery_tier2_and_tier3_honor_cancel_only_observer() {
    use std::sync::atomic::{AtomicBool, Ordering};

    struct FlagObserver {
        cancelled: AtomicBool,
        events_seen: AtomicUsize,
    }
    impl RouteObserver for FlagObserver {
        fn on_event(&mut self, _event: RouteEvent) -> ControlFlow<()> {
            self.events_seen.fetch_add(1, Ordering::SeqCst);
            ControlFlow::Continue(())
        }
        fn is_cancelled(&self) -> bool {
            self.cancelled.load(Ordering::SeqCst)
        }
    }

    // Router that asserts CancelOnlyObserver::wants_events() == false and flips cancel mid-call.
    struct CancellingInner<'a>(&'a AtomicBool);
    impl Router for CancellingInner<'_> {
        fn name(&self) -> &str {
            "cancelling-inner"
        }
        fn route(&self, _board: &Board) -> Result<RouteOutput, RouteError> {
            unreachable!()
        }
    }
    impl SeededRouter for CancellingInner<'_> {
        fn route_seeded(
            &self,
            _board: &Board,
            _seed: &RouteSeed,
        ) -> Result<RouteOutput, RouteError> {
            unreachable!()
        }
        fn route_seeded_observed(
            &self,
            _board: &Board,
            _seed: &RouteSeed,
            observer: Option<&mut (dyn RouteObserver + '_)>,
        ) -> Result<RouteOutput, RouteError> {
            let obs = observer.expect("CancelOnlyObserver must be passed");
            assert!(
                !obs.wants_events(),
                "recovery sub-call must suppress events"
            );
            assert!(!obs.is_cancelled());
            self.0.store(true, Ordering::SeqCst);
            assert!(obs.is_cancelled());
            Err(RouteError::Cancelled)
        }
    }

    let mut board = two_layer_board(
        vec![net(0, "GND"), net(1, "SIG")],
        vec![
            smd_pad(0, NetId(0), LayerId(0), 2_000_000, 10_000_000, 400_000),
            smd_pad(1, NetId(0), LayerId(0), 10_000_000, 10_000_000, 400_000),
            smd_pad(2, NetId(1), LayerId(0), 10_000_000, 12_000_000, 400_000),
            smd_pad(3, NetId(1), LayerId(0), 12_000_000, 12_000_000, 400_000),
        ],
    );
    board.zones = vec![make_zone_outline(
        NetId(0),
        LayerId(1),
        1_000_000,
        1_000_000,
        19_000_000,
        19_000_000,
    )];
    let ctx = PourContext::new(&board).unwrap();
    let blocker = Track {
        net: NetId(1),
        layer: LayerId(0),
        start: Point::nm(10_000_000, 12_000_000),
        end: Point::nm(12_000_000, 12_000_000),
        width: Nm(200_000),
    };
    let mut tracks = vec![blocker];
    let mut vias = Vec::new();
    let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
    let mut stats = RecoveryStats::default();

    // Pre-cancelled observer aborts before calling inner router.
    let pre = FlagObserver {
        cancelled: AtomicBool::new(true),
        events_seen: AtomicUsize::new(0),
    };
    let inner_pre = CancellingInner(&pre.cancelled);
    assert_eq!(
        super::recover_tier2_pour_aware(
            &inner_pre,
            &RecoveryContext::new(&board, &ctx, &PourPipelineConfig::default(), Some(&pre)),
            &mut RecoveryState {
                state: &mut state,
                tracks: &mut tracks,
                vias: &mut vias,
                stats: &mut stats
            },
            NetId(0),
            &FxHashSet::default()
        ),
        Err(RouteError::Cancelled)
    );
    assert_eq!(
        super::recover_tier3_bounded_ripup(
            &inner_pre,
            &RecoveryContext::new(&board, &ctx, &PourPipelineConfig::default(), Some(&pre)),
            &mut RecoveryState {
                state: &mut state,
                tracks: &mut tracks,
                vias: &mut vias,
                stats: &mut stats
            },
            NetId(0),
            &FxHashSet::default(),
            &FxHashSet::default(),
            &FxHashSet::default()
        ),
        Err(RouteError::Cancelled)
    );

    // Mid-call cancellation propagates through CancelOnlyObserver in both Tier 2 and Tier 3.
    let obs2 = FlagObserver {
        cancelled: AtomicBool::new(false),
        events_seen: AtomicUsize::new(0),
    };
    let inner2 = CancellingInner(&obs2.cancelled);
    assert_eq!(
        super::recover_tier2_pour_aware(
            &inner2,
            &RecoveryContext::new(&board, &ctx, &PourPipelineConfig::default(), Some(&obs2)),
            &mut RecoveryState {
                state: &mut state,
                tracks: &mut tracks,
                vias: &mut vias,
                stats: &mut stats
            },
            NetId(0),
            &FxHashSet::default()
        ),
        Err(RouteError::Cancelled)
    );
    assert_eq!(obs2.events_seen.load(Ordering::SeqCst), 0);

    let obs3 = FlagObserver {
        cancelled: AtomicBool::new(false),
        events_seen: AtomicUsize::new(0),
    };
    let inner3 = CancellingInner(&obs3.cancelled);
    assert_eq!(
        super::recover_tier3_bounded_ripup(
            &inner3,
            &RecoveryContext::new(&board, &ctx, &PourPipelineConfig::default(), Some(&obs3)),
            &mut RecoveryState {
                state: &mut state,
                tracks: &mut tracks,
                vias: &mut vias,
                stats: &mut stats
            },
            NetId(0),
            &FxHashSet::default(),
            &FxHashSet::default(),
            &FxHashSet::default()
        ),
        Err(RouteError::Cancelled)
    );
    assert_eq!(obs3.events_seen.load(Ordering::SeqCst), 0);
}

#[test]
fn tier1_dogbone_terminates_cleanly_on_i64_max_radius() {
    let mut b = Board::builder("tier1_max_radius", Rect::from_mm(0.0, 0.0, 10.0, 10.0));
    let gnd = b.add_net("GND");
    b.add_pad(
        "G1",
        Point::mm(2.0, 5.0),
        PadShape::Rect {
            width: Nm::from_mm(0.8),
            height: Nm::from_mm(0.8),
        },
        0,
        LayerSet::Single(LayerId::TOP),
        Some(gnd),
        None,
    );
    b.add_pad(
        "G2",
        Point::mm(8.0, 5.0),
        PadShape::Rect {
            width: Nm::from_mm(0.8),
            height: Nm::from_mm(0.8),
        },
        0,
        LayerSet::Single(LayerId::TOP),
        Some(gnd),
        None,
    );
    // Full-board Keepout prevents any dog-bone stub or via from being legal,
    // forcing the ring search loop all the way to its upper bound.
    b.add_keepout(
        "block_all",
        Rect::from_mm(0.0, 0.0, 10.0, 10.0),
        LayerSet::All,
    );
    let board = b.build();

    let pour = PourResult {
        zones: vec![pcb_core::FilledZone {
            net: gnd,
            layer: LayerId::TOP,
            polygons: vec![pcb_core::FilledPolygon::solid(Polygon::from_rect(
                Rect::from_mm(7.0, 4.0, 9.0, 6.0),
            ))],
            clearance: None,
            kind: pcb_core::FilledZoneKind::Pour,
        }],
        dead_copper: Vec::new(),
        starved_thermals: Vec::new(),
        isolated_thermal_islands: Vec::new(),
    };

    let ctx = PourContext::new(&board).expect("pour context");
    let mut tracks = Vec::new();
    let mut vias = Vec::new();
    let mut stats = RecoveryStats::default();
    let cfg = PourPipelineConfig {
        dogbone_max_radius: Some(Nm(i64::MAX)),
        ..PourPipelineConfig::default()
    };

    let rcx = RecoveryContext::new(&board, &ctx, &cfg, None);
    super::recover_tier1_dogbone(&rcx, gnd, &pour, &mut tracks, &mut vias, &mut stats);
    assert!(!stats.modified);
    assert!(tracks.is_empty());
    assert!(vias.is_empty());
}

#[test]
fn tier1_probes_all_routable_flashed_layers_with_shortest_and_layer_order_tiebreak() {
    // Subcase A: Stranded all-layer THT pad blocked on L0 by a track keepout on L0,
    // while L1 has a live GND pour 250um east -> Tier 1 escapes on L1 with a direct stub!
    let mut b_a = two_layer_board(
        vec![net(0, "GND")],
        vec![
            tht_pad(0, NetId(0), 2_000_000, 10_000_000, 600_000),
            tht_pad(1, NetId(0), 10_000_000, 10_000_000, 400_000),
        ],
    );
    b_a.keepouts.push(pcb_core::Keepout {
        name: "block_l0".into(),
        rect: Rect::new(
            Point::nm(8_000_000, 8_000_000),
            Point::nm(12_000_000, 12_000_000),
        ),
        polygon: None,
        layers: LayerSet::Single(LayerId(0)),
        restrictions: pcb_core::KeepoutRestrictions {
            tracks: true,
            vias: false,
            copper_pours: false,
        },
    });
    let pour_a = PourResult {
        zones: vec![filled_zone(
            NetId(0),
            LayerId(1),
            vec![rect_poly(1_000_000, 8_000_000, 9_750_000, 12_000_000)],
        )],
        dead_copper: Vec::new(),
        starved_thermals: Vec::new(),
        isolated_thermal_islands: Vec::new(),
    };
    let mut tracks_a = Vec::new();
    let mut vias_a = Vec::new();
    let mut stats_a = RecoveryStats::default();
    recover_tier1_dogbone(
        &b_a,
        NetId(0),
        &pour_a,
        &mut tracks_a,
        &mut vias_a,
        &PourPipelineConfig::default(),
        &mut stats_a,
    );
    assert_eq!(stats_a.tier1_tracks, 1);
    assert_eq!(stats_a.tier1_vias, 0);
    assert_eq!(tracks_a[0].layer, LayerId(1));

    // Subcase B: Both L0 and L1 are open, L0 pour is 500um west (ring 4), L1 pour is 250um
    // west (ring 2) -> Tier 1 selects the SHORTER stub on L1!
    let b_b = two_layer_board(
        vec![net(0, "GND")],
        vec![
            tht_pad(0, NetId(0), 2_000_000, 10_000_000, 600_000),
            tht_pad(1, NetId(0), 10_000_000, 10_000_000, 400_000),
        ],
    );
    let pour_b = PourResult {
        zones: vec![
            filled_zone(
                NetId(0),
                LayerId(0),
                vec![rect_poly(1_000_000, 8_000_000, 9_500_000, 12_000_000)],
            ),
            filled_zone(
                NetId(0),
                LayerId(1),
                vec![rect_poly(1_000_000, 8_000_000, 9_750_000, 12_000_000)],
            ),
        ],
        dead_copper: Vec::new(),
        starved_thermals: Vec::new(),
        isolated_thermal_islands: Vec::new(),
    };
    let mut tracks_b = Vec::new();
    let mut vias_b = Vec::new();
    let mut stats_b = RecoveryStats::default();
    recover_tier1_dogbone(
        &b_b,
        NetId(0),
        &pour_b,
        &mut tracks_b,
        &mut vias_b,
        &PourPipelineConfig::default(),
        &mut stats_b,
    );
    assert_eq!(stats_b.tier1_tracks, 1);
    assert_eq!(stats_b.tier1_vias, 0);
    assert_eq!(tracks_b[0].layer, LayerId(1));
    assert_eq!(tracks_b[0].end, Point::nm(9_750_000, 10_000_000));

    // Subcase C: Equal shortest ring (250um) on L0 (to the North, k=4) and L1 (to the East, k=0)
    // -> deterministic stackup layer-order tie-breaking selects L0 over L1!
    let pour_c = PourResult {
        zones: vec![
            filled_zone(
                NetId(0),
                LayerId(0),
                vec![rect_poly(1_000_000, 10_250_000, 12_000_000, 13_000_000)],
            ),
            filled_zone(
                NetId(0),
                LayerId(1),
                vec![rect_poly(10_250_000, 8_000_000, 15_000_000, 12_000_000)],
            ),
        ],
        dead_copper: Vec::new(),
        starved_thermals: Vec::new(),
        isolated_thermal_islands: Vec::new(),
    };
    let b_c = two_layer_board(
        vec![net(0, "GND")],
        vec![
            tht_pad(0, NetId(0), 11_000_000, 11_000_000, 600_000),
            tht_pad(1, NetId(0), 10_000_000, 10_000_000, 400_000),
        ],
    );
    let mut tracks_c = Vec::new();
    let mut vias_c = Vec::new();
    let mut stats_c = RecoveryStats::default();
    recover_tier1_dogbone(
        &b_c,
        NetId(0),
        &pour_c,
        &mut tracks_c,
        &mut vias_c,
        &PourPipelineConfig::default(),
        &mut stats_c,
    );
    assert_eq!(stats_c.tier1_tracks, 1);
    assert_eq!(stats_c.tier1_vias, 0);
    assert_eq!(
        tracks_c[0].layer,
        LayerId(0),
        "stackup layer order (L0 before L1) must win ties at equal ring radius"
    );
}

#[test]
fn tier1_elongated_pad_escapes_along_minor_axis_via_min_extent() {
    // Elongated 3.0mm x 0.4mm SMD pad on L0:
    // - Old isotropic `bounding_radius_nm()` = 1.513mm -> old `min_via_r` = 1.738mm > max_radius (0.8mm)!
    // - New `min(width, height) / 2 + via_r + 25_000` = 200_000 + 200_000 + 25_000 = 425_000 nm
    //   (ring 4 = 500_000 nm). Along ±X (major axis), `is_via_legal` rejects via-in-pad;
    //   along ±Y (minor axis), ring 4 (500_000 nm) clears the 200_000 nm half-height + 200_000 nm via_r!
    let mut board = two_layer_board(
        vec![net(0, "GND")],
        vec![
            tht_pad(0, NetId(0), 2_000_000, 10_000_000, 600_000),
            Pad {
                id: PadId(1),
                name: "ELONG".into(),
                identity: None,
                property: pcb_core::PadProperty::None,
                mask_layers: pcb_core::PadMaskSides::default(),
                position: Point::nm(10_000_000, 10_000_000),
                copper_offset: pcb_core::Point::ORIGIN,
                shape: PadShape::Rect {
                    width: Nm(3_000_000),
                    height: Nm(400_000),
                },
                rotation_mdeg: 0,
                layers: LayerSet::Single(LayerId(0)),
                net: Some(NetId(0)),
                drill: None,
                zone_connect: None,
                clearance: None,
                die_length: pcb_core::Nm::ZERO,
                remove_unused_layers: false,
                keep_end_layers: false,
            },
        ],
    );
    board.rules.via_diameter = Nm(400_000);
    board.rules.via_drill = Nm(200_000);
    board.rules.via_in_pad = pcb_core::ViaInPadPolicy::Disallow;

    let pour = PourResult {
        zones: vec![filled_zone(
            NetId(0),
            LayerId(1),
            vec![rect_poly(1_000_000, 1_000_000, 19_000_000, 19_000_000)],
        )],
        dead_copper: Vec::new(),
        starved_thermals: Vec::new(),
        isolated_thermal_islands: Vec::new(),
    };
    let cfg = PourPipelineConfig {
        dogbone_max_radius: Some(Nm(800_000)),
        ..PourPipelineConfig::default()
    };
    let mut tracks = Vec::new();
    let mut vias = Vec::new();
    let mut stats = RecoveryStats::default();
    recover_tier1_dogbone(
        &board,
        NetId(0),
        &pour,
        &mut tracks,
        &mut vias,
        &cfg,
        &mut stats,
    );
    assert_eq!(stats.tier1_tracks, 1);
    assert_eq!(stats.tier1_vias, 1);
    assert_eq!(vias.len(), 1);
    // Must escape along the minor axis (|dy| > half-height + via_r = 400um) at ring 4 (500um),
    // well inside the old isotropic bounding_radius min_via_r (1.738 mm)!
    let dist = vias[0]
        .position
        .distance_nm(Point::nm(10_000_000, 10_000_000));
    assert!(
        (dist - 500_000.0).abs() < 2.0,
        "expected ring 4 (500um), got {dist}"
    );
    assert!(
        (vias[0].position.y.0 - 10_000_000).abs() > 400_000,
        "via must clear minor-axis half-height + via_r, got {:?}",
        vias[0].position
    );
    assert!(
        StaticLegalityIndex::new(&board).is_via_legal(
            &board,
            NetId(0),
            vias[0].position,
            &[],
            &[],
            0
        ),
        "placed minor-axis via must satisfy exact DRC legality"
    );
}

#[test]
fn tier2_rejects_higher_priority_net_regression_and_accepts_wirelength_tiebreak() {
    // Higher-priority net H (NetId 0) has a narrow horizontal pour bridge on L0 connecting
    // two pads at (2, 10) and (18, 10) across y in [9.4..10.6].
    // Lower-priority net L (NetId 1) has two disconnected pads at (10, 4) and (10, 16) on L0.
    let mut board = two_layer_board(
        vec![net(0, "HIGH"), net(1, "LOW")],
        vec![
            smd_pad(0, NetId(0), LayerId(0), 3_000_000, 10_000_000, 600_000),
            smd_pad(1, NetId(0), LayerId(0), 17_000_000, 10_000_000, 600_000),
            smd_pad(2, NetId(1), LayerId(0), 10_000_000, 4_000_000, 600_000),
            smd_pad(3, NetId(1), LayerId(0), 10_000_000, 16_000_000, 600_000),
        ],
    );
    board.zones = vec![make_zone_outline(
        NetId(0),
        LayerId(0),
        2_000_000,
        9_400_000,
        18_000_000,
        10_600_000,
    )];
    let ctx = PourContext::new(&board).unwrap();
    let higher: FxHashSet<NetId> = [NetId(0)].into_iter().collect();

    // Subcase A: Candidate routes LOW directly through HIGH's narrow L0 pour bridge,
    // connecting LOW (1 -> 0) but severing HIGH (0 -> 1) -> Tier 2 MUST REJECT!
    {
        let mut tracks = Vec::new();
        let mut vias = Vec::new();
        let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
        assert_eq!(
            missing_pad_connections(&board, NetId(0), &tracks, &vias, &state.result),
            0
        );
        let mut stats = RecoveryStats::default();
        let severing_router = MockRouter::new(|_, _, _| {
            route_out(
                vec![Track {
                    net: NetId(1),
                    layer: LayerId(0),
                    start: Point::nm(10_000_000, 4_000_000),
                    end: Point::nm(10_000_000, 16_000_000),
                    width: Nm(600_000),
                }],
                Vec::new(),
                RouteStats::default(),
            )
        });
        super::recover_tier2_pour_aware(
            &severing_router,
            &RecoveryContext::new(&board, &ctx, &PourPipelineConfig::default(), None),
            &mut RecoveryState {
                state: &mut state,
                tracks: &mut tracks,
                vias: &mut vias,
                stats: &mut stats,
            },
            NetId(1),
            &higher,
        )
        .unwrap();
        assert!(
            !stats.modified,
            "Tier 2 must reject candidates that regress a higher_priority_net"
        );
        assert!(tracks.is_empty());
        assert_eq!(
            missing_pad_connections(&board, NetId(0), &tracks, &vias, &state.result),
            0
        );
    }

    // Subcase B: Candidate routes LOW on L1 (not touching HIGH's L0 bridge) -> HIGH stays
    // 0 -> 0 (kills `>` -> `>=` in has_per_net_regression) and LOW drops 1 -> 0 -> ACCEPTS!
    {
        let mut tracks = Vec::new();
        let mut vias = Vec::new();
        let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
        let mut stats = RecoveryStats::default();
        let clean_router = MockRouter::new(|_, _, _| {
            route_out(
                vec![Track {
                    net: NetId(1),
                    layer: LayerId(1),
                    start: Point::nm(10_000_000, 4_000_000),
                    end: Point::nm(10_000_000, 16_000_000),
                    width: Nm(200_000),
                }],
                vec![
                    Via {
                        net: NetId(1),
                        position: Point::nm(10_000_000, 4_000_000),
                        diameter: Nm(400_000),
                        drill: Nm(200_000),
                        start_layer: LayerId(0),
                        end_layer: LayerId(1),
                        protection: None,
                        kind: pcb_core::ViaKind::Standard,
                        flashed_layers: None,
                        remove_unused_layers: false,
                        keep_end_layers: false,
                    },
                    Via {
                        net: NetId(1),
                        position: Point::nm(10_000_000, 16_000_000),
                        diameter: Nm(400_000),
                        drill: Nm(200_000),
                        start_layer: LayerId(0),
                        end_layer: LayerId(1),
                        protection: None,
                        kind: pcb_core::ViaKind::Standard,
                        flashed_layers: None,
                        remove_unused_layers: false,
                        keep_end_layers: false,
                    },
                ],
                RouteStats::default(),
            )
        });
        super::recover_tier2_pour_aware(
            &clean_router,
            &RecoveryContext::new(&board, &ctx, &PourPipelineConfig::default(), None),
            &mut RecoveryState {
                state: &mut state,
                tracks: &mut tracks,
                vias: &mut vias,
                stats: &mut stats,
            },
            NetId(1),
            &higher,
        )
        .unwrap();
        assert!(stats.modified);
        assert_eq!(
            missing_pad_connections(&board, NetId(0), &tracks, &vias, &state.result),
            0
        );
        assert_eq!(
            missing_pad_connections(&board, NetId(1), &tracks, &vias, &state.result),
            0
        );
    }

    // Subcase C: Wirelength tie-break at equal `net_missing` in Tier 2:
    // exactly 1.0 nm shorter rejected, > 1.0 nm shorter accepted.
    {
        let initial_stub = Track {
            net: NetId(1),
            layer: LayerId(0),
            start: Point::nm(10_000_000, 4_000_000),
            end: Point::nm(10_000_000, 6_000_000),
            width: Nm(200_000),
        };
        let mut tracks = vec![initial_stub.clone()];
        let mut vias = Vec::new();
        let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
        let mut stats = RecoveryStats::default();
        let eq_1nm = MockRouter::new(|_, _, _| {
            route_out(
                vec![Track {
                    net: NetId(1),
                    layer: LayerId(0),
                    start: Point::nm(10_000_000, 4_000_000),
                    end: Point::nm(10_000_000, 5_999_999),
                    width: Nm(200_000),
                }],
                Vec::new(),
                RouteStats::default(),
            )
        });
        super::recover_tier2_pour_aware(
            &eq_1nm,
            &RecoveryContext::new(&board, &ctx, &PourPipelineConfig::default(), None),
            &mut RecoveryState {
                state: &mut state,
                tracks: &mut tracks,
                vias: &mut vias,
                stats: &mut stats,
            },
            NetId(1),
            &higher,
        )
        .unwrap();
        assert!(!stats.modified);

        let shorter = MockRouter::new(|_, _, _| {
            route_out(
                vec![Track {
                    net: NetId(1),
                    layer: LayerId(0),
                    start: Point::nm(10_000_000, 4_000_000),
                    end: Point::nm(10_000_000, 5_000_000),
                    width: Nm(200_000),
                }],
                Vec::new(),
                RouteStats::default(),
            )
        });
        super::recover_tier2_pour_aware(
            &shorter,
            &RecoveryContext::new(&board, &ctx, &PourPipelineConfig::default(), None),
            &mut RecoveryState {
                state: &mut state,
                tracks: &mut tracks,
                vias: &mut vias,
                stats: &mut stats,
            },
            NetId(1),
            &higher,
        )
        .unwrap();
        assert!(stats.modified);
        assert_eq!(tracks[0].end, Point::nm(10_000_000, 5_000_000));
    }
}

#[test]
fn tier3_per_net_non_regression_on_blockers_and_higher_priority_nets_and_tuple_acceptance() {
    // Net 0: GND (3 pads -> 2 missing initially)
    // Net 1: B1 (2 pads -> 0 missing initially)
    // Net 2: B2 (3 pads -> 2 missing initially: pad 5..7)
    // Net 3: HIGH (higher_priority_net with L0 pour bridge at y in [16.4..17.6])
    let mut board = two_layer_board(
        vec![net(0, "GND"), net(1, "B1"), net(2, "B2"), net(3, "HIGH")],
        vec![
            smd_pad(0, NetId(0), LayerId(0), 2_000_000, 10_000_000, 400_000),
            smd_pad(1, NetId(0), LayerId(0), 8_000_000, 10_000_000, 400_000),
            smd_pad(2, NetId(0), LayerId(0), 14_000_000, 10_000_000, 400_000),
            // B1: connected initially
            smd_pad(3, NetId(1), LayerId(0), 8_000_000, 12_000_000, 400_000),
            smd_pad(4, NetId(1), LayerId(0), 10_000_000, 12_000_000, 400_000),
            // B2: 3 pads, initially 1 track connects pad 5 -> pad 6, leaving pad 7 disconnected (before_missing = 1)
            smd_pad(5, NetId(2), LayerId(0), 14_000_000, 12_000_000, 400_000),
            smd_pad(6, NetId(2), LayerId(0), 15_500_000, 12_000_000, 400_000),
            smd_pad(7, NetId(2), LayerId(0), 17_000_000, 12_000_000, 400_000),
            // HIGH: connected by L0 pour bridge
            smd_pad(8, NetId(3), LayerId(0), 3_000_000, 17_000_000, 600_000),
            smd_pad(9, NetId(3), LayerId(0), 17_000_000, 17_000_000, 600_000),
        ],
    );
    board.zones = vec![make_zone_outline(
        NetId(3),
        LayerId(0),
        2_000_000,
        16_400_000,
        18_000_000,
        17_600_000,
    )];
    let ctx = PourContext::new(&board).unwrap();
    let higher: FxHashSet<NetId> = [NetId(3)].into_iter().collect();
    let cfg1 = PourPipelineConfig {
        max_recovery_iterations: 1,
        ..PourPipelineConfig::default()
    };

    let b1_ok = Track {
        net: NetId(1),
        layer: LayerId(0),
        start: Point::nm(8_000_000, 12_000_000),
        end: Point::nm(10_000_000, 12_000_000),
        width: Nm(200_000),
    };
    let b2_part1 = Track {
        net: NetId(2),
        layer: LayerId(0),
        start: Point::nm(14_000_000, 12_000_000),
        end: Point::nm(15_500_000, 12_000_000),
        width: Nm(200_000),
    };
    let b2_part2 = Track {
        net: NetId(2),
        layer: LayerId(0),
        start: Point::nm(15_500_000, 12_000_000),
        end: Point::nm(17_000_000, 12_000_000),
        width: Nm(200_000),
    };
    let gnd_full = Track {
        net: NetId(0),
        layer: LayerId(0),
        start: Point::nm(2_000_000, 10_000_000),
        end: Point::nm(14_000_000, 10_000_000),
        width: Nm(200_000),
    };

    // Case A (Review finding #7): GND drops 2 -> 0 while clean blocker B1 regresses 0 -> 1.
    // Old `total_missing = 1 < 2` would commit; new per-net hard gate MUST REJECT!
    {
        let mut tracks = vec![b1_ok.clone(), b2_part1.clone()];
        let mut vias = Vec::new();
        let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
        let mut stats = RecoveryStats::default();
        let r = MockRouter::new(|_, _, _| {
            // Connects all 3 GND pads and keeps B2 at 1 missing, but drops B1 (0 -> 1)!
            route_out(
                vec![gnd_full.clone(), b2_part1.clone()],
                Vec::new(),
                RouteStats::default(),
            )
        });
        super::recover_tier3_bounded_ripup(
            &r,
            &RecoveryContext::new(&board, &ctx, &cfg1, None),
            &mut RecoveryState {
                state: &mut state,
                tracks: &mut tracks,
                vias: &mut vias,
                stats: &mut stats,
            },
            NetId(0),
            &FxHashSet::default(),
            &FxHashSet::default(),
            &higher,
        )
        .unwrap();
        assert!(
            !stats.modified,
            "Tier 3 must reject candidate that disconnects clean blocker B1 even when GND improves 2 -> 0"
        );
    }

    // Case B1 (Review finding #7): Pre-broken blocker B2 stays at 1 -> 1 while GND drops 1 -> 0.
    // Old code had `best_missing = 1`, `total_missing = 0 + 1 = 1` (rejected!);
    // new `(0, 1) < (1, 1)` MUST ACCEPT!
    {
        let gnd_half = Track {
            net: NetId(0),
            layer: LayerId(0),
            start: Point::nm(2_000_000, 10_000_000),
            end: Point::nm(8_000_000, 10_000_000),
            width: Nm(200_000),
        };
        let mut tracks = vec![gnd_half, b1_ok.clone(), b2_part1.clone()];
        let mut vias = Vec::new();
        let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
        let mut stats = RecoveryStats::default();
        let r = MockRouter::new(|_, _, _| {
            route_out(
                vec![gnd_full.clone(), b1_ok.clone(), b2_part1.clone()],
                Vec::new(),
                RouteStats::default(),
            )
        });
        super::recover_tier3_bounded_ripup(
            &r,
            &RecoveryContext::new(&board, &ctx, &cfg1, None),
            &mut RecoveryState {
                state: &mut state,
                tracks: &mut tracks,
                vias: &mut vias,
                stats: &mut stats,
            },
            NetId(0),
            &FxHashSet::default(),
            &FxHashSet::default(),
            &higher,
        )
        .unwrap();
        assert!(
            stats.modified,
            "Tier 3 must accept strict GND improvement (1 -> 0) when pre-broken blocker stays 1 -> 1"
        );
        assert_eq!(
            missing_pad_connections(&board, NetId(0), &tracks, &vias, &state.result),
            0
        );
    }

    // Case B2: Pre-broken blocker B2 stays 1 -> 1, GND stays 2 -> 2, wirelength is LONGER ->
    // MUST REJECT (kills `blocker_missing_sum +=` -> `*=` / `-=`).
    {
        let mut tracks = vec![b1_ok.clone(), b2_part1.clone()];
        let mut vias = Vec::new();
        let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
        let mut stats = RecoveryStats::default();
        let r = MockRouter::new(|_, _, _| {
            let extra_stub = Track {
                net: NetId(0),
                layer: LayerId(0),
                start: Point::nm(2_000_000, 10_000_000),
                end: Point::nm(4_000_000, 10_000_000),
                width: Nm(200_000),
            };
            route_out(
                vec![b1_ok.clone(), b2_part1.clone(), extra_stub],
                Vec::new(),
                RouteStats::default(),
            )
        });
        super::recover_tier3_bounded_ripup(
            &r,
            &RecoveryContext::new(&board, &ctx, &cfg1, None),
            &mut RecoveryState {
                state: &mut state,
                tracks: &mut tracks,
                vias: &mut vias,
                stats: &mut stats,
            },
            NetId(0),
            &FxHashSet::default(),
            &FxHashSet::default(),
            &higher,
        )
        .unwrap();
        assert!(
            !stats.modified,
            "unchanged (net_missing, sum_blocker_missing) with longer WL must be rejected"
        );
    }

    // Case B3: GND stays 2 -> 2, B1 stays 0 -> 0, B2 improves 1 -> 0 -> `(2, 0) < (2, 1)` ACCEPTS!
    {
        let mut tracks = vec![b1_ok.clone(), b2_part1.clone()];
        let mut vias = Vec::new();
        let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
        let mut stats = RecoveryStats::default();
        let r = MockRouter::new(|_, _, _| {
            route_out(
                vec![b1_ok.clone(), b2_part1.clone(), b2_part2.clone()],
                Vec::new(),
                RouteStats::default(),
            )
        });
        super::recover_tier3_bounded_ripup(
            &r,
            &RecoveryContext::new(&board, &ctx, &cfg1, None),
            &mut RecoveryState {
                state: &mut state,
                tracks: &mut tracks,
                vias: &mut vias,
                stats: &mut stats,
            },
            NetId(0),
            &FxHashSet::default(),
            &FxHashSet::default(),
            &higher,
        )
        .unwrap();
        assert!(
            stats.modified,
            "strict improvement on sum_blocker_missing with equal net_missing must commit"
        );
        assert_eq!(
            missing_pad_connections(&board, NetId(2), &tracks, &vias, &state.result),
            0
        );
    }

    // Case C: Tier 3 candidate connects GND (2 -> 0) and keeps B1/B2 intact, but cuts across
    // higher_priority_net HIGH's L0 pour bridge (0 -> 1) -> MUST REJECT!
    {
        let mut tracks = vec![b1_ok.clone(), b2_part1.clone()];
        let mut vias = Vec::new();
        let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
        let mut stats = RecoveryStats::default();
        let r = MockRouter::new(|_, _, _| {
            let cutter = Track {
                net: NetId(1),
                layer: LayerId(0),
                start: Point::nm(10_000_000, 12_000_000),
                end: Point::nm(10_000_000, 19_000_000),
                width: Nm(600_000),
            };
            route_out(
                vec![gnd_full.clone(), b1_ok.clone(), b2_part1.clone(), cutter],
                Vec::new(),
                RouteStats::default(),
            )
        });
        super::recover_tier3_bounded_ripup(
            &r,
            &RecoveryContext::new(&board, &ctx, &cfg1, None),
            &mut RecoveryState {
                state: &mut state,
                tracks: &mut tracks,
                vias: &mut vias,
                stats: &mut stats,
            },
            NetId(0),
            &FxHashSet::default(),
            &FxHashSet::default(),
            &higher,
        )
        .unwrap();
        assert!(
            !stats.modified,
            "Tier 3 must reject candidate that regresses a higher_priority_net"
        );
        assert_eq!(
            missing_pad_connections(&board, NetId(3), &tracks, &vias, &state.result),
            0
        );
    }
}

#[test]
fn tier3_locks_stage0_fanout_and_stitch_vias_while_allowing_tier1_dogbone_via_ripup() {
    let board = two_layer_board(
        vec![net(0, "GND"), net(1, "BLK")],
        vec![
            smd_pad(0, NetId(0), LayerId(0), 2_000_000, 10_000_000, 400_000),
            smd_pad(1, NetId(0), LayerId(0), 10_000_000, 10_000_000, 400_000),
            smd_pad(2, NetId(1), LayerId(0), 10_000_000, 12_000_000, 400_000),
            smd_pad(3, NetId(1), LayerId(0), 12_000_000, 12_000_000, 400_000),
        ],
    );
    let ctx = PourContext::new(&board).unwrap();

    let gnd_fanout_stub = Track {
        net: NetId(0),
        layer: LayerId(0),
        start: Point::nm(2_000_000, 10_000_000),
        end: Point::nm(2_600_000, 10_000_000),
        width: Nm(200_000),
    };
    let gnd_fanout_via = Via {
        net: NetId(0),
        position: Point::nm(2_600_000, 10_000_000),
        diameter: Nm(400_000),
        drill: Nm(200_000),
        start_layer: LayerId(0),
        end_layer: LayerId(1),
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    let gnd_stitch_via = Via {
        net: NetId(0),
        position: Point::nm(5_000_000, 10_000_000),
        diameter: Nm(400_000),
        drill: Nm(200_000),
        start_layer: LayerId(0),
        end_layer: LayerId(1),
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    let gnd_tier1_stub = Track {
        net: NetId(0),
        layer: LayerId(0),
        start: Point::nm(10_000_000, 10_000_000),
        end: Point::nm(10_600_000, 10_000_000),
        width: Nm(200_000),
    };
    let gnd_tier1_via = Via {
        net: NetId(0),
        position: Point::nm(10_600_000, 10_000_000),
        diameter: Nm(400_000),
        drill: Nm(200_000),
        start_layer: LayerId(0),
        end_layer: LayerId(1),
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    let blk_fanout_stub = Track {
        net: NetId(1),
        layer: LayerId(0),
        start: Point::nm(10_000_000, 12_000_000),
        end: Point::nm(10_500_000, 12_000_000),
        width: Nm(200_000),
    };
    let blk_fanout_via = Via {
        net: NetId(1),
        position: Point::nm(10_500_000, 12_000_000),
        diameter: Nm(400_000),
        drill: Nm(200_000),
        start_layer: LayerId(0),
        end_layer: LayerId(1),
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    let blk_sig_track = Track {
        net: NetId(1),
        layer: LayerId(0),
        start: Point::nm(10_500_000, 12_000_000),
        end: Point::nm(12_000_000, 12_000_000),
        width: Nm(200_000),
    };
    let blk_sig_via = Via {
        net: NetId(1),
        position: Point::nm(11_500_000, 12_000_000),
        diameter: Nm(400_000),
        drill: Nm(200_000),
        start_layer: LayerId(0),
        end_layer: LayerId(1),
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };

    let locked_fanout_tracks: FxHashSet<TrackMultiKey> = [
        track_multi_key(&gnd_fanout_stub),
        track_multi_key(&blk_fanout_stub),
    ]
    .into_iter()
    .collect();
    let locked_immutable_vias: FxHashSet<ViaMultiKey> = [
        via_multi_key(&gnd_fanout_via),
        via_multi_key(&gnd_stitch_via),
        via_multi_key(&blk_fanout_via),
    ]
    .into_iter()
    .collect();

    let mut tracks = vec![
        gnd_fanout_stub.clone(),
        gnd_tier1_stub.clone(),
        blk_fanout_stub.clone(),
        blk_sig_track.clone(),
    ];
    let mut vias = vec![
        gnd_fanout_via.clone(),
        gnd_stitch_via.clone(),
        gnd_tier1_via.clone(),
        blk_fanout_via.clone(),
        blk_sig_via.clone(),
    ];
    let mut state = PourState {
        candidates_by_layer: vec![std::sync::Arc::from([]); board.layers.len()],
        result: PourResult::default(),
    };
    let mut stats = RecoveryStats::default();
    let cfg = PourPipelineConfig {
        max_recovery_iterations: 1,
        ..PourPipelineConfig::default()
    };

    let gnd_fanout_via_c = gnd_fanout_via.clone();
    let gnd_stitch_via_c = gnd_stitch_via.clone();
    let gnd_tier1_via_c = gnd_tier1_via.clone();
    let blk_fanout_via_c = blk_fanout_via.clone();
    let blk_sig_via_c = blk_sig_via.clone();
    let gnd_fanout_stub_c = gnd_fanout_stub.clone();
    let gnd_tier1_stub_c = gnd_tier1_stub.clone();
    let blk_fanout_stub_c = blk_fanout_stub.clone();
    let blk_sig_track_c = blk_sig_track.clone();

    let r = MockRouter::new(move |_, seed, _| {
        // Stage 0 fanout stubs of BOTH GND and blocker BLK are locked symmetrically.
        assert!(seed.locked_tracks.contains(&gnd_fanout_stub_c));
        assert!(seed.locked_tracks.contains(&blk_fanout_stub_c));
        // Stage 0 fanout vias of BOTH GND and blocker BLK, plus GND's stitching via, are locked.
        assert!(seed.locked_vias.contains(&gnd_fanout_via_c));
        assert!(seed.locked_vias.contains(&gnd_stitch_via_c));
        assert!(seed.locked_vias.contains(&blk_fanout_via_c));
        // Tier 1 dog-bone track + via of GND and regular track + via of BLK are rip-upable!
        assert!(seed.existing_tracks.contains(&gnd_tier1_stub_c));
        assert!(seed.existing_tracks.contains(&blk_sig_track_c));
        assert!(seed.existing_vias.contains(&gnd_tier1_via_c));
        assert!(seed.existing_vias.contains(&blk_sig_via_c));
        assert!(!seed.locked_vias.contains(&gnd_tier1_via_c));
        assert!(!seed.existing_vias.contains(&blk_fanout_via_c));
        assert!(!seed.existing_vias.contains(&gnd_fanout_via_c));
        assert!(!seed.existing_vias.contains(&gnd_stitch_via_c));

        route_out(
            seed.locked_tracks.clone(),
            seed.locked_vias.clone(),
            RouteStats::default(),
        )
    });

    super::recover_tier3_bounded_ripup(
        &r,
        &RecoveryContext::new(&board, &ctx, &cfg, None),
        &mut RecoveryState {
            state: &mut state,
            tracks: &mut tracks,
            vias: &mut vias,
            stats: &mut stats,
        },
        NetId(0),
        &locked_fanout_tracks,
        &locked_immutable_vias,
        &FxHashSet::default(),
    )
    .unwrap();
    assert_eq!(stats.tier3_iters, 1);
}

#[test]
fn recover_starved_thermals_reroutes_blocking_signal_track_to_unblock_spoke() {
    // GND (NetId 0) has a full-board F.Cu thermal-relief pour with min_resolved_spokes=2 and two
    // SMD pads: G_MAIN at (4, 10) and G_STARVED at (10, 10).
    // Two copper-pour keepouts block the +Y and -Y spokes of G_STARVED, and a routed signal track
    // on SIG (NetId 1) hugs the +X spoke at x=11.0 mm, leaving G_STARVED with only 1 resolved
    // spoke (-X). `recover_starved_thermals` must inject a temporary track/via-only keepout over
    // the +X spoke corridor, reroute SIG away from G_STARVED, and reduce thermal issues to 0.
    let mut starved_pad = smd_pad(1, NetId(0), LayerId(0), 10_000_000, 10_000_000, 1_200_000);
    starved_pad.shape = PadShape::Rect {
        width: Nm::from_mm(1.2),
        height: Nm::from_mm(1.2),
    };
    let mut board = two_layer_board(
        vec![net(0, "GND"), net(1, "SIG")],
        vec![
            smd_pad(0, NetId(0), LayerId(0), 4_000_000, 10_000_000, 1_200_000),
            starved_pad,
            smd_pad(2, NetId(1), LayerId(0), 11_000_000, 3_000_000, 600_000),
            smd_pad(3, NetId(1), LayerId(0), 11_000_000, 17_000_000, 600_000),
        ],
    );
    for (name, min, max) in [
        ("block_north", Point::mm(8.5, 10.7), Point::mm(11.5, 12.0)),
        ("block_south", Point::mm(8.5, 8.0), Point::mm(11.5, 9.3)),
    ] {
        board.keepouts.push(pcb_core::Keepout {
            name: name.into(),
            rect: Rect::new(min, max),
            polygon: None,
            layers: LayerSet::Single(LayerId(0)),
            restrictions: pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: false,
                copper_pours: true,
            },
        });
    }
    let mut zo = make_zone_outline(
        NetId(0),
        LayerId(0),
        1_000_000,
        1_000_000,
        19_000_000,
        19_000_000,
    );
    zo.min_resolved_spokes = Some(2);
    board.zones = vec![zo];

    let blocking_track = Track {
        net: NetId(1),
        layer: LayerId(0),
        start: Point::mm(11.0, 3.0),
        end: Point::mm(11.0, 17.0),
        width: Nm::from_um(300),
    };
    let mut tracks = vec![blocking_track];
    let mut vias = Vec::new();

    let ctx = PourContext::new(&board).unwrap();
    let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
    assert_eq!(
        super::count_thermal_relief_issues(&state.result, NetId(0)),
        1,
        "precondition: G_STARVED should have 1 partial starved thermal issue"
    );

    let r = MockRouter::new(|temp_board, seed, _| {
        assert!(
            temp_board
                .keepouts
                .iter()
                .any(|k| k.name.starts_with("__thermal_spoke_")
                    && k.restrictions.tracks
                    && k.restrictions.vias
                    && !k.restrictions.copper_pours),
            "expected temporary track/via-only spoke keepout on temp_board"
        );
        // Reroute SIG via a detour at x=15 mm well clear of G_STARVED's +X spoke.
        let mut out_tracks = seed.locked_tracks.clone();
        out_tracks.extend([
            Track {
                net: NetId(1),
                layer: LayerId(0),
                start: Point::mm(11.0, 3.0),
                end: Point::mm(15.0, 3.0),
                width: Nm::from_um(300),
            },
            Track {
                net: NetId(1),
                layer: LayerId(0),
                start: Point::mm(15.0, 3.0),
                end: Point::mm(15.0, 17.0),
                width: Nm::from_um(300),
            },
            Track {
                net: NetId(1),
                layer: LayerId(0),
                start: Point::mm(15.0, 17.0),
                end: Point::mm(11.0, 17.0),
                width: Nm::from_um(300),
            },
        ]);
        route_out(out_tracks, seed.locked_vias.clone(), RouteStats::default())
    });

    let cfg = PourPipelineConfig::default();
    let mut stats = RecoveryStats::default();
    super::recover_starved_thermals(
        &r,
        &RecoveryContext::new(&board, &ctx, &cfg, None),
        &mut RecoveryState {
            state: &mut state,
            tracks: &mut tracks,
            vias: &mut vias,
            stats: &mut stats,
        },
        NetId(0),
        &FxHashSet::default(),
        &FxHashSet::default(),
        &FxHashSet::default(),
    )
    .unwrap();

    assert!(
        stats.modified,
        "expected starved thermal recovery to accept detour"
    );
    assert_eq!(
        super::count_thermal_relief_issues(&state.result, NetId(0)),
        0,
        "G_STARVED should now resolve >= 2 spokes"
    );
}

#[test]
fn count_thermal_relief_issues_and_thermal_spoke_corridors_exact() {
    let pour = PourResult {
        zones: Vec::new(),
        dead_copper: Vec::new(),
        starved_thermals: vec![
            crate::StarvedThermalPad {
                pad: PadId(0),
                layer: LayerId(0),
                net: NetId(0),
                resolved_spokes: 0, // ignored (not > 0)
                required_spokes: 2,
            },
            crate::StarvedThermalPad {
                pad: PadId(1),
                layer: LayerId(0),
                net: NetId(0),
                resolved_spokes: 2, // ignored (not < required)
                required_spokes: 2,
            },
            crate::StarvedThermalPad {
                pad: PadId(2),
                layer: LayerId(0),
                net: NetId(1), // foreign net
                resolved_spokes: 1,
                required_spokes: 2,
            },
            crate::StarvedThermalPad {
                pad: PadId(3),
                layer: LayerId(0),
                net: NetId(0), // counts!
                resolved_spokes: 1,
                required_spokes: 2,
            },
        ],
        isolated_thermal_islands: vec![
            crate::IsolatedThermalIsland {
                net: NetId(1), // foreign
                layer: LayerId(0),
                pad: PadId(4),
                polygon: rect_poly(0, 0, 1_000_000, 1_000_000),
            },
            crate::IsolatedThermalIsland {
                net: NetId(0), // counts!
                layer: LayerId(0),
                pad: PadId(5),
                polygon: rect_poly(0, 0, 1_000_000, 1_000_000),
            },
        ],
    };
    assert_eq!(super::count_thermal_relief_issues(&pour, NetId(0)), 2);
    assert_eq!(super::count_thermal_relief_issues(&pour, NetId(1)), 2);

    // Exact vertex-by-vertex check of `thermal_spoke_corridors` on a 30°-rotated asymmetric Rect pad
    // centered at (10mm, 20mm) so sin != cos != 0 and center.x != center.y != 0.
    let pad = Pad {
        id: PadId(0),
        name: "R30".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        position: Point::mm(10.0, 20.0),
        copper_offset: Point::ORIGIN,
        shape: PadShape::Rect {
            width: Nm::from_mm(1.2),  // hx = 600_000
            height: Nm::from_mm(0.6), // hy = 300_000
        },
        rotation_mdeg: 30_000,
        drill: None,
        layers: LayerSet::Single(LayerId(0)),
        net: Some(NetId(0)),
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    let mut zo = make_zone_outline(NetId(0), LayerId(0), 0, 0, 30_000_000, 30_000_000);
    zo.thermal_bridge_width = Nm::from_um(300);
    zo.min_thickness = Nm::from_um(200);
    zo.clearance = Nm::from_um(250);
    zo.thermal_gap = Nm::from_um(400);

    let corridors = super::thermal_spoke_corridors(&pad, &zo);
    let half_w = 300_000.0 * 0.5 + 250_000.0 + 25_000.0; // 425_000.0
    let radial_extra = (400_000 + 200_000 + 250_000 + 50_000) as f64; // 900_000.0
    let rad = (30.0_f64).to_radians();
    let (sin_r, cos_r) = rad.sin_cos();
    let to_pt = |lx: f64, ly: f64| -> Point {
        let wx = lx * cos_r - ly * sin_r;
        let wy = lx * sin_r + ly * cos_r;
        Point::nm(
            10_000_000 + wx.round() as i64,
            20_000_000 + wy.round() as i64,
        )
    };
    let expected = [
        vec![
            to_pt(600_000.0, -half_w),
            to_pt(600_000.0 + radial_extra, -half_w),
            to_pt(600_000.0 + radial_extra, half_w),
            to_pt(600_000.0, half_w),
        ],
        vec![
            to_pt(-(600_000.0 + radial_extra), -half_w),
            to_pt(-600_000.0, -half_w),
            to_pt(-600_000.0, half_w),
            to_pt(-(600_000.0 + radial_extra), half_w),
        ],
        vec![
            to_pt(-half_w, 300_000.0),
            to_pt(half_w, 300_000.0),
            to_pt(half_w, 300_000.0 + radial_extra),
            to_pt(-half_w, 300_000.0 + radial_extra),
        ],
        vec![
            to_pt(-half_w, -(300_000.0 + radial_extra)),
            to_pt(half_w, -(300_000.0 + radial_extra)),
            to_pt(half_w, -300_000.0),
            to_pt(-half_w, -300_000.0),
        ],
    ];
    for (i, exp) in expected.iter().enumerate() {
        assert_eq!(&corridors[i].vertices, exp, "corridor {i} mismatch");
    }

    // Rotated Circle pad (rotation=15° + default 45° = 60° vs 15°-45°=-30°): kills `989:34 + -> -`.
    let cpad = Pad {
        shape: PadShape::Circle {
            diameter: Nm::from_mm(1.0),
        },
        rotation_mdeg: 15_000,
        ..pad
    };
    let c_corridors = super::thermal_spoke_corridors(&cpad, &zo);
    let rad60 = (60.0_f64).to_radians();
    let (s60, c60) = rad60.sin_cos();
    let exp_c0_v0 = Point::nm(
        10_000_000 + (500_000.0 * c60 - (-half_w) * s60).round() as i64,
        20_000_000 + (500_000.0 * s60 + (-half_w) * c60).round() as i64,
    );
    assert_eq!(c_corridors[0].vertices[0], exp_c0_v0);
}

#[test]
fn recover_starved_thermals_via_blockers_locked_guards_seed_and_regressions() {
    // Non-origin board outline [5..25, 5..25] kills `(min + max) / 2` -> `%` midpoint mutants!
    let mut b = Board::builder("st_rec_full", Rect::from_mm(5.0, 5.0, 25.0, 25.0)).layers(2);
    let gnd = b.add_net("GND");
    let sig1 = b.add_net("SIG1");
    let sig2 = b.add_net("SIG2");
    let hi = b.add_net("HI");

    // Pad 0: Main GND THT pad.
    b.add_tht_pad(
        "G_MAIN",
        Point::mm(8.0, 15.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(gnd),
    );
    // Pad 1: Starved GND Rect pad at (15.0, 15.0).
    b.add_pad(
        "G_ST",
        Point::mm(15.0, 15.0),
        PadShape::Rect {
            width: Nm::from_mm(1.2),
            height: Nm::from_mm(1.2),
        },
        0,
        LayerSet::Single(LayerId(0)),
        Some(gnd),
        None,
    );
    // Pad 2: Foreign pad blocking -X corridor of G_ST (at x=13.9, y=15.0, diam=0.6mm -> hits -X!).
    b.add_smd_circle_pad(
        "FP_W",
        Point::mm(13.9, 15.0),
        Nm::from_mm(0.6),
        LayerId(0),
        Some(sig2),
    );
    // Pad 3 & 4: SIG1 endpoints so SIG1 connectivity can be checked.
    b.add_smd_circle_pad(
        "S1A",
        Point::mm(16.0, 9.0),
        Nm::from_mm(0.6),
        LayerId(0),
        Some(sig1),
    );
    b.add_smd_circle_pad(
        "S1B",
        Point::mm(16.0, 21.0),
        Nm::from_mm(0.6),
        LayerId(0),
        Some(sig1),
    );
    // Pad 5 & 6: HI endpoints.
    b.add_smd_circle_pad(
        "H1",
        Point::mm(22.0, 9.0),
        Nm::from_mm(0.6),
        LayerId(0),
        Some(hi),
    );
    b.add_smd_circle_pad(
        "H2",
        Point::mm(22.0, 21.0),
        Nm::from_mm(0.6),
        LayerId(0),
        Some(hi),
    );

    let mut board = b.build();
    // Block -Y corridor with copper_pours keepout (leaving +Y open as the 1 resolved spoke,
    // +X blocked by SIG1 via, -X blocked by FP_W foreign pad).
    board.keepouts.push(pcb_core::Keepout {
        name: "block_south".into(),
        rect: Rect::from_mm(13.5, 13.0, 16.5, 14.3),
        polygon: None,
        layers: LayerSet::Single(LayerId(0)),
        restrictions: pcb_core::KeepoutRestrictions {
            tracks: false,
            vias: false,
            copper_pours: true,
        },
    });
    let mut zo = make_zone_outline(
        gnd,
        LayerId(0),
        6_000_000,
        6_000_000,
        24_000_000,
        24_000_000,
    );
    zo.min_resolved_spokes = Some(2);
    board.zones.push(zo);

    // SIG1 track + via blocking +X corridor of G_ST (x=16.0, y=15.0).
    let sig1_tr = Track {
        net: sig1,
        layer: LayerId(0),
        start: Point::mm(16.0, 9.0),
        end: Point::mm(16.0, 21.0),
        width: Nm::from_um(300),
    };
    let sig1_via = Via::standard(
        sig1,
        Point::mm(16.0, 15.0),
        Nm::from_um(600),
        Nm::from_um(300),
        LayerId(0),
        LayerId(1),
    );
    // Non-blocking HI track & via (must appear in seed.locked_tracks / seed.locked_vias!).
    let hi_tr = Track {
        net: hi,
        layer: LayerId(0),
        start: Point::mm(22.0, 9.0),
        end: Point::mm(22.0, 21.0),
        width: Nm::from_um(300),
    };
    let hi_via = Via::standard(
        hi,
        Point::mm(22.0, 15.0),
        Nm::from_um(600),
        Nm::from_um(300),
        LayerId(0),
        LayerId(1),
    );

    let ctx = PourContext::new(&board).unwrap();
    let base_tracks = vec![sig1_tr.clone(), hi_tr.clone()];
    let base_vias = vec![sig1_via.clone(), hi_via.clone()];
    let base_state = ctx.fill_initial(&board, &base_tracks, &base_vias).unwrap();
    assert_eq!(
        super::count_thermal_relief_issues(&base_state.result, gnd),
        1
    );

    // 1. If SIG1's via is locked in `locked_immutable_vias`, +X corridor is skipped -> 0 changes!
    let mut locked_vias = FxHashSet::default();
    locked_vias.insert(via_multi_key(&sig1_via));
    let mut st1 = ctx.fill_initial(&board, &base_tracks, &base_vias).unwrap();
    let mut tr1 = base_tracks.clone();
    let mut vi1 = base_vias.clone();
    let mut stats1 = RecoveryStats::default();
    let r_should_not_run =
        MockRouter::new(|_, _, _| panic!("locked via corridor should be skipped"));
    super::recover_starved_thermals(
        &r_should_not_run,
        &RecoveryContext::new(&board, &ctx, &PourPipelineConfig::default(), None),
        &mut RecoveryState {
            state: &mut st1,
            tracks: &mut tr1,
            vias: &mut vi1,
            stats: &mut stats1,
        },
        gnd,
        &FxHashSet::default(),
        &locked_vias,
        &FxHashSet::default(),
    )
    .unwrap();
    assert!(!stats1.modified);

    // 2. Blocker regression (drops SIG1 track) and no-improvement (returns unchanged) are both rejected!
    for mode in [0u8, 1u8] {
        let mut st_r = ctx.fill_initial(&board, &base_tracks, &base_vias).unwrap();
        let mut tr_r = base_tracks.clone();
        let mut vi_r = base_vias.clone();
        let mut stats_r = RecoveryStats::default();
        let sig1_tr_c = sig1_tr.clone();
        let sig1_via_c = sig1_via.clone();
        let r_rej = MockRouter::new(move |_, seed, _| {
            if mode == 0 {
                // Drop SIG1 completely -> blocker_regressed!
                route_out(
                    seed.locked_tracks.clone(),
                    seed.locked_vias.clone(),
                    RouteStats::default(),
                )
            } else {
                // Return unchanged tracks -> after_starved == cur_starved (not <)!
                let mut ts = seed.locked_tracks.clone();
                ts.push(sig1_tr_c.clone());
                let mut vs = seed.locked_vias.clone();
                vs.push(sig1_via_c.clone());
                route_out(ts, vs, RouteStats::default())
            }
        });
        super::recover_starved_thermals(
            &r_rej,
            &RecoveryContext::new(&board, &ctx, &PourPipelineConfig::default(), None),
            &mut RecoveryState {
                state: &mut st_r,
                tracks: &mut tr_r,
                vias: &mut vi_r,
                stats: &mut stats_r,
            },
            gnd,
            &FxHashSet::default(),
            &FxHashSet::default(),
            &FxHashSet::default(),
        )
        .unwrap();
        assert!(!stats_r.modified, "mode {mode} must be rejected");
    }

    // 3. Successful reroute: verify RouteSeed fields (locked_tracks, locked_vias, skip_nets,
    //    allow_power_layer_tracks), stats.tier3_iters == 1, stats.fill_calls == 1, and early stop.
    let mut st_ok = ctx.fill_initial(&board, &base_tracks, &base_vias).unwrap();
    let mut tr_ok = base_tracks.clone();
    let mut vi_ok = base_vias.clone();
    let mut stats_ok = RecoveryStats::default();
    let cfg_pwr = PourPipelineConfig {
        allow_power_layer_tracks: true,
        ..PourPipelineConfig::default()
    };
    let r_ok = MockRouter::new(move |_, seed, _| {
        assert_eq!(
            seed.locked_tracks.len(),
            1,
            "only HI track should be locked"
        );
        assert_eq!(seed.locked_tracks[0].net, hi);
        assert_eq!(seed.locked_vias.len(), 1, "only HI via should be locked");
        assert_eq!(seed.locked_vias[0].net, hi);
        assert!(seed.skip_nets.contains(&gnd) && seed.skip_nets.contains(&hi));
        assert!(!seed.skip_nets.contains(&sig1));
        assert!(seed.allow_power_layer_tracks);
        let mut ts = seed.locked_tracks.clone();
        ts.extend([
            Track {
                net: sig1,
                layer: LayerId(0),
                start: Point::mm(16.0, 9.0),
                end: Point::mm(19.0, 9.0),
                width: Nm::from_um(300),
            },
            Track {
                net: sig1,
                layer: LayerId(0),
                start: Point::mm(19.0, 9.0),
                end: Point::mm(19.0, 21.0),
                width: Nm::from_um(300),
            },
            Track {
                net: sig1,
                layer: LayerId(0),
                start: Point::mm(19.0, 21.0),
                end: Point::mm(16.0, 21.0),
                width: Nm::from_um(300),
            },
        ]);
        route_out(ts, seed.locked_vias.clone(), RouteStats::default())
    });
    let mut hi_set = FxHashSet::default();
    hi_set.insert(hi);
    super::recover_starved_thermals(
        &r_ok,
        &RecoveryContext::new(&board, &ctx, &cfg_pwr, None),
        &mut RecoveryState {
            state: &mut st_ok,
            tracks: &mut tr_ok,
            vias: &mut vi_ok,
            stats: &mut stats_ok,
        },
        gnd,
        &FxHashSet::default(),
        &FxHashSet::default(),
        &hi_set,
    )
    .unwrap();
    assert!(stats_ok.modified);
    assert_eq!(stats_ok.tier3_iters, 1);
    assert_eq!(stats_ok.fill_calls, 1);
    assert_eq!(super::count_thermal_relief_issues(&st_ok.result, gnd), 0);
}

#[test]
fn recover_starved_thermals_isolated_island_triggers_phase_c_stitch_and_refill() {
    // 2-layer board where G_ISO is fenced off on TOP into an isolated thermal island,
    // AND a BOTTOM SIG track runs directly across the island preventing Phase C stitching.
    // `recover_starved_thermals` must build the `LayerSet::All` island corridor, reroute SIG
    // out of the island, call `stitch_isolated_thermal_islands` (placing 1 via), and refill!
    let mut b = Board::builder("st_iso_stitch", Rect::from_mm(5.0, 5.0, 25.0, 25.0)).layers(2);
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    let fence = b.add_net("FENCE");
    let vcc = b.add_net("VCC");
    b.add_tht_pad(
        "G_MAIN",
        Point::mm(8.0, 15.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(gnd),
    );
    b.add_tht_pad(
        "G_MAIN2",
        Point::mm(8.0, 10.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(gnd),
    );
    b.add_tht_pad(
        "G_ISO",
        Point::mm(17.0, 15.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "S1",
        Point::mm(17.0, 8.0),
        Nm::from_mm(0.6),
        LayerId(1),
        Some(sig),
    );
    b.add_smd_circle_pad(
        "S2",
        Point::mm(17.0, 22.0),
        Nm::from_mm(0.6),
        LayerId(1),
        Some(sig),
    );
    b.add_smd_circle_pad(
        "V1",
        Point::mm(7.5, 22.0),
        Nm::from_mm(0.6),
        LayerId(0),
        Some(vcc),
    );

    let mut board = b.build();
    let mut z_top = make_zone_outline(
        gnd,
        LayerId(0),
        6_000_000,
        6_000_000,
        24_000_000,
        24_000_000,
    );
    z_top.min_resolved_spokes = Some(2);
    let z_bot = make_zone_outline(
        gnd,
        LayerId(1),
        6_000_000,
        6_000_000,
        24_000_000,
        24_000_000,
    );
    let mut z_vcc = make_zone_outline(
        vcc,
        LayerId(0),
        6_500_000,
        20_500_000,
        9_000_000,
        23_500_000,
    );
    z_vcc.priority = 1;
    board.zones.push(z_top);
    board.zones.push(z_bot);
    board.zones.push(z_vcc);

    // Locked fence tracks on TOP around G_ISO [14.5..19.5, 12.5..17.5] (higher-priority net `fence`)
    // so the TOP fence cannot be moved; only the BOTTOM `sig` track covering the island can be moved!
    let mut tracks = vec![
        Track {
            net: fence,
            layer: LayerId(0),
            start: Point::mm(14.5, 12.5),
            end: Point::mm(19.5, 12.5),
            width: Nm::from_um(300),
        },
        Track {
            net: fence,
            layer: LayerId(0),
            start: Point::mm(19.5, 12.5),
            end: Point::mm(19.5, 17.5),
            width: Nm::from_um(300),
        },
        Track {
            net: fence,
            layer: LayerId(0),
            start: Point::mm(19.5, 17.5),
            end: Point::mm(14.5, 17.5),
            width: Nm::from_um(300),
        },
        Track {
            net: fence,
            layer: LayerId(0),
            start: Point::mm(14.5, 17.5),
            end: Point::mm(14.5, 12.5),
            width: Nm::from_um(300),
        },
        // Two BOTTOM sig tracks flanking G_ISO so BOTTOM pour stays connected to G_ISO,
        // while blocking Phase C stitching everywhere inside the TOP island [14.5..19.5, 12.5..17.5].
        Track {
            net: sig,
            layer: LayerId(1),
            start: Point::mm(15.5, 8.0),
            end: Point::mm(15.5, 22.0),
            width: Nm::from_mm(1.2),
        },
        Track {
            net: sig,
            layer: LayerId(1),
            start: Point::mm(18.5, 8.0),
            end: Point::mm(18.5, 22.0),
            width: Nm::from_mm(1.2),
        },
    ];
    let mut vias = Vec::new();
    let ctx = PourContext::new(&board).unwrap();
    let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
    assert!(
        state
            .result
            .isolated_thermal_islands
            .iter()
            .any(|i| i.layer == LayerId(0)),
        "expected TOP isolated thermal island"
    );

    let r = MockRouter::new(move |_, seed, _| {
        let mut ts = seed.locked_tracks.clone();
        ts.extend([
            Track {
                net: sig,
                layer: LayerId(1),
                start: Point::mm(17.0, 8.0),
                end: Point::mm(22.0, 8.0),
                width: Nm::from_um(300),
            },
            Track {
                net: sig,
                layer: LayerId(1),
                start: Point::mm(22.0, 8.0),
                end: Point::mm(22.0, 22.0),
                width: Nm::from_um(300),
            },
            Track {
                net: sig,
                layer: LayerId(1),
                start: Point::mm(22.0, 22.0),
                end: Point::mm(17.0, 22.0),
                width: Nm::from_um(300),
            },
        ]);
        route_out(ts, seed.locked_vias.clone(), RouteStats::default())
    });
    let mut higher = FxHashSet::default();
    higher.insert(fence);
    let mut stats = RecoveryStats::default();
    super::recover_starved_thermals(
        &r,
        &RecoveryContext::new(&board, &ctx, &PourPipelineConfig::default(), None),
        &mut RecoveryState {
            state: &mut state,
            tracks: &mut tracks,
            vias: &mut vias,
            stats: &mut stats,
        },
        gnd,
        &FxHashSet::default(),
        &FxHashSet::default(),
        &higher,
    )
    .unwrap();
    assert!(
        stats.modified,
        "expected isolated island recovery to succeed"
    );
    assert_eq!(
        vias.len(),
        1,
        "Phase C must place 1 stitching via into the unblocked island"
    );
    assert_eq!(
        stats.fill_calls, 2,
        "initial refill + post-Phase-C refill = 2 fill calls"
    );
    assert!(state.result.isolated_thermal_islands.is_empty());
}

#[test]
fn recover_starved_thermals_boundary_predicates_four_vs_five_blockers_and_multi_round() {
    // 1. Tests:
    //    - target filtering (resolved==0, resolved==required, foreign starved, foreign isolated island)
    //    - higher-priority foreign zone on st_layer (`1089 && -> ||`)
    //    - `hits_foreign_pad` exact boundary (`1150, 1151, 1156`): foreign SMD on other layer ignored,
    //      same-net pad ignored, foreign SMD at dist > r ignored, foreign SMD at dist <= r blocks!
    //    - exact track `hw + 1.0` and via `vr + 1.0` boundaries (`1166, 1169, 1181, 1197, 1200, 1204, 1206`)
    //    - 5 blockers skipped vs 4 blockers attempted (`1217:89 > -> ==, >=`)
    //    - `higher_starved_regressed` (`1387 > -> <`)
    //    - 2-round recovery (`1425:12 delete !`): 2 starved pads resolved 1 per round!
    let mut b = Board::builder("st_rec_prec", Rect::from_mm(5.0, 5.0, 45.0, 35.0)).layers(2);
    let gnd = b.add_net("GND");
    let hi = b.add_net("HI");
    let b1 = b.add_net("B1");
    let b2 = b.add_net("B2");
    let b3 = b.add_net("B3");
    let b4 = b.add_net("B4");
    let b5 = b.add_net("B5");
    let b6 = b.add_net("B6");
    let b7 = b.add_net("B7");
    let b8 = b.add_net("B8");

    // Main GND pad.
    b.add_tht_pad(
        "G_MAIN",
        Point::mm(8.0, 15.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(gnd),
    );
    // Pad 1: Starved GND Rect pad #1 at (15.0, 15.0), 1.2 x 1.2 mm (hx=hy=600um).
    // With zo clearance=200um, thermal_gap=200um, min_thickness=200um, thermal_bridge_width=200um:
    // half_w = 100 + 200 + 25 = 325um; radial_extra = 200 + 200 + 200 + 50 = 650um.
    // +X corridor: x=[15.6..16.25], y=[14.675..15.325]
    // -X corridor: x=[13.75..14.4], y=[14.675..15.325]
    // +Y corridor: x=[14.675..15.325], y=[15.6..16.25]
    // -Y corridor: x=[14.675..15.325], y=[13.75..14.4]
    let p_st1 = b.add_pad(
        "G_ST1",
        Point::mm(15.0, 15.0),
        PadShape::Rect {
            width: Nm::from_mm(1.2),
            height: Nm::from_mm(1.2),
        },
        0,
        LayerSet::Single(LayerId(0)),
        Some(gnd),
        None,
    );
    // Pad 2: Starved GND Rect pad #2 at (28.0, 15.0) (for 2-round recovery!).
    let p_st2 = b.add_pad(
        "G_ST2",
        Point::mm(28.0, 15.0),
        PadShape::Rect {
            width: Nm::from_mm(1.2),
            height: Nm::from_mm(1.2),
        },
        0,
        LayerSet::Single(LayerId(0)),
        Some(gnd),
        None,
    );
    // Pad 3: HI thermal pad at (38.0, 25.0) (for `higher_starved_regressed` check!).
    b.add_pad(
        "HI_PAD",
        Point::mm(38.0, 25.0),
        PadShape::Rect {
            width: Nm::from_mm(1.2),
            height: Nm::from_mm(1.2),
        },
        0,
        LayerSet::Single(LayerId(0)),
        Some(hi),
        None,
    );
    let p_hi_dist = b.add_pad(
        "HI_DIST",
        Point::mm(42.0, 25.0),
        PadShape::Rect {
            width: Nm::from_mm(1.2),
            height: Nm::from_mm(1.2),
        },
        0,
        LayerSet::Single(LayerId(0)),
        Some(hi),
        None,
    );
    b.add_tht_pad(
        "HI_MAIN",
        Point::mm(38.0, 29.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(hi),
    );

    // Foreign SMD pad on BOTTOM right over G_ST1's +X corridor (must NOT block Layer 0 corridor).
    b.add_smd_circle_pad(
        "F_BOT",
        Point::mm(16.0, 15.0),
        Nm::from_mm(0.6),
        LayerId(1),
        Some(b5),
    );
    // Foreign SMD pad on TOP diagonally off the NE corner of G_ST1's +X corridor [15.6..16.25, 14.675..15.325]:
    // center at (16.50, 15.575), r=300um -> bbox reaches (16.20, 15.275) (INTERSECTS poly_bb!)
    // while Euclidean distance to corner (16.25, 15.325) is hypot(250, 250) = 353.55um > 300um
    // (kills `1155:31 <= -> >` and `1155:67 * 0.5 -> +`/`/`!).
    b.add_smd_circle_pad(
        "F_NEAR_OUT",
        Point::mm(16.50, 15.575),
        Nm::from_mm(0.6),
        LayerId(0),
        Some(b5),
    );
    // Foreign SMD pad on TOP (layers.contains(TOP) && drill.is_none()) INSIDE G_ST2's -X corridor
    // (kills `1150:62 || -> &&` because G_ST2's -X has a movable b7 track that must NOT be rerouted!).
    b.add_smd_circle_pad(
        "F_SMD_BLOCK_W",
        Point::mm(27.0, 15.0),
        Nm::from_mm(0.6),
        LayerId(0),
        Some(b5),
    );
    // Dedicated distractor pads for `1068` and `1073` (resolved=0, resolved==required) with movable b7 tracks!
    let p_zero = b.add_pad(
        "G_ZERO",
        Point::mm(15.0, 28.0),
        PadShape::Rect {
            width: Nm::from_mm(1.2),
            height: Nm::from_mm(1.2),
        },
        0,
        LayerSet::Single(LayerId(0)),
        Some(gnd),
        None,
    );
    let p_full = b.add_pad(
        "G_FULL",
        Point::mm(22.0, 28.0),
        PadShape::Rect {
            width: Nm::from_mm(1.2),
            height: Nm::from_mm(1.2),
        },
        0,
        LayerSet::Single(LayerId(0)),
        Some(gnd),
        None,
    );
    // Same-net SMD pad on TOP touching G_ST2's +X corridor (must NOT block -> kills `1150 != -> ==`!).
    b.add_smd_circle_pad(
        "G_SAME_IN",
        Point::mm(29.0, 15.0),
        Nm::from_um(400),
        LayerId(0),
        Some(gnd),
    );

    let mut board = b.build();
    // Make G_SAME_IN solid-connected so it doesn't carve a thermal void over G_ST2's +X spoke tip.
    board
        .pads
        .iter_mut()
        .find(|p| p.name == "G_SAME_IN")
        .unwrap()
        .zone_connect = Some(PadConnection::Solid);
    // Block -Y of G_ST1 and G_ST2 with keepouts; leave +Y open (1 resolved spoke each).
    for (name, rect) in [
        ("ko1_s", Rect::from_mm(13.5, 13.0, 16.5, 14.3)),
        ("ko2_s", Rect::from_mm(26.5, 13.0, 29.5, 14.3)),
        ("ko2_w", Rect::from_mm(26.0, 13.5, 27.3, 16.5)),
        // Pre-block 2 of 4 spokes on HI_PAD so adding 1 track on +X starves HI_PAD (0 -> 1)!
        ("kohi_w", Rect::from_mm(36.0, 23.5, 37.3, 26.5)),
        ("kohi_s", Rect::from_mm(36.5, 23.0, 39.5, 24.3)),
    ] {
        board.keepouts.push(pcb_core::Keepout {
            name: name.into(),
            rect,
            polygon: None,
            layers: LayerSet::Single(LayerId(0)),
            restrictions: pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: false,
                copper_pours: true,
            },
        });
    }
    let mut zo_gnd = make_zone_outline(
        gnd,
        LayerId(0),
        6_000_000,
        6_000_000,
        34_000_000,
        34_000_000,
    );
    zo_gnd.min_resolved_spokes = Some(2);
    let mut zo_hi = make_zone_outline(
        hi,
        LayerId(0),
        35_000_000,
        20_000_000,
        44_000_000,
        34_000_000,
    );
    zo_hi.priority = 5;
    zo_hi.clearance = Nm::from_mm(3.0); // huge clearance on HI zone so picking HI zone (`1089 && -> ||`) breaks corridors!
    zo_hi.min_resolved_spokes = Some(2);
    board.zones.extend([zo_gnd, zo_hi]);

    // Tracks:
    // - On G_ST1's -X corridor [13.75..14.4, 14.675..15.325]: 5 distinct nets (b1..b5) -> skipped (> 4)!
    // - On G_ST1's +X corridor [15.6..16.25, 14.675..15.325]: 4 distinct nets (b1..b4) -> attempted (<= 4)!
    //   With b1 track at EXACT distance hw = 150um from corridor right edge (x = 16.25 + 0.15 = 16.40) -> kills `1169` & `1181`!
    //   And same-net gnd track inside +X corridor (must NOT be blocker -> kills `1166 || -> &&`)!
    // - On G_ST2's +X corridor [28.6..29.25, 14.675..15.325]: b1 via at EXACT distance vr = 300um (x = 29.25 + 0.30 = 29.55)
    //   + same-net gnd via inside corridor (kills `1197 || -> &&`) + foreign blind via on Layer 1 only (kills `1200 && -> ||`)!
    let mut tracks = vec![
        // 5 blockers on G_ST1 -X:
        Track {
            net: b1,
            layer: LayerId(0),
            start: Point::mm(14.0, 12.0),
            end: Point::mm(14.0, 18.0),
            width: Nm::from_um(150),
        },
        Track {
            net: b2,
            layer: LayerId(0),
            start: Point::mm(14.1, 12.0),
            end: Point::mm(14.1, 18.0),
            width: Nm::from_um(150),
        },
        Track {
            net: b3,
            layer: LayerId(0),
            start: Point::mm(14.2, 12.0),
            end: Point::mm(14.2, 18.0),
            width: Nm::from_um(150),
        },
        Track {
            net: b4,
            layer: LayerId(0),
            start: Point::mm(14.3, 12.0),
            end: Point::mm(14.3, 18.0),
            width: Nm::from_um(150),
        },
        Track {
            net: b5,
            layer: LayerId(0),
            start: Point::mm(13.9, 12.0),
            end: Point::mm(13.9, 18.0),
            width: Nm::from_um(150),
        },
        // 4 blockers on G_ST1 +X (b1 at exact boundary x=16_250_000 + 150_001 = hw + 1.0 -> kills `1180:29 + -> *`!):
        Track {
            net: b1,
            layer: LayerId(0),
            start: Point::nm(16_400_001, 12_000_000),
            end: Point::nm(16_400_001, 18_000_000),
            width: Nm::from_um(300),
        },
        // Locked (HI) track at dist=200um (> hw + 1.0 = 151um, inside tr_bb!) -> kills `1168:50 * 0.5 -> +`/`/`!
        Track {
            net: hi,
            layer: LayerId(0),
            start: Point::mm(16.45, 12.0),
            end: Point::mm(16.45, 18.0),
            width: Nm::from_um(300),
        },
        Track {
            net: b2,
            layer: LayerId(0),
            start: Point::mm(15.9, 12.0),
            end: Point::mm(15.9, 18.0),
            width: Nm::from_um(200),
        },
        Track {
            net: b3,
            layer: LayerId(0),
            start: Point::mm(16.0, 12.0),
            end: Point::mm(16.0, 18.0),
            width: Nm::from_um(200),
        },
        Track {
            net: b4,
            layer: LayerId(0),
            start: Point::mm(16.1, 12.0),
            end: Point::mm(16.1, 18.0),
            width: Nm::from_um(200),
        },
        // Same-net GND track inside G_ST1 +X corridor (must NOT be blocker):
        Track {
            net: gnd,
            layer: LayerId(0),
            start: Point::mm(16.2, 14.8),
            end: Point::mm(16.2, 15.2),
            width: Nm::from_um(100),
        },
        // Blocking track on G_ST2 +X (b6) so G_ST2 requires a separate round from G_ST1!
        Track {
            net: b6,
            layer: LayerId(0),
            start: Point::mm(28.9, 12.0),
            end: Point::mm(28.9, 18.0),
            width: Nm::from_um(300),
        },
        // Movable b7 tracks on G_ST2 -X (blocked by F_SMD_BLOCK_W), G_ZERO +X, G_FULL +X, HI_PAD +X:
        // b7 must NEVER be un-skipped (kills `1068`, `1073`, `1150:62`)!
        Track {
            net: b7,
            layer: LayerId(0),
            start: Point::mm(27.0, 14.0),
            end: Point::mm(27.0, 16.0),
            width: Nm::from_um(200),
        },
        Track {
            net: b7,
            layer: LayerId(0),
            start: Point::mm(16.0, 27.0),
            end: Point::mm(16.0, 29.0),
            width: Nm::from_um(200),
        },
        Track {
            net: b7,
            layer: LayerId(0),
            start: Point::mm(23.0, 27.0),
            end: Point::mm(23.0, 29.0),
            width: Nm::from_um(200),
        },
        Track {
            net: b7,
            layer: LayerId(0),
            start: Point::mm(43.0, 24.0),
            end: Point::mm(43.0, 26.0),
            width: Nm::from_um(200),
        },
    ];
    let gnd_same_via = Via::standard(
        gnd,
        Point::mm(29.1, 15.0),
        Nm::from_um(400),
        Nm::from_um(200),
        LayerId(0),
        LayerId(1),
    );
    let b5_blind_via = Via::standard(
        b5,
        Point::mm(29.0, 15.0),
        Nm::from_um(400),
        Nm::from_um(200),
        LayerId(1),
        LayerId(1),
    );
    let mut vias = vec![
        // Foreign b8 via at exact boundary vr + 1.0 = 300_001 nm from G_ST2 +X corridor right edge (29_250_000 + 300_001):
        // kills `1205:31 + 1.0 -> - 1.0 / * 1.0`!
        Via::standard(
            b8,
            Point::nm(29_550_001, 15_000_000),
            Nm::from_um(600),
            Nm::from_um(300),
            LayerId(0),
            LayerId(1),
        ),
        // Locked (HI) via at dist=400um (> vr + 1.0 = 300_001) from G_ST2 +X corridor right edge:
        // kills `1203:65 * 0.5 -> +`/`/`!
        Via::standard(
            hi,
            Point::mm(29.65, 15.0),
            Nm::from_um(600),
            Nm::from_um(300),
            LayerId(0),
            LayerId(1),
        ),
        // Same-net via & Layer-1-only foreign blind via inside G_ST2 +X corridor (both placed in `locked_immutable_vias`
        // so failing to skip them sets `hits_locked_foreign = true` -> kills `1196:25` and `1199:63`!):
        gnd_same_via.clone(),
        b5_blind_via.clone(),
    ];
    let mut locked_vias = FxHashSet::default();
    locked_vias.insert(via_multi_key(&gnd_same_via));
    locked_vias.insert(via_multi_key(&b5_blind_via));

    let ctx = PourContext::new(&board).unwrap();
    let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
    // Inject distractor starved_thermals (resolved=0, resolved==required, foreign) and foreign isolated island
    // to exercise lines 1068 and 1073!
    state
        .result
        .starved_thermals
        .push(crate::StarvedThermalPad {
            pad: p_zero,
            layer: LayerId(0),
            net: gnd,
            resolved_spokes: 0,
            required_spokes: 2,
        });
    state
        .result
        .starved_thermals
        .push(crate::StarvedThermalPad {
            pad: p_full,
            layer: LayerId(0),
            net: gnd,
            resolved_spokes: 2,
            required_spokes: 2,
        });
    state
        .result
        .starved_thermals
        .push(crate::StarvedThermalPad {
            pad: p_hi_dist,
            layer: LayerId(0),
            net: hi,
            resolved_spokes: 1,
            required_spokes: 2,
        });
    state
        .result
        .isolated_thermal_islands
        .push(crate::IsolatedThermalIsland {
            net: hi,
            layer: LayerId(0),
            pad: p_hi_dist,
            polygon: rect_poly(41_000_000, 24_000_000, 43_500_000, 26_500_000),
        });
    let _ = (p_st1, p_st2);
    // Dedicated guard check for `1068` (`net == net_id && resolved > 0 && resolved < required`)
    // and `1073` (`isl.net == net_id && !targets.contains(...)`):
    // With ONLY distractors actionable (G_ST1/G_ST2 have no movable blockers when b1..b6 are locked),
    // `MockRouter` must NEVER be called!
    {
        let mut st_guard = ctx.fill_initial(&board, &tracks, &vias).unwrap();
        st_guard.result.starved_thermals.insert(
            0,
            crate::StarvedThermalPad {
                pad: p_zero,
                layer: LayerId(0),
                net: gnd,
                resolved_spokes: 0,
                required_spokes: 2,
            },
        );
        st_guard.result.starved_thermals.insert(
            0,
            crate::StarvedThermalPad {
                pad: p_full,
                layer: LayerId(0),
                net: gnd,
                resolved_spokes: 2,
                required_spokes: 2,
            },
        );
        st_guard.result.starved_thermals.insert(
            0,
            crate::StarvedThermalPad {
                pad: p_hi_dist,
                layer: LayerId(0),
                net: hi,
                resolved_spokes: 1,
                required_spokes: 2,
            },
        );
        st_guard
            .result
            .isolated_thermal_islands
            .push(crate::IsolatedThermalIsland {
                net: hi,
                layer: LayerId(0),
                pad: p_hi_dist,
                polygon: rect_poly(41_000_000, 24_000_000, 43_500_000, 26_500_000),
            });
        let mut tr_g = tracks.clone();
        let mut vi_g = vias.clone();
        let mut stats_g = RecoveryStats::default();
        let mut lock_all_real: FxHashSet<NetId> = FxHashSet::default();
        lock_all_real.extend([hi, b1, b2, b3, b4, b5, b6, b8]);
        let r_never = MockRouter::new(|_, _, _| {
            panic!("distractor starved/isolated targets must never invoke router")
        });
        super::recover_starved_thermals(
            &r_never,
            &RecoveryContext::new(&board, &ctx, &PourPipelineConfig::default(), None),
            &mut RecoveryState {
                state: &mut st_guard,
                tracks: &mut tr_g,
                vias: &mut vi_g,
                stats: &mut stats_g,
            },
            gnd,
            &FxHashSet::default(),
            &locked_vias,
            &lock_all_real,
        )
        .unwrap();
        assert!(!stats_g.modified);
    }

    assert_eq!(super::count_thermal_relief_issues(&state.result, gnd), 2);

    // First verify `higher_starved_regressed`: router clears G_ST1's +X blockers but adds a track
    // starving HI_PAD on +X -> MUST be rejected!
    let mut hi_set = FxHashSet::default();
    hi_set.insert(hi);
    let mut st_hi_reg = ctx.fill_initial(&board, &tracks, &vias).unwrap();
    let mut tr_hr = tracks.clone();
    let mut vi_hr = vias.clone();
    let mut stats_hr = RecoveryStats::default();
    let r_starve_hi = MockRouter::new(move |_, seed, _| {
        let mut ts = seed.locked_tracks.clone();
        // Add tracks blocking +X and +Y of HI_PAD (38, 25) -> HI_PAD goes 0 -> 1 starved!
        ts.push(Track {
            net: b1,
            layer: LayerId(0),
            start: Point::mm(39.0, 23.0),
            end: Point::mm(39.0, 27.0),
            width: Nm::from_um(300),
        });
        route_out(ts, seed.locked_vias.clone(), RouteStats::default())
    });
    super::recover_starved_thermals(
        &r_starve_hi,
        &RecoveryContext::new(&board, &ctx, &PourPipelineConfig::default(), None),
        &mut RecoveryState {
            state: &mut st_hi_reg,
            tracks: &mut tr_hr,
            vias: &mut vi_hr,
            stats: &mut stats_hr,
        },
        gnd,
        &FxHashSet::default(),
        &FxHashSet::default(),
        &hi_set,
    )
    .unwrap();
    assert!(
        !stats_hr.modified,
        "candidate that starves higher-priority HI_PAD must be rejected"
    );

    // Now run 2-round recovery: round 1 resolves G_ST1 (b1..b4 cleared -> cur_starved 2 -> 1),
    // round 2 resolves G_ST2 (b6 & b8 cleared -> cur_starved 1 -> 0)!
    let r_two_rounds = MockRouter::new(move |_, seed, call_idx| {
        assert!(
            seed.skip_nets.contains(&b7),
            "distractor pads/foreign SMD corridor (b7) must never be targeted"
        );
        if call_idx == 0 {
            assert!(
                !seed.skip_nets.contains(&b1),
                "b1 must be in blocking_nets on round 1"
            );
            assert!(
                seed.skip_nets.contains(&b5),
                "5-blocker -X corridor must be skipped so b5 stays skipped"
            );
        } else {
            assert!(
                !seed.skip_nets.contains(&b6),
                "b6 must be in blocking_nets on round 2"
            );
            assert!(
                !seed.skip_nets.contains(&b8),
                "b8 via at exact vr+1.0 boundary must be in blocking_nets on round 2"
            );
        }
        // Return locked tracks/vias (moving the blocking nets away cleanly).
        route_out(
            seed.locked_tracks.clone(),
            seed.locked_vias.clone(),
            RouteStats::default(),
        )
    });
    let mut stats = RecoveryStats::default();
    super::recover_starved_thermals(
        &r_two_rounds,
        &RecoveryContext::new(&board, &ctx, &PourPipelineConfig::default(), None),
        &mut RecoveryState {
            state: &mut state,
            tracks: &mut tracks,
            vias: &mut vias,
            stats: &mut stats,
        },
        gnd,
        &FxHashSet::default(),
        &locked_vias,
        &hi_set,
    )
    .unwrap();
    assert!(stats.modified);
    assert_eq!(
        stats.tier3_iters, 2,
        "must take 2 rounds to resolve both G_ST1 and G_ST2"
    );
    assert_eq!(super::count_thermal_relief_issues(&state.result, gnd), 0);
}

#[test]
fn recover_starved_thermals_island_expand_catches_movable_fence_track() {
    // Tests `isl_expand = zo.clearance + zo.min_thickness` (`1104 + -> -`):
    // zo.clearance = 200um, zo.min_thickness = 200um -> isl_expand = 400um (whereas `-` = 0um!).
    // A movable `sig` fence track on TOP sits at distance 350um from `isl.polygon` (outside `ibb`,
    // inside `ibb.expand(400um)`!). Moving it opens the island without needing Phase C!
    let mut b = Board::builder("isl_exp", Rect::from_mm(5.0, 5.0, 25.0, 25.0)).layers(2);
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    b.add_tht_pad(
        "GM1",
        Point::mm(8.0, 15.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(gnd),
    );
    b.add_tht_pad(
        "GM2",
        Point::mm(8.0, 10.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(gnd),
    );
    b.add_tht_pad(
        "G_ISO",
        Point::mm(17.0, 15.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(gnd),
    );
    let mut board = b.build();
    let mut z_top = make_zone_outline(
        gnd,
        LayerId(0),
        6_000_000,
        6_000_000,
        24_000_000,
        24_000_000,
    );
    z_top.min_resolved_spokes = Some(2);
    board.zones.push(z_top);
    board.zones.push(make_zone_outline(
        gnd,
        LayerId(1),
        6_000_000,
        6_000_000,
        24_000_000,
        24_000_000,
    ));

    let mut tracks = vec![
        Track {
            net: sig,
            layer: LayerId(0),
            start: Point::mm(14.5, 12.5),
            end: Point::mm(19.5, 12.5),
            width: Nm::from_um(300),
        },
        Track {
            net: sig,
            layer: LayerId(0),
            start: Point::mm(19.5, 12.5),
            end: Point::mm(19.5, 17.5),
            width: Nm::from_um(300),
        },
        Track {
            net: sig,
            layer: LayerId(0),
            start: Point::mm(19.5, 17.5),
            end: Point::mm(14.5, 17.5),
            width: Nm::from_um(300),
        },
        Track {
            net: sig,
            layer: LayerId(0),
            start: Point::mm(14.5, 17.5),
            end: Point::mm(14.5, 12.5),
            width: Nm::from_um(300),
        },
    ];
    let mut vias = Vec::new();
    let ctx = PourContext::new(&board).unwrap();
    let mut state = ctx.fill_initial(&board, &tracks, &vias).unwrap();
    assert_eq!(state.result.isolated_thermal_islands.len(), 1);

    let r = MockRouter::new(|_, seed, _| {
        route_out(
            seed.locked_tracks.clone(),
            seed.locked_vias.clone(),
            RouteStats::default(),
        )
    });
    let mut stats = RecoveryStats::default();
    super::recover_starved_thermals(
        &r,
        &RecoveryContext::new(&board, &ctx, &PourPipelineConfig::default(), None),
        &mut RecoveryState {
            state: &mut state,
            tracks: &mut tracks,
            vias: &mut vias,
            stats: &mut stats,
        },
        gnd,
        &FxHashSet::default(),
        &FxHashSet::default(),
        &FxHashSet::default(),
    )
    .unwrap();
    assert!(
        stats.modified,
        "isl_expand = clearance + min_thickness must catch fence track"
    );
    assert!(state.result.isolated_thermal_islands.is_empty());
}
