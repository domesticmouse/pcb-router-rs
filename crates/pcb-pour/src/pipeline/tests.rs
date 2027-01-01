use std::sync::atomic::{AtomicUsize, Ordering};

use pcb_core::{
    DebugLayer, DebugOverlay, DebugPrimitive, LayerId, Nm, Point, Polygon, Rect, RouteOutput,
    RouteStats, Router, SeededRouter, Track,
};

use super::emi_gate::{MAX_EMI_BISECT_REFILLS, partition_emi_suspects};
use super::*;

struct MockRouter {
    name: &'static str,
    route_calls: AtomicUsize,
    seeded_calls: AtomicUsize,
}

impl MockRouter {
    fn new(name: &'static str) -> Self {
        Self {
            name,
            route_calls: AtomicUsize::new(0),
            seeded_calls: AtomicUsize::new(0),
        }
    }
}

impl Router for MockRouter {
    fn name(&self) -> &str {
        self.name
    }

    fn route(&self, board: &Board) -> Result<RouteOutput, RouteError> {
        self.route_calls.fetch_add(1, Ordering::SeqCst);
        board.validate()?;
        let mut debug = DebugOverlay::new();
        let mut layer = DebugLayer::new("inner-debug");
        layer.primitives.push(DebugPrimitive::Circle {
            center: Point::mm(5.0, 5.0),
            radius: Nm::from_um(500),
            color: "#00ff00".to_string(),
            opacity: 0.5,
        });
        debug.push_layer(layer);
        Ok(RouteOutput {
            solution: pcb_core::RoutingSolution::new(),
            stats: RouteStats {
                elapsed_ms: 1.5,
                iterations: 4,
                estimated_heap_bytes: Some(2048),
                notes: vec!["inner-note".to_string()],
                phases: vec![PhaseTiming {
                    name: "mock.route".to_string(),
                    elapsed_ms: 1.5,
                }],
            },
            debug,
        })
    }
}

impl SeededRouter for MockRouter {
    fn route_seeded(&self, board: &Board, seed: &RouteSeed) -> Result<RouteOutput, RouteError> {
        self.seeded_calls.fetch_add(1, Ordering::SeqCst);
        board.validate()?;
        let mut out = RouteOutput::default();
        out.solution.tracks = seed.locked_tracks.clone();
        out.solution.vias = seed.locked_vias.clone();
        out.stats.iterations = 3;
        out.stats.estimated_heap_bytes = Some(4096);
        out.stats.notes.push("inner-seeded-note".to_string());
        out.stats.phases.push(PhaseTiming {
            name: "mock.seeded".to_string(),
            elapsed_ms: 0.75,
        });
        let mut layer = DebugLayer::new("inner-seeded");
        layer.primitives.push(DebugPrimitive::Circle {
            center: Point::mm(5.0, 5.0),
            radius: Nm::from_um(250),
            color: "#0000ff".to_string(),
            opacity: 0.4,
        });
        out.debug.push_layer(layer);
        Ok(out)
    }
}

#[test]
fn name_delegation_and_with_name_override() {
    let pipe = PourPipeline::new(MockRouter::new("grid-pathfinder"));
    assert_eq!(pipe.name(), "grid-pathfinder");
    let renamed = pipe.with_name("grid-poured-ab");
    assert_eq!(renamed.name(), "grid-poured-ab");

    let post = PostPourRouter::new(MockRouter::new("naive"));
    assert_eq!(post.name(), "naive");
    let renamed_post = post.with_name("naive-poured");
    assert_eq!(renamed_post.name(), "naive-poured");
}

#[test]
fn short_circuits_to_inner_route_when_board_has_no_zones() {
    let mut b = Board::builder("no_zones", Rect::from_mm(0.0, 0.0, 10.0, 10.0));
    let sig = b.add_net("SIG");
    b.add_smd_circle_pad(
        "P1",
        Point::mm(2.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(sig),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(8.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(sig),
    );
    let board = b.build();

    let pipe = PourPipeline::new(MockRouter::new("mock"));
    let out = pipe.route(&board).expect("short-circuit succeeds");
    assert_eq!(pipe.inner().route_calls.load(Ordering::SeqCst), 1);
    assert_eq!(pipe.inner().seeded_calls.load(Ordering::SeqCst), 0);
    assert_eq!(out.stats.iterations, 4);
    assert_eq!(out.stats.estimated_heap_bytes, Some(2048));
    assert_eq!(out.stats.notes, vec!["inner-note"]);
    assert_eq!(
        out.stats
            .phases
            .iter()
            .map(|p| p.name.as_str())
            .collect::<Vec<_>>(),
        vec!["mock.route"]
    );
    assert_eq!(out.debug.layers.len(), 1);

    let post = PostPourRouter::new(MockRouter::new("mock-post"));
    let out_post = post.route(&board).expect("post short-circuit succeeds");
    assert_eq!(post.inner().route_calls.load(Ordering::SeqCst), 1);
    assert_eq!(out_post.stats.notes, vec!["inner-note"]);
    assert_eq!(
        out_post
            .stats
            .phases
            .iter()
            .map(|p| p.name.as_str())
            .collect::<Vec<_>>(),
        vec!["mock.route"]
    );
}

#[test]
fn stats_aggregation_and_debug_overlay_gating() {
    let mut b = Board::builder("with_zone", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let gnd = b.add_net("GND");
    b.add_tht_pad(
        "G1",
        Point::mm(4.0, 10.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(gnd),
    );
    b.add_tht_pad(
        "G2",
        Point::mm(16.0, 10.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(gnd),
    );
    b.add_zone(
        gnd,
        LayerId::BOTTOM,
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0)),
        Nm::from_um(250),
    );
    let board = b.build();

    let pipe_on = PourPipeline::new(MockRouter::new("mock"));
    let out_on = pipe_on.route(&board).expect("poured route succeeds");
    assert_eq!(out_on.stats.iterations, 3);
    assert!(
        out_on.stats.estimated_heap_bytes.unwrap_or(0) >= 4096,
        "peak heap must include max(inner_heap=4096, pour_live_bytes), got {:?}",
        out_on.stats.estimated_heap_bytes
    );
    assert!(out_on.stats.notes.iter().any(|n| n == "inner-seeded-note"));
    assert!(
        out_on
            .stats
            .notes
            .iter()
            .any(|n| n.starts_with("pour-pipeline:")
                && n.contains("fill_calls=1 fanout_fill_calls=0"))
    );
    assert_eq!(
        out_on
            .stats
            .phases
            .iter()
            .map(|p| p.name.as_str())
            .collect::<Vec<_>>(),
        vec![
            "pour.stage0_fanout",
            "pour.stage1_route",
            "inner.mock.seeded",
            "pour.stage2_initial_fill",
            "pour.stage3_stitch_and_recovery",
            "pour.stage3b_emi",
        ]
    );
    assert!(out_on.stats.phases.iter().all(|p| p.elapsed_ms >= 0.0));
    assert!(!out_on.debug.is_empty());
    assert!(out_on.debug.layers.iter().any(|l| l.name == "inner-seeded"));

    let cfg_off = PourPipelineConfig {
        emit_debug_overlay: false,
        ..PourPipelineConfig::default()
    };
    let pipe_off = PourPipeline::with_config(MockRouter::new("mock"), cfg_off);
    let out_off = pipe_off.route(&board).expect("poured route succeeds");
    assert!(out_off.debug.is_empty());
}

#[test]
fn deferred_classification_and_priority_ordering() {
    let mut b = Board::builder("prio", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
    let gnd = b.add_net("GND");
    let vcc = b.add_net("VCC");
    let partial = b.add_net("PARTIAL");

    // GND: all pads inside zone (priority 1) -> deferred
    b.add_tht_pad(
        "G1",
        Point::mm(5.0, 5.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd),
    );
    b.add_tht_pad(
        "G2",
        Point::mm(25.0, 5.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd),
    );
    let mut z_gnd = pcb_core::ZoneOutline::new(
        gnd,
        LayerId::BOTTOM,
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 29.0, 19.0)),
        Nm::from_um(250),
    );
    z_gnd.priority = 1;
    b.add_zone_outline(z_gnd);

    // VCC: all connectable pads inside zone (priority 5), plus 1 PadConnection::None pad
    // outside the zone -> STILL deferred per ADR-0008!
    b.add_tht_pad(
        "V1",
        Point::mm(10.0, 10.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(vcc),
    );
    b.add_tht_pad(
        "V2",
        Point::mm(15.0, 10.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(vcc),
    );
    b.add_smd_circle_pad(
        "V_NONE",
        Point::mm(28.0, 18.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(vcc),
    );
    b.add_smd_circle_pad(
        "P1",
        Point::mm(4.0, 15.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(partial),
    );
    b.add_smd_circle_pad(
        "P2",
        Point::mm(26.0, 15.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(partial),
    );
    let mut z_vcc = pcb_core::ZoneOutline::new(
        vcc,
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(8.0, 8.0, 18.0, 12.0)),
        Nm::from_um(250),
    );
    z_vcc.priority = 5;
    b.add_zone_outline(z_vcc);
    b.add_zone(
        partial,
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(2.0, 13.0, 8.0, 17.0)),
        Nm::from_um(250),
    );
    let mut board = b.build();
    board
        .pads
        .iter_mut()
        .find(|p| p.name == "V_NONE")
        .unwrap()
        .zone_connect = Some(PadConnection::None);

    let (ordered, deferred) = classify_poured_nets(&board);
    // Priority 5 (VCC) comes before priority 1 (GND), which comes before priority 0 (PARTIAL).
    assert_eq!(ordered, vec![vcc, gnd, partial]);
    assert_eq!(deferred, vec![vcc, gnd]);
    assert!(!deferred.contains(&partial));
    let _ = Track {
        net: gnd,
        layer: LayerId::TOP,
        start: Point::mm(0.0, 0.0),
        end: Point::mm(1.0, 0.0),
        width: Nm::from_um(250),
    };
}

#[test]
fn config_accessors_return_configured_values() {
    let cfg = PourPipelineConfig {
        emit_debug_overlay: false,
        allow_power_layer_tracks: true,
        ..PourPipelineConfig::default()
    };
    let pipe = PourPipeline::with_config(MockRouter::new("m1"), cfg.clone());
    assert!(!pipe.config().emit_debug_overlay);
    assert!(pipe.config().allow_power_layer_tracks);

    let post = PostPourRouter::with_config(MockRouter::new("m2"), cfg);
    assert!(!post.config().emit_debug_overlay);
    assert!(post.config().allow_power_layer_tracks);
}

#[test]
fn build_merged_overlay_emits_fanout_radius_and_filters_unpruned_dead_copper() {
    use crate::DeadCopperIsland;
    use pcb_core::FilledPolygon;

    let fanout_via = Via {
        net: NetId(1),
        position: Point::mm(5.0, 5.0),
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
    let poly = FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(1.0, 1.0, 4.0, 4.0)));
    let pour = PourResult {
        zones: Vec::new(),
        dead_copper: vec![
            DeadCopperIsland {
                net: NetId(1),
                layer: LayerId::TOP,
                area_nm2: poly.area_nm2(),
                polygon: poly.clone(),
                pruned: true,
            },
            DeadCopperIsland {
                net: NetId(1),
                layer: LayerId::BOTTOM,
                area_nm2: poly.area_nm2(),
                polygon: poly,
                pruned: false,
            },
        ],
        starved_thermals: Vec::new(),
        isolated_thermal_islands: Vec::new(),
    };

    let merged = build_merged_overlay(DebugOverlay::new(), &[fanout_via], &pour, true);
    let fanout_layer = merged
        .layers
        .iter()
        .find(|l| l.name == "plane-fanout")
        .expect("plane-fanout layer present");
    assert_eq!(fanout_layer.primitives.len(), 1);
    match &fanout_layer.primitives[0] {
        DebugPrimitive::Circle { radius, .. } => assert_eq!(*radius, Nm(420_000)),
        other => panic!("expected Circle, got {other:?}"),
    }

    let dead_layer = merged
        .layers
        .iter()
        .find(|l| l.name == "dead-copper")
        .expect("dead-copper layer present");
    assert_eq!(dead_layer.primitives.len(), 1);

    let no_fanout = build_merged_overlay(DebugOverlay::new(), &[], &pour, true);
    assert!(no_fanout.layers.iter().all(|l| l.name != "plane-fanout"));
}

#[test]
fn pour_pipeline_forwards_seed_fields_and_reports_elapsed_ms() {
    use std::sync::Mutex;
    use std::time::Duration;

    struct RecordingRouter {
        seen_seed: Mutex<Option<RouteSeed>>,
        sleep_ms: u64,
    }

    impl Router for RecordingRouter {
        fn name(&self) -> &str {
            "recording"
        }

        fn route(&self, _board: &Board) -> Result<RouteOutput, RouteError> {
            std::thread::sleep(Duration::from_millis(self.sleep_ms));
            Ok(RouteOutput::default())
        }
    }

    impl SeededRouter for RecordingRouter {
        fn route_seeded(
            &self,
            _board: &Board,
            seed: &RouteSeed,
        ) -> Result<RouteOutput, RouteError> {
            std::thread::sleep(Duration::from_millis(self.sleep_ms));
            *self.seen_seed.lock().unwrap() = Some(seed.clone());
            let mut out = RouteOutput::default();
            out.solution.tracks = seed.locked_tracks.clone();
            out.solution.vias = seed.locked_vias.clone();
            Ok(out)
        }
    }

    let mut b = Board::builder("seed_4l", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let gnd = b.add_net("GND");
    let vcc = b.add_net("VCC");
    b.add_smd_circle_pad(
        "G1",
        Point::mm(4.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "G2",
        Point::mm(16.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(gnd),
    );
    // VCC is poured on a Signal layer (BOTTOM), so it is deferred in `skip_nets` while GND
    // has an inner Power-layer plane trunk and is excluded from `skip_nets`.
    b.add_tht_pad(
        "V1",
        Point::mm(4.0, 16.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(vcc),
    );
    b.add_tht_pad(
        "V2",
        Point::mm(16.0, 16.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(vcc),
    );
    b.add_zone(
        gnd,
        LayerId(1),
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0)),
        Nm::from_um(250),
    );
    b.add_zone(
        vcc,
        LayerId(3),
        Polygon::from_rect(Rect::from_mm(1.0, 13.0, 19.0, 19.0)),
        Nm::from_um(250),
    );
    let mut board = b.build();
    board.layers = vec![
        pcb_core::Layer::with_role(LayerId::TOP, "F.Cu", pcb_core::LayerRole::Signal),
        pcb_core::Layer::with_role(LayerId(1), "In1.Cu", pcb_core::LayerRole::Power),
        pcb_core::Layer::with_role(LayerId(2), "In2.Cu", pcb_core::LayerRole::Power),
        pcb_core::Layer::with_role(LayerId(3), "B.Cu", pcb_core::LayerRole::Signal),
    ];

    let cfg = PourPipelineConfig {
        allow_power_layer_tracks: true,
        ..PourPipelineConfig::default()
    };
    let pipe = PourPipeline::with_config(
        RecordingRouter {
            seen_seed: Mutex::new(None),
            sleep_ms: 5,
        },
        cfg,
    );
    let out = pipe.route(&board).expect("pipeline route");
    assert!(out.stats.elapsed_ms >= 4.0 && out.stats.elapsed_ms < 1000.0);
    let seed = pipe.inner().seen_seed.lock().unwrap().clone().unwrap();
    assert!(!seed.locked_tracks.is_empty());
    assert!(!seed.plane_trunks.is_empty());
    assert!(seed.allow_power_layer_tracks);
    assert_eq!(seed.skip_nets, vec![vcc]);

    let post = PostPourRouter::new(RecordingRouter {
        seen_seed: Mutex::new(None),
        sleep_ms: 5,
    });
    let post_out = post.route(&board).expect("post route");
    assert!(post_out.stats.elapsed_ms >= 4.0 && post_out.stats.elapsed_ms < 1000.0);
}

#[test]
fn pour_pipeline_and_post_pour_stitch_rescue_and_emi_repour() {
    // 3-layer board: TOP = GND, IN1 = VCC (power), BOTTOM = GND.
    // TOP has 1 pad on left, BOTTOM has 1 pad on right, plus a large dead GND zone on TOP
    // overlapping BOTTOM so Phase A stitches and Phase B rescues; EMI grid places vias on GND
    // which MUST trigger re-pour cutting antipad holes in the IN1 VCC zone.
    let mut b = Board::builder("stitch_emi", Rect::from_mm(0.0, 0.0, 24.0, 20.0));
    let gnd = b.add_net("GND");
    let vcc = b.add_net("VCC");
    b.add_smd_circle_pad(
        "G1",
        Point::mm(3.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "G2",
        Point::mm(21.0, 10.0),
        Nm::from_mm(1.0),
        LayerId(2),
        Some(gnd),
    );
    b.add_tht_pad(
        "V1",
        Point::mm(3.0, 17.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(vcc),
    );
    // Two separate TOP GND zones: left (pad-bearing) and right (padless dead island >= 10 mm^2).
    b.add_zone(
        gnd,
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(1.5, 6.0, 10.0, 14.0)),
        Nm::from_um(250),
    );
    b.add_zone(
        gnd,
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(13.0, 6.0, 22.5, 14.0)),
        Nm::from_um(250),
    );
    // Full BOTTOM GND zone overlapping both TOP zones.
    b.add_zone(
        gnd,
        LayerId(2),
        Polygon::from_rect(Rect::from_mm(1.5, 2.0, 22.5, 14.0)),
        Nm::from_um(250),
    );
    // IN1 VCC zone covering the entire board.
    b.add_zone(
        vcc,
        LayerId(1),
        Polygon::from_rect(Rect::from_mm(1.5, 1.5, 22.5, 18.5)),
        Nm::from_um(250),
    );
    let mut board = b.build();
    board.layers = vec![
        pcb_core::Layer::with_role(LayerId::TOP, "F.Cu", pcb_core::LayerRole::Signal),
        pcb_core::Layer::with_role(LayerId(1), "In1.Cu", pcb_core::LayerRole::Signal),
        pcb_core::Layer::with_role(LayerId(2), "B.Cu", pcb_core::LayerRole::Signal),
    ];

    // First verify stitching alone (EMI disabled) re-pours zones around newly placed
    // stitching vias (kills `stitch_out.placed_vias != 0` -> `== 0`).
    let pipe_no_emi = PourPipeline::new(MockRouter::new("mock"));
    let out_no_emi = pipe_no_emi.route(&board).expect("pipe stitch only");
    let vcc_no_emi = out_no_emi
        .solution
        .zones
        .iter()
        .find(|z| z.net == vcc && z.layer == LayerId(1))
        .unwrap();
    assert!(!out_no_emi.solution.vias.is_empty());
    for v in out_no_emi.solution.vias.iter().filter(|v| v.net == gnd) {
        assert!(
            vcc_no_emi
                .polygons
                .iter()
                .all(|p| !p.contains_point(v.position)),
            "pipe did not re-pour after stitching"
        );
    }

    let post_no_emi = PostPourRouter::new(MockRouter::new("mock"));
    let post_out_no_emi = post_no_emi.route(&board).expect("post stitch only");
    let post_vcc_no_emi = post_out_no_emi
        .solution
        .zones
        .iter()
        .find(|z| z.net == vcc && z.layer == LayerId(1))
        .unwrap();
    assert!(!post_out_no_emi.solution.vias.is_empty());
    for v in post_out_no_emi
        .solution
        .vias
        .iter()
        .filter(|v| v.net == gnd)
    {
        assert!(
            post_vcc_no_emi
                .polygons
                .iter()
                .all(|p| !p.contains_point(v.position)),
            "post-pour did not re-pour after stitching"
        );
    }

    // Single-net PostPourRouter test: ensures `stitch_out.placed_vias != 0` re-pours
    // the rescued dead island into `solution.zones` without a second net masking it.
    let mut b_single = Board::builder("post_single_net", Rect::from_mm(0.0, 0.0, 24.0, 20.0));
    let gnd_s = b_single.add_net("GND");
    b_single.add_smd_circle_pad(
        "G1",
        Point::mm(3.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(gnd_s),
    );
    b_single.add_smd_circle_pad(
        "G2",
        Point::mm(21.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::BOTTOM,
        Some(gnd_s),
    );
    b_single.add_zone(
        gnd_s,
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(1.5, 6.0, 10.0, 14.0)),
        Nm::from_um(250),
    );
    b_single.add_zone(
        gnd_s,
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(13.0, 6.0, 22.5, 14.0)),
        Nm::from_um(250),
    );
    b_single.add_zone(
        gnd_s,
        LayerId::BOTTOM,
        Polygon::from_rect(Rect::from_mm(1.5, 2.0, 22.5, 14.0)),
        Nm::from_um(250),
    );
    let board_single = b_single.build();
    let single_out = PostPourRouter::new(MockRouter::new("mock"))
        .route(&board_single)
        .expect("single-net post-pour");
    let top_gnd_polys: usize = single_out
        .solution
        .zones
        .iter()
        .filter(|z| z.net == gnd_s && z.layer == LayerId::TOP)
        .map(|z| z.polygons.len())
        .sum();
    assert_eq!(
        top_gnd_polys, 2,
        "rescued TOP island must be re-poured into zones"
    );

    let mut cfg = PourPipelineConfig::default();
    cfg.emi.grid = Some(crate::config::StitchGridConfig {
        pitch: Nm(4_000_000),
        ..Default::default()
    });

    let pipe = PourPipeline::with_config(MockRouter::new("mock"), cfg.clone());
    let out = pipe.route(&board).expect("pipe stitch+emi");
    let note = out
        .stats
        .notes
        .iter()
        .find(|n| n.starts_with("pour-pipeline:"))
        .unwrap();
    assert!(note.contains("stitch_vias="));
    assert!(!note.contains("stitch_vias=0 "), "note={note}");
    assert!(note.contains("rescued_islands=1 "), "note={note}");
    assert!(!note.contains("emi_grid=0 "), "note={note}");
    assert!(
        note.contains("fill_calls=3 fanout_fill_calls=1"),
        "expected stage2 + stitch + emi fills and 1 fanout fill, note={note}"
    );
    assert_eq!(
        out.stats
            .phases
            .iter()
            .map(|p| p.name.as_str())
            .collect::<Vec<_>>(),
        vec![
            "pour.stage0_fanout",
            "pour.stage1_route",
            "inner.mock.seeded",
            "pour.stage2_initial_fill",
            "pour.stage3_stitch_and_recovery",
            "pour.stage3b_emi",
        ]
    );
    // Verify re-pour after EMI cut antipads in the IN1 VCC zone around every GND via.
    let vcc_zone = out
        .solution
        .zones
        .iter()
        .find(|z| z.net == vcc && z.layer == LayerId(1))
        .unwrap();
    for v in out.solution.vias.iter().filter(|v| v.net == gnd) {
        assert!(
            vcc_zone
                .polygons
                .iter()
                .all(|p| !p.contains_point(v.position)),
            "VCC zone was not re-poured around GND via at {:?}",
            v.position
        );
    }

    let post = PostPourRouter::with_config(MockRouter::new("mock"), cfg);
    let post_out = post.route(&board).expect("post stitch+emi");
    let post_note = post_out
        .stats
        .notes
        .iter()
        .find(|n| n.starts_with("post-pour:"))
        .unwrap();
    assert!(!post_note.contains("stitch_vias=0 "), "note={post_note}");
    assert!(post_note.contains("rescued_islands=1 "), "note={post_note}");
    assert!(!post_note.contains("emi_grid=0 "), "note={post_note}");
    assert!(
        post_note.contains("fill_calls=3"),
        "expected stage2 + stitch + emi fills in post-pour, note={post_note}"
    );
    assert_eq!(
        post_out
            .stats
            .phases
            .iter()
            .map(|p| p.name.as_str())
            .collect::<Vec<_>>(),
        vec![
            "pour.stage1_route",
            "inner.mock.route",
            "pour.stage2_initial_fill",
            "pour.stage3_stitch_and_recovery",
            "pour.stage3b_emi",
        ]
    );
    let post_vcc = post_out
        .solution
        .zones
        .iter()
        .find(|z| z.net == vcc && z.layer == LayerId(1))
        .unwrap();
    for v in post_out.solution.vias.iter().filter(|v| v.net == gnd) {
        assert!(
            post_vcc
                .polygons
                .iter()
                .all(|p| !p.contains_point(v.position)),
            "post-pour VCC zone was not re-poured around GND via at {:?}",
            v.position
        );
    }
}

#[test]
fn pour_pipeline_and_post_pour_trigger_tier1_tier2_and_tier3_recovery() {
    // Case A: Tier 1 dog-bone recovery:
    // Two GND SMD pads on TOP, GND zone ONLY on BOTTOM -> no TOP pour, so stitching places 0
    // vias, and Tier 1 places dog-bone stubs + vias to connect both pads to BOTTOM pour!
    let mut b1 = Board::builder("tier1_rec", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let gnd1 = b1.add_net("GND");
    b1.add_tht_pad(
        "G1",
        Point::mm(4.0, 10.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd1),
    );
    b1.add_smd_circle_pad(
        "G2",
        Point::mm(16.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(gnd1),
    );
    b1.add_zone(
        gnd1,
        LayerId::BOTTOM,
        Polygon::from_rect(Rect::from_mm(1.5, 1.5, 18.5, 18.5)),
        Nm::from_um(250),
    );
    let board1 = b1.build();

    let pipe1 = PourPipeline::new(MockRouter::new("mock"));
    let out1 = pipe1.route(&board1).expect("tier1 pipe");
    let n1 = out1
        .stats
        .notes
        .iter()
        .find(|n| n.starts_with("pour-pipeline:"))
        .unwrap();
    assert!(!n1.contains("tier1_tracks=0 "), "note={n1}");
    assert!(!n1.contains("tier1_vias=0 "), "note={n1}");
    assert!(n1.contains("tier2_runs=0 "), "note={n1}");
    assert!(n1.contains("tier3_iters=0 "), "note={n1}");
    assert!(
        n1.contains("fill_calls=1 fanout_fill_calls=0"),
        "same-net GND-only Tier 1 uses re_extract_only (only stage2 fill), note={n1}"
    );

    let post1 = PostPourRouter::new(MockRouter::new("mock"));
    let pout1 = post1.route(&board1).expect("tier1 post");
    let pn1 = pout1
        .stats
        .notes
        .iter()
        .find(|n| n.starts_with("post-pour:"))
        .unwrap();
    assert!(!pn1.contains("tier1_tracks=0 "), "note={pn1}");
    assert!(!pn1.contains("tier1_vias=0 "), "note={pn1}");
    assert!(
        pn1.contains("fill_calls=1"),
        "same-net GND-only Tier 1 uses re_extract_only in post-pour, note={pn1}"
    );
    assert_eq!(
        pout1
            .stats
            .phases
            .iter()
            .map(|p| p.name.as_str())
            .collect::<Vec<_>>(),
        vec![
            "pour.stage1_route",
            "inner.mock.route",
            "pour.stage2_initial_fill",
            "pour.stage3_stitch_and_recovery",
            "pour.stage3b_emi",
        ]
    );

    // Case B: Tier 2 and Tier 3 recovery:
    // Two GND SMD pads on TOP, BOTTOM zone only covers G1; a foreign SIG track blocks G2
    // so Tier 1 fails, Tier 2 runs (mock returns no improvement), and Tier 3 runs 1 iter.
    let mut b2 = Board::builder("tier2_3_rec", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let gnd2 = b2.add_net("GND");
    let sig2 = b2.add_net("SIG");
    b2.add_smd_circle_pad(
        "G1",
        Point::mm(4.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(gnd2),
    );
    b2.add_smd_circle_pad(
        "G2",
        Point::mm(16.0, 10.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(gnd2),
    );
    b2.add_smd_circle_pad(
        "S1",
        Point::mm(16.0, 4.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(sig2),
    );
    b2.add_smd_circle_pad(
        "S2",
        Point::mm(16.0, 16.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(sig2),
    );
    b2.add_zone(
        gnd2,
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(1.5, 6.0, 8.0, 14.0)),
        Nm::from_um(250),
    );
    let board2 = b2.build();

    struct BlockerMock {
        sig: NetId,
    }
    impl Router for BlockerMock {
        fn name(&self) -> &str {
            "blocker"
        }
        fn route(&self, _board: &Board) -> Result<RouteOutput, RouteError> {
            Ok(RouteOutput::default())
        }
    }
    impl SeededRouter for BlockerMock {
        fn route_seeded(
            &self,
            _board: &Board,
            seed: &RouteSeed,
        ) -> Result<RouteOutput, RouteError> {
            let mut out = RouteOutput::default();
            out.solution.tracks = seed.locked_tracks.clone();
            out.solution.vias = seed.locked_vias.clone();
            if !seed.skip_nets.contains(&self.sig) {
                out.solution.tracks.push(Track {
                    net: self.sig,
                    layer: LayerId::TOP,
                    start: Point::mm(14.5, 4.0),
                    end: Point::mm(14.5, 16.0),
                    width: Nm::from_um(250),
                });
            }
            Ok(out)
        }
    }

    let cfg2 = PourPipelineConfig {
        max_recovery_iterations: 1,
        ..PourPipelineConfig::default()
    };
    let pipe2 = PourPipeline::with_config(BlockerMock { sig: sig2 }, cfg2);
    let out2 = pipe2.route(&board2).expect("tier2+3 pipe");
    let n2 = out2
        .stats
        .notes
        .iter()
        .find(|n| n.starts_with("pour-pipeline:"))
        .unwrap();
    assert!(n2.contains("tier2_runs=1 "), "note={n2}");
    assert!(n2.contains("tier3_iters=1 "), "note={n2}");
    assert!(
        n2.contains("fill_calls=2 fanout_fill_calls=0"),
        "expected stage2 + tier3 fills (same-net tier2 uses re_extract_only), note={n2}"
    );
}

#[test]
fn classify_poured_nets_orders_wider_trace_first_on_equal_priority() {
    let mut b = Board::builder("prio_wide", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
    let high_narrow = b.add_net("HIGH_NARROW");
    let eq_narrow = b.add_net("EQ_NARROW");
    let eq_wide = b.add_net("EQ_WIDE");
    let low_wide = b.add_net("LOW_WIDE");

    let rect = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 29.0, 19.0));
    for (net, prio) in [
        (high_narrow, 5),
        (eq_narrow, 1),
        (eq_wide, 1),
        (low_wide, 0),
    ] {
        let mut z =
            pcb_core::ZoneOutline::new(net, LayerId::BOTTOM, rect.clone(), Nm::from_um(250));
        z.priority = prio;
        b.add_zone_outline(z);
    }

    let mut board = b.build();
    board
        .nets
        .iter_mut()
        .find(|n| n.id == high_narrow)
        .unwrap()
        .trace_width = Some(Nm::from_mm(0.2));
    board
        .nets
        .iter_mut()
        .find(|n| n.id == eq_narrow)
        .unwrap()
        .trace_width = Some(Nm::from_mm(0.2));
    board
        .nets
        .iter_mut()
        .find(|n| n.id == eq_wide)
        .unwrap()
        .trace_width = Some(Nm::from_mm(0.8));
    board
        .nets
        .iter_mut()
        .find(|n| n.id == low_wide)
        .unwrap()
        .trace_width = Some(Nm::from_mm(1.0));

    let (ordered, _) = classify_poured_nets(&board);
    assert_eq!(
        ordered,
        vec![high_narrow, eq_wide, eq_narrow, low_wide],
        "higher priority must win first; equal priority must order wider trace_width first"
    );
}

#[test]
fn emitted_locked_copper_and_non_locked_net_diffs_handle_multisets_and_ripped_nets() {
    use std::ops::ControlFlow;

    let t_a = Track {
        net: NetId(1),
        layer: LayerId(0),
        start: Point::mm(0.0, 0.0),
        end: Point::mm(2.0, 0.0),
        width: Nm::from_um(200),
    };
    let t_b = Track {
        net: NetId(1),
        layer: LayerId(0),
        start: Point::mm(2.0, 0.0),
        end: Point::mm(4.0, 0.0),
        width: Nm::from_um(200),
    };
    let v_a = Via {
        net: NetId(1),
        position: Point::mm(2.0, 0.0),
        diameter: Nm::from_um(600),
        drill: Nm::from_um(300),
        start_layer: LayerId(0),
        end_layer: LayerId(1),
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    let v_b = Via {
        net: NetId(2),
        position: Point::mm(5.0, 0.0),
        diameter: Nm::from_um(600),
        drill: Nm::from_um(300),
        start_layer: LayerId(0),
        end_layer: LayerId(1),
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };

    let mut locked = EmittedLockedCopper::default();
    // Record 2 copies of t_a and 2 copies of v_a.
    locked.record(&[t_a.clone(), t_a.clone()], &[v_a.clone(), v_a.clone()]);

    // Put non-locked `t_b` / `v_b` first so collapsing keys to `Default::default()` would
    // erroneously subtract `t_b` / `v_b` instead of `t_a` / `v_a`.
    let after = locked.non_locked_by_net(
        &[t_b.clone(), t_a.clone(), t_a.clone(), t_a.clone()],
        &[v_b.clone(), v_a.clone(), v_a.clone(), v_a.clone()],
    );
    assert_eq!(
        after.get(&NetId(1)),
        Some(&(vec![t_b, t_a.clone()], vec![v_a]))
    );
    assert_eq!(after.get(&NetId(2)), Some(&(Vec::new(), vec![v_b.clone()])));

    // Emit diffs: NetId(1) changed (tracks+vias), NetId(2) changed (via-only -> non-empty),
    // NetId(3) ripped up (was non-empty, now empty).
    let mut before: FxHashMap<NetId, (Vec<Track>, Vec<Via>)> = FxHashMap::default();
    before.insert(NetId(3), (vec![t_a], Vec::new()));

    struct Collector(Vec<RouteEvent>);
    impl RouteObserver for Collector {
        fn on_event(&mut self, event: RouteEvent) -> ControlFlow<()> {
            self.0.push(event);
            ControlFlow::Continue(())
        }
    }
    let mut col = Collector(Vec::new());
    let mut obs: Option<&mut (dyn RouteObserver + '_)> = Some(&mut col);
    emit_non_locked_net_diffs(&mut obs, &before, &after).unwrap();

    assert_eq!(col.0.len(), 3);
    assert!(
        matches!(&col.0[0], RouteEvent::NetRouted { net: NetId(1), tracks, vias } if tracks.len() == 2 && vias.len() == 1)
    );
    assert!(
        matches!(&col.0[1], RouteEvent::NetRouted { net: NetId(2), tracks, vias } if tracks.is_empty() && vias == &vec![v_b])
    );
    assert_eq!(col.0[2], RouteEvent::NetRippedUp { net: NetId(3) });
}

#[test]
fn route_observed_emits_locked_copper_only_when_fanout_has_copper() {
    use pcb_core::LayerRole;
    use std::ops::ControlFlow;

    struct Collector(Vec<RouteEvent>);
    impl RouteObserver for Collector {
        fn on_event(&mut self, event: RouteEvent) -> ControlFlow<()> {
            self.0.push(event);
            ControlFlow::Continue(())
        }
    }

    // Case 1: 2-layer board with no inner Power plane -> fanout has 0 tracks and 0 vias
    // -> no LockedCopperAdded emitted during PlaneFanout.
    let mut b_no_fanout =
        Board::builder("no_fanout", Rect::from_mm(0.0, 0.0, 14.0, 14.0)).layers(2);
    let gnd = b_no_fanout.add_net("GND");
    b_no_fanout.add_tht_pad(
        "P1",
        Point::mm(4.0, 7.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd),
    );
    b_no_fanout.add_tht_pad(
        "P2",
        Point::mm(10.0, 7.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd),
    );
    b_no_fanout.add_zone(
        gnd,
        LayerId::BOTTOM,
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 13.0, 13.0)),
        Nm::from_um(250),
    );
    let board1 = b_no_fanout.build();
    let pipe = PourPipeline::new(MockRouter::new("mock"));
    let mut col1 = Collector(Vec::new());
    pipe.route_observed(&board1, Some(&mut col1)).unwrap();
    // First event is PhaseStarted(PlaneFanout), second should NOT be LockedCopperAdded.
    assert_eq!(
        col1.0[0],
        RouteEvent::PhaseStarted {
            phase: RoutePhase::PlaneFanout
        }
    );
    assert!(!matches!(col1.0[1], RouteEvent::LockedCopperAdded { .. }));

    // Case 2: 4-layer board with inner Power plane and via-in-pad SMD pad -> fanout emits
    // a via with 0 tracks (`fanout.tracks.is_empty() && !fanout.vias.is_empty()`).
    let mut b_vip = Board::builder("vip_fanout", Rect::from_mm(0.0, 0.0, 14.0, 14.0)).layers(4);
    let gnd2 = b_vip.add_net("GND");
    b_vip.add_smd_circle_pad(
        "S1",
        Point::mm(4.0, 7.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(gnd2),
    );
    b_vip.add_tht_pad(
        "T1",
        Point::mm(10.0, 7.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd2),
    );
    b_vip.add_zone(
        gnd2,
        LayerId(1),
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 13.0, 13.0)),
        Nm::from_um(250),
    );
    let mut board2 = b_vip.build();
    board2.layers[1].role = LayerRole::Power;
    board2.rules.via_in_pad = pcb_core::ViaInPadPolicy::AllowAll;
    let mut col2 = Collector(Vec::new());
    pipe.route_observed(&board2, Some(&mut col2)).unwrap();
    assert!(
        matches!(
            &col2.0[1],
            RouteEvent::LockedCopperAdded { tracks, vias } if tracks.is_empty() && !vias.is_empty()
        ),
        "expected via-only fanout LockedCopperAdded, got {:?}",
        col2.0.get(1)
    );

    // Case 3: MockRouter (which does not check cancellation itself) + pre-cancelled observer
    // verifies PourPipeline's own `check_cancelled` aborts before Stage 0/1.
    struct PreCancelled;
    impl RouteObserver for PreCancelled {
        fn on_event(&mut self, _event: RouteEvent) -> ControlFlow<()> {
            panic!("on_event must not be called when wants_events() is false");
        }
        fn wants_events(&self) -> bool {
            false
        }
        fn is_cancelled(&self) -> bool {
            true
        }
    }
    let mut pre = PreCancelled;
    assert_eq!(
        pipe.route_observed(&board1, Some(&mut pre)),
        Err(RouteError::Cancelled)
    );

    // Case 4: Silent observer (`wants_events() == false`, `is_cancelled() == false`) completes
    // without receiving any events.
    struct SilentObserver;
    impl RouteObserver for SilentObserver {
        fn on_event(&mut self, _event: RouteEvent) -> ControlFlow<()> {
            panic!("on_event must not be called when wants_events() is false");
        }
        fn wants_events(&self) -> bool {
            false
        }
    }
    let mut silent = SilentObserver;
    pipe.route_observed(&board2, Some(&mut silent))
        .expect("silent observer route succeeds");
}

#[test]
fn classify_poured_nets_respects_winning_zone_shadowing_and_valid_layers() {
    let full = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0));

    // Case 1: Higher-priority foreign zone (GND, prio 1) shadows VCC (prio 0) at VCC's pad
    // on the only layer carrying a VCC zone -> VCC must NOT be deferred!
    let mut b1 = Board::builder("shadowed", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
    let gnd1 = b1.add_net("GND");
    let vcc1 = b1.add_net("VCC");
    b1.add_tht_pad(
        "G1",
        Point::mm(4.0, 10.0),
        Nm::from_mm(1.0),
        Nm::from_mm(0.5),
        Some(gnd1),
    );
    b1.add_tht_pad(
        "G2",
        Point::mm(16.0, 10.0),
        Nm::from_mm(1.0),
        Nm::from_mm(0.5),
        Some(gnd1),
    );
    b1.add_tht_pad(
        "V1",
        Point::mm(6.0, 10.0),
        Nm::from_mm(1.0),
        Nm::from_mm(0.5),
        Some(vcc1),
    );
    b1.add_tht_pad(
        "V2",
        Point::mm(14.0, 10.0),
        Nm::from_mm(1.0),
        Nm::from_mm(0.5),
        Some(vcc1),
    );
    let mut z_vcc1 = ZoneOutline::new(vcc1, LayerId::BOTTOM, full.clone(), Nm::from_um(250));
    z_vcc1.priority = 0;
    let mut z_gnd1 = ZoneOutline::new(
        gnd1,
        LayerId::BOTTOM,
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 10.0, 19.0)),
        Nm::from_um(250),
    );
    z_gnd1.priority = 1;
    b1.add_zone_outline(z_vcc1);
    b1.add_zone_outline(z_gnd1);
    let board1 = b1.build();
    let (_, deferred1) = classify_poured_nets(&board1);
    assert!(
        !deferred1.contains(&vcc1),
        "VCC pad V1 is shadowed by higher-priority GND zone on B.Cu"
    );

    // Case 2: Equal-priority foreign zone with LOWER zone_index shadows VCC on B.Cu -> NOT deferred.
    let mut b2 = Board::builder("eq_prio_shadow", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
    let gnd2 = b2.add_net("GND");
    let vcc2 = b2.add_net("VCC");
    b2.add_tht_pad(
        "V1",
        Point::mm(6.0, 10.0),
        Nm::from_mm(1.0),
        Nm::from_mm(0.5),
        Some(vcc2),
    );
    b2.add_tht_pad(
        "V2",
        Point::mm(14.0, 10.0),
        Nm::from_mm(1.0),
        Nm::from_mm(0.5),
        Some(vcc2),
    );
    b2.add_zone_outline(ZoneOutline::new(
        gnd2,
        LayerId::BOTTOM,
        full.clone(),
        Nm::from_um(250),
    ));
    b2.add_zone_outline(ZoneOutline::new(
        vcc2,
        LayerId::BOTTOM,
        full.clone(),
        Nm::from_um(250),
    ));
    let (_, deferred2) = classify_poured_nets(&b2.build());
    assert!(
        !deferred2.contains(&vcc2),
        "lower zone_index equal-priority foreign zone shadows VCC"
    );

    // Case 3: Shadowed on B.Cu, but unshadowed winning zone on F.Cu -> IS deferred!
    let mut board3 = board1;
    board3.zones.push(ZoneOutline::new(
        vcc1,
        LayerId::TOP,
        full.clone(),
        Nm::from_um(250),
    ));
    let (_, deferred3) = classify_poured_nets(&board3);
    assert!(
        deferred3.contains(&vcc1),
        "VCC has an unshadowed winning zone on F.Cu so it must be deferred"
    );

    // Case 4: Zone only on an invalid copper layer (LayerId(99) not in board.layers) -> NOT deferred!
    let mut b4 =
        Board::builder("invalid_layer_zone", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
    let vcc4 = b4.add_net("VCC");
    b4.add_tht_pad(
        "V1",
        Point::mm(6.0, 10.0),
        Nm::from_mm(1.0),
        Nm::from_mm(0.5),
        Some(vcc4),
    );
    b4.add_tht_pad(
        "V2",
        Point::mm(14.0, 10.0),
        Nm::from_mm(1.0),
        Nm::from_mm(0.5),
        Some(vcc4),
    );
    b4.add_zone_outline(ZoneOutline::new(vcc4, LayerId(99), full, Nm::from_um(250)));
    let (_, deferred4) = classify_poured_nets(&b4.build());
    assert!(
        !deferred4.contains(&vcc4),
        "invalid copper layer zone must not defer a poured net"
    );
}

#[test]
fn tier1_emits_non_locked_net_diffs_and_tier3_rips_up_tier1_via_without_observer_desync() {
    use std::ops::ControlFlow;
    use std::sync::Mutex;

    // 2-layer board:
    // - GND has a B.Cu pour [1..19, 1..19], a THT anchor pad at (3, 10), an SMD pad G1 at
    //   (10, 10) that Tier 1 rescues with a dog-bone stub + via, and an SMD pad G2 at (16, 10)
    //   surrounded by a SIG blocking track so Tier 1 cannot rescue G2 (forcing Tier 3!).
    // - Tier 3's mock router verifies G1's Tier 1 dog-bone track AND Tier 1 dog-bone via are
    //   in `seed.existing_tracks`/`seed.existing_vias` (NOT locked!), rips them up, and routes
    //   a single clean F.Cu track connecting all 3 GND pads while shifting SIG out of the way.
    let mut b =
        Board::builder("t1_t3_observer_sync", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    b.add_tht_pad(
        "G0",
        Point::mm(3.0, 10.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "G1",
        Point::mm(10.0, 10.0),
        Nm::from_mm(0.6),
        LayerId::TOP,
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "G2",
        Point::mm(16.0, 10.0),
        Nm::from_mm(0.6),
        LayerId::TOP,
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "S1",
        Point::mm(14.5, 6.0),
        Nm::from_mm(0.6),
        LayerId::TOP,
        Some(sig),
    );
    b.add_smd_circle_pad(
        "S2",
        Point::mm(14.5, 14.0),
        Nm::from_mm(0.6),
        LayerId::TOP,
        Some(sig),
    );
    // Via-keepout around G2 so Tier 1 cannot drop a dog-bone via near G2.
    b.add_keepout_with_restrictions(
        "NO_VIA_G2",
        Rect::from_mm(14.0, 8.0, 18.5, 12.0),
        pcb_core::LayerSet::All,
        pcb_core::KeepoutRestrictions {
            tracks: false,
            vias: true,
            copper_pours: false,
        },
    );
    b.add_zone(
        gnd,
        LayerId::BOTTOM,
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0)),
        Nm::from_um(250),
    );
    let board = b.build();

    struct Tier3RipupMock {
        gnd: NetId,
        sig: NetId,
        saw_tier1_via_unlocked: Mutex<bool>,
    }
    impl Router for Tier3RipupMock {
        fn name(&self) -> &str {
            "tier3-ripup-mock"
        }
        fn route(&self, _board: &Board) -> Result<RouteOutput, RouteError> {
            unreachable!()
        }
    }
    impl SeededRouter for Tier3RipupMock {
        fn route_seeded(&self, board: &Board, seed: &RouteSeed) -> Result<RouteOutput, RouteError> {
            self.route_seeded_observed(board, seed, None)
        }

        fn route_seeded_observed(
            &self,
            _board: &Board,
            seed: &RouteSeed,
            mut observer: Option<&mut (dyn RouteObserver + '_)>,
        ) -> Result<RouteOutput, RouteError> {
            let mut out = RouteOutput::default();
            out.solution.tracks = seed.locked_tracks.clone();
            out.solution.vias = seed.locked_vias.clone();
            if !seed.allow_ripup {
                // Stage 1: route SIG; Tier 2: no-op.
                if !seed.skip_nets.contains(&self.sig) {
                    let sig_track = Track {
                        net: self.sig,
                        layer: LayerId::TOP,
                        start: Point::mm(14.5, 6.0),
                        end: Point::mm(14.5, 14.0),
                        width: Nm::from_um(250),
                    };
                    out.solution.tracks.push(sig_track.clone());
                    if wants_events(&observer) {
                        emit_event(
                            &mut observer,
                            RouteEvent::NetRouted {
                                net: self.sig,
                                tracks: vec![sig_track],
                                vias: Vec::new(),
                            },
                        )?;
                    }
                }
                return Ok(out);
            }
            // Stage 3 Tier 3: Tier 1 dog-bone track and via of GND MUST be in existing_* (unlocked!).
            assert!(
                seed.existing_tracks.iter().any(|t| t.net == self.gnd),
                "Tier 1 dog-bone track must be rip-upable in Tier 3"
            );
            assert!(
                seed.existing_vias.iter().any(|v| v.net == self.gnd),
                "Tier 1 dog-bone via must be rip-upable in Tier 3"
            );
            assert!(
                !seed.locked_vias.iter().any(|v| v.net == self.gnd),
                "Tier 1 dog-bone via must NOT be locked in Tier 3"
            );
            *self.saw_tier1_via_unlocked.lock().unwrap() = true;

            // Rip up Tier 1 track+via (omit them!) and replace with a clean single-layer route.
            out.solution.tracks.push(Track {
                net: self.gnd,
                layer: LayerId::TOP,
                start: Point::mm(3.0, 10.0),
                end: Point::mm(16.0, 10.0),
                width: Nm::from_um(250),
            });
            out.solution.tracks.push(Track {
                net: self.sig,
                layer: LayerId::TOP,
                start: Point::mm(14.5, 6.0),
                end: Point::mm(14.5, 14.0),
                width: Nm::from_um(250),
            });
            Ok(out)
        }
    }

    struct EventLog(Vec<RouteEvent>);
    impl RouteObserver for EventLog {
        fn on_event(&mut self, event: RouteEvent) -> ControlFlow<()> {
            self.0.push(event);
            ControlFlow::Continue(())
        }
    }

    let mock = Tier3RipupMock {
        gnd,
        sig,
        saw_tier1_via_unlocked: Mutex::new(false),
    };
    let pipe = PourPipeline::with_config(
        mock,
        PourPipelineConfig {
            max_recovery_iterations: 1,
            ..PourPipelineConfig::default()
        },
    );
    let mut log = EventLog(Vec::new());
    let out = pipe
        .route_observed(&board, Some(&mut log))
        .expect("pipeline succeeds");

    assert!(*pipe.inner().saw_tier1_via_unlocked.lock().unwrap());

    // Tier 1 must NEVER emit RouteEvent::LockedCopperAdded!
    assert!(
        !log.0
            .iter()
            .any(|ev| matches!(ev, RouteEvent::LockedCopperAdded { .. })),
        "Tier 1 dog-bone copper must not emit LockedCopperAdded; events={:?}",
        log.0
    );

    // Reconstruct final observer state from emitted events and verify exact copper multiset
    // parity with `out.solution` (zero ghost Tier 1 tracks or vias!).
    let mut obs_by_net: FxHashMap<NetId, (Vec<Track>, Vec<Via>)> = FxHashMap::default();
    let mut obs_locked_tracks: Vec<Track> = Vec::new();
    let mut obs_locked_vias: Vec<Via> = Vec::new();
    let mut saw_t1_net_routed_with_via = false;
    for ev in &log.0 {
        match ev {
            RouteEvent::NetRouted { net, tracks, vias } => {
                if *net == gnd && !vias.is_empty() {
                    saw_t1_net_routed_with_via = true;
                }
                obs_by_net.insert(*net, (tracks.clone(), vias.clone()));
            }
            RouteEvent::NetRippedUp { net } => {
                obs_by_net.remove(net);
            }
            RouteEvent::LockedCopperAdded { tracks, vias } => {
                obs_locked_tracks.extend(tracks.iter().cloned());
                obs_locked_vias.extend(vias.iter().cloned());
            }
            _ => {}
        }
    }
    assert!(
        saw_t1_net_routed_with_via,
        "Tier 1 must emit NetRouted containing its dog-bone stub + via"
    );

    let mut obs_tracks: Vec<TrackMultiKey> = obs_by_net
        .values()
        .flat_map(|(ts, _)| ts.iter())
        .chain(obs_locked_tracks.iter())
        .map(track_multi_key)
        .collect();
    let mut obs_vias: Vec<ViaMultiKey> = obs_by_net
        .values()
        .flat_map(|(_, vs)| vs.iter())
        .chain(obs_locked_vias.iter())
        .map(via_multi_key)
        .collect();
    let mut sol_tracks: Vec<TrackMultiKey> =
        out.solution.tracks.iter().map(track_multi_key).collect();
    let mut sol_vias: Vec<ViaMultiKey> = out.solution.vias.iter().map(via_multi_key).collect();
    obs_tracks.sort_unstable();
    obs_vias.sort_unstable();
    sol_tracks.sort_unstable();
    sol_vias.sort_unstable();

    assert_eq!(
        obs_tracks, sol_tracks,
        "observer tracks must match solution"
    );
    assert_eq!(obs_vias, sol_vias, "observer vias must match solution");
    assert!(
        sol_vias.is_empty(),
        "ripped-up Tier 1 via must be gone from both solution and observer"
    );
}

struct RecordingObserver(Vec<RouteEvent>);

impl RouteObserver for RecordingObserver {
    fn on_event(&mut self, event: RouteEvent) -> std::ops::ControlFlow<()> {
        self.0.push(event);
        std::ops::ControlFlow::Continue(())
    }
}

fn make_stage3b_narrow_neck_board() -> (Board, NetId, NetId) {
    // 3-layer board: F.Cu(0, Signal) full GND pour, In1.Cu(1, Signal) narrow VCC strip
    // (y = 9.0..11.0, width 2.0 mm) connecting two VCC pads at (3, 10) and (27, 10),
    // B.Cu(2, Signal) full GND pour.
    // Because In1.Cu has LayerRole::Signal (not Power), ForeignPowerZoneIndex does not block
    // GND EMI vias on y=10.0, so a GND via placed at y=10.0 with Anti-Pad r≈0.82 mm + 0.3 mm
    // min_thickness completely severs the 2.0 mm VCC neck unless Stage 3b's gate catches it.
    let mut b =
        Board::builder("stage3b_neck", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).custom_layers(vec![
            pcb_core::Layer::with_role(LayerId(0), "F.Cu", pcb_core::LayerRole::Signal),
            pcb_core::Layer::with_role(LayerId(1), "In1.Cu", pcb_core::LayerRole::Signal),
            pcb_core::Layer::with_role(LayerId(2), "B.Cu", pcb_core::LayerRole::Signal),
        ]);
    let gnd = b.add_net("GND");
    let vcc = b.add_net("VCC");

    b.add_tht_pad(
        "G1",
        Point::mm(2.0, 2.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd),
    );
    b.add_tht_pad(
        "G2",
        Point::mm(28.0, 18.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "V1",
        Point::mm(3.0, 10.0),
        Nm::from_mm(1.0),
        LayerId(1),
        Some(vcc),
    );
    b.add_smd_circle_pad(
        "V2",
        Point::mm(27.0, 10.0),
        Nm::from_mm(1.0),
        LayerId(1),
        Some(vcc),
    );

    let full = Polygon::from_rect(Rect::from_mm(0.4, 0.4, 29.6, 19.6));
    b.add_zone(gnd, LayerId(0), full.clone(), Nm::from_um(250));
    b.add_zone(gnd, LayerId(2), full, Nm::from_um(250));

    let mut z_vcc = ZoneOutline::new(
        vcc,
        LayerId(1),
        Polygon::from_rect(Rect::from_mm(2.0, 9.0, 28.0, 11.0)),
        Nm::from_um(400),
    );
    z_vcc.pad_connection = PadConnection::Solid;
    z_vcc.min_thickness = Nm::from_um(300);
    b.add_zone_outline(z_vcc);

    let mut board = b.build();
    board.rules.via_diameter = Nm::from_um(800);
    board.rules.via_drill = Nm::from_um(400);
    (board, gnd, vcc)
}

#[test]
fn stage3b_emi_gate_bisects_offending_via_on_foreign_signal_pour_in_pipeline_and_post_pour() {
    let (board, gnd, vcc) = make_stage3b_narrow_neck_board();

    let emi_cfg = crate::config::EmiStitchingConfig {
        grid: Some(crate::config::StitchGridConfig {
            pitch: Nm(5_000_000),
            pattern: crate::config::GridPattern::Orthogonal,
            max_vias: None,
        }),
        ..crate::config::EmiStitchingConfig::disabled()
    };
    let cfg = PourPipelineConfig {
        emi: emi_cfg,
        ..PourPipelineConfig::default()
    };

    // 1. PourPipeline with observer: must drop y=10.0 severing vias, keep y=5.0/15.0 vias,
    //    keep VCC connected (0 missing, 0 DRC errors), and emit LockedCopperAdded ONLY for
    //    the verified committed subset after refill!
    let pipe = PourPipeline::with_config(MockRouter::new("mock"), cfg.clone());
    let mut log = RecordingObserver(Vec::new());
    let out = pipe
        .route_observed(&board, Some(&mut log))
        .expect("pipeline succeeds");

    let drc = pcb_drc::check_drc(&board, &out.solution);
    assert_eq!(drc.error_count(), 0, "DRC errors: {:?}", drc.violations);
    assert!(
        drc.ratsnest.is_empty(),
        "Stage 3b must preserve VCC connectivity: {:?}",
        drc.ratsnest
    );

    let gnd_vias: Vec<&Via> = out.solution.vias.iter().filter(|v| v.net == gnd).collect();
    assert!(
        !gnd_vias.is_empty(),
        "innocent GND grid vias at y=5mm / y=15mm must be retained"
    );
    assert!(
        gnd_vias.iter().all(|v| v.position.y != Nm::from_mm(10.0)),
        "severing GND vias on y=10mm must be pruned by Stage 3b gate; got {:?}",
        gnd_vias
    );

    // Verify observer emitted LockedCopperAdded with the exact final committed EMI vias,
    // followed by PoursUpdated (never prematurely before refill).
    let locked_events: Vec<&Vec<Via>> = log
        .0
        .iter()
        .filter_map(|ev| match ev {
            RouteEvent::LockedCopperAdded { vias, .. } => Some(vias),
            _ => None,
        })
        .collect();
    assert_eq!(locked_events.len(), 1);
    assert_eq!(locked_events[0].len(), gnd_vias.len());
    assert!(
        locked_events[0]
            .iter()
            .all(|v| v.position.y != Nm::from_mm(10.0)),
        "observer must never receive rolled-back offending vias"
    );
    let locked_pos = log
        .0
        .iter()
        .rposition(|ev| matches!(ev, RouteEvent::LockedCopperAdded { .. }))
        .unwrap();
    let pour_pos = log
        .0
        .iter()
        .rposition(|ev| matches!(ev, RouteEvent::PoursUpdated { .. }))
        .unwrap();
    assert!(
        pour_pos > locked_pos,
        "PoursUpdated must follow committed LockedCopperAdded"
    );

    // 2. PostPourRouter must enforce the identical Stage 3b non-regression gate!
    let post = PostPourRouter::with_config(MockRouter::new("mock_post"), cfg);
    let post_out = post.route(&board).expect("post-pour succeeds");
    let post_drc = pcb_drc::check_drc(&board, &post_out.solution);
    assert_eq!(
        post_drc.error_count(),
        0,
        "PostPourRouter DRC errors: {:?}",
        post_drc.violations
    );
    assert!(
        post_drc.ratsnest.is_empty(),
        "PostPourRouter Stage 3b must preserve VCC connectivity: {:?}",
        post_drc.ratsnest
    );
    let post_gnd_vias: Vec<&Via> = post_out
        .solution
        .vias
        .iter()
        .filter(|v| v.net == gnd)
        .collect();
    assert_eq!(post_gnd_vias.len(), gnd_vias.len());
    let _ = vcc;
}

#[test]
fn stage3b_emi_gate_bisection_handles_mixed_suspects_cap_full_rollback_and_cancel() {
    use crate::emi::{EmiPassKind, TaggedEmiVia};
    use crate::stitch::make_through_via;

    let (board, gnd, vcc) = make_stage3b_narrow_neck_board();
    let ctx = PourContext::new(&board).expect("ctx");
    let base_state = ctx.fill_initial(&board, &[], &[]).expect("fill");
    let ordered_poured = vec![gnd, vcc];
    assert_eq!(
        missing_pad_connections(&board, vcc, &[], &[], &base_state.result),
        0
    );

    let mk_tagged = |x_mm: f64, y_mm: f64, pass: EmiPassKind| TaggedEmiVia {
        via: make_through_via(&board, gnd, Point::mm(x_mm, y_mm)).unwrap(),
        pass,
    };

    // Case A: 2 innocent vias (y=4.0), 3 non-offending vias at y=8.3 (whose Anti-Pad r≈0.804mm
    // reaches y=9.104 > 9.0 so they ARE classified as suspects on the y=9..11 strip, yet carve
    // only 0.1 mm and do NOT sever the neck!), and 2 severing vias right at y=10.0!
    // Bisection must keep all 2 innocent + 3 benign suspects and drop ONLY the 2 severers,
    // with exact per-pass EmiStitchOutcome counts!
    let mixed = vec![
        mk_tagged(6.0, 4.0, EmiPassKind::ReturnPath), // innocent
        mk_tagged(24.0, 4.0, EmiPassKind::Fence),     // innocent
        mk_tagged(8.0, 8.3, EmiPassKind::Fence),      // benign suspect (touches strip bbox)
        mk_tagged(12.0, 10.0, EmiPassKind::Grid),     // OFFENDER 1 (severs VCC)
        mk_tagged(16.0, 8.3, EmiPassKind::ReturnPath), // benign suspect
        mk_tagged(20.0, 10.0, EmiPassKind::Grid),     // OFFENDER 2 (severs VCC)
        mk_tagged(24.0, 8.3, EmiPassKind::Grid),      // benign suspect
    ];
    let mut vias_a = Vec::new();
    let mut state_a = ctx.fill_initial(&board, &[], &[]).expect("fill");
    let mut fills_a = 0u32;
    let mut no_obs: Option<&mut (dyn RouteObserver + '_)> = None;
    let out_a = gate_and_commit_emi_vias(
        &board,
        &ctx,
        &ordered_poured,
        &[],
        &mut vias_a,
        &mut state_a,
        mixed,
        &mut fills_a,
        None,
        &mut no_obs,
    )
    .expect("case A");
    assert_eq!(out_a.return_path_vias, 2);
    assert_eq!(out_a.fence_vias, 2);
    assert_eq!(out_a.grid_vias, 1);
    assert_eq!(vias_a.len(), 5);
    assert_eq!(
        missing_pad_connections(&board, vcc, &[], &vias_a, &state_a.result),
        0
    );

    // Case B: Single offending via with 0 innocent vias -> full Stage 3b rollback with
    // zeroed outcome, untouched vias/state, 0 extra bisect refills, and NO observer events!
    let mut vias_b = Vec::new();
    let mut state_b = ctx.fill_initial(&board, &[], &[]).expect("fill");
    let mut fills_b = 0u32;
    let mut log_b = RecordingObserver(Vec::new());
    let mut obs_b: Option<&mut (dyn RouteObserver + '_)> = Some(&mut log_b);
    let out_b = gate_and_commit_emi_vias(
        &board,
        &ctx,
        &ordered_poured,
        &[],
        &mut vias_b,
        &mut state_b,
        vec![mk_tagged(15.0, 10.0, EmiPassKind::Grid)],
        &mut fills_b,
        None,
        &mut obs_b,
    )
    .expect("case B");
    assert_eq!(out_b, EmiStitchOutcome::default());
    assert!(vias_b.is_empty());
    assert_eq!(
        fills_b, 1,
        "single proven offender needs 0 extra bisect refills beyond initial batch"
    );
    assert!(
        log_b.0.is_empty(),
        "full Stage 3b rollback must emit zero observer events"
    );

    // Case C: Budget cap MAX_EMI_BISECT_REFILLS = 8 with 1 innocent via + 16 offending
    // suspects -> innocent verification consumes 1 of the 8 bisect refills, leaving 7 for
    // bisection (total fills == 1 + MAX_EMI_BISECT_REFILLS == 9), falling back cleanly to
    // the verified innocent via!
    let mut mixed_cap: Vec<TaggedEmiVia> = vec![mk_tagged(6.0, 4.0, EmiPassKind::Fence)];
    mixed_cap.extend((0..16).map(|i| mk_tagged(6.0 + (i as f64) * 1.1, 10.0, EmiPassKind::Grid)));
    let mut vias_c = Vec::new();
    let mut state_c = ctx.fill_initial(&board, &[], &[]).expect("fill");
    let mut fills_c = 0u32;
    let out_c = gate_and_commit_emi_vias(
        &board,
        &ctx,
        &ordered_poured,
        &[],
        &mut vias_c,
        &mut state_c,
        mixed_cap,
        &mut fills_c,
        None,
        &mut no_obs,
    )
    .expect("case C");
    assert_eq!(out_c.fence_vias, 1);
    assert_eq!(out_c.grid_vias, 0);
    assert_eq!(vias_c.len(), 1);
    assert_eq!(
        fills_c,
        1 + MAX_EMI_BISECT_REFILLS as u32,
        "bisection must strictly respect MAX_EMI_BISECT_REFILLS={MAX_EMI_BISECT_REFILLS} (counting innocent check)"
    );

    // Case D: Cooperative cancellation mid-bisection returns RouteError::Cancelled!
    struct CountingCancelObserver {
        calls: AtomicUsize,
        cancel_on_call: usize,
    }
    impl RouteObserver for CountingCancelObserver {
        fn on_event(&mut self, _event: RouteEvent) -> std::ops::ControlFlow<()> {
            std::ops::ControlFlow::Continue(())
        }
        fn is_cancelled(&self) -> bool {
            self.calls.fetch_add(1, Ordering::Relaxed) >= self.cancel_on_call
        }
    }
    let mut cancel_obs = CountingCancelObserver {
        calls: AtomicUsize::new(0),
        cancel_on_call: 1, // allow initial batch (call 0), cancel on 1st bisect step (call 1)
    };
    let mut obs_d: Option<&mut (dyn RouteObserver + '_)> = Some(&mut cancel_obs);
    let mut vias_d = Vec::new();
    let mut state_d = ctx.fill_initial(&board, &[], &[]).expect("fill");
    let mut fills_d = 0u32;
    let res_d = gate_and_commit_emi_vias(
        &board,
        &ctx,
        &ordered_poured,
        &[],
        &mut vias_d,
        &mut state_d,
        vec![
            mk_tagged(10.0, 10.0, EmiPassKind::Grid),
            mk_tagged(20.0, 10.0, EmiPassKind::Grid),
        ],
        &mut fills_d,
        None,
        &mut obs_d,
    );
    assert_eq!(res_d, Err(RouteError::Cancelled));
    assert!(vias_d.is_empty());
    assert_eq!(fills_d, 1);
}

#[test]
fn partition_emi_suspects_classifies_foreign_dirty_layer_intersections_accurately() {
    use crate::emi::{EmiPassKind, TaggedEmiVia};

    let mut b =
        Board::builder("part_suspects", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).custom_layers(vec![
            pcb_core::Layer::with_role(LayerId(0), "F.Cu", pcb_core::LayerRole::Signal),
            pcb_core::Layer::with_role(LayerId(1), "In1.Cu", pcb_core::LayerRole::Signal),
            pcb_core::Layer::with_role(LayerId(2), "B.Cu", pcb_core::LayerRole::Signal),
        ]);
    let gnd = b.add_net("GND");
    let vcc = b.add_net("VCC");
    let aux = b.add_net("AUX");
    b.add_smd_circle_pad(
        "V0",
        Point::mm(3.5, 3.5),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(vcc),
    );
    b.add_smd_circle_pad(
        "V1",
        Point::mm(10.0, 10.0),
        Nm::from_mm(1.0),
        LayerId(1),
        Some(vcc),
    );
    b.add_smd_circle_pad(
        "G1",
        Point::mm(3.5, 16.0),
        Nm::from_mm(1.0),
        LayerId(1),
        Some(gnd),
    );
    // Clean-layer VCC zone on L0 (clean in dirty mask below) with huge clearance 2mm.
    let mut z_vcc_l0 = ZoneOutline::new(
        vcc,
        LayerId(0),
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 6.0, 6.0)),
        Nm::from_mm(2.0),
    );
    z_vcc_l0.pad_connection = PadConnection::Solid;
    b.add_zone_outline(z_vcc_l0);
    // Dirty-layer VCC zone on L1: outline covers x=8..22, y=8..12, but a copper_pours keepout
    // on x=16..22 trims the filled polygon to x=8..16, y=8..12 (testing !covered_net_layers!).
    let mut z_vcc_l1 = ZoneOutline::new(
        vcc,
        LayerId(1),
        Polygon::from_rect(Rect::from_mm(8.0, 8.0, 22.0, 12.0)),
        Nm::from_mm(1.0), // > default 200um clearance
    );
    z_vcc_l1.pad_connection = PadConnection::Solid;
    b.add_zone_outline(z_vcc_l1);
    b.add_keepout_with_restrictions(
        "TRIM_VCC_L1",
        Rect::from_mm(16.0, 7.0, 23.0, 13.0),
        pcb_core::LayerSet::Single(LayerId(1)),
        pcb_core::KeepoutRestrictions {
            tracks: false,
            vias: false,
            copper_pours: true,
        },
    );
    // Dirty-layer AUX zone on L2 with NO pads -> pruned, so 0 pre-Stage-3b polygons (tests
    // ZoneOutline fallback for regressed nets lacking pre-Stage-3b polygons on dirty layers!).
    let z_aux_l2 = ZoneOutline::new(
        aux,
        LayerId(2),
        Polygon::from_rect(Rect::from_mm(22.0, 14.0, 28.0, 18.0)),
        Nm::from_um(300),
    );
    b.add_zone_outline(z_aux_l2);
    // Non-regressed GND zone on L1.
    b.add_zone(
        gnd,
        LayerId(1),
        Polygon::from_rect(Rect::from_mm(1.0, 14.0, 6.0, 18.0)),
        Nm::from_um(250),
    );

    let mut board = b.build();
    board.rules.via_diameter = Nm::from_um(800);
    board.rules.via_drill = Nm::from_um(400);
    let ctx = PourContext::new(&board).expect("ctx");
    let base_state = ctx.fill_initial(&board, &[], &[]).expect("fill");
    // Manually clear AUX polygons from base_state so AUX exercises the ZoneOutline fallback.
    let mut trimmed_state = base_state;
    trimmed_state.result.zones.retain(|z| z.net != aux);

    let mk_via = |net: NetId, x: f64, y: f64, s: LayerId, e: LayerId| TaggedEmiVia {
        via: Via {
            net,
            position: Point::mm(x, y),
            diameter: board.rules.via_diameter,
            drill: board.rules.via_drill,
            start_layer: s,
            end_layer: e,
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        pass: EmiPassKind::Grid,
    };

    let placed = vec![
        // 0: GND via inside VCC's L1 zone clearance (1.0mm + 0.4mm = 1.4mm > dist 1.0mm from y=8) -> SUSPECT
        mk_via(gnd, 12.0, 7.0, LayerId(0), LayerId(2)),
        // 1: GND via touching AUX's L2 fallback ZoneOutline -> SUSPECT
        mk_via(gnd, 25.0, 16.0, LayerId(0), LayerId(2)),
        // 2: Same-net VCC via on top of VCC's L1 pour -> INNOCENT (tv.via.net == rn)
        mk_via(vcc, 12.0, 10.0, LayerId(0), LayerId(2)),
        // 3: Blind GND via spanning L0..L0 on top of VCC's L1 pour -> INNOCENT (!spans_layer(L1))
        mk_via(gnd, 12.0, 10.0, LayerId(0), LayerId(0)),
        // 4: GND via on clean L0 VCC zone (batch_dirty[0] == false) -> INNOCENT
        mk_via(gnd, 3.5, 3.5, LayerId(0), LayerId(2)),
        // 5: GND via inside trimmed-off right half of VCC L1 outline (x=20, 4mm from filled x=16) -> INNOCENT
        mk_via(gnd, 20.0, 10.0, LayerId(0), LayerId(2)),
        // 6: GND via on non-regressed GND L1 zone -> INNOCENT
        mk_via(gnd, 3.5, 16.0, LayerId(0), LayerId(2)),
    ];

    let dirty = [false, true, true];
    let (innocent, suspects) =
        partition_emi_suspects(&board, &ctx, &trimmed_state, &placed, &dirty, &[vcc, aux]);
    assert_eq!(suspects, vec![placed[0].clone(), placed[1].clone()]);
    assert_eq!(
        innocent,
        vec![
            placed[2].clone(),
            placed[3].clone(),
            placed[4].clone(),
            placed[5].clone(),
            placed[6].clone(),
        ]
    );
}

#[test]
fn recover_starved_thermal_tie_stubs_emits_legal_stubs_for_rect_and_large_circle_pads() {
    let mut b = Board::builder("starved_tie_stub_unit", Rect::from_mm(0.0, 0.0, 30.0, 20.0));
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");

    // 1. Rect pad at (8, 10) surrounded on 3 orthogonal sides (-X, +X, +Y) -> 1 spoke (-Y).
    b.add_smd_rect_pad(
        "R_STARVED",
        Point::mm(8.0, 10.0),
        Nm::from_mm(1.2),
        Nm::from_mm(1.2),
        LayerId::TOP,
        Some(gnd),
    );
    // 2. Large Circle pad (2.0 mm diameter) at (20, 10) whose 3 diagonal corners (135°, 225°,
    //    315°) are blocked by diagonal SIG tracks, leaving only the 45° (+X, +Y) spoke open.
    //    Because r = 1.0 mm, `0.707 * r` would fall short inside the thermal gap while exact `r`
    //    reaches cleanly into the pour!
    b.add_smd_circle_pad(
        "C_STARVED",
        Point::mm(20.0, 10.0),
        Nm::from_mm(2.0),
        LayerId::TOP,
        Some(gnd),
    );
    let mut board = b.build();
    board.rules.clearance = Nm::from_mm(0.2);
    board.rules.min_clearance = Some(Nm::from_mm(0.2));
    board.rules.min_resolved_spokes = Some(2);

    let mut zo = ZoneOutline::new(
        gnd,
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 29.0, 19.0)),
        Nm::from_mm(0.3),
    );
    zo.min_thickness = Nm::from_mm(0.25);
    zo.thermal_gap = Nm::from_mm(0.5);
    zo.thermal_bridge_width = Nm::from_mm(0.4);
    board.zones.push(zo);

    let mut tracks = vec![
        // U-fence around R_STARVED (8, 10) leaving -Y open
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(6.5, 8.5),
            end: Point::mm(6.5, 11.5),
            width: Nm::from_mm(0.3),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(9.5, 8.5),
            end: Point::mm(9.5, 11.5),
            width: Nm::from_mm(0.3),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(6.5, 11.5),
            end: Point::mm(9.5, 11.5),
            width: Nm::from_mm(0.3),
        },
        // Block 135°, 225°, and 315° diagonals around 2.0 mm C_STARVED (20, 10) leaving only 45° open
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(18.0, 10.5),
            end: Point::mm(19.5, 12.0),
            width: Nm::from_mm(0.3),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(18.0, 9.5),
            end: Point::mm(19.5, 8.0),
            width: Nm::from_mm(0.3),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(20.5, 8.0),
            end: Point::mm(22.0, 9.5),
            width: Nm::from_mm(0.3),
        },
    ];

    let ctx = PourContext::new(&board).expect("PourContext::new");
    let state = ctx
        .fill_initial(&board, &tracks, &[])
        .expect("fill_initial");
    assert_eq!(
        state.result.starved_thermals.len(),
        2,
        "both R_STARVED and C_STARVED must be reported starved before tie-stub recovery: {:?}",
        state.result.starved_thermals
    );

    let added = recover_starved_thermal_tie_stubs(
        &board,
        &ctx,
        &PourPipelineConfig::default(),
        &state.result,
        &mut tracks,
        &[],
    );
    assert_eq!(added, 2, "expected tie stubs for both starved pads");

    let drc = pcb_drc::check_drc(
        &board,
        &pcb_core::RoutingSolution {
            tracks,
            vias: Vec::new(),
            zones: state.result.zones,
        },
    );
    assert!(
        drc.is_clean(),
        "recovered board must pass pcb-drc cleanly: {:?}",
        drc.violations
    );
}

#[test]
fn recover_starved_thermal_tie_stubs_filters_angles_shapes_widths_and_foreign_pour() {
    // 1. Power-layer gating, resolved_spokes bounds (0 vs required), existing same-net vs foreign
    //    touching track, width neckdown fallback, rotated Rect + Polygons pad geometry, and
    //    foreign-pour clearance boundary.
    let mut b = Board::builder("tie_stub_edges", Rect::from_mm(0.0, 0.0, 40.0, 30.0))
        .custom_layers(vec![
            pcb_core::Layer::with_role(LayerId(0), "F.Cu", pcb_core::LayerRole::Signal),
            pcb_core::Layer::with_role(LayerId(1), "In1.Cu", pcb_core::LayerRole::Power),
        ]);
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    let vcc = b.add_net("VCC");

    // Pad 0: unrelated distractor so `find(|p| p.id == st.pad)` must scan past index 0.
    b.add_smd_circle_pad(
        "D0",
        Point::mm(2.0, 2.0),
        Nm::from_mm(0.6),
        LayerId(0),
        Some(sig),
    );

    // Pad 1: Rotated asymmetric Rect pad (30 deg) on TOP (Signal) at (10.0, 10.0).
    let p_rot = b.add_pad(
        "P_ROT",
        Point::mm(10.0, 10.0),
        PadShape::Rect {
            width: Nm::from_mm(1.6),
            height: Nm::from_mm(0.8),
        },
        30_000,
        pcb_core::LayerSet::Single(LayerId(0)),
        Some(gnd),
        None,
    );

    // Pad 2: Polygon pad on TOP at (25.0, 10.0).
    let poly_shape = PadShape::Polygons(vec![Polygon::from_rect(Rect::from_mm(
        -0.8, -0.5, 0.8, 0.5,
    ))]);
    let p_poly = b.add_pad(
        "P_POLY",
        Point::mm(25.0, 10.0),
        poly_shape,
        0,
        pcb_core::LayerSet::Single(LayerId(0)),
        Some(gnd),
        None,
    );

    // Pad 3: THT pad on In1.Cu (Power) at (10.0, 22.0).
    let p_pwr = b.add_tht_pad(
        "P_PWR",
        Point::mm(10.0, 22.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(gnd),
    );

    // Pad 4: Circle pad on TOP at (25.0, 22.0) for angle-offset & foreign-pour clearance testing.
    let p_ang = b.add_smd_circle_pad(
        "P_ANG",
        Point::mm(25.0, 22.0),
        Nm::from_mm(1.2),
        LayerId(0),
        Some(gnd),
    );

    let mut board = b.build();
    board.rules.trace_width = Nm::from_um(500); // target_w > floor_w
    board.rules.min_trace_width = Some(Nm::from_um(150));
    board.rules.clearance = Nm::from_um(200);

    // Custom thermal_gap = 400um, min_thickness = 400um (overlap = 200um) on TOP GND zone.
    let mut z_top = ZoneOutline::new(
        gnd,
        LayerId(0),
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 39.0, 29.0)),
        Nm::from_um(200),
    );
    z_top.thermal_gap = Nm::from_um(400);
    z_top.min_thickness = Nm::from_um(400);
    let z_pwr = ZoneOutline::new(
        gnd,
        LayerId(1),
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 39.0, 29.0)),
        Nm::from_um(200),
    );
    board.zones.push(z_top);
    board.zones.push(z_pwr);

    let ctx = PourContext::new(&board).expect("ctx");
    let full_top_poly = pcb_core::FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 39.0, 29.0)),
        Vec::new(),
    );
    // Foreign VCC pour on TOP occupying x=[25.1..28.0], y=[22.8..25.0] (blocks +45° near P_ANG!).
    let vcc_poly = pcb_core::FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(25.1, 22.8, 28.0, 25.0)),
        Vec::new(),
    );
    let pour = PourResult {
        zones: vec![
            pcb_core::FilledZone {
                net: gnd,
                layer: LayerId(0),
                kind: Default::default(),
                clearance: Some(Nm::from_um(200)),
                polygons: vec![full_top_poly.clone()],
            },
            pcb_core::FilledZone {
                net: gnd,
                layer: LayerId(1),
                kind: Default::default(),
                clearance: Some(Nm::from_um(200)),
                polygons: vec![full_top_poly],
            },
            pcb_core::FilledZone {
                net: vcc,
                layer: LayerId(0),
                kind: Default::default(),
                clearance: Some(Nm::from_um(300)),
                polygons: vec![vcc_poly],
            },
        ],
        dead_copper: Vec::new(),
        starved_thermals: vec![
            // resolved_spokes == 0 -> must be skipped!
            crate::StarvedThermalPad {
                pad: p_rot,
                layer: LayerId(0),
                net: gnd,
                resolved_spokes: 0,
                required_spokes: 2,
            },
            // resolved_spokes == required_spokes -> must be skipped!
            crate::StarvedThermalPad {
                pad: p_poly,
                layer: LayerId(0),
                net: gnd,
                resolved_spokes: 2,
                required_spokes: 2,
            },
            // Valid partial starved on Power layer -> skipped when allow_power_layer_tracks=false!
            crate::StarvedThermalPad {
                pad: p_pwr,
                layer: LayerId(1),
                net: gnd,
                resolved_spokes: 1,
                required_spokes: 2,
            },
        ],
        isolated_thermal_islands: Vec::new(),
    };

    let mut tracks_skip = Vec::new();
    let cfg_no_pwr = PourPipelineConfig {
        allow_power_layer_tracks: false,
        ..PourPipelineConfig::default()
    };
    assert_eq!(
        recover_starved_thermal_tie_stubs(&board, &ctx, &cfg_no_pwr, &pour, &mut tracks_skip, &[]),
        0,
        "resolved=0, resolved==required, and disallowed power layer must emit 0 stubs"
    );

    // Now allow power layer tracks -> p_pwr gets 1 stub!
    let cfg_pwr = PourPipelineConfig {
        allow_power_layer_tracks: true,
        ..PourPipelineConfig::default()
    };
    assert_eq!(
        recover_starved_thermal_tie_stubs(&board, &ctx, &cfg_pwr, &pour, &mut tracks_skip, &[]),
        1,
        "allow_power_layer_tracks=true must emit stub on Power layer"
    );

    // Re-running with the same-net track now touching p_pwr must skip it (0 added)!
    assert_eq!(
        recover_starved_thermal_tie_stubs(&board, &ctx, &cfg_pwr, &pour, &mut tracks_skip, &[]),
        0,
        "existing same-net touching track must suppress duplicate tie stub"
    );

    // Test P_ROT, P_POLY, and P_ANG (with a foreign track touching P_ROT so `tr.net == st.net` is tested,
    // and blocking tracks around P_ANG forcing fallback to later angles & neckdown width):
    let mut pour_active = pour.clone();
    pour_active.starved_thermals = vec![
        crate::StarvedThermalPad {
            pad: p_rot,
            layer: LayerId(0),
            net: gnd,
            resolved_spokes: 1,
            required_spokes: 2,
        },
        crate::StarvedThermalPad {
            pad: p_poly,
            layer: LayerId(0),
            net: gnd,
            resolved_spokes: 1,
            required_spokes: 2,
        },
        crate::StarvedThermalPad {
            pad: p_ang,
            layer: LayerId(0),
            net: gnd,
            resolved_spokes: 1,
            required_spokes: 2,
        },
    ];
    // Block P_ANG's 0°..315° angles except the 7th/8th angle (or narrow gap requiring floor_w=150um)
    // and place a foreign track near P_ROT's -X side (not blocking +X).
    let mut tracks_act = vec![
        // Foreign track at P_ROT's west edge (does not block +30° stub, tests `tr.net == st.net`).
        Track {
            net: sig,
            layer: LayerId(0),
            start: Point::mm(8.0, 10.0),
            end: Point::mm(8.5, 10.0),
            width: Nm::from_um(200),
        },
        // Block P_ANG's 135°, 225°, 315° primary circle spokes (45° is blocked by vcc_poly!)
        // and block 90°, 180°, 270° intermediate angles so ONLY 0° (+X, angle_offset 7*FRAC_PI_4 from 45°) fits!
        // West wall at x=24.1 (blocks 135°, 180°, 225°):
        Track {
            net: sig,
            layer: LayerId(0),
            start: Point::mm(24.1, 21.0),
            end: Point::mm(24.1, 23.0),
            width: Nm::from_um(250),
        },
        // South wall at y=21.1 (blocks 225°, 270°, 315°):
        Track {
            net: sig,
            layer: LayerId(0),
            start: Point::mm(24.1, 21.1),
            end: Point::mm(26.0, 21.1),
            width: Nm::from_um(250),
        },
        // North wall at y=22.9 (blocks 90°, 135°):
        Track {
            net: sig,
            layer: LayerId(0),
            start: Point::mm(24.1, 22.9),
            end: Point::mm(25.3, 22.9),
            width: Nm::from_um(250),
        },
        // Narrow channel along +X of P_ANG (y=22.0 ± 0.45mm -> gap=0.90mm;
        // with clearance=0.2mm + track_half=0.1mm = 0.30mm each side -> available width = 0.30mm,
        // so target_w=0.50mm fails and floor_w=0.15mm succeeds!).
        Track {
            net: sig,
            layer: LayerId(0),
            start: Point::mm(25.8, 22.45),
            end: Point::mm(27.0, 22.45),
            width: Nm::from_um(200),
        },
        Track {
            net: sig,
            layer: LayerId(0),
            start: Point::mm(25.8, 21.55),
            end: Point::mm(27.0, 21.55),
            width: Nm::from_um(200),
        },
    ];
    let added_act = recover_starved_thermal_tie_stubs(
        &board,
        &ctx,
        &cfg_no_pwr,
        &pour_active,
        &mut tracks_act,
        &[],
    );
    assert_eq!(
        added_act, 3,
        "P_ROT, P_POLY, and P_ANG must each get a tie stub"
    );

    // Verify P_ROT stub length matches pad_hx(800um) + thermal_gap(400um) + overlap(200um) = 1_400um at 30 deg.
    let rot_tr = tracks_act
        .iter()
        .find(|t| t.net == gnd && t.start == Point::mm(10.0, 10.0))
        .expect("P_ROT stub");
    let rot_len = rot_tr.start.distance_nm(rot_tr.end);
    assert!(
        (rot_len - 1_400_000.0).abs() <= 2_000.0,
        "expected P_ROT stub length ~1.4mm, got {rot_len}"
    );
    // Verify P_ROT stub direction is ~30 deg (both dx > 0 and dy > 0).
    assert!(rot_tr.end.x.0 > rot_tr.start.x.0 + 1_100_000);
    assert!(rot_tr.end.y.0 > rot_tr.start.y.0 + 600_000);

    // Verify P_POLY stub length matches 800um + 400um + 200um = 1.4mm.
    let poly_tr = tracks_act
        .iter()
        .find(|t| t.net == gnd && t.start == Point::mm(25.0, 10.0))
        .expect("P_POLY stub");
    let poly_len = poly_tr.start.distance_nm(poly_tr.end);
    assert!(
        (poly_len - 1_400_000.0).abs() <= 2_000.0,
        "expected P_POLY stub length ~1.4mm, got {poly_len}"
    );

    // Verify P_ANG fell back to floor_w = 150um along +X (avoiding vcc_poly at 45° and blocked angles).
    let ang_tr = tracks_act
        .iter()
        .find(|t| t.net == gnd && t.start == Point::mm(25.0, 22.0))
        .expect("P_ANG stub");
    assert_eq!(
        ang_tr.width,
        Nm::from_um(150),
        "P_ANG must neck down to floor_w=150um"
    );
    assert!(
        ang_tr.end.x.0 > ang_tr.start.x.0 + 1_000_000
            && (ang_tr.end.y.0 - ang_tr.start.y.0).abs() < 10_000,
        "P_ANG stub must exit along +X (7*FRAC_PI_4 from 45°), got end={:?}",
        ang_tr.end
    );
}

#[test]
fn route_observed_emits_events_for_stage4_tie_stubs_and_starved_recovery() {
    // Board where a single starved thermal pad on TOP is left partially starved (1 spoke)
    // by immutable keepouts, so Stage 4 tie-stub recovery fires inside `route_observed`
    // and emits `PhaseStarted(StrandedRecovery)` + `NetRouted` with the new stub!
    let mut b = Board::builder("stage4_obs", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
    let gnd = b.add_net("GND");
    b.add_tht_pad(
        "G1",
        Point::mm(3.0, 10.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(gnd),
    );
    b.add_pad(
        "G_STARVED",
        Point::mm(10.0, 10.0),
        PadShape::Rect {
            width: Nm::from_mm(1.2),
            height: Nm::from_mm(1.2),
        },
        0,
        pcb_core::LayerSet::Single(LayerId::TOP),
        Some(gnd),
        None,
    );
    let mut board = b.build();
    for (name, min, max) in [
        ("block_west", Point::mm(8.0, 8.5), Point::mm(9.3, 11.5)),
        ("block_north", Point::mm(8.5, 10.7), Point::mm(11.5, 12.0)),
        ("block_south", Point::mm(8.5, 8.0), Point::mm(11.5, 9.3)),
    ] {
        board.keepouts.push(pcb_core::Keepout {
            name: name.into(),
            rect: Rect::new(min, max),
            polygon: None,
            layers: pcb_core::LayerSet::Single(LayerId::TOP),
            restrictions: pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: false,
                copper_pours: true,
            },
        });
    }
    let mut zo = ZoneOutline::new(
        gnd,
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0)),
        Nm::from_um(200),
    );
    zo.min_resolved_spokes = Some(2);
    board.zones.push(zo);

    struct NoOpRouter;
    impl pcb_core::Router for NoOpRouter {
        fn name(&self) -> &str {
            "noop"
        }
        fn route(&self, _board: &Board) -> Result<pcb_core::RouteOutput, RouteError> {
            Ok(pcb_core::RouteOutput {
                solution: pcb_core::RoutingSolution::default(),
                stats: pcb_core::RouteStats::default(),
                debug: Default::default(),
            })
        }
    }
    impl pcb_core::SeededRouter for NoOpRouter {
        fn route_seeded(
            &self,
            _board: &Board,
            seed: &pcb_core::RouteSeed,
        ) -> Result<pcb_core::RouteOutput, RouteError> {
            Ok(pcb_core::RouteOutput {
                solution: pcb_core::RoutingSolution {
                    tracks: seed.locked_tracks.clone(),
                    vias: seed.locked_vias.clone(),
                    zones: Vec::new(),
                },
                stats: pcb_core::RouteStats::default(),
                debug: Default::default(),
            })
        }
    }
    struct LogObs(Vec<RouteEvent>);
    impl RouteObserver for LogObs {
        fn on_event(&mut self, event: RouteEvent) -> std::ops::ControlFlow<()> {
            self.0.push(event);
            std::ops::ControlFlow::Continue(())
        }
    }

    let pipe = PourPipeline::with_config(NoOpRouter, PourPipelineConfig::default());
    let mut obs = LogObs(Vec::new());
    let out = pipe
        .route_observed(&board, Some(&mut obs))
        .expect("route_observed");
    assert!(
        !out.solution.tracks.is_empty(),
        "Stage 4 tie-stub recovery must emit a tie stub track"
    );
    assert!(
        obs.0.iter().any(|e| matches!(
            e,
            RouteEvent::PhaseStarted {
                phase: RoutePhase::StrandedRecovery
            }
        )),
        "Stage 4 tie-stub recovery must emit PhaseStarted(StrandedRecovery)"
    );
    assert!(
        obs.0.iter().any(|e| matches!(e, RouteEvent::NetRouted { net, tracks, .. } if *net == gnd && !tracks.is_empty())),
        "Stage 4 tie-stub recovery must emit NetRouted with the new tie stub"
    );

    // Case 2: Board where `starved_thermals` has ONLY `resolved_spokes == 0` (all 4 spokes blocked
    // by keepouts), so `added_stubs == 0` -> must NOT emit spurious `PhaseStarted(StrandedRecovery)`
    // (kills `added_stubs > 0` -> `>=` on pipeline.rs:659).
    let mut board_zero = board.clone();
    board_zero.keepouts.push(pcb_core::Keepout {
        name: "block_east".into(),
        rect: Rect::from_mm(10.7, 8.5, 12.0, 11.5),
        polygon: None,
        layers: pcb_core::LayerSet::Single(LayerId::TOP),
        restrictions: pcb_core::KeepoutRestrictions {
            tracks: false,
            vias: false,
            copper_pours: true,
        },
    });
    // Also add a same-net direct track to G_STARVED? No, make G_STARVED connected via B.Cu THT
    // so stranded recovery doesn't run; only Stage 4 sees resolved_spokes == 0 and returns 0 stubs!
    board_zero.pads[1].drill = Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.5)));
    board_zero.pads[1].layers = pcb_core::LayerSet::All;
    board_zero.zones.push(ZoneOutline::new(
        gnd,
        LayerId::BOTTOM,
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0)),
        Nm::from_um(200),
    ));
    let mut obs_zero = LogObs(Vec::new());
    let _ = pipe
        .route_observed(&board_zero, Some(&mut obs_zero))
        .expect("route_observed zero stubs");
    assert!(
        !obs_zero.0.iter().any(|e| matches!(
            e,
            RouteEvent::PhaseStarted {
                phase: RoutePhase::StrandedRecovery
            }
        )),
        "when added_stubs == 0, Stage 4 must NOT emit PhaseStarted(StrandedRecovery)"
    );

    // Case 3: `route_observed` invokes `recover_starved_thermals` (line 547 `!= 0` -> `== 0`)
    // when a movable signal track blocks a starved thermal spoke!
    let mut b_st = Board::builder("stage3_st_rec", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
    let g_st = b_st.add_net("GND");
    let s_st = b_st.add_net("SIG");
    b_st.add_tht_pad(
        "GM",
        Point::mm(3.0, 10.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(g_st),
    );
    b_st.add_pad(
        "GS",
        Point::mm(10.0, 10.0),
        PadShape::Rect {
            width: Nm::from_mm(1.2),
            height: Nm::from_mm(1.2),
        },
        0,
        pcb_core::LayerSet::Single(LayerId::TOP),
        Some(g_st),
        None,
    );
    b_st.add_smd_circle_pad(
        "SA",
        Point::mm(11.0, 3.0),
        Nm::from_mm(0.6),
        LayerId::TOP,
        Some(s_st),
    );
    b_st.add_smd_circle_pad(
        "SB",
        Point::mm(11.0, 17.0),
        Nm::from_mm(0.6),
        LayerId::TOP,
        Some(s_st),
    );
    let mut board_st = b_st.build();
    for (name, min, max) in [
        ("bw", Point::mm(8.0, 8.5), Point::mm(9.3, 11.5)),
        ("bs", Point::mm(8.5, 8.0), Point::mm(11.5, 9.3)),
    ] {
        board_st.keepouts.push(pcb_core::Keepout {
            name: name.into(),
            rect: Rect::new(min, max),
            polygon: None,
            layers: pcb_core::LayerSet::Single(LayerId::TOP),
            restrictions: pcb_core::KeepoutRestrictions {
                tracks: false,
                vias: false,
                copper_pours: true,
            },
        });
    }
    let mut zo_st = ZoneOutline::new(
        g_st,
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0)),
        Nm::from_um(200),
    );
    zo_st.min_resolved_spokes = Some(2);
    board_st.zones.push(zo_st);

    struct StarvedDetourRouter(NetId);
    impl pcb_core::Router for StarvedDetourRouter {
        fn name(&self) -> &str {
            "detour"
        }
        fn route(&self, _board: &Board) -> Result<pcb_core::RouteOutput, RouteError> {
            Ok(pcb_core::RouteOutput::default())
        }
    }
    impl pcb_core::SeededRouter for StarvedDetourRouter {
        fn route_seeded(
            &self,
            board: &Board,
            seed: &pcb_core::RouteSeed,
        ) -> Result<pcb_core::RouteOutput, RouteError> {
            let mut ts = seed.locked_tracks.clone();
            if board
                .keepouts
                .iter()
                .any(|k| k.name.starts_with("__thermal_spoke_"))
            {
                ts.extend([
                    Track {
                        net: self.0,
                        layer: LayerId::TOP,
                        start: Point::mm(11.0, 3.0),
                        end: Point::mm(15.0, 3.0),
                        width: Nm::from_um(300),
                    },
                    Track {
                        net: self.0,
                        layer: LayerId::TOP,
                        start: Point::mm(15.0, 3.0),
                        end: Point::mm(15.0, 17.0),
                        width: Nm::from_um(300),
                    },
                    Track {
                        net: self.0,
                        layer: LayerId::TOP,
                        start: Point::mm(15.0, 17.0),
                        end: Point::mm(11.0, 17.0),
                        width: Nm::from_um(300),
                    },
                ]);
            } else {
                ts.push(Track {
                    net: self.0,
                    layer: LayerId::TOP,
                    start: Point::mm(11.0, 3.0),
                    end: Point::mm(11.0, 17.0),
                    width: Nm::from_um(300),
                });
            }
            Ok(pcb_core::RouteOutput {
                solution: pcb_core::RoutingSolution {
                    tracks: ts,
                    vias: seed.locked_vias.clone(),
                    zones: Vec::new(),
                },
                stats: pcb_core::RouteStats::default(),
                debug: Default::default(),
            })
        }
    }
    let pipe_st =
        PourPipeline::with_config(StarvedDetourRouter(s_st), PourPipelineConfig::default());
    let out_st = pipe_st
        .route_observed(&board_st, None)
        .expect("route_observed starved rec");
    assert!(
        out_st
            .solution
            .tracks
            .iter()
            .any(|t| t.net == s_st && t.start == Point::mm(15.0, 3.0)),
        "route_observed must invoke recover_starved_thermals and accept SIG detour"
    );
}

#[test]
fn recover_starved_thermal_tie_stubs_precision_angles_zones_and_foreign_boundary() {
    // Targets the remaining exact-boundary mutants in `recover_starved_thermal_tie_stubs`:
    // - same-net track in rotated pad bbox corner not touching pad (`820:33 && -> ||`)
    // - higher-priority foreign/other-layer zones (`838, 839`), THT copper_offset drill match (`841-842`)
    // - foreign pour on OTHER layer (`882`), same-net pour on OTHER layer (`938`)
    // - angle offsets `3*FRAC_PI_2`, `3*FRAC_PI_4`, `5*FRAC_PI_4` (`898-901`)
    // - rotated Rect with off=FRAC_PI_2 (`908, 909, 914`)
    // - Polygon pad with off=FRAC_PI_4 (`920`)
    // - foreign pour exact clearance boundary `cp.distance_nm - half_w + 1.0 < req` (`962-964`)
    let mut b = Board::builder("tie_stub_prec", Rect::from_mm(0.0, 0.0, 60.0, 30.0)).layers(2);
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG");
    let vcc = b.add_net("VCC");

    // Pad 0: 30°-rotated Rect pad at (10, 10), 1.6 x 0.6 mm (hx=800um, hy=300um).
    // +30° (off=0) blocked by a foreign track, forcing off=FRAC_PI_2 (world_ang = 120°)!
    let p_rot = b.add_pad(
        "P_ROT",
        Point::mm(10.0, 10.0),
        PadShape::Rect {
            width: Nm::from_mm(1.6),
            height: Nm::from_mm(0.6),
        },
        30_000,
        pcb_core::LayerSet::Single(LayerId::TOP),
        Some(gnd),
        None,
    );
    // Pad 1: Asymmetric Polygon pad at (20, 10) (max_y=0.5 != -min_y=0.1 -> kills `920:69 + -> -`),
    // with 0°/90°/180°/270° blocked -> forces off=FRAC_PI_4!
    let p_poly = b.add_pad(
        "P_POLY",
        Point::mm(20.0, 10.0),
        PadShape::Polygons(vec![Polygon::from_rect(Rect::from_mm(
            -0.8, -0.1, 0.8, 0.5,
        ))]),
        0,
        pcb_core::LayerSet::Single(LayerId::TOP),
        Some(gnd),
        None,
    );
    // Pad 2: THT pad at (30, 10) with copper_offset=(2mm, 0) so copper is OUTSIDE z_tht [28..30.3, 8..12]
    // while drill (r=300um) is at x=30.0 (dist to outline x=30.3 is 0 <= drill_r + 1.0, inside outline;
    // put outline right edge at x=29.700001 so pad.position=(30.0,10.0) has dist=299_999 <= 300_000 + 1.0!).
    let p_tht_off = b.add_pad(
        "P_THT_OFF",
        Point::mm(30.0, 10.0),
        PadShape::Circle {
            diameter: Nm::from_mm(0.6),
        },
        0,
        pcb_core::LayerSet::All,
        Some(gnd),
        Some(pcb_core::DrillShape::Circle(Nm::from_um(600))), // drill_r = 300_000
    );
    // Pads 3, 4, 5: Rect pads at (10, 22), (20, 22), (30, 22) testing angles 3*PI/2 (270°), 3*PI/4 (135°), 5*PI/4 (225°).
    let p_270 = b.add_pad(
        "P_270",
        Point::mm(10.0, 22.0),
        PadShape::Rect {
            width: Nm::from_mm(1.0),
            height: Nm::from_mm(1.0),
        },
        0,
        pcb_core::LayerSet::Single(LayerId::TOP),
        Some(gnd),
        None,
    );
    let p_135 = b.add_pad(
        "P_135",
        Point::mm(20.0, 22.0),
        PadShape::Rect {
            width: Nm::from_mm(1.0),
            height: Nm::from_mm(1.0),
        },
        0,
        pcb_core::LayerSet::Single(LayerId::TOP),
        Some(gnd),
        None,
    );
    let p_225 = b.add_pad(
        "P_225",
        Point::mm(30.0, 22.0),
        PadShape::Rect {
            width: Nm::from_mm(1.0),
            height: Nm::from_mm(1.0),
        },
        0,
        pcb_core::LayerSet::Single(LayerId::TOP),
        Some(gnd),
        None,
    );
    // Pad 6: Rect pad at (45, 10) for exact foreign-pour clearance boundary test.
    let p_fclr = b.add_pad(
        "P_FCLR",
        Point::mm(45.0, 10.0),
        PadShape::Rect {
            width: Nm::from_mm(1.0),
            height: Nm::from_mm(1.0),
        },
        0,
        pcb_core::LayerSet::Single(LayerId::TOP),
        Some(gnd),
        None,
    );

    let mut board = b.build();
    board.pads[2].copper_offset = Point::nm(2_000_000, 0); // copper at (32.0, 10.0), drill at (30.0, 10.0)
    board.rules.trace_width = Nm::from_um(200); // half_w = 100_000
    board.rules.min_trace_width = Some(Nm::from_um(200));
    board.rules.clearance = Nm::from_um(200);

    // Main TOP GND zone covering [1..59, 1..29] EXCEPT leaving [29.7..34.0, 8.0..12.0] outside?
    // Even cleaner: separate TOP GND zones so P_THT_OFF's zone has thermal_gap=600um!
    let mut z_main = ZoneOutline::new(
        gnd,
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 28.0, 29.0)),
        Nm::from_um(200),
    );
    z_main.thermal_gap = Nm::from_um(300);
    z_main.min_thickness = Nm::from_um(200);
    // Zone for P_THT_OFF ending at x = 29_699_999 (exact dist from drill center 30_000_000 = 300_001 == drill_r + 1.0 -> kills `842:44 + -> *`!):
    let mut z_tht = ZoneOutline::new(
        gnd,
        LayerId::TOP,
        Polygon::from_rect(Rect::new(
            Point::nm(28_500_000, 8_000_000),
            Point::nm(29_699_999, 12_000_000),
        )),
        Nm::from_um(200),
    );
    z_tht.thermal_gap = Nm::from_um(700); // distinct thermal_gap!
    z_tht.min_thickness = Nm::from_um(200);
    let mut z_right = ZoneOutline::new(
        gnd,
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(35.0, 1.0, 59.0, 29.0)),
        Nm::from_um(200),
    );
    z_right.thermal_gap = Nm::from_um(300);
    z_right.min_thickness = Nm::from_um(200);
    // Higher-priority foreign VCC zone and higher-priority BOTTOM GND zone with HUGE thermal_gap=2mm:
    // if `838`/`839` (`&& -> ||`) matches them, P_ROT's stub length would jump to >2.5mm!
    let mut z_hi_foreign = ZoneOutline::new(
        vcc,
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 59.0, 29.0)),
        Nm::from_um(200),
    );
    z_hi_foreign.priority = 10;
    z_hi_foreign.thermal_gap = Nm::from_mm(2.0);
    let mut z_hi_bot = ZoneOutline::new(
        gnd,
        LayerId::BOTTOM,
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 59.0, 29.0)),
        Nm::from_um(200),
    );
    z_hi_bot.priority = 10;
    z_hi_bot.thermal_gap = Nm::from_mm(2.0);
    board
        .zones
        .extend([z_main, z_tht, z_right, z_hi_foreign, z_hi_bot]);

    let ctx = PourContext::new(&board).expect("ctx");
    // TOP GND pour has a cutout over P_ROT's +30° tip [10.8..12.0, 10.3..11.5] so ONLY BOTTOM GND
    // covers +30° (kills `938:53 && -> ||`), while TOP GND covers 120°!
    let gnd_top_left = pcb_core::FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 10.6, 29.0)),
        Vec::new(),
    );
    let gnd_top_mid = pcb_core::FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(15.0, 1.0, 35.0, 29.0)),
        Vec::new(),
    );
    let gnd_top_right = pcb_core::FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(35.0, 1.0, 59.0, 29.0)),
        Vec::new(),
    );
    let gnd_bot_full = pcb_core::FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 59.0, 29.0)),
        Vec::new(),
    );
    // Foreign VCC pour on BOTTOM overlapping P_ROT/P_270 (kills `882:33 == -> !=`).
    let vcc_bot_poly = pcb_core::FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(8.0, 8.0, 12.0, 25.0)),
        Vec::new(),
    );
    // Foreign VCC pour on TOP near P_FCLR (45.0, 10.0), req = 300_000, half_w = 100_000:
    // +X stub runs along y=10_000_000 from x=45.0 to x=45.9.
    // Place VCC edge at y = 10_000_000 + 399_998 -> cp.distance_nm = 399_998 -> 399_998 - 100_000 + 1.0 = 299_999 < 300_000 -> BLOCKS +X!
    // Place another VCC edge at x = 45_000_000 + 399_999 along +Y (y=10.0..10.9) -> cp.distance_nm = 399_999 -> 399_999 - 100_000 + 1.0 = 300_000 (NOT < 300_000) -> ALLOWS +Y!
    let vcc_top_block_e = pcb_core::FilledPolygon::new(
        Polygon::from_rect(Rect::new(
            Point::nm(45_500_000, 10_399_998),
            Point::nm(47_000_000, 11_500_000),
        )),
        Vec::new(),
    );
    let vcc_top_exact_n = pcb_core::FilledPolygon::new(
        Polygon::from_rect(Rect::new(
            Point::nm(45_399_999, 10_500_000),
            Point::nm(47_000_000, 12_000_000),
        )),
        Vec::new(),
    );

    let pour = PourResult {
        zones: vec![
            pcb_core::FilledZone {
                net: gnd,
                layer: LayerId::TOP,
                kind: Default::default(),
                clearance: Some(Nm::from_um(200)),
                polygons: vec![gnd_top_left, gnd_top_mid, gnd_top_right],
            },
            pcb_core::FilledZone {
                net: gnd,
                layer: LayerId::BOTTOM,
                kind: Default::default(),
                clearance: Some(Nm::from_um(200)),
                polygons: vec![gnd_bot_full],
            },
            pcb_core::FilledZone {
                net: vcc,
                layer: LayerId::BOTTOM,
                kind: Default::default(),
                clearance: Some(Nm::from_um(300)),
                polygons: vec![vcc_bot_poly],
            },
            pcb_core::FilledZone {
                net: vcc,
                layer: LayerId::TOP,
                kind: Default::default(),
                clearance: Some(Nm::from_um(300)),
                polygons: vec![vcc_top_block_e, vcc_top_exact_n],
            },
        ],
        dead_copper: Vec::new(),
        starved_thermals: [p_rot, p_poly, p_tht_off, p_270, p_135, p_225, p_fclr]
            .into_iter()
            .map(|pad| crate::StarvedThermalPad {
                pad,
                layer: LayerId::TOP,
                net: gnd,
                resolved_spokes: 1,
                required_spokes: 2,
            })
            .collect(),
        isolated_thermal_islands: Vec::new(),
    };

    let mut tracks = vec![
        // Same-net track in P_ROT's bbox corner (not touching rotated rect!) -> kills `820:33 && -> ||`!
        Track {
            net: gnd,
            layer: LayerId::TOP,
            start: Point::nm(9_160_000, 10_650_000),
            end: Point::nm(9_160_000, 10_655_000),
            width: Nm::from_um(20),
        },
        // Block P_POLY's 0°, 90°, 180°, 270° -> forces 45° (off = FRAC_PI_4)!
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(21.1, 9.95),
            end: Point::mm(21.1, 10.05),
            width: Nm::from_um(150),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(19.95, 10.65),
            end: Point::mm(20.05, 10.65),
            width: Nm::from_um(150),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(18.9, 9.95),
            end: Point::mm(18.9, 10.05),
            width: Nm::from_um(150),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(19.95, 9.35),
            end: Point::mm(20.05, 9.35),
            width: Nm::from_um(150),
        },
        // Block P_270's 0°, 90°, 180° -> forces 270° (3*FRAC_PI_2)!
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(10.8, 21.8),
            end: Point::mm(10.8, 22.8),
            width: Nm::from_um(200),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(9.2, 22.8),
            end: Point::mm(10.8, 22.8),
            width: Nm::from_um(200),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(9.2, 21.8),
            end: Point::mm(9.2, 22.8),
            width: Nm::from_um(200),
        },
        // Block P_135's 0°, 90°, 180°, 270°, 45° -> forces 135° (3*FRAC_PI_4)!
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(20.8, 21.2),
            end: Point::mm(20.8, 22.8),
            width: Nm::from_um(200),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(19.8, 22.8),
            end: Point::mm(20.8, 22.8),
            width: Nm::from_um(200),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(19.2, 21.2),
            end: Point::mm(19.2, 22.1),
            width: Nm::from_um(200),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(19.2, 21.2),
            end: Point::mm(20.8, 21.2),
            width: Nm::from_um(200),
        },
        // Block P_225's 0°, 90°, 180°, 270°, 45°, 135° -> forces 225° (5*FRAC_PI_4)!
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(30.8, 21.2),
            end: Point::mm(30.8, 22.8),
            width: Nm::from_um(200),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(29.2, 22.8),
            end: Point::mm(30.8, 22.8),
            width: Nm::from_um(200),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(29.2, 21.9),
            end: Point::mm(29.2, 22.8),
            width: Nm::from_um(200),
        },
        Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(29.9, 21.2),
            end: Point::mm(30.8, 21.2),
            width: Nm::from_um(200),
        },
    ];

    let added = recover_starved_thermal_tie_stubs(
        &board,
        &ctx,
        &PourPipelineConfig::default(),
        &pour,
        &mut tracks,
        &[],
    );
    assert_eq!(
        added,
        7,
        "all 7 precision test pads must emit a tie stub; gnd tracks={:?}",
        tracks.iter().filter(|t| t.net == gnd).collect::<Vec<_>>()
    );

    // P_ROT: must exit at 120° (dx < 0, dy > 0) with length = hy(300um) + gap(300um) + overlap(100um) = 700um!
    let t_rot = tracks
        .iter()
        .find(|t| t.net == gnd && t.start == Point::mm(10.0, 10.0))
        .expect("t_rot");
    assert!(
        t_rot.end.x.0 < t_rot.start.x.0 - 200_000 && t_rot.end.y.0 > t_rot.start.y.0 + 500_000,
        "P_ROT end={:?}",
        t_rot.end
    );
    assert!((t_rot.start.distance_nm(t_rot.end) - 700_000.0).abs() <= 2_000.0);

    // P_POLY: must exit at 45° with proj = 800_000*c45 + 500_000*c45 = 919_239 -> reach = 919_239 + 300_000 + 100_000 = 1_319_239!
    let t_poly = tracks
        .iter()
        .find(|t| t.net == gnd && t.start == Point::mm(20.0, 10.0))
        .expect("t_poly");
    assert!(
        (t_poly.start.distance_nm(t_poly.end) - 1_319_239.0).abs() <= 2_000.0,
        "P_POLY len={}",
        t_poly.start.distance_nm(t_poly.end)
    );

    // P_THT_OFF: must pick z_tht (thermal_gap=700um) -> reach = 300_000 + 700_000 + 100_000 = 1_100_000!
    let t_tht = tracks
        .iter()
        .find(|t| t.net == gnd && t.start == Point::mm(32.0, 10.0))
        .expect("t_tht");
    assert!(
        (t_tht.start.distance_nm(t_tht.end) - 1_100_000.0).abs() <= 2_000.0,
        "P_THT_OFF len={}",
        t_tht.start.distance_nm(t_tht.end)
    );

    // P_270 -> exact -Y (dx == 0 kills `898:17 3.0 * FRAC_PI_2 -> 3.0 + FRAC_PI_2`); P_135 -> (-X, +Y); P_225 -> (-X, -Y); P_FCLR -> +Y.
    let t_270 = tracks
        .iter()
        .find(|t| t.net == gnd && t.start == Point::mm(10.0, 22.0))
        .expect("t_270");
    assert!(
        t_270.end.y.0 < t_270.start.y.0 - 500_000
            && (t_270.end.x.0 - t_270.start.x.0).abs() < 10_000
    );
    let t_135 = tracks
        .iter()
        .find(|t| t.net == gnd && t.start == Point::mm(20.0, 22.0))
        .expect("t_135");
    assert!(t_135.end.x.0 < t_135.start.x.0 - 400_000 && t_135.end.y.0 > t_135.start.y.0 + 400_000);
    let t_225 = tracks
        .iter()
        .find(|t| t.net == gnd && t.start == Point::mm(30.0, 22.0))
        .expect("t_225");
    assert!(t_225.end.x.0 < t_225.start.x.0 - 400_000 && t_225.end.y.0 < t_225.start.y.0 - 400_000);
    let t_fclr = tracks
        .iter()
        .find(|t| t.net == gnd && t.start == Point::mm(45.0, 10.0))
        .expect("t_fclr");
    assert!(
        t_fclr.end.y.0 > t_fclr.start.y.0 + 500_000
            && (t_fclr.end.x.0 - t_fclr.start.x.0).abs() < 10_000,
        "P_FCLR end={:?}",
        t_fclr.end
    );

    // Zero-clearance foreign pour at distance 50um (< half_w = 100um) from +X stub centerline:
    // kills `962:33 (half_w + req).max(0.0) -> (half_w * req).max(0.0)` because `req == 0.0`!
    let mut board_zc = board.clone();
    board_zc.rules.clearance = Nm::ZERO;
    board_zc.rules.min_clearance = Some(Nm::ZERO);
    let ctx_zc = PourContext::new(&board_zc).expect("ctx_zc");
    let vcc_zc_e = pcb_core::FilledPolygon::new(
        Polygon::from_rect(Rect::new(
            Point::nm(45_500_000, 10_050_000),
            Point::nm(47_000_000, 11_500_000),
        )),
        Vec::new(),
    );
    let pour_zc = PourResult {
        zones: vec![
            pcb_core::FilledZone {
                net: gnd,
                layer: LayerId::TOP,
                kind: Default::default(),
                clearance: Some(Nm::ZERO),
                polygons: vec![pcb_core::FilledPolygon::new(
                    Polygon::from_rect(Rect::from_mm(40.0, 1.0, 59.0, 29.0)),
                    Vec::new(),
                )],
            },
            pcb_core::FilledZone {
                net: vcc,
                layer: LayerId::TOP,
                kind: Default::default(),
                clearance: Some(Nm::ZERO),
                polygons: vec![vcc_zc_e],
            },
        ],
        dead_copper: Vec::new(),
        starved_thermals: vec![crate::StarvedThermalPad {
            pad: p_fclr,
            layer: LayerId::TOP,
            net: gnd,
            resolved_spokes: 1,
            required_spokes: 2,
        }],
        isolated_thermal_islands: Vec::new(),
    };
    let mut tracks_zc = Vec::new();
    assert_eq!(
        recover_starved_thermal_tie_stubs(
            &board_zc,
            &ctx_zc,
            &PourPipelineConfig::default(),
            &pour_zc,
            &mut tracks_zc,
            &[]
        ),
        1
    );
    assert!(
        tracks_zc[0].end.y.0 > tracks_zc[0].start.y.0 + 500_000,
        "zero-clearance foreign pour within half_w must block +X and force +Y"
    );
}
