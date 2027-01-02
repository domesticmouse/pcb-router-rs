//! Property-based tests for `pcb-drc` verifying:
//! 1. Exact 1:1 `check_drc == brute_force_check_drc` parity (BVH + `NetIndex` vs. unindexed oracle)
//!    across compact randomized multi-net boards with tracks, through/blind/buried/microvia vias,
//!    SMD/THT/NPTH/rotated pads with optional local clearances, keepouts, copper graphics, simple
//!    rectangular filled copper zones, sparse/dense `NetId`s, and per-net rule overrides.
//! 2. Entity-order permutation invariance across pads, keepouts, copper graphics, tracks, vias,
//!    and filled zones.
//! 3. Exact rigid translation invariance across board and routing geometry.
//!
//! All tests use the `prop_drc_` prefix so they can be targeted or filtered selectively
//! (e.g. under `cargo-mutants`).

mod common;

use common::{brute_force_check_connectivity, brute_force_check_drc};
use pcb_core::{
    Board, CopperGraphic, CopperGraphicShape, DrillShape, FilledPolygon, FilledZone,
    FilledZoneKind, Keepout, KeepoutRestrictions, LayerId, LayerSet, Net, NetId, Nm, PadShape,
    Point, Polygon, Rect, RoutingSolution, Track, Via, ViaInPadPolicy, ViaKind,
};
use pcb_drc::{DrcViolation, Severity, ViaInPadReason, ViolationKind, check_drc};
use proptest::prelude::*;

const ROTATIONS_MDEG: [i32; 6] = [0, 30_000, 45_000, 90_000, 135_000, 270_000];
const SPARSE_NET_IDS: [NetId; 4] = [NetId(1), NetId(7), NetId(42), NetId(257)];
const DENSE_NET_IDS: [NetId; 4] = [NetId(1), NetId(2), NetId(3), NetId(4)];

fn pt_um(x_um: i64, y_um: i64) -> Point {
    Point::nm(x_um * 1_000, y_um * 1_000)
}

fn translate_point(p: Point, dx: i64, dy: i64) -> Point {
    Point::nm(p.x.0 + dx, p.y.0 + dy)
}

fn translate_rect(r: Rect, dx: i64, dy: i64) -> Rect {
    Rect::new(
        translate_point(r.min, dx, dy),
        translate_point(r.max, dx, dy),
    )
}

fn translate_polygon(poly: &Polygon, dx: i64, dy: i64) -> Polygon {
    Polygon::new(
        poly.vertices
            .iter()
            .map(|&p| translate_point(p, dx, dy))
            .collect(),
    )
}

fn translate_board_and_solution(
    board: &Board,
    sol: &RoutingSolution,
    dx: i64,
    dy: i64,
) -> (Board, RoutingSolution) {
    let mut tb = board.clone();
    tb.outline = translate_rect(tb.outline, dx, dy);
    tb.outline_polygon = tb
        .outline_polygon
        .as_ref()
        .map(|p| translate_polygon(p, dx, dy));
    for cutout in &mut tb.cutouts {
        *cutout = translate_polygon(cutout, dx, dy);
    }
    for pad in &mut tb.pads {
        pad.position = translate_point(pad.position, dx, dy);
    }
    for ko in &mut tb.keepouts {
        ko.rect = translate_rect(ko.rect, dx, dy);
        ko.polygon = ko.polygon.as_ref().map(|p| translate_polygon(p, dx, dy));
    }
    for cg in &mut tb.copper_graphics {
        match &mut cg.shape {
            CopperGraphicShape::Segment { start, end, .. } => {
                *start = translate_point(*start, dx, dy);
                *end = translate_point(*end, dx, dy);
            }
            CopperGraphicShape::Polygon(poly) => {
                *poly = translate_polygon(poly, dx, dy);
            }
        }
    }
    for zo in &mut tb.zones {
        zo.outline = translate_polygon(&zo.outline, dx, dy);
    }

    let mut ts = sol.clone();
    for track in &mut ts.tracks {
        track.start = translate_point(track.start, dx, dy);
        track.end = translate_point(track.end, dx, dy);
    }
    for via in &mut ts.vias {
        via.position = translate_point(via.position, dx, dy);
    }
    for fz in &mut ts.zones {
        for fp in &mut fz.polygons {
            fp.outer = translate_polygon(&fp.outer, dx, dy);
            for hole in &mut fp.holes {
                *hole = translate_polygon(hole, dx, dy);
            }
        }
    }

    (tb, ts)
}

#[derive(Copy, Clone, Debug)]
enum PadShapeKind {
    Circle,
    Rect,
    Oval,
    RoundRect,
}

#[derive(Copy, Clone, Debug)]
enum PadKind {
    Smd,
    ThtAll,
    ThtPartial,
    Npth,
}

#[derive(Copy, Clone, Debug)]
enum KeepoutLayerMode {
    All,
    Single,
    InnerPair,
}

#[derive(Copy, Clone, Debug)]
enum ViaSpanMode {
    Through,
    BlindTop,
    BuriedInner,
    BlindBottom,
    Microvia,
}

#[derive(Clone, Debug)]
struct PadSpec {
    x_um: i64,
    y_um: i64,
    shape_kind: PadShapeKind,
    w_um: i64,
    h_um: i64,
    rot_idx: usize,
    pad_kind: PadKind,
    layer_idx: usize,
    drill_oval: bool,
    drill_um: i64,
    net_slot: Option<usize>,
    local_clearance_um: Option<i64>,
}

#[derive(Clone, Debug)]
struct KeepoutSpec {
    x_um: i64,
    y_um: i64,
    w_um: i64,
    h_um: i64,
    layer_mode: KeepoutLayerMode,
    layer_idx: usize,
    tracks: bool,
    vias: bool,
    copper_pours: bool,
}

#[derive(Clone, Debug)]
struct CopperGraphicSpec {
    layer_idx: usize,
    is_poly: bool,
    x1_um: i64,
    y1_um: i64,
    x2_um: i64,
    y2_um: i64,
    width_um: i64,
}

#[derive(Clone, Debug)]
struct TrackSpec {
    net_slot: usize,
    layer_idx: usize,
    x1_um: i64,
    y1_um: i64,
    x2_um: i64,
    y2_um: i64,
    width_um: i64,
}

#[derive(Clone, Debug)]
struct ViaSpec {
    net_slot: usize,
    x_um: i64,
    y_um: i64,
    span_mode: ViaSpanMode,
    diam_um: i64,
    drill_um: i64,
}

#[derive(Clone, Debug)]
struct ZoneSpec {
    net_slot: usize,
    layer_idx: usize,
    x_um: i64,
    y_um: i64,
    w_um: i64,
    h_um: i64,
    is_teardrop: bool,
    clearance_um: Option<i64>,
}

#[derive(Clone, Debug)]
struct BoardCaseSpec {
    four_layer: bool,
    sparse_net_ids: bool,
    num_nets: usize,
    allow_blind_buried_vias: bool,
    allow_microvias: bool,
    via_in_pad: ViaInPadPolicy,
    min_hole_clearance_um: i64,
    min_hole_to_hole_um: i64,
    net_clearance_overrides: Vec<Option<i64>>,
    net_width_overrides: Vec<Option<i64>>,
    pads: Vec<PadSpec>,
    keepouts: Vec<KeepoutSpec>,
    copper_graphics: Vec<CopperGraphicSpec>,
    tracks: Vec<TrackSpec>,
    vias: Vec<ViaSpec>,
    zones: Vec<ZoneSpec>,
}

fn arb_via_in_pad_policy() -> impl Strategy<Value = ViaInPadPolicy> {
    prop_oneof![
        Just(ViaInPadPolicy::Disallow),
        Just(ViaInPadPolicy::ThermalPadsOnly),
        Just(ViaInPadPolicy::AllowFilledAndCapped),
        Just(ViaInPadPolicy::AllowAll),
    ]
}

fn arb_pad_shape_kind() -> impl Strategy<Value = PadShapeKind> {
    prop_oneof![
        Just(PadShapeKind::Circle),
        Just(PadShapeKind::Rect),
        Just(PadShapeKind::Oval),
        Just(PadShapeKind::RoundRect),
    ]
}

fn arb_pad_kind() -> impl Strategy<Value = PadKind> {
    prop_oneof![
        Just(PadKind::Smd),
        Just(PadKind::ThtAll),
        Just(PadKind::ThtPartial),
        Just(PadKind::Npth),
    ]
}

fn arb_keepout_layer_mode() -> impl Strategy<Value = KeepoutLayerMode> {
    prop_oneof![
        Just(KeepoutLayerMode::All),
        Just(KeepoutLayerMode::Single),
        Just(KeepoutLayerMode::InnerPair),
    ]
}

fn arb_via_span_mode() -> impl Strategy<Value = ViaSpanMode> {
    prop_oneof![
        Just(ViaSpanMode::Through),
        Just(ViaSpanMode::BlindTop),
        Just(ViaSpanMode::BuriedInner),
        Just(ViaSpanMode::BlindBottom),
        Just(ViaSpanMode::Microvia),
    ]
}

fn arb_pad_spec() -> impl Strategy<Value = PadSpec> {
    (
        1_000i64..=19_000,
        1_000i64..=19_000,
        arb_pad_shape_kind(),
        500i64..=1_400,
        500i64..=1_400,
        0usize..ROTATIONS_MDEG.len(),
        arb_pad_kind(),
        0usize..4,
        any::<bool>(),
        300i64..=700,
        prop::option::of(0usize..4),
        prop::option::of(150i64..=600),
    )
        .prop_map(
            |(
                x_um,
                y_um,
                shape_kind,
                w_um,
                h_um,
                rot_idx,
                pad_kind,
                layer_idx,
                drill_oval,
                drill_um,
                net_slot,
                local_clearance_um,
            )| PadSpec {
                x_um,
                y_um,
                shape_kind,
                w_um,
                h_um,
                rot_idx,
                pad_kind,
                layer_idx,
                drill_oval,
                drill_um,
                net_slot,
                local_clearance_um,
            },
        )
}

fn arb_keepout_spec() -> impl Strategy<Value = KeepoutSpec> {
    (
        1_000i64..=16_000,
        1_000i64..=16_000,
        1_000i64..=3_500,
        1_000i64..=3_500,
        arb_keepout_layer_mode(),
        0usize..4,
        any::<bool>(),
        any::<bool>(),
        any::<bool>(),
    )
        .prop_map(
            |(x_um, y_um, w_um, h_um, layer_mode, layer_idx, tracks, vias, copper_pours)| {
                KeepoutSpec {
                    x_um,
                    y_um,
                    w_um,
                    h_um,
                    layer_mode,
                    layer_idx,
                    tracks,
                    vias,
                    copper_pours,
                }
            },
        )
}

fn arb_copper_graphic_spec() -> impl Strategy<Value = CopperGraphicSpec> {
    (
        0usize..4,
        any::<bool>(),
        1_000i64..=18_000,
        1_000i64..=18_000,
        1_000i64..=18_000,
        1_000i64..=18_000,
        100i64..=500,
    )
        .prop_map(
            |(layer_idx, is_poly, x1_um, y1_um, x2_um, y2_um, width_um)| CopperGraphicSpec {
                layer_idx,
                is_poly,
                x1_um,
                y1_um,
                x2_um,
                y2_um,
                width_um,
            },
        )
}

fn arb_track_spec() -> impl Strategy<Value = TrackSpec> {
    (
        0usize..4,
        0usize..4,
        200i64..=19_800,
        200i64..=19_800,
        200i64..=19_800,
        200i64..=19_800,
        120i64..=400,
    )
        .prop_map(
            |(net_slot, layer_idx, x1_um, y1_um, x2_um, y2_um, width_um)| TrackSpec {
                net_slot,
                layer_idx,
                x1_um,
                y1_um,
                x2_um,
                y2_um,
                width_um,
            },
        )
}

fn arb_via_spec() -> impl Strategy<Value = ViaSpec> {
    (
        0usize..4,
        200i64..=19_800,
        200i64..=19_800,
        arb_via_span_mode(),
        100i64..=350,
        50i64..=250,
    )
        .prop_map(
            |(net_slot, x_um, y_um, span_mode, drill_um, annular_um)| ViaSpec {
                net_slot,
                x_um,
                y_um,
                span_mode,
                diam_um: drill_um + 2 * annular_um,
                drill_um,
            },
        )
}

fn arb_zone_spec() -> impl Strategy<Value = ZoneSpec> {
    (
        0usize..4,
        0usize..4,
        500i64..=15_000,
        500i64..=15_000,
        1_500i64..=4_500,
        1_500i64..=4_500,
        any::<bool>(),
        prop::option::of(150i64..=500),
    )
        .prop_map(
            |(net_slot, layer_idx, x_um, y_um, w_um, h_um, is_teardrop, clearance_um)| ZoneSpec {
                net_slot,
                layer_idx,
                x_um,
                y_um,
                w_um,
                h_um,
                is_teardrop,
                clearance_um,
            },
        )
}

fn arb_board_case() -> impl Strategy<Value = BoardCaseSpec> {
    let config = (
        any::<bool>(),
        any::<bool>(),
        2usize..=4,
        any::<bool>(),
        any::<bool>(),
        arb_via_in_pad_policy(),
        prop_oneof![Just(0i64), Just(250i64), Just(400i64)],
        prop_oneof![Just(0i64), Just(250i64), Just(400i64)],
        prop::collection::vec(prop::option::of(150i64..=650), 4),
        prop::collection::vec(prop::option::of(180i64..=450), 4),
    );
    let entities = (
        prop::collection::vec(arb_pad_spec(), 2..=8),
        prop::collection::vec(arb_keepout_spec(), 0..=3),
        prop::collection::vec(arb_copper_graphic_spec(), 0..=3),
        prop::collection::vec(arb_track_spec(), 0..=8),
        prop::collection::vec(arb_via_spec(), 0..=5),
        prop::collection::vec(arb_zone_spec(), 0..=3),
    );
    (config, entities).prop_map(
        |(
            (
                four_layer,
                sparse_net_ids,
                num_nets,
                allow_blind_buried_vias,
                allow_microvias,
                via_in_pad,
                min_hole_clearance_um,
                min_hole_to_hole_um,
                net_clearance_overrides,
                net_width_overrides,
            ),
            (pads, keepouts, copper_graphics, tracks, vias, zones),
        )| BoardCaseSpec {
            four_layer,
            sparse_net_ids,
            num_nets,
            allow_blind_buried_vias,
            allow_microvias,
            via_in_pad,
            min_hole_clearance_um,
            min_hole_to_hole_um,
            net_clearance_overrides,
            net_width_overrides,
            pads,
            keepouts,
            copper_graphics,
            tracks,
            vias,
            zones,
        },
    )
}

fn build_board_and_solution(spec: &BoardCaseSpec) -> (Board, RoutingSolution) {
    let layer_count = if spec.four_layer { 4 } else { 2 };
    let mut builder =
        Board::builder("prop_drc", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(layer_count);

    let net_table = if spec.sparse_net_ids {
        &SPARSE_NET_IDS[..spec.num_nets]
    } else {
        &DENSE_NET_IDS[..spec.num_nets]
    };
    let valid_layers: Vec<LayerId> = (0..layer_count).map(LayerId).collect();
    let pick_layer = |idx: usize| valid_layers[idx % valid_layers.len()];
    let pick_net = |slot: usize| net_table[slot % net_table.len()];

    for (pi, ps) in spec.pads.iter().enumerate() {
        let shape = match ps.shape_kind {
            PadShapeKind::Circle => PadShape::Circle {
                diameter: Nm::from_um(ps.w_um),
            },
            PadShapeKind::Rect => PadShape::Rect {
                width: Nm::from_um(ps.w_um),
                height: Nm::from_um(ps.h_um),
            },
            PadShapeKind::Oval => PadShape::Oval {
                width: Nm::from_um(ps.w_um),
                height: Nm::from_um(ps.h_um),
            },
            PadShapeKind::RoundRect => {
                let min_dim = ps.w_um.min(ps.h_um);
                PadShape::RoundRect {
                    width: Nm::from_um(ps.w_um),
                    height: Nm::from_um(ps.h_um),
                    corner_radius: Nm::from_um((min_dim / 4).max(50)),
                }
            }
        };

        let drill_shape = if ps.drill_oval {
            DrillShape::Oval {
                width: Nm::from_um(ps.drill_um),
                height: Nm::from_um((ps.drill_um + 150).min(850)),
            }
        } else {
            DrillShape::Circle(Nm::from_um(ps.drill_um))
        };

        let (layers, net, drill) = match ps.pad_kind {
            PadKind::Smd => (
                LayerSet::Single(pick_layer(ps.layer_idx)),
                ps.net_slot.map(pick_net),
                None,
            ),
            PadKind::ThtAll => (LayerSet::All, ps.net_slot.map(pick_net), Some(drill_shape)),
            PadKind::ThtPartial => {
                let partial = if layer_count == 4 {
                    LayerSet::Some(vec![LayerId(0), LayerId(3)])
                } else {
                    LayerSet::Single(LayerId(0))
                };
                (partial, ps.net_slot.map(pick_net), Some(drill_shape))
            }
            PadKind::Npth => {
                // NPTH mechanical mounting hole (no copper layers, no net, drilled barrel only).
                (LayerSet::Some(vec![]), None, Some(drill_shape))
            }
        };

        builder.add_pad(
            format!("P{pi}"),
            pt_um(ps.x_um, ps.y_um),
            shape,
            ROTATIONS_MDEG[ps.rot_idx],
            layers,
            net,
            drill,
        );
    }

    let mut board = builder.build();
    for (pad, ps) in board.pads.iter_mut().zip(&spec.pads) {
        pad.clearance = ps.local_clearance_um.map(Nm::from_um);
    }

    board.nets = net_table
        .iter()
        .enumerate()
        .map(|(i, &id)| {
            let mut net = Net::new(id, format!("N{i}"));
            net.clearance = spec.net_clearance_overrides[i].map(Nm::from_um);
            net.trace_width = spec.net_width_overrides[i].map(Nm::from_um);
            net.min_trace_width = spec.net_width_overrides[i].map(|w| Nm::from_um(w.min(250)));
            net
        })
        .collect();

    board.rules.allow_blind_buried_vias = spec.allow_blind_buried_vias;
    board.rules.allow_microvias = spec.allow_microvias;
    board.rules.via_in_pad = spec.via_in_pad;
    board.rules.min_hole_clearance = if spec.min_hole_clearance_um > 0 {
        Some(Nm::from_um(spec.min_hole_clearance_um))
    } else {
        None
    };
    board.rules.min_hole_to_hole = if spec.min_hole_to_hole_um > 0 {
        Some(Nm::from_um(spec.min_hole_to_hole_um))
    } else {
        None
    };

    for (ki, ks) in spec.keepouts.iter().enumerate() {
        let layers = match ks.layer_mode {
            KeepoutLayerMode::All => LayerSet::All,
            KeepoutLayerMode::Single => LayerSet::Single(pick_layer(ks.layer_idx)),
            KeepoutLayerMode::InnerPair => {
                if layer_count == 4 {
                    LayerSet::Some(vec![LayerId(1), LayerId(2)])
                } else {
                    LayerSet::Single(LayerId(1))
                }
            }
        };
        let rect = Rect::new(
            pt_um(ks.x_um, ks.y_um),
            pt_um(ks.x_um + ks.w_um, ks.y_um + ks.h_um),
        );
        board.keepouts.push(Keepout {
            name: format!("KO{ki}"),
            rect,
            polygon: None,
            layers,
            restrictions: KeepoutRestrictions {
                tracks: ks.tracks,
                vias: ks.vias,
                copper_pours: ks.copper_pours,
            },
        });
    }

    for cg in &spec.copper_graphics {
        let layer = pick_layer(cg.layer_idx);
        let p1 = pt_um(cg.x1_um, cg.y1_um);
        let p2 = pt_um(cg.x2_um, cg.y2_um);
        if cg.is_poly {
            let x_lo = cg.x1_um.min(cg.x2_um);
            let y_lo = cg.y1_um.min(cg.y2_um);
            let x_hi = x_lo + (cg.x1_um - cg.x2_um).abs().clamp(400, 2_500);
            let y_hi = y_lo + (cg.y1_um - cg.y2_um).abs().clamp(400, 2_500);
            let rect = Rect::new(pt_um(x_lo, y_lo), pt_um(x_hi, y_hi));
            board
                .copper_graphics
                .push(CopperGraphic::polygon(layer, Polygon::from_rect(rect)));
        } else {
            board.copper_graphics.push(CopperGraphic::segment(
                layer,
                p1,
                p2,
                Nm::from_um(cg.width_um),
            ));
        }
    }

    let tracks: Vec<Track> = spec
        .tracks
        .iter()
        .map(|ts| Track {
            net: pick_net(ts.net_slot),
            layer: pick_layer(ts.layer_idx),
            start: pt_um(ts.x1_um, ts.y1_um),
            end: pt_um(ts.x2_um, ts.y2_um),
            width: Nm::from_um(ts.width_um),
        })
        .collect();

    let vias: Vec<Via> = spec
        .vias
        .iter()
        .map(|vs| {
            let top = valid_layers[0];
            let bot = *valid_layers.last().unwrap();
            let (start_layer, end_layer, kind) = match vs.span_mode {
                ViaSpanMode::Through => (top, bot, ViaKind::Standard),
                ViaSpanMode::BlindTop => (top, valid_layers[1], ViaKind::Standard),
                ViaSpanMode::BuriedInner => {
                    if layer_count == 4 {
                        (LayerId(1), LayerId(2), ViaKind::Standard)
                    } else {
                        (top, bot, ViaKind::Standard)
                    }
                }
                ViaSpanMode::BlindBottom => {
                    if layer_count == 4 {
                        (LayerId(2), bot, ViaKind::Standard)
                    } else {
                        (top, bot, ViaKind::Standard)
                    }
                }
                ViaSpanMode::Microvia => {
                    // Microvia spanning adjacent layers (or occasionally non-adjacent on 4-layer)
                    if layer_count == 4 && vs.x_um % 3 == 0 {
                        (LayerId(0), LayerId(2), ViaKind::Micro)
                    } else {
                        (top, valid_layers[1], ViaKind::Micro)
                    }
                }
            };
            let mut via = Via::standard(
                pick_net(vs.net_slot),
                pt_um(vs.x_um, vs.y_um),
                Nm::from_um(vs.diam_um),
                Nm::from_um(vs.drill_um),
                start_layer,
                end_layer,
            );
            via.kind = kind;
            via
        })
        .collect();

    let zones: Vec<FilledZone> = spec
        .zones
        .iter()
        .map(|zs| {
            let rect = Rect::new(
                pt_um(zs.x_um, zs.y_um),
                pt_um(zs.x_um + zs.w_um, zs.y_um + zs.h_um),
            );
            FilledZone {
                net: pick_net(zs.net_slot),
                layer: pick_layer(zs.layer_idx),
                kind: if zs.is_teardrop {
                    FilledZoneKind::Teardrop
                } else {
                    FilledZoneKind::Pour
                },
                clearance: zs.clearance_um.map(Nm::from_um),
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(rect))],
            }
        })
        .collect();

    (
        board,
        RoutingSolution {
            tracks,
            vias,
            zones,
        },
    )
}

/// Strip positional slice indices (`track#3(N1)` -> `track(N1)`, `via#2(N1)` -> `via(N1)`,
/// `zone#1[0](N1)` -> `zone(N1)`, `copper_graphic#4` -> `copper_graphic`) so violations can be
/// compared as a multiset across entity-order permutations.
fn normalize_item_label(label: &str) -> String {
    for prefix in ["track", "via", "zone"] {
        if let Some(rest) = label.strip_prefix(prefix)
            && let Some(after_hash) = rest.strip_prefix('#')
            && let Some(paren) = after_hash.find('(')
        {
            return format!("{prefix}{}", &after_hash[paren..]);
        }
    }
    if label.starts_with("copper_graphic#") {
        return "copper_graphic".to_string();
    }
    label.to_string()
}

fn sorted_pair(a: &str, b: &str) -> (String, String) {
    let na = normalize_item_label(a);
    let nb = normalize_item_label(b);
    if na <= nb { (na, nb) } else { (nb, na) }
}

/// Order-independent canonical key for a [`DrcViolation`].
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum CanonicalViolation {
    Clearance {
        severity: u8,
        layer: u8,
        actual_nm: i64,
        required_nm: i64,
        items: (String, String),
    },
    Keepout {
        severity: u8,
        layer: u8,
        keepout: String,
        item: String,
    },
    BoardEdge {
        severity: u8,
        layer: u8,
        actual_nm: i64,
        required_nm: i64,
        item: String,
    },
    TrackWidthTooSmall {
        severity: u8,
        layer: u8,
        actual_nm: i64,
        required_nm: i64,
        item: String,
    },
    InvalidLayer {
        severity: u8,
        layer: u8,
        item: String,
    },
    ViaInPad {
        severity: u8,
        layer: u8,
        pad: String,
        via: String,
        reason: u8,
    },
    ViaGeometry {
        severity: u8,
        item: String,
        reason: String,
    },
    DrillOverlap {
        severity: u8,
        actual_nm: i64,
        required_nm: i64,
        items: (String, String),
    },
    HoleClearance {
        severity: u8,
        layer: u8,
        actual_nm: i64,
        required_nm: i64,
        items: (String, String),
    },
    HoleToHole {
        severity: u8,
        actual_nm: i64,
        required_nm: i64,
        items: (String, String),
    },
    UnconnectedNet {
        severity: u8,
        net: u32,
        net_name: String,
        missing_connections: usize,
    },
    DeadCopperIsland {
        severity: u8,
        net: u32,
        layer: u8,
        item: String,
        area_nm2: u128,
    },
    TrackDangling {
        severity: u8,
        layer: u8,
        net: u32,
        item: String,
    },
    ViaDangling {
        severity: u8,
        net: u32,
        item: String,
        connected_layers: usize,
    },
    LayerRoleViolation {
        severity: u8,
        layer: u8,
        net: u32,
        item: String,
    },
    StarvedThermal {
        severity: u8,
        layer: u8,
        net: u32,
        pad: String,
        resolved_spokes: u8,
        required_spokes: u8,
    },
    ReferencePlaneVoid {
        severity: u8,
        layer: u8,
        reference_layer: u8,
        net: u32,
        item: String,
    },
    ReferencePlaneSplitCrossing {
        severity: u8,
        layer: u8,
        reference_layer: u8,
        net: u32,
        plane_nets: (u32, u32),
        item: String,
    },
    CopperSliver {
        severity: u8,
        layer: u8,
        angle_mdeg: u32,
        chord_nm: i64,
    },
    DiffPairGapOutOfRange {
        severity: u8,
        pair_id: u32,
        layer: u8,
        actual_gap_nm: i64,
        min_nm: Option<i64>,
        max_nm: Option<i64>,
    },
    DiffPairUncoupledLength {
        severity: u8,
        pair_id: u32,
        actual_uncoupled_nm: i64,
        max_nm: i64,
    },
    LengthOutOfRange {
        severity: u8,
        net: u32,
        actual_length_nm: i64,
        min_nm: Option<i64>,
        max_nm: Option<i64>,
    },
    SkewOutOfRange {
        severity: u8,
        net: u32,
        ref_net: u32,
        actual_skew_nm: i64,
        min_nm: Option<i64>,
        max_nm: Option<i64>,
    },
}

fn canonicalize_violations(violations: &[DrcViolation]) -> Vec<CanonicalViolation> {
    let mut out: Vec<CanonicalViolation> = violations
        .iter()
        .map(|v| {
            let sev = match v.severity {
                Severity::Error => 0,
                Severity::Warning => 1,
            };
            match &v.kind {
                ViolationKind::Clearance {
                    actual_nm,
                    required_nm,
                    layer,
                    item_a,
                    item_b,
                } => CanonicalViolation::Clearance {
                    severity: sev,
                    layer: layer.0,
                    actual_nm: *actual_nm,
                    required_nm: *required_nm,
                    items: sorted_pair(item_a, item_b),
                },
                ViolationKind::Keepout {
                    layer,
                    keepout,
                    item,
                } => CanonicalViolation::Keepout {
                    severity: sev,
                    layer: layer.0,
                    keepout: keepout.clone(),
                    item: normalize_item_label(item),
                },
                ViolationKind::BoardEdge {
                    actual_nm,
                    required_nm,
                    layer,
                    item,
                } => CanonicalViolation::BoardEdge {
                    severity: sev,
                    layer: layer.0,
                    actual_nm: *actual_nm,
                    required_nm: *required_nm,
                    item: normalize_item_label(item),
                },
                ViolationKind::TrackWidthTooSmall {
                    actual_nm,
                    required_nm,
                    layer,
                    item,
                } => CanonicalViolation::TrackWidthTooSmall {
                    severity: sev,
                    layer: layer.0,
                    actual_nm: *actual_nm,
                    required_nm: *required_nm,
                    item: normalize_item_label(item),
                },
                ViolationKind::InvalidLayer { layer, item } => CanonicalViolation::InvalidLayer {
                    severity: sev,
                    layer: layer.0,
                    item: normalize_item_label(item),
                },
                ViolationKind::ViaInPad {
                    layer,
                    pad,
                    via,
                    reason,
                } => CanonicalViolation::ViaInPad {
                    severity: sev,
                    layer: layer.0,
                    pad: pad.clone(),
                    via: normalize_item_label(via),
                    reason: match reason {
                        ViaInPadReason::PolicyDisallowed => 0,
                        ViaInPadReason::SolderWickingRisk => 1,
                    },
                },
                ViolationKind::ViaGeometry { item, reason } => CanonicalViolation::ViaGeometry {
                    severity: sev,
                    item: normalize_item_label(item),
                    reason: reason.clone(),
                },
                ViolationKind::DrillOverlap {
                    item_a,
                    item_b,
                    actual_nm,
                    required_nm,
                } => CanonicalViolation::DrillOverlap {
                    severity: sev,
                    actual_nm: *actual_nm,
                    required_nm: *required_nm,
                    items: sorted_pair(item_a, item_b),
                },
                ViolationKind::HoleClearance {
                    actual_nm,
                    required_nm,
                    layer,
                    item_a,
                    item_b,
                } => CanonicalViolation::HoleClearance {
                    severity: sev,
                    layer: layer.0,
                    actual_nm: *actual_nm,
                    required_nm: *required_nm,
                    items: sorted_pair(item_a, item_b),
                },
                ViolationKind::HoleToHole {
                    actual_nm,
                    required_nm,
                    item_a,
                    item_b,
                } => CanonicalViolation::HoleToHole {
                    severity: sev,
                    actual_nm: *actual_nm,
                    required_nm: *required_nm,
                    items: sorted_pair(item_a, item_b),
                },
                ViolationKind::UnconnectedNet {
                    net,
                    net_name,
                    missing_connections,
                } => CanonicalViolation::UnconnectedNet {
                    severity: sev,
                    net: net.0,
                    net_name: net_name.clone(),
                    missing_connections: *missing_connections,
                },
                ViolationKind::DeadCopperIsland {
                    net,
                    layer,
                    item,
                    area_nm2,
                } => CanonicalViolation::DeadCopperIsland {
                    severity: sev,
                    net: net.0,
                    layer: layer.0,
                    item: normalize_item_label(item),
                    area_nm2: *area_nm2,
                },
                ViolationKind::TrackDangling { layer, net, item } => {
                    CanonicalViolation::TrackDangling {
                        severity: sev,
                        layer: layer.0,
                        net: net.0,
                        item: normalize_item_label(item),
                    }
                }
                ViolationKind::ViaDangling {
                    net,
                    item,
                    connected_layers,
                } => CanonicalViolation::ViaDangling {
                    severity: sev,
                    net: net.0,
                    item: normalize_item_label(item),
                    connected_layers: *connected_layers,
                },
                ViolationKind::LayerRoleViolation { layer, net, item } => {
                    CanonicalViolation::LayerRoleViolation {
                        severity: sev,
                        layer: layer.0,
                        net: net.0,
                        item: normalize_item_label(item),
                    }
                }
                ViolationKind::StarvedThermal {
                    layer,
                    net,
                    pad,
                    resolved_spokes,
                    required_spokes,
                } => CanonicalViolation::StarvedThermal {
                    severity: sev,
                    layer: layer.0,
                    net: net.0,
                    pad: pad.clone(),
                    resolved_spokes: *resolved_spokes,
                    required_spokes: *required_spokes,
                },
                ViolationKind::ReferencePlaneVoid {
                    layer,
                    reference_layer,
                    net,
                    item,
                } => CanonicalViolation::ReferencePlaneVoid {
                    severity: sev,
                    layer: layer.0,
                    reference_layer: reference_layer.0,
                    net: net.0,
                    item: normalize_item_label(item),
                },
                ViolationKind::ReferencePlaneSplitCrossing {
                    layer,
                    reference_layer,
                    net,
                    ref_net_a,
                    ref_net_b,
                    item,
                } => {
                    let lo = ref_net_a.0.min(ref_net_b.0);
                    let hi = ref_net_a.0.max(ref_net_b.0);
                    CanonicalViolation::ReferencePlaneSplitCrossing {
                        severity: sev,
                        layer: layer.0,
                        reference_layer: reference_layer.0,
                        net: net.0,
                        plane_nets: (lo, hi),
                        item: normalize_item_label(item),
                    }
                }
                ViolationKind::CopperSliver {
                    layer,
                    angle_mdeg,
                    chord_nm,
                } => CanonicalViolation::CopperSliver {
                    severity: sev,
                    layer: layer.0,
                    angle_mdeg: *angle_mdeg,
                    chord_nm: *chord_nm,
                },
                ViolationKind::DiffPairGapOutOfRange {
                    pair_id,
                    layer,
                    actual_gap_nm,
                    min_nm,
                    max_nm,
                    ..
                } => CanonicalViolation::DiffPairGapOutOfRange {
                    severity: sev,
                    pair_id: pair_id.0,
                    layer: layer.0,
                    actual_gap_nm: *actual_gap_nm,
                    min_nm: *min_nm,
                    max_nm: *max_nm,
                },
                ViolationKind::DiffPairUncoupledLength {
                    pair_id,
                    actual_uncoupled_nm,
                    max_nm,
                    ..
                } => CanonicalViolation::DiffPairUncoupledLength {
                    severity: sev,
                    pair_id: pair_id.0,
                    actual_uncoupled_nm: *actual_uncoupled_nm,
                    max_nm: *max_nm,
                },
                ViolationKind::LengthOutOfRange {
                    net,
                    actual_length_nm,
                    min_nm,
                    max_nm,
                    ..
                } => CanonicalViolation::LengthOutOfRange {
                    severity: sev,
                    net: net.0,
                    actual_length_nm: *actual_length_nm,
                    min_nm: *min_nm,
                    max_nm: *max_nm,
                },
                ViolationKind::SkewOutOfRange {
                    net,
                    ref_net,
                    actual_skew_nm,
                    min_nm,
                    max_nm,
                    ..
                } => CanonicalViolation::SkewOutOfRange {
                    severity: sev,
                    net: net.0,
                    ref_net: ref_net.0,
                    actual_skew_nm: *actual_skew_nm,
                    min_nm: *min_nm,
                    max_nm: *max_nm,
                },
            }
        })
        .collect();
    out.sort();
    out
}

/// Deterministic Fisher-Yates shuffle driven by a seed.
fn shuffle_with_seed<T>(slice: &mut [T], mut seed: u64) {
    if slice.len() < 2 {
        return;
    }
    for i in (1..slice.len()).rev() {
        seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let j = (seed as usize) % (i + 1);
        slice.swap(i, j);
    }
}

proptest! {
    #[test]
    fn prop_drc_check_matches_brute_force_oracle(spec in arb_board_case()) {
        let (board, sol) = build_board_and_solution(&spec);
        let mut actual = check_drc(&board, &sol);
        // `brute_force_check_drc` does not model advisory return-path diagnostics
        // (`ReferencePlaneVoid` / `ReferencePlaneSplitCrossing`); filter those out
        // when verifying 1:1 geometric, connectivity, and metrics parity.
        let before = actual.violations.len();
        actual.violations.retain(|v| {
            !matches!(
                v.kind,
                ViolationKind::ReferencePlaneVoid { .. }
                    | ViolationKind::ReferencePlaneSplitCrossing { .. }
            )
        });
        let removed = before - actual.violations.len();
        actual.metrics.drc_warnings = actual.metrics.drc_warnings.saturating_sub(removed);
        actual.metrics.reference_plane_voids = 0;
        actual.metrics.return_path_coverage_pct = None;
        actual.metrics.min_poured_net_stitching_vias = None;

        let expected = brute_force_check_drc(&board, &sol);
        prop_assert_eq!(actual, expected);

        let conn_actual = pcb_drc::connectivity::check_connectivity(&board, &sol);
        let (conn_expected, _) = brute_force_check_connectivity(&board, &sol);
        prop_assert_eq!(conn_actual.len(), conn_expected.len());
        for (got, exp) in conn_actual.iter().zip(&conn_expected) {
            prop_assert_eq!(got.net, exp.net);
            prop_assert_eq!(got.component_count, exp.component_count);
            prop_assert_eq!(&got.missing_links, &exp.missing_links);
        }
    }

    #[test]
    fn prop_drc_entity_order_permutation_invariance(
        spec in arb_board_case(),
        perm_seed in any::<u64>(),
    ) {
        let (board, sol) = build_board_and_solution(&spec);
        let baseline = check_drc(&board, &sol);

        let mut perm_board = board.clone();
        let mut perm_sol = sol.clone();
        shuffle_with_seed(&mut perm_board.nets, perm_seed ^ 0x0555);
        shuffle_with_seed(&mut perm_board.pads, perm_seed ^ 0x1111);
        shuffle_with_seed(&mut perm_board.keepouts, perm_seed ^ 0x2222);
        shuffle_with_seed(&mut perm_board.copper_graphics, perm_seed ^ 0x3333);
        shuffle_with_seed(&mut perm_sol.tracks, perm_seed ^ 0x4444);
        shuffle_with_seed(&mut perm_sol.vias, perm_seed ^ 0x5555);
        shuffle_with_seed(&mut perm_sol.zones, perm_seed ^ 0x6666);

        let permuted = check_drc(&perm_board, &perm_sol);

        prop_assert_eq!(baseline.is_clean(), permuted.is_clean());
        prop_assert_eq!(
            canonicalize_violations(&baseline.violations),
            canonicalize_violations(&permuted.violations)
        );
        prop_assert_eq!(baseline.metrics.track_count, permuted.metrics.track_count);
        prop_assert_eq!(baseline.metrics.via_count, permuted.metrics.via_count);
        prop_assert_eq!(baseline.metrics.signal_via_count, permuted.metrics.signal_via_count);
        prop_assert_eq!(
            baseline.metrics.stitching_via_count,
            permuted.metrics.stitching_via_count
        );
        prop_assert_eq!(baseline.metrics.zone_count, permuted.metrics.zone_count);
        prop_assert_eq!(
            baseline.metrics.dead_copper_islands,
            permuted.metrics.dead_copper_islands
        );
        prop_assert_eq!(baseline.metrics.drc_warnings, permuted.metrics.drc_warnings);
        prop_assert_eq!(baseline.metrics.routed_nets, permuted.metrics.routed_nets);
        prop_assert_eq!(baseline.metrics.total_nets, permuted.metrics.total_nets);
        prop_assert_eq!(
            baseline.metrics.under_target_track_count,
            permuted.metrics.under_target_track_count
        );
        prop_assert!(
            (baseline.metrics.total_wirelength_mm - permuted.metrics.total_wirelength_mm).abs()
                < 1e-9
        );
        prop_assert!(
            (baseline.metrics.signal_wirelength_mm - permuted.metrics.signal_wirelength_mm).abs()
                < 1e-9
        );
        prop_assert!(
            (baseline.metrics.poured_net_wirelength_mm - permuted.metrics.poured_net_wirelength_mm)
                .abs()
                < 1e-9
        );
    }

    #[test]
    fn prop_drc_rigid_translation_invariance(
        spec in arb_board_case(),
        dx_um in -500_000i64..=500_000,
        dy_um in -500_000i64..=500_000,
    ) {
        let (board, sol) = build_board_and_solution(&spec);
        let dx = dx_um * 1_000;
        let dy = dy_um * 1_000;
        let (t_board, t_sol) = translate_board_and_solution(&board, &sol, dx, dy);

        let base = check_drc(&board, &sol);
        let shifted = check_drc(&t_board, &t_sol);

        prop_assert_eq!(base.is_clean(), shifted.is_clean());
        prop_assert_eq!(base.metrics, shifted.metrics);
        prop_assert_eq!(base.violations.len(), shifted.violations.len());

        for (vb, vs) in base.violations.iter().zip(&shifted.violations) {
            prop_assert_eq!(vb.severity, vs.severity);
            prop_assert_eq!(&vb.kind, &vs.kind);
            prop_assert_eq!(&vb.message, &vs.message);
            let expected_loc = translate_point(vb.location, dx, dy);
            // Rotated oval closest-point projections round `f64` back to `i64` nm, which can
            // differ by at most 1 nm across a translation boundary.
            prop_assert!(
                (expected_loc.x.0 - vs.location.x.0).abs() <= 1
                    && (expected_loc.y.0 - vs.location.y.0).abs() <= 1,
                "translated location {:?} != shifted {:?} for {:?}",
                expected_loc,
                vs.location,
                vb.kind
            );
        }

        let expected_ratsnest: Vec<(NetId, Point, Point)> = base
            .ratsnest
            .iter()
            .map(|&(net, p1, p2)| (net, translate_point(p1, dx, dy), translate_point(p2, dx, dy)))
            .collect();
        prop_assert_eq!(expected_ratsnest, shifted.ratsnest);
    }
}
