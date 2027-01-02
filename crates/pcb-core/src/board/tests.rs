use super::*;
use crate::ids::PadId;

#[test]
fn builder_creates_valid_board() {
    let mut b = Board::builder("sample", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
    let n1 = b.add_net("SIG1");
    b.add_smd_circle_pad(
        "U1.1",
        Point::mm(2.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "U2.1",
        Point::mm(18.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n1),
    );
    let board = b.build();
    assert_eq!(board.layer_count(), 2);
    assert_eq!(board.pads_on_net(n1).count(), 2);
    assert!(board.validate().is_ok());
}

fn minimal_valid_board() -> Board {
    let mut b = Board::builder("valid", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
    let n1 = b.add_net("SIG1");
    b.add_smd_circle_pad(
        "U1.1",
        Point::mm(4.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n1),
    );
    b.build()
}

fn triangle(a: Point, b: Point, c: Point) -> Polygon {
    Polygon::new(vec![a, b, c])
}

#[test]
fn validation_catches_out_of_bounds_pad() {
    let mut b = Board::builder("bad", Rect::from_mm(0.0, 0.0, 10.0, 10.0));
    let n1 = b.add_net("SIG1");
    let pos = Point::mm(15.0, 5.0);
    b.add_smd_circle_pad("P1", pos, Nm::from_mm(1.0), LayerId::TOP, Some(n1));
    assert_eq!(
        b.build().validate(),
        Err(BoardValidationError::PadOutsideOutline {
            pad: "P1".into(),
            position: pos,
        })
    );
}

#[test]
fn validation_layer_invariants() {
    // Empty layers.
    let mut board = minimal_valid_board();
    board.layers.clear();
    assert_eq!(board.validate(), Err(BoardValidationError::EmptyLayers));

    // Exactly u8::MAX (255) unique sorted layers is valid.
    let mut board = minimal_valid_board();
    board.layers = (0..u8::MAX)
        .map(|i| Layer::new(LayerId(i), format!("L{i}")))
        .collect();
    assert_eq!(board.validate(), Ok(()));

    // More than u8::MAX (256) layers is rejected.
    let mut board = minimal_valid_board();
    board.layers = (0..=u8::MAX)
        .map(|i| Layer::new(LayerId(i), format!("L{i}")))
        .collect();
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::TooManyLayers { count: 256 })
    );

    // Adjacent duplicate LayerId.
    let mut board = minimal_valid_board();
    board.layers = vec![
        Layer::new(LayerId(0), "F.Cu"),
        Layer::new(LayerId(0), "Dup.Cu"),
    ];
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::DuplicateLayerId { layer: LayerId(0) })
    );

    // Non-adjacent duplicate LayerId (0, 2, 0).
    let mut board = minimal_valid_board();
    board.layers = vec![
        Layer::new(LayerId(0), "F.Cu"),
        Layer::new(LayerId(2), "In1.Cu"),
        Layer::new(LayerId(0), "Dup.Cu"),
    ];
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::DuplicateLayerId { layer: LayerId(0) })
    );

    // Unsorted LayerIds (1, 0).
    let mut board = minimal_valid_board();
    board.layers = vec![
        Layer::new(LayerId(1), "B.Cu"),
        Layer::new(LayerId(0), "F.Cu"),
    ];
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::UnsortedLayerIds {
            prev: LayerId(1),
            current: LayerId(0),
        })
    );

    // Unsorted LayerIds in middle (0, 3, 1).
    let mut board = minimal_valid_board();
    board.layers = vec![
        Layer::new(LayerId(0), "F.Cu"),
        Layer::new(LayerId(3), "B.Cu"),
        Layer::new(LayerId(1), "In1.Cu"),
    ];
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::UnsortedLayerIds {
            prev: LayerId(3),
            current: LayerId(1),
        })
    );
}

#[test]
fn validation_outline_polygon_and_cutout_invariants() {
    // Zero and inverted outline width/height.
    for (min, max) in [
        (Point::nm(0, 0), Point::nm(0, 10)),
        (Point::nm(0, 0), Point::nm(10, 0)),
        (Point::nm(10, 0), Point::nm(5, 10)),
        (Point::nm(0, 10), Point::nm(10, 5)),
    ] {
        let mut board = minimal_valid_board();
        board.pads.clear();
        board.outline = Rect { min, max };
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::InvalidOutline {
                width: board.outline.width(),
                height: board.outline.height(),
            })
        );
    }

    // Valid 3-vertex outline_polygon and 4-vertex cutout.
    let mut board = minimal_valid_board();
    board.outline_polygon = Some(triangle(
        Point::mm(0.0, 0.0),
        Point::mm(20.0, 0.0),
        Point::mm(0.0, 10.0),
    ));
    board
        .cutouts
        .push(Polygon::from_rect(Rect::from_mm(2.0, 2.0, 4.0, 4.0)));
    // Pad inside outline bbox (and outside triangle / inside cutout) is valid per ADR-0001.
    board.pads[0].position = Point::mm(19.0, 9.0);
    assert!(!board.contains_point(board.pads[0].position));
    assert_eq!(board.validate(), Ok(()));

    // outline_polygon with < 3 vertices.
    let mut board = minimal_valid_board();
    board.outline_polygon = Some(Polygon::new(vec![Point::mm(0.0, 0.0), Point::mm(5.0, 0.0)]));
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::DegeneratePolygon {
            subject: "outline_polygon".into(),
            vertex_count: 2,
        })
    );

    // outline_polygon with >= 3 collinear vertices at large coordinates (exact i128).
    let base: i64 = 1_000_000_000_000_000;
    let mut board = minimal_valid_board();
    board.pads.clear();
    board.outline = Rect::new(Point::nm(base, base), Point::nm(base + 100, base + 100));
    board.outline_polygon = Some(Polygon::new(vec![
        Point::nm(base, base),
        Point::nm(base + 3, base + 6),
        Point::nm(base + 7, base + 14),
    ]));
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::DegeneratePolygon {
            subject: "outline_polygon".into(),
            vertex_count: 3,
        })
    );

    // outline_polygon protruding outside board.outline.
    let mut board = minimal_valid_board();
    board.outline_polygon = Some(triangle(
        Point::mm(0.0, 0.0),
        Point::mm(21.0, 0.0),
        Point::mm(0.0, 10.0),
    ));
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::OutlineDoesNotEnclosePolygon)
    );

    // Degenerate cutout (< 3 vertices and collinear).
    let mut board = minimal_valid_board();
    board.cutouts.push(Polygon::new(vec![Point::mm(1.0, 1.0)]));
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::DegeneratePolygon {
            subject: "cutout[0]".into(),
            vertex_count: 1,
        })
    );

    let mut board = minimal_valid_board();
    board.cutouts.push(Polygon::new(vec![
        Point::mm(1.0, 1.0),
        Point::mm(3.0, 3.0),
        Point::mm(5.0, 5.0),
    ]));
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::DegeneratePolygon {
            subject: "cutout[0]".into(),
            vertex_count: 3,
        })
    );
}

#[test]
fn validation_design_rule_invariants() {
    // Zero clearance and zero edge_clearance are allowed.
    let mut board = minimal_valid_board();
    board.rules.clearance = Nm::ZERO;
    board.rules.edge_clearance = Nm::ZERO;
    assert_eq!(board.validate(), Ok(()));

    // trace_width <= 0.
    for bad in [Nm::ZERO, Nm(-1)] {
        let mut board = minimal_valid_board();
        board.rules.trace_width = bad;
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::InvalidDesignRule {
                field: "trace_width",
                value: bad,
            })
        );
    }

    // clearance < 0.
    let mut board = minimal_valid_board();
    board.rules.clearance = Nm(-1);
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::InvalidDesignRule {
            field: "clearance",
            value: Nm(-1),
        })
    );

    // via_diameter <= 0.
    for bad in [Nm::ZERO, Nm(-1)] {
        let mut board = minimal_valid_board();
        board.rules.via_diameter = bad;
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::InvalidDesignRule {
                field: "via_diameter",
                value: bad,
            })
        );
    }

    // via_drill <= 0.
    for bad in [Nm::ZERO, Nm(-1)] {
        let mut board = minimal_valid_board();
        board.rules.via_drill = bad;
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::InvalidDesignRule {
                field: "via_drill",
                value: bad,
            })
        );
    }

    // via_drill >= via_diameter (both equal and strictly greater).
    for drill in [board.rules.via_diameter, board.rules.via_diameter + Nm(1)] {
        let mut board = minimal_valid_board();
        board.rules.via_drill = drill;
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::ViaDrillNotSmallerThanDiameter {
                via_drill: drill,
                via_diameter: board.rules.via_diameter,
            })
        );
    }

    // edge_clearance < 0.
    let mut board = minimal_valid_board();
    board.rules.edge_clearance = Nm(-1);
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::InvalidDesignRule {
            field: "edge_clearance",
            value: Nm(-1),
        })
    );
}

#[test]
fn validation_net_invariants_and_neckdown_overrides() {
    // Neckdown overrides smaller than global defaults and zero clearance are allowed.
    let mut board = minimal_valid_board();
    board.nets[0].trace_width = Some(Nm::from_um(100));
    board.nets[0].clearance = Some(Nm::ZERO);
    assert_eq!(board.validate(), Ok(()));

    // Duplicate NetId.
    let mut board = minimal_valid_board();
    board.nets.push(Net::new(NetId(1), "DUP"));
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::DuplicateNetId { net: NetId(1) })
    );

    // Per-net trace_width <= 0.
    for bad in [Nm::ZERO, Nm(-1)] {
        let mut board = minimal_valid_board();
        board.nets[0].trace_width = Some(bad);
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::InvalidNetRule {
                net: NetId(1),
                net_name: "SIG1".into(),
                field: "trace_width",
                value: bad,
            })
        );
    }

    // Per-net clearance < 0.
    let mut board = minimal_valid_board();
    board.nets[0].clearance = Some(Nm(-1));
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::InvalidNetRule {
            net: NetId(1),
            net_name: "SIG1".into(),
            field: "clearance",
            value: Nm(-1),
        })
    );
}

#[test]
fn validation_pad_invariants_npth_and_shapes() {
    // Duplicate PadId.
    let mut board = minimal_valid_board();
    let dup = board.pads[0].clone();
    board.pads.push(dup);
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::DuplicatePadId { pad: PadId(1) })
    );

    // Unknown pad net.
    let mut board = minimal_valid_board();
    board.pads[0].net = Some(NetId(99));
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::UnknownPadNet {
            pad: "U1.1".into(),
            net: NetId(99),
        })
    );

    // Empty pad LayerSet::Some.
    let mut board = minimal_valid_board();
    board.pads[0].layers = LayerSet::Some(vec![]);
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::EmptyPadLayers { pad: "U1.1".into() })
    );

    // Unknown pad layer in Single and Some.
    for layers in [
        LayerSet::Single(LayerId(5)),
        LayerSet::Some(vec![LayerId::TOP, LayerId(5)]),
    ] {
        let mut board = minimal_valid_board();
        board.pads[0].layers = layers;
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::UnknownPadLayer {
                pad: "U1.1".into(),
                layer: LayerId(5),
            })
        );
    }

    // Valid LayerSet::Some and LayerSet::All.
    for layers in [
        LayerSet::Some(vec![LayerId::TOP, LayerId::BOTTOM]),
        LayerSet::All,
    ] {
        let mut board = minimal_valid_board();
        board.pads[0].layers = layers;
        assert_eq!(board.validate(), Ok(()));
    }

    // Invalid pad shapes across all PadShape variants (both zero and negative dimensions).
    let invalid_shapes = [
        PadShape::Circle { diameter: Nm::ZERO },
        PadShape::Circle { diameter: Nm(-1) },
        PadShape::Rect {
            width: Nm::ZERO,
            height: Nm(100),
        },
        PadShape::Rect {
            width: Nm(-1),
            height: Nm(100),
        },
        PadShape::Rect {
            width: Nm(100),
            height: Nm::ZERO,
        },
        PadShape::Rect {
            width: Nm(100),
            height: Nm(-1),
        },
        PadShape::Oval {
            width: Nm::ZERO,
            height: Nm(100),
        },
        PadShape::Oval {
            width: Nm(-1),
            height: Nm(100),
        },
        PadShape::Oval {
            width: Nm(100),
            height: Nm::ZERO,
        },
        PadShape::Oval {
            width: Nm(100),
            height: Nm(-1),
        },
        PadShape::RoundRect {
            width: Nm::ZERO,
            height: Nm(100),
            corner_radius: Nm::ZERO,
        },
        PadShape::RoundRect {
            width: Nm(-1),
            height: Nm(100),
            corner_radius: Nm::ZERO,
        },
        PadShape::RoundRect {
            width: Nm(100),
            height: Nm::ZERO,
            corner_radius: Nm::ZERO,
        },
        PadShape::RoundRect {
            width: Nm(100),
            height: Nm(-1),
            corner_radius: Nm::ZERO,
        },
        PadShape::RoundRect {
            width: Nm(1000),
            height: Nm(2000),
            corner_radius: Nm(-1),
        },
        // corner_radius > min(w, h) / 2 for both w < h and h < w (odd and even).
        PadShape::RoundRect {
            width: Nm(1001),
            height: Nm(2000),
            corner_radius: Nm(501),
        },
        PadShape::RoundRect {
            width: Nm(2000),
            height: Nm(1000),
            corner_radius: Nm(501),
        },
        PadShape::RoundRect {
            width: Nm(1000),
            height: Nm(2000),
            corner_radius: Nm(600),
        },
        PadShape::Polygons(vec![]),
        PadShape::Polygons(vec![Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(1.0, 0.0),
        ])]),
        PadShape::Polygons(vec![Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(1.0, 0.0),
            Point::mm(2.0, 0.0),
        ])]),
    ];
    for shape in invalid_shapes {
        let mut board = minimal_valid_board();
        board.pads[0].shape = shape.clone();
        assert!(
            matches!(
                board.validate(),
                Err(BoardValidationError::InvalidPadShape { ref pad, .. }) if pad == "U1.1"
            ),
            "expected InvalidPadShape for {shape:?}"
        );
    }

    // Valid RoundRect boundaries (corner_radius == 0, == min(w, h)/2 for odd/even, w<h and h<w)
    // and valid PadShape::Polygons.
    for shape in [
        PadShape::Rect {
            width: Nm(1000),
            height: Nm(2000),
        },
        PadShape::Oval {
            width: Nm(1000),
            height: Nm(2000),
        },
        PadShape::RoundRect {
            width: Nm(1000),
            height: Nm(2000),
            corner_radius: Nm::ZERO,
        },
        PadShape::RoundRect {
            width: Nm(1000),
            height: Nm(2000),
            corner_radius: Nm(200),
        },
        PadShape::RoundRect {
            width: Nm(1001),
            height: Nm(2000),
            corner_radius: Nm(500),
        },
        PadShape::RoundRect {
            width: Nm(2000),
            height: Nm(1000),
            corner_radius: Nm(500),
        },
        PadShape::Polygons(vec![Polygon::from_rect(Rect::from_mm(
            -0.5, -0.5, 0.5, 0.5,
        ))]),
    ] {
        let mut board = minimal_valid_board();
        board.pads[0].shape = shape.clone();
        assert_eq!(board.validate(), Ok(()), "expected Ok for {shape:?}");
    }

    // NPTH mounting hole (drill == diameter) is explicitly allowed.
    let mut board = minimal_valid_board();
    board.pads[0].net = None;
    board.pads[0].layers = LayerSet::All;
    board.pads[0].shape = PadShape::Circle {
        diameter: Nm::from_mm(3.2),
    };
    board.pads[0].drill = Some(DrillShape::Circle(Nm::from_mm(3.2)));
    assert_eq!(board.validate(), Ok(()));

    // NPTH oval slot is explicitly allowed.
    let mut slot_board = minimal_valid_board();
    slot_board.pads[0].net = None;
    slot_board.pads[0].layers = LayerSet::All;
    slot_board.pads[0].shape = PadShape::Oval {
        width: Nm::from_mm(1.5),
        height: Nm::from_mm(3.0),
    };
    slot_board.pads[0].drill = Some(DrillShape::Oval {
        width: Nm::from_mm(1.5),
        height: Nm::from_mm(3.0),
    });
    assert!(slot_board.pads[0].is_npth_oval_slot());
    assert_eq!(slot_board.validate(), Ok(()));

    // Non-positive pad drill is rejected (both Circle and Oval).
    for bad in [
        DrillShape::Circle(Nm::ZERO),
        DrillShape::Circle(Nm(-1)),
        DrillShape::Oval {
            width: Nm::ZERO,
            height: Nm::from_mm(1.0),
        },
        DrillShape::Oval {
            width: Nm::from_mm(1.0),
            height: Nm(-1),
        },
    ] {
        let mut board = minimal_valid_board();
        board.pads[0].drill = Some(bad);
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::InvalidPadDrill {
                pad: "U1.1".into(),
                drill: bad,
            })
        );
    }

    // Pad rotation bounds: [0, 360_000).
    for ok_rot in [0, 90_000, 359_999] {
        let mut board = minimal_valid_board();
        board.pads[0].rotation_mdeg = ok_rot;
        assert_eq!(board.validate(), Ok(()));
    }
    for bad_rot in [-1, 360_000] {
        let mut board = minimal_valid_board();
        board.pads[0].rotation_mdeg = bad_rot;
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::InvalidPadRotation {
                pad: "U1.1".into(),
                rotation_mdeg: bad_rot,
            })
        );
    }
}

#[test]
fn validation_keepout_invariants() {
    // Valid rectangular and polygonal keepouts (All, Single, Some).
    for layers in [
        LayerSet::All,
        LayerSet::Single(LayerId::TOP),
        LayerSet::Some(vec![LayerId::TOP, LayerId::BOTTOM]),
    ] {
        let mut board = minimal_valid_board();
        let poly = triangle(
            Point::mm(6.0, 2.0),
            Point::mm(10.0, 2.0),
            Point::mm(6.0, 6.0),
        );
        board.keepouts.push(Keepout {
            name: "KO1".into(),
            rect: poly.bbox().unwrap(),
            polygon: Some(poly),
            layers,
            restrictions: KeepoutRestrictions::ALL,
        });
        assert_eq!(board.validate(), Ok(()));
    }

    // Empty keepout LayerSet::Some.
    let mut board = minimal_valid_board();
    board.keepouts.push(Keepout {
        name: "KO_EMPTY".into(),
        rect: Rect::from_mm(6.0, 2.0, 10.0, 6.0),
        polygon: None,
        layers: LayerSet::Some(vec![]),
        restrictions: KeepoutRestrictions::ALL,
    });
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::EmptyKeepoutLayers {
            keepout: "KO_EMPTY".into(),
        })
    );

    // Empty keepout restrictions (all flags false).
    let mut board = minimal_valid_board();
    board.keepouts.push(Keepout {
        name: "KO_NO_FLAGS".into(),
        rect: Rect::from_mm(6.0, 2.0, 10.0, 6.0),
        polygon: None,
        layers: LayerSet::All,
        restrictions: KeepoutRestrictions {
            tracks: false,
            vias: false,
            copper_pours: false,
        },
    });
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::EmptyKeepoutRestrictions {
            keepout: "KO_NO_FLAGS".into(),
        })
    );

    // Unknown keepout layer (Single and Some).
    for layers in [
        LayerSet::Single(LayerId(9)),
        LayerSet::Some(vec![LayerId::TOP, LayerId(9)]),
    ] {
        let mut board = minimal_valid_board();
        board.keepouts.push(Keepout {
            name: "KO_UNK".into(),
            rect: Rect::from_mm(6.0, 2.0, 10.0, 6.0),
            polygon: None,
            layers,
            restrictions: KeepoutRestrictions::ALL,
        });
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::UnknownKeepoutLayer {
                keepout: "KO_UNK".into(),
                layer: LayerId(9),
            })
        );
    }

    // Non-positive keepout rect (zero and inverted width/height).
    for (min, max) in [
        (Point::nm(0, 0), Point::nm(0, 10)),
        (Point::nm(0, 0), Point::nm(10, 0)),
        (Point::nm(10, 0), Point::nm(5, 10)),
        (Point::nm(0, 10), Point::nm(10, 5)),
    ] {
        let mut board = minimal_valid_board();
        let rect = Rect { min, max };
        board.keepouts.push(Keepout {
            name: "KO_BAD_RECT".into(),
            rect,
            polygon: None,
            layers: LayerSet::All,
            restrictions: KeepoutRestrictions::ALL,
        });
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::InvalidKeepoutRect {
                keepout: "KO_BAD_RECT".into(),
                width: rect.width(),
                height: rect.height(),
            })
        );
    }

    // Degenerate keepout polygon.
    let mut board = minimal_valid_board();
    board.keepouts.push(Keepout {
        name: "KO_DEGEN".into(),
        rect: Rect::from_mm(6.0, 2.0, 10.0, 6.0),
        polygon: Some(Polygon::new(vec![
            Point::mm(6.0, 2.0),
            Point::mm(8.0, 4.0),
            Point::mm(10.0, 6.0),
        ])),
        layers: LayerSet::All,
        restrictions: KeepoutRestrictions::ALL,
    });
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::DegeneratePolygon {
            subject: "keepout 'KO_DEGEN'".into(),
            vertex_count: 3,
        })
    );

    // Keepout rect does not enclose polygon bbox.
    let mut board = minimal_valid_board();
    board.keepouts.push(Keepout {
        name: "KO_MISMATCH".into(),
        rect: Rect::from_mm(6.0, 2.0, 9.0, 6.0),
        polygon: Some(triangle(
            Point::mm(6.0, 2.0),
            Point::mm(10.0, 2.0),
            Point::mm(6.0, 6.0),
        )),
        layers: LayerSet::All,
        restrictions: KeepoutRestrictions::ALL,
    });
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::KeepoutRectDoesNotEnclosePolygon {
            keepout: "KO_MISMATCH".into(),
        })
    );
}

#[test]
fn validation_zone_invariants() {
    let valid_poly = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 9.0));

    // Valid zone with zero clearance is allowed.
    let mut board = minimal_valid_board();
    board.zones.push(ZoneOutline::new(
        NetId(1),
        LayerId::BOTTOM,
        valid_poly.clone(),
        Nm::ZERO,
    ));
    assert_eq!(board.validate(), Ok(()));

    // Unknown zone net.
    let mut board = minimal_valid_board();
    board.zones.push(ZoneOutline::new(
        NetId(42),
        LayerId::BOTTOM,
        valid_poly.clone(),
        Nm::from_um(200),
    ));
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::UnknownZoneNet {
            index: 0,
            net: NetId(42),
        })
    );

    // Unknown zone layer.
    let mut board = minimal_valid_board();
    board.zones.push(ZoneOutline::new(
        NetId(1),
        LayerId(7),
        valid_poly.clone(),
        Nm::from_um(200),
    ));
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::UnknownZoneLayer {
            index: 0,
            layer: LayerId(7),
        })
    );

    // Negative zone clearance.
    let mut board = minimal_valid_board();
    board.zones.push(ZoneOutline::new(
        NetId(1),
        LayerId::BOTTOM,
        valid_poly.clone(),
        Nm(-1),
    ));
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::InvalidZoneClearance {
            index: 0,
            clearance: Nm(-1),
        })
    );

    // Invalid min_thickness (<= 0), thermal_gap (< 0), thermal_bridge_width (<= 0).
    let mut board = minimal_valid_board();
    let mut bad_mt = ZoneOutline::new(
        NetId(1),
        LayerId::BOTTOM,
        valid_poly.clone(),
        Nm::from_um(200),
    );
    bad_mt.min_thickness = Nm::ZERO;
    board.zones.push(bad_mt);
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::InvalidZoneRule {
            index: 0,
            field: "min_thickness",
            value: Nm::ZERO,
        })
    );

    let mut board = minimal_valid_board();
    let mut bad_tg = ZoneOutline::new(
        NetId(1),
        LayerId::BOTTOM,
        valid_poly.clone(),
        Nm::from_um(200),
    );
    bad_tg.thermal_gap = Nm(-1);
    board.zones.push(bad_tg);
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::InvalidZoneRule {
            index: 0,
            field: "thermal_gap",
            value: Nm(-1),
        })
    );

    let mut board = minimal_valid_board();
    let mut bad_tbw = ZoneOutline::new(
        NetId(1),
        LayerId::BOTTOM,
        valid_poly.clone(),
        Nm::from_um(200),
    );
    bad_tbw.thermal_bridge_width = Nm::ZERO;
    board.zones.push(bad_tbw);
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::InvalidZoneRule {
            index: 0,
            field: "thermal_bridge_width",
            value: Nm::ZERO,
        })
    );

    // Zero thermal_gap is valid.
    let mut board = minimal_valid_board();
    let mut zero_tg = ZoneOutline::new(NetId(1), LayerId::BOTTOM, valid_poly, Nm::from_um(200));
    zero_tg.thermal_gap = Nm::ZERO;
    board.zones.push(zero_tg);
    assert_eq!(board.validate(), Ok(()));

    // Degenerate zone outline polygon.
    let mut board = minimal_valid_board();
    board.zones.push(ZoneOutline::new(
        NetId(1),
        LayerId::BOTTOM,
        Polygon::new(vec![Point::mm(1.0, 1.0), Point::mm(5.0, 1.0)]),
        Nm::from_um(200),
    ));
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::DegeneratePolygon {
            subject: "zone[0]".into(),
            vertex_count: 2,
        })
    );
}

#[test]
fn layer_role_and_zone_outline_kicad_defaults() {
    let sig = Layer::new(LayerId::TOP, "F.Cu");
    assert_eq!(sig.role, LayerRole::Signal);
    assert_eq!(LayerRole::default(), LayerRole::Signal);

    let pwr = Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power);
    assert_eq!(pwr.role, LayerRole::Power);

    let poly = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 9.0, 9.0));
    let zone = ZoneOutline::new(NetId(1), LayerId::BOTTOM, poly, Nm::from_um(200));
    assert_eq!(zone.priority, 0);
    assert_eq!(zone.pad_connection, PadConnection::Thermal);
    assert_eq!(zone.min_thickness, Nm::from_um(250));
    assert_eq!(zone.thermal_gap, Nm::from_um(500));
    assert_eq!(zone.thermal_bridge_width, Nm::from_um(500));
    assert_eq!(zone.island_removal, IslandRemoval::Always);
}

#[test]
fn validation_error_display_is_direct_and_unprefixed() {
    let variants = [
        BoardValidationError::EmptyLayers,
        BoardValidationError::TooManyLayers { count: 256 },
        BoardValidationError::DuplicateLayerId { layer: LayerId(0) },
        BoardValidationError::UnsortedLayerIds {
            prev: LayerId(1),
            current: LayerId(0),
        },
        BoardValidationError::InvalidOutline {
            width: Nm::ZERO,
            height: Nm::from_mm(10.0),
        },
        BoardValidationError::OutlineDoesNotEnclosePolygon,
        BoardValidationError::DegeneratePolygon {
            subject: "outline_polygon".into(),
            vertex_count: 2,
        },
        BoardValidationError::InvalidDesignRule {
            field: "trace_width",
            value: Nm::ZERO,
        },
        BoardValidationError::ViaDrillNotSmallerThanDiameter {
            via_drill: Nm::from_mm(0.6),
            via_diameter: Nm::from_mm(0.6),
        },
        BoardValidationError::DuplicateNetId { net: NetId(1) },
        BoardValidationError::InvalidNetRule {
            net: NetId(1),
            net_name: "SIG1".into(),
            field: "clearance",
            value: Nm(-1),
        },
        BoardValidationError::DuplicatePadId { pad: PadId(1) },
        BoardValidationError::UnknownPadNet {
            pad: "U1.1".into(),
            net: NetId(9),
        },
        BoardValidationError::EmptyPadLayers { pad: "U1.1".into() },
        BoardValidationError::UnknownPadLayer {
            pad: "U1.1".into(),
            layer: LayerId(5),
        },
        BoardValidationError::PadOutsideOutline {
            pad: "U1.1".into(),
            position: Point::mm(30.0, 5.0),
        },
        BoardValidationError::InvalidPadShape {
            pad: "U1.1".into(),
            reason: "circle diameter must be positive",
        },
        BoardValidationError::InvalidPadDrill {
            pad: "U1.1".into(),
            drill: DrillShape::Circle(Nm::ZERO),
        },
        BoardValidationError::InvalidPadRotation {
            pad: "U1.1".into(),
            rotation_mdeg: 360_000,
        },
        BoardValidationError::EmptyKeepoutLayers {
            keepout: "KO1".into(),
        },
        BoardValidationError::UnknownKeepoutLayer {
            keepout: "KO1".into(),
            layer: LayerId(5),
        },
        BoardValidationError::InvalidKeepoutRect {
            keepout: "KO1".into(),
            width: Nm::ZERO,
            height: Nm::from_mm(2.0),
        },
        BoardValidationError::KeepoutRectDoesNotEnclosePolygon {
            keepout: "KO1".into(),
        },
        BoardValidationError::UnknownZoneNet {
            index: 0,
            net: NetId(9),
        },
        BoardValidationError::UnknownZoneLayer {
            index: 0,
            layer: LayerId(5),
        },
        BoardValidationError::InvalidZoneClearance {
            index: 0,
            clearance: Nm(-1),
        },
    ];
    for err in variants {
        let msg = err.to_string();
        assert!(!msg.is_empty(), "empty Display for {err:?}");
        assert!(
            !msg.starts_with("invalid board:"),
            "Display should not include 'invalid board:' prefix: {msg}"
        );
    }
}

#[test]
fn board_net_lookup_handles_dense_zero_based_sparse_out_of_order_and_missing_ids() {
    // Dense 1-based (BoardBuilder default)
    let mut builder = Board::builder("dense", Rect::from_mm(0.0, 0.0, 10.0, 10.0));
    let n1 = builder.add_net("N1");
    let n2 = builder.add_net("N2");
    let n3 = builder.add_net("N3");
    let dense = builder.build();
    assert_eq!(dense.net(n1).map(|n| n.name.as_str()), Some("N1"));
    assert_eq!(dense.net(n2).map(|n| n.name.as_str()), Some("N2"));
    assert_eq!(dense.net(n3).map(|n| n.name.as_str()), Some("N3"));
    assert_eq!(dense.net(NetId(0)), None);
    assert_eq!(dense.net(NetId(4)), None);
    assert_eq!(dense.net(NetId(u32::MAX)), None);

    // 0-based NetIds
    let mut zero_based = minimal_valid_board();
    zero_based.nets = vec![Net::new(NetId(0), "ZERO"), Net::new(NetId(1), "ONE")];
    assert_eq!(
        zero_based.net(NetId(0)).map(|n| n.name.as_str()),
        Some("ZERO")
    );
    assert_eq!(
        zero_based.net(NetId(1)).map(|n| n.name.as_str()),
        Some("ONE")
    );
    assert_eq!(zero_based.net(NetId(2)), None);

    // Sparse NetIds
    let mut sparse = minimal_valid_board();
    sparse.nets = vec![
        Net::new(NetId(1), "FIRST"),
        Net::new(NetId(10), "TEN"),
        Net::new(NetId(1000), "THOUSAND"),
    ];
    assert_eq!(sparse.net(NetId(1)).map(|n| n.name.as_str()), Some("FIRST"));
    assert_eq!(sparse.net(NetId(10)).map(|n| n.name.as_str()), Some("TEN"));
    assert_eq!(
        sparse.net(NetId(1000)).map(|n| n.name.as_str()),
        Some("THOUSAND")
    );
    assert_eq!(sparse.net(NetId(2)), None);
    assert_eq!(sparse.net(NetId(500)), None);

    // Out-of-order NetIds (fast path index points to a different NetId, must fall back)
    let mut reordered = minimal_valid_board();
    reordered.nets = vec![
        Net::new(NetId(3), "THREE"),
        Net::new(NetId(1), "ONE"),
        Net::new(NetId(2), "TWO"),
    ];
    assert_eq!(
        reordered.net(NetId(1)).map(|n| n.name.as_str()),
        Some("ONE")
    );
    assert_eq!(
        reordered.net(NetId(2)).map(|n| n.name.as_str()),
        Some("TWO")
    );
    assert_eq!(
        reordered.net(NetId(3)).map(|n| n.name.as_str()),
        Some("THREE")
    );
    assert_eq!(reordered.net(NetId(4)), None);
}

#[test]
fn design_rules_default_disallows_blind_buried_vias() {
    let rules = DesignRules::default();
    assert!(!rules.allow_blind_buried_vias);
    assert_eq!(rules.via_in_pad, ViaInPadPolicy::ThermalPadsOnly);
    assert_eq!(
        rules.via_protection,
        ViaProtection {
            tented_front: true,
            tented_back: true,
            filled: false,
            capped: false,
        }
    );
}

#[test]
fn layer_set_and_pad_shape_geometry() {
    let layers = vec![
        Layer::new(LayerId(0), "F.Cu"),
        Layer::new(LayerId(1), "In1.Cu"),
        Layer::new(LayerId(2), "B.Cu"),
    ];
    assert!(LayerSet::Single(LayerId(1)).contains(LayerId(1)));
    assert!(!LayerSet::Single(LayerId(1)).contains(LayerId(0)));
    assert!(LayerSet::All.contains(LayerId(2)));
    assert!(LayerSet::Some(vec![LayerId(0), LayerId(2)]).contains(LayerId(2)));
    assert!(!LayerSet::Some(vec![LayerId(0), LayerId(2)]).contains(LayerId(1)));

    assert!(LayerSet::Single(LayerId(1)).intersects(&LayerSet::All, &layers));
    assert!(!LayerSet::Single(LayerId(0)).intersects(&LayerSet::Single(LayerId(2)), &layers));
    assert!(
        LayerSet::Some(vec![LayerId(1)])
            .intersects(&LayerSet::Some(vec![LayerId(1), LayerId(2)]), &layers)
    );

    let center = Point::mm(10.0, 20.0);
    let rect_shape = PadShape::Rect {
        width: Nm::from_mm(4.0),
        height: Nm::from_mm(2.0),
    };
    assert_eq!(
        rect_shape.bbox(center),
        Rect::from_mm(8.0, 19.0, 12.0, 21.0)
    );
    // 90 deg and 270 deg rotations swap width and height exactly.
    assert_eq!(
        rect_shape.rotated_bbox(center, 90_000),
        Rect::from_mm(9.0, 18.0, 11.0, 22.0)
    );
    assert_eq!(
        rect_shape.rotated_bbox(center, 270_000),
        Rect::from_mm(9.0, 18.0, 11.0, 22.0)
    );
    // 180 deg rotation preserves exact unrotated bbox without cos/sin rounding noise.
    assert_eq!(
        rect_shape.rotated_bbox(center, 180_000),
        rect_shape.bbox(center)
    );
    // 30 deg rotation: w*cos(30) + h*sin(30) = 4*0.8660254 + 2*0.5 = 4.4641016mm,
    // w*sin(30) + h*cos(30) = 4*0.5 + 2*0.8660254 = 3.7320508mm.
    let r30 = rect_shape.rotated_bbox(center, 30_000);
    assert!((r30.width().as_mm() - 4.464102).abs() < 1e-4);
    assert!((r30.height().as_mm() - 3.732051).abs() < 1e-4);
    // 360 deg wraps to unrotated bbox.
    assert_eq!(
        rect_shape.rotated_bbox(center, 360_000),
        rect_shape.bbox(center)
    );

    // Bounding radius: sqrt(2^2 + 1^2) = sqrt(5) mm for 4x2 rect; 1.5 mm for 3 mm circle.
    assert!((rect_shape.bounding_radius_nm() - (5.0_f64).sqrt() * 1_000_000.0).abs() < 1.0);
    let circle = PadShape::Circle {
        diameter: Nm::from_mm(3.0),
    };
    assert!((circle.bounding_radius_nm() - 1_500_000.0).abs() < 1.0);
}

#[test]
fn pad_accessors_and_board_builder_helpers() {
    let mut b = BoardBuilder::new("helpers", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).layers(4);
    let n1 = b.add_net("SIG");
    let n2 = b.add_net_with_rules("PWR", Some(Nm::from_mm(0.5)), Some(Nm::from_mm(0.35)));
    assert_eq!(n1, NetId(1));
    assert_eq!(n2, NetId(2));

    let p_smd = b.add_smd_rect_pad(
        "U1.1",
        Point::mm(2.0, 2.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        LayerId::TOP,
        Some(n1),
    );
    let p_tht = b.add_tht_pad(
        "J1.1",
        Point::mm(10.0, 5.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(n2),
    );
    let p_rot = b.add_pad(
        "U1.2",
        Point::mm(4.0, 2.0),
        PadShape::Rect {
            width: Nm::from_mm(2.0),
            height: Nm::from_mm(1.0),
        },
        45_000,
        LayerSet::Single(LayerId::TOP),
        Some(n1),
        None,
    );
    assert_eq!(p_smd, PadId(1));
    assert_eq!(p_tht, PadId(2));
    assert_eq!(p_rot, PadId(3));

    b.add_keepout("KO1", Rect::from_mm(6.0, 1.0, 8.0, 3.0), LayerSet::All);
    b.add_polygon_keepout(
        "KO_TRI",
        Polygon::new(vec![
            Point::mm(12.0, 1.0),
            Point::mm(15.0, 1.0),
            Point::mm(13.0, 4.0),
        ]),
        LayerSet::Single(LayerId::TOP),
    );
    b.add_zone(
        n2,
        LayerId::BOTTOM,
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 9.0)),
        Nm::from_mm(0.25),
    );
    b.add_cutout(Polygon::from_rect(Rect::from_mm(16.0, 6.0, 18.0, 8.0)));

    let board = b.build();
    assert_eq!(
        board
            .layers
            .iter()
            .map(|l| l.name.as_str())
            .collect::<Vec<_>>(),
        vec!["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"]
    );
    assert!(board.pads[0].is_smd());
    assert!(!board.pads[1].is_smd());
    assert!((board.pads[2].rotation_deg() - 45.0).abs() < 1e-9);
    assert!((board.pads[2].rotation_rad() - std::f64::consts::FRAC_PI_4).abs() < 1e-9);
    assert_eq!(board.pads[0].bbox(), Rect::from_mm(1.4, 1.7, 2.6, 2.3));
    assert_eq!(board.keepouts.len(), 2);
    assert!(board.keepouts[0].polygon.is_none());
    assert!(board.keepouts[1].polygon.is_some());
    assert_eq!(board.zones.len(), 1);
    assert_eq!(board.effective_trace_width(n1), board.rules.trace_width);
    assert_eq!(board.effective_trace_width(n2), Nm::from_mm(0.5));
    assert_eq!(
        board.effective_clearance(Some(n1), None),
        board.rules.clearance
    );
    assert_eq!(
        board.effective_clearance(Some(n1), Some(n2)),
        Nm::from_mm(0.35)
    );
    assert!(board.contains_point(Point::mm(5.0, 5.0)));
    assert!(!board.contains_point(Point::mm(17.0, 7.0))); // inside cutout
    assert!(!board.contains_point(Point::mm(25.0, 5.0))); // outside outline
}

#[test]
fn top_and_bottom_layer_follow_stackup_order() {
    let outline = Rect::from_mm(0.0, 0.0, 10.0, 10.0);

    let one = Board::builder("one", outline).layers(1).build();
    assert_eq!(one.top_layer(), Some(LayerId(0)));
    assert_eq!(one.bottom_layer(), Some(LayerId(0)));

    let two = Board::builder("two", outline).layers(2).build();
    assert_eq!(two.top_layer(), Some(LayerId::TOP));
    assert_eq!(two.bottom_layer(), Some(LayerId::BOTTOM));

    let four = Board::builder("four", outline).layers(4).build();
    assert_eq!(four.top_layer(), Some(LayerId(0)));
    assert_eq!(four.bottom_layer(), Some(LayerId(3)));

    let custom = Board::builder("custom", outline)
        .custom_layers(vec![
            Layer::new(LayerId(1), "F.Cu"),
            Layer::new(LayerId(4), "In1.Cu"),
            Layer::new(LayerId(7), "B.Cu"),
        ])
        .build();
    assert_eq!(custom.top_layer(), Some(LayerId(1)));
    assert_eq!(custom.bottom_layer(), Some(LayerId(7)));

    let empty = Board::builder("empty", outline).layers(0).build();
    assert_eq!(empty.top_layer(), None);
    assert_eq!(empty.bottom_layer(), None);
}

#[test]
fn keepout_restrictions_any_checks_each_flag_independently() {
    let none = KeepoutRestrictions {
        tracks: false,
        vias: false,
        copper_pours: false,
    };
    assert!(!none.any());
    assert!(
        KeepoutRestrictions {
            tracks: true,
            vias: false,
            copper_pours: false,
        }
        .any()
    );
    assert!(
        KeepoutRestrictions {
            tracks: false,
            vias: true,
            copper_pours: false,
        }
        .any()
    );
    assert!(
        KeepoutRestrictions {
            tracks: false,
            vias: false,
            copper_pours: true,
        }
        .any()
    );
    assert!(KeepoutRestrictions::ALL.any());
}

#[test]
fn drc_floor_helpers_and_three_tier_width_and_tighter_clearance() {
    let mut b = Board::builder("floors", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let n_default = b.add_net("DEFAULT_NET");
    let n_power = b.add_net_with_rules("PWR", Some(Nm::from_mm(0.5)), Some(Nm::from_mm(0.3)));
    let n_tight_a = b.add_net_with_rules("TIGHT_A", None, Some(Nm::from_mm(0.12)));
    let n_tight_b = b.add_net_with_rules("TIGHT_B", None, Some(Nm::from_mm(0.15)));
    let n_below_floor = b.add_net_with_rules("BELOW", None, Some(Nm::from_mm(0.05)));
    let mut board = b.build();

    // With floors unset (None), effective floors equal Routing Targets.
    assert_eq!(board.rules.effective_min_trace_width(), Nm::from_um(250));
    assert_eq!(board.rules.effective_min_clearance(), Nm::from_um(200));
    assert_eq!(board.rules.effective_min_via_diameter(), Nm::from_um(600));
    assert_eq!(board.rules.effective_min_via_drill(), Nm::from_um(300));
    assert_eq!(
        board.rules.effective_min_via_annular_ring(),
        Nm::from_um(150)
    );
    assert_eq!(board.effective_min_trace_width(n_default), Nm::from_um(250));
    assert_eq!(board.effective_min_trace_width(n_power), Nm::from_mm(0.5));
    assert_eq!(
        board.effective_min_trace_width(NetId(999)),
        Nm::from_um(250)
    );
    // Tighter netclass is clamped to global clearance when min_clearance is None.
    assert_eq!(
        board.effective_clearance(Some(n_tight_a), Some(n_tight_b)),
        Nm::from_um(200)
    );

    // Set explicit DRC Floors below Routing Targets.
    board.rules.min_trace_width = Some(Nm::from_mm(0.15));
    board.rules.min_clearance = Some(Nm::from_mm(0.10));
    board.rules.min_via_diameter = Some(Nm::from_mm(0.45));
    board.rules.min_via_drill = Some(Nm::from_mm(0.20));
    board.rules.min_via_annular_ring = Some(Nm::from_mm(0.10));
    assert!(board.validate().is_ok());

    // Tier 2: rules.min_trace_width applies when net.min_trace_width is None,
    // even when net.trace_width is wider (KiCad Opt target vs Min floor).
    assert_eq!(
        board.effective_min_trace_width(n_default),
        Nm::from_mm(0.15)
    );
    assert_eq!(board.effective_min_trace_width(n_power), Nm::from_mm(0.15));
    assert_eq!(board.effective_trace_width(n_power), Nm::from_mm(0.5));

    // Tier 1: net.min_trace_width overrides rules.min_trace_width.
    board.nets[1].min_trace_width = Some(Nm::from_mm(0.30));
    assert_eq!(board.effective_min_trace_width(n_power), Nm::from_mm(0.30));
    assert!(board.validate().is_ok());

    // Tighter named netclasses at or above rules.min_clearance are honored.
    assert_eq!(
        board.effective_clearance(Some(n_tight_a), Some(n_tight_b)),
        Nm::from_mm(0.15)
    );
    // Below min_clearance is clamped up to min_clearance.
    assert_eq!(
        board.effective_clearance(Some(n_below_floor), Some(n_below_floor)),
        Nm::from_mm(0.10)
    );
    // Against default/unconnected net, Default clearance (0.20mm) wins.
    assert_eq!(
        board.effective_clearance(Some(n_tight_a), Some(n_default)),
        Nm::from_um(200)
    );
    assert_eq!(
        board.effective_clearance(Some(n_tight_a), None),
        Nm::from_um(200)
    );
    // Wider named netclass wins over Default.
    assert_eq!(
        board.effective_clearance(Some(n_power), Some(n_tight_a)),
        Nm::from_mm(0.3)
    );
}

#[test]
fn validate_enforces_drc_floor_invariants_and_permits_kicad_zero_defaults() {
    let base = || Board::builder("valid", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).build();

    // KiCad 7-9 unconstrained 0.0 mm defaults and exact equality (min_* == target) are valid.
    let mut zero_floors = base();
    zero_floors.rules.min_trace_width = Some(Nm::ZERO);
    zero_floors.rules.min_clearance = Some(Nm::ZERO);
    zero_floors.rules.min_via_annular_ring = Some(Nm::ZERO);
    assert!(zero_floors.validate().is_ok());

    let mut eq_floors = base();
    eq_floors.rules.min_trace_width = Some(eq_floors.rules.trace_width);
    eq_floors.rules.min_clearance = Some(eq_floors.rules.clearance);
    eq_floors.rules.min_via_diameter = Some(eq_floors.rules.via_diameter);
    eq_floors.rules.min_via_drill = Some(eq_floors.rules.via_drill);
    eq_floors.rules.min_via_annular_ring = Some(Nm::from_um(150));
    assert!(eq_floors.validate().is_ok());

    // PadShape::max_extent covers all variants.
    assert_eq!(
        PadShape::Circle {
            diameter: Nm::from_mm(1.2)
        }
        .max_extent(),
        Nm::from_mm(1.2)
    );
    assert_eq!(
        PadShape::Rect {
            width: Nm::from_mm(0.8),
            height: Nm::from_mm(1.5)
        }
        .max_extent(),
        Nm::from_mm(1.5)
    );
    assert_eq!(
        PadShape::Oval {
            width: Nm::from_mm(2.0),
            height: Nm::from_mm(1.0)
        }
        .max_extent(),
        Nm::from_mm(2.0)
    );
    assert_eq!(
        PadShape::RoundRect {
            width: Nm::from_mm(1.4),
            height: Nm::from_mm(0.9),
            corner_radius: Nm::from_mm(0.2)
        }
        .max_extent(),
        Nm::from_mm(1.4)
    );

    // min_trace_width > trace_width or < 0 rejected.
    let mut bad = base();
    bad.rules.min_trace_width = Some(Nm::from_mm(0.30));
    assert_eq!(
        bad.validate(),
        Err(BoardValidationError::InvalidDesignRule {
            field: "min_trace_width",
            value: Nm::from_mm(0.30),
        })
    );
    bad.rules.min_trace_width = Some(Nm(-1));
    assert_eq!(
        bad.validate(),
        Err(BoardValidationError::InvalidDesignRule {
            field: "min_trace_width",
            value: Nm(-1),
        })
    );

    // min_clearance > clearance or < 0 rejected.
    let mut bad = base();
    bad.rules.min_clearance = Some(Nm::from_mm(0.25));
    assert_eq!(
        bad.validate(),
        Err(BoardValidationError::InvalidDesignRule {
            field: "min_clearance",
            value: Nm::from_mm(0.25),
        })
    );
    bad.rules.min_clearance = Some(Nm(-1));
    assert_eq!(
        bad.validate(),
        Err(BoardValidationError::InvalidDesignRule {
            field: "min_clearance",
            value: Nm(-1),
        })
    );

    // min_via_diameter <= 0 or > via_diameter rejected.
    let mut bad = base();
    bad.rules.min_via_diameter = Some(Nm::ZERO);
    assert_eq!(
        bad.validate(),
        Err(BoardValidationError::InvalidDesignRule {
            field: "min_via_diameter",
            value: Nm::ZERO,
        })
    );
    bad.rules.min_via_diameter = Some(Nm::from_mm(0.70));
    assert_eq!(
        bad.validate(),
        Err(BoardValidationError::InvalidDesignRule {
            field: "min_via_diameter",
            value: Nm::from_mm(0.70),
        })
    );

    // min_via_drill <= 0 or > via_drill rejected.
    let mut bad = base();
    bad.rules.min_via_drill = Some(Nm::ZERO);
    assert_eq!(
        bad.validate(),
        Err(BoardValidationError::InvalidDesignRule {
            field: "min_via_drill",
            value: Nm::ZERO,
        })
    );
    bad.rules.min_via_drill = Some(Nm::from_mm(0.35));
    assert_eq!(
        bad.validate(),
        Err(BoardValidationError::InvalidDesignRule {
            field: "min_via_drill",
            value: Nm::from_mm(0.35),
        })
    );

    // effective_min_via_drill >= effective_min_via_diameter rejected.
    let mut bad = base();
    bad.rules.min_via_diameter = Some(Nm::from_mm(0.30));
    assert_eq!(
        bad.validate(),
        Err(BoardValidationError::ViaDrillNotSmallerThanDiameter {
            via_drill: Nm::from_mm(0.30),
            via_diameter: Nm::from_mm(0.30),
        })
    );

    // min_via_annular_ring < 0 or > (via_diameter - via_drill) / 2 rejected.
    let mut bad = base();
    bad.rules.min_via_annular_ring = Some(Nm(-1));
    assert_eq!(
        bad.validate(),
        Err(BoardValidationError::InvalidDesignRule {
            field: "min_via_annular_ring",
            value: Nm(-1),
        })
    );
    bad.rules.min_via_annular_ring = Some(Nm::from_mm(0.20)); // target annular is 0.15mm
    assert_eq!(
        bad.validate(),
        Err(BoardValidationError::InvalidDesignRule {
            field: "min_via_annular_ring",
            value: Nm::from_mm(0.20),
        })
    );

    // min_hole_clearance and min_hole_to_hole: default None -> 0 nm, 0 and positive valid, negative rejected.
    let mut hole_board = base();
    assert_eq!(hole_board.rules.min_hole_clearance, None);
    assert_eq!(hole_board.rules.min_hole_to_hole, None);
    assert_eq!(hole_board.rules.effective_min_hole_clearance(), Nm::ZERO);
    assert_eq!(hole_board.rules.effective_min_hole_to_hole(), Nm::ZERO);

    hole_board.rules.min_hole_clearance = Some(Nm::ZERO);
    hole_board.rules.min_hole_to_hole = Some(Nm::ZERO);
    assert!(hole_board.validate().is_ok());

    hole_board.rules.min_hole_clearance = Some(Nm::from_mm(0.25));
    hole_board.rules.min_hole_to_hole = Some(Nm::from_mm(0.25));
    assert_eq!(
        hole_board.rules.effective_min_hole_clearance(),
        Nm::from_mm(0.25)
    );
    assert_eq!(
        hole_board.rules.effective_min_hole_to_hole(),
        Nm::from_mm(0.25)
    );
    assert!(hole_board.validate().is_ok());

    let mut bad = base();
    bad.rules.min_hole_clearance = Some(Nm(-1));
    assert_eq!(
        bad.validate(),
        Err(BoardValidationError::InvalidDesignRule {
            field: "min_hole_clearance",
            value: Nm(-1),
        })
    );
    let mut bad = base();
    bad.rules.min_hole_to_hole = Some(Nm(-1));
    assert_eq!(
        bad.validate(),
        Err(BoardValidationError::InvalidDesignRule {
            field: "min_hole_to_hole",
            value: Nm(-1),
        })
    );

    // net.min_trace_width == 0 and == net target are valid; < 0 or > net target rejected.
    let mut b = Board::builder("net_floor", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let n1 = b.add_net_with_rules("N1", Some(Nm::from_mm(0.40)), None);
    let mut bad = b.build();
    bad.nets[0].min_trace_width = Some(Nm::ZERO);
    assert!(bad.validate().is_ok());
    bad.nets[0].min_trace_width = Some(Nm::from_mm(0.40));
    assert!(bad.validate().is_ok());
    bad.nets[0].min_trace_width = Some(Nm::from_mm(0.45));
    assert_eq!(
        bad.validate(),
        Err(BoardValidationError::InvalidNetRule {
            net: n1,
            net_name: "N1".to_string(),
            field: "min_trace_width",
            value: Nm::from_mm(0.45),
        })
    );
    bad.nets[0].min_trace_width = Some(Nm(-1));
    assert_eq!(
        bad.validate(),
        Err(BoardValidationError::InvalidNetRule {
            net: n1,
            net_name: "N1".to_string(),
            field: "min_trace_width",
            value: Nm(-1),
        })
    );
}

#[test]
fn pad_shape_min_extent_all_variants() {
    assert_eq!(
        PadShape::Circle {
            diameter: Nm::from_mm(0.8)
        }
        .min_extent(),
        Nm::from_mm(0.8)
    );
    assert_eq!(
        PadShape::Rect {
            width: Nm::from_mm(1.2),
            height: Nm::from_mm(0.3)
        }
        .min_extent(),
        Nm::from_mm(0.3)
    );
    assert_eq!(
        PadShape::Oval {
            width: Nm::from_mm(0.4),
            height: Nm::from_mm(1.0)
        }
        .min_extent(),
        Nm::from_mm(0.4)
    );
    assert_eq!(
        PadShape::RoundRect {
            width: Nm::from_mm(0.9),
            height: Nm::from_mm(0.25),
            corner_radius: Nm::from_mm(0.05)
        }
        .min_extent(),
        Nm::from_mm(0.25)
    );
}

#[test]
fn neckdown_width_ladder_descending_clamped_and_deduped() {
    let mut b = Board::builder("ladder", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(DesignRules {
        trace_width: Nm::from_mm(0.25),
        min_trace_width: Some(Nm::from_mm(0.15)),
        ..DesignRules::default()
    });
    let pwr = b.add_net_with_rules("PWR", Some(Nm::from_mm(0.80)), None);
    let pad_mid = b.add_pad(
        "U1.1",
        Point::mm(5.0, 5.0),
        PadShape::Rect {
            width: Nm::from_mm(1.0),
            height: Nm::from_mm(0.40),
        },
        0,
        LayerSet::Single(LayerId(0)),
        Some(pwr),
        None,
    );
    let pad_wide = b.add_pad(
        "U1.2",
        Point::mm(10.0, 5.0),
        PadShape::Circle {
            diameter: Nm::from_mm(1.20),
        },
        0,
        LayerSet::Single(LayerId(0)),
        Some(pwr),
        None,
    );
    let pad_tiny = b.add_pad(
        "U1.3",
        Point::mm(15.0, 5.0),
        PadShape::Rect {
            width: Nm::from_mm(0.60),
            height: Nm::from_mm(0.10),
        },
        0,
        LayerSet::Single(LayerId(0)),
        Some(pwr),
        None,
    );
    let board = b.build();

    let pad = |id: PadId| board.pads.iter().find(|p| p.id == id).unwrap();
    // Standard 4-step ladder: [0.80, 0.40, 0.25, 0.15]
    assert_eq!(
        board.neckdown_width_ladder(pwr, pad(pad_mid)),
        vec![
            Nm::from_mm(0.80),
            Nm::from_mm(0.40),
            Nm::from_mm(0.25),
            Nm::from_mm(0.15),
        ]
    );
    // Pad wider than active_w clamps to active_w and dedups: [0.80, 0.25, 0.15]
    assert_eq!(
        board.neckdown_width_ladder(pwr, pad(pad_wide)),
        vec![Nm::from_mm(0.80), Nm::from_mm(0.25), Nm::from_mm(0.15)]
    );
    // Pad narrower than floor clamps to floor and dedups: [0.80, 0.25, 0.15]
    assert_eq!(
        board.neckdown_width_ladder(pwr, pad(pad_tiny)),
        vec![Nm::from_mm(0.80), Nm::from_mm(0.25), Nm::from_mm(0.15)]
    );
}

#[test]
fn neckdown_width_ladder_zero_floor_falls_back_to_board_trace_width() {
    let mut b = Board::builder("ladder_zero_floor", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(
        DesignRules {
            trace_width: Nm::from_mm(0.25),
            min_trace_width: Some(Nm::ZERO),
            ..DesignRules::default()
        },
    );
    let pwr = b.add_net_with_rules("PWR", Some(Nm::from_mm(0.80)), None);
    let narrow = b.add_net_with_rules("NARROW", Some(Nm::from_mm(0.20)), None);
    let pad_pwr = b.add_pad(
        "U1.1",
        Point::mm(5.0, 5.0),
        PadShape::Rect {
            width: Nm::from_mm(1.0),
            height: Nm::from_mm(0.40),
        },
        0,
        LayerSet::Single(LayerId(0)),
        Some(pwr),
        None,
    );
    let pad_narrow = b.add_pad(
        "U1.2",
        Point::mm(10.0, 5.0),
        PadShape::Rect {
            width: Nm::from_mm(1.0),
            height: Nm::from_mm(0.15),
        },
        0,
        LayerSet::Single(LayerId(0)),
        Some(narrow),
        None,
    );
    let board = b.build();

    let pad = |id: PadId| board.pads.iter().find(|p| p.id == id).unwrap();
    // raw_floor == 0 -> falls back to board.rules.trace_width (0.25mm), never emitting 0nm.
    assert_eq!(
        board.neckdown_width_ladder(pwr, pad(pad_pwr)),
        vec![Nm::from_mm(0.80), Nm::from_mm(0.40), Nm::from_mm(0.25)]
    );
    // When active_w < board.rules.trace_width and raw_floor == 0, clamp floor to active_w.
    assert_eq!(
        board.neckdown_width_ladder(narrow, pad(pad_narrow)),
        vec![Nm::from_mm(0.20)]
    );
}

#[test]
fn validate_rejects_net_trace_width_below_inherited_board_min_trace_width() {
    let mut b =
        Board::builder("inherited_floor", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(DesignRules {
            trace_width: Nm::from_mm(0.25),
            min_trace_width: Some(Nm::from_mm(0.15)),
            ..DesignRules::default()
        });
    let n1 = b.add_net_with_rules("NARROW", Some(Nm::from_mm(0.10)), None);
    let pad_id = b.add_pad(
        "U1.1",
        Point::mm(5.0, 5.0),
        PadShape::Rect {
            width: Nm::from_mm(0.50),
            height: Nm::from_mm(0.20),
        },
        0,
        LayerSet::Single(LayerId(0)),
        Some(n1),
        None,
    );
    let mut board = b.build();

    // Inherited board floor (0.15mm) > net target (0.10mm) with net.min_trace_width == None -> rejected.
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::InvalidNetRule {
            net: n1,
            net_name: "NARROW".to_string(),
            field: "trace_width",
            value: Nm::from_mm(0.10),
        })
    );

    // Defensive clamp in neckdown_width_ladder still works on an unvalidated board.
    let pad = board.pads.iter().find(|p| p.id == pad_id).unwrap();
    assert_eq!(
        board.neckdown_width_ladder(n1, pad),
        vec![Nm::from_mm(0.10)]
    );

    // Exact boundary equality (net.trace_width == board_floor) is valid.
    board.nets[0].trace_width = Some(Nm::from_mm(0.15));
    assert_eq!(board.validate(), Ok(()));

    // Explicit per-net floor below board_floor is valid when net.min_trace_width <= net.trace_width.
    board.nets[0].trace_width = Some(Nm::from_mm(0.10));
    board.nets[0].min_trace_width = Some(Nm::from_mm(0.10));
    assert_eq!(board.validate(), Ok(()));

    // Explicit per-net floor exceeding net target still reports field = "min_trace_width".
    board.nets[0].min_trace_width = Some(Nm::from_mm(0.12));
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::InvalidNetRule {
            net: n1,
            net_name: "NARROW".to_string(),
            field: "min_trace_width",
            value: Nm::from_mm(0.12),
        })
    );

    // When rules.min_trace_width is None, a narrow per-net trace_width is valid.
    board.rules.min_trace_width = None;
    board.nets[0].min_trace_width = None;
    assert_eq!(board.validate(), Ok(()));
}

#[test]
fn effective_via_targets_and_validation() {
    let mut b =
        Board::builder("net_vias", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).rules(DesignRules {
            via_diameter: Nm::from_mm(0.60),
            via_drill: Nm::from_mm(0.30),
            min_via_diameter: Some(Nm::from_mm(0.45)),
            min_via_drill: Some(Nm::from_mm(0.20)),
            min_via_annular_ring: Some(Nm::from_mm(0.10)),
            ..DesignRules::default()
        });
    let n_def = b.add_net("DEFAULT");
    let n_pwr = b.add_net("PWR");
    let mut board = b.build();

    // Unset per-net via targets fall back to board.rules.
    assert_eq!(board.effective_via_diameter(n_def), Nm::from_mm(0.60));
    assert_eq!(board.effective_via_drill(n_def), Nm::from_mm(0.30));
    assert_eq!(board.effective_via_diameter(NetId(999)), Nm::from_mm(0.60));
    assert_eq!(board.effective_via_drill(NetId(999)), Nm::from_mm(0.30));

    // Oversized per-net via targets are valid and returned by effective_* accessors.
    board.nets[1].via_diameter = Some(Nm::from_mm(1.00));
    board.nets[1].via_drill = Some(Nm::from_mm(0.50));
    assert_eq!(board.effective_via_diameter(n_pwr), Nm::from_mm(1.00));
    assert_eq!(board.effective_via_drill(n_pwr), Nm::from_mm(0.50));
    assert_eq!(board.validate(), Ok(()));

    // Tighter per-net via targets at or above board DRC Floors are valid.
    board.nets[1].via_diameter = Some(Nm::from_mm(0.45));
    board.nets[1].via_drill = Some(Nm::from_mm(0.20));
    assert_eq!(board.validate(), Ok(()));

    // Below min_via_diameter is rejected.
    board.nets[1].via_diameter = Some(Nm::from_mm(0.44));
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::InvalidNetRule {
            net: n_pwr,
            net_name: "PWR".to_string(),
            field: "via_diameter",
            value: Nm::from_mm(0.44),
        })
    );

    // Non-positive via_diameter is rejected.
    board.nets[1].via_diameter = Some(Nm::ZERO);
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::InvalidNetRule {
            net: n_pwr,
            net_name: "PWR".to_string(),
            field: "via_diameter",
            value: Nm::ZERO,
        })
    );

    // Below min_via_drill is rejected.
    board.nets[1].via_diameter = Some(Nm::from_mm(0.60));
    board.nets[1].via_drill = Some(Nm::from_mm(0.19));
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::InvalidNetRule {
            net: n_pwr,
            net_name: "PWR".to_string(),
            field: "via_drill",
            value: Nm::from_mm(0.19),
        })
    );

    // Effective drill >= diameter (partial via_drill override against board default via_diameter) is rejected.
    board.nets[1].via_diameter = None;
    board.nets[1].via_drill = Some(Nm::from_mm(0.60));
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::InvalidNetRule {
            net: n_pwr,
            net_name: "PWR".to_string(),
            field: "via_drill",
            value: Nm::from_mm(0.60),
        })
    );

    // Annular ring violation: (0.60 - 0.45) / 2 = 0.075 < 0.10 is rejected.
    board.nets[1].via_diameter = None;
    board.nets[1].via_drill = Some(Nm::from_mm(0.45));
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::InvalidNetRule {
            net: n_pwr,
            net_name: "PWR".to_string(),
            field: "via_drill",
            value: Nm::from_mm(0.45),
        })
    );

    // Annular ring violation via partial via_diameter override: (0.45 - 0.30) / 2 = 0.075 < 0.10 is rejected.
    board.nets[1].via_diameter = Some(Nm::from_mm(0.45));
    board.nets[1].via_drill = None;
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::InvalidNetRule {
            net: n_pwr,
            net_name: "PWR".to_string(),
            field: "via_diameter",
            value: Nm::from_mm(0.45),
        })
    );

    // Exact annular ring boundary: (0.50 - 0.30) / 2 = 0.10 == 0.10 is valid.
    board.nets[1].via_diameter = Some(Nm::from_mm(0.50));
    board.nets[1].via_drill = None;
    assert_eq!(board.validate(), Ok(()));
}

#[test]
fn pad_clearance_validation_and_tier_override_precedence() {
    let mut b = Board::builder("pad_clr", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).layers(2);
    b = b.rules(DesignRules {
        clearance: Nm::from_mm(0.20),
        min_clearance: Some(Nm::from_mm(0.10)),
        ..Default::default()
    });
    let n_def = b.add_net("DEF");
    let n_hv = b.add_net_with_rules("HV", None, Some(Nm::from_mm(0.50)));
    let n_fine = b.add_net_with_rules("FINE", None, Some(Nm::from_mm(0.15)));

    b.add_smd_circle_pad(
        "U1.1",
        Point::mm(5.0, 5.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(n_def),
    );
    b.add_smd_circle_pad(
        "U1.2",
        Point::mm(8.0, 5.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(n_hv),
    );
    b.add_smd_circle_pad(
        "FID1",
        Point::mm(12.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        None,
    );
    let mut board = b.build();

    // Validation: None, Some(0), and positive clearances are valid; negative is rejected.
    assert_eq!(board.validate(), Ok(()));
    board.pads[0].clearance = Some(Nm::ZERO);
    assert_eq!(board.validate(), Ok(()));
    board.pads[0].clearance = Some(Nm::from_mm(0.12));
    assert_eq!(board.validate(), Ok(()));
    board.pads[0].clearance = Some(Nm(-1));
    assert_eq!(
        board.validate(),
        Err(BoardValidationError::InvalidPadClearance {
            pad: "U1.1".to_string(),
            clearance: Nm(-1),
        })
    );

    // Tier-override precedence for effective_pad_clearance:
    // 1. None falls back to effective_clearance(pad.net, other_net).
    board.pads[0].clearance = None;
    assert_eq!(
        board.effective_pad_clearance(&board.pads[0], Some(n_hv)),
        Nm::from_mm(0.50)
    );
    assert_eq!(
        board.effective_pad_clearance(&board.pads[0], Some(n_fine)),
        Nm::from_mm(0.20)
    );

    // 2. Tightening Some(0.12) overrides both default (0.20) and foreign HV (0.50).
    board.pads[0].clearance = Some(Nm::from_mm(0.12));
    assert_eq!(
        board.effective_pad_clearance(&board.pads[0], Some(n_def)),
        Nm::from_mm(0.12)
    );
    assert_eq!(
        board.effective_pad_clearance(&board.pads[0], Some(n_hv)),
        Nm::from_mm(0.12)
    );
    assert_eq!(
        board.effective_pad_clearance(&board.pads[0], None),
        Nm::from_mm(0.12)
    );

    // 3. Below DRC floor (0.05 < min_clearance 0.10) clamps up to min_clearance (0.10).
    board.pads[0].clearance = Some(Nm::from_mm(0.05));
    assert_eq!(
        board.effective_pad_clearance(&board.pads[0], Some(n_hv)),
        Nm::from_mm(0.10)
    );

    // 4. Enlarging Some(0.60) overrides default (0.20) and HV (0.50).
    board.pads[2].clearance = Some(Nm::from_mm(0.60));
    assert_eq!(
        board.effective_pad_clearance(&board.pads[2], Some(n_def)),
        Nm::from_mm(0.60)
    );
    assert_eq!(
        board.effective_pad_clearance(&board.pads[2], Some(n_hv)),
        Nm::from_mm(0.60)
    );

    // Tier-override precedence for effective_pad_pair_clearance:
    // Both overridden -> max(ca, cb).max(floor).
    board.pads[0].clearance = Some(Nm::from_mm(0.12));
    board.pads[1].clearance = Some(Nm::from_mm(0.35));
    assert_eq!(
        board.effective_pad_pair_clearance(&board.pads[0], &board.pads[1]),
        Nm::from_mm(0.35)
    );
    // One overridden -> overridden pad wins (even tightening below other's HV netclass).
    board.pads[1].clearance = None;
    assert_eq!(
        board.effective_pad_pair_clearance(&board.pads[0], &board.pads[1]),
        Nm::from_mm(0.12)
    );
    assert_eq!(
        board.effective_pad_pair_clearance(&board.pads[1], &board.pads[0]),
        Nm::from_mm(0.12)
    );
    // Neither overridden -> effective_clearance(a.net, b.net).
    board.pads[0].clearance = None;
    assert_eq!(
        board.effective_pad_pair_clearance(&board.pads[0], &board.pads[1]),
        Nm::from_mm(0.50)
    );

    // Tier-override precedence for effective_pad_zone_clearance:
    // None falls back to max(effective_clearance(zone_net, pad.net), zone_clearance).
    assert_eq!(
        board.effective_pad_zone_clearance(&board.pads[0], n_def, Some(Nm::from_mm(0.30))),
        Nm::from_mm(0.30)
    );
    assert_eq!(
        board.effective_pad_zone_clearance(&board.pads[0], n_hv, Some(Nm::from_mm(0.30))),
        Nm::from_mm(0.50)
    );
    // Tightening overrides BOTH HV netclass (0.50) and zone clearance (0.30).
    board.pads[0].clearance = Some(Nm::from_mm(0.12));
    assert_eq!(
        board.effective_pad_zone_clearance(&board.pads[0], n_hv, Some(Nm::from_mm(0.30))),
        Nm::from_mm(0.12)
    );
    // Below floor clamps to min_clearance (0.10).
    board.pads[0].clearance = Some(Nm::from_mm(0.05));
    assert_eq!(
        board.effective_pad_zone_clearance(&board.pads[0], n_def, Some(Nm::from_mm(0.30))),
        Nm::from_mm(0.10)
    );
    // Enlarging overrides zone clearance (0.30) and HV netclass (0.50).
    assert_eq!(
        board.effective_pad_zone_clearance(&board.pads[2], n_hv, Some(Nm::from_mm(0.30))),
        Nm::from_mm(0.60)
    );
}

#[test]
fn exposed_thermal_pad_flags_covers_explicit_heatsink_and_heuristic() {
    let mut b = Board::builder("thermal_flags", Rect::from_mm(0.0, 0.0, 40.0, 40.0));
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG1");

    // 0: Explicit PadProperty::Heatsink (even without PadIdentity) -> thermal
    b.add_smd_rect_pad(
        "EXPLICIT",
        Point::mm(5.0, 5.0),
        Nm::from_mm(1.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(sig),
    );

    // 1..=4: DFN-4 + center pad (heuristic-only, numbered "5", area = 3x3 = 9mm², 4x 0.5x1.0 = 0.5mm² signal pads)
    for i in 1..=4 {
        b.add_smd_rect_pad(
            format!("U1.{i}"),
            Point::mm(10.0 + i as f64, 10.0),
            Nm::from_mm(0.5),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(sig),
        );
    }
    b.add_smd_rect_pad(
        "U1.5",
        Point::mm(12.0, 12.0),
        Nm::from_mm(3.0),
        Nm::from_mm(3.0),
        LayerId::TOP,
        Some(gnd),
    );

    // 6..=8: Excluded refdes prefix J1 (connector) with large GND pad -> NOT thermal
    for i in 1..=2 {
        b.add_smd_rect_pad(
            format!("J1.{i}"),
            Point::mm(20.0 + i as f64, 10.0),
            Nm::from_mm(0.5),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(sig),
        );
    }
    b.add_smd_rect_pad(
        "J1.EP",
        Point::mm(22.0, 12.0),
        Nm::from_mm(3.0),
        Nm::from_mm(3.0),
        LayerId::TOP,
        Some(gnd),
    );

    // 9..=11: DNP footprint U2 with large EP pad -> NOT thermal
    for i in 1..=2 {
        b.add_smd_rect_pad(
            format!("U2.{i}"),
            Point::mm(30.0 + i as f64, 10.0),
            Nm::from_mm(0.5),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(sig),
        );
    }
    b.add_smd_rect_pad(
        "U2.EP",
        Point::mm(32.0, 12.0),
        Nm::from_mm(3.0),
        Nm::from_mm(3.0),
        LayerId::TOP,
        Some(gnd),
    );

    // 12..=14: Unconnected large EP pad on U3 -> NOT thermal (no net)
    for i in 1..=2 {
        b.add_smd_rect_pad(
            format!("U3.{i}"),
            Point::mm(10.0 + i as f64, 25.0),
            Nm::from_mm(0.5),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(sig),
        );
    }
    b.add_smd_rect_pad(
        "U3.EP",
        Point::mm(12.0, 27.0),
        Nm::from_mm(3.0),
        Nm::from_mm(3.0),
        LayerId::TOP,
        None,
    );

    let mut board = b.build();
    board.pads[0].property = PadProperty::Heatsink;
    for (idx, num) in [(1, "1"), (2, "2"), (3, "3"), (4, "4"), (5, "5")] {
        board.pads[idx].identity = Some(PadIdentity {
            refdes: "U1".into(),
            number: num.into(),
            dnp_or_board_only: false,
        });
    }
    for (idx, num) in [(6, "1"), (7, "2"), (8, "EP")] {
        board.pads[idx].identity = Some(PadIdentity {
            refdes: "J1".into(),
            number: num.into(),
            dnp_or_board_only: false,
        });
    }
    for (idx, num) in [(9, "1"), (10, "2"), (11, "EP")] {
        board.pads[idx].identity = Some(PadIdentity {
            refdes: "U2".into(),
            number: num.into(),
            dnp_or_board_only: true,
        });
    }
    for (idx, num) in [(12, "1"), (13, "2"), (14, "EP")] {
        board.pads[idx].identity = Some(PadIdentity {
            refdes: "U3".into(),
            number: num.into(),
            dnp_or_board_only: false,
        });
    }

    let flags = board.exposed_thermal_pad_flags();
    assert!(flags[0], "explicit PadProperty::Heatsink must be thermal");
    assert!(
        !flags[1] && !flags[2] && !flags[3] && !flags[4],
        "U1 signal pads must not be thermal"
    );
    assert!(flags[5], "U1.5 heuristic DFN center pad must be thermal");
    assert!(
        !flags[8],
        "J1 connector pad must be excluded by refdes prefix"
    );
    assert!(!flags[11], "U2 DNP footprint must be excluded");
    assert!(!flags[14], "U3 netless EP pad must be excluded");
}

#[test]
fn allows_via_in_pad_enforces_all_policies_and_via_protection() {
    let mut b = Board::builder("vip_policy", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let n1 = b.add_net("N1");
    b.add_smd_rect_pad(
        "SMD",
        Point::mm(5.0, 5.0),
        Nm::from_mm(1.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n1),
    );
    b.add_tht_pad(
        "THT",
        Point::mm(15.0, 5.0),
        Nm::from_mm(1.6),
        Nm::from_mm(0.8),
        Some(n1),
    );
    let mut board = b.build();

    let filled_capped = ViaProtection {
        tented_front: true,
        tented_back: true,
        filled: true,
        capped: true,
    };
    let via_default = Via::standard(
        n1,
        Point::mm(5.0, 5.0),
        Nm::from_mm(0.6),
        Nm::from_mm(0.3),
        LayerId::TOP,
        LayerId::BOTTOM,
    );
    let via_fc = Via {
        protection: Some(filled_capped),
        ..via_default.clone()
    };

    // THT pads always return false from allows_via_in_pad.
    for policy in [
        ViaInPadPolicy::Disallow,
        ViaInPadPolicy::ThermalPadsOnly,
        ViaInPadPolicy::AllowFilledAndCapped,
        ViaInPadPolicy::AllowAll,
    ] {
        board.rules.via_in_pad = policy;
        assert!(!board.allows_via_in_pad(&board.pads[1], false, Some(&via_fc)));
    }

    // Disallow: rejects both thermal and regular SMD pads.
    board.rules.via_in_pad = ViaInPadPolicy::Disallow;
    assert!(!board.allows_via_in_pad(&board.pads[0], true, Some(&via_fc)));
    assert!(!board.allows_via_in_pad(&board.pads[0], false, Some(&via_fc)));

    // ThermalPadsOnly: permits thermal, rejects regular SMD even if filled+capped.
    board.rules.via_in_pad = ViaInPadPolicy::ThermalPadsOnly;
    assert!(board.allows_via_in_pad(&board.pads[0], true, None));
    assert!(!board.allows_via_in_pad(&board.pads[0], false, Some(&via_fc)));

    // AllowFilledAndCapped: permits thermal always; regular SMD only when resolved filled && capped.
    board.rules.via_in_pad = ViaInPadPolicy::AllowFilledAndCapped;
    assert!(board.allows_via_in_pad(&board.pads[0], true, None));
    assert!(!board.allows_via_in_pad(&board.pads[0], false, None));
    assert!(!board.allows_via_in_pad(&board.pads[0], false, Some(&via_default)));
    assert!(board.allows_via_in_pad(&board.pads[0], false, Some(&via_fc)));
    board.rules.via_protection = filled_capped;
    assert!(board.allows_via_in_pad(&board.pads[0], false, None));
    assert!(board.allows_via_in_pad(&board.pads[0], false, Some(&via_default)));

    // AllowAll: permits both thermal and regular SMD.
    board.rules.via_protection = ViaProtection::default();
    board.rules.via_in_pad = ViaInPadPolicy::AllowAll;
    assert!(board.allows_via_in_pad(&board.pads[0], true, None));
    assert!(board.allows_via_in_pad(&board.pads[0], false, Some(&via_default)));
}

#[test]
fn microvia_design_rules_defaults_fallbacks_and_validation() {
    let mut board = Board::builder("u", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).build();
    assert!(!board.rules.allow_microvias);
    assert_eq!(board.rules.min_microvia_diameter, None);
    assert_eq!(board.rules.min_microvia_drill, None);
    assert_eq!(
        board.rules.effective_min_microvia_diameter(),
        board.rules.effective_min_via_diameter()
    );
    assert_eq!(
        board.rules.effective_min_microvia_drill(),
        board.rules.effective_min_via_drill()
    );
    assert_eq!(board.validate(), Ok(()));

    // Explicit microvia floors override fallbacks.
    board.rules.allow_microvias = true;
    board.rules.min_microvia_diameter = Some(Nm::from_mm(0.20));
    board.rules.min_microvia_drill = Some(Nm::from_mm(0.10));
    assert_eq!(
        board.rules.effective_min_microvia_diameter(),
        Nm::from_mm(0.20)
    );
    assert_eq!(
        board.rules.effective_min_microvia_drill(),
        Nm::from_mm(0.10)
    );
    assert_eq!(board.validate(), Ok(()));

    // Non-positive min_microvia_diameter rejected.
    let mut bad = board.clone();
    bad.rules.min_microvia_diameter = Some(Nm::ZERO);
    assert_eq!(
        bad.validate(),
        Err(BoardValidationError::InvalidDesignRule {
            field: "min_microvia_diameter",
            value: Nm::ZERO,
        })
    );

    // Non-positive min_microvia_drill rejected.
    let mut bad = board.clone();
    bad.rules.min_microvia_drill = Some(Nm(-1));
    assert_eq!(
        bad.validate(),
        Err(BoardValidationError::InvalidDesignRule {
            field: "min_microvia_drill",
            value: Nm(-1),
        })
    );

    // effective_min_microvia_drill >= effective_min_microvia_diameter rejected.
    let mut bad = board.clone();
    bad.rules.min_microvia_drill = Some(Nm::from_mm(0.20));
    assert_eq!(
        bad.validate(),
        Err(BoardValidationError::ViaDrillNotSmallerThanDiameter {
            via_drill: Nm::from_mm(0.20),
            via_diameter: Nm::from_mm(0.20),
        })
    );
}

#[test]
fn validation_copper_graphics_invariants() {
    let mut board = minimal_valid_board();

    // Valid segment (including hairline 0 nm width) and valid polygon pass validation.
    board.copper_graphics.push(CopperGraphic::segment(
        LayerId::TOP,
        Point::mm(2.0, 2.0),
        Point::mm(6.0, 2.0),
        Nm::from_mm(0.20),
    ));
    board.copper_graphics.push(CopperGraphic::segment(
        LayerId::BOTTOM,
        Point::mm(2.0, 3.0),
        Point::mm(6.0, 3.0),
        Nm::ZERO,
    ));
    board.copper_graphics.push(CopperGraphic::polygon(
        LayerId::TOP,
        triangle(
            Point::mm(8.0, 2.0),
            Point::mm(10.0, 2.0),
            Point::mm(9.0, 4.0),
        ),
    ));
    assert_eq!(board.validate(), Ok(()));

    // Unknown layer is rejected.
    let mut bad_layer = board.clone();
    bad_layer.copper_graphics.push(CopperGraphic::segment(
        LayerId(9),
        Point::mm(1.0, 1.0),
        Point::mm(2.0, 1.0),
        Nm::from_mm(0.1),
    ));
    assert_eq!(
        bad_layer.validate(),
        Err(BoardValidationError::UnknownCopperGraphicLayer {
            index: 3,
            layer: LayerId(9),
        })
    );

    // Negative segment width is rejected.
    let mut bad_width = board.clone();
    bad_width.copper_graphics[0] = CopperGraphic::segment(
        LayerId::TOP,
        Point::mm(2.0, 2.0),
        Point::mm(6.0, 2.0),
        Nm(-1),
    );
    assert_eq!(
        bad_width.validate(),
        Err(BoardValidationError::InvalidCopperGraphicWidth {
            index: 0,
            width: Nm(-1),
        })
    );

    // Degenerate polygon (collinear / zero area) is rejected.
    let mut bad_poly = board.clone();
    bad_poly.copper_graphics[2] = CopperGraphic::polygon(
        LayerId::TOP,
        triangle(
            Point::mm(1.0, 1.0),
            Point::mm(2.0, 1.0),
            Point::mm(3.0, 1.0),
        ),
    );
    assert_eq!(
        bad_poly.validate(),
        Err(BoardValidationError::DegeneratePolygon {
            subject: "copper_graphic[2]".into(),
            vertex_count: 3,
        })
    );
}

#[test]
fn copper_graphic_distance_and_bbox() {
    use crate::distance::{
        point_to_copper_graphic_distance_nm, segment_to_copper_graphic_distance_nm,
    };
    use crate::geom::Segment;

    let seg_cg = CopperGraphic::segment(
        LayerId::TOP,
        Point::mm(5.0, 5.0),
        Point::mm(10.0, 5.0),
        Nm::from_mm(0.40),
    );
    let bb = seg_cg.bbox().expect("segment bbox");
    assert_eq!(bb.min, Point::mm(4.8, 4.8));
    assert_eq!(bb.max, Point::mm(10.2, 5.2));
    // Point 1.0 mm above centerline -> 0.8 mm from outer copper edge.
    assert!(
        (point_to_copper_graphic_distance_nm(Point::mm(7.0, 6.0), &seg_cg) - 800_000.0).abs() < 1.0
    );
    // Point inside stroke -> 0.0.
    assert_eq!(
        point_to_copper_graphic_distance_nm(Point::mm(7.0, 5.1), &seg_cg),
        0.0
    );

    let poly_cg = CopperGraphic::polygon(
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(2.0, 2.0, 4.0, 4.0)),
    );
    assert!(
        (segment_to_copper_graphic_distance_nm(
            Segment::new(Point::mm(5.0, 2.0), Point::mm(5.0, 4.0)),
            &poly_cg
        ) - 1_000_000.0)
            .abs()
            < 1.0
    );
    assert_eq!(
        point_to_copper_graphic_distance_nm(Point::mm(3.0, 3.0), &poly_cg),
        0.0
    );
}

#[test]
fn pad_has_teardrops_and_builder_copper_graphics() {
    let mut b = Board::builder("cg-td", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    b.add_copper_graphic(CopperGraphic::segment(
        LayerId::TOP,
        Point::mm(1.0, 1.0),
        Point::mm(2.0, 1.0),
        Nm::from_mm(0.2),
    ));
    b.add_copper_graphic_segment(
        LayerId::TOP,
        Point::mm(3.0, 1.0),
        Point::mm(4.0, 1.0),
        Nm::from_mm(0.3),
    );
    b.add_copper_graphic_polygon(
        LayerId::BOTTOM,
        Polygon::from_rect(Rect::from_mm(5.0, 5.0, 7.0, 7.0)),
    );
    let mut board = b.build();
    assert_eq!(board.copper_graphics.len(), 3);
    assert!(matches!(
        board.copper_graphics[0].shape,
        CopperGraphicShape::Segment { width, .. } if width == Nm::from_mm(0.2)
    ));
    assert!(matches!(
        board.copper_graphics[1].shape,
        CopperGraphicShape::Segment { width, .. } if width == Nm::from_mm(0.3)
    ));
    assert!(matches!(
        board.copper_graphics[2].shape,
        CopperGraphicShape::Polygon(_)
    ));

    board.teardrop_pads = vec![PadId(1), PadId(3)];
    assert!(board.pad_has_teardrops(PadId(1)));
    assert!(!board.pad_has_teardrops(PadId(2)));
    assert!(board.pad_has_teardrops(PadId(3)));
}

#[test]
fn is_power_or_ground_net_name_covers_all_branches() {
    assert!(super::is_power_or_ground_net_name("VSS"));
    assert!(super::is_power_or_ground_net_name("VBUS"));
    assert!(super::is_power_or_ground_net_name("+3V3"));
    assert!(super::is_power_or_ground_net_name("V+5"));
    assert!(super::is_power_or_ground_net_name("SYS_GND_1"));
    assert!(super::is_power_or_ground_net_name("SYS_VCC_1"));
    assert!(super::is_power_or_ground_net_name("SYS_VDD_1"));
    assert!(super::is_power_or_ground_net_name("/~{GND}"));
    assert!(!super::is_power_or_ground_net_name("SIG1"));
    assert!(!super::is_power_or_ground_net_name("CLK_IN"));
}

#[test]
fn exposed_thermal_pad_flags_boundaries_and_shapes() {
    let make_smd = |id: u32, refdes: &str, num: &str, shape: PadShape, net: Option<NetId>| Pad {
        id: PadId(id),
        name: format!("{refdes}.{num}"),
        identity: Some(PadIdentity {
            refdes: refdes.into(),
            number: num.into(),
            dnp_or_board_only: false,
        }),
        property: PadProperty::None,
        mask_layers: PadMaskSides::default(),
        position: Point::mm(5.0, 5.0),
        copper_offset: Point::ORIGIN,
        shape,
        rotation_mdeg: 0,
        layers: LayerSet::Single(LayerId::TOP),
        net,
        drill: None,
        zone_connect: None,
        clearance: None,
        die_length: Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    let rect_mm = |w: f64, h: f64| PadShape::Rect {
        width: Nm::from_mm(w),
        height: Nm::from_mm(h),
    };

    let mut b = Board::builder("thermal-bounds", Rect::from_mm(0.0, 0.0, 50.0, 50.0));
    let sig = b.add_net("SIG1");
    let gnd = b.add_net("GND");
    let mut board = b.build();

    // 1) 1-pad and 2-pad footprints (< 3) must NOT be flagged; 3-pad footprint IS flagged.
    board.pads = vec![
        make_smd(1, "U_ONE", "EP", rect_mm(4.0, 4.0), Some(gnd)),
        make_smd(2, "U_TWO", "EP", rect_mm(4.0, 4.0), Some(gnd)),
        make_smd(3, "U_TWO", "1", rect_mm(0.5, 0.5), Some(sig)),
        // Exactly 3 pads, exact boundary area == avg_area * 2.0 (4.0 vs avg (4+1+1)/3 = 2.0)
        make_smd(4, "U_THREE", "EP", rect_mm(2.0, 2.0), Some(sig)),
        make_smd(5, "U_THREE", "1", rect_mm(1.0, 1.0), Some(sig)),
        make_smd(6, "U_THREE", "2", rect_mm(1.0, 1.0), Some(sig)),
    ];
    let flags = board.exposed_thermal_pad_flags();
    assert_eq!(flags, vec![false, false, false, true, false, false]);

    // 2) Zero-area pad must be excluded (area > 0.0 vs >= 0.0):
    //    Pads [4.0, 2.0, 0.0]: without 0.0, avg = 3.0 -> 4.0 < 6.0 (false).
    //    With 0.0 included, avg = 2.0 -> 4.0 >= 4.0 (would wrongly be true).
    board.pads = vec![
        make_smd(1, "U_ZERO", "EP", rect_mm(2.0, 2.0), Some(sig)),
        make_smd(2, "U_ZERO", "1", rect_mm(2.0, 1.0), Some(sig)),
        make_smd(3, "U_ZERO", "2", rect_mm(0.0, 1.0), Some(sig)),
    ];
    assert_eq!(board.exposed_thermal_pad_flags(), vec![false, false, false]);

    // 3) avg_area division (/ vs %): [3.0, 2.0, 2.0], sum = 7.0, 7/3 = 2.333 (3 < 4.667 -> false),
    //    whereas 7 % 3 = 1.0 (3 >= 2.0 -> would wrongly be true).
    board.pads = vec![
        make_smd(1, "U_DIV", "EP", rect_mm(3.0, 1.0), Some(sig)),
        make_smd(2, "U_DIV", "1", rect_mm(2.0, 1.0), Some(sig)),
        make_smd(3, "U_DIV", "2", rect_mm(2.0, 1.0), Some(sig)),
    ];
    assert_eq!(board.exposed_thermal_pad_flags(), vec![false, false, false]);

    // 4) avg_area * 2.0 (* vs + and / and < vs ==): [5.5, 1.75, 1.75], sum = 9.0, avg = 3.0,
    //    avg*2 = 6.0 > 5.5 (false), whereas avg+2 = 5.0 <= 5.5 and avg/2 = 1.5 <= 5.5.
    board.pads = vec![
        make_smd(1, "U_AVG", "EP", rect_mm(5.5, 1.0), Some(sig)),
        make_smd(2, "U_AVG", "1", rect_mm(1.75, 1.0), Some(sig)),
        make_smd(3, "U_AVG", "2", rect_mm(1.75, 1.0), Some(sig)),
    ];
    assert_eq!(board.exposed_thermal_pad_flags(), vec![false, false, false]);

    // 5) EP pad number variants ("", "0", "ep") with area = 2.8 (< 3x median 1.0, >= 2x avg 1.36)
    //    vs non-EP pad number "5" (must be false since 2.8 < 3.0 and <= 6.0).
    for (num, expected) in [("", true), ("0", true), ("ep", true), ("5", false)] {
        board.pads = vec![
            make_smd(1, "U_EP", num, rect_mm(2.8, 1.0), Some(sig)),
            make_smd(2, "U_EP", "1", rect_mm(1.0, 1.0), Some(sig)),
            make_smd(3, "U_EP", "2", rect_mm(1.0, 1.0), Some(sig)),
            make_smd(4, "U_EP", "3", rect_mm(1.0, 1.0), Some(sig)),
            make_smd(5, "U_EP", "4", rect_mm(1.0, 1.0), Some(sig)),
        ];
        assert_eq!(
            board.exposed_thermal_pad_flags()[0],
            expected,
            "pad_num={num:?}"
        );
    }

    // 6) Non-EP 3x median rule: exact boundary 3.0 == 1.0 * 3.0 -> true, kills num != pad_num,
    //    !other_areas.is_empty(), >= vs <, * vs + and /.
    board.pads = vec![
        make_smd(1, "U_MED3", "5", rect_mm(3.0, 1.0), Some(sig)),
        make_smd(2, "U_MED3", "1", rect_mm(1.0, 1.0), Some(sig)),
        make_smd(3, "U_MED3", "2", rect_mm(1.0, 1.0), Some(sig)),
        make_smd(4, "U_MED3", "3", rect_mm(1.0, 1.0), Some(sig)),
        make_smd(5, "U_MED3", "4", rect_mm(1.0, 1.0), Some(sig)),
    ];
    assert_eq!(
        board.exposed_thermal_pad_flags(),
        vec![true, false, false, false, false]
    );

    // 7) Median index len / 2 vs len % 2: 5 siblings [0.5, 0.5, 1.5, 1.5, 1.5], pad "6" = 3.5.
    //    other_areas[5 / 2] = 1.5 -> 3*1.5 = 4.5 > 3.5 (false).
    //    other_areas[5 % 2] = 0.5 -> 3*0.5 = 1.5 <= 3.5 (would wrongly be true).
    board.pads = vec![
        make_smd(1, "U_MEDIDX", "6", rect_mm(3.5, 1.0), Some(sig)),
        make_smd(2, "U_MEDIDX", "1", rect_mm(0.5, 1.0), Some(sig)),
        make_smd(3, "U_MEDIDX", "2", rect_mm(0.5, 1.0), Some(sig)),
        make_smd(4, "U_MEDIDX", "3", rect_mm(1.5, 1.0), Some(sig)),
        make_smd(5, "U_MEDIDX", "4", rect_mm(1.5, 1.0), Some(sig)),
        make_smd(6, "U_MEDIDX", "5", rect_mm(1.5, 1.0), Some(sig)),
    ];
    assert!(!board.exposed_thermal_pad_flags()[0]);

    // 8) (is_ep && area >= 2.0) boundaries: exact 2.0 -> true; 1.5 -> false (kills && -> ||, >= -> <).
    board.pads = vec![
        make_smd(1, "U_MIN2", "EP", rect_mm(2.0, 1.0), Some(sig)),
        make_smd(2, "U_MIN2", "1", rect_mm(0.5, 1.0), Some(sig)),
        make_smd(3, "U_MIN2", "2", rect_mm(0.5, 1.0), Some(sig)),
        make_smd(4, "U_MIN2", "3", rect_mm(0.5, 1.0), Some(sig)),
    ];
    assert!(board.exposed_thermal_pad_flags()[0]);

    board.pads[0].shape = rect_mm(1.5, 1.0);
    assert!(!board.exposed_thermal_pad_flags()[0]);

    // 9) Non-EP area > 6.0 boundary + power/ground net gating:
    //    6 siblings of 2.1 mm² (3*2.1 = 6.3 > 6.0, avg = 2.657, 2*avg = 5.314 <= 6.0):
    //    area = 6.0 on GND -> false (kills > -> ==, > -> >=).
    //    area = 6.5 on GND (with 6 siblings of 2.5 mm², 3*2.5 = 7.5 > 6.5, 2*avg = 6.14 <= 6.5) -> true.
    //    area = 6.5 on SIG1 -> false (kills !is_ep and !is_power_or_gnd).
    let make_big_fp = |area: f64, sib: f64, net: NetId| {
        let mut pads = vec![make_smd(1, "U_BIG", "9", rect_mm(area, 1.0), Some(net))];
        for i in 1..=6 {
            pads.push(make_smd(
                i + 1,
                "U_BIG",
                &i.to_string(),
                rect_mm(sib, 1.0),
                Some(sig),
            ));
        }
        pads
    };
    board.pads = make_big_fp(6.0, 2.1, gnd);
    assert!(!board.exposed_thermal_pad_flags()[0]);
    board.pads = make_big_fp(6.5, 2.5, gnd);
    assert!(board.exposed_thermal_pad_flags()[0]);
    board.pads = make_big_fp(6.5, 2.5, sig);
    assert!(!board.exposed_thermal_pad_flags()[0]);

    // 10) pad_nominal_area_mm2 for Circle, Rect, and Polygons:
    //     Circle d=1.5 -> 2.25 >= 2.0 (true; d/d=1.0 would be false).
    //     Circle d=1.2 -> 1.44 < 2.0 (false; d+d=2.4 would be true).
    //     Rect 1.2x1.2 -> 1.44 < 2.0 (false; 1.2+1.2=2.4 would be true).
    //     Polygon 1x1 -> 1.0 < 2.0 (false; * -> + or / would be huge).
    //     Polygon 2x2 -> 4.0 >= 2.0 (true).
    let mut test_ep_shape = |shape: PadShape| {
        board.pads = vec![
            make_smd(1, "U_SH", "EP", shape, Some(sig)),
            make_smd(2, "U_SH", "1", rect_mm(0.2, 0.2), Some(sig)),
            make_smd(3, "U_SH", "2", rect_mm(0.2, 0.2), Some(sig)),
            make_smd(4, "U_SH", "3", rect_mm(0.2, 0.2), Some(sig)),
        ];
        board.exposed_thermal_pad_flags()[0]
    };
    assert!(test_ep_shape(PadShape::Circle {
        diameter: Nm::from_mm(1.5)
    }));
    assert!(!test_ep_shape(PadShape::Circle {
        diameter: Nm::from_mm(1.2)
    }));
    assert!(!test_ep_shape(rect_mm(1.2, 1.2)));
    assert!(!test_ep_shape(PadShape::Polygons(vec![
        Polygon::from_rect(Rect::from_mm(0.0, 0.0, 1.0, 1.0))
    ])));
    assert!(test_ep_shape(PadShape::Polygons(vec![Polygon::from_rect(
        Rect::from_mm(0.0, 0.0, 2.0, 2.0)
    )])));
}

#[test]
fn pad_shape_polygon_bbox_rotated_bbox_and_bounding_radius() {
    let pos = Point::mm(10.0, 20.0);

    // Empty polygon shape -> zero-size rect at pos (both bbox and rotated_bbox).
    let empty = PadShape::Polygons(vec![]);
    assert_eq!(
        empty.bbox(pos),
        Rect::from_center_size(pos, Nm::ZERO, Nm::ZERO)
    );
    assert_eq!(
        empty.rotated_bbox(pos, 30_000),
        Rect::from_center_size(pos, Nm::ZERO, Nm::ZERO)
    );

    // Single-vertex polygon (min_x == max_x) -> point rect at pos + vertex.
    let single = PadShape::Polygons(vec![Polygon::new(vec![Point::mm(2.0, 3.0)])]);
    assert_eq!(
        single.bbox(pos),
        Rect::new(Point::mm(12.0, 23.0), Point::mm(12.0, 23.0))
    );
    assert_eq!(
        single.rotated_bbox(pos, 180_000),
        Rect::new(Point::mm(8.0, 17.0), Point::mm(8.0, 17.0))
    );

    // Asymmetric triangle for bbox, exact 90/180/270, arbitrary 30 deg, and bounding_radius_nm.
    let tri = PadShape::Polygons(vec![Polygon::new(vec![
        Point::mm(1.0, 2.0),
        Point::mm(5.0, 3.0),
        Point::mm(3.0, 4.0),
    ])]);
    assert_eq!(
        tri.bbox(pos),
        Rect::new(Point::mm(11.0, 22.0), Point::mm(15.0, 24.0))
    );
    // 180 deg exact: (-x, -y) -> x in [-5, -1], y in [-4, -2]
    assert_eq!(
        tri.rotated_bbox(pos, 180_000),
        Rect::new(Point::mm(5.0, 16.0), Point::mm(9.0, 18.0))
    );
    // 270 deg exact: (y, -x) -> x in [2, 4], y in [-5, -1]
    assert_eq!(
        tri.rotated_bbox(pos, 270_000),
        Rect::new(Point::mm(12.0, 15.0), Point::mm(14.0, 19.0))
    );
    // 30 deg CCW: verify against direct trig formula.
    let rad = 30.0_f64.to_radians();
    let (s, c) = rad.sin_cos();
    let pts = [(1e6_f64, 2e6_f64), (5e6_f64, 3e6_f64), (3e6_f64, 4e6_f64)];
    let (mut min_x, mut min_y, mut max_x, mut max_y) = (i64::MAX, i64::MAX, i64::MIN, i64::MIN);
    for (fx, fy) in pts {
        let rx = fx * c - fy * s;
        let ry = fx * s + fy * c;
        min_x = min_x.min(rx.floor() as i64);
        min_y = min_y.min(ry.floor() as i64);
        max_x = max_x.max(rx.ceil() as i64);
        max_y = max_y.max(ry.ceil() as i64);
    }
    assert_eq!(
        tri.rotated_bbox(pos, 30_000),
        Rect::new(
            Point::nm(pos.x.0 + min_x, pos.y.0 + min_y),
            Point::nm(pos.x.0 + max_x, pos.y.0 + max_y),
        )
    );

    // Bounding radius: farthest vertex is (5, 3) -> sqrt(25 + 9) = sqrt(34) mm.
    let expected_r = (34.0_f64).sqrt() * 1_000_000.0;
    assert!((tri.bounding_radius_nm() - expected_r).abs() < 1e-6);
}

#[test]
fn drill_shape_via_protection_pad_transforms_and_zone_spokes() {
    // ViaProtection::is_filled_and_capped
    assert!(
        !ViaProtection {
            filled: true,
            capped: false,
            ..ViaProtection::default()
        }
        .is_filled_and_capped()
    );
    assert!(
        !ViaProtection {
            filled: false,
            capped: true,
            ..ViaProtection::default()
        }
        .is_filled_and_capped()
    );
    assert!(
        ViaProtection {
            filled: true,
            capped: true,
            ..ViaProtection::default()
        }
        .is_filled_and_capped()
    );

    // DrillShape helpers + Display
    let dc = DrillShape::Circle(Nm::from_mm(2.0));
    let do_ok = DrillShape::Oval {
        width: Nm::from_mm(4.0),
        height: Nm::from_mm(2.0),
    };
    let do_zero_h = DrillShape::Oval {
        width: Nm::from_mm(2.0),
        height: Nm::ZERO,
    };
    assert!(dc.is_positive());
    assert!(do_ok.is_positive());
    assert!(!do_zero_h.is_positive());
    assert!(!dc.is_oval());
    assert!(do_ok.is_oval());
    assert_eq!(dc.max_extent(), Nm::from_mm(2.0));
    assert_eq!(do_ok.max_extent(), Nm::from_mm(4.0));
    assert_eq!(dc.min_extent(), Nm::from_mm(2.0));
    assert_eq!(do_ok.min_extent(), Nm::from_mm(2.0));
    assert_eq!(dc.bounding_radius_nm(), 1_000_000.0);
    assert_eq!(do_ok.bounding_radius_nm(), 2_000_000.0);
    assert_eq!(format!("{dc}"), format!("{}", Nm::from_mm(2.0)));
    assert_eq!(
        format!("{do_ok}"),
        format!("oval({} x {})", Nm::from_mm(4.0), Nm::from_mm(2.0))
    );

    // Pad::copper_enclosed_by_drill
    let base_pad = Pad {
        id: PadId(1),
        name: "P1".into(),
        identity: None,
        property: PadProperty::None,
        mask_layers: PadMaskSides::default(),
        position: Point::mm(10.0, 20.0),
        copper_offset: Point::ORIGIN,
        shape: PadShape::Circle {
            diameter: Nm::from_mm(1.0),
        },
        rotation_mdeg: 0,
        layers: LayerSet::All,
        net: None,
        drill: Some(DrillShape::Circle(Nm::from_mm(1.0))),
        zone_connect: None,
        clearance: None,
        die_length: Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    assert!(base_pad.copper_enclosed_by_drill());
    assert!(base_pad.world_polygons().is_none());

    let mut larger_circle = base_pad.clone();
    larger_circle.shape = PadShape::Circle {
        diameter: Nm::from_mm(2.0),
    };
    assert!(!larger_circle.copper_enclosed_by_drill());

    let mut oval_mismatch = base_pad.clone();
    oval_mismatch.drill = Some(DrillShape::Oval {
        width: Nm::from_mm(2.0),
        height: Nm::from_mm(1.0),
    });
    oval_mismatch.shape = PadShape::Oval {
        width: Nm::from_mm(2.0),
        height: Nm::from_mm(2.0),
    };
    assert!(!oval_mismatch.copper_enclosed_by_drill());

    // Pad::transform_local_point & Pad::world_polygons at 0, 90, 180, 270, 30 deg
    let poly_local = Polygon::new(vec![
        Point::mm(3.0, 2.0),
        Point::mm(5.0, 2.0),
        Point::mm(4.0, 6.0),
    ]);
    let mut poly_pad = base_pad.clone();
    poly_pad.shape = PadShape::Polygons(vec![poly_local]);

    // 0 deg
    assert_eq!(
        poly_pad.transform_local_point(Point::mm(3.0, 2.0)),
        Point::mm(13.0, 22.0)
    );
    assert_eq!(
        poly_pad.world_polygons().unwrap()[0].vertices[0],
        Point::mm(13.0, 22.0)
    );

    // 90 deg: (3, 2) -> (-2, 3) + (10, 20) = (8, 23)
    poly_pad.rotation_mdeg = 90_000;
    assert_eq!(
        poly_pad.transform_local_point(Point::mm(3.0, 2.0)),
        Point::mm(8.0, 23.0)
    );
    assert_eq!(
        poly_pad.world_polygons().unwrap()[0].vertices[0],
        Point::mm(8.0, 23.0)
    );

    // 180 deg: (3, 2) -> (-3, -2) + (10, 20) = (7, 18)
    poly_pad.rotation_mdeg = 180_000;
    assert_eq!(
        poly_pad.transform_local_point(Point::mm(3.0, 2.0)),
        Point::mm(7.0, 18.0)
    );
    assert_eq!(
        poly_pad.world_polygons().unwrap()[0].vertices[0],
        Point::mm(7.0, 18.0)
    );

    // 270 deg: (3, 2) -> (2, -3) + (10, 20) = (12, 17)
    poly_pad.rotation_mdeg = 270_000;
    assert_eq!(
        poly_pad.transform_local_point(Point::mm(3.0, 2.0)),
        Point::mm(12.0, 17.0)
    );
    assert_eq!(
        poly_pad.world_polygons().unwrap()[0].vertices[0],
        Point::mm(12.0, 17.0)
    );

    // 30 deg CCW
    poly_pad.rotation_mdeg = 30_000;
    let rad = 30.0_f64.to_radians();
    let (s, c) = rad.sin_cos();
    let exp_x = 10_000_000 + (3e6 * c - 2e6 * s).round() as i64;
    let exp_y = 20_000_000 + (3e6 * s + 2e6 * c).round() as i64;
    let exp_pt = Point::nm(exp_x, exp_y);
    assert_eq!(poly_pad.transform_local_point(Point::mm(3.0, 2.0)), exp_pt);
    assert_eq!(poly_pad.world_polygons().unwrap()[0].vertices[0], exp_pt);

    // ZoneOutline::effective_min_resolved_spokes
    let mut zone = ZoneOutline::new(
        NetId(1),
        LayerId::TOP,
        Polygon::from_rect(Rect::from_mm(0.0, 0.0, 10.0, 10.0)),
        Nm::from_mm(0.5),
    );
    let mut rules = DesignRules {
        min_resolved_spokes: None,
        ..DesignRules::default()
    };
    assert_eq!(zone.effective_min_resolved_spokes(&rules), 0);
    rules.min_resolved_spokes = Some(2);
    assert_eq!(zone.effective_min_resolved_spokes(&rules), 2);
    zone.min_resolved_spokes = Some(3);
    assert_eq!(zone.effective_min_resolved_spokes(&rules), 3);
}

#[test]
fn via_transition_height_covers_2l_4l_fallback_and_disabled() {
    // 2L explicit stackup: F.Cu 0.035 + core 1.51 + B.Cu 0.035 = 1.58 mm.
    let b2 = Board::builder("2l", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
        .custom_layers(vec![
            Layer::new(LayerId(0), "F.Cu").with_thickness(Nm::from_um(35)),
            Layer::new(LayerId(1), "B.Cu").with_thickness(Nm::from_um(35)),
        ])
        .stackup_dielectrics(vec![Nm::from_um(1510)])
        .build();
    assert_eq!(
        b2.via_transition_height(LayerId(0), LayerId(1)),
        Nm::from_um(1580)
    );
    assert_eq!(
        b2.via_transition_height(LayerId(1), LayerId(0)),
        Nm::from_um(1580)
    );
    assert_eq!(b2.via_transition_height(LayerId(0), LayerId(0)), Nm::ZERO);

    // 4L explicit stackup: F.Cu 0.035, 0.20, In1.Cu 0.035, 1.00, In2.Cu 0.035, 0.20, B.Cu 0.035.
    let b4 = Board::builder("4l", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
        .custom_layers(vec![
            Layer::new(LayerId(0), "F.Cu").with_thickness(Nm::from_um(35)),
            Layer::new(LayerId(1), "In1.Cu").with_thickness(Nm::from_um(35)),
            Layer::new(LayerId(2), "In2.Cu").with_thickness(Nm::from_um(35)),
            Layer::new(LayerId(3), "B.Cu").with_thickness(Nm::from_um(35)),
        ])
        .stackup_dielectrics(vec![Nm::from_um(200), Nm::from_um(1000), Nm::from_um(200)])
        .build();
    // F.Cu -> In1.Cu: 0.035 + 0.200 + 0.0175 = 0.2525 mm
    assert_eq!(
        b4.via_transition_height(LayerId(0), LayerId(1)),
        Nm(252_500)
    );
    // In1.Cu -> In2.Cu: 0.0175 + 1.000 + 0.0175 = 1.0350 mm
    assert_eq!(
        b4.via_transition_height(LayerId(1), LayerId(2)),
        Nm(1_035_000)
    );
    // F.Cu -> B.Cu: 0.035 + 0.200 + 0.035 + 1.000 + 0.035 + 0.200 + 0.035 = 1.5400 mm
    assert_eq!(
        b4.via_transition_height(LayerId(0), LayerId(3)),
        Nm(1_540_000)
    );

    // Fallback when stackup_dielectrics is empty: uses board_thickness (default 1.6 mm).
    let b_def = Board::builder("fb_def", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).build();
    assert_eq!(
        b_def.via_transition_height(LayerId(0), LayerId(1)),
        Nm::from_mm(1.6)
    );

    let b_fb4 = Board::builder("fb_4l", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
        .layers(4)
        .board_thickness(Nm::from_mm(1.2))
        .build();
    assert_eq!(
        b_fb4.via_transition_height(LayerId(0), LayerId(1)),
        Nm::from_mm(0.4)
    );
    assert_eq!(
        b_fb4.via_transition_height(LayerId(1), LayerId(2)),
        Nm::from_mm(0.4)
    );
    assert_eq!(
        b_fb4.via_transition_height(LayerId(0), LayerId(3)),
        Nm::from_mm(1.2)
    );

    // Partial stackup (dielectrics present, but copper thickness missing) must fall back to board_thickness.
    let b_partial = Board::builder("fb_partial", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
        .stackup_dielectrics(vec![Nm::from_mm(0.5)])
        .board_thickness(Nm::from_mm(1.6))
        .build();
    assert_eq!(
        b_partial.via_transition_height(LayerId(0), LayerId(1)),
        Nm::from_mm(1.6)
    );

    // Disabled via DesignRules::use_height_for_length_calcs = false => always 0.
    let mut b_off = b4;
    b_off.rules.use_height_for_length_calcs = false;
    assert_eq!(
        b_off.via_transition_height(LayerId(0), LayerId(3)),
        Nm::ZERO
    );
}

#[test]
fn downward_only_intra_pair_clearance_and_pad_precedence() {
    let mut b = Board::builder("dp_clr", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(DesignRules {
        clearance: Nm::from_um(200),
        min_clearance: Some(Nm::from_um(100)),
        ..DesignRules::default()
    });
    let dp_p = b.add_net("USB_P");
    let dp_n = b.add_net("USB_N");
    let other = b.add_net("SIG");
    let pad_id = b.add_smd_circle_pad(
        "U1.1",
        Point::mm(5.0, 5.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(dp_p),
    );
    b.add_diff_pair(DiffPair {
        id: DiffPairId(1),
        name: "USB".into(),
        pos: dp_p,
        neg: dp_n,
        trace_width: Nm::from_um(200),
        coupled_gap: Nm::from_um(150),
        via_gap: Nm::from_um(250),
        intra_pair_clearance: Some(Nm::from_um(150)),
        gap_rules: vec![
            DiffPairGapRule {
                name: "tight_top".into(),
                layers: LayerSet::Single(LayerId::TOP),
                min: Some(Nm::from_um(120)),
                opt: None,
                max: Some(Nm::from_um(200)),
                severity: RuleSeverity::Error,
            },
            DiffPairGapRule {
                name: "ignored_bottom".into(),
                layers: LayerSet::Single(LayerId::BOTTOM),
                min: Some(Nm::from_um(110)),
                opt: None,
                max: None,
                severity: RuleSeverity::Ignore,
            },
        ],
        uncoupled_rules: Vec::new(),
    });
    let mut board = b.build();

    // Layer-agnostic: intra_pair_clearance reduces 200um -> 150um for mates only.
    assert_eq!(
        board.effective_clearance(Some(dp_p), Some(dp_n)),
        Nm::from_um(150)
    );
    assert_eq!(
        board.effective_clearance(Some(dp_n), Some(dp_p)),
        Nm::from_um(150)
    );
    assert_eq!(
        board.effective_clearance(Some(dp_p), Some(other)),
        Nm::from_um(200)
    );
    assert_eq!(
        board.effective_clearance(Some(other), Some(dp_p)),
        Nm::from_um(200)
    );
    assert_eq!(
        board.effective_clearance(Some(dp_n), Some(other)),
        Nm::from_um(200)
    );

    // Direct DiffPair lookup & helper methods (dense, sparse, missing).
    let dp = board.diff_pair(DiffPairId(1)).expect("dense lookup");
    assert!(dp.contains_net(dp_p));
    assert!(dp.contains_net(dp_n));
    assert!(!dp.contains_net(other));
    assert_eq!(dp.mate(dp_p), Some(dp_n));
    assert_eq!(dp.mate(dp_n), Some(dp_p));
    assert_eq!(dp.mate(other), None);
    assert!(dp.is_pair(dp_p, dp_n));
    assert!(dp.is_pair(dp_n, dp_p));
    assert!(!dp.is_pair(other, dp_p));
    assert!(!dp.is_pair(dp_n, other));
    assert_eq!(board.diff_pair(DiffPairId(99)), None);
    assert_eq!(
        board.diff_pair_for_net(dp_p).map(|d| d.id),
        Some(DiffPairId(1))
    );
    assert_eq!(
        board.diff_pair_for_net(dp_n).map(|d| d.id),
        Some(DiffPairId(1))
    );
    assert_eq!(board.diff_pair_for_net(other), None);

    // Sparse / non-contiguous DiffPairId exercises fallback `.find()` path.
    let mut b_sparse = board.clone();
    b_sparse.diff_pairs[0].id = DiffPairId(5);
    assert_eq!(
        b_sparse.diff_pair(DiffPairId(5)).map(|d| d.id),
        Some(DiffPairId(5))
    );
    assert_eq!(b_sparse.diff_pair(DiffPairId(1)), None);

    // LayerSet::All gap_rule: Error reduces effective_clearance; Ignore does NOT.
    let mut b_all_gap = board.clone();
    b_all_gap.diff_pairs[0].intra_pair_clearance = None;
    b_all_gap.diff_pairs[0].gap_rules = vec![
        DiffPairGapRule {
            name: "all_err".into(),
            layers: LayerSet::All,
            min: Some(Nm::from_um(140)),
            opt: None,
            max: None,
            severity: RuleSeverity::Error,
        },
        DiffPairGapRule {
            name: "all_ign".into(),
            layers: LayerSet::All,
            min: Some(Nm::from_um(110)),
            opt: None,
            max: None,
            severity: RuleSeverity::Ignore,
        },
    ];
    assert_eq!(
        b_all_gap.effective_clearance(Some(dp_p), Some(dp_n)),
        Nm::from_um(140)
    );

    // Layer-aware: TOP applies gap_rule min 120um; BOTTOM ignores RuleSeverity::Ignore and stays 150um.
    assert_eq!(
        board.effective_clearance_on_layer(Some(dp_p), Some(dp_n), LayerId::TOP),
        Nm::from_um(120)
    );
    assert_eq!(
        board.effective_clearance_on_layer(Some(dp_p), Some(dp_n), LayerId::BOTTOM),
        Nm::from_um(150)
    );

    // NetClearanceIndex agrees identically.
    let idx = crate::legality::NetClearanceIndex::new(&board);
    assert_eq!(
        idx.effective_clearance(Some(dp_p), Some(dp_n)),
        Nm::from_um(150)
    );
    assert_eq!(
        idx.effective_clearance_on_layer(Some(dp_p), Some(dp_n), LayerId::TOP),
        Nm::from_um(120)
    );
    assert_eq!(
        idx.effective_clearance_on_layer(Some(dp_p), Some(dp_n), LayerId::BOTTOM),
        Nm::from_um(150)
    );
    assert_eq!(
        idx.effective_clearance_on_layer(Some(dp_p), Some(other), LayerId::TOP),
        Nm::from_um(200)
    );

    // Downward-only: larger intra_pair_clearance (300um > 200um) must NOT raise clearance.
    board.diff_pairs[0].intra_pair_clearance = Some(Nm::from_um(300));
    board.diff_pairs[0].gap_rules.clear();
    assert_eq!(
        board.effective_clearance(Some(dp_p), Some(dp_n)),
        Nm::from_um(200)
    );

    // Floor clamp: intra_pair_clearance below min_clearance (50um < 100um) clamps to 100um.
    board.diff_pairs[0].intra_pair_clearance = Some(Nm::from_um(50));
    assert_eq!(
        board.effective_clearance(Some(dp_p), Some(dp_n)),
        Nm::from_um(100)
    );

    // ADR-0019 local Pad::clearance precedence preserved over intra-pair reduction.
    let pad = board.pads.iter_mut().find(|p| p.id == pad_id).unwrap();
    pad.clearance = Some(Nm::from_um(180));
    let pad_ref = board.pads.iter().find(|p| p.id == pad_id).unwrap();
    assert_eq!(
        board.effective_pad_clearance(pad_ref, Some(dp_n)),
        Nm::from_um(180)
    );
    assert_eq!(
        board.effective_pad_clearance_on_layer(pad_ref, Some(dp_n), LayerId::TOP),
        Nm::from_um(180)
    );
    assert_eq!(
        board.effective_pad_zone_clearance_on_layer(
            pad_ref,
            dp_n,
            Some(Nm::from_um(220)),
            LayerId::TOP
        ),
        Nm::from_um(180)
    );

    // Without local Pad::clearance, effective_pad_zone_clearance_on_layer applies layer-scoped
    // intra-pair clearance reduction and maxes with zone_clearance.
    let pad_mut = board.pads.iter_mut().find(|p| p.id == pad_id).unwrap();
    pad_mut.clearance = None;
    board.diff_pairs[0].intra_pair_clearance = None;
    board.diff_pairs[0].gap_rules = vec![DiffPairGapRule {
        name: "top_only".into(),
        layers: LayerSet::Single(LayerId::TOP),
        min: Some(Nm::from_um(140)),
        opt: None,
        max: None,
        severity: RuleSeverity::Error,
    }];
    let pad_ref = board.pads.iter().find(|p| p.id == pad_id).unwrap();
    assert_eq!(
        board.effective_pad_zone_clearance_on_layer(pad_ref, dp_n, None, LayerId::TOP),
        Nm::from_um(140)
    );
    assert_eq!(
        board.effective_pad_zone_clearance_on_layer(
            pad_ref,
            dp_n,
            Some(Nm::from_um(160)),
            LayerId::TOP
        ),
        Nm::from_um(160)
    );
    assert_eq!(
        board.effective_pad_zone_clearance_on_layer(pad_ref, dp_n, None, LayerId::BOTTOM),
        Nm::from_um(200)
    );
}

#[test]
fn validate_diff_pair_length_skew_and_stackup_invariants() {
    let base = || {
        let mut b = Board::builder("val", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let n1 = b.add_net("DP_P");
        let n2 = b.add_net("DP_N");
        let n3 = b.add_net("SIG");
        b.add_diff_pair(DiffPair {
            id: DiffPairId(1),
            name: "DP".into(),
            pos: n1,
            neg: n2,
            trace_width: Nm::from_um(200),
            coupled_gap: Nm::from_um(150),
            via_gap: Nm::from_um(250),
            intra_pair_clearance: None,
            gap_rules: vec![DiffPairGapRule {
                name: "gap".into(),
                layers: LayerSet::All,
                min: Some(Nm::from_um(120)),
                opt: Some(Nm::from_um(150)),
                max: Some(Nm::from_um(200)),
                severity: RuleSeverity::Error,
            }],
            uncoupled_rules: vec![DiffPairUncoupledRule {
                name: "unc".into(),
                layers: LayerSet::All,
                max: Nm::from_mm(2.0),
                severity: RuleSeverity::Error,
            }],
        });
        b.add_length_rule(LengthRule {
            name: "len".into(),
            nets: vec![n1, n2],
            layers: LayerSet::All,
            min: Some(Nm::from_mm(10.0)),
            opt: Some(Nm::from_mm(12.0)),
            max: Some(Nm::from_mm(15.0)),
            severity: RuleSeverity::Error,
        });
        b.add_skew_rule(SkewRule {
            name: "intra".into(),
            scope: SkewScope::IntraPair(DiffPairId(1)),
            layers: LayerSet::All,
            min: None,
            opt: None,
            max: Some(Nm::from_um(100)),
            severity: RuleSeverity::Error,
        });
        b.add_skew_rule(SkewRule {
            name: "grp".into(),
            scope: SkewScope::Group(vec![n1, n3]),
            layers: LayerSet::All,
            min: None,
            opt: None,
            max: Some(Nm::from_um(500)),
            severity: RuleSeverity::Warning,
        });
        b.build()
    };

    assert!(base().validate().is_ok());

    // Duplicate DiffPairId
    let mut b = base();
    b.diff_pairs.push(DiffPair {
        id: DiffPairId(1),
        name: "DUP".into(),
        pos: NetId(3),
        neg: NetId(1),
        trace_width: Nm::from_um(200),
        coupled_gap: Nm::from_um(150),
        via_gap: Nm::from_um(250),
        intra_pair_clearance: None,
        gap_rules: Vec::new(),
        uncoupled_rules: Vec::new(),
    });
    assert!(matches!(
        b.validate(),
        Err(BoardValidationError::DuplicateDiffPairId { id: DiffPairId(1) })
    ));

    // pos == neg
    let mut b = base();
    b.diff_pairs[0].neg = b.diff_pairs[0].pos;
    assert!(matches!(
        b.validate(),
        Err(BoardValidationError::DiffPairSameNet { .. })
    ));

    // Unknown net in DiffPair
    let mut b = base();
    b.diff_pairs[0].neg = NetId(99);
    assert!(matches!(
        b.validate(),
        Err(BoardValidationError::UnknownDiffPairNet { net: NetId(99), .. })
    ));

    // Net in multiple DiffPairs
    let mut b = base();
    b.diff_pairs.push(DiffPair {
        id: DiffPairId(2),
        name: "OVERLAP".into(),
        pos: NetId(1),
        neg: NetId(3),
        trace_width: Nm::from_um(200),
        coupled_gap: Nm::from_um(150),
        via_gap: Nm::from_um(250),
        intra_pair_clearance: None,
        gap_rules: Vec::new(),
        uncoupled_rules: Vec::new(),
    });
    assert!(matches!(
        b.validate(),
        Err(BoardValidationError::NetInMultipleDiffPairs { net: NetId(1), .. })
    ));

    // Non-positive target
    let mut b = base();
    b.diff_pairs[0].coupled_gap = Nm::ZERO;
    assert!(matches!(
        b.validate(),
        Err(BoardValidationError::InvalidDiffPairRule { .. })
    ));

    // min > opt on gap rule
    let mut b = base();
    b.diff_pairs[0].gap_rules[0].min = Some(Nm::from_um(180));
    assert!(matches!(
        b.validate(),
        Err(BoardValidationError::InvalidDiffPairRule { .. })
    ));

    // LengthRule min > max
    let mut b = base();
    b.length_rules[0].min = Some(Nm::from_mm(20.0));
    assert!(matches!(
        b.validate(),
        Err(BoardValidationError::InvalidLengthRuleBounds { .. })
    ));

    // SkewScope::Group with < 2 nets or duplicate nets
    let mut b = base();
    b.skew_rules[1].scope = SkewScope::Group(vec![NetId(1)]);
    assert!(matches!(
        b.validate(),
        Err(BoardValidationError::InvalidSkewRuleGroup { .. })
    ));
    b.skew_rules[1].scope = SkewScope::Group(vec![NetId(1), NetId(1)]);
    assert!(matches!(
        b.validate(),
        Err(BoardValidationError::InvalidSkewRuleGroup { .. })
    ));

    // Unknown DiffPairId in SkewScope::IntraPair
    let mut b = base();
    b.skew_rules[0].scope = SkewScope::IntraPair(DiffPairId(99));
    assert!(matches!(
        b.validate(),
        Err(BoardValidationError::UnknownSkewRuleDiffPair { .. })
    ));

    // stackup_dielectrics length mismatch
    let mut b = base();
    b.stackup_dielectrics = vec![Nm::from_mm(0.5), Nm::from_mm(0.5)];
    assert!(matches!(
        b.validate(),
        Err(BoardValidationError::InvalidStackupDielectricsLength {
            found: 2,
            expected: 1
        })
    ));

    // Boundary tests for layer thickness, dielectrics, board_thickness, pad die_length,
    // intra_pair_clearance, uncoupled max, and validate_min_opt_max.
    let mut b = base();
    b.layers[0].thickness = Some(Nm::from_um(35));
    b.stackup_dielectrics = vec![Nm::ZERO];
    b.board_thickness = Some(Nm::from_mm(1.6));
    b.diff_pairs[0].intra_pair_clearance = Some(Nm::ZERO);
    b.diff_pairs[0].uncoupled_rules[0].max = Nm::ZERO;
    b.diff_pairs[0].gap_rules[0].min = Some(Nm::ZERO);
    b.diff_pairs[0].gap_rules[0].opt = Some(Nm::ZERO);
    b.diff_pairs[0].gap_rules[0].max = Some(Nm::ZERO);
    assert!(b.validate().is_ok());

    b.layers[0].thickness = Some(Nm::ZERO);
    assert!(matches!(
        b.validate(),
        Err(BoardValidationError::InvalidLayerThickness { .. })
    ));

    let mut b = base();
    b.stackup_dielectrics = vec![Nm(-1)];
    assert!(matches!(
        b.validate(),
        Err(BoardValidationError::InvalidStackupDielectric { .. })
    ));

    let mut b = base();
    b.board_thickness = Some(Nm::ZERO);
    assert!(matches!(
        b.validate(),
        Err(BoardValidationError::InvalidBoardThickness { .. })
    ));

    let mut b = base();
    b.pads.push(Pad {
        id: PadId(1),
        name: "P1".into(),
        identity: None,
        property: PadProperty::None,
        mask_layers: PadMaskSides::default(),
        position: Point::mm(5.0, 5.0),
        copper_offset: Point::ORIGIN,
        shape: PadShape::Circle {
            diameter: Nm::from_mm(1.0),
        },
        rotation_mdeg: 0,
        layers: LayerSet::Single(LayerId::TOP),
        net: Some(NetId(1)),
        drill: None,
        zone_connect: None,
        clearance: None,
        die_length: Nm(-1),
        remove_unused_layers: false,
        keep_end_layers: false,
    });
    assert!(matches!(
        b.validate(),
        Err(BoardValidationError::InvalidPadDieLength { .. })
    ));

    let mut b = base();
    b.diff_pairs[0].intra_pair_clearance = Some(Nm(-1));
    assert!(matches!(
        b.validate(),
        Err(BoardValidationError::InvalidDiffPairRule { .. })
    ));

    let mut b = base();
    b.diff_pairs[0].uncoupled_rules[0].max = Nm(-1);
    assert!(matches!(
        b.validate(),
        Err(BoardValidationError::InvalidDiffPairRule { .. })
    ));

    // validate_min_opt_max negative and ordering boundaries
    for (min, opt, max) in [
        (Some(Nm(-1)), None, None),
        (None, Some(Nm(-1)), None),
        (None, None, Some(Nm(-1))),
        (None, Some(Nm(200)), Some(Nm(100))),
        (Some(Nm(200)), None, Some(Nm(100))),
    ] {
        let mut b = base();
        b.length_rules[0].min = min;
        b.length_rules[0].opt = opt;
        b.length_rules[0].max = max;
        assert!(
            matches!(
                b.validate(),
                Err(BoardValidationError::InvalidLengthRuleBounds { .. })
            ),
            "expected InvalidLengthRuleBounds for ({min:?}, {opt:?}, {max:?})"
        );
    }
    // Equal min == opt == max > 0 is valid
    let mut b = base();
    b.length_rules[0].min = Some(Nm(100));
    b.length_rules[0].opt = Some(Nm(100));
    b.length_rules[0].max = Some(Nm(100));
    assert!(b.validate().is_ok());
}
