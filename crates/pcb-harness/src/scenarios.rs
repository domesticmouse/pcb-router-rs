use pcb_core::{
    Board, KeepoutRestrictions, Layer, LayerId, LayerRole, LayerSet, Nm, PadConnection, PadShape,
    Point, Polygon, Rect, ZoneOutline,
};

/// A named canonical routing test scenario.
#[derive(Clone, Debug)]
pub struct Scenario {
    /// Unique stable scenario identifier used in reports and SVG filenames.
    pub id: &'static str,
    /// Short human-readable description of what the scenario exercises.
    pub description: &'static str,
    /// Constructed `pcb-core` board ready to pass to a `Router`.
    pub board: Board,
}

/// 1. Baseline sanity check: two SMD pads on F.Cu with a clear line of sight.
pub fn direct_two_pad() -> Scenario {
    let mut b = Board::builder("direct_two_pad", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
    let n1 = b.add_net("SIG1");
    b.add_smd_circle_pad(
        "J1.1",
        Point::mm(3.0, 5.0),
        Nm::from_mm(1.2),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "J2.1",
        Point::mm(17.0, 5.0),
        Nm::from_mm(1.2),
        LayerId::TOP,
        Some(n1),
    );
    Scenario {
        id: "direct_two_pad",
        description: "Two unobstructed SMD pads on F.Cu.",
        board: b.build(),
    }
}

/// 2. Single-layer obstacle avoidance: a full-stackup keepout blocks the direct path.
pub fn obstacle_detour() -> Scenario {
    let mut b = Board::builder("obstacle_detour", Rect::from_mm(0.0, 0.0, 24.0, 14.0));
    let n1 = b.add_net("SIG1");
    b.add_smd_circle_pad(
        "U1.1",
        Point::mm(3.0, 7.0),
        Nm::from_mm(1.2),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "U2.1",
        Point::mm(21.0, 7.0),
        Nm::from_mm(1.2),
        LayerId::TOP,
        Some(n1),
    );
    b.add_keepout("MOUNT", Rect::from_mm(10.0, 4.0, 14.0, 10.0), LayerSet::All);
    Scenario {
        id: "obstacle_detour",
        description: "Single net forced to detour around an all-layer keepout.",
        board: b.build(),
    }
}

/// Crossing pair: two orthogonal nets whose pads sit near the board perimeter,
/// requiring multi-layer routing across F.Cu and B.Cu.
pub fn crossing_pair() -> Scenario {
    let mut b = Board::builder("crossing_pair", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let horiz = b.add_net("HORIZ");
    let vert = b.add_net("VERT");

    // Place through-hole pads close to opposite edges so detours around the
    // outside are blocked by edge clearance and a via bridge is required.
    b.add_tht_pad(
        "L1",
        Point::mm(1.5, 10.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(horiz),
    );
    b.add_tht_pad(
        "R1",
        Point::mm(18.5, 10.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(horiz),
    );
    b.add_tht_pad(
        "B1",
        Point::mm(10.0, 1.5),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(vert),
    );
    b.add_tht_pad(
        "T1",
        Point::mm(10.0, 18.5),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(vert),
    );

    Scenario {
        id: "crossing_pair",
        description: "Two crossing perimeter nets requiring a multi-layer via transition.",
        board: b.build(),
    }
}

/// 4. Multi-pin net: 4-pin clock tree interleaved with a crossing data net.
pub fn multi_pin_net() -> Scenario {
    let mut b = Board::builder("multi_pin_net", Rect::from_mm(0.0, 0.0, 24.0, 18.0));
    let clk = b.add_net("CLK");
    let data = b.add_net("DATA");

    b.add_smd_circle_pad(
        "C1",
        Point::mm(3.0, 9.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(clk),
    );
    b.add_smd_circle_pad(
        "C2",
        Point::mm(12.0, 15.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(clk),
    );
    b.add_smd_circle_pad(
        "C3",
        Point::mm(12.0, 3.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(clk),
    );
    b.add_smd_circle_pad(
        "C4",
        Point::mm(21.0, 9.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(clk),
    );

    b.add_smd_rect_pad(
        "D1",
        Point::mm(6.0, 15.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(data),
    );
    b.add_smd_rect_pad(
        "D2",
        Point::mm(18.0, 3.0),
        Nm::from_mm(1.2),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(data),
    );

    Scenario {
        id: "multi_pin_net",
        description: "4-pin star/tree net interleaved with a diagonal 2-pin net.",
        board: b.build(),
    }
}

/// Parallel bus with a swap: 4 nets between two vertical headers, with two lines
/// swapped to exercise congestion negotiation and via placement.
pub fn parallel_bus() -> Scenario {
    let mut b = Board::builder("parallel_bus", Rect::from_mm(0.0, 0.0, 28.0, 18.0));
    let d0 = b.add_net("D0");
    let d1 = b.add_net("D1");
    let d2 = b.add_net("D2");
    let d3 = b.add_net("D3");

    let left_nets = [d0, d1, d2, d3];
    // Swap D1 and D2 on the right header so routers must negotiate a crossing.
    let right_nets = [d0, d2, d1, d3];

    for (i, &net) in left_nets.iter().enumerate() {
        let y = 3.0 + (i as f64) * 4.0;
        b.add_smd_rect_pad(
            format!("L.{i}"),
            Point::mm(3.0, y),
            Nm::from_mm(1.4),
            Nm::from_mm(0.9),
            LayerId::TOP,
            Some(net),
        );
    }
    for (i, &net) in right_nets.iter().enumerate() {
        let y = 3.0 + (i as f64) * 4.0;
        b.add_smd_rect_pad(
            format!("R.{i}"),
            Point::mm(25.0, y),
            Nm::from_mm(1.4),
            Nm::from_mm(0.9),
            LayerId::TOP,
            Some(net),
        );
    }

    Scenario {
        id: "parallel_bus",
        description: "4-bit parallel bus with an internal lane swap.",
        board: b.build(),
    }
}

/// 6. Tight clearance channel: two nets must thread through a narrow gap between two keepouts.
pub fn tight_channel() -> Scenario {
    let mut b = Board::builder("tight_channel", Rect::from_mm(0.0, 0.0, 26.0, 14.0));
    let n1 = b.add_net("CH_A");
    let n2 = b.add_net("CH_B");

    b.add_smd_circle_pad(
        "A1",
        Point::mm(3.0, 9.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "A2",
        Point::mm(23.0, 9.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "B1",
        Point::mm(3.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n2),
    );
    b.add_smd_circle_pad(
        "B2",
        Point::mm(23.0, 5.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(n2),
    );

    // Leave a 2.0 mm vertical gap between y=6.0 and y=8.0 across all layers.
    b.add_keepout(
        "WALL_TOP",
        Rect::from_mm(11.0, 8.0, 15.0, 13.8),
        LayerSet::All,
    );
    b.add_keepout(
        "WALL_BOT",
        Rect::from_mm(11.0, 0.2, 15.0, 6.0),
        LayerSet::All,
    );

    Scenario {
        id: "tight_channel",
        description: "Two nets forced through a 2.0 mm keepout channel.",
        board: b.build(),
    }
}

/// Off-grid 50 mil (1.27 mm) SMD headers with a lane swap, testing off-grid pad
/// entry stubs and no-via-in-pad dog-boning.
pub fn offgrid_smd_header() -> Scenario {
    let mut b = Board::builder("offgrid_smd_header", Rect::from_mm(0.0, 0.0, 26.0, 16.0));
    let nets = [
        b.add_net("SPI_CS"),
        b.add_net("SPI_SCK"),
        b.add_net("SPI_MOSI"),
        b.add_net("SPI_MISO"),
    ];
    let right_order = [nets[0], nets[2], nets[1], nets[3]];

    let pitch = 1.27;
    for (i, &net) in nets.iter().enumerate() {
        b.add_smd_rect_pad(
            format!("J1.{}", i + 1),
            Point::mm(3.13, 4.0 + (i as f64) * pitch),
            Nm::from_um(900),
            Nm::from_um(650),
            LayerId::TOP,
            Some(net),
        );
    }
    for (i, &net) in right_order.iter().enumerate() {
        b.add_smd_rect_pad(
            format!("J2.{}", i + 1),
            Point::mm(22.87, 8.19 + (i as f64) * pitch),
            Nm::from_um(900),
            Nm::from_um(650),
            LayerId::TOP,
            Some(net),
        );
    }

    Scenario {
        id: "offgrid_smd_header",
        description: "50 mil (1.27 mm) off-grid SMD headers with a swapped signal pair.",
        board: b.build(),
    }
}

/// 3x3 SMD BGA escape fanout: all 9 balls connect to perimeter pads, forcing the
/// trapped center ball to dog-bone out to a via (without via-in-pad) onto B.Cu.
pub fn bga_escape_3x3() -> Scenario {
    let mut b = Board::builder("bga_escape_3x3", Rect::from_mm(0.0, 0.0, 26.0, 22.0));
    // 1.5 mm pitch with 0.90 mm balls leaves a 0.60 mm orthogonal gap (< 0.65 mm
    // trace + 2*clearance), forcing center ball B2 to dog-bone diagonally to an
    // interstitial via and escape on B.Cu without via-in-pad.
    let ball_d = Nm::from_um(900);
    let edge_d = Nm::from_mm(1.0);

    let balls: [(&str, f64, f64, f64, f64); 9] = [
        ("A1", 11.5, 12.5, 3.0, 17.0),
        ("A2", 13.0, 12.5, 13.0, 19.5),
        ("A3", 14.5, 12.5, 23.0, 17.0),
        ("B1", 11.5, 11.0, 3.0, 11.0),
        ("B2", 13.0, 11.0, 13.0, 2.5), // Trapped center ball -> dog-bone via to B.Cu
        ("B3", 14.5, 11.0, 23.0, 11.0),
        ("C1", 11.5, 9.5, 3.0, 5.0),
        ("C2", 13.0, 9.5, 18.0, 2.5),
        ("C3", 14.5, 9.5, 23.0, 5.0),
    ];

    for (name, bx, by, ex, ey) in balls {
        let net = b.add_net(format!("BGA_{name}"));
        b.add_smd_circle_pad(name, Point::mm(bx, by), ball_d, LayerId::TOP, Some(net));
        b.add_smd_circle_pad(
            format!("P_{name}"),
            Point::mm(ex, ey),
            edge_d,
            LayerId::TOP,
            Some(net),
        );
    }

    Scenario {
        id: "bga_escape_3x3",
        description: "3x3 SMD BGA fanout requiring interstitial dog-bone escape for center ball B2.",
        board: b.build(),
    }
}

/// 4-layer shuffled crossbar: 6 SMD nets reversed end-to-end (15 pairwise crossings)
/// across F.Cu, In1.Cu, In2.Cu, and B.Cu.
pub fn four_layer_crossbar() -> Scenario {
    let mut b =
        Board::builder("four_layer_crossbar", Rect::from_mm(0.0, 0.0, 30.0, 22.0)).layers(4);
    let nets: Vec<_> = (0..6).map(|i| b.add_net(format!("X{i}"))).collect();

    for (i, &net) in nets.iter().enumerate() {
        let y = 3.5 + (i as f64) * 3.0;
        b.add_smd_rect_pad(
            format!("L.{i}"),
            Point::mm(3.0, y),
            Nm::from_mm(1.2),
            Nm::from_um(800),
            LayerId::TOP,
            Some(net),
        );
    }
    for (i, &net) in nets.iter().rev().enumerate() {
        let y = 3.5 + (i as f64) * 3.0;
        b.add_smd_rect_pad(
            format!("R.{i}"),
            Point::mm(27.0, y),
            Nm::from_mm(1.2),
            Nm::from_um(800),
            LayerId::TOP,
            Some(net),
        );
    }

    Scenario {
        id: "four_layer_crossbar",
        description: "6-net full-reversal crossbar across 4 copper layers (F.Cu, In1.Cu, In2.Cu, B.Cu).",
        board: b.build(),
    }
}

/// Return the full canonical progression of un-poured core routing scenarios.
pub fn all_scenarios() -> Vec<Scenario> {
    vec![
        direct_two_pad(),
        obstacle_detour(),
        crossing_pair(),
        multi_pin_net(),
        parallel_bus(),
        tight_channel(),
        offgrid_smd_header(),
        bga_escape_3x3(),
        four_layer_crossbar(),
    ]
}

/// 10 (Pour 1). Single-layer `B.Cu` `GND` pour with `Thermal` default, a `Solid` THT
/// override, a `B.Cu` copper-pour **Keepout**, and an NPTH mechanical drill **Anti-Pad**.
pub fn single_layer_pour_thermals() -> Scenario {
    let mut b = Board::builder(
        "single_layer_pour_thermals",
        Rect::from_mm(0.0, 0.0, 24.0, 16.0),
    );
    let gnd = b.add_net("GND");
    let sig = b.add_net("SIG1");

    // GND THT pads: two default Thermal, one Solid override.
    b.add_tht_pad(
        "G1",
        Point::mm(4.0, 4.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(gnd),
    );
    b.add_tht_pad(
        "G2",
        Point::mm(20.0, 4.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(gnd),
    );
    b.add_tht_pad(
        "G3",
        Point::mm(12.0, 12.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(gnd),
    );

    // Signal net on F.Cu.
    b.add_smd_circle_pad(
        "S1",
        Point::mm(4.0, 12.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(sig),
    );
    b.add_smd_circle_pad(
        "S2",
        Point::mm(20.0, 12.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(sig),
    );

    // NPTH mounting hole (creates Anti-Pad in B.Cu pour).
    b.add_pad(
        "MTG1",
        Point::mm(16.0, 8.0),
        PadShape::Circle {
            diameter: Nm::from_mm(2.0),
        },
        0,
        LayerSet::All,
        None,
        Some(pcb_core::DrillShape::Circle(Nm::from_mm(2.0))),
    );

    // Copper-pour-only Keepout on B.Cu.
    b.add_keepout_with_restrictions(
        "POUR_KO",
        Rect::from_mm(8.0, 2.0, 11.0, 6.0),
        LayerSet::Single(LayerId::BOTTOM),
        KeepoutRestrictions {
            tracks: false,
            vias: false,
            copper_pours: true,
        },
    );

    let mut zone = ZoneOutline::new(
        gnd,
        LayerId::BOTTOM,
        Polygon::from_rect(Rect::from_mm(0.5, 0.5, 23.5, 15.5)),
        Nm::from_um(250),
    );
    zone.pad_connection = PadConnection::Thermal;
    b.add_zone_outline(zone);

    let mut board = b.build();
    if let Some(p) = board.pads.iter_mut().find(|p| p.name == "G3") {
        p.zone_connect = Some(PadConnection::Solid);
    }

    Scenario {
        id: "single_layer_pour_thermals",
        description: "2-layer board with B.Cu GND pour (Thermal default + Solid THT override, Keepout, NPTH Anti-Pad).",
        board,
    }
}

/// 11 (Pour 2). Dual-sided `GND` pour (`F.Cu` + `B.Cu`) where vertical `F.Cu` signal traces
/// bisect the `F.Cu` pour, requiring **Stitching Vias** through `B.Cu`.
pub fn two_layer_gnd_stitching() -> Scenario {
    let mut b = Board::builder(
        "two_layer_gnd_stitching",
        Rect::from_mm(0.0, 0.0, 26.0, 18.0),
    );
    let gnd = b.add_net("GND");
    let s1 = b.add_net("SIG_A");
    let s2 = b.add_net("SIG_B");

    // Two F.Cu SMD GND pads separated by the vertical signal bus.
    b.add_smd_circle_pad(
        "G_L",
        Point::mm(4.0, 9.0),
        Nm::from_mm(1.2),
        LayerId::TOP,
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "G_R",
        Point::mm(22.0, 9.0),
        Nm::from_mm(1.2),
        LayerId::TOP,
        Some(gnd),
    );

    // Vertical F.Cu signal traces close to the top and bottom board edges bisect F.Cu GND pour.
    b.add_smd_circle_pad(
        "A1",
        Point::mm(12.0, 1.5),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(s1),
    );
    b.add_smd_circle_pad(
        "A2",
        Point::mm(12.0, 16.5),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(s1),
    );
    b.add_smd_circle_pad(
        "B1",
        Point::mm(14.0, 1.5),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(s2),
    );
    b.add_smd_circle_pad(
        "B2",
        Point::mm(14.0, 16.5),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(s2),
    );

    let full_rect = Polygon::from_rect(Rect::from_mm(0.5, 0.5, 25.5, 17.5));
    b.add_zone(gnd, LayerId::TOP, full_rect.clone(), Nm::from_um(250));
    b.add_zone(gnd, LayerId::BOTTOM, full_rect, Nm::from_um(250));

    Scenario {
        id: "two_layer_gnd_stitching",
        description: "Dual-sided GND pour where F.Cu signal traces bisect F.Cu, requiring Stitching Vias through B.Cu.",
        board: b.build(),
    }
}

/// 12 (Pour 3). Dual-sided `GND` pour where an `F.Cu` SMD `GND` pad is boxed in by signal
/// traces, exercising Tier 1 dog-bone -> Tier 2 pour-aware fallback -> Tier 3 bounded R&R.
pub fn two_layer_stranded_pad_recovery() -> Scenario {
    let mut b = Board::builder(
        "two_layer_stranded_pad_recovery",
        Rect::from_mm(0.0, 0.0, 26.0, 18.0),
    );
    let gnd = b.add_net("GND");
    let top_bus = b.add_net("BUS_TOP");
    let bot_bus = b.add_net("BUS_BOT");
    let left_bus = b.add_net("BUS_LEFT");
    let right_bus = b.add_net("BUS_RIGHT");

    // Outer GND pads connected directly to pours.
    b.add_tht_pad(
        "G_L",
        Point::mm(3.5, 9.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(gnd),
    );
    b.add_tht_pad(
        "G_R",
        Point::mm(22.5, 9.0),
        Nm::from_mm(1.4),
        Nm::from_mm(0.7),
        Some(gnd),
    );

    // Boxed-in F.Cu SMD GND pad at center (13.0, 9.0).
    b.add_smd_circle_pad(
        "G_BOX",
        Point::mm(13.0, 9.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        Some(gnd),
    );

    // Four non-crossing F.Cu signal nets with 0.40 mm corner gaps (>= 0.20 mm DRC clearance,
    // < 0.75 mm pour clearance), completely sealing G_BOX off from the F.Cu GND pour.
    b.add_smd_circle_pad(
        "T1",
        Point::mm(11.75, 10.75),
        Nm::from_um(800),
        LayerId::TOP,
        Some(top_bus),
    );
    b.add_smd_circle_pad(
        "T2",
        Point::mm(14.25, 10.75),
        Nm::from_um(800),
        LayerId::TOP,
        Some(top_bus),
    );
    b.add_smd_circle_pad(
        "D1",
        Point::mm(11.75, 7.25),
        Nm::from_um(800),
        LayerId::TOP,
        Some(bot_bus),
    );
    b.add_smd_circle_pad(
        "D2",
        Point::mm(14.25, 7.25),
        Nm::from_um(800),
        LayerId::TOP,
        Some(bot_bus),
    );
    b.add_smd_circle_pad(
        "L1",
        Point::mm(10.90, 9.90),
        Nm::from_um(800),
        LayerId::TOP,
        Some(left_bus),
    );
    b.add_smd_circle_pad(
        "L2",
        Point::mm(10.90, 8.10),
        Nm::from_um(800),
        LayerId::TOP,
        Some(left_bus),
    );
    b.add_smd_circle_pad(
        "R1",
        Point::mm(15.10, 9.90),
        Nm::from_um(800),
        LayerId::TOP,
        Some(right_bus),
    );
    b.add_smd_circle_pad(
        "R2",
        Point::mm(15.10, 8.10),
        Nm::from_um(800),
        LayerId::TOP,
        Some(right_bus),
    );

    // Keepout under the boxed-in pad on B.Cu (copper pours only) so G_BOX cannot connect
    // without escaping via recovery trace/via.
    b.add_keepout_with_restrictions(
        "UNDER_BOX_KO",
        Rect::from_mm(10.5, 7.0, 15.5, 11.0),
        LayerSet::Single(LayerId::BOTTOM),
        KeepoutRestrictions {
            tracks: false,
            vias: false,
            copper_pours: true,
        },
    );

    let full_rect = Polygon::from_rect(Rect::from_mm(0.5, 0.5, 25.5, 17.5));
    b.add_zone(gnd, LayerId::TOP, full_rect.clone(), Nm::from_um(250));
    b.add_zone(gnd, LayerId::BOTTOM, full_rect, Nm::from_um(250));

    Scenario {
        id: "two_layer_stranded_pad_recovery",
        description: "Dual-sided GND pour with a boxed-in F.Cu SMD GND pad rescued by Tier 1-3 recovery.",
        board: b.build(),
    }
}

/// 13 (Pour 4). 4-layer board (`F.Cu` Signal, `In1.Cu` **Power Layer** with `GND` **Copper Plane**,
/// `In2.Cu` Signal, `B.Cu` Signal) with outer SMD `GND` pads and crossing signals.
pub fn four_layer_inner_gnd_plane() -> Scenario {
    let mut b = Board::builder(
        "four_layer_inner_gnd_plane",
        Rect::from_mm(0.0, 0.0, 28.0, 20.0),
    )
    .custom_layers(vec![
        Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
        Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
        Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Signal),
        Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
    ]);
    let gnd = b.add_net("GND");
    let sig_a = b.add_net("SIG_A");
    let sig_b = b.add_net("SIG_B");
    let sig_c = b.add_net("SIG_C");

    // Outer-layer SMD GND pads (F.Cu and B.Cu) fanned out to In1.Cu before signal routing.
    b.add_smd_circle_pad(
        "G_F1",
        Point::mm(4.0, 10.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "G_F2",
        Point::mm(24.0, 10.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "G_B1",
        Point::mm(14.0, 16.0),
        Nm::from_mm(1.0),
        LayerId(3),
        Some(gnd),
    );

    // Crossing signals on F.Cu (must route on Signal layers without leaking onto In1.Cu).
    b.add_smd_circle_pad(
        "A1",
        Point::mm(4.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(sig_a),
    );
    b.add_smd_circle_pad(
        "A2",
        Point::mm(24.0, 15.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(sig_a),
    );
    b.add_smd_circle_pad(
        "B1",
        Point::mm(4.0, 15.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(sig_b),
    );
    b.add_smd_circle_pad(
        "B2",
        Point::mm(24.0, 5.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(sig_b),
    );
    b.add_smd_circle_pad(
        "C1",
        Point::mm(8.0, 10.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(sig_c),
    );
    b.add_smd_circle_pad(
        "C2",
        Point::mm(20.0, 10.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(sig_c),
    );

    b.add_zone(
        gnd,
        LayerId(1),
        Polygon::from_rect(Rect::from_mm(0.5, 0.5, 27.5, 19.5)),
        Nm::from_um(250),
    );

    Scenario {
        id: "four_layer_inner_gnd_plane",
        description: "4-layer board with dedicated In1.Cu GND Power Layer, outer SMD GND fanout, and crossing signals.",
        board: b.build(),
    }
}

/// 14 (Pour 5). 4-layer board with `In1.Cu` `GND` **Copper Plane** and `In2.Cu` **Split Plane**
/// (`+3V3` priority 0, `+5V` priority 1 overlapping, plus one out-of-zone `+3V3` SMD pad).
pub fn four_layer_split_power_plane() -> Scenario {
    let mut b = Board::builder(
        "four_layer_split_power_plane",
        Rect::from_mm(0.0, 0.0, 30.0, 20.0),
    )
    .custom_layers(vec![
        Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
        Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
        Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Power),
        Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
    ]);
    let gnd = b.add_net("GND");
    let v33 = b.add_net("+3V3");
    let v5 = b.add_net("+5V");
    let sig = b.add_net("SIG1");

    // GND outer SMD pads.
    b.add_smd_circle_pad(
        "G1",
        Point::mm(4.0, 4.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "G2",
        Point::mm(26.0, 4.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(gnd),
    );

    // +3V3: two in-zone SMD pads + one out-of-zone SMD pad (sitting over +5V on the right).
    b.add_smd_circle_pad(
        "V33_1",
        Point::mm(4.0, 10.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(v33),
    );
    b.add_smd_circle_pad(
        "V33_2",
        Point::mm(8.0, 14.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(v33),
    );
    b.add_smd_circle_pad(
        "V33_OUT",
        Point::mm(24.0, 14.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(v33),
    );

    // +5V: one pad inside the overlap region (16, 10) and one on the right (26, 10).
    b.add_smd_circle_pad(
        "V5_OVERLAP",
        Point::mm(16.0, 10.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(v5),
    );
    b.add_smd_circle_pad(
        "V5_R",
        Point::mm(26.0, 10.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(v5),
    );

    // Signal net on F.Cu.
    b.add_smd_circle_pad(
        "S1",
        Point::mm(4.0, 17.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(sig),
    );
    b.add_smd_circle_pad(
        "S2",
        Point::mm(26.0, 17.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(sig),
    );

    // In1.Cu: unbroken GND Copper Plane.
    b.add_zone(
        gnd,
        LayerId(1),
        Polygon::from_rect(Rect::from_mm(0.5, 0.5, 29.5, 19.5)),
        Nm::from_um(250),
    );

    // In2.Cu: Split Plane — +3V3 priority 0 (x: 0.5..20.0), +5V priority 1 (x: 12.0..29.5).
    let mut z33 = ZoneOutline::new(
        v33,
        LayerId(2),
        Polygon::from_rect(Rect::from_mm(0.5, 0.5, 20.0, 19.5)),
        Nm::from_um(250),
    );
    z33.priority = 0;
    b.add_zone_outline(z33);

    let mut z5 = ZoneOutline::new(
        v5,
        LayerId(2),
        Polygon::from_rect(Rect::from_mm(12.0, 0.5, 29.5, 19.5)),
        Nm::from_um(250),
    );
    z5.priority = 1;
    b.add_zone_outline(z5);

    Scenario {
        id: "four_layer_split_power_plane",
        description: "4-layer board with In1.Cu GND plane and In2.Cu Split Plane (+3V3 prio 0, +5V prio 1 overlapping + out-of-zone +3V3 pad).",
        board: b.build(),
    }
}

/// 15 (Pour 6). 4-layer board with a dense row of signal **Through-Vias** / THT pads piercing
/// an inner `Power` plane (`In1.Cu`), verifying the plane remains a single connected polygon.
pub fn four_layer_antipad_web_stress() -> Scenario {
    let mut b = Board::builder(
        "four_layer_antipad_web_stress",
        Rect::from_mm(0.0, 0.0, 28.0, 20.0),
    )
    .custom_layers(vec![
        Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
        Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
        Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Signal),
        Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
    ]);
    let gnd = b.add_net("GND");

    // GND SMD pads on left and right sides so In1.Cu GND must stay continuous across the middle.
    b.add_smd_circle_pad(
        "G_L",
        Point::mm(3.0, 10.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(gnd),
    );
    b.add_smd_circle_pad(
        "G_R",
        Point::mm(25.0, 10.0),
        Nm::from_mm(1.0),
        LayerId(0),
        Some(gnd),
    );

    // 5 horizontal signal nets transitioning from F.Cu (left) to B.Cu (right), piercing In1.Cu
    // with Through-Vias, plus a pair of THT pads near the center row.
    for i in 0..5 {
        let sig = b.add_net(format!("BUS_{i}"));
        let y = 3.5 + (i as f64) * 3.25;
        b.add_smd_circle_pad(
            format!("L_{i}"),
            Point::mm(6.5, y),
            Nm::from_um(900),
            LayerId(0),
            Some(sig),
        );
        b.add_smd_circle_pad(
            format!("R_{i}"),
            Point::mm(21.5, y),
            Nm::from_um(900),
            LayerId(3),
            Some(sig),
        );
    }

    // Two THT signal pads near the center column piercing In1.Cu.
    let tht_net = b.add_net("THT_SIG");
    b.add_tht_pad(
        "T1",
        Point::mm(14.0, 5.2),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(tht_net),
    );
    b.add_tht_pad(
        "T2",
        Point::mm(14.0, 14.8),
        Nm::from_mm(1.2),
        Nm::from_mm(0.6),
        Some(tht_net),
    );

    b.add_zone(
        gnd,
        LayerId(1),
        Polygon::from_rect(Rect::from_mm(0.5, 0.5, 27.5, 19.5)),
        Nm::from_um(250),
    );

    Scenario {
        id: "four_layer_antipad_web_stress",
        description: "4-layer board with dense signal Through-Vias and THT pads piercing In1.Cu GND Power Layer.",
        board: b.build(),
    }
}

/// Return the canonical copper-pour routing scenarios (kept separate from `all_scenarios()`).
pub fn pour_scenarios() -> Vec<Scenario> {
    vec![
        single_layer_pour_thermals(),
        two_layer_gnd_stitching(),
        two_layer_stranded_pad_recovery(),
        four_layer_inner_gnd_plane(),
        four_layer_split_power_plane(),
        four_layer_antipad_web_stress(),
    ]
}
