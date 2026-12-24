use pcb_core::{Board, LayerId, LayerSet, Nm, Point, Rect};

/// A named canonical routing test scenario.
#[derive(Clone, Debug)]
pub struct Scenario {
    pub id: &'static str,
    pub description: &'static str,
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

/// Return the full canonical progression of routing scenarios.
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
