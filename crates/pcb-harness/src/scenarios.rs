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

    b.add_smd_circle_pad("C1", Point::mm(3.0, 9.0), Nm::from_mm(1.0), LayerId::TOP, Some(clk));
    b.add_smd_circle_pad("C2", Point::mm(12.0, 15.0), Nm::from_mm(1.0), LayerId::TOP, Some(clk));
    b.add_smd_circle_pad("C3", Point::mm(12.0, 3.0), Nm::from_mm(1.0), LayerId::TOP, Some(clk));
    b.add_smd_circle_pad("C4", Point::mm(21.0, 9.0), Nm::from_mm(1.0), LayerId::TOP, Some(clk));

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

    b.add_smd_circle_pad("A1", Point::mm(3.0, 9.0), Nm::from_mm(1.0), LayerId::TOP, Some(n1));
    b.add_smd_circle_pad("A2", Point::mm(23.0, 9.0), Nm::from_mm(1.0), LayerId::TOP, Some(n1));
    b.add_smd_circle_pad("B1", Point::mm(3.0, 5.0), Nm::from_mm(1.0), LayerId::TOP, Some(n2));
    b.add_smd_circle_pad("B2", Point::mm(23.0, 5.0), Nm::from_mm(1.0), LayerId::TOP, Some(n2));

    // Leave a 2.0 mm vertical gap between y=6.0 and y=8.0 across all layers.
    b.add_keepout("WALL_TOP", Rect::from_mm(11.0, 8.0, 15.0, 13.8), LayerSet::All);
    b.add_keepout("WALL_BOT", Rect::from_mm(11.0, 0.2, 15.0, 6.0), LayerSet::All);

    Scenario {
        id: "tight_channel",
        description: "Two nets forced through a 2.0 mm keepout channel.",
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
    ]
}
