//! Property-based tests for `pcb-pour` verifying randomized simple-outline
//! `FilledPolygon` validity and clearance invariants.
//!
//! All tests use the `prop_pour_` prefix so they can be targeted or skipped
//! selectively (e.g. under `cargo-mutants`). Inputs are kept small and simple
//! so each case runs quickly even at `opt-level = 0`.

use pcb_core::distance::{
    indexed_filled_polygon_overlaps_keepout_nm,
    indexed_filled_polygon_to_board_margin_closest_within_nm,
    pad_to_indexed_filled_polygon_closest_within_nm,
    segment_to_indexed_filled_polygon_closest_within_nm,
};
use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::{
    Board, IslandRemoval, Keepout, KeepoutRestrictions, LayerId, LayerSet, Nm, PadConnection,
    Point, Polygon, Rect, RoutingSolution, Track, ZoneOutline,
};
use pcb_drc::check_drc;
use pcb_pour::fill_zones;
use proptest::prelude::*;

fn rect_poly(r: Rect) -> Polygon {
    Polygon::from_rect(r)
}

fn arb_pad_connection() -> impl Strategy<Value = PadConnection> {
    prop_oneof![Just(PadConnection::Solid), Just(PadConnection::Thermal)]
}

fn arb_island_removal() -> impl Strategy<Value = IslandRemoval> {
    prop_oneof![Just(IslandRemoval::Always), Just(IslandRemoval::Never)]
}

proptest! {
    #[test]
    fn prop_pour_simple_outline_filled_polygon_validity(
        board_w_mm in 16u32..=24u32,
        board_h_mm in 14u32..=22u32,
        inset_mm in 0u32..=2u32,
        clearance_um in 200i64..=450i64,
        min_thickness_um in 100i64..=250i64,
        gnd_x_frac in 20u32..=40u32,
        gnd_y_frac in 30u32..=70u32,
        sig_x_frac in 65u32..=82u32,
        sig_y_frac in 30u32..=70u32,
        pad_connection in arb_pad_connection(),
        island_removal in arb_island_removal(),
    ) {
        let bw = board_w_mm as f64;
        let bh = board_h_mm as f64;
        let outline_rect = Rect::from_mm(0.0, 0.0, bw, bh);

        let mut builder = Board::builder("prop_pour_validity", outline_rect);
        let gnd = builder.add_net("GND");
        let sig = builder.add_net("SIG");

        let gnd_pos = Point::mm(bw * (gnd_x_frac as f64) / 100.0, bh * (gnd_y_frac as f64) / 100.0);
        let sig_pos = Point::mm(bw * (sig_x_frac as f64) / 100.0, bh * (sig_y_frac as f64) / 100.0);

        builder.add_smd_circle_pad("P_GND", gnd_pos, Nm::from_mm(1.2), LayerId::TOP, Some(gnd));
        builder.add_smd_circle_pad("P_SIG", sig_pos, Nm::from_mm(1.0), LayerId::TOP, Some(sig));

        let mut board = builder.build();
        let inset = inset_mm as f64;
        let zone_rect = Rect::from_mm(inset, inset, bw - inset, bh - inset);
        let mut zone = ZoneOutline::new(gnd, LayerId::TOP, rect_poly(zone_rect), Nm::from_um(clearance_um));
        zone.pad_connection = pad_connection;
        zone.min_thickness = Nm::from_um(min_thickness_um);
        zone.thermal_gap = Nm::from_um(clearance_um);
        zone.thermal_bridge_width = Nm::from_um(350);
        zone.island_removal = island_removal;
        board.zones.push(zone);

        let pour = fill_zones(&board, &[], &[]).expect("fill_zones must succeed on simple board");
        prop_assert!(!pour.zones.is_empty(), "connected GND pad should produce poured copper");

        let edge_clearance_nm = board.rules.edge_clearance.0 as f64;

        for filled_zone in &pour.zones {
            prop_assert_eq!(filled_zone.net, gnd);
            prop_assert_eq!(filled_zone.layer, LayerId::TOP);
            prop_assert!(!filled_zone.polygons.is_empty());

            for poly in &filled_zone.polygons {
                prop_assert!(poly.is_valid(), "outer ring must have >= 3 vertices");
                prop_assert!(
                    poly.outer.twice_signed_area_i128() > 0,
                    "outer ring must have positive (CCW) signed area"
                );
                prop_assert!(poly.area_nm2() > 0, "filled polygon must have positive net area");

                let outer_bbox = poly.bbox().expect("valid polygon must have bbox");
                prop_assert!(
                    board.outline.contains_rect(outer_bbox),
                    "poured copper bbox {:?} escaped board outline {:?}",
                    outer_bbox,
                    board.outline
                );

                for hole in &poly.holes {
                    prop_assert!(hole.is_valid(), "hole ring must have >= 3 vertices");
                    prop_assert!(
                        hole.twice_signed_area_i128() < 0,
                        "hole ring must have negative (CW) signed area"
                    );
                    let hole_bbox = hole.bbox().expect("valid hole must have bbox");
                    prop_assert!(
                        outer_bbox.contains_rect(hole_bbox),
                        "hole bbox {:?} escaped outer bbox {:?}",
                        hole_bbox,
                        outer_bbox
                    );
                }

                // Board-edge clearance invariant.
                let indexed = IndexedFilledPolygon::new(poly);
                if let Some(margin) = indexed_filled_polygon_to_board_margin_closest_within_nm(
                    &indexed,
                    &board,
                    None,
                    &[],
                    edge_clearance_nm + 100_000.0,
                ) {
                    prop_assert!(
                        margin.margin_nm >= edge_clearance_nm - 1.0,
                        "board margin {} nm < required edge_clearance {} nm",
                        margin.margin_nm,
                        edge_clearance_nm
                    );
                }
            }
        }
    }

    #[test]
    fn prop_pour_foreign_pad_track_and_keepout_clearances(
        clearance_um in 200i64..=450i64,
        sig_pad_diam_um in 800i64..=1_400i64,
        track_width_um in 250i64..=400i64,
        sig_y_um in 4_000i64..=12_000i64,
        ko_x_um in 9_000i64..=11_500i64,
        ko_y_um in 3_000i64..=9_000i64,
        pad_connection in arb_pad_connection(),
    ) {
        let mut builder = Board::builder(
            "prop_pour_clearances",
            Rect::from_mm(0.0, 0.0, 22.0, 16.0),
        );
        let gnd = builder.add_net("GND");
        let sig = builder.add_net("SIG");

        // GND anchor pad on the left side of the board.
        builder.add_smd_circle_pad(
            "P_GND",
            Point::mm(4.0, 8.0),
            Nm::from_mm(1.4),
            LayerId::TOP,
            Some(gnd),
        );

        // Two foreign SIG pads on the right side connected by a short SIG track.
        let sig_a = Point::nm(16_000_000, sig_y_um * 1_000);
        let sig_b = Point::nm(19_000_000, sig_y_um * 1_000);
        builder.add_smd_circle_pad("P_SIG1", sig_a, Nm::from_um(sig_pad_diam_um), LayerId::TOP, Some(sig));
        builder.add_smd_circle_pad("P_SIG2", sig_b, Nm::from_um(sig_pad_diam_um), LayerId::TOP, Some(sig));

        let mut board = builder.build();
        let keepout = Keepout {
            name: "KO_POUR".to_string(),
            rect: Rect::new(
                Point::nm(ko_x_um * 1_000, ko_y_um * 1_000),
                Point::nm((ko_x_um + 2_500) * 1_000, (ko_y_um + 2_500) * 1_000),
            ),
            polygon: None,
            layers: LayerSet::Single(LayerId::TOP),
            restrictions: KeepoutRestrictions {
                tracks: false,
                vias: false,
                copper_pours: true,
            },
        };
        board.keepouts.push(keepout.clone());

        let zone_clearance = Nm::from_um(clearance_um);
        let mut zone = ZoneOutline::new(
            gnd,
            LayerId::TOP,
            rect_poly(Rect::from_mm(0.0, 0.0, 22.0, 16.0)),
            zone_clearance,
        );
        zone.pad_connection = pad_connection;
        zone.min_thickness = Nm::from_um(150);
        zone.thermal_gap = zone_clearance;
        zone.thermal_bridge_width = Nm::from_um(350);
        zone.island_removal = IslandRemoval::Always;
        board.zones.push(zone);

        let tracks = vec![Track {
            net: sig,
            layer: LayerId::TOP,
            start: sig_a,
            end: sig_b,
            width: Nm::from_um(track_width_um),
        }];

        let pour = fill_zones(&board, &tracks, &[]).expect("fill_zones must succeed");
        prop_assert!(!pour.zones.is_empty());

        let board_clearance = board
            .rules
            .min_clearance
            .unwrap_or(board.rules.clearance);
        let required_clearance_nm = zone_clearance.0.max(board_clearance.0) as f64;
        let required_track_centerline_nm = tracks[0].width.half_f64() + required_clearance_nm;

        for filled_zone in &pour.zones {
            for poly in &filled_zone.polygons {
                prop_assert!(poly.is_valid());
                prop_assert!(poly.area_nm2() > 0);

                // Foreign pad centers and keepout center must not be inside GND copper.
                prop_assert!(!poly.contains_point(sig_a));
                prop_assert!(!poly.contains_point(sig_b));
                prop_assert!(!poly.contains_point(keepout.rect.center()));

                let indexed = IndexedFilledPolygon::new(poly);

                // Keepout must not overlap poured copper.
                prop_assert!(
                    indexed_filled_polygon_overlaps_keepout_nm(&indexed, &keepout, 1.0).is_none(),
                    "poured copper overlapped copper-pour keepout"
                );

                // Foreign SIG pads must meet clearance invariant.
                for pad in board.pads.iter().filter(|p| p.net == Some(sig)) {
                    if let Some(cp) = pad_to_indexed_filled_polygon_closest_within_nm(
                        pad,
                        &indexed,
                        required_clearance_nm + 100_000.0,
                    ) {
                        prop_assert!(
                            cp.distance_nm >= required_clearance_nm - 1.0,
                            "pad clearance {} nm < required {} nm",
                            cp.distance_nm,
                            required_clearance_nm
                        );
                    }
                }

                // Foreign SIG track must meet clearance invariant.
                if let Some(cp) = segment_to_indexed_filled_polygon_closest_within_nm(
                    tracks[0].segment(),
                    &indexed,
                    required_track_centerline_nm + 100_000.0,
                ) {
                    prop_assert!(
                        cp.distance_nm >= required_track_centerline_nm - 1.0,
                        "track centerline clearance {} nm < required {} nm",
                        cp.distance_nm,
                        required_track_centerline_nm
                    );
                }
            }
        }

        // Full DRC verification: zero errors on the poured solution.
        let solution = RoutingSolution {
            tracks,
            vias: Vec::new(),
            zones: pour.zones,
        };
        let report = check_drc(&board, &solution);
        prop_assert_eq!(
            report.error_count(),
            0,
            "expected 0 DRC errors, got: {:?}",
            report.violations
        );
    }
}
