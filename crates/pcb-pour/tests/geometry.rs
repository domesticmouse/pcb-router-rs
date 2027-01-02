//! Geometry unit tests for `pcb-pour::geom`: boolean ops, circumscribed halos,
//! board-edge/cutout insets, morphological opening, and coordinate range validation.

use pcb_core::distance::{
    indexed_filled_polygon_to_board_margin_closest_within_nm,
    pad_to_indexed_filled_polygon_closest_within_nm,
    point_to_indexed_filled_polygon_closest_within_nm,
    segment_to_indexed_filled_polygon_closest_within_nm,
};
use pcb_core::spatial::{IndexedFilledPolygon, IndexedPolygon};
use pcb_core::{
    Board, LayerId, Nm, Pad, PadId, PadShape, Point, Polygon, Rect, Track, ZoneOutline,
};
use pcb_pour::geom::{
    MAX_SAFE_COORD_NM, MIN_SAFE_COORD_NM, board_substrate_inset, circumscribed_circle,
    circumscribed_pad_halo, circumscribed_track_halo, difference_with_contours,
    int_shapes_to_filled_polygons, morphological_opening, rect_to_ccw_contour, union_contours,
    validate_board_coordinates,
};
use pcb_pour::{PourError, fill_zones};

#[test]
fn boolean_difference_extracts_clean_ccw_outer_and_cw_hole() {
    let outer = rect_to_ccw_contour(Rect::from_mm(0.0, 0.0, 20.0, 20.0)).unwrap();
    let hole = rect_to_ccw_contour(Rect::from_mm(6.0, 6.0, 14.0, 14.0)).unwrap();

    let subj = union_contours(&[outer]);
    let diff = difference_with_contours(&subj, &[hole]);
    let polys = int_shapes_to_filled_polygons(&diff);

    assert_eq!(polys.len(), 1);
    let fp = &polys[0];
    assert_eq!(fp.holes.len(), 1);
    assert!(
        fp.outer.twice_signed_area_i128() > 0,
        "outer contour must be CCW"
    );
    assert!(
        fp.holes[0].twice_signed_area_i128() < 0,
        "hole contour must be CW"
    );
    // 20x20 mm^2 - 8x8 mm^2 = 336 mm^2 = 336_000_000_000_000 nm^2
    assert_eq!(fp.area_nm2(), 336_000_000_000_000);
    assert!(fp.contains_point(Point::mm(2.0, 2.0)));
    assert!(!fp.contains_point(Point::mm(10.0, 10.0)));
}

#[test]
fn circumscribed_circle_and_track_halos_satisfy_exact_euclidean_clearance() {
    let sheet =
        union_contours(&[rect_to_ccw_contour(Rect::from_mm(0.0, 0.0, 40.0, 40.0)).unwrap()]);

    // Circular obstacle at (10, 10), radius 0.5mm, clearance 0.5mm -> required center dist >= 1.0mm.
    let center = Point::mm(10.0, 10.0);
    let req_r = Nm::from_mm(1.0);
    let circle_halo = circumscribed_circle(center, req_r.0);
    let after_circle = difference_with_contours(&sheet, &[circle_halo]);
    let polys = int_shapes_to_filled_polygons(&after_circle);
    assert_eq!(polys.len(), 1);
    let indexed = IndexedFilledPolygon::new(&polys[0]);
    let cp =
        point_to_indexed_filled_polygon_closest_within_nm(center, &indexed, req_r.0 as f64 + 1e5)
            .expect("should find closest point on hole boundary");
    assert!(
        cp.distance_nm >= req_r.0 as f64,
        "circumscribed circle halo distance {} nm < required {} nm",
        cp.distance_nm,
        req_r.0
    );

    // Diagonal track from (15, 10) to (30, 27), width 0.3mm, clearance 0.4mm -> required centerline dist >= 0.55mm.
    let track = Track {
        net: pcb_core::NetId(1),
        layer: LayerId::TOP,
        start: Point::mm(15.0, 10.0),
        end: Point::mm(30.0, 27.0),
        width: Nm::from_um(300),
    };
    let clearance = Nm::from_um(400);
    let req_centerline = track.width.half_f64() + clearance.0 as f64;
    let track_halo = circumscribed_track_halo(&track, clearance.0);
    let after_track = difference_with_contours(&sheet, &[track_halo]);
    let track_polys = int_shapes_to_filled_polygons(&after_track);
    assert_eq!(track_polys.len(), 1);
    let track_indexed = IndexedFilledPolygon::new(&track_polys[0]);
    let cp = segment_to_indexed_filled_polygon_closest_within_nm(
        track.segment(),
        &track_indexed,
        req_centerline + 1e5,
    )
    .expect("should find closest point on capsule cutout");
    assert!(
        cp.distance_nm >= req_centerline,
        "circumscribed track halo distance {} nm < required {} nm",
        cp.distance_nm,
        req_centerline
    );
}

#[test]
fn circumscribed_pad_halos_satisfy_exact_euclidean_clearance_for_all_shapes_and_rotations() {
    let sheet =
        union_contours(&[rect_to_ccw_contour(Rect::from_mm(0.0, 0.0, 30.0, 30.0)).unwrap()]);
    let clearance = Nm::from_um(350);

    let shapes = [
        PadShape::Circle {
            diameter: Nm::from_mm(1.2),
        },
        PadShape::Rect {
            width: Nm::from_mm(2.0),
            height: Nm::from_mm(1.0),
        },
        PadShape::Oval {
            width: Nm::from_mm(2.4),
            height: Nm::from_mm(1.0),
        },
        PadShape::RoundRect {
            width: Nm::from_mm(2.2),
            height: Nm::from_mm(1.2),
            corner_radius: Nm::from_um(250),
        },
        PadShape::Polygons(vec![Polygon::new(vec![
            Point::mm(-1.2, -0.8),
            Point::mm(1.2, -0.4),
            Point::mm(1.2, 0.4),
            Point::mm(-1.2, 0.8),
        ])]),
        PadShape::Polygons(vec![
            Polygon::from_rect(Rect::from_mm(-0.5, -0.5, 0.5, 1.5)),
            Polygon::from_rect(Rect::from_mm(-0.5, -0.5, 1.5, 0.5)),
        ]),
    ];

    for (si, shape) in shapes.iter().enumerate() {
        for &rot_mdeg in &[0, 30_000, 45_000, 90_000, 137_500] {
            let pad = Pad {
                id: PadId(si as u32),
                name: format!("P{si}_{rot_mdeg}"),
                identity: None,
                property: pcb_core::PadProperty::None,
                mask_layers: pcb_core::PadMaskSides::default(),
                position: Point::mm(15.0, 15.0),
                copper_offset: pcb_core::Point::ORIGIN,
                shape: shape.clone(),
                rotation_mdeg: rot_mdeg,
                layers: pcb_core::LayerSet::Single(LayerId::TOP),
                net: Some(pcb_core::NetId(1)),
                drill: None,
                zone_connect: None,
                clearance: None,
                die_length: pcb_core::Nm::ZERO,
                remove_unused_layers: false,
                keep_end_layers: false,
            };
            let halo = circumscribed_pad_halo(&pad, clearance.0);
            let diff = difference_with_contours(&sheet, &[halo]);
            let polys = int_shapes_to_filled_polygons(&diff);
            assert_eq!(polys.len(), 1, "pad {shape:?} rot {rot_mdeg}");
            let indexed = IndexedFilledPolygon::new(&polys[0]);
            let cp = pad_to_indexed_filled_polygon_closest_within_nm(
                &pad,
                &indexed,
                clearance.0 as f64 + 2e5,
            )
            .expect("should find closest point around pad halo");
            assert!(
                cp.distance_nm >= clearance.0 as f64,
                "pad {:?} rot {} mdeg: actual clearance {} nm < required {} nm",
                shape,
                rot_mdeg,
                cp.distance_nm,
                clearance.0
            );
        }
    }
}

#[test]
fn board_substrate_inset_handles_concave_outline_and_cutouts_conservatively() {
    // L-shaped concave board outline with an interior rectangular cutout.
    let mut b = Board::builder("l_board", Rect::from_mm(0.0, 0.0, 30.0, 30.0)).outline_polygon(
        Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(30.0, 0.0),
            Point::mm(30.0, 15.0),
            Point::mm(15.0, 15.0),
            Point::mm(15.0, 30.0),
            Point::mm(0.0, 30.0),
        ]),
    );
    b.add_cutout(Polygon::new(vec![
        Point::mm(5.0, 5.0),
        Point::mm(10.0, 5.0),
        Point::mm(10.0, 10.0),
        Point::mm(5.0, 10.0),
    ]));
    let mut board = b.build();
    board.rules.edge_clearance = Nm::from_um(500);

    let inset = board_substrate_inset(&board).expect("inset should succeed");
    let polys = int_shapes_to_filled_polygons(&inset);
    assert_eq!(polys.len(), 1);
    assert_eq!(
        polys[0].holes.len(),
        1,
        "interior cutout must become a hole"
    );

    let indexed = IndexedFilledPolygon::new(&polys[0]);
    let outline_indexed = board.outline_polygon.as_ref().map(IndexedPolygon::new);
    let cutout_indexed: Vec<IndexedPolygon<'_>> =
        board.cutouts.iter().map(IndexedPolygon::new).collect();
    let margin = indexed_filled_polygon_to_board_margin_closest_within_nm(
        &indexed,
        &board,
        outline_indexed.as_ref(),
        &cutout_indexed,
        board.rules.edge_clearance.0 as f64 + 2e5,
    )
    .expect("should measure board margin");
    assert!(
        margin.margin_nm >= board.rules.edge_clearance.0 as f64,
        "inset board margin {} nm < required {} nm",
        margin.margin_nm,
        board.rules.edge_clearance.0
    );
}

#[test]
fn morphological_opening_prunes_thin_neck_and_preserves_wide_pads() {
    // Two 4x4 mm squares connected by a 0.10 mm neck (narrower than min_thickness = 0.25 mm).
    let left = rect_to_ccw_contour(Rect::from_mm(0.0, 0.0, 4.0, 4.0)).unwrap();
    let right = rect_to_ccw_contour(Rect::from_mm(6.0, 0.0, 10.0, 4.0)).unwrap();
    let thin_neck = rect_to_ccw_contour(Rect::from_mm(3.5, 1.95, 6.5, 2.05)).unwrap();

    let combined = union_contours(&[left, right, thin_neck]);
    assert_eq!(
        combined.len(),
        1,
        "before opening, neck bridges both squares"
    );

    let opened = morphological_opening(&combined, Nm::from_um(250)).unwrap();
    assert_eq!(
        opened.len(),
        2,
        "morphological opening at 0.25mm must sever 0.10mm neck into 2 islands"
    );
}

#[test]
fn coordinate_overflow_validation_rejects_out_of_range_inputs_upfront() {
    // 1. Raw coordinate past +2^62 - 1.
    let mut b = Board::builder("huge", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let gnd = b.add_net("GND");
    let mut board = b.build();
    board.zones.push(ZoneOutline::new(
        gnd,
        LayerId::BOTTOM,
        Polygon::new(vec![
            Point::nm(0, 0),
            Point::nm(MAX_SAFE_COORD_NM, 0),
            Point::nm(MAX_SAFE_COORD_NM, 1_000_000),
            Point::nm(0, 1_000_000),
        ]),
        Nm::from_um(500),
    ));

    let err = fill_zones(&board, &[], &[]).expect_err("must reject coordinate near 2^62");
    assert!(matches!(err, PourError::CoordinateOutOfRange { .. }));

    // 2. Negative coordinate past -2^62 after clearance margin.
    board.zones[0].outline = Polygon::new(vec![
        Point::nm(MIN_SAFE_COORD_NM + 100, 0),
        Point::nm(0, 0),
        Point::nm(0, 1_000_000),
    ]);
    let err2 =
        validate_board_coordinates(&board, &[], &[]).expect_err("must reject negative overflow");
    assert!(matches!(err2, PourError::CoordinateOutOfRange { .. }));
}
