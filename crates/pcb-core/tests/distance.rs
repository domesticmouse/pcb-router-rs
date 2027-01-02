use std::f64::consts::PI;

use pcb_core::distance::*;
use pcb_core::{
    Board, DrillShape, Keepout, LayerId, LayerSet, Nm, Pad, PadId, PadMaskSides, PadProperty,
    PadShape, Point, Polygon, Rect, Segment,
};

fn make_pad(position: Point, shape: PadShape, rotation_mdeg: i32) -> Pad {
    Pad {
        id: PadId(1),
        name: "P1".into(),
        identity: None,
        property: PadProperty::None,
        mask_layers: PadMaskSides::default(),
        position,
        copper_offset: Point::ORIGIN,
        shape,
        rotation_mdeg,
        layers: LayerSet::Single(LayerId::TOP),
        net: None,
        drill: None,
        zone_connect: None,
        clearance: None,
        die_length: Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    }
}

fn assert_parity(scalar: f64, located: ClosestPoints) {
    assert!(
        (scalar - located.distance_nm).abs() < 1e-9,
        "scalar ({scalar}) != located ({})",
        located.distance_nm
    );
    let witness_dist = located.point_a.distance_nm(located.point_b);
    assert!(
        (witness_dist - located.distance_nm).abs() <= 2.0,
        "witness distance ({witness_dist}) disagrees with distance_nm ({})",
        located.distance_nm
    );
}

#[test]
fn point_to_segment_interior_and_endpoint_clamping() {
    let seg = Segment::new(Point::mm(0.0, 0.0), Point::mm(10.0, 0.0));

    // Interior projection onto midpoint
    let p_mid = Point::mm(5.0, 3.0);
    let cp_mid = point_to_segment_closest_nm(p_mid, seg);
    assert_parity(point_to_segment_distance_nm(p_mid, seg), cp_mid);
    assert!((cp_mid.distance_nm - 3_000_000.0).abs() < 1e-6);
    assert_eq!(cp_mid.point_a, p_mid);
    assert_eq!(cp_mid.point_b, Point::mm(5.0, 0.0));

    // Clamped before start
    let p_left = Point::mm(-3.0, 4.0);
    let cp_left = point_to_segment_closest_nm(p_left, seg);
    assert_parity(point_to_segment_distance_nm(p_left, seg), cp_left);
    assert!((cp_left.distance_nm - 5_000_000.0).abs() < 1e-6);
    assert_eq!(cp_left.point_b, Point::mm(0.0, 0.0));

    // Clamped past end
    let p_right = Point::mm(13.0, -4.0);
    let cp_right = point_to_segment_closest_nm(p_right, seg);
    assert_parity(point_to_segment_distance_nm(p_right, seg), cp_right);
    assert!((cp_right.distance_nm - 5_000_000.0).abs() < 1e-6);
    assert_eq!(cp_right.point_b, Point::mm(10.0, 0.0));
}

#[test]
fn crossing_and_parallel_segments_with_parity() {
    let s1 = Segment::new(Point::mm(0.0, 0.0), Point::mm(10.0, 10.0));
    let s2 = Segment::new(Point::mm(0.0, 10.0), Point::mm(10.0, 0.0));
    assert_eq!(segments_intersect(s1, s2), Some(Point::mm(5.0, 5.0)));
    let cp = segment_to_segment_closest_nm(s1, s2);
    assert_parity(segment_to_segment_distance_nm(s1, s2), cp);
    assert_eq!(cp.distance_nm, 0.0);
    assert_eq!(cp.point_a, Point::mm(5.0, 5.0));
    assert_eq!(cp.point_b, Point::mm(5.0, 5.0));
    assert_eq!(cp.midpoint(), Point::mm(5.0, 5.0));

    // Collinear overlapping and disjoint segments
    let c1 = Segment::new(Point::mm(0.0, 0.0), Point::mm(6.0, 0.0));
    let c2 = Segment::new(Point::mm(4.0, 0.0), Point::mm(10.0, 0.0));
    assert!(segments_intersect(c1, c2).is_some());
    assert_eq!(segment_to_segment_distance_nm(c1, c2), 0.0);

    let p1 = Segment::new(Point::mm(0.0, 0.0), Point::mm(10.0, 0.0));
    let p2 = Segment::new(Point::mm(0.0, 2.5), Point::mm(10.0, 2.5));
    assert!(segments_intersect(p1, p2).is_none());
    let cp_par = segment_to_segment_closest_nm(p1, p2);
    assert_parity(segment_to_segment_distance_nm(p1, p2), cp_par);
    assert!((cp_par.distance_nm - 2_500_000.0).abs() < 1e-6);
    assert_eq!(cp_par.point_a.y, Nm::from_mm(0.0));
    assert_eq!(cp_par.point_b.y, Nm::from_mm(2.5));
    assert_eq!(cp_par.midpoint().y, Nm::from_mm(1.25));
}

#[test]
fn point_and_segment_to_rect_parity() {
    let r = Rect::from_mm(4.0, 4.0, 6.0, 6.0);
    // Inside point
    let cp_in = point_to_rect_closest_nm(Point::mm(5.0, 5.0), r);
    assert_parity(point_to_rect_distance_nm(Point::mm(5.0, 5.0), r), cp_in);
    assert_eq!(cp_in.distance_nm, 0.0);
    // Outside corner
    let cp_out = point_to_rect_closest_nm(Point::mm(9.0, 10.0), r);
    assert_parity(point_to_rect_distance_nm(Point::mm(9.0, 10.0), r), cp_out);
    assert!((cp_out.distance_nm - 5_000_000.0).abs() < 1e-6);
    assert_eq!(cp_out.point_b, Point::mm(6.0, 6.0));

    // Crossing segment
    let s_cross = Segment::new(Point::mm(0.0, 5.0), Point::mm(10.0, 5.0));
    let cp_cross = segment_to_rect_closest_nm(s_cross, r);
    assert_parity(segment_to_rect_distance_nm(s_cross, r), cp_cross);
    assert_eq!(cp_cross.distance_nm, 0.0);

    // Parallel segment 1 mm above rect
    let s_above = Segment::new(Point::mm(0.0, 7.0), Point::mm(10.0, 7.0));
    let cp_above = segment_to_rect_closest_nm(s_above, r);
    assert_parity(segment_to_rect_distance_nm(s_above, r), cp_above);
    assert!((cp_above.distance_nm - 1_000_000.0).abs() < 1e-6);
}

#[test]
fn circle_pad_witness_lies_on_perimeter_not_center() {
    let pad = make_pad(
        Point::mm(10.0, 10.0),
        PadShape::Circle {
            diameter: Nm::from_mm(4.0),
        },
        0,
    );
    // Point 3 mm right of perimeter (x = 15.0; perimeter at x = 12.0)
    let p = Point::mm(15.0, 10.0);
    let cp = point_to_pad_closest_nm(p, &pad);
    assert_parity(point_to_pad_distance_nm(p, &pad), cp);
    assert!((cp.distance_nm - 3_000_000.0).abs() < 1e-6);
    assert_eq!(cp.point_a, p);
    assert_eq!(cp.point_b, Point::mm(12.0, 10.0));
    assert_eq!(cp.midpoint(), Point::mm(13.5, 10.0));

    // Segment 1 mm above top perimeter (y = 13.0; top perimeter at y = 12.0)
    let seg = Segment::new(Point::mm(5.0, 13.0), Point::mm(15.0, 13.0));
    let cps = segment_to_pad_closest_nm(seg, &pad);
    assert_parity(segment_to_pad_distance_nm(seg, &pad), cps);
    assert!((cps.distance_nm - 1_000_000.0).abs() < 1e-6);
    assert_eq!(cps.point_a, Point::mm(10.0, 13.0));
    assert_eq!(cps.point_b, Point::mm(10.0, 12.0));
    assert_eq!(cps.midpoint(), Point::mm(10.0, 12.5));
}

#[test]
fn cardinal_and_arbitrary_rotated_pads_have_exact_f64_precision() {
    // 4mm x 1mm rect rotated 90° -> 1mm wide x 4mm tall
    for rot in [90_000, 270_000, -90_000] {
        let pad = make_pad(
            Point::mm(5.0, 5.0),
            PadShape::Rect {
                width: Nm::from_mm(4.0),
                height: Nm::from_mm(1.0),
            },
            rot,
        );
        // Exact top edge at (5.0, 7.0) -> zero distance with zero rounding error
        let cp_top = point_to_pad_closest_nm(Point::mm(5.0, 7.0), &pad);
        assert_parity(point_to_pad_distance_nm(Point::mm(5.0, 7.0), &pad), cp_top);
        assert_eq!(cp_top.distance_nm, 0.0);
        // 1.0mm right of right edge (x = 5.5) -> exact 1_000_000.0 nm
        let cp_right = point_to_pad_closest_nm(Point::mm(6.5, 5.0), &pad);
        assert_parity(
            point_to_pad_distance_nm(Point::mm(6.5, 5.0), &pad),
            cp_right,
        );
        assert_eq!(cp_right.distance_nm, 1_000_000.0);
        assert_eq!(cp_right.point_b, Point::mm(5.5, 5.0));
    }

    // 4mm x 2mm rect rotated 45°: along the +45° diagonal, half-length is 2mm.
    // Point at center + (3mm, 3mm) lies along +45° at distance 3*sqrt(2) mm from center,
    // so exact edge distance is (3*sqrt(2) - 2) mm with unrounded f64 precision.
    let pad45 = make_pad(
        Point::mm(10.0, 10.0),
        PadShape::Rect {
            width: Nm::from_mm(4.0),
            height: Nm::from_mm(2.0),
        },
        45_000,
    );
    let p = Point::mm(13.0, 13.0);
    let d_scalar = point_to_pad_distance_nm(p, &pad45);
    let cp = point_to_pad_closest_nm(p, &pad45);
    assert_parity(d_scalar, cp);
    let expected = (3.0 * 2.0_f64.sqrt() - 2.0) * 1_000_000.0;
    assert!(
        (d_scalar - expected).abs() < 1e-6,
        "expected {expected}, got {d_scalar}"
    );

    // Segment passing parallel to a 45°-rotated oval pad
    let oval45 = make_pad(
        Point::mm(10.0, 10.0),
        PadShape::Oval {
            width: Nm::from_mm(4.0),
            height: Nm::from_mm(2.0),
        },
        45_000,
    );
    // Line x - y = -4mm lies 2*sqrt(2) mm perpendicular to the oval's axis (radius = 1mm)
    let seg = Segment::new(Point::mm(6.0, 10.0), Point::mm(10.0, 14.0));
    let ds = segment_to_pad_distance_nm(seg, &oval45);
    let cps = segment_to_pad_closest_nm(seg, &oval45);
    assert_parity(ds, cps);
    let expected_oval = (2.0 * 2.0_f64.sqrt() - 1.0) * 1_000_000.0;
    assert!(
        (ds - expected_oval).abs() < 1e-6,
        "expected {expected_oval}, got {ds}"
    );

    // RoundRect 2mm x 2mm with 0.5mm corner radius (rotated 0°, 180°, and 30°)
    for rot in [0, 180_000, 30_000] {
        let rr = make_pad(
            Point::mm(5.0, 5.0),
            PadShape::RoundRect {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(2.0),
                corner_radius: Nm::from_mm(0.5),
            },
            rot,
        );
        let test_pt = Point::mm(6.0, 6.0);
        let d = point_to_pad_distance_nm(test_pt, &rr);
        let cp_rr = point_to_pad_closest_nm(test_pt, &rr);
        assert_parity(d, cp_rr);
        if rot == 0 || rot == 180_000 {
            let exp = (500_000.0_f64 * 2.0_f64.sqrt()) - 500_000.0;
            assert!((d - exp).abs() < 1e-6);
        }
        let seg_rr = Segment::new(Point::mm(7.0, 4.0), Point::mm(7.0, 6.0));
        assert_parity(
            segment_to_pad_distance_nm(seg_rr, &rr),
            segment_to_pad_closest_nm(seg_rr, &rr),
        );
    }
}

#[test]
fn polygon_and_keepout_distance_parity() {
    let poly = Polygon::from_rect(Rect::from_mm(2.0, 2.0, 8.0, 8.0));
    // Interior point: boundary distance is strictly positive (2mm), filled-region distance is 0.
    let p_in = Point::mm(4.0, 5.0);
    let cp_b = point_to_polygon_boundary_closest_nm(p_in, &poly);
    assert_parity(point_to_polygon_boundary_distance_nm(p_in, &poly), cp_b);
    assert!((cp_b.distance_nm - 2_000_000.0).abs() < 1e-6);
    assert_eq!(cp_b.point_b, Point::mm(2.0, 5.0));

    let cp_f = point_to_polygon_closest_nm(p_in, &poly);
    assert_parity(point_to_polygon_distance_nm(p_in, &poly), cp_f);
    assert_eq!(cp_f.distance_nm, 0.0);

    // Segment outside polygon
    let s_out = Segment::new(Point::mm(0.0, 0.0), Point::mm(0.0, 10.0));
    let cp_s = segment_to_polygon_closest_nm(s_out, &poly);
    assert_parity(segment_to_polygon_distance_nm(s_out, &poly), cp_s);
    assert!((cp_s.distance_nm - 2_000_000.0).abs() < 1e-6);

    // Keepout (rect and polygon)
    let ko_rect = Keepout {
        name: "K1".into(),
        rect: Rect::from_mm(2.0, 2.0, 8.0, 8.0),
        polygon: None,
        layers: LayerSet::All,
        restrictions: pcb_core::KeepoutRestrictions::ALL,
    };
    let ko_poly = Keepout {
        polygon: Some(poly),
        ..ko_rect.clone()
    };
    let p_ext = Point::mm(0.0, 5.0);
    for ko in [&ko_rect, &ko_poly] {
        assert_parity(
            point_to_keepout_distance_nm(p_ext, ko),
            point_to_keepout_closest_nm(p_ext, ko),
        );
        assert_parity(
            segment_to_keepout_distance_nm(s_out, ko),
            segment_to_keepout_closest_nm(s_out, ko),
        );
    }
}

#[test]
fn outline_and_board_margins_preserve_signed_contract() {
    // Rectangular outline vs equivalent outline_polygon agree even outside corners
    let outline = Rect::from_mm(0.0, 0.0, 10.0, 10.0);
    let corner_out = Point::mm(-3.0, -4.0);
    let mo = point_to_outline_margin_closest_nm(corner_out, outline);
    assert_eq!(
        point_to_outline_margin_nm(corner_out, outline),
        mo.margin_nm
    );
    assert!((mo.margin_nm - (-5_000_000.0)).abs() < 1e-6);
    assert_eq!(mo.boundary_point, Point::mm(0.0, 0.0));

    // Direct segment_to_outline_margin_* tests (inside, touching, straddling outside)
    let seg_o_in = Segment::new(Point::mm(2.0, 5.0), Point::mm(9.0, 5.0));
    let smo_in = segment_to_outline_margin_closest_nm(seg_o_in, outline);
    assert_eq!(
        segment_to_outline_margin_nm(seg_o_in, outline),
        smo_in.margin_nm
    );
    assert!((smo_in.margin_nm - 1_000_000.0).abs() < 1e-6);
    assert_eq!(smo_in.feature_point, Point::mm(9.0, 5.0));
    assert_eq!(smo_in.boundary_point, Point::mm(10.0, 5.0));

    let seg_o_out = Segment::new(Point::mm(5.0, 5.0), Point::mm(12.0, 5.0));
    let smo_out = segment_to_outline_margin_closest_nm(seg_o_out, outline);
    assert_eq!(
        segment_to_outline_margin_nm(seg_o_out, outline),
        smo_out.margin_nm
    );
    assert!((smo_out.margin_nm - (-2_000_000.0)).abs() < 1e-6);
    assert_eq!(smo_out.feature_point, Point::mm(12.0, 5.0));
    assert_eq!(smo_out.boundary_point, Point::mm(10.0, 5.0));

    // L-shaped board with interior cutout
    let mut b = Board::builder("poly", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    b = b.outline_polygon(Polygon::new(vec![
        Point::mm(0.0, 0.0),
        Point::mm(20.0, 0.0),
        Point::mm(20.0, 10.0),
        Point::mm(10.0, 10.0),
        Point::mm(10.0, 20.0),
        Point::mm(0.0, 20.0),
    ]));
    b.add_cutout(Polygon::from_rect(Rect::from_mm(3.0, 3.0, 5.0, 5.0)));
    let board = b.build();

    // Point inside cutout -> negative
    let m_cut = point_to_board_margin_closest_nm(Point::mm(4.0, 4.0), &board);
    assert_eq!(
        point_to_board_margin_nm(Point::mm(4.0, 4.0), &board),
        m_cut.margin_nm
    );
    assert!((m_cut.margin_nm - (-1_000_000.0)).abs() < 1e-6);

    // Point in L-notch outside board -> negative
    let m_out = point_to_board_margin_closest_nm(Point::mm(15.0, 15.0), &board);
    assert_eq!(
        point_to_board_margin_nm(Point::mm(15.0, 15.0), &board),
        m_out.margin_nm
    );
    assert!(m_out.margin_nm < 0.0);

    // Point well inside substrate -> positive
    let m_in = point_to_board_margin_closest_nm(Point::mm(8.0, 8.0), &board);
    assert_eq!(
        point_to_board_margin_nm(Point::mm(8.0, 8.0), &board),
        m_in.margin_nm
    );
    assert!(m_in.margin_nm > 1_000_000.0);

    // Segment strictly inside substrate -> strictly positive
    let seg_in = Segment::new(Point::mm(7.0, 2.0), Point::mm(18.0, 2.0));
    let sm_in = segment_to_board_margin_closest_nm(seg_in, &board);
    assert_eq!(segment_to_board_margin_nm(seg_in, &board), sm_in.margin_nm);
    assert!((sm_in.margin_nm - 2_000_000.0).abs() < 1e-6);

    // Interior segment whose closest point to cutout lies strictly between its endpoints
    // (endpoints at (2, 6) and (6, 6) are >1.41mm from cutout [3,5]x[3,5]; midpoint (4, 6) is 1.0mm)
    let seg_mid_near = Segment::new(Point::mm(2.0, 6.0), Point::mm(6.0, 6.0));
    let sm_mid = segment_to_board_margin_closest_nm(seg_mid_near, &board);
    assert_eq!(
        segment_to_board_margin_nm(seg_mid_near, &board),
        sm_mid.margin_nm
    );
    assert!((sm_mid.margin_nm - 1_000_000.0).abs() < 1e-6);
    assert_eq!(sm_mid.boundary_point.y, Nm::from_mm(5.0));

    // Segment with BOTH endpoints inside substrate but crossing the cutout -> 0.0 (never positive!)
    let seg_cross_cutout = Segment::new(Point::mm(2.0, 4.0), Point::mm(6.0, 4.0));
    let sm_cut = segment_to_board_margin_closest_nm(seg_cross_cutout, &board);
    assert_eq!(
        segment_to_board_margin_nm(seg_cross_cutout, &board),
        sm_cut.margin_nm
    );
    assert_eq!(sm_cut.margin_nm, 0.0);

    // Segment with BOTH endpoints inside substrate but crossing the concave L-notch -> 0.0
    let seg_cross_notch = Segment::new(Point::mm(8.0, 15.0), Point::mm(15.0, 8.0));
    let sm_notch = segment_to_board_margin_closest_nm(seg_cross_notch, &board);
    assert_eq!(
        segment_to_board_margin_nm(seg_cross_notch, &board),
        sm_notch.margin_nm
    );
    assert_eq!(sm_notch.margin_nm, 0.0);

    // Segment with one endpoint inside cutout -> negative
    let seg_in_cutout = Segment::new(Point::mm(4.0, 4.0), Point::mm(8.0, 8.0));
    let sm_neg = segment_to_board_margin_closest_nm(seg_in_cutout, &board);
    assert_eq!(
        segment_to_board_margin_nm(seg_in_cutout, &board),
        sm_neg.margin_nm
    );
    assert!((sm_neg.margin_nm - (-1_000_000.0)).abs() < 1e-6);

    // Rectangular board (outline_polygon == None) with cutout
    let mut b_rc = Board::builder("rect_cutout", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    b_rc.add_cutout(Polygon::from_rect(Rect::from_mm(8.0, 8.0, 12.0, 12.0)));
    let rect_cutout_board = b_rc.build();
    let seg_rc_cross = Segment::new(Point::mm(6.0, 10.0), Point::mm(14.0, 10.0));
    let sm_rc = segment_to_board_margin_closest_nm(seg_rc_cross, &rect_cutout_board);
    assert_eq!(
        segment_to_board_margin_nm(seg_rc_cross, &rect_cutout_board),
        sm_rc.margin_nm
    );
    assert_eq!(sm_rc.margin_nm, 0.0);

    // Rectangular board fast path & all 4 outline boundary sides
    let rect_board = Board::builder("rect", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).build();
    for (p, exp_margin, exp_edge) in [
        (Point::mm(1.0, 5.0), 1_000_000.0, Point::mm(0.0, 5.0)),
        (Point::mm(9.0, 5.0), 1_000_000.0, Point::mm(10.0, 5.0)),
        (Point::mm(5.0, 1.0), 1_000_000.0, Point::mm(5.0, 0.0)),
        (Point::mm(5.0, 9.0), 1_000_000.0, Point::mm(5.0, 10.0)),
    ] {
        let m = point_to_board_margin_closest_nm(p, &rect_board);
        assert_eq!(point_to_board_margin_nm(p, &rect_board), m.margin_nm);
        assert!((m.margin_nm - exp_margin).abs() < 1e-6);
        assert_eq!(m.boundary_point, exp_edge);
    }
    let seg_rect = Segment::new(Point::mm(3.0, 5.0), Point::mm(9.0, 5.0));
    let sm_rect = segment_to_board_margin_closest_nm(seg_rect, &rect_board);
    assert_eq!(
        segment_to_board_margin_nm(seg_rect, &rect_board),
        sm_rect.margin_nm
    );
    assert!((sm_rect.margin_nm - 1_000_000.0).abs() < 1e-6);
    assert_eq!(sm_rect.feature_point, Point::mm(9.0, 5.0));
    assert_eq!(sm_rect.boundary_point, Point::mm(10.0, 5.0));
}

#[test]
fn degenerate_segments_t_junctions_vertical_oval_and_inside_pads() {
    // Zero-length degenerate segment
    let degen = Segment::new(Point::mm(2.0, 3.0), Point::mm(2.0, 3.0));
    let cp_d = point_to_segment_closest_nm(Point::mm(5.0, 7.0), degen);
    assert_parity(
        point_to_segment_distance_nm(Point::mm(5.0, 7.0), degen),
        cp_d,
    );
    assert!((cp_d.distance_nm - 5_000_000.0).abs() < 1e-6);
    assert_eq!(cp_d.point_b, Point::mm(2.0, 3.0));

    // T-junctions hitting each collinear endpoint case
    let horiz = Segment::new(Point::mm(0.0, 0.0), Point::mm(10.0, 0.0));
    let vert_start = Segment::new(Point::mm(5.0, 0.0), Point::mm(5.0, 5.0));
    let vert_end = Segment::new(Point::mm(5.0, -5.0), Point::mm(5.0, 0.0));
    assert_eq!(
        segments_intersect(horiz, vert_start),
        Some(Point::mm(5.0, 0.0))
    );
    assert_eq!(
        segments_intersect(horiz, vert_end),
        Some(Point::mm(5.0, 0.0))
    );
    assert_eq!(
        segments_intersect(vert_start, horiz),
        Some(Point::mm(5.0, 0.0))
    );
    assert_eq!(
        segments_intersect(vert_end, horiz),
        Some(Point::mm(5.0, 0.0))
    );

    // Vertical Oval (height > width): 2mm wide x 4mm tall centered at (5, 5)
    let v_oval = make_pad(
        Point::mm(5.0, 5.0),
        PadShape::Oval {
            width: Nm::from_mm(2.0),
            height: Nm::from_mm(4.0),
        },
        0,
    );
    // 1mm above top cap (y = 7.0 -> test at y = 8.0)
    let cp_vo = point_to_pad_closest_nm(Point::mm(5.0, 8.0), &v_oval);
    assert_parity(
        point_to_pad_distance_nm(Point::mm(5.0, 8.0), &v_oval),
        cp_vo,
    );
    assert!((cp_vo.distance_nm - 1_000_000.0).abs() < 1e-6);
    assert_eq!(cp_vo.point_b, Point::mm(5.0, 7.0));

    // Inside-pad point and intersecting-pad segment return 0.0 for all 4 shapes
    let shapes = [
        PadShape::Circle {
            diameter: Nm::from_mm(2.0),
        },
        PadShape::Rect {
            width: Nm::from_mm(4.0),
            height: Nm::from_mm(2.0),
        },
        PadShape::RoundRect {
            width: Nm::from_mm(4.0),
            height: Nm::from_mm(2.0),
            corner_radius: Nm::from_mm(0.5),
        },
        PadShape::Oval {
            width: Nm::from_mm(4.0),
            height: Nm::from_mm(2.0),
        },
    ];
    let seg_through = Segment::new(Point::mm(0.0, 5.0), Point::mm(10.0, 5.0));
    for shape in shapes {
        let pad = make_pad(Point::mm(5.0, 5.0), shape, 30_000);
        let p_in = Point::mm(5.2, 5.1);
        let cp_p = point_to_pad_closest_nm(p_in, &pad);
        assert_parity(point_to_pad_distance_nm(p_in, &pad), cp_p);
        assert_eq!(cp_p.distance_nm, 0.0);
        assert_eq!(cp_p.point_a, p_in);
        assert_eq!(cp_p.point_b, p_in);

        let cp_s = segment_to_pad_closest_nm(seg_through, &pad);
        assert_parity(segment_to_pad_distance_nm(seg_through, &pad), cp_s);
        assert_eq!(cp_s.distance_nm, 0.0);
        assert_eq!(cp_s.point_a, cp_s.point_b);
    }
}

fn assert_pad_pair_invariants(a: &Pad, b: &Pad) -> ClosestPoints {
    let d_ab = pad_to_pad_distance_nm(a, b);
    let d_ba = pad_to_pad_distance_nm(b, a);
    assert!(
        (d_ab - d_ba).abs() < 1e-6,
        "asymmetric pad_to_pad_distance_nm: ab={d_ab}, ba={d_ba}"
    );

    let cp_ab = pad_to_pad_closest_nm(a, b);
    assert_parity(d_ab, cp_ab);
    let cp_ba = pad_to_pad_closest_nm(b, a);
    assert_parity(d_ba, cp_ba);

    // Witness points must lie on/inside their respective pads (within 1 nm integer rounding).
    let da = point_to_pad_distance_nm(cp_ab.point_a, a);
    let db = point_to_pad_distance_nm(cp_ab.point_b, b);
    assert!(da <= 1.0, "point_a not on pad a: dist={da}");
    assert!(db <= 1.0, "point_b not on pad b: dist={db}");

    let da_rev = point_to_pad_distance_nm(cp_ba.point_a, b);
    let db_rev = point_to_pad_distance_nm(cp_ba.point_b, a);
    assert!(
        da_rev <= 1.0,
        "reversed point_a not on pad b: dist={da_rev}"
    );
    assert!(
        db_rev <= 1.0,
        "reversed point_b not on pad a: dist={db_rev}"
    );

    if cp_ab.distance_nm == 0.0 {
        assert_eq!(cp_ab.point_a, cp_ab.point_b);
        assert_eq!(cp_ba.point_a, cp_ba.point_b);
    }
    cp_ab
}

#[test]
fn pad_to_pad_all_ten_shape_pairs_cardinal_and_arbitrary_rotations() {
    let shapes = [
        PadShape::Circle {
            diameter: Nm::from_mm(2.0),
        },
        PadShape::Rect {
            width: Nm::from_mm(4.0),
            height: Nm::from_mm(2.0),
        },
        PadShape::Oval {
            width: Nm::from_mm(4.0),
            height: Nm::from_mm(2.0),
        },
        PadShape::RoundRect {
            width: Nm::from_mm(4.0),
            height: Nm::from_mm(2.0),
            corner_radius: Nm::from_mm(0.5),
        },
    ];

    // Cover all 10 unordered shape-pair combinations (and both orderings via invariants helper)
    // across separated, touching, overlapping, cardinal, and arbitrary rotations.
    let rotations = [0, 90_000, 180_000, 270_000, 30_000, 45_000, 135_000];
    let offsets = [
        Point::mm(10.0, 10.0), // concentric overlap
        Point::mm(11.5, 10.4), // partial overlap
        Point::mm(13.0, 10.0), // near/touching/separated depending on shape/rotation
        Point::mm(16.0, 12.5), // strictly separated diagonal
    ];

    for i in 0..shapes.len() {
        for j in i..shapes.len() {
            for &rot_a in &rotations {
                for &rot_b in &[0, 90_000, 45_000, 120_000] {
                    let a = make_pad(Point::mm(10.0, 10.0), shapes[i].clone(), rot_a);
                    for &pos_b in &offsets {
                        let b = make_pad(pos_b, shapes[j].clone(), rot_b);
                        let cp = assert_pad_pair_invariants(&a, &b);
                        if pos_b == Point::mm(10.0, 10.0) {
                            assert_eq!(cp.distance_nm, 0.0);
                        }
                        if pos_b == Point::mm(16.0, 12.5) {
                            assert!(cp.distance_nm > 1_000_000.0);
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn pad_to_pad_exact_analytical_distances_and_witnesses() {
    // 1. Circle <-> Circle: separated, tangent, and overlapping
    let c1 = make_pad(
        Point::mm(0.0, 0.0),
        PadShape::Circle {
            diameter: Nm::from_mm(2.0),
        },
        0,
    );
    let c2_sep = make_pad(
        Point::mm(5.0, 0.0),
        PadShape::Circle {
            diameter: Nm::from_mm(4.0),
        },
        0,
    );
    let cp = assert_pad_pair_invariants(&c1, &c2_sep);
    assert_eq!(cp.distance_nm, 2_000_000.0);
    assert_eq!(cp.point_a, Point::mm(1.0, 0.0));
    assert_eq!(cp.point_b, Point::mm(3.0, 0.0));

    let c2_tan = make_pad(
        Point::mm(3.0, 0.0),
        PadShape::Circle {
            diameter: Nm::from_mm(4.0),
        },
        0,
    );
    let cp_tan = assert_pad_pair_invariants(&c1, &c2_tan);
    assert_eq!(cp_tan.distance_nm, 0.0);
    assert_eq!(cp_tan.point_a, Point::mm(1.0, 0.0));
    assert_eq!(cp_tan.point_b, Point::mm(1.0, 0.0));

    // 2. Rotated 45° Rect <-> Rotated 45° Rect (parallel faces separated by 2*sqrt(2) - 2 mm)
    // Each 2mm x 2mm square rotated 45° has half-width 1mm along (+45°).
    // Centers at (0, 0) and (3, 3) are 3*sqrt(2) mm apart along (+45°), so edge gap = 3*sqrt(2) - 2 mm.
    let r1 = make_pad(
        Point::mm(0.0, 0.0),
        PadShape::Rect {
            width: Nm::from_mm(2.0),
            height: Nm::from_mm(2.0),
        },
        45_000,
    );
    let r2 = make_pad(
        Point::mm(3.0, 3.0),
        PadShape::Rect {
            width: Nm::from_mm(2.0),
            height: Nm::from_mm(2.0),
        },
        45_000,
    );
    let cp_r = assert_pad_pair_invariants(&r1, &r2);
    let exp_r = (3.0 * 2.0_f64.sqrt() - 2.0) * 1_000_000.0;
    assert!((cp_r.distance_nm - exp_r).abs() < 1e-6);

    // 3. Cross-overlapping rotated rects where NO corner of either lies inside the other
    let cross_a = make_pad(
        Point::mm(5.0, 5.0),
        PadShape::Rect {
            width: Nm::from_mm(6.0),
            height: Nm::from_mm(1.0),
        },
        20_000,
    );
    let cross_b = make_pad(
        Point::mm(5.0, 5.0),
        PadShape::Rect {
            width: Nm::from_mm(6.0),
            height: Nm::from_mm(1.0),
        },
        110_000,
    );
    let cp_cross = assert_pad_pair_invariants(&cross_a, &cross_b);
    assert_eq!(cp_cross.distance_nm, 0.0);

    // 4. Small rotated rect strictly inside a large rotated rect (no edge intersections)
    let outer = make_pad(
        Point::mm(10.0, 10.0),
        PadShape::Rect {
            width: Nm::from_mm(10.0),
            height: Nm::from_mm(10.0),
        },
        30_000,
    );
    let inner = make_pad(
        Point::mm(11.0, 10.5),
        PadShape::Rect {
            width: Nm::from_mm(1.0),
            height: Nm::from_mm(1.0),
        },
        75_000,
    );
    assert_eq!(assert_pad_pair_invariants(&outer, &inner).distance_nm, 0.0);
    assert_eq!(assert_pad_pair_invariants(&inner, &outer).distance_nm, 0.0);

    // 5. RoundRect corner-to-corner distance (cardinal 0° and 90°)
    // Two 2mm x 2mm RoundRects with 0.5mm corner radius: inner boxes are 1mm x 1mm.
    // Centers at (0, 0) and (3, 3) -> inner corners at (0.5, 0.5) and (2.5, 2.5),
    // core_dist = 2*sqrt(2) mm, minus r_a + r_b = 1.0 mm -> (2*sqrt(2) - 1) mm.
    let rr1 = make_pad(
        Point::mm(0.0, 0.0),
        PadShape::RoundRect {
            width: Nm::from_mm(2.0),
            height: Nm::from_mm(2.0),
            corner_radius: Nm::from_mm(0.5),
        },
        0,
    );
    let rr2 = make_pad(
        Point::mm(3.0, 3.0),
        PadShape::RoundRect {
            width: Nm::from_mm(2.0),
            height: Nm::from_mm(2.0),
            corner_radius: Nm::from_mm(0.5),
        },
        90_000,
    );
    let cp_rr = assert_pad_pair_invariants(&rr1, &rr2);
    let exp_rr = (2.0 * 2.0_f64.sqrt() - 1.0) * 1_000_000.0;
    assert!((cp_rr.distance_nm - exp_rr).abs() < 1e-6);

    // 6. Rotated Oval <-> Rotated Oval crossing at 90° and separated parallel
    let ov_a = make_pad(
        Point::mm(0.0, 0.0),
        PadShape::Oval {
            width: Nm::from_mm(4.0),
            height: Nm::from_mm(1.0),
        },
        45_000,
    );
    let ov_b = make_pad(
        Point::mm(0.0, 3.0),
        PadShape::Oval {
            width: Nm::from_mm(4.0),
            height: Nm::from_mm(1.0),
        },
        45_000,
    );
    // Parallel lines y = x and y = x + 3 are 3/sqrt(2) mm apart; radii sum = 1.0 mm.
    let cp_ov = assert_pad_pair_invariants(&ov_a, &ov_b);
    let exp_ov = (3.0 / 2.0_f64.sqrt() - 1.0) * 1_000_000.0;
    assert!((cp_ov.distance_nm - exp_ov).abs() < 1e-6);

    // 7. Asymmetric CCW rotation check: 4mm x 1mm Rect at (0, 0) rotated +30° CCW
    //    vs Circle (d=1mm) at (2*cos30° + 2*cos30°, 2*sin30° + 2*sin30°) = (2*sqrt(3), 2)mm.
    //    The circle center lies along the +30° long axis at distance 4mm from origin,
    //    so exact edge-to-edge gap is 4.0 - 2.0 (rect half-width) - 0.5 (circle radius) = 1.5mm.
    //    (Flipping +30° to -30° would produce a much larger distance.)
    let rect30 = make_pad(
        Point::mm(0.0, 0.0),
        PadShape::Rect {
            width: Nm::from_mm(4.0),
            height: Nm::from_mm(1.0),
        },
        30_000,
    );
    let circ_on_30 = make_pad(
        Point::nm(
            (4.0 * (PI / 6.0).cos() * 1e6).round() as i64,
            (4.0 * (PI / 6.0).sin() * 1e6).round() as i64,
        ),
        PadShape::Circle {
            diameter: Nm::from_mm(1.0),
        },
        0,
    );
    let cp30 = assert_pad_pair_invariants(&rect30, &circ_on_30);
    assert!(
        (cp30.distance_nm - 1_500_000.0).abs() < 2.0,
        "expected ~1.5mm along +30° axis, got {}",
        cp30.distance_nm
    );

    // 8. Degenerate RoundRect (corner_radius == width/2 == height/2 => hx=0, hy=0)
    //    behaves identically to a Circle of diameter 2mm.
    let degen_rr = make_pad(
        Point::mm(0.0, 0.0),
        PadShape::RoundRect {
            width: Nm::from_mm(2.0),
            height: Nm::from_mm(2.0),
            corner_radius: Nm::from_mm(1.0),
        },
        37_000,
    );
    let cp_degen = assert_pad_pair_invariants(&degen_rr, &c2_sep);
    assert!((cp_degen.distance_nm - 2_000_000.0).abs() < 1e-6);
    let degen_rr_inside = make_pad(
        Point::mm(10.5, 10.5),
        PadShape::RoundRect {
            width: Nm::from_mm(2.0),
            height: Nm::from_mm(2.0),
            corner_radius: Nm::from_mm(1.0),
        },
        37_000,
    );
    let cp_degen_inside = assert_pad_pair_invariants(&degen_rr_inside, &outer);
    assert_eq!(cp_degen_inside.distance_nm, 0.0);
}

fn make_keyhole_annulus(outer: Rect, inner: Rect) -> Polygon {
    // Outer CCW square with a Keyhole Seam on y = center.y from outer.max.x -> inner.max.x
    // around CW inner square and back inner.max.x -> outer.max.x.
    let cy = outer.center().y;
    Polygon::new(vec![
        Point::new(outer.max.x, cy),
        Point::new(outer.max.x, outer.max.y),
        Point::new(outer.min.x, outer.max.y),
        Point::new(outer.min.x, outer.min.y),
        Point::new(outer.max.x, outer.min.y),
        Point::new(outer.max.x, cy),
        Point::new(inner.max.x, cy),
        Point::new(inner.max.x, inner.min.y),
        Point::new(inner.min.x, inner.min.y),
        Point::new(inner.min.x, inner.max.y),
        Point::new(inner.max.x, inner.max.y),
        Point::new(inner.max.x, cy),
    ])
}

fn make_circle_poly(center: Point, radius_mm: f64, sides: usize) -> Polygon {
    let r_nm = radius_mm * 1_000_000.0;
    let verts = (0..sides)
        .map(|i| {
            let theta = 2.0 * PI * (i as f64) / (sides as f64);
            Point::nm(
                center.x.0 + (r_nm * theta.cos()).round() as i64,
                center.y.0 + (r_nm * theta.sin()).round() as i64,
            )
        })
        .collect();
    Polygon::new(verts)
}

#[test]
fn pad_to_polygon_and_polygon_to_polygon_keyhole_seam_safe() {
    let annulus = make_keyhole_annulus(
        Rect::from_mm(0.0, 0.0, 20.0, 20.0),
        Rect::from_mm(6.0, 6.0, 14.0, 14.0),
    );

    // Pad centered inside the hole: 1 mm diameter at (10, 10) -> 3.5 mm from hole wall (6..14).
    let pad_in_hole = make_pad(
        Point::mm(10.0, 10.0),
        PadShape::Circle {
            diameter: Nm::from_mm(1.0),
        },
        0,
    );
    let cp_hole = pad_to_polygon_closest_nm(&pad_in_hole, &annulus);
    assert_parity(pad_to_polygon_distance_nm(&pad_in_hole, &annulus), cp_hole);
    assert!((cp_hole.distance_nm - 3_500_000.0).abs() < 2.0);

    // Pad centered directly on the Keyhole Seam at (17, 10) -> inside solid copper -> 0.0!
    let pad_on_seam = make_pad(
        Point::mm(17.0, 10.0),
        PadShape::Circle {
            diameter: Nm::from_mm(1.0),
        },
        0,
    );
    let cp_seam = pad_to_polygon_closest_nm(&pad_on_seam, &annulus);
    assert_parity(pad_to_polygon_distance_nm(&pad_on_seam, &annulus), cp_seam);
    assert_eq!(cp_seam.distance_nm, 0.0);

    // Polygon island strictly inside the hole -> 1.0 mm away from inner wall.
    let island_in_hole = Polygon::from_rect(Rect::from_mm(7.0, 7.0, 13.0, 13.0));
    let cp_pp = polygon_to_polygon_closest_nm(&annulus, &island_in_hole);
    assert_parity(
        polygon_to_polygon_distance_nm(&annulus, &island_in_hole),
        cp_pp,
    );
    assert!((cp_pp.distance_nm - 1_000_000.0).abs() < 2.0);

    // Polygon overlapping solid copper without touching outer edges -> 0.0.
    let inside_copper = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 4.0, 4.0));
    let cp_ov = polygon_to_polygon_closest_nm(&annulus, &inside_copper);
    assert_parity(
        polygon_to_polygon_distance_nm(&annulus, &inside_copper),
        cp_ov,
    );
    assert_eq!(cp_ov.distance_nm, 0.0);
}

#[test]
fn polygon_keepout_distance_and_eroded_interior_overlap_rect_and_circle() {
    // Rectangular keepout [6, 14] x [6, 14]
    let rect_ko = Keepout {
        name: "KO_RECT".into(),
        rect: Rect::from_mm(6.0, 6.0, 14.0, 14.0),
        polygon: None,
        layers: LayerSet::All,
        restrictions: pcb_core::KeepoutRestrictions::ALL,
    };

    // Legal KiCad flush cutout around rect_ko with a Keyhole Seam:
    // distance is 0.0 (boundary touch), but eroded interior overlap (> 10 nm) is None!
    let flush_annulus = make_keyhole_annulus(
        Rect::from_mm(0.0, 0.0, 20.0, 20.0),
        Rect::from_mm(6.0, 6.0, 14.0, 14.0),
    );
    let cp_flush = polygon_to_keepout_closest_nm(&flush_annulus, &rect_ko);
    assert_parity(
        polygon_to_keepout_distance_nm(&flush_annulus, &rect_ko),
        cp_flush,
    );
    assert_eq!(cp_flush.distance_nm, 0.0);
    assert_eq!(
        polygon_overlaps_keepout_nm(&flush_annulus, &rect_ko, 10.0),
        None
    );

    // Pour penetrating rect_ko by exactly 10 nm -> still permitted (<= 10 nm).
    let pen_10 = Polygon::from_rect(Rect::new(
        Point::mm(0.0, 6.0),
        Point::nm(6_000_010, 14_000_000),
    ));
    assert_eq!(polygon_overlaps_keepout_nm(&pen_10, &rect_ko, 10.0), None);

    // Pour penetrating rect_ko by 15 nm -> flagged!
    let pen_15 = Polygon::from_rect(Rect::new(
        Point::mm(0.0, 6.0),
        Point::nm(6_000_015, 14_000_000),
    ));
    assert!(polygon_overlaps_keepout_nm(&pen_15, &rect_ko, 10.0).is_some());

    // Pour completely enclosing rect_ko -> flagged!
    let enclosing = Polygon::from_rect(Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    assert!(polygon_overlaps_keepout_nm(&enclosing, &rect_ko, 10.0).is_some());

    // Circular keepout centered at (10, 10), radius 3 mm (32-gon)
    let circ_poly = make_circle_poly(Point::mm(10.0, 10.0), 3.0, 32);
    let circ_ko = Keepout {
        name: "KO_CIRC".into(),
        rect: circ_poly.bbox().unwrap(),
        polygon: Some(circ_poly.clone()),
        layers: LayerSet::All,
        restrictions: pcb_core::KeepoutRestrictions::ALL,
    };

    // Build a Keyhole Seam pour whose inner ring matches circ_poly with +-1 nm jitter.
    // Connect right outer edge (20, 10) to rightmost circle vertex (13, 10) so the seam stays outside the hole.
    let mut inner_jitter = circ_poly.vertices.clone();
    // Reverse vertices 1.. so inner_jitter[0] stays at (13, 10) with CW winding.
    inner_jitter[1..].reverse();
    for (idx, pt) in inner_jitter.iter_mut().enumerate() {
        let j = if idx % 2 == 0 { 1 } else { -1 };
        pt.x.0 += j;
        pt.y.0 -= j;
    }
    let mut kh_verts = vec![
        Point::mm(20.0, 10.0),
        Point::mm(20.0, 20.0),
        Point::mm(0.0, 20.0),
        Point::mm(0.0, 0.0),
        Point::mm(20.0, 0.0),
        Point::mm(20.0, 10.0),
    ];
    kh_verts.extend_from_slice(&inner_jitter);
    kh_verts.push(inner_jitter[0]);
    let flush_circ_pour = Polygon::new(kh_verts);
    assert_eq!(
        polygon_overlaps_keepout_nm(&flush_circ_pour, &circ_ko, 10.0),
        None,
        "flush circular keepout with +-1nm jitter must not trigger >10nm overlap"
    );

    // Chord cutting > 10 nm into circular keepout (both endpoints outside circle) -> flagged!
    let chord_intruder = Polygon::from_rect(Rect::from_mm(7.0, 12.8, 13.0, 15.0));
    assert!(polygon_overlaps_keepout_nm(&chord_intruder, &circ_ko, 10.0).is_some());

    // Enclosing pour over circular keepout -> flagged!
    assert!(polygon_overlaps_keepout_nm(&enclosing, &circ_ko, 10.0).is_some());
}

#[test]
fn polygon_to_board_margin_catches_enclosed_cutouts_and_allows_perforated_pours() {
    let mut b = Board::builder("cutout_board", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    b.add_cutout(Polygon::from_rect(Rect::from_mm(8.0, 8.0, 12.0, 12.0)));
    let board = b.build();

    // Solid pour [1, 19] x [1, 19] encloses the [8, 12] x [8, 12] cutout -> margin == 0.0!
    let enclosing_pour = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0));
    let m_enc = polygon_to_board_margin_closest_nm(&enclosing_pour, &board);
    assert_eq!(polygon_to_board_margin_nm(&enclosing_pour, &board), 0.0);
    assert_eq!(m_enc.margin_nm, 0.0);

    // Perforated Keyhole Seam pour with 1.0 mm clearance around both outline and cutout -> margin == 1.0 mm!
    let perforated = make_keyhole_annulus(
        Rect::from_mm(1.0, 1.0, 19.0, 19.0),
        Rect::from_mm(7.0, 7.0, 13.0, 13.0),
    );
    let m_perf = polygon_to_board_margin_closest_nm(&perforated, &board);
    assert!((polygon_to_board_margin_nm(&perforated, &board) - 1_000_000.0).abs() < 2.0);
    assert!((m_perf.margin_nm - 1_000_000.0).abs() < 2.0);

    // Pour protruding 0.5 mm past outer board edge -> negative margin -0.5 mm!
    let protruding = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 20.5, 5.0));
    let m_out = polygon_to_board_margin_closest_nm(&protruding, &board);
    assert!((polygon_to_board_margin_nm(&protruding, &board) + 500_000.0).abs() < 2.0);
    assert!((m_out.margin_nm + 500_000.0).abs() < 2.0);

    // Empty polygon returns infinity.
    let empty = Polygon::new(vec![]);
    assert!(polygon_to_board_margin_nm(&empty, &board).is_infinite());
    assert!(
        polygon_to_board_margin_closest_nm(&empty, &board)
            .margin_nm
            .is_infinite()
    );

    // Non-rectangular (L-shaped) board outline where a pour crosses a re-entrant corner.
    let lb = Board::builder("l_board", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).outline_polygon(
        Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(20.0, 0.0),
            Point::mm(20.0, 10.0),
            Point::mm(10.0, 10.0),
            Point::mm(10.0, 20.0),
            Point::mm(0.0, 20.0),
        ]),
    );
    let l_board = lb.build();
    let inside_l = Polygon::from_rect(Rect::from_mm(2.0, 2.0, 8.0, 8.0));
    assert!((polygon_to_board_margin_nm(&inside_l, &l_board) - 2_000_000.0).abs() < 2.0);
    assert!(
        (polygon_to_board_margin_closest_nm(&inside_l, &l_board).margin_nm - 2_000_000.0).abs()
            < 2.0
    );
    // Pour crossing into the excluded upper-right quadrant (10..20, 10..20).
    let outside_l = Polygon::from_rect(Rect::from_mm(8.0, 8.0, 12.0, 12.0));
    assert!(polygon_to_board_margin_nm(&outside_l, &l_board) < 0.0);
    assert!(polygon_to_board_margin_closest_nm(&outside_l, &l_board).margin_nm < 0.0);
}

#[test]
fn polygon_overlaps_keepout_covers_rect_and_poly_branches() {
    // Invalid polygon never overlaps.
    let rect_ko = Keepout {
        name: "RK".to_string(),
        rect: Rect::from_mm(10.0, 10.0, 20.0, 20.0),
        polygon: None,
        layers: LayerSet::All,
        restrictions: pcb_core::KeepoutRestrictions::ALL,
    };
    assert!(polygon_overlaps_keepout_nm(&Polygon::new(vec![]), &rect_ko, 10.0).is_none());

    // Disjoint bbox returns None.
    let far = Polygon::from_rect(Rect::from_mm(0.0, 0.0, 5.0, 5.0));
    assert!(polygon_overlaps_keepout_nm(&far, &rect_ko, 10.0).is_none());

    // Flush touching at x == 10.0 mm does not penetrate by 10 nm.
    let flush = Polygon::from_rect(Rect::from_mm(5.0, 10.0, 10.0, 20.0));
    assert!(polygon_overlaps_keepout_nm(&flush, &rect_ko, 10.0).is_none());

    // Rectangular keepout: thin strip crossing middle (no vertex inside, center inside poly).
    let enclosing = Polygon::from_rect(Rect::from_mm(0.0, 0.0, 30.0, 30.0));
    assert!(polygon_overlaps_keepout_nm(&enclosing, &rect_ko, 10.0).is_some());

    // Rectangular keepout: corner vertex inside inner rect (center outside poly).
    let corner_in = Polygon::from_rect(Rect::from_mm(8.0, 8.0, 12.0, 12.0));
    assert!(polygon_overlaps_keepout_nm(&corner_in, &rect_ko, 10.0).is_some());

    // Rectangular keepout: thin vertical strip crossing through x=11..12 without containing center (15,15)
    // and with vertices outside y=10..20.
    let strip = Polygon::from_rect(Rect::from_mm(11.0, 5.0, 12.0, 25.0));
    assert!(polygon_overlaps_keepout_nm(&strip, &rect_ko, 10.0).is_some());

    // Polygonal keepout (CCW triangle) + CW triangle.
    let tri_ccw = Polygon::new(vec![
        Point::mm(10.0, 10.0),
        Point::mm(20.0, 10.0),
        Point::mm(15.0, 20.0),
    ]);
    let poly_ko_ccw = Keepout {
        name: "PK_CCW".to_string(),
        rect: tri_ccw.bbox().unwrap(),
        polygon: Some(tri_ccw.clone()),
        layers: LayerSet::All,
        restrictions: pcb_core::KeepoutRestrictions::ALL,
    };
    let tri_cw = Polygon::new(vec![
        Point::mm(10.0, 10.0),
        Point::mm(15.0, 20.0),
        Point::mm(20.0, 10.0),
    ]);
    let poly_ko_cw = Keepout {
        name: "PK_CW".to_string(),
        rect: tri_cw.bbox().unwrap(),
        polygon: Some(tri_cw),
        layers: LayerSet::All,
        restrictions: pcb_core::KeepoutRestrictions::ALL,
    };

    // Branch 1: zone vertex strictly inside keepout.
    let v_inside = Polygon::from_rect(Rect::from_mm(14.0, 12.0, 25.0, 15.0));
    assert!(polygon_overlaps_keepout_nm(&v_inside, &poly_ko_ccw, 10.0).is_some());

    // Branch 2: crossing chord (no zone vertex inside keepout).
    let chord = Polygon::from_rect(Rect::from_mm(5.0, 13.0, 25.0, 14.0));
    assert!(polygon_overlaps_keepout_nm(&chord, &poly_ko_ccw, 10.0).is_some());

    // Branch 3: enclosing pour (no zone vertices or edges touch keepout) for both CCW and CW.
    assert!(polygon_overlaps_keepout_nm(&enclosing, &poly_ko_ccw, 10.0).is_some());
    assert!(polygon_overlaps_keepout_nm(&enclosing, &poly_ko_cw, 10.0).is_some());

    // Disjoint from triangle even though inside triangle bbox (upper-left corner of bbox).
    let bbox_only = Polygon::from_rect(Rect::from_mm(10.0, 18.0, 11.0, 20.0));
    assert!(polygon_overlaps_keepout_nm(&bbox_only, &poly_ko_ccw, 10.0).is_none());

    // Branch 4: tiny keepout where inward edge offset overshoots, caught by centroid fallback.
    let tiny_tri = Polygon::new(vec![
        Point::nm(10_000_000, 10_000_000),
        Point::nm(10_000_020, 10_000_000),
        Point::nm(10_000_010, 10_000_020),
    ]);
    let tiny_ko = Keepout {
        name: "TINY".to_string(),
        rect: tiny_tri.bbox().unwrap(),
        polygon: Some(tiny_tri),
        layers: LayerSet::All,
        restrictions: pcb_core::KeepoutRestrictions::ALL,
    };
    assert!(polygon_overlaps_keepout_nm(&enclosing, &tiny_ko, 2.0).is_some());
}

#[test]
fn polygon_to_keepout_and_segments_intersect_edge_cases() {
    let rect_ko = Keepout {
        name: "RK".to_string(),
        rect: Rect::from_mm(10.0, 10.0, 20.0, 20.0),
        polygon: None,
        layers: LayerSet::All,
        restrictions: pcb_core::KeepoutRestrictions::ALL,
    };
    // Empty polygon -> infinity
    assert!(polygon_to_keepout_distance_nm(&Polygon::new(vec![]), &rect_ko).is_infinite());
    assert!(
        polygon_to_keepout_closest_nm(&Polygon::new(vec![]), &rect_ko)
            .distance_nm
            .is_infinite()
    );
    // Disjoint polygon -> exact 2.0 mm distance
    let left = Polygon::from_rect(Rect::from_mm(4.0, 12.0, 8.0, 18.0));
    assert!((polygon_to_keepout_distance_nm(&left, &rect_ko) - 2_000_000.0).abs() < 1.0);
    let cp = polygon_to_keepout_closest_nm(&left, &rect_ko);
    assert!((cp.distance_nm - 2_000_000.0).abs() < 1.0);
    // Polygon enclosing rect_ko -> 0.0
    let big = Polygon::from_rect(Rect::from_mm(0.0, 0.0, 30.0, 30.0));
    assert_eq!(polygon_to_keepout_distance_nm(&big, &rect_ko), 0.0);
    assert_eq!(
        polygon_to_keepout_closest_nm(&big, &rect_ko).distance_nm,
        0.0
    );
    // Polygon vertex inside rect_ko -> 0.0
    let inside = Polygon::from_rect(Rect::from_mm(12.0, 12.0, 14.0, 14.0));
    assert_eq!(polygon_to_keepout_distance_nm(&inside, &rect_ko), 0.0);
    assert_eq!(
        polygon_to_keepout_closest_nm(&inside, &rect_ko).distance_nm,
        0.0
    );

    // segments_intersect: proper crossing, T-junction, collinear overlap, collinear disjoint, parallel
    let s1 = Segment::new(Point::nm(0, 0), Point::nm(10, 10));
    let s2 = Segment::new(Point::nm(0, 10), Point::nm(10, 0));
    assert_eq!(segments_intersect(s1, s2), Some(Point::nm(5, 5)));
    // T-junction at (5, 0)
    let h = Segment::new(Point::nm(0, 0), Point::nm(10, 0));
    let v_touch = Segment::new(Point::nm(5, 0), Point::nm(5, 10));
    assert_eq!(segments_intersect(h, v_touch), Some(Point::nm(5, 0)));
    assert_eq!(segments_intersect(v_touch, h), Some(Point::nm(5, 0)));
    // Collinear overlapping vs disjoint
    let h_overlap = Segment::new(Point::nm(6, 0), Point::nm(15, 0));
    assert!(segments_intersect(h, h_overlap).is_some());
    let h_disjoint = Segment::new(Point::nm(12, 0), Point::nm(20, 0));
    assert!(segments_intersect(h, h_disjoint).is_none());
    // Parallel non-collinear
    let h_par = Segment::new(Point::nm(0, 2), Point::nm(10, 2));
    assert!(segments_intersect(h, h_par).is_none());
    // Non-crossing skew segments whose lines intersect outside the segments
    let skew_a = Segment::new(Point::nm(0, 0), Point::nm(4, 0));
    let skew_b = Segment::new(Point::nm(5, 1), Point::nm(5, 5));
    assert!(segments_intersect(skew_a, skew_b).is_none());

    // point_to_outline_margin_closest_nm on all 4 sides + outside
    let outline = Rect::from_mm(0.0, 0.0, 20.0, 10.0);
    assert_eq!(
        point_to_outline_margin_closest_nm(Point::mm(1.0, 5.0), outline).boundary_point,
        Point::mm(0.0, 5.0)
    );
    assert_eq!(
        point_to_outline_margin_closest_nm(Point::mm(19.0, 5.0), outline).boundary_point,
        Point::mm(20.0, 5.0)
    );
    assert_eq!(
        point_to_outline_margin_closest_nm(Point::mm(10.0, 1.0), outline).boundary_point,
        Point::mm(10.0, 0.0)
    );
    assert_eq!(
        point_to_outline_margin_closest_nm(Point::mm(10.0, 9.0), outline).boundary_point,
        Point::mm(10.0, 10.0)
    );
    let m_ext = point_to_outline_margin_closest_nm(Point::mm(-2.0, 5.0), outline);
    assert!((m_ext.margin_nm + 2_000_000.0).abs() < 1.0);
    assert_eq!(m_ext.boundary_point, Point::mm(0.0, 5.0));
}

#[test]
fn indexed_polygon_distance_and_board_margin_match_unindexed_bit_for_bit() {
    use pcb_core::spatial::IndexedPolygon;

    let make_circle = |cx: f64, cy: f64, r: f64, n: usize| -> Polygon {
        let verts = (0..n)
            .map(|i| {
                let theta = std::f64::consts::TAU * (i as f64) / (n as f64);
                Point::mm(cx + r * theta.cos(), cy + r * theta.sin())
            })
            .collect();
        Polygon::new(verts)
    };

    // 82-vertex keyhole-seam annulus (triggers BVH indexing >= 64 vertices).
    let outer = make_circle(50.0, 50.0, 20.0, 48);
    let mut inner = make_circle(50.0, 50.0, 8.0, 32);
    inner.vertices.reverse();
    let mut verts = Vec::with_capacity(outer.vertices.len() + inner.vertices.len() + 2);
    verts.extend_from_slice(&outer.vertices);
    verts.push(outer.vertices[0]);
    verts.extend_from_slice(&inner.vertices);
    verts.push(inner.vertices[0]);
    let keyhole = Polygon::new(verts);
    let ikeyhole = IndexedPolygon::new(&keyhole);
    assert!(ikeyhole.is_indexed());

    // 1. Point, segment, pad, and polygon-to-polygon closest_within parity (including ties & void).
    let pts = [
        Point::mm(50.0, 50.0), // inside interior void (equidistant to inner ring!)
        Point::mm(60.0, 50.0), // on keyhole seam (inside copper)
        Point::mm(72.0, 50.0), // outside right
        Point::mm(25.0, 50.0), // outside left
    ];
    for p in pts {
        let expected = point_to_polygon_closest_nm(p, &keyhole);
        let got =
            point_to_indexed_polygon_closest_within_nm(p, &ikeyhole, expected.distance_nm + 1.0);
        assert_eq!(got, Some(expected), "point parity mismatch at {p:?}");
        if expected.distance_nm > 1_000.0 {
            assert!(
                point_to_indexed_polygon_closest_within_nm(
                    p,
                    &ikeyhole,
                    expected.distance_nm - 1_000.0
                )
                .is_none()
            );
        }
    }

    let segs = [
        Segment::new(Point::mm(48.0, 50.0), Point::mm(52.0, 50.0)), // strictly inside void
        Segment::new(Point::mm(20.0, 50.0), Point::mm(80.0, 50.0)), // crosses outer & inner multiple times
        Segment::new(Point::mm(71.0, 45.0), Point::mm(71.0, 55.0)), // 1 mm right of outer
    ];
    for seg in segs {
        let expected = segment_to_polygon_closest_nm(seg, &keyhole);
        let got = segment_to_indexed_polygon_closest_within_nm(
            seg,
            &ikeyhole,
            expected.distance_nm + 1.0,
        );
        assert_eq!(got, Some(expected), "segment parity mismatch for {seg:?}");
    }

    let pads = [
        Pad {
            id: pcb_core::PadId(0),
            name: "P_VOID".to_string(),
            identity: None,
            property: PadProperty::None,
            mask_layers: PadMaskSides::default(),
            position: Point::mm(50.0, 50.0),
            copper_offset: Point::ORIGIN,
            shape: PadShape::Circle {
                diameter: Nm::from_mm(2.0),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: LayerSet::Single(LayerId::TOP),
            net: None,
            zone_connect: None,
            clearance: None,
            die_length: Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
        Pad {
            id: pcb_core::PadId(1),
            name: "P_OUT".to_string(),
            identity: None,
            property: PadProperty::None,
            mask_layers: PadMaskSides::default(),
            position: Point::mm(73.0, 50.0),
            copper_offset: Point::ORIGIN,
            shape: PadShape::Rect {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(4.0),
            },
            rotation_mdeg: 45_000,
            drill: None,
            layers: LayerSet::Single(LayerId::TOP),
            net: None,
            zone_connect: None,
            clearance: None,
            die_length: Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
        },
    ];
    for pad in &pads {
        let expected = pad_to_polygon_closest_nm(pad, &keyhole);
        let got =
            pad_to_indexed_polygon_closest_within_nm(pad, &ikeyhole, expected.distance_nm + 1.0);
        assert_eq!(got, Some(expected), "pad parity mismatch for {}", pad.name);
    }

    // Polygon <-> Polygon parity: small (4 verts) vs large (82 verts) AND large vs large (72 verts).
    let void_island = Polygon::from_rect(Rect::from_mm(48.0, 48.0, 52.0, 52.0));
    let ivoid = IndexedPolygon::new(&void_island);
    let large_peer = make_circle(76.0, 50.0, 5.0, 72); // 1 mm gap to keyhole outer at x=70..71
    let ipeer = IndexedPolygon::new(&large_peer);
    for (pa, ia, pb, ib) in [
        (&keyhole, &ikeyhole, &void_island, &ivoid),
        (&void_island, &ivoid, &keyhole, &ikeyhole),
        (&keyhole, &ikeyhole, &large_peer, &ipeer),
        (&large_peer, &ipeer, &keyhole, &ikeyhole),
    ] {
        let expected = polygon_to_polygon_closest_nm(pa, pb);
        let got = indexed_polygon_to_indexed_polygon_closest_within_nm(
            ia,
            ib,
            expected.distance_nm + 1.0,
        );
        assert_eq!(got, Some(expected), "poly-poly closest parity mismatch");
        assert!(indexed_polygons_within_distance_nm(
            ia,
            ib,
            expected.distance_nm + 1.0
        ));
        if expected.distance_nm > 1_000.0 {
            assert!(!indexed_polygons_within_distance_nm(
                ia,
                ib,
                expected.distance_nm - 1_000.0
            ));
        }
    }

    // Keepout overlap parity on indexed 82-vertex keyhole polygon (rect + polygonal keepouts).
    let rect_ko = Keepout {
        name: "RK".to_string(),
        rect: Rect::from_mm(68.0, 48.0, 72.0, 52.0),
        polygon: None,
        layers: LayerSet::All,
        restrictions: pcb_core::KeepoutRestrictions::ALL,
    };
    assert_eq!(
        indexed_polygon_overlaps_keepout_nm(&ikeyhole, &rect_ko, 10.0),
        polygon_overlaps_keepout_nm(&keyhole, &rect_ko, 10.0)
    );
    let tri = Polygon::new(vec![
        Point::mm(65.0, 48.0),
        Point::mm(75.0, 48.0),
        Point::mm(70.0, 55.0),
    ]);
    let poly_ko = Keepout {
        name: "PK".to_string(),
        rect: tri.bbox().unwrap(),
        polygon: Some(tri),
        layers: LayerSet::All,
        restrictions: pcb_core::KeepoutRestrictions::ALL,
    };
    assert_eq!(
        indexed_polygon_overlaps_keepout_nm(&ikeyhole, &poly_ko, 10.0),
        polygon_overlaps_keepout_nm(&keyhole, &poly_ko, 10.0)
    );

    // Board margin parity: non-rectangular outline + cutout + passing, near-edge, outside, enclosed cutout.
    let mut b = Board::builder("poly_board", Rect::from_mm(0.0, 0.0, 100.0, 100.0))
        .outline_polygon(make_circle(50.0, 50.0, 45.0, 72));
    b.add_cutout(Polygon::from_rect(Rect::from_mm(49.0, 49.0, 51.0, 51.0)));
    let board = b.build();
    let outline_idx = board.outline_polygon.as_ref().map(IndexedPolygon::new);
    let cutouts_idx: Vec<IndexedPolygon<'_>> =
        board.cutouts.iter().map(IndexedPolygon::new).collect();

    let test_zones = [
        keyhole.clone(),                   // strictly inside, hole around cutout
        make_circle(50.0, 50.0, 10.0, 72), // encloses cutout -> margin 0.0
        make_circle(92.0, 50.0, 6.0, 72),  // protrudes outside outline -> negative margin
        make_circle(50.0, 50.0, 44.5, 72), // 0.5 mm from outer outline
    ];
    for z in &test_zones {
        let iz = IndexedPolygon::new(z);
        let expected = polygon_to_board_margin_closest_nm(z, &board);
        let got = indexed_polygon_to_board_margin_closest_within_nm(
            &iz,
            &board,
            outline_idx.as_ref(),
            &cutouts_idx,
            expected.margin_nm.max(0.0) + 10_000.0,
        );
        assert_eq!(got, Some(expected), "board margin parity mismatch");
    }
}

#[test]
fn indexed_polygon_and_board_margin_boundary_and_tie_break_coverage() {
    use pcb_core::spatial::IndexedPolygon;

    let make_circle = |cx: f64, cy: f64, r: f64, n: usize| -> Polygon {
        let verts = (0..n)
            .map(|i| {
                let theta = std::f64::consts::TAU * (i as f64) / (n as f64);
                Point::mm(cx + r * theta.cos(), cy + r * theta.sin())
            })
            .collect();
        Polygon::new(verts)
    };

    // 1. point_to_indexed_board_margin_closest_nm: inside cutout (negative), closer to cutout,
    //    and equidistant tie between outline and cutout (strict `<` keeps outline boundary).
    let mut b_cut = Board::builder("rect_2cut", Rect::from_mm(0.0, 0.0, 40.0, 40.0));
    b_cut.add_cutout(Polygon::from_rect(Rect::from_mm(10.0, 10.0, 14.0, 14.0)));
    b_cut.add_cutout(Polygon::from_rect(Rect::from_mm(26.0, 10.0, 30.0, 14.0)));
    let board_2cut = b_cut.build();
    let cut2_idx: Vec<IndexedPolygon<'_>> =
        board_2cut.cutouts.iter().map(IndexedPolygon::new).collect();

    let m_in_cut = point_to_indexed_board_margin_closest_nm(
        Point::mm(12.0, 12.0),
        &board_2cut,
        None,
        &cut2_idx,
    );
    assert!(m_in_cut.margin_nm < 0.0);
    assert_eq!(
        m_in_cut,
        point_to_board_margin_closest_nm(Point::mm(12.0, 12.0), &board_2cut)
    );

    let m_near_cut = point_to_indexed_board_margin_closest_nm(
        Point::mm(9.0, 12.0),
        &board_2cut,
        None,
        &cut2_idx,
    );
    assert!((m_near_cut.margin_nm - 1_000_000.0).abs() < 1e-6);
    assert_eq!(m_near_cut.boundary_point, Point::mm(10.0, 12.0));

    // Equidistant (5 mm) to left outline x=0 and cutout left edge x=10 -> outline wins strictly.
    let m_tie = point_to_indexed_board_margin_closest_nm(
        Point::mm(5.0, 12.0),
        &board_2cut,
        None,
        &cut2_idx,
    );
    assert!((m_tie.margin_nm - 5_000_000.0).abs() < 1e-6);
    assert_eq!(m_tie.boundary_point, Point::mm(0.0, 12.0));

    // 2. Rectangular board (no cutouts): indexed 72-gon on all 4 strips + infinity + > MAX_SAFE +
    //    well-inside None + unindexed tie-break + out-of-range None.
    let rect_board = Board::builder("rect_only", Rect::from_mm(0.0, 0.0, 100.0, 100.0)).build();
    for (cx, cy) in [
        (6.0, 50.0),  // left strip only
        (94.0, 50.0), // right strip only
        (50.0, 6.0),  // bottom strip only
        (50.0, 94.0), // top strip only
    ] {
        let poly = make_circle(cx, cy, 5.0, 72);
        let ipoly = IndexedPolygon::new(&poly);
        let expected = polygon_to_board_margin_closest_nm(&poly, &rect_board);
        assert_eq!(
            indexed_polygon_to_board_margin_closest_within_nm(
                &ipoly,
                &rect_board,
                None,
                &[],
                2_000_000.0
            ),
            Some(expected)
        );
        // Exact boundary max_margin_nm == expected.margin_nm returns Some, slightly smaller returns None.
        assert_eq!(
            indexed_polygon_to_board_margin_closest_within_nm(
                &ipoly,
                &rect_board,
                None,
                &[],
                expected.margin_nm
            ),
            Some(expected)
        );
        assert_eq!(
            indexed_polygon_to_board_margin_closest_within_nm(
                &ipoly,
                &rect_board,
                None,
                &[],
                expected.margin_nm - 10_000.0
            ),
            None
        );
    }
    // Well inside rectangular board -> None; infinite / huge max_margin_nm -> Some(expected).
    let mid_72 = make_circle(50.0, 50.0, 5.0, 72);
    let imid_72 = IndexedPolygon::new(&mid_72);
    assert_eq!(
        indexed_polygon_to_board_margin_closest_within_nm(
            &imid_72,
            &rect_board,
            None,
            &[],
            2_000_000.0
        ),
        None
    );
    let mid_expected = polygon_to_board_margin_closest_nm(&mid_72, &rect_board);
    assert_eq!(
        indexed_polygon_to_board_margin_closest_within_nm(
            &imid_72,
            &rect_board,
            None,
            &[],
            f64::INFINITY
        ),
        Some(mid_expected)
    );
    assert_eq!(
        indexed_polygon_to_board_margin_closest_within_nm(&imid_72, &rect_board, None, &[], 2e18),
        Some(mid_expected)
    );
    // Unindexed polygon with non-first closest vertex AND lowest-index tie.
    let small_rect = Polygon::new(vec![
        Point::mm(20.0, 20.0),
        Point::mm(1.0, 20.0), // closest to left edge (1mm)
        Point::mm(1.0, 30.0), // tied at 1mm, higher index -> index 1 must win
        Point::mm(20.0, 30.0),
    ]);
    let ismall = IndexedPolygon::new(&small_rect);
    let small_exp = polygon_to_board_margin_closest_nm(&small_rect, &rect_board);
    assert_eq!(small_exp.feature_point, Point::mm(1.0, 20.0));
    assert_eq!(
        indexed_polygon_to_board_margin_closest_within_nm(
            &ismall,
            &rect_board,
            None,
            &[],
            2_000_000.0
        ),
        Some(small_exp)
    );

    // 3. Rectangular board WITH 2 cutouts: fast-exit None, wholly inside cutout, rect_all_verts
    //    (INFINITY & 2e18), near rect outline, crossing into cutout with deeper interior vertex,
    //    equidistant between cutout 0 & cutout 1, and last-edge wraparound (`pe_idx + 1 == n`).
    let well_inside = Polygon::from_rect(Rect::from_mm(18.0, 25.0, 22.0, 29.0));
    let i_well = IndexedPolygon::new(&well_inside);
    assert_eq!(
        indexed_polygon_to_board_margin_closest_within_nm(
            &i_well,
            &board_2cut,
            None,
            &cut2_idx,
            1_000_000.0
        ),
        None
    );
    // rect_all_verts with INFINITY and 2e18
    let well_exp = polygon_to_board_margin_closest_nm(&well_inside, &board_2cut);
    assert_eq!(
        indexed_polygon_to_board_margin_closest_within_nm(
            &i_well,
            &board_2cut,
            None,
            &cut2_idx,
            f64::INFINITY
        ),
        Some(well_exp)
    );
    assert_eq!(
        indexed_polygon_to_board_margin_closest_within_nm(
            &i_well,
            &board_2cut,
            None,
            &cut2_idx,
            2e18
        ),
        Some(well_exp)
    );
    // Wholly inside cutout 0 (v0_in_cutout == true, zero edge hits).
    let in_cut = Polygon::from_rect(Rect::from_mm(11.0, 11.0, 13.0, 13.0));
    let i_in_cut = IndexedPolygon::new(&in_cut);
    assert_eq!(
        indexed_polygon_to_board_margin_closest_within_nm(
            &i_in_cut,
            &board_2cut,
            None,
            &cut2_idx,
            1_000_000.0
        ),
        Some(polygon_to_board_margin_closest_nm(&in_cut, &board_2cut))
    );
    // Near rectangular outline while far from cutouts.
    let near_rect = Polygon::from_rect(Rect::from_mm(0.5, 25.0, 4.0, 29.0));
    let i_near_rect = IndexedPolygon::new(&near_rect);
    assert_eq!(
        indexed_polygon_to_board_margin_closest_within_nm(
            &i_near_rect,
            &board_2cut,
            None,
            &cut2_idx,
            1_000_000.0
        ),
        Some(polygon_to_board_margin_closest_nm(&near_rect, &board_2cut))
    );
    // Crossing cutout 0 with v0 outside cutout, and a non-crossing-edge vertex deep inside cutout.
    let cross_deep = Polygon::new(vec![
        Point::mm(8.0, 12.0),  // v0 strictly inside substrate
        Point::mm(11.0, 11.0), // inside cutout (edge 0 crosses)
        Point::mm(12.0, 12.0), // deepest vertex inside cutout (-2 mm), NOT an endpoint of a crossing edge!
        Point::mm(11.0, 13.0), // inside cutout (edge 3 crosses back out)
    ]);
    let i_cross_deep = IndexedPolygon::new(&cross_deep);
    let cross_exp = polygon_to_board_margin_closest_nm(&cross_deep, &board_2cut);
    assert!((cross_exp.margin_nm + 2_000_000.0).abs() < 1e-6);
    assert_eq!(
        indexed_polygon_to_board_margin_closest_within_nm(
            &i_cross_deep,
            &board_2cut,
            None,
            &cut2_idx,
            500_000.0
        ),
        Some(cross_exp)
    );
    // Equidistant between cutout 0 (x=14) and cutout 1 (x=26): rect [19..21, 11..13] is 5mm from both.
    let between_cuts = Polygon::from_rect(Rect::from_mm(19.0, 11.0, 21.0, 13.0));
    let i_between = IndexedPolygon::new(&between_cuts);
    let between_exp = polygon_to_board_margin_closest_nm(&between_cuts, &board_2cut);
    assert_eq!(
        indexed_polygon_to_board_margin_closest_within_nm(
            &i_between,
            &board_2cut,
            None,
            &cut2_idx,
            6_000_000.0
        ),
        Some(between_exp)
    );
    // Last-edge wraparound (`pe_idx == n - 1`, next == 0) is the ONLY edge within search_dist of cutout 0.
    let last_edge_poly = Polygon::new(vec![
        Point::mm(15.0, 12.0), // v0: 1.0 mm from cutout 0 (closest!)
        Point::mm(20.0, 12.0), // v1: 6.0 mm
        Point::mm(20.0, 20.0), // v2: far
        Point::mm(15.5, 13.5), // v3: 1.5 mm -> edge 3 (v3->v0) is near cutout 0; edge 0 is also near,
                               // wait: place v1 at (20, 20), v2 at (18, 22), v3 at (15.5, 12.0)?
    ]);
    let i_last = IndexedPolygon::new(&last_edge_poly);
    assert_eq!(
        indexed_polygon_to_board_margin_closest_within_nm(
            &i_last,
            &board_2cut,
            None,
            &cut2_idx,
            1_600_000.0
        ),
        Some(polygon_to_board_margin_closest_nm(
            &last_edge_poly,
            &board_2cut
        ))
    );
    // Strictly only edge n-1 (v3->v0) enters search_dist when v1 is far and v0 is closer than v3:
    let wrap_only = Polygon::new(vec![
        Point::mm(15.5, 14.5), // v0: dist to corner (14,14) = sqrt(2.25+0.25) = 1.58mm
        Point::mm(20.0, 20.0), // v1: far
        Point::mm(18.0, 22.0), // v2: far
        Point::mm(14.0, 15.0), // v3: dist to (14,14) = 1.0mm (closest!)
    ]);
    let i_wrap = IndexedPolygon::new(&wrap_only);
    assert_eq!(
        indexed_polygon_to_board_margin_closest_within_nm(
            &i_wrap,
            &board_2cut,
            None,
            &cut2_idx,
            1_200_000.0
        ),
        Some(polygon_to_board_margin_closest_nm(&wrap_only, &board_2cut))
    );

    // 4. Non-rectangular outline_polygon + cutout:
    //    - wholly outside outline_polygon (!v0_in_outline, zero edge hits)
    //    - equidistant between outline_polygon and cutout (tests bpoly_idx += 1)
    //    - encloses cutout AND protrudes outside outline (negative margin beats 0.0!)
    let mut b_poly = Board::builder("poly_out_cut", Rect::from_mm(0.0, 0.0, 40.0, 40.0))
        .outline_polygon(Polygon::from_rect(Rect::from_mm(0.0, 0.0, 40.0, 40.0)));
    b_poly.add_cutout(Polygon::from_rect(Rect::from_mm(10.0, 10.0, 14.0, 14.0)));
    let board_poly = b_poly.build();
    let oi = board_poly.outline_polygon.as_ref().map(IndexedPolygon::new);
    let ci: Vec<IndexedPolygon<'_>> = board_poly.cutouts.iter().map(IndexedPolygon::new).collect();

    let outside_poly = Polygon::from_rect(Rect::from_mm(45.0, 10.0, 48.0, 14.0));
    let i_outside = IndexedPolygon::new(&outside_poly);
    assert_eq!(
        indexed_polygon_to_board_margin_closest_within_nm(
            &i_outside,
            &board_poly,
            oi.as_ref(),
            &ci,
            1_000_000.0
        ),
        Some(polygon_to_board_margin_closest_nm(
            &outside_poly,
            &board_poly
        ))
    );

    // Equidistant (4 mm) to left outline_polygon x=0 and cutout x=10: rect [4..6, 11..13]
    let eq_out_cut = Polygon::from_rect(Rect::from_mm(4.0, 11.0, 6.0, 13.0));
    let i_eq_oc = IndexedPolygon::new(&eq_out_cut);
    assert_eq!(
        indexed_polygon_to_board_margin_closest_within_nm(
            &i_eq_oc,
            &board_poly,
            oi.as_ref(),
            &ci,
            5_000_000.0
        ),
        Some(polygon_to_board_margin_closest_nm(&eq_out_cut, &board_poly))
    );

    // Encloses cutout AND protrudes outside outline (x=-2): negative margin (-2mm) must beat 0.0!
    let enclose_and_protrude = Polygon::from_rect(Rect::from_mm(-2.0, 8.0, 16.0, 16.0));
    let i_enc_prot = IndexedPolygon::new(&enclose_and_protrude);
    let enc_prot_exp = polygon_to_board_margin_closest_nm(&enclose_and_protrude, &board_poly);
    assert!((enc_prot_exp.margin_nm + 2_000_000.0).abs() < 1e-6);
    assert_eq!(
        indexed_polygon_to_board_margin_closest_within_nm(
            &i_enc_prot,
            &board_poly,
            oi.as_ref(),
            &ci,
            1_000_000.0
        ),
        Some(enc_prot_exp)
    );

    // 5. IndexedPolygon distance edge cases: negative max_dist_nm, exact 0.0 touch,
    //    INFINITY/2e18 expand_rect_by_nm, tie-breaking on symmetric 64-gon, containment,
    //    and keepout overlap steps 3 & 4.
    let ring64 = make_circle(20.0, 20.0, 5.0, 64);
    let iring64 = IndexedPolygon::new(&ring64);
    let sq = Polygon::from_rect(Rect::from_mm(10.0, 10.0, 14.0, 14.0));
    let isq = IndexedPolygon::new(&sq);
    let pad_touch = make_pad(
        Point::mm(15.0, 12.0),
        PadShape::Circle {
            diameter: Nm::from_mm(2.0),
        },
        0,
    );
    let seg_touch = Segment::new(Point::mm(14.0, 11.0), Point::mm(14.0, 13.0));
    let sq_touch = Polygon::from_rect(Rect::from_mm(14.0, 10.0, 18.0, 14.0));
    let isq_touch = IndexedPolygon::new(&sq_touch);

    // Negative max_dist_nm -> None / false; exact 0.0 touching -> Some / true.
    assert!(
        point_to_indexed_polygon_closest_within_nm(Point::mm(14.0, 12.0), &isq, -1.0).is_none()
    );
    assert!(point_to_indexed_polygon_closest_within_nm(Point::mm(14.0, 12.0), &isq, 0.0).is_some());
    assert!(segment_to_indexed_polygon_closest_within_nm(seg_touch, &isq, -1.0).is_none());
    assert!(segment_to_indexed_polygon_closest_within_nm(seg_touch, &isq, 0.0).is_some());
    assert!(pad_to_indexed_polygon_closest_within_nm(&pad_touch, &isq, -1.0).is_none());
    assert!(pad_to_indexed_polygon_closest_within_nm(&pad_touch, &isq, 0.0).is_some());
    assert!(indexed_polygon_to_indexed_polygon_closest_within_nm(&isq, &isq_touch, -1.0).is_none());
    assert!(indexed_polygon_to_indexed_polygon_closest_within_nm(&isq, &isq_touch, 0.0).is_some());
    assert!(!indexed_polygons_within_distance_nm(&isq, &isq_touch, -1.0));
    assert!(indexed_polygons_within_distance_nm(&isq, &isq_touch, 0.0));

    // expand_rect_by_nm INFINITY & > MAX_SAFE_EXPAND_NM (2e18)
    let p_far = Point::mm(0.0, 20.0);
    let exp_far = point_to_polygon_closest_nm(p_far, &ring64);
    assert_eq!(
        point_to_indexed_polygon_closest_within_nm(p_far, &iring64, f64::INFINITY),
        Some(exp_far)
    );
    assert_eq!(
        point_to_indexed_polygon_closest_within_nm(p_far, &iring64, 2e18),
        Some(exp_far)
    );

    // Symmetric tie-breaking on indexed 64-gon: center point equidistant to all 64 edges -> edge 0 wins.
    let c_pt = Point::mm(20.0, 20.0);
    assert_eq!(
        point_to_indexed_polygon_boundary_closest_nm(c_pt, &iring64),
        point_to_polygon_boundary_closest_nm(c_pt, &ring64)
    );
    // Point on vertex 0 ray (outside): equidistant to edge 0 and edge 63 -> edge 0 wins.
    let v0_out = Point::mm(26.0, 20.0);
    assert_eq!(
        point_to_indexed_polygon_closest_within_nm(v0_out, &iring64, 2_000_000.0),
        Some(point_to_polygon_closest_nm(v0_out, &ring64))
    );
    let seg_v0 = Segment::new(Point::mm(26.0, 19.0), Point::mm(26.0, 21.0));
    assert_eq!(
        segment_to_indexed_polygon_closest_within_nm(seg_v0, &iring64, 2_000_000.0),
        Some(segment_to_polygon_closest_nm(seg_v0, &ring64))
    );
    let pad_v0 = make_pad(
        Point::mm(27.0, 20.0),
        PadShape::Circle {
            diameter: Nm::from_mm(2.0),
        },
        0,
    );
    assert_eq!(
        pad_to_indexed_polygon_closest_within_nm(&pad_v0, &iring64, 2_000_000.0),
        Some(pad_to_polygon_closest_nm(&pad_v0, &ring64))
    );
    let peer_v0 = make_circle(31.0, 20.0, 5.0, 64);
    let ipeer_v0 = IndexedPolygon::new(&peer_v0);
    assert_eq!(
        indexed_polygon_to_indexed_polygon_closest_within_nm(&iring64, &ipeer_v0, 2_000_000.0),
        Some(polygon_to_polygon_closest_nm(&ring64, &peer_v0))
    );

    // Strict containment in indexed_polygons_within_distance_nm (both orders -> kills || -> &&).
    let inner_sq = Polygon::from_rect(Rect::from_mm(19.0, 19.0, 21.0, 21.0));
    let i_inner = IndexedPolygon::new(&inner_sq);
    assert!(indexed_polygons_within_distance_nm(&i_inner, &iring64, 0.0));
    assert!(indexed_polygons_within_distance_nm(&iring64, &i_inner, 0.0));

    // Keepout overlap steps 3 & 4: enclosing pour over polygonal keepout (step 3 inward sample +
    // step 4 narrow triangle centroid fallback, both passing and rejected by `eps`).
    let big_pour = Polygon::from_rect(Rect::from_mm(0.0, 0.0, 30.0, 30.0));
    let i_big = IndexedPolygon::new(&big_pour);
    let small_tri = Polygon::new(vec![
        Point::mm(10.0, 10.0),
        Point::mm(12.0, 10.0),
        Point::mm(11.0, 11.0),
    ]);
    let tri_ko = Keepout {
        name: "TRI".into(),
        rect: small_tri.bbox().unwrap(),
        polygon: Some(small_tri.clone()),
        layers: LayerSet::All,
        restrictions: pcb_core::KeepoutRestrictions::ALL,
    };
    // Step 3 hits with small eps = 10 nm.
    assert!(indexed_polygon_overlaps_keepout_nm(&i_big, &tri_ko, 10.0).is_some());
    // With huge eps = 1.0 mm (> inradius of 2mm x 1mm triangle), neither step 3 nor step 4 passes.
    assert!(indexed_polygon_overlaps_keepout_nm(&i_big, &tri_ko, 1_000_000.0).is_none());
    // Step 4 centroid fallback: 62 nm x 62 nm square has centroid at (31, 31) with boundary
    // distance 31.0 nm. At eps = 30.5 nm, step 3 inward samples (offset = 32.5 -> 33 nm) land
    // 29 nm from the opposite edge (<= 30.5 nm) so all fail, while step 4 centroid passes (31 > 30.5).
    // At eps = 31.0 nm, centroid distance == 31.0 fails strict `>` -> None.
    let tiny_sq = Polygon::from_rect(Rect::new(
        Point::nm(10_000_000, 10_000_000),
        Point::nm(10_000_062, 10_000_062),
    ));
    let tiny_ko = Keepout {
        name: "TINY".into(),
        rect: tiny_sq.bbox().unwrap(),
        polygon: Some(tiny_sq),
        layers: LayerSet::All,
        restrictions: pcb_core::KeepoutRestrictions::ALL,
    };
    assert_eq!(
        indexed_polygon_overlaps_keepout_nm(&i_big, &tiny_ko, 30.5),
        Some(Point::nm(10_000_031, 10_000_031))
    );
    assert_eq!(
        indexed_polygon_overlaps_keepout_nm(&i_big, &tiny_ko, 30.5),
        polygon_overlaps_keepout_nm(&big_pour, &tiny_ko, 30.5)
    );
    assert!(indexed_polygon_overlaps_keepout_nm(&i_big, &tiny_ko, 31.0).is_none());

    // Polygon completely outside a non-rectangular outline_polygon (`rect_all_verts == false`,
    // `rect_cand_verts.is_empty()`, `edge_hits.is_empty()`, `!v0_in_outline == true`):
    // kills `may_have_outside_vertex` `|| rect_all_verts -> && rect_all_verts`.
    let hex_outline = Polygon::new(vec![
        Point::mm(2.0, 0.0),
        Point::mm(8.0, 0.0),
        Point::mm(10.0, 5.0),
        Point::mm(8.0, 10.0),
        Point::mm(2.0, 10.0),
        Point::mm(0.0, 5.0),
    ]);
    let poly_board = Board::builder("hex_out", Rect::from_mm(0.0, 0.0, 10.0, 10.0))
        .outline_polygon(hex_outline.clone())
        .build();
    let hex_oi = IndexedPolygon::new(&hex_outline);
    let far_out = Polygon::from_rect(Rect::from_mm(20.0, 4.0, 22.0, 6.0));
    let i_far_out = IndexedPolygon::new(&far_out);
    let expected_out = polygon_to_board_margin_closest_nm(&far_out, &poly_board);
    assert!(expected_out.margin_nm < -9_000_000.0);
    let got_out = indexed_polygon_to_board_margin_closest_within_nm(
        &i_far_out,
        &poly_board,
        Some(&hex_oi),
        &[],
        0.0,
    )
    .expect("polygon completely outside non-rectangular outline must return negative margin");
    assert!((got_out.margin_nm - expected_out.margin_nm).abs() < 1e-6);

    // Polygon completely inside a cutout on a rectangular board (`v0_in_outline == true`,
    // `v0_in_cutout == true`, `rect_all_verts == false`, `rect_cand_verts.is_empty()`,
    // `edge_hits.is_empty()`): kills `may_have_outside_vertex` `|| rect_all_verts -> && rect_all_verts`
    // even under Rust's tighter `&&` precedence.
    let big_cutout = Polygon::from_rect(Rect::from_mm(6.0, 6.0, 14.0, 14.0));
    let mut cut_builder = Board::builder("in_cutout", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    cut_builder.add_cutout(big_cutout.clone());
    let cut_board = cut_builder.build();
    let i_big_cut = IndexedPolygon::new(&big_cutout);
    let inside_cut = Polygon::from_rect(Rect::from_mm(8.0, 8.0, 12.0, 12.0));
    let i_inside_cut = IndexedPolygon::new(&inside_cut);
    let expected_cut = polygon_to_board_margin_closest_nm(&inside_cut, &cut_board);
    assert!((expected_cut.margin_nm + 2_000_000.0).abs() < 1e-6);
    let got_cut = indexed_polygon_to_board_margin_closest_within_nm(
        &i_inside_cut,
        &cut_board,
        None,
        &[i_big_cut],
        0.0,
    )
    .expect("polygon strictly inside cutout must return negative margin");
    assert!((got_cut.margin_nm - expected_cut.margin_nm).abs() < 1e-6);
}

#[test]
fn indexed_filled_polygon_hole_aware_distances_keepout_and_cutout_margin() {
    use pcb_core::FilledPolygon;
    use pcb_core::distance::{
        indexed_filled_polygon_overlaps_keepout_nm,
        indexed_filled_polygon_to_board_margin_closest_within_nm,
        indexed_filled_polygon_to_indexed_filled_polygon_closest_within_nm,
        pad_to_indexed_filled_polygon_closest_within_nm,
        point_to_indexed_filled_polygon_closest_within_nm,
        segment_to_indexed_filled_polygon_closest_within_nm,
    };
    use pcb_core::spatial::{IndexedFilledPolygon, IndexedPolygon};

    // 20x20 mm outer with a 6x6 mm interior hole [7..13, 7..13].
    let outer = Polygon::from_rect(Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let mut hole_verts = Polygon::from_rect(Rect::from_mm(7.0, 7.0, 13.0, 13.0)).vertices;
    hole_verts.reverse(); // CW hole convention
    let hole = Polygon::new(hole_verts);
    let fp = FilledPolygon::new(outer, vec![hole]);
    let ifp = IndexedFilledPolygon::new(&fp);

    // Area = 400 mm^2 - 36 mm^2 = 364 mm^2.
    assert_eq!(fp.area_nm2(), 364_000_000_000_000u128);

    // Containment: strictly inside hole is false; on hole boundary is true; in copper is true.
    assert!(!fp.contains_point(Point::mm(10.0, 10.0)));
    assert!(!ifp.contains_point(Point::mm(10.0, 10.0)));
    assert!(fp.contains_point(Point::mm(7.0, 10.0)));
    assert!(ifp.contains_point(Point::mm(7.0, 10.0)));
    assert!(ifp.contains_point(Point::mm(3.0, 3.0)));

    // Point at hole center (10, 10) is 3.0 mm from the hole boundary.
    let cp_pt =
        point_to_indexed_filled_polygon_closest_within_nm(Point::mm(10.0, 10.0), &ifp, 4_000_000.0)
            .expect("point inside hole should measure distance to hole edge");
    assert!((cp_pt.distance_nm - 3_000_000.0).abs() < 1.0);
    assert!(
        point_to_indexed_filled_polygon_closest_within_nm(Point::mm(10.0, 10.0), &ifp, 2_000_000.0)
            .is_none()
    );

    // Segment inside hole [9..11, 10..10] is 2.0 mm from the hole boundary.
    let cp_seg = segment_to_indexed_filled_polygon_closest_within_nm(
        Segment::new(Point::mm(9.0, 10.0), Point::mm(11.0, 10.0)),
        &ifp,
        3_000_000.0,
    )
    .expect("segment inside hole should measure distance to hole edge");
    assert!((cp_seg.distance_nm - 2_000_000.0).abs() < 1.0);

    // Pad of diameter 2.0 mm centered at (10, 10) has 2.0 mm edge-to-edge clearance to hole [7..13].
    let mut b_pad = Board::builder("pad_hole", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let n1 = b_pad.add_net("N1");
    b_pad.add_smd_circle_pad(
        "P1",
        Point::mm(10.0, 10.0),
        Nm::from_mm(2.0),
        LayerId::TOP,
        Some(n1),
    );
    let pad_board = b_pad.build();
    let cp_pad =
        pad_to_indexed_filled_polygon_closest_within_nm(&pad_board.pads[0], &ifp, 3_000_000.0)
            .expect("pad inside hole should measure clearance to hole edge");
    assert!((cp_pad.distance_nm - 2_000_000.0).abs() < 1.0);

    // Solid island [9..11, 9..11] inside the hole [7..13] has 2.0 mm clearance (not 0.0!).
    let inner_island =
        FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(9.0, 9.0, 11.0, 11.0)));
    let i_inner = IndexedFilledPolygon::new(&inner_island);
    let cp_poly = indexed_filled_polygon_to_indexed_filled_polygon_closest_within_nm(
        &ifp,
        &i_inner,
        3_000_000.0,
    )
    .expect("island inside hole should measure distance to hole edge");
    assert!((cp_poly.distance_nm - 2_000_000.0).abs() < 1.0);
    assert!(
        indexed_filled_polygon_to_indexed_filled_polygon_closest_within_nm(
            &ifp,
            &i_inner,
            1_500_000.0
        )
        .is_none()
    );

    // Keepout flush with hole [7..13] passes 10 nm eroded-interior check; wider keepout [6.5..13.5] fails.
    let flush_ko = Keepout {
        name: "FLUSH".into(),
        rect: Rect::from_mm(7.0, 7.0, 13.0, 13.0),
        polygon: None,
        layers: LayerSet::All,
        restrictions: pcb_core::KeepoutRestrictions::ALL,
    };
    assert!(indexed_filled_polygon_overlaps_keepout_nm(&ifp, &flush_ko, 10.0).is_none());
    let flush_poly_ko = Keepout {
        name: "FLUSH_POLY".into(),
        rect: Rect::from_mm(7.0, 7.0, 13.0, 13.0),
        polygon: Some(Polygon::from_rect(Rect::from_mm(7.0, 7.0, 13.0, 13.0))),
        layers: LayerSet::All,
        restrictions: pcb_core::KeepoutRestrictions::ALL,
    };
    assert!(indexed_filled_polygon_overlaps_keepout_nm(&ifp, &flush_poly_ko, 10.0).is_none());

    let wider_ko = Keepout {
        name: "WIDER".into(),
        rect: Rect::from_mm(6.5, 6.5, 13.5, 13.5),
        polygon: None,
        layers: LayerSet::All,
        restrictions: pcb_core::KeepoutRestrictions::ALL,
    };
    assert!(indexed_filled_polygon_overlaps_keepout_nm(&ifp, &wider_ko, 10.0).is_some());

    // Board cutout [8..12, 8..12] inside hole [7..13, 7..13] has 1.0 mm margin (not 0.0 enclosed!).
    let cutout = Polygon::from_rect(Rect::from_mm(8.0, 8.0, 12.0, 12.0));
    let mut cut_b = Board::builder("hole_cutout", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    cut_b.add_cutout(cutout.clone());
    let cut_board = cut_b.build();
    let i_cut = IndexedPolygon::new(&cutout);
    // Inset outer by 2mm so outer edge margin is 2.0mm and cutout-to-hole margin is 1.0mm.
    let fp_inset = FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(2.0, 2.0, 18.0, 18.0)),
        vec![Polygon::from_rect(Rect::from_mm(7.0, 7.0, 13.0, 13.0))],
    );
    let ifp_inset = IndexedFilledPolygon::new(&fp_inset);
    assert!(
        indexed_filled_polygon_to_board_margin_closest_within_nm(
            &ifp_inset,
            &cut_board,
            None,
            std::slice::from_ref(&i_cut),
            500_000.0,
        )
        .is_none(),
        "1.0 mm hole-to-cutout margin must pass 0.5 mm requirement"
    );
    let tight = indexed_filled_polygon_to_board_margin_closest_within_nm(
        &ifp_inset,
        &cut_board,
        None,
        std::slice::from_ref(&i_cut),
        1_500_000.0,
    )
    .expect("1.0 mm hole-to-cutout margin must be detected within 1.5 mm");
    assert!((tight.margin_nm - 1_000_000.0).abs() < 1.0);
}

#[test]
fn board_zone_outline_geom_solution_and_spatial_hole_primitives() {
    use pcb_core::spatial::{IndexedFilledPolygon, IndexedPolygon};
    use pcb_core::{FilledPolygon, ZoneOutline};
    use std::ops::ControlFlow;

    // BoardBuilder::add_zone_outline
    let mut builder = Board::builder("zone_outline_test", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let net = builder.add_net("GND");
    let zone_poly = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0));
    builder.add_zone_outline(ZoneOutline::new(
        net,
        LayerId::TOP,
        zone_poly.clone(),
        Nm::from_mm(0.2),
    ));
    let board = builder.build();
    assert_eq!(board.zones.len(), 1);
    assert_eq!(board.zones[0].net, net);
    assert_eq!(board.zones[0].clearance, Nm::from_mm(0.2));

    // Polygon::contains_point_strictly and IndexedPolygon::contains_point_strictly
    let sq = Polygon::from_rect(Rect::from_mm(0.0, 0.0, 10.0, 10.0));
    let isq = IndexedPolygon::new(&sq);
    assert!(sq.contains_point_strictly(Point::mm(5.0, 5.0)));
    assert!(!sq.contains_point_strictly(Point::mm(0.0, 5.0)));
    assert!(!sq.contains_point_strictly(Point::mm(15.0, 5.0)));
    assert!(isq.contains_point_strictly(Point::mm(5.0, 5.0)));
    assert!(!isq.contains_point_strictly(Point::mm(0.0, 5.0)));
    assert!(!isq.contains_point_strictly(Point::mm(15.0, 5.0)));

    // FilledPolygon::is_valid
    assert!(!FilledPolygon::solid(Polygon::new(vec![])).is_valid());
    assert!(FilledPolygon::solid(sq.clone()).is_valid());

    // IndexedFilledPolygon::total_edge_count and query_all_ring_edges_while ring indices
    let hole = Polygon::from_rect(Rect::from_mm(3.0, 3.0, 7.0, 7.0));
    let fp = FilledPolygon::new(sq, vec![hole]);
    let ifp = IndexedFilledPolygon::new(&fp);
    assert_eq!(ifp.total_edge_count(), 8);

    let mut ring0 = 0usize;
    let mut ring1 = 0usize;
    let _ = ifp.query_all_ring_edges_while(Rect::from_mm(0.0, 0.0, 10.0, 10.0), |r, _, _| {
        match r {
            0 => ring0 += 1,
            1 => ring1 += 1,
            other => panic!("unexpected ring index {other}"),
        }
        ControlFlow::Continue(())
    });
    assert_eq!(ring0, 4);
    assert_eq!(ring1, 4);
}

#[test]
fn indexed_filled_polygon_board_margin_all_branches_and_tie_breakers() {
    use pcb_core::FilledPolygon;
    use pcb_core::distance::indexed_filled_polygon_to_board_margin_closest_within_nm;
    use pcb_core::spatial::{IndexedFilledPolygon, IndexedPolygon};

    // 1. Polygon completely outside polygon board outline: negative margin & deterministic vertex tie-break.
    let outline_poly = Polygon::from_rect(Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let board_out = Board::builder("poly_out", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
        .outline_polygon(outline_poly.clone())
        .build();
    let i_outline = IndexedPolygon::new(&outline_poly);
    let fp_outside = FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(25.0, 2.0, 35.0, 12.0)),
        vec![Polygon::from_rect(Rect::from_mm(28.0, 5.0, 32.0, 9.0))],
    );
    let ifp_outside = IndexedFilledPolygon::new(&fp_outside);
    let m_out = indexed_filled_polygon_to_board_margin_closest_within_nm(
        &ifp_outside,
        &board_out,
        Some(&i_outline),
        &[],
        0.0,
    )
    .expect("polygon outside board must report negative margin");
    assert!((m_out.margin_nm - (-15_000_000.0)).abs() < 1.0);
    // Vertices (35, 2) and (35, 12) tie at -15 mm; lower vertex index (35, 2) must win.
    assert_eq!(m_out.feature_point, Point::mm(35.0, 2.0));

    // 2. Enclosed cutout strictly inside copper (not in hole), with both positive and zero outer margins.
    let small_cut = Polygon::from_rect(Rect::from_mm(2.0, 2.0, 4.0, 4.0));
    let mut b_enc = Board::builder("enc_cut", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    b_enc.add_cutout(small_cut.clone());
    let board_enc = b_enc.build();
    let i_small_cut = IndexedPolygon::new(&small_cut);
    let fp_enc = FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 19.0)),
        vec![Polygon::from_rect(Rect::from_mm(10.0, 10.0, 15.0, 15.0))],
    );
    let ifp_enc = IndexedFilledPolygon::new(&fp_enc);
    let m_enc0 = indexed_filled_polygon_to_board_margin_closest_within_nm(
        &ifp_enc,
        &board_enc,
        None,
        std::slice::from_ref(&i_small_cut),
        0.0,
    )
    .expect("enclosed cutout must report 0.0 margin at max_margin_nm = 0.0");
    assert_eq!(m_enc0.margin_nm, 0.0);
    assert_eq!(m_enc0.feature_point, Point::mm(2.0, 2.0));
    let m_enc2 = indexed_filled_polygon_to_board_margin_closest_within_nm(
        &ifp_enc,
        &board_enc,
        None,
        std::slice::from_ref(&i_small_cut),
        2_000_000.0,
    )
    .expect("enclosed cutout must override positive 1.0 mm outer margin");
    assert_eq!(m_enc2.margin_nm, 0.0);
    assert_eq!(m_enc2.feature_point, Point::mm(2.0, 2.0));

    // When outer vertex already touches outline (margin == 0.0), enclosed cutout must NOT overwrite it.
    let fp_touch_enc = FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(0.0, 1.0, 19.0, 19.0)),
        vec![Polygon::from_rect(Rect::from_mm(10.0, 10.0, 15.0, 15.0))],
    );
    let ifp_touch_enc = IndexedFilledPolygon::new(&fp_touch_enc);
    let m_touch = indexed_filled_polygon_to_board_margin_closest_within_nm(
        &ifp_touch_enc,
        &board_enc,
        None,
        std::slice::from_ref(&i_small_cut),
        2_000_000.0,
    )
    .expect("touching outer vertex must report 0.0 margin");
    assert_eq!(m_touch.margin_nm, 0.0);
    assert_eq!(m_touch.feature_point, Point::mm(0.0, 1.0));

    // 3. Rectangular board margin (outline_indexed = None, no cutouts):
    //    inner_rect Some (with vertex tie-break) AND inner_rect None (rect_all_verts = true).
    let rect_board = Board::builder("rect_only", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).build();
    let fp_rect = FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(2.0, 2.0, 19.0, 18.0)),
        vec![Polygon::from_rect(Rect::from_mm(8.0, 8.0, 12.0, 12.0))],
    );
    let ifp_rect = IndexedFilledPolygon::new(&fp_rect);
    let m_rect = indexed_filled_polygon_to_board_margin_closest_within_nm(
        &ifp_rect,
        &rect_board,
        None,
        &[],
        2_500_000.0,
    )
    .expect("outer vertices at x=19 must report 1.0 mm margin");
    assert!((m_rect.margin_nm - 1_000_000.0).abs() < 1.0);
    // v1=(19,2) and v2=(19,18) tie at 1.0 mm while v0=(2,2) is 2.0 mm; v1 must win.
    assert_eq!(m_rect.feature_point, Point::mm(19.0, 2.0));

    // Large max_margin_nm collapses board_inner_rect to None (rect_all_verts = true).
    let m_all = indexed_filled_polygon_to_board_margin_closest_within_nm(
        &ifp_rect,
        &rect_board,
        None,
        &[],
        12_000_000.0,
    )
    .expect("collapsed inner_rect must still evaluate all vertices");
    assert!((m_all.margin_nm - 1_000_000.0).abs() < 1.0);

    // 4. Protruding polygon with seed v0 inside board and non-crossing deep tip v3 outside.
    let fp_protrude = FilledPolygon::new(
        Polygon::new(vec![
            Point::mm(5.0, 5.0),
            Point::mm(15.0, 5.0),
            Point::mm(22.0, 5.0),
            Point::mm(28.0, 10.0),
            Point::mm(22.0, 15.0),
            Point::mm(5.0, 15.0),
        ]),
        vec![Polygon::from_rect(Rect::from_mm(7.0, 7.0, 10.0, 10.0))],
    );
    let ifp_protrude = IndexedFilledPolygon::new(&fp_protrude);
    let m_prot = indexed_filled_polygon_to_board_margin_closest_within_nm(
        &ifp_protrude,
        &board_out,
        Some(&i_outline),
        &[],
        0.0,
    )
    .expect("protruding polygon must detect deepest outside tip v3");
    assert!((m_prot.margin_nm - (-8_000_000.0)).abs() < 1.0);
    assert_eq!(m_prot.feature_point, Point::mm(28.0, 10.0));

    // 5. Tie-break by bpoly_idx between outline_indexed (0) and cutout (1).
    //    Notched outline has inward tab at x=18, y in [9..11]; fp right edge (pe_idx=1, x=17)
    //    is 1.0 mm from outline tab; cutout [4..6, 0.5..1.0] is 1.0 mm from fp bottom edge (pe_idx=0, y=2).
    let notched_outline = Polygon::new(vec![
        Point::mm(0.0, 0.0),
        Point::mm(20.0, 0.0),
        Point::mm(20.0, 9.0),
        Point::mm(18.0, 9.0),
        Point::mm(18.0, 11.0),
        Point::mm(20.0, 11.0),
        Point::mm(20.0, 20.0),
        Point::mm(0.0, 20.0),
    ]);
    let cut_bottom = Polygon::from_rect(Rect::from_mm(4.0, 0.5, 6.0, 1.0));
    let mut b_notch = Board::builder("notch_tie", Rect::from_mm(0.0, 0.0, 20.0, 20.0))
        .outline_polygon(notched_outline.clone());
    b_notch.add_cutout(cut_bottom.clone());
    let board_notch = b_notch.build();
    let i_notch = IndexedPolygon::new(&notched_outline);
    let i_cut_bot = IndexedPolygon::new(&cut_bottom);
    let fp_tie = FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(2.0, 2.0, 17.0, 18.0)),
        vec![Polygon::from_rect(Rect::from_mm(8.0, 8.0, 12.0, 12.0))],
    );
    let ifp_tie = IndexedFilledPolygon::new(&fp_tie);
    let m_notch = indexed_filled_polygon_to_board_margin_closest_within_nm(
        &ifp_tie,
        &board_notch,
        Some(&i_notch),
        std::slice::from_ref(&i_cut_bot),
        1_500_000.0,
    )
    .expect("equidistant outline and cutout must report 1.0 mm margin");
    assert!((m_notch.margin_nm - 1_000_000.0).abs() < 1.0);
    // Outline has bpoly_idx=0 < cutout bpoly_idx=1, so outline hit (x=17mm) wins over cutout (y=2mm).
    assert_eq!(m_notch.feature_point.x, Nm::from_mm(17.0));

    // 6. Tie-break by bpoly_idx between cutouts[0] and cutouts[1] (outline_indexed = None).
    let cut0 = Polygon::from_rect(Rect::from_mm(18.0, 9.0, 19.0, 11.0)); // 1mm from right edge (pe_idx=1)
    let cut1 = Polygon::from_rect(Rect::from_mm(9.0, 1.0, 11.0, 2.0)); // 1mm from bottom edge (pe_idx=0)
    let mut b_2cut = Board::builder("two_cut_tie", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    b_2cut.add_cutout(cut0.clone());
    b_2cut.add_cutout(cut1.clone());
    let board_2cut = b_2cut.build();
    let i_cuts = [IndexedPolygon::new(&cut0), IndexedPolygon::new(&cut1)];
    let fp_2cut = FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(3.0, 3.0, 17.0, 17.0)),
        vec![Polygon::from_rect(Rect::from_mm(8.0, 8.0, 12.0, 12.0))],
    );
    let ifp_2cut = IndexedFilledPolygon::new(&fp_2cut);
    let m_2cut = indexed_filled_polygon_to_board_margin_closest_within_nm(
        &ifp_2cut,
        &board_2cut,
        None,
        &i_cuts,
        1_500_000.0,
    )
    .expect("equidistant cutouts must report 1.0 mm margin");
    assert!((m_2cut.margin_nm - 1_000_000.0).abs() < 1.0);
    // cutouts[0] (bpoly_idx=0, x=17mm) must win over cutouts[1] (bpoly_idx=1, y=3mm).
    assert_eq!(m_2cut.feature_point.x, Nm::from_mm(17.0));

    // 7. Strict `<` when edge_hits ties an already-found vertex margin from rect_cand_verts.
    let cut_hole = Polygon::from_rect(Rect::from_mm(7.0, 7.0, 9.0, 9.0));
    let mut b_tie_ve = Board::builder("vert_edge_tie", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    b_tie_ve.add_cutout(cut_hole.clone());
    let board_tie_ve = b_tie_ve.build();
    let i_cut_hole = IndexedPolygon::new(&cut_hole);
    let fp_tie_ve = FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(1.0, 2.0, 15.0, 15.0)),
        vec![Polygon::from_rect(Rect::from_mm(6.0, 6.0, 10.0, 10.0))],
    );
    let ifp_tie_ve = IndexedFilledPolygon::new(&fp_tie_ve);
    let m_ve = indexed_filled_polygon_to_board_margin_closest_within_nm(
        &ifp_tie_ve,
        &board_tie_ve,
        None,
        std::slice::from_ref(&i_cut_hole),
        1_500_000.0,
    )
    .expect("1.0 mm vertex and cutout-edge tie must report 1.0 mm");
    assert!((m_ve.margin_nm - 1_000_000.0).abs() < 1.0);
    // Vertex v0=(1,2) from rect_cand_verts must NOT be overwritten by equidistant cutout edge hit.
    assert_eq!(m_ve.feature_point, Point::mm(1.0, 2.0));
}

#[test]
fn indexed_filled_polygon_keepout_overlap_rect_and_polygon_all_steps() {
    use pcb_core::FilledPolygon;
    use pcb_core::distance::indexed_filled_polygon_overlaps_keepout_nm;
    use pcb_core::spatial::IndexedFilledPolygon;

    let make_ko = |rect: Rect, polygon: Option<Polygon>| Keepout {
        name: "K".into(),
        rect,
        polygon,
        layers: LayerSet::All,
        restrictions: pcb_core::KeepoutRestrictions::ALL,
    };

    let fp = FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(0.0, 0.0, 20.0, 20.0)),
        vec![Polygon::from_rect(Rect::from_mm(5.0, 5.0, 15.0, 15.0))],
    );
    let ifp = IndexedFilledPolygon::new(&fp);

    // 1. Rect keepout exact penetration boundary (10 nm vs 11 nm at min_penetration_nm = 10.0).
    let ko_exact_10nm = make_ko(
        Rect::new(
            Point::nm(19_999_990, 5_000_000),
            Point::nm(25_000_000, 15_000_000),
        ),
        None,
    );
    assert!(indexed_filled_polygon_overlaps_keepout_nm(&ifp, &ko_exact_10nm, 10.0).is_none());
    let ko_11nm = make_ko(
        Rect::new(
            Point::nm(19_999_989, 5_000_000),
            Point::nm(25_000_000, 15_000_000),
        ),
        None,
    );
    assert!(indexed_filled_polygon_overlaps_keepout_nm(&ifp, &ko_11nm, 10.0).is_some());

    // 2. Rect keepout whose center is inside the hole and contains no vertices, but is crossed by hole edge y=5.
    let ko_edge_cross = make_ko(Rect::from_mm(10.0, 4.0, 12.0, 10.0), None);
    let hit_edge = indexed_filled_polygon_overlaps_keepout_nm(&ifp, &ko_edge_cross, 10.0)
        .expect("hole edge crossing rect keepout must be detected");
    assert_eq!(hit_edge.y, Nm::from_mm(5.0));

    // 3. Polygon keepout Step 1: vertex strictly inside eroded keepout vs at exact eps boundary.
    let kpoly_v = Polygon::from_rect(Rect::from_mm(18.0, 18.0, 22.0, 22.0));
    let ko_poly_v = make_ko(kpoly_v.bbox().unwrap(), Some(kpoly_v));
    assert_eq!(
        indexed_filled_polygon_overlaps_keepout_nm(&ifp, &ko_poly_v, 10.0),
        Some(Point::mm(20.0, 20.0))
    );
    let kpoly_v_exact = Polygon::from_rect(Rect::new(
        Point::nm(19_999_990, 19_999_990),
        Point::nm(25_000_000, 25_000_000),
    ));
    let ko_poly_v_exact = make_ko(kpoly_v_exact.bbox().unwrap(), Some(kpoly_v_exact));
    assert!(indexed_filled_polygon_overlaps_keepout_nm(&ifp, &ko_poly_v_exact, 10.0).is_none());

    // 4. Polygon keepout Step 2: diagonal crossing chord midpoint (no vertices inside keepout).
    let fp_diag = FilledPolygon::new(
        Polygon::new(vec![
            Point::mm(1.0, 1.0),
            Point::mm(11.0, 11.0),
            Point::mm(1.0, 11.0),
        ]),
        vec![Polygon::from_rect(Rect::from_mm(1.5, 9.0, 2.5, 10.0))],
    );
    let ifp_diag = IndexedFilledPolygon::new(&fp_diag);
    let kpoly_diag = Polygon::from_rect(Rect::from_mm(3.0, 2.0, 7.0, 9.0));
    let ko_diag = make_ko(kpoly_diag.bbox().unwrap(), Some(kpoly_diag));
    assert_eq!(
        indexed_filled_polygon_overlaps_keepout_nm(&ifp_diag, &ko_diag, 10.0),
        Some(Point::mm(5.0, 5.0))
    );

    // Step 2 exact eps boundary: edge runs at depth == 10 nm inside keepout.
    let kpoly_chord_exact = Polygon::from_rect(Rect::new(
        Point::nm(5_000_000, 19_999_990),
        Point::nm(15_000_000, 25_000_000),
    ));
    let ko_chord_exact = make_ko(kpoly_chord_exact.bbox().unwrap(), Some(kpoly_chord_exact));
    assert!(indexed_filled_polygon_overlaps_keepout_nm(&ifp, &ko_chord_exact, 10.0).is_none());

    // 5. Polygon keepout Step 3: CCW and CW tilted diamonds strictly inside copper.
    let fp_step3 = FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(0.0, 0.0, 20.0, 20.0)),
        vec![Polygon::from_rect(Rect::from_mm(15.0, 15.0, 18.0, 18.0))],
    );
    let ifp_step3 = IndexedFilledPolygon::new(&fp_step3);

    let ccw_diamond = Polygon::new(vec![
        Point::mm(5.0, 2.0),
        Point::mm(8.0, 5.0),
        Point::mm(5.0, 8.0),
        Point::mm(2.0, 5.0),
    ]);
    let ko_ccw = make_ko(ccw_diamond.bbox().unwrap(), Some(ccw_diamond));
    let d_off = (12.0_f64 / 2.0_f64.sqrt()).round() as i64;
    assert_eq!(
        indexed_filled_polygon_overlaps_keepout_nm(&ifp_step3, &ko_ccw, 10.0),
        Some(Point::nm(6_500_000 - d_off, 3_500_000 + d_off))
    );

    let cw_diamond = Polygon::new(vec![
        Point::mm(2.0, 5.0),
        Point::mm(5.0, 8.0),
        Point::mm(8.0, 5.0),
        Point::mm(5.0, 2.0),
    ]);
    let ko_cw = make_ko(cw_diamond.bbox().unwrap(), Some(cw_diamond));
    assert_eq!(
        indexed_filled_polygon_overlaps_keepout_nm(&ifp_step3, &ko_cw, 10.0),
        Some(Point::nm(3_500_000 + d_off, 6_500_000 - d_off))
    );

    // 6. Step 3 `> eps` vs Step 4 centroid fallback:
    //    22x22 nm square at eps=10 nm has all Step 3 samples at dist=10 nm (skipped) and centroid at dist=11 nm (hit).
    let sq_22 = Polygon::from_rect(Rect::new(
        Point::nm(5_000_000, 5_000_000),
        Point::nm(5_000_022, 5_000_022),
    ));
    let ko_sq_22 = make_ko(sq_22.bbox().unwrap(), Some(sq_22));
    assert_eq!(
        indexed_filled_polygon_overlaps_keepout_nm(&ifp_step3, &ko_sq_22, 10.0),
        Some(Point::nm(5_000_011, 5_000_011))
    );

    //    20x20 nm square at eps=10 nm has centroid at dist=10 nm (not > 10 nm -> None).
    let sq_20 = Polygon::from_rect(Rect::new(
        Point::nm(5_000_000, 5_000_000),
        Point::nm(5_000_020, 5_000_020),
    ));
    let ko_sq_20 = make_ko(sq_20.bbox().unwrap(), Some(sq_20));
    assert!(indexed_filled_polygon_overlaps_keepout_nm(&ifp_step3, &ko_sq_20, 10.0).is_none());
}

#[test]
fn indexed_filled_polygon_distances_and_within_predicates_boundaries() {
    use pcb_core::FilledPolygon;
    use pcb_core::distance::{
        indexed_filled_polygon_to_indexed_filled_polygon_closest_within_nm,
        indexed_filled_polygon_within_polygon_nm, indexed_filled_polygons_within_distance_nm,
        pad_to_indexed_filled_polygon_closest_within_nm,
        point_to_indexed_filled_polygon_closest_within_nm,
        segment_to_indexed_filled_polygon_closest_within_nm,
    };
    use pcb_core::spatial::IndexedFilledPolygon;

    // Outer [0..20, 0..20] with hole [7..13, 7..13] ordered so edge 0 is at right (x=13).
    let outer = Polygon::from_rect(Rect::from_mm(0.0, 0.0, 20.0, 20.0));
    let hole = Polygon::new(vec![
        Point::mm(13.0, 7.0),
        Point::mm(13.0, 13.0),
        Point::mm(7.0, 13.0),
        Point::mm(7.0, 7.0),
    ]);
    let fp = FilledPolygon::new(outer, vec![hole]);
    let ifp = IndexedFilledPolygon::new(&fp);

    // Point: negative max_dist -> None, zero max_dist on copper -> Some(0), tie-break at hole center -> edge 0 (x=13).
    assert!(
        point_to_indexed_filled_polygon_closest_within_nm(Point::mm(2.0, 2.0), &ifp, -1.0)
            .is_none()
    );
    let cp_pt0 = point_to_indexed_filled_polygon_closest_within_nm(Point::mm(2.0, 2.0), &ifp, 0.0)
        .expect("contained point must match at max_dist_nm = 0.0");
    assert_eq!(cp_pt0.distance_nm, 0.0);
    let cp_pt_tie =
        point_to_indexed_filled_polygon_closest_within_nm(Point::mm(10.0, 10.0), &ifp, 4_000_000.0)
            .expect("hole center must hit hole boundary");
    assert_eq!(cp_pt_tie.point_b, Point::mm(13.0, 10.0));

    // Segment: negative max_dist -> None, zero max_dist on copper -> Some(0), symmetric segment in hole.
    let copper_seg = Segment::new(Point::mm(2.0, 2.0), Point::mm(3.0, 2.0));
    assert!(segment_to_indexed_filled_polygon_closest_within_nm(copper_seg, &ifp, -1.0).is_none());
    assert_eq!(
        segment_to_indexed_filled_polygon_closest_within_nm(copper_seg, &ifp, 0.0)
            .expect("contained segment must match at 0.0")
            .distance_nm,
        0.0
    );

    // Pad: negative max_dist -> None, zero max_dist on copper -> Some(0).
    let copper_pad = make_pad(
        Point::mm(2.0, 2.0),
        PadShape::Circle {
            diameter: Nm::from_mm(1.0),
        },
        0,
    );
    assert!(pad_to_indexed_filled_polygon_closest_within_nm(&copper_pad, &ifp, -1.0).is_none());
    assert_eq!(
        pad_to_indexed_filled_polygon_closest_within_nm(&copper_pad, &ifp, 0.0)
            .expect("contained pad must match at 0.0")
            .distance_nm,
        0.0
    );

    // Filled-to-filled closest_within: negative and zero max_dist_nm.
    let island_in_copper =
        FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(2.0, 2.0, 4.0, 4.0)));
    let i_copper = IndexedFilledPolygon::new(&island_in_copper);
    assert!(
        indexed_filled_polygon_to_indexed_filled_polygon_closest_within_nm(&ifp, &i_copper, -1.0)
            .is_none()
    );
    assert_eq!(
        indexed_filled_polygon_to_indexed_filled_polygon_closest_within_nm(&ifp, &i_copper, 0.0)
            .expect("contained island must match at 0.0")
            .distance_nm,
        0.0
    );

    // indexed_filled_polygons_within_distance_nm
    let island_in_hole =
        FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(9.0, 9.0, 11.0, 11.0)));
    let i_hole = IndexedFilledPolygon::new(&island_in_hole);
    assert!(!indexed_filled_polygons_within_distance_nm(
        &ifp,
        &i_hole,
        1_500_000.0
    ));
    assert!(indexed_filled_polygons_within_distance_nm(
        &ifp,
        &i_hole,
        2_000_000.0
    ));
    assert!(!indexed_filled_polygons_within_distance_nm(
        &ifp, &i_copper, -1.0
    ));
    assert!(indexed_filled_polygons_within_distance_nm(
        &ifp, &i_copper, 0.0
    ));

    // indexed_filled_polygon_within_polygon_nm
    let poly_in_hole = Polygon::from_rect(Rect::from_mm(9.0, 9.0, 11.0, 11.0));
    let poly_in_copper = Polygon::from_rect(Rect::from_mm(2.0, 2.0, 4.0, 4.0));
    assert!(!indexed_filled_polygon_within_polygon_nm(
        &ifp,
        &poly_in_hole,
        1_500_000.0
    ));
    assert!(indexed_filled_polygon_within_polygon_nm(
        &ifp,
        &poly_in_hole,
        2_000_000.0
    ));
    assert!(!indexed_filled_polygon_within_polygon_nm(
        &ifp,
        &poly_in_copper,
        -1.0
    ));
    assert!(indexed_filled_polygon_within_polygon_nm(
        &ifp,
        &poly_in_copper,
        0.0
    ));
}

#[test]
fn pad_copper_offset_rotates_even_for_circle_and_drives_distance_queries() {
    // Circle pad at (10, 10) with local copper_offset (+1.0, -0.5) mm rotated +90 deg CCW:
    // rotated offset = (+0.5, +1.0) mm -> copper_center = (10.5, 11.0) mm.
    let mut pad = make_pad(
        Point::mm(10.0, 10.0),
        PadShape::Circle {
            diameter: Nm::from_mm(2.0),
        },
        90_000,
    );
    pad.copper_offset = Point::mm(1.0, -0.5);
    pad.drill = Some(DrillShape::Circle(Nm::from_mm(0.8)));

    assert_eq!(pad.copper_center(), Point::mm(10.5, 11.0));
    assert_eq!(pad.bbox(), Rect::from_mm(9.5, 10.0, 11.5, 12.0));
    assert_eq!(pad.drill_bbox(), Some(Rect::from_mm(9.6, 9.6, 10.4, 10.4)));

    // Point 0.5 mm above copper top edge (10.5, 12.5) -> distance = 0.5 mm.
    let pt = Point::mm(10.5, 12.5);
    let d = point_to_pad_distance_nm(pt, &pad);
    let cp = point_to_pad_closest_nm(pt, &pad);
    assert!((d - 500_000.0).abs() < 1e-6, "got {d}");
    assert_parity(d, cp);

    // Segment at y = 12.2 -> 0.2 mm from copper edge (radius 1.0 around y = 11.0).
    let seg = Segment::new(Point::mm(9.0, 12.2), Point::mm(12.0, 12.2));
    let sd = segment_to_pad_distance_nm(seg, &pad);
    let scp = segment_to_pad_closest_nm(seg, &pad);
    assert!((sd - 200_000.0).abs() < 1e-6, "got {sd}");
    assert_parity(sd, scp);

    // Drill distance remains anchored at pad.position (10, 10) with radius 0.4 mm.
    let dd = point_to_pad_drill_distance_nm(Point::mm(10.0, 11.0), &pad).unwrap();
    assert!((dd - 600_000.0).abs() < 1e-6, "got {dd}");

    // Polygon enclosing copper_center (10.5, 11.0) but not pad.position (10, 10) has distance 0.
    let poly = Polygon::from_rect(Rect::from_mm(10.2, 10.7, 10.8, 11.3));
    assert_eq!(pad_to_polygon_distance_nm(&pad, &poly), 0.0);
    assert_eq!(pad_to_polygon_closest_nm(&pad, &poly).distance_nm, 0.0);
}

#[test]
fn slotted_oval_drill_distances_and_via_separation_respect_rotation() {
    // Vertical oval slot 1.0 mm wide x 3.0 mm tall rotated +90 deg CCW -> horizontal 3.0 x 1.0 mm
    // centered at (10, 10): core segment (9, 10) -> (11, 10), radius 0.5 mm.
    let mut pad = make_pad(
        Point::mm(10.0, 10.0),
        PadShape::Oval {
            width: Nm::from_mm(2.0),
            height: Nm::from_mm(4.0),
        },
        90_000,
    );
    pad.drill = Some(DrillShape::Oval {
        width: Nm::from_mm(1.0),
        height: Nm::from_mm(3.0),
    });

    // Along rotated major axis (+X): x = 12.0 -> 0.5 mm outside slot end (x = 11.5).
    let d_end = point_to_pad_drill_distance_nm(Point::mm(12.0, 10.0), &pad).unwrap();
    assert!((d_end - 500_000.0).abs() < 1e-6, "got {d_end}");
    // Along rotated minor axis (+Y): y = 11.0 -> 0.5 mm outside slot side (y = 10.5).
    let d_side = point_to_pad_drill_distance_nm(Point::mm(10.0, 11.0), &pad).unwrap();
    assert!((d_side - 500_000.0).abs() < 1e-6, "got {d_side}");

    // Via (drill 0.4 mm -> r = 0.2 mm) at (11.8, 10.0): 0.3 mm from slot edge - 0.2 mm = +0.1 mm.
    let (sep_ok, _) =
        via_drill_to_pad_drill_separation_nm(Point::mm(11.8, 10.0), Nm::from_mm(0.4), &pad)
            .unwrap();
    assert!((sep_ok - 100_000.0).abs() < 1e-6, "got {sep_ok}");

    // Via at (11.6, 10.0): 0.1 mm from slot edge - 0.2 mm = -0.1 mm (DrillOverlap!).
    let (sep_ov, _) =
        via_drill_to_pad_drill_separation_nm(Point::mm(11.6, 10.0), Nm::from_mm(0.4), &pad)
            .unwrap();
    assert!((sep_ov + 100_000.0).abs() < 1e-6, "got {sep_ov}");
}

#[test]
fn npth_oval_slot_signed_board_margin_exact_across_unindexed_and_indexed_seams() {
    use pcb_core::FilledPolygon;
    use pcb_core::spatial::{IndexedFilledPolygon, IndexedPolygon};

    let mut b = Board::builder("npth_slot_margin", Rect::from_mm(0.0, 0.0, 40.0, 20.0));
    // NPTH oval slot at (20, 10), 1.5 x 3.0 mm (vertical: x in [19.25, 20.75], y in [8.5, 11.5]).
    b.add_pad(
        "M1.1",
        Point::mm(20.0, 10.0),
        PadShape::Oval {
            width: Nm::from_mm(1.5),
            height: Nm::from_mm(3.0),
        },
        0,
        LayerSet::All,
        None,
        Some(DrillShape::Oval {
            width: Nm::from_mm(1.5),
            height: Nm::from_mm(3.0),
        }),
    );
    // Unconnected PTH oval pad (copper 2.5 x 4.0 > drill 1.0 x 2.5) must NOT act as a board cutout!
    b.add_pad(
        "J1.SHIELD",
        Point::mm(10.0, 10.0),
        PadShape::Oval {
            width: Nm::from_mm(2.5),
            height: Nm::from_mm(4.0),
        },
        0,
        LayerSet::All,
        None,
        Some(DrillShape::Oval {
            width: Nm::from_mm(1.0),
            height: Nm::from_mm(2.5),
        }),
    );
    let board = b.build();
    assert!(board.pads[0].is_npth_oval_slot());
    assert!(!board.pads[1].is_npth_oval_slot());

    // Point outside NPTH slot at x = 21.15 -> 0.40 mm margin.
    let p_out = Point::mm(21.15, 10.0);
    assert!(board.contains_point(p_out));
    let m_out = point_to_board_margin_nm(p_out, &board);
    assert!((m_out - 400_000.0).abs() < 1e-6, "got {m_out}");
    assert_eq!(
        point_to_indexed_board_margin_closest_nm(p_out, &board, None, &[]),
        point_to_board_margin_closest_nm(p_out, &board)
    );

    // Point strictly inside NPTH slot at (20.25, 10.0) -> -0.50 mm margin.
    let p_in = Point::mm(20.25, 10.0);
    assert!(!board.contains_point(p_in));
    let m_in = point_to_board_margin_nm(p_in, &board);
    assert!((m_in + 500_000.0).abs() < 1e-6, "got {m_in}");
    assert_eq!(
        point_to_indexed_board_margin_closest_nm(p_in, &board, None, &[]),
        point_to_board_margin_closest_nm(p_in, &board)
    );

    // Point inside unconnected PTH oval pad is STILL inside board substrate
    // (nearest board edge is the NPTH slot at x = 19.25 -> 9.25 mm, not 0 mm).
    assert!(board.contains_point(Point::mm(10.0, 10.0)));
    assert!((point_to_board_margin_nm(Point::mm(10.0, 10.0), &board) - 9_250_000.0).abs() < 1e-6);

    // Segment passing near NPTH slot (x = 21.15, y = 8..12) -> 0.40 mm margin.
    let seg = Segment::new(Point::mm(21.15, 8.0), Point::mm(21.15, 12.0));
    let sm = segment_to_board_margin_nm(seg, &board);
    assert!((sm - 400_000.0).abs() < 1e-6, "got {sm}");
    assert_eq!(
        segment_to_indexed_board_margin_closest_nm(seg, &board, None, &[]),
        segment_to_board_margin_closest_nm(seg, &board)
    );

    // Polygon enclosing the NPTH slot -> Jordan-complete margin == 0.0.
    let enc = Polygon::from_rect(Rect::from_mm(17.0, 7.0, 23.0, 13.0));
    assert_eq!(polygon_to_board_margin_nm(&enc, &board), 0.0);
    let i_enc = IndexedPolygon::new(&enc);
    assert_eq!(
        indexed_polygon_to_board_margin_closest_within_nm(&i_enc, &board, None, &[], 1_000_000.0)
            .map(|m| m.margin_nm),
        Some(0.0)
    );

    // FilledPolygon with a hole around the NPTH slot (1.0 mm clearance from slot edge) -> margin == 1.0 mm.
    let hole = Polygon::from_rect(Rect::from_mm(18.25, 7.5, 21.75, 12.5));
    let fp = FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(15.0, 5.0, 25.0, 15.0)),
        vec![hole],
    );
    let ifp = IndexedFilledPolygon::new(&fp);
    let fp_m = indexed_filled_polygon_to_board_margin_closest_within_nm(
        &ifp,
        &board,
        None,
        &[],
        1_500_000.0,
    )
    .unwrap();
    assert!(
        (fp_m.margin_nm - 1_000_000.0).abs() < 1e-6,
        "got {:?}",
        fp_m
    );
}

#[test]
fn polygonal_pad_distance_containment_and_rotation() {
    // L-shaped custom pad (two overlapping rectangles in pad-local coords):
    // vertical arm [-0.5..0.5, -0.5..2.5] + horizontal arm [-0.5..2.5, -0.5..0.5].
    let l_shape = PadShape::Polygons(vec![
        Polygon::from_rect(Rect::from_mm(-0.5, -0.5, 0.5, 2.5)),
        Polygon::from_rect(Rect::from_mm(-0.5, -0.5, 2.5, 0.5)),
    ]);
    let pad = Pad {
        id: PadId(0),
        name: "U1.L".into(),
        identity: None,
        property: Default::default(),
        mask_layers: Default::default(),
        net: Some(pcb_core::NetId(1)),
        position: Point::mm(10.0, 10.0),
        copper_offset: Point::ORIGIN,
        shape: l_shape.clone(),
        rotation_mdeg: 0,
        layers: LayerSet::Single(LayerId::TOP),
        drill: None,
        zone_connect: None,
        clearance: None,
        die_length: Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    };

    // Inside vertical arm -> 0.0; inside horizontal arm -> 0.0.
    assert_eq!(point_to_pad_distance_nm(Point::mm(10.0, 12.0), &pad), 0.0);
    assert_eq!(point_to_pad_distance_nm(Point::mm(12.0, 10.0), &pad), 0.0);

    // Inside the L-notch at (11.5, 11.5) -> 1.0 mm from both arms (not 0!).
    let notch_d = point_to_pad_distance_nm(Point::mm(11.5, 11.5), &pad);
    assert!((notch_d - 1_000_000.0).abs() < 1e-6, "got {notch_d}");

    // Segment inside the L-notch at (11.0, 11.0) -> (12.0, 12.0):
    // closest to vertical arm edge x=10.5 (and horizontal arm edge y=10.5) at distance 0.5 mm.
    let notch_seg = Segment::new(Point::mm(11.0, 11.0), Point::mm(12.0, 12.0));
    let seg_d = segment_to_pad_distance_nm(notch_seg, &pad);
    assert!((seg_d - 500_000.0).abs() < 1.0, "got {seg_d}");

    // Rotated 90° CCW: vertical arm (+Y) rotates to -X ([-2.5..0.5, -0.5..0.5]),
    // horizontal arm (+X) rotates to +Y ([-0.5..0.5, -0.5..2.5]).
    let mut rot_pad = pad.clone();
    rot_pad.rotation_mdeg = 90_000;
    assert_eq!(rot_pad.bbox(), Rect::from_mm(7.5, 9.5, 10.5, 12.5));
    assert_eq!(
        point_to_pad_distance_nm(Point::mm(8.0, 10.0), &rot_pad),
        0.0
    );
    assert!((point_to_pad_distance_nm(Point::mm(8.5, 11.5), &rot_pad) - 1_000_000.0).abs() < 1e-6);

    // Pad-to-pad: analytic circle pad in the L-notch at (11.5, 11.5), diameter 1.0 mm -> 0.5 mm gap.
    let circle_pad = Pad {
        id: PadId(1),
        name: "U1.C".into(),
        position: Point::mm(11.5, 11.5),
        shape: PadShape::Circle {
            diameter: Nm::from_mm(1.0),
        },
        ..pad.clone()
    };
    let p2p = pad_to_pad_distance_nm(&pad, &circle_pad);
    assert!((p2p - 500_000.0).abs() < 1e-6, "got {p2p}");
    assert!((pad_to_pad_distance_nm(&circle_pad, &pad) - 500_000.0).abs() < 1e-6);

    // Pad-to-pad: two polygonal pads (second L-pad translated to (14.0, 10.0), left edge at 13.5,
    // first L-pad right edge at 12.5 -> 1.0 mm gap).
    let pad2 = Pad {
        id: PadId(2),
        name: "U1.L2".into(),
        position: Point::mm(14.0, 10.0),
        ..pad.clone()
    };
    assert!((pad_to_pad_distance_nm(&pad, &pad2) - 1_000_000.0).abs() < 1e-6);

    // Pad-to-polygon: polygon placed strictly inside the empty notch of an offset/C-shaped pad
    // where copper_center() is outside the pad copper must NOT report false overlap!
    let offset_poly_pad = Pad {
        id: PadId(3),
        name: "U1.OFF".into(),
        position: Point::mm(10.0, 10.0),
        shape: PadShape::Polygons(vec![Polygon::from_rect(Rect::from_mm(1.0, -0.5, 2.0, 0.5))]),
        ..pad.clone()
    };
    let zone_around_origin = Polygon::from_rect(Rect::from_mm(9.5, 9.5, 10.5, 10.5));
    let d_zone = pad_to_polygon_distance_nm(&offset_poly_pad, &zone_around_origin);
    assert!(
        (d_zone - 500_000.0).abs() < 1e-6,
        "expected 0.5 mm, got {d_zone}"
    );
    let ipoly = pcb_core::spatial::IndexedPolygon::new(&zone_around_origin);
    let cp_indexed = pad_to_indexed_polygon_closest_within_nm(&offset_poly_pad, &ipoly, 600_000.0)
        .expect("within 0.6 mm");
    assert!((cp_indexed.distance_nm - 500_000.0).abs() < 1e-6);
}

#[test]
fn segment_to_copper_graphic_segment_subtracts_half_width() {
    let cg = pcb_core::CopperGraphic::segment(
        LayerId::TOP,
        Point::mm(0.0, 0.0),
        Point::mm(10.0, 0.0),
        Nm::from_mm(1.0),
    );
    let seg = Segment::new(Point::mm(2.0, 2.0), Point::mm(8.0, 2.0));
    let d = segment_to_copper_graphic_distance_nm(seg, &cg);
    assert!((d - 1_500_000.0).abs() < 1e-6, "expected 1.5 mm, got {d}");
}

#[test]
fn multi_polygon_pad_and_rotated_polygon_pad_pairs() {
    // Multi-polygon pad: poly 0 at x=[0,1], poly 1 at x=[3,4], y=[-1,1].
    let poly0 = Polygon::from_rect(Rect::from_mm(0.0, -1.0, 1.0, 1.0));
    let poly1 = Polygon::from_rect(Rect::from_mm(3.0, -1.0, 4.0, 1.0));
    let multi = make_pad(Point::ORIGIN, PadShape::Polygons(vec![poly0, poly1]), 0);

    // Point at x=5: poly 1 is closer (1 mm) than poly 0 (4 mm).
    let cp_far = point_to_pad_closest_nm(Point::mm(5.0, 0.0), &multi);
    assert!((cp_far.distance_nm - 1_000_000.0).abs() < 1e-6);
    assert_eq!(cp_far.point_b, Point::mm(4.0, 0.0));

    // Point at x=2: equidistant (1 mm) from poly 0 (1,0) and poly 1 (3,0); keeps first witness (1,0).
    let cp_tie = point_to_pad_closest_nm(Point::mm(2.0, 0.0), &multi);
    assert!((cp_tie.distance_nm - 1_000_000.0).abs() < 1e-6);
    assert_eq!(cp_tie.point_b, Point::mm(1.0, 0.0));

    // Segment at x=5: poly 1 is closer (1 mm) than poly 0 (4 mm).
    let seg_far = Segment::new(Point::mm(5.0, -0.5), Point::mm(5.0, 0.5));
    assert!((segment_to_pad_distance_nm(seg_far, &multi) - 1_000_000.0).abs() < 1e-6);
    let scp_far = segment_to_pad_closest_nm(seg_far, &multi);
    assert!((scp_far.distance_nm - 1_000_000.0).abs() < 1e-6);
    assert_eq!(scp_far.point_b.x, Nm::from_mm(4.0));

    // Segment at x=2: equidistant (1 mm) from poly 0 and poly 1; keeps first witness at x=1.
    let seg_tie = Segment::new(Point::mm(2.0, -0.5), Point::mm(2.0, 0.5));
    let scp_tie = segment_to_pad_closest_nm(seg_tie, &multi);
    assert!((scp_tie.distance_nm - 1_000_000.0).abs() < 1e-6);
    assert_eq!(scp_tie.point_b.x, Nm::from_mm(1.0));

    // Polygons pad vs rotated analytic Rect pad: rot_a = 0, rot_b = 45 deg so (rot_a - rot_b) != (rot_a + rot_b).
    let asym_poly = Polygon::new(vec![
        Point::mm(0.0, 0.0),
        Point::mm(2.0, 0.0),
        Point::mm(0.0, 1.0),
    ]);
    let pad_poly = make_pad(
        Point::mm(0.0, 0.0),
        PadShape::Polygons(vec![asym_poly.clone()]),
        0,
    );
    let pad_rect_rot = make_pad(
        Point::mm(3.0, 2.0),
        PadShape::Rect {
            width: Nm::from_mm(4.0),
            height: Nm::from_mm(1.0),
        },
        45_000,
    );
    let cp_pa = pad_to_pad_closest_nm(&pad_poly, &pad_rect_rot);
    // Reference: transform poly to world, compare against rotated rect corners/edges.
    // With +45 deg on rect, its long axis goes SW-NE so its lower-left corner is closer to (2,0) than with -45 deg.
    let pad_rect_neg = make_pad(
        Point::mm(3.0, 2.0),
        PadShape::Rect {
            width: Nm::from_mm(4.0),
            height: Nm::from_mm(1.0),
        },
        -45_000,
    );
    let cp_pa_neg = pad_to_pad_closest_nm(&pad_poly, &pad_rect_neg);
    assert!(
        (cp_pa.distance_nm - cp_pa_neg.distance_nm).abs() > 200_000.0,
        "rot_a - rot_b must differ from rot_a + rot_b: {} vs {}",
        cp_pa.distance_nm,
        cp_pa_neg.distance_nm
    );
    // Exact check: closest point on pad_rect_rot (center (3,2), 4x1 at +45 deg) to (2,0) or (0,1).
    assert!(cp_pa.distance_nm > 100_000.0 && cp_pa.distance_nm < 1_000_000.0);

    // Tie-breaking in polygons_pad_to_analytic_pad_closest: C-shaped poly pad with circle pad
    // centered in the notch, equidistant from bottom inner edge (edge 2, y=1) and top inner edge (edge 4, y=3).
    let c_poly = Polygon::new(vec![
        Point::mm(0.0, 0.0),
        Point::mm(4.0, 0.0),
        Point::mm(4.0, 1.0),
        Point::mm(1.0, 1.0),
        Point::mm(1.0, 3.0),
        Point::mm(4.0, 3.0),
        Point::mm(4.0, 4.0),
        Point::mm(0.0, 4.0),
    ]);
    let c_pad = make_pad(Point::ORIGIN, PadShape::Polygons(vec![c_poly.clone()]), 0);
    let notch_circle = make_pad(
        Point::mm(3.0, 2.0),
        PadShape::Circle {
            diameter: Nm::from_mm(1.0),
        },
        0,
    );
    let cp_c_tie = pad_to_pad_closest_nm(&c_pad, &notch_circle);
    assert!((cp_c_tie.distance_nm - 500_000.0).abs() < 1e-6);
    assert_eq!(cp_c_tie.point_a, Point::mm(3.0, 1.0));

    // Polygons pad vs Polygons pad:
    // 1) Relative rotation sign (rot_b - rot_a vs rot_b + rot_a):
    //    rot_a = 90 deg, rot_b = 90 deg -> rel_rot = 0 deg (pb extends upward from y=5 to y=8,
    //    distance to pa [-1..1]x[-1..1] is 4.0 mm), whereas rot_b + rot_a = 180 deg would flip
    //    pb downward to y=2 (distance 1.0 mm).
    let sq_a = make_pad(
        Point::mm(0.0, 0.0),
        PadShape::Polygons(vec![Polygon::from_rect(Rect::from_mm(
            -1.0, -1.0, 1.0, 1.0,
        ))]),
        90_000,
    );
    let arm_b = make_pad(
        Point::mm(0.0, 5.0),
        PadShape::Polygons(vec![Polygon::from_rect(Rect::from_mm(0.0, -0.5, 3.0, 0.5))]),
        90_000,
    );
    let cp_pp_rot = pad_to_pad_closest_nm(&sq_a, &arm_b);
    assert!(
        (cp_pp_rot.distance_nm - 4_000_000.0).abs() < 1e-6,
        "expected 4.0 mm, got {}",
        cp_pp_rot.distance_nm
    );

    // 2) Closing edges (ia = na-1, ib = nb-1) are the closest pair:
    //    First: A's closing edge (2,0)-(2,4) faces B's closing edge (3,2.5)-(3,1.5) -> dist 1.0 mm.
    let tri_a = Polygon::new(vec![
        Point::mm(2.0, 4.0),
        Point::mm(-2.0, 2.0),
        Point::mm(2.0, 0.0),
    ]);
    let tri_b = Polygon::new(vec![
        Point::mm(3.0, 1.5),
        Point::mm(5.0, 2.0),
        Point::mm(3.0, 2.5),
    ]);
    let pa = make_pad(Point::ORIGIN, PadShape::Polygons(vec![tri_a]), 0);
    let pb = make_pad(Point::ORIGIN, PadShape::Polygons(vec![tri_b]), 0);
    let cp_close = pad_to_pad_closest_nm(&pa, &pb);
    assert!((cp_close.distance_nm - 1_000_000.0).abs() < 1e-6);

    //    Second: A's tip (2,2) faces the midpoint of B's closing edge (3,4)->(3,0) at dist 1.0 mm,
    //    while B's vertices (3,0) and (3,4) are sqrt(5) > 2.2 mm away (kills ib closing-edge mutants).
    let wedge_a = Polygon::new(vec![
        Point::mm(2.0, 2.0),
        Point::mm(0.0, 2.5),
        Point::mm(0.0, 1.5),
    ]);
    let big_b = Polygon::new(vec![
        Point::mm(3.0, 0.0),
        Point::mm(6.0, 2.0),
        Point::mm(3.0, 4.0),
    ]);
    let pwa = make_pad(Point::ORIGIN, PadShape::Polygons(vec![wedge_a]), 0);
    let pbb = make_pad(Point::ORIGIN, PadShape::Polygons(vec![big_b]), 0);
    let cp_close_b = pad_to_pad_closest_nm(&pwa, &pbb);
    assert!((cp_close_b.distance_nm - 1_000_000.0).abs() < 1e-6);

    // 3) Tie-breaking in polygons_pad_to_polygons_pad_closest: C-shaped pad vs small square in notch.
    let notch_sq = make_pad(
        Point::ORIGIN,
        PadShape::Polygons(vec![Polygon::from_rect(Rect::from_mm(2.5, 1.5, 3.5, 2.5))]),
        0,
    );
    let cp_pp_tie = pad_to_pad_closest_nm(&c_pad, &notch_sq);
    assert!((cp_pp_tie.distance_nm - 500_000.0).abs() < 1e-6);
    assert_eq!(cp_pp_tie.point_a.y, Nm::from_mm(1.0));
}

#[test]
fn point_to_pad_drill_closest_and_signed_margin_closest() {
    // SMD pad -> None
    let smd = make_pad(
        Point::mm(5.0, 5.0),
        PadShape::Circle {
            diameter: Nm::from_mm(1.0),
        },
        0,
    );
    assert!(point_to_pad_drill_closest_nm(Point::mm(7.0, 5.0), &smd).is_none());
    assert!(point_to_pad_drill_signed_margin_closest_nm(Point::mm(7.0, 5.0), &smd).is_none());

    // Circular drill radius 1.0 mm at (5, 5)
    let mut circ_drill = smd.clone();
    circ_drill.drill = Some(DrillShape::Circle(Nm::from_mm(2.0)));
    let cp = point_to_pad_drill_closest_nm(Point::mm(8.0, 5.0), &circ_drill).unwrap();
    assert!((cp.distance_nm - 2_000_000.0).abs() < 1e-6);
    assert_eq!(cp.point_b, Point::mm(6.0, 5.0));

    // Outside along +Y: margin = +2.0 mm, boundary_point = (5, 6) (distinct from else branch (6, 5))
    let sm_out =
        point_to_pad_drill_signed_margin_closest_nm(Point::mm(5.0, 8.0), &circ_drill).unwrap();
    assert!((sm_out.margin_nm - 2_000_000.0).abs() < 1e-6);
    assert_eq!(sm_out.boundary_point, Point::mm(5.0, 6.0));

    // Inside off-center: at (5.4, 5.0), core_dist = 0.4, radius = 1.0 -> margin = -0.6 mm, boundary = (6, 5)
    let sm_in =
        point_to_pad_drill_signed_margin_closest_nm(Point::mm(5.4, 5.0), &circ_drill).unwrap();
    assert!((sm_in.margin_nm - (-600_000.0)).abs() < 1e-6);
    assert_eq!(sm_in.boundary_point, Point::mm(6.0, 5.0));

    // Exact center of circular drill (core_dist == 0.0): projects along +X -> (6, 5)
    let sm_ctr =
        point_to_pad_drill_signed_margin_closest_nm(Point::mm(5.0, 5.0), &circ_drill).unwrap();
    assert!((sm_ctr.margin_nm - (-1_000_000.0)).abs() < 1e-6);
    assert_eq!(sm_ctr.boundary_point, Point::mm(6.0, 5.0));

    // Horizontal oval drill (4x2 mm, radius=1 mm): point on core axis (5.5, 5.0) projects in +Y -> (5.5, 6.0)
    let mut horiz_oval = smd.clone();
    horiz_oval.drill = Some(DrillShape::Oval {
        width: Nm::from_mm(4.0),
        height: Nm::from_mm(2.0),
    });
    let sm_h =
        point_to_pad_drill_signed_margin_closest_nm(Point::mm(5.5, 5.0), &horiz_oval).unwrap();
    assert!((sm_h.margin_nm - (-1_000_000.0)).abs() < 1e-6);
    assert_eq!(sm_h.boundary_point, Point::mm(5.5, 6.0));

    // Vertical oval drill (2x4 mm, radius=1 mm): point on core axis (5.0, 5.5) projects in +X -> (6.0, 5.5)
    let mut vert_oval = smd.clone();
    vert_oval.drill = Some(DrillShape::Oval {
        width: Nm::from_mm(2.0),
        height: Nm::from_mm(4.0),
    });
    let sm_v =
        point_to_pad_drill_signed_margin_closest_nm(Point::mm(5.0, 5.5), &vert_oval).unwrap();
    assert!((sm_v.margin_nm - (-1_000_000.0)).abs() < 1e-6);
    assert_eq!(sm_v.boundary_point, Point::mm(6.0, 5.5));

    // Square oval drill (2x2 mm, a == (0,0)): a.x.abs() >= a.y.abs() is true -> projects in +Y -> (5.0, 6.0)
    let mut sq_oval = smd;
    sq_oval.drill = Some(DrillShape::Oval {
        width: Nm::from_mm(2.0),
        height: Nm::from_mm(2.0),
    });
    let sm_sq = point_to_pad_drill_signed_margin_closest_nm(Point::mm(5.0, 5.0), &sq_oval).unwrap();
    assert!((sm_sq.margin_nm - (-1_000_000.0)).abs() < 1e-6);
    assert_eq!(sm_sq.boundary_point, Point::mm(5.0, 6.0));
}

#[test]
fn npth_oval_slot_board_margin_edge_and_tie_cases() {
    use pcb_core::spatial::IndexedPolygon;

    let make_npth_slot = |id: u32, pos: Point, w: f64, h: f64| Pad {
        id: PadId(id),
        name: format!("SLOT{id}"),
        identity: None,
        property: PadProperty::None,
        mask_layers: PadMaskSides::default(),
        position: pos,
        copper_offset: Point::ORIGIN,
        shape: PadShape::Oval {
            width: Nm::from_mm(w),
            height: Nm::from_mm(h),
        },
        rotation_mdeg: 0,
        layers: LayerSet::All,
        net: None,
        drill: Some(DrillShape::Oval {
            width: Nm::from_mm(w),
            height: Nm::from_mm(h),
        }),
        zone_connect: None,
        clearance: None,
        die_length: Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    };

    // Board 0..40 x 0..40 with NPTH oval slot at (6, 20) (width 4, height 2 -> x=[4,8], y=[19,21]).
    let mut b = Board::builder("npth-slot-tests", Rect::from_mm(0.0, 0.0, 40.0, 40.0));
    b.add_smd_circle_pad(
        "U1.1",
        Point::mm(20.0, 20.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        None,
    );
    let mut board = b.build();
    board
        .pads
        .push(make_npth_slot(2, Point::mm(6.0, 20.0), 4.0, 2.0));

    // 1) Point equidistant from left board edge (x=0) and slot left edge (x=4) at (2, 20):
    //    distance = 2.0 mm to both; witness must stay on board edge (0, 20), not slot (4, 20).
    let pm = point_to_board_margin_closest_nm(Point::mm(2.0, 20.0), &board);
    assert!((pm.margin_nm - 2_000_000.0).abs() < 1e-6);
    assert_eq!(pm.boundary_point, Point::mm(0.0, 20.0));
    let ipm = point_to_indexed_board_margin_closest_nm(Point::mm(2.0, 20.0), &board, None, &[]);
    assert_eq!(ipm, pm);

    // 2) Segment at x=2, y=[19.5, 20.5]: equidistant (2.0 mm) from board edge x=0 and slot x=4.
    let seg_tie = Segment::new(Point::mm(2.0, 19.5), Point::mm(2.0, 20.5));
    let sm = segment_to_board_margin_closest_nm(seg_tie, &board);
    assert!((sm.margin_nm - 2_000_000.0).abs() < 1e-6);
    assert_eq!(sm.boundary_point.x, Nm::from_mm(0.0));
    let ism = segment_to_indexed_board_margin_closest_nm(seg_tie, &board, None, &[]);
    assert_eq!(ism, sm);

    // 3) Polygon enclosing SMD pad (20,20) but NOT enclosing NPTH slot (6,20):
    //    must report positive margin (not 0.0!).
    let around_smd = Polygon::from_rect(Rect::from_mm(18.0, 18.0, 22.0, 22.0));
    let m_smd = polygon_to_board_margin_nm(&around_smd, &board);
    assert!((m_smd - 10_000_000.0).abs() < 1e-6, "got {m_smd}");
    let mc_smd = polygon_to_board_margin_closest_nm(&around_smd, &board);
    assert!((mc_smd.margin_nm - 10_000_000.0).abs() < 1e-6);
    let ip_smd = IndexedPolygon::new(&around_smd);
    let im_smd =
        indexed_polygon_to_board_margin_closest_within_nm(&ip_smd, &board, None, &[], 11_000_000.0)
            .unwrap();
    assert!((im_smd.margin_nm - 10_000_000.0).abs() < 1e-6);

    // 4) Polygon whose EDGES are closer to NPTH slot than any VERTEX, with 2 edges near the slot
    //    (first edge farther than second edge, killing `margin == 0.0` -> `!=` early return!).
    //    Slot is at (20, 20) (width 4, height 2 -> x=[18,22], y=[19,21]).
    //    Use a board with slot at (20, 20) and an SMD pad at (10, 10).
    let mut b2 = Board::builder("npth-edge", Rect::from_mm(0.0, 0.0, 40.0, 40.0));
    b2.add_smd_circle_pad(
        "U1.1",
        Point::mm(20.0, 23.0),
        Nm::from_mm(1.0),
        LayerId::TOP,
        None,
    );
    let mut board2 = b2.build();
    board2
        .pads
        .push(make_npth_slot(2, Point::mm(20.0, 20.0), 4.0, 2.0));
    // Concave / L-like or polygon with edge 0 at y=25 (dist 4 mm from slot top y=21) and edge 1 at y=22.5 (dist 1.5 mm)
    // while vertices are at x=12 and x=28 (vertex dist to slot > 6 mm, outline dist >= 6 mm).
    // Simple 4-vertex trapezoid:
    //   v0=(12, 24), v1=(28, 24) -> edge 0 is at y=24 (dist 3.0 mm from slot y=21)
    //   Wait: edge 0 is horizontal y=24, let's make a polygon ABOVE the slot:
    //   v0=(12, 25), v1=(28, 25) -> edge 0 dist = 4.0 mm
    //   v2=(28, 23), v3=(12, 23) -> edge 2 dist = 2.0 mm!
    //   Vertices are at (12,25), (28,25), (28,23), (12,23):
    //   dist from (12,23) to slot right/left (18,21) is sqrt(36+4) = 6.32 mm!
    //   dist from board outline (0..40) is >= 12 mm!
    //   So vertex margin = 6.32 mm; edge 0 dist = 4.0 mm (< 6.32); edge 2 dist = 2.0 mm (< 4.0)!
    let above_slot = Polygon::new(vec![
        Point::mm(12.0, 25.0),
        Point::mm(28.0, 25.0),
        Point::mm(28.0, 23.0),
        Point::mm(12.0, 23.0),
    ]);
    let m_edge = polygon_to_board_margin_nm(&above_slot, &board2);
    assert!((m_edge - 2_000_000.0).abs() < 1e-6, "got {m_edge}");
    let mc_edge = polygon_to_board_margin_closest_nm(&above_slot, &board2);
    assert!((mc_edge.margin_nm - 2_000_000.0).abs() < 1e-6);
    assert_eq!(mc_edge.boundary_point.y, Nm::from_mm(21.0));

    // 5) Tie-breaking in polygon_to_board_margin_closest_nm between vertex and edge:
    //    Poly at x=[12,28], y=[23,38] -> top vertices at y=38 have margin 2.0 mm to board top y=40,
    //    bottom edge at y=23 has distance 2.0 mm to slot top y=21!
    //    Witness must stay on board top (y=40), NOT slot (y=21)!
    let tie_slot_poly = Polygon::new(vec![
        Point::mm(12.0, 38.0),
        Point::mm(28.0, 38.0),
        Point::mm(28.0, 23.0),
        Point::mm(12.0, 23.0),
    ]);
    let mc_tie = polygon_to_board_margin_closest_nm(&tie_slot_poly, &board2);
    assert!((mc_tie.margin_nm - 2_000_000.0).abs() < 1e-6);
    assert_eq!(mc_tie.boundary_point.y, Nm::from_mm(40.0));

    // 6) Small polygon completely INSIDE NPTH oval slot:
    //    kills `m <= 0.0` -> `m > 0.0` in indexed_to_board_margin_closest_within_impl.
    let inside_slot = Polygon::from_rect(Rect::from_mm(19.5, 19.5, 20.5, 20.5));
    let ip_in = IndexedPolygon::new(&inside_slot);
    let im_in =
        indexed_polygon_to_board_margin_closest_within_nm(&ip_in, &board2, None, &[], 5_000_000.0)
            .expect("polygon inside NPTH slot must report negative margin");
    assert!(im_in.margin_nm < 0.0, "got {}", im_in.margin_nm);

    // 7) Deterministic bpoly_idx ordering for two NPTH oval slots at equal distance from two
    //    different edges of `poly` (slot 0 near edge 2, slot 1 near edge 0):
    //    With bpoly_idx += 1, slot 0 (bpoly_idx=0) beats slot 1 (bpoly_idx=1) even though edge 0 < edge 2!
    let mut board3 = Board::builder("two-slots", Rect::from_mm(0.0, 0.0, 40.0, 40.0)).build();
    // Slot 0 below poly (near edge 2 at y=22, slot top at y=20 -> dist 2 mm)
    board3
        .pads
        .push(make_npth_slot(1, Point::mm(20.0, 19.0), 4.0, 2.0));
    // Slot 1 above poly (near edge 0 at y=24, slot bottom at y=26 -> dist 2 mm)
    board3
        .pads
        .push(make_npth_slot(2, Point::mm(20.0, 27.0), 4.0, 2.0));
    let between_slots = Polygon::new(vec![
        Point::mm(12.0, 24.0),
        Point::mm(28.0, 24.0),
        Point::mm(28.0, 22.0),
        Point::mm(12.0, 22.0),
    ]);
    let ip_between = IndexedPolygon::new(&between_slots);
    let im_two = indexed_polygon_to_board_margin_closest_within_nm(
        &ip_between,
        &board3,
        None,
        &[],
        3_000_000.0,
    )
    .unwrap();
    assert!((im_two.margin_nm - 2_000_000.0).abs() < 1e-6);
    assert_eq!(
        im_two.boundary_point.y,
        Nm::from_mm(20.0),
        "slot 0 (lower bpoly_idx) must win tie over slot 1"
    );
}

#[test]
fn pad_drill_and_filled_polygon_indexed_closest_within() {
    use pcb_core::FilledPolygon;
    use pcb_core::spatial::{IndexedFilledPolygon, IndexedPolygon};

    let mut drilled = make_pad(
        Point::mm(10.0, 10.0),
        PadShape::Circle {
            diameter: Nm::from_mm(2.0),
        },
        0,
    );
    drilled.drill = Some(DrillShape::Circle(Nm::from_mm(2.0))); // radius 1 mm -> x=[9,11], y=[9,11]

    let poly = Polygon::from_rect(Rect::from_mm(13.0, 9.0, 15.0, 11.0)); // 2 mm right of drill edge
    let ipoly = IndexedPolygon::new(&poly);

    // NaN and negative max_dist_nm -> None even when drill center lies inside polygon!
    let mut inside_poly_drill = drilled.clone();
    inside_poly_drill.position = Point::mm(14.0, 10.0);
    assert!(
        pad_drill_to_indexed_polygon_closest_within_nm(&inside_poly_drill, &ipoly, f64::NAN)
            .is_none()
    );
    assert!(
        pad_drill_to_indexed_polygon_closest_within_nm(&inside_poly_drill, &ipoly, -1.0).is_none()
    );
    // Too small threshold (bbox doesn't intersect) -> None
    assert!(
        pad_drill_to_indexed_polygon_closest_within_nm(&drilled, &ipoly, 1_000_000.0).is_none()
    );
    // Bbox intersects (poly_bbox at x=13, drill_bb at x=11, expand by 1.999mm? No, expand by 2.0mm touches)
    // Test just below 2.0 mm vs exact 2.0 mm:
    let mut diag_drill = drilled.clone();
    diag_drill.position = Point::mm(11.0, 13.0); // drill_bb x=[10,12], y=[12,14]; dist to corner (13,11) is sqrt(8)-1 = 1.828 mm
    assert!(
        pad_drill_to_indexed_polygon_closest_within_nm(&diag_drill, &ipoly, 1_500_000.0).is_none()
    );
    let cp_exact =
        pad_drill_to_indexed_polygon_closest_within_nm(&drilled, &ipoly, 2_000_000.0).unwrap();
    assert!((cp_exact.distance_nm - 2_000_000.0).abs() < 1e-6);

    // Touching drill with max_dist_nm == 0.0 -> Some(0.0) (kills < -> <=)
    let mut touching = drilled.clone();
    touching.position = Point::mm(12.0, 10.0);
    let cp_touch = pad_drill_to_indexed_polygon_closest_within_nm(&touching, &ipoly, 0.0).unwrap();
    assert_eq!(cp_touch.distance_nm, 0.0);

    // Filled polygon without holes and with a hole
    let fp_no_hole = FilledPolygon::solid(poly.clone());
    let ifp_no_hole = IndexedFilledPolygon::new(&fp_no_hole);
    let cp_fp0 =
        pad_drill_to_indexed_filled_polygon_closest_within_nm(&drilled, &ifp_no_hole, 2_500_000.0)
            .unwrap();
    assert!((cp_fp0.distance_nm - 2_000_000.0).abs() < 1e-6);

    let fp_with_hole = FilledPolygon::new(
        Polygon::from_rect(Rect::from_mm(0.0, 0.0, 20.0, 20.0)),
        vec![Polygon::from_rect(Rect::from_mm(7.0, 7.0, 13.0, 13.0))],
    );
    let ifp_hole = IndexedFilledPolygon::new(&fp_with_hole);
    // Drill at (10,10) r=1 inside hole [7..13]x[7..13] -> 2 mm from hole wall
    let cp_fp_h =
        pad_drill_to_indexed_filled_polygon_closest_within_nm(&drilled, &ifp_hole, 2_500_000.0)
            .unwrap();
    assert!((cp_fp_h.distance_nm - 2_000_000.0).abs() < 1e-6);

    // indexed_filled_polygon_to_indexed_polygon_closest_within_nm (both without and with holes)
    let other_poly = Polygon::from_rect(Rect::from_mm(9.0, 9.0, 11.0, 11.0));
    let iother = IndexedPolygon::new(&other_poly);
    let cp_f2p_0 = indexed_filled_polygon_to_indexed_polygon_closest_within_nm(
        &ifp_no_hole,
        &iother,
        2_500_000.0,
    )
    .unwrap();
    assert!((cp_f2p_0.distance_nm - 2_000_000.0).abs() < 1e-6);
    let cp_f2p_h = indexed_filled_polygon_to_indexed_polygon_closest_within_nm(
        &ifp_hole,
        &iother,
        2_500_000.0,
    )
    .unwrap();
    assert!((cp_f2p_h.distance_nm - 2_000_000.0).abs() < 1e-6);
}
