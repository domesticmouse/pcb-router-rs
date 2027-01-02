use super::polylabel::{
    max_margin_interior_point_for_shape, max_margin_interior_point_for_shape_with_stats,
    signed_distance_to_indexed_poly,
};
use super::*;
use pcb_core::{DesignRules, Layer, LayerId, LayerRole, LayerSet, NetId, Nm, Pad, PadId, PadShape};

fn minimal_board(outline: Rect) -> Board {
    Board {
        name: "test".into(),
        outline,
        outline_polygon: None,
        cutouts: Vec::new(),
        layers: vec![Layer {
            id: LayerId(0),
            name: "F.Cu".into(),
            role: LayerRole::Signal,
            thickness: None,
        }],
        stackup_dielectrics: Vec::new(),
        board_thickness: None,
        nets: Vec::new(),
        pads: Vec::new(),
        keepouts: Vec::new(),
        copper_graphics: Vec::new(),
        zones: Vec::new(),
        teardrop_pads: Vec::new(),
        diff_pairs: Vec::new(),
        length_rules: Vec::new(),
        skew_rules: Vec::new(),
        rules: DesignRules {
            clearance: Nm(0),
            min_clearance: Some(Nm(0)),
            edge_clearance: Nm(0),
            ..DesignRules::default()
        },
    }
}

fn make_pad(pos: Point, shape: PadShape, rotation_mdeg: i32) -> Pad {
    Pad {
        id: PadId(0),
        name: "P1".into(),
        identity: None,
        property: pcb_core::PadProperty::None,
        mask_layers: pcb_core::PadMaskSides::default(),
        net: Some(NetId(0)),
        position: pos,
        copper_offset: pcb_core::Point::ORIGIN,
        shape,
        layers: LayerSet::Single(LayerId(0)),
        drill: None,
        rotation_mdeg,
        zone_connect: None,
        clearance: None,
        die_length: pcb_core::Nm::ZERO,
        remove_unused_layers: false,
        keep_end_layers: false,
    }
}

fn contour_bbox(pts: &[IntPoint<i64>]) -> (i64, i64, i64, i64) {
    let mut min_x = i64::MAX;
    let mut max_x = i64::MIN;
    let mut min_y = i64::MAX;
    let mut max_y = i64::MIN;
    for p in pts {
        min_x = min_x.min(p.x);
        max_x = max_x.max(p.x);
        min_y = min_y.min(p.y);
        max_y = max_y.max(p.y);
    }
    (min_x, min_y, max_x, max_y)
}

fn square_shape(min_x: i64, min_y: i64, max_x: i64, max_y: i64) -> IntShape<i64> {
    vec![vec![
        IntPoint::new(min_x, min_y),
        IntPoint::new(max_x, min_y),
        IntPoint::new(max_x, max_y),
        IntPoint::new(min_x, max_y),
    ]]
}

fn square_with_hole(outer: (i64, i64, i64, i64), hole: (i64, i64, i64, i64)) -> IntShape<i64> {
    vec![
        vec![
            IntPoint::new(outer.0, outer.1),
            IntPoint::new(outer.2, outer.1),
            IntPoint::new(outer.2, outer.3),
            IntPoint::new(outer.0, outer.3),
        ],
        // CW hole
        vec![
            IntPoint::new(hole.0, hole.1),
            IntPoint::new(hole.0, hole.3),
            IntPoint::new(hole.2, hole.3),
            IntPoint::new(hole.2, hole.1),
        ],
    ]
}

#[test]
fn constants_and_arc_options() {
    assert_eq!(MAX_SAFE_COORD_NM, 4_611_686_018_427_387_903);
    assert_eq!(MIN_SAFE_COORD_NM, -4_611_686_018_427_387_904);
    assert_eq!(arc_options().max_step, Angle::from_bits(1 << 27));
    assert_eq!(arc_options().rotation_precision, 16);
}

#[test]
fn rect_polygon_and_shape_conversions() {
    // Degenerate rects: only x invalid, or only y invalid.
    assert!(rect_to_ccw_contour(Rect::new(Point::nm(10, 0), Point::nm(10, 20))).is_none());
    assert!(rect_to_ccw_contour(Rect::new(Point::nm(0, 20), Point::nm(10, 20))).is_none());
    assert!(rect_to_ccw_contour(Rect::new(Point::nm(0, 0), Point::nm(10, 20))).is_some());

    // Polygon conversions: < 3 vertices, collinear, CCW triangle, CW triangle.
    assert!(
        polygon_to_ccw_contour(&Polygon::new(vec![Point::nm(0, 0), Point::nm(10, 0)])).is_none()
    );
    let ccw_tri = Polygon::new(vec![Point::nm(0, 0), Point::nm(10, 0), Point::nm(0, 10)]);
    let ccw = polygon_to_ccw_contour(&ccw_tri).unwrap();
    assert_eq!(ccw.len(), 3);
    assert_eq!(ccw[0], IntPoint::new(0, 0));
    assert_eq!(ccw[1], IntPoint::new(10, 0));

    let cw_tri = Polygon::new(vec![Point::nm(0, 0), Point::nm(0, 10), Point::nm(10, 0)]);
    let normalized = polygon_to_ccw_contour(&cw_tri).unwrap();
    assert_eq!(
        normalized,
        vec![
            IntPoint::new(10, 0),
            IntPoint::new(0, 10),
            IntPoint::new(0, 0),
        ]
    );

    // int_shape_to_filled_polygon: 2-vertex outer rejected, 3-vertex outer accepted.
    assert!(
        int_shape_to_filled_polygon(&vec![vec![IntPoint::new(0, 0), IntPoint::new(10, 0)]])
            .is_none()
    );
    let filled = int_shape_to_filled_polygon(&vec![ccw]).unwrap();
    assert_eq!(filled.outer.vertices.len(), 3);
}

#[test]
fn validate_board_coordinates_exact_boundaries() {
    // With all clearances 0 and no pads/tracks/vias, margin == 1_000_000.
    let margin: i64 = 1_000_000;
    let min_ok = MIN_SAFE_COORD_NM + margin;
    let max_ok = MAX_SAFE_COORD_NM - margin;

    let ok_board = minimal_board(Rect::new(
        Point::nm(min_ok, min_ok),
        Point::nm(max_ok, max_ok),
    ));
    assert!(validate_board_coordinates(&ok_board, &[], &[]).is_ok());

    // Each coordinate 1 nm past safe bound must fail independently.
    let bad_min_x = minimal_board(Rect::new(Point::nm(min_ok - 1, 0), Point::nm(100, 100)));
    assert!(validate_board_coordinates(&bad_min_x, &[], &[]).is_err());

    let bad_max_x = minimal_board(Rect::new(Point::nm(0, 0), Point::nm(max_ok + 1, 100)));
    assert!(validate_board_coordinates(&bad_max_x, &[], &[]).is_err());

    let bad_min_y = minimal_board(Rect::new(Point::nm(0, min_ok - 1), Point::nm(100, 100)));
    assert!(validate_board_coordinates(&bad_min_y, &[], &[]).is_err());

    let bad_max_y = minimal_board(Rect::new(Point::nm(0, 0), Point::nm(100, max_ok + 1)));
    assert!(validate_board_coordinates(&bad_max_y, &[], &[]).is_err());
}

#[test]
fn circumscribed_circle_and_halos_exact_geometry() {
    // First vertex of circumscribed_circle is at angle +0.5 * step (quadrant 1: x > 0, y > 0).
    let circle = circumscribed_circle(Point::nm(0, 0), 100_000);
    assert_eq!(circle.len(), CIRCLE_SIDES);
    assert!(circle[0].x > 0 && circle[0].y > 0);

    // Circle pad with odd diameter to distinguish (d + 1) / 2 from (d - 1) / 2 and (d * 1) / 2.
    let cpad = make_pad(
        Point::nm(0, 0),
        PadShape::Circle {
            diameter: Nm(100_001),
        },
        0,
    );
    assert_eq!(
        circumscribed_pad_halo(&cpad, 50_000),
        circumscribed_circle(Point::nm(0, 0), 100_001)
    );

    // RoundRect pad with distinct width, height, corner_radius, and clearance.
    let rr_pad = make_pad(
        Point::nm(1_000_000, 2_000_000),
        PadShape::RoundRect {
            width: Nm(800_000),
            height: Nm(400_000),
            corner_radius: Nm(100_000),
        },
        0,
    );
    let rr_halo = circumscribed_pad_halo(&rr_pad, 200_000);
    let (min_x, min_y, max_x, max_y) = contour_bbox(&rr_halo);
    // Expected half-extents: core_hx = 300_000, core_hy = 100_000, r_v = circumscribed_radius(300_000, 32)
    let r_v = circumscribed_radius(300_000, CIRCLE_SIDES);
    assert!((max_x - 1_000_000 - (300_000 + r_v)).abs() < 2_000);
    assert!((1_000_000 - min_x - (300_000 + r_v)).abs() < 2_000);
    assert!((max_y - 2_000_000 - (100_000 + r_v)).abs() < 2_000);
    assert!((2_000_000 - min_y - (100_000 + r_v)).abs() < 2_000);

    // Square oval pad (width == height, odd width).
    let sq_oval = make_pad(
        Point::nm(0, 0),
        PadShape::Oval {
            width: Nm(100_001),
            height: Nm(100_001),
        },
        0,
    );
    assert_eq!(
        circumscribed_pad_halo(&sq_oval, 50_000),
        circumscribed_circle(Point::nm(0, 0), 100_001)
    );

    // Horizontal rotated oval (width > height, 45 deg, odd minor).
    let h_oval = make_pad(
        Point::nm(0, 0),
        PadShape::Oval {
            width: Nm(1_000_001),
            height: Nm(200_001),
        },
        45_000,
    );
    let h_halo = circumscribed_pad_halo(&h_oval, 100_000);
    let half_span = 400_000.0 * std::f64::consts::FRAC_1_SQRT_2;
    let expected_h = circumscribed_capsule(
        Point::nm(-(half_span.round() as i64), -(half_span.round() as i64)),
        Point::nm(half_span.round() as i64, half_span.round() as i64),
        200_001,
    );
    assert_eq!(h_halo, expected_h);

    // Vertical rotated oval (height > width, 30 deg, odd minor).
    let v_oval = make_pad(
        Point::nm(0, 0),
        PadShape::Oval {
            width: Nm(200_001),
            height: Nm(1_000_001),
        },
        30_000,
    );
    let v_halo = circumscribed_pad_halo(&v_oval, 100_000);
    let rad = 30_000_f64.to_radians() / 1000.0;
    let rx = -400_000.0 * rad.sin();
    let ry = 400_000.0 * rad.cos();
    let expected_v = circumscribed_capsule(
        Point::nm(-(rx.round() as i64), -(ry.round() as i64)),
        Point::nm(rx.round() as i64, ry.round() as i64),
        200_001,
    );
    assert_eq!(v_halo, expected_v);

    // Track halo with odd width.
    let tr = Track {
        net: NetId(0),
        layer: LayerId(0),
        start: Point::nm(0, 0),
        end: Point::nm(500_000, 0),
        width: Nm(100_001),
    };
    assert_eq!(
        circumscribed_track_halo(&tr, 50_000),
        circumscribed_capsule(tr.start, tr.end, 100_001)
    );

    // Via halo with odd diameter.
    let via = Via {
        net: NetId(0),
        position: Point::nm(0, 0),
        diameter: Nm(300_001),
        drill: Nm(150_000),
        start_layer: LayerId(0),
        end_layer: LayerId(0),
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    assert_eq!(
        circumscribed_via_halo(&via, 50_000),
        circumscribed_circle(via.position, 200_001)
    );
}

#[test]
fn halo_generators_harden_overflow_extreme_and_non_positive_inputs() {
    use super::MAX_SAFE_COORD_NM;
    use super::MIN_SAFE_COORD_NM;

    // Non-positive radii return empty contours instead of degenerate collapsed rings.
    assert!(circumscribed_circle(Point::ORIGIN, 0).is_empty());
    assert!(circumscribed_circle(Point::ORIGIN, -100).is_empty());
    assert!(circumscribed_capsule(Point::ORIGIN, Point::nm(1000, 0), 0).is_empty());
    assert!(circumscribed_capsule(Point::ORIGIN, Point::nm(1000, 0), -50).is_empty());

    // Extreme i64::MAX / ±2^62 boundary coordinates and clearances saturate cleanly without panic
    // and return empty contours when vertices leave ±2^62 nm.
    assert!(circumscribed_circle(Point::nm(MAX_SAFE_COORD_NM, 0), 1_000).is_empty());
    assert!(circumscribed_circle(Point::nm(MIN_SAFE_COORD_NM, 0), 1_000).is_empty());
    assert!(circumscribed_circle(Point::ORIGIN, i64::MAX).is_empty());
    assert!(
        circumscribed_capsule(
            Point::nm(MIN_SAFE_COORD_NM, 0),
            Point::nm(MAX_SAFE_COORD_NM, 0),
            1_000
        )
        .is_empty()
    );

    let max_pad = make_pad(
        Point::ORIGIN,
        PadShape::Circle {
            diameter: Nm(i64::MAX),
        },
        0,
    );
    assert!(circumscribed_pad_halo(&max_pad, i64::MAX).is_empty());

    let max_oval_pad = make_pad(
        Point::ORIGIN,
        PadShape::Oval {
            width: Nm(i64::MAX),
            height: Nm(i64::MAX - 10),
        },
        45_000,
    );
    assert!(circumscribed_pad_halo(&max_oval_pad, i64::MAX).is_empty());
    assert!(
        circumscribed_pad_drill_halo(
            &max_pad,
            pcb_core::DrillShape::Circle(Nm(i64::MAX)),
            i64::MAX
        )
        .is_empty()
    );

    let max_track = Track {
        net: NetId(1),
        layer: LayerId(0),
        start: Point::nm(MAX_SAFE_COORD_NM, 0),
        end: Point::nm(MAX_SAFE_COORD_NM, 10_000),
        width: Nm(i64::MAX),
    };
    assert!(circumscribed_track_halo(&max_track, i64::MAX).is_empty());

    let max_via = Via {
        net: NetId(1),
        position: Point::nm(MIN_SAFE_COORD_NM, 0),
        diameter: Nm(i64::MAX),
        drill: Nm(i64::MAX),
        start_layer: LayerId(0),
        end_layer: LayerId(1),
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    assert!(circumscribed_via_halo(&max_via, i64::MAX).is_empty());
}

#[test]
fn morphological_opening_preserves_wide_region() {
    let wide = vec![square_shape(0, 0, 1_000_000, 1_000_000)];
    let opened = morphological_opening(&wide, Nm(600_000)).unwrap();
    assert!(!opened.is_empty());
}

#[test]
fn thermal_spokes_unrotated_circle_and_rotated_rect() {
    let cpad = make_pad(
        Point::nm(0, 0),
        PadShape::Circle {
            diameter: Nm(600_000),
        },
        0,
    );
    let spokes = thermal_spokes_for_pad(&cpad, Nm(200_000), Nm(300_000), Nm(200_000));
    let gap_circ = circumscribed_radius(200_000, CIRCLE_SIDES);
    // Circle pads emit 45°/135°/225°/315° default spokes (ADR 0021).
    let reach = (400_000 + gap_circ) as f64;
    let half_w = 150_000.0;
    let c45 = std::f64::consts::FRAC_1_SQRT_2;
    let min_diag = (-(half_w + half_w) * c45).round() as i64;
    let max_diag = ((reach + half_w) * c45).round() as i64;
    // +45° spoke
    assert_eq!(
        contour_bbox(&spokes[0]),
        (min_diag, min_diag, max_diag, max_diag)
    );
    // +225° spoke (-X rotated +45°)
    assert_eq!(
        contour_bbox(&spokes[1]),
        (-max_diag, -max_diag, -min_diag, -min_diag)
    );
    // +135° spoke (+Y rotated +45°)
    assert_eq!(
        contour_bbox(&spokes[2]),
        (-max_diag, min_diag, -min_diag, max_diag)
    );
    // +315° spoke (-Y rotated +45°)
    assert_eq!(
        contour_bbox(&spokes[3]),
        (min_diag, -max_diag, max_diag, -min_diag)
    );

    // Rotated non-square rect pad (45 deg): verify distinct reach_x and reach_y.
    let rpad = make_pad(
        Point::nm(0, 0),
        PadShape::Rect {
            width: Nm(1_000_000),
            height: Nm(400_000),
        },
        45_000,
    );
    let rspokes = thermal_spokes_for_pad(&rpad, Nm(100_000), Nm(200_000), Nm(150_000));
    let gap_r = circumscribed_radius(100_000, CIRCLE_SIDES) as f64;
    let rx = 500_000.0 + gap_r + 75_000.0;
    let ry = 200_000.0 + gap_r + 75_000.0;
    let c45 = std::f64::consts::FRAC_1_SQRT_2;
    // +X spoke tip midpoint is at (rx * c45, rx * c45)
    let max_px = rspokes[0].iter().map(|p| p.x).max().unwrap();
    let max_py = rspokes[0].iter().map(|p| p.y).max().unwrap();
    assert!(((max_px as f64) - (rx + 100_000.0) * c45).abs() <= 2.0);
    assert!(((max_py as f64) - (rx + 100_000.0) * c45).abs() <= 2.0);
    // +Y spoke tip has lx in [-100_000, 100_000], ly = ry -> wx = lx*c45 - ry*c45, wy = lx*c45 + ry*c45
    let min_yx = rspokes[2].iter().map(|p| p.x).min().unwrap();
    let max_yy = rspokes[2].iter().map(|p| p.y).max().unwrap();
    assert!(((min_yx as f64) - (-100_000.0 - ry) * c45).abs() <= 2.0);
    assert!(((max_yy as f64) - (100_000.0 + ry) * c45).abs() <= 2.0);
}

#[test]
fn signed_distance_expanding_window_and_sign() {
    let shape = square_shape(0, 0, 2_000_000, 2_000_000);
    let filled = int_shape_to_filled_polygon(&shape).unwrap();
    let indexed = pcb_core::spatial::IndexedFilledPolygon::new(&filled);

    // Center is 1_000_000 nm from all edges; initial_radius = 250_000 forces window expansion.
    let d_in = signed_distance_to_indexed_poly(
        Point::nm(1_000_000, 1_000_000),
        &indexed,
        250_000,
        3_000_000,
    );
    assert!((d_in - 1_000_000.0).abs() < 1e-6);

    // Outside point must have negative signed distance.
    let d_out = signed_distance_to_indexed_poly(
        Point::nm(-500_000, 1_000_000),
        &indexed,
        250_000,
        3_000_000,
    );
    assert!((d_out + 500_000.0).abs() < 1e-6);
}

#[test]
fn max_margin_interior_point_refinement_and_tie_breaking() {
    // Degenerate / empty shapes return None, including when best_dist == 0.0 exactly.
    assert!(max_margin_interior_point(&Vec::new()).is_none());
    let split_holed = vec![
        vec![
            IntPoint::new(0, 0),
            IntPoint::new(4, 0),
            IntPoint::new(4, 4),
            IntPoint::new(0, 4),
        ],
        // Two CW holes meeting at x = 2 so root (2, 2) lies on boundary with exact dist == 0.0.
        vec![
            IntPoint::new(0, 0),
            IntPoint::new(0, 4),
            IntPoint::new(2, 4),
            IntPoint::new(2, 0),
        ],
        vec![
            IntPoint::new(2, 0),
            IntPoint::new(2, 4),
            IntPoint::new(4, 4),
            IntPoint::new(4, 0),
        ],
    ];
    assert!(max_margin_interior_point_for_shape(&split_holed).is_none());

    // Odd tiny 3x3 square verifies root_h = side / 2 (returns (1, 1), not (2, 2) from side * 2).
    let tiny = square_shape(0, 0, 3, 3);
    assert_eq!(
        max_margin_interior_point_for_shape(&tiny),
        Some((Point::nm(1, 1), 1.0))
    );

    // Connected shape in [0, 4M]^2 where SE child (3M, 1M) sets best_dist = 180k while SW child (1M, 1M)
    // has dist = -848.5k and h = 1M: only `h * SQRT_2` (not `h + SQRT_2` or `h / SQRT_2`) keeps SW unpruned
    // so the larger 200k pocket at [0, 400k]^2 is discovered!
    let corner_pocket = vec![vec![
        IntPoint::new(0, 0),
        IntPoint::new(4_000_000, 0),
        IntPoint::new(4_000_000, 4_000_000),
        IntPoint::new(3_950_000, 4_000_000),
        IntPoint::new(3_950_000, 50_000),
        IntPoint::new(3_180_000, 50_000),
        IntPoint::new(3_180_000, 1_180_000),
        IntPoint::new(2_820_000, 1_180_000),
        IntPoint::new(2_820_000, 820_000),
        IntPoint::new(3_130_000, 820_000),
        IntPoint::new(3_130_000, 50_000),
        IntPoint::new(400_000, 50_000),
        IntPoint::new(400_000, 400_000),
        IntPoint::new(0, 400_000),
    ]];
    let (cp_pt, cp_m) = max_margin_interior_point_for_shape(&corner_pocket).unwrap();
    assert!(
        cp_m > 180_000.0 && (200_000.0 - cp_m) <= 50_000.0,
        "expected SW 200k pocket within 50um precision, got {cp_m} at {cp_pt:?}"
    );
    assert!(cp_pt.x.0 < 500_000 && cp_pt.y.0 < 500_000);

    // Symmetric holed square: root center is inside the hole, all 4 quadrants tie -> picks (-nh, -nh).
    let sym_holed = square_with_hole(
        (0, 0, 4_000_000, 4_000_000),
        (1_000_000, 1_000_000, 3_000_000, 3_000_000),
    );
    let (pt, margin) = max_margin_interior_point_for_shape(&sym_holed).unwrap();
    let expected_corner_margin = 1_000_000.0 / (1.0 + std::f64::consts::FRAC_1_SQRT_2);
    assert!(
        margin > 550_000.0 && (margin - expected_corner_margin).abs() <= 50_000.0,
        "expected corner margin within 50um of {expected_corner_margin}, got {margin}"
    );
    assert!(pt.x.0 < 1_000_000 && pt.y.0 < 1_000_000);

    // Asymmetrically shifted holes forcing the unique maximum into each of the 4 quadrants.
    let cases = [
        // Open pocket in SW (x < 2M, y < 2M)
        ((1_600_000, 1_600_000, 3_800_000, 3_800_000), (true, true)),
        // Open pocket in SE (x > 2M, y < 2M)
        ((200_000, 1_600_000, 2_400_000, 3_800_000), (false, true)),
        // Open pocket in NW (x < 2M, y > 2M)
        ((1_600_000, 200_000, 3_800_000, 2_400_000), (true, false)),
        // Open pocket in NE (x > 2M, y > 2M)
        ((200_000, 200_000, 2_400_000, 2_400_000), (false, false)),
    ];
    for (hole, (expect_low_x, expect_low_y)) in cases {
        let s = square_with_hole((0, 0, 4_000_000, 4_000_000), hole);
        let (p, m) = max_margin_interior_point_for_shape(&s).unwrap();
        assert!(m > 650_000.0, "expected margin > 650um, got {m}");
        assert_eq!(p.x.0 < 2_000_000, expect_low_x);
        assert_eq!(p.y.0 < 2_000_000, expect_low_y);
    }

    // Multi-shape selection: larger margin wins regardless of order.
    let small = square_shape(0, 0, 1_000_000, 1_000_000);
    let big = square_shape(5_000_000, 0, 7_000_000, 2_000_000);
    let (p1, m1) = max_margin_interior_point(&vec![small.clone(), big.clone()]).unwrap();
    assert_eq!(p1, Point::nm(6_000_000, 1_000_000));
    assert!((m1 - 1_000_000.0).abs() < 1.0);
    let (p2, _) = max_margin_interior_point(&vec![big, small.clone()]).unwrap();
    assert_eq!(p2, Point::nm(6_000_000, 1_000_000));

    // Tie-breaking within 1.0 nm: smaller (x, y) wins.
    let right = square_shape(2_000_000, 0, 3_000_000, 1_000_000);
    let (pt_tie, _) = max_margin_interior_point(&vec![right, small.clone()]).unwrap();
    assert_eq!(pt_tie, Point::nm(500_000, 500_000));

    // Margin difference of exactly 1.0 nm: NOT > bm + 1.0, so smaller (x, y) still wins.
    let right_plus_1 = square_shape(2_000_000, 0, 3_000_002, 1_000_002);
    let (pt_exact_1, m_exact_1) =
        max_margin_interior_point(&vec![small.clone(), right_plus_1]).unwrap();
    assert_eq!(pt_exact_1, Point::nm(500_000, 500_000));
    assert!((m_exact_1 - 500_000.0).abs() < 1e-6);

    // Same center point (500k, 500k), diamond margin = 707_107 / sqrt(2) ≈ 500_000.256 (within 1.0 nm):
    // `<` keeps first shape (margin 500_000.0), whereas `<=` would replace it with 500_000.256!
    let d = 707_107;
    let same_center_diamond = vec![vec![
        IntPoint::new(500_000 + d, 500_000),
        IntPoint::new(500_000, 500_000 + d),
        IntPoint::new(500_000 - d, 500_000),
        IntPoint::new(500_000, 500_000 - d),
    ]];
    let (pt_same, m_same) = max_margin_interior_point(&vec![small, same_center_diamond]).unwrap();
    assert_eq!(pt_same, Point::nm(500_000, 500_000));
    assert!((m_same - 500_000.0).abs() < 0.05);
}

#[test]
fn int_bbox_and_aabb_culled_booleans_preserve_exact_geometry() {
    let b1 = IntBbox {
        min_x: 0,
        min_y: 0,
        max_x: 100,
        max_y: 200,
    };
    let b2 = IntBbox {
        min_x: 100,
        min_y: 200,
        max_x: 300,
        max_y: 400,
    };
    // Inclusive touching boundary intersects; 1 nm gap on any axis does not.
    assert!(b1.intersects(b2));
    assert!(!b1.intersects(IntBbox {
        min_x: 101,
        min_y: 0,
        max_x: 200,
        max_y: 200,
    }));
    assert!(!b1.intersects(IntBbox {
        min_x: -50,
        min_y: 0,
        max_x: -1,
        max_y: 200,
    }));
    assert!(!b1.intersects(IntBbox {
        min_x: 0,
        min_y: 201,
        max_x: 100,
        max_y: 300,
    }));
    assert!(!b1.intersects(IntBbox {
        min_x: 0,
        min_y: -50,
        max_x: 100,
        max_y: -1,
    }));

    let expanded = b1.expand(10);
    assert_eq!(
        expanded,
        IntBbox {
            min_x: -10,
            min_y: -10,
            max_x: 110,
            max_y: 210,
        }
    );
    assert_eq!(b1.expand(-5), b1);
    assert_eq!(expanded.to_ccw_contour().unwrap().len(), 4);
    assert!(
        IntBbox {
            min_x: 5,
            min_y: 0,
            max_x: 5,
            max_y: 10,
        }
        .to_ccw_contour()
        .is_none()
    );
    assert!(
        IntBbox {
            min_x: 0,
            min_y: 5,
            max_x: 10,
            max_y: 5,
        }
        .to_ccw_contour()
        .is_none()
    );
    assert!(IntBbox::from_contour(&Vec::new()).is_none());

    // `intersect_shapes` with overlapping and non-overlapping holes and disjoint shapes.
    let big_outer = vec![
        IntPoint::new(0, 0),
        IntPoint::new(10_000, 0),
        IntPoint::new(10_000, 10_000),
        IntPoint::new(0, 10_000),
    ];
    let hole_near = vec![
        IntPoint::new(1_000, 1_000),
        IntPoint::new(1_000, 2_000),
        IntPoint::new(2_000, 2_000),
        IntPoint::new(2_000, 1_000),
    ];
    let hole_far = vec![
        IntPoint::new(8_000, 8_000),
        IntPoint::new(8_000, 9_000),
        IntPoint::new(9_000, 9_000),
        IntPoint::new(9_000, 8_000),
    ];
    let far_shape = vec![vec![
        IntPoint::new(20_000, 0),
        IntPoint::new(22_000, 0),
        IntPoint::new(22_000, 2_000),
        IntPoint::new(20_000, 2_000),
    ]];
    let subj = vec![vec![big_outer, hole_near, hole_far], far_shape];
    let clip_near = vec![vec![vec![
        IntPoint::new(500, 500),
        IntPoint::new(3_000, 500),
        IntPoint::new(3_000, 3_000),
        IntPoint::new(500, 3_000),
    ]]];
    let inter = intersect_shapes(&subj, &clip_near);
    assert_eq!(inter.len(), 1);
    // Overlapping `hole_near` must be preserved while `hole_far` and `far_shape` are culled.
    assert_eq!(inter[0].len(), 2);
    let inter_area: u128 = int_shapes_to_filled_polygons(&inter)
        .iter()
        .map(|p| p.area_nm2())
        .sum();
    assert_eq!(inter_area, 2_500 * 2_500 - 1_000 * 1_000);

    // Symmetric operand order produces identical area.
    let inter_rev = intersect_shapes(&clip_near, &subj);
    let inter_rev_area: u128 = int_shapes_to_filled_polygons(&inter_rev)
        .iter()
        .map(|p| p.area_nm2())
        .sum();
    assert_eq!(inter_rev_area, inter_area);

    // Completely disjoint intersection returns empty immediately.
    let clip_disjoint = vec![vec![vec![
        IntPoint::new(50_000, 50_000),
        IntPoint::new(51_000, 50_000),
        IntPoint::new(51_000, 51_000),
        IntPoint::new(50_000, 51_000),
    ]]];
    assert!(intersect_shapes(&subj, &clip_disjoint).is_empty());

    // `difference_with_contours` preserves untouched shapes and skips disjoint clips.
    let s_left = vec![
        IntPoint::new(0, 0),
        IntPoint::new(1_000, 0),
        IntPoint::new(1_000, 1_000),
        IntPoint::new(0, 1_000),
    ];
    let s_right = vec![
        IntPoint::new(5_000, 0),
        IntPoint::new(6_000, 0),
        IntPoint::new(6_000, 1_000),
        IntPoint::new(5_000, 1_000),
    ];
    let cut_left = vec![
        IntPoint::new(0, 0),
        IntPoint::new(500, 0),
        IntPoint::new(500, 1_000),
        IntPoint::new(0, 1_000),
    ];
    let cut_far = vec![
        IntPoint::new(9_000, 0),
        IntPoint::new(9_500, 0),
        IntPoint::new(9_500, 1_000),
        IntPoint::new(9_000, 1_000),
    ];
    let diff = difference_with_contours(
        &vec![vec![s_left.clone()], vec![s_right.clone()]],
        &[cut_left, cut_far.clone()],
    );
    let diff_area: u128 = int_shapes_to_filled_polygons(&diff)
        .iter()
        .map(|p| p.area_nm2())
        .sum();
    assert_eq!(diff_area, 500 * 1_000 + 1_000 * 1_000);

    // Clip wholly disjoint from all subject shapes returns subject unchanged.
    let diff_none = difference_with_contours(&vec![vec![s_left]], &[cut_far]);
    let diff_none_area: u128 = int_shapes_to_filled_polygons(&diff_none)
        .iter()
        .map(|p| p.area_nm2())
        .sum();
    assert_eq!(diff_none_area, 1_000 * 1_000);
}

#[test]
fn difference_shapes_aabb_culling_and_union_all_shapes_equivalence() {
    let mk_sq = |x0: i64, y0: i64, x1: i64, y1: i64| -> IntContour<i64> {
        vec![
            IntPoint::new(x0, y0),
            IntPoint::new(x1, y0),
            IntPoint::new(x1, y1),
            IntPoint::new(x0, y1),
        ]
    };

    // 1. difference_shapes: empty subject / empty clip / wholly disjoint clip / partial overlap.
    let s_left = vec![mk_sq(0, 0, 2_000, 2_000)];
    let s_right = vec![mk_sq(10_000, 0, 12_000, 2_000)];
    let subj = vec![s_left.clone(), s_right.clone()];
    let clip_overlap = vec![vec![mk_sq(1_000, 0, 2_000, 2_000)]];
    let clip_far = vec![vec![mk_sq(50_000, 50_000, 51_000, 51_000)]];

    assert!(difference_shapes(&Vec::new(), &clip_overlap).is_empty());
    assert_eq!(difference_shapes(&subj, &Vec::new()), subj);
    assert_eq!(difference_shapes(&subj, &clip_far), subj);

    // Mixed overlapping + untouched shapes: untouched `s_right` preserved verbatim, `s_left` cut in half.
    let clip_mixed = vec![clip_overlap[0].clone(), clip_far[0].clone()];
    let diff_mixed = difference_shapes(&subj, &clip_mixed);
    let diff_area: u128 = int_shapes_to_filled_polygons(&diff_mixed)
        .iter()
        .map(|p| p.area_nm2())
        .sum();
    assert_eq!(diff_area, 1_000 * 2_000 + 2_000 * 2_000);
    assert!(
        diff_mixed.contains(&s_right),
        "disjoint subject shape must be forwarded untouched"
    );

    // 2. union_all_shapes: 0, 1, and multiple overlapping/hole-bearing shapes match iterative union_shapes.
    assert!(union_all_shapes(&[]).is_empty());
    assert_eq!(
        union_all_shapes(&[vec![s_left.clone()]]),
        vec![s_left.clone()]
    );

    let hole_cw = vec![
        IntPoint::new(500, 500),
        IntPoint::new(500, 1_500),
        IntPoint::new(1_500, 1_500),
        IntPoint::new(1_500, 500),
    ];
    let shape_with_hole = vec![vec![mk_sq(0, 0, 4_000, 4_000), hole_cw]];
    let shape_overlap = vec![vec![mk_sq(3_000, 0, 6_000, 4_000)]];
    let shape_disjoint = vec![vec![mk_sq(10_000, 0, 12_000, 2_000)]];

    let inputs = vec![
        shape_with_hole.clone(),
        shape_overlap.clone(),
        shape_disjoint.clone(),
    ];
    let batched = union_all_shapes(&inputs);
    let mut iterative = union_shapes(&shape_with_hole, &shape_overlap);
    iterative = union_shapes(&iterative, &shape_disjoint);

    let batched_polys = int_shapes_to_filled_polygons(&batched);
    let iterative_polys = int_shapes_to_filled_polygons(&iterative);
    assert_eq!(batched_polys, iterative_polys);
    let total_area: u128 = batched_polys.iter().map(|p| p.area_nm2()).sum();
    assert_eq!(total_area, 6_000 * 4_000 - 1_000 * 1_000 + 2_000 * 2_000);
}

#[test]
fn ceil_half_i64_tht_drill_spoke_reach_and_overflow_guards() {
    assert_eq!(ceil_half_i64(-5), 0);
    assert_eq!(ceil_half_i64(0), 0);
    assert_eq!(ceil_half_i64(1), 1);
    assert_eq!(ceil_half_i64(2), 1);
    assert_eq!(ceil_half_i64(3), 2);
    assert_eq!(ceil_half_i64(i64::MAX), i64::MAX / 2 + 1);

    // Flashed THT pad with odd drill > pad.shape: spoke reach uses ceil(drill / 2).
    let mut tht_pad = make_pad(
        Point::nm(0, 0),
        PadShape::Circle {
            diameter: Nm(400_000),
        },
        0,
    );
    tht_pad.drill = Some(pcb_core::DrillShape::Circle(Nm(1_000_001)));
    let spokes = thermal_spokes_for_pad(&tht_pad, Nm(200_000), Nm(300_000), Nm(200_000));
    let gap_circ = circumscribed_radius(200_000, CIRCLE_SIDES);
    // drill_r = ceil(1_000_001 / 2) = 500_001, overlap = max(100_000, 50_000) = 100_000
    // Circle pads emit 45°/135°/225°/315° spokes (ADR 0021).
    let expected_reach = (500_001 + gap_circ + 100_000) as f64;
    let half_w = 150_000.0;
    let c45 = std::f64::consts::FRAC_1_SQRT_2;
    let min_diag = (-(half_w + half_w) * c45).round() as i64;
    let max_diag = ((expected_reach + half_w) * c45).round() as i64;
    assert_eq!(
        contour_bbox(&spokes[0]),
        (min_diag, min_diag, max_diag, max_diag)
    );
    assert_eq!(
        contour_bbox(&spokes[1]),
        (-max_diag, -max_diag, -min_diag, -min_diag)
    );
    assert_eq!(
        contour_bbox(&spokes[2]),
        (-max_diag, min_diag, -min_diag, max_diag)
    );
    assert_eq!(
        contour_bbox(&spokes[3]),
        (min_diag, -max_diag, max_diag, -min_diag)
    );

    // i64::MIN in rules/net/zone/pad/track/via dimensions returns CoordinateOutOfRange without panicking.
    let mut b_rules = minimal_board(Rect::from_mm(0.0, 0.0, 10.0, 10.0));
    b_rules.rules.clearance = Nm(i64::MIN);
    assert!(matches!(
        validate_board_coordinates(&b_rules, &[], &[]),
        Err(PourError::CoordinateOutOfRange { .. })
    ));

    let mut b_net = minimal_board(Rect::from_mm(0.0, 0.0, 10.0, 10.0));
    b_net.nets.push(pcb_core::Net {
        id: NetId(0),
        name: "N".into(),
        trace_width: None,
        min_trace_width: None,
        clearance: Some(Nm(i64::MIN)),
        via_diameter: None,
        via_drill: None,
    });
    assert!(matches!(
        validate_board_coordinates(&b_net, &[], &[]),
        Err(PourError::CoordinateOutOfRange { .. })
    ));

    let mut b_pad = minimal_board(Rect::from_mm(0.0, 0.0, 10.0, 10.0));
    let mut bad_pad = make_pad(
        Point::mm(5.0, 5.0),
        PadShape::Circle {
            diameter: Nm(500_000),
        },
        0,
    );
    bad_pad.drill = Some(pcb_core::DrillShape::Circle(Nm(i64::MIN)));
    b_pad.pads.push(bad_pad);
    assert!(matches!(
        validate_board_coordinates(&b_pad, &[], &[]),
        Err(PourError::CoordinateOutOfRange { .. })
    ));

    let b_ok = minimal_board(Rect::from_mm(0.0, 0.0, 10.0, 10.0));
    let bad_track = Track {
        net: NetId(0),
        layer: LayerId(0),
        start: Point::mm(1.0, 1.0),
        end: Point::mm(2.0, 1.0),
        width: Nm(i64::MIN),
    };
    assert!(matches!(
        validate_board_coordinates(&b_ok, &[bad_track], &[]),
        Err(PourError::CoordinateOutOfRange { .. })
    ));
    let bad_via = Via {
        net: NetId(0),
        position: Point::mm(5.0, 5.0),
        diameter: Nm(i64::MIN),
        drill: Nm(300_000),
        start_layer: LayerId(0),
        end_layer: LayerId(0),
        protection: None,
        kind: pcb_core::ViaKind::Standard,
        flashed_layers: None,
        remove_unused_layers: false,
        keep_end_layers: false,
    };
    assert!(matches!(
        validate_board_coordinates(&b_ok, &[], &[bad_via]),
        Err(PourError::CoordinateOutOfRange { .. })
    ));

    // board_substrate_inset_by on extreme i64::MAX margin returns empty cleanly without overflow.
    let inset_extreme = board_substrate_inset_by(&b_ok, i64::MAX).expect("no overflow");
    assert!(inset_extreme.is_empty());
}

#[test]
fn polylabel_discovers_thin_perimeter_rings_and_high_aspect_channels() {
    // Tied initial Polylabel grid cells (5 cells of 2x2mm along [0, 10mm] x [0, 2mm]):
    // strict `dist > best_dist` keeps the first (smallest x) cell `(1mm, 1mm)`.
    let rect_tied = square_shape(0, 0, 10_000_000, 2_000_000);
    let (tied_res, tied_seeds, _, _) = max_margin_interior_point_for_shape_with_stats(&rect_tied);
    let (tied_pt, tied_m) = tied_res.unwrap();
    assert_eq!(tied_seeds, 5);
    assert_eq!(tied_pt, Point::nm(1_000_000, 1_000_000));
    assert!((tied_m - 1_000_000.0).abs() < 1.0);

    // 50 um precision early-out stops refinement well below the 400-pop cap on sym_holed.
    let sym_holed = square_with_hole(
        (0, 0, 4_000_000, 4_000_000),
        (1_000_000, 1_000_000, 3_000_000, 3_000_000),
    );
    let (sym_res, sym_seeds, sym_disc, sym_ref) =
        max_margin_interior_point_for_shape_with_stats(&sym_holed);
    assert!(sym_res.is_some());
    assert_eq!(sym_seeds, 1);
    assert!(sym_disc > 0);
    assert!(
        sym_ref < 40,
        "50um precision early-out should stop well below 400 pops, got {sym_ref}"
    );

    // Boundary-only shape with initial best_dist == 0.0 must stay in discovery mode (not
    // treat best_dist == 0.0 as interior).
    let split_holed = vec![
        vec![
            IntPoint::new(0, 0),
            IntPoint::new(4, 0),
            IntPoint::new(4, 4),
            IntPoint::new(0, 4),
        ],
        vec![
            IntPoint::new(0, 0),
            IntPoint::new(0, 4),
            IntPoint::new(2, 4),
            IntPoint::new(2, 0),
        ],
        vec![
            IntPoint::new(2, 0),
            IntPoint::new(2, 4),
            IntPoint::new(4, 4),
            IntPoint::new(4, 0),
        ],
    ];
    let (split_res, _, split_disc, split_ref) =
        max_margin_interior_point_for_shape_with_stats(&split_holed);
    assert!(split_res.is_none());
    assert!(split_disc > 0 && split_ref == 0);

    // 100 x 100 mm thin 0.25 mm perimeter ring: requires >400 discovery pops before finding
    // an interior point (previously exhausted the 400-pop cap and returned None), then hits
    // the 400-pop refinement cap.
    let thin_ring = square_with_hole(
        (0, 0, 100_000_000, 100_000_000),
        (250_000, 250_000, 99_750_000, 99_750_000),
    );
    let filled_ring = int_shape_to_filled_polygon(&thin_ring).unwrap();
    let (ring_res, _, ring_disc, ring_ref) =
        max_margin_interior_point_for_shape_with_stats(&thin_ring);
    let (ring_pt, ring_margin) = ring_res.expect("must find interior of ring");
    assert!(filled_ring.contains_point(ring_pt));
    assert!(
        ring_disc > 400,
        "expected >400 discovery pops, got {ring_disc}"
    );
    assert_eq!(ring_ref, 400, "expected exact 400-pop refinement budget");
    assert!(
        ring_margin > 70_000.0,
        "expected positive interior margin in 0.25mm ring, got {ring_margin}"
    );

    // Hairline 100 x 100 mm, 20 nm rim exhausts the exact 4_000-pop discovery cap cleanly.
    let hairline_ring = square_with_hole(
        (0, 0, 100_000_000, 100_000_000),
        (20, 20, 99_999_980, 99_999_980),
    );
    let (hair_res, _, hair_disc, hair_ref) =
        max_margin_interior_point_for_shape_with_stats(&hairline_ring);
    assert!(hair_res.is_none());
    assert_eq!(
        hair_disc, 4_000,
        "expected exact 4_000-pop discovery budget"
    );
    assert_eq!(hair_ref, 0);

    // 10 x 10 mm, 0.5 mm ring converges within the documented 50 um precision bound.
    let med_ring = square_with_hole(
        (0, 0, 10_000_000, 10_000_000),
        (500_000, 500_000, 9_500_000, 9_500_000),
    );
    let filled_med = int_shape_to_filled_polygon(&med_ring).unwrap();
    let (med_pt, med_margin) =
        max_margin_interior_point_for_shape(&med_ring).expect("must find interior of 10mm ring");
    assert!(filled_med.contains_point(med_pt));
    let expected_med_corner = 500_000.0 / (1.0 + std::f64::consts::FRAC_1_SQRT_2);
    assert!(
        (med_margin - expected_med_corner).abs() <= 50_000.0,
        "10mm ring margin {med_margin} not within 50um of {expected_med_corner}"
    );

    // Even thinner 100 x 100 mm, 0.15 mm ring exercises the 4_000 discovery pop budget.
    let ultra_thin_ring = square_with_hole(
        (0, 0, 100_000_000, 100_000_000),
        (150_000, 150_000, 99_850_000, 99_850_000),
    );
    let filled_ultra = int_shape_to_filled_polygon(&ultra_thin_ring).unwrap();
    let (ultra_pt, ultra_margin) = max_margin_interior_point_for_shape(&ultra_thin_ring)
        .expect("must find interior of 0.15mm ring");
    assert!(filled_ultra.contains_point(ultra_pt));
    assert!(ultra_margin > 30_000.0, "got {ultra_margin}");

    // High-aspect horizontal strip (100 x 0.5 mm) and vertical strip (0.5 x 100 mm):
    // seeded by Polylabel grid of cell size `width.min(height).max(side / 16)` (16 cells).
    for strip in [
        square_shape(0, 0, 100_000_000, 500_000),
        square_shape(0, 0, 500_000, 100_000_000),
    ] {
        let filled = int_shape_to_filled_polygon(&strip).unwrap();
        let (res, seeds, _, _) = max_margin_interior_point_for_shape_with_stats(&strip);
        assert_eq!(seeds, 16, "expected 16 Polylabel seed cells (side / 16)");
        let (pt, margin) = res.expect("must find interior of strip");
        assert!(filled.contains_point(pt));
        assert!(
            (200_000.0..=250_001.0).contains(&margin),
            "expected strip margin in [200um, 250um], got {margin} at {pt:?}"
        );
    }
}

#[test]
fn polygon_pad_halo_extents_and_thermal_spokes() {
    let poly = Polygon::from_rect(Rect::new(
        Point::nm(-1_000_000, -2_000_000),
        Point::nm(1_500_000, 2_500_000),
    ));
    let shape = PadShape::Polygons(vec![poly]);

    // pad_local_half_extents must negate negative min.x / min.y.
    assert_eq!(
        pad_local_half_extents(&shape),
        (1_000_000.0, 1_500_000.0, 2_000_000.0, 2_500_000.0)
    );

    // push_pad_halo pushes non-empty polygon shapes and skips empty ones.
    let pad = make_pad(Point::nm(0, 0), shape, 0);
    let mut contours = Vec::new();
    let mut poly_shapes = Vec::new();
    push_pad_halo(&pad, 100_000, &mut contours, &mut poly_shapes).expect("push_pad_halo");
    assert!(contours.is_empty());
    assert_eq!(poly_shapes.len(), 1);

    let empty_pad = make_pad(Point::nm(0, 0), PadShape::Polygons(Vec::new()), 0);
    let mut empty_shapes = Vec::new();
    push_pad_halo(&empty_pad, 100_000, &mut contours, &mut empty_shapes).expect("empty");
    assert!(empty_shapes.is_empty());

    // thermal_spokes_for_pad on Polygons pad must reach beyond -min.x and -min.y.
    let spokes = thermal_spokes_for_pad(&pad, Nm(200_000), Nm(300_000), Nm(200_000));
    let min_neg_x = spokes[1].iter().map(|p| p.x).min().unwrap();
    let min_neg_y = spokes[3].iter().map(|p| p.y).min().unwrap();
    assert!(
        min_neg_x < -1_200_000,
        "-X spoke must extend past -1.2mm, got {min_neg_x}"
    );
    assert!(
        min_neg_y < -2_200_000,
        "-Y spoke must extend past -2.2mm, got {min_neg_y}"
    );
}

#[test]
fn int_shapes_contains_point_edges_vertices_collinear_and_holes() {
    // Diamond with diagonal edges covering both dy > 0 and dy < 0, plus a square hole.
    let diamond = vec![
        IntPoint::new(0, 10),
        IntPoint::new(10, 0),
        IntPoint::new(0, -10),
        IntPoint::new(-10, 0),
    ];
    let hole = vec![
        IntPoint::new(-2, -2),
        IntPoint::new(-2, 2),
        IntPoint::new(2, 2),
        IntPoint::new(2, -2),
    ];
    let solid_shape = vec![vec![diamond.clone()]];
    let holed_shape = vec![vec![diamond, hole]];

    // Center (0, 0) lies on the exact y-level of vertices (-10, 0) and (10, 0):
    // kills ay > py -> >= and by > py -> >= and cross.signum() == dy.signum() -> !=.
    assert!(int_shapes_contains_point(&solid_shape, IntPoint::new(0, 0)));
    assert!(!int_shapes_contains_point(
        &holed_shape,
        IntPoint::new(0, 0)
    ));

    // Strictly inside above and below y=0.
    assert!(int_shapes_contains_point(&solid_shape, IntPoint::new(1, 5)));
    assert!(int_shapes_contains_point(
        &solid_shape,
        IntPoint::new(-1, -5)
    ));

    // Strictly outside.
    assert!(!int_shapes_contains_point(
        &solid_shape,
        IntPoint::new(20, 0)
    ));
    assert!(!int_shapes_contains_point(
        &solid_shape,
        IntPoint::new(-20, 0)
    ));
    assert!(!int_shapes_contains_point(
        &solid_shape,
        IntPoint::new(6, 6)
    ));
    assert!(!int_shapes_contains_point(
        &solid_shape,
        IntPoint::new(-6, -6)
    ));

    // On diagonal edges (cross == 0 and within bbox).
    assert!(int_shapes_contains_point(&solid_shape, IntPoint::new(5, 5)));
    assert!(int_shapes_contains_point(
        &solid_shape,
        IntPoint::new(-5, 5)
    ));
    assert!(int_shapes_contains_point(
        &solid_shape,
        IntPoint::new(5, -5)
    ));
    assert!(int_shapes_contains_point(
        &solid_shape,
        IntPoint::new(-5, -5)
    ));

    // Collinear with diagonal edge (0,10)-(10,0) (x + y = 10) but outside segment bbox:
    // (-2, 12): px < min(ax, bx) and py > max(ay, by)
    // (12, -2): px > max(ax, bx) and py < min(ay, by)
    assert!(!int_shapes_contains_point(
        &solid_shape,
        IntPoint::new(-2, 12)
    ));
    assert!(!int_shapes_contains_point(
        &solid_shape,
        IntPoint::new(12, -2)
    ));
    // Collinear with (0,10)-(-10,0) (y - x = 10) outside segment:
    // (2, 12): px > max, py > max; (-12, -2): px < min, py < min
    assert!(!int_shapes_contains_point(
        &solid_shape,
        IntPoint::new(2, 12)
    ));
    assert!(!int_shapes_contains_point(
        &solid_shape,
        IntPoint::new(-12, -2)
    ));

    // Degenerate contour (< 3 points) returns false.
    assert!(!int_shapes_contains_point(
        &[vec![vec![IntPoint::new(0, 0), IntPoint::new(10, 0)]]],
        IntPoint::new(5, 0)
    ));
}
