use crate::board::{CopperGraphic, CopperGraphicShape};
use crate::geom::{Point, Segment};

use super::{
    point_to_polygon_distance_nm, point_to_segment_distance_nm, segment_to_polygon_distance_nm,
    segment_to_segment_distance_nm,
};

/// Euclidean distance in nanometers from `p` to the outer copper boundary of `cg`
/// (`0.0` when `p` lies inside or on the copper graphic).
pub fn point_to_copper_graphic_distance_nm(p: Point, cg: &CopperGraphic) -> f64 {
    match &cg.shape {
        CopperGraphicShape::Segment { start, end, width } => {
            (point_to_segment_distance_nm(p, Segment::new(*start, *end)) - width.half_f64())
                .max(0.0)
        }
        CopperGraphicShape::Polygon(poly) => point_to_polygon_distance_nm(p, poly),
    }
}

/// Euclidean distance in nanometers from `seg` to the outer copper boundary of `cg`
/// (`0.0` when `seg` touches or overlaps the copper graphic).
pub fn segment_to_copper_graphic_distance_nm(seg: Segment, cg: &CopperGraphic) -> f64 {
    match &cg.shape {
        CopperGraphicShape::Segment { start, end, width } => {
            (segment_to_segment_distance_nm(seg, Segment::new(*start, *end)) - width.half_f64())
                .max(0.0)
        }
        CopperGraphicShape::Polygon(poly) => segment_to_polygon_distance_nm(seg, poly),
    }
}
