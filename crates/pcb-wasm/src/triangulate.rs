//! Worker-side `earcutr` polygon triangulation into board-center-relative `f32` mm buffers.

#![forbid(unsafe_code)]

use pcb_core::{FilledPolygon, Point, Rect};

/// Convert a single nanometer coordinate to board-center-relative `f32` millimeters.
#[inline]
pub fn nm_to_rel_mm(coord_nm: i64, origin_nm: i64) -> f32 {
    ((coord_nm - origin_nm) as f64 * 1e-6) as f32
}

/// Convert a nanometer length/radius/dimension to `f32` millimeters.
#[inline]
pub fn nm_len_to_mm(len_nm: i64) -> f32 {
    (len_nm as f64 * 1e-6) as f32
}

/// Triangulate a simple closed polygon ring (no holes) into `out_vertices` `(x, y)` in
/// board-center-relative `f32` mm and `out_indices` (`u32` triangle indices).
///
/// Degenerate polygons (`< 3` vertices, collinear rings, or `earcutr` failure) are skipped
/// cleanly without panicking or leaving orphaned vertices in `out_vertices`.
pub fn triangulate_polygon(
    ring: &[Point],
    origin_nm: (i64, i64),
    out_vertices: &mut Vec<f32>,
    out_indices: &mut Vec<u32>,
) {
    if ring.len() < 3 {
        return;
    }

    let mut flat_coords = Vec::with_capacity(ring.len() * 2);
    for &p in ring {
        flat_coords.push((p.x.0 - origin_nm.0) as f64 * 1e-6);
        flat_coords.push((p.y.0 - origin_nm.1) as f64 * 1e-6);
    }

    let Ok(indices) = earcutr::earcut(&flat_coords, &[], 2) else {
        return;
    };
    if indices.len() < 3 || !indices.len().is_multiple_of(3) {
        return;
    }

    let base_vertex = out_vertices.len() / 2;
    let Ok(base_u32) = u32::try_from(base_vertex) else {
        return;
    };

    out_vertices.reserve(ring.len() * 2);
    for &p in ring {
        out_vertices.push(nm_to_rel_mm(p.x.0, origin_nm.0));
        out_vertices.push(nm_to_rel_mm(p.y.0, origin_nm.1));
    }

    out_indices.reserve(indices.len());
    for idx in indices {
        if let Ok(local_u32) = u32::try_from(idx) {
            out_indices.push(base_u32 + local_u32);
        }
    }
}

/// Triangulate a [`FilledPolygon`] (outer boundary ring plus zero or more interior hole rings,
/// including KiCad **Keyhole Seam** polygons) into `out_vertices` and `out_indices`.
///
/// Degenerate outer rings (`< 3` vertices) are skipped; degenerate holes (`< 3` vertices) are
/// ignored while still triangulating the outer ring and any valid holes.
pub fn triangulate_filled_polygon(
    poly: &FilledPolygon,
    origin_nm: (i64, i64),
    out_vertices: &mut Vec<f32>,
    out_indices: &mut Vec<u32>,
) {
    if poly.outer.vertices.len() < 3 {
        return;
    }

    let total_verts = poly.outer.vertices.len()
        + poly
            .holes
            .iter()
            .filter(|h| h.vertices.len() >= 3)
            .map(|h| h.vertices.len())
            .sum::<usize>();

    let mut flat_coords = Vec::with_capacity(total_verts * 2);
    let mut hole_indices = Vec::with_capacity(poly.holes.len());
    let mut vert_count = 0usize;

    for &p in &poly.outer.vertices {
        flat_coords.push((p.x.0 - origin_nm.0) as f64 * 1e-6);
        flat_coords.push((p.y.0 - origin_nm.1) as f64 * 1e-6);
        vert_count += 1;
    }

    for hole in &poly.holes {
        if hole.vertices.len() < 3 {
            continue;
        }
        hole_indices.push(vert_count);
        for &p in &hole.vertices {
            flat_coords.push((p.x.0 - origin_nm.0) as f64 * 1e-6);
            flat_coords.push((p.y.0 - origin_nm.1) as f64 * 1e-6);
            vert_count += 1;
        }
    }

    let Ok(indices) = earcutr::earcut(&flat_coords, &hole_indices, 2) else {
        return;
    };
    if indices.len() < 3 || !indices.len().is_multiple_of(3) {
        return;
    }

    let base_vertex = out_vertices.len() / 2;
    let Ok(base_u32) = u32::try_from(base_vertex) else {
        return;
    };

    out_vertices.reserve(vert_count * 2);
    for &p in &poly.outer.vertices {
        out_vertices.push(nm_to_rel_mm(p.x.0, origin_nm.0));
        out_vertices.push(nm_to_rel_mm(p.y.0, origin_nm.1));
    }
    for hole in &poly.holes {
        if hole.vertices.len() < 3 {
            continue;
        }
        for &p in &hole.vertices {
            out_vertices.push(nm_to_rel_mm(p.x.0, origin_nm.0));
            out_vertices.push(nm_to_rel_mm(p.y.0, origin_nm.1));
        }
    }

    out_indices.reserve(indices.len());
    for idx in indices {
        if let Ok(local_u32) = u32::try_from(idx) {
            out_indices.push(base_u32 + local_u32);
        }
    }
}

/// Emit two CCW triangles for an axis-aligned [`Rect`] into `out_vertices` and `out_indices`.
///
/// Degenerate rectangles with non-positive width or height are skipped cleanly.
pub fn triangulate_rect(
    rect: Rect,
    origin_nm: (i64, i64),
    out_vertices: &mut Vec<f32>,
    out_indices: &mut Vec<u32>,
) {
    if rect.width().0 <= 0 || rect.height().0 <= 0 {
        return;
    }

    let base_vertex = out_vertices.len() / 2;
    let Ok(base_u32) = u32::try_from(base_vertex) else {
        return;
    };

    let min_x = nm_to_rel_mm(rect.min.x.0, origin_nm.0);
    let min_y = nm_to_rel_mm(rect.min.y.0, origin_nm.1);
    let max_x = nm_to_rel_mm(rect.max.x.0, origin_nm.0);
    let max_y = nm_to_rel_mm(rect.max.y.0, origin_nm.1);

    out_vertices.extend_from_slice(&[min_x, min_y, max_x, min_y, max_x, max_y, min_x, max_y]);
    out_indices.extend_from_slice(&[
        base_u32,
        base_u32 + 1,
        base_u32 + 2,
        base_u32,
        base_u32 + 2,
        base_u32 + 3,
    ]);
}

#[cfg(test)]
mod tests {
    use pcb_core::Polygon;

    use super::*;

    fn total_triangle_area(vertices: &[f32], indices: &[u32]) -> f64 {
        assert_eq!(indices.len() % 3, 0);
        let vert_count = vertices.len() / 2;
        let mut area = 0.0_f64;
        for tri in indices.as_chunks::<3>().0 {
            let i0 = tri[0] as usize;
            let i1 = tri[1] as usize;
            let i2 = tri[2] as usize;
            assert!(i0 < vert_count && i1 < vert_count && i2 < vert_count);
            let x0 = f64::from(vertices[i0 * 2]);
            let y0 = f64::from(vertices[i0 * 2 + 1]);
            let x1 = f64::from(vertices[i1 * 2]);
            let y1 = f64::from(vertices[i1 * 2 + 1]);
            let x2 = f64::from(vertices[i2 * 2]);
            let y2 = f64::from(vertices[i2 * 2 + 1]);
            area += ((x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)).abs() * 0.5;
        }
        area
    }

    #[test]
    fn triangulate_filled_polygon_with_hole_subtracts_hole_area() {
        // 10x10 mm square with a 4x4 mm centered hole -> expected area 100 - 16 = 84 mm^2.
        let outer = Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(10.0, 0.0),
            Point::mm(10.0, 10.0),
            Point::mm(0.0, 10.0),
        ]);
        let hole = Polygon::new(vec![
            Point::mm(3.0, 3.0),
            Point::mm(3.0, 7.0),
            Point::mm(7.0, 7.0),
            Point::mm(7.0, 3.0),
        ]);
        let fp = FilledPolygon::new(outer, vec![hole]);

        let mut verts = Vec::new();
        let mut indices = Vec::new();
        triangulate_filled_polygon(&fp, (5_000_000, 5_000_000), &mut verts, &mut indices);

        assert_eq!(verts.len(), 8 * 2);
        assert!(indices.len() >= 24);
        let area = total_triangle_area(&verts, &indices);
        assert!((area - 84.0).abs() < 1e-3, "expected 84.0 mm^2, got {area}");
    }

    #[test]
    fn triangulate_keyhole_seam_polygon_preserves_net_area() {
        // 10x10 mm outer square with a 4x4 mm interior void linked by a zero-width keyhole seam.
        let keyhole = Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(10.0, 0.0),
            Point::mm(10.0, 10.0),
            Point::mm(0.0, 10.0),
            Point::mm(0.0, 5.0),
            Point::mm(3.0, 5.0),
            Point::mm(3.0, 7.0),
            Point::mm(7.0, 7.0),
            Point::mm(7.0, 3.0),
            Point::mm(3.0, 3.0),
            Point::mm(3.0, 5.0),
            Point::mm(0.0, 5.0),
        ]);
        let fp = FilledPolygon::solid(keyhole);

        let mut verts = Vec::new();
        let mut indices = Vec::new();
        triangulate_filled_polygon(&fp, (0, 0), &mut verts, &mut indices);

        assert!(!indices.is_empty());
        let area = total_triangle_area(&verts, &indices);
        assert!((area - 84.0).abs() < 1e-3, "expected 84.0 mm^2, got {area}");
    }

    #[test]
    fn triangulate_polygon_appends_with_vertex_offset_for_cutouts() {
        let poly_a = [
            Point::mm(0.0, 0.0),
            Point::mm(4.0, 0.0),
            Point::mm(4.0, 2.0),
            Point::mm(0.0, 2.0),
        ];
        let poly_b = [
            Point::mm(10.0, 0.0),
            Point::mm(12.0, 0.0),
            Point::mm(12.0, 3.0),
            Point::mm(10.0, 3.0),
        ];

        let mut verts = Vec::new();
        let mut indices = Vec::new();
        triangulate_polygon(&poly_a, (0, 0), &mut verts, &mut indices);
        let first_idx_count = indices.len();
        triangulate_polygon(&poly_b, (0, 0), &mut verts, &mut indices);

        assert_eq!(verts.len(), 8 * 2);
        assert!(indices[first_idx_count..].iter().all(|&i| i >= 4));
        let area = total_triangle_area(&verts, &indices);
        assert!((area - 14.0).abs() < 1e-3, "expected 14.0 mm^2, got {area}");
    }

    #[test]
    fn degenerate_and_empty_polygons_are_skipped_cleanly() {
        let mut verts = Vec::new();
        let mut indices = Vec::new();

        // Empty and < 3 vertices.
        triangulate_polygon(&[], (0, 0), &mut verts, &mut indices);
        triangulate_polygon(
            &[Point::mm(0.0, 0.0), Point::mm(1.0, 0.0)],
            (0, 0),
            &mut verts,
            &mut indices,
        );
        // Collinear points.
        triangulate_polygon(
            &[
                Point::mm(0.0, 0.0),
                Point::mm(5.0, 0.0),
                Point::mm(10.0, 0.0),
            ],
            (0, 0),
            &mut verts,
            &mut indices,
        );
        // Degenerate FilledPolygon.
        triangulate_filled_polygon(&FilledPolygon::default(), (0, 0), &mut verts, &mut indices);
        // Degenerate Rect.
        triangulate_rect(
            Rect::from_mm(1.0, 1.0, 1.0, 5.0),
            (0, 0),
            &mut verts,
            &mut indices,
        );

        assert!(verts.is_empty());
        assert!(indices.is_empty());
    }

    #[test]
    fn triangulate_rect_emits_board_center_relative_mm() {
        let rect = Rect::from_mm(10.0, 20.0, 30.0, 40.0);
        let origin = rect.center();
        let mut verts = Vec::new();
        let mut indices = Vec::new();

        triangulate_rect(rect, (origin.x.0, origin.y.0), &mut verts, &mut indices);

        assert_eq!(
            verts,
            vec![-10.0, -10.0, 10.0, -10.0, 10.0, 10.0, -10.0, 10.0]
        );
        assert_eq!(indices, vec![0, 1, 2, 0, 2, 3]);
    }
}
