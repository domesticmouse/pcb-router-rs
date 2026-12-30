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

/// Convert a nanometer diameter or full extent to its half-length (radius / half-extent)
/// in `f32` millimeters.
#[inline]
pub fn nm_half_to_mm(len_nm: i64) -> f32 {
    (len_nm as f64 * 0.5e-6) as f32
}

/// Validate that `base_vertex` and all local indices `0..added_vertices` fit in `u32`
/// without overflow, returning `Some(base_u32)` when safe.
fn checked_vertex_base(base_vertex: usize, added_vertices: usize) -> Option<u32> {
    if added_vertices == 0 {
        return None;
    }
    let last_vertex = base_vertex.checked_add(added_vertices - 1)?;
    u32::try_from(last_vertex).ok()?;
    u32::try_from(base_vertex).ok()
}

/// Validate `base_vertex`, `vert_count`, and every local triangle index against `u32` bounds,
/// returning the mapped global `u32` triangle indices only when the entire batch is valid.
fn checked_map_indices(
    base_vertex: usize,
    vert_count: usize,
    local_indices: &[usize],
) -> Option<Vec<u32>> {
    if local_indices.len() < 3 || !local_indices.len().is_multiple_of(3) {
        return None;
    }
    let base_u32 = checked_vertex_base(base_vertex, vert_count)?;
    let mut mapped = Vec::with_capacity(local_indices.len());
    for &idx in local_indices {
        if idx >= vert_count {
            return None;
        }
        let local_u32 = u32::try_from(idx).ok()?;
        mapped.push(base_u32.checked_add(local_u32)?);
    }
    Some(mapped)
}

fn triangulate_rings(
    outer: &[Point],
    holes: &[pcb_core::Polygon],
    origin_nm: (i64, i64),
    out_vertices: &mut Vec<f32>,
    out_indices: &mut Vec<u32>,
) {
    if outer.len() < 3 {
        return;
    }

    let total_verts = outer.len()
        + holes
            .iter()
            .filter(|h| h.vertices.len() >= 3)
            .map(|h| h.vertices.len())
            .sum::<usize>();

    let base_vertex = out_vertices.len() / 2;
    if checked_vertex_base(base_vertex, total_verts).is_none() {
        return;
    }

    let mut flat_coords = Vec::with_capacity(total_verts * 2);
    let mut hole_indices = Vec::with_capacity(holes.len());
    let mut vert_count = 0usize;

    for &p in outer {
        flat_coords.push((i128::from(p.x.0) - i128::from(origin_nm.0)) as f64 * 1e-6);
        flat_coords.push((i128::from(p.y.0) - i128::from(origin_nm.1)) as f64 * 1e-6);
        vert_count += 1;
    }

    for hole in holes {
        if hole.vertices.len() < 3 {
            continue;
        }
        hole_indices.push(vert_count);
        for &p in &hole.vertices {
            flat_coords.push((i128::from(p.x.0) - i128::from(origin_nm.0)) as f64 * 1e-6);
            flat_coords.push((i128::from(p.y.0) - i128::from(origin_nm.1)) as f64 * 1e-6);
            vert_count += 1;
        }
    }

    let Ok(indices) = earcutr::earcut(&flat_coords, &hole_indices, 2) else {
        return;
    };
    let Some(mapped_indices) = checked_map_indices(base_vertex, vert_count, &indices) else {
        return;
    };

    out_vertices.reserve(flat_coords.len());
    out_vertices.extend(flat_coords.iter().map(|&c| c as f32));
    out_indices.extend(mapped_indices);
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
    triangulate_rings(ring, &[], origin_nm, out_vertices, out_indices);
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
    triangulate_rings(
        &poly.outer.vertices,
        &poly.holes,
        origin_nm,
        out_vertices,
        out_indices,
    );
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
    let Some(base_u32) = checked_vertex_base(base_vertex, 4) else {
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

    #[test]
    fn checked_vertex_base_enforces_u32_upper_bound() {
        let max_u32 = u32::MAX as usize;
        assert_eq!(checked_vertex_base(0, 0), None);
        assert_eq!(checked_vertex_base(0, 4), Some(0));
        assert_eq!(checked_vertex_base(max_u32 - 3, 4), Some(u32::MAX - 3));
        assert_eq!(checked_vertex_base(max_u32 - 2, 4), None);
        assert_eq!(checked_vertex_base(max_u32, 1), Some(u32::MAX));
        assert_eq!(checked_vertex_base(max_u32, 2), None);
        assert_eq!(checked_vertex_base(usize::MAX, 1), None);
    }

    #[test]
    fn checked_map_indices_rejects_overflow_oob_and_partial_triangles() {
        let max_u32 = u32::MAX as usize;

        // Exact fit at u32::MAX succeeds.
        assert_eq!(
            checked_map_indices(max_u32 - 2, 3, &[0, 1, 2]),
            Some(vec![u32::MAX - 2, u32::MAX - 1, u32::MAX])
        );
        // Overflow by 1 vertex rejects the entire batch atomically.
        assert_eq!(checked_map_indices(max_u32 - 1, 3, &[0, 1, 2]), None);
        // Out-of-bounds local index rejects the entire batch.
        assert_eq!(checked_map_indices(0, 3, &[0, 1, 3]), None);
        // Empty or non-multiple-of-3 index counts are rejected.
        assert_eq!(checked_map_indices(0, 3, &[]), None);
        assert_eq!(checked_map_indices(0, 3, &[0, 1]), None);
        assert_eq!(checked_map_indices(0, 4, &[0, 1, 2, 3]), None);
    }
}
