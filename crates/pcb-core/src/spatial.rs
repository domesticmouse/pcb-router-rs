//! Spatial acceleration structures (`AabbTree`, `IndexedPolygon`) over 2D board geometry.

use std::ops::ControlFlow;

use crate::geom::{Point, Polygon, Rect, Segment, orient2d};
use crate::solution::FilledPolygon;

/// Maximum entries stored in a single `AabbTree` leaf before median splitting.
const LEAF_SIZE: usize = 16;

/// Minimum edge count before `IndexedPolygon` builds an `AabbTree` over polygon edges.
const POLY_INDEX_THRESHOLD: usize = 64;

/// Entry stored inside an [`AabbTree`].
#[derive(Copy, Clone, Debug)]
pub struct AabbEntry {
    /// Axis-aligned bounding rectangle of the indexed item.
    pub bbox: Rect,
    /// Caller-defined item index returned on query hits.
    pub index: u32,
}

#[derive(Copy, Clone, Debug)]
struct BvhNode {
    bbox: Rect,
    /// When `count > 0`, leaf spanning `entries[first .. first + count]`.
    /// When `count == 0`, internal node whose left child is `node_idx + 1` and
    /// right child is `first`.
    first: u32,
    count: u32,
}

trait VisitCounter {
    fn record_leaf(&mut self, entry_count: usize);
}

struct NoCounter;

impl VisitCounter for NoCounter {
    #[inline]
    fn record_leaf(&mut self, _entry_count: usize) {}
}

/// Static flat 2D Bounding Volume Hierarchy (BVH) over axis-aligned rectangles.
///
/// Built top-down in `O(N log N)` via median splits on the longest centroid axis
/// with zero per-node heap allocations, and queried iteratively using a fixed
/// stack with zero per-query heap allocations.
pub struct AabbTree {
    nodes: Vec<BvhNode>,
    entries: Vec<AabbEntry>,
}

impl AabbTree {
    /// Build a static BVH over `entries`.
    pub fn build(mut entries: Vec<AabbEntry>) -> Self {
        if entries.is_empty() {
            return Self {
                nodes: Vec::new(),
                entries,
            };
        }
        assert!(
            entries.len() <= u32::MAX as usize,
            "AabbTree supports at most u32::MAX entries"
        );
        let estimated_nodes = entries
            .len()
            .div_euclid(LEAF_SIZE)
            .saturating_mul(2)
            .saturating_add(2);
        let mut nodes = Vec::with_capacity(estimated_nodes);
        let len = entries.len();
        build_node(&mut nodes, &mut entries, 0, len);
        Self { nodes, entries }
    }

    /// Returns `true` when the tree contains no entries.
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    /// Structural heap allocation of this BVH in bytes.
    #[inline]
    pub fn heap_bytes(&self) -> usize {
        self.nodes.capacity() * std::mem::size_of::<BvhNode>()
            + self.entries.capacity() * std::mem::size_of::<AabbEntry>()
    }

    /// Visit the `index` of every entry whose bounding box intersects `rect`.
    pub fn query(&self, rect: Rect, mut visit: impl FnMut(u32)) {
        let _ = self.query_while(rect, |idx| {
            visit(idx);
            ControlFlow::Continue(())
        });
    }

    /// Visit intersecting entry indices with early termination on `ControlFlow::Break(())`.
    pub fn query_while(
        &self,
        rect: Rect,
        visit: impl FnMut(u32) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        let mut counter = NoCounter;
        self.query_while_counted(rect, &mut counter, visit)
    }

    fn query_while_counted<C: VisitCounter>(
        &self,
        rect: Rect,
        counter: &mut C,
        mut visit: impl FnMut(u32) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        if self.nodes.is_empty() || !self.nodes[0].bbox.intersects(rect) {
            return ControlFlow::Continue(());
        }
        // Median splitting guarantees depth <= ceil(log2(u32::MAX / LEAF_SIZE)) + 1 <= 29,
        // so stack size never exceeds 31 < 64 even for degenerate coincident bboxes.
        let mut stack = [0usize; 64];
        let mut sp = 1usize;

        while sp > 0 {
            sp -= 1;
            let node_idx = stack[sp];
            let node = self.nodes[node_idx];
            if node.count != 0 {
                let start = node.first as usize;
                let count = node.count as usize;
                counter.record_leaf(count);
                for entry in &self.entries[start..start + count] {
                    if entry.bbox.intersects(rect) {
                        visit(entry.index)?;
                    }
                }
            } else {
                let left = node_idx.saturating_add(1);
                let right = node.first as usize;
                if self.nodes[right].bbox.intersects(rect) {
                    stack[sp] = right;
                    sp += 1;
                }
                if self.nodes[left].bbox.intersects(rect) {
                    stack[sp] = left;
                    sp += 1;
                }
            }
        }
        ControlFlow::Continue(())
    }
}

fn build_node(nodes: &mut Vec<BvhNode>, entries: &mut [AabbEntry], start: usize, end: usize) {
    let slice = &mut entries[start..end];
    let first_bb = slice[0].bbox;
    let mut min_x = first_bb.min.x.0;
    let mut min_y = first_bb.min.y.0;
    let mut max_x = first_bb.max.x.0;
    let mut max_y = first_bb.max.y.0;

    // Doubled centroids in i128 avoid truncation and i64 addition overflow.
    let first_cx = first_bb.min.x.0 as i128 + first_bb.max.x.0 as i128;
    let first_cy = first_bb.min.y.0 as i128 + first_bb.max.y.0 as i128;
    let mut c_min_x = first_cx;
    let mut c_max_x = first_cx;
    let mut c_min_y = first_cy;
    let mut c_max_y = first_cy;

    for e in &slice[1..] {
        let bb = e.bbox;
        min_x = min_x.min(bb.min.x.0);
        min_y = min_y.min(bb.min.y.0);
        max_x = max_x.max(bb.max.x.0);
        max_y = max_y.max(bb.max.y.0);

        let cx = bb.min.x.0 as i128 + bb.max.x.0 as i128;
        let cy = bb.min.y.0 as i128 + bb.max.y.0 as i128;
        c_min_x = c_min_x.min(cx);
        c_max_x = c_max_x.max(cx);
        c_min_y = c_min_y.min(cy);
        c_max_y = c_max_y.max(cy);
    }

    let bbox = Rect {
        min: Point::nm(min_x, min_y),
        max: Point::nm(max_x, max_y),
    };
    let len = end - start;
    if len <= LEAF_SIZE {
        nodes.push(BvhNode {
            bbox,
            first: start as u32,
            count: len as u32,
        });
        return;
    }

    let split_x = (c_max_x - c_min_x) >= (c_max_y - c_min_y);
    let mid_offset = len / 2;
    if split_x {
        slice.select_nth_unstable_by_key(mid_offset, |e| {
            e.bbox.min.x.0 as i128 + e.bbox.max.x.0 as i128
        });
    } else {
        slice.select_nth_unstable_by_key(mid_offset, |e| {
            e.bbox.min.y.0 as i128 + e.bbox.max.y.0 as i128
        });
    }

    let node_idx = nodes.len();
    nodes.push(BvhNode {
        bbox,
        first: 0,
        count: 0,
    });

    let mid = start + mid_offset;
    build_node(nodes, entries, start, mid);
    let right_idx = nodes.len() as u32;
    nodes[node_idx].first = right_idx;
    build_node(nodes, entries, mid, end);
}

/// Spatially indexed wrapper around a [`Polygon`] for fast point-in-polygon and
/// local edge queries.
///
/// Builds an [`AabbTree`] over polygon edges when `poly.vertices.len() >= 64`
/// and falls back to linear scans for smaller polygons. Use [`IndexedPolygon::unindexed`]
/// for a zero-allocation view over a polygon without building a BVH.
pub struct IndexedPolygon<'a> {
    poly: &'a Polygon,
    bbox: Option<Rect>,
    edge_tree: Option<AabbTree>,
}

impl<'a> IndexedPolygon<'a> {
    /// Wrap `poly`, building an edge [`AabbTree`] when `poly.vertices.len() >= 64`.
    pub fn new(poly: &'a Polygon) -> Self {
        let bbox = poly.bbox();
        let n = poly.vertices.len();
        let edge_tree = if n >= POLY_INDEX_THRESHOLD {
            let mut entries = Vec::with_capacity(n);
            for i in 0..n {
                let next = if i + 1 == n { 0 } else { i + 1 };
                entries.push(AabbEntry {
                    bbox: Rect::new(poly.vertices[i], poly.vertices[next]),
                    index: i as u32,
                });
            }
            Some(AabbTree::build(entries))
        } else {
            None
        };
        Self {
            poly,
            bbox,
            edge_tree,
        }
    }

    /// Zero-allocation view around `poly` with no edge BVH.
    #[inline]
    pub fn unindexed(poly: &'a Polygon) -> Self {
        Self {
            poly,
            bbox: poly.bbox(),
            edge_tree: None,
        }
    }

    /// Cached axis-aligned bounding box of the underlying polygon.
    #[inline]
    pub fn bbox(&self) -> Option<Rect> {
        self.bbox
    }

    /// Returns `true` if this polygon is backed by an edge [`AabbTree`].
    #[inline]
    pub fn is_indexed(&self) -> bool {
        self.edge_tree.is_some()
    }

    /// Borrow the underlying [`Polygon`].
    #[inline]
    pub fn polygon(&self) -> &'a Polygon {
        self.poly
    }

    /// Structural heap allocation of this polygon's optional edge BVH in bytes.
    #[inline]
    pub fn heap_bytes(&self) -> usize {
        self.edge_tree.as_ref().map_or(0, AabbTree::heap_bytes)
    }

    /// Return the `idx`-th directed perimeter edge `(vertices[idx], vertices[(idx + 1) % n])`.
    #[inline]
    pub fn edge(&self, idx: usize) -> Segment {
        let verts = &self.poly.vertices;
        let next = if idx + 1 == verts.len() { 0 } else { idx + 1 };
        Segment::new(verts[idx], verts[next])
    }

    /// Exact point-in-polygon test (including boundary and keyhole seams),
    /// 100% mathematically equivalent to [`Polygon::contains_point`].
    pub fn contains_point(&self, p: Point) -> bool {
        let mut counter = NoCounter;
        self.contains_point_counted_inner(p, &mut counter)
    }

    /// Exact strict interior point-in-polygon test (excluding boundary edges),
    /// 100% mathematically equivalent to [`Polygon::contains_point_strictly`].
    pub fn contains_point_strictly(&self, p: Point) -> bool {
        let mut counter = NoCounter;
        let (inside, on_boundary) = self.classify_point_counted_inner(p, &mut counter);
        !on_boundary && inside
    }

    fn contains_point_counted_inner<C: VisitCounter>(&self, p: Point, counter: &mut C) -> bool {
        let (inside, on_boundary) = self.classify_point_counted_inner(p, counter);
        on_boundary || inside
    }

    fn classify_point_counted_inner<C: VisitCounter>(
        &self,
        p: Point,
        counter: &mut C,
    ) -> (bool, bool) {
        if self.poly.vertices.len() < 3 {
            return (false, false);
        }
        let Some(poly_bbox) = self.bbox else {
            return (false, false);
        };
        if !poly_bbox.contains_point(p) {
            return (false, false);
        }

        let Some(tree) = &self.edge_tree else {
            counter.record_leaf(self.poly.vertices.len());
            let mut inside = false;
            for edge in self.poly.edges() {
                if ray_cast_edge_step(p, edge, &mut inside) {
                    return (false, true);
                }
            }
            return (inside, false);
        };

        let ray_rect = Rect {
            min: p,
            max: Point::new(poly_bbox.max.x, p.y),
        };
        let mut inside = false;
        let mut on_boundary = false;

        let _ = tree.query_while_counted(ray_rect, counter, |idx| {
            let edge = self.edge(idx as usize);
            if ray_cast_edge_step(p, edge, &mut inside) {
                on_boundary = true;
                ControlFlow::Break(())
            } else {
                ControlFlow::Continue(())
            }
        });

        (inside, on_boundary)
    }

    /// Visit perimeter edges whose bounding box intersects `rect`, stopping early on `Break`.
    pub fn query_edges_while(
        &self,
        rect: Rect,
        mut visit: impl FnMut(Segment) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        self.query_edge_indices_while(rect, |_, seg| visit(seg))
    }

    /// Visit `(edge_index, segment)` pairs whose bounding box intersects `rect`,
    /// stopping early on `Break`.
    ///
    /// Edge indices match [`Polygon::edges`] (`0..poly.vertices.len()`), enabling
    /// deterministic lowest-edge-index tie-breaking.
    pub fn query_edge_indices_while(
        &self,
        rect: Rect,
        visit: impl FnMut(usize, Segment) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        let mut counter = NoCounter;
        self.query_edge_indices_while_counted(rect, &mut counter, visit)
    }

    fn query_edge_indices_while_counted<C: VisitCounter>(
        &self,
        rect: Rect,
        counter: &mut C,
        mut visit: impl FnMut(usize, Segment) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        let Some(poly_bbox) = self.bbox else {
            return ControlFlow::Continue(());
        };
        if !poly_bbox.intersects(rect) {
            return ControlFlow::Continue(());
        }
        if let Some(tree) = &self.edge_tree {
            tree.query_while_counted(rect, counter, |idx| {
                let idx = idx as usize;
                visit(idx, self.edge(idx))
            })
        } else {
            counter.record_leaf(self.poly.vertices.len());
            for (idx, edge) in self.poly.edges().enumerate() {
                if edge.bbox().intersects(rect) {
                    visit(idx, edge)?;
                }
            }
            ControlFlow::Continue(())
        }
    }
}

/// Spatially indexed wrapper around a hole-aware [`FilledPolygon`] (`outer \ union(holes)`).
///
/// Indexes `outer` and each valid interior hole ring via [`IndexedPolygon`]. When `holes` is
/// empty (e.g., solid islands or legacy KiCad **Keyhole Seam** polygons), queries incur zero
/// additional overhead beyond [`IndexedPolygon`].
pub struct IndexedFilledPolygon<'a> {
    filled: &'a FilledPolygon,
    outer: IndexedPolygon<'a>,
    holes: Vec<IndexedPolygon<'a>>,
}

impl<'a> IndexedFilledPolygon<'a> {
    /// Wrap `filled`, building edge BVHs for `outer` and any valid hole ring with `>= 64` vertices.
    pub fn new(filled: &'a FilledPolygon) -> Self {
        let outer = IndexedPolygon::new(&filled.outer);
        let holes = filled
            .holes
            .iter()
            .filter(|h| h.is_valid())
            .map(IndexedPolygon::new)
            .collect();
        Self {
            filled,
            outer,
            holes,
        }
    }

    /// Zero-allocation view around `filled` with no edge BVHs (except the hole wrapper `Vec`
    /// when `holes` is non-empty).
    pub fn unindexed(filled: &'a FilledPolygon) -> Self {
        let outer = IndexedPolygon::unindexed(&filled.outer);
        let holes = filled
            .holes
            .iter()
            .filter(|h| h.is_valid())
            .map(IndexedPolygon::unindexed)
            .collect();
        Self {
            filled,
            outer,
            holes,
        }
    }

    /// Borrow the underlying [`FilledPolygon`].
    #[inline]
    pub fn filled_polygon(&self) -> &'a FilledPolygon {
        self.filled
    }

    /// Borrow the indexed outer ring.
    #[inline]
    pub fn outer(&self) -> &IndexedPolygon<'a> {
        &self.outer
    }

    /// Borrow the indexed interior hole rings.
    #[inline]
    pub fn holes(&self) -> &[IndexedPolygon<'a>] {
        &self.holes
    }

    /// Cached axis-aligned bounding box of the outer boundary ring.
    #[inline]
    pub fn bbox(&self) -> Option<Rect> {
        self.outer.bbox()
    }

    /// Total number of boundary edges across `outer` and all valid `holes`.
    #[inline]
    pub fn total_edge_count(&self) -> usize {
        self.outer.polygon().vertices.len()
            + self
                .holes
                .iter()
                .map(|h| h.polygon().vertices.len())
                .sum::<usize>()
    }

    /// Structural heap allocation of all edge BVHs in bytes.
    #[inline]
    pub fn heap_bytes(&self) -> usize {
        self.outer.heap_bytes()
            + self.holes.capacity() * std::mem::size_of::<IndexedPolygon<'a>>()
            + self
                .holes
                .iter()
                .map(IndexedPolygon::heap_bytes)
                .sum::<usize>()
    }

    /// Exact point containment test for `outer \ union(holes)` (including outer and hole
    /// boundaries, excluding strict hole interiors).
    pub fn contains_point(&self, p: Point) -> bool {
        if !self.outer.contains_point(p) {
            return false;
        }
        for hole in &self.holes {
            if hole.bbox().is_some_and(|bb| bb.contains_point(p)) && hole.contains_point_strictly(p)
            {
                return false;
            }
        }
        true
    }

    /// Visit all boundary edges (both `outer` and `holes`) whose bounding box intersects `rect`,
    /// stopping early on `Break`.
    pub fn query_all_edges_while(
        &self,
        rect: Rect,
        mut visit: impl FnMut(Segment) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        self.query_all_ring_edges_while(rect, |_, _, seg| visit(seg))
    }

    /// Visit `(ring_index, edge_index, segment)` across `outer` (`ring_index == 0`) and
    /// `holes[i]` (`ring_index == i + 1`) whose bounding box intersects `rect`.
    pub fn query_all_ring_edges_while(
        &self,
        rect: Rect,
        mut visit: impl FnMut(usize, usize, Segment) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        self.outer
            .query_edge_indices_while(rect, |idx, seg| visit(0, idx, seg))?;
        for (hi, hole) in self.holes.iter().enumerate() {
            hole.query_edge_indices_while(rect, |idx, seg| visit(hi + 1, idx, seg))?;
        }
        ControlFlow::Continue(())
    }
}

/// Evaluate one polygon edge for exact `+X` ray-casting and collinear boundary membership.
/// Returns `true` when `p` lies on `edge` (exact boundary match).
#[inline]
fn ray_cast_edge_step(p: Point, edge: Segment, inside: &mut bool) -> bool {
    let a = edge.start;
    let b = edge.end;
    let px = p.x.0 as i128;
    let py = p.y.0 as i128;
    let ax = a.x.0 as i128;
    let ay = a.y.0 as i128;
    let bx = b.x.0 as i128;
    let by = b.y.0 as i128;

    // Boundary check: collinear and within edge bounding box.
    if orient2d(a, b, p) == 0
        && px >= ax.min(bx)
        && px <= ax.max(bx)
        && py >= ay.min(by)
        && py <= ay.max(by)
    {
        return true;
    }

    // Ray cast to +X.
    let straddles = (ay > py) != (by > py);
    if straddles {
        let dy = by - ay;
        let lhs = (px - ax) * dy;
        let rhs = (py - ay) * (bx - ax);
        // `straddles` guarantees `dy != 0`, and the boundary check above guarantees `lhs != rhs`.
        let crosses_right = if dy.is_positive() {
            lhs.cmp(&rhs).is_lt()
        } else {
            lhs.cmp(&rhs).is_gt()
        };
        if crosses_right {
            *inside = !*inside;
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use super::*;
    use crate::units::Nm;

    struct EntryCounter(usize);

    impl VisitCounter for EntryCounter {
        fn record_leaf(&mut self, entry_count: usize) {
            self.0 += entry_count;
        }
    }

    fn make_circle_polygon(center: Point, radius_mm: f64, vertex_count: usize) -> Polygon {
        let r_nm = radius_mm * 1_000_000.0;
        let verts = (0..vertex_count)
            .map(|i| {
                let theta = TAU * (i as f64) / (vertex_count as f64);
                Point::nm(
                    center.x.0 + (r_nm * theta.cos()).round() as i64,
                    center.y.0 + (r_nm * theta.sin()).round() as i64,
                )
            })
            .collect();
        Polygon::new(verts)
    }

    #[test]
    fn aabb_tree_matches_brute_force_and_supports_early_exit() {
        let empty = AabbTree::build(Vec::new());
        assert!(empty.is_empty());
        let mut hits = Vec::new();
        empty.query(Rect::from_mm(0.0, 0.0, 10.0, 10.0), |i| hits.push(i));
        assert!(hits.is_empty());

        let coincident: Vec<AabbEntry> = (0..100)
            .map(|i| AabbEntry {
                bbox: Rect::from_mm(5.0, 5.0, 6.0, 6.0),
                index: i,
            })
            .collect();
        let co_tree = AabbTree::build(coincident);
        assert!(!co_tree.is_empty());
        let mut co_hits = Vec::new();
        co_tree.query(Rect::from_mm(5.5, 5.5, 5.6, 5.6), |i| co_hits.push(i));
        co_hits.sort_unstable();
        assert_eq!(co_hits, (0..100).collect::<Vec<u32>>());

        let mut visited = 0usize;
        let flow = co_tree.query_while(Rect::from_mm(5.5, 5.5, 5.6, 5.6), |_| {
            visited += 1;
            ControlFlow::Break(())
        });
        assert!(flow.is_break());
        assert_eq!(visited, 1);
    }

    #[test]
    fn aabb_tree_prunes_below_five_percent_on_two_thousand_grid_rects() {
        const COLS: usize = 50;
        const ROWS: usize = 40;
        const TOTAL: usize = COLS * ROWS;
        assert_eq!(TOTAL, 2_000);

        let mut entries = Vec::with_capacity(TOTAL);
        let mut idx = 0u32;
        for row in 0..ROWS {
            for col in 0..COLS {
                let x = col as f64 * 2.0;
                let y = row as f64 * 2.0;
                entries.push(AabbEntry {
                    bbox: Rect::from_mm(x, y, x + 1.0, y + 1.0),
                    index: idx,
                });
                idx += 1;
            }
        }
        let tree = AabbTree::build(entries.clone());

        let mut total_visited = 0usize;
        let mut query_count = 0usize;
        for row in (0..ROWS).step_by(2) {
            for col in (0..COLS).step_by(2) {
                let qx = col as f64 * 2.0 + 0.25;
                let qy = row as f64 * 2.0 + 0.25;
                let q = Rect::from_mm(qx, qy, qx + 1.5, qy + 1.5);

                let mut counter = EntryCounter(0);
                let mut got = Vec::new();
                let _ = tree.query_while_counted(q, &mut counter, |i| {
                    got.push(i);
                    ControlFlow::Continue(())
                });
                got.sort_unstable();

                let expected: Vec<u32> = entries
                    .iter()
                    .filter(|e| e.bbox.intersects(q))
                    .map(|e| e.index)
                    .collect();
                assert_eq!(got, expected, "BVH query diverged from brute-force scan");

                total_visited += counter.0;
                query_count += 1;
            }
        }

        let avg_visited = total_visited as f64 / query_count as f64;
        assert!(
            avg_visited <= 100.0 && avg_visited < (TOTAL as f64 * 0.05),
            "expected avg visited entries < 5% (<= 100) of {TOTAL}, got {avg_visited:.2}"
        );
    }

    #[test]
    fn aabb_tree_prunes_along_both_x_and_y_axes() {
        let vertical: Vec<AabbEntry> = (0..400)
            .map(|i| AabbEntry {
                bbox: Rect::from_mm(0.0, i as f64 * 2.0, 1.0, i as f64 * 2.0 + 1.0),
                index: i,
            })
            .collect();
        let v_tree = AabbTree::build(vertical);
        let mut v_counter = EntryCounter(0);
        let mut v_hits = Vec::new();
        let _ = v_tree.query_while_counted(
            Rect::from_mm(0.0, 200.0, 1.0, 201.0),
            &mut v_counter,
            |i| {
                v_hits.push(i);
                ControlFlow::Continue(())
            },
        );
        assert_eq!(v_hits, vec![100]);
        assert!(
            v_counter.0 <= 32,
            "vertical Y-axis split should inspect <= 32 entries, got {}",
            v_counter.0
        );

        let horizontal: Vec<AabbEntry> = (0..400)
            .map(|i| AabbEntry {
                bbox: Rect::from_mm(i as f64 * 2.0, 0.0, i as f64 * 2.0 + 1.0, 1.0),
                index: i,
            })
            .collect();
        let h_tree = AabbTree::build(horizontal);
        let mut h_counter = EntryCounter(0);
        let mut h_hits = Vec::new();
        let _ = h_tree.query_while_counted(
            Rect::from_mm(200.0, 0.0, 201.0, 1.0),
            &mut h_counter,
            |i| {
                h_hits.push(i);
                ControlFlow::Continue(())
            },
        );
        assert_eq!(h_hits, vec![100]);
        assert!(
            h_counter.0 <= 32,
            "horizontal X-axis split should inspect <= 32 entries, got {}",
            h_counter.0
        );
    }

    #[test]
    fn indexed_polygon_prunes_below_ten_percent_on_1024_vertex_polygon() {
        const VERTICES: usize = 1_024;
        let poly = make_circle_polygon(Point::mm(50.0, 50.0), 40.0, VERTICES);
        assert_eq!(poly.vertices.len(), VERTICES);
        let ipoly = IndexedPolygon::new(&poly);
        assert!(ipoly.is_indexed());
        assert_eq!(ipoly.polygon(), &poly);

        let unindexed = IndexedPolygon::unindexed(&poly);
        assert!(!unindexed.is_indexed());
        assert_eq!(unindexed.bbox(), ipoly.bbox());
        assert_eq!(unindexed.polygon(), &poly);

        let sample_points = [
            Point::mm(50.0, 50.0),
            Point::mm(30.0, 60.0),
            Point::mm(70.0, 35.0),
            Point::mm(20.0, 50.0),
            Point::mm(12.0, 50.0),
            Point::mm(50.0, 20.0),
            Point::mm(85.0, 75.0),
            Point::mm(15.0, 85.0),
        ];

        for &p in &sample_points {
            let mut counter = EntryCounter(0);
            let got = ipoly.contains_point_counted_inner(p, &mut counter);
            let expected = poly.contains_point(p);
            assert_eq!(
                got, expected,
                "IndexedPolygon::contains_point mismatch at {p:?}"
            );
            assert_eq!(unindexed.contains_point(p), expected);
            assert!(
                counter.0 <= 100 && counter.0 * 10 < VERTICES,
                "contains_point at {p:?} inspected {} edges (must be < 10% / <= 100 of {VERTICES})",
                counter.0
            );
        }

        for step in (0..VERTICES).step_by(64) {
            let v = poly.vertices[step];
            let q = Rect::from_center_size(v, Nm::from_mm(1.0), Nm::from_mm(1.0));
            let mut counter = EntryCounter(0);
            let mut got_edges = Vec::new();
            let _ = ipoly.query_edge_indices_while_counted(q, &mut counter, |idx, seg| {
                assert_eq!(seg, ipoly.edge(idx));
                got_edges.push((idx, seg));
                ControlFlow::Continue(())
            });
            got_edges.sort_unstable_by_key(|(idx, _)| *idx);

            let expected: Vec<(usize, Segment)> = poly
                .edges()
                .enumerate()
                .filter(|(_, e)| e.bbox().intersects(q))
                .collect();
            assert_eq!(got_edges, expected);
            assert!(
                counter.0 <= 100 && counter.0 * 10 < VERTICES,
                "query_edge_indices_while at vertex {step} inspected {} edges (must be < 10% / <= 100 of {VERTICES})",
                counter.0
            );
        }
    }

    #[test]
    fn indexed_polygon_matches_polygon_on_64_plus_vertex_keyhole_seam() {
        let outer = make_circle_polygon(Point::mm(50.0, 50.0), 40.0, 48);
        let mut inner = make_circle_polygon(Point::mm(50.0, 50.0), 15.0, 32);
        inner.vertices.reverse();

        let mut verts = Vec::with_capacity(outer.vertices.len() + inner.vertices.len() + 2);
        verts.extend_from_slice(&outer.vertices);
        verts.push(outer.vertices[0]);
        verts.extend_from_slice(&inner.vertices);
        verts.push(inner.vertices[0]);
        let keyhole_poly = Polygon::new(verts);
        assert!(keyhole_poly.vertices.len() >= POLY_INDEX_THRESHOLD);

        let ipoly = IndexedPolygon::new(&keyhole_poly);
        assert!(ipoly.is_indexed());

        let test_points = [
            (Point::mm(50.0, 50.0), false),
            (Point::mm(55.0, 52.0), false),
            (Point::mm(20.0, 50.0), true),
            (Point::mm(75.0, 50.0), true),
            (Point::mm(50.0, 75.0), true),
            (Point::mm(50.0, 25.0), true),
            (Point::mm(5.0, 50.0), false),
            (Point::mm(95.0, 50.0), false),
            (outer.vertices[0], true),
            (inner.vertices[0], true),
            (outer.vertices[12], true),
            (inner.vertices[8], true),
        ];

        for (pt, expected_inside) in test_points {
            assert_eq!(
                keyhole_poly.contains_point(pt),
                expected_inside,
                "reference Polygon::contains_point unexpected at {pt:?}"
            );
            assert_eq!(
                ipoly.contains_point(pt),
                expected_inside,
                "IndexedPolygon::contains_point diverged on keyhole seam polygon at {pt:?}"
            );
        }
    }

    #[test]
    fn indexed_polygon_threshold_fallback_degenerate_and_early_exit() {
        let empty = Polygon::new(vec![]);
        let i_empty = IndexedPolygon::new(&empty);
        assert!(i_empty.bbox().is_none());
        assert!(!i_empty.contains_point(Point::mm(0.0, 0.0)));

        let two_pts = Polygon::new(vec![Point::mm(0.0, 0.0), Point::mm(5.0, 0.0)]);
        let i_two = IndexedPolygon::new(&two_pts);
        assert!(!i_two.contains_point(Point::mm(2.0, 0.0)));

        let poly_63 = make_circle_polygon(Point::mm(10.0, 10.0), 5.0, 63);
        let ipoly_63 = IndexedPolygon::new(&poly_63);
        assert!(!ipoly_63.is_indexed());
        assert!(ipoly_63.contains_point(Point::mm(10.0, 10.0)));
        assert!(!ipoly_63.contains_point(Point::mm(20.0, 10.0)));

        let mut linear_edges = Vec::new();
        let _ = ipoly_63.query_edges_while(Rect::from_mm(14.5, 9.5, 15.5, 10.5), |seg| {
            linear_edges.push(seg);
            ControlFlow::Continue(())
        });
        assert!(!linear_edges.is_empty());

        let mut stopped = 0usize;
        let flow = ipoly_63.query_edges_while(Rect::from_mm(0.0, 0.0, 20.0, 20.0), |_| {
            stopped += 1;
            ControlFlow::Break(())
        });
        assert!(flow.is_break());
        assert_eq!(stopped, 1);

        let poly_64 = make_circle_polygon(Point::mm(10.0, 10.0), 5.0, 64);
        let ipoly_64 = IndexedPolygon::new(&poly_64);
        assert!(ipoly_64.is_indexed());
        assert!(ipoly_64.contains_point(Point::mm(10.0, 10.0)));
        assert!(!ipoly_64.contains_point(Point::mm(20.0, 10.0)));
    }

    #[test]
    fn ray_cast_edge_step_handles_upward_downward_and_collinear() {
        let up = Segment::new(Point::nm(0, 0), Point::nm(10, 10));
        let mut inside = false;
        assert!(ray_cast_edge_step(Point::nm(5, 5), up, &mut inside));
        inside = false;
        assert!(!ray_cast_edge_step(Point::nm(15, 15), up, &mut inside));
        assert!(!inside);
        inside = false;
        assert!(!ray_cast_edge_step(Point::nm(2, 5), up, &mut inside));
        assert!(inside);
        inside = false;
        assert!(!ray_cast_edge_step(Point::nm(8, 5), up, &mut inside));
        assert!(!inside);

        let down = Segment::new(Point::nm(10, 10), Point::nm(0, 0));
        inside = false;
        assert!(!ray_cast_edge_step(Point::nm(2, 5), down, &mut inside));
        assert!(inside);
        inside = false;
        assert!(!ray_cast_edge_step(Point::nm(8, 5), down, &mut inside));
        assert!(!inside);
    }

    #[test]
    fn indexed_polygon_accepts_three_vertex_triangle() {
        let tri = Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(10.0, 0.0),
            Point::mm(5.0, 10.0),
        ]);
        let itri = IndexedPolygon::new(&tri);
        assert!(itri.contains_point(Point::mm(5.0, 3.0)));
        assert!(!itri.contains_point(Point::mm(0.0, 9.0)));
    }

    #[test]
    fn aabb_tree_build_node_splits_longest_axis_and_sorts_centroids() {
        let count_visited = |tree: &AabbTree, q: Rect| -> usize {
            let mut c = EntryCounter(0);
            let _ = tree.query_while_counted(q, &mut c, |_| ControlFlow::Continue(()));
            c.0
        };

        // Case 1: Wide X strip (x in [100..227], y in [500..502]) with box 0 at y=[502, 503].
        // X centroid span (254mm) >> Y centroid span (6mm).
        // Kills: first_cy (+->*), cx (+->-), cy (+->*), split_x (LHS - -> /, RHS - -> +).
        let mut x_strip = Vec::with_capacity(128);
        x_strip.push(AabbEntry {
            bbox: Rect::from_mm(100.0, 502.0, 101.0, 503.0),
            index: 0,
        });
        for i in 1..128usize {
            let x = 100.0 + i as f64;
            let y = 500.0 + (i % 3) as f64;
            x_strip.push(AabbEntry {
                bbox: Rect::from_mm(x, y, x + 1.0, y + 1.0),
                index: i as u32,
            });
        }
        let tx = AabbTree::build(x_strip);
        assert!(
            count_visited(&tx, Rect::from_mm(225.2, 500.0, 225.8, 504.0)) <= 16,
            "X-strip BVH must split on X and visit <= 1 leaf"
        );

        // Case 2: Tall Y strip with box 0 driving the Y span (x in [0..40], y in [0..10] for 1..127,
        // box 0 at y=[200, 201]). True Y span (401mm) > X span (80mm).
        // Kills: first_cy (+->-).
        let mut y_first_outlier = Vec::with_capacity(128);
        y_first_outlier.push(AabbEntry {
            bbox: Rect::from_mm(0.0, 200.0, 1.0, 201.0),
            index: 0,
        });
        for i in 1..128usize {
            let x = (i % 40) as f64;
            let y = (i % 10) as f64;
            y_first_outlier.push(AabbEntry {
                bbox: Rect::from_mm(x, y, x + 1.0, y + 1.0),
                index: i as u32,
            });
        }
        let ty_first = AabbTree::build(y_first_outlier);
        assert!(
            count_visited(&ty_first, Rect::from_mm(0.0, 200.2, 41.0, 200.8)) <= 16,
            "Y-outlier box 0 must make root split on Y"
        );

        // Case 3: Tall Y strip of equal-height boxes spanning y in [-64..63], x in [0..2].
        // Symmetric around 0 so min.y * max.y interleaves negative and positive halves.
        // Kills: cy (+->-) and Y select_nth_unstable_by_key (+->*).
        let y_sym: Vec<AabbEntry> = (0..128usize)
            .map(|i| {
                let y = -64.0 + i as f64;
                let x = (i % 3) as f64;
                AabbEntry {
                    bbox: Rect::from_mm(x, y, x + 1.0, y + 1.0),
                    index: i as u32,
                }
            })
            .collect();
        let ty_sym = AabbTree::build(y_sym);
        assert!(
            count_visited(&ty_sym, Rect::from_mm(0.0, 62.2, 3.0, 62.8)) <= 16,
            "Symmetric Y-strip BVH must sort by centroid sum, not product"
        );

        // Case 4: Wide X strip of equal-width boxes spanning x in [-64..63], y in [0..2].
        // Symmetric around 0 so min.x * max.x interleaves negative and positive halves.
        // Kills: X select_nth_unstable_by_key (+->*).
        let x_sym: Vec<AabbEntry> = (0..128usize)
            .map(|i| {
                let x = -64.0 + i as f64;
                let y = (i % 3) as f64;
                AabbEntry {
                    bbox: Rect::from_mm(x, y, x + 1.0, y + 1.0),
                    index: i as u32,
                }
            })
            .collect();
        let tx_sym = AabbTree::build(x_sym);
        assert!(
            count_visited(&tx_sym, Rect::from_mm(62.2, 0.0, 62.8, 3.0)) <= 16,
            "Symmetric X-strip BVH must sort by centroid sum, not product"
        );
    }
}
