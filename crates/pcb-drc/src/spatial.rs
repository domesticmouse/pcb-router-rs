//! Internal spatial acceleration (`AabbTree`, `IndexedPolygon`) and `O(1)` net lookup (`NetIndex`)
//! for `pcb-drc`.

use std::collections::HashMap;
use std::ops::ControlFlow;

use pcb_core::geom::orient2d;
use pcb_core::{Board, LayerId, NetId, Nm, Point, Polygon, Rect, Segment};

/// Maximum entries stored in a single `AabbTree` leaf before median splitting.
const LEAF_SIZE: usize = 16;

/// Minimum edge count before `IndexedPolygon` builds an `AabbTree` over polygon edges.
const POLY_INDEX_THRESHOLD: usize = 64;

/// Fast `O(1)` lookup table for per-net rules and net-slot indices within `pcb-drc`.
///
/// Uses a dense 1-based fast path when `board.nets` is contiguous `1..=N`,
/// automatically falling back to a first-wins `HashMap<NetId, usize>` for
/// sparse, 0-based, out-of-order, or duplicate unvalidated `NetId`s.
pub(crate) struct NetIndex {
    slots: NetSlotMap,
    trace_widths: Vec<Nm>,
    clearances: Vec<Nm>,
    base_trace_width: Nm,
    base_clearance: Nm,
}

enum NetSlotMap {
    /// `board.nets[i].id == NetId((i + 1) as u32)` for all `i in 0..len`.
    DenseOneBased(usize),
    Sparse(HashMap<NetId, usize>),
}

impl NetIndex {
    pub(crate) fn new(board: &Board) -> Self {
        let base_trace_width = board.rules.trace_width;
        let base_clearance = board.rules.clearance;
        let n = board.nets.len();

        let is_dense = board
            .nets
            .iter()
            .enumerate()
            .all(|(i, net)| u32::try_from(i + 1).ok() == Some(net.id.0));

        let slots = if is_dense {
            NetSlotMap::DenseOneBased(n)
        } else {
            let mut map = HashMap::with_capacity(n);
            for (i, net) in board.nets.iter().enumerate() {
                // First-wins semantics matching `board.nets.iter().find(...)`.
                map.entry(net.id).or_insert(i);
            }
            NetSlotMap::Sparse(map)
        };

        let mut trace_widths = Vec::with_capacity(n);
        let mut clearances = Vec::with_capacity(n);
        for net in &board.nets {
            trace_widths.push(net.trace_width.unwrap_or(base_trace_width));
            clearances.push(
                net.clearance
                    .map_or(base_clearance, |c| base_clearance.max(c)),
            );
        }

        Self {
            slots,
            trace_widths,
            clearances,
            base_trace_width,
            base_clearance,
        }
    }

    #[inline]
    pub(crate) fn slot(&self, id: NetId) -> Option<usize> {
        match &self.slots {
            NetSlotMap::DenseOneBased(len) => {
                let idx = id.0.checked_sub(1)? as usize;
                (idx < *len).then_some(idx)
            }
            NetSlotMap::Sparse(map) => map.get(&id).copied(),
        }
    }

    #[inline]
    pub(crate) fn trace_width(&self, id: NetId) -> Nm {
        self.slot(id)
            .map_or(self.base_trace_width, |s| self.trace_widths[s])
    }

    #[inline]
    pub(crate) fn clearance(&self, id: Option<NetId>) -> Nm {
        id.and_then(|nid| self.slot(nid))
            .map_or(self.base_clearance, |s| self.clearances[s])
    }

    #[inline]
    pub(crate) fn effective_clearance(&self, a: Option<NetId>, b: Option<NetId>) -> Nm {
        self.clearance(a).max(self.clearance(b))
    }

    /// Excess clearance above `board.rules.clearance` (`0` for standard and unconnected items).
    #[inline]
    pub(crate) fn excess_clearance(&self, id: Option<NetId>) -> Nm {
        Nm((self.clearance(id).0 - self.base_clearance.0).max(0))
    }

    /// Effective minimum clearance for a filled zone on `net` with optional per-zone override.
    #[inline]
    pub(crate) fn zone_clearance(&self, net: NetId, zone_clearance: Option<Nm>) -> Nm {
        let base = self.clearance(Some(net));
        zone_clearance.map_or(base, |zc| base.max(zc))
    }

    /// Excess clearance above `board.rules.clearance` for a filled zone.
    #[inline]
    pub(crate) fn zone_excess_clearance(&self, net: NetId, zone_clearance: Option<Nm>) -> Nm {
        Nm((self.zone_clearance(net, zone_clearance).0 - self.base_clearance.0).max(0))
    }
}

/// Entry stored inside an [`AabbTree`].
#[derive(Copy, Clone, Debug)]
pub(crate) struct AabbEntry {
    pub(crate) bbox: Rect,
    pub(crate) index: u32,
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
pub(crate) struct AabbTree {
    nodes: Vec<BvhNode>,
    entries: Vec<AabbEntry>,
}

impl AabbTree {
    pub(crate) fn build(mut entries: Vec<AabbEntry>) -> Self {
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
        let estimated_nodes = (entries.len() / LEAF_SIZE).saturating_mul(2).max(1) + 1;
        let mut nodes = Vec::with_capacity(estimated_nodes);
        let len = entries.len();
        build_node(&mut nodes, &mut entries, 0, len);
        Self { nodes, entries }
    }

    #[cfg(test)]
    #[inline]
    pub(crate) fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    pub(crate) fn query(&self, rect: Rect, mut visit: impl FnMut(u32)) {
        let _ = self.query_while(rect, |idx| {
            visit(idx);
            ControlFlow::Continue(())
        });
    }

    pub(crate) fn query_while(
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
            if node.count > 0 {
                let start = node.first as usize;
                let count = node.count as usize;
                counter.record_leaf(count);
                for entry in &self.entries[start..start + count] {
                    if entry.bbox.intersects(rect) {
                        visit(entry.index)?;
                    }
                }
            } else {
                let left = node_idx + 1;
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
/// and falls back to linear scans for smaller polygons.
pub(crate) struct IndexedPolygon<'a> {
    poly: &'a Polygon,
    bbox: Option<Rect>,
    edge_tree: Option<AabbTree>,
}

impl<'a> IndexedPolygon<'a> {
    pub(crate) fn new(poly: &'a Polygon) -> Self {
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

    #[inline]
    pub(crate) fn bbox(&self) -> Option<Rect> {
        self.bbox
    }

    #[inline]
    pub(crate) fn is_indexed(&self) -> bool {
        self.edge_tree.is_some()
    }

    #[inline]
    fn edge(&self, idx: usize) -> Segment {
        let verts = &self.poly.vertices;
        let next = if idx + 1 == verts.len() { 0 } else { idx + 1 };
        Segment::new(verts[idx], verts[next])
    }

    /// Exact point-in-polygon test (including boundary and keyhole seams),
    /// 100% mathematically equivalent to [`Polygon::contains_point`].
    pub(crate) fn contains_point(&self, p: Point) -> bool {
        let mut counter = NoCounter;
        self.contains_point_counted_inner(p, &mut counter)
    }

    fn contains_point_counted_inner<C: VisitCounter>(&self, p: Point, counter: &mut C) -> bool {
        if self.poly.vertices.len() < 3 {
            return false;
        }
        let Some(poly_bbox) = self.bbox else {
            return false;
        };
        if !poly_bbox.contains_point(p) {
            return false;
        }

        let Some(tree) = &self.edge_tree else {
            counter.record_leaf(self.poly.vertices.len());
            return self.poly.contains_point(p);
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

        on_boundary || inside
    }

    #[allow(dead_code)]
    pub(crate) fn query_edges(&self, rect: Rect, mut visit: impl FnMut(Segment)) {
        let _ = self.query_edges_while(rect, |seg| {
            visit(seg);
            ControlFlow::Continue(())
        });
    }

    pub(crate) fn query_edges_while(
        &self,
        rect: Rect,
        visit: impl FnMut(Segment) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        let mut counter = NoCounter;
        self.query_edges_while_counted(rect, &mut counter, visit)
    }

    fn query_edges_while_counted<C: VisitCounter>(
        &self,
        rect: Rect,
        counter: &mut C,
        mut visit: impl FnMut(Segment) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        let Some(poly_bbox) = self.bbox else {
            return ControlFlow::Continue(());
        };
        if !poly_bbox.intersects(rect) {
            return ControlFlow::Continue(());
        }
        if let Some(tree) = &self.edge_tree {
            tree.query_while_counted(rect, counter, |idx| visit(self.edge(idx as usize)))
        } else {
            counter.record_leaf(self.poly.vertices.len());
            for edge in self.poly.edges() {
                if edge.bbox().intersects(rect) {
                    visit(edge)?;
                }
            }
            ControlFlow::Continue(())
        }
    }
}

/// Pre-indexed valid filled-zone polygon island shared across DRC phases and connectivity.
pub(crate) struct IndexedZonePoly<'a> {
    pub(crate) zone_idx: usize,
    pub(crate) poly_idx: usize,
    pub(crate) net: NetId,
    pub(crate) layer: LayerId,
    pub(crate) layer_slot: u16,
    pub(crate) clearance: Option<Nm>,
    pub(crate) poly: &'a Polygon,
    pub(crate) indexed: IndexedPolygon<'a>,
    pub(crate) bbox: Rect,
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
        let crosses_right = if dy > 0 { lhs < rhs } else { lhs > rhs };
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
    use pcb_core::Net;

    struct EntryCounter(usize);

    impl VisitCounter for EntryCounter {
        fn record_leaf(&mut self, entry_count: usize) {
            self.0 += entry_count;
        }
    }

    #[test]
    fn net_index_dense_sparse_out_of_order_duplicates_and_overrides() {
        // Dense 1-based board with HV override and neckdown override
        let mut b = Board::builder("dense", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let n1 = b.add_net("SIG");
        let n2 = b.add_net("HV");
        let n3 = b.add_net("NECK");
        let mut board = b.build();
        board.nets[1].clearance = Some(Nm::from_um(500));
        board.nets[1].trace_width = Some(Nm::from_um(400));
        board.nets[2].clearance = Some(Nm::from_um(100)); // < global 200um
        board.nets[2].trace_width = Some(Nm::from_um(150));

        let idx = NetIndex::new(&board);
        assert!(matches!(idx.slots, NetSlotMap::DenseOneBased(3)));
        assert_eq!(idx.slot(n1), Some(0));
        assert_eq!(idx.slot(n2), Some(1));
        assert_eq!(idx.slot(n3), Some(2));
        assert_eq!(idx.slot(NetId(0)), None);
        assert_eq!(idx.slot(NetId(4)), None);

        assert_eq!(idx.trace_width(n1), board.rules.trace_width);
        assert_eq!(idx.trace_width(n2), Nm::from_um(400));
        assert_eq!(idx.trace_width(n3), Nm::from_um(150));
        assert_eq!(idx.trace_width(NetId(99)), board.rules.trace_width);

        assert_eq!(idx.clearance(None), board.rules.clearance);
        assert_eq!(idx.clearance(Some(n1)), board.rules.clearance);
        assert_eq!(idx.clearance(Some(n2)), Nm::from_um(500));
        assert_eq!(idx.clearance(Some(n3)), board.rules.clearance);
        assert_eq!(idx.clearance(Some(NetId(99))), board.rules.clearance);

        assert_eq!(idx.excess_clearance(None), Nm::ZERO);
        assert_eq!(idx.excess_clearance(Some(n1)), Nm::ZERO);
        assert_eq!(idx.excess_clearance(Some(n2)), Nm::from_um(300));
        assert_eq!(idx.excess_clearance(Some(n3)), Nm::ZERO);

        assert_eq!(
            idx.effective_clearance(Some(n1), Some(n2)),
            Nm::from_um(500)
        );
        assert_eq!(
            idx.effective_clearance(Some(n3), None),
            board.rules.clearance
        );

        // Sparse + 0-based + duplicate first-wins board
        let mut sparse_board =
            Board::builder("sparse", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).build();
        let mut dup_first = Net::new(NetId(10), "FIRST");
        dup_first.clearance = Some(Nm::from_um(600));
        let mut dup_second = Net::new(NetId(10), "SECOND");
        dup_second.clearance = Some(Nm::from_um(900));
        sparse_board.nets = vec![Net::new(NetId(0), "ZERO"), dup_first, dup_second];

        let s_idx = NetIndex::new(&sparse_board);
        assert!(matches!(s_idx.slots, NetSlotMap::Sparse(_)));
        assert_eq!(s_idx.slot(NetId(0)), Some(0));
        assert_eq!(s_idx.slot(NetId(10)), Some(1)); // first-wins
        assert_eq!(s_idx.clearance(Some(NetId(10))), Nm::from_um(600));
        assert_eq!(s_idx.slot(NetId(1)), None);
    }

    #[test]
    fn aabb_tree_matches_brute_force_and_supports_early_exit() {
        // Empty tree
        let empty = AabbTree::build(Vec::new());
        assert!(empty.is_empty());
        let mut hits = Vec::new();
        empty.query(Rect::from_mm(0.0, 0.0, 10.0, 10.0), |i| hits.push(i));
        assert!(hits.is_empty());

        // Degenerate coincident boxes (> LEAF_SIZE) must still split cleanly without stack overflow
        let coincident: Vec<AabbEntry> = (0..100)
            .map(|i| AabbEntry {
                bbox: Rect::from_mm(5.0, 5.0, 6.0, 6.0),
                index: i,
            })
            .collect();
        let co_tree = AabbTree::build(coincident);
        let mut co_hits = Vec::new();
        co_tree.query(Rect::from_mm(5.5, 5.5, 5.6, 5.6), |i| co_hits.push(i));
        co_hits.sort_unstable();
        assert_eq!(co_hits, (0..100).collect::<Vec<u32>>());

        // Early exit stops immediately after first match
        let mut visited = 0usize;
        let flow = co_tree.query_while(Rect::from_mm(5.5, 5.5, 5.6, 5.6), |_| {
            visited += 1;
            ControlFlow::Break(())
        });
        assert!(flow.is_break());
        assert_eq!(visited, 1);
    }

    /// Deterministic spatial-pruning work-counter test (#25):
    /// 2,000 spatially distributed rects (50x40 grid) queried with local trace/pad bboxes
    /// must average < 5% of N (<= 100 leaf entries inspected per query).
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
                // Local pad/trace bbox spanning ~1.5 mm x 1.5 mm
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

    /// Deterministic spatial-pruning work-counter test (#25):
    /// 1,024-vertex closed polygon asserts both `contains_point` (+X ray-strip)
    /// and local `query_edges` visit < 10% of edges (<= 100 edge entries).
    #[test]
    fn indexed_polygon_prunes_below_ten_percent_on_1024_vertex_polygon() {
        const VERTICES: usize = 1_024;
        let poly = make_circle_polygon(Point::mm(50.0, 50.0), 40.0, VERTICES);
        assert_eq!(poly.vertices.len(), VERTICES);
        let ipoly = IndexedPolygon::new(&poly);
        assert!(ipoly.edge_tree.is_some());

        // Test points: interior, near-boundary interior, exterior-left (ray passes across), exterior-right.
        let sample_points = [
            Point::mm(50.0, 50.0),
            Point::mm(30.0, 60.0),
            Point::mm(70.0, 35.0),
            Point::mm(20.0, 50.0),
            Point::mm(12.0, 50.0),
            Point::mm(50.0, 20.0),
            Point::mm(85.0, 75.0), // inside bbox, outside circle
            Point::mm(15.0, 85.0), // inside bbox, outside circle (ray crosses circle)
        ];

        for &p in &sample_points {
            let mut counter = EntryCounter(0);
            let got = ipoly.contains_point_counted_inner(p, &mut counter);
            let expected = poly.contains_point(p);
            assert_eq!(
                got, expected,
                "IndexedPolygon::contains_point mismatch at {p:?}"
            );
            assert!(
                counter.0 <= 100 && counter.0 * 10 < VERTICES,
                "contains_point at {p:?} inspected {} edges (must be < 10% / <= 100 of {VERTICES})",
                counter.0
            );
        }

        // Local edge queries around boundary points
        for step in (0..VERTICES).step_by(64) {
            let v = poly.vertices[step];
            let q = Rect::from_center_size(v, Nm::from_mm(1.0), Nm::from_mm(1.0));
            let mut counter = EntryCounter(0);
            let mut got_edges = Vec::new();
            let _ = ipoly.query_edges_while_counted(q, &mut counter, |seg| {
                got_edges.push(seg);
                ControlFlow::Continue(())
            });

            let expected_count = poly.edges().filter(|e| e.bbox().intersects(q)).count();
            assert_eq!(got_edges.len(), expected_count);
            assert!(
                counter.0 <= 100 && counter.0 * 10 < VERTICES,
                "query_edges at vertex {step} inspected {} edges (must be < 10% / <= 100 of {VERTICES})",
                counter.0
            );
        }
    }

    #[test]
    fn indexed_polygon_matches_polygon_on_64_plus_vertex_keyhole_seam() {
        // Build a >= 64-vertex perforated copper island (outer ring + keyhole seam + inner cutout).
        let outer = make_circle_polygon(Point::mm(50.0, 50.0), 40.0, 48);
        let mut inner = make_circle_polygon(Point::mm(50.0, 50.0), 15.0, 32);
        inner.vertices.reverse(); // opposite winding for interior void

        let mut verts = Vec::with_capacity(outer.vertices.len() + inner.vertices.len() + 2);
        verts.extend_from_slice(&outer.vertices);
        // Keyhole seam from outer[0] (90, 50) -> inner[0] (65, 50), around inner, and back inner[0] -> outer[0].
        verts.push(outer.vertices[0]);
        verts.extend_from_slice(&inner.vertices);
        verts.push(inner.vertices[0]);
        let keyhole_poly = Polygon::new(verts);
        assert!(keyhole_poly.vertices.len() >= POLY_INDEX_THRESHOLD);

        let ipoly = IndexedPolygon::new(&keyhole_poly);
        assert!(ipoly.edge_tree.is_some());

        // Points covering solid copper, interior void, exterior, outer boundary, hole boundary,
        // directly ON the keyhole seam (y=50, x=75), and strictly LEFT of the keyhole seam (y=50, x=20).
        let test_points = [
            (Point::mm(50.0, 50.0), false), // center of interior void
            (Point::mm(55.0, 52.0), false), // inside interior void
            (Point::mm(20.0, 50.0), true), // solid copper left of hole; +X ray crosses hole & keyhole seam
            (Point::mm(75.0, 50.0), true), // directly ON the keyhole seam (solid copper!)
            (Point::mm(50.0, 75.0), true), // solid copper above hole
            (Point::mm(50.0, 25.0), true), // solid copper below hole
            (Point::mm(5.0, 50.0), false), // outside left (y=50, ray crosses everything + seam)
            (Point::mm(95.0, 50.0), false), // outside right
            (outer.vertices[0], true),     // outer seam vertex
            (inner.vertices[0], true),     // inner seam vertex
            (outer.vertices[12], true),    // outer vertex
            (inner.vertices[8], true),     // inner vertex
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
    fn aabb_tree_prunes_along_both_x_and_y_axes() {
        // 1x400 tall vertical column forces Y-axis median splitting.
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

        // 400x1 wide horizontal row forces X-axis median splitting.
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
    fn indexed_polygon_threshold_fallback_degenerate_and_early_exit() {
        // Degenerate polygons (< 3 vertices) return false for contains_point.
        let empty = Polygon::new(vec![]);
        let i_empty = IndexedPolygon::new(&empty);
        assert!(i_empty.bbox().is_none());
        assert!(!i_empty.contains_point(Point::mm(0.0, 0.0)));

        let two_pts = Polygon::new(vec![Point::mm(0.0, 0.0), Point::mm(5.0, 0.0)]);
        let i_two = IndexedPolygon::new(&two_pts);
        assert!(!i_two.contains_point(Point::mm(2.0, 0.0)));

        // Threshold boundary: 63 vertices uses linear fallback; 64 vertices builds AabbTree.
        let poly_63 = make_circle_polygon(Point::mm(10.0, 10.0), 5.0, 63);
        let ipoly_63 = IndexedPolygon::new(&poly_63);
        assert!(ipoly_63.edge_tree.is_none());
        assert!(ipoly_63.contains_point(Point::mm(10.0, 10.0)));
        assert!(!ipoly_63.contains_point(Point::mm(20.0, 10.0)));

        let mut linear_edges = Vec::new();
        ipoly_63.query_edges(Rect::from_mm(14.5, 9.5, 15.5, 10.5), |seg| {
            linear_edges.push(seg)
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
        assert!(ipoly_64.edge_tree.is_some());
        assert!(!ipoly_63.is_indexed());
        assert!(ipoly_64.is_indexed());
        assert!(ipoly_64.contains_point(Point::mm(10.0, 10.0)));
        assert!(!ipoly_64.contains_point(Point::mm(20.0, 10.0)));
    }

    #[test]
    fn net_index_zone_excess_clearance_and_ray_cast_edge_step() {
        let mut b = Board::builder("z_excess", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let n1 = b.add_net_with_rules("N1", None, Some(Nm::from_mm(0.3)));
        let board = b.build();
        let idx = NetIndex::new(&board);
        // zone_excess_clearance = max(net_clearance, zone_override) - default board clearance (0.2 mm)
        assert_eq!(
            idx.zone_excess_clearance(n1, Some(Nm::from_mm(0.5))),
            Nm::from_mm(0.3)
        );
        assert_eq!(
            idx.zone_excess_clearance(n1, Some(Nm::from_mm(0.15))),
            Nm::from_mm(0.1)
        );
        assert_eq!(idx.zone_excess_clearance(n1, None), Nm::from_mm(0.1));

        // ray_cast_edge_step: upward edge, downward edge, collinear boundary, collinear outside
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
}
