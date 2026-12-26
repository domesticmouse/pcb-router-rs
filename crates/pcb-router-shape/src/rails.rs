//! Sparse per-layer obstacle-derived escape rails for Hybrid C2 A\* (ADR-0015 / #169).
//!
//! Each copper layer maintains sorted, deduplicated X and Y coordinates derived from:
//! - Board outline inner routing margins (`edge_clearance + trace_width / 2`)
//! - Same-layer **Keepout** inflated clearance boundaries
//! - Interior cutout inflated clearance boundaries
//! - Same-layer pad centers (for exact alignment with pin rows and corridors)
//!
//! During A\* expansion, querying the nearest next/previous rail along X or Y lets
//! traces align with pad rows, keepout walls, and cutout corridors without a dense grid.

use std::mem::size_of;

use pcb_core::{Board, LayerId, Point};

/// Minimum separation (`50 µm`) when coalescing obstacle boundary rails (pad centers are
/// always kept exact so targets can be reached cleanly).
const CORRIDOR_RAIL_MERGE_NM: i64 = 50_000;

/// Sorted, deduplicated per-layer X and Y escape rails.
#[derive(Clone, Debug)]
pub struct LayerRails {
    /// Coarse corridor rails derived from board margins, keepouts, and cutouts (few per board).
    pub corridor_x: Vec<i64>,
    /// Coarse corridor rails derived from board margins, keepouts, and cutouts (few per board).
    pub corridor_y: Vec<i64>,
    /// Exact pad-center X coordinates on this layer.
    pub pad_x: Vec<i64>,
    /// Exact pad-center Y coordinates on this layer.
    pub pad_y: Vec<i64>,
}

impl LayerRails {
    /// Next coordinate strictly greater than `v` in `sorted`, if any.
    #[inline]
    pub fn next_after(sorted: &[i64], v: i64) -> Option<i64> {
        let idx = sorted.partition_point(|&x| x <= v);
        sorted.get(idx).copied()
    }

    /// Previous coordinate strictly less than `v` in `sorted`, if any.
    #[inline]
    pub fn prev_before(sorted: &[i64], v: i64) -> Option<i64> {
        let idx = sorted.partition_point(|&x| x < v);
        idx.checked_sub(1).and_then(|i| sorted.get(i).copied())
    }

    /// Next corridor rail strictly greater than `x`.
    #[inline]
    pub fn next_corridor_x(&self, x: i64) -> Option<i64> {
        Self::next_after(&self.corridor_x, x)
    }

    /// Previous corridor rail strictly less than `x`.
    #[inline]
    pub fn prev_corridor_x(&self, x: i64) -> Option<i64> {
        Self::prev_before(&self.corridor_x, x)
    }

    /// Next corridor rail strictly greater than `y`.
    #[inline]
    pub fn next_corridor_y(&self, y: i64) -> Option<i64> {
        Self::next_after(&self.corridor_y, y)
    }

    /// Previous corridor rail strictly less than `y`.
    #[inline]
    pub fn prev_corridor_y(&self, y: i64) -> Option<i64> {
        Self::prev_before(&self.corridor_y, y)
    }

    /// Next pad-center X rail strictly greater than `x`.
    #[inline]
    pub fn next_pad_x(&self, x: i64) -> Option<i64> {
        Self::next_after(&self.pad_x, x)
    }

    /// Previous pad-center X rail strictly less than `x`.
    #[inline]
    pub fn prev_pad_x(&self, x: i64) -> Option<i64> {
        Self::prev_before(&self.pad_x, x)
    }

    /// Next pad-center Y rail strictly greater than `y`.
    #[inline]
    pub fn next_pad_y(&self, y: i64) -> Option<i64> {
        Self::next_after(&self.pad_y, y)
    }

    /// Previous pad-center Y rail strictly less than `y`.
    #[inline]
    pub fn prev_pad_y(&self, y: i64) -> Option<i64> {
        Self::prev_before(&self.pad_y, y)
    }

    /// Allocated heap bytes owned by this layer's rail vectors.
    pub fn heap_bytes(&self) -> usize {
        (self.corridor_x.capacity()
            + self.corridor_y.capacity()
            + self.pad_x.capacity()
            + self.pad_y.capacity())
            * size_of::<i64>()
    }
}

/// Per-layer sparse obstacle-derived escape rails for a [`Board`].
#[derive(Clone, Debug)]
pub struct EscapeRails {
    layers: Vec<LayerRails>,
}

impl EscapeRails {
    /// Build per-layer escape rails from `board`'s outline, cutouts, keepouts, and pads.
    pub fn build(board: &Board) -> Self {
        let half_w = (board.rules.trace_width.0.max(0) + 1) / 2;
        let edge_margin = board
            .rules
            .edge_clearance
            .0
            .saturating_add(half_w)
            .saturating_add(2);
        let ko_margin = half_w.saturating_add(2);

        let mut layers = Vec::with_capacity(board.layers.len());
        for layer in &board.layers {
            layers.push(build_layer_rails(board, layer.id, edge_margin, ko_margin));
        }
        Self { layers }
    }

    /// Borrow the escape rails for stackup layer index `layer_idx`.
    #[inline]
    pub fn layer(&self, layer_idx: u8) -> &LayerRails {
        &self.layers[layer_idx as usize]
    }

    /// Allocated heap bytes owned by all layers' escape rails.
    pub fn heap_bytes(&self) -> usize {
        self.layers.capacity() * size_of::<LayerRails>()
            + self
                .layers
                .iter()
                .map(LayerRails::heap_bytes)
                .sum::<usize>()
    }
}

fn build_layer_rails(
    board: &Board,
    layer_id: LayerId,
    edge_margin: i64,
    ko_margin: i64,
) -> LayerRails {
    let mut corridor_x = Vec::new();
    let mut corridor_y = Vec::new();

    // 1. Board outline inner margin rails.
    let min_x = board.outline.min.x.0.saturating_add(edge_margin);
    let max_x = board.outline.max.x.0.saturating_sub(edge_margin);
    let min_y = board.outline.min.y.0.saturating_add(edge_margin);
    let max_y = board.outline.max.y.0.saturating_sub(edge_margin);
    if min_x <= max_x {
        corridor_x.push(min_x);
        corridor_x.push(max_x);
    }
    if min_y <= max_y {
        corridor_y.push(min_y);
        corridor_y.push(max_y);
    }

    // 2. Same-layer track keepout boundary rails.
    for ko in &board.keepouts {
        if !ko.restrictions.tracks || !ko.layers.contains(layer_id) {
            continue;
        }
        corridor_x.push(ko.rect.min.x.0.saturating_sub(ko_margin));
        corridor_x.push(ko.rect.max.x.0.saturating_add(ko_margin));
        corridor_y.push(ko.rect.min.y.0.saturating_sub(ko_margin));
        corridor_y.push(ko.rect.max.y.0.saturating_add(ko_margin));
    }

    // 3. Interior cutout boundary rails.
    for cutout in &board.cutouts {
        if let Some(bb) = cutout.bbox() {
            corridor_x.push(bb.min.x.0.saturating_sub(edge_margin));
            corridor_x.push(bb.max.x.0.saturating_add(edge_margin));
            corridor_y.push(bb.min.y.0.saturating_sub(edge_margin));
            corridor_y.push(bb.max.y.0.saturating_add(edge_margin));
        }
    }

    // Clamp corridor rails to the routable interior and coalesce near-duplicates.
    corridor_x.retain(|&x| x >= min_x && x <= max_x);
    corridor_y.retain(|&y| y >= min_y && y <= max_y);
    sort_and_coalesce(&mut corridor_x, CORRIDOR_RAIL_MERGE_NM);
    sort_and_coalesce(&mut corridor_y, CORRIDOR_RAIL_MERGE_NM);

    // 4. Exact pad centers on this layer.
    let mut pad_x = Vec::new();
    let mut pad_y = Vec::new();
    for pad in &board.pads {
        if pad.layers.contains(layer_id) {
            pad_x.push(pad.position.x.0);
            pad_y.push(pad.position.y.0);
        }
    }
    pad_x.sort_unstable();
    pad_x.dedup();
    pad_y.sort_unstable();
    pad_y.dedup();

    LayerRails {
        corridor_x,
        corridor_y,
        pad_x,
        pad_y,
    }
}

fn sort_and_coalesce(coords: &mut Vec<i64>, min_gap: i64) {
    coords.sort_unstable();
    let mut write = 0usize;
    for read in 0..coords.len() {
        let v = coords[read];
        if write == 0 || v.saturating_sub(coords[write - 1]) >= min_gap {
            coords[write] = v;
            write += 1;
        }
    }
    coords.truncate(write);
}

/// Emit cardinal corridor-rail hops from `pos` on `layer_rails` within `max_hop_nm` (or
/// unbounded when `max_hop_nm == i64::MAX`), calling `emit(next_point, dir_idx)`.
#[inline]
pub fn emit_corridor_rail_hops(
    layer_rails: &LayerRails,
    pos: Point,
    max_hop_nm: i64,
    mut emit: impl FnMut(Point, u8),
) {
    if let Some(nx) = layer_rails.next_corridor_x(pos.x.0)
        && nx - pos.x.0 <= max_hop_nm
    {
        emit(Point::nm(nx, pos.y.0), 0); // E
    }
    if let Some(px) = layer_rails.prev_corridor_x(pos.x.0)
        && pos.x.0 - px <= max_hop_nm
    {
        emit(Point::nm(px, pos.y.0), 4); // W
    }
    if let Some(ny) = layer_rails.next_corridor_y(pos.y.0)
        && ny - pos.y.0 <= max_hop_nm
    {
        emit(Point::nm(pos.x.0, ny), 2); // N
    }
    if let Some(py) = layer_rails.prev_corridor_y(pos.y.0)
        && pos.y.0 - py <= max_hop_nm
    {
        emit(Point::nm(pos.x.0, py), 6); // S
    }
}

/// Emit nearby pad-center rail hops from `pos` on `layer_rails` within `max_hop_nm`.
#[inline]
pub fn emit_pad_rail_hops(
    layer_rails: &LayerRails,
    pos: Point,
    max_hop_nm: i64,
    mut emit: impl FnMut(Point, u8),
) {
    if let Some(nx) = layer_rails.next_pad_x(pos.x.0)
        && nx - pos.x.0 <= max_hop_nm
    {
        emit(Point::nm(nx, pos.y.0), 0); // E
    }
    if let Some(px) = layer_rails.prev_pad_x(pos.x.0)
        && pos.x.0 - px <= max_hop_nm
    {
        emit(Point::nm(px, pos.y.0), 4); // W
    }
    if let Some(ny) = layer_rails.next_pad_y(pos.y.0)
        && ny - pos.y.0 <= max_hop_nm
    {
        emit(Point::nm(pos.x.0, ny), 2); // N
    }
    if let Some(py) = layer_rails.prev_pad_y(pos.y.0)
        && pos.y.0 - py <= max_hop_nm
    {
        emit(Point::nm(pos.x.0, py), 6); // S
    }
}

#[cfg(test)]
mod tests {
    use pcb_core::{Board, LayerId, LayerSet, Nm, Point, Rect};

    use super::*;

    #[test]
    fn escape_rails_extract_margins_keepouts_and_pads() {
        let mut b = Board::builder("rails_test", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
        let n1 = b.add_net("N1");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(3.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        b.add_keepout("KO", Rect::from_mm(8.0, 3.0, 12.0, 7.0), LayerSet::All);
        let board = b.build();

        let rails = EscapeRails::build(&board);
        let top = rails.layer(0);
        assert!(top.pad_x.contains(&Nm::from_mm(3.0).0));
        assert!(top.pad_y.contains(&Nm::from_mm(5.0).0));
        // Corridor rails include board margins + keepout sides.
        assert!(top.corridor_x.len() >= 4);
        assert!(top.corridor_y.len() >= 4);
        assert!(rails.heap_bytes() > 0);
    }

    #[test]
    fn next_and_prev_rail_lookups_are_strict() {
        let vals = [100, 200, 300];
        assert_eq!(LayerRails::next_after(&vals, 50), Some(100));
        assert_eq!(LayerRails::next_after(&vals, 100), Some(200));
        assert_eq!(LayerRails::next_after(&vals, 300), None);
        assert_eq!(LayerRails::prev_before(&vals, 350), Some(300));
        assert_eq!(LayerRails::prev_before(&vals, 300), Some(200));
        assert_eq!(LayerRails::prev_before(&vals, 100), None);
    }
}
