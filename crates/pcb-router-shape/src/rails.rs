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
    #[cfg(test)]
    #[inline]
    pub fn next_pad_x(&self, x: i64) -> Option<i64> {
        Self::next_after(&self.pad_x, x)
    }

    /// Previous pad-center X rail strictly less than `x`.
    #[cfg(test)]
    #[inline]
    pub fn prev_pad_x(&self, x: i64) -> Option<i64> {
        Self::prev_before(&self.pad_x, x)
    }

    /// Next pad-center Y rail strictly greater than `y`.
    #[cfg(test)]
    #[inline]
    pub fn next_pad_y(&self, y: i64) -> Option<i64> {
        Self::next_after(&self.pad_y, y)
    }

    /// Previous pad-center Y rail strictly less than `y`.
    #[cfg(test)]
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

    // 2b. Same-layer fixed netless Copper Graphic boundary rails.
    let cg_margin = ko_margin.saturating_add(board.rules.clearance.0.max(0));
    for cg in &board.copper_graphics {
        if cg.layer != layer_id {
            continue;
        }
        if let Some(bb) = cg.bbox() {
            corridor_x.push(bb.min.x.0.saturating_sub(cg_margin));
            corridor_x.push(bb.max.x.0.saturating_add(cg_margin));
            corridor_y.push(bb.min.y.0.saturating_sub(cg_margin));
            corridor_y.push(bb.max.y.0.saturating_add(cg_margin));
        }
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
#[cfg(test)]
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
    use pcb_core::{Board, DesignRules, KeepoutRestrictions, LayerId, LayerSet, Nm, Point, Rect};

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
    fn escape_rails_build_margins_filtering_and_clamping() {
        let mut b =
            Board::builder("rails_exact", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).rules(DesignRules {
                // Odd trace width distinguishes (w + 1) / 2 from (w - 1) / 2 and (w * 1) / 2.
                trace_width: Nm(200_001),
                edge_clearance: Nm(500_000),
                ..Default::default()
            });
        // Track keepout on TOP only: must appear on TOP and be skipped on BOTTOM.
        b.add_keepout(
            "KO_TOP",
            Rect::from_mm(8.0, 3.0, 12.0, 7.0),
            LayerSet::Single(LayerId::TOP),
        );
        // Via-only keepout on all layers: must be skipped on both layers.
        b.add_keepout_with_restrictions(
            "KO_VIA_ONLY",
            Rect::from_mm(4.0, 2.0, 5.0, 8.0),
            LayerSet::All,
            KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            },
        );
        // Track keepout extending outside the board margins: its inflated rails must be clamped.
        b.add_keepout(
            "KO_OUTSIDE",
            Rect::from_mm(0.0, 0.0, 20.0, 10.0),
            LayerSet::Single(LayerId::TOP),
        );
        let board = b.build();

        let half_w = 100_001;
        let edge_margin = 500_000 + half_w + 2;
        let ko_margin = half_w + 2;
        let min_x = edge_margin;
        let max_x = 20_000_000 - edge_margin;
        let min_y = edge_margin;
        let max_y = 10_000_000 - edge_margin;

        let rails = EscapeRails::build(&board);
        let top = rails.layer(0);
        assert_eq!(
            top.corridor_x,
            vec![min_x, 8_000_000 - ko_margin, 12_000_000 + ko_margin, max_x]
        );
        assert_eq!(
            top.corridor_y,
            vec![min_y, 3_000_000 - ko_margin, 7_000_000 + ko_margin, max_y]
        );

        let bot = rails.layer(1);
        assert_eq!(bot.corridor_x, vec![min_x, max_x]);
        assert_eq!(bot.corridor_y, vec![min_y, max_y]);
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

    #[test]
    fn layer_rails_directional_wrappers_match_corridor_and_pad_vectors() {
        let rails = LayerRails {
            corridor_x: vec![100, 300],
            corridor_y: vec![200, 400],
            pad_x: vec![150, 350],
            pad_y: vec![250, 450],
        };

        assert_eq!(rails.next_corridor_x(100), Some(300));
        assert_eq!(rails.next_corridor_x(300), None);
        assert_eq!(rails.prev_corridor_x(300), Some(100));
        assert_eq!(rails.prev_corridor_x(100), None);

        assert_eq!(rails.next_corridor_y(200), Some(400));
        assert_eq!(rails.next_corridor_y(400), None);
        assert_eq!(rails.prev_corridor_y(400), Some(200));
        assert_eq!(rails.prev_corridor_y(200), None);

        assert_eq!(rails.next_pad_x(150), Some(350));
        assert_eq!(rails.next_pad_x(350), None);
        assert_eq!(rails.prev_pad_x(350), Some(150));
        assert_eq!(rails.prev_pad_x(150), None);

        assert_eq!(rails.next_pad_y(250), Some(450));
        assert_eq!(rails.next_pad_y(450), None);
        assert_eq!(rails.prev_pad_y(450), Some(250));
        assert_eq!(rails.prev_pad_y(250), None);
    }

    #[test]
    fn sort_and_coalesce_sorts_and_merges_close_rails() {
        let mut coords = vec![300_000, 100_000, 149_999, 150_000, 100_000, 200_000];
        sort_and_coalesce(&mut coords, CORRIDOR_RAIL_MERGE_NM);
        assert_eq!(coords, vec![100_000, 150_000, 200_000, 300_000]);
    }

    #[test]
    fn emit_corridor_and_pad_rail_hops_respect_max_hop_and_directions() {
        let rails = LayerRails {
            corridor_x: vec![1_000, 2_000, 3_500],
            corridor_y: vec![1_000, 2_000, 3_500],
            pad_x: vec![1_000, 2_000, 3_500],
            pad_y: vec![1_000, 2_000, 3_500],
        };
        let pos = Point::nm(2_000, 2_000);
        let expected_all = vec![
            (Point::nm(3_500, 2_000), 0),
            (Point::nm(1_000, 2_000), 4),
            (Point::nm(2_000, 3_500), 2),
            (Point::nm(2_000, 1_000), 6),
        ];

        let mut corridor_all = Vec::new();
        emit_corridor_rail_hops(&rails, pos, 1_500, |p, d| corridor_all.push((p, d)));
        assert_eq!(corridor_all, expected_all);

        let mut corridor_none = Vec::new();
        emit_corridor_rail_hops(&rails, pos, 500, |p, d| corridor_none.push((p, d)));
        assert!(corridor_none.is_empty());

        let mut pad_all = Vec::new();
        emit_pad_rail_hops(&rails, pos, 1_500, |p, d| pad_all.push((p, d)));
        assert_eq!(pad_all, expected_all);

        let mut pad_none = Vec::new();
        emit_pad_rail_hops(&rails, pos, 500, |p, d| pad_none.push((p, d)));
        assert!(pad_none.is_empty());
    }

    #[test]
    fn build_layer_rails_filters_copper_graphics_by_layer() {
        let mut bb = Board::builder("cg_rails", Rect::from_mm(0.0, 0.0, 30.0, 30.0));
        bb.add_net("N1");
        let mut board = bb.build();
        board.copper_graphics.push(pcb_core::CopperGraphic {
            layer: LayerId::TOP,
            shape: pcb_core::CopperGraphicShape::Segment {
                start: Point::mm(10.0, 12.0),
                end: Point::mm(16.0, 12.0),
                width: Nm::from_um(200),
            },
        });
        let rails_top = build_layer_rails(&board, LayerId::TOP, 350_000, 100_000);
        let rails_bot = build_layer_rails(&board, LayerId::BOTTOM, 350_000, 100_000);
        // F.Cu gets corridor rails around the copper graphic; B.Cu must not.
        assert!(
            rails_top.corridor_x.len() > rails_bot.corridor_x.len(),
            "top={:?} bot={:?}",
            rails_top.corridor_x,
            rails_bot.corridor_x
        );
        assert!(
            rails_top.corridor_y.len() > rails_bot.corridor_y.len(),
            "top={:?} bot={:?}",
            rails_top.corridor_y,
            rails_bot.corridor_y
        );
    }
}
