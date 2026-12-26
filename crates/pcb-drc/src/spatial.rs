//! Internal `O(1)` net lookup (`NetIndex`) and pre-indexed zone descriptors for `pcb-drc`.

use rustc_hash::FxHashMap;

use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::{Board, LayerId, NetId, Nm, Rect};

/// Fast `O(1)` lookup table for per-net rules and net-slot indices within `pcb-drc`.
///
/// Uses a dense 1-based fast path when `board.nets` is contiguous `1..=N`,
/// automatically falling back to a first-wins `FxHashMap<NetId, usize>` for
/// sparse, 0-based, out-of-order, or duplicate unvalidated `NetId`s.
pub(crate) struct NetIndex {
    slots: NetSlotMap,
    trace_widths: Vec<Nm>,
    target_trace_widths: Vec<Nm>,
    clearances: Vec<Nm>,
    base_trace_width: Nm,
    base_target_trace_width: Nm,
    /// BVH base floor (`board.rules.effective_min_clearance()`), guaranteeing
    /// `excess_clearance >= 0` even for named netclasses tighter than `rules.clearance`.
    base_clearance: Nm,
    /// Clearance for unconnected copper and nets without a per-net clearance override.
    default_clearance: Nm,
}

enum NetSlotMap {
    /// `board.nets[i].id == NetId((i + 1) as u32)` for all `i in 0..len`.
    DenseOneBased(usize),
    Sparse(FxHashMap<NetId, usize>),
}

impl NetIndex {
    pub(crate) fn new(board: &Board) -> Self {
        let base_trace_width = board.rules.effective_min_trace_width();
        let base_target_trace_width = board.rules.trace_width;
        let base_clearance = board.rules.effective_min_clearance();
        let default_clearance = board.rules.clearance.max(base_clearance);
        let n = board.nets.len();

        let is_dense = board
            .nets
            .iter()
            .enumerate()
            .all(|(i, net)| u32::try_from(i + 1).ok() == Some(net.id.0));

        let slots = if is_dense {
            NetSlotMap::DenseOneBased(n)
        } else {
            let mut map = FxHashMap::with_capacity_and_hasher(n, Default::default());
            for (i, net) in board.nets.iter().enumerate() {
                // First-wins semantics matching `board.nets.iter().find(...)`.
                map.entry(net.id).or_insert(i);
            }
            NetSlotMap::Sparse(map)
        };

        let mut trace_widths = Vec::with_capacity(n);
        let mut target_trace_widths = Vec::with_capacity(n);
        let mut clearances = Vec::with_capacity(n);
        for net in &board.nets {
            trace_widths.push(board.effective_min_trace_width(net.id));
            target_trace_widths.push(net.trace_width.unwrap_or(base_target_trace_width));
            clearances.push(
                net.clearance
                    .unwrap_or(board.rules.clearance)
                    .max(base_clearance),
            );
        }

        Self {
            slots,
            trace_widths,
            target_trace_widths,
            clearances,
            base_trace_width,
            base_target_trace_width,
            base_clearance,
            default_clearance,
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
    pub(crate) fn target_trace_width(&self, id: NetId) -> Nm {
        self.slot(id).map_or(self.base_target_trace_width, |s| {
            self.target_trace_widths[s]
        })
    }

    #[inline]
    pub(crate) fn clearance(&self, id: Option<NetId>) -> Nm {
        id.and_then(|nid| self.slot(nid))
            .map_or(self.default_clearance, |s| self.clearances[s])
    }

    #[inline]
    pub(crate) fn effective_clearance(&self, a: Option<NetId>, b: Option<NetId>) -> Nm {
        self.clearance(a).max(self.clearance(b))
    }

    /// Excess clearance above `board.rules.effective_min_clearance()` (always `>= 0`).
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

    /// Excess clearance above `board.rules.effective_min_clearance()` for a filled zone.
    #[inline]
    pub(crate) fn zone_excess_clearance(&self, net: NetId, zone_clearance: Option<Nm>) -> Nm {
        Nm((self.zone_clearance(net, zone_clearance).0 - self.base_clearance.0).max(0))
    }
}

/// Pre-indexed valid filled-zone polygon island shared across DRC phases and connectivity.
pub(crate) struct IndexedZonePoly<'a> {
    pub(crate) zone_idx: usize,
    pub(crate) poly_idx: usize,
    pub(crate) net: NetId,
    pub(crate) layer: LayerId,
    pub(crate) layer_slot: u16,
    pub(crate) kind: pcb_core::FilledZoneKind,
    pub(crate) clearance: Option<Nm>,
    pub(crate) indexed: IndexedFilledPolygon<'a>,
    pub(crate) bbox: Rect,
}

#[cfg(test)]
mod tests {
    use super::*;
    use pcb_core::Net;

    #[test]
    fn net_index_dense_sparse_out_of_order_duplicates_and_overrides() {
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
        assert_eq!(s_idx.slot(NetId(10)), Some(1));
        assert_eq!(s_idx.clearance(Some(NetId(10))), Nm::from_um(600));
        assert_eq!(s_idx.slot(NetId(1)), None);
    }

    #[test]
    fn net_index_zone_excess_clearance() {
        let mut b = Board::builder("z_excess", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let n1 = b.add_net_with_rules("N1", None, Some(Nm::from_mm(0.3)));
        let board = b.build();
        let idx = NetIndex::new(&board);
        assert_eq!(
            idx.zone_excess_clearance(n1, Some(Nm::from_mm(0.5))),
            Nm::from_mm(0.3)
        );
        assert_eq!(
            idx.zone_excess_clearance(n1, Some(Nm::from_mm(0.15))),
            Nm::from_mm(0.1)
        );
        assert_eq!(idx.zone_excess_clearance(n1, None), Nm::from_mm(0.1));
    }
}
