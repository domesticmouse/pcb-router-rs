//! Re-export of `pcb_core::legality::NetClearanceIndex` and pre-indexed zone descriptors for `pcb-drc`.

use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::{LayerId, NetId, Nm, Rect};

pub(crate) use pcb_core::legality::NetClearanceIndex as NetIndex;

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
