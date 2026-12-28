//! In-memory indexed routing timeline and [`RouteObserver`] recorder for `pcb-router-rs`.
//!
//! [`TimelineStore`] records incremental [`RouteEvent`] deltas without duplicating untouched nets
//! on each step, enabling `O(1)` amortized event ingestion and fast bidirectional seeking via
//! [`TimelineStore::frame_at`].

#![warn(missing_docs)]

use std::collections::HashMap;
use std::ops::ControlFlow;
use std::sync::Arc;

use pcb_core::{
    Board, FilledZone, NetId, RouteEvent, RouteObserver, RoutePhase, RoutingSolution, Track, Via,
};

/// Owned copper geometry (tracks and vias) for a single net or an immutable locked-copper chunk.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct NetCopper {
    /// Copper trace segments.
    pub tracks: Vec<Track>,
    /// Plated vias.
    pub vias: Vec<Via>,
}

/// Discriminant tag for an indexed [`RouteEvent`] stored in [`EventMeta`].
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum EventKind {
    /// A new routing or pour-pipeline stage started.
    PhaseStarted,
    /// A PathFinder iteration started.
    IterationStarted,
    /// A net's mutable copper was updated or routed.
    NetRouted,
    /// A net's mutable copper was ripped up.
    NetRippedUp,
    /// Immutable locked copper was added.
    LockedCopperAdded,
    /// Filled copper pour zones were computed or updated.
    PoursUpdated,
}

/// Human-readable display name for a [`RoutePhase`].
pub const fn format_phase(phase: RoutePhase) -> &'static str {
    match phase {
        RoutePhase::PlaneFanout => "Plane Fanout",
        RoutePhase::SignalRouting => "Signal Routing",
        RoutePhase::PostOpt => "Post-Opt",
        RoutePhase::PourFill => "Pour Fill",
        RoutePhase::PourStitch => "Pour Stitch",
        RoutePhase::StrandedRecovery => "Stranded Recovery",
    }
}

/// Lightweight, allocation-free per-event metadata stored alongside timeline revisions.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct EventMeta {
    /// Zero-based timeline event index.
    pub index: usize,
    /// Active routing phase at this event.
    pub phase: RoutePhase,
    /// Active 1-based PathFinder iteration, if currently inside an iteration.
    pub iteration: Option<u32>,
    /// Target electrical net for net-scoped events (`NetRouted`, `NetRippedUp`).
    pub net: Option<NetId>,
    /// Event discriminant.
    pub kind: EventKind,
}

impl EventMeta {
    /// Format this event's metadata into a concise human-readable timeline label on demand.
    pub fn format_label(&self, board: Option<&Board>) -> String {
        let phase = format_phase(self.phase);
        let iter_part = self
            .iteration
            .map(|it| format!(" · Iter {it}"))
            .unwrap_or_default();

        let net_name = |net_id: NetId| -> String {
            board
                .and_then(|b| b.net(net_id))
                .map(|n| n.name.clone())
                .unwrap_or_else(|| format!("Net {}", net_id.0))
        };

        match self.kind {
            EventKind::PhaseStarted => format!("Phase: {phase}"),
            EventKind::IterationStarted => format!("{phase}{iter_part}"),
            EventKind::NetRouted => match self.net {
                Some(id) => format!("{phase}{iter_part} · Routed {}", net_name(id)),
                None => format!("{phase}{iter_part} · Net routed"),
            },
            EventKind::NetRippedUp => match self.net {
                Some(id) => format!("{phase}{iter_part} · Ripped up {}", net_name(id)),
                None => format!("{phase}{iter_part} · Net ripped up"),
            },
            EventKind::LockedCopperAdded => format!("{phase}{iter_part} · Locked copper added"),
            EventKind::PoursUpdated => format!("{phase}{iter_part} · Pours updated"),
        }
    }
}

/// Owned `'static` snapshot of all board copper and filled pours at a specific timeline index.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FrameSnapshot {
    /// Active mutable per-net copper chunks present at this frame.
    pub nets: Vec<Arc<NetCopper>>,
    /// Accumulated immutable locked copper chunks present at or before this frame.
    pub locked: Vec<Arc<NetCopper>>,
    /// Filled copper pour zones present at this frame.
    pub pours: Vec<Arc<FilledZone>>,
    /// Monotonic pour revision counter (`0` before any pours exist, incrementing by `1` on each
    /// [`RouteEvent::PoursUpdated`]).
    pub pour_revision: usize,
}

/// In-memory indexed timeline of routing events supporting fast bidirectional scrubbing.
#[derive(Clone, Debug)]
pub struct TimelineStore {
    net_slots: HashMap<NetId, usize>,
    events: Vec<EventMeta>,
    current_phase: RoutePhase,
    current_iteration: Option<u32>,
    net_revisions: Vec<Vec<(usize, Option<Arc<NetCopper>>)>>,
    locked_copper_revisions: Vec<(usize, Arc<NetCopper>)>,
    pour_revisions: Vec<(usize, Vec<Arc<FilledZone>>)>,
}

impl TimelineStore {
    /// Create an empty timeline indexed for all nets declared on `board`.
    pub fn new(board: &Board) -> Self {
        let mut net_slots = HashMap::with_capacity(board.nets.len());
        for (slot, net) in board.nets.iter().enumerate() {
            net_slots.insert(net.id, slot);
        }
        let net_revisions = vec![Vec::new(); board.nets.len()];
        Self {
            net_slots,
            events: Vec::new(),
            current_phase: RoutePhase::SignalRouting,
            current_iteration: None,
            net_revisions,
            locked_copper_revisions: Vec::new(),
            pour_revisions: Vec::new(),
        }
    }

    /// Construct a 1-frame static timeline from an existing [`RoutingSolution`] (for example,
    /// a fixture's `KiCad Reference` copper).
    ///
    /// Tracks and vias whose [`NetId`] is present in `board.nets` are grouped into per-net
    /// revisions; any unnetted (`NetId(0)`) or unknown-`NetId` copper is preserved in
    /// `locked_copper_revisions` so no reference copper is dropped.
    pub fn from_static_solution(
        board: &Board,
        solution: &RoutingSolution,
        phase: RoutePhase,
    ) -> Self {
        let mut store = Self::new(board);
        store.current_phase = phase;
        store.events.push(EventMeta {
            index: 0,
            phase,
            iteration: None,
            net: None,
            kind: EventKind::PhaseStarted,
        });

        let mut per_slot: Vec<NetCopper> = vec![NetCopper::default(); store.net_revisions.len()];
        let mut unnetted = NetCopper::default();

        for track in &solution.tracks {
            if let Some(&slot) = store.net_slots.get(&track.net) {
                per_slot[slot].tracks.push(track.clone());
            } else {
                unnetted.tracks.push(track.clone());
            }
        }
        for via in &solution.vias {
            if let Some(&slot) = store.net_slots.get(&via.net) {
                per_slot[slot].vias.push(via.clone());
            } else {
                unnetted.vias.push(via.clone());
            }
        }

        for (slot, copper) in per_slot.into_iter().enumerate() {
            if !copper.tracks.is_empty() || !copper.vias.is_empty() {
                store.net_revisions[slot].push((0, Some(Arc::new(copper))));
            }
        }

        if !unnetted.tracks.is_empty() || !unnetted.vias.is_empty() {
            store.locked_copper_revisions.push((0, Arc::new(unnetted)));
        }

        if !solution.zones.is_empty() {
            let zones = solution.zones.iter().cloned().map(Arc::new).collect();
            store.pour_revisions.push((0, zones));
        }

        store
    }

    /// Append a [`RouteEvent`] to the timeline.
    ///
    /// Events referencing unknown [`NetId`]s (not in `board.nets`) are still indexed in
    /// `events` metadata but do not modify per-net copper slots.
    pub fn push(&mut self, event: RouteEvent) {
        match event {
            RouteEvent::PhaseStarted { phase } => {
                let event_idx = self.events.len();
                self.current_phase = phase;
                self.current_iteration = None;
                self.events.push(EventMeta {
                    index: event_idx,
                    phase,
                    iteration: None,
                    net: None,
                    kind: EventKind::PhaseStarted,
                });
            }
            RouteEvent::IterationStarted { iteration, .. } => {
                let event_idx = self.events.len();
                self.current_iteration = Some(iteration);
                self.events.push(EventMeta {
                    index: event_idx,
                    phase: self.current_phase,
                    iteration: Some(iteration),
                    net: None,
                    kind: EventKind::IterationStarted,
                });
            }
            RouteEvent::NetRouted { net, tracks, vias } => {
                let event_idx = self.events.len();
                self.events.push(EventMeta {
                    index: event_idx,
                    phase: self.current_phase,
                    iteration: self.current_iteration,
                    net: Some(net),
                    kind: EventKind::NetRouted,
                });
                if let Some(&slot) = self.net_slots.get(&net) {
                    let copper = Arc::new(NetCopper { tracks, vias });
                    self.net_revisions[slot].push((event_idx, Some(copper)));
                }
            }
            RouteEvent::NetRippedUp { net } => {
                let event_idx = self.events.len();
                self.events.push(EventMeta {
                    index: event_idx,
                    phase: self.current_phase,
                    iteration: self.current_iteration,
                    net: Some(net),
                    kind: EventKind::NetRippedUp,
                });
                if let Some(&slot) = self.net_slots.get(&net) {
                    self.net_revisions[slot].push((event_idx, None));
                }
            }
            RouteEvent::LockedCopperAdded { tracks, vias } => {
                let event_idx = self.events.len();
                self.events.push(EventMeta {
                    index: event_idx,
                    phase: self.current_phase,
                    iteration: self.current_iteration,
                    net: None,
                    kind: EventKind::LockedCopperAdded,
                });
                if !tracks.is_empty() || !vias.is_empty() {
                    let copper = Arc::new(NetCopper { tracks, vias });
                    self.locked_copper_revisions.push((event_idx, copper));
                }
            }
            RouteEvent::PoursUpdated { zones } => {
                let deduped = self.dedup_zones(zones);
                self.push_deduped_pours(deduped);
            }
        }
    }

    /// Append a pre-deduplicated [`RouteEvent::PoursUpdated`] snapshot without recomparing zones.
    ///
    /// Intended for background workers that deduplicate unchanged [`FilledZone`]s against their
    /// last-emitted pour vector before acquiring a write lock on the store.
    pub fn push_deduped_pours(&mut self, zones: Vec<Arc<FilledZone>>) {
        let event_idx = self.events.len();
        self.events.push(EventMeta {
            index: event_idx,
            phase: self.current_phase,
            iteration: self.current_iteration,
            net: None,
            kind: EventKind::PoursUpdated,
        });
        self.pour_revisions.push((event_idx, zones));
    }

    fn dedup_zones(&self, zones: Vec<FilledZone>) -> Vec<Arc<FilledZone>> {
        let prev = self.pour_revisions.last().map(|(_, z)| z.as_slice());
        zones
            .into_iter()
            .map(|zone| {
                if let Some(prev_zones) = prev
                    && let Some(existing) = prev_zones.iter().find(|p| p.as_ref() == &zone)
                {
                    Arc::clone(existing)
                } else {
                    Arc::new(zone)
                }
            })
            .collect()
    }

    /// Reconstruct an owned `'static` [`FrameSnapshot`] at `event_idx`.
    ///
    /// Returns an empty snapshot when the store is empty, and clamps out-of-bounds indices to
    /// the last recorded event.
    pub fn frame_at(&self, event_idx: usize) -> FrameSnapshot {
        if self.events.is_empty() {
            return FrameSnapshot::default();
        }

        let mut nets = Vec::new();
        for revs in &self.net_revisions {
            let pos = revs.partition_point(|(idx, _)| *idx <= event_idx);
            if pos > 0
                && let Some(copper) = &revs[pos - 1].1
            {
                nets.push(Arc::clone(copper));
            }
        }

        let locked_count = self
            .locked_copper_revisions
            .partition_point(|(idx, _)| *idx <= event_idx);
        let locked = self.locked_copper_revisions[..locked_count]
            .iter()
            .map(|(_, c)| Arc::clone(c))
            .collect();

        let pour_revision = self
            .pour_revisions
            .partition_point(|(idx, _)| *idx <= event_idx);
        let pours = if pour_revision > 0 {
            self.pour_revisions[pour_revision - 1]
                .1
                .iter()
                .map(Arc::clone)
                .collect()
        } else {
            Vec::new()
        };

        FrameSnapshot {
            nets,
            locked,
            pours,
            pour_revision,
        }
    }

    /// Return the metadata for the event at `event_idx`, or `None` if out of bounds.
    pub fn event_meta(&self, event_idx: usize) -> Option<EventMeta> {
        self.events.get(event_idx).copied()
    }

    /// Return the total number of recorded events.
    pub fn len(&self) -> usize {
        self.events.len()
    }

    /// Returns `true` when no events have been recorded.
    pub fn is_empty(&self) -> bool {
        self.events.is_empty()
    }
}

/// Synchronous [`RouteObserver`] that records every received [`RouteEvent`] into a [`TimelineStore`].
pub struct RecordingObserver<'a>(
    /// Backing timeline store receiving recorded events.
    pub &'a mut TimelineStore,
);

impl<'a> RecordingObserver<'a> {
    /// Wrap `store` in a [`RecordingObserver`].
    pub fn new(store: &'a mut TimelineStore) -> Self {
        Self(store)
    }
}

impl RouteObserver for RecordingObserver<'_> {
    fn on_event(&mut self, event: RouteEvent) -> ControlFlow<()> {
        self.0.push(event);
        ControlFlow::Continue(())
    }
}

#[cfg(test)]
mod tests {
    use pcb_core::{
        Board, FilledPolygon, FilledZoneKind, LayerId, Net, Nm, Point, Polygon, Rect, Track, Via,
    };

    use super::*;

    fn sample_board_with_non_contiguous_nets() -> Board {
        let mut board = Board::builder("trace_test", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).build();
        // Use 1-based and non-contiguous NetIds to verify slot mapping.
        board.nets = vec![
            Net {
                id: NetId(1),
                name: "GND".to_string(),
                trace_width: None,
                min_trace_width: None,
                clearance: None,
            },
            Net {
                id: NetId(7),
                name: "SIG_A".to_string(),
                trace_width: None,
                min_trace_width: None,
                clearance: None,
            },
            Net {
                id: NetId(42),
                name: "SIG_B".to_string(),
                trace_width: None,
                min_trace_width: None,
                clearance: None,
            },
        ];
        board
    }

    fn make_track(net: NetId, x0: f64, x1: f64) -> Track {
        Track {
            net,
            layer: LayerId::TOP,
            start: Point::mm(x0, 1.0),
            end: Point::mm(x1, 1.0),
            width: Nm::from_um(200),
        }
    }

    fn make_via(net: NetId, x: f64) -> Via {
        Via {
            net,
            position: Point::mm(x, 2.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
        }
    }

    fn make_zone(net: NetId, layer: LayerId, x_max: f64) -> FilledZone {
        let poly = Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(x_max, 0.0),
            Point::mm(x_max, 5.0),
            Point::mm(0.0, 5.0),
        ]);
        FilledZone {
            net,
            layer,
            kind: FilledZoneKind::Pour,
            clearance: None,
            polygons: vec![FilledPolygon::solid(poly)],
        }
    }

    #[test]
    fn empty_store_returns_empty_frame_and_none_meta() {
        let board = sample_board_with_non_contiguous_nets();
        let store = TimelineStore::new(&board);
        assert!(store.is_empty());
        assert_eq!(store.len(), 0);
        assert_eq!(store.event_meta(0), None);
        assert_eq!(store.frame_at(0), FrameSnapshot::default());
        assert_eq!(store.frame_at(usize::MAX), FrameSnapshot::default());
    }

    #[test]
    fn non_contiguous_and_unknown_net_ids_and_oob_clamping() {
        let board = sample_board_with_non_contiguous_nets();
        let mut store = TimelineStore::new(&board);
        {
            let mut obs = RecordingObserver::new(&mut store);
            assert_eq!(
                obs.on_event(RouteEvent::PhaseStarted {
                    phase: RoutePhase::SignalRouting,
                }),
                ControlFlow::Continue(())
            );
            assert_eq!(
                obs.on_event(RouteEvent::IterationStarted {
                    iteration: 1,
                    conflicting_nets: 0,
                    unrouted_nets: 2,
                }),
                ControlFlow::Continue(())
            );
            assert_eq!(
                obs.on_event(RouteEvent::NetRouted {
                    net: NetId(42),
                    tracks: vec![make_track(NetId(42), 1.0, 5.0)],
                    vias: vec![make_via(NetId(42), 5.0)],
                }),
                ControlFlow::Continue(())
            );
            // Unknown NetId should be ignored for copper slots without panicking.
            assert_eq!(
                obs.on_event(RouteEvent::NetRouted {
                    net: NetId(999),
                    tracks: vec![make_track(NetId(999), 0.0, 1.0)],
                    vias: Vec::new(),
                }),
                ControlFlow::Continue(())
            );
            assert_eq!(
                obs.on_event(RouteEvent::NetRippedUp { net: NetId(999) }),
                ControlFlow::Continue(())
            );
        }

        assert!(!store.is_empty());
        assert_eq!(store.len(), 5);

        let m0 = store.event_meta(0).unwrap();
        assert_eq!(m0.index, 0);
        assert_eq!(m0.phase, RoutePhase::SignalRouting);
        assert_eq!(m0.iteration, None);
        assert_eq!(m0.net, None);
        assert_eq!(m0.kind, EventKind::PhaseStarted);

        let m1 = store.event_meta(1).unwrap();
        assert_eq!(m1.index, 1);
        assert_eq!(m1.iteration, Some(1));
        assert_eq!(m1.kind, EventKind::IterationStarted);

        let m2 = store.event_meta(2).unwrap();
        assert_eq!(m2.index, 2);
        assert_eq!(m2.iteration, Some(1));
        assert_eq!(m2.net, Some(NetId(42)));
        assert_eq!(m2.kind, EventKind::NetRouted);

        let m4 = store.event_meta(4).unwrap();
        assert_eq!(m4.net, Some(NetId(999)));
        assert_eq!(m4.kind, EventKind::NetRippedUp);
        assert_eq!(store.event_meta(5), None);

        // Frame 1 has no nets yet.
        assert!(store.frame_at(1).nets.is_empty());

        // Frame 2 and clamped OOB frame both contain only NetId(42).
        let f2 = store.frame_at(2);
        let f_oob = store.frame_at(usize::MAX);
        assert_eq!(f2, f_oob);
        assert_eq!(f2.nets.len(), 1);
        assert_eq!(f2.nets[0].tracks, vec![make_track(NetId(42), 1.0, 5.0)]);
        assert_eq!(f2.nets[0].vias, vec![make_via(NetId(42), 5.0)]);
        assert_eq!(f2.pour_revision, 0);
    }

    #[test]
    fn ripup_clears_and_reroute_replaces_same_net() {
        let board = sample_board_with_non_contiguous_nets();
        let mut store = TimelineStore::new(&board);

        let t1 = make_track(NetId(7), 1.0, 4.0);
        let t2 = make_track(NetId(7), 2.0, 8.0);
        store.push(RouteEvent::NetRouted {
            net: NetId(7),
            tracks: vec![t1.clone()],
            vias: Vec::new(),
        }); // idx 0
        store.push(RouteEvent::NetRippedUp { net: NetId(7) }); // idx 1
        store.push(RouteEvent::NetRouted {
            net: NetId(7),
            tracks: vec![t2.clone()],
            vias: Vec::new(),
        }); // idx 2

        let f0 = store.frame_at(0);
        assert_eq!(f0.nets.len(), 1);
        assert_eq!(f0.nets[0].tracks, vec![t1]);

        let f1 = store.frame_at(1);
        assert!(f1.nets.is_empty());

        let f2 = store.frame_at(2);
        assert_eq!(f2.nets.len(), 1);
        assert_eq!(f2.nets[0].tracks, vec![t2]);
    }

    #[test]
    fn locked_copper_accumulates_deltas_and_skips_empty_chunks() {
        let board = sample_board_with_non_contiguous_nets();
        let mut store = TimelineStore::new(&board);

        let fanout_t = make_track(NetId(1), 0.0, 1.0);
        let stitch_v = make_via(NetId(1), 3.0);

        store.push(RouteEvent::PhaseStarted {
            phase: RoutePhase::PlaneFanout,
        }); // 0
        store.push(RouteEvent::LockedCopperAdded {
            tracks: vec![fanout_t.clone()],
            vias: Vec::new(),
        }); // 1
        store.push(RouteEvent::LockedCopperAdded {
            tracks: Vec::new(),
            vias: Vec::new(),
        }); // 2 (empty chunk ignored in locked_copper_revisions)
        store.push(RouteEvent::LockedCopperAdded {
            tracks: Vec::new(),
            vias: vec![stitch_v.clone()],
        }); // 3

        assert_eq!(
            store.event_meta(1).unwrap().kind,
            EventKind::LockedCopperAdded
        );
        assert!(store.frame_at(0).locked.is_empty());

        let f1 = store.frame_at(1);
        assert_eq!(f1.locked.len(), 1);
        assert_eq!(f1.locked[0].tracks, vec![fanout_t.clone()]);

        let f2 = store.frame_at(2);
        assert_eq!(f2.locked.len(), 1);

        let f3 = store.frame_at(3);
        assert_eq!(f3.locked.len(), 2);
        assert_eq!(f3.locked[0].tracks, vec![fanout_t]);
        assert_eq!(f3.locked[1].vias, vec![stitch_v]);
    }

    #[test]
    fn pours_updated_deduplicates_unchanged_zones_and_increments_revision() {
        let board = sample_board_with_non_contiguous_nets();
        let mut store = TimelineStore::new(&board);

        let z_top = make_zone(NetId(1), LayerId::TOP, 10.0);
        let z_bot_v1 = make_zone(NetId(1), LayerId::BOTTOM, 10.0);
        let z_bot_v2 = make_zone(NetId(1), LayerId::BOTTOM, 12.0);

        store.push(RouteEvent::PhaseStarted {
            phase: RoutePhase::PourFill,
        }); // 0
        store.push(RouteEvent::PoursUpdated {
            zones: vec![z_top.clone(), z_bot_v1.clone()],
        }); // 1
        store.push(RouteEvent::PoursUpdated {
            zones: vec![z_top.clone(), z_bot_v2.clone()],
        }); // 2

        let f0 = store.frame_at(0);
        assert_eq!(f0.pour_revision, 0);
        assert!(f0.pours.is_empty());

        let f1 = store.frame_at(1);
        assert_eq!(f1.pour_revision, 1);
        assert_eq!(f1.pours.len(), 2);

        let f2 = store.frame_at(2);
        assert_eq!(f2.pour_revision, 2);
        assert_eq!(f2.pours.len(), 2);

        // Unchanged z_top must reuse the exact same Arc allocation across revisions.
        assert!(Arc::ptr_eq(&f1.pours[0], &f2.pours[0]));
        assert!(!Arc::ptr_eq(&f1.pours[1], &f2.pours[1]));
        assert_eq!(f2.pours[1].as_ref(), &z_bot_v2);

        // Explicit push_deduped_pours increments pour_revision and stores metadata.
        store.push_deduped_pours(vec![Arc::clone(&f2.pours[0])]); // 3
        let m3 = store.event_meta(3).unwrap();
        assert_eq!(m3.kind, EventKind::PoursUpdated);
        assert_eq!(m3.phase, RoutePhase::PourFill);
        let f3 = store.frame_at(3);
        assert_eq!(f3.pour_revision, 3);
        assert_eq!(f3.pours.len(), 1);
        assert!(Arc::ptr_eq(&f2.pours[0], &f3.pours[0]));
    }

    #[test]
    fn from_static_solution_preserves_netted_unnetted_and_pours() {
        let board = sample_board_with_non_contiguous_nets();
        let mut sol = RoutingSolution::new();
        sol.tracks.push(make_track(NetId(7), 1.0, 3.0));
        sol.tracks.push(make_track(NetId(0), 4.0, 6.0)); // unnetted reference copper
        sol.vias.push(make_via(NetId(42), 2.0));
        sol.vias.push(make_via(NetId(999), 8.0)); // unknown NetId reference copper
        sol.zones.push(make_zone(NetId(1), LayerId::BOTTOM, 15.0));

        let store = TimelineStore::from_static_solution(&board, &sol, RoutePhase::PourFill);
        assert_eq!(store.len(), 1);
        assert!(!store.is_empty());
        let meta = store.event_meta(0).unwrap();
        assert_eq!(meta.phase, RoutePhase::PourFill);
        assert_eq!(meta.kind, EventKind::PhaseStarted);

        let snap = store.frame_at(0);
        assert_eq!(snap.nets.len(), 2);
        assert_eq!(snap.nets[0].tracks, vec![make_track(NetId(7), 1.0, 3.0)]);
        assert_eq!(snap.nets[1].vias, vec![make_via(NetId(42), 2.0)]);
        assert_eq!(snap.locked.len(), 1);
        assert_eq!(snap.locked[0].tracks, vec![make_track(NetId(0), 4.0, 6.0)]);
        assert_eq!(snap.locked[0].vias, vec![make_via(NetId(999), 8.0)]);
        assert_eq!(snap.pour_revision, 1);
        assert_eq!(snap.pours.len(), 1);

        // Unnetted track-only and via-only static solutions each populate locked_copper_revisions.
        let mut track_only = RoutingSolution::new();
        track_only.tracks.push(make_track(NetId(0), 0.0, 1.0));
        let track_only_store =
            TimelineStore::from_static_solution(&board, &track_only, RoutePhase::SignalRouting);
        assert_eq!(track_only_store.frame_at(0).locked.len(), 1);

        let mut via_only = RoutingSolution::new();
        via_only.vias.push(make_via(NetId(0), 1.0));
        let via_only_store =
            TimelineStore::from_static_solution(&board, &via_only, RoutePhase::SignalRouting);
        assert_eq!(via_only_store.frame_at(0).locked.len(), 1);

        // Empty static solution still creates a 1-frame store with empty copper and pour_revision 0.
        let empty_store = TimelineStore::from_static_solution(
            &board,
            &RoutingSolution::new(),
            RoutePhase::SignalRouting,
        );
        assert_eq!(empty_store.len(), 1);
        let empty_snap = empty_store.frame_at(0);
        assert!(empty_snap.nets.is_empty());
        assert!(empty_snap.locked.is_empty());
        assert!(empty_snap.pours.is_empty());
        assert_eq!(empty_snap.pour_revision, 0);
    }

    #[test]
    fn phase_started_resets_iteration_metadata() {
        let board = sample_board_with_non_contiguous_nets();
        let mut store = TimelineStore::new(&board);
        store.push(RouteEvent::PhaseStarted {
            phase: RoutePhase::SignalRouting,
        });
        store.push(RouteEvent::IterationStarted {
            iteration: 3,
            conflicting_nets: 1,
            unrouted_nets: 0,
        });
        store.push(RouteEvent::PhaseStarted {
            phase: RoutePhase::PostOpt,
        });
        store.push(RouteEvent::NetRouted {
            net: NetId(7),
            tracks: vec![make_track(NetId(7), 0.0, 2.0)],
            vias: Vec::new(),
        });

        assert_eq!(store.event_meta(1).unwrap().iteration, Some(3));
        assert_eq!(store.event_meta(2).unwrap().phase, RoutePhase::PostOpt);
        assert_eq!(store.event_meta(2).unwrap().iteration, None);
        assert_eq!(store.event_meta(3).unwrap().phase, RoutePhase::PostOpt);
        assert_eq!(store.event_meta(3).unwrap().iteration, None);
    }

    #[test]
    fn format_phase_covers_all_variants() {
        assert_eq!(format_phase(RoutePhase::PlaneFanout), "Plane Fanout");
        assert_eq!(format_phase(RoutePhase::SignalRouting), "Signal Routing");
        assert_eq!(format_phase(RoutePhase::PostOpt), "Post-Opt");
        assert_eq!(format_phase(RoutePhase::PourFill), "Pour Fill");
        assert_eq!(format_phase(RoutePhase::PourStitch), "Pour Stitch");
        assert_eq!(
            format_phase(RoutePhase::StrandedRecovery),
            "Stranded Recovery"
        );
    }

    #[test]
    fn format_label_covers_all_event_kinds_and_net_fallbacks() {
        let board = sample_board_with_non_contiguous_nets();

        let m_phase = EventMeta {
            index: 0,
            phase: RoutePhase::PlaneFanout,
            iteration: None,
            net: None,
            kind: EventKind::PhaseStarted,
        };
        assert_eq!(m_phase.format_label(Some(&board)), "Phase: Plane Fanout");

        let m_iter = EventMeta {
            index: 1,
            phase: RoutePhase::SignalRouting,
            iteration: Some(2),
            net: None,
            kind: EventKind::IterationStarted,
        };
        assert_eq!(m_iter.format_label(Some(&board)), "Signal Routing · Iter 2");

        let m_routed_known = EventMeta {
            index: 2,
            phase: RoutePhase::SignalRouting,
            iteration: Some(2),
            net: Some(NetId(1)),
            kind: EventKind::NetRouted,
        };
        assert_eq!(
            m_routed_known.format_label(Some(&board)),
            "Signal Routing · Iter 2 · Routed GND"
        );
        assert_eq!(
            m_routed_known.format_label(None),
            "Signal Routing · Iter 2 · Routed Net 1"
        );

        let m_routed_none = EventMeta {
            index: 3,
            phase: RoutePhase::SignalRouting,
            iteration: None,
            net: None,
            kind: EventKind::NetRouted,
        };
        assert_eq!(
            m_routed_none.format_label(Some(&board)),
            "Signal Routing · Net routed"
        );

        let m_ripped_unknown = EventMeta {
            index: 4,
            phase: RoutePhase::SignalRouting,
            iteration: Some(2),
            net: Some(NetId(999)),
            kind: EventKind::NetRippedUp,
        };
        assert_eq!(
            m_ripped_unknown.format_label(Some(&board)),
            "Signal Routing · Iter 2 · Ripped up Net 999"
        );

        let m_ripped_none = EventMeta {
            index: 5,
            phase: RoutePhase::StrandedRecovery,
            iteration: None,
            net: None,
            kind: EventKind::NetRippedUp,
        };
        assert_eq!(
            m_ripped_none.format_label(Some(&board)),
            "Stranded Recovery · Net ripped up"
        );

        let m_locked = EventMeta {
            index: 6,
            phase: RoutePhase::PourStitch,
            iteration: None,
            net: None,
            kind: EventKind::LockedCopperAdded,
        };
        assert_eq!(
            m_locked.format_label(Some(&board)),
            "Pour Stitch · Locked copper added"
        );

        let m_pours = EventMeta {
            index: 7,
            phase: RoutePhase::PourFill,
            iteration: Some(1),
            net: None,
            kind: EventKind::PoursUpdated,
        };
        assert_eq!(
            m_pours.format_label(None),
            "Pour Fill · Iter 1 · Pours updated"
        );
    }
}
