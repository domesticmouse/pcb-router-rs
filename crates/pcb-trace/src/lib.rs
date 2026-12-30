//! In-memory indexed routing timeline and [`RouteObserver`] recorder for `pcb-router-rs`.
//!
//! [`TimelineStore`] records incremental [`RouteEvent`] deltas without duplicating untouched nets
//! on each step, enabling `O(1)` amortized event ingestion, optional bounded rolling-window
//! compaction via [`TimelineLimits`], and fast bidirectional seeking via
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
    /// Zero-based monotonic timeline event index across the entire run.
    pub index: usize,
    /// Active routing phase at this event.
    pub phase: RoutePhase,
    /// Active 1-based PathFinder iteration, if currently inside an iteration.
    pub iteration: Option<u32>,
    /// Target electrical net for net-scoped events (`NetRouted`, `NetRippedUp`).
    pub net: Option<NetId>,
    /// Number of nets currently participating in a conflict on [`EventKind::IterationStarted`].
    pub conflicting_nets: Option<usize>,
    /// Number of nets with unrouted connections on [`EventKind::IterationStarted`].
    pub unrouted_nets: Option<usize>,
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
            EventKind::IterationStarted => match (self.conflicting_nets, self.unrouted_nets) {
                (Some(c), Some(u)) => {
                    format!("{phase}{iter_part} · {c} conflicting, {u} unrouted")
                }
                (Some(c), None) => format!("{phase}{iter_part} · {c} conflicting"),
                (None, Some(u)) => format!("{phase}{iter_part} · {u} unrouted"),
                (None, None) => format!("{phase}{iter_part}"),
            },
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

/// Retention limits governing bounded rolling-window compaction on [`TimelineStore`].
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct TimelineLimits {
    /// Maximum number of events retained in the rolling window before compacting the oldest 25%.
    ///
    /// [`usize::MAX`] disables eviction (unbounded retention). Values smaller than `1` are clamped
    /// to `1` by [`TimelineStore::with_limits`] so at least the most recent event is always
    /// retained once any event has been recorded.
    pub max_events: usize,
}

impl TimelineLimits {
    /// Unbounded retention (no eviction).
    pub const UNBOUNDED: Self = Self {
        max_events: usize::MAX,
    };

    /// Default retention limit for desktop UI sessions (`16_384` events).
    pub const DESKTOP: Self = Self { max_events: 16_384 };

    /// Default retention limit for browser WASM sessions (`4_096` events).
    pub const WASM: Self = Self { max_events: 4_096 };
}

impl Default for TimelineLimits {
    fn default() -> Self {
        Self::UNBOUNDED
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
    /// distinct [`RouteEvent::PoursUpdated`] revision).
    pub pour_revision: usize,
}

/// In-memory indexed timeline of routing events supporting fast bidirectional scrubbing and
/// optional bounded rolling-window compaction.
#[derive(Clone, Debug)]
pub struct TimelineStore {
    limits: TimelineLimits,
    evicted_count: usize,
    net_slots: HashMap<NetId, usize>,
    events: Vec<EventMeta>,
    current_phase: RoutePhase,
    current_iteration: Option<u32>,
    baseline_nets: Vec<Option<Arc<NetCopper>>>,
    net_revisions: Vec<Vec<(usize, Option<Arc<NetCopper>>)>>,
    baseline_locked: Option<Arc<NetCopper>>,
    locked_copper_revisions: Vec<(usize, Arc<NetCopper>)>,
    baseline_pours: Vec<Arc<FilledZone>>,
    baseline_pour_revision: usize,
    pour_revisions: Vec<(usize, Vec<Arc<FilledZone>>)>,
}

impl TimelineStore {
    /// Create an unbounded empty timeline indexed for all nets declared on `board`.
    pub fn new(board: &Board) -> Self {
        Self::with_limits(board, TimelineLimits::UNBOUNDED)
    }

    /// Create an empty timeline indexed for all nets declared on `board` with bounded
    /// rolling-window retention governed by `limits`.
    ///
    /// A `max_events` value of `0` is clamped to `1` so at least the most recent event is retained.
    pub fn with_limits(board: &Board, limits: TimelineLimits) -> Self {
        let mut net_slots = HashMap::with_capacity(board.nets.len());
        for (slot, net) in board.nets.iter().enumerate() {
            net_slots.insert(net.id, slot);
        }
        let baseline_nets = vec![None; board.nets.len()];
        let net_revisions = vec![Vec::new(); board.nets.len()];
        Self {
            limits: TimelineLimits {
                max_events: limits.max_events.max(1),
            },
            evicted_count: 0,
            net_slots,
            events: Vec::new(),
            current_phase: RoutePhase::SignalRouting,
            current_iteration: None,
            baseline_nets,
            net_revisions,
            baseline_locked: None,
            locked_copper_revisions: Vec::new(),
            baseline_pours: Vec::new(),
            baseline_pour_revision: 0,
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
            conflicting_nets: None,
            unrouted_nets: None,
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
    /// `events` metadata but do not modify per-net copper slots. When the retained window exceeds
    /// [`TimelineLimits::max_events`], the oldest 25% of events are compacted into the baseline
    /// snapshot in one amortized pass.
    pub fn push(&mut self, event: RouteEvent) {
        match event {
            RouteEvent::PhaseStarted { phase } => {
                let event_idx = self.total_events();
                self.current_phase = phase;
                self.current_iteration = None;
                self.events.push(EventMeta {
                    index: event_idx,
                    phase,
                    iteration: None,
                    net: None,
                    conflicting_nets: None,
                    unrouted_nets: None,
                    kind: EventKind::PhaseStarted,
                });
            }
            RouteEvent::IterationStarted {
                iteration,
                conflicting_nets,
                unrouted_nets,
            } => {
                let event_idx = self.total_events();
                self.current_iteration = Some(iteration);
                self.events.push(EventMeta {
                    index: event_idx,
                    phase: self.current_phase,
                    iteration: Some(iteration),
                    net: None,
                    conflicting_nets: Some(conflicting_nets),
                    unrouted_nets: Some(unrouted_nets),
                    kind: EventKind::IterationStarted,
                });
            }
            RouteEvent::NetRouted { net, tracks, vias } => {
                let event_idx = self.total_events();
                self.events.push(EventMeta {
                    index: event_idx,
                    phase: self.current_phase,
                    iteration: self.current_iteration,
                    net: Some(net),
                    conflicting_nets: None,
                    unrouted_nets: None,
                    kind: EventKind::NetRouted,
                });
                if let Some(&slot) = self.net_slots.get(&net) {
                    let copper = Arc::new(NetCopper { tracks, vias });
                    self.net_revisions[slot].push((event_idx, Some(copper)));
                }
            }
            RouteEvent::NetRippedUp { net } => {
                let event_idx = self.total_events();
                self.events.push(EventMeta {
                    index: event_idx,
                    phase: self.current_phase,
                    iteration: self.current_iteration,
                    net: Some(net),
                    conflicting_nets: None,
                    unrouted_nets: None,
                    kind: EventKind::NetRippedUp,
                });
                if let Some(&slot) = self.net_slots.get(&net) {
                    self.net_revisions[slot].push((event_idx, None));
                }
            }
            RouteEvent::LockedCopperAdded { tracks, vias } => {
                let event_idx = self.total_events();
                self.events.push(EventMeta {
                    index: event_idx,
                    phase: self.current_phase,
                    iteration: self.current_iteration,
                    net: None,
                    conflicting_nets: None,
                    unrouted_nets: None,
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
                return;
            }
        }

        self.maybe_compact();
    }

    /// Append a pre-deduplicated [`RouteEvent::PoursUpdated`] snapshot without recomparing zones.
    ///
    /// Intended for background workers that deduplicate unchanged [`FilledZone`]s against their
    /// last-emitted pour vector before acquiring a write lock on the store. If `zones` is
    /// [`Arc::ptr_eq`]-identical to the latest recorded pour revision, no new `pour_revisions`
    /// entry is pushed and `pour_revision` is not bumped.
    pub fn push_deduped_pours(&mut self, zones: Vec<Arc<FilledZone>>) {
        let event_idx = self.total_events();
        self.events.push(EventMeta {
            index: event_idx,
            phase: self.current_phase,
            iteration: self.current_iteration,
            net: None,
            conflicting_nets: None,
            unrouted_nets: None,
            kind: EventKind::PoursUpdated,
        });
        let unchanged = self
            .latest_pours()
            .is_some_and(|prev| Self::pours_ptr_eq(prev, &zones));
        if !unchanged {
            self.pour_revisions.push((event_idx, zones));
        }
        self.maybe_compact();
    }

    fn latest_pours(&self) -> Option<&[Arc<FilledZone>]> {
        if let Some((_, zones)) = self.pour_revisions.last() {
            Some(zones.as_slice())
        } else if self.baseline_pour_revision > 0 {
            Some(self.baseline_pours.as_slice())
        } else {
            None
        }
    }

    fn pours_ptr_eq(a: &[Arc<FilledZone>], b: &[Arc<FilledZone>]) -> bool {
        a.len() == b.len() && a.iter().zip(b).all(|(x, y)| Arc::ptr_eq(x, y))
    }

    fn dedup_zones(&self, zones: Vec<FilledZone>) -> Vec<Arc<FilledZone>> {
        let prev = self.latest_pours();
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

    fn maybe_compact(&mut self) {
        if self.events.len() <= self.limits.max_events {
            return;
        }
        let drop_count = (self.events.len() / 4).max(1);
        let cutoff = self.evicted_count + drop_count;

        self.events.drain(..drop_count);
        self.evicted_count = cutoff;

        for (baseline, revs) in self.baseline_nets.iter_mut().zip(&mut self.net_revisions) {
            let evicted = revs.partition_point(|(idx, _)| *idx <= cutoff);
            if evicted > 0 {
                *baseline = revs[evicted - 1].1.take();
                revs.drain(..evicted);
            }
        }

        let evicted_locked = self
            .locked_copper_revisions
            .partition_point(|(idx, _)| *idx <= cutoff);
        if evicted_locked > 0 {
            if self.baseline_locked.is_none() && evicted_locked == 1 {
                let (_, chunk) = self.locked_copper_revisions.remove(0);
                self.baseline_locked = Some(chunk);
            } else {
                let base = self
                    .baseline_locked
                    .get_or_insert_with(|| Arc::new(NetCopper::default()));
                let merged = Arc::make_mut(base);
                for (_, chunk) in self.locked_copper_revisions.drain(..evicted_locked) {
                    match Arc::try_unwrap(chunk) {
                        Ok(owned) => {
                            merged.tracks.extend(owned.tracks);
                            merged.vias.extend(owned.vias);
                        }
                        Err(shared) => {
                            merged.tracks.extend_from_slice(&shared.tracks);
                            merged.vias.extend_from_slice(&shared.vias);
                        }
                    }
                }
            }
        }

        let evicted_pours = self
            .pour_revisions
            .partition_point(|(idx, _)| *idx <= cutoff);
        if evicted_pours > 0 {
            self.baseline_pours = std::mem::take(&mut self.pour_revisions[evicted_pours - 1].1);
            self.baseline_pour_revision += evicted_pours;
            self.pour_revisions.drain(..evicted_pours);
        }
    }

    /// Reconstruct an owned `'static` [`FrameSnapshot`] at 0-based window index `index`
    /// (`0..self.len()`).
    ///
    /// Returns an empty snapshot when the store is empty, and clamps out-of-bounds indices to
    /// the last retained event.
    pub fn frame_at(&self, index: usize) -> FrameSnapshot {
        if self.events.is_empty() {
            return FrameSnapshot::default();
        }

        let target_idx = self.evicted_count.saturating_add(index);

        let mut nets = Vec::new();
        for (baseline, revs) in self.baseline_nets.iter().zip(&self.net_revisions) {
            let pos = revs.partition_point(|(idx, _)| *idx <= target_idx);
            let active = if pos > 0 {
                revs[pos - 1].1.as_ref()
            } else {
                baseline.as_ref()
            };
            if let Some(copper) = active {
                nets.push(Arc::clone(copper));
            }
        }

        let locked_count = self
            .locked_copper_revisions
            .partition_point(|(idx, _)| *idx <= target_idx);
        let mut locked =
            Vec::with_capacity(usize::from(self.baseline_locked.is_some()) + locked_count);
        if let Some(base) = &self.baseline_locked {
            locked.push(Arc::clone(base));
        }
        locked.extend(
            self.locked_copper_revisions[..locked_count]
                .iter()
                .map(|(_, c)| Arc::clone(c)),
        );

        let local_pour_rev = self
            .pour_revisions
            .partition_point(|(idx, _)| *idx <= target_idx);
        let pour_revision = self.baseline_pour_revision + local_pour_rev;
        let pours = if local_pour_rev > 0 {
            self.pour_revisions[local_pour_rev - 1]
                .1
                .iter()
                .map(Arc::clone)
                .collect()
        } else {
            self.baseline_pours.iter().map(Arc::clone).collect()
        };

        FrameSnapshot {
            nets,
            locked,
            pours,
            pour_revision,
        }
    }

    /// Return the metadata for the event at 0-based window index `index` (`0..self.len()`), or
    /// `None` if out of bounds.
    pub fn event_meta(&self, index: usize) -> Option<EventMeta> {
        self.events.get(index).copied()
    }

    /// Return the number of currently retained events in the rolling window.
    pub fn len(&self) -> usize {
        self.events.len()
    }

    /// Returns `true` when no events have been recorded.
    pub fn is_empty(&self) -> bool {
        self.events.is_empty()
    }

    /// Return the cumulative number of oldest events evicted into the folded baseline.
    pub fn evicted_count(&self) -> usize {
        self.evicted_count
    }

    /// Return the monotonic total number of events recorded across the entire run
    /// (`evicted_count() + len()`).
    pub fn total_events(&self) -> usize {
        self.evicted_count + self.events.len()
    }

    /// Return the effective [`TimelineLimits`] configured for this store.
    pub fn limits(&self) -> TimelineLimits {
        self.limits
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
            conflicting_nets: None,
            unrouted_nets: None,
            kind: EventKind::PhaseStarted,
        };
        assert_eq!(m_phase.format_label(Some(&board)), "Phase: Plane Fanout");

        let m_iter = EventMeta {
            index: 1,
            phase: RoutePhase::SignalRouting,
            iteration: Some(2),
            net: None,
            conflicting_nets: None,
            unrouted_nets: None,
            kind: EventKind::IterationStarted,
        };
        assert_eq!(m_iter.format_label(Some(&board)), "Signal Routing · Iter 2");

        let m_iter_counts = EventMeta {
            index: 1,
            phase: RoutePhase::SignalRouting,
            iteration: Some(2),
            net: None,
            conflicting_nets: Some(3),
            unrouted_nets: Some(1),
            kind: EventKind::IterationStarted,
        };
        assert_eq!(
            m_iter_counts.format_label(Some(&board)),
            "Signal Routing · Iter 2 · 3 conflicting, 1 unrouted"
        );

        let m_iter_conflicts_only = EventMeta {
            index: 1,
            phase: RoutePhase::SignalRouting,
            iteration: Some(2),
            net: None,
            conflicting_nets: Some(4),
            unrouted_nets: None,
            kind: EventKind::IterationStarted,
        };
        assert_eq!(
            m_iter_conflicts_only.format_label(Some(&board)),
            "Signal Routing · Iter 2 · 4 conflicting"
        );

        let m_iter_unrouted_only = EventMeta {
            index: 1,
            phase: RoutePhase::SignalRouting,
            iteration: Some(1),
            net: None,
            conflicting_nets: None,
            unrouted_nets: Some(5),
            kind: EventKind::IterationStarted,
        };
        assert_eq!(
            m_iter_unrouted_only.format_label(Some(&board)),
            "Signal Routing · Iter 1 · 5 unrouted"
        );

        let m_routed_known = EventMeta {
            index: 2,
            phase: RoutePhase::SignalRouting,
            iteration: Some(2),
            net: Some(NetId(1)),
            conflicting_nets: None,
            unrouted_nets: None,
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
            conflicting_nets: None,
            unrouted_nets: None,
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
            conflicting_nets: None,
            unrouted_nets: None,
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
            conflicting_nets: None,
            unrouted_nets: None,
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
            conflicting_nets: None,
            unrouted_nets: None,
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
            conflicting_nets: None,
            unrouted_nets: None,
            kind: EventKind::PoursUpdated,
        };
        assert_eq!(
            m_pours.format_label(None),
            "Pour Fill · Iter 1 · Pours updated"
        );
    }

    #[test]
    fn iteration_started_preserves_conflict_and_unrouted_counts() {
        let board = sample_board_with_non_contiguous_nets();
        let mut store = TimelineStore::new(&board);
        store.push(RouteEvent::PhaseStarted {
            phase: RoutePhase::SignalRouting,
        });
        store.push(RouteEvent::IterationStarted {
            iteration: 1,
            conflicting_nets: 0,
            unrouted_nets: 3,
        });
        store.push(RouteEvent::IterationStarted {
            iteration: 2,
            conflicting_nets: 2,
            unrouted_nets: 1,
        });
        store.push(RouteEvent::NetRouted {
            net: NetId(7),
            tracks: vec![make_track(NetId(7), 0.0, 2.0)],
            vias: Vec::new(),
        });

        let m0 = store.event_meta(0).unwrap();
        assert_eq!(m0.conflicting_nets, None);
        assert_eq!(m0.unrouted_nets, None);

        let m1 = store.event_meta(1).unwrap();
        assert_eq!(m1.conflicting_nets, Some(0));
        assert_eq!(m1.unrouted_nets, Some(3));
        assert_eq!(
            m1.format_label(Some(&board)),
            "Signal Routing · Iter 1 · 0 conflicting, 3 unrouted"
        );

        let m2 = store.event_meta(2).unwrap();
        assert_eq!(m2.conflicting_nets, Some(2));
        assert_eq!(m2.unrouted_nets, Some(1));
        assert_eq!(
            m2.format_label(Some(&board)),
            "Signal Routing · Iter 2 · 2 conflicting, 1 unrouted"
        );

        let m3 = store.event_meta(3).unwrap();
        assert_eq!(m3.conflicting_nets, None);
        assert_eq!(m3.unrouted_nets, None);
    }

    #[test]
    fn pour_revision_skips_ptr_eq_identical_updates_before_and_after_compaction() {
        let board = sample_board_with_non_contiguous_nets();
        let mut store = TimelineStore::with_limits(&board, TimelineLimits { max_events: 4 });

        let z_top = make_zone(NetId(1), LayerId::TOP, 10.0);
        let z_bot = make_zone(NetId(1), LayerId::BOTTOM, 10.0);
        let z_bot_v2 = make_zone(NetId(1), LayerId::BOTTOM, 14.0);

        // 0: initial pour -> rev 1
        store.push(RouteEvent::PoursUpdated {
            zones: vec![z_top.clone(), z_bot.clone()],
        });
        assert_eq!(store.frame_at(0).pour_revision, 1);
        let first_pours = store.frame_at(0).pours;

        // 1: identical zones via push -> dedup_zones produces ptr_eq slice, rev stays 1
        store.push(RouteEvent::PoursUpdated {
            zones: vec![z_top.clone(), z_bot.clone()],
        });
        assert_eq!(store.len(), 2);
        assert_eq!(store.event_meta(1).unwrap().kind, EventKind::PoursUpdated);
        let f1 = store.frame_at(1);
        assert_eq!(f1.pour_revision, 1);
        assert!(Arc::ptr_eq(&first_pours[0], &f1.pours[0]));
        assert!(Arc::ptr_eq(&first_pours[1], &f1.pours[1]));

        // 2: identical Arc slice via push_deduped_pours -> rev stays 1
        store.push_deduped_pours(first_pours.iter().map(Arc::clone).collect());
        assert_eq!(store.len(), 3);
        assert_eq!(store.frame_at(2).pour_revision, 1);

        // 3: reordered identical zones -> not ptr_eq in order -> rev bumps to 2
        store.push(RouteEvent::PoursUpdated {
            zones: vec![z_bot.clone(), z_top.clone()],
        });
        assert_eq!(store.frame_at(3).pour_revision, 2);

        // 4: push non-pour event to trigger compaction of event 0 (max_events = 4 -> drop 1)
        store.push(RouteEvent::PhaseStarted {
            phase: RoutePhase::PourStitch,
        });
        assert_eq!(store.evicted_count(), 1);
        assert_eq!(store.len(), 4);

        // Push 3 more non-pour events so event 3 (the rev-2 pour) is also folded into baseline,
        // leaving pour_revisions empty while baseline_pours holds rev 2.
        for _ in 0..3 {
            store.push(RouteEvent::PhaseStarted {
                phase: RoutePhase::PourStitch,
            });
        }
        assert!(store.evicted_count() >= 4);
        assert_eq!(store.frame_at(store.len() - 1).pour_revision, 2);
        let baseline_pours = store.frame_at(store.len() - 1).pours;

        // Identical pour after compaction must dedup against baseline_pours and NOT bump rev!
        store.push(RouteEvent::PoursUpdated {
            zones: vec![z_bot, z_top.clone()],
        });
        let after_dup = store.frame_at(store.len() - 1);
        assert_eq!(after_dup.pour_revision, 2);
        assert!(Arc::ptr_eq(&baseline_pours[0], &after_dup.pours[0]));
        assert!(Arc::ptr_eq(&baseline_pours[1], &after_dup.pours[1]));

        // Distinct pour after compaction bumps rev to 3 and reuses unchanged z_top.
        store.push(RouteEvent::PoursUpdated {
            zones: vec![z_bot_v2, z_top],
        });
        let after_change = store.frame_at(store.len() - 1);
        assert_eq!(after_change.pour_revision, 3);
        assert!(!Arc::ptr_eq(&baseline_pours[0], &after_change.pours[0]));
        assert!(Arc::ptr_eq(&baseline_pours[1], &after_change.pours[1]));

        // Clearing pours bumps rev to 4; clearing again stays at 4.
        store.push(RouteEvent::PoursUpdated { zones: Vec::new() });
        let cleared_1 = store.frame_at(store.len() - 1);
        assert_eq!(cleared_1.pour_revision, 4);
        assert!(cleared_1.pours.is_empty());

        store.push(RouteEvent::PoursUpdated { zones: Vec::new() });
        let cleared_2 = store.frame_at(store.len() - 1);
        assert_eq!(cleared_2.pour_revision, 4);
        assert!(cleared_2.pours.is_empty());

        // An empty PoursUpdated as the very first pour event (baseline_pour_revision == 0) still
        // establishes pour_revision 1 rather than matching an absent baseline.
        let mut fresh = TimelineStore::new(&board);
        fresh.push(RouteEvent::PoursUpdated { zones: Vec::new() });
        assert_eq!(fresh.frame_at(0).pour_revision, 1);
        assert!(fresh.frame_at(0).pours.is_empty());
        fresh.push(RouteEvent::PoursUpdated { zones: Vec::new() });
        assert_eq!(fresh.frame_at(1).pour_revision, 1);
    }

    #[test]
    fn limits_constants_clamping_and_quarter_chunk_monotonicity() {
        assert_eq!(TimelineLimits::default(), TimelineLimits::UNBOUNDED);
        assert_eq!(TimelineLimits::DESKTOP.max_events, 16_384);
        assert_eq!(TimelineLimits::WASM.max_events, 4_096);

        let board = sample_board_with_non_contiguous_nets();

        // max_events == 0 clamps to 1 and always retains the latest event.
        let mut clamped = TimelineStore::with_limits(&board, TimelineLimits { max_events: 0 });
        assert_eq!(clamped.limits(), TimelineLimits { max_events: 1 });
        assert_eq!(clamped.evicted_count(), 0);
        assert_eq!(clamped.total_events(), 0);
        for i in 0..5 {
            clamped.push(RouteEvent::IterationStarted {
                iteration: i + 1,
                conflicting_nets: 0,
                unrouted_nets: 1,
            });
            assert_eq!(clamped.len(), 1);
            assert_eq!(clamped.evicted_count(), i as usize);
            assert_eq!(clamped.total_events(), i as usize + 1);
            let meta = clamped.event_meta(0).unwrap();
            assert_eq!(meta.index, i as usize);
            assert_eq!(meta.iteration, Some(i + 1));
            assert_eq!(clamped.event_meta(1), None);
        }

        // Exact 25%-chunk amortized compaction with max_events = 100.
        let mut store = TimelineStore::with_limits(&board, TimelineLimits { max_events: 100 });
        assert_eq!(store.limits(), TimelineLimits { max_events: 100 });

        for i in 0..100 {
            store.push(RouteEvent::PhaseStarted {
                phase: RoutePhase::SignalRouting,
            });
            assert_eq!(store.len(), i + 1);
            assert_eq!(store.evicted_count(), 0);
            assert_eq!(store.total_events(), i + 1);
        }

        // 101st event triggers one 25% compaction: drop_count = 101 / 4 = 25, len = 76.
        store.push(RouteEvent::PhaseStarted {
            phase: RoutePhase::PostOpt,
        });
        assert_eq!(store.evicted_count(), 25);
        assert_eq!(store.len(), 76);
        assert_eq!(store.total_events(), 101);
        assert_eq!(store.event_meta(0).unwrap().index, 25);
        assert_eq!(store.event_meta(75).unwrap().index, 100);
        assert_eq!(store.event_meta(76), None);
        // Compaction with zero locked copper must not materialize an empty baseline chunk.
        assert!(store.frame_at(0).locked.is_empty());

        // Next 24 events refill window back to 100 with zero additional compactions.
        for step in 1..=24 {
            store.push(RouteEvent::PhaseStarted {
                phase: RoutePhase::PostOpt,
            });
            assert_eq!(store.evicted_count(), 25);
            assert_eq!(store.len(), 76 + step);
            assert_eq!(store.total_events(), 101 + step);
        }

        // 126th event triggers second 25% compaction: evicted_count jumps 25 -> 50, len -> 76.
        store.push(RouteEvent::PhaseStarted {
            phase: RoutePhase::PourFill,
        });
        assert_eq!(store.evicted_count(), 50);
        assert_eq!(store.len(), 76);
        assert_eq!(store.total_events(), 126);
        for w in 0..store.len() {
            assert_eq!(store.event_meta(w).unwrap().index, 50 + w);
        }
    }

    #[test]
    fn bounded_compaction_matches_unbounded_copper_fidelity_for_every_retained_frame() {
        let board = sample_board_with_non_contiguous_nets();
        let mut unbounded = TimelineStore::new(&board);
        let mut bounded = TimelineStore::with_limits(&board, TimelineLimits { max_events: 8 });

        let events = vec![
            // 0: PhaseStarted
            RouteEvent::PhaseStarted {
                phase: RoutePhase::PlaneFanout,
            },
            // 1: Locked copper #1 (folded alone first, then merged with #2/#3)
            RouteEvent::LockedCopperAdded {
                tracks: vec![make_track(NetId(1), 0.0, 1.0)],
                vias: Vec::new(),
            },
            // 2: Net 1 routed v1 (will be overwritten inside evicted chunk)
            RouteEvent::NetRouted {
                net: NetId(1),
                tracks: vec![make_track(NetId(1), 1.0, 2.0)],
                vias: Vec::new(),
            },
            // 3: Net 7 routed v1 (persists across multiple compactions untouched)
            RouteEvent::NetRouted {
                net: NetId(7),
                tracks: vec![make_track(NetId(7), 2.0, 5.0)],
                vias: vec![make_via(NetId(7), 5.0)],
            },
            // 4: Net 42 routed v1, then ripped up at 5 before eviction
            RouteEvent::NetRouted {
                net: NetId(42),
                tracks: vec![make_track(NetId(42), 3.0, 6.0)],
                vias: Vec::new(),
            },
            // 5: Net 42 ripped up
            RouteEvent::NetRippedUp { net: NetId(42) },
            // 6: Locked copper #2
            RouteEvent::LockedCopperAdded {
                tracks: Vec::new(),
                vias: vec![make_via(NetId(1), 1.0)],
            },
            // 7: Empty locked chunk (ignored)
            RouteEvent::LockedCopperAdded {
                tracks: Vec::new(),
                vias: Vec::new(),
            },
            // 8: Pour rev 1 (triggers 1st compaction: len 9 > 8 -> drop 2, cutoff 2)
            RouteEvent::PoursUpdated {
                zones: vec![
                    make_zone(NetId(1), LayerId::TOP, 8.0),
                    make_zone(NetId(1), LayerId::BOTTOM, 8.0),
                ],
            },
            // 9: Net 1 routed v2
            RouteEvent::NetRouted {
                net: NetId(1),
                tracks: vec![make_track(NetId(1), 1.0, 9.0)],
                vias: vec![make_via(NetId(1), 9.0)],
            },
            // 10: IterationStarted (triggers 2nd compaction: len 9 > 8 -> drop 2, cutoff 4)
            RouteEvent::IterationStarted {
                iteration: 2,
                conflicting_nets: 1,
                unrouted_nets: 1,
            },
            // 11: Identical pour (deduped, rev stays 1)
            RouteEvent::PoursUpdated {
                zones: vec![
                    make_zone(NetId(1), LayerId::TOP, 8.0),
                    make_zone(NetId(1), LayerId::BOTTOM, 8.0),
                ],
            },
            // 12: Locked copper #3 (triggers 3rd compaction: cutoff 6)
            RouteEvent::LockedCopperAdded {
                tracks: vec![make_track(NetId(1), 9.0, 10.0)],
                vias: vec![make_via(NetId(1), 10.0)],
            },
            // 13: Pour rev 2 (modified bottom zone)
            RouteEvent::PoursUpdated {
                zones: vec![
                    make_zone(NetId(1), LayerId::TOP, 8.0),
                    make_zone(NetId(1), LayerId::BOTTOM, 12.0),
                ],
            },
            // 14: Net 42 re-routed (triggers 4th compaction: cutoff 8, lands right on pour rev 1!)
            RouteEvent::NetRouted {
                net: NetId(42),
                tracks: vec![make_track(NetId(42), 4.0, 11.0)],
                vias: Vec::new(),
            },
            // 15: Net 7 ripped up inside retained window
            RouteEvent::NetRippedUp { net: NetId(7) },
            // 16: Locked copper #4 (triggers 5th compaction: cutoff 10)
            RouteEvent::LockedCopperAdded {
                tracks: Vec::new(),
                vias: vec![make_via(NetId(7), 7.0)],
            },
            // 17: Pour cleared (rev 3)
            RouteEvent::PoursUpdated { zones: Vec::new() },
            // 18: Net 1 ripped up (triggers 6th compaction: cutoff 12)
            RouteEvent::NetRippedUp { net: NetId(1) },
            // 19: Net 7 re-routed
            RouteEvent::NetRouted {
                net: NetId(7),
                tracks: vec![make_track(NetId(7), 0.5, 4.5)],
                vias: Vec::new(),
            },
        ];

        let flatten_locked = |snap: &FrameSnapshot| -> (Vec<Track>, Vec<Via>) {
            let tracks = snap
                .locked
                .iter()
                .flat_map(|c| c.tracks.iter().cloned())
                .collect();
            let vias = snap
                .locked
                .iter()
                .flat_map(|c| c.vias.iter().cloned())
                .collect();
            (tracks, vias)
        };

        for event in events {
            unbounded.push(event.clone());
            bounded.push(event);

            assert_eq!(bounded.total_events(), unbounded.len());
            assert_eq!(bounded.evicted_count() + bounded.len(), unbounded.len());
            assert!(bounded.len() <= 8);

            let evicted = bounded.evicted_count();
            for w in 0..bounded.len() {
                let global = evicted + w;
                assert_eq!(bounded.event_meta(w), unbounded.event_meta(global));
                assert_eq!(bounded.event_meta(w).unwrap().index, global);

                let b_snap = bounded.frame_at(w);
                let u_snap = unbounded.frame_at(global);

                assert_eq!(b_snap.nets, u_snap.nets, "nets mismatch at global {global}");
                assert_eq!(
                    flatten_locked(&b_snap),
                    flatten_locked(&u_snap),
                    "locked mismatch at global {global}"
                );
                assert_eq!(
                    b_snap.pours, u_snap.pours,
                    "pours mismatch at global {global}"
                );
                assert_eq!(
                    b_snap.pour_revision, u_snap.pour_revision,
                    "pour_revision mismatch at global {global}"
                );
            }

            // OOB index clamps to final retained frame; event_meta(len) is None.
            assert_eq!(
                bounded.frame_at(usize::MAX),
                bounded.frame_at(bounded.len() - 1)
            );
            assert_eq!(bounded.event_meta(bounded.len()), None);
        }

        assert!(bounded.evicted_count() >= 12);
    }

    #[test]
    fn compaction_releases_unreferenced_arcs_and_preserves_external_snapshot_cow() {
        let board = sample_board_with_non_contiguous_nets();
        let mut store = TimelineStore::with_limits(&board, TimelineLimits { max_events: 4 });

        // 0: Net 1 v0 + Pour v0 + Locked #0
        store.push(RouteEvent::NetRouted {
            net: NetId(1),
            tracks: vec![make_track(NetId(1), 0.0, 1.0)],
            vias: Vec::new(),
        });
        let weak_net_v0 = Arc::downgrade(&store.frame_at(0).nets[0]);

        // 1: Net 1 v1 (supersedes v0 right at cutoff == 1!)
        store.push(RouteEvent::NetRouted {
            net: NetId(1),
            tracks: vec![make_track(NetId(1), 0.0, 2.0)],
            vias: Vec::new(),
        });
        let weak_net_v1 = Arc::downgrade(&store.frame_at(1).nets[0]);

        // 2: Pour v0
        store.push(RouteEvent::PoursUpdated {
            zones: vec![make_zone(NetId(1), LayerId::TOP, 5.0)],
        });
        let weak_pour_v0 = Arc::downgrade(&store.frame_at(2).pours[0]);

        // 3: Locked #0
        store.push(RouteEvent::LockedCopperAdded {
            tracks: vec![make_track(NetId(7), 1.0, 2.0)],
            vias: Vec::new(),
        });
        let weak_locked_0 = Arc::downgrade(&store.frame_at(3).locked[0]);

        assert!(weak_net_v0.upgrade().is_some());
        assert!(weak_net_v1.upgrade().is_some());
        assert!(weak_pour_v0.upgrade().is_some());
        assert!(weak_locked_0.upgrade().is_some());

        // 4: Push event -> compaction drops idx 0 (cutoff = 1).
        // Net 1 v1 sits right on cutoff == 1, so v0 is shadowed and MUST be dropped immediately!
        store.push(RouteEvent::PoursUpdated {
            zones: vec![make_zone(NetId(1), LayerId::TOP, 9.0)],
        });
        assert_eq!(store.evicted_count(), 1);
        assert!(
            weak_net_v0.upgrade().is_none(),
            "shadowed evicted NetCopper Arc must be dropped"
        );
        assert!(weak_net_v1.upgrade().is_some());

        // 5..7: Push Locked #1 and two filler events to evict idx 1, 2, 3 (cutoff -> 4).
        // Hold an external snapshot of Locked #0 before Locked #1 merges into baseline_locked
        // to verify Arc::make_mut copy-on-write safety.
        store.push(RouteEvent::LockedCopperAdded {
            tracks: vec![make_track(NetId(7), 2.0, 3.0)],
            vias: Vec::new(),
        });
        // cutoff is now 2 (idx 1 folded into baseline_nets -> v1 still alive)
        assert!(weak_net_v1.upgrade().is_some());

        store.push(RouteEvent::NetRippedUp { net: NetId(1) });
        // cutoff is now 3 (idx 2 pour v0 evicted, and idx 4 pour v1 is still retained;
        // pour v0 is folded into baseline_pours until idx 4 reaches cutoff)
        assert!(weak_pour_v0.upgrade().is_some());

        // Next push advances cutoff to 4: idx 3 (Locked #0) moves into baseline_locked, and
        // pour v1 sits right on cutoff == 4 so baseline_pours folds pour v1 and drops pour v0!
        store.push(RouteEvent::PhaseStarted {
            phase: RoutePhase::PostOpt,
        });
        assert_eq!(store.evicted_count(), 4);
        assert!(
            weak_pour_v0.upgrade().is_none(),
            "shadowed baseline pour Arc must be dropped when retained pour sits on cutoff"
        );
        assert_eq!(store.frame_at(0).pour_revision, 2);

        // Hold an external snapshot referencing baseline_locked (containing only Locked #0).
        let external_snap = store.frame_at(0);
        assert_eq!(external_snap.locked.len(), 1);
        assert_eq!(external_snap.locked[0].tracks.len(), 1);

        // Advance cutoff to 5: Locked #1 sits right on cutoff == 5 and folds into baseline_locked
        // via CoW merge (so store's frame has 1 merged locked chunk while external_snap retains 1 track).
        store.push(RouteEvent::PhaseStarted {
            phase: RoutePhase::PostOpt,
        }); // cutoff 5 -> Locked #1 (idx 5 == cutoff) merges into baseline_locked via CoW
        assert_eq!(store.evicted_count(), 5);
        assert_eq!(external_snap.locked[0].tracks.len(), 1);
        let at_cutoff_5 = store.frame_at(0);
        assert_eq!(at_cutoff_5.locked.len(), 1);
        assert_eq!(at_cutoff_5.locked[0].tracks.len(), 2);
        drop(at_cutoff_5);

        // Advance cutoff to 6: Net 1 rip-up (idx 6 == cutoff) folds None into baseline_nets,
        // releasing the store's reference to Net 1 v1!
        store.push(RouteEvent::PhaseStarted {
            phase: RoutePhase::PostOpt,
        }); // cutoff 6 -> Net 1 rip-up folds None into baseline_nets, releasing v1!
        assert_eq!(store.evicted_count(), 6);

        // The store released its reference to Net 1 v1; only `external_snap` still holds it.
        assert_eq!(weak_net_v1.strong_count(), 1);
        // External snapshot still has only Locked #0 (not mutated by CoW merge).
        assert_eq!(external_snap.locked[0].tracks.len(), 1);
        // Store's current frame has both Locked #0 and Locked #1 merged in baseline_locked,
        // and Net 1 is absent after rip-up.
        let latest = store.frame_at(store.len() - 1);
        assert!(latest.nets.is_empty());
        assert_eq!(latest.locked.len(), 1);
        assert_eq!(latest.locked[0].tracks.len(), 2);

        // Once external_snap drops, both Net 1 v1 and the pre-merge Locked #0 Arc are freed.
        drop(external_snap);
        assert!(
            weak_net_v1.upgrade().is_none(),
            "ripped-up baseline NetCopper Arc must be dropped once external snapshot drops"
        );
        assert!(
            weak_locked_0.upgrade().is_none(),
            "original pre-merge locked Arc must be dropped once external snapshot drops"
        );
    }

    #[test]
    fn multi_chunk_locked_compaction_merges_shared_and_owned_chunks() {
        let board = sample_board_with_non_contiguous_nets();
        // max_events = 8 -> 9th push drops 9 / 4 = 2 events (indices 0 and 1) in one pass!
        let mut store = TimelineStore::with_limits(&board, TimelineLimits { max_events: 8 });

        let t0 = make_track(NetId(1), 0.0, 1.0);
        let v0 = make_via(NetId(1), 1.0);
        let t1 = make_track(NetId(7), 2.0, 3.0);
        let v1 = make_via(NetId(7), 3.0);

        store.push(RouteEvent::LockedCopperAdded {
            tracks: vec![t0.clone()],
            vias: vec![v0.clone()],
        }); // 0
        store.push(RouteEvent::LockedCopperAdded {
            tracks: vec![t1.clone()],
            vias: vec![v1.clone()],
        }); // 1

        // Hold an external snapshot referencing chunk 0 (forces Err(shared) path in Arc::try_unwrap)
        // while chunk 1 remains uniquely owned (forces Ok(owned) path).
        let held_chunk_0 = store.frame_at(0);
        let weak_chunk_0 = Arc::downgrade(&held_chunk_0.locked[0]);
        let weak_chunk_1 = Arc::downgrade(&store.frame_at(1).locked[1]);

        for _ in 2..=8 {
            store.push(RouteEvent::PhaseStarted {
                phase: RoutePhase::SignalRouting,
            });
        }
        assert_eq!(store.evicted_count(), 2);
        assert_eq!(store.len(), 7);

        // Chunk 1 was uniquely owned and folded into baseline_locked -> its old Arc dropped.
        assert!(weak_chunk_1.upgrade().is_none());
        // Chunk 0 is only held by `held_chunk_0` and was NOT mutated.
        assert_eq!(weak_chunk_0.strong_count(), 1);
        assert_eq!(held_chunk_0.locked[0].tracks, vec![t0.clone()]);
        assert_eq!(held_chunk_0.locked[0].vias, vec![v0.clone()]);

        // Every retained frame now sees a single merged baseline locked chunk with both tracks/vias.
        let snap = store.frame_at(0);
        assert_eq!(snap.locked.len(), 1);
        assert_eq!(snap.locked[0].tracks, vec![t0, t1]);
        assert_eq!(snap.locked[0].vias, vec![v0, v1]);

        drop(held_chunk_0);
        assert!(weak_chunk_0.upgrade().is_none());
    }
}
