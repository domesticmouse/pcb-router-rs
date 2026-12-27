//! Opt-in routing observation seam for live progress reporting and cooperative cancellation.

use std::ops::ControlFlow;

use crate::ids::NetId;
use crate::solution::{FilledZone, Track, Via};

/// High-level execution stage emitted during a routing or pour-pipeline run.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum RoutePhase {
    /// Pre-route **Plane Fanout** generating immutable fanout stubs and vias.
    PlaneFanout,
    /// Core signal routing (PathFinder negotiation and net routing).
    SignalRouting,
    /// Post-routing geometry optimization (`post_opt`) and canonicalization.
    PostOpt,
    /// Copper pour polygon-boolean filling and dead-copper pruning.
    PourFill,
    /// Pour stitching via placement (including optional EMI stitching).
    PourStitch,
    /// Stranded-pad recovery (Tier 1 dog-bone, Tier 2 pour-aware, Tier 3 bounded rip-up).
    StrandedRecovery,
}

/// Incremental routing event delivered to a [`RouteObserver`].
///
/// Completion is represented by the synchronous `Result<RouteOutput, RouteError>` return value
/// rather than a `Finished` event, avoiding duplicate completion signals when a pipeline invokes
/// an inner router multiple times.
#[derive(Clone, Debug, PartialEq)]
pub enum RouteEvent {
    /// A new routing or pour-pipeline stage has started.
    PhaseStarted {
        /// The stage that is starting.
        phase: RoutePhase,
    },
    /// A PathFinder iteration has started.
    IterationStarted {
        /// 1-based PathFinder iteration number.
        iteration: u32,
        /// Number of nets currently participating in a conflict.
        conflicting_nets: usize,
        /// Number of nets that currently have unrouted connections.
        unrouted_nets: usize,
    },
    /// A net's mutable routed copper has been updated or newly routed.
    NetRouted {
        /// Electrical net whose copper was updated.
        net: NetId,
        /// Complete current mutable tracks for `net` (excluding immutable locked copper).
        tracks: Vec<Track>,
        /// Complete current mutable vias for `net` (excluding immutable locked copper).
        vias: Vec<Via>,
    },
    /// A net's mutable routed copper was ripped up prior to rerouting.
    NetRippedUp {
        /// Electrical net whose mutable copper was removed.
        net: NetId,
    },
    /// Immutable locked copper was added (plane fanout stubs, stitching vias, Tier 1 dog-bone stubs).
    LockedCopperAdded {
        /// Newly added immutable tracks.
        tracks: Vec<Track>,
        /// Newly added immutable vias.
        vias: Vec<Via>,
    },
    /// Filled copper pour zones were computed or incrementally updated.
    PoursUpdated {
        /// Full current set of filled copper zones across the board.
        zones: Vec<FilledZone>,
    },
}

/// Opt-in observer passed to [`crate::SeededRouter::route_seeded_observed`] and pipeline entry points.
///
/// Decoupling [`RouteObserver::wants_events`] and [`RouteObserver::is_cancelled`] from
/// [`RouteObserver::on_event`] allows speculative sub-calls (such as pour-pipeline recovery
/// attempts) to poll cancellation without constructing or cloning event geometry.
pub trait RouteObserver {
    /// Receive an incremental routing event.
    ///
    /// Returning [`ControlFlow::Break`] requests cooperative cancellation of the active run.
    fn on_event(&mut self, event: RouteEvent) -> ControlFlow<()>;

    /// Returns `true` when the observer wants [`RouteEvent`]s constructed and delivered.
    ///
    /// When `false`, engines skip event construction and geometry cloning while still polling
    /// [`RouteObserver::is_cancelled`] at net, iteration, and stage boundaries.
    fn wants_events(&self) -> bool {
        true
    }

    /// Returns `true` when the caller has requested cooperative cancellation.
    fn is_cancelled(&self) -> bool {
        false
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use crate::geom::Point;
    use crate::ids::LayerId;
    use crate::solution::FilledZoneKind;
    use crate::units::Nm;

    use super::*;

    struct TestObserver {
        events: Vec<RouteEvent>,
        cancel_after: usize,
        cancelled: bool,
    }

    impl TestObserver {
        fn new(cancel_after: usize) -> Self {
            Self {
                events: Vec::new(),
                cancel_after,
                cancelled: false,
            }
        }
    }

    impl RouteObserver for TestObserver {
        fn on_event(&mut self, event: RouteEvent) -> ControlFlow<()> {
            self.events.push(event);
            if self.events.len() >= self.cancel_after {
                self.cancelled = true;
                ControlFlow::Break(())
            } else {
                ControlFlow::Continue(())
            }
        }

        fn is_cancelled(&self) -> bool {
            self.cancelled
        }
    }

    struct DefaultObserver;

    impl RouteObserver for DefaultObserver {
        fn on_event(&mut self, _event: RouteEvent) -> ControlFlow<()> {
            ControlFlow::Continue(())
        }
    }

    #[test]
    fn route_phase_traits_work() {
        let phases = [
            RoutePhase::PlaneFanout,
            RoutePhase::SignalRouting,
            RoutePhase::PostOpt,
            RoutePhase::PourFill,
            RoutePhase::PourStitch,
            RoutePhase::StrandedRecovery,
        ];
        let mut set = HashSet::new();
        for p in phases {
            let copied = p;
            let cloned = p;
            assert_eq!(copied, cloned);
            assert!(!format!("{p:?}").is_empty());
            assert!(set.insert(p));
        }
        assert_eq!(set.len(), 6);
    }

    #[test]
    fn route_event_traits_work() {
        let track = Track {
            net: NetId(1),
            layer: LayerId(0),
            start: Point::mm(0.0, 0.0),
            end: Point::mm(1.0, 0.0),
            width: Nm::from_um(200),
        };
        let via = Via {
            net: NetId(1),
            position: Point::mm(1.0, 0.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
        };
        let zone = FilledZone {
            net: NetId(1),
            layer: LayerId(1),
            kind: FilledZoneKind::Pour,
            clearance: None,
            polygons: Vec::new(),
        };

        let events = vec![
            RouteEvent::PhaseStarted {
                phase: RoutePhase::SignalRouting,
            },
            RouteEvent::IterationStarted {
                iteration: 1,
                conflicting_nets: 2,
                unrouted_nets: 3,
            },
            RouteEvent::NetRouted {
                net: NetId(1),
                tracks: vec![track.clone()],
                vias: vec![via.clone()],
            },
            RouteEvent::NetRippedUp { net: NetId(1) },
            RouteEvent::LockedCopperAdded {
                tracks: vec![track],
                vias: vec![via],
            },
            RouteEvent::PoursUpdated { zones: vec![zone] },
        ];

        for ev in &events {
            let cloned = ev.clone();
            assert_eq!(ev, &cloned);
            assert!(!format!("{ev:?}").is_empty());
        }
        assert_ne!(events[0], events[1]);
    }

    #[test]
    fn route_observer_defaults_and_cancellation_flow() {
        let mut default_obs = DefaultObserver;
        assert!(default_obs.wants_events());
        assert!(!default_obs.is_cancelled());
        assert_eq!(
            default_obs.on_event(RouteEvent::PhaseStarted {
                phase: RoutePhase::PlaneFanout,
            }),
            ControlFlow::Continue(())
        );

        let mut obs = TestObserver::new(2);
        assert!(obs.wants_events());
        assert!(!obs.is_cancelled());
        assert_eq!(
            obs.on_event(RouteEvent::PhaseStarted {
                phase: RoutePhase::SignalRouting,
            }),
            ControlFlow::Continue(())
        );
        assert!(!obs.is_cancelled());
        assert_eq!(
            obs.on_event(RouteEvent::NetRippedUp { net: NetId(1) }),
            ControlFlow::Break(())
        );
        assert!(obs.is_cancelled());
        assert_eq!(obs.events.len(), 2);
    }
}
