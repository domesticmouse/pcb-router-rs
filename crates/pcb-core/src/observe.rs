//! Opt-in routing observation seam for live progress reporting and cooperative cancellation.

use std::ops::ControlFlow;

use crate::ids::NetId;
use crate::router::RouteError;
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

/// Return `Err(RouteError::Cancelled)` when `observer` has requested cooperative cancellation.
#[inline]
pub fn check_cancelled(observer: &Option<&mut (dyn RouteObserver + '_)>) -> Result<(), RouteError> {
    if observer.as_deref().is_some_and(RouteObserver::is_cancelled) {
        return Err(RouteError::Cancelled);
    }
    Ok(())
}

/// Return `true` when `observer` is present and wants incremental [`RouteEvent`]s constructed.
#[inline]
pub fn wants_events(observer: &Option<&mut (dyn RouteObserver + '_)>) -> bool {
    observer.as_deref().is_some_and(RouteObserver::wants_events)
}

/// Deliver `event` to `observer` when present, translating [`ControlFlow::Break`] into
/// [`RouteError::Cancelled`].
#[inline]
pub fn emit_event(
    observer: &mut Option<&mut (dyn RouteObserver + '_)>,
    event: RouteEvent,
) -> Result<(), RouteError> {
    if let Some(obs) = observer.as_deref_mut()
        && obs.on_event(event).is_break()
    {
        return Err(RouteError::Cancelled);
    }
    Ok(())
}

/// Exact multiset key for diffing emitted [`Track`] copper across incremental observer updates.
pub type TrackMultiKey = (u32, u8, i64, i64, i64, i64, i64);

/// Exact multiset key for diffing emitted [`Via`] copper across incremental observer updates.
pub type ViaMultiKey = (u32, i64, i64, i64, i64, u8, u8);

/// Build the exact [`TrackMultiKey`] identifying `track` for multiset locked-copper diffing.
#[inline]
pub const fn track_multi_key(track: &Track) -> TrackMultiKey {
    (
        track.net.0,
        track.layer.0,
        track.start.x.0,
        track.start.y.0,
        track.end.x.0,
        track.end.y.0,
        track.width.0,
    )
}

/// Build the exact [`ViaMultiKey`] identifying `via` for multiset locked-copper diffing.
#[inline]
pub const fn via_multi_key(via: &Via) -> ViaMultiKey {
    (
        via.net.0,
        via.position.x.0,
        via.position.y.0,
        via.diameter.0,
        via.drill.0,
        via.start_layer.0,
        via.end_layer.0,
    )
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
            protection: None,
            kind: crate::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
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

    #[test]
    fn observer_helpers_cover_none_silent_and_cancellation() {
        let mut none_obs: Option<&mut (dyn RouteObserver + '_)> = None;
        assert!(check_cancelled(&none_obs).is_ok());
        assert!(!wants_events(&none_obs));
        assert!(
            emit_event(
                &mut none_obs,
                RouteEvent::PhaseStarted {
                    phase: RoutePhase::SignalRouting,
                },
            )
            .is_ok()
        );

        struct SilentObserver {
            cancelled: bool,
        }
        impl RouteObserver for SilentObserver {
            fn on_event(&mut self, _event: RouteEvent) -> ControlFlow<()> {
                ControlFlow::Continue(())
            }
            fn wants_events(&self) -> bool {
                false
            }
            fn is_cancelled(&self) -> bool {
                self.cancelled
            }
        }

        let mut silent = SilentObserver { cancelled: false };
        {
            let obs: Option<&mut (dyn RouteObserver + '_)> = Some(&mut silent);
            assert!(!wants_events(&obs));
            assert!(check_cancelled(&obs).is_ok());
        }
        silent.cancelled = true;
        {
            let obs: Option<&mut (dyn RouteObserver + '_)> = Some(&mut silent);
            assert_eq!(check_cancelled(&obs), Err(RouteError::Cancelled));
        }

        let mut canceling = TestObserver::new(1);
        {
            let mut obs: Option<&mut (dyn RouteObserver + '_)> = Some(&mut canceling);
            assert!(wants_events(&obs));
            assert!(check_cancelled(&obs).is_ok());
            assert_eq!(
                emit_event(
                    &mut obs,
                    RouteEvent::PhaseStarted {
                        phase: RoutePhase::PostOpt,
                    },
                ),
                Err(RouteError::Cancelled)
            );
            assert_eq!(check_cancelled(&obs), Err(RouteError::Cancelled));
        }
        assert_eq!(canceling.events.len(), 1);
    }

    #[test]
    fn track_and_via_multi_keys_distinguish_all_fields() {
        let track = Track {
            net: NetId(3),
            layer: LayerId(1),
            start: Point::nm(10, 20),
            end: Point::nm(30, 40),
            width: Nm(250_000),
        };
        let expected_track: TrackMultiKey = (3, 1, 10, 20, 30, 40, 250_000);
        assert_eq!(track_multi_key(&track), expected_track);

        let via = Via {
            net: NetId(4),
            position: Point::nm(100, 200),
            diameter: Nm(600_000),
            drill: Nm(300_000),
            start_layer: LayerId(0),
            end_layer: LayerId(3),
            protection: None,
            kind: crate::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        };
        let expected_via: ViaMultiKey = (4, 100, 200, 600_000, 300_000, 0, 3);
        assert_eq!(via_multi_key(&via), expected_via);
    }
}
