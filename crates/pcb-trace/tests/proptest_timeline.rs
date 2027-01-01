//! Property-based tests for `pcb-trace` comparing bounded rolling-window
//! `TimelineStore::with_limits` against unbounded `TimelineStore::new` over
//! arbitrary sequences of all `RouteEvent` variants and `push_deduped_pours`.
//!
//! All tests use the `prop_trace_` prefix so they can be targeted or filtered
//! selectively (e.g. under `cargo-mutants`).

use std::sync::Arc;

use pcb_core::{
    Board, FilledPolygon, FilledZone, FilledZoneKind, LayerId, Net, NetId, Nm, Point, Polygon,
    Rect, RouteEvent, RoutePhase, Track, Via,
};
use pcb_trace::{FrameSnapshot, NetCopper, TimelineLimits, TimelineStore};
use proptest::prelude::*;

/// Non-contiguous `NetId`s declared on the test board.
const KNOWN_NETS: [NetId; 4] = [NetId(1), NetId(7), NetId(42), NetId(100)];
/// `NetId`s intentionally absent from `board.nets` (including unnetted `NetId(0)`).
const UNKNOWN_NETS: [NetId; 3] = [NetId(0), NetId(99), NetId(999)];

fn board_with_non_contiguous_nets() -> Board {
    let mut board = Board::builder("prop_trace", Rect::from_mm(0.0, 0.0, 30.0, 30.0)).build();
    board.nets = vec![
        Net::new(NetId(1), "GND"),
        Net::new(NetId(7), "SIG_A"),
        Net::new(NetId(42), "SIG_B"),
        Net::new(NetId(100), "VCC"),
    ];
    board
}

fn make_track(net: NetId, seed: u16) -> Track {
    let x0 = f64::from(seed % 20) + 1.0;
    let y0 = f64::from((seed / 20) % 20) + 1.0;
    Track {
        net,
        layer: if seed % 2 == 0 {
            LayerId::TOP
        } else {
            LayerId::BOTTOM
        },
        start: Point::mm(x0, y0),
        end: Point::mm(x0 + 2.0, y0 + 1.0),
        width: Nm::from_um(200),
    }
}

fn make_via(net: NetId, seed: u16) -> Via {
    let x = f64::from(seed % 20) + 1.5;
    let y = f64::from((seed / 20) % 20) + 1.5;
    Via::standard(
        net,
        Point::mm(x, y),
        Nm::from_um(600),
        Nm::from_um(300),
        LayerId::TOP,
        LayerId::BOTTOM,
    )
}

fn make_zone_pool() -> Vec<Arc<FilledZone>> {
    let specs = [
        (NetId(1), LayerId::TOP, 5.0),
        (NetId(1), LayerId::BOTTOM, 10.0),
        (NetId(42), LayerId::TOP, 12.0),
        (NetId(100), LayerId::BOTTOM, 15.0),
    ];
    specs
        .into_iter()
        .map(|(net, layer, x_max)| {
            Arc::new(FilledZone {
                net,
                layer,
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::from_rect(Rect::from_mm(
                    1.0, 1.0, x_max, 8.0,
                )))],
            })
        })
        .collect()
}

#[derive(Clone, Debug)]
enum TimelineOp {
    PhaseStarted(RoutePhase),
    IterationStarted {
        iteration: u32,
        conflicting_nets: usize,
        unrouted_nets: usize,
    },
    NetRouted {
        net: NetId,
        track_seeds: Vec<u16>,
        via_seeds: Vec<u16>,
    },
    NetRippedUp(NetId),
    LockedCopperAdded {
        net: NetId,
        track_seeds: Vec<u16>,
        via_seeds: Vec<u16>,
    },
    PoursUpdated {
        zone_indices: Vec<usize>,
    },
    PushDedupedPours {
        zone_indices: Vec<usize>,
        fresh_alloc: bool,
    },
}

fn arb_phase() -> impl Strategy<Value = RoutePhase> {
    prop_oneof![
        Just(RoutePhase::PlaneFanout),
        Just(RoutePhase::SignalRouting),
        Just(RoutePhase::PostOpt),
        Just(RoutePhase::PourFill),
        Just(RoutePhase::PourStitch),
        Just(RoutePhase::StrandedRecovery),
    ]
}

fn arb_net_id() -> impl Strategy<Value = NetId> {
    prop_oneof![
        3 => proptest::sample::select(KNOWN_NETS.to_vec()),
        1 => proptest::sample::select(UNKNOWN_NETS.to_vec()),
    ]
}

fn arb_timeline_op() -> impl Strategy<Value = TimelineOp> {
    prop_oneof![
        1 => arb_phase().prop_map(TimelineOp::PhaseStarted),
        1 => (1u32..=20, 0usize..=10, 0usize..=10).prop_map(
            |(iteration, conflicting_nets, unrouted_nets)| TimelineOp::IterationStarted {
                iteration,
                conflicting_nets,
                unrouted_nets,
            },
        ),
        3 => (
            arb_net_id(),
            prop::collection::vec(any::<u16>(), 0..=3),
            prop::collection::vec(any::<u16>(), 0..=2),
        )
            .prop_map(|(net, track_seeds, via_seeds)| TimelineOp::NetRouted {
                net,
                track_seeds,
                via_seeds,
            }),
        2 => arb_net_id().prop_map(TimelineOp::NetRippedUp),
        2 => (
            arb_net_id(),
            prop::collection::vec(any::<u16>(), 0..=2),
            prop::collection::vec(any::<u16>(), 0..=2),
        )
            .prop_map(|(net, track_seeds, via_seeds)| TimelineOp::LockedCopperAdded {
                net,
                track_seeds,
                via_seeds,
            }),
        2 => prop::collection::vec(0usize..4, 0..=3)
            .prop_map(|zone_indices| TimelineOp::PoursUpdated { zone_indices }),
        2 => (prop::collection::vec(0usize..4, 0..=3), any::<bool>()).prop_map(
            |(zone_indices, fresh_alloc)| TimelineOp::PushDedupedPours {
                zone_indices,
                fresh_alloc,
            },
        ),
    ]
}

fn apply_op_pair(
    bounded: &mut TimelineStore,
    unbounded: &mut TimelineStore,
    op: &TimelineOp,
    zone_pool: &[Arc<FilledZone>],
) {
    match op {
        TimelineOp::PhaseStarted(phase) => {
            bounded.push(RouteEvent::PhaseStarted { phase: *phase });
            unbounded.push(RouteEvent::PhaseStarted { phase: *phase });
        }
        TimelineOp::IterationStarted {
            iteration,
            conflicting_nets,
            unrouted_nets,
        } => {
            let ev = RouteEvent::IterationStarted {
                iteration: *iteration,
                conflicting_nets: *conflicting_nets,
                unrouted_nets: *unrouted_nets,
            };
            bounded.push(ev.clone());
            unbounded.push(ev);
        }
        TimelineOp::NetRouted {
            net,
            track_seeds,
            via_seeds,
        } => {
            let tracks: Vec<Track> = track_seeds.iter().map(|&s| make_track(*net, s)).collect();
            let vias: Vec<Via> = via_seeds.iter().map(|&s| make_via(*net, s)).collect();
            bounded.push(RouteEvent::NetRouted {
                net: *net,
                tracks: tracks.clone(),
                vias: vias.clone(),
            });
            unbounded.push(RouteEvent::NetRouted {
                net: *net,
                tracks,
                vias,
            });
        }
        TimelineOp::NetRippedUp(net) => {
            bounded.push(RouteEvent::NetRippedUp { net: *net });
            unbounded.push(RouteEvent::NetRippedUp { net: *net });
        }
        TimelineOp::LockedCopperAdded {
            net,
            track_seeds,
            via_seeds,
        } => {
            let tracks: Vec<Track> = track_seeds.iter().map(|&s| make_track(*net, s)).collect();
            let vias: Vec<Via> = via_seeds.iter().map(|&s| make_via(*net, s)).collect();
            bounded.push(RouteEvent::LockedCopperAdded {
                tracks: tracks.clone(),
                vias: vias.clone(),
            });
            unbounded.push(RouteEvent::LockedCopperAdded { tracks, vias });
        }
        TimelineOp::PoursUpdated { zone_indices } => {
            let zones: Vec<FilledZone> = zone_indices
                .iter()
                .map(|&idx| (*zone_pool[idx]).clone())
                .collect();
            bounded.push(RouteEvent::PoursUpdated {
                zones: zones.clone(),
            });
            unbounded.push(RouteEvent::PoursUpdated { zones });
        }
        TimelineOp::PushDedupedPours {
            zone_indices,
            fresh_alloc,
        } => {
            // Allocate once when `fresh_alloc` is true so both stores observe identical
            // `Arc` pointers (matching a real worker sharing a deduplicated pour batch).
            let batch: Vec<Arc<FilledZone>> = zone_indices
                .iter()
                .map(|&idx| {
                    if *fresh_alloc {
                        Arc::new((*zone_pool[idx]).clone())
                    } else {
                        Arc::clone(&zone_pool[idx])
                    }
                })
                .collect();
            bounded.push_deduped_pours(batch.clone());
            unbounded.push_deduped_pours(batch);
        }
    }
}

fn flatten_locked(chunks: &[Arc<NetCopper>]) -> (Vec<Track>, Vec<Via>) {
    let mut tracks = Vec::new();
    let mut vias = Vec::new();
    for chunk in chunks {
        tracks.extend(chunk.tracks.iter().cloned());
        vias.extend(chunk.vias.iter().cloned());
    }
    (tracks, vias)
}

proptest! {
    #[test]
    fn prop_trace_bounded_matches_unbounded(
        max_events in 0usize..=32,
        ops in prop::collection::vec(arb_timeline_op(), 0..=80),
    ) {
        let board = board_with_non_contiguous_nets();
        let zone_pool = make_zone_pool();

        let mut bounded = TimelineStore::with_limits(&board, TimelineLimits { max_events });
        let mut unbounded = TimelineStore::new(&board);

        let effective_max = max_events.max(1);
        prop_assert_eq!(bounded.limits().max_events, effective_max);
        prop_assert!(bounded.is_empty());
        prop_assert_eq!(bounded.frame_at(0), FrameSnapshot::default());
        prop_assert_eq!(bounded.frame_at(usize::MAX), FrameSnapshot::default());

        for op in &ops {
            apply_op_pair(&mut bounded, &mut unbounded, op, &zone_pool);

            let evicted = bounded.evicted_count();
            prop_assert_eq!(bounded.total_events(), evicted + bounded.len());
            prop_assert_eq!(bounded.total_events(), unbounded.total_events());
            prop_assert!(bounded.len() <= effective_max);
            prop_assert!(!bounded.is_empty());
            prop_assert_eq!(bounded.event_meta(bounded.len()), None);

            for i in 0..bounded.len() {
                let global_idx = evicted + i;
                prop_assert_eq!(bounded.event_meta(i), unbounded.event_meta(global_idx));

                let b_frame = bounded.frame_at(i);
                let u_frame = unbounded.frame_at(global_idx);

                prop_assert_eq!(&b_frame.nets, &u_frame.nets);
                prop_assert_eq!(&b_frame.pours, &u_frame.pours);
                prop_assert_eq!(b_frame.pour_revision, u_frame.pour_revision);
                prop_assert_eq!(
                    flatten_locked(&b_frame.locked),
                    flatten_locked(&u_frame.locked)
                );
            }

            let last_frame = bounded.frame_at(bounded.len() - 1);
            prop_assert_eq!(bounded.frame_at(usize::MAX), last_frame);
        }
    }
}
