use std::ops::ControlFlow;

use pcb_core::{
    Board, LayerId, Nm, Point, Rect, RouteError, RouteEvent, RouteObserver, RouteSeed,
    SeededRouter, Track, Via,
};
use pcb_harness::scenarios;
use pcb_router_grid::{GridConfig, GridRouter};
use pcb_trace::{EventKind, FrameSnapshot, RecordingObserver, TimelineStore};

type TrackKey = (u32, u8, i64, i64, i64, i64, i64);
type ViaKey = (u32, i64, i64, i64, i64, u8, u8);

fn track_key(t: &Track) -> TrackKey {
    (
        t.net.0,
        t.layer.0,
        t.start.x.0,
        t.start.y.0,
        t.end.x.0,
        t.end.y.0,
        t.width.0,
    )
}

fn via_key(v: &Via) -> ViaKey {
    (
        v.net.0,
        v.position.x.0,
        v.position.y.0,
        v.diameter.0,
        v.drill.0,
        v.start_layer.0,
        v.end_layer.0,
    )
}

fn snapshot_copper_keys(
    snap: &FrameSnapshot,
    locked_tracks: &[Track],
    locked_vias: &[Via],
) -> (Vec<TrackKey>, Vec<ViaKey>) {
    let mut tracks: Vec<TrackKey> = snap
        .nets
        .iter()
        .chain(snap.locked.iter())
        .flat_map(|c| c.tracks.iter().map(track_key))
        .chain(locked_tracks.iter().map(track_key))
        .collect();
    let mut vias: Vec<ViaKey> = snap
        .nets
        .iter()
        .chain(snap.locked.iter())
        .flat_map(|c| c.vias.iter().map(via_key))
        .chain(locked_vias.iter().map(via_key))
        .collect();
    tracks.sort_unstable();
    vias.sort_unstable();
    (tracks, vias)
}

fn solution_copper_keys(tracks: &[Track], vias: &[Via]) -> (Vec<TrackKey>, Vec<ViaKey>) {
    let mut tk: Vec<TrackKey> = tracks.iter().map(track_key).collect();
    let mut vk: Vec<ViaKey> = vias.iter().map(via_key).collect();
    tk.sort_unstable();
    vk.sort_unstable();
    (tk, vk)
}

#[test]
fn grid_observed_matches_unobserved_and_final_frame_multiset() {
    let router = GridRouter::new(GridConfig {
        emit_debug_overlay: false,
        ..Default::default()
    });
    let all = scenarios::all_scenarios();
    let crossing = all
        .iter()
        .find(|s| s.id == "crossing_pair")
        .expect("crossing_pair scenario exists");

    let unobserved = router
        .route_seeded(&crossing.board, &RouteSeed::default())
        .expect("unobserved route succeeds");

    let mut store = TimelineStore::new(&crossing.board);
    let observed = {
        let mut obs = RecordingObserver::new(&mut store);
        router
            .route_seeded_observed(&crossing.board, &RouteSeed::default(), Some(&mut obs))
            .expect("observed route succeeds")
    };

    assert_eq!(observed.solution, unobserved.solution);
    assert!(!store.is_empty());

    let final_snap = store.frame_at(store.len() - 1);
    assert_eq!(
        snapshot_copper_keys(&final_snap, &[], &[]),
        solution_copper_keys(&observed.solution.tracks, &observed.solution.vias)
    );
}

#[test]
fn grid_warm_start_emits_seeded_geometry_verbatim_without_locked_copper() {
    let mut b = Board::builder("grid_warm_start", Rect::from_mm(0.0, 0.0, 14.0, 10.0)).layers(2);
    let n1 = b.add_net("N1");
    let n2 = b.add_net("N2");
    b.add_smd_circle_pad(
        "A1",
        Point::mm(2.0, 3.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "A2",
        Point::mm(12.0, 3.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(n1),
    );
    b.add_smd_circle_pad(
        "B1",
        Point::mm(2.0, 7.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(n2),
    );
    b.add_smd_circle_pad(
        "B2",
        Point::mm(12.0, 7.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(n2),
    );
    let board = b.build();

    let locked_stub = Track {
        net: n1,
        layer: LayerId::BOTTOM,
        start: Point::mm(1.0, 1.0),
        end: Point::mm(2.0, 1.0),
        width: Nm::from_um(200),
    };
    let seeded_track = Track {
        net: n1,
        layer: LayerId::TOP,
        start: Point::mm(2.0, 3.0),
        end: Point::mm(12.0, 3.0),
        width: Nm::from_um(250),
    };
    let seed = RouteSeed {
        locked_tracks: vec![locked_stub.clone()],
        existing_tracks: vec![seeded_track],
        allow_ripup: true,
        ..RouteSeed::default()
    };

    let router = GridRouter::new(GridConfig {
        pitch: Nm::from_mm(0.5),
        emit_debug_overlay: false,
        ..Default::default()
    });
    let mut store = TimelineStore::new(&board);
    let out = {
        let mut obs = RecordingObserver::new(&mut store);
        router
            .route_seeded_observed(&board, &seed, Some(&mut obs))
            .expect("warm-started route succeeds")
    };

    // No LockedCopperAdded events should be emitted by GridRouter itself.
    for i in 0..store.len() {
        assert_ne!(
            store.event_meta(i).unwrap().kind,
            EventKind::LockedCopperAdded
        );
    }

    let final_snap = store.frame_at(store.len() - 1);
    assert_eq!(
        snapshot_copper_keys(&final_snap, &seed.locked_tracks, &seed.locked_vias),
        solution_copper_keys(&out.solution.tracks, &out.solution.vias)
    );
}

#[test]
fn grid_observer_cancellation_aborts_cleanly() {
    struct CancelAfter {
        limit: usize,
        count: usize,
        cancelled: bool,
    }
    impl RouteObserver for CancelAfter {
        fn on_event(&mut self, _event: RouteEvent) -> ControlFlow<()> {
            self.count += 1;
            if self.count >= self.limit {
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

    let all = scenarios::all_scenarios();
    let crossing = all
        .iter()
        .find(|s| s.id == "crossing_pair")
        .expect("crossing_pair scenario exists");
    let router = GridRouter::new(GridConfig {
        emit_debug_overlay: false,
        ..Default::default()
    });

    let mut obs = CancelAfter {
        limit: 2,
        count: 0,
        cancelled: false,
    };
    let err = router
        .route_seeded_observed(&crossing.board, &RouteSeed::default(), Some(&mut obs))
        .expect_err("should cancel mid-run");
    assert_eq!(err, RouteError::Cancelled);
    assert_eq!(obs.count, 2);

    // Cancel-only observer (wants_events() == false, is_cancelled() == true) cancels without events.
    struct PreCancelled;
    impl RouteObserver for PreCancelled {
        fn on_event(&mut self, _event: RouteEvent) -> ControlFlow<()> {
            panic!("on_event should not be called when wants_events() is false");
        }
        fn wants_events(&self) -> bool {
            false
        }
        fn is_cancelled(&self) -> bool {
            true
        }
    }
    let mut pre = PreCancelled;
    let err2 = router
        .route_seeded_observed(&crossing.board, &RouteSeed::default(), Some(&mut pre))
        .expect_err("should cancel immediately");
    assert_eq!(err2, RouteError::Cancelled);

    // Cancel-only observer that returns false on the initial lib.rs check and flips to true
    // inside GridEngine::run, verifying check_cancelled and wants_events inside astar.rs.
    struct DelayedCancelOnly {
        polls: std::cell::Cell<usize>,
    }
    impl RouteObserver for DelayedCancelOnly {
        fn on_event(&mut self, _event: RouteEvent) -> ControlFlow<()> {
            panic!("on_event must not be called when wants_events() is false");
        }
        fn wants_events(&self) -> bool {
            false
        }
        fn is_cancelled(&self) -> bool {
            let n = self.polls.get() + 1;
            self.polls.set(n);
            n >= 2
        }
    }
    let mut delayed = DelayedCancelOnly {
        polls: std::cell::Cell::new(0),
    };
    let err3 = router
        .route_seeded_observed(&crossing.board, &RouteSeed::default(), Some(&mut delayed))
        .expect_err("should cancel inside GridEngine::run");
    assert_eq!(err3, RouteError::Cancelled);
    assert!(delayed.polls.get() >= 2);

    // Silent observer (wants_events() == false, is_cancelled() == false) completes without events.
    struct SilentObserver;
    impl RouteObserver for SilentObserver {
        fn on_event(&mut self, _event: RouteEvent) -> ControlFlow<()> {
            panic!("on_event must not be called when wants_events() is false");
        }
        fn wants_events(&self) -> bool {
            false
        }
    }
    let mut silent = SilentObserver;
    router
        .route_seeded_observed(&crossing.board, &RouteSeed::default(), Some(&mut silent))
        .expect("silent observer route succeeds");
}

#[test]
fn grid_observer_reports_accurate_iteration_unrouted_and_conflict_counts() {
    // 1-layer crossing board forces conflict on iter 1 -> iter 2 reports conflicting_nets == 2.
    let mut b = Board::builder("grid_iter_counts", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).layers(1);
    let c1 = b.add_net("C1");
    let c2 = b.add_net("C2");
    b.add_smd_circle_pad(
        "X1",
        Point::mm(2.0, 5.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(c1),
    );
    b.add_smd_circle_pad(
        "X2",
        Point::mm(8.0, 5.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(c1),
    );
    b.add_smd_circle_pad(
        "Y1",
        Point::mm(5.0, 2.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(c2),
    );
    b.add_smd_circle_pad(
        "Y2",
        Point::mm(5.0, 8.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(c2),
    );
    let board = b.build();

    struct IterCollector(Vec<(u32, usize, usize)>);
    impl RouteObserver for IterCollector {
        fn on_event(&mut self, event: RouteEvent) -> ControlFlow<()> {
            if let RouteEvent::IterationStarted {
                iteration,
                conflicting_nets,
                unrouted_nets,
            } = event
            {
                self.0.push((iteration, conflicting_nets, unrouted_nets));
            }
            ControlFlow::Continue(())
        }
    }

    let router = GridRouter::new(GridConfig {
        pitch: Nm::from_mm(0.5),
        max_iterations: 2,
        emit_debug_overlay: false,
        ..Default::default()
    });
    let mut col = IterCollector(Vec::new());
    router
        .route_seeded_observed(&board, &RouteSeed::default(), Some(&mut col))
        .expect("1-layer crossing completes with cap");
    assert_eq!(col.0.len(), 2);
    assert_eq!(col.0[0], (1, 0, 2));
    assert_eq!(col.0[1], (2, 2, 0));
}
