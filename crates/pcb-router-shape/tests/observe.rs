use std::ops::ControlFlow;

use pcb_core::{
    Board, LayerId, Nm, Point, Rect, RouteError, RouteEvent, RouteObserver, RoutePhase, RouteSeed,
    SeededRouter, Track, Via,
};
use pcb_harness::scenarios;
use pcb_router_shape::{ShapeConfig, ShapeRouter};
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
fn shape_observed_matches_unobserved_and_final_frame_multiset() {
    let router = ShapeRouter::with_config(ShapeConfig {
        emit_debug_overlay: false,
        ..Default::default()
    });
    let all = scenarios::all_scenarios();
    for sc_id in ["crossing_pair", "parallel_bus", "four_layer_crossbar"] {
        let sc = all
            .iter()
            .find(|s| s.id == sc_id)
            .unwrap_or_else(|| panic!("missing scenario {sc_id}"));

        let unobserved = router
            .route_seeded(&sc.board, &RouteSeed::default())
            .expect("unobserved shape route succeeds");

        let mut store = TimelineStore::new(&sc.board);
        let observed = {
            let mut obs = RecordingObserver::new(&mut store);
            router
                .route_seeded_observed(&sc.board, &RouteSeed::default(), Some(&mut obs))
                .expect("observed shape route succeeds")
        };

        assert_eq!(observed.solution, unobserved.solution, "scenario {sc_id}");
        assert!(!store.is_empty(), "scenario {sc_id}");

        let saw_post_opt = (0..store.len()).any(|i| {
            let m = store.event_meta(i).unwrap();
            m.kind == EventKind::PhaseStarted && m.phase == RoutePhase::PostOpt
        });
        assert!(saw_post_opt, "expected PostOpt phase for {sc_id}");

        let final_snap = store.frame_at(store.len() - 1);
        assert_eq!(
            snapshot_copper_keys(&final_snap, &[], &[]),
            solution_copper_keys(&observed.solution.tracks, &observed.solution.vias),
            "final frame mismatch on {sc_id}"
        );
    }
}

#[test]
fn shape_warm_start_and_locked_copper_multiset_equivalence() {
    let mut b = Board::builder("shape_warm_start", Rect::from_mm(0.0, 0.0, 14.0, 10.0)).layers(2);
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
        locked_tracks: vec![locked_stub],
        existing_tracks: vec![seeded_track],
        allow_ripup: true,
        ..RouteSeed::default()
    };

    let router = ShapeRouter::with_config(ShapeConfig {
        emit_debug_overlay: false,
        ..Default::default()
    });
    let mut store = TimelineStore::new(&board);
    let out = {
        let mut obs = RecordingObserver::new(&mut store);
        router
            .route_seeded_observed(&board, &seed, Some(&mut obs))
            .expect("warm-started shape route succeeds")
    };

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
fn shape_observer_cancellation_during_pathfinder_and_post_opt() {
    struct CancelOnPhaseOrCount {
        target_phase: Option<RoutePhase>,
        limit: usize,
        count: usize,
        cancelled: bool,
    }
    impl RouteObserver for CancelOnPhaseOrCount {
        fn on_event(&mut self, event: RouteEvent) -> ControlFlow<()> {
            self.count += 1;
            let hit_phase = matches!(
                (&event, self.target_phase),
                (RouteEvent::PhaseStarted { phase }, Some(tp)) if *phase == tp
            );
            if hit_phase || self.count >= self.limit {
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
    let bus = all
        .iter()
        .find(|s| s.id == "parallel_bus")
        .expect("parallel_bus scenario exists");
    let router = ShapeRouter::with_config(ShapeConfig {
        emit_debug_overlay: false,
        ..Default::default()
    });

    // Cancel during PathFinder signal routing.
    let mut obs_pf = CancelOnPhaseOrCount {
        target_phase: None,
        limit: 3,
        count: 0,
        cancelled: false,
    };
    assert_eq!(
        router.route_seeded_observed(&bus.board, &RouteSeed::default(), Some(&mut obs_pf)),
        Err(RouteError::Cancelled)
    );
    assert_eq!(obs_pf.count, 3);

    // Cancel at PostOpt phase boundary.
    let mut obs_post = CancelOnPhaseOrCount {
        target_phase: Some(RoutePhase::PostOpt),
        limit: usize::MAX,
        count: 0,
        cancelled: false,
    };
    assert_eq!(
        router.route_seeded_observed(&bus.board, &RouteSeed::default(), Some(&mut obs_post)),
        Err(RouteError::Cancelled)
    );

    // Cancel-only observer (wants_events() == false) cancels inside run_pathfinder without events.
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
    assert_eq!(
        router.route_seeded_observed(&bus.board, &RouteSeed::default(), Some(&mut delayed)),
        Err(RouteError::Cancelled)
    );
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
        .route_seeded_observed(&bus.board, &RouteSeed::default(), Some(&mut silent))
        .expect("silent observer route succeeds");
}

#[test]
fn shape_observer_iteration_counts_and_no_redundant_post_opt_events() {
    struct EventCollector(Vec<RouteEvent>);
    impl RouteObserver for EventCollector {
        fn on_event(&mut self, event: RouteEvent) -> ControlFlow<()> {
            self.0.push(event);
            ControlFlow::Continue(())
        }
    }

    // 1. Clean 1-net straight board: exactly 1 NetRouted in iter 1, 0 redundant events on
    //    best_snap restore, PostOpt, or canonicalization.
    let mut b_clean = Board::builder("shape_clean_obs", Rect::from_mm(0.0, 0.0, 10.0, 10.0));
    let n1 = b_clean.add_net("N1");
    b_clean.add_smd_circle_pad(
        "P1",
        Point::mm(2.0, 5.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(n1),
    );
    b_clean.add_smd_circle_pad(
        "P2",
        Point::mm(8.0, 5.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(n1),
    );
    let board_clean = b_clean.build();
    let router = ShapeRouter::with_config(ShapeConfig {
        emit_debug_overlay: false,
        ..Default::default()
    });
    let mut col_clean = EventCollector(Vec::new());
    router
        .route_seeded_observed(&board_clean, &RouteSeed::default(), Some(&mut col_clean))
        .expect("clean board routes");
    let net_routed_count = col_clean
        .0
        .iter()
        .filter(|e| matches!(e, RouteEvent::NetRouted { .. }))
        .count();
    assert_eq!(
        net_routed_count, 1,
        "expected exactly 1 NetRouted without redundant best_snap/post_opt/canon updates, got {:?}",
        col_clean.0
    );
    assert!(col_clean.0.iter().any(|e| matches!(
        e,
        RouteEvent::IterationStarted {
            iteration: 1,
            conflicting_nets: 0,
            unrouted_nets: 1
        }
    )));

    // 2. 1-layer board with 1 unroutable net (walled off by keepout) and 2 routable nets:
    //    iter 1 reports unrouted_nets == 3, iter 2 reports unrouted_nets == 1 (distinguishing
    //    `> 0` from both `== 0` and `>= 0`).
    let mut b_unroutable =
        Board::builder("shape_unroutable_obs", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).layers(1);
    let u1 = b_unroutable.add_net("U1");
    let r1 = b_unroutable.add_net("R1");
    let r2 = b_unroutable.add_net("R2");
    b_unroutable.add_smd_circle_pad(
        "U1_A",
        Point::mm(2.0, 5.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(u1),
    );
    b_unroutable.add_smd_circle_pad(
        "U1_B",
        Point::mm(8.0, 5.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(u1),
    );
    b_unroutable.add_smd_circle_pad(
        "R1_A",
        Point::mm(2.0, 2.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(r1),
    );
    b_unroutable.add_smd_circle_pad(
        "R1_B",
        Point::mm(2.0, 8.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(r1),
    );
    b_unroutable.add_smd_circle_pad(
        "R2_A",
        Point::mm(8.0, 2.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(r2),
    );
    b_unroutable.add_smd_circle_pad(
        "R2_B",
        Point::mm(8.0, 8.0),
        Nm::from_mm(0.8),
        LayerId::TOP,
        Some(r2),
    );
    b_unroutable.add_keepout(
        "wall",
        Rect::from_mm(4.5, 0.0, 5.5, 10.0),
        pcb_core::LayerSet::All,
    );
    let board_unroutable = b_unroutable.build();
    let router_2iter = ShapeRouter::with_config(ShapeConfig {
        max_iterations: 2,
        emit_debug_overlay: false,
        ..Default::default()
    });
    let mut col_unr = EventCollector(Vec::new());
    router_2iter
        .route_seeded_observed(&board_unroutable, &RouteSeed::default(), Some(&mut col_unr))
        .expect("unroutable board finishes within max_iterations");
    let iters: Vec<(u32, usize, usize)> = col_unr
        .0
        .iter()
        .filter_map(|e| match *e {
            RouteEvent::IterationStarted {
                iteration,
                conflicting_nets,
                unrouted_nets,
            } => Some((iteration, conflicting_nets, unrouted_nets)),
            _ => None,
        })
        .collect();
    assert_eq!(iters, vec![(1, 0, 3), (2, 0, 1)]);
}
