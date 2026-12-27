use std::ops::ControlFlow;

use pcb_core::{FilledZone, RouteError, RouteEvent, RouteObserver, RoutePhase, Router, Track, Via};
use pcb_harness::scenarios;
use pcb_pour::PourPipeline;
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

fn snapshot_copper_keys(snap: &FrameSnapshot) -> (Vec<TrackKey>, Vec<ViaKey>) {
    let mut tracks: Vec<TrackKey> = snap
        .nets
        .iter()
        .chain(snap.locked.iter())
        .flat_map(|c| c.tracks.iter().map(track_key))
        .collect();
    let mut vias: Vec<ViaKey> = snap
        .nets
        .iter()
        .chain(snap.locked.iter())
        .flat_map(|c| c.vias.iter().map(via_key))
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

fn snapshot_zones(snap: &FrameSnapshot) -> Vec<FilledZone> {
    snap.pours.iter().map(|z| z.as_ref().clone()).collect()
}

#[test]
fn pour_pipeline_short_circuits_non_poured_board_with_observation_and_cancel() {
    let all = scenarios::all_scenarios();
    let crossing = all
        .iter()
        .find(|s| s.id == "crossing_pair")
        .expect("crossing_pair scenario exists");
    assert!(crossing.board.zones.is_empty());

    let pipeline = PourPipeline::new(GridRouter::new(GridConfig {
        emit_debug_overlay: false,
        ..Default::default()
    }));
    let unobserved = pipeline
        .route(&crossing.board)
        .expect("unobserved route succeeds");

    let mut store = TimelineStore::new(&crossing.board);
    let observed = {
        let mut obs = RecordingObserver::new(&mut store);
        pipeline
            .route_observed(&crossing.board, Some(&mut obs))
            .expect("observed non-poured route succeeds")
    };

    assert_eq!(observed.solution, unobserved.solution);
    assert!(!store.is_empty());
    let final_snap = store.frame_at(store.len() - 1);
    assert_eq!(
        snapshot_copper_keys(&final_snap),
        solution_copper_keys(&observed.solution.tracks, &observed.solution.vias)
    );
    assert_eq!(final_snap.pour_revision, 0);
    assert!(final_snap.pours.is_empty());

    // Verify cancellation also propagates on the non-poured short-circuit path.
    struct ImmediateCancel;
    impl RouteObserver for ImmediateCancel {
        fn on_event(&mut self, _event: RouteEvent) -> ControlFlow<()> {
            ControlFlow::Break(())
        }
        fn is_cancelled(&self) -> bool {
            true
        }
    }
    let mut cancel = ImmediateCancel;
    assert_eq!(
        pipeline.route_observed(&crossing.board, Some(&mut cancel)),
        Err(RouteError::Cancelled)
    );
}

#[test]
fn pour_pipeline_poured_scenarios_match_unobserved_and_final_frame_multiset() {
    let pipeline = PourPipeline::new(GridRouter::new(GridConfig {
        emit_debug_overlay: false,
        ..Default::default()
    }));

    for sc in scenarios::pour_scenarios() {
        let unobserved = pipeline
            .route(&sc.board)
            .unwrap_or_else(|e| panic!("unobserved pour route failed on {}: {e}", sc.id));

        let mut store = TimelineStore::new(&sc.board);
        let observed = {
            let mut obs = RecordingObserver::new(&mut store);
            pipeline
                .route_observed(&sc.board, Some(&mut obs))
                .unwrap_or_else(|e| panic!("observed pour route failed on {}: {e}", sc.id))
        };

        assert_eq!(
            observed.solution, unobserved.solution,
            "solution parity mismatch on {}",
            sc.id
        );
        assert!(!store.is_empty(), "empty timeline on {}", sc.id);

        let final_snap = store.frame_at(store.len() - 1);
        assert_eq!(
            snapshot_copper_keys(&final_snap),
            solution_copper_keys(&observed.solution.tracks, &observed.solution.vias),
            "copper multiset mismatch on {}",
            sc.id
        );
        assert_eq!(
            snapshot_zones(&final_snap),
            observed.solution.zones,
            "filled zones mismatch on {}",
            sc.id
        );
        assert!(
            final_snap.pour_revision >= 1,
            "expected at least one PoursUpdated on {}",
            sc.id
        );
        let saw_pour_fill = (0..store.len()).any(|i| {
            let m = store.event_meta(i).unwrap();
            m.kind == EventKind::PhaseStarted && m.phase == RoutePhase::PourFill
        });
        assert!(saw_pour_fill, "expected PourFill phase on {}", sc.id);
    }
}

#[test]
fn pour_pipeline_cancellation_during_signal_routing_and_pour_stages() {
    struct CancelOnPhase {
        target: RoutePhase,
        cancelled: bool,
    }
    impl RouteObserver for CancelOnPhase {
        fn on_event(&mut self, event: RouteEvent) -> ControlFlow<()> {
            if matches!(event, RouteEvent::PhaseStarted { phase } if phase == self.target) {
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

    let pour_sc = scenarios::pour_scenarios();
    let sc = &pour_sc[0];
    let pipeline = PourPipeline::new(GridRouter::new(GridConfig {
        emit_debug_overlay: false,
        ..Default::default()
    }));

    let mut obs_sig = CancelOnPhase {
        target: RoutePhase::SignalRouting,
        cancelled: false,
    };
    assert_eq!(
        pipeline.route_observed(&sc.board, Some(&mut obs_sig)),
        Err(RouteError::Cancelled)
    );

    let mut obs_pour = CancelOnPhase {
        target: RoutePhase::PourFill,
        cancelled: false,
    };
    assert_eq!(
        pipeline.route_observed(&sc.board, Some(&mut obs_pour)),
        Err(RouteError::Cancelled)
    );

    // Cancel after initial PoursUpdated (during Stage 3 stitch/recovery boundary).
    struct CancelAfterFirstPour {
        cancelled: bool,
    }
    impl RouteObserver for CancelAfterFirstPour {
        fn on_event(&mut self, event: RouteEvent) -> ControlFlow<()> {
            if matches!(event, RouteEvent::PoursUpdated { .. }) {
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
    let mut obs_stage3 = CancelAfterFirstPour { cancelled: false };
    assert_eq!(
        pipeline.route_observed(&sc.board, Some(&mut obs_stage3)),
        Err(RouteError::Cancelled)
    );

    // Cancel-only observer (wants_events() == false, is_cancelled() == true) cancels without events.
    struct CancelOnly;
    impl RouteObserver for CancelOnly {
        fn on_event(&mut self, _event: RouteEvent) -> ControlFlow<()> {
            panic!("on_event must not be called when wants_events() is false");
        }
        fn wants_events(&self) -> bool {
            false
        }
        fn is_cancelled(&self) -> bool {
            true
        }
    }
    let mut obs_only = CancelOnly;
    assert_eq!(
        pipeline.route_observed(&sc.board, Some(&mut obs_only)),
        Err(RouteError::Cancelled)
    );
}
