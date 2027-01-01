//! Pure-Rust worker session state for `pcb-wasm` (no pour mesh caches retained).

#![forbid(unsafe_code)]

use std::ops::ControlFlow;

use pcb_core::time::ElapsedTimer;
use pcb_core::{Board, RouteEvent, RouteObserver, RoutePhase, RoutingSolution};
use pcb_io::{KicadLoadOptions, parse_kicad_pcb_str};
use pcb_trace::{EventKind, EventMeta, TimelineLimits, TimelineStore, format_phase};
use pcb_workbench::route_observed;
use pcb_workbench::state::EngineMode;

use crate::encode::{
    DynamicFrameData, StaticBoardData, encode_dynamic_frame, encode_event_meta_json,
    encode_progress_meta_json, encode_run_complete_meta_json, encode_static_board,
};

/// Minimum wall-clock interval (in milliseconds) between throttled `on_progress` pushes (~30 Hz).
pub const PROGRESS_THROTTLE_MS: f64 = 33.0;

fn parse_route_mode(mode: &str) -> Result<EngineMode, String> {
    match mode {
        "grid" => Ok(EngineMode::GridRouter),
        "shape" => Ok(EngineMode::ShapeRouter),
        _ => Err(format!("unknown routing mode: {mode}")),
    }
}

fn fallback_event_meta(index: usize) -> EventMeta {
    EventMeta {
        index,
        phase: RoutePhase::SignalRouting,
        iteration: None,
        net: None,
        conflicting_nets: None,
        unrouted_nets: None,
        kind: EventKind::PhaseStarted,
    }
}

/// Dynamic frame paired with its serialized [`EventMeta`] JSON.
#[derive(Clone, Debug, PartialEq)]
pub struct FrameWithMeta {
    /// Encoded dynamic copper frame.
    pub frame: DynamicFrameData,
    /// Serialized `EventMeta` JSON object (`{ index, phase, iteration, kind, label }`).
    pub event_meta_json: String,
}

/// Progress payload pushed from [`ProgressObserver`] to the worker bridge during routing.
#[derive(Clone, Debug, PartialEq)]
pub struct ProgressUpdate {
    /// Number of retained events in the rolling window (`0..total_events`).
    pub total_events: usize,
    /// Cumulative number of oldest events compacted into the folded baseline.
    pub evicted_count: usize,
    /// Human-readable active [`RoutePhase`] name.
    pub active_phase: &'static str,
    /// Elapsed milliseconds since run start.
    pub elapsed_ms: f64,
    /// Metadata for the latest recorded event.
    pub event_meta: EventMeta,
    /// Serialized `{ totalEvents, activePhase, elapsedMs, eventMeta, evictedCount }` JSON.
    pub meta_json: String,
    /// `pour_revision`-diffed dynamic frame for the latest event.
    pub frame: DynamicFrameData,
}

/// Final result returned by [`Session::start_run`] once routing completes.
#[derive(Clone, Debug, PartialEq)]
pub struct RunResultData {
    /// Number of retained events in the completed run's rolling window (`0..total_events`).
    pub total_events: usize,
    /// Cumulative number of oldest events compacted into the folded baseline.
    pub evicted_count: usize,
    /// Total elapsed milliseconds measured by the worker clock.
    pub elapsed_ms: f64,
    /// Metadata for the final event in the timeline.
    pub event_meta: EventMeta,
    /// Serialized `{ totalEvents, elapsedMs, eventMeta, evictedCount }` JSON.
    pub meta_json: String,
    /// Final `pour_revision`-diffed dynamic frame.
    pub frame: DynamicFrameData,
}

/// [`RouteObserver`] that records every event into a [`TimelineStore`] and emits throttled
/// (`33 ms`) progress updates while flushing immediately on `PhaseStarted` and `PoursUpdated`.
pub struct ProgressObserver<'a, C, F> {
    board: &'a Board,
    origin_nm: (i64, i64),
    store: &'a mut TimelineStore,
    clock_ms: C,
    on_progress: F,
    last_push_ms: Option<f64>,
    last_sent_pour_revision: Option<usize>,
}

impl<'a, C, F> ProgressObserver<'a, C, F>
where
    C: FnMut() -> f64,
    F: FnMut(ProgressUpdate) -> ControlFlow<()>,
{
    /// Construct a new throttled progress observer backed by `store`.
    pub fn new(
        board: &'a Board,
        origin_nm: (i64, i64),
        store: &'a mut TimelineStore,
        clock_ms: C,
        on_progress: F,
    ) -> Self {
        Self {
            board,
            origin_nm,
            store,
            clock_ms,
            on_progress,
            last_push_ms: None,
            last_sent_pour_revision: None,
        }
    }

    /// Return the last pour revision pushed via `on_progress`, if any.
    pub fn last_sent_pour_revision(&self) -> Option<usize> {
        self.last_sent_pour_revision
    }
}

impl<C, F> RouteObserver for ProgressObserver<'_, C, F>
where
    C: FnMut() -> f64,
    F: FnMut(ProgressUpdate) -> ControlFlow<()>,
{
    fn on_event(&mut self, event: RouteEvent) -> ControlFlow<()> {
        let immediate = matches!(
            event,
            RouteEvent::PhaseStarted { .. } | RouteEvent::PoursUpdated { .. }
        );
        self.store.push(event);

        let now_ms = (self.clock_ms)();
        let should_push = immediate
            || match self.last_push_ms {
                None => true,
                Some(prev) => (now_ms - prev) >= PROGRESS_THROTTLE_MS,
            };

        if should_push {
            let frame_index = self.store.len().saturating_sub(1);
            let snapshot = self.store.frame_at(frame_index);
            let meta = self
                .store
                .event_meta(frame_index)
                .unwrap_or_else(|| fallback_event_meta(frame_index));
            let frame = encode_dynamic_frame(
                self.board,
                &snapshot,
                u32::try_from(frame_index).unwrap_or(u32::MAX),
                self.origin_nm,
                self.last_sent_pour_revision,
            );
            self.last_sent_pour_revision = Some(snapshot.pour_revision);
            self.last_push_ms = Some(now_ms);

            let active_phase = format_phase(meta.phase);
            let evicted_count = self.store.evicted_count();
            let meta_json = encode_progress_meta_json(
                self.store.len(),
                active_phase,
                now_ms,
                meta,
                Some(self.board),
                evicted_count,
            );
            return (self.on_progress)(ProgressUpdate {
                total_events: self.store.len(),
                evicted_count,
                active_phase,
                elapsed_ms: now_ms,
                event_meta: meta,
                meta_json,
                frame,
            });
        }

        ControlFlow::Continue(())
    }
}

/// Stateful session owned by the Web Worker's `WasmSession` handle.
///
/// Intentionally retains no pour mesh caches: reference and routed **Filled Copper Zones**
/// are triangulated on demand during [`Session::load_reference`] and frame encoding.
#[derive(Debug, Default)]
pub struct Session {
    board: Option<Board>,
    reference: Option<RoutingSolution>,
    timeline: Option<TimelineStore>,
    origin_nm: (i64, i64),
    active_run_id: u32,
}

impl Session {
    /// Construct an empty session with no loaded board.
    pub fn new() -> Self {
        Self::default()
    }

    /// Return the currently loaded [`Board`], if any.
    pub fn board(&self) -> Option<&Board> {
        self.board.as_ref()
    }

    /// Return the active board-center origin in nanometers `(cx_nm, cy_nm)`.
    pub fn origin_nm(&self) -> (i64, i64) {
        self.origin_nm
    }

    /// Return the currently active `run_id`.
    pub fn active_run_id(&self) -> u32 {
        self.active_run_id
    }

    /// Parse a KiCad `.kicad_pcb` (and optional `.kicad_pro`) document, compute the board-center
    /// `origin_nm`, store the parsed board and reference solution, and encode only the static
    /// board scene (skipping reference pour triangulation).
    ///
    /// If parsing fails, any previously loaded board remains untouched.
    ///
    /// # Errors
    /// Returns an error string if the `.kicad_pcb` or `.kicad_pro` input fails to parse or
    /// fails board validation.
    pub fn load_board(
        &mut self,
        pcb_text: &str,
        pro_text: Option<&str>,
    ) -> Result<StaticBoardData, String> {
        let loaded = parse_kicad_pcb_str(pcb_text, pro_text, &KicadLoadOptions::default())
            .map_err(|e| e.to_string())?;

        let center = loaded.board.outline.center();
        let origin_nm = (center.x.0, center.y.0);
        let static_scene = encode_static_board(&loaded.board, origin_nm);

        self.board = Some(loaded.board);
        self.reference = Some(loaded.reference);
        self.timeline = None;
        self.origin_nm = origin_nm;
        self.active_run_id = 0;

        Ok(static_scene)
    }

    /// Initialize [`TimelineStore::from_static_solution`] from the loaded board's reference
    /// copper and encode frame 0 (triangulating reference **Filled Copper Zones** on demand).
    ///
    /// # Errors
    /// Returns an error string if no board has been loaded via [`Session::load_board`].
    pub fn load_reference(&mut self, run_id: u32) -> Result<FrameWithMeta, String> {
        let (Some(board), Some(reference)) = (self.board.as_ref(), self.reference.as_ref()) else {
            return Err("no board loaded".to_string());
        };

        let store =
            TimelineStore::from_static_solution(board, reference, RoutePhase::SignalRouting);
        let snapshot = store.frame_at(0);
        let meta = store
            .event_meta(0)
            .unwrap_or_else(|| fallback_event_meta(0));
        let frame = encode_dynamic_frame(board, &snapshot, 0, self.origin_nm, None);
        let event_meta_json = encode_event_meta_json(meta, Some(board));

        self.timeline = Some(store);
        self.active_run_id = run_id;

        Ok(FrameWithMeta {
            frame,
            event_meta_json,
        })
    }

    /// Execute `PourPipeline::route_observed` (`"grid"` for `GridRouter` or `"shape"` for
    /// `ShapeRouter`), throttling `on_progress` pushes to at most once every `33 ms` while
    /// flushing immediately on `PhaseStarted` and `PoursUpdated`.
    ///
    /// # Errors
    /// Returns an error string if no board is loaded, `mode` is unrecognized, or routing fails.
    pub fn start_run<F>(
        &mut self,
        run_id: u32,
        mode: &str,
        on_progress: F,
    ) -> Result<RunResultData, String>
    where
        F: FnMut(ProgressUpdate) -> ControlFlow<()>,
    {
        let timer = ElapsedTimer::start();
        self.start_run_with_clock(run_id, mode, move || timer.elapsed_ms(), on_progress)
    }

    /// Execute `PourPipeline::route_observed` using an injectable millisecond clock (for
    /// deterministic native unit testing of progress throttling).
    ///
    /// # Errors
    /// Returns an error string if no board is loaded, `mode` is unrecognized, or routing fails.
    pub fn start_run_with_clock<C, F>(
        &mut self,
        run_id: u32,
        mode: &str,
        mut clock_ms: C,
        on_progress: F,
    ) -> Result<RunResultData, String>
    where
        C: FnMut() -> f64,
        F: FnMut(ProgressUpdate) -> ControlFlow<()>,
    {
        let Some(board) = self.board.as_ref() else {
            return Err("no board loaded".to_string());
        };
        let route_mode = parse_route_mode(mode)?;

        let mut store = TimelineStore::with_limits(board, TimelineLimits::WASM);
        let last_sent_pour_revision = {
            let mut observer = ProgressObserver::new(
                board,
                self.origin_nm,
                &mut store,
                &mut clock_ms,
                on_progress,
            );

            route_observed(route_mode, board, Some(&mut observer)).map_err(|e| e.to_string())?;
            observer.last_sent_pour_revision()
        };

        let elapsed_ms = clock_ms();
        let total_events = store.len();
        let evicted_count = store.evicted_count();
        let final_index = total_events.saturating_sub(1);
        let snapshot = store.frame_at(final_index);
        let final_meta = store
            .event_meta(final_index)
            .unwrap_or_else(|| fallback_event_meta(final_index));
        let frame = encode_dynamic_frame(
            board,
            &snapshot,
            u32::try_from(final_index).unwrap_or(u32::MAX),
            self.origin_nm,
            last_sent_pour_revision,
        );
        let meta_json = encode_run_complete_meta_json(
            total_events,
            elapsed_ms,
            final_meta,
            Some(board),
            evicted_count,
        );

        self.timeline = Some(store);
        self.active_run_id = run_id;

        Ok(RunResultData {
            total_events,
            evicted_count,
            elapsed_ms,
            event_meta: final_meta,
            meta_json,
            frame,
        })
    }

    /// Encode a specific frame from the active timeline, skipping pour triangulation when
    /// `known_pour_revision == Some(snapshot.pour_revision)`.
    ///
    /// # Errors
    /// Returns an error string if no board/timeline is active or `run_id` does not match
    /// `active_run_id`.
    pub fn get_frame(
        &self,
        run_id: u32,
        frame_index: u32,
        known_pour_revision: Option<usize>,
    ) -> Result<FrameWithMeta, String> {
        let Some(board) = self.board.as_ref() else {
            return Err("no board loaded".to_string());
        };
        let Some(timeline) = self.timeline.as_ref() else {
            return Err("no active timeline".to_string());
        };
        if self.active_run_id != run_id {
            return Err(format!(
                "stale run_id {run_id} (active run_id is {})",
                self.active_run_id
            ));
        }

        let clamped = (frame_index as usize).min(timeline.len().saturating_sub(1));
        let snapshot = timeline.frame_at(clamped);
        let meta = timeline
            .event_meta(clamped)
            .unwrap_or_else(|| fallback_event_meta(clamped));
        let frame = encode_dynamic_frame(
            board,
            &snapshot,
            u32::try_from(clamped).unwrap_or(u32::MAX),
            self.origin_nm,
            known_pour_revision,
        );
        let event_meta_json = encode_event_meta_json(meta, Some(board));

        Ok(FrameWithMeta {
            frame,
            event_meta_json,
        })
    }
}

#[cfg(test)]
mod tests {
    use std::cell::{Cell, RefCell};
    use std::fs;
    use std::path::PathBuf;

    use pcb_core::{
        FilledPolygon, FilledZone, FilledZoneKind, LayerId, Nm, Point, Polygon, Rect, Track,
    };

    use crate::encode::PourPayload;

    use super::*;

    fn fixture_path(name: &str) -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../fixtures/kicad")
            .join(name)
    }

    #[test]
    fn load_reference_before_load_board_returns_error() {
        let mut session = Session::new();
        let err = session.load_reference(1).unwrap_err();
        assert!(err.contains("no board loaded"));
    }

    #[test]
    fn start_run_before_load_board_or_with_invalid_mode_returns_error() {
        let mut session = Session::new();
        let err = session
            .start_run(1, "grid", |_| ControlFlow::Continue(()))
            .unwrap_err();
        assert!(err.contains("no board loaded"));

        let pcb_text = fs::read_to_string(fixture_path("sample_breakout.kicad_pcb")).unwrap();
        session.load_board(&pcb_text, None).unwrap();
        let mode_err = session
            .start_run(1, "bogus", |_| ControlFlow::Continue(()))
            .unwrap_err();
        assert!(mode_err.contains("unknown routing mode"));
    }

    #[test]
    fn load_board_with_and_without_kicad_pro_parses_kick_drum() {
        let pcb_text = fs::read_to_string(fixture_path("kick_drum.kicad_pcb")).unwrap();
        let pro_text = fs::read_to_string(fixture_path("kick_drum.kicad_pro")).unwrap();

        // 1. Without .kicad_pro
        let mut session = Session::new();
        let scene_no_pro = session.load_board(&pcb_text, None).unwrap();
        assert_eq!(scene_no_pro.layers.len(), 2);
        assert_eq!(scene_no_pro.layers[0].name, "F.Cu");
        assert_eq!(scene_no_pro.layers[0].color, "#ef4444");
        assert_eq!(scene_no_pro.layers[1].name, "B.Cu");
        assert_eq!(scene_no_pro.layers[1].color, "#3b82f6");
        assert!(scene_no_pro.substrate.index_count >= 6);
        assert!(scene_no_pro.outline_strokes.count >= 4);
        assert!(!scene_no_pro.smd_pads_by_layer.is_empty());
        assert!(scene_no_pro.tht_pads.count > 0);
        assert!(scene_no_pro.pad_drills.all.count > 0);
        let rules_no_pro = session.board().unwrap().rules;

        // 2. With .kicad_pro
        let scene_with_pro = session.load_board(&pcb_text, Some(&pro_text)).unwrap();
        assert_eq!(scene_with_pro.origin_nm, scene_no_pro.origin_nm);
        assert_eq!(scene_with_pro.outline_nm, scene_no_pro.outline_nm);
        assert_eq!(scene_with_pro.layers, scene_no_pro.layers);
        let rules_with_pro = session.board().unwrap().rules;
        assert!(rules_with_pro.clearance.0 > 0);
        assert!(rules_no_pro.clearance.0 > 0);
        // Verify a custom .kicad_pro design rule is actually parsed and applied.
        let custom_pro =
            r#"{"board":{"design_settings":{"rules":{"min_copper_edge_clearance":0.77}}}}"#;
        session.load_board(&pcb_text, Some(custom_pro)).unwrap();
        assert_eq!(
            session.board().unwrap().rules.edge_clearance,
            pcb_core::Nm::from_um(770)
        );
        // Reload with real kick_drum.kicad_pro before load_reference.
        session.load_board(&pcb_text, Some(&pro_text)).unwrap();

        // 3. load_reference produces frame 0 with tracks, vias, triangulated pours, and EventMeta.
        let ref_res = session.load_reference(7).unwrap();
        let ref_frame = ref_res.frame;
        assert_eq!(session.active_run_id(), 7);
        assert!(
            ref_res
                .event_meta_json
                .contains("\"kind\":\"PhaseStarted\"")
        );
        assert_eq!(ref_frame.frame_index, 0);
        assert!(!ref_frame.track_ranges.is_empty());
        assert!(!ref_frame.tracks_buffer.is_empty());
        assert!(ref_frame.via_outer_range.count > 0);
        assert_eq!(
            ref_frame.via_drill_range.count,
            ref_frame.via_outer_range.count
        );
        match &ref_frame.pours {
            PourPayload::Updated {
                vertices,
                indices,
                ranges,
            } => {
                assert!(!vertices.is_empty());
                assert!(!indices.is_empty());
                assert_eq!(indices.len() % 3, 0);
                assert!(!ranges.is_empty());
            }
            other => panic!("expected Updated pours for kick_drum reference, got {other:?}"),
        }
    }

    #[test]
    fn load_board_sample_breakout_includes_cutouts_and_keepouts() {
        let pcb_text = fs::read_to_string(fixture_path("sample_breakout.kicad_pcb")).unwrap();
        let mut session = Session::new();

        let scene = session.load_board(&pcb_text, None).unwrap();
        assert!(scene.cutouts.index_count >= 6);
        assert!(scene.cutout_strokes.count >= 4);
        assert!(scene.keepout_fills.index_count >= 6);
        assert!(scene.keepout_strokes.count >= 4);

        let res = session.load_reference(1).unwrap();
        assert_eq!(res.frame.frame_index, 0);
        assert!(matches!(res.frame.pours, PourPayload::Updated { .. }));
    }

    #[test]
    fn invalid_pcb_text_returns_error_without_clobbering_loaded_board() {
        let pcb_text = fs::read_to_string(fixture_path("sample_breakout.kicad_pcb")).unwrap();
        let mut session = Session::new();
        session.load_board(&pcb_text, None).unwrap();
        let prev_origin = session.origin_nm();

        let err = session.load_board("(not_a_kicad_pcb)", None).unwrap_err();
        assert!(!err.is_empty());
        assert!(session.board().is_some());
        assert_eq!(session.origin_nm(), prev_origin);
    }

    #[test]
    fn progress_observer_throttles_at_33ms_and_flushes_immediately_on_phase_and_pours() {
        let mut builder = Board::builder("throttle_test", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        builder.add_net("GND");
        let board = builder.build();
        let gnd = board.nets[0].id;
        let origin = (10_000_000, 10_000_000);
        let mut store = TimelineStore::new(&board);

        let now = Cell::new(0.0_f64);
        let updates: RefCell<Vec<ProgressUpdate>> = RefCell::new(Vec::new());
        {
            let mut obs = ProgressObserver::new(
                &board,
                origin,
                &mut store,
                || now.get(),
                |u| {
                    updates.borrow_mut().push(u);
                    ControlFlow::Continue(())
                },
            );

            let dummy_track = || Track {
                net: gnd,
                layer: LayerId::TOP,
                start: Point::mm(1.0, 1.0),
                end: Point::mm(5.0, 1.0),
                width: Nm::from_um(200),
            };
            let dummy_zone = || FilledZone {
                net: gnd,
                layer: LayerId::BOTTOM,
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::new(vec![
                    Point::mm(0.0, 0.0),
                    Point::mm(10.0, 0.0),
                    Point::mm(10.0, 10.0),
                    Point::mm(0.0, 10.0),
                ]))],
            };

            // t = 0 ms: PhaseStarted -> immediate push (#0)
            now.set(0.0);
            assert_eq!(
                obs.on_event(RouteEvent::PhaseStarted {
                    phase: RoutePhase::SignalRouting,
                }),
                ControlFlow::Continue(())
            );
            assert_eq!(updates.borrow().len(), 1);
            assert_eq!(updates.borrow()[0].event_meta.kind, EventKind::PhaseStarted);

            // t = 10 ms & t = 32.9 ms: NetRouted -> suppressed by 33 ms throttle
            now.set(10.0);
            assert_eq!(
                obs.on_event(RouteEvent::NetRouted {
                    net: gnd,
                    tracks: vec![dummy_track()],
                    vias: Vec::new(),
                }),
                ControlFlow::Continue(())
            );
            now.set(32.9);
            assert_eq!(
                obs.on_event(RouteEvent::NetRippedUp { net: gnd }),
                ControlFlow::Continue(())
            );
            assert_eq!(updates.borrow().len(), 1);

            // t = 33.0 ms: NetRouted -> 33 ms elapsed, pushes (#1) with Unchanged pours (rev 0)
            now.set(33.0);
            assert_eq!(
                obs.on_event(RouteEvent::NetRouted {
                    net: gnd,
                    tracks: vec![dummy_track()],
                    vias: Vec::new(),
                }),
                ControlFlow::Continue(())
            );
            assert_eq!(updates.borrow().len(), 2);
            assert_eq!(updates.borrow()[1].total_events, 4);
            assert_eq!(updates.borrow()[1].frame.pours, PourPayload::Unchanged);

            // t = 40.0 ms: PoursUpdated -> flushes immediately despite only 7 ms elapsed!
            now.set(40.0);
            assert_eq!(
                obs.on_event(RouteEvent::PoursUpdated {
                    zones: vec![dummy_zone()],
                }),
                ControlFlow::Continue(())
            );
            assert_eq!(updates.borrow().len(), 3);
            assert_eq!(updates.borrow()[2].event_meta.kind, EventKind::PoursUpdated);
            assert!(matches!(
                updates.borrow()[2].frame.pours,
                PourPayload::Updated { .. }
            ));

            // t = 41.0 ms: PhaseStarted -> flushes immediately despite only 1 ms elapsed,
            // and skips pour triangulation because pour_revision (1) is unchanged!
            now.set(41.0);
            assert_eq!(
                obs.on_event(RouteEvent::PhaseStarted {
                    phase: RoutePhase::PostOpt,
                }),
                ControlFlow::Continue(())
            );
            assert_eq!(updates.borrow().len(), 4);
            assert_eq!(updates.borrow()[3].active_phase, "Post-Opt");
            assert_eq!(updates.borrow()[3].frame.pours, PourPayload::Unchanged);
            assert_eq!(obs.last_sent_pour_revision(), Some(1));
        }

        assert_eq!(store.len(), 6);
    }

    #[test]
    fn start_run_routes_drum_sequencer_riser_and_supports_get_frame_pour_diffing() {
        let pcb_text = fs::read_to_string(fixture_path("drum_sequencer_riser.kicad_pcb")).unwrap();
        let mut session = Session::new();
        session.load_board(&pcb_text, None).unwrap();

        let mut progress_count = 0usize;
        let result = session
            .start_run(11, "shape", |_update| {
                progress_count += 1;
                ControlFlow::Continue(())
            })
            .unwrap();

        assert_eq!(session.active_run_id(), 11);
        assert_eq!(
            session.timeline.as_ref().unwrap().limits(),
            TimelineLimits::WASM
        );
        assert_eq!(TimelineLimits::WASM.max_events, 4_096);
        assert!(result.total_events > 0);
        assert!(progress_count > 0);
        assert!(result.meta_json.contains("\"totalEvents\":"));
        assert!(result.meta_json.contains("\"eventMeta\":"));
        assert!(result.meta_json.contains("\"evictedCount\":"));

        // Stale run_id is rejected by get_frame
        assert!(session.get_frame(999, 0, None).is_err());

        // Frame 0 has pour_revision 0; passing known_pour_revision = Some(0) skips pours,
        // while passing Some(1) emits Cleared.
        let f0_unchanged = session.get_frame(11, 0, Some(0)).unwrap();
        assert_eq!(f0_unchanged.frame.pours, PourPayload::Unchanged);
        let f0_cleared = session.get_frame(11, 0, Some(1)).unwrap();
        assert_eq!(f0_cleared.frame.pours, PourPayload::Cleared);
    }

    #[test]
    fn get_frame_handles_pour_revision_skip_retriangulate_and_zero_reset() {
        let mut builder = Board::builder("pour_scrub_test", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        builder.add_net("GND");
        let board = builder.build();
        let gnd = board.nets[0].id;
        let origin = (10_000_000, 10_000_000);

        let mut store = TimelineStore::new(&board);
        // Frame 0: PhaseStarted (pour_revision == 0, no pours)
        store.push(RouteEvent::PhaseStarted {
            phase: RoutePhase::SignalRouting,
        });
        // Frame 1: PoursUpdated (pour_revision == 1, non-empty pour)
        store.push(RouteEvent::PoursUpdated {
            zones: vec![FilledZone {
                net: gnd,
                layer: LayerId::BOTTOM,
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::new(vec![
                    Point::mm(1.0, 1.0),
                    Point::mm(19.0, 1.0),
                    Point::mm(19.0, 19.0),
                    Point::mm(1.0, 19.0),
                ]))],
            }],
        });
        // Frame 2: PhaseStarted (still pour_revision == 1)
        store.push(RouteEvent::PhaseStarted {
            phase: RoutePhase::PostOpt,
        });

        let session = Session {
            board: Some(board),
            reference: None,
            timeline: Some(store),
            origin_nm: origin,
            active_run_id: 42,
        };

        // 1. Re-triangulate on demand when snapshot.pour_revision (1) != known_pour_revision (0)
        let f1_updated = session.get_frame(42, 1, Some(0)).unwrap();
        assert_eq!(f1_updated.frame.frame_index, 1);
        assert_eq!(f1_updated.frame.pour_revision, 1);
        match &f1_updated.frame.pours {
            PourPayload::Updated {
                vertices,
                indices,
                ranges,
            } => {
                assert!(!vertices.is_empty());
                assert!(!indices.is_empty());
                assert_eq!(indices.len() % 3, 0);
                assert_eq!(ranges.len(), 1);
            }
            other => panic!("expected Updated pours for frame 1, got {other:?}"),
        }

        // 2. Skip pour triangulation on adjacent frame 2 sharing pour_revision == 1
        let f2_skipped = session.get_frame(42, 2, Some(1)).unwrap();
        assert_eq!(f2_skipped.frame.frame_index, 2);
        assert_eq!(f2_skipped.frame.pour_revision, 1);
        assert_eq!(f2_skipped.frame.pours, PourPayload::Unchanged);
        assert!(
            f2_skipped
                .frame
                .meta_json()
                .contains("\"poursChanged\":false")
        );

        // 3. Explicit Cleared (pours: null) when scrubbing back to pour_revision == 0 from rev 1
        let f0_reset = session.get_frame(42, 0, Some(1)).unwrap();
        assert_eq!(f0_reset.frame.frame_index, 0);
        assert_eq!(f0_reset.frame.pour_revision, 0);
        assert_eq!(f0_reset.frame.pours, PourPayload::Cleared);
        let f0_meta = f0_reset.frame.meta_json();
        assert!(f0_meta.contains("\"poursChanged\":true"));
        assert!(f0_meta.contains("\"pourRanges\":null"));

        // 4. Out-of-bounds frame_index clamps to the final frame (index 2)
        let f_clamped = session.get_frame(42, 999, Some(1)).unwrap();
        assert_eq!(f_clamped.frame.frame_index, 2);
        assert_eq!(f_clamped.frame.pours, PourPayload::Unchanged);
    }

    #[test]
    fn wasm_timeline_compaction_preserves_zero_based_window_and_folded_baseline() {
        let mut builder = Board::builder("wasm_compact", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        builder.add_net("GND");
        builder.add_net("SIG");
        let board = builder.build();
        let gnd = board.nets[0].id;
        let sig = board.nets[1].id;
        let origin = (10_000_000, 10_000_000);

        let mut store = TimelineStore::with_limits(&board, TimelineLimits::WASM);
        let now = Cell::new(0.0_f64);
        let updates: RefCell<Vec<ProgressUpdate>> = RefCell::new(Vec::new());

        {
            let mut obs = ProgressObserver::new(
                &board,
                origin,
                &mut store,
                || now.get(),
                |u| {
                    updates.borrow_mut().push(u);
                    ControlFlow::Continue(())
                },
            );

            // Seed early copper & pours that will be folded into the baseline upon compaction.
            assert_eq!(
                obs.on_event(RouteEvent::NetRouted {
                    net: gnd,
                    tracks: vec![Track {
                        net: gnd,
                        layer: LayerId::TOP,
                        start: Point::mm(1.0, 1.0),
                        end: Point::mm(6.0, 1.0),
                        width: Nm::from_um(250),
                    }],
                    vias: Vec::new(),
                }),
                ControlFlow::Continue(())
            );
            assert_eq!(
                obs.on_event(RouteEvent::PoursUpdated {
                    zones: vec![FilledZone {
                        net: gnd,
                        layer: LayerId::BOTTOM,
                        kind: FilledZoneKind::Pour,
                        clearance: None,
                        polygons: vec![FilledPolygon::solid(Polygon::new(vec![
                            Point::mm(1.0, 1.0),
                            Point::mm(19.0, 1.0),
                            Point::mm(19.0, 19.0),
                            Point::mm(1.0, 19.0),
                        ]))],
                    }],
                }),
                ControlFlow::Continue(())
            );

            // Exceed TimelineLimits::WASM (4_096) to force rolling-window compaction.
            let extra_events = TimelineLimits::WASM.max_events + 50;
            for i in 0..extra_events {
                now.set(1_000.0 + i as f64);
                assert_eq!(
                    obs.on_event(RouteEvent::NetRouted {
                        net: sig,
                        tracks: vec![Track {
                            net: sig,
                            layer: LayerId::TOP,
                            start: Point::mm(2.0, 4.0),
                            end: Point::mm(8.0, 4.0),
                            width: Nm::from_um(200),
                        }],
                        vias: Vec::new(),
                    }),
                    ControlFlow::Continue(())
                );
            }
            // Flush a final PhaseStarted so the last emitted ProgressUpdate reflects the final
            // post-compaction window state immediately.
            assert_eq!(
                obs.on_event(RouteEvent::PhaseStarted {
                    phase: RoutePhase::PostOpt,
                }),
                ControlFlow::Continue(())
            );
        }

        assert!(store.evicted_count() > 0);
        assert!(store.len() <= TimelineLimits::WASM.max_events);
        let last_update = updates.borrow().last().unwrap().clone();
        assert_eq!(last_update.evicted_count, store.evicted_count());
        assert_eq!(last_update.total_events, store.len());
        assert_eq!(last_update.frame.frame_index as usize, store.len() - 1);
        assert!(
            last_update
                .meta_json
                .contains(&format!("\"evictedCount\":{}", store.evicted_count()))
        );

        let session = Session {
            board: Some(board),
            reference: None,
            timeline: Some(store),
            origin_nm: origin,
            active_run_id: 99,
        };

        // Frame 0 in the compacted rolling window still contains folded baseline GND + SIG tracks
        // and the folded baseline pour revision (1).
        let f0 = session.get_frame(99, 0, None).unwrap();
        assert_eq!(f0.frame.frame_index, 0);
        assert_eq!(f0.frame.pour_revision, 1);
        assert_eq!(f0.frame.track_ranges.len(), 1);
        assert_eq!(f0.frame.track_ranges[0].count, 2);
        assert!(matches!(f0.frame.pours, PourPayload::Updated { .. }));
    }

    #[test]
    fn start_run_aborts_immediately_when_progress_callback_breaks() {
        let pcb_text = fs::read_to_string(fixture_path("sample_breakout.kicad_pcb")).unwrap();
        let mut session = Session::new();
        session.load_board(&pcb_text, None).unwrap();

        let mut calls = 0usize;
        let err = session
            .start_run(7, "grid", |_update| {
                calls += 1;
                ControlFlow::Break(())
            })
            .unwrap_err();

        assert_eq!(calls, 1, "run must abort after the first failing callback");
        assert!(
            err.to_lowercase().contains("cancel"),
            "expected cancellation error when callback breaks, got: {err}"
        );
        assert_eq!(
            session.active_run_id(),
            0,
            "aborted run must not update active_run_id"
        );
    }
}
