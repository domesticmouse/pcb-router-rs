//! GPUI-Kit application shell for `pcb-ui`: 4 docked regions, keyboard shortcuts, and live
//! watermark polling.

use std::sync::{Arc, RwLock};
use std::time::Duration;

use gpui_kit::base::{Disableable as _, Selectable as _};
use gpui_kit::component::button::{Button, ButtonVariants as _};
use gpui_kit::component::checkbox::Checkbox;
use gpui_kit::component::select::{SearchableVec, Select, SelectEvent, SelectState};
use gpui_kit::component::slider::{Slider, SliderEvent, SliderState};
use gpui_kit::component::tab::{Tab, TabBar};
use gpui_kit::component::tooltip::Tooltip;
use gpui_kit::component::{ActiveTheme as _, Sizable as _};
use gpui_kit::{
    AnyElement, AppContext as _, Context, Div, Entity, FocusHandle, Focusable,
    InteractiveElement as _, IntoElement, KeyDownEvent, ParentElement as _, Render, SharedString,
    StatefulInteractiveElement as _, Styled, Subscription, Task, Window, div, px, rgb,
};
use pcb_core::{Board, LayerId, RoutePhase};
use pcb_harness::FixtureSummary;
use pcb_trace::{TimelineStore, format_phase};

use crate::canvas::{BoardCanvas, parse_hex_rgb};
use crate::platform::{self, RunController, RunHandle};
use crate::state::{
    EngineMode, FixtureSelection, KeyShortcut, LayerVisibility, RunStatus, ScrubMode,
    resolve_key_shortcut,
};

const POLL_INTERVAL: Duration = Duration::from_millis(16);
const ELAPSED_UPDATE_STEP_MS: u64 = 250; // 4 Hz elapsed display cadence during silent passes
const DEFAULT_FIXTURE_ID: &str = "sample_breakout";
const TIMELINE_SLIDER_MIN_WIDTH: f32 = 120.0;
const TIMELINE_LIVE_BTN_WIDTH: f32 = 72.0;
const TIMELINE_COUNTER_WIDTH: f32 = 104.0;
const TIMELINE_EVENT_LABEL_WIDTH: f32 = 320.0;

/// Root GPUI view composing the toolbar, layer sidebar, isolated `BoardCanvas`, and timeline bar.
pub struct PcbViewerApp {
    controller: Arc<RunController>,
    focus_handle: FocusHandle,
    fixtures: Vec<FixtureSummary>,
    fixture_select: Entity<SelectState<SearchableVec<SharedString>>>,
    fixture_selection: FixtureSelection,
    board: Option<Arc<Board>>,
    mode: EngineMode,
    visibility: LayerVisibility,
    scrub_mode: ScrubMode,
    active_run: Option<RunHandle>,
    static_store: Option<(u64, Arc<RwLock<TimelineStore>>)>,
    error_banner: Option<String>,
    canvas: Entity<BoardCanvas>,
    timeline_slider: Entity<SliderState>,
    poll_task: Option<Task<()>>,
    last_seen_events: usize,
    last_seen_evicted: usize,
    last_seen_status: RunStatus,
    last_elapsed_bucket: u64,
    _subscriptions: Vec<Subscription>,
}

impl Focusable for PcbViewerApp {
    fn focus_handle(&self, _cx: &gpui_kit::App) -> FocusHandle {
        self.focus_handle.clone()
    }
}

impl PcbViewerApp {
    /// Construct the application view, discover fixtures, and load the initial board in
    /// `KiCadReference` mode.
    pub fn new(
        controller: Arc<RunController>,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Self {
        let focus_handle = cx.focus_handle();
        focus_handle.focus(window, cx);

        let canvas = cx.new(|_| BoardCanvas::new());
        let timeline_slider = cx.new(|_| SliderState::new().min(0.0).max(0.0).step(1.0));

        let (fixtures, mut error_banner) = match platform::list_fixtures() {
            Ok(list) => (list, None),
            Err(err) => (Vec::new(), Some(err)),
        };

        let initial_idx = fixtures
            .iter()
            .position(|f| f.id == DEFAULT_FIXTURE_ID)
            .or_else(|| (!fixtures.is_empty()).then_some(0));

        let select_items: SearchableVec<SharedString> = fixtures
            .iter()
            .map(|f| SharedString::from(f.id.clone()))
            .collect::<Vec<_>>()
            .into();

        let selected_index_path =
            initial_idx.map(|row| gpui_kit::component::IndexPath::default().row(row));
        let fixture_select =
            cx.new(|cx| SelectState::new(select_items, selected_index_path, window, cx));

        let mut subscriptions = Vec::new();
        subscriptions.push(cx.subscribe_in(
            &fixture_select,
            window,
            |this, _state, event: &SelectEvent<SearchableVec<SharedString>>, window, cx| {
                if let SelectEvent::Confirm(Some(id)) = event {
                    let id_str = id.to_string();
                    if this.fixture_selection.should_load(&id_str) {
                        this.load_fixture_by_id(&id_str, window, cx);
                    }
                    this.focus_handle.focus(window, cx);
                }
            },
        ));

        subscriptions.push(cx.subscribe_in(
            &timeline_slider,
            window,
            |this, _state, event: &SliderEvent, window, cx| {
                let value = match event {
                    SliderEvent::Change(v) | SliderEvent::Release(v) => v.end(),
                };
                let target_idx = value.max(0.0).round() as usize;
                this.scrub_to_index(target_idx, cx);
                if should_refocus_after_slider_event(event) {
                    this.focus_handle.focus(window, cx);
                }
            },
        ));

        let initial_id = initial_idx.map(|i| fixtures[i].id.clone());
        let fixture_selection =
            FixtureSelection::new(fixtures.iter().map(|f| f.id.clone()).collect());
        let mut app = Self {
            controller,
            focus_handle,
            fixtures,
            fixture_select,
            fixture_selection,
            board: None,
            mode: EngineMode::KiCadReference,
            visibility: LayerVisibility::default(),
            scrub_mode: ScrubMode::FollowLive,
            active_run: None,
            static_store: None,
            error_banner: error_banner.take(),
            canvas,
            timeline_slider,
            poll_task: None,
            last_seen_events: 0,
            last_seen_evicted: 0,
            last_seen_status: RunStatus::Idle,
            last_elapsed_bucket: 0,
            _subscriptions: subscriptions,
        };

        if let Some(id) = initial_id {
            app.load_fixture_by_id(&id, window, cx);
        }

        app
    }

    fn current_event_count(&self) -> usize {
        if self.mode.is_routed() {
            self.active_run.as_ref().map_or(0, RunHandle::event_count)
        } else {
            self.static_store.as_ref().map_or(0, |_| 1)
        }
    }

    fn current_status(&self) -> RunStatus {
        if self.mode.is_routed() {
            self.active_run
                .as_ref()
                .map_or(RunStatus::Idle, RunHandle::status)
        } else {
            RunStatus::Idle
        }
    }

    fn sync_window_counts(&mut self) -> (usize, usize) {
        if self.mode.is_routed() {
            if let Some(handle) = &self.active_run {
                let (len, evicted) = {
                    let guard = handle.store.read().unwrap_or_else(|e| e.into_inner());
                    (guard.len(), guard.evicted_count())
                };
                let delta_evicted = evicted.saturating_sub(self.last_seen_evicted);
                if delta_evicted > 0 {
                    self.scrub_mode.adjust_for_eviction(delta_evicted);
                }
                self.last_seen_events = len;
                self.last_seen_evicted = evicted;
                return (len, evicted);
            }
            (0, 0)
        } else {
            (self.static_store.as_ref().map_or(0, |_| 1), 0)
        }
    }

    fn load_fixture_by_id(&mut self, id: &str, window: &mut Window, cx: &mut Context<Self>) {
        let loaded = self
            .fixture_selection
            .apply_load_result(id, platform::load_fixture(id));
        match loaded {
            Ok((board, reference)) => {
                self.controller.cancel_active();
                self.poll_task = None;
                self.active_run = None;

                let board = Arc::new(board);
                let visibility = LayerVisibility::for_board(&board);
                let static_run_id = self.controller.next_run_id();
                let static_timeline = Arc::new(RwLock::new(TimelineStore::from_static_solution(
                    &board,
                    &reference,
                    RoutePhase::SignalRouting,
                )));

                self.board = Some(Arc::clone(&board));
                self.visibility = visibility.clone();
                self.static_store = Some((static_run_id, Arc::clone(&static_timeline)));
                self.error_banner = None;
                self.scrub_mode = ScrubMode::FollowLive;
                self.last_seen_events = 1;
                self.last_seen_evicted = 0;
                self.last_seen_status = RunStatus::Idle;

                self.canvas.update(cx, |canvas, cx| {
                    canvas.set_board(
                        &board,
                        static_run_id,
                        static_timeline,
                        Some(0),
                        visibility,
                        cx,
                    );
                });

                if self.mode.is_routed() {
                    self.start_routed_run(window, cx);
                } else {
                    self.sync_slider_range(0, 0, window, cx);
                    cx.notify();
                }
            }
            Err((rollback_idx, err)) => {
                let rollback_path =
                    rollback_idx.map(|row| gpui_kit::component::IndexPath::default().row(row));
                self.fixture_select.update(cx, |select, cx| {
                    select.set_selected_index(rollback_path, window, cx);
                });
                self.error_banner = Some(format!("Failed to load fixture '{id}': {err}"));
                cx.notify();
            }
        }
    }

    fn set_mode(&mut self, mode: EngineMode, window: &mut Window, cx: &mut Context<Self>) {
        if self.mode == mode {
            return;
        }
        self.mode = mode;

        if mode.is_routed() {
            self.start_routed_run(window, cx);
        } else {
            self.controller.cancel_active();
            self.poll_task = None;
            self.active_run = None;
            self.scrub_mode = ScrubMode::FollowLive;
            self.last_seen_events = self.static_store.as_ref().map_or(0, |_| 1);
            self.last_seen_evicted = 0;
            self.last_seen_status = RunStatus::Idle;
            self.error_banner = None;

            if let Some((run_id, store)) = &self.static_store {
                let run_id = *run_id;
                let store = Arc::clone(store);
                self.canvas.update(cx, |canvas, cx| {
                    canvas.set_timeline(run_id, store, Some(0), 0, cx);
                });
            }
            self.sync_slider_range(0, 0, window, cx);
            cx.notify();
        }
    }

    fn start_routed_run(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        if !self.mode.is_routed() {
            return;
        }
        let Some(board) = self.board.as_ref().map(Arc::clone) else {
            return;
        };
        let Some(handle) = self.controller.start_run(board, self.mode) else {
            return;
        };

        self.error_banner = None;
        self.scrub_mode = ScrubMode::FollowLive;
        let (event_count, evicted_count) = {
            let guard = handle.store.read().unwrap_or_else(|e| e.into_inner());
            (guard.len(), guard.evicted_count())
        };
        self.last_seen_events = event_count;
        self.last_seen_evicted = evicted_count;
        self.last_seen_status = handle.status();
        self.last_elapsed_bucket = 0;

        let run_id = handle.run_id;
        let store = Arc::clone(&handle.store);
        let initial_frame = (event_count > 0).then(|| self.scrub_mode.effective_frame(event_count));
        self.active_run = Some(handle);

        self.canvas.update(cx, |canvas, cx| {
            canvas.set_timeline(run_id, store, initial_frame, evicted_count, cx);
        });
        let max_idx = event_count.saturating_sub(1);
        self.sync_slider_range(max_idx, initial_frame.unwrap_or(0), window, cx);
        self.spawn_poll_task(window, cx);
        cx.notify();
    }

    fn stop_run(&mut self, cx: &mut Context<Self>) {
        self.controller.cancel_active();
        if let Some(handle) = &self.active_run {
            handle.cancel();
            self.last_seen_status = handle.status();
        }
        cx.notify();
    }

    fn sync_slider_range(
        &mut self,
        max_index: usize,
        value_index: usize,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        self.timeline_slider.update(cx, |slider, cx| {
            slider.set_max(max_index as f32, window, cx);
            slider.set_value(value_index.min(max_index) as f32, window, cx);
        });
    }

    fn spawn_poll_task(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        let task = cx.spawn_in(window, async move |weak, cx| {
            loop {
                cx.background_executor().timer(POLL_INTERVAL).await;

                let keep_polling = weak
                    .update_in(cx, |this, window, cx| {
                        let Some(handle) = this.active_run.clone() else {
                            return false;
                        };

                        let approx_events = handle.event_count();
                        let approx_evicted = handle.evicted_count();
                        let status = handle.status();
                        let elapsed_bucket =
                            handle.elapsed().as_millis() as u64 / ELAPSED_UPDATE_STEP_MS;

                        let timeline_changed = approx_events != this.last_seen_events
                            || approx_evicted != this.last_seen_evicted;
                        let status_changed = status != this.last_seen_status;
                        let elapsed_changed = elapsed_bucket != this.last_elapsed_bucket;

                        if timeline_changed || status_changed || elapsed_changed {
                            this.last_seen_status = status.clone();
                            this.last_elapsed_bucket = elapsed_bucket;

                            if let RunStatus::Error(msg) = &status {
                                this.error_banner = Some(msg.clone());
                            }

                            if timeline_changed {
                                let (event_count, evicted_count) = {
                                    let guard =
                                        handle.store.read().unwrap_or_else(|e| e.into_inner());
                                    (guard.len(), guard.evicted_count())
                                };
                                let became_non_empty =
                                    this.last_seen_events == 0 && event_count > 0;
                                let delta_evicted =
                                    evicted_count.saturating_sub(this.last_seen_evicted);
                                this.last_seen_events = event_count;
                                this.last_seen_evicted = evicted_count;

                                if delta_evicted > 0 {
                                    this.scrub_mode.adjust_for_eviction(delta_evicted);
                                }

                                let max_idx = event_count.saturating_sub(1);
                                let effective = (event_count > 0)
                                    .then(|| this.scrub_mode.effective_frame(event_count));
                                this.sync_slider_range(max_idx, effective.unwrap_or(0), window, cx);

                                // Notify BoardCanvas in FollowLive mode, on first event arrival,
                                // or when compaction shifted the rolling window; never repaint on
                                // ordinary watermark ticks while Pinned.
                                if this.scrub_mode.is_live()
                                    || delta_evicted > 0
                                    || became_non_empty
                                {
                                    this.canvas.update(cx, |canvas, cx| {
                                        canvas.set_frame(effective, evicted_count, cx);
                                    });
                                }
                            }

                            // Notify root chrome (toolbar status badge, elapsed time, timeline bar).
                            cx.notify();
                        }

                        status.is_active()
                    })
                    .unwrap_or(false);

                if !keep_polling {
                    break;
                }
            }
        });
        self.poll_task = Some(task);
    }

    fn scrub_to_index(&mut self, index: usize, cx: &mut Context<Self>) {
        let (total, evicted) = self.sync_window_counts();
        self.scrub_mode.scrub_to(index, total);
        let frame = (total > 0).then(|| self.scrub_mode.effective_frame(total));
        self.canvas.update(cx, |canvas, cx| {
            canvas.set_frame(frame, evicted, cx);
        });
        cx.notify();
    }

    fn step_back(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        if !self.mode.is_routed() {
            return;
        }
        let (total, evicted) = self.sync_window_counts();
        self.scrub_mode.step_back(total);
        let frame = (total > 0).then(|| self.scrub_mode.effective_frame(total));
        let max_idx = total.saturating_sub(1);
        self.sync_slider_range(max_idx, frame.unwrap_or(0), window, cx);
        self.canvas.update(cx, |canvas, cx| {
            canvas.set_frame(frame, evicted, cx);
        });
        cx.notify();
    }

    fn step_forward(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        if !self.mode.is_routed() {
            return;
        }
        let (total, evicted) = self.sync_window_counts();
        self.scrub_mode.step_forward(total);
        let frame = (total > 0).then(|| self.scrub_mode.effective_frame(total));
        let max_idx = total.saturating_sub(1);
        self.sync_slider_range(max_idx, frame.unwrap_or(0), window, cx);
        self.canvas.update(cx, |canvas, cx| {
            canvas.set_frame(frame, evicted, cx);
        });
        cx.notify();
    }

    fn toggle_live(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        let (total, evicted) = self.sync_window_counts();
        if self.scrub_mode.is_live() {
            let cur = self.scrub_mode.effective_frame(total);
            self.scrub_mode = ScrubMode::Pinned(cur);
        } else {
            self.scrub_mode.follow_live();
            let frame = (total > 0).then(|| self.scrub_mode.effective_frame(total));
            let max_idx = total.saturating_sub(1);
            self.sync_slider_range(max_idx, frame.unwrap_or(0), window, cx);
            self.canvas.update(cx, |canvas, cx| {
                canvas.set_frame(frame, evicted, cx);
            });
        }
        cx.notify();
    }

    fn sync_visibility_to_canvas(&self, cx: &mut Context<Self>) {
        let vis = self.visibility.clone();
        self.canvas.update(cx, |canvas, cx| {
            canvas.set_visibility(vis, cx);
        });
    }

    fn toggle_copper_layer(&mut self, layer: LayerId, cx: &mut Context<Self>) {
        self.visibility.toggle_layer(layer);
        self.sync_visibility_to_canvas(cx);
        cx.notify();
    }

    fn handle_key_down(
        &mut self,
        event: &KeyDownEvent,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        let mods = &event.keystroke.modifiers;
        let Some(shortcut) = resolve_key_shortcut(
            event.keystroke.key.as_str(),
            mods.platform,
            mods.control,
            mods.alt,
        ) else {
            return;
        };
        match shortcut {
            KeyShortcut::FitBoard => {
                self.canvas.update(cx, |canvas, cx| canvas.request_fit(cx));
                cx.stop_propagation();
            }
            KeyShortcut::StepBack => {
                self.step_back(window, cx);
                cx.stop_propagation();
            }
            KeyShortcut::StepForward => {
                self.step_forward(window, cx);
                cx.stop_propagation();
            }
            KeyShortcut::ToggleLayer(idx) => {
                if let Some(board) = &self.board
                    && self.visibility.toggle_layer_index(board, idx)
                {
                    self.sync_visibility_to_canvas(cx);
                    cx.notify();
                    cx.stop_propagation();
                }
            }
        }
    }

    fn active_event_label(&self) -> String {
        let total = self.current_event_count();
        if total == 0 {
            return "Waiting for events...".to_string();
        }
        let frame = self.scrub_mode.effective_frame(total);
        // Acquire read lock briefly and drop before returning (never held across cx.notify()).
        let meta = self.active_run.as_ref().and_then(|run| {
            let guard = run.store.read().unwrap_or_else(|e| e.into_inner());
            guard.event_meta(frame)
        });
        match meta {
            Some(m) => m.format_label(self.board.as_deref()),
            None => format!("Event {}", frame + 1),
        }
    }

    fn render_toolbar(&mut self, _window: &mut Window, cx: &mut Context<Self>) -> Div {
        let bg = cx.theme().secondary;
        let border = cx.theme().border;
        let fg = cx.theme().foreground;
        let muted = cx.theme().muted_foreground;

        let status = self.current_status();
        let is_active = status.is_active();
        let event_count = self.current_event_count();
        let phase_label = self
            .active_run
            .as_ref()
            .and_then(RunHandle::current_phase)
            .map(format_phase);
        let elapsed_str = self
            .active_run
            .as_ref()
            .map(|r| format!("{:.1}s", r.elapsed().as_secs_f64()));

        let status_color = match &status {
            RunStatus::Running => rgb(0x38bdf8),
            RunStatus::Stopping => rgb(0xfbbf24),
            RunStatus::Finished => rgb(0x4ade80),
            RunStatus::Cancelled => rgb(0x94a3b8),
            RunStatus::Error(_) => rgb(0xf87171),
            RunStatus::Idle => rgb(0x94a3b8),
        };

        let mut badge_parts = vec![status.label().to_string()];
        if self.mode.is_routed() {
            if let Some(phase) = phase_label {
                badge_parts.push(phase.to_string());
            }
            if let Some(el) = elapsed_str {
                badge_parts.push(el);
            }
            badge_parts.push(format!("{event_count} events"));
        }
        let status_summary = badge_parts.join(" · ");

        let mut mode_bar = TabBar::new("engine-mode-tabs")
            .segmented()
            .small()
            .selected_index(self.mode.to_index())
            .on_click(cx.listener(|this, ix: &usize, window, cx| {
                if let Some(mode) = EngineMode::from_index(*ix) {
                    this.set_mode(mode, window, cx);
                    this.focus_handle.focus(window, cx);
                }
            }));
        for mode in EngineMode::ALL {
            mode_bar = mode_bar.child(Tab::new().label(mode.label()));
        }

        let run_stop_btn = if is_active {
            Button::new("btn-stop")
                .small()
                .danger()
                .label("Stop")
                .on_click(cx.listener(|this, _, window, cx| {
                    this.stop_run(cx);
                    this.focus_handle.focus(window, cx);
                }))
        } else {
            Button::new("btn-run")
                .small()
                .primary()
                .disabled(!self.mode.is_routed() || self.board.is_none())
                .label("Run")
                .on_click(cx.listener(|this, _, window, cx| {
                    this.start_routed_run(window, cx);
                    this.focus_handle.focus(window, cx);
                }))
        };

        let fit_btn = Button::new("btn-fit")
            .small()
            .outline()
            .label("Fit (F)")
            .on_click(cx.listener(|this, _, window, cx| {
                this.canvas.update(cx, |c, cx| c.request_fit(cx));
                this.focus_handle.focus(window, cx);
            }));

        div()
            .flex()
            .flex_row()
            .items_center()
            .justify_between()
            .gap_3()
            .px_3()
            .py_2()
            .bg(bg)
            .border_b_1()
            .border_color(border)
            .child(
                div()
                    .flex()
                    .flex_row()
                    .items_center()
                    .gap_2()
                    .child(div().w(px(200.0)).child(
                        Select::new(&self.fixture_select).small().placeholder(
                            if self.fixtures.is_empty() {
                                "No fixtures"
                            } else {
                                "Select fixture"
                            },
                        ),
                    ))
                    .child(mode_bar)
                    .child(run_stop_btn)
                    .child(fit_btn),
            )
            .child(
                div()
                    .flex()
                    .flex_row()
                    .items_center()
                    .gap_2()
                    .text_xs()
                    .text_color(fg)
                    .child(div().size(px(8.0)).rounded_full().bg(status_color))
                    .child(div().text_color(muted).child(status_summary)),
            )
    }

    fn render_sidebar(&mut self, _window: &mut Window, cx: &mut Context<Self>) -> Div {
        let bg = cx.theme().sidebar;
        let border = cx.theme().border;
        let muted = cx.theme().muted_foreground;

        let mut copper_rows: Vec<Div> = Vec::new();
        if let Some(board) = self.board.as_ref().map(Arc::clone) {
            for (idx, layer) in board.layers.iter().enumerate() {
                let layer_id = layer.id;
                let checked = self.visibility.is_layer_visible(layer_id);
                let swatch_rgb = parse_hex_rgb(pcb_core::layer_color(&board, layer_id));
                let label = if idx < 9 {
                    format!("{} [{}]", layer.name, idx + 1)
                } else {
                    layer.name.clone()
                };
                copper_rows.push(
                    div()
                        .flex()
                        .flex_row()
                        .items_center()
                        .gap_2()
                        .py_1()
                        .child(div().size(px(10.0)).rounded_sm().bg(rgb(swatch_rgb)))
                        .child(
                            Checkbox::new(("layer-cb", usize::from(layer_id.0)))
                                .small()
                                .checked(checked)
                                .label(label)
                                .on_click(cx.listener(move |this, _checked, window, cx| {
                                    this.toggle_copper_layer(layer_id, cx);
                                    this.focus_handle.focus(window, cx);
                                })),
                        ),
                );
            }
        }

        let outline_cb = Checkbox::new("overlay-outline")
            .small()
            .checked(self.visibility.outline)
            .label("Outline / Cutouts")
            .on_click(cx.listener(|this, _checked, window, cx| {
                this.visibility.outline = !this.visibility.outline;
                this.sync_visibility_to_canvas(cx);
                this.focus_handle.focus(window, cx);
                cx.notify();
            }));
        let pads_cb = Checkbox::new("overlay-pads")
            .small()
            .checked(self.visibility.pads)
            .label("Pads")
            .on_click(cx.listener(|this, _checked, window, cx| {
                this.visibility.pads = !this.visibility.pads;
                this.sync_visibility_to_canvas(cx);
                this.focus_handle.focus(window, cx);
                cx.notify();
            }));
        let vias_cb = Checkbox::new("overlay-vias")
            .small()
            .checked(self.visibility.vias)
            .label("Vias")
            .on_click(cx.listener(|this, _checked, window, cx| {
                this.visibility.vias = !this.visibility.vias;
                this.sync_visibility_to_canvas(cx);
                this.focus_handle.focus(window, cx);
                cx.notify();
            }));
        let keepouts_cb = Checkbox::new("overlay-keepouts")
            .small()
            .checked(self.visibility.keepouts)
            .label("Keepouts")
            .on_click(cx.listener(|this, _checked, window, cx| {
                this.visibility.keepouts = !this.visibility.keepouts;
                this.sync_visibility_to_canvas(cx);
                this.focus_handle.focus(window, cx);
                cx.notify();
            }));
        let pours_cb = Checkbox::new("overlay-pours")
            .small()
            .checked(self.visibility.pours)
            .label("Copper Pours")
            .on_click(cx.listener(|this, _checked, window, cx| {
                this.visibility.pours = !this.visibility.pours;
                this.sync_visibility_to_canvas(cx);
                this.focus_handle.focus(window, cx);
                cx.notify();
            }));

        let mut sidebar = div()
            .w(px(220.0))
            .h_full()
            .flex()
            .flex_col()
            .gap_2()
            .p_3()
            .bg(bg)
            .border_r_1()
            .border_color(border)
            .child(div().text_xs().text_color(muted).child("COPPER LAYERS"));

        for row in copper_rows {
            sidebar = sidebar.child(row);
        }

        sidebar
            .child(
                div()
                    .mt_3()
                    .pt_2()
                    .border_t_1()
                    .border_color(border)
                    .text_xs()
                    .text_color(muted)
                    .child("OVERLAYS"),
            )
            .child(outline_cb)
            .child(pads_cb)
            .child(vias_cb)
            .child(keepouts_cb)
            .child(pours_cb)
    }

    fn render_timeline_bar(&mut self, _window: &mut Window, cx: &mut Context<Self>) -> Div {
        let bg = cx.theme().secondary;
        let border = cx.theme().border;
        let muted = cx.theme().muted_foreground;
        let fg = cx.theme().foreground;

        if !self.mode.is_routed() {
            return div()
                .h(px(44.0))
                .px_3()
                .flex()
                .flex_row()
                .items_center()
                .justify_between()
                .bg(bg)
                .border_t_1()
                .border_color(border)
                .text_xs()
                .text_color(muted)
                .child(
                    "KiCad Reference (read-only) — switch to GridRouter or ShapeRouter to record a live routing timeline",
                );
        }

        let total = self.current_event_count();
        let frame = self.scrub_mode.effective_frame(total);
        let is_live = self.scrub_mode.is_live();
        let frame_counter = if total == 0 {
            "0 / 0".to_string()
        } else {
            format!("{} / {}", frame + 1, total)
        };
        let event_label = self.active_event_label();
        let tooltip_text = event_label.clone();
        let mono_font = cx.theme().mono_font_family.clone();

        let step_back_btn = Button::new("btn-step-back")
            .small()
            .outline()
            .flex_shrink_0()
            .disabled(total == 0 || frame == 0)
            .label("<")
            .on_click(cx.listener(|this, _, window, cx| {
                this.step_back(window, cx);
                this.focus_handle.focus(window, cx);
            }));

        let step_fwd_btn = Button::new("btn-step-fwd")
            .small()
            .outline()
            .flex_shrink_0()
            .disabled(total == 0 || frame + 1 >= total)
            .label(">")
            .on_click(cx.listener(|this, _, window, cx| {
                this.step_forward(window, cx);
                this.focus_handle.focus(window, cx);
            }));

        let live_btn = Button::new("btn-live")
            .small()
            .outline()
            .w(px(TIMELINE_LIVE_BTN_WIDTH))
            .flex_shrink_0()
            .selected(is_live)
            .label(if is_live { "Live ●" } else { "Live" })
            .on_click(cx.listener(|this, _, window, cx| {
                this.toggle_live(window, cx);
                this.focus_handle.focus(window, cx);
            }));

        div()
            .h(px(44.0))
            .px_3()
            .flex()
            .flex_row()
            .items_center()
            .gap_3()
            .bg(bg)
            .border_t_1()
            .border_color(border)
            .child(step_back_btn)
            .child(step_fwd_btn)
            .child(
                div()
                    .flex_1()
                    .min_w(px(TIMELINE_SLIDER_MIN_WIDTH))
                    .child(Slider::new(&self.timeline_slider)),
            )
            .child(live_btn)
            .child(
                div()
                    .w(px(TIMELINE_COUNTER_WIDTH))
                    .flex_shrink_0()
                    .truncate()
                    .text_xs()
                    .font_family(mono_font)
                    .text_right()
                    .text_color(muted)
                    .child(frame_counter),
            )
            .child(
                div()
                    .id("timeline-event-label")
                    .w(px(TIMELINE_EVENT_LABEL_WIDTH))
                    .flex_shrink_0()
                    .truncate()
                    .text_xs()
                    .text_color(fg)
                    .tooltip(move |window, cx| Tooltip::new(tooltip_text.clone()).build(window, cx))
                    .child(event_label),
            )
    }

    fn render_error_banner(&mut self, cx: &mut Context<Self>) -> Option<AnyElement> {
        let msg = self.error_banner.clone()?;
        let dismiss_btn = Button::new("btn-dismiss-error")
            .xsmall()
            .ghost()
            .label("Dismiss")
            .on_click(cx.listener(|this, _, window, cx| {
                this.error_banner = None;
                this.focus_handle.focus(window, cx);
                cx.notify();
            }));

        Some(
            div()
                .px_3()
                .py_1()
                .flex()
                .flex_row()
                .items_center()
                .justify_between()
                .bg(rgb(0x450a0a))
                .border_b_1()
                .border_color(rgb(0x991b1b))
                .text_xs()
                .text_color(rgb(0xfecaca))
                .child(msg)
                .child(dismiss_btn)
                .into_any_element(),
        )
    }
}

impl Render for PcbViewerApp {
    fn render(&mut self, window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        let toolbar = self.render_toolbar(window, cx);
        let error_banner = self.render_error_banner(cx);
        let sidebar = self.render_sidebar(window, cx);
        let timeline_bar = self.render_timeline_bar(window, cx);

        let mut root = div()
            .id("pcb-ui-root")
            .size_full()
            .flex()
            .flex_col()
            .bg(cx.theme().background)
            .text_color(cx.theme().foreground)
            .track_focus(&self.focus_handle)
            .on_key_down(cx.listener(|this, event: &KeyDownEvent, window, cx| {
                this.handle_key_down(event, window, cx);
            }))
            .child(toolbar);

        if let Some(banner) = error_banner {
            root = root.child(banner);
        }

        root.child(
            div()
                .flex_1()
                .min_h_0()
                .flex()
                .flex_row()
                .child(sidebar)
                .child(
                    div()
                        .flex_1()
                        .min_w_0()
                        .size_full()
                        .child(self.canvas.clone()),
                ),
        )
        .child(timeline_bar)
    }
}

/// Returns `true` when focus should return to the root app view so scrubbing the timeline slider
/// never traps keyboard shortcuts (`F`, `Left`/`Right`, `1`–`9`).
const fn should_refocus_after_slider_event(event: &SliderEvent) -> bool {
    matches!(event, SliderEvent::Release(_))
}

#[cfg(test)]
mod tests {
    use gpui_kit::component::slider::{SliderEvent, SliderValue};

    use super::should_refocus_after_slider_event;

    #[test]
    fn slider_release_refocuses_root_while_drag_change_does_not() {
        assert!(!should_refocus_after_slider_event(&SliderEvent::Change(
            SliderValue::Single(3.0)
        )));
        assert!(should_refocus_after_slider_event(&SliderEvent::Release(
            SliderValue::Single(3.0)
        )));
    }
}
