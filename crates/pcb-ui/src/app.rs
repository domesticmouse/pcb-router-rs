//! GPUI-Kit application shell for `pcb-ui`: 4 docked regions, keyboard shortcuts, background
//! `.kicad_pcb` loading, local file picker, and lock-free `RoutingSession` polling.

use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

use gpui_kit::base::{Disableable as _, Selectable as _};
use gpui_kit::component::button::{Button, ButtonVariants as _};
use gpui_kit::component::checkbox::Checkbox;
use gpui_kit::component::select::{SearchableVec, Select, SelectEvent, SelectState};
use gpui_kit::component::slider::{Slider, SliderEvent, SliderState};
use gpui_kit::component::tab::{Tab, TabBar};
use gpui_kit::component::tooltip::Tooltip;
use gpui_kit::component::{ActiveTheme as _, IndexPath, Sizable as _};
use gpui_kit::{
    AnyElement, AppContext as _, Context, Div, Entity, FocusHandle, Focusable,
    InteractiveElement as _, IntoElement, KeyDownEvent, ParentElement as _, PathPromptOptions,
    Render, SharedString, StatefulInteractiveElement as _, Styled, Subscription, Task, Window, div,
    px, rgb,
};
use pcb_core::{Board, LayerId};
use pcb_trace::{EventMeta, format_phase};
use pcb_workbench::palette::{
    ERROR_BANNER_BG_RGB, ERROR_BANNER_BORDER_RGB, ERROR_BANNER_TEXT_RGB, parse_hex_rgb,
    status_color_rgb,
};
use pcb_workbench::session::{PollOutcome, RoutingSession, poll_interval};
use pcb_workbench::state::{
    DEFAULT_FIXTURE_ID, EngineMode, FixtureSelection, LayerVisibility, RunStatus, ScrubMode,
};

use crate::canvas::BoardCanvas;
use crate::platform::{self, BoardLoadRequest, BoardLoader, FixtureSummary, RunController};
use crate::state::{KeyShortcut, resolve_key_shortcut};

gpui_kit::actions!(pcb_ui, [OpenBoard]);

const LOAD_POLL_INTERVAL: Duration = Duration::from_millis(16);
const TIMELINE_SLIDER_MIN_WIDTH: f32 = 120.0;
const TIMELINE_LIVE_BTN_WIDTH: f32 = 72.0;
const TIMELINE_COUNTER_WIDTH: f32 = 104.0;
const TIMELINE_EVENT_LABEL_WIDTH: f32 = 320.0;

fn local_selection_id(path: &Path) -> String {
    format!("local:{}", path.display())
}

fn local_display_label(path: &Path) -> String {
    let name = path
        .file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_else(|| path.display().to_string());
    format!("{name} (local)")
}

fn request_selection_id(request: &BoardLoadRequest) -> String {
    match request {
        BoardLoadRequest::Fixture { id, .. } => id.clone(),
        BoardLoadRequest::LocalFile(path) => local_selection_id(path),
    }
}

fn selector_entries(
    pinned_local: Option<&Path>,
    fixtures: &[FixtureSummary],
) -> (Vec<String>, Vec<SharedString>) {
    let mut ids = Vec::with_capacity(fixtures.len() + usize::from(pinned_local.is_some()));
    let mut labels = Vec::with_capacity(ids.capacity());
    if let Some(path) = pinned_local {
        ids.push(local_selection_id(path));
        labels.push(SharedString::from(local_display_label(path)));
    }
    for f in fixtures {
        ids.push(f.id.clone());
        labels.push(SharedString::from(f.id.clone()));
    }
    (ids, labels)
}

fn resolve_selector_label(
    label: &str,
    pinned_local: Option<&Path>,
    fixtures_dir: &Path,
) -> (String, BoardLoadRequest) {
    if let Some(path) = pinned_local
        && label == local_display_label(path)
    {
        return (
            local_selection_id(path),
            BoardLoadRequest::LocalFile(path.to_path_buf()),
        );
    }
    (
        label.to_string(),
        BoardLoadRequest::Fixture {
            fixtures_dir: fixtures_dir.to_path_buf(),
            id: label.to_string(),
        },
    )
}

/// Root GPUI view composing the toolbar, layer sidebar, isolated `BoardCanvas`, and timeline bar.
pub struct PcbViewerApp {
    controller: Arc<RunController>,
    session: RoutingSession,
    board_loader: BoardLoader,
    load_poll_task: Option<Task<()>>,
    loading_label: Option<String>,
    focus_handle: FocusHandle,
    fixtures_dir: PathBuf,
    fixtures: Vec<FixtureSummary>,
    pinned_local: Option<PathBuf>,
    fixture_select: Entity<SelectState<SearchableVec<SharedString>>>,
    fixture_selection: FixtureSelection,
    board: Option<Arc<Board>>,
    static_run_id: u64,
    mode: EngineMode,
    visibility: LayerVisibility,
    scrub_mode: ScrubMode,
    current_event_label: Option<String>,
    error_banner: Option<String>,
    canvas: Entity<BoardCanvas>,
    timeline_slider: Entity<SliderState>,
    poll_task: Option<Task<()>>,
    _subscriptions: Vec<Subscription>,
}

impl Focusable for PcbViewerApp {
    fn focus_handle(&self, _cx: &gpui_kit::App) -> FocusHandle {
        self.focus_handle.clone()
    }
}

impl PcbViewerApp {
    /// Construct the application view, discover fixtures, and kick off an off-main-thread load of
    /// either `initial_board_path` or the default repository fixture in `KiCadReference` mode.
    pub fn new(
        controller: Arc<RunController>,
        initial_board_path: Option<PathBuf>,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Self {
        let focus_handle = cx.focus_handle();
        focus_handle.focus(window, cx);

        let canvas = cx.new(|_| BoardCanvas::new());
        let timeline_slider = cx.new(|_| SliderState::new().min(0.0).max(0.0).step(1.0));

        let fixtures_dir = platform::fixtures_dir();
        let (fixtures, mut error_banner) = match platform::list_fixtures() {
            Ok(list) => (list, None),
            Err(err) => {
                // Missing fixtures dir is non-fatal when opening an explicit local `.kicad_pcb`.
                let banner = if initial_board_path.is_some() {
                    None
                } else {
                    Some(err)
                };
                (Vec::new(), banner)
            }
        };

        let pinned_local: Option<PathBuf> = None;
        let (selection_ids, select_labels) = selector_entries(pinned_local.as_deref(), &fixtures);
        let initial_idx = if initial_board_path.is_some() {
            None
        } else {
            fixtures
                .iter()
                .position(|f| f.id == DEFAULT_FIXTURE_ID)
                .or_else(|| (!fixtures.is_empty()).then_some(0))
        };

        let select_items: SearchableVec<SharedString> = select_labels.into();
        let selected_index_path = initial_idx.map(|row| IndexPath::default().row(row));
        let fixture_select =
            cx.new(|cx| SelectState::new(select_items, selected_index_path, window, cx));

        let mut subscriptions = Vec::new();
        subscriptions.push(cx.subscribe_in(
            &fixture_select,
            window,
            |this, _state, event: &SelectEvent<SearchableVec<SharedString>>, window, cx| {
                if let SelectEvent::Confirm(Some(label)) = event {
                    let (sel_id, request) = resolve_selector_label(
                        label.as_ref(),
                        this.pinned_local.as_deref(),
                        &this.fixtures_dir,
                    );
                    if this.fixture_selection.should_load(&sel_id) {
                        this.start_board_load(request, window, cx);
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

        let initial_request = if let Some(path) = initial_board_path {
            Some(BoardLoadRequest::LocalFile(path))
        } else {
            initial_idx.map(|i| BoardLoadRequest::Fixture {
                fixtures_dir: fixtures_dir.clone(),
                id: fixtures[i].id.clone(),
            })
        };

        let fixture_selection = FixtureSelection::new(selection_ids);
        let mut app = Self {
            controller,
            session: RoutingSession::new(),
            board_loader: BoardLoader::new(),
            load_poll_task: None,
            loading_label: None,
            focus_handle,
            fixtures_dir,
            fixtures,
            pinned_local,
            fixture_select,
            fixture_selection,
            board: None,
            static_run_id: 0,
            mode: EngineMode::KiCadReference,
            visibility: LayerVisibility::default(),
            scrub_mode: ScrubMode::FollowLive,
            current_event_label: None,
            error_banner: error_banner.take(),
            canvas,
            timeline_slider,
            poll_task: None,
            _subscriptions: subscriptions,
        };

        if let Some(request) = initial_request {
            app.start_board_load(request, window, cx);
        }

        app
    }

    fn current_event_count(&self) -> usize {
        if self.mode.is_routed() {
            self.session.last_seen_events()
        } else {
            usize::from(self.session.reference_frame().is_some())
        }
    }

    fn current_status(&self) -> RunStatus {
        if self.mode.is_routed() {
            self.session.last_seen_status().clone()
        } else {
            RunStatus::Idle
        }
    }

    fn active_run_id(&self) -> u64 {
        if self.mode.is_routed() {
            self.session.active_run().map_or(0, |r| r.run_id)
        } else {
            self.static_run_id
        }
    }

    fn rebuild_selector(
        &mut self,
        select_row: Option<usize>,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        let prev_committed = self.fixture_selection.committed_id().map(str::to_string);
        let (ids, labels) = selector_entries(self.pinned_local.as_deref(), &self.fixtures);
        let mut next_sel = FixtureSelection::new(ids);
        if let Some(committed) = prev_committed {
            let _ = next_sel.apply_load_result::<(), ()>(&committed, Ok(()));
        }
        self.fixture_selection = next_sel;

        let items: SearchableVec<SharedString> = labels.into();
        let selected_path = select_row.map(|row| IndexPath::default().row(row));
        self.fixture_select.update(cx, |select, cx| {
            select.set_items(items, window, cx);
            select.set_selected_index(selected_path, window, cx);
        });
    }

    fn prompt_open_local_file(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        let receiver = cx.prompt_for_paths(PathPromptOptions {
            files: true,
            directories: false,
            multiple: false,
            prompt: Some("Open KiCad PCB".into()),
        });

        cx.spawn_in(window, async move |weak, cx| {
            if let Ok(Ok(Some(paths))) = receiver.await
                && let Some(path) = paths.into_iter().next()
            {
                let _ = weak.update_in(cx, |this, window, cx| {
                    this.open_local_file(path, window, cx);
                    this.focus_handle.focus(window, cx);
                });
            }
        })
        .detach();
    }

    fn open_local_file(&mut self, path: PathBuf, window: &mut Window, cx: &mut Context<Self>) {
        // Defer pinning `pinned_local` and rebuilding the selector until the background load
        // succeeds so failed loads never evict a previously pinned local board or leave a broken
        // entry in the dropdown.
        self.start_board_load(BoardLoadRequest::LocalFile(path), window, cx);
    }

    fn start_board_load(
        &mut self,
        request: BoardLoadRequest,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        self.loading_label = Some(request.display_label());
        self.board_loader.start_load(request);
        self.spawn_load_poll_task(window, cx);
        cx.notify();
    }

    fn spawn_load_poll_task(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        let task = cx.spawn_in(window, async move |weak, cx| {
            loop {
                cx.background_executor().timer(LOAD_POLL_INTERVAL).await;

                let keep_polling = weak
                    .update_in(cx, |this, window, cx| {
                        if let Some(comp) = this.board_loader.poll() {
                            this.apply_board_load_completion(comp.request, comp.result, window, cx);
                        }
                        this.board_loader.is_loading()
                    })
                    .unwrap_or(false);

                if !keep_polling {
                    break;
                }
            }
        });
        self.load_poll_task = Some(task);
    }

    fn apply_board_load_completion(
        &mut self,
        request: BoardLoadRequest,
        result: Result<platform::LoadedBoard, String>,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        self.loading_label = None;
        let sel_id = request_selection_id(&request);
        let label = request.display_label();

        match result {
            Ok(loaded) => {
                if let BoardLoadRequest::LocalFile(path) = &request {
                    self.pinned_local = Some(path.clone());
                    self.rebuild_selector(Some(0), window, cx);
                }
                let _ = self
                    .fixture_selection
                    .apply_load_result::<(), ()>(&sel_id, Ok(()));
                self.controller.cancel_active();
                self.poll_task = None;
                self.session.clear_run();

                let board = Arc::new(loaded.board);
                let visibility = LayerVisibility::for_board(&board);
                let static_run_id = self.controller.next_run_id();
                let reference_frame =
                    Arc::new(pcb_workbench::reference_snapshot(&board, &loaded.reference));

                self.board = Some(Arc::clone(&board));
                self.static_run_id = static_run_id;
                self.visibility = visibility.clone();
                self.session
                    .set_reference_frame(Some(Arc::clone(&reference_frame)));
                self.scrub_mode = ScrubMode::FollowLive;
                self.current_event_label = None;
                self.error_banner = if loaded.warnings.is_empty() {
                    None
                } else {
                    Some(format!("Warning: {}", loaded.warnings.join("; ")))
                };

                self.canvas.update(cx, |canvas, cx| {
                    canvas.set_board(&board, static_run_id, Some(reference_frame), visibility, cx);
                });

                if self.mode.is_routed() {
                    self.start_routed_run(window, cx);
                } else {
                    self.sync_slider_range(0, 0, window, cx);
                    cx.notify();
                }
            }
            Err(err) => {
                let rollback_idx = self.fixture_selection.committed_index();
                let rollback_path = rollback_idx.map(|row| IndexPath::default().row(row));
                self.fixture_select.update(cx, |select, cx| {
                    select.set_selected_index(rollback_path, window, cx);
                });
                self.error_banner = Some(format!("Failed to load '{label}': {err}"));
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
            self.session.clear_run();
            self.scrub_mode = ScrubMode::FollowLive;
            self.current_event_label = None;
            self.error_banner = None;

            let static_run_id = self.static_run_id;
            let reference = self.session.reference_frame();
            self.canvas.update(cx, |canvas, cx| {
                canvas.set_frame(static_run_id, reference, cx);
            });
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
        self.current_event_label = None;
        let initial = self.session.attach_run(handle, Instant::now());

        self.sync_canvas_frame(cx);
        let max_idx = initial.total_events.saturating_sub(1);
        let effective = self.scrub_mode.effective_frame(initial.total_events);
        self.sync_slider_range(max_idx, effective, window, cx);
        self.spawn_poll_task(window, cx);
        cx.notify();
    }

    fn poll_session(&mut self) -> PollOutcome {
        let outcome = self.session.poll(&mut self.scrub_mode, Instant::now());
        if outcome.status_changed
            && let RunStatus::Error(msg) = &outcome.status
        {
            self.error_banner = Some(msg.clone());
        }
        outcome
    }

    fn stop_run(&mut self, cx: &mut Context<Self>) {
        self.controller.cancel_active();
        if let Some(handle) = self.session.active_run() {
            handle.cancel();
        }
        let _ = self.poll_session();
        cx.notify();
    }

    fn sync_canvas_frame(&mut self, cx: &mut Context<Self>) {
        let run_id = self.active_run_id();
        let resolved = self.session.resolve_frame(self.scrub_mode);
        self.update_event_label(resolved.meta);
        self.canvas.update(cx, |canvas, cx| {
            canvas.set_frame(run_id, resolved.snapshot, cx);
        });
    }

    fn update_event_label(&mut self, meta: Option<EventMeta>) {
        let total = self.current_event_count();
        self.current_event_label = if total == 0 {
            None
        } else {
            Some(match meta {
                Some(m) => m.format_label(self.board.as_deref()),
                None => format!("Event {}", self.scrub_mode.effective_frame(total) + 1),
            })
        };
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
        let initial_interval =
            poll_interval(self.session.last_seen_status(), self.scrub_mode, false);
        let Some(mut sleep_for) = initial_interval else {
            self.poll_task = None;
            return;
        };

        let task = cx.spawn_in(window, async move |weak, cx| {
            loop {
                cx.background_executor().timer(sleep_for).await;

                let next_interval = weak
                    .update_in(cx, |this, window, cx| {
                        if !this.mode.is_routed() || this.session.active_run().is_none() {
                            return None;
                        }

                        let outcome = this.poll_session();

                        if outcome.board_dirty {
                            this.sync_canvas_frame(cx);
                        }

                        if outcome.board_dirty || outcome.chrome_dirty {
                            let max_idx = outcome.total_events.saturating_sub(1);
                            let effective = this.scrub_mode.effective_frame(outcome.total_events);
                            this.sync_slider_range(max_idx, effective, window, cx);
                            cx.notify();
                        }

                        poll_interval(&outcome.status, this.scrub_mode, false)
                    })
                    .unwrap_or(None);

                match next_interval {
                    Some(interval) => sleep_for = interval,
                    None => break,
                }
            }
        });
        self.poll_task = Some(task);
    }

    fn scrub_to_index(&mut self, index: usize, cx: &mut Context<Self>) {
        let _ = self.poll_session();
        let total = self.current_event_count();
        self.scrub_mode.scrub_to(index, total);
        self.sync_canvas_frame(cx);
        cx.notify();
    }

    fn step_scrub(&mut self, forward: bool, window: &mut Window, cx: &mut Context<Self>) {
        if !self.mode.is_routed() {
            return;
        }
        let _ = self.poll_session();
        let total = self.current_event_count();
        if forward {
            self.scrub_mode.step_forward(total);
        } else {
            self.scrub_mode.step_back(total);
        }
        let frame = self.scrub_mode.effective_frame(total);
        let max_idx = total.saturating_sub(1);
        self.sync_slider_range(max_idx, frame, window, cx);
        self.sync_canvas_frame(cx);
        cx.notify();
    }

    fn step_back(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        self.step_scrub(false, window, cx);
    }

    fn step_forward(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        self.step_scrub(true, window, cx);
    }

    fn toggle_live(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        let _ = self.poll_session();
        let total = self.current_event_count();
        if self.scrub_mode.is_live() {
            let cur = self.scrub_mode.effective_frame(total);
            self.scrub_mode = ScrubMode::Pinned(cur);
        } else {
            self.scrub_mode.follow_live();
            let frame = self.scrub_mode.effective_frame(total);
            let max_idx = total.saturating_sub(1);
            self.sync_slider_range(max_idx, frame, window, cx);
            self.sync_canvas_frame(cx);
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
        if let Some(label) = &self.current_event_label {
            return label.clone();
        }
        let total = self.current_event_count();
        if total == 0 {
            "Waiting for events...".to_string()
        } else {
            format!("Event {}", self.scrub_mode.effective_frame(total) + 1)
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
        let phase_label = self.session.last_seen_phase().map(format_phase);
        let elapsed_str = self
            .session
            .active_run()
            .map(|r| format!("{:.1}s", r.elapsed().as_secs_f64()));

        let status_color = rgb(status_color_rgb(&status));

        let status_summary = if let Some(loading) = &self.loading_label {
            format!("Loading {loading}...")
        } else {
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
            badge_parts.join(" · ")
        };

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

        let open_btn = Button::new("btn-open")
            .small()
            .outline()
            .label("Open…")
            .on_click(cx.listener(|this, _, window, cx| {
                this.prompt_open_local_file(window, cx);
                this.focus_handle.focus(window, cx);
            }));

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
                    .child(div().w(px(220.0)).child(
                        Select::new(&self.fixture_select).small().placeholder(
                            if self.fixtures.is_empty() && self.pinned_local.is_none() {
                                "No boards"
                            } else {
                                "Select board"
                            },
                        ),
                    ))
                    .child(open_btn)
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
                .bg(rgb(ERROR_BANNER_BG_RGB))
                .border_b_1()
                .border_color(rgb(ERROR_BANNER_BORDER_RGB))
                .text_xs()
                .text_color(rgb(ERROR_BANNER_TEXT_RGB))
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
            .on_action(cx.listener(|this, _: &OpenBoard, window, cx| {
                this.prompt_open_local_file(window, cx);
            }))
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
    use std::path::{Path, PathBuf};

    use gpui_kit::component::slider::{SliderEvent, SliderValue};

    use super::{
        BoardLoadRequest, FixtureSummary, local_display_label, local_selection_id,
        resolve_selector_label, selector_entries, should_refocus_after_slider_event,
    };

    #[test]
    fn slider_release_refocuses_root_while_drag_change_does_not() {
        assert!(!should_refocus_after_slider_event(&SliderEvent::Change(
            SliderValue::Single(3.0)
        )));
        assert!(should_refocus_after_slider_event(&SliderEvent::Release(
            SliderValue::Single(3.0)
        )));
    }

    #[test]
    fn selector_entries_pins_local_file_first_and_resolves_local_and_fixture_requests() {
        let fixtures = vec![FixtureSummary {
            id: "sample_breakout".to_string(),
            description: String::new(),
        }];
        let local = PathBuf::from("/tmp/custom_board.kicad_pcb");
        let (ids, labels) = selector_entries(Some(&local), &fixtures);

        assert_eq!(
            ids,
            vec![local_selection_id(&local), "sample_breakout".into()]
        );
        assert_eq!(labels.len(), 2);
        assert_eq!(labels[0].as_ref(), local_display_label(&local));
        assert_eq!(labels[1].as_ref(), "sample_breakout");

        let fixtures_dir = Path::new("/repo/fixtures/kicad");
        let (sel_local, req_local) =
            resolve_selector_label(labels[0].as_ref(), Some(&local), fixtures_dir);
        assert_eq!(sel_local, local_selection_id(&local));
        assert_eq!(req_local, BoardLoadRequest::LocalFile(local.clone()));

        let (sel_fix, req_fix) =
            resolve_selector_label("sample_breakout", Some(&local), fixtures_dir);
        assert_eq!(sel_fix, "sample_breakout");
        assert_eq!(
            req_fix,
            BoardLoadRequest::Fixture {
                fixtures_dir: fixtures_dir.to_path_buf(),
                id: "sample_breakout".to_string(),
            }
        );
    }
}
