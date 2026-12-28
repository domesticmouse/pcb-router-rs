//! Stock `eframe`/`egui` application shell for `pcb-ui-egui`: embedded `Apache-2.0` fonts,
//! docked toolbar / layer sidebar / timeline bar / board canvas, keyboard shortcuts, and
//! `Frame`-free headless testing seam.

use std::sync::{Arc, RwLock};
use std::time::Duration;

use pcb_core::{Board, RoutePhase, RoutingSolution};
use pcb_harness::FixtureSummary;
use pcb_trace::{FrameSnapshot, TimelineStore};

use crate::canvas::{BoardCanvasState, CanvasFrame};
use crate::platform::{self, RunController, RunHandle, SHUTDOWN_WAIT_LIMIT};
use crate::scene::{StaticBoardCache, parse_hex_rgb};
use crate::state::{
    EngineMode, LayerVisibility, RunStatus, ScrubMode, format_event_label, format_phase,
};

const DEFAULT_FIXTURE_ID: &str = "sample_breakout";
const ACTIVE_ELAPSED_REPAINT_INTERVAL: Duration = Duration::from_millis(250);
const TOOLBAR_FIXTURE_WIDTH: f32 = 200.0;
const SIDEBAR_WIDTH: f32 = 220.0;
const TIMELINE_BAR_HEIGHT: f32 = 44.0;
const TIMELINE_STEP_BTN_WIDTH: f32 = 28.0;
const TIMELINE_SLIDER_MIN_WIDTH: f32 = 120.0;
const TIMELINE_LIVE_BTN_WIDTH: f32 = 72.0;
const TIMELINE_COUNTER_WIDTH: f32 = 104.0;
const TIMELINE_EVENT_LABEL_WIDTH: f32 = 320.0;
const CANVAS_BACKDROP_COLOR: egui::Color32 = egui::Color32::from_rgb(0x0f, 0x17, 0x2a);

const KICAD_READ_ONLY_HINT: &str = "KiCad Reference (read-only) — switch to GridRouter or ShapeRouter to record a live routing timeline";

const NUMBER_KEYS: [egui::Key; 9] = [
    egui::Key::Num1,
    egui::Key::Num2,
    egui::Key::Num3,
    egui::Key::Num4,
    egui::Key::Num5,
    egui::Key::Num6,
    egui::Key::Num7,
    egui::Key::Num8,
    egui::Key::Num9,
];

/// Register embedded `Apache-2.0` proportional (`Roboto-Regular.ttf`) and monospace
/// (`DroidSansMono.ttf`) fonts into `ctx`, omitting `epaint_default_fonts`.
pub(crate) fn install_fonts(ctx: &egui::Context) {
    let mut fonts = egui::FontDefinitions::empty();
    fonts.font_data.insert(
        "Roboto-Regular".to_owned(),
        Arc::new(egui::FontData::from_static(include_bytes!(
            "../assets/fonts/Roboto-Regular.ttf"
        ))),
    );
    fonts.font_data.insert(
        "DroidSansMono".to_owned(),
        Arc::new(egui::FontData::from_static(include_bytes!(
            "../assets/fonts/DroidSansMono.ttf"
        ))),
    );

    if let Some(proportional) = fonts.families.get_mut(&egui::FontFamily::Proportional) {
        proportional.push("Roboto-Regular".to_owned());
    }
    if let Some(monospace) = fonts.families.get_mut(&egui::FontFamily::Monospace) {
        monospace.push("DroidSansMono".to_owned());
        monospace.push("Roboto-Regular".to_owned());
    }

    ctx.set_fonts(fonts);
}

const fn rgb_color(rgb_u32: u32) -> egui::Color32 {
    egui::Color32::from_rgb(
        ((rgb_u32 >> 16) & 0xff) as u8,
        ((rgb_u32 >> 8) & 0xff) as u8,
        (rgb_u32 & 0xff) as u8,
    )
}

/// Root `eframe`/`egui` application composing the toolbar, optional error banner, layer sidebar,
/// stationary fixed-width timeline bar, and 2D PCB canvas.
pub struct EguiPcbViewerApp {
    controller: RunController,
    fixtures: Vec<FixtureSummary>,
    selected_fixture_id: Option<String>,
    board: Option<Arc<Board>>,
    reference: Option<Arc<RoutingSolution>>,
    static_cache: Option<StaticBoardCache>,
    static_store: Option<(u64, Arc<RwLock<TimelineStore>>)>,
    memoized_frame: Option<(u64, usize, Arc<FrameSnapshot>)>,
    memoized_event_label: Option<(u64, usize, String)>,
    mode: EngineMode,
    visibility: LayerVisibility,
    scrub_mode: ScrubMode,
    active_run: Option<RunHandle>,
    error_banner: Option<String>,
    canvas: BoardCanvasState,
    last_seen_status: RunStatus,
}

impl EguiPcbViewerApp {
    /// Construct the viewer application, discover fixtures from `PCB_FIXTURES_DIR` (or default
    /// workspace `fixtures/kicad`), and load `sample_breakout` (or the first alphabetically sorted
    /// fixture) in `KiCadReference` mode.
    pub fn new(controller: RunController) -> Self {
        let (fixtures, error_banner) = match platform::list_fixtures() {
            Ok(list) => (list, None),
            Err(err) => (Vec::new(), Some(err)),
        };

        let initial_id = fixtures
            .iter()
            .position(|f| f.id == DEFAULT_FIXTURE_ID)
            .or_else(|| (!fixtures.is_empty()).then_some(0))
            .map(|idx| fixtures[idx].id.clone());

        let mut app = Self {
            controller,
            fixtures,
            selected_fixture_id: None,
            board: None,
            reference: None,
            static_cache: None,
            static_store: None,
            memoized_frame: None,
            memoized_event_label: None,
            mode: EngineMode::KiCadReference,
            visibility: LayerVisibility::default(),
            scrub_mode: ScrubMode::FollowLive,
            active_run: None,
            error_banner,
            canvas: BoardCanvasState::new(),
            last_seen_status: RunStatus::Idle,
        };

        if let Some(id) = initial_id {
            app.load_fixture_by_id(&id);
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

    fn load_fixture_by_id(&mut self, id: &str) {
        self.controller.cancel_active();
        self.active_run = None;
        self.selected_fixture_id = Some(id.to_owned());

        match platform::load_fixture(id) {
            Ok((board, reference)) => {
                let board = Arc::new(board);
                let reference = Arc::new(reference);
                let visibility = LayerVisibility::for_board(&board);
                let static_cache = StaticBoardCache::from_board(&board);
                let static_run_id = self.controller.next_run_id();
                let static_timeline = Arc::new(RwLock::new(TimelineStore::from_static_solution(
                    &board,
                    &reference,
                    RoutePhase::SignalRouting,
                )));

                self.board = Some(board);
                self.reference = Some(reference);
                self.static_cache = Some(static_cache);
                self.visibility = visibility;
                self.static_store = Some((static_run_id, static_timeline));
                self.memoized_frame = None;
                self.memoized_event_label = None;
                self.error_banner = None;
                self.scrub_mode = ScrubMode::FollowLive;
                self.last_seen_status = RunStatus::Idle;
                self.canvas.reset_for_run(static_run_id);
                self.canvas.request_fit();

                if self.mode.is_routed() {
                    self.start_routed_run();
                }
            }
            Err(err) => {
                self.error_banner = Some(format!("Failed to load fixture '{id}': {err}"));
            }
        }
    }

    fn set_mode(&mut self, mode: EngineMode) {
        if self.mode == mode {
            return;
        }
        self.mode = mode;

        if mode.is_routed() {
            self.start_routed_run();
        } else {
            self.controller.cancel_active();
            self.active_run = None;
            self.scrub_mode = ScrubMode::FollowLive;
            self.last_seen_status = RunStatus::Idle;
            self.error_banner = None;
            self.memoized_frame = None;
            self.memoized_event_label = None;

            if let Some((run_id, _)) = &self.static_store {
                self.canvas.reset_for_run(*run_id);
            }
        }
    }

    fn start_routed_run(&mut self) {
        if !self.mode.is_routed() {
            return;
        }
        let Some(board) = self.board.as_ref().map(Arc::clone) else {
            return;
        };

        self.error_banner = None;
        self.scrub_mode = ScrubMode::FollowLive;
        let handle = self.controller.start_run(board, self.mode);
        self.last_seen_status = handle.status();
        self.canvas.reset_for_run(handle.run_id);
        self.memoized_frame = None;
        self.memoized_event_label = None;
        self.active_run = Some(handle);
    }

    fn stop_run(&mut self) {
        self.controller.cancel_active();
        if let Some(handle) = &self.active_run {
            handle.cancel();
        }
    }

    fn scrub_to_index(&mut self, index: usize) {
        let total = self.current_event_count();
        self.scrub_mode.scrub_to(index, total);
    }

    fn step_back(&mut self) {
        if !self.mode.is_routed() {
            return;
        }
        let total = self.current_event_count();
        self.scrub_mode.step_back(total);
    }

    fn step_forward(&mut self) {
        if !self.mode.is_routed() {
            return;
        }
        let total = self.current_event_count();
        self.scrub_mode.step_forward(total);
    }

    fn toggle_live(&mut self) {
        let total = self.current_event_count();
        if self.scrub_mode.is_live() {
            let cur = self.scrub_mode.effective_frame(total);
            self.scrub_mode = ScrubMode::Pinned(cur);
        } else {
            self.scrub_mode.follow_live();
        }
    }

    /// Refresh the memoized `FrameSnapshot` and event label strictly when `(run_id, frame_index)`
    /// changes so pan, zoom, hover, and `4 Hz` elapsed-time ticks never re-lock `TimelineStore`.
    fn refresh_memoized_frame(&mut self) {
        let target: Option<(u64, usize, Arc<RwLock<TimelineStore>>)> = if self.mode.is_routed() {
            self.active_run.as_ref().and_then(|run| {
                let total = run.event_count();
                if total == 0 {
                    None
                } else {
                    let frame = self.scrub_mode.effective_frame(total);
                    Some((run.run_id, frame, Arc::clone(&run.store)))
                }
            })
        } else {
            self.static_store
                .as_ref()
                .map(|(run_id, store)| (*run_id, 0, Arc::clone(store)))
        };

        let Some((run_id, frame_idx, store)) = target else {
            self.memoized_frame = None;
            self.memoized_event_label = None;
            return;
        };

        let is_cached = matches!(
            &self.memoized_frame,
            Some((cached_run_id, cached_frame, _))
                if *cached_run_id == run_id && *cached_frame == frame_idx
        );
        if is_cached {
            return;
        }

        let (snapshot, meta) = {
            let guard = store.read().unwrap_or_else(|e| e.into_inner());
            (guard.frame_at(frame_idx), guard.event_meta(frame_idx))
        };
        let label = match meta {
            Some(m) => format_event_label(m, self.board.as_deref()),
            None => format!("Event {}", frame_idx + 1),
        };
        self.memoized_frame = Some((run_id, frame_idx, Arc::new(snapshot)));
        self.memoized_event_label = Some((run_id, frame_idx, label));
    }

    fn active_event_label(&self, total: usize) -> String {
        if total == 0 {
            return "Waiting for events...".to_owned();
        }
        let frame = self.scrub_mode.effective_frame(total);
        if let Some((_, cached_frame, label)) = &self.memoized_event_label
            && *cached_frame == frame
        {
            return label.clone();
        }
        format!("Event {}", frame + 1)
    }

    fn handle_shortcuts(&mut self, ctx: &egui::Context) {
        if ctx.egui_wants_keyboard_input() || egui::Popup::is_any_open(ctx) {
            return;
        }

        let (fit_pressed, left_pressed, right_pressed, layer_toggles) = ctx.input(|i| {
            let mut fit = false;
            let mut left = false;
            let mut right = false;
            let mut toggles = [false; 9];

            for event in &i.events {
                if let egui::Event::Key {
                    key,
                    pressed: true,
                    modifiers,
                    ..
                } = event
                {
                    if modifiers.command
                        || modifiers.ctrl
                        || i.modifiers.command
                        || i.modifiers.ctrl
                    {
                        continue;
                    }
                    match *key {
                        egui::Key::F => fit = true,
                        egui::Key::ArrowLeft => left = true,
                        egui::Key::ArrowRight => right = true,
                        other => {
                            if let Some(idx) = NUMBER_KEYS.iter().position(|k| *k == other) {
                                toggles[idx] = true;
                            }
                        }
                    }
                }
            }

            (fit, left, right, toggles)
        });

        if fit_pressed {
            self.canvas.request_fit();
        }
        if left_pressed {
            self.step_back();
        }
        if right_pressed {
            self.step_forward();
        }
        if let Some(board) = &self.board {
            for (idx, pressed) in layer_toggles.into_iter().enumerate() {
                if pressed {
                    self.visibility.toggle_layer_index(board, idx);
                }
            }
        }
    }

    fn render_toolbar(&mut self, ui: &mut egui::Ui) {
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
            RunStatus::Running => rgb_color(0x38bdf8),
            RunStatus::Stopping => rgb_color(0xfbbf24),
            RunStatus::Finished => rgb_color(0x4ade80),
            RunStatus::Cancelled | RunStatus::Idle => rgb_color(0x94a3b8),
            RunStatus::Error(_) => rgb_color(0xf87171),
        };

        let mut badge_parts = vec![status.label().to_owned()];
        if self.mode.is_routed() {
            if let Some(phase) = phase_label {
                badge_parts.push(phase.to_owned());
            }
            if let Some(el) = elapsed_str {
                badge_parts.push(el);
            }
            badge_parts.push(format!("{event_count} events"));
        }
        let status_summary = badge_parts.join(" · ");

        egui::Panel::top("toolbar").resizable(false).show(ui, |ui| {
            ui.horizontal_centered(|ui| {
                let selected_text =
                    self.selected_fixture_id
                        .as_deref()
                        .unwrap_or(if self.fixtures.is_empty() {
                            "No fixtures"
                        } else {
                            "Select fixture"
                        });
                let mut next_fixture_id: Option<String> = None;
                egui::ComboBox::from_id_salt("fixture-select")
                    .width(TOOLBAR_FIXTURE_WIDTH)
                    .truncate()
                    .selected_text(selected_text)
                    .show_ui(ui, |ui| {
                        for fixture in &self.fixtures {
                            let selected =
                                self.selected_fixture_id.as_deref() == Some(fixture.id.as_str());
                            if ui.selectable_label(selected, &fixture.id).clicked() && !selected {
                                next_fixture_id = Some(fixture.id.clone());
                            }
                        }
                    });
                if let Some(id) = next_fixture_id {
                    self.load_fixture_by_id(&id);
                }

                ui.separator();

                let mut selected_idx = self.mode.to_index();
                for mode in EngineMode::ALL {
                    let idx = mode.to_index();
                    if ui
                        .selectable_label(selected_idx == idx, mode.label())
                        .clicked()
                    {
                        selected_idx = idx;
                    }
                }
                if let Some(next_mode) = EngineMode::from_index(selected_idx)
                    && next_mode != self.mode
                {
                    self.set_mode(next_mode);
                }

                ui.separator();

                if is_active {
                    let stop_btn = egui::Button::new("Stop").fill(rgb_color(0x991b1b));
                    if ui.add(stop_btn).clicked() {
                        self.stop_run();
                    }
                } else {
                    let can_run = self.mode.is_routed() && self.board.is_some();
                    if ui.add_enabled(can_run, egui::Button::new("Run")).clicked() {
                        self.start_routed_run();
                    }
                }

                if ui.button("Fit (F)").clicked() {
                    self.canvas.request_fit();
                }

                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(egui::RichText::new(status_summary).small().weak());
                    let (dot_rect, _) =
                        ui.allocate_exact_size(egui::vec2(8.0, 8.0), egui::Sense::hover());
                    ui.painter()
                        .circle_filled(dot_rect.center(), 4.0, status_color);
                });
            });
        });
    }

    fn render_error_banner(&mut self, ui: &mut egui::Ui) {
        let Some(message) = self.error_banner.clone() else {
            return;
        };

        let mut dismiss = false;
        let frame = egui::Frame::new()
            .fill(rgb_color(0x450a0a))
            .stroke(egui::Stroke::new(1.0, rgb_color(0x991b1b)))
            .inner_margin(egui::Margin::symmetric(12, 6));

        egui::Panel::top("error-banner")
            .resizable(false)
            .show_separator_line(false)
            .frame(frame)
            .show(ui, |ui| {
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.button("Dismiss").clicked() {
                        dismiss = true;
                    }
                    ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| {
                        ui.add(
                            egui::Label::new(
                                egui::RichText::new(&message)
                                    .small()
                                    .color(rgb_color(0xfecaca)),
                            )
                            .truncate()
                            .selectable(false),
                        )
                        .on_hover_text(&message);
                    });
                });
            });

        if dismiss {
            self.error_banner = None;
        }
    }

    fn render_sidebar(&mut self, ui: &mut egui::Ui) {
        egui::Panel::left("layer-sidebar")
            .resizable(false)
            .exact_size(SIDEBAR_WIDTH)
            .show(ui, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                    ui.label(egui::RichText::new("COPPER LAYERS").small().weak());
                    ui.add_space(4.0);

                    if let Some(board) = &self.board {
                        for (idx, layer) in board.layers.iter().enumerate() {
                            let layer_id = layer.id;
                            let mut checked = self.visibility.is_layer_visible(layer_id);
                            let swatch_rgb = parse_hex_rgb(pcb_svg::layer_color(board, layer_id));
                            let label = if idx < 9 {
                                format!("{} [{}]", layer.name, idx + 1)
                            } else {
                                layer.name.clone()
                            };
                            ui.horizontal(|ui| {
                                let (swatch_rect, _) = ui.allocate_exact_size(
                                    egui::vec2(10.0, 10.0),
                                    egui::Sense::hover(),
                                );
                                ui.painter().rect_filled(
                                    swatch_rect,
                                    egui::CornerRadius::same(2),
                                    rgb_color(swatch_rgb),
                                );
                                if ui.checkbox(&mut checked, label).changed() {
                                    self.visibility.layers.insert(layer_id, checked);
                                }
                            });
                        }
                    }

                    ui.add_space(8.0);
                    ui.separator();
                    ui.add_space(4.0);
                    ui.label(egui::RichText::new("OVERLAYS").small().weak());
                    ui.add_space(4.0);

                    ui.checkbox(&mut self.visibility.outline, "Outline");
                    ui.checkbox(&mut self.visibility.pads, "Pads");
                    ui.checkbox(&mut self.visibility.vias, "Vias");
                    ui.checkbox(&mut self.visibility.keepouts, "Keepouts");
                    ui.checkbox(&mut self.visibility.pours, "Pours");
                });
            });
    }

    fn render_timeline_bar(&mut self, ui: &mut egui::Ui) {
        egui::Panel::bottom("timeline-bar")
            .resizable(false)
            .exact_size(TIMELINE_BAR_HEIGHT)
            .show(ui, |ui| {
                if !self.mode.is_routed() {
                    ui.horizontal_centered(|ui| {
                        ui.label(egui::RichText::new(KICAD_READ_ONLY_HINT).small().weak());
                    });
                    return;
                }

                let total = self.current_event_count();
                let frame = self.scrub_mode.effective_frame(total);
                let is_live = self.scrub_mode.is_live();
                let frame_counter = if total == 0 {
                    "0 / 0".to_owned()
                } else {
                    format!("{} / {}", frame + 1, total)
                };
                let event_label = self.active_event_label(total);

                ui.horizontal_centered(|ui| {
                    let row_height = ui.spacing().interact_size.y;
                    let fixed_slots_width = TIMELINE_STEP_BTN_WIDTH
                        + TIMELINE_STEP_BTN_WIDTH
                        + TIMELINE_LIVE_BTN_WIDTH
                        + TIMELINE_COUNTER_WIDTH
                        + TIMELINE_EVENT_LABEL_WIDTH
                        + 5.0 * ui.spacing().item_spacing.x;
                    let slider_width =
                        (ui.available_width() - fixed_slots_width).max(TIMELINE_SLIDER_MIN_WIDTH);

                    if ui
                        .add_enabled_ui(total > 0 && frame > 0, |ui| {
                            ui.add_sized(
                                [TIMELINE_STEP_BTN_WIDTH, row_height],
                                egui::Button::new("<"),
                            )
                        })
                        .inner
                        .clicked()
                    {
                        self.step_back();
                    }

                    if ui
                        .add_enabled_ui(total > 0 && frame + 1 < total, |ui| {
                            ui.add_sized(
                                [TIMELINE_STEP_BTN_WIDTH, row_height],
                                egui::Button::new(">"),
                            )
                        })
                        .inner
                        .clicked()
                    {
                        self.step_forward();
                    }

                    let max_idx = total.saturating_sub(1);
                    let mut slider_val = frame.min(max_idx);
                    let slider_response = ui
                        .scope(|ui| {
                            ui.spacing_mut().slider_width = slider_width;
                            ui.add_enabled(
                                total > 1,
                                egui::Slider::new(&mut slider_val, 0..=max_idx).show_value(false),
                            )
                        })
                        .inner;
                    if slider_response.changed() && total > 0 {
                        self.scrub_to_index(slider_val);
                    }
                    if slider_response.clicked() || slider_response.drag_stopped() {
                        slider_response.surrender_focus();
                    }

                    let live_label = if is_live { "Live •" } else { "Live" };
                    if ui
                        .add_sized(
                            [TIMELINE_LIVE_BTN_WIDTH, row_height],
                            egui::Button::selectable(is_live, live_label),
                        )
                        .clicked()
                    {
                        self.toggle_live();
                    }

                    ui.allocate_ui_with_layout(
                        egui::vec2(TIMELINE_COUNTER_WIDTH, row_height),
                        egui::Layout::right_to_left(egui::Align::Center),
                        |ui| {
                            ui.set_clip_rect(ui.max_rect().intersect(ui.clip_rect()));
                            ui.add(
                                egui::Label::new(
                                    egui::RichText::new(frame_counter)
                                        .small()
                                        .monospace()
                                        .weak(),
                                )
                                .truncate()
                                .selectable(false),
                            );
                        },
                    );

                    let full_label = event_label.clone();
                    ui.allocate_ui_with_layout(
                        egui::vec2(TIMELINE_EVENT_LABEL_WIDTH, row_height),
                        egui::Layout::left_to_right(egui::Align::Center),
                        |ui| {
                            ui.set_clip_rect(ui.max_rect().intersect(ui.clip_rect()));
                            ui.add(
                                egui::Label::new(egui::RichText::new(event_label).small())
                                    .truncate()
                                    .selectable(false),
                            )
                            .on_hover_text(full_label);
                        },
                    );
                });
            });
    }

    fn render_canvas(&mut self, ui: &mut egui::Ui) {
        let empty_snapshot = FrameSnapshot::default();
        let frame = self.static_cache.as_ref().and_then(|static_cache| {
            if let Some((run_id, _, snapshot)) = &self.memoized_frame {
                Some(CanvasFrame {
                    run_id: *run_id,
                    static_cache,
                    snapshot: snapshot.as_ref(),
                })
            } else if self.mode.is_routed() {
                self.active_run.as_ref().map(|run| CanvasFrame {
                    run_id: run.run_id,
                    static_cache,
                    snapshot: &empty_snapshot,
                })
            } else {
                None
            }
        });

        let visibility = &self.visibility;
        let canvas = &mut self.canvas;
        egui::CentralPanel::default()
            .frame(egui::Frame::NONE.fill(CANVAS_BACKDROP_COLOR))
            .show(ui, |ui| {
                canvas.show_canvas(ui, frame, visibility);
            });
    }

    /// `eframe::Frame`-free UI pass seam used by both `eframe::App::ui` and headless
    /// `egui::Context::run_ui` tests.
    pub fn render_ui(&mut self, ui: &mut egui::Ui) {
        let status = self.current_status();
        if status != self.last_seen_status {
            if let RunStatus::Error(ref msg) = status {
                self.error_banner = Some(msg.clone());
            }
            self.last_seen_status = status;
        }

        self.handle_shortcuts(ui.ctx());

        self.render_toolbar(ui);
        self.render_error_banner(ui);
        self.render_sidebar(ui);

        self.refresh_memoized_frame();
        self.render_timeline_bar(ui);

        self.refresh_memoized_frame();
        self.render_canvas(ui);

        // Schedule 4 Hz elapsed-time repaints strictly while a routing run is active so idle
        // states produce 0 Hz self-scheduled repaints (`repaint_delay == Duration::MAX`).
        if self.current_status().is_active() {
            ui.ctx()
                .request_repaint_after(ACTIVE_ELAPSED_REPAINT_INTERVAL);
        }
    }
}

impl eframe::App for EguiPcbViewerApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        if ui.ctx().input(|i| i.viewport().close_requested()) {
            self.controller.cancel_active();
        }
        self.render_ui(ui);
    }

    fn on_exit(&mut self) {
        let _ = self.controller.shutdown(SHUTDOWN_WAIT_LIMIT);
    }
}

#[cfg(test)]
mod tests {
    use std::time::{Duration, Instant};

    use pcb_core::{Board, LayerId, Nm, Point, Rect};

    use super::*;

    fn test_context() -> egui::Context {
        let ctx = egui::Context::default();
        install_fonts(&ctx);
        ctx.set_theme(egui::Theme::Dark);
        ctx.set_visuals(egui::Visuals::dark());
        ctx.options_mut(|o| o.zoom_with_keyboard = false);
        ctx
    }

    fn run_frame(
        ctx: &egui::Context,
        app: &mut EguiPcbViewerApp,
        time_secs: f64,
    ) -> egui::FullOutput {
        let raw_input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(1280.0, 820.0),
            )),
            time: Some(time_secs),
            ..Default::default()
        };
        let mut out = ctx.run_ui(raw_input, |ui| {
            app.render_ui(ui);
        });
        out.textures_delta.clear();
        out
    }

    fn settle_frames(
        ctx: &egui::Context,
        app: &mut EguiPcbViewerApp,
        start_time: f64,
    ) -> (egui::FullOutput, f64) {
        let mut t = start_time;
        let mut out = run_frame(ctx, app, t);
        for _ in 0..4 {
            t += 0.05;
            out = run_frame(ctx, app, t);
        }
        (out, t)
    }

    fn tiny_two_pad_board(name: &str) -> Arc<Board> {
        let mut b = Board::builder(name, Rect::from_mm(0.0, 0.0, 12.0, 8.0));
        let n1 = b.add_net("SIG1");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 4.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(10.0, 4.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        Arc::new(b.build())
    }

    fn wait_for_terminal(handle: &RunHandle, timeout: Duration) -> RunStatus {
        let deadline = Instant::now() + timeout;
        loop {
            let st = handle.status();
            if !st.is_active() {
                return st;
            }
            assert!(
                Instant::now() < deadline,
                "timed out waiting for run {} to finish (status={st:?})",
                handle.run_id
            );
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    #[test]
    fn headless_sample_breakout_renders_without_panicking_and_idles_at_zero_hz() {
        let ctx = test_context();
        let mut app = EguiPcbViewerApp::new(RunController::new());

        assert_eq!(app.selected_fixture_id.as_deref(), Some(DEFAULT_FIXTURE_ID));
        assert_eq!(app.mode, EngineMode::KiCadReference);
        assert!(app.board.is_some());
        assert!(app.reference.is_some());
        assert!(app.static_cache.is_some());
        assert!(app.error_banner.is_none());

        let (output, _) = settle_frames(&ctx, &mut app, 0.0);
        let root_output = &output.viewport_output[&egui::ViewportId::ROOT];
        assert_eq!(
            root_output.repaint_delay,
            Duration::MAX,
            "KiCadReference mode must schedule 0 Hz idle repaints"
        );
        assert!(
            !output.shapes.is_empty(),
            "expected non-empty paint output for sample_breakout"
        );
    }

    #[test]
    fn headless_repaint_schedule_across_running_finished_cancelled_and_error_states() {
        let ctx = test_context();
        let mut app = EguiPcbViewerApp::new(RunController::new());

        // Replace board with a tiny 2-pad board so GridRouter finishes deterministically in ms.
        let tiny_board = tiny_two_pad_board("headless_quiescence");
        app.static_cache = Some(StaticBoardCache::from_board(&tiny_board));
        app.visibility = LayerVisibility::for_board(&tiny_board);
        app.board = Some(tiny_board);

        app.set_mode(EngineMode::GridRouter);
        let handle = app
            .active_run
            .clone()
            .expect("switching to GridRouter starts an active run");
        let terminal = wait_for_terminal(&handle, Duration::from_secs(5));
        assert_eq!(terminal, RunStatus::Finished);

        // Finished state -> 0 Hz idle repaints.
        let (out_finished, mut t) = settle_frames(&ctx, &mut app, 1.0);
        assert_eq!(
            out_finished.viewport_output[&egui::ViewportId::ROOT].repaint_delay,
            Duration::MAX,
            "Finished state must schedule 0 Hz idle repaints"
        );

        // Active Running state -> 4 Hz elapsed-time repaint timer (<= 250 ms).
        *handle.status.lock().unwrap() = RunStatus::Running;
        t += 0.05;
        let out_running = run_frame(&ctx, &mut app, t);
        let running_delay = out_running.viewport_output[&egui::ViewportId::ROOT].repaint_delay;
        assert!(
            running_delay <= Duration::from_millis(250),
            "Running state must schedule <= 250ms repaint, got {running_delay:?}"
        );

        // Cancelled state -> 0 Hz idle repaints.
        *handle.status.lock().unwrap() = RunStatus::Cancelled;
        let (out_cancelled, next_t) = settle_frames(&ctx, &mut app, t + 0.05);
        t = next_t;
        assert_eq!(
            out_cancelled.viewport_output[&egui::ViewportId::ROOT].repaint_delay,
            Duration::MAX,
            "Cancelled state must schedule 0 Hz idle repaints"
        );

        // Error state -> surfaces inline error banner and schedules 0 Hz idle repaints.
        *handle.status.lock().unwrap() = RunStatus::Error("synthetic test error".to_owned());
        let (out_error, _) = settle_frames(&ctx, &mut app, t + 0.05);
        assert_eq!(app.error_banner.as_deref(), Some("synthetic test error"));
        assert_eq!(
            out_error.viewport_output[&egui::ViewportId::ROOT].repaint_delay,
            Duration::MAX,
            "Error state must schedule 0 Hz idle repaints"
        );
    }

    #[test]
    fn headless_shortcuts_toggle_layers_and_step_timeline_while_ignoring_cmd_ctrl() {
        let ctx = test_context();
        let mut app = EguiPcbViewerApp::new(RunController::new());
        let tiny_board = tiny_two_pad_board("shortcut_test");
        app.static_cache = Some(StaticBoardCache::from_board(&tiny_board));
        app.visibility = LayerVisibility::for_board(&tiny_board);
        app.board = Some(tiny_board);

        app.set_mode(EngineMode::GridRouter);
        let handle = app.active_run.clone().expect("active run");
        assert_eq!(
            wait_for_terminal(&handle, Duration::from_secs(5)),
            RunStatus::Finished
        );
        let total = handle.event_count();
        assert!(total >= 2, "expected multiple timeline events");

        let (_, mut t) = settle_frames(&ctx, &mut app, 0.0);
        assert!(app.visibility.is_layer_visible(LayerId::TOP));
        assert!(app.scrub_mode.is_live());

        // Cmd+1 must be ignored.
        t += 0.05;
        let cmd_one = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(1280.0, 820.0),
            )),
            time: Some(t),
            events: vec![egui::Event::Key {
                key: egui::Key::Num1,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers: egui::Modifiers::COMMAND,
            }],
            ..Default::default()
        };
        ctx.run_ui(cmd_one, |ui| app.render_ui(ui))
            .drop_without_applying_deltas();
        assert!(app.visibility.is_layer_visible(LayerId::TOP));

        // Unmodified `1` toggles top copper layer, and `ArrowLeft` pins back one frame.
        t += 0.05;
        let step_and_toggle = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(1280.0, 820.0),
            )),
            time: Some(t),
            events: vec![
                egui::Event::Key {
                    key: egui::Key::Num1,
                    physical_key: None,
                    pressed: true,
                    repeat: false,
                    modifiers: egui::Modifiers::NONE,
                },
                egui::Event::Key {
                    key: egui::Key::ArrowLeft,
                    physical_key: None,
                    pressed: true,
                    repeat: false,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
            ..Default::default()
        };
        ctx.run_ui(step_and_toggle, |ui| app.render_ui(ui))
            .drop_without_applying_deltas();
        assert!(!app.visibility.is_layer_visible(LayerId::TOP));
        assert_eq!(app.scrub_mode, ScrubMode::Pinned(total - 2));

        // While pinned, repeated repaints reuse the exact memoized Arc<FrameSnapshot>.
        let pinned_arc = Arc::clone(&app.memoized_frame.as_ref().expect("memoized").2);
        t += 0.25;
        let _ = run_frame(&ctx, &mut app, t);
        let after_arc = Arc::clone(&app.memoized_frame.as_ref().expect("memoized").2);
        assert!(Arc::ptr_eq(&pinned_arc, &after_arc));
    }
}
