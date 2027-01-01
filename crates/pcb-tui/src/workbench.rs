//! Pure-Rust headless terminal workbench state, responsive 4-region layout, opaque dark-CAD
//! `TextLayer` chrome painter, modals, hit-testing, and conflict-free keyboard/mouse input model.
//!
//! Zero TTY or `App` coupling: every layout calculation, input transition, modal capture rule,
//! and chrome paint call can be unit-tested deterministically without a PTY.

use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use pcb_core::{Board, LayerId, RoutePhase};
use pcb_trace::{EventMeta, format_phase};
use pcb_workbench::camera::Camera;
use pcb_workbench::palette::{
    CANVAS_BACKDROP_RGB, ERROR_BANNER_BG_RGB, ERROR_BANNER_TEXT_RGB, parse_hex_rgb,
    status_color_rgb,
};
use pcb_workbench::platform::FixtureSummary;
use pcb_workbench::state::{EngineMode, FixtureSelection, LayerVisibility, RunStatus, ScrubMode};
use tgk::term::{Key, KeyEvent, KeyKind, Modifiers, MouseButton};
use tgk::{
    CellPos, CellRect, CellSize, GridSize, PixelPoint, PixelRect, PixelSize, PointerEvent,
    PointerKind, PointerShape, Rgba8, TextLayer, TextStyle, WheelEvent,
};

/// Minimum supported terminal width in columns before suspending board rendering.
pub const MIN_TERMINAL_COLS: u16 = 40;
/// Minimum supported terminal height in rows before suspending board rendering.
pub const MIN_TERMINAL_ROWS: u16 = 10;
/// Terminal width threshold below which the left layer sidebar auto-collapses.
pub const SIDEBAR_AUTO_COLLAPSE_COLS: u16 = 100;
/// Fixed width in columns of the left layer & overlay sidebar (docked or overlay drawer).
pub const SIDEBAR_WIDTH_COLS: u16 = 24;
/// Minimum canvas columns required to dock the sidebar beside the board rather than as a drawer.
pub const MIN_DOCKED_CANVAS_COLS: u16 = 24;

/// Keyboard pan step as a fraction of the active `board_rect` width/height (`15%`).
pub const KEY_PAN_FRACTION: f64 = 0.15;
/// Keyboard zoom multiplier (`1.25x` in, `1 / 1.25` out).
pub const KEY_ZOOM_FACTOR: f64 = 1.25;
/// Mouse wheel zoom multiplier per scroll step (`1.12x`).
pub const WHEEL_ZOOM_FACTOR: f64 = 1.12;
/// Timeline coarse step count for `[`/`]` and `Shift+Left`/`Shift+Right`.
pub const TIMELINE_COARSE_STEP: usize = 10;

/// Fixed dark-CAD chrome colors (independent of terminal light/dark scheme).
const CANVAS_BACKDROP: Rgba8 = rgb8(CANVAS_BACKDROP_RGB);
const ERROR_BANNER_BG: Rgba8 = rgb8(ERROR_BANNER_BG_RGB);
const ERROR_BANNER_TEXT: Rgba8 = rgb8(ERROR_BANNER_TEXT_RGB);
const PANEL_BG: Rgba8 = rgb8(0x1e293b);
const ACTIVE_PILL_BG: Rgba8 = rgb8(0x334155);
const MODAL_BG: Rgba8 = rgb8(0x1e293b);
const MODAL_BORDER: Rgba8 = rgb8(0x475569);
const PRIMARY_TEXT: Rgba8 = rgb8(0xe2e8f0);
const MUTED_TEXT: Rgba8 = rgb8(0x94a3b8);
const ACCENT_TEXT: Rgba8 = rgb8(0x38bdf8);
const LIVE_DOT: Rgba8 = rgb8(0x4ade80);

const fn cell_rect(col: u16, row: u16, cols: u16, rows: u16) -> CellRect {
    CellRect::new(CellPos::new(col, row), GridSize::new(cols, rows))
}

/// Convert a `0xRRGGBB` constant to an opaque [`Rgba8`].
#[must_use]
pub const fn rgb8(rgb: u32) -> Rgba8 {
    Rgba8::opaque(
        ((rgb >> 16) & 0xff) as u8,
        ((rgb >> 8) & 0xff) as u8,
        (rgb & 0xff) as u8,
    )
}

/// Minimal text-cell painting surface implemented by [`tgk::TextLayer`] and in-memory test grids.
pub trait TextSurface {
    /// Clear all cells back to transparent.
    fn clear(&mut self);
    /// Write `text` at `(col, row)` clipped to at most `cols` columns, returning columns written.
    fn print_within(&mut self, col: u16, row: u16, cols: u16, text: &str, style: TextStyle) -> u16;
    /// Fill `rect` with `ch` in `style`.
    fn fill(&mut self, rect: CellRect, ch: char, style: TextStyle);
}

impl TextSurface for TextLayer {
    fn clear(&mut self) {
        Self::clear(self);
    }

    fn print_within(&mut self, col: u16, row: u16, cols: u16, text: &str, style: TextStyle) -> u16 {
        Self::print_within(self, col, row, cols, text, style)
    }

    fn fill(&mut self, rect: CellRect, ch: char, style: TextStyle) {
        Self::fill(self, rect, ch, style);
    }
}

/// User preference for the left layer & overlay sidebar.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum SidebarPref {
    /// Auto-dock at `>= 100` cols and auto-collapse below `100` cols.
    #[default]
    Auto,
    /// Explicitly opened by the user (`b`): docked when canvas keeps `>= 24` cols, else drawer.
    Open,
    /// Explicitly hidden by the user (`b`).
    Hidden,
}

/// Resolved presentation mode for the left sidebar in the current [`Layout`].
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SidebarDisplay {
    /// Sidebar is not shown.
    Hidden,
    /// Sidebar is docked beside the board canvas, shrinking `board_rect`.
    Docked(CellRect),
    /// Sidebar is rendered as an opaque overlay drawer over the left edge of the board canvas.
    Drawer(CellRect),
}

impl SidebarDisplay {
    /// Cell rectangle occupied by the sidebar when visible.
    #[must_use]
    pub const fn rect(self) -> Option<CellRect> {
        match self {
            Self::Hidden => None,
            Self::Docked(r) | Self::Drawer(r) => Some(r),
        }
    }

    /// Returns `true` when the sidebar is visible (either docked or drawer).
    #[must_use]
    pub const fn is_visible(self) -> bool {
        !matches!(self, Self::Hidden)
    }
}

/// Computed cell and pixel geometry for all 4 docked workbench regions.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Layout {
    /// Terminal grid dimensions in cells.
    pub grid: GridSize,
    /// Single terminal cell size in device pixels.
    pub cell_size: CellSize,
    /// Full surface size in device pixels (`grid * cell_size`).
    pub surface_size: PixelSize,
    /// `true` when `grid.cols < 40 || grid.rows < 10`; suspends `BoardRenderer::render`.
    pub too_small: bool,
    /// Top toolbar row (`Row 0`), omitted in zen mode or when `too_small`.
    pub toolbar: Option<CellRect>,
    /// Optional error banner row (`Row 1`), omitted when no error, in zen mode, or `too_small`.
    pub error_banner: Option<CellRect>,
    /// Left layer & overlay sidebar (`Docked`, `Drawer`, or `Hidden`).
    pub sidebar: SidebarDisplay,
    /// Bottom timeline bar (`Last row`), omitted in zen mode or when `too_small`.
    pub timeline: Option<CellRect>,
    /// Unobstructed inner cell rectangle assigned to the PCB canvas.
    pub canvas_cells: CellRect,
    /// Exact device-pixel rectangle passed to `BoardRenderer::render`.
    pub board_rect: PixelRect,
}

impl Layout {
    /// Compute the responsive 4-region layout for the given terminal geometry and UI toggles.
    #[must_use]
    pub fn compute(
        grid: GridSize,
        cell_size: CellSize,
        sidebar_pref: SidebarPref,
        zen: bool,
        has_error: bool,
    ) -> Self {
        let surface_size = grid.to_pixels(cell_size);
        let too_small = grid.cols < MIN_TERMINAL_COLS || grid.rows < MIN_TERMINAL_ROWS;
        if too_small {
            return Self {
                grid,
                cell_size,
                surface_size,
                too_small: true,
                toolbar: None,
                error_banner: None,
                sidebar: SidebarDisplay::Hidden,
                timeline: None,
                canvas_cells: cell_rect(0, 0, 0, 0),
                board_rect: PixelRect::new(0, 0, 0, 0),
            };
        }

        if zen {
            let canvas_cells = cell_rect(0, 0, grid.cols, grid.rows);
            let board_rect = cells_to_pixels(canvas_cells, cell_size);
            return Self {
                grid,
                cell_size,
                surface_size,
                too_small: false,
                toolbar: None,
                error_banner: None,
                sidebar: SidebarDisplay::Hidden,
                timeline: None,
                canvas_cells,
                board_rect,
            };
        }

        let toolbar = Some(cell_rect(0, 0, grid.cols, 1));
        let error_banner = has_error.then(|| cell_rect(0, 1, grid.cols, 1));
        let top_rows: u16 = if has_error { 2 } else { 1 };
        let timeline_row = grid.rows.saturating_sub(1);
        let timeline = Some(cell_rect(0, timeline_row, grid.cols, 1));
        let middle_rows = timeline_row.saturating_sub(top_rows);

        let want_sidebar = match sidebar_pref {
            SidebarPref::Auto => grid.cols >= SIDEBAR_AUTO_COLLAPSE_COLS,
            SidebarPref::Open => true,
            SidebarPref::Hidden => false,
        };

        let (sidebar, canvas_col, canvas_cols) = if want_sidebar && middle_rows > 0 {
            let sidebar_w = SIDEBAR_WIDTH_COLS.min(grid.cols);
            let sidebar_rect = cell_rect(0, top_rows, sidebar_w, middle_rows);
            if grid.cols >= SIDEBAR_WIDTH_COLS + MIN_DOCKED_CANVAS_COLS {
                (
                    SidebarDisplay::Docked(sidebar_rect),
                    sidebar_w,
                    grid.cols.saturating_sub(sidebar_w),
                )
            } else {
                (SidebarDisplay::Drawer(sidebar_rect), 0, grid.cols)
            }
        } else {
            (SidebarDisplay::Hidden, 0, grid.cols)
        };

        let canvas_cells = cell_rect(canvas_col, top_rows, canvas_cols, middle_rows);
        let board_rect = cells_to_pixels(canvas_cells, cell_size);

        Self {
            grid,
            cell_size,
            surface_size,
            too_small: false,
            toolbar,
            error_banner,
            sidebar,
            timeline,
            canvas_cells,
            board_rect,
        }
    }

    /// Convert a surface-local device pixel point into a 0-based terminal cell coordinate.
    #[must_use]
    pub fn pixel_to_cell(&self, px: PixelPoint) -> CellPos {
        let cw = self.cell_size.width_px.max(1);
        let ch = self.cell_size.height_px.max(1);
        let col = (px.x / cw).min(u32::from(self.grid.cols.saturating_sub(1))) as u16;
        let row = (px.y / ch).min(u32::from(self.grid.rows.saturating_sub(1))) as u16;
        CellPos::new(col, row)
    }

    /// Returns `true` if device pixel `px` falls inside `board_rect` and is not covered by a
    /// visible overlay drawer.
    #[must_use]
    pub fn is_on_board_canvas(&self, px: PixelPoint) -> bool {
        if self.too_small || self.board_rect.width == 0 || self.board_rect.height == 0 {
            return false;
        }
        let in_rect = px.x >= self.board_rect.x
            && px.y >= self.board_rect.y
            && px.x < self.board_rect.x.saturating_add(self.board_rect.width)
            && px.y < self.board_rect.y.saturating_add(self.board_rect.height);
        if !in_rect {
            return false;
        }
        if let SidebarDisplay::Drawer(drawer_rect) = self.sidebar {
            let cell = self.pixel_to_cell(px);
            if rect_contains_cell(drawer_rect, cell) {
                return false;
            }
        }
        true
    }
}

fn cells_to_pixels(rect: CellRect, cell: CellSize) -> PixelRect {
    PixelRect::new(
        u32::from(rect.col) * cell.width_px,
        u32::from(rect.row) * cell.height_px,
        u32::from(rect.cols) * cell.width_px,
        u32::from(rect.rows) * cell.height_px,
    )
}

fn rect_contains_cell(rect: CellRect, cell: CellPos) -> bool {
    cell.col >= rect.col
        && cell.col < rect.col.saturating_add(rect.cols)
        && cell.row >= rect.row
        && cell.row < rect.row.saturating_add(rect.rows)
}

/// Interactive structural overlay identifiers in the left sidebar.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum OverlayKind {
    /// Board outline and interior cutouts (`O`).
    Outline,
    /// SMD / THT / NPTH pads (`P`).
    Pads,
    /// Plated vias and drill holes (`V`).
    Vias,
    /// Keepout regions (`K`).
    Keepouts,
    /// Filled Copper Zones (`C`).
    Pours,
}

/// Clickable chrome target registered in [`HitMap`] during chrome painting.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum HitTarget {
    /// Toolbar board/fixture name button (opens Fixture Picker).
    OpenPicker,
    /// Toolbar mode selector pill.
    SelectMode(EngineMode),
    /// Toolbar Run / Stop button.
    ToggleRun,
    /// Toolbar Fit button.
    FitBoard,
    /// Toolbar `[?]` Help button.
    OpenHelp,
    /// Error banner (click to dismiss).
    DismissError,
    /// Sidebar copper layer toggle row.
    ToggleLayer(LayerId),
    /// Sidebar structural overlay toggle row.
    ToggleOverlay(OverlayKind),
    /// Timeline step-backward button `[<]`.
    TimelineStepBack,
    /// Timeline step-forward button `[>]`.
    TimelineStepForward,
    /// Timeline scrubber track (`rect` used to compute normalized scrub position).
    TimelineScrubTrack,
    /// Timeline `[Live]` toggle button.
    TimelineToggleLive,
    /// Fixture Picker entry at visible filtered index.
    PickerItem(usize),
    /// Inside an open modal (absorbs clicks without dismissing).
    ModalBody,
}

/// Ordered list of clickable cell rectangles populated whenever chrome is painted.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct HitMap {
    entries: Vec<(CellRect, HitTarget)>,
}

impl HitMap {
    /// Clear all registered hit targets.
    pub fn clear(&mut self) {
        self.entries.clear();
    }

    /// Register a clickable `rect` mapped to `target`. Later entries win on overlap.
    pub fn push(&mut self, rect: CellRect, target: HitTarget) {
        if rect.cols > 0 && rect.rows > 0 {
            self.entries.push((rect, target));
        }
    }

    /// Return the topmost [`HitTarget`] at `cell`, along with its bounding [`CellRect`].
    #[must_use]
    pub fn hit(&self, cell: CellPos) -> Option<(CellRect, HitTarget)> {
        self.entries
            .iter()
            .rev()
            .find(|(rect, _)| rect_contains_cell(*rect, cell))
            .copied()
    }

    /// Returns `true` if `cell` lies over a clickable interactive control (for `OSC 22` pointer).
    #[must_use]
    pub fn is_clickable(&self, cell: CellPos) -> bool {
        matches!(
            self.hit(cell).map(|(_, target)| target),
            Some(target) if !matches!(target, HitTarget::ModalBody)
        )
    }
}

/// Active pointer drag capture state.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum ActiveDrag {
    /// No drag in progress.
    #[default]
    None,
    /// Left- or middle-button pan drag across the board canvas.
    Pan {
        /// Last seen device-pixel pointer coordinate.
        last_px: PixelPoint,
    },
    /// Left-button drag along the bottom timeline scrubber track.
    Scrub {
        /// Bounding cell rectangle of the scrubber track.
        track_rect: CellRect,
    },
}

/// Source identity of a board selectable in the Fixture Picker.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum BoardSource {
    /// Standalone local `.kicad_pcb` file passed on the command line.
    LocalFile(PathBuf),
    /// Named repository fixture from the active fixtures directory.
    Fixture(String),
}

impl BoardSource {
    /// Unique identifier string used by [`FixtureSelection`] for commit/rollback tracking.
    #[must_use]
    pub fn selection_id(&self) -> String {
        match self {
            Self::LocalFile(path) => format!("local:{}", path.display()),
            Self::Fixture(id) => id.clone(),
        }
    }

    /// Human-readable display label shown in the toolbar and Fixture Picker.
    #[must_use]
    pub fn display_label(&self) -> String {
        match self {
            Self::LocalFile(path) => {
                let name = path
                    .file_name()
                    .and_then(|n| n.to_str())
                    .unwrap_or("local.kicad_pcb");
                format!("(local) {name}")
            }
            Self::Fixture(id) => id.clone(),
        }
    }
}

/// Entry displayed inside the searchable Fixture Picker modal.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PickerEntry {
    /// Underlying board source to load when confirmed.
    pub source: BoardSource,
    /// Primary display label (`(local) <filename>` or fixture id).
    pub label: String,
    /// Optional short description shown beside the label.
    pub description: String,
}

/// State of the searchable Fixture Picker modal.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PickerState {
    /// Current live substring filter query.
    pub query: String,
    /// Highlighted row index within the filtered entry list.
    pub selected: usize,
    /// Scroll offset into the filtered entry list.
    pub scroll: usize,
}

/// Active centered opaque modal dialog.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ModalState {
    /// Searchable Fixture Picker (`o` or toolbar board name click).
    FixturePicker(PickerState),
    /// Two-column Help cheatsheet (`?` or `[?]` click).
    Help,
}

/// Side effects emitted by [`WorkbenchState`] handlers for the thin `tgk` adapter (`app.rs`).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct WorkbenchEffects {
    /// Board canvas pixels need to be re-rendered via `BoardRenderer`.
    pub board_dirty: bool,
    /// `TextLayer` chrome needs to be repainted.
    pub chrome_dirty: bool,
    /// Request clean application exit (`q`, `Ctrl+Q`, or idle `Ctrl+C`).
    pub quit: bool,
    /// Request loading a new board/fixture from disk.
    pub load_board: Option<BoardSource>,
    /// Request starting or restarting a background routing run (`r`, mode switch to routed).
    pub start_run: bool,
    /// Request cooperative cancellation of an active routing run (`x`, first `Ctrl+C`).
    pub stop_run: bool,
    /// Updated `OSC 22` pointer shape to apply via `App::set_pointer_shape`.
    pub pointer_shape: Option<PointerShape>,
}

impl WorkbenchEffects {
    fn mark_both(&mut self) {
        self.board_dirty = true;
        self.chrome_dirty = true;
    }

    fn mark_chrome(&mut self) {
        self.chrome_dirty = true;
    }
}

/// Complete headless workbench UI state for `pcb-tui`.
pub struct WorkbenchState {
    /// Currently committed board, if loaded.
    pub board: Option<Arc<Board>>,
    /// Source of the currently committed board.
    pub current_source: Option<BoardSource>,
    /// Optional local `.kicad_pcb` file pinned at the top of the Fixture Picker.
    pub pinned_local: Option<PathBuf>,
    /// Available repository fixtures (may be empty when launched outside the repo).
    pub fixtures: Vec<FixtureSummary>,
    /// Whether a fixtures directory was successfully loaded.
    pub has_fixtures_dir: bool,
    /// Commit/rollback tracker for board switches.
    pub selection: FixtureSelection,
    /// Active inspection / routing engine mode.
    pub mode: EngineMode,
    /// Per-layer and overlay visibility flags.
    pub visibility: LayerVisibility,
    /// 2D orthographic board camera.
    pub camera: Camera,
    /// Timeline scrubbing mode (`FollowLive` or `Pinned`).
    pub scrub_mode: ScrubMode,
    /// Current routing status badge.
    pub status: RunStatus,
    /// Most recent active routing phase, if any.
    pub current_phase: Option<RoutePhase>,
    /// Elapsed routing duration for the toolbar readout.
    pub elapsed: Duration,
    /// Total retained events in the current timeline.
    pub total_events: usize,
    /// Optional metadata label for the currently viewed timeline frame.
    pub current_event_label: Option<String>,
    /// Active error banner message, if any.
    pub error_banner: Option<String>,
    /// Display label of a board currently being parsed off the main thread, if any.
    pub loading_board: Option<String>,
    /// User sidebar visibility preference (`Auto`, `Open`, `Hidden`).
    pub sidebar_pref: SidebarPref,
    /// Vertical scroll offset for the copper layers list in the sidebar.
    pub sidebar_scroll: usize,
    /// Zen mode hides toolbar, sidebar, and timeline so `board_rect` fills 100% of the surface.
    pub zen_mode: bool,
    /// Active centered modal, if open.
    pub modal: Option<ModalState>,
    /// Current computed 4-region layout.
    pub layout: Layout,
    /// Clickable chrome regions from the latest paint pass.
    pub hit_map: HitMap,
    /// Active pointer drag capture.
    pub active_drag: ActiveDrag,
    /// Last emitted `OSC 22` pointer shape (deduplicated).
    pub pointer_shape: PointerShape,
    /// Whether the camera has been fitted to the current board at least once.
    camera_fitted: bool,
}

impl WorkbenchState {
    /// Construct initial workbench state with a loaded board, fixtures list, mode, and viewport.
    #[must_use]
    pub fn new(
        grid: GridSize,
        cell_size: CellSize,
        mode: EngineMode,
        fixtures: Vec<FixtureSummary>,
        has_fixtures_dir: bool,
        pinned_local: Option<PathBuf>,
    ) -> Self {
        let mut ids = Vec::with_capacity(fixtures.len() + usize::from(pinned_local.is_some()));
        if let Some(path) = &pinned_local {
            ids.push(BoardSource::LocalFile(path.clone()).selection_id());
        }
        for f in &fixtures {
            ids.push(f.id.clone());
        }
        let layout = Layout::compute(grid, cell_size, SidebarPref::Auto, false, false);
        Self {
            board: None,
            current_source: None,
            pinned_local,
            fixtures,
            has_fixtures_dir,
            selection: FixtureSelection::new(ids),
            mode,
            visibility: LayerVisibility::default(),
            camera: Camera::default(),
            scrub_mode: ScrubMode::FollowLive,
            status: RunStatus::Idle,
            current_phase: None,
            elapsed: Duration::ZERO,
            total_events: 0,
            current_event_label: None,
            error_banner: None,
            loading_board: None,
            sidebar_pref: SidebarPref::Auto,
            sidebar_scroll: 0,
            zen_mode: false,
            modal: None,
            layout,
            hit_map: HitMap::default(),
            active_drag: ActiveDrag::None,
            pointer_shape: PointerShape::Default,
            camera_fitted: false,
        }
    }

    /// Apply the result of loading `candidate` board, preserving the previous committed board and
    /// surfacing an Error Banner on failure (`FixtureSelection::apply_load_result` parity).
    pub fn apply_board_load(
        &mut self,
        candidate: BoardSource,
        result: Result<Arc<Board>, String>,
    ) -> WorkbenchEffects {
        self.loading_board = None;
        let mut effects = WorkbenchEffects::default();
        let candidate_id = candidate.selection_id();
        match self.selection.apply_load_result(&candidate_id, result) {
            Ok(board) => {
                if self.status.is_active() {
                    effects.stop_run = true;
                }
                self.visibility = LayerVisibility::for_board(&board);
                self.board = Some(board);
                self.current_source = Some(candidate);
                self.sidebar_scroll = 0;
                self.scrub_mode = ScrubMode::FollowLive;
                self.error_banner = None;
                self.camera_fitted = false;
                self.recompute_layout();
                self.fit_camera();
                if self.mode.is_routed() {
                    effects.start_run = true;
                }
                effects.mark_both();
            }
            Err((_rollback_idx, err)) => {
                self.error_banner = Some(err);
                let prev_board_rect = self.layout.board_rect;
                self.recompute_layout();
                if self.layout.board_rect != prev_board_rect {
                    effects.board_dirty = true;
                }
                effects.mark_chrome();
            }
        }
        effects
    }

    /// Display label for the currently committed board in the top toolbar.
    #[must_use]
    pub fn board_title(&self) -> String {
        if let Some(src) = &self.current_source {
            src.display_label()
        } else if let Some(board) = &self.board {
            board.name.clone()
        } else {
            "(no board)".to_string()
        }
    }

    /// Recompute [`Layout`] from the current grid, cell size, sidebar pref, zen mode, and banner.
    pub fn recompute_layout(&mut self) {
        self.layout = Layout::compute(
            self.layout.grid,
            self.layout.cell_size,
            self.sidebar_pref,
            self.zen_mode,
            self.error_banner.is_some(),
        );
        if !self.camera_fitted && !self.layout.too_small {
            self.fit_camera();
        }
    }

    /// Fit the camera to the active board outline inside `layout.board_rect`.
    pub fn fit_camera(&mut self) -> bool {
        let Some(board) = &self.board else {
            return false;
        };
        if self.layout.too_small
            || self.layout.board_rect.width == 0
            || self.layout.board_rect.height == 0
        {
            return false;
        }
        let fitted = self.camera.fit_board(
            board.outline,
            f64::from(self.layout.board_rect.width),
            f64::from(self.layout.board_rect.height),
        );
        if fitted {
            self.camera_fitted = true;
        }
        fitted
    }

    /// Update timeline metadata displayed in the bottom timeline bar.
    pub fn update_timeline_meta(
        &mut self,
        total_events: usize,
        meta: Option<EventMeta>,
    ) -> WorkbenchEffects {
        let mut effects = WorkbenchEffects::default();
        let next_label = meta.map(|m| m.format_label(self.board.as_deref()));
        if self.total_events != total_events || self.current_event_label != next_label {
            self.total_events = total_events;
            self.current_event_label = next_label;
            effects.mark_chrome();
        }
        effects
    }

    /// Return the full ordered list of Fixture Picker entries, with any pinned local file first.
    #[must_use]
    pub fn picker_entries(&self) -> Vec<PickerEntry> {
        let mut out =
            Vec::with_capacity(self.fixtures.len() + usize::from(self.pinned_local.is_some()));
        if let Some(path) = &self.pinned_local {
            let source = BoardSource::LocalFile(path.clone());
            out.push(PickerEntry {
                label: source.display_label(),
                description: path.display().to_string(),
                source,
            });
        }
        for f in &self.fixtures {
            out.push(PickerEntry {
                source: BoardSource::Fixture(f.id.clone()),
                label: f.id.clone(),
                description: f.description.clone(),
            });
        }
        out
    }

    /// Filter [`Self::picker_entries`] by case-insensitive substring match against `query`.
    #[must_use]
    pub fn filtered_picker_entries(&self, query: &str) -> Vec<PickerEntry> {
        let needle = query.trim().to_ascii_lowercase();
        let all = self.picker_entries();
        if needle.is_empty() {
            return all;
        }
        all.into_iter()
            .filter(|entry| {
                entry.label.to_ascii_lowercase().contains(&needle)
                    || entry.description.to_ascii_lowercase().contains(&needle)
            })
            .collect()
    }

    /// Handle terminal grid or cell-size changes.
    pub fn handle_resize(&mut self, grid: GridSize, cell_size: CellSize) -> WorkbenchEffects {
        let mut effects = WorkbenchEffects::default();
        let was_too_small = self.layout.too_small;
        self.layout.grid = grid;
        self.layout.cell_size = cell_size;
        self.recompute_layout();
        if was_too_small && !self.layout.too_small && !self.camera_fitted {
            self.fit_camera();
        }
        effects.mark_both();
        effects
    }

    /// Handle a keyboard event according to the conflict-free keymap and modal capture rules.
    pub fn handle_key(&mut self, event: &KeyEvent) -> WorkbenchEffects {
        let mut effects = WorkbenchEffects::default();
        if event.kind == KeyKind::Release {
            return effects;
        }
        let mods = event.modifiers.without_locks();
        let is_repeat = event.kind == KeyKind::Repeat;

        // Ctrl+Q always quits immediately, even when a modal is open.
        if !is_repeat && mods == Modifiers::CTRL && matches!(event.key, Key::Char('q' | 'Q')) {
            effects.quit = true;
            return effects;
        }

        // Two-stage Ctrl+C: stop a Running run first; quit when idle or pressed again while Stopping.
        if !is_repeat && mods == Modifiers::CTRL && matches!(event.key, Key::Char('c' | 'C')) {
            if matches!(self.status, RunStatus::Running) {
                effects.stop_run = true;
                effects.mark_chrome();
            } else {
                effects.quit = true;
            }
            return effects;
        }

        // Modals capture all remaining key events.
        if self.modal.is_some() {
            return self.handle_modal_key(event, mods, is_repeat);
        }

        // Normal workbench bindings.
        if is_repeat {
            return self.handle_repeatable_key(event, mods);
        }

        // Check repeatable keys on Press too.
        let rep = self.handle_repeatable_key(event, mods);
        if rep.board_dirty || rep.chrome_dirty {
            return rep;
        }

        // Non-repeatable single-press bindings.
        match (event.key, mods) {
            (Key::Escape, Modifiers::NONE) => {
                self.dismiss_error_banner(&mut effects);
            }
            (Key::Char('q'), Modifiers::NONE) => {
                effects.quit = true;
            }
            (Key::Char('f' | '0'), Modifiers::NONE) => {
                if self.fit_camera() {
                    effects.board_dirty = true;
                }
            }
            (Key::Char(c @ '1'..='9'), Modifiers::NONE) => {
                let idx = (c as usize) - ('1' as usize);
                if let Some(board) = &self.board
                    && self.visibility.toggle_layer_index(board, idx)
                {
                    effects.mark_both();
                }
            }
            (Key::Char('o'), Modifiers::NONE) => {
                self.open_fixture_picker();
                effects.mark_chrome();
            }
            (Key::Char('m'), Modifiers::NONE) => {
                self.cycle_mode(1, &mut effects);
            }
            (Key::Char('r'), Modifiers::NONE) => {
                if self.mode.is_routed() {
                    effects.start_run = true;
                    effects.mark_chrome();
                }
            }
            (Key::Char('x'), Modifiers::NONE) => {
                if self.status.is_active() {
                    effects.stop_run = true;
                    effects.mark_chrome();
                }
            }
            (Key::Char('b'), Modifiers::NONE) => {
                self.toggle_sidebar();
                effects.mark_both();
            }
            (Key::Char('z'), Modifiers::NONE) => {
                self.zen_mode = !self.zen_mode;
                self.recompute_layout();
                effects.mark_both();
            }
            (Key::Home, Modifiers::NONE) => {
                if self.mode.is_routed() && self.total_events > 0 {
                    self.scrub_mode.scrub_to(0, self.total_events);
                    effects.mark_both();
                }
            }
            (Key::End, Modifiers::NONE) => {
                if self.mode.is_routed() {
                    self.scrub_mode.follow_live();
                    effects.mark_both();
                }
            }
            (Key::Char(' '), Modifiers::NONE) => {
                self.toggle_scrub_live(&mut effects);
            }
            _ => {
                // Shifted / symbol bindings that may arrive as either Kitty unshifted+SHIFT or
                // legacy shifted char.
                if is_shifted_char(event, mods, '?', '/') {
                    self.modal = Some(ModalState::Help);
                    effects.mark_chrome();
                } else if is_shifted_char(event, mods, 'M', 'm') {
                    self.cycle_mode(-1, &mut effects);
                } else if let Some(kind) = overlay_key_for_event(event, mods) {
                    self.toggle_overlay(kind, &mut effects);
                }
            }
        }
        effects
    }

    fn handle_repeatable_key(&mut self, event: &KeyEvent, mods: Modifiers) -> WorkbenchEffects {
        let mut effects = WorkbenchEffects::default();
        let bw = f64::from(self.layout.board_rect.width);
        let bh = f64::from(self.layout.board_rect.height);

        match (event.key, mods) {
            (Key::Char('h'), Modifiers::NONE) if bw > 0.0 => {
                self.camera.pan_by_px(bw * KEY_PAN_FRACTION, 0.0);
                effects.board_dirty = true;
            }
            (Key::Char('l'), Modifiers::NONE) if bw > 0.0 => {
                self.camera.pan_by_px(-bw * KEY_PAN_FRACTION, 0.0);
                effects.board_dirty = true;
            }
            (Key::Char('k'), Modifiers::NONE) if bh > 0.0 => {
                self.camera.pan_by_px(0.0, bh * KEY_PAN_FRACTION);
                effects.board_dirty = true;
            }
            (Key::Char('j'), Modifiers::NONE) if bh > 0.0 => {
                self.camera.pan_by_px(0.0, -bh * KEY_PAN_FRACTION);
                effects.board_dirty = true;
            }
            (Key::Char('='), Modifiers::NONE) if bw > 0.0 && bh > 0.0 => {
                self.zoom_center(bw, bh, KEY_ZOOM_FACTOR, &mut effects);
            }
            (Key::Char('-'), Modifiers::NONE) if bw > 0.0 && bh > 0.0 => {
                self.zoom_center(bw, bh, 1.0 / KEY_ZOOM_FACTOR, &mut effects);
            }
            (Key::Left, Modifiers::NONE) if self.mode.is_routed() => {
                self.scrub_mode.step_back(self.total_events);
                effects.mark_both();
            }
            (Key::Right, Modifiers::NONE) if self.mode.is_routed() => {
                self.scrub_mode.step_forward(self.total_events);
                effects.mark_both();
            }
            (Key::Left, Modifiers::SHIFT) | (Key::Char('['), Modifiers::NONE)
                if self.mode.is_routed() =>
            {
                self.step_timeline_by(-(TIMELINE_COARSE_STEP as isize));
                effects.mark_both();
            }
            (Key::Right, Modifiers::SHIFT) | (Key::Char(']'), Modifiers::NONE)
                if self.mode.is_routed() =>
            {
                self.step_timeline_by(TIMELINE_COARSE_STEP as isize);
                effects.mark_both();
            }
            _ => {
                if is_shifted_char(event, mods, '+', '=') && bw > 0.0 && bh > 0.0 {
                    self.zoom_center(bw, bh, KEY_ZOOM_FACTOR, &mut effects);
                }
            }
        }
        effects
    }

    fn handle_modal_key(
        &mut self,
        event: &KeyEvent,
        mods: Modifiers,
        is_repeat: bool,
    ) -> WorkbenchEffects {
        let mut effects = WorkbenchEffects::default();
        match &self.modal {
            Some(ModalState::Help) => {
                if !is_repeat
                    && (matches!((event.key, mods), (Key::Escape, Modifiers::NONE))
                        || is_shifted_char(event, mods, '?', '/'))
                {
                    self.modal = None;
                    effects.mark_chrome();
                }
            }
            Some(ModalState::FixturePicker(_)) => match (event.key, mods) {
                (Key::Escape, Modifiers::NONE) if !is_repeat => {
                    self.modal = None;
                    effects.mark_chrome();
                }
                (Key::Up, Modifiers::NONE) => {
                    if let Some(ModalState::FixturePicker(picker)) = &mut self.modal {
                        picker.selected = picker.selected.saturating_sub(1);
                        effects.mark_chrome();
                    }
                }
                (Key::Down, Modifiers::NONE) => {
                    let count = self.picker_match_count();
                    if let Some(ModalState::FixturePicker(picker)) = &mut self.modal
                        && count > 0
                    {
                        picker.selected = (picker.selected + 1).min(count - 1);
                        effects.mark_chrome();
                    }
                }
                (Key::Enter, Modifiers::NONE) if !is_repeat => {
                    let chosen = self.selected_picker_source();
                    self.modal = None;
                    effects.mark_chrome();
                    if let Some(source) = chosen {
                        if self.status.is_active() {
                            effects.stop_run = true;
                        }
                        effects.load_board = Some(source);
                    }
                }
                (Key::Backspace, Modifiers::NONE) => {
                    if let Some(ModalState::FixturePicker(picker)) = &mut self.modal
                        && picker.query.pop().is_some()
                    {
                        picker.selected = 0;
                        picker.scroll = 0;
                        effects.mark_chrome();
                    }
                }
                _ => {
                    if !mods.contains(Modifiers::CTRL)
                        && !mods.contains(Modifiers::ALT)
                        && !mods.contains(Modifiers::SUPER)
                        && let Some(ch) = printable_filter_char(event, mods)
                        && let Some(ModalState::FixturePicker(picker)) = &mut self.modal
                    {
                        picker.query.push(ch);
                        picker.selected = 0;
                        picker.scroll = 0;
                        effects.mark_chrome();
                    }
                }
            },
            None => {}
        }
        effects
    }

    /// Handle a pointer (mouse button / motion / leave) event with coordinates in surface pixels.
    pub fn handle_pointer(&mut self, event: &PointerEvent) -> WorkbenchEffects {
        let mut effects = WorkbenchEffects::default();
        let cell = self.layout.pixel_to_cell(event.position);

        match event.kind {
            PointerKind::Press(button) => {
                // Modal click handling: item click selects, outside click closes, body absorbs.
                if self.modal.is_some() {
                    if button == MouseButton::Left {
                        match self.hit_map.hit(cell) {
                            Some((_, HitTarget::PickerItem(idx))) => {
                                let source = self.picker_source_at(idx);
                                self.modal = None;
                                effects.mark_chrome();
                                if let Some(source) = source {
                                    if self.status.is_active() {
                                        effects.stop_run = true;
                                    }
                                    effects.load_board = Some(source);
                                }
                            }
                            Some((_, HitTarget::ModalBody)) => {}
                            _ => {
                                self.modal = None;
                                effects.mark_chrome();
                            }
                        }
                    }
                    self.update_pointer_shape(cell, &mut effects);
                    return effects;
                }

                // Chrome hit-testing takes precedence over canvas drag.
                if button == MouseButton::Left
                    && let Some((rect, target)) = self.hit_map.hit(cell)
                {
                    self.activate_hit_target(target, rect, event.position, &mut effects);
                    self.update_pointer_shape(cell, &mut effects);
                    return effects;
                }

                // Canvas pan drag or double-click Fit.
                if matches!(button, MouseButton::Left | MouseButton::Middle)
                    && self.layout.is_on_board_canvas(event.position)
                {
                    if button == MouseButton::Left && event.clicks >= 2 {
                        self.active_drag = ActiveDrag::None;
                        if self.fit_camera() {
                            effects.board_dirty = true;
                        }
                    } else {
                        self.active_drag = ActiveDrag::Pan {
                            last_px: event.position,
                        };
                    }
                }
            }
            PointerKind::Move => match self.active_drag {
                ActiveDrag::Pan { last_px } => {
                    let dx = f64::from(event.position.x) - f64::from(last_px.x);
                    let dy = f64::from(event.position.y) - f64::from(last_px.y);
                    self.active_drag = ActiveDrag::Pan {
                        last_px: event.position,
                    };
                    if dx != 0.0 || dy != 0.0 {
                        self.camera.pan_by_px(dx, dy);
                        effects.board_dirty = true;
                    }
                }
                ActiveDrag::Scrub { track_rect } => {
                    self.scrub_from_pixel_x(track_rect, event.position.x, &mut effects);
                }
                ActiveDrag::None => {}
            },
            PointerKind::Release(button) => {
                if matches!(
                    (self.active_drag, button),
                    (
                        ActiveDrag::Pan { .. },
                        MouseButton::Left | MouseButton::Middle
                    ) | (ActiveDrag::Scrub { .. }, MouseButton::Left)
                ) {
                    self.active_drag = ActiveDrag::None;
                }
            }
            PointerKind::Leave => {
                self.active_drag = ActiveDrag::None;
                self.set_pointer_shape(PointerShape::Default, &mut effects);
                return effects;
            }
            _ => {}
        }

        self.update_pointer_shape(cell, &mut effects);
        effects
    }

    /// Handle a mouse wheel event (cursor-anchored zoom over canvas, layer scroll over sidebar).
    pub fn handle_wheel(&mut self, event: &WheelEvent) -> WorkbenchEffects {
        let mut effects = WorkbenchEffects::default();
        if self.layout.too_small || event.delta_y == 0 {
            return effects;
        }
        let cell = self.layout.pixel_to_cell(event.position);

        // Scroll Fixture Picker when open.
        if matches!(self.modal, Some(ModalState::FixturePicker(_))) {
            let count = self.picker_match_count();
            if let Some(ModalState::FixturePicker(picker)) = &mut self.modal
                && count > 0
            {
                if event.delta_y > 0 {
                    picker.selected = (picker.selected + 1).min(count - 1);
                } else {
                    picker.selected = picker.selected.saturating_sub(1);
                }
                effects.mark_chrome();
            }
            return effects;
        }
        if self.modal.is_some() {
            return effects;
        }

        // Scroll copper layers inside sidebar when hovering it.
        if let Some(sidebar_rect) = self.layout.sidebar.rect()
            && rect_contains_cell(sidebar_rect, cell)
        {
            let layer_count = self.board.as_ref().map_or(0, |b| b.layers.len());
            let max_scroll = layer_count.saturating_sub(1);
            let next = if event.delta_y > 0 {
                (self.sidebar_scroll + 1).min(max_scroll)
            } else {
                self.sidebar_scroll.saturating_sub(1)
            };
            if next != self.sidebar_scroll {
                self.sidebar_scroll = next;
                effects.mark_chrome();
            }
            return effects;
        }

        // Cursor-anchored zoom over board canvas.
        if self.layout.is_on_board_canvas(event.position) {
            let local_x = f64::from(event.position.x) - f64::from(self.layout.board_rect.x);
            let local_y = f64::from(event.position.y) - f64::from(self.layout.board_rect.y);
            let factor = if event.delta_y < 0 {
                WHEEL_ZOOM_FACTOR
            } else {
                1.0 / WHEEL_ZOOM_FACTOR
            };
            self.camera.zoom_at_local_px(local_x, local_y, factor);
            effects.board_dirty = true;
        }
        effects
    }

    /// Paint all active dark-CAD opaque `TextLayer` chrome regions and rebuild [`Self::hit_map`].
    pub fn paint_chrome(&mut self, surface: &mut impl TextSurface) {
        surface.clear();
        self.hit_map.clear();

        if self.layout.too_small {
            self.paint_too_small(surface);
            return;
        }

        if let Some(rect) = self.layout.toolbar {
            self.paint_toolbar(surface, rect);
        }
        if let Some(rect) = self.layout.error_banner {
            self.paint_error_banner(surface, rect);
        }
        if let Some(rect) = self.layout.sidebar.rect() {
            self.paint_sidebar(surface, rect);
        }
        if let Some(rect) = self.layout.timeline {
            self.paint_timeline(surface, rect);
        }

        // Paint centered modal last so its hit targets win on overlap.
        match &self.modal {
            Some(ModalState::FixturePicker(_)) => self.paint_fixture_picker(surface),
            Some(ModalState::Help) => self.paint_help_modal(surface),
            None => {}
        }
    }

    fn paint_too_small(&self, surface: &mut impl TextSurface) {
        let grid = self.layout.grid;
        let bg = TextStyle::new().fg(PRIMARY_TEXT).bg(CANVAS_BACKDROP);
        surface.fill(cell_rect(0, 0, grid.cols, grid.rows), ' ', bg);
        let msg = "Terminal too small (min 40×10)";
        let msg_w = TextLayer::width_of(msg);
        let col = grid.cols.saturating_sub(msg_w) / 2;
        let row = grid.rows / 2;
        surface.print_within(col, row, grid.cols.saturating_sub(col), msg, bg.bold());
    }

    fn paint_toolbar(&mut self, surface: &mut impl TextSurface, rect: CellRect) {
        let base = TextStyle::new().fg(PRIMARY_TEXT).bg(PANEL_BG);
        let muted = TextStyle::new().fg(MUTED_TEXT).bg(PANEL_BG);
        let pill_active = TextStyle::new().fg(PRIMARY_TEXT).bg(ACTIVE_PILL_BG).bold();
        let pill_idle = TextStyle::new().fg(MUTED_TEXT).bg(PANEL_BG);

        surface.fill(rect, ' ', base);

        let cols = rect.cols;
        let row = rect.row;

        let run_label = if self.status.is_active() {
            "[Stop]"
        } else {
            "[Run]"
        };
        let active_mode_label = match self.mode {
            EngineMode::KiCadReference => " Ref ",
            EngineMode::GridRouter => " Grid ",
            EngineMode::ShapeRouter => " Shape ",
        };

        // Progressive elision strictly in spec order until everything fits cleanly without
        // clipping: drop [?] -> events -> elapsed -> phase -> Fit -> inactive mode pills.
        let mut show_help = true;
        let mut show_events = self.mode.is_routed();
        let mut show_elapsed = self.mode.is_routed();
        let mut show_phase = self.current_phase.is_some();
        let mut show_fit = true;
        let mut show_all_modes = true;

        let min_title_w: u16 = 6;
        let build_right_text = |s_phase: bool, s_elapsed: bool, s_events: bool| -> String {
            if let Some(loading) = &self.loading_board {
                return format!("Loading {loading}...");
            }
            let mut parts: Vec<String> = vec![self.status.label().to_string()];
            if s_phase && let Some(phase) = self.current_phase {
                parts.push(format_phase(phase).to_string());
            }
            if s_elapsed {
                parts.push(format_elapsed(self.elapsed));
            }
            if s_events {
                parts.push(format!("{} ev", self.total_events));
            }
            parts.join(" · ")
        };

        let compute_needed = |s_help: bool,
                              s_events: bool,
                              s_elapsed: bool,
                              s_phase: bool,
                              s_fit: bool,
                              s_all_modes: bool|
         -> (String, u16, u16) {
            let status_text = build_right_text(s_phase, s_elapsed, s_events);
            let help_w = if s_help { 4 } else { 0 }; // " [?]"
            let right_w = 3u16 // " ● "
                .saturating_add(TextLayer::width_of(&status_text))
                .saturating_add(help_w)
                .saturating_add(1);
            let modes_w = if s_all_modes {
                5 + 6 + 7 // " Ref " " Grid " " Shape "
            } else {
                TextLayer::width_of(active_mode_label)
            };
            let left_controls_w = 1 // space after title
                + modes_w
                + 1
                + TextLayer::width_of(run_label)
                + if s_fit { 6 } else { 0 }; // " [Fit]"
            (status_text, left_controls_w, right_w)
        };

        let (mut status_text, mut fixed_controls_w, mut right_w) = compute_needed(
            show_help,
            show_events,
            show_elapsed,
            show_phase,
            show_fit,
            show_all_modes,
        );

        let fits = |left_ctrl: u16, rw: u16| -> bool {
            1u16.saturating_add(min_title_w)
                .saturating_add(left_ctrl)
                .saturating_add(1)
                .saturating_add(rw)
                <= cols
        };

        for step in 0..6 {
            if fits(fixed_controls_w, right_w) {
                break;
            }
            match step {
                0 => show_help = false,
                1 => show_events = false,
                2 => show_elapsed = false,
                3 => show_phase = false,
                4 => show_fit = false,
                _ => show_all_modes = false,
            }
            (status_text, fixed_controls_w, right_w) = compute_needed(
                show_help,
                show_events,
                show_elapsed,
                show_phase,
                show_fit,
                show_all_modes,
            );
        }

        // Paint right cluster.
        let status_dot_style = TextStyle::new()
            .fg(rgb8(status_color_rgb(&self.status)))
            .bg(PANEL_BG);
        let right_start = cols.saturating_sub(right_w);
        let mut rx = right_start;
        rx = rx.saturating_add(surface.print_within(
            rx,
            row,
            cols.saturating_sub(rx),
            " ● ",
            status_dot_style,
        ));
        rx = rx.saturating_add(surface.print_within(
            rx,
            row,
            cols.saturating_sub(rx),
            &status_text,
            muted,
        ));
        if show_help {
            let help_col = rx.saturating_add(1);
            let _ = surface.print_within(rx, row, cols.saturating_sub(rx), " ", base);
            let w = surface.print_within(
                help_col,
                row,
                cols.saturating_sub(help_col),
                "[?]",
                pill_idle,
            );
            self.hit_map
                .push(cell_rect(help_col, row, w, 1), HitTarget::OpenHelp);
        }

        // Paint left cluster within [0, right_start).
        let left_limit = right_start.saturating_sub(1);
        let mut x: u16 = 1;
        let title_budget = left_limit
            .saturating_sub(x + fixed_controls_w)
            .max(min_title_w);
        let title = TextLayer::truncate(&self.board_title(), title_budget);
        let title_w = surface.print_within(
            x,
            row,
            left_limit.saturating_sub(x),
            &title,
            TextStyle::new().fg(ACCENT_TEXT).bg(PANEL_BG).bold(),
        );
        self.hit_map
            .push(cell_rect(x, row, title_w, 1), HitTarget::OpenPicker);
        x = x.saturating_add(title_w).saturating_add(1);

        // Mode pills: all 3 ("Ref", "Grid", "Shape") when room permits, or active mode pill on narrow viewports.
        if show_all_modes {
            for (mode, label) in [
                (EngineMode::KiCadReference, " Ref "),
                (EngineMode::GridRouter, " Grid "),
                (EngineMode::ShapeRouter, " Shape "),
            ] {
                if x >= left_limit {
                    break;
                }
                let style = if self.mode == mode {
                    pill_active
                } else {
                    pill_idle
                };
                let w = surface.print_within(x, row, left_limit.saturating_sub(x), label, style);
                self.hit_map
                    .push(cell_rect(x, row, w, 1), HitTarget::SelectMode(mode));
                x = x.saturating_add(w);
            }
        } else if x < left_limit {
            let next_idx = (self.mode.to_index() + 1) % EngineMode::ALL.len();
            let next_mode = EngineMode::from_index(next_idx).unwrap_or(EngineMode::KiCadReference);
            let w = surface.print_within(
                x,
                row,
                left_limit.saturating_sub(x),
                active_mode_label,
                pill_active,
            );
            self.hit_map
                .push(cell_rect(x, row, w, 1), HitTarget::SelectMode(next_mode));
            x = x.saturating_add(w);
        }

        // Run / Stop button
        x = x.saturating_add(1);
        if x < left_limit {
            let run_style = if self.mode.is_routed() {
                pill_active
            } else {
                muted
            };
            let w =
                surface.print_within(x, row, left_limit.saturating_sub(x), run_label, run_style);
            self.hit_map
                .push(cell_rect(x, row, w, 1), HitTarget::ToggleRun);
            x = x.saturating_add(w);
        }

        // Fit button (elided after phase)
        if show_fit {
            x = x.saturating_add(1);
            if x < left_limit {
                let w =
                    surface.print_within(x, row, left_limit.saturating_sub(x), "[Fit]", pill_idle);
                self.hit_map
                    .push(cell_rect(x, row, w, 1), HitTarget::FitBoard);
            }
        }
    }

    fn paint_error_banner(&mut self, surface: &mut impl TextSurface, rect: CellRect) {
        let style = TextStyle::new()
            .fg(ERROR_BANNER_TEXT)
            .bg(ERROR_BANNER_BG)
            .bold();
        surface.fill(rect, ' ', style);
        let dismiss = " [Esc]";
        let dismiss_w = TextLayer::width_of(dismiss);
        let msg_budget = rect.cols.saturating_sub(dismiss_w + 2);
        let msg = self.error_banner.as_deref().unwrap_or("");
        let truncated = TextLayer::truncate(&format!("Error: {msg}"), msg_budget);
        surface.print_within(rect.col + 1, rect.row, msg_budget, &truncated, style);
        let dismiss_col = rect.col + rect.cols.saturating_sub(dismiss_w);
        surface.print_within(dismiss_col, rect.row, dismiss_w, dismiss, style);
        self.hit_map.push(rect, HitTarget::DismissError);
    }

    fn paint_sidebar(&mut self, surface: &mut impl TextSurface, rect: CellRect) {
        let bg = TextStyle::new().fg(PRIMARY_TEXT).bg(PANEL_BG);
        let header = TextStyle::new().fg(MUTED_TEXT).bg(PANEL_BG).bold();
        let muted = TextStyle::new().fg(MUTED_TEXT).bg(PANEL_BG);

        surface.fill(rect, ' ', bg);

        let overlays_rows: u16 = 6; // 1 header + 5 overlays
        let mut row = rect.row;
        let max_row = rect.row.saturating_add(rect.rows);

        if row < max_row {
            surface.print_within(
                rect.col + 1,
                row,
                rect.cols.saturating_sub(2),
                "COPPER LAYERS",
                header,
            );
            row = row.saturating_add(1);
        }

        let layers_end = max_row.saturating_sub(overlays_rows + 1).max(row);
        let layers: Vec<(LayerId, String, u32)> = self
            .board
            .as_ref()
            .map(|b| {
                b.layers
                    .iter()
                    .map(|l| {
                        (
                            l.id,
                            l.name.clone(),
                            parse_hex_rgb(pcb_core::layer_color(b, l.id)),
                        )
                    })
                    .collect()
            })
            .unwrap_or_default();

        let visible_layer_slots = usize::from(layers_end.saturating_sub(row));
        if visible_layer_slots > 0 && !layers.is_empty() {
            let max_scroll = layers.len().saturating_sub(visible_layer_slots);
            self.sidebar_scroll = self.sidebar_scroll.min(max_scroll);
            for (offset, (layer_id, name, swatch_rgb)) in layers
                .iter()
                .enumerate()
                .skip(self.sidebar_scroll)
                .take(visible_layer_slots)
            {
                let visible = self.visibility.is_layer_visible(*layer_id);
                let swatch_style = TextStyle::new().fg(rgb8(*swatch_rgb)).bg(PANEL_BG);
                let row_style = if visible { bg } else { muted };
                let check = if visible { "[x]" } else { "[ ]" };
                let hint = if offset < 9 {
                    format!("[{}]", offset + 1)
                } else {
                    String::new()
                };
                let hint_w = TextLayer::width_of(&hint);
                let name_budget = rect.cols.saturating_sub(7 + hint_w);
                let short_name = TextLayer::truncate(name, name_budget);

                let mut x = rect.col + 1;
                x = x.saturating_add(surface.print_within(x, row, 2, "■ ", swatch_style));
                x = x.saturating_add(surface.print_within(x, row, 4, check, row_style));
                x = x.saturating_add(surface.print_within(x, row, 1, " ", row_style));
                let _ = surface.print_within(x, row, name_budget, &short_name, row_style);
                if hint_w > 0 {
                    let hx = rect.col + rect.cols.saturating_sub(hint_w + 1);
                    surface.print_within(hx, row, hint_w, &hint, muted);
                }
                self.hit_map.push(
                    cell_rect(rect.col, row, rect.cols, 1),
                    HitTarget::ToggleLayer(*layer_id),
                );
                row = row.saturating_add(1);
            }
        }

        // Leave 1 blank separator row before OVERLAYS when room permits.
        if row < max_row.saturating_sub(overlays_rows) {
            row = row.saturating_add(1);
        }

        if row < max_row {
            surface.print_within(
                rect.col + 1,
                row,
                rect.cols.saturating_sub(2),
                "OVERLAYS",
                header,
            );
            row = row.saturating_add(1);
        }

        let overlay_items = [
            (
                OverlayKind::Outline,
                "Outline/Cutouts",
                "[O]",
                self.visibility.outline,
            ),
            (OverlayKind::Pads, "Pads", "[P]", self.visibility.pads),
            (OverlayKind::Vias, "Vias", "[V]", self.visibility.vias),
            (
                OverlayKind::Keepouts,
                "Keepouts",
                "[K]",
                self.visibility.keepouts,
            ),
            (
                OverlayKind::Pours,
                "Copper Pours",
                "[C]",
                self.visibility.pours,
            ),
        ];

        for (kind, label, hint, enabled) in overlay_items {
            if row >= max_row {
                break;
            }
            let row_style = if enabled { bg } else { muted };
            let check = if enabled { "[x]" } else { "[ ]" };
            let hint_w = TextLayer::width_of(hint);
            let label_budget = rect.cols.saturating_sub(6 + hint_w);
            let short_label = TextLayer::truncate(label, label_budget);
            let mut x = rect.col + 1;
            x = x.saturating_add(surface.print_within(x, row, 4, check, row_style));
            x = x.saturating_add(surface.print_within(x, row, 1, " ", row_style));
            let _ = surface.print_within(x, row, label_budget, &short_label, row_style);
            let hx = rect.col + rect.cols.saturating_sub(hint_w + 1);
            surface.print_within(hx, row, hint_w, hint, muted);
            self.hit_map.push(
                cell_rect(rect.col, row, rect.cols, 1),
                HitTarget::ToggleOverlay(kind),
            );
            row = row.saturating_add(1);
        }
    }

    fn paint_timeline(&mut self, surface: &mut impl TextSurface, rect: CellRect) {
        let bg = TextStyle::new().fg(PRIMARY_TEXT).bg(PANEL_BG);
        let muted = TextStyle::new().fg(MUTED_TEXT).bg(PANEL_BG);
        let pill = TextStyle::new().fg(PRIMARY_TEXT).bg(ACTIVE_PILL_BG);

        surface.fill(rect, ' ', bg);

        let row = rect.row;
        let cols = rect.cols;

        if !self.mode.is_routed() {
            let notice = "KiCad Reference (read-only) · Press m for Grid/Shape routing";
            let truncated = TextLayer::truncate(notice, cols.saturating_sub(2));
            surface.print_within(1, row, cols.saturating_sub(2), &truncated, muted);
            return;
        }

        let mut x: u16 = 1;
        let back_w = surface.print_within(x, row, cols.saturating_sub(x), "[<]", pill);
        self.hit_map
            .push(cell_rect(x, row, back_w, 1), HitTarget::TimelineStepBack);
        x = x.saturating_add(back_w).saturating_add(1);

        let fwd_w = surface.print_within(x, row, cols.saturating_sub(x), "[>]", pill);
        self.hit_map
            .push(cell_rect(x, row, fwd_w, 1), HitTarget::TimelineStepForward);
        x = x.saturating_add(fwd_w).saturating_add(1);

        let live_label = if self.scrub_mode.is_live() {
            "[Live ●]"
        } else {
            "[Live]"
        };
        let live_style = if self.scrub_mode.is_live() {
            TextStyle::new().fg(LIVE_DOT).bg(ACTIVE_PILL_BG).bold()
        } else {
            pill
        };
        let frame_display = if self.total_events == 0 {
            0
        } else {
            self.scrub_mode.effective_frame(self.total_events) + 1
        };
        let counter = format!("{frame_display} / {}", self.total_events);
        let live_w = TextLayer::width_of(live_label);
        let counter_w = TextLayer::width_of(&counter);

        let event_label_raw = self.current_event_label.as_deref().unwrap_or("");
        let show_event_label = cols >= 72 && !event_label_raw.is_empty();
        let event_budget = if show_event_label {
            (cols / 3).min(36)
        } else {
            0
        };
        let event_text = if show_event_label {
            TextLayer::truncate(event_label_raw, event_budget)
        } else {
            String::new()
        };
        let event_w = TextLayer::width_of(&event_text);

        let right_w = live_w
            .saturating_add(1)
            .saturating_add(counter_w)
            .saturating_add(if event_w > 0 { event_w + 3 } else { 0 })
            .saturating_add(1);
        let track_end = cols.saturating_sub(right_w).saturating_sub(1);
        let track_w = track_end.saturating_sub(x);

        if track_w >= 4 {
            let track_rect = cell_rect(x, row, track_w, 1);
            let frac = if self.total_events <= 1 {
                if self.scrub_mode.is_live() { 1.0 } else { 0.0 }
            } else {
                let idx = self.scrub_mode.effective_frame(self.total_events);
                (idx as f64) / ((self.total_events - 1) as f64)
            };
            let knob_offset = ((f64::from(track_w - 1)) * frac).round() as u16;
            let mut bar = String::with_capacity(usize::from(track_w) * 3);
            for i in 0..track_w {
                if i == knob_offset {
                    bar.push('●');
                } else if i < knob_offset {
                    bar.push('━');
                } else {
                    bar.push('─');
                }
            }
            surface.print_within(
                x,
                row,
                track_w,
                &bar,
                TextStyle::new().fg(ACCENT_TEXT).bg(PANEL_BG),
            );
            self.hit_map.push(track_rect, HitTarget::TimelineScrubTrack);
        }

        let mut rx = cols.saturating_sub(right_w);
        let lw = surface.print_within(rx, row, cols.saturating_sub(rx), live_label, live_style);
        self.hit_map
            .push(cell_rect(rx, row, lw, 1), HitTarget::TimelineToggleLive);
        rx = rx.saturating_add(lw).saturating_add(1);
        rx =
            rx.saturating_add(surface.print_within(rx, row, cols.saturating_sub(rx), &counter, bg));
        if event_w > 0 {
            rx = rx.saturating_add(surface.print_within(
                rx,
                row,
                cols.saturating_sub(rx),
                " · ",
                muted,
            ));
            surface.print_within(rx, row, cols.saturating_sub(rx), &event_text, muted);
        }
    }

    fn paint_fixture_picker(&mut self, surface: &mut impl TextSurface) {
        let Some(ModalState::FixturePicker(picker)) = &self.modal else {
            return;
        };
        let query = picker.query.clone();
        let selected_raw = picker.selected;
        let scroll_raw = picker.scroll;

        let grid = self.layout.grid;
        let modal_w = (grid.cols.saturating_sub(4)).clamp(34, 64).min(grid.cols);
        let modal_h = (grid.rows.saturating_sub(2)).clamp(8, 18).min(grid.rows);
        let col = grid.cols.saturating_sub(modal_w) / 2;
        let row = grid.rows.saturating_sub(modal_h) / 2;
        let modal_rect = cell_rect(col, row, modal_w, modal_h);

        let bg = TextStyle::new().fg(PRIMARY_TEXT).bg(MODAL_BG);
        let border = TextStyle::new().fg(MODAL_BORDER).bg(MODAL_BG);
        let muted = TextStyle::new().fg(MUTED_TEXT).bg(MODAL_BG);
        let selected_style = TextStyle::new().fg(PRIMARY_TEXT).bg(ACTIVE_PILL_BG).bold();

        paint_modal_box(surface, modal_rect, " Open Board / Fixture ", bg, border);
        self.hit_map.push(modal_rect, HitTarget::ModalBody);

        let inner_col = col + 2;
        let inner_w = modal_w.saturating_sub(4);

        // Search input row
        let search_row = row + 1;
        let search_line = format!("> {query}_");
        let search_trunc = TextLayer::truncate(&search_line, inner_w);
        surface.print_within(
            inner_col,
            search_row,
            inner_w,
            &search_trunc,
            TextStyle::new().fg(ACCENT_TEXT).bg(MODAL_BG),
        );

        let entries = self.filtered_picker_entries(&query);
        let list_top = row + 3;
        let footer_row = row + modal_h.saturating_sub(2);
        let list_slots = usize::from(footer_row.saturating_sub(list_top));

        if entries.is_empty() {
            if list_slots > 0 {
                surface.print_within(inner_col, list_top, inner_w, "No matching boards", muted);
            }
        } else if list_slots > 0 {
            let selected = selected_raw.min(entries.len() - 1);
            let scroll = if selected < scroll_raw {
                selected
            } else if selected >= scroll_raw + list_slots {
                selected + 1 - list_slots
            } else {
                scroll_raw
            };
            if let Some(ModalState::FixturePicker(picker)) = &mut self.modal {
                picker.selected = selected;
                picker.scroll = scroll;
            }

            for (i, entry) in entries.iter().enumerate().skip(scroll).take(list_slots) {
                let r = list_top + (i - scroll) as u16;
                let row_rect = cell_rect(col + 1, r, modal_w.saturating_sub(2), 1);
                let style = if i == selected { selected_style } else { bg };
                surface.fill(row_rect, ' ', style);
                let marker = if i == selected { "▸ " } else { "  " };
                let line = if entry.description.is_empty() {
                    format!("{marker}{}", entry.label)
                } else {
                    format!("{marker}{} — {}", entry.label, entry.description)
                };
                let trunc = TextLayer::truncate(&line, inner_w);
                surface.print_within(inner_col, r, inner_w, &trunc, style);
                self.hit_map.push(row_rect, HitTarget::PickerItem(i));
            }
        }

        if !self.has_fixtures_dir && footer_row > list_top + 1 {
            let note_row = footer_row.saturating_sub(1);
            let note = TextLayer::truncate("No fixtures directory found", inner_w);
            surface.print_within(inner_col, note_row, inner_w, &note, muted);
        }

        let footer = TextLayer::truncate("↑/↓ Select · Enter Open · Esc Close", inner_w);
        surface.print_within(inner_col, footer_row, inner_w, &footer, muted);
    }

    fn paint_help_modal(&mut self, surface: &mut impl TextSurface) {
        let grid = self.layout.grid;
        let modal_w = (grid.cols.saturating_sub(4)).clamp(38, 74).min(grid.cols);
        let modal_h = (grid.rows.saturating_sub(2)).clamp(10, 18).min(grid.rows);
        let col = grid.cols.saturating_sub(modal_w) / 2;
        let row = grid.rows.saturating_sub(modal_h) / 2;
        let modal_rect = cell_rect(col, row, modal_w, modal_h);

        let bg = TextStyle::new().fg(PRIMARY_TEXT).bg(MODAL_BG);
        let border = TextStyle::new().fg(MODAL_BORDER).bg(MODAL_BG);
        let heading = TextStyle::new().fg(ACCENT_TEXT).bg(MODAL_BG).bold();
        let muted = TextStyle::new().fg(MUTED_TEXT).bg(MODAL_BG);

        paint_modal_box(surface, modal_rect, " Keyboard & Mouse Help ", bg, border);
        self.hit_map.push(modal_rect, HitTarget::ModalBody);

        let left_col = col + 2;
        let half_w = modal_w.saturating_sub(5) / 2;
        let right_col = left_col + half_w + 1;
        let max_row = row + modal_h.saturating_sub(2);

        let left_lines = [
            ("CANVAS & VIEW", true),
            ("h/j/k/l   Pan board", false),
            ("+/=  -    Zoom in / out", false),
            ("f / 0     Fit board", false),
            ("1-9       Toggle copper layer", false),
            ("O P V K C Overlays", false),
            ("b / z     Sidebar / Zen mode", false),
            ("Drag      Pan (Left/Middle)", false),
            ("Wheel     Zoom at cursor", false),
            ("Dbl-click Fit board", false),
        ];
        let right_lines = [
            ("WORKBENCH & TIMELINE", true),
            ("o         Open Fixture Picker", false),
            ("m / M     Cycle engine mode", false),
            ("r / x     Run / Stop router", false),
            ("← / →     Step ±1 frame", false),
            ("[ / ]     Step ±10 frames", false),
            ("Home/End  First / Live head", false),
            ("Space     Toggle Live/Pinned", false),
            ("? / Esc   Help / Dismiss", false),
            ("q / ^Q    Quit (2x ^C stops)", false),
        ];

        for (i, (text, is_hdr)) in left_lines.iter().enumerate() {
            let r = row + 1 + i as u16;
            if r >= max_row {
                break;
            }
            let style = if *is_hdr { heading } else { bg };
            let trunc = TextLayer::truncate(text, half_w);
            surface.print_within(left_col, r, half_w, &trunc, style);
        }
        for (i, (text, is_hdr)) in right_lines.iter().enumerate() {
            let r = row + 1 + i as u16;
            if r >= max_row {
                break;
            }
            let style = if *is_hdr { heading } else { bg };
            let trunc = TextLayer::truncate(text, half_w);
            surface.print_within(right_col, r, half_w, &trunc, style);
        }

        let footer = TextLayer::truncate(
            "Press ? or Esc (or click outside) to close",
            modal_w.saturating_sub(4),
        );
        surface.print_within(left_col, max_row, modal_w.saturating_sub(4), &footer, muted);
    }

    fn open_fixture_picker(&mut self) {
        let entries = self.picker_entries();
        let selected = self
            .current_source
            .as_ref()
            .and_then(|cur| entries.iter().position(|e| &e.source == cur))
            .unwrap_or(0);
        self.modal = Some(ModalState::FixturePicker(PickerState {
            query: String::new(),
            selected,
            scroll: 0,
        }));
    }

    fn picker_match_count(&self) -> usize {
        match &self.modal {
            Some(ModalState::FixturePicker(p)) => self.filtered_picker_entries(&p.query).len(),
            _ => 0,
        }
    }

    fn selected_picker_source(&self) -> Option<BoardSource> {
        let Some(ModalState::FixturePicker(p)) = &self.modal else {
            return None;
        };
        let entries = self.filtered_picker_entries(&p.query);
        entries
            .get(p.selected.min(entries.len().saturating_sub(1)))
            .map(|e| e.source.clone())
    }

    fn picker_source_at(&self, index: usize) -> Option<BoardSource> {
        let Some(ModalState::FixturePicker(p)) = &self.modal else {
            return None;
        };
        self.filtered_picker_entries(&p.query)
            .get(index)
            .map(|e| e.source.clone())
    }

    fn toggle_sidebar(&mut self) {
        if self.zen_mode {
            self.zen_mode = false;
            self.sidebar_pref = SidebarPref::Open;
        } else if self.layout.sidebar.is_visible() {
            self.sidebar_pref = SidebarPref::Hidden;
        } else {
            self.sidebar_pref = SidebarPref::Open;
        }
        self.recompute_layout();
    }

    fn cycle_mode(&mut self, delta: isize, effects: &mut WorkbenchEffects) {
        let len = EngineMode::ALL.len() as isize;
        let idx = (self.mode.to_index() as isize + delta).rem_euclid(len) as usize;
        let next = EngineMode::from_index(idx).unwrap_or(EngineMode::KiCadReference);
        self.select_mode(next, effects);
    }

    fn select_mode(&mut self, next: EngineMode, effects: &mut WorkbenchEffects) {
        if self.mode == next {
            return;
        }
        if self.status.is_active() {
            effects.stop_run = true;
        }
        self.mode = next;
        self.scrub_mode = ScrubMode::FollowLive;
        if next.is_routed() {
            effects.start_run = true;
        } else {
            self.status = RunStatus::Idle;
            self.current_phase = None;
            self.total_events = 0;
            self.current_event_label = None;
        }
        effects.mark_both();
    }

    fn step_timeline_by(&mut self, delta: isize) {
        if self.total_events == 0 {
            self.scrub_mode = ScrubMode::FollowLive;
            return;
        }
        let cur = self.scrub_mode.effective_frame(self.total_events);
        if delta < 0 {
            let target = cur.saturating_sub(delta.unsigned_abs());
            self.scrub_mode = ScrubMode::Pinned(target);
        } else {
            let target = cur.saturating_add(delta as usize);
            self.scrub_mode.scrub_to(target, self.total_events);
        }
    }

    fn activate_hit_target(
        &mut self,
        target: HitTarget,
        rect: CellRect,
        px: PixelPoint,
        effects: &mut WorkbenchEffects,
    ) {
        match target {
            HitTarget::OpenPicker => {
                self.open_fixture_picker();
                effects.mark_chrome();
            }
            HitTarget::SelectMode(mode) => {
                self.select_mode(mode, effects);
            }
            HitTarget::ToggleRun => {
                if self.status.is_active() {
                    effects.stop_run = true;
                    effects.mark_chrome();
                } else if self.mode.is_routed() {
                    effects.start_run = true;
                    effects.mark_chrome();
                }
            }
            HitTarget::FitBoard => {
                if self.fit_camera() {
                    effects.board_dirty = true;
                }
            }
            HitTarget::OpenHelp => {
                self.modal = Some(ModalState::Help);
                effects.mark_chrome();
            }
            HitTarget::DismissError => {
                self.dismiss_error_banner(effects);
            }
            HitTarget::ToggleLayer(layer_id) => {
                self.visibility.toggle_layer(layer_id);
                effects.mark_both();
            }
            HitTarget::ToggleOverlay(kind) => {
                self.toggle_overlay(kind, effects);
            }
            HitTarget::TimelineStepBack => {
                if self.mode.is_routed() {
                    self.scrub_mode.step_back(self.total_events);
                    effects.mark_both();
                }
            }
            HitTarget::TimelineStepForward => {
                if self.mode.is_routed() {
                    self.scrub_mode.step_forward(self.total_events);
                    effects.mark_both();
                }
            }
            HitTarget::TimelineScrubTrack => {
                if self.mode.is_routed() {
                    self.active_drag = ActiveDrag::Scrub { track_rect: rect };
                    self.scrub_from_pixel_x(rect, px.x, effects);
                }
            }
            HitTarget::TimelineToggleLive => {
                self.toggle_scrub_live(effects);
            }
            HitTarget::PickerItem(_) | HitTarget::ModalBody => {}
        }
    }

    fn scrub_from_pixel_x(
        &mut self,
        track_rect: CellRect,
        px_x: u32,
        effects: &mut WorkbenchEffects,
    ) {
        if self.total_events == 0 {
            return;
        }
        let cw = self.layout.cell_size.width_px.max(1);
        let start_px = (u32::from(track_rect.col) * cw) as f64;
        let width_px = (u32::from(track_rect.cols) * cw).max(1) as f64;
        let frac = ((f64::from(px_x) - start_px) / width_px).clamp(0.0, 1.0);
        let target = (frac * ((self.total_events.saturating_sub(1)) as f64)).round() as usize;
        let prev = self.scrub_mode;
        self.scrub_mode.scrub_to(target, self.total_events);
        if self.scrub_mode != prev {
            effects.mark_both();
        }
    }

    fn update_pointer_shape(&mut self, cell: CellPos, effects: &mut WorkbenchEffects) {
        let next = match self.active_drag {
            ActiveDrag::Pan { .. } => PointerShape::Grabbing,
            ActiveDrag::Scrub { .. } => PointerShape::Pointer,
            ActiveDrag::None => {
                if self.hit_map.is_clickable(cell) {
                    PointerShape::Pointer
                } else {
                    PointerShape::Default
                }
            }
        };
        self.set_pointer_shape(next, effects);
    }

    fn dismiss_error_banner(&mut self, effects: &mut WorkbenchEffects) {
        if self.error_banner.take().is_some() {
            let prev_rect = self.layout.board_rect;
            self.recompute_layout();
            if self.layout.board_rect != prev_rect {
                effects.board_dirty = true;
            }
            effects.mark_chrome();
        }
    }

    fn toggle_scrub_live(&mut self, effects: &mut WorkbenchEffects) {
        if self.mode.is_routed() {
            if self.scrub_mode.is_live() {
                let cur = self.scrub_mode.effective_frame(self.total_events);
                self.scrub_mode = ScrubMode::Pinned(cur);
            } else {
                self.scrub_mode.follow_live();
            }
            effects.mark_both();
        }
    }

    fn toggle_overlay(&mut self, kind: OverlayKind, effects: &mut WorkbenchEffects) {
        match kind {
            OverlayKind::Outline => self.visibility.outline = !self.visibility.outline,
            OverlayKind::Pads => self.visibility.pads = !self.visibility.pads,
            OverlayKind::Vias => self.visibility.vias = !self.visibility.vias,
            OverlayKind::Keepouts => self.visibility.keepouts = !self.visibility.keepouts,
            OverlayKind::Pours => self.visibility.pours = !self.visibility.pours,
        }
        effects.mark_both();
    }

    fn zoom_center(&mut self, bw: f64, bh: f64, factor: f64, effects: &mut WorkbenchEffects) {
        self.camera.zoom_at_local_px(bw * 0.5, bh * 0.5, factor);
        effects.board_dirty = true;
    }

    fn set_pointer_shape(&mut self, next: PointerShape, effects: &mut WorkbenchEffects) {
        if self.pointer_shape != next {
            self.pointer_shape = next;
            effects.pointer_shape = Some(next);
        }
    }
}

fn paint_modal_box(
    surface: &mut impl TextSurface,
    rect: CellRect,
    title: &str,
    bg: TextStyle,
    border: TextStyle,
) {
    surface.fill(rect, ' ', bg);
    if rect.cols < 2 || rect.rows < 2 {
        return;
    }
    let inner_cols = usize::from(rect.cols - 2);
    let top = format!("┌{}┐", "─".repeat(inner_cols));
    let bottom = format!("└{}┘", "─".repeat(inner_cols));
    surface.print_within(rect.col, rect.row, rect.cols, &top, border);
    surface.print_within(
        rect.col,
        rect.row + rect.rows - 1,
        rect.cols,
        &bottom,
        border,
    );
    for r in (rect.row + 1)..(rect.row + rect.rows - 1) {
        surface.print_within(rect.col, r, 1, "│", border);
        surface.print_within(rect.col + rect.cols - 1, r, 1, "│", border);
    }
    let title_trunc = TextLayer::truncate(title, rect.cols.saturating_sub(4));
    surface.print_within(
        rect.col + 2,
        rect.row,
        rect.cols.saturating_sub(4),
        &title_trunc,
        bg.bold(),
    );
}

fn overlay_key_for_event(event: &KeyEvent, mods: Modifiers) -> Option<OverlayKind> {
    if is_shifted_char(event, mods, 'O', 'o') {
        Some(OverlayKind::Outline)
    } else if is_shifted_char(event, mods, 'P', 'p') {
        Some(OverlayKind::Pads)
    } else if is_shifted_char(event, mods, 'V', 'v') {
        Some(OverlayKind::Vias)
    } else if is_shifted_char(event, mods, 'K', 'k') {
        Some(OverlayKind::Keepouts)
    } else if is_shifted_char(event, mods, 'C', 'c') {
        Some(OverlayKind::Pours)
    } else {
        None
    }
}

fn is_shifted_char(event: &KeyEvent, mods: Modifiers, shifted: char, unshifted: char) -> bool {
    if mods.contains(Modifiers::CTRL)
        || mods.contains(Modifiers::ALT)
        || mods.contains(Modifiers::SUPER)
    {
        return false;
    }
    if event.key == Key::Char(shifted) {
        return true;
    }
    if mods == Modifiers::SHIFT && event.key == Key::Char(unshifted) {
        return true;
    }
    event.shifted == Some(shifted)
}

fn printable_filter_char(event: &KeyEvent, mods: Modifiers) -> Option<char> {
    if let Some(text) = &event.text {
        let mut chars = text.chars();
        if let (Some(c), None) = (chars.next(), chars.next())
            && !c.is_control()
        {
            return Some(c);
        }
    }
    if let Key::Char(c) = event.key
        && !c.is_control()
    {
        if mods == Modifiers::SHIFT {
            return event.shifted_char();
        }
        return Some(c);
    }
    None
}

fn format_elapsed(d: Duration) -> String {
    let ms = d.as_millis();
    if ms < 1_000 {
        format!("{ms}ms")
    } else if ms < 60_000 {
        format!("{:.1}s", d.as_secs_f64())
    } else {
        let secs = d.as_secs();
        format!("{}m{:02}s", secs / 60, secs % 60)
    }
}

#[cfg(test)]
mod tests {
    use pcb_core::{Board, Rect};
    use tgk::Buttons;

    use super::*;

    /// In-memory `TextSurface` used by Tier A unit tests to inspect painted chrome without a PTY.
    struct MockTextSurface {
        size: GridSize,
        cells: Vec<char>,
    }

    impl MockTextSurface {
        fn new(cols: u16, rows: u16) -> Self {
            Self {
                size: GridSize::new(cols, rows),
                cells: vec![' '; usize::from(cols) * usize::from(rows)],
            }
        }

        fn row_text(&self, row: u16) -> String {
            let start = usize::from(row) * usize::from(self.size.cols);
            let end = start + usize::from(self.size.cols);
            self.cells[start..end].iter().collect()
        }

        fn full_text(&self) -> String {
            (0..self.size.rows)
                .map(|r| self.row_text(r))
                .collect::<Vec<_>>()
                .join("\n")
        }
    }

    impl TextSurface for MockTextSurface {
        fn clear(&mut self) {
            self.cells.fill(' ');
        }

        fn print_within(
            &mut self,
            col: u16,
            row: u16,
            cols: u16,
            text: &str,
            _style: TextStyle,
        ) -> u16 {
            if row >= self.size.rows || col >= self.size.cols {
                return 0;
            }
            let max_cols = cols.min(self.size.cols - col);
            let mut written = 0u16;
            for ch in text.chars() {
                if written >= max_cols {
                    break;
                }
                let idx =
                    usize::from(row) * usize::from(self.size.cols) + usize::from(col + written);
                self.cells[idx] = ch;
                written += 1;
            }
            written
        }

        fn fill(&mut self, rect: CellRect, ch: char, _style: TextStyle) {
            for r in rect.row..rect.row.saturating_add(rect.rows).min(self.size.rows) {
                for c in rect.col..rect.col.saturating_add(rect.cols).min(self.size.cols) {
                    let idx = usize::from(r) * usize::from(self.size.cols) + usize::from(c);
                    self.cells[idx] = ch;
                }
            }
        }
    }

    fn make_board(name: &str) -> Arc<Board> {
        let b = Board::builder(name, Rect::from_mm(0.0, 0.0, 40.0, 30.0));
        Arc::new(b.build())
    }

    fn make_state(cols: u16, rows: u16) -> WorkbenchState {
        let fixtures = vec![
            FixtureSummary {
                id: "alpha_board".to_string(),
                description: "Alpha test".to_string(),
            },
            FixtureSummary {
                id: "sample_breakout".to_string(),
                description: "Sample breakout".to_string(),
            },
            FixtureSummary {
                id: "kick_drum".to_string(),
                description: "Analog kick".to_string(),
            },
        ];
        let mut state = WorkbenchState::new(
            GridSize::new(cols, rows),
            CellSize::new(10, 20),
            EngineMode::KiCadReference,
            fixtures,
            true,
            None,
        );
        let board = make_board("sample_breakout");
        let _ = state.apply_board_load(BoardSource::Fixture("sample_breakout".into()), Ok(board));
        state
    }

    #[test]
    fn responsive_layout_handles_docked_auto_collapse_drawer_zen_and_40x10_guard() {
        let cell = CellSize::new(10, 20);

        // >= 100 cols: sidebar auto-docks (24 cols), board_rect excludes toolbar, sidebar, timeline.
        let wide = Layout::compute(
            GridSize::new(120, 30),
            cell,
            SidebarPref::Auto,
            false,
            false,
        );
        assert!(!wide.too_small);
        assert_eq!(wide.toolbar, Some(cell_rect(0, 0, 120, 1)));
        assert_eq!(wide.timeline, Some(cell_rect(0, 29, 120, 1)));
        assert_eq!(
            wide.sidebar,
            SidebarDisplay::Docked(cell_rect(0, 1, 24, 28))
        );
        assert_eq!(wide.canvas_cells, cell_rect(24, 1, 96, 28));
        assert_eq!(wide.board_rect, PixelRect::new(240, 20, 960, 560));

        // < 100 cols with Auto: sidebar auto-collapses so board uses full width.
        let narrow = Layout::compute(GridSize::new(90, 24), cell, SidebarPref::Auto, false, false);
        assert_eq!(narrow.sidebar, SidebarDisplay::Hidden);
        assert_eq!(narrow.canvas_cells, cell_rect(0, 1, 90, 22));
        assert_eq!(narrow.board_rect, PixelRect::new(0, 20, 900, 440));

        // Manual Open at 60 cols (>= 48): docks beside canvas (36 cols >= 24).
        let open_dock =
            Layout::compute(GridSize::new(60, 24), cell, SidebarPref::Open, false, false);
        assert!(matches!(open_dock.sidebar, SidebarDisplay::Docked(_)));
        assert_eq!(open_dock.canvas_cells.cols, 36);

        // Manual Open at 44 cols (< 48): opens as opaque overlay drawer, keeping full 44-col canvas.
        let open_drawer =
            Layout::compute(GridSize::new(44, 20), cell, SidebarPref::Open, false, false);
        assert_eq!(
            open_drawer.sidebar,
            SidebarDisplay::Drawer(cell_rect(0, 1, 24, 18))
        );
        assert_eq!(open_drawer.canvas_cells, cell_rect(0, 1, 44, 18));
        // Pixels covered by overlay drawer are not treated as board canvas clicks.
        assert!(!open_drawer.is_on_board_canvas(PixelPoint::new(50, 40)));
        assert!(open_drawer.is_on_board_canvas(PixelPoint::new(300, 40)));

        // Zen mode hides all chrome and gives 100% of surface to board_rect.
        let zen = Layout::compute(GridSize::new(120, 30), cell, SidebarPref::Auto, true, true);
        assert_eq!(zen.toolbar, None);
        assert_eq!(zen.error_banner, None);
        assert_eq!(zen.sidebar, SidebarDisplay::Hidden);
        assert_eq!(zen.timeline, None);
        assert_eq!(zen.board_rect, PixelRect::new(0, 0, 1200, 600));

        // Below 40x10: too_small suspends rendering.
        let tiny_w = Layout::compute(GridSize::new(39, 20), cell, SidebarPref::Auto, false, false);
        assert!(tiny_w.too_small);
        assert_eq!(tiny_w.board_rect, PixelRect::new(0, 0, 0, 0));
        let tiny_h = Layout::compute(GridSize::new(80, 9), cell, SidebarPref::Auto, false, false);
        assert!(tiny_h.too_small);
    }

    #[test]
    fn toolbar_progressively_elides_as_width_narrows_to_40_cols() {
        let mut state = make_state(120, 24);
        state.mode = EngineMode::GridRouter;
        state.status = RunStatus::Running;
        state.current_phase = Some(RoutePhase::SignalRouting);
        state.elapsed = Duration::from_millis(1_500);
        state.total_events = 42;

        // Wide (120 cols): shows [Fit], phase, elapsed, events, and [?].
        let mut wide = MockTextSurface::new(120, 24);
        state.paint_chrome(&mut wide);
        let row_wide = wide.row_text(0);
        assert!(row_wide.contains("[Fit]"), "wide: {row_wide}");
        assert!(row_wide.contains("Signal Routing"), "wide: {row_wide}");
        assert!(row_wide.contains("1.5s"), "wide: {row_wide}");
        assert!(row_wide.contains("42 ev"), "wide: {row_wide}");
        assert!(row_wide.contains("[?]"), "wide: {row_wide}");

        // Medium (64 cols): drops phase before [Fit] so [Fit] is never clipped while phase shows.
        state.handle_resize(GridSize::new(64, 24), CellSize::new(10, 20));
        let mut med = MockTextSurface::new(64, 24);
        state.paint_chrome(&mut med);
        let row_med = med.row_text(0);
        assert!(row_med.contains("[Fit]"), "med (64 cols): {row_med}");
        assert!(
            !row_med.contains("Signal Routing"),
            "med (64 cols): {row_med}"
        );

        // Narrow (42 cols): drops [?], events, elapsed, phase, [Fit], keeps board + mode + Stop + status.
        state.handle_resize(GridSize::new(42, 24), CellSize::new(10, 20));
        let mut narrow = MockTextSurface::new(42, 24);
        state.paint_chrome(&mut narrow);
        let row_narrow = narrow.row_text(0);
        assert!(!row_narrow.contains("[?]"), "narrow: {row_narrow}");
        assert!(!row_narrow.contains("42 ev"), "narrow: {row_narrow}");
        assert!(!row_narrow.contains("[Fit]"), "narrow: {row_narrow}");
        assert!(row_narrow.contains("Running"), "narrow: {row_narrow}");
        assert!(row_narrow.contains("Stop"), "narrow: {row_narrow}");
    }

    #[test]
    fn fixture_picker_pins_local_file_filters_navigates_and_rolls_back_on_error() {
        let mut state = WorkbenchState::new(
            GridSize::new(100, 28),
            CellSize::new(10, 20),
            EngineMode::KiCadReference,
            vec![FixtureSummary {
                id: "kick_drum".into(),
                description: "Analog kick".into(),
            }],
            true,
            Some(PathBuf::from("/tmp/my_board.kicad_pcb")),
        );
        let local_src = BoardSource::LocalFile(PathBuf::from("/tmp/my_board.kicad_pcb"));
        let _ = state.apply_board_load(local_src.clone(), Ok(make_board("my_board")));

        // Open picker via `o`.
        let eff = state.handle_key(&KeyEvent::press(Key::Char('o'), Modifiers::NONE));
        assert!(eff.chrome_dirty);
        assert!(matches!(state.modal, Some(ModalState::FixturePicker(_))));

        // Local file is pinned first.
        let entries = state.picker_entries();
        assert_eq!(entries[0].label, "(local) my_board.kicad_pcb");
        assert_eq!(entries[1].label, "kick_drum");

        // Typing 'q' inside picker filters instead of quitting!
        let q_eff = state.handle_key(&KeyEvent::press(Key::Char('q'), Modifiers::NONE));
        assert!(!q_eff.quit);
        assert!(state.filtered_picker_entries("q").is_empty());

        // Backspace clears 'q', typing "kick" filters to kick_drum, Enter emits load_board.
        let _ = state.handle_key(&KeyEvent::press(Key::Backspace, Modifiers::NONE));
        for ch in "kick".chars() {
            let _ = state.handle_key(&KeyEvent::press(Key::Char(ch), Modifiers::NONE));
        }
        let enter_eff = state.handle_key(&KeyEvent::press(Key::Enter, Modifiers::NONE));
        assert_eq!(
            enter_eff.load_board,
            Some(BoardSource::Fixture("kick_drum".into()))
        );
        assert!(state.modal.is_none());

        // Failed load rolls back to my_board and shows error banner; Esc dismisses banner.
        let fail_eff = state.apply_board_load(
            BoardSource::Fixture("kick_drum".into()),
            Err("corrupt file".into()),
        );
        assert!(fail_eff.chrome_dirty);
        assert_eq!(state.current_source, Some(local_src));
        assert_eq!(state.error_banner.as_deref(), Some("corrupt file"));

        let esc_eff = state.handle_key(&KeyEvent::press(Key::Escape, Modifiers::NONE));
        assert!(esc_eff.chrome_dirty);
        assert_eq!(state.error_banner, None);
    }

    #[test]
    fn help_modal_captures_normal_keys_but_allows_ctrl_q_immediate_quit() {
        let mut state = make_state(100, 28);
        let eff = state.handle_key(&KeyEvent::press(Key::Char('?'), Modifiers::NONE));
        assert!(eff.chrome_dirty);
        assert_eq!(state.modal, Some(ModalState::Help));

        // Normal `q` and `z` are captured while Help is open.
        let q_eff = state.handle_key(&KeyEvent::press(Key::Char('q'), Modifiers::NONE));
        assert!(!q_eff.quit);
        let z_eff = state.handle_key(&KeyEvent::press(Key::Char('z'), Modifiers::NONE));
        assert!(!state.zen_mode);
        assert!(!z_eff.board_dirty);

        // Ctrl+Q quits immediately even with Help open.
        let cq_eff = state.handle_key(&KeyEvent::press(Key::Char('q'), Modifiers::CTRL));
        assert!(cq_eff.quit);

        // Esc dismisses Help.
        let esc_eff = state.handle_key(&KeyEvent::press(Key::Escape, Modifiers::NONE));
        assert!(esc_eff.chrome_dirty);
        assert_eq!(state.modal, None);
    }

    #[test]
    fn keymap_handles_pan_zoom_layers_overlays_zen_sidebar_and_two_stage_ctrl_c() {
        let mut state = make_state(120, 30);
        let initial_cam = state.camera;

        // Pan repeat works (`KeyKind::Repeat`), release ignored.
        let pan = state.handle_key(
            &KeyEvent::press(Key::Char('h'), Modifiers::NONE).with_kind(KeyKind::Repeat),
        );
        assert!(pan.board_dirty);
        assert_ne!(state.camera.pan_x_nm, initial_cam.pan_x_nm);

        let rel = state.handle_key(&KeyEvent::press(Key::Char('q'), Modifiers::NONE).release());
        assert!(!rel.quit);

        // Zoom in (+) and Fit (f).
        let zoom_before = state.camera.zoom_px_per_nm;
        let _ = state.handle_key(&KeyEvent::press(Key::Char('+'), Modifiers::NONE));
        assert!(state.camera.zoom_px_per_nm > zoom_before);
        let _ = state.handle_key(&KeyEvent::press(Key::Char('f'), Modifiers::NONE));
        assert!((state.camera.zoom_px_per_nm - initial_cam.zoom_px_per_nm).abs() < 1e-12);

        // Layer `1` and Overlays O/P/V/K/C.
        let _ = state.handle_key(&KeyEvent::press(Key::Char('1'), Modifiers::NONE));
        assert!(!state.visibility.is_layer_visible(LayerId::TOP));
        for (ch, check) in [
            ('o', "outline"),
            ('p', "pads"),
            ('v', "vias"),
            ('k', "keepouts"),
            ('c', "pours"),
        ] {
            let eff = state.handle_key(&KeyEvent::press(Key::Char(ch), Modifiers::SHIFT));
            assert!(eff.board_dirty, "overlay {check} should dirty board");
        }
        assert!(
            !state.visibility.outline
                && !state.visibility.pads
                && !state.visibility.vias
                && !state.visibility.keepouts
                && !state.visibility.pours
        );

        // Two-stage Ctrl+C: stops when Running; quits when Stopping or Idle.
        state.status = RunStatus::Running;
        let stop_eff = state.handle_key(&KeyEvent::press(Key::Char('c'), Modifiers::CTRL));
        assert!(stop_eff.stop_run);
        assert!(!stop_eff.quit);

        state.status = RunStatus::Stopping;
        let second_ctrl_c = state.handle_key(&KeyEvent::press(Key::Char('c'), Modifiers::CTRL));
        assert!(second_ctrl_c.quit);

        state.status = RunStatus::Idle;
        let quit_eff = state.handle_key(&KeyEvent::press(Key::Char('c'), Modifiers::CTRL));
        assert!(quit_eff.quit);
    }

    #[test]
    fn mouse_pan_drag_double_click_fit_wheel_zoom_and_osc22_pointer_shapes() {
        let mut state = make_state(120, 30);
        let mut surface = MockTextSurface::new(120, 30);
        state.paint_chrome(&mut surface);

        // Hover over toolbar board title -> Pointer shape.
        let hover_btn = state.handle_pointer(&PointerEvent {
            kind: PointerKind::Move,
            position: PixelPoint::new(20, 5),
            buttons: Buttons::NONE,
            modifiers: Modifiers::NONE,
            clicks: 0,
        });
        assert_eq!(hover_btn.pointer_shape, Some(PointerShape::Pointer));

        // Start left-drag inside board_rect (x >= 240, y >= 20) -> Grabbing shape.
        let cam_before = state.camera;
        let press = state.handle_pointer(&PointerEvent {
            kind: PointerKind::Press(MouseButton::Left),
            position: PixelPoint::new(400, 200),
            buttons: Buttons::of(MouseButton::Left),
            modifiers: Modifiers::NONE,
            clicks: 1,
        });
        assert_eq!(press.pointer_shape, Some(PointerShape::Grabbing));

        let drag = state.handle_pointer(&PointerEvent {
            kind: PointerKind::Move,
            position: PixelPoint::new(450, 230),
            buttons: Buttons::of(MouseButton::Left),
            modifiers: Modifiers::NONE,
            clicks: 0,
        });
        assert!(drag.board_dirty);
        assert_ne!(state.camera.pan_x_nm, cam_before.pan_x_nm);

        let release = state.handle_pointer(&PointerEvent {
            kind: PointerKind::Release(MouseButton::Left),
            position: PixelPoint::new(450, 230),
            buttons: Buttons::NONE,
            modifiers: Modifiers::NONE,
            clicks: 1,
        });
        assert_eq!(release.pointer_shape, Some(PointerShape::Default));
        assert_eq!(state.active_drag, ActiveDrag::None);

        // Wheel zoom at cursor preserves world point under cursor.
        let local_x = 160.0;
        let local_y = 180.0;
        let world_before = state.camera.local_px_to_world(local_x, local_y);
        let wheel = state.handle_wheel(&WheelEvent {
            position: PixelPoint::new(
                state.layout.board_rect.x + local_x as u32,
                state.layout.board_rect.y + local_y as u32,
            ),
            delta_x: 0,
            delta_y: -20,
            modifiers: Modifiers::NONE,
        });
        assert!(wheel.board_dirty);
        let world_after = state.camera.local_px_to_world(local_x, local_y);
        assert!((world_before.0 - world_after.0).abs() < 1e-2);
        assert!((world_before.1 - world_after.1).abs() < 1e-2);

        // Double-click canvas refits board.
        let dbl = state.handle_pointer(&PointerEvent {
            kind: PointerKind::Press(MouseButton::Left),
            position: PixelPoint::new(400, 200),
            buttons: Buttons::of(MouseButton::Left),
            modifiers: Modifiers::NONE,
            clicks: 2,
        });
        assert!(dbl.board_dirty);
        assert!((state.camera.zoom_px_per_nm - cam_before.zoom_px_per_nm).abs() < 1e-12);
    }

    #[test]
    fn too_small_guard_paints_centered_notice_and_recovers_on_resize() {
        let mut state = make_state(35, 9);
        let mut surface = MockTextSurface::new(35, 9);
        state.paint_chrome(&mut surface);
        assert!(state.layout.too_small);
        assert!(
            surface
                .full_text()
                .contains("Terminal too small (min 40×10)")
        );

        let eff = state.handle_resize(GridSize::new(100, 24), CellSize::new(10, 20));
        assert!(eff.board_dirty && eff.chrome_dirty);
        assert!(!state.layout.too_small);
        assert!(state.layout.board_rect.width > 0 && state.layout.board_rect.height > 0);
    }

    #[test]
    fn modal_outside_click_dismisses_and_picker_item_click_loads_board() {
        let mut state = make_state(100, 28);
        let _ = state.handle_key(&KeyEvent::press(Key::Char('o'), Modifiers::NONE));
        let mut surface = MockTextSurface::new(100, 28);
        state.paint_chrome(&mut surface);
        assert!(matches!(state.modal, Some(ModalState::FixturePicker(_))));

        // Clicking inside modal border/header (ModalBody) keeps modal open.
        let body_click = state.handle_pointer(&PointerEvent {
            kind: PointerKind::Press(MouseButton::Left),
            position: PixelPoint::new(500, 100), // col 50, row 5 -> inside modal header/search
            buttons: Buttons::of(MouseButton::Left),
            modifiers: Modifiers::NONE,
            clicks: 1,
        });
        assert!(matches!(state.modal, Some(ModalState::FixturePicker(_))));
        assert_eq!(body_click.load_board, None);

        // Clicking outside modal (top-left corner 0,0) dismisses it.
        let outside = state.handle_pointer(&PointerEvent {
            kind: PointerKind::Press(MouseButton::Left),
            position: PixelPoint::new(5, 5),
            buttons: Buttons::of(MouseButton::Left),
            modifiers: Modifiers::NONE,
            clicks: 1,
        });
        assert!(outside.chrome_dirty);
        assert_eq!(state.modal, None);

        // Re-open picker and click the first PickerItem row.
        let _ = state.handle_key(&KeyEvent::press(Key::Char('o'), Modifiers::NONE));
        state.paint_chrome(&mut surface);
        let item_rect = state
            .hit_map
            .entries
            .iter()
            .find_map(|(r, t)| (*t == HitTarget::PickerItem(0)).then_some(*r))
            .expect("picker item 0 hit target");
        let item_click = state.handle_pointer(&PointerEvent {
            kind: PointerKind::Press(MouseButton::Left),
            position: PixelPoint::new(
                u32::from(item_rect.col + 2) * 10,
                u32::from(item_rect.row) * 20 + 5,
            ),
            buttons: Buttons::of(MouseButton::Left),
            modifiers: Modifiers::NONE,
            clicks: 1,
        });
        assert_eq!(state.modal, None);
        assert_eq!(
            item_click.load_board,
            Some(BoardSource::Fixture("alpha_board".into()))
        );
    }

    #[test]
    fn timeline_controls_and_scrubber_drag_capture_work_in_routed_mode() {
        let mut state = make_state(120, 30);
        // Switch to GridRouter via `m`.
        let mode_eff = state.handle_key(&KeyEvent::press(Key::Char('m'), Modifiers::NONE));
        assert_eq!(state.mode, EngineMode::GridRouter);
        assert!(mode_eff.start_run);

        state.total_events = 100;
        let mut surface = MockTextSurface::new(120, 30);
        state.paint_chrome(&mut surface);

        // Step back by 10 via `[`, Home to 0, End to FollowLive, Space toggles Pinned/Live.
        let _ = state.handle_key(&KeyEvent::press(Key::Char('['), Modifiers::NONE));
        assert_eq!(state.scrub_mode, ScrubMode::Pinned(89));
        let _ = state.handle_key(&KeyEvent::press(Key::Home, Modifiers::NONE));
        assert_eq!(state.scrub_mode, ScrubMode::Pinned(0));
        let _ = state.handle_key(&KeyEvent::press(Key::End, Modifiers::NONE));
        assert_eq!(state.scrub_mode, ScrubMode::FollowLive);
        let _ = state.handle_key(&KeyEvent::press(Key::Char(' '), Modifiers::NONE));
        assert_eq!(state.scrub_mode, ScrubMode::Pinned(99));

        // Scrubber track drag capture sets ActiveDrag::Scrub and updates scrub index.
        let track_rect = state
            .hit_map
            .entries
            .iter()
            .find_map(|(r, t)| (*t == HitTarget::TimelineScrubTrack).then_some(*r))
            .expect("timeline scrub track");
        let mid_x = u32::from(track_rect.col + track_rect.cols / 2) * 10;
        let row_y = u32::from(track_rect.row) * 20 + 5;
        let press = state.handle_pointer(&PointerEvent {
            kind: PointerKind::Press(MouseButton::Left),
            position: PixelPoint::new(mid_x, row_y),
            buttons: Buttons::of(MouseButton::Left),
            modifiers: Modifiers::NONE,
            clicks: 1,
        });
        assert!(press.board_dirty);
        assert!(matches!(state.active_drag, ActiveDrag::Scrub { .. }));
        assert!(matches!(state.scrub_mode, ScrubMode::Pinned(idx) if (40..=60).contains(&idx)));

        let _ = state.handle_pointer(&PointerEvent {
            kind: PointerKind::Release(MouseButton::Left),
            position: PixelPoint::new(mid_x, row_y),
            buttons: Buttons::NONE,
            modifiers: Modifiers::NONE,
            clicks: 1,
        });
        assert_eq!(state.active_drag, ActiveDrag::None);
    }

    #[test]
    fn sidebar_toggle_switches_docked_hidden_drawer_and_exits_zen() {
        let mut state = make_state(120, 30);
        assert!(matches!(state.layout.sidebar, SidebarDisplay::Docked(_)));

        // `b` hides sidebar.
        let _ = state.handle_key(&KeyEvent::press(Key::Char('b'), Modifiers::NONE));
        assert_eq!(state.layout.sidebar, SidebarDisplay::Hidden);

        // `z` enters zen, then `b` exits zen and opens sidebar.
        let _ = state.handle_key(&KeyEvent::press(Key::Char('z'), Modifiers::NONE));
        assert!(state.zen_mode);
        let _ = state.handle_key(&KeyEvent::press(Key::Char('b'), Modifiers::NONE));
        assert!(!state.zen_mode);
        assert!(matches!(state.layout.sidebar, SidebarDisplay::Docked(_)));

        // Narrowing to 44 cols switches open sidebar to overlay Drawer.
        state.handle_resize(GridSize::new(44, 20), CellSize::new(10, 20));
        assert!(matches!(state.layout.sidebar, SidebarDisplay::Drawer(_)));
    }
}
