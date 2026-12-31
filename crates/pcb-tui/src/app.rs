//! Thin `tgk` application adapter wiring [`Cli`], [`WorkbenchState`], [`RoutingSession`],
//! [`RunController`], and [`BoardRenderer`] into a pull-loop interactive terminal PCB viewer.

use std::io::IsTerminal as _;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::Arc;
use std::time::{Duration, Instant};

use pcb_core::{Board, RoutePhase, RoutingSolution};
use pcb_trace::{FrameSnapshot, TimelineStore};
use pcb_workbench::platform::{
    RunController, SHUTDOWN_WAIT_LIMIT, list_fixtures_in, load_fixture_in, load_kicad_file,
};
use pcb_workbench::state::EngineMode;
use tgk::{
    App, ColorCorrection, DisplayMode, Event, InputEvent, Options, Preference, Shortcuts, Step,
    SurfaceId, SurfaceOptions, Transport,
};

use crate::cli::{BoardTarget, Cli, format_fixture_list, resolve_board_target};
use crate::diagnostics::{
    EXIT_OK, EXIT_RUNTIME, EXIT_UNSUPPORTED_TERMINAL, TerminalCheckReport, TerminalDiagnostic,
    exit_code,
};
use crate::renderer::BoardRenderer;
use crate::session::{RoutingSession, SnapshotKey};
use crate::workbench::{BoardSource, WorkbenchEffects, WorkbenchState};

/// Build the default `tgk::Options` for `pcb-tui` (`max_fps = 60`, `Preference::Sharpness`,
/// `ColorCorrection::Auto`, and `Ctrl+C` routed to the workbench's two-stage handler).
#[must_use]
pub fn default_app_options() -> Options {
    // Route Ctrl+C into our event loop for two-stage stop-then-quit while keeping
    // Ctrl+Q immediate quit, F12 HUD, and Ctrl+Z suspend intact.
    let shortcuts = Shortcuts {
        copy: None,
        ..Shortcuts::default()
    };
    Options::default()
        .max_fps(60.0)
        .prefer(Preference::Sharpness)
        .color_correction(ColorCorrection::Auto)
        .shortcuts(shortcuts)
}

/// Execute the `pcb-tui` CLI end-to-end with default `tgk::Options`.
pub fn run_cli(cli: &Cli) -> ExitCode {
    run_cli_with_options(cli, default_app_options())
}

/// Execute the `pcb-tui` CLI with explicit `tgk::Options` (used by Tier C PTY tests).
pub fn run_cli_with_options(cli: &Cli, options: Options) -> ExitCode {
    if cli.list_fixtures {
        return run_list_fixtures(cli);
    }

    if cli.check_terminal {
        return run_check_terminal();
    }

    run_interactive(cli, options)
}

fn run_list_fixtures(cli: &Cli) -> ExitCode {
    let dir = cli.effective_fixtures_dir();
    match list_fixtures_in(&dir) {
        Ok(fixtures) => {
            print!("{}", format_fixture_list(&fixtures));
            exit_code(EXIT_OK)
        }
        Err(err) => {
            eprintln!("Error: could not list fixtures in {}: {err}", dir.display());
            exit_code(EXIT_RUNTIME)
        }
    }
}

fn run_check_terminal() -> ExitCode {
    match App::open(Options::default()) {
        Ok(app) => {
            let report = TerminalCheckReport::from_capabilities(
                app.capabilities(),
                Some(app.transport()),
                app.cell_size(),
            );
            let _ = app.close();
            print!("{}", report.format_plain());
            exit_code(report.exit_code())
        }
        Err(err) => {
            if matches!(
                TerminalDiagnostic::from_app_error(&err, None, None),
                Some(TerminalDiagnostic::NotATerminal)
            ) {
                let report = TerminalCheckReport::from_not_a_terminal();
                print!("{}", report.format_plain());
                exit_code(report.exit_code())
            } else {
                eprintln!("Error: failed to probe terminal: {err}");
                exit_code(EXIT_RUNTIME)
            }
        }
    }
}

struct LoadedPayload {
    source: BoardSource,
    board: Arc<Board>,
    reference_frame: Arc<FrameSnapshot>,
    warnings: Vec<String>,
}

fn load_board_source(source: &BoardSource, fixtures_dir: &Path) -> Result<LoadedPayload, String> {
    match source {
        BoardSource::LocalFile(path) => {
            let loaded = load_kicad_file(path)?;
            let frame = snapshot_from_solution(&loaded.board, &loaded.reference);
            Ok(LoadedPayload {
                source: source.clone(),
                board: Arc::new(loaded.board),
                reference_frame: frame,
                warnings: loaded.warnings,
            })
        }
        BoardSource::Fixture(id) => {
            let (board, reference) = load_fixture_in(fixtures_dir, id)?;
            let frame = snapshot_from_solution(&board, &reference);
            Ok(LoadedPayload {
                source: source.clone(),
                board: Arc::new(board),
                reference_frame: frame,
                warnings: Vec::new(),
            })
        }
    }
}

fn snapshot_from_solution(board: &Board, sol: &RoutingSolution) -> Arc<FrameSnapshot> {
    let store = TimelineStore::from_static_solution(board, sol, RoutePhase::SignalRouting);
    Arc::new(store.frame_at(0))
}

fn run_interactive(cli: &Cli, options: Options) -> ExitCode {
    // 1. Resolve and load target board before entering raw TTY mode.
    let target = match resolve_board_target(cli) {
        Ok(target) => target,
        Err(err) => {
            eprintln!("Error: {err}");
            return exit_code(EXIT_RUNTIME);
        }
    };

    let fixtures_dir = cli.effective_fixtures_dir();
    let (initial_source, pinned_local) = match &target {
        BoardTarget::LocalFile(path) => (BoardSource::LocalFile(path.clone()), Some(path.clone())),
        BoardTarget::Fixture { id, .. } => (BoardSource::Fixture(id.clone()), None),
    };

    let initial_loaded = match load_board_source(&initial_source, &fixtures_dir) {
        Ok(loaded) => loaded,
        Err(err) => {
            match &initial_source {
                BoardSource::LocalFile(path) => {
                    eprintln!("Error: failed to load `{}`: {err}", path.display());
                }
                BoardSource::Fixture(id) => {
                    eprintln!("Error: failed to load fixture `{id}`: {err}");
                }
            }
            return exit_code(EXIT_RUNTIME);
        }
    };

    // Best-effort fixture list for the Fixture Picker modal (allowed to be absent for local files).
    let (fixtures, has_fixtures_dir) = match list_fixtures_in(&fixtures_dir) {
        Ok(list) => (list, true),
        Err(_) => (Vec::new(), false),
    };

    // 2. Reject non-TTY stdout before touching terminal state.
    if !std::io::stdout().is_terminal() {
        eprintln!("{}", TerminalDiagnostic::NotATerminal.format_remediation());
        return exit_code(EXIT_UNSUPPORTED_TERMINAL);
    }

    // 3. Probe Kitty TGP capabilities cleanly off alt-screen.
    let mut app = match App::open(options) {
        Ok(app) => app,
        Err(err) => {
            if let Some(diag) = TerminalDiagnostic::from_app_error(&err, None, None) {
                eprintln!("{}", diag.format_remediation());
                return exit_code(diag.exit_code());
            }
            eprintln!("Error: failed to open terminal: {err}");
            return exit_code(EXIT_RUNTIME);
        }
    };

    // 4. Mount interactive fullscreen surface (chrome_rows: 0, renderer: None).
    let surface = match app.add_surface(
        DisplayMode::Fullscreen { chrome_rows: 0 },
        SurfaceOptions::default().interactive(true),
        None,
    ) {
        Ok(id) => id,
        Err(err) => {
            let grid = app.grid();
            let diag = TerminalDiagnostic::from_app_error(
                &err,
                Some(app.capabilities()),
                Some((grid.cols, grid.rows)),
            );
            let _ = app.close();
            if let Some(diag) = diag {
                eprintln!("{}", diag.format_remediation());
                return exit_code(diag.exit_code());
            }
            eprintln!("Error: failed to create terminal graphics surface: {err}");
            return exit_code(EXIT_RUNTIME);
        }
    };

    let cell_size = match app.cell_size() {
        Some(c) => c,
        None => {
            let _ = app.close();
            eprintln!("{}", TerminalDiagnostic::NoCellSize.format_remediation());
            return exit_code(EXIT_UNSUPPORTED_TERMINAL);
        }
    };

    let initial_mode = EngineMode::from(cli.mode);
    let mut workbench = WorkbenchState::new(
        app.grid(),
        cell_size,
        initial_mode,
        fixtures,
        has_fixtures_dir,
        pinned_local,
    );
    let mut renderer = BoardRenderer::new();
    let controller = RunController::new();
    let mut routing_session = RoutingSession::new();
    routing_session.set_reference_frame(Some(Arc::clone(&initial_loaded.reference_frame)));

    // Commit initial board and push static geometry into BoardRenderer.
    let init_effects =
        workbench.apply_board_load(initial_loaded.source, Ok(Arc::clone(&initial_loaded.board)));
    renderer.set_static_board(Some(initial_loaded.board));
    renderer.set_visibility(workbench.visibility.clone());
    renderer.set_camera(workbench.camera);
    emit_load_warnings(&mut app, &initial_loaded.warnings);

    let mut session_loop = SessionLoop {
        surface,
        workbench,
        renderer,
        controller: &controller,
        session: routing_session,
        fixtures_dir,
        pushed_frame: None,
    };
    if init_effects.start_run {
        session_loop.start_routed_run();
    }
    let run_result = session_loop.run(&mut app);

    // Clean shutdown ordering: non-blocking cancel -> immediate alt-screen/Termios restore ->
    // bounded 200 ms worker join.
    controller.cancel_active();
    let _ = app.close();
    let _ = controller.shutdown(SHUTDOWN_WAIT_LIMIT);

    match run_result {
        Ok(()) => exit_code(EXIT_OK),
        Err(err) => {
            eprintln!("Error: terminal session failed: {err}");
            exit_code(EXIT_RUNTIME)
        }
    }
}

fn emit_load_warnings(app: &mut App, warnings: &[String]) {
    if !warnings.is_empty() {
        let joined = warnings.join("; ");
        app.notice(&format!("Warning: {joined}"));
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum PushedFrame {
    Reference,
    Empty,
    Routed(SnapshotKey),
}

struct SessionLoop<'a> {
    surface: SurfaceId,
    workbench: WorkbenchState,
    renderer: BoardRenderer,
    controller: &'a RunController,
    session: RoutingSession,
    fixtures_dir: PathBuf,
    pushed_frame: Option<PushedFrame>,
}

impl SessionLoop<'_> {
    fn run(&mut self, app: &mut App) -> Result<(), tgk::AppError> {
        let is_inline = matches!(app.transport(), Transport::Inline);
        self.flush_dirty(app)?;

        loop {
            let deadline = self.session.next_deadline(
                Instant::now(),
                &self.workbench.status,
                self.workbench.scrub_mode,
                is_inline,
            );
            match app.next(deadline)? {
                Step::Exit(_) => break,
                Step::Timeout => {
                    self.poll_and_flush(app)?;
                }
                Step::Event(Event::Redraw(id)) if id == self.surface => {
                    self.handle_redraw(app)?;
                }
                Step::Event(Event::Resized(grid)) => {
                    let cell = app.cell_size().unwrap_or(self.workbench.layout.cell_size);
                    let effects = self.workbench.handle_resize(grid, cell);
                    self.apply_effects(app, effects)?;
                }
                Step::Event(Event::Input(id, input)) if id == self.surface => {
                    let effects = match input {
                        InputEvent::Key(key) => self.workbench.handle_key(&key),
                        InputEvent::Pointer(ptr) => self.workbench.handle_pointer(&ptr),
                        InputEvent::Wheel(wheel) => self.workbench.handle_wheel(&wheel),
                        _ => WorkbenchEffects::default(),
                    };
                    if effects.quit {
                        break;
                    }
                    self.apply_effects(app, effects)?;
                }
                Step::Event(Event::Key(key)) => {
                    let effects = self.workbench.handle_key(&key);
                    if effects.quit {
                        break;
                    }
                    self.apply_effects(app, effects)?;
                }
                Step::Event(_) | _ => {}
            }
        }

        Ok(())
    }

    fn poll_and_flush(&mut self, app: &mut App) -> Result<(), tgk::AppError> {
        let outcome = self.session.poll(&mut self.workbench, Instant::now());
        if outcome.board_dirty {
            let resolved = self.session.resolve_frame(self.workbench.scrub_mode);
            let meta_eff = self
                .workbench
                .update_timeline_meta(self.workbench.total_events, resolved.meta);
            if meta_eff.chrome_dirty {
                self.session.mark_chrome_dirty();
            }
        }
        self.flush_dirty(app)
    }

    fn handle_redraw(&mut self, app: &mut App) -> Result<(), tgk::AppError> {
        if self.workbench.layout.too_small {
            if self.session.chrome_dirty() {
                self.workbench.paint_chrome(app.text());
                self.session.clear_chrome_dirty();
            }
            return Ok(());
        }

        let Some(surface_size) = app.surface_size(self.surface) else {
            return Ok(());
        };

        self.sync_renderer_frame();
        self.renderer
            .set_visibility(self.workbench.visibility.clone());
        self.renderer.set_camera(self.workbench.camera);

        if self.session.chrome_dirty() || self.session.board_dirty() {
            self.workbench.paint_chrome(app.text());
            self.session.clear_chrome_dirty();
        }

        if let Ok(frame) = self
            .renderer
            .render(surface_size, self.workbench.layout.board_rect)
        {
            app.present(self.surface, frame)?;
            self.session.clear_board_dirty();
        }

        Ok(())
    }

    fn sync_renderer_frame(&mut self) {
        if !self.workbench.mode.is_routed() {
            if self.pushed_frame != Some(PushedFrame::Reference) {
                self.renderer.set_frame(self.session.reference_frame());
                self.pushed_frame = Some(PushedFrame::Reference);
            }
            return;
        }

        let resolved = self.session.resolve_frame(self.workbench.scrub_mode);
        let meta_eff = self
            .workbench
            .update_timeline_meta(self.workbench.total_events, resolved.meta);
        if meta_eff.chrome_dirty {
            self.session.mark_chrome_dirty();
        }

        let next_key = match resolved.key {
            Some(key) => PushedFrame::Routed(key),
            None => PushedFrame::Empty,
        };
        if self.pushed_frame != Some(next_key) {
            self.renderer.set_frame(resolved.snapshot);
            self.pushed_frame = Some(next_key);
        }
    }

    fn start_routed_run(&mut self) {
        if !self.workbench.mode.is_routed() {
            return;
        }
        let Some(board) = self.workbench.board.as_ref().map(Arc::clone) else {
            return;
        };
        let Some(handle) = self.controller.start_run(board, self.workbench.mode) else {
            return;
        };
        self.session
            .attach_run(handle, &mut self.workbench, Instant::now());
        self.pushed_frame = None;
    }

    fn stop_active_run(&mut self) {
        self.controller.cancel_active();
        if let Some(handle) = self.session.active_run() {
            handle.cancel();
            self.workbench.status = handle.status();
        }
        self.session.mark_chrome_dirty();
    }

    fn apply_effects(
        &mut self,
        app: &mut App,
        mut effects: WorkbenchEffects,
    ) -> Result<(), tgk::AppError> {
        if let Some(shape) = effects.pointer_shape {
            app.set_pointer_shape(self.surface, shape)?;
        }

        if let Some(candidate) = effects.load_board.take() {
            match load_board_source(&candidate, &self.fixtures_dir) {
                Ok(loaded) => {
                    self.controller.cancel_active();
                    self.session.clear_run();
                    self.session
                        .set_reference_frame(Some(Arc::clone(&loaded.reference_frame)));
                    self.pushed_frame = None;

                    let load_eff = self
                        .workbench
                        .apply_board_load(loaded.source, Ok(Arc::clone(&loaded.board)));
                    self.renderer.set_static_board(Some(loaded.board));
                    emit_load_warnings(app, &loaded.warnings);

                    effects.board_dirty |= load_eff.board_dirty;
                    effects.chrome_dirty |= load_eff.chrome_dirty;
                    effects.start_run |= load_eff.start_run;
                }
                Err(err) => {
                    let load_eff = self.workbench.apply_board_load(candidate, Err(err));
                    effects.board_dirty |= load_eff.board_dirty;
                    effects.chrome_dirty |= load_eff.chrome_dirty;
                }
            }
        } else if effects.stop_run {
            self.stop_active_run();
        }

        if !self.workbench.mode.is_routed() && self.session.active_run().is_some() {
            self.controller.cancel_active();
            self.session.clear_run();
            self.workbench.elapsed = Duration::ZERO;
            self.pushed_frame = None;
            effects.board_dirty = true;
            effects.chrome_dirty = true;
        }

        if effects.start_run {
            self.start_routed_run();
        }

        if effects.board_dirty {
            self.session.mark_board_dirty();
        }
        if effects.chrome_dirty {
            self.session.mark_chrome_dirty();
        }

        self.flush_dirty(app)
    }

    fn flush_dirty(&mut self, app: &mut App) -> Result<(), tgk::AppError> {
        if self.workbench.layout.too_small {
            if self.session.chrome_dirty() {
                self.workbench.paint_chrome(app.text());
                self.session.clear_chrome_dirty();
            }
            return Ok(());
        }

        if self.session.board_dirty() {
            app.request_redraw(self.surface)?;
        } else if self.session.chrome_dirty() {
            // Chrome-only update: mutate TextLayer standalone with zero vello_cpu work
            // and zero TGP upload.
            self.workbench.paint_chrome(app.text());
            self.session.clear_chrome_dirty();
        }

        Ok(())
    }
}
