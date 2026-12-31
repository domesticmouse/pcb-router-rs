//! Thin `tgk` application adapter wiring [`Cli`], [`WorkbenchState`], and [`BoardRenderer`]
//! into a pull-loop interactive terminal PCB viewer.

use std::io::IsTerminal as _;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::Arc;

use pcb_core::{Board, RoutePhase, RoutingSolution};
use pcb_trace::{FrameSnapshot, TimelineStore};
use pcb_workbench::platform::{list_fixtures_in, load_fixture_in, load_kicad_file};
use pcb_workbench::state::EngineMode;
use tgk::{
    App, ColorCorrection, DisplayMode, Event, InputEvent, Options, Preference, Shortcuts, Step,
    SurfaceId, SurfaceOptions,
};

use crate::cli::{BoardTarget, Cli, format_fixture_list, resolve_board_target};
use crate::diagnostics::{
    EXIT_OK, EXIT_RUNTIME, EXIT_UNSUPPORTED_TERMINAL, TerminalCheckReport, TerminalDiagnostic,
    exit_code,
};
use crate::renderer::BoardRenderer;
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

    // Commit initial board and push geometry into BoardRenderer.
    let _ =
        workbench.apply_board_load(initial_loaded.source, Ok(Arc::clone(&initial_loaded.board)));
    renderer.set_static_board(Some(initial_loaded.board));
    renderer.set_frame(Some(initial_loaded.reference_frame));
    renderer.set_visibility(workbench.visibility.clone());
    renderer.set_camera(workbench.camera);
    emit_load_warnings(&mut app, &initial_loaded.warnings);

    let mut session = SessionLoop {
        surface,
        workbench,
        renderer,
        fixtures_dir,
        board_dirty: true,
        chrome_dirty: true,
    };
    let run_result = session.run(&mut app);

    let _ = app.close();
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

struct SessionLoop {
    surface: SurfaceId,
    workbench: WorkbenchState,
    renderer: BoardRenderer,
    fixtures_dir: PathBuf,
    board_dirty: bool,
    chrome_dirty: bool,
}

impl SessionLoop {
    fn run(&mut self, app: &mut App) -> Result<(), tgk::AppError> {
        if self.workbench.layout.too_small {
            self.workbench.paint_chrome(app.text());
            self.chrome_dirty = false;
        } else {
            app.request_redraw(self.surface)?;
        }

        loop {
            match app.next(None)? {
                Step::Exit(_) => break,
                Step::Timeout => {}
                Step::Event(Event::Redraw(id)) if id == self.surface => {
                    if self.workbench.layout.too_small {
                        if self.chrome_dirty {
                            self.workbench.paint_chrome(app.text());
                            self.chrome_dirty = false;
                        }
                        continue;
                    }

                    if let Some(surface_size) = app.surface_size(self.surface) {
                        self.renderer
                            .set_visibility(self.workbench.visibility.clone());
                        self.renderer.set_camera(self.workbench.camera);
                        if self.chrome_dirty || self.board_dirty {
                            self.workbench.paint_chrome(app.text());
                            self.chrome_dirty = false;
                        }
                        if let Ok(frame) = self
                            .renderer
                            .render(surface_size, self.workbench.layout.board_rect)
                        {
                            app.present(self.surface, frame)?;
                            self.board_dirty = false;
                        }
                    }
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
                    let load_eff = self
                        .workbench
                        .apply_board_load(loaded.source, Ok(Arc::clone(&loaded.board)));
                    self.renderer.set_static_board(Some(loaded.board));
                    self.renderer.set_frame(Some(loaded.reference_frame));
                    emit_load_warnings(app, &loaded.warnings);
                    effects.board_dirty |= load_eff.board_dirty;
                    effects.chrome_dirty |= load_eff.chrome_dirty;
                }
                Err(err) => {
                    let load_eff = self.workbench.apply_board_load(candidate, Err(err));
                    effects.board_dirty |= load_eff.board_dirty;
                    effects.chrome_dirty |= load_eff.chrome_dirty;
                }
            }
        }

        if effects.board_dirty {
            self.board_dirty = true;
        }
        if effects.chrome_dirty {
            self.chrome_dirty = true;
        }

        if self.workbench.layout.too_small {
            if self.chrome_dirty {
                self.workbench.paint_chrome(app.text());
                self.chrome_dirty = false;
            }
            return Ok(());
        }

        if self.board_dirty {
            app.request_redraw(self.surface)?;
        } else if self.chrome_dirty {
            // Chrome-only update: mutate TextLayer standalone with zero vello_cpu work.
            self.workbench.paint_chrome(app.text());
            self.chrome_dirty = false;
        }

        Ok(())
    }
}
