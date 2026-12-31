//! `pcb-tui` binary entry point.

use std::io::IsTerminal as _;
use std::process::ExitCode;

use clap::Parser as _;
use pcb_tui::cli::{BoardTarget, Cli, format_fixture_list, resolve_board_target};
use pcb_tui::diagnostics::{
    EXIT_OK, EXIT_RUNTIME, EXIT_UNSUPPORTED_TERMINAL, TerminalCheckReport, TerminalDiagnostic,
    exit_code,
};
use pcb_workbench::platform::{list_fixtures_in, load_fixture_in, load_kicad_file};
use tgk::{App, Options};

fn main() -> ExitCode {
    let cli = Cli::parse();

    if cli.list_fixtures {
        return run_list_fixtures(&cli);
    }

    if cli.check_terminal {
        return run_check_terminal();
    }

    run_startup(&cli)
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

fn run_startup(cli: &Cli) -> ExitCode {
    // 1. Resolve and load target board before entering raw TTY mode.
    let target = match resolve_board_target(cli) {
        Ok(target) => target,
        Err(err) => {
            eprintln!("Error: {err}");
            return exit_code(EXIT_RUNTIME);
        }
    };

    let board_name = match &target {
        BoardTarget::LocalFile(path) => match load_kicad_file(path) {
            Ok(loaded) => loaded.board.name,
            Err(err) => {
                eprintln!("Error: failed to load `{}`: {err}", path.display());
                return exit_code(EXIT_RUNTIME);
            }
        },
        BoardTarget::Fixture { fixtures_dir, id } => match load_fixture_in(fixtures_dir, id) {
            Ok((board, _)) => board.name,
            Err(err) => {
                eprintln!("Error: failed to load fixture `{id}`: {err}");
                return exit_code(EXIT_RUNTIME);
            }
        },
    };

    // 2. Reject non-TTY stdout before touching terminal state.
    if !std::io::stdout().is_terminal() {
        eprintln!("{}", TerminalDiagnostic::NotATerminal.format_remediation());
        return exit_code(EXIT_UNSUPPORTED_TERMINAL);
    }

    // 3. Probe Kitty TGP capabilities cleanly off alt-screen.
    let app = match App::open(Options::default()) {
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

    let report = TerminalCheckReport::from_capabilities(
        app.capabilities(),
        Some(app.transport()),
        app.cell_size(),
    );
    let _ = app.close();

    if let Some(diag) = report.diagnostic {
        eprintln!("{}", diag.format_remediation());
        return exit_code(diag.exit_code());
    }

    eprintln!(
        "Loaded `{board_name}` (terminal ready: {}); interactive viewer UI lands in #367.",
        report.terminal
    );
    exit_code(EXIT_OK)
}
