//! `pcb-tui` binary entry point.

use std::process::ExitCode;

use clap::Parser as _;
use pcb_tui::app::run_cli;
use pcb_tui::cli::Cli;

fn main() -> ExitCode {
    let cli = Cli::parse();
    run_cli(&cli)
}
