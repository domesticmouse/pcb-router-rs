//! Tier C headless PTY integration tests for live routing, timeline scrubbing, two-stage `Ctrl+C`,
//! `tmux` passthrough + modal placeholder restoration, SSH `Inline` auto-selection, and `SIGTERM`
//! clean shutdown.
//!
//! Each `#[test]` invokes `tgk_term::harness::Harness` at most once (libtest re-exec constraint).

mod common;
#[path = "common/protocol.rs"]
mod protocol;

use std::process::Command;

use common::{TIMEOUT, assert_termios_restored};
use pcb_tui::app::{default_app_options, run_cli_with_options};
use pcb_tui::cli::Cli;
use protocol::assert_no_protocol_violations;
use tgk::Transport;
use tgk_term::harness::{Harness, Profile};

/// UTF-8 encoding of Kitty Unicode graphics placeholder `U+10EEEE`.
const UNICODE_PLACEHOLDER_UTF8: &[u8] = "\u{10EEEE}".as_bytes();

#[test]
fn live_grid_routing_scrub_and_two_stage_ctrl_c() {
    let mut profile = Profile::ghostty();
    if let Some(gfx) = &mut profile.graphics {
        gfx.transports = tgk_term::harness::Transports::REMOTE;
    }
    let cell = profile.cell_size.expect("ghostty profile has cell size");

    let session = Harness::new(profile)
        .size(120, 30)
        .run(|| {
            let cli = Cli::try_parse_args(["pcb-tui", "-m", "grid"]).expect("CLI parses");
            let opts = default_app_options().transport(Some(Transport::Inline));
            let code = run_cli_with_options(&cli, opts);
            assert_eq!(code, std::process::ExitCode::SUCCESS);
        })
        .expect("spawn harness");

    // Wait for initial toolbar and live timeline in GridRouter mode.
    assert!(
        session.wait_for(b"sample_breakout", TIMEOUT),
        "timed out waiting for toolbar chrome"
    );
    assert!(
        session.wait_for(b"[Live", TIMEOUT),
        "timed out waiting for routed timeline bar"
    );
    // Wait for GridRouter to finish (or stream frames) on sample_breakout.
    assert!(
        session.wait_for(b"Finished", TIMEOUT),
        "timed out waiting for GridRouter run to finish on sample_breakout"
    );

    // Scrub backward with Left arrow -> Pinned (`[Live]` without dot), then Space -> FollowLive (`[Live ●]`).
    let before_scrub = session.output_len();
    session.send(b"\x1b[D").expect("send Left to scrub back");
    assert!(
        session.wait_for_after(before_scrub, b"[Live]", TIMEOUT),
        "expected Pinned [Live] indicator after Left scrub"
    );

    let before_resume = session.output_len();
    session.send(b" ").expect("send Space to resume FollowLive");
    assert!(
        session.wait_for_after(before_resume, b"[Live \xe2\x97\x8f]", TIMEOUT),
        "expected FollowLive [Live ●] indicator after Space"
    );

    // Quit via Ctrl+C while idle (two-stage active-run Ctrl+C stop -> quit is verified separately
    // on a longer-running fixture in `two_stage_ctrl_c_stops_active_run_then_quits`).
    session
        .send(b"\x03")
        .expect("send Ctrl+C when idle to quit");
    let outcome = session.wait(TIMEOUT).expect("wait for clean exit");

    assert!(
        outcome.status.success(),
        "expected exit 0 after Ctrl+C, got {:?}",
        outcome.status
    );
    assert_termios_restored(&format!("{:?}", outcome.termios.local_modes));
    assert!(
        outcome.output.windows(8).any(|w| w == b"\x1b[?1049l"),
        "expected alternate screen leave sequence on exit"
    );
    assert_no_protocol_violations(&outcome.output, 120, 30, cell.width_px, cell.height_px);
}

#[test]
fn two_stage_ctrl_c_stops_active_run_then_quits() {
    let mut profile = Profile::ghostty();
    if let Some(gfx) = &mut profile.graphics {
        gfx.transports = tgk_term::harness::Transports::REMOTE;
    }
    let cell = profile.cell_size.expect("ghostty profile has cell size");

    let session = Harness::new(profile)
        .size(120, 30)
        .run(|| {
            // `kick_drum` with ShapeRouter stays in `Running` long enough to deterministically
            // observe first-press Ctrl+C cooperative stop before second-press Ctrl+C quit.
            let cli =
                Cli::try_parse_args(["pcb-tui", "-f", "kick_drum", "-m", "shape"]).expect("parse");
            let opts = default_app_options().transport(Some(Transport::Inline));
            let code = run_cli_with_options(&cli, opts);
            assert_eq!(code, std::process::ExitCode::SUCCESS);
        })
        .expect("spawn two-stage ctrl+c harness");

    assert!(
        session.wait_for(b"Running", TIMEOUT),
        "timed out waiting for active Running state on kick_drum"
    );

    // First Ctrl+C cooperatively stops the active run without exiting.
    let before_stop = session.output_len();
    session.send(b"\x03").expect("send first Ctrl+C to stop");
    let stop_deadline = std::time::Instant::now() + TIMEOUT;
    let mut saw_stop = false;
    while std::time::Instant::now() < stop_deadline {
        let out = session.output();
        let tail = &out[before_stop.min(out.len())..];
        if tail.windows(8).any(|w| w == b"Stopping") || tail.windows(9).any(|w| w == b"Cancelled") {
            saw_stop = true;
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    assert!(
        saw_stop,
        "expected Stopping or Cancelled status after first Ctrl+C"
    );

    // Second Ctrl+C while Stopping/Cancelled exits cleanly.
    session.send(b"\x03").expect("send second Ctrl+C to quit");
    let outcome = session.wait(TIMEOUT).expect("wait for clean exit");

    assert!(
        outcome.status.success(),
        "expected exit 0 after second Ctrl+C, got {:?}",
        outcome.status
    );
    assert_termios_restored(&format!("{:?}", outcome.termios.local_modes));
    assert!(
        outcome.output.windows(8).any(|w| w == b"\x1b[?1049l"),
        "expected alternate screen leave sequence on exit"
    );
    assert_no_protocol_violations(&outcome.output, 120, 30, cell.width_px, cell.height_px);
}

#[test]
fn tmux_passthrough_unicode_placeholders_and_modal_restoration() {
    let profile = Profile::tmux().passing_through_to(Profile::ghostty());
    let cell = profile.cell_size.expect("tmux->ghostty has cell size");

    let session = Harness::new(profile)
        .size(120, 30)
        .run(|| {
            let cli = Cli::try_parse_args(["pcb-tui"]).expect("default CLI parses");
            let opts = default_app_options().transport(Some(Transport::Inline));
            let code = run_cli_with_options(&cli, opts);
            assert_eq!(code, std::process::ExitCode::SUCCESS);
        })
        .expect("spawn tmux passthrough harness");

    assert!(
        session.wait_for(b"sample_breakout", TIMEOUT),
        "timed out waiting for toolbar in tmux passthrough"
    );
    assert!(
        session.wait_for(UNICODE_PLACEHOLDER_UTF8, TIMEOUT),
        "expected Unicode placeholder cells (U+10EEEE) inside tmux"
    );

    // Open Help modal over the board, then dismiss it and confirm placeholder cells are restored.
    let before_help = session.output_len();
    session.send(b"?").expect("open Help modal");
    assert!(
        session.wait_for_after(before_help, b"Keyboard & Mouse Help", TIMEOUT),
        "expected Help modal in tmux"
    );

    // Dismiss Help modal with Esc; wait past tgk's 50 ms legacy escape_timeout (tmux has no
    // Kitty keyboard protocol) so `\x1b` is decoded as Escape rather than `Alt+q`.
    let before_dismiss = session.output_len();
    session.send(b"\x1b").expect("dismiss Help modal");
    std::thread::sleep(std::time::Duration::from_millis(100));
    assert!(
        session.wait_for_after(before_dismiss, UNICODE_PLACEHOLDER_UTF8, TIMEOUT),
        "expected tgk cells::restore to re-emit Unicode placeholders after modal dismiss"
    );

    session.send(b"q").expect("quit");
    let outcome = session.wait(TIMEOUT).expect("wait for clean exit");

    assert!(
        outcome.status.success(),
        "expected exit 0, got {:?}",
        outcome.status
    );
    assert_termios_restored(&format!("{:?}", outcome.termios.local_modes));
    assert!(
        outcome.output.windows(7).any(|w| w == b"\x1bPtmux;"),
        "expected DCS tmux passthrough framing"
    );
    assert_no_protocol_violations(&outcome.output, 120, 30, cell.width_px, cell.height_px);
}

#[test]
fn ssh_auto_selects_inline_transport_zero_violations_and_clean_exit() {
    let profile = Profile::ghostty().over_ssh();
    let cell = profile.cell_size.expect("ghostty over_ssh has cell size");

    let session = Harness::new(profile)
        .size(120, 30)
        .run(|| {
            let cli = Cli::try_parse_args(["pcb-tui"]).expect("default CLI parses");
            // Do NOT override transport: verify tgk auto-selects Inline over SSH.
            let code = run_cli_with_options(&cli, default_app_options());
            assert_eq!(code, std::process::ExitCode::SUCCESS);
        })
        .expect("spawn ssh harness");

    assert!(
        session.wait_for(b"sample_breakout", TIMEOUT),
        "timed out waiting for toolbar over SSH"
    );
    assert!(
        session.wait_for(b"\x1b_G", TIMEOUT),
        "expected inline Kitty TGP graphics upload over SSH"
    );
    assert!(
        session.wait_for(b"\x1b[?2026l", TIMEOUT),
        "expected synchronized frame over SSH"
    );

    session.send(b"q").expect("quit");
    let outcome = session.wait(TIMEOUT).expect("wait for clean exit");

    assert!(
        outcome.status.success(),
        "expected exit 0, got {:?}",
        outcome.status
    );
    assert_termios_restored(&format!("{:?}", outcome.termios.local_modes));
    assert_no_protocol_violations(&outcome.output, 120, 30, cell.width_px, cell.height_px);
}

#[test]
fn sigterm_clean_shutdown_restores_termios_and_leaves_alt_screen() {
    let mut profile = Profile::ghostty();
    if let Some(gfx) = &mut profile.graphics {
        gfx.transports = tgk_term::harness::Transports::REMOTE;
    }
    let cell = profile.cell_size.expect("ghostty profile has cell size");

    let pid_path = std::env::temp_dir().join("pcb_tui_test_sigterm.pid");

    let session = Harness::new(profile)
        .size(100, 26)
        .run(|| {
            std::fs::write(&pid_path, std::process::id().to_string()).expect("write child pid");
            let cli = Cli::try_parse_args(["pcb-tui", "-m", "grid"]).expect("CLI parses");
            let opts = default_app_options().transport(Some(Transport::Inline));
            let code = run_cli_with_options(&cli, opts);
            assert_eq!(code, std::process::ExitCode::SUCCESS);
        })
        .expect("spawn sigterm harness");

    assert!(
        session.wait_for(b"sample_breakout", TIMEOUT),
        "timed out waiting for boot before SIGTERM"
    );
    assert!(
        session.wait_for(b"\x1b[?2026l", TIMEOUT),
        "timed out waiting for initial sync frame before SIGTERM"
    );

    let pid = std::fs::read_to_string(&pid_path)
        .expect("read child pid")
        .trim()
        .to_string();
    let _ = std::fs::remove_file(&pid_path);
    let kill_status = Command::new("kill")
        .args(["-TERM", &pid])
        .status()
        .expect("send SIGTERM via kill");
    assert!(kill_status.success(), "kill -TERM {pid} failed");
    let outcome = session.wait(TIMEOUT).expect("wait for SIGTERM exit");

    assert!(
        outcome.status.success(),
        "expected clean exit 0 on SIGTERM, got {:?}",
        outcome.status
    );
    assert_termios_restored(&format!("{:?}", outcome.termios.local_modes));
    assert!(
        outcome.output.windows(8).any(|w| w == b"\x1b[?1049l"),
        "expected alternate screen leave sequence on SIGTERM"
    );
    assert_no_protocol_violations(&outcome.output, 100, 26, cell.width_px, cell.height_px);
}
