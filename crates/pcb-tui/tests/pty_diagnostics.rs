//! Tier C headless PTY and non-TTY subprocess tests for `pcb-tui` diagnostics,
//! `--check-terminal`, `--list-fixtures`, and unsupported-terminal remediation.

use std::process::{Command, Stdio};
use std::time::Duration;

use tgk_term::harness::{Harness, Profile};

const TIMEOUT: Duration = Duration::from_secs(15);

fn pcb_tui_bin() -> &'static str {
    env!("CARGO_BIN_EXE_pcb-tui")
}

fn assert_termios_restored(termios_debug: &str) {
    assert!(
        termios_debug.contains("ICANON") && termios_debug.contains("ECHO"),
        "expected canonical+echo Termios to be restored, got: {termios_debug}"
    );
}

fn contains_alt_screen(output: &[u8]) -> bool {
    output.windows(8).any(|w| w == b"\x1b[?1049h")
}

#[test]
fn no_graphics_terminal_prints_remediation_and_exits_3() {
    let session = Harness::new(Profile::no_graphics())
        .size(100, 30)
        .spawn(pcb_tui_bin(), &[])
        .expect("spawn pcb-tui");

    let outcome = session.wait(TIMEOUT).expect("wait for exit");
    let text = String::from_utf8_lossy(&outcome.output);
    assert_eq!(outcome.status.code(), Some(3), "output:\n{text}");
    assert!(
        text.contains("does not support the Kitty Terminal Graphics Protocol"),
        "missing Kitty TGP remediation:\n{text}"
    );
    assert!(text.contains("pcb-ui"), "missing pcb-ui hint:\n{text}");
    assert!(text.contains("web/"), "missing web/ hint:\n{text}");
    assert!(
        !contains_alt_screen(&outcome.output),
        "must not enter alt-screen on unsupported terminal"
    );
    assert_termios_restored(&format!("{:?}", outcome.termios.local_modes));
}

#[test]
fn tmux_without_passthrough_prints_remediation_and_exits_3() {
    let session = Harness::new(Profile::tmux())
        .size(100, 30)
        .spawn(pcb_tui_bin(), &[])
        .expect("spawn pcb-tui in tmux");

    let outcome = session.wait(TIMEOUT).expect("wait for exit");
    let text = String::from_utf8_lossy(&outcome.output);
    assert_eq!(outcome.status.code(), Some(3), "output:\n{text}");
    assert!(
        text.contains("tmux set -g allow-passthrough on"),
        "missing tmux passthrough remediation:\n{text}"
    );
    assert!(
        !contains_alt_screen(&outcome.output),
        "must not enter alt-screen when tmux blocks passthrough"
    );
    assert_termios_restored(&format!("{:?}", outcome.termios.local_modes));
}

#[test]
fn check_terminal_ready_exits_0_and_reports_capabilities() {
    let session = Harness::new(Profile::ghostty())
        .size(100, 30)
        .spawn(pcb_tui_bin(), &["--check-terminal"])
        .expect("spawn --check-terminal");

    let outcome = session.wait(TIMEOUT).expect("wait for exit");
    let text = String::from_utf8_lossy(&outcome.output);
    assert_eq!(outcome.status.code(), Some(0), "output:\n{text}");
    assert!(
        text.contains("Graphics (Kitty TGP): supported"),
        "missing graphics supported line:\n{text}"
    );
    assert!(
        text.contains("Status: ready"),
        "missing Status: ready:\n{text}"
    );
    assert!(
        !contains_alt_screen(&outcome.output),
        "--check-terminal must never enter alt-screen"
    );
    assert_termios_restored(&format!("{:?}", outcome.termios.local_modes));
}

#[test]
fn check_terminal_unsupported_exits_3_and_reports_remediation() {
    let session = Harness::new(Profile::no_graphics())
        .size(100, 30)
        .spawn(pcb_tui_bin(), &["--check-terminal"])
        .expect("spawn --check-terminal on no_graphics");

    let outcome = session.wait(TIMEOUT).expect("wait for exit");
    let text = String::from_utf8_lossy(&outcome.output);
    assert_eq!(outcome.status.code(), Some(3), "output:\n{text}");
    assert!(
        text.contains("Graphics (Kitty TGP): unsupported"),
        "missing graphics unsupported line:\n{text}"
    );
    assert!(
        text.contains("Status: unsupported"),
        "missing Status: unsupported:\n{text}"
    );
    assert!(
        !contains_alt_screen(&outcome.output),
        "--check-terminal must never enter alt-screen"
    );
    assert_termios_restored(&format!("{:?}", outcome.termios.local_modes));
}

#[test]
fn non_tty_stdout_exits_3_and_list_fixtures_exits_0() {
    // Piped stdout on interactive boot -> exit 3 with plain-text remediation and empty stdout.
    let interactive = Command::new(pcb_tui_bin())
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .output()
        .expect("run non-tty pcb-tui");
    assert_eq!(interactive.status.code(), Some(3));
    assert!(
        interactive.stdout.is_empty(),
        "expected empty stdout on non-tty exit, got: {:?}",
        String::from_utf8_lossy(&interactive.stdout)
    );
    let stderr = String::from_utf8_lossy(&interactive.stderr);
    assert!(
        stderr.contains("not a TTY"),
        "expected non-TTY remediation on stderr:\n{stderr}"
    );

    // --list-fixtures works non-interactively with exit 0.
    let listed = Command::new(pcb_tui_bin())
        .arg("--list-fixtures")
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .output()
        .expect("run --list-fixtures");
    assert_eq!(listed.status.code(), Some(0));
    let stdout = String::from_utf8_lossy(&listed.stdout);
    assert!(
        stdout.lines().any(|line| line == "sample_breakout"),
        "expected sample_breakout in --list-fixtures output:\n{stdout}"
    );
}
