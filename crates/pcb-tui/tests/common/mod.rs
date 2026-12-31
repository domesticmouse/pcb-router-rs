//! Shared helpers for Tier C headless PTY integration tests.

use std::time::Duration;

/// Default timeout for PTY session waits.
pub const TIMEOUT: Duration = Duration::from_secs(15);

/// Assert that the child process restored canonical+echo `Termios` settings before exiting.
pub fn assert_termios_restored(termios_debug: &str) {
    assert!(
        termios_debug.contains("ICANON") && termios_debug.contains("ECHO"),
        "expected canonical+echo Termios to be restored, got: {termios_debug}"
    );
}
