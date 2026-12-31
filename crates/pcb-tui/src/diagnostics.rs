//! Terminal capability diagnostics, `--check-terminal` reporting, and exit codes.

use std::fmt::Write as _;
use std::process::ExitCode;

use tgk::protocol::sequence::DecMode;
use tgk::term::{Capabilities, OpenError, Tmux, TtyError};
use tgk::{AppError, CellSize, Transport};

/// Exit code for normal exit or ready terminal (`--check-terminal`).
pub const EXIT_OK: u8 = 0;
/// Exit code for board loading or runtime errors.
pub const EXIT_RUNTIME: u8 = 1;
/// Exit code for CLI usage errors (matches `clap`'s default exit code).
pub const EXIT_USAGE: u8 = 2;
/// Exit code for unsupported terminals, blocked `tmux` passthrough, or non-TTY stdout.
pub const EXIT_UNSUPPORTED_TERMINAL: u8 = 3;

/// Convert a `pcb-tui` numeric exit code into [`std::process::ExitCode`].
pub fn exit_code(code: u8) -> ExitCode {
    ExitCode::from(code)
}

/// Categorized terminal readiness failure with tailored, non-garbling remediation output.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TerminalDiagnostic {
    /// Standard output is not a TTY or no controlling `/dev/tty` is available.
    NotATerminal,
    /// Running inside `tmux` with `allow-passthrough` disabled.
    NoPassthrough,
    /// Terminal does not support the Kitty Terminal Graphics Protocol (TGP).
    NoGraphics {
        /// Detected terminal identity (from `XTVERSION`, `TERM_PROGRAM`, or `TERM`), if any.
        terminal: Option<String>,
    },
    /// Terminal did not report cell pixel dimensions (`CSI 16 t` / `TIOCGWINSZ`).
    NoCellSize,
    /// Terminal viewport is too small to mount the full-screen surface.
    NoRoom {
        /// Current grid dimensions `(cols, rows)`, if known.
        grid: Option<(u16, u16)>,
    },
}

impl TerminalDiagnostic {
    /// Exit code associated with any terminal capability diagnostic (`3`).
    #[must_use]
    pub const fn exit_code(&self) -> u8 {
        EXIT_UNSUPPORTED_TERMINAL
    }

    /// Map a `tgk::AppError` into a structured [`TerminalDiagnostic`] when it represents an
    /// unsupported-terminal or non-TTY condition.
    #[must_use]
    pub fn from_app_error(
        err: &AppError,
        caps: Option<&Capabilities>,
        grid: Option<(u16, u16)>,
    ) -> Option<Self> {
        match err {
            AppError::Terminal(OpenError::Tty(TtyError::NotATerminal)) => Some(Self::NotATerminal),
            AppError::NoPassthrough => Some(Self::NoPassthrough),
            AppError::NoGraphics => Some(Self::NoGraphics {
                terminal: caps.and_then(detected_terminal_name),
            }),
            AppError::NoCellSize => Some(Self::NoCellSize),
            AppError::NoRoom(_) => Some(Self::NoRoom { grid }),
            _ => None,
        }
    }

    /// Format plain-text, actionable remediation instructions suitable for `stderr` after
    /// closing raw/alt-screen mode.
    #[must_use]
    pub fn format_remediation(&self) -> String {
        match self {
            Self::NotATerminal => concat!(
                "Error: pcb-tui requires an interactive terminal (stdout is not a TTY).\n",
                "Run pcb-tui directly in a terminal emulator that supports the Kitty Terminal Graphics Protocol (Kitty, Ghostty, or iTerm2).\n",
                "Use `pcb-tui --list-fixtures` for non-interactive fixture discovery, or `pcb-tui --check-terminal` to inspect terminal capabilities."
            )
            .to_string(),
            Self::NoPassthrough => format!(
                "Error: tmux is blocking Kitty Terminal Graphics Protocol passthrough.\n\
                 Enable passthrough in tmux and retry:\n  \
                 {}\n\
                 Note: your outer terminal must also support Kitty TGP (Kitty, Ghostty, or iTerm2).",
                Tmux::PASSTHROUGH_ON
            ),
            Self::NoGraphics { terminal } => {
                let detected = terminal.as_deref().unwrap_or("unknown");
                format!(
                    "Error: terminal `{detected}` does not support the Kitty Terminal Graphics Protocol (TGP).\n\
                     pcb-tui requires a Kitty TGP-capable terminal such as Kitty, Ghostty, or iTerm2.\n\
                     Alternatives without a Kitty TGP terminal:\n  \
                     - macOS desktop viewer: `crates/pcb-ui` (`cargo run --release --manifest-path crates/pcb-ui/Cargo.toml`)\n  \
                     - Browser viewer: `web/` (`pnpm --dir web run dev`)"
                )
            }
            Self::NoCellSize => concat!(
                "Error: terminal did not report its cell pixel dimensions (CSI 16 t / TIOCGWINSZ).\n",
                "pcb-tui needs pixel cell geometry to align the PCB canvas with terminal chrome.\n",
                "Try a modern Kitty TGP terminal such as Kitty, Ghostty, or iTerm2."
            )
            .to_string(),
            Self::NoRoom { grid } => match grid {
                Some((cols, rows)) => format!(
                    "Error: terminal size {cols}x{rows} is too small for pcb-tui.\n\
                     Resize the terminal window to at least 40x10 cells and retry."
                ),
                None => concat!(
                    "Error: terminal window is too small for pcb-tui.\n",
                    "Resize the terminal window to at least 40x10 cells and retry."
                )
                .to_string(),
            },
        }
    }
}

/// Summarized `tmux` detection state for `--check-terminal`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TmuxStatus {
    /// Not running inside `tmux`.
    NotDetected,
    /// Running inside `tmux` with `allow-passthrough on`.
    PassthroughEnabled {
        /// Outer terminal identity discovered through passthrough, if any.
        outer: Option<String>,
    },
    /// Running inside `tmux` with `allow-passthrough off`.
    PassthroughDisabled,
}

/// Structured capability report printed by `pcb-tui --check-terminal`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TerminalCheckReport {
    /// Detected terminal name/version, or `"unknown"`.
    pub terminal: String,
    /// Whether Kitty Terminal Graphics Protocol (TGP) responded.
    pub graphics_supported: bool,
    /// Active pixel transport selected by `tgk`, if graphics are supported.
    pub transport: Option<String>,
    /// Detected `tmux` multiplexer status.
    pub tmux: TmuxStatus,
    /// Effective terminal cell size in pixels `(width_px, height_px)`.
    pub cell_size: Option<(u32, u32)>,
    /// Whether the Kitty keyboard protocol is supported.
    pub kitty_keyboard: bool,
    /// Whether `DEC 1016` SGR-Pixels mouse reporting is supported.
    pub mouse_sgr_pixels: bool,
    /// Blocking diagnostic when the terminal is not ready for `pcb-tui`.
    pub diagnostic: Option<TerminalDiagnostic>,
}

impl TerminalCheckReport {
    /// Build a capability report from a live `tgk` probe result.
    #[must_use]
    pub fn from_capabilities(
        caps: &Capabilities,
        transport: Option<Transport>,
        cell_size: Option<CellSize>,
    ) -> Self {
        let terminal_opt = detected_terminal_name(caps);
        let terminal = terminal_opt
            .clone()
            .unwrap_or_else(|| "unknown".to_string());
        let graphics_supported = caps.graphics.is_supported();
        let effective_cell = cell_size
            .or_else(|| caps.effective_cell_size())
            .map(|c| (c.width_px, c.height_px));

        let (tmux, diagnostic) = classify_readiness(
            caps.tmux
                .as_ref()
                .map(|t| (t.passthrough, t.outer.as_ref().map(ToString::to_string))),
            caps.environment.tmux,
            caps.passthrough_off(),
            graphics_supported,
            effective_cell.is_some(),
            terminal_opt,
        );

        Self {
            terminal,
            graphics_supported,
            transport: graphics_supported
                .then(|| transport.map(|t| t.name().to_string()))
                .flatten(),
            tmux,
            cell_size: effective_cell,
            kitty_keyboard: caps.keyboard.is_some(),
            mouse_sgr_pixels: caps.supports(DecMode::MOUSE_SGR_PIXELS),
            diagnostic,
        }
    }

    /// Build a capability report when no controlling interactive TTY is available.
    #[must_use]
    pub fn from_not_a_terminal() -> Self {
        Self {
            terminal: "none (not a TTY)".to_string(),
            graphics_supported: false,
            transport: None,
            tmux: TmuxStatus::NotDetected,
            cell_size: None,
            kitty_keyboard: false,
            mouse_sgr_pixels: false,
            diagnostic: Some(TerminalDiagnostic::NotATerminal),
        }
    }

    /// Returns `true` when the terminal satisfies all `pcb-tui` requirements.
    #[must_use]
    pub const fn is_ready(&self) -> bool {
        self.diagnostic.is_none() && self.graphics_supported && self.cell_size.is_some()
    }

    /// Exit code for `--check-terminal` (`0` if ready, `3` otherwise).
    #[must_use]
    pub const fn exit_code(&self) -> u8 {
        if self.is_ready() {
            EXIT_OK
        } else {
            EXIT_UNSUPPORTED_TERMINAL
        }
    }

    /// Format the plain key-value report printed to `stdout` by `--check-terminal`.
    #[must_use]
    pub fn format_plain(&self) -> String {
        let mut out = String::new();
        let _ = writeln!(out, "Terminal: {}", self.terminal);
        let _ = writeln!(
            out,
            "Graphics (Kitty TGP): {}",
            if self.graphics_supported {
                "supported"
            } else {
                "unsupported"
            }
        );
        let _ = writeln!(
            out,
            "Transport: {}",
            self.transport.as_deref().unwrap_or("none")
        );
        match &self.tmux {
            TmuxStatus::NotDetected => {
                let _ = writeln!(out, "tmux: not detected");
            }
            TmuxStatus::PassthroughEnabled { outer: Some(outer) } => {
                let _ = writeln!(out, "tmux: passthrough enabled (outer: {outer})");
            }
            TmuxStatus::PassthroughEnabled { outer: None } => {
                let _ = writeln!(out, "tmux: passthrough enabled");
            }
            TmuxStatus::PassthroughDisabled => {
                let _ = writeln!(out, "tmux: passthrough disabled");
            }
        }
        match self.cell_size {
            Some((w, h)) => {
                let _ = writeln!(out, "Cell size: {w}x{h} px");
            }
            None => {
                let _ = writeln!(out, "Cell size: unknown");
            }
        }
        let _ = writeln!(
            out,
            "Kitty keyboard: {}",
            if self.kitty_keyboard {
                "supported"
            } else {
                "fallback"
            }
        );
        let _ = writeln!(
            out,
            "Mouse SGR-Pixels: {}",
            if self.mouse_sgr_pixels {
                "supported"
            } else {
                "cell-grid fallback"
            }
        );
        if self.is_ready() {
            let _ = writeln!(out, "Status: ready");
        } else {
            let _ = writeln!(out, "Status: unsupported");
            if let Some(diag) = &self.diagnostic {
                out.push('\n');
                out.push_str(&diag.format_remediation());
                out.push('\n');
            }
        }
        out
    }
}

/// Pure readiness classifier shared by [`TerminalCheckReport::from_capabilities`] and unit tests.
fn classify_readiness(
    probed_tmux: Option<(bool, Option<String>)>,
    env_tmux: bool,
    passthrough_off: bool,
    graphics_supported: bool,
    has_cell_size: bool,
    terminal: Option<String>,
) -> (TmuxStatus, Option<TerminalDiagnostic>) {
    let tmux = match probed_tmux {
        Some((true, outer)) => TmuxStatus::PassthroughEnabled { outer },
        Some((false, _)) => TmuxStatus::PassthroughDisabled,
        None if !graphics_supported && env_tmux => TmuxStatus::PassthroughDisabled,
        None => TmuxStatus::NotDetected,
    };

    let diagnostic = if passthrough_off || (!graphics_supported && env_tmux) {
        Some(TerminalDiagnostic::NoPassthrough)
    } else if !graphics_supported {
        Some(TerminalDiagnostic::NoGraphics { terminal })
    } else if !has_cell_size {
        Some(TerminalDiagnostic::NoCellSize)
    } else {
        None
    };

    (tmux, diagnostic)
}

/// Extract the best human-readable terminal identity from probed capabilities.
#[must_use]
pub fn detected_terminal_name(caps: &Capabilities) -> Option<String> {
    if let Some(outer) = caps.tmux.as_ref().and_then(|t| t.outer.as_ref()) {
        return Some(outer.to_string());
    }
    if let Some(version) = &caps.version {
        return Some(version.to_string());
    }
    if let Some(program) = &caps.environment.term_program {
        return match &caps.environment.term_program_version {
            Some(ver) => Some(format!("{program} {ver}")),
            None => Some(program.clone()),
        };
    }
    caps.environment.term.clone()
}

#[cfg(test)]
mod tests {
    use tgk::DisplayMode;

    use super::*;

    #[test]
    fn exit_code_constants_match_design_spec() {
        assert_eq!(EXIT_OK, 0);
        assert_eq!(EXIT_RUNTIME, 1);
        assert_eq!(EXIT_USAGE, 2);
        assert_eq!(EXIT_UNSUPPORTED_TERMINAL, 3);
    }

    #[test]
    fn remediation_messages_cover_all_five_terminal_diagnostics() {
        let not_tty = TerminalDiagnostic::NotATerminal.format_remediation();
        assert!(not_tty.contains("not a TTY"));
        assert!(not_tty.contains("--check-terminal"));
        assert_eq!(TerminalDiagnostic::NotATerminal.exit_code(), 3);

        let no_pass = TerminalDiagnostic::NoPassthrough.format_remediation();
        assert!(no_pass.contains("tmux set -g allow-passthrough on"));
        assert!(no_pass.contains("outer terminal"));
        assert_eq!(TerminalDiagnostic::NoPassthrough.exit_code(), 3);

        let no_gfx = TerminalDiagnostic::NoGraphics {
            terminal: Some("Apple_Terminal".to_string()),
        }
        .format_remediation();
        assert!(no_gfx.contains("Apple_Terminal"));
        assert!(no_gfx.contains("Kitty"));
        assert!(no_gfx.contains("Ghostty"));
        assert!(no_gfx.contains("iTerm2"));
        assert!(no_gfx.contains("pcb-ui"));
        assert!(no_gfx.contains("web/"));
        assert_eq!(
            TerminalDiagnostic::NoGraphics { terminal: None }.exit_code(),
            3
        );

        let no_cell = TerminalDiagnostic::NoCellSize.format_remediation();
        assert!(no_cell.contains("cell pixel"));
        assert_eq!(TerminalDiagnostic::NoCellSize.exit_code(), 3);

        let no_room = TerminalDiagnostic::NoRoom {
            grid: Some((30, 8)),
        }
        .format_remediation();
        assert!(no_room.contains("30x8"));
        assert!(no_room.contains("40x10"));
        assert_eq!(TerminalDiagnostic::NoRoom { grid: None }.exit_code(), 3);
    }

    #[test]
    fn from_app_error_maps_all_unsupported_terminal_variants() {
        assert_eq!(
            TerminalDiagnostic::from_app_error(
                &AppError::Terminal(OpenError::Tty(TtyError::NotATerminal)),
                None,
                None
            ),
            Some(TerminalDiagnostic::NotATerminal)
        );
        assert_eq!(
            TerminalDiagnostic::from_app_error(&AppError::NoPassthrough, None, None),
            Some(TerminalDiagnostic::NoPassthrough)
        );
        assert_eq!(
            TerminalDiagnostic::from_app_error(&AppError::NoGraphics, None, None),
            Some(TerminalDiagnostic::NoGraphics { terminal: None })
        );
        assert_eq!(
            TerminalDiagnostic::from_app_error(&AppError::NoCellSize, None, None),
            Some(TerminalDiagnostic::NoCellSize)
        );
        assert_eq!(
            TerminalDiagnostic::from_app_error(
                &AppError::NoRoom(DisplayMode::Fullscreen { chrome_rows: 0 }),
                None,
                Some((20, 5))
            ),
            Some(TerminalDiagnostic::NoRoom {
                grid: Some((20, 5))
            })
        );
        assert_eq!(
            TerminalDiagnostic::from_app_error(&AppError::NoAnswer, None, None),
            None
        );
    }

    #[test]
    fn check_terminal_report_formats_ready_and_unsupported_plain_key_values() {
        let ready = TerminalCheckReport {
            terminal: "ghostty 1.4.0".to_string(),
            graphics_supported: true,
            transport: Some("shared memory".to_string()),
            tmux: TmuxStatus::NotDetected,
            cell_size: Some((18, 36)),
            kitty_keyboard: true,
            mouse_sgr_pixels: true,
            diagnostic: None,
        };
        assert!(ready.is_ready());
        assert_eq!(ready.exit_code(), EXIT_OK);
        let text = ready.format_plain();
        for key in [
            "Terminal: ghostty 1.4.0",
            "Graphics (Kitty TGP): supported",
            "Transport: shared memory",
            "tmux: not detected",
            "Cell size: 18x36 px",
            "Kitty keyboard: supported",
            "Mouse SGR-Pixels: supported",
            "Status: ready",
        ] {
            assert!(text.contains(key), "missing `{key}` in:\n{text}");
        }

        let blocked_tmux = TerminalCheckReport {
            terminal: "tmux 3.5a".to_string(),
            graphics_supported: false,
            transport: None,
            tmux: TmuxStatus::PassthroughDisabled,
            cell_size: Some((16, 32)),
            kitty_keyboard: false,
            mouse_sgr_pixels: false,
            diagnostic: Some(TerminalDiagnostic::NoPassthrough),
        };
        assert!(!blocked_tmux.is_ready());
        assert_eq!(blocked_tmux.exit_code(), EXIT_UNSUPPORTED_TERMINAL);
        let tmux_text = blocked_tmux.format_plain();
        assert!(tmux_text.contains("tmux: passthrough disabled"));
        assert!(tmux_text.contains("Status: unsupported"));
        assert!(tmux_text.contains("tmux set -g allow-passthrough on"));

        let not_tty = TerminalCheckReport::from_not_a_terminal();
        assert!(!not_tty.is_ready());
        assert_eq!(not_tty.exit_code(), EXIT_UNSUPPORTED_TERMINAL);
        assert!(not_tty.format_plain().contains("not a TTY"));
    }

    #[test]
    fn classify_readiness_allows_inherited_tmux_env_on_working_native_terminal() {
        // Native Kitty/Ghostty launched from a tmux shell inherits TMUX=1, but direct graphics
        // probe succeeds and probed_tmux is None -> must be Ready (not false-positive NoPassthrough).
        let (tmux, diag) = classify_readiness(
            None,
            true,
            false,
            true,
            true,
            Some("ghostty 1.4.0".to_string()),
        );
        assert_eq!(tmux, TmuxStatus::NotDetected);
        assert_eq!(diag, None);

        // Actually blocked inside tmux (probed passthrough_off = true) -> NoPassthrough.
        let (tmux, diag) = classify_readiness(
            Some((false, None)),
            true,
            true,
            false,
            true,
            Some("tmux 3.5a".to_string()),
        );
        assert_eq!(tmux, TmuxStatus::PassthroughDisabled);
        assert_eq!(diag, Some(TerminalDiagnostic::NoPassthrough));

        // tmux with passthrough enabled + outer Ghostty + working graphics -> Ready.
        let (tmux, diag) = classify_readiness(
            Some((true, Some("ghostty 1.4.0".to_string()))),
            true,
            false,
            true,
            true,
            Some("ghostty 1.4.0".to_string()),
        );
        assert_eq!(
            tmux,
            TmuxStatus::PassthroughEnabled {
                outer: Some("ghostty 1.4.0".to_string())
            }
        );
        assert_eq!(diag, None);

        // Missing cell size on graphics-capable terminal -> NoCellSize.
        let (_, diag) = classify_readiness(
            None,
            false,
            false,
            true,
            false,
            Some("kitty 0.51".to_string()),
        );
        assert_eq!(diag, Some(TerminalDiagnostic::NoCellSize));
    }
}
