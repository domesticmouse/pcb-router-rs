//! Opt-in `kicad-cli` verification oracle for exported `.kicad_pcb` boards (ADR 0018).
//!
//! Execution is controlled by `PCB_KICAD_VERIFY=off|auto|required` (defaulting to `off` so
//! standard `cargo test` and CI remain KiCad-free):
//! - `off` (default): skip `kicad-cli` verification cleanly.
//! - `auto`: run verification when `kicad-cli` is discovered, skip otherwise.
//! - `required`: fail clearly if `kicad-cli` cannot be located.
//!
//! Binary discovery checks, in order:
//! 1. `PCB_KICAD_CLI` environment variable (ignoring empty/whitespace values),
//! 2. `PATH` lookup for `kicad-cli` (or `kicad-cli.exe` on Windows),
//! 3. macOS app bundle fallback `/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli`.

use std::ffi::OsStr;
use std::fmt::{self, Write as _};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use serde::Deserialize;

/// Default macOS KiCad app bundle CLI binary path.
pub const MACOS_KICAD_CLI_PATH: &str = "/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli";

/// Execution mode parsed from `PCB_KICAD_VERIFY`.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum KicadVerifyMode {
    /// Skip `kicad-cli` verification (default).
    #[default]
    Off,
    /// Run `kicad-cli` verification when a binary is found; skip otherwise.
    Auto,
    /// Require `kicad-cli` to be present; fail if missing.
    Required,
}

impl KicadVerifyMode {
    /// Parse a raw `PCB_KICAD_VERIFY` value (`off`, `auto`, `required`, case-insensitive).
    ///
    /// `None`, empty, or whitespace-only values resolve to `KicadVerifyMode::Off`.
    pub fn parse(raw: Option<&str>) -> Result<Self, KicadCliError> {
        let Some(raw) = raw else {
            return Ok(Self::Off);
        };
        let trimmed = raw.trim();
        if trimmed.is_empty() || trimmed.eq_ignore_ascii_case("off") {
            Ok(Self::Off)
        } else if trimmed.eq_ignore_ascii_case("auto") {
            Ok(Self::Auto)
        } else if trimmed.eq_ignore_ascii_case("required") {
            Ok(Self::Required)
        } else {
            Err(KicadCliError::InvalidVerifyMode(trimmed.to_string()))
        }
    }

    /// Read and parse `PCB_KICAD_VERIFY` from the process environment.
    pub fn from_env() -> Result<Self, KicadCliError> {
        match std::env::var("PCB_KICAD_VERIFY") {
            Ok(val) => Self::parse(Some(&val)),
            Err(std::env::VarError::NotPresent) => Ok(Self::Off),
            Err(std::env::VarError::NotUnicode(_)) => Err(KicadCliError::InvalidVerifyMode(
                "<non-UTF-8 PCB_KICAD_VERIFY>".to_string(),
            )),
        }
    }
}

/// Errors produced by `pcb_harness::kicad_cli`.
#[derive(Debug)]
pub enum KicadCliError {
    /// `PCB_KICAD_VERIFY` was set to an unrecognized value.
    InvalidVerifyMode(String),
    /// `PCB_KICAD_VERIFY=required` (or explicit override) could not locate `kicad-cli`.
    NotFound {
        /// Diagnostic detail describing where `kicad-cli` was searched.
        message: String,
    },
    /// Filesystem or process-spawn I/O failure.
    Io {
        /// Operation or file context where I/O failed.
        context: String,
        /// Underlying OS I/O error.
        source: std::io::Error,
    },
    /// `kicad-cli` exited with an unexpected non-zero status.
    CommandFailed {
        /// Formatted command line that failed.
        command: String,
        /// Process exit code, or `None` if terminated by signal.
        exit_code: Option<i32>,
        /// Captured standard output.
        stdout: String,
        /// Captured standard error.
        stderr: String,
    },
    /// `kicad-cli` DRC JSON output was missing or failed to deserialize.
    InvalidReport {
        /// Path to the malformed or missing JSON report.
        path: PathBuf,
        /// Deserialization or validation error message.
        message: String,
    },
    /// Gerber or drill export succeeded with exit 0 but produced no non-empty output files.
    EmptyExport {
        /// Export kind (`"gerber"` or `"drill"`).
        kind: &'static str,
        /// Output directory inspected for exported files.
        dir: PathBuf,
    },
}

impl fmt::Display for KicadCliError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidVerifyMode(val) => write!(
                f,
                "invalid PCB_KICAD_VERIFY={val:?}: expected one of 'off', 'auto', or 'required'"
            ),
            Self::NotFound { message } => write!(f, "kicad-cli not found: {message}"),
            Self::Io { context, source } => write!(f, "{context}: {source}"),
            Self::CommandFailed {
                command,
                exit_code,
                stdout,
                stderr,
            } => {
                write!(f, "{command} failed (exit={exit_code:?})")?;
                if !stderr.trim().is_empty() {
                    write!(f, "\nstderr:\n{}", stderr.trim())?;
                }
                if !stdout.trim().is_empty() {
                    write!(f, "\nstdout:\n{}", stdout.trim())?;
                }
                Ok(())
            }
            Self::InvalidReport { path, message } => {
                write!(
                    f,
                    "invalid kicad-cli DRC report at {}: {message}",
                    path.display()
                )
            }
            Self::EmptyExport { kind, dir } => {
                write!(
                    f,
                    "kicad-cli {kind} export produced no non-empty files in {}",
                    dir.display()
                )
            }
        }
    }
}

impl std::error::Error for KicadCliError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io { source, .. } => Some(source),
            _ => None,
        }
    }
}

/// Single DRC item position reported by `kicad-cli pcb drc --format json`.
#[derive(Clone, Debug, Default, PartialEq, Deserialize)]
pub struct KicadDrcPos {
    /// X coordinate in `KicadDrcReport::coordinate_units` (typically millimeters).
    pub x: f64,
    /// Y coordinate in `KicadDrcReport::coordinate_units` (typically millimeters).
    pub y: f64,
}

/// Single involved board item in a `kicad-cli` DRC violation.
#[derive(Clone, Debug, Default, PartialEq, Deserialize)]
pub struct KicadDrcItem {
    /// Human-readable item description reported by KiCad.
    #[serde(default)]
    pub description: String,
    /// Optional board position of the involved item.
    #[serde(default)]
    pub pos: Option<KicadDrcPos>,
    /// Optional KiCad item UUID.
    #[serde(default)]
    pub uuid: Option<String>,
}

/// Single entry in `violations`, `unconnected_items`, or `schematic_parity`.
#[derive(Clone, Debug, Default, PartialEq, Deserialize)]
pub struct KicadDrcViolation {
    /// KiCad DRC rule type identifier (JSON `"type"`).
    #[serde(rename = "type", default)]
    pub kind: String,
    /// Reported severity (e.g. `"error"`, `"warning"`, `"exclusion"`).
    #[serde(default)]
    pub severity: String,
    /// Human-readable violation description.
    #[serde(default)]
    pub description: String,
    /// Board items involved in this violation.
    #[serde(default)]
    pub items: Vec<KicadDrcItem>,
}

impl KicadDrcViolation {
    /// Returns `true` when this violation has `severity == "error"` (case-insensitive).
    pub fn is_error(&self) -> bool {
        self.severity.eq_ignore_ascii_case("error")
    }
}

#[derive(Deserialize)]
struct RawKicadDrcReport {
    #[serde(default)]
    kicad_version: String,
    #[serde(default)]
    source: String,
    #[serde(default)]
    coordinate_units: String,
    #[serde(default)]
    violations: Vec<KicadDrcViolation>,
    #[serde(default)]
    unconnected_items: Vec<KicadDrcViolation>,
    #[serde(default)]
    schematic_parity: Vec<KicadDrcViolation>,
}

/// Parsed `kicad-cli pcb drc --format json` report with explicit schematic-parity tracking.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct KicadDrcReport {
    /// KiCad version string reported in the JSON header.
    pub kicad_version: String,
    /// Source `.kicad_pcb` path reported in the JSON header.
    pub source: String,
    /// Coordinate unit string (typically `"mm"`).
    pub coordinate_units: String,
    /// Geometric and rule DRC violations reported by KiCad.
    pub violations: Vec<KicadDrcViolation>,
    /// Unconnected net/pad items reported by KiCad.
    pub unconnected_items: Vec<KicadDrcViolation>,
    /// Schematic-to-PCB parity mismatches (populated when `--schematic-parity` is enabled).
    pub schematic_parity: Vec<KicadDrcViolation>,
    /// `true` iff a sibling `.kicad_sch` existed and `--schematic-parity` was passed.
    pub schematic_parity_checked: bool,
    /// Process exit code returned by `kicad-cli pcb drc` (`Some(0)` or `Some(5)` when parsed).
    pub exit_code: Option<i32>,
}

impl KicadDrcReport {
    /// Iterate over `violations` with `severity == "error"`.
    pub fn errors(&self) -> impl Iterator<Item = &KicadDrcViolation> {
        self.violations.iter().filter(|v| v.is_error())
    }

    /// Iterate over non-error `violations` (such as warnings or exclusions).
    pub fn warnings(&self) -> impl Iterator<Item = &KicadDrcViolation> {
        self.violations.iter().filter(|v| !v.is_error())
    }

    /// Count of `violations` with `severity == "error"`.
    pub fn error_count(&self) -> usize {
        self.errors().count()
    }

    /// Count of non-error `violations` (surfaced without failing error-only gates).
    pub fn warning_count(&self) -> usize {
        self.warnings().count()
    }

    /// Error-only gate (ADR 0018): `true` iff there are 0 error-severity violations,
    /// 0 `unconnected_items`, and 0 `schematic_parity` entries.
    pub fn is_clean(&self) -> bool {
        self.error_count() == 0
            && self.unconnected_items.is_empty()
            && self.schematic_parity.is_empty()
    }

    /// Human-readable summary of errors, unconnected items, schematic parity issues, and warnings.
    pub fn summary(&self) -> String {
        let mut out = String::new();
        let _ = writeln!(
            out,
            "kicad-cli {} DRC ({}): errors={}, warnings={}, unconnected={}, schematic_parity={} (checked={})",
            self.kicad_version,
            self.source,
            self.error_count(),
            self.warning_count(),
            self.unconnected_items.len(),
            self.schematic_parity.len(),
            self.schematic_parity_checked,
        );
        let write_drc_items = |out: &mut String, items: &[KicadDrcItem]| {
            for item in items {
                if let Some(pos) = &item.pos {
                    let _ = writeln!(
                        out,
                        "    - {} @ ({:.4}, {:.4}) mm",
                        item.description, pos.x, pos.y
                    );
                } else {
                    let _ = writeln!(out, "    - {}", item.description);
                }
            }
        };
        for v in self.errors().take(10) {
            let _ = writeln!(out, "  [error:{}] {}", v.kind, v.description);
            write_drc_items(&mut out, &v.items);
        }
        for u in self.unconnected_items.iter().take(10) {
            let _ = writeln!(out, "  [unconnected:{}] {}", u.kind, u.description);
            write_drc_items(&mut out, &u.items);
        }
        for p in self.schematic_parity.iter().take(10) {
            let _ = writeln!(out, "  [parity:{}] {}", p.kind, p.description);
            write_drc_items(&mut out, &p.items);
        }
        for w in self.warnings().take(5) {
            let _ = writeln!(out, "  [warn:{}] {}", w.kind, w.description);
        }
        out
    }
}

/// Parse raw `kicad-cli pcb drc --format json` output into a [`KicadDrcReport`].
pub fn parse_drc_report_json(
    json: &str,
    schematic_parity_checked: bool,
) -> Result<KicadDrcReport, KicadCliError> {
    let raw: RawKicadDrcReport =
        serde_json::from_str(json).map_err(|e| KicadCliError::InvalidReport {
            path: PathBuf::from("<memory>"),
            message: e.to_string(),
        })?;
    Ok(KicadDrcReport {
        kicad_version: raw.kicad_version,
        source: raw.source,
        coordinate_units: raw.coordinate_units,
        violations: raw.violations,
        unconnected_items: raw.unconnected_items,
        schematic_parity: raw.schematic_parity,
        schematic_parity_checked,
        exit_code: None,
    })
}

/// Combined DRC + Gerber + drill smoke verification result for a `.kicad_pcb` board.
#[derive(Clone, Debug, PartialEq)]
pub struct KicadBoardVerification {
    /// Parsed `kicad-cli pcb drc` report.
    pub drc: KicadDrcReport,
    /// Number of non-empty Gerber files produced during export smoke check.
    pub gerber_file_count: usize,
    /// Number of non-empty drill files produced during export smoke check.
    pub drill_file_count: usize,
}

impl KicadBoardVerification {
    /// Returns `true` when DRC passed error-only gating and both Gerber and drill exports produced
    /// at least one non-empty file.
    pub fn is_clean(&self) -> bool {
        self.drc.is_clean() && self.gerber_file_count > 0 && self.drill_file_count > 0
    }
}

/// Discover `kicad-cli` from `PCB_KICAD_CLI` -> `PATH` -> macOS app bundle fallback.
pub fn discover_kicad_cli() -> Option<PathBuf> {
    let env_override = std::env::var_os("PCB_KICAD_CLI");
    let path_env = std::env::var_os("PATH");
    resolve_kicad_cli_from(
        env_override.as_deref(),
        path_env.as_deref(),
        Some(Path::new(MACOS_KICAD_CLI_PATH)),
    )
}

/// Pure discovery helper taking explicit `PCB_KICAD_CLI`, `PATH`, and fallback path inputs.
pub fn resolve_kicad_cli_from(
    env_override: Option<&OsStr>,
    path_env: Option<&OsStr>,
    macos_fallback: Option<&Path>,
) -> Option<PathBuf> {
    if let Some(explicit) = crate::non_empty_env_path(env_override) {
        return explicit.is_file().then_some(explicit);
    }

    let bin_name = if cfg!(windows) {
        "kicad-cli.exe"
    } else {
        "kicad-cli"
    };

    if let Some(path_var) = path_env {
        for dir in std::env::split_paths(path_var) {
            let candidate = dir.join(bin_name);
            if candidate.is_file() {
                return Some(candidate);
            }
        }
    }

    if let Some(fallback) = macos_fallback
        && fallback.is_file()
    {
        return Some(fallback.to_path_buf());
    }

    None
}

/// Wrapper around a discovered `kicad-cli` executable.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct KicadCli {
    binary: PathBuf,
}

impl KicadCli {
    /// Wrap a known `kicad-cli` binary path.
    pub fn new(binary: PathBuf) -> Self {
        Self { binary }
    }

    /// Discover `kicad-cli` via `PCB_KICAD_CLI` -> `PATH` -> macOS fallback.
    pub fn discover() -> Option<Self> {
        discover_kicad_cli().map(Self::new)
    }

    /// Resolve `KicadCli` according to an explicit [`KicadVerifyMode`].
    ///
    /// - `Off` -> `Ok(None)`
    /// - `Auto` -> `Ok(Self::discover())`
    /// - `Required` -> `Ok(Some(cli))` or `Err(KicadCliError::NotFound { .. })`
    pub fn for_mode(mode: KicadVerifyMode) -> Result<Option<Self>, KicadCliError> {
        Self::for_mode_with(mode, discover_kicad_cli)
    }

    fn for_mode_with(
        mode: KicadVerifyMode,
        discover: impl FnOnce() -> Option<PathBuf>,
    ) -> Result<Option<Self>, KicadCliError> {
        match mode {
            KicadVerifyMode::Off => Ok(None),
            KicadVerifyMode::Auto => Ok(discover().map(Self::new)),
            KicadVerifyMode::Required => discover().map(|p| Some(Self::new(p))).ok_or_else(|| {
                KicadCliError::NotFound {
                    message: format!(
                        "PCB_KICAD_VERIFY=required but kicad-cli was not found via PCB_KICAD_CLI, PATH, or {MACOS_KICAD_CLI_PATH}"
                    ),
                }
            }),
        }
    }

    /// Read `PCB_KICAD_VERIFY` from the environment and resolve `KicadCli` accordingly.
    pub fn from_env() -> Result<Option<Self>, KicadCliError> {
        let mode = KicadVerifyMode::from_env()?;
        Self::for_mode(mode)
    }

    /// Path to the resolved `kicad-cli` executable.
    pub fn binary(&self) -> &Path {
        &self.binary
    }

    /// Query `kicad-cli --version`.
    pub fn version(&self) -> Result<String, KicadCliError> {
        let mut cmd = Command::new(&self.binary);
        cmd.arg("--version");
        let output = self.spawn_output(&mut cmd)?;
        if !output.status.success() {
            return Err(command_failed(
                format!("{} --version", self.binary.display()),
                output,
            ));
        }
        Ok(String::from_utf8_lossy(&output.stdout).trim().to_string())
    }

    /// Run `kicad-cli pcb drc --format json --exit-code-violations --all-track-errors --refill-zones`
    /// on `pcb_path`, adding `--schematic-parity` iff a sibling `.kicad_sch` exists.
    ///
    /// Runs against an isolated staged copy in a temporary directory so `kicad-cli` never leaves
    /// `.kicad_prl` sidecar files in the caller's source directory.
    pub fn run_drc(&self, pcb_path: &Path) -> Result<KicadDrcReport, KicadCliError> {
        with_staged_board(pcb_path, "DRC", |work_dir, staged_pcb| {
            self.run_drc_in_dir(staged_pcb, work_dir)
        })
    }

    fn run_drc_in_dir(
        &self,
        pcb_path: &Path,
        work_dir: &Path,
    ) -> Result<KicadDrcReport, KicadCliError> {
        let report_path = work_dir.join("drc.json");
        let has_sibling_sch = pcb_path.with_extension("kicad_sch").is_file();

        let mut cmd = Command::new(&self.binary);
        cmd.args([
            "pcb",
            "drc",
            "--format",
            "json",
            "--exit-code-violations",
            "--all-track-errors",
            "--refill-zones",
        ]);
        if has_sibling_sch {
            cmd.arg("--schematic-parity");
        }
        cmd.arg("--output").arg(&report_path).arg(pcb_path);

        let output = self.spawn_output(&mut cmd)?;

        let code = output.status.code();
        // kicad-cli pcb drc --exit-code-violations returns 0 when clean and 5 when violations exist.
        if code != Some(0) && code != Some(5) {
            return Err(command_failed(
                format!("kicad-cli pcb drc {}", pcb_path.display()),
                output,
            ));
        }

        let raw_json =
            fs::read_to_string(&report_path).map_err(|e| KicadCliError::InvalidReport {
                path: report_path.clone(),
                message: format!("failed to read DRC JSON output: {e}"),
            })?;
        let mut report =
            parse_drc_report_json(&raw_json, has_sibling_sch).map_err(|err| match err {
                KicadCliError::InvalidReport { message, .. } => KicadCliError::InvalidReport {
                    path: report_path,
                    message,
                },
                other => other,
            })?;
        report.exit_code = code;
        Ok(report)
    }

    /// Run `kicad-cli pcb export gerbers` into `out_dir`, returning sorted non-empty output files.
    ///
    /// Runs against an isolated staged copy in a temporary directory so `kicad-cli` never leaves
    /// `.kicad_prl` sidecar files in the caller's source directory.
    pub fn export_gerbers(
        &self,
        pcb_path: &Path,
        out_dir: &Path,
    ) -> Result<Vec<PathBuf>, KicadCliError> {
        with_staged_board(pcb_path, "gerbers", |_, staged_pcb| {
            self.export_staged("gerbers", staged_pcb, out_dir)
        })
    }

    /// Run `kicad-cli pcb export drill` into `out_dir`, returning sorted non-empty output files.
    ///
    /// Runs against an isolated staged copy in a temporary directory so `kicad-cli` never leaves
    /// `.kicad_prl` sidecar files in the caller's source directory.
    pub fn export_drill(
        &self,
        pcb_path: &Path,
        out_dir: &Path,
    ) -> Result<Vec<PathBuf>, KicadCliError> {
        with_staged_board(pcb_path, "drill", |_, staged_pcb| {
            self.export_staged("drill", staged_pcb, out_dir)
        })
    }

    fn export_staged(
        &self,
        kind: &'static str,
        pcb_path: &Path,
        out_dir: &Path,
    ) -> Result<Vec<PathBuf>, KicadCliError> {
        fs::create_dir_all(out_dir).map_err(|source| KicadCliError::Io {
            context: format!("failed to create {kind} output dir {}", out_dir.display()),
            source,
        })?;
        let mut cmd = Command::new(&self.binary);
        cmd.args(["pcb", "export", kind, "--output"])
            .arg(out_dir)
            .arg(pcb_path);
        let output = self.spawn_output(&mut cmd)?;
        if !output.status.success() {
            return Err(command_failed(
                format!("kicad-cli pcb export {kind} {}", pcb_path.display()),
                output,
            ));
        }
        collect_non_empty_files(out_dir, kind)
    }

    /// Run DRC (`--refill-zones`, plus `--schematic-parity` when a sibling `.kicad_sch` exists)
    /// and Gerber + drill export smoke checks on `pcb_path`.
    pub fn verify_board(&self, pcb_path: &Path) -> Result<KicadBoardVerification, KicadCliError> {
        with_staged_board(pcb_path, "verification", |work_dir, staged_pcb| {
            let drc = self.run_drc_in_dir(staged_pcb, work_dir)?;
            let gerber_files =
                self.export_staged("gerbers", staged_pcb, &work_dir.join("gerbers"))?;
            let drill_files = self.export_staged("drill", staged_pcb, &work_dir.join("drill"))?;
            Ok(KicadBoardVerification {
                drc,
                gerber_file_count: gerber_files.len(),
                drill_file_count: drill_files.len(),
            })
        })
    }

    fn spawn_output(&self, cmd: &mut Command) -> Result<std::process::Output, KicadCliError> {
        cmd.output().map_err(|source| KicadCliError::Io {
            context: format!("failed to spawn {}", self.binary.display()),
            source,
        })
    }
}

fn command_failed(command: String, output: std::process::Output) -> KicadCliError {
    KicadCliError::CommandFailed {
        command,
        exit_code: output.status.code(),
        stdout: String::from_utf8_lossy(&output.stdout).into_owned(),
        stderr: String::from_utf8_lossy(&output.stderr).into_owned(),
    }
}

fn with_staged_board<T>(
    pcb_path: &Path,
    purpose: &str,
    f: impl FnOnce(&Path, &Path) -> Result<T, KicadCliError>,
) -> Result<T, KicadCliError> {
    let tmp = tempfile::tempdir().map_err(|source| KicadCliError::Io {
        context: format!("failed to create temp dir for kicad-cli {purpose}"),
        source,
    })?;
    let staged_pcb = stage_source_pcb(pcb_path, &tmp.path().join("board"))?;
    f(tmp.path(), &staged_pcb)
}

/// Copy `source_pcb` and any sibling `.kicad_pro`, `.kicad_sch`, and `.kicad_dru` files into
/// `dest_dir` so `kicad-cli` can run without mutating or leaving `.kicad_prl` files in the
/// source directory.
pub fn stage_source_pcb(source_pcb: &Path, dest_dir: &Path) -> Result<PathBuf, KicadCliError> {
    let dest_pcb = prepare_staged_pcb_path(source_pcb, dest_dir)?;
    fs::copy(source_pcb, &dest_pcb).map_err(|source| KicadCliError::Io {
        context: format!(
            "failed to copy source pcb {} to {}",
            source_pcb.display(),
            dest_pcb.display()
        ),
        source,
    })?;
    copy_sibling_kicad_files(source_pcb, &dest_pcb)?;
    Ok(dest_pcb)
}

/// Write `exported_pcb_content` into `dest_dir/<source_filename>` and copy any sibling
/// `.kicad_pro`, `.kicad_sch`, and `.kicad_dru` files from `source_pcb`'s directory so
/// `kicad-cli` evaluates the exported board with identical project rules and schematic parity.
pub fn stage_exported_pcb(
    source_pcb: &Path,
    exported_pcb_content: &str,
    dest_dir: &Path,
) -> Result<PathBuf, KicadCliError> {
    let dest_pcb = prepare_staged_pcb_path(source_pcb, dest_dir)?;
    fs::write(&dest_pcb, exported_pcb_content).map_err(|source| KicadCliError::Io {
        context: format!("failed to write staged pcb {}", dest_pcb.display()),
        source,
    })?;
    copy_sibling_kicad_files(source_pcb, &dest_pcb)?;
    Ok(dest_pcb)
}

fn prepare_staged_pcb_path(source_pcb: &Path, dest_dir: &Path) -> Result<PathBuf, KicadCliError> {
    fs::create_dir_all(dest_dir).map_err(|source| KicadCliError::Io {
        context: format!("failed to create staging dir {}", dest_dir.display()),
        source,
    })?;
    let file_name = source_pcb.file_name().ok_or_else(|| KicadCliError::Io {
        context: format!("invalid source pcb path {}", source_pcb.display()),
        source: std::io::Error::new(std::io::ErrorKind::InvalidInput, "missing file name"),
    })?;
    Ok(dest_dir.join(file_name))
}

fn copy_sibling_kicad_files(source_pcb: &Path, dest_pcb: &Path) -> Result<(), KicadCliError> {
    for ext in ["kicad_pro", "kicad_sch", "kicad_dru"] {
        let sibling_src = source_pcb.with_extension(ext);
        if sibling_src.is_file() {
            let sibling_dst = dest_pcb.with_extension(ext);
            fs::copy(&sibling_src, &sibling_dst).map_err(|source| KicadCliError::Io {
                context: format!(
                    "failed to copy sibling {} to {}",
                    sibling_src.display(),
                    sibling_dst.display()
                ),
                source,
            })?;
        }
    }
    Ok(())
}

fn collect_non_empty_files(dir: &Path, kind: &'static str) -> Result<Vec<PathBuf>, KicadCliError> {
    let mut files = Vec::new();
    let entries = fs::read_dir(dir).map_err(|source| KicadCliError::Io {
        context: format!("failed to read {kind} output dir {}", dir.display()),
        source,
    })?;
    for entry in entries {
        let entry = entry.map_err(|source| KicadCliError::Io {
            context: format!("failed to read directory entry in {}", dir.display()),
            source,
        })?;
        let path = entry.path();
        if path.is_file() && fs::metadata(&path).map(|m| m.len()).unwrap_or(0) > 0 {
            files.push(path);
        }
    }
    files.sort();
    if files.is_empty() {
        return Err(KicadCliError::EmptyExport {
            kind,
            dir: dir.to_path_buf(),
        });
    }
    Ok(files)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_verify_mode_handles_off_auto_required_and_rejects_invalid() {
        assert_eq!(KicadVerifyMode::parse(None).unwrap(), KicadVerifyMode::Off);
        assert_eq!(
            KicadVerifyMode::parse(Some("")).unwrap(),
            KicadVerifyMode::Off
        );
        assert_eq!(
            KicadVerifyMode::parse(Some("   ")).unwrap(),
            KicadVerifyMode::Off
        );
        assert_eq!(
            KicadVerifyMode::parse(Some("off")).unwrap(),
            KicadVerifyMode::Off
        );
        assert_eq!(
            KicadVerifyMode::parse(Some("OFF")).unwrap(),
            KicadVerifyMode::Off
        );
        assert_eq!(
            KicadVerifyMode::parse(Some("auto")).unwrap(),
            KicadVerifyMode::Auto
        );
        assert_eq!(
            KicadVerifyMode::parse(Some("Auto")).unwrap(),
            KicadVerifyMode::Auto
        );
        assert_eq!(
            KicadVerifyMode::parse(Some("required")).unwrap(),
            KicadVerifyMode::Required
        );
        assert_eq!(
            KicadVerifyMode::parse(Some(" REQUIRED ")).unwrap(),
            KicadVerifyMode::Required
        );

        let err = KicadVerifyMode::parse(Some("yes")).unwrap_err();
        assert!(matches!(err, KicadCliError::InvalidVerifyMode(_)));
    }

    #[test]
    fn for_mode_respects_off_auto_required_semantics() {
        assert_eq!(
            KicadCli::for_mode_with(KicadVerifyMode::Off, || panic!("must not discover in Off"))
                .unwrap(),
            None
        );
        assert_eq!(
            KicadCli::for_mode_with(KicadVerifyMode::Auto, || None).unwrap(),
            None
        );
        assert_eq!(
            KicadCli::for_mode_with(KicadVerifyMode::Auto, || Some(PathBuf::from("/bin/kc")))
                .unwrap(),
            Some(KicadCli::new(PathBuf::from("/bin/kc")))
        );
        let err = KicadCli::for_mode_with(KicadVerifyMode::Required, || None).unwrap_err();
        assert!(matches!(err, KicadCliError::NotFound { .. }));
        assert!(err.to_string().contains("PCB_KICAD_VERIFY=required"));
    }

    #[test]
    fn resolve_kicad_cli_precedence_env_then_path_then_macos_fallback() {
        let tmp = tempfile::tempdir().unwrap();
        let env_bin = tmp.path().join("env-kicad-cli");
        let path_dir = tmp.path().join("bin");
        fs::create_dir_all(&path_dir).unwrap();
        let bin_name = if cfg!(windows) {
            "kicad-cli.exe"
        } else {
            "kicad-cli"
        };
        let path_bin = path_dir.join(bin_name);
        let macos_bin = tmp.path().join("macos-kicad-cli");
        fs::write(&env_bin, b"").unwrap();
        fs::write(&path_bin, b"").unwrap();
        fs::write(&macos_bin, b"").unwrap();

        // 1. PCB_KICAD_CLI wins over PATH and macOS fallback.
        let found = resolve_kicad_cli_from(
            Some(env_bin.as_os_str()),
            Some(path_dir.as_os_str()),
            Some(&macos_bin),
        );
        assert_eq!(found, Some(env_bin.clone()));

        // Missing explicit PCB_KICAD_CLI fails closed (does not silently fall through).
        let missing_override = tmp.path().join("does-not-exist");
        assert_eq!(
            resolve_kicad_cli_from(
                Some(missing_override.as_os_str()),
                Some(path_dir.as_os_str()),
                Some(&macos_bin),
            ),
            None
        );

        // 2. Empty/whitespace PCB_KICAD_CLI falls through to PATH.
        let found_path = resolve_kicad_cli_from(
            Some(OsStr::new("   ")),
            Some(path_dir.as_os_str()),
            Some(&macos_bin),
        );
        assert_eq!(found_path, Some(path_bin));

        // 3. When PATH has no kicad-cli, falls back to macOS app bundle path.
        let empty_path_dir = tmp.path().join("empty_bin");
        fs::create_dir_all(&empty_path_dir).unwrap();
        let found_macos =
            resolve_kicad_cli_from(None, Some(empty_path_dir.as_os_str()), Some(&macos_bin));
        assert_eq!(found_macos, Some(macos_bin));

        // 4. Returns None when nothing exists.
        assert_eq!(
            resolve_kicad_cli_from(
                None,
                Some(empty_path_dir.as_os_str()),
                Some(&missing_override),
            ),
            None
        );
    }

    #[test]
    fn parse_drc_report_json_gates_on_errors_unconnected_and_parity_only() {
        // Warnings-only report passes error-only gate.
        let warnings_only = r#"{
            "coordinate_units": "mm",
            "kicad_version": "10.0.1",
            "source": "sample_breakout.kicad_pcb",
            "schematic_parity": [],
            "unconnected_items": [],
            "violations": [
                {
                    "type": "silk_over_copper",
                    "severity": "warning",
                    "description": "Silkscreen clipped by solder mask",
                    "items": []
                }
            ]
        }"#;
        let report = parse_drc_report_json(warnings_only, false).unwrap();
        assert_eq!(report.error_count(), 0);
        assert_eq!(report.warning_count(), 1);
        assert!(!report.schematic_parity_checked);
        assert!(report.is_clean());

        // Error-severity violation fails gate.
        let with_error = r#"{
            "kicad_version": "10.0.1",
            "source": "board.kicad_pcb",
            "schematic_parity": [],
            "unconnected_items": [],
            "violations": [
                {
                    "type": "clearance",
                    "severity": "error",
                    "description": "Clearance violation",
                    "items": []
                }
            ]
        }"#;
        let err_report = parse_drc_report_json(with_error, true).unwrap();
        assert_eq!(err_report.error_count(), 1);
        assert!(err_report.schematic_parity_checked);
        assert!(!err_report.is_clean());

        // Non-empty unconnected_items fails gate.
        let with_unconnected = r#"{
            "kicad_version": "10.0.1",
            "source": "board.kicad_pcb",
            "schematic_parity": [],
            "unconnected_items": [
                {
                    "type": "unconnected_items",
                    "severity": "error",
                    "description": "Missing connection",
                    "items": []
                }
            ],
            "violations": []
        }"#;
        assert!(
            !parse_drc_report_json(with_unconnected, false)
                .unwrap()
                .is_clean()
        );

        // Non-empty schematic_parity fails gate.
        let with_parity = r#"{
            "kicad_version": "10.0.1",
            "source": "board.kicad_pcb",
            "schematic_parity": [
                {
                    "type": "missing_footprint",
                    "severity": "warning",
                    "description": "Missing footprint R1",
                    "items": []
                }
            ],
            "unconnected_items": [],
            "violations": []
        }"#;
        assert!(!parse_drc_report_json(with_parity, true).unwrap().is_clean());
    }

    #[test]
    fn stage_exported_pcb_writes_board_and_copies_sibling_project_and_schematic() {
        let tmp = tempfile::tempdir().unwrap();
        let src_dir = tmp.path().join("src");
        let dst_dir = tmp.path().join("dst");
        fs::create_dir_all(&src_dir).unwrap();

        let src_pcb = src_dir.join("demo.kicad_pcb");
        fs::write(&src_pcb, "(kicad_pcb old)").unwrap();
        fs::write(src_dir.join("demo.kicad_pro"), "{}").unwrap();
        fs::write(src_dir.join("demo.kicad_sch"), "(kicad_sch)").unwrap();

        let staged = stage_exported_pcb(&src_pcb, "(kicad_pcb new)", &dst_dir).unwrap();
        assert_eq!(staged, dst_dir.join("demo.kicad_pcb"));
        assert_eq!(fs::read_to_string(&staged).unwrap(), "(kicad_pcb new)");
        assert_eq!(
            fs::read_to_string(dst_dir.join("demo.kicad_pro")).unwrap(),
            "{}"
        );
        assert_eq!(
            fs::read_to_string(dst_dir.join("demo.kicad_sch")).unwrap(),
            "(kicad_sch)"
        );
    }

    #[test]
    fn kicad_cli_error_io_preserves_source_and_error_kind() {
        use std::error::Error as _;

        let tmp = tempfile::tempdir().unwrap();
        let dst_dir = tmp.path().join("dst");

        // 1. Missing source PCB propagates OS io::Error with ErrorKind::NotFound.
        let missing_src = tmp.path().join("missing.kicad_pcb");
        let err = stage_source_pcb(&missing_src, &dst_dir)
            .expect_err("missing source pcb must return KicadCliError::Io");
        assert!(matches!(err, KicadCliError::Io { .. }));
        let io_source = err
            .source()
            .expect("KicadCliError::Io must expose Error::source()")
            .downcast_ref::<std::io::Error>()
            .expect("KicadCliError::Io source must downcast to std::io::Error");
        assert_eq!(io_source.kind(), std::io::ErrorKind::NotFound);
        assert!(
            err.to_string().contains("failed to copy source pcb")
                && err.to_string().contains(&io_source.to_string()),
            "Display should format as '{{context}}: {{source}}', got: {err}"
        );

        // 2. Path with no file_name() synthesizes io::ErrorKind::InvalidInput.
        let root_err = stage_source_pcb(Path::new("/"), &dst_dir)
            .expect_err("path without file_name() must return KicadCliError::Io");
        assert!(matches!(root_err, KicadCliError::Io { .. }));
        let invalid_source = root_err
            .source()
            .expect("missing file_name() error must expose Error::source()")
            .downcast_ref::<std::io::Error>()
            .expect("missing file_name() source must downcast to std::io::Error");
        assert_eq!(invalid_source.kind(), std::io::ErrorKind::InvalidInput);
        assert_eq!(invalid_source.to_string(), "missing file name");
        assert_eq!(
            root_err.to_string(),
            "invalid source pcb path /: missing file name"
        );

        // 3. Non-Io variants return None from Error::source().
        let mode_err = KicadCliError::InvalidVerifyMode("bogus".to_string());
        assert!(mode_err.source().is_none());
        let not_found_err = KicadCliError::NotFound {
            message: "missing".to_string(),
        };
        assert!(not_found_err.source().is_none());
        let report_err = KicadCliError::InvalidReport {
            path: PathBuf::from("drc.json"),
            message: "bad json".to_string(),
        };
        assert!(report_err.source().is_none());
    }
}
