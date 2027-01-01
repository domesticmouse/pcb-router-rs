use std::num::NonZeroUsize;
use std::path::PathBuf;
use std::process::Command;
use std::time::{SystemTime, UNIX_EPOCH};

use anyhow::{Context as _, Result};
use clap::Parser;
use pcb_harness::default_fixtures_dir;

pub(crate) const DEFAULT_REPO: &str = "domesticmouse/pcb-router-rs";

fn parse_non_empty_string(s: &str) -> std::result::Result<String, String> {
    if s.trim().is_empty() {
        Err("value must be non-empty".to_string())
    } else {
        Ok(s.to_string())
    }
}

fn parse_non_empty_path(s: &str) -> std::result::Result<PathBuf, String> {
    if s.trim().is_empty() {
        Err("path must be non-empty".to_string())
    } else {
        Ok(PathBuf::from(s))
    }
}

#[derive(Debug, PartialEq, Eq, Parser)]
#[command(
    name = "pcb-bench",
    about = "Generates the static HTML/SVG/JSON routing evidence dashboard for GitHub Pages."
)]
pub(crate) struct CliArgs {
    /// Output directory for the generated dashboard site.
    #[arg(
        long = "out",
        value_name = "DIR",
        default_value = "target/pcb-pages",
        value_parser = parse_non_empty_path,
    )]
    pub(crate) out_dir: PathBuf,

    /// Directory containing KiCad `.kicad_pcb` benchmark fixtures.
    #[arg(
        long = "fixtures",
        value_name = "DIR",
        value_parser = parse_non_empty_path,
        conflicts_with = "no_fixtures",
    )]
    pub(crate) fixtures: Option<PathBuf>,

    /// Skip KiCad `.kicad_pcb` fixture benchmarks.
    #[arg(long, conflicts_with_all = ["fixtures", "fixture_filters", "export_kicad"])]
    pub(crate) no_fixtures: bool,

    /// Export routed KiCad fixture solutions as `<DIR>/<engine>/<fixture>.kicad_pcb`
    /// (plus sibling `.kicad_pro` when present).
    #[arg(
        long = "export-kicad",
        value_name = "DIR",
        value_parser = parse_non_empty_path,
        conflicts_with = "no_fixtures",
    )]
    pub(crate) export_kicad: Option<PathBuf>,

    /// Opt-in: serialize poured copper zone fills (`FilledZone`) directly into exported
    /// `.kicad_pcb` files instead of stripping fills for KiCad refill.
    #[arg(long = "export-kicad-fills", requires = "export_kicad")]
    pub(crate) export_kicad_fills: bool,

    /// Run only the specified KiCad fixture ID(s) (repeatable).
    #[arg(
        long = "fixture",
        value_name = "ID",
        value_parser = parse_non_empty_string,
        conflicts_with = "no_fixtures",
    )]
    pub(crate) fixture_filters: Vec<String>,

    /// Run only the specified routing engine(s) (repeatable; defaults to all registered engines).
    #[arg(
        long = "engine",
        value_name = "NAME",
        value_parser = parse_non_empty_string,
    )]
    pub(crate) engine_filters: Vec<String>,

    /// Skip built-in synthetic routing scenarios.
    #[arg(long)]
    pub(crate) no_scenarios: bool,

    /// Skip writing SVG board renders and omit SVG links from outputs.
    #[arg(long)]
    pub(crate) no_svg: bool,

    /// Run registered routers without the copper pour pipeline.
    #[arg(long, conflicts_with_all = ["emi_stitch", "no_emi_stitch", "pour_config"])]
    pub(crate) no_pour: bool,

    /// Enable full recommended EMI stitching (adds Via Fence and periodic grid on top of default
    /// Return-Path Vias and sparse-board stitching floor; overrides any `--pour-config` `emi` block).
    #[arg(long, conflicts_with_all = ["no_pour", "no_emi_stitch"])]
    pub(crate) emi_stitch: bool,

    /// Disable all Stage 3b EMI stitching passes (overrides default Return-Path Vias, sparse-board
    /// stitching floor, and any `--pour-config` `emi` block).
    #[arg(long, conflicts_with_all = ["emi_stitch", "no_pour"])]
    pub(crate) no_emi_stitch: bool,

    /// Path to a JSON file overriding `PourPipelineConfig`.
    #[arg(
        long,
        value_name = "PATH",
        value_parser = parse_non_empty_path,
        conflicts_with = "no_pour",
    )]
    pub(crate) pour_config: Option<PathBuf>,

    /// Git commit SHA recorded in the dashboard metadata.
    #[arg(long, env = "GITHUB_SHA", value_name = "SHA")]
    pub(crate) commit: Option<String>,

    /// Git branch or tag name recorded in the dashboard metadata.
    #[arg(long = "ref", env = "GITHUB_REF_NAME", value_name = "REF")]
    pub(crate) git_ref: Option<String>,

    /// GitHub `owner/name` repository slug recorded in the dashboard metadata.
    #[arg(long, env = "GITHUB_REPOSITORY", value_name = "OWNER/REPO")]
    pub(crate) repo: Option<String>,

    /// Explicit Unix timestamp in seconds (overrides `SOURCE_DATE_EPOCH` and wall-clock time).
    #[arg(long, value_name = "UNIX_SECS")]
    pub(crate) timestamp: Option<i64>,

    /// Exit non-zero if any non-baseline engine fails DRC, pour-scenario warning checks, or fixture expectations.
    #[arg(long)]
    pub(crate) strict: bool,

    /// Worker threads per suite: `0` = auto (all CPUs), `1` = strictly serial, `N > 1` = N-thread pool.
    #[arg(
        short = 'j',
        long,
        value_name = "N",
        default_value_t = 1,
        conflicts_with = "serial"
    )]
    pub(crate) jobs: usize,

    /// Force strictly serial execution (equivalent to `--jobs 1`).
    #[arg(long, conflicts_with = "jobs")]
    pub(crate) serial: bool,
}

impl CliArgs {
    pub(crate) fn resolve_git_metadata(&mut self) {
        self.resolve_git_metadata_with(detect_git_sha, detect_git_branch);
    }

    pub(crate) fn resolve_git_metadata_with(
        &mut self,
        detect_sha: impl FnOnce() -> String,
        detect_branch: impl FnOnce() -> String,
    ) {
        if self.commit.as_deref().is_none_or(str::is_empty) {
            self.commit = Some(detect_sha());
        }
        if self.git_ref.as_deref().is_none_or(str::is_empty) {
            self.git_ref = Some(detect_branch());
        }
        if self.repo.as_deref().is_none_or(str::is_empty) {
            self.repo = Some(DEFAULT_REPO.to_string());
        }
    }

    pub(crate) fn commit(&self) -> &str {
        self.commit.as_deref().unwrap_or("")
    }

    pub(crate) fn git_ref(&self) -> &str {
        self.git_ref.as_deref().unwrap_or("")
    }

    pub(crate) fn repo(&self) -> &str {
        self.repo.as_deref().unwrap_or("")
    }

    pub(crate) fn run_scenarios(&self) -> bool {
        !self.no_scenarios
    }

    pub(crate) fn write_svgs(&self) -> bool {
        !self.no_svg
    }

    pub(crate) fn fixtures_dir(&self) -> Option<PathBuf> {
        if self.no_fixtures {
            None
        } else {
            Some(self.fixtures.clone().unwrap_or_else(default_fixtures_dir))
        }
    }

    pub(crate) fn effective_jobs(&self) -> Option<NonZeroUsize> {
        if self.serial {
            NonZeroUsize::new(1)
        } else {
            NonZeroUsize::new(self.jobs)
        }
    }
}

fn detect_git_sha() -> String {
    Command::new("git")
        .args(["rev-parse", "HEAD"])
        .output()
        .ok()
        .filter(|o| o.status.success())
        .and_then(|o| String::from_utf8(o.stdout).ok())
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "local".to_string())
}

fn detect_git_branch() -> String {
    Command::new("git")
        .args(["rev-parse", "--abbrev-ref", "HEAD"])
        .output()
        .ok()
        .filter(|o| o.status.success())
        .and_then(|o| String::from_utf8(o.stdout).ok())
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "local".to_string())
}

pub(crate) fn format_unix_timestamp(secs: i64) -> String {
    // Format Unix epoch seconds as UTC ISO-8601 (YYYY-MM-DDTHH:MM:SSZ) without external crates.
    let days = secs.div_euclid(86_400);
    let rem = secs.rem_euclid(86_400);
    let hour = rem / 3600;
    let min = (rem % 3600) / 60;
    let sec = rem % 60;

    // Howard Hinnant's civil-from-days algorithm.
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe as i64 + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = if m <= 2 { y + 1 } else { y };
    format!("{y:04}-{m:02}-{d:02}T{hour:02}:{min:02}:{sec:02}Z")
}

pub(crate) fn current_unix_timestamp() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0)
}

/// Resolve the build timestamp in Unix seconds with precedence:
/// `--timestamp <unix_secs>` -> `SOURCE_DATE_EPOCH` -> `now()` (`SystemTime::now()`).
pub(crate) fn resolve_build_timestamp(
    cli_timestamp: Option<i64>,
    source_date_epoch: Option<&str>,
    now: impl FnOnce() -> i64,
) -> Result<i64> {
    if let Some(secs) = cli_timestamp {
        return Ok(secs);
    }
    if let Some(raw) = source_date_epoch {
        let trimmed = raw.trim();
        if !trimmed.is_empty() {
            let secs = trimmed.parse::<i64>().with_context(|| {
                format!("invalid SOURCE_DATE_EPOCH value {raw:?}: expected integer Unix seconds")
            })?;
            return Ok(secs);
        }
    }
    Ok(now())
}

/// Parse CLI arguments in tests with all `Arg::env` bindings stripped so ambient CI
/// `GITHUB_*` environment variables cannot leak into unit tests.
#[cfg(test)]
pub(crate) fn parse_args_from<I, S>(iter: I) -> std::result::Result<CliArgs, clap::Error>
where
    I: IntoIterator<Item = S>,
    S: Into<std::ffi::OsString> + Clone,
{
    use clap::{CommandFactory as _, FromArgMatches as _};
    use std::ffi::OsString;

    let argv = std::iter::once(OsString::from("pcb-bench")).chain(iter.into_iter().map(Into::into));
    let cmd = CliArgs::command().mut_args(|arg| arg.env(None::<&str>));
    let matches = cmd.try_get_matches_from(argv)?;
    CliArgs::from_arg_matches(&matches)
}

#[cfg(test)]
mod tests {
    use std::ffi::OsStr;

    use clap::CommandFactory as _;
    use clap::error::ErrorKind;

    use super::*;

    #[test]
    fn cli_command_debug_assert() {
        CliArgs::command().debug_assert();
    }

    #[test]
    fn cli_export_kicad_parses_and_conflicts_with_no_fixtures() {
        let args = parse_args_from(["--export-kicad", "target/kicad-export"]).unwrap();
        assert_eq!(
            args.export_kicad,
            Some(PathBuf::from("target/kicad-export"))
        );
        assert!(!args.export_kicad_fills);

        let with_fills = parse_args_from([
            "--export-kicad",
            "target/kicad-export",
            "--export-kicad-fills",
        ])
        .unwrap();
        assert!(with_fills.export_kicad_fills);

        let err = parse_args_from(["--export-kicad-fills"]).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::MissingRequiredArgument);

        let err = parse_args_from(["--export-kicad", "target/kicad-export", "--no-fixtures"])
            .unwrap_err();
        assert_eq!(err.kind(), ErrorKind::ArgumentConflict);

        let err = parse_args_from(["--export-kicad", "   "]).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::ValueValidation);
    }

    #[test]
    fn format_unix_timestamp_handles_epoch_leaps_and_centuries() {
        // Unix epoch and pre-epoch negative second
        assert_eq!(format_unix_timestamp(0), "1970-01-01T00:00:00Z");
        assert_eq!(format_unix_timestamp(-1), "1969-12-31T23:59:59Z");

        // 400-year leap day (2000 is a leap year)
        assert_eq!(format_unix_timestamp(951_782_400), "2000-02-29T00:00:00Z");

        // Ordinary leap year (2024-02-29)
        assert_eq!(format_unix_timestamp(1_709_210_096), "2024-02-29T12:34:56Z");

        // Non-leap year boundary (2025-02-28 -> 2025-03-01)
        assert_eq!(format_unix_timestamp(1_740_787_199), "2025-02-28T23:59:59Z");
        assert_eq!(format_unix_timestamp(1_740_787_200), "2025-03-01T00:00:00Z");

        // Century non-leap year boundary (2100 is not a leap year)
        assert_eq!(format_unix_timestamp(4_107_542_399), "2100-02-28T23:59:59Z");
        assert_eq!(format_unix_timestamp(4_107_542_400), "2100-03-01T00:00:00Z");

        // Typical recent timestamp
        assert_eq!(format_unix_timestamp(1_776_262_929), "2026-04-15T14:22:09Z");
    }

    #[test]
    fn parse_args_from_defaults_preserve_ci_behavior() {
        let args = parse_args_from::<[&str; 0], &str>([]).unwrap();
        assert_eq!(args.out_dir, PathBuf::from("target/pcb-pages"));
        assert_eq!(args.fixtures_dir(), Some(default_fixtures_dir()));
        assert!(args.fixture_filters.is_empty());
        assert!(args.engine_filters.is_empty());
        assert!(args.run_scenarios());
        assert!(args.write_svgs());
        assert!(!args.strict);
        assert_eq!(args.effective_jobs(), NonZeroUsize::new(1));
        assert!(args.commit.is_none());
        assert!(args.git_ref.is_none());
        assert!(args.repo.is_none());

        let ci_args = parse_args_from(["--out", "_site"]).unwrap();
        assert_eq!(ci_args.out_dir, PathBuf::from("_site"));
        assert_eq!(ci_args.fixtures_dir(), Some(default_fixtures_dir()));
        assert!(ci_args.fixture_filters.is_empty());
        assert!(ci_args.run_scenarios());
        assert!(ci_args.write_svgs());
        assert!(!ci_args.strict);
        assert_eq!(ci_args.effective_jobs(), NonZeroUsize::new(1));
    }

    #[test]
    fn parse_args_from_supports_single_and_repeatable_fixture_flags() {
        let single = parse_args_from(["--fixture", "sample_breakout"]).unwrap();
        assert_eq!(single.fixture_filters, vec!["sample_breakout"]);

        let multi = parse_args_from([
            "--no-scenarios",
            "--no-svg",
            "--fixture",
            "combined_unit",
            "--fixture",
            "drum_sequencer",
        ])
        .unwrap();
        assert!(!multi.run_scenarios());
        assert!(!multi.write_svgs());
        assert_eq!(
            multi.fixture_filters,
            vec!["combined_unit", "drum_sequencer"]
        );

        let custom_dir = parse_args_from(["--fixtures", "/tmp/custom-fixtures"]).unwrap();
        assert_eq!(
            custom_dir.fixtures_dir(),
            Some(PathBuf::from("/tmp/custom-fixtures"))
        );

        let no_fixtures = parse_args_from(["--no-fixtures"]).unwrap();
        assert_eq!(no_fixtures.fixtures_dir(), None);
    }

    #[test]
    fn parse_args_from_supports_no_scenarios_no_svg_and_help() {
        let args = parse_args_from(["--no-scenarios", "--no-svg", "--strict"]).unwrap();
        assert!(!args.run_scenarios());
        assert!(!args.write_svgs());
        assert!(args.strict);

        let help_long = parse_args_from(["--help"]).unwrap_err();
        assert_eq!(help_long.kind(), ErrorKind::DisplayHelp);

        let help_short = parse_args_from(["-h"]).unwrap_err();
        assert_eq!(help_short.kind(), ErrorKind::DisplayHelp);
    }

    #[test]
    fn parse_args_from_rejects_missing_or_conflicting_fixture_flags() {
        let missing = parse_args_from(["--fixture"]).unwrap_err();
        assert_eq!(missing.kind(), ErrorKind::InvalidValue);
        assert!(
            missing.to_string().contains("--fixture"),
            "unexpected error: {missing}"
        );

        let empty = parse_args_from(["--fixture", ""]).unwrap_err();
        assert_eq!(empty.kind(), ErrorKind::ValueValidation);
        assert!(
            empty.to_string().contains("non-empty"),
            "unexpected error: {empty}"
        );

        let conflict =
            parse_args_from(["--no-fixtures", "--fixture", "sample_breakout"]).unwrap_err();
        assert_eq!(conflict.kind(), ErrorKind::ArgumentConflict);
        assert!(
            conflict.to_string().contains("--no-fixtures"),
            "unexpected error: {conflict}"
        );

        let dir_conflict =
            parse_args_from(["--no-fixtures", "--fixtures", "/tmp/kicad"]).unwrap_err();
        assert_eq!(dir_conflict.kind(), ErrorKind::ArgumentConflict);

        let unknown = parse_args_from(["--bogus"]).unwrap_err();
        assert_eq!(unknown.kind(), ErrorKind::UnknownArgument);
        assert!(
            unknown.to_string().contains("--bogus"),
            "unexpected error: {unknown}"
        );
    }

    #[test]
    fn parse_args_from_supports_jobs_and_serial_flags_and_rejects_conflicts() {
        let default_args = parse_args_from::<[&str; 0], &str>([]).unwrap();
        assert_eq!(default_args.jobs, 1);
        assert!(!default_args.serial);
        assert_eq!(default_args.effective_jobs(), NonZeroUsize::new(1));

        let auto_long = parse_args_from(["--jobs", "0"]).unwrap();
        assert_eq!(auto_long.effective_jobs(), None);

        let auto_short = parse_args_from(["-j", "0"]).unwrap();
        assert_eq!(auto_short.effective_jobs(), None);

        let one = parse_args_from(["--jobs", "1"]).unwrap();
        assert_eq!(one.effective_jobs(), NonZeroUsize::new(1));

        let four = parse_args_from(["-j", "4"]).unwrap();
        assert_eq!(four.effective_jobs(), NonZeroUsize::new(4));

        let serial = parse_args_from(["--serial"]).unwrap();
        assert!(serial.serial);
        assert_eq!(serial.effective_jobs(), NonZeroUsize::new(1));

        for conflict_argv in [
            ["--jobs", "4", "--serial"],
            ["-j", "0", "--serial"],
            ["--jobs", "1", "--serial"],
        ] {
            let err = parse_args_from(conflict_argv).unwrap_err();
            assert_eq!(err.kind(), ErrorKind::ArgumentConflict);
        }

        let neg = parse_args_from(["--jobs=-1"]).unwrap_err();
        assert_eq!(neg.kind(), ErrorKind::ValueValidation);

        let non_num = parse_args_from(["--jobs", "many"]).unwrap_err();
        assert_eq!(non_num.kind(), ErrorKind::ValueValidation);
    }

    #[test]
    fn cli_wires_github_env_vars_and_resolves_empty_or_missing_fallbacks() {
        let cmd = CliArgs::command();
        let env_for = |id: &str| {
            cmd.get_arguments()
                .find(|a| a.get_id() == id)
                .and_then(|a| a.get_env())
        };
        assert_eq!(env_for("commit"), Some(OsStr::new("GITHUB_SHA")));
        assert_eq!(env_for("git_ref"), Some(OsStr::new("GITHUB_REF_NAME")));
        assert_eq!(env_for("repo"), Some(OsStr::new("GITHUB_REPOSITORY")));

        // None values fall back to git detection / default repo.
        let mut none_args = parse_args_from::<[&str; 0], &str>([]).unwrap();
        none_args.resolve_git_metadata_with(|| "detected_sha".into(), || "detected_branch".into());
        assert_eq!(none_args.commit(), "detected_sha");
        assert_eq!(none_args.git_ref(), "detected_branch");
        assert_eq!(none_args.repo(), DEFAULT_REPO);

        // Empty-string values (e.g. `GITHUB_SHA=""` or `--commit ""`) also fall back.
        let mut empty_args = parse_args_from(["--commit", "", "--ref", "", "--repo", ""]).unwrap();
        assert_eq!(empty_args.commit.as_deref(), Some(""));
        assert_eq!(empty_args.git_ref.as_deref(), Some(""));
        assert_eq!(empty_args.repo.as_deref(), Some(""));
        empty_args.resolve_git_metadata_with(|| "fallback_sha".into(), || "fallback_branch".into());
        assert_eq!(empty_args.commit(), "fallback_sha");
        assert_eq!(empty_args.git_ref(), "fallback_branch");
        assert_eq!(empty_args.repo(), DEFAULT_REPO);

        // Non-empty explicit values are preserved without invoking fallbacks.
        let mut explicit = parse_args_from([
            "--commit",
            "deadbeef",
            "--ref",
            "release/v1",
            "--repo",
            "acme/pcb",
        ])
        .unwrap();
        explicit.resolve_git_metadata_with(
            || panic!("detect_sha should not be called when commit is non-empty"),
            || panic!("detect_branch should not be called when ref is non-empty"),
        );
        assert_eq!(explicit.commit(), "deadbeef");
        assert_eq!(explicit.git_ref(), "release/v1");
        assert_eq!(explicit.repo(), "acme/pcb");
    }

    #[test]
    fn parse_args_from_supports_pour_cli_switches_and_rejects_conflicts() {
        let def = parse_args_from::<[&str; 0], &str>([]).unwrap();
        assert!(!def.no_pour);
        assert!(!def.emi_stitch);
        assert!(!def.no_emi_stitch);
        assert!(def.pour_config.is_none());

        let no_pour = parse_args_from(["--no-pour"]).unwrap();
        assert!(no_pour.no_pour);

        let emi = parse_args_from(["--emi-stitch"]).unwrap();
        assert!(emi.emi_stitch);
        assert!(!emi.no_emi_stitch);

        let no_emi = parse_args_from(["--no-emi-stitch"]).unwrap();
        assert!(no_emi.no_emi_stitch);
        assert!(!no_emi.emi_stitch);

        let cfg = parse_args_from(["--pour-config", "pour.json"]).unwrap();
        assert_eq!(cfg.pour_config, Some(PathBuf::from("pour.json")));

        let both = parse_args_from(["--pour-config", "pour.json", "--emi-stitch"]).unwrap();
        assert!(both.emi_stitch);
        assert_eq!(both.pour_config, Some(PathBuf::from("pour.json")));

        let both_no_emi =
            parse_args_from(["--pour-config", "pour.json", "--no-emi-stitch"]).unwrap();
        assert!(both_no_emi.no_emi_stitch);
        assert_eq!(both_no_emi.pour_config, Some(PathBuf::from("pour.json")));

        let missing = parse_args_from(["--pour-config"]).unwrap_err();
        assert_eq!(missing.kind(), ErrorKind::InvalidValue);
        assert!(missing.to_string().contains("--pour-config"));

        let empty = parse_args_from(["--pour-config", ""]).unwrap_err();
        assert_eq!(empty.kind(), ErrorKind::ValueValidation);
        assert!(empty.to_string().contains("non-empty"));

        let conflict_emi = parse_args_from(["--no-pour", "--emi-stitch"]).unwrap_err();
        assert_eq!(conflict_emi.kind(), ErrorKind::ArgumentConflict);
        assert!(conflict_emi.to_string().contains("--no-pour"));

        let conflict_no_emi = parse_args_from(["--no-pour", "--no-emi-stitch"]).unwrap_err();
        assert_eq!(conflict_no_emi.kind(), ErrorKind::ArgumentConflict);
        assert!(conflict_no_emi.to_string().contains("--no-pour"));

        let conflict_emi_pair = parse_args_from(["--emi-stitch", "--no-emi-stitch"]).unwrap_err();
        assert_eq!(conflict_emi_pair.kind(), ErrorKind::ArgumentConflict);
        assert!(conflict_emi_pair.to_string().contains("--emi-stitch"));

        let conflict_cfg =
            parse_args_from(["--no-pour", "--pour-config", "pour.json"]).unwrap_err();
        assert_eq!(conflict_cfg.kind(), ErrorKind::ArgumentConflict);
        assert!(conflict_cfg.to_string().contains("--no-pour"));
    }

    #[test]
    fn resolve_build_timestamp_precedence_and_cli_parsing() {
        // 1. --timestamp overrides SOURCE_DATE_EPOCH and wall-clock time.
        assert_eq!(
            resolve_build_timestamp(Some(1_700_000_000), Some("not-a-number"), || 999).unwrap(),
            1_700_000_000
        );
        // 2. SOURCE_DATE_EPOCH overrides wall-clock time when --timestamp is absent.
        assert_eq!(
            resolve_build_timestamp(None, Some(" 1709210096 "), || 999).unwrap(),
            1_709_210_096
        );
        // 3. Empty or missing SOURCE_DATE_EPOCH falls back to SystemTime::now().
        assert_eq!(resolve_build_timestamp(None, None, || 42).unwrap(), 42);
        assert_eq!(resolve_build_timestamp(None, Some(""), || 42).unwrap(), 42);
        assert_eq!(
            resolve_build_timestamp(None, Some("   "), || 42).unwrap(),
            42
        );
        // 4. Malformed SOURCE_DATE_EPOCH fails closed.
        let err = resolve_build_timestamp(None, Some("bogus"), || 42).unwrap_err();
        assert!(
            err.to_string().contains("SOURCE_DATE_EPOCH"),
            "unexpected error: {err}"
        );

        // 5. CLI flag parsing for --timestamp and empty path rejection on --fixtures/--out.
        let args = parse_args_from(["--timestamp", "1709210096"]).unwrap();
        assert_eq!(args.timestamp, Some(1_709_210_096));
        assert_eq!(
            parse_args_from(["--fixtures", ""]).unwrap_err().kind(),
            ErrorKind::ValueValidation
        );
        assert_eq!(
            parse_args_from(["--out", "   "]).unwrap_err().kind(),
            ErrorKind::ValueValidation
        );
    }
}
