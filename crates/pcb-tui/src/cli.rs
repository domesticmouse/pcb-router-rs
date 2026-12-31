//! Flat `clap` v4 CLI parser and board/fixture target resolution for `pcb-tui`.

use std::ffi::OsString;
use std::path::{Path, PathBuf};

use clap::{Parser, ValueEnum};
use pcb_workbench::platform::{FixtureSummary, list_fixtures_in, resolve_fixtures_dir};
use pcb_workbench::state::EngineMode;

/// Default repository fixture loaded when neither `[BOARD]` nor `--fixture` is supplied.
pub const DEFAULT_FIXTURE_ID: &str = "sample_breakout";

/// Command-line interface for `pcb-tui`.
#[derive(Parser, Debug, Clone, PartialEq, Eq)]
#[command(
    name = "pcb-tui",
    version,
    about = "Interactive terminal PCB viewer and live routing workbench"
)]
pub struct Cli {
    /// Path to a local `.kicad_pcb` file (automatically loads sibling `.kicad_pro` when present).
    #[arg(value_name = "BOARD", conflicts_with = "fixture")]
    pub board: Option<PathBuf>,

    /// Load a named fixture from the KiCad fixtures directory.
    #[arg(
        short = 'f',
        long = "fixture",
        value_name = "ID",
        conflicts_with = "board"
    )]
    pub fixture: Option<String>,

    /// Override the KiCad fixtures directory (defaults to repository `fixtures/kicad`).
    #[arg(long = "fixtures-dir", value_name = "DIR", env = "PCB_FIXTURES_DIR")]
    pub fixtures_dir: Option<PathBuf>,

    /// Initial inspection or routing engine mode.
    #[arg(short = 'm', long = "mode", value_enum, default_value_t = CliMode::Reference)]
    pub mode: CliMode,

    /// Print available fixtures from the fixtures manifest to stdout and exit without touching the TTY.
    #[arg(long = "list-fixtures")]
    pub list_fixtures: bool,

    /// Probe terminal Kitty TGP / tmux passthrough readiness and print a diagnostic report.
    #[arg(long = "check-terminal")]
    pub check_terminal: bool,
}

impl Cli {
    /// Parse CLI arguments from an explicit iterator (used by tests and `main`).
    pub fn try_parse_args<I, T>(args: I) -> Result<Self, clap::Error>
    where
        I: IntoIterator<Item = T>,
        T: Into<OsString> + Clone,
    {
        Self::try_parse_from(args)
    }

    /// Resolve the effective fixtures directory (`--fixtures-dir` / `PCB_FIXTURES_DIR` / default).
    #[must_use]
    pub fn effective_fixtures_dir(&self) -> PathBuf {
        resolve_fixtures_dir(self.fixtures_dir.as_deref().map(Path::as_os_str))
    }
}

/// CLI-facing engine mode enum supporting short names and `web/`/`pcb-bench` aliases.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, ValueEnum)]
pub enum CliMode {
    /// Read-only view of pre-existing KiCad routed copper.
    #[default]
    #[value(name = "reference", alias = "kicad-reference")]
    Reference,
    /// `PourPipeline<GridRouter>` live routing with timeline recording.
    #[value(name = "grid", alias = "grid-pathfinder")]
    Grid,
    /// `PourPipeline<ShapeRouter>` live routing with timeline recording.
    #[value(name = "shape", alias = "shape-pathfinder")]
    Shape,
}

impl From<CliMode> for EngineMode {
    fn from(mode: CliMode) -> Self {
        match mode {
            CliMode::Reference => Self::KiCadReference,
            CliMode::Grid => Self::GridRouter,
            CliMode::Shape => Self::ShapeRouter,
        }
    }
}

/// Resolved startup target selected from CLI flags and available fixtures.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum BoardTarget {
    /// Standalone local `.kicad_pcb` file path.
    LocalFile(PathBuf),
    /// Named repository fixture inside `fixtures_dir`.
    Fixture {
        /// Directory containing `manifest.json` and fixture files.
        fixtures_dir: PathBuf,
        /// Manifest fixture identifier.
        id: String,
    },
}

/// Resolve the startup board target from parsed CLI options without touching the TTY.
///
/// - Positional `[BOARD]` resolves directly to [`BoardTarget::LocalFile`] without requiring any
///   fixtures directory.
/// - `-f`/`--fixture <ID>` validates `<ID>` against `<fixtures_dir>/manifest.json` and suggests
///   `--list-fixtures` if unknown.
/// - Default boot selects `sample_breakout` if present (otherwise the first alphabetical fixture),
///   returning a clean usage hint if invoked outside the repository without fixtures.
pub fn resolve_board_target(cli: &Cli) -> Result<BoardTarget, String> {
    if let Some(board_path) = &cli.board {
        return Ok(BoardTarget::LocalFile(board_path.clone()));
    }

    let fixtures_dir = cli.effective_fixtures_dir();
    let fixtures = match list_fixtures_in(&fixtures_dir) {
        Ok(list) => list,
        Err(err) => {
            return Err(format!(
                "No KiCad fixtures found in {}: {err}\n\
                 Hint: pass a local board file (`pcb-tui path/to/board.kicad_pcb`), \
                 specify `--fixtures-dir <DIR>`, or set `PCB_FIXTURES_DIR`.",
                fixtures_dir.display()
            ));
        }
    };

    if let Some(requested) = &cli.fixture {
        if fixtures.iter().any(|f| f.id == *requested) {
            return Ok(BoardTarget::Fixture {
                fixtures_dir,
                id: requested.clone(),
            });
        }
        return Err(format!(
            "Unknown fixture `{requested}` in {}.\n\
             Run `pcb-tui --list-fixtures` to see available fixtures.",
            fixtures_dir.display()
        ));
    }

    if let Some(default_fixture) = fixtures.iter().find(|f| f.id == DEFAULT_FIXTURE_ID) {
        return Ok(BoardTarget::Fixture {
            fixtures_dir,
            id: default_fixture.id.clone(),
        });
    }

    if let Some(first) = fixtures.first() {
        return Ok(BoardTarget::Fixture {
            fixtures_dir,
            id: first.id.clone(),
        });
    }

    Err(format!(
        "Fixtures manifest in {} contains no fixtures.\n\
         Hint: pass a local board file (`pcb-tui path/to/board.kicad_pcb`) or specify `--fixtures-dir <DIR>`.",
        fixtures_dir.display()
    ))
}

/// Format manifest fixtures for `--list-fixtures` stdout output.
#[must_use]
pub fn format_fixture_list(fixtures: &[FixtureSummary]) -> String {
    let mut out = String::new();
    for f in fixtures {
        out.push_str(&f.id);
        out.push('\n');
    }
    out
}

#[cfg(test)]
mod tests {
    use std::fs;

    use super::*;

    fn parse(args: &[&str]) -> Result<Cli, clap::Error> {
        let mut full = vec!["pcb-tui"];
        full.extend_from_slice(args);
        Cli::try_parse_args(full)
    }

    #[test]
    fn cli_defaults_to_reference_mode_with_no_board_or_fixture() {
        let cli = parse(&[]).expect("empty args should parse");
        assert_eq!(cli.board, None);
        assert_eq!(cli.fixture, None);
        assert_eq!(cli.mode, CliMode::Reference);
        assert_eq!(EngineMode::from(cli.mode), EngineMode::KiCadReference);
        assert!(!cli.list_fixtures);
        assert!(!cli.check_terminal);
    }

    #[test]
    fn cli_accepts_positional_board_and_rejects_mutual_exclusion_with_fixture() {
        let cli = parse(&["path/to/board.kicad_pcb"]).expect("positional board should parse");
        assert_eq!(cli.board, Some(PathBuf::from("path/to/board.kicad_pcb")));
        assert_eq!(cli.fixture, None);

        let err = parse(&["path/to/board.kicad_pcb", "--fixture", "kick_drum"])
            .expect_err("BOARD and --fixture must be mutually exclusive");
        assert_eq!(err.kind(), clap::error::ErrorKind::ArgumentConflict);

        let err_short = parse(&["path/to/board.kicad_pcb", "-f", "kick_drum"])
            .expect_err("BOARD and -f must be mutually exclusive");
        assert_eq!(err_short.kind(), clap::error::ErrorKind::ArgumentConflict);
    }

    #[test]
    fn cli_parses_all_mode_names_and_web_bench_aliases() {
        let cases = [
            ("reference", CliMode::Reference, EngineMode::KiCadReference),
            (
                "kicad-reference",
                CliMode::Reference,
                EngineMode::KiCadReference,
            ),
            ("grid", CliMode::Grid, EngineMode::GridRouter),
            ("grid-pathfinder", CliMode::Grid, EngineMode::GridRouter),
            ("shape", CliMode::Shape, EngineMode::ShapeRouter),
            ("shape-pathfinder", CliMode::Shape, EngineMode::ShapeRouter),
        ];

        for (raw, expected_cli, expected_engine) in cases {
            let cli = parse(&["-m", raw]).unwrap_or_else(|e| panic!("mode `{raw}` failed: {e}"));
            assert_eq!(cli.mode, expected_cli);
            assert_eq!(EngineMode::from(cli.mode), expected_engine);
        }

        let err = parse(&["--mode", "invalid-router"]).expect_err("unknown mode must fail");
        assert_eq!(err.kind(), clap::error::ErrorKind::InvalidValue);
    }

    #[test]
    fn cli_parses_list_fixtures_check_terminal_and_fixtures_dir() {
        let cli = parse(&[
            "--fixtures-dir",
            "/tmp/my-fixtures",
            "--list-fixtures",
            "--check-terminal",
        ])
        .expect("flags should parse");
        assert_eq!(cli.fixtures_dir, Some(PathBuf::from("/tmp/my-fixtures")));
        assert!(cli.list_fixtures);
        assert!(cli.check_terminal);
        assert_eq!(
            cli.effective_fixtures_dir(),
            PathBuf::from("/tmp/my-fixtures")
        );
    }

    #[test]
    fn resolve_board_target_prefers_local_file_without_fixtures_dir() {
        let dir = tempfile::TempDir::new().expect("tempdir");
        let cli = Cli {
            board: Some(PathBuf::from("/tmp/custom.kicad_pcb")),
            fixture: None,
            fixtures_dir: Some(dir.path().to_path_buf()),
            mode: CliMode::Reference,
            list_fixtures: false,
            check_terminal: false,
        };
        assert_eq!(
            resolve_board_target(&cli).expect("local board should resolve without manifest"),
            BoardTarget::LocalFile(PathBuf::from("/tmp/custom.kicad_pcb"))
        );
    }

    #[test]
    fn resolve_board_target_selects_sample_breakout_or_first_alphabetical() {
        // Repo fixtures contain sample_breakout.
        let cli = Cli {
            board: None,
            fixture: None,
            fixtures_dir: None,
            mode: CliMode::Reference,
            list_fixtures: false,
            check_terminal: false,
        };
        let target = resolve_board_target(&cli).expect("repo default fixture should resolve");
        match target {
            BoardTarget::Fixture { id, .. } => assert_eq!(id, DEFAULT_FIXTURE_ID),
            BoardTarget::LocalFile(p) => panic!("expected fixture, got local file {p:?}"),
        }

        // Custom fixtures directory without sample_breakout falls back to first alphabetical id.
        let dir = tempfile::TempDir::new().expect("tempdir");
        fs::write(dir.path().join("zeta_board.kicad_pcb"), "").expect("write zeta");
        fs::write(dir.path().join("alpha_board.kicad_pcb"), "").expect("write alpha");
        fs::write(
            dir.path().join("manifest.json"),
            r#"{
                "fixtures": {
                    "zeta_board": { "description": "Zeta" },
                    "alpha_board": { "description": "Alpha" }
                }
            }"#,
        )
        .expect("write manifest");

        let custom_cli = Cli {
            board: None,
            fixture: None,
            fixtures_dir: Some(dir.path().to_path_buf()),
            mode: CliMode::Reference,
            list_fixtures: false,
            check_terminal: false,
        };
        assert_eq!(
            resolve_board_target(&custom_cli).expect("fallback fixture should resolve"),
            BoardTarget::Fixture {
                fixtures_dir: dir.path().to_path_buf(),
                id: "alpha_board".to_string(),
            }
        );
    }

    #[test]
    fn resolve_board_target_reports_usage_hint_outside_repo_and_for_unknown_fixture() {
        let empty_dir = tempfile::TempDir::new().expect("tempdir");
        let missing_cli = Cli {
            board: None,
            fixture: None,
            fixtures_dir: Some(empty_dir.path().to_path_buf()),
            mode: CliMode::Reference,
            list_fixtures: false,
            check_terminal: false,
        };
        let err = resolve_board_target(&missing_cli).expect_err("missing manifest must error");
        assert!(err.contains("path/to/board.kicad_pcb"), "got: {err}");
        assert!(err.contains("--fixtures-dir"), "got: {err}");
        assert!(err.contains("PCB_FIXTURES_DIR"), "got: {err}");

        let unknown_cli = Cli {
            board: None,
            fixture: Some("nonexistent_fixture".to_string()),
            fixtures_dir: None,
            mode: CliMode::Reference,
            list_fixtures: false,
            check_terminal: false,
        };
        let unknown_err =
            resolve_board_target(&unknown_cli).expect_err("unknown fixture must error");
        assert!(
            unknown_err.contains("nonexistent_fixture"),
            "got: {unknown_err}"
        );
        assert!(
            unknown_err.contains("--list-fixtures"),
            "got: {unknown_err}"
        );
    }

    #[test]
    fn format_fixture_list_outputs_one_id_per_line() {
        let list = vec![
            FixtureSummary {
                id: "alpha".to_string(),
                description: "Alpha board".to_string(),
            },
            FixtureSummary {
                id: "beta".to_string(),
                description: "Beta board".to_string(),
            },
        ];
        assert_eq!(format_fixture_list(&list), "alpha\nbeta\n");
    }
}
