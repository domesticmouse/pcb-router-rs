//! Shared integration-test helpers for `kicad-cli` verification suites.

use std::path::Path;

use pcb_core::{Board, RoutingSolution};
use pcb_harness::kicad_cli::{KicadBoardVerification, KicadCli, stage_exported_pcb};
use pcb_io::{KicadExportOptions, KicadMetadata, export_kicad_pcb_str};

pub fn kicad_cli_or_skip() -> Option<KicadCli> {
    KicadCli::from_env().expect("invalid PCB_KICAD_VERIFY or missing kicad-cli")
}

pub fn export_stage_and_verify(
    cli: &KicadCli,
    pcb_path: &Path,
    source: &str,
    board: &Board,
    solution: &RoutingSolution,
    metadata: &KicadMetadata,
    label: &str,
) -> KicadBoardVerification {
    let exported = export_kicad_pcb_str(
        source,
        board,
        solution,
        metadata,
        &KicadExportOptions::default(),
    )
    .unwrap_or_else(|e| panic!("export failed for {label}: {e}"));
    let stage_dir = tempfile::tempdir().expect("tempdir for staged export");
    let staged_pcb = stage_exported_pcb(pcb_path, &exported, stage_dir.path())
        .unwrap_or_else(|e| panic!("staging failed for {label}: {e}"));
    cli.verify_board(&staged_pcb)
        .unwrap_or_else(|e| panic!("kicad-cli verify failed for {label}: {e}"))
}
