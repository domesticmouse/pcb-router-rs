//! Pure-Rust worker session state for `pcb-wasm` (no pour mesh caches retained).

#![forbid(unsafe_code)]

use pcb_core::{Board, RoutePhase, RoutingSolution};
use pcb_io::{KicadLoadOptions, parse_kicad_pcb_str};
use pcb_trace::TimelineStore;

use crate::encode::{DynamicFrameData, StaticBoardData, encode_dynamic_frame, encode_static_board};

/// Stateful session owned by the Web Worker's `WasmSession` handle.
///
/// Intentionally retains no pour mesh caches: reference and routed **Filled Copper Zones**
/// are triangulated on demand during [`Session::load_reference`] and frame encoding.
#[derive(Debug, Default)]
pub struct Session {
    board: Option<Board>,
    reference: Option<RoutingSolution>,
    timeline: Option<TimelineStore>,
    origin_nm: (i64, i64),
    active_run_id: u32,
}

impl Session {
    /// Construct an empty session with no loaded board.
    pub fn new() -> Self {
        Self::default()
    }

    /// Return the currently loaded [`Board`], if any.
    pub fn board(&self) -> Option<&Board> {
        self.board.as_ref()
    }

    /// Return the active board-center origin in nanometers `(cx_nm, cy_nm)`.
    pub fn origin_nm(&self) -> (i64, i64) {
        self.origin_nm
    }

    /// Return the currently active `run_id`.
    pub fn active_run_id(&self) -> u32 {
        self.active_run_id
    }

    /// Parse a KiCad `.kicad_pcb` (and optional `.kicad_pro`) document, compute the board-center
    /// `origin_nm`, store the parsed board and reference solution, and encode only the static
    /// board scene (skipping reference pour triangulation).
    ///
    /// If parsing fails, any previously loaded board remains untouched.
    ///
    /// # Errors
    /// Returns an error string if the `.kicad_pcb` or `.kicad_pro` input fails to parse or
    /// fails board validation.
    pub fn load_board(
        &mut self,
        pcb_text: &str,
        pro_text: Option<&str>,
    ) -> Result<StaticBoardData, String> {
        let loaded = parse_kicad_pcb_str(pcb_text, pro_text, &KicadLoadOptions::default())
            .map_err(|e| e.to_string())?;

        let center = loaded.board.outline.center();
        let origin_nm = (center.x.0, center.y.0);
        let static_scene = encode_static_board(&loaded.board, origin_nm);

        self.board = Some(loaded.board);
        self.reference = Some(loaded.reference);
        self.timeline = None;
        self.origin_nm = origin_nm;
        self.active_run_id = 0;

        Ok(static_scene)
    }

    /// Initialize [`TimelineStore::from_static_solution`] from the loaded board's reference
    /// copper and encode frame 0 (triangulating reference **Filled Copper Zones** on demand).
    ///
    /// # Errors
    /// Returns an error string if no board has been loaded via [`Session::load_board`].
    pub fn load_reference(&mut self, run_id: u32) -> Result<DynamicFrameData, String> {
        let (Some(board), Some(reference)) = (self.board.as_ref(), self.reference.as_ref()) else {
            return Err("no board loaded".to_string());
        };

        let store =
            TimelineStore::from_static_solution(board, reference, RoutePhase::SignalRouting);
        let snapshot = store.frame_at(0);
        let frame = encode_dynamic_frame(board, &snapshot, 0, self.origin_nm, None);

        self.timeline = Some(store);
        self.active_run_id = run_id;

        Ok(frame)
    }
}

#[cfg(test)]
mod tests {
    use std::fs;
    use std::path::PathBuf;

    use crate::encode::PourPayload;

    use super::*;

    fn fixture_path(name: &str) -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../fixtures/kicad")
            .join(name)
    }

    #[test]
    fn load_reference_before_load_board_returns_error() {
        let mut session = Session::new();
        let err = session.load_reference(1).unwrap_err();
        assert!(err.contains("no board loaded"));
    }

    #[test]
    fn load_board_with_and_without_kicad_pro_parses_kick_drum() {
        let pcb_text = fs::read_to_string(fixture_path("kick_drum.kicad_pcb")).unwrap();
        let pro_text = fs::read_to_string(fixture_path("kick_drum.kicad_pro")).unwrap();

        // 1. Without .kicad_pro
        let mut session = Session::new();
        let scene_no_pro = session.load_board(&pcb_text, None).unwrap();
        assert_eq!(scene_no_pro.layers.len(), 2);
        assert_eq!(scene_no_pro.layers[0].name, "F.Cu");
        assert_eq!(scene_no_pro.layers[0].color, "#ef4444");
        assert_eq!(scene_no_pro.layers[1].name, "B.Cu");
        assert_eq!(scene_no_pro.layers[1].color, "#3b82f6");
        assert!(scene_no_pro.substrate.index_count >= 6);
        assert!(scene_no_pro.outline_strokes.count >= 4);
        assert!(!scene_no_pro.smd_pads_by_layer.is_empty());
        assert!(scene_no_pro.tht_pads.count > 0);
        assert!(scene_no_pro.pad_drills.count > 0);
        let rules_no_pro = session.board().unwrap().rules;

        // 2. With .kicad_pro
        let scene_with_pro = session.load_board(&pcb_text, Some(&pro_text)).unwrap();
        assert_eq!(scene_with_pro.origin_nm, scene_no_pro.origin_nm);
        assert_eq!(scene_with_pro.outline_nm, scene_no_pro.outline_nm);
        assert_eq!(scene_with_pro.layers, scene_no_pro.layers);
        let rules_with_pro = session.board().unwrap().rules;
        assert!(rules_with_pro.clearance.0 > 0);
        assert!(rules_no_pro.clearance.0 > 0);
        // Verify a custom .kicad_pro design rule is actually parsed and applied.
        let custom_pro =
            r#"{"board":{"design_settings":{"rules":{"min_copper_edge_clearance":0.77}}}}"#;
        session.load_board(&pcb_text, Some(custom_pro)).unwrap();
        assert_eq!(
            session.board().unwrap().rules.edge_clearance,
            pcb_core::Nm::from_um(770)
        );
        // Reload with real kick_drum.kicad_pro before load_reference.
        session.load_board(&pcb_text, Some(&pro_text)).unwrap();

        // 3. load_reference produces frame 0 with tracks, vias, and triangulated pours.
        let ref_frame = session.load_reference(7).unwrap();
        assert_eq!(session.active_run_id(), 7);
        assert_eq!(ref_frame.frame_index, 0);
        assert!(!ref_frame.track_ranges.is_empty());
        assert!(!ref_frame.tracks_buffer.is_empty());
        assert!(ref_frame.via_outer_range.count > 0);
        assert_eq!(
            ref_frame.via_drill_range.count,
            ref_frame.via_outer_range.count
        );
        match &ref_frame.pours {
            PourPayload::Updated {
                vertices,
                indices,
                ranges,
            } => {
                assert!(!vertices.is_empty());
                assert!(!indices.is_empty());
                assert_eq!(indices.len() % 3, 0);
                assert!(!ranges.is_empty());
            }
            other => panic!("expected Updated pours for kick_drum reference, got {other:?}"),
        }
    }

    #[test]
    fn load_board_sample_breakout_includes_cutouts_and_keepouts() {
        let pcb_text = fs::read_to_string(fixture_path("sample_breakout.kicad_pcb")).unwrap();
        let mut session = Session::new();

        let scene = session.load_board(&pcb_text, None).unwrap();
        assert!(scene.cutouts.index_count >= 6);
        assert!(scene.cutout_strokes.count >= 4);
        assert!(scene.keepout_fills.index_count >= 6);
        assert!(scene.keepout_strokes.count >= 4);

        let frame = session.load_reference(1).unwrap();
        assert_eq!(frame.frame_index, 0);
        assert!(matches!(frame.pours, PourPayload::Updated { .. }));
    }

    #[test]
    fn invalid_pcb_text_returns_error_without_clobbering_loaded_board() {
        let pcb_text = fs::read_to_string(fixture_path("sample_breakout.kicad_pcb")).unwrap();
        let mut session = Session::new();
        session.load_board(&pcb_text, None).unwrap();
        let prev_origin = session.origin_nm();

        let err = session.load_board("(not_a_kicad_pcb)", None).unwrap_err();
        assert!(!err.is_empty());
        assert!(session.board().is_some());
        assert_eq!(session.origin_nm(), prev_origin);
    }
}
