//! Headless application state model for `pcb-ui` (`std` + workspace crates only; zero GPUI deps).

use std::collections::BTreeMap;

use pcb_core::{Board, LayerId};

/// Active board inspection / routing engine mode.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash)]
pub enum EngineMode {
    /// Read-only view of the fixture's pre-existing KiCad routed copper.
    #[default]
    KiCadReference,
    /// `PourPipeline<GridRouter>` live routing with timeline recording.
    GridRouter,
    /// `PourPipeline<ShapeRouter>` live routing with timeline recording.
    ShapeRouter,
}

impl EngineMode {
    /// All modes in toolbar display order.
    pub const ALL: [Self; 3] = [Self::KiCadReference, Self::GridRouter, Self::ShapeRouter];

    /// Human-readable toolbar label.
    pub const fn label(self) -> &'static str {
        match self {
            Self::KiCadReference => "KiCad Reference",
            Self::GridRouter => "GridRouter",
            Self::ShapeRouter => "ShapeRouter",
        }
    }

    /// Returns `true` for modes that execute a background routing engine and record a timeline.
    pub const fn is_routed(self) -> bool {
        matches!(self, Self::GridRouter | Self::ShapeRouter)
    }

    /// Convert a segmented-control index (`0..=2`) to an [`EngineMode`].
    pub const fn from_index(index: usize) -> Option<Self> {
        match index {
            0 => Some(Self::KiCadReference),
            1 => Some(Self::GridRouter),
            2 => Some(Self::ShapeRouter),
            _ => None,
        }
    }

    /// Return the segmented-control index (`0..=2`) for this mode.
    pub const fn to_index(self) -> usize {
        match self {
            Self::KiCadReference => 0,
            Self::GridRouter => 1,
            Self::ShapeRouter => 2,
        }
    }
}

/// Timeline scrubbing state.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum ScrubMode {
    /// Automatically track the newest recorded event as routing progresses.
    #[default]
    FollowLive,
    /// Pinned to a specific zero-based event index; background updates do not move the view.
    Pinned(usize),
}

impl ScrubMode {
    /// Resolve the clamped zero-based frame index to render for a timeline of `total_events`.
    pub fn effective_frame(self, total_events: usize) -> usize {
        if total_events == 0 {
            return 0;
        }
        let last = total_events - 1;
        match self {
            Self::FollowLive => last,
            Self::Pinned(idx) => idx.min(last),
        }
    }

    /// Returns `true` when following the live head.
    pub const fn is_live(self) -> bool {
        matches!(self, Self::FollowLive)
    }

    /// Switch back to live follow-head mode.
    pub fn follow_live(&mut self) {
        *self = Self::FollowLive;
    }

    /// Move to a specific timeline index. Seeking to or past the last recorded event resumes
    /// [`ScrubMode::FollowLive`] so dragging to the live edge automatically re-attaches.
    pub fn scrub_to(&mut self, index: usize, total_events: usize) {
        if total_events == 0 || index + 1 >= total_events {
            *self = Self::FollowLive;
        } else {
            *self = Self::Pinned(index);
        }
    }

    /// Step backward by one frame, pausing live follow-head mode.
    pub fn step_back(&mut self, total_events: usize) {
        if total_events <= 1 {
            *self = Self::Pinned(0);
            return;
        }
        let cur = self.effective_frame(total_events);
        *self = Self::Pinned(cur.saturating_sub(1));
    }

    /// Step forward by one frame, resuming [`ScrubMode::FollowLive`] if the live edge is reached.
    pub fn step_forward(&mut self, total_events: usize) {
        if total_events == 0 {
            *self = Self::FollowLive;
            return;
        }
        let cur = self.effective_frame(total_events);
        self.scrub_to(cur.saturating_add(1), total_events);
    }

    /// Shift a paused scrubber index backward by `delta_evicted` after rolling-window compaction
    /// so it remains anchored on the same logical event (clamping to `0` if that event was
    /// evicted). No-op in [`ScrubMode::FollowLive`].
    pub fn adjust_for_eviction(&mut self, delta_evicted: usize) {
        if let Self::Pinned(idx) = self {
            *idx = idx.saturating_sub(delta_evicted);
        }
    }
}

/// Tracks the currently committed fixture ID alongside the available fixture list so failed loads
/// never desynchronize dropdown selection or block retrying the failed fixture.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FixtureSelection {
    available_ids: Vec<String>,
    committed_id: Option<String>,
}

impl FixtureSelection {
    /// Construct selection state for an ordered list of available fixture IDs.
    pub fn new(available_ids: Vec<String>) -> Self {
        Self {
            available_ids,
            committed_id: None,
        }
    }

    /// Zero-based index of the currently committed fixture in `available_ids`, if any.
    pub fn committed_index(&self) -> Option<usize> {
        let id = self.committed_id.as_deref()?;
        self.available_ids.iter().position(|entry| entry == id)
    }

    /// Returns `true` when selecting `candidate_id` should trigger a fixture load attempt.
    pub fn should_load(&self, candidate_id: &str) -> bool {
        self.committed_id.as_deref() != Some(candidate_id)
    }

    /// Commit `candidate_id` on `Ok`, or preserve the previous selection and return its dropdown
    /// rollback index on `Err`.
    pub fn apply_load_result<T, E>(
        &mut self,
        candidate_id: &str,
        result: Result<T, E>,
    ) -> Result<T, (Option<usize>, E)> {
        match result {
            Ok(value) => {
                self.committed_id = Some(candidate_id.to_string());
                Ok(value)
            }
            Err(err) => Err((self.committed_index(), err)),
        }
    }
}

/// Keyboard shortcut recognized by `PcbViewerApp`.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum KeyShortcut {
    /// Fit the board outline into the viewport (`F`).
    FitBoard,
    /// Step the timeline backward by one event (`Left`).
    StepBack,
    /// Step the timeline forward by one event (`Right`).
    StepForward,
    /// Toggle the 0-based copper layer index (`1`–`9`).
    ToggleLayer(usize),
}

/// Classify a key-down event into a [`KeyShortcut`], ignoring chords with `platform`, `control`,
/// or `alt` modifiers held.
pub fn resolve_key_shortcut(
    key: &str,
    platform: bool,
    control: bool,
    alt: bool,
) -> Option<KeyShortcut> {
    if platform || control || alt {
        return None;
    }
    match key {
        "f" => Some(KeyShortcut::FitBoard),
        "left" => Some(KeyShortcut::StepBack),
        "right" => Some(KeyShortcut::StepForward),
        "1" | "2" | "3" | "4" | "5" | "6" | "7" | "8" | "9" => Some(KeyShortcut::ToggleLayer(
            (key.as_bytes()[0] - b'1') as usize,
        )),
        _ => None,
    }
}

/// Per-layer and structural overlay visibility flags.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LayerVisibility {
    /// Per-copper-layer visibility keyed by [`LayerId`].
    pub layers: BTreeMap<LayerId, bool>,
    /// Show board outline and interior cutouts.
    pub outline: bool,
    /// Show SMD and through-hole pads.
    pub pads: bool,
    /// Show plated vias and drill holes.
    pub vias: bool,
    /// Show keepout regions.
    pub keepouts: bool,
    /// Show filled copper pour zones.
    pub pours: bool,
}

impl Default for LayerVisibility {
    fn default() -> Self {
        Self {
            layers: BTreeMap::new(),
            outline: true,
            pads: true,
            vias: true,
            keepouts: true,
            pours: true,
        }
    }
}

impl LayerVisibility {
    /// Initialize visibility with all copper layers on `board` and all structural overlays enabled.
    pub fn for_board(board: &Board) -> Self {
        let mut vis = Self::default();
        for layer in &board.layers {
            vis.layers.insert(layer.id, true);
        }
        vis
    }

    /// Returns `true` if copper `layer` is visible (defaults to `true` for unknown IDs).
    pub fn is_layer_visible(&self, layer: LayerId) -> bool {
        self.layers.get(&layer).copied().unwrap_or(true)
    }

    /// Toggle visibility of a specific copper layer and return the new state.
    pub fn toggle_layer(&mut self, layer: LayerId) -> bool {
        let next = !self.is_layer_visible(layer);
        self.layers.insert(layer, next);
        next
    }

    /// Toggle the `index`-th copper layer in `board.layers` (0-based, for `1`–`9` hotkeys).
    /// Returns `true` if a layer existed at `index`.
    pub fn toggle_layer_index(&mut self, board: &Board, index: usize) -> bool {
        if let Some(layer) = board.layers.get(index) {
            self.toggle_layer(layer.id);
            true
        } else {
            false
        }
    }
}

/// Lifecycle state of the background routing run.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub enum RunStatus {
    /// No routed run has started (e.g. `KiCadReference` mode).
    #[default]
    Idle,
    /// Cooperative cancellation was requested; waiting for the worker to unwind.
    Stopping,
    /// A background routing run is actively executing.
    Running,
    /// The background routing run completed successfully.
    Finished,
    /// The background routing run was cancelled before completion.
    Cancelled,
    /// Loading, routing, or worker execution failed with an error message.
    Error(String),
}

impl RunStatus {
    /// Returns `true` while the UI should poll the worker watermark.
    pub const fn is_active(&self) -> bool {
        matches!(self, Self::Running | Self::Stopping)
    }

    /// Compact status badge text.
    pub const fn label(&self) -> &'static str {
        match self {
            Self::Idle => "Idle",
            Self::Stopping => "Stopping...",
            Self::Running => "Running",
            Self::Finished => "Finished",
            Self::Cancelled => "Cancelled",
            Self::Error(_) => "Error",
        }
    }
}

#[cfg(test)]
mod tests {
    use pcb_core::{Board, Rect};

    use super::*;

    fn sample_board() -> Board {
        let mut b = Board::builder("state_test", Rect::from_mm(0.0, 0.0, 10.0, 10.0));
        b.add_net("GND");
        b.add_net("VCC");
        b.build()
    }

    #[test]
    fn engine_mode_round_trips_and_routed_flag() {
        assert!(!EngineMode::KiCadReference.is_routed());
        assert!(EngineMode::GridRouter.is_routed());
        assert!(EngineMode::ShapeRouter.is_routed());

        assert_eq!(EngineMode::KiCadReference.label(), "KiCad Reference");
        assert_eq!(EngineMode::GridRouter.label(), "GridRouter");
        assert_eq!(EngineMode::ShapeRouter.label(), "ShapeRouter");

        for (i, mode) in EngineMode::ALL.iter().copied().enumerate() {
            assert_eq!(mode.to_index(), i);
            assert_eq!(EngineMode::from_index(i), Some(mode));
        }
        assert_eq!(EngineMode::from_index(3), None);
    }

    #[test]
    fn scrub_mode_follow_live_and_pinned_transitions() {
        let mut scrub = ScrubMode::FollowLive;
        assert!(scrub.is_live());
        assert_eq!(scrub.effective_frame(0), 0);
        assert_eq!(scrub.effective_frame(10), 9);

        // Stepping back from live pauses follow-head at index 8.
        scrub.step_back(10);
        assert_eq!(scrub, ScrubMode::Pinned(8));
        assert!(!scrub.is_live());
        assert_eq!(scrub.effective_frame(10), 8);

        // New events arriving do not move a pinned frame.
        assert_eq!(scrub.effective_frame(25), 8);

        // Stepping forward on an empty timeline stays FollowLive.
        let mut empty_scrub = ScrubMode::Pinned(0);
        empty_scrub.step_forward(0);
        assert_eq!(empty_scrub, ScrubMode::FollowLive);

        // Scrubbing to an earlier frame stays pinned; stepping forward advances by 1.
        scrub.scrub_to(3, 25);
        assert_eq!(scrub, ScrubMode::Pinned(3));
        scrub.step_forward(25);
        assert_eq!(scrub, ScrubMode::Pinned(4));

        // Stepping forward to the live edge resumes FollowLive.
        scrub.scrub_to(23, 25);
        assert_eq!(scrub, ScrubMode::Pinned(23));
        scrub.step_forward(25);
        assert_eq!(scrub, ScrubMode::FollowLive);

        // Explicit follow_live resumes from pinned.
        scrub.scrub_to(2, 25);
        assert_eq!(scrub, ScrubMode::Pinned(2));
        scrub.follow_live();
        assert_eq!(scrub, ScrubMode::FollowLive);

        // Clamping when pinned past current length.
        let pinned_high = ScrubMode::Pinned(99);
        assert_eq!(pinned_high.effective_frame(5), 4);
    }

    #[test]
    fn layer_visibility_toggles_and_hotkey_indexing() {
        let board = sample_board();
        let mut vis = LayerVisibility::for_board(&board);
        assert_eq!(vis.layers.len(), board.layers.len());
        assert_eq!(vis.layers.get(&LayerId::TOP), Some(&true));
        assert_eq!(vis.layers.get(&LayerId::BOTTOM), Some(&true));
        assert!(vis.outline && vis.pads && vis.vias && vis.keepouts && vis.pours);
        assert!(vis.is_layer_visible(LayerId::TOP));
        assert!(vis.is_layer_visible(LayerId::BOTTOM));

        assert!(!vis.toggle_layer(LayerId::TOP));
        assert!(!vis.is_layer_visible(LayerId::TOP));
        assert!(vis.toggle_layer(LayerId::TOP));
        assert!(vis.is_layer_visible(LayerId::TOP));

        assert!(vis.toggle_layer_index(&board, 1));
        assert!(!vis.is_layer_visible(LayerId::BOTTOM));
        assert!(!vis.toggle_layer_index(&board, 99));
    }

    #[test]
    fn run_status_active_flags_and_labels() {
        assert!(!RunStatus::Idle.is_active());
        assert!(RunStatus::Stopping.is_active());
        assert!(RunStatus::Running.is_active());
        assert!(!RunStatus::Finished.is_active());
        assert!(!RunStatus::Cancelled.is_active());
        assert!(!RunStatus::Error("boom".into()).is_active());
        assert_eq!(RunStatus::Stopping.label(), "Stopping...");
        assert_eq!(RunStatus::Error("x".into()).label(), "Error");
    }

    #[test]
    fn scrub_mode_adjust_for_eviction_shifts_pinned_and_clamps_to_zero() {
        let mut live = ScrubMode::FollowLive;
        live.adjust_for_eviction(50);
        assert_eq!(live, ScrubMode::FollowLive);

        let mut pinned = ScrubMode::Pinned(100);
        pinned.adjust_for_eviction(25);
        assert_eq!(pinned, ScrubMode::Pinned(75));

        // Evicting more events than the pinned index saturates at 0.
        pinned.adjust_for_eviction(200);
        assert_eq!(pinned, ScrubMode::Pinned(0));
    }

    #[test]
    fn fixture_selection_rolls_back_on_error_and_allows_retry() {
        let mut sel = FixtureSelection::new(vec![
            "alpha".to_string(),
            "beta".to_string(),
            "gamma".to_string(),
        ]);
        assert_eq!(sel.committed_id.as_deref(), None);
        assert_eq!(sel.committed_index(), None);
        assert!(sel.should_load("alpha"));

        // Failed initial load leaves committed_id as None so retry is allowed.
        let err = sel
            .apply_load_result::<(), _>("alpha", Err("io error"))
            .unwrap_err();
        assert_eq!(err, (None, "io error"));
        assert_eq!(sel.committed_id.as_deref(), None);
        assert!(sel.should_load("alpha"));

        // Successful load commits beta at index 1.
        sel.apply_load_result::<_, &str>("beta", Ok(())).unwrap();
        assert_eq!(sel.committed_id.as_deref(), Some("beta"));
        assert_eq!(sel.committed_index(), Some(1));
        assert!(!sel.should_load("beta"));
        assert!(sel.should_load("gamma"));

        // Failed switch to gamma preserves beta and returns rollback index 1.
        let err = sel
            .apply_load_result::<(), _>("gamma", Err("bad kicad file"))
            .unwrap_err();
        assert_eq!(err, (Some(1), "bad kicad file"));
        assert_eq!(sel.committed_id.as_deref(), Some("beta"));
        assert_eq!(sel.committed_index(), Some(1));
        assert!(sel.should_load("gamma"));

        // Retrying gamma after fix now succeeds.
        sel.apply_load_result::<_, &str>("gamma", Ok(())).unwrap();
        assert_eq!(sel.committed_id.as_deref(), Some("gamma"));
        assert_eq!(sel.committed_index(), Some(2));
    }

    #[test]
    fn resolve_key_shortcut_guards_platform_control_and_alt_modifiers() {
        assert_eq!(
            resolve_key_shortcut("f", false, false, false),
            Some(KeyShortcut::FitBoard)
        );
        assert_eq!(
            resolve_key_shortcut("left", false, false, false),
            Some(KeyShortcut::StepBack)
        );
        assert_eq!(
            resolve_key_shortcut("right", false, false, false),
            Some(KeyShortcut::StepForward)
        );
        assert_eq!(
            resolve_key_shortcut("1", false, false, false),
            Some(KeyShortcut::ToggleLayer(0))
        );
        assert_eq!(
            resolve_key_shortcut("9", false, false, false),
            Some(KeyShortcut::ToggleLayer(8))
        );
        assert_eq!(resolve_key_shortcut("0", false, false, false), None);

        // Any platform / control / alt modifier suppresses shortcuts.
        assert_eq!(resolve_key_shortcut("f", true, false, false), None);
        assert_eq!(resolve_key_shortcut("left", false, true, false), None);
        assert_eq!(resolve_key_shortcut("right", false, false, true), None);
        assert_eq!(resolve_key_shortcut("1", false, false, true), None);
        assert_eq!(resolve_key_shortcut("f", false, false, true), None);
    }
}
