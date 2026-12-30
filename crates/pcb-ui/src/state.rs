//! Headless application state model for `pcb-ui` (`std` + workspace crates only; zero GPUI deps).

use std::collections::BTreeMap;

use pcb_core::{Board, LayerId, RoutePhase};
use pcb_trace::{EventKind, EventMeta};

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

/// Human-readable display name for a [`RoutePhase`].
pub const fn format_phase(phase: RoutePhase) -> &'static str {
    match phase {
        RoutePhase::PlaneFanout => "Plane Fanout",
        RoutePhase::SignalRouting => "Signal Routing",
        RoutePhase::PostOpt => "Post-Opt",
        RoutePhase::PourFill => "Pour Fill",
        RoutePhase::PourStitch => "Pour Stitch",
        RoutePhase::StrandedRecovery => "Stranded Recovery",
    }
}

/// Format an [`EventMeta`] into a concise human-readable timeline label on demand.
pub fn format_event_label(meta: EventMeta, board: Option<&Board>) -> String {
    let phase = format_phase(meta.phase);
    let iter_part = meta
        .iteration
        .map(|it| format!(" · Iter {it}"))
        .unwrap_or_default();

    let net_name = |net_id: pcb_core::NetId| -> String {
        board
            .and_then(|b| b.net(net_id))
            .map(|n| n.name.clone())
            .unwrap_or_else(|| format!("Net {}", net_id.0))
    };

    match meta.kind {
        EventKind::PhaseStarted => format!("Phase: {phase}"),
        EventKind::IterationStarted => format!("{phase}{iter_part}"),
        EventKind::NetRouted => match meta.net {
            Some(id) => format!("{phase}{iter_part} · Routed {}", net_name(id)),
            None => format!("{phase}{iter_part} · Net routed"),
        },
        EventKind::NetRippedUp => match meta.net {
            Some(id) => format!("{phase}{iter_part} · Ripped up {}", net_name(id)),
            None => format!("{phase}{iter_part} · Net ripped up"),
        },
        EventKind::LockedCopperAdded => format!("{phase}{iter_part} · Locked copper added"),
        EventKind::PoursUpdated => format!("{phase}{iter_part} · Pours updated"),
    }
}

#[cfg(test)]
mod tests {
    use pcb_core::{Board, NetId, Rect};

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
    fn format_event_label_covers_all_kinds() {
        let board = sample_board();
        let gnd = board.nets[0].id;

        let m_phase = EventMeta {
            index: 0,
            phase: RoutePhase::PlaneFanout,
            iteration: None,
            net: None,
            conflicting_nets: None,
            unrouted_nets: None,
            kind: EventKind::PhaseStarted,
        };
        assert_eq!(
            format_event_label(m_phase, Some(&board)),
            "Phase: Plane Fanout"
        );

        let m_iter = EventMeta {
            index: 1,
            phase: RoutePhase::SignalRouting,
            iteration: Some(2),
            net: None,
            conflicting_nets: None,
            unrouted_nets: None,
            kind: EventKind::IterationStarted,
        };
        assert_eq!(
            format_event_label(m_iter, Some(&board)),
            "Signal Routing · Iter 2"
        );

        let m_routed = EventMeta {
            index: 2,
            phase: RoutePhase::SignalRouting,
            iteration: Some(2),
            net: Some(gnd),
            conflicting_nets: None,
            unrouted_nets: None,
            kind: EventKind::NetRouted,
        };
        assert_eq!(
            format_event_label(m_routed, Some(&board)),
            "Signal Routing · Iter 2 · Routed GND"
        );

        let m_ripped = EventMeta {
            index: 3,
            phase: RoutePhase::SignalRouting,
            iteration: Some(2),
            net: Some(NetId(999)),
            conflicting_nets: None,
            unrouted_nets: None,
            kind: EventKind::NetRippedUp,
        };
        assert_eq!(
            format_event_label(m_ripped, Some(&board)),
            "Signal Routing · Iter 2 · Ripped up Net 999"
        );

        let m_locked = EventMeta {
            index: 4,
            phase: RoutePhase::PourStitch,
            iteration: None,
            net: None,
            conflicting_nets: None,
            unrouted_nets: None,
            kind: EventKind::LockedCopperAdded,
        };
        assert_eq!(
            format_event_label(m_locked, Some(&board)),
            "Pour Stitch · Locked copper added"
        );

        let m_pours = EventMeta {
            index: 5,
            phase: RoutePhase::PourFill,
            iteration: None,
            net: None,
            conflicting_nets: None,
            unrouted_nets: None,
            kind: EventKind::PoursUpdated,
        };
        assert_eq!(
            format_event_label(m_pours, None),
            "Pour Fill · Pours updated"
        );
    }
}
