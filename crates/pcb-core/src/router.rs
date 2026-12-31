use std::fmt;

use crate::board::{Board, BoardValidationError};
use crate::ids::{LayerId, NetId};
use crate::observe::RouteObserver;
use crate::solution::{FilledPolygon, RouteOutput, Track, Via};

/// Error returned when a router cannot execute or fails fatally.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum RouteError {
    /// Input board failed structural validation.
    InvalidBoard(String),
    /// Router configuration failed validation.
    InvalidConfig(String),
    /// Router failed to produce a valid routing result.
    RoutingFailed(String),
    /// Input board uses a feature not supported by this router.
    Unsupported(String),
    /// Routing was cooperatively cancelled by a [`RouteObserver`].
    Cancelled,
}

impl fmt::Display for RouteError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidBoard(msg) => write!(f, "invalid board: {msg}"),
            Self::InvalidConfig(msg) => write!(f, "invalid config: {msg}"),
            Self::RoutingFailed(msg) => write!(f, "routing failed: {msg}"),
            Self::Unsupported(msg) => write!(f, "unsupported board feature: {msg}"),
            Self::Cancelled => write!(f, "routing cancelled"),
        }
    }
}

impl std::error::Error for RouteError {}

impl From<BoardValidationError> for RouteError {
    fn from(err: BoardValidationError) -> Self {
        Self::InvalidBoard(err.to_string())
    }
}

/// Common trait implemented by every routing engine crate in the workspace.
///
/// Engines must be `Send + Sync` so harnesses can run scenarios concurrently
/// and future Python (PyO3) wrappers can release the GIL while routing.
pub trait Router: Send + Sync {
    /// Human-readable identifier (used in reports and SVG output directories).
    fn name(&self) -> &str;

    /// Route all nets on `board`, returning tracks, vias, stats, and optional debug overlays.
    fn route(&self, board: &Board) -> Result<RouteOutput, RouteError>;
}

/// An already-connected inner-layer pour region (**Copper Plane** or **Split Plane**
/// segment) that a [`SeededRouter`] may treat as a pre-connected net trunk.
///
/// Pads and vias electrically contacting `polygons` on `layer` belong to the same
/// trunk component, allowing out-of-zone pads on `net` to route to any legal
/// drop-via inside `polygons` or to an existing same-net via/THT pad.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PlaneTrunk {
    /// Electrical net carried by this plane trunk.
    pub net: NetId,
    /// Copper layer carrying this plane trunk.
    pub layer: LayerId,
    /// Effective pour region(s) (outer + holes) after priority resolution.
    pub polygons: Vec<FilledPolygon>,
}

/// Engine-agnostic seed state passed to [`SeededRouter::route_seeded`].
///
/// Enables composable multi-stage pipelines (such as pre-route **Plane Fanout**,
/// poured-net deferral, and bounded rip-up-and-reroute recovery) without coupling
/// routing engines to pour-filling crates.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RouteSeed {
    /// Pre-existing tracks (e.g., **Plane Fanout** stubs) treated as fixed obstacles
    /// that must not be ripped up or modified.
    pub locked_tracks: Vec<Track>,
    /// Pre-existing vias (e.g., **Plane Fanout** or **Stitching Vias**) treated as
    /// fixed obstacles that must not be ripped up or modified.
    pub locked_vias: Vec<Via>,
    /// Existing tracks from a prior routing pass; may be ripped up and rerouted when
    /// `allow_ripup` is `true`, or preserved as fixed obstacles when `false`.
    pub existing_tracks: Vec<Track>,
    /// Existing vias from a prior routing pass; may be ripped up and rerouted when
    /// `allow_ripup` is `true`, or preserved as fixed obstacles when `false`.
    pub existing_vias: Vec<Via>,
    /// Nets deferred to copper pours or already completed that the router should skip.
    pub skip_nets: Vec<NetId>,
    /// Pre-connected inner-layer plane/split-plane trunks that out-of-zone pads may
    /// drop into via legal **Through-Vias**.
    pub plane_trunks: Vec<PlaneTrunk>,
    /// When `false` (default), tracks are disallowed on `LayerRole::Power` layers;
    /// when `true`, routers may use `Power` layers as a fallback with penalty.
    pub allow_power_layer_tracks: bool,
    /// When `true`, the router may rip up and reroute `existing_tracks` / `existing_vias`
    /// to resolve congestion or stranded pads.
    pub allow_ripup: bool,
}

impl RouteSeed {
    /// Validate that every [`LayerId`] referenced by `locked_tracks`, `locked_vias`,
    /// `existing_tracks`, `existing_vias`, and `plane_trunks` exists in `board.layers`.
    pub fn validate_layers(&self, board: &Board) -> Result<(), RouteError> {
        for tr in &self.locked_tracks {
            crate::seed::resolve_layer_index(board, tr.layer)?;
        }
        for v in &self.locked_vias {
            crate::seed::resolve_via_span_indices(board, v)?;
        }
        for tr in &self.existing_tracks {
            crate::seed::resolve_layer_index(board, tr.layer)?;
        }
        for v in &self.existing_vias {
            crate::seed::resolve_via_span_indices(board, v)?;
        }
        for pt in &self.plane_trunks {
            crate::seed::resolve_layer_index(board, pt.layer)?;
        }
        Ok(())
    }
}

/// Extension of [`Router`] accepting pre-seeded copper, deferred nets, and plane trunks.
///
/// Routing engines implement `SeededRouter` to participate in multi-stage poured-board
/// pipelines while staying decoupled from polygon boolean / pour crates. Plain
/// [`Router::route`] implementations typically delegate to
/// `self.route_seeded(board, &RouteSeed::default())`.
pub trait SeededRouter: Router {
    /// Route `board` subject to the locked/existing copper, skipped nets, and plane
    /// trunks supplied in `seed`.
    fn route_seeded(&self, board: &Board, seed: &RouteSeed) -> Result<RouteOutput, RouteError>;

    /// Route `board` subject to `seed`, delivering incremental progress events and honoring
    /// cooperative cancellation via `observer` when present.
    ///
    /// Default implementation ignores `observer` and delegates to [`Self::route_seeded`].
    fn route_seeded_observed(
        &self,
        board: &Board,
        seed: &RouteSeed,
        observer: Option<&mut (dyn RouteObserver + '_)>,
    ) -> Result<RouteOutput, RouteError> {
        let _ = observer;
        self.route_seeded(board, seed)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn route_error_from_board_validation_error_does_not_double_prefix() {
        let validation_err = BoardValidationError::EmptyLayers;
        let validation_msg = validation_err.to_string();
        assert!(!validation_msg.starts_with("invalid board:"));

        let route_err = RouteError::from(validation_err);
        let route_msg = route_err.to_string();
        assert_eq!(route_msg, format!("invalid board: {validation_msg}"));
        assert!(!route_msg.contains("invalid board: invalid board:"));
    }

    #[test]
    fn route_seed_default_and_seeded_router_contract() {
        let seed = RouteSeed::default();
        assert!(seed.locked_tracks.is_empty());
        assert!(seed.locked_vias.is_empty());
        assert!(seed.existing_tracks.is_empty());
        assert!(seed.existing_vias.is_empty());
        assert!(seed.skip_nets.is_empty());
        assert!(seed.plane_trunks.is_empty());
        assert!(!seed.allow_power_layer_tracks);
        assert!(!seed.allow_ripup);

        struct DummySeededRouter;
        impl Router for DummySeededRouter {
            fn name(&self) -> &str {
                "dummy-seeded"
            }

            fn route(&self, board: &Board) -> Result<RouteOutput, RouteError> {
                self.route_seeded(board, &RouteSeed::default())
            }
        }
        impl SeededRouter for DummySeededRouter {
            fn route_seeded(
                &self,
                board: &Board,
                seed: &RouteSeed,
            ) -> Result<RouteOutput, RouteError> {
                board.validate()?;
                let mut out = RouteOutput::default();
                out.solution.tracks = seed.locked_tracks.clone();
                out.solution.vias = seed.locked_vias.clone();
                Ok(out)
            }
        }

        let board = Board::builder("seed_test", crate::Rect::from_mm(0.0, 0.0, 10.0, 10.0)).build();
        let router = DummySeededRouter;
        let out = router.route(&board).expect("default seeded route succeeds");
        assert!(out.solution.tracks.is_empty());
        assert!(out.solution.vias.is_empty());

        struct NoopObserver;
        impl RouteObserver for NoopObserver {
            fn on_event(&mut self, _event: crate::RouteEvent) -> std::ops::ControlFlow<()> {
                std::ops::ControlFlow::Continue(())
            }
        }
        let mut obs = NoopObserver;
        let obs_seed = RouteSeed {
            locked_tracks: vec![Track {
                net: NetId(1),
                layer: LayerId(0),
                start: crate::Point::mm(1.0, 1.0),
                end: crate::Point::mm(2.0, 1.0),
                width: crate::Nm::from_um(200),
            }],
            ..RouteSeed::default()
        };
        let obs_out = router
            .route_seeded_observed(&board, &obs_seed, Some(&mut obs))
            .expect("default route_seeded_observed delegates to route_seeded");
        assert_eq!(obs_out.solution.tracks, obs_seed.locked_tracks);
        assert_eq!(RouteError::Cancelled.to_string(), "routing cancelled");
        assert_eq!(
            RouteError::InvalidConfig("bad bin size".to_string()).to_string(),
            "invalid config: bad bin size"
        );
    }

    #[test]
    fn route_seed_validate_layers_checks_all_fields() {
        let board = Board::builder("seed_val", crate::Rect::from_mm(0.0, 0.0, 10.0, 10.0)).build();
        let valid_track = Track {
            net: NetId(1),
            layer: LayerId(0),
            start: crate::Point::mm(1.0, 1.0),
            end: crate::Point::mm(2.0, 1.0),
            width: crate::Nm::from_um(200),
        };
        let bad_track = Track {
            layer: LayerId(99),
            ..valid_track.clone()
        };
        let valid_via = Via {
            net: NetId(1),
            position: crate::Point::mm(1.0, 1.0),
            diameter: crate::Nm::from_um(600),
            drill: crate::Nm::from_um(300),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
            protection: None,
            kind: crate::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        };
        let bad_via = Via {
            end_layer: LayerId(99),
            ..valid_via.clone()
        };
        let valid_trunk = PlaneTrunk {
            net: NetId(1),
            layer: LayerId(1),
            polygons: Vec::new(),
        };
        let bad_trunk = PlaneTrunk {
            layer: LayerId(99),
            ..valid_trunk.clone()
        };

        let ok_seed = RouteSeed {
            locked_tracks: vec![valid_track.clone()],
            locked_vias: vec![valid_via.clone()],
            existing_tracks: vec![valid_track],
            existing_vias: vec![valid_via],
            plane_trunks: vec![valid_trunk],
            ..Default::default()
        };
        assert!(ok_seed.validate_layers(&board).is_ok());

        let mut s = ok_seed.clone();
        s.locked_tracks.push(bad_track.clone());
        assert!(s.validate_layers(&board).is_err());

        let mut s = ok_seed.clone();
        s.locked_vias.push(bad_via.clone());
        assert!(s.validate_layers(&board).is_err());

        let mut s = ok_seed.clone();
        s.existing_tracks.push(bad_track);
        assert!(s.validate_layers(&board).is_err());

        let mut s = ok_seed.clone();
        s.existing_vias.push(bad_via);
        assert!(s.validate_layers(&board).is_err());

        let mut s = ok_seed;
        s.plane_trunks.push(bad_trunk);
        assert!(s.validate_layers(&board).is_err());
    }
}
