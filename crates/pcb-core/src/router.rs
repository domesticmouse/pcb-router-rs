use std::fmt;

use crate::board::{Board, BoardValidationError};
use crate::solution::RouteOutput;

/// Error returned when a router cannot execute or fails fatally.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum RouteError {
    /// Input board failed structural validation.
    InvalidBoard(String),
    /// Router failed to produce a valid routing result.
    RoutingFailed(String),
    /// Input board uses a feature not supported by this router.
    Unsupported(String),
}

impl fmt::Display for RouteError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidBoard(msg) => write!(f, "invalid board: {msg}"),
            Self::RoutingFailed(msg) => write!(f, "routing failed: {msg}"),
            Self::Unsupported(msg) => write!(f, "unsupported board feature: {msg}"),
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
}
