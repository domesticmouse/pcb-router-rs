//! Shared frontend-agnostic PCB workbench state, camera math, dark-theme palette,
//! fixture/file loaders, and persistent background routing worker controller.
//!
//! Used by both `pcb-ui` (GPUI desktop) and `pcb-tui` (terminal workbench).

#![warn(missing_docs)]

/// Pure-math 2D orthographic camera and world-space AABB culling.
pub mod camera;
/// Shared dark-theme RGB/alpha palette and legibility clamping constants.
pub mod palette;
/// Native fixture/file loading and persistent background routing worker controller.
pub mod platform;
/// Headless workbench state model (modes, scrubbing, visibility, status, selection).
pub mod state;
