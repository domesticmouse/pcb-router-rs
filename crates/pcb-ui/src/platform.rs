//! Re-exports the shared native platform layer from `pcb_workbench::platform`.

pub use pcb_workbench::platform::{
    BoardLoadRequest, BoardLoader, FixtureSummary, LoadedBoard, RunController, SHUTDOWN_WAIT_LIMIT,
    fixtures_dir, list_fixtures,
};
