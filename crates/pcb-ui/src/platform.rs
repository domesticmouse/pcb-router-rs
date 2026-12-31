//! Re-exports the shared native platform layer from `pcb_workbench::platform`.

pub use pcb_workbench::platform::{
    FixtureSummary, RunController, RunHandle, SHUTDOWN_WAIT_LIMIT, list_fixtures, load_fixture,
};
