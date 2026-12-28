//! Internal pure-Rust runtime helpers for `pcb-wasm`.

#![forbid(unsafe_code)]

use std::panic::PanicHookInfo;

use earcutr as _;
use pcb_io as _;
use pcb_pour as _;
use pcb_router_grid as _;
use pcb_router_shape as _;
use pcb_trace as _;

/// Property name set on `globalThis` by the `wasm32` panic hook before trapping.
///
/// The Web Worker reads this property after catching a `WebAssembly.RuntimeError` to
/// distinguish a Rust panic (`kind: 'panic'`) from an allocator OOM abort (`kind: 'oom'`).
pub const LAST_PANIC_GLOBAL_KEY: &str = "__pcbLastPanicMessage";

/// Format a panic payload and optional source location into a concise single-line message.
pub fn format_panic_message(payload: &str, location: Option<(&str, u32, u32)>) -> String {
    match location {
        Some((file, line, col)) => format!("pcb-wasm panicked at {file}:{line}:{col}: {payload}"),
        None => format!("pcb-wasm panicked: {payload}"),
    }
}

/// Extract a human-readable message from a [`PanicHookInfo`].
pub fn format_panic_hook_info(info: &PanicHookInfo<'_>) -> String {
    let payload = if let Some(s) = info.payload().downcast_ref::<&str>() {
        *s
    } else if let Some(s) = info.payload().downcast_ref::<String>() {
        s.as_str()
    } else {
        "unknown panic payload"
    };
    let loc = info.location().map(|l| (l.file(), l.line(), l.column()));
    format_panic_message(payload, loc)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn format_panic_message_includes_location_when_present() {
        assert_eq!(
            format_panic_message("index out of bounds", Some(("src/session.rs", 42, 9))),
            "pcb-wasm panicked at src/session.rs:42:9: index out of bounds"
        );
        assert_eq!(
            format_panic_message("unexpected state", None),
            "pcb-wasm panicked: unexpected state"
        );
    }

    #[test]
    fn last_panic_global_key_is_non_empty() {
        assert_eq!(LAST_PANIC_GLOBAL_KEY, "__pcbLastPanicMessage");
    }
}
