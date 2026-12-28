//! WebAssembly worker bridge for `pcb-router-rs`.
//!
//! This crate is excluded from the root Cargo workspace (ADR-0013) so `wasm-bindgen` and
//! `js-sys` never enter the root `Cargo.lock` or relax `unsafe_code = "forbid"` on core crates.
//! Zero hand-written `unsafe` is permitted anywhere in this crate; all internal modules enforce
//! `#![forbid(unsafe_code)]`.

pub mod runtime;

#[cfg(not(target_arch = "wasm32"))]
use js_sys as _;
#[cfg(target_arch = "wasm32")]
use js_sys::{Array, Function, Reflect};
#[cfg(not(target_arch = "wasm32"))]
use wasm_bindgen as _;
#[cfg(target_arch = "wasm32")]
use wasm_bindgen::{JsCast as _, JsValue, prelude::wasm_bindgen};

/// Read `globalThis.performance.now()` in milliseconds on `wasm32`, returning `0.0` if unavailable.
#[cfg(target_arch = "wasm32")]
fn performance_now_ms() -> f64 {
    let global = js_sys::global();
    let Ok(perf) = Reflect::get(&global, &JsValue::from_str("performance")) else {
        return 0.0;
    };
    let Ok(now_val) = Reflect::get(&perf, &JsValue::from_str("now")) else {
        return 0.0;
    };
    let Some(now_fn) = now_val.dyn_ref::<Function>() else {
        return 0.0;
    };
    Reflect::apply(now_fn, &perf, &Array::new())
        .ok()
        .and_then(|v| v.as_f64())
        .filter(|v| v.is_finite())
        .unwrap_or(0.0)
}

/// Record `message` on `globalThis.__pcbLastPanicMessage` and log it via `console.error`.
#[cfg(target_arch = "wasm32")]
fn report_panic_to_js(message: &str) {
    let global = js_sys::global();
    let js_msg = JsValue::from_str(message);
    let _ = Reflect::set(
        &global,
        &JsValue::from_str(runtime::LAST_PANIC_GLOBAL_KEY),
        &js_msg,
    );

    if let Ok(console) = Reflect::get(&global, &JsValue::from_str("console"))
        && let Ok(error_val) = Reflect::get(&console, &JsValue::from_str("error"))
        && let Some(error_fn) = error_val.dyn_ref::<Function>()
    {
        let args = Array::of1(&js_msg);
        let _ = Reflect::apply(error_fn, &console, &args);
    }
}

/// Initialize the `wasm32` runtime: register `performance.now()` as the `pcb-core` telemetry clock
/// and install a panic hook that logs to `console.error` and records the panic message in worker
/// JS state before `panic = "abort"` traps.
///
/// On native targets (for `cargo test`), this is a no-op.
#[cfg_attr(target_arch = "wasm32", wasm_bindgen(start))]
pub fn init_runtime() {
    #[cfg(target_arch = "wasm32")]
    {
        pcb_core::time::register_wasm_clock(performance_now_ms);
        std::panic::set_hook(Box::new(|info| {
            let message = runtime::format_panic_hook_info(info);
            report_panic_to_js(&message);
        }));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn init_runtime_is_callable_on_native_targets() {
        init_runtime();
        let timer = pcb_core::time::ElapsedTimer::start();
        assert!(timer.elapsed_ms() >= 0.0);
    }
}
