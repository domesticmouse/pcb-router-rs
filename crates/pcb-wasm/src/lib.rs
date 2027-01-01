//! WebAssembly worker bridge for `pcb-router-rs`.
//!
//! This crate is excluded from the root Cargo workspace (ADR-0013) so `wasm-bindgen` and
//! `js-sys` never enter the root `Cargo.lock` or relax `unsafe_code = "forbid"` on core crates.
//! Zero hand-written `unsafe` is permitted anywhere in this crate; all internal modules enforce
//! `#![forbid(unsafe_code)]`.

pub mod encode;
pub mod runtime;
pub mod session;
pub mod triangulate;

use std::ops::ControlFlow;

use js_sys::{Float32Array, Function, Uint32Array};
use wasm_bindgen::{JsValue, prelude::wasm_bindgen};

#[cfg(target_arch = "wasm32")]
use js_sys::{Array, Reflect};
#[cfg(target_arch = "wasm32")]
use wasm_bindgen::JsCast as _;

use crate::encode::{DynamicFrameData, PourPayload, StaticBoardData};
use crate::session::{RunResultData, Session};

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

/// Thin `#[wasm_bindgen]` handle for an encoded static board scene.
///
/// The Web Worker reads `meta_json()` once via `JSON.parse()`, copies typed arrays out of WASM
/// linear memory via the buffer getters, calls `.free()`, and transfers every `.buffer` over
/// `postMessage`.
#[wasm_bindgen]
pub struct EncodedStaticBoard {
    inner: StaticBoardData,
}

#[wasm_bindgen]
impl EncodedStaticBoard {
    /// Return the static board metadata and buffer range descriptors as JSON.
    pub fn meta_json(&self) -> String {
        self.inner.meta_json()
    }

    /// Copy the shared `POLY` `(x, y)` `f32` mm vertex buffer out of WASM linear memory.
    pub fn poly_vertices(&self) -> Float32Array {
        Float32Array::from(self.inner.poly_vertices.as_slice())
    }

    /// Copy the shared `POLY` `u32` triangle index buffer out of WASM linear memory.
    pub fn poly_indices(&self) -> Uint32Array {
        Uint32Array::from(self.inner.poly_indices.as_slice())
    }

    /// Copy the shared `8 × f32` SDF instance buffer out of WASM linear memory.
    pub fn sdf_instances(&self) -> Float32Array {
        Float32Array::from(self.inner.sdf_instances.as_slice())
    }
}

fn tracks_array(frame: &DynamicFrameData) -> Float32Array {
    Float32Array::from(frame.tracks_buffer.as_slice())
}

fn vias_array(frame: &DynamicFrameData) -> Float32Array {
    Float32Array::from(frame.vias_buffer.as_slice())
}

fn pour_vertices_array(frame: &DynamicFrameData) -> Option<Float32Array> {
    match &frame.pours {
        PourPayload::Updated { vertices, .. } => Some(Float32Array::from(vertices.as_slice())),
        PourPayload::Unchanged | PourPayload::Cleared => None,
    }
}

fn pour_indices_array(frame: &DynamicFrameData) -> Option<Uint32Array> {
    match &frame.pours {
        PourPayload::Updated { indices, .. } => Some(Uint32Array::from(indices.as_slice())),
        PourPayload::Unchanged | PourPayload::Cleared => None,
    }
}

/// Thin `#[wasm_bindgen]` handle for an encoded dynamic copper frame.
///
/// The Web Worker reads `meta_json()` once via `JSON.parse()`, copies typed arrays out of WASM
/// linear memory via the buffer getters, calls `.free()`, and transfers every `.buffer` over
/// `postMessage`.
#[wasm_bindgen]
pub struct EncodedFrame {
    inner: DynamicFrameData,
    event_meta_json: String,
}

#[wasm_bindgen]
impl EncodedFrame {
    /// Return the dynamic frame metadata and buffer range descriptors as JSON.
    pub fn meta_json(&self) -> String {
        self.inner.meta_json()
    }

    /// Return the `EventMeta` object for this frame as JSON.
    pub fn event_meta_json(&self) -> String {
        self.event_meta_json.clone()
    }

    /// Copy the `8 × f32` `CAPSULE` track SDF instance buffer out of WASM linear memory.
    pub fn tracks_buffer(&self) -> Float32Array {
        tracks_array(&self.inner)
    }

    /// Copy the `8 × f32` `CIRCLE` via (outer + drill) SDF instance buffer out of WASM memory.
    pub fn vias_buffer(&self) -> Float32Array {
        vias_array(&self.inner)
    }

    /// Copy the triangulated **Filled Copper Zone** `(x, y)` `f32` mm vertex buffer when
    /// `poursChanged` is `true` and `pourRanges` is non-null; returns `undefined` (`None`)
    /// otherwise.
    pub fn pour_vertices(&self) -> Option<Float32Array> {
        pour_vertices_array(&self.inner)
    }

    /// Copy the triangulated **Filled Copper Zone** `u32` triangle index buffer when
    /// `poursChanged` is `true` and `pourRanges` is non-null; returns `undefined` (`None`)
    /// otherwise.
    pub fn pour_indices(&self) -> Option<Uint32Array> {
        pour_indices_array(&self.inner)
    }
}

/// Thin `#[wasm_bindgen]` handle for a completed routing run's final frame and summary metadata.
#[wasm_bindgen]
pub struct EncodedRunResult {
    inner: RunResultData,
}

#[wasm_bindgen]
impl EncodedRunResult {
    /// Return `{ totalEvents, elapsedMs, eventMeta }` as JSON.
    pub fn run_meta_json(&self) -> String {
        self.inner.meta_json.clone()
    }

    /// Return the final dynamic frame metadata and buffer range descriptors as JSON.
    pub fn meta_json(&self) -> String {
        self.inner.frame.meta_json()
    }

    /// Copy the `8 × f32` `CAPSULE` track SDF instance buffer out of WASM linear memory.
    pub fn tracks_buffer(&self) -> Float32Array {
        tracks_array(&self.inner.frame)
    }

    /// Copy the `8 × f32` `CIRCLE` via (outer + drill) SDF instance buffer out of WASM memory.
    pub fn vias_buffer(&self) -> Float32Array {
        vias_array(&self.inner.frame)
    }

    /// Copy the triangulated **Filled Copper Zone** `(x, y)` `f32` mm vertex buffer if changed.
    pub fn pour_vertices(&self) -> Option<Float32Array> {
        pour_vertices_array(&self.inner.frame)
    }

    /// Copy the triangulated **Filled Copper Zone** `u32` triangle index buffer if changed.
    pub fn pour_indices(&self) -> Option<Uint32Array> {
        pour_indices_array(&self.inner.frame)
    }
}

/// Stateful Web Worker session handle exposed to JavaScript via `wasm-bindgen`.
#[wasm_bindgen]
pub struct WasmSession {
    inner: Session,
}

impl Default for WasmSession {
    fn default() -> Self {
        Self::new()
    }
}

#[wasm_bindgen]
impl WasmSession {
    /// Construct a new empty `WasmSession`.
    #[wasm_bindgen(constructor)]
    pub fn new() -> Self {
        Self {
            inner: Session::new(),
        }
    }

    /// Parse a KiCad `.kicad_pcb` (and optional `.kicad_pro`) document and return only the
    /// encoded static board scene (skipping reference pour triangulation).
    pub fn load_board(
        &mut self,
        pcb_text: &str,
        pro_text: Option<String>,
    ) -> Result<EncodedStaticBoard, JsValue> {
        self.inner
            .load_board(pcb_text, pro_text.as_deref())
            .map(|inner| EncodedStaticBoard { inner })
            .map_err(|e| JsValue::from_str(&e))
    }

    /// Initialize the reference timeline from the loaded board's reference copper and return
    /// encoded frame 0 (triangulating reference pours on demand).
    pub fn load_reference(&mut self, run_id: u32) -> Result<EncodedFrame, JsValue> {
        self.inner
            .load_reference(run_id)
            .map(|res| EncodedFrame {
                inner: res.frame,
                event_meta_json: res.event_meta_json,
            })
            .map_err(|e| JsValue::from_str(&e))
    }

    /// Run `PourPipeline::route_observed` (`"grid"` or `"shape"`), invoking
    /// `on_progress(progressMetaJson, encodedFrame)` at most once every `33 ms` (and immediately
    /// on `PhaseStarted` / `PoursUpdated`), and returning the final `pour_revision`-diffed frame
    /// and summary metadata.
    pub fn start_run(
        &mut self,
        run_id: u32,
        mode: &str,
        on_progress: &Function,
    ) -> Result<EncodedRunResult, JsValue> {
        let mut callback_error: Option<JsValue> = None;
        let res = self.inner.start_run(run_id, mode, |update| {
            let meta_js = JsValue::from_str(&update.meta_json);
            let frame_js = JsValue::from(EncodedFrame {
                inner: update.frame,
                event_meta_json: String::new(),
            });
            if let Err(err) = on_progress.call2(&JsValue::NULL, &meta_js, &frame_js) {
                callback_error = Some(err);
                return ControlFlow::Break(());
            }
            ControlFlow::Continue(())
        });
        if let Some(err) = callback_error {
            return Err(err);
        }
        res.map(|inner| EncodedRunResult { inner })
            .map_err(|e| JsValue::from_str(&e))
    }

    /// Encode a specific frame from the active timeline, skipping **Filled Copper Zone**
    /// triangulation when `known_pour_revision` matches the snapshot's `pour_revision` (pass
    /// `None` / `undefined` when no pour revision is cached).
    pub fn get_frame(
        &self,
        run_id: u32,
        frame_index: u32,
        known_pour_revision: Option<u32>,
    ) -> Result<EncodedFrame, JsValue> {
        self.inner
            .get_frame(run_id, frame_index, known_pour_revision.map(|r| r as usize))
            .map(|res| EncodedFrame {
                inner: res.frame,
                event_meta_json: res.event_meta_json,
            })
            .map_err(|e| JsValue::from_str(&e))
    }
}

#[cfg(test)]
mod tests {
    use std::fs;
    use std::path::PathBuf;

    use super::*;

    #[test]
    fn init_runtime_is_callable_on_native_targets() {
        init_runtime();
        let timer = pcb_core::time::ElapsedTimer::start();
        assert!(timer.elapsed_ms() >= 0.0);
    }

    #[test]
    fn wasm_session_get_frame_accepts_optional_known_pour_revision() {
        let fixture = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../fixtures/kicad/sample_breakout.kicad_pcb");
        let pcb_text = fs::read_to_string(fixture).unwrap();

        let mut session = WasmSession::new();
        let _board = session.load_board(&pcb_text, None).unwrap();
        let ref_frame = session.load_reference(1).unwrap();
        let pour_rev = ref_frame.inner.pour_revision;

        let fresh = session.get_frame(1, 0, None).unwrap();
        assert!(matches!(fresh.inner.pours, PourPayload::Updated { .. }));

        let unchanged = session.get_frame(1, 0, Some(pour_rev)).unwrap();
        assert_eq!(unchanged.inner.pours, PourPayload::Unchanged);

        let mismatched = session.get_frame(1, 0, Some(u32::MAX)).unwrap();
        assert!(matches!(
            mismatched.inner.pours,
            PourPayload::Updated { .. }
        ));
    }
}
