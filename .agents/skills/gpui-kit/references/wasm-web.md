# GPUI Kit on WebAssembly (`gpui_platform_web`)

Verified workflow and sharp edges for compiling real `gpui-kit 1.0.0` (`gpui = "=0.3.0"`) UIs directly to `wasm32-unknown-unknown` and running them in a browser via `gpui_platform_web` + `gpui_renderer_wgpu` (WebGPU / WebGL2).

## 1. Crate & Feature Setup

- **Single-threaded WASM on stable Rust**: `gpui-kit`'s default features include `web-threads` (`gpui_platform/multithreaded` + `gpui_platform_web/multithreaded`), which requires nightly `-Z build-std` and `SharedArrayBuffer` (`COOP`/`COEP` headers). For standard stable Rust builds, disable default features on WASM and omit `web-threads`:
  ```toml
  [lib]
  name = "my_app"
  path = "src/lib.rs"
  crate-type = ["cdylib", "rlib"]

  [[bin]]
  name = "my-app"
  path = "src/main.rs"

  [target.'cfg(not(target_family = "wasm"))'.dependencies]
  gpui-kit = "1"
  async-net = "2"

  [target.'cfg(target_family = "wasm")'.dependencies]
  gpui-kit = { version = "1", default-features = false, features = ["gpui-pre", "component", "assets"] }
  wasm-bindgen = "0.2"
  ```
- **Gate desktop-only APIs behind `#[cfg(not(target_family = "wasm"))]`**:
  - `AF_UNIX` IPC (`async-net`, `std::os::unix`), `tempfile`, and filesystem `std::fs` persistence.
  - `std::time::Instant::now()` **panics at runtime on `wasm32-unknown-unknown`** — gate debounce/coalescing timers or use `web_time::Instant`.
  - If using `uuid` v4 on WASM, enable `features = ["v4", "js"]`.

## 2. WASM Entrypoint, Canvas & High-DPI

```rust
#[cfg(target_family = "wasm")]
#[wasm_bindgen::prelude::wasm_bindgen(inline_js = "export function browser_origin() { return window.location.origin; }")]
extern "C" {
    fn browser_origin() -> String;
}

#[cfg(target_family = "wasm")]
#[wasm_bindgen::prelude::wasm_bindgen(start)]
pub fn run_wasm() {
    gpui_kit::platform::web_init(); // installs console_error_panic_hook + console logger
    let app = gpui_kit::platform::single_threaded_web()
        .with_assets(gpui_kit::assets::Assets::new(browser_origin()));
    launch_app(app);
}
```

- **Canvas auto-mount**: `gpui_platform_web` creates and appends its `<canvas>` to `document.body` automatically; host HTML only needs a full-viewport `body` (`margin: 0; width: 100%; height: 100%; overflow: hidden`) and `<script type="module">import init from './pkg/my_app.js'; init();</script>`.
- **Window options & quit hooks**: Omit `WindowBounds::Windowed(Bounds::centered(...))`, `cx.on_window_closed(... cx.quit())`, and `cmd-q` quit handlers on WASM (`#[cfg(not(target_family = "wasm"))]`).
- **Retina / HiDPI scaling**: `gpui_platform_web::WebWindow` tracks `window.devicePixelRatio` and uses `ResizeObserver`'s `devicePixelContentBoxSize` when available (clamped to `max_texture_dimension_2d`), keeping GPUI logical `Pixels` sharp at full physical resolution across browser zoom and display changes.

## 3. Mandatory Font Registration (Panics Otherwise)

WASM has no OS font directory for `cosmic-text` / `fontdb` to scan. Launching without bundled fonts panics on the first layout pass:

```text
failed to resolve font '.SystemUIFont' or any of the fallbacks:
.ZedMono, .ZedSans, Helvetica, Segoe UI, Ubuntu, Adwaita Sans, Cantarell, Noto Sans, DejaVu Sans, Arial
```
*(Followed by `RefCell already borrowed` errors in resize/focus callbacks as a consequence of unwinding while `App` is mutably borrowed.)*

- Register at least one sans + mono TTF/OTF via `cx.text_system().add_fonts(...)` **before** `gpui_kit::init(cx)`:
  ```rust
  #[cfg(target_family = "wasm")]
  let _ = cx.text_system().add_fonts(vec![
      std::borrow::Cow::Borrowed(include_bytes!("../fonts/Sans.ttf").as_slice()),
      std::borrow::Cow::Borrowed(include_bytes!("../fonts/SansBold.ttf").as_slice()),
      std::borrow::Cow::Borrowed(include_bytes!("../fonts/Mono.ttf").as_slice()),
      std::borrow::Cow::Borrowed(include_bytes!("../fonts/MonoBold.ttf").as_slice()),
  ]);
  gpui_kit::init(cx);
  Theme::change(ThemeMode::Dark, None, cx);
  #[cfg(target_family = "wasm")]
  {
      let theme = Theme::global_mut(cx);
      theme.font_family = "YourSansFamily".into();
      theme.mono_font_family = "YourMonoFamily".into();
  }
  ```
- **Apply `Theme::global_mut(cx)` font overrides *after every* `Theme::change(...)` call** (both at startup and in live Light/Dark theme toggles): `gpui_component::theme::init` and `Theme::change` reset `font_family` and `mono_font_family` using `mono_font::first_installed()` (which probes `DejaVu Sans Mono`, `Noto Sans Mono`, `Liberation Mono`, `Ubuntu Mono`, logging one benign `[WARN]` per miss). Bundling a font registered as `DejaVu Sans Mono` satisfies the first probe with zero warnings.

## 4. Lucide SVG Icons (`gpui_kit::assets::Assets`)

On native, `gpui_kit::assets::Assets` is a unit struct backed by `RustEmbed`. On WASM, it is a struct (`Assets::new(endpoint)`) that downloads `{endpoint}/assets/icons/*.svg` on demand via `reqwest::get`.

- **Never use `Assets::default()` on WASM**: `default()` sets `endpoint = ""`, producing relative URLs `"/assets/icons/..."` that `reqwest::get` rejects (`RelativeUrlWithoutBase`) without hitting the server, leaving icons blank and logging `Wasm assets loading, will be available soon...`.
- **Pass `window.location.origin`** via `inline_js` (note: `#[wasm_bindgen(getter)]` cannot be used on free functions — use `inline_js` as shown above), and serve `gpui-kit-assets`'s `assets/icons/*.svg` at `/assets/icons/`. Note that `window.location.origin` assumes icons are hosted at the domain root; on subpath hosts (e.g., GitHub Pages `/repo/`), pass the subpath base URL or prefer `icon_assets!` to avoid 404s.
- **Zero-latency alternative**: Use `gpui_kit::assets::icon_assets!(AppAssets, [Search, Save, ...])` to embed only the icons your app uses as static bytes (`&'static [u8]`) with instant frame-1 rendering and no network fetches.

## 5. Build Commands & Measured Bundle Sizes

1. Install target and exact `wasm-bindgen-cli` matching `Cargo.lock`:
   ```bash
   rustup target add wasm32-unknown-unknown
   cargo install --locked wasm-bindgen-cli --version 0.2.130 # match wasm-bindgen version in Cargo.lock
   ```
2. Build and generate ES module bindings (omit `-p my-app` in a single-crate repo):
   ```bash
   cargo build -p my-app --lib --release --target wasm32-unknown-unknown
   wasm-bindgen --target web --out-dir dist/pkg target/wasm32-unknown-unknown/release/my_app.wasm
   ```
3. Serve `dist/` with `Content-Type: application/wasm` for `.wasm`, `application/javascript` for `.js`, and `image/svg+xml` for `.svg`.

**Empirical baseline sizes** (full `gpui-kit 1.0.0` + `gpui-component` + `wgpu` + `cosmic-text` + `resvg`, before `opt-level = "z"` / `lto` / `wasm-opt`):

| Profile | Raw `.wasm` | `gzip -9` | `brotli -q 6` | JS glue |
| :--- | ---: | ---: | ---: | ---: |
| `--dev` | ~90 MB | — | — | ~183 KB |
| `--release` (default) | ~28 MB | ~7.6 MB | ~5.6 MB | ~168 KB |

For split-binary architectures (local Rust CLI server + browser WASM frontend), the CLI server can embed or serve the compressed `.wasm`, `/assets/icons/*.svg`, fonts, and any local disk resources (e.g., local project files or asset packs) over localhost HTTP/WebSocket.
