---
name: gpui-kit
description: >-
  Build desktop and WebAssembly (browser) apps and prototypes with gpui-kit 1.0.0 (GPUI =0.3.0):
  facade setup, theming, Lucide icons, borrow/focus/undo patterns, DockArea/DataTable/Tree/Command/v_form
  widgets, EditorState + in-process Rust LSP traits, custom pan/zoom vector canvases,
  zero-Tokio local AF_UNIX IPC, and gpui_platform_web WASM/WebGPU deployment. Use when writing,
  debugging, or designing gpui-kit desktop or browser WASM UIs, code/DSL editors, panels,
  custom GPUI elements/canvases, or GPUI IPC bridges.
---

# GPUI Kit 1.0.0 Reference

Verified patterns and sharp edges from `gpui-kit 1.0.0` (pinning `gpui = "=0.3.0"` on macOS and `wasm32-unknown-unknown` via `gpui_platform_web`).

## Prerequisites & Tool Audit

Before compiling, testing, or linting a `gpui-kit` project, confirm Rust (`>= 1.89` for `File::try_lock()` and Rust 2024 patterns), Cargo, and Clippy are installed and on `PATH` (plus macOS Xcode Command Line Tools for native macOS builds, or `wasm32-unknown-unknown` + `wasm-bindgen` for WebAssembly builds):

```sh
rustc --version
cargo --version
cargo clippy --version
# Native macOS builds:
xcode-select -p
# Optional (only for WebAssembly / browser builds):
rustup target list --installed | grep wasm32-unknown-unknown
wasm-bindgen --version
```

- **Rust, Cargo & Clippy (`rustup`)**: Install or update via `curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh` (or `rustup update stable`) and add Clippy with `rustup component add clippy`.
- **Shell configuration**: Add `export PATH="$HOME/.cargo/bin:$PATH"` (or `source "$HOME/.cargo/env"`) to `~/.zshrc` (macOS/zsh) or `~/.bashrc` (bash), reload with `source ~/.zshrc`, and re-run `rustc --version`.
- **macOS Command Line Tools** (native macOS builds): Run `xcode-select --install` if `xcode-select -p` fails.
- **WebAssembly target & `wasm-bindgen-cli`** (optional, for browser builds): `rustup target add wasm32-unknown-unknown` and `cargo install --locked wasm-bindgen-cli --version <version-matching-Cargo.lock>` (see [references/wasm-web.md](references/wasm-web.md)).

## 1. Crate Facade, Window Bootstrap & Build Profile

- **Single dependency**: Depend on `gpui-kit = "1"` alone on native targets (`use gpui_kit::*;`; on `wasm32-unknown-unknown`, disable default features and add `wasm-bindgen = "0.2"` per [references/wasm-web.md](references/wasm-web.md)) — adding a direct `gpui` crate risks duplicate-crate type mismatches against `=0.3.0`. Use `gpui_kit::actions!(namespace, [ActionA, ActionB])` so macro expansions resolve through `gpui_kit`.
- **Mandatory bootstrap sequence**:
  ```rust
  let app = gpui_kit::platform::application().with_assets(gpui_kit::assets::Assets);
  app.run(move |cx| {
      gpui_kit::init(cx);
      Theme::change(ThemeMode::Dark, None, cx); // defaults to Light unless set!
      // ... bind keys, open window via gpui_kit::open_window (mounts base::Root)
  });
  ```
  - Always attach `.with_assets(gpui_kit::assets::Assets)` or bundled icons render blank.
  - Always open windows with `gpui_kit::open_window(...)` so `base::Root` is mounted — `WindowExt::open_dialog`, `open_sheet`, and `push_notification` (from `use gpui_kit::component::WindowExt as _;`, not in `gpui_kit::*`) will silently fail without it.
  - **Quit cleanly on macOS (`Cmd+Q` + last window close)**: GPUI neither quits when the last window closes nor binds `cmd-q` by default on macOS (leaving any `AF_UNIX` IPC lockfile held). Always wire both:
    ```rust
    gpui_kit::actions!(app, [Quit]);

    cx.on_action(|_: &Quit, cx| cx.quit());
    cx.bind_keys([KeyBinding::new("cmd-q", Quit, None)]);
    cx.on_window_closed(|cx, _window_id| {
        if cx.windows().is_empty() {
            cx.quit();
        }
    })
    .detach();
    ```
  - Switch themes live via `Theme::change(ThemeMode::Dark | ThemeMode::Light, Some(window), cx)` or follow OS with `Theme::sync_system_appearance(Some(window), cx)`.
- **Fast dev builds**: Mirror `[profile.dev]` (`debug = "limited"`, `split-debuginfo = "unpacked"`) and `[profile.dev.package]` with `opt-level = 3` for `gpui`, `gpui_platform`, `gpui_platform_apple`, `gpui_sum_tree`, `taffy`, `resvg`, `ttf-parser`, `ropey`. Only include `tree-sitter` if that feature is enabled (otherwise Cargo warns on an unmatched package spec).

## 2. Icons, Traits & Borrow Patterns

- **Use `gpui_kit::assets::IconName` for Lucide icons**: `gpui_kit::component::IconName` is only a small legacy subset (missing `GitBranch`, `MessageSquare`, `Save`, `Table`, `SunMoon`, etc.). Import `gpui_kit::assets::IconName` — `Icon::new(...)` and `CommandItem::icon(...)` accept it via `IconNamed`. Note it is `Clone` (not `Copy`), so pass `icon.clone()`.
- **Fluent & base traits**:
  - Import `gpui_kit::prelude::FluentBuilder as _` whenever using `.when(...)` or `.when_some(...)`.
  - Import `gpui_kit::base::Selectable` for `.selected(bool)` on `Button` and `ListItem` (otherwise `rustc` reports `selected` is a private field, not a method) and `gpui_kit::base::StyledExt` for `.font_semibold()`.
- **`#[test]` macro shadow**: `use gpui_kit::*;` shadows Rust's built-in `#[test]` with `gpui_kit::test` (causing `recursion limit reached while expanding #[test]` on standard unit tests). Annotate plain unit tests with `#[::core::prelude::v1::test]` (or keep `use gpui_kit::*;` out of test modules).
- **Subscription lifetimes**: Both `cx.observe(...)` and `cx.subscribe_in(...)` return a `Subscription` that unsubscribes on drop. Store them in `_subscriptions: Vec<Subscription>` on the owning view struct.
- **`WeakEntity` for `Send + Sync + 'static` callbacks**: APIs like `TextView::markdown(id, source).selectable(true).on_task_toggle(...)` require `Send + Sync + 'static` closures (cannot use `cx.listener(...)`). Downgrade with `let view = cx.entity().downgrade();` and update inside the closure via `let _ = view.update(cx, |this, cx| { ...; cx.notify(); });`.
- **No entity re-entrancy**: Updating entity `A` from inside `A.update(cx, ...)` panics at runtime (leased-out entity). Never call `table.update` from inside a `TableDelegate` method; mutate `delegate_mut()` or defer cross-entity updates.
- **Avoiding `cx` borrow conflicts in `render`**:
  - Extract `Copy` colors (`let bg = cx.theme().background; let border = cx.theme().border;`) before calling `&mut self` helpers or `cx.listener(...)`.
  - **Rust 2024 `impl IntoElement` helpers**: helper methods like `fn render_hud(&mut self, window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement` implicitly capture `&mut self`/`window`/`cx` in Rust 2024, causing `E0499`/`E0502` when calling multiple helpers or `cx.listener(...)` in the same `render()`. Return concrete types (`Div`, `Stateful<Div>`, `AnyElement`) or `+ use<>` instead.
  - When rendering nested lists with click handlers (e.g., groups → items → action buttons), build `Vec<Div>` / `Vec<Button>` with `for` loops instead of nested `.map(move |...|)` closures so `&mut Context<Self>` is never moved into an `FnMut` closure.
  - Focus an entity with `entity.update(cx, |s, cx| s.focus(window, cx))` rather than `entity.read(cx).focus(window, cx)` (avoids simultaneous `&App` and `&mut Context` borrow).
- **Hover repaint performance**: Call `cx.notify()` (on `Context<Self>`) or `cx.notify(view.entity_id())` (on `&mut App`) on pointer hover/move; reserve `window.refresh()` for global theme/window changes so sibling views keep their layout/paint caches.

## 3. Cross-Pane Focus & Undo Handoff

- `InputState`, `TextareaState`, and `EditorState` each own a local `UndoManager` that intercepts `cmd-z` while focused.
- For coherent document-level undo (`Cmd+Z` / `Cmd+Shift+Z`) across tables, forms, canvases, and IPC:
  1. Bind `cmd-z` / `cmd-shift-z` on the root view's `key_context("AppRoot")` so it catches undo whenever focus is outside a text input.
  2. Subscribe to **both** `InputEvent::PressEnter` and `InputEvent::Blur` on editable `InputState`s to commit changed values to the document undo stack, guarding against double-commit (Enter triggers Blur).
  3. On `PressEnter` (and `Escape` cancel), explicitly return focus to the parent table/panel (`parent.focus_handle(cx).focus(window, cx)`) so an immediate `Cmd+Z` undoes the committed document mutation.

## 4. Deep Reference Guides (Load on Demand)

- **Workbench widgets** (`DockArea` + `DockSkin` + `panel_handle`, `h_resizable` & `TabBar`, `DataTable` UUID-keyed inline cell editing, `Tree` selection via `cx.observe`, `Command` palette in `open_dialog`, `v_form` Inspector): read [references/workbench-widgets.md](references/workbench-widgets.md).
- **Code/DSL editor & in-process Rust LSP** (`Editor`/`EditorState`, custom `InputHighlighter`, `CompletionProvider`, `HoverProvider`, `InlayHintProvider`, `DiagnosticSet` squiggles, bidirectional sync, and `Input && mode == editor` unified `Cmd+Z`): read [references/editor-and-lsp.md](references/editor-and-lsp.md).
- **Custom 2D pan/zoom canvases & RTS HUD overlays** (`canvas` vs custom `Element`, camera projection, `paint_quad` vs `PathBuilder`, `ShapedLine`, occlusion-aware `Hitbox`, `UndoHistory` drag-grouping): read [references/custom-canvas.md](references/custom-canvas.md).
- **Zero-Tokio local `AF_UNIX` IPC** (`async-net` + `File::try_lock` + `async_channel` + `oneshot` bridged to GPUI's GCD main thread via a `Global`): read [references/local-ipc.md](references/local-ipc.md).
- **WebAssembly / Browser (`gpui_platform_web` + WebGPU)** (single-threaded WASM features, `web_init`/`single_threaded_web`, mandatory font bundling, `Assets::new(origin)` vs `icon_assets!`, HiDPI, and release bundle sizes): read [references/wasm-web.md](references/wasm-web.md).
