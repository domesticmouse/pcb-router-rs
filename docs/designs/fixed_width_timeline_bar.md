# Fixed-Width Timeline Bar in GPUI Kit App

*   **Author:** Brett Morgan
*   **Status:** Implemented
*   **Date:** 2026-12-28

--------------------------------------------------------------------------------

## Overview

The GPUI Kit desktop viewer ([`crates/pcb-ui`](../../crates/pcb-ui/src/app.rs)) renders a full-width `44px` bottom timeline bar (spanning below the `220px` left layer sidebar) during routed modes (`GridRouter` and `ShapeRouter`) to scrub and step through recorded routing events. Previously, the controls placed to the right of the `flex_1` scrub slider expanded and contracted as event labels, frame counts, and the `Live` toggle text changed, continuously resizing the slider track while the user dragged or stepped through frames.

This design locks the width of every variable-content sibling in the timeline bar and adds a hover tooltip on the event label so the scrub slider keeps fixed pixel endpoints during live runs, stepping, and scrubbing without losing access to the full event description.

## The Problem

In `PcbViewerApp::render_timeline_bar` ([`crates/pcb-ui/src/app.rs`](../../crates/pcb-ui/src/app.rs)), the scrub slider sits in a `flex_1` container alongside three right-hand siblings whose widths are content-driven:

1.  **`live_btn`** switches its text between `"Live"` and `"Live ●"` without a fixed width.
2.  **`frame_counter`** renders `"N / M"` in proportional text with no width constraint, so it widens whenever digit counts roll over (`9 / 9` -> `10 / 10` -> `1000 / 1000`) and jitters between narrow (`1`) and wide (`8`) digits.
3.  **`event_label`** uses `.max_w(px(360.0)).truncate()` rather than a fixed `.w(px(...))`, so short labels shrink the box and longer labels expand it back toward `360px` on every frame change.

Because the slider takes whatever horizontal space remains, every frame transition or incoming live event shifts the slider's right edge and moves the thumb underneath the pointer. Users dragging the scrubber or clicking `<` / `>` experience jittering controls and imprecise seeking.

**Proposed solution:** Prevent flex shrinking on every non-slider element in the timeline bar, assign fixed pixel widths to the three variable-content slots (`live_btn`, `frame_counter`, and `event_label`), render `frame_counter` in a right-aligned monospace slot, and truncate `event_label` inside a fixed-width slot paired with a hover tooltip showing the full text.

## Goals

*   Keep the scrub slider's left and right pixel endpoints stationary across all event-label changes, frame-count digit rollovers (up to 5-digit runs, `99999 / 99999`), and `Live` toggle transitions.
*   Eliminate internal text jitter in `frame_counter` using right-aligned monospace digits.
*   Preserve readability of truncated event labels (such as `"Signal Routing · Iter 12 · Routed SPI_FLASH_CS_N"`) via a hover tooltip showing the full text.
*   Keep the timeline bar within a single `44px` row, staying within a `~756px` total width budget (leaving at least `120px` for the scrub slider at `756px` and `~644px` at the default `1280×820` window size).
*   Preserve all existing keyboard shortcuts (`f`, `left`, `right`, `1`–`9`) and `BoardCanvas` isolation (where the board canvas lives in a separate GPUI entity that does not re-render on timeline chrome updates).

## Non-Goals

*   Adding a hideable right-hand event-log sidebar, left-sidebar event tab, or bottom drawer (deferred to a separate design).
*   Adding event search, filtering, or click-to-jump event history.
*   Enforcing a global `window_min_size` in [`crates/pcb-ui/src/main.rs`](../../crates/pcb-ui/src/main.rs).
*   Modifying `TimelineStore`, `EventMeta` in `crates/pcb-trace`, or `format_event_label` in [`crates/pcb-ui/src/state.rs`](../../crates/pcb-ui/src/state.rs).
*   Changing the read-only `KiCad Reference` timeline bar copy or layout.

## Open Questions

None.

## Critical User Journeys (CUJs)

### CUJ 1: Scrubbing Across Variable-Length Event Labels

*   **Given**: The app is in `GridRouter` or `ShapeRouter` mode with a recorded routing timeline containing both short labels (e.g., `"Pour Fill · Pours updated"`) and long labels (e.g., `"Signal Routing · Iter 12 · Routed SPI_FLASH_CS_N"`).
*   **When**: The user drags the timeline slider thumb back and forth across the timeline, or repeatedly clicks `<` / `>` or presses `Left` / `Right`.
*   **Then**: The slider track's width and endpoints remain fixed, the thumb tracks the pointer without layout jump, and long event labels truncate with an ellipsis inside their fixed-width slot.

### CUJ 2: Live Routing Run Across Digit Rollovers and `Live` Toggle

*   **Given**: A routing run is actively emitting events from `1 / 1` past `10 / 10`, `100 / 100`, and `1000 / 1000`.
*   **When**: New events stream in at 60 Hz and the user toggles the `Live` button off and back on.
*   **Then**: Neither the growing digit count in `frame_counter` nor toggling `Live` between active and inactive states shifts the slider track or adjacent buttons.

### CUJ 3: Reading a Truncated Event Label

*   **Given**: The active frame's `event_label` exceeds the fixed-width text slot and renders truncated with an ellipsis.
*   **When**: The user hovers the pointer over the `event_label` area in the timeline bar.
*   **Then**: A tooltip appears showing the full `event_label` string without changing the timeline bar's layout or stealing keyboard focus from the viewer root.

## Technical Plan (Architecture)

All changes stay inside [`crates/pcb-ui/src/app.rs`](../../crates/pcb-ui/src/app.rs) (`PcbViewerApp::render_timeline_bar` and module-level layout constants). No new GPUI entities, background tasks, state fields, or `pcb-trace` API changes are introduced.

### Fixed-Slot Flex Layout

The bottom timeline bar spans the full window width below the `220px` left sidebar and `BoardCanvas`. Every non-slider sibling on its horizontal flex rail is marked non-shrinking, and the three variable-content siblings are given explicit fixed pixel widths. Because the `flex_1` slider distributes only the remaining horizontal space after fixed siblings are measured, the slider's endpoints depend solely on the window width and never on runtime text content.

```text
+---------------------------------------------------------------------------------------------------+
| [< auto] [> auto] [==== Slider (flex_1, min 120px) ====] [Live ● 72px] [104px mono] [320px trunc] |
+---------------------------------------------------------------------------------------------------+
  shrink_0 shrink_0  absorbs all remaining width            fixed         fixed        fixed +
                     (~644px at 1280px default window)      shrink_0      right-align  hover tooltip
```

### Width Budget Constants

Define four named `f32` constants at the top of [`crates/pcb-ui/src/app.rs`](../../crates/pcb-ui/src/app.rs) so slot dimensions are auditable in one place:

| Constant | Value (`px`) | Rationale |
| :--- | :---: | :--- |
| `TIMELINE_SLIDER_MIN_WIDTH` | `120.0` | Preserves existing minimum scrub track width. |
| `TIMELINE_LIVE_BTN_WIDTH` | `72.0` | Wide enough for `"Live ●"` in `Button::small()` so toggling `"Live"` <-> `"Live ●"` never changes button width. |
| `TIMELINE_COUNTER_WIDTH` | `104.0` | Fits 13 monospace `text_xs` characters (`"99999 / 99999"`, ~94px) with right-alignment and ~10px margin. |
| `TIMELINE_EVENT_LABEL_WIDTH` | `320.0` | Combined with unchanged existing bar padding (`24px` from `px_3()`), unchanged inter-item gaps (`60px` from five `gap_3()` gaps), intrinsic `<` / `>` buttons (`~56px`), `120px` slider floor, `72px` `Live` button, and `104px` counter, yields a `~756px` minimum budget and leaves `~644px` for the slider at the default `1280px` window width. |

### Slot Contracts

1.  **Step buttons (`<`, `>`):** Static single-character labels that do not drift in width. Prevent flex compression while keeping `Button::small()`'s native padding so the glyphs cannot clip.
2.  **`Live` toggle (`live_btn`):** Fixed-width, non-shrinking button wide enough for `"Live ●"` so active/inactive label swaps cause zero horizontal shift.
3.  **Frame counter (`frame_counter`):** Fixed-width, non-shrinking, right-aligned monospace slot with ellipsis truncation so digit-width differences and digit-count rollovers never shift neighboring elements.
4.  **Event label (`event_label`) + Hover Tooltip:** Fixed-width, non-shrinking, ellipsis-truncated slot backed by a non-focusable hover tooltip showing the full text. Hovering does not steal focus from the viewer root, preserving `f`, `left`, `right`, and `1`–`9` shortcuts.

## Risks & Mitigations

*   **Narrow-window overflow (`< 756px`):** [`crates/pcb-ui/src/main.rs`](../../crates/pcb-ui/src/main.rs) sets an initial `1280×820` window size without a `window_min_size` floor (matching the existing top toolbar and `220px` left sidebar). If resized below `~756px`, non-shrinking slots will clip at the right edge of the window. *Mitigation:* Accepted trade-off to keep this fix scoped to `app.rs` without introducing global window-resize policy.
*   **Cross-platform font-metric drift:** `72px` (`"Live ●"`) and `104px` (`"99999 / 99999"`) assume standard macOS/Linux system font metrics at `text_xs` / `Button::small()`. *Mitigation:* Both constants include ~10px horizontal margin; manual verification (CUJ 2) checks `"Live ●"` and multi-digit counts directly.
*   **Runs exceeding `99,999` events:** Six-digit counts exceed the `104px` counter slot. *Mitigation:* Truncation on `frame_counter` ensures the slider never resizes even on extreme runs.
*   **Hover-tooltip & tail-truncation limits:** GPUI does not expose post-layout truncation state before render, so tooltips appear unconditionally on hover (including for short labels), follow GPUI's default tooltip lifecycle during 60 Hz live runs, and require pointer hover (unavailable while actively dragging the slider or using keyboard-only stepping). In addition, right-truncation clips the net name at the tail of long `format_event_label` strings. *Mitigation:* Accepted trade-off for this layout fix; re-ordering `format_event_label` so action and net name lead is tracked as a post-implementation experiment under **Future Improvements**.

## Alternatives Considered

### Alternative A: Locked Timeline Bar + Hideable Right Event-Log Sidebar

*   **Pros**: Eliminates slider jitter while providing a scannable, click-to-jump history of all recorded routing events alongside the left layer sidebar.
*   **Cons**: Consumes ~260–320px of horizontal canvas space when open (on top of the existing `220px` left sidebar), requires a virtualized `uniform_list` and isolated GPUI entity to avoid 60 Hz `RwLock` contention on large routing runs, requires a compact row format so net names are not clipped by `format_event_label` prefixes, and introduces new state transitions (`ScrubMode::pin_to` and manual-scroll vs. live auto-scroll coordination).
*   **Reason for Rejection**: The immediate issue is scrub-slider jitter, which is solved directly by locking timeline bar widths without adding the layout, canvas-width, and virtualization complexity of a full event-log sidebar.

### Alternative B: Left Sidebar Tabs (`Layers | Events`)

*   **Pros**: Reuses the existing `220px` left sidebar with `TabBar` (already imported in [`crates/pcb-ui/src/app.rs`](../../crates/pcb-ui/src/app.rs)), avoiding any additional horizontal canvas loss.
*   **Cons**: Prevents users from toggling copper layer visibility while inspecting routing events, and `220px` is too narrow for readable event descriptions without heavy truncation.
*   **Reason for Rejection**: Introduces panel-switching friction between layer controls and events while leaving rows narrower than the `320px` timeline slot.

### Alternative C: Collapsible Bottom Event-Log Drawer

*   **Pros**: Uses the full window width for event rows (avoiding net-name truncation) and preserves full horizontal canvas width.
*   **Cons**: Reduces vertical canvas height (often tighter than width on widescreen displays) and stacks two bottom chrome regions directly above each other.
*   **Reason for Rejection**: Sacrifices vertical canvas space and adds drawer state management that is unnecessary for fixing slider jitter.

### Alternative D: Two-Row Timeline Bar

*   **Pros**: Places `event_label` on its own full-width row above or below the slider, eliminating label truncation and hover-tooltip reliance while keeping the slider completely independent of label length.
*   **Cons**: Permanently consumes ~20–24px of additional vertical canvas height across all routed sessions and increases bottom-bar visual weight.
*   **Reason for Rejection**: A single `44px` row with a `320px` fixed slot and hover tooltip preserves full vertical canvas height while keeping slider geometry invariant.

## Non-Functional Requirements

*   **Performance & Latency**: `render_timeline_bar` runs on every `PcbViewerApp::render` (including window resizes, layer toggles, scrubs, and background poll updates when `events_changed || status_changed || elapsed_changed`). Each render clones the active frame's `event_label` string and boxes the tooltip closure; there are no per-event `TimelineStore` allocations and no additional `RwLock` acquisitions.
*   **Isolation & Lints**: `render_timeline_bar` continues returning concrete `Div` (avoiding Rust 2024 `impl IntoElement` borrow conflicts) and complies with `crates/pcb-ui/Cargo.toml` lints (`clone_on_ref_ptr`, `lossy_float_literal`). `BoardCanvas` isolation is unchanged.
*   **Backward Compatibility**: Pure UI layout change inside `crates/pcb-ui`; no persisted config, CLI, or `pcb-trace` format changes.

## Future Improvements

*   **Event-Label Ordering Experiment (Post-Implementation Follow-Up)**: Experiment with inverting `format_event_label` in [`crates/pcb-ui/src/state.rs`](../../crates/pcb-ui/src/state.rs) so the high-signal action and net name lead (`"Routed SPI_FLASH_CS_N · Iter 12 · Signal Routing"`) rather than sitting at the truncated tail.
*   **Hideable Event-Log Sidebar**: Once the timeline bar is stable, a dedicated follow-up can introduce a collapsible right-hand `EventLogSidebar` entity backed by `uniform_list`, compact row formatting, and decoupled tail-follow scrolling for navigating long routing runs by event history.

--------------------------------------------------------------------------------

## Detailed Implementation Plan

### Target Files to Create/Modify

#### 1. [`crates/pcb-ui/src/app.rs`](../../crates/pcb-ui/src/app.rs) (Modify)

*   **Type / Scope**: GPUI-Kit root application view (`PcbViewerApp::render_timeline_bar`, imports, and module-level layout constants).
*   **Proposed Changes**:
    *   Import `gpui_kit::component::tooltip::Tooltip` and `gpui_kit::StatefulInteractiveElement as _`.
    *   Add four module-level `f32` layout constants next to `POLL_INTERVAL` / `DEFAULT_FIXTURE_ID`:
        *   `TIMELINE_SLIDER_MIN_WIDTH: f32 = 120.0`
        *   `TIMELINE_LIVE_BTN_WIDTH: f32 = 72.0`
        *   `TIMELINE_COUNTER_WIDTH: f32 = 104.0`
        *   `TIMELINE_EVENT_LABEL_WIDTH: f32 = 320.0`
    *   In `PcbViewerApp::render_timeline_bar`:
        *   Add `.flex_shrink_0()` directly to `step_back_btn` and `step_fwd_btn` (`Button` implements `gpui::Styled`).
        *   Replace the inline `px(120.0)` literal on the `flex_1()` slider container with `px(TIMELINE_SLIDER_MIN_WIDTH)`.
        *   Add `.w(px(TIMELINE_LIVE_BTN_WIDTH)).flex_shrink_0()` directly to `live_btn` so toggling between `"Live"` and `"Live ●"` never alters horizontal layout.
        *   Update the `frame_counter` container to `.w(px(TIMELINE_COUNTER_WIDTH)).flex_shrink_0().truncate().text_xs().font_family(cx.theme().mono_font_family.clone()).text_right().text_color(muted)`.
        *   Replace the `event_label` `div().max_w(px(360.0)).truncate()` with a keyed `div().id("timeline-event-label")` styled with `.w(px(TIMELINE_EVENT_LABEL_WIDTH)).flex_shrink_0().truncate().text_xs().text_color(fg)`. Attach `.tooltip(move |window, cx| Tooltip::new(tooltip_text.clone()).build(window, cx))` using a clone of `event_label`.
    *   **Rationale**: Gives every non-slider sibling on the timeline flex rail a fixed or static non-shrinking width, preventing content-driven resizes of the `flex_1()` slider while preserving full event-label readability on hover.

### Verification Plan

Because `crates/pcb-ui` is excluded from the root Cargo workspace and carries its own `Cargo.lock`, run Cargo commands against its manifest directly. No new automated unit tests are added because `render_timeline_bar` is pure GPUI layout and tooltip wiring without a headless render harness in `crates/pcb-ui`.

*   **Compilation/Build**: `cargo build --manifest-path crates/pcb-ui/Cargo.toml`
*   **Unit Tests**: `cargo test --manifest-path crates/pcb-ui/Cargo.toml`
*   **Static Analysis & Linting**: `cargo clippy --manifest-path crates/pcb-ui/Cargo.toml --all-targets -- -D warnings`
*   **Manual UI Verification (CUJs 1–3)**:
    1.  Launch `cargo run --manifest-path crates/pcb-ui/Cargo.toml`, switch to `GridRouter` and `ShapeRouter` on `sample_breakout` and a larger multi-net fixture.
    2.  Drag the timeline slider continuously and step with `<` / `>` and `Left` / `Right` across short and long event labels; confirm the slider track endpoints do not move.
    3.  Toggle `Live` off and on while events stream past `10 / 10` and `100 / 100`; confirm neither the button label swap nor digit-count rollover shifts the slider.
    4.  Hover over a truncated `event_label`; confirm the tooltip displays the full string and that pressing `Left`, `Right`, `F`, and `1`–`9` continues to work without re-clicking the canvas.

--------------------------------------------------------------------------------

<!-- Provenance: Indicates initial structural drafting via EGM. -->

*Drafted with EGM*
