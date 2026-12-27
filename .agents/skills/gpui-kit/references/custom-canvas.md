# Custom 2D Pan/Zoom Canvases & HUD Overlays in GPUI Kit

`gpui-kit` re-exports all of `gpui =0.3.0`, so custom vector canvases compose directly inside `DockArea`, `h_resizable`, or full-bleed windows alongside floating `gpui-kit` HUD panels/popovers.

## Choosing Between `canvas(...)` and Custom `Element`

- **`canvas(prepaint, paint)` inside an interactive `div()`**: fastest for throwaway prototypes. Wrap in `div().id("canvas").size_full().on_mouse_down(...).on_mouse_move(...).on_mouse_up(...).on_scroll(...).on_pinch(...)`, record `Bounds<Pixels>` during `prepaint`, and map mouse positions via `event.position - bounds.origin`. Note: `ScrollWheelEvent` / `.on_scroll_wheel(...)` are deprecated in `gpui =0.3.0`; use `ScrollEvent` / `.on_scroll(...)`.
- **Custom `Element` trait (`request_layout`, `prepaint`, `paint`)**: use when you need explicit clipping (`window.with_content_mask`), occlusion-aware hitboxes (`window.insert_hitbox(bounds, HitboxBehavior::Normal)`), or child overlay elements (`overlay.prepaint_as_root(...)` + `overlay.paint(...)`).

## Camera & Rendering Rules (Critical GPUI Constraints)

1. **No general GPU 2D transform stack for `Path`**: Finished `Path`s are pinned to absolute window coordinates (`window.with_transform` does not exist for `paint_path`/`paint_quad`/`ShapedLine`). Own the camera transform explicitly:
   ```rust
   // world -> screen
   let screen_x = bounds.origin.x + (world_x - camera.pan_x) * camera.zoom;
   let screen_y = bounds.origin.y + (world_y - camera.pan_y) * camera.zoom;
   ```
2. **Use `paint_quad` for orthogonal/Manhattan wires and grid lines**: zero CPU path tessellation cost, stays locked at 120 FPS while panning/zooming. Reserve `PathBuilder::stroke(width)` / `PathBuilder::fill()` for curves, arcs, junctions, and symbol outlines, and cull off-screen items against `bounds` before building paths.
3. **Text on canvas (`ShapedLine`)**: shape with `window.text_system().shape_line(text, font_size, &[TextRun { ... }], None)` and paint with `line.paint(origin, line_height, TextAlign::Left, None, window, cx)`. Note: `ShapedLine` is **horizontal-only** (no rotation matrix); keep canvas labels horizontal or draw rotated glyphs as vector/SVG paths.
4. **Zoom, pan & keyboard input (macOS)**:
   - **Native trackpad pinch-to-zoom**: wire `.on_pinch(cx.listener(|this, event: &PinchEvent, _, cx| ...))` — `PinchEvent` carries `position: Point<Pixels>` (pinch center) and `delta: f32` (positive = zoom in, e.g. `(1.0 + event.delta).clamp(0.70, 1.40)`).
   - **Scroll vs. wheel**: match on `event.delta` inside `.on_scroll(...)` — treat `ScrollDelta::Lines(l)` (discrete mouse wheel) as zoom around `event.position`, and `ScrollDelta::Pixels(p)` (trackpad two-finger swipe) as pan unless `platform`/`control`/`alt` is held (zoom). Always call `cx.stop_propagation()`.
   - **Key events require focus on the same or ancestor element**: attach `.on_key_down(...)` / `.on_key_up(...)` to the element that calls `.track_focus(&self.focus_handle)` (or an ancestor of it) — never a child `div()` underneath `track_focus`, or keys like `R` / `Space` / `+` / `-` / `F` will silently drop.
5. **Hit-testing & HUD occlusion**:
   - GPUI only provides rectangular `Hitbox`es; run your own world-space bounding-box / segment-distance hit test for wires, pins, and symbols.
   - On floating HUD overlays / popovers positioned over a `canvas(...)`, attach `.occlude()` **and** `.on_mouse_down` / `.on_mouse_move` / `.on_mouse_up` / `.on_scroll` / `.on_pinch` calling `cx.stop_propagation()` so clicks, scrolls, and pinches never leak through to the canvas underneath.
   - On mouse move/hover, call `cx.notify()` (on `Context<Self>`) or `cx.notify(view.entity_id())` (on `&mut App`) — never `window.refresh()`.
6. **Drag-grouped undo**: Use `gpui_kit::component::history::UndoHistory<T>` (`start_grouping()` on mouse-down drag start, `end_grouping()` on mouse-up) or commit a single snapshot on drag release so an entire node drag undoes in one `Cmd+Z`.
7. **Cache derived geometry in `Rc<SceneCache>` (avoids `cx` borrow conflicts in `paint`)**: Store derived canvas geometry/routes in `Rc<SceneCache>` cached by `(document_revision, layout_hash)`, and clone the `Rc` + `Copy` camera/selection snapshot into the `canvas` paint closure during `render()`. Calling `view_entity.read(cx)` inside the paint closure conflicts (`E0502`) with `ShapedLine::paint(..., window, cx)` requiring `&mut App`.
8. **Frame-1 Zoom-to-Fit**: A `prepaint`-recorded `Rc<Cell<Bounds<Pixels>>>` is still `0x0` on the very first `render()`. For full-bleed canvases, seed initial `fit_world()` on frame 1 using `Bounds::new(point(px(0.0), px(0.0)), window.viewport_size())`.
9. **Corner Minimap HUD & drag continuity**: When rendering a floating RTS minimap `canvas(...)` over a main canvas, share `Rc<SceneCache>` between both canvases and handle the minimap drag state in **both** the minimap's `on_mouse_move` and the root canvas's `on_mouse_move` / `on_mouse_up` so dragging the viewport reticle stays smooth even if the pointer leaves the minimap bounds.
