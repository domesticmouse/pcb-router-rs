# GPUI Kit 1.0.0 Workbench Widgets

## `DockArea` + `DockSkin` + `panel_handle`

1. Build the area and skin in one call and store `_dock_skin: Rc<DockSkin>` on the root view:
   ```rust
   let (dock_area, dock_skin) = DockSkin::dock_area("workbench-dock", Some(1), window, cx);
   ```
2. Every dockable panel implements `EventEmitter<PanelEvent>`, `Focusable`, `gpui_kit::component::dock::BasePanel` (`panel_name`, `closable`), and `gpui_kit::component::dock::Panel` (`fn title(&mut self, _window: &mut Window, _cx: &mut Context<Self>) -> impl IntoElement`, optional `toolbar_buttons`).
3. Wrap each `Entity<P>` with `panel_handle(entity)` before passing to `DockLayout::tabs().panel_view(handle, cx)` — without `panel_handle`, `DockSkin` cannot downcast to render tab titles/chrome.
4. Capture `let panel_id = handle.panel_id(cx);` up front so cross-pane jumps can switch tabs via `dock_area.update(cx, |area, cx| area.select_panel(panel_id, window, cx))`.
5. Configure edge docks with `area.set_dock(DockPlacement::Left | Right | Bottom, layout, window, cx)` and `area.set_dock_size(placement, px(265.), window, cx)`.

## `DataTable` & Single-Cell Inline Editing

`DataTable` virtualizes rows/columns and has **no built-in inline editing or column filtering** — the `TableDelegate` owns both:

- Create with `TableState::new(delegate, window, cx).cell_selectable(true).row_selectable(true)`.
- Subscribe to `TableEvent::SelectRow` / `SelectCell` for selection sync, and `TableEvent::DoubleClickedCell(row_ix, col_ix)` to start inline editing.
- **Key active edits by stable domain ID (e.g., `Uuid`), never `row_ix`**, and clear `editing = None` in `rebuild_visible()` if filtering/sorting hides that record.
- Inside `render_td`, when `(row.id, col_ix)` matches `self.editing`, return an `Input::new(input).xsmall()` wrapped in a `div().key_context("InlineEdit").on_action(...)` handling `Escape` cancel.
- In `InputEvent::PressEnter` / `InputEvent::Blur`, verify `self.editing` still matches the record ID before committing (prevents double-commit when Enter blurs the input), clear `self.editing = None`, commit to the document entity, and refocus `table.focus_handle(cx).focus(window, cx)` on Enter.
- For enum/chip cells (e.g., status or category badges), render compact inline clickable chips directly in `render_td` with `on_mouse_down` + `cx.stop_propagation()` so clicking a chip commits immediately without fighting table cell selection.

## `Tree` Selection & Dynamic Updates

- `TreeEvent` only emits `Expanded(SharedString)` and `Collapsed(SharedString)` — it does **not** emit selection events.
- To react to both mouse clicks and keyboard Up/Down navigation, `cx.observe(&tree_state, |this, state, cx| ...)` and compare `state.read(cx).selected_item().map(|i| i.id.clone())` against `this.last_selected_id`.
- Refresh tree contents on document changes via `tree_state.update(cx, |s, cx| s.set_items(items, cx))`.
- Render rows with `gpui_kit::component::tree::tree(&self.tree_state, |ix, entry, selected, _w, cx| ListItem::new(ix).pl(px(entry.depth() as f32 * 14.0 + 8.0)).selected(selected)...)`.

## `Command` Palette Inside `window.open_dialog`

- Construct `let cmd_state = cx.new(|cx| CommandState::new(window, cx));` and immediately focus it via `cmd_state.update(cx, |s, cx| s.focus(window, cx))`.
- Build grouped `CommandGroup::new().label(...).item(CommandItem::new().label(...).keywords(...).icon(icon.clone()))` alongside a parallel `Vec<Vec<MyAction>>` indexed by `IndexPath { section, row }` (local filtering never alters `IndexPath` coordinates passed to `on_confirm`).
- `Command` is not `Clone` and the dialog builder closure is `Fn` (invoked on every render): construct `Command::new(&cmd_state)` **inside** the `window.open_dialog(cx, move |dialog, _, _| ...)` closure (cloning the `Vec<CommandGroup>` and action map) and render via `dialog.width(px(600.)).p_0().overlay_closable(true).close_button(false).child(cmd)`.
- Inside `on_confirm`, dispatch the action, call `window.close_dialog(cx)`, and refocus the root view so keyboard shortcuts remain active.
- Bind `KeyBinding::new("cmd-k", OpenCommandPalette, None)` in the global (`None`) key context (with `.on_action(...)` on the root view) so `Cmd+K` works regardless of which floating HUD or panel currently holds focus.

## `v_form` Inspector

- Compose with `gpui_kit::component::form::{v_form, field}`:
  ```rust
  v_form().small().child(field().label("Value").child(Input::new(&self.value_input).xsmall()))
  ```
- Track `(synced_entity_id, synced_revision)` on the inspector view and call `input.update(cx, |inp, cx| inp.set_value(val, window, cx))` only when selection or document revision changes (keeps typing uninterrupted while syncing automatically on Undo/Redo or live IPC updates).

## `h_resizable` Split Panes & Segmented `TabBar`

- Split panes use `h_resizable(id)` / `v_resizable(id)` with `resizable_panel()` children:
  ```rust
  h_resizable("main-split")
      .child(
          resizable_panel()
              .size(px(320.))
              .size_range(px(220.)..px(520.))
              .child(sidebar_pane),
      )
      .child(resizable_panel().child(main_pane))
  ```
- `ResizablePanel` exposes `.size(Pixels)` and `.size_range(Range<Pixels>)` (there is **no** `.min_size(...)`). Never call `.flex_basis(...)`, `.absolute()`, or `.overflow_hidden()` directly on `resizable_panel()` — put layout/scroll modifiers on an inner `div()` instead.
- `TabBar::new(id).segmented().selected_index(idx).on_click(|ix: &usize, window, cx| ...)` passes `&usize` as the click event payload.
