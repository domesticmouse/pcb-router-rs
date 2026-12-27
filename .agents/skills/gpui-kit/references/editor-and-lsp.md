# GPUI Kit Editor & In-Process Rust LSP

Verified patterns for `Editor` / `EditorState` and in-process Rust LSP traits in `gpui-kit 1.0.0` (`gpui =0.3.0`).

## 1. Dependencies Matching `gpui-kit 1.0.0`

`gpui-kit` uses `lsp-types` and `ropey` internally; declare the exact versions already in `Cargo.lock` so Cargo reuses them without duplicate-crate mismatches:

```toml
lsp-types = "0.97"
ropey = "2.0.0-beta.1"
```

## 2. `EditorState` Setup & Jump-to-Line Scrolling

```rust
let editor = cx.new(|cx| {
    let mut state = EditorState::new(window, cx)
        .default_value(initial_text)
        .line_number(true)
        .searchable(true)
        .soft_wrap(false)
        .cursor_surrounding_lines(Some(6)); // keeps jumped-to lines off viewport edges
    state.set_highlighter_factory(Rc::new(|_lang| Some(Box::new(MyHighlighter::new()))), cx);
    state.set_highlighter("yaml", cx);
    {
        let lsp = state.lsp_mut();
        lsp.completion_provider = Some(provider.clone());
        lsp.hover_provider = Some(provider.clone());
        lsp.inlay_hint_provider = Some(provider.clone());
        lsp.completion_menu.max_width = px(440.); // default 320px truncates long labels
    }
    state.refresh(cx); // REQUIRED: LSP providers don't run until text changes or refresh() is called
    state
});
```

- **Jump & focus**: `ed.set_cursor_position(Position::new(line as u32, col as u32), window, cx)` moves the caret, scrolls the line into view (honoring `cursor_surrounding_lines`), and focuses the editor.
- **Programmatic text replacement**:
  - `ed.set_value(text, window, cx)`: replaces text **silently** (no `InputEvent::Change`, clears editor-local undo). Ideal for syncing external IPC / side-pane / document-undo updates into the editor without echo loops.
  - `ed.replace_all(text, window, cx)`: records in editor-local undo (use for user-initiated formatters).

## 3. Zero-Dependency `InputHighlighter`

Skip pulling C `tree-sitter` grammars by implementing `gpui_kit::component::input::InputHighlighter` (re-exported from `gpui_kit::base::input::*`):

- Store the text snapshot in `update(&mut self, _edit, text: &Rope, ...)`.
- In `styles(&self, range: &Range<usize>, resolver: &dyn HighlightStyleResolver)`, return **ordered, non-overlapping** `(Range<usize>, HighlightStyle)` runs that **fully cover `range`**.
- Query semantic token names from `resolver.style(...)` (`"property"`, `"keyword"`, `"string"`, `"number"`, `"boolean"`, `"constant"`, `"type"`, `"comment"`, `"punctuation"`) so highlighting adapts automatically to Light/Dark theme switches.

## 4. In-Process Rust LSP Providers

All providers and editor actions are re-exported from `gpui_kit::component::input::*` (or `gpui_kit::base::input::*` without the `component` feature) and return `Task<anyhow::Result<...>>` (`Task::ready(Ok(...))` for synchronous in-memory lookups):

- **`CompletionProvider`**:
  - Implement `completions(&self, text: &Rope, offset: usize, trigger, window, cx)` and `is_completion_trigger(&self, offset, new_text, cx) -> bool`.
  - Use `CompletionTextEdit::Edit(TextEdit { range, new_text })` to replace the full value span after a key cleanly, and set `filter_text` when filtering by human names while inserting machine IDs/UUIDs.
  - Trigger manually via `window.dispatch_action(Box::new(gpui_kit::component::input::ShowCompletions), cx)` (after focusing `editor`).
- **`HoverProvider`**:
  - Return `Hover { contents: HoverContents::Markup(MarkupContent { kind: MarkupKind::Markdown, value }), range }`.
  - Trigger via mouse hover (150 ms built-in delay) or keyboard shortcut bound to `gpui_kit::component::input::ShowHover` in `Some("Input && mode == editor")` (or `ed.show_hover(window, cx)`).
- **`InlayHintProvider`**:
  - Return `Vec<InlayHint>` over the requested byte `range` (convert via `text.offset_to_position(...)`). Set `padding_left: Some(true)` for end-of-line annotations (e.g. resolving UUIDs to human names inline without mutating canonical source).

## 5. `DiagnosticSet` Squiggles

```rust
diags.sort_by_key(|d| (d.range.start.line, d.range.start.character)); // REQUIRED for SumTree
editor.update(cx, |ed, cx| {
    let rope = ed.text().clone();
    if let Some(set) = ed.diagnostics_mut() {
        set.reset(&rope);
        set.extend(diags);
    }
    cx.notify();
});
```

- Always sort diagnostics in ascending `(line, character)` order before `set.extend(...)` because `DiagnosticSet` is backed by a `SumTree`.

## 6. Echo-Free Bidirectional Sync & Unified `Cmd+Z`

- **Preventing feedback loops**:
  1. Keep an `external_sync_gen: u64` counter on the domain `Entity<Document>` that bumps **only** on non-editor mutations (IPC, side-pane actions, undo/redo).
  2. When `InputEvent::Change` fires in the editor (and `!self.syncing_from_doc`), parse and commit to the document **without** bumping `external_sync_gen` (coalescing rapid keystrokes within ~800 ms into one undo snapshot).
  3. When `cx.observe_in(&doc, ...)` sees `external_sync_gen` change, set `syncing_from_doc = true`, save `ed.cursor_position()`, call `ed.set_value(...)`, restore the clamped cursor if the editor was focused, call `ed.refresh(cx)`, and clear `syncing_from_doc`.
- **Unified `Cmd+Z` / `Cmd+Shift+Z` inside `EditorState`**:
  - Register `KeyBinding::new("cmd-z", DocUndo, Some("Input && mode == editor"))` **after** `gpui_kit::init(cx)` (later bindings win in GPUI).
  - In `DocUndo`: if the editor buffer currently has an uncommitted syntax error, dispatch `gpui_kit::component::input::Undo` to undo the typo locally; otherwise undo the shared `Document` stack (which syncs the editor back in one step, including atomic IPC batches).
