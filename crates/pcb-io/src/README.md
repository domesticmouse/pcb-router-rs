# `pcb-io` Source (`crates/pcb-io/src`)

## Overview
Public entry points and parsers for importing KiCad `.kicad_pcb` (and optional sibling `.kicad_pro`) files into canonical `pcb_core::Board` and reference `pcb_core::RoutingSolution` models, backed by a zero-copy iterative S-expression parser (`sexpr.rs`) and modular KiCad element/geometry/rule parsers (`./kicad/README.md`).

## Interface
- `[lib.rs:kicad]` / `[lib.rs:sexpr]`: `pub mod kicad` and `pub mod sexpr`, re-exporting all primary KiCad and S-expression types/functions at the crate root.
- `[kicad.rs:load_kicad_pcb_file]`: `pub fn load_kicad_pcb_file(path: &Path, options: &KicadLoadOptions) -> Result<LoadedKicadBoard, KicadError>` — loads a `.kicad_pcb` file and optional sibling `.kicad_pro`.
- `[kicad.rs:parse_kicad_pcb_str]`: `pub fn parse_kicad_pcb_str(pcb_src: &str, kicad_pro_json: Option<&str>, options: &KicadLoadOptions) -> Result<LoadedKicadBoard, KicadError>` — pure in-memory KiCad parser.
- `[kicad.rs:LoadedKicadBoard]`, `[kicad.rs:KicadLoadOptions]`, `[kicad.rs:KicadMetadata]`, `[kicad.rs:KicadError]`, `[kicad.rs:ParseWarning]`, `[kicad.rs:RuleSource]`, `[kicad.rs:DesignRulesOverride]` (`is_empty`), `[kicad.rs:NetRuleOverride]` (`is_empty`), `[kicad.rs:tessellate_arc_mm]`: `pub` importer configuration, output, override, and error types.
- `[sexpr.rs:SExpr]` (`Atom`, `List`; `as_atom`, `as_list`, `as_f64`, `as_u32`, `as_i64`, `tag`, `find_child`, `children_with_tag`), `[sexpr.rs:SExprError]`, `[sexpr.rs:parse_sexpr]`, `[sexpr.rs:skip_sexpr]`, `[sexpr.rs:find_child_in]`, `[sexpr.rs:children_in]`: `pub` S-expression AST, parser, scanner, and query helpers.
- `kicad`: [./kicad/README.md](./kicad/README.md) - Internal KiCad element parsing (`elements.rs`), millimeter geometry/outline processing (`geometry.rs`), and hierarchical design-rule resolution (`rules.rs`).

## Invariants
- `[kicad.rs:parse_kicad_pcb_str]`: Root S-expression tag must be `"kicad_pcb"` (otherwise `Err(KicadError::InvalidFormat)`); constructed `Board` must pass `board.validate()?` (otherwise `Err(KicadError::Validation)`).
- `[kicad.rs:parse_kicad_pcb_str]`: Arc tessellation tolerance defaults to `0.001 mm` and is clamped to `>= 0.0001 mm`.
- `[kicad.rs:parse_kicad_pcb_str]`: Coordinates are normalized from KiCad mm (`+Y` down) to canonical `Nm` (`+Y` up) via `(kx - min_x, max_y - ky)`; bounds enclose all pad centers and enforce minimum width/height `>= 0.1 mm` (expanding by `+10.0 mm` if smaller).
- `[kicad.rs:parse_kicad_pcb_str]`: `Edge.Cuts` open segments are chained with `0.05 mm` tolerance; valid loops with `area_sq_nm() > 1e10` (`> 0.01 mm^2`) are sorted by descending area; the largest loop sets `outline_polygon` only when not matching `outline_rect` within `2_000 nm`, and enclosed subsequent loops become cutouts.
- `[kicad.rs:parse_kicad_pcb_str]`: Pad IDs are assigned sequentially starting at `PadId(1)`; via drill defaults to `size * 0.5` when omitted; degenerate keepout/zone polygons are dropped with a warning; non-degenerate keepouts matching an axis-aligned rect within `2_000 nm` store `polygon = None`; filled zone clearance is retained only when `> Nm::ZERO` for non-teardrop zones.
- `[kicad.rs:load_kicad_pcb_file]`: Defaults board name to the UTF-8 file stem when `options.name` is `None` (`"kicad_board"` in `parse_kicad_pcb_str`).
- `[sexpr.rs:parse_sexpr]` / `[sexpr.rs:Drop]`: Non-recursive stack parser requiring exactly one top-level S-expression (rejecting empty/comment-only input, trailing expressions, unmatched `)`, and unclosed `(`); `SExpr::List` drops iteratively via an explicit stack to avoid stack overflow on deeply nested trees.
- `[sexpr.rs:parse_quoted_string]` / `[sexpr.rs:skip_sexpr]` / `[sexpr.rs:SExpr::find_child]` / `[sexpr.rs:line_number]`: Unescaped atoms and strings borrow via `Cow::Borrowed` (allocating `Cow::Owned` only on backslash escapes); `skip_sexpr` skips without AST allocation and advances `*input` only on `Ok`; child lookup helpers always skip index `0` (the tag); `SExprError.line` is 1-based.

## Side Effects
- `[kicad.rs:load_kicad_pcb_file]`: Reads the target `.kicad_pcb` file via `fs::read_to_string`, checks for and optionally reads a sibling `.kicad_pro` file, and checks for a sibling `.kicad_dru` file (emitting a warning if present).
- `[sexpr.rs:skip_sexpr]`: Mutates the caller-supplied `input: &mut &'a str` cursor in place on `Ok` (unchanged on `Err`).

## Verification
- Run: `cargo test -p pcb-io`
