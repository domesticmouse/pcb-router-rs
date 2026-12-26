# Research: HTML Templating (`maud` vs `askama`), Microbenchmarking (`criterion` vs `divan`), and Property-Based Testing (`proptest`)

**Date:** 2026-12-26
**Ticket:** [#134](https://github.com/domesticmouse/pcb-router-rs/issues/134) (`wayfinder:research`)
**Map:** [#132](https://github.com/domesticmouse/pcb-router-rs/issues/132) (Cargo crate adoption and workspace dependency policy)
**Blocks:** [#137](https://github.com/domesticmouse/pcb-router-rs/issues/137) (CLI, error context, HTML templating, and date/time stack), [#139](https://github.com/domesticmouse/pcb-router-rs/issues/139) (Test hygiene, microbenchmarking, and property-based testing)

**Primary sources audited (2026-12-26):**
- **Workspace configuration & target code:** `Cargo.toml`, `Cargo.lock`, `README.md`, `crates/*/Cargo.toml`, `crates/pcb-bench/src/main.rs`, `crates/pcb-harness/src/lib.rs`, `.cargo/mutants.toml`, `.github/workflows/mutants.yml`
- **`maud` `0.28.0`:** [lambda-fairy/maud](https://github.com/lambda-fairy/maud) at tag `v0.28.0` (`Cargo.toml`, `maud/Cargo.toml`, `maud_macros/Cargo.toml`, `maud/src/lib.rs`, `maud/src/escape.rs`, `maud_macros/src/escape.rs`, `CHANGELOG.md`, `.github/workflows/ci.yml`, `LICENSE-APACHE`, `LICENSE-MIT`, `docs/content/text-escaping.md`), plus [SergioBenitez/proc-macro2-diagnostics](https://github.com/SergioBenitez/proc-macro2-diagnostics) (`Cargo.toml`)
- **`askama` `0.16.1`:** [askama-rs/askama](https://github.com/askama-rs/askama) at tag `v0.16.1` (`Cargo.toml`, `askama/Cargo.toml`, `askama_macros/Cargo.toml`, `askama_derive/Cargo.toml`, `askama_parser/Cargo.toml`, `askama_escape/Cargo.toml`, `askama/src/filters/escape.rs`, `askama_derive/src/generator.rs`, `askama_derive/src/filter_fn.rs`, `LICENSE-APACHE`, `LICENSE-MIT`)
- **`criterion` `0.8.2`:** [criterion-rs/criterion.rs](https://github.com/criterion-rs/criterion.rs) at tag `criterion-v0.8.2` (`Cargo.toml`, `Cargo.lock`, `plot/Cargo.toml`, `src/lib.rs`, `src/routine.rs`, `src/html/mod.rs`, `src/plot/mod.rs`, `src/stats/`, `CHANGELOG.md`, `LICENSE-APACHE`, `LICENSE-MIT`), plus migration notice at [bheisler/criterion.rs](https://github.com/bheisler/criterion.rs) (`README.md`)
- **`divan` `0.1.21`:** [nvzqz/divan](https://github.com/nvzqz/divan) at tag `v0.1.21` (`Cargo.toml`, `macros/Cargo.toml`, `src/lib.rs`, `src/alloc.rs`, `src/stats/mod.rs`, `macros/src/lib.rs`, `CHANGELOG.md`, `README.md`, `LICENSE-APACHE`, `LICENSE-MIT`, GitHub issues/PRs `#10`, `#82`, `#96`, `#98`, `#102`), plus [CodSpeedHQ/codspeed-rust](https://github.com/CodSpeedHQ/codspeed-rust)
- **`proptest` `1.12.0`:** [proptest-rs/proptest](https://github.com/proptest-rs/proptest) at tag `v1.12.0` (`Cargo.toml`, `proptest/Cargo.toml`, `proptest-macro/Cargo.toml`, `proptest-derive/Cargo.toml`, `proptest/src/test_runner/config.rs`, `proptest/src/test_runner/rng.rs`, `proptest/src/test_runner/scoped_panic_hook.rs`, `proptest/src/sugar.rs`, `proptest/CHANGELOG.md`, `LICENSE-APACHE`, `LICENSE-MIT`)
- **`cargo-mutants` `27.1.0` & Cargo `1.100.0`:** [sourcefrog/cargo-mutants](https://github.com/sourcefrog/cargo-mutants) (`Cargo.toml`, `src/cargo.rs`, `src/config.rs`, `book/src/macros.md`, `book/src/limitations.md`) and empirical verification on local `rustc 1.100.0` / `cargo 1.100.0`

---

## Executive Summary

All five candidate crates are dual-licensed **`MIT OR Apache-2.0`** (fully compatible with `pcb-router-rs`'s `Apache-2.0` license), support Rust **`edition = "2024"`** callers, and preserve the workspace's **`[workspace.lints.rust] unsafe_code = "forbid"`** (with one opt-in macro caveat in `askama`). However, primary-source inspection as of December 2026 reveals sharp, decision-shaping differences across all three categories:

1. **HTML templating (`maud 0.28.0` vs `askama 0.16.1`) — clear scope split & breaking `0.28.0` API update:**
   - **Scope in this workspace:** Manual HTML generation is overwhelmingly concentrated in leaf binary `pcb-bench` (**~946 lines** in `crates/pcb-bench/src/main.rs:658-1604`, including ~248 lines of inline `<style>` CSS and ~28 lines of `<script>` JS), whereas library crate `pcb-harness` has only **~80 lines** (`escape_html` + `build_gallery_html` at `crates/pcb-harness/src/lib.rs:304-384`). Because `pcb-harness` is a `[dev-dependencies]` of `pcb-router-grid` and `pcb-pour`, keeping `pcb-harness` free of template proc-macros avoids adding template-compiler overhead to downstream test builds.
   - **`maud 0.28.0`** (2026-12-13) has the tiniest footprint (**4 net-new crates** in `Cargo.lock`, `1,618 LoC` proc-macro, shares workspace `syn 3` + `itoa` + `quote` + `proc-macro2`), zero `syn 2.x` duplication, and natural Rust composition. **API note:** `0.28.0` removed `PreEscaped` and deprecated `Markup` in favor of `Html` / `html_lazy!` / `ToHtml` and `Html::from_already_escaped(_const)` / `Output::push_already_escaped`. Trade-off: `rustfmt` cannot format inside `html! { ... }`, and `maud` does not escape `'` (single quotes).
   - **`askama 0.16.1`** (2026-09-04) is actively maintained by a multi-maintainer team (`askama-rs`, merged back with `rinja`), shares workspace `syn 3` + `winnow 1` + `memchr` + `serde`, and adds **5 net-new crates** with `default-features = false, features = ["derive", "std"]` (or **8** with default features). Its external `.html` templates fit `pcb-bench`'s large `<style>`/`<script>` blocks cleanly with standard HTML/CSS/JS editor tooling and full 5-char HTML escaping (`&#39;` included). Trade-off: `askama_derive` + `askama_parser` is **~12.6× larger** (`20,454 LoC` vs `1,618 LoC`) and compiled at `opt-level = 3` under `[profile.dev.package."*"]`.
   - **`cargo-mutants` impact:** Both `crates/pcb-bench/**` and `crates/pcb-harness/**` are already excluded in `.cargo/mutants.toml:10-17`, and `cargo-mutants` neither mutates macro calls nor macro expansions (`book/src/macros.md`).

2. **Microbenchmarking (`criterion 0.8.2` vs `divan 0.1.21`) — maintenance divergence is decisive:**
   - **`criterion 0.8.2`** (2026-02-04, actively maintained under new `criterion-rs/criterion.rs` org) provides bootstrapped confidence intervals (`100_000` resamples), OLS regression, outlier detection, and saved-baseline comparison (`--save-baseline` / `--baseline`), with zero `criterion`-owned proc-macros. **Costs:** heavy Linux transitive graph (**62 crates / 52 new** with default features; still **54 crates / 44 new** with `default-features = false`), and `0.8.0` introduced `alloca 0.4` which runs a `cc` C build script on Unix/Windows.
   - **`divan 0.1.21`** (2025-04-09) has ergonomic `#[divan::bench]` attributes, built-in `AllocProfiler`, and a lighter pure-Rust graph (~18–22 crates), **but has three serious drawbacks as of Dec 2026:** (a) **no release in ~20 months** (only one doc commit merged in 2026; CI-fix `#98` and `syn 3` `#102` remain open/unmerged), (b) **`divan-macros` pins `syn ^2.0.18`**, duplicating `syn` alongside `Cargo.lock`'s `syn 3.0.10`, and (c) **no bootstrap CIs, no saved baseline diffing, and no JSON output** (descriptive `fastest`/`slowest`/`median`/`mean` only).
   - **Cargo / `cargo-mutants` isolation:** Empirically verified on `cargo 1.100.0` that `cargo test`, `cargo test --no-run`, and `cargo check --tests` (all phases run by `cargo-mutants`) **neither compile nor run `[[bench]] harness = false` targets**. However, Cargo *does* compile `[dev-dependencies]` of a crate during `cargo test` even when only `benches/` imports them — so putting microbenchmarks in a dedicated bench crate (excluded from `.cargo/mutants.toml`) keeps `pcb-core`/`pcb-drc`/`pcb-pour`/`pcb-router-grid` test and mutant builds completely insulated from benchmark dependencies.

3. **Property-based testing (`proptest 1.12.0`) — clean fit with mandatory `cargo-mutants` guardrails:**
   - **`proptest 1.12.0`** (2026-10-10, active `proptest-rs` maintenance, MSRV `1.88`) has **zero proc-macros by default** and **zero active `unsafe` in its own source** under default or minimal `std` features (both `unsafe` sites are behind opt-in `handle-panics` and `hardware-rng` features, both off by default). Using `default-features = false, features = ["std"]` drops `rusty-fork`, `tempfile`, `bit-set`, and `bit-vec` (~18–20 transitive crates vs ~28–32 with defaults).
   - **Critical `cargo-mutants` interaction:** Because `.cargo/mutants.toml` does **not** support setting environment variables (`sourcefrog/cargo-mutants/src/config.rs`), `proptest`'s defaults (`cases = 256`, `max_shrink_iters = u32::MAX`, `FileFailurePersistence` writing `proptest-regressions/*.txt`) will both slow `cargo-mutants` (at `opt-level = 0` under `[profile.mutants]`) and **pollute the working tree under `--in-place`** unless `.github/workflows/mutants.yml` explicitly sets `PROPTEST_CASES`, `PROPTEST_MAX_SHRINK_ITERS=0`, and `PROPTEST_DISABLE_FAILURE_PERSISTENCE=1` (and/or `.cargo/mutants.toml` skips slow proptests).

---

## 1. Workspace Context & Baseline Dependency Graph

Inspecting `Cargo.toml`, `Cargo.lock`, `.cargo/mutants.toml`, and `.github/workflows/mutants.yml` establishes the concrete constraints every candidate is evaluated against:

- **Toolchain & policy (`Cargo.toml`):** Rust `edition = "2024"`, `resolver = "3"`, `license = "Apache-2.0"`, `[workspace.lints.rust] unsafe_code = "forbid"`. Local VM toolchain is `rustc 1.100.0` / `cargo 1.100.0`.
- **Current `Cargo.lock` external crates (18 total):** `i_float 5.1.0`, `i_key_sort 0.12.0`, `i_overlay 9.5.0`, `i_shape 5.0.0`, `i_tree 0.20.0`, `itoa 1.0.19`, `libm 0.2.16`, `memchr 2.8.4`, `proc-macro2 1.0.107`, `quote 1.0.47`, `serde 1.0.230`, `serde_core 1.0.230`, `serde_derive 1.0.230`, `serde_json 1.0.157`, `syn 3.0.10`, `unicode-ident 1.0.27`, `winnow 1.0.5`, `zmij 1.0.23` (plus 8 workspace crates = 26 packages). Notably, the workspace is already on **`syn 3.0.10`** and **`winnow 1.0.5`**.
- **Build profiles (`Cargo.toml:43-56`):**
  - `[profile.dev.package."*"] opt-level = 3` — external crates (and their proc-macros) are compiled once with full optimization in `dev`, `test`, and `mutants` profiles, amplifying cold-cache compile time for large proc-macro dependencies while keeping runtime fast.
  - `[profile.mutants]` inherits `dev` (`opt-level = 0` for workspace crates, `opt-level = 3` for external deps, `debug = "none"`).
- **Mutation testing setup (`.cargo/mutants.toml` & `.github/workflows/mutants.yml`):**
  - `test_tool = "cargo"`, `test_workspace = false`, `profile = "mutants"`, `timeout_multiplier = 3.0`, `minimum_test_timeout = 30.0`.
  - Excluded globs: `crates/pcb-bench/**`, `crates/pcb-svg/**`, `crates/pcb-harness/**` (only the 5 core logic crates — `pcb-core`, `pcb-drc`, `pcb-io`, `pcb-pour`, `pcb-router-grid` — are mutated).
  - CI runs `cargo mutants --in-place` with `CARGO_INCREMENTAL=1` (PR `--in-diff` shards of up to 250 mutants, plus weekly 4-shard full sweep).
- **Actual HTML generation footprint in the workspace:**
  - `crates/pcb-bench/src/main.rs`: `write_engine_filter_bar` (L658–673, 16 lines) and `render_dashboard_html` (L675–1604, **930 lines**, including ~248 lines of inline CSS `<style>` at L703–951 and ~28 lines of inline JS `<script>` at L1571–1598) = **~946 lines**.
  - `crates/pcb-harness/src/lib.rs`: `escape_html` (L304–317, 14 lines) and `build_gallery_html` (L319–384, **66 lines**) = **~80 lines**.
  - **SVG embedding note:** Neither crate currently inlines raw `<svg>` markup inside HTML; both write standalone `.svg` files and link them via `<img src="...svg">` (`pcb-harness/src/lib.rs:370`, `pcb-bench/src/main.rs:1241, 1517`). Raw/unescaped HTML insertion is currently used for `commit_link` (`pcb-bench/src/main.rs:683-692`), static `<style>`, and static `<script>`, and would also be needed if inline `<svg>` embedding is added later.

---

## 2. Master Comparison Matrix

All facts verified directly from upstream GitHub release tags and manifests on `2026-12-26`.

| Crate | Latest Stable (Date) | Edition / MSRV | Rust 2024 Caller Compat | License (SPDX) | Direct / Transitive Deps (Linux, Net New vs `Cargo.lock`) | Proc-Macro Weight | Internal `unsafe` | Maintenance Health (Dec 2026) |
| :--- | :--- | :--- | :---: | :--- | :--- | :--- | :--- | :--- |
| **`maud`** | `0.28.0` (2026-12-13) | `2024` / implied `1.85` | Yes | `MIT OR Apache-2.0` | 2 direct / **4 new** (`syn 3`, `itoa`, `quote`, `proc-macro2` reused) | `maud_macros`: **1,618 LoC** (4 files) | Minimal: 2 single-line `as_mut_vec().push` in `escape.rs` | Active (solo maintainer `@lambda-fairy`; commits Dec 2026) |
| **`askama`** | `0.16.1` (2026-09-04) | `2024` / `1.88` | Yes | `MIT OR Apache-2.0` | Default: **~8 new**; `derive,std` only: **5 new** (`syn 3`, `winnow 1`, `memchr`, `serde`, `itoa` reused) | `askama_macros` + `askama_derive` + `askama_parser`: **20,454 LoC** (25 files) | Low: targeted in `ascii_str`, `json`, `derive` (`#[filter_fn]` emits `unsafe`) | Very active (multi-maintainer org `askama-rs`; commits Dec 2026) |
| **`criterion`** | `0.8.2` (2026-02-04) | `2021` / `1.86` | Yes | `Apache-2.0 OR MIT` | Default: **62 total (52 new)**; `no-default-features`: **54 total (44 new)** + `cc`/`alloca` C build | None of its own (reuses `serde_derive`; pulls `zerocopy-derive`) | Low in Rust (7 lines in `stats/`), plus C `alloca()` FFI via `cc` | Active (`criterion-rs` org; `@lemmih`, `@berkus`; commits Nov 2026) |
| **`divan`** | `0.1.21` (2025-04-09) | `2021` / `1.80.0` | Yes* | `MIT OR Apache-2.0` | 6 direct / **~18–22 total** (**duplicates `syn 2.x`** alongside `syn 3.0.10`) | `divan-macros`: **1,005 LoC** (3 files, `syn ^2.0.18`) | Extensive: **116 occurrences across 21 files** (alloc, TSC, TLS, `.init_array`) | **Stalled** (~20 mo since release; 1 doc commit in 2026; PRs `#98`, `#102` unmerged) |
| **`proptest`** | `1.12.0` (2026-10-10) | `2021` / `1.88` | Yes | `MIT OR Apache-2.0` | Default: **~28–32 total**; `no-default-features, std`: **~18–20 total** | **None by default** (`attr-macro` / `proptest-derive` optional, `syn 3`) | **Zero** in default & `std` builds (5 blocks gated behind opt-in features) | Active (`proptest-rs` org; 4 releases in 2025–2026) |

*\* Verified empirically on `rustc 1.100.0`: `divan-macros`'s emitted `#[cfg_attr(..., link_section = ...)]` compiles in an `edition = "2024"` + `unsafe_code = "forbid"` caller because it originates from an external edition-2021 proc-macro crate.*

---

## 3. HTML Templating: `maud` vs `askama`

### 3.1 `maud` (`0.28.0`)

- **Upstream:** [lambda-fairy/maud](https://github.com/lambda-fairy/maud), `v0.28.0` released `2026-12-13`, `edition = "2024"`, `MIT OR Apache-2.0` (`Cargo.toml`, `LICENSE-APACHE`, `LICENSE-MIT`). No explicit `rust-version` field; `edition = "2024"` implies an MSRV floor of `1.85.0`. CI tests `stable`, `nightly`, and `no_std` (`thumbv6m-none-eabi`).
- **Breaking API rewrite in `0.28.0` (`CHANGELOG.md`, `maud/src/lib.rs`):**
  - `maud 0.28.0` overhauled its public API (PRs `#511`, `#524`, `#525`, `#526`):
    - **`PreEscaped` was removed.** Raw/unescaped HTML, CSS, JS, or inline SVG now uses `Html::from_already_escaped(String)`, `Html::from_already_escaped_const(&'static str)`, or `Output::push_already_escaped(&str)` (the docs recommend annotating each call with `// XSS-SAFETY: ...`).
    - `Markup` is now a `#[deprecated]` type alias for **`Html`** (backed by `Cow<'static, str>`, enabling `const` static templates when there are no dynamic splices).
    - `Render` was replaced by **`ToHtml`** (`append_html_to(&self, output: &mut Output)`), and **`html_lazy!`** returns an `HtmlLazy` fragment that writes directly into the parent `Output` buffer without intermediate `String` allocations.
    - Note for `pcb-bench`: `0.28.0` also added an optional `json` feature (reusing workspace `serde` + `serde_json`) for HTML-safe `<script>` JSON embedding if ever needed.
- **Dependencies & proc-macro weight (`maud/Cargo.toml`, `maud_macros/Cargo.toml`):**
  - `maud` (`799 LoC`) depends only on `maud_macros = 0.28.0` and `itoa = "1"` (already in `Cargo.lock`).
  - `maud_macros` (`1,618 LoC`, 4 files) depends on `syn = { version = "3", features = ["extra-traits", "full"] }`, `quote = "1.0.7"`, `proc-macro2 = "1.0.23"` (all **already in `Cargo.lock`**, matching `syn 3.0.10`), plus `proc-macro2-diagnostics = { version = "0.11", features = ["nightly"] }` (which itself uses `syn 3`, `quote 1`, `proc-macro2 1`, and `version_check 0.9`).
  - **Net new crates in `Cargo.lock`: 4** (`maud`, `maud_macros`, `proc-macro2-diagnostics`, `version_check`).
- **Auto-escaping & single-quote detail (`maud/src/escape.rs:8-17`):**
  - Escapes `&` → `&amp;`, `<` → `&lt;`, `>` → `&gt;`, `"` → `&quot;`.
  - **Does NOT escape `'`** (single quote), because `html!` always emits double-quoted HTML attributes (`attr="..."`). Note that `crates/pcb-harness/src/lib.rs:506` currently unit-tests `' → &#39;`; switching `pcb-harness` to `maud` would change that test expectation.
- **`unsafe` posture:** Only 2 single-line `unsafe` blocks in the entire crate (`maud/src/escape.rs:12` and `maud_macros/src/escape.rs:12`, `unsafe { output.as_mut_vec().push(b) }` while scanning valid UTF-8 `&str` bytes). Emits zero `unsafe` into caller code.
- **Ergonomics (`rustfmt` / IDE / CSS & JS):**
  - **Strengths:** Components are ordinary Rust functions returning `Html` or `HtmlLazy`; `@if` / `@for` / `@match` / `@let` (plus `let-else` on `main`) have direct access to local Rust variables with full compile-time type checking and zero duplicate view-model structs.
  - **Weaknesses:** `rustfmt` skips the interior of `html! { ... }` macro invocations entirely (all indentation/wrapping is manual), `rust-analyzer` syntax highlighting and refactoring inside the custom tag DSL are weaker than in plain Rust or `.html` files, and `pcb-bench`'s ~248 lines of CSS + ~28 lines of JS still have to live as raw Rust strings (or `include_str!`) passed through `Html::from_already_escaped_const(...)`.

### 3.2 `askama` (`0.16.1`)

- **Upstream:** [askama-rs/askama](https://github.com/askama-rs/askama), `v0.16.1` released `2026-09-04`, `edition = "2024"`, `rust-version = "1.88"`, `MIT OR Apache-2.0` (`Cargo.toml`, `LICENSE-APACHE`, `LICENSE-MIT`).
- **Maintenance history:** After a temporary fork (`rinja`), original author `@djc` handed maintainership of `askama` to `@GuillaumeGomez` and `@Kijewski` (merged back as `askama 0.13` in March 2025). Development is very active (`0.15.x`, `0.16.0` Apr 2026, `0.16.1` Sep 2026, commits through Dec 2026).
- **Dependencies & proc-macro weight (`askama/Cargo.toml`, `askama_macros/Cargo.toml`, `askama_derive/Cargo.toml`, `askama_parser/Cargo.toml`):**
  - Default features (`config`, `derive`, `std`, `urlencode`) add **~8 net-new crates** to `Cargo.lock`: `askama`, `askama_macros`, `askama_derive`, `askama_parser`, `rustc-hash 2`, `percent-encoding 2.1`, `basic-toml 0.1`, `glob 0.3` — while reusing workspace `itoa`, `memchr`, `proc-macro2`, `quote`, `syn 3`, `unicode-ident`, `winnow 1`, `serde`, and `serde_derive` (zero `syn 2.x` duplication).
  - With **`default-features = false, features = ["derive", "std"]`**, `basic-toml`, `glob`, and `percent-encoding` are dropped, leaving **5 net-new crates** (`askama`, `askama_macros`, `askama_derive`, `askama_parser`, `rustc-hash`). Because `askama_macros/Cargo.toml:20` unconditionally enables `askama_derive/external-sources`, `#[template(path = "dashboard.html")]` and Cargo rebuild tracking (via emitted `askama::helpers::core::include_bytes!(...)` at `askama_derive/src/generator.rs:249`) still work without the `config` feature.
  - **Proc-macro weight:** `askama_macros` (`18 LoC`) + `askama_derive` (`12,744 LoC`) + `askama_parser` (`7,692 LoC`) = **`20,454 LoC`** across 25 files (~**12.6×** larger than `maud_macros`), compiled at `opt-level = 3` under `[profile.dev.package."*"]`.
- **Auto-escaping & raw HTML/SVG embedding (`askama/src/filters/escape.rs`, `askama_escape/src/lib.rs`):**
  - Templates with `.html` extension auto-escape all 5 HTML characters using numeric entities (`&` → `&#38;`, `<` → `&#60;`, `>` → `&#62;`, `"` → `&#34;`, `'` → `&#39;`).
  - Raw HTML or inline SVG opts out explicitly via `{{ svg_content|safe }}` (backed by `askama::filters::safe`).
- **`unsafe` posture:** Small internal `unsafe` blocks in `askama/src/ascii_str.rs` (4 `transmute`s), `askama/src/filters/json.rs:157` (`from_utf8_unchecked`), and `askama_derive` (`generator/filter.rs:1106,1114`, `integration.rs:270`). `#[derive(Template)]` emits **zero `unsafe`** into caller crates (safe under `unsafe_code = "forbid"`). **Caveat:** `#[askama::filter_fn]` (`askama_derive/src/filter_fn.rs:673,680`) *does* emit `unsafe` blocks into caller code and must not be used in a `forbid(unsafe_code)` crate.
- **Ergonomics (`rustfmt` / IDE / CSS & JS):**
  - **Strengths:** External `.html` files under `templates/` allow native HTML/CSS/JS syntax highlighting and formatting without Rust `{{`/`}}` brace-escaping in `<style>` or `<script>`; Rust view-model structs remain ordinary `rustfmt`-formatted Rust; template inheritance/includes (`{% include ... %}`) work cleanly for multi-section dashboards.
  - **Weaknesses:** Requires defining explicit Rust view-model structs to pass data into templates; IDE rename/go-to-definition across `.rs` ↔ `.html` is weaker than inline Rust; template compile errors can point at the `#[derive(Template)]` line rather than the offending expression; and editing a template still triggers a Rust recompile.

### 3.3 `pcb-harness` Library Overhead & `cargo-mutants` Interaction

- **Library vs. binary blast radius:**
  - `pcb-bench` is a leaf binary (no crate depends on it) containing **~946 lines** of manual HTML/CSS/JS. Adding either `maud` or `askama` strictly to `pcb-bench` has **zero impact** on `pcb-core`, `pcb-drc`, `pcb-io`, `pcb-pour`, `pcb-router-grid`, or `cargo-mutants` (since `crates/pcb-bench/**` is excluded in `.cargo/mutants.toml:12` and `test_workspace = false`).
  - `pcb-harness` is a library crate imported as `[dev-dependencies]` by both `pcb-router-grid` and `pcb-pour` (`crates/pcb-router-grid/Cargo.toml:13`, `crates/pcb-pour/Cargo.toml:16`), yet only contains **~80 lines** of HTML (`escape_html` + `build_gallery_html`). Adding `askama` (`20.4k LoC` proc-macro at `opt-level = 3`) to `pcb-harness` would penalize cold test/CI builds of `pcb-router-grid` and `pcb-pour` for just 66 lines of HTML.
- **`cargo-mutants` codegen interaction (`sourcefrog/cargo-mutants/book/src/macros.md`):**
  - `cargo-mutants` does **not** mutate macro calls (`html! { ... }`) or macro expansions (`#[derive(Template)]`), so neither crate generates noisy or unviable mutants even if a crate using them were mutated.
  - Because `crates/pcb-harness/**` is excluded in `.cargo/mutants.toml:16` and `pcb-harness` sits *upstream* of `pcb-router-grid` and `pcb-pour`, `pcb-harness` is built once during baseline and reused from `target/` across per-mutant rebuilds (only cold CI cache builds pay the proc-macro compile time).

---

## 4. Microbenchmarking: `criterion` vs `divan`

### 4.1 `criterion` (`0.8.2`)

- **Upstream & maintenance:** Active development moved in late 2025 from `bheisler/criterion.rs` to the multi-maintainer organization [criterion-rs/criterion.rs](https://github.com/criterion-rs/criterion.rs) (`@lemmih`, `@berkus`; confirmed in `bheisler/criterion.rs/README.md`). Release cadence is healthy: `0.6.0` (2025-05-17), `0.7.0` (2025-07-25), `0.8.0` (2025-11-29), `0.8.1` (2025-12-07), `0.8.2` (2026-02-04), with ongoing dependency-trimming PRs merged through November 2026 (removing `itertools` and `cast` on `master` for the next release). `0.8.2` also has a `cargo-vet` `safe-to-run` audit (`divviup/libprio-rs`).
- **Edition, MSRV, license:** `edition = "2021"`, `rust-version = "1.86"` (`Cargo.toml:14-16`), `Apache-2.0 OR MIT`. Declarative `criterion_group!` / `criterion_main!` macros emit zero `unsafe` and compile cleanly in `edition = "2024"` + `unsafe_code = "forbid"` crates.
- **Statistical rigor (`src/lib.rs:417-423`, `src/analysis/`, `src/stats/`):**
  - Warm-up (`3s`), measurement (`5s`), `100` samples, `100_000` bootstrap resamples (`confidence_level = 0.95`, `significance_level = 0.05`, `noise_threshold = 0.01`), OLS slope regression, Tukey outlier classification, and persistent named baselines (`--save-baseline <name>` / `--baseline <name>`) with two-sample hypothesis testing for regression detection.
  - `BatchSize` / `iter_batched` isolates expensive fixture setup (e.g., cloning a `Board` or constructing a `GridEngine` / `AabbTree`) from the timed routine.
  - **No built-in heap allocation counter** (relies on external profilers or `pcb-router-grid`'s existing `estimated_heap_bytes`).
- **Dependency footprint & `0.8.2` feature-flag reality (`Cargo.toml`, `Cargo.lock`, `src/lib.rs:106-121`):**
  - Audited directly from upstream `criterion-v0.8.2/Cargo.lock` for Linux targets:
    - **Default features** (`["rayon", "plotters", "cargo_bench_support"]`): **62 transitive crates** (**52 net new** vs workspace `Cargo.lock`; overlaps on 10 crates: `itoa`, `memchr`, `proc-macro2`, `quote`, `serde`, `serde_core`, `serde_derive`, `serde_json`, `syn`, `unicode-ident`).
    - **`default-features = false`**: drops only `rayon` (5 crates: `rayon`, `rayon-core`, `crossbeam-*`) and `plotters` (3 crates on Linux: `plotters`, `plotters-backend`, `plotters-svg`), still leaving **54 transitive crates (44 net new)** — because `criterion-plot`, `tinytemplate`, `clap 4.5`, `regex 1`, `ciborium` (+ `zerocopy-derive`), `walkdir`, `itertools`, `cast`, `num-traits`, `oorandom`, `page_size`, `anes`, and `alloca 0.4` are unconditional dependencies.
    - **Feature-flag subtlety in `0.8.2`:** Neither `html_reports` nor `cargo_bench_support` is referenced by any `#[cfg]` in `src/`; HTML/SVG report generation is controlled at runtime by whether `gnuplot` is on `PATH` or the `plotters` feature is enabled (`src/lib.rs:106-121, 411`).
    - **C build script caveat:** `criterion 0.8.0` added `alloca = "0.4"` (`target.'cfg(any(windows, unix))'.dependencies`, `src/routine.rs:258`) for stack-offset cache-line randomization; `alloca 0.4.0` invokes `cc` to compile a tiny C helper during build.
- **`unsafe` posture:** 7 `unsafe` lines across 5 files in `src/stats/` (`mem::transmute` slice-to-newtype `Sample<A>` casts and `get_unchecked`), plus the C `alloca()` call via `alloca::with_alloca`.

### 4.2 `divan` (`0.1.21`)

- **Upstream & maintenance health (primary risk):** [nvzqz/divan](https://github.com/nvzqz/divan) is single-maintainer (`@nvzqz`) and has **not published a release since `v0.1.21` on `2025-04-09`** (~20 months ago as of Dec 2026). Only one documentation commit was merged in all of 2026 (`2026-01-07`), while maintenance PRs — `#82` (update deps), `#98` (fix broken CI), and `#102` (upgrade `syn` to v3) — remain open and unmerged. GitHub forks show no standalone community successor; the only actively maintained derivative is [CodSpeedHQ/codspeed-rust](https://github.com/CodSpeedHQ/codspeed-rust) (`codspeed-divan-compat` `6.0.0`, Oct 2026), which targets CodSpeed's commercial/CI instrumentation platform rather than general local benchmarking.
- **Edition, MSRV, license:** `edition = "2021"`, `rust-version = "1.80.0"`, `MIT OR Apache-2.0`. Empirically tested on `rustc 1.100.0`: `divan-macros`'s pre-main initializer attribute (`#[cfg_attr(..., link_section = ".init_array")]` at `macros/src/lib.rs:68-70`) compiles cleanly in an `edition = "2024"` + `unsafe_code = "forbid"` caller because rustc treats the attribute as originating from an external edition-2021 proc-macro. `#[global_allocator] static ALLOC: divan::AllocProfiler = divan::AllocProfiler::system();` also requires no `unsafe` in caller code.
- **Ergonomics vs. statistical depth (`src/stats/mod.rs:43-55`, `src/alloc.rs`, `README.md`):**
  - **Strengths:** Concise `#[divan::bench(args = [...], types = [...])]` registration, clean tree-formatted terminal tables, `Bencher::with_inputs` for deferred setup/drop timing, `BytesCount`/`ItemsCount` counters, `cargo-nextest` support (`v0.1.18+`), and built-in **`AllocProfiler`** reporting allocation counts and bytes per benchmark (directly useful for `GridEngine` / `AabbTree` / `fill_zones` allocation tuning).
  - **Weaknesses:** `StatsSet` (`src/stats/mod.rs:43-55`) computes only `fastest`, `slowest`, `median`, and `mean`. `divan 0.1.21` has **no bootstrap confidence intervals**, **no saved baselines or automated regression detection**, and **no JSON/machine-readable output** (issues `#10` and `#96` remain open).
- **Dependency footprint & `syn` duplication (`Cargo.toml`, `macros/Cargo.toml`):**
  - Direct deps: `divan-macros = "=0.1.21"` (`1,005 LoC` proc-macro), `cfg-if 1`, `clap 4` (`std`, `env`; default feature `wrap_help` adds `help` + `terminal_size`), `condtype 1.3`, `regex-lite 0.1`, `libc` (unix).
  - Approximate Linux transitive graph: **~18–22 crates**, pure Rust (no `cc` build script).
  - **Version-duplication snag:** `divan-macros/Cargo.toml:20` requires **`syn = "^2.0.18"`**, pulling a second major version of `syn` (`2.x`) into `Cargo.lock` alongside the workspace's `syn 3.0.10`.
- **`unsafe` posture:** Extensive internal `unsafe` — **116 occurrences across 21 files** in `src/` (custom `GlobalAlloc`, `rdtsc`/`cntvct_el0` cycle timers, TLS access, `MaybeUninit`/deferred drop, `.init_array` link-section registration). Does not violate workspace `unsafe_code = "forbid"`, but represents a significantly larger `unsafe` surface than `criterion`.

### 4.3 `[[bench]] harness = false` and `cargo-mutants` Interaction

Verified directly from `sourcefrog/cargo-mutants/src/cargo.rs:97-166` and empirically tested on `cargo 1.100.0`:

| Cargo invocation | Used by `cargo-mutants`? | Compiles `[[bench]] harness = false`? | Runs `[[bench]] harness = false`? | Compiles crate's `[dev-dependencies]`? |
| :--- | :---: | :---: | :---: | :---: |
| `cargo check --tests` | Yes (`Phase::Check`) | **No** | **No** | **Yes** |
| `cargo test --no-run` | Yes (`Phase::Build`) | **No** | **No** | **Yes** |
| `cargo test` | Yes (`Phase::Test`) | **No** | **No** | **Yes** |
| `cargo bench` | No | Yes | Yes | Yes |

**Architectural takeaway for #139:** Adding `criterion` (or `divan`) to `[dev-dependencies]` of mutated crates (`pcb-core`, `pcb-drc`, `pcb-pour`, `pcb-router-grid`) will **not** build or execute `benches/*.rs` during `cargo-mutants`, **but will still force Cargo to compile `criterion`/`divan` (at `opt-level = 3`) during every cold `cargo test` / `cargo-mutants` build of those crates**. Placing microbenchmarks in a dedicated workspace bench crate (e.g., `crates/pcb-microbench`, excluded in `.cargo/mutants.toml`) or behind an opt-in bench package eliminates 100% of that compile-time cost from core test and mutation runs.

---

## 5. Property-Based Testing: `proptest` (`1.12.0`)

- **Upstream & maintenance:** [proptest-rs/proptest](https://github.com/proptest-rs/proptest), `v1.12.0` tagged `2026-10-10`, `edition = "2021"`, `rust-version = "1.88"`, `MIT OR Apache-2.0` (`proptest/Cargo.toml`, `LICENSE-APACHE`, `LICENSE-MIT`). Actively maintained (`1.9.0` Oct 2025 → `1.10.0` Feb 2026 → `1.11.0` Mar 2026 → `1.12.0` Oct 2026), tracking `rand 0.10`, `chacha20 0.10`, `bit-set 0.11`, and `syn 3.0`, with prompt soundness fixes (`#649`, `#652`).
- **Dependency footprint & feature tuning (`proptest/Cargo.toml`):**
  - **Zero proc-macros by default:** `proptest!` is a declarative `macro_rules!` macro. Optional `attr-macro` (`proptest-macro 0.6.0`) and standalone `proptest-derive 0.9.0` are opt-in and both use `syn 3.0` (matching `Cargo.lock`).
  - **Default features** (`["std", "fork", "timeout", "bit-set"]`): 12 direct deps (`bitflags`, `core_detect`, `unarray`, `num-traits`, `regex-syntax`, `bit-set`, `bit-vec`, `rand 0.10`, `rand_xorshift 0.5`, `chacha20 0.10`, `rusty-fork`, `tempfile`) → **~28–32 transitive crates** on Linux (note `tempfile` overlaps if #139 also adopts `tempfile`).
  - **Recommended minimal config (`default-features = false, features = ["std"]`):** Drops `fork` (`rusty-fork`, `tempfile`, `fnv`, `quick-error`, `wait-timeout`), `timeout`, and `bit-set` (`bit-set`, `bit-vec`), leaving **~18–20 transitive crates**. Note that `regex-syntax` remains enabled under `std` (`std = ["rand/std", "rand/sys_rng", "regex-syntax", "num-traits/std"]`) to support string/regex strategies (useful for `pcb-io` S-expression fuzzing).
- **`unsafe` posture (`proptest/src/`):**
  - **Zero active `unsafe` in default or `std`-only builds.** Only two files contain `unsafe`:
    1. `src/test_runner/scoped_panic_hook.rs` (2 blocks) — gated behind `#[cfg(feature = "handle-panics")]` (**off by default**).
    2. `src/test_runner/rng.rs` (3 `rdrand_slice` blocks) — gated behind `#[cfg(feature = "hardware-rng")]` (**off by default**, `no_std` x86 only).
  - `src/sugar.rs:1200` explicitly notes the crate's goal to stay `unsafe`-free.
- **Determinism, shrinking, & regression persistence (`proptest/src/test_runner/config.rs`, `rng.rs`):**
  - Defaults (`config.rs:157-193`): `cases = 256`, `max_shrink_iters = u32::MAX`, `max_shrink_time = 0` (unbounded), `rng_algorithm = RngAlgorithm::ChaCha` (`chacha20::ChaCha20Rng`), `rng_seed = RngSeed::Random`, `failure_persistence = Some(FileFailurePersistence::SourceParallel("proptest-regressions"))`.
  - Every `Strategy` pairs generation with a `ValueTree` shrinker, automatically minimizing failing `Nm(i64)` coordinates, polygons, or S-expression trees to minimal counterexamples and recording the failing seed in `proptest-regressions/<module>.txt` for deterministic replay before random cases.
  - Full runtime control via env vars (`config.rs:26-42`): `PROPTEST_CASES`, `PROPTEST_MAX_SHRINK_ITERS`, `PROPTEST_MAX_SHRINK_TIME`, `PROPTEST_RNG_SEED`, and `PROPTEST_DISABLE_FAILURE_PERSISTENCE`.
- **Critical `cargo-mutants` interaction & concrete mitigations for `pcb-router-rs`:**
  - Auditing `sourcefrog/cargo-mutants/src/config.rs:34-94` confirms **`.cargo/mutants.toml` has NO `env` field** — environment variables cannot be configured in `mutants.toml`.
  - Under this repo's `cargo-mutants` setup (`[profile.mutants]` compiles workspace crates at `opt-level = 0`, and `.github/workflows/mutants.yml:168,299` invokes `cargo mutants --in-place`), unmitigated `proptest` tests trigger **three hazards**:
    1. **256× runtime amplification** on every surviving mutant (and on baseline timeout calculation).
    2. **Wasted shrinking time on caught mutants:** When a mutant breaks a property, `max_shrink_iters = u32::MAX` + `max_shrink_time = 0` makes `proptest` spend seconds/minutes shrinking a deliberately injected bug before failing.
    3. **Working-tree pollution under `--in-place`:** Every caught mutant writes a failing seed into `proptest-regressions/*.txt` in the live workspace, which then replays and falsely fails subsequent mutants or dirties git!
  - **Required mitigations if `proptest` is adopted:**
    1. **Set env vars in `.github/workflows/mutants.yml`** (both `mutants-pr-shard` and `mutants-sweep` job `env:` blocks):
       ```yaml
       PROPTEST_CASES: "16"
       PROPTEST_MAX_SHRINK_ITERS: "0"
       PROPTEST_DISABLE_FAILURE_PERSISTENCE: "1"
       ```
    2. **Guard local `cargo mutants` runs too:** Either name heavy/pour-level property tests with a shared prefix (e.g., `prop_`) and skip slow ones via `additional_cargo_test_args` in `.cargo/mutants.toml` (just as KiCad fixture tests are skipped at `.cargo/mutants.toml:29-36`), or document a wrapper/default `Config` when `cfg` / env dictates. Fast `pcb-core` geometry and `pcb-io` S-expression proptests run in a few milliseconds at `PROPTEST_CASES=16` with shrinking disabled and can stay active to catch subtle boundary mutants.

---

## 6. Synthesis & Recommendations for Grilling Tickets (#137, #139)

1. **HTML Templating (feeds [#137](https://github.com/domesticmouse/pcb-router-rs/issues/137)):**
   - **Keep `pcb-harness` hand-rolled** (~80 lines in `crates/pcb-harness/src/lib.rs`) so downstream `pcb-router-grid` and `pcb-pour` test builds incur zero template proc-macro overhead.
   - **For `pcb-bench` (~946 lines):**
     - Choose **`maud 0.28.0`** if minimizing dependency/compile-time weight (**4 new crates**, `1,618 LoC` proc-macro) and keeping templates inline as composable Rust functions (`Html`/`HtmlLazy`) is prioritized (accepting manual indentation inside `html! { ... }`, `0.28.0`'s new `Html::from_already_escaped(_const)` API, and solo-maintainer bus factor).
     - Choose **`askama 0.16.1`** (`default-features = false, features = ["derive", "std"]`, **5 new crates**) if editing `pcb-bench`'s ~276 lines of inline CSS/JS + HTML tables in real `.html` files with standard editor/formatter tooling and multi-maintainer sustainability outweighs its heavier one-time proc-macro compile cost (`20,454 LoC` at `opt-level = 3`, isolated to leaf binary `pcb-bench`).
2. **Microbenchmarking (feeds [#139](https://github.com/domesticmouse/pcb-router-rs/issues/139)):**
   - **Prefer `criterion 0.8.2`** over `divan 0.1.21` for any adopted benchmark harness: `criterion` is actively maintained under `criterion-rs`, aligns with `syn 3`, and delivers the statistical rigor (bootstrap CIs + saved-baseline regression detection) needed to validate routing/DRC/pour optimizations — whereas `divan` has been stagnant for ~20 months, duplicates `syn 2.x`, and lacks baseline comparison and CIs.
   - **Isolate benchmark `[dev-dependencies]`** in a dedicated bench crate (excluded from `.cargo/mutants.toml`) rather than attaching `criterion`'s 52 new crates + `cc`/`alloca` build script to `pcb-core`/`pcb-drc`/`pcb-pour`/`pcb-router-grid`. (If lightweight allocation profiling is needed alongside `criterion`, evaluate `dhat` or existing `RouteStats.estimated_heap_bytes`.)
3. **Property-Based Testing (feeds [#139](https://github.com/domesticmouse/pcb-router-rs/issues/139)):**
   - **Strong candidate to adopt `proptest 1.12.0`** with **`default-features = false, features = ["std"]`** in `[dev-dependencies]` of `pcb-core`, `pcb-io`, and `pcb-pour` (zero proc-macros, zero internal `unsafe`, ~18–20 transitive crates, ideal for exact `i64`/`i128` geometry and `sexpr` round-trip/parser invariants).
   - **Gate adoption on `cargo-mutants` guardrails:** Add `PROPTEST_CASES`, `PROPTEST_MAX_SHRINK_ITERS=0`, and `PROPTEST_DISABLE_FAILURE_PERSISTENCE=1` to `.github/workflows/mutants.yml` (and `.gitignore` / policy for `proptest-regressions/` files) before merging the first property test.
