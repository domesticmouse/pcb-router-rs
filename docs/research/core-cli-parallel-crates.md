# Research: Core, CLI, and Parallelism Crate Candidates (`clap`, `thiserror`, `rustc-hash`, `rayon`, `tempfile`, `anyhow`, `jiff`/`time`)

**Date:** 2026-12-26
**Ticket:** [#133](https://github.com/domesticmouse/pcb-router-rs/issues/133) (`wayfinder:research`)
**Map:** [#132](https://github.com/domesticmouse/pcb-router-rs/issues/132) (Cargo crate adoption and workspace dependency policy)
**Originating Issue:** [#130](https://github.com/domesticmouse/pcb-router-rs/issues/130)
**Blocks:** [#136](https://github.com/domesticmouse/pcb-router-rs/issues/136), [#137](https://github.com/domesticmouse/pcb-router-rs/issues/137), [#138](https://github.com/domesticmouse/pcb-router-rs/issues/138), [#139](https://github.com/domesticmouse/pcb-router-rs/issues/139)

**Primary sources audited (queried 2026-12-26):**
- Workspace state: `Cargo.toml`, `Cargo.lock`, `README.md`, `crates/pcb-bench/src/main.rs`, `crates/pcb-harness/src/lib.rs`, `crates/pcb-harness/src/fixtures.rs`, `crates/pcb-core/src/{board,router}.rs`, `crates/pcb-io/src/{kicad,sexpr}.rs`, `crates/pcb-pour/src/lib.rs` (toolchain observed in CI/VM: `rustc 1.100.0`, `cargo 1.100.0`).
- `clap` `4.6.10`: [clap-rs/clap](https://github.com/clap-rs/clap) (`Cargo.toml`, `clap_builder/Cargo.toml`, `clap_derive/Cargo.toml`, `clap_lex/Cargo.toml`, `src/lib.rs`, `clap_builder/src/{lib.rs,derive.rs,builder/arg.rs,parser/parser.rs}`, `clap_derive/src/lib.rs`, `clap_lex/src/{lib.rs,ext.rs}`, releases), [rust-cli/anstyle](https://github.com/rust-cli/anstyle), [rapidfuzz/strsim-rs](https://github.com/rapidfuzz/strsim-rs), [withoutboats/heck](https://github.com/withoutboats/heck).
- `thiserror` `2.0.24`: [dtolnay/thiserror](https://github.com/dtolnay/thiserror) (`Cargo.toml`, `impl/Cargo.toml`, `src/lib.rs`, `impl/src/{lib.rs,scan_expr.rs}`, releases `2.0.0`–`2.0.24`), [serde-rs/serde](https://github.com/serde-rs/serde) (`serde_derive/Cargo.toml`).
- `rustc-hash` `2.1.5`: [rust-lang/rustc-hash](https://github.com/rust-lang/rustc-hash) (`Cargo.toml`, `src/{lib.rs,random_state.rs,seeded_state.rs}`, releases).
- `rayon` `1.12.0`: [rayon-rs/rayon](https://github.com/rayon-rs/rayon) (`Cargo.toml`, `rayon-core/Cargo.toml`, `src/{lib.rs,iter/mod.rs,iter/collect/mod.rs}`, `rayon-core/src/lib.rs`, tag `v1.12.0`), [crossbeam-rs/crossbeam](https://github.com/crossbeam-rs/crossbeam), [rayon-rs/either](https://github.com/rayon-rs/either).
- `tempfile` `3.27.0`: [Stebalien/tempfile](https://github.com/Stebalien/tempfile) (`Cargo.toml`, `src/{lib.rs,dir/mod.rs,file/imp/windows.rs}`, tag `v3.27.0`), [smol-rs/fastrand](https://github.com/smol-rs/fastrand), [matklad/once_cell](https://github.com/matklad/once_cell), [rust-random/getrandom](https://github.com/rust-random/getrandom), [bytecodealliance/rustix](https://github.com/bytecodealliance/rustix).
- `anyhow` `1.0.105`: [dtolnay/anyhow](https://github.com/dtolnay/anyhow) (`Cargo.toml`, `src/{lib.rs,context.rs,error.rs}`, releases `1.0.101`–`1.0.105`).
- `jiff` `1.1.1`: [BurntSushi/jiff](https://github.com/BurntSushi/jiff) (`Cargo.toml`, `COPYING`, `CHANGELOG.md`, `crates/{jiff,jiff-core,jiff-tzdb,jiff-tzdb-platform,jiff-static}/Cargo.toml`, `crates/jiff/src/{lib.rs,fmt/mod.rs,fmt/buffer.rs,tz/timezone.rs}`, tag `1.1.1`).
- `time` `0.3.55`: [time-rs/time](https://github.com/time-rs/time) (`Cargo.toml`, `time/Cargo.toml`, `time-core/Cargo.toml`, `time/src/{lib.rs,format_description/well_known/rfc3339.rs,formatting/iso8601.rs,sys/local_offset_at/unix.rs}`, releases), [jhpratt/deranged](https://github.com/jhpratt/deranged), [jhpratt/num-conv](https://github.com/jhpratt/num-conv), [jhpratt/powerfmt](https://github.com/jhpratt/powerfmt).
- Security advisories: [rustsec/advisory-db](https://github.com/rustsec/advisory-db) (`crates/{anyhow,time,rustix,anstream,crossbeam-deque,crossbeam-utils}/`).

---

## Executive Summary

All eight audited crates are actively maintained, compile cleanly under Rust `edition = "2024"` (`rustc 1.100.0` in this environment; all MSRVs ≤ `1.88`), and have permissive licenses compatible with `pcb-router-rs`'s `Apache-2.0` workspace license. None violate `[workspace.lints.rust] unsafe_code = "forbid"` (which applies only to workspace crates, not external dependencies).

Key primary-source findings that directly affect adoption decisions in tickets [#136](https://github.com/domesticmouse/pcb-router-rs/issues/136)–[#139](https://github.com/domesticmouse/pcb-router-rs/issues/139):

1. **Zero duplicate `syn` major version for `thiserror` and `clap`:** `Cargo.lock` already includes `syn 3.0.10`, `quote 1.0.47`, `proc-macro2 1.0.107`, and `unicode-ident 1.0.27` (pulled by `serde_derive 1.0.230`). Both `thiserror-impl 2.0.24` (`syn = "3"`) and `clap_derive 4.6.9` (`syn = { version = "3.0.10", features = ["full"] }`) resolve to the **same `syn 3.x` crate**. `thiserror 2.0.24` therefore adds **zero** new transitive crates beyond `thiserror` + `thiserror-impl`; `clap_derive` adds only `heck 0.5.0` plus `syn`'s `"full"` feature.
2. **`clap` (`derive`, `env`) feature-trimming & unit-test caveat:** Default features pull `anstream` (+5–6 ANSI crates) and `strsim` (`MIT`-only). Using `default-features = false, features = ["std", "help", "usage", "error-context", "derive", "env"]` drops `anstream` and `strsim` while keeping usage/help/conflicts/env. **Caveat for `pcb-bench` tests:** `clap_builder`'s `Arg::env` calls `std::env::var_os` eagerly inside `try_parse_from`, and treats empty strings (`GITHUB_SHA=""`) as present values rather than absent — so CI tests where `GITHUB_SHA` is set need explicit isolation and empty-string handling.
3. **`rustc-hash` `2.1.5` determinism nuances:** Default `FxHashMap`/`FxHashSet` uses a fixed zero seed (`FxBuildHasher`), zero transitive dependencies, and **zero `unsafe` code**. However, hash values differ between **32-bit and 64-bit targets** (different multiplier `K`, different `finish()` bit-mix, and `FAST_WIDE_MUL` branching in `hash_bytes`), and `std::collections::HashMap` iteration order still depends on `hashbrown` internals. It gives same-architecture run-to-run determinism without SipHash overhead, but externally observable outputs (SVG/JSON/routing) should still sort keys rather than rely on hash iteration order.
4. **`rayon` `1.12.0` order preservation vs. timing noise:** `slice.par_iter().map(...).collect::<Vec<_>>()` is **strictly order-preserving** via `IndexedParallelIterator` + `CollectConsumer`. Thread count is configurable via `ThreadPoolBuilder::new().num_threads(n)` (scoped `.build()` or process-wide `.build_global()`) or `RAYON_NUM_THREADS` (when `num_threads` is unset/`0`). However, running multi-fixture benchmarks concurrently shares CPU cores/caches/allocator locks, which inflates per-fixture wall-clock `elapsed_ms` and can trip `max_elapsed_ms` regression gates in `pcb-harness/src/fixtures.rs:560` unless a serial (`--jobs 1` / sequential path) mode is preserved for strict timing checks.
5. **`tempfile` `3.27.0` (dev-dependency):** `TempDir` and `NamedTempFile` clean up via `Drop` on normal exit and unwinding panics (not on `panic = "abort"`, `process::exit`, or fatal signals). Platform transitive deps are small and OS-idiomatic (`fastrand`, `once_cell`, `getrandom`, plus `rustix` on Unix or `windows-sys` on Windows). Note `rustix < 1.1.6` had an xattr-only soundness advisory (`RUSTSEC-2026-0486`, patched in `1.1.6`, latest `1.1.7`, unused by `tempfile`).
6. **`anyhow` `1.0.105`:** Zero runtime dependencies (old `backtrace` dep removed in `1.0.102`), rich `Context`/`with_context` ergonomics for both `Result` and `Option`. Uses internal `unsafe` for its custom thin-pointer vtable; `RUSTSEC-2026-0190` (UB in `downcast_mut` after `context`) affected `< 1.0.103` and is patched in `1.0.103+`.
7. **`jiff` `1.1.1` vs. `time` `0.3.55` vs. existing 28-line formatter:** `jiff` reached `1.1.1` (`edition = "2024"`, `Unlicense OR MIT` — notably without an `Apache-2.0` option; default features pull `jiff-core` on Unix plus embedded tzdb `jiff-tzdb-platform`/`jiff-tzdb` and `windows-link` on Windows). `time` `0.3.55` (`MIT OR Apache-2.0`, `edition = "2024"`, MSRV `1.88`) pulls `time-core`, `deranged`, `num-conv`, `powerfmt` plus `formatting` feature for `Rfc3339`. Both are far heavier than `pcb-bench`'s existing 28-line pure-Rust, zero-dep, unit-tested Howard Hinnant formatter (`format_unix_timestamp` + `format_utc_timestamp` in `crates/pcb-bench/src/main.rs:239-267`).

---

## 1. Existing Workspace Baseline (`Cargo.toml` & `Cargo.lock`)

Before evaluating incremental footprint, `Cargo.lock` currently contains **14 external crates** (across `serde` + `derive`, `serde_json`, `winnow`, and `i_overlay`):

| Group | Crates already in `Cargo.lock` | Notable shared overlap with candidates |
| :--- | :--- | :--- |
| **Proc-macro stack** (via `serde_derive 1.0.230`) | `proc-macro2 1.0.107`, `quote 1.0.47`, `syn 3.0.10`, `unicode-ident 1.0.27` | Directly shared with `thiserror-impl 2.0.24` and `clap_derive 4.6.9` (all on `syn 3.x`!). `serde_derive` enables `syn` features `["clone-impls", "derive", "parsing", "printing", "proc-macro"]` (not `"full"`). |
| **Runtime JSON / Parsing** | `serde 1.0.230`, `serde_core 1.0.230`, `serde_json 1.0.157`, `itoa 1.0.19`, `memchr 2.8.4`, `zmij 1.0.23`, `winnow 1.0.5` | `serde_core` is optionally shared if `jiff`/`time` serde features were ever enabled. |
| **Polygon Booleans** (in `pcb-pour`) | `i_overlay 9.5.0`, `i_float 5.1.0`, `i_shape 5.0.0`, `i_key_sort 0.12.0`, `i_tree 0.20.0`, `libm 0.2.16` | Note `i_overlay` also has an optional `allow_multithreading` feature backed by `rayon` (not currently enabled). |

Workspace invariants from `Cargo.toml`:
- `resolver = "3"`, `edition = "2024"`, `license = "Apache-2.0"`, `[workspace.lints.rust] unsafe_code = "forbid"`.
- `[profile.dev.package."*"] opt-level = 3` (external crates are compiled with optimizations even in `dev` and `mutants` builds, so heavy proc-macro or runtime crates primarily impact cold build time and `Cargo.lock` audit surface, not incremental workspace rebuilds).
- Standing preference from Map [#132](https://github.com/domesticmouse/pcb-router-rs/issues/132): keep `pcb-core` strictly zero-dependency; evaluate external dependencies for outer crates (`pcb-io`, `pcb-drc`, `pcb-pour`, `pcb-harness`, `pcb-bench`, `pcb-router-*`).

---

## 2. Candidate Comparison Matrix

All versions, dates, licenses, MSRVs, editions, and RustSec histories verified from upstream GitHub repositories and `rustsec/advisory-db` on `2026-12-26`.

| Crate | Latest Stable (Release Date) | Crate Edition / MSRV | License (SPDX) | `Apache-2.0` Compat | New Direct + Transitive Crates (Linux, beyond `Cargo.lock`) | Proc-Macro Stack | `unsafe` Posture | RustSec Status (Latest) |
| :--- | :--- | :--- | :--- | :---: | :--- | :--- | :--- | :--- |
| **`clap`** (`derive`, `env`) | `4.6.10` (2026-11-24) | `2024` / `1.85` | `MIT OR Apache-2.0` (`strsim`: `MIT`) | Yes | **Default + `derive,env`:** ~11–12 new crates (`clap`, `clap_builder`, `clap_lex`, `clap_derive`, `heck`, `anstyle`, `strsim`, `anstream` + 4–5 ANSI crates).<br>**Minimal (`default-features = false`):** **6 new crates** (`clap`, `clap_builder`, `clap_lex`, `clap_derive`, `heck`, `anstyle`). | `clap_derive` (`syn 3` + `"full"`, `quote`, `proc-macro2` already in lockfile; adds `heck 0.5.0`) | `#![forbid(unsafe_code)]` in `clap`, `clap_builder`, `clap_derive`; tiny audited `unsafe` in `clap_lex` (`OsStr::from_encoded_bytes_unchecked`) | Clean (`anstream` `RUSTSEC-2024-0404` patched in `0.6.8`; `clap` uses `1.0.0`) |
| **`thiserror`** | `2.0.24` (2026-12-23) | `2021` / `1.77` | `MIT OR Apache-2.0` | Yes | **2 new crates** (`thiserror`, `thiserror-impl`); **0 new transitive deps** (`syn 3`, `quote`, `proc-macro2`, `unicode-ident` already in `Cargo.lock`) | `thiserror-impl` (`syn = "3"`, `quote`, `proc-macro2` — no `"full"` feature) | **Zero `unsafe` code** (1 grep hit in `scan_expr.rs:46` is parsing the Rust keyword `"unsafe"`) | Clean (none) |
| **`rustc-hash`** | `2.1.5` (2026-12-15) | `2021` / `1.77` | `Apache-2.0 OR MIT` | Yes | **1 new crate** (`rustc-hash`), **0 transitive deps** (with default `std` feature; optional `rand` feature pulls `rand 0.9`) | None | **Zero `unsafe` code** across entire repo (no `#![forbid(unsafe_code)]` attr) | Clean (none) |
| **`rayon`** | `1.12.0` (2026-04-14) | `2024` / `1.85` | `MIT OR Apache-2.0` | Yes | **6 new crates** (`rayon`, `rayon-core`, `either`, `crossbeam-deque`, `crossbeam-epoch`, `crossbeam-utils`) | None | Inherent `unsafe` (25 files across `rayon` + `rayon-core`, plus `crossbeam-*` lock-free atomics/work-stealing; `unsafe_op_in_unsafe_fn = "deny"`) | Clean (historical `crossbeam-deque` `RUSTSEC-2021-0093` & `crossbeam-utils` `RUSTSEC-2022-0041` patched long ago) |
| **`tempfile`** (dev-dep) | `3.27.0` (2026-03-11) | `2021` / `1.63` | `MIT OR Apache-2.0` (`rustix`: `Apache-2.0 WITH LLVM-exception OR Apache-2.0 OR MIT`) | Yes | **Linux:** ~8–9 new crates (`tempfile`, `fastrand`, `once_cell`, `getrandom`, `cfg-if`, `libc`, `rustix`, `bitflags`, `linux-raw-sys`).<br>**macOS:** replaces `linux-raw-sys` with `errno` (+`libc`).<br>**Windows:** `fastrand`, `once_cell`, `getrandom`, `windows-sys` (+ targets). | None | Minimal OS-FFI `unsafe`: **0 `unsafe`** in Unix `tempfile` itself (delegates to `rustix` syscalls); direct Win32 FFI `unsafe` in `src/file/imp/windows.rs` | Clean on latest (`rustix` `RUSTSEC-2026-0486` xattr bug patched in `1.1.6`, latest `1.1.7`; unused by `tempfile`) |
| **`anyhow`** | `1.0.105` (2026-11-23) | `2021` / `1.68` | `MIT OR Apache-2.0` | Yes | **1 new crate** (`anyhow`), **0 runtime transitive deps** | None | Audited internal `unsafe` in 5 `src/` files for thin-pointer vtable / `Own`/`Ref`/`Mut` (`unsafe_op_in_unsafe_fn` denied) | **Patched:** `RUSTSEC-2026-0190` (`downcast_mut` UB after `context`) affected `< 1.0.103`; fixed in `1.0.103+` |
| **`jiff`** | `1.1.1` (2026-12-09) | `2024` / `1.85` | `Unlicense OR MIT` | Yes (via `MIT`/`Unlicense`, no `Apache-2.0` option) | **Default on Linux/macOS:** **2 crates** (`jiff`, `jiff-core`).<br>**Default on Windows:** **5 crates** (+ `jiff-tzdb-platform`, `jiff-tzdb`, `windows-link`).<br>**Minimal (`default-features = false, features = ["std"]`):** **2 crates** on all OSes. | Optional only (`jiff-static`, off by default) | Audited `unsafe` in ~8 library files (tagged `TimeZone` repr, `MaybeUninit`/spare-capacity formatting buffer, OS TZ FFI on Windows/Android/Emscripten) | Clean (none) |
| **`time`** | `0.3.55` (2026-08-01) | `2024` / `1.88` | `MIT OR Apache-2.0` | Yes | **Default + `formatting`:** **5 crates** (`time`, `time-core`, `deranged`, `num-conv`, `powerfmt`). (`local-offset` adds `libc` + `num_threads`; `macros` adds `time-macros`.) | Optional only (`time-macros`, off by default) | Audited `unsafe` across ~40 files (ranged-int `new_unchecked` formatting/parsing fast paths, `libc::localtime_r` behind `local-offset`; `unsafe_op_in_unsafe_fn = "deny"`, `undocumented_unsafe_blocks = "deny"`) | **Patched:** `RUSTSEC-2020-0071` (`< 0.2.23`, Unix `local-offset`) and `RUSTSEC-2026-0009` (`< 0.3.47`, RFC 2822 recursion DoS); both patched |

---

## 3. Detailed Candidate Findings

### 3.1 `clap` (`4.6.10`, `derive` + `env`)

- **Primary sources:** [clap-rs/clap `Cargo.toml`](https://github.com/clap-rs/clap/blob/master/Cargo.toml), [`clap_builder/Cargo.toml`](https://github.com/clap-rs/clap/blob/master/clap_builder/Cargo.toml), [`clap_derive/Cargo.toml`](https://github.com/clap-rs/clap/blob/master/clap_derive/Cargo.toml), [`clap_lex/Cargo.toml`](https://github.com/clap-rs/clap/blob/master/clap_lex/Cargo.toml), [`clap_builder/src/derive.rs`](https://github.com/clap-rs/clap/blob/master/clap_builder/src/derive.rs), [`clap_builder/src/builder/arg.rs`](https://github.com/clap-rs/clap/blob/master/clap_builder/src/builder/arg.rs), [`clap_builder/src/parser/parser.rs`](https://github.com/clap-rs/clap/blob/master/clap_builder/src/parser/parser.rs).
- **Version, MSRV, Edition:** `clap 4.6.10` (released `2026-11-24`), workspace `edition = "2024"`, MSRV `rust-version = "1.85"`. Fully compatible with `pcb-router-rs` (`edition = "2024"`, `rustc 1.100.0`).
- **License:** `MIT OR Apache-2.0` across `clap`, `clap_builder`, `clap_derive`, `clap_lex`, `heck`, and the `anstyle`/`anstream` family. **Transitive nuance:** the default `suggestions` feature pulls `strsim 0.11.1`, which is `MIT`-only (permissive and compatible with `Apache-2.0`, but not dual-licensed `Apache-2.0`).
- **Dependency footprint (`derive` + `env` vs. minimal features):**
  - `clap` default features are `["std", "color", "help", "usage", "error-context", "suggestions"]`.
  - Enabling `env` adds **zero extra crates** (`env = ["clap_builder/env"]` only gates `std::env::var_os` lookups inside `clap_builder`).
  - Enabling `derive` pulls `clap_derive 4.6.9`, whose dependencies are:
    - `syn = { version = "3.0.10", features = ["full"] }` (same major/minor/patch as `Cargo.lock`'s `syn 3.0.10`, adding `"full"` feature compilation),
    - `quote = "1.0.47"` and `proc-macro2 = "1.0.107"` (exact match with `Cargo.lock`),
    - `heck = "0.5.0"` (zero-dep case-conversion crate, `MIT OR Apache-2.0`).
  - Default `color` pulls `anstream 1.0.0` → `anstyle`, `anstyle-parse`, `anstyle-query`, `colorchoice`, `utf8parse`, `is_terminal_polyfill` (plus `anstyle-wincon` on Windows). Default `suggestions` pulls `strsim 0.11.1`.
  - **Minimal feature option:** `clap = { version = "4", default-features = false, features = ["std", "help", "usage", "error-context", "derive", "env"] }` cuts the new-crate count from ~11–12 down to **6** (`clap`, `clap_builder`, `clap_lex`, `clap_derive`, `heck`, `anstyle`) and eliminates `anstream` + `strsim`, while preserving full `--help`, usage lines, error context, conflicts, `derive`, and `env`.
- **`unsafe` posture:** `clap/src/lib.rs:85`, `clap_builder/src/lib.rs:9`, and `clap_derive/src/lib.rs:18` all declare `#![forbid(unsafe_code)]`. Only `clap_lex` (`clap_lex/src/ext.rs:207,232,276`, `clap_lex/src/lib.rs:458,485`) contains a handful of documented `unsafe` blocks calling `OsStr::from_encoded_bytes_unchecked` on UTF-8 boundaries derived from `as_encoded_bytes()`.
- **Technical fit for `pcb-bench` (`crates/pcb-bench/src/main.rs`):**
  - Replaces `USAGE`, `parse_args_from`, and `parse_args` (`main.rs:20–213`, ~190 lines) strictly inside the CLI binary crate (zero impact on library crates or `cargo-mutants` targets).
  - **Conflict rules:** `#[arg(long, conflicts_with = "no_fixtures")]` on `--fixture` and `#[arg(long, conflicts_with_all = ["emi_stitch", "pour_config"])]` on `--no-pour` declaratively enforce all existing mutual-exclusion rules (`main.rs:160–168`).
  - **Unit test ergonomics (`try_parse_from`):** `Parser::try_parse_from` (`clap_builder/src/derive.rs:71-78`) accepts any `IntoIterator<Item = impl Into<OsString> + Clone>` and returns `Result<Self, clap::Error>` (with `ErrorKind::DisplayHelp` for `--help`/`-h`) without exiting the process. Note that `try_parse_from` expects argv[0] (binary name) as the first element (unlike current `parse_args_from`, which starts at argv[1]).
  - **Critical `env` caveat for `pcb-bench`:** In `clap_builder/src/builder/arg.rs:2205-2213`, `Arg::env` calls `std::env::var_os(&name)` **eagerly during `Command` construction**, and `Parser::add_env` (`clap_builder/src/parser/parser.rs:1411-1435`) applies any `Some(val)` even if `val` is empty (`""`). Consequently:
    1. Unit tests calling `CliArgs::try_parse_from(["pcb-bench"])` inside GitHub Actions CI will read the live `GITHUB_SHA`, `GITHUB_REF_NAME`, and `GITHUB_REPOSITORY` environment variables unless tests either pass explicit flags or isolate env lookups.
    2. An empty env var like `GITHUB_SHA=""` will yield `Some("")` instead of falling through to `detect_git_sha()`, so the post-parse `.filter(|s| !s.is_empty()).unwrap_or_else(...)` fallback in `main.rs:193-210` must still guard empty strings (or use a custom `value_parser`).
- **Maintenance health:** Flagship Rust CLI crate (17k+ stars, maintained by Ed Page / `clap-rs`), active steady releases (`v4.6.7` Sep 2026, `v4.6.9` Nov 2026, `v4.6.10` Nov 2026), no RustSec advisories on `clap` (`anstream`'s 2024 `RUSTSEC-2024-0404` was patched in `0.6.8`; `clap 4.6.10` requires `anstream 1.0.0`).

---

### 3.2 `thiserror` (`2.0.24`)

- **Primary sources:** [dtolnay/thiserror `Cargo.toml`](https://github.com/dtolnay/thiserror/blob/master/Cargo.toml), [`impl/Cargo.toml`](https://github.com/dtolnay/thiserror/blob/master/impl/Cargo.toml), [`src/lib.rs`](https://github.com/dtolnay/thiserror/blob/master/src/lib.rs), [`impl/src/lib.rs`](https://github.com/dtolnay/thiserror/blob/master/impl/src/lib.rs), [v2.0.0 release notes](https://github.com/dtolnay/thiserror/releases/tag/2.0.0).
- **Version, MSRV, Edition:** `thiserror 2.0.24` (released `2026-12-23`), `edition = "2021"`, MSRV `rust-version = "1.77"`. Compiles cleanly in Rust `edition = "2024"` workspaces.
- **License:** `MIT OR Apache-2.0` (`thiserror`, `thiserror-impl`, and all transitive proc-macro deps `proc-macro2`/`quote`/`syn`/`unicode-ident` are `MIT OR Apache-2.0`, with `unicode-ident` also offering `Unicode-3.0`). Fully compatible with `Apache-2.0`.
- **Dependency footprint & workspace overlap:**
  - `thiserror 2.0.24` has **one** dependency: `thiserror-impl = "=2.0.24"`.
  - `thiserror-impl 2.0.24` depends on `proc-macro2 = "1.0.74"`, `quote = "1.0.35"`, `syn = "3"` (default features only — does **not** activate `syn/full`).
  - Because `Cargo.lock` **already contains** `proc-macro2 1.0.107`, `quote 1.0.47`, `syn 3.0.10`, and `unicode-ident 1.0.27` (for `serde_derive 1.0.230`), adding `thiserror = "2"` introduces **zero new transitive crates** and **no extra `syn` features** — only `thiserror` + `thiserror-impl` themselves.
  - Runtime footprint is near zero: `thiserror` does not appear in public API signatures; switching between hand-written `Display`/`Error`/`From` impls and `#[derive(thiserror::Error)]` is SemVer-transparent (`src/lib.rs:41-44`).
- **`unsafe` posture:** **Zero `unsafe` code** in both `thiserror` and `thiserror-impl` (the sole substring match in `impl/src/scan_expr.rs:46` is matching the `unsafe` keyword token in format-arg expressions).
- **v2 vs. v1 changes (`v2.0.0` release notes):**
  - `no_std` support out of the box via `default-features = false` (enabled by `core::error::Error` stabilization; default `std` feature only adds ergonomic `{path}` formatting for `Path`/`PathBuf`).
  - `#[error(fmt = path::to::fn)]` for out-of-line formatting logic on complex variants.
  - Variant-level `#[error(transparent)]` can now override an enum-level `#[error("...")]` format message.
  - `r#source` field name opts out of automatic `Error::source()` wiring (when a field is literally named `source` but isn't a cause error).
  - Unraw keyword interpolation (`{type}` instead of `{r#type}`), stricter positional/tuple format arg disambiguation, and requiring a direct `thiserror` dependency wherever `#[derive(Error)]` is expanded.
- **`#[source]` / `#[from]` behavior (`src/lib.rs:106-162`):**
  - `#[from]` generates both `impl From<Inner> for MyError` AND wires `Error::source()` to return `Some(inner)` (you never write both `#[from]` and `#[source]`). A `#[from]` variant cannot carry extra non-backtrace fields.
  - `#[source]` (or any field named `source`) wires `Error::source()` without generating `From` — ideal for contextual variants that carry extra fields alongside a wrapped error (e.g., `KicadError::Io { path, #[source] source: std::io::Error }` or `PourError`).
  - In `pcb-router-rs`, `KicadError` (`crates/pcb-io/src/kicad.rs:151`) and `RouteError` (`crates/pcb-core/src/router.rs:9`) currently lack `Error::source()` implementations; `thiserror` fixes `source()` chaining automatically on outer crates (`pcb-io`, `pcb-pour`), while keeping `pcb-core` zero-dependency per Map #132's standing preference (`BoardValidationError` and `RouteError` can keep hand-written `Display`/`Error` impls).
- **Maintenance health:** Maintained by David Tolnay (`dtolnay`), one of the highest-reliability crates in the Rust ecosystem (releases up to `2.0.24` on `2026-12-23`), zero RustSec advisories.

---

### 3.3 `rustc-hash` (`2.1.5`)

- **Primary sources:** [rust-lang/rustc-hash `Cargo.toml`](https://github.com/rust-lang/rustc-hash/blob/master/Cargo.toml), [`src/lib.rs`](https://github.com/rust-lang/rustc-hash/blob/master/src/lib.rs), [`src/seeded_state.rs`](https://github.com/rust-lang/rustc-hash/blob/master/src/seeded_state.rs), [`src/random_state.rs`](https://github.com/rust-lang/rustc-hash/blob/master/src/random_state.rs).
- **Version, MSRV, Edition:** `rustc-hash 2.1.5` (released `2026-12-15`, ~418 SLoC), `edition = "2021"`, MSRV `rust-version = "1.77"`. Compiles cleanly under `edition = "2024"`.
- **License:** `Apache-2.0 OR MIT`. Fully compatible with `Apache-2.0`.
- **Dependency footprint:** **Zero transitive dependencies** with default features (`default = ["std"]`; also supports `#![no_std]` with `default-features = false`). Optional `rand` feature (off by default) adds `rand = "0.9"` for `FxRandomState` / `FxHashMapRand`.
- **`unsafe` posture:** **Zero `unsafe` code** across the entire repository (`0` occurrences in `src/lib.rs`, `src/seeded_state.rs`, `src/random_state.rs`), though it does not declare `#![forbid(unsafe_code)]`.
- **v2 `FxHasher` algorithm & determinism analysis (`src/lib.rs:58-285`):**
  - **Algorithm (rewritten in v2 by Orson Peters):**
    - Integer writes (`write_u8`/`u16`/`u32`/`u64`/`u128`/`usize`) use a multiplicative congruential generator (MCG) polynomial step: `self.hash = self.hash.wrapping_add(i).wrapping_mul(K)` with Steele–Vigna multipliers:
      - 64-bit (`target_pointer_width = "64"`): `K = 0xf1357aea2e62a9c5`, finished with `self.hash.rotate_left(26)` (moves high-entropy top bits into low bucket-index bits while keeping entropy in the top 7 `hashbrown` control-byte bits).
      - 32-bit (`target_pointer_width = "32"`): `K = 0x93d765dd`, finished with `(self.hash.rotate_left(15) ^ self.hash) as u64`.
    - Byte slices (`write(&[u8])`) use a wyhash-inspired `hash_bytes` mixer with fixed pi-digit constants (`SEED1`, `SEED2`, `PREVENT_TRIVIAL_ZERO_COLLAPSE`) and `multiply_mix`, switching between 64×64→128 widening multiply and a 32-bit decomposition based on `FAST_WIDE_MUL` (true on `x86_64`, `aarch64`, most 64-bit targets except `sparc64`/`wasm64`, and wasm with `wide-arithmetic`).
  - **Fixed seed vs. random seed:**
    - Default `FxHashMap<K, V> = HashMap<K, V, FxBuildHasher>` and `FxHashSet<V> = HashSet<V, FxBuildHasher>` use `FxHasher::default()`, which always starts at `hash = 0` (**fixed seed, no OS RNG, no per-process randomization**).
    - `FxSeededState::with_seed(seed)` allows a fixed caller-chosen seed; `FxRandomState` (behind opt-in `rand` feature) mirrors `std::collections::hash_map::RandomState` with a thread-local random seed.
    - **Security boundary:** Explicitly **non-cryptographic / non-HashDoS-resistant** — appropriate for trusted internal IDs (`NetId`, `LayerId`, `PadId`, `(NetId, LayerId)` in `pcb-drc` and `pcb-pour`), NOT for untrusted external string keys if DoS resistance is needed.
  - **Cross-platform & iteration-order determinism:**
    - **Within a fixed target architecture and toolchain:** Identical insertion/deletion sequences produce bit-identical hash values and `HashMap` bucket layouts across runs (eliminating SipHash's per-process random seed).
    - **Across architectures / toolchain upgrades:** **NOT guaranteed identical** because:
      1. 32-bit vs. 64-bit targets produce completely different hashes (verified directly in `src/lib.rs`'s `tests::unsigned` / `tests::signed` / `tests::bytes`, e.g., `hash(1_u32)` is `557427766` on 32-bit vs. `12157901119326311915` on 64-bit; `write_u64` feeds two `usize` words on 32-bit vs. one on 64-bit; `hash_bytes` branches on `FAST_WIDE_MUL`).
      2. `FxHashMap` is a type alias over `std::collections::HashMap`, whose internal `hashbrown` probing/resizing order is not a Rust stability guarantee across `rustc` releases.
    - **Implication for `pcb-router-rs`:** Great for speeding up internal integer-keyed lookups in `pcb-drc`, `pcb-pour`, and `pcb-router-*` (keeping `pcb-core` zero-dep per Map #132), and removes same-machine run-to-run iteration jitter, **but any externally observable output (routing decisions, DRC violation order, SVG/JSON output) must still sort or use `BTreeMap`/indexed `Vec` rather than depend on `FxHashMap` iteration order.**
- **Maintenance health:** Maintained officially under `rust-lang/rustc-hash` (actively used inside `rustc`), recent maintenance releases (`v2.1.2` Mar 2026, `v2.1.3` Jul 2026, `v2.1.4` Dec 4 2026, `v2.1.5` Dec 15 2026), zero RustSec advisories.

---

### 3.4 `rayon` (`1.12.0`)

- **Primary sources:** [rayon-rs/rayon `Cargo.toml`](https://github.com/rayon-rs/rayon/blob/master/Cargo.toml), [`rayon-core/Cargo.toml`](https://github.com/rayon-rs/rayon/blob/master/rayon-core/Cargo.toml), [`src/lib.rs`](https://github.com/rayon-rs/rayon/blob/master/src/lib.rs), [`src/iter/mod.rs`](https://github.com/rayon-rs/rayon/blob/master/src/iter/mod.rs), [`src/iter/collect/mod.rs`](https://github.com/rayon-rs/rayon/blob/master/src/iter/collect/mod.rs), [`rayon-core/src/lib.rs`](https://github.com/rayon-rs/rayon/blob/master/rayon-core/src/lib.rs).
- **Version, MSRV, Edition:** `rayon 1.12.0` + `rayon-core 1.13.0` (tag `v1.12.0`, `2026-04-14`), workspace `edition = "2024"`, MSRV `rust-version = "1.85"`.
- **License:** `MIT OR Apache-2.0` across `rayon`, `rayon-core`, `either`, `crossbeam-deque`, `crossbeam-epoch`, and `crossbeam-utils`. Fully compatible with `Apache-2.0`.
- **Dependency footprint:** **6 crates total** (`rayon`, `rayon-core`, `either`, `crossbeam-deque`, `crossbeam-epoch`, `crossbeam-utils`), zero proc-macros, no OS-specific FFI dependencies on desktop targets (`rayon-core` uses `std::thread` + `std::sync`). Note `rayon-core` sets `links = "rayon-core"` in `Cargo.toml` so Cargo enforces at most one major version of `rayon-core` in a dependency graph (preventing duplicate global thread pools).
- **`unsafe` posture:** Inherent, heavily audited `unsafe` across 25 files in `rayon` + `rayon-core` (`SendPtr`, `CollectConsumer` disjoint slice writes, work-stealing `Job` lifecycles, `Latch`), plus `crossbeam-*` lock-free epoch/deque internals. Workspace sets `unsafe_op_in_unsafe_fn = "deny"`. Public API guarantees data-race freedom via Rust's `Send`/`Sync` bounds.
- **Technical facts for `pcb-harness` & `pcb-bench`:**
  - **`Router: Send + Sync` already ready:** `crates/pcb-core/src/router.rs:40` already bounds `pub trait Router: Send + Sync`, so `run_suite` (`crates/pcb-harness/src/lib.rs:239`) and `run_kicad_suite` (`crates/pcb-harness/src/fixtures.rs:624`) can execute scenarios/fixtures concurrently with `&R` without trait changes.
  - **Order preservation (`par_iter`):** For slices (`&[Scenario]`, `&[KicadFixture]`), `par_iter()` implements `IndexedParallelIterator`. Calling `.map(...).collect::<Vec<_>>()` uses `CollectConsumer` (`src/iter/collect/mod.rs:14-21`), which pre-allocates the output `Vec` of exact length and writes each element into its exact original index slot — **output order is strictly deterministic and identical to sequential `.iter().map(...).collect()`**. (Caveat: side effects inside the closure, such as stderr logging or writing SVGs, occur in arbitrary thread completion order; file writes to distinct per-fixture paths are safe, while shared stdout/stderr interleaves unless buffered in the returned outcome.)
  - **Thread-pool configuration (`rayon-core/src/lib.rs:159-168, 525-546`):**
    - Global pool defaults to `std::thread::available_parallelism()` unless overridden by `RAYON_NUM_THREADS` env var or `rayon::ThreadPoolBuilder::new().num_threads(n).build_global()`.
    - **Scoped pool (preferred for library code like `pcb-harness`):** `ThreadPoolBuilder::new().num_threads(n).build()` creates an isolated `ThreadPool`, and `pool.install(|| fixtures.par_iter()...)` runs work inside it without mutating process-global state (critical under `cargo test`, where multiple integration tests share a process, or in `pcb-bench` when `--jobs 1` is requested). Even simpler: when `jobs == 1`, taking the direct sequential `.iter()` path avoids thread-pool spawn overhead entirely.
  - **CPU-contention & `max_elapsed_ms` timing contract (critical design risk):**
    - `pcb-harness/src/fixtures.rs:533-561` measures per-fixture wall-clock `elapsed_ms` (and `drc_elapsed_ms`, `reference_drc_elapsed_ms`) and fails a fixture if `output.stats.elapsed_ms > max_elapsed_ms`.
    - Under `par_iter`, multiple heavy boards (e.g., `combined_unit`, `drum_sequencer`) compete simultaneously for shared LLC/memory bandwidth, allocator arenas, turbo-boost thermal headroom, and OS scheduler quanta (especially on 2–4 vCPU GitHub Actions runners). Wall-clock `elapsed_ms` per fixture can increase substantially compared to serial execution even while total suite wall time drops, risking spurious `max_elapsed_ms` failures and noisy dashboard timing comparisons in `pcb-bench`.
    - Furthermore, `i_overlay` has an optional `allow_multithreading` (`rayon`) feature: if both outer fixture loops and inner pour stages ever used the same global Rayon pool, work-stealing handles nested parallelism without deadlock, but further blurs per-fixture wall-clock attribution.
    - **Design takeaway for #137:** Parallel execution is a clear win for throughput (fast `cargo test` / SVG generation), provided serial execution remains explicitly selectable (e.g., `jobs = 1` / `HarnessConfig` flag) for deterministic wall-clock benchmarking and strict `max_elapsed_ms` enforcement.
- **Maintenance health:** Standard Rust data-parallelism crate (13.6k+ stars, maintained by Josh Stone / `cuviper` and Niko Matsakis), mature slow-changing API (`v1.12.0` Apr 2026, active commits through Oct 2026), zero active RustSec advisories (historical `crossbeam-deque` `RUSTSEC-2021-0093` and `crossbeam-utils` `RUSTSEC-2022-0041` patched in `0.8.1` and `0.8.7` respectively).

---

### 3.5 `tempfile` (`3.27.0`, dev-dependency)

- **Primary sources:** [Stebalien/tempfile `Cargo.toml`](https://github.com/Stebalien/tempfile/blob/master/Cargo.toml), [`src/lib.rs`](https://github.com/Stebalien/tempfile/blob/master/src/lib.rs), [`src/dir/mod.rs`](https://github.com/Stebalien/tempfile/blob/master/src/dir/mod.rs), [`src/file/imp/windows.rs`](https://github.com/Stebalien/tempfile/blob/master/src/file/imp/windows.rs), [bytecodealliance/rustix `Cargo.toml`](https://github.com/bytecodealliance/rustix/blob/main/Cargo.toml), [rust-random/getrandom `Cargo.toml`](https://github.com/rust-random/getrandom/blob/master/Cargo.toml).
- **Version, MSRV, Edition:** `tempfile 3.27.0` (released `2026-03-11`, commits through Dec 2026), `edition = "2021"`, MSRV `rust-version = "1.63"`. Compiles cleanly under `edition = "2024"`.
- **License:** `MIT OR Apache-2.0`. Transitive licenses: `fastrand` (`Apache-2.0 OR MIT`), `once_cell` (`MIT OR Apache-2.0`), `getrandom` (`MIT OR Apache-2.0`), `cfg-if` (`MIT OR Apache-2.0`), `libc` (`MIT OR Apache-2.0`), `bitflags` (`MIT OR Apache-2.0`), `windows-sys` (`MIT OR Apache-2.0`), `rustix` (`Apache-2.0 WITH LLVM-exception OR Apache-2.0 OR MIT`), `linux-raw-sys` (`Apache-2.0 WITH LLVM-exception OR Apache-2.0 OR MIT`). All fully `Apache-2.0`-compatible.
- **Transitive dependency footprint by platform (as `[dev-dependencies]` only — zero runtime impact on production binaries):**
  - **All platforms:** `fastrand 2.x`, `once_cell 1.x`, `getrandom` (`>=0.3, <0.5`, default feature; can be disabled via `default-features = false` if cryptographic reseeding isn't needed).
  - **Linux (x86_64/aarch64):** `rustix 1.1.x` → `bitflags 2.x`, `linux-raw-sys 0.12` (uses direct Linux syscalls without `libc` for `rustix`), plus `getrandom` → `cfg-if`, `libc`. (~8–9 total crates.)
  - **macOS:** `rustix 1.1.x` → `bitflags 2.x`, `libc`, `errno`, plus `getrandom` → `cfg-if`, `libc`.
  - **Windows:** `windows-sys` (`Win32_Storage_FileSystem`, `Win32_Foundation`) + `windows-targets`, plus `getrandom`.
- **`unsafe` posture:** On Unix/Linux, `tempfile` itself contains **zero `unsafe` code** (all OS syscalls are delegated to `rustix`). On Windows, `src/file/imp/windows.rs` contains direct Win32 FFI `unsafe` calls (`ReOpenFile`, `SetFileAttributesW`, `MoveFileExW`). Transitive crates (`rustix`, `getrandom`, `libc`, `windows-sys`) inherently contain OS-FFI `unsafe`.
- **RAII cleanup & ergonomics for `pcb-bench` / `pcb-harness` tests:**
  - Currently, `pcb-bench/src/main.rs:2032` and `pcb-harness/src/lib.rs:563,714,785,1155` construct paths with `std::env::temp_dir().join(format!("...{}", std::process::id()))` and clean up manually. Because `cargo test` runs unit tests concurrently in the **same process** (same PID), tests sharing a prefix collide, and any assertion panic skips manual `remove_dir_all`.
  - `TempDir::new()` generates 6 random characters (reseeded from `getrandom` on collision, `src/lib.rs:78-84`), preventing intra-process parallel test collisions, and implements `Drop` (`src/dir/mod.rs:498-504`) calling `let _ = remove_dir_all(self.path());` so cleanup runs automatically on both normal scope exit **and** unwinding test panics (note `pcb-router-rs` uses default `panic = "unwind"` in `dev`/`test` profiles).
  - **Documented caveats (`src/lib.rs:20-26, 86-114`):** Destructors do not run on `panic = "abort"`, `std::process::exit`, or unhandled signals (`SIGINT`/`SIGKILL`); and callers must pass `&temp_dir` (or `temp_dir.path()`) rather than moving `temp_dir` into an `impl AsRef<Path>` API to avoid early drop.
- **Maintenance health:** De facto standard Rust temp-file crate (maintained by Steven Allen / `Stebalien`), `v3.27.0` (Mar 2026) with commits through Dec 2026. Zero RustSec advisories on `tempfile` itself. Note transitive `rustix` had `RUSTSEC-2026-0486` (`1.0.0 <= v < 1.1.6`, uninitialized memory in `rustix::fs::*xattr` zero-length buffer calls — patched in `1.1.6`, latest `1.1.7`, and `tempfile` does not call xattr APIs; Cargo will resolve `>= 1.1.7` on fresh lock).

---

### 3.6 `anyhow` (`1.0.105`)

- **Primary sources:** [dtolnay/anyhow `Cargo.toml`](https://github.com/dtolnay/anyhow/blob/master/Cargo.toml), [`src/lib.rs`](https://github.com/dtolnay/anyhow/blob/master/src/lib.rs), [`src/context.rs`](https://github.com/dtolnay/anyhow/blob/master/src/context.rs), [`src/error.rs`](https://github.com/dtolnay/anyhow/blob/master/src/error.rs), [releases](https://github.com/dtolnay/anyhow/releases), [`RUSTSEC-2026-0190`](https://github.com/rustsec/advisory-db/blob/main/crates/anyhow/RUSTSEC-2026-0190.md).
- **Version, MSRV, Edition:** `anyhow 1.0.105` (released `2026-11-23`), `edition = "2021"`, MSRV `rust-version = "1.68"`. Compiles cleanly under `edition = "2024"`.
- **License:** `MIT OR Apache-2.0`. Fully compatible with `Apache-2.0`.
- **Dependency footprint:** **1 crate, zero runtime dependencies** (default `std` feature has no deps; the legacy `backtrace` crate dependency was completely removed in `1.0.102` on `2026-02-20`, leaving `backtrace = []` as a no-op feature because `std::backtrace::Backtrace` is in `std`). Zero proc-macros.
- **`unsafe` posture:** Uses audited internal `unsafe` in 5 `src/` files (`src/ptr.rs`, `src/error.rs`, `src/fmt.rs`, `src/context.rs`, `src/ensure.rs`) to pack `anyhow::Error` into a single thin pointer (`size_of::<anyhow::Error>() == size_of::<usize>()`) with a custom vtable and backtrace capture (`#![deny(unsafe_op_in_unsafe_fn)]`).
  - **RustSec history:** `RUSTSEC-2026-0190` (`2026-06-25`) reported a Stacked Borrows UB violation in `Error::downcast_mut()` when called after `Error::context()` on versions `< 1.0.103`. Patched promptly on the same day in `1.0.103` (commit `6e8c000`); latest `1.0.105` is unaffected.
- **Technical fit for `pcb-bench`:**
  - `Context` trait (`src/lib.rs:616-628`, `src/context.rs:43-102`) works on **both** `Result<T, E>` (for any `E: std::error::Error + Send + Sync + 'static`) **and** `Option<T>`, providing eager `.context("...")` and lazy `.with_context(|| format!("..."))`.
  - **`std::error::Error` interop:** Implements `From<E> for anyhow::Error` for all `E: std::error::Error + Send + Sync + 'static` (`src/error.rs:674-683`) — meaning `std::io::Error`, `serde_json::Error`, `KicadError`, `PourError`, `RouteError`, and `clap::Error` all propagate cleanly with `?` while preserving full `Error::source()` chains (`{:#}` / `{:?}` prints `"Caused by: ..."`). `anyhow::Error` derefs to `dyn std::error::Error + Send + Sync + 'static` (`src/error.rs:686-698`) rather than implementing `std::error::Error` directly (deliberately avoiding coherence overlap with `From<E>`), which is why `anyhow` belongs strictly in application binaries (`pcb-bench`) and **not** in library crate public APIs.
  - In `crates/pcb-bench/src/main.rs`, internal fallible helpers (`load_pour_config`, `write_file`, etc.) currently return `Result<T, String>` with manual `.map_err(|e| format!("...: {e}"))` boilerplate. Adopting `anyhow` in `pcb-bench` costs 1 zero-dep crate and composes directly with `thiserror`-derived `source()` chains from `pcb-io` and `pcb-pour` (though plain `Result<T, String>` or `Box<dyn Error>` also works if the team prefers keeping `pcb-bench` minimal).
- **Maintenance health:** Maintained by David Tolnay (`dtolnay`), 6.8k+ stars, fast security turnaround (`RUSTSEC-2026-0190` fixed same day in `1.0.103`), latest `1.0.105` (Nov 2026).

---

### 3.7 `jiff` (`1.1.1`) vs. `time` (`0.3.55`) vs. Existing Pure-Rust Formatter

#### `jiff` (`1.1.1`)
- **Primary sources:** [BurntSushi/jiff `Cargo.toml`](https://github.com/BurntSushi/jiff/blob/master/Cargo.toml), [`crates/jiff/Cargo.toml`](https://github.com/BurntSushi/jiff/blob/master/crates/jiff/Cargo.toml), [`crates/jiff-core/Cargo.toml`](https://github.com/BurntSushi/jiff/blob/master/crates/jiff-core/Cargo.toml), [`COPYING`](https://github.com/BurntSushi/jiff/blob/master/COPYING), [`CHANGELOG.md`](https://github.com/BurntSushi/jiff/blob/master/CHANGELOG.md).
- **Version, MSRV, Edition:** `jiff 1.1.1` (released `2026-12-09`; reached `1.0.0` in 2026), workspace `edition = "2024"`, MSRV `rust-version = "1.85"`.
- **License nuance:** Dual-licensed **`Unlicense OR MIT`** across `jiff`, `jiff-core`, `jiff-tzdb`, `jiff-tzdb-platform`, and `jiff-static` (embedded IANA tzdb data in `jiff-tzdb` is public domain). Unlike the rest of the Rust ecosystem, `jiff` does **not** offer an `Apache-2.0` license option (so there is no explicit Apache-2.0 patent grant), though `MIT` is permissive and fully compatible with `pcb-router-rs`'s `Apache-2.0` license.
- **Dependency footprint:**
  - Default features (`["std", "tz-system", "tz-fat", "tzdb-bundle-platform", "tzdb-zoneinfo", "tzdb-concatenated", "perf-inline"]`):
    - **Linux / macOS:** 2 crates (`jiff`, `jiff-core`) — reads `/usr/share/zoneinfo` and `/etc/localtime` at runtime.
    - **Windows:** 5 crates (`jiff`, `jiff-core`, `jiff-tzdb-platform`, `jiff-tzdb`, `windows-link`) — embeds the entire IANA Time Zone Database (~hundreds of KB of TZif data) into the binary.
  - Minimal UTC-only configuration (`default-features = false, features = ["std"]`): **2 crates** (`jiff`, `jiff-core`) on all OSes, no embedded tzdb, no `windows-link`, no proc-macros (`jiff-static` is opt-in only).
  - Still a large crate in compile-time/SLoC terms (~Temporal-inspired full calendar, spans, zoned datetimes, TZif/POSIX parsers, RFC 9557/3339/2822/strptime printers & parsers).
- **`unsafe` posture:** Audited `unsafe` in ~8 library source files (`crates/jiff/src/tz/timezone.rs` tagged-pointer `TimeZone` repr, `crates/jiff/src/fmt/{mod,buffer}.rs` `MaybeUninit`/`Vec::set_len`/`String::as_mut_vec` formatting buffer, and platform TZ FFI in `tz/system/{windows,android,wasm_emscripten}`).
- **Maintenance health:** Maintained by Andrew Gallant (`BurntSushi`), very active (`1.1.0` Dec 1 2026, `1.1.1` Dec 8 2026), zero RustSec advisories.

#### `time` (`0.3.55`)
- **Primary sources:** [time-rs/time `Cargo.toml`](https://github.com/time-rs/time/blob/master/Cargo.toml), [`time/Cargo.toml`](https://github.com/time-rs/time/blob/master/time/Cargo.toml), [`time-core/Cargo.toml`](https://github.com/time-rs/time/blob/master/time-core/Cargo.toml), [`time/src/format_description/well_known/rfc3339.rs`](https://github.com/time-rs/time/blob/master/time/src/format_description/well_known/rfc3339.rs), [`RUSTSEC-2020-0071`](https://github.com/rustsec/advisory-db/blob/main/crates/time/RUSTSEC-2020-0071.md), [`RUSTSEC-2026-0009`](https://github.com/rustsec/advisory-db/blob/main/crates/time/RUSTSEC-2026-0009.md).
- **Version, MSRV, Edition:** `time 0.3.55` (released `2026-08-01`), `edition = "2024"`, MSRV `rust-version = "1.88.0"` (highest MSRV of all surveyed crates, still well below `rustc 1.100.0`). Still pre-1.0 (`0.3.x`).
- **License:** `MIT OR Apache-2.0` across `time`, `time-core`, `deranged`, `num-conv`, and `powerfmt`.
- **Dependency footprint:**
  - Formatting an RFC 3339 UTC timestamp (`OffsetDateTime::now_utc().format(&Rfc3339)`) requires `features = ["formatting"]` (on top of default `std`).
  - Always pulls **4 direct dependencies** (`time-core`, `deranged`, `num-conv`, `powerfmt` — note `time/Cargo.toml` explicitly comments `powerfmt` is "no longer used for anything, but needed for back-compatibility"). Optional `local-offset` adds `libc` + `num_threads`; optional `macros` adds `time-macros`.
- **`unsafe` posture:** Audited `unsafe` across ~40 source files (mostly `deranged::RangedU*::new_unchecked` inside formatting/parsing fast paths, plus `libc::localtime_r` behind `local-offset`), with workspace-wide `unsafe_op_in_unsafe_fn = "deny"` and `clippy::undocumented_unsafe_blocks = "deny"`.
- **RustSec history & maintenance health:** Maintained by Jacob Pratt (`jhpratt`), steady `0.3.x` releases (`v0.3.53`–`v0.3.55` Jul–Aug 2026). Two historical advisories, both patched:
  - `RUSTSEC-2020-0071` (`< 0.2.23`): Unix multithreaded env-var segfault in local offset lookup.
  - `RUSTSEC-2026-0009` (`0.3.6 <= v < 0.3.47`, `CVE-2026-25727`): stack exhaustion DoS when parsing malicious RFC 2822 input; patched in `0.3.47` (`2026-02-05`).

#### Comparison Against `pcb-bench`'s Existing Implementation
In `crates/pcb-bench/src/main.rs:239-267`, `pcb-router-rs`'s **entire** date/time requirement is formatting `SystemTime::now()` into a UTC RFC 3339 / ISO-8601 timestamp (`YYYY-MM-DDTHH:MM:SSZ`) for `metrics.json` and the dashboard header:
- **Existing code:** 21 lines (`format_unix_timestamp`, Howard Hinnant's exact integer civil-from-days algorithm) + 7 lines (`format_utc_timestamp`), **0 dependencies**, **0 `unsafe`**, already covered by `format_unix_timestamp_handles_epoch_leaps_and_centuries` (`main.rs:1754`).
- **Delta of adding `jiff` or `time`:** Adds 2–5 crates (and substantial library code / compile time, plus Windows tzdb embedding under default `jiff`, or `0.3.x` pre-1.0 churn + unused `powerfmt` under `time`) to replace 28 lines of already-tested integer arithmetic that handles no time zones, no parsing, and no calendar arithmetic. If richer date/time needs ever arise later (local time zones, duration parsing, RFC 3339 parsing), `jiff` (`1.1.1`) has the cleaner 1.0+ API and Temporal semantics; until then, neither crate pays for itself.

---

## 4. Summary of Technical Trade-Offs for Downstream Decision Tickets

- **For [#136](https://github.com/domesticmouse/pcb-router-rs/issues/136) (`clap`, `anyhow`, `jiff`/`time` in `pcb-bench`):**
  - `clap 4.6.10` shares `syn 3.0.10`/`quote`/`proc-macro2` already in `Cargo.lock` (only adds `syn/full` + `heck 0.5.0`); `default-features = false, features = ["std", "help", "usage", "error-context", "derive", "env"]` keeps the delta to 6 crates and avoids `anstream` + `strsim`, while requiring care around `Arg::env`'s eager `std::env::var_os` reads and empty-string handling in CI tests.
  - `anyhow 1.0.105` adds 1 zero-dep crate (`RUSTSEC-2026-0190` patched in `1.0.103+`) and integrates directly with `thiserror` error chains in `pcb-bench`.
  - `jiff 1.1.1` and `time 0.3.55` are both disproportionate to `pcb-bench`'s 28-line tested UTC RFC 3339 formatter.
- **For [#137](https://github.com/domesticmouse/pcb-router-rs/issues/137) (`rayon` in `pcb-harness`/`pcb-bench` and `tempfile` dev-dep):**
  - `rayon 1.12.0` (6 crates, `MIT OR Apache-2.0`, edition `2024`) preserves slice output order deterministically via `IndexedParallelIterator::collect`, works directly with `Router: Send + Sync`, and supports isolated pools via `ThreadPoolBuilder::new().num_threads(n).build()`, but concurrent execution introduces wall-clock contention risk against `max_elapsed_ms` budgets unless a serial mode is preserved.
  - `tempfile 3.27.0` (dev-dep only, `MIT OR Apache-2.0`, ~8–9 Linux transitive crates) directly fixes same-PID parallel test collisions and panic-cleanup leaks in `pcb-bench` and `pcb-harness` tests.
- **For [#138](https://github.com/domesticmouse/pcb-router-rs/issues/138) (`thiserror` and `rustc-hash`):**
  - `thiserror 2.0.24` adds only 2 crates (`thiserror` + `thiserror-impl`) with **zero new transitive deps** (`Cargo.lock` already has `syn 3.0.10` + `quote` + `proc-macro2`), zero `unsafe`, and automatic `Error::source()` wiring for outer crates (`pcb-io`, `pcb-pour`).
  - `rustc-hash 2.1.5` adds 1 crate, zero transitive deps, zero `unsafe`, fixed-seed `FxHashMap`/`FxHashSet` for fast integer-keyed internal maps (`pcb-drc`, `pcb-pour`, `pcb-router-*`), with the caveat that hashes differ across 32-bit vs. 64-bit targets so external output determinism must not depend on raw iteration order.
