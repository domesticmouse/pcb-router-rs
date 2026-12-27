# pcb-microbench/src

## Overview
Empty library crate root required by Cargo so `pcb-microbench` can host isolated Criterion benchmark targets under `../benches/`.

## Interface
- `[lib.rs:crate]` — Empty library crate root (doc comment only; no public symbols exported).

## Invariants
- None

## Side Effects
- None

## Verification
- Run: `cargo test -p pcb-microbench`
