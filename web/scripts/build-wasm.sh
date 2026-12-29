#!/usr/bin/env bash
set -euo pipefail

MODE="dev"
NO_OPT="false"
PRINT_WBG_VERSION="false"

for arg in "$@"; do
  case "$arg" in
    --dev)
      MODE="dev"
      ;;
    --release)
      MODE="release"
      ;;
    --no-opt)
      NO_OPT="true"
      ;;
    --print-wbg-version)
      PRINT_WBG_VERSION="true"
      ;;
    -h|--help)
      echo "Usage: $0 [--dev | --release] [--no-opt] | --print-wbg-version"
      exit 0
      ;;
    *)
      echo "Error: unknown argument '$arg'" >&2
      echo "Usage: $0 [--dev | --release] [--no-opt] | --print-wbg-version" >&2
      exit 1
      ;;
  esac
done

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WEB_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
REPO_ROOT="$(cd "${WEB_DIR}/.." && pwd)"
MANIFEST_PATH="${REPO_ROOT}/crates/pcb-wasm/Cargo.toml"
LOCK_PATH="${REPO_ROOT}/crates/pcb-wasm/Cargo.lock"
OUT_DIR="${WEB_DIR}/src/wasm-pkg"

if [[ ! -f "$LOCK_PATH" ]]; then
  echo "Error: missing lockfile at ${LOCK_PATH}" >&2
  exit 1
fi

EXPECTED_WBG_VERSION="$(awk '
  $0 == "name = \"wasm-bindgen\"" { found = 1; next }
  found && /^version = / {
    gsub(/^version = "|"/, "", $0)
    print $0
    exit
  }
' "$LOCK_PATH")"

if [[ -z "$EXPECTED_WBG_VERSION" ]]; then
  echo "Error: could not determine wasm-bindgen version from ${LOCK_PATH}" >&2
  exit 1
fi

if [[ "$PRINT_WBG_VERSION" == "true" ]]; then
  echo "$EXPECTED_WBG_VERSION"
  exit 0
fi

if ! command -v wasm-bindgen >/dev/null 2>&1; then
  echo "Error: wasm-bindgen CLI is not installed." >&2
  echo "Install the lockfile-pinned version with:" >&2
  echo "  cargo install wasm-bindgen-cli --version ${EXPECTED_WBG_VERSION} --locked" >&2
  exit 1
fi

INSTALLED_WBG_VERSION="$(wasm-bindgen --version | awk '{print $2}')"
if [[ "$INSTALLED_WBG_VERSION" != "$EXPECTED_WBG_VERSION" ]]; then
  echo "Error: wasm-bindgen CLI version mismatch: installed ${INSTALLED_WBG_VERSION}, lockfile requires ${EXPECTED_WBG_VERSION}." >&2
  echo "Install the exact version with:" >&2
  echo "  cargo install wasm-bindgen-cli --version ${EXPECTED_WBG_VERSION} --locked --force" >&2
  exit 1
fi

if [[ "$MODE" == "release" && "$NO_OPT" == "false" ]]; then
  if ! command -v wasm-opt >/dev/null 2>&1; then
    echo "Error: wasm-opt (Binaryen) is not installed (required for --release without --no-opt)." >&2
    echo "Install Binaryen (e.g. 'brew install binaryen' on macOS or 'apt-get install binaryen' on Ubuntu)." >&2
    exit 1
  fi
fi

# Step 1: Compile pcb-wasm to wasm32-unknown-unknown
CARGO_ARGS=(build --manifest-path "$MANIFEST_PATH" --target wasm32-unknown-unknown)
if [[ "$MODE" == "release" ]]; then
  CARGO_ARGS+=(--release)
  WASM_INPUT="${REPO_ROOT}/crates/pcb-wasm/target/wasm32-unknown-unknown/release/pcb_wasm.wasm"
else
  WASM_INPUT="${REPO_ROOT}/crates/pcb-wasm/target/wasm32-unknown-unknown/debug/pcb_wasm.wasm"
fi

echo "[build-wasm] Step 1/3: cargo ${CARGO_ARGS[*]}"
cargo "${CARGO_ARGS[@]}"

# Step 2: Generate JS/TS bindings via lockfile-pinned wasm-bindgen
echo "[build-wasm] Step 2/3: wasm-bindgen --target web --out-dir ${OUT_DIR}"
rm -rf "$OUT_DIR"
mkdir -p "$OUT_DIR"
wasm-bindgen --target web --out-dir "$OUT_DIR" "$WASM_INPUT"

# Step 3: Release-only wasm-opt -O3
WASM_OUT="${OUT_DIR}/pcb_wasm_bg.wasm"
if [[ "$MODE" == "release" && "$NO_OPT" == "false" ]]; then
  echo "[build-wasm] Step 3/3: wasm-opt -O3 ${WASM_OUT}"
  wasm-opt -O3 \
    --enable-bulk-memory \
    --enable-nontrapping-float-to-int \
    --enable-sign-ext \
    --enable-mutable-globals \
    --enable-reference-types \
    -o "$WASM_OUT" \
    "$WASM_OUT"
else
  echo "[build-wasm] Step 3/3: skipped wasm-opt (mode=${MODE}, no_opt=${NO_OPT})"
fi

echo "[build-wasm] Done: ${WASM_OUT}"
