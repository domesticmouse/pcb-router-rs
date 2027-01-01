#!/usr/bin/env python3
"""Verify manifest and cargo-deny parity across root workspace and excluded crates.

Checks:
1. `[lints.clippy]` in excluded crates matches `[workspace.lints.clippy]` in root `Cargo.toml`.
2. `[profile.test]` matches across root `Cargo.toml` and all excluded crates (`opt-level = 2`).
3. `[profile.release]` matches across all excluded crates (`opt-level = 3`, `lto = "thin"`).
4. Shared dependency version requirements (`earcutr`, `clap`, `thiserror`, `tempfile`, `serde`,
   `serde_json`) match wherever they appear across root `[workspace.dependencies]` and excluded
   crates.
5. Base `[licenses].allow` SPDX allowlist matches across all excluded crates' `deny.toml`.
"""

from __future__ import annotations

import pathlib
import sys
import tomllib

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
EXCLUDED_CRATES = ("crates/pcb-ui", "crates/pcb-tui", "crates/pcb-wasm")
SHARED_DEPS = ("earcutr", "clap", "thiserror", "tempfile", "serde", "serde_json")


def load_toml(rel_path: str) -> dict:
    path = REPO_ROOT / rel_path
    with path.open("rb") as f:
        return tomllib.load(f)


def dep_version(spec: object) -> str | None:
    if isinstance(spec, str):
        return spec
    if isinstance(spec, dict):
        version = spec.get("version")
        return version if isinstance(version, str) else None
    return None


def main() -> int:
    errors: list[str] = []

    root_manifest = load_toml("Cargo.toml")
    excluded_manifests = {
        crate: load_toml(f"{crate}/Cargo.toml") for crate in EXCLUDED_CRATES
    }

    # 1. [lints.clippy] parity
    root_clippy = root_manifest.get("workspace", {}).get("lints", {}).get("clippy")
    if not root_clippy:
        errors.append("Cargo.toml is missing [workspace.lints.clippy]")
    for crate, manifest in excluded_manifests.items():
        crate_clippy = manifest.get("lints", {}).get("clippy")
        if crate_clippy != root_clippy:
            errors.append(
                f"{crate}/Cargo.toml [lints.clippy] drifted from Cargo.toml [workspace.lints.clippy]"
            )

    # 2. [profile.test] parity
    root_profile_test = root_manifest.get("profile", {}).get("test")
    if root_profile_test != {"opt-level": 2}:
        errors.append(
            f"Cargo.toml [profile.test] expected {{'opt-level': 2}}, got {root_profile_test!r}"
        )
    for crate, manifest in excluded_manifests.items():
        crate_profile_test = manifest.get("profile", {}).get("test")
        if crate_profile_test != root_profile_test:
            errors.append(
                f"{crate}/Cargo.toml [profile.test] expected {root_profile_test!r}, got {crate_profile_test!r}"
            )

    # 3. [profile.release] parity across excluded crates
    expected_release = {"opt-level": 3, "lto": "thin"}
    for crate, manifest in excluded_manifests.items():
        crate_profile_release = manifest.get("profile", {}).get("release")
        if crate_profile_release != expected_release:
            errors.append(
                f"{crate}/Cargo.toml [profile.release] expected {expected_release!r}, got {crate_profile_release!r}"
            )

    # 4. Shared dependency versions
    ws_deps = root_manifest.get("workspace", {}).get("dependencies", {})
    for dep in SHARED_DEPS:
        seen: dict[str, str] = {}
        ws_ver = dep_version(ws_deps.get(dep))
        if ws_ver is not None:
            seen["Cargo.toml [workspace.dependencies]"] = ws_ver
        for crate, manifest in excluded_manifests.items():
            for section in ("dependencies", "dev-dependencies"):
                ver = dep_version(manifest.get(section, {}).get(dep))
                if ver is not None:
                    seen[f"{crate}/Cargo.toml [{section}]"] = ver
        versions = set(seen.values())
        if len(versions) > 1:
            details = ", ".join(f"{loc}={ver!r}" for loc, ver in sorted(seen.items()))
            errors.append(f"Shared dependency `{dep}` version mismatch: {details}")

    # 5. Base deny.toml license allowlist parity
    allowlists: dict[str, list[str]] = {}
    for crate in EXCLUDED_CRATES:
        deny = load_toml(f"{crate}/deny.toml")
        allow = deny.get("licenses", {}).get("allow")
        if not isinstance(allow, list) or not allow:
            errors.append(f"{crate}/deny.toml is missing [licenses].allow")
        else:
            allowlists[f"{crate}/deny.toml"] = allow

    if len(allowlists) == len(EXCLUDED_CRATES):
        items = list(allowlists.items())
        base_loc, base_allow = items[0]
        for loc, allow in items[1:]:
            if allow != base_allow:
                errors.append(
                    f"{loc} [licenses].allow drifted from {base_loc}"
                )

    if errors:
        for err in errors:
            print(f"ERROR: {err}", file=sys.stderr)
        return 1

    print("Manifest and deny.toml drift check passed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
