#!/usr/bin/env python3
"""Install verified Scene13 data into the normal RoboCasa package data directory.

This tool only copies files listed by the formal Scene13 provenance receipt.  It
never imports RoboCasa, LocoManiLab, MuJoCo, or project runtime modules.
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.metadata
import json
import os
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path, PurePosixPath
from typing import Any, Iterable

PROJECT_ROOT = Path(__file__).resolve().parents[2]
EXPECTED_ENV = PROJECT_ROOT / ".venv-mujoco"
FORMAL_ROOT = PROJECT_ROOT / "assets" / "locomanilab" / "scene13"
RECEIPT_NAME = "scene13_asset_provenance.json"
EXPECTED_ROBOCASA_VERSION = "1.0.1"
EXPECTED_DONOR = PROJECT_ROOT / "third_party" / "humanoid_benchmark"
SHA256_LENGTH = 64


class InstallError(RuntimeError):
    """Refusal to copy unverified or unsafe asset data."""


@dataclass(frozen=True)
class Asset:
    relative_path: PurePosixPath
    size_bytes: int
    sha256: str


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _safe_relative(value: object, label: str) -> PurePosixPath:
    if not isinstance(value, str) or not value:
        raise InstallError(f"{label} must be a non-empty string")
    raw_parts = value.split("/")
    if value.startswith("/") or any(part in ("", ".", "..") for part in raw_parts):
        raise InstallError(f"unsafe {label}: {value!r}")
    path = PurePosixPath(value)
    if path.is_absolute():
        raise InstallError(f"unsafe {label}: {value!r}")
    return path


def _checked_root(root: Path, label: str) -> Path:
    if root.is_symlink() or not root.is_dir():
        raise InstallError(f"{label} must be a non-symlink directory: {root}")
    return root.absolute()


def _checked_path_within(root: Path, path: Path, label: str) -> Path:
    """Require every lexical component from root to path to be a real directory."""
    root = _checked_root(root, f"{label} environment root")
    path = path.absolute()
    try:
        relative = path.relative_to(root)
    except ValueError as exc:
        raise InstallError(f"{label} is outside the active environment: {path}") from exc
    current = root
    for part in relative.parts:
        current /= part
        if current.is_symlink() or not current.is_dir():
            raise InstallError(f"{label} contains a symlink or non-directory: {current}")
    return path


def _path_under(root: Path, relative: PurePosixPath, label: str, *, require_file: bool) -> Path:
    root = _checked_root(root, f"{label} root")
    current = root
    for part in relative.parts[:-1]:
        current /= part
        if current.is_symlink():
            raise InstallError(f"{label} parent contains symlink: {current}")
        if current.exists() and not current.is_dir():
            raise InstallError(f"{label} parent is not a directory: {current}")
    result = current / relative.name
    if result.is_symlink():
        raise InstallError(f"{label} is a symlink: {result}")
    if require_file and (not result.is_file() or result.is_symlink()):
        raise InstallError(f"{label} is not a regular file: {result}")
    return result


def _read_receipt(receipt: Path) -> list[Asset]:
    if receipt.is_symlink() or not receipt.is_file():
        raise InstallError(f"receipt is not a regular file: {receipt}")
    try:
        data = json.loads(receipt.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise InstallError(f"cannot read provenance receipt: {receipt}") from exc
    if not isinstance(data, dict) or data.get("task") != "IThorKitchenOpenFridge_scene13":
        raise InstallError("receipt is not for IThorKitchenOpenFridge_scene13")
    rows = data.get("files")
    if not isinstance(rows, list) or not rows:
        raise InstallError("receipt has no asset files")
    assets: list[Asset] = []
    seen: set[PurePosixPath] = set()
    for row in rows:
        if not isinstance(row, dict):
            raise InstallError("receipt asset row is not an object")
        relative = _safe_relative(row.get("path"), "receipt asset path")
        size = row.get("size_bytes")
        digest = row.get("sha256")
        if not isinstance(size, int) or isinstance(size, bool) or size < 0:
            raise InstallError(f"invalid receipt size for {relative}")
        if not isinstance(digest, str) or len(digest) != SHA256_LENGTH or any(c not in "0123456789abcdef" for c in digest):
            raise InstallError(f"invalid receipt sha256 for {relative}")
        if relative in seen:
            raise InstallError(f"duplicate receipt asset path: {relative}")
        seen.add(relative)
        assets.append(Asset(relative, size, digest))
    return sorted(assets, key=lambda asset: str(asset.relative_path))


def _verified_source(formal_root: Path, asset: Asset) -> Path:
    source = _path_under(formal_root, asset.relative_path, "formal source", require_file=True)
    if source.stat().st_size != asset.size_bytes or _sha256(source) != asset.sha256:
        raise InstallError(f"formal source differs from receipt: {asset.relative_path}")
    return source


def _destination_state(destination_root: Path, asset: Asset) -> tuple[Path, str]:
    destination = _path_under(destination_root, asset.relative_path, "installed destination", require_file=False)
    if not destination.exists():
        return destination, "missing"
    if not destination.is_file() or destination.is_symlink():
        raise InstallError(f"installed destination is not a regular file: {destination}")
    if destination.stat().st_size == asset.size_bytes and _sha256(destination) == asset.sha256:
        return destination, "same"
    raise InstallError(f"installed destination conflicts with receipt: {destination}")


def preflight(formal_root: Path, destination_root: Path, receipt: Path | None = None) -> tuple[list[tuple[Asset, Path, Path, str]], dict[str, int]]:
    """Validate every receipt source and every destination before any write."""
    formal_root = _checked_root(formal_root, "formal root")
    destination_root = _checked_root(destination_root, "installed destination root")
    assets = _read_receipt(receipt or formal_root / RECEIPT_NAME)
    planned: list[tuple[Asset, Path, Path, str]] = []
    counts = {"missing": 0, "same": 0}
    for asset in assets:
        source = _verified_source(formal_root, asset)
        destination, state = _destination_state(destination_root, asset)
        counts[state] += 1
        planned.append((asset, source, destination, state))
    return planned, counts


def _copy_verified(formal_root: Path, asset: Asset, source: Path, destination_root: Path) -> str:
    """Copy one source with source revalidation and exclusive atomic publication."""
    source = _verified_source(formal_root, asset)
    destination, state = _destination_state(destination_root, asset)
    if state == "same":
        return "reused"
    destination.parent.mkdir(parents=True, exist_ok=True)
    # Every parent was checked during preflight, then checked again immediately before writing.
    destination, state = _destination_state(destination_root, asset)
    if state == "same":
        return "reused"
    try:
        with source.open("rb") as input_handle, tempfile.NamedTemporaryFile(
            dir=destination.parent, prefix=f".{destination.name}.", suffix=".part", delete=False
        ) as output_handle:
            temporary = Path(output_handle.name)
            digest = hashlib.sha256()
            size = 0
            while block := input_handle.read(1024 * 1024):
                output_handle.write(block)
                digest.update(block)
                size += len(block)
            output_handle.flush()
            os.fsync(output_handle.fileno())
        if size != asset.size_bytes or digest.hexdigest() != asset.sha256:
            raise InstallError(f"formal source changed during copy: {asset.relative_path}")
        try:
            os.link(temporary, destination)
        except FileExistsError:
            _destination, state = _destination_state(destination_root, asset)
            if state == "same":
                return "reused"
            raise
        return "copied"
    finally:
        if "temporary" in locals():
            temporary.unlink(missing_ok=True)


def install(formal_root: Path, destination_root: Path, receipt: Path | None = None) -> dict[str, int]:
    planned, initial = preflight(formal_root, destination_root, receipt)
    result = {"copied": 0, "reused": 0, "missing": initial["missing"], "same": initial["same"]}
    for asset, source, _destination, _state in planned:
        outcome = _copy_verified(formal_root, asset, source, destination_root)
        result[outcome] += 1
    return result


def _package_assets_root() -> Path:
    if Path(sys.prefix).resolve() != EXPECTED_ENV.resolve():
        raise InstallError(f"must run with {EXPECTED_ENV / 'bin' / 'python'}")
    try:
        distribution = importlib.metadata.distribution("robocasa")
    except importlib.metadata.PackageNotFoundError as exc:
        raise InstallError("normal RoboCasa distribution is not installed") from exc
    if distribution.version != EXPECTED_ROBOCASA_VERSION:
        raise InstallError(f"RoboCasa version must be {EXPECTED_ROBOCASA_VERSION}, got {distribution.version}")
    try:
        direct_url = json.loads(distribution.read_text("direct_url.json") or "")
        donor_url = direct_url["url"]
        editable = direct_url.get("dir_info", {}).get("editable")
    except (KeyError, TypeError, json.JSONDecodeError) as exc:
        raise InstallError("RoboCasa direct_url.json is invalid") from exc
    if editable is not False or donor_url != EXPECTED_DONOR.resolve().as_uri():
        raise InstallError("RoboCasa must be the normal noneditable fixed-donor installation")
    site_root = Path(distribution.locate_file("")).resolve()
    prefix = Path(sys.prefix).resolve()
    try:
        site_root.relative_to(prefix)
    except ValueError as exc:
        raise InstallError("RoboCasa distribution root is outside the active environment") from exc
    package_root = _checked_path_within(prefix, site_root / "robocasa", "RoboCasa package root")
    assets_root = _checked_path_within(prefix, package_root / "models" / "assets", "installed destination root")
    return _checked_root(assets_root, "installed destination root")


def main(argv: Iterable[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check-only", action="store_true", help="validate receipt, sources, and installed collisions without writing")
    parser.add_argument("--formal-root", type=Path, default=FORMAL_ROOT, help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    try:
        destination_root = _package_assets_root()
        planned, counts = preflight(args.formal_root, destination_root)
        result: dict[str, Any] = {
            "status": "checked" if args.check_only else "installed",
            "files": len(planned),
            "formal_root": str(args.formal_root.absolute()),
            "destination_root": str(destination_root),
            **counts,
        }
        if not args.check_only:
            copied = reused = 0
            for asset, source, _destination, _state in planned:
                outcome = _copy_verified(args.formal_root, asset, source, destination_root)
                if outcome == "copied":
                    copied += 1
                else:
                    reused += 1
            result.update({"copied": copied, "reused": reused})
        print(json.dumps(result, sort_keys=True))
        return 0
    except (InstallError, OSError, ValueError) as exc:
        print(json.dumps({"status": "refused", "error": str(exc)}, sort_keys=True), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
