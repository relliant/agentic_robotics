#!/usr/bin/env python3
"""Prepare only IThorKitchenOpenFridge_scene13 assets from pinned upstream manifests.

This project-owned utility never imports LocoManiLab or its scripts. It reproduces
only their manifest and MolmoSpaces package protocol. ``inspect`` authenticates the
pinned asset manifests; ``plan`` also reads package indices and reports the actual
compressed transfer total without package payload requests; ``prepare`` executes the
approved plan. All downloaded Hub metadata uses the explicit project cache root.
"""
from __future__ import annotations

import argparse
import gzip
import hashlib
import io
import json
import os
import re
import subprocess
import sys
import tarfile
import tempfile
import time
import urllib.error
import urllib.request
from collections import defaultdict
from pathlib import Path, PurePosixPath
from typing import Any

PROJECT_ROOT = Path(__file__).resolve().parents[1]
TASK = "IThorKitchenOpenFridge_scene13"
HF_REPO = "GammaRobotics/LocoManiLab"
HF_REVISION = "c046046d93583255fdd4643cb094f76434e4ae2f"
MANIFEST_FILES = {
    "manifest.tsv.gz": "9f6f22441e1831df04452201bfcfe0f1c2f1a5c9130bc924584b84e8f72a153e",
    "tasks.json.gz": "c32c2e53fbd2997d017880230eacff655e3d91444da6c8a1d75bb99096724f52",
}
MOLMO_REPO = "allenai/molmospaces"
MOLMO_REVISION = "5f802a46816ffc3520e59b5ef49fa8dafee8eeca"
HUMANOID_BENCHMARK_REVISION = "2f96b798aa85e32444db582f4ca9bfdefe79c7f3"
MOLMO_BASE = f"https://huggingface.co/datasets/{MOLMO_REPO}/resolve/{MOLMO_REVISION}"
USER_AGENT = "atlas-locomanilab-scene13-assets/1"
SHA256 = re.compile(r"^[0-9a-f]{64}$")


class PreparationError(RuntimeError):
    """A deterministic preparation failure suitable for a not-ready report."""


def _safe(value: str, label: str) -> PurePosixPath:
    path = PurePosixPath(value)
    if not value or path.is_absolute() or "." in path.parts or ".." in path.parts:
        raise PreparationError(f"unsafe {label}: {value!r}")
    return path


def _hash(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _manifest_paths(manifest_dir: Path | None, cache_root: Path | None) -> dict[str, Path]:
    if manifest_dir is not None:
        paths = {name: manifest_dir / name for name in MANIFEST_FILES}
    else:
        if cache_root is None:
            raise PreparationError("supply --manifest-dir, or --cache-root to obtain pinned Hub manifests")
        try:
            import huggingface_hub
        except ImportError as exc:
            raise PreparationError("manifest retrieval requires project-installed huggingface_hub") from exc
        target = cache_root.resolve() / "locomanilab-scene13-manifests" / HF_REVISION
        target.mkdir(parents=True, exist_ok=True)
        paths = {}
        for name, expected in MANIFEST_FILES.items():
            destination = target / name
            if not destination.is_file() or _hash(destination) != expected:
                downloaded = Path(
                    huggingface_hub.hf_hub_download(
                        HF_REPO,
                        f"asset/{name}",
                        repo_type="dataset",
                        revision=HF_REVISION,
                        cache_dir=str(cache_root),
                    )
                )
                if _hash(downloaded) != expected:
                    raise PreparationError(f"pinned Hub manifest sha256 mismatch: {name}")
                with tempfile.NamedTemporaryFile(dir=target, delete=False) as out:
                    out.write(downloaded.read_bytes())
                    temporary = Path(out.name)
                os.replace(temporary, destination)
            paths[name] = destination
    for name, expected in MANIFEST_FILES.items():
        if not paths[name].is_file() or _hash(paths[name]) != expected:
            raise PreparationError(f"manifest file absent or hash mismatch: {name}")
    return paths


def _load_pinned_selection(manifest_dir: Path | None, cache_root: Path | None) -> dict[str, dict[str, Any]]:
    paths = _manifest_paths(manifest_dir, cache_root)
    rows: dict[str, tuple[str, int, str]] = {}
    with gzip.open(paths["manifest.tsv.gz"], "rt", encoding="utf-8") as handle:
        for line in handle:
            if line.startswith("#") or not line.strip():
                continue
            path, sha, size, source = line.rstrip("\n").split("\t")
            _safe(path, "manifest path")
            if not SHA256.fullmatch(sha) or int(size) < 0:
                raise PreparationError(f"invalid manifest row: {path}")
            rows[path] = (sha, int(size), source)
    with gzip.open(paths["tasks.json.gz"], "rt", encoding="utf-8") as handle:
        tasks = json.load(handle)
    if not isinstance(tasks, dict) or not isinstance(tasks.get(TASK), list):
        raise PreparationError(f"pinned task map lacks {TASK}")
    selected: dict[str, dict[str, Any]] = {}
    for path in sorted(set(tasks[TASK])):
        if path not in rows:
            raise PreparationError(f"task selection references absent manifest row: {path}")
        sha, size, source = rows[path]
        selected[path] = {"sha256": sha, "size_bytes": size, "source": source}
    if not selected:
        raise PreparationError("selected task has no assets")
    return selected


def _parts(source: str) -> tuple[str, ...]:
    kind, _, rest = source.partition(":")
    if kind == "git" and not rest:
        return (kind,)
    if kind == "molmospaces":
        try:
            source_name, package, member = rest.split(":", 2)
        except ValueError as exc:
            raise PreparationError(f"unsupported MolmoSpaces source syntax: {source}") from exc
        _safe(package, "MolmoSpaces package")
        _safe(member, "MolmoSpaces member")
        return kind, source_name, package, member
    raise PreparationError(f"unsupported source type for {source!r}; scene13 requires git or molmospaces")


def _summary(selection: dict[str, dict[str, Any]], status: str) -> dict[str, Any]:
    groups: dict[str, list[dict[str, Any]]] = defaultdict(list)
    packages: dict[tuple[str, str], int] = defaultdict(int)
    for row in selection.values():
        parts = _parts(row["source"])
        groups[parts[0]].append(row)
        if parts[0] == "molmospaces":
            packages[(parts[1], parts[2])] += 1
    sources = {
        kind: {"files": len(rows), "size_bytes": sum(row["size_bytes"] for row in rows)}
        for kind, rows in sorted(groups.items())
    }
    return {
        "status": status,
        "task": TASK,
        "hub": {"repo": HF_REPO, "revision": HF_REVISION, "manifest_sha256": MANIFEST_FILES},
        "molmospaces": {"repo": MOLMO_REPO, "revision": MOLMO_REVISION},
        "humanoid_benchmark": {"revision": HUMANOID_BENCHMARK_REVISION},
        "files": len(selection),
        "size_bytes": sum(row["size_bytes"] for row in selection.values()),
        "sources": sources,
        "molmospaces_packages": [
            {"source": source, "package": package, "files": count}
            for (source, package), count in sorted(packages.items())
        ],
        "license_notices": {
            HF_REPO: "license terms not inferred",
            MOLMO_REPO: "license terms not inferred",
            "humanoid_benchmark": "license terms not inferred",
        },
    }


def _target(root: Path, rel: str) -> Path:
    root = root.absolute()
    relative = _safe(rel, "target path")
    current = root
    if current.is_symlink():
        raise PreparationError("output root cannot be a symlink")
    for part in relative.parts[:-1]:
        current /= part
        if current.exists() and current.is_symlink():
            raise PreparationError(f"target parent contains symlink: {current}")
    return root.joinpath(*relative.parts)


def _present(root: Path, rel: str, row: dict[str, Any]) -> bool:
    target = _target(root, rel)
    if not target.exists():
        return False
    if not target.is_file() or target.is_symlink():
        raise PreparationError(f"output conflict is not a regular file: {target}")
    if target.stat().st_size == row["size_bytes"] and _hash(target) == row["sha256"]:
        return True
    raise PreparationError(f"output conflict differs from pinned asset: {target}")


def _write(root: Path, rel: str, data: bytes, row: dict[str, Any]) -> None:
    target = _target(root, rel)
    if _present(root, rel, row):
        return
    if len(data) != row["size_bytes"] or hashlib.sha256(data).hexdigest() != row["sha256"]:
        raise PreparationError(f"payload size or sha256 mismatch for {rel}")
    target.parent.mkdir(parents=True, exist_ok=True)
    if target.parent.is_symlink():
        raise PreparationError(f"target parent contains symlink: {target.parent}")
    with tempfile.NamedTemporaryFile(dir=target.parent, prefix=f".{target.name}.", suffix=".part", delete=False) as out:
        out.write(data)
        out.flush()
        os.fsync(out.fileno())
        temporary = Path(out.name)
    try:
        os.replace(temporary, target)
    finally:
        temporary.unlink(missing_ok=True)


def _git_head(root: Path) -> str:
    try:
        return subprocess.check_output(
            ["git", "-C", str(root), "rev-parse", "HEAD"], text=True, stderr=subprocess.DEVNULL
        ).strip()
    except (OSError, subprocess.CalledProcessError) as exc:
        raise PreparationError("cannot read humanoid_benchmark git revision") from exc


def _check_git(root: Path, selection: dict[str, dict[str, Any]], output: Path) -> list[tuple[str, dict[str, Any], Path]]:
    if _git_head(root) != HUMANOID_BENCHMARK_REVISION:
        raise PreparationError(f"humanoid_benchmark revision must be {HUMANOID_BENCHMARK_REVISION}")
    todo: list[tuple[str, dict[str, Any], Path]] = []
    for rel, row in selection.items():
        if _parts(row["source"])[0] != "git" or _present(output, rel, row):
            continue
        donor = root / "robocasa/models/assets" / _safe(rel, "git source path")
        if not donor.is_file() or donor.is_symlink():
            raise PreparationError(f"verified git donor missing or not regular: {donor}")
        if donor.stat().st_size != row["size_bytes"] or _hash(donor) != row["sha256"]:
            raise PreparationError(f"git donor differs from pinned manifest: {rel}")
        todo.append((rel, row, donor))
    return todo


def _indices(sources: set[str], cache_root: Path) -> dict[str, dict[str, dict[str, Any]]]:
    try:
        import huggingface_hub
        import pyarrow.parquet as pq
    except ImportError as exc:
        raise PreparationError("plan requires project-installed huggingface_hub and pyarrow") from exc
    api = huggingface_hub.HfApi()
    result: dict[str, dict[str, dict[str, Any]]] = {}
    for source in sorted(sources):
        # This folder and key protocol exactly follows LocoManiLab scripts/hf/upstream.py.
        folder = source.replace("/", "__")
        rows: dict[str, dict[str, Any]] = {}
        for item in api.list_repo_tree(MOLMO_REPO, repo_type="dataset", path_in_repo=folder, revision=MOLMO_REVISION):
            if item.path.endswith(".parquet") and "pkgs" in item.path.rsplit("/", 1)[-1]:
                local = huggingface_hub.hf_hub_download(
                    MOLMO_REPO,
                    item.path,
                    repo_type="dataset",
                    revision=MOLMO_REVISION,
                    cache_dir=str(cache_root),
                )
                rows.update({str(row["path"]): dict(row) for row in pq.read_table(local).to_pylist()})
        if not rows:
            raise PreparationError(f"no MolmoSpaces package index rows found for {source}")
        result[source] = rows
    return result


def _range(url: str, start: int, end: int, retries: int = 3, timeout: int = 60) -> bytes:
    expected = end - start + 1
    if start < 0 or expected <= 0:
        raise PreparationError("invalid HTTP byte interval")
    request = urllib.request.Request(url, headers={"User-Agent": USER_AGENT, "Range": f"bytes={start}-{end}"})
    last = "transport failure"
    for attempt in range(retries):
        try:
            with urllib.request.urlopen(request, timeout=timeout) as response:
                status = response.getcode()
                content_range = response.headers.get("Content-Range")
                required = f"bytes {start}-{end}/"
                if status != 206 or not content_range or not content_range.startswith(required):
                    raise PreparationError(f"range response invalid for interval {start}-{end}")
                data = response.read(expected + 1)
                if len(data) != expected or response.read(1):
                    raise PreparationError(f"range response length invalid for interval {start}-{end}")
                return data
        except PreparationError:
            raise
        except urllib.error.HTTPError as exc:
            if exc.code in (401, 403):
                raise PreparationError(f"range request authorization failed: HTTP {exc.code}") from exc
            last = f"HTTP {exc.code}"
        except (urllib.error.URLError, TimeoutError, OSError):
            last = "transport failure"
        if attempt + 1 < retries:
            time.sleep(2**attempt)
    raise PreparationError(f"range request failed for interval {start}-{end}: {last}")


def _members(compressed: bytes, wanted: set[str]) -> dict[str, bytes]:
    try:
        import zstandard
    except ImportError as exc:
        raise PreparationError("prepare requires project-installed zstandard") from exc
    found: dict[str, bytes] = {}
    with zstandard.ZstdDecompressor().stream_reader(io.BytesIO(compressed)) as reader:
        with tarfile.open(fileobj=reader, mode="r|") as archive:
            for member in archive:
                _safe(member.name, "archive member path")
                if member.issym() or member.islnk():
                    raise PreparationError(f"archive contains link member: {member.name}")
                if member.name in wanted:
                    if not member.isfile():
                        raise PreparationError(f"requested archive member is not regular: {member.name}")
                    handle = archive.extractfile(member)
                    if handle is None:
                        raise PreparationError(f"cannot read archive member: {member.name}")
                    found[member.name] = handle.read()
    if wanted - found.keys():
        raise PreparationError("package did not contain all requested members")
    return found


def _plan(
    selection: dict[str, dict[str, Any]], output: Path, git_root: Path, cache_root: Path
) -> tuple[
    dict[str, Any],
    list[tuple[str, dict[str, Any], Path]],
    dict[tuple[str, str], tuple[dict[str, Any], list[tuple[str, dict[str, Any], str]]]],
]:
    if output.is_symlink():
        raise PreparationError("output root cannot be a symlink")
    output.mkdir(parents=True, exist_ok=True)
    git_todo = _check_git(git_root, selection, output)
    packages: dict[tuple[str, str], list[tuple[str, dict[str, Any], str]]] = defaultdict(list)
    for rel, row in selection.items():
        parts = _parts(row["source"])
        if parts[0] == "molmospaces" and not _present(output, rel, row):
            packages[(parts[1], parts[2])].append((rel, row, parts[3]))
    indices = _indices({source for source, _ in packages}, cache_root) if packages else {}
    planned = {}
    for key, rows in packages.items():
        source, package = key
        index = indices[source].get(package)
        if index is None:
            raise PreparationError(f"MolmoSpaces index lacks selected package {package}")
        try:
            offset = int(index["offset"])
            size = int(index["size"])
            shard = int(index["shard_id"])
        except (KeyError, TypeError, ValueError) as exc:
            raise PreparationError(f"invalid package index row for {package}") from exc
        if offset < 0 or size <= 0 or shard < 0:
            raise PreparationError(f"invalid package interval for {package}")
        planned[key] = ({"offset": offset, "size": size, "shard_id": shard}, rows)
    report = _summary(selection, "planned")
    report.update(
        {
            "already_verified_files": len(selection) - len(git_todo) - sum(len(rows) for _, rows in planned.values()),
            "git_files_to_copy": len(git_todo),
            "compressed_packages_to_fetch": len(planned),
            "compressed_transfer_bytes": sum(item[0]["size"] for item in planned.values()),
        }
    )
    return report, git_todo, planned


def _receipt(output: Path, selection: dict[str, dict[str, Any]]) -> Path:
    """Write canonical immutable provenance, excluding per-run transfer totals."""
    receipt = output / "scene13_asset_provenance.json"
    data = {
        "task": TASK,
        "hub": {"repo": HF_REPO, "revision": HF_REVISION, "manifest_sha256": MANIFEST_FILES},
        "molmospaces": {"repo": MOLMO_REPO, "revision": MOLMO_REVISION},
        "humanoid_benchmark": {"revision": HUMANOID_BENCHMARK_REVISION},
        "files": [{"path": rel, **row} for rel, row in selection.items()],
        "license_notices": _summary(selection, "ready")["license_notices"],
    }
    encoded = json.dumps(data, indent=2, sort_keys=True) + "\n"
    if receipt.exists() and receipt.read_text(encoding="utf-8") != encoded:
        raise PreparationError("existing provenance receipt differs; refusing overwrite")
    if not receipt.exists():
        receipt.write_text(encoded, encoding="utf-8")
    return receipt


def _prepare(
    selection: dict[str, dict[str, Any]], output: Path, git_root: Path, cache_root: Path
) -> tuple[dict[str, Any], Path]:
    report, git_todo, packages = _plan(selection, output, git_root, cache_root)
    for rel, row, donor in git_todo:
        _write(output, rel, donor.read_bytes(), row)
    for (source, _package), (index, rows) in sorted(packages.items()):
        # Exact upstream.py shard URL protocol; only this planned package range is requested.
        url = f"{MOLMO_BASE}/{source}/shards/{index['shard_id']:05d}.tar"
        compressed = _range(url, index["offset"], index["offset"] + index["size"] - 1)
        members = _members(compressed, {member for _, _, member in rows})
        for rel, row, member in rows:
            _write(output, rel, members[member], row)
    return report, _receipt(output, selection)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("inspect", "plan", "prepare"))
    parser.add_argument("--manifest-dir", type=Path)
    parser.add_argument("--cache-root", type=Path)
    parser.add_argument("--output-root", type=Path)
    parser.add_argument("--git-root", type=Path)
    args = parser.parse_args()
    try:
        if args.command in ("plan", "prepare") and args.cache_root is None:
            raise PreparationError(f"{args.command} requires --cache-root for project-local Hub index cache")
        selection = _load_pinned_selection(args.manifest_dir, args.cache_root)
        if args.command == "inspect":
            print(json.dumps(_summary(selection, "metadata-only"), indent=2, sort_keys=True))
            return 0
        if args.output_root is None or args.git_root is None:
            raise PreparationError(f"{args.command} requires --output-root and --git-root")
        if args.command == "plan":
            report, _git_todo, _packages = _plan(selection, args.output_root, args.git_root, args.cache_root)
            print(json.dumps(report, indent=2, sort_keys=True))
            return 0
        report, receipt = _prepare(selection, args.output_root, args.git_root, args.cache_root)
        print(
            json.dumps(
                {"status": "ready", "files": len(selection), "provenance": str(receipt), "transfer": report},
                indent=2,
                sort_keys=True,
            )
        )
        return 0
    except (OSError, ValueError, PreparationError) as exc:
        print(json.dumps({"status": "not-ready", "task": TASK, "error": str(exc)}, sort_keys=True), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
