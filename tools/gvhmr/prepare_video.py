#!/usr/bin/env python3
"""Resample a licensed local video to verified constant 30 Hz using source PTS."""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import tempfile
from pathlib import Path


def _run(argv: list[str]) -> str:
    try:
        return subprocess.run(argv, check=True, text=True, capture_output=True).stdout
    except FileNotFoundError as exc:
        raise RuntimeError(f"required executable is unavailable: {argv[0]}") from exc
    except subprocess.CalledProcessError as exc:
        raise RuntimeError(exc.stderr.strip() or f"command failed: {argv[0]}") from exc


def source_pts(video: Path) -> list[float]:
    raw = _run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
                "frame=best_effort_timestamp_time", "-of", "json", str(video)])
    frames = json.loads(raw).get("frames", [])
    pts = [float(f["best_effort_timestamp_time"]) for f in frames if f.get("best_effort_timestamp_time") is not None]
    if not pts or any(not math.isfinite(x) for x in pts):
        raise ValueError("video has no finite presentation timestamps")
    if any(b <= a for a, b in zip(pts, pts[1:])):
        raise ValueError("video presentation timestamps are not strictly increasing")
    return pts


def validate_paths(inputs: list[Path], outputs: list[Path]) -> tuple[list[Path], list[Path]]:
    resolved_inputs = [path.resolve(strict=True) for path in inputs]
    resolved_outputs = [path.resolve() for path in outputs]
    if len(set(resolved_outputs)) != len(resolved_outputs) or set(resolved_inputs).intersection(resolved_outputs):
        raise ValueError("input and output paths must be pairwise distinct")
    for path in resolved_outputs:
        if path.exists() or path.is_symlink():
            raise FileExistsError(f"refusing to replace existing output: {path}")
    return resolved_inputs, resolved_outputs


def _publish(staged: Path, destination: Path) -> None:
    destination.parent.mkdir(parents=True, exist_ok=True)
    try:
        os.link(staged, destination)
    except FileExistsError:
        raise FileExistsError(f"refusing to replace existing output: {destination}") from None
    except OSError as exc:
        raise RuntimeError(f"cannot publish {destination} atomically from project tmp") from exc


def _nearest_indices(source: list[float], targets: list[float]) -> list[int]:
    result: list[int] = []
    j = 0
    for target in targets:
        while j + 1 < len(source) and abs(source[j + 1] - target) < abs(source[j] - target):
            j += 1
        result.append(j)
    return result


def prepare(video: Path, output_video: Path, mapping_json: Path, temp_root: Path) -> None:
    (video,), (output_video, mapping_json) = validate_paths([video], [output_video, mapping_json])
    if not video.is_file():
        raise FileNotFoundError(video)
    source_absolute = source_pts(video)
    source_zero = [value - source_absolute[0] for value in source_absolute]
    temp_root = temp_root.resolve()
    if not temp_root.is_relative_to((Path(__file__).resolve().parents[2] / "tmp").resolve()):
        raise ValueError("temporary video conversion must stay under project tmp")
    temp_root.mkdir(parents=True, exist_ok=True)

    with tempfile.TemporaryDirectory(prefix="video-prepare-", dir=temp_root) as directory:
        staged_video = Path(directory) / "video.mp4"
        staged_json = Path(directory) / "timeline.json"
        _run(["ffmpeg", "-v", "error", "-i", str(video), "-vf",
              "setpts=PTS-STARTPTS,fps=fps=30:start_time=0", "-an", "-c:v", "libx264",
              "-pix_fmt", "yuv420p", "-crf", "17", str(staged_video)])
        encoded = source_pts(staged_video)
        if abs(encoded[0]) > 1e-4:
            raise RuntimeError(f"encoded video does not start at zero PTS: {encoded[0]}")
        expected = [index / 30.0 for index in range(len(encoded))]
        if any(abs(actual - target) > 1e-4 for actual, target in zip(encoded, expected)):
            raise RuntimeError("encoded video PTS are not constant 30 Hz from zero")

        end = encoded[-1]
        target50 = [index / 50.0 for index in range(int(math.floor(end * 50.0 + 1e-9)) + 1)]
        staged_json.write_text(json.dumps({
            "schema_version": 1, "source_video": str(video), "video_30hz": str(output_video),
            "source_pts_seconds": source_absolute, "source_pts_zero_seconds": source_zero,
            "target_30hz_seconds": encoded,
            "target_to_source_frame": _nearest_indices(source_zero, encoded),
            "target_50hz_seconds": target50,
            "target_50hz_to_30hz_frame": _nearest_indices(encoded, target50),
            "fps": 30.0, "frames": len(encoded), "duration_seconds": end,
            "timestamp_transform": "setpts=PTS-STARTPTS before fps=30; output PTS verified by ffprobe",
        }, indent=2) + "\n", encoding="utf-8")
        _publish(staged_video, output_video)
        try:
            _publish(staged_json, mapping_json)
        except Exception:
            output_video.unlink(missing_ok=True)
            raise


def main() -> None:
    project = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser()
    parser.add_argument("video", type=Path)
    parser.add_argument("output_video", type=Path)
    parser.add_argument("mapping_json", type=Path)
    parser.add_argument("--temp-root", type=Path, default=project / "tmp/conversions")
    args = parser.parse_args()
    prepare(args.video, args.output_video, args.mapping_json, args.temp_root)


if __name__ == "__main__":
    main()
