"""Explicit local demo provenance and PTS-based video frame reading."""
from __future__ import annotations

import base64
from dataclasses import dataclass
import io
import json
import math
from pathlib import Path
import subprocess


@dataclass(frozen=True)
class DemoBundle:
    demo_id: str
    video: Path
    media_kind: str
    source: str
    license: str
    timeline_offset_s: float = 0.


def save_demo_bundle(manifest: str | Path, *, demo_id: str, video: str | Path, source: str,
                     license: str, project_root: str | Path) -> None:
    """Write one explicit official-recording manifest after caller verifies its PTS."""
    root = Path(project_root).resolve()
    path = Path(manifest)
    path = (root / path).resolve() if not path.is_absolute() else path.resolve()
    path.relative_to(root)
    video_path = Path(video).resolve()
    video_path.relative_to(root)
    if path.exists():
        raise FileExistsError(path)
    if not demo_id.strip() or not source.strip() or not license.strip() or not video_path.is_file():
        raise ValueError("manifest requires an existing video and nonempty provenance fields")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({"format": "atlas-demo-v1", "demo_id": demo_id,
        "video": str(video_path.relative_to(root)), "media_kind": "official_robot_recording",
        "source": source, "license": license, "timeline_offset_s": 0.0}, indent=2) + "\n", encoding="utf-8")


def load_demo_bundle(manifest: str | Path, *, project_root: str | Path) -> DemoBundle:
    root = Path(project_root).resolve()
    path = Path(manifest)
    path = (root / path).resolve() if not path.is_absolute() else path.resolve()
    path.relative_to(root)
    value = json.loads(path.read_text(encoding="utf-8"))
    fields = {"format", "demo_id", "video", "media_kind", "source", "license", "timeline_offset_s"}
    if not isinstance(value, dict) or set(value) != fields or value["format"] != "atlas-demo-v1":
        raise ValueError("demo manifest schema mismatch")
    for key in ("demo_id", "video", "source", "license"):
        if not isinstance(value[key], str) or not value[key].strip():
            raise ValueError(f"demo requires nonempty {key}")
    if value["media_kind"] not in {"official_robot_recording", "local_robot_render", "human_recording"}:
        raise ValueError("demo media origin must be explicit")
    offset = value["timeline_offset_s"]
    if type(offset) not in (int, float) or not math.isfinite(offset) or offset < 0:
        raise ValueError("timeline offset must be finite and nonnegative")
    video = (root / value["video"]).resolve()
    video.relative_to(root)
    if not video.is_file():
        raise FileNotFoundError(video)
    return DemoBundle(value["demo_id"], video, value["media_kind"], value["source"], value["license"], float(offset))


class DemoReader:
    """One configured local video; never accepts a model-provided path.

    Decoding uses real presentation timestamps, not frame index / guessed FPS.
    This reader makes no semantic phase/contact annotations and uploads nothing.
    """
    def __init__(self, bundle: DemoBundle, *, segment_frames=3):
        if type(segment_frames) is not int or segment_frames < 1:
            raise ValueError("segment_frames must be a positive sampling count")
        self.bundle, self.segment_frames = bundle, segment_frames
        raw = subprocess.run([
            "ffprobe", "-v", "error", "-protocol_whitelist", "file,pipe", "-select_streams", "v:0",
            "-show_frames", "-show_streams",
            "-show_entries", "frame=best_effort_timestamp_time,pkt_duration_time:stream=width,height",
            "-of", "json", str(bundle.video),
        ], capture_output=True, check=True)
        data = json.loads(raw.stdout)
        frames, streams = data.get("frames", []), data.get("streams", [])
        if len(frames) < 2 or len(streams) != 1:
            raise ValueError("demo requires at least two timestamped frames and one selected video stream")
        pts = tuple(float(frame["best_effort_timestamp_time"]) for frame in frames)
        if any(not math.isfinite(t) for t in pts) or any(b <= a for a, b in zip(pts, pts[1:])):
            raise ValueError("video presentation timestamps must be finite and increasing")
        duration = float(frames[-1].get("pkt_duration_time", pts[-1] - pts[-2]))
        if not math.isfinite(duration) or duration <= 0:
            raise ValueError("last video frame requires a positive duration")
        self.timestamps = tuple(t - pts[0] + bundle.timeline_offset_s for t in pts)
        self.start_s, self.end_s = self.timestamps[0], self.timestamps[-1] + duration
        self.width, self.height = int(streams[0]["width"]), int(streams[0]["height"])
        if min(self.width, self.height) < 1:
            raise ValueError("video dimensions must be positive")

    def context(self):
        return {"demo_id": self.bundle.demo_id, "demo_duration_s": self.end_s,
                "demo_start_s": self.start_s, "demo_media_kind": self.bundle.media_kind,
                "demo_source": self.bundle.source, "demo_license": self.bundle.license,
                "demo_frame_count": len(self.timestamps)}

    def read(self, start_s: float, end_s: float, *, count: int | None = None):
        from bisect import bisect_left
        from PIL import Image
        from atlas_harness.core.vlm_agent import ToolResult

        count = self.segment_frames if count is None else count
        if type(count) is not int or count < 1:
            raise ValueError("frame count must be positive")
        if (any(type(v) not in (int, float) or not math.isfinite(v) for v in (start_s, end_s))
                or not self.start_s <= start_s < end_s <= self.end_s):
            raise ValueError("segment outside this demo timeline")
        first, stop = bisect_left(self.timestamps, start_s), bisect_left(self.timestamps, end_s)
        if first == stop:
            raise ValueError("no video frame in the requested interval")
        count = min(count, stop - first)
        indices = ([first] if count == 1 else
                   [first + round(i * (stop - first - 1) / (count - 1)) for i in range(count)])
        selector = "+".join(f"eq(n\\,{index})" for index in indices)
        decoded = subprocess.run([
            "ffmpeg", "-v", "error", "-nostdin", "-protocol_whitelist", "file,pipe",
            "-i", str(self.bundle.video), "-map", "0:v:0", "-an", "-sn", "-dn",
            "-vf", f"select={selector},scale={self.width}:{self.height}", "-vsync", "0",
            "-frames:v", str(count), "-pix_fmt", "rgb24", "-f", "rawvideo", "pipe:1",
        ], capture_output=True, check=True)
        frame_bytes = self.width * self.height * 3
        if len(decoded.stdout) != count * frame_bytes:
            raise ValueError("decoded frame count differs from the PTS selection")
        media = []
        for i, index in enumerate(indices):
            image = Image.frombytes("RGB", (self.width, self.height),
                                    decoded.stdout[i * frame_bytes:(i + 1) * frame_bytes])
            buffer = io.BytesIO()
            image.save(buffer, format="JPEG", quality=85)
            media.append({"scope": "demo", "media_type": "image/jpeg",
                          "data": base64.b64encode(buffer.getvalue()).decode("ascii"),
                          "frame_id": index, "timestamp_s": self.timestamps[index]})
        return ToolResult({**self.context(), "status": "observed", "interval_s": [start_s, end_s],
                           "frames": [{"frame_id": i, "timestamp_s": self.timestamps[i]} for i in indices]},
                          tuple(media))

    def __call__(self, demo_id: str, start_s: float, end_s: float, *, count: int | None = None):
        if demo_id != self.bundle.demo_id:
            raise ValueError("reader is bound to another demo")
        return self.read(start_s, end_s, count=count)
