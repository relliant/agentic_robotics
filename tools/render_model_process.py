#!/usr/bin/env python3
"""Render public model-event JSONL beside immutable 50 Hz recorded video.

This offline tool never changes source videos. Sidebar timing uses only an exact
parent receipt/action-activation simulation tick joined by public event ID and
full task/attempt identity. Events not received by that parent remain visibly
unsynchronised. The text replay is an offline reading aid, not a simulation or
reconstructed model reasoning.
"""
from __future__ import annotations

import argparse
import json
import math
import shutil
import subprocess
import sys
import uuid
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable

from PIL import Image, ImageDraw, ImageFont

FPS = 50
PANEL_WIDTH = 720
PANEL_HEIGHT = 720
MARGIN = 24
FONT_PATH = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
SCOPE_FIELDS = ("task_id", "definition_digest", "episode", "attempt", "spec_version")


@dataclass(frozen=True)
class TraceScope:
    task_id: str
    definition_digest: str
    episode: str | int
    attempt: str | int
    spec_version: int

    @classmethod
    def from_record(cls, record: dict[str, Any], origin: str) -> "TraceScope":
        missing = [field for field in SCOPE_FIELDS if field not in record or record[field] is None]
        if missing:
            raise ValueError(f"{origin}: trace event lacks full scope identity: {', '.join(missing)}")
        if not isinstance(record["task_id"], str) or not record["task_id"]:
            raise ValueError(f"{origin}: task_id must be a nonempty string")
        if not isinstance(record["definition_digest"], str) or not record["definition_digest"]:
            raise ValueError(f"{origin}: definition_digest must be a nonempty string")
        if type(record["episode"]) is not int or type(record["attempt"]) is not int:
            raise ValueError(f"{origin}: episode and attempt must be integers")
        if type(record["spec_version"]) is not int:
            raise ValueError(f"{origin}: spec_version must be an integer")
        return cls(record["task_id"], record["definition_digest"], record["episode"],
                   record["attempt"], record["spec_version"])


@dataclass(frozen=True)
class PublicEvent:
    sequence: int
    event_id: str
    kind: str
    text: str
    receipt_tick: int | None
    activation_tick: int | None
    source_label: str
    scope: TraceScope
    raw: dict[str, Any]


def _text(value: Any) -> str:
    if value is None:
        return ""
    if isinstance(value, str):
        return value
    return json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(",", ":"))


def _first_string(record: dict[str, Any], names: Iterable[str]) -> str:
    for name in names:
        if name in record and record[name] is not None:
            return _text(record[name])
    return ""


def _tick(record: dict[str, Any], names: Iterable[str]) -> int | None:
    for name in names:
        value = record.get(name)
        if type(value) is int and value >= 0:
            return value
    return None


def load_trace_statuses(paths: list[Path]) -> list[dict[str, Any]]:
    """Read producer receipts without treating a missing receipt as success."""
    statuses: list[dict[str, Any]] = []
    for path in paths:
        status_path = path.with_suffix(path.suffix + ".status.json")
        if not status_path.exists():
            statuses.append({"trace": str(path), "complete": False, "status": "missing producer status"})
            continue
        try:
            value = json.loads(status_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            statuses.append({"trace": str(path), "complete": False,
                             "status": f"unreadable producer status: {type(exc).__name__}"})
            continue
        if not isinstance(value, dict) or type(value.get("complete")) is not bool:
            statuses.append({"trace": str(path), "complete": False, "status": "invalid producer status"})
            continue
        statuses.append({"trace": str(path), "complete": value["complete"], "status": value})
    return statuses


def status_label(statuses: list[dict[str, Any]], *, limit: int = 180) -> str:
    """Give panels a bounded, explicitly abbreviated receipt status."""
    if not statuses:
        return "trace status unavailable"
    if all(row["complete"] for row in statuses):
        return "all producer traces report complete"
    summary = "INCOMPLETE: " + "; ".join(
        f"{Path(row['trace']).name}: {row['status']}" for row in statuses if not row["complete"])
    if len(summary) > limit:
        return summary[:limit] + " … (receipt excerpt; full receipt is in render_manifest.json)"
    return summary


def _source_label(record: dict[str, Any], public: dict[str, Any]) -> str:
    source_context = public.get("source_context")
    if isinstance(source_context, list) and source_context:
        # Show source origin before content without copying media/prompt data.
        return _text([{key: row[key] for key in ("source_id", "frame_id", "timestamp_s", "timestamp", "vision_index", "scope") if key in row}
                      for row in source_context if isinstance(row, dict)])
    source = (_first_string(record, ("source_identity", "source_id", "observation_source"))
              or _first_string(public, ("source_identity", "source_id", "observation_source")))
    if source:
        return source
    available = public.get("source_image_available", record.get("source_image_available"))
    return "source image unavailable" if not available else "source identity unavailable"


def load_events(paths: list[Path]) -> tuple[list[PublicEvent], TraceScope]:
    """Load one explicit task/episode scope and join parent receipts by event ID.

    Parent records are receipt metadata, not substitute public content. A parent
    ``event_received.public.event_id`` (or activation equivalent) only annotates
    the matching producer event when every scope component is identical.
    """
    records: list[tuple[int, dict[str, Any], TraceScope]] = []
    scope: TraceScope | None = None
    runtime_episodes: set[int] = set()
    order = 0
    for path in paths:
        with path.open(encoding="utf-8") as stream:
            for line_number, line in enumerate(stream, 1):
                if not line.strip():
                    continue
                try:
                    record = json.loads(line)
                except json.JSONDecodeError as exc:
                    raise ValueError(f"{path}:{line_number}: invalid JSONL: {exc.msg}") from exc
                if not isinstance(record, dict):
                    raise ValueError(f"{path}:{line_number}: event must be a JSON object")
                event_scope = TraceScope.from_record(record, f"{path}:{line_number}")
                if scope is None:
                    scope = event_scope
                elif (event_scope.task_id, event_scope.definition_digest) != (scope.task_id, scope.definition_digest):
                    raise ValueError("mixed task/digest traces are not renderable together; select one task explicitly")
                if event_scope.episode >= 1:
                    runtime_episodes.add(event_scope.episode)
                    if len(runtime_episodes) > 1:
                        raise ValueError("multiple runtime episodes are not renderable together; select one episode explicitly")
                order += 1
                records.append((order, record, event_scope))
    if scope is None:
        raise ValueError("no trace events")

    # Paths are producer partitions, not chronology. Use producer-captured
    # monotonic time where available, then its producer-local order and a stable
    # ingest ordinal. Wall time is only a fallback display-order key, never sync.
    def merge_key(item: tuple[int, dict[str, Any], TraceScope]) -> tuple[float, float, str, int, int]:
        ingest, record, _ = item
        monotonic = record.get("monotonic_s")
        wall = record.get("wall_time_s")
        order_value = record.get("order")
        return (
            float(monotonic) if isinstance(monotonic, (int, float)) else float("inf"),
            float(wall) if isinstance(wall, (int, float)) else float("inf"),
            _first_string(record, ("producer",)),
            order_value if type(order_value) is int else ingest,
            ingest,
        )
    records.sort(key=merge_key)

    # Worker event IDs in historical archives restart per job. Receipt matching
    # therefore keys the entire producer event identity, including sequence.
    EventKey = tuple[str, str, str | int, str | int, int, int, str]
    def event_key(record: dict[str, Any], event_scope: TraceScope, event_id: str) -> EventKey:
        public = record.get("public") if isinstance(record.get("public"), dict) else {}
        sequence = record.get("sequence")
        if type(sequence) is not int:
            sequence = public.get("sequence")
        if type(sequence) is not int:
            raise ValueError("trace event lacks integer sequence required for receipt joins")
        return (event_scope.task_id, event_scope.definition_digest, event_scope.episode,
                event_scope.attempt, event_scope.spec_version, sequence, event_id)

    receipts: dict[EventKey, int] = {}
    activations: dict[EventKey, int] = {}
    for _, record, event_scope in records:
        kind = _first_string(record, ("kind", "event", "type", "status")) or "public_event"
        public = record.get("public") if isinstance(record.get("public"), dict) else {}
        linked_id = _first_string(public, ("event_id",))
        if kind == "event_received" and linked_id:
            tick = _tick(record, ("sim_tick",))
            if tick is not None:
                key = event_key(record, event_scope, linked_id)
                prior = receipts.get(key)
                if prior is not None and prior != tick:
                    raise ValueError(f"ambiguous duplicate receipt for {linked_id}")
                receipts[key] = tick
        elif kind == "action_activated":
            tick = _tick(record, ("sim_tick",))
            if linked_id and tick is not None:
                key = event_key(record, event_scope, linked_id)
                prior = activations.get(key)
                if prior is not None and prior != tick:
                    raise ValueError(f"ambiguous duplicate activation for {linked_id}")
                activations[key] = tick

    events: list[PublicEvent] = []
    for sequence, (_, record, event_scope) in enumerate(records, 1):
        public = record.get("public")
        public_object = public if isinstance(public, dict) else {}
        kind = _first_string(record, ("kind", "event", "type", "status")) or "public_event"
        event_id = _first_string(record, ("event_id",)) or f"unidentified:{sequence}"
        linked_id = _first_string(public_object, ("event_id",))
        # Receipt records only point at model/worker content. Action lifecycle
        # records without a target are themselves exact public timeline events.
        if kind == "event_received" and linked_id:
            continue
        if kind == "action_activated" and linked_id:
            continue
        text = _text(public) if public is not None else _first_string(
            record, ("public_text", "text", "content", "summary", "output", "message"))
        # Parent lifecycle records own an exact simulation tick even if they
        # don't target a worker event. Worker-emitted records have null ticks.
        direct_tick = _tick(record, ("sim_tick",))
        direct_receipt = direct_tick if kind == "event_received" else None
        direct_activation = direct_tick if kind != "event_received" else None
        key = None
        try:
            key = event_key(record, event_scope, event_id)
        except ValueError:
            # Unsequenced lifecycle records cannot participate in an indirect
            # worker join; if they hold an exact sim tick they still render as a
            # direct timeline fact, otherwise remain visibly unsynchronised.
            pass
        events.append(PublicEvent(
            sequence, event_id, kind, text, direct_receipt if direct_receipt is not None else (receipts.get(key) if key else None),
            direct_activation if direct_activation is not None else (activations.get(key) if key else None),
            _source_label(record, public_object), event_scope, record))
    return events, scope


def run(command: list[str]) -> None:
    completed = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if completed.returncode:
        raise RuntimeError(f"command failed ({' '.join(command[:2])}): {completed.stderr[-2000:]}")


def probe_pts(path: Path) -> list[float]:
    completed = subprocess.run(
        ["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
         "frame=best_effort_timestamp_time", "-of", "csv=p=0", str(path)],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, check=True)
    return [float(value) for value in completed.stdout.split()]


def require_50hz(pts: list[float], path: Path) -> None:
    if not pts:
        raise ValueError(f"{path} has no video frames")
    if len(pts) > 1 and any(abs((later - earlier) - 1 / FPS) > 1e-6
                             for earlier, later in zip(pts, pts[1:])):
        raise ValueError(f"{path} is not a constant {FPS} Hz video")


def font(size: int) -> ImageFont.FreeTypeFont:
    return ImageFont.truetype(FONT_PATH if Path(FONT_PATH).exists() else "DejaVuSans.ttf", size)


def wrapped(draw: ImageDraw.ImageDraw, value: str, width: int, face: ImageFont.FreeTypeFont) -> list[str]:
    if not value:
        return ["—"]
    lines: list[str] = []
    for paragraph in value.splitlines() or [""]:
        current = ""
        for char in paragraph:
            candidate = current + char
            if current and draw.textlength(candidate, font=face) > width:
                lines.append(current)
                current = char
            else:
                current = candidate
        lines.append(current or " ")
    return lines


def _line_height(face: ImageFont.FreeTypeFont) -> int:
    return int(face.getbbox("Ag")[3] - face.getbbox("Ag")[1]) + 6


def panel_image(title: str, entries: list[tuple[str, str]], destination: Path, *, truncate: bool = True) -> None:
    """Render one bounded panel; sidebar may intentionally show an excerpt."""
    image = Image.new("RGB", (PANEL_WIDTH, PANEL_HEIGHT), "#101820")
    draw = ImageDraw.Draw(image)
    heading, body = font(28), font(19)
    body_height = _line_height(body)
    y = MARGIN
    draw.text((MARGIN, y), title, font=heading, fill="#f4f7f5")
    y += _line_height(heading) + 16
    clipped = False
    for label, value in entries:
        for line in wrapped(draw, label, PANEL_WIDTH - 2 * MARGIN, body):
            if y + body_height > PANEL_HEIGHT - MARGIN:
                clipped = True
                break
            draw.text((MARGIN, y), line, font=body, fill="#83c5be")
            y += body_height
        if clipped:
            break
        for line in wrapped(draw, value, PANEL_WIDTH - 2 * MARGIN, body):
            if y + body_height > PANEL_HEIGHT - MARGIN:
                clipped = True
                break
            draw.text((MARGIN, y), line, font=body, fill="#f4f7f5")
            y += body_height
        y += 8
        if clipped:
            break
    if clipped and truncate:
        draw.text((MARGIN, PANEL_HEIGHT - MARGIN - body_height), "摘录 / excerpt truncated", font=body, fill="#ffb703")
    elif clipped:
        raise RuntimeError("unpaginated full replay content would draw outside panel")
    image.save(destination)


def event_for_frame(events: list[PublicEvent], frame_tick: int) -> PublicEvent | None:
    timed = [(tick, event.sequence, event) for event in events
             for tick in (event.receipt_tick, event.activation_tick) if tick is not None and tick <= frame_tick]
    return max(timed, default=None, key=lambda item: (item[0], item[1]))[2] if timed else None


def make_sidebar_frames(events: list[PublicEvent], statuses: list[dict[str, Any]], frame_count: int,
                        start_tick: int, directory: Path) -> None:
    for index in range(frame_count):
        tick = start_tick + index
        event = event_for_frame(events, tick)
        if event is None:
            entries = [("同步 / sync", "unknown: no exact parent receipt or activation tick"),
                       ("模型所见观测 / model observation", "source image unavailable")]
        else:
            exact = event.receipt_tick == tick or event.activation_tick == tick
            timing = (f"exact recorded parent tick {tick}" if exact
                      else "latest prior parent event; no wall-time interpolation")
            entries = [("同步 / sync", timing), ("事件 / event", f"#{event.sequence} {event.kind}"),
                       ("模型所见观测 / model observation", event.source_label),
                       ("公开内容 / public content", event.text or "no public summary provided")]
        entries.insert(0, ("归档完整性 / archive completeness", status_label(statuses)))
        panel_image("ATLAS public model-process excerpt", entries, directory / f"{index:09d}.png")


def assert_sync(original: Path, rendered: Path) -> None:
    before, after = probe_pts(original), probe_pts(rendered)
    if len(before) != len(after) or any(abs(a - b) > 1e-6 for a, b in zip(before, after)):
        raise RuntimeError("rendered video did not preserve original video frame count/PTS")


def render_summary(video: Path, sidebar: Path, output: Path) -> None:
    run(["ffmpeg", "-y", "-v", "error", "-i", str(video), "-framerate", str(FPS), "-i", str(sidebar / "%09d.png"),
         "-filter_complex", "[1:v][0:v]scale2ref=w=-1:h=ih[sidebar][main];[main][sidebar]hstack=inputs=2[v]",
         "-map", "[v]", "-an", "-vsync", "0", "-c:v", "libx264", "-crf", "18", "-pix_fmt", "yuv420p", str(output)])
    assert_sync(video, output)


def _header_tokens(title: str, statuses: list[dict[str, Any]], page: int, total: int,
                   include_compilation: bool) -> list[tuple[str, str]]:
    tokens = [("离线文字回看，非额外仿真 / offline text replay, not extra simulation", ""),
              ("归档完整性 / archive completeness", status_label(statuses))]
    if include_compilation:
        tokens.append(("编译 / compilation", "尚未开始仿真 / simulation has not started"))
    return tokens


def _entry_lines(entries: list[tuple[str, str]]) -> list[tuple[str, str]]:
    scratch = Image.new("RGB", (PANEL_WIDTH, PANEL_HEIGHT))
    draw = ImageDraw.Draw(scratch)
    body = font(19)
    lines: list[tuple[str, str]] = []
    for label, value in entries:
        lines.extend(("label", line) for line in wrapped(draw, label, PANEL_WIDTH - 2 * MARGIN, body))
        lines.extend(("body", line) for line in wrapped(draw, value, PANEL_WIDTH - 2 * MARGIN, body))
        lines.append(("gap", ""))
    return lines


def _page_capacity(header: list[tuple[str, str]]) -> int:
    lines = _entry_lines(header)
    heading = font(28)
    body = font(19)
    used = MARGIN + _line_height(heading) + 16 + len(lines) * _line_height(body)
    # Header gap tokens use the same measured vertical spacing as real drawing.
    return max(0, (PANEL_HEIGHT - MARGIN - used) // _line_height(body))


def _render_full_page(title: str, header: list[tuple[str, str]], body_lines: list[tuple[str, str]], destination: Path) -> None:
    image = Image.new("RGB", (PANEL_WIDTH, PANEL_HEIGHT), "#101820")
    draw = ImageDraw.Draw(image)
    heading, body = font(28), font(19)
    h = _line_height(body)
    y = MARGIN
    draw.text((MARGIN, y), title, font=heading, fill="#f4f7f5")
    y += _line_height(heading) + 16
    for label, value in header:
        for line in wrapped(draw, label, PANEL_WIDTH - 2 * MARGIN, body):
            assert y + h <= PANEL_HEIGHT - MARGIN
            draw.text((MARGIN, y), line, font=body, fill="#83c5be"); y += h
        for line in wrapped(draw, value, PANEL_WIDTH - 2 * MARGIN, body):
            assert y + h <= PANEL_HEIGHT - MARGIN
            draw.text((MARGIN, y), line, font=body, fill="#f4f7f5"); y += h
        y += 8
    for kind, line in body_lines:
        if kind == "gap":
            y += 8
            continue
        assert y + h <= PANEL_HEIGHT - MARGIN, "full replay text escaped panel bounds"
        draw.text((MARGIN, y), line, font=body, fill="#83c5be" if kind == "label" else "#f4f7f5")
        y += h
    image.save(destination)


def replay_pages(events: list[PublicEvent], statuses: list[dict[str, Any]], output: Path,
                 seconds_per_page: float, workspace: Path) -> tuple[int, int, dict[str, list[int]]]:
    if seconds_per_page <= 0:
        raise ValueError("seconds per page must be positive")
    frames_per_page = round(seconds_per_page * FPS)
    if abs(frames_per_page / FPS - seconds_per_page) > 1e-9:
        raise ValueError("--replay-seconds-per-page must be an integral number of 50 Hz frames")
    bodies: list[tuple[str, bool, list[tuple[str, str]]]] = []
    for event in events:
        tick = event.receipt_tick if event.receipt_tick is not None else event.activation_tick
        timing = f"exact parent tick {tick}" if tick is not None else "simulation time unknown; wall/emission time is not mapped"
        public = event.raw.get("public") if isinstance(event.raw.get("public"), dict) else {}
        source_context = public.get("source_context")
        source_detail = _text(source_context) if source_context else event.source_label
        replay_key = (f"e{event.scope.episode}:a{event.scope.attempt}:v{event.scope.spec_version}:"
                      f"s{event.raw.get('sequence', '?')}:{event.event_id}")
        bodies.append((replay_key, event.scope.episode == 0, _entry_lines([
            (f"#{event.sequence} {event.kind} — {timing}", ""),
            ("模型所见观测 / model observation", source_detail),
            ("公开内容 / public content", event.text or "no public summary provided"),
        ])))
    if not bodies:
        bodies = [("no-public-events", False, _entry_lines([("no public events", "source image unavailable")]))]

    folder = workspace / "replay-pages"
    folder.mkdir()
    pages: list[tuple[str, bool, list[tuple[str, str]]]] = []
    event_pages: dict[str, list[int]] = {}
    for event_id, is_compilation, body in bodies:
        cursor = 0
        first = True
        while cursor < len(body):
            includes_compilation = is_compilation and first
            header = _header_tokens("", statuses, len(pages) + 1, 0, include_compilation=includes_compilation)
            capacity = _page_capacity(header)
            if capacity <= 0:
                raise RuntimeError("replay header does not fit in panel")
            portion = body[cursor:cursor + capacity]
            if not portion:
                raise RuntimeError("replay pagination made no progress")
            event_pages.setdefault(event_id, []).append(len(pages) + 1)
            pages.append((event_id, includes_compilation, portion))
            cursor += len(portion)
            first = False
    for page, (_, includes_compilation, body) in enumerate(pages):
        header = _header_tokens("", statuses, page + 1, len(pages), include_compilation=includes_compilation)
        _render_full_page(f"Public event replay {page + 1}/{len(pages)}", header, body,
                          folder / f"{page:06d}.png")
    # One source image per exact page duration: frame rate = 50 / frames_per_page.
    run(["ffmpeg", "-y", "-v", "error", "-framerate", f"{FPS}/{frames_per_page}", "-i", str(folder / "%06d.png"),
         "-r", str(FPS), "-frames:v", str(len(pages) * frames_per_page), "-c:v", "libx264", "-crf", "18",
         "-pix_fmt", "yuv420p", str(output)])
    pts = probe_pts(output)
    expected_frames = len(pages) * frames_per_page
    if len(pts) != expected_frames or any(abs(value - index / FPS) > 1e-6 for index, value in enumerate(pts)):
        raise RuntimeError("replay did not preserve exact 50 Hz page timing")
    return len(pages), frames_per_page, event_pages


def _fresh_output_dir(output: Path, inputs: list[Path]) -> Path:
    resolved = output.resolve()
    if output.exists():
        raise ValueError(f"--output-dir must be fresh and not exist: {output}")
    for source in inputs:
        try:
            source.resolve().relative_to(resolved)
        except ValueError:
            continue
        raise ValueError("--output-dir must not contain an input video or trace")
    output.mkdir(parents=True)
    return output


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trace", type=Path, action="append", required=True, help="same-task/digest public event JSONL; may repeat")
    parser.add_argument("--video", type=Path, action="append", required=True, help="immutable 50 Hz original video; may repeat")
    parser.add_argument("--sim-start-tick", type=int, required=True, help="simulation tick represented by frame zero")
    parser.add_argument("--output-dir", type=Path, required=True, help="new directory for rendered offline artifacts")
    parser.add_argument("--replay-seconds-per-page", type=float, default=5.0)
    args = parser.parse_args()
    if args.sim_start_tick < 0:
        parser.error("--sim-start-tick must be nonnegative")
    if shutil.which("ffmpeg") is None or shutil.which("ffprobe") is None:
        parser.error("ffmpeg and ffprobe are required")
    events, scope = load_events(args.trace)
    statuses = load_trace_statuses(args.trace)
    all_inputs = [*args.trace, *args.video]
    output = _fresh_output_dir(args.output_dir, all_inputs)
    workspace = output / f".render-work-{uuid.uuid4().hex}"
    workspace.mkdir()
    try:
        for video in args.video:
            pts = probe_pts(video)
            require_50hz(pts, video)
            frames = workspace / video.stem
            frames.mkdir()
            make_sidebar_frames(events, statuses, len(pts), args.sim_start_tick, frames)
            render_summary(video, frames, output / f"{video.stem}_public_process_sidebar.mp4")
        replay_count, replay_frames_per_page, replay_event_pages = replay_pages(
            events, statuses, output / "public_event_replay_offline_not_simulation.mp4",
            args.replay_seconds_per_page, workspace)
    finally:
        shutil.rmtree(workspace, ignore_errors=True)
    (output / "render_manifest.json").write_text(json.dumps({
        "trace_files": [str(path) for path in args.trace], "input_videos": [str(path) for path in args.video],
        "task_identity": {"task_id": scope.task_id, "definition_digest": scope.definition_digest},
        "trace_scopes": [{"episode": row[0], "attempt": row[1], "spec_version": row[2]}
                         for row in sorted({(event.scope.episode, event.scope.attempt, event.scope.spec_version)
                                            for event in events})],
        "video_start_tick": args.sim_start_tick, "event_count": len(events), "producer_statuses": statuses,
        "sync": "parent event_received public.event_id joins exact task/digest/episode/attempt/spec/job-sequence/event-id; direct parent action ticks are retained; no wall-time approximation",
        "replay": "offline text replay, not simulation", "replay_page_count": replay_count,
        "replay_frames_per_page": replay_frames_per_page, "replay_event_pages": replay_event_pages,
    }, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
