"""Strict compiler for the fixed box-task identity and demo timeline."""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping, Sequence

from .task_executor import TaskSpec

TASK_ID = "Atlas-Move-PickPlace-Box-G129-Revo2-v0"
TASK_INSTRUCTION = "Move the box from the table onto the shelf."
PHASES = ("reach", "contact", "lift", "carry", "place", "release", "retreat")
_HAND_STAGES = {
    "reach": frozenset({"open", "preshape"}),
    "contact": frozenset({"preshape", "close"}),
    "lift": frozenset({"close", "carry"}),
    "carry": frozenset({"carry"}),
    "place": frozenset({"carry"}),
    "release": frozenset({"release"}),
    "retreat": frozenset({"open"}),
}


@dataclass(frozen=True)
class TaskSegment:
    phase: str
    start_s: float
    end_s: float
    reference_id: str
    hand_stage: str


@dataclass(frozen=True)
class CompiledTask:
    task_spec: TaskSpec
    instruction: str
    demo_id: str
    demo_duration_s: float
    segments: tuple[TaskSegment, ...]


def reference_matches_segment(reference_id: str, metadata: Mapping[str, Any],
                              segment: TaskSegment, demo_id: str) -> bool:
    """Accept the named phase clip or a cut of its compiled source, not another cut."""
    if (metadata.get("source_demo_id") != demo_id or metadata.get("demo_phase") != segment.phase
            or segment.reference_id not in {reference_id, metadata.get("source_reference_id", reference_id)}):
        return False
    interval = metadata.get("source_interval_s")
    if interval is None:
        return True  # Older explicitly authored phase references have no cut record.
    return (isinstance(interval, (tuple, list)) and len(interval) == 2
            and all(type(value) in (int, float) and math.isfinite(value) for value in interval)
            and abs(interval[0] - segment.start_s) <= 1e-8 and abs(interval[1] - segment.end_s) <= 1e-8)


def compile_task(output: Mapping[str, Any], context: Mapping[str, Any]) -> CompiledTask:
    """Validate model output against caller-provided demo/reference facts."""
    demo_id = context.get("demo_id")
    duration = context.get("demo_duration_s")
    catalog = context.get("reference_catalog")
    if not isinstance(demo_id, str) or not demo_id:
        raise ValueError("context requires demo_id")
    if not isinstance(duration, (int, float)) or isinstance(duration, bool) or not math.isfinite(duration) or duration <= 0:
        raise ValueError("context requires finite positive demo_duration_s")
    if not isinstance(catalog, Mapping) or not catalog:
        raise ValueError("context requires reference_catalog keyed by reference ID with provenance")
    reference_ids = frozenset(catalog)
    if any(not isinstance(key, str) or not isinstance(value, Mapping) for key, value in catalog.items()):
        raise ValueError("reference catalog entries must be ID-to-metadata mappings")

    allowed = {"status", "task_id", "instruction", "find_phrase", "shelf_phrase", "done_phrase", "predicate_params", "segments"}
    if set(output) - allowed:
        raise ValueError("task compiler returned unsupported fields")
    if output.get("status") != "proposal":
        raise ValueError("task compiler must return a proposal")
    if output.get("task_id") != TASK_ID or output.get("instruction") != TASK_INSTRUCTION:
        raise ValueError("task identity or instruction changed")
    phrases = [output.get(name) for name in ("find_phrase", "shelf_phrase", "done_phrase")]
    if any(not isinstance(value, str) or not value.strip() for value in phrases):
        raise ValueError("task phrases must be non-empty strings")
    predicate_params = output.get("predicate_params", {})
    if not isinstance(predicate_params, Mapping):
        raise ValueError("predicate_params must be an object")
    raw_segments = output.get("segments")
    if not isinstance(raw_segments, Sequence) or isinstance(raw_segments, (str, bytes)) or len(raw_segments) != len(PHASES):
        raise ValueError("all seven ordered task segments are required")

    segments: list[TaskSegment] = []
    previous_end = context.get("demo_start_s", 0.)
    if type(previous_end) not in (int, float) or not math.isfinite(previous_end) or not 0 <= previous_end < duration:
        raise ValueError("invalid demo timeline start")
    for expected_phase, raw in zip(PHASES, raw_segments, strict=True):
        if not isinstance(raw, Mapping) or set(raw) != {"phase", "start_s", "end_s", "reference_id", "hand_stage"}:
            raise ValueError("segment schema mismatch")
        phase = raw["phase"]
        start, end = raw["start_s"], raw["end_s"]
        reference_id, hand_stage = raw["reference_id"], raw["hand_stage"]
        if phase != expected_phase:
            raise ValueError("segments must follow the fixed phase order")
        if any(isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) for value in (start, end)):
            raise ValueError("segment times must be finite")
        start, end = float(start), float(end)
        if start < previous_end or end <= start or end > float(duration):
            raise ValueError("segments must be positive, ordered, and inside the demo")
        if not isinstance(reference_id, str) or reference_id not in reference_ids:
            raise ValueError("segment reference_id is not in the provided catalog")
        if phase != "carry" and catalog[reference_id].get("source_demo_id") != demo_id:
            raise ValueError("manipulation phases must use references from this demo")
        if not isinstance(hand_stage, str) or hand_stage not in _HAND_STAGES[phase]:
            raise ValueError(
                f"{phase}: hand_stage must be one of {sorted(_HAND_STAGES[phase])}, got {hand_stage!r}"
            )
        segment = TaskSegment(phase, start, end, reference_id, str(hand_stage))
        metadata = catalog[reference_id]
        if metadata.get("source_demo_id") == demo_id and {"start_s", "end_s"} <= metadata.keys():
            if start < metadata["start_s"] - 1e-8 or end > metadata["end_s"] + 1e-8:
                raise ValueError("segment extends outside its source reference timeline")
        if metadata.get("source_demo_id") == demo_id and "demo_phase" in metadata:
            if not reference_matches_segment(reference_id, metadata, segment, demo_id):
                raise ValueError("selected reference cut does not match the declared demo phase/time")
        segments.append(segment)
        previous_end = end

    spec = TaskSpec(
        TASK_ID, str(phrases[0]).strip(), str(phrases[1]).strip(), str(phrases[2]).strip(),
        dict(predicate_params), int(context.get("spec_version", 1)),
    )
    return CompiledTask(spec, TASK_INSTRUCTION, demo_id, float(duration), tuple(segments))
