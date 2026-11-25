"""Validate model-selected segments against an explicit task and real sources."""
from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import Any, Mapping, Sequence

from .task_definition import TaskDefinition, TaskSpec, hand_commands, nonempty


@dataclass(frozen=True)
class TaskSegment:
    segment_id: str
    phase: str
    start_s: float
    end_s: float
    reference_id: str
    hand_stages: Mapping[str, str]
    execution_profile: str = "tracking"

    @property
    def hand_stage(self) -> str | None:
        """Historical bilateral display value; never broadcasts asymmetric commands."""
        left, right = self.hand_stages["left"], self.hand_stages["right"]
        return left if left == right else None


@dataclass(frozen=True)
class CompiledTask:
    task_spec: TaskSpec
    instruction: str
    demo_id: str | None
    demo_duration_s: float | None
    segments: tuple[TaskSegment, ...]
    definition: TaskDefinition


def reference_matches_segment(reference_id: str, metadata: Mapping[str, Any],
                              segment: TaskSegment, demo_id: str | None = None) -> bool:
    """Match the actual source interval and unique segment identity, not a stage enum."""
    del demo_id  # Sources need not come from a single demonstration.
    if segment.reference_id not in {reference_id, metadata.get("source_reference_id", reference_id)}:
        return False
    if metadata.get("segment_id", segment.segment_id) != segment.segment_id:
        return False
    interval = metadata.get("source_interval_s")
    return (isinstance(interval, (tuple, list)) and len(interval) == 2
            and all(type(value) in (int, float) and math.isfinite(value) for value in interval)
            and abs(interval[0] - segment.start_s) <= 1e-8 and abs(interval[1] - segment.end_s) <= 1e-8)


def _legacy_box_proposal(output: Mapping, definition: TaskDefinition) -> dict:
    """Normalize the explicitly selected historical box proposal at one boundary."""
    if not definition.legacy_box:
        raise ValueError("legacy proposal requires the explicit box compatibility definition")
    allowed = {"status", "task_id", "instruction", "find_phrase", "shelf_phrase", "done_phrase", "predicate_params", "segments"}
    if set(output) - allowed:
        raise ValueError("unsupported legacy box proposal fields")
    result = {key: output[key] for key in ("status", "task_id", "instruction", "segments")}
    result.update(definition_digest=definition.definition_digest,
                  entities={"box": output.get("find_phrase"), "shelf": output.get("shelf_phrase")},
                  completion_phrase=output.get("done_phrase"))
    result["segments"] = []
    for index, segment in enumerate(output["segments"]):
        if not isinstance(segment, Mapping) or set(segment) != {"phase", "start_s", "end_s", "reference_id", "hand_stage"}:
            raise ValueError("legacy segment schema mismatch")
        row = {key: value for key, value in segment.items() if key != "hand_stage"}
        row["segment_id"] = f"legacy_{index}_{segment['phase']}"
        row["hand_stages"] = hand_commands(segment["hand_stage"], definition.hand_modes, legacy_scalar=True)
        result["segments"].append(row)
    return result


def compile_task(output: Mapping[str, Any], context: Mapping[str, Any]) -> CompiledTask:
    """No fixed phase count/order, support admission, or fabricated demo timelines."""
    definition = TaskDefinition.from_public_context(context["task_definition"])
    sparse = definition.control_mode in {1, 2}
    catalog = context.get("reference_catalog")
    if not isinstance(catalog, Mapping) or (not sparse and not catalog):
        raise ValueError("context requires reference metadata keyed by source ID")
    demo_id, duration = context.get("demo_id"), context.get("demo_duration_s")
    if demo_id is not None:
        nonempty(demo_id, "demo_id")
        if type(duration) not in (int, float) or not math.isfinite(duration) or duration <= 0:
            raise ValueError("demo requires finite positive duration")
    elif duration is not None:
        raise ValueError("reference-only compilation has no demo duration")
    if not isinstance(output, Mapping):
        raise ValueError("task compiler proposal must be a mapping")
    if "find_phrase" in output:
        output = _legacy_box_proposal(output, definition)
    required = {"status", "task_id", "definition_digest", "instruction", "segments"}
    optional = {"entities", "completion_phrase", "predicate_params"}
    if not isinstance(output, Mapping) or not required <= set(output) or set(output) - required - optional:
        raise ValueError("task compiler proposal schema mismatch")
    if output["status"] != "proposal":
        raise ValueError("task compiler must return a proposal, not physical success")
    if (output["task_id"], output["definition_digest"], output["instruction"]) != (
            definition.task_id, definition.definition_digest, definition.instruction):
        raise ValueError("task identity or instruction changed")
    entities = output.get("entities", definition.spec.entities)
    if not isinstance(entities, Mapping) or set(entities) != set(definition.spec.entities):
        raise ValueError("compiled grounding phrases must preserve declared entity IDs")
    # Archived models can still emit predicate parameters.  They are recognized at
    # this ingress boundary, discarded, and never alter the semantic definition.
    for field in ("entities", "completion_phrase"):
        if field in output and field not in definition.spec.revision_fields and output[field] != getattr(definition.spec, field):
            raise ValueError(f"task does not permit compiled changes to {field}")
    spec = replace(definition.spec, entities=entities,
                   completion_phrase=output.get("completion_phrase", definition.spec.completion_phrase))
    raw_segments = output["segments"]
    if not isinstance(raw_segments, Sequence) or isinstance(raw_segments, (str, bytes)):
        raise ValueError("segments must be a sequence")
    if sparse:
        if raw_segments:
            raise ValueError("sparse control modes require an empty segments list")
        return CompiledTask(spec, definition.instruction, demo_id, duration, (), definition)
    if not raw_segments:
        raise ValueError("provide at least one actual source segment")
    segments, ids = [], set()
    for raw in raw_segments:
        required_segment = {"segment_id", "phase", "start_s", "end_s", "reference_id", "hand_stages"}
        if not isinstance(raw, Mapping) or not required_segment <= set(raw) or set(raw) - required_segment - {"execution_profile"}:
            raise ValueError("segment schema mismatch")
        segment_id = nonempty(raw["segment_id"], "segment_id")
        if segment_id in ids:
            raise ValueError("segment IDs must be unique even when labels repeat")
        ids.add(segment_id)
        phase = nonempty(raw["phase"], "segment label")
        source_id = nonempty(raw["reference_id"], "source reference ID")
        if source_id not in catalog:
            raise ValueError("segment source is not bound to the selected task")
        start, end = raw["start_s"], raw["end_s"]
        source = catalog[source_id]
        if not isinstance(source, Mapping):
            raise ValueError("invalid source metadata")
        values = (start, end, source.get("start_s"), source.get("end_s"))
        if any(type(value) not in (int, float) or not math.isfinite(value) for value in values):
            raise ValueError("segment and source times must be finite")
        if start < source["start_s"] - 1e-9 or end > source["end_s"] + 1e-9 or end <= start:
            raise ValueError("segment extends outside the actual source interval")
        # A nonempty interval must contain a real sample, not just lie between two.
        first_index = math.ceil((start - source["start_s"]) * 50 - 1e-8)
        if source["start_s"] + first_index / 50 >= end - 1e-9:
            raise ValueError("segment contains no actual 50 Hz source frame")
        profile = raw.get("execution_profile", definition.execution.get("phase_profiles", {}).get(phase, "tracking"))
        definition.profile_name(phase, profile)
        segments.append(TaskSegment(segment_id, phase, float(start), float(end), source_id,
                                    hand_commands(raw["hand_stages"], definition.hand_modes), profile))
    return CompiledTask(spec, definition.instruction, demo_id, duration, tuple(segments), definition)
