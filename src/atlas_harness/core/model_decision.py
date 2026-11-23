"""Structured model decisions and capture-bound judgments, not a task planner."""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Mapping, Sequence

from .outcome import OutcomeEvaluator
from .session import Evidence
from .task_executor import Stage

PREDICATES = frozenset({
    *(name for stage in ("VERIFY_GRASP", "VERIFY_SUPPORT", "VERIFY_DONE")
      for name in OutcomeEvaluator.required_for_stage(stage)),
    "object_released", "carry_slip",
})


def _integer(value: Any, name: str) -> int:
    if type(value) is not int or value < 0:
        raise ValueError(f"{name} must be a nonnegative integer")
    return value


def _time(value: Any) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
        raise ValueError("capture time must be finite and nonnegative")
    return float(value)


@dataclass(frozen=True)
class DecisionContext:
    episode_id: int
    attempt_id: int
    spec_version: int

    def __post_init__(self) -> None:
        for name, value in vars(self).items():
            _integer(value, name)
        if self.spec_version < 1:
            raise ValueError("spec_version must be positive")

    def validate(self, output: Mapping[str, Any]) -> None:
        for name, value in vars(self).items():
            if _integer(output.get(name), name) != value:
                raise ValueError(f"stale or mismatched {name}")


@dataclass(frozen=True)
class FrameSource:
    frame_id: int
    timestamp_s: float
    context: DecisionContext

    def __post_init__(self) -> None:
        _integer(self.frame_id, "frame_id")
        _time(self.timestamp_s)


def _sources(frames: Sequence[FrameSource], context: DecisionContext) -> dict[int, FrameSource]:
    result = {}
    for frame in frames:
        if frame.context != context or frame.frame_id in result:
            raise ValueError("duplicate or cross-context input capture")
        result[frame.frame_id] = frame
    return result


@dataclass(frozen=True)
class ModelReview:
    context: DecisionContext
    evidence: tuple[Evidence, ...]


def parse_review(output: Mapping[str, Any], frames: Sequence[FrameSource], context: DecisionContext) -> ModelReview:
    """Accept explicit per-capture model labels; never synthesize repeated labels.

    Temporal predicates describe the model's reading of that frame within the
    supplied sequence. One review with one labelled frame remains one observation.
    """
    if not isinstance(output, Mapping) or set(output) != {
        "status", "episode_id", "attempt_id", "spec_version", "frames",
    }:
        raise ValueError("review schema mismatch")
    context.validate(output)
    if output["status"] not in {"proposal", "unknown"}:
        raise ValueError("review must propose observations, not declare execution success")
    sources = _sources(frames, context)
    rows = output["frames"]
    if not isinstance(rows, (list, tuple)) or len(rows) > len(frames):
        raise ValueError("review rows must fit the supplied captures")
    evidence = []
    previous_time = -1.0
    seen = set()
    for row in rows:
        if not isinstance(row, Mapping) or set(row) != {"frame_id", "timestamp_s", "predicates", "associations"}:
            raise ValueError("review frame schema mismatch")
        frame_id = _integer(row["frame_id"], "frame_id")
        if frame_id in seen or frame_id not in sources:
            raise ValueError("review cites duplicate or unavailable capture")
        source = sources[frame_id]
        timestamp = _time(row["timestamp_s"])
        if abs(timestamp - source.timestamp_s) > 1e-9 or timestamp <= previous_time:
            raise ValueError("review capture times must match the ordered source sequence")
        predicates, associations = row["predicates"], row["associations"]
        if not isinstance(predicates, Mapping) or set(predicates) - PREDICATES:
            raise ValueError("unsupported model observation predicate")
        if any(value is not None and type(value) is not bool for value in predicates.values()):
            raise ValueError("predicates must be true, false or null (unknown)")
        if output["status"] == "unknown" and any(value is not None for value in predicates.values()):
            raise ValueError("unknown review cannot grant predicates")
        if not isinstance(associations, Mapping) or set(associations) != {"box", "shelf"}:
            raise ValueError("explicit box and shelf associations are required")
        if any(value is not None and (not isinstance(value, str) or not value.strip())
               for value in associations.values()):
            raise ValueError("entity association must be a nonempty model ID or null")
        # A model cannot assert an identified object's state while declining its
        # identity. This is provenance validation, not geometric association.
        if associations["box"] is None and any(value is not None for value in predicates.values()):
            raise ValueError("object predicates require model box association")
        support = {"box_near_support", "support_contact", "box_on_support"}
        if associations["shelf"] is None and any(predicates.get(name) is not None for name in support):
            raise ValueError("support predicates require model shelf association")
        seen.add(frame_id)
        previous_time = timestamp
        evidence.append(Evidence(
            f"model:{context.episode_id}:{context.attempt_id}:{context.spec_version}:{frame_id}",
            "model_review", source.timestamp_s, context.spec_version, context.attempt_id,
            {"episode_id": context.episode_id, "predicates": dict(predicates),
             "associations": dict(associations), "source_frame_ids": (frame_id,),
             "source_frame_timestamps_s": (source.timestamp_s,)},
        ))
    return ModelReview(context, tuple(evidence))


@dataclass(frozen=True)
class ModelAction:
    kind: str
    stage: Stage
    reference_id: str | None
    hand_stage: str
    attempt_kind: str | None
    reason: str
    tcp_offset_local: tuple[tuple[float, ...], ...] | None = None


@dataclass(frozen=True)
class ModelDecision:
    context: DecisionContext
    source_frame_ids: tuple[int, ...]
    action: ModelAction


def parse_decision(output: Mapping[str, Any], frames: Sequence[FrameSource], context: DecisionContext) -> ModelDecision:
    if not isinstance(output, Mapping) or set(output) != {
        "status", "episode_id", "attempt_id", "spec_version", "source_frame_ids", "action",
    }:
        raise ValueError("planner schema mismatch")
    context.validate(output)
    if output["status"] != "proposal":
        raise ValueError("planner must return a proposal")
    sources = _sources(frames, context)
    ids = output["source_frame_ids"]
    if not isinstance(ids, (list, tuple)) or not ids or len(ids) > len(frames):
        raise ValueError("planner must cite supplied captures")
    ids = tuple(_integer(value, "frame_id") for value in ids)
    if len(set(ids)) != len(ids) or any(value not in sources for value in ids):
        raise ValueError("planner cites duplicate or unavailable captures")
    raw = output["action"]
    required = {"kind", "stage", "reference_id", "hand_stage", "attempt_kind", "reason"}
    if not isinstance(raw, Mapping) or not required <= set(raw) or set(raw) - required - {"tcp_offset_local"}:
        raise ValueError("action schema mismatch")
    if raw["kind"] not in {"execute", "observe", "revise", "retry", "finish", "abort"}:
        raise ValueError("unsupported action")
    stage = Stage(raw["stage"])
    if raw["hand_stage"] not in {"open", "preshape", "close", "carry", "release"}:
        raise ValueError("unsupported hand command")
    reference_id = raw["reference_id"]
    if raw["kind"] == "execute":
        if not isinstance(reference_id, str) or not reference_id.strip():
            raise ValueError("execution requires a nonempty reference ID")
    elif reference_id is not None:
        raise ValueError("only execute may select a reference")
    if raw["kind"] == "retry":
        if raw["attempt_kind"] not in {"pickup", "place", "recovery"}:
            raise ValueError("retry requires its next attempt kind")
    elif raw["attempt_kind"] is not None:
        raise ValueError("attempt_kind is only used at retry boundaries")
    if not isinstance(raw["reason"], str) or not raw["reason"].strip():
        raise ValueError("action requires a nonempty reason")
    offset = raw.get("tcp_offset_local")
    if offset is not None:
        if raw["kind"] != "execute" or not isinstance(offset, (list, tuple)) or len(offset) != 2:
            raise ValueError("TCP offset is an execute-only left/right [2,3] array")
        for row in offset:
            if (not isinstance(row, (list, tuple)) or len(row) != 3
                    or any(type(value) not in {int, float} or not math.isfinite(value) for value in row)
                    or math.sqrt(sum(value * value for value in row)) > .15 + 1e-9):
                raise ValueError("each root-local TCP edit must be finite and at most 0.15 m")
        offset = tuple(tuple(float(value) for value in row) for row in offset)
    return ModelDecision(context, ids, ModelAction(raw["kind"], stage, reference_id,
                                                  raw["hand_stage"], raw["attempt_kind"], raw["reason"], offset))
