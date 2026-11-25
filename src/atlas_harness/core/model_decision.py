"""Structured model decisions and capture-bound judgments, not a task planner."""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Mapping, Sequence

from .session import Evidence
from .task_definition import TaskDefinition, freeze, hand_commands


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
    task_id: str = ""
    definition_digest: str = ""

    def __post_init__(self) -> None:
        for name in ("episode_id", "attempt_id", "spec_version"):
            _integer(getattr(self, name), name)
        if self.spec_version < 1:
            raise ValueError("spec_version must be positive")
        if bool(self.task_id) != bool(self.definition_digest):
            raise ValueError("task identity requires both task_id and definition_digest")
        if self.task_id and (not self.task_id.strip() or not self.definition_digest.strip()):
            raise ValueError("task identity values must be nonempty strings")

    def validate(self, output: Mapping[str, Any]) -> None:
        for name in ("episode_id", "attempt_id", "spec_version"):
            if _integer(output.get(name), name) != getattr(self, name):
                raise ValueError(f"stale or mismatched {name}")
        if self.task_id:
            if output.get("task_id") != self.task_id or output.get("definition_digest") != self.definition_digest:
                raise ValueError("stale or mismatched task identity")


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


def _identity_fields(context: DecisionContext) -> set[str]:
    return {"episode_id", "attempt_id", "spec_version", *( {"task_id", "definition_digest"} if context.task_id else set())}


@dataclass(frozen=True)
class ModelReview:
    context: DecisionContext
    evidence: tuple[Evidence, ...]


def parse_review(output: Mapping[str, Any], frames: Sequence[FrameSource], context: DecisionContext,
                 definition: TaskDefinition) -> ModelReview:
    """Parse declared task predicates and entity associations from supplied captures."""
    expected = {"status", "frames", *_identity_fields(context)}
    if not isinstance(output, Mapping) or set(output) != expected:
        raise ValueError("review schema mismatch")
    context.validate(output)
    if output["status"] not in {"proposal", "unknown"}:
        raise ValueError("review must propose observations, not declare execution success")
    sources, rows = _sources(frames, context), output["frames"]
    if not isinstance(rows, (list, tuple)) or len(rows) > len(frames):
        raise ValueError("review rows must fit the supplied captures")
    evidence, seen, previous_time = [], set(), -1.0
    allowed_predicates, entities = set(definition.spec.predicates), set(definition.spec.entities)
    for row in rows:
        if not isinstance(row, Mapping) or set(row) != {"frame_id", "timestamp_s", "predicates", "associations"}:
            raise ValueError("review frame schema mismatch")
        frame_id = _integer(row["frame_id"], "frame_id")
        if frame_id in seen or frame_id not in sources:
            raise ValueError("review cites duplicate or unavailable capture")
        source, timestamp = sources[frame_id], _time(row["timestamp_s"])
        if abs(timestamp - source.timestamp_s) > 1e-9 or timestamp <= previous_time:
            raise ValueError("review capture times must match the ordered source sequence")
        predicates, associations = row["predicates"], row["associations"]
        if not isinstance(predicates, Mapping) or set(predicates) - allowed_predicates:
            raise ValueError("unsupported model observation predicate")
        if any(value is not None and type(value) is not bool for value in predicates.values()):
            raise ValueError("predicates must be true, false or null (unknown)")
        if output["status"] == "unknown" and any(value is not None for value in predicates.values()):
            raise ValueError("unknown review cannot grant predicates")
        if not isinstance(associations, Mapping) or set(associations) != entities:
            raise ValueError("associations must cover exactly the declared entities")
        if any(value is not None and (not isinstance(value, str) or not value.strip()) for value in associations.values()):
            raise ValueError("entity association must be a nonempty model ID or null")
        for predicate, value in predicates.items():
            dependencies = definition.spec.predicates[predicate].get("entities", ())
            if value is not None and any(associations[name] is None for name in dependencies):
                raise ValueError("predicate requires associations for its declared entities")
        seen.add(frame_id)
        previous_time = timestamp
        evidence.append(Evidence(
            f"model:{context.task_id}:{context.definition_digest}:{context.episode_id}:{context.attempt_id}:{context.spec_version}:{frame_id}",
            "model_review", source.timestamp_s, context.spec_version, context.attempt_id,
            {"episode_id": context.episode_id, "task_id": context.task_id,
             "definition_digest": context.definition_digest, "predicates": dict(predicates),
             "associations": dict(associations), "source_frame_ids": (frame_id,),
             "source_frame_timestamps_s": (source.timestamp_s,)},
            task_id=context.task_id, definition_digest=context.definition_digest,
        ))
    return ModelReview(context, tuple(evidence))


@dataclass(frozen=True)
class ModelAction:
    kind: str
    stage: str
    reference_id: str | None
    hand_stages: Mapping[str, str]
    attempt_kind: str | None
    reason: str
    execution_profile: str | None = None
    tcp_offset_local: tuple[tuple[float, ...], ...] | None = None
    world_targets: Mapping[str, Mapping[str, tuple[float, ...]]] | None = None
    duration_s: float | None = None

    @property
    def hand_stage(self) -> str:
        """Compatibility view for legacy two-hand-equal callers."""
        left, right = self.hand_stages["left"], self.hand_stages["right"]
        if left != right:
            raise ValueError("legacy scalar hand_stage requested for asymmetric command")
        return left


@dataclass(frozen=True)
class ModelDecision:
    context: DecisionContext
    source_frame_ids: tuple[int, ...]
    action: ModelAction


def _world_targets(value: Any, control_mode: int) -> Mapping[str, Mapping[str, tuple[float, ...]]]:
    """Validate immutable sparse world-Z-up pose commands at the model boundary."""
    if not isinstance(value, Mapping) or not value:
        raise ValueError("world_targets must be a nonempty mapping")
    allowed = {"left_tcp", "right_tcp"}
    if control_mode == 2:
        allowed.add("pelvis")
    if set(value) - allowed:
        raise ValueError(f"world_targets names must be a subset of {sorted(allowed)}")
    parsed: dict[str, dict[str, tuple[float, ...]]] = {}
    for name, pose in value.items():
        if not isinstance(pose, Mapping) or "position_m" not in pose or set(pose) - {"position_m", "quaternion_wxyz"}:
            raise ValueError("each world target requires position_m and optional quaternion_wxyz")
        position = pose["position_m"]
        if (not isinstance(position, (list, tuple)) or len(position) != 3
                or any(type(item) not in {int, float} or not math.isfinite(item) for item in position)):
            raise ValueError("world target position_m must be a finite length-3 vector")
        target = {"position_m": tuple(float(item) for item in position)}
        if "quaternion_wxyz" in pose:
            quaternion = pose["quaternion_wxyz"]
            if (not isinstance(quaternion, (list, tuple)) or len(quaternion) != 4
                    or any(type(item) not in {int, float} or not math.isfinite(item) for item in quaternion)):
                raise ValueError("world target quaternion_wxyz must be a finite length-4 vector")
            norm = math.hypot(*(float(item) for item in quaternion))
            if not math.isfinite(norm) or norm <= 1e-12:
                raise ValueError("world target quaternion_wxyz must have nonzero finite norm")
            normalized = tuple(float(item) / norm for item in quaternion)
            target["quaternion_wxyz"] = tuple(-item for item in normalized) if normalized[0] < 0 else normalized
        parsed[name] = target
    return freeze(parsed)


def parse_decision(output: Mapping[str, Any], frames: Sequence[FrameSource], context: DecisionContext,
                   definition: TaskDefinition) -> ModelDecision:
    expected = {"status", "source_frame_ids", "action", *_identity_fields(context)}
    if not isinstance(output, Mapping) or set(output) != expected:
        raise ValueError("planner schema mismatch")
    context.validate(output)
    if output["status"] != "proposal":
        raise ValueError("planner must return a proposal")
    sources, ids = _sources(frames, context), output["source_frame_ids"]
    if not isinstance(ids, (list, tuple)) or not ids or len(ids) > len(frames):
        raise ValueError("planner must cite supplied captures")
    ids = tuple(_integer(value, "frame_id") for value in ids)
    if len(set(ids)) != len(ids) or any(value not in sources for value in ids):
        raise ValueError("planner cites duplicate or unavailable captures")
    raw = output["action"]
    required = {"kind", "stage", "reference_id", "hand_stages", "attempt_kind", "reason"}
    optional = {"execution_profile", "tcp_offset_local", "world_targets", "duration_s"}
    if not isinstance(raw, Mapping) or not required <= set(raw) or set(raw) - required - optional:
        # Explicit legacy ingress only for migrated box definitions.
        if not definition.legacy_box or not isinstance(raw, Mapping) or "hand_stage" not in raw:
            raise ValueError("action schema mismatch")
        raw = {**raw, "hand_stages": raw["hand_stage"]}
        raw.pop("hand_stage")
    kind = raw["kind"]
    if kind not in {"execute", "observe", "revise", "retry", "finish", "abort"}:
        raise ValueError("unsupported action")
    if not isinstance(raw["stage"], str) or not raw["stage"].strip():
        raise ValueError("stage must be a nonempty descriptive label")
    hands = hand_commands(raw["hand_stages"], definition.hand_modes, legacy_scalar=definition.legacy_box)
    reference_id = raw["reference_id"]
    sparse = definition.control_mode in {1, 2}
    if not sparse and (kind == "execute" or (kind == "observe" and reference_id is not None)):
        if not isinstance(reference_id, str) or not reference_id.strip():
            raise ValueError("selected reference ID must be a nonempty string")
    elif reference_id is not None:
        if sparse:
            raise ValueError("sparse control actions require reference_id=null")
        raise ValueError("only execute or observe may select a reference")
    attempt_kind = raw["attempt_kind"]
    if kind == "retry":
        if not isinstance(attempt_kind, str) or not attempt_kind.strip():
            raise ValueError("retry requires its next attempt kind")
    elif attempt_kind is not None:
        raise ValueError("attempt_kind is only used at retry boundaries")
    if not isinstance(raw["reason"], str) or not raw["reason"].strip():
        raise ValueError("action requires a nonempty reason")
    profile = raw.get("execution_profile")
    if profile is not None:
        if kind not in {"execute", "observe"} or not isinstance(profile, str):
            raise ValueError("execution_profile requires execute or observe")
        definition.profile_name(raw["stage"], profile)
    offset = raw.get("tcp_offset_local")
    if offset is not None:
        if kind not in {"execute", "observe"} or not isinstance(offset, (list, tuple)) or len(offset) != 2:
            raise ValueError("TCP offset requires execute or observe with a left/right [2,3] array")
        for row in offset:
            if (not isinstance(row, (list, tuple)) or len(row) != 3
                    or any(type(value) not in {int, float} or not math.isfinite(value) for value in row)):
                raise ValueError("each root-local TCP edit must be finite")
        offset = tuple(tuple(float(value) for value in row) for row in offset)
    targets_raw = raw.get("world_targets")
    duration_raw = raw.get("duration_s")
    if not sparse and (targets_raw is not None or duration_raw is not None):
        raise ValueError("world_targets and duration_s require sparse control mode")
    if sparse:
        if reference_id is not None:
            raise ValueError("sparse control actions require reference_id=null")
        if offset is not None:
            raise ValueError("sparse world targets cannot mix tcp_offset_local")
        if targets_raw is not None and kind not in {"execute", "observe"}:
            raise ValueError("world_targets require execute or observe")
        if kind == "execute" and targets_raw is None:
            raise ValueError("sparse execute requires nonempty world_targets")
    targets = None if targets_raw is None else _world_targets(targets_raw, definition.control_mode)
    if duration_raw is not None:
        if targets is None:
            raise ValueError("duration_s requires world_targets")
        if (isinstance(duration_raw, bool) or not isinstance(duration_raw, (int, float))
                or not math.isfinite(duration_raw) or duration_raw <= 0):
            raise ValueError("duration_s must be finite and positive")
        duration = float(duration_raw)
    else:
        duration = None
    return ModelDecision(context, ids, ModelAction(kind, raw["stage"], reference_id, hands,
        attempt_kind, raw["reason"], profile, offset, targets, duration))
