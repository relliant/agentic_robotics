"""Task-owned public semantics, independent of scene state and execution order."""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Any, Mapping


class FrozenDict(dict):
    """JSON/pickle-compatible immutable mapping for spawned task workers."""

    def _immutable(self, *args, **kwargs):
        raise TypeError("task definitions are immutable")

    __setitem__ = __delitem__ = clear = pop = popitem = setdefault = update = __ior__ = _immutable

    def __reduce__(self):
        return FrozenDict, (dict(self),)

    def __deepcopy__(self, memo):
        return self


def freeze(value):
    if isinstance(value, Mapping):
        return FrozenDict({key: freeze(item) for key, item in value.items()})
    if isinstance(value, (list, tuple)):
        return tuple(freeze(item) for item in value)
    return value


def public_copy(value):
    if isinstance(value, Mapping):
        return {key: public_copy(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [public_copy(item) for item in value]
    return value


def nonempty(value, name: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} must be a nonempty string")
    return value


def hand_commands(value, modes: Mapping[str, Any], *, legacy_scalar: bool = False) -> FrozenDict:
    if legacy_scalar and isinstance(value, str):
        value = {side: value for side in ("left", "right")}
    if not isinstance(value, Mapping) or set(value) != {"left", "right"}:
        raise ValueError("hand_stages must name left and right")
    for side, mode in value.items():
        if not isinstance(mode, str) or mode not in modes[side]:
            raise ValueError(f"unsupported {side} semantic hand mode: {mode!r}")
    return freeze(value)


def validate_outcome_parameters(outcomes: Mapping, parameters: Mapping) -> FrozenDict:
    if not isinstance(parameters, Mapping) or set(parameters) - set(outcomes):
        raise ValueError("unknown outcome parameter group")
    result = {}
    for name, values in parameters.items():
        if not isinstance(values, Mapping) or set(values) - {"required", "min_frames", "min_span_s", "stable_s"}:
            raise ValueError(f"invalid outcome parameters: {name}")
        declaration = outcomes[name]
        required = values.get("required", declaration.get("required", ()))
        if not isinstance(required, (tuple, list)) or set(required) != set(declaration.get("required", ())):
            raise ValueError("outcome parameters cannot replace declared requirements")
        row = dict(values, required=tuple(required))
        for key in ("min_frames", "min_span_s", "stable_s"):
            if key not in values:
                continue
            value = values[key]
            if (type(value) not in {int, float} or not math.isfinite(value)
                    or value < declaration.get(key, 0)
                    or (key == "min_frames" and (type(value) is not int or value < 1))):
                raise ValueError(f"invalid {name}.{key}")
        result[name] = row
    return freeze(result)


@dataclass(frozen=True)
class TaskSpec:
    task_id: str
    definition_digest: str
    entities: Mapping[str, str]
    completion_phrase: str
    predicates: Mapping[str, Any]
    outcomes: Mapping[str, Any]
    predicate_params: Mapping[str, Any] = field(default_factory=dict)
    revision_fields: tuple[str, ...] = ()
    version: int = 1

    def __post_init__(self):
        nonempty(self.task_id, "task_id")
        nonempty(self.definition_digest, "definition_digest")
        nonempty(self.completion_phrase, "completion_phrase")
        if type(self.version) is not int or self.version < 1:
            raise ValueError("spec version must be a positive integer")
        if any(not isinstance(value, Mapping) for value in (self.entities, self.predicates, self.outcomes)):
            raise ValueError("entities, predicates and outcomes must be mappings")
        if not isinstance(self.revision_fields, (list, tuple)):
            raise ValueError("revision_fields must be a list")
        for name, phrase in self.entities.items():
            nonempty(name, "entity ID")
            nonempty(phrase, "grounding phrase")
        for name, declaration in self.predicates.items():
            nonempty(name, "predicate ID")
            if not isinstance(declaration, Mapping) or set(declaration) - {"description", "entities"}:
                raise ValueError("predicate declarations need description and optional entity dependencies")
            nonempty(declaration.get("description"), "predicate description")
            dependencies = declaration.get("entities", ())
            if not isinstance(dependencies, (list, tuple)) or any(not isinstance(name, str) for name in dependencies):
                raise ValueError("predicate entities must be a list of declared IDs")
            if set(dependencies) - set(self.entities):
                raise ValueError("predicate names an undeclared entity")
        for name, declaration in self.outcomes.items():
            nonempty(name, "outcome ID")
            if not isinstance(declaration, Mapping) or set(declaration) - {
                    "required", "min_frames", "min_span_s", "stable_s", "stable_predicates"}:
                raise ValueError("unsupported outcome declaration")
            required = declaration.get("required", ())
            if not isinstance(required, (list, tuple)) or set(required) - set(self.predicates):
                raise ValueError("outcome requires undeclared predicates")
            stable = declaration.get("stable_predicates", ())
            if not isinstance(stable, (list, tuple)) or set(stable) - set(required):
                raise ValueError("stable predicates must be part of the outcome")
            for key in ("min_frames", "min_span_s", "stable_s"):
                if key in declaration:
                    value = declaration[key]
                    if (type(value) not in {int, float} or not math.isfinite(value) or value < 0
                            or (key == "min_frames" and (type(value) is not int or value < 1))):
                        raise ValueError("invalid outcome observation requirement")
        if set(self.revision_fields) - {"entities", "completion_phrase", "predicate_params"}:
            raise ValueError("revision cannot change task identity or execution capabilities")
        for key in ("entities", "predicates", "outcomes"):
            object.__setattr__(self, key, freeze(getattr(self, key)))
        object.__setattr__(self, "predicate_params", validate_outcome_parameters(self.outcomes, self.predicate_params))
        object.__setattr__(self, "revision_fields", tuple(self.revision_fields))

    def public_context(self) -> dict:
        return {key: public_copy(getattr(self, key)) for key in (
            "task_id", "definition_digest", "entities", "completion_phrase", "predicates",
            "outcomes", "predicate_params", "revision_fields", "version")}


@dataclass(frozen=True)
class TaskDefinition:
    task_id: str
    definition_digest: str
    instruction: str
    spec: TaskSpec
    hand_modes: Mapping[str, Any]
    execution: Mapping[str, Any]
    objectives: tuple[str, ...] = ()
    legacy_box: bool = False

    def __post_init__(self):
        nonempty(self.instruction, "instruction")
        if (self.task_id, self.definition_digest) != (self.spec.task_id, self.spec.definition_digest):
            raise ValueError("definition and specification identity differ")
        if set(self.hand_modes) != {"left", "right"}:
            raise ValueError("current robot requires two named hand capability sets")
        for modes in self.hand_modes.values():
            if not isinstance(modes, (tuple, list)) or not modes or len(set(modes)) != len(modes):
                raise ValueError("hand modes must be unique nonempty lists")
            for mode in modes:
                nonempty(mode, "hand mode")
        execution = dict(self.execution)
        allowed = {"initial_stage", "initial_hand_stages", "default_attempt_kind", "profiles",
                   "stage_profiles", "phase_profiles", "attempt_outcomes", "learning_attempt_kinds",
                   "completion_outcome", "auxiliary_holds"}
        if set(execution) - allowed:
            raise ValueError("unsupported execution configuration")
        nonempty(execution.get("initial_stage"), "initial stage")
        nonempty(execution.get("default_attempt_kind"), "default attempt kind")
        execution["initial_hand_stages"] = hand_commands(execution.get("initial_hand_stages"), self.hand_modes)
        profiles = execution.get("profiles", {})
        if not isinstance(profiles, Mapping) or "tracking" not in profiles:
            raise ValueError("execution profiles must declare tracking")
        for name, profile in profiles.items():
            nonempty(name, "profile ID")
            if not isinstance(profile, Mapping) or set(profile) - {"adaptation", "release_bias_ticks"}:
                raise ValueError("unsupported execution profile")
            if type(profile.get("adaptation", False)) is not bool:
                raise ValueError("adaptation must be boolean")
            ticks = profile.get("release_bias_ticks")
            if ticks is not None and (type(ticks) is not int or ticks < 1):
                raise ValueError("bias release duration must be a positive integer")
        if profiles["tracking"].get("adaptation", False):
            raise ValueError("ordinary tracking cannot enable residual adaptation")
        for key in ("stage_profiles", "phase_profiles"):
            values = execution.get(key, {})
            if not isinstance(values, Mapping) or set(values.values()) - set(profiles):
                raise ValueError("profile mapping names an unavailable execution profile")
            for label, profile in values.items():
                nonempty(label, "profile label")
                nonempty(profile, "profile ID")
        outcomes = execution.get("attempt_outcomes", {})
        if not isinstance(outcomes, Mapping) or set(outcomes.values()) - set(self.spec.outcomes):
            raise ValueError("attempt outcome must be declared")
        for label in outcomes:
            nonempty(label, "attempt kind")
        kinds = execution.get("learning_attempt_kinds", ())
        if (not isinstance(kinds, (list, tuple))
                or any(not isinstance(kind, str) or not kind.strip() for kind in kinds)
                or len(set(kinds)) != len(kinds)):
            raise ValueError("learning attempt kinds must be unique descriptive labels")
        holds = execution.get("auxiliary_holds", ())
        if not isinstance(holds, (list, tuple)):
            raise ValueError("auxiliary holds must be a list")
        suffixes = set()
        for hold in holds:
            if not isinstance(hold, Mapping) or set(hold) != {"suffix", "stage"}:
                raise ValueError("auxiliary holds require only a suffix and stage label")
            suffix = nonempty(hold["suffix"], "hold suffix")
            nonempty(hold["stage"], "hold stage")
            if suffix in suffixes:
                raise ValueError("duplicate auxiliary hold suffix")
            suffixes.add(suffix)
        if type(self.legacy_box) is not bool or not isinstance(self.objectives, (list, tuple)):
            raise ValueError("legacy_box must be boolean and objectives a list")
        completion = execution.get("completion_outcome")
        if completion is not None and completion not in self.spec.outcomes:
            raise ValueError("completion outcome must be declared")
        for objective in self.objectives:
            nonempty(objective, "objective")
        object.__setattr__(self, "hand_modes", freeze(self.hand_modes))
        object.__setattr__(self, "execution", freeze(execution))
        object.__setattr__(self, "objectives", tuple(self.objectives))

    def profile_name(self, stage: str, requested: str | None = None) -> str:
        name = requested if requested is not None else self.execution.get("stage_profiles", {}).get(stage, "tracking")
        if name not in self.execution["profiles"]:
            raise ValueError("unknown execution profile")
        return name

    def public_context(self) -> dict:
        return {"task_id": self.task_id, "definition_digest": self.definition_digest,
                "instruction": self.instruction, "task_spec": self.spec.public_context(),
                "hand_modes": public_copy(self.hand_modes), "execution": public_copy(self.execution),
                "objectives": list(self.objectives), "legacy_box": self.legacy_box}

    @classmethod
    def from_public_context(cls, value: Mapping) -> "TaskDefinition":
        required = {"task_id", "definition_digest", "instruction", "task_spec", "hand_modes",
                    "execution", "objectives", "legacy_box"}
        if not isinstance(value, Mapping) or set(value) != required:
            raise ValueError("public task definition schema mismatch")
        return cls(value["task_id"], value["definition_digest"], value["instruction"],
                   TaskSpec(**value["task_spec"]), value["hand_modes"], value["execution"],
                   tuple(value["objectives"]), value["legacy_box"])
