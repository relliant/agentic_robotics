"""Conservative three-valued task-declared outcomes over observed evidence."""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Any, Iterable, Mapping

from .task_definition import TaskDefinition, TaskSpec


class Truth(str, Enum):
    TRUE = "true"
    FALSE = "false"
    UNKNOWN = "unknown"


@dataclass(frozen=True)
class OutcomeAssessment:
    result: Truth
    reason: str
    evidence_ids: tuple[str, ...] = ()
    contradictions: tuple[str, ...] = ()


def _truth(value: Any) -> Truth:
    if isinstance(value, Truth):
        return value
    if value is True:
        return Truth.TRUE
    if value is False:
        return Truth.FALSE
    return Truth.UNKNOWN


class OutcomeEvaluator:
    """Evaluate task-declared observation requirements without semantic gates."""

    def __init__(self, definition: TaskDefinition | TaskSpec | None = None):
        self.definition = definition

    def assess(self, outcome: str, evidence: Iterable[Any], *, definition: TaskDefinition | TaskSpec | None = None,
               parameters: Mapping[str, Any] | None = None) -> OutcomeAssessment:
        declared = definition or self.definition
        if declared is None:
            raise ValueError("outcome evaluation requires a task definition")
        spec = declared.spec if isinstance(declared, TaskDefinition) else declared
        if outcome not in spec.outcomes:
            raise ValueError(f"unknown task outcome: {outcome}")
        declaration = spec.outcomes[outcome]
        params = dict(spec.predicate_params.get(outcome, {}))
        if parameters is not None:
            params.update(parameters)
        required = tuple(params.get("required", declaration.get("required", ())))
        min_frames = int(params.get("min_frames", declaration.get("min_frames", 1)))
        min_span = float(params.get("min_span_s", declaration.get("min_span_s", 0.0)))
        stable_span = float(params.get("stable_s", declaration.get("stable_s", 0.0)))
        stable = set(declaration.get("stable_predicates", ()))
        valid_items = self.valid_evidence(evidence)
        observed: dict[str, list[tuple[Truth, str]]] = {}
        for item in valid_items:
            for key, value in item.payload.get("predicates", {}).items():
                observed.setdefault(str(key), []).append((_truth(value), item.evidence_id))
        if not required:
            return OutcomeAssessment(Truth.UNKNOWN, "no predicates declared")
        ids, unknown, contradictions = [], [], []
        for name in required:
            values = observed.get(name, [])
            states = {state for state, _ in values}
            ids.extend(eid for _, eid in values if eid)
            if Truth.FALSE in states:
                if Truth.TRUE in states:
                    contradictions.append(name)
                else:
                    return OutcomeAssessment(Truth.FALSE, f"predicate false: {name}", tuple(dict.fromkeys(ids)))
            true_items = [item for item in valid_items if _truth(item.payload.get("predicates", {}).get(name)) is Truth.TRUE]
            times = [float(item.timestamp_s) for item in true_items]
            span = max(min_span, stable_span if name in stable else 0.0)
            if Truth.TRUE not in states or Truth.UNKNOWN in states or len(true_items) < min_frames or (max(times) - min(times) if times else 0.0) + 1e-9 < span:
                unknown.append(name)
        if contradictions:
            return OutcomeAssessment(Truth.UNKNOWN, "contradictory observations", tuple(dict.fromkeys(ids)), tuple(contradictions))
        if unknown:
            return OutcomeAssessment(Truth.UNKNOWN, "missing or unknown: " + ", ".join(unknown), tuple(dict.fromkeys(ids)))
        return OutcomeAssessment(Truth.TRUE, "all required predicates observed", tuple(dict.fromkeys(ids)))

    @staticmethod
    def valid_evidence(evidence: Iterable[Any]) -> tuple[Any, ...]:
        valid, seen_ids = [], set()
        for item in evidence:
            evidence_id, timestamp, payload = getattr(item, "evidence_id", None), getattr(item, "timestamp_s", None), getattr(item, "payload", None)
            if (getattr(item, "error", None) or not isinstance(evidence_id, str) or not evidence_id.strip()
                    or evidence_id in seen_ids or isinstance(timestamp, bool) or not isinstance(timestamp, (int, float))
                    or not math.isfinite(timestamp) or not isinstance(payload, Mapping) or not isinstance(payload.get("predicates", {}), Mapping)):
                continue
            seen_ids.add(evidence_id)
            valid.append(item)
        return tuple(valid)
