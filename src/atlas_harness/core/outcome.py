"""Conservative three-valued outcome predicates over observed evidence."""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Any, Iterable, Mapping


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
    """Evaluates immutable physical predicate floors over temporal evidence."""

    _MIN_FRAMES = 2
    _MIN_SPAN_S = 0.02
    _DONE_MIN_SPAN_S = 0.10

    def __init__(self, *, min_frames: int = 2, min_span_s: float = 0.02, done_min_span_s: float = 0.10):
        if (type(min_frames) is not int or not math.isfinite(min_span_s) or not math.isfinite(done_min_span_s)
                or min_frames < self._MIN_FRAMES or min_span_s < self._MIN_SPAN_S or done_min_span_s < self._DONE_MIN_SPAN_S):
            raise ValueError("temporal requirements cannot weaken physical floors")
        self.min_frames = min_frames
        self.min_span_s = min_span_s
        self.done_min_span_s = done_min_span_s

    def assess(
        self,
        stage: str,
        evidence: Iterable[Any],
        predicates: Mapping[str, Any] | None = None,
    ) -> OutcomeAssessment:
        params = self.validate_parameters(stage, predicates or {})
        min_frames = max(self.min_frames, params.get("min_frames", self.min_frames))
        min_span = max(self.min_span_s, params.get("min_span_s", self.min_span_s))
        stable_span = max(self.done_min_span_s, params.get("stable_s", self.done_min_span_s))
        valid_items = self.valid_evidence(evidence)
        observed: dict[str, list[tuple[Truth, str]]] = {}
        for item in valid_items:
            for key, value in item.payload.get("predicates", {}).items():
                observed.setdefault(str(key), []).append((_truth(value), item.evidence_id))

        floor = self.required_for_stage(stage)
        configured = tuple((predicates or {}).get("required", ()))
        required = tuple(dict.fromkeys((*floor, *configured)))
        if not required:
            return OutcomeAssessment(Truth.UNKNOWN, "no predicates declared")

        ids: list[str] = []
        unknown: list[str] = []
        contradictions: list[str] = []
        for name in required:
            values = observed.get(str(name), [])
            states = {state for state, _ in values}
            ids.extend(eid for _, eid in values if eid)
            if Truth.FALSE in states:
                if Truth.TRUE in states:
                    contradictions.append(str(name))
                else:
                    return OutcomeAssessment(Truth.FALSE, f"predicate false: {name}", tuple(dict.fromkeys(ids)))
            true_items = [item for item in valid_items if _truth(getattr(item, "payload", {}).get("predicates", {}).get(str(name))) is Truth.TRUE]
            times = [float(getattr(item, "timestamp_s")) for item in true_items]
            required_span = max(min_span, stable_span) if stage == "VERIFY_DONE" and str(name) == "box_stable" else min_span
            if (Truth.TRUE not in states or Truth.UNKNOWN in states or len(true_items) < min_frames
                    or (max(times) - min(times) if times else 0.0) + 1e-9 < required_span):
                unknown.append(str(name))
        if contradictions:
            return OutcomeAssessment(
                Truth.UNKNOWN, "contradictory observations", tuple(dict.fromkeys(ids)), tuple(contradictions)
            )
        if unknown:
            return OutcomeAssessment(Truth.UNKNOWN, "missing or unknown: " + ", ".join(unknown), tuple(dict.fromkeys(ids)))
        return OutcomeAssessment(Truth.TRUE, "all required predicates observed", tuple(dict.fromkeys(ids)))

    @staticmethod
    def valid_evidence(evidence: Iterable[Any]) -> tuple[Any, ...]:
        """Use identical capture provenance for assessment and support leases."""
        valid = []
        seen_ids = set()
        for item in evidence:
            evidence_id = getattr(item, "evidence_id", None)
            timestamp = getattr(item, "timestamp_s", None)
            payload = getattr(item, "payload", None)
            if (getattr(item, "error", None) or not isinstance(evidence_id, str) or not evidence_id.strip()
                    or evidence_id in seen_ids or isinstance(timestamp, bool)
                    or not isinstance(timestamp, (int, float)) or not math.isfinite(timestamp)
                    or not isinstance(payload, Mapping) or not isinstance(payload.get("predicates", {}), Mapping)):
                continue
            seen_ids.add(evidence_id)
            valid.append(item)
        return tuple(valid)

    @classmethod
    def validate_parameters(cls, stage: str, params: Mapping[str, Any]) -> dict:
        if not isinstance(params, Mapping):
            raise ValueError("predicate parameters must be a mapping")
        allowed = {"required", "min_frames", "min_span_s"}
        if stage == "VERIFY_DONE":
            allowed.add("stable_s")
        if set(params) - allowed:
            raise ValueError("unknown declarative predicate parameter")
        result = dict(params)
        required = params.get("required", ())
        if (not isinstance(required, (list, tuple))
                or any(not isinstance(name, str) or name not in cls.required_for_stage(stage) for name in required)):
            raise ValueError(
                f"{stage}: unknown physical predicate; required must be an array of names from "
                f"{cls.required_for_stage(stage)}, got {required!r}"
            )
        result["required"] = tuple(required)
        if "min_frames" in params and (type(params["min_frames"]) is not int or params["min_frames"] < cls._MIN_FRAMES):
            raise ValueError("min_frames cannot weaken the physical floor")
        for name, floor in (("min_span_s", cls._MIN_SPAN_S), ("stable_s", cls._DONE_MIN_SPAN_S)):
            if name in params and (isinstance(params[name], bool) or not isinstance(params[name], (int, float))
                                   or not math.isfinite(params[name]) or params[name] < floor):
                raise ValueError(f"{name} must be finite and at least {floor}")
        return result

    @staticmethod
    def required_for_stage(stage: str) -> tuple[str, ...]:
        return {
            "VERIFY_GRASP": ("box_follows_hands", "grip_present"),
            "VERIFY_SUPPORT": ("box_near_support", "support_contact"),
            "VERIFY_DONE": ("hands_retreated", "box_on_support", "box_stable"),
        }.get(stage, ())
