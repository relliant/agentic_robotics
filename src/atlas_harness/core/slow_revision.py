"""Predicate/phrase-only slow revision on identical cached evidence."""
from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Any, Iterable, Mapping



_ALLOWED_PATCH_KEYS = frozenset({"entities", "completion_phrase", "predicate_params"})


@dataclass(frozen=True)
class SpecPatch:
    base_version: int
    entities: Mapping[str, str] | None = None
    completion_phrase: str | None = None
    predicate_params: Mapping[str, Any] | None = None


@dataclass(frozen=True)
class RevisionDecision:
    accepted: bool
    reason: str
    candidate: Any | None = None


class SlowRevision:
    """Stages a conservative patch; activation is an explicit boundary action."""

    def __init__(self):
        self._pending: Any | None = None

    def compare_and_stage(self, incumbent: Any, patch: SpecPatch, evidence: Iterable[Any]) -> RevisionDecision:
        self._pending = None
        cached = tuple(evidence)  # exactly the same batch for both versions
        version = int(getattr(incumbent, "version"))
        if patch.base_version != version:
            return RevisionDecision(False, "stale base version")
        updates = {k: v for k, v in vars(patch).items() if k in _ALLOWED_PATCH_KEYS and v is not None}
        if not updates:
            return RevisionDecision(False, "empty patch")
        revision_fields = set(getattr(incumbent, "revision_fields", ()))
        if set(updates) - revision_fields:
            return RevisionDecision(False, "patch changes fields this task did not declare revisable")
        if "entities" in updates and (not isinstance(updates["entities"], Mapping)
                                        or set(updates["entities"]) != set(getattr(incumbent, "entities", {}))):
            return RevisionDecision(False, "patch changes declared entity IDs")
        if not self.patch_parameters_allowed(getattr(incumbent, "predicate_params", {}), patch.predicate_params):
            return RevisionDecision(False, "predicate patch changes structure or protected requirements")
        try:
            candidate = replace(incumbent, **updates, version=version + 1)
        except (TypeError, ValueError) as exc:
            return RevisionDecision(False, f"invalid patch: {exc}")

        rows = self._paired_rows(cached, version, version + 1)
        if rows is None:
            return RevisionDecision(False, "insufficient paired revision evidence")
        old_score = self._score(incumbent, cached, rows[0])
        new_score = self._score(candidate, cached, rows[1])
        if new_score["false_success"] > old_score["false_success"]:
            return RevisionDecision(False, "candidate increases false success")
        if new_score["wrong_object"] > old_score["wrong_object"]:
            return RevisionDecision(False, "candidate increases wrong-object matches")
        improves = new_score["misses"] < old_score["misses"] or new_score["contradictions"] < old_score["contradictions"]
        if not improves:
            return RevisionDecision(False, "same evidence does not show a conservative improvement")
        self._pending = candidate
        return RevisionDecision(True, "staged for next grounding/attempt boundary", candidate)

    def activate_at_boundary(self) -> Any | None:
        pending, self._pending = self._pending, None
        return pending

    @staticmethod
    def patch_parameters_allowed(incumbent: Mapping[str, Any], proposed: Mapping[str, Any] | None) -> bool:
        if proposed is None:
            return True
        if not isinstance(proposed, Mapping) or set(proposed) != set(incumbent):
            return False
        for section, values in proposed.items():
            old_values = incumbent.get(section)
            if not isinstance(values, Mapping) or not isinstance(old_values, Mapping) or set(values) != set(old_values):
                return False
            if "required" in values and values["required"] != old_values["required"]:
                return False
        return True

    @staticmethod
    def _paired_rows(evidence: tuple[Any, ...], old_version: int, new_version: int) -> tuple[tuple[Mapping[str, int], ...], tuple[Mapping[str, int], ...]] | None:
        keys = {"misses", "wrong_object", "false_success", "contradictions"}
        old_rows: list[Mapping[str, int]] = []
        new_rows: list[Mapping[str, int]] = []
        seen_ids: set[str] = set()
        for item in evidence:
            evidence_id = str(getattr(item, "evidence_id", ""))
            payload = getattr(item, "payload", {})
            if not evidence_id or evidence_id in seen_ids or getattr(item, "error", None) or not isinstance(payload, Mapping):
                continue
            by_version = payload.get("revision_scores")
            if not isinstance(by_version, Mapping):
                return None
            pair = (by_version.get(str(old_version)), by_version.get(str(new_version)))
            if any(not isinstance(row, Mapping) or set(row) != keys for row in pair):
                return None
            if any(isinstance(value, bool) or not isinstance(value, int) or value < 0 for row in pair for value in row.values()):
                return None
            seen_ids.add(evidence_id)
            old_rows.append(pair[0])
            new_rows.append(pair[1])
        if not old_rows:
            return None
        return tuple(old_rows), tuple(new_rows)

    def _score(self, spec: Any, evidence: tuple[Any, ...], rows: tuple[Mapping[str, int], ...]) -> dict[str, int]:
        scores = {key: sum(row[key] for row in rows) for key in ("misses", "wrong_object", "false_success", "contradictions")}
        # Revision score rows remain the comparison authority. Generic outcome
        # declarations are intentionally not a shared completion gate.
        return scores
