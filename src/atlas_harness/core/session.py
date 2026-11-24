"""Bounded, in-memory execution state; never a persistence contract."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Any, Deque, Mapping


@dataclass(frozen=True)
class Evidence:
    evidence_id: str
    kind: str
    timestamp_s: float
    spec_version: int
    attempt_id: int
    payload: Mapping[str, Any]
    task_id: str = ""
    definition_digest: str = ""
    error: str | None = None


@dataclass(frozen=True)
class AttemptSummary:
    episode_id: int
    attempt_id: int
    kind: str
    spec_version: int
    actor_version: int
    result: str
    reason: str
    task_id: str = ""
    definition_digest: str = ""


@dataclass
class SessionState:
    """Current process context with bounded evidence and summaries."""

    evidence_capacity: int = 64
    summary_capacity: int = 12
    episode_id: int = 0
    attempt_id: int = 0
    active_kind: str | None = None
    active_spec_version: int = 0
    active_actor_version: int = 0
    task_id: str = ""
    definition_digest: str = ""
    _evidence: Deque[Evidence] = field(init=False, repr=False)
    _summaries: Deque[AttemptSummary] = field(init=False, repr=False)

    def __post_init__(self) -> None:
        if self.evidence_capacity < 1 or self.summary_capacity < 1:
            raise ValueError("session capacities must be positive")
        if bool(self.task_id) != bool(self.definition_digest):
            raise ValueError("session task identity requires task_id and definition_digest together")
        self._evidence = deque(maxlen=self.evidence_capacity)
        self._summaries = deque(maxlen=self.summary_capacity)

    def start_episode(self) -> None:
        self.episode_id += 1
        self.attempt_id = 0
        self.active_kind = None
        self._evidence.clear()

    def start_attempt(self, kind: str, *, spec_version: int, actor_version: int) -> int:
        if self.active_kind is not None:
            raise RuntimeError("an attempt is already active")
        self.attempt_id += 1
        self.active_kind = kind
        self.active_spec_version = spec_version
        self.active_actor_version = actor_version
        self._evidence.clear()
        return self.attempt_id

    def finish_attempt(self, result: str, reason: str) -> AttemptSummary:
        if self.active_kind is None:
            raise RuntimeError("no active attempt")
        summary = AttemptSummary(
            self.episode_id, self.attempt_id, self.active_kind, self.active_spec_version,
            self.active_actor_version, result, reason, self.task_id, self.definition_digest,
        )
        self._summaries.append(summary)
        self.active_kind = None
        return summary

    def add_evidence(self, evidence: Evidence) -> bool:
        """Reject stale evidence rather than combining it with the current attempt."""
        if self.active_kind is None or evidence.spec_version != self.active_spec_version:
            return False
        if evidence.attempt_id != self.attempt_id:
            return False
        if self.task_id and (evidence.task_id != self.task_id or evidence.definition_digest != self.definition_digest):
            return False
        self._evidence.append(evidence)
        return True

    def recent_evidence(self) -> tuple[Evidence, ...]:
        if self.active_kind is None:
            return ()
        return tuple(
            item for item in self._evidence
            if (item.attempt_id == self.attempt_id and item.spec_version == self.active_spec_version
                and (not self.task_id or (item.task_id == self.task_id and item.definition_digest == self.definition_digest)))
        )

    def recent_summaries(self) -> tuple[AttemptSummary, ...]:
        return tuple(self._summaries)
