"""Bind asynchronous visible surfaces to capture-time robot state and evidence.

Submit and poll from the perception/application worker. The control loop only
copies a capture; it never waits for segmentation or point-cloud comparisons.
"""
from __future__ import annotations

from collections import OrderedDict
from dataclasses import dataclass, field
import numpy as np

from atlas_harness.core.grounding import RgbdFrame
from atlas_harness.core.observed_outcome import ObservedOutcomeTracker
from atlas_harness.core.session import Evidence, SessionState
from atlas_harness.core.task_definition import TaskSpec
from .perception import GroundingResult, PerceptionCoordinator


@dataclass
class _Capture:
    frame_id: int
    timestamp: float
    context: tuple[int, int, int, str, str]
    tcp: np.ndarray
    camera_position: np.ndarray
    camera_quaternion: np.ndarray
    association_id: str | None
    requested: set[str] = field(default_factory=set)
    results: dict[str, GroundingResult] = field(default_factory=dict)
    tracked_entity: str = ""
    support_surface: str | None = None


class ObservedEvidenceCoordinator:
    """Produce partial Evidence, never an automatic all-true physical outcome.

    association_id comes from entity association, not a phrase or a nearest-cloud
    guess. Without it, temporal measurements remain unavailable. Physical
    stability stays unknown even when visible surface stationarity is measured.
    """
    def __init__(self, perception: PerceptionCoordinator, session: SessionState,
                 tracker: ObservedOutcomeTracker | None = None, *, capacity: int = 2):
        if type(capacity) is not int or capacity < 1:
            raise ValueError("capture capacity must be positive")
        self.perception, self.session = perception, session
        self.tracker = tracker or ObservedOutcomeTracker()
        self.capacity = capacity
        self._captures: OrderedDict[int, _Capture] = OrderedDict()
        self._context = None
        self._last_frame = -1

    def _sync_context(self) -> tuple[int, int, int] | None:
        session = self.session
        context = None if session.active_kind is None else (
            session.episode_id, session.attempt_id, session.active_spec_version,
            session.task_id, session.definition_digest)
        if context != self._context:
            self._captures.clear()
            self._last_frame = -1
            self._context = context
            if context is not None:
                kwargs = dict(episode=context[0], attempt=context[1], spec_version=context[2],
                              task_id=context[3], definition_digest=context[4])
                self.perception.set_context(**kwargs)
                self.tracker.set_context(**kwargs)
        return context

    def submit(self, frame: RgbdFrame, measured_tcp: np.ndarray, spec: TaskSpec, *,
               tracked_entity: str, support_surface: str | None = None,
               association_id: str | None = None) -> bool:
        context = self._sync_context()
        if context is None:
            return False
        if ((frame.episode_id, frame.spec_version) != (context[0], context[2]) or spec.version != context[2]
                or (spec.task_id, spec.definition_digest) != (context[3], context[4])):
            raise ValueError("frame and task specification must belong to the active attempt")
        if (not isinstance(tracked_entity, str) or tracked_entity not in spec.entities
                or support_surface is not None and (not isinstance(support_surface, str)
                                                   or support_surface not in spec.entities)):
            raise ValueError("tracked entity and optional support surface must be declared task entities")
        if frame.frame_id <= self._last_frame or len(self._captures) >= self.capacity:
            return False
        if not np.isfinite(frame.timestamp) or frame.timestamp < 0:
            raise ValueError("capture requires finite nonnegative simulation time")
        tcp = np.array(measured_tcp, dtype=float, copy=True)
        if tcp.shape != (2, 3) or not np.isfinite(tcp).all():
            raise ValueError("capture requires actual left/right TCP positions [2,3]")
        if association_id is not None and (not isinstance(association_id, str) or not association_id.strip()):
            raise ValueError("association identity must be explicit or unknown")
        capture = _Capture(frame.frame_id, frame.timestamp, context, tcp,
                           frame.camera_position.copy(), frame.camera_quaternion_wxyz.copy(), association_id,
                           tracked_entity=tracked_entity, support_surface=support_surface)
        requested_entities = (tracked_entity,) if support_surface is None else (tracked_entity, support_surface)
        for entity in requested_entities:
            if self.perception.submit(frame, entity=entity, phrase=spec.entities[entity]):
                capture.requested.add(entity)
        if not capture.requested:
            return False
        self._captures[frame.frame_id] = capture
        self._last_frame = frame.frame_id
        return True

    def poll(self, *, now: float) -> tuple[Evidence, ...]:
        context = self._sync_context()
        if context is None:
            return ()
        if not np.isfinite(now):
            raise ValueError("finite simulation time required")
        for result in self.perception.poll(now=now):
            capture = self._captures.get(result.frame_id)
            result_context = (result.tag.episode, result.tag.attempt, result.tag.spec_version,
                              result.tag.task_id, result.tag.definition_digest)
            if (capture is None or result_context != capture.context or result_context != context
                    or abs(result.timestamp-capture.timestamp) > 1e-9
                    or result.entity not in capture.requested):
                continue
            capture.results.setdefault(result.entity, result)
        evidence = []
        # Publish capture order, not arrival order; no second evidence row can be
        # created by polling the same cached masks again.
        while self._captures:
            frame_id, capture = next(iter(self._captures.items()))
            expired = now-capture.timestamp > self.perception.max_age_s
            if capture.requested != set(capture.results) and not expired:
                break
            del self._captures[frame_id]
            tracked = capture.results.get(capture.tracked_entity)
            support = capture.results.get(capture.support_surface) if capture.support_surface else None
            item = self.tracker.observe(
                frame_id=frame_id, timestamp=capture.timestamp,
                points=None if tracked is None or expired else tracked.points,
                tcp=capture.tcp, camera_position=capture.camera_position,
                camera_quaternion=capture.camera_quaternion, association_id=capture.association_id,
                tracked_entity=capture.tracked_entity,
                support_points=None if support is None or expired else support.points)
            if self.session.add_evidence(item):
                evidence.append(item)
        return tuple(evidence)
