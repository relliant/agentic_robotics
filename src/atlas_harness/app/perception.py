"""Nonblocking SAM3/RGB-D composition with bounded same-frame evidence.

This module produces observed clouds/support candidates, not object poses or
physical success. Entity association and task-stage dispatch remain explicit.
"""
from __future__ import annotations

from collections import OrderedDict
from dataclasses import dataclass
import numpy as np

from atlas_harness.app.workers import WorkTag
from atlas_harness.core.grounding import RgbdFrame, SupportSurface, segmented_clouds, fit_support, backproject
from atlas_harness.core.navigation import ObservedVoxels


@dataclass(frozen=True)
class GroundingResult:
    entity: str
    phrase: str
    frame_id: int
    timestamp: float
    points: np.ndarray | None
    support: SupportSurface | None
    reason: str
    tag: WorkTag


@dataclass(frozen=True)
class _Pending:
    tag: WorkTag
    entity: str
    phrase: str
    frame: RgbdFrame


class PerceptionCoordinator:
    """Submit/poll only: model and geometric processing run in separate calls.

    Call poll from a perception/application worker, not inside the 50 Hz tracker
    tick: plane fitting and depth ray integration have no real-time guarantee.
    Missing or ambiguous masks stay unknown; this never chooses a box by GT or
    silently associates multiple same-phrase instances.
    """
    def __init__(self, segment_worker, *, capacity: int = 2, max_age_s: float = 2.,
                 min_score: float = .5, min_points: int = 40):
        if type(capacity) is not int or capacity < 1 or type(min_points) is not int or min_points < 3:
            raise ValueError("perception capacities must be positive integers")
        if (any(isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value)
                for value in (max_age_s, min_score))
                or max_age_s <= 0 or not 0 <= min_score <= 1):
            raise ValueError("perception time and score bounds must be finite and within range")
        self.worker = segment_worker
        self.capacity, self.max_age_s = capacity, max_age_s
        self.min_score, self.min_points = min_score, min_points
        self._context: tuple[int, int, int] | None = None
        self._sequence = 0
        self._pending: OrderedDict[int, _Pending] = OrderedDict()
        self._last_frames: dict[str, int] = {}
        self._map_frame: int | None = None
        self.observed_space = ObservedVoxels(max_age=max_age_s)

    def set_context(self, *, episode: int, attempt: int, spec_version: int) -> None:
        context = (episode, attempt, spec_version)
        if context == self._context:
            return
        if self._context is None or self._context[0] != episode:
            self.observed_space = ObservedVoxels(max_age=self.max_age_s)
            self._map_frame = None
        self._context = context
        self._pending.clear()
        self._last_frames.clear()

    def submit(self, frame: RgbdFrame, *, entity: str, phrase: str) -> bool:
        if self._context is None:
            raise RuntimeError("set perception episode/attempt/spec before submission")
        episode, attempt, version = self._context
        if (frame.episode_id, frame.spec_version) != (episode, version):
            raise ValueError("capture belongs to a different episode/spec")
        if entity not in {"box", "shelf"} or not isinstance(phrase, str) or not phrase.strip():
            raise ValueError("nonempty box/shelf grounding phrase required")
        if any(p.entity == entity for p in self._pending.values()):
            return False
        if len(self._pending) >= self.capacity:
            return False
        if frame.frame_id <= self._last_frames.get(entity, -1):
            return False
        # Copy before putting onto multiprocessing.Queue: its feeder serializes
        # asynchronously, so a borrowed sensor array is not a stable capture.
        capture = RgbdFrame(frame.frame_id, frame.episode_id, frame.spec_version, frame.timestamp,
                            frame.rgb.copy(), frame.depth.copy(), frame.intrinsic.copy(),
                            frame.camera_position.copy(), frame.camera_quaternion_wxyz.copy())
        self._sequence += 1
        tag = WorkTag(episode, attempt, version, self._sequence)
        if not self.worker.submit(tag, (capture, phrase), timeout=None):
            return False
        self._pending[tag.sequence] = _Pending(tag, entity, phrase, capture)
        self._last_frames[entity] = capture.frame_id
        return True

    @staticmethod
    def _unknown(pending: _Pending, reason: str) -> GroundingResult:
        return GroundingResult(pending.entity, pending.phrase, pending.frame.frame_id,
                               pending.frame.timestamp, None, None, reason, pending.tag)

    def poll(self, *, now: float) -> tuple[GroundingResult, ...]:
        if self._context is None or not np.isfinite(now):
            raise ValueError("active context and finite simulation timestamp required")
        episode, attempt, version = self._context
        ready = []
        results = self.worker.poll(episode=episode, attempt=attempt, spec_version=version)
        for result in results:
            pending = self._pending.pop(result.tag.sequence, None)
            if pending is None or result.tag != pending.tag:
                continue
            frame = pending.frame
            if not 0 <= now-frame.timestamp <= self.max_age_s:
                ready.append(self._unknown(pending, "capture/result expired"))
                continue
            if result.error:
                ready.append(self._unknown(pending, result.error))
                continue
            try:
                if result.value.phrase != pending.phrase:
                    raise ValueError("segmentation phrase does not match its request")
                clouds = segmented_clouds(frame, result.value, min_score=self.min_score)
                # Integrate visible depth once per capture, regardless of phrase.
                if self._map_frame is None or frame.frame_id > self._map_frame:
                    visible = backproject(frame, np.ones(frame.depth.shape, dtype=bool), stride=8)
                    self.observed_space.integrate(frame.camera_position, visible, frame.timestamp)
                    self._map_frame = frame.frame_id
                if len(clouds) != 1:
                    ready.append(self._unknown(pending, "no unique observed instance; request another observation"))
                    continue
                points = clouds[0]
                if len(points) < self.min_points:
                    ready.append(self._unknown(pending, "insufficient valid observed depth"))
                    continue
                surface = fit_support(points, frame.timestamp) if pending.entity == "shelf" else None
                points.setflags(write=False)
                ready.append(GroundingResult(pending.entity, pending.phrase, frame.frame_id,
                    frame.timestamp, points, surface, "observed surface only; not an inferred object center", pending.tag))
            except (ValueError, TypeError, AttributeError) as exc:
                ready.append(self._unknown(pending, f"invalid same-frame segmentation: {type(exc).__name__}"))
        for sequence, pending in tuple(self._pending.items()):
            if now-pending.frame.timestamp > self.max_age_s:
                ready.append(self._unknown(pending, "capture evidence expired"))
                del self._pending[sequence]
        return tuple(ready)
