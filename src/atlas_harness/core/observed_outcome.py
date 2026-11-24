"""Generic measurements from associated visible surfaces and measured TCPs.

This does not infer a complete object volume, force contact, or release from
SAM masks. Task predicates remain unknown until separate evidence supports them.
All temporal comparisons run off the control thread.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import numpy as np
from scipy.spatial import cKDTree

from .grounding import fit_support
from .session import Evidence


@dataclass(frozen=True)
class SurfaceEvidenceConfig:
    history_capacity: int = 32
    max_points: int = 512
    min_points: int = 40
    min_temporal_samples: int = 6
    max_age_s: float = 1.0
    max_gap_s: float = .04
    stable_span_s: float = .10
    surface_tolerance_m: float = .008
    stable_displacement_m: float = .005
    min_hand_motion_m: float = .03
    hand_agreement_m: float = .01
    max_camera_motion_m: float = .02
    max_camera_angle_rad: float = .05
    support_tolerance_m: float = .015

    def __post_init__(self):
        integer_fields = {"history_capacity", "max_points", "min_points", "min_temporal_samples"}
        for name in integer_fields:
            if type(getattr(self, name)) is not int or getattr(self, name) < 3:
                raise ValueError(f"{name} must be an integer at least three")
        if self.max_points < self.min_points or self.history_capacity < self.min_temporal_samples:
            raise ValueError("capacity must retain the minimum temporal/point observations")
        for name, value in vars(self).items():
            if name not in integer_fields:
                if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
                    raise ValueError(f"{name} must be finite and positive")
        if (self.stable_span_s < .10 or self.max_age_s < self.stable_span_s
                or self.max_gap_s >= self.stable_span_s / 2):
            raise ValueError("stationarity requires a retained interval and materially shorter sample gaps")
        if self.min_hand_motion_m <= 2 * self.surface_tolerance_m:
            raise ValueError("hand motion must exceed surface uncertainty")


@dataclass(frozen=True)
class _SurfaceSample:
    frame_id: int
    timestamp: float
    points: np.ndarray
    tcp: np.ndarray
    camera_position: np.ndarray
    camera_quaternion: np.ndarray


class ObservedOutcomeTracker:
    """Use one caller-associated entity; phrase equality is not association.

    Translation-only comparison rejects changed visible shapes and occlusion;
    it cannot detect rotations of symmetric surfaces. Stationarity is therefore
    a measurement, never a task completion predicate. A visible-cloud median
    compares samples only, never serving as an object center or extent.
    """
    def __init__(self, config: SurfaceEvidenceConfig | None = None):
        self.config = config or SurfaceEvidenceConfig()
        self._history: deque[_SurfaceSample] = deque(maxlen=self.config.history_capacity)
        self._context: tuple[int, int, int, str, str] | None = None
        self._association: str | None = None
        self._last_frame = -1
        self._last_time = -1.0

    def set_context(self, *, episode: int, attempt: int, spec_version: int,
                    task_id: str = "", definition_digest: str = "") -> None:
        if not isinstance(task_id, str) or not isinstance(definition_digest, str):
            raise ValueError("observed-outcome task identity must be strings")
        context = (episode, attempt, spec_version, task_id, definition_digest)
        if context != self._context:
            self._history.clear()
            self._association = None
            self._last_frame, self._last_time = -1, -1.0
            self._context = context

    @staticmethod
    def _array(value, shape: tuple[int, ...], name: str) -> np.ndarray:
        array = np.array(value, dtype=float, copy=True)
        if array.shape != shape or not np.isfinite(array).all():
            raise ValueError(f"{name} must be finite {shape}")
        return array

    def _same_view(self, a: _SurfaceSample, b: _SurfaceSample) -> bool:
        cosine = np.clip(abs(float(a.camera_quaternion @ b.camera_quaternion)), 0., 1.)
        return (np.linalg.norm(a.camera_position - b.camera_position) <= self.config.max_camera_motion_m
                and 2 * np.arccos(cosine) <= self.config.max_camera_angle_rad)

    @staticmethod
    def _distance(a: np.ndarray, b: np.ndarray) -> float:
        # Bidirectional: a small patch contained in a larger surface is not a match.
        return float(max(np.quantile(cKDTree(a).query(b)[0], .95),
                         np.quantile(cKDTree(b).query(a)[0], .95)))

    def observe(self, *, frame_id: int, timestamp: float, points: np.ndarray | None,
                tcp: np.ndarray, camera_position: np.ndarray, camera_quaternion: np.ndarray,
                association_id: str | None, tracked_entity: str,
                support_points: np.ndarray | None = None) -> Evidence:
        if self._context is None:
            raise RuntimeError("set the episode/attempt/spec before observing")
        if (type(frame_id) is not int or frame_id <= self._last_frame
                or not math.isfinite(timestamp) or timestamp < 0 or timestamp <= self._last_time):
            raise ValueError("evidence requires a new frame and strictly advancing capture time")
        if association_id is not None and (not isinstance(association_id, str) or not association_id.strip()):
            raise ValueError("association identity must be explicit or unknown")
        if not isinstance(tracked_entity, str) or not tracked_entity.strip():
            raise ValueError("tracked entity ID must be explicit")
        tcp = self._array(tcp, (2, 3), "measured left/right TCP")
        camera = self._array(camera_position, (3,), "capture camera position")
        quaternion = self._array(camera_quaternion, (4,), "capture camera quaternion")
        norm = np.linalg.norm(quaternion)
        if norm < 1e-8:
            raise ValueError("camera quaternion cannot be zero")
        quaternion /= norm
        cloud = None
        if points is not None:
            cloud = np.array(points, dtype=float, copy=True)
            if cloud.ndim != 2 or cloud.shape[1] != 3 or not np.isfinite(cloud).all():
                raise ValueError("tracked observations must be finite [N,3] surface samples")
            if len(cloud) < self.config.min_points:
                cloud = None
            elif len(cloud) > self.config.max_points:
                cloud = cloud[np.linspace(0, len(cloud)-1, self.config.max_points, dtype=int)]
        # This generic geometry tool exposes source-bound measurements only.
        # Task predicates remain model-owned interpretations of those measurements.
        predicates: dict[str, bool | None] = {}
        measurements: dict[str, object] = {"tracked_entity": tracked_entity}
        sources = ((frame_id, timestamp),)
        if (association_id is None or association_id != self._association or cloud is None
                or frame_id != self._last_frame + 1
                or timestamp-self._last_time > self.config.max_gap_s):
            self._history.clear()
        self._association = association_id
        self._last_frame, self._last_time = frame_id, timestamp
        while self._history and timestamp-self._history[0].timestamp > self.config.max_age_s:
            self._history.popleft()
        if cloud is not None:
            sample = _SurfaceSample(frame_id, timestamp, cloud, tcp, camera, quaternion)
            if support_points is not None:
                support_cloud = np.array(support_points, dtype=float, copy=True)
                if (support_cloud.ndim != 2 or support_cloud.shape[1] != 3
                        or not np.isfinite(support_cloud).all() or len(support_cloud) < 3):
                    raise ValueError("support observations must be finite [N,3] surface samples")
                try:
                    support = fit_support(support_cloud, timestamp)
                except ValueError:
                    support = None
                if support is not None:
                    distances = cloud @ support.normal + support.offset
                    near = cloud[np.abs(distances) <= self.config.support_tolerance_m]
                    if len(near) >= 3 and support.supports(near, tolerance=self.config.support_tolerance_m):
                        measurements["visible_near_support_surface_points"] = len(near)
            comparable = []
            if association_id is not None:
                for previous in self._history:
                    if not self._same_view(previous, sample):
                        continue
                    delta = np.median(cloud, axis=0) - np.median(previous.points, axis=0)
                    shape_error = self._distance(previous.points + delta, cloud)
                    if shape_error > self.config.surface_tolerance_m:
                        continue
                    comparable.append((previous, delta))
                # Require a continuous observable interval, not two separated
                # matching endpoints across an occlusion or changed viewpoint.
                if len(comparable) != len(self._history):
                    self._history.clear()
                    comparable = []
                if (len(comparable) + 1 >= self.config.min_temporal_samples
                        and timestamp-comparable[0][0].timestamp + 1e-9 >= self.config.stable_span_s):
                    previous, delta = comparable[0]
                    sources = tuple((p.frame_id, p.timestamp) for p, _ in comparable) + ((frame_id, timestamp),)
                    measurements["visible_surface_displacement_m"] = float(np.linalg.norm(delta))
                    measurements["observation_span_s"] = timestamp-previous.timestamp
                    # Every captured TCP displacement must match its surface
                    # displacement; matching only the endpoints can hide a slip.
                    agreement = []
                    for p, d in comparable:
                        hand_delta = tcp-p.tcp
                        hand_motion = hand_delta.mean(axis=0)
                        agreement.append(
                            np.linalg.norm(hand_delta[0]-hand_delta[1]) <= self.config.hand_agreement_m
                            and np.linalg.norm(d-hand_motion) <= self.config.surface_tolerance_m
                            and self._distance(p.points+hand_motion, cloud) <= self.config.surface_tolerance_m)
                    total_hand_motion = (tcp-previous.tcp).mean(axis=0)
                    stationary = all(np.linalg.norm(d) <= self.config.stable_displacement_m
                                     and self._distance(p.points, cloud) <= self.config.surface_tolerance_m
                                     for p, d in comparable)
                    if np.linalg.norm(total_hand_motion) >= self.config.min_hand_motion_m:
                        if all(agreement):
                            measurements["visible_surface_follows_tcp"] = True
                        elif stationary:
                            measurements["visible_surface_follows_tcp"] = False
                    # Unordered geometry cannot disambiguate symmetric rotations.
                    # This diagnostic is intentionally NOT a completion predicate.
                    measurements["visible_surface_stationary"] = bool(stationary)
                self._history.append(sample)
        episode, attempt, version, task_id, definition_digest = self._context
        return Evidence(f"observed:{episode}:{attempt}:{version}:{frame_id}", "observed_surface",
                        timestamp, version, attempt, {
                            "predicates": predicates, "measurements": measurements,
                            "episode_id": episode,
                            "source_frame_ids": tuple(f for f, _ in sources),
                            "source_frame_timestamps_s": tuple(t for _, t in sources),
                            "association_id": association_id,
                            "limits": "visible translation only; physical stability, contact, full support and retreat remain unknown",
                        }, task_id=task_id, definition_digest=definition_digest)
