"""Immutable numerical motion references and the sole 50 Hz reference clock."""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from types import MappingProxyType
from typing import Any, Mapping, Sequence

import numpy as np

from .geometry import (angular_velocity, apply_se2, compose_se2, continuous_quaternions,
                       interpolate_quaternions, quaternion_conjugate, quaternion_multiply,
                       quaternion_rotate, quaternion_yaw, rotate_se2, yaw_quaternion)

REFERENCE_HZ = 50.0
FUTURE_FRAMES = 6


def _frozen(value: np.ndarray, shape_tail: tuple[int, ...], name: str) -> np.ndarray:
    out = np.array(value, dtype=np.float64, copy=True)
    if out.ndim < 1 or out.shape[1:] != shape_tail:
        raise ValueError(f"{name} must have shape [T,{','.join(map(str, shape_tail))}]")
    out.setflags(write=False)
    return out


def _names(names: Sequence[str], count: int, label: str) -> tuple[str, ...]:
    result = tuple(str(n) for n in names)
    if len(result) != count or len(set(result)) != count or any(not n for n in result):
        raise ValueError(f"{label} must contain {count} unique, non-empty names")
    return result


@dataclass(frozen=True)
class ReferenceMotion:
    """A self-contained world-frame motion; numerical arrays are read-only.

    Body arrays include the pelvis/root as a named body.  Support phases and
    transition declarations are explicit metadata, not inferred promises.
    """
    motion_id: str
    timestamps: np.ndarray
    joint_names: tuple[str, ...]
    body_names: tuple[str, ...]
    joint_pos: np.ndarray
    joint_vel: np.ndarray
    body_pos: np.ndarray
    body_quat: np.ndarray
    body_lin_vel: np.ndarray
    body_ang_vel: np.ndarray
    support_phase: tuple[str, ...]
    allowed_successors: tuple[str, ...] = ()
    metadata: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        t = np.array(self.timestamps, dtype=np.float64, copy=True)
        if (t.ndim != 1 or len(t) == 0 or not np.all(np.isfinite(t)) or
                (len(t) > 1 and np.any(np.diff(t) <= 0.0))):
            raise ValueError("timestamps must be finite, non-empty, and strictly increasing")
        t.setflags(write=False)
        object.__setattr__(self, "timestamps", t)
        j = np.asarray(self.joint_pos).shape[1] if np.asarray(self.joint_pos).ndim == 2 else -1
        b = np.asarray(self.body_pos).shape[1] if np.asarray(self.body_pos).ndim == 3 else -1
        object.__setattr__(self, "joint_names", _names(self.joint_names, j, "joint_names"))
        object.__setattr__(self, "body_names", _names(self.body_names, b, "body_names"))
        arrays = {
            "joint_pos": (j,), "joint_vel": (j,), "body_pos": (b, 3),
            "body_quat": (b, 4), "body_lin_vel": (b, 3), "body_ang_vel": (b, 3),
        }
        for name, tail in arrays.items():
            value = _frozen(getattr(self, name), tail, name)
            if len(value) != len(t) or not np.all(np.isfinite(value)):
                raise ValueError(f"{name} must be finite and match timestamps")
            object.__setattr__(self, name, value)
        q = continuous_quaternions(self.body_quat)
        q.setflags(write=False)
        object.__setattr__(self, "body_quat", q)
        phases = tuple(str(x) for x in self.support_phase)
        if len(phases) != len(t) or any(not x for x in phases):
            raise ValueError("support_phase must explicitly label every frame")
        object.__setattr__(self, "support_phase", phases)
        object.__setattr__(self, "allowed_successors", tuple(self.allowed_successors))
        object.__setattr__(self, "metadata", MappingProxyType(dict(self.metadata)))

    @property
    def frame_count(self) -> int:
        return len(self.timestamps)

    def kinematic_summary(self) -> dict[str, Any]:
        """Describe actual sampled robot motion; contact and task meaning stay unknown."""
        root_name = self.metadata.get("root_body", "pelvis")
        root = None
        if isinstance(root_name, str) and root_name in self.body_names:
            index = self.body_index(root_name)
            quaternions = self.body_quat[:, index]
            yaw = np.unwrap(quaternion_yaw(quaternions))
            relative_yaw = yaw - yaw[0]
            displacement = quaternion_rotate(
                quaternion_conjugate(quaternions[0]),
                self.body_pos[:, index] - self.body_pos[0, index],
            )
            root = {
                "body_name": root_name,
                "yaw_delta_rad": float(relative_yaw[-1]),
                "yaw_min_relative_rad": float(relative_yaw.min()),
                "yaw_max_relative_rad": float(relative_yaw.max()),
                "yaw_span_rad": float(np.ptp(relative_yaw)),
                "displacement_initial_root_m": displacement[-1].tolist(),
                "position_min_initial_root_m": displacement.min(axis=0).tolist(),
                "position_max_initial_root_m": displacement.max(axis=0).tolist(),
            }
        return {
            "frame_count": self.frame_count,
            "first_sample_s": float(self.timestamps[0]),
            "last_sample_s": float(self.timestamps[-1]),
            "sample_span_s": float(self.timestamps[-1] - self.timestamps[0]),
            "root": root,
            "joints_rad": {
                name: {"start": float(values[0]), "end": float(values[-1]),
                       "min": float(values.min()), "max": float(values.max())}
                for name, values in zip(self.joint_names, self.joint_pos.T, strict=True)
            },
        }

    def model_metadata(self) -> dict[str, Any]:
        """Explicit planning facts, not arbitrary importer metadata or source arrays."""
        from copy import deepcopy
        fields = (
            "source_demo_id", "source_reference_id", "source_interval_s", "source_frame_range",
            "demo_phase", "execution_scope", "execution_stages", "reference_authority",
            "compiled_hand_stage", "compiled_hand_stages", "segment_id", "execution_profile",
            "root_body", "support_bodies", "support_status",
            "safe_stops", "hold_motion", "carrying", "transition_limits",
            "derived_from_reference_id", "post_release_observation_only", "repeat_semantics",
            "trajectory_semantics", "hand_command_source",
        )
        return {
            **{key: deepcopy(self.metadata[key]) for key in fields if key in self.metadata},
            "frame_count": self.frame_count,
            "start_s": float(self.timestamps[0]), "end_s": float(self.timestamps[-1]),
            "reference_hz": REFERENCE_HZ,
            "support_phase_labels": list(dict.fromkeys(self.support_phase)),
            "allowed_successors": list(self.allowed_successors),
            "kinematics": self.kinematic_summary(),
        }

    def joint_index(self, name: str) -> int:
        return self.joint_names.index(name)

    def body_index(self, name: str) -> int:
        return self.body_names.index(name)


def reorder_motion_layout(motion: ReferenceMotion, *, joint_names: Sequence[str],
                          body_names: Sequence[str]) -> ReferenceMotion:
    """Return ``motion`` reordered to an exact, name-equivalent layout."""
    target_joints = _names(joint_names, len(joint_names), "joint_names")
    target_bodies = _names(body_names, len(body_names), "body_names")
    if set(target_joints) != set(motion.joint_names):
        raise ValueError("joint_names must contain exactly the motion joint names")
    if set(target_bodies) != set(motion.body_names):
        raise ValueError("body_names must contain exactly the motion body names")
    joint_order = [motion.joint_index(name) for name in target_joints]
    body_order = [motion.body_index(name) for name in target_bodies]
    metadata = dict(motion.metadata)
    if "body_names" in metadata:
        metadata["body_names"] = list(target_bodies)
    return replace(
        motion,
        joint_names=target_joints,
        body_names=target_bodies,
        joint_pos=motion.joint_pos[:, joint_order],
        joint_vel=motion.joint_vel[:, joint_order],
        body_pos=motion.body_pos[:, body_order],
        body_quat=motion.body_quat[:, body_order],
        body_lin_vel=motion.body_lin_vel[:, body_order],
        body_ang_vel=motion.body_ang_vel[:, body_order],
        metadata=metadata,
    )


def resample_motion(motion: ReferenceMotion, target_hz: float = REFERENCE_HZ) -> ReferenceMotion:
    """Resample actual timestamps onto an exact fixed-rate clock.

    A sub-period source tail is recorded in metadata but is not appended as a
    fractional control tick.
    """
    if target_hz <= 0.0:
        raise ValueError("target_hz must be positive")
    start, end = float(motion.timestamps[0]), float(motion.timestamps[-1])
    if end == start:
        return motion
    step = 1.0 / target_hz
    query = start + np.arange(int(np.floor((end - start) / step + 1e-9)) + 1) * step
    dropped_tail = max(0.0, end - float(query[-1]))
    def linear(values: np.ndarray) -> np.ndarray:
        flat = values.reshape(len(values), -1)
        result = np.stack([np.interp(query, motion.timestamps, flat[:, k]) for k in range(flat.shape[1])], axis=1)
        return result.reshape((len(query),) + values.shape[1:])
    joint_pos = linear(motion.joint_pos)
    body_pos = linear(motion.body_pos)
    body_quat = interpolate_quaternions(motion.timestamps, motion.body_quat, query)
    joint_vel = np.gradient(joint_pos, query, axis=0) if len(query) > 1 else np.zeros_like(joint_pos)
    body_lin_vel = np.gradient(body_pos, query, axis=0) if len(query) > 1 else np.zeros_like(body_pos)
    body_ang_vel = angular_velocity(body_quat, query)
    nearest = np.clip(np.searchsorted(motion.timestamps, query), 0, motion.frame_count - 1)
    left = np.maximum(nearest - 1, 0)
    nearest = np.where(np.abs(query - motion.timestamps[left]) <= np.abs(query - motion.timestamps[nearest]), left, nearest)
    return replace(motion, timestamps=query, joint_pos=joint_pos, joint_vel=joint_vel,
                   body_pos=body_pos, body_quat=body_quat, body_lin_vel=body_lin_vel,
                   body_ang_vel=body_ang_vel,
                   support_phase=tuple(motion.support_phase[i] for i in nearest),
                   metadata={**motion.metadata, "resampled_hz": target_hz,
                             "dropped_source_tail_s": dropped_tail})


def align_motion_se2(motion: ReferenceMotion, xy: np.ndarray, yaw: float) -> ReferenceMotion:
    """Rigidly align every world-frame body pose and rotate world velocities."""
    qyaw = yaw_quaternion(yaw)
    return replace(motion,
        body_pos=apply_se2(motion.body_pos, xy, yaw),
        body_quat=quaternion_multiply(qyaw, motion.body_quat),
        body_lin_vel=rotate_se2(motion.body_lin_vel, yaw),
        body_ang_vel=rotate_se2(motion.body_ang_vel, yaw),
        metadata={**motion.metadata, "se2_alignment": [float(xy[0]), float(xy[1]), float(yaw)]})


@dataclass(frozen=True)
class SchedulePreview:
    """Read-only result for one proposed reference activation."""
    motion_id: str
    source_motion_id: str
    source_endpoint: ReferenceFrame
    aligned_target: ReferenceMotion
    direct_continuation: bool
    entry_required: bool
    boundary_ready: bool
    reason: str


class ReferenceExhausted(RuntimeError):
    """A requested operation would break an already active physical entry."""


@dataclass(frozen=True)
class ReferenceFrame:
    motion_id: str
    frame_index: int
    timestamp: float
    joint_pos: np.ndarray
    joint_vel: np.ndarray
    body_pos: np.ndarray
    body_quat: np.ndarray
    body_lin_vel: np.ndarray
    body_ang_vel: np.ndarray
    support_phase: str


class ReferenceManager:
    """Own the cursor, six-frame future window, transitions, looping and stops."""
    def __init__(self, motions: Mapping[str, ReferenceMotion], *, hold_ids: Sequence[str] = ()) -> None:
        self._motions = dict(motions)
        if not self._motions:
            raise ValueError("at least one motion is required")
        for key, motion in self._motions.items():
            if key != motion.motion_id:
                raise ValueError("motion mapping keys must equal motion_id")
        self._hold_ids = tuple(hold_ids)
        self._motion: ReferenceMotion | None = None
        self._entry_target: ReferenceMotion | None = None
        self._cursor = 0
        self._pending: list[str] = []
        self._pending_entry: ReferenceMotion | None = None
        self._loop = False
        self._loop_xy = np.zeros(2)
        self._loop_yaw = 0.0
        self._elapsed_ticks = 0
        self._wait_frame: ReferenceFrame | None = None
        self._wait_ticks = 0

    @property
    def waiting_for_continuation(self) -> bool:
        return self._wait_frame is not None

    @property
    def wait_ticks(self) -> int:
        """Reference-clock ticks since the completed source endpoint."""
        return self._wait_ticks

    @property
    def frames_remaining(self) -> int:
        return 0 if self.waiting_for_continuation else self.motion.frame_count - self._cursor

    @property
    def continuation_status(self) -> dict[str, Any]:
        """Bounded reference facts, distinct from captured media and task success."""
        frame, motion = self.current(), self.motion
        waiting = self.waiting_for_continuation
        return {
            "reference_waiting_for_continuation": waiting,
            "reference_wait_ticks": self._wait_ticks,
            "finished_reference": motion.motion_id if waiting else None,
            "finished_source_reference": motion.metadata.get("source_reference_id") if waiting else None,
            "finished_reference_frame_index": motion.frame_count - 1 if waiting else None,
            "finished_reference_timestamp_s": float(motion.timestamps[-1]) if waiting else None,
            "current_reference_frame": {
                "kind": "derived_terminal_wait" if waiting else "reference",
                "motion_id": frame.motion_id, "frame_index": frame.frame_index,
                "timestamp_s": frame.timestamp,
                "timestamp_domain": "wait_elapsed" if waiting else "reference",
                "support_phase": frame.support_phase,
            },
        }

    @property
    def cursor(self) -> int:
        return self._cursor

    @property
    def current_motion_id(self) -> str | None:
        return None if self._motion is None else self._motion.motion_id

    @property
    def motion(self) -> ReferenceMotion:
        """The immutable active motion, including any world alignment."""
        if self._motion is None:
            raise RuntimeError("manager has not been started")
        return self._motion

    @property
    def elapsed_ticks(self) -> int:
        return self._elapsed_ticks

    @property
    def entering(self) -> bool:
        return self._entry_target is not None

    def start(self, motion_id: str, *, loop: bool = False, align_xy: np.ndarray | None = None,
              align_yaw: float = 0.0, entry_motion: ReferenceMotion | None = None) -> None:
        motion = self._motions[motion_id]
        if align_xy is not None or align_yaw:
            motion = align_motion_se2(motion, np.zeros(2) if align_xy is None else align_xy, align_yaw)
        if entry_motion is not None:
            self._check_entry(entry_motion, motion)
        self._entry_target = motion if entry_motion is not None else None
        self._motion = motion if entry_motion is None else entry_motion
        self._cursor, self._loop = 0, loop if entry_motion is None else False
        self._pending.clear()
        self._pending_entry = None
        self._loop_xy[:] = 0.0
        self._loop_yaw = 0.0
        self._elapsed_ticks = 0
        self._wait_frame, self._wait_ticks = None, 0

    def _schedule_endpoint(self) -> ReferenceFrame:
        return self.current() if self.waiting_for_continuation else self._frame(self.motion.frame_count - 1)

    def _check_generic_entry(self, entry: ReferenceMotion, target: ReferenceMotion) -> None:
        """Validate a caller-built bridge without inferring contact or support."""
        if (entry.motion_id in self._motions or entry.frame_count < 2
                or entry.metadata.get("entry_target") != target.motion_id
                or entry.joint_names != target.joint_names or entry.body_names != target.body_names):
            raise ValueError("entry must be transient and name its layout-equivalent target")
        if not np.allclose(np.diff(entry.timestamps), 1.0 / REFERENCE_HZ, rtol=0, atol=1e-8):
            raise ValueError("entry must use the 50 Hz reference clock")
        endpoint = self._schedule_endpoint()
        for name in ("joint_pos", "joint_vel", "body_pos", "body_lin_vel", "body_ang_vel"):
            if not np.allclose(getattr(entry, name)[0], getattr(endpoint, name), rtol=0, atol=1e-6):
                raise ValueError(f"entry start differs from source endpoint {name}")
            if not np.allclose(getattr(entry, name)[-1], getattr(target, name)[0], rtol=0, atol=1e-6):
                raise ValueError(f"entry endpoint differs from target {name}")
        if (not np.allclose(np.abs(np.sum(entry.body_quat[0] * endpoint.body_quat, axis=-1)), 1.0,
                            rtol=0, atol=1e-8)
                or not np.allclose(np.abs(np.sum(entry.body_quat[-1] * target.body_quat[0], axis=-1)),
                                   1.0, rtol=0, atol=1e-8)):
            raise ValueError("entry endpoint orientations differ")

    def _check_entry(self, entry: ReferenceMotion, target: ReferenceMotion) -> None:
        """An episode-local bridge ends at the already aligned hold's frame zero."""
        if (target.motion_id not in self._hold_ids or target.frame_count < 2
                or target.metadata.get("execution_scope") != "initial_wait_only"
                or entry.motion_id in self._motions or entry.frame_count < 2
                or entry.metadata.get("entry_target") != target.motion_id
                or entry.joint_names != target.joint_names or entry.body_names != target.body_names):
            raise ValueError("startup entry must lead to its named initial waiting hold")
        if not np.allclose(np.diff(entry.timestamps), 1.0 / REFERENCE_HZ, rtol=0, atol=1e-8):
            raise ValueError("startup entry must use the 50 Hz reference clock")
        for name in ("joint_pos", "joint_vel", "body_pos", "body_lin_vel", "body_ang_vel"):
            if not np.allclose(getattr(entry, name)[-1], getattr(target, name)[0], rtol=0, atol=1e-6):
                raise ValueError(f"startup entry endpoint differs from hold {name}")
        if not np.allclose(np.abs(np.sum(entry.body_quat[-1] * target.body_quat[0], axis=-1)),
                           1.0, rtol=0, atol=1e-8):
            raise ValueError("startup entry endpoint differs from hold orientations")
        # Startup remains a numerically checked physical bridge.  Catalog graph
        # annotations and support labels are descriptive and do not qualify it.
        self._check_join(entry, target)

    def enqueue(self, motion_id: str) -> None:
        if motion_id not in self._motions:
            raise KeyError(motion_id)
        self._pending.append(motion_id)

    def is_hold(self, motion_id: str) -> bool:
        return motion_id in self._hold_ids

    @property
    def is_holding(self) -> bool:
        return self.is_hold(self.current_motion_id)

    @property
    def queued_ids(self) -> tuple[str, ...]:
        return tuple(self._pending)

    def catalog(self) -> Mapping[str, ReferenceMotion]:
        return MappingProxyType(self._motions)

    def aligned_at_current_endpoint(self, motion_id: str) -> ReferenceMotion:
        """Read-only target alignment used by both scheduling and model preview.

        A queued skill starts after the current motion reaches its final frame, so
        this deliberately anchors to that nominal endpoint rather than the current
        cursor or measured robot root. It never changes the manager or robot.
        """
        source, target = self.motion, self._motions[motion_id]
        if self._same_source_continuation(source, target):
            return self._inherit_source_alignment(source, target)
        root = str(target.metadata.get("root_body", target.body_names[0]))
        si, ti = source.body_index(root), target.body_index(root)
        yaw = float(quaternion_yaw(source.body_quat[-1, si]) - quaternion_yaw(target.body_quat[0, ti]))
        xy = source.body_pos[-1, si, :2] - rotate_se2(target.body_pos[0, ti], yaw)[:2]
        return align_motion_se2(target, xy, yaw)

    @staticmethod
    def _same_source_continuation(source: ReferenceMotion, target: ReferenceMotion) -> bool:
        source_id = source.metadata.get("source_reference_id")
        interval_a, interval_b = source.metadata.get("source_interval_s"), target.metadata.get("source_interval_s")
        return bool(source_id and source_id == target.metadata.get("source_reference_id")
                    and isinstance(interval_a, (list, tuple)) and len(interval_a) == 2
                    and isinstance(interval_b, (list, tuple)) and len(interval_b) == 2
                    and np.isclose(float(interval_a[1]), float(interval_b[0]), rtol=0.0, atol=1e-8)
                    and source.joint_names == target.joint_names and source.body_names == target.body_names)

    @staticmethod
    def _inherit_source_alignment(source: ReferenceMotion,
                                  target: ReferenceMotion) -> ReferenceMotion:
        """Apply exactly one shared source-world transform to the next raw cut."""
        alignment = source.metadata.get("se2_alignment")
        if alignment is None:
            return target
        values = np.asarray(alignment, dtype=np.float64)
        if values.shape != (3,) or not np.all(np.isfinite(values)):
            raise RuntimeError(f"{source.motion_id} has invalid source-world alignment")
        return align_motion_se2(target, values[:2], float(values[2]))

    def preview_schedule(self, motion_id: str) -> SchedulePreview:
        """Preview one proposal without changing the clock or committed path."""
        if self._pending or self._pending_entry is not None:
            raise RuntimeError("another reference proposal is already committed")
        if motion_id not in self._motions:
            raise KeyError(motion_id)
        source, target = self.motion, self._motions[motion_id]
        direct = not self.waiting_for_continuation and self._same_source_continuation(source, target)
        # A late same-source cut keeps the source-world transform, but needs a
        # bridge from the now stationary reference instead of a moving splice.
        aligned = self.aligned_at_current_endpoint(motion_id)
        endpoint = self._schedule_endpoint()
        return SchedulePreview(motion_id, source.motion_id, endpoint, aligned, direct,
                               not direct, self._cursor == source.frame_count - 1,
                               "same-source contiguous cut" if direct else "explicit physical entry required")

    def commit_schedule(self, preview: SchedulePreview, *, entry_motion: ReferenceMotion | None = None) -> None:
        """Commit a previously previewed proposal after physical-entry validation."""
        current = self.preview_schedule(preview.motion_id)
        if (preview.source_motion_id != current.source_motion_id
                or preview.source_endpoint.motion_id != current.source_endpoint.motion_id
                or preview.direct_continuation != current.direct_continuation):
            raise RuntimeError("schedule preview is stale")
        if current.direct_continuation:
            if entry_motion is not None:
                raise ValueError("same-source continuation must not be reanchored through an entry")
        else:
            if entry_motion is None:
                raise RuntimeError("cross-source schedule requires an explicit physical entry")
            self._check_generic_entry(entry_motion, current.aligned_target)
            self._pending_entry = entry_motion
        self._pending.append(preview.motion_id)

    def schedule(self, motion_id: str, *, entry_motion: ReferenceMotion | None = None) -> None:
        """Compatibility wrapper for preview followed by a single commit."""
        self.commit_schedule(self.preview_schedule(motion_id), entry_motion=entry_motion)

    def continue_current(self, motion_id: str) -> None:
        """Validate a stage/hand update that must not restart the active reference."""
        if motion_id != self.current_motion_id or self._pending or self._pending_entry is not None:
            raise RuntimeError("stage-only update requires the current unqueued reference")

    def cancel_scheduled(self) -> None:
        """Cancel a committed proposal only before its physical entry activates."""
        if self._entry_target is not None:
            raise ReferenceExhausted("physical entry has already activated and cannot be cancelled")
        self._pending.clear()
        self._pending_entry = None

    def _check_join(self, source: ReferenceMotion, target: ReferenceMotion) -> None:
        """Enforce declared numerical limits; never bless an arbitrary blend."""
        limits = source.metadata.get("transition_limits")
        support_bodies = source.metadata.get("support_bodies")
        if not isinstance(limits, Mapping) or not support_bodies:
            raise RuntimeError(f"{source.motion_id} lacks support bodies/transition limits")
        try:
            indices = [source.body_index(str(name)) for name in support_bodies]
            max_support = float(limits["max_support_drift_m"])
            max_joint = float(limits["max_joint_jump_rad"])
            max_velocity = float(limits["max_velocity_jump"])
            values = np.asarray((max_support, max_joint, max_velocity))
            if not np.all(np.isfinite(values)) or np.any(values < 0.0):
                raise ValueError("join limits must be finite and nonnegative")
        except (KeyError, TypeError, ValueError) as exc:
            raise RuntimeError(f"invalid transition limits for {source.motion_id}") from exc
        support_drift = np.linalg.norm(target.body_pos[0, indices] - source.body_pos[-1, indices], axis=-1)
        joint_jump = np.max(np.abs(target.joint_pos[0] - source.joint_pos[-1]))
        linear_jump = np.max(np.linalg.norm(target.body_lin_vel[0] - source.body_lin_vel[-1], axis=-1))
        angular_jump = np.max(np.linalg.norm(target.body_ang_vel[0] - source.body_ang_vel[-1], axis=-1))
        if (np.any(support_drift > max_support) or joint_jump > max_joint or
                max(linear_jump, angular_jump) > max_velocity):
            raise RuntimeError(f"join {source.motion_id} -> {target.motion_id} exceeds declared limits")

    def _transition(self, target_id: str, *, repeat_hold: bool = False) -> None:
        assert self._motion is not None
        target = self._motions[target_id]
        if (self._motion.joint_names != target.joint_names
                or self._motion.body_names != target.body_names):
            raise RuntimeError(f"reference layouts differ: {self._motion.motion_id} -> {target_id}")
        # Match target root x/y/yaw to the completed source endpoint. This is a
        # rigid whole-body transform, never a joint/foot blend.
        root = str(target.metadata.get("root_body", target.body_names[0]))
        si, ti = self._motion.body_index(root), target.body_index(root)
        yaw = float(quaternion_yaw(self._motion.body_quat[-1, si]) - quaternion_yaw(target.body_quat[0, ti]))
        rotated_start = rotate_se2(target.body_pos[0, ti], yaw)
        xy = self._motion.body_pos[-1, si, :2] - rotated_start[:2]
        aligned = align_motion_se2(target, xy, yaw)
        self._check_join(self._motion, aligned)
        self._motion = aligned
        self._cursor = 0
        self._loop = repeat_hold

    def _repeat_loop(self) -> None:
        assert self._motion is not None
        root = str(self._motion.metadata.get("root_body", self._motion.body_names[0]))
        ri = self._motion.body_index(root)
        end = self._motion.body_pos[-1, ri]
        # Align a fresh immutable source copy to the endpoint, accumulating the
        # full planar displacement rather than wrapping to the original root.
        source = self._motions[self._motion.motion_id]
        yaw = float(quaternion_yaw(self._motion.body_quat[-1, ri]) - quaternion_yaw(source.body_quat[0, ri]))
        rotated = rotate_se2(source.body_pos[0, ri], yaw)
        xy = end[:2] - rotated[:2]
        self._loop_xy, self._loop_yaw = compose_se2(xy, yaw, np.zeros(2), 0.0)
        repeated = align_motion_se2(source, self._loop_xy, self._loop_yaw)
        self._check_join(self._motion, repeated)
        self._motion = repeated
        self._cursor = 0

    def _advance_boundary(self) -> None:
        assert self._motion is not None
        if self._entry_target is not None:
            # The bridge already emitted target frame zero at its endpoint. Keep
            # its common world anchor and continue at frame one without a pause.
            self._motion, self._entry_target = self._entry_target, None
            self._cursor, self._loop = 1, False
        elif self._pending:
            target_id = self._pending.pop(0)
            if self._pending_entry is not None:
                aligned_target = self.aligned_at_current_endpoint(target_id)
                self._motion, self._pending_entry = self._pending_entry, None
                self._entry_target = aligned_target
                # Entry frame zero equals the already emitted source endpoint.
                self._cursor, self._loop = 1, False
            elif (not self.waiting_for_continuation
                  and self._same_source_continuation(self._motion, self._motions[target_id])):
                self._motion = self._inherit_source_alignment(self._motion, self._motions[target_id])
                self._cursor, self._loop = 0, False
            else:
                raise RuntimeError("committed reference lacks its validated entry")
            self._wait_frame, self._wait_ticks = None, 0
        elif self._loop:
            self._repeat_loop()
        elif self._motion.motion_id in self._hold_ids:
            self._repeat_loop()
        else:
            if self._wait_frame is None:
                endpoint = self._frame(self._motion.frame_count - 1)
                def stationary(value):
                    zeros = np.zeros_like(value)
                    zeros.setflags(write=False)
                    return zeros
                self._wait_frame = replace(
                    endpoint, motion_id=f"terminal_wait:{self._motion.motion_id}",
                    frame_index=0, timestamp=0.0, joint_vel=stationary(endpoint.joint_vel),
                    body_lin_vel=stationary(endpoint.body_lin_vel),
                    body_ang_vel=stationary(endpoint.body_ang_vel), support_phase="unknown")
            self._wait_ticks += 1

    def _frame(self, index: int) -> ReferenceFrame:
        assert self._motion is not None
        m = self._motion
        return ReferenceFrame(m.motion_id, index, float(m.timestamps[index]), m.joint_pos[index],
                              m.joint_vel[index], m.body_pos[index], m.body_quat[index],
                              m.body_lin_vel[index], m.body_ang_vel[index], m.support_phase[index])

    def current(self) -> ReferenceFrame:
        if self._motion is None:
            raise RuntimeError("manager has not been started")
        if self._wait_frame is not None:
            return replace(self._wait_frame, frame_index=self._wait_ticks - 1,
                           timestamp=self._wait_ticks / REFERENCE_HZ)
        return self._frame(self._cursor)

    def future(self, count: int = FUTURE_FRAMES) -> tuple[ReferenceFrame, ...]:
        """Return future offsets [0..count-1] without advancing the real clock.

        A private clock clone follows committed transitions first. An unqueued
        finite source ends in explicitly derived stationary waiting frames; the
        real clock, source arrays and pending proposal are never advanced here.
        """
        if count <= 0 or self._motion is None:
            raise ValueError("manager must be started and count positive")
        preview = object.__new__(ReferenceManager)
        preview._motions = self._motions
        preview._hold_ids = self._hold_ids
        preview._motion = self._motion
        preview._entry_target = self._entry_target
        preview._cursor = self._cursor
        preview._pending = self._pending.copy()
        preview._pending_entry = self._pending_entry
        preview._loop = self._loop
        preview._loop_xy = self._loop_xy.copy()
        preview._loop_yaw = self._loop_yaw
        preview._elapsed_ticks = self._elapsed_ticks
        preview._wait_frame = self._wait_frame
        preview._wait_ticks = self._wait_ticks
        frames = [preview.current()]
        for _ in range(1, count):
            frames.append(preview.tick())
        return tuple(frames)

    def tick(self) -> ReferenceFrame:
        """Advance exactly one 50 Hz control tick and return the new current frame."""
        if self._motion is None:
            raise RuntimeError("manager has not been started")
        if self._cursor + 1 < self._motion.frame_count:
            self._cursor += 1
        else:
            self._advance_boundary()
        frame = self.current()
        self._elapsed_ticks += 1
        return frame
