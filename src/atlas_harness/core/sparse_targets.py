"""Continuous, source-free sparse world-pose targets for ScaleBFM modes 1 and 2.

This module deliberately owns only nominal target generation.  It has no motion
catalog, simulator, actor, or reference-motion dependency.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import ceil, cos, isfinite, sin, sqrt
from typing import Any, Mapping

import numpy as np

from .reference_entry import _quintic as _hermite_quintic

_TICK_S = 0.02
_MAX_TCP_STEP_M = 0.008
_TCP_NAMES = ("left_tcp", "right_tcp")


@dataclass(frozen=True)
class _Pose:
    position_m: np.ndarray
    quaternion_wxyz: np.ndarray


@dataclass(frozen=True)
class _Curve:
    start_tick: int
    duration_ticks: int
    start: _Pose
    end: _Pose
    position_velocity: np.ndarray
    rotation_velocity: np.ndarray


def _as_vector(value: Any, size: int, field: str) -> np.ndarray:
    if not isinstance(value, (list, tuple, np.ndarray)) or len(value) != size:
        raise ValueError(f"{field} must be a length-{size} sequence")
    vector = np.asarray(value, dtype=np.float64)
    if vector.shape != (size,) or not np.isfinite(vector).all():
        raise ValueError(f"{field} must contain only finite numeric values")
    return vector


def _normalize(quaternion: Any) -> np.ndarray:
    q = _as_vector(quaternion, 4, "quaternion_wxyz")
    norm = float(np.linalg.norm(q))
    if not isfinite(norm) or norm <= 1e-12:
        raise ValueError("quaternion_wxyz must have non-zero finite norm")
    q = q / norm
    # This canonicalizes externally supplied q/-q without changing rotations.
    if q[0] < 0.0:
        q = -q
    return q


def _multiply(left: np.ndarray, right: np.ndarray) -> np.ndarray:
    lw, lx, ly, lz = left
    rw, rx, ry, rz = right
    return np.array((
        lw * rw - lx * rx - ly * ry - lz * rz,
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
    ))


def _conjugate(q: np.ndarray) -> np.ndarray:
    return np.array((q[0], -q[1], -q[2], -q[3]))


def _exp(rotation: np.ndarray) -> np.ndarray:
    angle = float(np.linalg.norm(rotation))
    if angle < 1e-12:
        return _normalize(np.array((1.0, *(0.5 * rotation))))
    return np.concatenate(([cos(angle / 2.0)], sin(angle / 2.0) * rotation / angle))


def _log(q: np.ndarray) -> np.ndarray:
    q = _normalize(q)
    # The canonical scalar sign above selects the shortest arc, including near pi.
    length = float(np.linalg.norm(q[1:]))
    if length < 1e-12:
        return 2.0 * q[1:]
    return (2.0 * np.arctan2(length, q[0])) * q[1:] / length


def _rotate(q: np.ndarray, vector: np.ndarray) -> np.ndarray:
    return _multiply(_multiply(q, np.concatenate(([0.0], vector))), _conjugate(q))[1:]


def _left_jacobian(rotation: np.ndarray) -> np.ndarray:
    angle = float(np.linalg.norm(rotation))
    skew = np.array(((0.0, -rotation[2], rotation[1]), (rotation[2], 0.0, -rotation[0]), (-rotation[1], rotation[0], 0.0)))
    if angle < 1e-6:
        return np.eye(3) + 0.5 * skew + skew @ skew / 6.0
    return np.eye(3) + (1.0 - cos(angle)) * skew / angle**2 + (angle - sin(angle)) * (skew @ skew) / angle**3


def _quintic(position: np.ndarray, velocity: np.ndarray, end: np.ndarray, duration: float, time: float) -> tuple[np.ndarray, np.ndarray]:
    """Use the shared zero-acceleration quintic Hermite numerical primitive."""
    values, derivatives = _hermite_quintic(
        position, end, velocity, np.zeros_like(velocity), duration, np.array([time / duration])
    )
    return values[0], derivatives[0]


class SparseTargets:
    """Fixed-mode, 50 Hz sparse nominal target generator.

    ``future`` is a pure preview; only ``tick`` advances ``elapsed_ticks``.  Each
    target update atomically replaces only the supplied parts, starting at the
    current generated pose rather than a measured pose or an earlier command.
    """

    def __init__(self, mode: int) -> None:
        if isinstance(mode, bool) or not isinstance(mode, int) or mode not in (1, 2):
            raise ValueError("SparseTargets mode must be integer 1 or 2")
        self._mode = mode
        self.elapsed_ticks = 0
        self._curves: dict[str, _Curve] = {}
        self._target_id = 0
        self._initialized = False

    @property
    def mode(self) -> int:
        """The immutable sparse conditioning mode selected at construction."""
        return self._mode

    @property
    def settled(self) -> bool:
        return self._initialized and all(
            self.elapsed_ticks >= curve.start_tick + curve.duration_ticks
            for curve in self._curves.values()
        )

    @property
    def status(self) -> dict[str, Any]:
        poses = self._poses_at(self.elapsed_ticks)
        goals = {name: self._public_pose(curve.end) for name, curve in self._curves.items()}
        return {
            "target_id": self._target_id,
            "settled": self.settled,
            "target_state": "held" if self.settled else "interpolating",
            "duration_s": max((curve.duration_ticks for curve in self._curves.values()), default=0) * _TICK_S,
            "targets": goals,
            "model_goal": goals,
            "interpolated_nominal": self._public_poses(poses),
            "elapsed_ticks": self.elapsed_ticks,
        }

    def reset(self, poses: Mapping[str, Mapping[str, Any]]) -> None:
        required = set(_TCP_NAMES) | ({"pelvis"} if self._mode == 2 else set())
        if not isinstance(poses, Mapping) or set(poses) != required:
            raise ValueError(f"reset poses must name exactly {sorted(required)}")
        parsed = {name: self._parse_pose(value) for name, value in poses.items()}
        self.elapsed_ticks = 0
        self._target_id = 0
        self._curves = {
            name: _Curve(0, 0, pose, pose, np.zeros(3), np.zeros(3))
            for name, pose in parsed.items()
        }
        self._initialized = True

    def hold(self, poses: Mapping[str, Mapping[str, Any]]) -> None:
        """Replace all curves with the last commanded poses without resetting the clock."""
        if not self._initialized:
            raise RuntimeError("Call reset before hold")
        if not isinstance(poses, Mapping) or set(poses) != set(self._curves):
            raise ValueError("hold poses must name every controlled target")
        parsed = {name: self._parse_pose(value) for name, value in poses.items()}
        self._curves = {name: _Curve(self.elapsed_ticks, 0, pose, pose, np.zeros(3), np.zeros(3))
                        for name, pose in parsed.items()}
        self._target_id += 1

    def set_targets(self, world_targets: Mapping[str, Mapping[str, Any]], duration_s: float | None = None) -> None:
        if not self._initialized:
            raise RuntimeError("Call reset before set_targets")
        if not isinstance(world_targets, Mapping) or not world_targets:
            raise ValueError("world_targets must be a non-empty mapping")
        allowed = set(self._curves)
        if any(name not in allowed for name in world_targets):
            raise ValueError(f"world_targets names must be a subset of {sorted(allowed)}")
        if duration_s is None:
            requested_s = 2.0
        elif isinstance(duration_s, bool) or not isinstance(duration_s, (int, float)) or not isfinite(duration_s) or duration_s <= 0.0:
            raise ValueError("duration_s must be a finite positive number")
        else:
            requested_s = float(duration_s)

        # Validate all inputs before mutating any installed target.
        current = self._poses_at(self.elapsed_ticks)
        parsed: dict[str, _Pose] = {}
        for name, target in world_targets.items():
            if (not isinstance(target, Mapping) or "position_m" not in target
                    or set(target) - {"position_m", "quaternion_wxyz"}):
                raise ValueError(f"target {name!r} must contain position_m and optional quaternion_wxyz only")
            # An omitted orientation keeps the prior command goal, not a moving
            # measured/generated sample from the old curve.
            orientation = target.get("quaternion_wxyz", self._curves[name].end.quaternion_wxyz)
            parsed[name] = _Pose(_as_vector(target["position_m"], 3, "position_m"), _normalize(orientation))

        duration_ticks = max(1, int(ceil(requested_s / _TICK_S)))
        derivatives: dict[str, tuple[np.ndarray, np.ndarray]] = {}
        for name, target in parsed.items():
            old_curve = self._curves[name]
            _, position_velocity, world_rotation_velocity = self._evaluate(old_curve, self.elapsed_ticks)
            rotation_velocity = _rotate(_conjugate(current[name].quaternion_wxyz), world_rotation_velocity)
            derivatives[name] = position_velocity, rotation_velocity
            if name in _TCP_NAMES:
                distance = float(np.linalg.norm(target.position_m - current[name].position_m))
                # For a zero-end-velocity quintic, |p'| <= |v0| + 1.875
                # |delta|/T.  This analytic bound includes carried velocity
                # and holds for reversals; unlike retry-based solvers it has a
                # single finite calculation.
                speed = float(np.linalg.norm(position_velocity))
                available_speed = _MAX_TCP_STEP_M / _TICK_S - speed
                if available_speed <= 1e-12:
                    raise ValueError("inherited TCP velocity exceeds the 50 Hz generated-step limit")
                # Add one 50 Hz sample after rounding so a source generated by
                # this class never lands exactly on the 0.4 m/s limiting slope.
                candidate = max(duration_ticks, 1 + int(ceil(1.875 * distance / (_TICK_S * available_speed))))
                duration_ticks = max(duration_ticks, candidate)

        updated = dict(self._curves)
        for name, target in parsed.items():
            position_velocity, rotation_velocity = derivatives[name]
            updated[name] = _Curve(
                self.elapsed_ticks, duration_ticks, current[name], target,
                position_velocity, rotation_velocity,
            )
        self._curves = updated
        self._target_id += 1

    def future(self, count: int) -> list[dict[str, dict[str, tuple[float, ...]]]]:
        if not self._initialized:
            raise RuntimeError("Call reset before future")
        if isinstance(count, bool) or not isinstance(count, int) or count < 0:
            raise ValueError("count must be a non-negative integer")
        return [self._public_poses(self._poses_at(self.elapsed_ticks + index)) for index in range(count)]

    def tick(self) -> dict[str, Any]:
        if not self._initialized:
            raise RuntimeError("Call reset before tick")
        self.elapsed_ticks += 1
        return self.status

    def _poses_at(self, tick: int) -> dict[str, _Pose]:
        return {name: self._evaluate(curve, tick)[0] for name, curve in self._curves.items()}

    @staticmethod
    def _parse_pose(value: Mapping[str, Any]) -> _Pose:
        if not isinstance(value, Mapping) or set(value) != {"position_m", "quaternion_wxyz"}:
            raise ValueError("pose must contain exactly position_m and quaternion_wxyz")
        return _Pose(_as_vector(value["position_m"], 3, "position_m"), _normalize(value["quaternion_wxyz"]))

    @staticmethod
    def _public_pose(pose: _Pose) -> dict[str, tuple[float, ...]]:
        return {"position_m": tuple(float(value) for value in pose.position_m), "quaternion_wxyz": tuple(float(value) for value in pose.quaternion_wxyz)}

    def _public_poses(self, poses: Mapping[str, _Pose]) -> dict[str, dict[str, tuple[float, ...]]]:
        return {name: self._public_pose(pose) for name, pose in poses.items()}

    @staticmethod
    def _evaluate(curve: _Curve, tick: int) -> tuple[_Pose, np.ndarray, np.ndarray]:
        if curve.duration_ticks == 0 or tick >= curve.start_tick + curve.duration_ticks:
            return curve.end, np.zeros(3), np.zeros(3)
        if tick <= curve.start_tick:
            return (curve.start, curve.position_velocity,
                    _rotate(curve.start.quaternion_wxyz, curve.rotation_velocity))
        duration = curve.duration_ticks * _TICK_S
        time = (tick - curve.start_tick) * _TICK_S
        position, velocity = _quintic(curve.start.position_m, curve.position_velocity, curve.end.position_m, duration, time)
        relative_end = _log(_multiply(_conjugate(curve.start.quaternion_wxyz), curve.end.quaternion_wxyz))
        rotation, rotation_velocity = _quintic(np.zeros(3), curve.rotation_velocity, relative_end, duration, time)
        orientation = _normalize(_multiply(curve.start.quaternion_wxyz, _exp(rotation)))
        # ``rotation_velocity`` is the tangent-space derivative.  Convert it to
        # world angular velocity so a replacement curve begins C1 in SO(3).
        angular_velocity = _rotate(curve.start.quaternion_wxyz, _left_jacobian(rotation) @ rotation_velocity)
        return _Pose(position, orientation), velocity, angular_velocity
