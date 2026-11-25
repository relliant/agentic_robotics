"""Bounded Cartesian edits of immutable full-body references."""
from __future__ import annotations

from dataclasses import replace
from typing import Mapping

import numpy as np

from .geometry import quaternion_conjugate, quaternion_rotate
from .reference_manager import ReferenceMotion


class ReferenceEditError(ValueError):
    pass


def bounded_tcp_edit(
    motion: ReferenceMotion,
    tcp_targets: Mapping[str, np.ndarray],
    *,
    max_displacement: float,
    editable_bodies: tuple[str, ...] = ("left_wrist", "right_wrist"),
    preserve_wrist_orientation: bool = True,
) -> ReferenceMotion:
    """Replace selected TCP/wrist positions within a strict displacement bound.

    This geometric editor intentionally does not claim IK feasibility. It edits
    only named links, retains their aligned demonstration orientation by default,
    and leaves every unedited link and all joint channels bit-for-bit equivalent.
    Callers must provide support/clearance feasibility checks before execution.
    """
    if max_displacement < 0.0 or not np.isfinite(max_displacement):
        raise ReferenceEditError("max_displacement must be finite and non-negative")
    unknown = set(tcp_targets) - set(editable_bodies)
    if unknown:
        raise ReferenceEditError(f"links are not editable: {sorted(unknown)}")
    body_pos = motion.body_pos.copy()
    for name, target_value in tcp_targets.items():
        try:
            index = motion.body_index(name)
        except ValueError as exc:
            raise ReferenceEditError(f"unknown body {name!r}") from exc
        target = np.asarray(target_value, dtype=np.float64)
        if target.shape == (3,):
            target = np.broadcast_to(target, (motion.frame_count, 3))
        if target.shape != (motion.frame_count, 3) or not np.all(np.isfinite(target)):
            raise ReferenceEditError(f"target for {name} must be [3] or [T,3] and finite")
        delta = target - motion.body_pos[:, index]
        distance = np.linalg.norm(delta, axis=-1)
        if np.any(distance > max_displacement + 1e-12):
            raise ReferenceEditError(
                f"{name} edit exceeds {max_displacement:g} m (max {distance.max():g} m)")
        body_pos[:, index] = target
    body_lin_vel = motion.body_lin_vel.copy()
    for name in tcp_targets:
        i = motion.body_index(name)
        body_lin_vel[:, i] = (np.gradient(body_pos[:, i], motion.timestamps, axis=0)
                              if motion.frame_count > 1 else 0.0)
    metadata = {**motion.metadata, "tcp_edits": tuple(tcp_targets),
                "max_tcp_displacement": float(max_displacement),
                "wrist_orientation_preserved": bool(preserve_wrist_orientation)}
    if not preserve_wrist_orientation:
        raise ReferenceEditError("orientation edits require an explicit bounded orientation API")
    return replace(motion, body_pos=body_pos, body_lin_vel=body_lin_vel, metadata=metadata)


class TcpReferenceBias:
    """Carry executed TCP offsets with the reference root, not world axes.

    This editing view has no magnitude policy: each successful fast residual is
    retained until an explicit release. It never advances a clock or mutates the
    original demonstration. All time arguments come from ReferenceManager.
    Release uses a quintic ramp with zero endpoint derivatives.
    """
    def __init__(self):
        self._local = np.zeros((2, 3), dtype=float)
        self._release_start: int | None = None
        self._release_ticks = 0

    def reset(self) -> None:
        self._local[:] = 0.0
        self._release_start = None
        self._release_ticks = 0

    def _weight(self, ticks: np.ndarray) -> np.ndarray:
        if self._release_start is None:
            return np.ones_like(ticks, dtype=float)
        t = np.clip((ticks - self._release_start) / self._release_ticks, 0, 1)
        return 1 - (10 * t**3 - 15 * t**4 + 6 * t**5)

    @staticmethod
    def _valid_ticks(ticks: np.ndarray, *, count: int) -> np.ndarray:
        try:
            clocks = np.asarray(ticks, dtype=float)
        except (TypeError, ValueError) as exc:
            raise ValueError("expected finite nonnegative integer reference ticks") from exc
        if (clocks.shape != (count,) or not np.isfinite(clocks).all()
                or np.any(clocks < 0) or np.any(clocks != np.floor(clocks))):
            raise ValueError("expected finite nonnegative integer reference ticks")
        return clocks

    @staticmethod
    def _normalized_quaternions(quaternions: np.ndarray) -> np.ndarray:
        try:
            quats = np.asarray(quaternions, dtype=float)
        except (TypeError, ValueError) as exc:
            raise ValueError("expected finite nonzero root quaternions[T,4]") from exc
        if quats.ndim != 2 or quats.shape[1] != 4 or not np.isfinite(quats).all():
            raise ValueError("expected finite nonzero root quaternions[T,4]")
        # Nested hypot avoids squaring overflow for valid large finite values.
        norms = np.hypot(np.hypot(quats[:, 0], quats[:, 1]),
                         np.hypot(quats[:, 2], quats[:, 3]))
        if not np.isfinite(norms).all() or np.any(norms == 0.0):
            raise ValueError("expected finite nonzero root quaternions[T,4]")
        return quats / norms[:, None]

    def world_offsets(self, root_quaternions: np.ndarray, ticks: np.ndarray) -> np.ndarray:
        quats = self._normalized_quaternions(root_quaternions)
        clocks = self._valid_ticks(ticks, count=len(quats))
        # Validate clocks before calculating a release weight. A large local bias
        # remains allowed, but a nonfinite rotated result is not a control target.
        with np.errstate(over="raise", invalid="raise"):
            try:
                offsets = (quaternion_rotate(quats[:, None, :], self._local[None, :, :])
                           * self._weight(clocks)[:, None, None])
            except FloatingPointError as exc:
                raise ReferenceEditError("TCP bias world offset arithmetic is not finite") from exc
        if not np.all(np.isfinite(offsets)):
            raise ReferenceEditError("TCP bias world offset arithmetic is not finite")
        return offsets

    def absorb(self, residual_world: np.ndarray, root_quaternion: np.ndarray, *, tick: int) -> None:
        """Add the actual residual to the editing view before clearing the actor.

        The first command is unchanged: edited nominal + zero residual equals
        the previous edited nominal + executed residual, at this same frame.
        Candidate arithmetic and all validation complete before this view changes.
        """
        value = np.asarray(residual_world, dtype=float)
        quat = np.asarray(root_quaternion, dtype=float)
        if (value.shape != (2, 3) or quat.shape != (4,)
                or not np.isfinite(value).all() or not np.isfinite(quat).all()):
            raise ValueError("handoff needs finite left/right offsets[2,3] and root quaternion[4]")
        # Validate the clock and normalize before any candidate arithmetic.
        clocks = self._valid_ticks(np.asarray([tick]), count=1)
        normalized = self._normalized_quaternions(quat[None])[0]
        weight = self._weight(clocks)[0]
        with np.errstate(over="raise", invalid="raise"):
            try:
                candidate = (self._local * weight
                             + quaternion_rotate(quaternion_conjugate(normalized), value))
            except (FloatingPointError, ValueError) as exc:
                raise ReferenceEditError("accumulated TCP bias arithmetic is not finite") from exc
        if not np.all(np.isfinite(candidate)):
            raise ReferenceEditError("accumulated TCP bias arithmetic is not finite")
        self._local = candidate
        self._release_start = None
        self._release_ticks = 0

    def release(self, *, tick: int, duration_ticks: int, max_step_m: float) -> None:
        if (isinstance(tick, bool) or int(tick) != tick or tick < 0
                or isinstance(duration_ticks, bool) or int(duration_ticks) != duration_ticks or duration_ticks < 1
                or not np.isfinite(max_step_m) or max_step_m <= 0):
            raise ValueError("release needs nonnegative clock, positive duration and step bound")
        weight = self._weight(np.asarray(tick))
        with np.errstate(over="raise", invalid="raise"):
            try:
                local = self._local * weight
                # hypot avoids overflow in the norm used to derive the required
                # duration, even for unusually large but finite accumulated edits.
                distances = np.hypot(np.hypot(local[:, 0], local[:, 1]), local[:, 2])
            except FloatingPointError as exc:
                raise ReferenceEditError("bias release arithmetic is not finite") from exc
        if not np.all(np.isfinite(local)) or not np.all(np.isfinite(distances)):
            raise ReferenceEditError("bias release arithmetic is not finite")
        try:
            required = int(np.ceil(1.875 * float(np.max(distances)) / max_step_m))
        except (FloatingPointError, OverflowError, ValueError) as exc:
            raise ReferenceEditError("bias release duration overflow") from exc
        self._local = local
        self._release_start = int(tick)
        self._release_ticks = max(int(duration_ticks), required)


class PlannedTcpOffset:
    """Model-requested nominal edit with a rate-bounded quintic clock slew.

    Magnitude is intentionally not bounded here: nominal offsets are model-owned.
    Only finite numeric values and the continuous 0.008 m/tick slew constraint are
    execution invariants. This editor does not assert IK or collision feasibility.
    """
    def __init__(self, *, max_step_m: float = .008, duration_ticks: int = 80):
        if (not np.isfinite(max_step_m) or max_step_m <= 0
                or type(duration_ticks) is not int or duration_ticks < 80):
            raise ValueError("planned offset needs a positive finite step bound and >=80 base ticks")
        self.max_step_m = float(max_step_m)
        self.duration_ticks = duration_ticks
        self.reset()

    def reset(self) -> None:
        self._start = np.zeros((2, 3))
        self._target = np.zeros((2, 3))
        self._tick = 0
        self._active_duration_ticks = self.duration_ticks

    def _local(self, ticks: np.ndarray) -> np.ndarray:
        t = np.clip((ticks - self._tick) / self._active_duration_ticks, 0, 1)
        weight = 10*t**3 - 15*t**4 + 6*t**5
        return self._start + weight[..., None, None] * (self._target - self._start)

    def _duration_for(self, start: np.ndarray, target: np.ndarray) -> int:
        with np.errstate(over="raise", invalid="raise"):
            try:
                max_hand_distance = float(np.max(np.linalg.norm(target - start, axis=-1)))
                required = 1.875 * max_hand_distance / self.max_step_m
            except FloatingPointError as exc:
                raise ReferenceEditError("model-planned TCP offset duration overflow") from exc
        if not np.isfinite(required):
            raise ReferenceEditError("model-planned TCP offset duration overflow")
        try:
            return max(self.duration_ticks, int(np.ceil(required)))
        except (OverflowError, ValueError) as exc:
            raise ReferenceEditError("model-planned TCP offset duration overflow") from exc

    def set_target(self, target: np.ndarray, *, tick: int) -> None:
        target = np.asarray(target, dtype=float)
        if (target.shape != (2, 3) or not np.isfinite(target).all()
                or type(tick) is not int or tick < self._tick):
            raise ReferenceEditError("invalid model-planned TCP offset or reference clock")
        if np.array_equal(target, self._target):
            return
        start = self._local(np.asarray(tick)).copy()
        duration = self._duration_for(start, target)
        self._start = start
        self._target = target.copy()
        self._tick = tick
        self._active_duration_ticks = duration

    def state(self, *, tick: int) -> dict:
        if type(tick) is not int or tick < self._tick:
            raise ValueError("invalid planned offset reference clock")
        return {"current_local_m": self._local(np.asarray(tick)).tolist(),
                "target_local_m": self._target.tolist(),
                "settled": bool(tick >= self._tick + self._active_duration_ticks
                                or np.array_equal(self._start, self._target)),
                "duration_ticks": self._active_duration_ticks}

    def world_offsets(self, root_quaternions: np.ndarray, ticks: np.ndarray) -> np.ndarray:
        quats, ticks = np.asarray(root_quaternions, dtype=float), np.asarray(ticks)
        if (ticks.ndim != 1 or quats.shape != (len(ticks), 4)
                or not np.isfinite(quats).all() or not np.isfinite(ticks).all()
                or np.any(ticks < self._tick) or np.any(ticks != np.floor(ticks))):
            raise ValueError("planned offset needs valid root poses and reference ticks")
        return quaternion_rotate(quats[:, None, :], self._local(ticks))


class ReferenceEditor:
    """State-free facade used by composition code."""
    def edit_tcp(self, motion: ReferenceMotion, tcp_targets: Mapping[str, np.ndarray], *,
                 max_displacement: float,
                 editable_bodies: tuple[str, ...] = ("left_wrist", "right_wrist")) -> ReferenceMotion:
        return bounded_tcp_edit(motion, tcp_targets, max_displacement=max_displacement,
                                editable_bodies=editable_bodies)
