"""Conservative observed-space selection of real whole-body motion primitives."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Mapping
import numpy as np

from .geometry import apply_se2, quaternion_yaw
from .reference_manager import ReferenceMotion, align_motion_se2


class ObservedVoxels:
    """Short-lived ray observations: missing cells remain unknown, not free."""
    def __init__(self, resolution: float = .08, max_age: float = 2.0, max_cells: int = 100_000):
        if resolution <= 0 or max_age <= 0 or max_cells < 1:
            raise ValueError("invalid voxel map bounds")
        self.resolution, self.max_age, self.max_cells = resolution, max_age, max_cells
        self.cells: dict[tuple[int, int, int], tuple[bool, float]] = {}

    def keys(self, points: np.ndarray) -> np.ndarray:
        return np.floor(np.asarray(points) / self.resolution).astype(np.int64)

    def integrate(self, origin: np.ndarray, surface_points: np.ndarray, timestamp: float) -> None:
        origin = np.asarray(origin, dtype=float)
        p = np.asarray(surface_points, dtype=float)
        if origin.shape != (3,) or p.ndim != 2 or p.shape[1] != 3:
            raise ValueError("expected optical origin[3] and observed surface cloud[N,3]")
        if not np.isfinite(origin).all() or not np.isfinite(p).all():
            raise ValueError("nonfinite depth rays")
        self.cells = {k: v for k, v in self.cells.items() if timestamp - v[1] <= self.max_age}
        free, occupied = set(), set()
        for endpoint in p[::max(1, len(p)//3000)]:
            distance = np.linalg.norm(endpoint - origin)
            if distance <= self.resolution or distance > 6.0:
                continue
            # Half-cell spacing, stopping before the occupied surface voxel.
            fractions = np.arange(0, distance - self.resolution, self.resolution / 2) / distance
            free.update(map(tuple, self.keys(origin + fractions[:, None] * (endpoint - origin))))
            occupied.add(tuple(self.keys(endpoint)))
        for key in free - occupied:
            self.cells[key] = (False, timestamp)
        for key in occupied:
            self.cells[key] = (True, timestamp)
        if len(self.cells) > self.max_cells:
            ordered = sorted(self.cells, key=lambda k: self.cells[k][1])
            for key in ordered[:len(self.cells)-self.max_cells]:
                del self.cells[key]

    def all_free(self, points: np.ndarray, now: float) -> bool:
        for key in set(map(tuple, self.keys(points))):
            observed = self.cells.get(key)
            if observed is None or observed[0] or now - observed[1] > self.max_age:
                return False
        return True


@dataclass(frozen=True)
class PrimitiveCandidate:
    """Observed-root-relative facts for one executable primitive.

    This is analysis only: ordering and score do not select a reference.  A false
    ``clearance_observed`` also covers unknown space, because unknown is not free.
    """
    reference_id: str
    endpoint_xy: tuple[float, float]
    endpoint_yaw: float
    relative_displacement: tuple[float, float]
    relative_heading: float
    goal_distance: float | None
    goal_heading_error: float | None
    clearance_observed: bool | None


class LocalNavigator:
    def __init__(self, motions: list[ReferenceMotion], *, root_link: str = "pelvis",
                 heading_weight: float = .25):
        self.motions = motions
        self._motions_by_id = {motion.motion_id: motion for motion in motions}
        if len(self._motions_by_id) != len(motions):
            raise ValueError("motion ids must be unique")
        self.root_link = root_link
        self.heading_weight = heading_weight

    def enumerate_candidates(self, current_xy: np.ndarray, current_yaw: float, *,
                             previous_motion: str, support_phase: str, carrying: bool,
                             aligned_motions: Mapping[str, ReferenceMotion] | None = None,
                             occupied: ObservedVoxels | None = None, now: float | None = None,
                             envelope_local: np.ndarray | None = None,
                             goal_xy: np.ndarray | None = None,
                             goal_yaw: float | None = None) -> tuple[PrimitiveCandidate, ...]:
        """Return candidate facts without choosing, scheduling, or moving anything.

        Clearance is ``None`` unless a current observed voxel map, timestamp and
        conservative robot/carry envelope are all supplied.  Goal fields are
        likewise optional; neither missing value is interpreted as success.
        """
        xy = np.asarray(current_xy, dtype=float)
        if (xy.shape != (2,) or not np.isfinite(xy).all() or not np.isfinite(current_yaw)
                or not isinstance(previous_motion, str) or not isinstance(support_phase, str)):
            raise ValueError("finite observed root pose and transition labels are required")
        if (occupied is None) != (now is None) or (occupied is None) != (envelope_local is None):
            raise ValueError("clearance analysis requires map, time and envelope together")
        envelope = None
        if envelope_local is not None:
            envelope = np.asarray(envelope_local, dtype=float)
            if (envelope.ndim != 2 or envelope.shape[1] != 3 or len(envelope) == 0
                    or not np.isfinite(envelope).all() or not np.isfinite(now)):
                raise ValueError("a finite nonempty clearance envelope and time are required")
        goal = None if goal_xy is None else np.asarray(goal_xy, dtype=float)
        if goal is not None and (goal.shape != (2,) or not np.isfinite(goal).all()):
            raise ValueError("goal_xy must be finite [2]")
        if goal_yaw is not None and not np.isfinite(goal_yaw):
            raise ValueError("goal_yaw must be finite")

        if aligned_motions is not None:
            unknown = set(aligned_motions) - set(self._motions_by_id)
            if unknown:
                raise ValueError(f"aligned motions are not in the catalog: {sorted(unknown)}")
        rows = []
        for motion in self.motions:
            root = motion.body_names.index(self.root_link)
            supplied = None if aligned_motions is None else aligned_motions.get(motion.motion_id)
            if supplied is None:
                start_xy = motion.body_pos[0, root, :2]
                yaw_delta = current_yaw - float(quaternion_yaw(motion.body_quat[0, root]))
                rotated_start = apply_se2(np.r_[start_xy, 0.], np.zeros(2), yaw_delta)[:2]
                aligned = align_motion_se2(motion, xy - rotated_start, yaw_delta)
            else:
                if supplied.motion_id != motion.motion_id or supplied.body_names != motion.body_names:
                    raise ValueError("aligned candidate must preserve motion identity and named bodies")
                aligned = supplied
            end_xy = aligned.body_pos[-1, root, :2]
            end_yaw = float(quaternion_yaw(aligned.body_quat[-1, root]))
            displacement_w = end_xy - xy
            c, s = np.cos(current_yaw), np.sin(current_yaw)
            displacement_local = np.array((c * displacement_w[0] + s * displacement_w[1],
                                           -s * displacement_w[0] + c * displacement_w[1]))
            relative_heading = float(np.arctan2(np.sin(end_yaw-current_yaw),
                                                np.cos(end_yaw-current_yaw)))
            clearance = None
            if envelope is not None:
                clearance = True
                for pos, quat in zip(aligned.body_pos[:, root], aligned.body_quat[:, root]):
                    volume = apply_se2(envelope, pos[:2], float(quaternion_yaw(quat)))
                    volume[:, 2] += pos[2]
                    if not occupied.all_free(volume, float(now)):
                        clearance = False
                        break
            distance = None if goal is None else float(np.linalg.norm(end_xy-goal))
            heading_error = None if goal_yaw is None else float(np.arctan2(
                np.sin(end_yaw-goal_yaw), np.cos(end_yaw-goal_yaw)))
            rows.append(PrimitiveCandidate(
                motion.motion_id, tuple(map(float, end_xy)), end_yaw,
                tuple(map(float, displacement_local)), relative_heading, distance,
                heading_error, clearance,
            ))
        return tuple(rows)
