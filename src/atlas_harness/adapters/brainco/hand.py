"""Simulation-only six-channel control for articulated BrainCo Revo2 hands."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Mapping, Sequence

import numpy as np

CHANNELS = ("thumb_flex", "thumb_opposition", "index", "middle", "ring", "pinky")
CHANNEL_TO_JOINT = {
    "thumb_flex": "thumb_proximal_joint",
    "thumb_opposition": "thumb_metacarpal_joint",
    "index": "index_proximal_joint",
    "middle": "middle_proximal_joint",
    "ring": "ring_proximal_joint",
    "pinky": "pinky_proximal_joint",
}
MIMIC = {
    "thumb_distal_joint": ("thumb_proximal_joint", 1.0945, 0.0),
    "index_distal_joint": ("index_proximal_joint", 1.131, 0.0),
    "middle_distal_joint": ("middle_proximal_joint", 1.267, 0.0),
    "ring_distal_joint": ("ring_proximal_joint", 1.252, 0.0),
    "pinky_distal_joint": ("pinky_proximal_joint", 1.271, 0.0),
}


class HandStage(str, Enum):
    OPEN = "open"
    PRESHAPE = "preshape"
    CLOSE = "close"
    CARRY = "carry"
    RELEASE = "release"


@dataclass(frozen=True)
class HandCommand:
    stage: HandStage
    normalized: Mapping[str, float]
    independent_joints: Mapping[str, float]
    all_revolute_joints: Mapping[str, float]
    complete: bool


class HandController:
    """Smooth stage interpolation without any hardware transport or imports."""

    def __init__(self, config: Mapping[str, object], *, side: str, control_dt: float = 0.02):
        if side not in {"left", "right"}:
            raise ValueError("side must be 'left' or 'right'")
        self.side = side
        self.dt = float(control_dt)
        hand_cfg = config["hands"][side]  # type: ignore[index]
        self._limits = hand_cfg["joint_limits_rad"]  # type: ignore[index]
        self._poses = config["sim_only_poses"]  # type: ignore[index]
        self._durations = config["stage_duration_s"]  # type: ignore[index]
        self.reset()

    def reset(self) -> None:
        """Reset the simulated open-hand interpolation only at an episode reset."""
        self._value = np.array([float(self._poses["open"][name]) for name in CHANNELS])
        self._start = self._value.copy()
        self._target = self._value.copy()
        self._elapsed = 0.0
        self._duration = 0.0
        self._stage = HandStage.OPEN

    def hold(self) -> None:
        """Stop interpolation at the last generated command."""
        self._start = self._value.copy()
        self._target = self._value.copy()
        self._elapsed = self._duration = 0.0

    def set_stage(self, stage: HandStage | str) -> None:
        stage = HandStage(stage)
        pose_name = "open" if stage is HandStage.RELEASE else stage.value
        target = np.array([float(self._poses[pose_name][name]) for name in CHANNELS])
        if np.any((target < 0.0) | (target > 1.0)):
            raise ValueError(f"sim-only pose {pose_name} is outside [0, 1]")
        if stage != self._stage or not np.array_equal(target, self._target):
            self._start = self._value.copy()
            self._target = target
            self._elapsed = 0.0
            self._duration = float(self._durations[stage.value])
            self._stage = stage

    def step(self) -> HandCommand:
        self._elapsed = min(self._elapsed + self.dt, self._duration)
        t = 1.0 if self._duration <= 0.0 else self._elapsed / self._duration
        blend = t * t * (3.0 - 2.0 * t)
        self._value = self._start + blend * (self._target - self._start)
        normalized = dict(zip(CHANNELS, self._value.tolist(), strict=True))
        independent: dict[str, float] = {}
        for channel, suffix in CHANNEL_TO_JOINT.items():
            joint = f"{self.side}_{suffix}"
            lo, hi = self._limits[joint]
            independent[joint] = float(lo) + normalized[channel] * (float(hi) - float(lo))
        all_joints = expand_mimic(independent, self.side)
        return HandCommand(self._stage, normalized, independent, all_joints, t >= 1.0)


def expand_mimic(independent: Mapping[str, float], side: str) -> dict[str, float]:
    """Expand six named controls to all eleven URDF revolute joints."""
    result = dict(independent)
    for child_suffix, (parent_suffix, multiplier, offset) in MIMIC.items():
        parent = f"{side}_{parent_suffix}"
        child = f"{side}_{child_suffix}"
        if parent not in result:
            raise KeyError(f"missing independent Revo2 target: {parent}")
        result[child] = result[parent] * multiplier + offset
    return result


def targets_in_articulation_order(
    joint_names: Sequence[str], body_targets: Mapping[str, float], hands: Sequence[HandCommand]
) -> np.ndarray:
    """Join body and hand targets strictly by articulation joint names."""
    named = dict(body_targets)
    for command in hands:
        named.update(command.all_revolute_joints)
    missing = [name for name in joint_names if name not in named]
    if missing:
        raise KeyError(f"targets missing articulation joints: {missing}")
    return np.asarray([named[name] for name in joint_names], dtype=np.float32)
