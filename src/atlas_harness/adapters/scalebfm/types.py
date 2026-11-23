"""Typed tensor containers for the frozen ScaleBFM tracker boundary."""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, Sequence

if TYPE_CHECKING:
    from torch import Tensor


@dataclass(frozen=True)
class RobotState:
    """Measured G1 body state. All tensors are batched and use configured joint order."""

    root_pos_world: Tensor  # [B, 3]
    root_quat_wxyz: Tensor  # [B, 4]
    base_ang_vel_body: Tensor  # [B, 3]
    joint_pos: Tensor  # [B, 29]
    joint_vel: Tensor  # [B, 29]
    joint_names: Sequence[str]


@dataclass(frozen=True)
class FutureReference:
    """Six world-frame reference poses in the configured selected-body order."""

    body_pos_world: Tensor  # [B, 6, 14, 3]
    body_quat_wxyz_world: Tensor  # [B, 6, 14, 4]
    body_names: Sequence[str]


@dataclass(frozen=True)
class TrackerOutput:
    """Raw actions and PD targets in external body29 control order, not checkpoint order."""

    raw_action: Tensor  # [B, 29]
    q_target: Tensor  # [B, 29]
    joint_names: tuple[str, ...]
