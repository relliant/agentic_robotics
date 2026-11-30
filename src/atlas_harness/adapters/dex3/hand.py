"""Configuration-driven, simulation-only controller for Dex3 hands."""

from __future__ import annotations

from typing import Any, Mapping

import numpy as np

from atlas_harness.adapters.brainco.hand import HandCommand, HandStage


class Dex3Hand:
    """Smoothly interpolate the seven independently actuated Dex3 joints."""

    def __init__(self, config: Mapping[str, Any], *, side: str, control_dt: float = 0.02):
        if side not in {"left", "right"}:
            raise ValueError("side must be 'left' or 'right'")
        self.side = side
        self.dt = float(control_dt)
        if not np.isfinite(self.dt) or self.dt <= 0.0:
            raise ValueError("control_dt must be finite and positive")
        hand = config["hands"][side]
        self._names = tuple(hand["joint_names"])
        self._limits = np.asarray([hand["joint_limits_rad"][name] for name in self._names], dtype=np.float64)
        self._open = np.asarray([hand["open_targets_rad"][name] for name in self._names], dtype=np.float64)
        self._close = np.asarray([hand["close_targets_rad"][name] for name in self._names], dtype=np.float64)
        self._durations = config["stage_duration_s"]
        self._mode_targets = config["mode_targets"]
        self._validate_target(self._open, "open")
        self._validate_target(self._close, "close")
        self.reset()

    def _validate_target(self, target: np.ndarray, label: str) -> None:
        if target.shape != (len(self._names),) or not np.all(np.isfinite(target)):
            raise ValueError(f"{label} target must provide finite values for every Dex3 joint")
        if np.any(target < self._limits[:, 0]) or np.any(target > self._limits[:, 1]):
            raise ValueError(f"{label} target exceeds configured Dex3 joint limits")

    def reset(self) -> None:
        self._value = self._open.copy()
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
        target = self._open if self._mode_targets[stage.value] == "open" else self._close
        if stage == self._stage and np.array_equal(target, self._target):
            return
        self._start = self._value.copy()
        self._target = target.copy()
        self._elapsed = 0.0
        self._duration = float(self._durations[stage.value])
        self._stage = stage

    def step(self) -> HandCommand:
        self._elapsed = min(self._elapsed + self.dt, self._duration)
        progress = 1.0 if self._duration <= 0.0 else self._elapsed / self._duration
        blend = progress * progress * (3.0 - 2.0 * progress)
        self._value = self._start + blend * (self._target - self._start)
        self._validate_target(self._value, "interpolated")
        independent = dict(zip(self._names, map(float, self._value), strict=True))
        normalized = {
            name: float((value - lo) / (hi - lo))
            for name, value, (lo, hi) in zip(self._names, self._value, self._limits, strict=True)
        }
        return HandCommand(self._stage, normalized, independent, dict(independent), progress >= 1.0)
