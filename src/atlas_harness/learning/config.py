"""Configuration for the fast learner and its control-side projection."""

from __future__ import annotations

from dataclasses import dataclass, fields
from pathlib import Path
from typing import Any, Mapping


@dataclass(frozen=True)
class FastConfig:
    dimension: int = 6
    ensemble_size: int = 3
    hidden_sizes: tuple[int, ...] = (128, 128)
    prior_scale: float = 0.25
    replay_capacity: int = 20_000
    batch_size: int = 128
    model_lr: float = 3.0e-4
    actor_lr: float = 1.0e-4
    model_updates: int = 4
    actor_updates: int = 2
    rollout_horizon: int = 5
    rollout_discount: float = 0.95
    delta_penalty: float = 0.02
    residual_limit: float = 0.12
    residual_rate_limit: float = 0.008
    hand_spacing_min: float = 0.12
    hand_spacing_max: float = 0.85
    exploration_attempts: int = 5
    exploration_std: float = 0.012
    pickup_hold_ticks: int = 25
    relabel_probability: float = 0.35
    relabel_radius: float = 0.04
    coordinate_limit: float = 10.0
    grad_clip_norm: float = 10.0
    seed: int = 17

    def __post_init__(self) -> None:
        if self.dimension != 6:
            raise ValueError("fast adaptation requires left/right TCP xyz (dimension=6)")
        if self.ensemble_size != 3:
            raise ValueError("the approved first implementation requires three models")
        positive = (
            "replay_capacity", "batch_size", "model_updates", "actor_updates",
            "rollout_horizon", "residual_limit", "residual_rate_limit",
            "pickup_hold_ticks", "coordinate_limit",
        )
        for name in positive:
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} must be positive")
        if not 0.0 <= self.relabel_probability <= 1.0:
            raise ValueError("relabel_probability must be in [0, 1]")
        if not 0.0 < self.hand_spacing_min < self.hand_spacing_max:
            raise ValueError("hand spacing limits are invalid")
        if not self.hidden_sizes or any(size <= 0 for size in self.hidden_sizes):
            raise ValueError("hidden_sizes must contain positive widths")


def _coerce(values: Mapping[str, Any]) -> FastConfig:
    allowed = {field.name for field in fields(FastConfig)}
    unknown = set(values) - allowed
    if unknown:
        raise ValueError(f"unknown fast configuration keys: {sorted(unknown)}")
    data = dict(values)
    if "hidden_sizes" in data:
        data["hidden_sizes"] = tuple(int(value) for value in data["hidden_sizes"])
    return FastConfig(**data)


def load_fast_config(path: str | Path) -> FastConfig:
    """Load the ``fast`` mapping from YAML without introducing runtime state."""
    try:
        import yaml
    except ImportError as exc:  # pragma: no cover - dependency error is explicit
        raise RuntimeError("PyYAML is required to load fast.yaml") from exc
    with Path(path).open("r", encoding="utf-8") as stream:
        document = yaml.safe_load(stream)
    if not isinstance(document, Mapping):
        raise ValueError("fast configuration must be a mapping")
    values = document.get("fast", document)
    if not isinstance(values, Mapping):
        raise ValueError("the fast key must contain a mapping")
    return _coerce(values)
