"""Control-side actor copy, external integration, projection, and handoff."""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING

import torch
from torch import Tensor

from .config import FastConfig
from .models import Actor
from .projection import hand_spacing_valid, project_residual

if TYPE_CHECKING:
    from .learner import LearnerSnapshot


@dataclass(frozen=True)
class ControlOutput:
    delta_u: Tensor
    u: Tensor
    x: Tensor
    actor_version: int
    exploratory: bool


@dataclass(frozen=True)
class HandoffState:
    """Residual continuity payload passed between reference segments."""

    residual: Tensor
    commanded_x: Tensor
    actor_version: int


class ActorController:
    """Owns the control actor; snapshots are accepted only at attempt boundaries."""

    def __init__(self, config: FastConfig, *, device: str | torch.device = "cpu", scope: str = "") -> None:
        if not isinstance(scope, str):
            raise TypeError("actor scope must be an opaque string")
        self.config = config
        self.scope = scope
        self.device = torch.device(device)
        self.actor = Actor(config.dimension, config.hidden_sizes, config.residual_rate_limit).to(self.device)
        self.actor.eval()
        self.actor_version = 0
        self._snapshot_loaded = False
        self._u = torch.zeros(config.dimension, device=self.device)
        self._generator = torch.Generator(device=self.device).manual_seed(config.seed + 101)

    @property
    def residual(self) -> Tensor:
        return self._u.detach().clone()

    def begin_attempt(self, snapshot: "LearnerSnapshot | None" = None,
                      handoff: HandoffState | None = None) -> None:
        """The sole API that swaps actor parameters on the control path."""
        if snapshot is not None and snapshot.scope != self.scope:
            raise ValueError("fast learner snapshot scope is incompatible with this actor")
        if snapshot is not None and (not self._snapshot_loaded or snapshot.version > self.actor_version):
            self.actor.load_state_dict(snapshot.actor_state_dict())
            self.actor_version = snapshot.version
            self._snapshot_loaded = True
        if handoff is not None:
            value = torch.as_tensor(handoff.residual, dtype=torch.float32, device=self.device)
            self._validate_vector(value, "handoff residual")
            self._u = value.clamp(-self.config.residual_limit, self.config.residual_limit)

    def handoff_state(self, nominal: Tensor) -> HandoffState:
        n = torch.as_tensor(nominal, dtype=torch.float32, device=self.device)
        self._validate_vector(n, "nominal")
        return HandoffState(self.residual, (n + self._u).detach().clone(), self.actor_version)

    def continue_handoff(self, handoff: HandoffState, new_nominal: Tensor) -> None:
        """Preserve the previous commanded TCP across a reference-segment change.

        The new residual is derived from the prior *actual command*, rather than
        copying an old residual whose meaning changes when nominal changes.
        """
        n = torch.as_tensor(new_nominal, dtype=torch.float32, device=self.device)
        previous_x = torch.as_tensor(handoff.commanded_x, dtype=torch.float32,
                                     device=self.device)
        self._validate_vector(n, "new nominal")
        self._validate_vector(previous_x, "handoff command")
        candidate = previous_x - n
        if bool((candidate.abs() > self.config.residual_limit).any()):
            raise ValueError("reference handoff exceeds residual amplitude limit")
        if not self._valid_spacing(previous_x):
            raise ValueError("handoff command violates hand spacing limits")
        self._u = candidate

    def reset_residual(self, residual: Tensor | None = None) -> None:
        value = torch.zeros(self.config.dimension, device=self.device) if residual is None else torch.as_tensor(
            residual, dtype=torch.float32, device=self.device)
        self._validate_vector(value, "residual")
        self._u = value.clamp(-self.config.residual_limit, self.config.residual_limit)

    def command(self, c: Tensor, n: Tensor, *, attempt_index: int, adaptation_enabled: bool,
                exploration_enabled: bool = True) -> ControlOutput:
        c_value = torch.as_tensor(c, dtype=torch.float32, device=self.device)
        n_value = torch.as_tensor(n, dtype=torch.float32, device=self.device)
        self._validate_vector(c_value, "c")
        self._validate_vector(n_value, "n")
        with torch.no_grad():
            proposed_delta = (
                self.actor(c_value.unsqueeze(0), n_value.unsqueeze(0)).squeeze(0)
                if adaptation_enabled else torch.zeros_like(self._u)
            )
            exploratory = bool(
                exploration_enabled and attempt_index < self.config.exploration_attempts
                and adaptation_enabled
            )
            if exploratory:
                noise = torch.randn(self.config.dimension, generator=self._generator, device=self.device)
                proposed_delta = proposed_delta + noise * self.config.exploration_std
            projected_u, impossible = project_residual(
                n_value, self._u, proposed_delta,
                residual_limit=self.config.residual_limit,
                rate_limit=self.config.residual_rate_limit,
                spacing_min=self.config.hand_spacing_min,
                spacing_max=self.config.hand_spacing_max,
            )
            if bool(impossible):
                raise ValueError("nominal/handoff command cannot satisfy hand spacing within limits")
            actual_delta = projected_u - self._u
            self._u = projected_u
            actual_x = n_value + self._u
        return ControlOutput(actual_delta.cpu(), self._u.detach().cpu().clone(),
                             actual_x.detach().cpu().clone(), self.actor_version, exploratory)

    def _valid_spacing(self, x: Tensor) -> bool:
        return bool(hand_spacing_valid(x, self.config.hand_spacing_min,
                                       self.config.hand_spacing_max))

    def _validate_vector(self, value: Tensor, name: str) -> None:
        if value.shape != (self.config.dimension,) or not torch.isfinite(value).all():
            raise ValueError(f"{name} must be a finite ({self.config.dimension},) vector")
