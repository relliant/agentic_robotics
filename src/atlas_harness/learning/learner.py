"""Online model/actor learning and immutable worker snapshots."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import threading
from typing import Mapping

import torch
from torch import Tensor, nn
import torch.nn.functional as F

from .config import FastConfig
from .models import Actor, DynamicsEnsemble
from .projection import project_residual
from .replay import ReplayBuffer, Transition


StateItems = tuple[tuple[str, Tensor], ...]


def _freeze_state(module: nn.Module) -> StateItems:
    return tuple((name, value.detach().cpu().clone()) for name, value in module.state_dict().items())


@dataclass(frozen=True)
class LearnerSnapshot:
    """Copy-only numeric state suitable for crossing a worker boundary."""

    version: int
    actor: StateItems
    ensemble: StateItems
    model_updates: int
    actor_updates: int
    scope: str = ""

    def actor_state_dict(self) -> dict[str, Tensor]:
        return {name: value.clone() for name, value in self.actor}

    def ensemble_state_dict(self) -> dict[str, Tensor]:
        return {name: value.clone() for name, value in self.ensemble}


@dataclass(frozen=True)
class TrainMetrics:
    model_loss: float
    actor_loss: float
    model_updates: int
    actor_updates: int
    replay_size: int
    snapshot_version: int


class FastLearner:
    """Training-worker owner; callers exchange transitions and copied snapshots."""

    FORMAT_VERSION = 2
    _NUMERIC_CONFIG_FIELDS = (
        "prior_scale", "residual_limit", "residual_rate_limit",
        "hand_spacing_min", "hand_spacing_max",
    )

    def __init__(self, config: FastConfig, *, device: str | torch.device = "cpu", scope: str = "") -> None:
        if not isinstance(scope, str):
            raise TypeError("learner scope must be an opaque string")
        self.config = config
        self.scope = scope
        self.device = torch.device(device)
        torch.manual_seed(config.seed)
        self.ensemble = DynamicsEnsemble(config.dimension, config.ensemble_size,
                                         config.hidden_sizes, config.prior_scale).to(self.device)
        self.actor = Actor(config.dimension, config.hidden_sizes,
                           config.residual_rate_limit).to(self.device)
        self.replay = ReplayBuffer(config.replay_capacity, config.dimension, config.seed)
        self.model_optimizer = torch.optim.Adam(self.ensemble.trainable_parameters(), lr=config.model_lr)
        self.actor_optimizer = torch.optim.Adam(self.actor.parameters(), lr=config.actor_lr)
        self._model_steps = 0
        self._actor_steps = 0
        self._version = 0
        self._lock = threading.RLock()

    def add_transition(self, transition: Transition) -> None:
        with self._lock:
            self.replay.add(transition)

    def add_executed(self, *, c: Tensor, n: Tensor, u: Tensor, x: Tensor,
                     c_next: Tensor, success: bool, attempt_id: int, phase: str,
                     tick: int, actor_version: int = 0, exploratory: bool = False) -> None:
        """Store executed projected u/x, never an unprojected proposal."""
        self.add_transition(Transition(c, n, u, x, c_next, success, attempt_id, phase,
                                       tick, actor_version, exploratory))

    def train(self, *, model_updates: int | None = None,
              actor_updates: int | None = None) -> TrainMetrics:
        with self._lock:
            if not len(self.replay):
                return TrainMetrics(0.0, 0.0, self._model_steps, self._actor_steps,
                                    0, self._version)
            model_count = self.config.model_updates if model_updates is None else model_updates
            actor_count = self.config.actor_updates if actor_updates is None else actor_updates
            model_losses = [self._train_models() for _ in range(max(0, model_count))]
            actor_losses = [self._train_actor() for _ in range(max(0, actor_count))]
            if model_losses or actor_losses:
                self._version += 1
            return TrainMetrics(
                sum(model_losses) / len(model_losses) if model_losses else 0.0,
                sum(actor_losses) / len(actor_losses) if actor_losses else 0.0,
                self._model_steps, self._actor_steps, len(self.replay), self._version,
            )

    def _sample(self):
        return self.replay.sample(
            min(self.config.batch_size, max(1, len(self.replay))),
            relabel_probability=self.config.relabel_probability,
            relabel_radius=self.config.relabel_radius,
            residual_limit=self.config.residual_limit,
            coordinate_limit=self.config.coordinate_limit,
        ).to(self.device)

    def _train_models(self) -> float:
        self.ensemble.train()
        self.model_optimizer.zero_grad(set_to_none=True)
        # Independent bootstrap draws preserve ensemble diversity.
        losses = []
        for member in self.ensemble.members:
            batch = self._sample()
            losses.append(F.mse_loss(member(batch.c, batch.x), batch.c_next))
        loss = torch.stack(losses).mean()
        loss.backward()
        nn.utils.clip_grad_norm_(list(self.ensemble.trainable_parameters()),
                                 self.config.grad_clip_norm)
        self.model_optimizer.step()
        self._model_steps += 1
        return float(loss.detach().cpu())

    def _train_actor(self) -> float:
        batch = self._sample()
        c, n, u = batch.c, batch.n, batch.u
        ensemble_requires_grad = [parameter.requires_grad for parameter in self.ensemble.parameters()]
        for parameter in self.ensemble.parameters():
            parameter.requires_grad_(False)
        try:
            self.ensemble.eval()
            self.actor.train()
            self.actor_optimizer.zero_grad(set_to_none=True)
            total = torch.zeros((), device=self.device)
            discount = 1.0
            for _ in range(self.config.rollout_horizon):
                delta = self.actor(c, n)
                next_u, impossible = project_residual(
                    n, u, delta,
                    residual_limit=self.config.residual_limit,
                    rate_limit=self.config.residual_rate_limit,
                    spacing_min=self.config.hand_spacing_min,
                    spacing_max=self.config.hand_spacing_max,
                )
                if bool(impossible.any()):
                    raise ValueError("learner rollout cannot satisfy residual hand-spacing constraints")
                x = n + next_u
                # Each member provides a differentiable hypothesis; optimizing their mean
                # does not expose simulator state or train the frozen base controller.
                c = self.ensemble.mean(c, x)
                tracking = (c - n).square().mean()
                smoothness = (next_u - u).square().mean()
                total = total + discount * (tracking + self.config.delta_penalty * smoothness)
                discount *= self.config.rollout_discount
                u = next_u
            loss = total / self.config.rollout_horizon
            loss.backward()
            nn.utils.clip_grad_norm_(self.actor.parameters(), self.config.grad_clip_norm)
            self.actor_optimizer.step()
            self._actor_steps += 1
            return float(loss.detach().cpu())
        finally:
            for parameter, requires_grad in zip(self.ensemble.parameters(), ensemble_requires_grad):
                parameter.requires_grad_(requires_grad)
            # Priors must remain fixed even after an impossible rollout error.
            for member in self.ensemble.members:
                for parameter in member.prior.parameters():
                    parameter.requires_grad_(False)

    def snapshot(self) -> LearnerSnapshot:
        with self._lock:
            return LearnerSnapshot(self._version, _freeze_state(self.actor),
                                   _freeze_state(self.ensemble), self._model_steps,
                                   self._actor_steps, self.scope)

    def save(self, path: str | Path) -> None:
        """Optionally save numeric weights/counters; replay is intentionally omitted."""
        snapshot = self.snapshot()
        payload = {
            "format_version": self.FORMAT_VERSION,
            "dimension": self.config.dimension,
            "ensemble_size": self.config.ensemble_size,
            "hidden_sizes": list(self.config.hidden_sizes),
            "numeric_config": {
                name: float(getattr(self.config, name))
                for name in self._NUMERIC_CONFIG_FIELDS
            },
            "version": snapshot.version,
            "model_updates": snapshot.model_updates,
            "actor_updates": snapshot.actor_updates,
            "scope": self.scope,
            "actor": snapshot.actor_state_dict(),
            "ensemble": snapshot.ensemble_state_dict(),
        }
        torch.save(payload, Path(path))

    def load(self, path: str | Path) -> LearnerSnapshot:
        """Load only Torch's restricted numeric weights format."""
        payload = torch.load(Path(path), map_location=self.device, weights_only=True)
        if not isinstance(payload, Mapping) or payload.get("format_version") != self.FORMAT_VERSION:
            raise ValueError("unsupported fast learner weights format")
        if payload.get("scope") != self.scope:
            raise ValueError("saved fast learner scope is incompatible with this task")
        expected = (self.config.dimension, self.config.ensemble_size, list(self.config.hidden_sizes))
        found = (payload.get("dimension"), payload.get("ensemble_size"), payload.get("hidden_sizes"))
        if found != expected:
            raise ValueError(f"model architecture mismatch: expected {expected}, found {found}")
        expected_numeric = {
            name: float(getattr(self.config, name))
            for name in self._NUMERIC_CONFIG_FIELDS
        }
        found_numeric = payload.get("numeric_config")
        if not isinstance(found_numeric, Mapping) or set(found_numeric) != set(expected_numeric):
            raise ValueError("saved weights lack the required numerical execution configuration")
        mismatches = {
            name: (expected_numeric[name], float(found_numeric[name]))
            for name in expected_numeric
            if float(found_numeric[name]) != expected_numeric[name]
        }
        if mismatches:
            raise ValueError(f"numerical execution configuration mismatch: {mismatches}")
        with self._lock:
            self.actor.load_state_dict(payload["actor"], strict=True)
            self.ensemble.load_state_dict(payload["ensemble"], strict=True)
            self._version = int(payload["version"])
            self._model_steps = int(payload["model_updates"])
            self._actor_steps = int(payload["actor_updates"])
            return self.snapshot()
