"""Bounded, outcome-balanced in-memory transition replay."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import random
import torch
from torch import Tensor


@dataclass(frozen=True)
class Transition:
    """One executed transition; vectors are ordered left TCP then right TCP."""

    c: Tensor
    n: Tensor
    u: Tensor
    x: Tensor
    c_next: Tensor
    success: bool
    attempt_id: int
    phase: str
    tick: int
    actor_version: int = 0
    exploratory: bool = False


@dataclass(frozen=True)
class ReplaySample:
    c: Tensor
    n: Tensor
    u: Tensor
    x: Tensor
    c_next: Tensor
    success: Tensor
    attempt_id: Tensor
    tick: Tensor
    actor_version: Tensor
    phase: tuple[str, ...]
    exploratory: Tensor
    relabeled: Tensor

    def to(self, device: torch.device | str) -> "ReplaySample":
        values = {
            name: getattr(self, name).to(device)
            for name in ("c", "n", "u", "x", "c_next", "success", "attempt_id",
                         "tick", "actor_version", "exploratory", "relabeled")
        }
        return ReplaySample(**values, phase=self.phase)


class ReplayBuffer:
    """Two bounded strata ensure neither successful nor failed attempts dominate."""

    def __init__(self, capacity: int, dimension: int = 6, seed: int = 0) -> None:
        if capacity < 2:
            raise ValueError("capacity must be at least two")
        self.capacity = int(capacity)
        self.dimension = int(dimension)
        self._success = deque(maxlen=(capacity + 1) // 2)
        self._failure = deque(maxlen=capacity // 2)
        self._rng = random.Random(seed)
        self._torch_rng = torch.Generator(device="cpu").manual_seed(seed)

    def __len__(self) -> int:
        return len(self._success) + len(self._failure)

    @property
    def outcome_counts(self) -> tuple[int, int]:
        return len(self._success), len(self._failure)

    def add(self, transition: Transition) -> None:
        vectors = {}
        for name in ("c", "n", "u", "x", "c_next"):
            value = torch.as_tensor(getattr(transition, name), dtype=torch.float32).detach().cpu()
            if value.shape != (self.dimension,) or not torch.isfinite(value).all():
                raise ValueError(f"{name} must be a finite ({self.dimension},) vector")
            vectors[name] = value.clone()
        if not torch.allclose(vectors["x"], vectors["n"] + vectors["u"], atol=1e-5, rtol=1e-5):
            raise ValueError("x must be the actual projected command n + u")
        stored = Transition(**vectors, success=bool(transition.success),
                            attempt_id=int(transition.attempt_id), phase=str(transition.phase),
                            tick=int(transition.tick), actor_version=int(transition.actor_version),
                            exploratory=bool(transition.exploratory))
        (self._success if stored.success else self._failure).append(stored)

    def _draw(self, batch_size: int) -> list[Transition]:
        if not len(self):
            raise ValueError("cannot sample empty replay")
        both = bool(self._success and self._failure)
        n_success = batch_size // 2 if both else (batch_size if self._success else 0)
        n_failure = batch_size - n_success
        def draw(pool: deque[Transition], count: int) -> list[Transition]:
            values = list(pool)
            return [values[self._rng.randrange(len(values))] for _ in range(count)]
        result = draw(self._success, n_success) + draw(self._failure, n_failure)
        self._rng.shuffle(result)
        return result

    def sample(self, batch_size: int, *, relabel_probability: float = 0.0,
               relabel_radius: float = 0.0, residual_limit: float,
               coordinate_limit: float) -> ReplaySample:
        rows = self._draw(batch_size)
        packed: list[tuple[Transition, Tensor, Tensor, bool]] = []
        for row in rows:
            n, u, relabeled = row.n, row.u, False
            if self._rng.random() < relabel_probability and relabel_radius > 0:
                d = torch.empty(self.dimension).uniform_(
                    -relabel_radius, relabel_radius, generator=self._torch_rng)
                candidate_n, candidate_u = n + d, u - d
                # Reject rather than clip: clipping would change x while retaining c_next.
                valid = (candidate_n.abs() <= coordinate_limit).all() and (candidate_u.abs() <= residual_limit).all()
                if bool(valid) and torch.allclose(candidate_n + candidate_u, row.x, atol=1e-6):
                    n, u, relabeled = candidate_n, candidate_u, True
            packed.append((row, n, u, relabeled))
        stack = lambda name: torch.stack([getattr(row, name) for row, _, _, _ in packed])
        return ReplaySample(
            c=stack("c"), n=torch.stack([n for _, n, _, _ in packed]),
            u=torch.stack([u for _, _, u, _ in packed]), x=stack("x"), c_next=stack("c_next"),
            success=torch.tensor([row.success for row, _, _, _ in packed], dtype=torch.bool),
            attempt_id=torch.tensor([row.attempt_id for row, _, _, _ in packed]),
            tick=torch.tensor([row.tick for row, _, _, _ in packed]),
            actor_version=torch.tensor([row.actor_version for row, _, _, _ in packed]),
            phase=tuple(row.phase for row, _, _, _ in packed),
            exploratory=torch.tensor([row.exploratory for row, _, _, _ in packed], dtype=torch.bool),
            relabeled=torch.tensor([flag for _, _, _, flag in packed], dtype=torch.bool),
        )
