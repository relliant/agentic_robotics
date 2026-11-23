"""Small differentiable dynamics ensemble and residual actor."""

from __future__ import annotations

from collections.abc import Sequence

import torch
from torch import Tensor, nn


def _mlp(input_size: int, output_size: int, hidden: Sequence[int]) -> nn.Sequential:
    layers: list[nn.Module] = []
    width = input_size
    for next_width in hidden:
        layers.extend((nn.Linear(width, next_width), nn.SiLU()))
        width = next_width
    layers.append(nn.Linear(width, output_size))
    return nn.Sequential(*layers)


class Actor(nn.Module):
    """Proposes integrated residual increments from actual and nominal TCPs."""

    def __init__(self, dimension: int = 6, hidden_sizes: Sequence[int] = (128, 128),
                 increment_scale: float = 0.008) -> None:
        super().__init__()
        self.dimension = dimension
        self.increment_scale = float(increment_scale)
        self.network = _mlp(2 * dimension, dimension, hidden_sizes)
        # Start without a learned residual bias; exploration is added by the controller.
        nn.init.zeros_(self.network[-1].weight)
        nn.init.zeros_(self.network[-1].bias)

    def forward(self, c: Tensor, n: Tensor) -> Tensor:
        return self.increment_scale * torch.tanh(self.network(torch.cat((c, n), dim=-1)))


class PriorDynamics(nn.Module):
    def __init__(self, dimension: int, hidden_sizes: Sequence[int]) -> None:
        super().__init__()
        self.network = _mlp(2 * dimension, dimension, hidden_sizes)
        for parameter in self.parameters():
            parameter.requires_grad_(False)

    def forward(self, c: Tensor, x: Tensor) -> Tensor:
        return self.network(torch.cat((c, x), dim=-1))


class DynamicsMember(nn.Module):
    """Learns motion delta while adding an independent frozen random prior."""

    def __init__(self, dimension: int, hidden_sizes: Sequence[int], prior_scale: float) -> None:
        super().__init__()
        self.learned = _mlp(2 * dimension, dimension, hidden_sizes)
        self.prior = PriorDynamics(dimension, hidden_sizes)
        self.prior_scale = float(prior_scale)

    def forward(self, c: Tensor, x: Tensor) -> Tensor:
        inputs = torch.cat((c, x), dim=-1)
        delta = self.learned(inputs) + self.prior_scale * self.prior(c, x)
        return c + delta


class DynamicsEnsemble(nn.Module):
    def __init__(self, dimension: int = 6, size: int = 3,
                 hidden_sizes: Sequence[int] = (128, 128), prior_scale: float = 0.25) -> None:
        super().__init__()
        if size != 3:
            raise ValueError("approved first implementation uses exactly three members")
        self.members = nn.ModuleList(
            DynamicsMember(dimension, hidden_sizes, prior_scale) for _ in range(size)
        )

    def forward(self, c: Tensor, x: Tensor) -> Tensor:
        """Return [ensemble, batch, 6] predictions."""
        return torch.stack([member(c, x) for member in self.members], dim=0)

    def mean(self, c: Tensor, x: Tensor) -> Tensor:
        return self(c, x).mean(dim=0)

    def trainable_parameters(self):
        for member in self.members:
            yield from member.learned.parameters()
