"""Shared differentiable execution projection for control and model rollouts."""

from __future__ import annotations

import math

import torch
from torch import Tensor


def project_residual(
    nominal: Tensor,
    previous_u: Tensor,
    proposed_delta: Tensor,
    *,
    residual_limit: float,
    rate_limit: float,
) -> tuple[Tensor, Tensor]:
    """Project each residual coordinate into its amplitude/slew intersection.

    Accepts ``[6]`` or ``[..., 6]`` tensors and is differentiable almost
    everywhere.  Empty intersections and nonfinite inputs or arithmetic mark
    a row invalid.  Its returned zero placeholder must not be executed.
    """
    if nominal.shape != previous_u.shape or nominal.shape != proposed_delta.shape:
        raise ValueError("nominal, previous_u, and proposed_delta must have equal shapes")
    if nominal.ndim == 0 or nominal.shape[-1] != 6:
        raise ValueError("projection requires left/right TCP xyz (last dimension 6)")
    if not all(math.isfinite(value) and value > 0 for value in (residual_limit, rate_limit)):
        raise ValueError("residual amplitude and rate limits must be finite and positive")

    proposed_u = previous_u + proposed_delta
    slew_lower = previous_u - rate_limit
    slew_upper = previous_u + rate_limit
    lower = torch.maximum(slew_lower, torch.full_like(previous_u, -residual_limit))
    upper = torch.minimum(slew_upper, torch.full_like(previous_u, residual_limit))
    projected = torch.maximum(torch.minimum(proposed_u, upper), lower)
    valid = (
        torch.isfinite(nominal).all(dim=-1)
        & torch.isfinite(previous_u).all(dim=-1)
        & torch.isfinite(proposed_delta).all(dim=-1)
        & torch.isfinite(proposed_u).all(dim=-1)
        & torch.isfinite(slew_lower).all(dim=-1)
        & torch.isfinite(slew_upper).all(dim=-1)
        & torch.isfinite(lower).all(dim=-1)
        & torch.isfinite(upper).all(dim=-1)
        & (lower <= upper).all(dim=-1)
        & torch.isfinite(projected).all(dim=-1)
        & torch.isfinite(nominal + projected).all(dim=-1)
        & (projected >= lower).all(dim=-1)
        & (projected <= upper).all(dim=-1)
        & (projected.abs() <= residual_limit).all(dim=-1)
    )
    return torch.where(valid.unsqueeze(-1), projected, torch.zeros_like(projected)), ~valid
