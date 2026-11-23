"""Shared differentiable execution projection for control and model rollouts."""

from __future__ import annotations

import torch
from torch import Tensor


def hand_spacing_valid(x: Tensor, minimum: float, maximum: float) -> Tensor:
    """Return a boolean validity mask over the leading dimensions of ``x``."""
    spacing = torch.linalg.vector_norm(x[..., 3:] - x[..., :3], dim=-1)
    return (spacing >= minimum - 1e-6) & (spacing <= maximum + 1e-6)


def project_residual(
    nominal: Tensor,
    previous_u: Tensor,
    proposed_delta: Tensor,
    *,
    residual_limit: float,
    rate_limit: float,
    spacing_min: float,
    spacing_max: float,
) -> tuple[Tensor, Tensor]:
    """Apply the execution amplitude, hand-spacing, and slew constraints.

    This operates on either ``[6]`` or ``[..., 6]`` tensors and remains
    differentiable almost everywhere for actor model rollouts. If spacing and
    slew constraints conflict, it holds a previously valid command, matching
    the control-side safety behavior. The returned mask marks rows for which
    neither the projected nor previous command has valid spacing.
    """
    if nominal.shape != previous_u.shape or nominal.shape != proposed_delta.shape:
        raise ValueError("nominal, previous_u, and proposed_delta must have equal shapes")
    if nominal.shape[-1] != 6:
        raise ValueError("projection requires left/right TCP xyz (last dimension 6)")

    candidate_u = (previous_u + proposed_delta).clamp(-residual_limit, residual_limit)
    x = nominal + candidate_u
    left, right = x[..., :3], x[..., 3:]
    offset = right - left
    distance = torch.linalg.vector_norm(offset, dim=-1, keepdim=True)
    fallback_direction = torch.zeros_like(offset)
    fallback_direction[..., 0] = 1.0
    direction = torch.where(distance > 1e-8, offset / distance.clamp_min(1e-8),
                            fallback_direction)
    target = distance.clamp(spacing_min, spacing_max)
    correction = 0.5 * (target - distance) * direction
    projected_x = torch.cat((left - correction, right + correction), dim=-1)
    candidate_u = (projected_x - nominal).clamp(-residual_limit, residual_limit)

    lower = torch.maximum(previous_u - rate_limit,
                          torch.full_like(previous_u, -residual_limit))
    upper = torch.minimum(previous_u + rate_limit,
                          torch.full_like(previous_u, residual_limit))
    candidate_u = torch.maximum(torch.minimum(candidate_u, upper), lower)

    candidate_valid = hand_spacing_valid(nominal + candidate_u, spacing_min, spacing_max)
    previous_valid = hand_spacing_valid(nominal + previous_u, spacing_min, spacing_max)
    selected = torch.where(candidate_valid.unsqueeze(-1), candidate_u, previous_u)
    return selected, ~(candidate_valid | previous_valid)
