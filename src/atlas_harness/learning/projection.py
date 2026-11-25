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
    differentiable almost everywhere for actor model rollouts.  It retains a
    legal projected candidate or a truly legal previous command exactly.  When
    neither is legal, it constructs a feasible residual-box/spacing-annulus
    witness where one exists.  The returned mask marks rows with no admissible
    command; its accompanying finite witness is not executable for those rows.
    """
    if nominal.shape != previous_u.shape or nominal.shape != proposed_delta.shape:
        raise ValueError("nominal, previous_u, and proposed_delta must have equal shapes")
    if nominal.shape[-1] != 6:
        raise ValueError("projection requires left/right TCP xyz (last dimension 6)")

    # Retain the established radial candidate as the preferred command.  In
    # particular, valid preferred commands must remain bit-for-bit on the old
    # path: it is both the control behavior and the rollout gradient path.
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

    intervals_nonempty = (lower <= upper).all(dim=-1)
    # Do not accept an apparently well-spaced command from an empty slew /
    # amplitude intersection.  This preserves the old candidate identically
    # whenever it is actually admissible.
    candidate_valid = (
        intervals_nonempty
        & torch.isfinite(candidate_u).all(dim=-1)
        & (candidate_u >= lower).all(dim=-1)
        & (candidate_u <= upper).all(dim=-1)
        & (candidate_u >= -residual_limit).all(dim=-1)
        & (candidate_u <= residual_limit).all(dim=-1)
        & hand_spacing_valid(nominal + candidate_u, spacing_min, spacing_max)
    )
    # The old hold fallback is admissible only if it obeys every execution
    # bound, not merely the spacing check.
    previous_valid = (
        intervals_nonempty
        & torch.isfinite(previous_u).all(dim=-1)
        & (previous_u >= lower).all(dim=-1)
        & (previous_u <= upper).all(dim=-1)
        & (previous_u >= -residual_limit).all(dim=-1)
        & (previous_u <= residual_limit).all(dim=-1)
        & hand_spacing_valid(nominal + previous_u, spacing_min, spacing_max)
    )

    # If both existing paths fail, solve the exact relative-residual feasible
    # set.  With d = (nR - nL) + (uR - uL), independent residual boxes induce
    # the axis-aligned d box [Dlo, Dhi].  A point in that box and the spacing
    # annulus can then be recovered without a per-row host loop.
    lo_left, lo_right = lower[..., :3], lower[..., 3:]
    hi_left, hi_right = upper[..., :3], upper[..., 3:]
    b = nominal[..., 3:] - nominal[..., :3]
    d_lo = b + lo_right - hi_left
    d_hi = b + hi_right - lo_left
    nearest = torch.maximum(torch.minimum(torch.zeros_like(d_lo), d_hi), d_lo)
    nearest_norm = torch.linalg.vector_norm(nearest, dim=-1, keepdim=True)
    far = torch.where(d_lo.abs() >= d_hi.abs(), d_lo, d_hi)
    direction_to_far = far - nearest
    direction_norm_sq = direction_to_far.square().sum(dim=-1, keepdim=True)
    radial_dot = (nearest * direction_to_far).sum(dim=-1, keepdim=True)
    # These clamps keep the evaluated square-root and division branches finite;
    # torch.where alone would still evaluate an inactive branch in backward.
    discriminant = (radial_dot.square() + direction_norm_sq *
                    (spacing_min * spacing_min - nearest_norm.square())).clamp_min(0.0)
    # A zero discriminant is a valid tangent construction, but sqrt(0) has an
    # infinite derivative.  Select a finite surrogate before sqrt, then mask
    # its forward value back to zero; unlike sqrt(clamp_min(..., 0)), the
    # inactive tangent branch cannot inject NaNs into n/previous gradients.
    positive_discriminant = discriminant > 0
    safe_sqrt = torch.sqrt(torch.where(positive_discriminant, discriminant,
                                      torch.ones_like(discriminant)))
    sqrt_discriminant = torch.where(positive_discriminant, safe_sqrt,
                                    torch.zeros_like(safe_sqrt))
    expansion = (-radial_dot + sqrt_discriminant) / direction_norm_sq.clamp_min(1e-12)
    expanded = nearest + expansion.clamp(0.0, 1.0) * direction_to_far

    nearest_length = nearest_norm.squeeze(-1)
    far_length = torch.linalg.vector_norm(far, dim=-1)
    feasible = (
        intervals_nonempty
        & (nearest_length <= spacing_max + 1e-6)
        & (far_length >= spacing_min - 1e-6)
    )
    # The nearest point is already admissible unless it is below the lower
    # sphere beyond the existing spacing tolerance.  Otherwise expand along a
    # fixed box-contained segment toward its far endpoint.
    d = torch.where((nearest_length < spacing_min - 1e-6).unsqueeze(-1),
                    expanded, nearest)
    shift = d - b
    recover_lo = torch.maximum(lo_left, lo_right - shift)
    recover_hi = torch.minimum(hi_left, hi_right - shift)
    recovered_left = torch.maximum(torch.minimum(candidate_u[..., :3], recover_hi), recover_lo)
    recovered_right = recovered_left + shift
    recovered = torch.cat((recovered_left, recovered_right), dim=-1)
    # The algebraic recovery is in the box, but rounding an addition at a box
    # face can cross it by an ULP.  Clamp the witness itself, then validate its
    # actual nominal-plus-residual spacing rather than relaxing a limit.
    recovered = torch.maximum(torch.minimum(recovered, upper), lower)

    # Do not turn a numerical construction failure into an apparently safe
    # command.  The witness remains finite for diagnostics; callers must honor
    # the explicit mask and never execute an inadmissible row.
    recovered_valid = (
        torch.isfinite(recovered).all(dim=-1)
        & (recovered >= lower).all(dim=-1)
        & (recovered <= upper).all(dim=-1)
        & (recovered >= -residual_limit).all(dim=-1)
        & (recovered <= residual_limit).all(dim=-1)
        & hand_spacing_valid(nominal + recovered, spacing_min, spacing_max)
    )
    recovered_impossible = ~(feasible & recovered_valid)
    selected = torch.where(candidate_valid.unsqueeze(-1), candidate_u, previous_u)
    selected = torch.where((~candidate_valid & ~previous_valid).unsqueeze(-1),
                           recovered, selected)
    impossible = (~candidate_valid & ~previous_valid & recovered_impossible)
    return selected, impossible
