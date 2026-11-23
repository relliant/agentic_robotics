"""Bounded kinematic interpolation from a native state into an initial hold."""
from __future__ import annotations

from dataclasses import dataclass, fields
from typing import Callable

import numpy as np

from .geometry import (angular_velocity, normalize_quaternion, quaternion_conjugate,
                       quaternion_multiply)
from .reference_manager import REFERENCE_HZ, ReferenceFrame, ReferenceMotion


@dataclass(frozen=True)
class StartupEntryConfig:
    duration_s: float = 2.0
    max_joint_speed_rad_s: float = 2.0
    max_joint_acceleration_rad_s2: float = 8.0
    max_body_speed_m_s: float = 0.5
    max_body_acceleration_m_s2: float = 2.0
    max_body_angular_speed_rad_s: float = 3.0
    max_foot_excursion_m: float = 0.15
    fk_position_tolerance_m: float = 1e-4
    fk_orientation_tolerance_rad: float = 1e-3

    def __post_init__(self) -> None:
        for item in fields(self):
            value = getattr(self, item.name)
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not np.isfinite(value) or value <= 0.0):
                raise ValueError(f"{item.name} must be finite and positive")
        ticks = self.duration_s * REFERENCE_HZ
        if ticks < 2.0 or not np.isclose(ticks, round(ticks), rtol=0.0, atol=1e-10):
            raise ValueError("duration_s must contain an exact integer of at least two 50 Hz ticks")


def _array(value: np.ndarray, shape: tuple[int, ...], name: str) -> np.ndarray:
    out = np.array(value, dtype=np.float64, copy=True)
    if out.shape != shape or not np.all(np.isfinite(out)):
        raise ValueError(f"{name} must be finite with shape {shape}")
    return out


def _quat_log(q: np.ndarray) -> np.ndarray:
    q = normalize_quaternion(q)
    q = np.where(q[..., :1] < 0.0, -q, q)
    xyz = q[..., 1:]
    norm = np.linalg.norm(xyz, axis=-1, keepdims=True)
    angle = 2.0 * np.arctan2(norm, np.clip(q[..., :1], 0.0, None))
    return np.divide(xyz * angle, norm, out=np.zeros_like(xyz), where=norm > 1e-12)


def _quat_exp(rotvec: np.ndarray) -> np.ndarray:
    angle = np.linalg.norm(rotvec, axis=-1, keepdims=True)
    half = 0.5 * angle
    scale = np.divide(np.sin(half), angle, out=np.full_like(angle, 0.5), where=angle > 1e-12)
    return normalize_quaternion(np.concatenate((np.cos(half), rotvec * scale), axis=-1))


def _left_jacobian_inverse(rotvec: np.ndarray) -> np.ndarray:
    """SO(3) left-Jacobian inverse, including its stable small-angle limit."""
    theta = float(np.linalg.norm(rotvec))
    skew = np.array([[0.0, -rotvec[2], rotvec[1]], [rotvec[2], 0.0, -rotvec[0]],
                     [-rotvec[1], rotvec[0], 0.0]])
    if theta < 1e-6:
        return np.eye(3) - 0.5 * skew + (skew @ skew) / 12.0
    # Half-angle cotangent stays well-conditioned near pi, unlike (1+cos)/sin.
    cot_half = np.cos(0.5 * theta) / np.sin(0.5 * theta)
    coefficient = 1.0 / theta**2 - cot_half / (2.0 * theta)
    return np.eye(3) - 0.5 * skew + coefficient * (skew @ skew)


def _quintic(p0: np.ndarray, p1: np.ndarray, v0: np.ndarray, v1: np.ndarray,
             duration: float, u: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Quintic Hermite values/derivatives with zero endpoint acceleration."""
    d0, d1 = duration * v0, duration * v1
    delta = p1 - p0 - d0
    rhs = np.stack((delta, d1 - d0, np.zeros_like(p0)), axis=0)
    coefficients = np.linalg.solve(
        np.array([[1.0, 1.0, 1.0], [3.0, 4.0, 5.0], [6.0, 12.0, 20.0]]), rhs)
    a3, a4, a5 = coefficients
    x = (p0 + u[:, None] * d0 + u[:, None] ** 3 * a3
         + u[:, None] ** 4 * a4 + u[:, None] ** 5 * a5)
    dx = (d0 + 3.0 * u[:, None] ** 2 * a3 + 4.0 * u[:, None] ** 3 * a4
          + 5.0 * u[:, None] ** 4 * a5) / duration
    return x, dx


def _orientation_error(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    return np.linalg.norm(_quat_log(quaternion_multiply(a, quaternion_conjugate(b))), axis=-1)


def _max_norm(values: np.ndarray) -> float:
    return float(np.max(np.linalg.norm(values, axis=-1)))


def build_startup_entry(
    start: ReferenceFrame,
    target: ReferenceMotion,
    *,
    fk: Callable[[np.ndarray, np.ndarray, np.ndarray], tuple[np.ndarray, np.ndarray]],
    config: StartupEntryConfig,
    _startup_only: bool = True,
) -> ReferenceMotion:
    """Build one fixed-duration, 50 Hz, kinematic startup bridge.

    ``fk`` receives named-layout body29 joints and world root poses and returns
    named-layout 14-body link-origin poses. No contact or dynamic validity is
    inferred by this interpolation.
    """
    if target.frame_count < 2:
        raise ValueError("startup target must contain at least two frames")
    if _startup_only and target.metadata.get("execution_scope") != "initial_wait_only":
        raise ValueError("startup target must explicitly have execution_scope='initial_wait_only'")
    if _startup_only and target.metadata.get("carrying") is not False:
        raise ValueError("startup target must explicitly be non-carrying")
    if len(target.joint_names) != 29 or len(target.body_names) != 14:
        raise ValueError("startup entry requires explicit body29 and named 14-body layouts")
    root_name = target.metadata.get("root_body")
    support_names = target.metadata.get("support_bodies")
    limits = target.metadata.get("transition_limits")
    if (root_name not in target.body_names or not isinstance(support_names, (list, tuple))
            or (_startup_only and not support_names)
            or any(name not in target.body_names for name in support_names)):
        raise ValueError("target must name its root_body and valid support_bodies")
    if not isinstance(limits, dict) or "max_velocity_jump" not in limits:
        raise ValueError("target must declare transition_limits.max_velocity_jump")
    velocity_jump = limits["max_velocity_jump"]
    if (isinstance(velocity_jump, bool) or not isinstance(velocity_jump, (int, float))
            or not np.isfinite(velocity_jump) or velocity_jump < 0.0):
        raise ValueError("max_velocity_jump must be finite and nonnegative")

    joints, bodies = len(target.joint_names), len(target.body_names)
    q0 = _array(start.joint_pos, (joints,), "start.joint_pos")
    qd0 = _array(start.joint_vel, (joints,), "start.joint_vel")
    bp0 = _array(start.body_pos, (bodies, 3), "start.body_pos")
    bq0 = normalize_quaternion(_array(start.body_quat, (bodies, 4), "start.body_quat"))
    bv0 = _array(start.body_lin_vel, (bodies, 3), "start.body_lin_vel")
    bw0 = _array(start.body_ang_vel, (bodies, 3), "start.body_ang_vel")
    q1, qd1 = target.joint_pos[0], target.joint_vel[0]
    root = target.body_index(root_name)
    rp0, rq0, rv0, rw0 = bp0[root], bq0[root], bv0[root], bw0[root]
    rp1, rq1 = target.body_pos[0, root], target.body_quat[0, root]
    rv1, rw1 = target.body_lin_vel[0, root], target.body_ang_vel[0, root]

    check_p, check_q = fk(np.stack((q0, q1)), np.stack((rp0, rp1)), np.stack((rq0, rq1)))
    check_p = _array(check_p, (2, bodies, 3), "fk body positions")
    check_q = normalize_quaternion(_array(check_q, (2, bodies, 4), "fk body quaternions"))
    expected_p = np.stack((bp0, target.body_pos[0]))
    expected_q = np.stack((bq0, target.body_quat[0]))
    if np.max(np.linalg.norm(check_p - expected_p, axis=-1)) > config.fk_position_tolerance_m:
        raise ValueError("native or target body positions disagree with injected FK")
    if np.max(_orientation_error(check_q, expected_q)) > config.fk_orientation_tolerance_rad:
        raise ValueError("native or target body orientations disagree with injected FK")

    count = int(round(config.duration_s * REFERENCE_HZ)) + 1
    timestamps = np.arange(count, dtype=np.float64) / REFERENCE_HZ
    u = timestamps / config.duration_s
    joint_pos, joint_vel = _quintic(q0, q1, qd0, qd1, config.duration_s, u)
    root_pos, root_vel = _quintic(rp0, rp1, rv0, rv1, config.duration_s, u)
    relative = _quat_log(quaternion_multiply(rq1, quaternion_conjugate(rq0)))
    end_rotvec_rate = _left_jacobian_inverse(relative) @ rw1
    rotvec, _ = _quintic(np.zeros(3), relative, rw0, end_rotvec_rate, config.duration_s, u)
    root_quat = quaternion_multiply(_quat_exp(rotvec), rq0)

    body_pos, body_quat = fk(joint_pos, root_pos, root_quat)
    body_pos = _array(body_pos, (count, bodies, 3), "fk body positions")
    body_quat = normalize_quaternion(_array(body_quat, (count, bodies, 4), "fk body quaternions"))
    joint_pos[0], joint_pos[-1] = q0, q1
    joint_vel[0], joint_vel[-1] = qd0, qd1
    body_pos[0], body_pos[-1] = bp0, target.body_pos[0]
    body_quat[0], body_quat[-1] = bq0, target.body_quat[0]
    body_lin_vel = np.gradient(body_pos, timestamps, axis=0, edge_order=2)
    body_ang_vel = angular_velocity(body_quat, timestamps)
    body_lin_vel[0], body_lin_vel[-1] = bv0, target.body_lin_vel[0]
    body_ang_vel[0], body_ang_vel[-1] = bw0, target.body_ang_vel[0]

    joint_acc = np.gradient(joint_vel, timestamps, axis=0, edge_order=2)
    body_acc = np.gradient(body_lin_vel, timestamps, axis=0, edge_order=2)
    metrics = {
        "max_joint_speed_rad_s": float(np.max(np.abs(joint_vel))),
        "max_joint_acceleration_rad_s2": float(np.max(np.abs(joint_acc))),
        "max_body_speed_m_s": _max_norm(body_lin_vel),
        "max_body_acceleration_m_s2": _max_norm(body_acc),
        "max_body_angular_speed_rad_s": _max_norm(body_ang_vel),
        "max_foot_excursion_m": (float(max(np.max(np.linalg.norm(
            body_pos[:, target.body_index(n)] - bp0[target.body_index(n)], axis=-1))
            for n in support_names)) if support_names else 0.0),
    }
    for name, observed in metrics.items():
        if not _startup_only and name == "max_foot_excursion_m":
            continue
        if observed > getattr(config, name) + 1e-10:
            raise ValueError(f"reference entry {name}={observed:.9g} exceeds configured bound")

    dt = 1.0 / REFERENCE_HZ
    initial_joint_fd = (joint_pos[1] - joint_pos[0]) / dt
    final_joint_fd = (joint_pos[-1] - joint_pos[-2]) / dt
    initial_body_fd = (body_pos[1] - body_pos[0]) / dt
    final_body_fd = (body_pos[-1] - body_pos[-2]) / dt
    initial_ang_fd = angular_velocity(body_quat[:2], np.array([0.0, dt]))[0]
    final_ang_fd = angular_velocity(body_quat[-2:], np.array([0.0, dt]))[-1]
    initial_jump = max(float(np.max(np.abs(initial_joint_fd - qd0))),
                       _max_norm(initial_body_fd - bv0), _max_norm(initial_ang_fd - bw0))
    final_jump = max(float(np.max(np.abs(final_joint_fd - qd1))),
                     _max_norm(final_body_fd - target.body_lin_vel[0]),
                     _max_norm(final_ang_fd - target.body_ang_vel[0]))
    if max(initial_jump, final_jump) > velocity_jump + 1e-10:
        raise ValueError("startup finite-difference endpoint derivative mismatch exceeds "
                         "target max_velocity_jump")

    metadata = {
        "derived": "quintic_startup_entry",
        "source_state": {"motion_id": start.motion_id, "frame_index": int(start.frame_index)},
        "target_motion_id": target.motion_id,
        "entry_target": target.motion_id,
        "execution_scope": "initial_wait_only",
        "carrying": False,
        "root_body": root_name,
        "support_bodies": list(support_names),
        "transition_limits": dict(limits),
        "startup_contact": "unknown",
        "dynamics_validated": False,
        "contact_validated": False,
        "interpolation_hz": REFERENCE_HZ,
        "configured_bounds": {item.name: float(getattr(config, item.name)) for item in fields(config)},
        "observed_bounds": metrics,
        "initial_finite_difference_velocity_jump": initial_jump,
        "final_finite_difference_velocity_jump": final_jump,
    }
    phases = ("unknown",) * (count - 1) + (target.support_phase[0],)
    return ReferenceMotion(
        motion_id=f"startup_entry_to_{target.motion_id}", timestamps=timestamps,
        joint_names=target.joint_names, body_names=target.body_names,
        joint_pos=joint_pos, joint_vel=joint_vel, body_pos=body_pos, body_quat=body_quat,
        body_lin_vel=body_lin_vel, body_ang_vel=body_ang_vel, support_phase=phases,
        allowed_successors=(target.motion_id,), metadata=metadata)


def build_reference_entry(
    source_endpoint: ReferenceFrame,
    aligned_target: ReferenceMotion,
    *,
    fk: Callable[[np.ndarray, np.ndarray, np.ndarray], tuple[np.ndarray, np.ndarray]],
    config: StartupEntryConfig,
    joint_position_limits: np.ndarray,
) -> ReferenceMotion:
    """Join moving references with local tangents, not duration-scaled overshoot.

    Each endpoint tangent acts for one control interval. Three zero-acceleration
    endpoint quintics join p0/v0 -> p0+dt*v0/0 -> p1-dt*v1/0 -> p1/v1.
    The endpoint curves are monotone inside their tangent hull; the middle is a
    rest-to-rest quintic. Thus their continuous position envelope is known even
    though the one-tick endpoint curves have no interior 50 Hz samples.

    Root rotation uses the same construction on SO(3); named link poses use FK.
    Recorded link twists are retained exactly at the splice. They may be source
    finite differences, not instantaneous FK derivatives: a backward FK chord
    cannot in general equal the recorded forward chord. That difference is
    reported, not hidden by changing the source or applying startup thresholds.
    """
    start, target = source_endpoint, aligned_target
    if target.frame_count < 2 or len(target.joint_names) != 29 or len(target.body_names) != 14:
        raise ValueError("reference entry needs body29, named14 and at least two target frames")
    root_name = target.metadata.get("root_body")
    if root_name not in target.body_names:
        raise ValueError("reference entry target must name its root_body")
    count = int(round(config.duration_s * REFERENCE_HZ)) + 1
    if count < 5:
        raise ValueError("local-tangent reference entry needs at least four control intervals")
    dt = 1.0 / REFERENCE_HZ
    timestamps = np.arange(count, dtype=np.float64) * dt
    middle_duration = config.duration_s - 2.0 * dt
    middle_u = (timestamps[1:-1] - dt) / middle_duration
    joints, bodies = len(target.joint_names), len(target.body_names)
    limits = _array(joint_position_limits, (joints, 2), "joint_position_limits")
    if np.any(limits[:, 0] >= limits[:, 1]):
        raise ValueError("joint_position_limits must have increasing lower/upper bounds")
    q0 = _array(start.joint_pos, (joints,), "source.joint_pos")
    v0 = _array(start.joint_vel, (joints,), "source.joint_vel")
    bp0 = _array(start.body_pos, (bodies, 3), "source.body_pos")
    bq0 = normalize_quaternion(_array(start.body_quat, (bodies, 4), "source.body_quat"))
    bv0 = _array(start.body_lin_vel, (bodies, 3), "source.body_lin_vel")
    bw0 = _array(start.body_ang_vel, (bodies, 3), "source.body_ang_vel")
    q1, v1 = target.joint_pos[0], target.joint_vel[0]
    root = target.body_index(root_name)
    rp0, rq0 = bp0[root], bq0[root]
    rp1, rq1 = target.body_pos[0, root], target.body_quat[0, root]
    rv0, rw0 = bv0[root], bw0[root]
    rv1, rw1 = target.body_lin_vel[0, root], target.body_ang_vel[0, root]

    def local_curve(p0, p1, velocity0, velocity1):
        a, b = p0 + dt * velocity0, p1 - dt * velocity1
        middle, velocity = _quintic(a, b, np.zeros_like(p0), np.zeros_like(p1),
                                    middle_duration, middle_u)
        return (np.concatenate((p0[None], middle, p1[None])),
                np.concatenate((velocity0[None], velocity, velocity1[None])),
                np.stack((p0, a, b, p1)))

    joint_pos, joint_vel, joint_hull = local_curve(q0, q1, v0, v1)
    # This checks only our generated bridge, not the accepted source trajectory.
    if np.any(joint_hull < limits[:, 0] - 1e-10) or np.any(joint_hull > limits[:, 1] + 1e-10):
        raise ValueError("generated reference-entry tangent hull exceeds physical joint limits")
    root_pos, _, root_hull = local_curve(rp0, rp1, rv0, rv1)
    if max(np.linalg.norm(dt * rw0), np.linalg.norm(dt * rw1)) >= np.pi:
        raise ValueError("reference-entry root tangent crosses the SO(3) logarithm branch")
    ra = quaternion_multiply(_quat_exp(dt * rw0), rq0)
    rb = quaternion_multiply(_quat_exp(-dt * rw1), rq1)
    relative = _quat_log(quaternion_multiply(rb, quaternion_conjugate(ra)))
    middle_rotvec, _ = _quintic(np.zeros(3), relative, np.zeros(3), np.zeros(3),
                               middle_duration, middle_u)
    root_quat = np.concatenate((rq0[None], quaternion_multiply(_quat_exp(middle_rotvec), ra),
                                rq1[None]))
    body_pos, body_quat = fk(joint_pos, root_pos, root_quat)
    body_pos = _array(body_pos, (count, bodies, 3), "fk body positions")
    body_quat = normalize_quaternion(_array(body_quat, (count, bodies, 4), "fk body quaternions"))
    expected_p = np.stack((bp0, target.body_pos[0]))
    expected_q = np.stack((bq0, target.body_quat[0]))
    if _max_norm(body_pos[[0, -1]] - expected_p) > config.fk_position_tolerance_m:
        raise ValueError("source or target body positions disagree with injected FK")
    if float(np.max(_orientation_error(body_quat[[0, -1]], expected_q))) > config.fk_orientation_tolerance_rad:
        raise ValueError("source or target body orientations disagree with injected FK")
    joint_pos[0], joint_pos[-1] = q0, q1
    joint_vel[0], joint_vel[-1] = v0, v1
    body_pos[0], body_pos[-1] = expected_p
    body_quat[0], body_quat[-1] = expected_q
    middle_linear = np.gradient(body_pos[1:-1], timestamps[1:-1], axis=0, edge_order=2)
    middle_angular = angular_velocity(body_quat[1:-1], timestamps[1:-1])
    middle_linear[[0, -1]], middle_angular[[0, -1]] = 0.0, 0.0
    body_lin_vel = np.concatenate((bv0[None], middle_linear, target.body_lin_vel[:1]))
    body_ang_vel = np.concatenate((bw0[None], middle_angular, target.body_ang_vel[:1]))
    middle_metrics = {
        "max_joint_speed_rad_s": float(1.875 * np.max(np.abs(joint_hull[2] - joint_hull[1])) / middle_duration),
        "max_joint_acceleration_rad_s2": float(
            10 / np.sqrt(3) * np.max(np.abs(joint_hull[2] - joint_hull[1])) / middle_duration**2),
        "max_body_speed_m_s": _max_norm(middle_linear),
        "max_body_acceleration_m_s2": _max_norm(np.gradient(
            middle_linear, timestamps[1:-1], axis=0, edge_order=2)),
        "max_body_angular_speed_rad_s": _max_norm(middle_angular),
    }
    for name, value in middle_metrics.items():
        if value > getattr(config, name) + 1e-10:
            raise ValueError(f"generated reference-entry middle {name}={value:.9g} exceeds configured bound")
    # Endpoint joint/root chords exactly preserve one tick of the given tangent.
    joint_chord_error = max(float(np.max(np.abs((joint_pos[1] - q0) / dt - v0))),
                            float(np.max(np.abs((q1 - joint_pos[-2]) / dt - v1))))
    root_chord_error = max(_max_norm((root_pos[1] - rp0) / dt - rv0),
                           _max_norm((rp1 - root_pos[-2]) / dt - rv1))
    root_angular_error = max(
        _max_norm(angular_velocity(root_quat[:2], timestamps[:2])[0] - rw0),
        _max_norm(angular_velocity(root_quat[-2:], timestamps[-2:])[-1] - rw1))
    if max(joint_chord_error, root_chord_error, root_angular_error) > 1e-6:
        raise ValueError("generated reference-entry endpoint tangent mismatch")
    metadata = {
        "derived": "local_tangent_quintic_reference_entry",
        "source_state": {"motion_id": start.motion_id, "frame_index": int(start.frame_index)},
        "execution_scope": "transient_reference_entry", "entry_target": target.motion_id,
        "root_body": root_name, "support_bodies": [],
        "support_validated": False, "contact_validated": False, "dynamics_validated": False,
        "interpolation_hz": REFERENCE_HZ, "endpoint_tangent_duration_s": dt,
        "continuous_joint_position_hull_min": joint_hull.min(axis=0).tolist(),
        "continuous_joint_position_hull_max": joint_hull.max(axis=0).tolist(),
        "root_position_hull": root_hull.tolist(),
        "middle_observed_bounds": middle_metrics,
        "middle_bound_convention": "analytic joint extrema; sampled FK link derivatives",
        "target_outgoing_joint_chord_difference_rad_s": float(np.max(np.abs(
            (target.joint_pos[1] - q1) / dt - v1))),
        "target_outgoing_root_linear_chord_difference_m_s": _max_norm(
            (target.body_pos[1, root] - rp1) / dt - rv1),
        "target_outgoing_root_angular_chord_difference_rad_s": _max_norm(
            angular_velocity(target.body_quat[:2, root], np.array([0.0, dt]))[0] - rw1),
        "endpoint_joint_chord_error": joint_chord_error,
        "endpoint_root_chord_error": root_chord_error,
        "endpoint_root_angular_chord_error": root_angular_error,
        "endpoint_curve_peak_joint_speed_bound_rad_s": float(1.512 * max(np.max(abs(v0)), np.max(abs(v1)))),
        "endpoint_curve_peak_joint_acceleration_bound_rad_s2": float(
            (224 + 152 * np.sqrt(19)) / 225 / dt * max(np.max(abs(v0)), np.max(abs(v1)))),
        "endpoint_curve_peak_root_speed_bound_m_s": float(1.512 * max(np.linalg.norm(rv0), np.linalg.norm(rv1))),
        "endpoint_curve_peak_root_acceleration_bound_m_s2": float(
            (224 + 152 * np.sqrt(19)) / 225 / dt * max(np.linalg.norm(rv0), np.linalg.norm(rv1))),
        "endpoint_curve_peak_root_angular_speed_bound_rad_s": float(1.512 * max(np.linalg.norm(rw0), np.linalg.norm(rw1))),
        "endpoint_curve_peak_root_angular_acceleration_bound_rad_s2": float(
            (224 + 152 * np.sqrt(19)) / 225 / dt * max(np.linalg.norm(rw0), np.linalg.norm(rw1))),
        "incoming_body_linear_chord_difference_m_s": _max_norm(
            (body_pos[-1] - body_pos[-2]) / dt - target.body_lin_vel[0]),
        "incoming_body_angular_chord_difference_rad_s": _max_norm(
            angular_velocity(body_quat[-2:], timestamps[-2:])[-1] - target.body_ang_vel[0]),
        "link_twist_boundary_convention": "exact recorded endpoint fields; FK chord difference reported, not instantaneous-derivative equality",
    }
    return ReferenceMotion(
        motion_id=f"reference_entry_{start.motion_id}_to_{target.motion_id}",
        timestamps=timestamps, joint_names=target.joint_names, body_names=target.body_names,
        joint_pos=joint_pos, joint_vel=joint_vel, body_pos=body_pos, body_quat=body_quat,
        body_lin_vel=body_lin_vel, body_ang_vel=body_ang_vel,
        support_phase=("unknown",) * count, allowed_successors=(target.motion_id,), metadata=metadata)
