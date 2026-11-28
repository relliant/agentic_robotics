"""Combine received G1 samples with the composed tracker's stateless FK.

Odometry position is assumed to describe the pelvis origin in the same world
frame as the pelvis IMU quaternion, with Z-up and floor at world z=0. These
assumptions require site verification. Timestamps are local monotonic receipt
times, not synchronized sensor times.
"""
from __future__ import annotations

from threading import RLock
from time import monotonic
import numpy as np

from atlas_harness.core.execution import RobotStateSample
from atlas_harness.core.geometry import quaternion_multiply as _mul, quaternion_rotate as _rotate
from .body_dds import MOTOR_NAMES


def _finite_vector(value, shape, name):
    result = np.asarray(value, dtype=float)
    if result.shape != shape or not np.isfinite(result).all():
        raise ValueError(f"invalid {name}")
    return result.copy()


class G1OdomEstimator:
    def __init__(self, reference_fk, joint_names, body_names, *, velocity_frame: str,
                 frames_aligned: bool, odom_timeout_s: float, state_timeout_s: float,
                 max_skew_s: float, clock=monotonic, derivative_step_s: float = 0.002):
        self.reference_fk = reference_fk
        self.joint_names, self.body_names = tuple(joint_names), tuple(body_names)
        if len(self.joint_names) != 29 or set(self.joint_names) != set(MOTOR_NAMES):
            raise ValueError("expected 29 distinct named G1 joints")
        if len(self.body_names) != 14 or len(set(self.body_names)) != 14 or "pelvis" not in self.body_names:
            raise ValueError("expected 14 distinct selected bodies including pelvis")
        if velocity_frame not in ("body", "world") or frames_aligned is not True:
            raise ValueError("confirm pelvis/world alignment and specify odometry velocity frame")
        if any(not np.isfinite(v) or v <= 0 for v in (odom_timeout_s, state_timeout_s, max_skew_s, derivative_step_s)):
            raise ValueError("timeouts, skew and derivative step must be finite and positive")
        self.velocity_frame, self.odom_timeout_s = velocity_frame, odom_timeout_s
        self.state_timeout_s, self.max_skew_s = state_timeout_s, max_skew_s
        self.derivative_step_s, self._clock = derivative_step_s, clock
        self._lock = RLock()
        self._odom = None

    def update_odom(self, msg):
        """DDS callback; malformed data invalidates the previous sample."""
        with self._lock:
            try:
                position = _finite_vector(msg.position, (3,), "odometry position")
                velocity = _finite_vector(msg.velocity, (3,), "odometry velocity")
                self._odom = (self._clock(), position, velocity)
            except Exception:
                self._odom = None

    def reset(self):
        """Discard odometry retained from a previous subscription or episode."""
        with self._lock:
            self._odom = None

    def healthy(self):
        with self._lock:
            return self._odom is not None and 0 <= self._clock() - self._odom[0] <= self.odom_timeout_s

    def estimate(self, low_state):
        """Return current state; reject stale or poorly paired receipt times.

        Link twists use a centered directional derivative of FK from measured
        joint velocities and root twist. They are kinematic estimates, not IMU
        measurements at each link. No previous frame or checkpoint is needed.
        """
        now = self._clock()
        with self._lock:
            if self._odom is None:
                raise RuntimeError("odometry unavailable")
            ts, position, velocity = self._odom
            position, velocity = position.copy(), velocity.copy()
        if not 0 <= now - ts <= self.odom_timeout_s or not 0 <= now - low_state.timestamp <= self.state_timeout_s:
            raise RuntimeError("state or odometry stale")
        if abs(low_state.timestamp - ts) > self.max_skew_s:
            raise RuntimeError("lowstate/odometry receipt skew exceeds limit")
        if len(low_state.joint_names) != 29 or set(low_state.joint_names) != set(self.joint_names):
            raise ValueError("lowstate joint names mismatch")
        index = [low_state.joint_names.index(n) for n in self.joint_names]
        q = _finite_vector(low_state.joint_position, (29,), "joint position")[index]
        dq = _finite_vector(low_state.joint_velocity, (29,), "joint velocity")[index]
        quat = _finite_vector(low_state.quaternion_wxyz, (4,), "IMU quaternion")
        norm = np.linalg.norm(quat)
        if norm < 1e-8:
            raise ValueError("zero IMU quaternion")
        quat /= norm
        omega = _finite_vector(low_state.angular_velocity_body, (3,), "IMU angular velocity")
        linear = _rotate(quat, velocity) if self.velocity_frame == "body" else velocity
        h = self.derivative_step_s
        speed = np.linalg.norm(omega)
        def rotation(dt):
            if speed == 0:
                return quat.copy()
            angle = speed * dt / 2
            return _mul(quat, np.r_[np.cos(angle), omega / speed * np.sin(angle)])
        pos, rot = self.reference_fk(np.stack((q, q-h*dq, q+h*dq)),
            np.stack((position, position-h*linear, position+h*linear)),
            np.stack((quat, rotation(-h), rotation(h))))
        pos = _finite_vector(pos, (3, 14, 3), "FK positions")
        rot = _finite_vector(rot, (3, 14, 4), "FK rotations")
        norms = np.linalg.norm(rot, axis=-1, keepdims=True)
        if np.any(norms < 1e-8):
            raise ValueError("invalid FK quaternion")
        rot /= norms
        world_omega = []
        for minus, plus in zip(rot[1], rot[2]):
            if np.dot(minus, plus) < 0:
                plus = -plus
            delta = _mul(plus, minus * [1, -1, -1, -1])
            v = np.linalg.norm(delta[1:])
            world_omega.append(np.zeros(3) if v < 1e-15 else delta[1:] / v * (2*np.arctan2(v, delta[0])/(2*h)))
        velocities = (pos[2] - pos[1]) / (2*h)
        world_omega = np.asarray(world_omega)
        # The pelvis is the world-pose anchor; avoid numerical derivative error.
        root = self.body_names.index("pelvis")
        velocities[root], world_omega[root] = linear, _rotate(quat, omega)
        poses = {name: (pos[0, i].copy(), rot[0, i].copy()) for i, name in enumerate(self.body_names)}
        twists = {name: (velocities[i].copy(), world_omega[i].copy()) for i, name in enumerate(self.body_names)}
        return RobotStateSample(sim_time_s=low_state.timestamp, joint_names=self.joint_names,
            joint_position=q, joint_velocity=dq, root_position_w=position,
            root_quaternion_wxyz=quat, root_angular_velocity_body=omega,
            body_pose_w=poses, fell=bool(position[2] <= 0.30),
            root_linear_velocity_w=linear, body_velocity_w=twists)
