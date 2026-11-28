"""MuJoCo's sole 1 ms physics stepper for ATLAS control.

Native MuJoCo is imported only while constructing an adapter (or supplied
explicitly for offline stand-ins).  Importing this module has no native, Torch,
CUDA, viewer, or renderer side effects.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Mapping, Sequence

import numpy as np

from .camera import RgbdSnapshot
from .rendering import MuJoCoRenderOptions


@dataclass(frozen=True)
class RobotObservation:
    sim_time_s: float
    joint_names: tuple[str, ...]
    joint_position: np.ndarray
    joint_velocity: np.ndarray
    root_position_w: np.ndarray
    root_quaternion_wxyz: np.ndarray
    root_angular_velocity_body: np.ndarray
    body_pose_w: Mapping[str, tuple[np.ndarray, np.ndarray]]
    rgbd: RgbdSnapshot
    fell: bool
    root_linear_velocity_w: np.ndarray | None = None
    body_velocity_w: Mapping[str, tuple[np.ndarray, np.ndarray]] | None = None


@dataclass(frozen=True)
class _Joint:
    name: str
    joint_id: int
    qposadr: int
    dofadr: int
    lower: float
    upper: float


@dataclass(frozen=True)
class _Actuator:
    joint: _Joint
    actuator_id: int
    kp: float
    kd: float
    effort_limit: float
    gear: float


class MuJoCoAdapter:
    """Named G1/Dex3 control and observation boundary with exactly 20 mj_step calls."""

    PHYSICS_DT = 0.001
    SUBSTEPS = 20

    def __init__(self, model, data, *, body_joint_names: Sequence[str], selected_body_names: Sequence[str],
                 root_body_name: str = "pelvis", actuator_config: Mapping[str, Mapping[str, object]],
                 camera_renderer, episode_initializer=None, task_evaluator=None, after_control_tick=None,
                 cancel=None, viewer=None, mj_module=None, physics_dt_s: float = PHYSICS_DT,
                 substeps_per_control_tick: int = SUBSTEPS,
                 joint_name_map: Mapping[str, str] | None = None,
                 body_name_map: Mapping[str, str] | None = None,
                 render_options: MuJoCoRenderOptions | None = None):
        self.model, self.data = model, data
        self.render_options = MuJoCoRenderOptions() if render_options is None else render_options
        self._mj = _load_mujoco() if mj_module is None else mj_module
        if float(physics_dt_s) != self.PHYSICS_DT or int(substeps_per_control_tick) != self.SUBSTEPS:
            raise ValueError("MuJoCoAdapter requires the unique 1 ms × 20 physics stepper")
        if not np.isclose(float(model.opt.timestep), self.PHYSICS_DT, rtol=0, atol=1e-12):
            raise ValueError("MuJoCo model timestep must be exactly 0.001 seconds")
        if not callable(getattr(camera_renderer, "capture", None)):
            raise TypeError("camera_renderer must provide capture(model, data, *, frame_id, sim_time_s)")
        for name, callback in (("episode_initializer", episode_initializer), ("task_evaluator", task_evaluator),
                               ("after_control_tick", after_control_tick)):
            if callback is not None and not callable(callback):
                raise TypeError(f"{name} must be callable when provided")
        self._camera, self._initializer, self._evaluator = camera_renderer, episode_initializer, task_evaluator
        self._after_control_tick, self._cancel, self._viewer = after_control_tick, cancel, viewer
        self._body_joint_names = tuple(body_joint_names)
        if len(self._body_joint_names) != 29 or len(set(self._body_joint_names)) != 29:
            raise ValueError("body_joint_names must identify the 29 unique ScaleBFM joints")
        self._body_joints = frozenset(self._body_joint_names)
        if len(selected_body_names) != len(set(selected_body_names)) or not selected_body_names:
            raise ValueError("selected_body_names must be unique and nonempty")
        self._joint_name_map = _native_names(actuator_config, joint_name_map, "joint")
        self._body_name_map = _native_names(selected_body_names, body_name_map, "body")
        if root_body_name not in self._body_name_map:
            raise ValueError("selected_body_names must include root_body_name")
        self._joints = {name: self._joint(name) for name in actuator_config}
        if not self._body_joints.issubset(self._joints):
            raise ValueError("actuator_config must include every named body29 joint")
        self._actuators = {name: self._actuator(self._joints[name], config) for name, config in actuator_config.items()}
        actuator_ids = [actuator.actuator_id for actuator in self._actuators.values()]
        if len(actuator_ids) != len(set(actuator_ids)):
            raise ValueError("each configured joint must own one distinct actuator")
        configured_ids = set(actuator_ids)
        unowned = [index for index in range(int(model.nu)) if index not in configured_ids]
        if unowned:
            raise ValueError(f"MuJoCo model contains unowned actuators: {unowned}")
        self._body_ids = {name: self._body_id(name) for name in selected_body_names}
        self._root_body_id = self._body_id(root_body_name)
        if root_body_name not in self._body_ids:
            raise ValueError("selected_body_names must include root_body_name")
        self._frame_id, self._episode_seed, self._closed = 0, None, False
        self._warning_counts = self._warning_snapshot()
        self._mj.mj_forward(self.model, self.data)
        self._assert_no_numerical_warning("initial forward")
        self._assert_finite_state("initial forward")

    @property
    def episode_seed(self) -> int | None:
        return self._episode_seed

    def reset_episode(self) -> RobotObservation:
        self._require_open()
        self._mj.mj_resetData(self.model, self.data)
        self._warning_counts = self._warning_snapshot()
        reset_time = float(self.data.time)
        seed = None if self._initializer is None else self._initializer(self.model, self.data)
        if float(self.data.time) != reset_time:
            raise RuntimeError("episode_initializer must not advance simulation time")
        if seed is not None and (isinstance(seed, bool) or not isinstance(seed, int) or not 0 <= seed <= 0xFFFFFFFFFFFFFFFF):
            raise RuntimeError("episode_initializer must return a uint64 seed or None")
        self._episode_seed, self._frame_id = seed, 0
        self._mj.mj_forward(self.model, self.data)
        self._assert_no_numerical_warning("episode reset")
        self._assert_finite_state("episode reset")
        self._sync_viewer()
        return self._observe()

    def control_tick(self, targets_by_name: Mapping[str, float]) -> RobotObservation:
        self._require_open()
        if self._cancelled():
            raise RuntimeError("MuJoCo simulation was cancelled or stopped")
        if set(targets_by_name) != set(self._actuators):
            missing = sorted(set(self._actuators) - set(targets_by_name))
            extra = sorted(set(targets_by_name) - set(self._actuators))
            raise KeyError(f"joint targets must match configured actuators; missing={missing}, extra={extra}")
        targets = {name: float(value) for name, value in targets_by_name.items()}
        if not all(np.isfinite(value) for value in targets.values()):
            raise ValueError("joint targets contain NaN or infinity")
        # The body policy produces PD equilibrium targets, so its targets stay
        # unmodified. Only independent hand command targets get hard-limit checks.
        invalid_hands = [name for name, target in targets.items()
                         if name not in self._body_joints and not (self._joints[name].lower <= target <= self._joints[name].upper)]
        if invalid_hands:
            raise ValueError(f"joint targets outside articulation hard limits: {invalid_hands}")
        for _ in range(self.SUBSTEPS):
            if self._cancelled():
                raise RuntimeError("MuJoCo simulation was cancelled during control tick")
            self._assert_finite_state("pre-step PD")
            for name, actuator in self._actuators.items():
                q = float(self.data.qpos[actuator.joint.qposadr])
                dq = float(self.data.qvel[actuator.joint.dofadr])
                torque = actuator.kp * (targets[name] - q) - actuator.kd * dq
                if not np.isfinite(torque):
                    raise RuntimeError("nonfinite derived PD torque")
                torque = float(np.clip(torque, -actuator.effort_limit, actuator.effort_limit))
                control = torque / actuator.gear
                if not np.isfinite(control):
                    raise RuntimeError("nonfinite gear-derived MuJoCo control")
                self.data.ctrl[actuator.actuator_id] = control
            time_before_step = float(self.data.time)
            self._mj.mj_step(self.model, self.data)
            expected_time = time_before_step + self.PHYSICS_DT
            if not np.isclose(float(self.data.time), expected_time, rtol=0, atol=1e-12):
                raise RuntimeError("MuJoCo step did not advance exactly 0.001 seconds")
            self._assert_no_numerical_warning("MuJoCo step")
            self._assert_finite_state("MuJoCo step")
        # Recompute position/orientation/Jacobian-dependent fields after final integration.
        self._mj.mj_forward(self.model, self.data)
        self._assert_no_numerical_warning("final forward")
        self._assert_finite_state("final forward")
        if self._after_control_tick is not None:
            callback_time = float(self.data.time)
            self._after_control_tick(self.model, self.data)
            if float(self.data.time) != callback_time:
                raise RuntimeError("after_control_tick must not advance simulation time")
        self._frame_id += 1
        self._sync_viewer()
        return self._observe()

    def reference_joint_position_limits(self, names: Sequence[str]) -> np.ndarray:
        if len(names) != len(set(names)) or not set(names).issubset(self._body_joints):
            raise ValueError("reference limits require unique configured body joint names")
        return np.asarray([[self._joints[name].lower, self._joints[name].upper] for name in names], dtype=float)

    def evaluate_task_geometry(self) -> dict[str, object]:
        if self._evaluator is None:
            return {"status": "error", "geometry_success": None, "error": "no task evaluator was injected"}
        evaluation_time = float(self.data.time)
        result = self._evaluator(self.model, self.data)
        if float(self.data.time) != evaluation_time:
            raise RuntimeError("task_evaluator must not advance simulation time")
        if not isinstance(result, dict):
            raise TypeError("task_evaluator must return a dictionary")
        return result

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        error = None
        for resource in (self._viewer, self._camera):
            close = getattr(resource, "close", None)
            if callable(close):
                try:
                    close()
                except Exception as exc:
                    if error is None:
                        error = exc
        if error is not None:
            raise error

    def _observe(self) -> RobotObservation:
        self._assert_finite_state("observation")
        sim_time = float(self.data.time)
        rgbd = self._camera.capture(self.model, self.data, frame_id=self._frame_id, sim_time_s=sim_time)
        if float(self.data.time) != sim_time:
            raise RuntimeError("camera capture must not advance simulation time")
        if rgbd.frame_id != self._frame_id or not np.isclose(rgbd.sim_time_s, sim_time, rtol=0, atol=1e-9):
            raise RuntimeError("RGB-D capture must be synchronized with current MuJoCo state")
        poses, velocities = {}, {}
        for name, body_id in self._body_ids.items():
            pos = np.asarray(self.data.xpos[body_id], dtype=float).copy()
            quat = _unit_wxyz(self.data.xquat[body_id])
            jacp, jacr = np.zeros((3, self.model.nv)), np.zeros((3, self.model.nv))
            self._mj.mj_jac(self.model, self.data, jacp, jacr, pos, body_id)
            linear, angular = jacp @ self.data.qvel, jacr @ self.data.qvel
            if not np.all(np.isfinite(pos)) or not np.all(np.isfinite(linear)) or not np.all(np.isfinite(angular)):
                raise RuntimeError(f"nonfinite pose or Jacobian-derived velocity for body: {name}")
            velocities[name] = (linear, angular)
            poses[name] = (pos, quat)
        root_pos, root_quat = poses[next(name for name, ident in self._body_ids.items() if ident == self._root_body_id)]
        root_linear, root_angular_w = velocities[next(name for name, ident in self._body_ids.items() if ident == self._root_body_id)]
        return RobotObservation(sim_time, tuple(self._actuators),
            np.asarray([self.data.qpos[item.joint.qposadr] for item in self._actuators.values()], dtype=float),
            np.asarray([self.data.qvel[item.joint.dofadr] for item in self._actuators.values()], dtype=float),
            root_pos, root_quat, _rotate_world_to_body(root_quat, root_angular_w), poses, rgbd,
            bool(root_pos[2] <= np.asarray(.30, dtype=root_pos.dtype)), root_linear, velocities)

    def _joint(self, name: str) -> _Joint:
        identifier = self._name_id("mjOBJ_JOINT", self._joint_name_map[name])
        if identifier < 0:
            raise ValueError(f"unknown joint: {name}")
        if int(self.model.jnt_type[identifier]) != int(self._mj.mjtJoint.mjJNT_HINGE):
            raise ValueError(f"actuated joint must be a hinge: {name}")
        if not bool(self.model.jnt_limited[identifier]):
            raise ValueError(f"actuated joint must declare hard limits: {name}")
        qposadr, dofadr = int(self.model.jnt_qposadr[identifier]), int(self.model.jnt_dofadr[identifier])
        if not (0 <= qposadr < int(self.model.nq) and 0 <= dofadr < int(self.model.nv)):
            raise ValueError(f"joint qpos/dof address outside model state: {name}")
        limits = np.asarray(self.model.jnt_range[identifier], dtype=float)
        if limits.shape != (2,) or not np.all(np.isfinite(limits)) or limits[0] > limits[1]:
            raise ValueError(f"joint must have finite ordered hard limits: {name}")
        return _Joint(name, identifier, qposadr, dofadr, float(limits[0]), float(limits[1]))

    def _actuator(self, joint: _Joint, config: Mapping[str, object]) -> _Actuator:
        if not isinstance(config, Mapping):
            raise TypeError(f"actuator config for {joint.name} must be a mapping")
        required = {"actuator", "kp", "kd", "effort_limit"}
        if set(config) != required:
            raise ValueError(f"actuator config for {joint.name} must have exactly {sorted(required)}")
        actuator_id = self._name_id("mjOBJ_ACTUATOR", str(config["actuator"]))
        if (actuator_id < 0 or int(self.model.actuator_trntype[actuator_id]) != int(self._mj.mjtTrn.mjTRN_JOINT)
                or int(self.model.actuator_trnid[actuator_id, 0]) != joint.joint_id):
            raise ValueError(f"actuator must transmit directly from named joint: {joint.name}")
        if int(self.model.actuator_dyntype[actuator_id]) != int(self._mj.mjtDyn.mjDYN_NONE):
            raise ValueError(f"actuator dynamics must be disabled for explicit PD: {joint.name}")
        if int(self.model.actuator_gaintype[actuator_id]) != int(self._mj.mjtGain.mjGAIN_FIXED):
            raise ValueError(f"actuator gain type must be fixed for explicit PD: {joint.name}")
        if int(self.model.actuator_biastype[actuator_id]) != int(self._mj.mjtBias.mjBIAS_NONE):
            raise ValueError(f"actuator bias type must be none for explicit PD: {joint.name}")
        gear_vector = np.asarray(self.model.actuator_gear[actuator_id], dtype=float)
        if gear_vector.shape != (6,) or not np.all(np.isfinite(gear_vector)) or np.any(gear_vector[1:] != 0):
            raise ValueError(f"actuator gear must contain only one finite scalar: {joint.name}")
        gear = float(gear_vector[0])
        values = (float(config["kp"]), float(config["kd"]), float(config["effort_limit"]), gear)
        if not all(np.isfinite(value) for value in values) or values[0] < 0 or values[1] < 0 or values[2] <= 0 or gear == 0:
            raise ValueError(f"invalid PD/effort/gear values for {joint.name}")
        gain, bias = float(self.model.actuator_gainprm[actuator_id, 0]), float(self.model.actuator_biasprm[actuator_id, 0])
        if not np.isclose(gain, 1.0) or not np.isclose(bias, 0.0):
            raise ValueError(f"actuator {config['actuator']} has gain/bias that would double-apply PD")
        limit = values[2] / abs(gear)
        if bool(self.model.jnt_actfrclimited[joint.joint_id]):
            joint_force_range = np.asarray(self.model.jnt_actfrcrange[joint.joint_id], dtype=float)
            if (joint_force_range.shape != (2,) or not np.all(np.isfinite(joint_force_range))
                    or joint_force_range[0] > -values[2] or joint_force_range[1] < values[2]):
                raise ValueError(f"joint force range cannot realize configured physical effort: {joint.name}")
        for limited_name, range_name in (("actuator_forcelimited", "actuator_forcerange"),
                                         ("actuator_ctrllimited", "actuator_ctrlrange")):
            if bool(getattr(self.model, limited_name)[actuator_id]):
                control_range = np.asarray(getattr(self.model, range_name)[actuator_id], dtype=float)
                if (control_range.shape != (2,) or not np.all(np.isfinite(control_range))
                        or control_range[0] > -limit or control_range[1] < limit):
                    raise ValueError(f"{limited_name} would add an incompatible limit: {joint.name}")
        return _Actuator(joint, actuator_id, *values[:3], gear)

    def _body_id(self, name: str) -> int:
        identifier = self._name_id("mjOBJ_BODY", self._body_name_map[name])
        if identifier < 0:
            raise ValueError(f"unknown body: {name}")
        return identifier

    def _name_id(self, enum_name: str, name: str) -> int:
        return int(self._mj.mj_name2id(self.model, getattr(self._mj.mjtObj, enum_name), name))

    def _cancelled(self) -> bool:
        predicate = getattr(self._cancel, "is_set", None)
        return False if self._cancel is None else (bool(predicate()) if callable(predicate) else bool(self._cancel))

    def _sync_viewer(self) -> None:
        running = getattr(self._viewer, "is_running", None)
        if callable(running) and not running():
            raise RuntimeError("MuJoCo viewer was closed")
        sync = getattr(self._viewer, "sync", None)
        if callable(sync):
            sync()

    def _warning_snapshot(self) -> tuple[int, int, int, int] | None:
        warning = getattr(self.data, "warning", None)
        warning_enum = getattr(self._mj, "mjtWarning", None)
        if warning is None or warning_enum is None:
            return None
        names = ("mjWARN_BADQPOS", "mjWARN_BADQVEL", "mjWARN_BADQACC", "mjWARN_BADCTRL")
        try:
            return tuple(int(warning[getattr(warning_enum, name)].number) for name in names)
        except (AttributeError, IndexError, TypeError):
            return None

    def _assert_no_numerical_warning(self, context: str) -> None:
        current = self._warning_snapshot()
        if current is None:
            return
        if self._warning_counts is not None and any(now != old for old, now in zip(self._warning_counts, current)):
            raise RuntimeError(f"MuJoCo numerical warning changed during {context}: {self._warning_counts} -> {current}")
        self._warning_counts = current

    def _assert_finite_state(self, context: str) -> None:
        values = (np.asarray(self.data.qpos), np.asarray(self.data.qvel), np.asarray([self.data.time]))
        if not all(np.all(np.isfinite(value)) for value in values):
            raise RuntimeError(f"MuJoCo produced nonfinite state during {context}")

    def _require_open(self) -> None:
        if self._closed:
            raise RuntimeError("MuJoCoAdapter is closed")


def _native_names(names, mapping, kind):
    if mapping is None:
        return {name: name for name in names}
    if not isinstance(mapping, Mapping) or set(mapping) != set(names):
        raise ValueError(f"native {kind} map must match the exact configured names")
    if (any(not isinstance(value, str) or not value.strip() for value in mapping.values())
            or len(set(mapping.values())) != len(mapping)):
        raise ValueError(f"native {kind} names must be nonempty and unique")
    return dict(mapping)


def _load_mujoco():
    try:
        import mujoco
    except ImportError as exc:
        raise RuntimeError("MuJoCo backend selected but mujoco is not installed") from exc
    return mujoco


def _unit_wxyz(value) -> np.ndarray:
    quat = np.asarray(value, dtype=float)
    norm = float(np.linalg.norm(quat))
    if quat.shape != (4,) or not np.all(np.isfinite(quat)) or not np.isfinite(norm) or norm <= np.finfo(float).eps:
        raise RuntimeError("MuJoCo quaternion must be finite nonzero wxyz")
    return quat / norm


def _rotate_world_to_body(quaternion_wxyz: np.ndarray, vector_w: np.ndarray) -> np.ndarray:
    w, x, y, z = _unit_wxyz(quaternion_wxyz)
    rotation = np.array([[1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
                         [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
                         [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)]])
    return rotation.T @ np.asarray(vector_w, dtype=float)
