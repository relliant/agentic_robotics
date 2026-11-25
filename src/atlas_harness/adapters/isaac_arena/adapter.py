"""Unique Isaac physics owner and outward RGB-D observation boundary."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Mapping, Sequence

import numpy as np


@dataclass(frozen=True)
class RgbdSnapshot:
    frame_id: int
    sim_time_s: float
    rgb: np.ndarray
    distance_to_image_plane: np.ndarray
    intrinsic_matrix: np.ndarray
    camera_position_w: np.ndarray
    # Optical/ROS camera frame: +Z forward, +X right, +Y down, wxyz.
    camera_quaternion_ros_wxyz: np.ndarray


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
    # World velocities at link origins, not at their centers of mass.
    body_velocity_w: Mapping[str, tuple[np.ndarray, np.ndarray]] | None = None


class IsaacArenaAdapter:
    """Own all stepping; callers must never also invoke ``env.step``."""

    PHYSICS_DT = 0.001
    SUBSTEPS = 20

    def __init__(
        self,
        simulation,
        scene,
        *,
        robot_key: str = "robot",
        camera_key: str = "front_camera",
        body_joint_names: Sequence[str] = (),
        episode_randomizer=None,
        task_evaluator=None,
        after_control_tick=None,
        physics_dt_s: float = PHYSICS_DT,
        substeps_per_control_tick: int = SUBSTEPS,
        is_running=None,
        cancel=None,
    ):
        self.sim = simulation
        self.scene = scene
        self._episode_randomizer = episode_randomizer
        self._task_evaluator = task_evaluator
        if after_control_tick is not None and not callable(after_control_tick):
            raise TypeError("after_control_tick must be callable when provided")
        self._after_control_tick = after_control_tick
        self._physics_dt_s = float(physics_dt_s)
        self._substeps_per_control_tick = int(substeps_per_control_tick)
        if self._physics_dt_s != self.PHYSICS_DT or self._substeps_per_control_tick != self.SUBSTEPS:
            raise ValueError("IsaacArenaAdapter requires the unique 1 ms × 20 physics stepper")
        self._is_running = is_running
        self._cancel = cancel
        self.robot = scene[robot_key]
        self.camera = scene[camera_key]
        body_names = tuple(body_joint_names)
        if body_names and (len(body_names) != 29 or len(set(body_names)) != 29):
            raise ValueError("body_joint_names must identify the 29 unique ScaleBFM joints")
        if not set(body_names).issubset(self.robot.joint_names):
            raise ValueError("body_joint_names contain joints absent from the articulation")
        self._body_joint_names = frozenset(body_names)
        self._frame_id = 0
        self._sim_time = 0.0
        self._episode_seed: int | None = None
        dt = float(self.sim.get_physics_dt())
        if abs(dt - self._physics_dt_s) > 1.0e-9:
            raise ValueError(f"physics dt must be {self._physics_dt_s}, got {dt}")

    def control_tick(self, targets_by_name: Mapping[str, float]) -> RobotObservation:
        if self._cancelled() or (self._is_running is not None and not self._is_running()):
            raise RuntimeError("Isaac simulation was cancelled or stopped")
        joint_names = tuple(self.robot.joint_names)
        missing = [name for name in joint_names if name not in targets_by_name]
        if missing:
            raise KeyError(f"joint targets missing names: {missing}")
        target = np.asarray([targets_by_name[name] for name in joint_names], dtype=np.float32)
        if not np.all(np.isfinite(target)):
            raise ValueError("joint targets contain NaN or infinity")
        hard_limits = self.robot.data.joint_pos_limits[0].detach().cpu().numpy()
        outside_hard_limits = (target < hard_limits[:, 0]) | (target > hard_limits[:, 1])
        # ScaleBFM outputs PD equilibrium targets, not measured joint positions.
        # Forward body targets unchanged, as upstream does; PhysX joint constraints
        # and actuator effort/velocity limits still bound the physical response.
        # Independent hand commands are checked against articulation hard limits,
        # not the separately tightened soft range.
        bad = [joint_names[i] for i in np.flatnonzero(outside_hard_limits)
               if joint_names[i] not in self._body_joint_names]
        if bad:
            raise ValueError(f"joint targets outside articulation hard limits: {bad}")
        import torch

        tensor = torch.as_tensor(target, device=self.robot.device).unsqueeze(0)
        # Hold the same target across twenty 1 ms steps per 50 Hz control tick.
        for _ in range(self._substeps_per_control_tick):
            self.robot.set_joint_position_target(tensor)
            self.scene.write_data_to_sim()
            self.sim.step(render=False)
            self.scene.update(self._physics_dt_s)
            self._sim_time += self._physics_dt_s
        if self._after_control_tick is not None:
            self._after_control_tick(self.scene)
        self.sim.render()
        # Camera buffers and their pose are lazily refreshed together after rendering.
        self.camera.update(0.0, force_recompute=True)
        self._frame_id += 1
        return self._observe()

    @property
    def episode_seed(self) -> int | None:
        """Exact seed used by the most recent episode randomization."""
        return self._episode_seed

    def reference_joint_position_limits(self, names: Sequence[str]) -> np.ndarray:
        """Named physical pose bounds for generated references, not actor PD targets."""
        if len(names) != len(set(names)) or not set(names).issubset(self._body_joint_names):
            raise ValueError("reference limits require unique configured body joint names")
        indices = [self.robot.joint_names.index(name) for name in names]
        return self.robot.data.joint_pos_limits[0, indices].detach().cpu().numpy().copy()

    def evaluate_task_geometry(self) -> dict[str, object]:
        """Return a plugin-private GT verdict, never object state or learner input."""
        if self._task_evaluator is None:
            return {
                "status": "error",
                "geometry_success": None,
                "error": "no task evaluator was injected",
            }
        return self._task_evaluator(self.scene)

    def reset_episode(self) -> RobotObservation:
        """Reset only at an episode boundary; attempts never call this."""
        # InteractiveScene.reset() only resets internal buffers. Explicitly restore the
        # physical articulation and rigid-object states before applying randomization.
        self.scene.reset()
        for asset in self.scene.articulations.values():
            root = asset.data.default_root_state.clone()
            root[:, :3] += self.scene.env_origins
            asset.write_root_pose_to_sim(root[:, :7])
            asset.write_root_velocity_to_sim(root[:, 7:13])
            asset.write_joint_state_to_sim(
                asset.data.default_joint_pos.clone(), asset.data.default_joint_vel.clone()
            )
        for asset in self.scene.rigid_objects.values():
            root = asset.data.default_root_state.clone()
            root[:, :3] += self.scene.env_origins
            asset.write_root_state_to_sim(root)
        if self._episode_randomizer is not None:
            derived_seed = self._episode_randomizer()
            if (isinstance(derived_seed, bool) or not isinstance(derived_seed, int)
                    or not 0 <= derived_seed <= 0xFFFFFFFFFFFFFFFF):
                raise RuntimeError("episode randomizer must report its uint64 seed")
            self._episode_seed = derived_seed
        else:
            self._episode_seed = None
        self.scene.write_data_to_sim()
        self.sim.forward()
        self.scene.update(0.0)
        self._frame_id = 0
        self._sim_time = 0.0
        self.sim.render()
        self.camera.update(0.0, force_recompute=True)
        return self._observe()

    def _cancelled(self) -> bool:
        if self._cancel is None:
            return False
        predicate = getattr(self._cancel, "is_set", None)
        return bool(predicate()) if callable(predicate) else bool(self._cancel)

    def _observe(self) -> RobotObservation:
        robot_data = self.robot.data
        camera_data = self.camera.data
        output = camera_data.output
        if "rgb" not in output or "distance_to_image_plane" not in output:
            raise RuntimeError("head camera must provide real rgb and distance_to_image_plane")

        def cpu(value):
            return value[0].detach().cpu().numpy().copy()

        rgb = cpu(output["rgb"])[..., :3]
        depth = cpu(output["distance_to_image_plane"])
        if rgb.ndim != 3 or depth.ndim not in (2, 3):
            raise RuntimeError(f"invalid RGB-D shapes: rgb={rgb.shape}, depth={depth.shape}")
        if depth.ndim == 3 and depth.shape[-1] == 1:
            depth = depth[..., 0]
        snapshot = RgbdSnapshot(
            frame_id=self._frame_id,
            sim_time_s=self._sim_time,
            rgb=rgb,
            distance_to_image_plane=depth,
            intrinsic_matrix=cpu(camera_data.intrinsic_matrices),
            camera_position_w=cpu(camera_data.pos_w),
            camera_quaternion_ros_wxyz=cpu(camera_data.quat_w_ros),
        )
        body_pose = {
            name: (cpu(robot_data.body_pos_w[:, idx]), cpu(robot_data.body_quat_w[:, idx]))
            for idx, name in enumerate(self.robot.body_names)
        }
        root_pos = cpu(robot_data.root_pos_w)
        # Match native precision so float32 0.30 is included at the boundary.
        fall_height = np.asarray(0.30, dtype=root_pos.dtype)
        body_linear = cpu(robot_data.body_link_lin_vel_w)
        body_angular = cpu(robot_data.body_link_ang_vel_w)
        return RobotObservation(
            sim_time_s=self._sim_time,
            joint_names=tuple(self.robot.joint_names),
            joint_position=cpu(robot_data.joint_pos),
            joint_velocity=cpu(robot_data.joint_vel),
            root_position_w=root_pos,
            root_quaternion_wxyz=cpu(robot_data.root_quat_w),
            root_angular_velocity_body=cpu(robot_data.root_ang_vel_b),
            root_linear_velocity_w=cpu(robot_data.root_link_lin_vel_w),
            body_velocity_w={
                name: (body_linear[idx], body_angular[idx])
                for idx, name in enumerate(self.robot.body_names)
            },
            body_pose_w=body_pose,
            rgbd=snapshot,
            fell=bool(root_pos[2] <= fall_height),
        )
