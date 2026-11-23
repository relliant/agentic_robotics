from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import numpy as np

BODY29_JOINT_NAMES = (
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint", "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint", "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint", "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint", "right_shoulder_pitch_joint", "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint", "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint",
)
NAMED14_LINKS = (
    "pelvis", "torso_link", "left_shoulder_roll_link", "left_elbow_link", "left_wrist_yaw_link",
    "right_shoulder_roll_link", "right_elbow_link", "right_wrist_yaw_link", "left_hip_roll_link",
    "left_knee_link", "left_ankle_roll_link", "right_hip_roll_link", "right_knee_link", "right_ankle_roll_link",
)

@dataclass(frozen=True)
class ForwardKinematics:
    body_names: tuple[str, ...]
    body_pos: np.ndarray
    body_quat: np.ndarray


@dataclass(frozen=True)
class InverseKinematicsResult:
    joint_position: np.ndarray
    success: bool
    position_error: float
    rotation_error: float


def _quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    aw, ax, ay, az = np.moveaxis(a, -1, 0); bw, bx, by, bz = np.moveaxis(b, -1, 0)
    return np.stack((aw*bw-ax*bx-ay*by-az*bz, aw*bx+ax*bw+ay*bz-az*by,
                     aw*by-ax*bz+ay*bw+az*bx, aw*bz+ax*by-ay*bx+az*bw), axis=-1)

def _quat_rotate(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    xyz = q[..., 1:]; t = 2.0 * np.cross(xyz, v)
    return v + q[..., :1] * t + np.cross(xyz, t)


class CuRoboKinematicsClient:
    """In-process wrapper around current cuRobo Kinematics with a strict q29 boundary."""
    def __init__(self, config_path: str | Path, device: str = "cuda"):
        self.config_path, self.device = Path(config_path), device
        self._robot = None
        self._device_cfg = None

    def _load(self):
        if self._robot is None:
            import torch
            from curobo.kinematics import Kinematics, KinematicsCfg
            from curobo.types import DeviceCfg
            device = torch.device(self.device)
            if device.type != "cuda" or not torch.cuda.is_available():
                raise RuntimeError("cuRobo G1 kinematics requires a CUDA GPU")
            if device.index is None:
                device = torch.device("cuda", torch.cuda.current_device())
            self._device_cfg = DeviceCfg(device=device)
            self._robot = Kinematics(KinematicsCfg.from_robot_yaml_file(
                str(self.config_path), device_cfg=self._device_cfg,
            ))
        return self._robot

    def forward_kinematics(self, root_position, root_quaternion_wxyz, joint_position,
                           link_names: Sequence[str] = NAMED14_LINKS) -> ForwardKinematics:
        import torch
        from curobo.types import JointState
        root = np.asarray(root_position, np.float32); quat = np.asarray(root_quaternion_wxyz, np.float32)
        q29 = np.asarray(joint_position, np.float32)
        if root.ndim == 1: root = root[None]
        if quat.ndim == 1: quat = quat[None]
        if q29.ndim == 1: q29 = q29[None]
        if root.shape != (len(q29), 3) or quat.shape != (len(q29), 4) or q29.shape[1:] != (29,):
            raise ValueError("expected aligned root [T,3], root quaternion [T,4], and q29 [T,29]")
        norm = np.linalg.norm(quat, axis=-1, keepdims=True)
        if np.any(norm < 1e-8): raise ValueError("root quaternion has zero norm")
        quat = quat / norm
        robot = self._load()
        unknown = set(link_names).difference(robot.tool_frames)
        if unknown: raise ValueError(f"links are not configured tool frames: {sorted(unknown)}")
        # Config locks synthetic base; nevertheless construct by names to make zeroing explicit.
        q = np.zeros((len(q29), len(robot.joint_names)), np.float32)
        index = {name: i for i, name in enumerate(robot.joint_names)}
        missing = set(BODY29_JOINT_NAMES).difference(index)
        if missing: raise RuntimeError(f"cuRobo model misses body29 joints: {sorted(missing)}")
        for source, name in enumerate(BODY29_JOINT_NAMES): q[:, index[name]] = q29[:, source]
        tensor = torch.as_tensor(q, device=self.device)
        state = robot.compute_kinematics(JointState.from_position(tensor, joint_names=robot.joint_names))
        local_p=[]; local_q=[]
        for name in link_names:
            pose=state.tool_poses.get_link_pose(name)
            local_p.append(pose.position.detach().cpu().numpy()); local_q.append(pose.quaternion.detach().cpu().numpy())
        lp=np.stack(local_p, axis=1); lq=np.stack(local_q, axis=1)
        world_p = root[:, None, :] + _quat_rotate(quat[:, None, :], lp)
        world_q = _quat_mul(quat[:, None, :], lq)
        return ForwardKinematics(tuple(link_names), world_p.astype(np.float32), world_q.astype(np.float32))

    def solve_ik(self, joint_seed, target_link: str, target_position_pelvis,
                 target_quaternion_wxyz_pelvis, num_seeds: int = 32) -> InverseKinematicsResult:
        """Solve fixed-pelvis IK; targets are explicitly expressed in pelvis coordinates."""
        import torch
        from curobo.inverse_kinematics import InverseKinematics, InverseKinematicsCfg
        from curobo.kinematics import KinematicsCfg
        from curobo.types import GoalToolPose, JointState, Pose
        from curobo._src.types.robot import RobotCfg
        seed = np.asarray(joint_seed, np.float32).reshape(29)
        pos = np.asarray(target_position_pelvis, np.float32).reshape(1, 3)
        quat = np.asarray(target_quaternion_wxyz_pelvis, np.float32).reshape(1, 4)
        quat /= np.linalg.norm(quat, axis=-1, keepdims=True)
        robot = self._load()
        if target_link not in robot.tool_frames:
            raise ValueError(f"target link is not a configured tool frame: {target_link}")
        # Keep YAML joint locks/cspace, but only request the specified tool frame.
        # Loading the FK's full 14-link set would require 14 IK goals, not one.
        kinematics = KinematicsCfg.from_robot_yaml_file(
            str(self.config_path), tool_frames=[target_link], device_cfg=self._device_cfg,
            load_collision_spheres=False,
        )
        solver = InverseKinematics(InverseKinematicsCfg.create(
            robot=RobotCfg(kinematics=kinematics, device_cfg=self._device_cfg),
            device_cfg=self._device_cfg, num_seeds=num_seeds, self_collision_check=False,
            load_collision_spheres=False,
        ))
        q = np.zeros((1, len(solver.joint_names)), np.float32)
        index = {name: i for i, name in enumerate(solver.joint_names)}
        for source, name in enumerate(BODY29_JOINT_NAMES):
            if name in index: q[:, index[name]] = seed[source]
        current = JointState.from_position(torch.as_tensor(q, device=self.device), joint_names=solver.joint_names)
        goal = Pose(position=torch.as_tensor(pos, device=self.device),
                    quaternion=torch.as_tensor(quat, device=self.device))
        result = solver.solve_pose(GoalToolPose.from_poses({target_link: goal}, num_goalset=1),
                                   current_state=current)
        solution = result.js_solution.position.detach().cpu().numpy().reshape(-1, len(result.js_solution.joint_names))[0]
        solved = np.empty(29, np.float32)
        result_index = {name: i for i, name in enumerate(result.js_solution.joint_names)}
        for destination, name in enumerate(BODY29_JOINT_NAMES): solved[destination] = solution[result_index[name]]
        return InverseKinematicsResult(
            solved, bool(result.success.detach().cpu().reshape(-1)[0]),
            float(result.position_error.detach().cpu().reshape(-1)[0]),
            float(result.rotation_error.detach().cpu().reshape(-1)[0]),
        )
