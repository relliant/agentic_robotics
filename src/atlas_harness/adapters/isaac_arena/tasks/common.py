"""Small common construction helpers for the six non-box Arena task plugins.

This module deliberately has no Isaac imports at import time.  Factories are called
only after AppLauncher is live; evaluators remain private to their task plugins.
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Mapping

from ..shared_robot import validate_robot_config


def required_scene_assets(task: Mapping[str, Any], names: tuple[str, ...] | list[str]) -> dict[str, Path]:
    """Resolve exactly the named task assets under its configured Arena release."""
    root = Path(str(task["arena_asset_root"])).resolve()
    configured = dict(task["required_assets"])
    expected = set(names)
    if set(configured) != expected:
        raise ValueError(f"required_assets must name exactly {sorted(expected)}")
    assets = {
        name: (Path(str(value)).resolve() if Path(str(value)).is_absolute() else (root / str(value)).resolve())
        for name, value in configured.items()
    }
    missing = [f"{name}: {path}" for name, path in assets.items() if not path.is_file()]
    if missing:
        raise FileNotFoundError("required official HumanoidArena assets are missing:\n" + "\n".join(missing))
    return assets


def make_sim_cfg(task: Mapping[str, Any]):
    """Construct the Box-equivalent 1 ms simulation configuration lazily."""
    import isaaclab.sim as sim_utils

    physics = task["physics"]
    if float(physics["dt_s"]) != 0.001 or int(physics["substeps_per_control_tick"]) != 20:
        raise ValueError("new Arena tasks preserve effective 1 ms × 20 physics stepping")
    if float(physics["control_dt_s"]) != 0.02:
        raise ValueError("new Arena task control_dt_s must remain 0.02 seconds")
    return sim_utils.SimulationCfg(
        dt=0.001,
        render_interval=20,
        physics_material=sim_utils.RigidBodyMaterialCfg(
            static_friction=float(physics["static_friction"]),
            dynamic_friction=float(physics["dynamic_friction"]),
            friction_combine_mode=str(physics["friction_combine_mode"]),
            restitution_combine_mode=str(physics["restitution_combine_mode"]),
        ),
        physx=sim_utils.PhysxCfg(
            bounce_threshold_velocity=float(physics["bounce_threshold_velocity"]),
            friction_correlation_distance=float(physics["friction_correlation_distance"]),
            gpu_found_lost_aggregate_pairs_capacity=1024 * 1024 * 4,
            gpu_total_aggregate_pairs_capacity=16 * 1024,
        ),
    )


def _robot_cfg(task: Mapping[str, Any], robot: Mapping[str, Any]):
    import isaaclab.sim as sim_utils
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.assets import ArticulationCfg
    from isaaclab.sim.spawners.from_files.from_files_cfg import UsdFileCfg

    validate_robot_config(robot)
    if robot.get("asset_source") != "scaletrack_revo2":
        raise ValueError("new Arena task plugins require the repaired scaletrack_revo2 physical-links asset")
    robot_usd = Path(str(robot["usd_path"])).resolve()
    if not robot_usd.is_file():
        raise FileNotFoundError(f"G1+Revo2 USD is missing: {robot_usd}")
    body, hand = robot["body"], robot["hand"]
    default_joint_pos = dict(body["default_joint_pos"])
    open_pose = hand["sim_only_poses"]["open"]
    for side in ("left", "right"):
        independent: dict[str, float] = {}
        side_cfg = hand["hands"][side]
        for channel, name in side_cfg["independent_joint_by_channel"].items():
            lo, hi = side_cfg["joint_limits_rad"][name]
            independent[name] = float(lo) + float(open_pose[channel]) * (float(hi) - float(lo))
            default_joint_pos[name] = independent[name]
        for child_suffix, relation in hand["mimic"].items():
            default_joint_pos[f"{side}_{child_suffix}"] = independent[f"{side}_{relation['parent']}"] * float(relation["multiplier"]) + float(relation["offset"])
    initial = task["robot"]
    raw_quaternion = initial.get("initial_quaternion_wxyz", (1.0, 0.0, 0.0, 0.0))
    if (not isinstance(raw_quaternion, (list, tuple)) or len(raw_quaternion) != 4
            or any(isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)
                   for value in raw_quaternion)):
        raise ValueError("robot initial_quaternion_wxyz must be four finite numeric non-bool values")
    quaternion = tuple(float(value) for value in raw_quaternion)
    norm = math.sqrt(sum(value * value for value in quaternion))
    if not math.isclose(norm, 1.0, rel_tol=0.0, abs_tol=1e-5):
        raise ValueError("robot initial_quaternion_wxyz must be a unit quaternion")
    quaternion = tuple(value / norm for value in quaternion)
    return ArticulationCfg(
        prim_path="/World/envs/env_.*/Robot",
        spawn=UsdFileCfg(
            usd_path=str(robot_usd), activate_contact_sensors=True,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=False, retain_accelerations=False, linear_damping=0.0, angular_damping=0.0, max_linear_velocity=1000.0, max_angular_velocity=1000.0, max_depenetration_velocity=1.0),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(enabled_self_collisions=False, solver_position_iteration_count=8, solver_velocity_iteration_count=4),
        ),
        init_state=ArticulationCfg.InitialStateCfg(pos=tuple(initial["initial_position_m"]), rot=quaternion, joint_pos=default_joint_pos),
        actuators={
            "body": ImplicitActuatorCfg(joint_names_expr=list(body["joint_names"]), stiffness=body["stiffness"], damping=body["damping"], armature=body["armature"], effort_limit_sim=body["effort_limit"], velocity_limit_sim=body["velocity_limit"]),
            "hands": ImplicitActuatorCfg(joint_names_expr=[".*_(thumb|index|middle|ring|pinky)_(metacarpal|proximal)_joint"], stiffness=float(hand["actuator"]["stiffness"]), damping=float(hand["actuator"]["damping"])),
        },
    )


def make_scene_cfg(task: Mapping[str, Any], robot: Mapping[str, Any], objects: Mapping[str, Any]):
    """Make the shared robot/contact/camera scene plus task-provided object configs.

    ``objects`` values are already-created Isaac scene config objects.  Keeping
    object declarations in task plugins avoids a second scene framework.
    """
    import isaaclab.sim as sim_utils
    from isaaclab.assets import AssetBaseCfg
    from isaaclab.scene import InteractiveSceneCfg
    from isaaclab.sensors import CameraCfg, ContactSensorCfg
    from isaaclab.utils import configclass

    camera = task["camera"]
    offset = camera["offset"]
    robot_cfg = _robot_cfg(task, robot)
    contact_cfg = ContactSensorCfg(prim_path="/World/envs/env_.*/Robot/pelvis/.*", history_length=10, track_air_time=True)
    camera_cfg = CameraCfg(
        prim_path=f"/World/envs/env_.*/Robot/{str(camera['link']).strip('/')}/{str(camera['prim_name']).strip('/')}",
        update_period=float(camera["update_period_s"]), height=int(camera["height"]), width=int(camera["width"]), data_types=list(camera["data_types"]),
        spawn=sim_utils.PinholeCameraCfg(focal_length=float(camera["focal_length"]), focus_distance=float(camera.get("focus_distance", 400.0)), horizontal_aperture=float(camera["horizontal_aperture"]), clipping_range=tuple(float(v) for v in camera.get("clipping_range_m", (0.1, 1.0e5)))),
        offset=CameraCfg.OffsetCfg(pos=tuple(float(v) for v in offset["xyz_m"]), rot=tuple(float(v) for v in offset["quat_wxyz"]), convention=str(camera["convention"])),
    )
    light_cfg = AssetBaseCfg(prim_path="/World/light", spawn=sim_utils.DistantLightCfg(color=(0.75, 0.75, 0.75), intensity=5000.0, angle=15.0))
    annotations = {"robot": type(robot_cfg), "contact_forces": type(contact_cfg), "front_camera": type(camera_cfg), "light": type(light_cfg)}
    namespace = {"__annotations__": annotations, "robot": robot_cfg, "contact_forces": contact_cfg, "front_camera": camera_cfg, "light": light_cfg}
    for name, value in objects.items():
        if not isinstance(name, str) or not name.isidentifier():
            raise ValueError(f"scene object name must be a valid attribute: {name!r}")
        annotations[name] = type(value)
        namespace[name] = value
    AtlasTaskSceneCfg = configclass(type("AtlasTaskSceneCfg", (InteractiveSceneCfg,), namespace))
    return AtlasTaskSceneCfg(num_envs=1, env_spacing=2.5, replicate_physics=True)


def reset_rigid_object(scene: Any, name: str, position: tuple[float, float, float], quaternion_wxyz: tuple[float, float, float, float]) -> None:
    """Reset an object only at episode reset; retries never call this helper."""
    import torch
    obj = scene[name]
    state = obj.data.default_root_state.clone()
    state[0, :3] = torch.tensor(position, device=state.device, dtype=state.dtype)
    state[0, 3:7] = torch.tensor(quaternion_wxyz, device=state.device, dtype=state.dtype)
    state[0, 7:13] = 0.0
    obj.write_root_state_to_sim(state)
