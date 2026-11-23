"""Project-owned Isaac Lab configuration for Arena's box transport task.

Call ``make_task_cfg`` only after Isaac Sim has been launched.  This module does not
import HumanoidArena task packages, TWIST2, SONIC, or DDS providers.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Mapping

SOURCE_TASK_ID = "Isaac-Move-PickPlace-Box-G129-Dex3-Wholedoby"
TASK_ID = "Atlas-Move-PickPlace-Box-G129-Revo2-v0"


def required_scene_assets(arena_asset_root: str | Path) -> dict[str, Path]:
    root = Path(arena_asset_root).resolve()
    base = root / "objects/small_warehouse/small_warehouse_box"
    assets = {
        "warehouse": base / "small_warehouse_box.usd",
        "box": base / "intreaction_obj/CubeBox_A03_21cm_PR_NVD_01/CubeBox_A03_21cm_PR_NVD_01_physics_rigid.usd",
        "shelf": base / "intreaction_obj/HeavyDutySteelShelving_A06_PR_NVD_01_physics.usd",
    }
    missing = [f"{name}: {path}" for name, path in assets.items() if not path.is_file()]
    if missing:
        raise FileNotFoundError("required original HumanoidArena assets are missing:\n" + "\n".join(missing))
    return assets


def validate_robot_config(robot: Mapping[str, Any]) -> None:
    """Validate tracker/hand config name contracts without importing Isaac."""
    body = robot["body"]
    hand = robot["hand"]
    body_names = list(body["joint_names"])
    required_body_maps = (
        "default_joint_pos",
        "stiffness",
        "damping",
        "armature",
        "action_scale",
        "effort_limit",
        "velocity_limit",
    )
    expected = set(body_names)
    if len(body_names) != 29 or len(expected) != 29:
        raise ValueError("g1_body.yaml must define 29 unique canonical body joint names")
    for field in required_body_maps:
        actual = set(body[field])
        if actual != expected:
            raise ValueError(
                f"g1 body {field} names differ from joint_names: "
                f"missing={sorted(expected - actual)}, extra={sorted(actual - expected)}"
            )
    for side in ("left", "right"):
        independent = hand["hands"][side]["independent_joint_by_channel"]
        limits = hand["hands"][side]["joint_limits_rad"]
        if len(independent) != 6 or set(independent.values()) != set(limits):
            raise ValueError(f"{side} Revo2 config must map six channels to six limited joints")


def make_task_cfg(task: Mapping[str, Any], robot: Mapping[str, Any]):
    """Create an InteractiveSceneCfg preserving original assets and physics semantics."""
    validate_robot_config(robot)
    assets = required_scene_assets(task["arena_asset_root"])
    robot_usd = Path(robot["usd_path"]).resolve()
    if not robot_usd.is_file():
        raise FileNotFoundError(f"G1+Revo2 USD is missing: {robot_usd}")

    import isaaclab.sim as sim_utils
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.assets import ArticulationCfg, AssetBaseCfg, RigidObjectCfg
    from isaaclab.scene import InteractiveSceneCfg
    from isaaclab.sensors import CameraCfg, ContactSensorCfg
    from isaaclab.sim.spawners.from_files.from_files_cfg import UsdFileCfg
    from isaaclab.utils import configclass

    body = robot["body"]
    hand = robot["hand"]
    asset_source = str(robot.get("asset_source", "urdf"))
    if asset_source not in {"urdf", "scaletrack_revo2"}:
        raise ValueError(f"unsupported robot asset_source: {asset_source!r}")
    official_body_asset = asset_source == "scaletrack_revo2"
    camera = task.get("camera", {})
    if not isinstance(camera, Mapping):
        raise TypeError("task camera configuration must be a mapping")
    camera_link = str(camera.get("link", "d435_link")).strip("/")
    camera_prim_name = str(camera.get("prim_name", "front_cam")).strip("/")
    if not camera_link or not camera_prim_name:
        raise ValueError("camera link and prim_name must be nonempty relative prim paths")
    camera_offset = camera.get("offset", {})
    if not isinstance(camera_offset, Mapping):
        raise TypeError("camera offset configuration must be a mapping")
    camera_xyz = tuple(
        float(v)
        for v in camera_offset.get("xyz_m", camera.get("offset_xyz_m", (0.0, 0.0, 0.0)))
    )
    camera_quat = tuple(
        float(v)
        for v in camera_offset.get(
            "quat_wxyz",
            camera.get("offset_quat_wxyz", (0.5, -0.5, 0.5, -0.5)),
        )
    )
    if len(camera_xyz) != 3 or len(camera_quat) != 4:
        raise ValueError("camera offset_xyz_m/offset_quat_wxyz must have 3/4 values")
    body_names = list(body["joint_names"])
    default_joint_pos = dict(body["default_joint_pos"])
    open_pose = hand["sim_only_poses"]["open"]
    for side in ("left", "right"):
        side_cfg = hand["hands"][side]
        independent: dict[str, float] = {}
        for channel, name in side_cfg["independent_joint_by_channel"].items():
            lo, hi = side_cfg["joint_limits_rad"][name]
            value = float(lo) + float(open_pose[channel]) * (float(hi) - float(lo))
            independent[name] = value
            default_joint_pos[name] = value
        for child_suffix, relation in hand["mimic"].items():
            parent = f"{side}_{relation['parent']}"
            child = f"{side}_{child_suffix}"
            default_joint_pos[child] = (
                independent[parent] * float(relation["multiplier"]) + float(relation["offset"])
            )

    @configclass
    class AtlasBoxSceneCfg(InteractiveSceneCfg):
        room_walls = AssetBaseCfg(
            prim_path="/World/envs/env_.*/Room",
            init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.0, 0.0)),
            spawn=UsdFileCfg(usd_path=str(assets["warehouse"]), scale=(100.0, 100.0, 100.0)),
        )
        box = RigidObjectCfg(
            prim_path="/World/envs/env_.*/Box",
            init_state=RigidObjectCfg.InitialStateCfg(pos=(-3.0, -3.05, 0.82)),
            spawn=UsdFileCfg(
                usd_path=str(assets["box"]), scale=(0.01, 0.01, 0.01),
                rigid_props=sim_utils.RigidBodyPropertiesCfg(
                    rigid_body_enabled=True, kinematic_enabled=False, disable_gravity=False,
                    retain_accelerations=False,
                ),
                mass_props=sim_utils.MassPropertiesCfg(mass=0.05),
                collision_props=sim_utils.CollisionPropertiesCfg(
                    collision_enabled=True, contact_offset=0.005, rest_offset=0.0,
                ),
            ),
        )
        shelf = AssetBaseCfg(
            prim_path="/World/envs/env_.*/Shelf",
            init_state=AssetBaseCfg.InitialStateCfg(pos=(-2.7, -0.15, 0.0)),
            spawn=UsdFileCfg(usd_path=str(assets["shelf"]), scale=(1.0, 1.0, 1.0)),
        )
        robot = ArticulationCfg(
            prim_path="/World/envs/env_.*/Robot",
            spawn=UsdFileCfg(
                usd_path=str(robot_usd),
                activate_contact_sensors=True,
                rigid_props=sim_utils.RigidBodyPropertiesCfg(
                    disable_gravity=False,
                    **(
                        {
                            "retain_accelerations": False,
                            "linear_damping": 0.0,
                            "angular_damping": 0.0,
                            "max_linear_velocity": 1000.0,
                            "max_angular_velocity": 1000.0,
                            "max_depenetration_velocity": 1.0,
                        }
                        if official_body_asset
                        else {}
                    ),
                ),
                articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                    enabled_self_collisions=official_body_asset,
                    solver_position_iteration_count=8,
                    solver_velocity_iteration_count=4,
                ),
            ),
            init_state=ArticulationCfg.InitialStateCfg(
                pos=(-1.6, -5.0, 0.8), joint_pos=default_joint_pos,
            ),
            actuators={
                "body": ImplicitActuatorCfg(
                    joint_names_expr=body_names,
                    stiffness=body["stiffness"],
                    damping=body["damping"],
                    armature=body["armature"],
                    effort_limit_sim=body["effort_limit"],
                    velocity_limit_sim=body["velocity_limit"],
                ),
                "hands": ImplicitActuatorCfg(
                    joint_names_expr=[".*_(thumb|index|middle|ring|pinky)_(metacarpal|proximal)_joint"],
                    stiffness=float(hand["actuator"]["stiffness"]),
                    damping=float(hand["actuator"]["damping"]),
                ),
            },
        )
        contact_forces = ContactSensorCfg(
            prim_path=(
                "/World/envs/env_.*/Robot/pelvis/.*"
                if official_body_asset
                else "/World/envs/env_.*/Robot/.*"
            ),
            history_length=10,
            track_air_time=True,
        )
        front_camera = CameraCfg(
            prim_path=f"/World/envs/env_.*/Robot/{camera_link}/{camera_prim_name}",
            update_period=float(camera.get("update_period_s", 0.02)),
            height=int(camera.get("height", 480)),
            width=int(camera.get("width", 640)),
            data_types=list(camera.get("data_types", ("rgb", "distance_to_image_plane"))),
            spawn=sim_utils.PinholeCameraCfg(
                focal_length=float(camera.get("focal_length", 7.6)),
                focus_distance=float(camera.get("focus_distance", 400.0)),
                horizontal_aperture=float(camera.get("horizontal_aperture", 20.0)),
                clipping_range=tuple(float(v) for v in camera.get("clipping_range_m", (0.1, 1.0e5))),
            ),
            offset=CameraCfg.OffsetCfg(
                pos=camera_xyz,
                rot=camera_quat,
                convention=str(camera_offset.get("convention", camera.get("convention", "ros"))),
            ),
        )
        light = AssetBaseCfg(
            prim_path="/World/light", spawn=sim_utils.DistantLightCfg(
                color=(0.75, 0.75, 0.75), intensity=5000.0, angle=15.0,
            ),
        )

    return AtlasBoxSceneCfg(num_envs=1, env_spacing=2.5, replicate_physics=True)


def make_sim_cfg():
    """Use Arena TWIST2's 1 ms physics with the unchanged 50 Hz control period."""
    import isaaclab.sim as sim_utils

    return sim_utils.SimulationCfg(
        dt=0.001,
        render_interval=20,
        physics_material=sim_utils.RigidBodyMaterialCfg(
            static_friction=1.0,
            dynamic_friction=1.0,
            friction_combine_mode="max",
            restitution_combine_mode="max",
        ),
        physx=sim_utils.PhysxCfg(
            bounce_threshold_velocity=0.01,
            friction_correlation_distance=0.00625,
            gpu_found_lost_aggregate_pairs_capacity=1024 * 1024 * 4,
            gpu_total_aggregate_pairs_capacity=16 * 1024,
        ),
    )


def finalize_scene_after_spawn() -> None:
    """Keep shelf collisions but remove dynamic rigid-body/mass APIs as upstream does."""
    from pxr import Usd, UsdPhysics
    import omni.usd

    stage = omni.usd.get_context().get_stage()
    shelf = stage.GetPrimAtPath("/World/envs/env_0/Shelf")
    if not shelf or not shelf.IsValid():
        raise RuntimeError("shelf prim is missing after scene spawn")
    for prim in Usd.PrimRange(shelf):
        for api in (UsdPhysics.RigidBodyAPI, UsdPhysics.MassAPI):
            if prim.HasAPI(api):
                prim.RemoveAPI(api)


def evaluate_task_geometry(scene) -> dict[str, object]:
    """Expose only the single-environment geometry verdict outside simulation."""
    try:
        mask = internal_success_mask(scene)
        values = mask.detach().cpu().reshape(-1).tolist()
        if len(values) != 1:
            raise RuntimeError("task geometry evaluation requires exactly one environment")
        return {"status": "complete", "geometry_success": bool(values[0])}
    except Exception as exc:
        return {
            "status": "error",
            "geometry_success": None,
            "error": f"{type(exc).__name__}: {exc}",
        }


def internal_success_mask(scene) -> Any:
    """Arena-compatible physical success, retained strictly inside simulation."""
    import torch
    from pxr import Usd, UsdGeom
    import omni.usd

    box = scene["box"].data.root_com_pos_w
    stage = omni.usd.get_context().get_stage()
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render], True)
    success = torch.zeros(box.shape[0], dtype=torch.bool, device=box.device)
    half = 0.105
    for env_idx in range(box.shape[0]):
        shelf = stage.GetPrimAtPath(f"/World/envs/env_{env_idx}/Shelf")
        if not shelf or not shelf.IsValid():
            raise RuntimeError("shelf prim is missing; physical success cannot be evaluated")
        surfaces = []
        for prim in Usd.PrimRange(shelf):
            rng = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            mn, mx = rng.GetMin(), rng.GetMax()
            if float(mx[0] - mn[0]) >= 0.23 and float(mx[1] - mn[1]) >= 0.23:
                surfaces.append((float(mn[0]), float(mx[0]), float(mn[1]), float(mx[1]), float(mx[2])))
        if not surfaces:
            raise RuntimeError("no shelf support geometry found; refusing fallback GT geometry")
        p = box[env_idx]
        # Original task selects the active shelf layer 0.5387 m above its base support.
        containing = [
            z for x0, x1, y0, y1, z in surfaces
            if x0 <= float(p[0]) <= x1 and y0 <= float(p[1]) <= y1
        ]
        if not containing:
            continue
        target_z = min(containing) + 0.5387
        success[env_idx] = any(
            float(p[0]) >= x0 + half and float(p[0]) <= x1 - half
            and float(p[1]) >= y0 + half and float(p[1]) <= y1 - half
            and abs(float(p[2]) - half - target_z) <= 0.06
            for x0, x1, y0, y1, _ in surfaces
        )
    return success
