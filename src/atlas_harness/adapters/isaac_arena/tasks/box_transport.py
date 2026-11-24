"""Trusted original HumanoidArena box-transport scene plugin.

Import this module only after Isaac's AppLauncher is active.  Object ground truth
is retained in the evaluator and is never exposed through the robot observation.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping

from ..shared_robot import validate_robot_config


SOURCE_TASK_ID = "Isaac-Move-PickPlace-Box-G129-Dex3-Wholedoby"
TASK_ID = "Atlas-Move-PickPlace-Box-G129-Revo2-v0"


def required_scene_assets(arena_asset_root: str | Path, required_assets: Mapping[str, str | Path] | None = None) -> dict[str, Path]:
    root = Path(arena_asset_root).resolve()
    defaults = {
        "warehouse": "objects/small_warehouse/small_warehouse_box/small_warehouse_box.usd",
        "box": "objects/small_warehouse/small_warehouse_box/intreaction_obj/CubeBox_A03_21cm_PR_NVD_01/CubeBox_A03_21cm_PR_NVD_01_physics_rigid.usd",
        "shelf": "objects/small_warehouse/small_warehouse_box/intreaction_obj/HeavyDutySteelShelving_A06_PR_NVD_01_physics.usd",
    }
    configured = defaults if required_assets is None else dict(required_assets)
    if set(configured) != set(defaults):
        raise ValueError("box transport required_assets must name exactly warehouse, box, and shelf")
    assets = {name: (Path(value).resolve() if Path(value).is_absolute() else (root / value).resolve())
              for name, value in configured.items()}
    missing = [f"{name}: {path}" for name, path in assets.items() if not path.is_file()]
    if missing:
        raise FileNotFoundError("required original HumanoidArena assets are missing:\n" + "\n".join(missing))
    return assets


@dataclass(frozen=True)
class BoxTransportTaskPlugin:
    task: Mapping[str, Any]
    robot: Mapping[str, Any]
    physics_dt_s: float
    substeps_per_control_tick: int

    def __post_init__(self) -> None:
        validate_robot_config(self.robot)
        self._validate_config()
        physics = self.task["physics"]
        if float(physics["control_dt_s"]) != self.physics_dt_s * self.substeps_per_control_tick:
            raise ValueError("physics control_dt_s must equal dt_s times substeps_per_control_tick")
        if self.physics_dt_s != 0.001 or self.substeps_per_control_tick != 20:
            raise ValueError("box transport preserves its effective 1 ms × 20 physics stepping")

    def _validate_config(self) -> None:
        """Reject unconsumed simulator fields rather than treating YAML as decoration."""
        allowed = {
            "arena_asset_root", "required_assets", "robot", "physics", "scene", "randomization",
            "camera", "internal_physical_success", "root_plugin",
            # Loader-owned task identity/public semantics are intentionally ignored here.
            "schema_version", "id", "source_task_id", "dataset_alias", "instruction", "revision",
            "legacy_box", "semantics", "execution", "references", "capabilities", "inputs",
        }
        unknown = set(self.task) - allowed
        if unknown:
            raise ValueError(f"box plugin does not support task fields: {sorted(unknown)}")
        physics = self.task["physics"]
        if set(physics) != {"dt_s", "substeps_per_control_tick", "control_dt_s", "static_friction",
                            "dynamic_friction", "friction_combine_mode", "restitution_combine_mode",
                            "bounce_threshold_velocity", "friction_correlation_distance"}:
            raise ValueError("box plugin physics keys differ from its consumed configuration")
        scene = self.task["scene"]
        if set(scene) != {"room_scale", "box_scale", "box_mass_kg", "box_initial_position_m", "shelf_initial_position_m"}:
            raise ValueError("box plugin scene keys differ from its consumed configuration")
        camera = self.task["camera"]
        if set(camera) - {"link", "prim_name", "offset", "width", "height", "data_types", "update_period_s", "convention", "focal_length", "horizontal_aperture", "focus_distance", "clipping_range_m"}:
            raise ValueError("box plugin camera keys differ from its consumed configuration")
        if set(camera.get("offset", {})) != {"xyz_m", "quat_wxyz"}:
            raise ValueError("box plugin camera offset keys differ from its consumed configuration")
        randomization = self.task["randomization"]
        if set(randomization) != {"box", "shelf"}:
            raise ValueError("box plugin randomization must declare box and shelf")
        for name in ("box", "shelf"):
            if set(randomization[name]) != {"x", "y", "z", "yaw_rad"}:
                raise ValueError(f"box plugin {name} randomization keys differ from its consumed configuration")
        evaluator = self.task["internal_physical_success"]
        required_evaluator = {"object", "box_half_extent_m", "active_layer_offset_from_base_support_m", "bottom_height_tolerance_m", "outward_observation_exposes_object_ground_truth"}
        if set(evaluator) - (required_evaluator | {"target"}) or not required_evaluator <= set(evaluator):
            raise ValueError("box plugin evaluator keys differ from its consumed configuration")
        if "target" in evaluator and evaluator["target"] != "shelf_active_layer":
            raise ValueError("box plugin supports only the declared shelf active-layer evaluator target")

    def make_sim_cfg(self):
        import isaaclab.sim as sim_utils

        physics = self.task["physics"]
        return sim_utils.SimulationCfg(
            dt=self.physics_dt_s,
            render_interval=self.substeps_per_control_tick,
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

    def make_scene_cfg(self):
        import isaaclab.sim as sim_utils
        from isaaclab.actuators import ImplicitActuatorCfg
        from isaaclab.assets import ArticulationCfg, AssetBaseCfg, RigidObjectCfg
        from isaaclab.scene import InteractiveSceneCfg
        from isaaclab.sensors import CameraCfg, ContactSensorCfg
        from isaaclab.sim.spawners.from_files.from_files_cfg import UsdFileCfg
        from isaaclab.utils import configclass

        assets = required_scene_assets(self.task["arena_asset_root"], self.task["required_assets"])
        robot_usd = Path(self.robot["usd_path"]).resolve()
        if not robot_usd.is_file():
            raise FileNotFoundError(f"G1+Revo2 USD is missing: {robot_usd}")
        scene = self.task["scene"]
        body = self.robot["body"]
        hand = self.robot["hand"]
        official_body_asset = self.robot["asset_source"] == "scaletrack_revo2"
        camera = self.task["camera"]
        camera_offset = camera["offset"]
        camera_xyz = tuple(float(v) for v in camera_offset["xyz_m"])
        camera_quat = tuple(float(v) for v in camera_offset["quat_wxyz"])
        if len(camera_xyz) != 3 or len(camera_quat) != 4:
            raise ValueError("camera offset xyz_m/quat_wxyz must have 3/4 values")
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
                default_joint_pos[f"{side}_{child_suffix}"] = (
                    independent[parent] * float(relation["multiplier"]) + float(relation["offset"])
                )

        @configclass
        class AtlasBoxSceneCfg(InteractiveSceneCfg):
            room_walls = AssetBaseCfg(
                prim_path="/World/envs/env_.*/Room",
                init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.0, 0.0)),
                spawn=UsdFileCfg(usd_path=str(assets["warehouse"]), scale=tuple(scene["room_scale"])),
            )
            box = RigidObjectCfg(
                prim_path="/World/envs/env_.*/Box",
                init_state=RigidObjectCfg.InitialStateCfg(pos=tuple(scene["box_initial_position_m"])),
                spawn=UsdFileCfg(
                    usd_path=str(assets["box"]), scale=tuple(scene["box_scale"]),
                    rigid_props=sim_utils.RigidBodyPropertiesCfg(
                        rigid_body_enabled=True, kinematic_enabled=False, disable_gravity=False,
                        retain_accelerations=False,
                    ),
                    mass_props=sim_utils.MassPropertiesCfg(mass=float(scene["box_mass_kg"])),
                    collision_props=sim_utils.CollisionPropertiesCfg(
                        collision_enabled=True, contact_offset=0.005, rest_offset=0.0,
                    ),
                ),
            )
            shelf = AssetBaseCfg(
                prim_path="/World/envs/env_.*/Shelf",
                init_state=AssetBaseCfg.InitialStateCfg(pos=tuple(scene["shelf_initial_position_m"])),
                spawn=UsdFileCfg(usd_path=str(assets["shelf"]), scale=(1.0, 1.0, 1.0)),
            )
            robot = ArticulationCfg(
                prim_path="/World/envs/env_.*/Robot",
                spawn=UsdFileCfg(
                    usd_path=str(robot_usd), activate_contact_sensors=True,
                    rigid_props=sim_utils.RigidBodyPropertiesCfg(
                        disable_gravity=False,
                        **({"retain_accelerations": False, "linear_damping": 0.0,
                            "angular_damping": 0.0, "max_linear_velocity": 1000.0,
                            "max_angular_velocity": 1000.0, "max_depenetration_velocity": 1.0}
                           if official_body_asset else {}),
                    ),
                    articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                        enabled_self_collisions=False, solver_position_iteration_count=8,
                        solver_velocity_iteration_count=4,
                    ),
                ),
                init_state=ArticulationCfg.InitialStateCfg(
                    pos=tuple(self.task["robot"]["initial_position_m"]), joint_pos=default_joint_pos,
                ),
                actuators={
                    "body": ImplicitActuatorCfg(
                        joint_names_expr=list(body["joint_names"]), stiffness=body["stiffness"],
                        damping=body["damping"], armature=body["armature"],
                        effort_limit_sim=body["effort_limit"], velocity_limit_sim=body["velocity_limit"],
                    ),
                    "hands": ImplicitActuatorCfg(
                        joint_names_expr=[".*_(thumb|index|middle|ring|pinky)_(metacarpal|proximal)_joint"],
                        stiffness=float(hand["actuator"]["stiffness"]), damping=float(hand["actuator"]["damping"]),
                    ),
                },
            )
            contact_forces = ContactSensorCfg(
                prim_path=("/World/envs/env_.*/Robot/pelvis/.*" if official_body_asset else "/World/envs/env_.*/Robot/.*"),
                history_length=10, track_air_time=True,
            )
            front_camera = CameraCfg(
                prim_path=f"/World/envs/env_.*/Robot/{str(camera['link']).strip('/')}/{str(camera['prim_name']).strip('/')}",
                update_period=float(camera["update_period_s"]), height=int(camera["height"]), width=int(camera["width"]),
                data_types=list(camera["data_types"]),
                spawn=sim_utils.PinholeCameraCfg(
                    focal_length=float(camera["focal_length"]), focus_distance=float(camera.get("focus_distance", 400.0)),
                    horizontal_aperture=float(camera["horizontal_aperture"]),
                    clipping_range=tuple(float(v) for v in camera.get("clipping_range_m", (0.1, 1.0e5))),
                ),
                offset=CameraCfg.OffsetCfg(pos=camera_xyz, rot=camera_quat, convention=str(camera["convention"])),
            )
            light = AssetBaseCfg(
                prim_path="/World/light", spawn=sim_utils.DistantLightCfg(color=(0.75, 0.75, 0.75), intensity=5000.0, angle=15.0),
            )

        return AtlasBoxSceneCfg(num_envs=1, env_spacing=2.5, replicate_physics=True)

    def post_spawn(self) -> None:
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

    def randomize_episode(self, scene: Any, *, seed: int) -> None:
        from ..randomization import randomize_episode
        randomize_episode(scene, self.task, seed=seed)

    def evaluate(self, scene: Any) -> dict[str, object]:
        try:
            mask = self._internal_success_mask(scene)
            values = mask.detach().cpu().reshape(-1).tolist()
            if len(values) != 1:
                raise RuntimeError("task geometry evaluation requires exactly one environment")
            return {"status": "complete", "geometry_success": bool(values[0])}
        except Exception as exc:
            return {"status": "error", "geometry_success": None, "error": f"{type(exc).__name__}: {exc}"}

    def _internal_success_mask(self, scene: Any):
        import torch
        from pxr import Usd, UsdGeom
        import omni.usd

        evaluation = self.task["internal_physical_success"]
        box = scene[str(evaluation["object"])].data.root_com_pos_w
        stage = omni.usd.get_context().get_stage()
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render], True)
        success = torch.zeros(box.shape[0], dtype=torch.bool, device=box.device)
        half = float(evaluation["box_half_extent_m"])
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
            containing = [z for x0, x1, y0, y1, z in surfaces if x0 <= float(p[0]) <= x1 and y0 <= float(p[1]) <= y1]
            if not containing:
                continue
            target_z = min(containing) + float(evaluation["active_layer_offset_from_base_support_m"])
            success[env_idx] = any(
                float(p[0]) >= x0 + half and float(p[0]) <= x1 - half
                and float(p[1]) >= y0 + half and float(p[1]) <= y1 - half
                and abs(float(p[2]) - half - target_z) <= float(evaluation["bottom_height_tolerance_m"])
                for x0, x1, y0, y1, _ in surfaces
            )
        return success


def create_task_plugin(task: Mapping[str, Any], robot: Mapping[str, Any]) -> BoxTransportTaskPlugin:
    """Configured factory used by the generic launcher after AppLauncher."""
    physics = task["physics"]
    return BoxTransportTaskPlugin(
        task=task, robot=robot, physics_dt_s=float(physics["dt_s"]),
        substeps_per_control_tick=int(physics["substeps_per_control_tick"]),
    )
