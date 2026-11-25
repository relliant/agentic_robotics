"""Official Football Single scene with private donor-equivalent goal evaluation."""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from typing import Any, Mapping

from .common import make_scene_cfg, make_sim_cfg, required_scene_assets, reset_rigid_object


_REQUIRED_TOP_LEVEL = {
    "schema_version", "id", "source_task_id", "revision", "legacy_box", "instruction",
    "arena_asset_root", "required_assets", "robot", "physics", "scene", "randomization",
    "camera", "internal_physical_success", "root_plugin", "semantics", "execution",
    "capabilities", "inputs",
}


def _bind_ball_material(stage, material_cfg, spawn_material, Usd, UsdPhysics, UsdShade) -> dict[str, object]:
    """Bind the dedicated material on the editable Ball ancestor, then verify colliders."""
    ball_path = "/World/envs/env_0/Ball"
    material_path = f"{ball_path}/AtlasFootballMaterial"
    ball = stage.GetPrimAtPath(ball_path)
    if not ball or not ball.IsValid():
        raise RuntimeError("Football Ball is missing before material binding")
    material = spawn_material(
        material_path,
        material_cfg(static_friction=0.5, dynamic_friction=0.4, restitution=0.75,
                     friction_combine_mode="max", restitution_combine_mode="max"),
    )
    if not material or not material.IsValid():
        raise RuntimeError("Football material creation did not produce a valid material prim")
    binding = UsdShade.MaterialBindingAPI.Apply(ball)
    if not binding:
        raise RuntimeError("Football Ball does not accept a material binding API")
    binding.Bind(
        UsdShade.Material(material),
        bindingStrength=UsdShade.Tokens.strongerThanDescendants,
        materialPurpose="physics",
    )
    expected = {
        "physics:staticFriction": 0.5, "physics:dynamicFriction": 0.4,
        "physics:restitution": 0.75, "physxMaterial:frictionCombineMode": "max",
        "physxMaterial:restitutionCombineMode": "max",
    }
    observed = {}
    for attribute, value in expected.items():
        actual = material.GetAttribute(attribute).Get()
        observed[attribute] = actual
        if isinstance(value, float):
            if not isinstance(actual, (int, float)) or not math.isclose(float(actual), value, rel_tol=0.0, abs_tol=1e-6):
                raise RuntimeError(f"Football material {attribute} is {actual!r}, expected {value!r}")
        elif actual != value:
            raise RuntimeError(f"Football material {attribute} is {actual!r}, expected {value!r}")
    colliders = [prim for prim in Usd.PrimRange(ball, Usd.TraverseInstanceProxies()) if prim.HasAPI(UsdPhysics.CollisionAPI)]
    if not colliders:
        raise RuntimeError("Football Ball has no collision prims to receive its material")
    unresolved = []
    for collider in colliders:
        bound, relationship = UsdShade.MaterialBindingAPI(collider).ComputeBoundMaterial("physics")
        if not bound or not bound.GetPrim().IsValid() or bound.GetPath() != material.GetPath() or relationship is None:
            unresolved.append(collider.GetPath().pathString)
    if unresolved:
        raise RuntimeError(f"Football material is not effectively bound to collision prims: {unresolved}")
    return {
        "material_path": material.GetPath().pathString, "material_purpose": "physics",
        "collider_count": len(colliders), "collider_paths": [prim.GetPath().pathString for prim in colliders],
        "validated": expected, "observed": observed,
    }


@dataclass(frozen=True)
class FootballSingleTaskPlugin:
    task: Mapping[str, Any]
    robot: Mapping[str, Any]
    physics_dt_s: float
    substeps_per_control_tick: int
    material_binding_diagnostic: Mapping[str, object] | None = field(default=None, init=False)

    def __post_init__(self) -> None:
        unknown = set(self.task) - _REQUIRED_TOP_LEVEL
        if unknown:
            raise ValueError(f"Football plugin does not consume task fields: {sorted(unknown)}")
        if self.physics_dt_s != 0.001 or self.substeps_per_control_tick != 20:
            raise ValueError("Football preserves 1 ms × 20 stepping")
        required_scene_assets(self.task, ("ball", "goal"))
        if set(self.task["scene"]) != {"ball_initial_position_m", "ball_mass_kg", "goal_position_m"}:
            raise ValueError("Football scene keys differ from consumed source declarations")
        if set(self.task["randomization"]) != {"ball"} or set(self.task["randomization"]["ball"]) != {"x", "y"}:
            raise ValueError("Football randomization must declare source ball x/y ranges")
        expected = {"goal_origin_x_m", "goal_origin_y_m", "goal_line_width_m", "mouth_x_min_local_m", "mouth_x_max_local_m", "min_ball_center_z_m", "max_ball_center_z_m", "outward_observation_exposes_object_ground_truth"}
        if set(self.task["internal_physical_success"]) != expected:
            raise ValueError("Football evaluator keys differ from consumed donor declarations")

    def make_sim_cfg(self):
        return make_sim_cfg(self.task)

    def make_scene_cfg(self):
        import isaaclab.sim as sim_utils
        from isaaclab.assets import AssetBaseCfg, RigidObjectCfg
        from isaaclab.sim.spawners.from_files.from_files_cfg import UsdFileCfg

        assets = required_scene_assets(self.task, ("ball", "goal"))
        scene = self.task["scene"]
        return make_scene_cfg(self.task, self.robot, {
            "ball": RigidObjectCfg(
                prim_path="/World/envs/env_.*/Ball",
                init_state=RigidObjectCfg.InitialStateCfg(pos=tuple(scene["ball_initial_position_m"])),
                spawn=UsdFileCfg(
                    usd_path=str(assets["ball"]),
                    rigid_props=sim_utils.RigidBodyPropertiesCfg(
                        rigid_body_enabled=True, kinematic_enabled=False, disable_gravity=False,
                        retain_accelerations=False,
                    ),
                    mass_props=sim_utils.MassPropertiesCfg(mass=float(scene["ball_mass_kg"])),
                    collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=True, contact_offset=0.005, rest_offset=0.0),
                ),
            ),
            "ground": RigidObjectCfg(
                prim_path="/World/GroundPlane",
                init_state=RigidObjectCfg.InitialStateCfg(pos=(0.0, 0.0, -0.005)),
                spawn=sim_utils.CuboidCfg(
                    size=(14.0, 14.0, 0.01),
                    rigid_props=sim_utils.RigidBodyPropertiesCfg(rigid_body_enabled=True, kinematic_enabled=True, disable_gravity=True),
                    mass_props=sim_utils.MassPropertiesCfg(mass=0.0),
                    collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=True),
                    physics_material=sim_utils.RigidBodyMaterialCfg(static_friction=0.7, dynamic_friction=0.5, restitution=0.1),
                ),
            ),
            "goal": AssetBaseCfg(
                prim_path="/World/envs/env_.*/GoalNet",
                init_state=AssetBaseCfg.InitialStateCfg(pos=tuple(scene["goal_position_m"])),
                spawn=UsdFileCfg(
                    usd_path=str(assets["goal"]),
                    rigid_props=sim_utils.RigidBodyPropertiesCfg(rigid_body_enabled=True, kinematic_enabled=True, disable_gravity=True),
                    collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=True, contact_offset=0.001, rest_offset=0.0),
                ),
            ),
        })

    def post_spawn(self) -> None:
        """Create and verify the football-only material after the Ball USD is live."""
        import isaaclab.sim as sim_utils
        import omni.usd
        from pxr import Usd, UsdPhysics, UsdShade
        from isaaclab.sim.spawners.materials.physics_materials import spawn_rigid_body_material

        diagnostic = _bind_ball_material(
            omni.usd.get_context().get_stage(), sim_utils.RigidBodyMaterialCfg,
            spawn_rigid_body_material, Usd, UsdPhysics, UsdShade,
        )
        object.__setattr__(self, "material_binding_diagnostic", diagnostic)
        print(f"football_material_binding={json.dumps(diagnostic, sort_keys=True)}", flush=True)

    def randomize_episode(self, scene: Any, *, seed: int) -> None:
        import numpy as np

        bounds = self.task["randomization"]["ball"]
        rng = np.random.default_rng(seed)
        reset_rigid_object(
            scene,
            "ball",
            (float(rng.uniform(*bounds["x"])), float(rng.uniform(*bounds["y"])), float(self.task["scene"]["ball_initial_position_m"][2])),
            (1.0, 0.0, 0.0, 0.0),
        )
    def after_control_tick(self, scene: Any) -> None:
        """Football needs no post-step interaction; donor evaluation is instantaneous."""
        return None

    def evaluate(self, scene: Any) -> dict[str, object]:
        try:
            position = scene["ball"].data.root_pos_w[0]
            x, y, z = (float(position[index]) for index in range(3))
            evaluation = self.task["internal_physical_success"]
            inner_y = float(evaluation["goal_origin_y_m"]) + float(evaluation["goal_line_width_m"]) / 2
            in_goal = (
                y > inner_y
                and float(evaluation["goal_origin_x_m"]) + float(evaluation["mouth_x_min_local_m"]) < x < float(evaluation["goal_origin_x_m"]) + float(evaluation["mouth_x_max_local_m"])
                and float(evaluation["min_ball_center_z_m"]) < z < float(evaluation["max_ball_center_z_m"])
            )
            return {"status": "complete", "geometry_success": in_goal}
        except Exception as exc:
            return {"status": "error", "geometry_success": None, "error": f"{type(exc).__name__}: {exc}"}


def create_task_plugin(task: Mapping[str, Any], robot: Mapping[str, Any]) -> FootballSingleTaskPlugin:
    physics = task["physics"]
    return FootballSingleTaskPlugin(task, robot, float(physics["dt_s"]), int(physics["substeps_per_control_tick"]))
