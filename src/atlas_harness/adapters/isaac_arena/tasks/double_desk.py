"""Official DoubleDesk hammer-to-basket scene plugin; evaluation stays private."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping

from .common import make_scene_cfg, make_sim_cfg, required_scene_assets, reset_rigid_object


_REQUIRED_TOP_LEVEL = {
    "schema_version", "id", "source_task_id", "revision", "legacy_box", "instruction",
    "arena_asset_root", "required_assets", "robot", "physics", "scene", "randomization",
    "camera", "internal_physical_success", "root_plugin", "semantics", "execution",
    "capabilities", "inputs",
}


@dataclass(frozen=True)
class DoubleDeskTaskPlugin:
    task: Mapping[str, Any]
    robot: Mapping[str, Any]
    physics_dt_s: float
    substeps_per_control_tick: int

    def __post_init__(self) -> None:
        unknown = set(self.task) - _REQUIRED_TOP_LEVEL
        if unknown:
            raise ValueError(f"DoubleDesk plugin does not consume task fields: {sorted(unknown)}")
        if self.physics_dt_s != 0.001 or self.substeps_per_control_tick != 20:
            raise ValueError("DoubleDesk preserves 1 ms × 20 stepping")
        required_scene_assets(self.task, ("room", "hammer", "basket"))
        if set(self.task["scene"]) != {
            "room_scale", "hammer_mass_kg", "hammer_initial_position_m",
            "hammer_initial_quaternion_wxyz", "basket_initial_position_m",
            "basket_initial_quaternion_wxyz", "basket_scale",
        }:
            raise ValueError("DoubleDesk scene keys differ from consumed source declarations")
        if set(self.task["randomization"]) != {"hammer", "basket"}:
            raise ValueError("DoubleDesk randomization must declare hammer and basket")
        for name, keys in (("hammer", {"x", "y", "z"}), ("basket", {"x", "y", "z", "yaw_rad"})):
            if set(self.task["randomization"][name]) != keys:
                raise ValueError(f"DoubleDesk {name} randomization keys differ from consumed declarations")

    def make_sim_cfg(self):
        return make_sim_cfg(self.task)

    def make_scene_cfg(self):
        import isaaclab.sim as sim_utils
        from isaaclab.assets import AssetBaseCfg, RigidObjectCfg
        from isaaclab.sim.spawners.from_files.from_files_cfg import UsdFileCfg

        assets = required_scene_assets(self.task, ("room", "hammer", "basket"))
        scene = self.task["scene"]
        return make_scene_cfg(self.task, self.robot, {
            "room_walls": AssetBaseCfg(
                prim_path="/World/envs/env_.*/Room",
                spawn=UsdFileCfg(usd_path=str(assets["room"]), scale=tuple(scene["room_scale"])),
            ),
            "hammer": RigidObjectCfg(
                prim_path="/World/envs/env_.*/Hammer",
                init_state=RigidObjectCfg.InitialStateCfg(
                    pos=tuple(scene["hammer_initial_position_m"]),
                    rot=tuple(scene["hammer_initial_quaternion_wxyz"]),
                ),
                spawn=UsdFileCfg(
                    usd_path=str(assets["hammer"]),
                    rigid_props=sim_utils.RigidBodyPropertiesCfg(
                        rigid_body_enabled=True, kinematic_enabled=False, disable_gravity=False,
                        retain_accelerations=False,
                    ),
                    mass_props=sim_utils.MassPropertiesCfg(mass=float(scene["hammer_mass_kg"])),
                    collision_props=sim_utils.CollisionPropertiesCfg(
                        collision_enabled=True, contact_offset=0.005, rest_offset=0.0,
                    ),
                ),
            ),
            "basket": AssetBaseCfg(
                prim_path="/World/envs/env_.*/Basket",
                init_state=AssetBaseCfg.InitialStateCfg(
                    pos=tuple(scene["basket_initial_position_m"]),
                    rot=tuple(scene["basket_initial_quaternion_wxyz"]),
                ),
                spawn=UsdFileCfg(usd_path=str(assets["basket"]), scale=tuple(scene["basket_scale"])),
            ),
        })

    def post_spawn(self) -> None:
        import omni.usd

        stage = omni.usd.get_context().get_stage()
        duplicate = stage.GetPrimAtPath("/World/envs/env_0/Room/Root/Lab/SM_Crate_A14_Gray_01_physics")
        if duplicate and duplicate.IsValid():
            duplicate.SetActive(False)

    def randomize_episode(self, scene: Any, *, seed: int) -> None:
        import math
        import numpy as np

        rng = np.random.default_rng(seed)
        hammer = self.task["randomization"]["hammer"]
        basket = self.task["randomization"]["basket"]
        reset_rigid_object(
            scene,
            "hammer",
            (float(rng.uniform(*hammer["x"])), float(rng.uniform(*hammer["y"])), float(hammer["z"])),
            tuple(self.task["scene"]["hammer_initial_quaternion_wxyz"]),
        )
        yaw = float(rng.uniform(*basket["yaw_rad"]))
        self._write_basket_world_pose(
            (float(rng.uniform(*basket["x"])), float(rng.uniform(*basket["y"])), float(basket["z"])),
            (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)),
        )

    @staticmethod
    def _write_basket_world_pose(position: tuple[float, float, float], quaternion_wxyz: tuple[float, float, float, float]) -> None:
        """Move the donor's AssetBase Basket by USD transform; do not add a rigid body."""
        import omni.usd
        from pxr import Gf, Usd, UsdGeom

        basket = omni.usd.get_context().get_stage().GetPrimAtPath("/World/envs/env_0/Basket")
        if not basket or not basket.IsValid():
            raise RuntimeError("Basket missing during episode randomization")
        target_world = Gf.Matrix4d().SetRotate(
            Gf.Quatd(quaternion_wxyz[0], Gf.Vec3d(*quaternion_wxyz[1:])),
        )
        target_world.SetTranslateOnly(Gf.Vec3d(*position))
        cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        parent = basket.GetParent()
        parent_world = cache.GetLocalToWorldTransform(parent) if parent and parent.IsValid() else Gf.Matrix4d(1.0)
        xform = UsdGeom.Xformable(basket)
        transform = next(
            (op for op in xform.GetOrderedXformOps() if op.GetOpType() == UsdGeom.XformOp.TypeTransform),
            None,
        )
        (transform or xform.AddTransformOp()).Set(target_world * parent_world.GetInverse())

    def after_control_tick(self, scene: Any) -> None:
        return None

    def evaluate(self, scene: Any) -> dict[str, object]:
        try:
            from pxr import Usd, UsdGeom
            import omni.usd

            hammer = scene["hammer"].data.root_com_pos_w[0]
            basket = omni.usd.get_context().get_stage().GetPrimAtPath("/World/envs/env_0/Basket")
            if not basket or not basket.IsValid():
                raise RuntimeError("Basket missing")
            bounds = UsdGeom.BBoxCache(
                Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render], True,
            ).ComputeWorldBound(basket).ComputeAlignedRange()
            lower, upper = bounds.GetMin(), bounds.GetMax()
            inside = all(float(lower[index]) <= float(hammer[index]) <= float(upper[index]) for index in range(3))
            return {"status": "complete", "geometry_success": bool(inside)}
        except Exception as exc:
            return {"status": "error", "geometry_success": None, "error": f"{type(exc).__name__}: {exc}"}


def create_task_plugin(task: Mapping[str, Any], robot: Mapping[str, Any]) -> DoubleDeskTaskPlugin:
    physics = task["physics"]
    return DoubleDeskTaskPlugin(task, robot, float(physics["dt_s"]), int(physics["substeps_per_control_tick"]))
