"""Official effective BoxingTarget scene plugin, not the legacy hanging-bag variant."""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping

from .common import make_scene_cfg, make_sim_cfg, required_scene_assets


_REQUIRED_TOP_LEVEL = {
    "schema_version", "id", "source_task_id", "revision", "legacy_box", "instruction",
    "arena_asset_root", "required_assets", "robot", "physics", "scene", "randomization",
    "camera", "internal_physical_success", "root_plugin", "semantics", "execution",
    "capabilities", "inputs",
}


@dataclass(frozen=True)
class BoxingBagTaskPlugin:
    task: Mapping[str, Any]
    robot: Mapping[str, Any]
    physics_dt_s: float
    substeps_per_control_tick: int

    def __post_init__(self) -> None:
        unknown = set(self.task) - _REQUIRED_TOP_LEVEL
        if unknown:
            raise ValueError(f"Boxing plugin does not consume task fields: {sorted(unknown)}")
        if self.physics_dt_s != 0.001 or self.substeps_per_control_tick != 20:
            raise ValueError("Boxing preserves 1 ms × 20 stepping")
        required_scene_assets(self.task, ("room", "boxing_target"))
        randomization = self.task["randomization"]
        if set(randomization) != {"boxing_target"}:
            raise ValueError("Boxing randomization must name only boxing_target")
        target = randomization["boxing_target"]
        cylinders = target.get("cylinders") if isinstance(target, Mapping) else None
        if not isinstance(target, Mapping) or set(target) != {"cylinders"} or not isinstance(cylinders, (list, tuple)) or not cylinders:
            raise ValueError("Boxing requires a nonempty list or tuple of source cylinder randomization")
        expected = {"center", "radius", "height_range", "azimuth_range", "yaw_range"}
        if any(not isinstance(item, Mapping) or set(item) != expected for item in cylinders):
            raise ValueError("Boxing cylinder randomization keys differ from source declarations")

    def make_sim_cfg(self):
        return make_sim_cfg(self.task)

    def make_scene_cfg(self):
        from isaaclab.assets import AssetBaseCfg
        from isaaclab.sim.spawners.from_files.from_files_cfg import UsdFileCfg

        assets = required_scene_assets(self.task, ("room", "boxing_target"))
        return make_scene_cfg(self.task, self.robot, {
            "room_walls": AssetBaseCfg(
                prim_path="/World/envs/env_.*/Room", spawn=UsdFileCfg(usd_path=str(assets["room"])),
            ),
            "boxing_target": AssetBaseCfg(
                prim_path="/World/envs/env_.*/BoxingTarget", spawn=UsdFileCfg(usd_path=str(assets["boxing_target"])),
            ),
        })

    def post_spawn(self) -> None:
        return None

    def randomize_episode(self, scene: Any, *, seed: int) -> None:
        """Apply the donor's uniform cylinder target pose once at episode reset."""
        import numpy as np
        import omni.usd
        from pxr import Gf, Usd, UsdGeom

        cylinders = self.task["randomization"]["boxing_target"]["cylinders"]
        rng = np.random.default_rng(seed)
        spec = cylinders[int(rng.integers(0, len(cylinders)))]
        angle = float(rng.uniform(*spec["azimuth_range"]))
        height = float(rng.uniform(*spec["height_range"]))
        yaw = float(rng.uniform(*spec["yaw_range"]))
        center = tuple(float(value) for value in spec["center"])
        position = (center[0] + float(spec["radius"]) * math.cos(angle), center[1] + float(spec["radius"]) * math.sin(angle), height)
        stage = omni.usd.get_context().get_stage()
        target = stage.GetPrimAtPath("/World/envs/env_0/BoxingTarget")
        if not target or not target.IsValid():
            raise RuntimeError("BoxingTarget missing during episode randomization")
        target_world = Gf.Matrix4d().SetRotate(Gf.Quatd(math.cos(yaw / 2), Gf.Vec3d(0.0, 0.0, math.sin(yaw / 2))))
        target_world.SetTranslateOnly(Gf.Vec3d(*position))
        cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        parent = target.GetParent()
        parent_world = cache.GetLocalToWorldTransform(parent) if parent and parent.IsValid() else Gf.Matrix4d(1.0)
        xform = UsdGeom.Xformable(target)
        transform = next((op for op in xform.GetOrderedXformOps() if op.GetOpType() == UsdGeom.XformOp.TypeTransform), None)
        (transform or xform.AddTransformOp()).Set(target_world * parent_world.GetInverse())

    def after_control_tick(self, scene: Any) -> None:
        return None

    def evaluate(self, scene: Any) -> dict[str, object]:
        try:
            import torch
            import omni.usd
            from pxr import Usd, UsdGeom

            target = omni.usd.get_context().get_stage().GetPrimAtPath("/World/envs/env_0/BoxingTarget")
            if not target or not target.IsValid():
                raise RuntimeError("BoxingTarget missing")
            bounds = UsdGeom.BBoxCache(
                Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render], True,
            ).ComputeWorldBound(target).ComputeAlignedRange()
            lower, upper = bounds.GetMin(), bounds.GetMax()
            center = torch.tensor(
                [(float(lower[i]) + float(upper[i])) / 2 for i in range(3)],
                device=scene["robot"].data.body_link_pose_w.device,
            )
            target_radius = max(float(upper[0] - lower[0]), float(upper[1] - lower[1]), float(upper[2] - lower[2])) / 2
            names = list(scene["robot"].data.body_names)
            poses = scene["robot"].data.body_link_pose_w[0, :, :3]
            exact_groups = (
                ("left_hand_palm_link", "right_hand_palm_link"),
                ("left_hand_palm", "right_hand_palm"),
                ("left_hand_base_link", "right_hand_base_link"),
                ("left_hand_camera_base_link", "right_hand_camera_base_link"),
                ("left_wrist_yaw_link", "right_wrist_yaw_link"),
                ("left_wrist_pitch_link", "right_wrist_pitch_link"),
                ("left_wrist_roll_link", "right_wrist_roll_link"),
            )
            token_groups = (
                ("left_hand_palm", "right_hand_palm"),
                ("left_hand_base", "right_hand_base"),
                ("left_hand_camera_base", "right_hand_camera_base"),
                ("left_wrist_yaw", "right_wrist_yaw"),
                ("left_wrist_pitch", "right_wrist_pitch"),
                ("left_wrist_roll", "right_wrist_roll"),
            )
            candidates = []
            for group in exact_groups:
                candidates = [names.index(name) for name in group if name in names]
                if candidates:
                    break
            if not candidates:
                lower_names = [name.lower() for name in names]
                for group in token_groups:
                    candidates = [
                        index for index, name in enumerate(lower_names)
                        if any(token in name for token in group)
                    ]
                    if candidates:
                        break
            if not candidates:
                raise RuntimeError("punch proxy bodies missing")
            threshold = max(target_radius, 0.10) + float(self.task["internal_physical_success"]["hand_proxy_radius_m"])
            hit = bool(torch.any(torch.linalg.vector_norm(poses[candidates] - center, dim=-1) <= threshold).item())
            return {"status": "complete", "geometry_success": hit}
        except Exception as exc:
            return {"status": "error", "geometry_success": None, "error": f"{type(exc).__name__}: {exc}"}


def create_task_plugin(task: Mapping[str, Any], robot: Mapping[str, Any]) -> BoxingBagTaskPlugin:
    physics = task["physics"]
    return BoxingBagTaskPlugin(task, robot, float(physics["dt_s"]), int(physics["substeps_per_control_tick"]))
