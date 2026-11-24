"""Official HumanoidArena VisNavi scene adapter, loaded only after AppLauncher."""
from __future__ import annotations

from dataclasses import dataclass
from math import cos, sin
from typing import Any, Mapping

from .common import make_scene_cfg, make_sim_cfg, required_scene_assets

SOURCE_TASK_ID = "Isaac-Move-SmallWarehouse-VisionNavigation-G129-Dex3-Wholebody"
TASK_ID = "Atlas-Move-SmallWarehouse-VisionNavigation-G129-Revo2-v0"
_DONOR = "tasks/common_scene/base_scene_small_warehouse_vision_navigation.py; common_env_config/small_warehouse_vision_navigation_twist2.yaml"


@dataclass
class WarehouseNavigationTaskPlugin:
    task: Mapping[str, Any]
    robot: Mapping[str, Any]
    physics_dt_s: float
    substeps_per_control_tick: int

    def __post_init__(self) -> None:
        if self.physics_dt_s != .001 or self.substeps_per_control_tick != 20:
            raise ValueError("warehouse navigation requires the effective 1 ms x 20 profile")
        if self.task.get("source_task_id") != SOURCE_TASK_ID:
            raise ValueError("warehouse navigation source-task identity differs from its official donor")

    def make_sim_cfg(self):
        return make_sim_cfg(self.task)

    def make_scene_cfg(self):
        import isaaclab.sim as sim_utils
        from isaaclab.assets import AssetBaseCfg, RigidObjectCfg
        from isaaclab.sim.spawners.from_files.from_files_cfg import UsdFileCfg
        assets = required_scene_assets(self.task, ("room", "target_sign", "obstacle_01", "obstacle_02"))
        scene = self.task["scene"]
        objects: dict[str, Any] = {
            "room_walls": AssetBaseCfg(prim_path="/World/envs/env_.*/Room", init_state=AssetBaseCfg.InitialStateCfg(pos=(0., 0., 0.)), spawn=UsdFileCfg(usd_path=str(assets["room"]), scale=tuple(scene["room_scale"]))),
            "target_sign": AssetBaseCfg(prim_path="/World/envs/env_.*/TargetSign", init_state=AssetBaseCfg.InitialStateCfg(pos=tuple(scene["target_initial_position_m"])), spawn=UsdFileCfg(usd_path=str(assets["target_sign"]), scale=tuple(scene["target_scale"]))),
        }
        for name, spec in self.task["randomization"]["obstacles"].items():
            asset = assets["obstacle_01"] if name.startswith("obstacle_01") else assets["obstacle_02"]
            scale = scene["obstacle_01_scale"] if name.startswith("obstacle_01") else scene["obstacle_02_scale"]
            objects[name] = RigidObjectCfg(prim_path=f"/World/envs/env_.*/{''.join(part.title() for part in name.split('_'))}", init_state=RigidObjectCfg.InitialStateCfg(pos=tuple(spec["initial_position_m"])), spawn=UsdFileCfg(usd_path=str(asset), scale=tuple(scale), activate_contact_sensors=False))
        return make_scene_cfg(self.task, self.robot, objects)

    def post_spawn(self) -> None:
        # Effective profile removes dynamic APIs from the target sign only.
        import omni.usd
        from pxr import Usd, UsdPhysics
        root = omni.usd.get_context().get_stage().GetPrimAtPath("/World/envs/env_0/TargetSign")
        if not root or not root.IsValid():
            raise RuntimeError("VisNavi target sign is missing after spawn")
        for prim in Usd.PrimRange(root):
            for api in (UsdPhysics.RigidBodyAPI, UsdPhysics.MassAPI):
                if prim.HasAPI(api):
                    prim.RemoveAPI(api)

    def randomize_episode(self, scene: Any, *, seed: int) -> None:
        """Apply official reset ranges once; per-attempt retries preserve the world."""
        import torch
        generator = torch.Generator(device="cpu").manual_seed(seed)
        specs = self.task["randomization"]
        # TargetSign is AssetBaseCfg, not a RigidObjectCfg: reset its live USD transform.
        self._write_asset_base_pose("/World/envs/env_0/TargetSign", specs["target_sign"], generator)
        for name, spec in specs["obstacles"].items():
            self._write_rigid_pose(scene[name], spec, generator)

    @staticmethod
    def _sample_pose(spec: Mapping[str, Any], generator: Any) -> tuple[list[float], float]:
        import torch
        pos = [float(lo) + (float(hi) - float(lo)) * float(torch.rand((), generator=generator)) for lo, hi in (spec[axis] for axis in ("x", "y", "z"))]
        yaw_lo, yaw_hi = (float(v) for v in spec["yaw_rad"])
        return pos, yaw_lo + (yaw_hi - yaw_lo) * float(torch.rand((), generator=generator))

    @classmethod
    def _write_rigid_pose(cls, asset: Any, spec: Mapping[str, Any], generator: Any) -> None:
        import torch
        pos, yaw = cls._sample_pose(spec, generator)
        state = asset.data.default_root_state.clone()
        state[:, :3] = torch.tensor(pos, dtype=state.dtype, device=state.device)
        state[:, 3:7] = torch.tensor((cos(yaw / 2), 0., 0., sin(yaw / 2)), dtype=state.dtype, device=state.device)
        state[:, 7:13] = 0
        asset.write_root_state_to_sim(state)

    @classmethod
    def _write_asset_base_pose(cls, path: str, spec: Mapping[str, Any], generator: Any) -> None:
        import omni.usd
        from pxr import Gf, UsdGeom
        prim = omni.usd.get_context().get_stage().GetPrimAtPath(path)
        if not prim or not prim.IsValid():
            raise RuntimeError(f"VisNavi AssetBase reset target is missing: {path}")
        pos, yaw = cls._sample_pose(spec, generator)
        xform = UsdGeom.Xformable(prim)
        desired_world = Gf.Matrix4d(1.0)
        desired_world.SetRotate(Gf.Rotation(Gf.Vec3d(0., 0., 1.), yaw * 180.0 / 3.141592653589793))
        desired_world.SetTranslateOnly(Gf.Vec3d(*pos))
        parent = prim.GetParent()
        if not parent or not parent.IsValid():
            raise RuntimeError(f"VisNavi AssetBase reset target has no valid parent: {path}")
        parent_world = UsdGeom.XformCache().GetLocalToWorldTransform(parent)
        # The requested sample is in world coordinates; XformOps are parent-local.
        # Preserve authored scale (the TargetSign uses .01) and any other ops.
        transform_op = next((op for op in xform.GetOrderedXformOps() if op.GetOpType() == UsdGeom.XformOp.TypeTransform), None)
        if transform_op is None:
            transform_op = xform.AddTransformOp()
        transform_op.Set(desired_world * parent_world.GetInverse())

    @staticmethod
    def _point_in_region(point_xy: Any, region: tuple[str, tuple[float, ...]]) -> Any:
        """Official region primitive: a chosen yellow box, then ring, then sign box."""
        kind, values = region
        if kind == "circle":
            dx, dy = point_xy[:, 0] - values[0], point_xy[:, 1] - values[1]
            return dx * dx + dy * dy <= values[2] * values[2]
        return ((point_xy[:, 0] >= values[0]) & (point_xy[:, 0] <= values[1]) & (point_xy[:, 1] >= values[2]) & (point_xy[:, 1] <= values[3]))

    def _target_region(self) -> tuple[str, tuple[float, ...]]:
        """Port donor precedence; missing geometry is evaluator-unknown, never sign AABB success."""
        import omni.usd
        from pxr import Usd, UsdGeom
        stage = omni.usd.get_context().get_stage()
        room = stage.GetPrimAtPath("/World/envs/env_0/Room")
        sign = stage.GetPrimAtPath("/World/envs/env_0/TargetSign")
        if not room or not room.IsValid() or not sign or not sign.IsValid():
            raise RuntimeError("VisNavi target scene geometry is unavailable")
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy], True)
        target = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(sign).ExtractTranslation()
        token_groups = (("yellow",), ("yellowbox",), ("target", "box"), ("target", "frame"), ("target", "zone"))
        candidates = []
        for prim in Usd.PrimRange(room):
            path, name = prim.GetPath().pathString.lower(), prim.GetName().lower()
            if not prim.IsActive() or not any(all(token in f"{path} {name}" for token in group) for group in token_groups):
                continue
            rng = cache.ComputeWorldBound(prim).ComputeAlignedRange(); lo, hi = rng.GetMin(), rng.GetMax()
            sx, sy = float(hi[0]-lo[0]), float(hi[1]-lo[1])
            if .10 <= sx <= 3. and .10 <= sy <= 3.:
                score = max(sum(token in f"{path} {name}" for token in group) for group in token_groups)
                distance = (float((lo[0]+hi[0])/2-target[0]) ** 2 + float((lo[1]+hi[1])/2-target[1]) ** 2)
                candidates.append((-score, distance, sx*sy, ("box", (float(lo[0]), float(hi[0]), float(lo[1]), float(hi[1])))))
        if candidates:
            candidates.sort(); return candidates[0][3]
        for prim in Usd.PrimRange(sign):
            if "torus_semantic" not in prim.GetPath().pathString.lower():
                continue
            rng = cache.ComputeWorldBound(prim).ComputeAlignedRange(); lo, hi = rng.GetMin(), rng.GetMax(); diameter = min(float(hi[0]-lo[0]), float(hi[1]-lo[1]))
            if .10 <= diameter <= 3.:
                return "circle", (float((lo[0]+hi[0])/2), float((lo[1]+hi[1])/2), diameter/2)
        # The donor falls back to the physical TargetSign envelope when its torus
        # cannot be resolved; this is not a root-pose or nominal-coordinate proxy.
        rng = cache.ComputeWorldBound(sign).ComputeAlignedRange(); lo, hi = rng.GetMin(), rng.GetMax()
        sx, sy = float(hi[0] - lo[0]), float(hi[1] - lo[1])
        if .10 <= sx <= 3. and .10 <= sy <= 3.:
            return "box", (float(lo[0]), float(hi[0]), float(lo[1]), float(hi[1]))
        raise RuntimeError("VisNavi target region geometry is unavailable")

    def evaluate(self, scene: Any) -> dict[str, object]:
        try:
            import torch
            robot = scene["robot"]
            names = list(robot.body_names)
            required = ("left_ankle_pitch_link", "left_ankle_roll_link", "right_ankle_pitch_link", "right_ankle_roll_link")
            if not all(name in names for name in required):
                raise RuntimeError(f"VisNavi cannot resolve donor foot bodies; have {names}")
            positions = robot.data.body_link_pose_w[..., :3] if getattr(robot.data, "body_link_pose_w", None) is not None else robot.data.body_pos_w
            region = self._target_region()
            feet_inside = torch.stack([self._point_in_region(positions[:, names.index(name), :2], region) for name in required], dim=1).all(dim=1)
            root = robot.data.root_state_w
            quat = root[:, 3:7] / torch.linalg.vector_norm(root[:, 3:7], dim=1, keepdim=True).clamp_min(1.e-8)
            up_axis_z = 1. - 2. * (quat[:, 1] * quat[:, 1] + quat[:, 2] * quat[:, 2])
            upright = (root[:, 2] >= .45) & (up_axis_z >= .60)
            return {"status": "complete", "geometry_success": bool((feet_inside & upright).all().item())}
        except Exception as exc:
            return {"status": "error", "geometry_success": None, "error": f"{type(exc).__name__}: {exc}"}


def create_task_plugin(task: Mapping[str, Any], robot: Mapping[str, Any]) -> WarehouseNavigationTaskPlugin:
    physics = task["physics"]
    return WarehouseNavigationTaskPlugin(task, robot, float(physics["dt_s"]), int(physics["substeps_per_control_tick"]))
