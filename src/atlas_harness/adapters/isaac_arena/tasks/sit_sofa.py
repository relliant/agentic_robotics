"""Official HumanoidArena SitSofa scene adapter, loaded only after AppLauncher."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping

from .common import make_scene_cfg, make_sim_cfg, required_scene_assets

SOURCE_TASK_ID = "Isaac-Move-Sit-Sofa-G129-Dex3-Wholebody"
TASK_ID = "Atlas-Move-Sit-Sofa-G129-Revo2-v0"
_DONOR = "tasks/common_scene/base_scene_smalllivingroom_sitingsofa.py; common_env_config/livingroom_sitsofa_twist2.yaml"
_SIT_BODY_PREFERRED_NAMES = (
    "pelvis", "pelvis_contour_link", "imu_in_pelvis", "waist_yaw_link", "waist_roll_link",
    "waist_pitch_link", "torso_link", "left_hip_pitch_link", "right_hip_pitch_link",
    "left_hip_roll_link", "right_hip_roll_link", "left_hip_yaw_link", "right_hip_yaw_link",
)
_SOFA_SEAT_NAME_TOKENS = ("sofa_seat", "seatcushion", "l_seat", "r_seat")
_SOFA_OBJECT_NAME_TOKENS = ("sofa", "couch")


@dataclass
class SitSofaTaskPlugin:
    task: Mapping[str, Any]
    robot: Mapping[str, Any]
    physics_dt_s: float
    substeps_per_control_tick: int

    def __post_init__(self) -> None:
        if self.physics_dt_s != .001 or self.substeps_per_control_tick != 20:
            raise ValueError("SitSofa requires the effective 1 ms x 20 profile")
        if self.task.get("source_task_id") != SOURCE_TASK_ID:
            raise ValueError("SitSofa source-task identity differs from its official donor")

    def make_sim_cfg(self):
        return make_sim_cfg(self.task)

    def make_scene_cfg(self):
        import isaaclab.sim as sim_utils
        from isaaclab.assets import AssetBaseCfg, RigidObjectCfg
        from isaaclab.sim.spawners.from_files.from_files_cfg import UsdFileCfg
        assets = required_scene_assets(self.task, ("room", "carton"))
        scene = self.task["scene"]
        objects: dict[str, Any] = {
            "room_walls": AssetBaseCfg(prim_path="/World/envs/env_.*/Room", init_state=AssetBaseCfg.InitialStateCfg(pos=(0., 0., 0.)), spawn=UsdFileCfg(usd_path=str(assets["room"]))),
        }
        for name, spec in self.task["randomization"]["cartons"].items():
            objects[name] = RigidObjectCfg(
                prim_path=f"/World/envs/env_.*/{''.join(part.title() for part in name.split('_'))}",
                init_state=RigidObjectCfg.InitialStateCfg(pos=tuple(spec["initial_position_m"])),
                spawn=UsdFileCfg(usd_path=str(assets["carton"]), scale=tuple(scene["carton_scale"]), rigid_props=sim_utils.RigidBodyPropertiesCfg(rigid_body_enabled=True, kinematic_enabled=False, disable_gravity=False, retain_accelerations=False), mass_props=sim_utils.MassPropertiesCfg(mass=float(scene["carton_mass_kg"])), collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=True, contact_offset=.005, rest_offset=0.)),
            )
        return make_scene_cfg(self.task, self.robot, objects)

    def post_spawn(self) -> None:
        return None

    def randomize_episode(self, scene: Any, *, seed: int) -> None:
        import torch
        generator = torch.Generator(device="cpu").manual_seed(seed)
        for name, spec in self.task["randomization"]["cartons"].items():
            state = scene[name].data.default_root_state.clone()
            values = [float(lo) + (float(hi) - float(lo)) * float(torch.rand((), generator=generator)) for lo, hi in (spec[axis] for axis in ("x", "y", "z"))]
            state[:, :3] = torch.tensor(values, dtype=state.dtype, device=state.device)
            state[:, 7:13] = 0
            scene[name].write_root_state_to_sim(state)

    @staticmethod
    def _seat_success(positions: Any, forces: Any, lo: tuple[float, float, float], hi: tuple[float, float, float]) -> bool:
        """Pure donor .10/.35 m, 5 N and two-body fallback predicate."""
        import torch
        geometric = ((positions[:, 0] >= lo[0]) & (positions[:, 0] <= hi[0]) & (positions[:, 1] >= lo[1]) & (positions[:, 1] <= hi[1]) & (positions[:, 2] >= lo[2] - .10) & (positions[:, 2] <= hi[2] + .35))
        return bool(torch.any(geometric & (torch.linalg.vector_norm(forces, dim=-1) >= 5.)).item()) or int(torch.count_nonzero(geometric).item()) >= 2

    @staticmethod
    def _seat_body_ids(names: list[str]) -> list[int]:
        preferred = [names.index(name) for name in _SIT_BODY_PREFERRED_NAMES if name in names]
        if preferred:
            return preferred
        return [index for index, name in enumerate(names) if any(token in name.lower() for token in ("pelvis", "hip", "waist"))]

    @staticmethod
    def _seat_candidate_score(name_lower: str, path_lower: str) -> int:
        haystack = f"{name_lower} {path_lower}"
        score = 0
        if name_lower == "sofa_seat": score += 120
        if "sofa_seat" in haystack: score += 100
        if "seatcushion" in haystack: score += 80
        if name_lower in {"l_seat", "r_seat"}: score += 70
        if any(token in haystack for token in _SOFA_OBJECT_NAME_TOKENS): score += 40
        if "seat" in haystack: score += 15
        if "chair" in haystack: score -= 80
        return score

    @classmethod
    def _seat_bounds(cls, room: Any, cache: Any, prim_range: Any) -> tuple[float, float, float, float, float, float]:
        candidates = []
        for prim in prim_range(room):
            if prim is None or not prim.IsActive():
                continue
            name_lower, path_lower = prim.GetName().lower(), str(prim.GetPath()).lower()
            haystack = f"{name_lower} {path_lower}"
            if not (any(token in haystack for token in _SOFA_SEAT_NAME_TOKENS) or (any(token in haystack for token in _SOFA_OBJECT_NAME_TOKENS) and "seat" in haystack)):
                continue
            rng = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            lo, hi = rng.GetMin(), rng.GetMax()
            size_x, size_y, size_z = float(hi[0] - lo[0]), float(hi[1] - lo[1]), float(hi[2] - lo[2])
            if not (.20 <= size_x <= 4. and .20 <= size_y <= 4. and size_z > 0.):
                continue
            candidates.append((-cls._seat_candidate_score(name_lower, path_lower), -(size_x * size_y), (float(lo[0]), float(lo[1]), float(lo[2]), float(hi[0]), float(hi[1]), float(hi[2]))))
        if not candidates:
            raise RuntimeError("SitSofa seat geometry is unavailable; refusing configured-rectangle fallback")
        candidates.sort()
        return candidates[0][2]

    def evaluate(self, scene: Any) -> dict[str, object]:
        """Port the private donor seat geometry/contact test; missing data are unknown."""
        try:
            import torch
            import omni.usd
            from pxr import Usd, UsdGeom
            robot = scene["robot"]
            positions = robot.data.body_pos_w
            contacts = scene["contact_forces"].data.net_forces_w
            names = list(robot.body_names)
            body_ids = self._seat_body_ids(names)
            if not body_ids:
                raise RuntimeError("SitSofa cannot resolve seated pelvis/hip proxy bodies")
            stage = omni.usd.get_context().get_stage()
            room = stage.GetPrimAtPath("/World/envs/env_0/Room")
            if not room or not room.IsValid():
                raise RuntimeError("SitSofa room geometry is unavailable")
            cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy], True)
            bounds = self._seat_bounds(room, cache, Usd.PrimRange)
            lo, hi = bounds[:3], bounds[3:]
            result = torch.zeros(positions.shape[0], dtype=torch.bool, device=positions.device)
            for env_idx in range(positions.shape[0]):
                body = positions[env_idx, body_ids]
                result[env_idx] = self._seat_success(body, contacts[env_idx, body_ids], lo, hi)
            return {"status": "complete", "geometry_success": bool(result.all().item())}
        except Exception as exc:
            return {"status": "error", "geometry_success": None, "error": f"{type(exc).__name__}: {exc}"}


def create_task_plugin(task: Mapping[str, Any], robot: Mapping[str, Any]) -> SitSofaTaskPlugin:
    physics = task["physics"]
    return SitSofaTaskPlugin(task, robot, float(physics["dt_s"]), int(physics["substeps_per_control_tick"]))
