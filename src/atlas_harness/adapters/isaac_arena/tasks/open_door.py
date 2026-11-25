"""Official HumanoidArena OpenDoor live-profile adapter, loaded after AppLauncher.

The effective inference profile wraps the physical articulated door USD in AssetBaseCfg;
this adapter therefore uses a native articulation view solely to read live DOF state.
It never injects an ArticulationCfg or door controller.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from math import degrees
from typing import Any, Mapping

from .common import make_scene_cfg, make_sim_cfg, required_scene_assets

SOURCE_TASK_ID = "Isaac-Move-Open-Door-G129-Dex3-Wholebody"
TASK_ID = "Atlas-Move-Open-Door-G129-Revo2-v0"
_DONOR = "tasks/common_scene/base_scene_open_door.py; move_open_door_g1_29dof_dex3_wholebody/move_open_door_g1_29dof_dex3_hw_env_cfg.py"
_LEAF_RELATIVE_PATH = "E_leaf_2/RevoluteJoint_door001"
_HANDLE_RELATIVE_PATH = "E_handle_4/RevoluteJoint"


@dataclass
class OpenDoorTaskPlugin:
    task: Mapping[str, Any]
    robot: Mapping[str, Any]
    physics_dt_s: float
    substeps_per_control_tick: int
    _view: Any = field(default=None, init=False, repr=False)
    _handle_index: int | None = field(default=None, init=False)
    _leaf_index: int | None = field(default=None, init=False)
    _handle_reference: float | None = field(default=None, init=False)
    _leaf_reference: float | None = field(default=None, init=False)
    _leaf_defaults: dict[str, Any] | None = field(default=None, init=False)
    _live_leaf_defaults: dict[str, Any] | None = field(default=None, init=False, repr=False)
    _dc_leaf_defaults: dict[str, Any] | None = field(default=None, init=False, repr=False)
    _initial_joint_positions: Any = field(default=None, init=False, repr=False)
    _initial_joint_velocities: Any = field(default=None, init=False, repr=False)
    _unlocked: bool = field(default=False, init=False)

    def __post_init__(self) -> None:
        if self.physics_dt_s != .001 or self.substeps_per_control_tick != 20:
            raise ValueError("OpenDoor requires the effective 1 ms x 20 profile")
        if self.task.get("source_task_id") != SOURCE_TASK_ID:
            raise ValueError("OpenDoor source-task identity differs from its official donor")
        if self.task["scene"]["profile"] != "live_inference_asset_base":
            raise ValueError("OpenDoor must retain the effective AssetBase live-inference profile")

    def make_sim_cfg(self):
        return make_sim_cfg(self.task)

    def make_scene_cfg(self):
        from isaaclab.assets import AssetBaseCfg
        from isaaclab.sim.spawners.from_files.from_files_cfg import UsdFileCfg
        assets = required_scene_assets(self.task, ("room", "door"))
        scene = self.task["scene"]
        return make_scene_cfg(self.task, self.robot, {
            "room_walls": AssetBaseCfg(
                prim_path="/World/envs/env_.*/Room",
                init_state=AssetBaseCfg.InitialStateCfg(pos=(0., 0., 0.)),
                spawn=UsdFileCfg(usd_path=str(assets["room"])),
            ),
            # Deliberately AssetBase: the USD itself carries the physical articulated door.
            "door": AssetBaseCfg(
                prim_path="/World/envs/env_.*/Door",
                init_state=AssetBaseCfg.InitialStateCfg(
                    pos=tuple(scene["door_initial_position_m"]),
                    rot=tuple(scene["door_initial_quaternion_wxyz"]),
                ),
                spawn=UsdFileCfg(usd_path=str(assets["door"]), activate_contact_sensors=True),
            ),
        })

    def post_spawn(self) -> None:
        import omni.usd
        from pxr import Usd, UsdPhysics
        stage = omni.usd.get_context().get_stage()
        room = stage.GetPrimAtPath("/World/envs/env_0/Room")
        door = stage.GetPrimAtPath("/World/envs/env_0/Door")
        if not room or not room.IsValid() or not door or not door.IsValid():
            raise RuntimeError("OpenDoor room or physical door is missing after spawn")
        # Donor disables only overlapping room gate collision, not the door collision.
        for prim in Usd.PrimRange(room):
            if "/gate" not in prim.GetPath().pathString.lower():
                continue
            attr = prim.GetAttribute("physics:collisionEnabled")
            if attr and attr.IsValid():
                attr.Set(False)
        self._configure_joint_physics()

    def randomize_episode(self, scene: Any, *, seed: int) -> None:
        """Restore real initial physical door state and lock only at episode reset."""
        del scene, seed
        if self._view is None:
            self._bind_live_joint_view()
            self._initial_joint_positions = self._view.get_dof_positions().clone()
            self._initial_joint_velocities = self._view.get_dof_velocities().clone()
        elif self._initial_joint_positions is None or self._initial_joint_velocities is None:
            raise RuntimeError("OpenDoor lost its captured native initial joint state")
        import torch
        position_indices = torch.tensor([0], dtype=torch.int32, device=self._initial_joint_positions.device)
        velocity_indices = torch.tensor([0], dtype=torch.int32, device=self._initial_joint_velocities.device)
        self._view.set_dof_positions(self._initial_joint_positions, position_indices)
        self._view.set_dof_velocities(self._initial_joint_velocities, velocity_indices)
        self._handle_reference = None
        self._unlocked = False
        self._capture_and_lock()

    def after_control_tick(self, scene: Any) -> None:
        """50 Hz latch poll, after complete stepping; never advances physics or robot control."""
        del scene
        if self._unlocked:
            return
        if self._view is None or self._handle_index is None:
            raise RuntimeError("OpenDoor latch has no native physical handle joint view")
        handle_pos = self._read_joint(self._handle_index)
        if self._handle_reference is None:
            self._handle_reference = handle_pos
            return
        angle_deg = degrees(handle_pos - self._handle_reference)
        threshold = float(self.task["plugin_config"]["latch"]["handle_unlock_angle_deg"])
        if (threshold >= 0 and angle_deg >= threshold) or (threshold < 0 and angle_deg <= threshold):
            self._restore_leaf_drive()
            self._unlocked = True

    def evaluate(self, scene: Any) -> dict[str, object]:
        """Private strict donor evaluation: upright, unlocked, open, and passed frame."""
        try:
            import math
            import omni.usd
            from pxr import Usd, UsdGeom
            if self._view is None or self._leaf_index is None:
                raise RuntimeError("native physical door joint state is unavailable")
            root = scene["robot"].data.root_pos_w
            up = scene["robot"].data.root_quat_w
            if root.shape[0] != 1:
                raise RuntimeError("OpenDoor evaluation requires exactly one environment")
            stage = omni.usd.get_context().get_stage()
            door = stage.GetPrimAtPath("/World/envs/env_0/Door")
            if not door or not door.IsValid():
                raise RuntimeError("physical door root is unavailable")
            door_pos = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(door).ExtractTranslation()
            # Door initial orientation is fixed by the effective profile; derive yaw live from its world transform.
            matrix = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(door)
            yaw = math.atan2(float(matrix[1][0]), float(matrix[0][0]))
            dx, dy = float(root[0, 0]) - float(door_pos[0]), float(root[0, 1]) - float(door_pos[1])
            local_x, local_y = math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy
            cfg = self.task["internal_physical_success"]
            passed = abs(local_x) <= float(cfg["frame_half_width_m"]) and local_y > float(cfg["passing_forward_clearance_m"])
            upright_axis_z = 1.0 - 2.0 * (float(up[0, 1]) ** 2 + float(up[0, 2]) ** 2)
            upright = float(root[0, 2]) >= float(cfg["minimum_root_height_m"]) and upright_axis_z >= float(cfg["minimum_up_axis_z"])
            leaf = self._read_joint(self._leaf_index)
            if self._leaf_reference is None:
                raise RuntimeError("OpenDoor native leaf reference is unavailable")
            opened = abs(degrees(leaf - self._leaf_reference)) >= float(cfg["leaf_open_angle_deg"])
            return {"status": "complete", "geometry_success": self._strict_success(self._unlocked, opened, upright, passed)}
        except Exception as exc:
            return {"status": "error", "geometry_success": None, "error": f"{type(exc).__name__}: {exc}"}

    @staticmethod
    def _strict_success(unlocked: bool, opened: bool, upright: bool, passed: bool) -> bool:
        """Pure donor conjunction, separately fixture-tested without Isaac."""
        return bool(unlocked and opened and upright and passed)

    def _bind_live_joint_view(self) -> None:
        import isaaclab.sim as sim_utils
        from isaacsim.core.simulation_manager import SimulationManager
        from pxr import UsdPhysics
        prim = sim_utils.find_first_matching_prim("/World/envs/env_.*/Door")
        roots = [prim] if prim.HasAPI(UsdPhysics.ArticulationRootAPI) else sim_utils.get_all_matching_child_prims(prim.GetPath().pathString, lambda candidate: candidate.HasAPI(UsdPhysics.ArticulationRootAPI))
        if len(roots) != 1:
            raise RuntimeError(f"expected exactly one physical door articulation root, found {len(roots)}")
        expression = "/World/envs/env_.*/Door" + roots[0].GetPath().pathString[len(prim.GetPath().pathString):]
        self._view = SimulationManager.get_physics_sim_view().create_articulation_view(expression.replace(".*", "*"))
        names = [str(name) for name in self._view.shared_metatype.dof_names]
        self._leaf_index = self._joint_index(names, "RevoluteJoint_door001", _LEAF_RELATIVE_PATH)
        self._handle_index = self._joint_index(names, "RevoluteJoint", _HANDLE_RELATIVE_PATH)
        if self._leaf_index is None or self._handle_index is None:
            raise RuntimeError(f"OpenDoor physical joints missing: leaf={self._leaf_index}, handle={self._handle_index}, names={names}")

    @staticmethod
    def _joint_index(names: list[str], exact: str, suffix: str) -> int | None:
        return next((index for index, name in enumerate(names) if name == exact or name.endswith(suffix)), None)

    def _read_joint(self, index: int) -> float:
        try:
            return float(self._view.get_dof_positions()[0, index].item())
        except Exception as exc:
            raise RuntimeError(f"failed to read live physical door joint {index}: {exc}") from exc

    def _leaf_joint_prim(self):
        import omni.usd
        prim = omni.usd.get_context().get_stage().GetPrimAtPath(f"/World/envs/env_0/Door/{_LEAF_RELATIVE_PATH}")
        if not prim or not prim.IsValid():
            raise RuntimeError("physical door leaf joint prim is missing")
        return prim

    def _configure_joint_physics(self) -> None:
        """Port donor's physical leaf/handle setup without creating an articulation asset."""
        from pxr import PhysxSchema, UsdPhysics
        stage_leaf = self._leaf_joint_prim()
        handle = __import__("omni.usd", fromlist=["get_context"]).get_context().get_stage().GetPrimAtPath(
            "/World/envs/env_0/Door/E_handle_4/RevoluteJoint"
        )
        for joint, values in ((stage_leaf, (0., 0., 0.)), (handle, (5., .1, .001))):
            if not joint or not joint.IsValid():
                raise RuntimeError("OpenDoor required physical joint is missing")
            drive = UsdPhysics.DriveAPI.Get(joint, "angular")
            if not drive:
                drive = UsdPhysics.DriveAPI.Apply(joint, "angular")
            drive.GetTypeAttr().Set("force")
            drive.GetStiffnessAttr().Set(values[0])
            drive.GetDampingAttr().Set(values[1])
            drive.GetMaxForceAttr().Set(values[2])
        PhysxSchema.PhysxJointAPI.Apply(stage_leaf).GetJointFrictionAttr().Set(0.)
        PhysxSchema.PhysxJointAPI.Apply(handle).GetJointFrictionAttr().Set(2.)

    def _capture_and_lock(self) -> None:
        from pxr import PhysxSchema, UsdPhysics
        leaf = self._leaf_joint_prim()
        drive = UsdPhysics.DriveAPI.Get(leaf, "angular")
        if not drive:
            drive = UsdPhysics.DriveAPI.Apply(leaf, "angular")
        joint_api = PhysxSchema.PhysxJointAPI.Apply(leaf)
        if self._leaf_defaults is None:
            self._leaf_defaults = {"type": drive.GetTypeAttr().Get(), "stiffness": drive.GetStiffnessAttr().Get(), "damping": drive.GetDampingAttr().Get(), "max_force": drive.GetMaxForceAttr().Get(), "position": drive.GetTargetPositionAttr().Get(), "velocity": drive.GetTargetVelocityAttr().Get(), "friction": joint_api.GetJointFrictionAttr().Get()}
        lock = self.task["plugin_config"]["latch"]["leaf_lock"]
        drive.GetTypeAttr().Set(str(lock["drive_type"]))
        drive.GetStiffnessAttr().Set(float(lock["stiffness"]))
        drive.GetDampingAttr().Set(float(lock["damping"]))
        drive.GetMaxForceAttr().Set(float(lock["max_force"]))
        drive.GetTargetPositionAttr().Set(0.0)
        drive.GetTargetVelocityAttr().Set(0.0)
        joint_api.GetJointFrictionAttr().Set(float(lock["joint_friction"]))
        self._write_live_leaf_properties(float(lock["stiffness"]), float(lock["damping"]), float(lock["max_force"]), float(lock["joint_friction"]))
        self._write_dynamic_control_leaf_properties(lock)
        self._handle_reference = self._read_joint(self._handle_index) if self._handle_index is not None else None
        self._leaf_reference = self._read_joint(self._leaf_index) if self._leaf_index is not None else None

    def _restore_leaf_drive(self) -> None:
        from pxr import PhysxSchema, UsdPhysics
        if self._leaf_defaults is None:
            raise RuntimeError("OpenDoor leaf drive defaults were not captured")
        leaf = self._leaf_joint_prim()
        drive = UsdPhysics.DriveAPI.Get(leaf, "angular")
        joint_api = PhysxSchema.PhysxJointAPI.Apply(leaf)
        defaults = self._leaf_defaults
        drive.GetTypeAttr().Set(defaults["type"])
        drive.GetStiffnessAttr().Set(defaults["stiffness"])
        drive.GetDampingAttr().Set(defaults["damping"])
        drive.GetMaxForceAttr().Set(defaults["max_force"])
        drive.GetTargetPositionAttr().Set(defaults["position"])
        drive.GetTargetVelocityAttr().Set(defaults["velocity"])
        joint_api.GetJointFrictionAttr().Set(defaults["friction"])
        if self._live_leaf_defaults is None:
            raise RuntimeError("OpenDoor live leaf drive defaults were not captured")
        self._write_live_leaf_properties(**self._live_leaf_defaults)
        self._restore_dynamic_control_leaf_properties()

    def _write_live_leaf_properties(self, stiffness: float, damping: float, max_force: float, joint_friction: float) -> None:
        """Update the existing USD articulation's live tensor drives; never adds a controller."""
        if self._view is None or self._leaf_index is None:
            raise RuntimeError("OpenDoor live physical leaf view is unavailable")
        import torch
        if self._live_leaf_defaults is None:
            self._live_leaf_defaults = {
                "stiffness": float(self._view.get_dof_stiffnesses()[0, self._leaf_index]),
                "damping": float(self._view.get_dof_dampings()[0, self._leaf_index]),
                "max_force": float(self._view.get_dof_max_forces()[0, self._leaf_index]),
                "joint_friction": float(self._view.get_dof_friction_coefficients()[0, self._leaf_index]),
            }
        # Tensor setters require a complete environment row, but this lock belongs
        # only to the physical leaf DOF.  Preserve the handle and every other DOF.
        values = {
            "stiffness": self._view.get_dof_stiffnesses().clone(),
            "damping": self._view.get_dof_dampings().clone(),
            "max_force": self._view.get_dof_max_forces().clone(),
            "joint_friction": self._view.get_dof_friction_coefficients().clone(),
        }
        values["stiffness"][0, self._leaf_index] = stiffness
        values["damping"][0, self._leaf_index] = damping
        values["max_force"][0, self._leaf_index] = max_force
        values["joint_friction"][0, self._leaf_index] = joint_friction
        self._view.set_dof_stiffnesses(
            values["stiffness"], torch.tensor([0], dtype=torch.int32, device=values["stiffness"].device)
        )
        self._view.set_dof_dampings(
            values["damping"], torch.tensor([0], dtype=torch.int32, device=values["damping"].device)
        )
        self._view.set_dof_max_forces(
            values["max_force"], torch.tensor([0], dtype=torch.int32, device=values["max_force"].device)
        )
        self._view.set_dof_friction_coefficients(
            values["joint_friction"], torch.tensor([0], dtype=torch.int32, device=values["joint_friction"].device)
        )

    def _dynamic_control_leaf(self):
        """Resolve the installed native articulation/leaf DOF; no USD-angle substitute."""
        from omni.isaac.dynamic_control import _dynamic_control
        dc = _dynamic_control.acquire_dynamic_control_interface()
        invalid = _dynamic_control.INVALID_HANDLE
        for path in ("/World/envs/env_0/Door", "/World/envs/env_0/Door/E_bodyM1_1", "/World/envs/env_0/Door/E_leaf_2"):
            articulation = dc.get_articulation(path)
            if articulation == invalid:
                continue
            for index in range(int(dc.get_articulation_dof_count(articulation))):
                dof = dc.get_articulation_dof(articulation, index)
                if dof != invalid and (dc.get_dof_name(dof) == "RevoluteJoint_door001" or dc.get_dof_path(dof).endswith(_LEAF_RELATIVE_PATH)):
                    return dc, articulation, index
        raise RuntimeError("OpenDoor installed dynamic-control leaf DOF is unavailable")

    def _write_dynamic_control_leaf_properties(self, lock: Mapping[str, Any]) -> None:
        dc, articulation, index = self._dynamic_control_leaf()
        properties = dc.get_articulation_dof_properties(articulation)
        if properties is None:
            raise RuntimeError("OpenDoor dynamic-control leaf properties are unavailable")
        fields = set(properties.dtype.names or ())
        if self._dc_leaf_defaults is None:
            self._dc_leaf_defaults = {field: properties[index][field].item() if hasattr(properties[index][field], "item") else properties[index][field] for field in fields}
        if "driveMode" in fields:
            from omni.isaac.dynamic_control import _dynamic_control
            properties[index]["driveMode"] = _dynamic_control.DRIVE_FORCE
        for field, value in (("stiffness", lock["stiffness"]), ("damping", lock["damping"]), ("maxEffort", lock["max_force"]), ("max_force", lock["max_force"])):
            if field in fields:
                properties[index][field] = float(value)
        dc.set_articulation_dof_properties(articulation, properties)
        dc.wake_up_articulation(articulation)

    def _restore_dynamic_control_leaf_properties(self) -> None:
        if self._dc_leaf_defaults is None:
            raise RuntimeError("OpenDoor dynamic-control leaf defaults were not captured")
        dc, articulation, index = self._dynamic_control_leaf()
        properties = dc.get_articulation_dof_properties(articulation)
        if properties is None:
            raise RuntimeError("OpenDoor dynamic-control leaf properties are unavailable")
        for field, value in self._dc_leaf_defaults.items():
            properties[index][field] = value
        dc.set_articulation_dof_properties(articulation, properties)
        dc.wake_up_articulation(articulation)


def create_task_plugin(task: Mapping[str, Any], robot: Mapping[str, Any]) -> OpenDoorTaskPlugin:
    physics = task["physics"]
    return OpenDoorTaskPlugin(task, robot, float(physics["dt_s"]), int(physics["substeps_per_control_tick"]))
