"""Scene13-local passive native LocoManiLab lifecycle.

This module deliberately has no donor, MuJoCo, Torch, or renderer imports at
module import time.  ``construct_native_scene`` is the sole native boundary;
it constructs the donor-owned model/data pair and the adapter remains the only
physics stepper afterwards.
"""
from __future__ import annotations

from contextlib import contextmanager
import hashlib
import importlib.util
import json
from pathlib import Path
import random
import subprocess
from typing import Mapping

import numpy as np

from ..rendering import MuJoCoRenderOptions


_BODY29 = (
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
    "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
    "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint",
    "left_wrist_yaw_joint", "right_shoulder_pitch_joint", "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint", "right_elbow_joint", "right_wrist_roll_joint",
    "right_wrist_pitch_joint", "right_wrist_yaw_joint",
)
_HAND14 = (
    "left_hand_thumb_0_joint", "left_hand_thumb_1_joint", "left_hand_thumb_2_joint",
    "left_hand_middle_0_joint", "left_hand_middle_1_joint", "left_hand_index_0_joint",
    "left_hand_index_1_joint", "right_hand_thumb_0_joint", "right_hand_thumb_1_joint",
    "right_hand_thumb_2_joint", "right_hand_middle_0_joint", "right_hand_middle_1_joint",
    "right_hand_index_0_joint", "right_hand_index_1_joint",
)
_SELECTED14 = (
    "pelvis", "left_hip_roll_link", "left_knee_link", "left_ankle_roll_link",
    "right_hip_roll_link", "right_knee_link", "right_ankle_roll_link", "torso_link",
    "left_shoulder_roll_link", "left_elbow_link", "left_wrist_yaw_link",
    "right_shoulder_roll_link", "right_elbow_link", "right_wrist_yaw_link",
)
_HEAD_CAMERA = "head_camera"


def _uint64(value, label):
    if isinstance(value, bool) or not isinstance(value, int) or not 0 <= value <= 0xFFFFFFFFFFFFFFFF:
        raise ValueError(f"{label} must be a uint64")
    return int(value)


def _project_root(robot: Mapping) -> Path:
    root = Path(robot["project_root"]).resolve()
    if not (root / "third_party/humanoid_benchmark").is_dir():
        raise ValueError("Scene13 requires the fixed project humanoid_benchmark donor")
    return root


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


@contextmanager
def _legacy_rng(seed: int):
    """Give any donor legacy-RNG use an episode seed without leaking global state."""
    numpy_state, python_state = np.random.get_state(), random.getstate()
    legacy_seed = seed & 0xFFFFFFFF
    np.random.seed(legacy_seed)
    random.seed(legacy_seed)
    try:
        yield
    finally:
        np.random.set_state(numpy_state)
        random.setstate(python_state)


class LocoManiLabOpenFridgePlugin:
    """Own one native Scene13 environment without creating a donor controller."""

    physics_dt_s = 0.001
    substeps_per_control_tick = 20
    root_body_name = "pelvis"
    # RoboCasa remaps native Scene13 visuals to group 1 and collisions to group 0.
    render_options = MuJoCoRenderOptions(geom_groups=(0, 1, 1, 0, 0, 0))
    canonical_joint_names = _BODY29 + _HAND14
    canonical_body_names = _SELECTED14
    camera_name: str | None = None
    joint_name_map: dict[str, str]
    body_name_map: dict[str, str]
    actuator_names: dict[str, str]

    def __init__(self, task: Mapping, robot: Mapping):
        self.task, self.robot = task, robot
        config = task.get("plugin_config", {})
        if not isinstance(config, Mapping):
            raise TypeError("Scene13 plugin_config must be a mapping")
        for key in ("expected_donor_commit", "expected_assets_receipt_sha256", "native_asset_root"):
            value = config.get(key)
            if value is not None and (not isinstance(value, str) or not value):
                raise ValueError(f"Scene13 {key} must be a nonempty string when provided")
        self._root = _project_root(robot)
        physics = task["physics"]
        if (physics["dt_s"], physics["substeps_per_control_tick"], physics["control_dt_s"]) != (.001, 20, .02):
            raise ValueError("Scene13 requires 1 ms × 20 / 50 Hz stepping")
        donor_xml = self._root / "third_party/humanoid_benchmark/robosuite_src/robosuite/models/assets/robots/g1/robot.xml"
        if Path(robot["mjcf_path"]).resolve() != donor_xml.resolve():
            raise ValueError("Scene13 requires the selected fixed native G1 robot.xml")
        if robot["physical"]["self_collisions"] is not True:
            raise ValueError("Scene13 preserves native G1 self-collisions")
        self._preflight_provenance(config)
        if tuple(robot["body"]["joint_names"]) != _BODY29:
            raise ValueError("Scene13 requires the canonical ScaleBFM body29 joint order")
        hand_names = tuple(
            name for side in ("left", "right") for name in robot["hand"]["hands"][side]["joint_names"]
        )
        if len(hand_names) != 14 or len(set(hand_names)) != 14 or set(hand_names) != set(_HAND14):
            raise ValueError("Scene13 requires the exact independent Dex3 hand14 name set")
        native_environment_class = config.get("native_environment_class", "IThorKitchenOpenFridge")
        native_specs = {
            "IThorKitchenOpenFridge": "open_fridge",
            "IThorKitchenOpenDrawer": "open_drawer",
            "IThorKitchenOpenOven": "open_oven",
        }
        if native_environment_class not in native_specs:
            raise ValueError("Scene13 native_environment_class must select Fridge, Drawer, or Oven")
        self.plugin_config = dict(config)
        self._native_environment_class = native_environment_class
        self._native_spec_task = native_specs[native_environment_class]
        self._success_hold_seconds: float | None = None
        self._native_environment_type = None
        self._semantic_fixture_type = None
        self._env = None
        self._mj = None
        self._model = self._data = None
        self._closed = False
        self._success_started_at: float | None = None
        self._last_control_time: float | None = None
        self.joint_name_map = {}
        self.body_name_map = {}
        self.actuator_names = {}

    def _preflight_provenance(self, config: Mapping):
        donor = self._root / "third_party/humanoid_benchmark"
        revision = subprocess.run(
            ["git", "-C", str(donor), "rev-parse", "HEAD"],
            check=True, capture_output=True, text=True,
        ).stdout.strip()
        expected_revision = config.get("expected_donor_commit", "2f96b798aa85e32444db582f4ca9bfdefe79c7f3")
        if revision != expected_revision:
            raise ValueError(f"Scene13 donor revision mismatch: expected {expected_revision}, got {revision}")
        source_root = donor / "robocasa"
        required_source = source_root / "environments/ithor_kitchen/tasks/atomic/articulation.py"
        if not required_source.is_file():
            raise FileNotFoundError(f"Scene13 donor source is missing: {required_source}")
        installed_spec = importlib.util.find_spec("robocasa")
        if installed_spec is None or not installed_spec.submodule_search_locations:
            raise RuntimeError("Scene13 requires the installed isolated robocasa package")
        installed_root = Path(next(iter(installed_spec.submodule_search_locations))).resolve()
        if installed_root == source_root.resolve():
            raise RuntimeError("Scene13 must use the normal installed robocasa package, not the donor source path")
        installed_task_source = installed_root / "environments/ithor_kitchen/tasks/atomic/articulation.py"
        if not installed_task_source.is_file() or _sha256(installed_task_source) != _sha256(required_source):
            raise RuntimeError("installed Robocasa Scene13 lifecycle differs from the fixed donor source")
        installed_assets = installed_root / "models/assets"
        if not (installed_assets / "scenes/ithor/FloorPlan13_physics.xml").is_file():
            raise FileNotFoundError("installed Robocasa package lacks the Scene13 native asset layout")
        asset_root = self._root / "assets/locomanilab/scene13"
        requested_root = config.get("native_asset_root")
        if requested_root is not None and (self._root / requested_root).resolve() != asset_root:
            raise ValueError("Scene13 supports only the fixed project asset root; path overrides are forbidden")
        receipt = asset_root / "scene13_asset_provenance.json"
        if not receipt.is_file():
            raise FileNotFoundError(f"Scene13 asset provenance receipt is missing: {receipt}")
        actual_receipt = _sha256(receipt)
        expected_receipt = config.get("expected_assets_receipt_sha256")
        if expected_receipt is not None and actual_receipt != expected_receipt:
            raise ValueError("Scene13 asset provenance receipt SHA-256 mismatch")
        provenance = json.loads(receipt.read_text(encoding="utf-8"))
        if (not isinstance(provenance, Mapping)
                or provenance.get("task") != "IThorKitchenOpenFridge_scene13"
                or provenance.get("humanoid_benchmark", {}).get("revision") != revision):
            raise ValueError("Scene13 asset provenance does not bind the fixed donor/task")
        files = provenance.get("files")
        if not isinstance(files, list) or not files:
            raise ValueError("Scene13 asset provenance has no formal files")
        for entry in files:
            if not isinstance(entry, Mapping) or not isinstance(entry.get("path"), str) or not isinstance(entry.get("sha256"), str):
                raise ValueError("Scene13 asset provenance entry is incomplete")
            path = asset_root / entry["path"]
            if not path.is_file() or path.stat().st_size != entry["size_bytes"] or _sha256(path) != entry["sha256"]:
                raise ValueError(f"Scene13 formal asset is missing or changed: {path}")
            installed = installed_assets / entry["path"]
            if (not installed.is_file() or installed.stat().st_size != entry["size_bytes"]
                    or _sha256(installed) != entry["sha256"]):
                raise ValueError(f"installed Scene13 asset does not match fixed project receipt: {entry['path']}")
        for relative in ("scenes/ithor/FloorPlan13_physics.xml", "scenes/ithor_kitchen_task_specs.yaml"):
            installed = installed_assets / relative
            project_copy = asset_root / relative
            if not installed.is_file() or not project_copy.is_file() or _sha256(installed) != _sha256(project_copy):
                raise ValueError(f"installed Scene13 asset does not match fixed project receipt: {relative}")

    def construct_native_scene(self, mj):
        """Build Scene13 once and return the donor-owned raw MuJoCo pair.

        No control, action, or simulation step occurs here.  Donor ``forward``
        calls are retained for its native model/reference/reset lifecycle.
        """
        if self._closed:
            raise RuntimeError("Scene13 plugin is closed")
        if self._model is not None:
            return self._model, self._data
        if mj is None or not callable(getattr(mj, "mj_name2id", None)):
            raise TypeError("construct_native_scene requires the imported mujoco module")

        env = self._construct_environment()
        self._env, self._mj = env, mj
        try:
            env._load_model()
            robot = env.robots[0]
            from robosuite.models.base import MujocoXML
            if (robot.name != "G1FloatingBody" or robot.robot_model.__class__.__name__ != "G1FloatingBody"
                    or not isinstance(robot.robot_model, MujocoXML)):
                raise RuntimeError("Scene13 did not select the donor native G1FloatingBody MuJoCoXML")
            donor_xml = self._root / "third_party/humanoid_benchmark/robosuite_src/robosuite/models/assets/robots/g1/robot.xml"
            if Path(robot.robot_model.file).resolve() != donor_xml.resolve():
                raise RuntimeError("Scene13 G1 model XML differs from the fixed donor robot.xml")
            env._initialize_sim()
            raw_model, raw_data = env.sim.model._model, env.sim.data._data
            raw_model.opt.timestep = self.physics_dt_s
            self._model, self._data = raw_model, raw_data
            self._prepare_env_for_internal_reset(env)
            env._reset_internal()
            if float(raw_data.time) != 0.0:
                raise RuntimeError("native Scene13 construction unexpectedly advanced MuJoCo time")
            self._validate_native_task(env)
            self.validate_model(raw_model, mj)
            return raw_model, raw_data
        except Exception:
            self.close()
            raise

    def _construct_environment(self):
        from robocasa.environments.ithor_kitchen.tasks.atomic.articulation import (
            IThorKitchenOpenDrawer,
            IThorKitchenOpenFridge,
            IThorKitchenOpenOven,
        )
        from robosuite.robots.legged_robot import LeggedRobot
        from robosuite.models.bases.leg_base_model import LegBaseModel
        from robosuite.utils.buffers import DeltaBuffer, RingBuffer

        class PassiveLeggedRobot(LeggedRobot):
            """Source LeggedRobot reset minus only composite-controller operations."""

            @property
            def action_dim(self):
                return 0

            @property
            def action_limits(self):
                return np.empty(0), np.empty(0)

            def control(self, action, policy_step=False):
                raise RuntimeError("Scene13 passive robot has no donor controller; use MuJoCoAdapter only")

            def reset(self, deterministic=False, rng=None):
                if rng is None:
                    rng = np.random.default_rng()
                init_qpos = np.array(self.init_qpos)
                if not deterministic:
                    if self.initialization_noise["type"] == "gaussian":
                        noise = rng.standard_normal(len(self.init_qpos)) * self.initialization_noise["magnitude"]
                    elif self.initialization_noise["type"] == "uniform":
                        noise = rng.uniform(-1.0, 1.0, len(self.init_qpos)) * self.initialization_noise["magnitude"]
                    else:
                        raise ValueError("Error: Invalid noise type specified. Options are 'gaussian' or 'uniform'.")
                    init_qpos += noise
                self.sim.data.qpos[self._ref_joint_pos_indexes] = init_qpos
                if self.robot_model.init_base_qpos is not None:
                    self.sim.data.qpos[self._ref_base_joint_pos_indexes] = self.robot_model.init_base_qpos
                init_torso_qpos = self.init_torso_qpos
                if init_torso_qpos is None:
                    init_torso_qpos = self.robot_model.init_torso_qpos
                if init_torso_qpos is not None:
                    self.sim.data.qpos[self._ref_torso_joint_pos_indexes] = init_torso_qpos
                self.base_pos = self.sim.data.get_body_xpos(self.robot_model.root_body)
                self.base_ori = self.sim.data.get_body_xmat(self.robot_model.root_body).reshape((3, 3))
                self.recent_qpos = DeltaBuffer(dim=len(self.joint_indexes))
                self.recent_actions = DeltaBuffer(dim=self.action_dim)
                self.recent_torques = DeltaBuffer(dim=len(self.joint_indexes))
                for arm in self.arms:
                    if self.has_gripper[arm]:
                        if not deterministic:
                            self.sim.data.qpos[self._ref_gripper_joint_pos_indexes[arm]] = self.gripper[arm].init_qpos
                        self.gripper[arm].current_action = np.zeros(self.gripper[arm].dof)
                    self.recent_ee_forcetorques[arm] = DeltaBuffer(dim=6)
                    self.recent_ee_pose[arm] = DeltaBuffer(dim=7)
                    self.recent_ee_vel[arm] = DeltaBuffer(dim=6)
                    self.recent_ee_vel_buffer[arm] = RingBuffer(dim=6, length=10)
                    self.recent_ee_acc[arm] = DeltaBuffer(dim=6)
                if isinstance(self.robot_model.base, LegBaseModel):
                    self.sim.data.qpos[self._ref_legs_joint_pos_indexes] = self.robot_model.base.init_qpos

        native_environment = {
            "IThorKitchenOpenFridge": IThorKitchenOpenFridge,
            "IThorKitchenOpenDrawer": IThorKitchenOpenDrawer,
            "IThorKitchenOpenOven": IThorKitchenOpenOven,
        }[self._native_environment_class]

        class Scene13Environment(native_environment):
            def _load_robots(self):
                for index, (name, config) in enumerate(zip(self.robot_names, self.robot_configs)):
                    if name != "G1FloatingBody":
                        raise ValueError("Scene13 native plugin requires G1FloatingBody")
                    self.robots[index] = PassiveLeggedRobot(robot_type=name, idn=index, **config)
                    self.robots[index].load_model()

        self._native_environment_type = Scene13Environment
        from robocasa.models.scenes.thor_semantics import SemanticFixture
        self._semantic_fixture_type = SemanticFixture
        return Scene13Environment(
            robots="G1FloatingBody", scene_ids=13,
            control_freq=50, hard_reset=True, load_model_on_init=False,
            use_camera_obs=False, has_renderer=False, has_offscreen_renderer=False,
            camera_names="agentview",
        )

    def _validate_native_task(self, env):
        native_type = self._native_environment_type
        if native_type is None or not isinstance(env, native_type):
            raise RuntimeError("Scene13 constructed the wrong native environment type")
        if (getattr(env, "SPEC_TASK", None) != self._native_spec_task
                or getattr(env, "BEHAVIOR", None) != "open"
                or 13 not in tuple(getattr(env, "SUPPORTED_SCENE_IDS", ()) or ())
                or getattr(env, "scene_name", None) != "FloorPlan13"
                or getattr(env, "_articulation_task_spec_key", None) != ("FloorPlan13", self._native_spec_task)):
            raise RuntimeError("Scene13 native environment does not match the selected open task")
        fixture = getattr(env, "target_fixture", None)
        semantic_fixture = self._semantic_fixture_type
        if semantic_fixture is None or not isinstance(fixture, semantic_fixture):
            raise RuntimeError("Scene13 target fixture is not a SemanticFixture")
        spec = getattr(env, "articulation_task_spec", None)
        if not isinstance(spec, Mapping):
            raise RuntimeError("Scene13 native task did not load an articulation specification")
        expected_fixture = spec.get("target_fixture")
        expected_joint = spec.get("target_joint")
        semantic_joint = getattr(env, "target_semantic_joint", None)
        model_joint_names = getattr(getattr(env, "sim", None), "model", None)
        model_joint_names = getattr(model_joint_names, "joint_names", ())
        if (not isinstance(expected_fixture, str) or not expected_fixture
                or not isinstance(expected_joint, str) or not expected_joint
                or fixture.stable_id != expected_fixture
                or getattr(env, "target_joint", None) != expected_joint
                or getattr(semantic_joint, "name", None) != expected_joint
                or expected_joint not in model_joint_names):
            raise RuntimeError("Scene13 native fixture or target joint differs from its loaded specification")
        hold_seconds = spec.get("hold_seconds")
        if (isinstance(hold_seconds, bool) or not isinstance(hold_seconds, (int, float))
                or not np.isfinite(hold_seconds) or hold_seconds <= 0.0):
            raise ValueError("Scene13 native task hold_seconds must be finite and positive")
        self._success_hold_seconds = float(hold_seconds)

    @staticmethod
    def _prepare_env_for_internal_reset(env):
        # BaseEnv.reset normally installs these before its first _reset_internal.
        # We intentionally do not call reset(), because hard_reset would rebuild.
        from collections import OrderedDict
        env.viewer = None
        env.viewer_get_obs = None
        env._observables = OrderedDict()

    def _native_name(self, model, mj, kind: str, bare_name: str) -> str:
        prefix = self._env.robots[0].robot_model.naming_prefix
        native_name = f"{prefix}{bare_name}"
        enum = getattr(mj.mjtObj, kind)
        if int(mj.mj_name2id(model, enum, native_name)) < 0:
            raise ValueError(f"native Scene13 model is missing {kind} {native_name}")
        return native_name

    def _body_id(self, model, mj, name: str) -> int:
        body_id = int(mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, name))
        if body_id < 0:
            raise ValueError(f"native Scene13 model is missing body {name}")
        return body_id

    @staticmethod
    def _ancestor_chain(model, body_id: int) -> tuple[int, ...]:
        """Return ``body_id`` through the world body, rejecting malformed loops."""
        chain, seen = [], set()
        while body_id:
            if body_id in seen:
                raise ValueError("Scene13 native body hierarchy contains a cycle")
            seen.add(body_id)
            chain.append(body_id)
            body_id = int(model.body_parentid[body_id])
        return tuple(chain)

    @staticmethod
    def _body_has_joint(model, body_id: int) -> bool:
        return any(int(owner) == body_id for owner in model.jnt_bodyid)

    def _validate_pelvis_topology(self, model, mj) -> tuple[str, str]:
        """Resolve the physical pelvis separately from its freejoint holder."""
        robot_model = self._env.robots[0].robot_model
        support_name = robot_model.base.correct_naming("support")
        root_name = robot_model.root_body
        mount_name = "manipulator_mount"
        support_id = self._body_id(model, mj, support_name)
        root_id = self._body_id(model, mj, root_name)
        mount_id = self._body_id(model, mj, mount_name)
        if support_id == root_id:
            raise ValueError("Scene13 support must be below the freejoint holder")
        if int(model.body_parentid[mount_id]) != support_id:
            raise ValueError("Scene13 manipulator_mount must be a direct child of support")
        if self._body_has_joint(model, mount_id):
            raise ValueError("Scene13 manipulator_mount must be fixed")
        if not np.allclose(model.body_pos[mount_id], 0.0, rtol=0, atol=1e-12):
            raise ValueError("Scene13 manipulator_mount must be coincident with support")
        mount_quat = np.asarray(model.body_quat[mount_id], dtype=float)
        if not (np.allclose(mount_quat, (1.0, 0.0, 0.0, 0.0), rtol=0, atol=1e-12)
                or np.allclose(mount_quat, (-1.0, 0.0, 0.0, 0.0), rtol=0, atol=1e-12)):
            raise ValueError("Scene13 manipulator_mount must have identity local orientation")

        support_chain = self._ancestor_chain(model, support_id)
        if root_id not in support_chain:
            raise ValueError("Scene13 support is not descended from the freejoint holder")
        for body_id in support_chain[:support_chain.index(root_id)]:
            if self._body_has_joint(model, body_id):
                raise ValueError("Scene13 freejoint holder to support path must be fixed")

        free_type = int(mj.mjtJoint.mjJNT_FREE)
        free_joints = [joint for joint in range(int(model.njnt))
                       if int(model.jnt_type[joint]) == free_type]
        root_free_joints = [joint for joint in free_joints if int(model.jnt_bodyid[joint]) == root_id]
        if len(root_free_joints) != 1:
            raise ValueError("Scene13 freejoint holder must own exactly one free joint")
        root_subtree = {body_id for body_id in range(1, int(model.nbody))
                        if root_id in self._ancestor_chain(model, body_id)}
        if any(int(model.jnt_bodyid[joint]) in root_subtree for joint in free_joints if joint not in root_free_joints):
            raise ValueError("Scene13 robot subtree has an extra free joint")

        for bare_name in ("left_hip_pitch_link", "right_hip_pitch_link", "waist_yaw_link"):
            child_id = self._body_id(model, mj, self._native_name(model, mj, "mjOBJ_BODY", bare_name))
            if int(model.body_parentid[child_id]) != mount_id:
                raise ValueError(f"Scene13 physical pelvis anatomy parent mismatch: {bare_name}")
        return support_name, root_name

    def validate_model(self, model, mj):
        if self._model is not None and model is not self._model:
            raise ValueError("Scene13 validation requires the donor-owned native model")
        if self._data is not None and self._env.sim.data._data is not self._data:
            raise RuntimeError("Scene13 donor simulation data ownership changed")
        if not np.isclose(float(model.opt.timestep), self.physics_dt_s, rtol=0, atol=1e-12):
            raise ValueError("Scene13 native model timestep must be exactly 0.001 seconds")
        if self._env is None:
            raise RuntimeError("construct_native_scene must precede Scene13 model validation")
        self.joint_name_map = {
            name: self._native_name(model, mj, "mjOBJ_JOINT", name) for name in self.canonical_joint_names
        }
        self.actuator_names = {
            name: self._native_name(model, mj, "mjOBJ_ACTUATOR", name) for name in self.canonical_joint_names
        }
        self.body_name_map = {
            name: self._native_name(model, mj, "mjOBJ_BODY", name) for name in self.canonical_body_names
        }
        support_name, _root_name = self._validate_pelvis_topology(model, mj)
        self.body_name_map[self.root_body_name] = support_name
        self.camera_name = self._native_name(model, mj, "mjOBJ_CAMERA", _HEAD_CAMERA)
        if len(set(self.joint_name_map.values())) != len(self.canonical_joint_names):
            raise ValueError("Scene13 canonical joint map is not one-to-one")
        if len(set(self.body_name_map.values())) != len(self.canonical_body_names):
            raise ValueError("Scene13 canonical body map is not one-to-one")
        body_ids = [self._body_id(model, mj, name) for name in self.body_name_map.values()]
        if len(set(body_ids)) != len(self.canonical_body_names):
            raise ValueError("Scene13 canonical body IDs are not one-to-one")

    def randomize_episode(self, model, data, *, seed):
        seed = _uint64(seed, "Scene13 episode seed")
        if model is not self._model or data is not self._data:
            raise ValueError("Scene13 reset requires its original donor model/data pair")
        if float(data.time) != 0.0:
            raise RuntimeError("Scene13 existing-model reset requires adapter-reset time zero")
        self._env.rng = np.random.default_rng(seed)
        # `_reset_internal` preserves the donor geometry restore, calibration,
        # collision checks, placement, jitter, clearing, and ground snap.
        with _legacy_rng(seed):
            self._env._reset_internal()
        self._validate_native_task(self._env)
        if float(data.time) != 0.0:
            raise RuntimeError("Scene13 reset lifecycle must remain forward-only")
        self._success_started_at = None
        self._last_control_time = float(data.time)
        return seed

    def after_control_tick(self, model, data):
        if model is not self._model or data is not self._data:
            raise ValueError("Scene13 success hook requires its original donor model/data pair")
        now = float(data.time)
        if not np.isfinite(now):
            raise RuntimeError("Scene13 simulated time is nonfinite")
        last_control_time = getattr(self, "_last_control_time", None)
        if last_control_time is not None and now < last_control_time:
            raise RuntimeError("Scene13 simulated time moved backwards")
        self._last_control_time = now
        if self._env._raw_success():
            self._success_started_at = now if self._success_started_at is None else self._success_started_at
        else:
            self._success_started_at = None

    def evaluate(self, model, data):
        if model is not self._model or data is not self._data:
            return {"status": "error", "geometry_success": None, "error": "wrong native Scene13 model/data pair"}
        now = float(data.time)
        if not np.isfinite(now):
            return {"status": "error", "geometry_success": None, "error": "nonfinite native Scene13 time"}
        if not self._env._raw_success():
            self._success_started_at = None
            return {"status": "complete", "geometry_success": False}
        hold_seconds = self._success_hold_seconds
        if hold_seconds is None:
            return {"status": "error", "geometry_success": None, "error": "missing native Scene13 hold_seconds"}
        complete = self._success_started_at is not None and now - self._success_started_at >= hold_seconds - 1e-12
        return {"status": "complete", "geometry_success": bool(complete)}

    def close(self):
        if self._closed:
            return
        self._closed = True
        if self._env is not None:
            self._env.close()
        self._env = self._model = self._data = None


def create_task_plugin(task: Mapping, robot: Mapping):
    return LocoManiLabOpenFridgePlugin(task, robot)
