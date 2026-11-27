"""Original Arena box task over explicitly exported MuJoCo assets.

Object poses and source shelf bounds are used only by this private reset/evaluator.
They never enter robot observations or the model/learner context.
"""
from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
import re
from typing import Mapping
import zlib

import numpy as np

from atlas_harness.adapters.hands import initial_hand_targets


def _local_rng(episode_seed: int, record_name: str, env_index: int) -> np.random.Generator:
    """Match the original Arena per-record uint64 random stream exactly."""
    name_seed = zlib.crc32(record_name.encode("utf-8")) & 0xFFFFFFFF
    mixed = ((int(episode_seed) & 0xFFFFFFFFFFFFFFFF) ^ name_seed
             ^ ((env_index + 1) * 0x85EBCA77)) & 0xFFFFFFFFFFFFFFFF
    return np.random.default_rng(mixed)


def _sample_position(base: np.ndarray, spec: Mapping[str, object], rng) -> np.ndarray:
    """Match the original float32 world-position sampling and assignment."""
    result = np.asarray(base, dtype=np.float32).copy()
    for index, axis in enumerate(("x", "y", "z")):
        bounds = spec.get(axis)
        if bounds is not None:
            low, high = sorted(map(float, bounds))
            result[index] = rng.uniform(low, high) if high > low else low
    return result


def _apply_yaw(base_wxyz: np.ndarray, yaw: float) -> np.ndarray:
    """Match the original float32 left yaw composition."""
    base = np.asarray(base_wxyz, dtype=np.float64)
    norm = np.linalg.norm(base)
    base = base / norm if norm >= 1.0e-8 else np.array([1.0, 0.0, 0.0, 0.0])
    yaw_q = np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])
    w1, x1, y1, z1 = yaw_q
    w2, x2, y2, z2 = base
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                     w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2], dtype=np.float32)


def _finite_vector(value, size, label):
    result = np.asarray(value, dtype=float)
    if result.shape != (size,) or not np.all(np.isfinite(result)):
        raise ValueError(f"{label} must contain {size} finite values")
    return result


def _path(value, root):
    path = Path(value)
    return (root / path).resolve() if not path.is_absolute() else path.resolve()


def _sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


class BoxTransportTaskPlugin:
    physics_dt_s = .001
    substeps_per_control_tick = 20

    def __init__(self, task, robot):
        self.task, self.robot = task, robot
        root = Path(robot["project_root"])
        config = task["plugin_config"]
        self.scene_path = _path(config["scene_mjcf"], root)
        manifest_path = _path(config["asset_manifest"], root)
        for path in (self.scene_path, manifest_path, Path(robot["mjcf_path"])):
            if not path.is_file():
                raise FileNotFoundError(f"derived MuJoCo asset is missing: {path}")
        expected = config.get("asset_manifest_sha256")
        if not isinstance(expected, str) or expected != _sha256(manifest_path):
            raise ValueError("pin the actual exported asset_manifest_sha256 in the task before execution")
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        if not isinstance(manifest, Mapping) or manifest.get("schema_version") != 1:
            raise ValueError("unsupported Arena MuJoCo asset manifest")
        for section in ("camera", "shelf", "box", "robot"):
            if not isinstance(manifest.get(section), Mapping):
                raise ValueError(f"Arena MuJoCo asset manifest requires top-level {section} metadata")
        required_strings = {
            "camera": ("name",), "shelf": ("body_name",), "box": ("body_name", "freejoint"),
            "robot": ("mjcf", "freejoint", "root_body"),
        }
        for section, fields in required_strings.items():
            if any(not isinstance(manifest[section].get(field), str) or not manifest[section][field]
                   for field in fields):
                raise ValueError(f"Arena MuJoCo manifest {section} metadata is incomplete")
        if type(manifest["robot"].get("self_collisions")) is not bool or not isinstance(manifest["robot"].get("actuators"), Mapping):
            raise ValueError("Arena MuJoCo manifest requires self_collisions and actuator metadata")
        files = manifest.get("generated_files")
        if not isinstance(files, list) or not files:
            raise ValueError("manifest must identify the generated scene, robot and mesh files")
        seen = set()
        for entry in files:
            if not isinstance(entry, Mapping) or not isinstance(entry.get("path"), str):
                raise ValueError("generated asset manifest entries require path and sha256")
            if not isinstance(entry["sha256"], str) or not re.fullmatch(r"[0-9a-f]{64}", entry["sha256"]):
                raise ValueError("generated asset manifest hashes must be lowercase SHA-256 values")
            path = _path(entry["path"], manifest_path.parent)
            if path in seen or not path.is_file() or _sha256(path) != entry["sha256"]:
                raise ValueError(f"generated asset is missing, duplicated or changed: {path}")
            seen.add(path)
        if not {self.scene_path, Path(robot["mjcf_path"])} <= seen:
            raise ValueError("manifest does not bind the selected robot and scene")
        if _path(manifest["scene_mjcf"], manifest_path.parent) != self.scene_path:
            raise ValueError("scene selector differs from the exported manifest")
        if _path(manifest["robot"]["mjcf"], manifest_path.parent) != Path(robot["mjcf_path"]):
            raise ValueError("robot selector differs from the exported manifest")
        if manifest["robot"].get("self_collisions") != robot["physical"]["self_collisions"]:
            raise ValueError("robot collision profile differs from the exported model")
        self.manifest = manifest
        self.actuator_names = manifest["robot"]["actuators"]
        self.root_body_name = manifest["robot"]["root_body"]
        self.camera_name = manifest["camera"]["name"]
        self._validate_config()
        self._mj = None

    def _validate_config(self):
        physics = self.task["physics"]
        if (physics["dt_s"], physics["substeps_per_control_tick"], physics["control_dt_s"]) != (.001, 20, .02):
            raise ValueError("Arena MuJoCo task preserves 1 ms × 20 / 50 Hz stepping")
        if self.robot["hand"].get("controller") != "dex3":
            raise ValueError("this derived Arena scene requires the selected articulated Dex3 hands")
        self._robot_position = _finite_vector(self.task["robot"]["initial_position_m"], 3, "robot position")
        self._robot_quaternion = _finite_vector(self.task["robot"].get("initial_quaternion_wxyz", [1, 0, 0, 0]), 4, "robot quaternion")
        if not np.isclose(np.linalg.norm(self._robot_quaternion), 1, rtol=0, atol=1e-5):
            raise ValueError("initial root quaternion must be unit wxyz")
        self._box_position = _finite_vector(self.task["scene"]["box_initial_position_m"], 3, "box position")
        self._shelf_position = _finite_vector(self.task["scene"]["shelf_initial_position_m"], 3, "shelf position")
        for name in ("box", "shelf"):
            for axis in ("x", "y", "z", "yaw_rad"):
                _finite_vector(self.task["randomization"][name][axis], 2, f"{name}.{axis}")
        self._initial_joints = dict(self.robot["body"]["default_joint_pos"])
        self._initial_joints.update(initial_hand_targets(self.robot["hand"]))
        evaluation = self.task["internal_physical_success"]
        if evaluation["object"] != "box" or evaluation["outward_observation_exposes_object_ground_truth"] is not False:
            raise ValueError("box evaluation must remain simulator-private")
        for key in ("box_half_extent_m", "active_layer_offset_from_base_support_m", "bottom_height_tolerance_m"):
            value = evaluation[key]
            if isinstance(value, bool) or not np.isfinite(value) or value < 0:
                raise ValueError(f"invalid physical evaluator field: {key}")
        bounds = self.manifest["shelf"].get("support_prims")
        if not isinstance(bounds, list) or not bounds:
            raise ValueError("exported shelf source bounds are required; no fallback support geometry")
        self._shelf_corners = []
        for item in bounds:
            if not isinstance(item, Mapping) or "local_corners_xyz" not in item:
                raise ValueError("each shelf support prim must provide local_corners_xyz")
            corners = np.asarray(item["local_corners_xyz"], dtype=float)
            if corners.shape != (8, 3) or not np.all(np.isfinite(corners)):
                raise ValueError("shelf source bounds must have eight finite local XYZ corners")
            self._shelf_corners.append(corners)

    def validate_model(self, model, mj):
        self._mj = mj
        def named(kind, name):
            identifier = int(mj.mj_name2id(model, getattr(mj.mjtObj, kind), name))
            if identifier < 0:
                raise ValueError(f"exported model is missing {name}")
            return identifier
        robot = self.manifest["robot"]
        box = self.manifest["box"]
        self._root_joint = named("mjOBJ_JOINT", robot["freejoint"])
        self._box_joint = named("mjOBJ_JOINT", box["freejoint"])
        for joint in (self._root_joint, self._box_joint):
            if int(model.jnt_type[joint]) != int(mj.mjtJoint.mjJNT_FREE):
                raise ValueError("robot and box require separate free joints")
        if self._root_joint == self._box_joint:
            raise ValueError("robot and box cannot share a free joint")
        self._root_body = named("mjOBJ_BODY", robot["root_body"])
        self._box_body = named("mjOBJ_BODY", box["body_name"])
        self._shelf_body = named("mjOBJ_BODY", self.manifest["shelf"]["body_name"])
        self._shelf_mocap = int(model.body_mocapid[self._shelf_body])
        if (self._shelf_mocap < 0 or int(model.jnt_bodyid[self._box_joint]) != self._box_body
                or int(model.jnt_bodyid[self._root_joint]) != self._root_body):
            raise ValueError("shelf must be mocap and robot/box free joints must own their declared bodies")
        mass = float(self.task["scene"]["box_mass_kg"])
        if not np.isfinite(mass) or mass <= 0 or not np.isclose(model.body_mass[self._box_body], mass, rtol=0, atol=1e-9):
            raise ValueError("exported box mass differs from the original task")
        self._joint_addresses = {}
        for name in self._initial_joints:
            joint = named("mjOBJ_JOINT", name)
            if int(model.jnt_type[joint]) != int(mj.mjtJoint.mjJNT_HINGE):
                raise ValueError(f"expected a scalar robot hinge: {name}")
            self._joint_addresses[name] = int(model.jnt_qposadr[joint])
        self._box_quaternion = np.asarray(model.qpos0[int(model.jnt_qposadr[self._box_joint])+3:int(model.jnt_qposadr[self._box_joint])+7]).copy()
        self._shelf_quaternion = np.asarray(model.body_quat[self._shelf_body]).copy()

    def randomize_episode(self, model, data, *, seed):
        if self._mj is None:
            raise RuntimeError("validate_model must precede episode initialization")
        root = int(model.jnt_qposadr[self._root_joint])
        data.qpos[root:root+3] = self._robot_position
        data.qpos[root+3:root+7] = self._robot_quaternion
        for name, position in self._initial_joints.items():
            data.qpos[self._joint_addresses[name]] = position
        for name, base, quaternion in (("box", self._box_position, self._box_quaternion),
                                       ("shelf", self._shelf_position, self._shelf_quaternion)):
            spec = self.task["randomization"][name]
            rng = _local_rng(seed, name, 0)
            position = _sample_position(base, spec, rng)
            low, high = sorted(map(float, spec["yaw_rad"]))
            yaw = float(rng.uniform(low, high)) if high > low else low
            orientation = _apply_yaw(quaternion, yaw)
            if name == "box":
                address = int(model.jnt_qposadr[self._box_joint])
                data.qpos[address:address+3] = position
                data.qpos[address+3:address+7] = orientation
            else:
                data.mocap_pos[self._shelf_mocap] = position
                data.mocap_quat[self._shelf_mocap] = orientation
        data.qvel[:] = 0

    def evaluate(self, model, data):
        # Match the original evaluator's per-source-prim world-AABB computation,
        # including its base-support selection. This is not a contact/release test.
        try:
            pos = np.asarray(data.xipos[self._box_body], dtype=float)
            rotation = np.asarray(data.xmat[self._shelf_body], dtype=float).reshape(3, 3)
            origin = np.asarray(data.xpos[self._shelf_body], dtype=float)
            if not all(np.all(np.isfinite(v)) for v in (pos, rotation, origin)):
                raise ValueError("nonfinite private evaluator state")
            surfaces = []
            for corners in self._shelf_corners:
                world = corners @ rotation.T + origin
                low, high = world.min(axis=0), world.max(axis=0)
                if high[0] - low[0] >= .23 and high[1] - low[1] >= .23:
                    surfaces.append((*low[:2], *high[:2], high[2]))
            if not surfaces:
                raise ValueError("no shelf support geometry; refusing fallback GT geometry")
            containing = [z for x0, y0, x1, y1, z in surfaces if x0 <= pos[0] <= x1 and y0 <= pos[1] <= y1]
            result = False
            if containing:
                evaluation = self.task["internal_physical_success"]
                half = float(evaluation["box_half_extent_m"])
                target = min(containing) + float(evaluation["active_layer_offset_from_base_support_m"])
                result = any(x0 + half <= pos[0] <= x1 - half and y0 + half <= pos[1] <= y1 - half
                             and abs(pos[2] - half - target) <= float(evaluation["bottom_height_tolerance_m"])
                             for x0, y0, x1, y1, _ in surfaces)
            return {"status": "complete", "geometry_success": bool(result)}
        except Exception as exc:
            return {"status": "error", "geometry_success": None, "error": f"{type(exc).__name__}: {exc}"}


def create_task_plugin(task: Mapping, robot: Mapping):
    return BoxTransportTaskPlugin(task, robot)
