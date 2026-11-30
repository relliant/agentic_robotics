"""Explicit task-package loading; never imports simulation plugins or services."""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import re
from typing import Any, Mapping

import yaml

from atlas_harness.core.task_definition import TaskDefinition, TaskSpec, freeze, public_copy

BOX_ID = "Atlas-Move-PickPlace-Box-G129-Revo2-v0"
BOX_PLUGIN = "atlas_harness.adapters.isaac_arena.tasks.box_transport:create_task_plugin"


def _path(value, root):
    path = Path(value)
    return path.resolve() if path.is_absolute() else (root / path).resolve()


def _box_semantics() -> tuple[dict, dict]:
    predicates = {
        "box_follows_hands": ("The identified box follows the hands across observations.", ["box"]),
        "grip_present": ("The identified box is grasped by the robot.", ["box"]),
        "box_near_support": ("The box is near the identified destination support.", ["box", "shelf"]),
        "support_contact": ("The destination is supporting the box.", ["box", "shelf"]),
        "hands_retreated": ("The hands have retreated from the box.", ["box"]),
        "box_on_support": ("The box is on the destination support.", ["box", "shelf"]),
        "box_stable": ("The box remains stable over the observation sequence.", ["box"]),
        "object_released": ("The robot has released the box.", ["box"]),
        "carry_slip": ("The box is slipping during transport.", ["box"]),
    }
    semantics = {
        "entities": {"box": "the box on the table", "shelf": "the destination shelf"},
        "completion_phrase": "the box is supported on the shelf after release and hand retreat and remains stable",
        "objectives": ["Transport the box from the original table to the shelf.",
                       "Complete support, release, retreat, and stability observation; do not substitute a reach or lift."],
        "predicates": {key: {"description": description, "entities": entities}
                       for key, (description, entities) in predicates.items()},
        "outcomes": {"grasp": {}, "support": {}, "done": {}},
        "revision_fields": ["entities", "completion_phrase"],
    }
    execution = {
        "initial_stage": "OBSERVE", "initial_hand_stages": {"left": "open", "right": "open"},
        "default_attempt_kind": "pickup", "learning_attempt_kinds": ["pickup"],
        "attempt_outcomes": {"pickup": "grasp", "place": "done"}, "completion_outcome": "done",
        "profiles": {"tracking": {"adaptation": False}, "reach": {"adaptation": True},
                     "hold": {"adaptation": True}, "retreat": {"adaptation": False, "release_bias_ticks": 50}},
        "stage_profiles": {"BIMANUAL_REACH": "reach", "HOLD": "hold", "RETREAT": "retreat"},
        "phase_profiles": {"reach": "reach", "retreat": "retreat"},
        "auxiliary_holds": [{"suffix": "post_release_wait", "stage": "VERIFY_DONE"}],
    }
    return semantics, execution


def migrate_box_config(raw: Mapping) -> dict:
    """An explicit v1 box migration, not a fallback for arbitrary task files."""
    if raw.get("schema_version") != 1 or raw.get("id") != BOX_ID:
        raise ValueError("only the historical box task has a schema-v1 migration")
    result = dict(raw)
    result.pop("stages", None)
    result.pop("hand_stage", None)
    result["schema_version"] = 3
    result["root_plugin"] = BOX_PLUGIN
    result["revision"] = 1
    result["legacy_box"] = True
    result["semantics"], result["execution"] = _box_semantics()
    result["capabilities"] = {"body_dof": 29, "tcp_sides": ["left", "right"],
                              "hand_modes": {side: ["open", "preshape", "close", "carry", "release"]
                                             for side in ("left", "right")}}
    result["inputs"] = {
        "demo_manifest": "data/demos/humanoidarena/arena_box_twist2_1776605980780576.json",
        "reference_config": "configs/control/references.yaml",
        "source_references": {"arena_twist2_1776605980780576_measured":
                              "data/reference_motions/arena_twist2_1776605980780576_measured"},
    }
    # The launcher's explicit seed already determines randomization.
    result["randomization"] = {key: value for key, value in result.get("randomization", {}).items()
                               if key != "seed_source"}
    # These historical declarations never reached the scene/evaluator.
    result["scene"] = {key: value for key, value in result.get("scene", {}).items() if key != "box_size_m"}
    result["internal_physical_success"] = {
        key: value for key, value in result.get("internal_physical_success", {}).items() if key != "target"}
    return result


def _migrate_semantics_v2(raw: Mapping) -> dict:
    """Migrate only the retired v2 semantic fields into the v3 representation."""
    result = dict(raw)
    semantics = result.get("semantics")
    if not isinstance(semantics, Mapping):
        raise ValueError("task semantics must be a mapping")
    normalized = dict(semantics)
    outcomes = normalized.get("outcomes")
    if not isinstance(outcomes, Mapping):
        raise ValueError("task outcomes must be a mapping")
    retired_outcome_keys = {"required", "min_frames", "min_span_s", "stable_s", "stable_predicates",
                            "observation_requirement"}
    migrated_outcomes = {}
    for name, declaration in outcomes.items():
        if not isinstance(name, str) or not name.strip():
            raise ValueError("outcome IDs must be nonempty strings")
        if not isinstance(declaration, Mapping):
            raise ValueError("outcome declarations must be mappings")
        unknown = set(declaration) - retired_outcome_keys
        if unknown:
            raise ValueError(f"unsupported outcome declaration fields: {sorted(unknown)}")
        migrated_outcomes[name] = {}
    normalized["outcomes"] = migrated_outcomes
    normalized.pop("predicate_params", None)
    fields = normalized.get("revision_fields", ())
    if not isinstance(fields, (list, tuple)):
        raise ValueError("revision_fields must be a list")
    unknown_fields = set(fields) - {"entities", "completion_phrase", "predicate_params"}
    if unknown_fields:
        raise ValueError(f"unsupported revision fields: {sorted(unknown_fields)}")
    normalized["revision_fields"] = [field for field in fields if field != "predicate_params"]
    result["semantics"] = normalized
    result["schema_version"] = 3
    return result


@dataclass(frozen=True)
class TaskPackage:
    definition: TaskDefinition
    config_path: Path
    simulation_config: Mapping[str, Any]
    source_references: Mapping[str, Path]
    reference_config: Path | None
    manifest: Path | None
    robot_config_path: Path | None = None
    execution_config: Mapping[str, Any] | None = None
    execution_config_path: Path | None = None

    @property
    def simulator_backend(self) -> str:
        """Selected simulator without importing its native implementation."""
        if self.execution_config is not None:
            return self.execution_config["backend"]
        return self.simulation_config.get("simulator_backend", "isaac")

    def inspect(self) -> dict:
        paths = {}
        if self.reference_config is not None:
            paths["reference_config"] = self.reference_config
        if self.manifest is not None:
            paths["demo_manifest"] = self.manifest
        for name, stem in self.source_references.items():
            for suffix in (".npz", ".json"):
                paths[f"source:{name}{suffix}"] = stem.with_suffix(suffix)
        simulation = self.simulation_config
        if self.robot_config_path is not None:
            paths["robot_profile"] = self.robot_config_path
        for key in ("usd", "mjcf", "body_config", "hand_config", "urdf"):
            if key in simulation.get("robot", {}):
                paths[f"robot_{key}"] = Path(simulation["robot"][key])
        if self.execution_config_path is not None:
            paths["execution_config"] = self.execution_config_path
        if self.execution_config is not None:
            for key in ("body_config", "hand_config", "tracker_config"):
                if key in self.execution_config:
                    paths[f"execution_{key}"] = Path(self.execution_config[key])
        for name, value in simulation.get("required_assets", {}).items():
            paths[f"asset:{name}"] = Path(value)
        return {"task": self.definition.public_context(), "config_path": str(self.config_path),
                "simulator_backend": self.simulator_backend,
                "plugin": simulation.get("root_plugin"),
                "compile_mode": "sparse_semantic" if self.definition.control_mode in {1, 2} else ("demo" if self.manifest else "reference_only"),
                "reference_inputs": "unused for sparse control mode" if self.definition.control_mode in {1, 2} else "required",
                "paths": {name: {"path": str(path), "exists": path.is_file()} for name, path in paths.items()},
                "readiness": "presence/schema only; no plugin import, inference or physical validation"}


def load_execution_config(path: str | Path, *, project_root: str | Path) -> tuple[Path, dict]:
    """Load an execution selection without importing a backend or opening devices."""
    root = Path(project_root).resolve()
    config_path = _path(path, root)
    raw = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    if not isinstance(raw, Mapping):
        raise ValueError("execution configuration must be a mapping")
    config = dict(raw)
    backend = config.get("backend")
    if backend not in {"isaac", "mujoco", "g1_edu_real"}:
        raise ValueError("execution backend must be isaac, mujoco, or g1_edu_real")
    if backend == "g1_edu_real":
        height = config.setdefault("standing_height_m", 0.76)
        if isinstance(height, bool) or not isinstance(height, (int, float)) or not math.isfinite(height) or height <= 0:
            raise ValueError("standing_height_m must be finite and positive")
        policy = config.get("policy_inference")
        if policy is not None and (not isinstance(policy, Mapping) or set(policy) != {"backend", "engine"}
                                   or policy["backend"] != "tensorrt" or not isinstance(policy["engine"], str)
                                   or not policy["engine"].strip()):
            raise ValueError("policy_inference requires backend=tensorrt and a nonempty engine path")
        for key in ("body_config", "hand_config", "tracker_config"):
            if not isinstance(config.get(key), str) or not config[key].strip():
                raise ValueError(f"execution configuration requires {key}")
            config[key] = str(_path(config[key], root))
        for key in ("body_transport", "hand_transport", "camera", "odom"):
            if not isinstance(config.get(key), Mapping):
                raise ValueError(f"execution configuration requires {key} mapping")
        config["camera"] = dict(config["camera"])
        config["body_transport"] = dict(config["body_transport"])
        config["odom"] = dict(config["odom"])
        import warnings
        for section, fields in (("body_transport", ("send_hz", "command_timeout_s", "state_timeout_s", "startup_timeout_s")),
                                ("odom", ("timeout_s", "max_skew_s"))):
            for field in fields:
                if field in config[section]:
                    warnings.warn(f"{section}.{field} is deprecated and ignored", UserWarning, stacklevel=2)
                    config[section].pop(field)
        config["camera"].setdefault("intrinsics", None)
        config["camera"].setdefault("extrinsics", None)
        config["odom"].setdefault("velocity_frame", None)
        if config["odom"].get("velocity_frame") not in (None, "body", "world", "odom_yaw"):
            raise ValueError("odom.velocity_frame must be body, world, odom_yaw, or null")
        if type(config["odom"].get("frames_aligned")) is not bool:
            raise ValueError("odom.frames_aligned must be boolean")
        if config["odom"].get("velocity_frame") == "odom_yaw":
            if config["odom"].get("vertical_velocity") not in ("odom_world_z", "odom_body_xyz"):
                raise ValueError("odom.vertical_velocity must specify odom_world_z or odom_body_xyz")
            yaw = config["odom"].get("odom_to_imu_yaw_rad")
            if yaw is not None and (isinstance(yaw, bool) or not isinstance(yaw, (int, float)) or not math.isfinite(yaw)):
                raise ValueError("odom.odom_to_imu_yaw_rad must be finite or null")
        for field in ("command_bind", "feedback_endpoint"):
            if not isinstance(config["hand_transport"].get(field), str) or not config["hand_transport"][field].strip():
                raise ValueError(f"hand_transport.{field} must be nonempty")
        if type(config["hand_transport"].get("lease_ms")) is not int or config["hand_transport"]["lease_ms"] != 200:
            raise ValueError("hand_transport.lease_ms must be 200")
        for field in ("endpoint", "rgb_key", "depth_key"):
            if not isinstance(config["camera"].get(field), str) or not config["camera"][field].strip():
                raise ValueError(f"camera.{field} must be nonempty")
        if not isinstance(config["odom"].get("topic"), str) or not config["odom"]["topic"].strip():
            raise ValueError("odom.topic must be nonempty")
        intrinsics = config["camera"].get("intrinsics")
        if intrinsics is not None:
            if (not isinstance(intrinsics, (list, tuple)) or len(intrinsics) != 3 or
                any(not isinstance(row, (list, tuple)) or len(row) != 3 or
                    any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                        for v in row) for row in intrinsics)):
                raise ValueError("camera.intrinsics must be a finite 3x3 matrix")
            if intrinsics[0][0] <= 0 or intrinsics[1][1] <= 0 or list(intrinsics[2]) != [0, 0, 1]:
                raise ValueError("camera.intrinsics must have positive focal lengths and homogeneous final row")
        extrinsics = config["camera"].get("extrinsics")
        if extrinsics is not None:
            if not isinstance(extrinsics, Mapping) or set(extrinsics) != {"parent_link", "position_m", "quaternion_wxyz"}:
                raise ValueError("camera.extrinsics requires parent_link, position_m, quaternion_wxyz")
            if not isinstance(extrinsics["parent_link"], str) or not extrinsics["parent_link"].strip():
                raise ValueError("camera.extrinsics.parent_link must be nonempty")
            for field, size in (("position_m", 3), ("quaternion_wxyz", 4)):
                value = extrinsics[field]
                if (not isinstance(value, (tuple, list)) or len(value) != size or
                    any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in value)):
                    raise ValueError(f"camera.extrinsics.{field} must contain {size} finite numbers")
            if not math.isclose(math.hypot(*extrinsics["quaternion_wxyz"]), 1.0, rel_tol=0, abs_tol=1e-5):
                raise ValueError("camera.extrinsics.quaternion_wxyz must be a unit quaternion")
        if not isinstance(config.get("network_interface"), str) or not config["network_interface"].strip():
            raise ValueError("execution configuration requires network_interface")
        if type(config.get("dds_domain_id")) is not int or config["dds_domain_id"] < 0:
            raise ValueError("dds_domain_id must be a nonnegative integer")
        if type(config.get("online_updates", False)) is not bool:
            raise ValueError("online_updates must be boolean")
        config.setdefault("online_updates", False)
    return config_path, config


def load_task_package(path: str | Path, *, project_root: str | Path,
                      manifest: str | Path | None = None,
                      source_references: Mapping[str, str | Path] | None = None,
                      reference_config: str | Path | None = None,
                      robot_config: str | Path | None = None,
                      control_mode: int | None = None,
                      execution_config: str | Path | None = None) -> TaskPackage:
    root = Path(project_root).resolve()
    config_path = _path(path, root)
    raw = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    if not isinstance(raw, Mapping):
        raise ValueError("task configuration must be a mapping")
    if raw.get("schema_version") == 1:
        raw = migrate_box_config(raw)
    if raw.get("schema_version") == 2:
        raw = _migrate_semantics_v2(raw)
    elif raw.get("schema_version") not in {3, 4}:
        raise ValueError("unsupported task schema version")
    v4 = raw["schema_version"] == 4
    selected_execution = execution_config if execution_config is not None else (raw.get("execution_config") if v4 else None)
    execution_path, execution_settings = (load_execution_config(selected_execution, project_root=root)
                                          if selected_execution is not None else (None, None))
    if v4 and execution_settings is None:
        raise ValueError("schema v4 requires an execution_config reference or override")
    allowed = {"schema_version", "id", "source_task_id", "dataset_alias", "instruction", "revision",
               "root_plugin", "legacy_box", "semantics", "execution", "capabilities", "inputs",
               "arena_asset_root", "required_assets", "robot", "physics", "scene", "randomization",
               "camera", "internal_physical_success", "plugin_config", "control_mode", "simulator_backend"}
    if v4:
        allowed = {"schema_version", "id", "source_task_id", "dataset_alias", "instruction", "revision",
                   "semantics", "execution", "capabilities", "inputs", "control_mode", "execution_config"}
    if set(raw) - allowed:
        raise ValueError(f"unknown task fields: {sorted(set(raw) - allowed)}")
    task_backend = raw.get("simulator_backend", "isaac")
    backend = execution_settings["backend"] if execution_settings is not None else task_backend
    if not v4 and (task_backend not in {"isaac", "mujoco"} or backend != task_backend):
        raise ValueError("execution backend must match the task simulator_backend")
    if v4 and backend != "g1_edu_real":
        raise ValueError("schema v4 currently requires g1_edu_real execution")
    plugin = raw.get("root_plugin")
    if not v4 and (not isinstance(plugin, str) or not re.fullmatch(r"[A-Za-z_]\w*(?:\.[A-Za-z_]\w*)*:[A-Za-z_]\w*", plugin)):
        raise ValueError("root_plugin must be an explicit trusted module:function")
    if type(raw.get("revision")) is not int or raw["revision"] < 1:
        raise ValueError("task revision must be positive")
    declared_mode = raw.get("control_mode", 7)
    if type(declared_mode) is not int or declared_mode not in {1, 2, 7}:
        raise ValueError("task control_mode must be one of integer 1, 2, or 7")
    actual_mode = declared_mode if control_mode is None else control_mode
    if type(actual_mode) is not int or actual_mode not in {1, 2, 7}:
        raise ValueError("control_mode must be one of integer 1, 2, or 7")
    caps = raw.get("capabilities", {})
    if not isinstance(caps, Mapping) or set(caps) != {"body_dof", "tcp_sides", "hand_modes"}:
        raise ValueError("capabilities must declare body_dof, tcp_sides and hand_modes")
    if caps["body_dof"] != 29 or caps["tcp_sides"] != ["left", "right"]:
        raise ValueError("current execution supports body29 and left/right TCPs")
    inputs = raw.get("inputs", {})
    if not isinstance(inputs, Mapping) or set(inputs) - {"demo_manifest", "source_references", "reference_config"}:
        raise ValueError("unsupported task input binding")
    sparse = actual_mode in {1, 2}
    if sparse:
        # Sparse modes have no prerecorded body reference or catalog dependency.  An
        # explicitly supplied demo remains optional authorized semantic media only.
        if source_references is not None or reference_config is not None:
            raise ValueError("sparse control modes do not accept source references or a reference catalog")
        sources, catalog = {}, None
        demo = None if manifest is None else _path(manifest, root)
    else:
        resolved_sources = source_references if source_references is not None else inputs.get("source_references", {})
        if not isinstance(resolved_sources, Mapping) or not resolved_sources:
            raise ValueError("task requires explicit source references")
        sources = {name: _path(value, root) for name, value in resolved_sources.items()}
        if any(not isinstance(name, str) or not name.strip() for name in sources):
            raise ValueError("source IDs must be nonempty")
        demo = manifest if manifest is not None else inputs.get("demo_manifest")
        demo = None if demo is None else _path(demo, root)
        catalog = reference_config if reference_config is not None else inputs.get("reference_config")
        if catalog is None:
            raise ValueError("task requires an explicit initial reference catalog")
        catalog = _path(catalog, root)
    resolved = dict(raw)
    resolved.pop("control_mode", None)
    if actual_mode != 7:
        resolved["control_mode"] = actual_mode
    resolved["inputs"] = {"demo_manifest": None if demo is None else str(demo),
                          "source_references": {key: str(value) for key, value in sources.items()},
                          "reference_config": None if catalog is None else str(catalog)}
    robot = dict(raw.get("robot", {}))
    robot_profile_path = None
    if v4:
        if robot_config is not None:
            raise ValueError("schema v4 selects robot hardware through execution_config")
        robot = {"body_config": execution_settings["body_config"],
                 "hand_config": execution_settings["hand_config"], "asset_source": "g1_edu_real"}
    else:
        # An explicit profile replaces only hardware selection. Task-owned placement stays
        # with the task config, so one scene can select either compatible whole robot.
        if robot_config is not None:
            robot_profile_path = _path(robot_config, root)
            profile = yaml.safe_load(robot_profile_path.read_text(encoding="utf-8"))
            isaac_profile_required = {"schema_version", "robot_id", "body_config", "hand_config", "asset_source", "usd", "physical"}
            mujoco_profile_required = {"schema_version", "simulator_backend", "robot_id", "body_config", "hand_config", "asset_source", "mjcf", "physical"}
            if not isinstance(profile, Mapping):
                raise ValueError("robot profile must be a mapping")
            profile_backend = profile.get("simulator_backend", "isaac")
            if profile_backend not in {"isaac", "mujoco"} or profile_backend != backend:
                raise ValueError("robot profile simulator_backend must match the task backend")
            required = mujoco_profile_required if profile_backend == "mujoco" else isaac_profile_required
            optional = set() if profile_backend == "mujoco" else {"urdf"}
            if not required <= set(profile) or set(profile) - required - optional:
                fields = "simulator_backend, robot_id, body_config, hand_config, asset_source, mjcf, physical" if profile_backend == "mujoco" else "robot_id, body_config, hand_config, asset_source, usd, physical"
                raise ValueError(f"robot profile must declare schema_version, {fields}")
            if profile["schema_version"] != 1 or not isinstance(profile["robot_id"], str) or not profile["robot_id"].strip():
                raise ValueError("robot profile requires schema_version 1 and a nonempty robot_id")
            physical = profile["physical"]
            physical_fields = {"self_collisions"}
            if profile_backend == "mujoco":
                physical_fields.add("native_joint_dynamics")
            if (not isinstance(physical, Mapping) or set(physical) - physical_fields
                    or type(physical.get("self_collisions")) is not bool
                    or ("native_joint_dynamics" in physical
                        and not isinstance(physical["native_joint_dynamics"], Mapping))):
                raise ValueError("robot profile requires boolean self_collisions and optional MuJoCo native_joint_dynamics")
            hardware_keys = ("body_config", "hand_config", "asset_source", "mjcf") if profile_backend == "mujoco" else ("body_config", "hand_config", "asset_source", "usd")
            profile_hardware = {key: profile[key] for key in hardware_keys}
            if "urdf" in profile:
                profile_hardware["urdf"] = profile["urdf"]
            robot = {**{key: value for key, value in robot.items() if key in ("initial_position_m", "initial_quaternion_wxyz")},
                     **profile_hardware, "robot_id": profile["robot_id"], "physical": dict(profile["physical"])}
        allowed_robot = {"body_config", "hand_config", "asset_source", "usd", "mjcf", "urdf", "initial_position_m",
                         "initial_quaternion_wxyz", "robot_id", "physical"}
        if set(robot) - allowed_robot:
            raise ValueError("unsupported robot configuration field")
        if "initial_quaternion_wxyz" in robot:
            quaternion = robot["initial_quaternion_wxyz"]
            if (not isinstance(quaternion, (list, tuple)) or len(quaternion) != 4
                    or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                           for v in quaternion)
                    or not math.isclose(math.hypot(*quaternion), 1.0, rel_tol=0, abs_tol=1e-5)):
                raise ValueError("robot.initial_quaternion_wxyz must be a finite unit wxyz quaternion")
        asset_path_key = "mjcf" if backend == "mujoco" else "usd"
        for name in ("body_config", "hand_config", asset_path_key):
            if not isinstance(robot.get(name), str) or not robot[name].strip():
                raise ValueError(f"robot requires an explicit {name} path")
            robot[name] = str(_path(robot[name], root))
        forbidden_path_key = "usd" if backend == "mujoco" else "mjcf"
        if forbidden_path_key in robot:
            raise ValueError(f"{backend} robot configuration must not declare {forbidden_path_key}")
        allowed_sources = {"mjcf"} if backend == "mujoco" else {"urdf", "scaletrack_revo2", "scaletrack_dex3"}
        if robot.get("asset_source") not in allowed_sources:
            raise ValueError(f"{backend} robot requires a supported explicit asset_source")
        if backend == "mujoco" and robot["asset_source"] != "mjcf":
            raise ValueError("mujoco robot asset_source must be mjcf")
        if robot["asset_source"] == "urdf" and not robot.get("urdf"):
            raise ValueError("URDF asset source requires robot.urdf")
        if robot.get("urdf"):
            robot["urdf"] = str(_path(robot["urdf"], root))
    resolved["robot"] = robot
    asset_root = _path(raw.get("arena_asset_root", "."), root)
    resolved["arena_asset_root"] = str(asset_root)
    resolved["required_assets"] = {key: str(_path(value, asset_root))
                                    for key, value in raw.get("required_assets", {}).items()}
    # Bind referenced controller configurations without loading Torch/Isaac.
    controller_metadata = {}
    for key in ("body_config", "hand_config"):
        config = Path(robot[key])
        controller_metadata[key] = hashlib.sha256(config.read_bytes()).hexdigest() if config.is_file() else None
    # The schema-v3 normalized definition and any explicit profile participate in the digest.
    digest_payload = {"definition": resolved, "controllers": controller_metadata}
    if robot_profile_path is not None:
        digest_payload["robot_profile"] = yaml.safe_load(robot_profile_path.read_text(encoding="utf-8"))
    if v4:
        digest_payload["execution_config"] = execution_settings
        tracker = Path(execution_settings["tracker_config"])
        controller_metadata["tracker_config"] = hashlib.sha256(tracker.read_bytes()).hexdigest() if tracker.is_file() else None
    canonical = json.dumps(digest_payload,
                           sort_keys=True, separators=(",", ":"), allow_nan=False)
    digest = hashlib.sha256(canonical.encode()).hexdigest()
    semantics = raw.get("semantics", {})
    if not isinstance(semantics, Mapping) or set(semantics) - {
            "entities", "completion_phrase", "predicates", "outcomes", "revision_fields", "objectives"}:
        raise ValueError("unsupported task semantics")
    spec = TaskSpec(raw["id"], digest, semantics["entities"], semantics["completion_phrase"],
                    semantics["predicates"], semantics["outcomes"],
                    tuple(semantics.get("revision_fields", ())))
    robot_context = {}
    # Sparse mode prompts must expose the selected TCP convention even when the
    # task uses its own robot selection rather than an explicit robot profile.
    # Keep mode 7's historical public shape byte-for-byte unchanged.
    if robot_profile_path is not None or sparse:
        # Hand descriptions are derived by the selected controller factory and contain
        # no paths or simulator-only scene configuration.
        from atlas_harness.adapters.hands import public_hand_context, validate_hand_config
        hand = yaml.safe_load(Path(robot["hand_config"]).read_text(encoding="utf-8"))
        validate_hand_config(hand)
        robot_context = {"asset_source": robot["asset_source"], "hands": public_hand_context(hand)}
        if robot.get("robot_id") is not None:
            robot_context["robot_id"] = robot["robot_id"]
        if "physical" in robot:
            robot_context["physical"] = public_copy(robot["physical"])
        if robot_profile_path is not None and "robot_id" not in robot_context:
            raise ValueError("explicit robot profile must provide robot_id")
        if sparse:
            robot_context["world_target_convention"] = {
                "frame": "world_z_up", "position_unit": "m", "quaternion_order": "wxyz",
                "target_names": ["left_tcp", "right_tcp"] + (["pelvis"] if actual_mode == 2 else []),
                "tcp_semantics": "Configured virtual TCPs, not physically calibrated; not wrist origins or object poses.",
            }
    definition = TaskDefinition(raw["id"], digest, raw["instruction"], spec, caps["hand_modes"],
                                raw["execution"], tuple(semantics.get("objectives", ())),
                                raw.get("legacy_box", False), robot_context, actual_mode)
    if definition.legacy_box and definition.task_id != BOX_ID:
        raise ValueError("legacy box normalization requires the historical box identity")
    private = {key: value for key, value in resolved.items() if key not in {
        "semantics", "execution", "capabilities", "inputs", "legacy_box", "revision"}}
    return TaskPackage(definition, config_path, freeze(private), freeze(sources), catalog, demo, robot_profile_path,
                       None if execution_settings is None else freeze(execution_settings), execution_path)


def load_compiled_task(path: str | Path, *, context: Mapping, allow_legacy_box: bool = False):
    """Read saved compilation against actual source context; never rewrite history.

    The caller supplies the same task_definition/reference_catalog/demo context
    used by TaskCompiler. Legacy box JSON requires an explicit opt-in and is
    validated against that selected package, not inferred as a new task.
    """
    from dataclasses import replace
    from atlas_harness.core.task_compiler import compile_task

    raw = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(raw, Mapping):
        raise ValueError("compiled task JSON must be a mapping")
    definition = TaskDefinition.from_public_context(context["task_definition"])
    expected = {"task_spec", "instruction", "demo_id", "demo_duration_s", "segments"}
    legacy = "definition" not in raw
    if set(raw) != (expected if legacy else expected | {"definition"}):
        raise ValueError("compiled task JSON schema mismatch")
    if (raw["demo_id"], raw["demo_duration_s"]) != (context.get("demo_id"), context.get("demo_duration_s")):
        raise ValueError("compiled demonstration identity or duration differs from selected inputs")
    spec = raw["task_spec"]
    if not isinstance(spec, Mapping):
        raise ValueError("compiled specification must be a mapping")
    if legacy:
        if not allow_legacy_box or not definition.legacy_box:
            raise ValueError("historical compiled JSON requires explicit box compatibility")
        if set(spec) != {"task_id", "find_phrase", "shelf_phrase", "done_phrase", "predicate_params", "version"}:
            raise ValueError("legacy box specification schema mismatch")
        proposal = {key: value for key, value in spec.items() if key != "version"}
        proposal.update(status="proposal", instruction=raw["instruction"], segments=raw["segments"])
    else:
        stored_definition = dict(raw["definition"])
        # CLI asdict output uses `spec`; public_context uses `task_spec`.
        if "spec" in stored_definition and "task_spec" not in stored_definition:
            stored_definition["task_spec"] = stored_definition.pop("spec")
        if TaskDefinition.from_public_context(stored_definition) != definition:
            raise ValueError("compiled definition differs from selected task")
        restored = TaskSpec(**spec)
        for key in ("task_id", "definition_digest", "predicates", "outcomes", "revision_fields"):
            if getattr(restored, key) != getattr(definition.spec, key):
                raise ValueError(f"compiled specification changed protected {key}")
        proposal = {"status": "proposal", "task_id": restored.task_id,
                    "definition_digest": restored.definition_digest, "instruction": raw["instruction"],
                    "segments": raw["segments"], "entities": restored.entities,
                    "completion_phrase": restored.completion_phrase}
    compiled = compile_task(proposal, context)
    return replace(compiled, task_spec=replace(compiled.task_spec, version=spec["version"]))
