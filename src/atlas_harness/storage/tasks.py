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
        "outcomes": {
            "grasp": {"required": ["box_follows_hands", "grip_present"], "min_frames": 2, "min_span_s": .02},
            "support": {"required": ["box_near_support", "support_contact"], "min_frames": 2, "min_span_s": .02},
            "done": {"required": ["hands_retreated", "box_on_support", "box_stable"], "min_frames": 2,
                     "min_span_s": .02, "stable_s": .10, "stable_predicates": ["box_stable"]},
        },
        "revision_fields": ["entities", "completion_phrase", "predicate_params"],
        "predicate_params": {},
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
    result["schema_version"] = 2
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


@dataclass(frozen=True)
class TaskPackage:
    definition: TaskDefinition
    config_path: Path
    simulation_config: Mapping[str, Any]
    source_references: Mapping[str, Path]
    reference_config: Path
    manifest: Path | None

    def inspect(self) -> dict:
        paths = {"reference_config": self.reference_config}
        if self.manifest is not None:
            paths["demo_manifest"] = self.manifest
        for name, stem in self.source_references.items():
            for suffix in (".npz", ".json"):
                paths[f"source:{name}{suffix}"] = stem.with_suffix(suffix)
        simulation = self.simulation_config
        for key in ("usd", "body_config", "hand_config", "urdf"):
            if key in simulation["robot"]:
                paths[f"robot_{key}"] = Path(simulation["robot"][key])
        for name, value in simulation.get("required_assets", {}).items():
            paths[f"asset:{name}"] = Path(value)
        return {"task": self.definition.public_context(), "config_path": str(self.config_path),
                "plugin": simulation["root_plugin"], "compile_mode": "demo" if self.manifest else "reference_only",
                "paths": {name: {"path": str(path), "exists": path.is_file()} for name, path in paths.items()},
                "readiness": "presence/schema only; no plugin import, inference or physical validation"}


def load_task_package(path: str | Path, *, project_root: str | Path,
                      manifest: str | Path | None = None,
                      source_references: Mapping[str, str | Path] | None = None,
                      reference_config: str | Path | None = None) -> TaskPackage:
    root = Path(project_root).resolve()
    config_path = _path(path, root)
    raw = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    if not isinstance(raw, Mapping):
        raise ValueError("task configuration must be a mapping")
    if raw.get("schema_version") == 1:
        raw = migrate_box_config(raw)
    if raw.get("schema_version") != 2:
        raise ValueError("unsupported task schema version")
    allowed = {"schema_version", "id", "source_task_id", "dataset_alias", "instruction", "revision",
               "root_plugin", "legacy_box", "semantics", "execution", "capabilities", "inputs",
               "arena_asset_root", "required_assets", "robot", "physics", "scene", "randomization",
               "camera", "internal_physical_success", "plugin_config"}
    if set(raw) - allowed:
        raise ValueError(f"unknown task fields: {sorted(set(raw) - allowed)}")
    plugin = raw.get("root_plugin")
    if not isinstance(plugin, str) or not re.fullmatch(r"[A-Za-z_]\w*(?:\.[A-Za-z_]\w*)*:[A-Za-z_]\w*", plugin):
        raise ValueError("root_plugin must be an explicit trusted module:function")
    if type(raw.get("revision")) is not int or raw["revision"] < 1:
        raise ValueError("task revision must be positive")
    caps = raw.get("capabilities", {})
    if not isinstance(caps, Mapping) or set(caps) != {"body_dof", "tcp_sides", "hand_modes"}:
        raise ValueError("capabilities must declare body_dof, tcp_sides and hand_modes")
    if caps["body_dof"] != 29 or caps["tcp_sides"] != ["left", "right"]:
        raise ValueError("current execution supports body29 and left/right TCPs")
    inputs = raw.get("inputs", {})
    if not isinstance(inputs, Mapping) or set(inputs) - {"demo_manifest", "source_references", "reference_config"}:
        raise ValueError("unsupported task input binding")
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
    resolved["inputs"] = {"demo_manifest": None if demo is None else str(demo),
                          "source_references": {key: str(value) for key, value in sources.items()},
                          "reference_config": str(catalog)}
    robot = dict(raw.get("robot", {}))
    if set(robot) - {"body_config", "hand_config", "asset_source", "usd", "urdf", "initial_position_m",
                     "initial_quaternion_wxyz"}:
        raise ValueError("unsupported robot configuration field")
    if "initial_quaternion_wxyz" in robot:
        quaternion = robot["initial_quaternion_wxyz"]
        if (not isinstance(quaternion, (list, tuple)) or len(quaternion) != 4
                or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                       for v in quaternion)
                or not math.isclose(math.hypot(*quaternion), 1.0, rel_tol=0, abs_tol=1e-5)):
            raise ValueError("robot.initial_quaternion_wxyz must be a finite unit wxyz quaternion")
    for name in ("body_config", "hand_config", "usd"):
        if not isinstance(robot.get(name), str) or not robot[name].strip():
            raise ValueError(f"robot requires an explicit {name} path")
        robot[name] = str(_path(robot[name], root))
    if robot.get("asset_source") not in {"urdf", "scaletrack_revo2"}:
        raise ValueError("robot requires a supported explicit asset_source")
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
    canonical = json.dumps({"definition": resolved, "controllers": controller_metadata},
                           sort_keys=True, separators=(",", ":"), allow_nan=False)
    digest = hashlib.sha256(canonical.encode()).hexdigest()
    semantics = raw.get("semantics", {})
    if not isinstance(semantics, Mapping) or set(semantics) - {
            "entities", "completion_phrase", "predicates", "outcomes", "predicate_params", "revision_fields", "objectives"}:
        raise ValueError("unsupported task semantics")
    spec = TaskSpec(raw["id"], digest, semantics["entities"], semantics["completion_phrase"],
                    semantics["predicates"], semantics["outcomes"], semantics.get("predicate_params", {}),
                    tuple(semantics.get("revision_fields", ())))
    definition = TaskDefinition(raw["id"], digest, raw["instruction"], spec, caps["hand_modes"],
                                raw["execution"], tuple(semantics.get("objectives", ())),
                                raw.get("legacy_box", False))
    if definition.legacy_box and definition.task_id != BOX_ID:
        raise ValueError("legacy box normalization requires the historical box identity")
    private = {key: value for key, value in resolved.items() if key not in {
        "semantics", "execution", "capabilities", "inputs", "legacy_box", "revision"}}
    return TaskPackage(definition, config_path, freeze(private), freeze(sources), catalog, demo)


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
                    "completion_phrase": restored.completion_phrase, "predicate_params": restored.predicate_params}
    compiled = compile_task(proposal, context)
    return replace(compiled, task_spec=replace(compiled.task_spec, version=spec["version"]))
