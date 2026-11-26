"""Explicit MuJoCo scene ownership; importing this module never starts a backend."""
from __future__ import annotations

from contextlib import contextmanager
from pathlib import Path
import time
from typing import Mapping

import numpy as np
import yaml

from atlas_harness.adapters.hands import validate_hand_config


def _mapping(path):
    value = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(value, Mapping):
        raise ValueError(f"configuration must contain a mapping: {path}")
    return value


def _path(root, value):
    path = Path(value)
    return (root / path).resolve() if not path.is_absolute() else path.resolve()


def _robot_config(root, spec):
    if spec.get("asset_source") != "mjcf":
        raise ValueError("MuJoCo requires an explicit MJCF robot, with no automatic asset fallback")
    body = _mapping(_path(root, spec["body_config"]))
    hand = _mapping(_path(root, spec["hand_config"]))
    validate_hand_config(hand)
    names = body["joint_names"]
    if len(names) != 29 or len(set(names)) != 29:
        raise ValueError("MuJoCo body configuration must name 29 unique G1 joints")
    for key in ("default_joint_pos", "stiffness", "damping", "armature", "action_scale", "effort_limit", "velocity_limit"):
        if set(body[key]) != set(names) or not all(np.isfinite(v) for v in body[key].values()):
            raise ValueError(f"body {key} must contain finite values for the exact named body29")
    physical = spec.get("physical", {"self_collisions": True})
    if not isinstance(physical, Mapping) or type(physical.get("self_collisions")) is not bool:
        raise ValueError("robot physical.self_collisions must be explicit boolean")
    return {"body": body, "hand": hand, "physical": physical,
            "mjcf_path": str(_path(root, spec["mjcf"])), "project_root": str(root)}


def _actuators(robot, exported):
    body, hand = robot["body"], robot["hand"]
    if hand.get("controller") != "dex3":
        raise ValueError("the first MuJoCo asset path supports articulated Dex3, not a hand substitution")
    hand_names = [name for side in ("left", "right") for name in hand["hands"][side]["joint_names"]]
    names = list(body["joint_names"]) + hand_names
    if len(set(names)) != len(names) or set(exported) != set(names):
        raise ValueError("exported actuator names must match body29 and independent Dex3 hands")
    result = {}
    for name in names:
        params = body if name in body["joint_names"] else hand["actuator"]
        def field(key):
            value = params[key]
            return float(value[name] if isinstance(value, Mapping) else value)
        result[name] = {"actuator": exported[name], "kp": field("stiffness"),
                        "kd": field("damping"), "effort_limit": field("effort_limit")}
    return result


def _validate_joint_dynamics(model, mj, robot):
    # Armature comes from the formal controller config. Explicit PD is the only
    # damping drive: donor passive damping or springs would silently add another.
    for name in robot["body"]["joint_names"] + [n for side in ("left", "right") for n in robot["hand"]["hands"][side]["joint_names"]]:
        joint = int(mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT, name))
        if joint < 0:
            raise ValueError(f"missing named robot joint: {name}")
        dof = int(model.jnt_dofadr[joint])
        armature = (robot["body"]["armature"][name] if name in robot["body"]["joint_names"]
                    else robot["hand"]["actuator"]["armature"])
        if not np.isclose(model.dof_armature[dof], armature, rtol=1e-7, atol=1e-12):
            raise ValueError(f"exported armature differs from formal configuration: {name}")
        if model.dof_damping[dof] != 0 or model.jnt_stiffness[joint] != 0:
            raise ValueError(f"exported robot adds passive damping or spring to explicit PD: {name}")


@contextmanager
def launch_mujoco(project_root, *, task_config="configs/tasks/box_transport_mujoco.yaml",
                   headless=True, device="cuda:0", seed=None, cancel=None,
                   raw_task_config=None, robot_config=None, control_mode=None):
    """Create a scene without stepping; the yielded adapter alone advances physics.

    ``device`` is accepted for the shared launcher call shape; it selects the
    tracker upstream, not MuJoCo's CPU physics. A passive viewer never owns steps.
    """
    root = Path(project_root).resolve()
    if seed is not None and (isinstance(seed, bool) or not isinstance(seed, int)):
        raise ValueError("episode seed must be an integer or None")
    if raw_task_config is None:
        from atlas_harness.storage.tasks import load_task_package
        package = load_task_package(task_config, project_root=root, robot_config=robot_config,
                                    control_mode=control_mode)
        if package.simulator_backend != "mujoco":
            raise ValueError("MuJoCo launcher cannot run another backend's task")
        task = dict(package.simulation_config)
    else:
        if robot_config is not None:
            raise ValueError("robot_config cannot accompany a pre-resolved task")
        task = dict(raw_task_config)
        if task.get("simulator_backend") != "mujoco":
            raise ValueError("MuJoCo launcher requires a MuJoCo task package")
        if control_mode is not None and (type(control_mode) is not int or control_mode not in (1, 2, 7)
                                         or task.get("control_mode", 7) != control_mode):
            raise ValueError("control_mode differs from the selected task")
    robot = _robot_config(root, task["robot"])
    from .task_plugin import load_task_plugin
    plugin = load_task_plugin(task["root_plugin"], task, robot)
    if cancel is not None and cancel.is_set():
        raise RuntimeError("cancelled before MuJoCo initialization")

    # Every native import follows config/asset/manifest preflight.
    import mujoco
    from .adapter import MuJoCoAdapter
    from .camera import NativeMuJoCoCameraRenderer

    model = data = camera = viewer = adapter = None
    try:
        model = mujoco.MjModel.from_xml_path(str(plugin.scene_path))
        data = mujoco.MjData(model)
        plugin.validate_model(model, mujoco)
        _validate_joint_dynamics(model, mujoco, robot)
        actuators = _actuators(robot, plugin.manifest["robot"]["actuators"])
        control = _mapping(root / "configs/control/scalebfm.yaml")
        camera = NativeMuJoCoCameraRenderer(model, camera_name=plugin.manifest["camera"]["name"],
                                            camera_config=task["camera"])
        if not headless:
            import mujoco.viewer
            viewer = mujoco.viewer.launch_passive(model, data)
        episode_index = 0

        def initialize(model, data):
            nonlocal episode_index
            episode_seed = (time.time_ns() if seed is None
                            else int(seed) ^ ((episode_index + 1) * 0x9E3779B185EBCA87)) & 0xFFFFFFFFFFFFFFFF
            plugin.randomize_episode(model, data, seed=episode_seed)
            episode_index += 1
            return episode_seed

        adapter = MuJoCoAdapter(model, data, body_joint_names=robot["body"]["joint_names"],
                                selected_body_names=control["selected_body_names"],
                                root_body_name=plugin.manifest["robot"]["root_body"],
                                actuator_config=actuators, camera_renderer=camera,
                                episode_initializer=initialize, task_evaluator=plugin.evaluate,
                                after_control_tick=getattr(plugin, "after_control_tick", None),
                                cancel=cancel, viewer=viewer, mj_module=mujoco)
        yield adapter
    finally:
        if adapter is not None:
            adapter.close()
        else:
            try:
                if viewer is not None:
                    viewer.close()
            finally:
                if camera is not None:
                    camera.close()
