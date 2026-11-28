"""Explicit MuJoCo scene ownership; importing this module never starts a backend."""
from __future__ import annotations

from contextlib import contextmanager
from pathlib import Path
import time
from typing import Mapping

import numpy as np
import yaml

from atlas_harness.adapters.hands import validate_hand_config

from .rendering import MuJoCoRenderOptions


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
    robot = {"body": body, "hand": hand, "physical": physical,
             "mjcf_path": str(_path(root, spec["mjcf"])), "project_root": str(root)}
    _native_joint_dynamics(robot)
    return robot


def _native_joint_dynamics(robot):
    values = robot["physical"].get("native_joint_dynamics")
    if values is None:
        return None
    names = set(robot["body"]["joint_names"]) | {
        name for side in ("left", "right") for name in robot["hand"]["hands"][side]["joint_names"]}
    if not isinstance(values, Mapping) or set(values) != names:
        raise ValueError("native_joint_dynamics must name exactly body29 and independent hands")
    fields = {"armature", "damping", "frictionloss", "stiffness", "joint_range",
              "joint_force_range", "ctrlrange", "effort_limit"}
    for name, params in values.items():
        if not isinstance(params, Mapping) or set(params) != fields:
            raise ValueError(f"incomplete native joint dynamics: {name}")
        for field in ("armature", "damping", "frictionloss", "stiffness", "effort_limit"):
            value = params[field]
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value) or value < 0:
                raise ValueError(f"invalid native {field}: {name}")
        for field in ("joint_range", "joint_force_range", "ctrlrange"):
            value = params[field]
            if (not isinstance(value, (list, tuple)) or len(value) != 2
                    or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not np.isfinite(v) for v in value)
                    or value[0] >= value[1]):
                raise ValueError(f"invalid native {field}: {name}")
        limit = params["effort_limit"]
        if (limit <= 0 or params["ctrlrange"][0] != -limit or params["ctrlrange"][1] != limit
                or params["joint_force_range"][0] > -limit or params["joint_force_range"][1] < limit):
            raise ValueError(f"native effort must respect both motor and joint force ranges: {name}")
    return values


def _actuators(robot, exported):
    body, hand = robot["body"], robot["hand"]
    if hand.get("controller") != "dex3":
        raise ValueError("the first MuJoCo asset path supports articulated Dex3, not a hand substitution")
    hand_names = [name for side in ("left", "right") for name in hand["hands"][side]["joint_names"]]
    names = list(body["joint_names"]) + hand_names
    if len(set(names)) != len(names) or set(exported) != set(names):
        raise ValueError("exported actuator names must match body29 and independent Dex3 hands")
    native = _native_joint_dynamics(robot)
    result = {}
    for name in names:
        params = body if name in body["joint_names"] else hand["actuator"]
        def field(key):
            value = params[key]
            return float(value[name] if isinstance(value, Mapping) else value)
        result[name] = {"actuator": exported[name], "kp": field("stiffness"),
                        "kd": field("damping"),
                        "effort_limit": float(native[name]["effort_limit"]) if native is not None else field("effort_limit")}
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


def _validate_native_joint_dynamics(model, mj, robot, joint_names, actuator_names):
    native = _native_joint_dynamics(robot)
    if native is None:
        raise ValueError("native scene construction requires an explicit native dynamics profile")
    if set(joint_names) != set(native) or set(actuator_names) != set(native):
        raise ValueError("native dynamics and joint/actuator maps must name the same joints")
    for name, expected in native.items():
        joint = int(mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT, joint_names[name]))
        actuator = int(mj.mj_name2id(model, mj.mjtObj.mjOBJ_ACTUATOR, actuator_names[name]))
        if joint < 0 or actuator < 0:
            raise ValueError(f"missing native joint or motor: {name}")
        dof = int(model.jnt_dofadr[joint])
        if (int(model.jnt_type[joint]) != int(mj.mjtJoint.mjJNT_HINGE)
                or not bool(model.jnt_limited[joint])
                or not bool(model.jnt_actfrclimited[joint])
                or not bool(model.actuator_ctrllimited[actuator])
                or bool(model.actuator_forcelimited[actuator])):
            raise ValueError(f"native limit flags differ from the selected G1 profile: {name}")
        actual = {"armature": model.dof_armature[dof], "damping": model.dof_damping[dof],
                  "frictionloss": model.dof_frictionloss[dof], "stiffness": model.jnt_stiffness[joint],
                  "joint_range": model.jnt_range[joint], "joint_force_range": model.jnt_actfrcrange[joint],
                  "ctrlrange": model.actuator_ctrlrange[actuator]}
        for field, value in actual.items():
            if not np.allclose(value, expected[field], rtol=0, atol=1e-12):
                raise ValueError(f"native {field} differs from the selected G1 profile: {name}")
        if not np.array_equal(model.actuator_gear[actuator], [1., 0., 0., 0., 0., 0.]):
            raise ValueError(f"native G1 requires its unchanged unit motor gear: {name}")
    for side in ("left", "right"):
        for name, limits in robot["hand"]["hands"][side]["joint_limits_rad"].items():
            if not np.array_equal(limits, native[name]["joint_range"]):
                raise ValueError(f"hand configuration must expose actual native hard limits: {name}")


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
    render_options = getattr(plugin, "render_options", MuJoCoRenderOptions())
    model = data = camera = viewer = adapter = None
    try:
        if cancel is not None and cancel.is_set():
            raise RuntimeError("cancelled before MuJoCo initialization")
        # Every native import follows config/asset/provenance preflight.
        import mujoco
        from .adapter import MuJoCoAdapter
        from .camera import NativeMuJoCoCameraRenderer

        construct = getattr(plugin, "construct_native_scene", None)
        native = callable(construct)
        if native:
            model, data = construct(mujoco)
        else:
            model = mujoco.MjModel.from_xml_path(str(plugin.scene_path))
            data = mujoco.MjData(model)
        plugin.validate_model(model, mujoco)
        if native:
            _validate_native_joint_dynamics(model, mujoco, robot, plugin.joint_name_map, plugin.actuator_names)
            camera_config = task["camera"]
            if (camera_config["width"], camera_config["height"], camera_config["convention"]) != (640, 480, "ros"):
                raise ValueError("native MuJoCo capture requires 640x480 ROS optical RGB-D")
        else:
            if _native_joint_dynamics(robot) is not None:
                raise ValueError("native dynamics cannot replace a derived asset's physical validation")
            _validate_joint_dynamics(model, mujoco, robot)
        actuators = _actuators(robot, plugin.actuator_names)
        control = _mapping(root / "configs/control/scalebfm.yaml")
        camera = NativeMuJoCoCameraRenderer(model, camera_name=plugin.camera_name,
                                            camera_config=None if native else task["camera"],
                                            render_options=render_options)
        if not headless:
            import mujoco.viewer
            viewer = mujoco.viewer.launch_passive(model, data)
            with viewer.lock():
                render_options.apply(viewer.opt)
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
                                root_body_name=plugin.root_body_name,
                                actuator_config=actuators, camera_renderer=camera,
                                episode_initializer=initialize, task_evaluator=plugin.evaluate,
                                after_control_tick=getattr(plugin, "after_control_tick", None),
                                cancel=cancel, viewer=viewer, mj_module=mujoco,
                                render_options=render_options,
                                joint_name_map=getattr(plugin, "joint_name_map", None),
                                body_name_map=getattr(plugin, "body_name_map", None))
        yield adapter
    finally:
        try:
            if adapter is not None:
                adapter.close()
            else:
                try:
                    if viewer is not None:
                        viewer.close()
                finally:
                    if camera is not None:
                        camera.close()
        finally:
            close = getattr(plugin, "close", None)
            if callable(close):
                close()
