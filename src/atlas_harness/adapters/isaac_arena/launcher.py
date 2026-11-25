"""Explicit, context-managed Isaac Lab assembly for the Arena box task.

Importing this module is safe before Isaac Sim is available. Isaac and Omniverse
imports occur only inside :func:`launch_isaac_arena` after ``AppLauncher`` starts.
"""

from __future__ import annotations

from contextlib import contextmanager
from pathlib import Path
import time
import traceback
from typing import Any, Iterator, Mapping

import yaml

from .adapter import IsaacArenaAdapter
from .robot_asset import convert_robot_urdf_after_app_launch
from .shared_robot import validate_robot_config
from .task_plugin import load_task_plugin


LEGACY_ASSET_SOURCE = "urdf"
SCALETRACK_REVO2_ASSET_SOURCE = "scaletrack_revo2"
SCALETRACK_DEX3_ASSET_SOURCE = "scaletrack_dex3"
_SCALETRACK_COMPOSE_COMMAND = "atlas robot compose-scaletrack-revo2"


def _load_mapping(path: Path) -> dict[str, Any]:
    if not path.is_file():
        raise FileNotFoundError(f"configuration is missing: {path}")
    with path.open("r", encoding="utf-8") as stream:
        value = yaml.safe_load(stream)
    if not isinstance(value, dict):
        raise TypeError(f"configuration must contain a mapping: {path}")
    return value


def _project_path(project_root: Path, value: str | Path) -> Path:
    path = Path(value).expanduser()
    return (project_root / path).resolve() if not path.is_absolute() else path.resolve()


def _resolved_configs(
    project_root: Path,
    task_config: str | Path,
    raw_task_config: Mapping[str, Any] | None = None,
) -> tuple[dict[str, Any], dict[str, Any]]:
    task = dict(raw_task_config) if raw_task_config is not None else _load_mapping(_project_path(project_root, task_config))
    robot_spec = task.get("robot")
    if not isinstance(robot_spec, Mapping):
        raise TypeError("task robot configuration must be a mapping")

    root_plugin = task.get("root_plugin")
    if not isinstance(root_plugin, str) or not root_plugin.strip():
        raise ValueError("task configuration must declare a trusted root_plugin entrypoint")
    task["root_plugin"] = root_plugin
    task["arena_asset_root"] = str(_project_path(project_root, task["arena_asset_root"]))
    body = _load_mapping(_project_path(project_root, robot_spec["body_config"]))
    hand = _load_mapping(_project_path(project_root, robot_spec["hand_config"]))
    asset_source = str(robot_spec.get("asset_source", LEGACY_ASSET_SOURCE))
    if asset_source not in {LEGACY_ASSET_SOURCE, SCALETRACK_REVO2_ASSET_SOURCE, SCALETRACK_DEX3_ASSET_SOURCE}:
        raise ValueError(
            "task robot asset_source must be 'urdf', 'scaletrack_revo2', or 'scaletrack_dex3', "
            f"received {asset_source!r}"
        )
    usd_path = _project_path(project_root, robot_spec["usd"])
    if asset_source == SCALETRACK_REVO2_ASSET_SOURCE and not usd_path.is_file():
        raise FileNotFoundError(
            f"configured ScaleTrack+Revo2 USD is missing: {usd_path}. "
            f"Create it first with `{_SCALETRACK_COMPOSE_COMMAND}`. "
            "No legacy URDF fallback is permitted for asset_source='scaletrack_revo2'."
        )
    urdf = robot_spec.get("urdf")
    if asset_source == LEGACY_ASSET_SOURCE and not urdf:
        raise ValueError("legacy robot asset_source='urdf' requires robot.urdf")
    raw_physical = robot_spec.get("physical")
    if raw_physical is None:
        physical = {"self_collisions": asset_source == SCALETRACK_DEX3_ASSET_SOURCE}
    elif isinstance(raw_physical, Mapping) and set(raw_physical) == {"self_collisions"}:
        if not isinstance(raw_physical["self_collisions"], bool):
            raise TypeError("robot physical.self_collisions must be boolean")
        physical = dict(raw_physical)
    else:
        raise ValueError("robot physical must declare exactly boolean self_collisions")
    robot = {
        "robot_id": robot_spec.get("robot_id"),
        "asset_source": asset_source,
        "body": body,
        "hand": hand,
        "urdf_path": str(_project_path(project_root, urdf)) if urdf else None,
        "usd_path": str(usd_path),
        "physical": physical,
    }
    validate_robot_config(robot)
    return task, robot


@contextmanager
def launch_isaac_arena(
    project_root: str | Path,
    *,
    task_config: str | Path = "configs/tasks/box_transport.yaml",
    headless: bool = True,
    device: str = "cuda:0",
    seed: int | None = None,
    cancel: Any | None = None,
    raw_task_config: Mapping[str, Any] | None = None,
    robot_config: str | Path | None = None,
    control_mode: int | None = None,
) -> Iterator[IsaacArenaAdapter]:
    """Launch and yield the sole physics owner for the original Arena box scene.

    The caller must use this as a context manager. ``seed=None`` preserves the
    source task's time-seeded episodes; an integer gives reproducible episode
    seeds. ``robot_config`` is an optional whole-robot profile for direct callers;
    it is resolved by the task-package loader and cannot accompany pre-resolved
    ``raw_task_config``. ``IsaacArenaAdapter`` alone advances physics; no manager environment is constructed and callers must not
    invoke ``env.step`` or ``simulation.step``. The adapter checks both the
    SimulationApp's ``is_running`` state and the optional cancellation token at
    each control tick.
    """
    root = Path(project_root).expanduser().resolve()
    if not root.is_dir():
        raise NotADirectoryError(f"project root is missing: {root}")
    if robot_config is not None or (control_mode is not None and raw_task_config is None):
        if raw_task_config is not None:
            raise ValueError("robot_config cannot be combined with a pre-resolved raw_task_config")
        # Direct callers use the same package resolver as compilation/runtime so
        # robot/mode selection cannot diverge from definition identity.
        from atlas_harness.storage.tasks import load_task_package
        package = load_task_package(task_config, project_root=root, robot_config=robot_config,
                                    control_mode=control_mode)
        raw_task_config = package.simulation_config
    elif control_mode is not None:
        if type(control_mode) is not int or control_mode not in {1, 2, 7}:
            raise ValueError("control_mode must be one of integer 1, 2, or 7")
        resolved_mode = raw_task_config.get("control_mode", 7)
        if resolved_mode != control_mode:
            raise ValueError("control_mode differs from the pre-resolved task definition")
    task, robot = _resolved_configs(root, task_config, raw_task_config)

    app_launcher = None
    simulation_app = None
    simulation = None
    simulation_context_type = None
    scene = None
    try:
        # AppLauncher must precede every other Isaac/Omniverse import.
        from isaaclab.app import AppLauncher

        # Keep the instance reachable even if AppLauncher.__init__ fails after
        # creating SimulationApp, so the partial application can still be closed.
        app_launcher = AppLauncher.__new__(AppLauncher)
        AppLauncher.__init__(
            app_launcher, headless=headless, device=device, enable_cameras=True
        )
        simulation_app = app_launcher.app

        from isaaclab.scene import InteractiveScene
        from isaaclab.sim import SimulationContext

        simulation_context_type = SimulationContext
        usd_path = Path(robot["usd_path"])
        if not usd_path.is_file():
            # New composed assets are checked before AppLauncher above and must
            # never silently fall back to the legacy URDF converter.
            if robot["asset_source"] != LEGACY_ASSET_SOURCE:
                raise FileNotFoundError(
                    f"configured ScaleTrack+Revo2 USD disappeared: {usd_path}. "
                    f"Recreate it with `{_SCALETRACK_COMPOSE_COMMAND}`."
                )
            robot["usd_path"] = str(
                convert_robot_urdf_after_app_launch(robot["urdf_path"], usd_path)
            )

        # Task code is deliberately imported only after AppLauncher.  Preflight above
        # validates the configured entrypoint without importing an Isaac plugin.
        plugin = load_task_plugin(task["root_plugin"], task, robot)
        sim_cfg = plugin.make_sim_cfg()
        sim_cfg.device = device
        simulation = SimulationContext(sim_cfg)
        scene = InteractiveScene(plugin.make_scene_cfg())
        plugin.post_spawn()

        # Required once to play the timeline and initialize physics handles. This
        # startup reset is not a task-control step and does not call env.step.
        simulation.reset()

        episode_index = 0

        def randomize() -> int:
            nonlocal episode_index
            episode_seed = (
                time.time_ns() & 0xFFFFFFFFFFFFFFFF
                if seed is None
                else (int(seed) ^ ((episode_index + 1) * 0x9E3779B185EBCA87))
                & 0xFFFFFFFFFFFFFFFF
            )
            plugin.randomize_episode(scene, seed=episode_seed)
            episode_index += 1
            return episode_seed

        adapter = IsaacArenaAdapter(
            simulation,
            scene,
            body_joint_names=robot["body"]["joint_names"],
            episode_randomizer=randomize,
            task_evaluator=plugin.evaluate,
            after_control_tick=getattr(plugin, "after_control_tick", None),
            physics_dt_s=plugin.physics_dt_s,
            substeps_per_control_tick=plugin.substeps_per_control_tick,
            is_running=simulation_app.is_running,
            cancel=cancel,
        )
        yield adapter
    except Exception:
        # Kit shutdown can terminate Python before its normal traceback is printed.
        traceback.print_exc()
        raise
    finally:
        # Drop scene-owned views before clearing the SimulationContext singleton.
        scene = None
        try:
            if simulation is not None:
                simulation.clear_all_callbacks()
            if simulation_context_type is not None:
                simulation_context_type.clear_instance()
        finally:
            simulation = None
            if app_launcher is not None:
                app = simulation_app or getattr(app_launcher, "_app", None)
                if app is not None:
                    app.close()
