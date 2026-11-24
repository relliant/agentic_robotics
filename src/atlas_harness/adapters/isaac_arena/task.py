"""Legacy box-transport compatibility facade.

Production launching selects a trusted task ``root_plugin`` and does not import this
module.  These aliases retain historical diagnostic imports while task-specific
Isaac construction lives in :mod:`.tasks.box_transport`.
"""

from __future__ import annotations

from typing import Any, Mapping

from .shared_robot import validate_robot_config
from .tasks.box_transport import (
    SOURCE_TASK_ID,
    TASK_ID,
    BoxTransportTaskPlugin,
    create_task_plugin,
    required_scene_assets,
)


def _legacy_plugin(task: Mapping[str, Any], robot: Mapping[str, Any]) -> BoxTransportTaskPlugin:
    return create_task_plugin(task, robot)


def make_task_cfg(task: Mapping[str, Any], robot: Mapping[str, Any]):
    """Legacy diagnostic wrapper for the box plugin's scene factory."""
    return _legacy_plugin(task, robot).make_scene_cfg()


def make_sim_cfg(task: Mapping[str, Any] | None = None, robot: Mapping[str, Any] | None = None):
    """Legacy diagnostic wrapper; production obtains this from its plugin.

    Historical config stand-ins call this without task data, so retain the exact
    established 1 ms × 20 defaults on that explicit compatibility path.
    """
    if task is not None and robot is not None:
        return _legacy_plugin(task, robot).make_sim_cfg()
    if task is not None or robot is not None:
        raise TypeError("legacy make_sim_cfg requires both task and robot when either is supplied")
    import isaaclab.sim as sim_utils

    return sim_utils.SimulationCfg(
        dt=0.001,
        render_interval=20,
        physics_material=sim_utils.RigidBodyMaterialCfg(
            static_friction=1.0, dynamic_friction=1.0,
            friction_combine_mode="max", restitution_combine_mode="max",
        ),
        physx=sim_utils.PhysxCfg(
            bounce_threshold_velocity=0.01, friction_correlation_distance=0.00625,
            gpu_found_lost_aggregate_pairs_capacity=1024 * 1024 * 4,
            gpu_total_aggregate_pairs_capacity=16 * 1024,
        ),
    )


def finalize_scene_after_spawn(task: Mapping[str, Any], robot: Mapping[str, Any]) -> None:
    """Legacy diagnostic wrapper for the box plugin's post-spawn hook."""
    _legacy_plugin(task, robot).post_spawn()


def evaluate_task_geometry(scene: Any, task: Mapping[str, Any], robot: Mapping[str, Any]) -> dict[str, object]:
    """Legacy diagnostic wrapper for the box plugin's private evaluator."""
    return _legacy_plugin(task, robot).evaluate(scene)


def internal_success_mask(scene: Any, task: Mapping[str, Any], robot: Mapping[str, Any]):
    """Legacy diagnostic wrapper for the box plugin's private success mask."""
    return _legacy_plugin(task, robot)._internal_success_mask(scene)


__all__ = [
    "SOURCE_TASK_ID", "TASK_ID", "BoxTransportTaskPlugin", "create_task_plugin",
    "evaluate_task_geometry", "finalize_scene_after_spawn", "internal_success_mask",
    "make_sim_cfg", "make_task_cfg", "required_scene_assets", "validate_robot_config",
]
