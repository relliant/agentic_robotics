"""Adapter-local protocol for trusted Isaac task scene plugins.

The launcher imports a configured plugin only after ``AppLauncher`` has started.
Plugins own scene construction, post-spawn adjustment, episode randomization, and
private simulator evaluation; they never advance physics. An optional
``after_control_tick(scene)`` callback updates task-local interactions after each
completed control tick, before rendering and observation.
"""

from __future__ import annotations

from typing import Any, Mapping, Protocol


class IsaacTaskPlugin(Protocol):
    """Trusted task implementation injected into the generic Isaac adapter."""

    physics_dt_s: float
    substeps_per_control_tick: int

    def make_sim_cfg(self) -> Any:
        """Build the Isaac simulation configuration after AppLauncher starts."""

    def make_scene_cfg(self) -> Any:
        """Build the Isaac interactive scene configuration after AppLauncher starts."""

    def post_spawn(self) -> None:
        """Apply task-specific USD edits after the scene has spawned."""

    def randomize_episode(self, scene: Any, *, seed: int) -> None:
        """Apply one episode-boundary randomization without stepping physics."""

    def evaluate(self, scene: Any) -> dict[str, object]:
        """Return a private, independent simulator evaluation result."""


def load_task_plugin(entrypoint: str, task: Mapping[str, Any], robot: Mapping[str, Any]) -> IsaacTaskPlugin:
    """Load a trusted ``module:function`` factory after AppLauncher starts."""
    import importlib

    module_name, separator, attribute = entrypoint.partition(":")
    if not separator or not module_name or not attribute:
        raise ValueError("task root_plugin must be a 'module:function' entrypoint")
    module = importlib.import_module(module_name)
    factory = getattr(module, attribute, None)
    if not callable(factory):
        raise TypeError(f"task plugin factory is not callable: {entrypoint}")
    plugin = factory(task, robot)
    required = (
        "physics_dt_s", "substeps_per_control_tick", "make_sim_cfg", "make_scene_cfg",
        "post_spawn", "randomize_episode", "evaluate",
    )
    missing = [name for name in required if not hasattr(plugin, name)]
    if missing:
        raise TypeError(f"task plugin {entrypoint} is missing protocol members: {missing}")
    callback = getattr(plugin, "after_control_tick", None)
    if callback is not None and not callable(callback):
        raise TypeError(f"task plugin {entrypoint} after_control_tick must be callable")
    return plugin  # type: ignore[return-value]
