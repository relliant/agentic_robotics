"""Explicit trusted MuJoCo task factories; no native import or plugin discovery."""
from __future__ import annotations

import importlib


def load_task_plugin(entrypoint, task, robot):
    module, separator, name = entrypoint.partition(":")
    if not separator or not module or not name:
        raise ValueError("MuJoCo task requires an explicit module:function")
    factory = getattr(importlib.import_module(module), name)
    if not callable(factory):
        raise TypeError("configured MuJoCo task factory is not callable")
    plugin = factory(task, robot)
    for method in ("validate_model", "randomize_episode", "evaluate"):
        if not callable(getattr(plugin, method, None)):
            raise TypeError(f"MuJoCo task plugin must provide {method}")
    if not getattr(plugin, "scene_path", None) and not callable(getattr(plugin, "construct_native_scene", None)):
        raise TypeError("MuJoCo task plugin must provide scene_path or construct_native_scene")
    return plugin
