"""Hand-controller selection and safe hand configuration helpers.

This module is deliberately independent of Isaac and hardware transports.
"""

from __future__ import annotations

import math
from typing import Any, Mapping

from .brainco.hand import CHANNELS, HandController, HandStage, expand_mimic
from .dex3.hand import Dex3Hand


_STAGES = tuple(stage.value for stage in HandStage)
_SIDES = ("left", "right")


def _mapping(value: object, label: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise TypeError(f"{label} must be a mapping")
    return value


def _finite(value: object, label: str, *, positive: bool = False) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{label} must be numeric")
    result = float(value)
    if not math.isfinite(result) or (positive and result <= 0.0):
        raise ValueError(f"{label} must be {'finite and positive' if positive else 'finite'}")
    return result


def _limits(value: object, label: str) -> tuple[float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise ValueError(f"{label} must be a [lower, upper] pair")
    lo, hi = (_finite(part, label) for part in value)
    if not lo < hi:
        raise ValueError(f"{label} lower limit must be less than upper limit")
    return lo, hi


def _validate_durations(config: Mapping[str, Any]) -> None:
    durations = _mapping(config.get("stage_duration_s"), "stage_duration_s")
    if set(durations) != set(_STAGES):
        raise ValueError("stage_duration_s must name exactly open, preshape, close, carry, and release")
    for stage in _STAGES:
        _finite(durations[stage], f"stage_duration_s.{stage}", positive=True)


def _validate_dex3(config: Mapping[str, Any]) -> None:
    if config.get("controller") != "dex3":
        raise ValueError("Dex3 hand config requires controller='dex3'")
    _validate_durations(config)
    mode_targets = _mapping(config.get("mode_targets"), "mode_targets")
    if set(mode_targets) != set(_STAGES) or any(value not in {"open", "close"} for value in mode_targets.values()):
        raise ValueError("Dex3 mode_targets must map every stage to the open or close preset")
    for field in ("preset_provenance", "calibration_description"):
        if not isinstance(config.get(field), str) or not config[field].strip():
            raise ValueError(f"Dex3 {field} must be a nonempty description")
    hands = _mapping(config.get("hands"), "hands")
    if set(hands) != set(_SIDES):
        raise ValueError("Dex3 config must define exactly left and right hands")
    for side in _SIDES:
        hand = _mapping(hands[side], f"hands.{side}")
        names = hand.get("joint_names")
        if not isinstance(names, (list, tuple)) or len(names) != 7 or not all(isinstance(name, str) and name for name in names):
            raise ValueError(f"hands.{side}.joint_names must contain seven nonempty names")
        if len(set(names)) != 7 or any(not name.startswith(f"{side}_hand_") or not name.endswith("_joint") for name in names):
            raise ValueError(f"hands.{side}.joint_names must be seven unique named {side} Dex3 joints")
        limits = _mapping(hand.get("joint_limits_rad"), f"hands.{side}.joint_limits_rad")
        open_targets = _mapping(hand.get("open_targets_rad"), f"hands.{side}.open_targets_rad")
        close_targets = _mapping(hand.get("close_targets_rad"), f"hands.{side}.close_targets_rad")
        expected = set(names)
        if set(limits) != expected or set(open_targets) != expected or set(close_targets) != expected:
            raise ValueError(f"Dex3 {side} limits and targets must name exactly its seven joints")
        for name in names:
            lo, hi = _limits(limits[name], f"hands.{side}.joint_limits_rad.{name}")
            for target_label, targets in (("open", open_targets), ("close", close_targets)):
                target = _finite(targets[name], f"hands.{side}.{target_label}_targets_rad.{name}")
                if not lo <= target <= hi:
                    raise ValueError(f"Dex3 {side} {target_label} target for {name} exceeds its configured limits")
        tcp = _mapping(hand.get("tcp"), f"hands.{side}.tcp")
        if set(tcp) != {"parent_link", "xyz_m", "quat_wxyz", "calibration"}:
            raise ValueError(f"hands.{side}.tcp must declare parent_link, xyz_m, quat_wxyz, and calibration")
        if not isinstance(tcp["parent_link"], str) or not tcp["parent_link"]:
            raise ValueError(f"hands.{side}.tcp.parent_link must be nonempty")
        if tcp["calibration"] != "uncalibrated":
            raise ValueError(f"hands.{side}.tcp.calibration must be 'uncalibrated'")
        for name, length in (("xyz_m", 3), ("quat_wxyz", 4)):
            values = tcp[name]
            if not isinstance(values, (list, tuple)) or len(values) != length:
                raise ValueError(f"hands.{side}.tcp.{name} must contain {length} values")
            for value in values:
                _finite(value, f"hands.{side}.tcp.{name}")
    actuator = _mapping(config.get("actuator"), "actuator")
    if set(actuator) != {"joint_name_patterns", "stiffness", "damping", "armature", "effort_limit", "velocity_limit"}:
        raise ValueError("Dex3 actuator must declare joint_name_patterns, stiffness, damping, armature, effort_limit, and velocity_limit")
    patterns = actuator["joint_name_patterns"]
    if not isinstance(patterns, (list, tuple)) or not patterns or not all(isinstance(pattern, str) and pattern for pattern in patterns):
        raise ValueError("Dex3 actuator joint_name_patterns must be nonempty strings")
    for field in ("stiffness", "damping", "armature", "effort_limit", "velocity_limit"):
        value = actuator[field]
        if field == "effort_limit" and isinstance(value, Mapping):
            names = {name for side in _SIDES for name in hands[side]["joint_names"]}
            if set(value) != names:
                raise ValueError("Dex3 named effort_limit must contain exactly both hands' joints")
            for name, effort in value.items():
                _finite(effort, f"actuator.effort_limit.{name}", positive=True)
        else:
            _finite(value, f"actuator.{field}", positive=True)


def _validate_revo2(config: Mapping[str, Any]) -> None:
    if "controller" in config:
        raise ValueError("Revo2 hand config must omit controller")
    _validate_durations(config)
    hands = _mapping(config.get("hands"), "hands")
    if set(hands) != set(_SIDES):
        raise ValueError("Revo2 config must define exactly left and right hands")
    poses = _mapping(config.get("sim_only_poses"), "sim_only_poses")
    if set(poses) != {"open", "preshape", "close", "carry"}:
        raise ValueError("Revo2 sim_only_poses must declare open, preshape, close, and carry")
    for pose, channels in poses.items():
        values = _mapping(channels, f"sim_only_poses.{pose}")
        if set(values) != set(CHANNELS):
            raise ValueError(f"Revo2 pose {pose} must name all six channels")
        for channel in CHANNELS:
            value = _finite(values[channel], f"sim_only_poses.{pose}.{channel}")
            if not 0.0 <= value <= 1.0:
                raise ValueError(f"Revo2 pose {pose}.{channel} must be within [0, 1]")
    for side in _SIDES:
        hand = _mapping(hands[side], f"hands.{side}")
        independent = _mapping(hand.get("independent_joint_by_channel"), f"hands.{side}.independent_joint_by_channel")
        limits = _mapping(hand.get("joint_limits_rad"), f"hands.{side}.joint_limits_rad")
        if set(independent) != set(CHANNELS) or len(set(independent.values())) != len(CHANNELS):
            raise ValueError(f"Revo2 {side} must map each channel to a unique joint")
        if set(limits) != set(independent.values()):
            raise ValueError(f"Revo2 {side} limits must name each independent joint")
        for name in independent.values():
            _limits(limits[name], f"hands.{side}.joint_limits_rad.{name}")
    mimic = _mapping(config.get("mimic"), "mimic")
    if len(mimic) != 5:
        raise ValueError("Revo2 config must provide five mimic joints")
    for child, relation in mimic.items():
        if not isinstance(child, str) or not child:
            raise ValueError("Revo2 mimic joint suffixes must be nonempty")
        values = _mapping(relation, f"mimic.{child}")
        if set(values) != {"parent", "multiplier", "offset"} or not isinstance(values["parent"], str):
            raise ValueError(f"Revo2 mimic {child} must declare parent, multiplier, and offset")
        _finite(values["multiplier"], f"mimic.{child}.multiplier")
        _finite(values["offset"], f"mimic.{child}.offset")
    actuator = _mapping(config.get("actuator"), "actuator")
    if set(actuator) != {"joint_name_patterns", "stiffness", "damping"}:
        raise ValueError("Revo2 actuator schema differs from its existing exact configuration")
    for field in ("stiffness", "damping"):
        _finite(actuator[field], f"actuator.{field}", positive=True)


def validate_hand_config(config: Mapping[str, Any]) -> None:
    """Validate the explicit Dex3 schema or the existing discriminator-free Revo2 schema."""
    if not isinstance(config, Mapping):
        raise TypeError("hand config must be a mapping")
    if config.get("controller") == "dex3":
        _validate_dex3(config)
    else:
        _validate_revo2(config)


def create_hand_controller(config: Mapping[str, Any], *, side: str, dt: float = 0.02) -> HandController | Dex3Hand:
    """Create one side's simulation-only controller after validating its named config."""
    validate_hand_config(config)
    if config.get("controller") == "dex3":
        return Dex3Hand(config, side=side, control_dt=dt)
    return HandController(config, side=side, control_dt=dt)


def initial_hand_targets(config: Mapping[str, Any]) -> dict[str, float]:
    """Resolve the exact open-pose targets used for a scene's initial joint positions."""
    validate_hand_config(config)
    result: dict[str, float] = {}
    if config.get("controller") == "dex3":
        for side in _SIDES:
            hand = config["hands"][side]
            result.update({name: float(value) for name, value in hand["open_targets_rad"].items()})
        return result
    for side in _SIDES:
        hand = config["hands"][side]
        for channel, name in hand["independent_joint_by_channel"].items():
            lo, hi = hand["joint_limits_rad"][name]
            result[name] = float(lo) + float(config["sim_only_poses"]["open"][channel]) * (float(hi) - float(lo))
        result.update(expand_mimic({name: result[name] for name in hand["independent_joint_by_channel"].values()}, side))
    return result


def public_hand_context(config: Mapping[str, Any]) -> dict[str, object]:
    """Return an explicit, path-free hand profile suitable for public model context."""
    validate_hand_config(config)
    actuator = config["actuator"]
    context: dict[str, object] = {
        "controller": str(config.get("controller", "revo2")),
        "stage_duration_s": {stage: float(config["stage_duration_s"][stage]) for stage in _STAGES},
        "actuator": {key: (list(value) if key == "joint_name_patterns" else
                           {name: float(effort) for name, effort in value.items()} if isinstance(value, Mapping)
                           else float(value)) for key, value in actuator.items()},
        "hands": {},
    }
    public_hands: dict[str, object] = {}
    if config.get("controller") == "dex3":
        context.update(
            mode_targets=dict(config["mode_targets"]),
            preset_provenance=str(config["preset_provenance"]),
            calibration_description=str(config["calibration_description"]),
        )
        for side in _SIDES:
            hand = config["hands"][side]
            public_hands[side] = {
                "joint_names": list(hand["joint_names"]),
                "joint_limits_rad": {name: list(hand["joint_limits_rad"][name]) for name in hand["joint_names"]},
                "open_targets_rad": {name: float(hand["open_targets_rad"][name]) for name in hand["joint_names"]},
                "close_targets_rad": {name: float(hand["close_targets_rad"][name]) for name in hand["joint_names"]},
                "tcp": {key: (list(value) if isinstance(value, (list, tuple)) else value) for key, value in hand["tcp"].items()},
            }
    else:
        for side in _SIDES:
            hand = config["hands"][side]
            names = hand["independent_joint_by_channel"]
            public_hands[side] = {
                "channel_order": list(CHANNELS),
                "independent_joint_by_channel": dict(names),
                "joint_limits_rad": {name: list(hand["joint_limits_rad"][name]) for name in names.values()},
                "tcp": {key: (list(value) if isinstance(value, (list, tuple)) else value) for key, value in hand["tcp"].items()},
            }
        context["sim_only_poses"] = {pose: {channel: float(value) for channel, value in values.items()} for pose, values in config["sim_only_poses"].items()}
    context["hands"] = public_hands
    return context
