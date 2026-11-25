"""Shared robot configuration checks for Isaac task plugins.

This module deliberately has no Isaac imports so launcher preflight remains lazy.
"""

from __future__ import annotations

from typing import Any, Mapping

from ..hands import initial_hand_targets, validate_hand_config


def resolved_initial_hand_targets(hand: Mapping[str, Any]) -> dict[str, float]:
    """Resolve named open targets without importing Isaac or assuming a hand type."""
    return initial_hand_targets(hand)


def hand_actuator_config(hand: Mapping[str, Any]) -> dict[str, object]:
    """Return the explicit actuator fields consumed by Isaac scene construction."""
    validate_hand_config(hand)
    actuator = hand["actuator"]
    result: dict[str, object] = {
        "joint_names_expr": list(actuator["joint_name_patterns"]),
        "stiffness": float(actuator["stiffness"]),
        "damping": float(actuator["damping"]),
    }
    if hand.get("controller") == "dex3":
        result.update(
            armature=float(actuator["armature"]),
            effort_limit_sim=float(actuator["effort_limit"]),
            velocity_limit_sim=float(actuator["velocity_limit"]),
        )
    return result


def validate_robot_config(robot: Mapping[str, Any]) -> None:
    """Validate tracker/hand configuration name contracts without importing Isaac."""
    body = robot["body"]
    hand = robot["hand"]
    body_names = list(body["joint_names"])
    required_body_maps = (
        "default_joint_pos", "stiffness", "damping", "armature", "action_scale",
        "effort_limit", "velocity_limit",
    )
    expected = set(body_names)
    if len(body_names) != 29 or len(expected) != 29:
        raise ValueError("g1_body.yaml must define 29 unique canonical body joint names")
    for field in required_body_maps:
        actual = set(body[field])
        if actual != expected:
            raise ValueError(
                f"g1 body {field} names differ from joint_names: "
                f"missing={sorted(expected - actual)}, extra={sorted(actual - expected)}"
            )
    validate_hand_config(hand)
