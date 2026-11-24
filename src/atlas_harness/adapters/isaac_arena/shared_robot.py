"""Shared robot configuration checks for Isaac task plugins.

This module deliberately has no Isaac imports so launcher preflight remains lazy.
"""

from __future__ import annotations

from typing import Any, Mapping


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
    for side in ("left", "right"):
        independent = hand["hands"][side]["independent_joint_by_channel"]
        limits = hand["hands"][side]["joint_limits_rad"]
        if len(independent) != 6 or set(independent.values()) != set(limits):
            raise ValueError(f"{side} Revo2 config must map six channels to six limited joints")
