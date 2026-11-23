"""Load direct reference paths and explicit execution annotations from YAML.

This is the existing motion index, not a resource registry or a motion planner.
No model, simulator, source discovery, or implicit resampling is invoked.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from types import MappingProxyType
from typing import Mapping

import numpy as np
import yaml

from atlas_harness.core.reference_manager import (
    FUTURE_FRAMES,
    REFERENCE_HZ,
    ReferenceManager,
    ReferenceMotion,
    reorder_motion_layout,
)
from .motions import load_reference_motion


@dataclass(frozen=True)
class ReferenceCatalog:
    motions: Mapping[str, ReferenceMotion]
    hold_ids: tuple[str, ...]
    initial_hold_id: str

    def manager(self) -> ReferenceManager:
        return ReferenceManager(self.motions, hold_ids=self.hold_ids)

    def model_metadata(self) -> dict:
        return {key: {**motion.model_metadata(), "is_hold": key in self.hold_ids}
                for key, motion in self.motions.items()}


def _ids(value, label: str) -> tuple[str, ...]:
    if not isinstance(value, (tuple, list)) or any(not isinstance(x, str) or not x for x in value):
        raise ValueError(f"{label} must be a list of reference IDs")
    if len(set(value)) != len(value):
        raise ValueError(f"{label} contains duplicate IDs")
    return tuple(value)


def _validate_execution(motions, holds) -> None:
    """Validate executable identity and numerical bridge facts, not task policy.

    Stage annotations, support labels and predecessor/successor/stop graphs remain
    honest catalog descriptions.  Their absence does not qualify or disqualify a
    model-selected reference.
    """
    del holds
    for name, motion in motions.items():
        meta = motion.metadata
        root = meta.get("root_body")
        if root is not None and root not in motion.body_names:
            raise ValueError(f"{name} names a missing root body")
        supports = meta.get("support_bodies", ())
        if (not isinstance(supports, (list, tuple))
                or any(not isinstance(item, str) or item not in motion.body_names for item in supports)):
            raise ValueError(f"{name} names invalid support bodies")
        limits = meta.get("transition_limits")
        keys = ("max_support_drift_m", "max_joint_jump_rad", "max_velocity_jump")
        if limits is not None and (not isinstance(limits, Mapping) or any(
                type(limits.get(key)) not in (int, float) or not np.isfinite(limits[key]) or limits[key] < 0
                for key in keys)):
            raise ValueError(f"{name} has invalid transition limits")
        if "source_interval_s" in meta:
            interval = np.asarray(meta["source_interval_s"], dtype=np.float64)
            if interval.shape != (2,) or not np.all(np.isfinite(interval)) or interval[1] < interval[0]:
                raise ValueError(f"{name} has an invalid source interval")


def load_reference_catalog(path: str | Path, *, project_root: str | Path) -> ReferenceCatalog:
    """Load configured files relative to the explicit project root, never cwd."""
    root = Path(project_root).resolve()
    path = Path(path)
    path = path if path.is_absolute() else root / path
    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(document, Mapping):
        raise ValueError("reference configuration must be an object")
    if (document.get("reference_hz") != REFERENCE_HZ or document.get("future_frames") != FUTURE_FRAMES
            or document.get("quaternion_convention") != "wxyz" or document.get("world_frame") != "right_handed_z_up"):
        raise ValueError("reference configuration must declare 50 Hz, future6 and Z-up/wxyz")
    entries = document.get("motions")
    if not isinstance(entries, Mapping) or not entries:
        raise ValueError("reference catalog is empty; import real FK-complete motions and explicit skills first")
    motions = {}
    for name, value in entries.items():
        if not isinstance(name, str) or not name or not isinstance(value, str) or not value:
            raise ValueError("motions must map reference IDs directly to NPZ/JSON stems")
        stem = Path(value)
        motion = load_reference_motion(stem if stem.is_absolute() else root / stem)
        if motion.motion_id != name:
            raise ValueError(f"reference ID mismatch for {name}")
        if len(motion.timestamps) > 1 and not np.allclose(np.diff(motion.timestamps), .02, rtol=0, atol=1e-8):
            raise ValueError(f"{name} is not on the 50 Hz reference clock")
        motions[name] = motion
    holds = _ids(document.get("hold_ids", []), "hold_ids")
    initial = document.get("initial_hold_id")
    if not holds or set(holds) - motions.keys() or initial not in holds:
        raise ValueError("catalog needs existing hold IDs and an explicit initial hold")
    layout = motions[initial]
    motions = {
        name: reorder_motion_layout(
            motion, joint_names=layout.joint_names, body_names=layout.body_names
        )
        for name, motion in motions.items()
    }
    _validate_execution(motions, holds)
    return ReferenceCatalog(MappingProxyType(motions), holds, initial)
