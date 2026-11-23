"""Prepare compiled official task references in memory from formal source motions."""
from __future__ import annotations

from dataclasses import replace
from pathlib import Path
from types import MappingProxyType
from typing import Mapping

import numpy as np

from atlas_harness.core.reference_compiler import slice_reference_motion
from atlas_harness.core.reference_manager import REFERENCE_HZ, reorder_motion_layout
from atlas_harness.core.task_compiler import CompiledTask
from atlas_harness.storage.motions import load_reference_motion
from atlas_harness.storage.reference_catalog import ReferenceCatalog, _validate_execution

_PHASE_STAGES = {
    "reach": ("BIMANUAL_REACH", "HOLD"),
    "contact": ("CLOSE",),
    "lift": ("LIFT",),
    "carry": ("CARRY",),
    "place": ("ALIGN_PLACE", "LOWER_TO_SUPPORT"),
    "release": ("RELEASE",),
    "retreat": ("RETREAT",),
}


def _source_path(value: str | Path, root: Path) -> Path:
    path = Path(value)
    return path if path.is_absolute() else root / path


def prepare_task_catalog(
    base_catalog: ReferenceCatalog,
    compiled: CompiledTask,
    source_references: Mapping[str, str | Path],
    *,
    project_root: str | Path,
) -> ReferenceCatalog:
    """Add exact CompiledTask cuts of accepted formal sources to a catalog.

    This performs schema/provenance/layout validation only. It neither qualifies
    support/contact nor writes generated references. Adjacent cuts retain their
    common source world coordinates and half-open frame intervals.
    """
    if not isinstance(source_references, Mapping) or not source_references:
        raise ValueError("source_references must map source IDs to formal motion stems")
    root = Path(project_root).resolve()
    loaded = {}
    for source_id, value in source_references.items():
        if not isinstance(source_id, str) or not source_id or not isinstance(value, (str, Path)):
            raise ValueError("source references require nonempty IDs and paths")
        motion = load_reference_motion(_source_path(value, root))
        if motion.motion_id != source_id:
            raise ValueError(f"source reference ID mismatch for {source_id}")
        if motion.metadata.get("source_demo_id") != compiled.demo_id:
            raise ValueError(f"{source_id} is not from compiled demo {compiled.demo_id}")
        if len(motion.timestamps) > 1 and not np.allclose(
                np.diff(motion.timestamps), 1.0 / REFERENCE_HZ, rtol=0.0, atol=1e-8):
            raise ValueError(f"{source_id} is not on the 50 Hz reference clock")
        loaded[source_id] = reorder_motion_layout(
            motion, joint_names=base_catalog.motions[base_catalog.initial_hold_id].joint_names,
            body_names=base_catalog.motions[base_catalog.initial_hold_id].body_names)

    prepared = dict(base_catalog.motions)
    initial_hold = base_catalog.motions[base_catalog.initial_hold_id]
    post_wait_id = f"{base_catalog.initial_hold_id}_post_release_wait"
    if post_wait_id in prepared:
        raise ValueError(f"duplicate post-release wait ID {post_wait_id}")
    prepared[post_wait_id] = replace(
        initial_hold, motion_id=post_wait_id, allowed_successors=(post_wait_id,),
        metadata={**initial_hold.metadata, "execution_scope": "post_release_wait",
                  "execution_stages": ("VERIFY_DONE",), "carrying": False,
                  "derived_from_reference_id": initial_hold.motion_id,
                  "post_release_observation_only": True})
    entry_limits = initial_hold.metadata.get("transition_limits")
    if not isinstance(entry_limits, Mapping):
        raise ValueError("initial hold must provide numerical reference-entry limits")
    cut_ids = []
    for segment in compiled.segments:
        source = loaded.get(segment.reference_id)
        if source is None:
            raise ValueError(f"compiled segment names unavailable full source {segment.reference_id}")
        cut_id = f"{source.motion_id}_{segment.phase}"
        if cut_id in prepared or cut_id in cut_ids:
            raise ValueError(f"duplicate prepared reference ID {cut_id}")
        cut_ids.append(cut_id)

    for index, (segment, cut_id) in enumerate(zip(compiled.segments, cut_ids, strict=True)):
        source = loaded[segment.reference_id]
        successor = (cut_ids[index + 1],) if index + 1 < len(cut_ids) else ()
        root_body = str(source.metadata.get("root_body", "pelvis"))
        if root_body not in source.body_names:
            raise ValueError(f"{source.motion_id} has no named pelvis/root body")
        prepared[cut_id] = slice_reference_motion(
            source, motion_id=cut_id, start_s=segment.start_s, end_s=segment.end_s,
            allowed_successors=successor,
            execution={
                "root_body": root_body,
                "support_bodies": (),
                "transition_limits": dict(entry_limits),
                "safe_stops": (),
                "execution_stages": _PHASE_STAGES[segment.phase],
                "demo_phase": segment.phase,
            },
        )
        metadata = {**prepared[cut_id].metadata,
                    "execution_scope": "official_task_reference",
                    "reference_authority": "official_dataset",
                    "compiled_hand_stage": segment.hand_stage,
                    "support_status": "unknown"}
        prepared[cut_id] = prepared[cut_id].__class__(
            motion_id=prepared[cut_id].motion_id, timestamps=prepared[cut_id].timestamps,
            joint_names=prepared[cut_id].joint_names, body_names=prepared[cut_id].body_names,
            joint_pos=prepared[cut_id].joint_pos, joint_vel=prepared[cut_id].joint_vel,
            body_pos=prepared[cut_id].body_pos, body_quat=prepared[cut_id].body_quat,
            body_lin_vel=prepared[cut_id].body_lin_vel,
            body_ang_vel=prepared[cut_id].body_ang_vel,
            support_phase=prepared[cut_id].support_phase,
            allowed_successors=prepared[cut_id].allowed_successors, metadata=metadata)

    hold_ids = base_catalog.hold_ids + (post_wait_id,)
    _validate_execution(prepared, hold_ids)
    return ReferenceCatalog(MappingProxyType(prepared), hold_ids, base_catalog.initial_hold_id)
