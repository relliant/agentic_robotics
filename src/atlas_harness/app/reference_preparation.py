"""Prepare task-bound exact cuts without changing source provenance or ordering policy."""
from __future__ import annotations

from dataclasses import replace
from pathlib import Path
from types import MappingProxyType
from typing import Mapping

import numpy as np

from atlas_harness.core.reference_compiler import slice_reference_motion
from atlas_harness.core.reference_manager import REFERENCE_HZ, reorder_motion_layout
from atlas_harness.core.task_compiler import CompiledTask
from atlas_harness.core.task_definition import public_copy
from atlas_harness.storage.motions import load_reference_motion
from atlas_harness.storage.reference_catalog import ReferenceCatalog, _validate_execution


def prepare_task_catalog(base_catalog: ReferenceCatalog, compiled: CompiledTask,
                         source_references: Mapping[str, str | Path], *,
                         project_root: str | Path) -> ReferenceCatalog:
    if not isinstance(source_references, Mapping) or not source_references:
        raise ValueError("source_references must map source IDs to formal motion stems")
    root = Path(project_root).resolve()
    definition = compiled.definition
    if (compiled.task_spec.task_id, compiled.task_spec.definition_digest) != (definition.task_id, definition.definition_digest):
        raise ValueError("compiled specification belongs to another task")
    binding = {"task_id": definition.task_id, "definition_digest": definition.definition_digest}
    initial_hold = base_catalog.motions[base_catalog.initial_hold_id]
    loaded = {}
    for source_id, value in source_references.items():
        path = Path(value)
        motion = load_reference_motion(path if path.is_absolute() else root / path)
        if motion.motion_id != source_id:
            raise ValueError(f"source reference ID mismatch for {source_id}")
        if len(motion.timestamps) > 1 and not np.allclose(np.diff(motion.timestamps), 1 / REFERENCE_HZ, rtol=0, atol=1e-8):
            raise ValueError(f"{source_id} is not on the 50 Hz reference clock")
        loaded[source_id] = reorder_motion_layout(motion, joint_names=initial_hold.joint_names,
                                                  body_names=initial_hold.body_names)
    # The binding is separate from, and never rewrites, source task/provenance metadata.
    prepared = {name: replace(motion, metadata={**motion.metadata, "task_binding": binding})
                for name, motion in base_catalog.motions.items()}
    hold_ids = list(base_catalog.hold_ids)
    for hold in definition.execution.get("auxiliary_holds", ()):
        hold_id = f"{initial_hold.motion_id}_{hold['suffix']}"
        if hold_id in prepared:
            raise ValueError("duplicate auxiliary hold ID")
        prepared[hold_id] = replace(initial_hold, motion_id=hold_id, allowed_successors=(hold_id,),
                                   metadata={**initial_hold.metadata, "task_binding": binding,
                                             "execution_scope": "task_auxiliary_hold",
                                             "execution_stages": (hold["stage"],),
                                             "derived_from_reference_id": initial_hold.motion_id})
        hold_ids.append(hold_id)
    entry_limits = initial_hold.metadata.get("transition_limits")
    if not isinstance(entry_limits, Mapping):
        raise ValueError("initial hold must provide numerical reference-entry limits")
    for segment in compiled.segments:
        source = loaded.get(segment.reference_id)
        if source is None:
            raise ValueError(f"compiled segment names unavailable source {segment.reference_id}")
        cut_id = f"{source.motion_id}__{segment.segment_id}"
        if cut_id in prepared:
            raise ValueError(f"duplicate prepared reference ID {cut_id}")
        root_body = str(source.metadata.get("root_body", "pelvis"))
        if root_body not in source.body_names:
            raise ValueError(f"{source.motion_id} has no named root body")
        cut = slice_reference_motion(source, motion_id=cut_id, start_s=segment.start_s, end_s=segment.end_s,
                                     execution={"root_body": root_body, "support_bodies": (),
                                                "transition_limits": dict(entry_limits), "safe_stops": (),
                                                "execution_stages": (segment.phase,), "demo_phase": segment.phase})
        prepared[cut_id] = replace(cut, metadata={**cut.metadata, "task_binding": binding,
                                                 "segment_id": segment.segment_id,
                                                 "execution_scope": "task_reference",
                                                 "compiled_hand_stages": public_copy(segment.hand_stages),
                                                 "execution_profile": segment.execution_profile,
                                                 "support_status": "unknown"})
    _validate_execution(prepared, hold_ids)
    return ReferenceCatalog(MappingProxyType(prepared), tuple(hold_ids), base_catalog.initial_hold_id)
