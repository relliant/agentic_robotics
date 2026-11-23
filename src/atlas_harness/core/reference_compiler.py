"""Explicit temporal cuts of recovered references, without generating motion."""
from __future__ import annotations

from dataclasses import replace
from typing import Mapping

import numpy as np

from .reference_manager import REFERENCE_HZ, ReferenceMotion
from .task_compiler import PHASES
from .task_executor import Stage

_EXECUTION_FIELDS = frozenset({"root_body", "support_bodies", "transition_limits", "safe_stops",
                               "hold_motion", "execution_stages", "demo_phase"})


def slice_reference_motion(motion: ReferenceMotion, *, motion_id: str, start_s: float,
                           end_s: float, allowed_successors=(), support_phase=None,
                           execution: Mapping | None = None) -> ReferenceMotion:
    """Keep actual 50 Hz frames in [start_s, end_s), on the source timeline.

    Cuts do not interpolate new endpoints, freeze a moving pose, infer foot
    support, or retain obsolete transition promises. Execution annotations are
    supplied explicitly; the runtime still checks numerical joins.
    """
    if not isinstance(motion_id, str) or not motion_id.strip() or motion_id == motion.motion_id:
        raise ValueError("a cut needs a distinct nonempty motion_id")
    if any(isinstance(x, bool) or not isinstance(x, (int, float)) or not np.isfinite(x)
           for x in (start_s, end_s)):
        raise ValueError("cut times must be finite seconds")
    times = motion.timestamps
    if len(times) > 1 and not np.allclose(np.diff(times), 1 / REFERENCE_HZ, rtol=0, atol=1e-8):
        raise ValueError("resample the source to 50 Hz before cutting")
    if start_s < times[0] - 1e-9 or end_s > times[-1] + 1 / REFERENCE_HZ + 1e-9 or end_s <= start_s:
        raise ValueError("cut must lie within the source sample interval")
    indices = np.flatnonzero((times >= start_s - 1e-9) & (times < end_s - 1e-9))
    if not len(indices):
        raise ValueError("cut contains no source frames")
    successors = tuple(allowed_successors)
    if (isinstance(allowed_successors, (str, bytes))
            or any(not isinstance(x, str) or not x for x in successors)
            or len(set(successors)) != len(successors)):
        raise ValueError("successors must explicitly name unique reference IDs")
    if support_phase is None:
        phases = tuple(motion.support_phase[i] for i in indices)
    elif isinstance(support_phase, str):
        phases = (support_phase,) * len(indices)
    else:
        phases = tuple(support_phase)
    if len(phases) != len(indices) or any(not isinstance(x, str) or not x for x in phases):
        raise ValueError("support annotations must explicitly cover the selected frames")
    execution = {} if execution is None else execution
    if not isinstance(execution, Mapping) or set(execution) - _EXECUTION_FIELDS:
        raise ValueError("unsupported execution annotation")
    stages = execution.get("execution_stages", ())
    if isinstance(stages, (str, bytes)) or any(s not in {stage.value for stage in Stage} for s in stages):
        raise ValueError("unknown execution stage")
    phase = execution.get("demo_phase")
    if phase is not None and (phase not in PHASES or not motion.metadata.get("source_demo_id")):
        raise ValueError("a demo phase requires a bound source demo")
    metadata = {key: value for key, value in motion.metadata.items() if key not in _EXECUTION_FIELDS}
    metadata.update(execution)
    metadata.update({"source_reference_id": motion.metadata.get("source_reference_id", motion.motion_id),
                     "slice_parent_id": motion.motion_id, "source_interval_s": [float(start_s), float(end_s)],
                     "source_frame_range": [int(indices[0]), int(indices[-1]) + 1],
                     "selected_interval_s": [float(times[indices[0]]), float(times[indices[-1]])]})
    arrays = {name: getattr(motion, name)[indices] for name in
              ("timestamps", "joint_pos", "joint_vel", "body_pos", "body_quat", "body_lin_vel", "body_ang_vel")}
    return replace(motion, motion_id=motion_id, support_phase=phases,
                   allowed_successors=successors, metadata=metadata, **arrays)
