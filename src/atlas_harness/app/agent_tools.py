"""Read-only tools bound to one captured job, never to live simulator objects."""
from __future__ import annotations

from copy import deepcopy
from typing import Any, Callable, Mapping


class SnapshotTools:
    def __init__(self, context: Mapping[str, Any], captures=(), *, sam3: Callable | None = None,
                 demo_reader: Callable | None = None):
        self._context = deepcopy(dict(context))
        self._captures = {row[0].frame_id: row[1] for row in captures}
        self._sam3, self._demo_reader = sam3, demo_reader
        mode = self._context.get("task_definition", {}).get("control_mode", 7)
        sparse = mode in {1, 2}
        self.tools = {
            "read_recent_evidence": self.read_recent_evidence,
            "read_task_spec": self.read_task_spec,
            "read_attempt_summaries": self.read_attempt_summaries,
            "run_sam3_on_cached_frame": self.run_sam3_on_cached_frame,
        }
        self.schemas = {
            "read_recent_evidence": {}, "read_task_spec": {}, "read_attempt_summaries": {},
            "run_sam3_on_cached_frame": {"frame_id": int, "phrase": str},
        }
        if not sparse:
            self.tools.update({"read_reference_metadata": self.read_reference_metadata,
                               "enumerate_navigation_candidates": self.enumerate_navigation_candidates})
            self.schemas.update({"read_reference_metadata": {"reference_id": str},
                                 "enumerate_navigation_candidates": {}})
        if self._demo_reader is not None:
            self.tools["read_demo_segment"] = self.read_demo_segment
            self.schemas["read_demo_segment"] = {"start_s": float, "end_s": float, "count": int}

    def read_recent_evidence(self):
        return deepcopy(self._context.get("recent_evidence", []))

    def read_task_spec(self):
        """Read the task instruction and identity already supplied in task_spec; no images."""
        return deepcopy(self._context["task_spec"])

    def read_attempt_summaries(self):
        return deepcopy(self._context.get("attempt_summaries", []))

    def read_reference_metadata(self, reference_id: str):
        """Read one existing reference_catalog entry: provenance/timing metadata, not video frames."""
        return deepcopy(self._context["reference_catalog"][reference_id])

    def enumerate_navigation_candidates(self):
        """Read scheduled endpoints and measured-root offsets; never select a skill."""
        root_xy = deepcopy(self._context.get("root_xy"))
        root_heading = self._context.get("root_heading")
        anchor_xy = deepcopy(self._context.get("schedule_anchor_xy"))
        anchor_heading = self._context.get("schedule_anchor_heading")
        if root_xy is None or root_heading is None or anchor_xy is None or anchor_heading is None:
            return {"status": "unknown", "root_xy": root_xy, "root_heading": root_heading,
                    "schedule_anchor_xy": anchor_xy, "schedule_anchor_heading": anchor_heading,
                    "candidates": [], "clearance_status": "unknown",
                    "reason": "measured root or reference scheduling anchor is absent from this capture"}
        return {
            "status": "observed", "root_xy": root_xy, "root_heading": root_heading,
            "schedule_anchor_xy": anchor_xy, "schedule_anchor_heading": anchor_heading,
            "root_tracking_offset_xy": deepcopy(self._context.get("root_tracking_offset_xy")),
            "root_tracking_heading_error": self._context.get("root_tracking_heading_error"),
            "endpoint_frame": "world_z_up_m",
            "endpoint_basis": "scheduled_reference_transition",
            "relative_pose_basis": "measured_root",
            "candidates": deepcopy(self._context.get("navigation_candidates", [])),
            "clearance_status": "unknown",
            "reason": "no live observed-space clearance envelope is bound to this snapshot tool",
        }

    def read_demo_segment(self, start_s: float, end_s: float, count: int):
        """Read count PTS-labelled RGB samples evenly across the authorized interval.

        Choose any positive count; only the actual number of available source
        frames limits the result. Use a narrower interval for detailed boundaries.
        """
        import math
        if (any(isinstance(v, bool) or not math.isfinite(v) for v in (start_s, end_s))
                or not 0 <= start_s < end_s <= self._context.get("demo_duration_s", 0)):
            raise ValueError("segment outside the authorized demo timeline")
        if self._demo_reader is None:
            return {"status": "unknown", "reason": "no bound demo reader"}
        if type(count) is not int or count < 1:
            raise ValueError("frame count must be positive")
        return self._demo_reader(self._context["demo_id"], start_s, end_s, count=count)

    def run_sam3_on_cached_frame(self, frame_id: int, phrase: str):
        if type(frame_id) is not int or frame_id not in self._captures:
            raise ValueError("frame not in this captured job")
        if not isinstance(phrase, str) or not phrase.strip():
            raise ValueError("phrase must be nonempty")
        if self._sam3 is None:
            return {"status": "unknown", "reason": "SAM3 tool not configured", "frame_id": frame_id}
        # An injected adapter may return masks/geometry summaries; this tool never
        # turns them into grip/support/completion predicates.
        return self._sam3(self._captures[frame_id], phrase)
