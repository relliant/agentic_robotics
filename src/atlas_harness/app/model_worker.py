"""Provider-neutral sequence review and planning handler for a spawned worker."""
from __future__ import annotations

from concurrent.futures import CancelledError
from dataclasses import asdict, replace
import base64
import io
import math
from typing import Any, Mapping

import numpy as np

from atlas_harness.core.model_decision import DecisionContext, parse_review
from atlas_harness.core.task_definition import freeze
from atlas_harness.core.task_definition import TaskDefinition, TaskSpec
from atlas_harness.core.vlm_agent import VlmAgent
from .agent_tools import SnapshotTools
from .workers import NonRetryableWorkError


def _pose_mapping(value: Any) -> Mapping[str, Mapping[str, tuple[float, ...]]]:
    """Make same-capture measured world poses public without inventing legacy data."""
    if not isinstance(value, Mapping) or set(value) != {"left_tcp", "right_tcp", "pelvis"}:
        raise ValueError("measured_poses_world must name left_tcp, right_tcp, and pelvis")
    parsed = {}
    for name, pose in value.items():
        if not isinstance(pose, Mapping) or set(pose) != {"position_m", "quaternion_wxyz"}:
            raise ValueError("measured pose requires position_m and quaternion_wxyz")
        position, quaternion = pose["position_m"], pose["quaternion_wxyz"]
        if (not isinstance(position, (list, tuple)) or len(position) != 3
                or not isinstance(quaternion, (list, tuple)) or len(quaternion) != 4
                or any(type(item) not in {int, float} or not math.isfinite(item) for item in (*position, *quaternion))):
            raise ValueError("measured pose fields must be finite vectors")
        norm = math.hypot(*(float(item) for item in quaternion))
        if not math.isfinite(norm) or norm <= 1e-12:
            raise ValueError("measured pose quaternion_wxyz must have nonzero finite norm")
        normalized = tuple(float(item) / norm for item in quaternion)
        parsed[name] = {"position_m": tuple(float(item) for item in position),
                        "quaternion_wxyz": tuple(-item for item in normalized) if normalized[0] < 0 else normalized}
    return freeze(parsed)


class ModelJobHandler:
    """Inject an already configured ModelClient in a worker factory.

    Construction/import never selects a provider, reads credentials or contacts
    a service. Media scopes default empty: robot images are then refused before
    any request. Optional SAM3/demo functions are local read/analysis tools.
    """
    def __init__(self, client, roles: Mapping, *, media_scopes=(), sam3=None, demo_reader=None):
        self.client, self.roles = client, roles
        self.media_scopes = tuple(media_scopes)
        self.sam3, self.demo_reader = sam3, demo_reader
        self._progress = None
        self._cancel = None

    def set_cancel_event(self, cancel):
        """Use the worker shutdown event between roles and provider/tool rounds."""
        self._cancel = cancel

    def set_progress_callback(self, callback):
        """Attach the worker's best-effort public activity sink."""
        self._progress = callback

    def __call__(self, job, *, cancel=None):
        cancel = self._cancel if cancel is None else cancel

        def check_cancelled():
            if VlmAgent._cancelled(cancel):
                raise CancelledError("model job cancelled")

        check_cancelled()
        if "robot_rgb" not in self.media_scopes:
            raise PermissionError("robot_rgb media scope is not configured; no model request sent")
        captures = tuple(job["captures"])
        if not captures:
            raise ValueError("planning needs a captured frame")
        from PIL import Image
        context = dict(job["context"])
        definition = TaskDefinition.from_public_context(context["task_definition"])
        current_spec = TaskSpec(**context["task_spec"])
        if (current_spec.task_id, current_spec.definition_digest, current_spec.version) != (
                definition.task_id, definition.definition_digest, context["spec_version"]):
            raise ValueError("worker task specification does not match task identity/current version")
        if (context.get("task_id"), context.get("definition_digest")) != (
                definition.task_id, definition.definition_digest):
            raise ValueError("worker context task identity does not match task definition")
        identity = DecisionContext(
            *(context[key] for key in ("episode_id", "attempt_id", "spec_version")),
            task_id=definition.task_id, definition_digest=definition.definition_digest,
        )
        if definition.control_mode in {1, 2} and any(not isinstance(row, (list, tuple)) or len(row) != 4 for row in captures):
            raise ValueError("sparse planning requires same-observation measured_poses_world captures")
        sources = tuple(row[0] for row in captures)
        seen = set()
        media = []
        frame_context = []
        for row in captures:
            if not isinstance(row, (list, tuple)) or len(row) not in {3, 4}:
                raise ValueError("capture must contain legacy source/frame/tcp or extended world poses")
            source, frame, tcp = row[:3]
            tcp_array = np.asarray(tcp, dtype=float)
            if tcp_array.shape != (2, 3) or not np.isfinite(tcp_array).all():
                raise ValueError("captured measured TCP must be a finite [2,3] world array")
            poses = None if len(row) == 3 else _pose_mapping(row[3])
            if poses is not None and (not np.array_equal(np.asarray(poses["left_tcp"]["position_m"]), tcp_array[0])
                                      or not np.array_equal(np.asarray(poses["right_tcp"]["position_m"]), tcp_array[1])):
                raise ValueError("measured world TCP poses must match the capture TCP positions")
            if (source.context != identity or source.frame_id in seen
                    or source.frame_id != frame.frame_id or source.timestamp_s != frame.timestamp
                    or source.context.episode_id != frame.episode_id
                    or source.context.spec_version != frame.spec_version):
                raise ValueError("capture metadata mismatch")
            seen.add(source.frame_id)
            buffer = io.BytesIO()
            Image.fromarray(frame.rgb).save(buffer, format="JPEG", quality=85)
            media.append({"scope": "robot_rgb", "media_type": "image/jpeg",
                          "data": base64.b64encode(buffer.getvalue()).decode("ascii"),
                          "frame_id": source.frame_id, "timestamp_s": source.timestamp_s})
            public = {**asdict(source), "measured_tcp_w": tcp_array.tolist(),
                      "camera_position_w": frame.camera_position.tolist(),
                      "camera_quaternion_ros_wxyz": frame.camera_quaternion_wxyz.tolist()}
            if poses is not None:
                public["measured_poses_world"] = poses
            frame_context.append(public)
        context["frames"] = frame_context

        def run(role, role_context):
            check_cancelled()
            tools = SnapshotTools(role_context, captures, sam3=self.sam3,
                                  demo_reader=self.demo_reader if "demo" in self.media_scopes else None)
            # Sparse control deliberately has no reference/navigation tools, and
            # demo reading is absent without an authorized bound reader.  Filter
            # only those intentionally unavailable role declarations per job;
            # unknown names remain VlmAgent validation errors.
            role_config = dict(self.roles[role])
            intentionally_unavailable = {"read_reference_metadata", "enumerate_navigation_candidates",
                                         "read_demo_segment"}
            configured = tuple(role_config.get("allowed_tools", ()))
            role_config["allowed_tools"] = [name for name in configured
                                            if name in tools.tools or name not in intentionally_unavailable]
            roles = {**self.roles, role: role_config}
            agent = VlmAgent(self.client, roles, tools.tools, tool_schemas=tools.schemas,
                             allowed_media_scopes=self.media_scopes, progress=self._progress)
            result = agent.run(role, role_context, media=media, cancel=cancel)
            check_cancelled()
            if result.status == "cancelled":
                raise CancelledError(result.reason)
            if result.fatal or (role == "online_planner" and result.status == "error"):
                raise NonRetryableWorkError(result.reason)
            if result.status != "complete":
                raise RuntimeError(result.reason)
            return result

        current_definition = replace(definition, spec=current_spec)
        result = {}
        errors = []
        parsed_evidence = ()
        context["model_review"] = {"status": "unavailable", "reason": "review unavailable"}
        context["recent_evidence"] = []
        try:
            review = run("outcome_reviewer", context)
            parsed_evidence = parse_review(review.output, sources, identity, current_definition).evidence
            result["review"] = review.output
            context["model_review"] = review.output
            context["recent_evidence"] = [asdict(item) for item in parsed_evidence]
        except CancelledError:
            raise
        except (PermissionError, NonRetryableWorkError, KeyError, TypeError, ValueError, RuntimeError) as exc:
            error = f"{type(exc).__name__}: {exc}"[:512]
            errors.append({"role": "outcome_reviewer", "error": error})
            context["model_review"] = {"status": "unavailable", "reason": error}

        if context.get("request_revision"):
            try:
                from atlas_harness.core.model_revision import parse_patch, paired_revision_evidence
                proposed = run("slow_refiner", context)
                if proposed.output.get("status") == "proposal":
                    spec = current_spec
                    patch = parse_patch(proposed.output, spec)
                    updates = {key: value for key, value in asdict(patch).items()
                               if key != "base_version" and value is not None}
                    # Retired predicate_params-only compatibility output is a no-op:
                    # do not manufacture a candidate version, invoke a scorer, or stage it.
                    if updates:
                        candidate = replace(spec, **updates, version=spec.version + 1)
                        comparison_context = {**context, "incumbent": asdict(spec), "candidate": asdict(candidate)}
                        scores = run("revision_scorer", comparison_context)
                        if scores.output.get("status") == "proposal":
                            paired_revision_evidence(scores.output, sources, identity, parsed_evidence)
                            result["revision"] = {"patch": proposed.output, "comparison": scores.output}
            except CancelledError:
                raise
            except (PermissionError, NonRetryableWorkError, KeyError, TypeError, ValueError, RuntimeError) as exc:
                errors.append({"role": "revision", "error": f"{type(exc).__name__}: {exc}"[:512]})
        context["auxiliary_errors"] = errors
        # No auxiliary role can turn its unknown/invalid output into a planner veto.
        decision = run("online_planner", context)
        result["decision"] = decision.output
        if errors:
            result["auxiliary_errors"] = tuple(errors)
        return result

    def close(self):
        error = None
        for resource in (self.demo_reader, self.sam3, self.client):
            close = getattr(resource, "close", None)
            if callable(close):
                try:
                    close()
                except Exception as exc:
                    error = exc
        if error is not None:
            raise error
