"""Provider-neutral sequence review and planning handler for a spawned worker."""
from __future__ import annotations

from concurrent.futures import CancelledError
from dataclasses import asdict, replace
import base64
import io
from typing import Mapping

from atlas_harness.core.model_decision import DecisionContext, parse_review
from atlas_harness.core.task_definition import TaskDefinition, TaskSpec
from atlas_harness.core.vlm_agent import VlmAgent
from .agent_tools import SnapshotTools
from .workers import NonRetryableWorkError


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
        identity = DecisionContext(
            *(context[key] for key in ("episode_id", "attempt_id", "spec_version")),
            task_id=definition.task_id, definition_digest=definition.definition_digest,
        )
        sources = tuple(row[0] for row in captures)
        seen = set()
        media = []
        for source, frame, _ in captures:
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
        context["frames"] = [
            {**asdict(source), "measured_tcp_w": tcp.tolist(),
             "camera_position_w": frame.camera_position.tolist(),
             "camera_quaternion_ros_wxyz": frame.camera_quaternion_wxyz.tolist()}
            for source, frame, tcp in captures
        ]

        def run(role, role_context):
            check_cancelled()
            tools = SnapshotTools(role_context, captures, sam3=self.sam3,
                                  demo_reader=self.demo_reader if "demo" in self.media_scopes else None)
            agent = VlmAgent(self.client, self.roles, tools.tools, tool_schemas=tools.schemas,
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
