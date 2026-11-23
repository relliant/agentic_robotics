"""Model-selected skills over the existing nonblocking tracking composition.

No fixed stage progression, contact detector, simulator GT, or network client
lives here. The injected worker reviews captured sequences and proposes actions.
"""
from __future__ import annotations

from collections import deque
from dataclasses import asdict, dataclass, replace
from typing import Any, Mapping
import math
import numpy as np

from atlas_harness.core.geometry import quaternion_yaw
from atlas_harness.core.model_decision import DecisionContext, FrameSource, ModelAction, parse_decision, parse_review
from atlas_harness.core.reference_manager import ReferenceExhausted
from atlas_harness.core.navigation import LocalNavigator
from atlas_harness.core.outcome import OutcomeEvaluator, Truth
from atlas_harness.core.session import SessionState
from atlas_harness.core.slow_revision import SlowRevision
from atlas_harness.core.task_compiler import CompiledTask
from atlas_harness.core.task_executor import Stage
from .workers import WorkTag


@dataclass(frozen=True)
class DispatcherConfig:
    capture_every_ticks: int = 5
    observation_window_s: float = 2.0

    def __post_init__(self) -> None:
        if type(self.capture_every_ticks) is not int or self.capture_every_ticks < 1:
            raise ValueError("capture cadence must be a positive integer")
        value = self.observation_window_s
        if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
            raise ValueError("observation cache window must be finite and positive")


@dataclass
class _Execution:
    action: ModelAction
    activated: bool = False
    ticks: int = 0


@dataclass(frozen=True)
class _Proposal:
    action: ModelAction
    context: DecisionContext
    sources: tuple[FrameSource, ...]


_PHASE = {Stage.BIMANUAL_REACH: "pickup_reach", Stage.HOLD: "pickup_hold"}


class ModelDispatcher:
    """An explicitly started application; only TrackingLoop advances physics.

    Worker protocol: submit/poll/close as BackgroundWorker. A job contains only
    captured robot RGB-D/TCP, task/reference facts, prior model evidence and
    execution status. Its decision is primary; review/revision are optional
    analysis, never action permissions. See model_decision.py.
    """
    def __init__(self, tracking, compiled: CompiledTask, worker, *, initial_hold_id: str,
                 config: DispatcherConfig | None = None, session: SessionState | None = None):
        self.tracking, self.compiled, self.worker = tracking, compiled, worker
        self.config = config or DispatcherConfig()
        self.session = session or SessionState()
        self.initial_hold_id = initial_hold_id
        self.frames = deque()
        self.evaluator = OutcomeEvaluator()
        self.revision = SlowRevision()
        self.stage = Stage.OBSERVE
        self.hand_stage = "open"
        self.active: _Execution | None = None
        self.proposal: _Proposal | None = None
        self._committed: _Proposal | None = None
        self._next_execution: _Execution | None = None
        self.review = ()
        self.pending = None
        self.sequence = 0
        self.pickup_index = 0
        self.hold_ticks = 0
        self.grip_may_be_present = False
        self.release_started_s: float | None = None
        self.retreat_finished_s: float | None = None
        self.terminal = False
        self.success = False
        self.reason = "not started"
        self._started = False
        self._closed = False
        self._last_capture_tick = -1
        self._pending_retry: ModelAction | None = None
        self._revision_requested = False
        self.revisions_proposed = 0
        self.revisions_staged = 0
        self.revisions_activated = 0
        self.model_requests = 0
        self.model_errors = 0
        self.last_model_error: str | None = None
        self.actions_accepted = 0
        self.actions_activated = 0
        self.actions_rejected = 0
        self.auxiliary_errors = 0
        self.last_auxiliary_error: str | None = None
        self.last_action_error: str | None = None
        self.model_declared_finish = False

    @property
    def context(self) -> DecisionContext:
        return DecisionContext(self.session.episode_id, self.session.attempt_id, self.compiled.task_spec.version)

    @property
    def now_s(self) -> float:
        return float(self.tracking.observation.sim_time_s)

    def start(self) -> None:
        if self._started:
            raise RuntimeError("dispatcher has already started")
        refs = self.tracking.references
        if self.initial_hold_id not in refs.catalog():
            raise ValueError("initial hold is missing")
        if not refs.is_hold(self.initial_hold_id):
            raise ValueError("episode must start in a declared hold")
        self.tracking.start_episode()
        self.tracking.start_initial_reference(self.initial_hold_id)
        self.session.start_episode()
        self._begin_attempt("pickup")
        self._started = True
        self.reason = "waiting for model observation and planning"

    def _begin_attempt(self, kind: str) -> None:
        version = self.compiled.task_spec.version
        attempt = self.session.start_attempt(kind, spec_version=version, actor_version=0)
        self.tracking.begin_attempt(attempt, pickup_index=self.pickup_index)
        self.session.active_actor_version = self.tracking.actor.actor_version
        self.frames.clear()
        self.review = ()
        self.pending = None
        self.hold_ticks = 0
        self._last_capture_tick = -1

    def _finish_attempt(self, success: bool, reason: str) -> None:
        self.tracking.finish_attempt(success)
        self.session.finish_attempt("success" if success else "failure", reason)

    def _assessment(self, stage: str):
        """Non-blocking analysis for attempt labels, not permission to act."""
        rows = self.review
        for entity in ("box", "shelf"):
            ids = {item.payload["associations"][entity] for item in rows
                   if item.payload["associations"][entity] is not None}
            if len(ids) > 1:
                rows = ()
                break
        section = {"VERIFY_GRASP": "grasp", "VERIFY_SUPPORT": "support", "VERIFY_DONE": "done"}[stage]
        return self.evaluator.assess(stage, rows, self.compiled.task_spec.predicate_params.get(section))

    def _action_error(self, phase: str, exc: Exception) -> None:
        self.actions_rejected += 1
        self.last_action_error = f"{phase}: {type(exc).__name__}: {exc}"[:512]
        self.reason = self.last_action_error

    def _auxiliary_error(self, role: str, error) -> None:
        self.auxiliary_errors += 1
        self.last_auxiliary_error = f"{role}: {error}"[:512]

    def _navigation_candidates(self) -> tuple:
        """Preview the exact deferred schedule alignment without selecting a skill."""
        refs = self.tracking.references
        observed = self.tracking.observation
        root_position = getattr(observed, "root_position_w", None)
        root_quaternion = getattr(observed, "root_quaternion_wxyz", None)
        if root_position is None or root_quaternion is None:
            return ()
        catalog = refs.catalog()
        aligned = {motion_id: refs.aligned_at_current_endpoint(motion_id) for motion_id in catalog}
        current = refs.current()
        return LocalNavigator(list(catalog.values())).enumerate_candidates(
            np.asarray(root_position[:2], dtype=float), float(quaternion_yaw(root_quaternion)),
            previous_motion=str(current.motion_id), support_phase=str(refs.motion.support_phase[-1]),
            carrying=self.grip_may_be_present, aligned_motions=aligned,
        )

    def _accept(self, action: ModelAction, *, sources: tuple[FrameSource, ...] = ()) -> bool:
        refs = self.tracking.references
        if any(source.context != self.context for source in sources):
            raise ValueError("action sources belong to another attempt/specification")
        if action.kind == "execute":
            if action.reference_id not in refs.catalog():
                raise ValueError("reference is absent from the configured catalog")
            if self.proposal is not None or self._committed is not None or refs.queued_ids or self._pending_retry:
                self.reason = "execution backpressure: the single continuation slot is occupied"
                return False
        self.actions_accepted += 1
        if action.kind == "abort":
            self._terminate(False, action.reason)
        elif action.kind in {"observe", "revise"}:
            # These kinds do not issue body/hand commands, even when idle.
            if self.active is None and refs.is_holding:
                self.stage = action.stage
            self.reason = action.reason
            self._revision_requested = action.kind == "revise"
        elif action.kind == "finish":
            self.model_declared_finish = True
            self._terminate(True, action.reason)
        elif action.kind == "retry":
            self.pending = None
            self.proposal = self._committed = self._next_execution = None
            self.active = None
            if refs.entering:
                # A physical bridge already under way cannot be rewound.
                self._pending_retry = action
                self.reason = "retry accepted; preserving active entry until its continuous boundary"
            else:
                self._retry(action)
        elif action.reference_id == refs.current_motion_id:
            refs.continue_current(action.reference_id)
            self.active = _Execution(action)
            self._activate_execution(self.active)
        else:
            self.proposal = _Proposal(action, self.context, sources)
            self.reason = "model action accepted and queued; hand retained until actual reference entry"
        return True

    def _retry(self, action: ModelAction) -> None:
        self.tracking.references.cancel_scheduled()
        self.tracking.absorb_pickup_residual()
        pickup_succeeded = (self.session.active_kind == "pickup" and action.attempt_kind == "place"
                            and self._assessment("VERIFY_GRASP").result is Truth.TRUE)
        self._finish_attempt(pickup_succeeded, action.reason)
        candidate = self.revision.activate_at_boundary()
        if candidate is not None:
            self.compiled = replace(self.compiled, task_spec=candidate)
            self.revisions_activated += 1
        if action.attempt_kind == "pickup":
            self.pickup_index += 1
            self.release_started_s = self.retreat_finished_s = None
        self._begin_attempt(action.attempt_kind)
        self._pending_retry = None
        self.stage, self.reason = action.stage, action.reason

    def _proposal_context(self, proposal: _Proposal) -> None:
        if proposal.context != self.context or any(source.context != self.context for source in proposal.sources):
            raise ValueError("continuation belongs to a previous attempt/specification")

    def _commit_proposal(self) -> None:
        proposal = self.proposal
        if proposal is None:
            return
        refs = self.tracking.references
        try:
            self._proposal_context(proposal)
        except ValueError as exc:
            self._action_error("continuation context", exc)
            self.proposal = None
            return
        if refs.entering or refs.queued_ids or refs.motion.frame_count - refs.cursor > 6:
            return
        try:
            # Use the physical reference endpoint now, not the job's old snapshot.
            preview = refs.preview_schedule(proposal.action.reference_id)
            entry = self.tracking.prepare_reference_entry(preview)
            refs.commit_schedule(preview, entry_motion=entry)
            following = _Execution(proposal.action)
            if self.active is not None and self.active.activated:
                self._next_execution = following
            else:
                self.active = following
            self._committed = proposal
            self.reason = "model continuation committed; hand retained until actual reference entry"
        except (KeyError, TypeError, ValueError, RuntimeError) as exc:
            self._action_error("reference preparation/commit", exc)
        finally:
            self.proposal = None

    def _activate_execution(self, active: _Execution) -> None:
        if active.action.tcp_offset_local is not None:
            self.tracking.set_planned_tcp_offset(active.action.tcp_offset_local)
            if not self.tracking.planned_tcp_state["settled"]:
                self.hold_ticks = 0
        active.activated = True
        self.stage, self.hand_stage = active.action.stage, active.action.hand_stage
        self.actions_activated += 1
        if self.stage is Stage.BIMANUAL_REACH:
            self.hold_ticks = 0
        if self.hand_stage in {"close", "carry"}:
            self.grip_may_be_present = True
        if self.hand_stage == "release":
            self.release_started_s = self.now_s
        if self.stage is Stage.RETREAT:
            self.tracking.release_reference_bias(duration_ticks=50)
        self._committed = None
        if self.tracking.references.is_holding:
            self.active = None
            self.reason = "model-selected waiting reference active; awaiting observation/decision"

    def _complete_execution(self, active: _Execution) -> None:
        if active.action.stage is Stage.RETREAT:
            self.retreat_finished_s = self.now_s
        self.reason = f"reference complete: {active.action.reference_id}; awaiting model decision"
        self.active = None

    def _terminate(self, success: bool, reason: str) -> None:
        self.terminal, self.success, self.reason = True, success, reason
        self.pending = self._pending_retry = None
        self.proposal = self._committed = self._next_execution = None
        if self.session.active_kind is not None:
            self._finish_attempt(success, reason)

    def _capture_and_request(self) -> None:
        tick = self.tracking.tick_index
        if tick - self._last_capture_tick < self.config.capture_every_ticks and self._last_capture_tick >= 0:
            return
        frame, tcp = self.tracking.perception_capture(episode_id=self.context.episode_id,
                                                    spec_version=self.context.spec_version)
        source = FrameSource(frame.frame_id, frame.timestamp, self.context)
        if self.frames and source.frame_id <= self.frames[-1][0].frame_id:
            return
        self.frames.append((source, frame, tcp))
        # Only the rolling cache is bounded. Submitted sources never expire.
        while self.frames and self.now_s - self.frames[0][0].timestamp_s > self.config.observation_window_s:
            self.frames.popleft()
        self._last_capture_tick = tick
        refs = self.tracking.references
        startup_entry = (refs.entering
                         and refs.motion.metadata.get("execution_scope") != "transient_reference_entry")
        if (startup_entry or self.pending is not None or self.proposal is not None
                or self._committed is not None or self._pending_retry is not None):
            return
        captures = tuple(self.frames)
        if not captures:
            return
        self.sequence += 1
        tag = WorkTag(self.context.episode_id, self.context.attempt_id, self.context.spec_version, self.sequence)
        reference_motions = self.tracking.references.catalog()
        catalog = {key: motion.model_metadata() for key, motion in reference_motions.items()}
        observed = self.tracking.observation
        root_position = getattr(observed, "root_position_w", None)
        root_quaternion = getattr(observed, "root_quaternion_wxyz", None)
        root_xy = None
        root_heading = None
        candidates = ()
        schedule_anchor_xy = None
        schedule_anchor_heading = None
        tracking_offset_xy = None
        tracking_heading_error = None
        if root_position is not None and root_quaternion is not None:
            root_xy = np.asarray(root_position[:2], dtype=float)
            root_heading = float(quaternion_yaw(root_quaternion))
            current = self.tracking.references.current()
            motion = self.tracking.references.motion
            root_index = motion.body_index(str(motion.metadata.get("root_body", "pelvis")))
            current_reference_xy = np.asarray(current.body_pos[root_index, :2], dtype=float)
            current_reference_heading = float(quaternion_yaw(current.body_quat[root_index]))
            tracking_offset_xy = root_xy - current_reference_xy
            tracking_heading_error = float(np.arctan2(
                np.sin(root_heading-current_reference_heading), np.cos(root_heading-current_reference_heading)))
            source_end = motion.body_pos[-1, root_index]
            schedule_anchor_xy = np.asarray(source_end[:2], dtype=float)
            schedule_anchor_heading = float(quaternion_yaw(motion.body_quat[-1, root_index]))
            candidates = self._navigation_candidates()
        payload = {
            "context": {**asdict(self.context), "task_spec": asdict(self.compiled.task_spec),
                        "demo_id": self.compiled.demo_id, "demo_duration_s": self.compiled.demo_duration_s,
                        "instruction": self.compiled.instruction,
                        "segments": [asdict(segment) for segment in self.compiled.segments],
                        "reference_catalog": catalog, "stage": self.stage.value,
                        "root_xy": None if root_xy is None else root_xy.tolist(),
                        "root_heading": root_heading,
                        "schedule_anchor_xy": (None if schedule_anchor_xy is None
                                               else schedule_anchor_xy.tolist()),
                        "schedule_anchor_heading": schedule_anchor_heading,
                        "root_tracking_offset_xy": (None if tracking_offset_xy is None
                                                    else tracking_offset_xy.tolist()),
                        "root_tracking_heading_error": tracking_heading_error,
                        "navigation_candidates": [asdict(candidate) for candidate in candidates],
                        "current_reference": self.tracking.references.current_motion_id,
                        "execution_busy": self.active is not None or not self.tracking.references.is_holding,
                        "pending_reference": (None if self.proposal is None else self.proposal.action.reference_id),
                        "committed_reference": (None if self._committed is None else self._committed.action.reference_id),
                        "reference_frames_remaining": self.tracking.references.motion.frame_count - self.tracking.references.cursor,
                        "hand_stage": self.hand_stage, "hold_ticks": self.hold_ticks,
                        "planned_tcp_offset": self.tracking.planned_tcp_state,
                        "reason": self.reason, "request_revision": self._revision_requested,
                        "recent_evidence": [asdict(item) for item in self.review],
                        "attempt_summaries": [asdict(item) for item in self.session.recent_summaries()]},
            "captures": captures,
        }
        if self.worker.submit(tag, payload, timeout=None):
            self.model_requests += 1
            self.pending = (tag, tuple(row[0] for row in captures), self._revision_requested)
            self._revision_requested = False

    def _poll(self) -> None:
        for result in self.worker.poll(episode=self.context.episode_id, attempt=self.context.attempt_id,
                                       spec_version=self.context.spec_version):
            if self.pending is None or result.tag != self.pending[0]:
                continue
            _, sources, revision_requested = self.pending
            self.pending = None
            if result.error:
                self.model_errors += 1
                self.last_model_error = str(result.error)[:512]
                self.review = ()
                self.reason = f"model unavailable: {self.last_model_error}"
                if result.fatal:
                    self._terminate(False, f"non-retryable model job: {self.last_model_error}")
                    return
                continue
            value = result.value
            job_context = self.context
            try:
                if (not isinstance(value, Mapping) or "decision" not in value
                        or set(value) - {"review", "decision", "revision", "auxiliary_errors"}):
                    raise ValueError("model worker result schema mismatch")
                decision = parse_decision(value["decision"], sources, job_context)
            except (KeyError, TypeError, ValueError, RuntimeError) as exc:
                self._action_error("decision schema/source", exc)
                continue
            # Auxiliary diagnostics and revision staging use the original job
            # context, before retry can advance the attempt/specification.
            self.review = ()
            if "review" in value:
                try:
                    self.review = parse_review(value["review"], sources, job_context).evidence
                    for item in self.review:
                        self.session.add_evidence(item)
                except (KeyError, TypeError, ValueError, RuntimeError) as exc:
                    self._auxiliary_error("review", exc)
            if "revision" in value:
                try:
                    if not revision_requested:
                        raise ValueError("unsolicited revision result")
                    from atlas_harness.core.model_revision import parse_patch, paired_revision_evidence
                    revision = value["revision"]
                    if not isinstance(revision, Mapping) or set(revision) != {"patch", "comparison"}:
                        raise ValueError("invalid revision result")
                    patch = parse_patch(revision["patch"], self.compiled.task_spec)
                    paired = paired_revision_evidence(revision["comparison"], sources, job_context, self.review)
                    compared = self.revision.compare_and_stage(self.compiled.task_spec, patch, paired)
                    self.revisions_proposed += 1
                    self.revisions_staged += int(compared.accepted)
                except (KeyError, TypeError, ValueError, RuntimeError) as exc:
                    self._auxiliary_error("revision", exc)
            try:
                errors = value.get("auxiliary_errors", ())
                if not isinstance(errors, (list, tuple)):
                    raise ValueError("invalid auxiliary diagnostics")
                for error in errors:
                    if (not isinstance(error, Mapping) or set(error) != {"role", "error"}
                            or not all(isinstance(item, str) for item in error.values())):
                        raise ValueError("invalid auxiliary diagnostic item")
                    self._auxiliary_error(error["role"], error["error"])
            except (TypeError, ValueError) as exc:
                self._auxiliary_error("worker diagnostics", exc)
            try:
                cited = tuple(source for source in sources if source.frame_id in decision.source_frame_ids)
                self._accept(decision.action, sources=cited)
            except (KeyError, TypeError, ValueError, RuntimeError) as exc:
                self._action_error("action execution", exc)
            if self.terminal:
                return

    def tick(self):
        if not self._started or self.terminal:
            raise RuntimeError("dispatcher must be active")
        try:
            return self._tick()
        except ReferenceExhausted as exc:
            self._terminate(False, str(exc))
            return self.tracking.observation
        except Exception:
            if not self.terminal:
                self._terminate(False, "application/control fault")
            raise

    def _tick(self):
        if self.tracking.observation.fell:
            self._terminate(False, "fall")
            return self.tracking.observation
        self._poll()
        if self.terminal:
            return self.tracking.observation
        refs = self.tracking.references
        if self._pending_retry is not None and not refs.entering:
            self._retry(self._pending_retry)
        active = self.active
        if active is not None and active.activated and refs.current_motion_id != active.action.reference_id:
            self._complete_execution(active)
            self.active, self._next_execution = self._next_execution, None
        self._commit_proposal()
        if self._committed is not None:
            try:
                self._proposal_context(self._committed)
            except ValueError as exc:
                self._action_error("committed context", exc)
                self._terminate(False, self.last_action_error)
                return self.tracking.observation
        active = self.active
        if active is not None and not active.activated and refs.current_motion_id == active.action.reference_id:
            try:
                self._activate_execution(active)
            except (KeyError, TypeError, ValueError, RuntimeError) as exc:
                self._action_error("reference activation", exc)
                self._terminate(False, self.last_action_error)
                return self.tracking.observation
        phase = _PHASE.get(self.stage, "tracking") if self.active is not None and self.active.activated else "tracking"
        planned_settled = self.tracking.planned_tcp_state["settled"]
        try:
            observation = self.tracking.tick(phase=phase, hand_stage=self.hand_stage)
        except ReferenceExhausted:
            raise
        except Exception:
            self._terminate(False, "control fault")
            raise
        if phase == "pickup_hold" and planned_settled:
            self.hold_ticks += 1
        if self.active is not None and self.active.activated:
            self.active.ticks += 1
        if observation.fell:
            self._terminate(False, "fall")
        else:
            self._capture_and_request()
        return observation

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            if self._started and not self.terminal:
                self._terminate(False, "application closed")
        finally:
            self.worker.close()
