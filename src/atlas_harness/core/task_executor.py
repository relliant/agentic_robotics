"""Deterministic 17-stage box transport state machine.

This module emits declarative directives.  The application owns adapters,
grounding, navigation, reference execution, hand controllers, and physics.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from enum import Enum
import math
from typing import Any, Mapping, Sequence

from .outcome import OutcomeAssessment, OutcomeEvaluator, Truth


class Stage(str, Enum):
    OBSERVE = "OBSERVE"
    GROUND_BOX = "GROUND_BOX"
    NAV_PREGRASP = "NAV_PREGRASP"
    ALIGN = "ALIGN"
    BIMANUAL_REACH = "BIMANUAL_REACH"
    HOLD = "HOLD"
    CLOSE = "CLOSE"
    LIFT = "LIFT"
    VERIFY_GRASP = "VERIFY_GRASP"
    GROUND_SHELF = "GROUND_SHELF"
    CARRY = "CARRY"
    ALIGN_PLACE = "ALIGN_PLACE"
    LOWER_TO_SUPPORT = "LOWER_TO_SUPPORT"
    VERIFY_SUPPORT = "VERIFY_SUPPORT"
    RELEASE = "RELEASE"
    RETREAT = "RETREAT"
    VERIFY_DONE = "VERIFY_DONE"


STAGES = tuple(Stage)


@dataclass(frozen=True)
class TaskSpec:
    task_id: str
    find_phrase: str
    shelf_phrase: str
    done_phrase: str
    predicate_params: Mapping[str, Any]
    version: int = 1

    def __post_init__(self) -> None:
        if type(self.version) is not int or self.version < 1:
            raise ValueError("spec version must be a positive integer")
        for phrase in (self.find_phrase, self.shelf_phrase, self.done_phrase):
            if not isinstance(phrase, str) or not phrase.strip():
                raise ValueError("task phrases must be nonempty strings")
        stages = {"grasp": "VERIFY_GRASP", "support": "VERIFY_SUPPORT", "done": "VERIFY_DONE"}
        if not isinstance(self.predicate_params, Mapping) or set(self.predicate_params) - set(stages):
            raise ValueError("unknown predicate section")
        object.__setattr__(self, "predicate_params", {
            name: OutcomeEvaluator.validate_parameters(stages[name], params)
            for name, params in self.predicate_params.items()
        })


@dataclass(frozen=True)
class ExecutorObservation:
    tick: int
    stage_complete: bool | None = None
    box_grounded: bool | None = None
    shelf_grounded: bool | None = None
    grip_present: bool | None = None
    carry_slip: bool | None = None
    fallen: bool = False
    control_fault: bool = False
    evidence: Sequence[Any] = ()


@dataclass(frozen=True)
class ExecutionDirective:
    stage: Stage
    reference: str
    hand_stage: str
    observation_request: str | None = None
    grounding_entity: str | None = None
    grounding_phrase: str | None = None
    navigation_objective: str | None = None
    preserve_world: bool = True
    preserve_tracker_history: bool = True
    preserve_residual: bool = True
    terminal: bool = False
    success: bool = False
    reason: str = ""


class TaskExecutor:
    """One-tick deterministic FSM; unknown observations never grant progress."""

    def __init__(
        self,
        spec: TaskSpec,
        ports: Any | None = None,
        *,
        hold_ticks: int = 25,
        max_attempts: int = 5,
        evaluator: OutcomeEvaluator | None = None,
    ):
        if hold_ticks != 25:
            raise ValueError("box task requires the approved 25-tick hold")
        if max_attempts < 1:
            raise ValueError("max_attempts must be positive")
        self.spec = spec
        self.ports = ports  # retained for composition metadata; never called here
        self.hold_ticks = hold_ticks
        self.max_attempts = max_attempts
        self.evaluator = evaluator or OutcomeEvaluator()
        self.stage = Stage.OBSERVE
        self.hold_count = 0
        self.pick_attempts = 0
        self.place_attempts = 0
        self._support_verified = False
        self._support_tick: int | None = None
        self._stage_entry_tick = 0
        self._carrying = False
        self._terminal_reason: str | None = None
        self._success = False
        self._last_tick: int | None = None

    def tick(self, observation: ExecutorObservation) -> ExecutionDirective:
        if type(observation.tick) is not int or observation.tick < 0:
            raise ValueError("observation tick must be a nonnegative integer")
        if self._last_tick is not None and observation.tick <= self._last_tick:
            raise ValueError("observation ticks must be strictly increasing")
        self._last_tick = observation.tick
        if self._terminal_reason is not None:
            return self._directive(reason=self._terminal_reason, terminal=True, success=self._success)
        if observation.fallen or observation.control_fault:
            self._terminal_reason = "fall" if observation.fallen else "control fault"
            return self._directive(reference="safe_stop", hand="carry" if self._carrying else "preshape", terminal=True, reason=self._terminal_reason)

        # A carry slip is safety-significant in every post-grasp stage: retain grip,
        # stop body motion, and gather evidence.  Never release as a fallback.
        if self._carrying and observation.carry_slip is not False:
            if observation.carry_slip is True or (self.stage is Stage.CARRY and observation.grip_present is None):
                return self._directive(reference="carry_hold", hand="carry", observe="carry_slip", reason="carry state uncertain; grip retained")
        if self._carrying and observation.grip_present is False and self.stage not in {Stage.VERIFY_GRASP, Stage.RELEASE, Stage.RETREAT, Stage.VERIFY_DONE}:
            self._terminal_reason = "unrecoverable carried-object loss"
            return self._directive(reference="safe_stop", hand="carry", observe="object_loss", terminal=True, reason=self._terminal_reason)

        handler = getattr(self, f"_tick_{self.stage.value.lower()}")
        return handler(observation)

    def apply_patch(self, patch: Any) -> bool:
        """Apply a validated phrase/predicate patch only at a safe boundary."""
        if self.stage not in {Stage.OBSERVE, Stage.GROUND_BOX, Stage.GROUND_SHELF}:
            return False
        if int(getattr(patch, "base_version", -1)) != self.spec.version:
            return False
        updates: dict[str, Any] = {"version": self.spec.version + 1}
        for name in ("find_phrase", "done_phrase"):
            value = getattr(patch, name, None)
            if value is not None:
                if not isinstance(value, str) or not value.strip():
                    return False
                updates[name] = value.strip()
        predicate_params = getattr(patch, "predicate_params", None)
        if predicate_params is not None:
            from .slow_revision import SlowRevision
            if not SlowRevision.patch_parameters_allowed(self.spec.predicate_params, predicate_params):
                return False
            updates["predicate_params"] = predicate_params
        if len(updates) == 1:
            return False
        try:
            self.spec = replace(self.spec, **updates)
        except (TypeError, ValueError):
            return False
        return True

    def _advance(self, stage: Stage) -> None:
        self.stage = stage
        self._stage_entry_tick = self._last_tick or 0
        if stage is Stage.LOWER_TO_SUPPORT:
            self._support_verified = False
            self._support_tick = None

    def _fresh_evidence(self, obs: ExecutorObservation, *, since_entry: bool = True) -> tuple:
        now = obs.tick / 50.0
        earliest = self._stage_entry_tick / 50.0 if since_entry else 0.0
        valid = []
        for item in obs.evidence:
            timestamp = getattr(item, "timestamp_s", None)
            if (not isinstance(timestamp, (int, float)) or not math.isfinite(timestamp)
                    or getattr(item, "spec_version", None) != self.spec.version
                    or not max(earliest, now - 1.0) - 1e-9 <= timestamp <= now + 1e-9):
                continue
            valid.append(item)
        return tuple(valid)

    def _support_capture_tick(self, evidence: Sequence[Any]) -> int:
        # Lease age follows captured support evidence, not repeated polling.
        times = []
        valid = self.evaluator.valid_evidence(evidence)
        for predicate in self.evaluator.required_for_stage("VERIFY_SUPPORT"):
            times.append(max(item.timestamp_s for item in valid
                             if (item.payload.get("predicates", {}).get(predicate) is True
                                 or item.payload.get("predicates", {}).get(predicate) is Truth.TRUE)))
        return int(round(min(times) * 50))

    def _tick_observe(self, obs: ExecutorObservation) -> ExecutionDirective:
        if obs.stage_complete is True:
            self._advance(Stage.GROUND_BOX)
            return self._directive(ground=("box", self.spec.find_phrase), observe="box", reason="observation ready")
        return self._directive(observe="box_and_workspace", reason=self._wait(obs.stage_complete))

    def _tick_ground_box(self, obs: ExecutorObservation) -> ExecutionDirective:
        if obs.box_grounded is True:
            self._advance(Stage.NAV_PREGRASP)
            return self._directive(reference="navigate_pregrasp", hand="open", navigation="box_pregrasp", reason="box grounded")
        return self._directive(ground=("box", self.spec.find_phrase), observe="box", reason="box grounding unknown" if obs.box_grounded is None else "box not found; preserve world and revise/observe")

    def _simple(self, obs: ExecutorObservation, next_stage: Stage, *, reference: str, hand: str, navigation: str | None = None) -> ExecutionDirective:
        if obs.stage_complete is True:
            self._advance(next_stage)
            return self._entered("stage complete")
        return self._directive(reference=reference, hand=hand, navigation=navigation, reason=self._wait(obs.stage_complete))

    def _tick_nav_pregrasp(self, obs: ExecutorObservation) -> ExecutionDirective:
        return self._simple(obs, Stage.ALIGN, reference="navigate_pregrasp", hand="open", navigation="box_pregrasp")

    def _tick_align(self, obs: ExecutorObservation) -> ExecutionDirective:
        return self._simple(obs, Stage.BIMANUAL_REACH, reference="align_pregrasp", hand="preshape")

    def _tick_bimanual_reach(self, obs: ExecutorObservation) -> ExecutionDirective:
        if obs.stage_complete is True:
            self.pick_attempts += 1
            if self.pick_attempts > self.max_attempts:
                self._terminal_reason = "pickup attempt budget exhausted"
                return self._directive(reference="standing_hold", hand="open", terminal=True, reason=self._terminal_reason)
            self.hold_count = 0
            self._advance(Stage.HOLD)
            return self._entered("reach complete; begin 25-tick hold")
        return self._directive(reference="bimanual_reach", hand="preshape", reason=self._wait(obs.stage_complete))

    def _tick_hold(self, obs: ExecutorObservation) -> ExecutionDirective:
        self.hold_count += 1
        if self.hold_count >= self.hold_ticks:
            self._advance(Stage.CLOSE)
            return self._entered(f"hold {self.hold_ticks}/{self.hold_ticks} complete")
        return self._directive(reference="reach_hold", hand="preshape", reason=f"hold {self.hold_count}/{self.hold_ticks}")

    def _tick_close(self, obs: ExecutorObservation) -> ExecutionDirective:
        return self._simple(obs, Stage.LIFT, reference="grasp_hold", hand="close")

    def _tick_lift(self, obs: ExecutorObservation) -> ExecutionDirective:
        if obs.stage_complete is True:
            self._carrying = True
            self._advance(Stage.VERIFY_GRASP)
            return self._entered("lift complete; verify observed grasp")
        return self._directive(reference="lift", hand="carry", reason=self._wait(obs.stage_complete))

    def _tick_verify_grasp(self, obs: ExecutorObservation) -> ExecutionDirective:
        assessment = self.evaluator.assess(self.stage.value, self._fresh_evidence(obs), self.spec.predicate_params.get("grasp"))
        if assessment.result is Truth.TRUE:
            self._advance(Stage.GROUND_SHELF)
            return self._directive(reference="carry_hold", hand="carry", reason=assessment.reason)
        if assessment.result is Truth.FALSE and obs.grip_present is False:
            self._carrying = False
            self._advance(Stage.OBSERVE)
            return self._directive(reference="recover_retreat", hand="open", observe="box_current_pose", reason="confirmed grasp failure; retry without reset")
        return self._unknown(assessment, hand="carry", reference="carry_hold", observe="grasp")

    def _tick_ground_shelf(self, obs: ExecutorObservation) -> ExecutionDirective:
        if obs.shelf_grounded is True:
            self._advance(Stage.CARRY)
            return self._directive(reference="carry", hand="carry", navigation="shelf_place", reason="shelf grounded")
        return self._directive(reference="carry_hold", hand="carry", ground=("shelf", self.spec.shelf_phrase), observe="shelf_support", reason="shelf grounding unresolved")

    def _tick_carry(self, obs: ExecutorObservation) -> ExecutionDirective:
        return self._simple(obs, Stage.ALIGN_PLACE, reference="carry", hand="carry", navigation="shelf_place")

    def _tick_align_place(self, obs: ExecutorObservation) -> ExecutionDirective:
        return self._simple(obs, Stage.LOWER_TO_SUPPORT, reference="align_place", hand="carry")

    def _tick_lower_to_support(self, obs: ExecutorObservation) -> ExecutionDirective:
        if obs.stage_complete is True:
            self.place_attempts += 1
            self._support_verified = False
            if self.place_attempts > self.max_attempts:
                self._terminal_reason = "place attempt budget exhausted while retaining grip"
                return self._directive(reference="carry_hold", hand="carry", terminal=True, reason=self._terminal_reason)
            self._advance(Stage.VERIFY_SUPPORT)
            return self._entered("lowering complete; verify observed support")
        return self._directive(reference="lower_to_support", hand="carry", reason=self._wait(obs.stage_complete))

    def _tick_verify_support(self, obs: ExecutorObservation) -> ExecutionDirective:
        evidence = self._fresh_evidence(obs)
        assessment = self.evaluator.assess(self.stage.value, evidence, self.spec.predicate_params.get("support"))
        if assessment.result is Truth.TRUE and obs.tick - self._support_capture_tick(evidence) <= 10:
            self._support_verified = True
            self._support_tick = self._support_capture_tick(evidence)
            self._advance(Stage.RELEASE)
            return self._directive(reference="supported_hold", hand="release", reason=assessment.reason)
        # False and unknown both preserve grip; false retries grounding/lowering in place.
        if assessment.result is Truth.FALSE:
            self._advance(Stage.GROUND_SHELF)
        return self._unknown(assessment, hand="carry", reference="carry_hold", observe="support")

    def _tick_release(self, obs: ExecutorObservation) -> ExecutionDirective:
        evidence = self._fresh_evidence(obs, since_entry=False)
        assessment = self.evaluator.assess("VERIFY_SUPPORT", evidence, self.spec.predicate_params.get("support"))
        if assessment.result is Truth.TRUE:
            self._support_tick = self._support_capture_tick(evidence)
        expired = self._support_tick is None or obs.tick - self._support_tick > 10
        if not self._support_verified or expired or assessment.result is Truth.FALSE:
            self._support_verified = False
            self._support_tick = None
            self._advance(Stage.VERIFY_SUPPORT)
            return self._directive(reference="carry_hold", hand="carry", observe="support", reason="release blocked: support absent, contradicted or expired")
        if obs.stage_complete is True:
            self._carrying = False
            self._support_verified = False
            self._support_tick = None
            self._advance(Stage.RETREAT)
            return self._entered("release complete; retreat and observe stability")
        return self._directive(reference="supported_hold", hand="release", reason=self._wait(obs.stage_complete))

    def _tick_retreat(self, obs: ExecutorObservation) -> ExecutionDirective:
        return self._simple(obs, Stage.VERIFY_DONE, reference="retreat", hand="open")

    def _tick_verify_done(self, obs: ExecutorObservation) -> ExecutionDirective:
        assessment = self.evaluator.assess(self.stage.value, self._fresh_evidence(obs), self.spec.predicate_params.get("done"))
        if assessment.result is Truth.TRUE:
            self._terminal_reason = "task complete"
            self._success = True
            return self._directive(reference="standing_hold", hand="open", terminal=True, success=True, reason=assessment.reason)
        if assessment.result is Truth.FALSE:
            self._support_verified = False
            self._advance(Stage.OBSERVE)
            return self._directive(reference="standing_hold", hand="open", observe="box_current_pose", reason="placement unstable; recover from current world")
        return self._unknown(assessment, hand="open", reference="standing_hold", observe="done")

    def _unknown(self, assessment: OutcomeAssessment, *, hand: str, reference: str, observe: str) -> ExecutionDirective:
        return self._directive(reference=reference, hand=hand, observe=observe, reason=f"unknown: {assessment.reason}")

    def _entered(self, reason: str) -> ExecutionDirective:
        """Emit the newly entered stage command, never the completed command."""
        reference, hand = {
            Stage.ALIGN: ("align_pregrasp", "preshape"),
            Stage.BIMANUAL_REACH: ("bimanual_reach", "preshape"),
            Stage.HOLD: ("reach_hold", "preshape"),
            Stage.CLOSE: ("grasp_hold", "close"),
            Stage.LIFT: ("lift", "carry"),
            Stage.VERIFY_GRASP: ("carry_hold", "carry"),
            Stage.ALIGN_PLACE: ("align_place", "carry"),
            Stage.LOWER_TO_SUPPORT: ("lower_to_support", "carry"),
            Stage.VERIFY_SUPPORT: ("carry_hold", "carry"),
            Stage.RETREAT: ("retreat", "open"),
            Stage.VERIFY_DONE: ("standing_hold", "open"),
        }.get(self.stage, self._defaults())
        return self._directive(reference=reference, hand=hand, reason=reason)

    @staticmethod
    def _wait(value: bool | None) -> str:
        return "stage complete" if value is True else ("stage incomplete" if value is False else "stage status unknown")

    def _directive(
        self,
        *,
        reference: str | None = None,
        hand: str | None = None,
        observe: str | None = None,
        ground: tuple[str, str] | None = None,
        navigation: str | None = None,
        terminal: bool = False,
        success: bool = False,
        reason: str = "",
    ) -> ExecutionDirective:
        default_reference, default_hand = self._defaults()
        return ExecutionDirective(
            stage=self.stage,
            reference=reference or default_reference,
            hand_stage=hand or default_hand,
            observation_request=observe,
            grounding_entity=ground[0] if ground else None,
            grounding_phrase=ground[1] if ground else None,
            navigation_objective=navigation,
            terminal=terminal,
            success=success,
            reason=reason,
        )

    def _defaults(self) -> tuple[str, str]:
        if self._carrying:
            return "carry_hold", "carry"
        return "standing_hold", "open"
