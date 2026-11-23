"""Validate model-produced paired revision scores on one pinned capture batch."""
from __future__ import annotations

from dataclasses import replace
from typing import Mapping

from .model_decision import DecisionContext, FrameSource
from .session import Evidence
from .slow_revision import SlowRevision, SpecPatch


def parse_patch(output: Mapping, spec) -> SpecPatch:
    allowed = {"status", "find_phrase", "done_phrase", "predicate_params", "reason", "evidence_ids"}
    if not isinstance(output, Mapping) or set(output) - allowed or output.get("status") != "proposal":
        raise ValueError("invalid phrase/predicate patch")
    values = {key: output[key] for key in ("find_phrase", "done_phrase", "predicate_params") if key in output}
    if not values or any(value is None for value in values.values()):
        raise ValueError("empty or null revision patch")
    if not SlowRevision.patch_parameters_allowed(spec.predicate_params, values.get("predicate_params")):
        raise ValueError("patch changes protected predicate structure")
    replace(spec, **values, version=spec.version + 1)
    return SpecPatch(spec.version, **values)


def paired_revision_evidence(output: Mapping, sources: tuple[FrameSource, ...], context: DecisionContext,
                             review: tuple[Evidence, ...] = ()) -> tuple[Evidence, ...]:
    if not isinstance(output, Mapping) or set(output) != {"status", "episode_id", "attempt_id", "spec_version", "scores"}:
        raise ValueError("paired score schema mismatch")
    context.validate(output)
    if output["status"] != "proposal":
        raise ValueError("revision scores must be a proposal")
    source_by_id = {source.frame_id: source for source in sources}
    if len(source_by_id) != len(sources) or any(source.context != context for source in sources):
        raise ValueError("revision comparison batch is not context-consistent")
    rows = output["scores"]
    if not isinstance(rows, (list, tuple)) or len(rows) != len(sources):
        raise ValueError("both versions must score the complete same batch")
    metrics = {"misses", "wrong_object", "false_success", "contradictions"}
    seen = set()
    evidence = []
    review_by_frame = {item.payload["source_frame_ids"][0]: item for item in review}
    for row in rows:
        if not isinstance(row, Mapping) or set(row) != {"frame_id", "incumbent", "candidate"}:
            raise ValueError("revision score row mismatch")
        frame_id = row["frame_id"]
        if type(frame_id) is not int or frame_id not in source_by_id or frame_id in seen:
            raise ValueError("unavailable or repeated revision capture")
        for key in ("incumbent", "candidate"):
            if not isinstance(row[key], Mapping) or set(row[key]) != metrics:
                raise ValueError("both revisions need all four metrics")
            if any(type(value) is not int or not 0 <= value <= 100 for value in row[key].values()):
                raise ValueError("revision metrics must be bounded nonnegative counts")
        seen.add(frame_id)
        source = source_by_id[frame_id]
        base = review_by_frame.get(frame_id)
        payload = dict(base.payload) if base else {
            "episode_id": context.episode_id, "source_frame_ids": (frame_id,),
            "source_frame_timestamps_s": (source.timestamp_s,),
        }
        payload["revision_scores"] = {str(context.spec_version): dict(row["incumbent"]),
                                      str(context.spec_version + 1): dict(row["candidate"])}
        evidence.append(Evidence(f"revision:{context.episode_id}:{context.attempt_id}:{context.spec_version}:{frame_id}",
                                 "model_revision", source.timestamp_s, context.spec_version, context.attempt_id, payload))
    return tuple(evidence)
