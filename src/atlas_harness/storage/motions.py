"""Safe numerical ReferenceMotion persistence (NPZ arrays plus JSON metadata)."""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import numpy as np

from atlas_harness.core.reference_manager import ReferenceMotion

_FORMAT = "atlas-reference-motion-v1"


def save_reference_motion(motion: ReferenceMotion, stem: str | Path) -> tuple[Path, Path]:
    stem = Path(stem)
    if stem.suffix in (".npz", ".json"):
        stem = stem.with_suffix("")
    npz_path, json_path = stem.with_suffix(".npz"), stem.with_suffix(".json")
    if any(path.exists() or path.is_symlink() for path in (npz_path, json_path)):
        raise FileExistsError("reference outputs already exist; choose a new motion stem")
    document: dict[str, Any] = {
        "format": _FORMAT, "motion_id": motion.motion_id,
        "joint_names": list(motion.joint_names), "body_names": list(motion.body_names),
        "support_phase": list(motion.support_phase),
        "allowed_successors": list(motion.allowed_successors), "metadata": dict(motion.metadata),
        "arrays": npz_path.name,
    }
    # Validate before publishing and never overwrite an existing source/output.
    text = json.dumps(document, indent=2, sort_keys=True, allow_nan=False) + "\n"
    stem.parent.mkdir(parents=True, exist_ok=True)
    created = []
    try:
        with npz_path.open("xb") as stream:
            created.append(npz_path)
            np.savez_compressed(stream, timestamps=motion.timestamps, joint_pos=motion.joint_pos,
                                joint_vel=motion.joint_vel, body_pos=motion.body_pos,
                                body_quat=motion.body_quat, body_lin_vel=motion.body_lin_vel,
                                body_ang_vel=motion.body_ang_vel)
        with json_path.open("x", encoding="utf-8") as stream:
            created.append(json_path)
            stream.write(text)
    except Exception:
        for path in created:
            path.unlink(missing_ok=True)
        raise
    return npz_path, json_path


def load_reference_motion(stem: str | Path) -> ReferenceMotion:
    stem = Path(stem)
    json_path = stem if stem.suffix == ".json" else stem.with_suffix(".json")
    document = json.loads(json_path.read_text(encoding="utf-8"))
    if document.get("format") != _FORMAT:
        raise ValueError(f"unsupported motion format: {document.get('format')!r}")
    npz_path = json_path.parent / document["arrays"]
    with np.load(npz_path, allow_pickle=False) as arrays:
        expected = {"timestamps", "joint_pos", "joint_vel", "body_pos", "body_quat", "body_lin_vel", "body_ang_vel"}
        if set(arrays.files) != expected:
            raise ValueError(f"unexpected arrays: {set(arrays.files) ^ expected}")
        values = {name: arrays[name] for name in expected}
    return ReferenceMotion(motion_id=document["motion_id"], joint_names=tuple(document["joint_names"]),
                           body_names=tuple(document["body_names"]),
                           support_phase=tuple(document["support_phase"]),
                           allowed_successors=tuple(document.get("allowed_successors", ())),
                           metadata=document.get("metadata", {}), **values)
