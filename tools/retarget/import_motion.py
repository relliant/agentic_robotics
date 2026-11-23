"""Import a selected 36-column SOMA CSV into an FK-complete reference motion."""
from __future__ import annotations

import argparse
import importlib
from pathlib import Path
from typing import Callable, Mapping, Sequence

import numpy as np

from atlas_harness.core.geometry import angular_velocity
from atlas_harness.core.reference_manager import ReferenceMotion, resample_motion
from atlas_harness.storage.motions import save_reference_motion

FkCallable = Callable[[np.ndarray, np.ndarray, np.ndarray, Sequence[str]], Mapping[str, object]]


def _fk_fields(result: object, requested_body_names: Sequence[str]) -> tuple[tuple[str, ...], np.ndarray, np.ndarray]:
    """Normalize either a mapping or the project's KinematicsResult object."""
    def field(*names: str) -> object | None:
        for name in names:
            if isinstance(result, Mapping) and name in result:
                return result[name]
            if hasattr(result, name):
                return getattr(result, name)
        return None
    names_value = field("body_names", "link_names")
    names = tuple(str(x) for x in (requested_body_names if names_value is None else names_value))
    pos = field("body_pos", "link_position")
    quat = field("body_quat", "link_quaternion_wxyz")
    if pos is None or quat is None:
        raise ValueError("FK result must provide body/link positions and wxyz quaternions")
    return names, np.asarray(pos, dtype=np.float64), np.asarray(quat, dtype=np.float64)


def compile_reference(root_position: np.ndarray, root_quaternion_wxyz: np.ndarray,
                      joint_position: np.ndarray, timestamps: np.ndarray, *, motion_id: str,
                      joint_names: Sequence[str], body_names: Sequence[str], fk: FkCallable,
                      support_phase: Sequence[str] | str, allowed_successors: Sequence[str] = (),
                      metadata: Mapping[str, object] | None = None,
                      target_hz: float = 50.0) -> ReferenceMotion:
    """Compile named root/q29 arrays through injected FK into a 50 Hz motion."""
    root_position = np.asarray(root_position, dtype=np.float64)
    root_quaternion_wxyz = np.asarray(root_quaternion_wxyz, dtype=np.float64)
    joint_position = np.asarray(joint_position, dtype=np.float64)
    timestamps = np.asarray(timestamps, dtype=np.float64)
    names = tuple(joint_names)
    if len(names) != 29 or len(set(names)) != 29:
        raise ValueError("joint_names must explicitly name 29 unique joints")
    count = len(timestamps)
    if (timestamps.ndim != 1 or count == 0 or (count > 1 and np.any(np.diff(timestamps) <= 0)) or
            root_position.shape != (count, 3) or root_quaternion_wxyz.shape != (count, 4) or
            joint_position.shape != (count, 29)):
        raise ValueError("root, joint and strictly increasing timestamp shapes are inconsistent")
    if not all(np.all(np.isfinite(x)) for x in (root_position, root_quaternion_wxyz, joint_position, timestamps)):
        raise ValueError("motion inputs must be finite")
    qnorm = np.linalg.norm(root_quaternion_wxyz, axis=1, keepdims=True)
    if np.any(qnorm < 1e-12):
        raise ValueError("zero-length root quaternion")
    root_quaternion_wxyz = root_quaternion_wxyz / qnorm
    fk_names = tuple(getattr(fk, "joint_names", names))
    if len(fk_names) != len(names) or set(fk_names) != set(names):
        raise ValueError("FK joint layout differs from the source's named body29 layout")
    fk_joints = joint_position[:, [names.index(name) for name in fk_names]].copy()
    result = fk(root_position.copy(), root_quaternion_wxyz.copy(), fk_joints, tuple(body_names))
    result_names, body_pos, body_quat = _fk_fields(result, body_names)
    if body_pos.shape != (count, len(result_names), 3) or body_quat.shape != (count, len(result_names), 4):
        raise ValueError("FK arrays must match [T, named bodies, xyz/wxyz]")
    phases = ((str(support_phase),) * count if isinstance(support_phase, str)
              else tuple(str(x) for x in support_phase))
    if len(phases) != count:
        raise ValueError("support metadata must explicitly cover every frame")
    joint_vel = np.gradient(joint_position, timestamps, axis=0) if count > 1 else np.zeros_like(joint_position)
    body_lin_vel = np.gradient(body_pos, timestamps, axis=0) if count > 1 else np.zeros_like(body_pos)
    body_ang_vel = angular_velocity(body_quat, timestamps)
    motion = ReferenceMotion(motion_id=motion_id, timestamps=timestamps, joint_names=names,
        body_names=result_names, joint_pos=joint_position, joint_vel=joint_vel,
        body_pos=body_pos, body_quat=body_quat, body_lin_vel=body_lin_vel,
        body_ang_vel=body_ang_vel, support_phase=phases,
        allowed_successors=tuple(allowed_successors), metadata=dict(metadata or {}))
    return resample_motion(motion, target_hz)


def import_soma_csv(path: str | Path, *, motion_id: str, source_fps: float,
                    source_joint_names: Sequence[str], target_joint_names: Sequence[str],
                    fk: FkCallable, support_phase: Sequence[str] | str,
                    allowed_successors: Sequence[str] = (), metadata: Mapping[str, object] | None = None,
                    target_hz: float = 50.0) -> ReferenceMotion:
    """Parse xyz/xyzw/q29, map joints by name, inject FK, and resample to 50 Hz."""
    if source_fps <= 0.0:
        raise ValueError("source_fps must be explicit and positive")
    source_names, target_names = tuple(source_joint_names), tuple(target_joint_names)
    if len(source_names) != 29 or len(set(source_names)) != 29:
        raise ValueError("source_joint_names must explicitly name all 29 CSV joints")
    if len(target_names) != 29 or set(target_names) != set(source_names):
        raise ValueError("target_joint_names must be a named permutation of source joints")
    data = np.loadtxt(path, delimiter=",", dtype=np.float64, ndmin=2)
    if data.ndim != 2 or data.shape[1] != 36 or len(data) == 0 or not np.all(np.isfinite(data)):
        raise ValueError("SOMA CSV must be a finite, non-empty 36-column matrix")
    root_pos = data[:, :3].copy()
    # CSV boundary is xyzw; internal convention is wxyz.
    root_quat = data[:, [6, 3, 4, 5]].copy()
    norm = np.linalg.norm(root_quat, axis=1, keepdims=True)
    if np.any(norm < 1e-12):
        raise ValueError("CSV contains a zero-length root quaternion")
    root_quat /= norm
    for i in range(1, len(root_quat)):
        if np.dot(root_quat[i - 1], root_quat[i]) < 0.0:
            root_quat[i] *= -1.0
    source_index = {name: i for i, name in enumerate(source_names)}
    joint_pos = data[:, 7:][:, [source_index[name] for name in target_names]].copy()
    timestamps = np.arange(len(data), dtype=np.float64) / source_fps
    # SOMA import requests the named set supplied by the FK adapter's configured
    # default; callers that need a strict subset should use compile_reference.
    body_names = tuple((metadata or {}).get("body_names", ()))
    if not body_names:
        raise ValueError("metadata.body_names must explicitly request FK bodies")
    return compile_reference(root_pos, root_quat, joint_pos, timestamps,
        motion_id=motion_id, joint_names=target_names, body_names=body_names, fk=fk,
        support_phase=support_phase, allowed_successors=allowed_successors,
        metadata={**dict(metadata or {}), "source_path": str(path), "source_fps": float(source_fps),
                  "source_format": "soma-csv-xyz-xyzw-q29"}, target_hz=target_hz)


def import_retarget_npz(npz_path: str | Path, json_path: str | Path, *, motion_id: str,
                        body_names: Sequence[str], fk: FkCallable,
                        support_phase: Sequence[str] | str,
                        allowed_successors: Sequence[str] = (), target_hz: float = 50.0) -> ReferenceMotion:
    """Compile the safe numerical output of the GVHMR/GMR retarget chain."""
    import json
    document = json.loads(Path(json_path).read_text(encoding="utf-8"))
    with np.load(npz_path, allow_pickle=False) as arrays:
        def array(canonical: str, *aliases: str) -> np.ndarray:
            for key in (canonical,) + aliases:
                if key in arrays:
                    return arrays[key]
            raise ValueError(f"retarget NPZ is missing {canonical}")
        root = array("root_position", "root_pos")
        quat = array("root_quaternion_wxyz", "root_rot")
        joints = array("joint_position", "dof_pos")
        if "timestamps" in arrays:
            timestamps = arrays["timestamps"]
        else:
            fps = document.get("fps")
            if fps is None or float(fps) <= 0:
                raise ValueError("retarget data requires timestamps or explicit positive fps")
            timestamps = np.arange(len(root), dtype=np.float64) / float(fps)
    joint_names = document.get("joint_names")
    if joint_names is None:
        raise ValueError("retarget JSON must provide joint_names")
    return compile_reference(root, quat, joints, timestamps, motion_id=motion_id,
        joint_names=joint_names, body_names=body_names, fk=fk,
        support_phase=support_phase, allowed_successors=allowed_successors,
        metadata={**document, "source_npz": str(npz_path), "source_json": str(json_path),
                  "source_format": "gvhmr-gmr-npz-json"}, target_hz=target_hz)


def _load_callable(spec: str) -> FkCallable:
    module_name, separator, attribute = spec.partition(":")
    if not separator:
        raise ValueError("FK callable must be module:function")
    return getattr(importlib.import_module(module_name), attribute)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--motion-id", required=True)
    parser.add_argument("--source-fps", required=True, type=float)
    parser.add_argument("--source-joints", required=True, help="text file: one source joint name per line")
    parser.add_argument("--target-joints", required=True, help="text file: one target joint name per line")
    parser.add_argument("--fk", required=True, help="injected module:function FK callable")
    parser.add_argument("--body-names", required=True, help="text file: one requested FK link per line")
    parser.add_argument("--support-phase", required=True, help="explicit phase for all frames")
    args = parser.parse_args()
    read_names = lambda p: tuple(x.strip() for x in Path(p).read_text(encoding="utf-8").splitlines() if x.strip())
    motion = import_soma_csv(args.csv, motion_id=args.motion_id, source_fps=args.source_fps,
        source_joint_names=read_names(args.source_joints), target_joint_names=read_names(args.target_joints),
        fk=_load_callable(args.fk), support_phase=args.support_phase,
        metadata={"body_names": read_names(args.body_names)})
    save_reference_motion(motion, args.output)


if __name__ == "__main__":
    main()
