#!/usr/bin/env python3
"""Convert GVHMR AY SMPL-X with a licensed model, then retarget through ScaleRetarget GMR."""
from __future__ import annotations

import argparse
import json
import os
import sys
import tempfile
from pathlib import Path

import numpy as np

JOINT_NAMES = (
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint", "left_knee_joint",
    "left_ankle_pitch_joint", "left_ankle_roll_joint", "right_hip_pitch_joint",
    "right_hip_roll_joint", "right_hip_yaw_joint", "right_knee_joint", "right_ankle_pitch_joint",
    "right_ankle_roll_joint", "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
    "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint",
)


def load_ay_smplx(input_npz: Path, source_fps: float) -> dict[str, np.ndarray]:
    if not np.isfinite(source_fps) or source_fps <= 0:
        raise ValueError("source FPS must be finite and positive")
    with np.load(input_npz, allow_pickle=False) as data:
        required = {"root_orient_ay", "pose_body", "trans_ay", "betas"}
        if missing := required.difference(data.files):
            raise KeyError(f"input misses {sorted(missing)}")
        clean = {key: np.asarray(data[key], dtype=np.float32) for key in required}
    frames = clean["trans_ay"].shape[0]
    if clean["trans_ay"].shape != (frames, 3) or clean["root_orient_ay"].shape != (frames, 3):
        raise ValueError("trans_ay and root_orient_ay must have shape [T, 3]")
    if clean["pose_body"].shape != (frames, 63):
        raise ValueError("pose_body must have shape [T, 63]")
    if clean["betas"].ndim != 1 or not clean["betas"].size:
        raise ValueError("betas must be one static non-empty vector")
    if any(not np.isfinite(value).all() for value in clean.values()):
        raise ValueError("SMPL-X arrays must be finite")
    clean["mocap_frame_rate"] = np.asarray(source_fps, dtype=np.float32)
    clean["gender"] = np.asarray("neutral")
    return clean


def ay_to_zup_about_pelvis(clean: dict[str, np.ndarray], pelvis_offset: np.ndarray) -> dict[str, np.ndarray]:
    """Convert model parameters while preserving the represented shaped-pelvis trajectory."""
    from scipy.spatial.transform import Rotation

    pelvis = np.asarray(pelvis_offset, dtype=np.float32)
    if pelvis.shape != (3,) or not np.isfinite(pelvis).all():
        raise ValueError("pelvis offset must be a finite [3] vector")
    transform = Rotation.from_rotvec([np.pi / 2.0, 0.0, 0.0])
    root = (transform * Rotation.from_rotvec(clean["root_orient_ay"])).as_rotvec().astype(np.float32)
    trans = (transform.apply(clean["trans_ay"] + pelvis) - pelvis).astype(np.float32)
    return {
        "root_orient": root, "pose_body": clean["pose_body"], "trans": trans,
        "betas": clean["betas"], "mocap_frame_rate": clean["mocap_frame_rate"],
        "gender": clean["gender"],
    }


def uniform_timestamps(frame_count: int, fps: float) -> np.ndarray:
    if frame_count < 0 or not np.isfinite(fps) or fps <= 0:
        raise ValueError("frame count and FPS must define a valid uniform timeline")
    return np.arange(frame_count, dtype=np.float64) / float(fps)


def ordered_hinge_names(model, mujoco) -> tuple[str, ...]:
    """Return one-DOF hinges in qpos order, excluding the free root by type."""
    entries: list[tuple[int, str]] = []
    for joint_id in range(model.njnt):
        if model.jnt_type[joint_id] != mujoco.mjtJoint.mjJNT_HINGE:
            continue
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id)
        if not name:
            raise ValueError(f"unnamed hinge joint id {joint_id}")
        entries.append((int(model.jnt_qposadr[joint_id]), name))
    entries.sort()
    addresses = [address for address, _ in entries]
    if addresses != list(range(7, 7 + len(entries))):
        raise ValueError(f"hinge qpos addresses are not contiguous after the free root: {addresses}")
    return tuple(name for _, name in entries)


def _publish(staged: Path, destination: Path) -> None:
    destination.parent.mkdir(parents=True, exist_ok=True)
    try:
        os.link(staged, destination)
    except FileExistsError:
        raise FileExistsError(f"refusing to replace existing output: {destination}") from None
    except OSError as exc:
        raise RuntimeError(f"cannot publish {destination} atomically from project tmp") from exc


def retarget(input_npz: Path, output_npz: Path, output_json: Path, upstream: Path,
             body_models: Path, temp_root: Path, source_fps: float = 30.0,
             target_fps: float = 50.0) -> None:
    input_npz = input_npz.resolve(strict=True)
    output_npz = output_npz.resolve()
    output_json = output_json.resolve()
    upstream = upstream.resolve(strict=True)
    body_models = body_models.resolve(strict=True)
    temp_root = temp_root.resolve()
    if not temp_root.is_relative_to((Path(__file__).resolve().parents[2] / "tmp").resolve()):
        raise ValueError("temporary retarget conversion must stay under project tmp")
    if len({output_npz, output_json}) != 2 or input_npz in {output_npz, output_json}:
        raise ValueError("input and output paths must be pairwise distinct")
    for path in (output_npz, output_json):
        if path.exists() or path.is_symlink():
            raise FileExistsError(f"refusing to replace existing output: {path}")
    if not body_models.is_dir():
        raise FileNotFoundError(f"licensed SMPL-X body models are missing: {body_models}")
    if not np.isfinite(target_fps) or target_fps <= 0:
        raise ValueError("target FPS must be finite and positive")
    clean_ay = load_ay_smplx(input_npz, source_fps)

    robot_xml = upstream / "assets/unitree_g1/g1_mocap_29dof.xml"
    ik_config = upstream / "config/correspondence/gmr/amass_to_unitree_g1.yaml"
    for resource in (robot_xml, ik_config):
        if not resource.is_file():
            raise FileNotFoundError(f"ScaleRetarget resource is missing: {resource}")

    temp_root.mkdir(parents=True, exist_ok=True)
    previous_cwd = Path.cwd()
    try:
        with tempfile.TemporaryDirectory(prefix="gvhmr-amass-", dir=temp_root) as directory:
            directory = Path(directory)
            normalized = directory / "motion.npz"
            staged_npz = directory / "g1_q29.npz"
            staged_json = directory / "g1_q29.json"
            os.chdir(upstream)
            if str(upstream) not in sys.path:
                sys.path.insert(0, str(upstream))
            import mujoco
            import torch
            from omegaconf import OmegaConf
            from scaleretarget.loader.amass_loader import AmassLoader
            from scaleretarget.retargeter.gmr_retargeter import GmrRetargeter

            loader_cfg = OmegaConf.create({
                "data_format": ".npz", "target_fps": target_fps,
                "body_model_path": str(body_models), "exclude_content": [],
                "use_optimized_shape": False,
            })
            loader = AmassLoader(loader_cfg)
            body_model = loader.body_models.get("neutral")
            model_beta_count = getattr(body_model, "num_betas", None)
            if model_beta_count is None:
                shapedirs = getattr(body_model, "shapedirs", None)
                if shapedirs is None:
                    raise ValueError("licensed SMPL-X model does not expose its beta count")
                model_beta_count = shapedirs.shape[-1]
            beta_count = int(model_beta_count)
            if clean_ay["betas"].size != beta_count:
                raise ValueError(f"input has {clean_ay['betas'].size} betas; body model expects {beta_count}")
            model_device = next(body_model.parameters()).device
            with torch.inference_mode():
                shaped = body_model(betas=torch.as_tensor(clean_ay["betas"], device=model_device).view(1, -1))
            pelvis = shaped.joints[0, 0].detach().cpu().numpy().astype(np.float32)
            normalized_data = ay_to_zup_about_pelvis(clean_ay, pelvis)
            np.savez_compressed(normalized, **normalized_data)
            frames, extras = loader._load_sample(str(normalized))
            config = OmegaConf.create({
                "robot": {"robot_xml_path": str(robot_xml)}, "ik_config": str(ik_config),
                "solver": "daqp", "damping": 0.5, "use_velocity_limit": False,
                "viewer": {"enable_viewer": False},
            })
            gmr = GmrRetargeter(config)
            hinge_names = ordered_hinge_names(gmr.model, mujoco)
            if hinge_names != JOINT_NAMES:
                raise ValueError(f"GMR hinge qpos order does not match q29 contract: {hinge_names}")
            gmr.update(extras)
            qpos = np.asarray(gmr.retarget(frames), dtype=np.float32)
            if qpos.ndim != 2 or qpos.shape[1] != 36:
                raise ValueError(f"GMR returned {qpos.shape}; expected [T, 7+29]")
            fps = float(extras["fps"])
            timestamps = uniform_timestamps(qpos.shape[0], fps)
            np.savez_compressed(staged_npz, root_position=qpos[:, :3],
                                root_quaternion_wxyz=qpos[:, 3:7],
                                joint_position=qpos[:, 7:], timestamps=timestamps)
            metadata = {
                "schema_version": 1, "source": str(input_npz), "fps": fps,
                "frames": qpos.shape[0], "joint_names": list(JOINT_NAMES),
                "quaternion_order": "wxyz", "coordinates": "right-handed Z-up, meters/radians",
                "retargeter": "ScaleRetarget GmrRetargeter",
                "coordinate_transform": "GVHMR AY to Z-up Rx(+pi/2) about shaped neutral SMPL-X pelvis",
                "pelvis_offset_ay": pelvis.tolist(), "smplx_gender": "neutral",
                "smplx_beta_count": beta_count,
            }
            staged_json.write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
            _publish(staged_npz, output_npz)
            try:
                _publish(staged_json, output_json)
            except Exception:
                output_npz.unlink(missing_ok=True)
                raise
    finally:
        os.chdir(previous_cwd)


def main() -> None:
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser()
    parser.add_argument("input_npz", type=Path)
    parser.add_argument("output_npz", type=Path)
    parser.add_argument("output_json", type=Path)
    parser.add_argument("--source-fps", type=float, default=30.0)
    parser.add_argument("--target-fps", type=float, default=50.0)
    parser.add_argument("--upstream", type=Path, default=root / "third_party/ScaleBFM/ScaleRetarget")
    parser.add_argument("--body-models", type=Path, required=True,
                        help="explicit licensed SMPL-X body-model directory (normally under models/)")
    parser.add_argument("--temp-root", type=Path, default=root / "tmp/conversions")
    args = parser.parse_args()
    retarget(args.input_npz, args.output_npz, args.output_json, args.upstream,
             args.body_models, args.temp_root, args.source_fps, args.target_fps)


if __name__ == "__main__":
    main()
