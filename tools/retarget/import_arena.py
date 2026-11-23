"""Import a HumanoidArena raw TWIST2 episode as a measured robot reference.

This boundary intentionally imports only measured body/root arrays. Simulator object
state, human/Dex3 hand arrays, VLA labels, and TWIST2 target actions are not copied
into the resulting ReferenceMotion.
"""
from __future__ import annotations

import hashlib
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping, Sequence

import numpy as np

from atlas_harness.storage.demos import DemoBundle, DemoReader
from tools.retarget.import_motion import FkCallable, compile_reference

ARENA_REPOSITORY = "WilliamWang16/HumanoidArena_raw"
ARENA_LICENSE = "CC-BY-NC-4.0"
ARENA_TASK = "Isaac-Move-PickPlace-Box-G129-Dex3-Wholedoby"
ARENA_SCHEMA = "twist2_episode_v2"
ARENA_FPS = 50.0

# Raw robot_qpos_before_decimation/qvel arrays are in the controller's TWIST2
# layout. Keep this source contract explicit rather than inferring it from width.
CANONICAL_BODY29_NAMES = (
    "left_hip_pitch_joint", "right_hip_pitch_joint", "waist_yaw_joint",
    "left_hip_roll_joint", "right_hip_roll_joint", "waist_roll_joint",
    "left_hip_yaw_joint", "right_hip_yaw_joint", "waist_pitch_joint",
    "left_knee_joint", "right_knee_joint", "left_shoulder_pitch_joint",
    "right_shoulder_pitch_joint", "left_ankle_pitch_joint", "right_ankle_pitch_joint",
    "left_shoulder_roll_joint", "right_shoulder_roll_joint", "left_ankle_roll_joint",
    "right_ankle_roll_joint", "left_shoulder_yaw_joint", "right_shoulder_yaw_joint",
    "left_elbow_joint", "right_elbow_joint", "left_wrist_roll_joint",
    "right_wrist_roll_joint", "left_wrist_pitch_joint", "right_wrist_pitch_joint",
    "left_wrist_yaw_joint", "right_wrist_yaw_joint",
)

TWIST2_BODY29_NAMES = (
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
    "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
    "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint",
    "left_wrist_yaw_joint", "right_shoulder_pitch_joint", "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint", "right_elbow_joint", "right_wrist_roll_joint",
    "right_wrist_pitch_joint", "right_wrist_yaw_joint",
)


@dataclass(frozen=True)
class ArenaMeasuredEpisode:
    root_position: np.ndarray
    root_quaternion_wxyz: np.ndarray
    joint_position: np.ndarray
    timestamps: np.ndarray
    joint_names: tuple[str, ...]
    video_relative_path: str
    vision_frame_indices: np.ndarray
    hand_binary_source_summary: Mapping[str, object]
    provenance: Mapping[str, object]


def _scalar(arrays: np.lib.npyio.NpzFile, key: str) -> object:
    if key not in arrays or arrays[key].shape != ():
        raise ValueError(f"HumanoidArena episode requires scalar {key}")
    return arrays[key].item()


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def load_arena_twist2_measured(
    npz_path: str | Path,
    *,
    revision: str,
    expected_sha256: str | None = None,
) -> ArenaMeasuredEpisode:
    """Load the strict numerical subset of one raw, ordinary TWIST2 episode.

    The episode clock is frame_index / 50 Hz. ``system_timestamp`` is explicitly
    rejected as a motion clock because it is a wall/acquisition timestamp.
    """
    path = Path(npz_path)
    if re.fullmatch(r"[0-9a-fA-F]{40}", revision) is None:
        raise ValueError("revision must be an immutable 40-character hexadecimal commit")
    revision = revision.lower()
    actual_sha256 = _sha256(path)
    if expected_sha256 is not None and actual_sha256 != expected_sha256.lower():
        raise ValueError("source NPZ SHA-256 does not match provenance")

    with np.load(path, allow_pickle=False) as arrays:
        schema = str(_scalar(arrays, "schema_version"))
        task = str(_scalar(arrays, "task"))
        count = int(_scalar(arrays, "num_frames"))
        storage = str(_scalar(arrays, "vision_storage_format"))
        video_path = str(_scalar(arrays, "vision_rgb_video_path"))
        video_fps = float(_scalar(arrays, "vision_rgb_video_fps"))
        video_count = int(_scalar(arrays, "vision_rgb_video_num_frames"))
        if schema != ARENA_SCHEMA or task != ARENA_TASK or storage != "video_v1":
            raise ValueError(f"unsupported HumanoidArena source: {schema!r}, {task!r}, {storage!r}")
        if count <= 0 or video_count != count or not np.isclose(video_fps, ARENA_FPS):
            raise ValueError("episode and 50 Hz front-video frame counts must agree")
        control_frequency = np.asarray(arrays["system_control_frequency"], dtype=np.float64)
        physics_dt = np.asarray(arrays["system_physics_dt"], dtype=np.float64)
        decimation = np.asarray(arrays["system_decimation"], dtype=np.int64)
        if (control_frequency.shape != (count,) or not np.allclose(control_frequency, ARENA_FPS) or
                physics_dt.shape != (count,) or not np.allclose(physics_dt, 0.001) or
                decimation.shape != (count,) or not np.all(decimation == 20)):
            raise ValueError("TWIST2 control clock must be 50 Hz from dt=0.001 and decimation=20")
        frame_indices = np.asarray(arrays["vision_frame_indices"], dtype=np.int64)
        if frame_indices.shape != (count,) or not np.array_equal(frame_indices, np.arange(count)):
            raise ValueError("ordinary front video must map one-to-one to control frames")

        root = np.asarray(arrays["robot_root_position"], dtype=np.float64)
        quat = np.asarray(arrays["robot_root_orientation"], dtype=np.float64)
        raw_joint = np.asarray(arrays["robot_qpos_before_decimation"], dtype=np.float64)
        if root.shape != (count, 3) or quat.shape != (count, 4) or raw_joint.shape != (count, 29):
            raise ValueError("measured root/q29 arrays have invalid shapes")
        if not all(np.all(np.isfinite(x)) for x in (root, quat, raw_joint)):
            raise ValueError("measured reference arrays must be finite")
        norms = np.linalg.norm(quat, axis=1)
        if np.any(norms < 1e-12) or not np.allclose(norms, 1.0, atol=1e-4):
            raise ValueError("robot_root_orientation must contain unit wxyz quaternions")
        quat = quat / norms[:, None]
        for index in range(1, count):
            if np.dot(quat[index - 1], quat[index]) < 0.0:
                quat[index] *= -1.0

        canonical = np.asarray(arrays["vla_state_dof_pos_29"], dtype=np.float64)
        source_index = {name: i for i, name in enumerate(TWIST2_BODY29_NAMES)}
        reordered = raw_joint[:, [source_index[name] for name in CANONICAL_BODY29_NAMES]]
        # The release stores this duplicate canonical state as a useful integrity
        # check, but the imported reference remains derived from measured raw q29.
        if canonical.shape != reordered.shape or not np.allclose(canonical, reordered, atol=1e-7, rtol=0.0):
            raise ValueError("raw q29 does not match the release's authoritative named reorder")

        hand = np.asarray(arrays["vla_action_hand_binary"], dtype=np.float64)
        if hand.shape != (count, 2) or not np.all(np.isin(hand, (0.0, 1.0))):
            raise ValueError("source hand binary must be a finite two-channel binary description")
        transitions = np.flatnonzero(np.any(np.diff(hand, axis=0) != 0.0, axis=1)) + 1

    return ArenaMeasuredEpisode(
        root_position=root,
        root_quaternion_wxyz=quat,
        joint_position=reordered,
        timestamps=np.arange(count, dtype=np.float64) / ARENA_FPS,
        joint_names=CANONICAL_BODY29_NAMES,
        video_relative_path=video_path,
        vision_frame_indices=frame_indices,
        hand_binary_source_summary={
            "present_but_not_imported": True,
            "unique": np.unique(hand, axis=0).astype(int).tolist(),
            "transition_frame_indices": transitions.astype(int).tolist(),
            "reason": "Dex3 source description is not a Revo2 command",
        },
        provenance={
            "repository": ARENA_REPOSITORY,
            "revision": revision,
            "license": ARENA_LICENSE,
            "source_path": str(path),
            "source_sha256": actual_sha256,
            "source_format": ARENA_SCHEMA,
            "task": ARENA_TASK,
            "source_fps": ARENA_FPS,
            "clock": "vision_frame_indices / 50; system_timestamp excluded",
            "root_frame": "Isaac world, right-handed Z-up, meters, wxyz",
            "joint_units": "radians",
            "trajectory_semantics": "measured simulated robot root and body29; not VLA target or ScaleBFM action",
        },
    )


def import_arena_twist2(
    npz_path: str | Path,
    *,
    video_path: str | Path,
    demo_id: str,
    revision: str,
    motion_id: str,
    body_names: Sequence[str],
    fk: FkCallable,
    support_phase: Sequence[str] | str = "unknown",
    allowed_successors: Sequence[str] = (),
    expected_sha256: str | None = None,
    expected_video_sha256: str | None = None,
) -> object:
    """Compile a strict raw episode after probing its paired local video."""
    if not demo_id.strip():
        raise ValueError("demo_id must be explicit")
    episode = load_arena_twist2_measured(
        npz_path, revision=revision, expected_sha256=expected_sha256
    )
    video = Path(video_path)
    if not video.is_file() or video.name != Path(episode.video_relative_path).name:
        raise ValueError("paired video basename must match the path declared by the NPZ")
    video_sha256 = _sha256(video)
    if expected_video_sha256 is not None and video_sha256 != expected_video_sha256.lower():
        raise ValueError("paired video SHA-256 does not match provenance")
    bundle = DemoBundle(
        demo_id=demo_id,
        video=video.resolve(),
        media_kind="official_robot_recording",
        source=f"https://huggingface.co/datasets/{ARENA_REPOSITORY}@{revision}",
        license=ARENA_LICENSE,
    )
    reader = DemoReader(bundle)
    expected_pts = episode.vision_frame_indices.astype(np.float64) / ARENA_FPS
    actual_pts = np.asarray(reader.timestamps, dtype=np.float64)
    if actual_pts.shape != expected_pts.shape or not np.allclose(actual_pts, expected_pts, atol=1e-6, rtol=0.0):
        raise ValueError("paired video PTS must exactly match vision_frame_indices / 50")
    return compile_reference(
        episode.root_position,
        episode.root_quaternion_wxyz,
        episode.joint_position,
        episode.timestamps,
        motion_id=motion_id,
        joint_names=episode.joint_names,
        body_names=body_names,
        fk=fk,
        support_phase=support_phase,
        allowed_successors=allowed_successors,
        metadata={
            **dict(episode.provenance),
            "source_demo_id": demo_id,
            "video_path": str(video),
            "video_relative_path": episode.video_relative_path,
            "video_sha256": video_sha256,
            "video_pts_clock": "vision_frame_indices / 50 verified with local ffprobe",
            "vision_frame_count": len(episode.vision_frame_indices),
            "hand_binary_source_summary": dict(episode.hand_binary_source_summary),
            "excluded_source_classes": [
                "env_obj_*", "episode_init_env_obj_*", "human_*", "pico_*",
                "Dex3 finger commands", "robot_action_mimic", "vla_action*", "system_timestamp",
            ],
        },
        target_hz=ARENA_FPS,
    )
