"""Import official HumanoidArena TWIST2 measured robot references.

Only measured robot root/body29 state crosses this boundary.  Object state, reward and
success fields, human/Dex3 hand state, and TWIST2 target actions remain source-only.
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

# Legacy Box invocations use the original Hugging Face release unless callers
# explicitly select the official ModelScope dataset for the six new sources.
ARENA_REPOSITORY = "WilliamWang16/HumanoidArena_raw"
ARENA_REPOSITORY_URL = "https://huggingface.co/datasets/WilliamWang16/HumanoidArena_raw"
MODELSCOPE_ARENA_REPOSITORY = "Twang2026/HumanoidArena_raw"
MODELSCOPE_ARENA_REPOSITORY_URL = "https://www.modelscope.cn/datasets/Twang2026/HumanoidArena_raw"
ARENA_LICENSE = "CC-BY-NC-4.0"
ARENA_TASK = "Isaac-Move-PickPlace-Box-G129-Dex3-Wholedoby"
FOOTBALL_UNVERSIONED_TASK = "Isaac-Move-Football-Single-G129-Dex3-Wholebody"
ARENA_SCHEMA = "twist2_episode_v2"
ARENA_FPS = 50.0

# Raw robot_qpos_before_decimation/qvel arrays use the controller's TWIST2 layout.
# Keep the named source contract; never infer a layout from its array width.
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
    video_relative_path: str | None
    vision_frame_indices: np.ndarray | None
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


def _optional_video_declaration(
    arrays: np.lib.npyio.NpzFile, count: int, source_fps: float, *, allow_embedded_vision_only: bool,
) -> tuple[str | None, np.ndarray | None]:
    fields = ("vision_storage_format", "vision_rgb_video_path", "vision_rgb_video_fps",
              "vision_rgb_video_num_frames", "vision_frame_indices")
    present = [key in arrays for key in fields]
    if not any(present):
        return None, None
    # Only the selected unversioned Football artifact stores embedded vision and
    # frame indices but no paired-video declaration. Versioned sources cannot use
    # this exception: partial media fields remain invalid.
    if not all(present):
        if allow_embedded_vision_only and present == [False, False, False, False, True]:
            indices = np.asarray(arrays["vision_frame_indices"], dtype=np.int64)
            if indices.shape != (count,) or not np.array_equal(indices, np.arange(count)):
                raise ValueError("embedded-vision source frame indices must match control frames")
            return None, None
        raise ValueError("incomplete HumanoidArena video declaration")
    storage = str(_scalar(arrays, "vision_storage_format"))
    path = str(_scalar(arrays, "vision_rgb_video_path"))
    fps = float(_scalar(arrays, "vision_rgb_video_fps"))
    video_count = int(_scalar(arrays, "vision_rgb_video_num_frames"))
    indices = np.asarray(arrays["vision_frame_indices"], dtype=np.int64)
    if (storage != "video_v1" or not path or video_count != count or not np.isclose(fps, source_fps)
            or indices.shape != (count,) or not np.array_equal(indices, np.arange(count))):
        raise ValueError("ordinary front video must declare a one-to-one control-frame mapping")
    return path, indices


def load_arena_twist2_measured(
    npz_path: str | Path, *, revision: str, expected_task: str = ARENA_TASK,
    expected_sha256: str | None = None, repository: str = ARENA_REPOSITORY,
    repository_url: str = ARENA_REPOSITORY_URL, source_artifact_path: str | None = None,
) -> ArenaMeasuredEpisode:
    """Load one strict numerical TWIST2 episode without decoding optional media."""
    path = Path(npz_path)
    if re.fullmatch(r"[0-9a-fA-F]{40}", revision) is None:
        raise ValueError("revision must be an immutable 40-character hexadecimal commit")
    if (not expected_task.strip() or not repository.strip() or not repository_url.startswith("https://")
            or source_artifact_path is not None and (not source_artifact_path.strip() or Path(source_artifact_path).is_absolute())):
        raise ValueError("expected task, official HTTPS repository identity, and relative source artifact path are required")
    actual_sha256 = _sha256(path)
    if expected_sha256 is not None and actual_sha256 != expected_sha256.lower():
        raise ValueError("source NPZ SHA-256 does not match official provenance")
    with np.load(path, allow_pickle=False) as arrays:
        # Football's selected official TWIST2 record has no schema_version scalar.
        # Its explicit measured arrays and internally consistent timing contract
        # below are still required; preserve that absence rather than manufacture a label.
        schema = str(_scalar(arrays, "schema_version")) if "schema_version" in arrays else None
        task = str(_scalar(arrays, "task"))
        count = int(_scalar(arrays, "num_frames"))
        if task != expected_task or (schema != ARENA_SCHEMA and not (schema is None and task == FOOTBALL_UNVERSIONED_TASK)):
            raise ValueError(f"unsupported HumanoidArena source: schema={schema!r}, task={task!r}")
        if count <= 0:
            raise ValueError("episode must contain at least one frame")
        control_frequency = np.asarray(arrays["system_control_frequency"], dtype=np.float64)
        physics_dt = np.asarray(arrays["system_physics_dt"], dtype=np.float64)
        decimation = np.asarray(arrays["system_decimation"], dtype=np.int64)
        if (control_frequency.shape != (count,) or physics_dt.shape != (count,)
                or decimation.shape != (count,) or not np.all(np.isfinite(control_frequency))
                or not np.allclose(physics_dt, 0.001) or not np.all(decimation > 0)
                or not np.allclose(control_frequency * physics_dt * decimation, 1.0)):
            raise ValueError("TWIST2 timing must be a finite control frequency consistent with dt and decimation")
        source_fps = float(control_frequency[0])
        if not np.allclose(control_frequency, source_fps):
            raise ValueError("TWIST2 control frequency must be constant within one episode")
        root = np.asarray(arrays["robot_root_position"], dtype=np.float64)
        quat = np.asarray(arrays["robot_root_orientation"], dtype=np.float64)
        raw_joint = np.asarray(arrays["robot_qpos_before_decimation"], dtype=np.float64)
        if root.shape != (count, 3) or quat.shape != (count, 4) or raw_joint.shape != (count, 29):
            raise ValueError("measured root/q29 arrays have invalid shapes")
        if not all(np.all(np.isfinite(value)) for value in (root, quat, raw_joint)):
            raise ValueError("measured reference arrays must be finite")
        norms = np.linalg.norm(quat, axis=1)
        if np.any(norms < 1e-12) or not np.allclose(norms, 1.0, atol=1e-4):
            raise ValueError("robot_root_orientation must contain unit wxyz quaternions")
        quat = quat / norms[:, None]
        for index in range(1, count):
            if np.dot(quat[index - 1], quat[index]) < 0.0:
                quat[index] *= -1.0
        source_index = {name: i for i, name in enumerate(TWIST2_BODY29_NAMES)}
        reordered = raw_joint[:, [source_index[name] for name in CANONICAL_BODY29_NAMES]]
        if schema == ARENA_SCHEMA:
            if "vla_state_dof_pos_29" not in arrays:
                raise ValueError("versioned TWIST2 source requires vla_state_dof_pos_29 named reorder")
            canonical = np.asarray(arrays["vla_state_dof_pos_29"], dtype=np.float64)
            if canonical.shape != reordered.shape or not np.allclose(canonical, reordered, atol=1e-7, rtol=0.0):
                raise ValueError("raw q29 does not match the release's authoritative named reorder")
            joint_order_source = "versioned release vla_state_dof_pos_29 cross-check"
        else:
            # The exact selected Football artifact has no schema label or canonical
            # q29 duplicate; its order is the established TWIST2_BODY29_NAMES contract.
            joint_order_source = "selected unversioned Football TWIST2 record; explicit TWIST2_BODY29_NAMES contract"
        video_path, frame_indices = _optional_video_declaration(
            arrays, count, source_fps, allow_embedded_vision_only=(schema is None and task == FOOTBALL_UNVERSIONED_TASK),
        )
        if "vla_action_hand_binary" in arrays:
            hand = np.asarray(arrays["vla_action_hand_binary"], dtype=np.float64)
            if hand.shape != (count, 2) or not np.all(np.isin(hand, (0.0, 1.0))):
                raise ValueError("source hand binary must be a finite two-channel binary description")
            transitions = np.flatnonzero(np.any(np.diff(hand, axis=0) != 0.0, axis=1)) + 1
            hand_summary: Mapping[str, object] = {"present_but_not_imported": True,
                "unique": np.unique(hand, axis=0).astype(int).tolist(),
                "transition_frame_indices": transitions.astype(int).tolist(),
                "reason": "Dex3 source description is not a Revo2 command"}
        else:
            hand_summary = {"present_but_not_imported": False,
                "reason": "source contains no vla_action_hand_binary; no hand command inferred"}
    return ArenaMeasuredEpisode(root, quat, reordered, np.arange(count, dtype=np.float64) / source_fps,
        CANONICAL_BODY29_NAMES, video_path, frame_indices, hand_summary,
        {"repository": repository, "repository_url": repository_url, "revision": revision.lower(),
         "license": ARENA_LICENSE, "source_path": str(path), "source_artifact_path": source_artifact_path,
         "source_sha256": actual_sha256,
         "source_format": schema if schema is not None else "unversioned TWIST2 record (schema_version absent)",
         "schema_version_present": schema is not None, "joint_order_source": joint_order_source,
         "task": task, "source_fps": source_fps,
         "clock": "control-frame index / source_fps; system_timestamp excluded",
         "root_frame": "Isaac world, right-handed Z-up, meters, wxyz", "joint_units": "radians",
         "trajectory_semantics": "measured simulated robot root and body29; not VLA target or ScaleBFM action"})


def import_arena_twist2(
    npz_path: str | Path, *, revision: str, motion_id: str, body_names: Sequence[str], fk: FkCallable,
    expected_task: str = ARENA_TASK, support_phase: Sequence[str] | str = "unknown",
    allowed_successors: Sequence[str] = (), expected_sha256: str | None = None,
    repository: str = ARENA_REPOSITORY, repository_url: str = ARENA_REPOSITORY_URL,
    source_artifact_path: str | None = None, video_path: str | Path | None = None, demo_id: str | None = None,
    expected_video_sha256: str | None = None,
) -> object:
    """Compile a source-only episode, optionally validating its paired local MP4."""
    if video_path is None and expected_video_sha256 is not None:
        raise ValueError("video SHA-256 requires a paired video")
    episode = load_arena_twist2_measured(npz_path, revision=revision, expected_task=expected_task,
        expected_sha256=expected_sha256, repository=repository, repository_url=repository_url,
        source_artifact_path=source_artifact_path)
    metadata = {**dict(episode.provenance), "hand_binary_source_summary": dict(episode.hand_binary_source_summary),
        "optional_video_declaration": ("present but not consumed in source-only import"
            if episode.video_relative_path is not None else "absent; embedded vision is not imported"),
        "excluded_source_classes": ["env_obj_*", "episode_init_env_obj_*", "human_*", "pico_*",
            "Dex3 finger commands", "robot_action_mimic", "vla_action*", "vision_rgb", "vision_depth",
            "system_timestamp"]}
    if video_path is not None:
        if demo_id is None or not demo_id.strip():
            raise ValueError("paired video requires an explicit nonempty demo ID")
        if episode.video_relative_path is None or episode.vision_frame_indices is None:
            raise ValueError("source has no complete paired-video declaration")
        video = Path(video_path)
        if not video.is_file() or video.name != Path(episode.video_relative_path).name:
            raise ValueError("paired video basename must match the path declared by the NPZ")
        video_sha256 = _sha256(video)
        if expected_video_sha256 is not None and video_sha256 != expected_video_sha256.lower():
            raise ValueError("paired video SHA-256 does not match official provenance")
        bundle = DemoBundle(demo_id=demo_id, video=video.resolve(), media_kind="official_robot_recording",
            source=f"{repository_url}@{revision.lower()}; file SHA-256 {video_sha256}", license=ARENA_LICENSE)
        actual_pts = np.asarray(DemoReader(bundle).timestamps, dtype=np.float64)
        expected_pts = episode.vision_frame_indices.astype(np.float64) / float(episode.provenance["source_fps"])
        if actual_pts.shape != expected_pts.shape or not np.allclose(actual_pts, expected_pts, atol=1e-6, rtol=0.0):
            raise ValueError("paired video PTS must exactly match vision_frame_indices / source_fps")
        metadata.update({"source_demo_id": demo_id, "video_path": str(video),
            "video_relative_path": episode.video_relative_path, "video_sha256": video_sha256,
            "video_pts_clock": "vision_frame_indices / source_fps verified with local ffprobe",
            "vision_frame_count": len(episode.vision_frame_indices)})
    elif demo_id is not None:
        raise ValueError("source-only import must not assign a demo ID")
    return compile_reference(episode.root_position, episode.root_quaternion_wxyz, episode.joint_position,
        episode.timestamps, motion_id=motion_id, joint_names=episode.joint_names, body_names=body_names,
        fk=fk, support_phase=support_phase, allowed_successors=allowed_successors, metadata=metadata,
        target_hz=ARENA_FPS)
