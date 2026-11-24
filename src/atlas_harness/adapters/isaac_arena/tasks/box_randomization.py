"""Episode-only Arena box/shelf randomization without provider imports."""

from __future__ import annotations

import math
import zlib
from typing import Mapping

import numpy as np


def _local_rng(episode_seed: int, record_name: str, env_index: int) -> np.random.Generator:
    name_seed = zlib.crc32(record_name.encode("utf-8")) & 0xFFFFFFFF
    mixed = (
        (int(episode_seed) & 0xFFFFFFFFFFFFFFFF)
        ^ name_seed
        ^ ((env_index + 1) * 0x85EBCA77)
    ) & 0xFFFFFFFFFFFFFFFF
    return np.random.default_rng(mixed)


def _sample_position(base: np.ndarray, spec: Mapping[str, object], rng) -> np.ndarray:
    result = np.asarray(base, dtype=np.float32).copy()
    for index, axis in enumerate(("x", "y", "z")):
        bounds = spec.get(axis)
        if bounds is not None:
            low, high = sorted(map(float, bounds))
            result[index] = rng.uniform(low, high) if high > low else low
    return result


def _apply_yaw(base_wxyz: np.ndarray, yaw: float) -> np.ndarray:
    base = np.asarray(base_wxyz, dtype=np.float64)
    norm = np.linalg.norm(base)
    base = base / norm if norm >= 1.0e-8 else np.array([1.0, 0.0, 0.0, 0.0])
    yaw_q = np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])
    w1, x1, y1, z1 = yaw_q
    w2, x2, y2, z2 = base
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ],
        dtype=np.float32,
    )


def _world_pose(prim):
    from pxr import Usd, UsdGeom

    matrix = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(prim)
    translation = matrix.ExtractTranslation()
    quaternion = matrix.ExtractRotationQuat()
    imaginary = quaternion.GetImaginary()
    return (
        np.array(translation, dtype=np.float32),
        np.array(
            [quaternion.GetReal(), imaginary[0], imaginary[1], imaginary[2]],
            dtype=np.float32,
        ),
    )


def _write_world_pose(prim, position: np.ndarray, quaternion_wxyz: np.ndarray) -> None:
    from pxr import Gf, Usd, UsdGeom

    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    parent = prim.GetParent()
    parent_world = (
        cache.GetLocalToWorldTransform(parent)
        if parent is not None and parent.IsValid()
        else Gf.Matrix4d(1.0)
    )
    quaternion = Gf.Quatd(
        float(quaternion_wxyz[0]),
        Gf.Vec3d(*map(float, quaternion_wxyz[1:4])),
    )
    target_world = Gf.Matrix4d().SetRotate(quaternion)
    target_world.SetTranslateOnly(Gf.Vec3d(*map(float, position)))
    local = target_world * parent_world.GetInverse()
    xformable = UsdGeom.Xformable(prim)
    op = next(
        (item for item in xformable.GetOrderedXformOps() if item.GetOpType() == UsdGeom.XformOp.TypeTransform),
        None,
    )
    (op or xformable.AddTransformOp()).Set(local)


def randomize_episode(scene, spec: Mapping[str, object], *, seed: int) -> None:
    """Apply the source's world-frame ranges once; attempts preserve world state."""
    import torch
    import omni.usd

    randomization = spec["randomization"]  # type: ignore[index]
    box_spec = randomization["box"]  # type: ignore[index]
    box_rng = _local_rng(seed, "box", 0)
    box = scene["box"]
    state = box.data.default_root_state.clone()
    base_position = state[0, :3].detach().cpu().numpy()
    state[0, :3] = torch.as_tensor(
        _sample_position(base_position, box_spec, box_rng),
        device=state.device,
        dtype=state.dtype,
    )
    low, high = sorted(map(float, box_spec["yaw_rad"]))
    yaw = float(box_rng.uniform(low, high)) if high > low else low
    state[0, 3:7] = torch.as_tensor(
        _apply_yaw(state[0, 3:7].detach().cpu().numpy(), yaw),
        device=state.device,
        dtype=state.dtype,
    )
    state[0, 7:13] = 0.0
    box.write_root_state_to_sim(state)

    stage = omni.usd.get_context().get_stage()
    shelf = None
    for path in ("/World/envs/env_0/Shelf", "/World/envs/env_0/Shelf/PRootNode"):
        candidate = stage.GetPrimAtPath(path)
        if candidate and candidate.IsValid() and candidate.IsActive():
            shelf = candidate
            break
    if shelf is None:
        raise RuntimeError("shelf prim missing during episode randomization")

    default = getattr(scene, "_atlas_shelf_default_pose", None)
    if default is None:
        default = _world_pose(shelf)
        setattr(scene, "_atlas_shelf_default_pose", default)
    shelf_spec = randomization["shelf"]  # type: ignore[index]
    shelf_rng = _local_rng(seed, "shelf", 0)
    position = _sample_position(default[0], shelf_spec, shelf_rng)
    low, high = sorted(map(float, shelf_spec["yaw_rad"]))
    yaw = float(shelf_rng.uniform(low, high)) if high > low else low
    _write_world_pose(shelf, position, _apply_yaw(default[1], yaw))
