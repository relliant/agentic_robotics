"""Private stdio protocol for the isolated SAM3 service.

Arrays are represented as JSON objects with an explicit safe dtype and shape.  The
protocol deliberately has no project-imposed payload or detection-count limits.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np

from atlas_harness.core.grounding import RgbdFrame, Segmentation

_SAFE_DTYPES = {"bool", "uint8", "float32", "float64"}


def encode_array(value: np.ndarray) -> dict[str, Any]:
    array = np.asarray(value)
    if array.dtype.fields is not None or array.dtype.hasobject or array.dtype.name not in _SAFE_DTYPES:
        raise ValueError("SAM3 protocol array dtype is not safe")
    data = array.tolist()
    if np.issubdtype(array.dtype, np.floating):
        def json_float(item):
            if isinstance(item, list):
                return [json_float(child) for child in item]
            if np.isnan(item):
                return "__sam3_nan__"
            if np.isposinf(item):
                return "__sam3_inf__"
            if np.isneginf(item):
                return "__sam3_ninf__"
            return item
        data = json_float(data)
    return {"dtype": array.dtype.name, "shape": list(array.shape), "data": data}


def decode_array(value: Any) -> np.ndarray:
    if not isinstance(value, dict) or set(value) != {"dtype", "shape", "data"}:
        raise ValueError("invalid SAM3 protocol array")
    dtype, shape = value["dtype"], value["shape"]
    if dtype not in _SAFE_DTYPES or not isinstance(shape, list) or any(type(n) is not int or n < 0 for n in shape):
        raise ValueError("invalid SAM3 protocol array metadata")
    data = value["data"]
    if dtype.startswith("float"):
        def restore_special(item):
            if isinstance(item, list):
                return [restore_special(child) for child in item]
            if item == "__sam3_nan__":
                return float("nan")
            if item == "__sam3_inf__":
                return float("inf")
            if item == "__sam3_ninf__":
                return float("-inf")
            return item
        data = restore_special(data)
    array = np.asarray(data, dtype=np.dtype(dtype))
    if 0 in shape:
        # Nested lists retain dimensions only up to the first empty axis.
        if array.shape != tuple(shape[:shape.index(0) + 1]):
            raise ValueError("SAM3 protocol array shape does not match metadata")
        array = array.reshape(tuple(shape))
    if array.shape != tuple(shape) or array.dtype.fields is not None or array.dtype.hasobject:
        raise ValueError("SAM3 protocol array shape does not match metadata")
    return array


@dataclass(frozen=True)
class RgbSample:
    frame_id: int
    episode_id: int
    spec_version: int
    rgb: np.ndarray


def encode_rgb(frame: RgbdFrame) -> dict[str, Any]:
    return {"frame_id": frame.frame_id, "episode_id": frame.episode_id,
            "spec_version": frame.spec_version, "rgb": encode_array(frame.rgb)}


def decode_rgb(value: Any) -> RgbSample:
    keys = ("frame_id", "episode_id", "spec_version")
    if (not isinstance(value, dict) or set(value) != {*keys, "rgb"}
            or any(type(value[key]) is not int for key in keys)):
        raise ValueError("invalid SAM3 RGB sample identity")
    rgb = decode_array(value["rgb"])
    if rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3:
        raise ValueError("expected a uint8 HWC RGB sample")
    return RgbSample(*(value[key] for key in keys), rgb)


def encode_frame(frame: RgbdFrame) -> dict[str, Any]:
    return {
        "frame_id": frame.frame_id,
        "episode_id": frame.episode_id,
        "spec_version": frame.spec_version,
        "timestamp": float(frame.timestamp),
        "rgb": encode_array(frame.rgb),
        "depth": encode_array(frame.depth),
        "intrinsic": encode_array(frame.intrinsic),
        "camera_position": encode_array(frame.camera_position),
        "camera_quaternion_wxyz": encode_array(frame.camera_quaternion_wxyz),
    }


def decode_frame(value: Any) -> RgbdFrame:
    if not isinstance(value, dict) or set(value) != {
        "frame_id", "episode_id", "spec_version", "timestamp", "rgb", "depth", "intrinsic",
        "camera_position", "camera_quaternion_wxyz",
    }:
        raise ValueError("invalid SAM3 protocol frame")
    if (any(type(value[key]) is not int for key in ("frame_id", "episode_id", "spec_version"))
            or not isinstance(value["timestamp"], (int, float)) or not np.isfinite(value["timestamp"])):
        raise ValueError("invalid SAM3 protocol frame identity")
    return RgbdFrame(value["frame_id"], value["episode_id"], value["spec_version"], float(value["timestamp"]),
                     decode_array(value["rgb"]), decode_array(value["depth"]), decode_array(value["intrinsic"]),
                     decode_array(value["camera_position"]), decode_array(value["camera_quaternion_wxyz"]))


def encode_segmentation(result: Segmentation) -> dict[str, Any]:
    return {
        "frame_id": result.frame_id, "episode_id": result.episode_id, "spec_version": result.spec_version,
        "phrase": result.phrase, "masks": encode_array(result.masks), "scores": encode_array(result.scores),
        "boxes": encode_array(result.boxes),
    }


def decode_segmentation(value: Any, frame: RgbdFrame, phrase: str) -> Segmentation:
    if not isinstance(value, dict) or set(value) != {
        "frame_id", "episode_id", "spec_version", "phrase", "masks", "scores", "boxes",
    }:
        raise ValueError("invalid SAM3 protocol segmentation")
    identity = (value["frame_id"], value["episode_id"], value["spec_version"])
    if (any(type(item) is not int for item in identity)
            or identity != (frame.frame_id, frame.episode_id, frame.spec_version) or value["phrase"] != phrase):
        raise ValueError("SAM3 service returned a stale segmentation")
    if not isinstance(phrase, str) or not phrase.strip():
        raise ValueError("segmentation phrase must be nonempty")
    masks, scores, boxes = (decode_array(value[key]) for key in ("masks", "scores", "boxes"))
    if (masks.dtype != np.dtype(bool) or scores.dtype != np.dtype(np.float32) or boxes.dtype != np.dtype(np.float32)
            or masks.ndim not in (3, 4) or (masks.ndim == 4 and masks.shape[1] != 1)
            or masks.shape[-2:] != frame.rgb.shape[:2] or scores.ndim != 1 or boxes.shape != (len(scores), 4)
            or len(masks) != len(scores) or not np.isfinite(scores).all() or not np.isfinite(boxes).all()):
        raise ValueError("invalid SAM3 service segmentation arrays")
    return Segmentation(*identity, phrase, masks, scores, boxes)
