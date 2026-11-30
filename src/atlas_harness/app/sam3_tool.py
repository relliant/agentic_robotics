"""Provider-neutral, read-only SAM3 summaries for cached RGB-D frames."""
from __future__ import annotations

from pathlib import Path
from typing import Any, Callable, Mapping, Sequence

import numpy as np
import yaml

from atlas_harness.core.grounding import RgbdFrame, Segmentation, backproject


def _metadata(frame: RgbdFrame, phrase: str) -> dict[str, Any]:
    return {
        "frame_id": frame.frame_id,
        "episode_id": frame.episode_id,
        "spec_version": frame.spec_version,
        "timestamp": float(frame.timestamp),
        "phrase": phrase,
        "image_size_px": [int(frame.rgb.shape[1]), int(frame.rgb.shape[0])],
    }


def summarize_segmentation(frame: RgbdFrame, result: Segmentation, *, max_depth_m: float = 6.0) -> dict[str, Any]:
    """Summarize every detected surface using all valid depth pixels; no entity selection."""
    if (frame.frame_id, frame.episode_id, frame.spec_version) != (
            result.frame_id, result.episode_id, result.spec_version):
        raise ValueError("stale segmentation cannot be summarized with another RGB-D frame")
    if not np.isfinite(max_depth_m) or max_depth_m <= 0:
        raise ValueError("maximum depth must be finite and positive")

    masks = np.asarray(result.masks)
    if masks.ndim == 4 and masks.shape[1] == 1:
        masks = masks[:, 0]
    scores = np.asarray(result.scores, dtype=float).reshape(-1)
    boxes = np.asarray(result.boxes, dtype=float)
    if (masks.ndim != 3 or masks.shape[1:] != frame.depth.shape or boxes.shape != (len(masks), 4)
            or len(scores) != len(masks) or not np.isfinite(scores).all() or not np.isfinite(boxes).all()):
        raise ValueError("invalid SAM3 segmentation arrays")

    response = _metadata(frame, result.phrase)
    response["detections_total"] = int(len(masks))
    response["detections_returned"] = int(len(masks))
    response["truncated"] = False
    response["box_format"] = "xyxy_pixels"
    response["geometry_frame"] = "world_z_up_m"
    response["instances"] = []
    if not len(masks):
        response["status"] = "no_detection"
        return response

    # Stable score ordering does not associate or choose an entity.
    for source_index in np.argsort(-scores, kind="stable"):
        mask = masks[source_index].astype(bool)
        mask_pixels = int(mask.sum())
        valid = mask & np.isfinite(frame.depth) & (frame.depth > 0) & (frame.depth <= max_depth_m)
        valid_pixels = int(valid.sum())
        instance = {
            "source_index": int(source_index),
            "score": float(scores[source_index]),
            "box_xyxy_px": [float(v) for v in boxes[source_index]],
            "mask_area_px": mask_pixels,
            "valid_depth_pixels": valid_pixels,
            "valid_depth_fraction": float(valid_pixels / mask_pixels) if mask_pixels else 0.0,
        }
        if not valid_pixels:
            instance["geometry"] = {"status": "invalid_depth"}
        else:
            points = backproject(frame, valid, stride=1, max_depth=max_depth_m)
            low, high = np.quantile(points, (.02, .98), axis=0)
            instance["geometry"] = {
                "status": "observed_surface",
                "sample_count": int(len(points)),
                "centroid_world_m": [float(v) for v in np.median(points, axis=0)],
                "bounds_02_98_world_m": [[float(v) for v in low], [float(v) for v in high]],
                "depth_median_m": float(np.median(frame.depth[valid])),
                "depth_range_m": [float(np.min(frame.depth[valid])), float(np.max(frame.depth[valid]))],
            }
        response["instances"].append(instance)
    response["status"] = "detected"
    return response


class Sam3RgbdTool:
    """Callable cached-frame tool with model creation deferred until first use."""

    def __init__(self, checkpoint: str | Path, *, device: str = "cuda", confidence: float = .5,
                 max_depth_m: float = 6.0, segmenter_factory: Callable[..., Any] | None = None,
                 remote_checkpoint: bool = False):
        self.checkpoint = Path(checkpoint) if remote_checkpoint else Path(checkpoint).resolve()
        if not remote_checkpoint and not self.checkpoint.is_file():
            raise FileNotFoundError(f"local SAM3 checkpoint not found: {self.checkpoint}")
        if not isinstance(device, str) or not device.strip():
            raise ValueError("SAM3 device must be nonempty")
        if not np.isfinite(confidence) or not 0 <= confidence <= 1:
            raise ValueError("SAM3 confidence must be within [0, 1]")
        if not np.isfinite(max_depth_m) or max_depth_m <= 0:
            raise ValueError("maximum depth must be finite and positive")
        self.device, self.confidence = device, confidence
        self.max_depth = max_depth_m
        self._factory = segmenter_factory
        self._segmenter = None

    def _get_segmenter(self):
        if self._segmenter is None:
            if self._factory is None:
                from atlas_harness.adapters.sam3_client import Sam3Segmenter
                self._factory = Sam3Segmenter
            self._segmenter = self._factory(self.checkpoint, device=self.device,
                                            confidence=self.confidence)
        return self._segmenter

    def __call__(self, frame: RgbdFrame, phrase: str) -> dict[str, Any]:
        if not isinstance(frame, RgbdFrame):
            raise TypeError("SAM3 tool requires a cached RgbdFrame")
        if not isinstance(phrase, str) or not phrase.strip():
            raise ValueError("segmentation phrase must be nonempty")
        result = self._get_segmenter().segment(frame, phrase)
        return summarize_segmentation(frame, result, max_depth_m=self.max_depth)

    def close(self) -> None:
        if self._segmenter is not None:
            close = getattr(self._segmenter, "close", None)
            if close is not None:
                close()
        self._segmenter = None


def create_sam3_tool(*, project_root: str | Path,
                     config_path: str | Path = "configs/services/sam3.yaml",
                     segmenter_factory: Callable[..., Any] | None = None,
                     command_argv: Sequence[str] | None = None) -> Sam3RgbdTool:
    """Create a tool; trusted ``command_argv`` is a complete RGB-only stdio connector.

    Pass it directly or via a spawn-picklable partial, never through task config.
    The connector is responsible for starting or connecting to the service.
    """
    if command_argv is not None:
        if (isinstance(command_argv, (str, bytes)) or not isinstance(command_argv, (list, tuple))
                or not command_argv or any(not isinstance(arg, str) or not arg or "\0" in arg
                                           for arg in command_argv)):
            raise ValueError("SAM3 command_argv must be a nonempty list or tuple of nonempty strings")
        command_argv = tuple(command_argv)
    root = Path(project_root).resolve()
    config_file = Path(config_path)
    if not config_file.is_absolute():
        config_file = root / config_file
    with config_file.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, Mapping):
        raise ValueError("SAM3 configuration must be a mapping")
    ssh_host = config.get("ssh_host")
    if command_argv is not None and (ssh_host is not None or segmenter_factory is not None):
        raise ValueError("SAM3 command_argv cannot be combined with SSH or a segmenter factory")
    if ssh_host is not None:
        if (not isinstance(ssh_host, str) or not ssh_host.strip() or config.get("process") is not True
                or not isinstance(config.get("remote_project_root"), str)
                or not Path(config["remote_project_root"]).is_absolute()):
            raise ValueError("SSH SAM3 requires process=true, ssh_host and an absolute remote_project_root")
        root = Path(config["remote_project_root"])
    checkpoint = Path(config["checkpoint"])
    # The connector chooses its own checkpoint; this path is not sent to it.
    if not checkpoint.is_absolute():
        checkpoint = root / checkpoint
    factory = segmenter_factory
    process = config.get("process", False)
    if not isinstance(process, bool):
        raise ValueError("SAM3 process configuration must be boolean")
    if (process or command_argv is not None) and factory is None:
        from functools import partial
        from atlas_harness.adapters.sam3_client import Sam3ProcessSegmenter
        if command_argv is not None:
            factory = partial(Sam3ProcessSegmenter, project_root=root, command_argv=command_argv)
        else:
            interpreter = config.get("python")
            if not isinstance(interpreter, str) or not interpreter:
                raise ValueError("process SAM3 configuration requires python")
            python = Path(interpreter)
            if not python.is_absolute():
                python = root / python
            factory = partial(Sam3ProcessSegmenter, python=python, project_root=root, ssh_host=ssh_host)
    return Sam3RgbdTool(
        checkpoint, device=str(config.get("device", "cuda")),
        confidence=float(config.get("confidence", .5)),
        max_depth_m=float(config.get("max_depth_m", 6.0)),
        segmenter_factory=factory, remote_checkpoint=ssh_host is not None or command_argv is not None,
    )
