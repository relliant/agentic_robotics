"""Nonblocking camera client for the SONIC image packet plus RGB-D extension.

The source host monotonic timestamp is sampled after frame dequeue, not a
hardware exposure timestamp. Clock mapping and state association are explicit.
"""
from __future__ import annotations

import math
import threading
import time
from collections import deque
from dataclasses import dataclass

import numpy as np

from atlas_harness.core.execution import CapturePacket
from atlas_harness.core.grounding import RgbdFrame


@dataclass(frozen=True)
class CameraSample:
    rgb: np.ndarray
    depth: np.ndarray
    intrinsic: np.ndarray
    metadata: dict
    receipt_sequence: int = 0
    received_monotonic_s: float | None = None


def decode_camera_packet(payload, *, rgb_key="ego_view", depth_key="ego_depth", intrinsics=None):
    """Decode aligned depth from top-level rgbd, leaving legacy images untouched."""
    import cv2
    import msgpack
    packet = msgpack.unpackb(payload, raw=False, strict_map_key=True)
    encoded = packet["images"][rgb_key]
    extension = packet["rgbd"][depth_key]
    if extension.get("encoding") != "png_u16" or extension.get("aligned_to") != rgb_key:
        raise ValueError("depth encoding or alignment is unsupported")
    color = cv2.imdecode(np.frombuffer(encoded, np.uint8), cv2.IMREAD_COLOR)
    depth_raw = cv2.imdecode(np.frombuffer(extension["data"], np.uint8), cv2.IMREAD_UNCHANGED)
    if color is None or depth_raw is None or depth_raw.dtype != np.uint16 or depth_raw.ndim != 2:
        raise ValueError("invalid camera images")
    scale = float(extension["depth_scale_m"])
    if not math.isfinite(scale) or scale <= 0:
        raise ValueError("invalid depth scale")
    matrix = np.asarray(extension.get("intrinsic") if extension.get("intrinsic") is not None else intrinsics, dtype=float)
    if (matrix.shape != (3, 3) or not np.isfinite(matrix).all()
            or matrix[0, 0] <= 0 or matrix[1, 1] <= 0
            or not np.allclose(matrix[2], [0, 0, 1])
            or matrix[0, 1] != 0 or matrix[1, 0] != 0):
        raise ValueError("missing or invalid camera intrinsics")
    if color.shape[:2] != depth_raw.shape:
        raise ValueError("RGB and aligned depth dimensions differ")
    metadata = dict(packet["frame_metadata"][rgb_key])
    if not isinstance(metadata.get("stream_id"), str) or not metadata["stream_id"]:
        raise ValueError("missing stream identity")
    if not isinstance(metadata.get("host_boot_id"), str) or not metadata["host_boot_id"]:
        raise ValueError("missing boot identity")
    if type(metadata.get("host_monotonic_ns")) is not int or metadata["host_monotonic_ns"] <= 0:
        raise ValueError("missing source monotonic timestamp")
    if type(metadata.get("frame_number")) is not int or metadata["frame_number"] < 0:
        raise ValueError("missing frame number")
    with np.errstate(over="ignore", invalid="ignore"):
        depth = (depth_raw.astype(np.float64) * scale).astype(np.float32)
    if not np.isfinite(depth).all():
        raise ValueError("invalid scaled depth")
    return CameraSample(color[..., ::-1].copy(), depth, matrix.copy(), metadata)


class ZmqCameraClient:
    def __init__(self, endpoint, *, clock_mapper, state_at, optical_pose, rgb_key="ego_view",
                 depth_key="ego_depth", intrinsics=None):
        self.endpoint, self.clock_mapper, self.state_at, self.optical_pose = endpoint, clock_mapper, state_at, optical_pose
        self.rgb_key, self.depth_key, self.intrinsics = rgb_key, depth_key, intrinsics
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._pending = deque(maxlen=32)
        self._stream = None
        self._next_frame_id = 0
        self.last_error = None
        self.fatal_error = None
        self._receipt_sequence = 0
        self._received_count = 0
        self._paired_count = 0
        self._latest_received = None
        self._latest_paired = None

    def start(self):
        if self._thread is not None:
            raise RuntimeError("camera already started")
        self._stop.clear()
        with self._lock:
            self._pending.clear()
            self._stream = None
            self.last_error = self.fatal_error = None
        self._thread = threading.Thread(target=self._run, name="g1-camera", daemon=True)
        self._thread.start()
        return self

    def _run(self):
        context = socket = None
        try:
            import zmq
            context = zmq.Context()
            socket = context.socket(zmq.SUB)
            socket.setsockopt(zmq.LINGER, 0)
            socket.setsockopt(zmq.SUBSCRIBE, b"")
            socket.setsockopt(zmq.CONFLATE, 1)
            socket.connect(self.endpoint)
            while not self._stop.is_set():
                if not socket.poll(50):
                    continue
                try:
                    # Serialize dequeue and watermark creation so an already-dequeued
                    # packet cannot appear fresh while its decode is in progress.
                    with self._lock:
                        payload = socket.recv(flags=zmq.DONTWAIT)
                        self._receipt_sequence += 1
                        receipt_sequence = self._receipt_sequence
                        received_at = time.monotonic()
                    decoded = decode_camera_packet(payload, rgb_key=self.rgb_key,
                                                   depth_key=self.depth_key, intrinsics=self.intrinsics)
                    sample = CameraSample(decoded.rgb, decoded.depth, decoded.intrinsic,
                                          decoded.metadata, receipt_sequence, received_at)
                    with self._lock:
                        stream = (sample.metadata["host_boot_id"], sample.metadata["stream_id"])
                        if stream != self._stream:
                            self._pending.clear()
                            self._stream = stream
                            self._last_source_frame = -1
                        number = sample.metadata["frame_number"]
                        if number <= self._last_source_frame:
                            continue
                        self._last_source_frame = number
                        self._pending.append(sample)
                        self._latest_received = sample
                        self._received_count += 1
                        self.last_error = None
                except ImportError:
                    raise
                except Exception as exc:
                    with self._lock:
                        self.last_error = str(exc)
        except Exception as exc:
            with self._lock:
                self._pending.clear()
                self.last_error = self.fatal_error = f"{type(exc).__name__}: {exc}"
        finally:
            if socket is not None:
                socket.close(linger=0)
            if context is not None:
                context.term()

    @staticmethod
    def _sample_info(sample):
        return None if sample is None else {
            "receipt_sequence": sample.receipt_sequence,
            "received_monotonic_s": sample.received_monotonic_s,
            "source": dict(sample.metadata),
        }

    def receipt_watermark(self):
        with self._lock:
            return self._receipt_sequence, time.monotonic()

    def telemetry_snapshot(self):
        with self._lock:
            return {"received_count": self._received_count, "paired_count": self._paired_count,
                    "received": self._sample_info(self._latest_received),
                    "paired": self._latest_paired.copy() if self._latest_paired else None,
                    "pending_count": len(self._pending), "error": self.last_error,
                    "fatal_error": self.fatal_error}

    def preview_snapshot(self):
        with self._lock:
            sample = self._latest_received
            if sample is None:
                return None
            info = self._sample_info(sample)
        return sample.rgb.copy(), info

    def latest_capture(self, *, episode_id, spec_version, after_receipt_watermark=None):
        # The callbacks must be nonblocking. A newer image can precede the
        # newest available state, so retain earlier images until one matches.
        with self._lock:
            if self.fatal_error is not None:
                raise RuntimeError(f"G1 camera receiver stopped: {self.fatal_error}")
            samples = tuple(reversed(self._pending))
        for sample in samples:
            timestamp = self.clock_mapper(sample.metadata)
            if timestamp is None or not math.isfinite(timestamp):
                continue
            if after_receipt_watermark is not None:
                sequence, barrier_time = after_receipt_watermark
                if sample.receipt_sequence <= sequence or timestamp <= barrier_time:
                    continue
            state = self.state_at(timestamp)
            if state is None:
                continue
            position, quaternion = self.optical_pose(state)
            with self._lock:
                # Another consumer, restart or the bounded queue may have retired it.
                if not any(item is sample for item in self._pending):
                    continue
                frame = RgbdFrame(frame_id=self._next_frame_id, episode_id=episode_id,
                                  spec_version=spec_version, timestamp=float(timestamp), rgb=sample.rgb.copy(),
                                  depth=sample.depth.copy(), intrinsic=sample.intrinsic.copy(),
                                  camera_position=np.asarray(position, dtype=float),
                                  camera_quaternion_wxyz=np.asarray(quaternion, dtype=float))
                self._next_frame_id += 1
                self._paired_count += 1
                self._latest_paired = {**self._sample_info(sample), "frame_id": frame.frame_id,
                                       "timestamp_monotonic_s": float(timestamp)}
                while self._pending:
                    old = self._pending.popleft()
                    if old is sample:
                        break
            return CapturePacket(frame=frame, state=state)
        return None

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join()
            self._thread = None
        with self._lock:
            self._pending.clear()
            self._stream = None
