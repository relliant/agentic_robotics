"""Bounded local stdio bridge to the project-owned cuRobo environment.

Calls are synchronous analysis/offline work, never part of the 50 Hz tick. The
child keeps CUDA state between requests; no pickle, socket, or runtime files.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import selectors
import subprocess
import threading
import time

import numpy as np

from .client import BODY29_JOINT_NAMES, NAMED14_LINKS, ForwardKinematics, InverseKinematicsResult

MAX_MESSAGE_BYTES = 8_000_000
MAX_FK_FRAMES = 512


def forward_kinematics(root_position, root_quaternion_wxyz, joint_position, link_names):
    """Offline importer callback; one child reused across this batch's chunks."""
    with KinematicsProcessClient(project_root=Path(__file__).resolve().parents[4]) as client:
        return client.forward_kinematics(root_position, root_quaternion_wxyz, joint_position, link_names)


# The importer maps its named columns into this order, not by array length.
forward_kinematics.joint_names = BODY29_JOINT_NAMES


class KinematicsProcessClient:
    def __init__(self, *, project_root: str | Path, config_path: str | Path | None = None,
                 device: str = "cuda", timeout_s: float = 120.):
        self.root = Path(project_root).resolve()
        self.python = self.root / "services/kinematics/.venv/bin/python"
        self.config = (self.root / "configs/robots/curobo_g1.yaml" if config_path is None
                       else self.root / config_path).resolve()
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("kinematics timeout must be finite and positive")
        self.device, self.timeout = device, timeout_s
        self._process = None
        self._sequence = 0
        self._closed = False
        self._lock = threading.RLock()

    def _start(self):
        if self._closed:
            raise RuntimeError("kinematics client is closed")
        if self._process is not None:
            return self._process
        if not self.python.is_file():
            raise FileNotFoundError("synchronize the project services/kinematics uv environment first")
        if not self.config.is_file():
            raise FileNotFoundError(self.config)
        env = {key: value for key, value in os.environ.items() if key not in {"PYTHONPATH", "PYTHONHOME"}}
        env["PYTHONNOUSERSITE"] = "1"
        self._process = subprocess.Popen(
            [str(self.python), "-u", "-m", "services.kinematics.service", "--config", str(self.config),
             "--device", self.device], cwd=self.root, env=env,
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0,
        )
        return self._process

    def _call(self, method: str, arguments: dict) -> dict:
        with self._lock:
            self._sequence += 1
            request = {"id": self._sequence, "method": method, "arguments": arguments}
            data = (json.dumps(request, allow_nan=False, separators=(",", ":")) + "\n").encode()
            if len(data) > MAX_MESSAGE_BYTES:
                raise ValueError("kinematics request exceeds byte bound")
            process = self._start()
            try:
                deadline = time.monotonic() + self.timeout
                response = bytearray()
                sent = 0
                os.set_blocking(process.stdin.fileno(), False)
                os.set_blocking(process.stdout.fileno(), False)
                with selectors.DefaultSelector() as selector:
                    selector.register(process.stdin, selectors.EVENT_WRITE)
                    selector.register(process.stdout, selectors.EVENT_READ)
                    while b"\n" not in response:
                        remaining = deadline - time.monotonic()
                        if remaining <= 0:
                            raise TimeoutError("kinematics worker deadline exceeded")
                        events = selector.select(remaining)
                        for key, _ in events:
                            if key.fileobj is process.stdin:
                                try:
                                    sent += os.write(process.stdin.fileno(), data[sent:sent + 65536])
                                except BlockingIOError:
                                    continue
                                if sent == len(data):
                                    selector.unregister(process.stdin)
                            else:
                                try:
                                    chunk = os.read(process.stdout.fileno(), 65536)
                                except BlockingIOError:
                                    continue
                                if not chunk:
                                    raise RuntimeError("kinematics worker closed its response pipe")
                                response.extend(chunk)
                                if len(response) > MAX_MESSAGE_BYTES:
                                    raise ValueError("kinematics response exceeds byte bound")
                value = json.loads(response)
                if (not isinstance(value, dict) or set(value) != {"id", "result", "error"}
                        or type(value["id"]) is not int or value["id"] != self._sequence):
                    raise ValueError("mismatched kinematics response")
                if value["error"] is not None:
                    raise RuntimeError(f"kinematics worker: {str(value['error'])[:1000]}")
                if not isinstance(value["result"], dict):
                    raise ValueError("kinematics result must be an object")
                return value["result"]
            except Exception:
                # No stale response can be consumed as the next request.
                self.close()
                raise

    def forward_kinematics(self, root_position, root_quaternion_wxyz, joint_position,
                           link_names=NAMED14_LINKS) -> ForwardKinematics:
        root, quat, joints = (np.atleast_2d(np.asarray(v, dtype=float)) for v in
                              (root_position, root_quaternion_wxyz, joint_position))
        names = tuple(link_names)
        count = len(joints)
        if (count < 1 or joints.shape != (count, 29) or root.shape != (count, 3) or quat.shape != (count, 4)
                or any(not np.isfinite(v).all() for v in (root, quat, joints))
                or np.any(np.linalg.norm(quat, axis=-1) < 1e-8)
                or not names or len(set(names)) != len(names) or set(names) - set(NAMED14_LINKS)):
            raise ValueError("FK requires aligned finite named body29 poses and configured links")
        positions, rotations = [], []
        for start in range(0, count, MAX_FK_FRAMES):
            end = min(count, start + MAX_FK_FRAMES)
            result = self._call("fk", {"root_position": root[start:end].tolist(),
                "root_quaternion_wxyz": quat[start:end].tolist(), "joint_position": joints[start:end].tolist(),
                "joint_names": list(BODY29_JOINT_NAMES), "link_names": list(names)})
            p, q = np.asarray(result.get("body_pos"), dtype=float), np.asarray(result.get("body_quat"), dtype=float)
            if (tuple(result.get("body_names", ())) != names or p.shape != (end-start, len(names), 3)
                    or q.shape != (end-start, len(names), 4) or not np.isfinite(p).all() or not np.isfinite(q).all()
                    or not np.allclose(np.linalg.norm(q, axis=-1), 1., atol=1e-4)):
                self.close()
                raise ValueError("invalid named FK result")
            positions.append(p); rotations.append(q)
        return ForwardKinematics(names, np.concatenate(positions), np.concatenate(rotations))

    def solve_ik(self, joint_seed, target_link: str, target_position_pelvis,
                 target_quaternion_wxyz_pelvis, num_seeds: int = 32) -> InverseKinematicsResult:
        seed, pos, quat = (np.asarray(v, dtype=float) for v in
                           (joint_seed, target_position_pelvis, target_quaternion_wxyz_pelvis))
        if (seed.shape != (29,) or pos.shape != (3,) or quat.shape != (4,)
                or any(not np.isfinite(v).all() for v in (seed, pos, quat))
                or np.linalg.norm(quat) < 1e-8 or target_link not in NAMED14_LINKS
                or type(num_seeds) is not int or not 1 <= num_seeds <= 128):
            raise ValueError("invalid fixed-pelvis IK request")
        result = self._call("ik", {"joint_seed": seed.tolist(), "joint_names": list(BODY29_JOINT_NAMES),
            "target_link": target_link, "target_position_pelvis": pos.tolist(),
            "target_quaternion_wxyz_pelvis": quat.tolist(), "num_seeds": num_seeds})
        joints = np.asarray(result.get("joint_position"), dtype=float)
        errors = np.asarray([result.get("position_error"), result.get("rotation_error")], dtype=float)
        if (tuple(result.get("joint_names", ())) != BODY29_JOINT_NAMES or joints.shape != (29,)
                or not np.isfinite(joints).all() or not np.isfinite(errors).all() or np.any(errors < 0)
                or type(result.get("success")) is not bool):
            self.close()
            raise ValueError("invalid named IK result")
        return InverseKinematicsResult(joints, result["success"], *errors.tolist())

    def close(self):
        with self._lock:
            self._closed = True
            process, self._process = self._process, None
            if process is None:
                return
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=2.)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=2.)
            process.stdin.close()
            process.stdout.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
