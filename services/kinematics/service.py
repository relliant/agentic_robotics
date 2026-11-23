"""Project wrapper entrypoint; cuRobo source remains untouched in third_party."""
from __future__ import annotations

from pathlib import Path


def create_client(config_path: str | Path | None = None, device: str = "cuda"):
    """Create the real adapter inside the dedicated cuRobo interpreter."""
    from atlas_harness.adapters.kinematics_client import CuRoboKinematicsClient
    if config_path is None:
        config_path = Path(__file__).resolve().parents[2] / "configs/robots/curobo_g1.yaml"
    return CuRoboKinematicsClient(config_path, device=device)


def handle_request(client, request):
    import numpy as np
    from atlas_harness.adapters.kinematics_client import BODY29_JOINT_NAMES, NAMED14_LINKS
    from atlas_harness.adapters.kinematics_client.process import MAX_FK_FRAMES
    if (not isinstance(request, dict) or set(request) != {"id", "method", "arguments"}
            or type(request["id"]) is not int or request["id"] < 1):
        raise ValueError("invalid kinematics envelope")
    args = request["arguments"]
    if not isinstance(args, dict) or args.get("joint_names") != list(BODY29_JOINT_NAMES):
        raise ValueError("explicit body29 joint order is required")
    if request["method"] == "fk":
        if set(args) != {"root_position", "root_quaternion_wxyz", "joint_position", "joint_names", "link_names"}:
            raise ValueError("invalid FK arguments")
        root, quat, q = (np.asarray(args[name], dtype=float) for name in
                         ("root_position", "root_quaternion_wxyz", "joint_position"))
        names = args["link_names"]
        if (q.ndim != 2 or not 1 <= len(q) <= MAX_FK_FRAMES or q.shape[1:] != (29,)
                or root.shape != (len(q), 3) or quat.shape != (len(q), 4)
                or any(not np.isfinite(v).all() for v in (root, quat, q))
                or np.any(np.linalg.norm(quat, axis=-1) < 1e-8)
                or not isinstance(names, list) or not names or len(set(names)) != len(names)
                or set(names) - set(NAMED14_LINKS)):
            raise ValueError("invalid bounded FK arrays or links")
        result = client.forward_kinematics(root, quat, q, names)
        return {"body_names": list(result.body_names), "body_pos": result.body_pos.tolist(),
                "body_quat": result.body_quat.tolist()}
    if request["method"] == "ik":
        if set(args) != {"joint_seed", "joint_names", "target_link", "target_position_pelvis",
                         "target_quaternion_wxyz_pelvis", "num_seeds"}:
            raise ValueError("invalid IK arguments")
        q, pos, quat = (np.asarray(args[name], dtype=float) for name in
                       ("joint_seed", "target_position_pelvis", "target_quaternion_wxyz_pelvis"))
        if (q.shape != (29,) or pos.shape != (3,) or quat.shape != (4,)
                or any(not np.isfinite(v).all() for v in (q, pos, quat)) or np.linalg.norm(quat) < 1e-8
                or args["target_link"] not in NAMED14_LINKS
                or type(args["num_seeds"]) is not int or not 1 <= args["num_seeds"] <= 128):
            raise ValueError("invalid bounded fixed-pelvis IK arguments")
        result = client.solve_ik(q, args["target_link"], pos, quat, args["num_seeds"])
        return {"joint_names": list(BODY29_JOINT_NAMES), "joint_position": result.joint_position.tolist(),
                "success": result.success, "position_error": result.position_error,
                "rotation_error": result.rotation_error}
    raise ValueError("only FK and fixed-pelvis IK are supported")


def serve(client, incoming, outgoing):
    import json
    from atlas_harness.adapters.kinematics_client.process import MAX_MESSAGE_BYTES
    while True:
        line = incoming.readline(MAX_MESSAGE_BYTES + 1)
        if not line:
            return
        if len(line) > MAX_MESSAGE_BYTES or not line.endswith(b"\n"):
            raise ValueError("kinematics request exceeds framing bound")
        sequence = None
        try:
            request = json.loads(line)
            if isinstance(request, dict):
                sequence = request.get("id")
            response = {"id": sequence, "result": handle_request(client, request), "error": None}
            encoded = json.dumps(response, allow_nan=False, separators=(",", ":")).encode() + b"\n"
            if len(encoded) > MAX_MESSAGE_BYTES:
                raise ValueError("kinematics result exceeds framing bound")
        except Exception as exc:
            encoded = (json.dumps({"id": sequence, "result": None,
                                   "error": f"{type(exc).__name__}: {exc}"[:1000]}) + "\n").encode()
        outgoing.write(encoded)
        outgoing.flush()


def main():
    import argparse
    import os
    import sys
    parser = argparse.ArgumentParser(description="Local bounded JSON FK/IK worker (no hardware)")
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--device", default="cuda")
    args = parser.parse_args()
    # Preserve the protocol pipe before moving Python/native upstream logs to stderr.
    with os.fdopen(os.dup(sys.stdout.fileno()), "wb") as outgoing:
        os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
        client = create_client(args.config, args.device)
        serve(client, sys.stdin.buffer, outgoing)


if __name__ == "__main__":
    main()
