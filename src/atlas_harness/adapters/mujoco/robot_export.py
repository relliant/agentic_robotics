"""Build a new robot-only MJCF *draft* from a completed static USD audit.

This pure-offline module imports neither MuJoCo, USD, pxr, nor Isaac.  It validates
all audited source/layer/topology hashes before writing a fresh diagnostic directory;
the result is deliberately not a formal asset or a physics-equivalence claim.
"""
from __future__ import annotations

import hashlib
import json
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Iterable

_ROOT = Path(__file__).resolve().parents[4]
_BODY = _ROOT / "configs/robots/g1_body.yaml"
_HAND = _ROOT / "configs/robots/dex3.yaml"
_TASK = _ROOT / "configs/tasks/box_transport_mujoco.yaml"


def _hash(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _numbers(values: Iterable[float]) -> str:
    return " ".join(format(float(value), ".17g") for value in values)


def _name(path: str) -> str:
    return path.rsplit("/", 1)[-1]


def _yaml(path: Path) -> dict[str, Any]:
    import yaml  # project dependency; no simulator/native package
    value = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        raise ValueError(f"expected mapping: {path}")
    return value


def _qmul(a: list[float], b: list[float]) -> list[float]:
    w, x, y, z = a
    q, r, s, t = b
    return [w*q-x*r-y*s-z*t, w*r+x*q+y*t-z*s, w*s-x*t+y*q+z*r, w*t+x*s-y*r+z*q]


def _qconj(q: list[float]) -> list[float]:
    return [q[0], -q[1], -q[2], -q[3]]


def _qnorm(q: list[float]) -> list[float]:
    norm = math.sqrt(sum(x*x for x in q))
    if not math.isfinite(norm) or norm == 0:
        raise ValueError("invalid audited quaternion")
    return [x / norm for x in q]


def _rotate(q: list[float], v: list[float]) -> list[float]:
    return _qmul(_qmul(_qnorm(q), [0.0, *v]), _qconj(_qnorm(q)))[1:]


def _inverse_rigid(m: list[list[float]]) -> list[list[float]]:
    # USD/Gf matrices transform row vectors: p' = p R + t.
    rotation = [[m[row][column] for column in range(3)] for row in range(3)]
    transposed = [[rotation[column][row] for column in range(3)] for row in range(3)]
    translation = m[3][:3]
    return [[*transposed[row], 0.0] for row in range(3)] + [
        [-sum(translation[i] * transposed[i][col] for i in range(3)) for col in range(3)] + [1.0]]


def _matmul(left: list[list[float]], right: list[list[float]]) -> list[list[float]]:
    return [[sum(left[row][i] * right[i][col] for i in range(4)) for col in range(4)] for row in range(4)]


def _point(point: list[float], matrix: list[list[float]]) -> list[float]:
    return [sum(point[i] * matrix[i][col] for i in range(3)) + matrix[3][col] for col in range(3)]


def _quat_matrix(m: list[list[float]]) -> list[float]:
    # Input is a USD row-vector rotation, so transpose to standard column-vector form.
    r = [[m[col][row] for col in range(3)] for row in range(3)]
    trace = r[0][0] + r[1][1] + r[2][2]
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2
        q = [0.25*s, (r[2][1]-r[1][2])/s, (r[0][2]-r[2][0])/s, (r[1][0]-r[0][1])/s]
    else:
        i = max(range(3), key=lambda x: r[x][x])
        if i == 0:
            s = math.sqrt(1+r[0][0]-r[1][1]-r[2][2])*2
            q = [(r[2][1]-r[1][2])/s, .25*s, (r[0][1]+r[1][0])/s, (r[0][2]+r[2][0])/s]
        elif i == 1:
            s = math.sqrt(1+r[1][1]-r[0][0]-r[2][2])*2
            q = [(r[0][2]-r[2][0])/s, (r[0][1]+r[1][0])/s, .25*s, (r[1][2]+r[2][1])/s]
        else:
            s = math.sqrt(1+r[2][2]-r[0][0]-r[1][1])*2
            q = [(r[1][0]-r[0][1])/s, (r[0][2]+r[2][0])/s, (r[1][2]+r[2][1])/s, .25*s]
    return _qnorm(q)


def _validate(report_path: Path, report: dict[str, Any]) -> None:
    if report.get("schema_version") != 1 or report.get("status") != "complete":
        raise ValueError("requires a completed schema-1 static audit")
    provenance = report.get("provenance", {})
    if provenance.get("physics_stepped") is not False or provenance.get("formal_assets_written") is not False:
        raise ValueError("requires a non-stepping, non-formal audit")
    robot = report.get("robot", {})
    graph, rigid = robot.get("joint_graph"), robot.get("rigid_bodies")
    if not isinstance(graph, list) or not isinstance(rigid, list) or len(graph) != 45 or len(rigid) != 46:
        raise ValueError("expected exact audited 46-body/45-edge graph")
    sources = [x for x in report.get("source_assets", []) if x.get("role") == "formal_robot"]
    if len(sources) != 1:
        raise ValueError("no unique audited formal robot source")
    source = _ROOT / sources[0]["path"]
    if not source.is_file() or _hash(source) != sources[0].get("sha256"):
        raise ValueError("formal robot source differs from audit")
    layers = report.get("dependencies", {}).get("formal_robot", {}).get("layer_hashes", [])
    if not layers:
        raise ValueError("formal robot layer hashes absent")
    for layer in layers:
        path = _ROOT / layer["path"]
        if not path.is_file() or _hash(path) != layer.get("sha256"):
            raise ValueError(f"stale source layer: {layer.get('path')}")
    body_paths = {x["source_prim_path"] for x in rigid}
    if len({_name(x) for x in body_paths}) != len(body_paths):
        raise ValueError("robot body names must be globally unique")
    if len(body_paths) != 46 or sum(_name(x) == "pelvis" for x in body_paths) != 1:
        raise ValueError("missing/ambiguous pelvis body")
    if any(edge.get("parent_body") not in body_paths or edge.get("child_body") not in body_paths for edge in graph):
        raise ValueError("graph edge names a non-rigid body")
    if any(edge["parent_body"] == edge["child_body"] for edge in graph):
        raise ValueError("self edge in robot graph")
    child_edges = [edge["child_body"] for edge in graph]
    if len(child_edges) != len(set(child_edges)):
        raise ValueError("robot graph has non-unique child parentage")
    incoming = set(child_edges)
    roots = body_paths - incoming
    if len(roots) != 1 or _name(next(iter(roots))) != "pelvis":
        raise ValueError("graph root is not uniquely pelvis")
    adjacent: dict[str, list[str]] = {}
    for edge in graph:
        adjacent.setdefault(edge["parent_body"], []).append(edge["child_body"])
    reached, pending = set(), [next(iter(roots))]
    while pending:
        node = pending.pop()
        if node in reached:
            raise ValueError("cycle in robot graph")
        reached.add(node)
        pending.extend(adjacent.get(node, []))
    if reached != body_paths:
        raise ValueError("robot graph is disconnected")
    for shape in robot.get("shape_records", []):
        if shape.get("type") == "Mesh" and shape.get("visible"):
            topology = shape.get("mesh_topology", {})
            path = report_path.parent / topology.get("path", "")
            if topology.get("status") != "preserved_raw" or not path.is_file() or _hash(path) != topology.get("sha256"):
                raise ValueError(f"missing/stale visual topology: {shape.get('source_prim_path')}")


def _rigid_for(shape_path: str, rigids: dict[str, dict[str, Any]]) -> dict[str, Any]:
    candidates = [path for path in rigids if shape_path == path or shape_path.startswith(path + "/")]
    if not candidates:
        raise ValueError(f"no rigid ancestor: {shape_path}")
    return rigids[max(candidates, key=len)]


def _primitive_transform(matrix: list[list[float]], *, allow_scale: bool) -> tuple[list[float], list[float]]:
    """Return rigid rotation and row-axis scales; reject shear/reflection exactly."""
    rows = [[float(matrix[row][col]) for col in range(3)] for row in range(3)]
    scales = [math.sqrt(sum(value * value for value in row)) for row in rows]
    if any(not math.isfinite(value) or value <= 0.0 for value in scales):
        raise ValueError("non-finite/degenerate primitive transform")
    normal = [[rows[row][col] / scales[row] for col in range(3)] for row in range(3)]
    if any(abs(sum(normal[row][i] * normal[other][i] for i in range(3))) > 1.0e-6 for row in range(3) for other in range(row)):
        raise ValueError("sheared primitive transform cannot be represented faithfully")
    determinant = (normal[0][0] * (normal[1][1] * normal[2][2] - normal[1][2] * normal[2][1])
                   - normal[0][1] * (normal[1][0] * normal[2][2] - normal[1][2] * normal[2][0])
                   + normal[0][2] * (normal[1][0] * normal[2][1] - normal[1][1] * normal[2][0]))
    if determinant <= 0.0:
        raise ValueError("reflected primitive transform cannot be represented faithfully")
    if not allow_scale and any(abs(value - 1.0) > 1.0e-6 for value in scales):
        raise ValueError("scaled sphere/capsule transform cannot be represented faithfully")
    rigid = [[*normal[row], 0.0] for row in range(3)] + [[*matrix[3][:3], 1.0]]
    return _quat_matrix(rigid), scales


def _geom_name(kind: str, source_path: str) -> str:
    return kind + "__" + re.sub(r"[^A-Za-z0-9_]", "_", source_path.strip("/"))


def _validate_polygon(points: list[list[float]]) -> None:
    import numpy as np

    vertices = np.asarray(points, dtype=float)
    if (vertices.ndim != 2 or vertices.shape[1] != 3 or len(vertices) < 3
            or not np.all(np.isfinite(vertices)) or len(np.unique(vertices, axis=0)) != len(vertices)):
        raise ValueError("polygon requires distinct finite XYZ vertices")
    # Translation-invariant Newell area vector; separate length and area tolerances.
    local = vertices - vertices[0]
    span = float(np.max(np.ptp(local, axis=0)))
    length_tol = 1e-10 + 1e-9 * span
    area_tol = 1e-20 + 1e-12 * span * span
    normal = np.cross(local, np.roll(local, -1, axis=0)).sum(axis=0)
    magnitude = float(np.linalg.norm(normal))
    if not np.isfinite(magnitude) or magnitude <= area_tol:
        raise ValueError("degenerate polygon")
    if np.max(np.abs(local @ (normal / magnitude))) > length_tol:
        raise ValueError("non-planar polygon cannot be fan-triangulated")
    projected = np.delete(local, int(np.argmax(np.abs(normal))), axis=1)

    def orient(a, b, c):
        u, v = b - a, c - a
        return float(u[0] * v[1] - u[1] * v[0])

    def on_segment(a, b, p):
        return bool(np.all(p >= np.minimum(a, b) - length_tol)
                    and np.all(p <= np.maximum(a, b) + length_tol))

    for i in range(len(projected)):
        ni = (i + 1) % len(projected)
        for j in range(i + 1, len(projected)):
            nj = (j + 1) % len(projected)
            if len({i, ni, j, nj}) < 4:
                continue
            a, b, c, d = projected[[i, ni, j, nj]]
            ac, ad, ca, cb = orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b)
            crossing = ((ac > area_tol and ad < -area_tol or ac < -area_tol and ad > area_tol)
                        and (ca > area_tol and cb < -area_tol or ca < -area_tol and cb > area_tol))
            touching = any(abs(value) <= area_tol and on_segment(x, y, p)
                           for value, x, y, p in ((ac, a, b, c), (ad, a, b, d), (ca, c, d, a), (cb, c, d, b)))
            if crossing or touching:
                raise ValueError("self-intersecting polygon cannot be fan-triangulated")
    turns = [orient(projected[i - 1], projected[i], projected[(i + 1) % len(projected)])
             for i in range(len(projected))]
    if not (all(turn > area_tol for turn in turns) or all(turn < -area_tol for turn in turns)):
        raise ValueError("non-convex/degenerate polygon cannot be fan-triangulated")


def _write_obj(topology: Path, transform: list[list[float]], output: Path) -> None:
    raw = json.loads(topology.read_text(encoding="utf-8"))
    points, counts, indices = raw.get("points"), raw.get("face_vertex_counts"), raw.get("face_vertex_indices")
    if not isinstance(points, list) or not isinstance(counts, list) or not isinstance(indices, list) or sum(counts) != len(indices):
        raise ValueError(f"invalid topology: {topology}")
    if any(count < 3 for count in counts) or any(not isinstance(i, int) or i < 0 or i >= len(points) for i in indices):
        raise ValueError(f"invalid face topology: {topology}")
    lines = ["v " + _numbers(_point([float(x) for x in point], transform)) for point in points]
    cursor = 0
    for count in counts:
        face = indices[cursor:cursor+count]
        cursor += count
        _validate_polygon([[float(value) for value in points[index]] for index in face])
        lines.extend(f"f {face[0]+1} {face[i]+1} {face[i+1]+1}" for i in range(1, count-1))
    output.write_text("\n".join(lines) + "\n", encoding="utf-8")


def export_robot_draft(audit_report: str | Path, output_dir: str | Path) -> dict[str, Any]:
    """Write a fresh robot-only draft directory from an audited source report.

    This does not parse/forward the result.  Call :func:`validate_robot_draft` for
    structural-only checks; the caller owns any later native MuJoCo verification.
    """
    report_path, output = Path(audit_report).resolve(), Path(output_dir).resolve()
    if output.exists():
        raise FileExistsError(f"refusing to overwrite/append draft: {output}")
    report = json.loads(report_path.read_text(encoding="utf-8"))
    _validate(report_path, report)
    body, hand, task = (_yaml(path) for path in (_BODY, _HAND, _TASK))
    body_names = list(body["joint_names"])
    hand_names = [name for side in ("left", "right") for name in hand["hands"][side]["joint_names"]]
    graph = report["robot"]["joint_graph"]
    revolutes = {_name(x["source_prim_path"]) for x in graph if x["kind"] == "revolute"}
    if set(body_names + hand_names) != revolutes or len(revolutes) != 43:
        raise ValueError("audited hinges do not equal configured 29 body + 14 Dex3 joints")
    if sum(x["kind"] == "fixed" for x in graph) != 2:
        raise ValueError("expected two audited Dex3 mounts")
    output.mkdir(parents=True)
    meshes = output / "meshes"
    meshes.mkdir()
    rigids = {x["source_prim_path"]: x for x in report["robot"]["rigid_bodies"]}
    children: dict[str, list[dict[str, Any]]] = {}
    for edge in graph:
        children.setdefault(edge["parent_body"], []).append(edge)
    root_path = next(path for path in rigids if _name(path) == "pelvis")

    xml = ET.Element("mujoco", {"model": "scaletrack_g1_dex3_audited_draft"})
    ET.SubElement(xml, "compiler", {"angle": "radian", "coordinate": "local", "autolimits": "true", "inertiafromgeom": "false", "balanceinertia": "false", "fusestatic": "false", "alignfree": "false"})
    ET.SubElement(xml, "option", {"timestep": "0.001", "gravity": "0 0 -9.81"})
    asset, world = ET.SubElement(xml, "asset"), ET.SubElement(xml, "worldbody")
    initial_xyz = task["robot"]["initial_position_m"]
    initial_quat = _qnorm(task["robot"].get("initial_quaternion_wxyz", [1., 0., 0., 0.]))
    root = ET.SubElement(world, "body", {"name": "pelvis", "pos": _numbers(initial_xyz), "quat": _numbers(initial_quat)})
    ET.SubElement(root, "freejoint", {"name": "robot_free"})
    qpos: list[tuple[str, float]] = []
    mesh_count = 0

    def add_body(element: ET.Element, path: str) -> None:
        nonlocal mesh_count
        rigid = rigids[path]
        if not rigid.get("authored_finite_positive"):
            raise ValueError(f"invalid authored rigid inertia: {path}")
        ET.SubElement(element, "inertial", {"pos": _numbers(rigid["center_of_mass"]), "quat": _numbers(rigid["principal_axes_wxyz"]), "mass": format(rigid["mass_kg"], ".17g"), "diaginertia": _numbers(rigid["diagonal_inertia"])})
        for shape in report["robot"]["shape_records"]:
            if _rigid_for(shape["source_prim_path"], rigids)["source_prim_path"] != path:
                continue
            relative = _matmul(shape["world_matrix"], _inverse_rigid(rigid["world_matrix"]))
            prefix = "collision_" if shape["collision_enabled"] else "visual_"
            if shape["collision_enabled"]:
                if shape["type"] == "Sphere":
                    quat, _ = _primitive_transform(relative, allow_scale=False)
                    ET.SubElement(element, "geom", {"name": _geom_name(prefix.rstrip("_"), shape["source_prim_path"]), "type": "sphere", "size": format(shape["dimensions"]["radius"], ".17g"), "pos": _numbers(relative[3][:3]), "quat": _numbers(quat)})
                elif shape["type"] == "Capsule":
                    axis = {"X": [1., 0., 0.], "Y": [0., 1., 0.], "Z": [0., 0., 1.]}.get(shape["dimensions"].get("axis"))
                    if axis is None:
                        raise ValueError(f"unknown primitive axis: {shape['source_prim_path']}")
                    quat, _ = _primitive_transform(relative, allow_scale=False)
                    direction = _rotate(quat, axis)
                    half = float(shape["dimensions"]["height"]) / 2
                    center = relative[3][:3]
                    endpoints = [[center[i] - half*direction[i] for i in range(3)], [center[i] + half*direction[i] for i in range(3)]]
                    ET.SubElement(element, "geom", {"name": _geom_name(prefix.rstrip("_"), shape["source_prim_path"]), "type": "capsule", "size": format(shape["dimensions"]["radius"], ".17g"), "fromto": _numbers([*endpoints[0], *endpoints[1]])})
                else:
                    raise ValueError(f"enabled robot mesh/unsupported collision: {shape['source_prim_path']}")
            elif shape["visible"] and shape["type"] == "Mesh":
                topology = report_path.parent / shape["mesh_topology"]["path"]
                mesh_name = f"raw_visual_{mesh_count:03d}"
                _write_obj(topology, relative, meshes / f"{mesh_name}.obj")
                ET.SubElement(asset, "mesh", {"name": mesh_name, "file": f"meshes/{mesh_name}.obj"})
                ET.SubElement(element, "geom", {"name": _geom_name(prefix.rstrip("_"), shape["source_prim_path"]), "type": "mesh", "mesh": mesh_name, "contype": "0", "conaffinity": "0", "group": "1"})
                mesh_count += 1
            elif shape["visible"] and shape["type"] == "Sphere":
                quat, _ = _primitive_transform(relative, allow_scale=False)
                ET.SubElement(element, "geom", {"name": _geom_name(prefix.rstrip("_"), shape["source_prim_path"]), "type": "sphere", "size": format(shape["dimensions"]["radius"], ".17g"), "pos": _numbers(relative[3][:3]), "quat": _numbers(quat), "contype": "0", "conaffinity": "0", "group": "1"})
            elif shape["visible"] and shape["type"] == "Cube":
                # The two audited visible cubes are diagonal-scale boxes.  Retain the
                # exact half-axis lengths rather than treating them as unit cubes.
                quat, axis_lengths = _primitive_transform(relative, allow_scale=True)
                ET.SubElement(element, "geom", {"name": _geom_name(prefix.rstrip("_"), shape["source_prim_path"]), "type": "box", "size": _numbers([0.5 * float(shape["dimensions"]["size"]) * length for length in axis_lengths]), "pos": _numbers(relative[3][:3]), "quat": _numbers(quat), "contype": "0", "conaffinity": "0", "group": "1"})
            elif shape["visible"]:
                raise ValueError(f"unmapped visible robot geometry: {shape['source_prim_path']}")
        for edge in children.get(path, []):
            parent_frame, child_frame = edge["local_frame_parent"], edge["local_frame_child"]
            orientation = _qmul(parent_frame["quat_wxyz"], _qconj(child_frame["quat_wxyz"]))
            shifted_child = _rotate(orientation, child_frame["pos"])
            position = [parent_frame["pos"][i] - shifted_child[i] for i in range(3)]
            child = ET.SubElement(element, "body", {"name": _name(edge["child_body"]), "pos": _numbers(position), "quat": _numbers(orientation)})
            if edge["kind"] == "revolute":
                name = _name(edge["source_prim_path"])
                axis = {"X": [1., 0., 0.], "Y": [0., 1., 0.], "Z": [0., 0., 1.]}.get(edge["axis_token"])
                if axis is None:
                    raise ValueError(f"unknown USD hinge axis: {name}")
                child_axis = _rotate(child_frame["quat_wxyz"], axis)
                limit = [math.radians(edge["lower_deg"]), math.radians(edge["upper_deg"])]
                armature = body["armature"].get(name, hand["actuator"]["armature"])
                ET.SubElement(child, "joint", {"name": name, "type": "hinge", "axis": _numbers(child_axis), "pos": _numbers(child_frame["pos"]), "range": _numbers(limit), "armature": format(armature, ".17g"), "damping": "0", "stiffness": "0"})
                qpos.append((name, body["default_joint_pos"].get(name, 0.0)))
            add_body(child, edge["child_body"])
        if path == report["camera"]["source_parent"]:
            camera = report["camera"]
            # ROS optical (+X right,+Y down,+Z forward) -> MuJoCo GL (+X right,+Y up,-Z forward).
            ros_to_gl = [0., 1., 0., 0.]
            ET.SubElement(element, "camera", {"name": camera["name"], "pos": _numbers(camera["offset_xyz_m"]), "quat": _numbers(_qmul(camera["offset_quat_wxyz"], ros_to_gl)), "fovy": format(camera["mujoco_fovy_deg"], ".17g")})

    add_body(root, root_path)
    actuators = ET.SubElement(xml, "actuator")
    ordered = body_names + hand_names
    found = [name for name, _ in qpos]
    if set(found) != set(ordered) or len(found) != 43:
        raise ValueError("generated graph omitted or duplicated an actuator joint")
    defaults = dict(qpos)
    from atlas_harness.adapters.hands import initial_hand_targets
    defaults.update(initial_hand_targets(hand))
    for name in ordered:  # exact configuration order, never traversal order
        effort = body["effort_limit"].get(name, hand["actuator"]["effort_limit"])
        ET.SubElement(actuators, "motor", {"name": f"torque_{name}", "joint": name, "ctrllimited": "true", "ctrlrange": _numbers([-effort, effort]), "forcelimited": "true", "forcerange": _numbers([-effort, effort])})
    keyframe = ET.SubElement(xml, "keyframe")
    # Generalized positions follow body/joint traversal, not actuator/config order.
    ET.SubElement(keyframe, "key", {"name": "configured_initial", "qpos": _numbers([*initial_xyz, *initial_quat, *(defaults[name] for name in found)])})
    ET.indent(xml, space="  ")
    xml_path = output / "robot.xml"
    ET.ElementTree(xml).write(xml_path, encoding="utf-8", xml_declaration=True)
    payloads = {str(path.relative_to(output)): _hash(path) for path in sorted([xml_path, *meshes.glob("*.obj")])}
    config_hashes = {str(path.relative_to(_ROOT)): _hash(path) for path in (_BODY, _HAND, _TASK)}
    manifest = {"schema_version": 1, "kind": "offline_robot_only_mjcf_draft", "audit": {"path": str(report_path), "sha256": _hash(report_path)}, "xml": {"path": xml_path.name, "sha256": _hash(xml_path)}, "payload_hashes": payloads, "config_hashes": config_hashes, "graph": {"bodies": 46, "edges": 45, "revolute": 43, "fixed_mounts": 2}, "configured_actuator_order": ordered, "visual_meshes": mesh_count, "collision": {"enabled_robot_meshes": 0, "source_self_collision": True, "mujoco_difference": "MuJoCo contact filtering and adjacent-body exclusions are not asserted equivalent to USD self collision."}, "known_missing": ["No native USD or MuJoCo parse/forward validation was run.", "USD material, UV, and texture data are absent from the audit; generated visual geoms are neutral/unmaterialed geometry.", "Camera uses an explicit ROS-optical-to-MuJoCo-GL basis conversion, but is not claimed camera-semantic equivalent."], "physics_claim": False}
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return manifest


def validate_robot_draft(audit_report: str | Path, output_dir: str | Path) -> dict[str, Any]:
    """Run focused structural checks only; no MuJoCo/native import or stepping."""
    report_path, output = Path(audit_report).resolve(), Path(output_dir).resolve()
    manifest = json.loads((output / "manifest.json").read_text(encoding="utf-8"))
    if manifest.get("audit", {}).get("sha256") != _hash(report_path):
        raise ValueError("draft report fingerprint is stale")
    _validate(report_path, json.loads(report_path.read_text(encoding="utf-8")))
    required_payloads = {"robot.xml", *(str(path.relative_to(output)) for path in (output / "meshes").glob("*.obj"))}
    required_configs = {str(path.relative_to(_ROOT)) for path in (_BODY, _HAND, _TASK)}
    if set(manifest.get("payload_hashes", {})) != required_payloads:
        raise ValueError("draft payload hashes must cover XML and every visual mesh")
    if set(manifest.get("config_hashes", {})) != required_configs:
        raise ValueError("draft config hashes must cover all three configuration inputs")
    if manifest.get("xml", {}).get("sha256") != _hash(output / "robot.xml"):
        raise ValueError("draft XML fingerprint differs")
    for relative, expected in manifest["payload_hashes"].items():
        path = output / relative
        if not path.is_file() or _hash(path) != expected:
            raise ValueError(f"draft payload hash differs: {relative}")
    for relative, expected in manifest.get("config_hashes", {}).items():
        path = _ROOT / relative
        if not path.is_file() or _hash(path) != expected:
            raise ValueError(f"configured input hash differs: {relative}")
    root = ET.parse(output / "robot.xml").getroot()
    compiler = root.find("compiler")
    expected = {"alignfree": "false", "fusestatic": "false", "inertiafromgeom": "false", "balanceinertia": "false"}
    if compiler is None or any(compiler.get(key) != value for key, value in expected.items()):
        raise ValueError("draft lacks explicit frame/inertia preservation settings")
    bodies, joints, motors = root.findall(".//body"), root.findall(".//joint"), root.findall(".//motor")
    if len(bodies) != 46 or len(joints) != 43 or len(motors) != 43:
        raise ValueError("draft topology or actuation count changed")
    if [motor.get("joint") for motor in motors] != manifest["configured_actuator_order"]:
        raise ValueError("motor order is not the configured 29+14 order")
    if any(geom.get("type") == "mesh" and geom.get("contype") != "0" for geom in root.findall(".//geom")):
        raise ValueError("draft enabled an unaudited robot mesh collision")
    if not root.findall(".//geom[@type='mesh']") or len(list((output / "meshes").glob("*.obj"))) != manifest["visual_meshes"]:
        raise ValueError("draft silently dropped visual mesh geometry")
    return {"bodies": len(bodies), "joints": len(joints), "motors": len(motors), "visual_meshes": manifest["visual_meshes"], "native_imports": False}
