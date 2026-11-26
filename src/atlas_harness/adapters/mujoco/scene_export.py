"""Offline, source-preserving warehouse/shelf triangle-surface drafts.

No native imports or physics. Direct rigid flex avoids treating an entire concave
shelf as one convex mesh. Raw source surfaces are not PhysX's cooked/simplified
surfaces; material/contact equivalence and formal scene publication are not claimed.
"""
from __future__ import annotations

import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from .robot_export import _hash, _numbers

_ROOT = Path(__file__).resolve().parents[4]


def triangulate_surface(points, counts, indices):
    """Keep triangle order; split each convex projected quad on source diagonal 0–2.

    Nonplanarity is measured, not hidden by projecting/moving vertices. Crossed,
    repeated, degenerate, or concave faces require a different explicit conversion.
    """
    vertices = np.asarray(points, dtype=np.float64)
    counts, indices = np.asarray(counts), np.asarray(indices)
    if (vertices.ndim != 2 or vertices.shape[1] != 3 or not len(vertices)
            or not np.isfinite(vertices).all()):
        raise ValueError("surface requires finite XYZ vertices")
    if (counts.ndim != 1 or indices.ndim != 1 or not len(counts)
            or counts.dtype.kind not in "iu" or indices.dtype.kind not in "iu"
            or not np.isin(counts, [3, 4]).all()
            or int(counts.sum()) != len(indices)
            or (indices < 0).any() or (indices >= len(vertices)).any()):
        raise ValueError("surface requires valid triangle/quad index spans")
    offsets = np.r_[0, np.cumsum(counts)]
    out_offsets = np.r_[0, np.cumsum(counts - 2)]
    triangles = np.empty((int(out_offsets[-1]), 3), dtype=np.int64)
    deviation = np.empty(0)
    for width in (3, 4):
        face_ids = np.flatnonzero(counts == width)
        if not len(face_ids):
            continue
        ids = indices[offsets[face_ids, None] + np.arange(width)]
        ordered = np.sort(ids, axis=1)
        if (np.diff(ordered, axis=1) == 0).any():
            raise ValueError("repeated vertex index in source face")
        q = vertices[ids]
        local = q - q[:, :1]
        if not np.isfinite(local).all():
            raise ValueError("nonfinite surface arithmetic")
        for first in range(width):
            for second in range(first):
                if np.all(q[:, first] == q[:, second], axis=1).any():
                    raise ValueError("coincident vertices in source face")
        if width == 4:
            normals = np.cross(local, np.roll(local, -1, axis=1)).sum(axis=1)
            lengths = np.linalg.norm(normals, axis=1)
            if not np.isfinite(lengths).all() or (lengths == 0).any():
                raise ValueError("undefined quad Newell normal")
            axes = np.argmax(np.abs(normals), axis=1)
            coordinates = np.array([[1, 2], [0, 2], [0, 1]])[axes]
            plane = np.take_along_axis(local, coordinates[:, None, :], axis=2)

            def cross(a, b):
                return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]

            edges = np.roll(plane, -1, axis=1) - plane
            turns = cross(edges, np.roll(edges, -1, axis=1))
            if not np.isfinite(turns).all():
                raise ValueError("nonfinite projected quad arithmetic")
            if ((turns.min(axis=1) < 0) & (turns.max(axis=1) > 0)).any():
                raise ValueError("concave or crossed projected source quad")
            # Also reject collinear overlapping/touching nonadjacent edges.
            for i, j, k, l in ((0, 1, 2, 3), (1, 2, 3, 0)):
                a, b, c, d = (plane[:, index] for index in (i, j, k, l))
                ac, ad = cross(b-a, c-a), cross(b-a, d-a)
                ca, cb = cross(d-c, a-c), cross(d-c, b-c)
                opposite = lambda x, y: ((x < 0) & (y > 0)) | ((x > 0) & (y < 0))
                if (opposite(ac, ad) & opposite(ca, cb)).any():
                    raise ValueError("crossed projected source quad")
                for area, start, end, point in ((ac,a,b,c), (ad,a,b,d), (ca,c,d,a), (cb,c,d,b)):
                    within = np.all((point >= np.minimum(start,end)) & (point <= np.maximum(start,end)), axis=1)
                    if ((area == 0) & within).any():
                        raise ValueError("overlapping or touching nonadjacent quad edges")
            centered = local - local.mean(axis=1, keepdims=True)
            deviation = np.max(np.abs(np.einsum("nij,nj->ni", centered, normals / lengths[:, None])), axis=1)
            triangles[out_offsets[face_ids] + 1] = ids[:, [0, 2, 3]]
        triangles[out_offsets[face_ids]] = ids[:, :3]
    q = vertices[triangles]
    areas = np.linalg.norm(np.cross(q[:, 1]-q[:, 0], q[:, 2]-q[:, 0]), axis=1)
    if not np.isfinite(areas).all() or (areas == 0).any():
        raise ValueError("degenerate or nonfinite emitted triangle")
    return triangles, {
        "source_triangles": int(np.sum(counts == 3)),
        "source_quads": int(np.sum(counts == 4)),
        "emitted_triangles": len(triangles),
        "quad_diagonal": [0, 2],
        "max_quad_newell_plane_deviation_m": float(deviation.max()) if len(deviation) else 0.0,
        "min_triangle_area_m2": float(areas.min() / 2),
    }


def _baked_vertices(topology, matrix, scale):
    matrix, scale = np.asarray(matrix, dtype=float), np.asarray(scale, dtype=float)
    if (matrix.shape != (4, 4) or scale.shape != (3,)
            or not np.isfinite(matrix).all() or not np.isfinite(scale).all()
            or (scale <= 0).any() or not np.array_equal(matrix[:, 3], [0, 0, 0, 1])):
        raise ValueError("invalid source affine/wrapper transform")
    determinant = np.linalg.det(matrix[:3, :3])
    if not np.isfinite(determinant) or determinant == 0:
        raise ValueError("singular/nonfinite source transform")
    points = np.asarray(topology["points"], dtype=float)
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError("invalid source points")
    # Gf row-vector transform; task wrapper translation belongs to the named body.
    vertices = (points @ matrix[:3, :3] + matrix[3, :3]) * scale
    if not np.isfinite(vertices).all():
        raise ValueError("nonfinite transformed surface")
    return vertices


def export_scene_surface_draft(audit_report: str | Path, output_dir: str | Path) -> dict:
    report_path, output = Path(audit_report).resolve(), Path(output_dir).resolve()
    if output.exists():
        raise FileExistsError(f"refusing to overwrite surface draft: {output}")
    report = json.loads(report_path.read_text(encoding="utf-8"))
    if (report.get("schema_version") != 1 or report.get("status") != "complete"
            or report.get("provenance", {}).get("physics_stepped") is not False
            or report.get("provenance", {}).get("formal_assets_written") is not False):
        raise ValueError("requires completed non-stepping/non-formal source audit")
    roles = ("warehouse", "shelf")
    inputs = {str(report_path): _hash(report_path), str(Path(__file__).resolve()): _hash(Path(__file__))}
    for role in roles:
        sources = [s for s in report["source_assets"] if s["role"] == role]
        layers = report["dependencies"][role]["layer_hashes"]
        if len(sources) != 1 or not layers:
            raise ValueError(f"incomplete {role} source provenance")
        for entry in [*sources, *layers]:
            path = (_ROOT / entry["path"]).resolve()
            if not path.is_file() or _hash(path) != entry["sha256"]:
                raise ValueError(f"stale scene source: {path}")
            inputs[str(path)] = entry["sha256"]
    shapes = [s for s in report["scene"]["shape_records"] if s["role"] in roles and s["collision_enabled"]]
    if set(s["role"] for s in shapes) != set(roles):
        raise ValueError("missing required collision surfaces")
    seen, prepared = set(), []
    for shape in shapes:
        key = (shape["role"], shape["source_prim_path"])
        if key in seen or shape["type"] != "Mesh":
            raise ValueError("ambiguous/unsupported static collision shape")
        seen.add(key)
        topology_record = shape["mesh_topology"]
        path = (report_path.parent / topology_record["path"]).resolve()
        if (topology_record.get("status") != "preserved_raw" or not path.is_file()
                or _hash(path) != topology_record["sha256"]):
            raise ValueError(f"missing/stale scene topology: {path}")
        inputs[str(path)] = topology_record["sha256"]
        topology = json.loads(path.read_text(encoding="utf-8"))
        wrapper = report["scene"]["wrapper_transforms"][shape["role"]]
        vertices = _baked_vertices(topology, shape["world_matrix"], wrapper["scale"])
        triangles, metrics = triangulate_surface(vertices, topology["face_vertex_counts"], topology["face_vertex_indices"])
        prepared.append((shape, vertices, triangles, metrics))
    root = ET.Element("mujoco", model="arena_source_surfaces_draft")
    ET.SubElement(root, "compiler", angle="radian", inertiafromgeom="false", fusestatic="false")
    ET.SubElement(root, "option", timestep="0.001")
    world, deformable = ET.SubElement(root, "worldbody"), ET.SubElement(root, "deformable")
    for role in roles:
        position = np.asarray(report["scene"]["wrapper_transforms"][role]["position_m"], dtype=float)
        if position.shape != (3,) or not np.isfinite(position).all():
            raise ValueError("invalid task wrapper position")
        attrs = {"name": role, "pos": _numbers(position)}
        if role == "shelf":
            attrs["mocap"] = "true"
        ET.SubElement(world, "body", **attrs)
    entries = []
    for index, (shape, vertices, triangles, metrics) in enumerate(prepared):
        name = f"{shape['role']}_{index:03d}"
        flex = ET.SubElement(deformable, "flex", name=name, dim="2", radius="0", body=shape["role"],
                             vertex=_numbers(vertices.ravel()), element=" ".join(map(str, triangles.ravel())))
        ET.SubElement(flex, "contact", internal="false", selfcollide="none")
        entries.append({"name": name, "body": shape["role"], "source_prim_path": shape["source_prim_path"],
                        "source_approximation": shape.get("mesh_collision_approximation"),
                        "source_topology": shape["mesh_topology"], "vertex_count": len(vertices),
                        "bounds_local_m": [vertices.min(axis=0).tolist(), vertices.max(axis=0).tolist()], **metrics})
    # Verify sources are still current before writing any draft payload.
    if any(_hash(Path(path)) != digest for path, digest in inputs.items()):
        raise ValueError("source changed during surface conversion")
    output.mkdir(parents=True, exist_ok=False)
    ET.indent(root)
    xml = output / "scene_surfaces.xml"
    ET.ElementTree(root).write(xml, encoding="utf-8", xml_declaration=True)
    result = {
        "schema_version": 1, "kind": "scene_surface_draft", "formal_asset": False,
        "native_checked": False, "physics_stepped": False, "inputs": inputs,
        "xml": {"path": xml.name, "sha256": _hash(xml)}, "surfaces": entries,
        "preserved": ["all enabled source warehouse/shelf mesh faces", "source vertex order/coordinates after affine baking",
                      "separate fixed warehouse and mocap shelf", "zero-radius surfaces without generated joints"],
        "differences": ["source quads use explicit source-order diagonal 0-2; nonplanarity measured per mesh",
                        "raw shelf surface replaces source meshSimplification, whose cooked output is unavailable",
                        "MuJoCo contact solver/filtering/default material is not PhysX contact equivalence"],
        "unmapped": ["visual materials/UV/textures", "formal task contact settings", "robot and box composition"],
    }
    (output / "surface_manifest.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    return result
