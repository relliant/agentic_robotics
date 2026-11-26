"""Native-static USD source audit for the G1/Dex3 MuJoCo asset conversion.

The module is intentionally inert at import time.  It does not import Kit, pxr, or
MuJoCo.  The explicit native entry point is an inspection/export preflight only: it
opens USD stages after a caller has launched the project Kit application, never steps
physics, creates a task, loads model weights, or contacts a service.

Ordinary MuJoCo mesh geoms use convex contact; raw static triangle surfaces require
an explicit alternative such as rigid flex. This module captures source facts, not
collision equivalence. It writes a source-hashed diagnostic only to a fresh requested
report directory; it never creates formal assets or substitutes convex hulls. Optional
visual capture records default-time UV/bindings/shader facts without evaluating MDL.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
from itertools import product
from pathlib import Path
from typing import Any

PROJECT_ROOT = Path(__file__).resolve().parents[4]
FORMAL_ROBOT_USD = PROJECT_ROOT / "assets/robots/scaletrack_g1_dex3/scaletrack_g1_29dof_dex3.usda"
ARENA_ROOT = PROJECT_ROOT / "third_party/HumanoidArena/isaaclab_twist2_g1/assets"
BOX_SOURCES = {
    "warehouse": ARENA_ROOT / "objects/small_warehouse/small_warehouse_box/small_warehouse_box.usd",
    "box": ARENA_ROOT / "objects/small_warehouse/small_warehouse_box/intreaction_obj/CubeBox_A03_21cm_PR_NVD_01/CubeBox_A03_21cm_PR_NVD_01_physics_rigid.usd",
    "shelf": ARENA_ROOT / "objects/small_warehouse/small_warehouse_box/intreaction_obj/HeavyDutySteelShelving_A06_PR_NVD_01_physics.usd",
}
# These are source task facts, rather than guessed transforms from exported geometry.
SCENE_WRAPPER = {
    "warehouse": {"scale": [100.0, 100.0, 100.0], "position_m": [0.0, 0.0, 0.0]},
    "box": {"scale": [0.01, 0.01, 0.01], "position_m": [-3.0, -3.05, 0.82]},
    "shelf": {"scale": [1.0, 1.0, 1.0], "position_m": [-2.7, -0.15, 0.0]},
}
CAMERA = {
    "name": "robot_rgbd",
    "mujoco_fovy_deg": math.degrees(2.0 * math.atan(480.0 / (2.0 * 243.2))),
    "mujoco_pose": "pending explicit ROS-optical-to-MuJoCo-OpenGL conversion",
    "source_parent": "/g1_sphere_capsule_complex/pelvis/torso_link",
    "source_convention": "ros",
    "offset_xyz_m": [0.0576235, 0.01753, 0.42987],
    "offset_quat_wxyz": [0.2557071857487173, -0.6592524821011074, 0.6592524821011074, -0.2557071857487173],
    "width_px": 640,
    "height_px": 480,
    "fx_px": 243.2,
    "fy_px": 243.2,
}


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _relative(path: Path, parent: Path) -> str:
    """Produce a portable relative path even across sibling output directories."""
    return os.path.relpath(path.resolve(), start=parent.resolve())


def source_record(role: str, path: Path, *, relative_to: Path = PROJECT_ROOT) -> dict[str, str]:
    if not path.is_file():
        raise FileNotFoundError(f"missing required {role} source: {path}")
    return {"role": role, "path": _relative(path, relative_to), "sha256": _sha256(path)}


def _require_native() -> tuple[Any, Any, Any]:
    try:
        from pxr import Usd, UsdGeom, UsdPhysics
    except ImportError as error:
        raise RuntimeError(
            "static USD inspection requires the project's launched Kit Python runtime; "
            "do not install or borrow pxr in the root venv"
        ) from error
    return Usd, UsdGeom, UsdPhysics


def _new_directory(path: Path) -> None:
    if path.exists():
        raise FileExistsError(f"refusing to replace or append to an existing report directory: {path}")
    path.mkdir(parents=True)


def _quat_dict(quaternion: Any) -> list[float]:
    imaginary = quaternion.GetImaginary()
    return [float(quaternion.GetReal()), float(imaginary[0]), float(imaginary[1]), float(imaginary[2])]


def _matrix_dict(matrix: Any) -> list[list[float]]:
    return [[float(matrix[row][column]) for column in range(4)] for row in range(4)]


def _is_visible(imageable: Any) -> bool:
    return imageable.ComputeVisibility() != "invisible"


def _finite_values(values: Any) -> bool:
    try:
        return all(math.isfinite(float(value)) for value in values)
    except (TypeError, ValueError):
        return False


def _is_identity_scale(matrix: Any, tolerance: float = 1.0e-9) -> bool:
    # The upper-left 3x3 must be orthonormal.  Non-rigid affine transforms require
    # shape and inertia baking; no such approximation is permitted here.
    columns = [[float(matrix[row][column]) for row in range(3)] for column in range(3)]
    for first in range(3):
        norm = sum(columns[row][first] ** 2 for row in range(3))
        if abs(norm - 1.0) > tolerance:
            return False
        for second in range(first):
            dot = sum(columns[row][first] * columns[row][second] for row in range(3))
            if abs(dot) > tolerance:
                return False
    return True


def _joint_graph(stage: Any, root: Any) -> tuple[list[dict[str, Any]], list[str]]:
    Usd, _, UsdPhysics = _require_native()
    records: list[dict[str, Any]] = []
    failures: list[str] = []
    for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
        if not (prim.IsA(UsdPhysics.FixedJoint) or prim.IsA(UsdPhysics.RevoluteJoint)):
            continue
        joint = UsdPhysics.Joint(prim)
        body0, body1 = joint.GetBody0Rel().GetTargets(), joint.GetBody1Rel().GetTargets()
        if len(body0) != 1 or len(body1) != 1:
            failures.append(f"joint requires exactly one body0/body1: {prim.GetPath()}")
            continue
        local0, local1 = joint.GetLocalPos0Attr().Get(), joint.GetLocalPos1Attr().Get()
        rot0, rot1 = joint.GetLocalRot0Attr().Get(), joint.GetLocalRot1Attr().Get()
        if any(value is None for value in (local0, local1, rot0, rot1)):
            failures.append(f"joint missing local frame(s): {prim.GetPath()}")
            continue
        record = {
            "source_prim_path": str(prim.GetPath()),
            "kind": "revolute" if prim.IsA(UsdPhysics.RevoluteJoint) else "fixed",
            "parent_body": str(body0[0]),
            "child_body": str(body1[0]),
            "local_frame_parent": {"pos": [float(value) for value in local0], "quat_wxyz": _quat_dict(rot0)},
            "local_frame_child": {"pos": [float(value) for value in local1], "quat_wxyz": _quat_dict(rot1)},
        }
        if record["kind"] == "revolute":
            revolute = UsdPhysics.RevoluteJoint(prim)
            record.update({
                "axis_token": str(revolute.GetAxisAttr().Get()),
                "lower_deg": float(revolute.GetLowerLimitAttr().Get()),
                "upper_deg": float(revolute.GetUpperLimitAttr().Get()),
            })
        records.append(record)
    children: dict[str, list[str]] = {}
    for record in records:
        children.setdefault(record["child_body"], []).append(record["source_prim_path"])
    failures.extend(
        f"body has {len(edges)} incoming fixed/revolute edges: {child}: {edges}"
        for child, edges in children.items() if len(edges) != 1
    )
    return records, failures


def _mesh_topology(mesh: Any, output_dir: Path, name: str) -> dict[str, Any]:
    """Persist raw USD mesh topology, never a simplified/cooked substitute."""
    points = mesh.GetPointsAttr().Get()
    counts = mesh.GetFaceVertexCountsAttr().Get()
    indices = mesh.GetFaceVertexIndicesAttr().Get()
    if points is None or counts is None or indices is None:
        return {"status": "missing"}
    path = output_dir / f"{name}.mesh-topology.json"
    path.write_text(json.dumps({
        "points": [[float(value) for value in point] for point in points],
        "face_vertex_counts": [int(value) for value in counts],
        "face_vertex_indices": [int(value) for value in indices],
    }, separators=(",", ":")) + "\n", encoding="utf-8")
    return {"status": "preserved_raw", "path": path.name, "sha256": _sha256(path), "point_count": len(points), "face_count": len(counts)}


def _shape_dimensions(prim: Any, UsdGeom: Any) -> dict[str, Any]:
    if prim.IsA(UsdGeom.Capsule):
        schema = UsdGeom.Capsule(prim)
        return {"axis": str(schema.GetAxisAttr().Get()), "radius": schema.GetRadiusAttr().Get(), "height": schema.GetHeightAttr().Get()}
    if prim.IsA(UsdGeom.Sphere):
        return {"radius": UsdGeom.Sphere(prim).GetRadiusAttr().Get()}
    if prim.IsA(UsdGeom.Cube):
        return {"size": UsdGeom.Cube(prim).GetSizeAttr().Get()}
    return {}


def _shape_records(stage: Any, root: Any, *, role: str, output_dir: Path, include_visuals: bool = False) -> tuple[list[dict[str, Any]], list[str], list[str]]:
    Usd, UsdGeom, UsdPhysics = _require_native()
    cache = UsdGeom.XformCache()
    records: list[dict[str, Any]] = []
    blockers: list[str] = []
    work: list[str] = []
    shape_types = (UsdGeom.Mesh, UsdGeom.Capsule, UsdGeom.Sphere, UsdGeom.Cube)
    for number, prim in enumerate(Usd.PrimRange(root, Usd.TraverseInstanceProxies())):
        if not any(prim.IsA(shape_type) for shape_type in shape_types):
            continue
        collision = prim.HasAPI(UsdPhysics.CollisionAPI)
        collision_enabled = collision and bool(UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get())
        imageable = UsdGeom.Imageable(prim)
        visible = _is_visible(imageable)
        if not collision_enabled and not visible:
            continue
        transform = cache.GetLocalToWorldTransform(prim)
        record = {
            "role": role, "source_prim_path": str(prim.GetPath()), "type": prim.GetTypeName(),
            "collision": collision, "collision_enabled": collision_enabled, "visible": visible,
            "world_matrix": _matrix_dict(transform), "active": bool(prim.IsActive()),
            "dimensions": _shape_dimensions(prim, UsdGeom),
        }
        if prim.IsA(UsdGeom.Mesh):
            record["mesh_topology"] = _mesh_topology(UsdGeom.Mesh(prim), output_dir, f"{role}-{number}")
            if include_visuals and visible:
                from .visual_audit import capture_mesh_visuals

                record["visual_source"] = capture_mesh_visuals(UsdGeom.Mesh(prim), output_dir, f"{role}-{number}")
            # Authored collision approximation is a source fact.  MeshCollisionAPI may
            # state convexHull (semantically compatible) or decomposition pieces; only
            # absent/other methods need a conversion design, not a blanket rejection.
            approximation = None
            if prim.HasAPI(UsdPhysics.MeshCollisionAPI):
                approximation = str(UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr().Get())
            record["mesh_collision_approximation"] = approximation
            if collision_enabled and approximation not in {"convexHull", "convexDecomposition"}:
                work.append(f"collision mesh requires source-semantic conversion analysis: {prim.GetPath()} approximation={approximation!r}")
        if not _is_identity_scale(transform):
            work.append(f"non-rigid affine transform requires exact geometry/inertia baking: {prim.GetPath()}")
        records.append(record)
    return records, blockers, work


def _rigid_records(root: Any) -> tuple[list[dict[str, Any]], list[str]]:
    Usd, UsdGeom, UsdPhysics = _require_native()
    records, derived = [], []
    cache = UsdGeom.XformCache()
    for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
        if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
            continue
        api = UsdPhysics.MassAPI(prim)
        mass, com, inertia, axes = (api.GetMassAttr().Get(), api.GetCenterOfMassAttr().Get(), api.GetDiagonalInertiaAttr().Get(), api.GetPrincipalAxesAttr().Get())
        values = [] if com is None or inertia is None else [mass, *com, *inertia]
        authored = all(value is not None for value in (mass, com, inertia, axes)) and _finite_values(values) and float(mass) > 0.0 and all(float(value) > 0.0 for value in inertia)
        if not authored:
            derived.append(f"rigid mass/COM/inertia is default, invalid, or derived: {prim.GetPath()}")
        records.append({
            "source_prim_path": str(prim.GetPath()), "mass_kg": None if mass is None else float(mass),
            "center_of_mass": None if com is None else [float(value) for value in com],
            "diagonal_inertia": None if inertia is None else [float(value) for value in inertia],
            "principal_axes_wxyz": None if axes is None else _quat_dict(axes), "authored_finite_positive": authored,
            "world_matrix": _matrix_dict(cache.GetLocalToWorldTransform(prim)),
        })
    return records, derived


def _shelf_bounds(stage: Any, root: Any) -> list[dict[str, Any]]:
    """Record every active imageable source prim's local range and root-relative matrix."""
    Usd, UsdGeom, _ = _require_native()
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render], True)
    root_world = UsdGeom.XformCache().GetLocalToWorldTransform(root)
    root_inverse = root_world.GetInverse()
    result: list[dict[str, Any]] = []
    for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
        if not prim.IsActive() or not prim.IsA(UsdGeom.Imageable):
            continue
        # Match the original evaluator's bound, retaining its oriented range.
        # Gf matrices transform row vectors: bound -> world -> shelf root.
        bound = cache.ComputeWorldBound(prim)
        local_range = bound.GetRange()
        if local_range.IsEmpty():
            continue
        minimum, maximum = local_range.GetMin(), local_range.GetMax()
        relative_matrix = bound.GetMatrix() * root_inverse
        from pxr import Gf
        corners = [relative_matrix.Transform(Gf.Vec3d(*xyz))
                   for xyz in product(*[(minimum[i], maximum[i]) for i in range(3)])]
        result.append({
            "source_prim_path": str(prim.GetPath()),
            "range_min_xyz": [float(value) for value in minimum],
            "range_max_xyz": [float(value) for value in maximum],
            "bound_to_shelf_root_matrix": _matrix_dict(relative_matrix),
            "local_corners_xyz": [[float(value) for value in point] for point in corners],
        })
    return result


def inspect_static_sources(
    *,
    report_dir: Path,
    robot_usd: Path = FORMAL_ROBOT_USD,
    scene_sources: dict[str, Path] | None = None,
    include_visuals: bool = False,
) -> dict[str, Any]:
    """Write a fresh source-hashed audit after Kit has launched.

    A completed audit returns normally with ``export_ready=false``. It emits no
    robot.xml, scene.xml, mesh, or formal manifest and makes no export claim.
    """
    Usd, UsdGeom, UsdPhysics = _require_native()
    _new_directory(report_dir)
    sources = scene_sources or BOX_SOURCES
    robot_usd = robot_usd.resolve()
    all_sources = {"formal_robot": robot_usd, **{role: path.resolve() for role, path in sources.items()}}
    report: dict[str, Any] = {
        "schema_version": 1,
        "provenance": {"exporter": "atlas_harness.adapters.mujoco.asset_export", "mode": "native_static_usd_inspection", "physics_stepped": False, "formal_assets_written": False, "export_ready": False},
        "dependencies": {},
        "status": "running",
        "visual_source_capture_requested": include_visuals,
        "source_assets": [source_record(role, path) for role, path in all_sources.items()],
        # Main plugin-facing contract names, populated from sources and never used as GT.
        "camera": CAMERA,
        "shelf": {"body_name": "shelf", "wrapper": SCENE_WRAPPER["shelf"], "support_prims": []},
        "box": {"body_name": "box", "freejoint": "box_free", "mass_kg": 0.05, "half_extent_m": 0.105, "source_inertia": None},
        "robot": {"root_body": "pelvis", "freejoint": "robot_free", "joint_graph": [], "shape_records": []},
        "scene": {"wrapper_transforms": SCENE_WRAPPER, "shape_records": []},
        "preserved": [],
        "approximated": [],
        "unmapped": [],
        "blockers": [],
    }
    try:
        robot_stage = Usd.Stage.Open(str(robot_usd))
        if not robot_stage or not robot_stage.GetDefaultPrim():
            raise ValueError(f"cannot open formal robot USD: {robot_usd}")
        root = robot_stage.GetDefaultPrim()
        graph, graph_failures = _joint_graph(robot_stage, root)
        shapes, shape_blockers, shape_work = _shape_records(robot_stage, root, role="robot", output_dir=report_dir, include_visuals=include_visuals)
        rigids, derived = _rigid_records(root)
        report["robot"].update({"joint_graph": graph, "shape_records": shapes, "rigid_bodies": rigids})
        report["blockers"].extend(graph_failures + shape_blockers)
        report["unmapped"].extend(derived)
        report["approximated"].extend(shape_work)
        report["preserved"].append("all fixed/revolute joint relation records and both local frames")

        for role, source in sources.items():
            stage = Usd.Stage.Open(str(source))
            if not stage or not stage.GetDefaultPrim():
                report["blockers"].append(f"cannot open required {role} USD: {source}")
                continue
            root = stage.GetDefaultPrim()
            report["dependencies"][role] = {
                "root_layer": str(stage.GetRootLayer().realPath),
                "used_layers": [str(layer.realPath) for layer in stage.GetUsedLayers() if layer.realPath],
            }
            shapes, blockers, work = _shape_records(stage, root, role=role, output_dir=report_dir, include_visuals=include_visuals)
            rigids, derived = _rigid_records(root)
            report["scene"]["shape_records"].extend(shapes)
            report["scene"].setdefault("rigid_bodies", {})[role] = rigids
            report["blockers"].extend(blockers)
            report["unmapped"].extend(derived)
            report["approximated"].extend(work)
            if role == "shelf":
                report["shelf"]["support_prims"] = _shelf_bounds(stage, root)
            if role == "box":
                rigid = next((item for item in rigids if item["authored_finite_positive"]), None)
                if rigid is None:
                    report["unmapped"].append("box source has no authored finite positive mass/COM/inertia for 0.05kg rescaling")
                else:
                    report["box"]["source_inertia"] = {**rigid, "required_mass_kg": 0.05, "rescaling": "pending verified uniform source geometry scale"}
        report["dependencies"]["formal_robot"] = {
            "root_layer": str(robot_stage.GetRootLayer().realPath),
            "used_layers": [str(layer.realPath) for layer in robot_stage.GetUsedLayers() if layer.realPath],
        }
        for dependency in report["dependencies"].values():
            dependency["layer_hashes"] = [source_record("usd_layer", Path(path))
                                           for path in dependency["used_layers"] if Path(path).is_file()]
        report["status"] = "complete"
    except Exception as error:
        report["status"] = "error"
        report["error"] = f"{type(error).__name__}: {error}"
    destination = report_dir / "static_usd_inspection.json"
    destination.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return report


def validate_report(path: Path) -> dict[str, Any]:
    """Offline report integrity/schema check; does not imply native or MuJoCo validation."""
    report = json.loads(path.read_text(encoding="utf-8"))
    if report.get("schema_version") != 1 or report.get("provenance", {}).get("physics_stepped") is not False:
        raise ValueError("not a static USD inspection report")
    if report.get("provenance", {}).get("formal_assets_written") is not False:
        raise ValueError("inspection report must not claim formal assets")
    for key in ("camera", "shelf", "box"):
        if not isinstance(report.get(key), dict):
            raise ValueError(f"missing plugin-facing {key} metadata")
    if report["camera"].get("source_convention") != "ros":
        raise ValueError("camera source convention must remain explicit")
    if report["box"].get("mass_kg") != 0.05:
        raise ValueError("box task mass must remain 0.05 kg")
    return report
