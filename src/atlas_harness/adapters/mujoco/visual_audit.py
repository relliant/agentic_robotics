"""Static default-time USD visual-source capture for one mesh.

This module is inert on import: it does not import ``pxr``, open a stage, fetch an asset,
or evaluate MDL.  ``capture_mesh_visuals`` is evidence collection for a caller that already
has a USD mesh in a suitable native runtime.  It is not visual conversion or publication.
"""

from __future__ import annotations

import hashlib
import json
import math
import re
from pathlib import Path
from typing import Any

_PURPOSES: tuple[tuple[str, str], ...] = (("allPurpose", ""), ("preview", "preview"), ("full", "full"))
_SAFE_NAME = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]*$")


def _require_native() -> tuple[Any, Any, Any, Any]:
    """Import USD APIs only at explicit capture time."""
    try:
        from pxr import Sdf, Usd, UsdGeom, UsdShade
    except ImportError as error:
        raise RuntimeError(
            "visual source capture requires an already-provisioned USD/Kit runtime; "
            "do not install or borrow pxr in the project root environment"
        ) from error
    return Sdf, Usd, UsdGeom, UsdShade


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _json_value(value: Any, Sdf: Any, *, context: str) -> Any:
    """Encode only finite, structurally known USD values; never use ``str`` as fallback."""
    if value is None or isinstance(value, (bool, str)):
        return value
    if isinstance(value, int) and not isinstance(value, bool):
        return value
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError(f"non-finite float in {context}: {value!r}")
        return value
    asset_path_type = getattr(Sdf, "AssetPath", ())
    if asset_path_type and isinstance(value, asset_path_type):
        return {"__usd_type__": "Sdf.AssetPath", "authored_path": value.path, "resolved_path": value.resolvedPath}
    if isinstance(value, (list, tuple)):
        return [_json_value(item, Sdf, context=f"{context}[]") for item in value]
    if isinstance(value, dict):
        if not all(isinstance(key, str) for key in value):
            raise TypeError(f"non-string dictionary key in {context}")
        return {key: _json_value(item, Sdf, context=f"{context}.{key}") for key, item in value.items()}
    module = type(value).__module__
    type_name = type(value).__name__
    if module.startswith("pxr.") and hasattr(value, "GetReal") and hasattr(value, "GetImaginary"):
        imaginary = value.GetImaginary()
        return {
            "__usd_type__": f"{module}.{type_name}",
            "real": _json_value(value.GetReal(), Sdf, context=f"{context}.real"),
            "imaginary": [_json_value(item, Sdf, context=f"{context}.imaginary[]") for item in iter(imaginary)],
        }
    if module.startswith("pxr."):
        try:
            items = iter(value)
        except TypeError as error:
            raise TypeError(f"unsupported non-iterable USD value in {context}: {module}.{type_name}") from error
        return {
            "__usd_type__": f"{module}.{type_name}",
            "value": [_json_value(item, Sdf, context=f"{context}[]") for item in items],
        }
    raise TypeError(f"unsupported USD value in {context}: {module}.{type_name}")


def _layer_record(layer: Any) -> dict[str, str]:
    return {"identifier": str(getattr(layer, "identifier", "")), "real_path": str(getattr(layer, "realPath", ""))}


def _list_op_record(value: Any) -> dict[str, Any]:
    """Serialize an Sdf list-op by operation, avoiding an unsafe generic iteration."""
    record: dict[str, Any] = {
        "__usd_type__": f"{type(value).__module__}.{type(value).__name__}",
        "is_explicit": bool(value.isExplicit),
    }
    for label, property_name in (
        ("explicit", "explicitItems"), ("added", "addedItems"), ("deleted", "deletedItems"),
        ("prepended", "prependedItems"), ("appended", "appendedItems"), ("ordered", "orderedItems"),
    ):
        record[label] = [str(item) for item in getattr(value, property_name)]
    record["applied_items"] = [str(item) for item in value.GetAppliedItems()]
    return record


def _spec_value(spec: Any, Sdf: Any) -> Any:
    if spec.HasInfo("default"):
        return _json_value(spec.GetInfo("default"), Sdf, context=f"{spec.path}.default")
    return {"status": "not_authored"}


def _property_provenance(property_: Any, Sdf: Any) -> list[dict[str, Any]]:
    records: list[dict[str, Any]] = []
    for spec in property_.GetPropertyStack():
        record = {"layer": _layer_record(spec.layer), "spec_path": str(spec.path), "default": _spec_value(spec, Sdf)}
        if spec.HasInfo("connectionPaths"):
            record["connection_paths"] = _list_op_record(spec.GetInfo("connectionPaths"))
        if spec.HasInfo("targetPaths"):
            record["target_paths"] = _list_op_record(spec.GetInfo("targetPaths"))
        records.append(record)
    return records


def _contains_remote_asset(value: Any) -> bool:
    if isinstance(value, dict):
        if value.get("__usd_type__") == "Sdf.AssetPath":
            return any("://" in value[key] for key in ("authored_path", "resolved_path"))
        return any(_contains_remote_asset(item) for item in value.values())
    return isinstance(value, list) and any(_contains_remote_asset(item) for item in value)


def _attribute_record(attribute: Any, Sdf: Any) -> dict[str, Any]:
    stack = _property_provenance(attribute, Sdf)
    type_name = str(attribute.GetTypeName())
    authored = next((spec for spec in stack if spec["default"] != {"status": "not_authored"}), None)
    remote = type_name in ("asset", "asset[]") and authored is not None and (
        _contains_remote_asset(authored["default"])
        or "://" in authored["layer"]["identifier"]
    )
    # USD Attribute.Get resolves asset paths. Inspect authored values first so a
    # remote MDL/texture is reported without requesting its resolver result.
    value = authored["default"] if remote else _json_value(attribute.Get(), Sdf, context=str(attribute.GetPath()))
    return {
        "name": attribute.GetName(), "type_name": type_name,
        "value": value,
        "value_origin": "unresolved_authored_default" if remote else "composed_attribute",
        "connections": [str(item) for item in attribute.GetConnections()],
        "property_stack": stack,
    }


def _relationship_record(relationship: Any, Sdf: Any) -> dict[str, Any]:
    owner = relationship.GetPrim()
    return {
        "name": relationship.GetName(), "path": str(relationship.GetPath()), "owning_prim_path": str(owner.GetPath()),
        "targets": [str(item) for item in relationship.GetTargets()],
        "property_stack": _property_provenance(relationship, Sdf),
    }


def _asset_record(asset: dict[str, Any], defining_layer: dict[str, str]) -> dict[str, Any]:
    """Hash local source assets only when USD supplied a usable absolute resolution."""
    authored, resolved = asset["authored_path"], asset["resolved_path"]
    record: dict[str, Any] = {"authored_path": authored, "usd_resolved_path": resolved, "defining_layer": defining_layer}
    if not authored:
        record["status"] = "empty"
    elif "://" in authored or "://" in resolved:
        record["status"] = "remote_not_fetched"
    elif not resolved:
        # Do not make package-relative or anonymous-layer paths into CWD-dependent guesses.
        record["status"] = "unresolved_local_or_package_relative"
    else:
        candidate = Path(resolved)
        if not candidate.is_absolute():
            record["status"] = "unresolved_nonabsolute_usd_resolution"
        elif candidate.is_file():
            record.update({"status": "local_file", "local_path": str(candidate), "sha256": _sha256(candidate), "size_bytes": candidate.stat().st_size})
        else:
            record.update({"status": "local_missing", "local_path": str(candidate)})
    return record


def _assets_from_value(value: Any, defining_layer: dict[str, str]) -> list[dict[str, Any]]:
    if isinstance(value, dict):
        if value.get("__usd_type__") == "Sdf.AssetPath":
            return [_asset_record(value, defining_layer)]
        return [asset for item in value.values() for asset in _assets_from_value(item, defining_layer)]
    if isinstance(value, list):
        return [asset for item in value for asset in _assets_from_value(item, defining_layer)]
    return []


def _assets_from_attribute(attribute_record: dict[str, Any]) -> list[dict[str, Any]]:
    # Attribute.Get() carries USD's composed/anchored resolution. Sdf spec defaults
    # retain authored opinions but normally have no resolvedPath.
    composed = _assets_from_value(attribute_record["value"], {})
    records = [{**asset, "value_origin": attribute_record.get("value_origin", "composed_attribute")} for asset in composed]
    for spec in attribute_record["property_stack"]:
        records.extend(
            {**asset, "value_origin": "authored_spec_default"}
            for asset in _assets_from_value(spec["default"], spec["layer"])
        )
    return records


def _primvar_records(mesh_prim: Any, UsdGeom: Any, Sdf: Any) -> list[dict[str, Any]]:
    records: list[dict[str, Any]] = []
    for primvar in UsdGeom.PrimvarsAPI(mesh_prim).GetPrimvars():
        indices = primvar.GetIndicesAttr()
        records.append({
            "name": primvar.GetPrimvarName(), "interpolation": str(primvar.GetInterpolation()),
            "element_size": int(primvar.GetElementSize()), "value": _attribute_record(primvar.GetAttr(), Sdf),
            "indices": None if not indices or not indices.IsValid() else _attribute_record(indices, Sdf),
        })
    return records


def _material_binding_records(prim: Any, UsdShade: Any, Sdf: Any) -> list[dict[str, Any]]:
    api, records = UsdShade.MaterialBindingAPI(prim), []
    for label, purpose in _PURPOSES:
        material, relationship = api.ComputeBoundMaterial(purpose)
        relationship_record = _relationship_record(relationship, Sdf) if relationship and relationship.IsValid() else {"status": "none"}
        if relationship and relationship.IsValid():
            strength = relationship.GetMetadata("bindMaterialAs")
            relationship_record["bind_material_as"] = None if strength is None else str(strength)
        relationship_name = "material:binding" if not purpose else f"material:binding:{purpose}"
        authored = prim.GetRelationship(relationship_name)
        records.append({
            "purpose": label, "resolved_material_path": str(material.GetPath()) if material and material.GetPrim().IsValid() else None,
            "resolved_binding_relationship": relationship_record,
            "authored_relationship": _relationship_record(authored, Sdf) if authored and authored.IsValid() else {"status": "absent", "name": relationship_name},
        })
    return records


def _prim_record(prim: Any, Sdf: Any) -> dict[str, Any]:
    """Capture all authored attrs/rels: shader info/outputs and NodeGraph links included."""
    return {
        "path": str(prim.GetPath()), "type_name": prim.GetTypeName(),
        "prim_stack": [{"layer": _layer_record(spec.layer), "spec_path": str(spec.path)} for spec in prim.GetPrimStack()],
        "attributes": [_attribute_record(attribute, Sdf) for attribute in prim.GetAuthoredAttributes()],
        "relationships": [_relationship_record(relationship, Sdf) for relationship in prim.GetAuthoredRelationships()],
    }


def _material_graph_records(binding_prims: list[Any], Usd: Any, UsdShade: Any, Sdf: Any) -> list[dict[str, Any]]:
    materials: dict[str, Any] = {}
    for binding_prim in binding_prims:
        for _, purpose in _PURPOSES:
            material, _ = UsdShade.MaterialBindingAPI(binding_prim).ComputeBoundMaterial(purpose)
            if material and material.GetPrim().IsValid():
                materials[str(material.GetPath())] = material
    records: list[dict[str, Any]] = []
    for path, material in sorted(materials.items()):
        root = material.GetPrim()
        nodes = [_prim_record(root, Sdf)]
        nodes.extend(_prim_record(prim, Sdf) for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies()) if prim != root)
        for node in nodes:
            node["source_assets"] = [asset for attr in node["attributes"] for asset in _assets_from_attribute(attr)]
        records.append({"material_path": path, "material_prim_stack": nodes[0]["prim_stack"], "nodes": nodes, "mdl_evaluation": "opaque_not_evaluated"})
    return records


def _geom_subset_records(mesh_prim: Any, UsdGeom: Any, UsdShade: Any, Sdf: Any) -> tuple[list[dict[str, Any]], list[Any]]:
    records, subset_prims = [], []
    for subset in UsdGeom.Subset.GetGeomSubsets(UsdGeom.Imageable(mesh_prim)):
        prim = subset.GetPrim()
        subset_prims.append(prim)
        records.append({
            "path": str(prim.GetPath()), "element_type": str(subset.GetElementTypeAttr().Get()),
            "family_name": str(subset.GetFamilyNameAttr().Get()),
            "family_type": str(UsdGeom.Subset.GetFamilyType(UsdGeom.Imageable(mesh_prim), subset.GetFamilyNameAttr().Get())),
            "indices": _attribute_record(subset.GetIndicesAttr(), Sdf), "material_assignments": _material_binding_records(prim, UsdShade, Sdf),
        })
    return records, subset_prims


def capture_mesh_visuals(mesh: Any, output_dir: str | Path, name: str) -> dict[str, Any]:
    """Write a static default-time raw USD visual-source record for one ``UsdGeom.Mesh``."""
    Sdf, Usd, UsdGeom, UsdShade = _require_native()
    if not _SAFE_NAME.fullmatch(name):
        raise ValueError(f"unsafe capture name: {name!r}")
    destination = Path(output_dir)
    if not destination.is_dir():
        raise FileNotFoundError(f"capture output directory does not exist: {destination}")
    if not isinstance(mesh, UsdGeom.Mesh):
        raise TypeError("capture_mesh_visuals requires a UsdGeom.Mesh")
    prim = mesh.GetPrim()
    if not prim.IsValid():
        raise ValueError("cannot capture an invalid mesh prim")
    subsets, subset_prims = _geom_subset_records(prim, UsdGeom, UsdShade, Sdf)
    record = {
        "format": "atlas-mujoco-visual-source-capture-v1", "time_code": "default", "mesh_path": str(prim.GetPath()),
        "scope": "static default-time raw USD visual source capture only; no visual conversion or publication",
        "orientation": _attribute_record(mesh.GetOrientationAttr(), Sdf),
        "normals": _attribute_record(mesh.GetNormalsAttr(), Sdf),
        "normals_interpolation": str(mesh.GetNormalsInterpolation()),
        "subdivision_scheme": _attribute_record(mesh.GetSubdivisionSchemeAttr(), Sdf), "double_sided": _attribute_record(mesh.GetDoubleSidedAttr(), Sdf),
        "primvars": _primvar_records(prim, UsdGeom, Sdf), "material_bindings": _material_binding_records(prim, UsdShade, Sdf),
        "face_geom_subsets": subsets, "bound_material_graphs": _material_graph_records([prim, *subset_prims], Usd, UsdShade, Sdf),
        "limitations": [
            "Only default-time values are captured; time samples and inherited primvars outside USD API results are not exhaustively audited.",
            "MDL resources/networks are opaque source facts and are not evaluated.",
            "Authored remote asset values are retained without Attribute.Get resolution; stage composition and local asset resolution are native USD behavior, not all-network isolation.",
            "Composed material binding does not prove a conversion-equivalent PBR material.",
        ],
    }
    path = destination / f"{name}.visual-source.json"
    if path.exists():
        raise FileExistsError(f"refusing to overwrite visual capture: {path}")
    path.write_text(json.dumps(record, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8")
    return {"status": "captured_raw_source", "path": path.name, "sha256": _sha256(path), "mesh_path": record["mesh_path"]}
