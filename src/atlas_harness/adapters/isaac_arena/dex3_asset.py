"""Static USD composition for the formal ScaleTrack-body/Dex3 robot asset.

This module is safe to import before Isaac starts.  Its public composer performs
USD authoring only after an application has launched; it never creates a
simulation context or advances physics.
"""
from __future__ import annotations

import hashlib
import os
from pathlib import Path
from typing import Any


DEX3_COMMAND_SUFFIXES = (
    "hand_thumb_0_joint",
    "hand_thumb_1_joint",
    "hand_thumb_2_joint",
    "hand_middle_0_joint",
    "hand_middle_1_joint",
    "hand_index_0_joint",
    "hand_index_1_joint",
)
_OFFICIAL_ROOT = "/g1_sphere_capsule_complex"


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _schemas(prim: Any) -> list[str]:
    value = prim.GetMetadata("apiSchemas")
    return list(value.GetAppliedItems()) if value else []


def _json(value: Any) -> Any:
    """Return a JSON-safe inspection value without requiring native classes."""
    if value is None or isinstance(value, (str, int, float, bool)):
        return value
    if hasattr(value, "path"):
        return str(value.path)
    if isinstance(value, dict):
        return {str(key): _json(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json(item) for item in value]
    return str(value)


def _one_target(relation: Any, label: str) -> Any:
    targets = relation.GetTargets()
    if len(targets) != 1:
        raise ValueError(f"{label} must have exactly one body target, got {targets}")
    return targets[0]


def _joint_frames(joint: Any) -> list[Any]:
    from pxr import Gf

    frames = []
    for index in (0, 1):
        matrix = Gf.Matrix4d(1).SetRotate(Gf.Quatd(getattr(joint, f"GetLocalRot{index}Attr")().Get()))
        matrix.SetTranslateOnly(Gf.Vec3d(getattr(joint, f"GetLocalPos{index}Attr")().Get()))
        frames.append(matrix)
    return frames


def _all_joints(stage: Any) -> dict[str, Any]:
    from pxr import UsdPhysics

    return {prim.GetName(): UsdPhysics.Joint(prim) for prim in stage.Traverse() if prim.IsA(UsdPhysics.Joint)}


def _remap_path(path: Any, mapping: dict[Any, Any]) -> Any:
    if any(path.HasPrefix(target) for target in mapping.values()):
        return path
    for source, target in sorted(mapping.items(), key=lambda item: len(str(item[0])), reverse=True):
        if path.HasPrefix(source):
            return path.ReplacePrefix(source, target)
    raise ValueError(f"unmapped Dex3 donor dependency: {path}")


def _material_closure(stage: Any, selected: set[Any], external: set[Any]) -> set[Any]:
    """Permit only selected hand branches plus their required material closure."""
    from pxr import Usd, UsdShade

    closure, pending = set(selected), list(selected)
    while pending:
        path = pending.pop()
        for prim in Usd.PrimRange(stage.GetPrimAtPath(path)):
            targets = [target for relation in prim.GetRelationships() for target in relation.GetTargets()]
            targets += [target for attribute in prim.GetAttributes() for target in attribute.GetConnections()]
            for target in targets:
                if target in external or any(target.HasPrefix(item) for item in closure):
                    continue
                material = stage.GetPrimAtPath(target.GetPrimPath())
                while material and not material.IsPseudoRoot() and not material.IsA(UsdShade.Material):
                    material = material.GetParent()
                if not material or not material.IsA(UsdShade.Material):
                    raise ValueError(f"Dex3 dependency is outside hand/material closure: {target}")
                closure.add(material.GetPath())
                pending.append(material.GetPath())
    return closure


def _assert_same_properties(source: Any, target: Any, *, ignore: tuple[str, ...] = ()) -> None:
    if not target or source.GetTypeName() != target.GetTypeName() or _schemas(source) != _schemas(target):
        raise ValueError(f"USD type/schema changed at {source.GetPath()}")
    for attribute in source.GetAttributes():
        if attribute.GetName() in ignore:
            continue
        other = target.GetAttribute(attribute.GetName())
        if not other or attribute.Get() != other.Get():
            raise ValueError(f"source property changed: {attribute.GetPath()}")


def _discover_dex3(stage: Any) -> dict[str, dict[str, Any]]:
    """Require two separately mounted seven-DoF Dex3 hand branches."""
    from pxr import UsdPhysics

    if not stage.GetDefaultPrim() or not stage.GetDefaultPrim().GetPath():
        raise ValueError("Dex3 donor has no default prim")
    joints = _all_joints(stage)
    hands: dict[str, dict[str, Any]] = {}
    for side in ("left", "right"):
        names = tuple(f"{side}_{suffix}" for suffix in DEX3_COMMAND_SUFFIXES)
        missing = [name for name in names if name not in joints]
        if missing:
            raise ValueError(f"{side} donor is not Dex3; missing exact command joints {missing}")
        if any(not joints[name].GetPrim().IsA(UsdPhysics.RevoluteJoint) for name in names):
            raise ValueError(f"{side} Dex3 command branch contains a non-revolute joint")
        joint_paths = {joints[name].GetPrim().GetPath() for name in names}
        parents = {_one_target(joints[name].GetBody0Rel(), f"{name}.body0") for name in names}
        children = {_one_target(joints[name].GetBody1Rel(), f"{name}.body1") for name in names}
        mounts = []
        for joint in joints.values():
            prim = joint.GetPrim()
            if not prim.IsA(UsdPhysics.FixedJoint):
                continue
            try:
                wrist = _one_target(joint.GetBody0Rel(), f"{prim.GetName()}.body0")
                palm = _one_target(joint.GetBody1Rel(), f"{prim.GetName()}.body1")
            except ValueError:
                continue
            if palm in parents and "wrist" in wrist.name:
                mounts.append((prim.GetPath(), wrist, palm))
        if len(mounts) != 1:
            raise ValueError(f"{side} requires one fixed wrist-to-palm mount, found {len(mounts)}")
        mount, wrist, palm = mounts[0]
        if palm == wrist:
            raise ValueError(f"{side} palm is merged with the wrist")
        children_by_parent: dict[Any, list[Any]] = {}
        for name in names:
            parent = _one_target(joints[name].GetBody0Rel(), f"{name}.body0")
            child = _one_target(joints[name].GetBody1Rel(), f"{name}.body1")
            children_by_parent.setdefault(parent, []).append(child)
        links, pending = {palm}, [palm]
        while pending:
            parent = pending.pop()
            for child in children_by_parent.get(parent, []):
                if child not in links:
                    links.add(child)
                    pending.append(child)
        if parents - links or children - links:
            raise ValueError(f"{side} command joints are not one palm-connected Dex3 tree")
        for joint in joints.values():
            prim = joint.GetPrim()
            if prim.IsA(UsdPhysics.RevoluteJoint) and _one_target(joint.GetBody0Rel(), f"{prim.GetName()}.body0") in links:
                if prim.GetPath() not in joint_paths:
                    raise ValueError(f"{side} branch contains unexpected revolute joint {prim.GetPath()}")
        if any(not path.name.startswith(f"{side}_hand_") for path in links):
            raise ValueError(f"{side} branch includes non-hand links: {sorted(map(str, links))}")
        hands[side] = {"joint_names": names, "joint_paths": joint_paths, "link_paths": links,
                       "mount": mount, "wrist": wrist, "palm": palm}
    if hands["left"]["link_paths"] & hands["right"]["link_paths"]:
        raise ValueError("Dex3 left/right branches overlap")
    return hands


def _prim_details(stage: Any, path: Any) -> dict[str, Any]:
    from pxr import Usd, UsdGeom, UsdPhysics

    prim = stage.GetPrimAtPath(path)
    descendants = list(Usd.PrimRange(prim, Usd.TraverseInstanceProxies()))
    return {
        "path": str(path), "type": prim.GetTypeName(), "schemas": _schemas(prim),
        "attributes": {a.GetName(): _json(a.Get()) for a in prim.GetAuthoredAttributes()},
        "relationships": {r.GetName(): [str(t) for t in r.GetTargets()] for r in prim.GetRelationships()},
        "collision_shapes": sum(item.HasAPI(UsdPhysics.CollisionAPI) for item in descendants),
        "mesh_count": sum(item.IsA(UsdGeom.Mesh) for item in descendants),
    }


def _inspect_sources(official_path: Path, donor_path: Path) -> tuple[Any, Any, dict[str, dict[str, Any]], dict[str, Any]]:
    from pxr import Sdf, Usd, UsdPhysics

    official = Usd.Stage.Open(str(official_path))
    donor = Usd.Stage.Open(Sdf.Layer.FindOrOpen(str(donor_path)), Sdf.Layer.CreateAnonymous())
    if not official or not donor:
        raise RuntimeError("could not open official ScaleTrack body or Dex3 donor")
    if str(official.GetDefaultPrim().GetPath()) != _OFFICIAL_ROOT:
        raise ValueError(f"unexpected official default prim: {official.GetDefaultPrim().GetPath()}")
    body_joints = [prim.GetName() for prim in official.Traverse() if prim.IsA(UsdPhysics.RevoluteJoint)]
    if len(body_joints) != 29:
        raise ValueError(f"official body must contain exactly 29 revolutes, got {len(body_joints)}")
    topology = _discover_dex3(donor)
    report: dict[str, Any] = {"official_default_prim": _OFFICIAL_ROOT,
                              "official_body_joint_names": sorted(body_joints), "hands": {}}
    for side, hand in topology.items():
        report["hands"][side] = {
            "palm_link": hand["palm"].name, "wrist_link": hand["wrist"].name,
            "joint_names": list(hand["joint_names"]), "link_names": sorted(path.name for path in hand["link_paths"]),
            "mount": _prim_details(donor, hand["mount"]),
            "links": [_prim_details(donor, path) for path in sorted(hand["link_paths"], key=str)],
            "joints": [_prim_details(donor, path) for path in sorted(hand["joint_paths"], key=str)],
        }
    return official, donor, topology, report


def _validate(stage: Any, official: Any, donor: Any, topology: dict[str, dict[str, Any]], mapping: dict[Any, Any], disabled: list[Any]) -> None:
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

    root = stage.GetDefaultPrim().GetPath()
    prims = list(Usd.PrimRange(stage.GetDefaultPrim(), Usd.TraverseInstanceProxies()))
    if [prim.GetPath() for prim in stage.GetPseudoRoot().GetChildren()] != [root]:
        raise ValueError("composed asset has unrelated stage roots")
    if sum(prim.HasAPI(UsdPhysics.ArticulationRootAPI) for prim in prims) != 1:
        raise ValueError("composed asset must have exactly one articulation")
    if sum(prim.IsA(UsdPhysics.RevoluteJoint) for prim in prims) != 43:
        raise ValueError("composed asset must expose 29 body + 14 Dex3 revolutes")
    if sum(prim.HasAPI(UsdPhysics.RigidBodyAPI) for prim in prims) != 46:
        raise ValueError("composed asset must expose 46 rigid bodies")
    for path in disabled:
        if stage.GetPrimAtPath(path).IsActive():
            raise ValueError(f"replaced official wrist half-sphere remains active: {path}")
    for source in Usd.PrimRange(official.GetDefaultPrim(), Usd.TraverseInstanceProxies()):
        if any(source.GetPath().HasPrefix(path) for path in disabled):
            continue
        target = stage.GetPrimAtPath(source.GetPath())
        _assert_same_properties(source, target)
        for relation in source.GetRelationships():
            if relation.GetName() not in ("isaac:physics:robotLinks", "isaac:physics:robotJoints"):
                if relation.GetTargets() != target.GetRelationship(relation.GetName()).GetTargets():
                    raise ValueError(f"official relationship changed: {relation.GetPath()}")
    for side, hand in topology.items():
        copied_names = {stage.GetPrimAtPath(mapping[path]).GetName() for path in hand["joint_paths"]}
        if copied_names != set(hand["joint_names"]):
            raise ValueError(f"{side} does not retain the exact seven Dex3 command joints")
        for path in hand["link_paths"] | hand["joint_paths"] | {hand["mount"]}:
            source_root, target_root = donor.GetPrimAtPath(path), stage.GetPrimAtPath(mapping[path])
            for source in Usd.PrimRange(source_root, Usd.TraverseInstanceProxies()):
                target = stage.GetPrimAtPath(source.GetPath().ReplacePrefix(path, mapping[path]))
                ignored = tuple(a.GetName() for a in source.GetAttributes() if a.GetName().startswith("xformOp")) if source.GetPath() == path and path in hand["link_paths"] else ()
                _assert_same_properties(source, target, ignore=ignored)
                for relation in source.GetRelationships():
                    expected = [_remap_path(value, mapping) for value in relation.GetTargets()]
                    if target.GetRelationship(relation.GetName()).GetTargets() != expected:
                        raise ValueError(f"copied relationship mismatch: {relation.GetPath()}")
        mount = UsdPhysics.Joint(stage.GetPrimAtPath(mapping[hand["mount"]]))
        cache = UsdGeom.XformCache()
        frames = [_joint_frames(mount)[index] * cache.GetLocalToWorldTransform(stage.GetPrimAtPath(
            _one_target(getattr(mount, f"GetBody{index}Rel")(), "copied mount"))) for index in (0, 1)]
        if not Gf.IsClose(frames[0], frames[1], 2e-6):
            raise ValueError(f"{side} Dex3 mount frames do not coincide")
    for side in ("left", "right"):
        foot = stage.GetPrimAtPath(root.AppendPath(f"pelvis/{side}_ankle_roll_link/collisions"))
        shapes = [prim for prim in Usd.PrimRange(foot, Usd.TraverseInstanceProxies()) if prim.HasAPI(UsdPhysics.CollisionAPI)]
        if len(shapes) != 7 or any(not prim.IsA(UsdGeom.Capsule) or abs(UsdGeom.Capsule(prim).GetRadiusAttr().Get() - .01) > 1e-9 or not UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get() for prim in shapes):
            raise ValueError(f"{side} official seven .01m foot capsules were not retained")
        ankle = stage.GetPrimAtPath(root.AppendPath(f"pelvis/{side}_ankle_pitch_link/collisions"))
        if any(prim.HasAPI(UsdPhysics.CollisionAPI) for prim in Usd.PrimRange(ankle, Usd.TraverseInstanceProxies())):
            raise ValueError(f"{side} gained an ankle-pitch collision shape")
    for prim in prims:
        targets = [target for relation in prim.GetRelationships() for target in relation.GetTargets()]
        targets += [target for attribute in prim.GetAttributes() for target in attribute.GetConnections()]
        if any(not target.HasPrefix(root) or not stage.GetObjectAtPath(target) for target in targets):
            raise ValueError(f"unresolved/outside robot dependency from {prim.GetPath()}")
        for attribute in prim.GetAttributes():
            if attribute.GetTypeName() == Sdf.ValueTypeNames.Asset:
                asset = attribute.Get()
                if asset and asset.path and asset.path != "OmniPBR.mdl" and not asset.resolvedPath:
                    raise ValueError(f"unresolved robot asset: {attribute.GetPath()} = {asset.path}")


def _published_summary(stage: Any) -> dict[str, Any]:
    from pxr import Usd, UsdPhysics

    root = stage.GetDefaultPrim()
    prims = list(Usd.PrimRange(root, Usd.TraverseInstanceProxies()))
    return {"default_prim": str(root.GetPath()),
            "articulation_roots": [str(p.GetPath()) for p in prims if p.HasAPI(UsdPhysics.ArticulationRootAPI)],
            "revolute_joint_count": sum(p.IsA(UsdPhysics.RevoluteJoint) for p in prims),
            "rigid_body_count": sum(p.HasAPI(UsdPhysics.RigidBodyAPI) for p in prims),
            "collision_shape_count": sum(p.HasAPI(UsdPhysics.CollisionAPI) for p in prims)}


def compose_scaletrack_dex3_after_app_launch(
    official_usd: str | Path, donor_usd: str | Path, output_usd: str | Path
) -> tuple[Path, dict[str, Any]]:
    """Compose the official ScaleTrack body with source-exact Dex3 branches.

    Call only after AppLauncher has started.  The sources remain read-only; the
    new output must not already exist.  This performs static USD validation and
    does not initialize a physics scene or step simulation.
    """
    from pxr import Sdf, Usd, UsdGeom

    official_path, donor_path, output = (Path(path).resolve() for path in (official_usd, donor_usd, output_usd))
    if output.exists():
        raise FileExistsError(f"refusing to overwrite formal Dex3 asset: {output}")
    if not official_path.is_file() or not donor_path.is_file():
        raise FileNotFoundError(f"missing source USD: official={official_path}, donor={donor_path}")
    official, donor, topology, inspection = _inspect_sources(official_path, donor_path)
    root = official.GetDefaultPrim().GetPath()
    links = set().union(*(hand["link_paths"] for hand in topology.values()))
    joints = set().union(*(hand["joint_paths"] | {hand["mount"]} for hand in topology.values()))

    donor.SetEditTarget(donor.GetSessionLayer())
    while instances := [prim for path in links for prim in Usd.PrimRange(donor.GetPrimAtPath(path)) if prim.IsInstance()]:
        for prim in instances:
            prim.SetInstanceable(False)
    flattened = Usd.Stage.Open(donor.Flatten())
    for path in links | joints:
        for source in Usd.PrimRange(donor.GetPrimAtPath(path)):
            schemas = source.GetMetadata("apiSchemas")
            if schemas:
                flattened.GetPrimAtPath(source.GetPath()).SetMetadata("apiSchemas", schemas)

    mapping = {path: root.AppendPath(f"pelvis/{path.name}") for path in links}
    mapping.update({path: root.AppendPath(f"joints/{path.name}") for path in joints})
    wrists = {hand["wrist"] for hand in topology.values()}
    mapping.update({path: root.AppendPath(f"pelvis/{path.name}") for path in wrists})
    selected = _material_closure(flattened, links | joints, wrists)
    for path in selected - links - joints:
        mapping[path] = root.AppendPath("Dex3Looks").AppendPath(path.MakeRelativePath(Sdf.Path.absoluteRootPath))

    stage = Usd.Stage.CreateInMemory()
    target_root = stage.DefinePrim(root, "Xform")
    stage.SetDefaultPrim(target_root)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    target_root.GetReferences().AddReference(str(official_path), root)
    for name, choice in (("Physics", "PhysX"), ("Sensor", "Sensors")):
        if not target_root.GetVariantSet(name).SetVariantSelection(choice):
            raise ValueError(f"official variant is missing: {name}")
    disabled = []
    for side in ("left", "right"):
        for kind in ("visuals", "collisions"):
            parent = stage.GetPrimAtPath(root.AppendPath(f"pelvis/{side}_wrist_yaw_link/{kind}"))
            if not parent:
                raise ValueError(f"official wrist appendage parent missing: {side}/{kind}")
            parent.SetInstanceable(False)
            sphere = stage.GetPrimAtPath(parent.GetPath().AppendChild("half_sphere"))
            if not sphere:
                raise ValueError(f"official wrist half-sphere missing: {side}/{kind}")
            sphere.SetActive(False)
            disabled.append(sphere.GetPath())
    for source in sorted(selected, key=str):
        target = mapping[source]
        Sdf.CreatePrimInLayer(stage.GetRootLayer(), target.GetParentPath())
        if not Sdf.CopySpec(flattened.GetRootLayer(), source, stage.GetRootLayer(), target):
            raise RuntimeError(f"failed copying Dex3 subtree: {source}")
    for source in selected:
        for prim in Usd.PrimRange(stage.GetPrimAtPath(mapping[source])):
            for relation in prim.GetRelationships():
                if relation.GetTargets():
                    relation.SetTargets([_remap_path(path, mapping) for path in relation.GetTargets()])
            for attribute in prim.GetAttributes():
                if attribute.GetConnections():
                    attribute.SetConnections([_remap_path(path, mapping) for path in attribute.GetConnections()])

    source_cache, target_cache = UsdGeom.XformCache(), UsdGeom.XformCache()
    pelvis_world = target_cache.GetLocalToWorldTransform(stage.GetPrimAtPath(root.AppendChild("pelvis")))
    for hand in topology.values():
        donor_palm = source_cache.GetLocalToWorldTransform(flattened.GetPrimAtPath(hand["palm"]))
        target_wrist = target_cache.GetLocalToWorldTransform(stage.GetPrimAtPath(mapping[hand["wrist"]]))
        from pxr import UsdPhysics
        local0, local1 = _joint_frames(UsdPhysics.Joint(flattened.GetPrimAtPath(hand["mount"])))
        target_palm = local1.GetInverse() * local0 * target_wrist
        for path in hand["link_paths"]:
            world = source_cache.GetLocalToWorldTransform(flattened.GetPrimAtPath(path)) * donor_palm.GetInverse() * target_palm
            xform = UsdGeom.Xformable(stage.GetPrimAtPath(mapping[path]))
            xform.ClearXformOpOrder()
            xform.AddTransformOp(opSuffix="dex3_graft").Set(world * pelvis_world.GetInverse())
    container = stage.GetPrimAtPath(root.AppendChild("pelvis"))
    for name, paths in (("isaac:physics:robotLinks", links), ("isaac:physics:robotJoints", joints)):
        relation = container.GetRelationship(name)
        if relation:
            relation.SetTargets(relation.GetTargets() + sorted(mapping[path] for path in paths))

    _validate(stage, official, flattened, topology, mapping, disabled)
    stage.GetRootLayer().customLayerData = {
        "body_source": str(official_path), "body_source_sha256": _sha256(official_path),
        "hand_source": str(donor_path), "hand_source_sha256": _sha256(donor_path),
        "mass_semantics": "official ScaleTrack body/wrist inertias plus source-exact Dex3 branches; not an exact hand-mass substitution",
        "physics_executed": False,
    }
    published = Sdf.Layer.CreateAnonymous("scaletrack_dex3_publish.usda")
    published.ImportFromString(stage.GetRootLayer().ExportToString())
    published.GetPrimAtPath(root).referenceList.explicitItems = [Sdf.Reference(os.path.relpath(official_path, output.parent), root)]
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("x", encoding="utf-8") as stream:
        stream.write(published.ExportToString())
    reopened = Usd.Stage.Open(str(output))
    if not reopened:
        raise RuntimeError("published formal Dex3 asset could not be reopened")
    _validate(reopened, official, flattened, topology, mapping, disabled)
    inspection["source_provenance"] = {"official_usd": str(official_path), "official_sha256": _sha256(official_path),
                                        "dex3_donor_usd": str(donor_path), "dex3_donor_sha256": _sha256(donor_path)}
    inspection["published_asset"] = _published_summary(reopened)
    return output, inspection
