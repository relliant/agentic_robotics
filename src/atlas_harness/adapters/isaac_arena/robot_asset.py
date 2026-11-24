"""Isaac-side conversion and mimic validation for the composed robot asset."""

from __future__ import annotations

from pathlib import Path


def convert_robot_urdf_after_app_launch(
    urdf_path: str | Path,
    usd_path: str | Path,
    *,
    force: bool = False,
) -> Path:
    """Convert URDF after AppLauncher has started Isaac Sim.

    This IsaacLab version forwards ``convert_mimic_joints_to_normal_joints``
    directly to the native ``set_parse_mimic`` option, despite the opposite name.
    Enable parsing: expanded position targets alone do not drive passive followers.
    """
    urdf = Path(urdf_path).resolve()
    usd = Path(usd_path).resolve()
    if not urdf.is_file():
        raise FileNotFoundError(f"composed robot URDF is missing: {urdf}")

    # Deliberately local: importing this module remains safe before Isaac starts.
    from isaaclab.sim.converters import UrdfConverter, UrdfConverterCfg

    cfg = UrdfConverterCfg(
        asset_path=str(urdf),
        usd_dir=str(usd.parent),
        usd_file_name=usd.name,
        force_usd_conversion=force,
        fix_base=False,
        merge_fixed_joints=False,
        convert_mimic_joints_to_normal_joints=True,
        joint_drive=UrdfConverterCfg.JointDriveCfg(
            gains=UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=0.0, damping=0.0),
            target_type="position",
        ),
    )
    result = Path(UrdfConverter(cfg).usd_path).resolve()
    if not result.is_file():
        raise RuntimeError(f"Isaac URDF conversion produced no USD: {result}")
    return result


def _schemas(prim):
    # Metadata also retains native schemas when inspecting without their plugin.
    value = prim.GetMetadata("apiSchemas")
    return list(value.GetAppliedItems()) if value else []


def _is_empty_tip_marker(stage, link_path, joint_path, side):
    """Reject source drift before excluding an explicitly empty fixed marker."""
    from pxr import Usd, UsdGeom, UsdPhysics

    expected = f"{side}_"
    link, joint_prim = stage.GetPrimAtPath(link_path), stage.GetPrimAtPath(joint_path)
    if not link or not joint_prim or not link.GetName().endswith("_tip_link"):
        raise ValueError(f"missing expected empty tip marker: {link_path}")
    if not link.GetName().startswith(expected) or joint_prim.GetName() != link.GetName().removesuffix("_link") + "_joint":
        raise ValueError(f"unexpected tip marker naming: {link_path} / {joint_path}")
    if not joint_prim.IsA(UsdPhysics.FixedJoint):
        raise ValueError(f"tip marker must use fixed joint: {joint_path}")
    joint = UsdPhysics.Joint(joint_prim)
    if joint.GetBody1Rel().GetTargets() != [link_path]:
        raise ValueError(f"tip marker fixed joint must target marker: {joint_path}")
    expected_parent = link_path.GetParentPath().AppendChild(link.GetName().replace("_tip_link", "_distal_link"))
    if joint.GetBody0Rel().GetTargets() != [expected_parent]:
        raise ValueError(f"tip marker must have exactly its distal parent: {joint_path}")
    # The legacy converted USD may carry RigidBody/Mass API and a converter-default
    # diagonal inertia despite the empty URDF marker.  Those APIs are the defect being
    # removed; only real authored mass/COM is evidence that a future donor changed.
    physical = ("physics:mass", "physics:centerOfMass")
    if any(link.GetAttribute(name).HasAuthoredValueOpinion() for name in physical):
        raise ValueError(f"tip marker unexpectedly authors inertial data: {link_path}")
    diagonal = link.GetAttribute("physics:diagonalInertia")
    if diagonal.HasAuthoredValueOpinion():
        import math
        values = tuple(diagonal.Get())
        # USD stores this converter default as float3, not Python float64.
        if len(values) != 3 or any(not math.isclose(v, .0001, rel_tol=0, abs_tol=1e-11)
                                   for v in values):
            raise ValueError(f"tip marker unexpectedly has non-default inertia: {link_path}")
    subtree = Usd.PrimRange(link, Usd.TraverseInstanceProxies())
    if any(p.IsA(UsdGeom.Gprim) or p.HasAPI(UsdPhysics.CollisionAPI) for p in subtree):
        raise ValueError(f"tip marker unexpectedly has geometry or collision API: {link_path}")
    outgoing, incoming = [], []
    for p in stage.Traverse():
        if not p.IsA(UsdPhysics.Joint):
            continue
        candidate = UsdPhysics.Joint(p)
        if link_path in candidate.GetBody0Rel().GetTargets():
            outgoing.append(p)
        if p.GetPath() != joint_path and link_path in candidate.GetBody1Rel().GetTargets():
            incoming.append(p)
    if outgoing:
        raise ValueError(f"tip marker unexpectedly parents physical joints: {link_path}")
    if incoming:
        raise ValueError(f"tip marker has extra incoming physical joint: {link_path}")


def _hand_topology(stage, hand):
    from pxr import UsdPhysics

    root = stage.GetDefaultPrim().GetPath()
    joints = {p.GetPath(): UsdPhysics.Joint(p) for p in stage.Traverse()
              if p.IsA(UsdPhysics.Joint)}
    result = {}
    fingers = ("thumb", "index", "middle", "ring", "pinky")
    for side, config in hand["hands"].items():
        base = root.AppendChild(config["mount"]["child_link"])
        wrist = root.AppendChild(config["mount"]["parent_link"])
        all_links, all_joints = {base}, set()
        while True:
            added = set()
            for path, joint in joints.items():
                parents, children = joint.GetBody0Rel().GetTargets(), joint.GetBody1Rel().GetTargets()
                if len(parents) == len(children) == 1 and parents[0] in all_links:
                    all_joints.add(path)
                    added.add(children[0])
            if added <= all_links:
                break
            all_links.update(added)
        mounts = [path for path, j in joints.items()
                  if j.GetBody0Rel().GetTargets() == [wrist]
                  and j.GetBody1Rel().GetTargets() == [base]]
        if len(mounts) != 1 or not stage.GetPrimAtPath(mounts[0]).IsA(UsdPhysics.FixedJoint):
            raise ValueError(f"{side} hand requires one fixed wrist mount")
        all_joints.add(mounts[0])
        if len(all_links) != 22 or any(not stage.GetPrimAtPath(p) for p in all_links):
            raise ValueError(f"{side} Revo2 donor must contain all 22 hand links")
        if any(not p.name.startswith(side + "_") for p in all_links):
            raise ValueError(f"{side} hand topology includes another robot branch")
        markers = {root.AppendChild(f"{side}_{finger}_tip_link") for finger in fingers}
        marker_joint_names = {f"{side}_{finger}_tip_joint" for finger in fingers}
        marker_joints = {path for path in all_joints if path.name in marker_joint_names}
        if (not markers <= all_links or len(marker_joints) != len(fingers)
                or {path.name for path in marker_joints} != marker_joint_names):
            raise ValueError(f"{side} hand is missing an expected tip marker topology")
        marker_joint_by_name = {path.name: path for path in marker_joints}
        for link in sorted(markers):
            joint = marker_joint_by_name[link.name.removesuffix("_link") + "_joint"]
            _is_empty_tip_marker(stage, link, joint, side)
        links, selected = all_links - markers, all_joints - marker_joints
        if len(links) != 17 or len(selected) != 17:
            raise ValueError(f"{side} marker exclusion must retain 17 links/joints")
        result[side] = (base, wrist, links, selected, mounts[0], markers, marker_joints)
    return result


def _material_closure(stage, selected, external):
    from pxr import Usd, UsdShade

    closure = set(selected)
    pending = list(selected)
    while pending:
        path = pending.pop()
        for prim in Usd.PrimRange(stage.GetPrimAtPath(path)):
            targets = [t for r in prim.GetRelationships() for t in r.GetTargets()]
            targets += [t for a in prim.GetAttributes() for t in a.GetConnections()]
            for target in targets:
                if target in external or any(target.HasPrefix(p) for p in closure):
                    continue
                material = stage.GetPrimAtPath(target.GetPrimPath())
                while material and not material.IsPseudoRoot() and not material.IsA(UsdShade.Material):
                    material = material.GetParent()
                if not material or not material.IsA(UsdShade.Material):
                    raise ValueError(f"hand dependency is outside selected hands/materials: {target}")
                closure.add(material.GetPath())
                pending.append(material.GetPath())
    return closure


def _remap_path(path, mapping):
    # CopySpec already relocates targets contained within each copied subtree.
    if any(path.HasPrefix(target) for target in mapping.values()):
        return path
    for source, target in sorted(mapping.items(), key=lambda item: len(str(item[0])), reverse=True):
        if path.HasPrefix(source):
            return path.ReplacePrefix(source, target)
    raise ValueError(f"unmapped donor dependency: {path}")


def _mount_matrix(mount):
    import math
    from pxr import Gf

    roll, pitch, yaw = mount["rpy_rad"]
    # Gf matrices act on row vectors: local rotation then translation.
    rotation = (Gf.Rotation(Gf.Vec3d(1, 0, 0), math.degrees(roll))
                * Gf.Rotation(Gf.Vec3d(0, 1, 0), math.degrees(pitch))
                * Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(yaw)))
    matrix = Gf.Matrix4d(1).SetRotate(rotation)
    matrix.SetTranslateOnly(Gf.Vec3d(*mount["xyz_m"]))
    return matrix


def _joint_frame(joint, index):
    from pxr import Gf

    quat = getattr(joint, f"GetLocalRot{index}Attr")().Get()
    matrix = Gf.Matrix4d(1).SetRotate(Gf.Quatd(quat))
    matrix.SetTranslateOnly(Gf.Vec3d(getattr(joint, f"GetLocalPos{index}Attr")().Get()))
    return matrix


def _assert_same_properties(source, target, *, ignore=()):
    if not target or source.GetTypeName() != target.GetTypeName() or _schemas(source) != _schemas(target):
        raise ValueError(f"USD type/schema changed at {source.GetPath()}")
    for attr in source.GetAttributes():
        if attr.GetName() in ignore:
            continue
        other = target.GetAttribute(attr.GetName())
        if not other or attr.Get() != other.Get():
            raise ValueError(f"official/donor property changed: {attr.GetPath()}")


def _validate_graft(stage, official, donor, topology, mapping, body, hand):
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

    root = stage.GetDefaultPrim().GetPath()
    prims = list(Usd.PrimRange(stage.GetDefaultPrim(), Usd.TraverseInstanceProxies()))
    if [p.GetPath() for p in stage.GetPseudoRoot().GetChildren()] != [root]:
        raise ValueError("composed robot must not import auxiliary stage roots")
    roots = [p for p in prims if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    if len(roots) != 1:
        raise ValueError("composed robot must have exactly one articulation root")
    disabled = [root.AppendPath(f"pelvis/{side}_wrist_yaw_link/{kind}/half_sphere")
                for side in ("left", "right") for kind in ("visuals", "collisions")]
    for path in disabled:
        prim = stage.GetPrimAtPath(path)
        if not prim or prim.IsActive():
            raise ValueError(f"old wrist half-sphere remains active: {path}")
    for src in Usd.PrimRange(official.GetDefaultPrim(), Usd.TraverseInstanceProxies()):
        if any(src.GetPath().HasPrefix(p) for p in disabled):
            continue
        target = stage.GetPrimAtPath(src.GetPath())
        _assert_same_properties(src, target)
        for rel in src.GetRelationships():
            if rel.GetName() in ("isaac:physics:robotLinks", "isaac:physics:robotJoints"):
                continue
            if rel.GetTargets() != target.GetRelationship(rel.GetName()).GetTargets():
                raise ValueError(f"official relationship changed: {rel.GetPath()}")
    official_joints = {p.GetName() for p in official.Traverse() if p.IsA(UsdPhysics.RevoluteJoint)}
    if official_joints != set(body["joint_names"]) or len(official_joints) != 29:
        raise ValueError("official USD does not match configured body29 names")
    if sum(p.IsA(UsdPhysics.RevoluteJoint) for p in prims) != 51:
        raise ValueError("composed robot must expose 29 + 22 revolute joints")
    for side in ("left", "right"):
        foot = stage.GetPrimAtPath(root.AppendPath(f"pelvis/{side}_ankle_roll_link/collisions"))
        shapes = [p for p in Usd.PrimRange(foot, Usd.TraverseInstanceProxies())
                  if p.HasAPI(UsdPhysics.CollisionAPI)]
        if len(shapes) != 7 or any(not p.IsA(UsdGeom.Capsule)
                                  or abs(UsdGeom.Capsule(p).GetRadiusAttr().Get() - .01) > 1e-9
                                  or not UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get()
                                  for p in shapes):
            raise ValueError(f"{side} official seven-capsule foot was not retained")
        ankle = stage.GetPrimAtPath(root.AppendPath(f"pelvis/{side}_ankle_pitch_link/collisions"))
        if any(p.HasAPI(UsdPhysics.CollisionAPI) for p in Usd.PrimRange(ankle, Usd.TraverseInstanceProxies())):
            raise ValueError("old ankle-pitch collider entered the composed body")
    cache = UsdGeom.XformCache()
    for side, (_, _, links, joints, mount, markers, marker_joints) in topology.items():
        for path in links:
            source = donor.GetPrimAtPath(path)
            target = stage.GetPrimAtPath(mapping[path])
            _assert_same_properties(source, target, ignore=[a.GetName() for a in source.GetAttributes()
                                                          if a.GetName().startswith("xformOp")])
            for kind in ("visuals", "collisions"):
                a, b = source.GetChild(kind), target.GetChild(kind)
                count = lambda p: sum(x.IsA(UsdGeom.Mesh) for x in Usd.PrimRange(p)) if p else 0
                if count(a) != count(b):
                    raise ValueError(f"hand geometry lost at {path}/{kind}")
        for path in joints:
            source, target = donor.GetPrimAtPath(path), stage.GetPrimAtPath(mapping[path])
            _assert_same_properties(source, target,
                                    ignore=("physics:localPos0", "physics:localRot0") if path == mount else ())
            for rel in source.GetRelationships():
                expected = [_remap_path(t, mapping) for t in rel.GetTargets()]
                if target.GetRelationship(rel.GetName()).GetTargets() != expected:
                    raise ValueError(f"hand joint relationship mismatch: {rel.GetPath()}")
        joint = UsdPhysics.Joint(stage.GetPrimAtPath(mapping[mount]))
        frames = [_joint_frame(joint, i) * cache.GetLocalToWorldTransform(
                  stage.GetPrimAtPath(getattr(joint, f"GetBody{i}Rel")().GetTargets()[0])) for i in (0, 1)]
        if not Gf.IsClose(frames[0], frames[1], 2e-6):
            raise ValueError(f"{side} mount joint frames do not coincide")
        active = set(hand["hands"][side]["independent_joint_by_channel"].values())
        followers = {f"{side}_{suffix}" for suffix in hand["mimic"]}
        revolute = {p.name for p in joints if donor.GetPrimAtPath(p).IsA(UsdPhysics.RevoluteJoint)}
        if len(active) != 6 or revolute != active | followers or active & followers:
            raise ValueError(f"{side} hand must have six active and five follower joints")
        for suffix, relation in hand["mimic"].items():
            path = root.AppendPath(f"joints/{side}_{suffix}")
            prim = stage.GetPrimAtPath(path)
            mimic = [s for s in _schemas(prim) if s.startswith("PhysxMimicJointAPI:")]
            if len(mimic) != 1:
                raise ValueError(f"one native mimic is required: {path}")
            prefix = "physxMimicJoint:" + mimic[0].split(":", 1)[1] + ":"
            if any(a.GetName().startswith("drive:") for a in prim.GetAuthoredAttributes()):
                raise ValueError(f"mimic follower must not have a drive: {path}")
            if abs(prim.GetAttribute(prefix + "gearing").Get()
                   + float(relation["multiplier"])) > 1e-6:
                raise ValueError(f"mimic gearing mismatch: {path}")
            if prim.GetAttribute(prefix + "offset").Get() != float(relation["offset"]):
                raise ValueError(f"mimic offset mismatch: {path}")
            expected = [root.AppendPath(f"joints/{side}_{relation['parent']}")]
            if prim.GetRelationship(prefix + "referenceJoint").GetTargets() != expected:
                raise ValueError(f"mimic leader mismatch: {path}")
    excluded_links = {root.AppendPath(f"pelvis/{source_path.name}")
                      for values in topology.values() for source_path in values[5]}
    excluded_joints = {root.AppendPath(f"joints/{source_path.name}")
                       for values in topology.values() for source_path in values[6]}
    for target_path in excluded_links | excluded_joints:
        if stage.GetObjectAtPath(target_path):
            raise ValueError(f"excluded marker leaked into composed stage: {target_path}")
    container = stage.GetPrimAtPath(root.AppendChild("pelvis"))
    for relation_name, excluded in (("isaac:physics:robotLinks", excluded_links),
                                    ("isaac:physics:robotJoints", excluded_joints)):
        relation = container.GetRelationship(relation_name)
        targets = relation.GetTargets() if relation else []
        if excluded & set(targets):
            raise ValueError(f"excluded marker remains in {relation_name}")
    if sum(any(s.startswith("PhysxMimicJointAPI:") for s in _schemas(p)) for p in prims) != 10:
        raise ValueError("composed robot must retain ten native mimic joints")
    for prim in prims:
        targets = [t for r in prim.GetRelationships() for t in r.GetTargets()]
        targets += [t for a in prim.GetAttributes() for t in a.GetConnections()]
        for path in targets:
            if not path.HasPrefix(root) or not stage.GetObjectAtPath(path):
                raise ValueError(f"unresolved/outside robot target: {prim.GetPath()} -> {path}")
        for attr in prim.GetAttributes():
            if attr.GetTypeName() == Sdf.ValueTypeNames.Asset:
                value = attr.Get()
                # OmniPBR is a Kit MDL search-path module, not an asset-resolver file.
                if value and value.path and value.path != "OmniPBR.mdl" and not value.resolvedPath:
                    raise ValueError(f"unresolved asset: {attr.GetPath()} = {value.path}")
    if not stage.GetPrimAtPath(root.AppendPath("pelvis/torso_link")):
        raise ValueError("official torso camera parent is missing")


def compose_scaletrack_revo2_after_app_launch(
    official_usd: str | Path,
    donor_usd: str | Path,
    output_usd: str | Path,
    *,
    body_config: str | Path,
    hand_config: str | Path,
) -> Path:
    """Reference the official body and graft only the donor's native-mimic hands.

    Sources are read-only. All authoring/flattening happens in anonymous layers;
    the checked output is new, never a rewrite of either source robot. Official
    wrist inertia is retained, so Revo2 adds mass rather than replacing a known
    separable fixed-hand mass. This function does not step physics.
    """
    import os
    import yaml
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

    official_path, donor_path, output = (Path(p).resolve() for p in (official_usd, donor_usd, output_usd))
    if output.exists():
        raise FileExistsError(f"refusing to overwrite an existing robot asset: {output}")
    for path in (official_path, donor_path, Path(body_config), Path(hand_config)):
        if not path.is_file():
            raise FileNotFoundError(path)
    body = yaml.safe_load(Path(body_config).read_text(encoding="utf-8"))
    hand = yaml.safe_load(Path(hand_config).read_text(encoding="utf-8"))
    official = Usd.Stage.Open(str(official_path))
    donor = Usd.Stage.Open(Sdf.Layer.FindOrOpen(str(donor_path)), Sdf.Layer.CreateAnonymous())
    donor.SetEditTarget(donor.GetSessionLayer())
    root = official.GetDefaultPrim().GetPath()
    if str(root) != "/g1_sphere_capsule_complex":
        raise ValueError(f"unexpected official robot default prim: {root}")
    topology = _hand_topology(donor, hand)
    links = set().union(*(values[2] for values in topology.values()))
    joints = set().union(*(values[3] for values in topology.values()))
    # Materialize selected geometry only; unrelated donor bodies are never copied.
    while True:
        instances = [p for path in links for p in Usd.PrimRange(donor.GetPrimAtPath(path)) if p.IsInstance()]
        if not instances:
            break
        for prim in instances:
            prim.SetInstanceable(False)
    flat = Usd.Stage.Open(donor.Flatten())
    # Flatten may discard APIs unknown to the inspecting USD plugin registry.
    # Copy the donor's exact schema metadata, including native mimic instances.
    for path in links | joints:
        for source in Usd.PrimRange(donor.GetPrimAtPath(path)):
            schemas = source.GetMetadata("apiSchemas")
            if schemas:
                flat.GetPrimAtPath(source.GetPath()).SetMetadata("apiSchemas", schemas)
    mapping = {path: root.AppendPath(f"pelvis/{path.name}") for path in links}
    mapping.update({path: root.AppendPath(f"joints/{path.name}") for path in joints})
    wrists = {values[1] for values in topology.values()}
    mapping.update({path: root.AppendPath(f"pelvis/{path.name}") for path in wrists})
    selected = _material_closure(flat, links | joints, wrists)
    for path in selected - links - joints:
        mapping[path] = root.AppendPath("Revo2Looks").AppendPath(path.MakeRelativePath(Sdf.Path.absoluteRootPath))

    stage = Usd.Stage.CreateInMemory()
    prim = stage.DefinePrim(root, "Xform")
    stage.SetDefaultPrim(prim)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    prim.GetReferences().AddReference(str(official_path), root)
    for name, choice in (("Physics", "PhysX"), ("Sensor", "Sensors")):
        if not prim.GetVariantSet(name).SetVariantSelection(choice):
            raise ValueError(f"official variant is missing: {name}")
    for side in ("left", "right"):
        for kind in ("visuals", "collisions"):
            parent = root.AppendPath(f"pelvis/{side}_wrist_yaw_link/{kind}")
            stage.GetPrimAtPath(parent).SetInstanceable(False)
            sphere = stage.GetPrimAtPath(parent.AppendChild("half_sphere"))
            if not sphere:
                raise ValueError(f"official wrist appendage missing: {parent}")
            sphere.SetActive(False)
    for path in sorted(selected, key=str):
        target = mapping[path]
        Sdf.CreatePrimInLayer(stage.GetRootLayer(), target.GetParentPath())
        if not Sdf.CopySpec(flat.GetRootLayer(), path, stage.GetRootLayer(), target):
            raise RuntimeError(f"failed copying Revo2 subtree: {path}")
    for path in selected:
        for p in Usd.PrimRange(stage.GetPrimAtPath(mapping[path])):
            for rel in p.GetRelationships():
                if rel.GetTargets():
                    rel.SetTargets([_remap_path(t, mapping) for t in rel.GetTargets()])
            for attr in p.GetAttributes():
                if attr.GetConnections():
                    attr.SetConnections([_remap_path(t, mapping) for t in attr.GetConnections()])

    source_cache, target_cache = UsdGeom.XformCache(), UsdGeom.XformCache()
    parent_world = target_cache.GetLocalToWorldTransform(stage.GetPrimAtPath(root.AppendChild("pelvis")))
    for side, (base, wrist, side_links, _, mount, _, _) in topology.items():
        matrix = _mount_matrix(hand["hands"][side]["mount"])
        new_base = matrix * target_cache.GetLocalToWorldTransform(stage.GetPrimAtPath(mapping[wrist]))
        old_base_inverse = source_cache.GetLocalToWorldTransform(flat.GetPrimAtPath(base)).GetInverse()
        for path in side_links:
            world = source_cache.GetLocalToWorldTransform(flat.GetPrimAtPath(path)) * old_base_inverse * new_base
            xform = UsdGeom.Xformable(stage.GetPrimAtPath(mapping[path]))
            xform.ClearXformOpOrder()
            xform.AddTransformOp().Set(world * parent_world.GetInverse())
        joint = UsdPhysics.Joint(stage.GetPrimAtPath(mapping[mount]))
        local0 = _joint_frame(joint, 1) * matrix
        joint.GetLocalPos0Attr().Set(Gf.Vec3f(local0.ExtractTranslation()))
        joint.GetLocalRot0Attr().Set(Gf.Quatf(local0.ExtractRotationQuat()))
    container = stage.GetPrimAtPath(root.AppendChild("pelvis"))
    for name, paths in (("isaac:physics:robotLinks", links), ("isaac:physics:robotJoints", joints)):
        rel = container.GetRelationship(name)
        if rel:
            rel.SetTargets(rel.GetTargets() + sorted(mapping[p] for p in paths))
    _validate_graft(stage, official, flat, topology, mapping, body, hand)
    stage.GetRootLayer().customLayerData = {
        "body_source": str(official_path), "hand_source": str(donor_path),
        "mass_semantics": "official body inertias plus Revo2; not exact hand mass substitution",
        "physics_executed": False,
    }
    # Make the sole composition reference portable with the project directory.
    published = Sdf.Layer.CreateAnonymous("publish.usda")
    published.ImportFromString(stage.GetRootLayer().ExportToString())
    published.GetPrimAtPath(root).referenceList.explicitItems = [
        Sdf.Reference(os.path.relpath(official_path, output.parent), root)]
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("x", encoding="utf-8") as stream:
        stream.write(published.ExportToString())
    return output
