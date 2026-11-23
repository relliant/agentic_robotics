"""Compose the vendored G1 body and articulated BrainCo Revo2 hands.

This tool intentionally performs only deterministic XML/file work.  USD conversion is
provided by ``atlas_harness.adapters.isaac_arena.robot_asset`` and must be called after
Isaac Sim's application has been launched.
"""

from __future__ import annotations

import argparse
import copy
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
G1_URDF = PROJECT_ROOT / "assets/vendor/g1/g1_29dof_rev_1_0.urdf"
REVO_ROOT = PROJECT_ROOT / "assets/vendor/revo2_description"
OUTPUT_ROOT = PROJECT_ROOT / "assets/robots/g1_revo2"
OUTPUT_URDF = OUTPUT_ROOT / "g1_29dof_revo2.urdf"

MOUNTS = {
    "left": {
        "parent": "left_wrist_yaw_link",
        "child": "left_base_link",
        "xyz": "0.0415 0.003 0",
        "rpy": "-1.57079633 0 -1.57079633",
    },
    "right": {
        "parent": "right_wrist_yaw_link",
        "child": "right_base_link",
        "xyz": "0.0415 -0.003 0",
        "rpy": "1.57079633 0 1.57079633",
    },
}


def _require(path: Path) -> None:
    if not path.is_file():
        raise FileNotFoundError(f"required robot source asset is missing: {path}")


def _rewrite_meshes(root: ET.Element, prefix: str) -> None:
    for mesh in root.findall(".//mesh"):
        filename = mesh.get("filename")
        if not filename:
            continue
        if filename.startswith("package://revo2_description/"):
            rel = filename.removeprefix("package://revo2_description/")
            mesh.set("filename", f"revo2_description/{rel}")
        elif not filename.startswith(("/", "package://", "http://", "https://")):
            mesh.set("filename", f"{prefix}/{filename}")


def compose_urdf(output: Path = OUTPUT_URDF) -> Path:
    """Build one floating-base-compatible G1+Revo2 articulation URDF."""
    _require(G1_URDF)
    hand_paths = {
        side: REVO_ROOT / f"urdf/revo2_{side}_hand.urdf" for side in ("left", "right")
    }
    for path in hand_paths.values():
        _require(path)

    robot = ET.parse(G1_URDF).getroot()
    robot.set("name", "g1_29dof_revo2")
    _rewrite_meshes(robot, "g1")

    # Remove exactly the donor's fixed rubber hands.  Their mass and graphics must not
    # survive alongside the articulated Revo2 model.
    removed_links = {"left_rubber_hand", "right_rubber_hand"}
    removed_joints = {"left_hand_palm_joint", "right_hand_palm_joint"}
    for child in list(robot):
        if (child.tag == "link" and child.get("name") in removed_links) or (
            child.tag == "joint" and child.get("name") in removed_joints
        ):
            robot.remove(child)

    for side, hand_path in hand_paths.items():
        hand = ET.parse(hand_path).getroot()
        _rewrite_meshes(hand, "revo2_description")
        for child in list(hand):
            robot.append(copy.deepcopy(child))
        mount = MOUNTS[side]
        joint = ET.Element("joint", name=f"{side}_hand_mount_joint", type="fixed")
        ET.SubElement(joint, "origin", xyz=mount["xyz"], rpy=mount["rpy"])
        ET.SubElement(joint, "parent", link=mount["parent"])
        ET.SubElement(joint, "child", link=mount["child"])
        robot.append(joint)

    output.parent.mkdir(parents=True, exist_ok=True)
    g1_meshes = G1_URDF.parent / "meshes"
    revo_meshes = REVO_ROOT / "meshes"
    if not g1_meshes.is_dir() or not revo_meshes.is_dir():
        raise FileNotFoundError("G1 or Revo2 mesh directory is missing")
    shutil.copytree(g1_meshes, output.parent / "g1/meshes", dirs_exist_ok=True)
    shutil.copytree(revo_meshes, output.parent / "revo2_description/meshes", dirs_exist_ok=True)
    ET.indent(robot, space="  ")
    ET.ElementTree(robot).write(output, encoding="utf-8", xml_declaration=True)
    validate_composition(output)
    return output


def validate_composition(path: Path = OUTPUT_URDF) -> None:
    """Fail on topology, dynamics, mesh, or mimic regressions."""
    _require(path)
    root = ET.parse(path).getroot()
    links = {node.get("name") for node in root.findall("link")}
    joints = {node.get("name"): node for node in root.findall("joint")}
    if links & {"left_rubber_hand", "right_rubber_hand"}:
        raise ValueError("fixed rubber hands remain in composed URDF")
    for side in ("left", "right"):
        if f"{side}_base_link" not in links or f"{side}_hand_mount_joint" not in joints:
            raise ValueError(f"{side} Revo2 hand is not mounted")
        revolute = [j for j in joints.values() if j.get("type") == "revolute" and j.get("name", "").startswith(side)]
        hand_revolute = [j for j in revolute if any(token in j.get("name", "") for token in ("thumb", "index", "middle", "ring", "pinky"))]
        mimic = [j for j in hand_revolute if j.find("mimic") is not None]
        independent = [j for j in hand_revolute if j.find("mimic") is None]
        if len(hand_revolute) != 11 or len(independent) != 6 or len(mimic) != 5:
            raise ValueError(f"{side} hand must have 6 independent + 5 mimic joints")
        for joint in hand_revolute:
            child_name = joint.find("child").get("link")
            link = next(node for node in root.findall("link") if node.get("name") == child_name)
            if link.find("inertial") is None or link.find("collision") is None:
                raise ValueError(f"dynamic hand link lacks inertia/collision: {child_name}")
    for mesh in root.findall(".//mesh"):
        filename = mesh.get("filename", "")
        if filename.startswith("package://") or not (path.parent / filename).is_file():
            raise FileNotFoundError(f"unresolved project-local mesh reference: {filename}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUTPUT_URDF)
    args = parser.parse_args()
    print(compose_urdf(args.output.resolve()))


if __name__ == "__main__":
    main()
