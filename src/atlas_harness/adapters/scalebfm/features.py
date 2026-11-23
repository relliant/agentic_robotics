"""ScaleBFM training-feature reconstruction and XML forward kinematics."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import xml.etree.ElementTree as ET

import torch
from torch import Tensor


def normalize_quaternion(q: Tensor, *, name: str) -> Tensor:
    if q.shape[-1] != 4:
        raise ValueError(f"{name} must end in four wxyz components, got {tuple(q.shape)}")
    norm = torch.linalg.vector_norm(q, dim=-1, keepdim=True)
    if torch.any(norm <= 1.0e-8):
        raise ValueError(f"{name} contains a zero quaternion")
    return q / norm


def quat_conjugate(q: Tensor) -> Tensor:
    return torch.cat((q[..., :1], -q[..., 1:]), dim=-1)


def quat_mul(a: Tensor, b: Tensor) -> Tensor:
    aw, ax, ay, az = a.unbind(-1)
    bw, bx, by, bz = b.unbind(-1)
    return torch.stack(
        (
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ),
        dim=-1,
    )


def quat_apply(q: Tensor, v: Tensor) -> Tensor:
    q_vec = q[..., 1:]
    uv = torch.linalg.cross(q_vec, v, dim=-1)
    uuv = torch.linalg.cross(q_vec, uv, dim=-1)
    return v + 2.0 * (q[..., :1] * uv + uuv)


def quat_apply_inverse(q: Tensor, v: Tensor) -> Tensor:
    return quat_apply(quat_conjugate(q), v)


@dataclass(frozen=True)
class KinematicTree:
    body_names: tuple[str, ...]
    joint_names_xml: tuple[str, ...]
    parent_indices: Tensor
    local_translation: Tensor
    local_rotation: Tensor
    joint_axis: Tensor
    actor_to_xml_joint_indices: Tensor
    selected_body_indices: Tensor

    @classmethod
    def from_xml(
        cls,
        xml_path: str | Path,
        actor_joint_names: tuple[str, ...],
        selected_body_names: tuple[str, ...],
        *,
        device: torch.device,
        dtype: torch.dtype,
    ) -> "KinematicTree":
        root = ET.parse(Path(xml_path)).getroot()
        worldbody = root.find("worldbody")
        xml_root = None if worldbody is None else worldbody.find("body")
        if xml_root is None:
            raise ValueError(f"ScaleBFM robot XML has no worldbody/body: {xml_path}")

        body_names: list[str] = []
        parents: list[int] = []
        translations: list[list[float]] = []
        rotations: list[list[float]] = []
        axes: list[list[float]] = []
        joint_names: list[str] = []

        def vector(node: ET.Element, key: str, default: str) -> list[float]:
            return [float(x) for x in node.attrib.get(key, default).split()]

        def visit(node: ET.Element, parent: int) -> None:
            index = len(body_names)
            name = node.attrib.get("name")
            if not name:
                raise ValueError("Every ScaleBFM XML body must have a name")
            body_names.append(name)
            parents.append(parent)
            if index:
                joints = node.findall("joint")
                if len(joints) != 1 or not joints[0].attrib.get("name"):
                    raise ValueError(f"Body {name!r} must contain exactly one named joint")
                joint_names.append(joints[0].attrib["name"])
                axes.append(vector(joints[0], "axis", "0 0 0"))
                translations.append(vector(node, "pos", "0 0 0"))
                rotations.append(vector(node, "quat", "1 0 0 0"))
            for child in node.findall("body"):
                visit(child, index)

        visit(xml_root, -1)
        if set(joint_names) != set(actor_joint_names):
            missing = sorted(set(actor_joint_names) - set(joint_names))
            extra = sorted(set(joint_names) - set(actor_joint_names))
            raise ValueError(f"XML/body29 joint mismatch; missing={missing}, extra={extra}")
        missing_bodies = [name for name in selected_body_names if name not in body_names]
        if missing_bodies:
            raise ValueError(f"Selected bodies absent from XML: {missing_bodies}")

        local_rotation = normalize_quaternion(
            torch.tensor(rotations, device=device, dtype=dtype), name="XML local rotations"
        )
        return cls(
            tuple(body_names),
            tuple(joint_names),
            torch.tensor(parents, device=device, dtype=torch.long),
            torch.tensor(translations, device=device, dtype=dtype),
            local_rotation,
            torch.tensor(axes, device=device, dtype=dtype),
            torch.tensor([actor_joint_names.index(n) for n in joint_names], device=device),
            torch.tensor([body_names.index(n) for n in selected_body_names], device=device),
        )

    def selected_fk(self, joint_pos: Tensor) -> tuple[Tensor, Tensor]:
        """Return selected body poses relative to pelvis for arbitrary batch size."""
        angles = joint_pos.index_select(-1, self.actor_to_xml_joint_indices) * 0.5
        joint_q = torch.cat(
            (torch.cos(angles).unsqueeze(-1), self.joint_axis * torch.sin(angles).unsqueeze(-1)), -1
        )
        batch = joint_pos.shape[0]
        positions = [joint_pos.new_zeros(batch, 3)]
        identity = joint_pos.new_zeros(batch, 4)
        identity[:, 0] = 1.0
        rotations = [identity]
        for index in range(1, self.parent_indices.numel()):
            parent = int(self.parent_indices[index])
            parent_q = rotations[parent]
            local_translation = self.local_translation[index - 1].expand(batch, -1)
            positions.append(positions[parent] + quat_apply(parent_q, local_translation))
            rotations.append(
                quat_mul(parent_q, quat_mul(self.local_rotation[index - 1], joint_q[:, index - 1]))
            )
        body_pos = torch.stack(positions, 1).index_select(1, self.selected_body_indices)
        body_quat = normalize_quaternion(
            torch.stack(rotations, 1).index_select(1, self.selected_body_indices), name="FK rotations"
        )
        return body_pos, body_quat


def build_mode_mappings(mode_vectors: Tensor, feature_dims: tuple[int, ...]) -> Tensor:
    parts = [
        mode_vectors.unsqueeze(-1).expand(-1, -1, width).reshape(mode_vectors.shape[0], -1)
        for width in feature_dims
    ]
    parts.append(torch.ones(mode_vectors.shape[0], 1, device=mode_vectors.device))
    return torch.cat(parts, -1)
