"""Frozen actor-only ScaleBFM M tracker implemented with upstream Torch modules."""

from __future__ import annotations

import importlib.util
import time
from pathlib import Path
from typing import Any, Mapping

import torch
from torch import Tensor, nn
import yaml

from .features import (
    KinematicTree,
    build_mode_mappings,
    normalize_quaternion,
    quat_apply,
    quat_apply_inverse,
    quat_conjugate,
    quat_mul,
)
from .types import FutureReference, RobotState, TrackerOutput

_REQUIRED_ARCH = {
    "prop_obs_dim": 64,
    "task_obs_dim": 267,
    "action_dim": 29,
    "output_dim": 29,
    "embedding_dim": 256,
    "num_heads": 4,
    "ff_dim": 256,
    "num_layers": 4,
    "reduced_task_dim": None,
    "task_embedder_hidden_dims": [],
}


def _load_yaml(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError(f"Expected mapping in {path}")
    return data


def _resolve(project_root: Path, value: str) -> Path:
    path = Path(value)
    return path if path.is_absolute() else project_root / path


def _load_upstream_classes(source: Path) -> tuple[type[nn.Module], type[nn.Module]]:
    """Load only the side-effect-free upstream model file, without changing sys.path."""
    if not source.is_file():
        raise FileNotFoundError(f"ScaleBFM model source not found: {source}")
    spec = importlib.util.spec_from_file_location("_atlas_scalebfm_humanoid_transformer", source)
    if spec is None or spec.loader is None:
        raise ImportError(f"Cannot load ScaleBFM model source: {source}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.HumanoidTransformer, module.TaskEmbedder


def _name_vector(config: Mapping[str, Any], field: str, names: tuple[str, ...]) -> list[float]:
    values = config.get(field)
    if not isinstance(values, dict):
        raise ValueError(f"Robot config field {field!r} must be a name-keyed mapping")
    missing = [name for name in names if name not in values]
    extra = [name for name in values if name not in names]
    if missing or extra:
        raise ValueError(f"Robot {field} names mismatch; missing={missing}, extra={extra}")
    return [float(values[name]) for name in names]


class ScaleBFMTracker:
    """Stateful three-frame ScaleBFM actor with explicit mode-aware features.

    Call ``reset`` once at episode start. Thereafter each ``act`` call preserves
    oldest-to-newest history. Measured-state buffers and FK use external control
    order; actor proprioception and raw-action recurrence use checkpoint order.
    """

    def __init__(
        self,
        control: Mapping[str, Any],
        robot: Mapping[str, Any],
        *,
        project_root: str | Path,
        device: str | torch.device = "cpu",
        dtype: torch.dtype = torch.float32,
        policy_inference: Mapping[str, Any] | None = None,
    ) -> None:
        self.project_root = Path(project_root).resolve()
        self.device = torch.device(device)
        self.dtype = dtype
        self.joint_names = tuple(str(x) for x in robot["joint_names"])
        self.body_names = tuple(str(x) for x in control["selected_body_names"])
        if len(self.joint_names) != 29 or len(set(self.joint_names)) != 29:
            raise ValueError("ScaleBFM requires 29 unique body joint names")
        if len(self.body_names) != 14 or len(set(self.body_names)) != 14:
            raise ValueError("ScaleBFM requires 14 unique selected body names")
        checkpoint_names = control.get("checkpoint_joint_names")
        if (not isinstance(checkpoint_names, (list, tuple))
                or any(not isinstance(name, str) or not name for name in checkpoint_names)):
            raise ValueError("ScaleBFM requires an explicit checkpoint_joint_names sequence")
        self.checkpoint_joint_names = tuple(checkpoint_names)
        if len(self.checkpoint_joint_names) != 29 or len(set(self.checkpoint_joint_names)) != 29:
            raise ValueError("ScaleBFM requires 29 unique checkpoint joint names")
        if set(self.checkpoint_joint_names) != set(self.joint_names):
            missing = sorted(set(self.joint_names) - set(self.checkpoint_joint_names))
            extra = sorted(set(self.checkpoint_joint_names) - set(self.joint_names))
            raise ValueError(f"Checkpoint/control joint names mismatch; missing={missing}, extra={extra}")

        architecture = dict(control.get("architecture", {}))
        if architecture != _REQUIRED_ARCH:
            raise ValueError(f"ScaleBFM checkpoint must use exact M architecture {_REQUIRED_ARCH}, got {architecture}")
        if int(control["history_size"]) != 3:
            raise ValueError("ScaleBFM M requires history_size=3")
        self.offsets = tuple(int(x) for x in control["future_offsets"])
        if self.offsets != (0, 1, 2, 3, 4, 5):
            raise ValueError("Deployment future_offsets must be exactly [0,1,2,3,4,5]")
        configured_mode = control["mode"]
        if isinstance(configured_mode, bool) or not isinstance(configured_mode, int):
            raise ValueError("ScaleBFM mode must be an integer")
        if configured_mode not in (1, 2, 7):
            raise ValueError("ATLAS ScaleBFM mode must be one of 1, 2, or 7")
        self._mode = configured_mode

        actor_type, embedder_type = _load_upstream_classes(
            _resolve(self.project_root, str(control["model_source"]))
        )
        self.actor = actor_type(
            architecture["prop_obs_dim"],
            architecture["action_dim"],
            architecture["output_dim"],
            embed_dim=architecture["embedding_dim"],
            num_heads=architecture["num_heads"],
            ff_dim=architecture["ff_dim"],
            num_layers=architecture["num_layers"],
        ).to(device=self.device, dtype=self.dtype)
        self.task_embedder = embedder_type(
            architecture["task_obs_dim"],
            architecture["embedding_dim"],
            reduced_task_dim=architecture["reduced_task_dim"],
            hidden_dims=architecture["task_embedder_hidden_dims"],
        ).to(device=self.device, dtype=self.dtype)
        self._verify_live_architecture()
        checkpoint = control.get("checkpoint")
        if not isinstance(checkpoint, str) or not checkpoint.strip():
            raise ValueError(
                "ScaleBFM checkpoint is not configured. Set checkpoint to the official M PyTorch checkpoint; "
                "no untrained fallback is permitted."
            )
        self._load_actor_weights(_resolve(self.project_root, checkpoint))

        self.actor.requires_grad_(False).eval()
        self.task_embedder.requires_grad_(False).eval()
        self.policy_backend = None
        if policy_inference is not None:
            if (not isinstance(policy_inference, Mapping) or set(policy_inference) != {"backend", "engine"}
                    or policy_inference["backend"] != "tensorrt"
                    or not isinstance(policy_inference["engine"], str) or not policy_inference["engine"].strip()):
                raise ValueError("policy_inference requires backend=tensorrt and a nonempty engine path")
            if self.device.type != "cpu" or self.dtype != torch.float32:
                raise ValueError("TensorRT actor requires CPU float32 tracker features")
            from .tensorrt_backend import TensorRTActor
            self.policy_backend = TensorRTActor(self.project_root, policy_inference["engine"],
                                                _resolve(self.project_root, checkpoint))
        self.default_joint_pos = torch.tensor(
            _name_vector(robot, "default_joint_pos", self.joint_names), device=self.device, dtype=self.dtype
        )
        self.action_scale = torch.tensor(
            _name_vector(robot, "action_scale", self.joint_names), device=self.device, dtype=self.dtype
        )
        self._checkpoint_from_control = torch.tensor(
            [self.joint_names.index(name) for name in self.checkpoint_joint_names],
            device=self.device, dtype=torch.long,
        )
        self._control_from_checkpoint = torch.tensor(
            [self.checkpoint_joint_names.index(name) for name in self.joint_names],
            device=self.device, dtype=torch.long,
        )
        self._checkpoint_default_joint_pos = torch.tensor(
            _name_vector(robot, "default_joint_pos", self.checkpoint_joint_names),
            device=self.device, dtype=self.dtype,
        )
        self._checkpoint_action_scale = torch.tensor(
            _name_vector(robot, "action_scale", self.checkpoint_joint_names),
            device=self.device, dtype=self.dtype,
        )
        self.tree = KinematicTree.from_xml(
            _resolve(self.project_root, str(control["robot_xml"])),
            self.joint_names,
            self.body_names,
            device=self.device,
            dtype=self.dtype,
        )
        mode_vectors = torch.tensor(control["mode_vectors"], device=self.device, dtype=self.dtype)
        if mode_vectors.shape != (8, 14) or not torch.equal(mode_vectors[7], torch.ones(14, device=self.device)):
            raise ValueError("mode_vectors must contain eight explicit 14-link rows with whole-body row 7")
        self.mode_vectors = mode_vectors
        self.mode_mappings = build_mode_mappings(
            mode_vectors, tuple(int(x) for x in control["mode_feature_dims"])
        )
        if self.mode_mappings.shape != (8, 253):
            raise ValueError(f"Expected explicit mode mappings [8,253], got {tuple(self.mode_mappings.shape)}")
        self._history: dict[str, Tensor] | None = None
        self.last_actor_inference_ms = None
        self.last_actor_inference_monotonic_s = None

    @classmethod
    def from_files(
        cls,
        control_path: str | Path,
        robot_path: str | Path,
        *,
        project_root: str | Path | None = None,
        device: str | torch.device = "cpu",
        dtype: torch.dtype = torch.float32,
    ) -> "ScaleBFMTracker":
        control_path, robot_path = Path(control_path), Path(robot_path)
        root = Path(project_root) if project_root is not None else control_path.resolve().parents[2]
        return cls(
            _load_yaml(control_path), _load_yaml(robot_path), project_root=root, device=device, dtype=dtype
        )

    @classmethod
    def from_config(
        cls,
        control: Mapping[str, Any],
        robot: Mapping[str, Any],
        *,
        project_root: str | Path,
        device: str | torch.device = "cpu",
        dtype: torch.dtype = torch.float32,
    ) -> "ScaleBFMTracker":
        return cls(control, robot, project_root=project_root, device=device, dtype=dtype)

    def close(self) -> None:
        if self.policy_backend is not None:
            self.policy_backend.close()

    @property
    def mode(self) -> int:
        """The fixed ScaleBFM conditioning mode selected at construction."""
        return self._mode

    def _verify_live_architecture(self) -> None:
        blocks = self.actor.transformer_blocks
        facts = {
            "prop_obs_dim": self.actor.prop_projection.in_features,
            "task_obs_dim": self.task_embedder.task_projection.in_features,
            "action_dim": self.actor.action_projection.in_features,
            "output_dim": self.actor.projection_head.out_features,
            "embedding_dim": self.actor.embed_dim,
            "num_heads": blocks[0].self_attention.num_heads,
            "ff_dim": blocks[0].feed_forward.w.out_features,
            "num_layers": len(blocks),
        }
        for key, expected in _REQUIRED_ARCH.items():
            if key in facts and facts[key] != expected:
                raise RuntimeError(f"Upstream ScaleBFM {key}={facts[key]}, expected {expected}")

    def _load_actor_weights(self, checkpoint_path: Path) -> None:
        if not checkpoint_path.is_file():
            raise FileNotFoundError(
                f"ScaleBFM M checkpoint not found: {checkpoint_path}. No untrained fallback is permitted."
            )
        checkpoint = torch.load(checkpoint_path, map_location=self.device, weights_only=True)
        if not isinstance(checkpoint, dict) or not isinstance(checkpoint.get("model_state_dict"), dict):
            raise ValueError("ScaleBFM checkpoint must contain model_state_dict")
        state = checkpoint["model_state_dict"]
        actor_state = {key.removeprefix("actor."): value for key, value in state.items() if key.startswith("actor.")}
        embedder_state = {
            key.removeprefix("actor_task_embedder."): value
            for key, value in state.items()
            if key.startswith("actor_task_embedder.")
        }
        if not actor_state or not embedder_state:
            raise ValueError("Checkpoint has no actor and/or actor_task_embedder parameters")
        self.actor.load_state_dict(actor_state, strict=True)
        self.task_embedder.load_state_dict(embedder_state, strict=True)

    def _state(self, state: RobotState) -> dict[str, Tensor]:
        if tuple(state.joint_names) != self.joint_names:
            raise ValueError("RobotState joint_names do not exactly match configured body29 order")
        tensors = {
            "root_quat": normalize_quaternion(state.root_quat_wxyz.to(self.device, self.dtype), name="root quaternion"),
            "base_ang_vel": state.base_ang_vel_body.to(self.device, self.dtype),
            "joint_pos": state.joint_pos.to(self.device, self.dtype),
            "joint_vel": state.joint_vel.to(self.device, self.dtype),
        }
        batch = tensors["joint_pos"].shape[0]
        expected = {
            "root_quat": (batch, 4), "base_ang_vel": (batch, 3),
            "joint_pos": (batch, 29), "joint_vel": (batch, 29),
        }
        for key, shape in expected.items():
            if tuple(tensors[key].shape) != shape:
                raise ValueError(f"{key} must have shape {shape}, got {tuple(tensors[key].shape)}")
        if tuple(state.root_pos_world.shape) != (batch, 3):
            raise ValueError(f"root_pos_world must have shape {(batch, 3)}")
        return tensors

    @torch.inference_mode()
    def reference_fk(self, joint_pos, root_pos_world, root_quat_world):
        """Batched reference geometry in configured name order, without actor/history updates."""
        q = torch.as_tensor(joint_pos, device=self.device, dtype=self.dtype)
        p = torch.as_tensor(root_pos_world, device=self.device, dtype=self.dtype)
        r = normalize_quaternion(torch.as_tensor(root_quat_world, device=self.device, dtype=self.dtype),
                                 name="reference root quaternion")
        if (q.ndim != 2 or q.shape[1] != len(self.joint_names)
                or p.shape != (len(q), 3) or r.shape != (len(q), 4)
                or not torch.isfinite(q).all() or not torch.isfinite(p).all()):
            raise ValueError("reference FK requires finite q29/root position/root quaternion batches")
        positions, rotations = self.tree.selected_fk(q)
        root = r[:, None, :].expand(-1, len(self.body_names), -1)
        positions = quat_apply(root, positions) + p[:, None, :]
        rotations = normalize_quaternion(quat_mul(root, rotations), name="reference body quaternions")
        return positions.cpu().numpy(), rotations.cpu().numpy()

    def reset(self, state: RobotState) -> None:
        measured = self._state(state)
        self._history = {key: value.unsqueeze(1).expand(-1, 3, -1).clone() for key, value in measured.items()}
        self._history["raw_action"] = measured["joint_pos"].new_zeros(measured["joint_pos"].shape[0], 3, 29)

    def _append_measured(self, measured: dict[str, Tensor]) -> None:
        assert self._history is not None
        if measured["joint_pos"].shape[0] != self._history["joint_pos"].shape[0]:
            raise ValueError("Tracker batch size cannot change without reset")
        for key, value in measured.items():
            self._history[key] = torch.cat((self._history[key][:, 1:], value.unsqueeze(1)), dim=1)

    @torch.inference_mode()
    def act(self, state: RobotState, reference: FutureReference) -> TrackerOutput:
        if self._history is None:
            raise RuntimeError("Call ScaleBFMTracker.reset(state) before act")
        measured = self._state(state)
        self._append_measured(measured)
        if tuple(reference.body_names) != self.body_names:
            raise ValueError("FutureReference body_names do not exactly match ScaleBFM selected-body order")
        batch = measured["joint_pos"].shape[0]
        target_pos_w = reference.body_pos_world.to(self.device, self.dtype)
        target_quat_w = normalize_quaternion(
            reference.body_quat_wxyz_world.to(self.device, self.dtype), name="future body quaternion"
        )
        if tuple(target_pos_w.shape) != (batch, 6, 14, 3):
            raise ValueError(f"Future body positions must be {(batch, 6, 14, 3)}")
        if tuple(target_quat_w.shape) != (batch, 6, 14, 4):
            raise ValueError(f"Future body quaternions must be {(batch, 6, 14, 4)}")
        root_pos = state.root_pos_world.to(self.device, self.dtype)
        root_quat = measured["root_quat"]
        root_quat_expanded = root_quat[:, None, None, :].expand(-1, 6, 14, -1)
        target_pos = quat_apply_inverse(root_quat_expanded, target_pos_w - root_pos[:, None, None, :])
        target_quat = normalize_quaternion(
            quat_mul(quat_conjugate(root_quat_expanded), target_quat_w), name="pelvis-relative target quaternion"
        )

        gravity = root_quat.new_tensor((0.0, 0.0, -1.0)).view(1, 1, 3).expand(batch, 3, -1)
        prop_obs = torch.cat(
            (
                quat_apply_inverse(self._history["root_quat"], gravity),
                self._history["base_ang_vel"],
                (self._history["joint_pos"] - self.default_joint_pos).index_select(
                    -1, self._checkpoint_from_control
                ),
                self._history["joint_vel"].index_select(-1, self._checkpoint_from_control) * 0.05,
            ), -1,
        )
        current_pos, current_quat = self.tree.selected_fk(self._history["joint_pos"][:, -1])
        relative_pos = target_pos - current_pos[:, None]
        tangent = target_pos.new_tensor((1.0, 0.0, 0.0)).view(1, 1, 1, 3).expand(batch, 6, 14, -1)
        normal = target_pos.new_tensor((0.0, 0.0, 1.0)).view(1, 1, 1, 3).expand(batch, 6, 14, -1)
        target_rot6 = torch.cat((quat_apply(target_quat, tangent), quat_apply(target_quat, normal)), -1)
        relative_quat = normalize_quaternion(
            quat_mul(target_quat, quat_conjugate(current_quat[:, None])), name="relative target quaternion"
        )
        relative_rot6 = torch.cat(
            (quat_apply(relative_quat, tangent), quat_apply(relative_quat, normal)), -1
        )
        offsets = target_pos.new_tensor(self.offsets).view(1, 6, 1).expand(batch, -1, -1)
        task_obs = torch.cat(
            (
                target_pos.flatten(2), relative_pos.flatten(2),
                target_rot6.flatten(2), relative_rot6.flatten(2), offsets,
            ), -1,
        )
        mapping = self.mode_mappings[self.mode].view(1, 1, -1)
        mode_vector = self.mode_vectors[self.mode].view(1, 1, -1).expand(batch, 6, -1)
        task_input = torch.cat((task_obs * mapping, mode_vector), -1)
        inference_start = time.monotonic()
        raw_action = (self.actor(prop_obs, self._history["raw_action"], self.task_embedder(task_input))
                      if self.policy_backend is None else
                      self.policy_backend(prop_obs, self._history["raw_action"], task_input))
        inference_end = time.monotonic()
        # GPU Torch calls are asynchronous; do not introduce synchronization on the control path.
        self.last_actor_inference_ms = ((inference_end - inference_start) * 1000
                                        if self.device.type == "cpu" else None)
        self.last_actor_inference_monotonic_s = inference_end if self.last_actor_inference_ms is not None else None
        q_target = self._checkpoint_default_joint_pos + self._checkpoint_action_scale * raw_action
        # Actor recurrence stays in checkpoint order; only the public outputs return to control order.
        self._history["raw_action"] = torch.cat(
            (self._history["raw_action"][:, 1:], raw_action.unsqueeze(1)), dim=1
        )
        return TrackerOutput(
            raw_action.index_select(-1, self._control_from_checkpoint),
            q_target.index_select(-1, self._control_from_checkpoint),
            self.joint_names,
        )
