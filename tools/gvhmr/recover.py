#!/usr/bin/env python3
"""Run GVHMR's static-camera path and export numeric AY SMPL-X parameters."""
from __future__ import annotations

import argparse
import json
import os
import sys
import tempfile
from pathlib import Path

import numpy as np


def _numeric(value, name: str) -> np.ndarray:
    if hasattr(value, "detach"):
        value = value.detach().cpu().numpy()
    result = np.asarray(value)
    if result.dtype.kind not in "biuf" or not np.isfinite(result).all():
        raise TypeError(f"{name} must be a finite numeric array")
    return result.astype(np.float32, copy=False)


def normalize_global_params(global_params: dict[str, object]) -> tuple[dict[str, np.ndarray], dict[str, object]]:
    """Validate real GVHMR fields, preserving AY roots and reducing shape over time."""
    required = {"global_orient", "body_pose", "transl", "betas"}
    if missing := required.difference(global_params):
        raise KeyError(f"smpl_params_global misses {sorted(missing)}")
    orient = _numeric(global_params["global_orient"], "global_orient")
    body = _numeric(global_params["body_pose"], "body_pose")
    trans = _numeric(global_params["transl"], "transl")
    betas = _numeric(global_params["betas"], "betas")
    if orient.ndim != 2 or orient.shape[1] != 3 or trans.shape != orient.shape:
        raise ValueError("global_orient and transl must both have shape [T, 3]")
    if body.shape != (orient.shape[0], 63):
        raise ValueError("body_pose must have shape [T, 63]")
    if betas.ndim == 1:
        static_betas = betas
        reduction = "none (already static)"
    elif betas.ndim == 2 and betas.shape[0] in (1, orient.shape[0]):
        static_betas = np.median(betas, axis=0).astype(np.float32)
        reduction = "per-coefficient temporal median" if betas.shape[0] > 1 else "removed singleton frame axis"
    else:
        raise ValueError("betas must have shape [B], [1, B], or [T, B]")
    if static_betas.ndim != 1 or not static_betas.size:
        raise ValueError("normalized betas must be a non-empty static vector")
    arrays = {
        "root_orient_ay": orient,
        "pose_body": body,
        "trans_ay": trans,
        "betas": static_betas.astype(np.float32, copy=False),
    }
    details = {"source_betas_shape": list(betas.shape), "betas_reduction": reduction}
    return arrays, details


def _require_fresh(path: Path, description: str) -> None:
    if path.exists() or path.is_symlink():
        raise FileExistsError(f"refusing to reuse existing {description}: {path}")


def _under(path: Path, root: Path) -> bool:
    try:
        path.relative_to(root)
        return True
    except ValueError:
        return False


def _publish(staged: Path, destination: Path) -> None:
    destination.parent.mkdir(parents=True, exist_ok=True)
    try:
        os.link(staged, destination)
    except FileExistsError:
        raise FileExistsError(f"refusing to replace existing output: {destination}") from None
    except OSError as exc:
        raise RuntimeError(f"cannot publish {destination} atomically from project tmp") from exc


def recover(video_30hz: Path, output_root: Path, output_npz: Path, output_json: Path,
            upstream: Path, checkpoint: Path, mapping_json: Path | None = None,
            temp_root: Path | None = None) -> None:
    project = Path(__file__).resolve().parents[2]
    scratch_root = (project / "tmp").resolve()
    project_tmp = (temp_root or scratch_root / "conversions").resolve()
    if not _under(project_tmp, scratch_root):
        raise ValueError("temporary conversions must stay under project tmp")
    video_30hz = video_30hz.resolve(strict=True)
    output_root = output_root.resolve()
    output_npz = output_npz.resolve()
    output_json = output_json.resolve()
    upstream = upstream.resolve(strict=True)
    checkpoint = checkpoint.resolve(strict=True)
    mapping_json = mapping_json.resolve(strict=True) if mapping_json else None
    inputs = {video_30hz, checkpoint, *([mapping_json] if mapping_json else [])}
    outputs = [output_root, output_npz, output_json]
    if (len(set(outputs)) != len(outputs) or inputs.intersection(outputs)
            or _under(output_npz, output_root) or _under(output_json, output_root)
            or _under(output_root, output_npz) or _under(output_root, output_json)):
        raise ValueError("input, work, and output paths must be pairwise distinct and non-nested")
    for path, label in ((output_root, "GVHMR work directory"), (output_npz, "output"), (output_json, "output")):
        _require_fresh(path, label)
    if not _under(output_root, scratch_root):
        raise ValueError(f"GVHMR work directory must be under project tmp: {scratch_root}")
    if not checkpoint.is_file():
        raise FileNotFoundError(f"GVHMR checkpoint is missing: {checkpoint}")
    project_tmp.mkdir(parents=True, exist_ok=True)
    if str(upstream) not in sys.path:
        sys.path.insert(0, str(upstream))

    import hydra
    import torch
    from hydra import compose, initialize_config_module
    from hmr4d.configs import register_store_gvhmr
    from hmr4d.model.gvhmr.gvhmr_pl_demo import DemoPL
    from hmr4d.utils.net_utils import detach_to_cpu
    from tools.demo.demo import load_data_dict, run_preprocess

    if not torch.cuda.is_available():
        raise RuntimeError("GVHMR recovery requires a CUDA GPU")
    previous_cwd = Path.cwd()
    try:
        os.chdir(upstream)
        with initialize_config_module(version_base="1.3", config_module="hmr4d.configs"):
            register_store_gvhmr()
            cfg = compose(config_name="demo", overrides=[
                f"video_name={video_30hz.stem}", f"output_root={output_root}",
                f"ckpt_path={checkpoint}", "static_cam=true", "use_dpvo=false", "verbose=false",
            ])
        Path(cfg.output_dir).mkdir(parents=True, exist_ok=False)
        Path(cfg.preprocess_dir).mkdir(parents=True, exist_ok=False)
        configured_video = Path(cfg.video_path).resolve()
        configured_video.symlink_to(video_30hz)
        run_preprocess(cfg)
        data = load_data_dict(cfg)
        result_path = Path(cfg.paths.hmr4d_results)
        if result_path.exists() or result_path.is_symlink():
            raise FileExistsError(f"refusing cached GVHMR result: {result_path}")
        model: DemoPL = hydra.utils.instantiate(cfg.model, _recursive_=False)
        model.load_pretrained_model(str(checkpoint))
        model = model.eval().cuda()
        with torch.no_grad():
            pred = detach_to_cpu(model.predict(data, static_cam=True))
        torch.save(pred, result_path)
    finally:
        os.chdir(previous_cwd)

    global_params = pred.get("smpl_params_global")
    if not isinstance(global_params, dict):
        raise KeyError("GVHMR result has no smpl_params_global mapping")
    arrays, beta_details = normalize_global_params(global_params)
    frames = arrays["trans_ay"].shape[0]
    with tempfile.TemporaryDirectory(prefix="gvhmr-export-", dir=project_tmp) as directory:
        staged_npz = Path(directory) / "global_smplx.npz"
        staged_json = Path(directory) / "global_smplx.json"
        np.savez_compressed(staged_npz, **arrays)
        metadata = {
            "schema_version": 2, "source": "GVHMR smpl_params_global", "fps": 30.0,
            "frames": frames, "static_camera": True, "npz": str(output_npz),
            "arrays": {key: list(value.shape) for key, value in arrays.items()},
            "source_fields": ["global_orient", "body_pose", "transl", "betas"],
            "coordinate_system": "GVHMR right-handed AY (Y-up), meters/radians",
            "coordinate_transform": "none; licensed SMPL-X retarget stage rotates about shaped pelvis",
            **beta_details,
        }
        if mapping_json:
            metadata["video_mapping_json"] = str(mapping_json)
        staged_json.write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
        _publish(staged_npz, output_npz)
        try:
            _publish(staged_json, output_json)
        except Exception:
            output_npz.unlink(missing_ok=True)
            raise


def main() -> None:
    project = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser()
    parser.add_argument("video_30hz", type=Path)
    parser.add_argument("output_root", type=Path, help="fresh GVHMR work directory under project tmp")
    parser.add_argument("output_npz", type=Path)
    parser.add_argument("output_json", type=Path)
    parser.add_argument("--mapping-json", type=Path)
    parser.add_argument("--upstream", type=Path, default=project / "third_party/GVHMR")
    parser.add_argument("--checkpoint", type=Path, required=True,
                        help="explicit local GVHMR checkpoint path (normally under models/)")
    parser.add_argument("--temp-root", type=Path, default=project / "tmp/conversions")
    args = parser.parse_args()
    recover(args.video_30hz, args.output_root, args.output_npz, args.output_json,
            args.upstream, args.checkpoint, args.mapping_json, args.temp_root)


if __name__ == "__main__":
    main()
