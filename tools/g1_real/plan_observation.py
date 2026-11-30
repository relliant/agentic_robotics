#!/usr/bin/env python3
"""Run one read-only ATLAS planning job on a previously captured RGB-D bundle.

No robot adapter or command publisher is constructed. Credentials are supplied
through the normal exported provider environment, never through this bundle.
"""
from __future__ import annotations

import argparse
import base64
from dataclasses import asdict
from functools import partial
import json
import os
from pathlib import Path
import shlex
import subprocess
import time

import numpy as np
from PIL import Image

from atlas_harness.app.composition import project_root, read_config
from atlas_harness.app.model_worker import _pose_mapping
from atlas_harness.app.runtime import _model_handler_factory
from atlas_harness.app.sam3_tool import create_sam3_tool
from atlas_harness.app.task_compilation import compile_demonstration
from atlas_harness.app.vlm_provider import create_model_client, load_vlm_config
from atlas_harness.app.workers import BackgroundWorker, WorkTag
from atlas_harness.core.grounding import RgbdFrame
from atlas_harness.core.model_decision import DecisionContext, FrameSource, parse_decision
from atlas_harness.storage.tasks import load_task_package


class LocalFrameSam3:
    """Mark legacy world-labelled tool geometry with its actual local frame."""
    def __init__(self, root, config, capture_id, projection_command=None):
        self.tool = create_sam3_tool(project_root=root, config_path=config)
        self.capture_id = capture_id
        self.projection_command = projection_command

    def __call__(self, frame, phrase):
        if self.projection_command:
            segmentation = self.tool._get_segmenter().segment(frame, phrase)
            masks = np.asarray(segmentation.masks, dtype=bool)
            if masks.ndim == 4 and masks.shape[1] == 1:
                masks = masks[:, 0]
            if masks.ndim != 3 or masks.shape[1:] != frame.rgb.shape[:2]:
                raise ValueError('SAM3 masks do not match the capture')
            request = {'capture_id': self.capture_id, 'frame_id': frame.frame_id,
                       'episode_id': frame.episode_id, 'spec_version': frame.spec_version,
                       'phrase': phrase, 'masks_shape': list(masks.shape),
                       'masks_packbits_base64': base64.b64encode(np.packbits(masks.reshape(-1)).tobytes()).decode('ascii'),
                       'scores': np.asarray(segmentation.scores).tolist(),
                       'boxes': np.asarray(segmentation.boxes).tolist()}
            process = subprocess.run(shlex.split(self.projection_command), input=json.dumps(request),
                                     text=True, capture_output=True, check=True)
            result = json.loads(process.stdout)
            if any(result.get(key) != request[key] for key in
                   ('capture_id', 'frame_id', 'episode_id', 'spec_version', 'phrase')):
                raise ValueError('board projection identity mismatch')
        else:
            result = self.tool(frame, phrase)
            result['depth_note'] = 'Depth is retained on the board; geometry was not projected.'
        result['geometry_frame'] = 'observation_local_gravity_aligned_z_up_m'
        result['frame_note'] = ('Legacy fields named world refer to the observation-local frame; '
                                'global position, global heading and ground origin are unknown.')
        return result

    def close(self):
        self.tool.close()


def load_capture(folder):
    folder = Path(folder)
    metadata = json.loads((folder / 'observation.json').read_text())
    for field in ('capture_id', 'host_boot_id', 'coordinate_frame', 'clock_provenance',
                  'calibration', 'timing_skew_s', 'depth', 'camera_metadata'):
        if not metadata.get(field):
            raise ValueError(f'capture is missing required provenance: {field}')
    # Validate frame identity and the original nonnegative capture clock before
    # any compiler/provider request. The bundle declares its depth registration.
    FrameSource(metadata['frame_id'], metadata['timestamp_s'], DecisionContext(0, 0, 1))
    camera = metadata['camera_metadata']
    if (camera.get('host_boot_id') != metadata['host_boot_id']
            or camera.get('frame_number') != metadata['frame_id']
            or not camera.get('stream_id')
            or abs(camera['host_monotonic_ns'] * 1e-9 - metadata['timestamp_s']) > 1e-6):
        raise ValueError('camera frame, stream or boot-clock provenance mismatch')
    if metadata['depth'].get('units') != 'm' or not metadata['depth'].get('aligned_to'):
        raise ValueError('capture depth must declare metre units and RGB registration')
    rgb = np.asarray(Image.open(folder / 'rgb.png').convert('RGB'))
    # Explicit missing-depth sentinel only for the existing RGB-D interface;
    # no geometric observation is inferred from these NaNs.
    depth = np.full(rgb.shape[:2], np.nan, dtype=np.float32)
    if list(metadata['image_size_wh']) != [rgb.shape[1], rgb.shape[0]]:
        raise ValueError('captured RGB size differs from recorded image size')
    _pose_mapping(metadata['measured_poses'])
    pose = metadata['camera_optical_pose']
    camera_q = np.asarray(pose['quaternion_wxyz'], dtype=float)
    if camera_q.shape != (4,) or not np.isfinite(camera_q).all() or not np.isclose(np.linalg.norm(camera_q), 1.0, atol=1e-5):
        raise ValueError('camera optical quaternion must be finite and normalized')
    frame = RgbdFrame(frame_id=metadata['frame_id'], episode_id=0, spec_version=1,
                      timestamp=float(metadata['timestamp_s']), rgb=rgb, depth=depth,
                      intrinsic=np.asarray(metadata['K'], dtype=float),
                      camera_position=np.asarray(pose['position_m'], dtype=float),
                      camera_quaternion_wxyz=np.asarray(pose['quaternion_wxyz'], dtype=float))
    return metadata, frame


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture', type=Path, required=True)
    parser.add_argument('--task-config', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--sam3-config', default='configs/services/sam3.yaml')
    parser.add_argument('--diagnostic-phrase', help='independent SAM3 query after planning')
    parser.add_argument('--projection-command', help='trusted board mask-to-geometry JSON helper command')
    args = parser.parse_args()
    root = project_root()
    metadata, frame = load_capture(args.capture)
    package = load_task_package(args.task_config, project_root=root)
    definition = package.definition
    if definition.control_mode != 2:
        raise ValueError('this observation entry requires mode 2')
    config = load_vlm_config()
    os.environ[str(config.get('reasoning_effort_env', 'API_REASONING_EFFORT'))] = 'xhigh'
    os.environ[str(config.get('reasoning_summary_env', 'API_REASONING_SUMMARY'))] = 'auto'
    if 'robot_rgb' not in config.get('media_scope', ()):
        raise PermissionError('robot_rgb scope is required')
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output / 'capture_provenance.json').write_text(json.dumps(metadata, indent=2, ensure_ascii=False))
    compiled_result = compile_demonstration(
        package.manifest, package.source_references, definition=definition,
        client_factory=create_model_client, client_options={'config': config},
        media_scopes=('robot_rgb',), project_root=root,
        model_trace_output=args.output / 'compiler_trace')
    if compiled_result.status != 'complete':
        raise RuntimeError(f'compiler {compiled_result.status}: {compiled_result.reason}')
    compiled = compiled_result.output
    (args.output / 'compiled.json').write_text(json.dumps(asdict(compiled), indent=2, ensure_ascii=False))

    roles = {name: read_config(root / 'configs/agents' / f'{name}.yaml')
             for name in ('outcome_reviewer', 'online_planner', 'slow_refiner', 'revision_scorer')}
    local_note = (' For this read-only observation, all fields historically named world, '
                  'including measured_poses_world and world_targets, refer ONLY to the '
                  'observation-local gravity-aligned frame described in coordinate_frame. '
                  'The global position, heading and ground origin are unknown. '
                  'Targets are advisory and will not be executed.')
    for role in ('outcome_reviewer', 'online_planner'):
        roles[role]['prompt'] += local_note
    identity = DecisionContext(0, 0, 1, definition.task_id, definition.definition_digest)
    source = FrameSource(frame.frame_id, frame.timestamp, identity)
    poses = metadata['measured_poses']
    tcp = np.asarray([poses['left_tcp']['position_m'], poses['right_tcp']['position_m']], dtype=float)
    context = {**asdict(identity), 'task_definition': definition.public_context(),
               'task_spec': asdict(compiled.task_spec), 'instruction': definition.instruction,
               'demo_id': compiled.demo_id, 'demo_duration_s': compiled.demo_duration_s,
               'segments': [], 'reference_catalog': {}, 'stage': definition.execution['initial_stage'],
               'coordinate_frame': metadata['coordinate_frame'],
               'capture_provenance': {key: metadata[key] for key in
                                      ('capture_id', 'clock_provenance', 'calibration', 'timing_skew_s', 'depth')},
               'identity_scope': 'dev-host task definition; digest may differ on other hosts',
               'hand_stages': metadata.get('hand_stages'),
               'execution_busy': False, 'request_revision': False,
               'recent_evidence': [], 'attempt_summaries': [],
               'reason': 'Read-only single-observation planning; no commands will be sent.'}
    worker = BackgroundWorker(_model_handler_factory, options={
        'client_factory': create_model_client, 'client_options': {'config': config},
        'roles': roles, 'media_scopes': ('robot_rgb',),
        'sam3_factory': partial(LocalFrameSam3, root, args.sam3_config, metadata['capture_id'],
                                args.projection_command),
    }, capacity=1, trace_output=args.output / 'planner_trace')
    tag = WorkTag(0, 0, 1, 1, definition.task_id, definition.definition_digest)
    try:
        if not worker.submit(tag, {'context': context, 'captures': ((source, frame, tcp, poses),)}, timeout=None):
            raise RuntimeError('planning worker refused job')
        while True:
            results = worker.poll(episode=0, attempt=0, spec_version=1,
                                  task_id=definition.task_id, definition_digest=definition.definition_digest)
            if results:
                result = results[0]
                if result.error:
                    raise RuntimeError(result.error)
                value = result.value
                (args.output / 'planner_raw.json').write_text(json.dumps(value, indent=2, ensure_ascii=False))
                parsed = parse_decision(value['decision'], (source,), identity, definition)
                (args.output / 'planner_parsed.json').write_text(json.dumps(asdict(parsed), indent=2, ensure_ascii=False))
                break
            time.sleep(.05)
    finally:
        worker.close()
    # The diagnostic is independent of any model-selected SAM3 call. Running it
    # after worker shutdown also avoids keeping two CUDA model copies alive.
    diagnostic_status = 'not_requested'
    if args.diagnostic_phrase:
        diagnostic = LocalFrameSam3(root, args.sam3_config, metadata['capture_id'], args.projection_command)
        try:
            segmentation = diagnostic(frame, args.diagnostic_phrase)
        except Exception as exc:
            segmentation = {'status': 'error', 'error_type': type(exc).__name__,
                            'reason': str(exc), 'frame_id': frame.frame_id}
        finally:
            diagnostic.close()
        diagnostic_status = segmentation['status']
        (args.output / 'sam3_diagnostic.json').write_text(json.dumps(segmentation, indent=2))
    print(json.dumps({'task_id': definition.task_id, 'definition_digest': definition.definition_digest,
                      'frame_id': frame.frame_id, 'sam3_status': diagnostic_status,
                      'action': parsed.action.kind, 'output': str(args.output)}))


if __name__ == '__main__':
    main()
