"""Project SAM3 masks using a saved G1 capture on the camera host."""
from __future__ import annotations

import argparse
import base64
import json
from pathlib import Path
import sys

import numpy as np

from atlas_harness.app.sam3_tool import summarize_segmentation
from atlas_harness.core.grounding import RgbdFrame, Segmentation


def project(folder, request):
    meta = json.loads((folder / 'observation.json').read_text())
    if (request['capture_id'], request['frame_id']) != (meta['capture_id'], meta['frame_id']):
        raise ValueError('mask identity differs from saved capture')
    width, height = meta['image_size_wh']
    depth = np.load(folder / 'depth_m.npy', allow_pickle=False)
    if (depth.shape != (height, width) or meta['depth']['units'] != 'm'
            or not meta['depth']['aligned_to']):
        raise ValueError('expected registered metric depth')
    count = len(request['scores'])
    if request['masks_shape'] != [count, height, width] or len(request['boxes']) != count:
        raise ValueError('mask shape, detections and image size disagree')
    data = base64.b64decode(request['masks_packbits_base64'], validate=True)
    size = count * height * width
    if len(data) != (size + 7) // 8:
        raise ValueError('packed mask length mismatch')
    masks = np.unpackbits(np.frombuffer(data, dtype=np.uint8), count=size, bitorder='big')
    camera = meta['camera_optical_pose']
    # The shared summarizer reads image dimensions only. RGB stays in the capture.
    shape_only = np.broadcast_to(np.uint8(0), (height, width, 3))
    frame = RgbdFrame(meta['frame_id'], request['episode_id'], request['spec_version'],
                      meta['timestamp_s'], shape_only, depth, np.asarray(meta['K']),
                      np.asarray(camera['position_m']), np.asarray(camera['quaternion_wxyz']))
    boxes = np.asarray(request['boxes'], dtype=float)
    if count == 0:
        boxes = boxes.reshape(0, 4)
    result = Segmentation(frame.frame_id, frame.episode_id, frame.spec_version, request['phrase'],
                          masks.reshape(count, height, width), np.asarray(request['scores']), boxes)
    summary = summarize_segmentation(frame, result)
    summary.update(capture_id=meta['capture_id'], geometry_frame='observation_local_gravity_aligned_z_up_m',
                   coordinate_frame=meta['coordinate_frame'])
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture', required=True, type=Path)
    args = parser.parse_args()
    print(json.dumps(project(args.capture, json.load(sys.stdin)), allow_nan=False))
