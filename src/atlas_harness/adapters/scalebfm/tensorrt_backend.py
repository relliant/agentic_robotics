"""Fixed-shape native TensorRT inference for the frozen ScaleBFM actor."""
from __future__ import annotations

import ctypes
import hashlib
import json
from pathlib import Path

import numpy as np
import torch


class TensorRTActor:
    def __init__(self, root: Path, engine: str, checkpoint: Path):
        path = Path(engine)
        path = path if path.is_absolute() else root / path
        metadata = json.loads(Path(str(path) + '.json').read_text())
        digest = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
        if (metadata.get('engine_sha256') != digest(path)
                or metadata.get('checkpoint_sha256') != digest(checkpoint)
                or metadata.get('dtype') != 'float32'
                or metadata.get('tf32') is not False):
            raise ValueError('TensorRT engine metadata, checkpoint or precision mismatch')
        self.lib = ctypes.CDLL(str(root / 'tools/g1_real/libscalebfm_tensorrt.so'))
        self.lib.atlas_trt_error.restype = ctypes.c_char_p
        self.lib.atlas_trt_create.argtypes = [ctypes.c_char_p]
        self.lib.atlas_trt_create.restype = ctypes.c_void_p
        fp = ctypes.POINTER(ctypes.c_float)
        self.lib.atlas_trt_run.argtypes = [ctypes.c_void_p, fp, fp, fp, fp]
        self.lib.atlas_trt_run.restype = ctypes.c_int
        self.lib.atlas_trt_destroy.argtypes = [ctypes.c_void_p]
        self.handle = self.lib.atlas_trt_create(str(path).encode())
        if not self.handle:
            raise RuntimeError('TensorRT initialization failed: ' + self.lib.atlas_trt_error().decode())

    def __call__(self, prop, actions, task):
        arrays = []
        for value, shape in zip((prop, actions, task), ((1,3,64), (1,3,29), (1,6,267))):
            if value.device.type != 'cpu' or value.dtype != torch.float32 or tuple(value.shape) != shape:
                raise ValueError(f'TensorRT input must be CPU float32 with shape {shape}')
            arr = np.ascontiguousarray(value.detach().numpy())
            if not np.isfinite(arr).all():
                raise ValueError('TensorRT input must be finite')
            arrays.append(arr)
        output = np.empty((1, 29), dtype=np.float32)
        pointer = lambda a: a.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
        if self.lib.atlas_trt_run(self.handle, *(pointer(a) for a in arrays), pointer(output)):
            raise RuntimeError('TensorRT inference failed: ' + self.lib.atlas_trt_error().decode())
        if not np.isfinite(output).all():
            raise RuntimeError('TensorRT produced nonfinite output')
        return torch.from_numpy(output)

    def close(self):
        if self.handle:
            self.lib.atlas_trt_destroy(self.handle)
            self.handle = None

    def __del__(self):
        if getattr(self, 'handle', None):
            self.close()
