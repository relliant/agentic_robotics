#!/usr/bin/env python3
"""Build a device-specific FP32 TensorRT 8 engine and native binding on the Orin."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--project-root', type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument('--onnx', type=Path, required=True, help='standard ONNX path from exporter')
    parser.add_argument('--engine', type=Path, required=True)
    parser.add_argument('--trtexec', default='/usr/src/tensorrt/bin/trtexec')
    args = parser.parse_args()
    root = args.project_root.resolve()
    meta = json.loads(Path(str(args.onnx) + '.json').read_text())
    parser_graph = args.onnx.with_name(args.onnx.stem + '.trt8.onnx')
    if sha(args.onnx) != meta['onnx_sha256'] or sha(parser_graph) != meta['trt8_parser_graph_sha256']:
        raise ValueError('exported graph hash mismatch')
    import yaml
    checkpoint = root / yaml.safe_load((root / 'configs/control/scalebfm.yaml').read_text())['checkpoint']
    if sha(checkpoint) != meta['checkpoint_sha256']:
        raise ValueError('checkpoint differs from exported graph')
    args.engine.parent.mkdir(parents=True, exist_ok=True)
    lib = root / 'tools/g1_real/libscalebfm_tensorrt.so'
    subprocess.run(['g++', '-std=c++17', '-O2', '-shared', '-fPIC', '-I/usr/local/cuda/include',
                    str(root/'tools/g1_real/scalebfm_tensorrt.cpp'), '-o', str(lib),
                    '-L/usr/local/cuda/lib64', '-lcudart', '-lnvinfer'], check=True)
    subprocess.run([args.trtexec, '--onnx=' + str(parser_graph), '--saveEngine=' + str(args.engine),
                    '--noTF32', '--buildOnly'], check=True)
    meta.update(engine_sha256=sha(args.engine), native_library_sha256=sha(lib), tf32=False)
    Path(str(args.engine) + '.json').write_text(json.dumps(meta, indent=2)+'\n')
    print(json.dumps(meta))


if __name__ == '__main__':
    main()
