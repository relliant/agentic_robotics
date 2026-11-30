#!/usr/bin/env python3
"""Export the frozen ScaleBFM actor and task embedder for TensorRT."""
import argparse
import hashlib
import json
from pathlib import Path

import torch
from torch import nn

from atlas_harness.adapters.scalebfm.tracker import ScaleBFMTracker


class FrozenActor(nn.Module):
    def __init__(self, tracker):
        super().__init__()
        self.actor = tracker.actor
        self.embedder = tracker.task_embedder

    def forward(self, proprioception, actions, task):
        return self.actor(proprioception, actions, self.embedder(task))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--project-root', type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    root = args.project_root.resolve()
    tracker = ScaleBFMTracker.from_files(root / 'configs/control/scalebfm.yaml',
                                          root / 'configs/robots/g1_body.yaml', project_root=root)
    module = FrozenActor(tracker).eval()
    inputs = (torch.zeros(1, 3, 64), torch.zeros(1, 3, 29), torch.zeros(1, 6, 267))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with torch.no_grad():
        torch.onnx.export(module, inputs, str(args.output), input_names=['proprioception', 'actions', 'task'],
                          output_names=['raw_action'], opset_version=17, dynamo=False)
    # TensorRT 8 requires int32 ScatterND indices; PyTorch emits int64.
    import onnx
    from onnx import helper, TensorProto
    graph = onnx.load(str(args.output))
    nodes = []
    for index, node in enumerate(graph.graph.node):
        if node.op_type == 'ScatterND':
            name = f'atlas_onnx_scatter_indices_{index}'
            nodes.append(helper.make_node('Cast', [node.input[1]], [name], to=TensorProto.INT64))
            node.input[1] = name
        nodes.append(node)
    del graph.graph.node[:]
    graph.graph.node.extend(nodes)
    onnx.checker.check_model(graph, full_check=True)
    onnx.save(graph, str(args.output))
    trt_output = args.output.with_name(args.output.stem + '.trt8.onnx')
    nodes = []
    for index, node in enumerate(graph.graph.node):
        if node.op_type == 'ScatterND':
            cast_name = f'atlas_scatter_indices_{index}'
            nodes.append(helper.make_node('Cast', [node.input[1]], [cast_name], to=TensorProto.INT32))
            node.input[1] = cast_name
        nodes.append(node)
    del graph.graph.node[:]
    graph.graph.node.extend(nodes)
    onnx.save(graph, str(trt_output))
    import yaml
    config = yaml.safe_load((root / 'configs/control/scalebfm.yaml').read_text())
    checkpoint = root / config['checkpoint']
    digest = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()
    metadata = {'checkpoint_sha256': digest(checkpoint), 'onnx_sha256': digest(args.output),
                'trt8_parser_graph_sha256': digest(trt_output),
                'opset': 17, 'dtype': 'float32', 'input_shapes': [[1,3,64],[1,3,29],[1,6,267]]}
    args.output.with_suffix(args.output.suffix + '.json').write_text(json.dumps(metadata, indent=2) + '\n')
    print(json.dumps(metadata))


if __name__ == '__main__':
    main()
