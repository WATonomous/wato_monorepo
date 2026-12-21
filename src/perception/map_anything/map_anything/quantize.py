# Copyright (c) 2025-present WATonomous. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""FP8 (e4m3) post-training quantization of the exported graphs (offline only).

TensorRT runs a matrix product in FP8 when both of its inputs pass through a QuantizeLinear /
DequantizeLinear pair. ``Calibration`` records the largest magnitude each such input reaches on real
requests; ``insert_qdq`` then adds the pairs to an exported ONNX graph with per-tensor scales
``max / 448`` (448 = largest e4m3 value):

* every linear layer of the image encoder and of the core's transformer (its activation and its
  weight);
* the core's attention: queries and keys (inputs of the first product), the softmax output (fixed
  scale: it lies in [0, 1]) and the values.

A layer whose activations reach far beyond the others (an outlier, see ``skip_above``) stays in
bf16: one per-tensor FP8 scale cannot cover it without losing its small values.

On a 4090, FP8 linear layers and attention took a 16-view request from 291 to 179 ms without a
measurable change in pose accuracy (see the package README).
"""

import ast
import math
import re
from contextlib import contextmanager
from typing import Dict

import torch
from torch import nn

E4M3_MAX = 448.0
_BLOCK = re.compile(r"^blocks\.(\d+)$")


class Calibration:
    """Largest |value| of every quantizable input, over all forward passes while active.

    ``linear``: module path (relative to the graph module, as the ONNX name scopes spell it) ->
    largest |input|. ``attention``: "blocks.<i>|q", "|k", "|v" -> largest |value| at the inputs of
    the attention products, i.e. after the 1/sqrt(sqrt(head_dim)) scaling of queries and keys that
    the exported graph applies to each of them.
    """

    def __init__(self):
        self.linear: Dict[str, float] = {}
        self.attention: Dict[str, float] = {}

    def _keep(self, table, key, value):
        table[key] = max(table.get(key, 0.0), float(value))

    @contextmanager
    def record(self, graph: nn.Module):
        handles = []
        for name, module in graph.named_modules():
            if isinstance(module, nn.Linear):
                handles.append(
                    module.register_forward_hook(
                        lambda mod, inp, out, name=name: self._keep(
                            self.linear, name, inp[0].detach().abs().amax()
                        )
                    )
                )
        current = {"block": None}
        for name, module in graph.named_modules():
            if _BLOCK.match(name):
                handles.append(
                    module.register_forward_pre_hook(
                        lambda mod, inp, name=name: current.__setitem__("block", name)
                    )
                )
        sdpa = torch.nn.functional.scaled_dot_product_attention

        def recording_sdpa(q, k, v, *args, **kwargs):
            if current["block"] is not None:
                root = 1.0 / math.sqrt(math.sqrt(q.shape[-1]))
                block = current["block"]
                self._keep(self.attention, f"{block}|q", q.detach().abs().amax() * root)
                self._keep(self.attention, f"{block}|k", k.detach().abs().amax() * root)
                self._keep(self.attention, f"{block}|v", v.detach().abs().amax())
            return sdpa(q, k, v, *args, **kwargs)

        torch.nn.functional.scaled_dot_product_attention = recording_sdpa
        try:
            yield self
        finally:
            torch.nn.functional.scaled_dot_product_attention = sdpa
            for handle in handles:
                handle.remove()


def _scopes(node):
    for prop in node.metadata_props:
        if prop.key == "pkg.torch.onnx.name_scopes":
            return ast.literal_eval(prop.value)
    return []


def _attention_sites(graph, initializers):
    """(block, first product, softmax, second product) of every attention in the graph.

    The exporter drops module name scopes inside autocast regions, so a site without one is
    numbered by its order in the graph: the blocks run one after the other."""
    nodes = [
        n
        for n in graph.node
        if n.op_type in ("MatMul", "Softmax")
        and n.input[-1] not in initializers
        and any("scaled_dot_product_attention" in s for s in _scopes(n))
    ]
    sites = []
    for i in range(0, len(nodes), 3):
        first, softmax, second = nodes[i : i + 3]
        if (first.op_type, softmax.op_type, second.op_type) != (
            "MatMul",
            "Softmax",
            "MatMul",
        ) or (
            softmax.input[0] != first.output[0] or second.input[0] != softmax.output[0]
        ):
            raise ValueError(f"unexpected attention pattern at {first.name}")
        block = next(
            (s for s in _scopes(first) if _BLOCK.match(s)), f"blocks.{len(sites)}"
        )
        sites.append((block, first, softmax, second))
    return sites


def insert_qdq(
    model, calibration: Calibration, attention: bool = True, skip_above: float = 300.0
):
    """Add FP8 Q/DQ pairs to an onnx.ModelProto in place. Returns a summary dict."""
    import numpy as np
    from onnx import TensorProto, helper, numpy_helper

    graph = model.graph
    initializers = {i.name: i for i in graph.initializer}
    producers = {o: n for n in graph.node for o in n.output}
    types = {
        v.name: v.type.tensor_type.elem_type
        for v in list(graph.value_info) + list(graph.input)
    }
    graph.initializer.append(
        helper.make_tensor("fp8_zero", TensorProto.FLOAT8E4M3FN, [], [0.0])
    )
    before = {}  # node name -> Q/DQ nodes to place before it
    count = {"linear": 0, "attention": 0, "kept_bf16": []}

    def weight_of(tensor):
        """(parameter name, values) of the initializer behind Transpose / Cast chains, or None.
        The exporter names initializers after the module parameters (``blocks.0.attn.qkv.weight``)."""
        while tensor not in initializers:
            node = producers.get(tensor)
            if node is None or node.op_type not in ("Transpose", "Cast"):
                return None
            tensor = node.input[0]
        return tensor, numpy_helper.to_array(initializers[tensor]).astype(np.float32)

    def add_pair(node, index, scale, tag):
        tensor = node.input[index]
        dtype = types.get(tensor, TensorProto.BFLOAT16)
        graph.initializer.append(
            helper.make_tensor(f"{tag}_scale", dtype, [], [float(scale)])
        )
        before.setdefault(node.name, []).extend(
            [
                helper.make_node(
                    "QuantizeLinear",
                    [tensor, f"{tag}_scale", "fp8_zero"],
                    [f"{tag}_q"],
                    name=f"{tag}_Q",
                ),
                helper.make_node(
                    "DequantizeLinear",
                    [f"{tag}_q", f"{tag}_scale", "fp8_zero"],
                    [f"{tag}_dq"],
                    name=f"{tag}_DQ",
                ),
            ]
        )
        node.input[index] = f"{tag}_dq"

    for node in list(graph.node):
        if node.op_type != "MatMul":
            continue
        found = weight_of(node.input[1])
        if found is None or not found[0].endswith(".weight"):
            continue
        module, weight = found[0][: -len(".weight")], found[1]
        if module not in calibration.linear:
            continue
        if calibration.linear[module] > skip_above:
            count["kept_bf16"].append(module)
            continue
        tag = f"lin{count['linear']}"
        add_pair(node, 0, max(calibration.linear[module], 1e-8) / E4M3_MAX, f"{tag}x")
        add_pair(node, 1, max(float(np.abs(weight).max()), 1e-8) / E4M3_MAX, f"{tag}w")
        count["linear"] += 1

    if attention:
        sites = _attention_sites(graph, initializers)
        blocks = {key.split("|")[0] for key in calibration.attention}
        if blocks and len(sites) != len(blocks):
            raise ValueError(
                f"{len(sites)} attention sites in the graph but {len(blocks)} calibrated blocks"
            )
        for block, first, _, second in sites:
            if block is None or f"{block}|q" not in calibration.attention:
                continue
            a = calibration.attention
            tag = f"att{count['attention']}"
            add_pair(first, 0, a[f"{block}|q"] / E4M3_MAX, f"{tag}q")
            add_pair(first, 1, a[f"{block}|k"] / E4M3_MAX, f"{tag}k")
            add_pair(second, 0, 1.0 / E4M3_MAX, f"{tag}p")
            add_pair(second, 1, a[f"{block}|v"] / E4M3_MAX, f"{tag}v")
            count["attention"] += 1

    ordered = []
    for node in graph.node:
        ordered.extend(before.get(node.name, []))
        ordered.append(node)
    del graph.node[:]
    graph.node.extend(ordered)
    return count
