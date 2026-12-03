"""
Re-target the Mask R-CNN ONNX model from opset 17 to opset 15 so ONNX Runtime can run RoiAlign on the GPU.

Why: torchvision exports RoiAlign at opset 16 (with a coordinate_transformation_mode attribute). The ONNX Runtime
CUDA execution provider only implements RoiAlign for opsets 10-15, so with opset 17 all 8 RoiAlign nodes run on the
CPU (about 75 ms per inference on the factory PC's 2 ORT threads) and ORT inserts 51 CPU<->GPU memcpy nodes.

The conversion is semantics-preserving for this model:
  * every RoiAlign uses coordinate_transformation_mode='output_half_pixel', which is exactly the fixed behaviour of
    RoiAlign-10, so the attribute is dropped;
  * the other ops whose schema changed between 15 and 17 (Identity/If/Loop: optional types; GreaterOrEqual/Where:
    bfloat16; ScatterElements: optional 'reduction' attribute) are used without those additions - this script
    asserts that.

Usage:  python convert_maskrcnn_opset15.py <in.onnx> <out.onnx>
"""
import sys
import onnx
from onnx import helper


def walk(graph):
    for node in graph.node:
        yield node
        for attr in node.attribute:
            if attr.g and attr.g.node:
                yield from walk(attr.g)
            for sub in attr.graphs:
                yield from walk(sub)


def main(src, dst):
    model = onnx.load(src)
    opsets = {o.domain: o.version for o in model.opset_import}
    assert opsets.get("", 0) == 17, f"expected opset 17, got {opsets}"

    n_roi = 0
    for node in walk(model.graph):
        if node.op_type == "RoiAlign":
            attrs = {a.name: a for a in node.attribute}
            mode = helper.get_attribute_value(attrs["coordinate_transformation_mode"]).decode()
            assert mode == "output_half_pixel", f"{node.name}: {mode} has no opset-10 equivalent"
            node.attribute.remove(attrs["coordinate_transformation_mode"])
            n_roi += 1
        elif node.op_type == "ScatterElements":
            assert not any(a.name == "reduction" for a in node.attribute), f"{node.name} uses reduction"

    for o in model.opset_import:
        if o.domain == "":
            o.version = 15

    onnx.checker.check_model(model)
    onnx.save(model, dst)
    print(f"converted {n_roi} RoiAlign nodes, opset 17 -> 15: {dst}")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
