"""Build the optional local MotionPlanner cache from its authorized ONNX."""
import argparse
import ctypes
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile

import onnx
from onnx import helper as h


def lower_norms(model):
    """TensorRT 8 lacks the ONNX LayerNormalization importer."""
    nodes = []
    for i, node in enumerate(model.graph.node):
        if node.op_type != "LayerNormalization":
            nodes.append(node)
            continue
        attrs = {a.name: h.get_attribute_value(a) for a in node.attribute}
        if (attrs.get("axis", -1) != -1 or len(node.input) != 3 or len(node.output) != 1
                or attrs.get("stash_type", 1) != 1):
            raise ValueError("Expected final-axis FP32 LayerNormalization")
        x, scale, bias = node.input

        def emit(op, *inputs, **kw):
            name = f"ln_{i}_{len(nodes)}"
            nodes.append(h.make_node(op, inputs, [name], **kw))
            return name

        mean = emit("ReduceMean", x, axes=[-1], keepdims=1)
        centered = emit("Sub", x, mean)
        var = emit("ReduceMean", emit("Mul", centered, centered), axes=[-1], keepdims=1)
        eps = emit("Constant", value=h.make_tensor("eps", onnx.TensorProto.FLOAT, [],
                                                  [attrs.get("epsilon", 1e-5)]))
        norm = emit("Div", centered, emit("Sqrt", emit("Add", var, eps)))
        nodes.append(h.make_node("Add", [emit("Mul", norm, scale), bias], node.output))
    del model.graph.node[:]
    model.graph.node.extend(nodes)
    onnx.checker.check_model(model)


def fingerprint():
    cuda = ctypes.CDLL("libcuda.so.1")
    uuid = ctypes.create_string_buffer(16)
    if cuda.cuInit(0) or cuda.cuDeviceGetUuid(uuid, 0):
        raise RuntimeError("Cannot identify CUDA device 0")
    return uuid.raw.hex(), ctypes.CDLL("libnvinfer.so").getInferLibVersion()


def main():
    root = Path(__file__).resolve().parents[4]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=root / "checkpoints/planner/motionplanner/planner.onnx")
    parser.add_argument("--cache", type=Path, default=root / "out/planner-cache")
    parser.add_argument("--trtexec", default=shutil.which("trtexec") or "/usr/src/tensorrt/bin/trtexec")
    args = parser.parse_args()
    device, version = fingerprint()
    source = args.model.read_bytes()
    digest = hashlib.sha256(source).hexdigest()
    args.cache.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.cache) as directory:
        engine = Path(directory) / "model.engine"
        graph = Path(directory) / "model.onnx"
        model = onnx.load_from_string(source)
        if version < 8600:
            lower_norms(model)
        onnx.save(model, graph)
        subprocess.run([args.trtexec, f"--onnx={graph}", f"--saveEngine={engine}",
                        "--device=0", "--noTF32", "--buildOnly" if version < 10000 else "--skipInference"],
                       check=True)
        meta = dict(device=device, tensorrt=version, model=digest,
                    engine=hashlib.sha256(engine.read_bytes()).hexdigest())
        record = Path(directory) / "metadata.json"
        record.write_text(json.dumps(meta, indent=2) + "\n")
        engine.replace(args.cache / f"{digest}.engine")
        record.replace(args.cache / f"{digest}.json")
        print(meta)


if __name__ == "__main__":
    main()
