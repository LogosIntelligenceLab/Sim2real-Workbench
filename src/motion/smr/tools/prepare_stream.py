"""Convert a fixed-window G1 SMR ONNX to a single-frame model, without a template."""
import argparse
import hashlib
import json
from pathlib import Path
import tempfile

import numpy as np
import onnx
from onnx import TensorProto as T, helper as h, numpy_helper as nh


def convert(model, manifest):
    props = {p.key: p.value for p in model.metadata_props}
    required = dict(contract="g1_semantic_pose_offset_v1", fps="50", history_frames="508",
                    suffix_frames="128", geometry_fingerprint=manifest["geometry_fingerprint"])
    if any(props.get(k) != v for k, v in required.items()) or model.opset_import[0].version != 17:
        raise ValueError("Unsupported SMR window or geometry")
    g = model.graph
    for items, name, width in [(g.input, "features", 85), (g.output, "prediction", 35)]:
        if (len(items) != 1 or items[0].name != name or items[0].type.tensor_type.elem_type != T.FLOAT
                or [d.dim_value for d in items[0].type.tensor_type.shape.dim] != [1, 636, width]):
            raise ValueError(f"Invalid {name} shape or type")
    if len(g.initializer) != 58:
        raise ValueError("Unexpected SMR parameter set")
    # Keep the original normalization, dense layers and residual blocks. Only
    # replace each window attention subgraph between QKV and output projection.
    nodes = []

    def op(kind, *args, out=None, **attrs):
        name = out or f"stream_{len(nodes)}"
        nodes.append(h.make_node(kind, args, [name], **attrs))
        return name

    def const(x, dtype=np.int64):
        return op("Constant", value=nh.from_array(np.asarray(x, dtype=dtype)))

    def reshape(x, *shape):
        return op("Reshape", x, const(shape))

    def gather(x, i, axis=0):
        return op("Gather", x, const(i), axis=axis)

    def rotate(x, angles, count):
        # Use the release graph's original RoPE table and window coordinates.
        # A fixed relative origin gives a different floating-point phase.
        pairs = reshape(x, 1, 16, count, 16, 2)
        a, b = gather(pairs, 0, 4), gather(pairs, 1, 4)
        cos, sin = op("Cos", angles), op("Sin", angles)
        real = op("Sub", op("Mul", a, cos), op("Mul", b, sin))
        imag = op("Add", op("Mul", a, sin), op("Mul", b, cos))
        return reshape(op("Concat", op("Unsqueeze", real, const([-1])),
                          op("Unsqueeze", imag, const([-1])), axis=-1), 1, 16, count, 32)

    # The first 636 frames fill a window. The next 128 start at index 508.
    pos = op("Cast", "length", to=T.INT64)
    idx = op("Add", pos, const(np.arange(-127, 1)))
    mask = op("Less", idx, const(0))
    columns = op("Sub", const(np.arange(636)), op("Sub", pos, const(127)))
    gather_scores = op("Min", op("Max", columns, const(0)), const(127))
    outside = op("Or", op("Less", columns, const(0)), op("Greater", columns, const(127)))
    valid = op("Max", idx, const(0))
    op("Where", op("Equal", pos, const(635)), const([508], np.float32),
       op("Add", "length", const([1], np.float32)), out="length_out")
    op("Unsqueeze", "features", const([1]), out="frame")
    original = {n.output[0]: n for n in g.node}
    by_name = {n.name: n for n in g.node}
    cache = []
    skip = False
    for n in g.node:
        prefix = f"/model/blocks.{len(cache) - int(skip)}/"
        if skip:
            if n.name != prefix + "output/MatMul":
                continue
            skip = False
        if n.name == "/Sub":
            n.input[0] = "frame"
        if n.output[0] == "prediction":
            n.output[0] = "window_output"
        if n.op_type != "Constant" or "/mlp/" in n.name:
            nodes.append(n)
        if n.name != prefix + "qkv/Add":
            continue
        skip = True
        layer = len(cache)

        def table(op_name, index=0):
            node = original[by_name[prefix + op_name].input[index]]
            return nh.to_array(node.attribute[0].t)

        phase = table("Cos")
        if (phase.shape != (636, 16) or not np.array_equal(phase, table("Cos_1"))
                or not np.array_equal(table("GreaterOrEqual", 1).ravel(), np.arange(636) - 127)):
            raise ValueError("Unsupported SMR attention")
        angles = const(phase, np.float32)
        qkv = reshape(n.output[0], 3, 1, 16, 1, 32)
        q = rotate(gather(qkv, 0), op("Gather", angles, pos), 1)
        past = gather("cache", layer)
        kv = op("Concat", past, op("Slice", qkv, const([1]), const([3])), axis=3)
        k = rotate(gather(kv, 0), op("Gather", angles, valid), 128)
        scores = op("MatMul", q, op("Transpose", k, perm=[0, 1, 3, 2]))
        scaled = op("Div", scores, const(np.sqrt(32), np.float32))
        logits = op("Gather", scaled, gather_scores, axis=-1)
        softmax = op("Softmax", op("Where", outside, const(-np.inf, np.float32), logits), axis=-1)
        weights = op("Where", mask, const(0, np.float32), op("Gather", softmax, valid, axis=-1))
        v = gather(kv, 1)
        # Preserve the 636-column softmax reduction order and the window
        # ORT CPU kernel's two partial sums across the 512-key boundary.
        left = op("Less", valid, const(512))
        zero = const(0, np.float32)
        context = op("Add", op("MatMul", op("Where", left, weights, zero), v),
                     op("MatMul", op("Where", left, zero, weights), v))
        op("Reshape", context, const([1, 1, 512]), out=prefix + "Reshape_7_output_0")
        tail = op("Slice", kv, const([1]), const([128]), const([3]))
        cache.append(op("Unsqueeze", tail, const([0])))
    if len(cache) != 4 or skip:
        raise ValueError("Expected four SMR attention blocks")
    op("Concat", *cache, axis=0, out="cache_out")
    op("Squeeze", "window_output", const([1]), out="prediction")

    def ports(name, width, suffix):
        return [h.make_tensor_value_info(n, T.FLOAT, shape) for n, shape in
                [(name, [1, width]), ("cache" + suffix, manifest["cache_shape"]), ("length" + suffix, [1])]]
    graph = h.make_graph(nodes, "smr", ports("features", 85, ""), ports("prediction", 35, "_out"), g.initializer)
    result = h.make_model(graph, opset_imports=list(model.opset_import), ir_version=model.ir_version)
    h.set_model_props(result, dict(props, contract=manifest["contract"], cache="fifo_window_rope"))
    onnx.checker.check_model(result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    parser.add_argument("--metadata", type=Path, help="Publisher model.json with source hash and ONNX status")
    args = parser.parse_args()
    manifest = json.loads(Path(__file__).with_name("g1.json").read_text())
    data = args.source.read_bytes()
    digest = hashlib.sha256(data).hexdigest()
    pairs = manifest.pop("window_to_stream_sha256")
    manifest.pop("robot")  # The host selects the robot separately from the model.
    if digest not in pairs:
        raise ValueError("Unsupported SMR window SHA256")
    status = "unverified"
    if args.metadata:
        meta = json.loads(args.metadata.read_text())
        if meta["sha256"][args.source.name] != digest:
            raise ValueError("Release hash mismatch")
        status = meta["onnx_status"]
    window = onnx.load_from_string(data)
    stream = convert(window, manifest).SerializeToString()
    stream_digest = hashlib.sha256(stream).hexdigest()
    if stream_digest != pairs[digest]:
        raise ValueError("Unexpected SMR stream SHA256. Use the documented ONNX version.")
    props = {p.key: p.value for p in window.metadata_props}
    manifest.update(source=dict(model="window.onnx", sha256=digest, status=status,
                                step=int(props["checkpoint_step"])),
                    model="stream.onnx", model_sha256=stream_digest)
    target = args.destination
    if target.exists() or target.is_symlink():
        raise FileExistsError(f"Use a new asset directory: {target}")
    target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=target.parent) as tmp:
        path = Path(tmp)
        (path / "window.onnx").write_bytes(data)
        (path / "stream.onnx").write_bytes(stream)
        (path / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
        path.rename(target)


if __name__ == "__main__":
    main()
