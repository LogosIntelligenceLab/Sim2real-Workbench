"""Build a synthetic two-axis reference follower. Only valid for demo_bot."""
import hashlib
from pathlib import Path
import sys

import onnx
from onnx import TensorProto, helper


def tensor(name, size):
    return helper.make_tensor_value_info(name, TensorProto.FLOAT, [1, size])


def main(destination):
    # Eight reference orientations (6 each), then eight pairs of joint
    # positions. Select the pair at offset zero (frame 3), without training.
    indices = helper.make_tensor("present", TensorProto.INT64, [2], [54, 55])
    graph = helper.make_graph(
        [helper.make_node("Gather", ["command", "present"], ["action"], axis=1)],
        "demo_bot_loopback",
        [tensor("command", 64), tensor("policy", 76)],
        [tensor("action", 2)],
        [indices],
    )
    model = helper.make_model(graph, ir_version=8, opset_imports=[helper.make_opsetid("", 13)])
    onnx.checker.check_model(model)
    path = destination / "policy.onnx"
    onnx.save_model(model, str(path))
    artifacts = [path, Path(__file__).with_name("policy.yaml")]
    (destination / "SHA256SUMS").write_text("".join(
        f"{hashlib.sha256(file.read_bytes()).hexdigest()}  {file.name}\n" for file in artifacts
    ))


if __name__ == "__main__":
    main(Path(sys.argv[1]))
