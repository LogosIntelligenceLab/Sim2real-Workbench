"""Exercise the default G1 wire contract locally without ROS, a camera or a policy."""
import argparse
import io
import threading
import time

import msgpack
import numpy as np
from PIL import Image
from websockets.sync.client import connect

from server import META, listen


def exchange(ws, kind, payload):
    request_id = f"demo-{kind}"
    ws.send(msgpack.packb(dict(type=kind, request_id=request_id, payload=payload), use_bin_type=True))
    raw = ws.recv(timeout=30)
    assert isinstance(raw, bytes) and len(raw) <= 16 * 1024 * 1024, "expected a binary reply <= 16 MiB"
    reply = msgpack.unpackb(raw, raw=False)
    assert reply["request_id"] == request_id
    assert reply["type"] == ("inference_result" if kind == "infer" else kind)
    assert reply["ok"] is True, reply.get("error")
    return reply["metadata" if kind == "metadata" else "data"]


def decode(obj, shape):
    # Some deployed Python servers use binary keys inside the ndarray map.
    m = {(k.decode() if isinstance(k, bytes) else k): v for k, v in obj.items()}
    assert m["__ndarray__"] is True and m["dtype"] in ("<f4", b"<f4")
    assert m["shape"] == shape and isinstance(m["data"], bytes)
    a = np.frombuffer(m["data"], dtype="<f4").reshape(shape)
    assert np.isfinite(a).all()
    return a


def probe(port, delay):
    rtc = delay is not None
    with connect(f"ws://127.0.0.1:{port}/", compression=None, max_size=16 * 1024 * 1024) as ws:
        meta = exchange(ws, "metadata", {})
        for key in ("protocol", "action_representation", "stat_key", "data_id", "joint_names",
                    "hand_joint_names", "state_layout", "action_layout", "state_dim", "image_key",
                    "image_encoding", "root_z_mode", "position_units", "joint_units", "quaternion_order"):
            assert meta[key] == META[key], f"metadata mismatch: {key}"
        shape = meta["rtc_action_shape" if rtc else "action_shape"]
        batch, frames, width = shape
        assert batch == 1 and width == 48 and 1 <= frames <= 4096 and 1 <= meta["fps"] <= 50
        if rtc:
            for key in ("rtc", "rtc_response_includes_prefix", "rtc_prefix_field", "rtc_delay_field",
                        "rtc_prefix_frame", "rtc_delay_units", "rtc_committed_prefix"):
                assert meta[key] == META[key], f"RTC metadata mismatch: {key}"
            assert frames == meta["future_len"] and 6 <= meta["max_delay"] < frames and frames >= 6 + 15
        assert meta.get("reference_history_len", 10) == 10
        keys = meta.get("image_keys", [meta["image_key"]])
        assert keys and keys == ["observation.images.head_rgb", "observation.images.left_wrist_rgb",
                                 "observation.images.right_wrist_rgb"][:len(keys)]
        image = io.BytesIO()
        Image.new("RGB", (640, 480), "gray").save(image, "JPEG")
        q = [-.312, 0, 0, .669, -.363, 0] * 2 + [0] * 3 + [.2, .2, 0, .6, 0, 0, 0, .2, -.2, 0, .6, 0, 0, 0]
        state = q + [0] * 32 + [0, 0, -1] + [0] * 24
        pose = q + [0, 0, .7570216, 1, 0, 0, 0] + [0] * 12
        now = time.monotonic_ns()
        p = dict(state=[[state]], instructions=["stand still"], data_id=[meta["data_id"]],
                 stat_key=meta["stat_key"], action_representation=meta["action_representation"],
                 batch_image_keys=[keys], batch_images=[[image.getvalue()] * len(keys)],
                 reference_history=[[pose] * 10],
                 reference_history_timestamps_ns=[now - i * 20_000_000 for i in reversed(range(10))])
        if rtc:
            p.update(rtc=True, delay=delay, anchor_action=[[pose]])
            if delay:
                prefix = np.tile(pose, (1, delay, 1))
                prefix[0, :, 29] = np.arange(1, delay + 1) * .001
                p["actions_prefix"] = prefix.tolist()
        else:
            p["fps"] = [meta["fps"]]
        data = exchange(ws, "infer", p)
        actions = decode(data["actions"], shape)
        assert (np.linalg.norm(actions[..., 32:36], axis=-1) > 1e-6).all()
        if rtc:
            assert data["fps"] == meta["fps"] and data["delay"] == delay
            offsets = decode(data["time_offsets_s"], [frames])
            np.testing.assert_allclose(offsets, np.arange(1, frames + 1) / meta["fps"], atol=1e-6, rtol=0)
            if delay:
                np.testing.assert_allclose(actions[:, :delay], prefix, atol=1e-4, rtol=0)
        print("PASS", f"RTC delay={delay}" if rtc else "chunk", actions.shape)


def run(port, mode):
    if mode != "rtc":
        probe(port, None)
    if mode != "chunk":
        probe(port, 0)
        probe(port, 6)


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Run without -O so that protocol assertions are enabled")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, help="Test an existing server on 127.0.0.1")
    parser.add_argument("--mode", choices=["chunk", "rtc", "both"], default="both")
    args = parser.parse_args()
    if args.port is not None:
        run(args.port, args.mode)
    else:
        with listen(0) as server:
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            try:
                run(server.socket.getsockname()[1], args.mode)
            finally:
                server.shutdown()
                thread.join(timeout=5)
