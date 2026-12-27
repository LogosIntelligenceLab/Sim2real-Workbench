"""Loopback example for the shipped G1 inference profiles. Simulation only."""
import argparse
import json
from pathlib import Path

import msgpack
import numpy as np
from websockets.exceptions import ConnectionClosed
from websockets.sync.server import serve

META = json.loads(Path(__file__).with_name("metadata.json").read_text())


def array(value):
    """The C++ client expects this exact MessagePack map for output tensors."""
    a = np.ascontiguousarray(value, dtype="<f4")
    if not np.isfinite(a).all():
        raise ValueError("nonfinite result")
    return {"__ndarray__": True, "shape": list(a.shape), "dtype": "<f4", "data": a.tobytes()}


def tensor(payload, key, shape):
    a = np.asarray(payload[key], dtype=np.float32)
    if a.shape != shape or not np.isfinite(a).all():
        raise ValueError(f"expected finite {key} {shape}, got {a.shape}")
    return a


def predict(payload, frames):
    """Replace this function with model inference. Return [1, frames, A]."""
    # These slices belong to metadata.json, not to the transport.
    state = tensor(payload, "state", (1, 1, META["state_dim"]))[0, 0]
    pose = np.concatenate((state[:29], [0, 0, .7570216, 1, 0, 0, 0],
                           state[64:70], state[76:82]))
    if payload.get("rtc"):
        pose = tensor(payload, "anchor_action", (1, 1, len(pose)))[0, 0]
    return np.tile(pose.astype("<f4"), (1, frames, 1))


def infer(p):
    if (p["action_representation"] != META["action_representation"] or
            p["data_id"] != [META["data_id"]] or p["stat_key"] != META["stat_key"]):
        raise ValueError("wrong model representation or normalization key")
    if p["batch_image_keys"] != [META["image_keys"]] or not isinstance(p["batch_images"][0][0], bytes):
        raise ValueError("expected head JPEG bytes")
    rtc = p.get("rtc", False)
    shape = tuple(META["rtc_action_shape" if rtc else "action_shape"])
    _, frames, width = shape
    history = META.get("reference_history_len", 0)
    if history:
        tensor(p, "reference_history", (1, history, width))
        if len(p["reference_history_timestamps_ns"]) != history:
            raise ValueError("missing history timestamps")
    if not rtc and p["fps"] != [META["fps"]]:
        raise ValueError("wrong sampling rate")
    delay = p["delay"] if rtc else 0
    if type(delay) is not int or not 0 <= delay <= META["max_delay"]:
        raise ValueError("invalid RTC delay")
    prefix = tensor(p, "actions_prefix", (1, delay, width)) if delay else None
    actions = np.array(predict(p, frames), dtype="<f4", copy=True)
    if actions.shape != shape:
        raise ValueError(f"expected model output {shape}, got {actions.shape}")
    if delay:
        actions[:, :delay] = prefix
    data = {"actions": array(actions)}
    if rtc:
        data.update(fps=META["fps"], delay=delay,
                    time_offsets_s=array(np.arange(1, frames + 1) / META["fps"]))
    return data


def handle(ws):
    try:
        for raw in ws:
            request = msgpack.unpackb(raw, raw=False)
            kind = request["type"]
            reply = {"request_id": request["request_id"], "ok": True,
                     "type": "inference_result" if kind == "infer" else kind}
            try:
                if kind == "metadata":
                    reply["metadata"] = META
                elif kind == "infer":
                    reply["data"] = infer(request["payload"])
                else:
                    raise ValueError("unknown request type")
            except (KeyError, IndexError, TypeError, ValueError) as exc:
                reply.update(ok=False, error={"message": str(exc)})
            ws.send(msgpack.packb(reply, use_bin_type=True))
    except ConnectionClosed:
        # Reference also disconnects after metadata while collecting history.
        return


def listen(port):
    return serve(handle, "127.0.0.1", port, compression=None, max_size=32 * 1024 * 1024)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=10093)
    args = parser.parse_args()
    with listen(args.port) as server:
        print(f"Simulation example listening at ws://127.0.0.1:{server.socket.getsockname()[1]}/", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
