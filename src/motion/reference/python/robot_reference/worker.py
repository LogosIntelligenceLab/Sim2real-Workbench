"""Async inference boundary. A backend implements contract(), infer(request, observations)."""
import argparse
import importlib
import math
import signal
import traceback

import msgpack
import numpy as np
import yaml
import zmq
from .protocol import poses

PROTOCOL = 'sim2real_reference_v1'


def load_backend(spec, config):
    module, _, name = spec.partition(':')
    return getattr(importlib.import_module(module), name or 'Backend')(config)


def contract(backend):
    value = backend.contract()
    n, fps, names = value['history_frames'], value['fps'], value['joint_names']
    if (type(n) is not int or not 1 <= n <= 4096 or not math.isfinite(fps)
            or not 1 <= fps <= 120 or not isinstance(names, list) or not names
            or not all(isinstance(name, str) and name for name in names)
            or len(set(names)) != len(names)
            or value['representation'] != f'xyz_wxyz_q{len(names)}'):
        raise ValueError('Unsupported reference backend contract')
    return value


def handle(backend, message, metadata, observations=None):
    reply = dict(protocol=PROTOCOL, request_id=message.get('request_id'),
                 type=message.get('type'), ok=False)
    try:
        if message.get('protocol') != PROTOCOL:
            raise ValueError('Unsupported reference worker protocol')
        if message['type'] == 'metadata':
            reply.update(metadata)
        elif message['type'] == 'infer':
            history = poses(message['history'], metadata['joint_names'])
            if len(history) != metadata['history_frames']:
                raise ValueError('History length mismatch')
            for name in ('epoch', 'based_on_sequence', 'cutoff_ns'):
                if type(message[name]) is not int or message[name] < 0:
                    raise ValueError(f'Invalid {name}')
            if not isinstance(message['session'], str) or not isinstance(message['instruction'], str):
                raise ValueError('Invalid session or instruction')
            request = {**message, 'history': history}
            future = poses(backend.infer(request, observations or {}), metadata['joint_names'])
            if len(future) > 4096:
                raise ValueError('Oversized model horizon')
            reply.update(session=message['session'], epoch=message['epoch'],
                         based_on_sequence=message['based_on_sequence'], future=future.tolist())
        else:
            raise ValueError('Unknown worker request')
        reply['ok'] = True
    except Exception as error:
        reply['error'] = str(error)
    return reply


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True)
    args = parser.parse_args()
    with open(args.config) as source:
        config = yaml.safe_load(source)
    backend = load_backend(config['backend'], config.get('model', {}))
    metadata = contract(backend)
    sensors = None
    if config.get('observations', {}).get('topics'):
        from .observation import RosObservations
        sensors = RosObservations(config['observations'])
    context = zmq.Context()
    socket = context.socket(zmq.ROUTER)
    socket.setsockopt(zmq.LINGER, 0)
    socket.setsockopt(zmq.MAXMSGSIZE, 16*1024*1024)
    socket.setsockopt(zmq.SNDHWM, 2)
    socket.setsockopt(zmq.RCVHWM, 2)
    socket.bind(config.get('endpoint', 'tcp://127.0.0.1:15620'))
    running = True
    def stop(*_):
        nonlocal running
        running = False
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    try:
        while running:
            if not socket.poll(100):
                continue
            parts = socket.recv_multipart()
            if len(parts) != 2:
                continue
            identity, payload = parts
            try:
                request = msgpack.unpackb(payload, raw=False)
                reply = handle(backend, request, metadata, sensors.snapshot() if sensors else None)
                socket.send_multipart([identity, msgpack.packb(reply, use_bin_type=True)])
            except Exception:
                traceback.print_exc()
    finally:
        socket.close()
        context.term()
        if sensors:
            sensors.close()
        if hasattr(backend, 'close'):
            backend.close()


if __name__ == '__main__':
    main()
