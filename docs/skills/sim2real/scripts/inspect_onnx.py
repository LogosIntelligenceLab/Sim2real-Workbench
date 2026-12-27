"""Inspect ONNX metadata and explicitly supplied artifacts; no inference or device I/O."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import platform
import sys


def digest(path):
    result = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            result.update(chunk)
    return result.hexdigest()


def describe(tensor):
    shape = tensor.shape
    static = isinstance(shape, list) and all(
        isinstance(dim, int) and dim >= 0 for dim in shape)
    return dict(name=tensor.name, shape=shape, dtype=tensor.type,
                static_shape=static, elements=math.prod(shape) if static else None)


def inspect(model, artifacts):
    paths = list(dict.fromkeys(path.resolve() for path in [model, *artifacts]))
    for path in paths:
        if not path.is_file():
            raise ValueError(f'Missing artifact: {path}')
    try:
        import onnxruntime as ort
    except ImportError as error:
        raise RuntimeError('Install onnxruntime in the chosen inspection environment') from error
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    options.inter_op_num_threads = 1
    session = ort.InferenceSession(str(model.resolve()), options,
                                  providers=['CPUExecutionProvider'])
    return dict(
        model=str(model.resolve()), architecture=platform.machine(),
        python_version=platform.python_version(), onnxruntime_version=ort.__version__,
        providers=session.get_providers(),
        artifacts=[dict(path=str(path), bytes=path.stat().st_size, sha256=digest(path))
                   for path in paths],
        inputs=[describe(tensor) for tensor in session.get_inputs()],
        outputs=[describe(tensor) for tensor in session.get_outputs()],
        external_tensor_data='Not inventoried automatically; supply external files with --artifact',
        validation_scope='CPU metadata loading only; no inference, adapter compatibility or behavior validation')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', type=Path, help='Explicit ONNX model path')
    parser.add_argument('--artifact', type=Path, action='append', default=[],
                        help='Companion file to inventory and hash; repeat as needed')
    parser.add_argument('--out', type=Path, help='Optional JSON report path')
    args = parser.parse_args()
    try:
        if args.out and args.out.resolve() in {
                path.resolve() for path in [args.model, *args.artifact]}:
            raise ValueError('Report path must differ from input artifact paths')
        report = inspect(args.model, args.artifact)
        encoded = json.dumps(report, ensure_ascii=False, indent=2)+'\n'
        if args.out:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(encoded, encoding='utf-8')
    except Exception as error:
        print(f'ONNX inspection failed: {error}', file=sys.stderr)
        return 1
    print(encoded, end='')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
