"""Compare full Motion38 and qpos36 at equal noise and with recursive updates."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile

import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('probe', type=Path)
    parser.add_argument('artifact', type=Path)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--iterations', type=int, default=0)
    parser.add_argument('--cfg', type=float, default=1., choices=[1.])
    args = parser.parse_args()
    root = args.artifact
    if not (root/'manifest.yaml').exists():
        raise SystemExit(77)
    path = root/'cases.npz'
    if hashlib.sha256(path.read_bytes()).hexdigest() != json.loads((root/'source.json').read_text())['sha256']['cases.npz']:
        raise ValueError('Unknown source cases')
    data = np.load(path)
    cases = [dict(command=c.tolist(), noise=n.flatten().tolist(), history=h.tolist(), reset=not recursive or i % 8 == 0,
                  style=str(data['style'][i]), cfg=float(data['cfg'][i]), gain=float(data['gain'][i]))
             for recursive in (False, True)
             for i, (c, n, h) in enumerate(zip(data['command'], data['noise'], data['history']))]
    with tempfile.TemporaryDirectory() as tmp:
        src, dst = Path(tmp)/'in.json', Path(tmp)/'out.json'
        src.write_text(json.dumps(dict(cases=cases, iterations=args.iterations, cfg=args.cfg)))
        subprocess.run([args.probe, root/'manifest.yaml', src, dst], check=True)
        result = json.loads(dst.read_text())
    report = dict(limits=dict(encoded=1e-4, normalized=.001, future=.001, recursive_future=.01, deadline_ms=100))
    for name in ['encoded', 'normalized', 'future']:
        truth = data[name].astype(float)
        values = np.array([c[name] for c in result['cases']]).reshape((2, *truth.shape))
        if name == 'future':
            q = values[..., 3:7]
            q[np.sum(q*truth[..., 3:7], axis=-1) < 0] *= -1
        for key, x in zip((name, 'recursive_'+name), values):
            report[key] = float(np.max(np.abs(x-truth)))
    if args.iterations:
        ms = np.array(result['ms'])
        report.update(cfg=args.cfg, iterations=len(ms), p50_ms=float(np.median(ms)), p99_ms=float(np.percentile(ms, 99)),
                      max_ms=float(ms.max()), misses=int(np.count_nonzero(ms >= 100)))
    report['passed'] = all(report[k] < limit for k, limit in report['limits'].items() if k != 'deadline_ms')
    report['passed'] &= not report.get('misses', 0)
    print(json.dumps(report, indent=2))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps({**report, 'ms': result.get('ms', [])}, indent=2))
    if not report['passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
