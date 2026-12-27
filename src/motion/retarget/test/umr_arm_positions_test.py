"""Measured arms follow XYZ, preserve hand anatomy, and have no floor target."""
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
from scipy.spatial.transform import Rotation


def main(binary, directory):
    root = Path(directory).resolve()
    manifest = root / 'checkpoints/umr-g1-smplh/manifest.json'
    if not manifest.is_file():
        return 77
    model = root / 'src/core/description/models/g1/simulation/empty.xml'
    process = subprocess.Popen([binary, str(manifest), str(model)],
                               stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)

    def request(frame):
        process.stdin.write(json.dumps(frame) + '\n')
        process.stdin.flush()
        line = process.stdout.readline()
        assert line, 'Native probe stopped'
        return {k: np.array(v) for k, v in json.loads(line).items()}

    try:
        rng = np.random.default_rng(547)
        for angles in (np.zeros((52, 3)), rng.normal(0, .3, (52, 3))):
            frame = dict(action='pose', root=[.1, -.2, .8],
                         local_wxyz=Rotation.from_rotvec(angles).as_quat()[:, [3, 0, 1, 2]].tolist())
            original = request(frame)
            arms = original['joints'][16:22].copy()
            identity = request(dict(frame, arm_positions=arms.tolist()))
            for name in original:
                np.testing.assert_allclose(identity[name], original[name], atol=2e-7, rtol=0)
            arms += rng.normal(0, .025, (6, 3))
            # Exercise reaching well above and below the floor without snapping.
            arms[4:, 2] = [-.04, .6]
            fitted = request(dict(frame, arm_positions=arms.tolist()))
            np.testing.assert_array_equal(fitted['joints'][16:22], arms)
            np.testing.assert_array_equal(fitted['joints'][:16], original['joints'][:16])
            for wrist, fingers in ((20, slice(22, 37)), (21, slice(37, 52))):
                np.testing.assert_allclose(fitted['joints'][fingers] - fitted['joints'][wrist],
                                           original['joints'][fingers] - original['joints'][wrist],
                                           atol=1e-12, rtol=0)
            shift = np.array([-.3, .25, .4])
            shifted = request(dict(frame, root=(np.array(frame['root']) + shift).tolist(),
                                   arm_positions=(arms + shift).tolist()))
            for name in ('vertices', 'joints', 'points'):
                np.testing.assert_allclose(shifted[name], fitted[name] + shift, atol=2e-7, rtol=0)
            # Float32 skin weights sum to one within ~1e-7; small triangles
            # amplify that translation roundoff when normals are recomputed.
            np.testing.assert_allclose(shifted['normals'], fitted['normals'], atol=2e-5, rtol=0)
            np.testing.assert_allclose(np.linalg.norm(fitted['normals'], axis=1), 1, atol=1e-12)
            for gain in (1.1, 1.3, 1.5):
                extended = request(dict(frame, arm_positions=arms.tolist(), arm_reach_scale=gain))
                np.testing.assert_array_equal(extended['joints'][:18], fitted['joints'][:18])
                for side in (0, 1):
                    shoulder = arms[side]
                    for joint in (18 + side, 20 + side):
                        np.testing.assert_allclose(extended['joints'][joint] - shoulder,
                                                   gain * (fitted['joints'][joint] - shoulder), atol=1e-12)
                    fingers = slice(22, 37) if side == 0 else slice(37, 52)
                    wrist = 20 + side
                    np.testing.assert_allclose(extended['joints'][fingers] - extended['joints'][wrist],
                                               fitted['joints'][fingers] - fitted['joints'][wrist], atol=1e-12)
        print('Measured XYZ, unchanged torso/leg joints, rigid hand bones, identity and translation equivariance passed')
    finally:
        process.stdin.close()
        process.wait(timeout=15)
    return process.returncode


if __name__ == '__main__':
    sys.exit(main(*sys.argv[1:]))
