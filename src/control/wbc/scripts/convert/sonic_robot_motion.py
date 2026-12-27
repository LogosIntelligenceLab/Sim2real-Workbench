"""Convert an official G1 robot PKL into a native 50 Hz motion."""
import argparse
import hashlib
import json
from pathlib import Path

import joblib
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('robot', type=Path)
    parser.add_argument('manifest', type=Path)
    parser.add_argument('destination', type=Path)
    args = parser.parse_args()
    # Verify the official sample before deserializing it.
    digest = hashlib.sha256(args.robot.read_bytes()).hexdigest()
    if digest != '005aaba3906fa6b99a8b4e89e9d01845d90c5699abf0b5072cc07b099e894f2b':
        raise ValueError('Expected the verified official G1 walking sample')
    robot = next(iter(joblib.load(args.robot).values()))
    names = yaml.safe_load(args.manifest.read_text())['joint_names']
    values = resample(robot)
    if len(names) != 29:
        raise ValueError('Expected G1 hardware joint names')
    args.destination.parent.mkdir(parents=True, exist_ok=True)
    with args.destination.open('w') as stream:
        stream.write(f'g1_motion_v1 50 {len(values)}\n')
        stream.write(' '.join(names) + '\n')
        np.savetxt(stream, values, fmt='%.9g')
    args.destination.with_suffix('.source.json').write_text(json.dumps(dict(
        robot=str(args.robot.resolve()), frames=len(values), control_hz=50, source_sha256=digest,
        robot_quaternion='Source xyzw to native wxyz, quaternion Slerp to 50 Hz'), indent=2) + '\n')
    print(args.destination, len(values))


def resample(robot):
    fps = float(robot['fps'])
    if not np.isfinite(fps) or fps <= 0 or len(robot['dof']) < 2:
        raise ValueError('Invalid source timing')
    source = np.arange(len(robot['dof'])) / fps
    times = np.arange(int(np.floor(source[-1] * 50)) + 1) / 50
    if len(times) < 2:
        raise ValueError('Robot motion needs at least two frames')

    def interpolate(array):
        return np.stack([np.interp(times, source, v) for v in np.asarray(array).T], axis=-1)

    joints = interpolate(robot['dof'])
    xyz = interpolate(robot['root_trans_offset'])
    root = Slerp(source, Rotation.from_quat(robot['root_rot']))(np.minimum(times, source[-1]))
    q = root.as_quat()[:, [3, 0, 1, 2]]
    angular = np.empty((len(times), 3))
    angular[:-1] = (root[1:] * root[:-1].inv()).as_rotvec() / .02
    angular[-1] = angular[-2]
    values = np.c_[xyz, q, joints, np.gradient(xyz, .02, axis=0), angular,
                   np.gradient(joints, .02, axis=0)]
    if values.shape[1] != 71 or not np.isfinite(values).all():
        raise ValueError('Invalid G1 robot motion')
    return values


if __name__ == '__main__':
    main()
