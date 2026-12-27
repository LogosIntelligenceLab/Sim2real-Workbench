"""Arm refinement must preserve the original UMR pelvis, legs and waist."""
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np
from scipy.spatial.transform import Rotation


def main(binary, probe, directory):
    root = Path(directory).resolve()
    manifest = root / 'checkpoints/umr-g1-smplh/manifest.json'
    if not manifest.is_file():
        return 77
    model = root / 'src/core/description/models/g1/simulation/empty.xml'
    config = json.loads((root / 'configs/robots/g1/retarget/umr.json').read_text())
    config['umr'].update(assets=str(manifest), robot_model=str(model))
    angles = np.zeros((52, 3))
    angles[0] = [np.pi / 2, 0, 0]
    angles[[1, 2], 0] = -.65
    angles[[4, 5], 0] = 1.1
    angles[[7, 8], 0] = -.45
    angles[16] = [.1, -.2, -.8]
    angles[17] = [-.1, .2, .8]
    rotations = Rotation.from_rotvec(angles)
    pose = dict(action='pose', root=[0, 0, .85],
                local_wxyz=rotations.as_quat()[:, [3, 0, 1, 2]].tolist())
    result = subprocess.run([probe, str(manifest), str(model)],
                            input=json.dumps(pose) + '\n', text=True,
                            capture_output=True, check=True)
    joints = np.array(json.loads(result.stdout)['joints'])[:24]
    parents = [-1, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 9, 9, 12, 13, 14, 16, 17, 18, 19]
    global_rotations = []
    for i, parent in enumerate(parents):
        global_rotations.append(rotations[i] if parent < 0 else global_rotations[parent] * rotations[i])
    basis = Rotation.from_quat([0, 1, 0, 0])
    quats = np.array([(r * basis.inv()).as_quat() for r in global_rotations] +
                     [[0, 0, 0, 1]] * 2)
    frames = []
    for i in range(8):
        xyz = joints.copy()
        xyz[:, :2] += [i * .006, -i * .003]
        # Different measured arms, while rotations and the entire baseline
        # trajectory remain shared. Include reset, new stream and reseeding.
        xyz[18:22, 2] -= .04 + .005 * i
        frame = dict(poses=np.column_stack((xyz, quats)).tolist(), height=1.8,
                     time_ns=(i + 1) * 20000000, body_time_ns=(i + 1) * 20000000,
                     stream_id='a' if i < 5 else 'b', reset=i in (0, 3))
        if i == 6:
            frame['qpos'] = [0, 0, .75, 1, 0, 0, 0, *config['default_joint_pos']]
        frames.append(frame)
    payload = ''.join(json.dumps(frame) + '\n' for frame in frames)
    with tempfile.TemporaryDirectory(prefix='umr-preserve-base-') as tmp:
        def replay(c, name):
            path = Path(tmp) / (name + '.json')
            path.write_text(json.dumps(c))
            result = subprocess.run([binary, str(path)], input=payload, text=True,
                                    capture_output=True, check=True)
            return np.array([json.loads(line)['qpos'] for line in result.stdout.splitlines()])

        original = replay(config, 'original')
        for gain, weight in ((1., 1.), (1.35, 10.)):
            enhanced = copy.deepcopy(config)
            enhanced['umr'].update(preserve_base_pose=True, source_arm_positions=True,
                                   source_arm_reach_scale=gain, hand_point_cost_scale=weight,
                                   ignore_hand_floor_collision=True, ignore_hand_ground_contact=True,
                                   smooth_cost=10., temporal_smooth_cost=5., global_step_size=.05,
                                   pose_init_iters=30)
            actual = replay(enhanced, f'gain-{gain}')
            np.testing.assert_array_equal(actual[:, :22], original[:, :22])
            assert np.isfinite(actual).all()
            assert np.max(abs(actual[:, 22:] - original[:, 22:])) > .01
    print('Original pelvis/legs/waist preserved exactly across arm targets, history, resets and reseeding')
    return 0


if __name__ == '__main__':
    sys.exit(main(*sys.argv[1:]))
