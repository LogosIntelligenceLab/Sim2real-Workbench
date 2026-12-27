"""Static bent-knee targets must settle without a heel/toe two-frame cycle."""
import json
from pathlib import Path
import subprocess
import sys

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation


def main(binary, directory):
    root = Path(directory).resolve()
    assets = root / 'checkpoints/umr-g1-smplh/manifest.json'
    reference_arrays = assets.parent / 'reference_arrays.npz'
    if not assets.is_file() or not reference_arrays.is_file():
        return 77
    manifest = json.loads(assets.read_text())
    arrays = np.load(reference_arrays)
    model_path = root / 'src/core/description/models/g1/simulation/empty.xml'
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    joint_ids = [model.joint(name).id for name in manifest['robot_joint_names']]
    joint_qpos = model.jnt_qposadr[joint_ids]
    feet = [model.body(name).id for name in
            ('left_ankle_roll_link', 'right_ankle_roll_link')]

    # A generic forward bend with flexed knees and asymmetric arms. Small
    # source-floor errors exercise contact with both heel and toe available.
    angles = np.zeros((52, 3))
    angles[:22] = [
        [.4, 2.4, 1.8], [-1., 0, .2], [-1.1, 0, -.1], [.7, 0, .1],
        [.9, .2, -.2], [.8, -.2, 0], [-.2, 0, 0], [-.2, .1, 0],
        [-.1, -.1, 0], [-.1, 0, .1], [0, 0, 0], [0, 0, 0],
        [0, -.3, -.2], [0, -.1, 0], [.1, .2, 0], [-.3, -.4, .1],
        [-.2, -.5, -.9], [-.1, 1.1, .7], [-.3, -.5, .3], [.3, 1., -.2],
        [-.7, .1, .3], [-.1, -.3, -.3],
    ]
    smpl_to_robot = Rotation.from_matrix([[0, 0, 1], [1, 0, 0], [0, 1, 0]])
    orientation = Rotation.from_rotvec(angles[0]) * smpl_to_robot.inv()
    defaults = json.loads((root / 'configs/robots/g1/retarget/umr.json').read_text())
    seed = [0, 0, .8, *orientation.as_quat()[[3, 0, 1, 2]],
            *defaults['default_joint_pos']]
    scale = manifest['robot_height_m'] / manifest['template_height_m']
    foot_vertices = np.isin(np.argmax(arrays['weights'], axis=1), [7, 8, 10, 11])

    for floor_error in (-.05, -.02, 0.):
        process = subprocess.Popen([binary, str(assets), str(model_path)],
                                   stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                   stderr=subprocess.PIPE, text=True)

        def request(frame):
            process.stdin.write(json.dumps(frame) + '\n')
            process.stdin.flush()
            response = process.stdout.readline()
            assert response, process.stderr.read()
            return json.loads(response)

        try:
            source = request(dict(action='pose', root=[0, 0, 1.],
                local_wxyz=Rotation.from_rotvec(angles).as_quat()[:, [3, 0, 1, 2]].tolist()))
            points = np.array(source['points']) * scale
            bottom = np.array(source['vertices'])[foot_vertices, 2].min() * scale
            points[:, 2] += floor_error - bottom
            positions = []
            for frame in range(100):
                result = request(dict(action='solve', points=points.tolist(),
                    normals=source['normals'], qpos=seed, reset=frame == 0))
                assert result['floor_clearance'] >= -1.1e-6, result['floor_clearance']
                pose = np.array(result['qpos'])
                data.qpos[:7] = pose[:7]
                data.qpos[joint_qpos] = pose[7:]
                mujoco.mj_kinematics(model, data)
                positions.append(data.xpos[feet].copy())
            steps = np.diff(np.array(positions)[-30:], axis=0)
            worst = float(np.linalg.norm(steps, axis=2).max())
            assert worst < .001, (floor_error, worst)
            print(f'floor error {floor_error:+.3f} m: settled foot step {worst * 1000:.4f} mm')
        finally:
            process.stdin.close()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            process.stdout.close()
            process.stderr.close()
    return 0


if __name__ == '__main__':
    sys.exit(main(*sys.argv[1:]))
