"""Template arm morphology: unchanged support/body, rigid hands, full LBS parity."""
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
from scipy.spatial.transform import Rotation


def reference_pose(arrays, scale, local, root):
    """Rest-space affine skin deformation followed by homogeneous-matrix LBS."""
    parents = arrays['parents'].astype(int)
    original = arrays['joints'].astype(float)
    weights = arrays['weights'].astype(float)
    joints = original.copy()
    affine = np.tile(np.eye(4), (52, 1, 1))
    for j in range(1, 52):
        factor = scale if j in (18, 19, 20, 21) else 1.
        joints[j] = joints[parents[j]] + factor * (original[j] - original[parents[j]])
    for j in (16, 17, 18, 19):
        direction = original[j + 2] - original[j]
        direction /= np.linalg.norm(direction)
        affine[j, :3, :3] += (scale - 1) * np.outer(direction, direction)
    affine[:, :3, 3] = joints - np.einsum('nij,nj->ni', affine[:, :3, :3], original)
    skin = np.einsum('vj,jab->vab', weights, affine)
    vertices = np.c_[arrays['vertices'], np.ones(len(weights))]
    vertices = np.einsum('vab,vb->va', skin, vertices)[:, :3]
    feature = (local[1:] - np.eye(3)).reshape(-1).astype(np.float32)
    correction = (arrays['posedirs'] @ feature).reshape(-1, 3)
    vertices += np.einsum('vab,vb->va', skin[:, :3, :3], correction)
    transforms = np.tile(np.eye(4), (52, 1, 1))
    transforms[:, :3, :3] = local
    transforms[0, :3, 3] = root
    for j in range(1, 52):
        transforms[j, :3, 3] = joints[j] - joints[parents[j]]
        transforms[j] = transforms[parents[j]] @ transforms[j]
    posed_joints = transforms[:, :3, 3].copy()
    transforms[:, :3, 3] -= np.einsum('jab,jb->ja', transforms[:, :3, :3], joints)
    skin = np.einsum('vj,jab->vab', weights, transforms)
    posed_vertices = np.einsum('vab,vb->va', skin, np.c_[vertices, np.ones(len(weights))])[:, :3]
    return posed_vertices, posed_joints


def main(binary, directory):
    root = Path(directory).resolve()
    manifest = root / 'checkpoints/umr-g1-smplh/manifest.json'
    asset_path = manifest.parent / 'reference_arrays.npz'
    if not manifest.is_file() or not asset_path.is_file():
        return 77
    arrays = np.load(asset_path)
    model = root / 'src/core/description/models/g1/simulation/empty.xml'
    rng = np.random.default_rng(863)
    poses = [np.zeros((52, 3)), rng.normal(0, .3, (52, 3))]
    for angle in (-np.pi / 2, np.pi / 2):
        aa = np.zeros((52, 3))
        aa[16, 2], aa[17, 2] = angle, -angle
        poses.append(aa)
    processes = []
    results = {}
    try:
        for scale in (1., 1.06, 1.2, 1.35, 1.5):
            process = subprocess.Popen([binary, str(manifest), str(model), '15', str(scale)],
                                       stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                       stderr=subprocess.PIPE, text=True)
            processes.append(process)
            results[scale] = []
            for aa in poses:
                local = Rotation.from_rotvec(aa).as_matrix()
                origin = np.array([.1, -.2, .9])
                request = dict(action='pose', root=origin.tolist(),
                               local_wxyz=Rotation.from_matrix(local).as_quat()[:, [3, 0, 1, 2]].tolist())
                process.stdin.write(json.dumps(request) + '\n')
                process.stdin.flush()
                line = process.stdout.readline()
                assert line, process.stderr.read()
                actual = json.loads(line)
                vertices, joints = reference_pose(arrays, scale, local, origin)
                np.testing.assert_allclose(actual['vertices'], vertices, atol=2e-6, rtol=0)
                np.testing.assert_allclose(actual['joints'], joints, atol=1e-10, rtol=0)
                points = np.einsum('nk,nkj->nj', arrays['source_bary'], vertices[arrays['source_faces']])
                np.testing.assert_allclose(actual['points'], points, atol=2e-6, rtol=0)
                np.testing.assert_allclose(np.linalg.norm(actual['normals'], axis=1), 1, atol=1e-12)
                results[scale].append(actual)

        parents = arrays['parents'].astype(int)
        unchanged = np.flatnonzero(arrays['weights'][:, 16:].sum(axis=1) == 0)
        for scale in (1.06, 1.2, 1.35, 1.5):
            for original, scaled in zip(results[1.], results[scale]):
                before, after = np.array(original['joints']), np.array(scaled['joints'])
                # Shoulder position and every root/body/leg joint stay fixed.
                np.testing.assert_array_equal(before[:18], after[:18])
                np.testing.assert_array_equal(np.array(original['vertices'])[unchanged],
                                              np.array(scaled['vertices'])[unchanged])
                old_lengths = np.linalg.norm(before[1:] - before[parents[1:]], axis=1)
                new_lengths = np.linalg.norm(after[1:] - after[parents[1:]], axis=1)
                factors = np.ones(51)
                factors[np.array([18, 19, 20, 21]) - 1] = scale
                np.testing.assert_allclose(new_lengths, old_lengths * factors, atol=1e-12)
                # Fingers move with their wrists; hand bones retain their size.
                assert np.max(abs(new_lengths[21:] - old_lengths[21:])) < 1e-12
        # The same calibration extends down and up, rather than adding a world-Z offset.
        for index in (2, 3):
            before, after = results[1.][index], results[1.06][index]
            delta = np.array(after['joints'])[[20, 21]] - np.array(before['joints'])[[20, 21]]
            assert np.all(delta[:, 1] < 0) if index == 2 else np.all(delta[:, 1] > 0)
        print('arm scale: full LBS parity, unchanged support/body, rigid hand bones, all-direction reach passed')
    finally:
        for process in processes:
            process.stdin.close()
            process.wait(timeout=5)
            process.stdout.close()
            process.stderr.close()
    for scale in ('nan', 'inf', '.99', '1.51'):
        result = subprocess.run([binary, str(manifest), str(model), '15', scale],
                                input='', capture_output=True, text=True, timeout=10)
        assert result.returncode != 0 and 'template_arm_scale' in result.stderr
    return 0


if __name__ == '__main__':
    sys.exit(main(*sys.argv[1:]))
