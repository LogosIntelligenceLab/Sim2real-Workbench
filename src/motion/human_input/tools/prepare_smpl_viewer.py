"""Export the licensed neutral SMPL-H mesh for the display-only PICO viewer."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def prepare(model: Path, output: Path) -> None:
    with np.load(model, allow_pickle=False) as data:
        vertices = np.asarray(data['v_template'], dtype=np.float32)
        faces = np.asarray(data['f'], dtype=np.int32)
        weights = np.asarray(data['weights'], dtype=np.float32)
        joints = np.asarray(data['J_regressor'] @ vertices, dtype=np.float32)
        parents = np.asarray(data['kintree_table'][0], dtype=np.int32)
    parents[0] = -1
    if (vertices.shape != (6890, 3) or faces.shape != (13776, 3) or
            weights.shape != (6890, 52) or joints.shape != (52, 3) or parents.shape != (52,)):
        raise ValueError('Expected a neutral SMPL-H model with 6890 vertices and 52 joints')
    if not all(np.isfinite(array).all() for array in (vertices, weights, joints)):
        raise ValueError('Nonfinite SMPL-H geometry')
    if faces.min() < 0 or faces.max() >= len(vertices) or np.any(weights < 0):
        raise ValueError('Invalid SMPL-H topology or skin weights')
    if not np.allclose(weights.sum(axis=1), 1, atol=1e-5):
        raise ValueError('SMPL-H skin weights must sum to one')
    if any(not 0 <= parents[j] < j for j in range(1, 52)):
        raise ValueError('Invalid SMPL-H parent tree')
    output.mkdir(parents=True, exist_ok=True)
    mesh = output / 'mesh.npz'
    np.savez_compressed(mesh, vertices=vertices, faces=faces, weights=weights, joints=joints)
    manifest = dict(format='sim2real_smplh_viewer_v1',
        source_model=str(model.resolve()), source_sha256=hashlib.sha256(model.read_bytes()).hexdigest(),
        license='Existing user-provided SMPL-H asset; do not redistribute in Git',
        mesh_sha256=hashlib.sha256(mesh.read_bytes()).hexdigest(),
        joints=joints.tolist(), parents=parents.tolist())
    (output / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    print(f'Prepared SMPL-H viewer mesh: {mesh} ({mesh.stat().st_size} bytes)')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--out', type=Path, default=Path('checkpoints/smplh-viewer'))
    args = parser.parse_args()
    prepare(args.model, args.out)
