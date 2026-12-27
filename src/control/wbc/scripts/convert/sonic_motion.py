"""Convert official 50 Hz SONIC deployment CSVs to the native motion format.

The upstream reference/example CSVs use Isaac Lab joint order and wxyz roots.
The result shares the G1 motion container, in hardware joint order.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv_directory', type=Path)
    parser.add_argument('manifest', type=Path)
    parser.add_argument('destination', type=Path)
    args = parser.parse_args()
    cfg = yaml.safe_load(args.manifest.read_text())
    order = cfg['policy_to_robot']
    if sorted(order) != list(range(29)) or cfg['control_hz'] != 50:
        raise ValueError('Expected 50 Hz G1 manifest')
    arrays, hashes = {}, {}
    for name in ('joint_pos','joint_vel','body_pos','body_quat','body_lin_vel','body_ang_vel'):
        source = args.csv_directory/f'{name}.csv'
        arrays[name] = np.loadtxt(source, delimiter=',', skiprows=1)
        hashes[source.name] = hashlib.sha256(source.read_bytes()).hexdigest()
    pos, vel = np.empty_like(arrays['joint_pos']), np.empty_like(arrays['joint_vel'])
    pos[:, order], vel[:, order] = arrays['joint_pos'], arrays['joint_vel']
    values = np.c_[arrays['body_pos'][:, :3],arrays['body_quat'][:, :4],pos,
                   arrays['body_lin_vel'][:, :3],arrays['body_ang_vel'][:, :3],vel]
    if values.shape[1] != 71 or len(values)<2 or not np.isfinite(values).all():
        raise ValueError('Invalid motion arrays')
    norms = np.linalg.norm(values[:,3:7],axis=1)
    if np.max(np.abs(norms-1))>.001:
        raise ValueError('Invalid root quaternion')
    values[:,3:7] /= norms[:,None]
    args.destination.parent.mkdir(parents=True,exist_ok=True)
    with args.destination.open('w') as stream:
        stream.write(f'g1_motion_v1 50 {len(values)}\n')
        stream.write(' '.join(cfg['joint_names'])+'\n')
        np.savetxt(stream,values,fmt='%.9g')
    args.destination.with_suffix('.source.json').write_text(json.dumps(dict(
        source=str(args.csv_directory.resolve()), source_sha256=hashes, control_hz=50,
        frames=len(values), container='g1_motion_v1',
        sha256=hashlib.sha256(args.destination.read_bytes()).hexdigest()),indent=2)+'\n')
    print(args.destination, len(values), 'frames')


if __name__=='__main__':
    main()
