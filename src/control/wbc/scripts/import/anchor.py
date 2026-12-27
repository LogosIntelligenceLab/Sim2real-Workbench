"""Import the unmodified Anchor 1 release and its exact FK/motor contract.

python src/control/wbc/scripts/import/anchor.py SOURCE_ROOT
SOURCE_ROOT contains policy/anchor_1_release_v0 and deploy/src/g1/... .
The source may be a read-only copy. No TensorRT, CUDA or hardware is needed.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tarfile
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
import onnxruntime as ort
import yaml

ROOT = Path(__file__).resolve().parents[5]
RELEASE = 'policy/anchor_1_release_v0'
DEPLOY = 'deploy/src/g1/g1_deploy_onnx_ref'
# Both release manifests pin the complete encoder/decoder pair, FK and fixtures.
MANIFESTS = {
    '6ab14b067be7281ba7dc5145ecaab29776c8dfc571099288868d30dd0d4ebea0',  # original step 12000
    'e00da8250519e1e3ed70f3bf356c5028635b8010211ea39fa06ddf7cda15678b',  # public v0
}


def verify_release(bundle):
    path = bundle / 'model_manifest.json'
    if sha(path) not in MANIFESTS:
        raise ValueError('Unexpected Anchor release manifest')
    manifest = json.loads(path.read_text())
    for name, entry in manifest['files'].items():
        if Path(name).name != name or sha(bundle / name) != entry['sha256']:
            raise ValueError(f'Release checksum mismatch: {name}')
    return manifest


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def numeric_check(bundle):
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    enc, dec = [ort.InferenceSession(str(bundle / name), options, providers=['CPUExecutionProvider'])
                for name in ('encoder.onnx', 'decoder.onnx')]
    fixture = np.load(bundle / 'numeric_fixture.npz')
    manifest = json.loads((bundle / 'numeric_manifest.json').read_text())
    errors = {}
    for i in range(manifest['requirements']['samples']):
        token = enc.run(None, {'obs_dict': fixture['encoder_input'][i:i+1]})[0]
        np.testing.assert_array_equal(token, fixture['native_token'][i:i+1])
        for mode in ('reference', 'reconstructed'):
            obs = fixture[f'decoder_{mode}_input'][i:i+1].copy()
            obs[:, :64] = token
            outputs = dec.run(None, {'obs_dict': obs})
            for tensor, value in zip(dec.get_outputs(), outputs):
                expected = fixture[f'{mode}_native_{tensor.name}'][i:i+1]
                atol = (manifest['gates']['action_atol'] if tensor.name == 'action'
                        else manifest['feedback_diagnostics']['atol'])
                np.testing.assert_allclose(value, expected, rtol=0, atol=atol)
                key = f'{mode}/{tensor.name}'
                errors[key] = max(errors.get(key, 0), float(np.max(np.abs(value-expected))))
    return dict(samples=manifest['requirements']['samples'], token_bit_exact=True,
                max_abs_errors=errors, action_atol=manifest['gates']['action_atol'],
                diagnostic_atol=manifest['feedback_diagnostics']['atol'], rtol=0,
                onnxruntime=ort.__version__, provider='CPUExecutionProvider',
                scope='Packaged native synthetic fixture, no closed-loop or observation-adapter validation')


def motor_parameters(header):
    # Evaluate the actual release constants rather than reproducing them in Python.
    code = '''#include <vector>
#include <iostream>
#include <iomanip>
#include HEADER
int main(){std::cout<<std::setprecision(17);
for(int i=0;i<29;++i)std::cout<<g1_joint_names_hardware[i]<<' '<<default_angles[i]<<' '
<<kps[i]<<' '<<kds[i]<<' '<<g1_action_scale[i]<<' '<<mujoco_to_isaaclab[i]<<'\\n';}
'''.replace('HEADER', json.dumps(str(header.resolve())))
    with tempfile.TemporaryDirectory(prefix='anchor-parameters-') as temporary:
        source, binary = Path(temporary)/'parameters.cpp', Path(temporary)/'parameters'
        source.write_text(code)
        subprocess.run(['c++', '-std=c++17', str(source), '-o', str(binary)], check=True)
        rows = [line.split() for line in subprocess.check_output([str(binary)], text=True).splitlines()]
    if len(rows) != 29:
        raise ValueError('Release motor parameter count changed')
    names = [row[0] for row in rows]
    joints = {row[0]: dict(zip(('default_pos', 'kp', 'kd', 'action_scale'), map(float, row[1:5])))
              for row in rows}
    return names, joints, [int(row[5]) for row in rows]


def kinematics(xml):
    root = ET.parse(xml).getroot().find('worldbody/body')
    if root is None or root.get('name') != 'pelvis':
        raise ValueError('Release FK root changed')
    links = []
    def visit(body):
        for child in body.findall('body'):
            joint = child.find('joint')
            if joint is None or len(child.findall('joint')) != 1 or joint.get('type') != 'hinge':
                raise ValueError('Expected one hinge per release FK body')
            if joint.get('pos', '0 0 0') != '0 0 0' or float(joint.get('ref', '0')) != 0:
                raise ValueError('Unsupported nonzero release FK joint anchor/reference')
            numbers = lambda text: list(map(float, text.split()))
            links.append(dict(name=child.get('name'), parent=body.get('name'),
                              position=numbers(child.get('pos', '0 0 0')),
                              quaternion=numbers(child.get('quat', '1 0 0 0')),
                              joint=joint.get('name'), axis=numbers(joint.get('axis', '0 0 1'))))
            visit(child)
    visit(root)
    if len(links) != 29:
        raise ValueError('Release FK joint count changed')
    return dict(root='pelvis', links=links, source_xml_sha256=sha(xml))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('--destination', type=Path, default=ROOT/'checkpoints/anchor-1-release-v0')
    parser.add_argument('--source-host', default='local')
    parser.add_argument('--source-path', help='Original release repository path when importing a read-only copy')
    parser.add_argument('--source-revision', default='files pinned individually')
    args = parser.parse_args()
    bundle = args.source / RELEASE
    manifest = verify_release(bundle)
    contract = json.loads((bundle/'feedback_contract.json').read_text())
    names, joints, mapping = motor_parameters(args.source/DEPLOY/'include/policy_parameters.hpp')
    if [names[i] for i in mapping] != contract['fk']['joint_names']:
        raise ValueError('Release FK and motor joint order disagree')
    np.testing.assert_allclose([joints[n]['default_pos'] for n in contract['fk']['joint_names']],
                               contract['fk']['default_joint_pos'], rtol=0, atol=1e-7,
                               err_msg='Release motor defaults differ from decoder FK defaults')
    evidence = numeric_check(bundle)
    cfg = dict(contract='anchor_feedback_v1', robot='g1', control_hz=50,
               reference_frame='relocate', reference_steps=[0, 1, 2, 3],
               history_frames=10, error_source='reference', action_clip=20,
               joint_names=names, policy_joint_names=contract['fk']['joint_names'],
               policy_to_robot=mapping, joints=joints)
    kin = kinematics(bundle/'g1_29dof_validated_v1.xml')
    destination = args.destination.resolve()
    if destination.exists():
        raise FileExistsError(f'Refusing to overwrite deployment bundle: {destination}')
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='.anchor-import-', dir=destination.parent) as temporary:
        staged = Path(temporary)/'bundle'
        shutil.copytree(bundle, staged)
        (staged/'policy.yaml').write_text(yaml.safe_dump(cfg, sort_keys=False))
        (staged/'kinematics.yaml').write_text(yaml.safe_dump(kin, sort_keys=False))
        # Retain the header used to derive motor parameters and upstream notices.
        source_files = [f'{DEPLOY}/include/policy_parameters.hpp']
        source_files += ['LICENSE', 'NOTICE', 'LICENSES/Apache-2.0.txt', 'VERSION']
        with tarfile.open(staged/'source_snapshot.tar.gz', 'w:gz') as archive:
            for name in source_files:
                archive.add(args.source/name, arcname=name)
        provenance = dict(model=manifest['model'], step=manifest['step'],
                          checkpoint_sha256=manifest['checkpoint_sha256'],
                          source_host=args.source_host, source_path=args.source_path or str(args.source.resolve()),
                          source_revision=args.source_revision,
                          source_files={name: sha(args.source/name) for name in source_files},
                          release_manifest_sha256=sha(bundle/'model_manifest.json'),
                          transformation='Unmodified ONNX graphs; generated named motor and FK YAML from release C++/XML',
                          numeric_acceptance=evidence,
                          reproduce='python src/control/wbc/scripts/import/anchor.py SOURCE_ROOT --destination DESTINATION')
        (staged/'SOURCE.json').write_text(json.dumps(provenance, indent=2)+'\n')
        (staged/'SHA256SUMS.txt').write_text(''.join(f'{sha(path)}  {path.name}\n'
                                                   for path in sorted(staged.iterdir()) if path.is_file()))
        staged.rename(destination)
    print(json.dumps(dict(destination=str(destination), numeric=evidence), indent=2))


if __name__ == '__main__':
    main()
