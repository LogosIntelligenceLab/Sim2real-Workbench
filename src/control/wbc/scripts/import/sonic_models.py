"""Import official SONIC models and extract the G1 encoder for native deployment.

Usage: python sonic_models.py ../sonic-checkpoints ../GR00T-WholeBodyControl
No training checkpoint, Python policy runtime, or network access is required.
The import tool requires onnx, onnxruntime, numpy, PyYAML, and a C++ compiler.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

import yaml

ROOT = Path(__file__).resolve().parents[5]
REVISION = '6733128a3d8a523b1418b06bca3cdf61c8b0987f'
HASHES = {
    'sonic_v1_1': {
        'model_encoder.onnx': 'fb97de22819b2057b41459802128d91723d91a25f0ad73e7bfc41a9cf8365bae',
        'model_decoder.onnx': '34bae8570d4a4421a5391a5c2befd745d4a02d182ec539e5f9da44c091c67509',
        'config.yaml': '66dea204cd1576789820be0df8ca29a02b578a69764e12587171b81b0f39c24a',
        'observation_config.yaml': '4a67713b310932e50aca81f19188c8d76013148e98b15c8b5bbea995f12e59f0',
    },
}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def official_parameters(repository):
    header = repository / 'gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/policy_parameters.hpp'
    text = header.read_text()
    defaults = text.split('default_angles = {', 1)[1].split('};', 1)[0]
    names = re.findall(r'//\s*(\w+_joint)', defaults)
    if len(names) != 29 or len(set(names)) != 29:
        raise ValueError('Official hardware joint names changed')
    # Evaluate the actual upstream C++ constants, including its float32 gains.
    code = '''#include <vector>
#include <iostream>
#include <iomanip>
#include HEADER
int main() {
  std::cout << std::setprecision(17);
  for(int i=0;i<29;++i)
    std::cout << default_angles[i] << ' ' << kps[i] << ' ' << kds[i] << ' '
              << g1_action_scale[i] << ' ' << mujoco_to_isaaclab[i] << '\\n';
}
'''.replace('HEADER', json.dumps(str(header.resolve())))
    with tempfile.TemporaryDirectory(prefix='sonic-parameters-') as temp:
        source, binary = Path(temp)/'parameters.cpp', Path(temp)/'parameters'
        source.write_text(code)
        subprocess.run(['c++', '-std=c++17', str(source), '-o', str(binary)], check=True)
        rows = [line.split() for line in subprocess.check_output([str(binary)], text=True).splitlines()]
    if len(rows) != 29:
        raise ValueError('Official parameter count changed')
    joints = {n: dict(zip(('default_pos', 'kp', 'kd', 'action_scale'), map(float, row[:4])))
              for n, row in zip(names, rows)}
    return header, names, joints, [int(row[4]) for row in rows]


def extract_g1_encoder(source, destination):
    """Keep the official G1 encoder + quantizer, removing unused mode branches."""
    import numpy as np
    import onnx
    from onnx import helper
    import onnxruntime as ort

    original = onnx.shape_inference.infer_shapes(onnx.load(source))
    branch = '/quantizer/Cast_output_0'
    model = onnx.utils.Extractor(original).extract_model(['obs_dict'], [branch])
    model.graph.initializer.append(helper.make_tensor('g1_flat_shape', onnx.TensorProto.INT64, [2], [1,64]))
    model.graph.node.append(helper.make_node('Reshape', [branch, 'g1_flat_shape'], ['encoded_tokens']))
    del model.graph.output[:]
    model.graph.output.append(helper.make_tensor_value_info('encoded_tokens', onnx.TensorProto.FLOAT, [1,64]))
    onnx.checker.check_model(model)
    onnx.save(model, destination)
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    sessions = [ort.InferenceSession(str(p), options, providers=['CPUExecutionProvider'])
                for p in (source, destination)]
    rng = np.random.default_rng(20261024)
    error = 0.
    for _ in range(20):
        value = rng.normal(0, .5, sessions[0].get_inputs()[0].shape).astype(np.float32)
        value[:, :4] = 0
        expected, actual = [s.run(None, {'obs_dict':value})[0] for s in sessions]
        error = max(error, float(np.max(np.abs(expected-actual))))
        np.testing.assert_allclose(actual, expected, atol=1e-6, rtol=1e-6)
    return dict(samples=20, mode='g1', max_abs_token_error=error, atol=1e-6, rtol=1e-6,
                transformation=f'Extract official {branch} and flatten to [1,64]',
                removed='Unused encoder branches; selected branch weights unchanged',
                onnx=onnx.__version__, onnxruntime=ort.__version__)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('checkpoints', type=Path)
    parser.add_argument('official_repository', type=Path)
    args = parser.parse_args()
    # Validate every input before changing any local deployment bundle.
    variant = 'sonic_v1_1'
    files = HASHES[variant]
    for name, digest in files.items():
        if sha(args.checkpoints/variant/name) != digest:
            raise ValueError(f'Unexpected official artifact: {variant}/{name}')
    header, names, joints, mapping = official_parameters(args.official_repository)
    commit = subprocess.check_output(['git', '-C', str(args.official_repository),
                                      'rev-parse', 'HEAD'], text=True).strip()
    target = ROOT/'checkpoints'
    target.mkdir(exist_ok=True)
    sums = target/'SHA256SUMS.txt'
    entries = {}
    if sums.exists():
        entries = {name: digest for digest, name in
                   (line.split() for line in sums.read_text().splitlines() if line.strip())}
    name = 'sonic-v1-1-g1'
    bundle = target/name
    bundle.mkdir(exist_ok=True)
    for filename in files:
        shutil.copy2(args.checkpoints/variant/filename, bundle/filename)
    encoder_name = 'model_g1_encoder.onnx'
    validation = extract_g1_encoder(bundle/'model_encoder.onnx', bundle/encoder_name)
    shutil.copy2(args.checkpoints/'LICENSE', bundle/'LICENSE')
    tuned = {joint: values.copy() for joint, values in joints.items()}
    for joint in ('left_ankle_pitch_joint', 'right_ankle_pitch_joint'):
        for gain in ('kp', 'kd'):
            tuned[joint][gain] *= 1.5
    cfg = dict(variant=variant, control_hz=50, encoder_mode='g1', future_frames=10,
               future_stride=5,
               orientation='robot_heading',
               joint_names=names, policy_to_robot=mapping, joints=tuned)
    (bundle/'policy.yaml').write_text(yaml.safe_dump(cfg, sort_keys=False))
    provenance = dict(model='nvidia/GEAR-SONIC', revision=REVISION, variant=variant,
                      official_commit=commit, parameter_header_sha256=sha(header),
                      upstream_hashes=files, export='Official g1 encoder branch and unmodified decoder',
                      encoder_validation=validation,
                      gains='Official defaults; ankle pitch Kp/Kd x1.5 for v1.1 only')
    (bundle/'SOURCE.json').write_text(json.dumps(provenance, indent=2)+'\n')
    local = {}
    for filename in (*files, encoder_name, 'policy.yaml', 'SOURCE.json', 'LICENSE'):
        digest = sha(bundle/filename)
        entries[f'{name}/{filename}'] = digest
        local[filename] = digest
    (bundle/'SHA256SUMS.txt').write_text(''.join(f'{v}  {k}\n' for k,v in local.items()))
    print(bundle)
    sums.write_text(''.join(f'{digest}  {name}\n' for name,digest in entries.items()))


if __name__ == '__main__':
    main()
