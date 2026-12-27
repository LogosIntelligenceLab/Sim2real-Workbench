"""Anchor feedback selection, corruption rejection and clipped-action history."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

import numpy as np
import yaml


def main(binary, workspace, reference_test):
    root = Path(workspace).resolve()
    bundle = root/'checkpoints/anchor-1-release-v0'
    name = 'anchor_1.yaml'
    with tempfile.TemporaryDirectory(prefix='anchor-package-') as temporary:
        base = Path(temporary)
        package = base/'bundle'
        shutil.copytree(bundle, package)
        cfg = yaml.safe_load((root/'configs/robots/g1/wbc'/name).read_text())
        cfg['policies']['velocity']['policy_config'] = str(root/'checkpoints/velocity/policy.yaml')
        cfg['policies']['anchor']['policy_config'] = str(package/'policy.yaml')
        selected = base/'wbc.yaml'
        selected.write_text(yaml.safe_dump(cfg, sort_keys=False))
        for mode in ('reference', 'reconstructed'):
            cfg['policies']['anchor']['error_source'] = mode
            selected.write_text(yaml.safe_dump(cfg, sort_keys=False))
            subprocess.run([binary, '--config', str(selected), '--check'],
                           capture_output=True, text=True, check=True, timeout=20)
        cfg['policies']['anchor']['error_source'] = 'invalid'
        selected.write_text(yaml.safe_dump(cfg, sort_keys=False))
        result = subprocess.run([binary, '--config', str(selected), '--check'],
                                capture_output=True, text=True, timeout=20)
        assert result.returncode != 0 and 'Invalid Anchor error_source' in result.stderr, result.stderr
        cfg['policies']['anchor']['error_source'] = 'reference'
        selected.write_text(yaml.safe_dump(cfg, sort_keys=False))
        for filename in ('policy.yaml', 'encoder.onnx', 'decoder.onnx', 'kinematics.yaml', 'feedback_contract.json'):
            path = package/filename
            original = path.read_bytes()
            path.write_bytes(b'corrupt')
            result = subprocess.run([binary, '--config', str(selected), '--check'],
                                    capture_output=True, text=True, timeout=20)
            assert result.returncode != 0 and 'checksum mismatch' in result.stderr, result.stderr
            path.write_bytes(original)
        sums = package/'SHA256SUMS.txt'
        cfg['policies']['anchor']['reference_kind'] = 'smpl'
        selected.write_text(yaml.safe_dump(cfg, sort_keys=False))
        result = subprocess.run([binary, '--config', str(selected), '--check'],
                                capture_output=True, text=True, timeout=20)
        assert result.returncode != 0 and 'Invalid reference_kind' in result.stderr, result.stderr
        del cfg['policies']['anchor']['reference_kind']
        selected.write_text(yaml.safe_dump(cfg, sort_keys=False))
        sums.unlink()
        result = subprocess.run([binary, '--config', str(selected), '--check'],
                                capture_output=True, text=True, timeout=20)
        assert result.returncode != 0 and 'checksum is missing' in result.stderr, result.stderr

        try:
            import onnx
            from onnx import TensorProto, helper, numpy_helper
        except ModuleNotFoundError:
            print('Anchor feedback and checksum checks passed. Install onnx for the synthetic decoder check.')
            return
        # Deliberately saturate both sides of the action limit with a tiny model.
        # This exercises target decoding and the following step's history even
        # when the release fixture itself has no saturated actions.
        raw = np.linspace(-40, 40, 29, dtype=np.float32)[None]
        values = dict(action=raw, feedback_reconstructed_near=np.zeros((1,180), np.float32),
                      feedback_selected_near=np.zeros((1,180), np.float32),
                      feedback_error=np.zeros((1,144), np.float32))
        graph = helper.make_graph(
            [helper.make_node('Constant', [], [n], value=numpy_helper.from_array(v)) for n,v in values.items()],
            'synthetic_saturation_test', [helper.make_tensor_value_info('obs_dict', TensorProto.FLOAT, [1,1319])],
            [helper.make_tensor_value_info(n, TensorProto.FLOAT, list(v.shape)) for n,v in values.items()])
        model = helper.make_model(graph, opset_imports=[helper.make_opsetid('', 17)])
        model.ir_version = 9
        onnx.save(model, package/'decoder.onnx')
        policy = yaml.safe_load((package/'policy.yaml').read_text())
        defaults = np.array([policy['joints'][n]['default_pos'] for n in policy['joint_names']], np.float32)
        scales = np.array([policy['joints'][n]['action_scale'] for n in policy['joint_names']], np.float32)
        mapping = np.array(policy['policy_to_robot'])
        result = subprocess.run([reference_test, package / 'policy.yaml'], check=True,
                                capture_output=True, text=True, timeout=20)
        samples = np.fromstring(result.stdout, sep=' ', dtype=np.float32)
        clipped = np.clip(raw[0], -20, 20)
        expected = defaults.copy()
        expected[mapping] += scales[mapping] * clipped
        np.testing.assert_allclose(samples[:29], expected, atol=2e-6, rtol=0)
        history = samples[29:].reshape(10, 29)
        np.testing.assert_array_equal(history[-1], clipped)
        np.testing.assert_array_equal(history[:-1], 0)
    print('Anchor feedback, corruption rejection, action saturation and history passed')


if __name__ == '__main__':
    main(*sys.argv[1:])
