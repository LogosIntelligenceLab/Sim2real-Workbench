"""Compare the saved Workbench selection with its read-only CLI, without hardware."""
import json
import os
from pathlib import Path
from isolated_configs import config_workspace
import shutil
import socket
import subprocess
import sys
import tempfile
import time
from urllib.request import Request, urlopen

import yaml


def main(binary, workspace, mode=None):
    assert mode in (None, '--native')
    root = Path(workspace).resolve()
    with tempfile.TemporaryDirectory(prefix='workbench-check-') as temporary:
        base = Path(temporary)
        root = config_workspace(root, base)
        state = base / 'state'
        state.mkdir()
        env = dict(os.environ, SIM2REAL_WORKSPACE=str(root), ROS_DOMAIN_ID='183', ROS_LOCALHOST_ONLY='1', SIM2REAL_ROBOT='g1',
                   SIM2REAL_RETARGET_CONFIG=str(root / 'configs/robots/g1/retarget/gmr.json'))
        env.pop('CYCLONEDDS_URI', None)
        env.pop('SIM2REAL_REFERENCE_CONFIG', None)
        env.pop('SIM2REAL_WBC_CONFIG', None)
        with socket.socket() as sock:
            sock.bind(('127.0.0.1', 0))
            port = sock.getsockname()[1]
        cli = [binary, '--state-dir', str(state)]
        server = subprocess.Popen([*cli, '--port', str(port), '--collections-dir', str(base/'data')], env=env)

        def api(path, body=None):
            data = None if body is None else json.dumps(body).encode()
            with urlopen(Request(f'http://127.0.0.1:{port}/api/{path}', data=data,
                                 headers={'Content-Type': 'application/json'}), timeout=70) as response:
                return json.load(response)

        def compare(expected):
            response = api('preflight', {})
            before = {p: p.read_bytes() for p in state.glob('*.json')}
            result = subprocess.run([*cli, '--preflight', '--json'], env=env, capture_output=True,
                                    text=True, timeout=70)
            assert result.returncode == (0 if expected is None else 1), (response, result.stderr)
            assert response['ready'] == (expected is None), response
            assert json.loads(result.stdout) == response, result.stdout
            assert before == {p: p.read_bytes() for p in state.glob('*.json')}
            if expected is None:
                assert not response['issues']
            else:
                assert expected in [i['code'] for i in response['issues']], response
            assert all(i['path'] and i['fix'] for i in response['issues'])
            return response

        fixture = root / 'configs/robots/g1/wbc' / f'g1_preflight_{base.name}.yml'
        try:
            for _ in range(120):
                try:
                    api('status')
                    break
                except OSError:
                    assert server.poll() is None
                    time.sleep(.05)
            profile = yaml.safe_load((root / 'configs/robots/g1/wbc/mimiclite_v1_1.yaml').read_text())
            for name, policy in profile['policies'].items():
                policy['policy_config'] = str(base / 'model files' / name / 'policy.yaml')
            fixture.write_text(yaml.safe_dump(profile))
            for assembly, asset in [('g1', 'g1_29dof'), ('g1_revo2', 'g1_29dof_revo2')]:
                target = dict(target='simulator', assembly=assembly)
                api('target', target)
                api('wbc/config', dict(target, config=fixture.name))
                report = compare('missing_model')
                assert report['realtime'] == 'not_required'
                assert report['asset'] == asset and report['reference_policy'] == 'mimiclite'
                assert {p['name'] for p in report['policies']} == {'velocity', 'mimiclite'}
                assert {i['path'] for i in report['issues']} == {
                    p['policy_config'] for p in profile['policies'].values()}
            # Switching modes is lazy, so Retarget never needs a Planner artifact.
            command = api('status')['modules']['retarget']['command']
            assert '--preload-planner' not in command
            if mode == '--native':
                # Copy only the files we modify. Do not touch shared model downloads.
                api('target', dict(target='simulator', assembly='g1'))
                selected = base / 'mimiclite'
                selected.mkdir()
                bundle = root / 'checkpoints/mimic-lite/v1_1'
                for name in ('policy.yaml', 'SHA256SUMS.txt', 'SHA256SUMS'):
                    if (bundle/name).is_file():
                        shutil.copyfile(bundle/name, selected/name)
                profile = yaml.safe_load((root / 'configs/robots/g1/wbc/mimiclite_v1_1.yaml').read_text())
                profile['policies']['mimiclite']['policy_config'] = str(selected/'policy.yaml')
                fixture.write_text(yaml.safe_dump(profile))
                model = selected/'policy.onnx'
                assert any(i['path'] == str(model) for i in compare('missing_model')['issues'])
                model.write_bytes(b'corrupt')
                compare('check_failed')
                shutil.copyfile(bundle/'policy.onnx', model)
                compare(None)
                print('Native CLI and API agreed on missing, corrupted and restored G1 policies')
            # Simulate an edited or removed profile after it has been selected.
            fixture.write_text('robot: foreign\n')
            compare('incompatible')
            fixture.unlink()
            compare('missing_config')
            current = api('status')
            assert current["assembly"] == ("g1" if mode == "--native" else "g1_revo2")
            assert not any(module['active'] for module in current['modules'].values())
        finally:
            fixture.unlink(missing_ok=True)
            server.terminate()
            server.wait(timeout=10)


if __name__ == '__main__':
    main(*sys.argv[1:])
