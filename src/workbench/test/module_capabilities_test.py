"""Exercise discovery with unfamiliar backend IDs, no hardware or model downloads."""

import json
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from workbench_fixture import install_test_modules


def main(binary):
    with tempfile.TemporaryDirectory(prefix='workbench-modules-') as directory:
        root = Path(directory)
        env, descriptor = install_test_modules(root)
        with socket.socket() as sock:
            sock.bind(('127.0.0.1', 0))
            port = sock.getsockname()[1]

        def api(path='status', payload=None):
            body = None if payload is None else json.dumps(payload).encode()
            req = Request(f'http://127.0.0.1:{port}/api/{path}', data=body,
                          headers={'Content-Type': 'application/json'})
            with urlopen(req, timeout=10) as response:
                return json.load(response)

        server = subprocess.Popen([binary, '--preset', 'teleop', '--host', '127.0.0.1', '--port', str(port),
                                   '--state-dir', str(root / 'state'), '--collections-dir', str(root / 'data')],
                                  env=env)
        try:
            for _ in range(150):
                try:
                    status = api()
                    break
                except HTTPError:
                    raise
                except OSError:
                    assert server.poll() is None
                    time.sleep(.05)
            else:
                raise AssertionError('Workbench startup timed out')
            # Overlay setup may log diagnostics before a command returns JSON.
            (root / '.env').write_text('echo "overlay loaded"\necho "optional package missing" >&2\n'
                                       'export CHECK_ENV_LOADED=1\n')
            checker = root / '.venv/bin/python'
            checker.parent.mkdir(parents=True, exist_ok=True)
            checker.write_text('#!/bin/sh\nset -eu\ntest "$2" = robot_recorder.verify_episode\n'
                               'test "$CHECK_ENV_LOADED" = 1\necho \'{"passed":true}\'\n')
            checker.chmod(0o755)
            assert api('episodes/verify', dict(output=str(root / 'data'), name='episode_000000',
                                               start_id='1')) == {'passed': True}
            assert status['input_source'] == 'capture' and set(status['input_sources']) == {'capture'}
            assert status['input_capabilities']['web_controls']
            assert status['hybrid_planner_configs'] == ['local.yaml']
            assert status['retarget_configs'] == ['z.json', 'a.json']
            # Discover eligible solvers from the module, independent of the
            # selected Retarget profile, names, and catalog order.
            choice = dict(target='simulator', assembly=status['assembly'])
            api('reference/config', dict(choice, source='retarget'))
            extra = root / 'configs/robots/g1/retarget/custom.json'
            extra.write_text(json.dumps(dict(json.loads((extra.parent / 'z.json').read_text()),
                                             backend='ordinary', workbench={})))
            missing = extra.with_name('missing.json')
            missing.write_text(json.dumps(dict(json.loads(extra.read_text()), backend='not_installed')))
            api('retarget/config', dict(choice, config=extra.name))
            assert api()['retarget_configs'] == ['z.json', 'a.json', extra.name]
            assert api()['hybrid_retarget_configs'] == ['z.json', 'a.json']
            api('reference/config', dict(choice, source='retarget+planner'))
            assert api()['retarget_config'] == 'z.json'
            api('retarget/config', dict(choice, config='a.json'))
            api('reference/config', dict(choice, source='retarget'))
            assert api()['retarget_config'] == extra.name
            api('reference/config', dict(choice, source='retarget+planner'))
            assert api()['retarget_config'] == 'a.json'
            assert status['wbc_configs'] == ['follow.yaml']
            assert not status['capabilities']['vla']
            for path, patch in [('reference/config', dict(source='vla')),
                                ('wbc/config', dict(config='disabled.yaml'))]:
                try:
                    api(path, dict(patch, target='simulator', assembly='g1'))
                except HTTPError as exc:
                    assert exc.code == 409, exc
                else:
                    raise AssertionError(f'Unsupported selection accepted by {path}')
            model = root / 'checkpoints/pose/model.bin'
            report = api('preflight', {})
            assert [(i['code'], i['path']) for i in report['issues']] == [('missing_model', str(model))], report
            model.parent.mkdir(parents=True)
            model.touch()
            report = api('preflight', {})
            assert report['ready'], report
            # A replaced binary must invalidate both the catalog and the selected policy.
            descriptor('wbc', backends=[dict(id='track')], reference_kind='robot', planner_backends=[])
            report = api('preflight', {})
            assert [i['code'] for i in report['issues']] == ['incompatible'], report
            descriptor('wbc', backends=[dict(id='track')], reference_kind='robot', planner_backends=['*'])
            assert api('preflight', {})['ready']
            descriptor('wbc', backends=[], reference_kind='robot', planner_backends=['*'])
            report = api('preflight', {})
            assert any(i['path'].endswith('/follow.yaml') for i in report['issues']), report
            # Even with all local policies removed, a legacy command on this domain still owns control.
            legacy = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(20)',
                                       'sim2real.rl_policy.wbc'], env=dict(env, ROS_DOMAIN_ID='176'))
            try:
                for _ in range(50):
                    module = api()['modules']['wbc']
                    if module.get('pid') == legacy.pid:
                        break
                    time.sleep(.05)
                assert module['status'] == 'external' and not module['owned'], module
            finally:
                legacy.terminate()
                legacy.wait(timeout=5)
        finally:
            server.terminate()
            server.wait(timeout=5)


if __name__ == '__main__':
    main(sys.argv[1])
