"""Check preset isolation and start a single Reference on loopback without WBC."""
import json
import os
from pathlib import Path
import shutil
import socket
import subprocess
import tempfile
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

ROOT = Path(__file__).resolve().parents[3]
BINARY = ROOT / 'install/robot_workbench/lib/robot_workbench/workbench'


def port():
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


def test_preset(workspace, name, domain):
    env = dict(os.environ, SIM2REAL_ROBOT='g1', SIM2REAL_ROBOT_INTERFACE='lo',
               SIM2REAL_WORKSPACE=str(workspace), SIM2REAL_SIM_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='0',
               CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/>'
                              '</Interfaces></General></Domain></CycloneDDS>')
    cli = [BINARY, '--state-dir', workspace / 's', '--preset', name]
    result = subprocess.run([*cli, '--preflight', '--json'], env=env, capture_output=True, timeout=65)
    report = json.loads(result.stdout)
    if name == 'mimiclite':
        assert result.returncode == 1 and not report['ready']
        assert {issue['code'] for issue in report['issues']} == {'missing_model'}, report
        return
    assert result.returncode == 0 and report['ready'], report
    assert report['scope'] == 'reference' and report['policies'] == []
    task = report['reference_mode']
    web = port()
    server = subprocess.Popen([*cli, '--port', str(web), '--reference-viewer-port', str(port())], env=env)

    def api(path='status', body=None):
        data = None if body is None else json.dumps(body).encode()
        with urlopen(Request(f'http://127.0.0.1:{web}/api/{path}', data=data), timeout=65) as response:
            return json.load(response)

    def wait(predicate, seconds=25):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline and server.poll() is None:
            try:
                status = api()
                if predicate(status):
                    return status
            except ConnectionError:
                pass
            except OSError as error:
                if isinstance(error, HTTPError):
                    raise
            time.sleep(.2)
        raise AssertionError(api('logs/' + task)[-10:])

    instance = None
    try:
        status = wait(lambda s: s['preset'] == name)
        assert status['target'] == 'simulator' and status['assembly'] == 'g1'
        assert report == api('preflight', {})
        assert status['policy']['reference_state'] == 'mimiclite'
        args = status['modules'][task]['command']
        assert '--no-voice-prompts' in args and not status['capabilities']['voice']
        for module in ('collection','wbc'):
            assert '--voice-prompts' not in status['modules'][module]['command']
        if name == 'human-file':
            assert status['input_source'] == 'file' and '--human-file' in args
            assert status['retarget_configs'] == ['gmr.json'], status['retarget_configs']
            try:
                api('reference/config', {'source': 'planner', 'target': 'simulator', 'assembly': 'g1'})
            except HTTPError as error:
                assert error.code == 409
            else:
                raise AssertionError('File input accepted a mode switch')
        else:
            assert 'replay' in status['modules']['wbc']['command']
            assert 'file' in status['modules']['collection']['command']
            assert report['recorder_config'] == 'recorder.yaml'
            assert '--planner-only' in args and '--retarget-config' not in args
        launch = {'target': 'simulator', 'assembly': 'g1', 'request_id': 'test-' + name}
        instance = api('tasks/' + task + '/start', launch)['instance_id']
        current = wait(lambda s: s.get('reference_status', {}).get('mode') == task)
        assert current['modules'][task]['owned'] and not current['modules']['wbc']['active']
        print(name, 'CLI/API, launch, status and isolation passed')
    finally:
        try:
            if instance and api()['modules'][task]['active']:
                api(f'tasks/{task}/stop', {'instance_id': instance, 'request_id': 'stop-' + name})
                wait(lambda s: not s['modules'][task]['active'])
        finally:
            server.terminate()
            server.wait(timeout=10)


if __name__ == '__main__':
    with tempfile.TemporaryDirectory(prefix='lp-') as directory:
        root = Path(directory)
        for name in ('install', '.venv', 'scripts', '.env', 'src'):
            (root / name).symlink_to(ROOT / name)
        shutil.copytree(ROOT / 'configs', root / 'configs', ignore=shutil.ignore_patterns('local'))
        for domain, preset in enumerate(('human-file', 'replay', 'mimiclite'), 185):
            test_preset(root, preset, domain)
