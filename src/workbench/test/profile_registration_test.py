"""Exercise live discovery and scoped inference settings without starting devices."""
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


def exercise(api, root):
    target = dict(target='simulator', assembly='g1')
    base = root / 'configs/robots/g1'
    files = {'wbc': 'follow.yaml', 'retarget': 'z.json', 'planner': 'local.yaml',
             'inference': 'first.yaml'}
    names = {group: 'added' + Path(name).suffix for group, name in files.items()}
    sections = {'wbc': 'policies', 'retarget': 'retarget', 'planner': 'planner', 'inference': 'inference'}
    keys = {group: ('vla' if group == 'inference' else group) + '_configs' for group in files}

    def refresh():
        time.sleep(.2)
        return api()

    def reference(name):
        api('reference/config', dict(**target, source='vla', vla_config=name))
        return api()

    api("reference/config", dict(**target, source="retarget"))
    assert all(names[g] not in api()[keys[g]] for g in files)
    for group, original in files.items():
        document = json.loads((base / group / original).read_text())
        document.update(workbench=dict(label=group, label_en='New', description='My profile', private='hidden'),
                        allowed_targets=['simulator'])
        if group == 'inference':
            document.update(port=10127, instruction='new', enable_rtc=True, rtc_execution_steps=7, rtc_prefix_steps=2)
        (base / group / names[group]).write_text(json.dumps(document))
        (base / group / 'wrong.yaml').write_text(json.dumps({**document, 'allowed_targets': ['robot']}))
    state = refresh()
    for group, name in names.items():
        assert name in state[keys[group]] and 'wrong.yaml' not in state[keys[group]], (group, state[keys[group]])
        assert state['catalog'][sections[group]][name] == dict(label=group, label_en='New', description='My profile')
    api('wbc/config', dict(**target, config=names['wbc']))
    api('retarget/config', dict(**target, config=names['retarget']))
    api('reference/config', dict(**target, source='planner', config=names['planner']))
    state = reference(names['inference'])
    settings = state['vla_settings']
    assert settings == dict(host='127.0.0.1', port=10127, instruction='new', enable_rtc=True,
                            execution_steps=7, prefix_steps=2), settings
    for group, name in names.items():
        task = 'wbc' if group == 'wbc' else 'retarget'
        assert str(base / group / name) in state['modules'][task]['command'], state['modules'][task]
    update = {**target, **settings, 'vla_config': names['inference'], 'port': 10011}
    api('reference/vla', update)
    assert reference('first.yaml')['vla_settings']['port'] == 10001
    try:
        api('reference/vla', update)
    except HTTPError as exc:
        assert exc.code == 409
    else:
        raise AssertionError('Saved a stale form against another policy')
    assert reference(names['inference'])['vla_settings']['port'] == 10011
    reference('first.yaml')
    for group, name in names.items():
        path = base / group / name
        document = json.loads(path.read_text())
        document['workbench'] = dict(label='Updated', url='javascript:invalid')
        path.write_text(json.dumps(document))
    state = refresh()
    for group, name in names.items():
        assert state['catalog'][sections[group]][name] == dict(label='Updated')
        (base / group / name).unlink()
    state = refresh()
    for group, name in names.items():
        assert name not in state[keys[group]] and name not in state['catalog'][sections[group]]
    assert not any(module['active'] for module in state['modules'].values())


def main(binary):
    with tempfile.TemporaryDirectory(prefix='profiles-') as directory:
        root = Path(directory)
        env, descriptor = install_test_modules(root)
        descriptor('reference', input_sources=['capture'], planner=['walk'], retarget=['pose'],
                   vla=True, vla_backends=['fixture'],
                   vla_endpoint=dict(protocol='fixture', robot='g1', hands=dict(simulator='')))
        folder = root / 'configs/robots/g1/inference'
        folder.mkdir()
        (folder / 'first.yaml').write_text(json.dumps(dict(robot='g1', protocol='fixture',
                                                          host='127.0.0.1', port=10001)))
        (folder.parent / 'reference.yaml').write_text('vla_configs: {simulator: inference/first.yaml}')
        with socket.socket() as sock:
            sock.bind(('127.0.0.1', 0))
            port = sock.getsockname()[1]

        def api(path='status', payload=None):
            request = Request(f'http://127.0.0.1:{port}/api/{path}',
                              data=json.dumps(payload).encode() if payload is not None else None,
                              headers={'Content-Type': 'application/json'})
            with urlopen(request, timeout=10) as response:
                return json.load(response)

        server = subprocess.Popen([binary, '--preset', 'teleop', '--host', '127.0.0.1', '--port', str(port),
                                   '--state-dir', str(root / 'state'), '--collections-dir', str(root / 'data')], env=env)
        try:
            for _ in range(150):
                try:
                    api()
                    break
                except HTTPError:
                    raise
                except OSError:
                    assert server.poll() is None
                    time.sleep(.05)
            exercise(api, root)
        finally:
            server.terminate()
            server.wait(timeout=10)


if __name__ == '__main__':
    main(sys.argv[1])
