"""Prove an installed robot can be selected without opening a hardware driver."""
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from workbench_fixture import install_test_modules


def register(prefix, robot, **fields):
    marker = prefix / 'share/ament_index/resource_index/robot_bodies' / robot
    marker.parent.mkdir(parents=True, exist_ok=True)
    marker.write_text(robot)
    directory = prefix / 'share' / robot
    directory.mkdir(parents=True)
    profile = dict(schema_version=1, vendor='other', robot=robot, label='Other Robot',
                   asset=robot + '_2dof', joints=['pitch', 'roll'], root_body='base',
                   simulation_model='simulation.xml', **fields)
    (directory / 'robot.json').write_text(json.dumps(profile))
    (directory / 'simulation.xml').touch()
    return directory


def main(binary):
    with tempfile.TemporaryDirectory(prefix='workbench-external-') as directory:
        root = Path(directory)
        env, descriptor = install_test_modules(root)
        prefix = root / 'external install'
        package = register(prefix, 'test_arm', wbc_config='control.yaml', driver='loopback',
                           voice_provider='test_arm/speaker')
        (package / 'control.yaml').write_text(json.dumps(dict(
            robot='test_arm', flow=dict(reference_policy='main'),
            policies=dict(main=dict(backend='track', policy_config='model.yaml')))))
        (package / 'model.yaml').touch()
        speaker = prefix / 'lib/test_arm/speaker'
        speaker.parent.mkdir(parents=True)
        speaker.touch(mode=0o755)
        marker = prefix / 'share/ament_index/resource_index/packages/test_arm'
        marker.parent.mkdir(parents=True)
        marker.touch()
        register(prefix, 'preview_bot')
        motion = register(prefix, 'motion_arm', reference_config='reference.yaml',
                          planner_config='planner.yaml', vla_config='agent.yaml')
        (motion / 'reference.yaml').write_text('robot: motion_arm\n')
        planner = dict(robot='motion_arm', backend='arm_plan', allowed_targets=['simulator'])
        (motion / 'planner.yaml').write_text(json.dumps(planner))
        policy = dict(schema_version=1, robot='motion_arm', protocol='arm_agent', joint_names=['pitch', 'roll'],
                      allowed_targets=['simulator'])
        (motion / 'agent.yaml').write_text(json.dumps(policy))
        for robot in ('test_arm', 'motion_arm'):
            config_root = root/'configs/robots'/robot
            config_root.mkdir(parents=True)
            (config_root/'robot.yaml').write_text(json.dumps(dict(schema_version=1, robot=robot,
                workbench=dict(default_input='capture', inputs={'capture': {'label':'Capture'}}))))
        for subdir in ('motion_arm/inference', 'g1/inference'):
            (root/'configs/robots'/subdir).mkdir(parents=True, exist_ok=True)
        for name, change in [('second', {}), ('wrong', dict(robot='other')), ('unknown', dict(protocol='absent')),
                             ('wrong_order', dict(joint_names=['roll', 'pitch'])),
                             ('wrong_hand', dict(hand_id='revo2')), ('rtc', dict(enable_rtc=True)),
                             ('real_only', dict(allowed_targets=['robot']))]:
            (root / 'configs/robots/motion_arm/inference' / (name + '.yaml')).write_text(json.dumps({**policy, **change}))
        g1 = json.loads((Path(__file__).resolve().parents[2] / 'core/description/profiles/g1.json').read_text())
        marker = prefix / 'share/ament_index/resource_index/robot_hand_assemblies/g1_pinch'
        marker.parent.mkdir(parents=True)
        marker.write_text("pinch_description")
        hand = prefix / 'share/pinch_description/hands/g1_pinch.json'
        hand.parent.mkdir(parents=True)
        hand.write_text(json.dumps(dict(schema_version=1, robot="g1", body_asset=g1["asset"], id="pinch",
            driver="lab_pinch", label="Pinch", asset="g1_with_pinch",
            right=dict(joints=["gripper"], lower=[0], upper=[1], rest=[0]))))
        g1_policy = {**policy, 'robot': 'g1', 'joint_names': g1['joints'], 'hand_id': 'revo2'}
        (root / 'configs/robots/g1/inference/custom.yaml').write_text(json.dumps(g1_policy))
        (root / 'configs/robots/g1/retarget/gmr.json').write_text(json.dumps(
            dict(schema='sim2real_native_retarget_v1', robot='g1', backend='pose')))
        descriptor('reference', input_sources=['capture'], planner=['arm_plan', 'walk'],
                   retarget=['pose'], vla=False, vla_backends=['arm_agent'])
        descriptor('wbc', backends=[dict(id='track', robots=['test_arm'])], hardware=True, simulation_only=False)
        profile = dict(schema_version=2, robot='test_arm', profiles={'default': {'label': 'Standard'}},
                       ros_domain_id=0, input_sources=['state', 'capture'], platform=True,
                       targets={'robot': {}, 'simulator': {}},
                       topics={'/robot/state': dict(type='robot_interfaces/msg/RobotState', simulator='/sim/robot/state')})
        (root / 'configs/robots/test_arm/recorder.yaml').write_text(json.dumps(profile))
        with socket.socket() as sock:
            sock.bind(('127.0.0.1', 0))
            port = sock.getsockname()[1]
        voice = root / 'voice.sock'
        listener = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        listener.bind(str(voice))
        def heartbeat():
            (root/'voice.sock.json').write_text(json.dumps(dict(
                robot='test_arm', ready=True, mono_ms=time.monotonic_ns()//1_000_000)))
        heartbeat()
        env.update(SIM2REAL_SIM_VOICE_SOCKET='', SIM2REAL_SIM_PRESET='0',
                   SIM2REAL_VOICE_SOCKET=str(voice), SIM2REAL_ROBOT='test_arm', ROS_DOMAIN_ID='172',
                   AMENT_PREFIX_PATH=str(prefix) + os.pathsep + env.get('AMENT_PREFIX_PATH', ''))
        server = subprocess.Popen([binary, '--host', '127.0.0.1', '--port', str(port),
                                   '--state-dir', root / 'state'], env=env)

        def api(path='status', **body):
            data = json.dumps(body).encode() if body else None
            request = Request(f'http://127.0.0.1:{port}/api/{path}', data=data,
                              headers={'Content-Type': 'application/json'})
            with urlopen(request, timeout=5) as reply:
                return json.load(reply)

        try:
            for _ in range(120):
                try:
                    status = api()
                    break
                except HTTPError:
                    raise
                except OSError:
                    assert server.poll() is None
                    time.sleep(.05)
            else:
                raise AssertionError('Workbench did not start')
            assert status['assemblies']['test_arm'] == 'Other Robot'
            assert status['robot'] == status['assembly'] == 'test_arm'
            assert api('language', language='en') == api('language') == {'language':'en'}
            assert status['body_joint_count'] == 2
            assert status['capabilities']['hardware_control']
            assert status['capabilities']['voice'] and status['capabilities']['wbc']
            assert not any(status['capabilities'][name] for name in
                           ('hands', 'planner', 'vla', 'retarget', 'export', 'collection_full'))
            assert status['wbc_configs'] == ['control.yaml']
            assert str(package / 'control.yaml') in status['modules']['wbc']['command']
            command = status['modules']['collection']['command']
            profile = json.loads(Path(command[command.index('--config') + 1]).read_text())
            assert '--voice-prompts' in command and profile['ros_domain_id'] == 172
            assert profile['robot'] == 'test_arm' and profile['joint_names'] == ['pitch', 'roll']
            assert profile['asset'] == 'test_arm_2dof' and '/robot/state' in profile['topics']
            api('target', target='simulator', assembly='test_arm')
            heartbeat()
            status = api()
            assert 'test_arm' in status['modules']['simulator']['command']
            assert status['capabilities']['voice']
            assert '--voice-prompts' in status['modules']['collection']['command']
            assert '--voice-prompts' in status['modules']['wbc']['command']
            assert not status['retarget_config']
            assert api('preflight', check=True)['ready']
            api('target', target='simulator', assembly='preview_bot')
            preview = api()
            assert not preview['capabilities']['voice']  # The running provider belongs to test_arm.
            assert not preview['capabilities']['wbc']
            assert preview['modules']['wbc']['reason_code'] == 'controllerMissing'
            assert preview['modules']['wbc']['reason']
            report = api('preflight', check=True)
            assert report['ready'] and report['scope'] == 'simulation', report
            for invalid in ['test_arm_2dof', '../test_arm', 'unregistered']:
                try:
                    api('target', target='robot', assembly=invalid)
                except HTTPError as exc:
                    assert exc.code == 409
                else:
                    raise AssertionError('Accepted invalid assembly ' + invalid)
            assert api()['assembly'] == 'preview_bot'
            assert 'g1_revo2' not in status['robots'] and status['robots']['g1'] == 'G1'
            api('target', target='simulator', assembly='g1_revo2')
            assert api()['hand_options'] == {'g1': '无', 'g1_revo2': 'Revo2', 'g1_pinch': 'Pinch'}
            assert api()['robot'] == 'g1'
            # A G1 hand assembly also accepts a third-party protocol and can
            # select it without any compiled-in WebSocket client.
            assert api()['vla_configs'] == ['custom.yaml']
            api('reference/config', target='simulator', assembly='g1_revo2',
                source='vla', vla_config='custom.yaml')
            custom = api()['modules']['retarget']['command']
            assert '--vla-host' not in custom and '--vla-rtc' not in custom
            assert custom[custom.index('--vla-config') + 1] == str(root / 'configs/robots/g1/inference/custom.yaml')
            api('target', target='robot', robot='g1', hand_id='pinch')
            assembled = api()
            assert assembled['robot'] == 'g1' and assembled['body_joint_count'] == 29
            assert assembled['hand_id'] == 'pinch' and assembled['hand_driver'] == 'lab_pinch'
            assert assembled['asset'] == 'g1_with_pinch' and not assembled['vla_configs']
            for task in ('retarget', 'collection'):
                args = assembled['modules'][task]['command']
                assert args[args.index('--hand') + 1] == 'pinch', args
            profile = json.loads(Path(args[args.index('--config') + 1]).read_text())
            assert profile['asset'] == 'g1_with_pinch' and profile['hand_joints'] == {'right': ['gripper']}
            assert '/hand/right/state' in profile['topics'] and '/hand/left/state' not in profile['topics']
            for bad in [dict(hand_id='missing'), dict(assembly='g1', hand_id='pinch')]:
                try:
                    api('target', target='robot', robot='g1', **bad)
                except HTTPError as exc:
                    assert exc.code == 409
                else:
                    raise AssertionError('Accepted an invalid hand selection')
            api('target', target='simulator', assembly='g1')
            assert api()['vla_configs'] == []
            # No Retarget or built-in VLA client is installed for this arm.
            selected = dict(target='simulator', assembly='motion_arm')
            api('target', **selected)
            status = api()
            assert status['capabilities']['reference'] and not status['capabilities']['retarget']
            assert status['capabilities']['vla'] and not status['capabilities']['vla_settings']
            assert status['vla_configs'] == ['agent.yaml', 'second.yaml'], status['vla_configs']
            assert status['planner_configs'] == ['planner.yaml'] and not status['hybrid_planner_configs']
            assert status['reference_mode'] == 'planner'
            launch = status['modules']['planner']['command']
            assert '--planner-only' in launch and '--retarget-config' not in launch
            assert launch[launch.index('--planner-config') + 1] == str(motion / 'planner.yaml')
            assert launch[launch.index('--config') + 1] == str(motion / 'reference.yaml')
            assert launch[launch.index('--robot') + 1] == 'motion_arm'
            report = api('preflight', check=True)
            assert report['scope'] == 'reference' and report['ready'], report
            for invalid in [dict(source='retarget'), dict(source='planner', config='local.yaml'),
                            dict(source='vla', vla_config='../agent.yaml'),
                            dict(source='vla', vla_config='wrong_order.yaml'),
                            dict(source='vla', vla_config='unknown.yaml')]:
                try:
                    api('reference/config', **selected, **invalid)
                except HTTPError as exc:
                    assert exc.code == 409
                else:
                    raise AssertionError(f'Accepted incompatible robot configuration {invalid}')
            for name, path in [('agent.yaml', motion), ('second.yaml', root / 'configs/robots/motion_arm/inference')]:
                api('reference/config', **selected, source='vla', vla_config=name)
                status = api()
                assert status['reference_mode'] == 'vla' and status['vla_config'] == name
                launch = status['modules']['retarget']['command']
                assert launch[launch.index('--vla-config') + 1] == str(path / name)
                assert not set(launch).intersection({'--retarget-config', '--vla-host', '--vla-rtc'})
                report = api('preflight', check=True)
                assert report['ready'] and report['vla_config'] == name, report
            # The built-in client may omit metadata, but cannot override a declared layout or target.
            descriptor('reference', input_sources=['capture'], planner=['arm_plan', 'walk'],
                       retarget=['pose'], vla=True, vla_backends=['arm_agent', 'fixture_endpoint'],
                       vla_endpoint=dict(protocol='fixture_endpoint', robot='g1', hands=dict(simulator='', robot='revo2')))
            selected = dict(target='simulator', assembly='g1')
            api('target', **selected)
            native = root / 'configs/robots/g1/inference/simulator.yaml'
            endpoint = dict(host='127.0.0.1', port=10093)
            explicit = dict(**endpoint, protocol='fixture_endpoint', robot='g1', joint_names=g1['joints'],
                            allowed_targets=['simulator'], hand_id='')
            for config in (endpoint, explicit):
                native.write_text(json.dumps(config))
                assert api('reference/config', **selected, source='vla', vla_config=native.name)['ok']
                assert api()['capabilities']['vla_settings']
            for change in (dict(robot='motion_arm'), dict(asset='another'), dict(joint_names=g1['joints'][::-1]),
                           dict(hand_id='revo2'), dict(allowed_targets=['robot'])):
                native.write_text(json.dumps({**explicit, **change}))
                try:
                    api('reference/config', **selected, source='vla', vla_config=native.name)
                except HTTPError as exc:
                    assert exc.code == 409
                else:
                    raise AssertionError(f'Accepted incompatible built-in VLA configuration {change}')
        finally:
            listener.close()
            server.terminate()
            server.wait(timeout=10)


if __name__ == '__main__':
    main(sys.argv[1])
