"""Minimal local deployment for tests that exercise only the Workbench server."""

import json
import os


def install_test_modules(root):
    """Create descriptors and check-only launchers. No live entry point runs a module."""
    def write(name, contents):
        path = root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(contents if isinstance(contents, str) else json.dumps(contents))
        return path

    def executable(name, body):
        path = write(name, '#!/bin/sh\nset -eu\n' + body + '\n')
        path.chmod(0o755)
        return path

    def descriptor(name, **fields):
        report = dict(schema_version=1, ready=True, **fields)
        return executable(f'install/robot_{name}/lib/robot_{name}/{name}_node',
                          f'''test "$1" = --describe
echo '{json.dumps(report)}' ''')

    write('.env', '')
    preset = dict(assembly='g1', scope='control', input_source='capture', reference_mode='retarget+planner',
                  planner_config='local.yaml', wbc_config='follow.yaml', retarget_config='z.json')
    write('configs/robots/g1/robot.yaml', {
        'schema_version': 1, 'robot': 'g1', 'wbc_config': 'wbc/follow.yaml', 'retarget_config': 'retarget/z.json',
        'workbench': {
            'default_input': 'capture',
            'inputs': {'capture': {'label': 'Capture', 'config_source': 'capture'}},
            'presets': {'teleop': preset, 'replay': preset},
        },
    })
    write('configs/robots/g1/export.yaml', {})
    write('configs/robots/g1/reference.yaml', {})
    write('configs/robots/g1/planner/local.yaml', dict(backend='walk', artifact='local.bin', allow_hybrid=True))
    write('configs/robots/g1/planner/local.bin', '')
    for name in ('z.json', 'a.json'):
        write('configs/robots/g1/retarget/' + name,
              dict(schema='sim2real_native_retarget_v1', input_source='capture', robot='g1',
                   workbench=dict(label=name[0].upper(),order=1 if name=='z.json' else 2),
                   backend='pose', pose={'assets': '${TEST_ASSETS}'}))
    write('configs/robots/g1/wbc/model.yaml', {})
    for name, backend in [('follow', 'track'), ('disabled', 'unavailable')]:
        write(f'configs/robots/g1/wbc/{name}.yaml',
              dict(robot='g1', flow=dict(reference_policy='main'),
                   policies=dict(main=dict(backend=backend, policy_config='model.yaml'))))
    descriptor('reference', input_sources=['capture'],
               input_capabilities={'capture': dict(supports_hybrid=True, web_controls=True)},
               planner=['walk'], retarget=['pose', 'ordinary'], hybrid_retarget=['pose'], vla=False,
               retarget_assets=dict(pose=dict(env='TEST_ASSETS', default='pose/model.bin')))
    descriptor('wbc', backends=[dict(id='track', robots=['g1'])],
               reference_kind='robot', planner_backends=['walk'])
    executable('install/robot_simulator/lib/robot_simulator/simulator_node', 'exit 1')
    write('install/robot_description/share/robot_description/models/g1/simulation/empty.xml', '')
    for script in ('reference', 'simulator_wbc'):
        executable(f'scripts/{script}.sh', '''case " $* " in
  *" --run "*|*" --check-live "*|*" --vla-host "*) exit 1 ;;
  *" --check "*) echo '{"schema_version":1,"ready":true,"realtime":"not_required"}' ;;
  *) exit 1 ;;
esac''')
    executable('install/robot_recorder/lib/robot_recorder/episode_recorder', 'exit 1')
    write('configs/robots/g1/recorder.yaml', dict(robot='g1', schema_version=2, profiles={'default': {'label': 'Standard'}},
          ros_domain_id=176, input_sources=['capture'], topics={}, targets={'robot': {}, 'simulator': {}}))
    write('install/robot_dataset_tools/share/robot_dataset_tools/python/robot_dataset_tools/lerobot_convert.py', '')
    write('scripts/collection/convert.py', 'raise SystemExit(1)')
    env = {key: value for key, value in os.environ.items() if not key.startswith('SIM2REAL_')}
    env.pop('TEST_ASSETS', None)
    env.pop('CYCLONEDDS_URI', None)
    env.update(SIM2REAL_WORKSPACE=str(root), SIM2REAL_SIM_DOMAIN_ID='176', ROS_LOCALHOST_ONLY='1')
    return env, descriptor
