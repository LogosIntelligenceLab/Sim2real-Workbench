#!/usr/bin/env python3
"""Compose one isolated robot instance using the existing module entry points."""
import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import sys

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from robot import LEGACY_ROBOT, query


def compose(path, module, extra=()):
    path = Path(path).resolve()
    value = yaml.safe_load(path.read_text())
    allowed = {'schema_version', 'robot', 'hand_id', 'instance', 'ros_domain_id', 'ports', 'reference_config', 'wbc_config', 'retarget_config', 'planner_config', 'vla_config', 'robot_interface', 'workbench'}
    if not isinstance(value, dict) or set(value) - allowed or value.get('schema_version') != 1:
        raise ValueError('Unsupported runtime configuration')
    robot, instance = value['robot'], value['instance']
    if not isinstance(robot, str) or not isinstance(instance, str) or not re.fullmatch(r'[a-zA-Z0-9_-]{1,48}', instance):
        raise ValueError('Invalid robot or instance identity')
    profile = query(robot, value.get('hand_id'))
    hand = profile['hand_id'] or 'none'
    profiles = ('reference_config', 'retarget_config', 'planner_config', 'vla_config', 'wbc_config')
    for key in profiles:
        if key not in value and profile.get(key):
            value[key] = profile[key]
    domain = value['ros_domain_id']
    if isinstance(domain, bool) or not isinstance(domain, int) or not 0 <= domain <= 232:
        raise ValueError('Invalid ROS domain')
    ports = value['ports']
    required = {'workbench', 'reference_viewer', 'smpl_viewer', 'simulator_viewer', 'simulator_state', 'simulator_command', 'simulator_control', 'camera_viewer'}
    if set(ports) != required or any(type(p) is not int or not 1024 <= p <= 65535 for p in ports.values()) or len(set(ports.values())) != len(ports):
        raise ValueError('Runtime ports must be valid and distinct')

    def config(key):
        if not value.get(key):
            raise ValueError(f"No {key} configured for {robot}")
        p = (path.parent / value[key]).resolve()
        if not p.is_file():
            raise ValueError(f'Missing {key}: {p}')
        return str(p)

    env = dict(os.environ)
    env.pop('SIM2REAL_INSTANCE_INTERFACE', None)
    interface = value.get('robot_interface')
    if interface is not None:
        if not isinstance(interface, str) or not re.fullmatch(r'[A-Za-z0-9_.:-]{1,15}', interface):
            raise ValueError('Invalid robot interface')
        # Reference preserves the caller's DDS URI and Simulator runs directly.
        # Match .env even when the invoking shell was set up for a different NIC.
        env.pop('SIM2REAL_ROBOT_INTERFACE_MAC', None)
        env.update(SIM2REAL_INSTANCE_INTERFACE=interface, SIM2REAL_ROBOT_INTERFACE=interface)
        keys = ['RMW_IMPLEMENTATION', 'CYCLONEDDS_URI', 'SIM2REAL_ROS_CYCLONEDDS_URI',
                'SIM2REAL_HARDWARE_CYCLONEDDS_URI', 'ROS_LOCALHOST_ONLY']
        values = subprocess.check_output(
            ['bash', '-ec', 'source "$1"; shift; printenv "$@"', 'dds',
             str(ROOT / 'scripts/ros_dds_env.sh'), *keys], env=env, text=True)
        env.update(zip(keys, values.splitlines(), strict=True))

    env.update(SIM2REAL_ROBOT=robot, SIM2REAL_HAND=hand, SIM2REAL_INSTANCE=instance, ROS_DOMAIN_ID=str(domain),
               SIM2REAL_SIM_PRESET='0',
               SIM2REAL_SIM_STATE_PORT=str(ports['simulator_state']),
               SIM2REAL_SIM_COMMAND_PORT=str(ports['simulator_command']),
               SIM2REAL_SIM_CONTROL_PORT=str(ports['simulator_control']),
               SIM2REAL_SIM_VIEWER_PORT=str(ports['simulator_viewer']),
               SIM2REAL_CAMERA_VIEWER_PORT=str(ports['camera_viewer']))
    # Module defaults and standalone invocations use the same explicit composition.
    for key in profiles:
        variable = 'SIM2REAL_' + key.upper()
        env.pop(variable, None)
        if key not in value:
            continue
        selected = Path(config(key))
        if key == 'retarget_config' and json.loads(selected.read_text()).get('robot') != robot:
            raise ValueError('Runtime and retarget robot disagree')
        if key != 'retarget_config':
            settings = yaml.safe_load(selected.read_text())
            if not isinstance(settings, dict):
                raise ValueError(f'Invalid {key}')
            default_robot = {'reference_config': robot, 'planner_config': LEGACY_ROBOT, 'vla_config': LEGACY_ROBOT}
            if settings.get('robot', default_robot.get(key)) != robot:
                raise ValueError(f'Runtime and {key} robot disagree')
        env[variable] = str(selected)
    install = Path(env.get('SIM2REAL_INSTALL_ROOT', ROOT / 'install')).resolve()
    state = Path(env.get('XDG_STATE_HOME', str(Path.home() / '.local/state'))) / 'sim2real/instances' / instance
    if module == 'workbench':
        command = [str(ROOT / 'scripts/services/workbench.sh'), '--port', str(ports['workbench']),
                   '--state-dir', str(state), '--reference-viewer-port', str(ports['reference_viewer']),
                   '--smpl-viewer-port', str(ports['smpl_viewer'])]
    elif module == 'reference':
        command = [str(ROOT / 'scripts/reference.sh'), '--target', 'robot', '--robot', robot,
                   '--config', config('reference_config'), '--viewer-port', str(ports['reference_viewer'])]
        for group in ('retarget', 'planner', 'vla'):
            if f'{group}_config' in value:
                command += [f'--{group}-config', config(f'{group}_config')]
    elif module == 'wbc':
        command = [str(ROOT / 'scripts/wbc.sh'), '--config', config('wbc_config')]
    elif module == 'simulator':
        if not profile.get('simulation_model'):
            raise ValueError(f"No simulation_model configured for {robot}")
        command = [str(install / 'robot_simulator/lib/robot_simulator/simulator_node'), '--robot', robot,
                   '--state-port', str(ports['simulator_state']), '--command-port', str(ports['simulator_command']),
                   '--control-port', str(ports['simulator_control']), '--viewer-port', str(ports['simulator_viewer'])]
    else:
        raise ValueError('Unknown runtime module')
    if module != 'workbench':
        command.extend(['--hand', hand])
    return command + list(extra), env


def main():
    parser = argparse.ArgumentParser(__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument('module', choices=['workbench', 'reference', 'wbc', 'simulator'])
    args, extra = parser.parse_known_args()
    try:
        command, env = compose(args.config, args.module, extra[1:] if extra[:1] == ['--'] else extra)
        if args.dry_run:
            keys = ['SIM2REAL_ROBOT', 'SIM2REAL_HAND', 'SIM2REAL_INSTANCE', 'ROS_DOMAIN_ID', 'SIM2REAL_SIM_PRESET',
                    'SIM2REAL_SIM_STATE_PORT', 'SIM2REAL_SIM_COMMAND_PORT', 'SIM2REAL_SIM_CONTROL_PORT',
                    'SIM2REAL_SIM_VIEWER_PORT', 'SIM2REAL_CAMERA_VIEWER_PORT']
            if 'SIM2REAL_INSTANCE_INTERFACE' in env:
                keys.extend(['SIM2REAL_INSTANCE_INTERFACE', 'SIM2REAL_ROBOT_INTERFACE',
                             'RMW_IMPLEMENTATION', 'CYCLONEDDS_URI'])
            print(json.dumps({'command': command, 'environment': {key: env[key] for key in keys}}, indent=2))
        else:
            os.execve(command[0], command, env)
    except (KeyError, OSError, ValueError) as error:
        parser.exit(2, f'{error}\n')


if __name__ == '__main__':
    main()
