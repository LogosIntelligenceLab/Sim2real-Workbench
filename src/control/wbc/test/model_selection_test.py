"""Verify source/installed profiles and selected artifacts without robot I/O."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

import yaml


def check(binary, profile, flags=(), error=None):
    result = subprocess.run([binary, '--config', str(profile), *flags, '--check'],
                            cwd='/tmp', capture_output=True, text=True, timeout=30)
    if error is None:
        assert result.returncode == 0, (profile, flags, result.stderr)
    else:
        assert result.returncode != 0 and error in result.stderr, (error, result.stderr)


def check_capabilities(binary, disabled):
    result = subprocess.run([binary, '--describe'], capture_output=True, text=True,
                            check=True, timeout=10)
    entries = {entry['id']: entry for entry in json.loads(result.stdout)['backends']}
    for name, (kinds, planners, motion) in {
        'velocity': ([], [], False),
        'mimiclite': (['robot'], ['*'], False),
        'sonic': (['robot'], [], True),
        'anchor': (['robot'], ['*'], True),
        'scalebfm': (['robot'], ['*'], False),
        'humaniom': (['robot'], ['*'], False),
        'sparse': (['robot'], ['*'], False),
    }.items():
        if name in disabled:
            assert name not in entries, entries
            continue
        info = entries[name]
        assert info['reference_kinds'] == kinds, info
        assert info['planner_backends'] == planners, info
        assert info['motion_override'] == motion, info
    return entries


def check_driver_abis(binary, base):
    markers = base / 'share/ament_index/resource_index/robot_wbc_drivers'
    markers.mkdir(parents=True)
    (markers / 'fixture_legacy').write_text('1\n')
    (markers / 'fixture_current').write_text('2\n')
    env = dict(os.environ, AMENT_PREFIX_PATH=f"{base}:{os.environ.get('AMENT_PREFIX_PATH', '')}")
    report = json.loads(subprocess.check_output([binary, '--describe'], env=env, timeout=10))
    assert 'fixture_legacy' not in report['robot_drivers']
    assert 'fixture_current' in report['robot_drivers']


def check_profiles(binary, root, installed, disabled):
    entries = check_capabilities(binary, disabled)
    directory = root / 'configs/robots/g1/wbc'
    profiles = sorted(p for p in directory.iterdir() if p.is_file() and p.suffix in ('.yaml', '.yml'))
    assert profiles
    checked = selected = 0
    for source in profiles:
        target = installed / source.name
        config = yaml.safe_load(source.read_text())
        instance = config['flow']['reference_policy']
        backend = config['policies'][instance].get('backend')
        if backend in disabled:
            check(binary, target, error='Unknown policy backend: ' + backend)
            check(binary, source, error='Unknown policy backend: ' + backend)
            continue
        selected += 1
        copy = yaml.safe_load(target.read_text())
        if config['robot'] == 'g1':
            for profile in (source, target):
                result = subprocess.run([binary, '--config', profile, '--describe'],
                                        capture_output=True, text=True, check=True, timeout=10)
                report = json.loads(result.stdout)
                assert report['ready'] and report['robot'] == config['robot'], report
                info = entries[report['backend']]
                assert report['reference_kind'] in info['reference_kinds'], report
                assert report['control_input'] == 'robot_reference', report
                assert report['motion_override'] == info['motion_override'], report
                assert report['planner_backends'] == info['planner_backends'], report
                assert report['reference_policy'] == instance, report
                assert report['states'][report['reference_state']]['role'] == 'tracking', report
                assert report['states']['velocity']['role'] == 'velocity', report
        available = True
        for name, policy in config['policies'].items():
            path = directory / policy['policy_config']
            packaged = installed / copy['policies'][name]['policy_config']
            if path.resolve() != packaged.resolve():
                relative = Path(policy['policy_config']).relative_to('../../../../checkpoints')
                assert packaged.resolve() == (installed.parent / 'checkpoints' / relative).resolve(), target
            available &= path.is_file()
            copy['policies'][name]['policy_config'] = policy['policy_config']
        assert copy == config, target
        if not available:
            continue
        robot = config['robot']
        if robot == 'g1':
            variants = [[], ['--body-only']]
        else:
            tracking = config['policies'][config['flow']['reference_policy']]
            variants = [['--motion-ros-asset', tracking['motion_ros_asset']]]
        for profile in (source, target):
            for flags in variants:
                check(binary, profile, flags)
        checked += 1
    print(f'{selected} profiles installed, {checked} with local assets checked')


def check_reference_kind(binary, root, base):
    config = yaml.safe_load((root / 'configs/robots/g1/wbc/sonic_v1_1.yaml').read_text())
    profile = base / 'invalid-sonic.yaml'
    sonic = config['policies']['sonic']
    for kind in ('smpl', 'unknown'):
        sonic['reference_kind'] = kind
        profile.write_text(yaml.safe_dump(config))
        check(binary, profile, error='Invalid reference_kind')


def check_tracking_contract(binary, root, base):
    profile = base / 'invalid-tracker.yaml'
    config = yaml.safe_load((root / 'configs/robots/g1/wbc/mimiclite_v1_1.yaml').read_text())
    config['policies']['velocity']['require_live_reference'] = True
    profile.write_text(yaml.safe_dump(config))
    check(binary, profile, error='live-reference guard')
    del config['policies']['velocity']['require_live_reference']
    config['policies']['mimiclite']['error_source'] = 'reference'
    profile.write_text(yaml.safe_dump(config))
    check(binary, profile, error='Invalid Anchor error_source')
    del config['policies']['mimiclite']['error_source']
    config['policies']['mimiclite']['reference_kind'] = 'smpl'
    profile.write_text(yaml.safe_dump(config))
    check(binary, profile, error='Invalid reference_kind')
    del config['policies']['mimiclite']['reference_kind']
    config['policies']['mimiclite']['motion_ros_asset'] = 'lab_body'
    profile.write_text(yaml.safe_dump(config))
    check(binary, profile, error='Invalid motion_ros_asset')


def check_missing_and_corrupt(binary, root, base):
    # Always exercise rejection, including on a machine with no model downloads.
    config = yaml.safe_load((root / 'configs/robots/g1/wbc/mimiclite_v1_1.yaml').read_text())
    selected = base / 'custom model'
    selected.mkdir()
    policy = selected / 'policy.yaml'
    model = selected / 'policy.onnx'
    manifest = selected / 'SHA256SUMS.txt'
    profile = base / 'test.yml'
    config['policies']['mimiclite']['policy_config'] = str(policy)
    profile.write_text(yaml.safe_dump(config))
    check(binary, profile, error='Missing WBC policy configuration (mimiclite): ' + str(policy))
    policy.write_text('test: true')
    model.write_bytes(b'fixture')
    check(binary, profile, error='checksum is missing: ' + str(policy))
    manifest.write_text(''.join(f'{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.name}\n'
                                for p in (policy, model)))
    policy.write_text('test: false')
    check(binary, profile, error='checksum mismatch: ' + str(policy))
    policy.write_text('test: true')
    model.write_bytes(b'corrupt')
    check(binary, profile, error='checksum mismatch: ' + str(model))
    model.unlink()
    check(binary, profile, error='Missing WBC model artifact (mimiclite): ' + str(model))

    # A matching local manifest cannot replace an official release pin.
    pinned = base / 'checkpoints/mimic-lite/v1_1'
    pinned.parent.mkdir(parents=True)
    model.write_bytes(b'fixture')
    selected.rename(pinned)
    config['policies']['mimiclite']['policy_config'] = str(pinned / 'policy.yaml')
    profile.write_text(yaml.safe_dump(config))
    check(binary, profile, error='differs from the G1 release: ' + str(pinned / 'policy.yaml'))


def check_bundle(binary, root, base, profile, bundle, policy_name, files):
    # Corrupt only private copies. The shared manifest must not mask a bad local file.
    config = yaml.safe_load((root / 'configs/robots/g1/wbc' / profile).read_text())
    velocity = root / 'checkpoints/velocity/policy.yaml'
    original = root / 'checkpoints' / bundle
    entry = Path(config['policies'][policy_name]['policy_config']).name
    if not velocity.is_file() or not (original / entry).is_file():
        return
    selected = base / bundle
    selected.mkdir(parents=True)
    manifest = 'SHA256SUMS.txt' if (original / 'SHA256SUMS.txt').exists() else 'SHA256SUMS'
    for name in (entry, manifest, *files):
        shutil.copyfile(original / name, selected / name)
    config['policies']['velocity']['policy_config'] = str(velocity)
    config['policies'][policy_name]['policy_config'] = str(selected / entry)
    path = base / profile
    path.write_text(yaml.safe_dump(config))
    check(binary, path)
    for name in (entry, *files):
        artifact = selected / name
        artifact.write_bytes(artifact.read_bytes() + b'\n# corrupt')
        check(binary, path, error='checksum mismatch: ' + str(artifact))
        shutil.copyfile(original / name, artifact)
    check(binary, path)
    if policy_name == 'mimiclite':
        check_observation_contract(binary, path, original, selected)


def check_observation_contract(binary, profile, source, selected):
    # Valid checksums alone cannot detect an incompatible observation contract.
    for group, field, key, value, error in [
        ('deployment', None, 'robot', 'lab_bot', 'Policy bundle must identify robot g1'),
        ('command', 'ref_root_ori_future_b', 'future_steps', [-8, -4, -2, 0, 1, 2, 3, 5], 'time steps changed'),
        ('policy', 'joint_pos_history', 'history_steps', [0, 1, 2, 3, 4, 8, 15], 'time steps changed'),
        ('policy', 'prev_actions', 'steps', 2, 'action history changed'),
        ('command', 'ref_joint_pos_future', '_target_', 'wrong.observation', 'order or target changed'),
    ]:
        cfg = yaml.safe_load((source / 'policy.yaml').read_text())
        if group == 'deployment':
            cfg.setdefault('deployment', {})[key] = value
        else:
            cfg['observation'][group][field][key] = value
        (selected / 'policy.yaml').write_text(yaml.safe_dump(cfg, sort_keys=False))
        (selected / 'SHA256SUMS.txt').write_text(''.join(
            f'{hashlib.sha256(path.read_bytes()).hexdigest()}  {path.name}\n'
            for path in (selected / 'policy.yaml', selected / 'policy.onnx')))
        check(binary, profile, error=error)


def main(binary, workspace, installed=None, *disabled):
    root = Path(workspace).resolve()
    installed = Path(installed).resolve() if installed else root / 'install/robot_wbc/share/robot_wbc/configs/robots/g1/wbc'
    binary = str(Path(binary).resolve())
    for source in ('file', 'replay'):
        check(binary, root/'configs/robots/g1/wbc/mimiclite_v1_1.yaml',
              ('--robot-io', 'inline', '--input-source', source),
              'Simulation input cannot use inline RobotIO')
    check(binary, root/'configs/robots/g1/wbc/mimiclite_v1_1.yaml',
          ('--robot-io', 'inline', '--motion-file', 'example.motion'),
          'Simulation input cannot use inline RobotIO')
    check_profiles(binary, root, installed, disabled)
    # A valid asset owned by a second robot must be rejected even when installed.
    sys.path.insert(0, str(root / 'scripts/test'))
    from with_test_body import register
    with tempfile.TemporaryDirectory(prefix='wbc-selection-') as directory:
        base = Path(directory)
        register(base / 'overlay')
        check(binary, root/'configs/robots/g1/wbc/mimiclite_v1_1.yaml',
              ('--motion-ros-asset', 'lab_body'), 'WBC robot and reference asset disagree')
        check_driver_abis(binary, base)
        if 'sonic' not in disabled:
            check_reference_kind(binary, root, base)
        check_tracking_contract(binary, root, base)
        check_missing_and_corrupt(binary, root, base)
        check_bundle(binary, root, base, 'mimiclite_v1_1.yaml', 'mimic-lite/v1_1', 'mimiclite',
                     ['policy.onnx'])
        if 'humaniom' not in disabled:
            check_bundle(binary, root, base, 'humaniom.yaml', 'Humaniom-WBC-G1-v1.0', 'humaniom',
                         ['policy.onnx', 'kinematics.yaml'])
        if 'scalebfm' not in disabled:
            check_bundle(binary, root, base, 'scalebfm.yaml', 'scalebfm-xl-22200', 'scalebfm',
                         ['policy.onnx'])
        if 'sonic' not in disabled:
            check_bundle(binary, root, base, 'sonic_v1_1.yaml', 'sonic-v1-1-g1', 'sonic',
                         ['model_g1_encoder.onnx', 'model_decoder.onnx'])



if __name__ == '__main__':
    main(*sys.argv[1:])
