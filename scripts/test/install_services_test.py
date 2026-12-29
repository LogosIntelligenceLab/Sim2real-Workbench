"""Check deployment links and launcher paths without starting hardware services."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time
import unittest

import yaml


ROOT = Path(__file__).resolve().parents[2]
MODULES = ('camera', 'video', 'xr', 'workbench', 'hand', 'temperature', 'voice')


class InstallServicesTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix='sim2real-services-')
        self.addCleanup(self.temporary.cleanup)
        base = Path(self.temporary.name)
        self.root = base/'checkout with spaces'
        self.home = base/'user home'
        (self.root/'scripts').mkdir(parents=True)
        shutil.copytree(ROOT/'scripts/services', self.root/'scripts/services')
        shutil.copyfile(ROOT/'scripts/robot.py', self.root/'scripts/robot.py')
        shutil.copytree(ROOT/'src/core/description/profiles', self.root/'src/core/description/profiles')
        self.local = self.root/'configs/local/g1'
        for module in ('camera', 'hand', 'video', 'temperature', 'voice'):
            (self.local/module).mkdir(parents=True)
        self.config = self.local/'camera/cameras.yaml'
        shutil.copyfile(ROOT/'configs/robots/g1/services/cameras.yaml.example', self.config)
        self.mockbin = base/'mockbin'
        self.mockbin.mkdir()
        self.calls = base/'systemctl.log'
        mock = self.mockbin/'systemctl'
        mock.write_text('#!/usr/bin/env bash\nprintf "%s\\n" "$*" >> "$SYSTEMCTL_LOG"\n')
        mock.chmod(0o755)
        self.env = {**os.environ, 'HOME': str(self.home), 'SYSTEMCTL_LOG': str(self.calls),
            'PATH': str(self.mockbin)+os.pathsep+os.environ['PATH']}
        for name in ('SIM2REAL_INSTALL_ROOT', 'AMENT_PREFIX_PATH', 'SIM2REAL_ROBOT',
                     'SIM2REAL_WORKBENCH_STATE_DIR'):
            self.env.pop(name, None)
        self.env['SIM2REAL_ROBOT'] = 'g1'

    def install(self, *args, check=True):
        return subprocess.run(['bash', str(self.root/'scripts/services/install.sh'), *args],
            env=self.env, text=True, capture_output=True, check=check)

    def test_local_initialization_is_scoped_and_preserves_device_settings(self):
        shutil.rmtree(self.local)
        init = self.root/'scripts/init_local_configs.sh'
        shutil.copyfile(ROOT/'scripts/init_local_configs.sh', init)
        shutil.copyfile(ROOT/'.env.example', self.root/'.env.example')
        shutil.copytree(ROOT/'scripts/templates', self.root/'scripts/templates')
        shutil.copytree(ROOT/'configs/robots', self.root/'configs/robots')
        shutil.copyfile(ROOT/'scripts/load_runtime_env.sh', self.root/'scripts/load_runtime_env.sh')
        for template in (ROOT/'src/hardware').rglob('*.yaml.example'):
            dest = self.root/template.relative_to(ROOT)
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(template, dest)

        def initialize(*groups, check=True):
            return subprocess.run(['bash', init, *groups], cwd='/', capture_output=True, check=check)

        self.assertEqual(initialize('typo', check=False).returncode, 2)
        initialize('runtime')
        self.assertEqual(list(self.local.iterdir()), [self.local/'runtime.env'])
        initialize('camera')
        self.assertTrue(self.config.is_file())
        self.assertTrue((self.config.parent/'camera-sv1.yaml').is_file())
        self.assertFalse((self.local/'hand').exists())
        self.config.write_text('my camera settings')
        legacy = self.local.parent/'hands.yaml'
        legacy.write_text('existing settings')
        self.assertEqual(initialize('hand', check=False).returncode, 78)
        self.assertFalse((self.local/'hand/hands.yaml').exists())
        self.assertEqual(legacy.read_text(), 'existing settings')
        legacy.unlink()
        initialize()
        (self.root/'configs/robots/lab').mkdir()
        initialize('--robot', 'lab')
        other = self.local.parent/'lab'
        self.assertTrue((other/'runtime.env').is_file())
        self.assertFalse((other/'hand').exists())
        self.assertFalse((other/'camera').exists())
        self.assertFalse((other/'temperature/temperature-hand-left.yaml').exists())
        self.assertEqual(self.config.read_text(), 'my camera settings')
        self.assertFalse(list(self.local.glob('*.yaml')))
        initialize('--robot', 'g1', 'recorder')
        recorder = self.local/'recorder.yaml'
        self.assertEqual(recorder.read_bytes(), (ROOT/'configs/robots/g1/recorder.yaml').read_bytes())
        self.assertFalse((self.local/'export.yaml').exists())
        recorder.write_text('custom recorder')
        initialize('--robot', 'g1', 'recorder', 'export')
        self.assertEqual(recorder.read_text(), 'custom recorder')
        self.assertEqual((self.local/'export.yaml').read_bytes(), (ROOT/'configs/robots/g1/export.yaml').read_bytes())
        for path in ('hand/hands.yaml', 'hand/hand-revo2-left.yaml', 'video/pico-video.yaml',
                     'voice/voice.yaml', 'temperature/temperature.yaml',
                     'temperature/temperature-hand-left.yaml'):
            self.assertTrue((self.local/path).is_file(), path)

    def test_dry_run_and_invalid_module_do_not_write(self):
        self.install('--dry-run')
        self.assertFalse(self.home.exists())
        self.assertFalse(self.calls.exists())
        result = self.install('workbench', 'unknown', check=False)
        self.assertEqual(result.returncode, 2)
        self.assertFalse(self.home.exists())

    def test_install_all_only_reloads_and_is_repeatable(self):
        self.install()
        self.install()
        for module in MODULES:
            unit = f'sim2real-{module}@.service' if module in ('hand', 'camera') else f'sim2real-{module}.service'
            self.assertEqual((self.home/'.config/systemd/user'/unit).resolve(),
                self.root/'scripts/services/systemd'/unit)
            self.assertEqual((self.home/'.local/libexec/sim2real'/module).resolve(),
                self.root/'scripts/services'/f'{module}.sh')
        self.assertEqual(self.calls.read_text().splitlines(), ['--user daemon-reload']*2)

    def test_selected_module_migrates_legacy_instance_and_enable_links(self):
        units = self.home/'.config/systemd/user'
        wants = units/'default.target.wants'
        wants.mkdir(parents=True)
        target = self.root/'scripts/services/systemd/sim2real-hand@.service'
        for layout in ('deploy', 'deploy/systemd', 'scripts/systemd'):
            with self.subTest(layout=layout):
                old = self.root/layout/'sim2real-hand@.service'
                for side in ('left_hand', 'right_hand'):
                    for parent in (units, wants):
                        link = parent/f'sim2real-hand@{side}.service'
                        if link.is_symlink():
                            link.unlink()
                        link.symlink_to(old)
                self.install('--no-reload', 'hand')
                for side in ('left_hand', 'right_hand'):
                    self.assertEqual((units/f'sim2real-hand@{side}.service').resolve(), target)
                    self.assertEqual((wants/f'sim2real-hand@{side}.service').resolve(), target)
        self.assertFalse((units/'sim2real-camera@.service').exists())
        self.assertFalse(self.calls.exists())

    def test_switch_checkout_preserves_unselected_services_and_custom_links(self):
        units = self.home/'.config/systemd/user'
        wants = units/'default.target.wants'
        wants.mkdir(parents=True)
        old = self.root.parent/'gone checkout/scripts/services/systemd'
        new = self.root/'scripts/services/systemd'
        selected = {
            units/'sim2real-camera@bench_rgb.service': 'sim2real-camera@.service',
            wants/'sim2real-camera@second.service': 'sim2real-camera@.service',
            wants/'sim2real-workbench.service': 'sim2real-workbench.service',
        }
        for link, target in selected.items():
            link.symlink_to(old/target)
        untouched = {
            wants/'sim2real-video.service': old/'sim2real-video.service',
            wants/'custom.service': old/'sim2real-workbench.service',
            units/'sim2real-camera@second.service': self.home/'custom/wrist.service',
        }
        for link, target in untouched.items():
            link.symlink_to(target)
        dry = self.install('--dry-run', 'workbench', 'camera')
        for link, target in selected.items():
            self.assertEqual(link.resolve(), old/target)
            self.assertIn(str(link), dry.stdout)
        self.install('--no-reload', 'workbench', 'camera')
        for link, target in selected.items():
            self.assertEqual(link.resolve(), new/target)
        for link, target in untouched.items():
            self.assertEqual(link.resolve(), target)
        self.assertFalse(self.calls.exists())

    def test_launch_links_find_relocated_checkout(self):
        (self.root/'.env').write_text('source "$root/scripts/load_runtime_env.sh"\n')
        local = self.local
        (local/'temperature/temperature.yaml').write_text('test: true\n')
        (local/'hand/hands.yaml').write_text('test: true\n')
        shutil.copyfile(ROOT/'scripts/load_runtime_env.sh', self.root/'scripts/load_runtime_env.sh')
        targets = {'workbench': ('robot_workbench', 'workbench'),
            'voice': ('robot_voice', 'voice_node'),
            'temperature': ('robot_temperature', 'temperature_node'),
            'hand': ('robot_hand', 'hand_node')}
        for package, executable in targets.values():
            program = self.root/'install'/package/'lib'/package/executable
            program.parent.mkdir(parents=True)
            program.write_text('#!/usr/bin/env bash\nprintf "%s\\n" "$@"\n')
            program.chmod(0o755)
        xr = self.root/'src/hardware/pico/xr_service/run_service.sh'
        xr.parent.mkdir(parents=True)
        xr.write_text('#!/usr/bin/env bash\nprintf "%s\\n" "$@"\n')
        self.install('--no-reload')
        bindir = self.home/'.local/libexec/sim2real'
        state_dir = str(self.home/'state dir')
        result = subprocess.run(['bash', str(bindir/'workbench'), '--port', '8097'], cwd='/',
            env={**self.env, 'SIM2REAL_WORKBENCH_STATE_DIR': state_dir},
            capture_output=True, text=True, check=True)
        self.assertEqual(result.stdout.splitlines(), ['--state-dir', state_dir, '--port', '8097'])
        for module, args in (('workbench', ['--port', '8097']), ('xr', ['--check']),
                ('hand', ['left_hand']), ('temperature', []), ('voice', [])):
            result = subprocess.run(['bash', str(bindir/module), *args], cwd='/',
                env=self.env, capture_output=True, text=True, check=True)
            output = result.stdout.splitlines()
            if module in ('workbench', 'xr'):
                self.assertEqual(output, args)
            elif module == 'voice':
                self.assertEqual(output[:2], ['--config', str(local/'voice/voice.yaml')])
                self.assertEqual(output[-1], str(self.home/'.local/state/sim2real/workbench/language.json'))
            elif module in ('temperature', 'hand'):
                config = 'temperature.yaml' if module == 'temperature' else 'hands.yaml'
                self.assertEqual(output[:2], ['--config', str(local/module/config)])

    def test_video_uses_separate_stream_config(self):
        (self.root/'.env').write_text('# no ROS required\n')
        self.install('--no-reload', 'video')
        launcher = self.home/'.local/libexec/sim2real/video'
        program = self.root/'install/robot_video_sender/lib/robot_video_sender/video_sender'
        program.parent.mkdir(parents=True)
        program.write_text('#!/usr/bin/env bash\nprintf "%s\\n" "$@"\n')
        program.chmod(0o755)
        config = self.local/'video/pico-video.yaml'
        self.assertNotEqual(subprocess.run([launcher, '--check'], env=self.env, capture_output=True).returncode, 0)
        shutil.copyfile(ROOT/'configs/robots/g1/services/pico-video.yaml.example', config)
        for args in ([], ['--check']):
            result = subprocess.run([launcher, *args], cwd='/', env=self.env,
                                    capture_output=True, text=True, check=True)
            self.assertEqual(result.stdout.splitlines(), ['--config', str(config), *args])

    def test_temperature_status_is_read_only_fresh_and_robot_specific(self):
        env = dict(self.env, XDG_RUNTIME_DIR=str(self.root))
        status = self.root/'sim2real-temperature.json'

        def read(robot='lab'):
            return subprocess.run(['python3', self.root/'scripts/robot.py', 'temperature', robot],
                                  env=env, capture_output=True, text=True)

        self.assertNotEqual(read().returncode, 0)
        now = time.monotonic()
        sample = dict(schema_version=1, robot='lab', sequence=1, received_monotonic_s=now,
                      valid_until_monotonic_s=now + 20,
                      components=[dict(id='board', celsius=[41.5], alarm=False)])
        status.write_text(json.dumps(sample))
        self.assertEqual(json.loads(read().stdout), sample)
        self.assertNotEqual(read('other').returncode, 0)
        multi = dict(sample, schema_version=2, sources={
            'body': dict(sample, state='online'),
            'left': dict(sample, state='online', valid_until_monotonic_s=now - 1),
            'right': dict(state='unsupported')})
        del multi['components']
        status.write_text(json.dumps(multi))
        result = json.loads(read().stdout)['sources']
        self.assertEqual(result['left']['state'], 'expired')
        self.assertNotIn('components', result['left'])
        self.assertEqual(result['body']['components'], sample['components'])
        del multi['sources']['body']
        status.write_text(json.dumps(multi))
        self.assertNotEqual(read().returncode, 0)
        for invalid in (dict(valid_until_monotonic_s=now - 1), dict(schema_version=2),
                        dict(components=sample['components'] * 2), dict(components=[])):
            status.write_text(json.dumps({**sample, **invalid}))
            self.assertNotEqual(read().returncode, 0)

    def test_temperature_provider_uses_overlay_and_rejects_simulation(self):
        shutil.copyfile(ROOT/'scripts/load_runtime_env.sh', self.root/'scripts/load_runtime_env.sh')
        (self.root/'.env').write_text('source "$root/scripts/load_runtime_env.sh"\n')
        program = self.root/'scripts/services/temperature.sh'
        config = self.local.parent/'lab/temperature/temperature.yaml'
        config.parent.mkdir(parents=True)
        config.write_text('test: true\n')
        primary, old = self.root/'overlay', self.root/'install/lab_pkg'
        for prefix in (primary, old):
            marker = prefix/'share/ament_index/resource_index/packages/lab_pkg'
            marker.parent.mkdir(parents=True)
            marker.touch()
            binary = prefix/'lib/lab_pkg/monitor'
            binary.parent.mkdir(parents=True)
            binary.write_text('#!/usr/bin/env bash\nprintf "%s\\n" "$0" "$@"\n')
            binary.chmod(0o755)
        (primary/'share/ament_index/resource_index/packages/robot_description').touch()
        profile = primary/'lib/robot_description/robot_profile'
        profile.parent.mkdir(parents=True)
        profile.write_text("""#!/usr/bin/env bash
echo '{"voice_provider":"","temperature_provider":"lab_monitor"}'
""")
        profile.chmod(0o755)
        env = dict(self.env, AMENT_PREFIX_PATH=os.pathsep.join(map(str, (primary, old))),
                   SIM2REAL_ROBOT='lab', SIM2REAL_SIM_PRESET='0')

        def run():
            return subprocess.run(['bash', program], env=env, capture_output=True, text=True)

        selected = self.root/'install/robot_temperature/lib/robot_temperature/temperature_node'
        selected.parent.mkdir(parents=True)
        shutil.copy(primary/'lib/lab_pkg/monitor', selected)
        result = run()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout.splitlines(), [str(selected), '--config', str(config),
                                                     '--robot', 'lab', '--provider', 'lab_monitor',
                                                     '--log-dir', str(self.root/'data/temperature/lab')])
        config.unlink()
        self.assertEqual(run().returncode, 78)
        config.touch()
        env['SIM2REAL_SIM_PRESET'] = '1'
        result = run()
        self.assertEqual(result.returncode, 78)
        self.assertIn('simulation', result.stderr)
        env['SIM2REAL_SIM_PRESET'] = '0'
        selected.unlink()
        result = run()
        self.assertEqual(result.returncode, 78)
        self.assertIn('No temperature monitor installed for lab', result.stderr)
        unit = (self.root/'scripts/services/systemd/sim2real-temperature.service').read_text()
        self.assertIn('RestartPreventExitStatus=78', unit)

    def test_custom_hand_and_read_only_checks(self):
        (self.root/'.env').write_text('# Offline test\n')
        config = self.local/'hand/hands.yaml'
        config.touch()
        program = self.root/'install/robot_hand/lib/robot_hand/hand_node'
        program.parent.mkdir(parents=True)
        program.write_text('#!/usr/bin/env bash\nprintf "%s\\n" "$SIM2REAL_HAND_INSTANCE" "$@"\n')
        program.chmod(0o755)
        self.install('--no-reload', 'hand')
        launcher = self.home/'.local/libexec/sim2real/hand'
        for mode in ('--check-driver', '--read-only'):
            result = subprocess.run([launcher, 'gripper', mode], cwd='/', env=self.env,
                                    text=True, capture_output=True, check=True)
            self.assertEqual(result.stdout.splitlines(), ['gripper', '--config', str(config), '--instance', 'gripper', mode])
        for args in ([], ['..'], ['left'], ['gripper', '--check'], ['gripper', '--read-only', '--extra']):
            result = subprocess.run([launcher, *args], env=self.env, text=True, capture_output=True)
            self.assertEqual(result.returncode, 2)
            self.assertFalse(result.stdout)

        specific = self.local.parent/'lab/hand/hands.yaml'
        specific.parent.mkdir(parents=True)
        specific.touch()
        result = subprocess.run([launcher, 'gripper', '--check-driver'], cwd='/',
                                env=dict(self.env, SIM2REAL_ROBOT='lab'),
                                text=True, capture_output=True, check=True)
        self.assertEqual(result.stdout.splitlines()[2], str(specific))
        result = subprocess.run([launcher, 'gripper', '--check-driver'], cwd='/',
                                env=dict(self.env, SIM2REAL_ROBOT='lab2'),
                                text=True, capture_output=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('lab2/hand/hands.yaml', result.stderr)
        result = subprocess.run([launcher, 'gripper'], env=dict(self.env, SIM2REAL_ROBOT='../bad'),
                                capture_output=True)
        self.assertEqual(result.returncode, 78)

    def test_service_semantics_and_paths(self):
        for path in (self.root/'scripts/services/systemd').glob('*.service'):
            self.assertTrue(path.name.startswith('sim2real-'), path)
            content = path.read_text()
            self.assertIn('Description=Sim2Real ', content)
            self.assertNotIn('/home/unitree', content)
            self.assertIn('WorkingDirectory=%h', content)
            for line in content.splitlines():
                if line.startswith(('ExecStart=', 'ExecStartPre=')):
                    self.assertIn('%h/.local/libexec/sim2real/', line)
            self.assertIn('Restart=on-failure', content)
        workbench = (self.root/'scripts/services/systemd/sim2real-workbench.service').read_text()
        self.assertIn('KillMode=process', workbench)
        video = (self.root/'scripts/services/systemd/sim2real-video.service').read_text()
        self.assertNotIn('sim2real-camera', video)

    def setup_camera(self):
        (self.root/'.env').write_text('# Test environment: no ROS or hardware.\n')
        program = self.root/'install/robot_camera/lib/robot_camera/camera_node'
        program.parent.mkdir(parents=True)
        program.write_text('#!/usr/bin/env bash\nprintf "%s\\n" "$@"\n')
        program.chmod(0o755)

    def test_named_camera_and_non_sv1_head(self):
        self.setup_camera()
        self.install('--no-reload', 'camera')
        launcher = self.home/'.local/libexec/sim2real/camera'
        custom = self.local/'camera/external config.yaml'
        custom.write_text('channel: 2\n')
        spec = {'driver': 'external', 'driver_config': custom.name, 'frame_id': 'lens',
                'driver_options': {'mode': '${CAMERA_MODE:-dual stream}'},
                'width': 800, 'height': 600, 'fps': 15}
        (self.local/'camera/external.yaml').write_text(yaml.safe_dump(spec['driver_options']))
        self.config.write_text(yaml.safe_dump({'head_rgb': spec, 'desk': {**spec, 'driver_options': 'external.yaml'}}))
        for name in ('head_rgb', 'desk'):
            result = subprocess.run([launcher, name, '--check'], env=self.env, cwd='/',
                                    capture_output=True, text=True, check=True)
            self.assertEqual(result.stdout.splitlines(), ['--driver', 'external', '--camera', name,
                '--width', '800', '--height', '600', '--fps', '15', '--frame-id', 'lens',
                '--driver-config', str(custom), '--option', 'mode=dual stream', '--check-driver'])
        self.config.write_text('head_rgb: {}\nhead_rgb: {}\n')
        failed = subprocess.run([launcher, 'head_rgb', '--check'], env=self.env, capture_output=True, text=True)
        self.assertIn('Duplicate key', failed.stderr)
        for patch in ({'driver': '/tmp/plugin.so'}, {'fps': False}, {'stride': 2}, {'width': -5},
                      {'driver_options': []}, {'driver_options': {'a=b': 'x'}}, {'driver_options': {'k': 1}}):
            self.config.write_text(yaml.safe_dump({'head_rgb': {**spec, **patch}}))
            failed = subprocess.run([launcher, 'head_rgb', '--check'], env=self.env, capture_output=True, text=True)
            self.assertNotEqual(failed.returncode, 0)
            self.assertFalse(failed.stdout)

    def test_camera_instances_use_configured_devices_and_distinct_topics(self):
        self.setup_camera()
        devices = {}
        for side in ('left', 'right'):
            device = self.root/f'{side} camera'
            device.touch()
            devices[side] = device
            self.env[f'SIM2REAL_{side.upper()}_WRIST_CAMERA_DEVICE'] = str(device)
        self.install('--no-reload', 'camera')
        launcher = self.home/'.local/libexec/sim2real/camera'
        for side in devices:
            result = subprocess.run(['bash', str(launcher), f'{side}_wrist_rgb'], cwd='/',
                env=self.env, capture_output=True, text=True, check=True)
            self.assertEqual(result.stdout.splitlines(), ['--driver', 'uvc', '--camera', f'{side}_wrist_rgb',
                '--device', str(devices[side]), '--width', '1280', '--height', '720', '--fps', '30'])
        self.env['SIM2REAL_RIGHT_WRIST_CAMERA_DEVICE'] = str(devices['left'])
        result = subprocess.run(['bash', str(launcher), 'right_wrist_rgb'], env=self.env,
            capture_output=True, text=True)
        self.assertEqual(result.returncode, 1)
        self.assertIn('different devices', result.stderr)
        devices['left'].unlink()
        result = subprocess.run(['bash', str(launcher), 'left_wrist_rgb'], env=self.env,
            capture_output=True, text=True)
        self.assertEqual(result.returncode, 1)
        self.assertIn(str(devices['left']), result.stderr)
        for arguments in ([], ['left_wrist_rgb', 'extra']):
            result = subprocess.run(['bash', str(launcher), *arguments], env=self.env,
                capture_output=True, text=True)
            self.assertEqual(result.returncode, 2)


if __name__ == '__main__':
    # The minimal install profile runs this entry point directly.
    from inspect_setup_test import InspectSetupTest

    unittest.main()
