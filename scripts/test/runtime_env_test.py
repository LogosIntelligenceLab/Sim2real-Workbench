"""Check robot NIC selection without changing network devices or starting ROS."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from xml.etree import ElementTree

import yaml


ROOT = Path(__file__).resolve().parents[2]
ROBOT_MAC = '02:11:22:33:44:55'


class RuntimeProfileTest(unittest.TestCase):
    def test_default_wbc_is_scoped_to_robot(self):
        def lookup(robot):
            return subprocess.check_output([sys.executable, ROOT / 'scripts/robot.py', 'describe',
                                            robot, '--field', 'default_wbc_config'], text=True).strip()
        self.assertEqual(lookup('g1'), str(ROOT / 'configs/robots/g1/wbc/mimiclite_v1_1.yaml'))
        sys.path.insert(0, str(ROOT / 'scripts'))
        from robot import default_wbc_config
        self.assertEqual(default_wbc_config(dict(robot='lab_bot', wbc_config='')), '')

    def test_hand_selection(self):
        source = ROOT / 'configs/robots/g1/robot.yaml'
        profile = yaml.safe_load(source.read_text())
        for key in ('reference_config', 'retarget_config', 'planner_config', 'wbc_config'):
            profile[key] = str((source.parent / profile[key]).resolve())
        with tempfile.TemporaryDirectory() as directory:
            instance = Path(directory) / 'runtime.yaml'
            launch = [sys.executable, ROOT / 'scripts/runtime.py', '--dry-run', '--config', instance]
            for hand in ('none', 'revo2', 'uninstalled'):
                instance.write_text(yaml.safe_dump({**profile, 'hand_id': hand}))
                for module in ('simulator', 'reference', 'workbench', 'wbc'):
                    p = subprocess.run([*launch, module], capture_output=True, text=True)
                    if hand == 'uninstalled':
                        self.assertEqual(p.returncode, 2)
                        continue
                    self.assertEqual(p.returncode, 0, p.stderr)
                    config = json.loads(p.stdout)
                    self.assertEqual(config['environment']['SIM2REAL_HAND'], hand)
                    if module != 'workbench':
                        args = config['command']
                        self.assertEqual(args[args.index('--hand') + 1], hand)

    def test_motion_overrides_follow_the_selected_robot(self):
        source = ROOT / 'configs/robots/g1/robot.yaml'
        profile = yaml.safe_load(source.read_text())
        for key in ('reference_config', 'retarget_config', 'planner_config', 'wbc_config'):
            profile[key] = str((source.parent / profile[key]).resolve())
        with tempfile.TemporaryDirectory() as directory:
            instance = Path(directory) / 'runtime.yaml'
            launch = [sys.executable, ROOT / 'scripts/runtime.py', '--dry-run', '--config', instance, 'reference']
            for mode in ('planner', 'vla'):
                key = mode + '_config'
                filename = mode + '.yaml'
                settings = instance.parent / filename
                instance.write_text(yaml.safe_dump({**profile, key: filename}))
                settings.write_text('robot: g1\n')
                result = subprocess.run(launch, check=True, capture_output=True, text=True)
                args = json.loads(result.stdout)['command']
                self.assertEqual(args[args.index(f'--{mode}-config') + 1], str(settings))
                for foreign in ('robot: lab_bot', 'robot: other'):
                    with self.subTest(mode=mode, foreign=foreign):
                        settings.write_text(foreign)
                        result = subprocess.run(launch, capture_output=True, text=True)
                        self.assertEqual(result.returncode, 2)
                        self.assertIn(f'{key} robot disagree', result.stderr)

    def test_optional_and_invalid_wbc(self):
        launcher = [sys.executable, ROOT / 'scripts/runtime.py', '--dry-run', '--config']
        body = ROOT / 'configs/robots/g1/robot.yaml'
        with tempfile.TemporaryDirectory() as directory:
            profile = yaml.safe_load(body.read_text())
            profile.pop('wbc_config')
            for key in ('reference_config', 'retarget_config', 'planner_config'):
                profile[key] = str((body.parent / profile[key]).resolve())
            path = Path(directory) / 'runtime.yaml'
            path.write_text(yaml.safe_dump(profile))
            subprocess.run([*launcher, path, 'workbench'], check=True, capture_output=True)
            missing = subprocess.run([*launcher, path, 'wbc'], capture_output=True, text=True)
            self.assertEqual(missing.returncode, 2)
            self.assertIn('No wbc_config', missing.stderr)
            profile['wbc_config'] = 'missing-controller.yaml'
            path.write_text(yaml.safe_dump(profile))
            result = subprocess.run([*launcher, path, 'workbench'], capture_output=True, text=True)
            self.assertEqual(result.returncode, 2)
            self.assertIn('Missing wbc_config', result.stderr)


class RuntimeEnvTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix='sim2real-runtime-')
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)/'checkout with spaces'
        (self.root/'scripts').mkdir(parents=True)
        (self.root/'configs/local').mkdir(parents=True)
        self.loader = self.root/'scripts/load_runtime_env.sh'
        shutil.copyfile(ROOT/'scripts/load_runtime_env.sh', self.loader)
        self.config = self.root/'configs/local/runtime.env'
        self.config.write_text('')
        self.net = self.root/'net'
        self.net.mkdir()
        self.env = {k: v for k, v in os.environ.items()
                    if not k.startswith('SIM2REAL_') and k != 'AMENT_PREFIX_PATH'}

    def test_workbench_selects_robot_before_network_settings(self):
        self.config.write_text('SIM2REAL_ROBOT=g1\n')
        for robot, settings in (('g1', 'SIM2REAL_ROBOT_INTERFACE_MAC=invalid'),
                                ('lab_bot', 'SIM2REAL_ROBOT_INTERFACE=lab0')):
            path = self.config.parent / robot / 'runtime.env'
            path.parent.mkdir()
            path.write_text(settings + '\n')
        launcher = self.root / 'scripts/services/workbench.sh'
        launcher.parent.mkdir()
        shutil.copyfile(ROOT / 'scripts/services/workbench.sh', launcher)
        (self.root / '.env').write_text('source "$root/scripts/load_runtime_env.sh"\n')
        binary = self.root / 'install/robot_workbench/lib/robot_workbench/workbench'
        binary.parent.mkdir(parents=True)
        binary.write_text('#!/bin/bash\necho "$SIM2REAL_ROBOT $SIM2REAL_ROBOT_INTERFACE"\n')
        binary.chmod(0o755)
        result = subprocess.check_output(['bash', launcher, '--robot', 'lab_bot'],
                                         text=True, env=self.env)
        self.assertEqual(result.strip(), 'lab_bot lab0')
        self.assertNotEqual(subprocess.run(['bash', launcher, '--robot', '../bad'],
                                            env=self.env, capture_output=True).returncode, 0)

    def device(self, name, mac):
        device = self.net/name
        device.mkdir()
        (device/'address').write_text(mac+'\n')

    def resolve(self, mac=ROBOT_MAC):
        return subprocess.run(
            ['bash', '-uc', 'source "$1"; _sim2real_interface_for_mac "$2" "$3"',
             'test', str(self.loader), mac, str(self.net)],
            env=self.env, text=True, capture_output=True)

    def test_preset_ignores_saved_hardware_domain_and_mac(self):
        self.config.write_text('SIM2REAL_ROBOT_INTERFACE_MAC=invalid\nROS_DOMAIN_ID=0\n')
        for overrides, domain in (({}, '37'), ({'SIM2REAL_SIM_DOMAIN_ID':'185'}, '185')):
            result = subprocess.run(['bash', '-euc',
                'source "$1"\nsource "$1"\necho "$SIM2REAL_ROBOT_INTERFACE $ROS_DOMAIN_ID"',
                'test', str(self.loader)], text=True, capture_output=True, check=True,
                env={**self.env, 'SIM2REAL_SIM_PRESET':'1', 'ROS_DOMAIN_ID':'0', **overrides})
            self.assertEqual(result.stdout.strip(), 'lo ' + domain)

    def test_instance_interface_survives_stale_preset_and_local_mac(self):
        source = ROOT / 'configs/robots/g1/robot.yaml'
        profile = yaml.safe_load(source.read_text())
        for key in ('reference_config', 'retarget_config', 'planner_config', 'wbc_config'):
            profile[key] = str((source.parent / profile[key]).resolve())
        path = self.root / 'instance.yaml'
        path.write_text(yaml.safe_dump({**profile, 'robot_interface': 'lo'}))
        self.config.write_text('SIM2REAL_ROBOT=g1\nSIM2REAL_SIM_PRESET=1\n'
                               'SIM2REAL_ROBOT_INTERFACE_MAC=invalid\nROS_DOMAIN_ID=0\n')
        stale = dict(self.env, SIM2REAL_SIM_PRESET='1', SIM2REAL_ROBOT_INTERFACE='old0',
                     CYCLONEDDS_URI='old.xml')
        for module in ('reference', 'simulator', 'workbench'):
            with self.subTest(module=module):
                result = subprocess.run(
                    [sys.executable, ROOT / 'scripts/runtime.py', '--dry-run', '--config', path, module],
                    env=stale, text=True, capture_output=True, check=True)
                selected = json.loads(result.stdout)['environment']
                self.assertEqual(selected['SIM2REAL_ROBOT_INTERFACE'], 'lo')
                uri = ElementTree.fromstring(selected['CYCLONEDDS_URI'])
                self.assertEqual([nic.get('name') for nic in uri.iter('NetworkInterface')], ['lo'])
                self.assertEqual(uri.findtext('Domain/General/AllowMulticast'), 'spdp')
                # Child launchers may source the environment more than once.
                loaded = subprocess.run(
                    ['bash', '-euc', 'source "$1"; source "$1"; '
                     'echo "$SIM2REAL_ROBOT $ROS_DOMAIN_ID $SIM2REAL_ROBOT_INTERFACE"',
                     'test', str(self.loader)],
                    env={**stale, **selected}, text=True, capture_output=True, check=True)
                self.assertEqual(loaded.stdout.strip(), f"g1 {profile['ros_domain_id']} lo")

    def test_instance_without_interface_follows_local_mac(self):
        mac = Path('/sys/class/net/lo/address').read_text().strip()
        self.config.write_text(f'SIM2REAL_ROBOT_INTERFACE_MAC={mac}\n')
        result = subprocess.run(
            [sys.executable, ROOT / 'scripts/runtime.py', '--dry-run', '--config',
             ROOT / 'configs/robots/g1/robot.yaml', 'workbench'],
            env=dict(self.env, SIM2REAL_SIM_PRESET='1', SIM2REAL_INSTANCE_INTERFACE='old0'),
            text=True, capture_output=True, check=True)
        selected = json.loads(result.stdout)['environment']
        self.assertNotIn('SIM2REAL_INSTANCE_INTERFACE', selected)
        loaded = subprocess.run(
            ['bash', '-euc', 'source "$1"; echo "$SIM2REAL_ROBOT $SIM2REAL_ROBOT_INTERFACE"',
             'test', str(self.loader)],
            env=dict(self.env, **selected, SIM2REAL_ROBOT_INTERFACE='old0'),
            text=True, capture_output=True, check=True)
        self.assertEqual(loaded.stdout.strip(), 'g1 lo')

    def test_selection_follows_mac_when_eth_numbers_swap(self):
        self.device('eth0', '02:66:77:88:99:aa')
        self.device('eth1', ROBOT_MAC)
        first = self.resolve(ROBOT_MAC.upper())
        self.assertEqual((first.returncode, first.stdout), (0, 'eth1\n'))
        (self.net/'eth0').rename(self.net/'temporary')
        (self.net/'eth1').rename(self.net/'eth0')
        (self.net/'temporary').rename(self.net/'eth1')
        second = self.resolve()
        self.assertEqual((second.returncode, second.stdout), (0, 'eth0\n'))

    def test_missing_mac_does_not_select_another_interface(self):
        self.device('eth0', '02:66:77:88:99:aa')
        result = self.resolve()
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(result.stdout, '')
        self.assertIn('unavailable', result.stderr)

    def test_duplicate_mac_is_rejected(self):
        self.device('eth0', ROBOT_MAC)
        self.device('eth1', ROBOT_MAC)
        result = self.resolve()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('Multiple interfaces', result.stderr)

    def test_invalid_mac_is_rejected(self):
        for mac in ('*', '02:11:22:33:44', 'zz:11:22:33:44:55'):
            with self.subTest(mac=mac):
                result = self.resolve(mac)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn('Invalid', result.stderr)

    def test_loader_exports_resolved_name_and_preserves_shell_options(self):
        loopback_mac = Path('/sys/class/net/lo/address').read_text().strip()
        self.config.write_text('SIM2REAL_ROBOT_INTERFACE=stale0\n'
                               f'SIM2REAL_ROBOT_INTERFACE_MAC={loopback_mac}\n')
        for options in ('set +a', 'set -a'):
            with self.subTest(options=options):
                result = subprocess.run(
                    ['bash', '-euc', options+'; source "$1"; '
                     'printf "%s\\n" "$-"; printenv SIM2REAL_ROBOT_INTERFACE',
                     'test', str(self.loader)],
                    env=self.env, text=True, capture_output=True, check=True)
                flags, name = result.stdout.splitlines()
                self.assertEqual(name, 'lo')
                self.assertEqual('a' in flags, options == 'set -a')

    def test_name_only_configuration_remains_supported(self):
        self.config.write_text('SIM2REAL_ROBOT_INTERFACE=robot0\n')
        result = subprocess.run(
            ['bash', '-euc', 'source "$1"; printenv SIM2REAL_ROBOT_INTERFACE',
             'test', str(self.loader)],
            env=self.env, text=True, capture_output=True, check=True)
        self.assertEqual(result.stdout, 'robot0\n')

    def test_workspace_and_xr_use_unicast_data_on_selected_interface(self):
        # Exercise both startup paths with dummy ROS setup files and no DDS participants.
        shutil.copyfile(ROOT/'.env.example', self.root/'.env')
        shutil.copyfile(ROOT/'scripts/ros_dds_env.sh', self.root/'scripts/ros_dds_env.sh')
        install = self.root/'install'
        install.mkdir()
        for setup in ('setup.bash', 'local_setup.bash'):
            (install/setup).touch()
        xr = self.root/'src/hardware/pico/xr_service'
        xr.mkdir(parents=True)
        shutil.copyfile(ROOT/'src/hardware/pico/xr_service/run_service.sh', xr/'run_service.sh')
        (xr/'runtime.py').write_text('from pathlib import Path\nprint(Path(__file__).parent)\n')
        show = 'printenv ROS_DOMAIN_ID RMW_IMPLEMENTATION CYCLONEDDS_URI SIM2REAL_HARDWARE_CYCLONEDDS_URI'
        process = xr/'RoboticsServiceProcess'
        process.write_text('#!/bin/bash\n'+show+'\n')
        process.chmod(0o755)
        self.config.write_text('SIM2REAL_ROBOT_INTERFACE=eth1\nROS_DOMAIN_ID=0\n')
        env = dict(self.env, SIM2REAL_ROS_SETUP=str(install/'setup.bash'),
                   SIM2REAL_INSTALL_ROOT=str(install), ROS_DOMAIN_ID='42', CYCLONEDDS_URI='old')
        for command in ('source .env; '+show, 'source scripts/load_runtime_env.sh; bash src/hardware/pico/xr_service/run_service.sh'):
            with self.subTest(command=command):
                out = subprocess.check_output(['bash', '-ec', command], cwd=self.root, env=env, text=True)
                domain, rmw, uri, hardware = out.splitlines()
                self.assertEqual((domain, rmw), ('42', 'rmw_cyclonedds_cpp'))
                for xml, multicast in ((uri, 'spdp'), (hardware, 'true')):
                    general = ElementTree.fromstring(xml).find('Domain/General')
                    self.assertEqual(general.find('Interfaces/NetworkInterface').get('name'), 'eth1')
                    self.assertEqual(general.findtext('AllowMulticast'), multicast)

    def test_environment_entry_stops_when_mac_lookup_fails(self):
        self.config.write_text('SIM2REAL_ROBOT_INTERFACE=eth0\n'
                               'SIM2REAL_ROBOT_INTERFACE_MAC=invalid\n')
        entry = self.root/'.env'
        shutil.copyfile(ROOT/'.env.example', entry)
        result = subprocess.run(['bash', '-uc', 'source "$1"', 'test', str(entry)],
                                env=self.env, text=True, capture_output=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('Invalid SIM2REAL_ROBOT_INTERFACE_MAC', result.stderr)
        self.assertNotIn('Build Sim2Real', result.stderr)


if __name__ == '__main__':
    unittest.main()
