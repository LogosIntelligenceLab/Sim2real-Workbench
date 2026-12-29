"""Exercise deployment checks offline without starting any service."""
from contextlib import redirect_stdout
import importlib.util
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location(
    "inspect_setup", ROOT / "docs/skills/sim2real/scripts/inspect_setup.py")
setup = importlib.util.module_from_spec(spec)
spec.loader.exec_module(setup)
inspection = setup.inspection


class InspectSetupTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.services = inspection.discover(setup.SERVICES)

    def test_new_service_without_changes_to_checker_or_installer(self):
        directory = self.root / "scripts/services"
        shutil.copytree(setup.SERVICES, directory)
        (directory / "systemd/sim2real-lidar@.service").touch()
        (directory / "checks/lidar.conf").write_text("--check lidars\n")
        launcher = directory / "lidar.sh"
        launcher.write_text("#!/bin/sh\nexit 1\n")
        launcher.chmod(0o755)
        services = inspection.discover(directory)
        self.assertEqual(inspection.resolve(services, "lidar/top").unit_name("lidar/top"),
                         "sim2real-lidar@top.service")
        with self.assertRaisesRegex(ValueError, "lidar"):
            inspection.check_coverage(services, {}, [], list(self.services))
        dry = subprocess.check_output([directory / "install.sh", "--dry-run", "lidar"], text=True)
        self.assertIn("sim2real-lidar@.service", dry)
        path = subprocess.check_output(["bash", "-ec", 'root=$PWD; source scripts/services/config.sh; '
                                        'sim2real_service_config lidars'], cwd=self.root, text=True,
                                       env=dict(os.environ, SIM2REAL_ROBOT="demo"))
        self.assertEqual(Path(path.strip()), self.root / "configs/local/demo/lidar/lidars.yaml")
        (directory / "checks/lidar.conf").write_text("--start lidars\n")
        with self.assertRaisesRegex(ValueError, "Invalid inspection"):
            inspection.discover(directory)

    def test_full_coverage_includes_xr_workbench_and_unconfigured_groups(self):
        with self.assertRaisesRegex(ValueError, "temperature, voice, workbench, xr"):
            inspection.check_coverage(self.services, {}, ["video"], ["hand", "camera"])
        with self.assertRaisesRegex(ValueError, "Selected and excluded: camera"):
            inspection.check_coverage(self.services, {}, ["camera/front"], ["camera"])
        report = setup.service_coverage(self.services, self.root, {"temperature_provider": "driver"},
                                        {}, ["camera/front"])
        self.assertFalse(report["voice"]["selected"])
        self.assertEqual(report["temperature"]["provider"], "driver")
        self.assertTrue(report["camera"]["multiple"])

    def test_all_instances_required(self):
        files = {}
        for group in ("camera", "hand"):
            path = self.root / group
            path.write_text("left: {}\nright: {}\n")
            files[group] = {"path": str(path)}
        selected = ["camera/left", "hand/left", "voice", "temperature", "xr", "workbench", "video"]
        with self.assertRaisesRegex(ValueError, "camera/right, hand/right"):
            inspection.check_coverage(self.services, files, selected, [])
        selected.extend(["camera/right", "hand/right"])
        inspection.check_coverage(self.services, files, selected, [])
        with self.assertRaisesRegex(ValueError, "Unknown instances"):
            inspection.check_coverage(self.services, files, selected + ["hand/other"], [])
        for content in ("[]", "left: {}\nleft: {}", "bad/name: {}", ""):
            path.write_text(content)
            with self.assertRaises(ValueError):
                inspection.check_coverage(self.services, files, selected, [])

    def test_unit_provenance_including_stale_instance(self):
        service = self.services["camera"]
        launcher = self.root / ".local/libexec/sim2real/camera"
        launcher.parent.mkdir(parents=True)
        fragment = self.root / "sim2real-camera@front.service"
        fragment.symlink_to(service.unit)
        state = dict(ActiveState="active", SubState="running", UnitFileState="enabled", NRestarts="1",
                     NeedDaemonReload="no", FragmentPath=str(fragment))
        with patch.object(Path, "home", return_value=self.root), patch.object(setup, "command") as command:
            command.return_value = "\n".join(f"{key}={value}" for key, value in state.items())
            with self.assertRaisesRegex(ValueError, "unexpected launcher"):
                setup.check_unit("camera/front", service)
            launcher.symlink_to(setup.SERVICES / "camera.sh")
            self.assertEqual(setup.check_unit("camera/front", service)["NRestarts"], "1")
            self.assertIn("sim2real-camera@front.service", command.call_args.args[0])
            old = self.root / "old.service"
            old.write_bytes(service.unit.read_bytes())
            for field, value in (("ActiveState", "inactive"), ("UnitFileState", "disabled"),
                                 ("SubState", "exited"), ("NeedDaemonReload", "yes"),
                                 ("FragmentPath", str(old)), ("FragmentPath", "")):
                with self.subTest(field=field), self.assertRaises(ValueError):
                    inspection.verify_unit(service, "camera/front", {**state, field: value})

    def test_reference_rates(self):
        path = self.root / "reference.yaml"
        path.write_text("publish_hz: 50\n")
        self.assertEqual(setup.reference_rates(path), {"publish_hz": 50, "retarget_hz": 50})
        path.write_text("publish_hz: 50\nretarget_hz: 30\n")
        self.assertEqual(setup.reference_rates(path)["retarget_hz"], 30)
        for config in ("", "retarget_hz: 50", "publish_hz: 25", "publish_hz: 50\nretarget_hz: -1",
                       "publish_hz: 50\nretarget_hz: .nan", "publish_hz: 50\nretarget_hz: 501"):
            path.write_text(config)
            with self.assertRaises(ValueError):
                setup.reference_rates(path)

    def test_complete_cli_only_calls_read_only_checks(self):
        original = setup.command
        def run(args, env):
            if str(args[0]).endswith("workbench.sh"):
                self.assertIn("--preflight", args)
                self.assertIn("--state-dir", args)
                return '{"ready":true}'
            if str(args[0]).endswith(".sh"):
                self.assertEqual(args[-1], "--check")
                return ""
            return original(args, env)
        argv = ["inspect_setup", "--robot", "g1", "--hand", "none", "--preflight", "robot",
                "--service", "xr", "--service", "video", "--service", "temperature",
                "--exclude-service", "hand", "--exclude-service", "camera", "--require-coverage"]
        for expected in (1, 0):
            out = io.StringIO()
            with patch.object(sys, "argv", argv), patch.object(setup, "command", side_effect=run), redirect_stdout(out):
                self.assertEqual(setup.main(), expected, out.getvalue())
            report = json.loads(out.getvalue())
            self.assertTrue(report["checks"]["workbench"]["ready"])
            self.assertEqual(report["checks"]["xr"], "ok")
            if expected:
                self.assertIn("voice", report["errors"]["coverage"])
                self.assertNotIn("deployment", report)
                argv.extend(["--service", "voice"])
            else:
                self.assertFalse(report["errors"])
                self.assertIn("sim2real-workbench.service", report["deployment"]["units"])
                self.assertIn("xr", report["deployment"]["modules"])
                self.assertNotIn("camera", report["deployment"]["modules"])
        with patch.object(sys, "argv", argv + ["--check-units"]), patch.object(setup, "command", side_effect=run), \
                patch.object(setup, "check_unit", side_effect=ValueError("stale unit")), redirect_stdout(io.StringIO()) as out:
            self.assertEqual(setup.main(), 1)
            report = json.loads(out.getvalue())
            self.assertIn("workbench", report["errors"])
            self.assertNotIn("deployment", report)


if __name__ == "__main__":
    unittest.main()
