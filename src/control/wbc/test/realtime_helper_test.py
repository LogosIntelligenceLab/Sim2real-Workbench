"""Exercise the administrator helper without privileges or scheduling changes."""
import importlib.util
import os
from pathlib import Path
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location("helper", Path(__file__).resolve().parents[1] / "scripts/realtime_helper.py")
helper = importlib.util.module_from_spec(spec)
spec.loader.exec_module(helper)


def status(tgid, parent, uid=1000):
    return {"Tgid": (tgid,), "PPid": (parent,), "Uid": (uid,) * 4}


class HelperTest(unittest.TestCase):
    def setUp(self):
        procs = {10: status(10, 2), 11: status(10, 2), 12: status(12, 10),
                 13: status(13, 2), 14: status(14, 10, 0)}
        mock = patch.object(helper, "status", side_effect=procs.__getitem__)
        mock.start()
        self.addCleanup(mock.stop)

    def test_reject(self):
        for tid, role in [(11, "control"), (10, "ros"), (13, "io"), (14, "io"),
                          (12, "ros"), (12, "other"), (10, "io"), (1, "control")]:
            with self.subTest(tid=tid, role=role), self.assertRaises(PermissionError):
                helper.authorize(1000, 10, tid, role)
        with self.assertRaises(PermissionError):
            helper.authorize(0, 10, 10, "control")

    @patch.object(os, "getppid", return_value=12)
    def test_sudo_chain(self, _):
        with patch.object(os.path, "samefile", side_effect=[True, False]):
            self.assertEqual(helper.caller_pid(), 10)
        with patch.object(os.path, "samefile", side_effect=[True, True]):
            self.assertEqual(helper.caller_pid(), 2)
        with patch.object(os.path, "samefile", return_value=False):
            self.assertEqual(helper.caller_pid(), 12)

    @patch.object(helper, "needs_cpu_budget", return_value=False)
    @patch.object(os, "sched_getparam", return_value=os.sched_param(0))
    @patch.object(os, "sched_getscheduler", return_value=os.SCHED_OTHER)
    @patch.object(os, "sched_setscheduler")
    def test_roles(self, schedule, *_):
        for tid, role, priority in [(10, "control", 2), (11, "ros", 1), (12, "io", 3)]:
            helper.promote(1000, 10, tid, role)
            schedule.assert_called_with(tid, os.SCHED_FIFO, os.sched_param(priority))


if __name__ == "__main__":
    unittest.main()
