"""The restart hold of mowbite_logic while the drivers of the platform are switched off (hardware false, as an
installation leaves them): the logic runs alone, so the emergency of the missing driver stands, and is killed in it.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_drivers_off.py
"""
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import unittest

import launch
import launch_testing.actions
from launch.actions import ExecuteProcess

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import TestShutdown, layers, package_program, stop_process  # noqa: E402,F401


def generate_test_description():
    # The tests start the logic; without a process of its own the launch would end at once.
    keep = ExecuteProcess(cmd=["sleep", "infinity"])
    return launch.LaunchDescription([keep, launch_testing.actions.ReadyToTest()]), {}


class TestDriversOff(unittest.TestCase):
    def setUp(self):
        self.data = tempfile.mkdtemp(prefix="mowbite_drivers_off_")
        self.addCleanup(shutil.rmtree, self.data, True)
        self.hold = os.path.join(self.data, "restart-hold.json")

    # The record, empty for none written after began (ns).
    def session(self, began=0):
        path = os.path.join(self.data, "os-session.json")
        try:
            with open(path) as f:
                return json.load(f) if os.stat(path).st_mtime_ns > began else {}
        except (OSError, ValueError):
            return {}

    # One run of the logic until its record has the emergency and drivers_off as given, then killed.
    def run_and_kill(self, hardware, drivers_off):
        began = time.time_ns() if self.session() else 0
        logic = subprocess.Popen([package_program("mowbite_logic", "mowbite_logic_node"), "--ros-args",
                                  "--params-file", layers.geometry("tron"), "-p", f"data_dir:={self.data}",
                                  "-p", f"hardware:='{hardware}'"])
        try:
            wanted = {"state": "IDLE", "emergency": True, "clean": False, "drivers_off": drivers_off}
            end = time.time() + 25
            while time.time() < end:
                now = self.session(began)
                if {key: now.get(key) for key in wanted} == wanted:
                    return
                time.sleep(0.2)
            self.fail(f"os-session.json: {self.session()}")
        finally:
            stop_process(logic, signal.SIGKILL)

    def test_1_the_missing_driver_alone_does_not_hold(self):
        self.run_and_kill("false", True)
        self.run_and_kill("false", True)
        self.assertFalse(os.path.exists(self.hold))

    def test_2_with_the_drivers_on_it_holds(self):
        self.run_and_kill("true", False)
        self.run_and_kill("true", False)
        self.assertTrue(os.path.exists(self.hold))

    def test_3_a_hold_from_before_goes_on_over_the_switch(self):
        self.run_and_kill("true", False)
        # It holds from this start on: the record says so as well, should the file get lost.
        self.run_and_kill("false", False)
        self.assertTrue(os.path.exists(self.hold))
        os.remove(self.hold)
        self.run_and_kill("false", False)
        self.assertTrue(os.path.exists(self.hold))
