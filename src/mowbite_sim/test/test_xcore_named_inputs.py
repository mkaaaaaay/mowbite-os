"""xcore_driver with the named inputs of a variant against fake_xcore: the cover of a YardForce next to its GPIO
lines, a Sabo with its own inputs and no GPIO at all. A named input of a driver the variant does not register would
lose its index on the board, so the driver does not start with it.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_xcore_named_inputs.py
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
import unittest

import launch
import launch_testing.actions
import rclpy
from launch.actions import TimerAction
from mowbite_msgs.msg import HardwareInputs, HardwareStatus

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import (LATCHED, DriverProbe, TestShutdown, fake_xcore, layers, loopback_group,  # noqa: E402,F401
                        package_program, read_json, sim_files, write_json, xcore_battery, xcore_config, xcore_driver)

WORK = tempfile.mkdtemp(prefix="mowbite_xcore_named_")
COVER = {"inputs.named": ["yf_cover_ui:stop1", "yf_cover_ui:lift", "yf_cover_ui:button/2"],
         "inputs.named_reasons": ["stop", "lift", "none"], "inputs.named_delays_ms": [10, 100, 0],
         "inputs.named_roles": ["stop", "lift", "none"]}
SABO = {"robot_firmware": "Sabo", "inputs.named": ["sabo:sensor/stop_top", "sabo:sensor/lift_fl", "sabo:button/home"],
        "inputs.named_reasons": ["stop", "lift", "none"], "inputs.named_delays_ms": [50, 100, 0],
        "inputs.named_roles": ["stop", "lift", "none"]}


def board_files(name):
    work = os.path.join(WORK, name)
    os.makedirs(work)
    state, flags, log, _ = sim_files(work)
    write_json(flags, {})
    return state, flags, log


def driver_config(name, drop=()):
    """nx60i.yaml of the driver for a node in a namespace (its section under /**), without the keys that begin with
    drop: a Sabo has no GPIO table and no cover, and a parameter file cannot hold an empty list."""
    values = {k: v for k, v in layers.parameters([xcore_config()], "xcore_driver").items() if not k.startswith(drop)}
    path = os.path.join(WORK, f"{name}.yaml")
    with open(path, "w") as f:
        json.dump({"/**": {"ros__parameters": values}}, f)
    return path


YF = board_files("yf")
SB = board_files("sabo")
YF_PORT, YF_IP = loopback_group()
SB_PORT, SB_IP = loopback_group()


def generate_test_description():
    yf_board = fake_xcore(YF_PORT, "--flags", YF[1], "--log", YF[2], "--log-max-mb", "20", "--state", YF[0])
    sabo_board = fake_xcore(SB_PORT, "--carrier", "sabo", "--flags", SB[1], "--log", SB[2], "--log-max-mb", "20",
                            "--state", SB[0])
    yf = xcore_driver(YF_IP, YF_PORT, config=driver_config("yf"), node={"namespace": "yf"}, **COVER)
    sabo = xcore_driver(SB_IP, SB_PORT, config=driver_config("sabo", ("inputs.gpio_", "inputs.cover")),
                        node={"namespace": "sabo"}, **SABO)
    return launch.LaunchDescription([
        yf_board, sabo_board,
        TimerAction(period=0.5, actions=[yf, sabo, launch_testing.actions.ReadyToTest()]),
    ])


class Probe(DriverProbe):
    emergency_reason = "named inputs test"

    def __init__(self):
        super().__init__("xcore_named_probe", log=YF[2])
        self.status = {}
        self.inputs = {}
        for ns in ("yf", "sabo"):
            self.node.create_subscription(HardwareStatus, f"/{ns}/hw/status",
                                          lambda m, ns=ns: self.status.__setitem__(ns, m), 10)
            self.node.create_subscription(HardwareInputs, f"/{ns}/hw/inputs",
                                          lambda m, ns=ns: self.inputs.__setitem__(ns, m), LATCHED)
        self.start()


class TestXcoreNamedInputs(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.probe = Probe()
        assert cls.probe.wait_for(lambda p: all(ns in p.status and p.status[ns].telemetry_ok
                                                for ns in ("yf", "sabo")), 20), "a driver never got ready"

    @classmethod
    def tearDownClass(cls):
        cls.probe.stop()
        rclpy.shutdown()
        shutil.rmtree(WORK, ignore_errors=True)

    def table(self, ns):
        return [(i.name, i.role, i.reason, i.assigned) for i in self.probe.inputs[ns].inputs]

    def press(self, ns, flags, flag, what):
        p = self.probe
        write_json(flags, {flag: 1})
        self.assertTrue(p.wait_for(lambda p: getattr(p.status[ns], what), 3), f"{ns} {flag}: no {what}")
        self.assertTrue(p.wait_for(lambda p: any(i.active for i in p.inputs[ns].inputs if i.role == what), 2),
                        self.table(ns))
        write_json(flags, {})
        self.assertTrue(p.wait_for(lambda p: not getattr(p.status[ns], what), 3), f"{ns} {flag}: {what} stays")

    def test_a_the_cover_after_the_gpio_lines(self):
        p = self.probe
        self.assertTrue(p.wait_for(lambda p: "yf" in p.inputs, 5), "no hw/inputs")
        lines = layers.parameters([xcore_config()], "xcore_driver")["inputs.gpio_lines"]
        self.assertEqual([name for name, *_ in self.table("yf")],
                         lines + ["yf_cover_ui:stop1", "yf_cover_ui:lift", "yf_cover_ui:button/2"])
        self.assertIn(("yf_cover_ui:stop1", "stop", "stop", True), self.table("yf"))
        self.assertEqual(read_json(YF[0]).get("skipped_input_drivers", []), [])

    def test_b_the_cover_stops_and_lifts(self):
        self.press("yf", YF[1], "yf_cover_ui_stop1", "stop")
        self.assertTrue(self.probe.status["yf"].emergency_reason & HardwareStatus.REASON_STOP,
                        self.probe.status["yf"].emergency_reason)
        self.press("yf", YF[1], "yf_cover_ui_lift", "lift")

    def test_c_a_button_has_no_role(self):
        p = self.probe
        write_json(YF[1], {"yf_cover_ui_button_2": 1})
        self.assertTrue(p.wait_for(lambda p: any(i.active for i in p.inputs["yf"].inputs
                                                 if i.name == "yf_cover_ui:button/2"), 2), self.table("yf"))
        time.sleep(0.3)
        s = p.status["yf"]
        self.assertFalse(s.stop or s.lift or s.bumper, s)
        write_json(YF[1], {})

    def test_d_sabo_without_gpio(self):
        p = self.probe
        self.assertTrue(p.wait_for(lambda p: "sabo" in p.inputs, 5), "no hw/inputs")
        self.assertEqual([name for name, *_ in self.table("sabo")],
                         ["sabo:sensor/stop_top", "sabo:sensor/lift_fl", "sabo:button/home"])
        self.press("sabo", SB[1], "sabo_sensor_stop_top", "stop")
        self.press("sabo", SB[1], "sabo_sensor_lift_fl", "lift")

    def test_e_a_driver_the_variant_lacks_is_refused(self):
        # The cover is no input driver of the Universal-7S: refused at the start, nothing reaches a board.
        params = {**xcore_battery(), **COVER, "robot_firmware": "Universal-7S", "interface": "lo", "bind_ip": YF_IP,
                  "announcement_port": YF_PORT + 1}
        args = [arg for name, value in params.items()
                for arg in ("-p", f"{name}:={json.dumps(value) if isinstance(value, list) else value}")]
        node = subprocess.run([package_program("xcore_driver", "xcore_driver_node"), "--ros-args", "-r",
                               "__ns:=/wrong", "--params-file", driver_config("wrong"), *args],
                              capture_output=True, text=True, timeout=30)
        self.assertNotEqual(node.returncode, 0, node.stderr)
        self.assertIn("the variant Universal-7S has no input driver yf_cover_ui", node.stderr)
