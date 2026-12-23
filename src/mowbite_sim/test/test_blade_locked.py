"""A Tron whose blade the setup has not released (allow_blade of tron_mcu false, so blade_allowed of hw/capabilities
false) with mow_with_blade, in the simulation: the whole stack of sim.launch.py on the station with a map and an RTK
position. mowing.start is refused with BLADE_NOT_RELEASED, by the action and by the command, the action is off, and
the mower stays on the contacts with charging on.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_blade_locked.py
"""
import json
import math
import os
import shutil
import sys
import tempfile
import time
import unittest

import rclpy
from mowbite_msgs.msg import ActionList, HardwareCapabilities, HardwareStatus, MapStatus, MqttPublish, RobotPose
from mowbite_msgs.msg import RobotState, RpcError, RpcRequest, RpcResponse
from mowbite_msgs.srv import ReplaceMap
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import HISTORY, LATCHED, SimProbe, sim_description, sim_files  # noqa: E402

WORK = tempfile.mkdtemp(prefix="mowbite_blade_locked_")
STATE, FLAGS, RX, DATA = sim_files(WORK)
CONFIG = os.path.join(WORK, "blade_locked.yaml")
START = "mowing.start"

# The yard and the station of test_dock.py.
YARD = [(-0.5, -2.0), (4.0, -2.0), (4.0, 2.0), (-0.5, 2.0)]
PATCH = [(0.8, -1.5), (3.6, -1.5), (3.6, 1.5), (0.8, 1.5)]
DOCKED = [-1.0, 0.0, 0.0]
GARDEN = {"frame": "utm", "areas": [{"id": "yard", "properties": {"type": "nav", "name": "Yard"},
                     "outline": [{"x": x, "y": y} for x, y in YARD]},
                    {"id": "patch", "properties": {"type": "mow", "name": "Patch", "outline_count": 1},
                     "outline": [{"x": x, "y": y} for x, y in PATCH]}],
          "docking_stations": [{"id": "dock", "position": {"x": -1.0, "y": 0.0}, "heading": math.pi}]}

with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n    allow_blade: false\n"
            # The antenna of fake_tron, as in sim.yaml, which this file replaces.
            "mowbite_logic:\n  ros__parameters:\n    mow_with_blade: true\n    dock_guide: none\n"
            "    geometry:\n      antenna_x: 0.098\n      antenna_y: 0.0\n"
            # The station of sim.yaml.
            "fake_tron:\n  ros__parameters:\n    dock: [-1.0, 0.0, 180.0]\n    dock_contact_x: -0.10\n")


def generate_test_description():
    return sim_description(WORK, 18872, extra_config=CONFIG)


class Probe(SimProbe):
    truth_tries = 5

    def __init__(self):
        super().__init__("blade_locked_probe", state=STATE, flags=FLAGS, log=RX)
        self.status = None
        self.pose = None
        self.robot = None
        self.capabilities = None
        self.node.create_subscription(MapStatus, "map/status", self._set("status"), LATCHED)
        self.node.create_subscription(String, "map/json", self._map, LATCHED)
        self.node.create_subscription(RobotPose, "localization/pose", self._set("pose"), 10)
        self.node.create_subscription(RobotState, "bridge/robot_state", self._set("robot"), 10)
        self.node.create_subscription(HardwareStatus, "hw/status", self._set("hw"), 10)
        self.node.create_subscription(HardwareCapabilities, "hw/capabilities", self._set("capabilities"), LATCHED)
        self.node.create_subscription(ActionList, "bridge/actions", self._actions, HISTORY)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.node.create_subscription(RpcResponse, "bridge/rpc/response", self._response, 10)
        self.node.create_subscription(RpcError, "bridge/rpc/error", self._error, 10)
        self.action_pub = self.node.create_publisher(String, "bridge/action", 10)
        self.rpc_pub = self.node.create_publisher(RpcRequest, "bridge/rpc/request", 10)
        self.replace_map = self.node.create_client(ReplaceMap, "map/replace")
        self.start()


class TestBladeLocked(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.probe = Probe()
        cls.probe.flags()

    @classmethod
    def tearDownClass(cls):
        cls.probe.stop()
        rclpy.shutdown()
        shutil.rmtree(WORK, ignore_errors=True)

    def assert_docked_and_still(self, since):
        p = self.probe
        before = p.truth()
        time.sleep(3.0)
        after = p.truth()
        self.assertLess(math.hypot(after["x"] - before["x"], after["y"] - before["y"]), 0.005, (before, after))
        self.assertTrue(p.hw.dock_contact, p.hw)
        self.assertEqual(p.robot.current_state, "IDLE")
        self.assertEqual([e["type"] for e in p.events[since:] if e["type"] in ("STATE", "UNDOCKED")], [])

    def test_01_on_the_station_with_the_blade_locked(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.status is not None and p.status.datum_state != MapStatus.DATUM_UNKNOWN, 30),
                        "the map never learnt the datum")
        request = ReplaceMap.Request()
        request.map = json.dumps(GARDEN)
        self.assertTrue(p.call(p.replace_map, request).success)
        self.assertTrue(p.wait(lambda: p.map and p.map["docking_stations"], 10), "the map did not come")
        time.sleep(0.5)
        self.assertTrue(p.wait(lambda: p.pose and p.pose.position_accuracy < 0.03, 40), "no RTK position")
        since = len(p.events)
        p.flags(place=DOCKED)
        self.assertTrue(p.wait(lambda: p.hw and p.hw.dock_contact, 10), "no contact on the station")
        self.assertTrue(p.wait(lambda: p.pose and p.pose.position_accuracy_at_heading <= 0.03
                               and abs(p.pose.x + 1.0) < 0.05, 30), "no RTK position there")
        p.flags()
        self.assertIsNotNone(p.event(since, "DOCKED", 30), p.events[since:])
        self.assertTrue(p.wait(lambda: p.capabilities is not None, 10), "no hw/capabilities")
        self.assertFalse(p.capabilities.blade_allowed)
        self.assertTrue(p.capabilities.safety_measurement_date)

    def test_02_the_action_is_off_and_refused(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.actions.get(START) is False, 10), p.actions)
        since = len(p.events)
        p.act(START)
        event = p.event(since, "MOWING_REFUSED", 10)
        self.assertIsNotNone(event, p.events[since:])
        self.assertEqual(event["reason"], "BLADE_NOT_RELEASED", event)
        self.assertEqual(event["resume"], "user", event)
        self.assert_docked_and_still(since)

    def test_03_the_command_is_refused(self):
        p = self.probe
        since = len(p.events)
        error = (p.rpc(START) or {}).get("error") or {}
        self.assertEqual(error.get("code"), -32600, error)
        self.assertEqual((error.get("data") or {}).get("reason"), "BLADE_NOT_RELEASED", error)
        self.assert_docked_and_still(since)
