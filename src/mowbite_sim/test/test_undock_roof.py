"""Leaving a station under a roof in the simulation: RTK float at the station of fake_tron, so the reference check there
fails, and undock_wheel_noise lets the mower out by the wheels and the gyro in the station frame. Outside RTK fixed
decides: it agrees with the station and the mower mows; it does not, or it does not come within 120 s, and the mower
drives the same way back onto the contacts and charges again.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_undock_roof.py
"""
import functools
import json
import math
import os
import shutil
import sys
import tempfile
import time
import unittest

import rclpy
from mowbite_msgs.msg import DriveCommand, HardwareStatus, MapStatus, MqttPublish, RobotPose, RobotState
from mowbite_msgs.srv import ReplaceMap
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import LATCHED, SimProbe, host_packets, last_time, moving, sim_description, sim_files  # noqa: E402

WORK = tempfile.mkdtemp(prefix="mowbite_undock_roof_")
STATE, FLAGS, RX, DATA = sim_files(WORK)
CONFIG = os.path.join(WORK, "roof.yaml")
START = "mowing.start"
RTK_FIXED, RTK_FLOAT = 4, 5
LAWN = [(-0.5, -2.0), (4.0, -2.0), (4.0, 2.0), (-0.5, 2.0)]
DOCKED = [-1.0, 0.0, 0.0]
GARDEN = {"frame": "utm", "areas": [{"id": "lawn", "properties": {"type": "mow", "name": "Lawn"},
                                     "outline": [{"x": x, "y": y} for x, y in LAWN]}],
          "docking_stations": [{"id": "dock", "position": {"x": -1.0, "y": 0.0}, "heading": math.pi}]}

with open(CONFIG, "w") as f:
    f.write("/**:\n  ros__parameters:\n    undock_wheel_noise: 0.0125\n"
            "tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n    allow_blade: true\n"
            "mowbite_logic:\n  ros__parameters:\n    dock_guide: none\n"
            "    geometry:\n      antenna_x: 0.098\n      antenna_y: 0.0\n"
            "fake_tron:\n  ros__parameters:\n    dock: [-1.0, 0.0, 180.0]\n    dock_contact_x: -0.10\n")
# The last docking at this station worked.
os.makedirs(DATA, exist_ok=True)
with open(os.path.join(DATA, "docking_learned.json"), "w") as f:
    json.dump({"for": [-1.0, 0.0, math.pi], "docked_last": True}, f)


def generate_test_description():
    return sim_description(WORK, 18800, extra_config=CONFIG)


received = functools.partial(host_packets, RX)


class Probe(SimProbe):
    truth_tries = 5

    def __init__(self):
        super().__init__("undock_roof_probe", state=STATE, flags=FLAGS, log=RX)
        self.status = None
        self.pose = None
        self.robot = None
        self.sources = []
        self.node.create_subscription(MapStatus, "map/status", self._set("status"), LATCHED)
        self.node.create_subscription(RobotPose, "localization/pose", self._set("pose"), 10)
        self.node.create_subscription(RobotState, "bridge/robot_state", self._set("robot"), 10)
        self.node.create_subscription(HardwareStatus, "hw/status", self._set("hw"), 10)
        self.node.create_subscription(DriveCommand, "safety/drive", self._drive, 100)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.action_pub = self.node.create_publisher(String, "bridge/action", 10)
        self.replace_map = self.node.create_client(ReplaceMap, "map/replace")
        self.start()

    def _drive(self, msg):
        with self.lock:
            if msg.twist.linear.x or msg.twist.angular.z:
                self.sources.append((msg.source, msg.twist.linear.x, msg.twist.angular.z))

    def under_the_roof(self, **flags):
        """Carried onto the contacts with RTK float there; waits until the position is no longer good."""
        self.flags()
        time.sleep(0.3)
        self.flags(place=DOCKED, gnss_quality=RTK_FLOAT, **flags)
        assert self.wait(lambda: self.hw and self.hw.dock_contact, 10), "no contact on the station"
        assert self.wait(lambda: self.robot and self.robot.current_state == "IDLE" and self.robot.is_charging, 10), \
            "the logic does not see the contact"
        assert self.wait(lambda: self.pose and self.pose.position_accuracy_at_heading > 0.03, 30), \
            "still a good position"
        self.flags(gnss_quality=RTK_FLOAT, **flags)

    def out(self):
        """The mower starts by the wheels: (index of its events, the time of the simulation before, where it stands at
        the end of the way out)."""
        sim_since = last_time(RX)
        since, _ = self.started(lambda: self.act(START))
        assert self.event(since, "UNDOCKED", 40) is not None, self.events[since:]
        # Read again after a second: the state file is up to 0.2 s old.
        standing, states = self.standing()
        assert standing, states
        return since, sim_since, states[-1]


class TestUndockRoof(unittest.TestCase):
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

    def assert_back(self, since, reason, sim_since):
        p = self.probe
        refused = p.event(since, "MOWING_REFUSED", 60)
        self.assertIsNotNone(refused, p.events[since:])
        self.assertEqual(refused["reason"], reason, refused)
        self.assertTrue(p.wait(lambda: p.robot.current_state == "IDLE" and p.robot.is_charging, 10))
        truth = p.truth()
        self.assertTrue(truth["dock_ok"], truth)
        self.assertLess(math.hypot(truth["x"] + 1.0, truth["y"]), 0.04, truth)
        self.assertFalse([e for e in p.events[since:] if e["type"] in ("UNDOCKING_FAILED", "EMERGENCY")],
                         p.events[since:])
        # The way back is slow, and the driver charges again afterwards.
        back = [e["speed"][0] for e in received(sim_since) if e.get("speed") and e["speed"][0] < 0]
        self.assertTrue(back)
        self.assertGreaterEqual(min(back), -0.1 - 1e-3, back)
        self.assertTrue(p.wait(lambda: [e.get("charge") for e in received(sim_since) if "charge" in e][-1:] == [1], 5))

    def test_01_ready(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.status is not None and p.status.datum_state != MapStatus.DATUM_UNKNOWN, 30),
                        "the map never learnt the datum")
        request = ReplaceMap.Request()
        request.map = json.dumps(GARDEN)
        answer = p.call(p.replace_map, request)
        self.assertTrue(answer.success, answer.message)
        self.assertTrue(p.wait(lambda: p.status.mowing_allowed, 10), "the map does not fit the datum")
        self.assertTrue(p.wait(lambda: p.pose and p.pose.position_accuracy < 0.03, 40), "no RTK position")

    def test_02_out_by_the_wheels_and_mowing_with_rtk_fixed(self):
        p = self.probe
        p.under_the_roof(odom_scale=1.02)
        since, sim_since, truth = p.out()
        # 1 m by the wheels, straight.
        self.assertGreater(truth["x"], -0.12, truth)
        self.assertLess(truth["x"], 0.05, truth)
        self.assertLess(abs(truth["y"]), 0.02, truth)
        with p.lock:
            sources = list(p.sources)
        self.assertEqual({s for s, _, _ in sources}, {DriveCommand.SOURCE_DOCK}, sources[:5])
        self.assertLessEqual(max(abs(v) for _, v, _ in sources), 0.15 + 1e-3)
        # Without RTK fixed it stands there, the blade off.
        time.sleep(4.0)
        self.assertEqual(p.robot.current_state, "UNDOCKING")
        standing = p.truth()
        self.assertLess(math.hypot(standing["x"] - truth["x"], standing["y"] - truth["y"]), 0.01)
        self.assertFalse([e for e in received(sim_since) if e.get("cutter")], "the blade ran before the check")
        p.flags(gnss_quality=RTK_FIXED)
        self.assertIsNotNone(p.event(since, "STATE", 30, state="MOWING"), p.events[since:])
        after = p.events[since:]
        self.assertFalse([e for e in after if e["type"] in ("MOWING_REFUSED", "UNDOCKING_FAILED")], after)
        since = len(p.events)
        p.act("mowing.abort")
        # Back by RTK fixed: only after a docking that worked it leaves by the wheels again.
        self.assertIsNotNone(p.event(since, "STATE", 10, state="DOCKING"), p.events[since:])
        self.assertIsNotNone(p.event(since, "DOCKED", 120), p.events[since:])

    def test_03_a_position_that_does_not_agree_leads_back(self):
        p = self.probe
        # The ground turns the mower on the way out: it ends about 3 cm beside the line and 3 degrees askew.
        p.under_the_roof(yaw_drift=0.06)
        since, sim_since, truth = p.out()
        self.assertGreater(abs(truth["y"]), 0.02, truth)
        p.flags(gnss_quality=RTK_FIXED, gnss_offset=[0.0, 0.5])
        self.assert_back(since, "REFERENCE_MISMATCH", sim_since)

    def test_04_without_rtk_fixed_outside_it_goes_back(self):
        p = self.probe
        # Wheels and gyro as they err on a mower.
        p.under_the_roof(odom_scale=0.98, yaw_drift=0.02)
        since, sim_since, _ = p.out()
        left = time.time()
        self.assertTrue(p.wait(lambda: p.hw.dock_contact, 160), p.events[since:])
        self.assertGreater(time.time() - left, 115)
        self.assert_back(since, "POSITION_ACCURACY", sim_since)
        self.assertFalse([e for e in received(sim_since) if moving(e) and e.get("cutter")])
