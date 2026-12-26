"""A start without a known heading in the simulation: the mower drives straight ahead until it knows it, then the job
begins by itself. Nothing sets the heading beforehand.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_align.py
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
from mowbite_msgs.msg import DriveCommand, MapStatus, MqttPublish, RobotPose, SafetyStatus
from mowbite_msgs.srv import ReplaceMap
from rcl_interfaces.msg import Log
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import LATCHED, ROSOUT, SimProbe, sim_description, sim_files  # noqa: E402

WORK = tempfile.mkdtemp(prefix="mowbite_align_")
STATE, FLAGS, RX, DATA = sim_files(WORK)
CONFIG = os.path.join(WORK, "align.yaml")

# The mower starts at (0, 0): the circle of its body, the drive of 1 m and the margin fit around it.
LAWN = [(-3.0, -3.0), (3.0, -3.0), (3.0, 3.0), (-3.0, 3.0)]
GARDEN = {
    "frame": "utm",
    "areas": [{"id": "lawn", "properties": {"type": "mow", "name": "Lawn", "outline_count": 1},
               "outline": [{"x": x, "y": y} for x, y in LAWN]}],
    "docking_stations": [],
}

with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n    allow_blade: true\n"
            "mowbite_logic:\n  ros__parameters:\n    mow_with_blade: true\n    gps_wait_time: 2.0\n"
            # The antenna of fake_tron, as in sim.yaml, which this file replaces.
            "    geometry:\n      antenna_x: 0.098\n      antenna_y: 0.0\n"
            # RTK float good enough to count, so that the pose tells of it.
            "mowbite_localization:\n  ros__parameters:\n    rtk_float_counts: true\n"
            "tron_gnss:\n  ros__parameters:\n    accuracy_rtk_float: 0.06\n")


def generate_test_description():
    return sim_description(WORK, 18867, extra_config=CONFIG)


class Probe(SimProbe):
    def __init__(self):
        super().__init__("align_probe", state=STATE, flags=FLAGS, log=RX)
        self.status = None
        self.pose = None
        self.safety = None
        self.accuracies = []
        self.node.create_subscription(MapStatus, "map/status", self._set("status"), LATCHED)
        self.node.create_subscription(RobotPose, "localization/pose", self._pose, 10)
        self.node.create_subscription(SafetyStatus, "safety/status", self._set("safety"), 10)
        self.node.create_subscription(Log, "/rosout", self._log, ROSOUT)
        self.drive_pub = self.node.create_publisher(DriveCommand, "safety/drive", 10)
        self.action_pub = self.node.create_publisher(String, "bridge/action", 10)
        self.events_sub = self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.replace_map = self.node.create_client(ReplaceMap, "map/replace")
        self.start()
        self.spawn(self._record)

    def _pose(self, msg):
        with self.lock:
            self.pose = msg
            self.accuracies.append((msg.heading_valid, msg.position_accuracy))


class TestAlign(unittest.TestCase):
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

    def aligns(self):
        """mowing.start until the mower drives for its heading (the planner may not answer yet); the index of the
        events since."""
        p = self.probe
        for _ in range(30):
            logs, since = len(p.logs), len(p.events)
            p.act("mowing.start")
            if p.logged("Aligning for mowing.start", 2, logs):
                return since
        self.fail(p.events)

    def put_map(self, *stations):
        request = ReplaceMap.Request()
        request.map = json.dumps(dict(GARDEN, docking_stations=list(stations)))
        answer = self.probe.call(self.probe.replace_map, request)
        self.assertTrue(answer.success, answer.message)

    def test_01_a_lawn_and_no_heading(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.status is not None and p.status.datum_state != MapStatus.DATUM_UNKNOWN, 30),
                        "the map never learnt the datum")
        self.put_map()
        self.assertTrue(p.wait(lambda: p.status.mowing_allowed, 10), "the map does not fit the datum")
        self.assertTrue(p.wait(lambda: p.pose is not None and p.pose.position_accuracy <= 0.03, 60), p.pose)
        self.assertFalse(p.pose.heading_valid)

    def test_02_with_the_station_beside_it_no_alignment(self):
        """The edge of the lawn leaves room all around, the station 1.5 m to the side does not."""
        p = self.probe
        self.put_map({"id": "dock", "heading": 0.0, "position": {"x": p.pose.x, "y": p.pose.y + 1.5}})
        logs, refused = len(p.logs), None
        # The planner may not answer yet.
        for _ in range(30):
            since = len(p.events)
            p.act("mowing.start")
            refused = p.event(since, "MOWING_REFUSED", 2)
            if refused is not None and refused.get("align") is not None:
                break
        self.assertIsNotNone(refused, p.events)
        self.assertEqual((refused["reason"], refused.get("align")), ("NO_HEADING", "ROOM"), refused)
        self.assertIn("an obstacle is nearer", refused["message"])
        self.assertFalse(p.logged("Aligning for mowing.start", 1, logs))
        self.put_map()
        time.sleep(2.0)

    def test_03_rtk_float_ends_the_alignment(self):
        p = self.probe
        self.assertTrue(p.logged("The alignment keeps 0.623 m", 1, 0), "no body for the safety filter")
        since = self.aligns()
        self.addCleanup(p.flags)
        p.flags(gnss_quality=5)
        refused = p.event(since, "MOWING_REFUSED", 8)
        self.assertIsNotNone(refused, p.events[since:])
        self.assertEqual((refused["reason"], refused["align"]), ("NO_HEADING", "ACCURACY"), refused)
        self.assertIn("RTK float", refused["message"])
        self.assertFalse(p.pose.heading_valid)
        # The safety filter refuses it by itself too.
        for _ in range(10):
            command = DriveCommand(source=DriveCommand.SOURCE_ALIGN)
            command.twist.linear.x = 0.1
            p.drive_pub.publish(command)
            time.sleep(0.05)
        self.assertTrue(p.wait(lambda: p.safety.last_refusal == "alignment: the position is RTK float, RTK fixed "
                                       "needed for the alignment", 3), p.safety.last_refusal)
        p.flags()
        self.assertTrue(p.wait(lambda: p.pose.position_accuracy <= 0.03, 30), p.pose)

    def test_04_with_fixes_missing_the_start_aligns_the_mower_and_the_job_begins(self):
        p = self.probe
        logs, poses = len(p.logs), len(p.accuracies)
        x, y = p.pose.x, p.pose.y
        since = self.aligns()
        time.sleep(0.5)
        p.flags(gnss_quality=0)
        # The gap ends once it shows (worse than between two fixes): on a slow computer a fixed time gets too long.
        gap = p.wait(lambda: any(a > 0.2 for valid, a in p.accuracies[poses:] if not valid), 5)
        p.flags()
        begun = p.event(since, "STATE", 30, state="MOWING")
        with p.lock:
            worst = max((a for valid, a in p.accuracies[poses:] if not valid), default=0.0)
            driven = math.dist((x, y), (p.pose.x, p.pose.y))
            said = [line for line in p.logs[logs:] if "lign" in line]
        self.assertIsNotNone(begun, f"{said}, accuracy without a heading up to {worst:.3f} m, {driven:.2f} m driven")
        self.assertTrue(p.pose.heading_valid)
        self.assertTrue(gap, f"no gap between the fixes, accuracy without a heading up to {worst:.3f} m")
        p.act("mowing.abort")
