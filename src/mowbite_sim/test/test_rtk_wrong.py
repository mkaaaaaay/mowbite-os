"""RTK fixed that is wrong while the mower mows: the whole stack of sim.launch.py with the blade allowed, as in
test_stuck.py, on a lawn with lanes of 6 m. A solution fixed wrong (gnss_offset) puts the position in doubt with its
second fix: wheels and blade stop, and mowing goes on by itself once RTK agrees again. A receiver that hangs, or nearly
(gnss_share), looks like wheels that slip: after 1 m of that the mower tries to get free, then waits for the user.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_rtk_wrong.py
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
from mowbite_msgs.msg import MapStatus, MqttPublish, RobotPose, RobotState
from mowbite_msgs.srv import ReplaceMap, SetPose
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import LATCHED, SimProbe, sim_description, sim_files  # noqa: E402

WORK = tempfile.mkdtemp(prefix="mowbite_rtk_wrong_")
STATE, FLAGS, RX, _ = sim_files(WORK)
CONFIG = os.path.join(WORK, "rtk_wrong.yaml")

LEFT, RIGHT = -0.41, 7.59
LAWN = [(LEFT, -0.11), (RIGHT, -0.11), (RIGHT, 1.49), (LEFT, 1.49)]
GARDEN = {
    "areas": [{"id": "lawn", "properties": {"type": "mow", "name": "Lawn", "outline_count": 1},
               "outline": [{"x": x, "y": y} for x, y in LAWN]}],
    "docking_stations": [],
}

with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n    allow_blade: true\n"
            "mowbite_logic:\n  ros__parameters:\n    mow_with_blade: true\n    gps_wait_time: 2.0\n"
            # The antenna of fake_tron, as in sim.yaml, which this file replaces.
            "    geometry:\n      antenna_x: 0.098\n      antenna_y: 0.0\n")


def generate_test_description():
    return sim_description(WORK, 18902, extra_config=CONFIG)


class Probe(SimProbe):
    def __init__(self):
        super().__init__("rtk_wrong_probe", state=STATE, flags=FLAGS, log=RX)
        self.status = None
        self.pose = None
        self.robot = None
        self.node.create_subscription(MapStatus, "map/status", self._set("status"), LATCHED)
        self.node.create_subscription(RobotPose, "localization/pose", self._set("pose"), 10)
        self.node.create_subscription(RobotState, "bridge/robot_state", self._set("robot"), 10)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.action_pub = self.node.create_publisher(String, "bridge/action", 10)
        self.replace_map = self.node.create_client(ReplaceMap, "map/replace")
        self.set_pose = self.node.create_client(SetPose, "localization/set_pose")
        self.start()
        self.spawn(self._record)


def distance(a, b):
    return math.hypot(b["x"] - a["x"], b["y"] - a["y"])


class TestRtkWrong(unittest.TestCase):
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

    def on_a_lane(self):
        """Where the mower mows along a lane at speed, with at least 3 m of it left."""
        def lane():
            t = self.probe.truth()
            if not t or t["cutter"] == 0 or t["linear"] < 0.2 or abs(math.sin(t["yaw"])) > 0.05:
                return None
            left = RIGHT - t["x"] if math.cos(t["yaw"]) > 0 else t["x"] - LEFT
            return t if left > 3.0 else None
        at = self.probe.wait(lane, 120)
        self.assertIsNotNone(at, self.probe.truth())
        return at

    def test_01_lawn_and_an_aligned_heading(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.status is not None and p.status.datum_state != MapStatus.DATUM_UNKNOWN, 30),
                        "the map never learnt the datum")
        request = ReplaceMap.Request()
        request.map = json.dumps(GARDEN)
        answer = p.call(p.replace_map, request)
        self.assertTrue(answer.success, answer.message)
        self.assertTrue(p.wait(lambda: p.status.mowing_allowed, 10), "the map does not fit the datum")
        request = SetPose.Request()
        request.pose.orientation.w = 1.0
        p.call(p.set_pose, request)
        self.assertTrue(p.wait(lambda: p.pose is not None and p.pose.heading_valid
                               and p.pose.position_accuracy < 0.1, 30), "no good pose with a heading")

    def test_02_mowing_with_the_blade(self):
        p = self.probe
        since, _ = p.started(lambda: p.act("mowing.start"))
        self.assertIsNotNone(p.event(since, "STATE", 10, state="MOWING"), [e["type"] for e in p.events[since:]])
        self.assertIsNotNone(p.event(since, "BLADES", 90, enabled=True), "the blade never ran")

    def test_03_wrong_for_a_second_it_stands_and_goes_on_by_itself(self):
        p = self.probe
        for offset in ([0.3, 0.4], [-0.9, 1.2]):
            at = self.on_a_lane()
            since = len(p.events)
            p.flags(gnss_offset=offset)
            began = time.monotonic()
            paused = p.event(since, "STATE", 3, state="PAUSED")
            self.assertIsNotNone(paused, [e["type"] for e in p.events[since:]])
            self.assertEqual((paused["reason"], paused["resume"]), ("POSITION_ACCURACY", "auto"), paused)
            self.assertIsNotNone(p.event(since, "BLADES", 3, enabled=False), "the blade kept running")
            time.sleep(max(0.0, 1.5 - (time.monotonic() - began)))
            p.flags()
            still, poses = p.standing()
            self.assertTrue(still, poses)
            self.assertLess(distance(at, p.truth()), 0.7, (at, p.truth()))
            self.assertIsNotNone(p.event(since, "BLADES", 30, enabled=True), [e["type"] for e in p.events[since:]])
            # On along the same lane, not beside it.
            self.assertTrue(p.wait(lambda: distance(at, p.truth()) > 1.2, 30), (at, p.truth()))
            self.assertLess(abs(p.truth()["y"] - at["y"]), 0.08, (at, p.truth()))

    def test_04_a_position_that_hangs_ends_as_slipping_wheels(self):
        p = self.probe
        # The share of the way the position makes; from a quarter on backing out counts as done (kSlipLoss).
        for share in (0.0, 0.2):
            at = self.on_a_lane()
            since = len(p.events)
            p.flags(gnss_share=share)
            wrong = [0.0]

            def paused():
                wrong.append(math.hypot(p.pose.x - p.truth()["x"], p.pose.y - p.truth()["y"]))
                return next((e for e in p.events[since:] if e["type"] == "STATE" and e["state"] == "PAUSED"), None)
            end = p.wait(paused, 120)
            self.assertIsNotNone(end, [e["type"] for e in p.events[since:]])
            self.assertEqual((end["reason"], end["resume"]), ("WHEELS_SLIPPING", "user"), end)
            still, poses = p.standing()
            self.assertTrue(still, poses)
            print(f"position with {share:.1f} of the way: at most {max(wrong):.2f} m wrong, from {at}", flush=True)
            self.assertGreater(max(wrong), 0.8)
            self.assertLess(max(wrong), 1.5, end)
            # Put back to where it believes to be, the receiver right again, and told to go on, it mows.
            p.flags(place=[p.pose.x, p.pose.y, math.degrees(p.pose.heading)])
            self.assertTrue(p.wait(lambda: math.hypot(p.pose.x - p.truth()["x"], p.pose.y - p.truth()["y"]) < 0.1
                                   and p.pose.position_accuracy < 0.1, 20), (p.pose, p.truth()))
            since = len(p.events)
            p.act("mowing.continue")
            self.assertIsNotNone(p.event(since, "STATE", 10, state="MOWING"), [e["type"] for e in p.events[since:]])
            self.assertIsNotNone(p.event(since, "BLADES", 60, enabled=True), [e["type"] for e in p.events[since:]])
