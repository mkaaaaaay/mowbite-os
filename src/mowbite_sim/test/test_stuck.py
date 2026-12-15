"""A mow path that gets stuck: the whole stack of sim.launch.py with the blade allowed, as in test_follower_stall.py.
fake_tron lets the base lose its motion on the ground (drive_slip) while the wheels turn and report it. Forwards
stuck, the follower ends the path with WHEELS_SLIPPING, the logic backs out 0.3 m straight with the blade on and goes
on along the path, twice at one place, then it pauses. Free again, mowing goes on; stuck both ways, backing out does
not move the mower and mowing pauses at once.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_stuck.py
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

WORK = tempfile.mkdtemp(prefix="mowbite_stuck_")
STATE, FLAGS, RX, _ = sim_files(WORK)
CONFIG = os.path.join(WORK, "stuck.yaml")

# The lawn of test_mowing.py, one loop around it.
LAWN = [(-0.41, -0.11), (2.59, -0.11), (2.59, 1.49), (-0.41, 1.49)]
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
    return sim_description(WORK, 18834, extra_config=CONFIG)


class Probe(SimProbe):
    def __init__(self):
        super().__init__("stuck_probe", state=STATE, flags=FLAGS, log=RX)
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


def along(a, b):
    """m b lies ahead of a along the heading of a (negative: behind it)."""
    return (b["x"] - a["x"]) * math.cos(a["yaw"]) + (b["y"] - a["y"]) * math.sin(a["yaw"])


class TestStuck(unittest.TestCase):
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

    def backs_out(self, at):
        """The true pose moves backwards from at by about the 0.3 m of backing out, the blade off on the way."""
        p = self.probe
        self.assertTrue(p.wait(lambda: along(at, p.truth()) < -0.05, 15), (at, p.truth()))
        frames = p.cutter_frames()
        self.assertTrue(frames and frames[-1]["cutter"] == 0, "the blade was on backing out")
        self.assertTrue(p.wait(lambda: along(at, p.truth()) < -0.2, 15), (at, p.truth()))
        self.assertGreater(along(at, p.truth()), -0.40, p.truth())
        self.assertTrue(all(f["cutter"] == 0 for f in p.cutter_frames()[len(frames):]), "the blade ran backing out")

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
        time.sleep(2.0)

    def test_03_stuck_forwards_backs_out_twice_then_pauses(self):
        p = self.probe
        since = len(p.events)
        p.flags(drive_slip=[1.0, 0.0])
        for attempt in (1, 2):
            stuck = p.event(since, "STUCK", 25, **{"try": attempt})
            self.assertIsNotNone(stuck, [e["type"] for e in p.events[since:]])
            self.assertEqual((stuck["reason"], stuck["tries"], stuck["severity"]), ("WHEELS_SLIPPING", 2, "info"))
            self.backs_out(p.truth())
        paused = p.event(since, "STATE", 30, state="PAUSED")
        self.assertIsNotNone(paused, [e["type"] for e in p.events[since:]])
        self.assertEqual((paused["reason"], paused["backed_out"], paused["resume"]), ("WHEELS_SLIPPING", 2, "user"),
                         paused)
        self.assertIsNotNone(p.event(since, "BLADES", 5, enabled=False), "the blade kept running")
        still, poses = p.standing()
        self.assertTrue(still, poses)
        self.assertEqual(len([e for e in p.events[since:] if e["type"] == "STUCK"]), 2)

    def test_04_free_again_mowing_goes_on(self):
        p = self.probe
        p.flags()
        paused_at = p.truth()
        since = len(p.events)
        p.act("mowing.continue")
        self.assertIsNotNone(p.event(since, "STATE", 10, state="MOWING"), [e["type"] for e in p.events[since:]])
        self.assertTrue(p.wait(lambda: math.hypot(p.truth()["x"] - paused_at["x"],
                                                  p.truth()["y"] - paused_at["y"]) > 1.3, 60),
                        "mowing did not go on")
        self.assertIsNone(p.event(since, "STUCK", 0.1))

    def test_05_stuck_both_ways_pauses_after_one_try(self):
        p = self.probe
        since = len(p.events)
        p.flags(drive_slip=[1.0, 1.0])
        stuck = p.event(since, "STUCK", 25, **{"try": 1})
        self.assertIsNotNone(stuck, [e["type"] for e in p.events[since:]])
        paused = p.event(since, "STATE", 15, state="PAUSED")
        self.assertIsNotNone(paused, [e["type"] for e in p.events[since:]])
        self.assertEqual(paused["reason"], "WHEELS_SLIPPING", paused)
        self.assertIn(paused["back"], ("WHEELS_SLIPPING", "TIMEOUT"), paused)
        self.assertIn("backing out did not free it", paused["message"])
        self.assertEqual(len([e for e in p.events[since:] if e["type"] == "STUCK"]), 1)
        p.flags()


if __name__ == "__main__":
    unittest.main()
