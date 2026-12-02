"""Mowing a lawn with a bed in its middle in the simulation, the bed without recorded_body: its outline is the line
of base_link as the outline of the lawn is, so the body reaches into it going round. The loops round the bed follow
that line, base_link stays out of the bed, the follower refuses no turn on the spot because of the body in it, and the
job completes.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_mowing_obstacle.py
"""
import json
import math
import os
import shutil
import sys
import tempfile
import unittest

import rclpy
from mowbite_msgs.msg import MapStatus, MqttPublish, RobotPose, SpotTurn
from mowbite_msgs.srv import ReplaceMap, SetPose
from rcl_interfaces.msg import Log
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import (LATCHED, ROSOUT, SimProbe, distance_to, inside, sim_description, sim_files,  # noqa: E402
                        tron_outline)

WORK = tempfile.mkdtemp(prefix="mowbite_mowing_obstacle_")
STATE, FLAGS, RX, DATA = sim_files(WORK)
CONFIG = os.path.join(WORK, "mowing_obstacle.yaml")

# The mower starts at (0, 0) on the lawn, the bed lies 2 m ahead of it.
LAWN = [(-0.8, -1.2), (5.8, -1.2), (5.8, 3.4), (-0.8, 3.4)]
BED = [(2.0, 0.2), (4.0, 0.2), (4.0, 2.2), (2.0, 2.2)]
# m the corners of the body may reach into the bed: the planner lays the loop so that they get about 0.15 m in at a
# corner, the follower strays some cm.
BODY_IN = 0.22
GARDEN = {
    "areas": [{"id": "lawn", "properties": {"type": "mow", "name": "Lawn", "outline_count": 1},
               "outline": [{"x": x, "y": y} for x, y in LAWN]},
              {"id": "bed", "properties": {"type": "obstacle", "name": "Bed"},
               "outline": [{"x": x, "y": y} for x, y in BED]}],
    "docking_stations": [],
}

with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n    allow_blade: true\n"
            "mowbite_logic:\n  ros__parameters:\n    mow_with_blade: true\n    gps_wait_time: 2.0\n"
            # The antenna of fake_tron, as in sim.yaml, which this file replaces.
            "    geometry:\n      antenna_x: 0.098\n      antenna_y: 0.0\n")


def generate_test_description():
    return sim_description(WORK, 18833, extra_config=CONFIG)


class Probe(SimProbe):
    def __init__(self):
        super().__init__("mowing_obstacle_probe", state=STATE, flags=FLAGS, log=RX)
        self.status = None
        self.pose = None
        self.turns = []
        self.node.create_subscription(MapStatus, "map/status", self._set("status"), LATCHED)
        self.node.create_subscription(RobotPose, "localization/pose", self._set("pose"), 10)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.node.create_subscription(SpotTurn, "follower/spot_turn", self._turn, 50)
        self.node.create_subscription(Log, "/rosout", self._log, ROSOUT)
        self.action_pub = self.node.create_publisher(String, "bridge/action", 10)
        self.replace_map = self.node.create_client(ReplaceMap, "map/replace")
        self.set_pose = self.node.create_client(SetPose, "localization/set_pose")
        self.start()
        self.spawn(self._record)

    def _turn(self, msg):
        with self.lock:
            self.turns.append(msg)


class TestMowingObstacle(unittest.TestCase):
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

    def test_02_the_job_completes_round_the_bed(self):
        p = self.probe
        since, _ = p.started(lambda: p.act("mowing.start"))
        self.assertIsNotNone(p.event(since, "STATE", 10, state="MOWING"), [e["type"] for e in p.events[since:]])
        done = p.event(since, "JOB_COMPLETE", 1500)
        with p.lock:
            events = list(p.events[since:])
            track = list(p.track)
            refused = [line for line in p.logs if "turning on the spot by" in line]
        self.assertEqual(refused, [], "the follower refused turns on the spot")
        self.assertIsNotNone(done, [e["type"] for e in events])
        self.assertEqual([e for e in events if e["type"] == "AREA_SKIPPED"], [])
        # base_link never in the bed, and round it close enough to mow along its line.
        centre = [distance_to(BED, t["x"], t["y"]) for t in track]
        self.assertFalse([t for t in track if inside(BED, t["x"], t["y"])])
        self.assertLess(min(centre), 0.3, "no loop round the bed")
        # The body reaches into the bed as far as the planner lays the loop, not further.
        deepest = 0.0
        for t in track:
            c, s = math.cos(t["yaw"]), math.sin(t["yaw"])
            for px, py in tron_outline():
                x, y = t["x"] + px * c - py * s, t["y"] + px * s + py * c
                if inside(BED, x, y):
                    deepest = max(deepest, distance_to(BED, x, y))
        print(f"round the bed: base_link at least {min(centre):.3f} m off its line, the body {deepest:.3f} m in")
        self.assertGreater(deepest, 0.0, "the body never reached over the line of the bed")
        self.assertLess(deepest, BODY_IN)
