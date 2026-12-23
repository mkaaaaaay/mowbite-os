"""Mowing a lawn drawn by hand with two beds in the simulation, one bed without recorded_body and one drawn: every
line is the line of base_link, so the body reaches over the edge of the lawn and into the beds going round. The loops
follow the lines, base_link stays on the lawn and out of the beds, the follower refuses no turn on the spot because of
the body, and the job completes.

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
from mowbite_msgs.msg import MapStatus, MqttPublish, RobotPose
from mowbite_msgs.srv import ReplaceMap, SetPose
from rcl_interfaces.msg import Log
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import (LATCHED, ROSOUT, SimProbe, distance_to, inside, reach, sim_description,  # noqa: E402
                        sim_files, tron_outline)

WORK = tempfile.mkdtemp(prefix="mowbite_mowing_obstacle_")
STATE, FLAGS, RX, DATA = sim_files(WORK)
CONFIG = os.path.join(WORK, "mowing_obstacle.yaml")

# The mower starts at (0, 0) on the lawn, the beds lie ahead of it.
LAWN = [(-0.8, -1.2), (7.6, -1.2), (7.6, 3.4), (-0.8, 3.4)]
BEDS = {"recorded": [(2.0, 0.4), (3.4, 0.4), (3.4, 1.8), (2.0, 1.8)],
        "drawn": [(4.8, 0.4), (6.2, 0.4), (6.2, 1.8), (4.8, 1.8)]}
# m the corners of the body may reach into a bed and over the edge of the lawn: the planner lays the loops so that
# they get about 0.15 m into a bed at a corner and 0.33 m over a corner of the lawn, the follower strays some cm.
BODY_IN = 0.22
BODY_OUT = 0.40
GARDEN = {
    "frame": "utm",
    "areas": [{"id": "lawn", "properties": {"type": "mow", "name": "Lawn", "outline_count": 1, "drawn": True},
               "outline": [{"x": x, "y": y} for x, y in LAWN]}] +
             [{"id": name, "properties": {"type": "obstacle", "name": name, "drawn": name == "drawn"},
               "outline": [{"x": x, "y": y} for x, y in bed]} for name, bed in BEDS.items()],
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
        self.node.create_subscription(MapStatus, "map/status", self._set("status"), LATCHED)
        self.node.create_subscription(RobotPose, "localization/pose", self._set("pose"), 10)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.node.create_subscription(Log, "/rosout", self._log, ROSOUT)
        self.action_pub = self.node.create_publisher(String, "bridge/action", 10)
        self.replace_map = self.node.create_client(ReplaceMap, "map/replace")
        self.set_pose = self.node.create_client(SetPose, "localization/set_pose")
        self.start()
        self.spawn(self._record)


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

    def test_02_the_job_completes_round_the_beds(self):
        p = self.probe
        since, _ = p.started(lambda: p.act("mowing.start"))
        self.assertIsNotNone(p.event(since, "STATE", 10, state="MOWING"), [e["type"] for e in p.events[since:]])
        done = p.event(since, "JOB_COMPLETE", 2100)
        with p.lock:
            events = list(p.events[since:])
            track = list(p.track)
            refused = [line for line in p.logs if "turning on the spot by" in line]
        self.assertEqual(refused, [], "the follower refused turns on the spot")
        self.assertIsNotNone(done, [e["type"] for e in events])
        self.assertEqual([e for e in events if e["type"] == "AREA_SKIPPED"], [])
        outline = tron_outline()

        def corners(t):
            c, s = math.cos(t["yaw"]), math.sin(t["yaw"])
            return [(t["x"] + px * c - py * s, t["y"] + px * s + py * c) for px, py in outline]

        # base_link never in a bed, and round each close enough to mow along its line; the body reaches into it as far
        # as the planner lays the loop, not further.
        for name, bed in BEDS.items():
            centre = [distance_to(bed, t["x"], t["y"]) for t in track]
            self.assertFalse([t for t in track if inside(bed, t["x"], t["y"])], name)
            self.assertLess(min(centre), 0.3, f"no loop round the bed {name}")
            deepest = max((distance_to(bed, x, y) for t in track for x, y in corners(t) if inside(bed, x, y)),
                          default=0.0)
            print(f"bed {name}: base_link at least {min(centre):.3f} m off its line, the body {deepest:.3f} m in")
            self.assertGreater(deepest, 0.0, f"the body never reached over the line of the bed {name}")
            self.assertLess(deepest, BODY_IN, name)
        # The lawn is drawn: base_link stays on it, the body reaches over its line.
        self.assertFalse([t for t in track if not inside(LAWN, t["x"], t["y"])])
        over = max(reach([LAWN], outline, t) for t in track)
        print(f"lawn: the body {over:.3f} m over its line")
        self.assertGreater(over, 0.1, "the loop keeps the body inside the drawn line")
        self.assertLess(over, BODY_OUT)
