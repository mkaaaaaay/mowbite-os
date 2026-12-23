"""Mowing a lawn in the shape of an L in the simulation, without recorded_body: the outline is the line of base_link,
so the body reaches over it, also at the corner that points inwards. The area asks the planner for the loop on that
line (recorded_loop, off by default): the loop follows the line, the follower refuses no turn on the spot because of
the room of the body, and the job completes.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_mowing_corner.py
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
from sim_common import LATCHED, ROSOUT, SimProbe, distance_to, inside, sim_description, sim_files  # noqa: E402

WORK = tempfile.mkdtemp(prefix="mowbite_mowing_corner_")
STATE, FLAGS, RX, DATA = sim_files(WORK)
CONFIG = os.path.join(WORK, "mowing_corner.yaml")

# The corner that points inwards is at INNER; the mower starts at (0, 0) inside.
INNER = (2.4, 2.2)
LAWN = [(-0.6, -0.6), (4.6, -0.6), (4.6, 2.2), INNER, (2.4, 4.4), (-0.6, 4.4)]
# How far inside the line the planner lays the loop, and how far the follower strays from it (m). Without
# recorded_loop the loop lies half the width of the blade inside, 0.14 m.
LOOP_MARGIN = 0.03
STRAY = 0.07
GARDEN = {
    "frame": "utm",
    "areas": [{"id": "lawn",
               "properties": {"type": "mow", "name": "Lawn", "outline_count": 1,
                              "planner": {"recorded_loop": True, "recorded_loop_margin": LOOP_MARGIN}},
               "outline": [{"x": x, "y": y} for x, y in LAWN]}],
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
        super().__init__("mowing_corner_probe", state=STATE, flags=FLAGS, log=RX)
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


class TestMowingCorner(unittest.TestCase):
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

    def test_02_the_job_completes_with_the_loop_on_the_line(self):
        p = self.probe
        since, _ = p.started(lambda: p.act("mowing.start"))
        self.assertIsNotNone(p.event(since, "STATE", 10, state="MOWING"), [e["type"] for e in p.events[since:]])
        done = p.event(since, "JOB_COMPLETE", 1200)
        with p.lock:
            events = list(p.events[since:])
            track = [(t["x"], t["y"]) for t in p.track]
            refused, turns = [line for line in p.logs if "turning on the spot by" in line], list(p.turns)
        self.assertEqual(refused, [], "the follower refused turns on the spot")
        self.assertIsNotNone(done, [e["type"] for e in events])
        self.assertEqual([e for e in events if e["type"] == "AREA_SKIPPED"], [])
        # The loop runs on the line: base_link comes close to the inner corner and to the middle of every long side.
        # Behind a corner that points outwards the planner rounds off and is back on the line only after about 1.5 m.
        sides = [((a[0] + b[0]) / 2, (a[1] + b[1]) / 2) for a, b in zip(LAWN, LAWN[1:] + LAWN[:1])
                 if math.dist(a, b) > 4]
        far = {point: round(min(math.dist(point, t) for t in track), 2) for point in sides + [INNER]}
        self.assertLess(max(far.values()), LOOP_MARGIN + STRAY,
                        f"{far}, spot turns {[(t.kind, round(t.turned, 2)) for t in turns]}")
        # Within the margin of the follower's geofence.
        worst = max(0.0 if inside(LAWN, x, y) else distance_to(LAWN, x, y) for x, y in track)
        self.assertLess(worst, 0.2, f"{worst:.2f} m outside")
