"""The way home from a place only turning away leaves, in the simulation: the whole stack of sim.launch.py on a lawn
with the loop on the recorded line. Shortly before a corner of the loop the body reaches over the line beside it and
the line ahead is too close for an arc, so the planner first turns the mower away on the spot, the body a little
further over the line than it stood. Sent home there the mower turns, drives to the station and docks: the follower
refuses no turn and nothing is driven on along the lane. Checked on the true pose of fake_tron: how much further out
the body reaches while it turns than where it stood. MOWBITE_HOME_TURN_AWAY=real runs it with the faults of a real
Tron.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_home_turn_away.py
"""
import json
import math
import os
import re
import shutil
import sys
import tempfile
import time
import unittest

import rclpy
from mowbite_msgs.msg import HardwareStatus, MapStatus, MqttPublish, RobotPose, RobotState
from mowbite_msgs.srv import ReplaceMap
from rcl_interfaces.msg import Log
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import LATCHED, REAL_FAULTS, ROSOUT, SimProbe, distance_to, inside, sim_description  # noqa: E402
from sim_common import sim_files, tron_geometry, wrap  # noqa: E402

REAL = os.environ.get("MOWBITE_HOME_TURN_AWAY") == "real"
WORK = tempfile.mkdtemp(prefix="mowbite_home_turn_away_")
STATE, FLAGS, RX, DATA = sim_files(WORK)
CONFIG = os.path.join(WORK, "home_turn_away.yaml")

# The station of test_dock.py in a yard, the lawn east of it. The loop runs LOOP_MARGIN inside the line of the lawn,
# east along the south edge.
YARD = [(-2.2, -1.5), (1.2, -1.5), (1.2, 1.5), (-2.2, 1.5)]
LAWN = [(0.8, -1.5), (7.8, -1.5), (7.8, 1.5), (0.8, 1.5)]
LOOP_MARGIN = 0.03
SOUTH = LAWN[0][1] + LOOP_MARGIN
EAST = LAWN[1][0]
# From base_link 0.68 m before the east edge on, on the south side of the loop and in its corner, a way leaves only
# after turning away (planned without ROS for this body). mowing.abort holds within centimetres.
TURN_FROM = 0.68
# m the follower lets the body get further out of the areas in a turn on the spot.
TURN_ROOM = 0.05
DOCKED = [-1.0, 0.0, 0.0]
GARDEN = {"areas": [{"id": "yard", "properties": {"type": "nav", "name": "Yard"},
                     "outline": [{"x": x, "y": y} for x, y in YARD]},
                    {"id": "lawn",
                     "properties": {"type": "mow", "name": "Lawn", "outline_count": 1,
                                    "planner": {"recorded_loop": True, "recorded_loop_margin": LOOP_MARGIN}},
                     "outline": [{"x": x, "y": y} for x, y in LAWN]}],
          "docking_stations": [{"id": "dock", "position": {"x": -1.0, "y": 0.0}, "heading": math.pi}]}
# The contour of the body around base_link (m).
OUTLINE = list(zip(tron_geometry("robot_outline")[0::2], tron_geometry("robot_outline")[1::2]))

with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n    allow_blade: true\n"
            # The antenna of fake_tron, as in sim.yaml, which this file replaces.
            "mowbite_logic:\n  ros__parameters:\n    dock_guide: none\n    gps_wait_time: 2.0\n"
            "    geometry:\n      antenna_x: 0.098\n      antenna_y: 0.0\n"
            # The station of sim.yaml.
            "fake_tron:\n  ros__parameters:\n    dock: [-1.0, 0.0, 180.0]\n    dock_contact_x: -0.10\n")


def generate_test_description():
    return sim_description(WORK, 18850, extra_config=CONFIG)


def outside(x, y):
    """m the point lies outside of the yard and the lawn."""
    if inside(YARD, x, y) or inside(LAWN, x, y):
        return 0.0
    return min(distance_to(YARD, x, y), distance_to(LAWN, x, y))


def reach(t):
    """m the corners of the body at the true pose t reach outside of the yard and the lawn."""
    c, s = math.cos(t["yaw"]), math.sin(t["yaw"])
    return max(outside(t["x"] + px * c - py * s, t["y"] + px * s + py * c) for px, py in OUTLINE)


class Probe(SimProbe):
    truth_tries = 5
    faults = REAL_FAULTS if REAL else {}

    def __init__(self):
        super().__init__("home_turn_away_probe", state=STATE, flags=FLAGS, log=RX)
        self.status = None
        self.pose = None
        self.robot = None
        self.node.create_subscription(MapStatus, "map/status", self._set("status"), LATCHED)
        self.node.create_subscription(String, "map/json", self._map, LATCHED)
        self.node.create_subscription(RobotPose, "localization/pose", self._set("pose"), 10)
        self.node.create_subscription(RobotState, "bridge/robot_state", self._set("robot"), 10)
        self.node.create_subscription(HardwareStatus, "hw/status", self._set("hw"), 10)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.node.create_subscription(Log, "/rosout", self._log, ROSOUT)
        self.action_pub = self.node.create_publisher(String, "bridge/action", 10)
        self.replace_map = self.node.create_client(ReplaceMap, "map/replace")
        self.start()
        self.spawn(self._record)

    def lines(self, since, text):
        """The log lines from line since on that hold text."""
        with self.lock:
            return [line for line in self.logs[since:] if text in line]


class TestHomeTurnAway(unittest.TestCase):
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

    def test_01_on_the_station(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.status is not None and p.status.datum_state != MapStatus.DATUM_UNKNOWN, 30),
                        "the map never learnt the datum")
        request = ReplaceMap.Request()
        request.map = json.dumps(GARDEN)
        answer = p.call(p.replace_map, request)
        self.assertTrue(answer.success, answer.message)
        self.assertTrue(p.wait(lambda: p.map and p.map["docking_stations"], 10), "the map did not come")
        time.sleep(0.5)
        self.assertTrue(p.wait(lambda: p.pose and p.pose.position_accuracy < 0.03, 40), "no RTK position")
        since = len(p.events)
        p.flags(place=DOCKED)
        self.assertTrue(p.wait(lambda: p.hw and p.hw.dock_contact, 10), "no contact on the station")
        self.assertTrue(p.wait(lambda: p.pose and p.pose.position_accuracy <= 0.03 and abs(p.pose.x + 1.0) < 0.05,
                               30), "no RTK position there")
        p.flags()
        self.assertIsNotNone(p.event(since, "DOCKED", 30), p.events[since:])

    def test_02_before_a_corner_of_the_loop_the_way_home_first_turns_away(self):
        p = self.probe
        since, _ = p.started(lambda: p.act("mowing.start"))
        self.assertIsNotNone(p.event(since, "STATE", 60, state="MOWING"), [e["type"] for e in p.events[since:]])
        # Waits until the mower mows east along the south edge of the loop, into the stretch before the corner.
        end = time.time() + 300
        while True:
            t = p.truth()
            if (t and abs(t["y"] - SOUTH) < 0.08 and abs(wrap(t["yaw"])) < 0.15 and t["x"] >= EAST - TURN_FROM + 0.03
                    and p.robot.current_state == "MOWING"):
                break
            self.assertLess(time.time(), end, f"never there: {t}, {p.robot.current_state}")
            time.sleep(0.05)
        since, lines = len(p.events), len(p.logs)
        with p.lock:
            index = len(p.track)
        p.act("mowing.abort")
        docking = p.event(since, "DOCKING", 5)
        self.assertIsNotNone(docking, p.events[since:])
        self.assertEqual(docking["reason"], "MANUAL", docking)
        self.assertTrue(p.wait(lambda: p.lines(lines, "driving "), 60), (p.truth(), p.events[since:]))
        away = [float(m.group(1)) for m in (re.search(r"turned away by (-?[0-9.]+) deg", line)
                                            for line in p.lines(lines, "transit ")) if m]
        self.assertTrue(away, (p.truth(), p.lines(lines, "transit ")))
        self.assertIsNotNone(p.event(since, "DOCKED", 300), p.events[since:])
        truth = p.truth()
        self.assertTrue(truth["dock_ok"], truth)
        types = [e["type"] for e in p.events[since:]]
        for absent in ("EMERGENCY", "OBSTACLE_BUMPED", "DOCKING_RETRY", "DOCKING_FAILED", "DOCKING_DIRECT"):
            self.assertNotIn(absent, types, p.events[since:])
        self.assertEqual(p.lines(lines, "turning on the spot by"), [], "the follower refused a turn on the spot")
        self.assertEqual(p.lines(lines, "on along the lane"), [])
        with p.lock:
            track = list(p.track[index:])
        # Where it stood while the way was planned, and the turn on that spot.
        first = next((i for i, (a, b) in enumerate(zip(track, track[1:]))
                      if math.hypot(b["x"] - a["x"], b["y"] - a["y"]) < 0.003), None)
        self.assertIsNotNone(first, track[:20])
        stood = track[first]
        turn = []
        for t in track[first:]:
            if math.hypot(t["x"] - stood["x"], t["y"] - stood["y"]) > 0.05:
                break
            turn.append(t)
        turned = max(abs(wrap(t["yaw"] - stood["yaw"])) for t in turn)
        further = max(reach(t) for t in turn) - reach(stood)
        out = max(outside(t["x"], t["y"]) for t in track)
        print(f"turn-away{' (real)' if REAL else ''}: by {away[0]:.0f} deg at x {stood['x']:.2f}, turned "
              f"{turned:.2f} rad on the spot, the body {reach(stood):.3f} m outside where it stood and "
              f"{further:.3f} m further while it turned, {max(reach(t) for t in track):.3f} m on the whole way home, "
              f"base_link {out:.3f} m outside at most")
        self.assertGreater(turned, 0.2, turn)
        self.assertLess(further, TURN_ROOM)
        self.assertLess(out, 0.05)
