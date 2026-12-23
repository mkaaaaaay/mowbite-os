"""Getting free at the start of the way home, in the simulation: the whole stack of sim.launch.py. The mower stands
facing south with its right side in an obstacle of the map, a bar west of it narrower than the body, as a slide on the
spot can leave it: 0.09 m deep (Tron 1, 05.12.) and 0.20 m deep. docking.start: 0.09 m deep the planner plans the way
out itself; deeper it refuses the start (START_OUTSIDE), or the follower refuses the turn the way home begins with, and
the follower names the way to get free straight ahead. The mower drives there with STUCK (OUTSIDE, escape_result freed), asks for the way again and docks, without a
try of docking counted. Checked on the true pose of fake_tron: the body never reaches further into the bar than where
it stood while it gets free and turns, up to the room the follower allows a turn.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_home_escape.py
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
from mowbite_msgs.msg import HardwareStatus, MapStatus, MqttPublish, RobotPose, RobotState, RpcError, RpcRequest
from mowbite_msgs.msg import RpcResponse
from mowbite_msgs.srv import ReplaceMap, SetPose
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import LATCHED, SimProbe, sim_description, sim_files, tron_outline  # noqa: E402

WORK = tempfile.mkdtemp(prefix="mowbite_home_escape_")
STATE, FLAGS, RX, DATA = sim_files(WORK)
CONFIG = os.path.join(WORK, "home_escape.yaml")

# The station of test_dock.py in a yard, the lawn east of it with a bar in it.
YARD = [(-2.2, -2.5), (1.2, -2.5), (1.2, 2.5), (-2.2, 2.5)]
LAWN = [(0.8, -2.5), (5.0, -2.5), (5.0, 2.5), (0.8, 2.5)]
BAR = [(2.4, 1.0), (2.855, 1.0), (2.855, 2.0), (2.4, 2.0)]
# Facing south, the right side 0.09 m into the bar (base_link 0.235 m from it), its back 0.32 m along it; and 0.20 m
# into it, deeper than any planner plans a way out of.
START = (3.0, 1.2, -90.0)
DEPTH = 0.09
DEEP_START = (2.89, 1.2, -90.0)
DEEP = 0.20
# m the follower lets the body get further into an obstacle in a turn on the spot. Worked out without ROS by BodyRoom
# for this place: turns of 30 to 90 deg clockwise refused, room for them 0.15 to 0.40 m ahead.
TURN_ROOM = 0.05
NEAR = 0.55
DOCKED = [-1.0, 0.0, 0.0]
GARDEN = {"frame": "utm", "areas": [{"id": "yard", "properties": {"type": "nav", "name": "Yard"},
                     "outline": [{"x": x, "y": y} for x, y in YARD]},
                    {"id": "lawn", "properties": {"type": "mow", "name": "Lawn", "outline_count": 1},
                     "outline": [{"x": x, "y": y} for x, y in LAWN]},
                    {"id": "bar", "properties": {"type": "obstacle", "name": "Bar"},
                     "outline": [{"x": x, "y": y} for x, y in BAR]}],
          "docking_stations": [{"id": "dock", "position": {"x": -1.0, "y": 0.0}, "heading": math.pi}]}
OUTLINE = tron_outline()

with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n    allow_blade: true\n"
            # The antenna of fake_tron, as in sim.yaml, which this file replaces.
            "mowbite_logic:\n  ros__parameters:\n    dock_guide: none\n    gps_wait_time: 2.0\n"
            "    geometry:\n      antenna_x: 0.098\n      antenna_y: 0.0\n"
            # The station of sim.yaml.
            "fake_tron:\n  ros__parameters:\n    dock: [-1.0, 0.0, 180.0]\n    dock_contact_x: -0.10\n")


def generate_test_description():
    return sim_description(WORK, 18900, extra_config=CONFIG)


def depth(pose):
    """m the body at pose reaches into the bar, 0 outside it; along its outline every 2 cm."""
    c, s = math.cos(pose["yaw"]), math.sin(pose["yaw"])
    (x0, y0), (x1, y1) = BAR[0], BAR[2]
    worst = 0.0
    for (ax, ay), (bx, by) in zip(OUTLINE, OUTLINE[1:] + OUTLINE[:1]):
        steps = max(1, int(math.hypot(bx - ax, by - ay) / 0.02))
        for i in range(steps + 1):
            u, v = ax + (bx - ax) * i / steps, ay + (by - ay) * i / steps
            x, y = pose["x"] + c * u - s * v, pose["y"] + s * u + c * v
            worst = max(worst, min(x - x0, x1 - x, y - y0, y1 - y))
    return worst


class Probe(SimProbe):
    truth_tries = 5

    def __init__(self):
        super().__init__("home_escape_probe", state=STATE, flags=FLAGS, log=RX)
        self.status = None
        self.pose = None
        self.robot = None
        self.node.create_subscription(MapStatus, "map/status", self._set("status"), LATCHED)
        self.node.create_subscription(String, "map/json", self._map, LATCHED)
        self.node.create_subscription(RobotPose, "localization/pose", self._set("pose"), 10)
        self.node.create_subscription(RobotState, "bridge/robot_state", self._set("robot"), 10)
        self.node.create_subscription(HardwareStatus, "hw/status", self._set("hw"), 10)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.node.create_subscription(RpcResponse, "bridge/rpc/response", self._response, 10)
        self.node.create_subscription(RpcError, "bridge/rpc/error", self._error, 10)
        self.action_pub = self.node.create_publisher(String, "bridge/action", 10)
        self.rpc_pub = self.node.create_publisher(RpcRequest, "bridge/rpc/request", 10)
        self.replace_map = self.node.create_client(ReplaceMap, "map/replace")
        self.set_pose = self.node.create_client(SetPose, "localization/set_pose")
        self.start()
        self.spawn(self._record)


class TestHomeEscape(unittest.TestCase):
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

    def test_02_the_way_home_gets_free_straight_ahead_and_docks(self):
        # The planner plans the way out of this depth itself; STUCK only if the follower still refuses a turn.
        self.gets_free_and_docks(START, DEPTH, planner_frees=True)

    def test_03_deeper_in_the_bar_it_gets_free_the_same(self):
        self.gets_free_and_docks(DEEP_START, DEEP)

    def gets_free_and_docks(self, start, deep, planner_frees=False):
        p = self.probe
        x, y, yaw_deg = start
        # Carried there, and the localization told, as the gyro of the simulation does not see the turn.
        p.flags(place=[x, y, yaw_deg])
        request = SetPose.Request()
        request.pose.position.x, request.pose.position.y = float(x), float(y)
        request.pose.orientation.z = math.sin(math.radians(yaw_deg) / 2)
        request.pose.orientation.w = math.cos(math.radians(yaw_deg) / 2)
        p.call(p.set_pose, request)
        self.assertTrue(p.wait(lambda: p.pose and p.pose.heading_valid and p.pose.position_accuracy <= 0.03
                               and math.hypot(p.pose.x - x, p.pose.y - y) < 0.05, 30), "no RTK position there")
        p.flags()
        self.assertTrue(p.wait(lambda: p.hw and not p.hw.dock_contact, 5), "still on the contacts")
        stood = p.truth()
        self.assertAlmostEqual(depth(stood), deep, delta=0.01, msg=stood)
        with p.lock:
            index = len(p.track)
        since, answer = p.started(lambda: p.rpc("docking.start"))
        self.assertEqual(answer, {"result": {"state": "DOCKING", "sub_state": ""}})
        self.assertIsNotNone(p.event(since, "DOCKED", 300), p.events[since:])
        stuck = next((e for e in p.events[since:] if e["type"] == "STUCK"), None)
        if stuck is not None or not planner_frees:
            self.assertIsNotNone(stuck, p.events[since:])
            self.assertEqual(stuck["reason"], "OUTSIDE", stuck)
            self.assertEqual(stuck["escape_result"], "freed", stuck)
            self.assertGreater(stuck["escape"], 0, stuck)
            self.assertLessEqual(stuck["escape"], 0.5, stuck)
            self.assertIn(stuck["escape_way"], ("ahead", "left", "right"), stuck)
            self.assertEqual(stuck["escape_try"], 1, stuck)
            self.assertEqual((stuck["severity"], stuck["resume"]), ("info", "auto"), stuck)
        truth = p.truth()
        self.assertTrue(truth["dock_ok"], truth)
        types = [e["type"] for e in p.events[since:]]
        for absent in ("EMERGENCY", "DOCKING_RETRY", "DOCKING_FAILED", "OBSTACLE_BUMPED"):
            self.assertNotIn(absent, types, p.events[since:])
        # Once for the start the planner refuses, at most once more for the turn the way then begins with.
        self.assertIn(types.count("STUCK"), (0, 1, 2) if planner_frees else (1, 2), p.events[since:])
        with p.lock:
            track = list(p.track[index:])
        # Getting free and the turn after it: within NEAR of where it stood. Further on the planner's way may let the
        # body reach over the edge of the bar, its line being the middle of the mower.
        near = [t for t in track if math.hypot(t["x"] - x, t["y"] - y) <= NEAR]
        deepest = max(depth(t) for t in near)
        way = f"{stuck['escape']:.2f} m {stuck['escape_way']}" if stuck else "planned by the planner"
        print(f"home escape: {way}, the body {deep:.3f} m in the bar where it stood, "
              f"{deepest:.3f} m at most while it got free and turned")
        self.assertLess(deepest, deep + TURN_ROOM, near[:5])
