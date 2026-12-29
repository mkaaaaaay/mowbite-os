"""The way home from the outermost loop in the simulation: the whole stack of sim.launch.py on a lawn with the loop on
the recorded line and two drawn beds with hard edges (drawn_edge hard) 0.4 m inside it. Beside a bed the mower cannot
turn away on the spot, and no way leaves there but along the loop. After an emergency stop there the logic hands no
poses to drive on along: the planner eases off the loop past the bed by itself, and the mower docks. Sent home beside
the next bed without a stop before, the way first goes on along the loop past the bed, then to the station, and the
mower docks. Checked on the true pose of fake_tron: the body stays off the beds and base_link in the areas, and the
first stretch runs along the loop.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_home_drive_on.py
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
from mowbite_msgs.msg import HardwareStatus, MapStatus, MqttPublish, RobotPose, RobotState, RpcError, RpcRequest
from mowbite_msgs.msg import RpcResponse
from mowbite_msgs.srv import ReplaceMap
from rcl_interfaces.msg import Log
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import LATCHED, ROSOUT, SimProbe, outside, reach, sim_description, sim_files  # noqa: E402
from sim_common import tron_outline, wrap  # noqa: E402

WORK = tempfile.mkdtemp(prefix="mowbite_home_drive_on_")
STATE, FLAGS, RX, DATA = sim_files(WORK)
CONFIG = os.path.join(WORK, "home_drive_on.yaml")

# The station of test_dock.py in a yard, the lawn east of it. The loop runs LOOP_MARGIN inside the line of the lawn,
# the way round its points go: east along the south edge, west along the north edge.
YARD = [(-2.2, -1.5), (1.2, -1.5), (1.2, 1.5), (-2.2, 1.5)]
LAWN = [(0.8, -1.5), (7.8, -1.5), (7.8, 1.5), (0.8, 1.5)]
LOOP_MARGIN = 0.03
SOUTH = LAWN[0][1] + LOOP_MARGIN
NORTH = LAWN[2][1] - LOOP_MARGIN
# Drawn, so their lines are hard: 0.4 m from the edge the body on the loop passes 0.135 m beside them.
BED_SOUTH = [(4.3, -1.1), (4.8, -1.1), (4.8, -0.6), (4.3, -0.6)]
BED_NORTH = [(4.8, 0.6), (5.3, 0.6), (5.3, 1.1), (4.8, 1.1)]
# base_link from 0.5 m before a bed to 0.45 m past its near end: no way leaves there but along the loop (planned without
# ROS for this lawn and body). The emergency stop holds within centimetres, mowing.abort within about 0.3 m.
STOP_BEFORE = 0.30
ABORT_BEFORE = 0.25
NO_WAY_FROM, NO_WAY_TO = 0.45, 0.40
DOCKED = [-1.0, 0.0, 0.0]
AREAS = (YARD, LAWN)
GARDEN = {"frame": "utm", "areas": [{"id": "yard", "properties": {"type": "nav", "name": "Yard"},
                     "outline": [{"x": x, "y": y} for x, y in YARD]},
                    {"id": "lawn",
                     "properties": {"type": "mow", "name": "Lawn", "outline_count": 1,
                                    "planner": {"recorded_loop": True, "recorded_loop_margin": LOOP_MARGIN}},
                     "outline": [{"x": x, "y": y} for x, y in LAWN]},
                    {"id": "bed_south", "properties": {"type": "obstacle", "drawn": True, "drawn_edge": "hard"},
                     "outline": [{"x": x, "y": y} for x, y in BED_SOUTH]},
                    {"id": "bed_north", "properties": {"type": "obstacle", "drawn": True, "drawn_edge": "hard"},
                     "outline": [{"x": x, "y": y} for x, y in BED_NORTH]}],
          "docking_stations": [{"id": "dock", "position": {"x": -1.0, "y": 0.0}, "heading": math.pi}]}
# The contour of the body around base_link (m).
OUTLINE = tron_outline()
# What the follower strays from a way of the planner, which keeps the body 0.10 m off a bed (m).
STRAY = 0.06

with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n    allow_blade: true\n"
            # The antenna of fake_tron, as in sim.yaml, which this file replaces.
            "mowbite_logic:\n  ros__parameters:\n    dock_guide: none\n    gps_wait_time: 2.0\n"
            "    geometry:\n      antenna_x: 0.098\n      antenna_y: 0.0\n"
            # The station of sim.yaml.
            "fake_tron:\n  ros__parameters:\n    dock: [-1.0, 0.0, 180.0]\n    dock_contact_x: -0.10\n")


def generate_test_description():
    return sim_description(WORK, 18848, extra_config=CONFIG)


def off_the_bed(t, bed):
    """m between the body at the true pose t and a bed with its sides along the axes, 0 where they touch."""
    c, s = math.cos(t["yaw"]), math.sin(t["yaw"])
    (x0, y0), (x1, y1) = bed[0], bed[2]
    least = math.inf
    for (ax, ay), (bx, by) in zip(OUTLINE, OUTLINE[1:] + OUTLINE[:1]):
        for k in range(21):
            px, py = ax + (bx - ax) * k / 20, ay + (by - ay) * k / 20
            x, y = t["x"] + px * c - py * s, t["y"] + px * s + py * c
            least = min(least, math.hypot(max(x0 - x, 0.0, x - x1), max(y0 - y, 0.0, y - y1)))
    return least


class Probe(SimProbe):
    truth_tries = 5

    def __init__(self):
        super().__init__("home_drive_on_probe", state=STATE, flags=FLAGS, log=RX)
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
        self.node.create_subscription(Log, "/rosout", self._log, ROSOUT)
        self.action_pub = self.node.create_publisher(String, "bridge/action", 10)
        self.rpc_pub = self.node.create_publisher(RpcRequest, "bridge/rpc/request", 10)
        self.replace_map = self.node.create_client(ReplaceMap, "map/replace")
        self.start()
        self.spawn(self._record)

    def driven_on(self, since):
        """m the ways logged from line since on first went on along the lane."""
        return [float(m.group(1)) for m in (re.search(r"the first ([0-9.]+) m on along the lane", line)
                                            for line in self.log_lines(since, "on along the lane")) if m]


class TestHomeDriveOn(unittest.TestCase):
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

    def beside(self, line, heading, reached, timeout=300):
        """Waits until the mower mows along that edge of the loop the way heading and reached(x) holds; the true
        pose then."""
        p = self.probe
        end = time.time() + timeout
        while time.time() < end:
            t = p.truth()
            if (t and abs(t["y"] - line) < 0.08 and abs(wrap(t["yaw"] - heading)) < 0.15 and reached(t["x"])
                    and p.robot.current_state == "MOWING"):
                return t
            time.sleep(0.05)
        self.fail(f"never there: {p.truth()}, {p.robot.current_state}")

    def way_home(self, track):
        """What the true poses of a way home keep to; m the body reaches out of the areas at most."""
        nearest = min(off_the_bed(t, bed) for t in track for bed in (BED_SOUTH, BED_NORTH))
        out = max(outside(AREAS, t["x"], t["y"]) for t in track)
        over = max(reach(AREAS, OUTLINE, t) for t in track)
        print(f"way home: the body {nearest:.3f} m from a bed at the nearest and {over:.3f} m outside at most, "
              f"base_link {out:.3f} m outside at most")
        self.assertGreater(nearest, 0.10 - STRAY)
        self.assertLess(out, 0.05)
        return over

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

    def test_02_after_an_emergency_stop_beside_a_bed_the_planner_eases_off_the_loop(self):
        p = self.probe
        since, _ = p.started(lambda: p.act("mowing.start"))
        self.assertIsNotNone(p.event(since, "STATE", 60, state="MOWING"), [e["type"] for e in p.events[since:]])
        near = BED_SOUTH[0][0]
        self.beside(SOUTH, 0.0, lambda x: near - STOP_BEFORE <= x <= near)
        pressed = time.monotonic()
        p.flags(stop=1)
        self.assertIsNotNone(p.event(since, "STATE", 5, state="PAUSED", reason="EMERGENCY"), p.events[since:])
        still, poses = p.standing()
        self.assertTrue(still, poses)
        print(f"standing {poses[0]['moved'] - pressed:.3f} s after STOP was pressed")
        p.flags()
        answer = p.rpc("emergency.reset", {"client": "test"})
        self.assertEqual((answer or {}).get("result", {}).get("released"), True, answer)
        self.assertTrue(p.wait(lambda: not p.robot.emergency, 10), "the emergency stayed")
        stood = p.truth()
        self.assertTrue(near - NO_WAY_FROM <= stood["x"] <= near + NO_WAY_TO, stood)
        since, lines = len(p.events), len(p.logs)
        with p.lock:
            index = len(p.track)
        p.act("mowing.abort")
        docking = p.event(since, "DOCKING", 5)
        self.assertIsNotNone(docking, p.events[since:])
        self.assertEqual(docking["reason"], "MANUAL", docking)
        self.assertIsNotNone(p.event(since, "DOCKED", 300), p.events[since:])
        self.assertEqual(p.driven_on(lines), [])
        types = [e["type"] for e in p.events[since:]]
        for absent in ("EMERGENCY", "OBSTACLE_BUMPED", "DOCKING_RETRY", "DOCKING_FAILED", "DOCKING_DIRECT"):
            self.assertNotIn(absent, types, p.events[since:])
        with p.lock:
            track = list(p.track[index:])
        # Past the bed along the loop, judged by any pose beyond it: at full speed the track has one about every 0.11 m.
        along = [t for t in track if t["x"] >= stood["x"] and t["y"] < BED_SOUTH[0][1]]
        self.assertTrue(along and max(t["x"] for t in along) > BED_SOUTH[1][0], (stood, along))
        past = [t for t in along if t["x"] <= BED_SOUTH[1][0]]
        self.assertLess(max(abs(wrap(t["yaw"])) for t in past), 0.35, past)
        self.way_home(track)

    def test_03_more_than_a_metre_on_the_way_home_first_drives_on_along_the_loop(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.robot.current_state == "IDLE", 10), p.robot.current_state)
        since, _ = p.started(lambda: p.act("mowing.start"))
        self.assertIsNotNone(p.event(since, "STATE", 60, state="MOWING"), [e["type"] for e in p.events[since:]])
        near = BED_NORTH[2][0]
        self.beside(NORTH, math.pi, lambda x: near <= x <= near + ABORT_BEFORE)
        since, lines = len(p.events), len(p.logs)
        with p.lock:
            index = len(p.track)
        p.act("mowing.abort")
        docking = p.event(since, "DOCKING", 5)
        self.assertIsNotNone(docking, p.events[since:])
        self.assertEqual(docking["reason"], "MANUAL", docking)
        self.assertTrue(p.wait(lambda: p.driven_on(lines), 60), p.events[since:])
        length = p.driven_on(lines)[0]
        self.assertGreater(length, 0.09)
        self.assertLessEqual(length, 3.0)
        self.assertIsNotNone(p.event(since, "DOCKED", 300), p.events[since:])
        truth = p.truth()
        self.assertTrue(truth["dock_ok"], truth)
        types = [e["type"] for e in p.events[since:]]
        for absent in ("EMERGENCY", "OBSTACLE_BUMPED", "DOCKING_RETRY", "DOCKING_FAILED", "DOCKING_DIRECT"):
            self.assertNotIn(absent, types, p.events[since:])
        self.assertEqual(len(p.driven_on(lines)), 1)
        with p.lock:
            track = list(p.track[index:])
        # Where it was slowest while the way was planned: with the plan there at once it drives on before it stands.
        early = [(a, b) for a, b in zip(track, track[1:]) if a["t"] <= track[0]["t"] + 1.0]
        self.assertTrue(early, track[:20])
        stood = min(early, key=lambda pair: math.hypot(pair[1]["x"] - pair[0]["x"], pair[1]["y"] - pair[0]["y"]))[0]
        self.assertTrue(near - NO_WAY_TO <= stood["x"] <= near + NO_WAY_FROM, stood)
        # Along the loop first, from there to the end of the drive-on less what the follower rounds off.
        on = [t for t in track if stood["x"] - (length - 0.15) <= t["x"] <= stood["x"] and t["y"] > NORTH - 0.3]
        self.assertTrue(on, (stood, length))
        off = max(abs(t["y"] - NORTH) for t in on)
        turned = max(abs(wrap(t["yaw"] - math.pi)) for t in on)
        over = max(reach(AREAS, OUTLINE, t) for t in on)
        print(f"drive-on: {length:.2f} m from x {stood['x']:.2f}, {off:.3f} m and {turned:.2f} rad off the loop at "
              f"most, the body {over:.3f} m outside")
        self.assertLess(off, STRAY, on)
        self.assertLess(turned, 0.2, on)
        self.way_home(track)
        # On the loop half the body is over the line, less the margin.
        self.assertLess(over, 0.235 - LOOP_MARGIN + STRAY)
