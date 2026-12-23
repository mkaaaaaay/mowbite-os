"""Docking from beside the point in front of the station, in the stack of sim.launch.py with RTK, map and marker.

On the first Tron the approach ended 0.14 m beside that point, the try failed, and the next one planned a way that
turned the mower round to the station and drove it forwards into it. The mower stands 0.14 m beside the point,
facing away from the station, and is sent home, in two gardens: a yard 1.4 m wide, too narrow to step sideways, where
the planner turns the mower round towards the station unless it is told of it, and a station as tight between a
navigation area and the slanting edge of a lawn as that of the Tron. All edges are hard. On no way by the map the body
may get into the station; docking ends docked, or failed without the mower having driven at it.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_dock_beside.py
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
from mowbite_msgs.msg import DriveCommand, HardwareStatus, MapStatus, MqttPublish, RobotPose, RobotState, RpcError
from mowbite_msgs.msg import RpcRequest, RpcResponse
from mowbite_msgs.srv import DriveTo, ReplaceMap
from rcl_interfaces.msg import Log
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import LATCHED, SimProbe, sim_description, sim_files  # noqa: E402

WORK = tempfile.mkdtemp(prefix="mowbite_dock_beside_")
STATE, FLAGS, RX, DATA = sim_files(WORK)
CONFIG = os.path.join(WORK, "dock_beside.yaml")

# The docked mower at (-1, 0) facing east, backing in going west; the line onto the station begins at (-0.2, 0).
# A yard that reaches 1.2 m behind the docked mower and 0.7 m to each side of the line: beside the line the body
# fits neither a turn on the spot nor a step sideways.
YARD = [(-2.2, -0.7), (4.0, -0.7), (4.0, 0.7), (-2.2, 0.7)]
# The station in a small navigation area, the edge of the lawn slanting 0.25 m behind the start of the line, a bed
# 1.1 m south-east of it.
NAV = [(0.4, -0.25), (0.6, 0.65), (-0.9, 0.5), (-1.45, 0.2), (-1.7, 0.1), (-1.7, -0.1), (-1.3, -0.3), (-0.95, -0.75),
       (-0.2, -1.05)]
LAWN = [(0.4, 2.5), (0.2, 1.3), (0.0, 0.75), (-0.2, 0.4), (-0.45, 0.05), (-0.65, -0.3), (-0.9, -0.65), (-1.15, -1.2),
        (-1.4, -1.7), (0.1, -2.3), (2.0, -2.85), (5.0, -2.85), (5.0, 2.5)]
BED = [(0.6, -0.75), (0.35, -1.25), (0.6, -1.7), (1.4, -2.1), (1.85, -1.85), (2.3, -1.0), (1.15, -0.2), (0.85, -0.4)]


def area(name, kind, ring):
    return {"id": name, "properties": {"type": kind, "name": name, "drawn": True, "drawn_edge": "hard"},
            "outline": [{"x": x, "y": y} for x, y in ring]}


STATION_OF_THE_MAP = [{"id": "dock", "position": {"x": -1.0, "y": 0.0}, "heading": math.pi}]
NARROW = {"frame": "utm", "areas": [area("yard", "nav", YARD)], "docking_stations": STATION_OF_THE_MAP}
TIGHT = {"frame": "utm", "areas": [area("lawn", "mow", LAWN), area("nav", "nav", NAV), area("bed", "obstacle", BED)],
         "docking_stations": STATION_OF_THE_MAP}
DOCKED = [-1.0, 0.0, 0.0]
# The body of the Tron from above (platform_tron/geometry.yaml) and the station it must not touch: from its contacts
# 0.10 m behind the docked base_link 0.6 m on, 0.35 m to each side.
BODY = [(0.605, 0.15), (0.54, 0.235), (-0.12, 0.235), (-0.12, -0.235), (0.54, -0.235), (0.605, -0.15)]
STATION = (-1.70, -1.10, -0.35, 0.35)

with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n"
            "mowbite_logic:\n  ros__parameters:\n    dock_guide: require\n    docking_retry_count: 2\n"
            "    gps_wait_time: 2.0\n    geometry:\n      antenna_x: 0.098\n      antenna_y: 0.0\n"
            "fake_tron:\n  ros__parameters:\n    dock: [-1.0, 0.0, 180.0]\n    dock_contact_x: -0.10\n")


def generate_test_description():
    return sim_description(WORK, 18895, extra_config=CONFIG)


def into_station(truth):
    """m the body reaches into the station with the mower where truth has it, 0 clear of it."""
    c, s = math.cos(truth["yaw"]), math.sin(truth["yaw"])
    x0, x1, y0, y1 = STATION
    deepest = 0.0
    for i, (ax, ay) in enumerate(BODY):
        bx, by = BODY[(i + 1) % len(BODY)]
        for k in range(11):
            px, py = ax + (bx - ax) * k / 10, ay + (by - ay) * k / 10
            x, y = truth["x"] + c * px - s * py, truth["y"] + s * px + c * py
            if x0 < x < x1 and y0 < y < y1:
                deepest = max(deepest, min(x - x0, x1 - x, y - y0, y1 - y))
    return deepest


class Probe(SimProbe):
    truth_tries = 5

    def __init__(self):
        super().__init__("dock_beside_probe", state=STATE, flags=FLAGS, log=RX)
        self.status = None
        self.pose = None
        self.robot = None
        self.source = None
        self.node.create_subscription(MapStatus, "map/status", self._set("status"), LATCHED)
        self.node.create_subscription(String, "map/json", self._map, LATCHED)
        self.node.create_subscription(RobotPose, "localization/pose", self._set("pose"), 10)
        self.node.create_subscription(RobotState, "bridge/robot_state", self._set("robot"), 10)
        self.node.create_subscription(HardwareStatus, "hw/status", self._set("hw"), 10)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.node.create_subscription(RpcResponse, "bridge/rpc/response", self._response, 10)
        self.node.create_subscription(RpcError, "bridge/rpc/error", self._error, 10)
        self.node.create_subscription(Log, "/rosout", self._log, 100)
        self.node.create_subscription(DriveCommand, "safety/drive", self._drive, 100)
        self.rpc_pub = self.node.create_publisher(RpcRequest, "bridge/rpc/request", 10)
        self.replace_map = self.node.create_client(ReplaceMap, "map/replace")
        self.drive_to = self.node.create_client(DriveTo, "logic/drive_to")
        self.start()

    def _drive(self, msg):
        if msg.source != DriveCommand.SOURCE_STOP and (msg.twist.linear.x != 0.0 or msg.twist.angular.z != 0.0):
            with self.lock:
                self.source = msg.source

    def replace(self, garden):
        request = ReplaceMap.Request()
        request.map = json.dumps(garden)
        answer = self.call(self.replace_map, request)
        assert answer.success, answer.message
        assert self.wait(lambda: self.map and self.map["docking_stations"], 10), "the map did not come"
        time.sleep(0.5)

    def put_on_the_station(self):
        """Carried off the station for longer than charge_lost_time, so that its stay ends, and onto its contacts;
        waits for the contact, an RTK position fit for the check and DOCKED."""
        self.flags()
        time.sleep(0.3)
        self.flags(place=[0.5, 0.0, 0.0])
        assert self.wait(lambda: self.hw and not self.hw.dock_contact, 10), "still on the contacts"
        time.sleep(12.0)
        since = len(self.events)
        self.flags()
        time.sleep(0.3)
        self.flags(place=DOCKED)
        assert self.wait(lambda: self.hw and self.hw.dock_contact, 10), "no contact on the station"
        assert self.wait(lambda: self.pose and self.pose.position_accuracy_at_heading <= 0.03
                         and abs(self.pose.x + 1.0) < 0.05, 30), "no RTK position there"
        assert self.wait(lambda: self.robot and self.robot.current_state == "IDLE", 10)
        self.flags()
        assert self.event(since, "DOCKED", 20), "no DOCKED on the station"

    def carry(self, place):
        """Set down at place [x, y, yaw_deg], where the slide of a turn on the spot may leave the mower; waits until
        the position has followed."""
        self.flags()
        time.sleep(0.3)
        self.flags(place=place)
        time.sleep(0.5)
        self.flags()
        assert self.wait(lambda: self.pose and math.hypot(self.pose.x - place[0], self.pose.y - place[1]) < 0.03,
                         40), self.pose
        assert self.wait(lambda: self.robot and self.robot.current_state == "IDLE", 10)

    def drive(self, x, y, heading=None):
        """By logic/drive_to to (x, y), facing heading if given; fails the test unless it arrived."""
        request = DriveTo.Request()
        request.x, request.y = x, y
        if heading is not None:
            request.heading, request.use_heading = heading, True
        since = len(self.events)
        for _ in range(10):
            answer = self.call(self.drive_to, request)
            if answer.success or "still stopping" not in answer.message:
                break
            time.sleep(0.3)
        assert answer.success, answer.message
        end = self.event(since, "DRIVE", 90, phase="end")
        assert end and end.get("arrived"), self.events[since:]
        assert self.wait(lambda: self.robot and self.robot.current_state == "IDLE", 10)


class TestDockBeside(unittest.TestCase):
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

    def test_01_ready(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.status is not None and p.status.datum_state != MapStatus.DATUM_UNKNOWN, 30),
                        "the map never learnt the datum")
        p.replace(NARROW)
        self.assertTrue(p.wait(lambda: p.pose and p.pose.position_accuracy < 0.03, 40), "no RTK position")

    def home_from_beside(self, garden, beside, field=None):
        """In that garden from the station to beside, facing away from the station, then docking.start. By way of
        field, or without one off the station straight ahead and set down beside."""
        p = self.probe
        p.replace(garden)
        p.put_on_the_station()
        if field:
            p.drive(*field)
            p.drive(*beside, heading=0.0)
        else:
            p.drive(0.4, 0.0)
            p.carry([beside[0], beside[1], 0.0])
        # The wheels have run out.
        time.sleep(1.0)
        stood = p.truth()
        self.assertAlmostEqual(stood["x"], beside[0], delta=0.03, msg=stood)
        self.assertAlmostEqual(stood["y"], beside[1], delta=0.03, msg=stood)
        self.assertLess(abs(stood["yaw"]), math.radians(10), stood)
        since = len(p.events)
        with p.lock:
            p.source = None
        answer = p.rpc("docking.start")
        self.assertEqual(answer, {"result": {"state": "DOCKING", "sub_state": ""}})
        deepest, where, end = 0.0, None, None
        until = time.time() + 240
        while time.time() < until and end is None:
            truth = p.truth()
            with p.lock:
                source = p.source
                end = next((e for e in p.events[since:] if e["type"] in ("DOCKED", "DOCKING_FAILED")), None)
            # The legs of docking itself back onto the station in its own frame; every other way is one by the map.
            if truth and source == DriveCommand.SOURCE_FOLLOWER and into_station(truth) > deepest:
                deepest, where = into_station(truth), truth
            time.sleep(0.05)
        self.assertIsNotNone(end, p.events[since:])
        self.assertEqual(deepest, 0.0, f"the body {deepest:.2f} m in the station at {where}")
        self.assertFalse(any(e["type"] == "EMERGENCY" for e in p.events[since:]), p.events[since:])
        if end["type"] == "DOCKED":
            self.assertTrue(p.truth()["dock_ok"], p.truth())
        else:
            # Failed without having driven at the station: the mower still faces away from it.
            self.assertLess(abs(p.truth()["yaw"]), math.radians(60), p.truth())
        print(f"docking from beside ended {end['type']}: {end}")

    def test_02_a_yard_too_narrow_to_step_sideways(self):
        self.home_from_beside(NARROW, (-0.184, 0.137))

    def test_03_a_station_between_tight_edges(self):
        self.home_from_beside(TIGHT, (-0.19, -0.135), field=(2.6, 0.6))
