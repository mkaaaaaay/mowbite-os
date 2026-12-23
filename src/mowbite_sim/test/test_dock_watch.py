"""Docking backwards with a sensor that watches behind the mower, in the whole stack of sim.launch.py: the simulated Tron
reports the camera stereo and the watch rear (obstacle_watch_sources), obstacle_mode is stop. A second fake_obstacles
looks behind the mower and sends only while the logic asks on hw/rear_watch_request. A person behind the station holds
the mower before it backs onto the contacts and it docks once the person walked away; a watch that does not see makes
docking wait obstacle_watch_wait s, then it docks without it and tells so with REVERSING_WITHOUT_SIGHT.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_dock_watch.py
"""
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import unittest

import rclpy
from mowbite_msgs.msg import HardwareStatus, MapStatus, MqttPublish, ObstacleStatus, RobotPose, RobotState, RpcError
from mowbite_msgs.msg import RpcRequest, RpcResponse
from mowbite_msgs.srv import DriveTo, ReplaceMap
from std_msgs.msg import Empty, String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import (LATCHED, SimProbe, sim_description, sim_files, sim_program, stop_process,  # noqa: E402
                        write_json)

WORK = tempfile.mkdtemp(prefix="mowbite_dock_watch_")
STATE, FLAGS, RX, DATA = sim_files(WORK)
REAR_FLAGS = os.path.join(WORK, "rear_flags.json")
SCENE = os.path.join(WORK, "scene.json")
CONFIG = os.path.join(WORK, "dock_watch.yaml")

# The yard and station of test_dock: the docked mower at (-1, 0), backing in going west, the line from (-0.2, 0).
YARD = [(-0.5, -2.0), (4.0, -2.0), (4.0, 2.0), (-0.5, 2.0)]
DOCKED = [-1.0, 0.0, 0.0]
# Behind the station, in the way of the mower backing onto it: in the stop zone behind (1 m from the back) once
# base_link is about 0.3 m along the line.
BEHIND = (-1.9, 0.0)
FREE_WAIT = 10.0

with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n    allow_blade: true\n"
            "    obstacle_sources: [\"stereo\"]\n    obstacle_watch_sources: [\"rear\"]\n    obstacle_mode_max: 2\n"
            "mowbite_logic:\n  ros__parameters:\n    dock_guide: none\n"
            "    geometry:\n      antenna_x: 0.098\n      antenna_y: 0.0\n"
            "fake_tron:\n  ros__parameters:\n    dock: [-1.0, 0.0, 180.0]\n    dock_contact_x: -0.10\n")


def generate_test_description():
    return sim_description(WORK, 18857, extra_config=CONFIG, settings={"obstacle_mode": 2})


def garden():
    return {"frame": "utm", "areas": [{"id": "yard", "properties": {"type": "nav", "name": "Yard"},
                       "outline": [{"x": x, "y": y} for x, y in YARD]}],
            "docking_stations": [{"id": "dock", "position": {"x": -1.0, "y": 0.0}, "heading": math.pi}]}


def place(*things):
    write_json(SCENE, {"obstacles": list(things)})


def person(x, y):
    return {"kind": "PERSON", "class_name": "person", "score": 0.9, "x": x, "y": y, "radius": 0.25, "height": 1.7}


def fake_obstacles(*arguments):
    args = [sim_program("fake_obstacles"), "--ros-args", "-p", f"state:={STATE}", "-p", f"scene:={SCENE}"]
    for argument in arguments:
        args += ["-p", argument]
    return subprocess.Popen(args)


class Probe(SimProbe):
    def __init__(self):
        super().__init__("dock_watch_probe", state=STATE, flags=FLAGS, log=RX)
        self.status = None
        self.pose = None
        self.robot = None
        self.hw = None
        self.obstacles = None
        self.requests = 0
        self.node.create_subscription(MapStatus, "map/status", self._set("status"), LATCHED)
        self.node.create_subscription(RobotPose, "localization/pose", self._set("pose"), 10)
        self.node.create_subscription(RobotState, "bridge/robot_state", self._set("robot"), 10)
        self.node.create_subscription(HardwareStatus, "hw/status", self._set("hw"), 10)
        self.node.create_subscription(ObstacleStatus, "obstacles/status", self._set("obstacles"), 10)
        self.node.create_subscription(Empty, "hw/rear_watch_request", self._request, 10)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.node.create_subscription(RpcResponse, "bridge/rpc/response", self._response, 10)
        self.node.create_subscription(RpcError, "bridge/rpc/error", self._error, 10)
        self.action_pub = self.node.create_publisher(String, "bridge/action", 10)
        self.rpc_pub = self.node.create_publisher(RpcRequest, "bridge/rpc/request", 10)
        self.replace_map = self.node.create_client(ReplaceMap, "map/replace")
        self.drive_to = self.node.create_client(DriveTo, "logic/drive_to")
        self.start()

    def _request(self, _msg):
        self.requests += 1

    def put_on_the_station(self):
        """Carried onto the contacts: the station gives the heading; waits for DOCKED."""
        since = len(self.events)
        self.flags(place=DOCKED)
        assert self.wait(lambda: self.hw and self.hw.dock_contact, 10), "no contact on the station"
        assert self.wait(lambda: self.robot and self.robot.current_state == "IDLE", 10)
        self.flags()
        assert self.event(since, "DOCKED", 30), "no DOCKED on the station"

    def drive(self, x, y):
        """logic/drive_to: whether it arrived."""
        request = DriveTo.Request()
        request.x, request.y = x, y
        since = len(self.events)
        for _ in range(10):
            answer = self.call(self.drive_to, request)
            if answer.success or "still stopping" not in answer.message:
                break
            time.sleep(0.3)
        if not answer.success:
            return False
        end = self.event(since, "DRIVE", 90, phase="end")
        return bool(end and end.get("arrived"))


class TestDockWatch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        place()
        write_json(REAR_FLAGS, {})
        cls.probe = Probe()
        cls.probe.flags()
        cls.stereo = fake_obstacles()
        cls.rear = fake_obstacles("source:=rear", "watch:=true", "facing_deg:=180.0", "view_x:=-0.12",
                                  "half_fov_deg:=50.0", "range_min:=0.2", "range_max:=2.5", f"flags:={REAR_FLAGS}")

    @classmethod
    def tearDownClass(cls):
        for fake in (cls.stereo, cls.rear):
            if fake.poll() is None:
                stop_process(fake, signal.SIGINT)
        cls.probe.stop()
        rclpy.shutdown()
        shutil.rmtree(WORK, ignore_errors=True)

    def ready(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.status is not None and p.status.datum_state != MapStatus.DATUM_UNKNOWN, 30))
        request = ReplaceMap.Request()
        request.map = json.dumps(garden())
        answer = p.call(p.replace_map, request)
        self.assertTrue(answer.success, answer.message)
        time.sleep(0.5)
        self.assertTrue(p.wait(lambda: p.pose and p.pose.position_accuracy < 0.03, 40), "no RTK position")
        p.put_on_the_station()

    def dock_from_the_field(self):
        """From the station into the field, then docking.start: the index of the events before."""
        p = self.probe
        self.assertTrue(p.drive(1.5, 0.3), "the drive did not end")
        # The heading comes from driving: the camera sees from then on.
        self.assertTrue(p.wait(lambda: p.obstacles is not None and p.obstacles.sight, 20), "the camera sees nothing")
        since = len(p.events)
        answer = p.rpc("docking.start")
        self.assertEqual(answer.get("result", {}).get("state"), "DOCKING", answer)
        return since

    def test_1_a_person_behind_holds_the_mower_until_it_walked_away(self):
        p = self.probe
        self.ready()
        since = self.dock_from_the_field()
        # Once the watch is asked at the line, the person steps behind the station: the mower stops before the contacts
        # and stands.
        self.assertTrue(p.wait(lambda: p.requests > 0, 90), "the watch was never asked")
        place(person(*BEHIND))
        self.assertTrue(p.wait(lambda: p.obstacles is not None and any(
            t.confirmed and t.zone_behind == t.ZONE_STOP for t in p.obstacles.tracks), 90), "no stop behind")
        time.sleep(2.0)
        before = p.truth()
        time.sleep(3.0)
        after = p.truth()
        self.assertLess(math.hypot(after["x"] - before["x"], after["y"] - before["y"]), 0.01, (before, after))
        self.assertFalse(p.hw.dock_contact)
        self.assertIsNone(p.event(since, "DOCKED", 0.1))
        self.assertTrue(p.obstacles.watch_sight, p.obstacles)
        walked = time.time()
        place()
        docked = p.event(since, "DOCKED", 120)
        self.assertIsNotNone(docked, [e["type"] for e in p.events[since:]])
        self.assertGreater(time.time() - walked, FREE_WAIT)
        self.assertIsNone(p.event(since, "REVERSING_WITHOUT_SIGHT", 0.1))

    def test_2_without_sight_behind_it_waits_then_docks_with_a_warning(self):
        p = self.probe
        write_json(REAR_FLAGS, {"obstacles_dark": True})
        since = self.dock_from_the_field()
        sight = p.event(since, "REVERSING_WITHOUT_SIGHT", 120)
        self.assertIsNotNone(sight, [e["type"] for e in p.events[since:]])
        self.assertEqual((sight["reason"], sight["source"], sight["severity"]), ("TOO_DARK", "rear", "warning"), sight)
        self.assertIsNotNone(p.event(since, "DOCKED", 120), [e["type"] for e in p.events[since:]])
        self.assertEqual(len([e for e in p.events[since:] if e["type"] == "REVERSING_WITHOUT_SIGHT"]), 1)
