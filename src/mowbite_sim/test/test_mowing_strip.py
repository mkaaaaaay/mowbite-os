"""A strip in the simulation: an area too narrow to turn in (planner drive "strip"), a yard to drive in before it. The
simulated Tron watches behind it (obstacle_watch_sources rear, obstacle_mode stop). Each track is mowed forwards and
backed out along it with the blade off; a person behind holds the mower, and once the watch sees no more it stands
until it sees again. The job completes.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_mowing_strip.py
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
from mowbite_msgs.msg import HardwareStatus, MapStatus, MqttPublish, ObstacleStatus, RobotPose, RobotState
from mowbite_msgs.srv import ReplaceMap, SetPose
from std_msgs.msg import Empty, String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import (LATCHED, SimProbe, sim_description, sim_files, sim_program, stop_process,  # noqa: E402
                        write_json)

WORK = tempfile.mkdtemp(prefix="mowbite_mowing_strip_")
STATE, FLAGS, RX, DATA = sim_files(WORK)
REAR_FLAGS = os.path.join(WORK, "rear_flags.json")
SCENE = os.path.join(WORK, "scene.json")
CONFIG = os.path.join(WORK, "mowing_strip.yaml")

# The yard around the mower at (0, 0) gives room to turn at the strip's west end; the strip (0.9 m, the Tron 0.47 m
# wide needs 1.24 m to turn on the spot) runs 3 m east from it.
YARD = [(-3.0, -2.5), (1.0, -2.5), (1.0, 2.5), (-3.0, 2.5)]
STRIP = [(1.0, -0.45), (4.0, -0.45), (4.0, 0.45), (1.0, 0.45)]
# m behind base_link a person stands in the stop zone behind (the back 0.12 m behind base_link).
BEHIND = 0.9

with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n    allow_blade: true\n"
            "    obstacle_sources: [\"stereo\"]\n    obstacle_watch_sources: [\"rear\"]\n    obstacle_mode_max: 2\n")


def generate_test_description():
    return sim_description(WORK, 18901, extra_config=CONFIG, settings={"obstacle_mode": 2})


def garden():
    return {"frame": "utm", "areas": [{"id": "yard", "properties": {"type": "nav", "name": "Yard"},
                       "outline": [{"x": x, "y": y} for x, y in YARD]},
                      {"id": "strip", "properties": {"type": "mow", "name": "Strip", "outline_count": 1,
                                                     "planner": {"drive": "strip"}},
                       "outline": [{"x": x, "y": y} for x, y in STRIP]}],
            "docking_stations": []}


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
        super().__init__("mowing_strip_probe", state=STATE, flags=FLAGS, log=RX)
        self.status = None
        self.pose = None
        self.robot = None
        self.hw = None
        self.obstacles = None
        self.asked = 0.0
        self.node.create_subscription(MapStatus, "map/status", self._set("status"), LATCHED)
        self.node.create_subscription(RobotPose, "localization/pose", self._set("pose"), 10)
        self.node.create_subscription(RobotState, "bridge/robot_state", self._set("robot"), 10)
        self.node.create_subscription(HardwareStatus, "hw/status", self._set("hw"), 10)
        self.node.create_subscription(ObstacleStatus, "obstacles/status", self._set("obstacles"), 10)
        self.node.create_subscription(Empty, "hw/rear_watch_request", self._request, 10)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.replace_map = self.node.create_client(ReplaceMap, "map/replace")
        self.set_pose = self.node.create_client(SetPose, "localization/set_pose")
        self.action_pub = self.node.create_publisher(String, "bridge/action", 10)
        self.start()

    def _request(self, _msg):
        self.asked = time.monotonic()

    def watching(self):
        """Whether the logic asked the watch within the last 2 s (it does while it backs up or waits to)."""
        return time.monotonic() - self.asked < 2.0

    def backing(self):
        """The simulated board's state while it drives backwards, else None."""
        state = self.truth()
        return state if state and state.get("linear", 0.0) < -0.03 else None


class TestMowingStrip(unittest.TestCase):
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
        cls.since = None

    @classmethod
    def tearDownClass(cls):
        for fake in (cls.stereo, cls.rear):
            if fake.poll() is None:
                stop_process(fake, signal.SIGINT)
        cls.probe.stop()
        rclpy.shutdown()
        shutil.rmtree(WORK, ignore_errors=True)

    def next_backing(self, timeout=240):
        """Waits for the mower to back up on a path of the plan; its state then."""
        p = self.probe
        self.assertTrue(p.wait(lambda: p.watching() and p.backing(), timeout),
                        [e["type"] for e in p.events[type(self).since:]])
        return p.backing()

    def test_1_the_track_is_backed_out_with_the_blade_off(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.status is not None and p.status.datum_state != MapStatus.DATUM_UNKNOWN, 30))
        request = ReplaceMap.Request()
        request.map = json.dumps(garden())
        answer = p.call(p.replace_map, request)
        self.assertTrue(answer.success, answer.message)
        self.assertTrue(p.wait(lambda: p.status.mowing_allowed, 10), "the map does not fit the datum")
        request = SetPose.Request()
        request.pose.orientation.w = 1.0
        p.call(p.set_pose, request)
        self.assertTrue(p.wait(lambda: p.pose is not None and p.pose.heading_valid
                               and p.pose.position_accuracy < 0.1, 30), "no good pose with a heading")
        self.assertTrue(p.wait(lambda: p.robot is not None and p.robot.rear_watch == "watching", 10), p.robot)
        since, _ = p.started(lambda: p.act("mowing.start"))
        type(self).since = since
        self.assertIsNotNone(p.event(since, "AREA", 60, area_id="strip"), [e["type"] for e in p.events[since:]])
        self.assertIsNotNone(p.event(since, "BLADES", 120, enabled=True), "the blade never ran")
        self.next_backing()
        self.assertIsNotNone(p.event(since, "BACKWARDS_START", 0.1, seconds=2), [e["type"] for e in p.events[since:]])
        self.assertFalse(p.hw.blade_on, "the blade runs backing up")
        state = p.truth()
        self.assertTrue(-0.45 < state["y"] < 0.45 and state["x"] > 0.9, state)
        self.assertIsNone(p.event(since, "AREA_SKIPPED", 0.1))

    def test_2_a_person_behind_holds_the_mower(self):
        p = self.probe
        state = self.next_backing()
        yaw = state["yaw"]
        place(person(state["x"] - BEHIND * math.cos(yaw), state["y"] - BEHIND * math.sin(yaw)))
        self.assertTrue(p.wait(lambda: p.obstacles is not None and any(
            t.confirmed and t.zone_behind == t.ZONE_STOP for t in p.obstacles.tracks), 30), "no stop behind")
        time.sleep(2.0)
        still, states = p.standing()
        self.assertTrue(still, states)
        self.assertFalse(p.hw.blade_on)
        place()
        self.assertTrue(p.wait(lambda: p.backing(), 60), "it did not go on backing up")

    def test_3_without_sight_behind_it_stands_until_it_sees(self):
        p = self.probe
        self.next_backing()
        events = len(p.events)
        write_json(REAR_FLAGS, {"obstacles_dark": True})
        try:
            self.assertTrue(p.wait(lambda: p.obstacles is not None and not p.obstacles.watch_sight, 10), "still sees")
            time.sleep(2.5)
            still, states = p.standing()
            self.assertTrue(still, states)
            self.assertIsNotNone(p.event(events, "WAITING_FOR_SIGHT", 30), [e["type"] for e in p.events[events:]])
        finally:
            write_json(REAR_FLAGS, {})
        self.assertTrue(p.wait(lambda: p.backing(), 60), "it did not go on once it saw again")

    def test_4_the_job_completes(self):
        p = self.probe
        since = type(self).since
        self.assertIsNotNone(p.event(since, "JOB_COMPLETE", 900), [e["type"] for e in p.events[since:]])
        self.assertIsNone(p.event(since, "AREA_SKIPPED", 0.1))
        state = p.truth()
        self.assertLess(state["x"], 2.0, state)


if __name__ == "__main__":
    unittest.main()
