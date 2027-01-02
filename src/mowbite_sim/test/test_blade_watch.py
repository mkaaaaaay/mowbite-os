"""The blade and the drive while the mower mows: the whole stack of sim.launch.py with the blade allowed, on the lawn of
test_rtk_wrong.py. A blade that falls well below its usual speed (dense grass, flag blade_rpm) slows the mower until it
runs freely again. A mower that got outside of the lawn drives back by itself with the blade off, and mows on inside.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_blade_watch.py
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
from rcl_interfaces.msg import Log
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import LATCHED, ROSOUT, SimProbe, follower_param, outside, sim_description, sim_files  # noqa: E402

WORK = tempfile.mkdtemp(prefix="mowbite_blade_watch_")
STATE, FLAGS, RX, _ = sim_files(WORK)
CONFIG = os.path.join(WORK, "blade_watch.yaml")

LEFT, RIGHT = -0.41, 13.59
SOUTH, NORTH = -0.11, 1.49
LAWN = [(LEFT, SOUTH), (RIGHT, SOUTH), (RIGHT, NORTH), (LEFT, NORTH)]
GARDEN = {
    "frame": "utm",
    "areas": [{"id": "lawn", "properties": {"type": "mow", "name": "Lawn", "outline_count": 1},
               "outline": [{"x": x, "y": y} for x, y in LAWN]}],
    "docking_stations": [],
}

with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n    allow_blade: true\n"
            # The blade of test_04 runs down for longer than follower_timeout.
            "    blade_stop_time: 8.0\n"
            "mowbite_logic:\n  ros__parameters:\n    mow_with_blade: true\n    gps_wait_time: 2.0\n"
            # The antenna of fake_tron, as in sim.yaml, which this file replaces.
            "    geometry:\n      antenna_x: 0.098\n      antenna_y: 0.0\n"
            # From a lane 0.25 m inside the blade goes off 0.50 m beside it, where the follower would end the path.
            "mowbite_follower:\n  ros__parameters:\n    max_cross_track: 0.7\n")


def generate_test_description():
    return sim_description(WORK, 18913, extra_config=CONFIG)


class Probe(SimProbe):
    def __init__(self):
        super().__init__("blade_watch_probe", state=STATE, flags=FLAGS, log=RX)
        self.status = None
        self.pose = None
        self.robot = None
        self.node.create_subscription(MapStatus, "map/status", self._set("status"), LATCHED)
        self.node.create_subscription(RobotPose, "localization/pose", self._set("pose"), 10)
        self.node.create_subscription(RobotState, "bridge/robot_state", self._set("robot"), 10)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.node.create_subscription(Log, "/rosout", self._log, ROSOUT)
        self.action_pub = self.node.create_publisher(String, "bridge/action", 10)
        self.replace_map = self.node.create_client(ReplaceMap, "map/replace")
        self.set_pose = self.node.create_client(SetPose, "localization/set_pose")
        self.start()
        self.spawn(self._record)


class TestBladeWatch(unittest.TestCase):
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

    def on_a_lane(self, edge=False, room=3.0):
        """Where the mower mows along a lane at speed, with at least room m of it left; edge: next to a long edge."""
        def lane():
            t = self.probe.truth()
            if not t or t["cutter"] == 0 or t["linear"] < 0.2 or abs(math.sin(t["yaw"])) > 0.05:
                return None
            if edge and min(t["y"] - SOUTH, NORTH - t["y"]) > 0.25:
                return None
            left = RIGHT - t["x"] if math.cos(t["yaw"]) > 0 else t["x"] - LEFT
            return t if left > room else None
        at = self.probe.wait(lane, 180)
        self.assertIsNotNone(at, self.probe.truth())
        return at

    def slides_off_the_lawn(self):
        """In dense grass at the edge of a slope the ground turns the mower out, and it slides, ever faster until the
        blade is off: more than it can steer against with max_angular, from any lane within 0.25 m of the edge (at 4
        rad/m and 0.07 m/s it holds 0.29 m off its path)."""
        p = self.probe
        # The usual speed of the blade is known 5 s after it went on.
        self.on_a_lane()
        time.sleep(6.0)
        self.on_a_lane(edge=True, room=8.0)
        since = len(p.logs)
        p.flags(blade_rpm=2200)
        self.assertTrue(p.logged("slower in dense grass", 5, since), "it did not notice the blade")
        self.assertTrue(p.wait(lambda: p.truth()["linear"] < 0.32, 5), p.truth())
        at = p.truth()
        side = -1 if at["y"] < (SOUTH + NORTH) / 2 else 1
        drift = side * math.copysign(4.0, math.cos(at["yaw"]))
        for slide in (0.07, 0.09, 0.11, 0.13):
            p.flags(blade_rpm=2200, slide=[0.0, side * slide], yaw_drift=drift)
            if p.wait(lambda: p.truth()["cutter"] == 0, 5):
                break
        print(f"from {at['y']:.2f} with {slide} m/s to {p.truth()['y']:.2f}", flush=True)
        self.assertEqual(p.truth()["cutter"], 0, ("the blade stayed on outside", p.truth()))
        self.assertGreater(self.out(), 0.2)

    def out(self):
        t = self.probe.truth()
        return outside([LAWN], t["x"], t["y"])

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

    def test_03_dense_grass_slows_the_mower_until_the_blade_runs_freely(self):
        p = self.probe
        slow = float(follower_param("speed_slow"))
        # The usual speed of the blade is known by now.
        time.sleep(6.0)
        self.on_a_lane()
        self.addCleanup(p.flags)
        since = len(p.logs)
        p.flags(blade_rpm=2200)
        self.assertTrue(p.logged("slower in dense grass", 5, since), "it did not notice the blade")
        time.sleep(1.5)
        speeds = []
        end = time.monotonic() + 4.0
        while time.monotonic() < end:
            speeds.append(p.truth()["linear"])
            time.sleep(0.2)
        self.assertLess(max(speeds), slow + 0.03, speeds)
        self.assertGreater(max(speeds), 0.1, speeds)
        self.assertGreater(p.truth()["cutter"], 0)
        self.assertEqual(p.robot.current_state, "MOWING")
        p.flags()
        self.assertTrue(p.logged("at full speed again", 8, since), "it stayed slow")
        self.assertTrue(p.wait(lambda: p.truth()["linear"] > slow + 0.05, 60), (p.truth(), slow))

    def test_04_soon_back_inside_it_waits_for_the_blade_to_stop_and_mows_on(self):
        p = self.probe
        since = len(p.events)
        self.addCleanup(p.flags)
        self.slides_off_the_lawn()
        p.flags(blade_turns=1)
        self.assertTrue(p.wait(lambda: self.out() < 0.2 and abs(p.truth()["linear"]) < 0.02, 8), p.truth())
        # Longer than follower_timeout.
        time.sleep(2.7)
        self.assertEqual(p.robot.current_state, "MOWING")
        self.assertLess(abs(p.truth()["linear"]), 0.02, "it drove on before the blade stood")
        p.flags()
        self.assertTrue(p.wait(lambda: p.truth()["cutter"] > 0 and p.truth()["linear"] > 0.1, 30),
                        [e["type"] for e in p.events[since:]])
        self.assertEqual([e for e in p.events[since:] if e["type"] == "STATE" and e.get("state") == "PAUSED"], [])

    def test_05_outside_of_the_lawn_it_drives_back_without_the_blade(self):
        p = self.probe
        since = len(p.events)
        self.addCleanup(p.flags)
        self.slides_off_the_lawn()
        p.flags()
        track = []

        def mows_again():
            t = p.truth()
            track.append((time.monotonic(), outside([LAWN], t["x"], t["y"]), t["cutter"], t["y"], t["linear"]))
            return t["cutter"] > 0 and track[-1][1] <= 0.12 and t["linear"] > 0.1
        self.assertTrue(p.wait(mows_again, 90), ([e["type"] for e in p.events[since:]], track[-20:]))
        # Off within a second, and no turn of it outside until the mower is back.
        late = [t for t in track if t[0] > track[0][0] + 1.0 and t[1] > 0.28 and t[2] > 0]
        self.assertEqual(late, [])
        waits = [e for e in p.events[since:] if e["type"] == "STATE" and e.get("resume") == "user"]
        self.assertEqual(waits, [])
        self.assertEqual(p.robot.current_state, "MOWING")
        print(f"back inside after {track[-1][0] - track[0][0]:.1f} s, at most {max(t[1] for t in track):.2f} m outside",
              flush=True)
