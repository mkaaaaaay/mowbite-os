"""The standby of the platform (hw/standby_request) in the whole stack of sim.launch.py on a private mosquitto: an open
app keeps the mower awake, without one its cameras rest after standby_wait, and it drives off the station and on from a
pause only once they see again; a platform that does not wake is refused with STANDBY. fake_obstacles stands for the
camera that rests.

Run in a sourced workspace with mosquitto installed: launch_test /ws/src/mowbite_sim/test/test_standby.py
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

import launch
import launch_testing.actions
import rclpy
from launch.actions import TimerAction
from mowbite_msgs.msg import HardwareStatus, MapStatus, MqttPublish, Obstacles, RobotPose, RobotState
from mowbite_msgs.srv import ReplaceMap
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import (LATCHED, MqttBroker, SimProbe, mosquitto, sim_files, sim_program, sim_stack,  # noqa: E402
                        stop_process)

WORK = tempfile.mkdtemp(prefix="mowbite_standby_")
STATE, FLAGS, RX, _ = sim_files(WORK)
CONFIG = os.path.join(WORK, "standby.yaml")
MQTT_PORT = 18914
WAIT = 20.0
# How long the camera needs to see again, and how long the logic wants the sight before it drives (kBlindClear).
WAKE = 3.0
CLEAR = 3.0
# kWakeMost of the logic.
WAKE_MOST = 15.0

# The yard and the station of test_going_home.py.
YARD = [(-0.5, -2.0), (4.0, -2.0), (4.0, 2.0), (-0.5, 2.0)]
PATCH = [(0.8, -1.5), (3.6, -1.5), (3.6, 1.5), (0.8, 1.5)]
DOCKED = [-1.0, 0.0, 0.0]
GARDEN = {"frame": "utm", "areas": [{"id": "yard", "properties": {"type": "nav", "name": "Yard"},
                                     "outline": [{"x": x, "y": y} for x, y in YARD]},
                                    {"id": "patch", "properties": {"type": "mow", "name": "Patch", "outline_count": 1},
                                     "outline": [{"x": x, "y": y} for x, y in PATCH]}],
          "docking_stations": [{"id": "dock", "position": {"x": -1.0, "y": 0.0}, "heading": math.pi}]}

with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n    allow_blade: true\n"
            "    obstacle_sources: [\"stereo\"]\n    obstacle_mode_max: 2\n    standby: true\n"
            "mowbite_logic:\n  ros__parameters:\n    dock_guide: none\n    gps_wait_time: 2.0\n"
            f"    standby_wait: {WAIT}\n"
            # The antenna of fake_tron, as in sim.yaml, which this file replaces.
            "    geometry:\n      antenna_x: 0.098\n      antenna_y: 0.0\n"
            "fake_tron:\n  ros__parameters:\n    dock: [-1.0, 0.0, 180.0]\n    dock_contact_x: -0.10\n")


def generate_test_description():
    return launch.LaunchDescription([mosquitto(WORK, MQTT_PORT),
                                     TimerAction(period=1.0, actions=[
                                         sim_stack(WORK, MQTT_PORT, extra_config=CONFIG,
                                                   settings={"standby": 1, "obstacle_mode": 2})]),
                                     launch_testing.actions.ReadyToTest()]), {}


class Probe(SimProbe):
    truth_tries = 5

    def __init__(self):
        super().__init__("standby_probe", state=STATE, flags=FLAGS, log=RX)
        self.status = self.pose = self.robot = self.hw = self.seen = None
        # (monotonic, value) of hw/standby_request and hw/standby.
        self.requests, self.rests = [], []
        request_qos = QoSProfile(depth=10, durability=DurabilityPolicy.VOLATILE,
                                 reliability=ReliabilityPolicy.RELIABLE)
        self.node.create_subscription(MapStatus, "map/status", self._set("status"), LATCHED)
        self.node.create_subscription(String, "map/json", self._map, LATCHED)
        self.node.create_subscription(RobotPose, "localization/pose", self._set("pose"), 10)
        self.node.create_subscription(RobotState, "bridge/robot_state", self._set("robot"), 10)
        self.node.create_subscription(HardwareStatus, "hw/status", self._set("hw"), 10)
        self.node.create_subscription(Obstacles, "hw/obstacles", self._set("seen"), 10)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.node.create_subscription(Bool, "hw/standby_request", self._keep("requests"), request_qos)
        self.node.create_subscription(Bool, "hw/standby", self._keep("rests"), LATCHED)
        self.replace_map = self.node.create_client(ReplaceMap, "map/replace")
        self.start()

    def _keep(self, name):
        def keep(msg):
            with self.lock:
                getattr(self, name).append((time.monotonic(), msg.data))
        return keep

    def asked(self):
        return bool(self.requests) and self.requests[-1][1]

    def resting(self):
        return bool(self.rests) and self.rests[-1][1]


class TestStandby(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.start_camera()
        cls.probe = Probe()
        cls.probe.flags()
        cls.broker = MqttBroker("standby_test", MQTT_PORT)

    @classmethod
    def start_camera(cls):
        cls.camera = subprocess.Popen([sim_program("fake_obstacles"), "--ros-args", "-p", f"state:={STATE}",
                                       "-p", f"flags:={FLAGS}", "-p", "standby:=true", "-p", f"standby_wake:={WAKE}"])

    @classmethod
    def tearDownClass(cls):
        stop_process(cls.camera)
        cls.broker.stop()
        cls.probe.stop()
        rclpy.shutdown()
        shutil.rmtree(WORK, ignore_errors=True)

    def standby(self):
        return json.loads(self.broker.latest("robot_state/json"))["standby"]

    def goes_to_rest(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.resting() and p.seen.reason == Obstacles.REASON_STANDBY, WAIT + 15),
                        (p.requests[-3:], p.rests, p.seen))
        self.assertTrue(p.wait(lambda: self.standby() == "resting", 3), self.standby())

    def wakes_for(self, method, standing, driving):
        """The command is taken at once; the mower stays standing until the camera saw for CLEAR s, then drives."""
        p = self.probe
        since, sent = len(p.events), time.monotonic()
        answer = self.broker.rpc(method, rid=method)
        self.assertIs(answer["result"].get("waking"), True, answer)
        self.assertTrue(p.wait(lambda: not p.asked(), 1), p.requests[-3:])
        self.assertTrue(p.wait(lambda: p.robot.standby == "waking" and p.robot.waking_for == method, 0.5), p.robot)
        self.assertEqual(p.robot.starting, standing == "IDLE")
        self.assertEqual(p.robot.current_state, standing)
        place = p.truth()
        while p.resting():
            self.assertLess(time.monotonic() - sent, WAKE + 5)
            self.assertEqual(p.robot.current_state, standing)
            time.sleep(0.05)
        awake = p.rests[-1][0]
        now = p.truth()
        self.assertLess(math.hypot(now["x"] - place["x"], now["y"] - place["y"]), 0.02, (place, now))
        self.assertTrue(p.wait(lambda: p.robot.current_state == driving, CLEAR + 5), p.events[since:])
        self.assertGreater(time.monotonic() - awake, CLEAR - 0.5)
        self.assertEqual((self.standby(), p.robot.waking_for), ("awake", ""))
        return since

    def test_01_an_open_app_keeps_it_awake(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.status is not None and p.status.datum_state != MapStatus.DATUM_UNKNOWN, 30),
                        "the map never learnt the datum")
        request = ReplaceMap.Request()
        request.map = json.dumps(GARDEN)
        self.assertTrue(p.call(p.replace_map, request).success)
        self.assertTrue(p.wait(lambda: p.map and p.map["docking_stations"], 10), "the map did not come")
        self.assertTrue(p.wait(lambda: p.pose and p.pose.position_accuracy < 0.03, 40), "no RTK position")
        p.flags(place=DOCKED)
        self.assertTrue(p.wait(lambda: p.hw and p.hw.dock_contact, 10), "no contact on the station")
        self.assertTrue(p.wait(lambda: p.pose and p.pose.position_accuracy_at_heading <= 0.03
                               and abs(p.pose.x + 1.0) < 0.05, 30), "no RTK position there")
        p.flags()
        info = self.broker.rpc("system.info", rid="info")["result"]
        self.assertIs(info["standby"], True, info)
        self.assertTrue(p.wait(lambda: p.seen and p.seen.sight, 10), p.seen)
        until = time.monotonic() + 2 * WAIT
        self.broker.rpc("rpc.ping", rid="ping")
        since = len(p.requests)
        while time.monotonic() < until:
            self.assertEqual(self.broker.rpc("rpc.ping", rid="ping")["result"], "pong")
            time.sleep(WAIT / 4)
        asked = [value for _, value in p.requests[since:]]
        self.assertFalse(any(asked), "it rests although an app is open")
        # Once a second.
        self.assertTrue(2 * WAIT - 8 <= len(asked) <= 2 * WAIT + 8, len(asked))

    def test_02_it_rests_and_wakes_for_a_start(self):
        p = self.probe
        events = len(p.events)
        self.goes_to_rest()
        self.assertEqual(p.robot.current_state, "IDLE")
        # What only reads does not wake it.
        self.broker.rpc("system.info", rid="info")
        self.broker.rpc("mowing.plan", rid="plan")
        time.sleep(2)
        self.assertTrue(p.asked() and p.resting())
        since = self.wakes_for("mowing.start", "IDLE", "UNDOCKING")
        self.assertIsNotNone(p.event(since, "STATE", 60, state="MOWING"), p.events[since:])
        self.assertTrue(p.wait(lambda: p.truth()["x"] > 0.8 and p.hw.blade_on, 90), (p.truth(), p.hw))
        self.assertIsNone(p.event(events, "OBSTACLE_SIGHT", 0.1, ok=False), "a rest is no loss of sight")

    def test_03_mowing_never_rests_a_pause_does(self):
        p = self.probe
        since = len(p.requests)
        time.sleep(WAIT + 5)
        self.assertEqual(p.robot.current_state, "MOWING")
        self.assertFalse(any(value for _, value in p.requests[since:]))
        self.assertIn("result", self.broker.rpc("mowing.pause", rid="pause"))
        self.assertTrue(p.wait(lambda: p.robot.current_state == "PAUSED" and p.hw.wheels_at_rest, 10), p.robot)
        self.goes_to_rest()
        self.wakes_for("mowing.continue", "PAUSED", "MOWING")
        self.assertTrue(p.wait(lambda: p.hw.blade_on and not p.hw.wheels_at_rest, 30), p.hw)

    def test_04_a_platform_that_does_not_wake(self):
        p = self.probe
        self.addCleanup(p.flags)
        self.assertIn("result", self.broker.rpc("mowing.pause", rid="pause"))
        self.assertTrue(p.wait(lambda: p.robot.current_state == "PAUSED" and p.hw.wheels_at_rest, 10), p.robot)
        self.goes_to_rest()
        p.flags(standby_stuck=True)
        since = len(p.events)
        self.assertIn("result", self.broker.rpc("mowing.continue", rid="on"))
        refused = p.event(since, "MOWING_REFUSED", WAKE_MOST + 5)
        self.assertEqual(refused and refused["reason"], "STANDBY", p.events[since:])
        self.assertEqual(p.robot.current_state, "PAUSED")
        self.assertTrue(p.hw.wheels_at_rest and not p.hw.blade_on, p.hw)
        answer = self.broker.rpc("mowing.continue", rid="again")
        self.assertEqual(answer["error"]["data"]["reason"], "STANDBY", answer)
        p.flags()
        self.assertTrue(p.wait(lambda: not p.resting(), WAKE + 5), p.rests)
        self.assertTrue(p.wait(lambda: self.standby() == "awake", 10), self.standby())
        self.assertIn("result", self.broker.rpc("mowing.continue", rid="third"))
        self.assertTrue(p.wait(lambda: p.robot.current_state == "MOWING", 20), p.robot)

    def test_05_stop_ends_a_start_that_waits(self):
        p = self.probe
        self.addCleanup(p.flags)
        self.assertIn("result", self.broker.rpc("mowing.pause", rid="pause"))
        self.assertTrue(p.wait(lambda: p.robot.current_state == "PAUSED" and p.hw.wheels_at_rest, 10), p.robot)
        self.goes_to_rest()
        self.assertIs(self.broker.rpc("mowing.continue", rid="on")["result"].get("waking"), True)
        p.flags(stop=1)
        self.assertTrue(p.wait(lambda: p.robot.emergency and p.robot.waking_for == "", 2), p.robot)
        p.flags()
        for i in range(10):
            if "result" in self.broker.rpc("emergency.reset", rid=f"reset{i}"):
                break
            time.sleep(0.5)
        self.assertTrue(p.wait(lambda: not p.robot.emergency, 5), p.robot)
        # Awake and released it still stands.
        self.assertTrue(p.wait(lambda: self.standby() == "awake", WAKE_MOST), self.standby())
        time.sleep(CLEAR + 2)
        self.assertEqual(p.robot.current_state, "PAUSED")
        self.assertTrue(p.hw.wheels_at_rest and not p.hw.blade_on, p.hw)
        self.assertIn("result", self.broker.rpc("mowing.continue", rid="then"))
        self.assertTrue(p.wait(lambda: p.robot.current_state == "MOWING", 20), p.robot)

    def test_06_a_camera_process_that_dies_while_it_rests(self):
        p = self.probe
        self.assertIn("result", self.broker.rpc("mowing.pause", rid="pause"))
        self.assertTrue(p.wait(lambda: p.robot.current_state == "PAUSED" and p.hw.wheels_at_rest, 10), p.robot)
        self.goes_to_rest()
        stop_process(self.camera, signal.SIGKILL)
        sent = time.monotonic()
        answer = self.broker.rpc("mowing.continue", rid="blind")
        self.assertIs(answer["result"].get("waking"), True, answer)
        # Without sight, slowly, as with any camera that fails.
        self.assertTrue(p.wait(lambda: p.robot.current_state == "MOWING", WAKE_MOST + 10), p.events[-5:])
        self.assertGreater(time.monotonic() - sent, WAKE_MOST - 2)
        self.start_camera()
        self.assertTrue(p.wait(lambda: p.seen and p.seen.sight, 10), p.seen)
