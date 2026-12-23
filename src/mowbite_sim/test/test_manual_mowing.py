"""MANUAL_MOWING of a Tron in the simulation: the whole stack of sim.launch.py on the lawn with a map and an RTK
position. The blade turns only on the token of manual_mowing.blade_on: it goes off without manual_mowing.alive for
2 s, without teleop other than zero for 30 s, in an emergency (and stays off after the reset), and it does not start
on the docking station; a second blade_on is refused. teleop drives in it, backwards at most 0.12 m/s while the blade
may turn.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_manual_mowing.py
"""
import json
import math
import os
import shutil
import sys
import tempfile
import threading
import time
import unittest

import rclpy
from geometry_msgs.msg import Twist
from mowbite_msgs.msg import HardwareStatus, MapStatus, MqttPublish, RobotPose, RobotState, RpcError, RpcRequest
from mowbite_msgs.msg import RpcResponse
from mowbite_msgs.srv import ReplaceMap
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import LATCHED, SimProbe, sim_description, sim_files  # noqa: E402

WORK = tempfile.mkdtemp(prefix="mowbite_manual_mowing_")
STATE, FLAGS, RX, DATA = sim_files(WORK)
CONFIG = os.path.join(WORK, "manual_mowing.yaml")

# The yard and the station of test_dock.py.
YARD = [(-0.5, -2.0), (4.0, -2.0), (4.0, 2.0), (-0.5, 2.0)]
PATCH = [(0.8, -1.5), (3.6, -1.5), (3.6, 1.5), (0.8, 1.5)]
DOCKED = [-1.0, 0.0, 0.0]
LAWN = [2.0, 0.0, 0.0]
GARDEN = {"frame": "utm", "areas": [{"id": "yard", "properties": {"type": "nav", "name": "Yard"},
                     "outline": [{"x": x, "y": y} for x, y in YARD]},
                    {"id": "patch", "properties": {"type": "mow", "name": "Patch", "outline_count": 1},
                     "outline": [{"x": x, "y": y} for x, y in PATCH]}],
          "docking_stations": [{"id": "dock", "position": {"x": -1.0, "y": 0.0}, "heading": math.pi}]}

with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n    allow_blade: true\n"
            # The antenna of fake_tron, as in sim.yaml, which this file replaces.
            "mowbite_logic:\n  ros__parameters:\n    mow_with_blade: true\n    manual_mowing: true\n"
            "    dock_guide: none\n    geometry:\n      antenna_x: 0.098\n      antenna_y: 0.0\n"
            # The station of sim.yaml.
            "fake_tron:\n  ros__parameters:\n    dock: [-1.0, 0.0, 180.0]\n    dock_contact_x: -0.10\n")


def generate_test_description():
    return sim_description(WORK, 18873, extra_config=CONFIG)


class Probe(SimProbe):
    truth_tries = 5

    def __init__(self):
        super().__init__("manual_mowing_probe", state=STATE, flags=FLAGS, log=RX)
        self.status = None
        self.pose = None
        self.robot = None
        self.hw = None
        self.cmds = []
        self.node.create_subscription(MapStatus, "map/status", self._set("status"), LATCHED)
        self.node.create_subscription(String, "map/json", self._map, LATCHED)
        self.node.create_subscription(RobotPose, "localization/pose", self._set("pose"), 10)
        self.node.create_subscription(RobotState, "bridge/robot_state", self._set("robot"), 10)
        self.node.create_subscription(HardwareStatus, "hw/status", self._set("hw"), 10)
        self.node.create_subscription(Twist, "hw/cmd_vel", self._cmd, 50)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.node.create_subscription(RpcResponse, "bridge/rpc/response", self._response, 10)
        self.node.create_subscription(RpcError, "bridge/rpc/error", self._error, 10)
        self.action_pub = self.node.create_publisher(String, "bridge/action", 10)
        self.rpc_pub = self.node.create_publisher(RpcRequest, "bridge/rpc/request", 10)
        self.teleop_pub = self.node.create_publisher(Twist, "bridge/teleop", 10)
        self.replace_map = self.node.create_client(ReplaceMap, "map/replace")
        self.start()

    def _cmd(self, msg):
        with self.lock:
            self.cmds.append((time.monotonic(), msg.linear.x, self.hw is not None and self.hw.blade_on))

    def command(self, method, params=None):
        """The result of a command, or its error as {"error": ...}."""
        return self.rpc(method, {"client": "app", **(params or {})}) or {"error": {"message": "no answer"}}

    def reason(self, answer):
        return ((answer.get("error") or {}).get("data") or {}).get("reason")

    def blade(self, on, timeout=5.0):
        return self.wait(lambda: self.hw is not None and self.hw.blade_on == on, timeout)

    def teleop(self, linear, angular, seconds, period=0.1):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            msg = Twist()
            msg.linear.x = linear
            msg.angular.z = angular
            self.teleop_pub.publish(msg)
            time.sleep(period)

    def reset(self):
        for _ in range(5):
            self.act("emergency.reset")
            if self.wait(lambda: self.hw is not None and not self.hw.emergency, 3):
                return True
        return False


class Alive:
    """Sends manual_mowing.alive with the token every 0.5 s, like the app, until stopped."""

    def __init__(self, probe, token):
        self.probe = probe
        self.token = token
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while self.running:
            self.probe._send("manual_mowing.alive", {"client": "app", "token": self.token}, None, None)
            time.sleep(0.5)

    def stop(self):
        self.running = False
        self.thread.join()


class TestManualMowing(unittest.TestCase):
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

    def blade_on(self):
        p = self.probe
        answer = p.command("manual_mowing.blade_on")
        self.assertIn("result", answer, answer)
        self.assertTrue(p.blade(True), p.hw)
        return answer["result"]

    def test_01_on_the_lawn_in_manual_mowing(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.status is not None and p.status.datum_state != MapStatus.DATUM_UNKNOWN, 30),
                        "the map never learnt the datum")
        request = ReplaceMap.Request()
        request.map = json.dumps(GARDEN)
        self.assertTrue(p.call(p.replace_map, request).success)
        self.assertTrue(p.wait(lambda: p.map and p.map["docking_stations"], 10), "the map did not come")
        p.flags(place=LAWN)
        p.flags()
        self.assertTrue(p.wait(lambda: p.pose and p.pose.position_accuracy < 0.03, 40), "no RTK position")
        self.assertTrue(p.wait(lambda: p.hw and not p.hw.emergency and not p.hw.dock_contact, 20), p.hw)
        answer = p.command("manual_mowing.start")
        self.assertEqual((answer.get("result") or {}).get("state"), "MANUAL_MOWING", answer)
        self.assertTrue(p.wait(lambda: p.robot and p.robot.current_state == "MANUAL_MOWING", 5), p.robot)
        self.assertFalse(p.hw.blade_on)

    def test_02_the_blade_goes_off_two_seconds_after_the_last_alive(self):
        p = self.probe
        result = self.blade_on()
        self.assertEqual(len(result["token"]), 32, result)
        self.assertAlmostEqual(result["lease_s"], 2.0)
        self.assertAlmostEqual(result["max_reverse"], 0.12, places=3)
        alive = Alive(p, result["token"])
        since = len(p.events)
        time.sleep(4.0)
        self.assertTrue(p.hw.blade_on, "the blade went off while alive came")
        alive.stop()
        stopped = time.monotonic()
        self.assertTrue(p.blade(False, 4.0), p.hw)
        self.assertLess(time.monotonic() - stopped, 3.0)
        event = p.event(since, "MANUAL_BLADE_OFF", 3)
        self.assertEqual((event or {}).get("reason"), "ALIVE_TIMEOUT", p.events[since:])
        self.assertEqual(p.reason(p.command("manual_mowing.alive", {"token": result["token"]})),
                         "BLADE_TOKEN_EXPIRED")
        time.sleep(1.0)
        self.assertFalse(p.hw.blade_on)

    def test_03_a_second_blade_on_is_refused(self):
        p = self.probe
        result = self.blade_on()
        alive = Alive(p, result["token"])
        try:
            self.assertEqual(p.reason(p.command("manual_mowing.blade_on")), "BLADE_HELD")
            self.assertTrue(p.hw.blade_on)
        finally:
            alive.stop()
        self.assertIn("result", p.command("manual_mowing.blade_off"))
        self.assertTrue(p.blade(False), p.hw)

    def test_04_teleop_reverses_slowly_with_the_blade(self):
        p = self.probe
        result = self.blade_on()
        alive = Alive(p, result["token"])
        try:
            with p.lock:
                p.cmds.clear()
            p.teleop(0.0, 0.0, 0.3)
            p.teleop(-0.3, 0.0, 1.5)
            p.teleop(0.3, 0.0, 1.5)
            p.teleop(0.0, 0.0, 0.3)
            with p.lock:
                cmds = list(p.cmds)
            back = [linear for _, linear, _ in cmds if linear < 0]
            ahead = [linear for _, linear, _ in cmds if linear > 0]
            self.assertTrue(back and ahead, cmds)
            self.assertGreaterEqual(min(back), -0.1201, back)
            self.assertGreater(max(ahead), 0.25, ahead)
            self.assertTrue(p.hw.blade_on)
        finally:
            alive.stop()
        p.command("manual_mowing.blade_off")
        self.assertTrue(p.blade(False), p.hw)

    def test_05_thirty_seconds_without_driving_end_the_blade(self):
        p = self.probe
        result = self.blade_on()
        alive = Alive(p, result["token"])
        since = len(p.events)
        try:
            p.teleop(0.0, 0.0, 0.3)
            p.teleop(0.0, 0.2, 1.0)
            p.teleop(0.0, 0.0, 0.3)
            started = time.monotonic()
            self.assertTrue(p.blade(False, 40.0), p.hw)
            self.assertGreater(time.monotonic() - started, 27.0)
        finally:
            alive.stop()
        event = p.event(since, "MANUAL_BLADE_OFF", 3)
        self.assertEqual((event or {}).get("reason"), "IDLE_TIMEOUT", p.events[since:])

    def test_06_an_emergency_ends_the_blade_for_good(self):
        p = self.probe
        result = self.blade_on()
        alive = Alive(p, result["token"])
        since = len(p.events)
        try:
            p.flags(stop=True)
            self.assertTrue(p.blade(False, 3.0), p.hw)
            p.flags()
            self.assertTrue(p.reset(), p.hw)
            time.sleep(2.0)
            self.assertFalse(p.hw.blade_on)
        finally:
            alive.stop()
        event = p.event(since, "MANUAL_BLADE_OFF", 3)
        self.assertEqual((event or {}).get("reason"), "EMERGENCY", p.events[since:])
        self.assertEqual(p.reason(p.command("manual_mowing.alive", {"token": result["token"]})),
                         "BLADE_TOKEN_EXPIRED")
        self.assertEqual(p.robot.current_state, "MANUAL_MOWING")

    def test_07_on_the_station_the_blade_stays_off(self):
        p = self.probe
        p.flags(place=DOCKED)
        self.assertTrue(p.wait(lambda: p.hw and p.hw.dock_contact, 10), "no contact on the station")
        p.flags()
        answer = p.command("manual_mowing.blade_on")
        self.assertEqual(p.reason(answer), "BLADE_NOT_ALLOWED", answer)
        self.assertEqual(answer["error"]["data"].get("cause"), "dock_contact", answer)
        time.sleep(1.0)
        self.assertFalse(p.hw.blade_on)

    def test_08_stop_leaves_for_idle(self):
        p = self.probe
        answer = p.command("manual_mowing.stop")
        self.assertEqual((answer.get("result") or {}).get("state"), "IDLE", answer)
        self.assertTrue(p.wait(lambda: p.robot and p.robot.current_state == "IDLE", 5), p.robot)
        self.assertEqual(p.reason(p.command("manual_mowing.blade_on")), "NOT_MANUAL")
        self.assertFalse(p.hw.blade_on)
