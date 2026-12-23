"""The stop without a login (mowbite/stop, FP56 L4) in the whole stack of sim.launch.py on a private mosquitto: a stop
of a mower proven at rest on the station or on the lawn latches nothing and is answered at_rest; a pushed mower, one
whose start is on its way, one that mows, one on its way home, one whose blade ran down 0.2 s or 1.0 s ago and one
driven by remote control latch REMOTE_STOP, the answer stopped comes once hw/status shows it, the mower stands and the
blade is off. Each latch gives one REMOTE_STOP however many stops follow; only emergency.reset ends it.

Run in a sourced workspace with mosquitto installed: launch_test /ws/src/mowbite_sim/test/test_remote_stop.py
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

import launch
import launch_testing.actions
import rclpy
from geometry_msgs.msg import Twist
from launch.actions import TimerAction
from mowbite_msgs.msg import HardwareStatus, MapStatus, MqttPublish, RobotPose, RobotState
from mowbite_msgs.srv import ReplaceMap, SetBlade
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import LATCHED, MqttBroker, SimProbe, mosquitto, sim_files, sim_stack, wait_until  # noqa: E402

WORK = tempfile.mkdtemp(prefix="mowbite_remote_stop_")
STATE, FLAGS, RX, _ = sim_files(WORK)
CONFIG = os.path.join(WORK, "remote_stop.yaml")
MQTT_PORT = 18865
RESET = "emergency.reset"
REMOTE_STOP = HardwareStatus.REASON_REMOTE_STOP
# The answer stopped waits for hw/status; the app gives up after 2 s.
ANSWER_S = 2.0

# The yard and the station of test_going_home.py.
YARD = [(-0.5, -2.0), (4.0, -2.0), (4.0, 2.0), (-0.5, 2.0)]
PATCH = [(0.8, -1.5), (3.6, -1.5), (3.6, 1.5), (0.8, 1.5)]
DOCKED = [-1.0, 0.0, 0.0]
# A place on the patch, facing the station's way out.
LAWN = [2.0, 0.0, 0.0]
GARDEN = {"frame": "utm", "areas": [{"id": "yard", "properties": {"type": "nav", "name": "Yard"},
                     "outline": [{"x": x, "y": y} for x, y in YARD]},
                    {"id": "patch", "properties": {"type": "mow", "name": "Patch", "outline_count": 1},
                     "outline": [{"x": x, "y": y} for x, y in PATCH]}],
          "docking_stations": [{"id": "dock", "position": {"x": -1.0, "y": 0.0}, "heading": math.pi}]}

with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n    allow_blade: true\n"
            "mowbite_logic:\n  ros__parameters:\n    dock_guide: none\n    gps_wait_time: 2.0\n"
            # The antenna of fake_tron, as in sim.yaml, which this file replaces.
            "    geometry:\n      antenna_x: 0.098\n      antenna_y: 0.0\n"
            "fake_tron:\n  ros__parameters:\n    dock: [-1.0, 0.0, 180.0]\n    dock_contact_x: -0.10\n")


def generate_test_description():
    return launch.LaunchDescription([mosquitto(WORK, MQTT_PORT),
                                     TimerAction(period=1.0, actions=[sim_stack(WORK, MQTT_PORT,
                                                                                extra_config=CONFIG)]),
                                     launch_testing.actions.ReadyToTest()]), {}


class Probe(SimProbe):
    truth_tries = 5

    def __init__(self):
        super().__init__("remote_stop_probe", state=STATE, flags=FLAGS, log=RX)
        self.status = None
        self.pose = None
        self.robot = None
        self.hw = None
        self.node.create_subscription(MapStatus, "map/status", self._set("status"), LATCHED)
        self.node.create_subscription(String, "map/json", self._map, LATCHED)
        self.node.create_subscription(RobotPose, "localization/pose", self._set("pose"), 10)
        self.node.create_subscription(RobotState, "bridge/robot_state", self._set("robot"), 10)
        self.node.create_subscription(HardwareStatus, "hw/status", self._set("hw"), 10)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.action_pub = self.node.create_publisher(String, "bridge/action", 10)
        self.teleop_pub = self.node.create_publisher(Twist, "bridge/teleop", 10)
        self.replace_map = self.node.create_client(ReplaceMap, "map/replace")
        self.blade = self.node.create_client(SetBlade, "hw/blade")
        self.start()

    def at_rest(self):
        return (self.hw is not None and self.hw.wheels_at_rest and self.hw.blade_at_rest and not self.hw.emergency
                and self.robot is not None and self.robot.current_state == "IDLE" and not self.robot.current_sub_state)

    def reset(self):
        """emergency.reset as the app sends it, until hw/status shows no emergency."""
        for _ in range(5):
            self.act(RESET)
            if self.wait(lambda: self.hw is not None and not self.hw.emergency, 3):
                return True
        return False

    def teleop(self, linear, seconds):
        end = time.time() + seconds
        while time.time() < end:
            msg = Twist()
            msg.linear.x = float(linear)
            self.teleop_pub.publish(msg)
            time.sleep(0.1)


class TestRemoteStop(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.probe = Probe()
        cls.probe.flags()
        cls.broker = MqttBroker("remote_stop_test", MQTT_PORT)
        cls.count = 0

    @classmethod
    def tearDownClass(cls):
        cls.broker.stop()
        cls.probe.stop()
        rclpy.shutdown()
        shutil.rmtree(WORK, ignore_errors=True)

    def stop(self, client=None):
        """A stop as the app sends it: its answer (None without one in ANSWER_S) and the s until it came."""
        type(self).count += 1
        client = client or f"app-{self.count}"
        topic = f"mowbite/stop/response/{client}"
        start = len(self.broker.msgs)
        sent = time.monotonic()
        self.broker.client.publish("mowbite/stop", json.dumps({"client": client}), qos=1)
        answer = wait_until(lambda: next((json.loads(p) for top, p in self.broker.msgs[start:] if top == topic), None),
                            ANSWER_S, poll=0.01)
        return answer, time.monotonic() - sent

    def remote_stops(self, since):
        return self.broker.events("REMOTE_STOP", since)

    def assert_stopped(self, what):
        """A stop now latches REMOTE_STOP: answered stopped, one REMOTE_STOP, the mower stands, the blade is off;
        then emergency.reset ends it."""
        p = self.probe
        since = len(self.broker.msgs)
        answer, took = self.stop(f"stop-{self.count + 1}")
        self.assertIsNotNone(answer, f"{what}: no answer within {ANSWER_S} s")
        self.assertTrue(answer["stopped"], (what, answer))
        self.assertNotIn("at_rest", answer)
        self.assertTrue(p.hw.emergency and p.hw.emergency_reason & REMOTE_STOP, (what, p.hw))
        print(f"{what}: stopped after {took:.3f} s", flush=True)
        self.assertTrue(p.wait(lambda: not p.hw.blade_on, 1.0), f"{what}: blade still on")
        # It brakes from up to 0.55 m/s, then stands.
        before = p.truth()
        time.sleep(1.5)
        still, poses = p.standing()
        self.assertTrue(still, (what, poses))
        after = p.truth()
        print(f"{what}: {math.hypot(after['x'] - before['x'], after['y'] - before['y']):.3f} m after the answer",
              flush=True)
        self.assertTrue(self.broker.wait(lambda: len(self.remote_stops(since)) == 1, 2), what)
        # The client id is the key to the answers and stays out of the event.
        self.assertEqual(self.remote_stops(since)[0]["client"], "")
        self.assertTrue(p.reset(), f"{what}: no release")

    def test_01_on_the_station_at_rest(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.status is not None and p.status.datum_state != MapStatus.DATUM_UNKNOWN, 30),
                        "the map never learnt the datum")
        request = ReplaceMap.Request()
        request.map = json.dumps(GARDEN)
        self.assertTrue(p.call(p.replace_map, request).success)
        self.assertTrue(p.wait(lambda: p.map and p.map["docking_stations"], 10), "the map did not come")
        self.assertTrue(p.wait(lambda: p.pose and p.pose.position_accuracy < 0.03, 40), "no RTK position")
        since = len(p.events)
        p.flags(place=DOCKED)
        self.assertTrue(p.wait(lambda: p.hw and p.hw.dock_contact, 10), "no contact on the station")
        self.assertTrue(p.wait(lambda: p.pose and p.pose.position_accuracy_at_heading <= 0.03
                               and abs(p.pose.x + 1.0) < 0.05, 30), "no RTK position there")
        p.flags()
        self.assertIsNotNone(p.event(since, "DOCKED", 30), p.events[since:])
        self.assertTrue(p.wait(p.at_rest, 10), (p.hw, p.robot))
        since = len(self.broker.msgs)
        answer, took = self.stop()
        self.assertEqual(answer and {k: v for k, v in answer.items() if k != "t"}, {"stopped": False, "at_rest": True})
        self.assertGreater(answer["t"], 1.6e9)
        print(f"at rest on the station: answered after {took:.3f} s", flush=True)
        time.sleep(1.0)
        self.assertFalse(p.hw.emergency)
        self.assertEqual(self.remote_stops(since), [])

    def test_02_pushed_on_the_station(self):
        p = self.probe
        self.addCleanup(p.flags)
        p.flags(pushed=0.1)
        self.assertTrue(p.wait(lambda: not p.hw.wheels_at_rest, 2), "pushed wheels at rest")
        self.assert_stopped("pushed")
        p.flags()
        self.assertTrue(p.wait(p.at_rest, 5), (p.hw, p.robot))

    def test_02b_right_after_the_start(self):
        """A stop in the first second of a job latches: the logic tells its new state at once, not with its next tick."""
        p = self.probe
        self.assertTrue(p.wait(p.at_rest, 10), (p.hw, p.robot))
        # Right after the start is taken: its event comes in the same step as robot_state.
        p.started(lambda: p.act("mowing.start"))
        self.assert_stopped("right after the start")
        since = len(p.events)
        p.act("mowing.abort")
        self.assertTrue(p.wait(lambda: p.robot.current_state == "IDLE" and not p.robot.current_sub_state, 240),
                        p.robot.current_state)
        self.assertTrue(p.wait(lambda: p.hw.dock_contact, 60), p.events[since:])
        self.assertTrue(p.wait(p.at_rest, 30), (p.hw, p.robot))

    def test_02c_right_behind_the_start(self):
        """A stop sent right behind the start, which still checks the position on the station or is not even read."""
        p = self.probe
        for wait in (0.0, 0.2):
            since = len(p.events)
            p.act("mowing.start")
            time.sleep(wait)
            self.stop()
            self.assertTrue(p.wait(lambda: p.hw.emergency and p.hw.emergency_reason & REMOTE_STOP, 1.5),
                            (wait, p.hw, p.robot, p.events[since:]))
            time.sleep(3.0)
            self.assertTrue(p.reset(), f"{wait}: no release")
            still, poses = p.standing()
            self.assertTrue(still and p.hw.dock_contact, (wait, poses))
            since = len(p.events)
            self.assertIsNone(p.event(since, "STATE", 3, state="UNDOCKING"), p.events[since:])
            self.assertTrue(p.wait(p.at_rest, 10), (p.hw, p.robot))

    def test_03_mowing_and_ten_stops_one_event(self):
        p = self.probe
        since, _ = p.started(lambda: p.act("mowing.start"))
        self.assertIsNotNone(p.event(since, "STATE", 60, state="MOWING"), p.events[since:])
        self.assertTrue(p.wait(lambda: p.truth()["x"] > 0.8 and p.hw.blade_on, 90), (p.truth(), p.hw))
        time.sleep(1.0)
        mqtt_since = len(self.broker.msgs)
        answer, took = self.stop("mower")
        self.assertTrue(answer and answer["stopped"], answer)
        print(f"mowing: stopped after {took:.3f} s", flush=True)
        self.assertTrue(p.wait(lambda: not p.hw.blade_on, 1.0), "blade still on")
        self.assertTrue(p.wait(lambda: p.robot.current_state == "PAUSED", 3), p.robot.current_state)
        for i in range(10):
            answer, _ = self.stop(f"again-{i}")
            self.assertTrue(answer and answer["stopped"], answer)
        time.sleep(1.0)
        stops = self.remote_stops(mqtt_since)
        self.assertEqual([e["client"] for e in stops], [""])
        self.assertEqual((stops[0]["severity"], stops[0]["resume"]), ("warning", "user"))
        still, poses = p.standing()
        self.assertTrue(still, poses)
        self.assertTrue(p.reset(), "no release")
        self.assertEqual(p.robot.current_state, "PAUSED")

    def test_04_on_the_way_home(self):
        p = self.probe
        since = len(p.events)
        p.act("mowing.abort")
        self.assertIsNotNone(p.event(since, "STATE", 30, state="DOCKING"), p.events[since:])
        self.assertTrue(p.wait(lambda: not p.hw.wheels_at_rest, 30), "the mower does not drive home")
        time.sleep(1.0)
        self.assert_stopped("docking")
        # Home or where it stood, whatever the logic makes of the stop: idle before the next case.
        self.assertTrue(p.wait(lambda: p.robot.current_state == "IDLE" and not p.robot.current_sub_state, 240),
                        p.robot.current_state)

    def test_05_blade_running_down(self):
        p = self.probe
        # Off the station, where the driver lets the blade turn.
        p.flags(place=LAWN)
        self.assertTrue(p.wait(lambda: not p.hw.dock_contact, 10), "still on the station")
        p.flags()
        for after in (0.2, 1.0):
            self.assertTrue(p.wait(p.at_rest, 15), (after, p.hw, p.robot))
            self.assertTrue(p.set_blade(True, lease_s=1.0).success)
            self.assertTrue(p.wait(lambda: p.hw.blade_on, 1.0))
            time.sleep(0.5)
            self.assertTrue(p.set_blade(False).success)
            time.sleep(after)
            self.assert_stopped(f"{after} s after the blade went off")
        self.assertTrue(p.wait(p.at_rest, 15), (p.hw, p.robot))
        answer, _ = self.stop()
        self.assertTrue(answer and answer.get("at_rest"), answer)

    def test_06_remote_control(self):
        p = self.probe
        # What begins within a second of a stop at rest is latched (test_02c).
        time.sleep(1.5)
        since = len(p.events)
        p.act("recording.start")
        self.assertIsNotNone(p.event(since, "STATE", 10, state="AREA_RECORDING"), p.events[since:])
        drive = threading.Thread(target=p.teleop, args=(0.15, 6.0), daemon=True)
        drive.start()
        self.assertTrue(p.wait(lambda: not p.hw.wheels_at_rest, 3), "remote control does not move the mower")
        time.sleep(1.0)
        self.assert_stopped("remote control")
        drive.join()
        p.act("recording.exit")
        self.assertTrue(p.wait(lambda: p.robot.current_state == "IDLE", 10), p.robot.current_state)
