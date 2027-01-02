"""Commands from away (rpc/remote) in the whole stack of sim.launch.py on a private mosquitto: a start, going on and the
way home from a pause wait out their announcement on the spot, any command or stop ends it, a mower that mows turns
home at once, an emergency with STOP in it is released only from home, a stop over mowbite/stop from away as well, and
what needs someone at the mower is refused.

Run in a sourced workspace with mosquitto installed: launch_test /ws/src/mowbite_sim/test/test_remote.py
"""
import json
import math
import os
import shutil
import sys
import tempfile
import time
import unittest

import launch
import launch_testing.actions
import rclpy
from launch.actions import TimerAction
from mowbite_msgs.msg import HardwareStatus, MapStatus, MqttPublish, RobotPose, RobotState
from mowbite_msgs.srv import ReplaceMap
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import LATCHED, MqttBroker, SimProbe, mosquitto, sim_files, sim_stack  # noqa: E402

WORK = tempfile.mkdtemp(prefix="mowbite_remote_")
STATE, FLAGS, RX, _ = sim_files(WORK)
CONFIG = os.path.join(WORK, "remote.yaml")
MQTT_PORT = 18911
ANNOUNCED = 10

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
        super().__init__("remote_probe", state=STATE, flags=FLAGS, log=RX)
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
        self.replace_map = self.node.create_client(ReplaceMap, "map/replace")
        self.start()


class TestRemote(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.probe = Probe()
        cls.probe.flags()
        cls.broker = MqttBroker("remote_test", MQTT_PORT)
        cls.count = 0

    @classmethod
    def tearDownClass(cls):
        cls.broker.stop()
        cls.probe.stop()
        rclpy.shutdown()
        shutil.rmtree(WORK, ignore_errors=True)

    def away(self, method, params=None):
        """The answer to a request on rpc/remote as the app sends it from away, on the topic of its client."""
        type(self).count += 1
        rid, topic = f"away-{self.count}", "rpc/remote/phone/response"
        since = len(self.broker.msgs)
        self.broker.client.publish("rpc/remote/phone/request",
                                   json.dumps({"jsonrpc": "2.0", "method": method, "params": params or {}, "id": rid}))
        answer = self.broker.wait(lambda: next((a for a in (json.loads(p) for top, p in self.broker.msgs[since:]
                                                            if top == topic) if a.get("id") == rid), None), 5)
        self.assertIsNotNone(answer, f"{method}: no answer on {topic}")
        # Nobody at home hears it.
        self.assertFalse([p for top, p in self.broker.msgs[since:]
                          if top == "rpc/response" and json.loads(p).get("id") == rid])
        return answer

    def next_mark(self):
        """The mark of the next robot_state/json."""
        since = len(self.broker.msgs)
        payload = self.broker.wait(lambda: next((p for top, p in self.broker.msgs[since:]
                                                 if top == "robot_state/json"), None), 5)
        self.assertIsNotNone(payload)
        return json.loads(payload)["mark"]

    def assert_announced(self, method, before):
        """The command is announced: the mower stands in the state before for ANNOUNCED s, then that ends."""
        p = self.probe
        since = len(p.events)
        sent = time.monotonic()
        answer = self.away(method)
        self.assertEqual(answer["result"].get("announced_s"), ANNOUNCED, answer)
        event = p.event(since, "REMOTE_START", 2)
        self.assertEqual((event["command"], event["seconds"]), (method, ANNOUNCED), event)
        place = p.truth()
        while time.monotonic() - sent < ANNOUNCED - 1:
            self.assertEqual(p.robot.current_state, before, method)
            self.assertFalse(p.hw.blade_on, method)
            time.sleep(0.2)
        now = p.truth()
        self.assertLess(math.hypot(now["x"] - place["x"], now["y"] - place["y"]), 0.02, (method, place, now))
        return since

    def test_01_a_start_from_the_station(self):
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
        # Ready to start: what speaks against one is told from away at once, too.
        self.assertTrue(p.wait(lambda: self.away("mowing.start").get("result"), 60), "no start is taken")
        since = len(p.events)
        answer = self.away("mowing.pause")
        self.assertIn("result", answer)
        self.assertIsNotNone(p.event(since, "REMOTE_CANCELED", 2, source="rpc"), p.events[since:])
        self.assertIsNone(p.event(since, "STATE", ANNOUNCED + 2, state="UNDOCKING"), p.events[since:])
        self.assertEqual(p.robot.current_state, "IDLE")

        # A stop over mowbite/stop during the announcement latches: the mower is about to drive, so not at rest.
        since, sent = len(p.events), len(self.broker.msgs)
        self.assertEqual(self.away("mowing.start")["result"].get("announced_s"), ANNOUNCED)
        self.assertTrue(p.wait(lambda: p.robot.starting, 2), p.robot)
        self.broker.client.publish("mowbite/stop", json.dumps({"client": "tablet"}), qos=1)
        answer = self.broker.wait(lambda: next((json.loads(m) for top, m in self.broker.msgs[sent:]
                                                if top == "mowbite/stop/response/tablet"), None), 2)
        self.assertTrue(answer and answer["stopped"], answer)
        self.assertTrue(p.hw.emergency_reason & HardwareStatus.REASON_REMOTE_STOP, p.hw)
        self.assertIsNotNone(p.event(since, "REMOTE_CANCELED", 2, source="emergency"), p.events[since:])
        self.assertIsNone(p.event(since, "STATE", ANNOUNCED + 2, state="UNDOCKING"), p.events[since:])
        self.assertEqual(p.robot.current_state, "IDLE")
        self.assertIn("result", self.away("emergency.reset"))
        self.assertTrue(p.wait(lambda: not p.hw.emergency, 5), p.hw)

        since = self.assert_announced("mowing.start", "IDLE")
        self.assertIsNotNone(p.event(since, "STATE", 60, state="MOWING"), p.events[since:])
        self.assertTrue(p.wait(lambda: p.truth()["x"] > 0.8 and p.hw.blade_on, 90), (p.truth(), p.hw))

    def test_02_going_on_from_a_pause(self):
        p = self.probe
        # Standing still needs no announcement.
        answer = self.away("mowing.pause")
        self.assertNotIn("announced_s", answer["result"])
        self.assertTrue(p.wait(lambda: p.robot.current_state == "PAUSED" and p.hw.wheels_at_rest, 10), p.robot)
        since = self.assert_announced("mowing.continue", "PAUSED")
        self.assertTrue(p.wait(lambda: p.robot.current_state == "MOWING" and p.hw.blade_on, 30), p.events[since:])

    def test_03_stop_is_released_only_at_home(self):
        p = self.probe
        self.addCleanup(p.flags)
        p.flags(stop=1)
        self.assertTrue(p.wait(lambda: p.hw.emergency and p.robot.emergency_home_only, 5), (p.hw, p.robot))
        p.flags()
        self.assertTrue(p.wait(lambda: not p.hw.stop, 5), p.hw)
        answer = self.away("emergency.reset")
        self.assertEqual(answer["error"]["data"]["reason"], "HOME_ONLY", answer)
        self.assertEqual(json.loads(self.broker.latest("robot_state/json"))["emergency_home_only"], 1)
        time.sleep(1.0)
        self.assertTrue(p.hw.emergency)
        self.assertIn("result", self.broker.rpc("emergency.reset", rid="home"))
        self.assertTrue(p.wait(lambda: not p.hw.emergency and not p.robot.emergency_home_only, 5), (p.hw, p.robot))

    def test_04_the_way_home_from_the_pause(self):
        p = self.probe
        # The emergency left the job paused; one latched over mowbite/stop is released from away.
        self.assertTrue(p.wait(lambda: p.robot.current_state == "PAUSED", 5), p.robot.current_state)
        self.assertIn("result", self.broker.rpc("mowing.continue", rid="on"))
        self.assertTrue(p.wait(lambda: p.robot.current_state == "MOWING" and not p.hw.wheels_at_rest, 30), p.robot)
        before = self.next_mark()
        self.broker.client.publish("mowbite/stop", json.dumps({"client": "phone"}), qos=1)
        self.assertTrue(p.wait(lambda: p.hw.emergency_reason & HardwareStatus.REASON_REMOTE_STOP, 3), p.hw)
        # Asked for with a state from before the stop, the stop stays.
        answer = self.broker.rpc("emergency.reset", {"mark": before}, rid="unseen")
        self.assertEqual(answer["error"]["data"]["reason"], "LATCH_CHANGED", answer)
        self.assertFalse(p.robot.emergency_home_only)
        self.assertTrue(p.wait(lambda: p.hw.wheels_at_rest and p.hw.blade_at_rest, 15), p.hw)
        self.assertTrue(p.hw.emergency)
        seen = self.next_mark()
        self.assertIn("result", self.away("emergency.reset", {"mark": seen}))
        self.assertTrue(p.wait(lambda: not p.hw.emergency, 5), p.hw)
        since = self.assert_announced("mowing.abort", "PAUSED")
        self.assertIsNotNone(p.event(since, "STATE", 15, state="DOCKING"), p.events[since:])
        self.assertTrue(p.wait(lambda: p.robot.current_state == "IDLE" and p.hw.dock_contact, 240), p.events[since:])
        # Its event comes on another topic, else it falls into the next test.
        self.assertTrue(p.wait(lambda: [e["state"] for e in p.events if e["type"] == "STATE"][-1] == "IDLE", 5),
                        p.events[since:])
        # A start that was on its way for the whole drive home does nothing.
        for answer in (self.broker.rpc("mowing.start", {"mark": seen}, rid="late"),
                       self.away("mowing.start", {"mark": seen})):
            self.assertEqual(answer["error"]["data"]["reason"], "COMMAND_LATE", answer)
            self.assertEqual(answer["error"]["data"]["cause"], "age", answer)
        time.sleep(1.5)
        self.assertEqual(p.robot.current_state, "IDLE")
        self.assertFalse(p.robot.starting)

    def test_05_what_needs_someone_at_the_mower(self):
        p = self.probe
        since = len(p.events)
        for method in ("calibration.start", "docking.test", "manual_mowing.start", "undocking.start"):
            self.assertEqual(self.away(method)["error"]["data"]["reason"], "HOME_ONLY", method)
        self.assertIsNone(p.event(since, "STATE", 2), p.events[since:])
        self.assertEqual(self.away("system.info")["result"]["version"],
                         self.broker.rpc("system.info", rid="info")["result"]["version"])

    def test_06_the_live_view(self):
        def live(topic, since):
            return [json.loads(p) for top, p in self.broker.msgs[since:] if top == topic]
        self.assertFalse([top for top, _ in self.broker.msgs if top.startswith("live/")], "nobody asked")
        since = len(self.broker.msgs)
        self.assertEqual(self.broker.rpc("live.subscribe", {"rate": 20}, rid="live")["result"],
                         {"topic": "live/json", "rate": 20, "expires_s": 10})
        self.assertEqual(self.away("live.subscribe", {"rate": 20})["result"],
                         {"topic": "live/remote/json", "rate": 5, "expires_s": 10})
        time.sleep(4.0)
        home, away = live("live/json", since), live("live/remote/json", since)
        self.assertTrue(60 <= len(home) <= 90, len(home))
        self.assertTrue(14 <= len(away) <= 23, len(away))
        for messages in (home, away):
            self.assertTrue(all(b["t"] >= a["t"] for a, b in zip(messages, messages[1:])))
            last = messages[-1]
            self.assertEqual(set(last), {"t", "x", "y", "heading", "speed", "nose_up_deg", "left_up_deg", "accel",
                                         "wheel_left", "wheel_right"})
            self.assertLess(abs(last["t"] - time.time()), 2.0, last)
            self.assertLess(math.hypot(last["x"] - self.probe.pose.x, last["y"] - self.probe.pose.y), 0.05, last)
            self.assertLess(max(abs(last["nose_up_deg"]), abs(last["left_up_deg"]), abs(last["speed"])), 1.0, last)
            self.assertLess(max(abs(last["wheel_left"]), abs(last["wheel_right"])), 0.05, last)
            self.assertLess(abs(last["accel"] - 1.0), 0.2, last)
        time.sleep(7.0)
        since = len(self.broker.msgs)
        time.sleep(1.0)
        self.assertEqual(live("live/json", since) + live("live/remote/json", since), [], "after its end")
