"""Requests that are a burden, in the whole stack of sim.launch.py on a private mosquitto: parameters no node can take
are refused and end nothing, a client with the old id of the bridge does not push it off the broker, and a stop without
a login (mowbite/stop) comes through at once in the middle of many slow requests, which it ends.

Run in a sourced workspace with mosquitto installed: launch_test /ws/src/mowbite_sim/test/test_request_load.py
"""
import json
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
from mowbite_msgs.msg import HardwareStatus, RobotState
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import (MqttBroker, SimProbe, TestShutdown, container_pid, mosquitto, mqtt_connect,  # noqa: E402,F401
                        sim_files, sim_stack, wait_until)

WORK = tempfile.mkdtemp(prefix="mowbite_request_load_")
STATE, FLAGS, RX, _ = sim_files(WORK)
CONFIG = os.path.join(WORK, "request_load.yaml")
MQTT_PORT = 18888
# The app gives up on a stop after 2 s.
ANSWER_S = 2.0
# Some that nodes answer; offered once these run.
METHODS = {"mowing.start", "map.replace", "stats.get"}
# Within the limits, but slow to read.
SLOW = json.dumps({"jsonrpc": "2.0", "id": "slow", "method": "no.such",
                   "params": {f"k{i}": 0 for i in range(4000)}})
SLOW_COUNT = 300

with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n    allow_blade: true\n"
            "mowbite_logic:\n  ros__parameters:\n    dock_guide: none\n"
            # The antenna of fake_tron, as in sim.yaml, which this file replaces.
            "    geometry:\n      antenna_x: 0.098\n      antenna_y: 0.0\n")


def generate_test_description():
    return launch.LaunchDescription([mosquitto(WORK, MQTT_PORT),
                                     TimerAction(period=1.0, actions=[sim_stack(WORK, MQTT_PORT,
                                                                                extra_config=CONFIG)]),
                                     launch_testing.actions.ReadyToTest()]), {}


class Probe(SimProbe):
    def __init__(self):
        super().__init__("request_load_probe", state=STATE, flags=FLAGS, log=RX)
        self.robot = None
        self.hw = None
        self.node.create_subscription(RobotState, "bridge/robot_state", self._set("robot"), 10)
        self.node.create_subscription(HardwareStatus, "hw/status", self._set("hw"), 10)
        self.action_pub = self.node.create_publisher(String, "bridge/action", 10)
        self.start()


class TestRequestLoad(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.probe = Probe()
        cls.probe.flags()
        cls.broker = MqttBroker("request_load_test", MQTT_PORT)

    @classmethod
    def tearDownClass(cls):
        cls.broker.stop()
        cls.probe.stop()
        rclpy.shutdown()
        shutil.rmtree(WORK, ignore_errors=True)

    def states(self, since):
        return sum(topic == "robot_state/json" for topic, _ in self.broker.msgs[since:])

    def assert_a_stop_acts(self, what):
        """Pushed, so that a stop latches: it is answered stopped in time; then the latch goes again."""
        p = self.probe
        self.addCleanup(p.flags)
        client = what.replace(" ", "-")
        since = len(self.broker.msgs)
        sent = time.monotonic()
        self.broker.client.publish("mowbite/stop", json.dumps({"client": client}), qos=1)
        answer = wait_until(lambda: next((json.loads(payload) for topic, payload in self.broker.msgs[since:]
                                          if topic == f"mowbite/stop/response/{client}"), None), ANSWER_S, poll=0.01)
        took = time.monotonic() - sent
        self.assertIsNotNone(answer, f"{what}: no answer within {ANSWER_S} s")
        self.assertTrue(answer["stopped"], (what, answer))
        print(f"{what}: stopped after {took:.3f} s", flush=True)

    def push(self):
        p = self.probe
        p.flags(pushed=0.1)
        self.assertTrue(p.wait(lambda: p.hw is not None and not p.hw.wheels_at_rest, 5), "pushed wheels at rest")

    def release(self):
        p = self.probe
        p.flags()

        def free():
            p.act("emergency.reset")
            return wait_until(lambda: not p.hw.emergency, 2)
        self.assertTrue(wait_until(free, 15), p.hw)

    def test_01_parameters_no_node_can_take(self, proc_info):
        self.assertTrue(self.probe.wait(lambda: self.probe.robot is not None and self.probe.hw is not None, 60))

        def offered():
            methods = set((self.broker.rpc("rpc.methods") or {}).get("result", []))
            return methods if METHODS <= methods else None
        methods = wait_until(offered, 30)
        self.assertTrue(methods, "methods missing")
        pid = container_pid(proc_info)
        for method in sorted(methods):
            for number, params in enumerate(({"a\0b": 1}, [{"areas": [{"name": "a\0"}]}])):
                answer = self.broker.rpc(method, params, rid=f"{method}-{number}")
                self.assertIsNotNone(answer, (method, params))
                self.assertEqual(answer["error"]["code"], -32602, answer)
        print(f"{len(methods)} methods refuse them", flush=True)
        since = len(self.broker.msgs)
        self.assertTrue(self.broker.wait(lambda: self.states(since) >= 3, 10), "robot_state/json ended")
        self.assertEqual(container_pid(proc_info), pid, "the stack started again")

    def test_02_a_client_with_the_old_id_of_the_bridge(self):
        other = mqtt_connect("mowbite_bridge", MQTT_PORT, lambda *_: None, "none")
        try:
            since = len(self.broker.msgs)
            time.sleep(4.0)
            self.assertGreaterEqual(self.states(since), 3, "the bridge lost its connection")
            self.push()
            self.assert_a_stop_acts("beside another client")
        finally:
            other.loop_stop()
            other.disconnect()
        self.release()

    def test_03_a_stop_amid_slow_requests(self, proc_info):
        pid = container_pid(proc_info)
        self.push()
        crowd = mqtt_connect("request_load_crowd", MQTT_PORT, lambda *_: None, "none")
        try:
            # Taken by the broker before the stop, so before it in the inbox of the bridge as well.
            for sent in [crowd.publish("rpc/request", SLOW, qos=1) for _ in range(SLOW_COUNT)]:
                sent.wait_for_publish(10)
            since = len(self.broker.msgs)
            self.assert_a_stop_acts("amid slow requests")
        finally:
            crowd.loop_stop()
            crowd.disconnect()
        # What waited before the stop has ended: the bridge is free, and the sign for mowbite_watch never stayed away.
        self.assertTrue(self.broker.wait(lambda: self.states(since) >= 3, 10), "robot_state/json ended")
        self.assertIsNotNone(self.broker.rpc("rpc.ping", rid="after"), "the bridge does not answer")
        self.assertEqual(container_pid(proc_info), pid, "the stack started again")
        self.release()
