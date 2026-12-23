"""Settings whose default changed (obstacle_mode off to avoid, auto_continue on) after an update of the OS:
mowbite_logic beside three data_dirs, the test plays the driver and the map. "used" has the old obstacle_mode saved and
a map with areas: once the driver can avoid, the new default is saved and the user is told, over the real bridge. "off"
took it before and the user switched it off since: that stays, and auto_continue is told beside it once the schedule is
released. "fresh" has nothing saved and no area: both hold without a notice.

Run in a sourced workspace with mosquitto installed: launch_test /ws/src/mowbite_sim/test/test_new_defaults.py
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
import yaml
from launch.actions import TimerAction
from launch_ros.actions import Node
from mowbite_msgs.msg import HardwareCapabilities, HardwareStatus, MapStatus, MqttPublish, RpcRequest
from std_msgs.msg import Bool, String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import (LATCHED, MqttBroker, SimProbe, TestShutdown, layers, mosquitto, read_json,  # noqa: E402,F401
                        write_json)

WORK = tempfile.mkdtemp(prefix="mowbite_new_defaults_")
MQTT_PORT = 18903
REASON = "OBSTACLE_MODE_AVOID"
# Both defaults taken.
TAKEN = {"obstacle_mode": 3, "auto_continue": 1}
CONTINUE_NOTICE = {"setting": "auto_continue", "value": 1, "reason": "AUTO_CONTINUE_ON", "t": None}
OLD_NOTICE = {"setting": "obstacle_mode", "value": 3, "before": 0, "reason": REASON, "t": 1798000000}
# Areas on the map of each mower.
AREAS = {"used": 2, "off": 1, "fresh": 0}


def data(name, *path):
    return os.path.join(WORK, name, *path)


def generate_test_description():
    # The dimensions of the platform, which the logic needs to start.
    with open(layers.geometry("tron")) as f:
        geometry = yaml.safe_load(f)["mowbite_logic"]["ros__parameters"]
    for name in AREAS:
        os.makedirs(data(name, "params"))
    write_json(data("used", "params", "mower_logic.json"), {"obstacle_mode": 0, "rain_mode": 2})
    write_json(data("used", "params", "new_defaults.json"), {"taken": {"auto_continue": 1}, "notices": []})
    write_json(data("off", "params", "mower_logic.json"), {"obstacle_mode": 0})
    write_json(data("off", "params", "new_defaults.json"), {"taken": {"obstacle_mode": 3}, "notices": [OLD_NOTICE]})
    nodes = [Node(package="mowbite_logic", executable="mowbite_logic_node", namespace=name, output="screen",
                  parameters=[geometry, {"data_dir": data(name)}]) for name in AREAS]
    nodes.append(Node(package="mowbite_bridge", executable="mowbite_bridge_node", namespace="used", output="screen",
                      parameters=[{"mqtt_host": "127.0.0.1", "mqtt_port": MQTT_PORT}]))
    return launch.LaunchDescription([
        mosquitto(WORK, MQTT_PORT),
        TimerAction(period=1.0, actions=nodes + [launch_testing.actions.ReadyToTest()]),
    ]), {}


class Probe(SimProbe):
    """The driver and the map of the three mowers, the bridge of those without one, and what they say of notices."""

    def __init__(self):
        super().__init__("new_defaults_probe")
        self.notices = {}
        self.told = {name: [] for name in AREAS}
        self.caps, self.released, self.hw_pubs, self.bridges = {}, {}, [], []
        for name, areas in AREAS.items():
            self.caps[name] = self.node.create_publisher(HardwareCapabilities, f"/{name}/hw/capabilities", LATCHED)
            self.hw_pubs.append(self.node.create_publisher(HardwareStatus, f"/{name}/hw/status", 10))
            status = self.node.create_publisher(MapStatus, f"/{name}/map/status", LATCHED)
            status.publish(MapStatus(datum_state=MapStatus.DATUM_MATCH, mowing_allowed=areas > 0, areas=areas))
            self.node.create_subscription(String, f"/{name}/logic/setting_notices", self._notices(name), LATCHED)
            self.released[name] = self.node.create_publisher(Bool, f"/{name}/schedule/released", LATCHED)
            if name != "used":
                bridge = rclpy.create_node("mowbite_bridge", namespace=name)
                bridge.create_subscription(MqttPublish, "bridge/publish", self._told(name), 50)
                self.bridges.append(bridge)
        self.rpc_pub = self.node.create_publisher(RpcRequest, "/off/bridge/rpc/request", 10)
        self.start()
        self.spawn(self._status)

    def _spin(self):
        while self.running:
            for node in [self.node, *self.bridges]:
                rclpy.spin_once(node, timeout_sec=0.02)

    def _status(self):
        while self.running:
            for pub in self.hw_pubs:
                pub.publish(HardwareStatus(telemetry_ok=True, battery_voltage=24.5, battery_percentage=80))
            time.sleep(0.3)

    def _notices(self, name):
        def store(msg):
            with self.lock:
                self.notices[name] = json.loads(msg.data)
        return store

    def _told(self, name):
        def store(msg):
            if msg.topic != "events/json":
                return
            event = json.loads(msg.payload)
            if event["type"] == "SETTING_CHANGED":
                with self.lock:
                    self.told[name].append(event)
        return store

    def can(self, mode_max):
        """The drivers report what obstacles may do on their mower."""
        for pub in self.caps.values():
            pub.publish(HardwareCapabilities(platform="test", obstacle_sources=["stereo"], obstacle_mode_max=mode_max))

    def stop(self):
        super().stop()
        for bridge in self.bridges:
            bridge.destroy_node()


def mode(name):
    return (read_json(data(name, "params", "mower_logic.json"), tries=5) or {}).get("obstacle_mode")


def record(name):
    return read_json(data(name, "params", "new_defaults.json"), tries=5)


class TestNewDefaults(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.probe = Probe()
        cls.broker = MqttBroker("new_defaults_test", MQTT_PORT)

    @classmethod
    def tearDownClass(cls):
        cls.broker.stop()
        cls.probe.stop()
        rclpy.shutdown()
        shutil.rmtree(WORK, ignore_errors=True)

    def notices(self):
        """setting_notices of system.info over MQTT, None without an answer."""
        answer = self.broker.rpc("system.info", rid=f"info{time.monotonic()}")
        return answer and answer["result"]["setting_notices"]

    def test_1_nothing_changes_where_the_driver_cannot_avoid(self):
        self.assertTrue(self.broker.wait(lambda: self.notices() == [], 30), "no system.info")
        self.assertTrue(self.probe.wait(lambda: len(self.probe.notices) == len(AREAS), 20), self.probe.notices)
        self.probe.can(1)
        time.sleep(3.0)
        self.assertEqual(mode("used"), 0)
        self.assertEqual(record("used"), {"taken": {"auto_continue": 1}, "notices": []})
        self.assertEqual(record("fresh"), {"taken": {"auto_continue": 1}, "notices": []})
        self.assertEqual(self.broker.events("SETTING_CHANGED", 0), [])
        # Without the release of the schedule the mower goes on with nothing by itself: nothing to tell yet.
        self.assertEqual(self.probe.notices["off"], [OLD_NOTICE])
        self.probe.released["off"].publish(Bool(data=True))

    def test_2_the_old_default_goes_once_and_the_user_is_told(self):
        self.probe.can(3)
        told = self.broker.wait(lambda: self.broker.events("SETTING_CHANGED", 0), 15)
        self.assertTrue(told, "no SETTING_CHANGED")
        self.assertEqual({k: told[0].get(k) for k in ("what", "setting", "value", "before", "reason", "severity")},
                         {"what": "changed", "setting": "obstacle_mode", "value": 3, "before": 0, "reason": REASON,
                          "severity": "info"})
        self.assertEqual(mode("used"), 3)
        self.assertEqual(read_json(data("used", "params", "mower_logic.json"))["rain_mode"], 2)
        # Without a safe clock nothing says when.
        notice = {"setting": "obstacle_mode", "value": 3, "before": 0, "reason": REASON, "t": None}
        self.assertTrue(self.broker.wait(lambda: self.notices() == [notice], 5), self.notices())
        self.assertTrue(self.broker.wait(lambda: record("used") == {"taken": TAKEN, "notices": [notice]}, 5),
                        record("used"))
        time.sleep(2.0)
        self.assertEqual(len(self.broker.events("SETTING_CHANGED", 0)), 1)

    def test_3_what_the_user_switched_off_stays(self):
        both = [OLD_NOTICE, CONTINUE_NOTICE]
        self.assertTrue(self.probe.wait(lambda: self.probe.notices["off"] == both, 5), self.probe.notices)
        self.assertEqual(mode("off"), 0)
        self.assertEqual([(e["what"], e["setting"], e["value"]) for e in self.probe.told["off"]],
                         [("changed", "auto_continue", 1)])

    def test_4_a_mower_without_an_area_gets_no_notice(self):
        self.assertTrue(self.probe.wait(lambda: record("fresh") == {"taken": TAKEN, "notices": []}, 5),
                        record("fresh"))
        self.assertEqual(self.probe.notices["fresh"], [])
        self.assertEqual(self.probe.told["fresh"], [])

    def test_5_the_user_confirms_the_notice(self):
        def confirm(reason):
            answer = self.broker.rpc("settings.notice.confirm", {"setting": "obstacle_mode", "reason": reason},
                                     rid=f"confirm{time.monotonic()}")
            return answer and answer.get("result")
        mark = len(self.broker.msgs)
        self.assertEqual(confirm("ANOTHER"), {"removed": False})
        self.assertEqual(len(self.notices()), 1)
        self.assertEqual(confirm(REASON), {"removed": True})
        told = self.broker.wait(lambda: self.broker.events("SETTING_CHANGED", mark), 5)
        self.assertEqual([(e["what"], e["setting"], e["reason"]) for e in told or []],
                         [("confirmed", "obstacle_mode", REASON)])
        self.assertTrue(self.broker.wait(lambda: self.notices() == [], 5), self.notices())
        self.assertEqual(confirm(REASON), {"removed": False})
        self.assertEqual(mode("used"), 3)
        self.assertTrue(self.broker.wait(lambda: record("used") == {"taken": TAKEN, "notices": []}, 5),
                        record("used"))

    def test_6_a_choice_of_the_user_confirms_it_too(self):
        # Another setting, and the same value again, are no choice of this one.
        self.probe._send("params.set", {"params": {"/logic/rain_mode": 0, "/logic/obstacle_mode": 0}}, None, None)
        self.assertTrue(self.probe.wait(lambda: (read_json(data("off", "params", "mower_logic.json"), tries=5) or {})
                                        .get("rain_mode") == 0, 5))
        time.sleep(1.0)
        self.assertEqual(self.probe.notices["off"], [OLD_NOTICE, CONTINUE_NOTICE])
        told = len(self.probe.told["off"])
        self.probe._send("params.set", {"params": {"/logic/obstacle_mode": 2}}, None, None)
        self.assertTrue(self.probe.wait(lambda: self.probe.notices["off"] == [CONTINUE_NOTICE], 5), self.probe.notices)
        self.assertTrue(self.probe.wait(lambda: self.probe.told["off"][told:], 5), "no event")
        self.assertEqual([(e["what"], e["setting"]) for e in self.probe.told["off"][told:]],
                         [("confirmed", "obstacle_mode")])
        self.assertEqual(mode("off"), 2)
