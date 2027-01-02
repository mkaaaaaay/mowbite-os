"""The sounds of MowBite OS behind the app interface: mowbite_sound with its file output and mowbite_bridge on a private
mosquitto. The test plays the app (MQTT), the driver (hw/status) and the logic (bridge/robot_state, events/json), and
reads the start and end of every sound from the file. Uploads go through the real converter.

Run in a sourced workspace with mosquitto installed: launch_test /ws/src/mowbite_sim/test/test_sound.py
"""
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import unittest

import launch
import launch_testing.actions
import rclpy
from launch.actions import TimerAction
from mowbite_msgs.msg import ClockStatus, HardwareStatus, MqttPublish, RobotState
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import (bridge_node, event_message, mosquitto, mqtt_connect, mqtt_rpc, package_program,  # noqa: E402
                        sound_upload, stop_process, store_answer, tone_path)

MQTT_PORT = 18835
WORK = tempfile.mkdtemp(prefix="mowbite_sound_")
DATA_DIR = os.path.join(WORK, "data")
VENDOR = os.path.join(WORK, "vendor")
PLAYED = os.path.join(WORK, "played")
CODES = {"MOWING_START": "900001", "MOWING_COMPLETE": "900102", "EMERGENCY": "900017", "LIFT_TRIGGERED": "900018"}
LIFT = 1 << 3


def generate_test_description():
    os.makedirs(DATA_DIR)
    os.makedirs(os.path.join(VENDOR, "v1.3.32"))
    for code in CODES.values():
        shutil.copy(tone_path(), os.path.join(VENDOR, "v1.3.32", f"{code}.mp3"))
    broker = mosquitto(WORK, MQTT_PORT)
    bridge = bridge_node(WORK, MQTT_PORT)
    return launch.LaunchDescription([
        broker,
        TimerAction(period=1.0, actions=[bridge, launch_testing.actions.ReadyToTest()]),
    ]), {}


class TestSound(unittest.TestCase):
    process = None

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("sound_probe")
        cls.state_pub = cls.node.create_publisher(RobotState, "bridge/robot_state", 10)
        cls.status_pub = cls.node.create_publisher(HardwareStatus, "hw/status", 10)
        cls.event_pub = cls.node.create_publisher(MqttPublish, "bridge/publish", 100)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        cls.tz_pub = cls.node.create_publisher(String, "schedule/tz", latched)
        cls.clock_pub = cls.node.create_publisher(ClockStatus, "time/clock", latched)
        cls.alarm_pub = cls.node.create_publisher(String, "logic/alarm", latched)
        cls.lock = threading.Lock()
        cls.answers = {}
        cls.client = mqtt_connect("sound_probe", MQTT_PORT, cls.on_message, "rpc/response")
        codes = [f"{situation}={code}" for situation, code in CODES.items()]
        cls.process = subprocess.Popen(
            [package_program("mowbite_sound", "mowbite_sound_node"), "--ros-args", "-p", "output:=file", "-p",
             f"file:={PLAYED}", "-p", f"data_dir:={DATA_DIR}", "-p", f"vendor_dirs:=['{VENDOR}/*']", "-p",
             "vendor_codes:=[" + ",".join(f"'{c}'" for c in codes) + "]"], stdout=subprocess.DEVNULL)

    @classmethod
    def tearDownClass(cls):
        if cls.process is not None:
            stop_process(cls.process)
        cls.client.loop_stop()
        cls.node.destroy_node()
        rclpy.shutdown()
        shutil.rmtree(WORK, ignore_errors=True)

    @classmethod
    def on_message(cls, client, userdata, message):
        store_answer(cls.answers, cls.lock, message.payload)

    def rpc(self, method, params=None, timeout=10.0):
        return mqtt_rpc(self.client, self.answers, self.lock, method, params, timeout)

    def publish_state(self, emergency=False, bits=0, charging=False):
        msg = RobotState()
        msg.current_state = "IDLE"
        msg.emergency = emergency
        msg.emergency_reason = bits
        msg.is_charging = charging
        msg.battery_percentage = 0.8
        self.state_pub.publish(msg)

    def publish_status(self, emergency=False, bits=0):
        msg = HardwareStatus()
        msg.emergency = emergency
        msg.emergency_reason = bits
        self.status_pub.publish(msg)

    def publish_event(self, event_type, **details):
        self.event_pub.publish(event_message(event_type, **details))

    def played(self):
        try:
            with open(PLAYED) as f:
                return [json.loads(line) for line in f]
        except FileNotFoundError:
            return []

    def wait_line(self, predicate, timeout=5.0, after=0):
        end = time.time() + timeout
        while time.time() < end:
            lines = self.played()[after:]
            for line in lines:
                if predicate(line):
                    return line
            time.sleep(0.01)
        self.fail(f"no matching line in {self.played()[after:]}")

    def test_1_offers_its_methods_with_the_vendors_sounds(self):
        methods = None
        end = time.time() + 30
        while time.time() < end and methods is None:
            answer = self.rpc("rpc.methods")
            if answer and "sound.list" in answer.get("result", []):
                methods = answer["result"]
            time.sleep(0.2)
        self.assertIsNotNone(methods, "sound.list never registered")
        for method in ("sound.play", "sound.stop", "sound.volume", "sound.upload", "sound.delete", "sound.set_quiet"):
            self.assertIn(method, methods)
        listed = self.rpc("sound.list")["result"]
        self.assertEqual(len(listed["situations"]), 16)
        with_file = {s["name"]: s["file"]["source"] for s in listed["situations"] if s["file"]}
        # The vendor's, and the one the OS makes itself where the vendor has none.
        self.assertEqual(with_file, {**{name: "vendor" for name in CODES}, "BACKWARDS_START": "os",
                                     "SCHEDULE_START": "os", "SIREN": "os"})
        self.assertEqual(listed["volume"], 60)
        self.assertTrue(os.path.isfile(os.path.join(DATA_DIR, "sounds", "MOWING_START.wav")))
        # The first values after the start only set the scene.
        for _ in range(3):
            self.publish_state()
            self.publish_status()
            time.sleep(0.1)

    def test_2_a_job_is_announced(self):
        before = len(self.played())
        self.publish_event("STATE", state="MOWING")
        self.wait_line(lambda l: l == {"event": "start", "situation": "MOWING_START", "gain": 0.36, "rate": 24000},
                       after=before)
        self.wait_line(lambda l: l["event"] == "done" and l["situation"] == "MOWING_START", after=before)
        refused = self.rpc("sound.play", {"situation": "DOCKING_FAILED"})
        self.assertEqual(refused["error"]["code"], -32600)
        self.assertEqual(refused["error"]["data"]["reason"], "NO_FILE")
        before = len(self.played())
        self.publish_event("BACKWARDS_START", seconds=2)
        self.wait_line(lambda l: l == {"event": "start", "situation": "BACKWARDS_START", "gain": 0.36, "rate": 16000},
                       after=before)
        self.wait_line(lambda l: l["event"] == "done" and l["situation"] == "BACKWARDS_START", after=before)

    def test_2a_the_quiet_time_makes_it_quieter(self):
        self.tz_pub.publish(String(data="UTC0"))
        self.clock_pub.publish(ClockStatus(ok=True))
        hour = time.gmtime().tm_hour
        quiet = {"mode": "time", "from": f"{(hour + 23) % 24:02d}:00", "to": f"{(hour + 1) % 24:02d}:00",
                 "scope": "always", "effect": "quieter", "volume": 50}
        self.assertEqual(self.rpc("sound.set_quiet", {"quiet": quiet})["result"]["quiet"]["volume"], 50)
        end = time.time() + 5
        while time.time() < end and not self.rpc("sound.list")["result"]["quiet_now"]:
            time.sleep(0.2)
        before = len(self.played())
        self.publish_event("JOB_COMPLETE")
        started = self.wait_line(lambda l: l["event"] == "start" and l["situation"] == "MOWING_COMPLETE", after=before)
        self.assertAlmostEqual(started["gain"], 0.09)
        self.wait_line(lambda l: l["event"] == "done" and l["situation"] == "MOWING_COMPLETE", after=before)
        self.assertEqual(self.rpc("sound.set_quiet", {"quiet": {"mode": "never"}})["result"]["quiet"]["mode"], "never")
        with open(os.path.join(DATA_DIR, "sounds", "sounds.json")) as f:
            self.assertEqual(json.load(f)["quiet"]["mode"], "never")

    def test_3_the_emergency_ends_a_sound_and_speaks_alone(self):
        before = len(self.played())
        self.assertIn("result", self.rpc("sound.play", {"situation": "MOWING_COMPLETE"}))
        self.wait_line(lambda l: l["event"] == "start" and l["situation"] == "MOWING_COMPLETE", after=before)
        sent = time.time()
        self.publish_status(True, 1)
        self.wait_line(lambda l: l["event"] == "stopped" and l["situation"] == "MOWING_COMPLETE", after=before)
        self.assertLess(time.time() - sent, 0.1)
        self.wait_line(lambda l: l["event"] == "start" and l["situation"] == "EMERGENCY", after=before)
        refused = self.rpc("sound.stop")
        self.assertEqual(refused["error"]["data"]["reason"], "EMERGENCY")
        self.publish_event("JOB_COMPLETE")
        # A lift joins: the emergency's own sound gives way to LIFT_TRIGGERED.
        self.publish_status(True, 1 | LIFT)
        self.wait_line(lambda l: l["event"] == "start" and l["situation"] == "LIFT_TRIGGERED", after=before)
        time.sleep(1.5)
        self.assertFalse(any(l["situation"] == "MOWING_COMPLETE" and l["event"] == "start"
                             for l in self.played()[before + 1:]))
        self.publish_status()
        self.publish_state()

    def test_3a_the_siren_of_the_alarm(self):
        before = len(self.played())
        self.alarm_pub.publish(String(data=json.dumps({"state": "taken", "siren": True})))
        end = time.time() + 4.5
        while time.time() < end:
            self.publish_status(True, LIFT)
            time.sleep(0.1)
        starts = [l for l in self.played()[before:] if l["event"] == "start" and l["situation"] == "SIREN"]
        self.assertGreaterEqual(len(starts), 3)
        self.assertEqual((starts[0]["gain"], starts[0]["rate"]), (1.0, 16000))
        self.alarm_pub.publish(String(data=json.dumps({"state": "taken", "siren": False})))
        time.sleep(0.5)
        before = len(self.played())
        for _ in range(20):
            self.publish_status(True, LIFT)
            time.sleep(0.1)
        self.assertFalse([l for l in self.played()[before:] if l["event"] == "start"])
        self.publish_status()
        self.publish_state()

    def test_4_volume_zero_is_silent(self):
        self.assertEqual(self.rpc("sound.volume", {"volume": 0})["result"], {"volume": 0, "talk": 80})
        self.assertEqual(self.rpc("sound.volume")["result"], {"volume": 0, "talk": 80})
        time.sleep(0.5)
        before = len(self.played())
        self.assertIn("result", self.rpc("sound.play", {"situation": "MOWING_START"}))
        self.publish_status(True, 1)
        time.sleep(1.0)
        self.assertEqual(self.played()[before:], [])
        self.publish_status()
        with open(os.path.join(DATA_DIR, "sounds", "sounds.json")) as f:
            self.assertEqual(json.load(f)["volume"], 0)

    def upload(self, situation, data, parts=2):
        """All parts of data, the answer to the last one."""
        answers = sound_upload(self.rpc, situation, data, parts)
        for part, answer in enumerate(answers[:-1]):
            self.assertEqual(answer.get("result"), {"received": part}, answer)
        return answers[-1]

    def test_5_an_upload_plays_until_it_is_deleted(self):
        self.assertEqual(self.rpc("sound.volume", {"volume": 60})["result"], {"volume": 60, "talk": 80})
        with open(tone_path(), "rb") as f:
            tone = f.read()
        sha256 = hashlib.sha256(tone).hexdigest()
        answer = self.upload("RAIN_DETECTED", tone)
        self.assertEqual(answer["result"]["situation"], "RAIN_DETECTED")
        self.assertEqual(answer["result"]["source"], "upload")
        self.assertEqual(answer["result"]["sha256"], sha256)
        self.assertAlmostEqual(answer["result"]["duration_s"], 1.0, delta=0.15)
        rows = {row["name"]: row["file"] for row in self.rpc("sound.list")["result"]["situations"]}
        self.assertEqual(rows["RAIN_DETECTED"]["source"], "upload")
        self.assertEqual(rows["RAIN_DETECTED"]["size"], len(tone))

        before = len(self.played())
        self.publish_event("DOCKING", reason="RAIN")
        self.wait_line(lambda l: l == {"event": "start", "situation": "RAIN_DETECTED", "gain": 0.36, "rate": 24000},
                       after=before)

        # A file that is no MP3 leaves the sound before alone.
        refused = self.upload("RAIN_DETECTED", b"no mp3 at all" * 100)
        self.assertEqual(refused["error"]["code"], -32600)
        self.assertEqual(refused["error"]["data"]["reason"], "NOT_MP3")
        rows = {row["name"]: row["file"] for row in self.rpc("sound.list")["result"]["situations"]}
        self.assertEqual(rows["RAIN_DETECTED"]["sha256"], sha256)

        deleted = self.rpc("sound.delete", {"situation": "RAIN_DETECTED"})["result"]
        self.assertEqual(deleted, {"situation": "RAIN_DETECTED", "source": None, "file": None})
        self.assertEqual(self.rpc("sound.play", {"situation": "RAIN_DETECTED"})["error"]["data"]["reason"], "NO_FILE")
        self.assertEqual(os.listdir(os.path.join(DATA_DIR, "sounds", "upload")), [])
