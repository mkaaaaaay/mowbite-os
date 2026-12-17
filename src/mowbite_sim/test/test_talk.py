"""The talk of the app over the speaker of the mower (talk.start, talk.stop): mowbite_bridge on a private mosquitto,
mowbite_camera with the stream server of MOWBITE_MEDIAMTX, mowbite_sound with its file output and mowbite_talk. The test
plays the host (mowbite/auth/status, mowbite/host/event), the driver (hw/status), a camera with webrtc (hw/cameras)
and the app, which sends with mowbite_talk_sender over RTSP on this host instead of WebRTC. Checked: talk.* only for
the accounts of the app; the talk plays at the gain of its own volume and ends with talk.stop, the sender, an emergency
(the alarm as fast as without a talk), a reader that hangs or crashes, a login opened and an account taken back. The
stream server puts only senders over WebRTC off the path, so the test ends its own sender after each talk.

Run in a sourced workspace with mosquitto installed: launch_test /ws/src/mowbite_sim/test/test_talk.py
"""
import json
import os
import re
import shutil
import signal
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
from mowbite_msgs.msg import Camera, HardwareStatus, RobotState
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import (bridge_node, mosquitto, mqtt_connect, mqtt_rpc, package_program, stop_process,  # noqa: E402
                        store_answer, tone_path, wait_until)

MQTT_PORT, MJPEG_PORT, WEBRTC_PORT, ICE_PORT, MEDIA_API_PORT, RTSP_PORT = 18880, 18881, 18882, 18883, 18884, 18885
MEDIAMTX = os.environ.get("MOWBITE_MEDIAMTX", "")
WORK = tempfile.mkdtemp(prefix="mowbite_talk_")
DATA_DIR = os.path.join(WORK, "data")
VENDOR = os.path.join(WORK, "vendor")
PLAYED = os.path.join(WORK, "played")
CODES = {"MOWING_COMPLETE": "900102", "EMERGENCY": "900017"}
ACCOUNT, OTHER = "d-abcdefghij", "d-klmnopqrst"
AUTH = "mowbite/auth/status"
STATUS = "mowbite/sound/talk"
# The alarm after the emergency on hw/status at most (s); a talk may add nothing to it nor to the release.
ALARM_WITHIN = 0.15
# A talk that ends by itself: 0.5 s without sound, then the reader stopped, and a little more for the way out.
ENDED_WITHIN = 3.0


def generate_test_description():
    os.makedirs(DATA_DIR)
    os.makedirs(os.path.join(VENDOR, "v1"))
    for code in CODES.values():
        shutil.copy(tone_path(), os.path.join(VENDOR, "v1", f"{code}.mp3"))
    return launch.LaunchDescription([
        mosquitto(WORK, MQTT_PORT),
        TimerAction(period=1.0, actions=[bridge_node(WORK, MQTT_PORT), launch_testing.actions.ReadyToTest()]),
    ]), {}


def node(package, name, **params):
    args = [arg for key, value in params.items() for arg in ("-p", f"{key}:={value}")]
    return subprocess.Popen([package_program(package, name), "--ros-args", *args], stdout=subprocess.DEVNULL)


@unittest.skipUnless(MEDIAMTX, "MOWBITE_MEDIAMTX names no stream server")
class TestTalk(unittest.TestCase):
    camera = sound = None

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("talk_probe")
        latched = QoSProfile(depth=4, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        cls.cameras_pub = cls.node.create_publisher(Camera, "hw/cameras", latched)
        cls.state_pub = cls.node.create_publisher(RobotState, "bridge/robot_state", 10)
        cls.status_pub = cls.node.create_publisher(HardwareStatus, "hw/status", 10)
        cls.lock = threading.Lock()
        cls.answers, cls.events, cls.status = {}, [], []
        cls.client = mqtt_connect("talk_probe", MQTT_PORT, cls.on_message,
                                  [("rpc/response", 0), ("rpc/app/+/response", 0), ("events/json", 0), (STATUS, 0)])
        cls.client.publish(AUTH, json.dumps({"schema": 1, "state": "set", "app_rpc": True}), 1, retain=True)
        cls.camera = node("mowbite_camera", "mowbite_camera_node", data_dir=DATA_DIR, public_host="127.0.0.1",
                          mjpeg_port=MJPEG_PORT, webrtc_port=WEBRTC_PORT, ice_port=ICE_PORT,
                          media_api_port=MEDIA_API_PORT, runtime_dir=WORK, media_server=MEDIAMTX, talk_path="talk",
                          talk_rtsp_port=RTSP_PORT)
        codes = ",".join(f"'{situation}={code}'" for situation, code in CODES.items())
        cls.sound = node("mowbite_sound", "mowbite_sound_node", output="file", file=PLAYED, data_dir=DATA_DIR,
                         vendor_dirs=f"['{VENDOR}/*']", vendor_codes=f"[{codes}]", talk_max_gain=1.0)
        # The stream server runs for the cameras with webrtc.
        msg = Camera(id="stereo", name="Stereo camera", process="stereo", kind=Camera.KIND_STEREO, width=1280,
                     height=720, protocols=[Camera.PROTOCOL_WEBRTC], source="rtsp://127.0.0.1:18886/stereo",
                     available=True)
        cls.cameras_pub.publish(msg)
        cls.senders = []

    @classmethod
    def tearDownClass(cls):
        for sender in cls.senders:
            if sender.poll() is None:
                sender.kill()
                sender.wait()
        for process in (cls.sound, cls.camera):
            if process is not None and process.poll() is None:
                stop_process(process, signal.SIGINT)
        cls.client.publish(AUTH, "", 1, retain=True)
        cls.client.loop_stop()
        cls.node.destroy_node()
        rclpy.shutdown()
        shutil.rmtree(WORK, ignore_errors=True)

    @classmethod
    def on_message(cls, client, userdata, message):
        if message.topic == "events/json":
            with cls.lock:
                cls.events.append(json.loads(message.payload))
        elif message.topic == STATUS:
            with cls.lock:
                cls.status.append(json.loads(message.payload) if message.payload else None)
        else:
            store_answer(cls.answers, cls.lock, message.payload)

    def tearDown(self):
        self.app("talk.stop")
        for sender in self.senders:
            if sender.poll() is None:
                sender.kill()
                sender.wait()
        self.assertTrue(wait_until(lambda: not self.readers(), 3), "mowbite_talk lives on")

    def scene(self, emergency=False):
        """The driver and the logic as the sound wants them, a few times."""
        for _ in range(3):
            self.status_pub.publish(HardwareStatus(emergency=emergency, emergency_reason=1 if emergency else 0))
            self.state_pub.publish(RobotState(current_state="IDLE", emergency=emergency,
                                              emergency_reason=1 if emergency else 0, battery_percentage=0.8))
            time.sleep(0.05)

    def rpc(self, method, params=None, timeout=10.0):
        return mqtt_rpc(self.client, self.answers, self.lock, method, params, timeout)

    def app(self, method, account=ACCOUNT, timeout=10.0):
        """A call over the branch of the account, as the app sends it."""
        rid = f"{method}-{time.time_ns()}"
        self.client.publish(f"rpc/app/{account}/request", json.dumps({"jsonrpc": "2.0", "method": method, "id": rid}))
        wait_until(lambda: rid in self.answers, timeout)
        with self.lock:
            return self.answers.pop(rid, None)

    def refused(self, answer):
        self.assertEqual((answer or {}).get("error", {}).get("code"), -32600, answer)
        return answer["error"]["data"]["reason"]

    def mark(self):
        with self.lock:
            return len(self.events)

    def event(self, kind, after, timeout=10.0, **having):
        found = []
        wait_until(lambda: found.extend(e for e in self.events[after:]
                                        if e["type"] == kind and having.items() <= e.items()) or found, timeout)
        self.assertTrue(found, f"no {kind} in {[e['type'] for e in self.events[after:]]}")
        return found[0]

    def played(self):
        try:
            with open(PLAYED) as f:
                return [json.loads(line) for line in f]
        except FileNotFoundError:
            return []

    def line(self, after, timeout=5.0, **having):
        """The first line of the file output since after with these values, and when it was seen."""
        found = []
        wait_until(lambda: found.extend(l for l in self.played()[after:] if having.items() <= l.items()) or found,
                   timeout, poll=0.005)
        self.assertTrue(found, f"no {having} in {self.played()[after:]}")
        return found[0], time.time()

    def talking(self):
        """talk.start of the account and its sender on the path, until the speaker plays it; its first sound comes a
        moment later."""
        before, played = self.mark(), len(self.played())
        answer = self.app("talk.start")
        self.assertIn("result", answer or {}, answer)
        result = answer["result"]
        self.assertRegex(result["url"], rf"^http://127\.0\.0\.1:{WEBRTC_PORT}/talk/whip\?t=[0-9a-f]{{32}}$")
        self.assertEqual((result["protocol"], result["seconds"]), ("whip", 600))
        self.assertGreater(result["expires"], time.time())
        self.event("TALK_STARTED", before)
        token = result["url"].rsplit("=", 1)[1]
        sender = subprocess.Popen([package_program("mowbite_sound", "mowbite_talk_sender"),
                                   f"rtsp://127.0.0.1:{RTSP_PORT}/talk?t={token}"], stdout=subprocess.PIPE, text=True)
        self.senders.append(sender)
        self.assertEqual(sender.stdout.readline().strip(), "sending")
        self.line(played, situation="talk", event="start")
        return sender

    def readers(self):
        """The pids of mowbite_talk under the sound node that have not ended."""
        pids = subprocess.run(["pgrep", "-P", str(self.sound.pid), "-x", "mowbite_talk"], capture_output=True,
                              text=True).stdout.split()
        alive = []
        for pid in pids:
            try:
                with open(f"/proc/{pid}/stat") as f:
                    if f.read().split()[2] != "Z":
                        alive.append(int(pid))
            except FileNotFoundError:
                pass
        return alive

    def reader(self):
        pids = self.readers()
        self.assertEqual(len(pids), 1, pids)
        return pids[0]

    def ended(self, after, reason, timeout=ENDED_WITHIN):
        event = self.event("TALK_ENDED", after, timeout)
        self.assertEqual(event["reason"], reason, event)
        self.assertTrue(wait_until(lambda: self.status and self.status[-1] is None, 5), self.status[-3:])
        return event

    def test_1_offered_only_to_the_app(self):
        self.assertTrue(wait_until(lambda: "talk.start" in ((self.rpc("rpc.app_methods", timeout=1) or {})
                                                           .get("result") or []), 60), "talk.start never offered")
        self.scene()
        # Without the stream server talk.start says NO_MEDIA_SERVER; it is up with the camera.
        self.event("CAMERA_CHANGED", 0, 30, camera_id="stereo", available=True)
        methods = self.rpc("rpc.methods")["result"]
        self.assertFalse({"talk.start", "talk.stop"} & set(methods))
        self.assertIn("sound.list", methods)
        self.assertEqual(self.rpc("talk.start")["error"]["data"]["reason"], "NOT_APP")

    def test_2_a_talk_plays_and_ends_with_talk_stop(self):
        since = time.time()
        self.talking()
        start, _ = self.line(0, situation="talk", event="start")
        # talk 80 of talk_max_gain 1.0; volume 60 does not count.
        self.assertAlmostEqual(start["gain"], 0.64)
        self.assertEqual(start["rate"], 16000)
        self.assertTrue(wait_until(lambda: self.status and self.status[-1], 5))
        self.assertLessEqual(abs(self.status[-1]["since"] - since), 2)
        self.assertEqual(self.refused(self.app("talk.start", OTHER)), "BUSY")
        # Another account cannot stop it.
        self.assertEqual(self.app("talk.stop", OTHER)["result"], {})
        time.sleep(1.0)
        self.assertNotIn("TALK_ENDED", [e["type"] for e in self.events])
        before, played = self.mark(), len(self.played())
        self.assertEqual(self.app("talk.stop")["result"], {})
        event = self.ended(before, "STOPPED")
        self.assertGreater(event["seconds"], 1.0)
        self.line(played, situation="talk", event="stopped")
        self.assertTrue(wait_until(lambda: not self.readers(), 3), "mowbite_talk lives on")

    def test_3_the_end_of_the_sender_closes_it(self):
        sender = self.talking()
        before = self.mark()
        sender.send_signal(signal.SIGTERM)
        self.ended(before, "CLOSED")

    def alarm(self, talk):
        """The emergency with or without a talk: s from hw/status to the start of the alarm, and from the release until
        a sound may play again."""
        played = len(self.played())
        sent = time.time()
        self.status_pub.publish(HardwareStatus(emergency=True, emergency_reason=1))
        _, seen = self.line(played, 2.0, situation="EMERGENCY", event="start")
        start = seen - sent
        if talk:
            self.assertTrue(wait_until(lambda: any(l["situation"] == "talk" and l["event"] != "start"
                                                   for l in self.played()[played:]), 2), "the talk plays on")
        self.scene(emergency=True)
        self.assertEqual(self.refused(self.app("talk.start")), "EMERGENCY")
        self.line(played, 5.0, situation="EMERGENCY", event="done")
        played = len(self.played())
        released = time.time()
        self.scene()
        self.assertTrue(wait_until(lambda: "result" in (self.rpc("sound.play", {"situation": "MOWING_COMPLETE"}, 1)
                                                        or {}), 5, poll=0.02), "no sound after the release")
        end = time.time() - released
        self.line(played, 5.0, situation="MOWING_COMPLETE", event="done")
        return start, end

    def test_4_an_emergency_ends_the_talk_and_the_alarm_is_not_later(self):
        quiet_start, quiet_end = self.alarm(talk=False)
        # The reader talking, stopped (it hangs) or killed (it crashed) the moment before the emergency.
        for case, sig, reasons in (("talking", None, ["EMERGENCY"]), ("hanging", signal.SIGSTOP, ["EMERGENCY"]),
                                   ("crashed", signal.SIGKILL, ["EMERGENCY", "LOST"])):
            self.talking()
            time.sleep(1.0)
            before = self.mark()
            if sig is not None:
                os.kill(self.reader(), sig)
            start, end = self.alarm(talk=True)
            event = self.event("TALK_ENDED", before, ENDED_WITHIN)
            self.assertIn(event["reason"], reasons, case)
            print(f"alarm {quiet_start:.3f} / {start:.3f} s, release {quiet_end:.3f} / {end:.3f} s "
                  f"(without a talk / {case})")
            self.assertLess(start, ALARM_WITHIN, case)
            # The player ends a talk between two pieces of 50 ms (G71).
            self.assertLess(start, quiet_start + 0.1, case)
            self.assertLess(end, quiet_end + 0.1, case)
            self.tearDown()

    def test_5_a_reader_that_hangs_is_lost_and_killed(self):
        self.talking()
        # 0.5 s without sound count once the first came, 3 s before.
        time.sleep(1.0)
        reader = self.reader()
        before = self.mark()
        os.kill(reader, signal.SIGSTOP)
        self.ended(before, "LOST")
        # SIGTERM waits behind the stop; SIGKILL a second later does not.
        self.assertTrue(wait_until(lambda: reader not in self.readers(), 3), "the reader lives on")

    def test_6_a_reader_that_crashes_is_lost(self):
        self.talking()
        time.sleep(1.0)
        before = self.mark()
        os.kill(self.reader(), signal.SIGKILL)
        event = self.ended(before, "LOST")
        self.assertLess(event["seconds"], 30)

    def test_7_the_login_opened_or_the_account_taken_back_ends_it(self):
        self.talking()
        before = self.mark()
        self.client.publish(AUTH, json.dumps({"schema": 1, "state": "open", "app_rpc": True}), 1, retain=True)
        self.ended(before, "REVOKED", 5)
        self.assertEqual(self.refused(self.app("talk.start")), "LOGIN_OPEN")
        self.client.publish(AUTH, json.dumps({"schema": 1, "state": "set", "app_rpc": True}), 1, retain=True)
        time.sleep(0.5)
        self.tearDown()
        self.talking()
        before = self.mark()
        self.client.publish("mowbite/host/event",
                            json.dumps({"type": "AUTH_DEVICE_REVOKED", "device_id": "abcdefghij", "kind": "device"}))
        self.ended(before, "REVOKED", 5)

    def test_8_the_methods_go_with_the_camera(self):
        stop_process(self.camera, signal.SIGINT)
        self.assertTrue(wait_until(lambda: "talk.start" not in (self.rpc("rpc.app_methods")["result"]), 10))


if __name__ == "__main__":
    unittest.main()
