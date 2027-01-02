"""The speaker of the xCore board on the NX60i as mowbite.launch.py starts it, against fake_xcore with the file and the
sound service in the version of MOWBITE_SOUND_SERVICES (2 by default, 1 as the NX60i announces them, 0 for a board
without them). Before the owner says a speaker is there nothing reaches the board (no definitions, no file), a sound is
refused and only the test tone plays; after the yes the firmware's sounds turn quiet and the files of the board follow
the sounds of the OS: an upload is encoded (16 kHz mono) and put, plays with the volume and the quiet time, and goes
again when deleted. The emergency without a file plays the alarm tone. A transfer ends when the mower moves and is put
again; after a restart of the board the files and the definitions are still there and play. A tone of the login
plays on the board, and the no of the owner gives the firmware its sounds back. A board without the services offers no
sound.* method.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_nx60i_sound.py
"""
import functools
import hashlib
import os
import random
import shutil
import sys
import tempfile
import time
import unittest

import launch
import launch_testing.actions
import launch_testing.asserts
import rclpy
from geometry_msgs.msg import Twist
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from mowbite_msgs.msg import HardwareStatus, MqttPublish, RobotState, RpcError, RpcMethods, RpcRequest, RpcResponse
from mowbite_msgs.srv import SetEmergency

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import (SimProbe, event_message, fake_xcore, journal_dir, loopback_group, sim_files,  # noqa: E402
                        sound_upload, tone_path, wait_until, write_json)

SERVICES = int(os.environ.get("MOWBITE_SOUND_SERVICES", "2"))
WORK = tempfile.mkdtemp(prefix="mowbite_nx60i_sound_")
STATE, FLAGS, LOG, DATA = sim_files(WORK)
JOURNAL = journal_dir(WORK)
GROUP_PORT, BIND_IP = loopback_group()
DATUM = (52.0, 9.0, 80.0)
# The board's folder of the OS's sounds (BoardSoundConfig.dir of xcore_driver).
BOARD_DIR = "/mb/"
SOUND_METHODS = ("sound.list", "sound.play", "sound.stop", "sound.volume", "sound.upload", "sound.delete",
                 "sound.set_quiet", "sound.test", "sound.speaker", "sound.login_tone", "sound.siren_tone")

write_json(FLAGS, {"gps_fix": "fix"})


def generate_test_description():
    # Slow writes, so that a transfer lasts long enough to drive during it.
    board = fake_xcore(GROUP_PORT, "--origin", str(DATUM[0]), str(DATUM[1]), "--flags", FLAGS, "--state", STATE,
                       "--log", LOG, "--sound-services", str(SERVICES), "--file-write-ms", "300")
    stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(FindPackageShare("mowbite_bringup").find("mowbite_bringup"),
                                                   "launch", "mowbite.launch.py")),
        launch_arguments={"platform": "nx60i", "interface": "lo", "bind_ip": BIND_IP,
                          "announcement_port": str(GROUP_PORT), "data_dir": DATA, "journal_dir": JOURNAL,
                          "datum_lat": str(DATUM[0]), "datum_long": str(DATUM[1]), "datum_height": str(DATUM[2]),
                          "mqtt_port": str(random.randint(18000, 18999))}.items())
    return launch.LaunchDescription([
        board,
        TimerAction(period=0.5, actions=[stack, launch_testing.actions.ReadyToTest()]),
    ]), {}


def tone():
    with open(tone_path(), "rb") as f:
        return f.read()


def board_file(sha256):
    return BOARD_DIR + sha256[:16] + ".mp3"


class Probe(SimProbe):
    faults = {"gps_fix": "fix"}
    # The state file is missing until the board wrote it first.
    truth_tries = 5

    def __init__(self):
        super().__init__("nx60i_sound_probe", STATE, FLAGS, LOG)
        self.status = None
        self.robot = None
        self.node.create_subscription(HardwareStatus, "hw/status", self._set("status"), 10)
        self.node.create_subscription(RobotState, "bridge/robot_state", self._set("robot"), 10)
        self.node.create_subscription(RpcResponse, "bridge/rpc/response", self._response, 10)
        self.node.create_subscription(RpcError, "bridge/rpc/error", self._error, 10)
        self.node.create_subscription(RpcMethods, "bridge/rpc/methods", self._methods, 10)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.rpc_pub = self.node.create_publisher(RpcRequest, "bridge/rpc/request", 10)
        self.event_pub = self.node.create_publisher(MqttPublish, "bridge/publish", 100)
        self.cmd_vel = self.node.create_publisher(Twist, "hw/cmd_vel", 10)
        self.emergency = self.node.create_client(SetEmergency, "hw/emergency")
        self.start()

    def offered(self):
        with self.lock:
            return {m for methods in self.methods.values() for m in methods}

    def send_event(self, event_type, **details):
        self.event_pub.publish(event_message(event_type, **details))


class TestNx60iSound(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.probe = Probe()
        cls.sha256 = {}

    @classmethod
    def tearDownClass(cls):
        cls.probe.stop()
        rclpy.shutdown()
        shutil.rmtree(WORK, ignore_errors=True)

    def setUp(self):
        if SERVICES == 0 and not self._testMethodName.startswith("test_0"):
            self.skipTest("a board without the services")

    def ok(self, method, params=None, timeout=10.0):
        answer = self.probe.rpc(method, params, timeout)
        self.assertTrue(answer and "result" in answer, f"{method}: {answer}")
        return answer["result"]

    def reason(self, method, params=None):
        answer = self.probe.rpc(method, params) or {}
        return ((answer.get("error") or {}).get("data") or {}).get("reason")

    # Waits without the lock of the probe: its callbacks keep running, and a call in the getter gets its answer.
    until = staticmethod(functools.partial(wait_until, poll=0.2))

    def board(self):
        return self.probe.truth()

    def upload(self, situation, data, parts=2):
        answers = sound_upload(self.probe.rpc, situation, data, parts)
        for answer in answers:
            self.assertTrue(answer and "result" in answer, answer)
        self.sha256[situation] = hashlib.sha256(data).hexdigest()
        return answers[-1]["result"]

    def play_when_there(self, situation, timeout=30.0):
        """sound.play once the driver told the file of the situation to be on the board."""
        wait_until(lambda: self.reason("sound.play", {"situation": situation}) != "NOT_READY", timeout, poll=1.0)

    def release(self, timeout=20.0):
        """Releases the emergency until driver and logic are out of it."""
        p = self.probe

        def released():
            if p.status.emergency:
                p.set_emergency(False)
            return not p.status.emergency and p.robot and not p.robot.emergency
        return self.until(released, timeout)

    def files(self):
        return self.board()["flash"]["files"]

    def played_since(self, count, pred, timeout=10.0):
        """The first entry of the board's played list after the first count that matches pred."""
        return self.until(lambda: next((p for p in self.board()["sound"]["played"][count:] if pred(p)), None),
                          timeout)

    def played_count(self):
        return len(self.board()["sound"]["played"])

    def test_0_sound_follows_the_services_of_the_board(self):
        p = self.probe
        if SERVICES == 0:
            # The driver came up and told its capabilities: long enough for the sound to have shown.
            self.assertTrue(p.wait(lambda: p.status is not None, 60))
            time.sleep(15)
            self.assertFalse([m for m in p.offered() if m.startswith("sound.")], p.offered())
            return
        self.assertTrue(p.wait(lambda: set(SOUND_METHODS) <= p.offered(), 60), sorted(p.offered()))
        state = self.board()["sound"]
        self.assertEqual((state["file_version"], state["sound_version"]), (SERVICES, SERVICES))

    def test_1_before_the_yes_nothing_reaches_the_board(self):
        # It has nothing that looks behind it: the app tells so before a strip.
        self.assertTrue(self.until(lambda: self.probe.robot and self.probe.robot.rear_watch == "none", 10),
                        self.probe.robot)
        listed = self.ok("sound.list")
        self.assertEqual(listed["speaker"], "unset")
        # The sound can hear of the end of the emergency of the start after its methods are there.
        play = functools.partial(self.reason, "sound.play", {"situation": "MOWING_START"})
        self.until(lambda: play() != "EMERGENCY", 10)
        self.assertEqual(play(), "NO_SPEAKER")
        uploaded = self.upload("RAIN_DETECTED", tone())
        self.assertEqual(uploaded["source"], "upload")
        before = self.played_count()
        tested = self.ok("sound.test")
        self.assertGreater(tested["seconds"], 0)
        self.assertEqual(tested["volume"], listed["volume"])
        heard = self.played_since(before, lambda e: e["kind"] in ("tone", "sequence"))
        self.assertTrue(heard, self.board()["sound"]["played"])
        time.sleep(3)
        self.assertIsNone(self.board()["sound"]["definitions"])
        self.assertEqual(self.files(), {})
        self.assertEqual(self.ok("sound.list")["speaker"], "unset")

    def test_2_after_the_yes_the_board_gets_the_definitions_and_the_files(self):
        self.assertEqual(self.ok("sound.speaker", {"present": True}), {"speaker": "present", "board_sounds": "pending"})
        self.assertTrue(self.until(lambda: self.board()["sound"]["definitions"], 20), self.board()["sound"])
        self.assertTrue(self.until(lambda: self.ok("sound.list")["board_sounds"] == "quiet", 10))
        path = board_file(self.sha256["RAIN_DETECTED"])
        self.assertTrue(self.until(lambda: path in self.files(), 40), self.files())
        self.assertEqual([f for f in self.files() if not f.startswith(BOARD_DIR)], [])
        # Without an upload the board announces a start by itself with the sound of the OS.
        start = next(s["file"] for s in self.ok("sound.list")["situations"] if s["name"] == "SCHEDULE_START")
        self.assertEqual(start["source"], "os")
        self.assertTrue(self.until(lambda: board_file(start["sha256"]) in self.files(), 40), self.files())
        before = self.played_count()
        self.play_when_there("RAIN_DETECTED")
        played = self.played_since(before, lambda e: e["kind"] == "mp3")
        self.assertTrue(played, self.board()["sound"]["played"])
        self.assertEqual(played["what"], path)
        self.assertNotIn("rejected", played)
        # Volume 60 of the stack: gain 0.36.
        self.assertEqual(played["main_volume"], 36)

    def test_3_the_emergency_without_a_file_plays_the_alarm_tone(self):
        before = self.played_count()
        self.probe.flags(stop=True)
        self.assertTrue(self.probe.wait(lambda: self.probe.status and self.probe.status.emergency, 5))
        self.assertTrue(self.played_since(before, lambda e: e["kind"] in ("tone", "sequence")),
                        self.board()["sound"]["played"])
        self.probe.flags()
        time.sleep(0.5)
        self.assertTrue(self.release())

    def test_4_volume_and_quiet_time(self):
        self.assertEqual(self.ok("sound.volume", {"volume": 100}), {"volume": 100, "talk": 80})
        before = self.played_count()
        self.ok("sound.play", {"situation": "RAIN_DETECTED"})
        played = self.played_since(before, lambda e: e["kind"] == "mp3")
        self.assertTrue(played and played["main_volume"] == 100, self.board()["sound"]["played"][before:])

        hour = time.gmtime().tm_hour
        quiet = {"mode": "time", "from": f"{(hour + 23) % 24:02d}:00", "to": f"{(hour + 1) % 24:02d}:00",
                 "scope": "always", "effect": "quieter", "volume": 50}
        self.ok("sound.set_quiet", {"quiet": quiet})
        self.assertTrue(self.until(lambda: self.ok("sound.list")["quiet_now"], 20))
        before = self.played_count()
        self.probe.send_event("DOCKING", reason="RAIN")
        played = self.played_since(before, lambda e: e["kind"] == "mp3")
        self.assertTrue(played and played["main_volume"] == 25, self.board()["sound"]["played"][before:])
        self.ok("sound.set_quiet", {"quiet": {"mode": "never"}})
        self.assertEqual(self.ok("sound.volume", {"volume": 60}), {"volume": 60, "talk": 80})

    def test_5_a_deleted_sound_leaves_the_board(self):
        path = board_file(self.sha256["RAIN_DETECTED"])
        self.ok("sound.delete", {"situation": "RAIN_DETECTED"})
        self.assertTrue(self.until(lambda: path not in self.files(), 20), self.files())

    def test_6_a_transfer_ends_when_the_mower_moves_and_is_put_again(self):
        # Another file of the same sound: an ID3v1 tag at its end.
        self.upload("MOWING_START", tone() + b"TAG" + bytes(125))
        path = board_file(self.sha256["MOWING_START"])

        def writes():
            return [c for c in self.board()["file_calls"]
                    if c["fn"] == "FileWrite" and c.get("path", "").startswith(path) and c.get("offset") == 0]
        self.assertTrue(self.until(writes, 30), self.board()["file_calls"])
        self.probe.cmd_vel_for(0.1, 1.5)
        self.assertNotIn(path, self.files())
        # Put once more after the wait of the sink (10 s), whole this time.
        self.assertTrue(self.until(lambda: path in self.files(), 60), self.files())
        self.assertGreaterEqual(len(writes()), 2)
        # Until the driver has the answer to the last write.
        self.play_when_there("MOWING_START")

    def test_7_after_a_restart_of_the_board_files_and_definitions_stay(self):
        definitions = self.board()["sound"]["definitions"]
        restarts = self.board()["restarts"]
        self.probe.flags(restart=1)
        self.assertTrue(self.until(lambda: self.board()["restarts"] > restarts, 10))
        self.probe.flags()
        # The board's restart is an emergency.
        self.assertTrue(self.probe.wait(lambda: self.probe.status.emergency, 10))
        self.assertTrue(self.release(30))
        path = board_file(self.sha256["MOWING_START"])
        before = self.played_count()
        # The board is back once the driver has listed its files again.
        self.play_when_there("MOWING_START")
        played = self.played_since(before, lambda e: e["kind"] == "mp3" and e["what"] == path)
        self.assertTrue(played, self.board()["sound"]["played"])
        self.assertEqual(self.board()["sound"]["definitions"], definitions)
        self.assertIn(path, self.files())

    def test_8_a_tone_of_the_login_then_no_speaker_brings_the_sounds_of_the_firmware_back(self):
        before = self.played_count()
        self.assertGreater(self.ok("sound.login_tone", {"tone": "login-opened"})["seconds"], 0)
        self.assertTrue(self.played_since(before, lambda e: e["kind"] in ("tone", "sequence")),
                        self.board()["sound"]["played"][before:])
        self.assertEqual(self.ok("sound.speaker", {"present": False}), {"speaker": "absent", "board_sounds": "pending"})
        self.assertTrue(self.until(lambda: self.board()["sound"]["definitions"] == {}, 20), self.board()["sound"])
        self.assertTrue(self.until(lambda: self.ok("sound.list")["board_sounds"] == "own", 10))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_processes_exit_cleanly_or_were_killed(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -9, -15, 130, 143])
