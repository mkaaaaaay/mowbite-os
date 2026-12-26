"""Photos of emergencies on the whole stack of sim.launch.py: the simulated Tron reports the camera stereo and
camera_shots, fake_obstacles offers hw/camera_shot for it. A bumper latches an emergency, the app releases it
(emergency.reset). Checked: the photo from just before the start comes as EMERGENCY_PHOTO with the id of the EMERGENCY
event and comes whole by emergency.image; with a person in view none is written, not even for a moment; a camera
that hangs or is gone delays neither EMERGENCY nor the release; switched off every photo goes (PHOTO_GONE).

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_emergency_photo.py
"""
import base64
import hashlib
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest

import rclpy
from mowbite_msgs.msg import (HardwareCapabilities, HardwareStatus, MqttPublish, ObstacleStatus, RobotPose, RobotState,
                              RpcError, RpcMethods, RpcRequest, RpcResponse)
from mowbite_msgs.srv import SetPose
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from obstacle_scene import person  # noqa: E402
from sim_common import (HISTORY, LATCHED, SimProbe, sim_description, sim_files, sim_program, stop_process,  # noqa: E402
                        write_json)

WORK = tempfile.mkdtemp(prefix="mowbite_emergency_photo_")
STATE, FLAGS, _, DATA = sim_files(WORK)
PHOTOS = os.path.join(DATA, "emergency_photos")
CONFIG = os.path.join(WORK, "emergency_photo.yaml")
SCENE = os.path.join(WORK, "scene.json")
# The bumper as fake_tron takes it: pressed this long, then free.
PRESS = 0.3
# The emergency on events/json after the bumper, and the release after emergency.reset, at most (s). The camera may add
# nothing to either: a hanging one is compared with this as well.
EMERGENCY_WITHIN = 2.0
RELEASE_WITHIN = 3.0
# A person 2 m ahead of the mower at the origin, and one beyond the range of the sensor (4 m), which only sees it.
PERSON = (2.0, 0.0)
FAR = (6.0, 0.0)

with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n"
            "    obstacle_sources: [\"stereo\"]\n    obstacle_mode_max: 1\n    camera_shots: true\n"
            "mowbite_logic:\n  ros__parameters:\n"
            "    geometry:\n      antenna_x: 0.098\n      antenna_y: 0.0\n")


def generate_test_description():
    write_json(SCENE, {"obstacles": []})
    return sim_description(WORK, 18858, extra_config=CONFIG, settings={"obstacle_mode": 1})


class Probe(SimProbe):
    def __init__(self):
        super().__init__("emergency_photo_probe", state=STATE, flags=FLAGS)
        self.robot = None
        self.obstacles = None
        self.capabilities = None
        self.pose = None
        self.methods = set()
        self.node.create_subscription(RobotState, "bridge/robot_state", self._set("robot"), 10)
        self.node.create_subscription(ObstacleStatus, "obstacles/status", self._set("obstacles"), 10)
        self.node.create_subscription(HardwareCapabilities, "hw/capabilities", self._set("capabilities"), LATCHED)
        self.node.create_subscription(HardwareStatus, "hw/status", self._hw, 10)
        self.node.create_subscription(RobotPose, "localization/pose", self._set("pose"), 10)
        self.node.create_subscription(RpcMethods, "bridge/rpc/methods", self._methods, HISTORY)
        self.set_pose = self.node.create_client(SetPose, "localization/set_pose")
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.action_pub = self.node.create_publisher(String, "bridge/action", 10)
        self.rpc_pub = self.node.create_publisher(RpcRequest, "bridge/rpc/request", 10)
        self.node.create_subscription(RpcResponse, "bridge/rpc/response", self._response, 10)
        self.node.create_subscription(RpcError, "bridge/rpc/error", self._error, 10)
        self.start()

    def _methods(self, msg):
        if msg.node_id == "mowbite_obstacles":
            self.methods = set(msg.methods)


def photos():
    """The files in the folder of the photos; it comes with the first one."""
    return os.listdir(PHOTOS) if os.path.isdir(PHOTOS) else []


def fake_obstacles():
    return subprocess.Popen([sim_program("fake_obstacles"), "--ros-args", "-p", f"state:={STATE}", "-p",
                             f"flags:={FLAGS}", "-p", f"scene:={SCENE}", "-p", "camera_shot:=true"])


class TestEmergencyPhoto(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.probe = Probe()
        cls.probe.flags()
        cls.fake = fake_obstacles()
        # Frames count only with a pose that has a heading.
        p = cls.probe
        request = SetPose.Request()
        request.pose.orientation.w = 1.0
        p.call(p.set_pose, request)
        assert p.wait(lambda: p.pose is not None and p.pose.heading_valid, 30), "no pose with a heading"

    @classmethod
    def tearDownClass(cls):
        if cls.fake.poll() is None:
            stop_process(cls.fake, signal.SIGINT)
        cls.probe.stop()
        rclpy.shutdown()
        shutil.rmtree(WORK, ignore_errors=True)

    def bump(self, **flags):
        """The bumper latches an emergency, with flags besides: the EMERGENCY event and how long it took (s)."""
        p = self.probe
        since = len(p.events)
        pressed = time.time()
        p.flags(bumper=1, **flags)
        event = p.event(since, "EMERGENCY", 10, emergency=True)
        took = time.time() - pressed
        time.sleep(PRESS)
        p.flags(**flags)
        self.assertIsNotNone(event, [e["type"] for e in p.events[since:]])
        return event, took

    def release(self):
        """emergency.reset once the bumper is free: how long the release took (s)."""
        p = self.probe
        since = len(p.events)
        self.assertTrue(p.wait(lambda: p.hw is not None and not p.hw.bumper, 5), "the bumper stays pressed")
        asked = time.time()
        answer = p.rpc("emergency.reset", {"client": "test"}, 10)
        self.assertIn("result", answer or {}, answer)
        self.assertIsNotNone(p.event(since, "EMERGENCY", 10, emergency=False))
        return time.time() - asked

    def download(self, name):
        data, offset = b"", 0
        while True:
            answer = self.probe.rpc("emergency.image", {"name": name, "offset": offset, "size": 4000})
            self.assertIn("result", answer or {}, answer)
            chunk = base64.b64decode(answer["result"]["data"])
            if not chunk:
                return data, answer["result"]
            data += chunk
            offset += len(chunk)

    def test_1_the_photo_of_an_emergency(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.capabilities is not None and p.capabilities.camera_shots, 60))
        self.assertTrue(p.wait(lambda: "emergency.image" in p.methods, 60), "emergency.image never offered")
        self.assertTrue(p.wait(lambda: p.obstacles is not None and p.obstacles.sight, 60), "the camera sees nothing")
        since = len(p.events)
        event, took = self.bump()
        print(f"EMERGENCY {took:.2f} s after the bumper")
        self.assertLess(took, EMERGENCY_WITHIN)
        photo = p.event(since, "EMERGENCY_PHOTO", 10, emergency_id=event["id"])
        self.assertIsNotNone(photo, [e["type"] for e in p.events[since:]])
        self.assertEqual((photo["camera_id"], photo["image"]["type"], photo["severity"]),
                         ("stereo", "image/jpeg", "info"))
        data, last = self.download(photo["image"]["name"])
        self.assertEqual(len(data), photo["image"]["bytes"])
        self.assertEqual(hashlib.sha256(data).hexdigest(), photo["image"]["sha256"])
        self.assertEqual(last["sha256"], photo["image"]["sha256"])
        # Readable by the OS alone.
        self.assertEqual(os.stat(os.path.join(PHOTOS, photo["image"]["name"])).st_mode & 0o077, 0)
        self.assertLess(self.release(), RELEASE_WITHIN)

    def test_2_with_a_person_in_view_nothing_is_written(self):
        p = self.probe
        self.addCleanup(write_json, SCENE, {"obstacles": []})
        write_json(SCENE, {"obstacles": [person(*PERSON)]})
        self.assertTrue(p.wait(lambda: p.obstacles is not None and any(t.kind == "PERSON" for t in p.obstacles.tracks),
                               20), "the person is not seen")
        self.nothing_is_written()
        write_json(SCENE, {"obstacles": [person(*FAR)]})
        self.assertTrue(p.wait(lambda: not p.obstacles.tracks, 20), "the person is still near")
        time.sleep(2.0)
        self.nothing_is_written()

    def nothing_is_written(self):
        p = self.probe
        before = set(photos())
        seen = []
        stop = threading.Event()

        def watch():
            while not stop.is_set():
                seen.extend(name for name in photos() if name not in before)
                time.sleep(0.02)
        watcher = threading.Thread(target=watch)
        watcher.start()
        since = len(p.events)
        self.bump()
        time.sleep(8.0)
        stop.set()
        watcher.join()
        self.assertEqual(seen, [])
        self.assertIsNone(p.event(since, "EMERGENCY_PHOTO", 0.1))
        self.release()

    def test_3_a_hanging_camera_holds_up_neither_the_emergency_nor_the_release(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.obstacles is not None and p.obstacles.sight, 20))
        _, normal = self.bump()
        normal_release = self.release()
        since = len(p.events)
        hung_event, hung = self.bump(camera_shot_hang=30)
        hung_release = self.release()
        print(f"EMERGENCY {normal:.2f} / {hung:.2f} s, release {normal_release:.2f} / {hung_release:.2f} s "
              "(camera answering / hanging)")
        self.assertLess(hung, EMERGENCY_WITHIN)
        self.assertLess(hung_release, RELEASE_WITHIN)
        self.assertLess(hung, normal + 0.5)
        self.assertLess(hung_release, normal_release + 0.5)
        self.assertIsNone(p.event(since, "EMERGENCY_PHOTO", 0.1, emergency_id=hung_event["id"]))

    def test_4_a_camera_that_is_gone_holds_up_nothing_either(self):
        stop_process(self.fake, signal.SIGKILL)
        _, took = self.bump()
        self.assertLess(took, EMERGENCY_WITHIN)
        self.assertLess(self.release(), RELEASE_WITHIN)
        type(self).fake = fake_obstacles()

    def test_5_switched_off_every_photo_goes(self):
        p = self.probe
        kept = [name for name in photos() if name.endswith(".jpg")]
        self.assertTrue(kept, "no photo from test 1")
        answer = p.rpc("params.set", {"params": {"/logic/emergency_photos": 0}})
        self.assertIn("result", answer or {}, answer)
        self.assertTrue(p.wait(lambda: not any(n.endswith(".jpg") for n in photos()), 10), photos())
        gone = p.rpc("emergency.image", {"name": kept[0]})
        data = ((gone or {}).get("error") or {}).get("data") or {}
        self.assertEqual((data.get("event"), data.get("reason")), ("EMERGENCY_IMAGE_REFUSED", "PHOTO_GONE"), gone)
        self.assertTrue(p.wait(lambda: p.obstacles is not None and p.obstacles.sight, 20))
        since = len(p.events)
        self.bump()
        time.sleep(4.0)
        self.assertIsNone(p.event(since, "EMERGENCY_PHOTO", 0.1))
        self.release()


if __name__ == "__main__":
    unittest.main()
