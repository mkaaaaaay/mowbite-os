"""Going on with the open job by itself (G99) in the simulation: the whole stack of sim.launch.py, a plan of the
schedule with dark 1 and an end, so the time of day does not matter. Home for a low battery the mower tells that it
goes on (DOCKING resume auto, waiting of robot_state, system.hold and os-session.json), and once the battery is full it
does after an announcement, with the same job and watched by the schedule again. Mowed only briefly twice in a row it
stays home. After a new plan and rain a pause ends the wait, and so do a stop at rest, the schedule switched off and the
hold of an update. A start refused for rain right beside the station ends at home: it waits there for someone, announces
the drive and docks by itself (G100).

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_continue.py
"""
import json
import math
import os
import shutil
import sys
import tempfile
import time
import unittest

import rclpy
from mowbite_msgs.msg import ClockStatus, HardwareStatus, MapStatus, MqttPublish, RobotPose, RobotState
from mowbite_msgs.msg import RpcError, RpcRequest, RpcResponse
from mowbite_msgs.srv import RemoteStop, ReplaceMap
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import LATCHED, SimProbe, read_json, schedule_allowed, sim_description, sim_files  # noqa: E402

WORK = tempfile.mkdtemp(prefix="mowbite_continue_")
STATE, FLAGS, RX, DATA = sim_files(WORK)
SESSION = os.path.join(DATA, "os-session.json")
# The yard and the station of test_schedule.py, with a patch that takes longer than the test mows.
YARD = [(-0.5, -4.0), (8.0, -4.0), (8.0, 4.0), (-0.5, 4.0)]
PATCH = [(0.8, -3.5), (7.6, -3.5), (7.6, 3.5), (0.8, 3.5)]
DOCKED = [-1.0, 0.0, 0.0]
GARDEN = {"frame": "utm", "areas": [{"id": "yard", "properties": {"type": "nav", "name": "Yard"},
                     "outline": [{"x": x, "y": y} for x, y in YARD]},
                    {"id": "patch", "properties": {"type": "mow", "name": "Patch", "outline_count": 1},
                     "outline": [{"x": x, "y": y} for x, y in PATCH]}],
          "docking_stations": [{"id": "dock", "position": {"x": -1.0, "y": 0.0}, "heading": math.pi}]}
# Below the empty voltage of the Tron (21.0 V) for its whole window of 20 s.
EMPTY = {"battery_voltage": 20.5, "battery_percentage": 10}
FULL = {"battery_percentage": 100}
RAIN_CHECK = 20
# s until a mower nobody attends to goes home (15 min as delivered).
UNATTENDED = 20


def config():
    path = schedule_allowed(WORK)
    with open(path) as f:
        text = f.read()
    head = "\nmowbite_logic:\n  ros__parameters:\n"
    assert text.count(head) == 1
    with open(path, "w") as f:
        f.write(text.replace(head, f"{head}    unattended_wait: {UNATTENDED}.0\n"))
    return path


def generate_test_description():
    return sim_description(WORK, 18904, settings={"auto_continue": 1, "rain_mode": 1, "rain_check_seconds": RAIN_CHECK},
                           extra_config=config())


class Probe(SimProbe):
    truth_tries = 5

    def __init__(self):
        super().__init__("continue_probe", state=STATE, flags=FLAGS, log=RX)
        self.status = None
        self.pose = None
        self.robot = None
        self.clock = None
        self.node.create_subscription(MapStatus, "map/status", self._set("status"), LATCHED)
        self.node.create_subscription(String, "map/json", self._map, LATCHED)
        self.node.create_subscription(RobotPose, "localization/pose", self._set("pose"), 10)
        self.node.create_subscription(RobotState, "bridge/robot_state", self._set("robot"), 10)
        self.node.create_subscription(HardwareStatus, "hw/status", self._set("hw"), 10)
        self.node.create_subscription(ClockStatus, "time/clock", self._set("clock"), LATCHED)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.rpc_pub = self.node.create_publisher(RpcRequest, "bridge/rpc/request", 10)
        self.node.create_subscription(RpcResponse, "bridge/rpc/response", self._response, 10)
        self.node.create_subscription(RpcError, "bridge/rpc/error", self._error, 10)
        self.replace_map = self.node.create_client(ReplaceMap, "map/replace")
        self.stop_client = self.node.create_client(RemoteStop, "safety/stop")
        self.start()

    def state(self):
        with self.lock:
            return self.robot.current_state if self.robot else None

    def waits_for(self):
        with self.lock:
            return self.robot.waiting_for if self.robot else None


class TestContinue(unittest.TestCase):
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

    def result(self, method, params):
        answer = self.probe.rpc(method, params)
        self.assertIn("result", answer or {}, answer)
        return answer["result"]

    def plan(self):
        """The plan of the next whole minute, mowing for a few seconds; the index of the events since."""
        p = self.probe
        at = math.ceil((time.time() + 5.0) / 60.0) * 60
        since = len(p.events)
        self.result("schedule.set", {"schedule": {
            "enabled": 1, "tz": "UTC0", "min_battery": 50,
            "plans": [{"days": [1, 2, 3, 4, 5, 6, 7], "time": time.strftime("%H:%M", time.gmtime(at)), "dark": 1,
                       "end": time.strftime("%H:%M", time.gmtime(at + 6 * 3600))}]}})
        self.assertIsNotNone(p.event(since, "SCHEDULE_START", at - time.time() + 10), p.events[since:])
        self.mows(since)
        return since

    def mows(self, since):
        p = self.probe
        self.assertIsNotNone(p.event(since, "STATE", 120, state="MOWING"), p.events[since:])
        self.assertTrue(p.wait(lambda: p.truth()["x"] > 0.5, 60), p.truth())

    def home(self, since, reason, resume):
        p = self.probe
        docking = p.event(since, "DOCKING", RAIN_CHECK + 20)
        self.assertIsNotNone(docking, p.events[since:])
        self.assertEqual((docking["reason"], docking["resume"]), (reason, resume), docking)
        self.assertIsNotNone(p.event(since, "DOCKED", 150), p.events[since:])
        self.assertTrue(p.wait(lambda: p.state() == "IDLE", 5), p.state())

    def stays(self, seconds):
        """On the station, without an announcement."""
        p = self.probe
        since = len(p.events)
        time.sleep(seconds)
        self.assertEqual([e for e in p.events[since:] if e["type"] in ("CONTINUE_START", "SCHEDULE_START")], [])
        self.assertEqual(p.state(), "IDLE")
        self.assertTrue(p.hw.dock_contact)

    def test_01_on_the_station_with_a_safe_clock(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.clock is not None, 60), "no time/clock")
        self.assertTrue(p.clock.ok, p.clock.reason)
        self.assertTrue(p.wait(lambda: p.status is not None and p.status.datum_state != MapStatus.DATUM_UNKNOWN, 30),
                        "the map never learnt the datum")
        request = ReplaceMap.Request()
        request.map = json.dumps(GARDEN)
        self.assertTrue(p.call(p.replace_map, request).success)
        self.assertTrue(p.wait(lambda: p.map and p.map["docking_stations"], 10), "the map did not come")
        time.sleep(0.5)
        self.assertTrue(p.wait(lambda: p.pose and p.pose.position_accuracy < 0.03, 40), "no RTK position")
        since = len(p.events)
        p.flags(place=DOCKED)
        self.assertTrue(p.wait(lambda: p.hw and p.hw.dock_contact, 10), "no contact on the station")
        self.assertTrue(p.wait(lambda: p.pose and p.pose.position_accuracy <= 0.03 and abs(p.pose.x + 1.0) < 0.05,
                               30), "no RTK position there")
        p.flags()
        self.assertIsNotNone(p.event(since, "DOCKED", 30), p.events[since:])

    def test_02_full_again_it_goes_on_with_the_job(self):
        p = self.probe
        since = self.plan()
        job = p.robot.job_id
        self.assertNotEqual(job, "")
        p.flags(**EMPTY)
        self.home(since, "BATTERY_LOW", "auto")
        self.assertTrue(p.wait(lambda: p.waits_for() == "charge", 5), p.waits_for())
        self.assertEqual(p.robot.waiting_from, 0)
        self.assertGreater(p.robot.waiting_until, time.time())
        self.assertEqual(self.result("system.hold", {})["waiting"],
                         {"for": "charge", "since": p.robot.waiting_since, "from": None,
                          "until": p.robot.waiting_until})
        self.assertTrue(p.wait(lambda: (read_json(SESSION, tries=5) or {}).get("waiting") is True, 5))
        # The rest of the job is planned for this blade; the other dimensions still change.
        geometry = self.result("robot.geometry.get", {})
        self.assertEqual([size["id"] for size in geometry["blade_sizes"]], ["small", "large"])
        refused = p.rpc("robot.geometry.set", {"version": geometry["version"],
                                               "settings": {"mower_width": geometry["blade_sizes"][0]["value"]}})
        self.assertEqual(((refused or {}).get("error") or {}).get("data", {}).get("reason"), "JOB_OPEN", refused)
        same = self.result("robot.geometry.set", {"version": geometry["version"], "confirm": ["mower_width"]})
        self.assertEqual(same["version"], geometry["version"])
        # No path depends on the wheels.
        self.assertEqual(([wheels["id"] for wheels in geometry["wheel_sets"]], geometry["wheel_set"]),
                         (["old", "new"], None))
        said = self.result("robot.geometry.set", {"version": geometry["version"], "wheel_set": "new"})
        self.assertEqual((said["wheel_set"], said["settings"]), ("new", same["settings"]))
        self.stays(15.0)
        # Full: the current ends, 10 s later (charge_lost_time) the announcement.
        since = len(p.events)
        p.flags(**FULL)
        start = p.event(since, "CONTINUE_START", 40)
        self.assertIsNotNone(start, p.events[since:])
        self.assertEqual((start["after"], start["seconds"], start["resume"]), ("charge", 10, "auto"), start)
        self.assertEqual(p.state(), "IDLE")
        self.mows(since)
        self.assertEqual(p.robot.job_id, job)
        self.assertEqual(p.waits_for(), "")
        types = [e["type"] for e in p.events[since:]]
        self.assertNotIn("CONTINUE_CANCELED", types)
        self.assertNotIn("SCHEDULE_START", types)
        self.assertTrue(p.wait(lambda: (read_json(SESSION, tries=5) or {}).get("waiting") is False, 5))
        # One start in the log of the schedule.
        entries = self.result("schedule.log", {"limit": 100})["entries"]
        self.assertEqual([e["what"] for e in entries].count("started"), 1, entries)

    def test_03_mowed_briefly_twice_it_stays_home(self):
        p = self.probe
        since = len(p.events)
        self.assertEqual(p.state(), "MOWING")
        p.flags(**EMPTY)
        self.home(since, "BATTERY_LOW", "user")
        self.assertEqual(p.waits_for(), "")
        p.flags(**FULL)
        self.stays(30.0)

    def test_04_a_pause_ends_the_wait_for_dry_weather(self):
        p = self.probe
        since = self.plan()
        p.flags(rain=1, **FULL)
        self.home(since, "RAIN", "auto")
        self.assertTrue(p.wait(lambda: p.waits_for() == "rain", 5), p.waits_for())
        p.flags(**FULL)
        # Dry: earliest rain_delay_minutes after the last drop.
        self.assertTrue(p.wait(lambda: p.robot.waiting_from > time.time() + 1700, 20), p.robot.waiting_from)
        since = len(p.events)
        self.result("mowing.pause", {"client": "test"})
        canceled = p.event(since, "CONTINUE_CANCELED", 3)
        self.assertIsNotNone(canceled, p.events[since:])
        self.assertEqual((canceled["source"], canceled["resume"]), ("rpc", "user"), canceled)
        self.assertTrue(p.wait(lambda: p.waits_for() == "", 3), p.waits_for())

    def test_04b_a_stop_at_rest_ends_it(self):
        p = self.probe
        since = self.plan()
        p.flags(**EMPTY)
        self.home(since, "BATTERY_LOW", "auto")
        self.assertTrue(p.wait(lambda: p.waits_for() == "charge", 5), p.waits_for())
        self.assertTrue(p.wait(lambda: p.hw.wheels_at_rest and p.hw.blade_at_rest, 10), p.hw)
        time.sleep(1.5)
        since = len(p.events)
        answer = p.call(p.stop_client, RemoteStop.Request(client="test"))
        self.assertTrue(answer and answer.at_rest, answer)
        canceled = p.event(since, "CONTINUE_CANCELED", 3)
        self.assertIsNotNone(canceled, p.events[since:])
        self.assertEqual((canceled["source"], canceled["resume"]), ("rpc", "user"), canceled)
        self.assertFalse(p.hw.emergency, p.hw)
        p.flags(**FULL)
        self.stays(25.0)

    def test_05_the_schedule_switched_off_ends_it(self):
        p = self.probe
        since = self.plan()
        p.flags(**EMPTY)
        self.home(since, "BATTERY_LOW", "auto")
        since = len(p.events)
        self.result("schedule.set", {"schedule": {"enabled": 0}})
        canceled = p.event(since, "CONTINUE_CANCELED", 5)
        self.assertIsNotNone(canceled, p.events[since:])
        self.assertEqual((canceled["source"], canceled["resume"]), ("schedule", "user"), canceled)
        p.flags(**FULL)
        self.stays(25.0)

    def test_06_the_hold_of_an_update_ends_it(self):
        p = self.probe
        since = self.plan()
        p.flags(**EMPTY)
        self.home(since, "BATTERY_LOW", "auto")
        since = len(p.events)
        self.assertGreater(self.result("system.hold", {"seconds": 60})["hold_until"], 0)
        canceled = p.event(since, "CONTINUE_CANCELED", 3, source="hold")
        self.assertIsNotNone(canceled, p.events[since:])
        self.assertIsNone(self.result("system.hold", {"seconds": 0})["waiting"])
        p.flags(**FULL)
        self.stays(25.0)
        self.assertEqual(self.result("system.hold", {"seconds": 0})["hold_until"], 0)

    def test_07_refused_beside_the_station_it_goes_home_when_nobody_comes(self):
        p = self.probe
        since = len(p.events)
        self.result("schedule.set", {"schedule": {"enabled": 0, "tz": "UTC0", "min_battery": 50, "plans": []}})
        self.result("mowing.start", {"client": "test"})
        self.assertTrue(p.wait(lambda: not p.hw.dock_contact, 60), p.events[since:])
        p.flags(rain=1, **FULL)
        refused = p.event(since, "MOWING_REFUSED", 60)
        self.assertIsNotNone(refused, p.events[since:])
        self.assertEqual(refused["reason"], "RAIN", refused)
        self.assertTrue(p.wait(lambda: p.waits_for() == "unattended", 5), p.waits_for())
        self.assertEqual(p.state(), "IDLE")
        start = p.event(since, "HOME_START", UNATTENDED + 15)
        self.assertIsNotNone(start, p.events[since:])
        self.assertEqual((start["paused_reason"], start["seconds"], start["resume"]), ("RAIN", 30, "user"), start)
        # A command stops the announcement, and the time begins anew.
        p.rpc("mowing.pause", {"client": "test"})
        self.assertIsNotNone(p.event(since, "HOME_CANCELED", 3, source="rpc"), p.events[since:])
        since = len(p.events)
        self.assertIsNotNone(p.event(since, "HOME_START", UNATTENDED + 15), p.events[since:])
        self.home(since, "UNATTENDED", "user")
        self.assertEqual(p.waits_for(), "")
        p.flags(**FULL)
        self.stays(15.0)
