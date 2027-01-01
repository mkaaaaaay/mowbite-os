"""Docking in the simulation (stage 4, step 3): the whole stack of sim.launch.py with the station of fake_tron and in
the map. A job started on the station undocks, mows a small patch and docks after JOB_COMPLETE; abort_mowing docks as
well, and so does docking.start from IDLE in the field. On the way the mower backs along the line of the station, stops
at the gate, creeps onto the contacts and stops at the first raw contact: after it the driver sends three zero frames
and then nothing while it stands (G18). docking.start is refused with the reason in the data of the error and as
DRIVE_REFUSED; abort_docking and an emergency stop it without DOCKING_FAILED; a station 4 cm beside its place in the
map gets DOCKING_RETRY and DOCKING_FAILED (docking_retry_count of params.set), the mower waits at the approach point.
DOCKED comes only once the charge current held on the contacts (G19): contacts that do not charge fail the try with
NO_CHARGE_CURRENT, the way out begins after Charge 0, and the last try leaves the mower on them; a current that comes later
docks it after all, as does a nearly full battery with the contact alone. Taken off the station by hand it tells
CHARGING_LOST. RTK lost after the gate: the mower goes on by dead reckoning no farther than the contact stretch, at
contact_speed with the blade off, and stands while the accuracy is worse than max_position_accuracy. Lifted after a
minute on the station it raises the alarm moved, carried 40 m off taken (alarm.get with the position, alarm.json),
alarm.clear ends it; within alarm.pause nothing raises it.

MOWBITE_DOCK_RATE=20 instead counts how many of 20 tries dock with the faults of a real Tron in fake_tron (RTK noise, a
late fix, wheels reporting too little, a dead band, slip): a first answer to open question 10, for the simulation only.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_dock.py
"""
import functools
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
from mowbite_msgs.msg import HardwareStatus, MapStatus, MqttPublish, RobotPose, RobotState, RpcError, RpcRequest
from mowbite_msgs.msg import RpcResponse
from mowbite_msgs.srv import DriveTo, ReplaceMap
from std_msgs.msg import Bool, String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import (LATCHED, REAL_FAULTS, SimProbe, host_packets, last_time, moving, sim_description,  # noqa: E402
                        sim_files, wait_until)

RATE = int(os.environ.get("MOWBITE_DOCK_RATE") or 0)
FAULTS = REAL_FAULTS if RATE else {}

WORK = tempfile.mkdtemp(prefix="mowbite_dock_")
STATE, FLAGS, RX, DATA = sim_files(WORK)
CONFIG = os.path.join(WORK, "dock.yaml")
START = "mowing.start"
ABORT_MOWING = "mowing.abort"
ABORT = "docking.abort"

# A yard to drive in from 0.5 m in front of the station, and a small patch in it to mow. The station: the docked mower
# at (-1, 0), backing in going west; the line onto it begins at (-0.2, 0), the gate at (-0.75, 0).
YARD = [(-0.5, -2.0), (4.0, -2.0), (4.0, 2.0), (-0.5, 2.0)]
PATCH = [(1.0, -0.5), (2.6, -0.5), (2.6, 0.5), (1.0, 0.5)]
DOCKED = [-1.0, 0.0, 0.0]
NO_ALARM = {"state": "none", "since": None, "position": None, "reason": None, "distance": None, "limit": None,
            "watch": "none", "paused_until": None, "siren": False, "light": False, "photos": None,
            "mobile": False, "report": None, "code": None, "code_presses": 0}


def history():
    """The tries of docking in data_dir, oldest first."""
    try:
        with open(os.path.join(DATA, "docking_history.jsonl")) as f:
            return [json.loads(line) for line in f]
    except FileNotFoundError:
        return []


def garden(station=True, yard=YARD):
    return {"frame": "utm", "areas": [{"id": "yard", "properties": {"type": "nav", "name": "Yard"},
                       "outline": [{"x": x, "y": y} for x, y in yard]},
                      {"id": "patch", "properties": {"type": "mow", "name": "Patch", "outline_count": 1},
                       "outline": [{"x": x, "y": y} for x, y in PATCH]}],
            "docking_stations": [{"id": "dock", "position": {"x": -1.0, "y": 0.0}, "heading": math.pi}]
            if station else []}


with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n    allow_blade: true\n"
            # The antenna of fake_tron, as in sim.yaml, which this file replaces.
            "mowbite_logic:\n  ros__parameters:\n    dock_guide: none\n"
            "    geometry:\n      antenna_x: 0.098\n      antenna_y: 0.0\n"
            # The station of sim.yaml.
            "fake_tron:\n  ros__parameters:\n    dock: [-1.0, 0.0, 180.0]\n    dock_contact_x: -0.10\n"
            # No speaker here: mowbite_sound would tell each second that the tone of docking does not play.
            "mowbite_sound:\n  ros__parameters:\n    output: none\n")


def generate_test_description():
    return sim_description(WORK, 18838, extra_config=CONFIG)


received = functools.partial(host_packets, RX)
sim_time = functools.partial(last_time, RX)


class Probe(SimProbe):
    truth_tries = 5
    faults = FAULTS

    def __init__(self):
        super().__init__("dock_probe", state=STATE, flags=FLAGS, log=RX)
        self.status = None
        self.pose = None
        self.robot = None
        self.node.create_subscription(MapStatus, "map/status", self._set("status"), LATCHED)
        self.node.create_subscription(String, "map/json", self._map, LATCHED)
        self.node.create_subscription(RobotPose, "localization/pose", self._set("pose"), 10)
        self.node.create_subscription(RobotState, "bridge/robot_state", self._set("robot"), 10)
        self.node.create_subscription(HardwareStatus, "hw/status", self._set("hw"), 10)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.node.create_subscription(RpcResponse, "bridge/rpc/response", self._response, 10)
        self.node.create_subscription(RpcError, "bridge/rpc/error", self._error, 10)
        self.action_pub = self.node.create_publisher(String, "bridge/action", 10)
        self.rpc_pub = self.node.create_publisher(RpcRequest, "bridge/rpc/request", 10)
        self.replace_map = self.node.create_client(ReplaceMap, "map/replace")
        self.drive_to = self.node.create_client(DriveTo, "logic/drive_to")
        # mowbite_sound has no output here: the probe tells whether the tone of docking plays, from a thread of its own
        # every 0.5 s (the logic counts it for 3 s; a timer of the busy probe executor came too late).
        self.tone = False
        self.tone_pub = self.node.create_publisher(Bool, "sound/docking_tone", LATCHED)

        def tell_tone():
            while rclpy.ok():
                self.tone_pub.publish(Bool(data=self.tone))
                time.sleep(0.5)

        threading.Thread(target=tell_tone, daemon=True).start()
        self.start()

    def replace(self, station=True, yard=YARD):
        request = ReplaceMap.Request()
        request.map = json.dumps(garden(station, yard))
        answer = self.call(self.replace_map, request)
        assert answer.success, answer.message
        assert self.wait(lambda: self.map and bool(self.map["docking_stations"]) == station
                         and self.map["areas"][0]["outline"][0]["x"] == yard[0][0], 10), "the map did not come"
        # The logic gets map/json at the same time as the probe, give it a moment.
        time.sleep(0.5)

    def put_on_the_station(self, **flags):
        """Carried onto the contacts; waits for the debounced contact, an RTK position fit for the check and the DOCKED
        of the charge confirmed there."""
        since = len(self.events)
        self.flags()
        time.sleep(0.3)
        self.flags(place=DOCKED, **flags)
        assert self.wait(lambda: self.hw and self.hw.dock_contact, 10), "no contact on the station"
        assert self.wait(lambda: self.pose and self.pose.position_accuracy_at_heading <= 0.03
                         and abs(self.pose.x + 1.0) < 0.05, 30), "no RTK position there"
        assert self.wait(lambda: self.robot and self.robot.current_state == "IDLE", 10)
        self.flags(**flags)
        assert self.event(since, "DOCKED", 20), "no DOCKED on the station"

    def drive(self, x, y):
        """logic/drive_to (from the station after undocking): the end of the drive once it arrived, else None."""
        request = DriveTo.Request()
        request.x, request.y = x, y
        since = len(self.events)
        # Right after docking the follower may still be letting go of its last path: the logic refuses for a moment.
        for _ in range(10):
            answer = self.call(self.drive_to, request)
            if answer.success or "still stopping" not in answer.message:
                break
            time.sleep(0.3)
        if not answer.success:
            return None
        end = self.event(since, "DRIVE", 90, phase="end")
        return end if end and end.get("arrived") else None


def g18(test, rx, docked_at, stood_until):
    """After the last wheel command onto the contacts three zero frames, then no SpeedData while the mower stands."""
    last = max(i for i, e in enumerate(rx) if moving(e))
    test.assertLess(rx[last]["speed"][0], 0.0, rx[last])
    after = [e for e in rx[last + 1:] if "speed" in e]
    test.assertEqual(len(after), 3, after)
    test.assertTrue(all(e["speed"] == [0.0, 0.0] for e in after), after)
    test.assertLess(after[-1]["t"], docked_at, (after, docked_at))
    test.assertGreater(stood_until - docked_at, 4.0)


def going_home(test, events):
    """Sent home by hand: exactly one event DOCKING MANUAL (api 5), before STATE DOCKING."""
    going = [e for e in events if e["type"] == "DOCKING" or (e["type"] == "STATE" and e["state"] == "DOCKING")]
    test.assertEqual([e["type"] for e in going[:2]], ["DOCKING", "STATE"], going)
    test.assertEqual((going[0]["reason"], going[0]["severity"], going[0]["resume"]), ("MANUAL", "info", "user"))
    test.assertEqual(len([e for e in events if e["type"] == "DOCKING"]), 1, events)


class Base(unittest.TestCase):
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

    def assert_still(self, seconds=1.0):
        # The state file comes 5 times a second: only a sample written after this call shows the mower now.
        p = self.probe
        written = p.truth()["t"]
        self.assertTrue(p.wait(lambda: p.truth()["t"] != written, 2))
        before = p.truth()
        time.sleep(seconds)
        after = self.probe.truth()
        self.assertLess(math.hypot(after["x"] - before["x"], after["y"] - before["y"]), 0.005, (before, after))

    def on_the_station(self):
        truth = self.probe.truth()
        self.assertAlmostEqual(truth["x"], -1.0, delta=0.01)
        self.assertLess(abs(truth["y"]), 0.02, truth)
        self.assertTrue(truth["dock_ok"], truth)

    def ready(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.status is not None and p.status.datum_state != MapStatus.DATUM_UNKNOWN, 30),
                        "the map never learnt the datum")
        p.replace()
        self.assertTrue(p.wait(lambda: p.pose and p.pose.position_accuracy < 0.03, 40), "no RTK position")
        p.put_on_the_station()


@unittest.skipIf(RATE, "the rate only")
class TestDock(Base):
    def test_01_on_the_station(self):
        self.ready()

    def test_02_a_job_from_the_station_ends_docked(self):
        p = self.probe
        sim_since = sim_time()
        since, _ = p.started(lambda: p.act(START))
        self.assertIsNotNone(p.event(since, "UNDOCKED", 30), p.events[since:])
        self.assertIsNotNone(p.event(since, "JOB_COMPLETE", 600), p.events[since:])
        docking_from = len(p.events)
        docked = p.event(since, "DOCKED", 120)
        self.assertIsNotNone(docked, p.events[docking_from:])
        docked_at = sim_time()
        self.assertFalse(docked.get("reason"), docked)
        self.assertIsNotNone(p.event(docking_from, "STATE", 5, state="IDLE"))
        after = p.events[since:]
        states = [e["state"] for e in after if e["type"] == "STATE"]
        self.assertEqual(states[:2], ["UNDOCKING", "MOWING"], states)
        self.assertEqual(states[-2:], ["DOCKING", "IDLE"], states)
        self.assertFalse([e for e in after if e["type"] in ("DOCKING_RETRY", "DOCKING_FAILED", "UNDOCKING_FAILED")],
                         after)
        # Home after JOB_COMPLETE without an event DOCKING, as OpenMower.
        self.assertNotIn("DOCKING", [e["type"] for e in after])
        self.on_the_station()
        # Backwards onto the station: never faster than docking_speed, the last stretch at contact_speed.
        time.sleep(5.0)
        rx = received(sim_since)
        start = next(e["t"] for e in rx if e["t"] >= docked_at - 60 and moving(e) and e["speed"][0] < 0)
        back = [e for e in rx if e["t"] >= start and moving(e)]
        self.assertTrue(all(e["speed"][0] >= -0.1 - 1e-3 for e in back), back[:3])
        last = [e["speed"][0] for e in back if e["t"] >= back[-1]["t"] - 2.0]
        self.assertTrue(all(-0.06 - 1e-3 <= v <= 0 for v in last), last)
        g18(self, rx, docked_at, sim_time())
        # Charging since the debounced contact; DOCKED once the charge current held 5 s.
        charge_on = next((e["t"] for e in rx if e.get("charge") == 1 and e["t"] >= start), None)
        self.assertIsNotNone(charge_on, rx[-20:])
        self.assertGreaterEqual(docked_at - charge_on, 5.0, (charge_on, docked_at))
        self.assertTrue(p.wait(lambda: p.hw.battery_current < 0, 5), p.hw.battery_current)

    def test_03_abort_mowing_docks(self):
        p = self.probe
        since = len(p.events)
        p.act(START)
        self.assertIsNotNone(p.event(since, "STATE", 30, state="MOWING"), p.events[since:])
        time.sleep(3.0)
        p.act(ABORT_MOWING)
        self.assertIsNotNone(p.event(since, "STATE", 5, state="DOCKING"), p.events[since:])
        self.assertIsNotNone(p.event(since, "DOCKED", 120), p.events[since:])
        types = [e["type"] for e in p.events[since:]]
        self.assertNotIn("JOB_COMPLETE", types)
        going_home(self, p.events[since:])
        self.on_the_station()

    def test_04_docking_start_from_the_field(self):
        p = self.probe
        answer = p.rpc("docking.start")
        self.assertEqual(answer["error"]["code"], -32600, answer)
        self.assertEqual(answer["error"]["data"]["reason"], "ALREADY_THERE", answer)
        self.assertIsNotNone(p.drive(1.5, 0.8), "the drive did not end")
        # Refused: no station in the map, then the line beginning outside of the areas.
        p.replace(station=False)
        since = len(p.events)
        answer = p.rpc("docking.start")
        self.assertEqual(answer["error"]["data"]["reason"], "NO_DOCK", answer)
        refused = p.event(since, "DRIVE_REFUSED", 5, reason="NO_DOCK")
        self.assertIsNotNone(refused, p.events[since:])
        self.assertEqual((refused["severity"], refused["resume"]), ("warning", "user"))
        p.replace(yard=[(0.0, -2.0), (4.0, -2.0), (4.0, 2.0), (0.0, 2.0)])
        answer = p.rpc("docking.start")
        self.assertEqual(answer["error"]["data"]["reason"], "DOCK_UNREACHABLE", answer)
        self.assertEqual(answer["error"]["data"]["distance"], 0.8, answer)
        self.assertEqual(p.robot.current_state, "IDLE")
        p.replace()
        since = len(p.events)
        answer = p.rpc("docking.start")
        self.assertEqual(answer, {"result": {"state": "DOCKING", "sub_state": ""}})
        self.assertIsNotNone(p.event(since, "STATE", 5, state="DOCKING"))
        self.assertIsNotNone(p.event(since, "DOCKED", 120), p.events[since:])
        going_home(self, p.events[since:])
        self.on_the_station()

    def test_05_abort_docking(self):
        p = self.probe
        before = len(p.events)
        self.assertIsNotNone(p.drive(1.5, -0.8), "the drive did not end")
        # A request right after DOCKED is refused for a moment, it does not fail the undocking.
        self.assertNotIn("UNDOCKING_FAILED", [e["type"] for e in p.events[before:]])
        since = len(p.events)
        self.assertEqual(p.rpc("docking.start"), {"result": {"state": "DOCKING", "sub_state": ""}})
        # On the line, backwards.
        self.assertTrue(p.wait(lambda: p.truth()["x"] < -0.3, 90), p.events[since:])
        p.act(ABORT)
        self.assertIsNotNone(p.event(since, "STATE", 3, state="IDLE"), p.events[since:])
        time.sleep(0.5)
        self.assert_still()
        types = [e["type"] for e in p.events[since:]]
        self.assertNotIn("DOCKING_FAILED", types)
        self.assertNotIn("DOCKED", types)

    def test_06_an_emergency_while_docking(self):
        p = self.probe
        since = len(p.events)
        # From where abort_docking left it, on the line: out to the approach point first.
        self.assertEqual(p.rpc("docking.start"), {"result": {"state": "DOCKING", "sub_state": ""}})
        self.assertTrue(p.wait(lambda: p.truth()["x"] < -0.4 and p.truth()["linear"] < 0, 60), p.events[since:])
        p.flags(stop=1)
        self.assertIsNotNone(p.event(since, "EMERGENCY", 3, emergency=True), p.events[since:])
        self.assertIsNotNone(p.event(since, "STATE", 3, state="IDLE"), p.events[since:])
        self.assert_still()
        p.flags()
        p.act("emergency.reset")
        self.assertTrue(p.wait(lambda: not p.robot.emergency, 5))
        # It never goes on by itself.
        self.assert_still(3.0)
        types = [e["type"] for e in p.events[since:]]
        self.assertNotIn("DOCKING_FAILED", types)
        self.assertEqual(p.robot.current_state, "IDLE")

    def test_07_a_station_beside_its_place_in_the_map(self):
        p = self.probe
        answer = p.rpc("params.set", {"params": {"/logic/docking_retry_count": 1}})
        self.assertEqual(answer, {"result": {"/logic/docking_retry_count": 1}})
        p.flags(dock_shift_y=0.04)
        sim_since, since = sim_time(), len(p.events)
        self.assertEqual(p.rpc("docking.start"), {"result": {"state": "DOCKING", "sub_state": ""}})
        # Running up against the station on the contact stretch: twice back to the start of the line, then the try
        # counts, and in the next one at once (the corrections count for the whole docking).
        retry = p.event(since, "DOCKING_RETRY", 120)
        self.assertIsNotNone(retry, p.events[since:])
        realigns = [e for e in p.events[since:] if e["type"] == "DOCKING_REALIGN"]
        self.assertEqual([(e["cause"], e["correction"]) for e in realigns], [("runup", 1), ("runup", 2)], realigns)
        self.assertEqual((retry["reason"], retry["attempts"]), ("dock_failed", 1), retry)
        self.assertEqual((retry["severity"], retry["resume"]), ("warning", "auto"))
        self.assertIn("running up against something", retry["message"])
        failed = p.event(since, "DOCKING_FAILED", 120)
        self.assertIsNotNone(failed, p.events[since:])
        self.assertEqual((failed["reason"], failed["attempts"]), ("dock_failed", 2), failed)
        self.assertEqual(len([e for e in p.events[since:] if e["type"] == "DOCKING_REALIGN"]), 2)
        self.assertEqual((failed["severity"], failed["resume"]), ("error", "user"))
        self.assertIsNotNone(p.event(since, "STATE", 5, state="IDLE"))
        # It waits at the approach point, without contact; it pushed no faster than contact_speed at the station.
        truth = p.truth()
        self.assertLess(math.hypot(truth["x"] + 0.2, truth["y"]), 0.15, truth)
        self.assertFalse(truth["dock_ok"], truth)
        rx = received(sim_since)
        self.assertTrue(all(e["speed"][0] >= -0.1 - 1e-3 for e in rx if moving(e)))
        self.assertNotIn("DOCKED", [e["type"] for e in p.events[since:]])
        p.flags()
        answer = p.rpc("params.set", {"params": {"/logic/docking_retry_count": 4}})
        self.assertEqual(answer, {"result": {"/logic/docking_retry_count": 4}})

    def test_08_contacts_that_do_not_charge(self):
        p = self.probe
        answer = p.rpc("params.set", {"params": {"/logic/docking_retry_count": 1}})
        self.assertEqual(answer, {"result": {"/logic/docking_retry_count": 1}})
        p.flags(charge_current=0.0)
        sim_since, since = sim_time(), len(p.events)
        self.assertEqual(p.rpc("docking.start"), {"result": {"state": "DOCKING", "sub_state": ""}})
        retry = p.event(since, "DOCKING_RETRY", 150)
        self.assertIsNotNone(retry, p.events[since:])
        self.assertEqual((retry["reason"], retry["attempts"]), ("NO_CHARGE_CURRENT", 1), retry)
        self.assertEqual((retry["severity"], retry["resume"]), ("warning", "auto"))
        self.assertEqual(retry["limit"], 0.5, retry)
        self.assertIn("no charge current on the contacts within 20 s", retry["message"])
        failed = p.event(since, "DOCKING_FAILED", 150)
        self.assertIsNotNone(failed, p.events[since:])
        self.assertEqual((failed["reason"], failed["attempts"]), ("NO_CHARGE_CURRENT", 2), failed)
        self.assertEqual((failed["severity"], failed["resume"]), ("error", "user"))
        self.assertIsNotNone(p.event(since, "STATE", 5, state="IDLE"))
        # The last try left it on the contacts.
        self.on_the_station()
        self.assertNotIn("DOCKED", [e["type"] for e in p.events[since:]])
        # The way out of the first try began only after Charge 0 (G19): by the order in the log, both can come
        # within the same ms.
        rx = received(sim_since)
        charge_on = next(i for i, e in enumerate(rx) if e.get("charge") == 1)
        out = next(i for i, e in enumerate(rx) if i > charge_on and moving(e) and e["speed"][0] > 0)
        self.assertTrue([e for e in rx[charge_on:out] if e.get("charge") == 0], rx[max(charge_on, out - 40):out + 1])
        # The charge comes after all: DOCKED, and it stays IDLE.
        since = len(p.events)
        p.flags()
        self.assertIsNotNone(p.event(since, "DOCKED", 20), p.events[since:])
        # Taken off the station by hand: CHARGING_LOST after 10 s, it does not drive.
        since = len(p.events)
        p.flags(place=[0.5, 0.0, 0.0])
        lost = p.event(since, "CHARGING_LOST", 20, reason="NO_DOCK_CONTACT")
        self.assertIsNotNone(lost, p.events[since:])
        self.assertEqual((lost["severity"], lost["resume"]), ("warning", "user"))
        self.assertEqual(lost["battery_percentage"], 80)
        self.assertEqual(p.robot.current_state, "IDLE")
        p.flags()
        answer = p.rpc("params.set", {"params": {"/logic/docking_retry_count": 4}})
        self.assertEqual(answer, {"result": {"/logic/docking_retry_count": 4}})

    def test_09_a_nearly_full_battery_needs_no_charge_current(self):
        p = self.probe
        p.flags(battery_percentage=97, charge_current=0.0)
        self.assertTrue(p.wait(lambda: p.pose and p.pose.position_accuracy_at_heading < 0.03
                               and abs(p.pose.x - 0.5) < 0.05, 30), p.pose)
        since = len(p.events)
        self.assertEqual(p.rpc("docking.start"), {"result": {"state": "DOCKING", "sub_state": ""}})
        self.assertIsNotNone(p.event(since, "DOCKED", 150), p.events[since:])
        self.assertFalse([e for e in p.events[since:] if e["type"] in ("DOCKING_RETRY", "DOCKING_FAILED")])
        self.on_the_station()
        p.flags()

    def test_10_without_a_fix_after_the_gate(self):
        p = self.probe
        self.assertIsNotNone(p.drive(1.5, 0.8), "the drive did not end")
        since = len(p.events)
        self.assertEqual(p.rpc("docking.start"), {"result": {"state": "DOCKING", "sub_state": ""}})
        # Through the gate 0.25 m in front of the station, then RTK float only: the localization goes on by the wheels
        # and the IMU, its accuracy grows.
        self.assertTrue(p.wait(lambda: p.truth()["x"] < -0.77, 150), p.events[since:])
        sim_since, cutters, start = sim_time(), len(p.cutter_frames()), p.truth()
        p.flags(gnss_quality=5)
        try:
            # Above max_position_accuracy (0.1 m) the mower stands: sampled while it docks on dead reckoning.
            moving_bad = []
            end = time.monotonic() + 60
            while time.monotonic() < end and not p.event(since, "DOCKED", 0):
                truth, pose = p.truth(), p.pose
                if pose and pose.position_accuracy > 0.11 and abs(truth["linear"]) > 0.005:
                    moving_bad.append((round(pose.position_accuracy, 3), truth["linear"]))
                time.sleep(0.2)
            self.assertFalse(moving_bad, moving_bad)
            truth = p.truth()
            # Without a fix at most the contact stretch, 0.25 m to the station and dock_overshoot past it.
            self.assertLess(math.hypot(truth["x"] - start["x"], truth["y"] - start["y"]), 0.25 + 0.05 + 0.03, truth)
            self.assertGreater(truth["x"], -1.0 - 0.05 - 0.02, truth)
            # Onto the contacts at contact_speed (0.06 m/s), the blade off. A contact told late counts as running up
            # against something: then out again at 0.15 m/s until the accuracy stops it.
            rx = [e for e in received(sim_since) if moving(e)]
            self.assertTrue(all(-0.06 - 1e-3 <= e["speed"][0] <= 0.15 + 1e-3 for e in rx), rx)
            self.assertFalse(any(f["cutter"] > 0 for f in p.cutter_frames()[cutters:]))
        finally:
            p.flags()
        # Docked on dead reckoning, or standing until the fix came back.
        self.assertIsNotNone(p.event(since, "DOCKED", 150), p.events[since:])
        self.on_the_station()

    def test_11_without_a_fix_the_mower_stands_above_the_accuracy_limit(self):
        p = self.probe
        # After test_10 the localization warms up again.
        self.assertTrue(p.wait(lambda: p.pose and p.pose.position_accuracy < 0.05, 90), p.pose)
        self.assertIsNotNone(p.drive(1.5, 0.8), "the drive did not end")
        tried = len(history())
        # The station 0.1 m further back: the contact stretch ends without contact, the nudge drives on.
        p.flags(dock_shift_x=-0.10)
        since = len(p.events)
        self.assertEqual(p.rpc("docking.start"), {"result": {"state": "DOCKING", "sub_state": ""}})
        self.assertTrue(p.wait(lambda: p.truth()["x"] < -0.77, 150), p.events[since:])
        sim_since, cutters, start = sim_time(), len(p.cutter_frames()), p.truth()
        p.flags(dock_shift_x=-0.10, gnss_quality=5)
        try:
            # Samples of (accuracy, speed); above max_position_accuracy (0.1 m) the mower stands.
            samples, crossed = [], None
            end = time.monotonic() + 40
            while time.monotonic() < end:
                truth, pose = p.truth(), p.pose
                if pose:
                    samples.append((pose.position_accuracy, abs(truth["linear"])))
                    if crossed is None and pose.position_accuracy > 0.1:
                        crossed = len(samples) - 1
                    if crossed is not None and len(samples) - crossed > 50:
                        break
                time.sleep(0.1)
            self.assertIsNotNone(crossed, max(a for a, _ in samples))
            # It was driving within the second before the limit was crossed, so the limit stopped it.
            self.assertTrue(any(v > 0.005 for _, v in samples[max(0, crossed - 10):crossed + 1]), samples[-60:])
            moving_bad = [(round(a, 3), v) for a, v in samples if a > 0.11 and v > 0.005]
            self.assertFalse(moving_bad, moving_bad)
            truth = p.truth()
            # Without a fix at most the contact stretch, the nudge included.
            self.assertLess(math.hypot(truth["x"] - start["x"], truth["y"] - start["y"]), 0.25 + 0.05 + 0.03, truth)
            # Backwards at contact_speed; a try that ends just below the limit may begin its way out (0.15 m/s).
            rx = [e for e in received(sim_since) if moving(e)]
            self.assertTrue(all(-0.06 - 1e-3 <= e["speed"][0] <= 0.15 + 1e-3 for e in rx), rx)
            self.assertFalse(any(f["cutter"] > 0 for f in p.cutter_frames()[cutters:]))
            peak = max(a for a, _ in samples)
            print(f"test_11: accuracy over 0.1 m from sample {crossed}, peak {peak:.3f} m", file=sys.stderr)
        finally:
            p.flags()
        self.assertIsNotNone(p.event(since, "DOCKED", 240), p.events[since:])
        self.on_the_station()
        # The tries in data_dir: this docking ended docked, its first try with the nudge.
        retries = len([e for e in p.events[since:] if e["type"] == "DOCKING_RETRY"])
        self.assertTrue(p.wait(lambda: len(history()) == tried + retries + 1, 10), history()[tried:])
        docking = history()[tried:]
        self.assertEqual(docking[-1]["result"], "docked", docking)
        self.assertEqual(docking[0]["nudges"], 1, docking)
        self.assertEqual(docking[0]["rtk"]["approach"], "fixed", docking)
        self.assertIsNotNone(docking[0]["gate"], docking)
        self.assertIsNotNone(docking[-1]["contact"]["charge_s"], docking)


    def alarm_settings(self):
        """Outside its hours it watches nothing; back to always with a siren of 10 s, armed after a minute."""
        p = self.probe
        before = p.rpc("alarm.settings.get")["result"]
        self.assertEqual((before["enabled"], before["distance"], before["hours"]["mode"]), (True, 2, "always"))
        refused = p.rpc("alarm.settings.set", {"garden": False, "distance": 31})["error"]
        self.assertEqual((refused["code"], refused["data"]["field"]), (-32602, "distance"))
        self.assertEqual(p.rpc("alarm.settings.get")["result"], before)
        # Hours away from now, in UTC as in the time zone of the garden.
        hour = time.gmtime().tm_hour
        hours = {"mode": "time", "from": f"{(hour + 6) % 24:02d}:00", "to": f"{(hour + 7) % 24:02d}:00"}
        since = len(p.events)
        answer = p.rpc("alarm.settings.set", {"hours": hours, "client": "sim"})["result"]
        self.assertEqual(answer, {**before, "hours": hours})
        told = p.event(since, "ALARM_SETTINGS", 5, what="changed")
        self.assertIsNotNone(told, p.events[since:])
        self.assertEqual((told["changed"], told["client"]), (["hours"], "sim"))
        self.assertTrue(wait_until(lambda: p.rpc("alarm.get")["result"]["watch"] == "none", 5))
        change = {"hours": {"mode": "always"}, "siren": True, "siren_seconds": 10}
        answer = p.rpc("alarm.settings.set", change)["result"]
        self.assertEqual((answer["siren"], answer["hours"]["mode"]), (True, "always"))
        saved = {k: v for k, v in answer.items() if k not in ("code_set", "code_buttons")}
        self.assertTrue(p.wait(lambda: json.load(open(os.path.join(DATA, "params", "alarm.json"))) == saved, 5))
        self.assertTrue(wait_until(lambda: p.rpc("alarm.get")["result"]["watch"] == "dock", 65, poll=1))

    def test_12_an_alarm_when_the_mower_is_carried_off(self):
        p = self.probe
        # On the contacts and IDLE, docked before or not: no new DOCKED needed.
        p.flags()
        time.sleep(0.3)
        p.flags(place=DOCKED)
        self.assertTrue(p.wait(lambda: p.hw and p.hw.dock_contact, 10), "no contact on the station")
        self.assertTrue(p.wait(lambda: p.robot and p.robot.current_state == "IDLE", 10))
        # Watched since a minute there or not yet, as the tests before left it.
        self.assertEqual(p.rpc("alarm.clear"), {"result": {"cleared": False}})
        self.assertEqual({**p.rpc("alarm.get")["result"], "watch": "none"}, NO_ALARM)
        # A minute on the contacts arms the watch, but not within a pause.
        paused = p.rpc("alarm.pause", {"seconds": 600, "client": "sim"})["result"]
        self.assertEqual(paused["seconds"], 600)
        self.assertLess(abs(paused["paused_until"] - time.time() - 600), 5, paused)
        self.assertEqual(p.rpc("alarm.get")["result"], {**NO_ALARM, "paused_until": paused["paused_until"]})
        path = os.path.join(DATA, "alarm.json")
        self.assertTrue(p.wait(lambda: os.path.exists(path) and
                               json.load(open(path))["paused_until"] == paused["paused_until"], 5))
        self.assertEqual(p.rpc("alarm.pause", {"seconds": 0}), {"result": {"seconds": 0, "paused_until": None}})
        time.sleep(62.0)
        self.assertEqual(p.rpc("alarm.get")["result"], {**NO_ALARM, "watch": "dock"})
        self.alarm_settings()
        # Lifted there it is moved.
        since = len(p.events)
        p.flags(lift=1)
        moved = p.event(since, "ALARM", 10, state="moved")
        self.assertIsNotNone(moved, p.events[since:])
        self.assertEqual((moved["reason"], moved["severity"], moved["resume"]), ("LIFTED", "warning", "user"))
        # Carried 40 m off: taken, since stays the start.
        p.flags(lift=1, place=[39.0, 0.0, 0.0])
        carried = time.monotonic()
        taken = p.event(since, "ALARM", 20, state="taken")
        self.assertIsNotNone(taken, p.events[since:])
        self.assertEqual((taken["reason"], taken["severity"]), ("FAR_FROM_DOCK", "error"))
        self.assertEqual(taken["since"], moved["since"])
        got = p.rpc("alarm.get")["result"]
        self.assertEqual((got["state"], got["reason"]), ("taken", "FAR_FROM_DOCK"), got)
        self.assertGreater(got["distance"], got["limit"])
        self.assertTrue(got["siren"], got)
        # At rest the logic looks once a second: the siren of 10 s ends up to a second later.
        self.assertTrue(wait_until(lambda: not p.rpc("alarm.get")["result"]["siren"], 15))
        self.assertGreater(time.monotonic() - carried, 10.0)
        self.assertEqual(p.rpc("alarm.get")["result"]["state"], "taken")
        self.assertTrue(-90 <= got["position"]["lat"] <= 90 and -180 <= got["position"]["lon"] <= 180, got)
        self.assertLessEqual(got["position"]["accuracy"], 5.0)
        self.assertTrue(p.wait(lambda: json.load(open(path))["state"] == "taken", 5))
        # Driven off without RTK its place is still known; without any GNSS the last one keeps its time.
        p.flags(lift=1, place=[90.0, 0.0, 0.0], gnss_quality=1)
        def place():
            return p.rpc("alarm.get")["result"]["position"]

        self.assertTrue(wait_until(lambda: abs(place()["lon"] - got["position"]["lon"]) > 5e-4, 10), place())
        p.flags(lift=1, place=[90.0, 0.0, 0.0], gnss_quality=0)
        time.sleep(1.0)
        last = place()
        time.sleep(3.0)
        self.assertLessEqual(abs(place()["t"] - last["t"]), 1)
        # Cleared by the user: none again, also in the file.
        self.assertEqual(p.rpc("alarm.clear", {"client": "sim"}), {"result": {"cleared": True}})
        cleared = p.event(since, "ALARM", 5, state="none")
        self.assertIsNotNone(cleared, p.events[since:])
        self.assertEqual((cleared["reason"], cleared["client"]), ("CLEARED", "sim"))
        self.assertEqual(p.rpc("alarm.get")["result"], NO_ALARM)
        self.assertTrue(p.wait(lambda: json.load(open(path))["state"] == "none", 5))
        self.assertEqual(p.rpc("alarm.clear"), {"result": {"cleared": False}})
        p.flags()
        p.act("emergency.reset")
        self.assertTrue(p.wait(lambda: not p.robot.emergency, 5))
        # Off the contacts longer than charge lost_time (10 s): the stay ends, the next one starts with DOCKED.
        time.sleep(max(0.0, carried + 12.0 - time.monotonic()))

    def test_13_the_contact_gone_on_the_station_docks_once_more(self):
        p = self.probe
        p.put_on_the_station()
        p.tone = True
        time.sleep(1.5)
        before = p.truth()
        since = len(p.events)
        # Set 3 cm off the contacts by hand, within dock_redock_distance (a shift of the station would carry it along).
        p.flags(place=[before["x"] + 0.03, before["y"], math.degrees(before["yaw"])])
        lost = p.event(since, "CHARGING_LOST", 30)
        self.assertIsNotNone(lost, p.events[since:])
        self.assertEqual(lost["reason"], "NO_DOCK_CONTACT")
        docking = p.event(since, "DOCKING", 5)
        self.assertIsNotNone(docking, p.events[since:])
        self.assertEqual((docking["reason"], docking["severity"], docking["resume"]), ("CONTACT_LOST", "info", "auto"))
        self.assertIsNotNone(p.event(since, "DOCKED", 60), p.events[since:])
        self.assertIsNotNone(p.event(since, "STATE", 10, state="IDLE"))
        after = p.truth()
        self.assertTrue(after["dock_ok"], after)
        # Onto the contacts only, no more than 0.05 m and the overshoot.
        self.assertLess(math.hypot(after["x"] - before["x"], after["y"] - before["y"]), 0.10, (before, after))
        # docking_history.jsonl is written a moment after DOCKED.
        self.assertTrue(p.wait(lambda: history() and history()[-1]["redock"], 5), history()[-1:])
        # A second loss in the same stay is only told.
        since = len(p.events)
        p.flags(place=[after["x"] + 0.03, after["y"], math.degrees(after["yaw"])])
        self.assertIsNotNone(p.event(since, "CHARGING_LOST", 30), p.events[since:])
        time.sleep(4.0)
        self.assertNotIn("DOCKING", [e["type"] for e in p.events[since:]])
        self.assertEqual(p.robot.current_state, "IDLE")
        p.tone = False

    def test_14_docking_learned_and_its_history(self):
        p = self.probe
        tries = p.rpc("docking.history", {"limit": 2})["result"]["tries"]
        self.assertEqual(len(tries), 2, tries)
        self.assertTrue(p.wait(lambda: history()[-1:] == tries[-1:], 5), (tries[-1], history()[-1:]))
        self.assertEqual(p.rpc("docking.history", {"limit": 0})["error"]["code"], -32602)
        learned = p.rpc("docking.learned")["result"]
        self.assertTrue(learned["active"], learned)
        self.assertEqual(learned["limits"]["across"], 0.03, learned)
        self.assertEqual(p.rpc("docking.learned_reset"), {"result": {}})
        self.assertEqual(p.rpc("docking.learned")["result"]["samples"]["station"], 0)


@unittest.skipUnless(RATE, "MOWBITE_DOCK_RATE only")
class TestDockRate(Base):
    # Where each try starts: in turn north, south and east of the line, facing different ways after the drive.
    STARTS = [(1.5, 1.0), (1.5, -1.0), (2.5, 0.0), (0.8, 1.2), (0.8, -1.2)]

    def test_rate(self):
        p = self.probe
        self.ready()
        answer = p.rpc("params.set", {"params": {"/logic/docking_retry_count": 0}})
        self.assertEqual(answer, {"result": {"/logic/docking_retry_count": 0}})
        results = []
        for run in range(RATE):
            x, y = self.STARTS[run % len(self.STARTS)]
            for _ in range(3):
                if p.drive(x, y):
                    break
            else:
                self.fail(f"run {run}: no drive to ({x}, {y})")
            since = len(p.events)
            self.assertEqual(p.rpc("docking.start"), {"result": {"state": "DOCKING", "sub_state": ""}}, f"run {run}")
            end = p.wait(lambda: next((e for e in p.events[since:] if e["type"] in ("DOCKED", "DOCKING_FAILED")),
                                      None), 180)
            self.assertIsNotNone(end, f"run {run}: {p.events[since:]}")
            self.assertTrue(p.wait(lambda: p.robot.current_state == "IDLE", 10))
            truth = p.truth()
            results.append({"run": run, "start": [x, y], "docked": end["type"] == "DOCKED",
                            "message": end.get("message", ""), "x": round(truth["x"], 3), "y": round(truth["y"], 3),
                            "yaw_deg": round(math.degrees(truth["yaw"]), 1), "dock_ok": truth["dock_ok"]})
            print(f"docking run {run}: {json.dumps(results[-1])}", flush=True)
        docked = sum(r["docked"] for r in results)
        print(f"docking rate: {docked} of {len(results)} tries docked (one try each, faults {json.dumps(FAULTS)})",
              flush=True)
        # Each docked try ends on the contacts.
        self.assertTrue(all(r["dock_ok"] for r in results if r["docked"]), results)
        self.assertGreaterEqual(docked, 0.7 * len(results), results)
