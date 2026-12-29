"""Undocking in the simulation (stage 4, step 2): the whole stack of sim.launch.py with the station of fake_tron 1 m
behind the start and in the map. The mower is put on the station by hand (flag place). A start there checks the
reference, switches charging off, leaves the station 1.2 m straight ahead at no more than 0.15 m/s and then mows; a
drive from the station goes on after it. Refused when the way out ends outside of the areas (DOCK_UNREACHABLE), stopped
by abort_undocking, UNDOCKING_FAILED when the wheels cannot climb out of the hollows (charging goes on again) and when
the mower leaves at an angle to the station in the map (the course probe, once more from where it stopped).

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_undock.py
"""
import functools
import json
import math
import os
import re
import shutil
import sys
import tempfile
import time
import unittest

import rclpy
from mowbite_msgs.msg import (HardwareStatus, MapStatus, MqttPublish, RobotPose, RobotState, RpcError, RpcRequest,
                              RpcResponse)
from mowbite_msgs.srv import DriveTo, ReplaceMap
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import (LATCHED, SimProbe, host_packets, last_time, moving, sim_description, sim_files,  # noqa: E402
                        wait_until)

WORK = tempfile.mkdtemp(prefix="mowbite_undock_")
STATE, FLAGS, RX, DATA = sim_files(WORK)
CONFIG = os.path.join(WORK, "undock.yaml")
START = "mowing.start"
ABORT = "undocking.abort"

# The lawn reaches to 0.5 m in front of the station, where the way out ends 0.2 m inside it; the far one begins 1 m in
# front of the station.
LAWN = [(-0.5, -2.0), (4.0, -2.0), (4.0, 2.0), (-0.5, 2.0)]
# Beyond the 1.2 m of the way out of the Tron from the station at x -1.
FAR_LAWN = [(0.3, -2.0), (4.0, -2.0), (4.0, 2.0), (0.3, 2.0)]
DOCKED = [-1.0, 0.0, 0.0]


def garden(lawn, dock_heading=math.pi):
    return {"frame": "utm", "areas": [{"id": "lawn", "properties": {"type": "mow", "name": "Lawn"},
                       "outline": [{"x": x, "y": y} for x, y in lawn]}],
            "docking_stations": [{"id": "dock", "position": {"x": -1.0, "y": 0.0}, "heading": dock_heading}]}


with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n    allow_blade: true\n"
            # The antenna of fake_tron, as in sim.yaml, which this file replaces.
            "mowbite_logic:\n  ros__parameters:\n    dock_guide: none\n"
            "    geometry:\n      antenna_x: 0.098\n      antenna_y: 0.0\n"
            # The station of sim.yaml: the docked mower at (-1, 0), backing in going west.
            "fake_tron:\n  ros__parameters:\n    dock: [-1.0, 0.0, 180.0]\n    dock_contact_x: -0.10\n")


def generate_test_description():
    return sim_description(WORK, 18836, extra_config=CONFIG)


received = functools.partial(host_packets, RX)
sim_time = functools.partial(last_time, RX)


class Probe(SimProbe):
    truth_tries = 5

    def __init__(self):
        super().__init__("undock_probe", state=STATE, flags=FLAGS, log=RX)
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
        self.start()

    def replace(self, lawn, dock_heading=math.pi):
        request = ReplaceMap.Request()
        request.map = json.dumps(garden(lawn, dock_heading))
        answer = self.call(self.replace_map, request)
        assert answer.success, answer.message
        assert self.wait(lambda: self.map and self.map["docking_stations"]
                         and abs(self.map["docking_stations"][0]["heading"] - dock_heading) < 1e-6
                         and self.map["areas"][0]["outline"][0]["x"] == lawn[0][0], 10), "the map did not come"

    def put_on_the_station(self, **flags):
        """Carried onto the contacts; waits for the debounced contact, an RTK position fit for the check and the
        contact seen by the logic (is_charging), which under load comes later than to the probe."""
        self.flags()
        time.sleep(0.3)
        self.flags(place=DOCKED, **flags)
        assert self.wait(lambda: self.hw and self.hw.dock_contact, 10), "no contact on the station"
        assert self.wait(lambda: self.pose and self.pose.position_accuracy_at_heading <= 0.03
                         and abs(self.pose.x + 1.0) < 0.05, 30), "no RTK position there"
        assert self.wait(lambda: self.robot and self.robot.current_state == "IDLE" and self.robot.is_charging, 10), \
            "the logic does not see the contact"


class TestUndock(unittest.TestCase):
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

    def assert_still(self, before):
        after = self.probe.truth()
        self.assertLess(math.hypot(after["x"] - before["x"], after["y"] - before["y"]), 0.005, (before, after))

    def test_01_on_the_station(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.status is not None and p.status.datum_state != MapStatus.DATUM_UNKNOWN, 30),
                        "the map never learnt the datum")
        p.replace(LAWN)
        self.assertTrue(p.wait(lambda: p.status.mowing_allowed, 10), "the map does not fit the datum")
        self.assertTrue(p.wait(lambda: p.pose and p.pose.position_accuracy < 0.03, 40), "no RTK position")
        sim_since = sim_time()
        p.put_on_the_station()
        # The driver charges on the contacts.
        self.assertTrue(p.wait(lambda: any(e.get("charge") == 1 for e in received(sim_since)), 5))

    def test_02_a_way_out_that_ends_outside_of_the_areas(self):
        p = self.probe
        p.replace(FAR_LAWN)
        self.addCleanup(p.replace, LAWN)
        before = p.truth()
        since, _ = p.started(lambda: p.act(START))
        refused = p.event(since, "MOWING_REFUSED", 10)
        self.assertIsNotNone(refused, p.events[since:])
        self.assertEqual(refused["reason"], "DOCK_UNREACHABLE", refused)
        self.assertEqual(refused["distance"], 0.8)
        self.assertEqual((refused["severity"], refused["resume"]), ("warning", "user"))
        time.sleep(1.0)
        self.assert_still(before)
        self.assertEqual(p.robot.current_state, "IDLE")

    def test_03_start_on_the_station_undocks_then_mows(self):
        p = self.probe
        sim_since = sim_time()
        since, _ = p.started(lambda: p.act(START))
        undocked = p.event(since, "UNDOCKED", 30)
        self.assertIsNotNone(undocked, p.events[since:])
        undocked_at, truth = sim_time(), p.truth()
        self.assertIsNotNone(p.event(since, "STATE", 10, state="MOWING"), p.events[since:])
        after = p.events[since:]
        self.assertEqual([e["state"] for e in after if e["type"] == "STATE"][:2], ["UNDOCKING", "MOWING"], after)
        self.assertFalse([e for e in after if e["type"] in ("MOWING_REFUSED", "UNDOCKING_FAILED")], after)
        self.assertFalse(undocked.get("reason"), undocked)
        # Charging went off before the first wheel command, three times, and not on again.
        rx = received(sim_since)
        first = next(i for i, e in enumerate(rx) if moving(e))
        offs = [i for i, e in enumerate(rx) if e.get("charge") == 0]
        self.assertEqual(len(offs), 3, offs)
        self.assertLess(offs[0], first)
        self.assertFalse([e for e in rx[offs[0]:] if e.get("charge") == 1])
        # The way out: straight ahead without steering, never faster than undock_speed.
        out = [e["speed"] for e in rx[first:] if e["t"] <= undocked_at and e.get("speed")]
        self.assertTrue(out)
        self.assertLessEqual(max(v[0] for v in out), 0.15 + 1e-3, out)
        self.assertEqual(max(abs(v[1]) for v in out), 0.0, out)
        self.assertGreater(max(v[0] for v in out), 0.14, out)
        # Out by 1.1 to 1.2 m along the line, off the contacts.
        self.assertGreater(truth["x"], 0.08, truth)
        self.assertLess(truth["x"], 0.22, truth)
        self.assertLess(abs(truth["y"]), 0.01, truth)
        self.assertFalse(truth["dock_ok"], truth)
        # Stopping the job docks again (test_dock.py); here it is stopped on the way.
        since = len(p.events)
        p.act("mowing.abort")
        self.assertIsNotNone(p.event(since, "STATE", 10, state="DOCKING"), p.events[since:])
        p.act("docking.abort")
        self.assertIsNotNone(p.event(since, "STATE", 10, state="IDLE"), p.events[since:])

    def test_04_a_drive_from_the_station_goes_on_after_undocking(self):
        p = self.probe
        p.put_on_the_station()
        since = len(p.events)
        request = DriveTo.Request()
        request.x, request.y = 1.0, 0.5
        answer = p.call(p.drive_to, request)
        self.assertTrue(answer.success, answer.message)
        self.assertIn("driving", answer.message)
        types = [e["type"] for e in p.events[since:]]
        self.assertIn("UNDOCKED", types)
        self.assertLess(types.index("UNDOCKED"), types.index("DRIVE"))
        end = p.event(since, "DRIVE", 60, phase="end")
        self.assertIsNotNone(end, p.events[since:])
        self.assertTrue(end["arrived"], end)
        truth = p.truth()
        self.assertLess(math.hypot(truth["x"] - 1.0, truth["y"] - 0.5), 0.2, truth)

    def test_05_abort_on_the_way_out(self):
        p = self.probe
        p.put_on_the_station()
        since = len(p.events)
        p.act(START)
        self.assertTrue(p.wait(lambda: p.truth()["x"] > -0.9, 20), p.events[since:])
        p.act(ABORT)
        self.assertIsNotNone(p.event(since, "STATE", 3, state="IDLE"), p.events[since:])
        time.sleep(0.5)
        stopped = p.truth()
        time.sleep(1.0)
        self.assert_still(stopped)
        types = [e["type"] for e in p.events[since:]]
        self.assertNotIn("UNDOCKING_FAILED", types)
        self.assertNotIn("UNDOCKED", types)
        self.assertFalse([e for e in p.events[since:] if e["type"] == "STATE" and e["state"] == "MOWING"])

    def test_05b_leaves_to_stand_there(self):
        """undocking.start for host.power_off: in front of the station the mower stands, held for the host; an abort
        before that leaves neither a hold nor a way on."""
        p = self.probe
        hold = os.path.join(DATA, "hold.json")
        ask = {"client": "test", "owner": "host", "hold_s": 60}
        p.put_on_the_station()
        self.assertEqual(p.rpc("undocking.start", ask), {"result": {"state": "IDLE", "sub_state": ""}})
        self.assertTrue(p.wait(lambda: p.robot.current_state == "UNDOCKING", 30), p.events)
        self.assertEqual(p.rpc("undocking.abort", {"client": "test"})["result"]["state"], "UNDOCKING")
        self.assertTrue(wait_until(lambda: p.rpc("system.hold", {})["result"]["leave"]["step"] == "failed", 5))
        answer = p.rpc("system.hold", {})["result"]
        self.assertEqual((answer["leave"]["reason"], answer["hold_until"]), ("STOPPED", 0), answer)
        self.assertFalse(os.path.exists(hold))

        # Asked for from away it waits out its announcement on the station, then drives like the one from home.
        p.put_on_the_station()
        since, before = len(p.events), p.truth()
        answer = p.rpc("undocking.start", {**ask, "away": True})
        self.assertEqual(answer["result"].get("announced_s"), 10, answer)
        self.assertIsNotNone(p.event(since, "REMOTE_START", 2, command="undocking.start"), p.events[since:])
        self.assertIsNone(p.event(since, "STATE", 6, state="UNDOCKING"), p.events[since:])
        self.assert_still(before)
        self.assertIsNotNone(p.event(since, "STATE", 20, state="UNDOCKING"), p.events[since:])
        p.rpc("undocking.abort", {"client": "test"})
        self.assertTrue(wait_until(lambda: p.rpc("system.hold", {})["result"]["leave"]["step"] == "failed", 5))
        # Another one is dropped while it is still announced.
        p.put_on_the_station()
        since, before = len(p.events), p.truth()
        self.assertIn("result", p.rpc("undocking.start", {**ask, "away": True}))
        p.rpc("undocking.abort", {"client": "test"})
        self.assertIsNone(p.event(since, "STATE", 13, state="UNDOCKING"), p.events[since:])
        self.assert_still(before)
        self.assertEqual(p.rpc("system.hold", {})["result"]["leave"]["step"], "failed")

        p.put_on_the_station()
        since = len(p.events)
        self.assertIn("result", p.rpc("undocking.start", ask))
        self.assertEqual(p.rpc("system.hold", {})["result"]["leave"]["step"], "leaving")
        self.assertIsNotNone(p.event(since, "UNDOCKED", 40), p.events[since:])
        self.assertTrue(p.wait(lambda: os.path.exists(hold), 3))
        answer = p.rpc("system.hold", {})["result"]
        self.assertEqual((answer["leave"]["step"], answer["owner"], answer["state"], answer["is_charging"]),
                         ("left", "host", "IDLE", False), answer)
        with open(hold) as f:
            written = json.load(f)
        self.assertEqual((written["owner"], written["until"], written["until"] - written["set_at"]),
                         ("host", answer["hold_until"], 60), written)
        stands = p.truth()
        self.assertFalse(stands["dock_ok"], stands)
        # 0.2 m off the contacts, on the ground in front of the plate.
        self.assertGreater(stands["x"], -0.83, stands)
        self.assertLess(stands["x"], -0.75, stands)
        for method in (START, "docking.start"):
            self.assertEqual(p.rpc(method, {"client": "test"})["error"]["data"]["reason"], "HOLD", method)
        time.sleep(2.0)
        self.assert_still(stands)
        self.assertFalse([e for e in p.events[since:] if e["type"] == "STATE" and e["state"] == "MOWING"])
        self.assertEqual(p.rpc("system.hold", {"seconds": 0, "owner": "host"})["result"]["hold_until"], 0)
        self.assertFalse(os.path.exists(hold))

    def test_06_stuck_in_the_hollows(self):
        p = self.probe
        p.put_on_the_station(dock_hollow_speed=9.0)
        sim_since, since = sim_time(), len(p.events)
        p.act(START)
        failed = p.event(since, "UNDOCKING_FAILED", 20)
        self.assertIsNotNone(failed, p.events[since:])
        failed_at = sim_time()
        self.assertEqual(failed["reason"], "path_failed", failed)
        self.assertIn("does not move", failed["message"])
        self.assertEqual((failed["severity"], failed["resume"]), ("error", "user"))
        self.assertTrue(p.wait(lambda: p.robot.current_state == "IDLE", 3))
        # It never pushed harder than undock_speed and stands on the contacts, which charge again.
        rx = received(sim_since)
        first = next(e["t"] for e in rx if moving(e))
        self.assertLess(failed_at - first, 4.0)
        self.assertLessEqual(max(e["speed"][0] for e in rx if e.get("speed")), 0.15 + 1e-3)
        truth = p.truth()
        self.assertAlmostEqual(truth["x"], -1.0, delta=0.005)
        self.assertTrue(truth["dock_ok"])
        self.assertTrue(p.wait(lambda: any(e.get("charge") == 1 and e["t"] > first for e in received(sim_since)), 5))
        self.assertTrue(p.wait(lambda: p.hw.battery_current < 0, 5), p.hw.battery_current)

    def test_07_a_station_turned_against_the_map(self):
        p = self.probe
        p.put_on_the_station()
        # The map says the way in is 15 deg further round than the real station: the mower leaves at that angle to
        # the line it expects, which the reference check alone does not see (3 cm with the antenna 0.1 m ahead).
        p.replace(LAWN, math.pi + math.radians(15.0))
        since = len(p.events)
        p.act(START)
        failed = p.event(since, "UNDOCKING_FAILED", 20)
        self.assertIsNotNone(failed, p.events[since:])
        self.assertEqual(failed["reason"], "path_failed", failed)
        drove = re.search(r"drove (\d+) deg off the line of the docking station", failed["message"])
        self.assertIsNotNone(drove, failed["message"])
        self.assertAlmostEqual(int(drove.group(1)), 15, delta=2)
        self.assertTrue(p.wait(lambda: p.robot.current_state == "IDLE", 3))
        truth = p.truth()
        # The user 03.12.: after the first stop it leaves once more from there. With the heading aligned to the course
        # meanwhile the follower refuses that straight way, else the course stops it again: straight on the line of
        # the real station either way.
        self.assertLess(truth["x"], 0.0, truth)
        self.assertLess(abs(truth["y"]), 0.01, truth)
        types = [e["type"] for e in p.events[since:]]
        self.assertNotIn("UNDOCKED", types)
        self.assertEqual(types.count("UNDOCKING_FAILED"), 1, types)
        p.replace(LAWN)
