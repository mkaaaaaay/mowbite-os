"""docking.test in the stack of sim.launch.py: docking by the dock marker alone, without map and without GNSS.

The mower is carried in front of the station of sim.yaml (the docked mower at (-1, 0), the way in going west) and
docks from there: DOCKING with the reason TEST, out to the approach point, the line, the gate, the close part, the
blind contact and the charge, DOCKED with guide marker; every drive command reaches safety/drive as SOURCE_DOCK. A start
with the marker beside the axis of the mower is refused where it stands, a little beside the line near its start it
steers onto it, one whose marker yaw errs by 4 deg docks, a marker of the wrong size is caught at the gate (scale
against the wheels), a marker hidden for a moment on the line stops the mower until it is back, one hidden for good
ends the try with MARKER_LOST, a dark image with MARKER_NOT_SEEN and a camera that is off with MARKER_UNAVAILABLE. A
series of three runs docks three times, driving out forwards by the marker in between, with DOCKING_TEST_RUN after
each; a marker hidden for a moment on that way out does not move the start of the next run.

The camera errs in the direction of the marker as measured in M3b (3 to 5 deg); the limit of the pose grows with the
distance from the station (dock_accuracy_per_m) and allows that.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_dock_test.py
"""
import math
import os
import shutil
import sys
import tempfile
import time
import unittest

import rclpy
from mowbite_msgs.msg import (DockMarker, DriveCommand, HardwareStatus, MqttPublish, RobotState, RpcError, RpcMethods,
                              RpcRequest, RpcResponse)
from rcl_interfaces.msg import Log

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import HISTORY, SimProbe, sim_description, sim_files, wrap  # noqa: E402

WORK = tempfile.mkdtemp(prefix="mowbite_dock_test_")
STATE, FLAGS, RX, DATA = sim_files(WORK)
CONFIG = os.path.join(WORK, "dock_test.yaml")
# No fix at all: the map pose is never good, only the marker guides.
NO_GNSS = {"gnss_quality": 0}
# Carried onto the line 0.5 m in front of the station, 0.3 m beside it, or 0.65 m in front of it and 0.08 m beside the
# line, facing east: the contacts towards it. At the start of the line, 0.8 m in front of the station, the marker is too
# far from the camera for a direction.
ON_THE_LINE = [-0.5, 0.0, 0.0]
BESIDE_THE_LINE = [-0.5, 0.3, 0.0]
NEAR_THE_START = [-0.35, 0.08, 0.0]

with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n"
            "mowbite_logic:\n  ros__parameters:\n    docking_retry_count: 0\n    geometry:\n"
            "      antenna_x: 0.098\n      antenna_y: 0.0\n"
            "fake_tron:\n  ros__parameters:\n    dock: [-1.0, 0.0, 180.0]\n    dock_contact_x: -0.10\n")


def generate_test_description():
    return sim_description(WORK, 18897, extra_config=CONFIG)


class Probe(SimProbe):
    truth_tries = 5
    faults = NO_GNSS

    def __init__(self):
        super().__init__("dock_test_probe", state=STATE, flags=FLAGS, log=RX)
        self.robot = None
        # The sources of the drive commands that moved, with their time, and the times of the stops.
        self.drives = []
        self.stops = []
        self.node.create_subscription(RobotState, "bridge/robot_state", self._set("robot"), 10)
        self.node.create_subscription(HardwareStatus, "hw/status", self._hw, 10)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.node.create_subscription(RpcResponse, "bridge/rpc/response", self._response, 10)
        self.node.create_subscription(RpcError, "bridge/rpc/error", self._error, 10)
        self.node.create_subscription(RpcMethods, "bridge/rpc/methods", self._methods, HISTORY)
        self.node.create_subscription(Log, "/rosout", self._log, 100)
        self.node.create_subscription(DriveCommand, "safety/drive", self._drive, 100)
        self.rpc_pub = self.node.create_publisher(RpcRequest, "bridge/rpc/request", 10)
        self.start()

    def _drive(self, msg):
        if msg.source == DriveCommand.SOURCE_STOP:
            with self.lock:
                self.stops.append(time.time())
        elif msg.twist.linear.x != 0.0 or msg.twist.angular.z != 0.0:
            with self.lock:
                self.drives.append((time.time(), msg.source))

    def sources_since(self, since):
        with self.lock:
            return {source for t, source in self.drives if t >= since}

    def carry(self, place, **flags):
        """Carried to place [x, y, yaw_deg] and left standing; waits until the logic is idle off the contacts."""
        self.flags(**flags)
        time.sleep(0.3)
        self.flags(place=place, **flags)
        time.sleep(0.5)
        self.flags(**flags)
        assert self.wait(lambda: self.hw and not self.hw.dock_contact, 10), "still on the contacts"
        assert self.wait(lambda: self.robot and self.robot.current_state == "IDLE", 30), "not idle"
        # The estimate of the station frame starts only at rest.
        time.sleep(2.0)

    def station(self):
        """The true pose in the station frame: x the way in (west), y left of it."""
        truth = self.truth()
        return -(truth["x"] + 1.0), -truth["y"], wrap(truth["yaw"] + math.pi)

    def test(self, **params):
        answer = self.rpc("docking.test", {"client": "test", **params})
        assert answer and "result" in answer, answer
        return answer["result"]


class TestDockTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.probe = Probe()

    @classmethod
    def tearDownClass(cls):
        cls.probe.stop()
        rclpy.shutdown()
        shutil.rmtree(WORK, ignore_errors=True)

    def failed(self, since, timeout):
        failed = self.probe.event(since, "DOCKING_FAILED", timeout)
        self.assertIsNotNone(failed, self.probe.events[since:])
        self.assertEqual(failed["guide"], "marker", failed)
        return failed

    def test_01_offered_without_map_and_gnss(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: "docking.test" in p.methods.get("mowbite_logic", []), 30), p.methods)
        self.assertTrue(p.wait(lambda: p.robot is not None, 30), "no robot_state")
        p.carry(ON_THE_LINE)
        self.assertGreater(p.robot.pos_accuracy, 0.1, "the map pose is good without GNSS")

    def test_02_from_the_hand_start_to_docked(self):
        p = self.probe
        p.carry(ON_THE_LINE)
        since, began = len(p.events), time.time()
        self.assertEqual(p.test()["state"], "DOCKING")
        docking = p.event(since, "DOCKING", 5)
        self.assertIsNotNone(docking, p.events[since:])
        self.assertEqual(docking["reason"], "TEST")
        docked = p.event(since, "DOCKED", 150)
        self.assertIsNotNone(docked, p.events[since:])
        self.assertEqual(docked["guide"], "marker")
        self.assertIsNone(next((e for e in p.events[since:] if e["type"] == "DOCKING_RETRY"), None))
        truth = p.truth()
        self.assertTrue(truth["dock_ok"], truth)
        self.assertAlmostEqual(truth["x"], -1.0, delta=0.02)
        self.assertLess(abs(truth["y"]), 0.02, truth)
        # Only the follower in the station frame moved the mower.
        self.assertEqual(p.sources_since(began), {DriveCommand.SOURCE_DOCK})

    def test_03_beside_the_line_refused(self):
        p = self.probe
        p.carry(BESIDE_THE_LINE)
        since, began = len(p.events), time.time()
        p.test()
        failed = self.failed(since, 40)
        self.assertIn("beside the axis", failed["message"])
        self.assertEqual(failed.get("cause"), "TEST_START")
        self.assertEqual(p.sources_since(began), set())
        standing, states = p.standing()
        self.assertTrue(standing, states)

    def test_03a_beside_the_line_near_its_start_it_steers_onto_it(self):
        # How far beside the line comes from the direction of the marker: its usual error of 3.5 deg is 0.05 m here and
        # may well put the mower beyond the 0.11 m, then refused.
        p = self.probe
        p.carry(NEAR_THE_START, marker_yaw_bias=0.0)
        since, began = len(p.events), time.time()
        p.test()
        docked = p.event(since, "DOCKED", 150)
        self.assertIsNotNone(docked, p.events[since:])
        self.assertIsNone(next((e for e in p.events[since:] if e["type"] == "DOCKING_RETRY"), None))
        truth = p.truth()
        self.assertTrue(truth["dock_ok"], truth)
        self.assertLess(abs(truth["y"]), 0.02, truth)
        self.assertEqual(p.sources_since(began), {DriveCommand.SOURCE_DOCK})
        p.flags()

    def test_04_wrong_marker_size_caught_at_the_gate(self):
        p = self.probe
        # The pose jumps with the wrong distance: now and then the line ends the leg before the gate.
        for _ in range(4):
            p.carry(ON_THE_LINE, marker_scale=1.3)
            since = len(p.events)
            p.test()
            failed = self.failed(since, 120)
            if "off the path" not in failed["message"]:
                break
        self.assertIn("right size", failed["message"])
        self.assertFalse(p.truth()["dock_ok"])
        p.flags()

    def wait_on_the_line(self, timeout):
        """Until the mower backs along the line past 0.35 m from the approach point; True if it did."""
        p = self.probe
        out = p.wait(lambda: p.station()[0] < -0.75, timeout)
        return bool(out) and bool(p.wait(lambda: p.station()[0] > -0.45, timeout))

    def test_05_hidden_on_the_line_waits_and_goes_on(self):
        p = self.probe
        p.carry(ON_THE_LINE)
        since = len(p.events)
        p.test()
        self.assertTrue(self.wait_on_the_line(60), p.station())
        logs, hidden = len(p.logs), time.time()
        p.flags(marker_hidden=True)
        self.assertTrue(p.logged("Docking waits for the marker", 10, logs), p.logs[logs:])
        # The leg that ended sends a stop of its own, whether the last zero of the follower got through or not. It
        # comes through the safety node and may arrive after the log line.
        self.assertTrue(p.wait(lambda: any(t >= hidden for t in p.stops), 2), p.stops)
        standing, states = p.standing()
        self.assertTrue(standing, states)
        time.sleep(3.0)
        p.flags()
        self.assertTrue(p.logged("Docking goes on: the marker is back", 30, logs), p.logs[logs:])
        docked = p.event(since, "DOCKED", 150)
        self.assertIsNotNone(docked, p.events[since:])

    def test_06_hidden_for_good_is_marker_lost(self):
        p = self.probe
        p.carry(ON_THE_LINE)
        since = len(p.events)
        p.test()
        self.assertTrue(self.wait_on_the_line(60), p.station())
        p.flags(marker_hidden=True)
        failed = self.failed(since, 60)
        self.assertEqual(failed["cause"], "MARKER_LOST", failed)
        self.assertEqual(failed["detail"], "NO_MARKER", failed)
        p.flags()

    def test_07_dark_is_not_seen(self):
        p = self.probe
        p.carry(ON_THE_LINE, marker_dark=True)
        since, began = len(p.events), time.time()
        p.test()
        failed = self.failed(since, 60)
        self.assertEqual(failed["cause"], "MARKER_NOT_SEEN", failed)
        self.assertEqual(failed["detail"], "TOO_DARK", failed)
        self.assertEqual(p.sources_since(began), set())
        p.flags()

    def test_08_camera_off_is_unavailable(self):
        p = self.probe
        p.carry(ON_THE_LINE, camera_off=True)
        since, began = len(p.events), time.time()
        p.test()
        failed = self.failed(since, 30)
        self.assertEqual(failed["cause"], "MARKER_UNAVAILABLE", failed)
        self.assertEqual(failed["detail"], "NO_SIGNAL", failed)
        self.assertEqual(p.sources_since(began), set())
        p.flags()
        # The camera keeps its fault while anybody asks for the marker.
        time.sleep(DockMarker.REQUEST_HOLD_S)

    def test_09_marker_yaw_off_by_4_deg_docks(self):
        # Measured on the Tron: the marker yaw errs by 3 to 4 deg at one place. On the line facing along it, the line of
        # the station frame turned by 4 deg about the marker would begin 0.07 m beside it after the way out; that counts
        # only with the spread of the heading, and the marker beside the axis is measured without it.
        p = self.probe
        p.carry(ON_THE_LINE, marker_yaw_bias=4.0)
        since, began = len(p.events), time.time()
        self.assertEqual(p.test()["state"], "DOCKING")
        docked = p.event(since, "DOCKED", 150)
        self.assertIsNotNone(docked, p.events[since:])
        self.assertEqual(docked["guide"], "marker")
        truth = p.truth()
        self.assertTrue(truth["dock_ok"], truth)
        self.assertLess(abs(truth["y"]), 0.02, truth)
        self.assertEqual(p.sources_since(began), {DriveCommand.SOURCE_DOCK})
        p.flags()

    def test_10_a_series_of_three_runs(self):
        p = self.probe
        p.carry(ON_THE_LINE)
        since, began = len(p.events), time.time()
        self.assertEqual(p.test(runs=3)["state"], "DOCKING")
        ended = lambda: (len([e for e in p.events[since:] if e["type"] == "DOCKING_TEST_RUN"]) >= 3 or
                         any(e["type"] == "DOCKING_FAILED" for e in p.events[since:]))  # noqa: E731
        self.assertTrue(p.wait(ended, 420), p.events[since:])
        runs = [e for e in p.events[since:] if e["type"] == "DOCKING_TEST_RUN"]
        self.assertEqual([(e["run"], e["of"], e["ok"]) for e in runs], [(1, 3, True), (2, 3, True), (3, 3, True)])
        self.assertEqual(len([e for e in p.events[since:] if e["type"] == "DOCKED"]), 3)
        self.assertIsNone(next((e for e in p.events[since:] if e["type"] in ("DOCKING_RETRY", "DOCKING_FAILED")), None))
        self.assertTrue(p.wait(lambda: p.robot and p.robot.current_state == "IDLE", 10))
        truth = p.truth()
        self.assertTrue(truth["dock_ok"], truth)
        self.assertLess(abs(truth["y"]), 0.02, truth)
        self.assertEqual(p.sources_since(began), {DriveCommand.SOURCE_DOCK})

    def test_11_hidden_on_the_way_out_of_a_series_keeps_the_start(self):
        p = self.probe
        p.carry(ON_THE_LINE)
        since, began = len(p.events), time.time()
        self.assertEqual(p.test(runs=2)["state"], "DOCKING")
        self.assertIsNotNone(p.event(since, "DOCKING_TEST_RUN", 150, run=1), p.events[since:])
        # On the way out for run 2, well before its start 0.5 m in front of the station.
        self.assertTrue(p.wait(lambda: p.station()[0] < -0.1, 60), p.station())
        logs = len(p.logs)
        p.flags(marker_hidden=True)
        self.assertTrue(p.logged("Docking waits for the marker", 10, logs), p.logs[logs:])
        self.assertTrue(p.wait(lambda: p.truth()["linear"] == 0.0, 5), p.truth())
        standing, states = p.standing()
        self.assertTrue(standing, states)
        self.assertGreater(p.station()[0], -0.4, "hidden too late for this case")
        p.flags()
        self.assertTrue(p.logged("Docking goes on: the marker is back", 30, logs), p.logs[logs:])
        # The way out goes on and ends where run 1 began: the sight of run 2 is there, not at the approach point.
        back = len(p.logs)
        self.assertTrue(p.logged("Docking waits for the marker", 60, back), p.logs[back:])
        x = p.station()[0]
        self.assertTrue(-0.62 < x < -0.4, x)
        ended = lambda: any(e["type"] == "DOCKING_FAILED" or  # noqa: E731
                            (e["type"] == "DOCKING_TEST_RUN" and e["run"] == 2) for e in p.events[since:])
        self.assertTrue(p.wait(ended, 200), p.events[since:])
        runs = [e for e in p.events[since:] if e["type"] == "DOCKING_TEST_RUN"]
        self.assertEqual([(e["run"], e["of"], e["ok"]) for e in runs], [(1, 2, True), (2, 2, True)])
        self.assertIsNone(next((e for e in p.events[since:] if e["type"] in ("DOCKING_RETRY", "DOCKING_FAILED")), None))
        self.assertTrue(p.wait(lambda: p.robot and p.robot.current_state == "IDLE", 10))
        truth = p.truth()
        self.assertTrue(truth["dock_ok"], truth)
        self.assertEqual(p.sources_since(began), {DriveCommand.SOURCE_DOCK})
