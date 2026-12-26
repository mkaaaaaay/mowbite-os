"""A mow path that gets stuck: the whole stack of sim.launch.py with the blade allowed, as in test_follower_stall.py.
fake_tron lets the base lose its motion on the ground (drive_slip) while the wheels turn and report it. Forwards
stuck, the follower ends the path with WHEELS_SLIPPING, the logic asks the follower for room and gets free 0.3 m with
the blade off: the first try straight back, the second on an arc ahead, then back to the path by an approach; stuck
there a third time, it pauses. Free again, mowing goes on; stuck both ways, getting free does not move the mower and
mowing pauses after one try, or at once where no way is free. With the edge of the lawn or the docking station right
behind, it never backs out: the first try takes an arc, or it pauses where neither is free.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_stuck.py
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
from mowbite_msgs.msg import MapStatus, MqttPublish, RobotPose, RobotState
from mowbite_msgs.srv import ReplaceMap, SetPose
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import LATCHED, SimProbe, sim_description, sim_files, tron_geometry  # noqa: E402

WORK = tempfile.mkdtemp(prefix="mowbite_stuck_")
STATE, FLAGS, RX, _ = sim_files(WORK)
REAR = float(tron_geometry("robot_rear"))
CONTACT_X = float(tron_geometry("dock_contact_x"))
CONFIG = os.path.join(WORK, "stuck.yaml")

# The lawn of test_mowing.py, one loop around it.
LAWN = [(-0.41, -0.11), (2.59, -0.11), (2.59, 1.49), (-0.41, 1.49)]
GARDEN = {
    "frame": "utm",
    "areas": [{"id": "lawn", "properties": {"type": "mow", "name": "Lawn", "outline_count": 1},
               "outline": [{"x": x, "y": y} for x, y in LAWN]}],
    "docking_stations": [],
}

with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n    allow_blade: true\n"
            "mowbite_logic:\n  ros__parameters:\n    mow_with_blade: true\n    gps_wait_time: 2.0\n"
            # The antenna of fake_tron, as in sim.yaml, which this file replaces.
            f"    geometry:\n      antenna_x: 0.098\n      antenna_y: 0.0\n      dock_contact_x: {CONTACT_X}\n")


def generate_test_description():
    return sim_description(WORK, 18834, extra_config=CONFIG)


class Probe(SimProbe):
    def __init__(self):
        super().__init__("stuck_probe", state=STATE, flags=FLAGS, log=RX)
        self.status = None
        self.pose = None
        self.robot = None
        self.node.create_subscription(MapStatus, "map/status", self._set("status"), LATCHED)
        self.node.create_subscription(RobotPose, "localization/pose", self._set("pose"), 10)
        self.node.create_subscription(RobotState, "bridge/robot_state", self._set("robot"), 10)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.action_pub = self.node.create_publisher(String, "bridge/action", 10)
        self.replace_map = self.node.create_client(ReplaceMap, "map/replace")
        self.set_pose = self.node.create_client(SetPose, "localization/set_pose")
        self.start()


def along(a, b):
    """m b lies ahead of a along the heading of a (negative: behind it)."""
    return (b["x"] - a["x"]) * math.cos(a["yaw"]) + (b["y"] - a["y"]) * math.sin(a["yaw"])


class TestStuck(unittest.TestCase):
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

    def backs_out(self, at):
        """The true pose moves backwards from at by about the 0.3 m of backing out, the blade off on the way."""
        p = self.probe
        self.assertTrue(p.wait(lambda: along(at, p.truth()) < -0.05, 15), (at, p.truth()))
        frames = p.cutter_frames()
        self.assertTrue(frames and frames[-1]["cutter"] == 0, "the blade was on backing out")
        self.assertTrue(p.wait(lambda: along(at, p.truth()) < -0.2, 15), (at, p.truth()))
        self.assertGreater(along(at, p.truth()), -0.40, p.truth())
        self.assertTrue(all(f["cutter"] == 0 for f in p.cutter_frames()[len(frames):]), "the blade ran backing out")

    def put_map(self, *stations):
        request = ReplaceMap.Request()
        request.map = json.dumps(dict(GARDEN, docking_stations=list(stations)))
        answer = self.probe.call(self.probe.replace_map, request)
        self.assertTrue(answer.success, answer.message)

    def never_backs_out(self, since, at):
        """The next try since then takes an arc ahead of at, or mowing pauses without one."""
        p = self.probe
        # Not always the first: one of the test before counts until the mower got on.
        stuck = p.event(since, "STUCK", 25)
        p.flags()
        if stuck is None:
            paused = p.event(since, "STATE", 0.1, state="PAUSED")
            self.assertIsNotNone(paused, [e["type"] for e in p.events[since:]])
            self.assertEqual(paused["escape_result"], "none", paused)
        else:
            self.assertIn(stuck["escape_way"], ("left", "right"), (stuck, at))
            self.assertTrue(p.wait(lambda: along(at, p.truth()) > 0.15, 15), (at, p.truth()))
        self.assertGreater(along(at, p.truth()), -0.05, (at, p.truth()))

    def test_01_lawn_and_an_aligned_heading(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.status is not None and p.status.datum_state != MapStatus.DATUM_UNKNOWN, 30),
                        "the map never learnt the datum")
        self.put_map()
        self.assertTrue(p.wait(lambda: p.status.mowing_allowed, 10), "the map does not fit the datum")
        request = SetPose.Request()
        request.pose.orientation.w = 1.0
        p.call(p.set_pose, request)
        self.assertTrue(p.wait(lambda: p.pose is not None and p.pose.heading_valid
                               and p.pose.position_accuracy < 0.1, 30), "no good pose with a heading")

    def test_02_mowing_with_the_blade(self):
        p = self.probe
        since, _ = p.started(lambda: p.act("mowing.start"))
        self.assertIsNotNone(p.event(since, "STATE", 10, state="MOWING"), [e["type"] for e in p.events[since:]])
        self.assertIsNotNone(p.event(since, "BLADES", 90, enabled=True), "the blade never ran")
        time.sleep(2.0)

    def test_03_stuck_forwards_backs_out_then_gets_free_on_an_arc(self):
        p = self.probe
        since = len(p.events)
        p.flags(drive_slip=[1.0, 0.0])
        first = p.event(since, "STUCK", 25, **{"try": 1})
        self.assertIsNotNone(first, [e["type"] for e in p.events[since:]])
        self.assertEqual((first["reason"], first["tries"], first["severity"], first["escape_way"]),
                         ("WHEELS_SLIPPING", 2, "info", "back"), first)
        self.backs_out(p.truth())
        second = p.event(since, "STUCK", 25, **{"try": 2})
        self.assertIsNotNone(second, [e["type"] for e in p.events[since:]])
        self.assertIn(second["escape_way"], ("left", "right"), second)
        # Ahead the ground holds again: the arc takes the mower forwards and to its side, the blade off.
        on_arc = len(p.events)
        at = p.truth()
        p.flags()
        self.assertTrue(p.wait(lambda: along(at, p.truth()) > 0.2, 15), (at, p.truth()))
        there = p.truth()
        turned = math.atan2(math.sin(there["yaw"] - at["yaw"]), math.cos(there["yaw"] - at["yaw"]))
        self.assertGreater(turned if second["escape_way"] == "left" else -turned, 0.3, (at, there))
        self.assertEqual(there["cutter"], 0, there)
        # Back to the path by an approach, the blade off up to the path, then on along it with the blade.
        self.assertIsNone(p.event(on_arc, "BLADES", 0.1, enabled=True), "the blade ran on the arc")
        self.assertIsNotNone(p.event(on_arc, "BLADES", 90, enabled=True), [e["type"] for e in p.events[on_arc:]])
        self.assertEqual(len([e for e in p.events[since:] if e["type"] == "STUCK"]), 2)

    def test_04_stuck_there_again_pauses(self):
        p = self.probe
        since = len(p.events)
        p.flags(drive_slip=[1.0, 0.0])
        paused = p.event(since, "STATE", 40, state="PAUSED")
        self.assertIsNotNone(paused, [e["type"] for e in p.events[since:]])
        self.assertEqual((paused["reason"], paused["backed_out"], paused["resume"]), ("WHEELS_SLIPPING", 2, "user"),
                         paused)
        self.assertIsNotNone(p.event(since, "BLADES", 5, enabled=False), "the blade kept running")
        still, poses = p.standing()
        self.assertTrue(still, poses)
        self.assertIsNone(p.event(since, "STUCK", 0.1))

    def test_05_free_again_mowing_goes_on(self):
        p = self.probe
        p.flags()
        paused_at = p.truth()
        since = len(p.events)
        p.act("mowing.continue")
        self.assertIsNotNone(p.event(since, "STATE", 10, state="MOWING"), [e["type"] for e in p.events[since:]])
        # Further than 1 m (kStuckPlace) the next tries count from the start, as test_06 needs it.
        self.assertTrue(p.wait(lambda: math.hypot(p.truth()["x"] - paused_at["x"],
                                                  p.truth()["y"] - paused_at["y"]) > 1.1, 60),
                        "mowing did not go on")
        self.assertIsNone(p.event(since, "STUCK", 0.1))

    def test_06_stuck_both_ways_pauses_after_one_try(self):
        p = self.probe
        since = len(p.events)
        p.flags(drive_slip=[1.0, 1.0])
        paused = p.event(since, "STATE", 40, state="PAUSED")
        self.assertIsNotNone(paused, [e["type"] for e in p.events[since:]])
        # Stuck on a lane (WHEELS_SLIPPING) or in a turn on the spot (TIMEOUT), as it comes.
        self.assertIn(paused["reason"], ("WHEELS_SLIPPING", "TIMEOUT"), paused)
        stuck = p.event(since, "STUCK", 0.1, **{"try": 1})
        if stuck is None:
            # Where the mower stands near the edges no way may be free: the pause comes without a try.
            self.assertEqual(paused["escape_result"], "none", paused)
            self.assertIn("no room to get free", paused["message"])
            p.flags()
            return
        self.assertEqual((paused["reason"], paused["escape_way"]), (stuck["reason"], stuck["escape_way"]), paused)
        # Back where there is room behind, else on an arc ahead: neither moves the mower.
        if stuck["escape_way"] == "back":
            self.assertIn(paused["back"], ("WHEELS_SLIPPING", "TIMEOUT"), paused)
            self.assertIn("backing out did not free it", paused["message"])
        else:
            self.assertEqual(paused["escape_result"], "failed", paused)
        self.assertEqual(len([e for e in p.events[since:] if e["type"] == "STUCK"]), 1)
        p.flags()

    def test_07_with_the_edge_right_behind_it_never_backs_out(self):
        p = self.probe
        p.flags()
        since = len(p.events)
        p.act("mowing.continue")
        self.assertIsNotNone(p.event(since, "STATE", 10, state="MOWING"), [e["type"] for e in p.events[since:]])
        # Stuck right after a lane began at the west or east edge: 0.6 m behind base_link is off the lawn, base_link
        # well within it, so 0.3 m back and the 0.3 m kept free do not fit behind.
        self.assertTrue(p.wait(lambda: edge_behind(p.truth()), 180), p.truth())
        p.flags(drive_slip=[1.0, 0.0])
        self.never_backs_out(since, p.truth())

    def test_08_with_the_station_right_behind_it_never_backs_out(self):
        p = self.probe
        since = len(p.events)
        if p.robot.current_state == "PAUSED":
            p.act("mowing.continue")
        self.assertTrue(p.wait(lambda: p.robot.current_state == "MOWING" and p.truth()["cutter"] > 0
                               and open_behind(p.truth()), 240), ([e["type"] for e in p.events[since:]], p.truth()))
        p.act("mowing.pause")
        self.assertIsNotNone(p.event(since, "STATE", 10, state="PAUSED"), [e["type"] for e in p.events[since:]])
        time.sleep(2.0)
        # The contacts 0.2 m behind the tail: docked, the mower would face the same way 0.22 m further back.
        at = p.truth()
        back = 0.2 + REAR + CONTACT_X
        place = {"x": at["x"] - back * math.cos(at["yaw"]), "y": at["y"] - back * math.sin(at["yaw"])}
        self.put_map({"id": "dock", "heading": math.atan2(-math.sin(at["yaw"]), -math.cos(at["yaw"])),
                      "position": place})
        since = len(p.events)
        p.act("mowing.continue")
        self.assertIsNotNone(p.event(since, "BLADES", 90, enabled=True), [e["type"] for e in p.events[since:]])
        p.flags(drive_slip=[1.0, 0.0])
        at = p.truth()
        self.assertTrue(open_behind(at), at)
        self.never_backs_out(since, at)


def edge_behind(t):
    """Whether the mower at t faces along x within 20 degrees, base_link at least 0.2 m within the lawn and the point
    0.6 m behind it off the lawn."""
    if t is None or abs(math.sin(t["yaw"])) > math.sin(math.radians(20)):
        return False
    x0, y0 = LAWN[0]
    x1, y1 = LAWN[2]
    inside = min(t["x"] - x0, x1 - t["x"], t["y"] - y0, y1 - t["y"])
    bx = t["x"] - 0.6 * math.cos(t["yaw"])
    return inside >= 0.2 and not x0 <= bx <= x1


def open_behind(t):
    """Whether the mower at t faces along x within 5 degrees with 0.8 m of the lawn behind it and 0.6 m ahead."""
    if t is None or abs(math.sin(t["yaw"])) > math.sin(math.radians(5)):
        return False
    ways = [t["x"] + m * math.cos(t["yaw"]) for m in (-0.8, 0.6)]
    return all(LAWN[0][0] <= x <= LAWN[2][0] for x in ways)


if __name__ == "__main__":
    unittest.main()
