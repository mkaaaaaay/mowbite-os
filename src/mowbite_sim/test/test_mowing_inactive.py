"""Mowing beside an inactive area and one that is not mowed. The mower starts on the inactive area: it drives off it
with the blade off and never gets back into it, mows the lawn around both, and the blade never runs where the lawn is
not mowed.

Then the half of the lawn it stands on is set to inactive: it drives over into the other one by itself.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_mowing_inactive.py
"""
import json
import os
import shutil
import sys
import tempfile
import unittest

import rclpy
from mowbite_msgs.msg import MapStatus, MqttPublish, RobotPose
from mowbite_msgs.srv import ReplaceMap, SetPose
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import (LATCHED, SimProbe, TestShutdown, distance_to, inside, sim_description,  # noqa: E402, F401
                        sim_files)

WORK = tempfile.mkdtemp(prefix="mowbite_mowing_inactive_")
STATE, FLAGS, RX, DATA = sim_files(WORK)
CONFIG = os.path.join(WORK, "mowing_inactive.yaml")

# The mower starts at (0, 0) on the inactive area.
LAWN = [(-1.6, -1.5), (3.8, -1.5), (3.8, 1.5), (-1.6, 1.5)]
INACTIVE = [(-0.6, -0.5), (0.6, -0.5), (0.6, 0.5), (-0.6, 0.5)]
UNMOWED = [(1.8, -0.6), (2.6, -0.6), (2.6, 0.6), (1.8, 0.6)]
# m base_link may be over the line of an area the mower keeps out of: line_tolerance of the follower and some noise.
OVER = 0.14

MQTT_PORT = 18866


def area(area_id, ring, **properties):
    return {"id": area_id, "properties": {"type": "mow", "name": area_id, **properties},
            "outline": [{"x": x, "y": y} for x, y in ring]}


# The lawn in two halves side by side.
WEST = [(-1.6, -1.5), (1.1, -1.5), (1.1, 1.5), (-1.6, 1.5)]
EAST = [(1.1, -1.5), (3.8, -1.5), (3.8, 1.5), (1.1, 1.5)]

# Drawn as in test_03: where its job ends the mower has to get away from the same edge.
GARDEN = {"frame": "utm", "areas": [area("lawn", LAWN, outline_count=1, drawn=True),
                                    area("inactive", INACTIVE, active=False), area("unmowed", UNMOWED, mowable=False)],
          "docking_stations": []}

with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n    allow_blade: true\n"
            "mowbite_logic:\n  ros__parameters:\n    mow_with_blade: true\n    gps_wait_time: 2.0\n"
            "    geometry:\n      antenna_x: 0.098\n      antenna_y: 0.0\n")


def generate_test_description():
    return sim_description(WORK, MQTT_PORT, extra_config=CONFIG)


def depth(ring, t):
    """m base_link is over the line of ring."""
    return distance_to(ring, t["x"], t["y"]) if inside(ring, t["x"], t["y"]) else 0.0


class Probe(SimProbe):
    def __init__(self):
        super().__init__("mowing_inactive_probe", state=STATE, flags=FLAGS, log=RX)
        self.status = None
        self.pose = None
        self.node.create_subscription(MapStatus, "map/status", self._set("status"), LATCHED)
        self.node.create_subscription(RobotPose, "localization/pose", self._set("pose"), 10)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.action_pub = self.node.create_publisher(String, "bridge/action", 10)
        self.replace_map = self.node.create_client(ReplaceMap, "map/replace")
        self.set_pose = self.node.create_client(SetPose, "localization/set_pose")
        self.start()
        self.spawn(self._record)


class TestMowingInactive(unittest.TestCase):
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

    def replace(self, garden):
        request = ReplaceMap.Request()
        request.map = json.dumps(garden)
        answer = self.probe.call(self.probe.replace_map, request)
        self.assertTrue(answer.success, answer.message)

    def test_01_lawn_and_an_aligned_heading(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.status is not None and p.status.datum_state != MapStatus.DATUM_UNKNOWN, 30),
                        "the map never learnt the datum")
        self.replace(GARDEN)
        self.assertTrue(p.wait(lambda: p.status.mowing_allowed, 10), "the map does not fit the datum")
        request = SetPose.Request()
        request.pose.orientation.w = 1.0
        p.call(p.set_pose, request)
        self.assertTrue(p.wait(lambda: p.pose is not None and p.pose.heading_valid
                               and p.pose.position_accuracy < 0.1, 30), "no good pose with a heading")

    def test_02_off_the_inactive_area_without_the_blade_and_the_job_completes(self):
        p = self.probe
        since, _ = p.started(lambda: p.act("mowing.start"))
        self.assertIsNotNone(p.event(since, "STATE", 10, state="MOWING"), [e["type"] for e in p.events[since:]])
        done = p.event(since, "JOB_COMPLETE", 1500)
        with p.lock:
            events = list(p.events[since:])
            track = list(p.track)
        self.assertIsNotNone(done, [e["type"] for e in events])
        self.assertEqual([e for e in events if e["type"] == "AREA_SKIPPED"], [])
        out = next((i for i, t in enumerate(track) if depth(INACTIVE, t) == 0.0), None)
        self.assertIsNotNone(out, "it never left the inactive area")
        self.assertFalse([t for t in track[:out] if t["cutter"] and depth(INACTIVE, t) > OVER],
                         "the blade ran on the inactive area")
        deepest = max(depth(INACTIVE, t) for t in track[out:])
        mowing = [t for t in track if t["cutter"]]
        self.assertTrue(mowing, "the blade never ran")
        unmowed = max(depth(UNMOWED, t) for t in mowing)
        print(f"back into the inactive area {deepest:.3f} m, with the blade into the unmowed one {unmowed:.3f} m")
        self.assertLess(deepest, OVER)
        self.assertLess(unmowed, OVER)
        # Round both of them, close enough to mow along their lines.
        for name, ring in (("inactive", INACTIVE), ("unmowed", UNMOWED)):
            self.assertLess(min(distance_to(ring, t["x"], t["y"]) for t in mowing), 0.3, name)

    def test_03_over_from_the_half_set_to_inactive(self):
        p = self.probe
        # The state file is up to 0.2 s old: the blade of the job before must not count for this one.
        self.assertTrue(p.wait(lambda: (p.truth() or {}).get("cutter") == 0, 10), "the blade still runs after the job")
        here = p.truth()
        on, other = (WEST, EAST) if here["x"] < 1.1 else (EAST, WEST)
        if depth(on, here) < 0.4:
            self.skipTest("the mower stands too near to the line between the halves")
        self.replace({"frame": "utm", "areas": [area("off", on, active=False, drawn=True),
                                area("on", other, outline_count=1, drawn=True)],
                      "docking_stations": []})
        with p.lock:
            first = len(p.track)
        since, _ = p.started(lambda: p.act("mowing.start"))
        self.assertIsNotNone(p.event(since, "STATE", 10, state="MOWING"), [e["type"] for e in p.events[since:]])
        self.assertTrue(p.wait(lambda: (p.truth() or {}).get("cutter"), 240), "it never mowed the other half")
        with p.lock:
            track = list(p.track[first:])
        self.assertFalse([t for t in track if t["cutter"] and depth(on, t) > OVER],
                         "the blade ran on the inactive half")
        self.assertTrue(inside(other, p.truth()["x"], p.truth()["y"]) or depth(on, p.truth()) < OVER)
        p.act("mowing.abort")
