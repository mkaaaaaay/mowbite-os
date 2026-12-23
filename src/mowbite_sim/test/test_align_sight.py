"""The alignment with a camera ahead in the whole stack: without a heading the camera still tells what stands before the
mower. A person there refuses the start, one who comes ahead under way ends the drive, and with a free way the mower
aligns and the job begins. fake_obstacles reports the things of a scene the test moves; the distances are those of the
true pose of fake_tron.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_align_sight.py
"""
import json
import math
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from mowbite_msgs.msg import MapStatus, ObstacleStatus  # noqa: E402
from mowbite_msgs.srv import ReplaceMap  # noqa: E402
from obstacle_scene import Lawn, ObstacleSim, Stage, person, point  # noqa: E402
from sim_common import sim_description  # noqa: E402

STAGE = Stage("align_sight", mode_max=2)
# The mower starts at (0, 0) with room for the alignment all around.
LAWN = Lawn((-3.0, -3.0), (3.0, 3.0))
# Where the person stands from base_link: in the stop zone.
NEAR = 1.4


def generate_test_description():
    return sim_description(STAGE.work, 18887, extra_config=STAGE.config, settings={"obstacle_mode": 2})


class TestAlignSight(ObstacleSim, unittest.TestCase):
    STAGE = STAGE
    LAWN = LAWN
    PROBE_NAME = "align_sight_probe"

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.probe.local = None
        cls.probe.node.create_subscription(ObstacleStatus, "obstacles/local_status", cls.probe._set("local"), 10)

    def driven(self, start):
        truth = self.probe.truth()
        return math.hypot(truth["x"] - start["x"], truth["y"] - start["y"])

    def person_goes(self):
        """The person goes: their place is seen free, or it lies at the edge of the view, where it holds the mower until
        a start of the user, who sees the lawn."""
        p = self.probe
        STAGE.place()
        # The images already on their way still show them.
        time.sleep(0.5)
        p.local = None
        self.assertTrue(p.wait(lambda: p.local is not None and not (
            p.local.stop and any(track.in_view for track in p.local.tracks)), 10), "the person never went")

    def refused_for_a_person(self, since, timeout):
        refused = self.probe.event(since, "MOWING_REFUSED", timeout)
        self.assertIsNotNone(refused, self.probe.events[since:])
        self.assertEqual((refused["reason"], refused.get("kind")), ("OBSTACLE", "PERSON"), refused)

    def test_01_a_lawn_and_no_heading(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.status is not None and p.status.datum_state != MapStatus.DATUM_UNKNOWN, 30))
        request = ReplaceMap.Request()
        request.map = json.dumps(LAWN.garden())
        answer = p.call(p.replace_map, request)
        self.assertTrue(answer.success, answer.message)
        self.assertTrue(p.wait(lambda: p.status.mowing_allowed, 10), "the map does not fit the datum")
        self.assertTrue(p.wait(lambda: p.pose is not None and p.pose.position_accuracy <= 0.03, 60), p.pose)
        self.assertFalse(p.pose.heading_valid)
        self.assertTrue(p.wait(lambda: p.local is not None and p.local.sight, 20), "no sight without a heading")
        self.assertFalse(p.obstacles.sight)
        self.assertEqual(p.obstacles.reason, "NO_POSE")

    def test_02_a_person_ahead_refuses_the_start(self):
        p = self.probe
        start = p.truth()
        STAGE.place(person(*point(start, NEAR)))
        self.assertTrue(p.wait(lambda: p.local.stop and p.local.stop_kind == "PERSON", 5), "the person was not told")
        # Not in the map, so in no list either.
        self.assertEqual(list(p.obstacles.tracks), [])
        since, _ = p.started(lambda: p.act("mowing.start"))
        self.refused_for_a_person(since, 5)
        time.sleep(1.0)
        self.assertLess(self.driven(start), 0.01)
        self.person_goes()

    def test_03_one_who_comes_ahead_under_way_ends_the_drive(self):
        p = self.probe
        start = p.truth()
        since, _ = p.started(lambda: p.act("mowing.start"))
        self.assertIsNotNone(p.event(since, "STATE", 5, sub_state="ALIGNING"), p.events[since:])
        self.assertTrue(p.wait(lambda: self.driven(start) > 0.02, 8), "the alignment never drove")
        STAGE.place(person(*point(p.truth(), NEAR)))
        self.refused_for_a_person(since, 5)
        time.sleep(0.5)
        stood = p.truth()
        # Seen in 2 of 3 images, 5 a second, at 0.2 m/s.
        self.assertLess(self.driven(start), 0.35)
        time.sleep(1.0)
        self.assertLess(self.driven(stood), 0.01)
        self.assertFalse(p.pose.heading_valid)
        self.person_goes()

    def test_04_with_a_free_way_the_job_begins_and_the_map_takes_over(self):
        p = self.probe
        since, _ = p.started(lambda: p.act("mowing.start"))
        self.assertIsNotNone(p.event(since, "STATE", 30, state="MOWING"), p.events[since:])
        self.assertTrue(p.pose.heading_valid)
        self.assertTrue(p.wait(lambda: p.obstacles.sight, 5), p.obstacles)
        p.local = None
        time.sleep(1.0)
        self.assertIsNone(p.local, "obstacles/local_status goes on with a heading")
        p.act("mowing.abort")
