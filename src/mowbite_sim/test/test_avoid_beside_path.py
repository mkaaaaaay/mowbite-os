"""Around objects on a lawn beside paths (navigation areas) in the whole stack of sim.launch.py, obstacle_mode avoid:
the test listens in between the logic and the planner. Every way around a ball, seen early or after a hold, is asked for
with the blade on and the paths to keep it off, and with the blade off only once there is none. The blade stays off the
paths on the way planned and where fake_tron really mowed. A way without mowing is asked for with the blade off.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_avoid_beside_path.py
"""
import math
import os
import sys
import threading
import unittest

import launch
import launch_testing.actions
import rclpy
from launch_ros.actions import SetRemap
from mowbite_msgs.srv import DriveTo
from mowbite_planner_os_interfaces.srv import PlanTransit
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from obstacle_scene import BALL_RADIUS, Lawn, ObstacleSim, Stage, ball, point  # noqa: E402
from sim_common import sim_stack, tron_geometry  # noqa: E402

FRONT = float(tron_geometry("robot_front"))
BLADE_AHEAD = float(tron_geometry("blade_ahead"))
BLADE_RADIUS = float(tron_geometry("mower_width")) / 2
# m from the front of the body to the ball seen early and close ahead, as in test_obstacle_avoid.
EARLY_GAP = 2.4
CLOSE_GAP = 1.0
# m the blade may reach over the line on a way planned, and where the follower strays from it.
PLANNED = 0.01
STRAY = 0.05
# Where the planner of the stack answers while the test stands in its place.
BEHIND = "/planner_behind/plan_transit"


class LawnWithPaths(Lawn):
    """The lawn within one navigation area that reaches 1.5 m beyond it on every side."""

    def garden(self):
        garden = super().garden()
        garden["areas"].append({"id": "paths", "properties": {"type": "nav", "name": "Paths"},
                                "outline": [{"x": x, "y": y} for x, y in self.paths()]})
        return garden

    def paths(self):
        (x0, y0), (x1, y1) = self.low, self.high
        return [(x0 - 1.5, y0 - 1.5), (x1 + 1.5, y0 - 1.5), (x1 + 1.5, y1 + 1.5), (x0 - 1.5, y1 + 1.5)]


STAGE = Stage("avoid_beside_path", mode_max=3)
LAWN = LawnWithPaths((-0.41, -0.11), (6.59, 6.89))


def generate_test_description():
    return launch.LaunchDescription([
        SetRemap("mowbite_planner:~/plan_transit", BEHIND),
        sim_stack(STAGE.work, 18868, extra_config=STAGE.config, settings={"obstacle_mode": 3}),
        launch_testing.actions.ReadyToTest()]), {}


def over_the_path(x, y, yaw):
    """m the blade reaches beyond the lawn with base_link there (negative: within it)."""
    return BLADE_RADIUS - LAWN.inner(*point({"x": x, "y": y, "yaw": yaw}, BLADE_AHEAD))


class Between:
    """plan_transit as the logic asks it, passed on to the planner: each question with its answer."""

    def __init__(self):
        self.node = rclpy.create_node("between_logic_and_planner")
        self.ways = []
        group = ReentrantCallbackGroup()
        self.planner = self.node.create_client(PlanTransit, BEHIND, callback_group=group)
        self.node.create_service(PlanTransit, "/mowbite_planner/plan_transit", self._asked, callback_group=group)
        self.executor = MultiThreadedExecutor(4)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def _asked(self, request, _):
        self.planner.wait_for_service()
        answer = self.planner.call(request)
        self.ways.append((request, answer))
        return answer

    def stop(self):
        self.executor.shutdown(timeout_sec=5)
        self.thread.join(5)
        self.node.destroy_node()


class TestAvoidBesidePath(ObstacleSim, unittest.TestCase):
    STAGE = STAGE
    LAWN = LAWN
    PROBE_NAME = "avoid_beside_path_probe"

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.between = Between()

    @classmethod
    def tearDownClass(cls):
        cls.between.stop()
        super().tearDownClass()

    def around(self, gap):
        """A ball that far ahead: the ways asked for around it and the true track until the mower is past it."""
        p = self.probe
        start = p.straight_run(5.0)
        self.assertIsNotNone(start, "no straight run")
        x, y = point(start, FRONT + BALL_RADIUS + gap)
        c, s = math.cos(start["yaw"]), math.sin(start["yaw"])
        since, index, first = len(p.events), len(p.track), len(self.between.ways)
        STAGE.place(ball(x, y))
        self.addCleanup(STAGE.place)

        def past():
            now = p.truth()
            return (now["x"] - x) * c + (now["y"] - y) * s > 1.0
        self.assertTrue(p.wait(past, 120), f"not past the ball: {[e['type'] for e in p.events[since:]]}")
        self.assertIsNotNone(p.event(since, "OBSTACLE_AVOIDED", 1), [e["type"] for e in p.events[since:]])
        ways = [(q, a) for q, a in self.between.ways[first:] if q.temporary_obstacles]
        self.assertTrue(ways, "no way around the ball was asked for")
        refused = False
        for question, answer in ways:
            if question.blade_on:
                self.mows_off_the_paths(question, answer)
                refused = refused or not answer.success
            else:
                self.assertTrue(refused, "asked for with the blade off, none refused with it on before")
        self.assertTrue(any(a.success for _, a in ways), [a.message for _, a in ways])
        with p.lock:
            over = max((over_the_path(t["x"], t["y"], t["yaw"]) for t in p.track[index:] if t.get("cutter")),
                       default=-math.inf)
        print(f"ball {gap} m ahead: {len(ways)} ways asked for, the blade {over:+.3f} m over the path at most")
        self.assertLess(over, STRAY)

    def mows_off_the_paths(self, question, answer):
        rings = [{(round(q.x, 2), round(q.y, 2)) for q in ring.points} for ring in question.blade_off_areas]
        self.assertEqual(rings, [{(round(x, 2), round(y, 2)) for x, y in LAWN.paths()}])
        for pose in answer.path.poses:
            q = pose.pose.orientation
            yaw = 2 * math.atan2(q.z, q.w)
            self.assertLess(over_the_path(pose.pose.position.x, pose.pose.position.y, yaw), PLANNED)

    def test_01_mowing_on_the_lawn(self):
        self.mow_on_the_lawn()

    def test_02_around_a_ball_seen_early_the_blade_stays_off_the_path(self):
        self.around(EARLY_GAP)

    def test_03_around_a_ball_close_ahead_the_blade_stays_off_the_path(self):
        self.mow_anew()
        self.around(CLOSE_GAP)

    def test_04_a_way_without_mowing_is_asked_for_with_the_blade_off(self):
        p = self.probe
        p.act("mowing.abort")
        self.assertTrue(p.wait(lambda: p.robot.current_state == "IDLE", 30), "mowing did not end")
        first = len(self.between.ways)
        drive = p.node.create_client(DriveTo, "logic/drive_to")
        self.assertTrue(p.call(drive, DriveTo.Request(x=-1.0, y=3.0)).success)
        self.assertTrue(p.wait(lambda: len(self.between.ways) > first, 20), "no way asked for")
        question = self.between.ways[first][0]
        self.assertFalse(question.blade_on)
        self.assertEqual(len(question.blade_off_areas), 0)
