"""A path that is to take the place of the one the mower drives, between the logic asking for it and the follower having
it: the whole stack of sim.launch.py with obstacle_mode avoid, the follower of the container replaced by a stand-in that
follows the paths of the logic, but takes the one around a ball late, not at all, or finds it invalid. Whatever happens
meanwhile, no path is left that drives on by itself, the blade stops with the mower, and mowing goes on where it may.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_follow_on.py
"""
import math
import os
import sys
import threading
import time
import unittest

import rclpy
from composition_interfaces.srv import ListNodes, UnloadNode
from geometry_msgs.msg import Twist
from mowbite_msgs.action import FollowPath
from mowbite_msgs.msg import DriveGate, RobotPose
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from obstacle_scene import BALL_RADIUS, Lawn, ObstacleSim, Stage, ball, point  # noqa: E402
from sim_common import sim_description, tron_geometry, tron_outline  # noqa: E402

STAGE = Stage("follow_on", mode_max=3)
LAWN = Lawn((-0.41, -0.11), (6.59, 6.89))
FRONT = float(tron_geometry("robot_front"))
SIDE = max(abs(y) for _, y in tron_outline())
# m from the front of the body to the ball: early enough for a way without a stop.
EARLY_GAP = 2.4
# m/s and rad/s at most.
SPEED = 0.35
TURN = 0.6
Result = FollowPath.Result


def generate_test_description():
    return sim_description(STAGE.work, 18869, extra_config=STAGE.config, settings={"obstacle_mode": 3})


class StandIn:
    """The follower as far as the logic sees it. mode is what it does with a goal that is to replace another one: take
    (at once), late (after delay s), refuse, invalid (taken, then ended), fail (the path before ends with NOT_ALLOWED
    while the answer is on its way), wait (taken, but the path before is driven for delay s more) or fail_taken (the
    path before ends with NOT_ALLOWED while the one taken waits, which then drives on)."""

    def __init__(self):
        self.node = rclpy.create_node("stand_in_follower")
        self.lock = threading.Lock()
        self.mode = "take"
        self.delay = 0.0
        self.pose = None
        self.gate = None
        self.now = None
        self.failing = False
        self.stopping = False
        # What happened: (time, what, whether the goal was to replace another one).
        self.log = []
        # The last command that moved the mower.
        self.moved = 0.0
        group = ReentrantCallbackGroup()
        self.cmd = self.node.create_publisher(Twist, "follower/cmd_vel", 10)
        self.node.create_subscription(RobotPose, "localization/pose", self._pose, 10, callback_group=group)
        self.node.create_subscription(DriveGate, "logic/drive_gate", self._gate, 10, callback_group=group)
        self.server = ActionServer(self.node, FollowPath, "follow_path", self._execute, callback_group=group,
                                   goal_callback=self._asked, cancel_callback=self._cancel)
        self.executor = MultiThreadedExecutor(8)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def stop(self):
        self.stopping = True
        self.executor.shutdown(timeout_sec=5)
        self.thread.join(5)
        self.node.destroy_node()

    def _pose(self, msg):
        self.pose = msg

    def _gate(self, msg):
        self.gate = (time.time(), msg.go)

    def _note(self, what, replace):
        with self.lock:
            self.log.append((time.time(), what, replace))

    def _asked(self, goal):
        self._note("asked", goal.replace)
        if not goal.replace:
            return GoalResponse.ACCEPT
        if self.mode == "refuse":
            return GoalResponse.REJECT
        if self.mode == "fail":
            self.failing = True
        if self.mode in ("late", "fail"):
            time.sleep(self.delay)
        return GoalResponse.ACCEPT

    def _cancel(self, handle):
        self._note("cancel", handle.request.replace)
        return CancelResponse.ACCEPT

    def _execute(self, handle):
        goal = handle.request
        self._note("taken", goal.replace)
        if goal.replace and self.mode in ("wait", "fail_taken"):
            self._wait_for_turn(handle)
        with self.lock:
            self.now = handle
        self._note("driven", goal.replace)
        index = goal.start_index
        told = 0.0
        while True:
            time.sleep(0.05)
            if handle.is_cancel_requested:
                handle.canceled()
                return self._end(handle, Result.REASON_CANCELED, "canceled", index)
            if self.stopping or self.now is not handle:
                handle.abort()
                return Result(reason=Result.REASON_CANCELED, message="replaced", index=index)
            if goal.replace and self.mode == "invalid":
                handle.abort()
                return self._end(handle, Result.REASON_INVALID, "invalid path: made up", index)
            if not goal.replace and self.failing:
                self.failing = False
                handle.abort()
                return self._end(handle, Result.REASON_NOT_ALLOWED, "made to fail", index)
            pose = self.pose
            here = goal.poses[index].position
            while index + 1 < len(goal.poses):
                there = goal.poses[index + 1].position
                ahead = (there.x - pose.x) * (there.x - here.x) + (there.y - pose.y) * (there.y - here.y)
                if ahead > 0.03 * math.hypot(there.x - here.x, there.y - here.y):
                    break
                index, here = index + 1, there
            if index + 1 >= len(goal.poses):
                handle.succeed()
                return self._end(handle, Result.REASON_DONE, "done", index)
            self._drive(goal, pose, index)
            if time.time() - told > 0.3:
                told = time.time()
                handle.publish_feedback(FollowPath.Feedback(index=index))

    def _wait_for_turn(self, handle):
        before = self.now
        until = time.time() + self.delay
        self.failing = self.mode == "fail_taken"
        while (self.now is before and time.time() < until and not handle.is_cancel_requested
               and not self.stopping):
            handle.publish_feedback(FollowPath.Feedback(index=handle.request.start_index))
            time.sleep(0.05)

    def _drive(self, goal, pose, index):
        aim = goal.poses[min(index + 2, len(goal.poses) - 1)].position
        off = math.remainder(math.atan2(aim.y - pose.y, aim.x - pose.x) - pose.heading, 2 * math.pi)
        twist = Twist()
        go = not goal.gate or (self.gate is not None and time.time() - self.gate[0] < 0.5 and self.gate[1])
        if go:
            limit = goal.max_speeds[index] if goal.max_speeds and goal.max_speeds[index] > 0 else SPEED
            twist.linear.x = float(min(SPEED, limit)) if abs(off) < 0.5 else 0.0
            twist.angular.z = max(-TURN, min(TURN, 2.0 * off))
            self.moved = time.time()
        self.cmd.publish(twist)

    def _end(self, handle, reason, message, index):
        with self.lock:
            if self.now is handle:
                self.now = None
                self.cmd.publish(Twist())
        self._note(message, handle.request.replace)
        return Result(reason=reason, message=message, index=index)

    def since(self, t, what, replace):
        """The time of the first such entry since t, None without one."""
        with self.lock:
            return next((at for at, w, r in self.log if at > t and w == what and r == replace), None)


class TestFollowOn(ObstacleSim, unittest.TestCase):
    STAGE = STAGE
    LAWN = LAWN
    PROBE_NAME = "follow_on_probe"

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.follower = None

    @classmethod
    def tearDownClass(cls):
        if cls.follower:
            cls.follower.stop()
        super().tearDownClass()

    def ball_ahead(self, mode, delay=0.0, gap=EARLY_GAP, aside=0.0, room=5.0, poses=6):
        """Mowing with a ball ahead, aside m to the left of the lane, until the path for it is asked for: the time of
        that, the events before and the ball."""
        p, f = self.probe, self.follower
        f.mode = "take"
        STAGE.place()
        # Out of view it is forgotten after track_timeout.
        self.assertTrue(p.wait(lambda: not p.obstacles.tracks, 45), "the ball of before is still known")
        self.mow_anew()
        # The loop along the edge takes nearly 2 min and has no such run, only the lanes after it.
        start = p.straight_run(room, timeout=300.0, poses=poses)
        self.assertIsNotNone(start, "no straight run")
        # The lanes run along the edges of the lawn.
        start = dict(start, yaw=round(start["yaw"] / (math.pi / 2)) * (math.pi / 2))
        f.mode, f.delay = mode, delay
        t = time.time()
        since = len(p.events)
        STAGE.place(ball(*point(start, FRONT + BALL_RADIUS + gap, aside)))
        asked = p.wait(lambda: f.since(t, "asked", True), 40)
        self.assertIsNotNone(asked, f"no path around asked for: {[e['type'] for e in p.events[since:]]}")
        return asked, since, start

    def stands(self, seconds=2.0):
        """No command moves the mower any more, and it stands."""
        t = time.time()
        time.sleep(seconds)
        self.assertLess(self.follower.moved, t, "a path drives on")
        self.assertLess(self.probe.speed(), 0.03)

    def test_01_mowing_with_the_stand_in(self):
        p = self.probe
        self.mow_on_the_lawn()
        nodes = p.call(p.node.create_client(ListNodes, "/mowbite/_container/list_nodes"), ListNodes.Request())
        self.assertIn("/mowbite_follower", nodes.full_node_names)
        unload = UnloadNode.Request()
        unload.unique_id = nodes.unique_ids[nodes.full_node_names.index("/mowbite_follower")]
        since = len(p.events)
        answer = p.call(p.node.create_client(UnloadNode, "/mowbite/_container/unload_node"), unload)
        self.assertTrue(answer.success, answer.error_message)
        self.assertIsNotNone(p.event(since, "STATE", 8, state="PAUSED"))
        type(self).follower = StandIn()
        self.mow_anew(waits=("STILL_STOPPING", "FOLLOWER_MISSING"))

    def test_02_taken_at_once_it_goes_around_without_a_stop(self):
        p, f = self.probe, self.follower
        asked, since, _ = self.ball_ahead("take")
        self.assertIsNotNone(p.wait(lambda: f.since(asked, "taken", True), 3))
        here = p.truth()
        self.assertIsNone(p.event(since, "STATE", 10.0, state="PAUSED"))
        self.assertEqual(p.robot.current_state, "MOWING")
        there = p.truth()
        self.assertGreater(math.hypot(there["x"] - here["x"], there["y"] - here["y"]), 1.0, "it hardly moved")
        self.assertIsNone(p.event(since, "BLADES", 0.1, enabled=False))
        self.assertIsNone(f.since(asked, "cancel", True))

    def test_03_refused_the_path_before_ends_and_mowing_goes_on(self):
        p, f = self.probe, self.follower
        asked, since, _ = self.ball_ahead("refuse")
        self.assertIsNotNone(p.wait(lambda: f.since(asked, "cancel", False), 2), "the path before goes on")
        self.assertIsNotNone(p.wait(lambda: f.since(asked, "asked", False), 30), "no path after it")
        self.assertEqual(p.robot.current_state, "MOWING", [e["type"] for e in p.events[since:]])
        self.assertIsNone(f.since(asked, "asked", True), "asked for once more on the same path")

    def test_04_a_pause_before_it_is_taken_stops_both(self):
        p, f = self.probe, self.follower
        asked, since, _ = self.ball_ahead("late", 1.2)
        p.act("mowing.pause")
        canceled = p.wait(lambda: f.since(asked, "cancel", False), 1.0)
        self.assertIsNotNone(canceled, "the path before drove on")
        self.assertIsNotNone(p.event(since, "STATE", 5, state="PAUSED"))
        self.assertIsNotNone(p.wait(lambda: f.since(asked, "cancel", True), 4), "the path taken late drives on")
        self.assertIsNotNone(p.event(since, "BLADES", 5, enabled=False), "the blade kept running")
        self.stands()
        self.assertEqual(p.robot.current_state, "PAUSED")

    def test_05_never_answered_the_logic_stops_both(self):
        p, f = self.probe, self.follower
        asked, since, _ = self.ball_ahead("late", 8.0)
        paused = p.event(since, "STATE", 6, state="PAUSED")
        self.assertIsNotNone(paused, [e["type"] for e in p.events[since:]])
        self.assertEqual(paused["reason"], "FOLLOWER_MISSING", paused)
        self.assertIsNotNone(p.wait(lambda: f.since(asked, "cancel", False), 1.0), "the path before drove on")
        self.assertIsNotNone(p.event(since, "BLADES", 5, enabled=False), "the blade kept running")
        self.assertIsNotNone(p.wait(lambda: f.since(asked, "cancel", True), 10), "the path taken late drives on")
        self.stands()

    def test_06_what_ended_the_path_before_counts(self):
        p, f = self.probe, self.follower
        asked, since, _ = self.ball_ahead("fail", 1.0)
        paused = p.event(since, "STATE", 6, state="PAUSED")
        self.assertIsNotNone(paused, [e["type"] for e in p.events[since:]])
        self.assertEqual(paused["reason"], "NOT_ALLOWED", paused)
        self.assertIsNotNone(p.wait(lambda: f.since(asked, "cancel", True), 4), "the path taken late drives on")
        self.assertIsNotNone(p.event(since, "BLADES", 5, enabled=False), "the blade kept running")
        self.stands()

    def test_07_after_an_invalid_one_mowing_goes_on_from_the_stand(self):
        p, f = self.probe, self.follower
        asked, since, _ = self.ball_ahead("invalid")
        self.assertIsNotNone(p.wait(lambda: f.since(asked, "asked", False), 30), "no path after it")
        self.assertEqual(p.robot.current_state, "MOWING", [e["type"] for e in p.events[since:]])
        STAGE.place()

    def test_08_what_ends_the_path_before_ends_the_one_that_waits(self):
        p, f = self.probe, self.follower
        asked, since, _ = self.ball_ahead("fail_taken", 1.0)
        paused = p.event(since, "STATE", 6, state="PAUSED")
        self.assertIsNotNone(paused, [e["type"] for e in p.events[since:]])
        self.assertEqual(paused["reason"], "NOT_ALLOWED", paused)
        self.assertIsNotNone(p.wait(lambda: f.since(asked, "cancel", True), 2), "the path taken drives on")
        self.assertIsNotNone(p.event(since, "BLADES", 5, enabled=False), "the blade kept running")
        self.stands()

    def test_09_one_path_waits_at_a_time(self):
        p, f = self.probe, self.follower
        # Beside the lane, passed without a way around it; moved while the mower does not hold for it yet.
        aside = SIDE + BALL_RADIUS + 0.17
        # With that much room a lane is a straight run for about a second only: fewer poses have to be straight.
        asked, since, start = self.ball_ahead("wait", 1.6, gap=2.9, aside=aside, room=5.6, poses=4)
        STAGE.place(ball(*point(start, FRONT + BALL_RADIUS + 2.9 + 0.12, aside)))
        driven = p.wait(lambda: f.since(asked, "driven", True), 6)
        self.assertIsNotNone(driven)
        again = p.wait(lambda: f.since(asked, "asked", True), 4)
        self.assertIsNotNone(again, "the ball that moved got no path")
        self.assertGreater(again, driven, "a second path while the first one waited")
        self.assertIsNone(f.since(asked, "cancel", True))
        self.assertEqual(p.robot.current_state, "MOWING", [e["type"] for e in p.events[since:]])
        STAGE.place()
