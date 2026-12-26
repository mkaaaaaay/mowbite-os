"""mowbite_follower on its own: the test plays the driver (hw/status, hw/capabilities) and the localization, which
moves a unicycle by what the follower sends on follower/cmd_vel, and sends paths on follow_path. In the station frame
the unicycle moves by follower/dock_cmd_vel and is seen on localization/dock_pose, while localization/pose shows it
somewhere else.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_follower.py
"""
import math
import os
import sys
import threading
import time
import unittest

import launch
import launch_testing.actions
import rclpy
from geometry_msgs.msg import Point32, Polygon, Pose, Twist
from launch_ros.actions import Node
from mowbite_msgs.action import FollowPath
from mowbite_msgs.msg import DriveGate, HardwareCapabilities, HardwareStatus, RobotPose
from rclpy.action import ActionClient

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import LATCHED, SimProbe  # noqa: E402

LAWN = [(-1, -2), (12, -2), (12, 4), (-1, 4)]
Result = FollowPath.Result


def generate_test_description():
    follower = Node(package="mowbite_follower", executable="mowbite_follower_node", output="screen",
                    parameters=[{"max_turn_slide": 0.15, "turn_slide_retries": 3, "slope_speed": 0.2}])
    return launch.LaunchDescription([follower, launch_testing.actions.ReadyToTest()]), {}


def polygon(points):
    return Polygon(points=[Point32(x=float(x), y=float(y)) for x, y in points])


def facing(poses, yaw):
    """The same poses facing yaw, as a path driven backwards has them."""
    for p in poses:
        p.orientation.z = math.sin(yaw / 2)
        p.orientation.w = math.cos(yaw / 2)
    return poses


def line_poses(x0, y0, yaw, length, spacing=0.1):
    poses = []
    for i in range(int(round(length / spacing)) + 1):
        p = Pose()
        p.position.x = x0 + i * spacing * math.cos(yaw)
        p.position.y = y0 + i * spacing * math.sin(yaw)
        p.orientation.z = math.sin(yaw / 2)
        p.orientation.w = math.cos(yaw / 2)
        poses.append(p)
    return poses


class World(SimProbe):
    """Driver and localization: a mower that moves the way it is told on follower/cmd_vel."""
    spin_timeout = 0.02

    def __init__(self):
        super().__init__("follower_world")
        self.x = self.y = self.yaw = 0.0
        self.v = self.w = 0.0
        self.last_cmd = 0.0
        self.cmds = []
        self.emergency = False
        self.accuracy = 0.02
        self.publish_pose = True
        # The pose in the station frame: the unicycle itself while dock is set; the map pose then lies 5 m away.
        self.dock = False
        self.dock_accuracy = 0.02
        self.dock_cmds = []
        # s the last fix behind the map pose is old, and m/s the mower slides towards +y while it turns.
        self.fix_age = 0.0
        self.slide = 0.0
        # m/s the mower slides along its heading while it turns, for the first slide_s s of turning.
        self.slide_ahead = 0.0
        self.slide_s = 0.0
        # back of the last feedback; back and on of logic/drive_gate, sent while they are no None.
        self.back = False
        # back of the last feedback of each goal, by its id.
        self.backs = {}
        self.gate = None
        # The pose comes from RTK float.
        self.rtk_float = False
        # rad the base stands rolled on a slope.
        self.roll = 0.0
        self.caps_pub = self.node.create_publisher(HardwareCapabilities, "hw/capabilities", LATCHED)
        self.hw_pub = self.node.create_publisher(HardwareStatus, "hw/status", 10)
        self.pose_pub = self.node.create_publisher(RobotPose, "localization/pose", 10)
        self.gate_pub = self.node.create_publisher(DriveGate, "logic/drive_gate", 10)
        self.dock_pub = self.node.create_publisher(RobotPose, "localization/dock_pose", 10)
        self.node.create_subscription(Twist, "follower/cmd_vel", self._cmd, 50)
        self.node.create_subscription(Twist, "follower/dock_cmd_vel", self._dock_cmd, 50)
        self.client = ActionClient(self.node, FollowPath, "follow_path")
        self.start()
        threading.Thread(target=self._world, daemon=True).start()

    def capabilities(self, date, max_linear=0.3, max_angular=0.3):
        caps = HardwareCapabilities()
        caps.platform = "test"
        caps.max_linear_speed = max_linear
        caps.max_angular_speed = max_angular
        caps.safety_measurement_date = date
        self.caps_pub.publish(caps)

    def place(self, x, y, yaw):
        with self.lock:
            self.x, self.y, self.yaw = x, y, yaw
            self.v = self.w = 0.0
        # The follower checks the next goal against the pose it has; under load the new one takes a while.
        time.sleep(0.3)

    def _cmd(self, msg):
        with self.lock:
            self.v, self.w = msg.linear.x, msg.angular.z
            self.last_cmd = time.time()
            self.cmds.append((time.time(), msg.linear.x, msg.angular.z))

    def _dock_cmd(self, msg):
        with self.lock:
            self.dock_cmds.append((time.time(), msg.linear.x, msg.angular.z))
            if self.dock:
                self.v, self.w = msg.linear.x, msg.angular.z
                self.last_cmd = time.time()

    def _world(self):
        dt = 0.02
        while self.running:
            with self.lock:
                # Like the driver's watchdog: without a command for 0.5 s the mower stands.
                if time.time() - self.last_cmd > 0.5:
                    self.v = self.w = 0.0
                self.yaw += self.w * dt
                self.x += self.v * dt * math.cos(self.yaw)
                self.y += self.v * dt * math.sin(self.yaw) + (self.slide * dt if self.w else 0.0)
                if self.w and self.slide_s > 0:
                    self.slide_s -= dt
                    self.x += self.slide_ahead * dt * math.cos(self.yaw)
                    self.y += self.slide_ahead * dt * math.sin(self.yaw)
                hw = HardwareStatus()
                hw.telemetry_ok = True
                hw.emergency = self.emergency
                pose = RobotPose()
                pose.x = self.x + (5.0 if self.dock else 0.0)
                pose.y = self.y
                pose.heading = self.yaw
                pose.position_accuracy = self.accuracy
                pose.heading_valid = True
                pose.fix_age = self.fix_age
                pose.rtk_float = self.rtk_float
                pose.roll = self.roll
                publish_pose = self.publish_pose
                gate = self.gate
                dock = None
                if self.dock:
                    dock = RobotPose()
                    dock.header.frame_id = "dock"
                    dock.x = self.x
                    dock.y = self.y
                    dock.heading = self.yaw
                    dock.position_accuracy = self.dock_accuracy
                    dock.heading_valid = True
            self.hw_pub.publish(hw)
            if publish_pose:
                self.pose_pub.publish(pose)
            if gate is not None:
                self.gate_pub.publish(DriveGate(go=True, back=gate[0], on=gate[1]))
            if dock is not None:
                self.dock_pub.publish(dock)
            time.sleep(dt)

    def follow(self, poses, start_index=0, allowed=None, obstacles=(), wait=True, frame=FollowPath.Goal.FRAME_MAP,
               reverse=False, body=(), hard_edges=(), hard=(), ask_back=False, replace=False, max_speeds=()):
        goal = FollowPath.Goal()
        goal.frame = frame
        goal.reverse = reverse
        goal.ask_back = ask_back
        goal.replace = replace
        goal.max_speeds = list(max_speeds)
        goal.poses = poses
        goal.start_index = start_index
        goal.allowed_areas = [polygon(allowed or LAWN)]
        goal.obstacles = [polygon(o) for o in obstacles]
        goal.hard_area_edges = list(hard_edges)
        goal.hard_obstacles = [polygon(o) for o in hard]
        goal.body = polygon(body)
        assert self.client.wait_for_server(timeout_sec=10.0), "follow_path not offered"
        future = self.client.send_goal_async(goal, feedback_callback=self._feedback)
        end = time.time() + 10
        while not future.done() and time.time() < end:
            time.sleep(0.02)
        handle = future.result()
        if not wait or not handle.accepted:
            return handle
        return self.result(handle)

    def result(self, handle, timeout=90.0):
        future = handle.get_result_async()
        end = time.time() + timeout
        while not future.done() and time.time() < end:
            time.sleep(0.05)
        assert future.done(), "no result in time"
        return future.result().result

    def _feedback(self, msg):
        with self.lock:
            self.back = msg.feedback.back
            self.backs[bytes(msg.goal_id.uuid)] = msg.feedback.back

    def commands_since(self, t):
        with self.lock:
            return [c for c in self.cmds if c[0] >= t]

    def dock_commands_since(self, t):
        with self.lock:
            return [c for c in self.dock_cmds if c[0] >= t]


class TestFollower(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.world = World()

    @classmethod
    def tearDownClass(cls):
        cls.world.stop()
        rclpy.shutdown()

    def setUp(self):
        w = self.world
        with w.lock:
            w.emergency = False
            w.accuracy = 0.02
            w.publish_pose = True
            w.dock = False
            w.dock_accuracy = 0.02
            w.fix_age = 0.0
            w.rtk_float = False
            w.slide = 0.0
            w.slide_ahead = 0.0
            w.slide_s = 0.0
            w.roll = 0.0
            w.back = False
            w.gate = None
        w.capabilities("2026-01-01")
        w.place(0.0, 0.0, 0.0)
        time.sleep(0.3)

    def test_01_no_driving_without_a_safety_measurement(self):
        self.world.capabilities("")
        time.sleep(0.3)
        t = time.time()
        result = self.world.follow(line_poses(0, 0, 0, 2.0))
        self.assertEqual(result.reason, Result.REASON_NOT_ALLOWED, result.message)
        self.assertTrue(all(v == 0 and w == 0 for _, v, w in self.world.commands_since(t)))

    def test_01b_no_driving_when_the_driver_allows_no_speed(self):
        self.world.capabilities("2026-01-01", max_linear=0.0, max_angular=0.0)
        time.sleep(0.3)
        t = time.time()
        result = self.world.follow(line_poses(0, 0, 0, 2.0))
        self.assertEqual(result.reason, Result.REASON_NOT_ALLOWED, result.message)
        self.assertIn("no speed", result.message)
        self.assertTrue(all(v == 0 and w == 0 for _, v, w in self.world.commands_since(t)))

    def test_02_follows_a_line_and_stops_sending(self):
        result = self.world.follow(line_poses(0, 0, 0, 3.0))
        self.assertEqual(result.reason, Result.REASON_DONE, result.message)
        self.assertEqual(result.index, 30)
        with self.world.lock:
            x, y = self.world.x, self.world.y
        self.assertAlmostEqual(x, 3.0, delta=0.15)
        self.assertAlmostEqual(y, 0.0, delta=0.05)
        cmds = self.world.commands_since(0)
        self.assertLessEqual(max(abs(v) for _, v, _ in cmds), 0.3 + 1e-6)
        self.assertLessEqual(max(abs(w) for _, _, w in cmds), 0.3 + 1e-6)
        # The last command is a zero, then silence.
        self.assertEqual(cmds[-1][1:], (0.0, 0.0))
        t = time.time()
        time.sleep(0.5)
        self.assertEqual(self.world.commands_since(t), [])

    def test_03_emergency_stops(self):
        handle = self.world.follow(line_poses(0, 0, 0, 6.0), wait=False)
        self.assertTrue(handle.accepted)
        time.sleep(2.0)
        with self.world.lock:
            self.world.emergency = True
        result = self.world.result(handle)
        self.assertEqual(result.reason, Result.REASON_EMERGENCY, result.message)
        self.assertGreater(result.index, 0)
        t = time.time()
        time.sleep(0.5)
        self.assertEqual(self.world.commands_since(t), [])

    def test_04_bad_accuracy_stops(self):
        handle = self.world.follow(line_poses(0, 0, 0, 6.0), wait=False)
        time.sleep(1.5)
        with self.world.lock:
            self.world.accuracy = 0.5
        result = self.world.result(handle)
        self.assertEqual(result.reason, Result.REASON_POSITION_ACCURACY, result.message)

    def test_05_lost_pose_stops(self):
        handle = self.world.follow(line_poses(0, 0, 0, 6.0), wait=False)
        time.sleep(1.5)
        with self.world.lock:
            self.world.publish_pose = False
        result = self.world.result(handle)
        self.assertEqual(result.reason, Result.REASON_POSE_LOST, result.message)

    def test_06_leaving_the_allowed_area_stops(self):
        # The path runs out of the lawn: the follower stops 0.5 m beyond its edge.
        result = self.world.follow(line_poses(0, 0, 0, 6.0), allowed=[(-1, -2), (3, -2), (3, 4), (-1, 4)])
        self.assertEqual(result.reason, Result.REASON_OUTSIDE, result.message)
        with self.world.lock:
            x = self.world.x
        self.assertGreater(x, 3.4)
        self.assertLess(x, 3.7)

    def test_07_cancel(self):
        handle = self.world.follow(line_poses(0, 0, 0, 6.0), wait=False)
        time.sleep(1.5)
        handle.cancel_goal_async()
        result = self.world.result(handle)
        self.assertEqual(result.reason, Result.REASON_CANCELED, result.message)

    def test_08_one_path_at_a_time(self):
        first = self.world.follow(line_poses(0, 0, 0, 6.0), wait=False)
        self.assertTrue(first.accepted)
        second = self.world.follow(line_poses(0, 0, 0, 6.0), wait=False)
        self.assertFalse(second.accepted)
        first.cancel_goal_async()
        self.world.result(first)

    def test_08b_a_path_takes_the_place_of_another_without_a_stop(self):
        first = self.world.follow(line_poses(0, 0, 0, 6.0), wait=False)
        time.sleep(3.0)
        poses = line_poses(0, 0, 0, 3.0)
        t = time.time()
        # Slower from 2.0 m on.
        second = self.world.follow(poses, start_index=5, replace=True, wait=False,
                                   max_speeds=[0.0] * 21 + [0.1] * 10)
        self.assertTrue(second.accepted)
        old = self.world.result(first)
        self.assertEqual((old.reason, old.message), (Result.REASON_CANCELED, "replaced"))
        result = self.world.result(second)
        self.assertEqual(result.reason, Result.REASON_DONE, result.message)
        self.assertEqual(result.index, 30)
        with self.world.lock:
            self.assertAlmostEqual(self.world.x, 3.0, delta=0.15)
        driven = [v for _, v, _ in self.world.commands_since(t)]
        self.assertEqual([v for v in driven[:20] if v < 0.15], [], "it slowed down for the change")
        self.assertEqual(driven.count(0.0), 1, "one zero at the end only")
        self.assertLessEqual(max(driven[-60:]), 0.1 + 1e-6)

    def test_08c_a_path_waits_for_the_end_of_a_turn_to_take_the_place(self):
        self.world.place(0.0, 0.0, 2.0)
        first = self.world.follow(line_poses(0, 0, 0, 6.0), wait=False)
        time.sleep(1.0)
        second = self.world.follow(line_poses(0, 0, 0, 2.0), replace=True, wait=False)
        self.assertTrue(second.accepted)
        # None beside the one that waits.
        self.assertFalse(self.world.follow(line_poses(0, 0, 0, 2.0), replace=True, wait=False).accepted)
        old = self.world.result(first)
        self.assertEqual((old.reason, old.message), (Result.REASON_CANCELED, "replaced"))
        with self.world.lock:
            self.assertLess(abs(self.world.yaw), 0.1, "it changed amid the turn")
        self.assertEqual(self.world.result(second).reason, Result.REASON_DONE)

    def test_08d_what_ends_the_path_before_ends_the_one_that_waits(self):
        for cause in ("emergency", "cancel the first", "cancel the second"):
            with self.subTest(cause):
                self.world.place(0.0, 0.0, 2.5)
                first = self.world.follow(line_poses(0, 0, 0, 6.0), wait=False)
                time.sleep(0.5)
                second = self.world.follow(line_poses(0, 0, 0, 6.0), start_index=3, replace=True, wait=False)
                self.assertTrue(second.accepted)
                if cause == "emergency":
                    with self.world.lock:
                        self.world.emergency = True
                else:
                    (first if cause == "cancel the first" else second).cancel_goal_async()
                reason = Result.REASON_EMERGENCY if cause == "emergency" else Result.REASON_CANCELED
                self.assertEqual(self.world.result(first).reason, reason)
                waited = self.world.result(second)
                self.assertEqual((waited.reason, waited.index), (reason, 3))
                time.sleep(0.2)
                t = time.time()
                time.sleep(0.5)
                self.assertEqual(self.world.commands_since(t), [])
                with self.world.lock:
                    self.world.emergency = False
                time.sleep(0.2)

    def test_08f_a_path_that_waits_tells_the_way_back_of_the_turn_before_it(self):
        # The logic listens to the goal that waits alone: without its go nothing drives back.
        w = self.world
        with w.lock:
            w.slide_ahead = 0.12
            w.slide_s = 1.5
            w.gate = (False, True)
        first = w.follow(line_poses(0, 0, math.pi / 2, 3.0), wait=False, ask_back=True)
        second = w.follow(line_poses(0, 0, math.pi / 2, 1.0), wait=False, ask_back=True, replace=True)
        self.assertTrue(second.accepted)
        waits = bytes(second.goal_id.uuid)
        self.assertTrue(w.wait(lambda: w.backs.get(waits), 10), "the goal that waits never asked to go back")
        t = time.time()
        time.sleep(1.5)
        with w.lock:
            self.assertTrue(w.backs[waits])
        self.assertTrue(all(v == 0 for _, v, _ in w.commands_since(t)), "it did not wait")
        with w.lock:
            w.gate = (True, False)
        self.assertTrue(w.wait(lambda: not w.backs[waits], 15), "it never got back")
        with w.lock:
            w.gate = (False, True)
        self.assertEqual(w.result(first).message, "replaced")
        result = w.result(second)
        with w.lock:
            w.gate = None
        self.assertEqual(result.reason, Result.REASON_DONE, result.message)

    def test_08e_an_invalid_path_in_the_place_of_another_stops(self):
        first = self.world.follow(line_poses(0, 0, 0, 6.0), wait=False)
        time.sleep(2.0)
        result = self.world.follow(line_poses(0, 0, 0, 2.0), replace=True, max_speeds=[0.1])
        self.assertEqual(result.reason, Result.REASON_INVALID, result.message)
        self.assertEqual(self.world.result(first).reason, Result.REASON_CANCELED)
        with self.world.lock:
            self.assertEqual(self.world.cmds[-1][1:], (0.0, 0.0))

    def test_09_invalid_paths(self):
        result = self.world.follow(line_poses(0, 0, 0, 0.1))
        self.assertEqual(result.reason, Result.REASON_INVALID)
        self.assertIn("at least 3 poses", result.message)
        result = self.world.follow(line_poses(0, 0, 0, 2.0), allowed=[(0, 0), (1, 1)])
        self.assertEqual(result.reason, Result.REASON_INVALID)
        self.assertIn("fewer than 3 points", result.message)
        result = self.world.follow(line_poses(0, 3, 0, 2.0))
        self.assertEqual(result.reason, Result.REASON_INVALID)
        self.assertIn("too far from the start", result.message)

    def test_10_goes_on_from_a_start_index(self):
        self.world.place(1.5, 0.0, 0.0)
        result = self.world.follow(line_poses(0, 0, 0, 3.0), start_index=15)
        self.assertEqual(result.reason, Result.REASON_DONE, result.message)
        with self.world.lock:
            self.assertAlmostEqual(self.world.x, 3.0, delta=0.15)

    def test_11_follows_a_path_in_the_station_frame(self):
        # The station frame: the docked pose at the origin, the way in along +x; backwards onto it from 0.8 m.
        w = self.world
        with w.lock:
            w.dock = True
        w.place(-0.8, 0.0, math.pi)
        t = time.time()
        corridor = [(-1.0, -0.1), (0.1, -0.1), (0.1, 0.1), (-1.0, 0.1)]
        result = w.follow(facing(line_poses(-0.8, 0.0, 0.0, 0.7), math.pi), allowed=corridor,
                          frame=FollowPath.Goal.FRAME_DOCK, reverse=True)
        self.assertEqual(result.reason, Result.REASON_DONE, result.message)
        with w.lock:
            x, y = w.x, w.y
        self.assertAlmostEqual(x, -0.1, delta=0.12)
        self.assertAlmostEqual(y, 0.0, delta=0.05)
        # Only on follower/dock_cmd_vel, backwards, ending with a zero; nothing on follower/cmd_vel.
        dock_cmds = w.dock_commands_since(t)
        self.assertGreater(len(dock_cmds), 10)
        self.assertTrue(all(v <= 0 for _, v, _ in dock_cmds))
        self.assertEqual(dock_cmds[-1][1:], (0.0, 0.0))
        self.assertEqual(w.commands_since(t), [])

    def test_12_the_station_frame_needs_the_accuracy_of_the_dock(self):
        # From the marker 0.03 m at the docked place and 0.09 m worse per m from it, whatever the map allows: 0.11 m
        # is refused 0.8 m out (limit 0.102 m), 0.04 m drives until about 0.11 m before the station.
        w = self.world
        with w.lock:
            w.dock = True
            w.accuracy = 0.04
            w.dock_accuracy = 0.11
        w.place(-0.8, 0.0, math.pi)
        result = w.follow(facing(line_poses(-0.8, 0.0, 0.0, 0.7), math.pi), frame=FollowPath.Goal.FRAME_DOCK,
                          reverse=True)
        self.assertEqual(result.reason, Result.REASON_POSITION_ACCURACY, result.message)
        self.assertIn("worse than 0.10 m", result.message)
        with w.lock:
            self.assertAlmostEqual(w.x, -0.8, delta=0.02)
            w.dock_accuracy = 0.04
        # As in place: under load the follower takes a while to see the new accuracy.
        time.sleep(0.3)
        result = w.follow(facing(line_poses(-0.8, 0.0, 0.0, 0.7), math.pi), frame=FollowPath.Goal.FRAME_DOCK,
                          reverse=True)
        self.assertEqual(result.reason, Result.REASON_POSITION_ACCURACY, result.message)
        with w.lock:
            self.assertLess(w.x, -0.08)
            self.assertGreater(w.x, -0.2)
        # The map pose is 5 m away: a path there in the map frame is fine, its accuracy is the map's.
        with w.lock:
            w.dock_accuracy = 0.02
        w.place(-0.8, 0.0, math.pi)
        result = w.follow(facing(line_poses(4.2, 0.0, 0.0, 0.7), math.pi), frame=FollowPath.Goal.FRAME_MAP,
                          reverse=True)
        self.assertEqual(result.reason, Result.REASON_DONE, result.message)

    def test_13_without_a_dock_pose_or_with_an_unknown_frame(self):
        w = self.world
        result = w.follow(line_poses(0, 0, 0, 1.0), frame=FollowPath.Goal.FRAME_DOCK)
        self.assertEqual(result.reason, Result.REASON_POSE_LOST, result.message)
        result = w.follow(line_poses(0, 0, 0, 1.0), frame=2)
        self.assertEqual(result.reason, Result.REASON_INVALID)
        self.assertIn("unknown frame 2", result.message)

    def test_14_no_turn_on_the_spot_without_a_fresh_fix(self):
        w = self.world
        with w.lock:
            w.fix_age = 3.0
        # The follower turns by the pose it has; the old one first.
        time.sleep(0.3)
        began = time.time()
        handle = w.follow(line_poses(0, 0, math.pi / 2, 1.0), wait=False)
        time.sleep(3.0)
        # It stands and keeps saying so; the path goes on.
        commands = w.commands_since(began)
        self.assertGreater(len(commands), 20)
        self.assertFalse([c for c in commands if c[1] != 0.0 or c[2] != 0.0], commands[:5])
        with w.lock:
            self.assertEqual(w.yaw, 0.0)
            w.fix_age = 0.1
        result = w.result(handle)
        self.assertEqual(result.reason, Result.REASON_DONE, result.message)
        # A fix that old does not stop a drive along the path.
        w.place(0.0, 0.0, 0.0)
        with w.lock:
            w.fix_age = 3.0
        time.sleep(0.3)
        result = w.follow(line_poses(0, 0, 0, 1.0))
        self.assertEqual(result.reason, Result.REASON_DONE, result.message)

    def test_15_a_turn_that_slides_away_ends_the_path(self):
        # Beside its heading, again after each drive back: TURN_SLIDE after the tries.
        w = self.world
        with w.lock:
            w.slide = 0.12
        result = w.follow(line_poses(0, 0, math.pi, 1.0))
        self.assertEqual(result.reason, Result.REASON_TURN_SLIDE, result.message)
        self.assertIn("from the place of the turn on the spot (limit 0.15 m)", result.message)
        time.sleep(0.7)
        with w.lock:
            y, turned = w.y, w.yaw
        # Stopped soon after the limit of the last try, before the turn got done.
        self.assertGreater(y, 0.15)
        self.assertLess(y, 0.65)
        self.assertLess(abs(turned), 3.0)

    def test_15b_a_turn_that_slides_along_its_heading_drives_back_and_turns_again(self):
        w = self.world
        with w.lock:
            w.slide_ahead = 0.12
            w.slide_s = 1.5
            w.cmds = []
        result = w.follow(line_poses(0, 0, math.pi / 2, 1.0))
        self.assertEqual(result.reason, Result.REASON_DONE, result.message)
        with w.lock:
            cmds = list(w.cmds)
        # Back to the place of the turn: backwards without turning, before the path drove on.
        self.assertTrue(any(v < 0 and w_ == 0 for _, v, w_ in cmds), cmds[:40])

    def test_15c_with_ask_back_it_goes_back_and_on_only_on_the_gate(self):
        w = self.world
        with w.lock:
            w.slide_ahead = 0.12
            w.slide_s = 1.5
            w.cmds = []
            # As the logic says before it knows: on, not back.
            w.gate = (False, True)
        handle = w.follow(line_poses(0, 0, math.pi / 2, 1.0), wait=False, ask_back=True)
        self.assertTrue(handle.accepted)
        self.assertTrue(w.wait(lambda: w.back, 10), "it never asked to go back")
        t = time.time()
        time.sleep(4.0)
        self.assertTrue(all(v == 0 and turn == 0 for _, v, turn in w.commands_since(t)), "it did not wait")
        with w.lock:
            w.gate = (True, False)
        self.assertTrue(w.wait(lambda: not w.back, 15), "it never got back")
        self.assertTrue(any(v < 0 for _, v, _ in w.commands_since(t)))
        t = time.time()
        time.sleep(1.5)
        self.assertTrue(all(v == 0 and turn == 0 for _, v, turn in w.commands_since(t)), "it did not wait to go on")
        with w.lock:
            w.gate = (False, True)
        result = w.result(handle)
        with w.lock:
            w.gate = None
        self.assertEqual(result.reason, Result.REASON_DONE, result.message)

    def test_16_a_turn_without_room_for_the_body_ends_the_path_before_it(self):
        w = self.world
        # The box of the Tron, 0.3 m beside the upper edge of the lawn, facing along it.
        body = [(0.6, 0.235), (-0.12, 0.235), (-0.12, -0.235), (0.6, -0.235)]
        w.place(2.0, 3.7, 0.0)
        result = w.follow(line_poses(2.0, 3.7, math.pi / 2, 1.0), body=body)
        self.assertEqual(result.reason, Result.REASON_OUTSIDE, result.message)
        self.assertIn("by 90 deg, the body would get 0.34 m further out of the allowed areas", result.message)
        with w.lock:
            self.assertEqual(w.yaw, 0.0)
        # Turning the other way it has the room.
        result = w.follow(line_poses(2.0, 3.7, -math.pi / 2, 1.0), body=body)
        self.assertEqual(result.reason, Result.REASON_DONE, result.message)

    def test_17_slower_on_a_slope(self):
        w = self.world
        handle = w.follow(line_poses(0, 0, 0, 10.0), wait=False)
        self.assertTrue(handle.accepted)
        time.sleep(4.0)
        level = [v for _, v, _ in w.commands_since(time.time() - 1.0)]
        self.assertGreater(max(level), 0.29)
        with w.lock:
            w.roll = math.radians(10.0)
        # Braking onto the cap at the deceleration of the follower (0.1 m/s² here) takes 1 s.
        time.sleep(1.5)
        t = time.time()
        time.sleep(3.0)
        sloped = [v for _, v, _ in w.commands_since(t)]
        self.assertTrue(sloped)
        self.assertLessEqual(max(sloped), 0.2 + 1e-6)
        with w.lock:
            w.roll = 0.0
        # Level for 2 s: full speed again.
        time.sleep(3.5)
        level = [v for _, v, _ in w.commands_since(time.time() - 0.5)]
        self.assertGreater(max(level), 0.25)
        result = w.result(handle)
        self.assertEqual(result.reason, Result.REASON_DONE, result.message)

    def test_18_the_body_over_a_hard_edge_ends_the_path(self):
        w = self.world
        body = [(0.6, 0.235), (-0.12, 0.235), (-0.12, -0.235), (0.6, -0.235)]
        bed = [(0.5, 0.4), (6.0, 0.4), (6.0, 1.4), (0.5, 1.4)]
        # 0.1 m wide: the side gets right through it.
        wall = [(0.5, 0.4), (6.0, 0.4), (6.0, 0.5), (0.5, 0.5)]
        # Along the upper edge of the lawn, along a bed, along a wall: the path keeps the body inside. Pushed aside, the
        # side gets 0.185 m over the edge, into the bed, and the follower steers back slower than kHardEdgeHold.
        for y0, y1, edges, hard in ((3.5, 3.95, [True], []), (0.0, 0.35, [], [bed]), (0.0, 0.35, [], [wall])):
            for hard_edge in (True, False):
                w.place(1.0, y0, 0.0)
                handle = w.follow(line_poses(1.0, y0, 0.0, 6.0), body=body, wait=False,
                                  hard_edges=edges if hard_edge else [], hard=hard if hard_edge else [])
                self.assertTrue(handle.accepted)
                time.sleep(2.0)
                with w.lock:
                    w.y = y1
                result = w.result(handle)
                if hard_edge:
                    self.assertEqual(result.reason, Result.REASON_OUTSIDE, result.message)
                    self.assertIn("beyond a hard edge of the map", result.message)
                    self.assertTrue(result.escape, "no way back in")
                else:
                    # Where the edge is the line of the mower's middle it steers back and goes on.
                    self.assertEqual(result.reason, Result.REASON_DONE, result.message)

    def test_19_on_rtk_float_slow_and_not_near_a_hard_edge(self):
        w = self.world
        handle = w.follow(line_poses(0, 0, 0, 8.0), wait=False)
        self.assertTrue(handle.accepted)
        time.sleep(4.0)
        self.assertGreater(max(v for _, v, _ in w.commands_since(time.time() - 1.0)), 0.29)
        with w.lock:
            w.rtk_float = True
        time.sleep(2.5)
        t = time.time()
        time.sleep(2.0)
        slow = [v for _, v, _ in w.commands_since(t)]
        self.assertTrue(slow)
        self.assertLessEqual(max(slow), 0.15 + 1e-6)
        with w.lock:
            w.rtk_float = False
        result = w.result(handle)
        self.assertEqual(result.reason, Result.REASON_DONE, result.message)
        # Along a bed 0.165 m beside the body: fine on RTK fixed, on RTK float the path ends at once.
        body = [(0.6, 0.235), (-0.12, 0.235), (-0.12, -0.235), (0.6, -0.235)]
        bed = [(0.5, 0.4), (6.0, 0.4), (6.0, 1.4), (0.5, 1.4)]
        for rtk_float in (False, True):
            w.place(1.0, 0.0, 0.0)
            with w.lock:
                w.rtk_float = rtk_float
            result = w.follow(line_poses(1.0, 0.0, 0.0, 3.0), body=body, hard=[bed])
            if rtk_float:
                self.assertEqual(result.reason, Result.REASON_POSITION_ACCURACY, result.message)
                self.assertIn("RTK float", result.message)
                self.assertLess(w.x, 1.2)
            else:
                self.assertEqual(result.reason, Result.REASON_DONE, result.message)
