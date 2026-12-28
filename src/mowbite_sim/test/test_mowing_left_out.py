"""The way back to where the job stands, and leaving out a piece of a path. Put aside on the outline, where the planner
finds no way back to a pose along the edge, the mower gets there along the path with the blade off instead of pausing.
Where the position goes twice at one place of the fill of a small lawn (W1), the logic leaves out the piece ahead of the
mower, mows the rest and the piece once the plan is done, and the job completes with nothing left out. The status never
goes back along the plan and shows the piece.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_mowing_left_out.py
"""
import json
import math
import os
import shutil
import sys
import tempfile
import time
import unittest

import launch
import launch_testing.actions
import rclpy
from launch.actions import TimerAction
from mowbite_msgs.msg import MapStatus, MqttPublish, RobotPose, RobotState, RpcError, RpcRequest, RpcResponse
from mowbite_msgs.srv import ReplaceMap, SetPose
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import LATCHED, SimProbe, mosquitto, mqtt_connect, sim_files, sim_stack  # noqa: E402

WORK = tempfile.mkdtemp(prefix="mowbite_left_out_")
STATE, FLAGS, RX, DATA = sim_files(WORK)
CONFIG = os.path.join(WORK, "left_out.yaml")

LAWN = [(-0.41, -0.11), (3.59, -0.11), (3.59, 1.89), (-0.41, 1.89)]
GARDEN = {
    "frame": "utm",
    "areas": [{"id": "lawn", "properties": {"type": "mow", "name": "Lawn", "outline_count": 1},
               "outline": [{"x": x, "y": y} for x, y in LAWN]}],
    "docking_stations": [],
}

with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n    allow_blade: true\n"
            "mowbite_logic:\n  ros__parameters:\n    mow_with_blade: true\n    gps_wait_time: 2.0\n"
            "    geometry:\n      antenna_x: 0.098\n      antenna_y: 0.0\n"
            # Without a fix the position is lost after 0.4 m, so that two losses in a row lie within 1 m.
            "mowbite_localization:\n  ros__parameters:\n    accuracy_growth_per_m: 0.2\n")

# gnss_quality of fake_tron: no fix, RTK fix.
NO_FIX = 0
FIX = 4

MQTT_PORT = 18839


def generate_test_description():
    # A broker of its own: the probe reads robot_state/json as the app does.
    return launch.LaunchDescription([mosquitto(WORK, MQTT_PORT),
                                     TimerAction(period=1.0, actions=[sim_stack(WORK, MQTT_PORT, extra_config=CONFIG)]),
                                     launch_testing.actions.ReadyToTest()]), {}


class Probe(SimProbe):
    def __init__(self):
        super().__init__("left_out_probe", state=STATE, flags=FLAGS, log=RX)
        self.status = None
        self.pose = None
        self.robot = None
        # (area, path, index) of every robot_state while mowing; robot_state/json as the app gets it, its retry objects.
        self.places = []
        self.state = None
        self.retries = []
        self.node.create_subscription(MapStatus, "map/status", self._set("status"), LATCHED)
        self.node.create_subscription(RobotPose, "localization/pose", self._set("pose"), 10)
        self.node.create_subscription(RobotState, "bridge/robot_state", self._robot, 10)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.app = mqtt_connect("left_out_app", MQTT_PORT, self._app, "robot_state/json")
        self.node.create_subscription(RpcResponse, "bridge/rpc/response", self._response, 10)
        self.node.create_subscription(RpcError, "bridge/rpc/error", self._error, 10)
        self.rpc_pub = self.node.create_publisher(RpcRequest, "bridge/rpc/request", 10)
        self.action_pub = self.node.create_publisher(String, "bridge/action", 10)
        self.replace_map = self.node.create_client(ReplaceMap, "map/replace")
        self.set_pose = self.node.create_client(SetPose, "localization/set_pose")
        self.start()

    def _robot(self, msg):
        with self.lock:
            self.robot = msg
            if msg.current_state == "MOWING" and msg.current_path >= 0:
                self.places.append((msg.current_area, msg.current_path, msg.current_path_index))

    def _app(self, _client, _userdata, message):
        state = json.loads(message.payload)
        with self.lock:
            self.state = state
            if state.get("retry"):
                self.retries.append(state["retry"])

    def at(self):
        truth = self.truth()
        return (truth["x"], truth["y"]) if truth else None

    def lose_fix(self, since):
        """No fix until the logic paused for the position, then the fix again."""
        self.flags(gnss_quality=NO_FIX)
        paused = self.event(since, "STATE", 15, state="PAUSED")
        self.flags(gnss_quality=FIX)
        return paused


class TestMowingLeftOut(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.probe = Probe()
        cls.probe.flags(gnss_quality=FIX)

    @classmethod
    def tearDownClass(cls):
        cls.probe.app.loop_stop()
        cls.probe.stop()
        rclpy.shutdown()
        shutil.rmtree(WORK, ignore_errors=True)

    def test_01_lawn_and_a_start(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.status is not None and p.status.datum_state != MapStatus.DATUM_UNKNOWN, 30))
        request = ReplaceMap.Request()
        request.map = json.dumps(GARDEN)
        answer = p.call(p.replace_map, request)
        self.assertTrue(answer.success, answer.message)
        self.assertTrue(p.wait(lambda: p.status.mowing_allowed, 10))
        request = SetPose.Request()
        request.pose.orientation.w = 1.0
        p.call(p.set_pose, request)
        self.assertTrue(p.wait(lambda: p.pose is not None and p.pose.heading_valid
                               and p.pose.position_accuracy < 0.1, 30), "no good pose with a heading")
        plan = (p.rpc("mowing.plan", {"area_id": "lawn"}, 60) or {}).get("result")
        self.assertTrue(plan, "no plan")
        lanes = [i for i, path in enumerate(plan["paths"]) if not path["is_outline"]]
        type(self).fill = max(lanes, key=lambda i: plan["paths"][i]["pose_index"][-1])
        since, _ = p.started(lambda: p.act("mowing.start"))
        self.assertIsNotNone(p.event(since, "STATE", 10, state="MOWING"))

    def test_02_put_aside_on_the_outline_it_comes_back_along_it_with_the_blade_off(self):
        p = self.probe

        def straight():
            t = p.truth()
            on = p.robot is not None and p.robot.current_path == 0 and p.robot.blade_running
            if not on or abs(math.sin(t["yaw"])) > 0.05 or not 1.0 < t["x"] < 2.4 or t["linear"] < 0.1:
                return None
            return t
        at = p.wait(straight, 200)
        self.assertIsNotNone(at, "the mower never mowed straight along the edge")
        since = len(p.events)
        p.act("mowing.pause")
        self.assertIsNotNone(p.event(since, "STATE", 10, state="PAUSED"))
        self.assertTrue(p.wait(lambda: (p.truth() or {}).get("linear") == 0.0, 3), p.truth())
        still, poses = p.standing()
        self.assertTrue(still, poses)
        stopped = p.truth()
        p.flags(gnss_quality=FIX, place=[stopped["x"], 0.89, math.degrees(stopped["yaw"])])
        self.assertTrue(p.wait(lambda: abs(p.pose.y - 0.89) < 0.1 and p.pose.position_accuracy < 0.1, 30), p.pose)
        since = len(p.events)
        rows = len(p.places)
        p.act("mowing.continue")
        self.assertIsNotNone(p.event(since, "BLADES", 180, enabled=True), [e["type"] for e in p.events[since:]])
        back = p.truth()
        types = [(e["type"], e.get("state"), e.get("reason")) for e in p.events[since:]]
        self.assertFalse(any(e["type"] == "STATE" and e["state"] == "PAUSED" for e in p.events[since:]), types)
        left = [e for e in p.events[since:] if e["type"] == "PIECE_LEFT_OUT"]
        print(f"put aside at {stopped['x']:.2f}, {stopped['y']:.2f}: mows on at {back['x']:.2f}, {back['y']:.2f}, "
              f"left out {left}", flush=True)
        self.assertGreater(len(p.places), rows)
        self.assertFalse(left, types)
        self.assertLess(math.dist((back["x"], back["y"]), (stopped["x"], stopped["y"])), 0.5, types)

    def test_03_the_second_loss_at_a_place_of_the_fill_leaves_the_piece_out(self):
        p = self.probe

        def lane():
            """Where it mows straight along the fill with at least 2.6 m of the lawn ahead."""
            t = p.truth()
            if not (p.robot is not None and p.robot.current_state == "MOWING" and p.robot.current_path == self.fill
                    and p.robot.blade_running) or abs(math.sin(t["yaw"])) > 0.05 or t["linear"] < 0.1:
                return None
            return p.at() if (LAWN[1][0] - t["x"] if math.cos(t["yaw"]) > 0 else t["x"] - LAWN[0][0]) > 2.6 else None
        first = p.wait(lane, 300)
        self.assertIsNotNone(first, "the mower never mowed straight along the fill")
        self.assertIsNotNone(p.lose_fix(len(p.events)), "no pause for the lost position")
        self.assertIsNotNone(p.event(len(p.events) - 1, "STATE", 30, state="MOWING"), "mowing did not go on")
        # 0.2 m on from the first loss, well within 1 m.
        self.assertTrue(p.wait(lambda: math.dist(p.at(), first) >= 0.2, 30), "the mower did not go on")
        since = len(p.events)
        p.lose_fix(since)
        left = p.event(since, "PIECE_LEFT_OUT", 10)
        self.assertIsNotNone(left, [e["type"] for e in p.events[since:]])
        self.assertEqual(left["reason"], "POSITION_UNSTABLE")
        self.assertTrue(left["retry"])
        self.assertEqual(left["path"], self.fill)
        self.assertGreater(left["left_out"], 1.5)
        type(self).left = left
        self.assertTrue(p.wait(lambda: any(piece.retry for piece in p.robot.left_out), 5))
        self.assertTrue(p.wait(lambda: p.state is not None and p.state.get("left_out"), 5), p.state)
        state = p.state
        self.assertEqual(state["left_out"][0]["first"], left["first"])

    def test_04_the_piece_is_mowed_once_the_plan_is_done_and_the_job_completes(self):
        p = self.probe
        self.assertIsNotNone(getattr(self, "left", None), "no piece was left out")
        mowed = p.event(0, "PIECE_MOWED", 900)
        self.assertIsNotNone(mowed, [e["type"] for e in p.events[-30:]])
        self.assertEqual((mowed["path"], mowed["first"], mowed["last"]),
                         (self.left["path"], self.left["first"], self.left["last"]))
        self.assertTrue(p.retries, "robot_state/json never showed the piece mowed again")
        self.assertEqual(p.retries[0]["first"], self.left["first"])
        done = p.event(0, "JOB_COMPLETE", 120)
        self.assertIsNotNone(done)
        self.assertNotIn("left_out_pieces", done)
        self.assertFalse(any(e["type"] == "PIECE_LEFT_OUT" and not e["retry"] for e in p.events))
        # current_path and current_path_index never went back along the plan.
        with p.lock:
            places = list(p.places)
        self.assertTrue(all(a <= b for a, b in zip(places, places[1:])),
                        next(((a, b) for a, b in zip(places, places[1:]) if a > b), None))
