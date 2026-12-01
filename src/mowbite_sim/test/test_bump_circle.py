"""A hit of the bumper on a lane in the whole stack of sim.launch.py: the bumper of the simulated Tron stops the mower
while it mows straight ahead, with obstacle_mode show (below avoid). The logic keeps a circle ahead of the nose and
tells of it (OBSTACLE_BUMPED, keep_out/json); after the release and continue the planner cuts the plan by the circle,
the mower turns away on the spot and drives around it with the blade on. Checked on the true pose of fake_tron: the
circle lies ahead of where the mower stood, as wide as the body and beyond where the body reaches turning on the spot;
the body stays out of the inner circle from the hit on, and the mower mows on.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_bump_circle.py
"""
import json
import math
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from obstacle_scene import Lawn, ObstacleSim, Stage  # noqa: E402
from sim_common import sim_description, tron_geometry, wrap  # noqa: E402

STAGE = Stage("bump_circle", mode_max=3)
LAWN = Lawn((-0.41, -0.11), (6.59, 6.89))
# The body around base_link (m).
FRONT = float(tron_geometry("robot_front"))
REAR = float(tron_geometry("robot_rear"))
HALF_WIDTH = float(tron_geometry("robot_width")) / 2
# From base_link to the middle of the circle: at least the front, the gap and the inner radius; at most the corners of
# the box of the body instead of the front (m).
AHEAD_MIN = FRONT + 0.08 + HALF_WIDTH
AHEAD_MAX = math.hypot(FRONT, HALF_WIDTH) + 0.08 + HALF_WIDTH
# Between the estimate the circle is made from and the true pose (m, rad).
POSE_ERROR = 0.06
YAW_ERROR = 0.08
# The clearance of the logic on a way around, and how far the box of the body may reach into the inner circle: the
# body is narrower at its front corners than its box, and the follower strays (m).
CLEARANCE = 0.30
INTO_INNER = 0.03


def generate_test_description():
    return sim_description(STAGE.work, 18861, extra_config=STAGE.config, settings={"obstacle_mode": 1})


def clearance(t, x, y, radius):
    """m between the box of the body at the true pose t and the edge of a circle at x, y (negative: they overlap)."""
    c, s = math.cos(t["yaw"]), math.sin(t["yaw"])
    dx, dy = x - t["x"], y - t["y"]
    along, side = dx * c + dy * s, -dx * s + dy * c
    out_along = max(-REAR - along, 0.0, along - FRONT)
    out_side = max(abs(side) - HALF_WIDTH, 0.0)
    return math.hypot(out_along, out_side) - radius


class TestBumpCircle(ObstacleSim, unittest.TestCase):
    STAGE = STAGE
    LAWN = LAWN
    PROBE_NAME = "bump_circle_probe"

    def test_01_mowing_on_the_lawn(self):
        self.mow_on_the_lawn()

    def test_02_a_hit_on_a_lane_leaves_a_circle_the_mower_drives_around(self):
        p = self.probe
        start = p.straight_run(5.0, timeout=600.0, ahead_inner=2.2)
        self.assertIsNotNone(start, "no straight run")
        since = len(p.events)
        p.flags(bumper_left=1)
        paused = p.event(since, "STATE", 5, state="PAUSED")
        self.assertIsNotNone(paused, [e["type"] for e in p.events[since:]])
        self.assertEqual(paused["reason"], "EMERGENCY", paused)
        bumped = p.event(since, "OBSTACLE_BUMPED", 5)
        self.assertIsNotNone(bumped, [e["type"] for e in p.events[since:]])
        still, poses = p.standing()
        self.assertTrue(still, poses)
        stood = p.truth()
        cx, cy = bumped["keep_out_x"], bumped["keep_out_y"]
        ahead = math.hypot(cx - stood["x"], cy - stood["y"])
        bearing = wrap(math.atan2(cy - stood["y"], cx - stood["x"]) - stood["yaw"])
        self.assertGreater(ahead, AHEAD_MIN - POSE_ERROR, bumped)
        self.assertLess(ahead, AHEAD_MAX + POSE_ERROR, bumped)
        self.assertLess(abs(bearing), YAW_ERROR, bumped)
        self.assertAlmostEqual(bumped["keep_out_r"], HALF_WIDTH + CLEARANCE, delta=0.002)
        # The map of the app shows it.
        shown = p.wait(lambda: json.loads(p.latest.get("keep_out/json", "{}")).get("circles"), 3)
        self.assertEqual([(c["x"], c["y"], c["r"], c["source"]) for c in shown or []],
                         [(cx, cy, bumped["keep_out_r"], "bumper")], shown)
        self.assertLess(abs(shown[0]["since"] - time.time()), 30, shown)
        # One hit, one circle, while the bumper stays pressed.
        time.sleep(2.0)
        self.assertEqual(len([e for e in p.events[since:] if e["type"] == "OBSTACLE_BUMPED"]), 1)
        p.flags()
        answer = p.rpc("emergency.reset", {"client": "test"})
        self.assertEqual((answer or {}).get("result", {}).get("released"), True, answer)
        self.assertTrue(p.wait(lambda: not p.robot.emergency, 10), "the emergency stayed")
        time.sleep(2.0)
        still, poses = p.standing()
        self.assertTrue(still, poses)
        self.assertEqual(p.robot.current_state, "PAUSED")
        since = len(p.events)
        index = len(p.track)
        answer = p.rpc("mowing.continue", {"client": "test"})
        self.assertEqual(answer, {"result": {"state": "MOWING", "sub_state": ""}})
        self.assertIsNotNone(p.event(since, "BLADES", 60, enabled=True), "the blade stayed off")
        time.sleep(90.0)
        self.assertEqual(p.robot.current_state, "MOWING", [e for e in p.events[since:] if e["type"] == "STATE"])
        self.assertEqual([e for e in p.events[since:] if e["type"] in ("EMERGENCY", "OBSTACLE_BUMPED")], [])
        with p.lock:
            track = list(p.track[index:])
        nearest = min(clearance(t, cx, cy, HALF_WIDTH) for t in track)
        moved = sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"]) for a, b in zip(track, track[1:]))
        turned = max(abs(wrap(t["yaw"] - stood["yaw"])) for t in track)
        print(f"bump circle: {ahead:.3f} m ahead, the body {nearest:.3f} m from the inner circle at the nearest, "
              f"moved {moved:.1f} m")
        self.assertGreater(nearest, -INTO_INNER, f"the body came {-nearest:.2f} m into the inner circle")
        self.assertGreater(moved, 5.0, "it hardly moved after the hit")
        self.assertGreater(turned, 0.4, "it never turned away")
