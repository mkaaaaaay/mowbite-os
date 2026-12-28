"""Tests of sim_common: standing() judges from the pose at the call, whatever the age of the state file.

Run in a sourced workspace: python3 -m unittest /ws/src/mowbite_sim/test/test_sim_common.py -v
"""
import math
import os
import sys
import threading
import time
import unittest
from types import SimpleNamespace

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from obstacle_scene import ObstacleProbe  # noqa: E402
from sim_common import SimProbe  # noqa: E402

SPEED = 0.5
# The state file of the board below is renewed this often; fake_tron does it every 0.2 s.
PERIOD = 0.5
# standing() is called this long after the start: the file still holds the state of the start.
CALL = 0.35


class Board:
    """The state file of a board that drives straight at SPEED until `stops` s after its start."""
    poll = 0.01

    def __init__(self, stops, moved=True):
        self.start = time.monotonic()
        self.stops = stops
        self.moved = moved

    def truth(self):
        taken = math.floor((time.monotonic() - self.start) / PERIOD) * PERIOD
        state = {"x": SPEED * min(taken, self.stops), "y": 0.0, "clock": self.start + taken,
                 "moved": self.start + min(taken, self.stops)}
        if not self.moved:
            del state["moved"]
        return state

    def standing(self):
        time.sleep(max(0.0, self.start + CALL - time.monotonic()))
        return SimProbe.standing(self)


class SpeedTest(unittest.TestCase):
    # The recorder reads five times a second what the board writes five times a second: it misses a pose or reads one
    # twice now and then.
    def test_a_missed_pose_does_not_make_the_mower_faster(self):
        for times in ((0.0, 0.2, 0.4, 0.6, 0.8, 1.2), (0.0, 0.2, 0.2, 0.4, 0.6, 0.8)):
            probe = SimpleNamespace(lock=threading.Lock(), track=[{"t": t, "x": 0.3 * t, "y": 0.0} for t in times])
            self.assertAlmostEqual(ObstacleProbe.speed(probe), 0.3)


class StandingTest(unittest.TestCase):
    def test_a_stop_before_the_call_stands_although_the_file_is_older(self):
        still, (a, b) = Board(stops=0.2).standing()
        self.assertTrue(still, (a, b))
        self.assertAlmostEqual(a["x"], SPEED * 0.2)

    def test_what_it_drove_up_to_the_call_does_not_count(self):
        still, (a, b) = Board(stops=CALL + 0.03).standing()
        self.assertTrue(still, (a, b))
        self.assertAlmostEqual(b["x"] - a["x"], SPEED * (CALL + 0.03))

    def test_rolling_on_after_the_call_does_not_stand(self):
        still, poses = Board(stops=CALL + 0.25).standing()
        self.assertFalse(still, poses)

    def test_driving_on_after_the_call_does_not_stand(self):
        still, (a, b) = Board(stops=1.0).standing()
        self.assertFalse(still, (a, b))
        # From the state read first: nothing tells where the mower was at the call.
        self.assertEqual(a["x"], 0.0)

    def test_a_state_without_the_time_of_the_last_move_counts_as_read(self):
        still, (a, b) = Board(stops=0.2, moved=False).standing()
        self.assertFalse(still, (a, b))
        self.assertEqual(a["x"], 0.0)

    def test_a_board_that_never_moved_stands(self):
        still, poses = Board(stops=0.0).standing()
        self.assertTrue(still, poses)


if __name__ == "__main__":
    unittest.main()
