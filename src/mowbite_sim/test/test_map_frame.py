"""A mower with a map in the frame before (y to true north) starts with this version, at 6.1 degrees east where grid
north is 2.3 degrees off: the data goes to schema 2 at the start, the area driven round when it was recorded turns with
the lawn, the rest waits for an answer and nothing drives by itself. The mower stands on its contacts, so the station
finds its place without one. map.frame.confirm settles the others; then a job leaves the station, mows inside the true
lawn and docks again.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_map_frame.py
"""
import hashlib
import importlib.machinery
import importlib.util
import json
import math
import os
import shutil
import sys
import tempfile
import time
import unittest

import rclpy
from mowbite_msgs.msg import HardwareStatus, MapStatus, MqttPublish, RobotPose, RpcError, RpcRequest, RpcResponse
from std_msgs.msg import Bool, String

_here = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, _here)
from sim_common import LATCHED, SimProbe, sim_description, sim_files, write_json  # noqa: E402
from sim_common import TestShutdown  # noqa: E402,F401

_loader = importlib.machinery.SourceFileLoader("utm_grid", os.path.join(_here, "..", "scripts", "utm_grid.py"))
_spec = importlib.util.spec_from_loader("utm_grid", _loader)
_module = importlib.util.module_from_spec(_spec)
_loader.exec_module(_module)

WORK = tempfile.mkdtemp(prefix="mowbite_map_frame_")
STATE, FLAGS, RX, DATA = sim_files(WORK)
CONFIG = os.path.join(WORK, "frame.yaml")
DATUM = {"schema": 1, "datum_lat": 52.0, "datum_long": 6.1, "datum_height": 50.0}
GRID = _module.UtmGrid(DATUM["datum_lat"], DATUM["datum_long"])
E2 = 6.69437999014e-3
A = 6378137.0

# Where things truly are, in the grid. 58 m from the datum the two frames are 2.3 m apart. The mower stands on its
# contacts, facing east.
DOCKED = (50.0, 30.0)
YARD = [(50.5, 28.0), (55.0, 28.0), (55.0, 32.0), (50.5, 32.0)]
PATCH = [(52.0, 29.5), (53.6, 29.5), (53.6, 30.5), (52.0, 30.5)]
BED = [(54.0, 31.0), (54.6, 31.0), (54.6, 31.6), (54.0, 31.6)]
PHOTO = [(54.0, 28.4), (54.6, 28.4), (54.6, 29.0), (54.0, 29.0)]


# The dimensions the mower had when it drove an outline, as set_recorded_body leaves them.
BODY = {"body_width": 0.45}


def before(point):
    """The place of a point of the grid in the frame before: the plane at the datum, y to true north."""
    lat, lon = GRID.to_geodetic(*point)
    phi = math.radians(DATUM["datum_lat"])
    w = 1.0 - E2 * math.sin(phi) ** 2
    return (math.radians(lon - DATUM["datum_long"]) * A / math.sqrt(w) * math.cos(phi),
            math.radians(lat - DATUM["datum_lat"]) * A * (1.0 - E2) / w ** 1.5)


def driven(corners):
    """The outline as the recording leaves it: a point every 0.2 m."""
    points = []
    for (x0, y0), (x1, y1) in zip(corners, corners[1:] + corners[:1]):
        n = max(1, round(math.hypot(x1 - x0, y1 - y0) / 0.2))
        points += [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(n)]
    return points


def area(name, kind, corners, **properties):
    return {"id": name, "properties": {"type": kind, "name": name, **properties},
            "outline": [dict(zip("xy", p)) for p in corners]}


def old_map():
    turned = [before(p) for p in (DOCKED, (DOCKED[0] - 1.0, DOCKED[1]))]
    heading = math.atan2(turned[1][1] - turned[0][1], turned[1][0] - turned[0][0])
    return {"areas": [area("yard", "nav", [before(p) for p in driven(YARD)], recorded_body=BODY),
                      area("patch", "mow", [before(p) for p in driven(PATCH)], recorded_body=BODY, outline_count=1),
                      area("bed", "obstacle", [before(p) for p in BED]),
                      # Drawn on the aerial view, which was in the grid all along.
                      area("photo", "obstacle", PHOTO, drawn=True)],
            "docking_stations": [{"id": "dock", "position": dict(zip("xy", turned[0])), "heading": heading}]}


with open(CONFIG, "w") as f:
    f.write("tron_mcu:\n  ros__parameters:\n    safety_measurement_date: \"simulation\"\n    allow_blade: true\n"
            "mowbite_logic:\n  ros__parameters:\n    dock_guide: none\n"
            "    geometry:\n      antenna_x: 0.098\n      antenna_y: 0.0\n"
            f"fake_tron:\n  ros__parameters:\n    dock: [{DOCKED[0]}, {DOCKED[1]}, 180.0]\n    dock_contact_x: -0.10\n"
            f"    args: [\"--start\", \"{DOCKED[0]}\", \"{DOCKED[1]}\", \"0.0\"]\n"
            "mowbite_sound:\n  ros__parameters:\n    output: none\n")


def generate_test_description():
    os.makedirs(DATA)
    write_json(os.path.join(DATA, "data_schema.json"), {"schema": 1, "by": "before"})
    write_json(os.path.join(DATA, "map.json"), old_map())
    write_json(os.path.join(DATA, "map_datum.json"), DATUM)
    return sim_description(WORK, 18912, extra_config=CONFIG)


class Probe(SimProbe):
    def __init__(self):
        super().__init__("frame_probe", state=STATE, flags=FLAGS, log=RX)
        self.status = None
        self.pose = None
        self.node.create_subscription(MapStatus, "map/status", self._set("status"), LATCHED)
        self.node.create_subscription(String, "map/json", self._map, LATCHED)
        self.node.create_subscription(RobotPose, "localization/pose", self._set("pose"), 10)
        self.node.create_subscription(HardwareStatus, "hw/status", self._set("hw"), 10)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.node.create_subscription(RpcResponse, "bridge/rpc/response", self._response, 10)
        self.node.create_subscription(RpcError, "bridge/rpc/error", self._error, 10)
        self.action_pub = self.node.create_publisher(String, "bridge/action", 10)
        self.rpc_pub = self.node.create_publisher(RpcRequest, "bridge/rpc/request", 10)
        # mowbite_sound has no output here: the probe tells that the tone of docking plays.
        tone = self.node.create_publisher(Bool, "sound/docking_tone", LATCHED)
        self.node.create_timer(0.5, lambda: tone.publish(Bool(data=True)))
        self.start()

    def _map(self, msg):
        with self.lock:
            self.map_sha256 = hashlib.sha256(msg.data.encode()).hexdigest()
        super()._map(msg)

    def confirm(self, name, how):
        return self.rpc("map.frame.confirm", {"id": name, "as": how, "expected_sha256": self.map_sha256})

    def part(self, name):
        parts = self.map["areas"] + self.map["docking_stations"] if self.map else []
        return next((p for p in parts if p["id"] == name), None)


class TestMapFrame(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.probe = Probe()

    @classmethod
    def tearDownClass(cls):
        cls.probe.stop()
        rclpy.shutdown()
        shutil.rmtree(WORK, ignore_errors=True)

    def assert_at(self, name, corners, delta=0.002):
        outline = self.probe.part(name)["outline"]
        for corner in corners:
            nearest = min(math.hypot(p["x"] - corner[0], p["y"] - corner[1]) for p in outline)
            self.assertLess(nearest, delta, (name, corner, outline[:4]))

    def test_01_the_start_turns_what_was_driven(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.part("yard") and p.status and p.status.datum_state == MapStatus.DATUM_MATCH,
                               60), p.status)
        self.assertEqual(p.map["frame"], "utm")
        with open(os.path.join(DATA, "data_schema.json")) as f:
            self.assertEqual(json.load(f)["schema"], 2)
        with open(os.path.join(DATA, "backup-1", "map.json")) as f:
            self.assertEqual(json.load(f), old_map())
        self.assert_at("yard", YARD)
        self.assert_at("patch", PATCH)
        self.assertNotIn("frame_open", p.part("yard"))
        # What may have been drawn stays where it was until the answer.
        self.assert_at("bed", [before(c) for c in BED])
        self.assert_at("photo", PHOTO)
        self.assertEqual((p.part("bed")["frame_open"]["hint"], p.part("photo")["frame_open"]["hint"]), (None, "drawn"))
        self.assertAlmostEqual(p.part("bed")["frame_open"]["moved_m"], 2.5, delta=0.3)
        self.assertFalse(p.status.mowing_allowed)
        self.assertLessEqual({"bed", "photo"}, set(p.status.frame_open))

    def test_02_the_station_finds_its_place_with_the_mower_on_it(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.hw and p.hw.dock_contact, 20), p.hw)
        self.assertTrue(p.wait(lambda: "dock" not in p.status.frame_open, 90), (p.status, p.pose))
        dock = p.part("dock")
        self.assertNotIn("frame_open", dock)
        self.assertAlmostEqual(dock["position"]["x"], DOCKED[0], delta=0.002)
        self.assertAlmostEqual(dock["position"]["y"], DOCKED[1], delta=0.002)
        self.assertAlmostEqual(math.remainder(dock["heading"] - math.pi, 2 * math.pi), 0.0, delta=0.001)
        self.assertEqual(sorted(p.status.frame_open), ["bed", "photo"])

    def test_03_nothing_starts_until_all_is_settled(self):
        p = self.probe
        for answers in (("bed", "driven"), ("photo", "drawn")):
            waiting = sorted(p.status.frame_open)
            since = len(p.events)
            p.act("mowing.start")
            refused = p.event(since, "MOWING_REFUSED", 10, reason="MAP_FRAME_OPEN")
            self.assertIsNotNone(refused, p.events[since:])
            self.assertEqual(sorted(refused["open"]), waiting)
            answer = p.confirm(*answers)
            self.assertEqual(answer, {"result": {"open": [w for w in waiting if w != answers[0]]}})
            self.assertNotIn("frame_open", p.part(answers[0]))
        self.assert_at("bed", BED)
        self.assert_at("photo", PHOTO)
        self.assertTrue(p.wait(lambda: p.status.mowing_allowed, 5), p.status)
        again = p.confirm("bed", "drawn")
        self.assertEqual(again["error"]["data"]["reason"], "NOT_OPEN", again)

    def test_04_a_job_from_the_station_mows_the_true_lawn(self):
        p = self.probe
        since, _ = p.started(lambda: p.act("mowing.start"))
        self.assertIsNotNone(p.event(since, "UNDOCKED", 60), p.events[since:])
        track = []

        def mowed():
            truth = p.truth()
            if p.hw.blade_on:
                track.append((truth["x"], truth["y"]))
            return any(e["type"] == "DOCKED" for e in p.events[since:])
        self.assertTrue(p.wait(mowed, 300), p.events[since:])
        types = [e["type"] for e in p.events[since:]]
        self.assertIn("JOB_COMPLETE", types)
        self.assertNotIn("DOCKING_RETRY", types)
        truth = p.truth()
        self.assertLess(math.hypot(truth["x"] - DOCKED[0], truth["y"] - DOCKED[1]), 0.03, truth)
        self.assertTrue(track)
        for x, y in track:
            self.assertTrue(51.9 <= x <= 53.7 and 29.4 <= y <= 30.6, (x, y))


if __name__ == "__main__":
    unittest.main()
