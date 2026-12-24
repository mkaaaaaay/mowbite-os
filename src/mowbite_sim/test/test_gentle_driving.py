"""Mowing, turning and docking with each driving value of the setup (x-setup.driving_values) at its strictest, or with
MOWBITE_DRIVING=max at its loosest, in the simulation of test_dock.py: a job from the station ends docked, and so does
docking.start from the field. The wheels get no faster than ramp_linear and ramp_angular say.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_gentle_driving.py
"""
import os
import sys

import yaml

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import test_dock  # noqa: E402
from sim_common import layers  # noqa: E402

VALUES = layers.driving_values()
END = os.environ.get("MOWBITE_DRIVING", "min")
# Seconds a growth is taken over: long against the jitter between two packets.
WINDOW = 0.5

with open(test_dock.CONFIG) as f:
    config = yaml.safe_load(f)
for value in VALUES.values():
    parameters = config.setdefault(value["node"], {}).setdefault("ros__parameters", {})
    parameters[value["key"]] = float(value[END])
    if "along" in value:
        parameters[value["along"]["key"]] = float(value[END] - value["along"]["below"])
with open(test_dock.CONFIG, "w") as f:
    yaml.safe_dump(config, f)

generate_test_description = test_dock.generate_test_description


def fastest_growth(packets, axis):
    """The most |speed| of an axis grew within WINDOW, both ends in the same direction, per second."""
    drives = [(p["t"], p["speed"][axis]) for p in packets if "speed" in p]
    most, first = 0.0, 0
    for t, speed in drives:
        while drives[first][0] < t - WINDOW:
            first += 1
        for earlier, before in drives[first:]:
            if earlier >= t:
                break
            if before * speed >= 0:
                most = max(most, (abs(speed) - abs(before)) / WINDOW)
    return most


class TestGentleDriving(test_dock.Base):
    test_1_on_the_station = test_dock.TestDock.test_01_on_the_station
    test_2_a_job_from_the_station_ends_docked = test_dock.TestDock.test_02_a_job_from_the_station_ends_docked
    test_3_docking_start_from_the_field = test_dock.TestDock.test_04_docking_start_from_the_field

    def test_4_the_wheels_get_faster_as_gently_as_said(self):
        packets = test_dock.received(0.0)
        for axis, name in enumerate(("ramp_linear", "ramp_angular")):
            most, limit = fastest_growth(packets, axis), VALUES[name][END]
            print(f"{name}: {most:.3f} of {limit}", flush=True)
            self.assertLessEqual(most, 1.15 * limit, name)
            # They did drive: a value that never binds would prove nothing. At the loosest the follower binds first.
            self.assertGreater(most, 0.6 * VALUES[name]["min"], name)
