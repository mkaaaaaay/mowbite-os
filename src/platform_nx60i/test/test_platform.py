"""platform.py of the NX60i in the start of the stack: the driver with its files, the battery voltages of the logic and
the latch of a restart.

Run in a sourced workspace (stack.py of mowbite_bringup, xcore_driver): python3 -m pytest
/ws/src/platform_nx60i/test/test_platform.py
"""
import json
import os
import sys

import pytest
from ament_index_python.packages import get_package_share_directory

BRINGUP = get_package_share_directory("mowbite_bringup")
sys.path[:0] = [os.path.join(BRINGUP, "test"), os.path.join(BRINGUP, "launch")]
import layers  # noqa: E402
import stack  # noqa: E402
from stack_probe import start  # noqa: E402,F401

HERE = os.path.dirname(os.path.abspath(__file__))
PLATFORM_FILE = os.path.join(HERE, "..", "platform.yaml")
platform = stack.platform_module("nx60i", os.path.join(HERE, ".."))


@pytest.fixture
def drivers(start, monkeypatch, tmp_path):  # noqa: F811
    """drivers(**arguments) builds the stack with the files of this tree and gives the parameters of the driver for
    its first start and for a restart; drivers.starts are the calls of stack.restarting."""
    monkeypatch.setattr(stack, "restarting", lambda make, *args, **kwargs: [make(0), make(1)])

    driver_file = tmp_path / "driver.yaml"
    driver_file.write_text("/**:\n  ros__parameters:\n    x: 1\n"
                           "xcore_driver:\n  ros__parameters:\n    ticks_per_meter: 300.0\n")

    def launched(**arguments):
        built = start("nx60i", platform, platform_config=PLATFORM_FILE, driver_params=str(driver_file), **arguments)
        launched.starts = built.restarting
        return [k["parameters"] for k in built.nodes if k["name"] == platform.DRIVER]
    return launched


def test_the_driver_restarts_latched(drivers, tmp_path):
    first, second = drivers()
    assert first[-1]["start_latched"] is False and second[-1]["start_latched"] is True
    # The driver comes first, before the container and the processes beside it.
    assert drivers.starts[0] == (str(tmp_path / stack.DRIVER_EXIT_NOTE), "xcore_driver", platform.DRIVER_RESTARTS)
    assert platform.DRIVER_RESTARTS > 0


def test_the_driver_gets_the_battery_of_the_logic_and_the_hold(drivers, tmp_path):
    values = drivers()[0][-1]
    logic = layers.parameters(layers.files("nx60i"), "mowbite_logic")
    for name in platform.logic_params.BATTERY_VOLTAGES:
        assert values[name] == logic[name]
    assert values["hold_file"] == str(tmp_path / stack.data_store.HOLD_FILE)
    assert not {"datum_lat", "interface", "bind_ip", "announcement_port"} & set(values)


def test_the_file_of_the_mower_comes_after_the_one_of_the_driver(drivers, tmp_path):
    driver_file = str(tmp_path / "driver.yaml")
    assert drivers()[0][:-1] == [driver_file]
    device = tmp_path / "nx60i.yaml"
    device.write_text("xcore_driver:\n  ros__parameters:\n    wheel_distance: 0.36\nmowbite_logic:\n"
                      "  ros__parameters:\n    battery_empty_voltage: 24.9\n")
    first = drivers()[0]
    assert first[:-1] == [driver_file, str(device)]
    # The logic and the board keep the same voltage.
    assert first[-1]["battery_empty_voltage"] == 24.9
    # Under /** rcl would let the section of the driver in the earlier file win.
    assert "ticks_per_meter" not in first[-1]
    device.write_text("/**:\n  ros__parameters:\n    ticks_per_meter: 310.0\n")
    assert drivers()[0][-1]["ticks_per_meter"] == 310.0


def test_arguments_go_to_the_driver(drivers, tmp_path):
    values = drivers(datum_lat="52.0", datum_long="9.0", datum_height="80", interface="lo", bind_ip="127.0.0.1",
                     announcement_port="4242")[0][-1]
    assert (values["datum_lat"], values["datum_long"], values["datum_height"]) == (52.0, 9.0, 80.0)
    assert (values["interface"], values["bind_ip"], values["announcement_port"]) == ("lo", "127.0.0.1", 4242)
    # The datum went into datum.json, which counts from then on.
    assert json.loads((tmp_path / "datum.json").read_text())["datum_lat"] == 52.0
    assert drivers(datum_lat="53.0", datum_long="9.0", datum_height="80")[0][-1]["datum_lat"] == 52.0


def test_the_datum_kept_by_hand_in_the_file_of_the_mower_is_taken_over(drivers, tmp_path):
    (tmp_path / "nx60i.yaml").write_text("xcore_driver:\n  ros__parameters:\n    datum_lat: 51.5\n"
                                         "    datum_long: 7.5\n    datum_height: 90.0\n")
    values = drivers()[0][-1]
    assert (values["datum_lat"], values["datum_long"], values["datum_height"]) == (51.5, 7.5, 90.0)
    assert json.loads((tmp_path / "datum.json").read_text())["datum_long"] == 7.5


@pytest.mark.parametrize("value", ["north", "nan", "inf"])
def test_a_datum_that_is_no_number_gives_no_datum(drivers, tmp_path, value):
    assert "datum_lat" not in drivers(datum_lat=value, datum_long="9.0", datum_height="80")[0][-1]
    assert not (tmp_path / "datum.json").exists()


def test_the_step_model_offers_the_nx_series_and_another_mower():
    steps = json.loads(layers.setup("nx60i", os.path.join(HERE, ".."))["steps"])["steps"]
    model = next(step for step in steps if step["id"] == "model")
    assert model["params"]["values"] == ["nx60i", "nx80i", "nx100i", "own"]
    # One build: all three keep the values of the platform files. Another mower does not look like them.
    assert model["value_params"] == {"nx60i": {}, "nx80i": {}, "nx100i": {},
                                     "own": {"mowbite_logic": {"platform_body": False}}}


def test_the_antenna_is_always_asked_and_the_rest_only_of_another_mower():
    steps = json.loads(layers.setup("nx60i", os.path.join(HERE, ".."))["steps"])["steps"]
    params = {step["id"]: step["params"] for step in steps if step["check"] == "geometry"}
    assert params["dimensions"]["at_platform"] == "done"
    assert not {"antenna_x", "antenna_y"} & set(params["dimensions"]["keys"])
    assert params["antenna"] == {"keys": ["antenna_x", "antenna_y"]}
