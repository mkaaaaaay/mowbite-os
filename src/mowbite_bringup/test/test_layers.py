"""layers.py and the parameter files: stack.yaml leaves values to the platform, every platform of the workspace sets
all of them for its nodes, in sections of its nodes only and under names stack.yaml knows. A value left over halts the
start (stack.check_parameters), and so does a platform the image does not have.

Run in a sourced workspace (the platforms are found by their entries in the ament index): python3 -m pytest
/ws/src/mowbite_bringup/test/test_layers.py
"""
import json
import logging
import os
import sys
import types

import pytest
from launch.actions import OpaqueFunction

HERE = os.path.dirname(os.path.abspath(__file__))
LAUNCH = os.path.normpath(os.path.join(HERE, "..", "launch"))
sys.path.insert(0, LAUNCH)
import layers  # noqa: E402
import stack  # noqa: E402
from stack_probe import start  # noqa: E402,F401


COMPONENTS = stack.components([], "", "", "127.0.0.1", "1883", "")
STACK_NODES = stack.started(COMPONENTS)
PLATFORMS = layers.platforms()
# The nodes a platform can start.
NODES = {platform: stack.checked_nodes(COMPONENTS, stack.platform_module(platform)) for platform in PLATFORMS}
LOGGER = logging.getLogger("test_layers")


def test_the_workspace_has_platforms():
    assert PLATFORMS


def test_the_stack_alone_leaves_values_to_the_platform():
    missing = layers.unset([layers.STACK], STACK_NODES)
    assert "mowbite_logic.battery_empty_voltage" in missing
    assert "mowbite_safety.tilt_limit" in missing
    # A value under /** is missing for every node.
    assert {f"{node}.journal_platform" for node in STACK_NODES} <= set(missing)


@pytest.mark.parametrize("platform", PLATFORMS)
def test_a_platform_sets_every_value_left_to_it(platform):
    assert layers.unset(layers.files(platform), NODES[platform]) == []


@pytest.mark.parametrize("platform", PLATFORMS)
def test_a_platform_file_has_sections_of_its_nodes_only(platform):
    for section, _ in layers.sections(layers.files(platform)[1]):
        assert any(layers.matches(section, node) for node in NODES[platform]), section


# Where stack.yaml has a section, it names every parameter of it: a platform file adds none there.
@pytest.mark.parametrize("platform", PLATFORMS)
def test_a_platform_file_sets_only_known_values(platform):
    known = {}
    for section, values in layers.sections(layers.STACK):
        known.setdefault(section, set()).update(values)
    for section, values in layers.sections(layers.files(platform)[1]):
        if section in known:
            assert set(values) <= known[section], (section, set(values) - known[section])


def test_a_placeholder_is_no_value_of_a_platform_file():
    for platform in PLATFORMS:
        for section, values in layers.sections(layers.files(platform)[1]):
            assert not any(layers.placeholder(value) for value in values.values()), section


def test_a_list_of_stack_yaml_stays_a_list():
    # rcl keeps a text of an earlier file over a later list: tron_mcu ended on journal_libraries.
    stack_values = dict(layers.sections(layers.STACK))
    for platform in PLATFORMS:
        for section, values in layers.sections(layers.files(platform)[1]):
            for key, value in values.items():
                if key in stack_values.get(section, {}):
                    assert isinstance(value, list) == isinstance(stack_values[section][key], list), \
                        (platform, section, key)


def test_a_placeholder_in_a_list_is_left_over(tmp_path):
    stack_file = tmp_path / "stack.yaml"
    stack_file.write_text("/**:\n  ros__parameters:\n    names: [<platform>]\n    other: <platform>\n")
    platform_file = tmp_path / "platform.yaml"
    platform_file.write_text("/**:\n  ros__parameters:\n    other: 1\n")
    assert layers.unset([str(stack_file), str(platform_file)], ["node"]) == ["node.names"]


def test_sections_match_by_name_and_wildcard():
    assert layers.matches("/**", "mowbite_logic") and layers.matches("/**", "right/tron_vision")
    assert layers.matches("mowbite_logic", "mowbite_logic") and layers.matches("/mowbite_logic", "mowbite_logic")
    assert not layers.matches("mowbite_logic", "mowbite_logic_2")
    assert layers.matches("/**/tron_vision", "tron_vision") and layers.matches("/**/tron_vision", "right/tron_vision")
    assert layers.matches("/right/tron_vision", "right/tron_vision")
    assert not layers.matches("/right/tron_vision", "tron_vision")
    assert layers.matches("/*/tron_vision", "right/tron_vision") and not layers.matches("/*/tron_vision", "tron_vision")


def write(path, text):
    path.write_text(text)
    return str(path)


def test_a_later_file_and_a_later_section_win(tmp_path):
    first = write(tmp_path / "a.yaml", "/**:\n  ros__parameters:\n    x: 1\n    y: 1\nnode:\n  ros__parameters:\n"
                                       "    y: 2\n    nested:\n      z: 3\n")
    second = write(tmp_path / "b.yaml", "/**:\n  ros__parameters:\n    y: 4\n")
    assert layers.parameters([first], "node") == {"x": 1, "y": 2, "nested.z": 3}
    assert layers.parameters([first, second], "node") == {"x": 1, "y": 4, "nested.z": 3}
    assert layers.parameters([first, second], "other") == {"x": 1, "y": 4}


# rcl of Jazzy puts the files of a process together by section, each in the place it first came (measured 02.01.2027):
# what a file kept by hand says under /** loses to the section of the node in an earlier file.
def test_a_process_gets_what_a_later_file_says_for_every_node(tmp_path):
    first = write(tmp_path / "a.yaml", "/**:\n  ros__parameters:\n    limit: 1\n    x: 1\ndriver:\n"
                                       "  ros__parameters:\n    limit: 2\n    n: 1\n")
    found = write(tmp_path / "setup.yaml", "driver:\n  ros__parameters:\n    allow_blade: true\n")
    hand = write(tmp_path / "hand.yaml", "/**:\n  ros__parameters:\n    allow_blade: false\n    limit: 3\n"
                                         "    n: 1.0\n    x: 3\n")
    assert layers.process_values([first, found, hand], "driver") == {"allow_blade": False, "limit": 3, "n": 1.0}
    assert layers.process_values([first, found, hand], "other") == {}
    assert layers.process_values([first, found], "driver") == {}
    own = write(tmp_path / "own.yaml", "driver:\n  ros__parameters:\n    limit: 4\n")
    assert layers.process_values([first, found, own], "driver") == {}


def test_the_ports_of_the_nodes_by_the_last_file(tmp_path):
    platform = write(tmp_path / "platform.yaml", "mcu:\n  ros__parameters:\n    port: /dev/ttyS9\ngnss:\n"
                                                 "  ros__parameters:\n    port: /dev/ttyS4\ncamera:\n"
                                                 "  ros__parameters:\n    rtsp_port: 8554\n/**:\n"
                                                 "  ros__parameters:\n    port: /dev/ttyS0\n")
    device = write(tmp_path / "mower.yaml", "gnss:\n  ros__parameters:\n    port: /dev/ttyUSB0\n")
    assert layers.driver_ports([platform]) == {"/dev/ttyS9": "mcu", "/dev/ttyS4": "gnss"}
    assert layers.driver_ports([platform, device]) == {"/dev/ttyS9": "mcu", "/dev/ttyUSB0": "gnss"}


def test_the_tron_names_its_three_ports():
    if "tron" not in PLATFORMS:
        pytest.skip("no tron in the workspace")
    ports = layers.driver_ports([layers.platform_file("tron")])
    assert ports == {"/dev/ttyS9": "tron_mcu", "/dev/ttyS4": "tron_gnss", "/dev/ttyS1": "tron_imu"}


def test_the_loop_along_the_recorded_line_is_on_for_the_tron_only():
    loop = {platform: layers.parameters(layers.files(platform), "mowbite_planner")["recorded_loop"]
            for platform in ("tron", "nx60i")}
    assert loop == {"tron": True, "nx60i": False}


def test_the_file_kept_by_hand_overrules_the_setup_program(tmp_path):
    found = write(tmp_path / "mower.setup.yaml", "driver:\n  ros__parameters:\n    inputs.lines: [\"A\"]\n"
                                                 "    inputs.learn: false\nlogic:\n  ros__parameters:\n    x: 1\n")
    device = write(tmp_path / "mower.yaml", "driver:\n  ros__parameters:\n    inputs:\n      lines: [B]\n"
                                            "/**:\n  ros__parameters:\n    x: 2\n")
    assert layers.setup_file(str(tmp_path), "mower") == found
    assert layers.device_file(str(tmp_path), "mower") == device
    assert layers.shadowed(found, device) == ["driver.inputs.lines", "logic.x"]
    assert layers.parameters([found, device], "driver") == {"inputs.lines": ["B"], "inputs.learn": False, "x": 2}
    assert layers.shadowed(found, write(tmp_path / "other.yaml", "driver:\n  ros__parameters:\n    y: 1\n")) == []
    with pytest.raises(ValueError):
        layers.shadowed(found, write(tmp_path / "broken.yaml", "driver: [1\n"))


DRIVING = {"tilt_limit": {"node": "safety", "key": "tilt_limit", "min": 15, "max": 34,
                          "along": {"key": "tilt_release", "below": 5}},
           "ramp": {"node": "safety", "key": "ramp", "min": 0.2, "max": 0.8}}
PLATFORM_DRIVING = "safety:\n  ros__parameters:\n    tilt_limit: 31.0\n    tilt_release: 26.0\n    ramp: 0.5\n"


@pytest.mark.parametrize("found, device, tilt, ramp, corrected", [
    ("", "", (31.0, False), (0.5, False), {}),
    ("tilt_limit: 20.0\n    tilt_release: 15.0", "", (20.0, False), (0.5, False), {}),
    ("ramp: 0.3", "", (31.0, False), (0.3, False), {}),
    # Looser than the platform, too strict, no number, one without the other, or a release that does not fit.
    ("tilt_limit: 32.0\n    tilt_release: 27.0", "", (31.0, False), (0.5, False),
     {"tilt_limit": 31.0, "tilt_release": 26.0}),
    ("tilt_limit: 14.0\n    tilt_release: 9.0", "", (31.0, False), (0.5, False),
     {"tilt_limit": 31.0, "tilt_release": 26.0}),
    ("ramp: 0.0", "", (31.0, False), (0.5, False), {"ramp": 0.5}),
    ("ramp: true", "", (31.0, False), (0.5, False), {"ramp": 0.5}),
    ("ramp: .nan", "", (31.0, False), (0.5, False), {"ramp": 0.5}),
    ("tilt_limit: 20.0", "", (31.0, False), (0.5, False), {"tilt_limit": 31.0}),
    ("tilt_limit: 20.0\n    tilt_release: 19.5", "", (31.0, False), (0.5, False),
     {"tilt_limit": 31.0, "tilt_release": 26.0}),
    # The file kept by hand has the last word over both keys of a value, also with one of them.
    ("tilt_limit: 20.0\n    tilt_release: 15.0", "tilt_limit: 35.0", (35.0, True), (0.5, False),
     {"tilt_release": 26.0}),
    ("tilt_limit: 20.0\n    tilt_release: 15.0", "tilt_release: 24.0", (31.0, True), (0.5, False),
     {"tilt_limit": 31.0}),
    # A stricter limit by hand without its release: the safety filter would not start with the one of the platform.
    ("tilt_limit: 20.0\n    tilt_release: 15.0", "tilt_limit: 22.0", (22.0, True), (0.5, False),
     {"tilt_release": 17.0}),
    ("", "tilt_limit: 22", (22, True), (0.5, False), {"tilt_release": 17.0}),
    ("", "tilt_limit: 35.0", (35.0, True), (0.5, False), {}),
    ("", "tilt_limit: 22.0\n    tilt_release: 20.0", (22.0, True), (0.5, False), {}),
    ("ramp: 0.3", "ramp: 0.7", (31.0, False), (0.7, True), {}),
])
def test_only_a_stricter_driving_value_holds_from_the_setup_program(tmp_path, found, device, tilt, ramp, corrected):
    platform = write(tmp_path / "platform.yaml", PLATFORM_DRIVING)
    head = "safety:\n  ros__parameters:\n    "
    found = write(tmp_path / "mower.setup.yaml", head + found + "\n") if found else ""
    device = write(tmp_path / "mower.yaml", head + device + "\n") if device else ""
    about, on_top = layers.driving(DRIVING, [platform], found, device)
    assert on_top == ({"safety": corrected} if corrected else {})
    assert (about["tilt_limit"]["now"], about["tilt_limit"]["by_hand"]) == tilt
    assert (about["ramp"]["now"], about["ramp"]["by_hand"]) == ramp
    assert (about["tilt_limit"]["platform"], about["ramp"]["platform"]) == (31.0, 0.5)
    # What the program is told is what the node gets.
    gets = {**layers.parameters([path for path in (platform, found, device) if path], "safety"),
            **on_top.get("safety", {})}
    assert (gets["tilt_limit"], gets["ramp"]) == (tilt[0], ramp[0])
    assert gets["tilt_release"] < gets["tilt_limit"]


@pytest.mark.parametrize("limit, loose, now", [
    (33.0, {"tilt_limit"}, 33.0), (34.0, {"tilt_limit"}, 34.0), (20.0, {"tilt_limit"}, 20.0),
    (34.1, {"tilt_limit"}, 31.0), (33.0, {"ramp"}, 31.0), (33.0, set(), 31.0),
])
def test_a_looser_value_holds_up_to_max_when_it_was_loosened(tmp_path, limit, loose, now):
    platform = write(tmp_path / "platform.yaml", PLATFORM_DRIVING)
    found = write(tmp_path / "mower.setup.yaml", "safety:\n  ros__parameters:\n"
                  f"    tilt_limit: {limit}\n    tilt_release: {limit - 5}\n")
    about, on_top = layers.driving(DRIVING, [platform], found, "", loose)
    assert about["tilt_limit"] == {"platform": 31.0, "now": now, "by_hand": False}
    assert on_top == ({} if now == limit else {"safety": {"tilt_limit": 31.0, "tilt_release": 26.0}})


def test_a_platform_above_max_keeps_its_value(tmp_path):
    platform = write(tmp_path / "platform.yaml", PLATFORM_DRIVING.replace("31.0", "36.0"))
    found = write(tmp_path / "mower.setup.yaml", "safety:\n  ros__parameters:\n    tilt_limit: 35.0\n"
                  "    tilt_release: 30.0\n")
    for loose in (set(), {"tilt_limit"}):
        assert layers.driving(DRIVING, [platform], found, "", loose)[0]["tilt_limit"]["now"] == 35.0


@pytest.mark.parametrize("record, found", [
    ({"platform": "yardforce_nx60i", "steps": {"driving": {"state": "ok", "loosened": ["tilt_limit", 3]}, "stop": {}}},
     {"tilt_limit"}),
    ({"platform": "yardforce_nx60i", "steps": {"driving": {"state": "skipped", "loosened": ["tilt_limit"]}}}, set()),
    ({"platform": "airseekers_tron", "steps": {"driving": {"state": "ok", "loosened": ["tilt_limit"]}}}, set()),
    ({"platform": "yardforce_nx60i", "steps": {"driving": {"state": "ok"}}}, set()),
    ({"platform": "yardforce_nx60i", "steps": {"driving": {"state": "ok", "loosened": 3}}}, set()),
    ({"platform": "yardforce_nx60i", "steps": []}, set()), ([], set()), ("{", set()), (None, set()),
])
def test_what_was_loosened_is_read_from_the_record_of_the_setup(tmp_path, record, found):
    path = tmp_path / "setup.json"
    if record is not None:
        path.write_text(record if isinstance(record, str) else json.dumps(record))
    assert layers.loosened(str(path), "yardforce_nx60i") == found


# The record names the mower as its driver does, not as the argument platform.
def test_a_loosened_value_holds_at_the_next_start(start, tmp_path):  # noqa: F811
    write(tmp_path / "nx60i.setup.yaml", "mowbite_safety:\n  ros__parameters:\n    tilt_limit: 33.0\n"
          "    tilt_release: 28.0\n")
    assert str(tmp_path / "nx60i.setup.yaml") == layers.setup_file(str(tmp_path), "nx60i")
    for steps, now in (({"driving": {"state": "ok", "loosened": ["tilt_limit"]}}, 33.0), ({}, 31.0)):
        record = {"platform": layers.setup("nx60i")["platform"], "steps": steps}
        (tmp_path / "setup.json").write_text(json.dumps(record))
        program = next(k for k in start("nx60i").components if k["name"] == "mowbite_setup")["parameters"][-1]
        assert json.loads(program["driving"].value)["tilt_limit"] == {"platform": 31.0, "now": now, "by_hand": False}


def test_a_platform_without_the_driving_value_has_none(tmp_path):
    platform = write(tmp_path / "platform.yaml", "safety:\n  ros__parameters:\n    ramp: 0.5\n")
    about, on_top = layers.driving(DRIVING, [platform], "", "")
    assert list(about) == ["ramp"] and on_top == {}


@pytest.mark.parametrize("platform", PLATFORMS)
def test_the_driving_values_of_a_platform_leave_room_to_be_stricter(platform):
    catalog = layers.driving_values()
    about, on_top = layers.driving(catalog, layers.files(platform), "", "")
    assert set(about) == set(catalog) and on_top == {}
    for name, value in about.items():
        assert catalog[name]["min"] < value["platform"] == value["now"] < catalog[name]["max"], name


def test_a_value_no_parameter_can_hold_makes_the_file_unreadable(tmp_path):
    for text in ("x: [1, a]", "x: [1, 2.5]", "x:", "x: [1, null]"):
        with pytest.raises(ValueError, match="no value a parameter can hold"):
            layers.sections(write(tmp_path / "bad.yaml", f"driver:\n  ros__parameters:\n    {text}\n"))
    good = "driver:\n  ros__parameters:\n    a: [1, 2]\n    b: []\n    c: [x]\n    d: 1.5\n    e: true\n"
    assert layers.sections(write(tmp_path / "good.yaml", good))[0][1]["b"] == []


def test_a_value_is_left_over_only_for_the_nodes_asked(tmp_path):
    base = write(tmp_path / "stack.yaml", "/**:\n  ros__parameters:\n    limit: <platform>\nlogic:\n"
                                          "  ros__parameters:\n    voltage: <platform>\n    speed: <platform>\n"
                                          "light:\n  ros__parameters:\n    device: <platform>\n")
    platform = write(tmp_path / "mower.yaml", "/**:\n  ros__parameters:\n    limit: 1.0\nlogic:\n  ros__parameters:\n"
                                              "    speed: 0.3\n")
    # The light is no node of this platform, its device may stay open.
    assert layers.unset([base, platform], ["logic", "safety"]) == ["logic.voltage"]
    assert layers.unset([base, platform], ["logic", "light"]) == ["light.device", "logic.voltage"]
    done = write(tmp_path / "done.yaml", "logic:\n  ros__parameters:\n    voltage: 24.0\n")
    assert layers.unset([base, platform, done], ["logic", "safety"]) == []


@pytest.fixture
def halt_file(tmp_path, monkeypatch):
    path = tmp_path / "halt"
    monkeypatch.setenv("MOWBITE_HALT_FILE", str(path))
    return path


@pytest.mark.parametrize("platform", PLATFORMS)
def test_a_complete_platform_goes_on(halt_file, platform):
    assert stack.check_parameters(layers.files(platform), NODES[platform], LOGGER) is None
    assert not halt_file.exists()


def test_a_value_left_over_halts_with_its_names(halt_file, capsys):
    actions = stack.check_parameters([layers.STACK], STACK_NODES, LOGGER)
    assert len(actions) == 1
    line = halt_file.read_text()
    assert line.startswith("MOWBITE_OS_HALT reason=PLATFORM_CONFIG data_schema=- image_schema=- The platform does not "
                           "set ")
    assert "mowbite_logic.battery_empty_voltage" in line
    assert capsys.readouterr().err == line


@pytest.mark.parametrize("content", ["/**: [", "- a\n- b\n", "node: 3\n", None])
def test_a_file_that_cannot_be_read_halts(tmp_path, halt_file, content):
    path = tmp_path / "bad.yaml"
    if content is not None:
        path.write_text(content)
    assert len(stack.check_parameters([str(path)], ["node"], LOGGER)) == 1
    assert halt_file.read_text().startswith("MOWBITE_OS_HALT reason=PLATFORM_CONFIG data_schema=- image_schema=- "
                                            "A parameter file cannot be read: ")


PROFILE = """texts:
  de: {name: Groß, help: Ein großer.}
  en: {name: Big, help: A big one.}
measured: [mowbite_logic.geometry.robot_width]
parameters:
  mowbite_logic:
    ros__parameters:
      geometry: {robot_width: 0.6, track: 0.4}
"""


def test_a_step_from_profiles_offers_every_profile_and_another_mower(tmp_path):
    (tmp_path / "profiles").mkdir()
    write(tmp_path / "profiles" / "big.yaml", PROFILE + "required: [calibration]\n")
    write(tmp_path / "profiles" / "plain.yaml", "texts: {de: {name: P}, en: {name: P}}\nmeasured: []\nparameters: {}\n")
    own = {"de": {"name": "Anderer"}, "en": {"name": "Other"}}
    steps = {"steps": [{"id": "model", "check": "choice", "from": "profiles",
                        "params": {"name": "model", "values": ["own"]}, "value_texts": {"own": own},
                        "value_params": {"own": {"mowbite_logic": {"platform_body": False}}}},
                       {"id": "board", "check": "board"}]}
    step = layers.expanded(steps, str(tmp_path))["steps"][0]
    assert "from" not in step
    assert step["params"] == {"name": "model", "values": ["big", "plain", "own"]}
    assert step["value_texts"]["big"]["en"]["name"] == "Big" and step["value_texts"]["own"] == own
    # A profile without values as well: the program takes the step for the choice of the mower.
    assert step["value_params"] == {"big": {"mowbite_logic": {"geometry.robot_width": 0.6, "geometry.track": 0.4}},
                                    "plain": {}, "own": {"mowbite_logic": {"platform_body": False}}}
    # Only a profile with steps it may not skip names some.
    assert step["value_required"] == {"big": ["calibration"]}
    assert layers.expanded({"steps": [{"id": "x", "from": "profiles", "params": {"values": ["own"]}}]},
                           str(tmp_path / "none"))["steps"][0]["params"]["values"] == ["own"]


@pytest.mark.parametrize("content, problem", [
    (PROFILE + "extra: 1\n", "nothing else"),
    (PROFILE + "required: calibration\n", "required is no list"),
    (PROFILE + "required: [1]\n", "required is no list"),
    (PROFILE.replace("measured: [mowbite_logic.geometry.robot_width]", "measured: [mowbite_logic.geometry.x]"),
     "measured names"),
    (PROFILE.replace("    ros__parameters:\n", "    values:\n"), "no parameter file"),
    ("texts: [", "big.yaml"),
])
def test_a_profile_that_is_none_is_refused(tmp_path, content, problem):
    (tmp_path / "profiles").mkdir()
    write(tmp_path / "profiles" / "big.yaml", content)
    with pytest.raises(ValueError, match=problem):
        layers.profiles(str(tmp_path))
    with pytest.raises(ValueError, match="is not profiles"):
        layers.expanded({"steps": [{"id": "x", "from": "battery"}]}, str(tmp_path))


@pytest.mark.parametrize("platform", PLATFORMS)
def test_a_platform_has_what_the_start_asks_for(platform):
    module = stack.platform_module(platform)
    assert module.DRIVER and module.DRIVER not in module.NODES and module.DRIVER_RESTARTS >= 0
    assert callable(module.arguments) and callable(module.parts)
    assert os.path.isfile(layers.geometry(platform))


# The check of the parameter files is asked for every node the start builds, so none starts on a value left unset.
@pytest.mark.parametrize("platform", PLATFORMS)
def test_the_parameter_check_knows_every_node_of_a_platform(start, platform):  # noqa: F811
    built = start(platform)
    assert built.names() and built.names() <= built.checked, built.names() - built.checked


@pytest.mark.parametrize("platform", ["no_mower", "../tron"])
def test_a_platform_the_image_does_not_have_halts(halt_file, platform):
    assert len(stack.start(None, platform)) == 1
    line = halt_file.read_text()
    assert line.startswith("MOWBITE_OS_HALT reason=PLATFORM_CONFIG data_schema=- image_schema=- The image has no "
                           f"platform '{platform}'")
    assert ", ".join(PLATFORMS) in line


def test_no_platform_and_no_choice_is_the_stage_of_the_choice(monkeypatch):
    monkeypatch.delenv("MOWBITE_DATA_DIR", raising=False)
    actions = stack.start(types.SimpleNamespace(launch_configurations={}), "")
    assert {"config", "extra_config", "data_dir"} <= {a.name for a in actions if hasattr(a, "default_value")}
    assert isinstance(actions[-1], OpaqueFunction)


@pytest.mark.parametrize("platform", PLATFORMS)
def test_the_start_of_a_platform_has_its_arguments(platform):
    names = {action.name for action in stack.start(None, platform) if hasattr(action, "default_value")}
    own = {action.name for action in stack.platform_module(platform).arguments()}
    assert {"config", "platform_config", "extra_config", "geometry", "data_dir", "journal_dir"} | own <= names
