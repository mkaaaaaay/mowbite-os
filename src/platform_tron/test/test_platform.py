"""platform.py of the Tron in the start of the stack: which processes start for hardware and the camera switches,
and the latch of a restarted driver.

Run in a sourced workspace (stack.py of mowbite_bringup): python3 -m pytest /ws/src/platform_tron/test/test_platform.py
"""
import functools
import os
import re
import sys
from xml.etree import ElementTree

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

BRINGUP = get_package_share_directory("mowbite_bringup")
sys.path[:0] = [os.path.join(BRINGUP, "test"), os.path.join(BRINGUP, "launch")]
import layers  # noqa: E402
import stack  # noqa: E402
from stack_probe import start  # noqa: E402,F401

HERE = os.path.dirname(os.path.abspath(__file__))
PLATFORM_FILE = os.path.join(HERE, "..", "platform.yaml")
platform = stack.platform_module("tron", os.path.join(HERE, ".."))
CAMERAS = {"vision": "on", "stereo": "on", "right": "on", "right_node": "vision", "rear": "on"}
NO_CAMERA = {"vision": "off", "stereo": "off", "right": "off", "rear": "off"}


@pytest.fixture
def launched(start):  # noqa: F811
    """launched(**arguments): the stack of the Tron built with the files of this tree."""
    return functools.partial(start, "tron", platform, platform_config=PLATFORM_FILE)


@pytest.fixture
def executables(launched):
    return lambda **arguments: launched(**arguments).executables()


@pytest.fixture
def camera_params(launched):
    """camera_params(**arguments): the last parameters of each camera process by its name."""
    return lambda **arguments: {k["exec_name"]: k["parameters"][-1] for k in launched(**arguments).nodes
                                if k.get("package") == "tron_vision"}


@pytest.mark.parametrize("hardware", ["true", "read"])
def test_the_driver_restarts_latched(start, monkeypatch, tmp_path, hardware):  # noqa: F811
    monkeypatch.setattr(stack, "restarting", lambda make, *args, **kwargs: [make(0), make(1)])
    built = start("tron", platform, platform_config=PLATFORM_FILE, hardware=hardware)
    first, second = [k["parameters"][-1] for k in built.nodes if k["name"] == platform.DRIVER]
    assert first["start_latched"] is False and second["start_latched"] is True
    assert (str(tmp_path / stack.DRIVER_EXIT_NOTE), "tron_mcu", platform.DRIVER_RESTARTS) in built.restarting
    assert platform.DRIVER_RESTARTS > 0


def test_stereo_starts_with_the_hardware_and_its_switch(executables):
    assert "tron_stereo_node" in executables(stereo="on")
    assert "tron_stereo_node" in executables()
    assert "tron_stereo_node" not in executables(stereo="off")
    assert "tron_vision_node" not in executables(stereo="on", right="off")


def test_rear_starts_with_the_hardware_and_its_switch(executables):
    assert "tron_rear_node" in executables(rear="on")
    assert "tron_rear_node" in executables()
    assert "tron_rear_node" not in executables(stereo="off", vision="on", right="on", rear="off")


def test_right_starts_with_the_hardware_and_its_switch(executables):
    started = executables(right_node="vision", vision="off")
    assert "tron_vision_node" in started and "tron_side_node" not in started
    assert "tron_vision_node" not in executables(right="off")


# The camera AI on both sides: two instances of tron_vision, the right one in its namespace.
def test_left_and_right_are_two_instances(launched):
    made = launched(vision="on", right_node="vision").nodes
    vision = sorted((k["namespace"], k["name"], k["exec_name"]) for k in made if k["executable"] == "tron_vision_node")
    assert vision == [("/", "tron_vision", "tron_vision"), ("/right", "tron_vision", "tron_vision_right")]


# side: the live picture alone, never next to a second camera AI.
def test_right_node_side_starts_only_the_picture(executables):
    started = executables(vision="on", right="on", right_node="side")
    assert "tron_side_node" in started and started.count("tron_vision_node") == 1


def test_another_right_node_starts_no_right_camera(executables):
    started = executables(right_node="ai", rear="off", stereo="off", vision="off")
    assert not {"tron_vision_node", "tron_side_node", "mowbite_camera_node"} & set(started)


# Each node names its process as stack.own_process does, so the OS ties an exit note to its cameras.
def test_each_camera_process_names_itself(camera_params, monkeypatch):
    made = {}
    real = stack.own_process

    def own_process(make, name, *args, **kwargs):
        def keep(prefix):
            node = make(prefix)
            made[name] = node
            return node
        return real(keep, name, *args, **kwargs)

    monkeypatch.setattr(stack, "own_process", own_process)
    params = camera_params(**CAMERAS)
    names = {"vision": ("tron_vision", "tron_vision_node"), "stereo": ("tron_stereo", "tron_stereo_node"),
             "right": ("tron_vision_right", "tron_vision_node"), "rear": ("tron_rear", "tron_rear_node")}
    extra = {"stereo": {"wheel_radius": 0.1125, "model": "vendor"}, "rear": {"wheel_radius": 0.1125}}
    for process, (exec_name, executable) in names.items():
        assert made[process].node_executable == executable
        assert params[exec_name] == {"process": process, **extra.get(process, {})}


def test_camera_video_off_turns_off_each_h264_stream(camera_params):
    params = camera_params(**CAMERAS, camera_video="off")
    for exec_name in ("tron_vision", "tron_vision_right", "tron_rear"):
        assert params[exec_name]["video"] is False
    assert "video" not in params["tron_stereo"]
    side = camera_params(right="on", right_node="side", camera_video="off")
    assert side["tron_side"]["video"] is False


# Unset, on or another value: video stays as config has it.
@pytest.mark.parametrize("value", ["", "on", "no"])
def test_camera_video_otherwise_keeps_the_config(camera_params, value):
    params = camera_params(vision="on", right_node="vision", rear="on", camera_video=value)
    assert params and all("video" not in p for p in params.values())


# With hardware:=read another host drives the blade; without hardware nothing reports it.
@pytest.mark.parametrize("hardware", ["read", "false"])
def test_no_camera_without_the_own_driver(executables, hardware):
    started = executables(hardware=hardware, **CAMERAS)
    assert started
    assert not {"tron_stereo_node", "tron_vision_node", "tron_side_node", "tron_rear_node", "mowbite_camera_node"} \
        & set(started)


# The buttons on top start only with the own driver: with hardware:=read another host owns the mower.
def test_the_buttons_start_with_the_own_driver_only(executables):
    assert "tron_buttons_node" in executables()
    assert "tron_buttons_node" not in executables(hardware="read")
    assert "tron_buttons_node" not in executables(hardware="false")


def test_another_value_starts_the_camera(executables):
    assert "tron_stereo_node" in executables(stereo="yes", rear="off", right="off", vision="off")
    assert "tron_side_node" in executables(right="true", right_node="side", rear="off", stereo="off", vision="off")
    assert "tron_rear_node" in executables(rear="1", stereo="off", right="off", vision="off")


def test_the_switches_take_capitals_and_blanks(executables):
    assert "tron_stereo_node" in executables(stereo=" ON", rear="off", right="off", vision="off")
    started = executables(stereo="OFF ", rear="off", right="off", vision="off")
    assert not {"tron_stereo_node", "mowbite_camera_node"} & set(started)


# The camera service comes with any camera process, each has a picture on hw/cameras, and only then.
@pytest.mark.parametrize("switches", [{"stereo": "on"}, {"vision": "on"}, {"right": "on"}, {"rear": "on"}, CAMERAS])
def test_the_camera_service_starts_with_a_camera(executables, switches):
    assert "mowbite_camera_node" in executables(**switches)


def test_no_camera_service_without_a_camera(executables):
    assert "mowbite_camera_node" not in executables(**NO_CAMERA)


# The check of the parameter files is asked for every node the launch can build, so none starts on a value left unset.
def test_the_parameter_check_knows_every_node(launched):
    starts = [launched(**{**CAMERAS, "right_node": right_node}) for right_node in ("vision", "side")]
    built = set().union(*(s.names() for s in starts))
    checked = set().union(*(s.checked for s in starts))
    assert built and built <= checked, built - checked
    assert checked == set(stack.checked_nodes([], platform)) | built


# The measured values of this Tron in data_dir come last, for the driver as for every node.
def test_the_file_of_the_mower_comes_last(launched, tmp_path):
    def driver_files():
        return launched().node(platform.DRIVER)["parameters"]

    device = tmp_path / "tron.yaml"
    assert str(device) not in driver_files()
    device.write_text("tron_mcu:\n  ros__parameters:\n    wheel_distance: 0.4\n")
    assert driver_files()[:4] == [layers.STACK, PLATFORM_FILE, PLATFORM_FILE, str(device)]
    # Under /** rcl would let the section of the driver in an earlier file win, here the one of the setup program.
    (tmp_path / "tron.setup.yaml").write_text("tron_mcu:\n  ros__parameters:\n    allow_blade: true\n")
    device.write_text("/**:\n  ros__parameters:\n    allow_blade: false\n")
    assert driver_files()[-1]["allow_blade"] is False


# As for the driver: what the file kept by hand says under /** reaches the processes of their own, the switches of the
# launch stay above it.
def test_the_cameras_and_buttons_take_the_file_of_the_mower(launched, tmp_path):
    (tmp_path / "tron.setup.yaml").write_text(
        "".join(f"{name}:\n  ros__parameters:\n    probe: 1\n"
                for name in ("tron_buttons", "tron_vision", "/right/tron_vision", "tron_stereo", "tron_rear")))
    (tmp_path / "tron.yaml").write_text("/**:\n  ros__parameters:\n    probe: 2\n    process: other\n")
    made = {k["exec_name"]: k["parameters"][-1]
            for k in launched(**{**CAMERAS, "right_node": "vision"}).nodes if k.get("exec_name")}
    names = ("tron_buttons", "tron_vision", "tron_vision_right", "tron_stereo", "tron_rear")
    assert {name: made[name]["probe"] for name in names} == dict.fromkeys(names, 2)
    assert made["tron_vision_right"]["process"] == "right"


# hw/capabilities offers normal and each level tron_stereo has an object score for, also one of the file of the mower.
def test_the_sensitivities_follow_the_object_scores_of_the_stereo_camera(launched, tmp_path):
    def levels():
        return launched().node(platform.DRIVER)["parameters"][-1]["obstacle_sensitivities"]

    assert levels() == ["normal"]
    (tmp_path / "tron.yaml").write_text(
        "tron_stereo:\n  ros__parameters:\n    object_score:\n      relaxed: 0.45\n      careful: 0.15\n")
    assert levels() == ["careful", "normal", "relaxed"]


# stereo_model picks the model of the obstacles; a slip in os.conf keeps the vendor's.
@pytest.mark.parametrize("switch, model", [("own", "own"), (" OWN ", "own"), ("shadow", "shadow"),
                                           ("both", "both"),
                                           ("vendor", "vendor"), ("v4", "vendor"), ("", "vendor")])
def test_the_stereo_model_follows_its_switch(camera_params, switch, model):
    stereo = camera_params(stereo_model=switch)["tron_stereo"]
    assert stereo["model"] == model
    # Two models need more memory than the limit of the node.
    assert stereo.get("max_rss_mb") == (platform.SECOND_MODEL_MAX_RSS_MB if model in ("shadow", "both") else None)


def test_the_vendor_files_leave_the_own_model_alone(camera_params, vendor_ai):
    stereo = camera_params(stereo_model="own")["tron_stereo"]
    assert stereo["model"] == "own" and not any(key.startswith("own.") for key in stereo)


# The own model has its own object scores: with it hw/capabilities offers its levels, not those of the vendor's.
def test_the_sensitivities_follow_the_model_of_the_stereo_camera(launched, tmp_path):
    def levels(model):
        return launched(stereo_model=model).node(platform.DRIVER)["parameters"][-1]["obstacle_sensitivities"]

    (tmp_path / "tron.yaml").write_text(
        "tron_stereo:\n  ros__parameters:\n    object_score:\n      careful: 0.15\n"
        "    own:\n      object_score:\n        relaxed: 0.45\n")
    assert levels("vendor") == levels("shadow") == levels("both") == ["careful", "normal"]
    assert levels("own") == ["normal", "relaxed"]


# The own model is that of the files: classes of its list, BGR, no class of the vendor's.
def test_the_own_model_of_the_files():
    with open(PLATFORM_FILE) as f:
        files = yaml.safe_load(f)
    own = files["tron_stereo"]["ros__parameters"]["own"]
    assert own["swap_rb"] is True and own["kind_person"] == ["person"]
    assert "kind_ignore" not in own and "object_score" not in own and "known_heights" not in own
    assert not set(own["kind_animal"]) & set(files["/**"]["ros__parameters"]["kind_ignore"])


# hw/capabilities offers camera shots and standby where tron_stereo starts, which answers both; else the files decide.
@pytest.mark.parametrize("hardware, stereo, shots", [("true", "on", True), ("true", " On ", True),
                                                     ("true", "off", False), ("read", "on", False)])
def test_camera_shots_and_standby_follow_the_stereo_camera(launched, hardware, stereo, shots):
    built = launched(hardware=hardware, stereo=stereo)
    assert built.node(platform.DRIVER)["parameters"][-1].get("camera_shots", False) is shots
    assert built.node(platform.DRIVER)["parameters"][-1].get("standby", False) is shots
    assert ("tron_stereo_node" in built.executables()) is shots


# The driver names the stereo camera as the obstacle sensor by the id the camera reports itself under.
def test_the_obstacle_source_is_the_stereo_camera():
    with open(PLATFORM_FILE) as f:
        values = yaml.safe_load(f)
    stereo = values["tron_stereo"]["ros__parameters"]
    assert stereo["obstacles"] is True
    assert values["tron_mcu"]["ros__parameters"]["obstacle_sources"] == [stereo["camera_id"]]


# The rear camera is a watch only: its sight never counts for that of the sensors ahead.
def test_the_rear_camera_is_a_watch_source():
    with open(PLATFORM_FILE) as f:
        driver = yaml.safe_load(f)["tron_mcu"]["ros__parameters"]
    assert driver["obstacle_watch_sources"] == ["rear"]
    assert not set(driver["obstacle_watch_sources"]) & set(driver["obstacle_sources"])


# T9 (2026-11-19): the MCU ends a setpoint ~0.23 s after a heartbeat that comes alone after it, else it keeps it ~3.6 s.
def test_a_heartbeat_follows_each_setpoint_as_measured():
    with open(PLATFORM_FILE) as f:
        mcu = yaml.safe_load(f)["tron_mcu"]["ros__parameters"]
    assert mcu["speed_heartbeat"] == "later"
    assert "heartbeat_after_speed" not in mcu


# N7 (2026-11-24): a Tron whose motor boards run firmware outside the measured stands does not move.
def test_the_driver_checks_the_firmware_against_the_measured_stands():
    with open(PLATFORM_FILE) as f:
        mcu = yaml.safe_load(f)["tron_mcu"]["ros__parameters"]
    assert mcu["cutter_firmware"] == ["0.6.36"]
    assert mcu["chassis_firmware"] == ["0.6.34"]
    # The one older pair owners may measure: factory state of autumn 2025 (vendor stand 1.1.1).
    assert mcu["measurable_firmware"] == ["0.6.36/0.6.31"]
    assert "expected_cutter_version" not in mcu and "expected_chassis_version" not in mcu


# The files of the vendor's camera AI on the mower, as its update left them.
@pytest.fixture
def vendor_ai(tmp_path, monkeypatch):
    folder = tmp_path / "upgrade" / "v1" / "src" / "mower_perception"
    digests = {}
    for key, (name, _) in platform.VENDOR_AI.items():
        path = folder / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(key.encode())
        digests[key] = (name, platform.sha256(str(path)))
    monkeypatch.setattr(platform, "VENDOR_AI", digests)
    monkeypatch.setattr(platform, "VENDOR_AI_DIRS", str(tmp_path / "upgrade" / "*" / "src" / "mower_perception"))
    return {key: str(folder / name) for key, (name, _) in digests.items()}


# A new mower without the files: the right side camera shows its picture, no camera AI starts.
def test_without_the_files_only_the_pictures_start(executables):
    started = executables()
    assert {"tron_stereo_node", "tron_rear_node", "mowbite_camera_node"} <= set(started)
    assert started.count("tron_side_node") == 2 and "tron_vision_node" not in started


def test_the_vendor_files_start_the_camera_ai_on_both_sides(camera_params, vendor_ai):
    params = camera_params()
    for exec_name in ("tron_vision", "tron_vision_right", "tron_stereo", "tron_rear"):
        assert {key: params[exec_name][key] for key in vendor_ai} == vendor_ai
    assert "tron_side" not in params


def test_a_changed_vendor_file_is_not_taken(executables, vendor_ai):
    with open(vendor_ai["model_path"], "ab") as f:
        f.write(b"x")
    started = executables()
    assert "tron_vision_node" not in started and started.count("tron_side_node") == 2


# A read that fails once is tried again; files that stay unreadable still go to the nodes, which report NO_SIGNAL then:
# without them the watch behind the mower would count as none.
@pytest.mark.parametrize("failures", [1, 100])
def test_vendor_files_that_cannot_be_read_are_not_missing(camera_params, vendor_ai, monkeypatch, failures):
    read, tries = platform.sha256, []

    def failing(path):
        tries.append(path)
        if len(tries) <= failures:
            raise OSError(5, "Input/output error", path)
        return read(path)

    monkeypatch.setattr(platform, "sha256", failing)
    monkeypatch.setattr(platform, "READ_WAITS", (0.0, 0.0, 0.0))
    params = camera_params()
    for exec_name in ("tron_vision", "tron_vision_right", "tron_stereo", "tron_rear"):
        assert {key: params[exec_name][key] for key in vendor_ai} == vendor_ai


# The picture of the left camera comes from a second tron_side under the process and the id of the left one.
def test_the_left_picture_is_a_side_node_of_its_own(launched):
    made = [k for k in launched().nodes if k["executable"] == "tron_side_node"]
    assert sorted((k["namespace"], k["exec_name"]) for k in made) == [("/", "tron_side"), ("/left", "tron_side_left")]
    left = next(k for k in made if k["namespace"] == "/left")["parameters"][-1]
    assert left == {"process": "vision", "camera_id": "oa_left"}


def test_the_switches_go_before_the_files(executables, vendor_ai):
    assert "tron_vision_node" not in executables(vision="off", right_node="side")
    assert executables(vision="off").count("tron_vision_node") == 1


def test_each_package_the_platform_starts_is_an_exec_depend():
    with open(os.path.join(HERE, "..", "platform.py")) as f:
        started = set(re.findall(r'package="(\w+)"', f.read()))
    depends = {e.text for e in ElementTree.parse(os.path.join(HERE, "..", "package.xml")).iter("exec_depend")}
    assert started and started <= depends, started - depends
