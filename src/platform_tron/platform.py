"""The Airseekers Tron for mowbite.launch.py: tron_mcu in a process of its own, so that a crash of any other node
leaves its watchdogs running (G25), tron_gnss, tron_imu, the LEDs and the speaker in the container, and in processes
of their own the buttons on top, the camera AI on the left and on the right side camera, the live picture of the
stereo camera, the dock marker and the watch of the rear camera with its live picture, and with any of these the
camera service. A driver that ends outside the shutdown starts again at most DRIVER_RESTARTS times, each new one
latched from its first frame (start_latched): the MCU does not latch by itself when its host is gone.
"""
import glob
import hashlib
import os
import time

import yaml
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EnvironmentVariable
from launch_ros.actions import Node
from launch_ros.descriptions import ComposableNode

# The nodes of the Tron beside its driver and those of the stack, as the parameter files name them.
NODES = ("tron_gnss", "tron_imu", "mowbite_light", "mowbite_sound", "tron_vision", "right/tron_vision", "tron_stereo",
         "tron_side", "left/tron_side", "tron_rear", "mowbite_camera", "tron_buttons")
DRIVER = "tron_mcu"
DRIVER_RESTARTS = 3
# What setup.platforms tells of this mower, by language.
ABOUT = {
    "de": {"name": "Airseekers Tron",
           "text": "Mähroboter von Airseekers mit Kameras und RTK.",
           "board": "MCU an /dev/ttyS9, GNSS an /dev/ttyS4, IMU an /dev/ttyS1: MowBite OS sendet erst, wenn die MCU "
                    "sich meldet."},
    "en": {"name": "Airseekers Tron",
           "text": "Robot mower by Airseekers with cameras and RTK.",
           "board": "MCU on /dev/ttyS9, GNSS on /dev/ttyS4, IMU on /dev/ttyS1: MowBite OS sends only once the MCU "
                    "answers."},
}
# The levels of hw/obstacle_sensitivity in their order; tron_stereo offers those it has object_score.<level> for.
SENSITIVITIES = ("careful", "normal", "relaxed")
# Where the rootfs of the Tron keeps the data of the OS.
DATA_DIR = "/userdata/mowbite"



def wheel_radius():
    """The radius of the drive wheels from geometry.yaml beside this file, the only place that sets it."""
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "geometry.yaml")) as f:
        return float(yaml.safe_load(f)["mowbite_logic"]["ros__parameters"]["geometry"]["wheel_radius"])


# The vendor's camera AI as its update left it on the mower: runtime, model and class list below a folder of
# VENDOR_AI_DIRS, each taken only with this sha256 (v1.3.32). They stay where they are and never leave the mower.
VENDOR_AI_DIRS = "/userdata/RobotData/upgrade/*/src/mower_perception"
VENDOR_AI = {
    "library_path": ("rknn2_runtime/librknn_api/aarch64/librknnrt.so",
                     "1170e5f99f2db7ed4d3a4c2bdbed941b7363bd090e0c28b4e210f40614327911"),
    "model_path": ("det_ros/model/best_large_0208.rknn",
                   "17ebeaae4868bed0edad26718c20da19ce74ef73b4b5e16dd13ded2af4f6e762"),
    "labels_path": ("det_ros/model/best_large_list.txt",
                    "bfac1dab7bcc95a3b28bb2f47407c094d926cc07c0467de4270079017854a30a"),
}


# s before each try to read them.
READ_WAITS = (0.0, 0.5, 1.0)

# Values of stereo_model: the model of the obstacles of tron_stereo, the vendor's or the own one with its values under
# own. in the files, the vendor's with the own one beside it, which only reports in the log and in photos, or both,
# where the mower also stops for the persons and animals of the own one.
STEREO_MODELS = ("vendor", "own", "shadow", "both")
# The memory limit of tron_stereo with the second model: 105 MB peak measured with the vendor's alone (15.12.) and the
# limit of the node, 150 MB, would leave the own model too little.
SECOND_MODEL_MAX_RSS_MB = 200


def stereo_model(switch, logger):
    value = switch.strip().lower()
    if value in STEREO_MODELS:
        return value
    logger.warning(f"stereo_model:={switch} is neither {' nor '.join(STEREO_MODELS)}: the obstacles take the vendor's")
    return "vendor"


def obstacle_sensitivities(start, model):
    """The levels for hw/capabilities: normal and each one the model of tron_stereo has an object score for in the
    files."""
    stereo = start.parameters("tron_stereo")
    prefix = "own." if model == "own" else ""
    return [level for level in SENSITIVITIES if level == "normal" or f"{prefix}object_score.{level}" in stereo]


def sha256(path):
    with open(path, "rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def camera_ai(start):
    """The files of the camera AI: {} where those of the parameter files are in place, else the vendor's own on this
    mower as parameters, None without either."""
    configured = start.parameters("tron_vision")
    if all(os.path.isfile(str(configured.get(key, ""))) for key in VENDOR_AI):
        return {}
    unread = None
    for folder in sorted(glob.glob(VENDOR_AI_DIRS), reverse=True):
        found = {key: os.path.join(folder, name) for key, (name, _) in VENDOR_AI.items()}
        known = known_files(found, start.logger)
        if known:
            start.logger.info(f"camera AI: the vendor's files in {folder}")
            return found
        if known is None:
            unread = unread or found
        else:
            start.logger.warning(f"camera AI: {folder} has not the known files of the vendor")
    # There but not to be read: the nodes get them all the same and report NO_SIGNAL, not a mower without the sensor.
    return unread


def known_files(found, logger):
    """Whether these are the files of VENDOR_AI, None when they are there but cannot be read."""
    for wait in READ_WAITS:
        time.sleep(wait)
        try:
            return all(sha256(found[key]) == digest for key, (_, digest) in VENDOR_AI.items())
        except (FileNotFoundError, NotADirectoryError):
            return False
        except OSError as error:
            logger.warning(f"camera AI: {error}")
    return None


# What every process around the cameras gets: the kernel ends it first when memory runs out, and it keeps CPU 4-7 free.
CAMERA_LIMITS = {"oom_score_adj": 1000, "nice": 10, "cpus": "0-3"}


def arguments():
    return [
        DeclareLaunchArgument("mcu_port", default_value="/dev/ttyS9"),
        DeclareLaunchArgument("gnss_port", default_value="/dev/ttyS4"),
        DeclareLaunchArgument("imu_port", default_value="/dev/ttyS1"),
        # false: neither tron_mcu nor the GNSS and IMU nodes, nothing is sent to a port of the mower. read: tron_mcu and
        # tron_imu only read, nothing is sent either.
        DeclareLaunchArgument("hardware", default_value="true", choices=["true", "false", "read"]),
        # MOWBITE_DATUM_* of os.conf, taken into datum.json of data_dir once while there is none there.
        DeclareLaunchArgument("datum_lat", default_value="nan"),
        DeclareLaunchArgument("datum_long", default_value="nan"),
        DeclareLaunchArgument("datum_height", default_value="0.0"),
        # The left side camera, only with hardware:=true. auto (default): the camera AI where its files are on the mower
        # (camera_ai), else only its live picture; on: the camera AI also without them, it reports NOT_SET_UP then;
        # side: only the picture. MOWBITE_VISION in /etc/mowbite/os.conf.
        DeclareLaunchArgument("vision", default_value=EnvironmentVariable("MOWBITE_VISION", default_value="auto")),
        # on (default): the live picture and the obstacles of the stereo camera, only with hardware:=true; MOWBITE_STEREO
        # in os.conf.
        DeclareLaunchArgument("stereo", default_value=EnvironmentVariable("MOWBITE_STEREO", default_value="on")),
        # The model of those obstacles: vendor (default), own (its values under own. of tron_stereo), shadow (the
        # vendor's, the own one beside it only reports) or both (the vendor's, and the persons and animals of the own
        # one); MOWBITE_STEREO_MODEL in os.conf.
        DeclareLaunchArgument("stereo_model",
                              default_value=EnvironmentVariable("MOWBITE_STEREO_MODEL", default_value="vendor")),
        # on (default): the right side camera, only with hardware:=true; MOWBITE_RIGHT in os.conf.
        DeclareLaunchArgument("right", default_value=EnvironmentVariable("MOWBITE_RIGHT", default_value="on")),
        # vision: the camera AI on the right side camera; side: only its live picture; auto (default): the camera AI
        # where its files are on the mower, else the picture. MOWBITE_RIGHT_NODE in os.conf.
        DeclareLaunchArgument("right_node",
                              default_value=EnvironmentVariable("MOWBITE_RIGHT_NODE", default_value="auto")),
        # on (default): the dock marker of the rear camera with its live picture, only with hardware:=true; docking
        # needs it. MOWBITE_REAR in os.conf.
        DeclareLaunchArgument("rear", default_value=EnvironmentVariable("MOWBITE_REAR", default_value="on")),
        # off: the side and rear cameras send no H.264, only JPEG pictures; MOWBITE_CAMERA_VIDEO in os.conf.
        DeclareLaunchArgument("camera_video",
                              default_value=EnvironmentVariable("MOWBITE_CAMERA_VIDEO", default_value="")),
    ]


def parts(start):
    arg, files, data_dir, logger = start.arg, start.files, start.data_dir, start.logger
    hardware = arg("hardware")
    # Should the container die, the driver stops the wheels after cmd_vel_timeout, the blade lease runs out and the
    # missing IMU latches IMU_TIMEOUT. With the namespace the dict goes under the full name; without it, under /**,
    # the port in the node's own section of the files would win.
    # The driver reads the hold of an update itself, also without the logic and right after its own restart.
    model = stereo_model(arg("stereo_model"), logger)
    mcu_values = {**start.process_values(DRIVER), "port": arg("mcu_port"), "hold_file": start.hold_file,
                  "journal_dir": start.journal,
                  "stop_clear_mark": start.data_file(start.data_store.STOP_CLEAR_MARK_FILE),
                  "read_only": hardware == "read", "obstacle_sensitivities": obstacle_sensitivities(start, model)}
    # hw/camera_shot and hw/standby come from tron_stereo, which runs only with the hardware and its switch; without it
    # the files decide, for a stand-in such as fake_obstacles of a simulation.
    if hardware == "true" and arg("stereo").strip().lower() != "off":
        mcu_values["camera_shots"] = True
        mcu_values["standby"] = True

    # Also with hardware:=read; the driver takes no latch there.
    def mcu(restart):
        return Node(package="tron_mcu", executable="tron_mcu_node", name=DRIVER, namespace="/",
                    parameters=[*files, {**mcu_values, "start_latched": restart > 0}], output="screen")

    gnss = ComposableNode(
        package="tron_gnss", plugin="tron_gnss::GnssNode", name="tron_gnss",
        parameters=[*files, {"port": arg("gnss_port"), **start.datum, "data_dir": data_dir}])
    imu = ComposableNode(
        package="tron_imu", plugin="tron_imu::ImuNode", name="tron_imu",
        parameters=[*files, {"port": arg("imu_port")}])
    # The LEDs on /dev/spidev3.0, only with hardware:=true; output in the files.
    light = ComposableNode(
        package="mowbite_light", plugin="mowbite_light::LightNode", name="mowbite_light",
        parameters=[*files, {"data_dir": data_dir}])
    # The speaker (ALSA), only with hardware:=true; output in the files.
    sound = ComposableNode(
        package="mowbite_sound", plugin="mowbite_sound::SoundNode", name="mowbite_sound",
        parameters=[*files, {"data_dir": data_dir}])
    # Without hardware no process opens the MCU, GNSS or IMU port: the stack runs, the logic finds no driver.
    if hardware == "false":
        logger.warning("hardware:=false: tron_mcu, tron_gnss and tron_imu do not start")
        return start.Parts()
    # read: tron_mcu and tron_imu only read their ports, tron_gnss (it writes to its port) does not start.
    if hardware == "read":
        logger.warning("hardware:=read: tron_mcu and tron_imu only listen, nothing moves; tron_gnss does not start")
        return start.Parts(driver=mcu, before=[imu])
    # Only here: with hardware:=read another host drives the blade, and blade_on of hw/status would always be false.
    video = camera_video(arg("camera_video"), logger)
    ai = camera_ai(start)
    vision, right_node = arg("vision"), arg("right_node")
    if vision == "auto":
        vision = "side" if ai is None else "on"
    if right_node == "auto":
        right_node = "side" if ai is None else "vision"
    ai = ai or {}
    cameras = [*left_camera(start, vision, video, ai),
               # The obstacles of the stereo camera put the ground at -wheel_radius.
               *camera(start, arg("stereo"), "stereo", "tron_stereo_node", "tron_stereo",
                       {"wheel_radius": wheel_radius(), "model": model, **ai,
                        **({"max_rss_mb": SECOND_MODEL_MAX_RSS_MB} if model in ("shadow", "both") else {})}),
               *right_camera(start, arg("right"), right_node, video, ai),
               # The watch behind the mower puts the ground there too, with the model of the side cameras.
               *camera(start, arg("rear"), "rear", "tron_rear_node", "tron_rear",
                       {"wheel_radius": wheel_radius(), **ai, **video})]
    # The camera service of the OS shows their pictures in the app; without a camera process it has none to show.
    if cameras:
        cameras += start.camera_service(**CAMERA_LIMITS)
    # Only here: with hardware:=read another host owns the mower, a press must not start the logic.
    buttons = start.own_process(
        lambda prefix: Node(package="tron_buttons", executable="tron_buttons_node", name="tron_buttons", namespace="/",
                            parameters=[*files, start.process_values("tron_buttons")], output="screen", prefix=prefix,
                            exec_name="tron_buttons"),
        "buttons")
    return start.Parts(driver=mcu, before=[gnss, imu], after=[light, sound], processes=[*buttons, *cameras])


# A camera process of tron_vision with <process>:=on, each of its own, so that a crash of the NPU runtime, of the
# media library or in a USB camera takes nothing along. They only report.
def camera(start, switch, process, executable, name, video=None, namespace="/"):
    value = switch.strip().lower()
    if value == "off":
        return []
    if value != "on":
        # A slip in os.conf takes no camera away: the obstacles and docking need them.
        start.logger.warning(f"{process}:={switch} is neither on nor off: {name} starts")
    # A second instance of a node takes the name of its namespace into its output lines.
    label = name if namespace == "/" else f"{name}_{namespace.strip('/')}"
    values = start.process_values(f"{namespace.strip('/')}/{name}".lstrip("/"))
    # The node names this process in hw/cameras, so the OS ties its exit note to its cameras.
    return start.own_process(
        lambda prefix: Node(package="tron_vision", executable=executable, name=name, namespace=namespace,
                            parameters=[*start.files, {**values, "process": process, **(video or {})}], output="screen",
                            prefix=prefix, exec_name=label),
        process, **CAMERA_LIMITS)


# The left side camera: the camera AI, or with side only its live picture as a tron_side in the namespace /left.
def left_camera(start, switch, video, ai):
    if switch == "side":
        return camera(start, "on", "vision", "tron_side_node", "tron_side", {**video, "camera_id": "oa_left"}, "/left")
    return camera(start, switch, "vision", "tron_vision_node", "tron_vision", {**video, **ai})


# The right side camera under the switch right: the camera AI as a second tron_vision in the namespace /right (its
# values in the files under /right/tron_vision on top of those of both), or with right_node:=side only its live picture.
def right_camera(start, switch, node, video, ai):
    if node == "side":
        return camera(start, switch, "right", "tron_side_node", "tron_side", video)
    if node != "vision":
        if switch.strip().lower() != "off":
            start.logger.warning(f"right_node:={node} is neither vision nor side: the right camera does not start")
        return []
    return camera(start, switch, "right", "tron_vision_node", "tron_vision", {**video, **ai}, "/right")


# The H.264 stream of the side and rear cameras: off turns it off without a new bundle, unset keeps the files.
def camera_video(switch, logger):
    if switch == "off":
        return {"video": False}
    if switch not in ("", "on"):
        logger.warning(f"camera_video:={switch} is neither on nor off: the cameras keep video from the files")
    return {}
