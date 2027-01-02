"""The start of MowBite OS on a platform (mowbite.launch.py): DDS, data_dir and the parameter files before any node,
the driver of the platform in a process of its own, the container with the nodes above the hardware contract,
restarted after a crash, and the MowBite Planner. What the platform adds comes from platform.py of its package.
"""
import asyncio
import importlib.util
import json
import os
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import launch.logging
from launch.actions import (DeclareLaunchArgument, OpaqueCoroutine, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable, Shutdown, TimerAction)
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode, ParameterValue

# data_store.py lies next to this file, in the source tree and in the install space alike.
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import data_store  # noqa: E402
import layers  # noqa: E402
import migrate  # noqa: E402

# After a crash the container starts again at most this often, each time after RESTART_DELAY s, then it stays down
# until the next start by hand. A run of STABLE_AFTER s counts the crashes from 0 again.
CONTAINER_RESTARTS = 3
RESTART_DELAY = 2.0
# A process of its own beside the stack never stays down: after those restarts it starts again every so many s. What
# made it crash may pass, and without the camera behind no mower that needs it docks.
LATER_DELAY = 300.0
# A driver starts again at once: until the new one runs, the board keeps the last setpoint for its own timeout.
DRIVER_RESTART_DELAY = 0.1
STABLE_AFTER = 600.0
# In data_dir: how the container ended, for its bridge to log and mowbite-host to show; down true after the last end.
EXIT_NOTE = "container_exit.json"
# In data_dir: the node the watch of the container (mowbite_watch) ended it for, taken into EXIT_NOTE as stalled.
WATCH_NOTE = "watch_exit.json"
# In data_dir: the setup program asked for a restart of the OS and ended the container for it (mowbite_setup).
RESTART_NOTE = "setup_restart.json"
# In data_dir: how the driver of the platform ended outside the shutdown, written while it starts again.
DRIVER_EXIT_NOTE = "driver_exit.json"
# In data_dir: the platform the setup program chose ({"platform", "t"}), read when MOWBITE_PLATFORM names none.
PLATFORM_NOTE = "platform.json"
# The number of the base system the mower runs, as mowbite-host reads it.
BASE_FILE = "/usr/lib/mowbite/base"
# The nodes beside the container, in their own processes.
PLANNER = "mowbite_planner"
NET = "mowbite_net"


# Stands in for the nodes after a halt, so that the launch stays without a restart loop until SIGINT. It ends quietly
# when the shutdown cancels it: a cancelled task would end the launch before it stops the processes beside it.
async def halted(context):
    try:
        await asyncio.Event().wait()
    except asyncio.CancelledError:
        pass


# DDS of this launch and every node it starts, before the first of them: the loopback profile of the image
# (fastdds_loopback.xml) under SYSTEM_DEFAULT, else the halt; LOCALHOST or SUBNET from the environment start with a
# warning. Without the file Fast DDS would fall back to multicast on every interface and to shared memory.
def check_dds(logger):
    scope = os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE", "")
    profile = os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE", "")
    if scope == "SYSTEM_DEFAULT":
        if profile and os.path.isfile(profile) and os.access(profile, os.R_OK):
            return
        raise data_store.Halt("DDS_PROFILE", f"ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT needs the profile of the "
                                             f"image in FASTRTPS_DEFAULT_PROFILES_FILE, '{profile}' is not readable.")
    if not scope:
        # Outside the image: DDS stays on the machine, as before the profile.
        scope = os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    logger.warning(f"ROS_AUTOMATIC_DISCOVERY_RANGE={scope} instead of the loopback profile: DDS uses shared memory "
                   "and listens on every interface")


def halt_file():
    return os.environ.get("MOWBITE_HALT_FILE") or data_store.HALT_FILE


# The halt line on stderr and in the halt file for mowbite_health, then the launch only waits for SIGINT.
def halt_actions(line, logger):
    print(line, file=sys.stderr, flush=True)
    path = halt_file()
    try:
        data_store.write_halt(path, line)
    except OSError as error:
        logger.error(f"Cannot write {path}: {error}")
    return [OpaqueCoroutine(coroutine=halted)]


# The bundle.json of a tree mowbite-host installed, None for the image and a workspace.
def bundle_file():
    from ament_index_python.packages import get_package_prefix
    path = os.path.join(os.path.dirname(os.path.dirname(get_package_prefix("mowbite_bringup"))), "bundle.json")
    return path if os.path.isfile(path) else None


# The base system a native bundle needs. mowbite-host compares it before it installs one, but a mower may go back to an
# older base system by itself; where one of the two says nothing the OS starts.
def check_base(logger, base_file=BASE_FILE):
    path = bundle_file()
    if path is None:
        return
    try:
        with open(path) as f:
            need = int(json.load(f).get("base", 0))
        with open(base_file) as f:
            have = int(f.read())
    except (OSError, ValueError, TypeError, AttributeError) as error:
        logger.warning(f"The base system is not compared with the bundle: {error}")
        return
    if have < need:
        raise data_store.Halt("BASE_TOO_OLD", f"This MowBite OS needs base system {need}, the mower runs {have}.")


# DDS, the base system and data_dir for this image before any node starts (data_store.py): None to go on, else the halt.
def prepare_data_dir(data_dir, logger, besides=()):
    try:
        os.remove(halt_file())
    except FileNotFoundError:
        pass
    schema = "-"
    try:
        check_dds(logger)
        check_base(logger)
        if not data_dir:
            return None
        schema, _ = data_store.image_schema()
        # The lock stays open until this process ends, after its nodes have stopped writing.
        _, note = data_store.prepare(data_dir, schema, migrate.image(), besides=besides, say=logger.warning)
    except data_store.Halt as halt:
        line = halt.line(schema)
    except (OSError, ValueError, KeyError, LookupError) as error:
        line = data_store.Halt("DATA_ERROR", f"The data schema of the image cannot be read: {error}.").line(schema)
    else:
        if note:
            made = time.strftime("%Y-%m-%d", time.gmtime(note["backup_of"]))
            logger.warning(f"data_dir went back from schema {note['from']} to {note['to']} with the backup of {made} "
                           f"(UTC), map included; the changes since that backup are in "
                           f"{os.path.join(data_dir, note['backup'])}")
        return None
    return halt_actions(line, logger)


# After SETTLED_AFTER the data of this version stays, also when the host goes back to the one before (data_store.py).
def settling(data_dir, logger):
    def settle():
        while True:
            try:
                return data_store.settle(data_dir)
            except (OSError, data_store.Halt) as error:
                logger.warning(f"The data is not settled yet: {error}")
            time.sleep(data_store.SETTLED_AFTER)

    # Beside the event loop, which starts an ended driver again: it never waits for the disk.
    def begin(context):
        threading.Thread(target=settle, name="settle", daemon=True).start()
    later = TimerAction(period=data_store.SETTLED_AFTER, actions=[OpaqueFunction(function=begin)])
    return [later] if data_dir else []


# {text} of the parameter file of the setup program, empty text without one; "" when it cannot be read.
def layer_text(found):
    try:
        if not found:
            return json.dumps({"text": ""})
        with open(found) as f:
            return json.dumps({"text": f.read()})
    except (OSError, ValueError):
        return ""


# The parameter files before any node starts (layers.py): None when they can be read and the platform set every value
# stack.yaml leaves to it for these nodes, else the halt PLATFORM_CONFIG.
def check_parameters(files, nodes, logger):
    try:
        missing = layers.unset(files, nodes)
    except (OSError, ValueError) as error:
        return unreadable_parameters(error, logger)
    if not missing:
        return None
    text = f"The platform does not set {', '.join(missing)}."
    return halt_actions(data_store.Halt("PLATFORM_CONFIG", text).line("-"), logger)


def unreadable_parameters(error, logger):
    return halt_actions(data_store.Halt("PLATFORM_CONFIG", f"A parameter file cannot be read: {error}.").line("-"),
                        logger)


# The step list of the setup program and its images before any node starts, by the rules of mowbite_setup: None when
# the platform has none or all is well, else the halt PLATFORM_CONFIG.
def check_setup(setup, logger):
    if not setup["steps"]:
        return None
    from ament_index_python.packages import get_package_prefix
    tool = os.path.join(get_package_prefix("mowbite_setup"), "lib", "mowbite_setup", "mowbite_setup_check")
    try:
        result = subprocess.run([tool, setup["image_dir"]], input=setup["steps"], capture_output=True, text=True,
                                timeout=20)
    except (OSError, subprocess.SubprocessError) as error:
        text = f"The step list of the platform cannot be checked: {error}."
    else:
        if result.returncode == 0:
            return None
        lines = (result.stdout or result.stderr).strip().splitlines()
        text = f"The step list of the platform: {lines[0] if lines else 'not valid'}."
    return halt_actions(data_store.Halt("PLATFORM_CONFIG", text).line("-"), logger)


# <node>.<parameter> of what the setup program found and the file kept by hand sets as well: that file has the last
# word, so the value of the program does not hold. None for a file that cannot be read, which check_parameters halts on.
def shadowed_values(found, device, logger):
    if not found or not device:
        return []
    try:
        names = layers.shadowed(found, device)
    except (OSError, ValueError):
        return []
    for name in names:
        logger.warning(f"{name} of the setup program does not hold: {device} sets it as well and is read last")
    return names


# journal_dir as given, or empty with an error when it lies in data_dir: the backup of data_dir would take it along
# (contract 3.5 (7)), and the journal has limits of its own.
def journal_dir(path, data_dir, logger):
    if path and data_dir:
        root = os.path.realpath(data_dir)
        if os.path.commonpath([os.path.realpath(path), root]) == root:
            logger.error(f"journal_dir {path} lies in data_dir {data_dir}: no journal")
            return ""
    return path


# The arguments every platform has, beside its own.
def arguments(platform, module):
    return [
        # The values of this platform, on top of config.
        DeclareLaunchArgument("platform_config", default_value=layers.platform_file(platform)),
        # Values on top of both, e.g. those of the simulation or a test; by default the platform file once more.
        DeclareLaunchArgument("extra_config", default_value=LaunchConfiguration("platform_config")),
        DeclareLaunchArgument("geometry", default_value=layers.geometry(platform)),
        # OpenMower's folders ros and params, read only; on a platform with OPENMOWER_IMPORT its map and values come
        # over on the first start with data_dir (migrate.py). Empty: no import.
        DeclareLaunchArgument("import_dir", default_value=EnvironmentVariable("MOWBITE_IMPORT_DIR",
                                                                              default_value="")),
        *shared_arguments(default_data_dir(module)),
    ]


# data_dir without the argument: the environment, then the platform; the same for the stage of the choice, so that
# the stack keeps its files where the choice was read.
def default_data_dir(module=None):
    return os.environ.get("MOWBITE_DATA_DIR", "") or getattr(module, "DATA_DIR", "")


# The arguments of the stage of the choice as well.
def shared_arguments(data_dir):
    return [
        DeclareLaunchArgument("config", default_value=layers.STACK),
        # Without it nothing is kept and no update can hold the driver; with it, it is prepared for the data schema of
        # the image before any node starts.
        DeclareLaunchArgument("data_dir", default_value=data_dir),
        # The broker of the OS, the same one mowbite_health asks.
        DeclareLaunchArgument("mqtt_host", default_value=EnvironmentVariable("MOWBITE_MQTT_HOST",
                                                                             default_value="127.0.0.1")),
        DeclareLaunchArgument("mqtt_port", default_value=EnvironmentVariable("MOWBITE_MQTT_PORT",
                                                                             default_value="1883")),
        # Local time for the schedules and a driver that needs it; a TZ from the environment wins.
        DeclareLaunchArgument("tz", default_value=EnvironmentVariable("TZ", default_value="Europe/Berlin")),
        SetEnvironmentVariable("TZ", LaunchConfiguration("tz")),
        # The journal of the cores (mowbite_journal), outside of data_dir; empty: none. Its limits are in the config.
        DeclareLaunchArgument("journal_dir", default_value=EnvironmentVariable("MOWBITE_JOURNAL_DIR",
                                                                               default_value="")),
        # oom_score_adj of the container and the planner, so that the kernel ends them before the driver when memory
        # runs out; empty: inherited.
        DeclareLaunchArgument("oom_score_adj", default_value=EnvironmentVariable("MOWBITE_OOM_SCORE_ADJ",
                                                                                 default_value="")),
    ]


# system.info.update_path: native for a bundle of mowbite-host (its tree holds bundle.json), compose for the image,
# empty where neither says it.
def update_path():
    if bundle_file():
        return "native"
    return "compose" if os.environ.get("MOWBITE_UPDATE_PATH") == "compose" else ""


# The nodes above the hardware contract, the same on every platform; files are the parameter files of the platform in
# their order (later ones change single values), geometry its dimensions, corrected {node: {key: value}} on top of the
# files (layers.driving).
def components(files, geometry, data_dir, mqtt_host, mqtt_port, journal, setup=None, choice=False, corrected=None):
    def on_top(node):
        return [corrected[node]] if corrected and node in corrected else []

    journal_dir = {"journal_dir": journal}
    version = {"software_version": migrate.revision()}
    localization = ComposableNode(
        package="mowbite_localization", plugin="mowbite_localization::LocalizationNode", name="mowbite_localization",
        parameters=[geometry, *files, journal_dir])
    logic = ComposableNode(
        package="mowbite_logic", plugin="mowbite_logic::LogicNode", name="mowbite_logic",
        parameters=[geometry, *files, {"data_dir": data_dir, "hardware": (setup or {}).get("hardware", "true")},
                    journal_dir])
    bridge = ComposableNode(
        package="mowbite_bridge", plugin="mowbite_bridge::BridgeNode", name="mowbite_bridge",
        parameters=[*files, {"mqtt_host": mqtt_host, "mqtt_port": int(mqtt_port), "data_dir": data_dir,
                             "update_path": update_path()}, version])
    map_node = ComposableNode(
        package="mowbite_map", plugin="mowbite_map::MapNode", name="mowbite_map",
        parameters=[*files, {"data_dir": data_dir}])
    follower = ComposableNode(
        package="mowbite_follower", plugin="mowbite_follower::FollowerNode", name="mowbite_follower",
        parameters=[*files, {"data_dir": data_dir}, *on_top("mowbite_follower")])
    # Corrections from <data_dir>/ntrip.yaml for the GNSS of the platform; without the file it only reports "off".
    ntrip = ComposableNode(
        package="mowbite_ntrip", plugin="mowbite_ntrip::NtripNode", name="mowbite_ntrip",
        parameters=[*files, {"data_dir": data_dir}])
    # S2 between the logic and the driver, the only writer of hw/cmd_vel; it latches the restart hold of data_dir.
    safety = ComposableNode(
        package="mowbite_safety", plugin="mowbite_safety::SafetyNode", name="mowbite_safety",
        parameters=[*files, {"data_dir": data_dir}, journal_dir, *on_top("mowbite_safety")])
    # The calibration drive: its program, recording and result; it moves only through the logic and S2.
    calibration = ComposableNode(
        package="mowbite_calibration", plugin="mowbite_calibration::CalibrationNode", name="mowbite_calibration",
        parameters=[*files, {"data_dir": data_dir}, version])
    # Whether the wall clock can be trusted for date and sun (time/clock); data_dir holds its last synchronization.
    clock = ComposableNode(
        package="mowbite_time", plugin="mowbite_time::ClockNode", name="mowbite_clock",
        parameters=[*files, {"data_dir": data_dir}])
    # The plans that start the mower from the station, only through the logic; the platform allows it (allowed).
    schedule = ComposableNode(
        package="mowbite_schedule", plugin="mowbite_schedule::ScheduleNode", name="mowbite_schedule",
        parameters=[*files, {"data_dir": data_dir}, journal_dir])
    # Mowing statistics and the blade hours of the parts (stats.*), for the app and the pushes of maintenance.
    stats = ComposableNode(
        package="mowbite_stats", plugin="mowbite_stats::StatsNode", name="mowbite_stats",
        parameters=[*files, {"data_dir": data_dir}, journal_dir])
    # The obstacles of the sensors the platform reports (hw/obstacles): tracks, sight and zones on obstacles/status,
    # and the list with photos for the app (vision.obstacles.*) in data_dir/obstacles.
    obstacles = ComposableNode(
        package="mowbite_obstacles", plugin="mowbite_obstacles::ObstaclesNode", name="mowbite_obstacles",
        parameters=[*files, {"data_dir": data_dir}])
    # The setup program of the platform (setup.*): its steps come from layers.setup, layer is the parameter file it
    # writes for this mower, layer_started that file as the nodes start with it, shadowed what the file kept by hand
    # overrules of it, driver_restarts how often the start starts an ended driver again.
    # platforms: the mowers of the image for the step platform, chosen the one the OS runs as, fixed whether the
    # installation set it; driver_ports the ports its nodes use (layers.driver_ports); hardware the launch argument of
    # a platform that has one (false: its drivers did not start).
    setup = {"platform": "", "steps": "", "image_dir": "", "layer": "", "layer_started": "", "shadowed": "",
             "driver_restarts": "0", "platforms": json.dumps(about_platforms()), "chosen": "", "fixed": "false",
             "driver_ports": "{}", "hardware": "true", "driving": "{}", **(setup or {})}
    program = ComposableNode(
        package="mowbite_setup", plugin="mowbite_setup::SetupNode", name="mowbite_setup",
        parameters=[*files, {"data_dir": data_dir}, version,
                    {name: ParameterValue(value, value_type=str) for name, value in setup.items()}])
    if choice:
        return [bridge, program]
    return [localization, safety, logic, bridge, map_node, follower, ntrip, calibration, clock, schedule, stats,
            obstacles, program]


# What setup.platforms tells of each platform of the image: ABOUT of its platform.py ({language: {name, text,
# board}}), one without it by its name alone, and image_dir, the folder of its drawing mower.svg where it has one.
def about_platforms():
    found = []
    for name in layers.platforms():
        try:
            texts = getattr(platform_module(name), "ABOUT", {})
            folder = layers.images(layers.folder(name))
        except (LookupError, ValueError, OSError):
            continue
        entry = {"name": name, "texts": texts}
        if os.path.isfile(os.path.join(folder, "mower.svg")):
            entry["image_dir"] = folder
        found.append(entry)
    return found


# The names of these composable nodes, as their watch knows them.
def node_names(nodes):
    return ["".join(part.text for part in node.node_name) for node in nodes]


# The nodes container_and_planner starts with these components, as the parameter files name them.
def started(nodes):
    return [*node_names(nodes), PLANNER, NET]


# The nodes whose values the start checks: those of the stack, the driver and the others of the platform.
def checked_nodes(nodes, module):
    return [*started(nodes), module.DRIVER, *module.NODES]


# On every start of action its oom_score_adj; raising it needs no privilege. Empty: inherited.
def oom_score(action, oom_score_adj, logger):
    if not oom_score_adj:
        return []
    value = str(int(oom_score_adj))

    def started(event, context):
        try:
            with open(f"/proc/{event.pid}/oom_score_adj", "w") as f:
                f.write(value)
        except OSError as error:
            logger.error(f"Cannot set oom_score_adj of {event.process_name}: {error}")
    return [RegisterEventHandler(OnProcessStart(target_action=action, on_start=started))]


# Removes path if it is there; None: nothing.
def remove(path, logger):
    try:
        if path:
            os.remove(path)
    except FileNotFoundError:
        pass
    except OSError as error:
        logger.error(f"Cannot remove {path}: {error}")


# {node, seconds, limit} of the note of the watch, which it then removes; None without one or when it cannot be read.
def take_watch_note(path, logger):
    if not path:
        return None
    try:
        with open(path) as f:
            note = json.load(f)
    except FileNotFoundError:
        return None
    except (OSError, ValueError) as error:
        logger.error(f"Cannot read {path}: {error}")
        note = None
    remove(path, logger)
    if not isinstance(note, dict) or not isinstance(note.get("node"), str):
        return None
    return {key: note.get(key) for key in ("node", "seconds", "limit")}


# make(start) as a process that starts again after it ended outside the shutdown, at most `restarts` times in a row,
# each time after delay s; start counts every start for a name of its own. A run of STABLE_AFTER s begins the
# count again. Each end goes into `note` (None: none) under the name `label`, with what the watch of the process left
# in `watch_note` (None: none) as stalled, the last one with down true. Every start gets oom_score_adj. A process that
# ended while leave() holds wanted the whole launch to end: no restart and no note, the launch shuts down.
# With note_beside the restart does not wait until the note is on the disk: the node then starts before its own note.
def restarting(make, note, label, logger, restarts, oom_score_adj="", watch_note=None, clock=time.monotonic,
               leave=None, delay=RESTART_DELAY, note_beside=False, later=None):
    # A start by hand begins without restarts.
    remove(note, logger)
    remove(watch_note, logger)
    # One thread, so that the last note is the one that stays.
    writer = ThreadPoolExecutor(max_workers=1) if note_beside else None

    def write(content):
        try:
            data_store.write_json(os.path.dirname(note), os.path.basename(note), content)
        except OSError as error:
            logger.error(f"Cannot write {note}: {error}")

    def start(number, crashes):
        action = make(number)
        began = clock()
        return [RegisterEventHandler(OnProcessExit(
                    target_action=action,
                    on_exit=lambda event, context: ended(number, crashes, began, event, context))),
                *oom_score(action, oom_score_adj, logger), action]

    def ended(number, crashes, began, event, context):
        # At the end of the launch the process is stopped, it did not crash.
        if context.is_shutdown:
            return None
        if leave and leave():
            logger.info(f"{label} ended for a restart of the OS: the launch ends")
            return [Shutdown(reason="restart of the OS asked for")]
        stalled = take_watch_note(watch_note, logger)
        now = clock()
        if now - began >= STABLE_AFTER:
            crashes = 0
        spent = crashes >= restarts
        down = spent and later is None
        wait = later if spent else delay
        why = f" (the watch: {stalled['node']} gave no sign)" if stalled else ""
        if down:
            logger.error(f"{label} ended with exit code {event.returncode}{why} after {restarts} restarts and stays "
                         "down until the next start")
        elif spent:
            logger.error(f"{label} ended with exit code {event.returncode}{why} after {crashes} restarts: started "
                         f"again in {wait:g} s")
        else:
            logger.warning(f"{label} ended with exit code {event.returncode}{why}: started again in "
                           f"{wait:g} s (restart {crashes + 1} of {restarts})")
        if note:
            # mono is the end on `clock`: a reader compares it with its own CLOCK_MONOTONIC, t may jump.
            content = {"name": label, "exit_code": event.returncode, "restart": crashes if down else crashes + 1,
                       "max_restarts": restarts, "t": time.time(), "mono": now, "stalled": stalled, "down": down,
                       "stable_s": STABLE_AFTER}
            if writer:
                writer.submit(write, content)
            else:
                write(content)
        if down:
            return None
        return [TimerAction(period=wait, actions=start(number + 1, crashes + 1))]
    return start(0, 0)


# A process of its own beside the stack, e.g. one that loads a library which may crash: make(prefix) builds its action
# with that command prefix (None without limits), which sets nice and the CPUs before the first thread starts. Restarts
# as the container, then every LATER_DELAY s, with <name>_exit.json in data_dir.
def own_process(make, name, data_dir, logger, restarts=CONTAINER_RESTARTS, oom_score_adj="", nice=None, cpus=None):
    prefix = []
    if cpus:
        prefix += ["taskset", "-c", str(cpus)]
    if nice is not None:
        prefix += ["nice", "-n", str(int(nice))]
    return restarting(lambda start: make(" ".join(prefix) or None), os.path.join(data_dir, f"{name}_exit.json"),
                      name, logger, restarts, oom_score_adj, delay=RESTART_DELAY, later=LATER_DELAY)


# mowbite_camera in a process of its own: camera.list, camera.stream and camera.unlock for the cameras the platform
# reports on hw/cameras. A platform with cameras starts it beside their processes; limits as own_process takes them.
def camera_service(files, data_dir, logger, **limits):
    return own_process(
        lambda prefix: Node(package="mowbite_camera", executable="mowbite_camera_node", name="mowbite_camera",
                            namespace="/", parameters=[*files, {**layers.process_values(files, "mowbite_camera"),
                                                                "data_dir": data_dir}],
                            output="screen", prefix=prefix, exec_name="mowbite_camera"),
        "camera", data_dir, logger, **limits)


# mowbite_net in a process of its own, the only one that talks to the internet: weather and pushes (notify.*).
def net_service(files, data_dir, logger):
    return own_process(
        lambda prefix: Node(package="mowbite_net", executable="mowbite_net_node", name=NET, namespace="/",
                            parameters=[*files, {**layers.process_values(files, NET), "data_dir": data_dir}],
                            output="screen", prefix=prefix, exec_name="mowbite_net"),
        "net", data_dir, logger)


# The container with these components, started again after a crash. The driver of the platform runs beside them in a
# process of its own and keeps motion and blade blocked until a release; the logic comes back idle. The end of a
# container the setup program asked for a restart of the OS ends the launch.
def container(nodes, data_dir, logger, oom_score_adj=""):
    # Every restart is a new container with a name of its own: DDS knows the load service of a crashed one for a while,
    # and launch_ros would wait for its answer for ever. Each node spins in its own thread, so a node that blocks stalls
    # only itself, not S2 or the follower beside it; the watch of the container ends it when one stays silent or one
    # of these nodes does not come (mowbite_watch).
    watch_note = os.path.join(data_dir, WATCH_NOTE) if data_dir else None
    # The note of a restart the setup program asked for belongs to the start before this one.
    restart_note = os.path.join(data_dir, RESTART_NOTE) if data_dir else None
    remove(restart_note, logger)
    watch_env = {"MOWBITE_WATCH_NODES": ",".join(node_names(nodes))}
    if watch_note:
        watch_env["MOWBITE_WATCH_NOTE"] = watch_note

    def make(start):
        return ComposableNodeContainer(
            name="mowbite" if start == 0 else f"mowbite_{start}", namespace="", package="rclcpp_components",
            executable="component_container_isolated", composable_node_descriptions=nodes, output="screen",
            additional_env=watch_env)

    return restarting(make, os.path.join(data_dir, EXIT_NOTE) if data_dir else None, "The container", logger,
                      CONTAINER_RESTARTS, oom_score_adj, watch_note,
                      leave=lambda: bool(restart_note) and os.path.lexists(restart_note))


# The container with these components and the planner beside it.
def container_and_planner(nodes, data_dir, files, logger, oom_score_adj=""):
    # Plans the mowing paths for mowing.plan; a crash only costs the plans until it is back. Namespace "/" so that a
    # dict of parameters goes under its full name. calib_root is the folder of mowbite_calibration: only under it
    # planner.calib.evaluate reads a recording.
    calib_root = os.path.join(data_dir, "calibration") if data_dir else ""
    planner = Node(package="mowbite_planner_os", executable="mowbite_planner_os_node", name=PLANNER,
                   namespace="/", parameters=[*files, {**layers.process_values(files, PLANNER), "data_dir": data_dir,
                                                       "calib_root": calib_root}],
                   output="screen", respawn=True, respawn_delay=5.0)
    return [*container(nodes, data_dir, logger, oom_score_adj), *oom_score(planner, oom_score_adj, logger), planner,
            *net_service(files, data_dir, logger)]


# platform.py of this platform as a module (new-mower.md, "Platform package"), from folder instead of the index.
def platform_module(platform, folder=None):
    spec = importlib.util.spec_from_file_location(f"mowbite_platform_{platform}",
                                                  os.path.join(folder or layers.folder(platform), "platform.py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Parts:
    """What a platform adds to the stack: driver(restart) builds the process that holds the motors for its start
    number restart (None: no driver starts), before and after are its components in the container around those of
    the stack, processes its other actions."""

    def __init__(self, driver=None, before=(), after=(), processes=()):
        self.driver = driver
        self.before = list(before)
        self.after = list(after)
        self.processes = list(processes)


class Start:
    """What parts(start) of a platform builds on: arg(name) gives a launch argument, files are the parameter files in
    their order, setup_file and device the last of them: what the setup program found for this mower and its file kept
    by hand in data_dir (empty: it has none); a driver with files of its own reads these two after them, in this
    order. journal is the journal directory (empty: none), hold_file the hold of an update, which a driver reads
    itself (empty without data_dir), data_store has the names of the other files in data_dir. datum holds
    datum_lat, datum_long and datum_height of the garden for the GNSS driver, empty while there is none."""

    Parts = Parts
    data_store = data_store

    def __init__(self, arg, files, setup_file, device, data_dir, journal, logger, datum=None):
        self.arg = arg
        self.datum = datum or {}
        self.files = files
        self.setup_file = setup_file
        self.device = device
        self.data_dir = data_dir
        self.journal = journal
        self.logger = logger
        self.hold_file = self.data_file(data_store.HOLD_FILE)

    def data_file(self, name):
        """<data_dir>/<name>, empty without data_dir."""
        return os.path.join(self.data_dir, name) if self.data_dir else ""

    def parameters(self, node):
        """What the files give the node of this name."""
        return layers.parameters(self.files, node)

    def process_values(self, node, files=None):
        """What a process of its own gets on top of the files (layers.process_values); node is its full name without the
        leading slash."""
        return layers.process_values(self.files if files is None else files, node)

    def own_process(self, make, name, **limits):
        return own_process(make, name, self.data_dir, self.logger, **limits)

    def camera_service(self, **limits):
        return camera_service(self.files, self.data_dir, self.logger, **limits)


# The nodes with the values of the launch arguments taken now: the components are loaded again after a crash of the
# container, when the arguments of an including launch may be out of scope (sim.launch.py has them in a TimerAction).
def launch_setup(context, platform, module, fixed):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    logger = launch.logging.get_logger(f"{platform}.launch")
    data_dir = arg("data_dir")
    # The file of the device alone is no data yet: the first start counts as new and imports.
    device_name = (os.path.basename(layers.device_file(data_dir, platform)),) if data_dir else ()
    halt = prepare_data_dir(data_dir, logger, device_name)
    if halt:
        return halt
    # What every mower shares, the values of the platform, values on top of both, then what the setup program found
    # for this mower and its values kept by hand, if there are any.
    device = layers.device_file(data_dir, platform) if data_dir else ""
    device = device if os.path.isfile(device) else ""
    setup_file = layers.setup_file(data_dir, platform) if data_dir else ""
    found = setup_file if os.path.isfile(setup_file) else ""
    files = [arg("config"), arg("platform_config"), arg("extra_config")] + [path for path in (found, device) if path]
    journal = journal_dir(arg("journal_dir"), data_dir, logger)
    # The dimensions of the platform come before the files, which can change single values (the simulation does).
    try:
        setup = layers.setup(platform)
    except (OSError, ValueError) as error:
        return halt_actions(data_store.Halt("PLATFORM_CONFIG", f"The step list cannot be read: {error}.").line("-"),
                            logger)
    setup["layer"] = setup_file
    setup["layer_started"] = layer_text(found)
    setup["shadowed"] = ",".join(shadowed_values(found, device, logger))
    setup["driver_restarts"] = str(module.DRIVER_RESTARTS)
    setup["chosen"] = platform
    setup["fixed"] = "true" if fixed else "false"
    try:
        setup["driver_ports"] = json.dumps(layers.driver_ports(files))
    except (OSError, ValueError) as error:
        return unreadable_parameters(error, logger)
    # A platform without the argument always starts its driver.
    if any(isinstance(entry, DeclareLaunchArgument) and entry.name == "hardware" for entry in module.arguments()):
        setup["hardware"] = arg("hardware")
    try:
        loose = layers.loosened(os.path.join(data_dir, "setup.json"), setup["platform"]) if data_dir else ()
        about, corrected = layers.driving(layers.driving_values(), files[:3], found, device, loose)
    except (OSError, ValueError) as error:
        return unreadable_parameters(error, logger)
    for node, values in corrected.items():
        text = ", ".join(f"{key} {value:g}" for key, value in values.items())
        logger.warning(f"{node} starts with {text}: what the parameter files say of it does not hold")
    setup["driving"] = json.dumps(about)
    nodes = components(files, arg("geometry"), data_dir, arg("mqtt_host"), arg("mqtt_port"), journal, setup,
                       corrected=corrected)
    halt = check_parameters(files, checked_nodes(nodes, module), logger) or check_setup(setup, logger)
    if halt:
        return halt
    import_dir = arg("import_dir")
    if (import_dir and data_dir and getattr(module, "OPENMOWER_IMPORT", False)
            and migrate.wanted(data_dir, device_name)):
        migrate.take(data_dir, import_dir, int(layers.parameters(files, "mowbite_map")["max_map_bytes"]), logger)
    # The arguments (os.conf, compose file), else the datum kept by hand in the file of the driver.
    given = {key: context.launch_configurations.get(key, "") for key in data_store.DATUM_KEYS}
    if data_store.valid_datum(given) is None and device:
        given = layers.parameters([device], module.DRIVER)
    datum = data_store.garden_datum(data_dir, given, logger)
    parts = module.parts(Start(arg, files, found, device, data_dir, journal, logger, datum))
    driver = []
    if parts.driver:
        # Should the container die, the driver stops the wheels after its own timeout and the blade lease runs out; a
        # driver that ends starts again at most DRIVER_RESTARTS times.
        note = os.path.join(data_dir, DRIVER_EXIT_NOTE) if data_dir else None
        driver = restarting(parts.driver, note, module.DRIVER, logger, module.DRIVER_RESTARTS,
                            delay=DRIVER_RESTART_DELAY, note_beside=True)
    return [*driver, *parts.processes, *settling(data_dir, logger),
            *container_and_planner([*parts.before, *nodes, *parts.after], data_dir, files, logger,
                                   arg("oom_score_adj"))]


# The launch arguments of a start on this platform: those of its package, then those every platform has.
def all_arguments(platform, module):
    return [*module.arguments(), *arguments(platform, module)]


# The platform of <data_dir>/platform.json, None without a file; one the image does not have is None with a warning.
def chosen_platform(data_dir, logger):
    path = os.path.join(data_dir, PLATFORM_NOTE)
    try:
        with open(path) as f:
            note = json.load(f)
    except FileNotFoundError:
        return None
    except (OSError, ValueError) as error:
        logger.error(f"Cannot read {path}, the mower is chosen anew: {error}")
        return None
    name = note.get("platform") if isinstance(note, dict) else None
    names = layers.platforms()
    if not isinstance(name, str) or name not in names:
        logger.warning(f"{path} names {name!r}, which this image does not have ({', '.join(names)}): "
                       "the mower is chosen anew")
        return None
    return name


# The stage of the choice: no platform and none chosen yet. Only the bridge and the setup program with its one step
# platform; no driver, no port opened, nothing that moves. Without data_dir no choice can be kept: PLATFORM_CONFIG.
def choice_setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    logger = launch.logging.get_logger("mowbite.launch")
    data_dir = arg("data_dir")
    if not data_dir:
        text = ("No platform: neither platform:=<name>, MOWBITE_PLATFORM nor <data_dir>/platform.json names one, and "
                "without data_dir no choice can be kept.")
        return halt_actions(data_store.Halt("PLATFORM_CONFIG", text).line("-"), logger)
    halt = prepare_data_dir(data_dir, logger)
    if halt:
        return halt
    logger.info(f"No platform chosen yet: the setup program offers {', '.join(layers.platforms())}")
    files = [arg("config"), arg("extra_config")]
    journal = journal_dir(arg("journal_dir"), data_dir, logger)
    nodes = components(files, "", data_dir, arg("mqtt_host"), arg("mqtt_port"), journal, choice=True)
    return [*container(nodes, data_dir, logger, arg("oom_score_adj")), *settling(data_dir, logger)]


# The start on this platform: its arguments, then the nodes. A name no package of the image entered halts with
# PLATFORM_CONFIG. Without a name the one of <data_dir>/platform.json, else the stage of the choice.
def start(context, platform):
    fixed = bool(platform)
    if not platform:
        data_dir = context.launch_configurations.get("data_dir") or default_data_dir()
        platform = chosen_platform(data_dir, launch.logging.get_logger("mowbite.launch")) if data_dir else None
        if not platform:
            return [DeclareLaunchArgument("extra_config", default_value=layers.STACK),
                    *shared_arguments(data_dir), OpaqueFunction(function=choice_setup)]
    try:
        module = platform_module(platform)
        declared = all_arguments(platform, module)
    except (LookupError, ValueError, OSError) as error:
        text = (f"The image has no platform '{platform}' (platform:=<name> or MOWBITE_PLATFORM), it has "
                f"{', '.join(layers.platforms()) or 'none'}: {error}.")
        return halt_actions(data_store.Halt("PLATFORM_CONFIG", text).line("-"),
                            launch.logging.get_logger("mowbite.launch"))
    return [*declared, OpaqueFunction(function=lambda context: launch_setup(context, platform, module, fixed))]
