"""The YardForce NX60i (OpenMower v2 carrier, xCore board on Ethernet) for mowbite.launch.py: xcore_driver in a process
of its own, so that a crash of any other node leaves its watchdogs running (G25); it passes IMU and GNSS of the board
on. mowbite_sound plays through the speaker of the board (hw/sound of the driver). A driver that ends outside the
shutdown starts again at most DRIVER_RESTARTS times, each new one latched from its first frame (start_latched): a new
driver would otherwise take the board without a latch (M4).
"""
import os
import sys

from launch.actions import DeclareLaunchArgument
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare

sys.path.insert(0, os.path.join(FindPackageShare("xcore_driver").find("xcore_driver"), "launch"))
import logic_params  # noqa: E402

# Beside its driver and the nodes of the stack.
NODES = ("mowbite_sound",)
DRIVER = "xcore_driver"
DRIVER_RESTARTS = 3
# What setup.platforms tells of this mower, by language.
ABOUT = {
    "de": {"name": "YardForce NX60i (OpenMower v2)",
           "text": "YardForce-Mäher mit der Platine xCore von OpenMower v2.",
           "board": "xCore über Ethernet: MowBite OS sucht sie im Netz und spricht sie erst an, wenn sie sich meldet."},
    "en": {"name": "YardForce NX60i (OpenMower v2)",
           "text": "YardForce mower with the xCore board of OpenMower v2.",
           "board": "xCore on Ethernet: MowBite OS looks for it on the network and talks to it only once it answers."},
}
# A mower that ran OpenMower: its map and values come over on the first start (mowbite_bringup migrate.py).
OPENMOWER_IMPORT = True


def arguments():
    return [
        DeclareLaunchArgument("driver_params", default_value=PathJoinSubstitution(
            [FindPackageShare("xcore_driver"), "config", "nx60i.yaml"])),
        # MOWBITE_DATUM_* of the compose file, taken into datum.json of data_dir once while there is none there.
        DeclareLaunchArgument("datum_lat", default_value=""),
        DeclareLaunchArgument("datum_long", default_value=""),
        DeclareLaunchArgument("datum_height", default_value=""),
        # The network of the board; empty: the files of the driver.
        DeclareLaunchArgument("interface", default_value=""),
        DeclareLaunchArgument("bind_ip", default_value=""),
        DeclareLaunchArgument("announcement_port", default_value=""),
    ]


def parts(start):
    arg = start.arg
    # The driver's file, then what the setup program found for this mower (the table of its inputs) and its file kept
    # by hand in data_dir (ticks_per_meter, wheel_distance, the values of the safety measurement), if there
    # are any, then what is given here: the battery voltages of the logic and the arguments.
    driver_files = [arg("driver_params")] + [path for path in (start.setup_file, start.device) if path]
    overrides = {**start.process_values(DRIVER, driver_files), "hold_file": start.hold_file,
                 **logic_params.battery_voltages(start.parameters("mowbite_logic"))}
    overrides.update(start.datum)
    for name in ("interface", "bind_ip"):
        if arg(name):
            overrides[name] = arg(name)
    if arg("announcement_port"):
        overrides["announcement_port"] = int(arg("announcement_port"))

    def driver(restart):
        return Node(package="xcore_driver", executable="xcore_driver_node", name=DRIVER, namespace="/",
                    parameters=[*driver_files, {**overrides, "start_latched": restart > 0}], output="screen")

    # The speaker of the board, where its owner connected one; output in the files.
    sound = ComposableNode(
        package="mowbite_sound", plugin="mowbite_sound::SoundNode", name="mowbite_sound",
        parameters=[*start.files, {"data_dir": start.data_dir}])
    return start.Parts(driver=driver, after=[sound])
