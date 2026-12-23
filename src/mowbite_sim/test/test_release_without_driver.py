"""A release while the driver of the platform is missing: mowbite_safety alone, held after an unexpected restart, and
the test as the driver that comes later. Without the driver the release is refused with DRIVER_MISSING; the logic takes its
file of the lock away all the same. The safety node keeps the emergency and latches it at the driver as soon as that is
there: nobody may find the mower released by itself. A second release then ends it.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_release_without_driver.py
"""
import os
import shutil
import sys
import tempfile
import time
import unittest

import launch
import launch_testing.actions
import rclpy
from launch_ros.actions import Node
from mowbite_msgs.msg import HardwareStatus, SafetyStatus
from mowbite_msgs.srv import SetEmergency
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import SimProbe, TestShutdown, layers, write_json  # noqa: E402,F401

DATA = tempfile.mkdtemp(prefix="mowbite_release_")
HOLD = os.path.join(DATA, "restart-hold.json")
RESTART = HardwareStatus.REASON_UNEXPECTED_RESTART
write_json(HOLD, {})


def generate_test_description():
    safety = Node(package="mowbite_safety", executable="mowbite_safety_node", output="screen",
                  parameters=[layers.geometry("tron"), {"data_dir": DATA}])
    return launch.LaunchDescription([safety, launch_testing.actions.ReadyToTest()]), {}


class Probe(SimProbe):
    def __init__(self):
        super().__init__("release_probe")
        self.safety = None
        # The driver: hw/status and hw/emergency from driver() on; what it was asked for as (latch, bits).
        self.reason = 0
        self.asked = []
        self.status_pub = None
        self.node.create_subscription(SafetyStatus, "safety/status", self._set("safety"), 10)
        self.imu_pub = self.node.create_publisher(Imu, "imu/data", qos_profile_sensor_data)
        self.release_client = self.node.create_client(SetEmergency, "safety/release_emergency")
        self.node.create_timer(0.02, self._level)
        self.start()

    def _level(self):
        msg = Imu()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.orientation_covariance[0] = -1.0
        msg.linear_acceleration.z = 9.81
        self.imu_pub.publish(msg)
        if self.status_pub:
            status = HardwareStatus()
            status.stamp = msg.header.stamp
            status.telemetry_ok = True
            status.emergency_reason = self.reason
            status.emergency = self.reason != 0
            self.status_pub.publish(status)

    def driver(self):
        self.node.create_service(SetEmergency, "hw/emergency", self._emergency)
        self.status_pub = self.node.create_publisher(HardwareStatus, "hw/status", 10)

    def _emergency(self, req, res):
        self.asked.append((req.latch, req.bits))
        self.reason = HardwareStatus.REASON_LATCH | req.bits if req.latch else 0
        res.success = True
        return res

    def release(self):
        return self.call(self.release_client, SetEmergency.Request(latch=False, reason="test"))


class TestReleaseWithoutDriver(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.probe = Probe()

    @classmethod
    def tearDownClass(cls):
        cls.probe.stop()
        rclpy.shutdown()
        shutil.rmtree(DATA, ignore_errors=True)

    def test_1_refused_without_the_driver_and_the_emergency_stays(self):
        p = self.probe
        self.assertTrue(p.wait(lambda: p.safety and p.safety.latched & RESTART, 15), p.safety)
        answer = p.release()
        self.assertEqual((answer.success, answer.code), (False, "DRIVER_MISSING"), answer)
        # As the logic does with the release of the user.
        os.remove(HOLD)
        time.sleep(2.0)
        self.assertTrue(p.safety.latched & RESTART, p.safety)

    def test_2_the_driver_that_comes_is_latched_and_a_second_release_ends_it(self):
        p = self.probe
        p.driver()
        self.assertTrue(p.wait(lambda: p.reason & RESTART, 10), p.asked)
        time.sleep(3.0)
        self.assertTrue(p.reason & RESTART, p.asked)
        self.assertTrue(all(latch for latch, _ in p.asked), p.asked)
        answer = p.release()
        self.assertTrue(answer.success, answer)
        self.assertTrue(p.wait(lambda: p.safety.latched == 0 and p.reason == 0, 5), (p.safety, p.asked))
        time.sleep(1.5)
        self.assertEqual((p.safety.latched, p.reason), (0, 0), p.asked)
