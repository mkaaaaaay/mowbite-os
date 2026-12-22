"""The orders of mowbite_logic on hw/blade while the driver, played by the test, refuses one of them and takes the
others, sent before or after it: the logic gives the blade up, and an off follows at once, not only the end of the
lease.

Run in a sourced workspace: launch_test /ws/src/mowbite_sim/test/test_blade_orders.py
"""
import os
import sys
import time
import unittest

import launch
import launch_testing.actions
import rclpy
from launch_ros.actions import Node
from mowbite_msgs.msg import HardwareCapabilities, HardwareStatus, MqttPublish, RobotPose, RpcError, RpcRequest
from mowbite_msgs.msg import RpcResponse
from mowbite_msgs.srv import SetBlade

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import LATCHED, SimProbe, TestShutdown, layers, wait_until  # noqa: E402,F401

# The dimensions of the platform, which the logic needs to start.
GEOMETRY = layers.geometry("tron")
# s the driver takes to refuse a first order; the logic sends the next ones meanwhile.
REFUSAL = 0.35


def generate_test_description():
    logic = Node(package="mowbite_logic", executable="mowbite_logic_node", output="screen",
                 parameters=[GEOMETRY, {"mow_with_blade": True, "manual_mowing": True}])
    return launch.LaunchDescription([logic, launch_testing.actions.ReadyToTest()]), {}


class Driver(SimProbe):
    """hw/status and hw/capabilities of a mower whose blade may turn, and its hw/blade: one order after the other."""

    def __init__(self):
        super().__init__("blade_orders_driver")
        # Which on of a run is refused, and the orders of the run: time and on, None for the refused one.
        self.refuse = 1
        self.orders = []
        self.hw_pub = self.node.create_publisher(HardwareStatus, "hw/status", 10)
        self.pose_pub = self.node.create_publisher(RobotPose, "localization/pose", 10)
        self.caps_pub = self.node.create_publisher(HardwareCapabilities, "hw/capabilities", LATCHED)
        self.rpc_pub = self.node.create_publisher(RpcRequest, "bridge/rpc/request", 10)
        self.node.create_subscription(MqttPublish, "bridge/publish", self._publish, 100)
        self.node.create_subscription(RpcResponse, "bridge/rpc/response", self._response, 10)
        self.node.create_subscription(RpcError, "bridge/rpc/error", self._error, 10)
        self.node.create_service(SetBlade, "hw/blade", self._blade)
        self.caps_pub.publish(HardwareCapabilities(platform="test", safety_measurement_date="test", blade_allowed=True,
                                                   blade_lease_max_s=2.0, max_linear_speed=0.5))
        self.start()
        self.spawn(self._keepalive)

    def _blade(self, request, response):
        refused = request.on and len(self.orders) + 1 == self.refuse
        if refused and not self.orders:
            time.sleep(REFUSAL)
        with self.lock:
            self.orders.append((time.monotonic(), None if refused else request.on))
        response.success = not refused
        response.message = "refused by the test" if refused else ""
        return response


class TestBladeOrders(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.driver = Driver()

    @classmethod
    def tearDownClass(cls):
        cls.driver.stop()
        rclpy.shutdown()

    def command(self, method, timeout):
        """Asks until the logic takes it."""
        def taken():
            answer = self.driver.rpc(method, {"client": "app"}, timeout=2)
            return answer is not None and "result" in answer
        self.assertTrue(wait_until(taken, timeout), self.driver.answers)

    def off_after(self, refuse):
        """The orders of a run whose on number refuse is refused, with the time after that."""
        with self.driver.lock:
            self.driver.refuse, self.driver.orders = refuse, []
            since = len(self.driver.events)
        self.command("manual_mowing.blade_on", 10)
        self.assertTrue(self.driver.event(since, "MANUAL_BLADE_OFF", 5, reason="REFUSED"), self.driver.events)
        time.sleep(0.8)
        with self.driver.lock:
            orders = list(self.driver.orders)
        refused = next(t for t, on in orders if on is None)
        orders = [(round(t - refused, 2), on) for t, on in orders]
        self.assertTrue(any(on for _, on in orders), f"no other order came: {orders}")
        self.assertIs(orders[-1][1], False, orders)
        # Well before the lease of the last on ends (1.0 s).
        self.assertLess(orders[-1][0], 0.5, orders)

    def test_1_later_orders_were_taken(self):
        self.command("manual_mowing.start", 20)
        self.off_after(1)

    def test_2_an_earlier_order_was_taken(self):
        self.off_after(2)
