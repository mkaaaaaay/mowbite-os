"""The firmware hold of mowbite-host over the whole stack (sim.launch.py on a private mosquitto): the OS starts with
<data_dir>/firmware-hold.json, stands without an emergency and refuses every start with FIRMWARE_LOCKED. It writes what
the new firmware has proven into firmware-proof.json: the versions, a clean link for 60 s, STOP pressed and released.
Another id begins anew. Once the file is gone the mower may drive again. The flags file of fake_tron plays STOP.

Run in a sourced workspace with mosquitto installed: launch_test /ws/src/mowbite_sim/test/test_firmware_hold.py
"""
import json
import os
import shutil
import sys
import tempfile
import time
import unittest

import launch
import launch_testing.actions
from launch.actions import TimerAction

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import TRON_SPEED as SPEED  # noqa: E402
from sim_common import (EXIT_CODES, MqttBroker, mosquitto, read_json, sim_files, sim_stack, wheel_speeds,  # noqa: E402
                        write_json)

MQTT_PORT = 18864
WORK = tempfile.mkdtemp(prefix="mowbite_firmware_hold_")
_, FLAGS, LOG, DATA = sim_files(WORK)
HOLD = os.path.join(DATA, "firmware-hold.json")
PROOF = os.path.join(DATA, "firmware-proof.json")
FIRST, SECOND = "0123456789abcdef", "fedcba9876543210"


def hold(hold_id):
    write_json(HOLD, {"id": hold_id, "board": "chassis", "to": "0.6.40", "since": int(time.time())})


# The link is judged by the rates of the Tron.
def flags(**more):
    write_json(FLAGS, {"real_rates": 1, **more})


def generate_test_description():
    os.makedirs(DATA)
    hold(FIRST)
    flags()
    return launch.LaunchDescription([mosquitto(WORK, MQTT_PORT),
                                     TimerAction(period=1.0, actions=[sim_stack(WORK, MQTT_PORT)]),
                                     launch_testing.actions.ReadyToTest()]), {}


class TestFirmwareHold(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.broker = MqttBroker("firmware_hold_test", MQTT_PORT)
        assert cls.broker.wait(lambda: cls.broker.latest("robot_state/json"), 90), "no robot_state"

    @classmethod
    def tearDownClass(cls):
        cls.broker.stop()

    def proof(self, wanted, timeout):
        """firmware-proof.json once it has every value of wanted."""
        def there():
            now = read_json(PROOF)
            return now if now and all(now.get(key) == value for key, value in wanted.items()) else None
        found = self.broker.wait(there, timeout)
        self.assertTrue(found, f"no {wanted}: {read_json(PROOF)}")
        return found

    def refusal(self):
        """The reason a start is refused with now, None when no answer came within 5 s."""
        mark = len(self.broker.msgs)
        self.broker.client.publish("action", "mower_logic:idle/start_mowing")
        refused = self.broker.wait(lambda: self.broker.events("MOWING_REFUSED", mark), 5)
        return refused[-1]["reason"] if refused else None

    def emergency(self):
        return json.loads(self.broker.latest("robot_state/json"))["emergency"]

    def test_1_nothing_starts_and_no_emergency(self):
        self.assertEqual(self.refusal(), "FIRMWARE_LOCKED")
        self.assertFalse(self.emergency())
        self.assertEqual(wheel_speeds(LOG, 0, SPEED), [])

    def test_2_the_boards_tell_their_versions(self):
        boards = {"rtk": "0.9.50", "chassis": "0.6.34", "cutter": "0.6.36"}
        self.assertTrue(self.broker.wait(lambda: boards.items() <= (read_json(PROOF) or {}).get("boards", {}).items(),
                                         30), read_json(PROOF))
        self.proof({"id": FIRST, "stop": "free"}, 10)

    def test_3_stop_and_the_link(self):
        flags(stop=1)
        self.proof({"id": FIRST, "stop": "pressed"}, 10)
        self.assertTrue(self.broker.wait(self.emergency, 5), "STOP makes no emergency under the hold")
        flags(stop=0)
        self.proof({"id": FIRST, "stop": "released"}, 10)
        # The hold leaves the emergency and its reset alone.
        self.broker.rpc("emergency.reset", rid="reset")
        self.assertTrue(self.broker.wait(lambda: not self.emergency(), 5), "the emergency stays")
        found = self.proof({"id": FIRST, "link": True}, 90)
        self.assertEqual((found["stop"], found["link_fault"]), ("released", None), found)
        # Proven is not open: that is up to the host.
        self.assertTrue(os.path.exists(HOLD))
        self.assertEqual(wheel_speeds(LOG, 0, SPEED), [])

    def test_4_another_id_begins_anew(self):
        hold(SECOND)
        found = self.proof({"id": SECOND, "link": False}, 10)
        self.assertIn(found["stop"], ("waiting", "free"), found)

    def test_5_without_the_file_it_is_over(self):
        os.remove(HOLD)
        found = self.proof({"id": None}, 10)
        self.assertTrue(found["boards"].get("chassis"), found)
        # What refuses now is that there is no map.
        self.assertTrue(self.broker.wait(lambda: self.refusal() not in (None, "FIRMWARE_LOCKED"), 20), self.refusal())


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_processes_exit_cleanly(self, proc_info):
        shutil.rmtree(WORK, ignore_errors=True)
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=EXIT_CODES)
