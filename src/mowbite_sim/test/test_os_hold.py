"""A hold of an update across a restart of the whole stack (sim.launch.py on a private mosquitto): the OS starts with
<data_dir>/hold.json from before, the logic holds for what is left of it and mirrors it on mowbite/hold, nothing
starts; system.hold 0 of its owner lets go and removes the file. The stop at the end leaves a clean os-session.json.

Run in a sourced workspace with mosquitto installed: launch_test /ws/src/mowbite_sim/test/test_os_hold.py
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
from sim_common import EXIT_CODES, MqttBroker, mosquitto, sim_files, sim_stack, wheel_speeds  # noqa: E402

MQTT_PORT = 18843
WORK = tempfile.mkdtemp(prefix="mowbite_os_hold_")
_, _, LOG, DATA = sim_files(WORK)
HOLD = os.path.join(DATA, "hold.json")
UNTIL = int(time.time()) + 600


def generate_test_description():
    os.makedirs(DATA)
    # Left by an update that stopped half way: set five minutes ago for fifteen.
    with open(HOLD, "w") as f:
        json.dump({"until": UNTIL, "set_at": UNTIL - 900, "owner": "host"}, f)
    return launch.LaunchDescription([mosquitto(WORK, MQTT_PORT),
                                     TimerAction(period=1.0, actions=[sim_stack(WORK, MQTT_PORT)]),
                                     launch_testing.actions.ReadyToTest()]), {}


class TestOsHold(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.broker = MqttBroker("os_hold_test", MQTT_PORT)
        assert cls.broker.wait(lambda: cls.broker.latest("robot_state/json"), 90), "no robot_state"

    @classmethod
    def tearDownClass(cls):
        cls.broker.stop()

    def test_1_the_hold_from_before_stands(self):
        mirrored = self.broker.wait(lambda: self.broker.latest("mowbite/hold"), 40)
        self.assertTrue(mirrored, "no mowbite/hold")
        self.assertEqual(json.loads(mirrored), {"until": UNTIL})
        self.assertTrue(os.path.exists(HOLD))

    def test_2_nothing_starts(self):
        mark = len(self.broker.msgs)
        self.broker.client.publish("action", "mower_logic:idle/start_mowing")
        refused = self.broker.wait(lambda: self.broker.events("MOWING_REFUSED", mark), 5)
        self.assertTrue(refused, "no MOWING_REFUSED")
        self.assertEqual(refused[-1]["reason"], "HOLD")
        self.assertEqual(refused[-1]["until"], UNTIL)
        r = self.broker.rpc("params.set", {"params": {"/mower_logic/gps_wait_time": 20}}, "params")
        self.assertEqual(r["error"]["code"], -32004)
        self.assertEqual(r["error"]["data"], {"reason": "HOLD", "until": UNTIL})
        self.assertEqual(wheel_speeds(LOG, 0, SPEED), [])

    def test_3_zero_lets_go_and_removes_the_file(self):
        mark = len(self.broker.msgs)
        # The hold from before the start still belongs to its owner.
        r = self.broker.rpc("system.hold", {"seconds": 0}, "off_by_another")
        self.assertEqual((r["result"]["hold_until"], r["result"]["owner"]), (UNTIL, "host"), r)
        self.assertTrue(os.path.exists(HOLD))
        r = self.broker.rpc("system.hold", {"seconds": 0, "owner": "host"}, "off")
        self.assertEqual(r["result"]["hold_until"], 0, r)
        self.assertFalse(os.path.exists(HOLD))
        cleared = self.broker.wait(
            lambda: any(top == "mowbite/hold" and p == b"" for top, p in self.broker.msgs[mark:]), 5)
        self.assertTrue(cleared, "mowbite/hold not emptied")
        r = self.broker.rpc("params.set", {"params": {"/mower_logic/gps_wait_time": 20}}, "params_after")
        self.assertIn("result", r, r)

    def test_4_a_hold_written_into_the_file_meanwhile_goes_on(self):
        # The host writes it for the driver where MowBite OS did not answer in time.
        mark = len(self.broker.msgs)
        r = self.broker.rpc("system.hold", {"seconds": 6, "owner": "host"}, "short")
        ended = r["result"]["hold_until"]
        self.assertGreater(ended, 0, r)
        until = int(time.time()) + 900
        with open(HOLD + ".new", "w") as f:
            json.dump({"until": until, "set_at": until - 900, "owner": "host"}, f)
        os.replace(HOLD + ".new", HOLD)
        mirrored = self.broker.wait(lambda: any(
            top == "mowbite/hold" and p and json.loads(p) == {"until": until}
            for top, p in self.broker.msgs[mark:]), 15)
        self.assertTrue(mirrored, "the hold of the file does not stand")
        self.assertTrue(os.path.exists(HOLD))
        # No gap between the two.
        self.assertFalse(any(top == "mowbite/hold" and p == b"" for top, p in self.broker.msgs[mark:]))
        r = self.broker.rpc("system.hold", {"seconds": 0, "owner": "host"}, "off_again")
        self.assertEqual(r["result"]["hold_until"], 0, r)
        self.assertFalse(os.path.exists(HOLD))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_processes_exit_cleanly(self, proc_info):
        # The logic stopped on its own: the next start finds a clean session and holds nothing. fake_tron writes its
        # state into WORK until the end, so WORK goes only now.
        try:
            with open(os.path.join(DATA, "os-session.json")) as f:
                session = json.load(f)
            self.assertEqual((session["state"], session["clean"]), ("IDLE", True), session)
            self.assertFalse(os.path.exists(os.path.join(DATA, "restart-hold.json")))
        finally:
            shutil.rmtree(WORK, ignore_errors=True)
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=EXIT_CODES)
