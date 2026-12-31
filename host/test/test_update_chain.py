"""Tests of update.start_all (update_chain.py): the order, the way over the restarts and how it ends, on the stand-ins of
test_base_update.py.

  python3 -I host/test/test_update_chain.py
"""
import os
import sys
import time
import unittest

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), ".."))
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from mowbite_host import compat, files, update_chain  # noqa: E402
from test_base_update import B1, BaseBase  # noqa: E402
from test_kernel_update import K12  # noqa: E402
from test_updater import B, C  # noqa: E402


class ChainTest(BaseBase):
    def chain(self):
        return self.updater.status()["chain"]

    def states(self):
        return [(part["id"], part["state"], part["reason"]) for part in self.chain()["parts"]]

    # The main loop, with a restart of the mower whenever one was asked for, until done() or the chain ended.
    def goes_on(self, done=lambda: False):
        end, reboots = time.time() + 20, self.tron.reboots
        while time.time() < end and self.updater.chain_runs() and not done():
            self.updater.kernel_due()
            self.updater.base_due()
            self.updater.chain_due()
            if self.tron.reboots != reboots:
                self.updater.join()
                reboots = self.tron.reboots
                self.restart()
                self.updater.check(fetch=True)
            time.sleep(0.01)
        self.assertTrue(done() or not self.updater.chain_runs(), self.chain())

    def all_there(self):
        self.bundle(B, api=compat.BASE_API)
        self.base_package()
        self.package(K12)
        self.updater.check(fetch=True)

    def test_everything_goes_in_over_two_restarts_without_an_app(self):
        self.all_there()
        self.updater.start_chain(confirm=True)
        self.assertEqual(self.states(), [("os", "waiting", None), ("base", "waiting", None), ("kernel", "waiting", None)])
        self.goes_on()
        self.assertEqual(self.states(),
                         [("os", "installed", None), ("base", "installed", None), ("kernel", "installed", None)])
        self.assertEqual((self.chain()["running"], self.chain()["reason"]), (False, None))
        self.assertEqual((self.tron.reboots, self.tron.system, self.tron.running), (2, B1, K12))
        self.assertEqual(files.link_target(self.paths.os.current), B)
        self.assertFalse(self.held())
        # Told anew it begins nothing.
        self.updater.chain_due()
        self.refused(lambda: self.updater.start_chain(confirm=True), "NO_NEWER")

    def test_only_with_confirm_and_one_at_a_time(self):
        self.refused(lambda: self.updater.start_chain(confirm=True), "NO_NEWER")
        self.all_there()
        self.refused(self.updater.start_chain, "KERNEL_CONFIRM_NEEDED")
        self.assertIsNone(self.chain())
        self.updater.start_chain(confirm=True)
        self.refused(lambda: self.updater.start_chain(confirm=True), "BUSY")

    def test_a_kernel_the_mower_does_not_take_holds_up_nothing(self):
        self.all_there()
        self.tron.refuse["stage"] = "NOT_APPROVED"
        self.updater.start_chain(confirm=True)
        self.goes_on()
        self.assertEqual(self.states(), [("os", "installed", None), ("base", "installed", None),
                                         ("kernel", "refused", "KERNEL_NOT_APPROVED")])
        self.assertIsNone(self.chain()["reason"])

    def test_a_base_system_that_falls_back_does_not_keep_the_kernel_out(self):
        self.base_package()
        self.package(K12)
        self.updater.check(fetch=True)
        self.updater.start_chain(confirm=True)
        self.goes_on(lambda: self.tron.reboots == 1)
        self.updater.join()
        # It does not come up: the starter takes the one before.
        self.tron.restart()
        self.restart()
        self.updater.check(fetch=True)
        self.goes_on()
        self.assertEqual(self.states(), [("base", "rolled_back", "BASE_FELL_BACK"), ("kernel", "installed", None)])

    def test_a_gate_that_stays_closed_ends_it(self):
        self.all_there()
        self.power = (10.0, True)
        self.updater.start_chain(confirm=True)
        self.goes_on()
        self.assertEqual(self.states(), [("os", "installed", None), ("base", "refused", "BATTERY_LOW"),
                                         ("kernel", "waiting", None)])
        self.assertEqual((self.chain()["running"], self.chain()["reason"]), (False, "BATTERY_LOW"))
        self.assertEqual(self.tron.reboots, 0)
        # Charged again the rest goes in.
        self.power = (80.0, True)
        self.updater.start_chain(confirm=True)
        self.goes_on()
        self.assertEqual(self.states(), [("base", "installed", None), ("kernel", "installed", None)])

    def test_an_abort_ends_the_whole(self):
        self.all_there()
        self.updater.start_chain(confirm=True)
        # Between two parts nothing runs, and still there is something to end.
        self.updater.abort()
        self.assertEqual((self.chain()["running"], self.chain()["reason"]), (False, "ABORTED"))
        self.updater.chain_due()
        self.assertFalse(self.updater.busy())
        self.refused(self.updater.abort, "NOT_UPDATING")
        self.power = (10.0, True)
        self.updater.gate_wait = 30
        self.updater.start_chain(confirm=True)
        self.goes_on(lambda: self.updater.status()["reason"] == "BATTERY_LOW")
        self.assertEqual(self.updater.status()["component"], "base")
        self.updater.abort()
        self.goes_on()
        self.assertEqual(self.states()[1:], [("base", "aborted", None), ("kernel", "waiting", None)])
        self.assertEqual(self.chain()["reason"], "ABORTED")
        self.assertEqual(self.tron.reboots, 0)

    def cut_off(self):
        self.updater.state["chain"]["parts"][0].update(state="running", tries=1)
        self.updater._save()
        self.updater = self.host()
        self.updater.check(fetch=True)

    def test_a_part_cut_off_before_its_switch_begins_again_once(self):
        self.base_package()
        self.updater.check(fetch=True)
        self.updater.start_chain(confirm=True)
        self.cut_off()
        self.goes_on()
        self.assertEqual(self.states(), [("base", "installed", None)])
        self.setUp()
        self.base_package()
        self.updater.check(fetch=True)
        self.updater.start_chain(confirm=True)
        self.updater.state["chain"]["parts"][0].update(state="running", tries=2)
        self.updater.chain_due()
        self.updater.chain_due()
        self.assertEqual((self.states(), self.chain()["running"]), ([("base", "failed", "INTERRUPTED")], False))

    def test_a_mower_switched_on_days_later_installs_nothing(self):
        self.all_there()
        self.updater.start_chain(confirm=True)
        self.updater.clock_ok = lambda: True
        self.updater.state["chain"]["step_t"] -= update_chain.FORGET + 60
        self.updater.chain_due()
        self.assertEqual((self.chain()["running"], self.chain()["reason"]), (False, "INTERRUPTED"))
        self.assertFalse(self.updater.busy())

    def test_an_os_that_needs_the_new_base_system_goes_in_after_it(self):
        self.all_there()
        real = self.updater._chain_available

        def available(component):
            shown = real(component)
            if component == "os" and shown and self.tron.system is None:
                shown["blocked"] = {"reason": "BASE_TOO_OLD", "t": None}
            return shown
        self.updater._chain_available = available
        self.updater.start_chain(confirm=True)
        self.goes_on()
        self.assertEqual([state for _, state, _ in self.states()], ["installed"] * 3)

    def test_a_blocked_revision_is_no_part(self):
        self.all_there()
        self.updater._block("base", B1, "BASE_FELL_BACK", "rolled_back")
        self.updater.start_chain(confirm=True)
        self.assertEqual([part["id"] for part in self.chain()["parts"]], ["os", "kernel"])

    def test_the_automatic_waits_for_it(self):
        self.bundle(C, api=compat.BASE_API)
        self.updater.check(fetch=True)
        self.updater.start_chain(confirm=True)
        self.updater.set_auto(True, "00:00", "23:59")
        self.updater.clock_ok = lambda: True
        self.updater.tick()
        self.assertFalse(self.updater.busy())

    def test_whether_something_is_left_is_known_after_a_search(self):
        self.assertIsNone(self.updater.updates_open())
        self.updater.state["origin"]["last"] = {"result": "ok"}
        self.assertIs(self.updater.updates_open(), False)
        self.all_there()
        self.assertIs(self.updater.updates_open(), True)
        for component, revision in (("os", B), ("base", B1), ("kernel", K12)):
            self.updater._block(component, revision, "UNHEALTHY", "rolled_back")
        self.assertIs(self.updater.updates_open(), False)


if __name__ == "__main__":
    unittest.main()
