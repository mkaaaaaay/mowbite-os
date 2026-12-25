"""Tests of firmware updates of the boards over the app (firmware_update.py, firmware_hold.py) against a stand-in for
mcu_flash.py: the gate, the hold before the first byte, what ends it and which OS may run under it.

  python3 -I host/test/test_firmware_update.py
"""
import json
import os
import sys
import time
import unittest
from unittest import mock

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), ".."))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "boot"))
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from mowbite_host import Refused, auth, compat, files, firmware_hold, firmware_update, os_state, probe  # noqa: E402
from mowbite_host import service  # noqa: E402
from test_kernel_update import KernelBase  # noqa: E402
from test_service import Published  # noqa: E402
from test_updater import A, B, C  # noqa: E402

OLD, NEW = "0.6.34", "0.6.40"
API = compat.FIRMWARE_API


class FakeBoards:
    """mcu_flash.py, systemd-run and the boards behind them. next: how the next flash ends: done, silent (the board
    takes the firmware and tells nothing), cut, failed (the board is whole), none (the unit does not start)."""

    def __init__(self, tron, test):
        self.tron, self.test = tron, test
        self.versions = {"rtk": "0.9.50", "chassis": OLD, "cutter": "0.6.36"}
        self.offers = [{"board": "chassis", "series": None, "version": NEW, "size": 1, "found": True},
                       {"board": "cutter", "series": None, "version": "0.6.41", "size": 1, "found": True}]
        self.state = {"state": "idle", "board": None, "from": None, "to": None, "phase": None, "done": None,
                      "total": None, "round": None, "error": None, "message": None, "intact": True, "seconds": None,
                      "run": 0, "unsure": False, "half": None}
        # What settle hears: a silent board, None for none; "port" when it is refused. Whether the OS ran meanwhile.
        self.silent, self.at_settle = None, []
        self.next = "done"
        # How many answers of status fail, and whether the unit runs meanwhile.
        self.mute, self.unit = 0, False
        self.flashed = []
        # What stood when the unit began: the hold and whether the OS ran.
        self.at_begin = None

    def __call__(self, argv, **kwargs):
        if argv[0] == "systemd-run":
            return self.begin(argv[-1])
        if argv[:2] == ["systemctl", "is-active"]:
            return 0 if self.unit else 3, "", ""
        if argv[-1] == "status" and self.mute:
            self.mute -= 1
            return 1, "", "busy"
        if argv[-1] == "settle":
            self.at_settle.append(self.test.fake.running)
            if self.silent == "port":
                return 1, json.dumps({"error": "PORT_BUSY", "message": "in use"}) + "\n", ""
            if self.silent is None:
                self.state.update(state="idle", board=None, intact=True, unsure=False)
            return 0, json.dumps({"intact": self.silent is None, "silent": self.silent}) + "\n", ""
        if self.test.paths.mcu_flash in argv:
            answer = {"scan": {"boards": self.offers}, "status": self.state}[argv[-1]]
            return 0, "a line before\n" + json.dumps(answer) + "\n", ""
        return self.tron(argv, **kwargs)

    def begin(self, board):
        test = self.test
        self.at_begin = (files.read_json(test.paths.firmware_hold), test.fake.running)
        if self.next == "none":
            return 1, "", "no bus"
        self.flashed.append(board)
        if self.state["half"] not in (None, board):
            self.state.update(state="failed", board=board, error="HALF_WRITTEN", run=self.state["run"] + 1)
            return 0, "", ""
        self.flash(board, self.next, self.at_begin[0]["to"])
        return 0, "", ""

    def flash(self, board, how, to=None):
        to = to or next(one["version"] for one in self.offers if one["board"] == board)
        self.state.update(board=board, to=to, run=self.state["run"] + 1, error=None, message=None)
        self.state["from"] = self.versions[board]
        if how == "done":
            self.versions[board] = to
            self.state.update(state="done", intact=True, unsure=False, half=None)
        elif how == "silent":
            self.versions[board] = None
            self.state.update(state="failed", intact=False, unsure=False, half=board, error="NO_VERSION")
        elif how == "cut":
            self.versions[board] = None
            self.state.update(state="cut", intact=False, unsure=False, half=board)
        elif how == "failed":
            self.state.update(state="failed", error="NO_ANSWER")
        elif how == "others":
            self.versions[board] = to
            self.state.update(state="done", intact=False, unsure=True, half=None,
                              message="cutter does not tell its version")
        self.test.write(self.test.paths.mcu_state, json.dumps(self.state))
        os.utime(self.test.paths.mcu_state, ns=(self.state["run"], self.state["run"]))


class FirmwareBase(KernelBase):
    def setUp(self):
        self.kept = (firmware_update.FOLLOW_EVERY, firmware_update.BEGIN_WAIT, firmware_update.START_WAIT,
                     firmware_update.TEST_WAIT)
        firmware_update.FOLLOW_EVERY, firmware_update.BEGIN_WAIT = 0.01, 0.05
        super().setUp()
        self.os_api(API)
        self.os_drives(f'["{OLD}", "{NEW}"]')
        self.seed_knows = os.path.join(self.paths.host_seed, "mowbite_host", "firmware_hold.py")
        os.makedirs(os.path.dirname(self.seed_knows), exist_ok=True)
        self.write(self.seed_knows, "")
        self.heard = True
        self.boards = FakeBoards(self.tron, self)
        self.updater = self.host()
        self.prove(None)

    def tearDown(self):
        (firmware_update.FOLLOW_EVERY, firmware_update.BEGIN_WAIT, firmware_update.START_WAIT,
         firmware_update.TEST_WAIT) = self.kept
        super().tearDown()

    # The firmware of the chassis board the driver of the OS lists.
    def os_drives(self, chassis):
        path = os.path.join(self.paths.os.of(A), firmware_update.PLATFORM_PATH)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        self.write(path, f'    cutter_firmware: ["0.6.36", "0.6.41"]\n    chassis_firmware: {chassis}\n')

    def host(self):
        tool = super().host()
        tool.run = getattr(self, "boards", self.tron)
        tool.boards_heard = lambda: self.heard
        return tool

    # firmware-proof.json as the OS writes it for the hold with this id (that of the one that stands: "now").
    def prove(self, hold_id="now", stop="released", link=True, positions=True, source="listed", **versions):
        if hold_id == "now":
            hold_id = firmware_hold.read(self.paths)["id"]
        self.write(self.paths.firmware_proof, json.dumps(
            {"id": hold_id, "boards": {"bms": None, **self.boards.versions, **versions}, "source": source, "stop": stop,
             "link": link, "link_fault": None, "positions": positions}))

    def flash(self, board="chassis", how="done"):
        self.boards.next = how
        self.updater.update_firmware(board, True)
        self.updater._worker.join()

    def due(self, tool=None):
        tool = tool or self.updater
        tool.firmware_due()
        if tool._worker is not None:
            tool._worker.join()
        return tool.firmware()

    def refused(self, reason, call, *args, **kwargs):
        with self.assertRaises(Refused) as caught:
            call(*args, **kwargs)
        self.assertEqual(caught.exception.reason, reason, caught.exception)

    def held(self):
        return os.path.lexists(self.paths.firmware_hold)

    def types(self):
        return [event["type"] for event in self.events]


class FlashTest(FirmwareBase):
    def test_the_whole_way(self):
        self.assertEqual(self.updater.firmware()["boards"], [
            {"board": "rtk", "running": "0.9.50", "offered": None, "missing": False},
            {"board": "chassis", "running": OLD, "offered": NEW, "missing": False},
            {"board": "cutter", "running": "0.6.36", "offered": "0.6.41", "missing": False}])
        self.flash()
        hold, ran = self.boards.at_begin
        self.assertEqual((hold["board"], hold["to"], ran), ("chassis", NEW, False))
        self.assertTrue(self.held())
        self.assertTrue(self.fake.running)
        # The hold of the update went with the stop, the one of the firmware got a new id for the new firmware.
        self.assertFalse(os.path.exists(self.paths.hold))
        self.assertNotEqual(firmware_hold.read(self.paths)["id"], hold["id"])
        shown = self.due()
        self.assertEqual(shown["job"]["phase"], "starting")
        self.assertEqual(shown["locked"], {"board": "chassis", "reason": None})
        self.prove(stop="free", link=False)
        self.assertEqual(self.due()["job"]["phase"], "stop_test")
        self.prove(link=False)
        self.assertEqual(self.due()["job"]["phase"], "check")
        self.assertTrue(self.held())
        self.prove()
        shown = self.due()
        self.assertFalse(self.held())
        self.assertIsNone(shown["job"])
        self.assertIsNone(shown["locked"])
        self.assertEqual({k: shown["last"][k] for k in ("board", "from", "to", "result")},
                         {"board": "chassis", "from": OLD, "to": NEW, "result": "done"})
        self.assertEqual(self.types(), ["FIRMWARE_UPDATED"])
        self.assertFalse(os.path.exists(self.paths.firmware_pending))

    def test_a_proof_of_another_id_counts_nothing(self):
        self.flash()
        before = self.boards.at_begin[0]["id"]
        for other in (before, None, "0123456789abcdef"):
            self.prove(other)
            self.due()
            self.assertTrue(self.held(), other)

    def test_the_other_boards_stay_as_they_were(self):
        self.flash()
        self.prove(cutter="0.6.30")
        shown = self.due()
        self.assertTrue(self.held())
        self.assertEqual((shown["last"]["result"], shown["last"]["reason"]), ("failed", "WRITE_FAILED"))

    def test_a_board_that_told_its_version_before_has_to_tell_it_again(self):
        self.flash()
        told = {board: version for board, version in self.boards.versions.items() if board != "rtk"}
        proof = json.dumps({"id": firmware_hold.read(self.paths)["id"], "boards": told, "source": "listed",
                            "stop": "released", "link": True, "link_fault": None, "positions": True})
        self.write(self.paths.firmware_proof, proof)
        self.updater.firmware_due()
        self.assertTrue(self.held())
        self.assertEqual(self.updater.firmware()["job"]["phase"], "starting")
        self.prove()
        self.updater.firmware_due()
        self.assertFalse(self.held())

    def test_each_part_of_the_proof_is_needed(self):
        self.flash()
        for lack in ({"link": False}, {"stop": "pressed"}, {"source": "none"}, {"source": ""}, {"cutter": None},
                     {"rtk": None}):
            self.prove(**lack)
            self.due()
            self.assertTrue(self.held(), lack)
        self.prove(positions=False)
        self.due()
        self.assertFalse(self.held())

    def test_rtk_needs_positions_and_no_stop(self):
        self.boards.offers.append({"board": "rtk", "series": "0.9", "version": "0.9.57", "size": 1, "found": True})
        self.flash("rtk")
        self.prove(stop="waiting", positions=False)
        self.due()
        self.assertTrue(self.held())
        self.prove(stop="waiting")
        self.due()
        self.assertFalse(self.held())

    def test_a_flash_that_leaves_the_boards_whole_opens_its_own_hold(self):
        for how in ("failed", "none"):
            self.flash(how=how)
            self.assertFalse(self.held(), how)
            self.assertTrue(self.fake.running)
            self.assertEqual(self.updater.firmware()["last"]["result"], "failed")
        self.assertEqual(self.types(), ["FIRMWARE_FAILED"] * 2)

    # The write goes on whatever becomes of the host; the next one takes the job up.
    def test_a_host_that_starts_in_between_goes_on(self):
        self.flash(how="none")
        job = {"board": "chassis", "to": NEW, "before": {"chassis": OLD}, "own": True, "run": 0, "stage": "write",
               "reason": None, "prior": None, "t": 1}
        firmware_hold.close(self.paths, "chassis", NEW)
        self.write(self.paths.firmware_pending, json.dumps(job))
        self.fake.stop()
        self.boards.state.update(state="running", board="chassis", run=1, phase="write", done=5, total=10)
        tool = self.host()
        self.assertTrue(tool.busy())
        self.refused("BUSY", tool.abort)
        tool.firmware_due()
        for _ in range(200):
            if (tool.firmware()["job"] or {}).get("percent") == 50:
                break
            time.sleep(0.01)
        self.assertEqual(tool.firmware()["job"]["phase"], "write")
        self.assertFalse(self.fake.running)
        self.boards.versions["chassis"] = NEW
        self.boards.state.update(state="done", phase=None)
        tool._worker.join()
        self.assertTrue(self.fake.running)
        self.assertTrue(self.held())
        self.prove()
        self.due(tool)
        self.assertFalse(self.held())

    # What the OS saw does not tell of a board cut off since: the last word is that of mcu_flash.py.
    def test_the_hold_stays_while_a_board_is_not_whole(self):
        self.flash()
        self.boards.state.update(intact=False, half="chassis")
        self.prove()
        self.due()
        self.assertTrue(self.held())
        self.assertEqual(self.updater.firmware()["locked"], {"board": "chassis", "reason": "WRITE_FAILED"})
        # Whoever took it away: it closes again without a new flash.
        firmware_hold.open_again(self.paths)
        self.due()
        self.assertTrue(self.held())

    def test_the_hold_stays_while_mcu_flash_does_not_answer(self):
        self.flash()
        self.prove()
        self.due()
        self.assertFalse(self.held())
        self.boards.versions["chassis"] = OLD
        self.prove(None)
        self.flash()
        self.prove()
        self.updater._look_at_boards()
        self.boards.mute = 1
        self.updater._judge_firmware(self.updater._firmware_job)
        self.assertTrue(self.held())
        self.due()
        self.assertFalse(self.held())

    # Without an answer the OS starts only once the unit has ended: both would be on the port.
    def test_an_unit_that_still_runs_is_waited_for(self):
        self.boards.next, self.boards.unit = "silent", True
        lost, firmware_update.LOST_TRIES = firmware_update.LOST_TRIES, 2
        self.addCleanup(setattr, firmware_update, "LOST_TRIES", lost)
        begin = self.boards.begin

        def mute(board):
            self.boards.mute = 10 ** 6
            return begin(board)
        self.boards.begin = mute
        self.updater.update_firmware("chassis", True)
        self.updater._worker.join(0.5)
        self.assertTrue(self.updater._worker.is_alive())
        self.assertFalse(self.fake.running)
        self.boards.unit = False
        self.updater._worker.join()
        self.assertTrue(self.fake.running)
        self.assertTrue(self.held())

    # The power went between the end of the hold and that of the job.
    def test_a_job_whose_hold_is_gone_is_done(self):
        self.flash()
        firmware_hold.open_again(self.paths)
        shown = self.due(self.host())
        self.assertEqual((shown["job"], shown["locked"], shown["last"]["result"]), (None, None, "done"))
        self.assertFalse(os.path.exists(self.paths.firmware_pending))
        self.assertEqual(self.types()[-1:], ["FIRMWARE_UPDATED"])

    def test_the_time_for_stop_ends_and_begins_again(self):
        self.flash()
        firmware_update.TEST_WAIT = 0.0
        self.prove(stop="free")
        shown = self.due()
        self.assertEqual(shown["locked"], {"board": "chassis", "reason": "STOP_TEST"})
        self.assertIsNone(shown["job"])
        self.prove()
        self.due()
        self.assertTrue(self.held())
        firmware_update.TEST_WAIT = 60.0
        old = firmware_hold.read(self.paths)["id"]
        self.updater.test_firmware()
        self.assertNotEqual(firmware_hold.read(self.paths)["id"], old)
        self.due()
        self.assertTrue(self.held())
        self.prove()
        self.due()
        self.assertFalse(self.held())

    # Each step has its time, positions more than STOP: the mower may have to be carried outdoors first.
    def test_missing_positions_have_a_reason_and_a_time_of_their_own(self):
        self.write(self.paths.firmware_hold, "{")
        self.updater.test_firmware()
        # Whole seconds, so the sums below hit the limits exactly.
        clock = int(self.updater._test_from) + firmware_update.TEST_WAIT - 1
        real, firmware_update.time.monotonic = firmware_update.time.monotonic, lambda: clock
        self.addCleanup(setattr, firmware_update.time, "monotonic", real)
        self.prove(stop="free", positions=False)
        self.updater.firmware_due()
        job = self.updater.firmware()["job"]
        self.assertEqual((job["phase"], job["reason"]), ("stop_test", None))
        self.assertAlmostEqual(job["ends_at"], time.time() + firmware_update.TEST_WAIT, delta=2)
        clock += 100
        self.prove(positions=False)
        self.updater.firmware_due()
        job = self.updater.firmware()["job"]
        self.assertEqual((job["phase"], job["reason"]), ("check", "NO_POSITION"))
        self.assertAlmostEqual(job["ends_at"], time.time() + firmware_update.POSITION_WAIT, delta=2)
        clock += firmware_update.POSITION_WAIT - 1
        self.updater.firmware_due()
        self.assertEqual(self.updater.firmware()["job"], job)
        clock += 1
        self.updater.firmware_due()
        shown = self.updater.firmware()
        self.assertEqual((shown["job"], shown["locked"]["reason"], shown["last"]["reason"]),
                         (None, "NO_POSITION", "NO_POSITION"))
        # The test alone is enough then.
        self.updater.test_firmware()
        self.prove()
        self.updater.firmware_due()
        self.assertFalse(self.held())

    # STOP pressed too early leaves an emergency: STOP counts only after its reset.
    def test_an_emergency_before_stop_is_told(self):
        self.flash()
        for stop, reason in (("waiting", "EMERGENCY"), ("free", None), ("pressed", None), ("waiting", "EMERGENCY")):
            self.prove(stop=stop)
            job = self.due()["job"]
            self.assertEqual((job["phase"], job["reason"]), ("stop_test", reason))
        self.prove(link=False)
        job = self.due()["job"]
        self.assertEqual((job["phase"], job["reason"]), ("check", None))
        self.assertGreater(job["ends_at"], time.time())

    # The hold alone is left (the folder of the host was lost): the test proves any known firmware.
    def test_a_hold_without_its_job_can_be_tested(self):
        self.write(self.paths.firmware_hold, "{")
        self.assertEqual(self.updater.firmware()["locked"], {"board": None, "reason": None})
        self.updater.test_firmware()
        self.prove(positions=False)
        self.due()
        self.assertTrue(self.held())
        self.prove()
        self.due()
        self.assertFalse(self.held())


# A state of mcu_flash.py that cannot be read holds the mower without a flash; firmware.stop_test finds the way out.
class SettleTest(FirmwareBase):
    def setUp(self):
        super().setUp()
        self.boards.state.update(state="cut", board=None, intact=False, unsure=True)
        self.due()
        self.assertEqual(self.updater.firmware()["locked"], {"board": None, "reason": None})
        self.prove(None)

    def settle(self, silent=None):
        self.boards.silent = silent
        self.updater.test_firmware()
        self.updater._worker.join()
        return self.updater.firmware()

    def test_whole_boards_are_tested_like_new_ones(self):
        before = firmware_hold.read(self.paths)["id"]
        self.assertEqual(self.settle()["job"]["phase"], "starting")
        self.assertEqual(self.boards.at_settle, [False])
        self.assertTrue(self.held())
        self.assertTrue(self.fake.running)
        self.assertNotEqual(firmware_hold.read(self.paths)["id"], before)
        # Any board may have been written: STOP and positions, both.
        for lack in ({"stop": "free"}, {"positions": False}, {"link": False}, {"cutter": None}):
            self.prove(**lack)
            self.due()
            self.assertTrue(self.held(), lack)
        self.prove()
        shown = self.due()
        self.assertFalse(self.held())
        self.assertEqual((shown["last"]["board"], shown["last"]["result"]), (None, "done"))

    def test_a_silent_board_keeps_the_hold(self):
        for silent, reason in (("rtk", "BOARD_SILENT"), ("port", "INTERNAL")):
            shown = self.settle(silent)
            self.assertEqual(shown["locked"], {"board": None, "reason": reason})
            self.assertEqual((shown["job"], shown["last"]["reason"]), (None, reason))
            self.assertTrue(self.fake.running)
            self.due()
            self.assertTrue(self.held())
        self.settle()
        self.prove()
        self.due()
        self.assertFalse(self.held())

    # A host that starts anew in between goes on with it: MowBite OS is stopped.
    def test_a_host_that_starts_meanwhile_settles_again(self):
        self.updater._begin = lambda name, work: None
        self.updater.test_firmware()
        self.assertTrue(self.updater.firmware_writing())
        self.fake.stop()
        self.updater = self.host()
        self.due()
        self.assertEqual(self.boards.at_settle, [False])
        self.assertTrue(self.fake.running)
        self.prove()
        self.due()
        self.assertFalse(self.held())

    # Settled, but STOP was not pressed: a flash of the RTK board next does not take it off the list.
    def test_the_rtk_board_does_not_spare_stop(self):
        self.boards.offers.append({"board": "rtk", "series": None, "version": "0.9.57", "size": 1, "found": True})
        for how in ("done", "failed", "none"):
            with self.subTest(how=how):
                self.settle()
                self.prove(stop="waiting")
                self.updater._firmware_note({**self.updater._firmware_job, "stage": "locked", "reason": "STOP_TEST"})
                self.flash("rtk", how)
                if how == "done":
                    self.updater._firmware_note({**self.updater._firmware_job, "stage": "locked"})
                else:
                    self.assertEqual(self.updater.firmware()["locked"], {"board": None, "reason": "STOP_TEST"})
                self.updater.test_firmware()
                for lack in ({"stop": "waiting"}, {"positions": False}):
                    self.prove(**lack)
                    self.due()
                    self.assertTrue(self.held(), lack)
                self.prove()
                self.due()
                self.assertFalse(self.held())
                self.boards.state.update(state="cut", intact=False, unsure=True)
                self.updater._firmware_looked = None
                self.updater._firmware_status = None
                self.prove(None)
                self.due()
                self.boards.versions["rtk"] = "0.9.50"
                self.prove(None)

    # The state became unreadable after the flash of the RTK board, or while the next one waited for its gate.
    def test_doubt_beside_a_named_board_asks_for_every_proof(self):
        self.boards.offers.append({"board": "rtk", "series": None, "version": "0.9.57", "size": 1, "found": True})
        for looked in (True, False):
            with self.subTest(looked=looked):
                firmware_hold.open_again(self.paths)
                self.updater._firmware_note(None)
                if looked:
                    firmware_hold.close(self.paths, "rtk", "0.9.57")
                    self.updater._firmware_status = None
                    self.due()
                self.boards.state.update(state="cut", intact=False, unsure=True)
                self.boards.versions["rtk"] = "0.9.50"
                self.prove(None)
                self.flash("rtk")
                self.prove(stop="waiting")
                self.due()
                self.assertTrue(self.held())
                self.prove()
                self.due()
                self.assertFalse(self.held())

    # Settled by hand between two flashes; the second wrote nothing.
    def test_what_was_open_before_a_flash_keeps_every_proof(self):
        self.boards.offers.append({"board": "rtk", "series": None, "version": "0.9.57", "size": 1, "found": True})
        self.flash("rtk", "others")
        self.boards.state.update(state="idle", intact=True, unsure=False)
        self.prove()
        self.flash("cutter", "failed")
        self.updater.test_firmware()
        self.prove(stop="waiting")
        self.due()
        self.assertTrue(self.held())
        self.prove()
        self.due()
        self.assertFalse(self.held())

    def test_an_error_nobody_thought_of_does_not_repeat(self):
        tell = self.updater._firmware_tell

        def fails(phase=None, *args, **kwargs):
            if phase == "starting":
                raise ValueError("odd")
            tell(phase, *args, **kwargs)
        self.updater._firmware_tell = fails
        self.settle()
        for _ in range(3):
            self.due()
        self.assertEqual(self.boards.at_settle, [False])
        self.assertTrue(self.fake.running)
        self.assertTrue(self.held())

    # The RTK board is new, another one silent: flashing that one does not spare the positions.
    def test_another_board_does_not_spare_the_positions(self):
        self.boards.offers.append({"board": "rtk", "series": None, "version": "0.9.57", "size": 1, "found": True})
        self.flash("rtk", "others")
        self.assertEqual(self.updater.firmware()["locked"], {"board": None, "reason": "BOARD_SILENT"})
        self.flash("cutter")
        self.prove(positions=False)
        self.due()
        self.assertTrue(self.held())
        self.prove()
        self.due()
        self.assertFalse(self.held())

    def test_not_while_something_else_is_open(self):
        self.write(self.paths.os.pending, "{}")
        self.refused("UNFINISHED", self.updater.test_firmware)
        self.assertEqual(self.boards.at_settle, [])
        self.assertTrue(self.fake.running)


class RefusedTest(FirmwareBase):
    def test_refusals_before_the_start(self):
        update = self.updater.update_firmware
        self.refused("FIRMWARE_CONFIRM_NEEDED", update, "chassis")
        self.refused("INVALID", update, "wheel", True)
        self.refused("FIRMWARE_NEWEST", update, "rtk", True)
        self.boards.offers[0]["found"] = False
        self.refused("NO_FIRMWARE", update, "chassis", True)
        self.boards.versions["cutter"] = None
        self.prove(None)
        self.refused("BOARD_SILENT", update, "cutter", True)
        self.os_api(API - 1)
        self.boards.offers[0]["found"] = True
        self.refused("OS_TOO_OLD", update, "chassis", True)
        self.refused("FIRMWARE_NOT_LOCKED", self.updater.test_firmware)
        self.assertEqual(self.boards.flashed, [])
        self.assertFalse(self.held())

    # The host that runs when the installed one does not start has to know the hold.
    def test_a_base_system_whose_host_does_not_know_the_hold(self):
        os.remove(self.seed_knows)
        self.refused("BASE_TOO_OLD", self.updater.update_firmware, "chassis", True)
        self.assertEqual((self.boards.flashed, self.held()), ([], False))

    def test_another_mower_has_none_of_it(self):
        self.write(self.paths.env_files[-1], "MOWBITE_PLATFORM=nx60i\n")
        self.assertIsNone(self.updater.firmware())
        self.refused("UNSUPPORTED", self.updater.update_firmware, "chassis", True)
        self.refused("UNSUPPORTED", self.updater.test_firmware)

    def test_a_closed_gate_leaves_everything_as_it_was(self):
        for power, reason in (((49.0, True), "BATTERY_LOW"), ((80.0, False), "NOT_CHARGING"), (None, "BUSY")):
            self.power = power
            self.flash()
            self.assertEqual(self.updater.firmware()["last"]["reason"], reason)
            self.assertFalse(self.held())
        self.power = (80.0, True)
        self.fake.session(state="MOWING")
        self.flash()
        self.fake.session(emergency=True)
        self.flash()
        self.assertEqual(self.updater.firmware()["last"]["reason"], "EMERGENCY")
        self.fake.session()
        self.fake.grant = False
        self.flash()
        self.assertEqual(self.boards.flashed, [])
        self.assertEqual(self.fake.stops, 0)
        self.assertEqual(self.types(), [])


    # The driver of the OS would not drive with it: the mower would stand until another OS comes.
    def test_firmware_the_os_does_not_know(self):
        for listed in (f'["{OLD}"]', "", None):
            if listed is None:
                os.remove(os.path.join(self.paths.os.of(A), firmware_update.PLATFORM_PATH))
            else:
                self.os_drives(listed)
            self.refused("OS_TOO_OLD", self.updater.update_firmware, "chassis", True)
        self.assertFalse(self.held())
        # An empty list takes every one, the RTK board has none.
        self.os_drives("[]")
        self.assertTrue(self.updater._os_drives("chassis", NEW))
        self.assertTrue(self.updater._os_drives("rtk", "0.9.57"))


class HeldTest(FirmwareBase):
    # A silent board: an emergency stands and nothing is known of the contacts.
    def silent(self, how="silent"):
        self.flash(how=how)
        self.assertEqual(firmware_hold.read(self.paths)["board"], "chassis")
        self.heard, self.power = False, None
        self.fake.session(emergency=True, charging=False, state="EMERGENCY")
        self.prove(stop="waiting", link=False)

    def test_a_silent_board_is_written_once_more(self):
        for how in ("silent", "cut"):
            with self.subTest(how=how):
                self.silent(how)
                self.assertEqual(self.updater.firmware()["locked"]["board"], "chassis")
                self.assertEqual(self.updater.firmware()["boards"][1]["offered"], NEW)
                self.refused("FIRMWARE_LOCKED", self.updater.test_firmware)
                self.refused("FIRMWARE_LOCKED", self.updater.update_firmware, "cutter", True)
                self.flash()
                self.prove()
                self.due()
                self.assertFalse(self.held())
                self.boards.versions["chassis"] = OLD
                self.heard, self.power = True, (80.0, True)
                self.prove(None)

    def test_what_is_known_still_closes_the_gate(self):
        self.silent()
        self.heard, self.power = True, (30.0, True)
        flashed = len(self.boards.flashed)
        self.flash()
        self.assertEqual(self.updater.firmware()["last"]["reason"], "BATTERY_LOW")
        self.power = (80.0, False)
        self.flash()
        self.assertEqual(self.updater.firmware()["last"]["reason"], "NOT_CHARGING")
        self.assertEqual(len(self.boards.flashed), flashed)
        self.assertTrue(self.held())
        self.assertEqual(self.updater.firmware()["locked"], {"board": "chassis", "reason": "BOARD_SILENT"})

    # A newer list came with a host while the RTK board was silent: its successor of the same hardware.
    def test_a_silent_rtk_board_takes_the_successor(self):
        rtk = {"board": "rtk", "size": 1, "found": True}
        self.boards.offers += [{**rtk, "series": "0.8", "version": "0.8.32"},
                               {**rtk, "series": "0.9", "version": "0.9.57"}]
        self.flash("rtk", "silent")
        self.prove(stop="waiting")
        self.assertEqual(self.updater.firmware()["boards"][0]["offered"], "0.9.57")
        self.boards.offers[-1]["version"] = "0.9.58"
        self.flash("rtk")
        self.assertEqual(self.boards.versions["rtk"], "0.9.58")
        self.prove(stop="waiting")
        self.due()
        self.assertFalse(self.held())

    # mcu_flash.py names the board that is not whole, not the last one it was asked for.
    def test_the_hold_names_the_board_that_is_not_whole(self):
        self.boards.flash("cutter", "cut")
        self.write(self.paths.firmware_hold, "{")
        self.due()
        self.flash("chassis")
        self.assertEqual(self.updater.firmware()["locked"], {"board": "cutter", "reason": "FIRMWARE_LOCKED"})
        self.flash("cutter")
        self.boards.versions["chassis"] = OLD
        self.prove()
        self.due()
        self.assertFalse(self.held())

    # Two lines for the RTK board and nothing in the hold that tells which: the one it ran last.
    def test_a_half_written_rtk_board_gets_its_line(self):
        self.due()
        rtk = {"board": "rtk", "size": 1, "found": True}
        self.boards.offers += [{**rtk, "series": "0.8", "version": "0.8.32"},
                               {**rtk, "series": "0.9", "version": "0.9.57"}]
        self.updater = self.host()
        self.boards.flash("rtk", "cut", "0.9.57")
        firmware_hold.close(self.paths, "chassis", NEW)
        self.prove()
        self.due()
        self.assertEqual(self.updater.firmware()["locked"]["board"], None)
        self.assertEqual(self.updater.firmware()["boards"][0]["offered"], "0.9.57")
        self.flash("rtk")
        self.prove()
        self.due()
        self.assertFalse(self.held())

    def test_an_unreadable_hold_asks_for_every_proof(self):
        self.boards.offers.append({"board": "rtk", "series": None, "version": "0.9.57", "size": 1, "found": True})
        self.write(self.paths.firmware_hold, "{")
        self.flash("rtk")
        self.prove(stop="waiting")
        self.due()
        self.assertTrue(self.held())
        self.prove()
        self.due()
        self.assertFalse(self.held())

    # Another RTK board was built in: what was on its way counts before what the old one ran.
    def test_what_was_on_its_way_comes_before_what_ran_last(self):
        rtk = {"board": "rtk", "size": 1, "found": True}
        self.boards.offers += [{**rtk, "series": "0.8", "version": "0.8.32"},
                               {**rtk, "series": "0.9", "version": "0.9.57"}]
        self.prove(None, rtk="0.8.32")
        self.due()
        firmware_hold.close(self.paths, "rtk", "0.9.57")
        self.prove(rtk=None)
        self.assertEqual(self.host().firmware()["boards"][0]["offered"], "0.9.57")

    # The hold went over to the RTK board: that STOP was still open for the chassis board is not forgotten.
    def test_another_half_written_board_asks_for_every_proof(self):
        self.boards.offers.append({"board": "rtk", "series": None, "version": "0.9.57", "size": 1, "found": True})
        self.flash()
        self.boards.state.update(half="rtk", intact=False)
        self.flash()
        self.assertEqual(self.updater.firmware()["locked"], {"board": "rtk", "reason": "FIRMWARE_LOCKED"})
        self.flash("rtk")
        self.prove(stop="waiting")
        self.due()
        self.assertTrue(self.held())

    # Cut by hand: what else was done to the boards is not known.
    def test_a_board_cut_by_hand_asks_for_every_proof(self):
        self.boards.offers.append({"board": "rtk", "series": None, "version": "0.9.57", "size": 1, "found": True})
        self.boards.flash("rtk", "cut")
        self.due()
        self.flash("rtk")
        self.prove(stop="waiting")
        self.due()
        self.assertTrue(self.held())

    def test_a_full_disk_is_made_up_for(self):
        self.flash(how="failed")
        firmware_hold.close(self.paths, "chassis", NEW)
        self.boards.flash("cutter", "cut")
        close = firmware_hold.close

        def full(*args):
            raise OSError(28, "no space")
        firmware_hold.close = full
        try:
            self.assertRaises(OSError, self.updater.firmware_due)
        finally:
            firmware_hold.close = close
        self.due()
        self.assertIsNone(firmware_hold.read(self.paths)["board"])

    # Tried by hand while the hold stood for another board.
    def test_a_hold_for_another_board_leaves_both(self):
        self.flash(how="failed")
        firmware_hold.close(self.paths, "chassis", NEW)
        self.boards.flash("cutter", "cut")
        self.due()
        self.assertEqual(self.updater.firmware()["locked"]["board"], None)
        self.flash("cutter")
        self.prove(positions=False)
        self.due()
        self.assertTrue(self.held())
        self.prove()
        self.due()
        self.assertFalse(self.held())

    # A flash by hand said running, then nothing more is heard: that does not close every update for good.
    def test_running_without_an_answer_ends(self):
        self.boards.state["state"] = "running"
        self.due()
        self.assertTrue(self.updater.busy())
        self.boards.mute = 10 ** 6
        for _ in range(firmware_update.LOST_TRIES - 1):
            self.updater.firmware_due()
        self.assertTrue(self.updater.busy())
        self.updater.firmware_due()
        self.assertFalse(self.updater.busy())

    # The host ends as soon as MowBite OS was to start: the next one starts it.
    def test_a_host_that_ends_before_the_start(self):
        class Ended(BaseException):
            pass

        def ends():
            raise Ended
        for how in ("done", "failed", "silent"):
            with self.subTest(how=how):
                tool = self.host()
                tool._start_after_flash = ends
                tool._begin = lambda name, work: work()
                self.boards.next = how
                with self.assertRaises(Ended):
                    tool.update_firmware("chassis", True)
                self.assertFalse(self.fake.running)
                self.updater = self.host()
                self.due()
                self.assertTrue(self.fake.running)
                self.assertEqual(self.held(), how != "failed")
                self.boards.versions["chassis"] = OLD
                self.boards.state.update(state="idle", intact=True, half=None)
                firmware_hold.open_again(self.paths)
                self.updater._firmware_note(None)
                self.prove(None)

    # systemd-run failed, but its unit is there: the hold does not go before it has ended.
    def test_an_unit_that_begins_late_is_waited_for(self):
        self.boards.next, self.boards.unit = "none", True
        self.updater.update_firmware("chassis", True)
        self.updater._worker.join(0.5)
        self.assertTrue(self.updater._worker.is_alive())
        self.assertTrue(self.held())
        self.boards.unit = False
        self.updater._worker.join()
        self.assertFalse(self.held())

    # The hold is there without a job, and writing once more does not work: the test asks for no version then.
    def test_what_was_not_written_is_not_asked_for(self):
        firmware_hold.close(self.paths, "chassis", NEW)
        self.flash(how="failed")
        self.assertTrue(self.held())
        self.updater.test_firmware()
        self.prove()
        self.due()
        self.assertFalse(self.held())

    # The second run did not close the hold, so whole boards do not open it: the test of the first is still open.
    def test_a_second_run_keeps_the_hold_of_the_first(self):
        self.flash()
        self.refused("FIRMWARE_LOCKED", self.updater.update_firmware, "cutter", True)
        self.flash(how="failed")
        self.assertTrue(self.held())
        self.assertEqual(self.updater.firmware()["locked"]["board"], "chassis")
        self.updater.test_firmware()
        self.prove()
        self.due()
        self.assertFalse(self.held())

    # The board is done, another one is silent: the hold stands for none by name, and each may be written.
    def test_done_but_not_whole_names_no_board(self):
        self.boards.versions["cutter"] = None
        self.flash(how="others")
        self.assertTrue(self.held())
        shown = self.updater.firmware()
        self.assertEqual(shown["locked"], {"board": None, "reason": "BOARD_SILENT"})
        self.prove(stop="waiting")
        self.boards.next = "done"
        self.updater.update_firmware("cutter", True)
        self.updater._worker.join()
        self.assertEqual(self.boards.flashed, ["chassis", "cutter"])
        self.prove()
        self.due()
        self.assertFalse(self.held())

    def test_a_flash_by_hand_that_is_cut_holds_the_mower(self):
        self.due()
        self.assertFalse(self.held())
        self.boards.flash("cutter", "cut")
        shown = self.due()
        self.assertTrue(self.held())
        self.assertEqual(shown["locked"]["board"], "cutter")
        self.assertTrue(self.host().firmware_writing() is False)
        # Also when the host was not there.
        firmware_hold.open_again(self.paths)
        self.due(self.host())
        self.assertTrue(self.held())

    # The mower fell back to a base system from before the hold: the board is still written again.
    def test_a_board_is_finished_whatever_the_base_system(self):
        self.silent()
        os.remove(self.seed_knows)
        flashed = len(self.boards.flashed)
        self.flash()
        self.assertEqual(len(self.boards.flashed), flashed + 1)

    def test_kernel_and_base_wait_for_the_board(self):
        self.silent()
        self.refused("FIRMWARE_LOCKED", self.updater.start_kernel, confirm=True)


class KeptOsTest(FirmwareBase):
    # The OS versions kept to go back to, as {revision: api}: previous, before_previous.
    def keep(self, **apis):
        place = self.paths.os
        for link, (revision, api) in zip((place.previous, place.before_previous), apis.items()):
            os.makedirs(place.of(revision), exist_ok=True)
            self.write(os.path.join(place.of(revision), "bundle.json"), json.dumps({"api": api}))
            files.set_link(link, revision)

    def left(self):
        there = {name for name in os.listdir(self.paths.os.opt) if not os.path.islink(self.paths.os.of(name))}
        return self.updater.installer.previous(), self.updater.installer.before_previous(), there

    # A host from before the hold would go back to them while the firmware is not proven.
    def test_versions_that_do_not_know_the_hold_go(self):
        self.keep(**{B: API - 1, C: API - 2})
        self.flash()
        self.assertEqual(self.left(), (None, None, {A}))
        self.assertEqual(self.boards.flashed, ["chassis"])
        self.assertTrue(self.held())

    def test_the_others_stay(self):
        self.keep(**{B: API, C: API})
        self.flash()
        self.assertEqual(self.left(), (B, C, {A, B, C}))

    def test_the_third_one_moves_up(self):
        self.keep(**{B: API - 1, C: API})
        self.flash()
        self.assertEqual(self.left(), (C, None, {A, C}))

    def test_only_the_third_one_goes(self):
        self.keep(**{B: API, C: API - 1})
        with mock.patch.object(files, "set_link", side_effect=OSError("not needed")):
            self.flash()
        self.assertEqual(self.left(), (B, None, {A, B}))

    def test_one_that_does_not_say_what_it_is_goes(self):
        self.keep(**{B: API})
        os.remove(os.path.join(self.paths.os.of(B), "bundle.json"))
        self.flash()
        self.assertEqual(self.left(), (None, None, {A}))

    # A power cut while the board is written does not bring them back.
    def test_they_are_gone_from_the_disk_before_the_first_byte(self):
        self.keep(**{B: API - 1})
        synced, sync, stop = [], files.sync_dir, self.updater.carrier.stop
        with mock.patch.object(files, "sync_dir", side_effect=lambda path: (synced.append(path), sync(path))), \
                mock.patch.object(self.updater.carrier, "stop", side_effect=lambda: (synced.append("stop"), stop())):
            self.flash()
        self.assertIn(self.paths.os.opt, synced[:synced.index("stop")])

    def test_nothing_goes_while_the_gate_is_closed(self):
        self.keep(**{B: API - 1})
        self.power = (80.0, False)
        self.flash()
        self.assertEqual(self.left(), (B, None, {A, B}))

    # The links cannot be changed.
    def stuck(self):
        remove = files.remove

        def refuse(path):
            if os.path.dirname(path) == self.paths.os.opt:
                raise OSError("read-only")
            remove(path)
        return mock.patch.object(files, "remove", side_effect=refuse)

    def test_nothing_is_written_when_they_cannot_go(self):
        self.keep(**{B: API - 1})
        with self.stuck():
            self.flash()
        self.assertEqual((self.boards.flashed, self.held(), self.fake.stops), ([], False, 0))
        self.assertEqual(self.left(), (B, None, {A, B}))

    # It was there before the board broke as well: without the flash the mower would stay locked.
    def test_a_board_not_finished_is_written_all_the_same(self):
        self.keep(**{B: API - 1})
        firmware_hold.close(self.paths, "chassis", NEW)
        with self.stuck():
            self.flash()
        self.assertEqual(self.boards.flashed, ["chassis"])

    # Any board may be the one that is not whole: a flash that did not begin leaves it at that.
    def test_a_flash_that_did_not_begin_leaves_the_hold_as_it_was(self):
        firmware_hold.close(self.paths, None, None, True)
        before = firmware_hold.read(self.paths)
        with mock.patch.object(files, "write_json", side_effect=OSError("full")):
            self.flash()
        after = firmware_hold.read(self.paths)
        self.assertEqual(self.boards.flashed, [])
        self.assertEqual({**after, "id": None}, {**before, "id": None})


class OsTest(FirmwareBase):
    def lock(self, heard=False):
        firmware_hold.close(self.paths, "chassis", NEW)
        self.heard, self.power = heard, None
        self.fake.session(emergency=True, charging=False, state="EMERGENCY")

    def update(self, rev, **meta):
        self.bundle(rev, **meta)
        self.updater.check()
        return self.run_update("os", rev)

    def test_an_os_that_knows_the_hold_installs_with_a_silent_board(self):
        self.fake.start()
        self.lock()
        self.assertEqual(self.update(B, api=API)["result"], "installed")
        self.assertTrue(self.held())

    def test_off_the_contacts_only_when_the_boards_say_so(self):
        self.lock(heard=True)
        last = self.update(B, api=API)
        self.assertEqual((last["result"], last["reason"]), ("refused", "NO_DOCK_CONTACT"))

    def test_an_older_os_is_refused_and_not_blocked(self):
        self.lock()
        last = self.update(B, api=API - 1)
        self.assertEqual((last["result"], last["reason"]), ("refused", "FIRMWARE_LOCKED"))
        self.assertEqual(self.blocked(), {})
        firmware_hold.open_again(self.paths)
        self.fake.session()
        self.assertEqual(self.run_update("os", B)["result"], "installed")

    # The unhealthy update would go back to an OS that does not look at the hold: the new one stays.
    def test_an_unhealthy_update_does_not_bring_back_a_blind_os(self):
        self.os_api(API - 1)
        self.lock()
        self.fake.broken.add(B)
        last = self.update(B, api=API)
        self.assertEqual((last["result"], last["reason"]), ("failed", "UNHEALTHY"))
        self.assertEqual(self.updater.installer.current(), B)
        self.assertEqual(self.updater.installer.previous(), A)
        self.assertTrue(self.fake.running)
        self.assertIsNone(self.updater.installer.pending())
        self.refused("FIRMWARE_LOCKED", self.updater.rollback, "os")

    def test_an_unhealthy_update_goes_back_to_an_os_that_knows_it(self):
        self.lock()
        self.fake.broken.add(B)
        self.assertEqual(self.update(B, api=API)["result"], "rolled_back")
        self.assertEqual(self.updater.installer.current(), A)

    def test_a_cut_update_does_not_bring_back_a_blind_os(self):
        self.os_api(API - 1)
        os.makedirs(self.paths.os.of(B))
        self.write(os.path.join(self.paths.os.of(B), "bundle.json"), json.dumps({"api": API}))
        self.lock()
        self.fake.stop()
        files.set_link(self.paths.os.current, B)
        self.write(self.paths.os.pending, json.dumps({"id": "x", "to": B, "from": A, "ran": True}))
        tool = self.host()
        tool.recover(start_stopped=True)
        self.assertEqual(tool.installer.current(), B)
        self.assertTrue(self.fake.running)
        self.assertEqual(tool.state["last"]["reason"], "INTERRUPTED")
        self.assertIn("it stays", tool.state["last"]["message"])
        self.assertEqual(self.updater.installer.previous(), A)

    def test_after_a_cut_update_between_two_blind_ones_the_os_stays_off(self):
        self.os_api(API - 1)
        os.makedirs(self.paths.os.of(B))
        self.write(os.path.join(self.paths.os.of(B), "bundle.json"), json.dumps({"api": API - 1}))
        self.lock()
        files.set_link(self.paths.os.current, B)
        for runs in (False, True):
            (self.fake.start if runs else self.fake.stop)()
            self.write(self.paths.os.pending, json.dumps({"id": "x", "to": B, "from": A, "ran": True}))
            self.host().recover(start_stopped=True)
            self.assertFalse(self.fake.running, runs)
        self.assertTrue(self.held())

    # Only a flash by hand leads here: nothing in that OS keeps the mower still.
    def test_a_blind_os_that_runs_is_stopped(self):
        self.os_api(API - 1)
        self.boards.flash("chassis", "cut")
        self.due()
        self.due()
        self.assertTrue(self.held())
        self.assertFalse(self.fake.running)

    def test_a_blind_os_is_not_started_either(self):
        self.lock()
        self.os_api(API - 1)
        self.fake.stop()
        self.updater._start_after_flash()
        self.refused("FIRMWARE_LOCKED", self.updater.refuse_blind_os)
        tool = service.Host(self.paths, self.updater, os_state.OsWatch(self.paths, self.fake, self.updater), self.fake,
                            Published())
        self.refused("FIRMWARE_LOCKED", tool._restart)
        self.assertFalse(self.fake.running)
        self.os_api(API)
        self.updater.refuse_blind_os()
        self.updater._start_after_flash()
        self.assertTrue(self.fake.running)

    def test_no_way_back_to_a_host_without_the_hold(self):
        os.remove(self.seed_knows)
        os.makedirs(self.paths.host.of(B))
        files.set_link(self.paths.host.current, B)
        self.lock()
        self.refused("FIRMWARE_LOCKED", self.updater.rollback, "host")
        self.write(self.seed_knows, "")
        self.updater._refuse_blind("host", None)

    def test_a_silent_board_fails_no_new_os(self):
        held = [False]
        check = probe.Probe(None, firmware_held=lambda: held[0])
        check.begin()
        check.on_robot_state(json.dumps({"emergency_reason": 1 << 1 | 1 << 23}))
        self.assertFalse(check.settled()[0])
        self.assertFalse(check.boards_heard())
        held[0] = True
        self.assertTrue(check.settled()[0])
        check.on_robot_state(json.dumps({"emergency_reason": 1 << 8}))
        self.assertFalse(check.settled()[0])
        self.assertTrue(check.boards_heard())


class ServiceTest(FirmwareBase):
    """firmware.* and mowbite/host/firmware as the app meets them."""

    def setUp(self):
        super().setUp()
        self.published = Published()
        self.service = service.Host(self.paths, self.updater, os_state.OsWatch(self.paths, self.fake, self.updater),
                                    self.fake, self.published)
        self.updater.on_firmware = self.service.firmware_changed
        self.updater.on_event = lambda event: None
        with open(os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "src", "mowbite_api",
                               "api.schema.json")) as f:
            self.schema = json.load(f)

    def shown(self):
        return [(payload, retain) for topic, payload, retain, _ in self.published.sent
                if topic == service.HOST_FIRMWARE]

    def ask(self, method, params=None):
        self.published.sent.clear()
        self.service.handle({"method": method, "params": params or {}}, "rpc/response", None, 1)
        answer = self.published.last("rpc/response")[1]
        return answer.get("result", answer.get("error", {}).get("data"))

    # Every field of value stands in the interface and none is missing, all the way down.
    def fits(self, value, shape, where):
        if "$ref" in shape:
            shape = self.schema["$defs"][shape["$ref"].rsplit("/", 1)[-1]]
        if value is None:
            self.assertIn("null", json.dumps(shape), where)
        elif isinstance(value, list):
            for one in value:
                self.fits(one, shape["items"], where)
        elif isinstance(value, dict):
            shape = next((one for one in shape.get("anyOf", ()) if "properties" in one), shape)
            self.assertEqual(set(value), set(shape["properties"]), where)
            for name, one in value.items():
                self.fits(one, shape["properties"][name], f"{where}.{name}")
        elif "enum" in shape:
            self.assertIn(value, shape["enum"], where)

    def test_what_is_shown_is_what_the_interface_says(self):
        shape = self.schema["$defs"]["firmware.get.result"]
        self.service.connected()
        self.assertEqual(self.shown(), [(self.updater.firmware(), True)])
        self.assertEqual(self.ask("firmware.get"), self.updater.firmware())
        self.published.sent.clear()
        self.boards.next = "silent"
        self.assertEqual(self.ask("firmware.update", {"board": "chassis", "confirm": True}), {})
        self.updater._worker.join()
        states = [state for state, _ in self.shown()]
        self.assertEqual((states[-1]["locked"]["board"], states[-1]["last"]["result"]), ("chassis", "failed"))
        self.assertTrue([state for state in states if state["job"]])
        reasons = self.schema["x-reasons"]
        for state in states:
            self.fits(state, shape, "firmware")
            for part in ("job", "locked", "last"):
                if state[part] and state[part]["reason"]:
                    self.assertIn(state[part]["reason"], reasons["FIRMWARE"])
        self.assertIn(states[-1]["last"]["reason"], reasons["FIRMWARE_FAILED"])
        self.assertLessEqual({*firmware_update.REASONS.values(), "WRITE_FAILED", "STOP_TEST", "INTERNAL"},
                             set(reasons["FIRMWARE_FAILED"]))
        # The same state again is not sent, a broker that started anew gets it.
        self.published.sent.clear()
        self.service.look()
        self.assertEqual(self.shown(), [])
        self.service.connected()
        self.assertEqual(len(self.shown()), 1)

    def test_refusals_carry_reasons_of_the_interface(self):
        known = self.schema["x-reasons"]["UPDATE_REFUSED"]
        for method, params, reason in (
                ("firmware.update", {"board": "chassis", "confirm": False}, "FIRMWARE_CONFIRM_NEEDED"),
                ("firmware.update", {"board": "rtk", "confirm": True}, "FIRMWARE_NEWEST"),
                ("firmware.update", {"board": "blade", "confirm": True}, "INVALID"),
                ("firmware.update", {"board": "chassis"}, "FIRMWARE_CONFIRM_NEEDED"),
                ("firmware.update", {"confirm": True}, "INVALID"),
                ("firmware.stop_test", {}, "FIRMWARE_NOT_LOCKED")):
            self.assertEqual(self.ask(method, params)["reason"], reason, (method, params))
            self.assertIn(reason, known)
        self.assertLessEqual({"NO_FIRMWARE", "BOARD_SILENT", "FIRMWARE_LOCKED", "OS_TOO_OLD", "BASE_TOO_OLD", "BUSY",
                              "UNSUPPORTED"}, set(known))
        self.assertEqual(self.boards.flashed, [])

    def test_a_mower_without_it_clears_the_topic(self):
        self.paths.mcu_flash = "/nowhere/mcu_flash.py"
        self.service.look()
        self.assertEqual(self.shown(), [(None, True)])
        for method in ("firmware.get", "firmware.stop_test"):
            self.assertEqual(self.ask(method)["reason"], "UNSUPPORTED")
        self.assertEqual(self.ask("firmware.update", {"board": "chassis", "confirm": True})["reason"], "UNSUPPORTED")

    # Only at home, and what writes asks for the password once more.
    def test_who_may(self):
        for name in ("firmware.get", "firmware.update", "firmware.stop_test"):
            self.assertIs(self.schema["x-methods"][name]["home_only"], True, name)
            self.assertIn(name, service.METHODS)
        self.assertIn("firmware.update", auth.CONFIRM_HOST)


if __name__ == "__main__":
    unittest.main()
