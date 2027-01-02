"""Tests of the update of mowbite-host itself: mowbite_boot choosing the library, the switch, the confirmation and the
way back.

  python3 -I host/test/test_host_update.py
"""
import fcntl
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import types
import unittest

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), ".."))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "boot"))
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import mowbite_boot  # noqa: E402
from mowbite_host import files, updater  # noqa: E402
from mowbite_host import main as host_main  # noqa: E402
from test_updater import A, B, Base  # noqa: E402

LIBRARY = {"mowbite_host/__init__.py": b"VERSION = 1\n"}
HOST = os.path.join(os.path.dirname(os.path.realpath(__file__)), "..")
PROGRAM = os.path.join(HOST, "..", "platform", "tron", "rootfs", "files", "usr", "sbin", "mowbite-host")


class BootTest(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp(prefix="mowbite-boot-")
        self.addCleanup(shutil.rmtree, self.root)
        self.prefix, mowbite_boot.PREFIX = mowbite_boot.PREFIX, self.root
        self.addCleanup(setattr, mowbite_boot, "PREFIX", self.prefix)
        self.alarms = []
        self.alarm, mowbite_boot.signal.alarm = mowbite_boot.signal.alarm, self.alarms.append
        self.addCleanup(setattr, mowbite_boot.signal, "alarm", self.alarm)
        self.opt = self.root + mowbite_boot.OPT
        self.seed = self.root + mowbite_boot.SEED
        os.makedirs(self.opt)
        for rev in (A, B):
            os.makedirs(os.path.join(self.opt, rev, "mowbite_host"))
            open(os.path.join(self.opt, rev, "mowbite_host", "__init__.py"), "w").close()

    def link(self, name, rev):
        os.symlink(rev, os.path.join(self.opt, name))

    def pending(self, **record):
        with open(os.path.join(self.opt, "pending"), "w") as f:
            json.dump(record, f)

    def read_pending(self):
        return files.read_json(os.path.join(self.opt, "pending"))

    def test_seed_without_current(self):
        self.assertEqual(mowbite_boot.choose(True), self.seed)
        self.link("current", "c000003")
        self.assertEqual(mowbite_boot.choose(True), self.seed, "an installation that is gone")

    def test_current(self):
        self.link("current", A)
        self.assertEqual(mowbite_boot.choose(True), os.path.join(self.opt, A))
        self.assertEqual(self.alarms, [])

    # A try cut off (power, restart) alone blocks nothing: MAX_TRIES of them, then back.
    def test_a_new_one_is_tried_twice(self):
        self.link("current", B)
        self.pending(to=B, **{"from": A}, broker=True, tried=False)
        for tries in range(1, mowbite_boot.MAX_TRIES + 1):
            self.assertEqual(mowbite_boot.choose(True), os.path.join(self.opt, B))
            self.assertEqual(self.alarms, [mowbite_boot.TRIAL] * tries)
            self.assertEqual((self.read_pending()["tried"], self.read_pending()["tries"]), (True, tries))
            self.assertEqual(self.read_pending()["broker"], True)
        # It did not confirm itself: the next start goes back.
        self.assertEqual(mowbite_boot.choose(True), os.path.join(self.opt, A))
        self.assertEqual(os.readlink(os.path.join(self.opt, "current")), A)
        self.assertFalse(os.path.lexists(os.path.join(self.opt, "pending")))
        note = files.read_json(self.root + mowbite_boot.BACK)
        self.assertEqual((note["to"], note["from"]), (B, A))

    # Pending of a boot before the count: tried once.
    def test_tried_without_a_count_is_one_try(self):
        self.link("current", B)
        self.pending(to=B, **{"from": A}, tried=True)
        self.assertEqual(mowbite_boot.choose(True), os.path.join(self.opt, B))
        self.assertEqual(self.read_pending()["tries"], 2)

    # A switch cut off between pending and current: the try sets current, so the new host can confirm itself.
    def test_a_switch_cut_before_current_is_tried_with_it(self):
        self.link("current", A)
        self.pending(to=B, **{"from": A}, tried=False)
        self.assertEqual(mowbite_boot.choose(True), os.path.join(self.opt, B))
        self.assertEqual(os.readlink(os.path.join(self.opt, "current")), B)

    # Without room for the note the way back still happens.
    def test_back_without_its_note(self):
        self.link("current", B)
        self.pending(to=B, **{"from": A}, tries=mowbite_boot.MAX_TRIES)
        os.makedirs(os.path.dirname(os.path.dirname(self.root + mowbite_boot.BACK)))
        with open(os.path.dirname(self.root + mowbite_boot.BACK), "w") as f:
            f.write("not a folder")
        self.assertEqual(mowbite_boot.choose(True), os.path.join(self.opt, A))
        self.assertEqual(os.readlink(os.path.join(self.opt, "current")), A)
        self.assertFalse(os.path.lexists(os.path.join(self.opt, "pending")))

    def test_going_back_over_a_left_new_link(self):
        self.link("current", B)
        self.link("current.new", B)
        self.pending(to=B, **{"from": A}, tried=True, tries=mowbite_boot.MAX_TRIES)
        self.assertEqual(mowbite_boot.choose(True), os.path.join(self.opt, A))
        self.assertEqual(os.readlink(os.path.join(self.opt, "current")), A)
        self.assertFalse(os.path.lexists(os.path.join(self.opt, "current.new")))

    def test_back_to_the_seed_without_one_before(self):
        self.link("current", B)
        self.pending(to=B, **{"from": ""}, tried=True, tries=mowbite_boot.MAX_TRIES)
        self.assertEqual(mowbite_boot.choose(True), self.seed)
        self.assertFalse(os.path.lexists(os.path.join(self.opt, "current")))
        self.assertIsNone(files.read_json(self.root + mowbite_boot.BACK)["from"])

    def test_a_pending_one_that_is_not_there_goes_back_at_once(self):
        self.link("current", A)
        self.pending(to="c000003", **{"from": A}, tried=False)
        self.assertEqual(mowbite_boot.choose(True), os.path.join(self.opt, A))
        self.assertEqual(self.alarms, [])

    def test_a_way_back_to_the_seed_is_tried_as_well(self):
        self.pending(to="", **{"from": A}, by_hand_from=A, tried=False)
        for _ in range(mowbite_boot.MAX_TRIES):
            self.assertEqual(mowbite_boot.choose(True), self.seed)
        self.assertEqual(self.alarms, [mowbite_boot.TRIAL] * mowbite_boot.MAX_TRIES)
        self.assertEqual(self.read_pending()["tried"], True)
        self.assertEqual(self.read_pending()["by_hand_from"], A)
        self.assertFalse(os.path.lexists(os.path.join(self.opt, "current")))
        # The seed did not confirm itself: back to the one before.
        self.assertEqual(mowbite_boot.choose(True), os.path.join(self.opt, A))
        self.assertEqual(os.readlink(os.path.join(self.opt, "current")), A)

    def test_unreadable_pending_goes_back(self):
        self.link("current", B)
        with open(os.path.join(self.opt, "pending"), "w") as f:
            f.write("{")
        self.assertEqual(mowbite_boot.choose(True), self.seed)
        self.assertFalse(os.path.lexists(os.path.join(self.opt, "current")))

    def test_seed_after_starts_that_did_not_settle(self):
        self.link("current", A)
        for _ in range(mowbite_boot.MAX_UNSETTLED):
            self.assertEqual(mowbite_boot.choose(True), os.path.join(self.opt, A))
        self.assertEqual(mowbite_boot.choose(True), self.seed)
        mowbite_boot.settled()
        self.assertEqual(mowbite_boot.choose(True), os.path.join(self.opt, A))

    # /run that cannot be written costs the count, not the start.
    def test_a_count_that_cannot_be_written_stops_no_start(self):
        self.link("current", A)
        run = self.root + mowbite_boot.RUN
        os.makedirs(os.path.dirname(run))
        open(run, "w").close()
        for _ in range(mowbite_boot.MAX_UNSETTLED + 1):
            self.assertEqual(mowbite_boot.choose(True), os.path.join(self.opt, A))
        mowbite_boot.settled()

    def test_the_command_line_takes_what_is_confirmed(self):
        self.link("current", B)
        self.pending(to=B, **{"from": A}, tried=False)
        self.assertEqual(mowbite_boot.choose(False), os.path.join(self.opt, A))
        self.assertEqual(self.read_pending()["tried"], False)
        self.assertFalse(os.path.exists(self.root + mowbite_boot.UNSETTLED))
        self.pending(to=B, **{"from": ""}, tried=True)
        self.assertEqual(mowbite_boot.choose(False), self.seed)


class StartTest(unittest.TestCase):
    """The host as a process under a prefix with a new host on trial."""

    def setUp(self):
        self.root = tempfile.mkdtemp(prefix="mowbite-start-")
        self.addCleanup(shutil.rmtree, self.root)
        self.lock = os.path.join(self.root, "run/mowbite-host.lock")
        self.pending = self.root + mowbite_boot.OPT + "/pending"
        os.makedirs(os.path.dirname(self.lock))
        os.makedirs(os.path.join(self.root + mowbite_boot.OPT, B, "mowbite_host"))
        open(os.path.join(self.root + mowbite_boot.OPT, B, "mowbite_host", "__init__.py"), "w").close()
        with open(self.pending, "w") as f:
            json.dump({"to": B, "from": "", "tries": 1}, f)

    def env(self, socket):
        env = {**os.environ, "MOWBITE_UPDATE_PREFIX": self.root, "MOWBITE_BOOT_LIB": os.path.join(HOST, "boot"),
               "PYTHONPATH": os.pathsep.join((HOST, os.path.join(HOST, "boot")))}
        env.pop("NOTIFY_SOCKET", None)
        env.pop("MOWBITE_HOST_LIB", None)
        return {**env, "NOTIFY_SOCKET": os.path.join(self.root, "no-systemd")} if socket else env

    def by_hand(self, *command, socket):
        done = subprocess.run([sys.executable, *command], env=self.env(socket), capture_output=True, text=True,
                              timeout=20)
        self.assertEqual((done.returncode, done.stdout), (2, ""), done.stderr)
        self.assertIn("mowbite-update", done.stderr)
        self.assertFalse(os.path.exists(self.lock))

    def test_by_hand_it_ends_at_once_and_counts_no_try(self):
        self.by_hand(PROGRAM, "--help", socket=True)
        self.by_hand(PROGRAM, "--help", socket=False)
        self.by_hand(PROGRAM, socket=False)
        self.assertEqual(files.read_json(self.pending)["tries"], 1)
        self.assertFalse(os.path.exists(self.root + mowbite_boot.UNSETTLED))

    # A rootfs from before starts the library with any arguments.
    def test_the_library_ends_as_well(self):
        code = "import sys; from mowbite_host import main; sys.exit(main.run())"
        self.by_hand("-c", code, "--help", socket=True)
        self.by_hand("-c", code, socket=False)

    # While another program holds the lock the time of the trial stands still; then the rest of it runs.
    def test_waiting_for_the_lock_costs_no_trial(self):
        code = ("import signal, sys, time; from mowbite_host import main; "
                "main.hotspot.platform = lambda where: [print('runs', flush=True), time.sleep(15)]; "
                "signal.alarm(2); sys.exit(main.run())")
        with open(self.lock, "w") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            host = subprocess.Popen([sys.executable, "-c", code], env=self.env(True), stdout=subprocess.PIPE, text=True)
            self.addCleanup(host.stdout.close)
            self.addCleanup(host.wait)
            self.addCleanup(host.kill)
            self.assertIn("waiting for it", host.stdout.readline())
            with self.assertRaises(subprocess.TimeoutExpired, msg="the trial ended while it waited"):
                host.wait(3)
        self.assertEqual(host.stdout.readline(), "runs\n")
        self.assertEqual(host.wait(10), -signal.SIGALRM)


class HostUpdateTest(Base):
    def setUp(self):
        super().setUp()
        self.restarts = []
        self.updater.restart_self = lambda: self.restarts.append(True)
        self.seed(100)
        self.running, updater.RUNNING_HOST = updater.RUNNING_HOST, self.paths.host_seed
        os.makedirs(self.paths.host.opt)

    def tearDown(self):
        updater.RUNNING_HOST = self.running
        super().tearDown()

    def seed(self, serial):
        self.write(os.path.join(self.paths.host_seed, "bundle.json"),
                   json.dumps({"format": 2, "component": "host", "revision": "5eed000", "serial": serial}))

    def host_bundle(self, rev, extra=None, **meta):
        return self.bundle(rev, component="host", extra={**LIBRARY, **(extra or {})}, **meta)

    def switch_to(self, rev):
        self.host_bundle(rev)
        self.updater.check()
        self.updater.start("host", rev)
        return self.updater.join()

    # What the start of the new host does: mowbite_boot tried it, it runs its library and confirms itself.
    def new_host(self, rev):
        pending = files.read_json(self.paths.host.pending)
        if pending is not None:
            files.write_json(self.paths.host.pending, {**pending, "tried": True})
        updater.RUNNING_HOST = self.paths.host.of(rev) if rev else self.paths.host_seed
        self.updater = updater.Updater(self.paths, self.fake, self.updater.installer.health, self.updater.inbox,
                                       self.fake)
        self.updater.host_went_back()
        return self.updater.confirm_host()

    def host(self):
        return next(c for c in self.updater.status()["components"] if c["id"] == "host")

    def test_switch_ends_the_process_and_the_new_one_confirms(self):
        last = self.switch_to(A)
        self.assertIsNone(last)
        self.assertEqual(self.restarts, [True])
        self.assertEqual(self.updater.phase(), "checking")
        self.assertEqual(os.readlink(self.paths.host.current), A)
        self.assertEqual(files.read_json(self.paths.host.pending),
                         {"to": A, "from": "", "broker": False, "by_hand_from": "", "tried": False})
        self.assertFalse(self.fake.stops, "the OS is not touched")
        self.assertTrue(self.new_host(A))
        self.assertEqual(self.updater.state["last"]["result"], "installed")
        self.assertFalse(os.path.lexists(self.paths.host.pending))
        self.assertEqual(self.host()["running"]["revision"], A)
        self.assertEqual(self.host()["previous"]["revision"], "5eed000")
        # The next one keeps this one as previous.
        self.switch_to(B)
        self.assertTrue(self.new_host(B))
        self.assertEqual(os.readlink(self.paths.host.previous), A)
        self.assertEqual(sorted(os.listdir(self.paths.host.opt)), [A, B, "current", "previous"])

    # As long as the new host is on trial it tells checking, as it refuses every update; how far comes from its loop.
    def test_a_host_on_trial_tells_it(self):
        self.switch_to(A)
        updater.RUNNING_HOST = self.paths.host.of(A)
        self.updater = updater.Updater(self.paths, self.fake, self.updater.installer.health, self.updater.inbox,
                                       self.fake)
        self.updater.host_went_back()
        self.updater.recover(start_stopped=True)

        def state():
            status = self.updater.status()
            return status["phase"], status["component"], status["revision"], status["percent"]
        self.assertEqual(state(), ("checking", "host", A, None))
        now = [1000.0]
        for module, name, stand_in in ((time, "monotonic", lambda: now[0]), (mowbite_boot, "settled", lambda: None),
                                       (mowbite_boot, "confirmed", lambda: None)):
            self.addCleanup(setattr, module, name, getattr(module, name))
            setattr(module, name, stand_in)
        files.write_json(self.paths.host.pending, {**files.read_json(self.paths.host.pending), "broker": True})
        changes = []
        self.updater.on_change = lambda status: changes.append(
            (status["phase"], status["percent"], (status["last"] or {}).get("result")))
        settle = host_main.Settle(self.updater, types.SimpleNamespace(connected=False))
        for at, percent in ((0, 0), (0.7, 0), (30, 50), (30.7, 50), (59, 98), (61, 99), (90, 99)):
            now[0] = 1000.0 + at
            settle()
            self.assertEqual(state(), ("checking", "host", A, percent), at)
            # From here on the host may start again by itself: the start counts as long enough.
            self.assertEqual(settle.over, at >= mowbite_boot.SETTLE, at)
        self.assertEqual(changes, [("checking", percent, None) for percent in (0, 50, 98, 99)])
        # Over the time, but the broker is missing: still on trial, and still refused.
        self.bundle(B)
        self.updater.check()
        with self.assertRaises(updater.Refused):
            self.updater.start("os", B)
        changes.clear()
        settle.client.connected = True
        settle()
        self.assertEqual(state(), ("idle", None, None, None))
        # Never idle without the result.
        self.assertEqual(changes, [("checking", 99, "installed"), ("idle", None, "installed")])

    # The loop of a host that is not on trial tells nothing, neither in idle nor in the check of something else.
    def test_no_trial_no_progress(self):
        told = []
        self.updater.on_change = told.append
        for phase in (updater.IDLE, {**updater.IDLE, "phase": "checking", "component": "kernel"},
                      {**updater.IDLE, "phase": "unpacking", "component": "host"}):
            self.updater._phase = dict(phase)
            self.updater.check_progress("host", 30, 60)
            self.assertEqual((self.updater._phase, told), (phase, []))

    def test_no_confirmation_by_another_library(self):
        self.switch_to(A)
        self.assertFalse(self.new_host(None))
        self.assertTrue(os.path.lexists(self.paths.host.pending))

    def test_back_by_the_start_is_the_result(self):
        self.switch_to(A)
        files.write_json(self.paths.host_back, {"to": A, "from": None, "t": 1, "message": "no confirmation"})
        files.remove(self.paths.host.pending)
        files.remove(self.paths.host.current)
        self.assertFalse(self.new_host(None))
        last = self.updater.state["last"]
        self.assertEqual((last["result"], last["reason"], last["revision"]), ("rolled_back", "UNHEALTHY", A))
        self.updater.check()
        self.assertEqual(self.host()["available"]["blocked"]["result"], "rolled_back")
        self.assertFalse(os.path.exists(self.paths.host_back))

    def test_rollback_by_hand_to_the_seed(self):
        self.switch_to(A)
        self.new_host(A)
        self.updater.restart_self = lambda: None
        self.updater.rollback("host")
        self.updater.join()
        self.assertEqual(files.read_json(self.paths.host.pending)["by_hand_from"], A)
        self.assertFalse(os.path.lexists(self.paths.host.current))
        self.assertTrue(self.new_host(None))
        self.assertEqual(self.updater.state["components"]["host"]["blocked"][A]["reason"], "ROLLED_BACK_BY_HAND")
        self.assertEqual(self.host()["running"]["revision"], "5eed000")

    def test_nothing_installs_while_a_new_host_is_on_trial(self):
        self.switch_to(A)
        self.bundle(B)
        self.updater.check()
        with self.assertRaises(updater.Refused) as refused:
            self.updater.start("os", B)
        self.assertEqual(refused.exception.reason, "BUSY")

    def test_python_that_does_not_parse_is_refused(self):
        self.host_bundle(A, extra={"mowbite_host/broken.py": b"def (:\n"})
        self.updater.check()
        last = self.run_update("host", A)
        self.assertEqual((last["result"], last["reason"]), ("refused", "BAD_BUNDLE"))
        self.assertIn("broken.py", last["message"])
        self.assertFalse(os.path.lexists(self.paths.host.current))

    def test_not_older_than_the_seed(self):
        self.seed(10 ** 12)
        self.host_bundle(A)
        self.updater.check()
        self.assertIsNone(self.host()["available"])

    def test_host_comes_first_at_night(self):
        self.assertEqual(updater.AUTO_ORDER[0], "host")


if __name__ == "__main__":
    unittest.main()
