"""Tests of the app as a component of its own beside the OS: own or bundled, the way back, a cut in every step of a
switch; and of the planner that comes with the OS alone.

  python3 -I host/test/test_components.py
"""
import contextlib
import hashlib
import json
import os
import sys
import time
import unittest

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), ".."))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "boot"))
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from mowbite_host import Refused, bundle, files, gate, installer, origin, updater  # noqa: E402
from test_updater import A, B, Base  # noqa: E402

P1, P2 = "1111111", "2222222"
X, Y, Z = "d0d0d0d", "e0e0e0e", "f0f0f0f"
OS_META = {"api": 15, "api_break": 1, "planner_interface": 1, "planner_files_version": 1}


class Cut(BaseException):
    """The host is killed here: nothing after it runs."""


class ComponentBase(Base):
    def os_bundle(self, rev, **meta):
        return self.bundle(rev, **{**OS_META, **meta})

    def planner_bundle(self, rev, extra=None, **meta):
        return self.bundle(rev, component="planner", extra={"planner/local_setup.bash": b"", **(extra or {})},
                           **{"version": "2.0.0", "interface": 1, "files_version": 1, **meta})

    # An export of the app as the web server reads it; said: the version its version.json names.
    def app_bundle(self, rev, version="1.5.0", said=None, extra=None, modes=None, **meta):
        export = {"app/index.html": b"<html></html>", "app/_next/static/a.js": b"1",
                  "app/version.json": json.dumps({"version": said or version, "level": 1}).encode(), **(extra or {})}
        return self.bundle(rev, component="app", extra=export, modes=modes,
                           **{"version": version, "api": {"min": 14, "max": 15}, **meta})

    def install(self, component, rev, **meta):
        getattr(self, f"{component}_bundle")(rev, **meta)
        self.updater.check()
        return self.run_update(component, rev)

    def installed(self, component, rev, **meta):
        last = self.install(component, rev, **meta)
        self.assertEqual((last["result"], last["component"]), ("installed", component), last)

    def link(self, component, name):
        return files.link_target(getattr(self.paths.places[component], name))

    def links(self, component):
        return tuple(self.link(component, name) for name in ("current", "previous", "active"))

    def entry(self, component):
        return next(c for c in self.updater.status()["components"] if c["id"] == component)

    def blocked(self, component="os"):
        return self.updater.state["components"][component]["blocked"]

    def checkpoint(self, **fields):
        self.write(self.paths.checkpoint, json.dumps({"version": 1, "job_id": "j1", "area": 0, "area_id": "a",
                                                      "path": 0, "index": 0, "fingerprint": "f", **fields}))

    def rollback(self, component, **kwargs):
        self.updater.rollback(component, **kwargs)
        return self.updater.join()


class AppTest(ComponentBase):
    def setUp(self):
        super().setUp()
        self.installed("os", A)

    # Decision S1: only files change, so neither mowing nor an emergency nor a restart hold wait for it.
    def test_installs_while_the_os_mows_without_touching_it(self):
        self.fake.session(state="MOWING", emergency=True, charging=False)
        self.write(self.paths.restart_hold, "{}")
        starts, holds = self.fake.starts, list(self.fake.holds)
        phases = []
        self.updater.on_change = lambda status: phases.append((status["phase"], self.updater.os_switching()))
        self.installed("app", X)
        self.assertEqual(self.links("app"), (X, None, X))
        # Not stopped, not started, and no word about a hold to it.
        self.assertEqual((self.fake.running, self.fake.starts, self.fake.stops, self.fake.holds),
                         (True, starts, 0, holds))
        self.assertFalse(os.path.exists(self.paths.hold))
        self.assertIn(("switching", False), phases)
        entry = self.entry("app")
        self.assertEqual((entry["source"], entry["own_skipped"], entry["running"]["revision"],
                          entry["running"]["version"]), ("own", None, X, "1.5.0"))
        self.assertIsInstance(entry["installed_at"], int)

    def test_installs_while_the_os_is_stopped(self):
        self.fake.stop()
        self.installed("app", X)
        self.assertFalse(self.fake.running)

    def test_bundled_until_an_own_one_is_installed(self):
        self.installed("os", B, bundled={"app": {"revision": "abcdef0", "version": "1.4.2", "serial": 5}})
        entry = self.entry("app")
        self.assertEqual((entry["source"], entry["running"], entry["previous"], entry["own_skipped"]),
                         ("bundled", {"revision": "abcdef0", "date": 5, "version": "1.4.2"}, None, None))
        self.assertNotIn("source", self.entry("os"))
        self.assertIsNone(self.entry("os")["running"]["version"])
        self.installed("app", X)
        # Without an own one before it, back is the one of the OS.
        self.assertEqual(self.entry("app")["previous"]["revision"], "abcdef0")

    def test_version_of_the_export_has_to_be_the_one_of_the_bundle(self):
        last = self.install("app", X, said="1.4.9")
        self.assertEqual((last["result"], last["reason"]), ("rolled_back", "UNHEALTHY"), last)
        self.assertEqual(self.links("app"), (None, None, None))
        self.assertEqual(self.blocked("app")[X]["result"], "rolled_back")
        self.assertEqual(os.listdir(self.paths.places["app"].opt), [])

    def test_unhealthy_goes_back_to_the_own_one_before(self):
        self.installed("app", X)
        last = self.install("app", Y, extra={"app/index.html": b""}, modes={"app/index.html": 0o600})
        self.assertEqual((last["result"], last["reason"]), ("rolled_back", "UNHEALTHY"), last)
        self.assertIn("not readable for the web server: app/index.html", last["message"])
        self.assertEqual(self.links("app"), (X, None, X))

    def test_export_without_its_page_is_no_bundle(self):
        self.bundle(X, component="app", version="1.5.0", api={"min": 14, "max": 15})
        self.app_bundle(Y, api={"min": 15, "max": 14})
        self.updater.check()
        self.assertIsNone(self.entry("app")["available"])

    def test_has_to_go_with_the_os(self):
        for meta, reason in (({"api": {"min": 14, "max": 15, "break": 2}}, "APP_API_BREAK"),
                             ({"api": {"min": 13, "max": 14}}, "APP_TOO_OLD"),
                             ({"api": {"min": 16, "max": 16}}, "OS_TOO_OLD")):
            last = self.install("app", X, **meta)
            self.assertEqual((last["result"], last["reason"]), ("refused", reason), last)
            self.assertEqual(self.links("app"), (None, None, None))
            # Shown from the bundles, not kept: with another OS it may fit.
            self.assertEqual(self.entry("app")["available"]["blocked"], {"reason": reason, "t": None})
            self.assertEqual(self.blocked("app"), {})
        self.installed("os", B, api=16)
        self.assertIsNone(self.entry("app")["available"]["blocked"])
        self.assertEqual(self.run_update("app", X)["result"], "installed")

    # With break, max is shown only: an app of max 14 runs beside an OS of api 15 of its break.
    def test_with_break_max_is_shown_only(self):
        self.assertEqual(self.install("app", X, api={"min": 14, "max": 14, "break": 1})["result"], "installed")
        self.assertEqual(self.install("app", Y, api={"min": 14, "break": 1})["result"], "installed")

    def test_machine_code_refused(self):
        last = self.install("app", X, extra={"app/_next/static/tool": b"\x7fELF" + bytes(60)})
        self.assertEqual((last["result"], last["reason"]), ("refused", "BAD_BUNDLE"), last)
        self.assertIn("app/_next/static/tool", last["message"])
        self.assertEqual(self.blocked("app")[X]["reason"], "BAD_BUNDLE")
        self.assertEqual(os.listdir(self.paths.places["app"].opt), [])

    def test_serial_of_its_own(self):
        self.installed("os", B, serial=9000, bundled={"app": {"revision": "abcdef0", "version": "1.4.2",
                                                              "serial": 500}})
        # Older than the OS and newer than the app it brings along: kept and offered.
        kept = self.app_bundle(X, serial=600)
        gone = self.app_bundle(Y, serial=500)
        self.updater.check()
        self.assertTrue(os.path.exists(kept))
        self.assertFalse(os.path.exists(gone))
        self.assertEqual(self.entry("app")["available"]["revision"], X)
        self.assertEqual(self.run_update("app")["result"], "installed")
        # Given by hand, one not newer than the installed one is refused.
        old = self.app_bundle(Z, serial=600, folder=self.root)
        self.updater.offer({"component": "app", "revision": Z, "serial": 600, "path": old})
        last = self.run_update("app", Z)
        self.assertEqual((last["result"], last["reason"]), ("refused", "OLD_SERIAL"), last)

    def test_three_kept_in_its_own_place(self):
        self.installed("os", B)
        for rev in (X, Y, Z):
            self.installed("app", rev)
        self.assertEqual(sorted(os.listdir(self.paths.places["app"].opt)),
                         sorted([X, Y, Z, "active", "before_previous", "current", "previous"]))
        self.assertEqual(sorted(os.listdir(self.paths.os.opt)), sorted([A, B, "current", "previous"]))

    def test_back_and_forth_between_own_and_bundled(self):
        with self.assertRaises(Refused) as caught:
            self.updater.rollback("app")
        self.assertEqual(caught.exception.reason, "NO_PREVIOUS")
        self.installed("app", X)
        last = self.rollback("app")
        self.assertEqual((last["result"], last["revision"], last["component"]), ("installed", None, "app"), last)
        self.assertEqual(self.links("app"), (None, X, None))
        self.assertEqual(self.blocked("app")[X]["reason"], "ROLLED_BACK_BY_HAND")
        self.assertEqual(self.entry("app")["previous"]["revision"], X)
        self.assertEqual(self.rollback("app")["revision"], X)
        self.assertEqual(self.links("app"), (X, None, X))
        self.installed("app", Y)
        self.assertEqual(self.rollback("app")["revision"], X)
        self.assertEqual(self.links("app"), (X, Y, X))

    # The bundled one counts as an installation: beside two own ones it is the third.
    def test_two_back_over_the_bundled_one(self):
        kept = lambda: tuple(one and one["revision"] for one in map(self.entry("app").get, (
            "running", "previous", "before_previous")))
        bundled = "abcdef0"
        self.installed("os", B, serial=9000, bundled={"app": {"revision": bundled, "version": "1.4.2", "serial": 500}})
        self.assertEqual(kept(), (bundled, None, None))
        self.installed("app", X)
        self.assertEqual(kept(), (X, bundled, None))
        self.installed("app", Y)
        self.assertEqual(kept(), (Y, X, bundled))
        self.updater.rollback("app", bundled)
        self.assertEqual(self.updater.join()["result"], "installed")
        self.assertEqual(kept(), (bundled, Y, X))
        self.assertEqual(set(self.blocked("app")), {X, Y})
        self.updater.rollback("app", X)
        self.updater.join()
        self.assertEqual(kept(), (X, bundled, Y))
        with self.assertRaises(Refused) as caught:
            self.updater.rollback("app", X)
        self.assertEqual(caught.exception.reason, "UNKNOWN_REVISION")

    # One the OS leaves aside is not told as the one that runs.
    def test_back_to_an_own_one_older_than_the_bundled_one(self):
        self.installed("app", X)
        self.installed("app", Y)
        self.installed("os", B, serial=9000, bundled={"app": {
            "revision": "abcdef0", "version": "1.4.2", "serial": self.updater.installers["app"].meta_of(X)["serial"]}})
        self.assertEqual(self.entry("app")["source"], "own")
        last = self.rollback("app", revision=X)
        self.assertEqual((last["result"], last["revision"]), ("installed", None), last)
        self.assertIn("OLD_SERIAL", last["message"])
        entry = self.entry("app")
        self.assertEqual((entry["source"], entry["running"]["revision"], entry["own_skipped"]),
                         ("bundled", "abcdef0", {"revision": X, "reason": "OLD_SERIAL"}))

    def test_never_with_an_unfinished_switch(self):
        self.write(self.paths.os.pending, "{}")
        last = self.install("app", X)
        self.assertEqual((last["result"], last["reason"]), ("refused", "UNFINISHED"), last)


class OwnPlannerTest(ComponentBase):
    """The planner comes with the OS alone: a bundle of it is left out, and one a host from before installed goes."""

    def setUp(self):
        super().setUp()
        self.installed("os", A)

    # As a host from before leaves its folder, P1 in use.
    def own_planner(self, pending=False):
        for revision in (P1, P2):
            self.write(os.path.join(self.paths.own_planner, revision, "planner", "local_setup.bash"), "")
        for name, revision in (("previous", P2), ("current", P1), ("active", P1)):
            files.set_link(os.path.join(self.paths.own_planner, name), revision)
        if pending:
            self.write(os.path.join(self.paths.own_planner, "pending"), json.dumps({"to": P1, "from": P2, "ran": True}))

    def left(self):
        return sorted(os.listdir(self.paths.own_planner))

    def test_a_bundle_of_it_is_left_out(self):
        path = self.planner_bundle(P1)
        self.updater.check()
        self.assertEqual([c["id"] for c in self.updater.status()["components"]], ["os", "app", "host"])
        self.assertFalse(os.path.exists(path))
        for call in (self.updater.start, self.updater.rollback):
            with self.assertRaises(Refused) as refused:
                call("planner")
            self.assertEqual(refused.exception.reason, "INVALID")

    def test_it_stays_until_the_os_switches(self):
        self.own_planner()
        self.fake.restart()
        self.updater.recover()
        self.installed("app", X)
        self.assertEqual((self.fake.planner, self.left()), (P1, sorted([P1, P2, "active", "current", "previous"])))
        seen = {}
        start, stop = self.fake.start, self.fake.stop
        self.fake.stop = lambda: (seen.update(stop=self.left()), stop())
        self.fake.start = lambda: (seen.update(start=self.left()), start())[1]
        self.installed("os", B)
        self.assertEqual((len(seen["stop"]), seen["start"], self.fake.planner), (5, [], None))

    def test_the_os_goes_back_without_it(self):
        self.own_planner()
        self.fake.broken.add(B)
        self.assertEqual(self.install("os", B)["result"], "rolled_back")
        self.assertEqual((self.link("os", "current"), self.fake.running, self.fake.planner, self.left()),
                         (A, True, None, []))

    def test_one_cut_off_in_its_switch_goes_before_the_os_starts(self):
        self.own_planner(pending=True)
        # An OS that runs may use it.
        self.updater.recover()
        self.assertEqual(len(self.left()), 6)
        self.fake.stop()
        self.updater.recover()
        self.assertEqual(self.left(), [])

    def test_one_that_cannot_go_stops_no_update(self):
        self.own_planner()
        remove = files.remove

        def refuse(path):
            if path.startswith(self.paths.own_planner):
                raise OSError(5, "Input/output error")
            remove(path)
        files.remove = refuse
        try:
            self.installed("os", B)
        finally:
            files.remove = remove


class GateTest(ComponentBase):
    def setUp(self):
        super().setUp()
        self.installed("os", A)

    def test_smaller_limit_than_the_os(self):
        limits = dict(bundle.MAX_BUNDLE)
        bundle.MAX_BUNDLE.update(app=600, os=10 ** 6)
        try:
            padding = {"app/pad": os.urandom(2000)}
            self.app_bundle(X, extra=padding)
            self.os_bundle(B, extra=padding)
            self.updater.check()
        finally:
            bundle.MAX_BUNDLE.update(limits)
        self.assertIsNone(self.entry("app")["available"])
        self.assertEqual(self.entry("os")["available"]["revision"], B)

    def test_what_counts_as_an_open_job(self):
        self.assertFalse(gate.job_open(self.paths))
        for fields, is_open in (({}, False), ({"index": 1}, True), ({"path": 2}, True), ({"area": 1}, True),
                                ({"version": 2}, True), ({"index": None}, True), ({"index": True}, True),
                                # A job with tasks: on at the second one although the area there is the first,
                                # not at the first one wherever its area is in the map.
                                ({"tasks": ["b", "a"], "task": 1}, True), ({"tasks": ["a"], "task": 0}, False),
                                ({"tasks": ["b"], "task": 0, "area": 1}, False), ({"tasks": ["a"]}, True)):
            self.checkpoint(**fields)
            self.assertEqual(gate.job_open(self.paths), is_open, fields)
        self.write(self.paths.checkpoint, "{ half")
        self.assertTrue(gate.job_open(self.paths))
        os.remove(self.paths.checkpoint)
        os.symlink(self.paths.session, self.paths.checkpoint)
        self.assertTrue(gate.job_open(self.paths))

    # The kernel, the base system and the firmware wait for the end of the job, the OS and the app do not.
    def test_an_open_job_closes_the_gate_of_a_restart_only(self):
        self.checkpoint(index=40)
        self.assertEqual(self.updater._closed(True, True)[0], "JOB_OPEN")
        self.assertIsNone(self.updater._closed(False, True))
        self.assertEqual(self.install("app", X)["result"], "installed")
        self.assertEqual(self.install("os", B)["result"], "installed")
        # The host drops nothing.
        self.assertEqual(files.read_json(self.paths.checkpoint)["index"], 40)

    # A job that begins while the hold is asked for: no restart, and the hold is given back.
    def test_job_begun_before_the_hold_was_granted(self):
        request_hold = self.fake.request_hold

        def begin_and_grant(seconds):
            self.checkpoint(index=1)
            request_hold(seconds)
        self.fake.request_hold = begin_and_grant
        self.assertEqual(self.updater._ask_hold(True)[0], "JOB_OPEN")
        self.assertEqual(self.fake.holds[-1], 0)


class FirstInstallTest(ComponentBase):
    """A mower whose OS was never installed takes os and app from the inbox at once."""

    def first(self):
        self.updater._first_at = 0.0
        self.updater.state["last"] = None
        self.updater.first_install()
        return self.updater.join()

    # An installer from before brings a bundle of the planner as well.
    def test_os_and_app_in_turn_without_window_or_clock(self):
        self.assertFalse(self.updater.clock_ok())
        self.assertFalse(self.updater.state["auto"]["enabled"])
        self.os_bundle(A, **OS_META)
        self.planner_bundle(P1)
        self.app_bundle(X)
        for component in ("os", "app"):
            last = self.first()
            self.assertEqual((last["result"], last["component"]), ("installed", component), last)
            self.assertTrue(self.updater.state["first"])
        self.assertIsNone(self.first())
        self.assertFalse(self.updater.state["first"])

    def test_an_installed_mower_waits_for_the_night(self):
        self.installed("os", A, **OS_META)
        self.os_bundle(B, **OS_META)
        self.assertIsNone(self.first())
        self.assertFalse(self.updater.busy())

    def test_a_failed_first_install_is_not_tried_again(self):
        self.fake.broken.add(A)
        self.os_bundle(A, **OS_META)
        self.assertEqual(self.first()["result"], "failed")
        self.assertIn(A, self.blocked())
        self.assertIsNone(self.first())
        self.assertFalse(self.updater.state["first"])

    # Any result but installed counts as a try: a failure that blocks nothing (INTERNAL) ends in giving up as well.
    def test_a_first_install_that_keeps_failing_gives_up(self):
        self.os_bundle(A, **OS_META)

        def broken(*args):
            raise RuntimeError("disk")
        self.updater._unpack = broken
        for _ in range(3 * updater.FIRST_TRIES):
            self.updater._first_at = 0.0
            self.updater.first_install()
            self.updater.join()
        self.assertEqual(self.updater.state["last"]["reason"], "INTERNAL")
        self.assertFalse(self.updater.state["first"])
        self.assertTrue(self.updater._first_given_up)

    # A gate that stays closed: a growing pause, then the first installation gives up and leaves the mower free.
    def test_a_closed_gate_pauses_and_then_gives_up(self):
        self.os_bundle(A, **OS_META)
        self.fake.state = "activating"
        started, start = [], self.updater.start
        self.updater.start = lambda *args, **kwargs: (started.append(args[0]), start(*args, **kwargs))[1]
        pauses = []
        for _ in range(3 * updater.FIRST_TRIES):
            self.updater._first_at = 0.0
            before = time.monotonic()
            self.updater.first_install()
            self.updater.join()
            if self.updater._first_at - before > 1.5 * updater.FIRST_EVERY:
                pauses.append(round((self.updater._first_at - before) / updater.FIRST_EVERY))
        self.assertEqual(started, ["os"] * updater.FIRST_TRIES)
        self.assertEqual(pauses, [2 ** n for n in range(1, updater.FIRST_TRIES)])
        self.assertEqual(self.updater.state["last"]["reason"], "BUSY")
        self.assertFalse(self.updater.state["first"])
        self.assertFalse(self.updater.busy())

    # Only what the installer brought: a newer bundle from the net waits for the night.
    def test_only_from_the_inbox(self):
        self.os_bundle(A, **OS_META)
        self.updater.check()
        inbox = next(c for c in self.updater._candidates if c["revision"] == A)

        class Net:
            listed, download = (), None

            def candidates(self, channel):
                return [{**inbox, "revision": B, "serial": inbox["serial"] + 1, "from": "net"}]

            def prune(self, found, serial_of):
                return found

            def busy(self):
                return False
        self.updater.net = Net()
        last = self.first()
        self.assertEqual((last["result"], last["revision"]), ("installed", A), last)

    # A restart hold or a crash mark left on /userdata from the system before: without an OS nobody could release
    # them, so they do not close the gate; the hold stays for the OS that starts.
    def test_a_restart_hold_or_crash_from_before_does_not_stop_it(self):
        self.write(self.paths.restart_hold, "{}")
        self.write(self.paths.crash, "")
        self.assertEqual(gate.before_hold(self.paths, False)[0], "EMERGENCY")
        self.os_bundle(A, **OS_META)
        last = self.first()
        self.assertEqual((last["result"], last["component"]), ("installed", "os"), last)
        self.assertTrue(os.path.exists(self.paths.restart_hold))

    def test_it_looks_at_most_every_few_seconds(self):
        self.updater.first_install()
        self.os_bundle(A, **OS_META)
        self.updater.first_install()
        self.assertFalse(self.updater.busy())
        self.assertIsNone(self.updater.state["last"])


class SettleTest(ComponentBase):
    def setUp(self):
        super().setUp()
        self.installed("os", A)
        self.installed("app", X)

    def test_own_one_left_aside_by_an_os_it_does_not_go_with(self):
        self.installed("os", B, api=16)
        self.assertEqual(self.links("app"), (X, None, None))
        app = self.entry("app")
        self.assertEqual((app["source"], app["own_skipped"]), ("bundled", {"revision": X, "reason": "APP_TOO_OLD"}))
        # Back at the OS it goes with it is used again.
        self.assertEqual(self.rollback("os")["result"], "installed")
        self.assertEqual(self.links("app"), (X, None, X))
        self.assertEqual((self.entry("app")["source"], self.entry("app")["own_skipped"]), ("own", None))

    def test_os_that_brings_a_newer_one_along(self):
        self.installed("os", B, bundled={"app": {"revision": "abcdef2", "version": "1.6.0", "serial": 10 ** 6}})
        entry = self.entry("app")
        self.assertEqual((entry["source"], entry["own_skipped"]["reason"], entry["running"]["revision"]),
                         ("bundled", "OLD_SERIAL", "abcdef2"))
        # What comes now has to be newer than the one the OS brings along.
        self.app_bundle(Y)
        self.updater.check()
        self.assertIsNone(self.entry("app")["available"])

    def test_unhealthy_os_goes_back_and_the_own_one_with_it(self):
        self.fake.broken.add(B)
        self.assertEqual(self.install("os", B, api=16)["result"], "rolled_back")
        self.assertEqual((self.link("os", "current"), self.links("app")), (A, (X, None, X)))

    def test_same_files_same_links(self):
        os.remove(self.paths.places["app"].active)
        os.symlink("0000000", self.paths.places["app"].active + ".new")
        installer.settle(self.paths)
        installer.settle(self.paths)
        self.assertEqual(self.links("app"), (X, None, X))
        # Without an OS nothing own is used.
        os.remove(self.paths.os.current)
        installer.settle(self.paths)
        self.assertEqual(self.links("app"), (X, None, None))


class CutTest(ComponentBase):
    """A kill of the host in each step of a switch, then its next start."""

    def setUp(self):
        super().setUp()
        self.installed("os", A)

    @contextlib.contextmanager
    def cut_at(self, step, switching):
        def cut(*args):
            raise Cut()
        set_link, settle = files.set_link, installer.settle

        def cut_link(link, target):
            if link == switching.place.current:
                raise Cut()
            set_link(link, target)
        holder, name, stand_in = {"stop": (self.fake, "stop", cut), "link": (files, "set_link", cut_link),
                                  "settle": (installer, "settle", cut), "start": (self.fake, "start", cut),
                                  "health": (switching.health, "wait_healthy", cut)}[step]
        setattr(holder, name, stand_in)
        try:
            yield
        finally:
            if holder in (files, installer):
                files.set_link, installer.settle = set_link, settle
            else:
                delattr(holder, name)

    # A switch of component to rev cut at step, then a host that starts: the last result it leaves.
    def cut_and_recover(self, component, rev, step):
        with self.cut_at(step, self.updater.installers[component]):
            with self.assertRaises(Cut):
                self.updater.installers[component].switch(rev)
        self.assertTrue(os.path.exists(self.paths.places[component].pending), step)
        again = updater.Updater(self.paths, self.fake, self.updater.installer.health, origin.Inbox(self.paths),
                                self.fake)
        again.recover(start_stopped=True)
        installer.settle(self.paths)
        self.assertFalse(gate.unfinished(self.paths), step)
        last = again.state["last"]
        self.assertEqual((last["result"], last["reason"], last["component"], last["revision"]),
                         ("failed", "INTERRUPTED", component, rev), step)

    def test_app(self):
        self.installed("app", X)
        self.installed("app", Y)
        self.rollback("app")
        starts = self.fake.starts
        for before in (X, None):
            if before is None:
                os.remove(self.paths.places["app"].previous)
                self.updater.installers["app"]._set_current(None)
            for step in ("link", "settle", "health"):
                with self.subTest(before=before, step=step):
                    self.cut_and_recover("app", Y, step)
                    self.assertEqual((self.link("app", "current"), self.link("app", "active")), (before, before))
        self.assertEqual((self.fake.running, self.fake.starts, self.fake.stops), (True, starts, 0))

    # The new OS does not go with the own app; cut before active followed, the old OS finds its app again.
    def test_os_with_an_own_app(self):
        self.installed("app", X)
        self.installed("os", B, api=16)
        self.rollback("os")
        for step in ("stop", "link", "settle", "start", "health"):
            with self.subTest(step=step):
                self.cut_and_recover("os", B, step)
                self.assertEqual((self.link("os", "current"), self.links("app")[::2]), (A, (X, X)))
                self.assertTrue(self.fake.running)

    def test_before_without_its_folder_leaves_the_os_off(self):
        files.write_json(self.paths.os.pending, {"to": B, "from": "0000000", "ran": True})
        self.fake.stop()
        starts = self.fake.starts
        self.updater.recover(start_stopped=True)
        self.assertEqual((self.link("os", "current"), self.fake.starts), (None, starts))


class InboxTest(ComponentBase):
    def test_unknown_component_stays_and_is_no_candidate(self):
        self.installed("os", A)
        path = self.bundle(B, component="camera")
        self.updater.check()
        self.assertTrue(os.path.exists(path))
        self.assertEqual([c["available"] for c in self.updater.status()["components"]], [None] * 3)

    def test_index_names_what_goes_with_the_os(self):
        self.installed("os", A)
        path = self.app_bundle(X, api={"min": 16, "max": 16})
        with open(path, "rb") as f:
            data = f.read()
        entry = {"component": "app", "revision": X, "serial": self.serial, "size": len(data),
                 "sha256": hashlib.sha256(data).hexdigest(), "file": os.path.basename(path),
                 "version": "1.5.0", "api": {"min": 16, "max": 16}}
        index = os.path.join(self.paths.inbox, origin.INDEX)
        with open(index, "w") as f:
            json.dump({"bundles": [entry, {**entry, "component": "host"}]}, f)
        self.sign(index, "mowbite-index")
        self.updater.check()
        self.assertEqual(self.entry("app")["available"]["blocked"], {"reason": "OS_TOO_OLD", "t": None})
        self.assertTrue(os.path.exists(path))


class AutoTest(ComponentBase):
    def setUp(self):
        super().setUp()
        self.write(self.paths.prefix + "/run/systemd/timesync/synchronized", "")
        self.installed("os", A)
        self.updater.set_auto(True, "00:00", "23:59")
        self.updater.remember_app("1.5.0")

    def tick(self, now):
        self.updater.state["last"] = None
        self.updater.tick(now)
        return self.updater.join() or {}

    def test_app_then_os(self):
        self.os_bundle(B)
        self.planner_bundle(P1)
        self.app_bundle(X)
        now = time.time()
        self.assertEqual([self.tick(now + n).get("component") for n in range(3)], ["app", "os", None])
        self.assertEqual((self.link("os", "current"), self.links("app")), (B, (X, None, X)))

    # A revision tried this night does not hold up the components after it.
    def test_tried_one_lets_the_next_have_its_turn(self):
        self.app_bundle(X)
        self.os_bundle(B)
        unpack = self.updater._unpack

        def broken(component, *args):
            if component == "app":
                raise RuntimeError("disk")
            unpack(component, *args)
        self.updater._unpack = broken
        now = time.time()
        last = self.tick(now)
        self.assertEqual((last["component"], last["reason"]), ("app", "INTERNAL"))
        last = self.tick(now + 300)
        self.assertEqual((last["component"], last["result"]), ("os", "installed"))
        self.assertEqual(self.tick(now + 600), {})

    def test_what_does_not_go_with_the_os_is_not_tried(self):
        self.app_bundle(X, api={"min": 16, "max": 16})
        self.assertEqual(self.tick(time.time()), {})
        self.assertIsNone(self.updater.state["components"]["app"]["auto_tried"])

    def test_os_stopped_by_hand_stays_the_app_updates(self):
        self.fake.stop()
        self.os_bundle(B)
        self.app_bundle(X)
        now = time.time()
        self.assertEqual(self.tick(now).get("component"), "app")
        self.assertEqual(self.tick(now + 300), {})
        self.assertEqual((self.fake.running, self.link("os", "current")), (False, A))


if __name__ == "__main__":
    unittest.main()
