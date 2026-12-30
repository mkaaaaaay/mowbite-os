"""Tests of kernel updates over the app (kernel_update.py): the gate, the hold over the restarts, confirm and the way
back, against a stand-in for kernel-write and its starter.

  python3 -I host/test/test_kernel_update.py
"""
import io
import json
import os
import shutil
import sys
import tarfile
import threading
import time
import unittest
from unittest import mock

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), ".."))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "boot"))
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from mowbite_host import Refused, bundle, cli, compat, files, installer, kernel, kernel_update, origin, updater  # noqa: E402
from test_updater import A, B, Base, FakeOs  # noqa: E402

PLATFORM = os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "platform", "tron", "rootfs")
KERNEL_RULES = os.path.join(PLATFORM, "..", "kernel")
K11, K12, K13 = "6.12.69-11-mowbite", "6.12.69-12-mowbite", "6.12.69-13-mowbite"
VENDOR = "5.10.209"


class FakeTron:
    """kernel-write and systemctl as command.run, and the starter of a restart: boot holds the fixed kernel, recovery
    the selected one; refuse {step: code} makes a step fail, late {step: code} after it did its work, start_reason
    the starter keep the fixed kernel."""

    def __init__(self):
        self.boot = self.running = K11
        self.selection = None
        self.state = None
        self.start = None
        self.vendor_exit = True
        self.calls = []
        self.reboots = 0
        self.reboot_code = 0
        self.refuse = {}
        self.late = {}
        self.timeouts = {}
        self.start_reason = None
        self.board = None

    def __call__(self, argv, timeout=30, **_):
        if argv[0] == "systemctl":
            self.reboots += 1
            return self.reboot_code, "", "" if self.reboot_code == 0 else "no bus"
        step = argv[1]
        self.calls.append(step)
        self.timeouts[step] = timeout
        if step in self.refuse:
            return 1, json.dumps({"error": self.refuse[step], "message": "refused in the test"}), ""
        why = getattr(self, "_" + step)(*argv[2:]) or self.late.get(step)
        if why:
            return 1, json.dumps({"error": why, "message": "refused"}), ""
        return 0, json.dumps(self.answer()), ""

    def answer(self):
        return {"running": self.running, "boot": self.boot, "vendor_exit": self.vendor_exit, "state": self.state,
                "selection": self.selection and dict(self.selection), "start": self.start, "board": self.board}

    def _status(self):
        return None

    def _stage(self, package):
        if not os.path.isfile(package + ".sig"):
            return "PACKAGE"
        with tarfile.open(package) as tar:
            release = json.load(tar.extractfile("kernel.json"))["release"]
        if release in (self.running, self.boot):
            return "SAME_KERNEL"
        self.state = {"release": release, "replaced": self.selection and self.selection["release"],
                      "step": "staged", "recovery": "old"}
        return None

    def _recovery(self):
        if self.state is None:
            return "NO_STAGE"
        self.selection = {"release": self.state["release"], "left": 1, "confirmed": False}
        self.state["recovery"] = "new"
        self.vendor_exit = False
        return None

    def _confirm(self):
        if self.selection is None or self.selection["release"] != self.running:
            return "NOT_SELECTED"
        self.selection.update(left=3, confirmed=True)
        return None

    def _deselect(self):
        self.selection = None
        return None

    def _cleanup(self):
        selection = self.selection
        if (self.state and selection and selection["release"] == self.state["release"] != self.running
                and not selection["confirmed"]):
            return "ORDER"
        self.state = None
        return None

    # The mower starts again: what the starter decides under the fixed kernel.
    def restart(self):
        selection = self.selection
        note = {"decision": "boot", "reason": None, "running": self.boot,
                "selected": selection and selection["release"], "left": selection and selection["left"]}
        self.running = self.boot
        if selection is None:
            note["reason"] = "NO_SELECTION"
        elif self.start_reason:
            note["reason"] = self.start_reason
        elif selection["left"] < 1:
            note["reason"] = "COUNT_EXHAUSTED"
        else:
            selection["left"] -= 1
            self.running = selection["release"]
            note.update(decision="selected", running=self.running, left=selection["left"])
        self.start = note


class BootedOs(FakeOs):
    """Its session names the boot the mower is in."""

    boot = "b1"

    def session(self, **fields):
        super().session(**{"boot_id": self.boot, **fields})


class KernelBase(Base):
    def setUp(self):
        self.addCleanup(os.umask, os.umask(0o022))
        super().setUp()
        self.fake = BootedOs(self.paths)
        self.tron = FakeTron()
        self.write(self.paths.device_tree, "rockchip,rk3588\0")
        self.write(self.paths.env_files[-1], "MOWBITE_PLATFORM=tron\n")
        self.write(self.paths.osrelease, K11 + "\n")
        self.write(self.paths.kernel_write, "#!/bin/sh\n")
        os.chmod(self.paths.kernel_write, 0o755)
        # A host without base systems over the app.
        self.paths.base_write = os.path.join(self.root, "base_write.py")
        namespaces = "mowbite-os,mowbite-planner,mowbite-app,mowbite-host,mowbite-index,mowbite-kernel"
        self.write(self.paths.signers, f'mowbite namespaces="{namespaces}" {self.public()}\n')
        self.paths.kernel_checks = os.path.join(self.root, "checks.json")
        self.write(self.paths.kernel_checks, json.dumps({"mcu": {"all": ["/sys/mcu"]}, "wlan": {"all": ["/sys/wlan"]}}))
        self.paths.kernel_update = os.path.join(self.root, "update.json")
        for seen in ("mcu", "wlan"):
            self.write(self.paths.prefix + "/sys/" + seen, "")
        self.write(self.paths.uptime, "90.00 50.00\n")
        os.makedirs(self.paths.data, exist_ok=True)
        os.makedirs(self.paths.os.of(A))
        os.symlink(A, self.paths.os.current)
        self.os_api(compat.KERNEL_API)
        self.power = (80.0, True)
        self.events = []
        self.told = []
        self.waits = (*self.waits, kernel_update.RESTART_AFTER, kernel_update.START_WAIT, kernel_update.START_EVERY)
        kernel_update.RESTART_AFTER, kernel_update.START_WAIT, kernel_update.START_EVERY = 0.0, 0.3, 0.05
        self.fake.start()
        self.updater = self.host()

    # The OS that runs speaks api, None: its bundle names none.
    def os_api(self, api):
        self.fake.api = api or 0
        self.write(os.path.join(self.paths.os.of(A), "bundle.json"), json.dumps({} if api is None else {"api": api}))

    def tearDown(self):
        kernel_update.RESTART_AFTER, kernel_update.START_WAIT, kernel_update.START_EVERY = self.waits[3:]
        self.waits = self.waits[:3]
        super().tearDown()

    def public(self):
        with open(self.key + ".pub") as f:
            return " ".join(f.read().split()[:2])

    # A start of mowbite-host on this mower.
    def host(self):
        health = installer.Health(self.paths, self.fake, wait=0, stable=0, every=0)
        tool = updater.Updater(self.paths, self.fake, health, origin.Inbox(self.paths), self.fake,
                               on_change=self.told.append)
        tool.gate_wait = 0
        tool.run = self.tron
        tool.power = lambda: self.power
        tool.connected = lambda: True
        tool.on_event = self.events.append
        return tool

    # A signed kernel package of release in the inbox; files: other members than the three, said: other kernel.json.
    def package(self, release, files_in=None, said=None, namespace="mowbite-kernel"):
        members = {"boot.itb": b"itb " + release.encode(), "modules.tar": b"modules"}
        meta = {"schema": 1, "platform": "tron", "release": release, "inputs": "x", "approved": {},
                "boot_itb": {"size": len(members["boot.itb"]), "sha256": "0" * 64},
                "modules_tar": {"size": len(members["modules.tar"]), "sha256": "0" * 64}, **(said or {})}
        members["kernel.json"] = json.dumps(meta).encode()
        members.update(files_in or {})
        path = os.path.join(self.paths.inbox, f"mowbite-kernel-{release}.tar.gz")
        with tarfile.open(path, "w:gz") as tar:
            for name, data in sorted(members.items()):
                info = tarfile.TarInfo(name)
                info.size = len(data)
                tar.addfile(info, io.BytesIO(data))
        self.sign(path, namespace)
        return path

    def shown(self, tool=None):
        return (tool or self.updater).status()["kernel"]

    def install(self, release=K12, **kwargs):
        self.package(release)
        self.updater.check(fetch=True)
        self.updater.start_kernel(**{"confirm": True, **kwargs})
        return self.updater.join()

    # The mower restarts: the starter decides, the OS starts as mowbite-update recover leaves it, a new host begins.
    def restart(self, os_runs=True):
        self.tron.restart()
        self.write(self.paths.osrelease, self.tron.running + "\n")
        # /run is empty after a restart; the starter marks a selected kernel that is not confirmed.
        files.remove(self.paths.kernel_trial_mark)
        selection = self.tron.selection
        if isinstance(self.tron, FakeTron) and selection and self.tron.running == selection["release"]:
            if not selection["confirmed"]:
                self.write(self.paths.kernel_trial_mark, json.dumps({"release": self.tron.running}))
        self.fake.stop()
        self.fake.boot += "+"
        self.write(self.paths.boot_id, self.fake.boot + "\n")
        self.updater = self.host()
        self.updater.kernel_at_boot()
        if os_runs:
            self.fake.start()
        return self.updater

    # The main loop of the new host until its worker ended; the last result.
    def settle(self):
        self.updater.kernel_due()
        last = self.updater.join()
        self.updater.kernel_due()
        return last

    def held(self):
        hold = files.read_json(self.paths.hold)
        return hold is not None and hold["until"] > time.time()

    # The main loop goes on until done() or 5 s are over.
    def rounds(self, done):
        end = time.time() + 5
        while not done() and time.time() < end:
            self.updater.kernel_due()
            time.sleep(0.02)
        self.assertTrue(done())


class PackageTest(KernelBase):
    def test_a_kernel_package_reads_as_a_bundle_of_its_release_and_build(self):
        staged = bundle.stage(self.package(K12), self.package(K12) + ".sig", "kernel",
                              os.path.join(self.root, "stage"), self.paths.signers)
        self.assertEqual((staged.revision, staged.serial, staged.meta["platforms"]), (K12, 12, ["tron"]))
        self.assertIsNone(staged.meta["date"])

    def test_a_package_with_other_files_a_wrong_size_or_release_is_no_bundle(self):
        bad = ({"files_in": {"extra": b"x"}}, {"said": {"boot_itb": {"size": 1, "sha256": "0" * 64}}},
               {"said": {"release": VENDOR}}, {"said": {"release": "6.12.69-0-mowbite"}}, {"said": {"schema": 2}},
               {"said": {"platform": ""}}, {"files_in": {"kernel.json": b"[]"}})
        for change in bad:
            path = self.package(K12, **change)
            with self.assertRaises(Refused, msg=change) as refused:
                bundle.stage(path, path + ".sig", "kernel", os.path.join(self.root, "stage"), self.paths.signers)
            self.assertEqual(refused.exception.reason, "BAD_BUNDLE")

    def test_a_package_signed_for_another_component_is_left_out(self):
        self.package(K12, namespace="mowbite-os")
        self.updater.check(fetch=True)
        self.assertIsNone(self.shown()["available"])

    def test_build_numbers_order_kernels(self):
        self.assertEqual(bundle.kernel_build(K12), 12)
        for other in (VENDOR, "6.12.69-mowbite", "6.12.69-12-mowbite-x", "", None, 12):
            self.assertIsNone(bundle.kernel_build(other), other)


class OfferTest(KernelBase):
    def test_the_kernel_is_a_field_of_its_own_never_a_component(self):
        self.package(K12)
        self.updater.check(fetch=True)
        status = self.updater.status()
        self.assertEqual([c["id"] for c in status["components"]], ["os", "app", "host"])
        limits = kernel.LIMITS
        self.assertEqual(status["kernel"], {
            "id": "kernel", "name": "MowBite Kernel", "running": {"revision": K11, "date": None, "version": None},
            "available": {"revision": K12, "date": None, "min_app": None, "version": None, "blocked": None,
                          "from": "inbox", "news": False},
            "previous": None, "previous_features_off": {}, "installed_at": None, "crashes_since_install": 0,
            "auto": False, "kind": "mowbite",
            "slot": "boot", "vendor_exit": True, "fallback": None, "restart": None,
            "times": {key: limits[key] for key in ("expected_s", "guide_after_s", "battery_after_s", "check_s")}})

    def test_no_kernel_where_the_mower_takes_none(self):
        def no_signer():
            self.write(self.paths.signers, f'mowbite namespaces="mowbite-os,mowbite-index" {self.public()}\n')

        def nothing_in_boot():
            self.tron.boot = None

        for change in (lambda: os.remove(self.paths.kernel_write), lambda: os.chmod(self.paths.kernel_write, 0o644),
                       no_signer, nothing_in_boot, lambda: os.remove(self.paths.device_tree),
                       lambda: self.write(self.paths.env_files[-1], "MOWBITE_PLATFORM=nx60i\n"),
                       lambda: self.tron.refuse.update(status="IO")):
            self.setUp()
            change()
            path = self.package(K12)
            self.updater.check(fetch=True)
            self.assertIsNone(self.shown())
            with self.assertRaises(Refused) as refused:
                self.updater.start_kernel(confirm=True)
            self.assertEqual(refused.exception.reason, "UNSUPPORTED")
            # The package stays in the inbox of a mower that takes none.
            self.assertTrue(os.path.exists(path))
            self.tearDown()
        self.setUp()

    def test_only_a_newer_build_is_offered(self):
        self.tron.boot = self.tron.running = K12
        self.write(self.paths.osrelease, K12 + "\n")
        for release in (K11, K12):
            self.package(release)
        self.updater.check(fetch=True)
        self.assertIsNone(self.shown()["available"])
        self.package(K13)
        self.updater.check(fetch=True)
        self.assertEqual(self.shown()["available"]["revision"], K13)

    def test_the_limits_of_the_platform_replace_the_defaults(self):
        self.write(self.paths.kernel_update, json.dumps({"battery_min": 65, "expected_s": 75, "check_s": True,
                                                         "guide_after_s": -1}))
        limits = kernel.limits(self.paths)
        self.assertEqual((limits["battery_min"], limits["expected_s"]), (65, 75))
        self.assertEqual((limits["check_s"], limits["guide_after_s"]), (600, 180))

    def test_kernel_write_is_not_asked_at_every_status(self):
        self.updater.check(fetch=True)
        for _ in range(5):
            self.updater.status()
            self.updater.check()
        self.assertEqual(self.tron.calls, ["status"])

    def test_set_auto_never_reaches_the_kernel(self):
        self.package(K12)
        self.updater.set_auto(True, "00:00", "23:59")
        self.write(self.paths.prefix + "/run/systemd/timesync/synchronized", "")
        self.updater.state["app_version"] = "9.9.9"
        self.updater.tick()
        self.updater.join()
        self.assertFalse(self.shown()["auto"])
        self.assertEqual((self.tron.reboots, self.tron.selection), (0, None))
        self.assertNotIn("stage", self.tron.calls)


class GateTest(KernelBase):
    def refused(self, reason, asked=0, **kwargs):
        last = self.install(**kwargs)
        self.assertEqual((last["result"], last["reason"], last["component"]), ("refused", reason, "kernel"), last)
        # A gate that is closed anyway asks MowBite OS for no hold; one asked for is given back.
        self.assertEqual(len(self.fake.holds), asked)
        self.assertEqual((self.tron.reboots, self.tron.selection, self.tron.state), (0, None, None))
        self.assertFalse(os.path.exists(self.paths.kernel_pending))
        self.assertFalse(self.updater.busy())
        self.assertFalse(os.path.exists(self.paths.hold))
        return last

    def test_nothing_without_confirm(self):
        self.package(K12)
        self.updater.check(fetch=True)
        for confirm in (False, None, "true", 1):
            with self.assertRaises(Refused) as refused:
                self.updater.start_kernel(confirm=confirm)
            self.assertEqual(refused.exception.reason, "KERNEL_CONFIRM_NEEDED")
            with self.assertRaises(Refused) as refused:
                self.updater.rollback_kernel(confirm=confirm)
            self.assertEqual(refused.exception.reason, "KERNEL_CONFIRM_NEEDED")
        with self.assertRaises(Refused) as refused:
            self.updater.start("kernel", K12)
        self.assertEqual(refused.exception.reason, "KERNEL_CONFIRM_NEEDED")
        self.assertEqual(self.tron.calls, ["status"] * 9)

    def test_off_the_contacts(self):
        self.fake.session(charging=False)
        self.refused("NO_DOCK_CONTACT")

    def test_no_kernel_under_an_os_whose_hold_does_not_last(self):
        self.package(K12)
        for api in (compat.KERNEL_API - 1, None):
            with self.subTest(api=api):
                self.os_api(api)
                self.updater.check(fetch=True)
                self.assertEqual(self.shown()["available"]["blocked"], {"reason": "OS_TOO_OLD", "t": None})
                self.refused("OS_TOO_OLD")

    def test_the_os_is_asked_once_more_right_before_recovery_is_written(self):
        # Its files name the new api, the one that runs holds without an owner.
        self.fake.api = compat.KERNEL_API - 1
        self.refused("OS_TOO_OLD", asked=2)
        self.assertNotIn("recovery", self.tron.calls)

    def test_no_kernel_while_a_switch_of_the_os_is_open(self):
        self.package(K12)
        self.updater.check(fetch=True)
        self.write(self.paths.os.pending, json.dumps({"from": A, "to": B}))
        with self.assertRaises(Refused) as refused:
            self.updater.start_kernel(confirm=True)
        self.assertEqual(refused.exception.reason, "BUSY")

    def test_not_charging(self):
        self.power = (80.0, False)
        self.refused("NOT_CHARGING")

    def test_a_low_battery_tells_its_charge_and_the_limit(self):
        self.power = (49.9, True)
        last = self.refused("BATTERY_LOW")
        self.assertEqual((last["battery_percentage"], last["limit"]), (49, 50))
        gate = [status for status in self.told if status.get("reason") == "BATTERY_LOW"]
        self.assertEqual((gate[0]["phase"], gate[0]["battery_percentage"], gate[0]["limit"]),
                         ("waiting_gate", 49, 50))
        # Only beside that reason.
        self.assertNotIn("battery_percentage", self.updater.status())
        self.power = (50.0, True)
        self.install()
        self.assertEqual(self.tron.reboots, 1)
        self.assertNotIn("battery_percentage", self.updater.status())

    def test_no_charge_known(self):
        self.power = None
        self.refused("BUSY")

    def test_an_open_mowing_job(self):
        self.write(self.paths.checkpoint, json.dumps({"version": 1, "area": 0, "path": 2, "index": 0}))
        self.refused("JOB_OPEN")

    def test_an_emergency(self):
        self.fake.session(emergency=True)
        self.refused("EMERGENCY")

    def test_not_idle(self):
        self.fake.session(state="MOWING")
        self.refused("BUSY")

    def test_no_hold(self):
        self.fake.grant = False
        self.refused("NO_HOLD", asked=2)

    def test_an_os_that_does_not_run_holds_nothing(self):
        self.fake.stop()
        self.refused("NO_HOLD")

    def test_without_the_broker(self):
        self.updater.connected = lambda: False
        self.refused("BUSY")

    def test_a_kernel_on_trial_of_the_installer_closes_the_way(self):
        self.package(K12)
        self.updater.check(fetch=True)
        image = b"trial kernel"
        self.write(self.paths.recovery, image.decode())
        import hashlib
        self.write(self.paths.kernel_trial, json.dumps({"release": K13, "boot_itb": {
            "size": len(image), "sha256": hashlib.sha256(image).hexdigest()}}))
        with self.assertRaises(Refused) as refused:
            self.updater.start_kernel(confirm=True)
        self.assertEqual(refused.exception.reason, "BUSY")
        # Closed once the installer made it the fixed kernel, or recovery holds another image.
        self.tron.boot = K13
        self.assertFalse(kernel.trial_open(self.paths, self.tron.answer()))
        self.tron.boot = K11
        self.write(self.paths.recovery, "another image")
        self.assertFalse(kernel.trial_open(self.paths, self.tron.answer()))

    def test_a_probe_of_the_installer_waits_for_the_kernel_of_the_app(self):
        self.updater.refuse_probe()
        self.tron.selection = {"release": K12, "left": 3, "confirmed": True}
        with self.assertRaises(Refused) as refused:
            self.updater.refuse_probe()
        self.assertEqual(refused.exception.reason, "BUSY")
        self.tron.selection = None
        self.install()
        self.tron.selection = None
        with self.assertRaises(Refused) as refused:
            self.updater.refuse_probe()
        self.assertEqual(refused.exception.reason, "BUSY")

    def test_an_abort_before_the_switch_leaves_nothing(self):
        self.updater.gate_wait = 30
        self.power = (10.0, True)
        self.package(K12)
        self.updater.check(fetch=True)
        self.updater.start_kernel(confirm=True)
        deadline = time.time() + 5
        while self.updater.phase() != "waiting_gate" and time.time() < deadline:
            time.sleep(0.01)
        self.updater.abort()
        last = self.updater.join()
        self.assertEqual((last["result"], self.tron.reboots, self.tron.state), ("aborted", 0, None))
        self.assertFalse(self.updater.busy())


class SwitchTest(KernelBase):
    def test_the_switch_writes_recovery_tells_the_restart_and_leaves_held(self):
        self.bundle(B)
        self.install()
        self.assertEqual(self.tron.calls, ["status", "status", "stage", "recovery"])
        self.assertEqual(self.tron.reboots, 1)
        self.assertEqual(self.tron.selection, {"release": K12, "left": 1, "confirmed": False})
        phases = [status["phase"] for status in self.told if status["component"] == "kernel"]
        self.assertEqual([phase for i, phase in enumerate(phases) if i == 0 or phases[i - 1] != phase],
                         ["verifying", "unpacking", "waiting_gate", "switching"])
        status = self.updater.status()
        self.assertEqual((status["phase"], status["component"], status["revision"]), ("switching", "kernel", K12))
        restart = status["kernel"]["restart"]
        self.assertEqual(restart["slot"], "recovery")
        self.assertLessEqual(abs(restart["at"] - time.time()), 5)
        self.assertEqual(self.told[-1]["kernel"]["restart"], restart)
        # Until the result: the update waits on the disk, nothing else begins, the OS stays held.
        self.assertEqual(files.read_json(self.paths.kernel_pending),
                         {"op": "install", "release": K12, "from": K11, "done": True, "boot": "b1"})
        self.assertTrue(self.updater.busy())
        self.assertTrue(self.held())
        self.assertEqual(self.fake.holds[-1], 1800)
        for call in (lambda: self.updater.start("os", B), self.updater.abort,
                     lambda: self.updater.start_kernel(confirm=True)):
            with self.assertRaises(Refused) as refused:
                call()
            self.assertEqual(refused.exception.reason, "BUSY")
        with self.assertRaises(Refused) as refused:
            self.updater.hold_for_reboot()
        self.assertEqual(refused.exception.reason, "HOLD")
        # The host that asked for the restart does not take the update up again.
        self.updater.kernel_due()
        self.assertEqual(self.updater.join()["component"] if self.updater.state["last"] else None, None)
        self.assertEqual([call for call in self.tron.calls if call != "status"], ["stage", "recovery"])

    def test_a_write_that_fails_selects_nothing_and_does_not_restart(self):
        self.tron.refuse["recovery"] = "WRITE"
        last = self.install()
        self.assertEqual((last["result"], last["reason"], last["name"]), ("failed", "KERNEL_WRITE_FAILED",
                                                                          "MowBite Kernel"))
        self.assertEqual((self.tron.reboots, self.tron.selection, self.tron.state), (0, None, None))
        self.assertFalse(os.path.exists(self.paths.kernel_pending))
        self.assertFalse(os.path.exists(self.paths.hold))
        self.assertEqual(self.updater.status()["phase"], "idle")
        self.assertIsNone(self.shown()["restart"])

    def test_the_update_is_noted_with_its_boot_before_recovery_is_written(self):
        noted = []

        def watching(argv, **kwargs):
            if argv[1:2] == ["recovery"]:
                noted.append(files.read_json(self.paths.kernel_pending))
            return self.tron(argv, **kwargs)

        self.updater.run = watching
        self.install()
        self.assertEqual(noted, [{"op": "install", "release": K12, "from": K11, "boot": "b1"}])

    def test_a_write_that_fails_after_it_selected_takes_the_selection_back(self):
        self.tron.late["recovery"] = "IO"
        last = self.install()
        self.assertEqual((last["result"], last["reason"]), ("failed", "KERNEL_WRITE_FAILED"))
        self.assertEqual((self.tron.reboots, self.tron.selection, self.tron.state), (0, None, None))
        self.assertFalse(os.path.exists(self.paths.kernel_pending))
        self.assertFalse(os.path.exists(self.paths.hold))

    def test_a_restart_that_does_not_come_is_asked_for_once_more_then_the_update_ends(self):
        self.install()
        self.updater.kernel_due()
        self.assertEqual((self.tron.reboots, self.updater._working), (1, False))
        grace, kernel_update.RESTART_GRACE = kernel_update.RESTART_GRACE, 0.0
        self.addCleanup(setattr, kernel_update, "RESTART_GRACE", grace)
        self.updater.kernel_due()
        self.updater.join()
        self.assertEqual((self.tron.reboots, self.tron.selection["release"]), (2, K12))
        self.assertTrue(self.updater.busy())
        self.assertTrue(self.held())
        self.assertEqual(self.shown()["restart"]["slot"], "recovery")
        last = self.settle()
        self.assertEqual((last["result"], last["reason"]), ("failed", "INTERRUPTED"))
        self.assertEqual((self.tron.reboots, self.tron.selection, self.tron.state), (2, None, None))
        self.assertFalse(self.updater.busy())
        self.assertFalse(os.path.exists(self.paths.kernel_pending))
        self.assertFalse(os.path.exists(self.paths.hold))
        self.assertIsNone(self.shown()["restart"])

    def test_the_restart_asked_for_again_goes_to_recovery_also_when_kernel_write_tells_nothing(self):
        self.install()
        self.updater.kernel_due()
        grace, kernel_update.RESTART_GRACE = kernel_update.RESTART_GRACE, 0.0
        self.addCleanup(setattr, kernel_update, "RESTART_GRACE", grace)
        self.tron.refuse["status"] = "IO"
        self.updater.kernel_due()
        self.updater.join()
        self.assertEqual((self.tron.reboots, self.updater._kernel_restart["slot"]), (2, "recovery"))

    def test_status_gets_a_short_time_the_writing_steps_a_long_one(self):
        self.install()
        self.assertEqual((self.tron.timeouts["status"], self.tron.timeouts["recovery"]), (30, 600))

    def test_what_kernel_write_refuses_of_a_package_ends_refused(self):
        for code, reason in (("PACKAGE", "BAD_BUNDLE"), ("SPACE", "UPDATE_NO_SPACE"),
                             ("NOT_APPROVED", "KERNEL_NOT_APPROVED"), ("BUSY", "BUSY"), ("SIGNATURE", "BAD_SIGNATURE"),
                             ("SAME_KERNEL", "KERNEL_WRITE_FAILED"), ("DEVICE", "KERNEL_WRITE_FAILED"),
                             ("STATE_UNSAFE", "KERNEL_WRITE_FAILED")):
            self.tron.refuse = {"stage": code}
            last = self.install()
            self.assertEqual((last["result"], last["reason"], self.tron.reboots), ("refused", reason, 0), code)

    def test_a_kernel_not_tried_on_this_tron_is_blocked_once_refused(self):
        self.tron.refuse = {"stage": "NOT_APPROVED"}
        self.install()
        blocked = self.shown()["available"]["blocked"]
        self.assertEqual((blocked["reason"], blocked["result"]), ("KERNEL_NOT_APPROVED", "refused"))

    def test_a_kernel_not_tried_on_this_tron_is_not_offered(self):
        self.tron.board = {"uboot": "a" * 64, "fdt": "b" * 64}
        for approved, reason in (({"uboot": ["a" * 64], "fdt": ["c" * 64, "b" * 64]}, None),
                                 ({"uboot": ["c" * 64], "fdt": ["b" * 64]}, "KERNEL_NOT_APPROVED"),
                                 ({"uboot": ["a" * 64], "fdt": ["c" * 64]}, "KERNEL_NOT_APPROVED"),
                                 ("damaged", None)):
            with self.subTest(approved=approved):
                self.package(K12, said={"approved": approved})
                self.updater = self.host()
                self.updater.check(fetch=True)
                blocked = self.shown()["available"]["blocked"]
                self.assertEqual(blocked and blocked["reason"], reason)
        self.package(K12, said={"approved": {"uboot": ["c" * 64], "fdt": ["b" * 64]}})
        self.updater = self.host()
        self.updater.check(fetch=True)
        self.updater.start_kernel(confirm=True)
        last = self.updater.join()
        self.assertEqual((last["result"], last["reason"]), ("refused", "KERNEL_NOT_APPROVED"))
        self.assertNotIn("stage", self.tron.calls)
        # A kernel-write that does not tell the board: offered, it checks by itself.
        self.tron.board = None
        self.updater = self.host()
        self.updater.check(fetch=True)
        self.assertIsNone(self.shown()["available"]["blocked"])

    def test_a_restart_that_fails_takes_the_selection_back(self):
        self.tron.reboot_code = 1
        last = self.install()
        self.assertEqual((last["result"], last["reason"]), ("failed", "INTERNAL"))
        self.assertEqual((self.tron.selection, self.tron.state), (None, None))
        self.assertFalse(self.updater.busy())
        self.assertFalse(os.path.exists(self.paths.hold))
        self.assertIsNone(self.shown()["restart"])

    def test_a_package_of_another_platform_is_refused(self):
        self.package(K12, said={"platform": "nx60i"})
        self.updater.offer({"component": "kernel", "revision": K12, "serial": 12,
                            "path": os.path.join(self.paths.inbox, f"mowbite-kernel-{K12}.tar.gz")})
        self.updater.start_kernel(K12, confirm=True)
        last = self.updater.join()
        self.assertEqual((last["result"], last["reason"]), ("refused", "PLATFORM_MISMATCH"))
        self.assertNotIn("stage", self.tron.calls)


class CheckTest(KernelBase):
    def test_a_healthy_kernel_is_confirmed_and_the_hold_given_back(self):
        self.install()
        self.restart()
        status = self.updater.status()
        self.assertEqual((status["phase"], status["component"], status["revision"]), ("checking", "kernel", K12))
        self.assertIsNone(status["kernel"]["restart"])
        self.assertTrue(self.held())
        last = self.settle()
        self.assertEqual((last["result"], last["reason"], last["revision"]), ("installed", None, K12))
        self.assertEqual(self.tron.selection, {"release": K12, "left": 3, "confirmed": True})
        self.assertIsNone(self.tron.state)
        self.assertEqual(self.tron.reboots, 1)
        self.assertFalse(os.path.exists(self.paths.kernel_pending))
        self.assertFalse(os.path.exists(self.paths.hold))
        shown = self.shown()
        self.assertEqual((shown["running"]["revision"], shown["slot"], shown["previous"]["revision"]),
                         (K12, "recovery", K11))
        self.assertFalse(shown["vendor_exit"])
        self.assertIsNotNone(shown["installed_at"])
        self.assertEqual(self.updater.status()["phase"], "idle")
        self.assertEqual(self.events, [])

    def test_a_kernel_on_trial_that_is_not_healthy_goes_back_with_its_reason(self):
        self.install()
        self.restart()
        os.remove(self.paths.prefix + "/sys/mcu")
        self.write(self.paths.uptime, "600.01 1.00\n")
        self.settle()
        note = files.read_json(self.paths.kernel_unhealthy)
        self.assertEqual(note["release"], K12)
        self.assertIn("mcu", note["message"])
        # The folder of kernel-write is written by kernel-write only.
        self.assertFalse(os.path.exists(os.path.dirname(self.paths.kernel_fallback)))
        self.assertEqual((self.tron.reboots, self.tron.selection), (2, None))
        status = self.updater.status()
        self.assertEqual((status["phase"], status["kernel"]["restart"]["slot"]), ("checking", "boot"))
        self.assertTrue(self.updater.busy())
        self.assertTrue(self.held())
        self.assertNotEqual((self.updater.state["last"] or {}).get("component"), "kernel")
        # Back on the fixed kernel the result comes.
        self.restart()
        self.assertTrue(self.held())
        last = self.settle()
        self.assertEqual((last["result"], last["reason"], last["revision"]), ("rolled_back", "KERNEL_FELL_BACK", K12))
        shown = self.shown()
        self.assertEqual((shown["fallback"]["reason"], shown["fallback"]["release"]), ("UNHEALTHY", K12))
        self.assertEqual(set(shown["fallback"]), {"reason", "release", "t"})
        self.assertEqual((shown["slot"], shown["running"]["revision"]), ("boot", K11))
        self.assertEqual(self.events, [{"type": "KERNEL_FELL_BACK", "reason": "UNHEALTHY", "release": K12,
                                        "severity": "warning", "resume": "auto"}])
        self.assertEqual(self.tron.reboots, 2)
        self.assertFalse(os.path.exists(self.paths.kernel_unhealthy))
        self.assertFalse(os.path.exists(self.paths.hold))
        self.assertFalse(self.updater.busy())
        # Not offered by itself again, and told once.
        self.package(K12)
        self.updater.check(fetch=True)
        self.assertEqual(self.shown()["available"]["blocked"]["reason"], "KERNEL_FELL_BACK")
        self.updater.kernel_due()
        self.assertEqual(len(self.events), 1)

    # K12 on trial without its MCU, past its time.
    def unhealthy(self):
        self.install()
        self.restart()
        os.remove(self.paths.prefix + "/sys/mcu")
        self.write(self.paths.uptime, "601 1\n")

    def test_a_restart_back_that_fails_is_tried_again_held(self):
        self.unhealthy()
        self.tron.reboot_code = 1
        last = self.settle()
        self.assertEqual((last["result"], last["reason"]), ("failed", "UNHEALTHY"))
        # Deselected, so the fixed kernel starts next; until then its hold stands.
        self.assertIsNone(self.tron.selection)
        self.assertTrue(self.updater.busy())
        self.assertTrue(self.held())
        self.assertTrue(self.updater.status()["kernel_trial_hold"])
        self.assertEqual(self.shown()["slot"], "recovery")
        self.rounds(lambda: self.tron.reboots >= 4)
        self.assertTrue(self.held())
        # The fixed kernel, by a restart that works or by hand: the fall back is the result and the hold goes.
        self.tron.reboot_code = 0
        self.updater.join()
        self.restart()
        last = self.settle()
        self.assertEqual((last["result"], last["reason"]), ("rolled_back", "KERNEL_FELL_BACK"))
        self.assertEqual(self.shown()["fallback"]["reason"], "UNHEALTHY")
        self.assertFalse(self.updater.busy())
        self.assertFalse(os.path.exists(self.paths.hold))
        self.assertFalse(os.path.exists(self.paths.kernel_unhealthy))

    def test_a_plan_soon_keeps_no_unhealthy_kernel_from_going_back(self):
        self.unhealthy()
        self.fake.next_start = int(time.time()) + 1500
        self.updater.kernel_due()
        self.updater.join()
        self.assertEqual((self.tron.reboots, self.tron.selection), (2, None))
        self.assertTrue(self.held())

    def test_another_client_takes_no_hold_from_a_kernel_on_trial(self):
        self.install()
        self.restart()
        os.remove(self.paths.prefix + "/sys/mcu")
        self.fake.next_start = int(time.time()) + 1500
        self.updater._keep_hold(force=True)
        until = files.read_json(self.paths.hold)["until"]
        for seconds in (0, 10):
            self.fake.hold(seconds)
            self.fake.hold(seconds, "other")
            self.assertEqual(files.read_json(self.paths.hold)["until"], until)
        # A host that starts again on trial renews its own hold.
        self.updater = self.host()
        self.updater._keep_hold(force=True)
        self.assertGreaterEqual(files.read_json(self.paths.hold)["until"], until)
        self.write(self.paths.uptime, "601 1\n")
        self.updater.kernel_due()
        self.updater.join()
        self.assertEqual((self.tron.reboots, self.tron.selection), (2, None))
        self.assertTrue(self.held())

    def test_an_os_too_old_to_hold_a_trial_goes_back_with_its_first_hold(self):
        self.install()
        self.restart()
        self.os_api(compat.KERNEL_API - 1)
        self.fake.next_start = int(time.time()) + 1500
        self.write(self.paths.uptime, "601 1\n")
        self.updater.kernel_due()
        self.updater.join()
        self.assertEqual((self.tron.reboots, self.tron.selection), (2, None))
        self.assertTrue(self.held())
        self.assertIn("too old", files.read_json(self.paths.kernel_unhealthy)["message"])

    def test_a_note_that_cannot_be_written_keeps_nothing_from_going_back(self):
        self.unhealthy()

        def full(write):
            def written(path, *args, **kwargs):
                if path in (self.paths.kernel_pending, self.paths.kernel_unhealthy):
                    raise OSError(28, "No space left on device")
                return write(path, *args, **kwargs)
            return written

        with mock.patch.object(files, "write_json", full(files.write_json)), \
                mock.patch.object(files, "write_new", full(files.write_new)):
            self.updater.kernel_due()
            self.updater.join()
        self.assertEqual((self.tron.reboots, self.tron.selection), (2, None))
        self.assertTrue(self.held())
        self.assertFalse(os.path.exists(self.paths.kernel_unhealthy))

    def test_a_full_disk_at_boot_leaves_the_os_held(self):
        self.by_hand()
        write_json = files.write_json

        def full(path, value, *args, **kwargs):
            if path == self.paths.kernel_pending:
                raise OSError(28, "No space left on device")
            return write_json(path, value, *args, **kwargs)

        with mock.patch.object(files, "write_json", full):
            self.updater.kernel_at_boot()
        self.assertTrue(self.held())

    def test_a_confirmed_kernel_is_on_trial_no_more_when_a_later_switch_fails(self):
        self.install()
        self.restart()
        self.assertTrue(os.path.exists(self.paths.kernel_trial_mark))
        self.assertEqual(self.settle()["result"], "installed")
        # A later switch fails and leaves nothing selected; the host starts again in the same boot.
        self.tron.selection = None
        self.updater = self.host()
        self.updater.kernel_at_boot()
        self.updater.kernel_due()
        time.sleep(0.2)
        self.assertIsNone(self.updater._kernel_waits)
        self.assertEqual(self.tron.reboots, 1)
        self.assertFalse(os.path.exists(self.paths.hold))

    def test_a_hold_after_the_clock_went_back_is_asked_for_again(self):
        self.install()
        self.restart()
        files.write_json(self.paths.hold, {"until": int(time.time()) + 7200, "set_at": int(time.time()) + 5400})
        self.assertFalse(self.updater._held())
        self.updater._keep_hold()
        self.assertTrue(self.updater._held())

    def test_a_damaged_selection_on_trial_goes_back_held(self):
        self.install()
        self.restart()
        self.tron.selection = {"error": "SELECTION_DAMAGED"}
        self.fake.next_start = int(time.time()) + 1500
        self.updater.kernel_due()
        self.updater.join()
        self.assertEqual((self.tron.reboots, self.tron.selection), (2, None))
        self.assertTrue(self.held())
        self.restart()
        last = self.settle()
        self.assertEqual((last["result"], last["reason"]), ("rolled_back", "KERNEL_FELL_BACK"))
        self.assertFalse(os.path.exists(self.paths.hold))

    def test_the_mark_takes_up_a_trial_kernel_write_tells_no_selection_of(self):
        for selection in (None, {"error": "SELECTION_DAMAGED"}):
            with self.subTest(selection):
                self.by_hand()
                self.tron.selection = selection
                self.write(self.paths.kernel_trial_mark, json.dumps({"release": K12}))
                self.updater.kernel_at_boot()
                self.assertTrue(self.held())
                self.fake.start()
                self.updater.kernel_due()
                self.updater.join()
                self.assertEqual((self.tron.reboots, self.tron.selection), (2, None))
                self.tearDown()
                self.setUp()

    def test_no_restart_while_an_os_that_runs_does_not_hold_the_mower(self):
        self.install()
        self.restart()
        os.remove(self.paths.prefix + "/sys/mcu")
        self.write(self.paths.uptime, "601 1\n")
        self.fake.grant = False
        os.remove(self.paths.hold)
        self.updater.kernel_due()
        time.sleep(0.4)
        # Not taken back either: the selection stays for the deadline of the platform.
        self.assertTrue(self.updater.busy())
        self.assertEqual((self.tron.reboots, self.tron.selection["release"]), (1, K12))
        self.assertFalse(os.path.exists(self.paths.kernel_unhealthy))
        self.write(self.paths.uptime, "5000 1\n")
        time.sleep(0.3)
        self.assertTrue(self.updater._working)
        # Held again, the mower goes back to the fixed kernel.
        self.fake.grant = True
        self.updater._kernel_hold_asked = 0.0
        deadline = time.time() + 5
        while self.tron.reboots < 2 and time.time() < deadline:
            time.sleep(0.05)
        self.updater.join()
        self.assertEqual((self.tron.reboots, self.tron.selection), (2, None))

    def test_a_kernel_that_stays_selected_on_trial_keeps_the_hold(self):
        self.install()
        self.restart()
        os.remove(self.paths.prefix + "/sys/mcu")
        self.write(self.paths.uptime, "601 1\n")
        self.tron.refuse["deselect"] = "IO"
        self.updater.kernel_due()
        time.sleep(0.4)
        self.assertTrue(self.updater.busy())
        self.assertTrue(self.held())
        self.assertEqual((self.tron.reboots, self.tron.selection["release"]), (1, K12))
        self.assertIsNone(self.updater.state["last"])
        # kernel-write takes the selection back after all: the mower restarts to the fixed kernel.
        del self.tron.refuse["deselect"]
        deadline = time.time() + 5
        while self.tron.reboots < 2 and time.time() < deadline:
            time.sleep(0.01)
        self.updater.join()
        self.assertEqual((self.tron.reboots, self.tron.selection), (2, None))
        self.assertTrue(self.held())

    def test_the_hold_stays_past_every_time_limit_while_the_kernel_on_trial_is_selected(self):
        self.install()
        self.restart()
        os.remove(self.paths.prefix + "/sys/mcu")
        self.write(self.paths.uptime, "5000 1\n")
        self.tron.refuse["deselect"] = "IO"
        self.updater.kernel_due()
        time.sleep(0.4)
        self.assertTrue(self.updater.busy())
        self.assertTrue(self.held())
        self.assertIsNone(self.updater.state["last"])
        # Once the selection is gone by another hand the mower restarts to the fixed kernel, held.
        self.tron.selection = None
        self.updater.join()
        self.assertEqual(self.tron.reboots, 2)
        self.assertTrue(self.held())

    def test_a_selection_that_can_neither_be_read_nor_taken_back_keeps_the_hold(self):
        self.install()
        self.restart()
        self.tron.selection = {"error": "SELECTION_DAMAGED"}
        self.tron.refuse.update(deselect="IO", cleanup="IO")
        self.settle()
        self.assertTrue(self.updater.busy())
        self.assertTrue(self.held())
        self.assertTrue(os.path.exists(self.paths.kernel_pending))

    def check_breaks_and_leaves(self, leave):
        self.install()
        self.restart()

        def broken(seen, release):
            leave()
            raise RuntimeError("broken")

        self.updater._judge_kernel = broken
        last = self.settle()
        self.assertEqual((last["result"], last["reason"]), ("failed", "INTERNAL"))
        self.assertTrue(self.updater.busy())
        self.assertTrue(self.held())
        self.assertTrue(os.path.exists(self.paths.kernel_pending))

    def test_a_check_that_breaks_keeps_the_hold_while_kernel_write_tells_nothing(self):
        self.check_breaks_and_leaves(lambda: self.tron.refuse.update(status="IO"))

    def test_a_check_that_breaks_keeps_the_hold_while_the_selection_cannot_be_read(self):
        self.check_breaks_and_leaves(lambda: setattr(self.tron, "selection", {"error": "SELECTION_DAMAGED"}))

    def test_after_a_check_that_broke_the_kernel_on_trial_is_taken_back(self):
        self.install()
        self.restart()

        def broken(seen, release):
            raise RuntimeError("broken")

        self.updater._judge_kernel = broken
        last = self.settle()
        self.assertEqual((last["result"], last["reason"]), ("failed", "INTERNAL"))
        self.assertTrue(self.updater.busy())
        self.assertTrue(self.held())
        self.assertIs(files.read_json(self.paths.kernel_pending)["ended"], True)
        self.rounds(lambda: self.tron.reboots == 2)
        self.assertEqual((self.tron.reboots, self.tron.selection), (2, None))
        self.assertEqual(self.updater.state["last"]["reason"], "INTERNAL")
        # Under the fixed kernel the fall back is the result.
        self.restart()
        last = self.settle()
        self.assertEqual((last["result"], last["reason"]), ("rolled_back", "KERNEL_FELL_BACK"))
        self.assertEqual(self.shown()["fallback"]["reason"], "UNHEALTHY")
        self.assertFalse(self.updater.busy())
        self.assertFalse(os.path.exists(self.paths.hold))

    def test_a_result_is_given_once_while_the_kernel_on_trial_stays(self):
        self.install()
        self.restart()
        self.tron.selection = {"error": "SELECTION_DAMAGED"}
        self.tron.refuse.update(deselect="IO", cleanup="IO")
        last = self.settle()
        self.assertEqual((last["result"], last["reason"]), ("failed", "KERNEL_WRITE_FAILED"))
        self.assertNotIn("fixed kernel", last["message"])
        self.assertEqual(self.updater.state["kernel"]["blocked"], {})
        self.assertIsNone(self.updater.state["kernel"]["fallback"])
        written, told, calls = os.stat(self.paths.state).st_mtime_ns, len(self.told), len(self.tron.calls)
        self.rounds(lambda: len(self.tron.calls) >= calls + 3)
        self.assertEqual((os.stat(self.paths.state).st_mtime_ns, len(self.told)), (written, told))
        self.assertEqual(set(self.tron.calls[calls:]), {"status", "deselect"})
        self.assertTrue(self.held())
        # A host that starts again in this boot gives no second result either.
        self.updater.join()
        self.updater = self.host()
        self.rounds(lambda: len(self.tron.calls) >= calls + 6)
        self.assertEqual(os.stat(self.paths.state).st_mtime_ns, written)
        self.assertTrue(self.held())

    def test_the_tries_to_take_a_kernel_on_trial_back_come_less_and_less_often(self):
        self.install()
        self.restart()
        kernel_update.START_EVERY = 5.0
        self.updater._kernel_pause = 5.0
        self.assertEqual([self.updater._trial_pause() for _ in range(6)], [5.0, 10.0, 20.0, 40.0, 60.0, 60.0])

    def test_a_confirmation_kernel_write_does_not_keep_is_no_installation(self):
        self.install()
        self.restart()
        confirm = self.tron._confirm

        def lost():
            confirm()
            self.tron.selection.update(left=0, confirmed=False)

        self.tron._confirm = lost
        self.updater.kernel_due()
        self.rounds(lambda: self.tron.reboots == 2)
        self.assertEqual((self.tron.reboots, self.tron.selection), (2, None))
        self.assertIsNone(self.updater.state["kernel"]["installed_at"])
        self.assertNotEqual((self.updater.state["last"] or {}).get("result"), "installed")

    def test_a_confirmed_kernel_ends_the_update_also_when_kernel_write_tells_nothing_after(self):
        self.install()
        self.restart()
        confirm = self.tron._confirm

        def then_silent():
            confirm()
            self.tron.refuse["status"] = "IO"

        self.tron._confirm = then_silent
        self.assertEqual(self.settle()["result"], "installed")
        self.assertFalse(self.updater.busy())
        self.assertFalse(os.path.exists(self.paths.kernel_pending))
        self.assertFalse(os.path.exists(self.paths.hold))

    def test_an_os_switch_undone_at_the_start_of_the_host_leaves_the_hold_of_the_kernel(self):
        self.install()
        self.restart()
        self.assertTrue(self.held())
        os.makedirs(self.paths.os.of(B))
        self.write(self.paths.os.pending, json.dumps({"from": A, "to": B}))
        asked = len(self.fake.holds)
        self.updater.recover(start_stopped=True)
        self.assertFalse(os.path.lexists(self.paths.os.pending))
        self.assertNotIn(0, self.fake.holds[asked:])
        self.assertTrue(self.held())
        # The check of the kernel gives it back with its result.
        self.assertEqual(self.settle()["result"], "installed")
        self.assertFalse(os.path.exists(self.paths.hold))

    def test_the_hold_is_looked_after_before_every_step_of_kernel_write_in_a_check(self):
        self.install()
        self.restart()
        self.tron.start_reason = "SHA_MISMATCH"
        self.restart()
        kept = []
        keep = self.updater._keep_hold

        def counted(force=False):
            kept.append(len(self.tron.calls))
            keep(force)

        self.updater._keep_hold = counted
        self.settle()
        for step in ("deselect", "cleanup"):
            self.assertIn(self.tron.calls.index(step), kept, (step, self.tron.calls, kept))

    def test_a_kernel_write_that_does_not_answer_at_once_is_asked_again(self):
        self.install()
        self.restart()
        kernel_update.START_WAIT = 30.0
        self.tron.refuse["status"] = "BUSY"
        self.updater.kernel_due()
        time.sleep(0.2)
        del self.tron.refuse["status"]
        self.assertEqual(self.updater.join()["result"], "installed")

    def test_a_kernel_on_trial_stays_held_while_kernel_write_tells_nothing(self):
        self.install()
        self.restart()
        self.tron.refuse["status"] = "IO"
        self.updater.kernel_due()
        time.sleep(0.6)
        self.assertTrue(self.updater.busy())
        self.assertTrue(self.held())
        self.write(self.paths.uptime, "5000 1\n")
        time.sleep(0.3)
        self.assertTrue(self.updater._working)
        self.assertTrue(self.held())
        del self.tron.refuse["status"]
        self.assertEqual(self.updater.join()["result"], "installed")

    def test_under_the_fixed_kernel_a_kernel_write_that_tells_nothing_ends_the_update(self):
        self.install()
        self.tron.restart()
        self.restart()
        self.tron.refuse["status"] = "IO"
        last = self.settle()
        self.assertEqual((last["result"], last["reason"]), ("failed", "KERNEL_WRITE_FAILED"))
        self.assertFalse(self.updater.busy())

    def test_a_kernel_on_trial_no_update_waits_for_is_judged_held(self):
        self.install()
        # The switch ended without its note and without taking the selection back.
        files.remove(self.paths.kernel_pending)
        self.restart()
        self.assertTrue(self.held())
        self.assertEqual(files.read_json(self.paths.kernel_pending),
                         {"op": "install", "release": K12, "from": K11, "boot": "", "done": True})
        last = self.settle()
        self.assertEqual((last["result"], last["revision"]), ("installed", K12))
        self.assertEqual(self.tron.selection, {"release": K12, "left": 3, "confirmed": True})

    def test_a_kernel_on_trial_found_by_the_host_itself_goes_back_when_not_healthy(self):
        self.install()
        files.remove(self.paths.kernel_pending)
        self.tron.restart()
        self.write(self.paths.osrelease, K12 + "\n")
        self.fake.boot += "+"
        self.write(self.paths.boot_id, self.fake.boot + "\n")
        self.updater = self.host()
        os.remove(self.paths.prefix + "/sys/mcu")
        self.write(self.paths.uptime, "601 1\n")
        self.updater.kernel_due()
        self.assertEqual(self.updater._kernel_waits["release"], K12)
        self.settle()
        self.assertEqual((self.tron.reboots, self.tron.selection), (2, None))

    def test_the_status_tells_the_hold_for_a_kernel_on_trial_also_in_idle(self):
        self.assertFalse(self.updater.status()["kernel_trial_hold"])
        self.install()
        # Not while recovery is written, from the selection on.
        self.assertEqual([status["kernel_trial_hold"] for status in self.told if status["phase"] == "switching"],
                         [False, True])
        self.assertTrue(self.updater.status()["kernel_trial_hold"])
        files.remove(self.paths.kernel_pending)
        self.tron.restart()
        self.write(self.paths.osrelease, K12 + "\n")
        self.fake.stop()
        self.fake.boot += "+"
        self.write(self.paths.boot_id, self.fake.boot + "\n")
        self.updater = self.host()
        self.fake.start()
        self.assertFalse(self.updater.status()["kernel_trial_hold"])
        files.remove(self.paths.hold)
        told = []
        self.updater.on_change = lambda status: told.append((status["phase"], status["kernel_trial_hold"], self.held()))
        # Taken up by the host itself, selected by hand: no update runs, the hold stands and is told at once.
        self.updater.kernel_due()
        self.assertEqual(told, [("idle", True, True)])
        self.updater.on_change = self.told.append
        last = self.settle()
        self.assertEqual(last["result"], "installed")
        self.assertFalse(self.updater.status()["kernel_trial_hold"])
        self.assertFalse(self.told[-1]["kernel_trial_hold"])

    def test_the_status_tells_the_hold_past_the_result_while_the_trial_stands(self):
        self.install()
        self.restart()
        self.tron.selection = {"error": "SELECTION_DAMAGED"}
        self.tron.refuse.update(deselect="IO", cleanup="IO")
        self.settle()
        self.assertTrue(self.held())
        self.assertTrue(self.updater.status()["kernel_trial_hold"])
        self.assertTrue(self.told[-1]["kernel_trial_hold"])

    def by_hand(self):
        """K12 runs on trial after a start no update of the host waits for; the new host."""
        self.install()
        files.remove(self.paths.kernel_pending)
        files.remove(self.paths.hold)
        self.tron.restart()
        self.write(self.paths.osrelease, K12 + "\n")
        self.fake.stop()
        self.fake.boot += "+"
        self.write(self.paths.boot_id, self.fake.boot + "\n")
        self.updater = self.host()

    def test_the_mark_of_the_starter_holds_the_os_where_kernel_write_tells_nothing_at_boot(self):
        self.by_hand()
        self.tron.refuse["status"] = "BUSY"
        self.write(self.paths.kernel_trial_mark, json.dumps({"release": K12}))
        self.updater.kernel_at_boot()
        self.assertEqual(files.read_json(self.paths.kernel_pending)["release"], K12)
        self.assertTrue(self.held())

    def test_a_mark_for_another_kernel_or_none_takes_nothing_up(self):
        for mark in (None, {"release": K13}, "x"):
            with self.subTest(mark):
                self.by_hand()
                self.tron.refuse["status"] = "BUSY"
                if mark is not None:
                    self.write(self.paths.kernel_trial_mark, json.dumps(mark))
                self.updater.kernel_at_boot()
                self.assertFalse(os.path.exists(self.paths.kernel_pending))
                self.assertFalse(os.path.exists(self.paths.hold))
                self.tron = FakeTron()
                self.tearDown()
                self.setUp()

    def test_the_mark_of_the_starter_is_not_the_trial_kernel_of_the_installer(self):
        self.assertNotEqual(self.paths.kernel_trial_mark, self.paths.kernel_trial)
        self.assertTrue(self.paths.kernel_trial.endswith("/etc/mowbite/kernel-trial.json"))
        self.assertTrue(self.paths.kernel_trial_mark.endswith("/run/mowbite/kernel-trial"))

    def test_a_kernel_taken_up_by_the_mark_is_judged_once_kernel_write_answers(self):
        self.by_hand()
        self.tron.refuse["status"] = "BUSY"
        self.write(self.paths.kernel_trial_mark, json.dumps({"release": K12}))
        self.updater.kernel_at_boot()
        self.fake.start()
        self.updater.kernel_due()
        time.sleep(0.2)
        del self.tron.refuse["status"]
        self.assertEqual(self.updater.join()["result"], "installed")
        self.assertEqual(self.tron.selection, {"release": K12, "left": 3, "confirmed": True})
        self.assertFalse(os.path.exists(self.paths.kernel_pending))

    def test_a_selection_kernel_write_tells_half_keeps_the_hold(self):
        for selection in ({"release": K12, "left": 2}, {"release": K12, "left": 2, "confirmed": None}, ["x"], "x",
                          {"left": 1, "confirmed": True}):
            with self.subTest(selection):
                self.tron.running = K12
                self.write(self.paths.osrelease, K12 + "\n")
                self.tron.selection = selection
                self.tron.answer = lambda: {"running": K12, "boot": K11, "vendor_exit": False, "state": None,
                                            "selection": self.tron.selection, "start": None}
                self.assertTrue(self.updater._trial_stands({"op": "install", "release": K12}))

    def test_what_kernel_write_tells_clearly_ends_the_trial(self):
        self.tron.running = K12
        self.write(self.paths.osrelease, K12 + "\n")
        for selection, stands in ((None, True), ({"release": K12, "left": 3, "confirmed": True}, False),
                                  ({"release": K13, "left": 3, "confirmed": True}, True),
                                  ({"release": K12, "left": 1, "confirmed": False}, True)):
            with self.subTest(selection):
                self.tron.selection = selection
                self.assertIs(self.updater._trial_stands({"op": "install", "release": K12}), stands)
        # The fixed kernel is never on trial.
        self.tron.boot, self.tron.selection = K12, None
        self.assertFalse(self.updater._trial_stands({"op": "install", "release": K12}))
        # Silent now, what it told last counts.
        self.tron.boot, self.tron.selection = K11, {"release": K12, "left": 3, "confirmed": True}
        self.updater._kernel_look(fresh=True)
        self.tron.refuse["status"] = "IO"
        self.assertFalse(self.updater._trial_stands({"op": "install", "release": K12}))

    def test_with_an_answer_of_kernel_write_the_mark_takes_nothing_up(self):
        self.by_hand()
        self.tron.selection.update(left=3, confirmed=True)
        self.write(self.paths.kernel_trial_mark, json.dumps({"release": K12}))
        self.updater.kernel_at_boot()
        self.assertFalse(os.path.exists(self.paths.kernel_pending))

    def test_a_host_kernel_write_does_not_answer_at_its_start_asks_again(self):
        self.by_hand()
        self.fake.start()
        again, kernel_update.LOOK_AGAIN = kernel_update.LOOK_AGAIN, 0.05
        self.addCleanup(setattr, kernel_update, "LOOK_AGAIN", again)
        self.tron.refuse["status"] = "BUSY"
        calls = len(self.tron.calls)
        self.updater.kernel_due()
        self.updater.kernel_due()
        self.assertEqual(self.tron.calls[calls:], ["status"])
        self.assertIsNone(self.updater._kernel_waits)
        del self.tron.refuse["status"]
        time.sleep(0.06)
        self.updater.kernel_due()
        self.assertEqual(self.updater._kernel_waits["release"], K12)

    def test_a_host_stops_asking_a_kernel_write_that_never_answers_at_its_start(self):
        self.by_hand()
        again, kernel_update.LOOK_AGAIN = kernel_update.LOOK_AGAIN, 0.0
        self.addCleanup(setattr, kernel_update, "LOOK_AGAIN", again)
        self.tron.refuse["status"] = "BUSY"
        calls = len(self.tron.calls)
        for _ in range(kernel_update.LOOK_TRIES + 3):
            self.updater.kernel_due()
        self.assertEqual(self.tron.calls[calls:], ["status"] * kernel_update.LOOK_TRIES)

    def test_a_confirmed_kernel_is_not_taken_up_as_one_on_trial(self):
        self.install()
        self.restart()
        self.settle()
        self.restart()
        self.assertIsNone(self.updater._kernel_waits)
        self.assertFalse(os.path.exists(self.paths.kernel_pending))

    def test_a_note_of_another_fall_back_does_not_speak_for_this_one(self):
        notes = self.paths.kernel_fallback, self.paths.kernel_unhealthy
        # Left by an earlier update of the same release: gone with the switch.
        for note in notes:
            os.makedirs(os.path.dirname(note), exist_ok=True)
            files.write_json(note, {"release": K12, "t": 5})
        self.install()
        self.assertEqual([os.path.exists(note) for note in notes], [False, False])
        # One of another release tells nothing of this.
        for note in notes:
            files.write_json(note, {"release": K13, "t": 5})
        self.tron.restart()
        self.restart()
        self.settle()
        self.assertEqual(self.shown()["fallback"]["reason"], "COUNT_EXHAUSTED")

    def test_the_hold_is_kept_while_the_trial_waits(self):
        self.install()
        self.restart()
        os.remove(self.paths.prefix + "/sys/wlan")
        self.updater.kernel_due()
        time.sleep(0.2)
        # The hold runs low while the host still waits for the kernel.
        now = int(time.time())
        asked = len(self.fake.holds)
        files.write_json(self.paths.hold, {"until": now + 60, "set_at": now - 1740})
        deadline = time.time() + 5
        while len(self.fake.holds) == asked and time.time() < deadline:
            time.sleep(0.01)
        self.assertEqual(self.fake.holds[asked:], [1800])
        self.write(self.paths.prefix + "/sys/wlan", "")
        self.assertEqual(self.updater.join()["result"], "installed")

    def test_the_trial_waits_its_time_before_it_gives_up(self):
        self.install()
        self.restart()
        os.remove(self.paths.prefix + "/sys/wlan")
        self.write(self.paths.uptime, "599.00 1.00\n")
        self.updater.kernel_due()
        time.sleep(0.3)
        self.assertEqual((self.tron.reboots, self.updater.phase()), (1, "checking"))
        self.write(self.paths.prefix + "/sys/wlan", "")
        last = self.updater.join()
        self.assertEqual((last["result"], self.tron.reboots), ("installed", 1))

    def test_an_os_that_does_not_come_up_fails_the_trial(self):
        self.install()
        self.fake.broken.add(A)
        self.restart()
        self.write(self.paths.uptime, "700 1\n")
        self.settle()
        self.assertEqual((self.tron.reboots, files.read_json(self.paths.kernel_unhealthy)["release"]), (2, K12))

    def test_never_a_restart_on_the_fixed_kernel(self):
        # The update waits, the fixed kernel runs and nothing on it is healthy: a result, no restart.
        self.install()
        self.tron.start_reason = "SHA_MISMATCH"
        self.restart(os_runs=False)
        for seen in ("mcu", "wlan"):
            os.remove(self.paths.prefix + "/sys/" + seen)
        self.write(self.paths.uptime, "5000 1\n")
        last = self.settle()
        self.assertEqual((last["result"], last["reason"]), ("rolled_back", "KERNEL_FELL_BACK"))
        self.assertEqual(self.shown()["fallback"]["reason"], "SHA_MISMATCH")
        self.assertEqual(self.tron.reboots, 1)
        for _ in range(3):
            self.restart(os_runs=False)
            self.settle()
        self.assertEqual(self.tron.reboots, 1)

    def test_the_restart_needs_the_kernel_running_unconfirmed(self):
        self.install()
        self.restart()
        tool = self.updater
        good = dict(running=K12, boot=K11, selection={"release": K12, "left": 0, "confirmed": False})
        for change in ({"running": K11}, {"boot": K12}, {"boot": None},
                       {"selection": {"release": K12, "left": 3, "confirmed": True}}):
            self.tron.running, self.tron.boot, self.tron.selection = (
                {**good, **change}[key] for key in ("running", "boot", "selection"))
            self.assertFalse(tool._restart_unhealthy(K12, "not healthy"), change)
            self.assertEqual(self.tron.reboots, 1, change)
            self.assertFalse(os.path.exists(self.paths.kernel_unhealthy), change)
        self.tron.running, self.tron.boot, self.tron.selection = good["running"], good["boot"], good["selection"]
        self.assertTrue(tool._restart_unhealthy(K12, "not healthy"))
        self.assertEqual(self.tron.reboots, 2)
        # Not selected any more, or not readable, it is on trial all the same.
        for reboots, selection in ((3, None), (4, {"error": "SELECTION_DAMAGED"}),
                                   (5, {"release": K13, "left": 0, "confirmed": False})):
            self.tron.selection = selection
            self.assertTrue(tool._restart_unhealthy(K12, "not healthy"), selection)
            self.assertEqual((self.tron.reboots, self.tron.selection), (reboots, None))

    def test_a_confirmed_kernel_is_never_restarted_for_its_health(self):
        self.install()
        self.restart()
        self.settle()
        # A later start of it with a broken OS: no restart, no new confirmation; the starter counts down.
        self.restart(os_runs=False)
        self.assertEqual(self.tron.selection["left"], 2)
        self.write(self.paths.uptime, "5000 1\n")
        self.updater.kernel_due()
        time.sleep(0.2)
        self.assertEqual((self.tron.reboots, self.tron.selection["left"]), (1, 2))
        self.assertFalse(self.updater.busy())

    def test_a_later_healthy_start_is_confirmed_again(self):
        self.install()
        self.restart()
        self.settle()
        self.restart()
        self.assertEqual(self.tron.selection["left"], 2)
        self.tron.state = {"release": K12, "replaced": None, "step": "staged", "recovery": "new"}
        self.updater.kernel_due()
        deadline = time.time() + 5
        while self.tron.calls[-1] != "cleanup" and time.time() < deadline:
            time.sleep(0.01)
        self.assertEqual(self.tron.selection["left"], 3)
        self.assertIsNone(self.tron.state)
        self.assertEqual(self.tron.reboots, 1)
        self.assertFalse(os.path.exists(self.paths.hold))

    def test_a_host_that_starts_late_does_not_look_at_the_kernel_again(self):
        self.install()
        self.restart()
        self.settle()
        self.restart()
        self.write(self.paths.uptime, "1800.00 1.00\n")
        self.updater.kernel_due()
        for thread in threading.enumerate():
            if thread.name == "kernel-confirm":
                thread.join(5)
        self.assertEqual(self.tron.selection["left"], 2)

    def test_the_deadline_of_the_platform_reads_as_unhealthy(self):
        self.install()
        self.tron.restart()
        # No host under the new kernel: the timer of the platform took its last start and noted why.
        self.tron.selection["left"] = 0
        os.makedirs(os.path.dirname(self.paths.kernel_fallback), exist_ok=True)
        files.write_json(self.paths.kernel_fallback, {"reason": "DEADLINE", "release": K12, "t": 5})
        self.restart()
        last = self.settle()
        self.assertEqual((last["result"], last["reason"]), ("rolled_back", "KERNEL_FELL_BACK"))
        self.assertEqual(self.shown()["fallback"]["reason"], "UNHEALTHY")
        self.assertIsNone(self.tron.selection)

    def test_the_reason_of_the_starter_is_told(self):
        for code, reason in (("SHA_MISMATCH", "SHA_MISMATCH"), ("NO_MODULES", "NO_MODULES"),
                             ("SELECTION_DAMAGED", "SELECTION_DAMAGED"), ("NOT_BOOT_KERNEL", "NOT_BOOT_KERNEL"),
                             ("DEVICE", "STARTER_DEVICE"), ("IO", "STARTER_IO"), ("ERROR", "STARTER_ERROR"),
                             ("STATE_UNSAFE", "STARTER_ERROR"),
                             ("SOMETHING_NEW", "STARTER_ERROR")):
            self.setUp()
            self.install()
            self.tron.start_reason = code
            self.restart()
            self.assertEqual(self.settle()["reason"], "KERNEL_FELL_BACK")
            self.assertEqual(self.shown()["fallback"]["reason"], reason)
            self.assertEqual(self.events[0]["reason"], reason)
            self.tearDown()
        self.setUp()

    def test_a_kernel_that_never_started_counts_as_fallen_back(self):
        # The new kernel hung early and the owner took the battery off: its one start is used up.
        self.install()
        self.tron.restart()
        self.restart()
        last = self.settle()
        self.assertEqual((last["result"], self.shown()["fallback"]["reason"]), ("rolled_back", "COUNT_EXHAUSTED"))
        self.assertFalse(os.path.exists(self.paths.hold))

    # MowBite OS answers nothing yet while it starts: the release after a fall back is lost, the hold does not stay.
    def test_a_hold_whose_release_was_lost_is_given_back_later(self):
        for again in (False, True):
            with self.subTest(host_starts_again=again):
                self.install()
                self.tron.restart()
                self.restart()
                self.fake.lost_releases = updater.RELEASE_TRIES + 1
                self.assertEqual(self.settle()["result"], "rolled_back")
                self.assertTrue(self.held())
                if again:
                    self.updater = self.host()
                with mock.patch.object(kernel_update, "HOLD_ASK_EVERY", 0.05):
                    self.updater._hold_back_at = 0.0
                    self.rounds(lambda: not self.held())

    def test_only_a_left_hold_of_the_host_is_given_back(self):
        self.restart()
        self.settle()
        for owner, holding in (("app", False), (None, False), (compat.HOLD_OWNER, True)):
            with self.subTest(owner=owner, holding=holding):
                files.remove(self.paths.hold)
                self.fake.hold(600, owner)
                self.updater._holding = holding
                self.updater._hold_back_at = 0.0
                self.updater.kernel_due()
                self.assertTrue(self.held())

    # The trial boot of the installer: no selection, no mark, no update that waits.
    def test_no_left_hold_is_given_back_under_a_kernel_nobody_confirmed(self):
        self.restart()
        self.tron.running = K12
        self.write(self.paths.osrelease, K12 + "\n")
        self.fake.hold(600, compat.HOLD_OWNER)
        self.settle()
        self.assertEqual(self.updater.phase(), "idle")
        self.assertTrue(self.held())

    # kernel-write tells nothing yet and the note of the update is gone: the mark of the starter comes first.
    def test_no_hold_is_given_back_before_the_kernel_was_looked_at(self):
        self.install()
        self.restart()
        files.remove(self.paths.kernel_pending)
        self.tron.refuse["status"] = "IO"
        self.updater = self.host()
        for _ in range(3):
            self.updater.kernel_due()
        self.assertFalse(self.updater._kernel_looked)
        self.assertTrue(self.held())

    def test_the_hold_before_the_start_names_the_host(self):
        self.install()
        self.restart(os_runs=False)
        self.assertEqual(files.read_json(self.paths.hold)["owner"], compat.HOLD_OWNER)

    def test_the_host_waits_while_the_starter_restarts_into_recovery(self):
        self.install()
        self.restart()
        self.tron.running = K11
        self.tron.start = {"decision": "recovery", "reason": None, "running": K11, "selected": K12, "left": 0}
        self.updater.kernel_due()
        time.sleep(0.1)
        self.assertEqual((self.updater.phase(), self.updater.state["last"]), ("checking", None))
        self.assertEqual(self.tron.reboots, 1)
        self.assertTrue(self.updater.busy())
        # A restart into recovery that never comes ends as an error of the starter.
        self.updater.join()
        self.assertEqual(self.shown()["fallback"]["reason"], "STARTER_ERROR")

    def test_a_host_that_starts_again_before_the_mower_asks_for_the_restart_again(self):
        # The start note is the one of the boot before the selection: it must not read as a fall back.
        self.tron.restart()
        self.assertEqual(self.tron.start["reason"], "NO_SELECTION")
        self.install()
        self.updater = self.host()
        self.updater.kernel_due()
        self.updater.join()
        self.assertEqual((self.tron.reboots, self.tron.selection["release"]), (2, K12))
        self.assertIsNone(self.updater.state["last"])
        self.assertEqual(self.updater.status()["kernel"]["restart"]["slot"], "recovery")
        self.assertTrue(self.updater.busy())
        self.assertTrue(self.held())
        # A restart that cannot be asked for ends the update with nothing selected.
        self.tron.reboot_code = 1
        self.updater = self.host()
        last = self.settle()
        self.assertEqual((last["result"], last["reason"], self.tron.selection), ("failed", "INTERRUPTED", None))
        self.assertFalse(self.updater.busy())
        self.assertFalse(os.path.exists(self.paths.hold))

    def test_a_host_that_starts_again_while_recovery_is_written_ends_the_update_without_a_fall_back(self):
        self.package(K12)
        self.updater.check(fetch=True)
        # kernel-write had selected the kernel when the host went down, in the boot the mower is still in.
        self.tron.state = {"release": K12, "replaced": None, "step": "staged", "recovery": "new"}
        self.tron.selection = {"release": K12, "left": 1, "confirmed": False}
        files.write_json(self.paths.kernel_pending, {"op": "install", "release": K12, "from": K11, "boot": "b1"})
        self.updater = self.host()
        last = self.settle()
        self.assertEqual((last["result"], last["reason"]), ("failed", "INTERRUPTED"))
        self.assertEqual((self.tron.reboots, self.tron.selection, self.tron.state), (0, None, None))
        self.assertIsNone(self.shown()["fallback"])
        self.assertEqual(self.events, [])
        self.assertFalse(os.path.exists(self.paths.hold))
        self.package(K12)
        self.updater.check(fetch=True)
        self.assertIsNone(self.shown()["available"]["blocked"])

    def test_a_start_note_about_another_selection_tells_no_fall_back(self):
        self.tron.start = {"decision": "boot", "reason": "COUNT_EXHAUSTED", "running": K11, "selected": K12, "left": 0}
        self.tron.selection = {"release": K13, "left": 1, "confirmed": False}
        self.tron.vendor_exit = False
        self.updater = self.host()
        self.updater.kernel_due()
        self.assertIsNone(self.shown()["fallback"])
        self.assertEqual((self.tron.selection["release"], self.events), (K13, []))

    def test_a_fall_back_is_told_once_per_boot_also_while_the_selection_stays(self):
        self.install()
        self.tron.restart()
        self.restart()
        self.tron.refuse["deselect"] = "IO"
        last = self.settle()
        self.assertEqual((last["result"], self.tron.selection["release"]), ("rolled_back", K12))
        self.assertEqual(len(self.events), 1)
        self.updater = self.host()
        self.updater.kernel_due()
        self.updater.kernel_due()
        self.assertEqual(len(self.events), 1)
        self.assertEqual(self.shown()["fallback"]["reason"], "COUNT_EXHAUSTED")

    def test_a_cut_while_recovery_was_written_is_no_fall_back(self):
        self.package(K12)
        self.updater.check(fetch=True)
        files.write_json(self.paths.kernel_pending, {"op": "install", "release": K12, "from": K11})
        self.restart()
        last = self.settle()
        self.assertEqual((last["result"], last["reason"]), ("failed", "INTERRUPTED"))
        self.assertIsNone(self.shown()["fallback"])
        self.assertEqual(self.events, [])
        self.assertFalse(os.path.exists(self.paths.hold))
        self.assertFalse(self.updater.busy())

    def test_the_event_waits_for_the_broker(self):
        self.install()
        self.tron.start_reason = "NO_MODULES"
        self.restart()
        self.updater.connected = lambda: False
        self.settle()
        self.assertEqual(self.events, [])
        # Nor before MowBite OS is heard: its bridge passes the event on.
        self.updater.connected = lambda: True
        probe = self.updater.installer.health.probe
        probe.hears = lambda: False
        self.updater.kernel_due()
        self.assertEqual(self.events, [])
        del probe.hears
        self.updater.kernel_due()
        self.updater.kernel_due()
        self.assertEqual(len(self.events), 1)
        # Kept over a start of the host as told.
        self.updater = self.host()
        self.updater.kernel_due()
        self.assertEqual(len(self.events), 1)

    def test_a_fall_back_outside_an_update_is_told_once(self):
        self.tron.selection = {"release": K12, "left": 0, "confirmed": True}
        self.tron.vendor_exit = False
        self.restart()
        self.settle()
        shown = self.shown()
        self.assertEqual((shown["fallback"]["reason"], shown["fallback"]["release"]), ("COUNT_EXHAUSTED", K12))
        self.assertEqual([event["reason"] for event in self.events], ["COUNT_EXHAUSTED"])
        self.assertIsNone(self.tron.selection)
        self.assertIsNone(self.updater.state["last"])
        self.assertEqual(self.updater.state["kernel"]["blocked"][K12]["reason"], "KERNEL_FELL_BACK")
        self.restart()
        self.settle()
        self.assertEqual(len(self.events), 1)

    def test_a_crash_of_the_kernel_counts_once_per_boot(self):
        self.write(self.paths.crash, "panic")
        for _ in range(2):
            self.updater = self.host()
            self.updater.kernel_due()
        self.assertEqual(self.shown()["crashes_since_install"], 1)


class ProbeTest(KernelBase):
    """The trial start of the installer's kernel: held as long as it runs, judged by nobody here."""

    def probe(self, marked=K12):
        """The mower restarted into K12, nothing selected, the mark of the starter naming marked; the new host."""
        self.tron.running = K12
        self.write(self.paths.osrelease, K12 + "\n")
        if marked:
            self.write(self.paths.kernel_probe_mark, json.dumps({"release": marked}))
        self.fake.stop()
        self.fake.boot += "+"
        self.write(self.paths.boot_id, self.fake.boot + "\n")
        self.updater = self.host()
        self.updater.kernel_at_boot()
        self.fake.start()
        return self.updater

    def left(self):
        return files.read_json(self.paths.hold)["until"] - time.time()

    def running_out(self, **owner):
        """hold.json ends in 30 s, and the host may ask for it again."""
        now = int(time.time())
        self.write(self.paths.hold, json.dumps({"until": now + 30, "set_at": now, **owner}))
        self.updater._kernel_hold_asked = 0.0

    def test_the_os_starts_held_and_stays_so(self):
        self.probe()
        self.assertTrue(self.held())
        self.assertGreater(self.left(), 1700)
        self.assertTrue(self.updater.status()["kernel_trial_hold"])
        # Long after what the installer asked for: renewed before it runs out, by a host that started again as well.
        for host in (self.updater, self.host()):
            self.updater = host
            self.running_out(owner=compat.HOLD_OWNER)
            self.updater.kernel_due()
            self.assertGreater(self.left(), 1700)
        self.write(self.paths.uptime, "9000 1\n")
        for _ in range(3):
            self.updater.kernel_due()
        self.assertTrue(self.held())

    def test_the_host_neither_confirms_nor_ends_it(self):
        self.probe()
        os.remove(self.paths.prefix + "/sys/mcu")
        self.write(self.paths.uptime, "9000 1\n")
        self.settle()
        self.assertFalse(self.updater.busy())
        self.assertFalse(os.path.exists(self.paths.kernel_pending))
        self.assertEqual((self.tron.reboots, self.tron.selection), (0, None))
        self.assertIsNone(self.updater.state["last"])
        self.assertTrue(self.held())

    # A selection of the app left behind names the same kernel: the note of the installer counts.
    def test_a_selection_of_the_same_kernel_changes_nothing(self):
        self.tron.selection = {"release": K12, "left": 2, "confirmed": False}
        self.probe()
        self.assertFalse(os.path.exists(self.paths.kernel_pending))
        self.settle()
        time.sleep(0.3)
        self.assertFalse(os.path.exists(self.paths.kernel_pending))
        self.assertEqual((self.tron.reboots, self.tron.selection["confirmed"]), (0, False))
        self.assertTrue(self.held())

    def test_what_took_the_hold_does_not_give_it_back(self):
        self.probe()
        self.updater.hold_for_reboot()
        self.updater.release_hold()
        self.assertTrue(self.held())

    def test_the_hold_stands_while_a_component_is_updated(self):
        self.probe()
        os.remove(self.paths.hold)
        self.updater._working = True
        self.updater.kernel_due()
        self.updater._working = False
        self.assertTrue(self.held())

    def test_the_first_os_of_a_mower_is_held_as_well(self):
        self.probe()
        # Installed in this start: the installer of the OS holds it without an owner, and only for its own time.
        self.running_out()
        self.updater.kernel_due()
        self.assertGreater(self.left(), 1700)

    # MowBite OS gives no new hold shortly before a start of the schedule; the driver goes by the file.
    def test_a_lost_hold_comes_back_before_a_start_of_the_schedule(self):
        for lose in (lambda: files.remove(self.paths.hold), self.expired):
            self.probe()
            self.fake.next_start = int(time.time()) + 1200
            lose()
            self.updater.kernel_due()
            self.assertGreater(self.left(), 1700)
            self.assertTrue(self.updater.status()["kernel_trial_hold"])

    def expired(self):
        now = int(time.time())
        self.write(self.paths.hold, json.dumps({"until": now - 5, "set_at": now - 1805, "owner": compat.HOLD_OWNER}))

    def test_an_older_os_that_drops_the_hold_does_not_end_it(self):
        self.os_api(116)
        self.probe()
        self.fake.next_start = int(time.time()) + 1200
        self.running_out(owner=compat.HOLD_OWNER)
        self.updater.kernel_due()
        self.assertGreater(self.left(), 1700)

    def test_an_os_that_does_not_answer_is_held_as_well(self):
        self.probe()
        self.fake.request_hold = lambda seconds: None
        self.expired()
        self.updater.kernel_due()
        self.assertGreater(self.left(), 1700)

    def test_an_update_of_the_app_waits_until_the_installer_is_done(self):
        self.install()
        self.tron.selection = {"release": K12, "left": 2, "confirmed": False}
        self.probe()
        self.write(self.paths.uptime, "9000 1\n")
        self.settle()
        self.assertEqual((self.tron.reboots, self.tron.selection["confirmed"]), (1, False))
        self.assertTrue(os.path.exists(self.paths.kernel_pending))
        self.assertTrue(self.held())
        for change in (self.updater.start_kernel, self.updater.rollback_kernel):
            with self.assertRaises(Refused) as refused:
                change(confirm=True)
            self.assertEqual(refused.exception.reason, "BUSY")

    def test_with_the_kernel_of_the_maker_in_boot_it_is_the_same(self):
        self.tron.boot = VENDOR
        self.probe()
        self.assertGreater(self.left(), 1700)
        self.updater.release_hold()
        self.assertTrue(self.held())
        self.tron.running = VENDOR
        files.remove(self.paths.kernel_probe_mark)
        self.write(self.paths.osrelease, VENDOR + "\n")
        self.updater = self.host()
        self.assertFalse(self.updater.status()["kernel_trial_hold"])

    def test_the_mark_counts_on_a_tron_only(self):
        self.write(self.paths.device_tree, "raspberrypi,4-model-b")
        self.probe()
        self.assertFalse(os.path.exists(self.paths.hold))

    def test_only_the_kernel_that_runs_counts_and_only_with_the_mark(self):
        for marked in (None, K13):
            with self.subTest(marked):
                self.probe(marked)
                self.assertFalse(os.path.exists(self.paths.hold))
                self.assertFalse(self.updater.status()["kernel_trial_hold"])
                self.tearDown()
                self.setUp()

    def test_back_on_the_fixed_kernel_the_hold_goes(self):
        self.probe()
        files.remove(self.paths.kernel_probe_mark)
        self.restart()
        self.assertFalse(self.updater.status()["kernel_trial_hold"])
        self.rounds(lambda: not os.path.exists(self.paths.hold))


class HoldTest(KernelBase):
    def test_the_os_starts_held_only_while_an_update_waits(self):
        self.updater.kernel_hold_at_boot()
        self.assertFalse(os.path.exists(self.paths.hold))
        self.install()
        os.remove(self.paths.hold)
        self.updater = self.host()
        before = int(time.time())
        self.updater.kernel_hold_at_boot()
        hold = files.read_json(self.paths.hold)
        self.assertGreaterEqual(hold["until"], before + 1800)
        self.assertGreaterEqual(hold["set_at"], before)

    def test_the_hold_is_kept_while_the_restart_is_awaited(self):
        self.install()
        now = int(time.time())
        asked = len(self.fake.holds)
        files.write_json(self.paths.hold, {"until": now + 60, "set_at": now - 1740})
        self.updater._kernel_hold_asked = 0.0
        self.updater.kernel_due()
        self.assertEqual((self.fake.holds[asked:], self.tron.reboots), ([1800], 1))

    def test_an_os_that_does_not_run_needs_no_hold_for_the_restart_back(self):
        self.install()
        self.restart(os_runs=False)
        self.write(self.paths.uptime, "601 1\n")
        # Its hold cannot be written either.
        self.updater.kernel_hold_at_boot = lambda: None
        os.remove(self.paths.hold)
        self.settle()
        self.assertEqual((self.tron.reboots, self.tron.selection), (2, None))

    def test_the_os_starts_held_also_when_the_recovery_at_boot_fails(self):
        os.makedirs(self.paths.var, exist_ok=True)
        files.write_json(self.paths.kernel_pending, {"op": "install", "release": K12, "from": K11, "done": True})
        tool = self.host()

        def broken():
            raise RuntimeError("no room")

        tool.recover = broken
        make, cli.make = cli.make, lambda prefix, with_broker: tool
        self.addCleanup(setattr, cli, "make", make)
        self.assertFalse(self.held())
        with self.assertRaises(RuntimeError):
            cli.main(["mowbite-update", "recover"])
        self.assertTrue(self.held())

    def test_a_hold_that_cannot_be_written_at_boot_does_not_stop_the_recovery(self):
        os.makedirs(self.paths.var, exist_ok=True)
        files.write_json(self.paths.kernel_pending, {"op": "install", "release": K12, "from": K11, "done": True})
        tool = self.host()
        ran = []

        def full():
            raise OSError(28, "No space left on device")

        tool.kernel_hold_at_boot = full
        tool.recover = lambda: ran.append(True)
        make, cli.make = cli.make, lambda prefix, with_broker: tool
        self.addCleanup(setattr, cli, "make", make)
        cli.main(["mowbite-update", "recover"])
        self.assertEqual(ran, [True])

    def test_the_hold_is_asked_for_again_before_it_runs_out(self):
        self.install()
        self.restart()
        asked = len(self.fake.holds)
        self.updater._keep_hold()
        self.assertEqual(len(self.fake.holds), asked)
        now = int(time.time())
        self.write(self.paths.hold, json.dumps({"until": now + 899, "set_at": now - 901}))
        self.updater._kernel_hold_asked = 0.0
        self.updater._keep_hold()
        self.assertEqual(self.fake.holds[asked:], [1800])
        self.assertGreaterEqual(files.read_json(self.paths.hold)["until"], now + 1800)

    def test_a_hold_that_ran_out_is_written_for_an_os_that_does_not_run(self):
        self.install()
        self.restart(os_runs=False)
        os.remove(self.paths.hold)
        self.updater._kernel_hold_asked = 0.0
        self.updater._keep_hold()
        self.assertTrue(self.held())


class RollbackTest(KernelBase):
    def on_recovery(self):
        self.install()
        self.restart()
        self.assertEqual(self.settle()["result"], "installed")

    def test_a_rollback_ends_also_when_kernel_write_tells_nothing_after_it(self):
        self.on_recovery()
        self.updater.rollback_kernel(confirm=True)
        self.updater.join()
        self.tron.refuse["status"] = "IO"
        self.restart()
        last = self.settle()
        self.assertEqual((last["result"], last["reason"]), ("failed", "KERNEL_WRITE_FAILED"))
        self.assertFalse(self.updater.busy())
        self.assertFalse(os.path.exists(self.paths.kernel_pending))
        self.assertFalse(os.path.exists(self.paths.hold))

    def test_no_way_back_on_the_fixed_kernel(self):
        with self.assertRaises(Refused) as refused:
            self.updater.rollback_kernel(confirm=True)
        self.assertEqual(refused.exception.reason, "NO_PREVIOUS")

    def test_a_kernel_from_recovery_without_its_selection_still_shows_and_goes_back(self):
        self.on_recovery()
        self.tron.selection = None
        self.paths.kernel_features = os.path.join(KERNEL_RULES, "features.json")
        self.updater.check(fetch=True)
        shown = self.shown()
        self.assertEqual((shown["slot"], shown["previous"]["revision"], shown["previous_features_off"]),
                         ("recovery", K11, {}))
        self.package(K13)
        self.updater.check(fetch=True)
        with self.assertRaises(Refused) as refused:
            self.updater.start_kernel(confirm=True)
        self.assertEqual(refused.exception.reason, "BUSY")
        self.updater.rollback_kernel(confirm=True)
        self.updater.join()
        self.assertEqual(self.tron.reboots, 2)

    def test_back_to_the_fixed_kernel_through_the_gate_without_a_write(self):
        self.on_recovery()
        calls = len(self.tron.calls)
        self.power = (20.0, True)
        self.updater.rollback_kernel(confirm=True)
        last = self.updater.join()
        self.assertEqual((last["result"], last["reason"], last["revision"]), ("refused", "BATTERY_LOW", K11))
        self.assertEqual((self.tron.reboots, self.tron.selection["release"]), (1, K12))
        self.power = (80.0, True)
        self.updater.rollback_kernel(confirm=True)
        self.updater.join()
        self.assertEqual(self.tron.calls[calls:], ["status", "cleanup", "status", "deselect"])
        self.assertEqual((self.tron.reboots, self.tron.selection), (2, None))
        status = self.updater.status()
        self.assertEqual((status["phase"], status["revision"], status["kernel"]["restart"]["slot"]),
                         ("switching", K11, "boot"))
        self.assertTrue(self.held())
        # Held for the way back, not for a kernel on trial.
        self.assertFalse(status["kernel_trial_hold"])
        self.restart()
        last = self.settle()
        self.assertEqual((last["result"], last["revision"]), ("installed", K11))
        shown = self.shown()
        self.assertEqual((shown["slot"], shown["previous"], shown["installed_at"]), ("boot", None, None))
        self.assertEqual(self.updater.state["kernel"]["blocked"][K12]["reason"], "ROLLED_BACK_BY_HAND")
        self.assertFalse(os.path.exists(self.paths.hold))
        self.assertEqual(self.events, [])

    def test_a_way_back_that_was_cut_off_says_so(self):
        self.on_recovery()
        files.write_json(self.paths.kernel_pending, {"op": "rollback", "release": K11, "from": K12})
        self.restart()
        last = self.settle()
        self.assertEqual((last["result"], last["reason"]), ("failed", "INTERRUPTED"))
        self.assertEqual(self.tron.selection["release"], K12)
        self.assertFalse(os.path.exists(self.paths.hold))
        # The kernel that still runs is confirmed again in this start as in any other.
        deadline = time.time() + 5
        while self.tron.selection["left"] != 3 and time.time() < deadline:
            time.sleep(0.01)
        self.assertEqual(self.tron.selection["left"], 3)


class RealTron:
    """kernel-write of the platform itself for the calls of FakeTron, on the files its own tests take for the flash:
    boot holds K11, recovery the kernel of the vendor."""

    def __init__(self, test):
        sys.path.insert(0, PLATFORM)
        import test_kernel_write as flash
        self.kw, self.root, self.reboots = flash.kw, test.paths.prefix, 0
        self.lock = threading.Lock()
        test.addCleanup(setattr, self.kw, "ROOT", self.kw.ROOT)
        test.addCleanup(setattr, self.kw, "LAYOUT", self.kw.LAYOUT)
        test.addCleanup(self.kw.__dict__.pop, "print", None)
        self.kw.ROOT, self.kw.LAYOUT = self.root, flash.LAYOUT
        for folder in ("dev/disk/by-partlabel", f"usr/lib/modules/{K11}/kernel", "userdata/mowbite"):
            os.makedirs(os.path.join(self.root, folder), exist_ok=True)
        uboot = b"U-Boot of this Tron".ljust(64 * 512, b"\xaa")
        images = {"uboot": uboot,
                  "boot": flash.fit(K11, b"own tree", external=True, filler=3000).ljust(4096 * 512, b"\x33"),
                  "recovery": flash.fit(VENDOR, flash.VENDOR_DTB, external=False).ljust(4096 * 512, b"\x55")}
        with open(os.path.join(self.root, "dev/mmcblk0"), "wb") as f:
            f.write(bytes(range(256)) * (self.kw.BOOT_AREA * 2))
        for name, (dev, first, count) in flash.LAYOUT.items():
            with open(os.path.join(self.root, "dev", dev), "wb") as f:
                f.write(images[name])
            os.symlink(f"../../{dev}", os.path.join(self.root, "dev/disk/by-partlabel", name))
            for field, value in (("start", first), ("size", count)):
                test.write(os.path.join(self.root, "sys/class/block", dev, field), f"{value}\n")
        test.write(os.path.join(self.root, f"usr/lib/modules/{K11}/modules.dep"), "kernel/old.ko:\n")
        self.running = K11
        # The members of a package of release the writer takes on this flash.
        self.members = lambda release: self._members(flash, release, uboot)

    @staticmethod
    def _members(flash, release, uboot):
        itb, modules = flash.fit(release, b"own tree", external=True, filler=500), flash.modules_tar(release)
        meta = {"schema": 1, "platform": "tron", "release": release, "inputs": "1" * 64,
                "boot_itb": {"size": len(itb), "sha256": flash.sha(itb)},
                "modules_tar": {"size": len(modules), "sha256": flash.sha(modules)},
                "approved": {"uboot": [flash.sha(uboot)], "fdt": [flash.sha(flash.VENDOR_DTB)]}}
        return {"boot.itb": itb, "modules.tar": modules, "kernel.json": json.dumps(meta).encode()}

    def __call__(self, argv, timeout=30, **_):
        if argv[0] == "systemctl":
            self.reboots += 1
            return 0, "", ""
        with self.lock:
            out = io.StringIO()
            self.kw.print = lambda *args, **kwargs: print(*args, **{**kwargs, "file": out, "flush": False})
            code = self.kw.main(list(argv[1:]))
            return code, out.getvalue(), ""

    # The starter of a start under the kernel release; whether it restarts the mower into recovery.
    def _starter(self, release):
        shutil.rmtree(os.path.join(self.root, "run/mowbite"), ignore_errors=True)
        with open(os.path.join(self.root, "proc/sys/kernel/osrelease"), "w") as f:
            f.write(release + "\n")
        self.running = release
        self(["kernel-write", "start"])
        return os.path.exists(os.path.join(self.root, "run/mowbite/kernel-write.restart"))

    # The mower starts again: from boot, and from there into recovery when the starter says so.
    def restart(self):
        if self._starter(K11):
            self._starter(self.selection()["release"])

    def selection(self):
        return json.loads(self(["kernel-write", "status"])[1])["selection"]


class RealWriterTest(KernelBase):
    """The same ways with kernel-write of the platform in place of its stand-in."""

    def setUp(self):
        super().setUp()
        self.tron = RealTron(self)
        self.updater = self.host()

    def package(self, release, **_):
        return super().package(release, files_in=self.tron.members(release))

    def recovery(self):
        with open(self.paths.recovery, "rb") as f:
            return f.read()

    def test_a_healthy_kernel_is_selected_confirmed_and_left_tidy(self):
        self.package(K12)
        self.updater.check(fetch=True)
        shown = self.shown()
        self.assertEqual((shown["slot"], shown["vendor_exit"], shown["available"]["revision"]), ("boot", True, K12))
        vendor = self.recovery()
        self.updater.start_kernel(confirm=True)
        self.updater.join()
        self.assertEqual((self.tron.reboots, self.tron.selection()), (1, {"release": K12, "left": 1,
                                                                          "confirmed": False}))
        self.assertNotEqual(self.recovery(), vendor)
        self.restart()
        self.assertEqual(self.tron.running, K12)
        last = self.settle()
        self.assertEqual((last["result"], last["revision"]), ("installed", K12))
        self.assertEqual(self.tron.selection(), {"release": K12, "left": 3, "confirmed": True})
        shown = self.shown()
        self.assertEqual((shown["slot"], shown["vendor_exit"], shown["running"]["revision"],
                          shown["previous"]["revision"]), ("recovery", False, K12, K11))
        self.assertIsNone(json.loads(self.tron(["kernel-write", "status"])[1])["state"])
        self.assertEqual(sorted(os.listdir(os.path.join(self.paths.prefix, "usr/lib/modules"))), [K11, K12])
        # Back by hand: the fixed kernel starts, nothing is written.
        written = self.recovery()
        self.updater.rollback_kernel(confirm=True)
        self.updater.join()
        self.assertEqual((self.tron.reboots, self.tron.selection()), (2, None))
        self.restart()
        self.assertEqual(self.tron.running, K11)
        last = self.settle()
        self.assertEqual((last["result"], last["revision"], self.shown()["slot"]), ("installed", K11, "boot"))
        self.assertEqual(self.recovery(), written)
        self.assertEqual(os.listdir(os.path.join(self.paths.prefix, "usr/lib/modules")), [K11])

    def test_a_kernel_that_is_not_healthy_goes_back_by_the_host(self):
        self.install()
        self.restart()
        os.remove(self.paths.prefix + "/sys/mcu")
        self.write(self.paths.uptime, "601 1\n")
        self.settle()
        self.assertEqual((self.tron.reboots, self.tron.selection()), (2, None))
        self.restart()
        self.assertEqual(self.tron.running, K11)
        last = self.settle()
        self.assertEqual((last["result"], last["reason"], self.shown()["fallback"]["reason"]),
                         ("rolled_back", "KERNEL_FELL_BACK", "UNHEALTHY"))
        self.assertEqual(os.listdir(os.path.join(self.paths.prefix, "usr/lib/modules")), [K11])
        self.assertEqual(self.tron.reboots, 2)

    def test_a_kernel_that_hung_is_told_by_the_starter(self):
        self.install()
        # Its one start went into recovery and never reached the host; the battery came off.
        self.tron.restart()
        self.assertEqual(self.tron.running, K12)
        self.restart()
        self.assertEqual(self.tron.running, K11)
        last = self.settle()
        self.assertEqual((last["result"], self.shown()["fallback"]["reason"]), ("rolled_back", "COUNT_EXHAUSTED"))
        self.assertEqual((self.tron.selection(), self.tron.reboots), (None, 1))

    def test_the_writer_takes_nothing_but_the_signed_package_whatever_happens_before_it_writes(self):
        folder = os.path.join(self.paths.prefix, "userdata/mowbite-kernel")
        foreign = self.tron.members(K13)["boot.itb"]

        def swapped(name, data):
            with open(os.path.join(folder, "stage", name), "wb") as f:
                f.write(data)

        for name, step, change, reason in (
                ("the image", "recovery", lambda: swapped("image", foreign), "KERNEL_WRITE_FAILED"),
                ("the package", "recovery", lambda: swapped("package.tar.gz", b"x"), "KERNEL_WRITE_FAILED"),
                ("the folder", "recovery", lambda: os.chmod(folder, 0o770), "KERNEL_WRITE_FAILED"),
                ("what the host checked", "stage", lambda: self.write(
                    os.path.join(self.paths.stage, "install", "bundle.tar.gz"), "x"), "BAD_SIGNATURE")):
            with self.subTest(name):
                self.setUp()
                vendor = self.recovery()

                def run(argv, tron=self.tron, step=step, change=change, **kwargs):
                    if argv[1:2] == [step]:
                        change()
                    return tron(argv, **kwargs)

                self.updater.run = run
                last = self.install()
                self.assertEqual((last["result"], last["reason"]),
                                 ("refused" if step == "stage" else "failed", reason))
                self.assertEqual((self.tron.reboots, self.recovery()), (0, vendor))
                self.assertFalse(os.path.exists(os.path.join(folder, "select.json")))
                self.tearDown()
        self.setUp()

    def test_what_a_power_cut_at_the_gate_left_staged_goes(self):
        code, out, _ = self.tron(["kernel-write", "stage", self.package(K12)])
        self.assertEqual((code, json.loads(out)["state"]["step"]), (0, "staged"))
        self.restart()
        # Not from under an update the owner has started meanwhile.
        with mock.patch.object(self.updater, "busy", lambda: True):
            self.updater._kernel_at_start()
        self.assertEqual(json.loads(self.tron(["kernel-write", "status"])[1])["state"]["step"], "staged")
        self.settle()
        self.assertFalse(self.updater.busy())
        self.assertIsNone(json.loads(self.tron(["kernel-write", "status"])[1])["state"])
        self.assertEqual(os.listdir(os.path.join(self.paths.prefix, "usr/lib/modules")), [K11])
        self.assertFalse(os.path.exists(os.path.join(self.paths.prefix, "userdata/mowbite-kernel/stage")))
        self.assertEqual((self.tron.reboots, self.updater.state["last"], self.shown()["fallback"]), (0, None, None))

    def test_a_package_the_writer_refuses_restarts_nothing(self):
        members = self.tron.members(K12)
        members["boot.itb"] = members["boot.itb"][:-1] + b"x"
        KernelBase.package(self, K12, files_in=members)
        self.updater.check(fetch=True)
        vendor = self.recovery()
        self.updater.start_kernel(confirm=True)
        last = self.updater.join()
        self.assertEqual((last["result"], last["reason"]), ("refused", "BAD_BUNDLE"))
        self.assertEqual((self.tron.reboots, self.tron.selection(), self.recovery()), (0, None, vendor))


class VendorTest(KernelBase):
    """boot holds the kernel of the vendor: the first MowBite kernel comes over the app as well."""

    def setUp(self):
        super().setUp()
        self.tron.boot = self.tron.running = VENDOR
        self.write(self.paths.osrelease, VENDOR + "\n")
        self.paths.kernel_features = os.path.join(KERNEL_RULES, "features.json")
        self.updater = self.host()

    def test_every_mowbite_kernel_is_newer(self):
        self.package("6.12.69-1-mowbite")
        self.updater.check(fetch=True)
        shown = self.shown()
        self.assertEqual((shown["running"]["revision"], shown["kind"], shown["slot"], shown["previous"],
                          shown["previous_features_off"]), (VENDOR, "vendor", "boot", None, {}))
        self.assertEqual(shown["available"]["revision"], "6.12.69-1-mowbite")

    def test_confirmed_and_back_again(self):
        self.install()
        self.restart()
        self.assertEqual(self.settle()["result"], "installed")
        shown = self.shown()
        self.assertEqual((shown["kind"], shown["slot"], shown["previous"]["revision"]), ("mowbite", "recovery", VENDOR))
        # Its nf_tables and TUN are missing: neither the rules of the repeater and the modem nor a tunnel.
        self.assertEqual(shown["previous_features_off"], dict.fromkeys(
            ("cellular", "cellular_vpn", "remote", "repeater", "watchdog_reboot"), "KERNEL_VENDOR"))
        self.updater.rollback_kernel(confirm=True)
        self.updater.join()
        self.restart()
        self.assertEqual((self.settle()["result"], self.tron.running), ("installed", VENDOR))
        self.assertFalse(self.held() or self.updater.busy())

    def test_a_kernel_that_is_not_healthy_goes_back_to_it(self):
        self.install()
        self.write(self.paths.uptime, f"{kernel.LIMITS['check_s'] + 1}.00 50.00\n")
        self.restart(os_runs=False)
        self.settle()
        self.assertEqual((self.tron.reboots, self.tron.selection), (2, None))
        self.restart()
        self.assertEqual((self.settle()["reason"], self.tron.running), ("KERNEL_FELL_BACK", VENDOR))
        self.assertFalse(self.held())

    def test_after_the_way_back_of_the_installer_it_is_offered_again(self):
        self.install()
        self.restart()
        self.assertEqual(self.settle()["result"], "installed")
        # The installer wrote boot and recovery from the backup; the selection on /userdata is still there.
        self.tron.vendor_exit, self.tron.start_reason = True, "SHA_MISMATCH"
        self.restart()
        self.settle()
        self.updater.check(fetch=True)
        shown = self.shown()
        self.assertEqual((shown["kind"], shown["slot"], shown["fallback"]), ("vendor", "boot", None))
        self.assertEqual(shown["available"]["revision"], K12)
        self.assertIsNone(self.tron.selection)
        self.assertEqual(self.updater.state["kernel"]["blocked"], {})
        self.assertFalse(self.held() or self.updater.busy())

    def test_not_while_the_first_installation_is_on_trial(self):
        self.package(K12)
        self.updater.check(fetch=True)
        self.write(self.paths.trial, "")
        with self.assertRaises(Refused) as refused:
            self.updater.start_kernel(confirm=True)
        self.assertEqual(refused.exception.reason, "BUSY")


class OlderBaseTest(KernelBase):
    """The mower went back to a base system without kernel-write."""

    def without_writer(self):
        os.remove(self.paths.kernel_write)
        self.restart()

    def test_an_update_that_waits_ends_under_the_kernel_in_boot(self):
        self.install()
        self.tron.selection = None
        self.without_writer()
        self.assertEqual(self.settle()["reason"], "KERNEL_WRITE_FAILED")
        self.assertFalse(self.held() or self.updater.busy() or os.path.exists(self.paths.kernel_pending))

    def test_a_confirmed_kernel_leaves_nothing_behind(self):
        self.install()
        self.restart()
        self.assertEqual(self.settle()["result"], "installed")
        self.tron.selection = None
        self.without_writer()
        self.settle()
        self.assertFalse(self.held() or self.updater.busy())
        self.assertIsNone(self.shown())

    def test_a_kernel_nobody_can_confirm_holds_the_mower_only_until_its_deadline(self):
        self.install()
        self.without_writer()
        self.assertEqual(self.tron.running, K12)
        self.updater.kernel_due()
        time.sleep(3 * kernel_update.START_WAIT)
        self.assertTrue(self.held() and self.updater.busy())
        self.write(self.paths.uptime, f"{kernel.LIMITS['battery_after_s']}.00 50.00\n")
        self.assertEqual(self.updater.join()["reason"], "KERNEL_WRITE_FAILED")
        self.assertFalse(self.held() or self.updater.busy())
        # The mark of its starter is still there: the next host of this boot takes nothing up again.
        self.updater = self.host()
        self.updater.kernel_at_boot()
        self.settle()
        self.assertFalse(self.held() or self.updater.busy())


if __name__ == "__main__":
    unittest.main()
