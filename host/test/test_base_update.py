"""Tests of base systems over the app (base_update.py): the gate, the hold over the restarts, confirm, the way back and
what follows the owner into the other system, against a stand-in for base_write.py and base_init.sh; RealWriterTest runs
base_write.py itself with packages of make-update.py.

  python3 -I host/test/test_base_update.py
"""
import io
import json
import os
import shutil
import subprocess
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
import support  # noqa: E402
import test_base_write as real  # noqa: E402
from mowbite_host import (Refused, base, base_update, bundle, command, compat, files, firmware_hold,  # noqa: E402
                          kernel_update, ssh)
from test_kernel_update import K11, K12, VENDOR, FakeTron, KernelBase  # noqa: E402
from test_updater import A, B  # noqa: E402

B1, B2, B3 = "b1" * 6, "b2" * 6, "b3" * 6
TRIES = 5


class FakeBase(FakeTron):
    """base_write as well: the systems by their id, None for the one of the partition; refuse and late as there, for the
    steps of base_write with base_ before them."""

    def __init__(self):
        super().__init__()
        self.systems = {None: {"base": 12, "serial": 100}}
        self.system = None
        self.select = []
        self.fresh = self.trial = self.kept = self.last = None
        self.same = True
        self.uptimes = 0
        self.carried = 0

    def __call__(self, argv, timeout=30, **how):
        if argv[0] != sys.executable:
            return super().__call__(argv, timeout, **how)
        step = argv[3]
        self.calls.append("base_" + step)
        why = self.refuse.get("base_" + step)
        answer = None if why else getattr(self, "_base_" + step)(*argv[4:])
        why = why or (answer if isinstance(answer, str) else None) or self.late.get("base_" + step)
        if why:
            return 1, json.dumps({"error": why, "message": "refused in the test"}), ""
        how.get("on_line", str)('{"done": 1, "total": 2}\n')
        return 0, '{"done": 1, "total": 2}\n' + json.dumps(answer or {}) + "\n", ""

    def _base_status(self):
        first = next((x for x in self.select if x[1] > 0), None)
        back = None
        if self.system is not None:
            name = next((x[0] for x in self.select if x[2] == "kept" and x[1] > 0 and x[0] != self.system), None)
            back = {"id": name, **self.systems[name], "same": self.same}
        return {"running": self.system, **self.systems[self.system], "back": back,
                "selected": first and {"id": first[0], "left": first[1], "state": first[2]}, "fresh": self.fresh,
                "trial": self.trial, "kept": self.kept, "last": self.last}

    def _base_settle(self):
        for name, left, _ in list(self.select):
            if left == 0 and name != self.system:
                self.uptimes += 1
                self.last = {"id": name, "reason": "UNCONFIRMED" if name == self.trial else "NOT_HEALTHY",
                             "t": self.uptimes}
                self.trial = None if self.trial == name else self.trial
                self.kept = None if self.kept == name else self.kept
        self.select = [x for x in self.select if x[1] > 0 or x[0] == self.system]
        return {"last": self.last}

    def _base_stage(self, package):
        with tarfile.open(package) as tar:
            meta = json.load(tar.extractfile("base.json"))
        self.fresh = meta["id"]
        self.systems[self.fresh] = {"base": meta["base"], "serial": meta["serial"]}
        return {key: meta[key] for key in ("id", "base", "serial", "host")}

    def _base_choose(self, name):
        if self.fresh != name:
            return "NOT_STAGED"
        self.fresh, self.trial = None, name
        self.select = [(name, 1, "trial")] + [x for x in self.select if x[2] == "kept"]
        return {"id": name}

    def _base_confirm(self, name):
        if self.system != name:
            return "NOT_RUNNING"
        self.kept, self.trial, self.select = name, None, [(name, TRIES, "kept")]
        return {"id": name, "left": TRIES, "same": self.same}

    def _base_carry(self):
        self.carried += 1
        self.same = True
        return {"same": True}

    def _base_withdraw(self):
        if self.trial is not None and self.system == self.trial:
            return "TRIAL_RUNNING"
        self.select, self.trial = [x for x in self.select if x[2] == "kept"], None
        return {"id": self.select[0][0] if self.select else None}

    def _base_deselect(self):
        self.select = [x for x in self.select if x[2] == "kept" and x[0] != self.system]
        self.trial, self.kept = None, self.select[0][0] if self.select else None
        return {"id": self.kept}

    def _base_cleanup(self):
        keep = {None, self.system, self.kept, *(x[0] for x in self.select)}
        self.systems = {name: what for name, what in self.systems.items() if name in keep}
        self.fresh = None
        return {"removed": []}

    def restart(self):
        super().restart()
        self.system = None
        for i, (name, left, state) in enumerate(self.select):
            if left > 0:
                self.select[i] = (name, left - 1, state)
                self.system = name
                break


class BaseBase(KernelBase):
    def setUp(self):
        super().setUp()
        self.os_api(compat.BASE_API)
        self.tron = FakeBase()
        # Every mower but the first has the kernel of the vendor.
        self.tron.boot = self.tron.running = VENDOR
        self.write(self.paths.osrelease, VENDOR + "\n")
        self.write(self.paths.base_write, "")
        os.makedirs(self.paths.systems[0])
        self.write(os.path.join(self.paths.host_seed, "bundle.json"),
                   json.dumps({"format": 2, "component": "host", "revision": "5eed", "serial": 50}))
        self.updater = self.host()

    def base_package(self, revision=B1, serial=200, namespace="mowbite-base", files_in=None, **said):
        meta = {"schema": 1, "platform": "tron", "base": 12, "serial": serial, "host": 1, "id": revision,
                "list": {"size": 1, "sha256": revision + "0" * 52}, "root": {"size": 1, "sha256": "0" * 64},
                "space": 4096, **said}
        path = os.path.join(self.paths.inbox, f"mowbite-base-{revision}.tar")
        with tarfile.open(path, "w") as tar:
            for name, data in (files_in or {"base.json": json.dumps(meta).encode(), "files.list": b"x",
                                            "root.tar.gz": b"y"}).items():
                info = tarfile.TarInfo(name)
                info.size = len(data)
                tar.addfile(info, io.BytesIO(data))
        self.sign(path, namespace)
        return path

    def base_shown(self):
        return self.updater.status()["base"]

    def install_base(self, revision=B1, **said):
        self.base_package(revision, **said)
        self.updater.check(fetch=True)
        self.updater.start_base(confirm=True)
        return self.updater.join()

    # The main loop of the new host until its worker ended; the last result.
    def settle_base(self):
        self.updater.kernel_due()
        self.updater.base_due()
        last = self.updater.join()
        self.updater.kernel_due()
        self.updater.base_due()
        return last

    def rounds(self, done):
        end = time.time() + 5
        while not done() and time.time() < end:
            self.updater.kernel_due()
            self.updater.base_due()
            time.sleep(0.02)
        self.assertTrue(done())

    # B1 installed and confirmed.
    def in_b1(self):
        self.install_base()
        self.restart()
        self.assertEqual(self.settle_base()["result"], "installed")
        self.rounds(lambda: self.tron.carried > 0)

    def refused(self, call, reason, **fields):
        with self.assertRaises(Refused) as why:
            call()
        self.assertEqual((why.exception.reason, why.exception.fields), (reason, fields))


class PackageTest(BaseBase):
    def test_a_package_signed_for_the_base_with_a_key_of_the_host_is_a_bundle(self):
        path = self.base_package()
        staged = bundle.stage(path, path + ".sig", "base", os.path.join(self.root, "stage"), self.paths.signers)
        self.assertEqual((staged.revision, staged.serial, staged.meta["version"], staged.meta["host"], staged.size),
                         (B1, 200, "12", 1, 4096))
        self.assertEqual(bundle.stage_any(path, path + ".sig", os.path.join(self.root, "any"),
                                          self.paths.signers).meta["component"], "base")

    def test_a_key_that_does_not_hold_for_the_host_holds_for_no_base_system(self):
        self.write(self.paths.signers, f'mowbite namespaces="mowbite-os,mowbite-kernel" {self.public()}\n')
        path = self.base_package()
        with self.assertRaises(Refused) as why:
            bundle.stage(path, path + ".sig", "base", os.path.join(self.root, "stage"), self.paths.signers)
        self.assertEqual(why.exception.reason, "BAD_SIGNATURE")
        self.updater.check(fetch=True)
        self.assertIsNone(self.base_shown())

    def test_a_package_signed_as_something_else_or_not_as_it_has_to_be_is_left_out(self):
        for how in ({"namespace": "mowbite-host"}, {"namespace": "mowbite-kernel"}, {"id": "../x"}, {"serial": 0},
                    {"space": "1"}, {"schema": 2}, {"files_in": {"base.json": b"{}"}}):
            path = self.base_package(**how)
            self.updater.check(fetch=True)
            self.assertIsNone(self.base_shown()["available"], how)
            os.remove(path)


class OfferTest(BaseBase):
    def test_the_base_system_is_a_field_of_its_own_never_a_component(self):
        self.base_package()
        self.updater.check(fetch=True)
        status = self.updater.status()
        self.assertEqual([c["id"] for c in status["components"]], ["os", "app", "host"])
        self.assertEqual(status["base"], {
            "id": "base", "name": "MowBite Base", "running": {"revision": "installer", "date": 100, "version": "12"},
            "available": {"revision": B1, "date": 200, "min_app": None, "version": "12", "blocked": None,
                          "from": "inbox", "news": False},
            "previous": None, "installed_at": None, "auto": False, "fallback": None, "restart": None,
            "times": base.TIMES})
        self.assertIs(status["base_trial_hold"], False)

    def test_none_where_the_mower_takes_none(self):
        for change in (lambda: os.remove(self.paths.base_write), lambda: os.remove(self.paths.device_tree),
                       lambda: self.tron.refuse.update(base_status="STATE")):
            self.setUp()
            change()
            path = self.base_package()
            self.updater.check(fetch=True)
            self.assertIsNone(self.base_shown())
            self.refused(lambda: self.updater.start_base(confirm=True), "UNSUPPORTED")
            self.refused(lambda: self.updater.rollback_base(confirm=True), "UNSUPPORTED")
            self.assertTrue(os.path.exists(path))
            self.tearDown()
        self.setUp()

    def test_a_host_or_an_os_too_old_blocks_it(self):
        self.base_package(host=10 ** 10)
        self.updater.check(fetch=True)
        self.assertEqual(self.base_shown()["available"]["blocked"]["reason"], "HOST_TOO_OLD")
        self.updater.start_base(confirm=True)
        self.assertEqual(self.updater.join()["reason"], "HOST_TOO_OLD")
        self.assertNotIn("base_stage", self.tron.calls)
        self.base_package()
        for api in (compat.KERNEL_API, compat.BASE_API - 1, None):
            with self.subTest(api=api):
                self.os_api(api)
                self.updater.check(fetch=True)
                self.assertEqual(self.base_shown()["available"]["blocked"]["reason"], "OS_TOO_OLD")
                self.updater.start_base(confirm=True)
                self.assertEqual(self.updater.join()["reason"], "OS_TOO_OLD")
                self.assertNotIn("base_stage", self.tron.calls)
        self.os_api(compat.BASE_API)
        self.updater.check(fetch=True)
        self.assertIsNone(self.base_shown()["available"]["blocked"])

    def test_only_a_newer_one_is_offered(self):
        self.base_package(serial=100)
        self.updater.check(fetch=True)
        self.assertIsNone(self.base_shown()["available"])


class UpdateTest(BaseBase):
    def test_only_with_confirm_and_never_by_itself(self):
        self.base_package()
        self.updater.check(fetch=True)
        self.refused(self.updater.start_base, "BASE_CONFIRM_NEEDED")
        self.refused(lambda: self.updater.start("base"), "BASE_CONFIRM_NEEDED")
        self.assertEqual(self.tron.reboots, 0)

    def test_installed_held_until_confirmed(self):
        self.install_base()
        self.assertEqual(self.tron.reboots, 1)
        self.assertEqual([c for c in self.tron.calls if c in ("base_stage", "base_choose")],
                         ["base_stage", "base_choose"])
        status = self.updater.status()
        self.assertEqual((status["phase"], status["component"], status["revision"]), ("switching", "base", B1))
        self.assertEqual(status["base"]["restart"]["system"], "new")
        self.assertTrue(status["base_trial_hold"] and self.held() and self.updater.busy())
        self.restart()
        self.assertEqual(self.tron.system, B1)
        self.assertTrue(self.held())
        self.assertEqual(self.updater.status()["component"], "base")
        last = self.settle_base()
        self.assertEqual((last["result"], last["component"], last["revision"], last["name"]),
                         ("installed", "base", B1, "MowBite Base"))
        self.assertEqual((self.tron.kept, self.tron.trial, self.tron.select), (B1, None, [(B1, TRIES, "kept")]))
        self.assertFalse(self.held() or self.updater.busy() or os.path.exists(self.paths.base_pending))
        shown = self.base_shown()
        self.assertEqual((shown["running"]["revision"], shown["previous"]["revision"]), (B1, "installer"))
        self.assertIsNotNone(shown["installed_at"])
        self.assertEqual(self.events, [])

    def test_a_system_that_does_not_come_up_is_told_and_not_offered_again(self):
        self.install_base()
        self.tron.restart()
        self.restart()
        self.assertIsNone(self.tron.system)
        last = self.settle_base()
        self.assertEqual((last["result"], last["reason"]), ("rolled_back", "BASE_FELL_BACK"))
        self.assertFalse(self.held())
        shown = self.base_shown()
        self.assertEqual((shown["fallback"]["reason"], shown["fallback"]["revision"]), ("COUNT_EXHAUSTED", B1))
        self.assertEqual([(e["type"], e["reason"], e["revision"]) for e in self.events],
                         [("BASE_FELL_BACK", "COUNT_EXHAUSTED", B1)])
        self.base_package()
        self.updater.check(fetch=True)
        self.assertEqual(self.base_shown()["available"]["blocked"]["reason"], "BASE_FELL_BACK")
        # Told once, also over the next starts of the host.
        self.restart()
        self.settle_base()
        self.assertEqual(len(self.events), 1)

    def test_a_system_that_is_not_healthy_in_time_goes_back(self):
        self.install_base()
        self.write(self.paths.uptime, f"{base.TIMES['check_s'] + 1}.00 50.00\n")
        self.fake.down_after_start = True
        self.restart(os_runs=False)
        self.settle_base()
        self.assertEqual(self.tron.reboots, 2)
        self.assertEqual(self.updater.status()["base"]["restart"]["system"], "before")
        self.assertNotIn("base_confirm", self.tron.calls)
        self.write(self.paths.uptime, "90.00 50.00\n")
        self.restart()
        self.assertIsNone(self.tron.system)
        self.assertEqual(self.settle_base()["reason"], "BASE_FELL_BACK")
        self.assertEqual(self.base_shown()["fallback"]["reason"], "UNHEALTHY")
        self.assertFalse(os.path.exists(self.paths.base_unhealthy))

    def test_what_the_kernel_brought_up_before_has_to_come_up_and_nothing_else(self):
        os.remove(self.paths.prefix + "/sys/wlan")
        self.install_base()
        self.assertEqual(files.read_json(self.paths.base_pending)["checks"], ["mcu"])
        self.restart()
        self.assertEqual(self.settle_base()["result"], "installed")
        self.setUp()
        self.install_base()
        os.remove(self.paths.prefix + "/sys/mcu")
        self.write(self.paths.uptime, f"{base.TIMES['check_s'] + 1}.00 50.00\n")
        self.restart()
        self.settle_base()
        self.assertNotIn("base_confirm", self.tron.calls)
        self.assertEqual(self.tron.reboots, 2)

    def test_a_confirm_that_fails_goes_back(self):
        self.install_base()
        self.tron.refuse["base_confirm"] = "FAILED"
        self.restart()
        self.settle_base()
        self.assertEqual(self.tron.reboots, 2)
        self.assertTrue(self.held())

    def test_the_hold_stays_while_a_system_on_trial_cannot_go_back(self):
        self.install_base()
        self.tron.refuse["base_confirm"] = "FAILED"
        self.tron.reboot_code = 1
        with mock.patch.object(kernel_update, "TRIAL_EVERY", 0.01):
            self.restart()
            self.assertEqual(self.settle_base()["reason"], "UNHEALTHY")
            self.assertTrue(self.held() and self.updater.busy())
            reboots = self.tron.reboots
            self.tron.reboot_code = 0
            self.rounds(lambda: self.tron.reboots > reboots)
        self.restart()
        self.assertEqual(self.settle_base()["reason"], "BASE_FELL_BACK")
        self.assertFalse(self.held())

    def test_a_writer_that_never_answers_holds_the_mower_only_as_long_as_it_may_be_a_trial(self):
        self.install_base()
        self.tron.refuse["base_status"] = "FAILED"
        with mock.patch.object(kernel_update, "TRIAL_EVERY", 0.01):
            self.restart()
            self.assertEqual(self.settle_base()["reason"], "BASE_WRITE_FAILED")
            self.assertTrue(self.held())
            self.write(self.paths.uptime, f"{base.TIMES['battery_after_s'] + 1}.00 50.00\n")
            self.rounds(lambda: not self.updater.busy())
        self.assertFalse(self.held())

    def test_a_switch_that_fails_restarts_nothing(self):
        for step, reason in (("base_stage", "BASE_WRITE_FAILED"), ("base_choose", "BASE_WRITE_FAILED")):
            self.setUp()
            self.tron.refuse[step] = "OWN_MISSING"
            last = self.install_base()
            self.assertEqual((last["reason"], self.tron.reboots), (reason, 0), step)
            self.assertFalse(self.held() or self.updater.busy() or self.tron.select)

    def test_a_second_update_that_fails_leaves_the_confirmed_system_selected(self):
        for step in ("base_stage", "base_choose"):
            self.setUp()
            self.in_b1()
            self.tron.refuse[step] = "OWN_MISSING"
            self.assertEqual(self.install_base(B2, serial=300)["reason"], "BASE_WRITE_FAILED", step)
            self.assertEqual((self.tron.select, self.tron.reboots), ([(B1, TRIES, "kept")], 1), step)
            self.restart()
            self.assertEqual((self.tron.system, self.base_shown()["fallback"]), (B1, None), step)

    def test_a_second_update_cut_off_leaves_the_confirmed_system_selected(self):
        self.in_b1()
        self.install_base(B2, serial=300)
        # The power went while it was chosen.
        self.tron.select, self.tron.trial = [(B1, TRIES, "kept")], None
        files.write_json(self.paths.base_pending, {**files.read_json(self.paths.base_pending), "done": False})
        self.restart()
        self.assertEqual(self.settle_base()["reason"], "INTERRUPTED")
        self.assertEqual((self.tron.system, [x[0] for x in self.tron.select]), (B1, [B1]))
        self.assertFalse(self.held())

    def test_a_second_update_that_falls_back_ends_in_the_confirmed_system(self):
        self.in_b1()
        installed = self.base_shown()["installed_at"]
        self.install_base(B2, serial=300)
        self.tron.restart()
        self.assertEqual(self.tron.system, B2)
        self.restart()
        last = self.settle_base()
        self.assertEqual((last["reason"], last["revision"], self.tron.system), ("BASE_FELL_BACK", B2, B1))
        shown = self.base_shown()
        self.assertEqual((shown["running"]["revision"], shown["installed_at"]), (B1, installed))
        self.assertIsNotNone(installed)

    def test_how_far_the_unpacking_is(self):
        seen, changed = [], self.updater._changed

        def told():
            seen.append((self.updater.status()["phase"], self.updater.status()["percent"]))
            changed()
        with mock.patch.object(self.updater, "_changed", told):
            self.install_base()
        self.assertIn(("unpacking", 50), seen)

    def test_a_refusal_of_the_writer_has_its_reason(self):
        for code, reason in (("SIGNATURE", "BAD_SIGNATURE"), ("SPACE", "UPDATE_NO_SPACE"), ("PACKAGE", "BAD_BUNDLE")):
            self.setUp()
            self.tron.refuse["base_stage"] = code
            self.assertEqual(self.install_base()["reason"], reason)

    def test_a_restart_that_fails_selects_nothing(self):
        self.tron.reboot_code = 1
        self.assertEqual(self.install_base()["reason"], "INTERNAL")
        self.assertEqual((self.tron.select, self.tron.trial), ([], None))
        self.assertFalse(self.held())

    def test_a_power_cut_before_the_choice_fell_back_to_nothing(self):
        self.install_base()
        self.tron.select, self.tron.trial, self.tron.fresh = [], None, B1
        files.write_json(self.paths.base_pending, {**files.read_json(self.paths.base_pending), "done": False})
        self.restart()
        last = self.settle_base()
        self.assertEqual((last["result"], last["reason"]), ("failed", "INTERRUPTED"))
        self.assertIsNone(self.base_shown()["fallback"])
        self.assertIsNone(self.tron.fresh)

    def test_an_end_told_before_speaks_for_no_later_update(self):
        self.install_base()
        self.tron.restart()
        self.restart()
        self.assertEqual(self.settle_base()["reason"], "BASE_FELL_BACK")
        self.updater.check(fetch=True)
        self.updater.start_base(revision=B1, confirm=True)
        self.updater.join()
        self.tron.select, self.tron.trial = [], None
        files.write_json(self.paths.base_pending, {**files.read_json(self.paths.base_pending), "done": False})
        self.restart()
        last = self.settle_base()
        self.assertEqual((last["result"], last["reason"]), ("failed", "INTERRUPTED"))

    def test_a_restart_that_does_not_come_is_asked_for_once_more(self):
        self.install_base()
        self.updater = self.host()
        self.settle_base()
        self.assertEqual(self.tron.reboots, 2)
        self.updater = self.host()
        self.assertEqual(self.settle_base()["reason"], "INTERRUPTED")
        self.assertEqual(self.tron.select, [])
        self.assertFalse(self.held())

    def test_a_host_that_starts_again_after_the_confirm_gives_the_result(self):
        self.install_base()
        self.restart()
        self.tron._base_confirm(B1)
        self.assertEqual(self.settle_base()["result"], "installed")
        self.assertFalse(self.held())

    def test_the_gate_is_the_one_of_a_kernel(self):
        self.power = (30.0, True)
        last = self.install_base()
        self.assertEqual((last["reason"], last["limit"], self.tron.reboots), ("BATTERY_LOW", 50, 0))
        self.assertIsNone(self.tron.fresh)

    def test_what_an_update_left_unpacked_goes(self):
        self.tron.fresh = B1
        self.settle_base()
        self.rounds(lambda: self.tron.fresh is None)


class OneAtATimeTest(BaseBase):
    def test_no_base_system_while_a_kernel_or_the_installer_is_on_trial(self):
        self.base_package()
        self.updater.check(fetch=True)
        self.write(self.paths.trial, "")
        self.refused(lambda: self.updater.start_base(confirm=True), "BUSY")
        os.remove(self.paths.trial)
        self.write(self.paths.kernel_probe_mark, json.dumps({"release": VENDOR}))
        self.refused(lambda: self.updater.start_base(confirm=True), "BUSY", state="KERNEL_TRIAL")
        os.remove(self.paths.kernel_probe_mark)
        self.tron.boot = self.tron.running = K11
        self.write(self.paths.osrelease, K11 + "\n")
        self.updater = self.host()
        self.updater.check(fetch=True)
        self.tron.selection = {"release": K12, "left": 1, "confirmed": False}
        self.refused(lambda: self.updater.start_base(confirm=True), "BUSY", state="KERNEL_TRIAL")

    def test_no_kernel_while_a_base_system_waits_and_none_is_judged(self):
        self.tron.boot = self.tron.running = K11
        self.write(self.paths.osrelease, K11 + "\n")
        self.updater = self.host()
        self.package(K12)
        self.install_base()
        self.restart()
        self.updater.check(fetch=True)
        self.refused(lambda: self.updater.start_kernel(confirm=True), "BUSY")
        self.updater.kernel_due()
        self.assertFalse(self.updater._kernel_looked)
        self.assertEqual(self.settle_base()["result"], "installed")
        self.assertTrue(self.updater._kernel_looked)

    def test_another_one_only_once_the_first_is_confirmed(self):
        self.in_b1()
        self.assertIsNone(self.base_shown()["available"])
        self.install_base(B2, serial=300)
        self.assertEqual(self.tron.select, [(B2, 1, "trial"), (B1, TRIES, "kept")])
        self.assertEqual(files.read_json(self.paths.base_pending)["from"], B1)
        self.restart()
        self.assertEqual(self.base_shown()["previous"]["revision"], B1)
        self.assertEqual(self.settle_base()["result"], "installed")
        # Confirmed it goes back to the system of the partition alone.
        self.assertEqual(self.base_shown()["previous"]["revision"], "installer")


# The mower fell back to a base system the installed OS does not run in: the way out goes over the app.
class HaltedTest(BaseBase):
    def setUp(self):
        super().setUp()
        self.addCleanup(mock.patch.stopall)
        self.write(self.paths.base, "12\n")
        self.halt()

    def halt(self, reason="BASE_TOO_OLD"):
        self.fake.stop()
        self.fake.session(clean=False, boot_id="before")
        self.fake.running, self.power = True, None
        # Nobody hears what the host asks for.
        for name in ("request_hold", "release_hold"):
            mock.patch.object(self.fake, name, lambda *_: None).start()
        self.write(self.paths.halt, f"MOWBITE_OS_HALT reason={reason} data_schema=- image_schema=- It halted.\n")

    # The mower comes up in the new base system, where the OS runs.
    def comes_up(self):
        os.remove(self.paths.halt)
        mock.patch.stopall()
        self.power = (80.0, True)
        self.restart()

    def test_the_newer_base_system_is_installed_and_the_mower_held_over_it(self):
        self.install_base(base=13)
        self.assertEqual(self.tron.reboots, 1)
        self.assertTrue(self.held())
        self.assertEqual(files.read_json(self.paths.hold)["owner"], compat.HOLD_OWNER)
        self.assertFalse(os.path.lexists(self.paths.restart_hold))
        self.comes_up()
        self.assertTrue(self.held())
        self.assertEqual(self.settle_base()["result"], "installed")
        self.assertFalse(self.held())

    # What fell back before is blocked for the automatic only.
    def test_the_one_that_fell_back_can_be_tried_again(self):
        self.updater._block(base_update.BASE, B1, "BASE_FELL_BACK", "rolled_back")
        self.install_base(base=13)
        self.assertEqual(self.tron.reboots, 1)

    def test_another_halt_or_no_broker_keeps_the_gate_closed(self):
        self.halt("SCHEMA_NEWER")
        self.assertEqual((self.install_base(base=13)["reason"], self.tron.reboots), ("NO_HOLD", 0))
        self.halt()
        self.updater.connected = lambda: False
        self.assertEqual((self.install_base(base=13)["reason"], self.tron.reboots), ("BUSY", 0))
        self.assertFalse(self.held())

    # A board was not finished when the mower fell back: only an OS that runs can end that hold, so the base system goes
    # in under it, and it stands on.
    def test_the_newer_base_system_goes_in_under_the_firmware_hold(self):
        firmware_hold.close(self.paths, "chassis", "0.6.41")
        stands = firmware_hold.read(self.paths)
        self.install_base(base=13)
        self.assertEqual(self.tron.reboots, 1)
        self.comes_up()
        self.assertEqual(self.settle_base()["result"], "installed")
        self.assertEqual(firmware_hold.read(self.paths), stands)

    def test_nothing_else_goes_in_under_the_firmware_hold(self):
        firmware_hold.close(self.paths, "chassis", "0.6.41")
        self.refused(lambda: self.updater.start_kernel(confirm=True), "FIRMWARE_LOCKED")
        self.refused(lambda: self.updater.rollback_base(confirm=True), "FIRMWARE_LOCKED")
        self.halt("SCHEMA_NEWER")
        self.refused(lambda: self.updater.start_base(confirm=True), "FIRMWARE_LOCKED")
        self.comes_up()
        self.refused(lambda: self.updater.start_base(confirm=True), "FIRMWARE_LOCKED")
        self.assertEqual(self.tron.reboots, 0)

    # Nobody judged the crash the mower fell back from: the OS that starts next is held for it.
    def test_a_crash_not_judged_yet_holds_the_next_os(self):
        self.write(self.paths.crash, "1766600000 Kernel panic - not syncing: Oops at foo\n")
        self.install_base(base=13)
        self.assertEqual(self.tron.reboots, 1)
        hold = files.read_json(self.paths.restart_hold)
        self.assertEqual((hold["cause"], hold["crashed_at"], hold["detail"]),
                         ("KERNEL_CRASH", 1766600000, "Kernel panic - not syncing: Oops at foo"))

    def test_a_hold_of_an_earlier_restart_stays_as_it_is(self):
        self.write(self.paths.crash, "1766600000 Oops\n")
        self.write(self.paths.restart_hold, '{"cause": "POWER_LOSS"}\n')
        self.install_base(base=13)
        self.assertEqual((self.tron.reboots, files.read_json(self.paths.restart_hold)), (1, {"cause": "POWER_LOSS"}))

    # The restart asks for the hold once more: written anew, not only what is left of it.
    def test_the_hold_is_new_at_the_restart(self):
        def last(tool, system):
            old = files.read_json(self.paths.hold)
            files.write_json(self.paths.hold, {**old, "until": int(time.time()) + 5})
            tool._keep_hold(force=True)
        with mock.patch.object(base_update.BaseUpdates, "_carry_last", last):
            self.install_base(base=13)
        self.assertEqual(self.tron.reboots, 1)

    # A switch that fails leaves no hold behind that nobody could give back.
    def test_a_switch_that_fails_takes_its_hold_along(self):
        self.tron.refuse["base_choose"] = "WRITE"
        self.assertEqual(self.install_base(base=13)["reason"], "BASE_WRITE_FAILED")
        self.assertEqual((self.tron.reboots, self.held()), (0, False))

    def test_no_kernel_that_way(self):
        self.assertEqual((self.install()["reason"], self.tron.reboots), ("NO_HOLD", 0))

    # Back to an installation that needs the newer base system too would only halt again.
    def test_no_way_back_to_one_that_halts_as_well(self):
        os.makedirs(self.paths.os.of(B), exist_ok=True)
        os.symlink(B, self.paths.os.previous)
        self.write(os.path.join(self.paths.os.of(B), "bundle.json"),
                   json.dumps({"api": compat.KERNEL_API, "base": 13}))
        self.updater.rollback("os")
        last = self.updater.join()
        self.assertEqual((last["result"], last["reason"]), ("refused", "BASE_TOO_OLD"))
        self.assertEqual(os.readlink(self.paths.os.current), A)

    # The bundle of a host names the oldest base system it runs in; the OS of the same commit may need a newer one.
    def test_the_host_goes_back_whatever_base_system_its_os_needs(self):
        seen = []
        os.makedirs(self.paths.os.of(B), exist_ok=True)
        self.write(os.path.join(self.paths.os.of(B), "bundle.json"),
                   json.dumps({"api": compat.KERNEL_API, "base": 13}))
        place = self.paths.host
        for revision, link in ((A, place.current), (B, place.previous)):
            os.makedirs(place.of(revision))
            self.write(os.path.join(place.of(revision), "bundle.json"), json.dumps({"base": 12}))
            os.symlink(revision, link)
        switch = mock.patch.object(self.updater, "_switch", lambda _, to, **__: seen.append(to) or (True, ""))
        with switch:
            self.updater.rollback("host")
            self.updater.join()
        self.assertEqual(seen, [B])

    # An OS that halted judges no crash: the way back to another one is open, and that one starts held.
    def test_a_crash_keeps_no_halted_os_from_going_back(self):
        self.write(self.paths.crash, "1766600000 Oops\n")
        self.assertIsNone(self.updater._closed(False, True, still=True))
        self.assertEqual(files.read_json(self.paths.restart_hold)["cause"], "KERNEL_CRASH")
        os.remove(self.paths.restart_hold)
        # One that is only off can be started and judges it itself.
        self.assertEqual(self.updater._closed(False, False)[0], "KERNEL_CRASH")
        self.assertFalse(os.path.lexists(self.paths.restart_hold))

    # The host was cut off between the hold it wrote and the note of the update.
    def test_a_hold_left_over_goes_while_the_os_is_halted(self):
        self.updater._write_hold()
        self.updater = self.host()
        self.settle_base()
        self.rounds(lambda: not os.path.lexists(self.paths.hold))


class RollbackTest(BaseBase):
    def test_back_to_the_system_before(self):
        self.refused(lambda: self.updater.rollback_base(confirm=True), "NO_PREVIOUS")
        self.in_b1()
        self.refused(self.updater.rollback_base, "BASE_CONFIRM_NEEDED")
        self.updater.rollback_base(confirm=True)
        self.updater.join()
        self.assertEqual(self.updater.status()["base"]["restart"]["system"], "before")
        self.assertFalse(self.updater.status()["base_trial_hold"])
        self.restart()
        self.assertTrue(self.held())
        last = self.settle_base()
        self.assertEqual((last["result"], last["revision"]), ("installed", "installer"))
        shown = self.base_shown()
        self.assertEqual((shown["running"]["revision"], shown["installed_at"]), ("installer", None))
        self.assertFalse(self.held())
        self.assertEqual(self.events, [])
        self.base_package()
        self.updater.check(fetch=True)
        self.assertEqual(self.base_shown()["available"]["blocked"]["reason"], "ROLLED_BACK_BY_HAND")

    # deselect brings over what the owner closed, and refuses where that fails.
    def test_no_way_back_that_opens_what_was_closed(self):
        self.in_b1()
        self.tron.refuse["base_deselect"] = "OWN_MISSING"
        self.updater.rollback_base(confirm=True)
        self.assertEqual(self.updater.join()["reason"], "BASE_WRITE_FAILED")
        self.assertEqual((self.tron.reboots, self.tron.kept), (1, B1))
        self.assertFalse(self.held())

    def test_not_while_something_installed_needs_the_newer_one(self):
        self.in_b1()
        self.write(os.path.join(self.paths.os.of(A), "bundle.json"),
                   json.dumps({"api": compat.KERNEL_API, "base": 13}))
        self.refused(lambda: self.updater.rollback_base(confirm=True), "BASE_STILL_NEEDED", component="os")
        self.os_api(compat.KERNEL_API)
        self.tron.boot, self.tron.running = VENDOR, K12
        self.tron.selection = {"release": K12, "left": 3, "confirmed": True}
        self.write(self.paths.osrelease, K12 + "\n")
        self.updater = self.host()
        self.refused(lambda: self.updater.rollback_base(confirm=True), "BASE_STILL_NEEDED", component="kernel")
        there = os.path.join(os.path.dirname(self.paths.systems[1]), base_update.KERNEL_WRITE)
        self.write(there, "")
        os.chmod(there, 0o755)
        self.updater.rollback_base(confirm=True)
        self.updater.join()
        self.assertEqual(self.tron.kept, None)


class StartTest(BaseBase):
    def test_a_healthy_start_gives_a_confirmed_system_its_starts_back(self):
        self.in_b1()
        self.restart()
        self.assertEqual(self.tron.select, [(B1, TRIES - 1, "kept")])
        self.rounds(lambda: self.tron.select == [(B1, TRIES, "kept")])
        self.assertFalse(self.held())

    def test_the_starts_come_back_also_where_the_os_does_not_run(self):
        self.in_b1()
        for _ in range(TRIES + 1):
            self.restart(os_runs=False)
            self.assertEqual(self.tron.system, B1)
            self.rounds(lambda: self.tron.select == [(B1, TRIES, "kept")])
        self.assertIsNone(self.base_shown()["fallback"])

    def test_confirming_again_blocks_nothing_but_another_update(self):
        self.in_b1()
        self.restart()
        self.base_package(B2, serial=300)
        self.updater.check(fetch=True)
        real, seen = self.tron._base_confirm, []

        def slow(name):
            other = threading.Thread(target=lambda: seen.append(self.updater.status()["phase"]))
            other.start()
            other.join(2)
            try:
                self.updater.start_base(confirm=True)
            except Refused as why:
                seen.append(why.reason)
            return real(name)
        with mock.patch.object(self.tron, "_base_confirm", slow):
            self.rounds(lambda: self.tron.select == [(B1, TRIES, "kept")])
        self.assertEqual(seen, ["idle", "BUSY"])
        self.rounds(lambda: not self.updater.busy())

    def test_an_update_waits_until_the_rest_of_the_last_one_is_gone(self):
        self.in_b1()
        self.restart()
        gone, real = threading.Event(), self.tron._base_cleanup

        def slow():
            gone.wait(5)
            return real()
        with mock.patch.object(self.tron, "_base_cleanup", slow):
            self.updater.base_due()
            self.base_package(B2, serial=300)
            self.updater.check(fetch=True)
            self.updater.start_base(confirm=True)
            time.sleep(0.1)
            self.assertNotIn("base_stage", self.tron.calls[-3:])
            gone.set()
            self.updater.join()
        self.assertEqual(self.tron.select[0], (B2, 1, "trial"))

    def test_a_confirmed_system_that_used_up_its_starts_is_told(self):
        self.in_b1()
        self.tron.select = [(B1, 0, "kept")]
        self.restart()
        self.settle_base()
        self.assertEqual([(e["type"], e["revision"]) for e in self.events], [("BASE_FELL_BACK", B1)])
        self.assertEqual(self.base_shown()["fallback"]["reason"], "COUNT_EXHAUSTED")

    def test_a_system_chosen_by_hand_is_judged_too(self):
        self.tron.systems[B3] = {"base": 12, "serial": 300}
        self.tron.trial, self.tron.select = B3, [(B3, 1, "trial")]
        self.restart(os_runs=False)
        # Taken up by mowbite-update recover: MowBite OS starts held.
        self.assertTrue(self.held())
        self.assertEqual(files.read_json(self.paths.base_pending)["revision"], B3)
        self.fake.start()
        self.settle_base()
        self.rounds(lambda: self.tron.kept == B3)
        self.rounds(lambda: not self.updater.busy())
        self.assertFalse(self.held())


    def test_recover_runs_before_the_os_while_an_update_waits(self):
        pending = self.paths.base_pending[len(self.paths.prefix):]
        with open(real.RECOVER) as f:
            self.assertIn(f"ConditionPathExists=|{pending}\n", f.read())


class CarryTest(BaseBase):
    def test_at_every_start_and_after_every_change(self):
        self.in_b1()
        self.restart()
        done = self.tron.carried
        self.rounds(lambda: self.tron.carried == done + 1)
        self.updater.base_changed()
        self.rounds(lambda: self.tron.carried == done + 2)
        for _ in range(5):
            self.updater.base_due()
        self.assertEqual(self.tron.carried, done + 2)

    def test_again_until_it_worked(self):
        self.in_b1()
        with mock.patch.object(base_update, "CARRY_AGAIN", 0.05):
            self.tron.refuse["base_carry"] = "OWN_MISSING"
            self.updater.base_changed()
            tries = self.tron.calls.count("base_carry")
            self.rounds(lambda: self.tron.calls.count("base_carry") >= tries + 2)
            done = self.tron.carried
            del self.tron.refuse["base_carry"]
            self.rounds(lambda: self.tron.carried == done + 1)

    def test_a_system_on_trial_brings_over_only_what_the_owner_changes(self):
        self.install_base()
        self.tron.refuse["base_confirm"] = "FAILED"
        self.tron.reboot_code = 1
        self.restart()
        self.settle_base()
        self.assertEqual(self.tron.carried, 0)
        self.updater.base_changed()
        self.rounds(lambda: self.tron.carried == 1)

    def test_a_change_after_the_choice_is_in_the_new_system_before_it_starts(self):
        class Changed(FakeBase):
            def _base_choose(tron, name):
                self.updater.base_changed()
                return super()._base_choose(name)
        self.tron.__class__ = Changed
        self.install_base()
        self.assertEqual((self.tron.reboots, self.tron.carried), (1, 1))
        self.assertLess(self.tron.calls.index("base_choose"), self.tron.calls.index("base_carry"))
        self.setUp()
        self.tron.__class__ = Changed
        self.tron.refuse["base_carry"] = "OWN_MISSING"
        self.assertEqual(self.install_base()["reason"], "INTERNAL")
        self.assertEqual((self.tron.reboots, self.tron.select), (0, []))
        self.assertFalse(self.held())

    def test_nothing_without_a_second_system(self):
        os.rmdir(self.paths.systems[0])
        self.updater = self.host()
        self.updater.base_changed()
        for _ in range(3):
            self.updater.base_due()
        self.assertEqual([c for c in self.tron.calls if c.startswith("base_")], [])

    def test_ssh_tells_every_try_also_one_that_failed(self):
        told = []
        self.write(self.paths.sshd_mowbite, "")
        self.write(self.paths.shadow, "root:$6$x:1::::::\n")
        code = [0]
        box = ssh.Ssh(self.paths, lambda argv, **_: (code[0], "enabled", "no"), on_change=lambda: told.append(1))
        box.set({"enabled": True, "password": "long enough"})
        box.turn_off()
        code[0] = 1
        for call in (lambda: box.set({"enabled": False}), lambda: box.turn_off(sure=True)):
            with self.assertRaises(Refused):
                call()
        self.assertEqual(len(told), 4)



class RealBase(FakeBase):
    """base_write.py on the folders root of a mower, and what base_init.sh does at a start."""

    # Without the GB that stays free on a mower.
    RUN = ("import importlib.util, sys; spec = importlib.util.spec_from_file_location('base_write', sys.argv[1]); "
           "bw = importlib.util.module_from_spec(spec); spec.loader.exec_module(bw); bw.SPARE = 0; "
           "sys.exit(bw.main(sys.argv[2:]))")

    def __init__(self, root):
        super().__init__()
        self.root = root
        self.runs()

    def tree(self, *parts):
        return os.path.join(self.root, *(("systems", self.system) if self.system else ()), *parts)

    def runs(self):
        at = f"/systems/{self.system}" if self.system else "/"
        real.write(self.tree(), {"proc/self/mountinfo": f"1 1 179:6 {at} / rw - ext4 /dev/mmcblk0p6 rw\n"})

    def __call__(self, argv, timeout=30, **how):
        if argv[0] != sys.executable:
            return FakeTron.__call__(self, argv, timeout, **how)
        self.calls.append("base_" + argv[3])
        return command.run([sys.executable, "-I", "-B", "-c", self.RUN, os.path.join(real.PROGRAMS, "base_write.py"),
                            *argv[3:]], timeout=60, env={**os.environ, "BASE_WRITE_ROOT": self.tree()}, **how)

    def selected(self):
        path = os.path.join(self.root, "systems/select")
        return [line.split() for line in real.read(path).splitlines()] if os.path.exists(path) else []

    def restart(self):
        FakeTron.restart(self)
        rows, self.system = self.selected(), None
        for row in rows:
            if int(row[1]) > 0:
                self.system, row[1] = row[0], str(int(row[1]) - 1)
                break
        if self.system:
            real.write(self.root, {"systems/select": "".join(" ".join(row) + "\n" for row in rows)})
            if not os.path.islink(self.tree(".partition")):
                os.rmdir(self.tree(".partition"))
                os.symlink(self.root, self.tree(".partition"))
        self.runs()


class RealWriterTest(BaseBase):
    """The same ways with base_write.py in place of its stand-in."""

    def setUp(self):
        super().setUp()
        self.mower = os.path.join(self.root, "mower")
        self.signers = {"etc/mowbite/allowed_signers": f'mowbite namespaces="mowbite-host" {self.public()} test\n'}
        real.write(self.mower, {**real.OLD_FILES, **self.signers})
        os.makedirs(os.path.join(self.mower, "usr/sbin"))
        os.symlink("../lib/systemd/systemd", os.path.join(self.mower, "usr/sbin/init"))
        self.write(os.path.join(self.paths.host_seed, "bundle.json"),
                   json.dumps({"format": 2, "component": "host", "revision": "5eed", "serial": 5000}))
        boot, running = self.tron.boot, self.tron.running
        self.tron = RealBase(self.mower)
        self.tron.boot, self.tron.running = boot, running
        self.updater = self.host()

    def real_package(self, serial=2000):
        folder = os.path.join(self.root, f"build-{serial}")
        real.write(os.path.join(folder, "tree"), {**real.NEW_FILES, **self.signers, "usr/lib/mowbite-host/bundle.json":
                                                  json.dumps({"serial": serial})})
        with tarfile.open(os.path.join(folder, "all.tar"), "w", format=tarfile.PAX_FORMAT) as tar:
            tar.add(os.path.join(folder, "tree"), ".")
        done = subprocess.run([sys.executable, "-I", real.MAKE, os.path.join(folder, "all.tar"), folder, "900"],
                              capture_output=True, text=True, check=True)
        path = shutil.move(done.stdout.split(":")[0], self.paths.inbox)
        support.sign(path, self.key, "mowbite-base")
        return os.path.basename(path)[len("mowbite-base-"):-len(".tar")]

    def install_real(self, serial=2000):
        revision = self.real_package(serial)
        self.updater.check(fetch=True)
        self.assertEqual(self.base_shown()["available"]["revision"], revision)
        self.updater.start_base(confirm=True)
        self.updater.join()
        self.assertEqual(self.tron.selected()[0], [revision, "1", "trial"])
        return revision

    def test_installed_confirmed_and_back_again(self):
        self.updater.check(fetch=True)
        shown = self.base_shown()
        self.assertEqual((shown["running"]["revision"], shown["running"]["version"], shown["previous"]),
                         (base.INSTALLER, "1", None))
        revision = self.install_real()
        self.assertTrue(self.updater.status()["base_trial_hold"])
        self.restart()
        self.assertEqual(self.tron.system, revision)
        last = self.settle_base()
        self.assertEqual((last["result"], last["revision"]), ("installed", revision))
        self.assertEqual(self.tron.selected(), [[revision, str(real.bw.TRIES), "kept"]])
        shown = self.base_shown()
        self.assertEqual((shown["running"], shown["previous"]["revision"]),
                         ({"revision": revision, "date": 2000, "version": "2"}, base.INSTALLER))
        self.assertFalse(self.updater.status()["base_trial_hold"])
        # What the owner closes in the new system is closed in the one before as well.
        shadow = real.read(self.tron.tree("etc/shadow"))
        real.write(self.tron.tree(), {"etc/shadow": shadow.replace("$6$old$hash", "$6$new$hash"),
                                      "etc/hostname": "tron-8\n"})
        self.updater.base_changed()
        self.rounds(lambda: "$6$new$hash" in real.read(self.mower, "etc/shadow"))
        self.rounds(lambda: real.read(self.mower, "etc/hostname") == "tron-8\n")
        # Back by hand.
        self.updater.rollback_base(confirm=True)
        self.updater.join()
        self.restart()
        self.assertIsNone(self.tron.system)
        self.assertEqual(self.settle_base()["result"], "installed")
        self.assertEqual(self.base_shown()["running"]["revision"], base.INSTALLER)
        self.assertFalse(self.held() or self.updater.busy())

    def test_one_that_is_not_healthy_goes_back_and_is_told(self):
        revision = self.install_real()
        self.restart(os_runs=False)
        self.write(self.paths.uptime, f"{base.TIMES['check_s'] + 1}.00 50.00\n")
        self.settle_base()
        self.assertEqual([row for row in self.tron.selected() if int(row[1])], [])
        self.restart()
        self.assertIsNone(self.tron.system)
        last = self.settle_base()
        self.assertEqual((last["result"], last["reason"], last["revision"]),
                         ("rolled_back", "BASE_FELL_BACK", revision))
        self.assertFalse(self.held())

    def test_one_that_hung_is_told_by_the_writer(self):
        revision = self.install_real()
        # Its one start never reached the host; the battery came off.
        self.tron.restart()
        self.assertEqual(self.tron.system, revision)
        self.restart()
        self.assertIsNone(self.tron.system)
        self.assertEqual(self.settle_base()["reason"], "BASE_FELL_BACK")

    def test_a_next_one_that_is_refused_leaves_the_confirmed_one(self):
        first = self.install_real()
        self.restart()
        self.settle_base()
        self.rounds(lambda: not os.path.exists(os.path.join(self.mower, "systems/stage")))
        # The new system has the number of the user of MowBite OS for another one.
        with mock.patch.dict(real.NEW_FILES, {"etc/passwd": real.NEW_FILES["etc/passwd"]
                                              + "other:x:989:989::/:/bin/false\n"}):
            self.real_package(3000)
        self.updater.check(fetch=True)
        self.updater.start_base(confirm=True)
        last = self.updater.join()
        self.assertEqual((last["result"], last["reason"]), ("failed", "BASE_WRITE_FAILED"))
        self.assertEqual(self.tron.selected(), [[first, str(real.bw.TRIES), "kept"]])
        self.restart()
        self.assertEqual((self.tron.system, self.base_shown()["running"]["revision"]), (first, first))

    def test_what_was_cut_off_while_it_was_unpacked_goes_at_the_next_start(self):
        self.install_real()
        self.restart()
        self.settle_base()
        for name in ("0" * 12 + ".part", "stage"):
            real.write(self.mower, {f"systems/{name}/x": "x"})
        self.restart()
        self.rounds(lambda: not [x for x in os.listdir(os.path.join(self.mower, "systems"))
                                 if x == "stage" or x.endswith(".part")])

    def test_the_next_one_from_a_confirmed_one(self):
        first = self.install_real()
        self.restart()
        self.settle_base()
        second = self.install_real(3000)
        self.assertEqual(self.tron.selected(), [[second, "1", "trial"], [first, str(real.bw.TRIES), "kept"]])
        self.restart()
        self.assertEqual((self.settle_base()["result"], self.tron.system), ("installed", second))
        self.assertEqual(self.base_shown()["running"]["revision"], second)
        self.assertNotIn(first, os.listdir(os.path.join(self.mower, "systems")))


if __name__ == "__main__":
    unittest.main()
