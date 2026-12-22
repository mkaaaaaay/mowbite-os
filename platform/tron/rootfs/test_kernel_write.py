#!/usr/bin/env python3
"""files/usr/lib/mowbite/kernel-write, the writer of recovery and the starter for a kernel update from the app, on
files that stand in for the flash.
  python3 -I platform/tron/rootfs/test_kernel_write.py
"""
import contextlib
import fcntl
import hashlib
import importlib.machinery
import importlib.util
import io
import json
import os
import shutil
import subprocess
import sys
import tarfile
import tempfile
import threading
import time
import unittest
from unittest import mock

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
TOOL = os.path.join(HERE, "files/usr/lib/mowbite/kernel-write")
CRASH = os.path.join(HERE, "files/usr/lib/mowbite/crash")
UNITS = os.path.join(HERE, "files/etc/systemd/system")
_loader = importlib.machinery.SourceFileLoader("kernel_write", TOOL)
_spec = importlib.util.spec_from_loader("kernel_write", _loader)
kw = importlib.util.module_from_spec(_spec)
_loader.exec_module(kw)

LAYOUT = {"uboot": ("mmcblk0p1", 16384, 64), "boot": ("mmcblk0p3", 32768, 4096),
          "recovery": ("mmcblk0p4", 557056, 4096)}
# OLD is the fixed kernel in boot, NEW the one from the app.
OLD, NEW, NEWER = "6.12.69-11-mowbite", "6.12.69-12-mowbite", "6.12.69-13-mowbite"
VENDOR_DTB = b"vendor board device tree " * 40


def fdt(tree):
    """A flattened device tree of nested dicts; values are bytes, str (with its end zero) or int (u32)."""
    struct, strings, names = bytearray(), bytearray(), {}

    def u32(v):
        return v.to_bytes(4, "big")

    def node(name, body):
        struct.extend(u32(1) + name.encode() + b"\0")
        struct.extend(b"\0" * (-len(struct) % 4))
        for key, value in body.items():
            if isinstance(value, dict):
                continue
            data = value.encode() + b"\0" if isinstance(value, str) else u32(value) if isinstance(value, int) else value
            if key not in names:
                names[key] = len(strings)
                strings.extend(key.encode() + b"\0")
            struct.extend(u32(3) + u32(len(data)) + u32(names[key]) + data)
            struct.extend(b"\0" * (-len(struct) % 4))
        for key, value in body.items():
            if isinstance(value, dict):
                node(key, value)
        struct.extend(u32(2))

    node("", tree)
    struct.extend(u32(9))
    off_struct = 40 + 16
    off_strings = off_struct + len(struct)
    total = off_strings + len(strings)
    head = b"".join(u32(v) for v in (0xD00DFEED, total, off_struct, off_strings, 40, 17, 16, 0, len(strings),
                                      len(struct)))
    return head + b"\0" * 16 + bytes(struct) + bytes(strings)


def fit(release, dtb, external, filler=0):
    """A FIT like the vendor's (data inside) or like build.sh makes it (mkimage -E -p 0x800)."""
    kernel = b"\0" * 64 + f"Linux version {release} (builder) #1 SMP".encode() + bytes([7]) * filler
    images = {"fdt": {"type": "flat_dt"}, "kernel": {"type": "kernel", "compression": "none"}}
    conf = {"configurations": {"default": "conf", "conf": {"kernel": "kernel", "fdt": "fdt"}}}
    if not external:
        images["fdt"]["data"], images["kernel"]["data"] = dtb, kernel
        return fdt({"description": "vendor", "images": images, **conf})
    at = 0x800
    for name, data in (("fdt", dtb), ("kernel", kernel)):
        images[name]["data-size"], images[name]["data-position"] = len(data), at
        at = (at + len(data) + 0x1FF) & ~0x1FF
    blob = bytearray(fdt({"description": "mowbite", "images": images, **conf}))
    for name, data in (("fdt", dtb), ("kernel", kernel)):
        pos = images[name]["data-position"]
        blob.extend(b"\0" * (pos - len(blob)))
        blob[pos:pos + len(data)] = data
    return bytes(blob)


def modules_tar(release, extra=(), dep=True):
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode="w", format=tarfile.USTAR_FORMAT) as t:
        for name in ("lib", "lib/modules", f"lib/modules/{release}", f"lib/modules/{release}/kernel"):
            info = tarfile.TarInfo(name)
            info.type, info.mode = tarfile.DIRTYPE, 0o755
            t.addfile(info)
        files = [(f"lib/modules/{release}/kernel/a.ko", b"module")]
        files += [(f"lib/modules/{release}/modules.dep", b"kernel/a.ko:\n")] if dep else []
        for name, data in (*files, *extra):
            info = tarfile.TarInfo(name)
            info.size, info.mode = len(data), 0o644
            t.addfile(info, io.BytesIO(data))
    return buf.getvalue()


def sha(data):
    return hashlib.sha256(data).hexdigest()


def load(path):
    with open(path) as f:
        return json.load(f)


def put(path, data, at=0):
    with open(path, "r+b") as f:
        f.seek(at)
        f.write(data)


def read(path, length=None):
    with open(path, "rb") as f:
        return f.read() if length is None else f.read(length)


class KernelWrite(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        r = self.root = self.tmp.name
        self.addCleanup(self.tmp.cleanup)
        kw.ROOT, kw.LAYOUT = r, LAYOUT
        for d in ("dev/disk/by-partlabel", f"usr/lib/modules/{OLD}/kernel", "userdata/mowbite", "proc/sys/kernel"):
            os.makedirs(os.path.join(r, d))
        with open(self.dev("mmcblk0"), "wb") as f:
            f.write(bytes(range(256)) * (kw.BOOT_AREA * 2))
        self.uboot = b"U-Boot of this Tron".ljust(64 * 512, b"\xaa")
        self.vendor = fit("5.10.209", VENDOR_DTB, external=False).ljust(4096 * 512, b"\x55")
        self.boot = fit(OLD, b"own tree", external=True, filler=3000).ljust(4096 * 512, b"\x33")
        for name, (dev, first, count) in LAYOUT.items():
            with open(self.dev(dev), "wb") as f:
                f.write({"uboot": self.uboot, "boot": self.boot, "recovery": self.vendor}[name])
            os.symlink(f"../../{dev}", os.path.join(r, "dev/disk/by-partlabel", name))
            os.makedirs(os.path.join(r, "sys/class/block", dev))
            for field, value in (("start", first), ("size", count)):
                with open(os.path.join(r, "sys/class/block", dev, field), "w") as f:
                    f.write(f"{value}\n")
        with open(os.path.join(r, f"usr/lib/modules/{OLD}/modules.dep"), "w") as f:
            f.write("kernel/old.ko:\n")
        self.run_kernel(OLD)
        self.itb = fit(NEW, b"own tree", external=True, filler=500)
        self.package = os.path.join(r, "package")
        self.write_package()

    def dev(self, name):
        return os.path.join(self.root, "dev", name)

    def path(self, *parts):
        return os.path.join(self.root, *parts)

    def run_kernel(self, release):
        with open(self.path("proc/sys/kernel/osrelease"), "w") as f:
            f.write(release + "\n")

    def write_package(self, itb=None, modules=None, change=None, folder=None, release=NEW):
        folder = folder or self.package
        shutil.rmtree(folder, ignore_errors=True)
        os.makedirs(folder)
        itb = self.itb if itb is None else itb
        modules = modules_tar(release) if modules is None else modules
        meta = {"schema": 1, "platform": "tron", "release": release, "inputs": "1" * 64,
                "boot_itb": {"size": len(itb), "sha256": sha(itb)},
                "modules_tar": {"size": len(modules), "sha256": sha(modules)},
                "approved": {"uboot": [sha(self.uboot)], "fdt": [sha(VENDOR_DTB)]}}
        if change:
            change(meta)
        for name, data in (("kernel.json", json.dumps(meta).encode()), ("boot.itb", itb), ("modules.tar", modules)):
            with open(os.path.join(folder, name), "wb") as f:
                f.write(data)

    def call(self, *argv):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            rc = kw.main(list(argv))
        return rc, json.loads(out.getvalue())

    def ok(self, *argv):
        rc, out = self.call(*argv)
        self.assertEqual(rc, 0, out)
        return out

    def refused(self, code, *argv):
        rc, out = self.call(*argv)
        self.assertEqual((rc, out.get("error")), (1, code), out)
        return out

    def flash(self):
        return {n: sha(read(self.dev(n))) for n in ("mmcblk0", "mmcblk0p1", "mmcblk0p3", "mmcblk0p4")}

    def image(self, itb=None):
        itb = self.itb if itb is None else itb
        return itb.ljust(-(-len(itb) // 512) * 512, b"\0")

    def selection(self):
        path = self.path("userdata/mowbite/kernel-write/select.json")
        return load(path) if os.path.exists(path) else None

    def select(self, **change):
        sel = self.selection()
        sel.update(change)
        with open(self.path("userdata/mowbite/kernel-write/select.json"), "w") as f:
            json.dump(sel, f)

    def state(self, **change):
        path = self.path("userdata/mowbite/kernel-write/state.json")
        st = load(path)
        st.update(change)
        with open(path, "w") as f:
            json.dump(st, f)

    def start(self):
        """kernel-write start; the decision, the reason and whether it restarted into recovery."""
        restart = self.path("run/mowbite/kernel-write.restart")
        if os.path.exists(restart):
            os.unlink(restart)
        out = self.ok("start")
        return out["decision"], out["reason"], os.path.exists(restart)

    def deadline(self):
        """kernel-write deadline; whether it restarted, the reason, and the restart it asked for."""
        restart = self.path("run/mowbite/kernel-write.restart")
        if os.path.exists(restart):
            os.unlink(restart)
        out = self.ok("deadline")
        asked = read(restart).decode().strip() if os.path.exists(restart) else None
        return out["restart"], out["reason"], asked

    def fallback(self):
        path = self.path("userdata/mowbite/kernel-write/fallback.json")
        return load(path) if os.path.exists(path) else None

    def modules(self):
        return sorted(os.listdir(self.path("usr/lib/modules")))

    def panic(self, reason):
        """The console record systemd-pstore brings into the start after a panic."""
        os.makedirs(self.path("var/lib/systemd/pstore"), exist_ok=True)
        with open(self.path("var/lib/systemd/pstore/console-ramoops-0"), "w") as f:
            f.write(f"[   10.00] Kernel panic - not syncing: {reason}\n")

    def boots(self, release):
        """A start of this kernel up to the starter: an empty /run, mowbite-crash, then kernel-write start."""
        shutil.rmtree(self.path("run"), ignore_errors=True)
        self.run_kernel(release)
        subprocess.run(["sh", CRASH], env=dict(os.environ, CRASH_ROOT=self.root), check=True, capture_output=True,
                       timeout=20)
        return self.start()

    def crash(self):
        """The crash record MowBite OS finds in this start, without its time."""
        path = self.path("run/mowbite/crash")
        return read(path).decode().split(" ", 1)[-1].strip() if os.path.exists(path) else None

    def kept_crash(self, text=None):
        path = self.path("userdata/mowbite/kernel-write/crash")
        if text is not None:
            with open(path, "w") as f:
                f.write(text)
        return read(path).decode() if os.path.exists(path) else None

    def assert_untouched(self, before):
        self.assertEqual(self.flash(), before)
        self.assertFalse(os.path.exists(self.path("userdata/mowbite/kernel-write/state.json")))
        self.assertIsNone(self.selection())
        self.assertEqual(self.modules(), [OLD])

    def installed(self):
        """NEW staged, written to recovery, started once and confirmed under it."""
        self.ok("stage", self.package)
        self.ok("recovery")
        self.assertEqual(self.start(), ("recovery", None, True))
        self.run_kernel(NEW)
        self.ok("confirm")

    # --- the whole way --------------------------------------------------------------------------------------------

    def test_update_goes_through_and_boot_is_never_written(self):
        before = self.flash()
        out = self.ok("stage", self.package)
        self.assertEqual(out["state"]["recovery"], "old")
        self.assertEqual(self.modules(), [OLD, NEW])
        self.ok("recovery")
        self.assertEqual(read(self.dev("mmcblk0p4"), len(self.image())), self.image())
        self.assertEqual(self.selection(), {"release": NEW, "length": len(self.image()), "sha256": sha(self.image()),
                                            "left": 1, "confirmed": False})
        self.assertEqual(load(self.path("userdata/mowbite/kernel-write/identity.json")),
                         {"fdt_sha256": sha(VENDOR_DTB)})
        self.assertEqual(self.start(), ("recovery", None, True))
        self.assertEqual(self.selection()["left"], 0)
        self.run_kernel(NEW)
        self.assertEqual(self.start(), ("selected", None, False))
        out = self.ok("confirm")
        self.assertEqual(out["selection"], {"release": NEW, "left": kw.TRIES, "confirmed": True})
        self.ok("cleanup")
        self.assertEqual(self.modules(), [OLD, NEW])
        self.assertEqual(sorted(os.listdir(self.path("userdata/mowbite/kernel-write"))),
                         ["identity.json", "select.json"])
        after = self.flash()
        self.assertEqual({k: v for k, v in after.items() if k != "mmcblk0p4"},
                         {k: v for k, v in before.items() if k != "mmcblk0p4"})
        out = self.ok("status")
        self.assertEqual((out["state"], out["running"], out["start"]["decision"]), (None, NEW, "selected"))

    def test_the_selected_kernel_on_trial_is_marked_for_the_held_start(self):
        mark = self.path("run/mowbite/kernel-trial")
        self.ok("stage", self.package)
        self.ok("recovery")
        self.start()
        self.assertFalse(os.path.exists(mark))  # under the boot kernel, on its way to recovery
        self.run_kernel(NEW)
        self.start()
        self.assertEqual(load(mark), {"release": NEW})
        self.refused("ORDER", "cleanup")
        self.assertTrue(os.path.exists(mark))
        self.ok("confirm")
        self.assertFalse(os.path.exists(mark))
        self.start()
        self.assertFalse(os.path.exists(mark))
        # Deselected after it passed, also with the starter run again: it stays a kernel that passed.
        self.ok("deselect")
        self.assertFalse(os.path.exists(mark))
        self.start()
        self.assertFalse(os.path.exists(mark))
        self.run_kernel(OLD)
        self.start()
        self.assertFalse(os.path.exists(mark))

    def test_every_kernel_but_boots_is_marked_unless_a_selection_confirms_it(self):
        def no_boot():
            put(self.dev("mmcblk0p3"), bytes(64))

        def damaged():
            with open(self.path("userdata/mowbite/kernel-write/select.json"), "w") as f:
                f.write("[")

        for name, runs, change, marked in (
                ("confirmed", NEW, lambda: None, False),
                ("not confirmed", NEW, lambda: self.select(confirmed=False), True),
                ("damaged selection", NEW, damaged, True),
                ("fields of a selection missing", NEW, lambda: self.select(left="1"), True),
                ("another kernel selected", NEWER, lambda: None, True),
                ("no selection: a trial of the installer", NEW, lambda: self.ok("deselect"), False),
                ("boot's kernel, damaged selection", OLD, damaged, False),
                ("boot's kernel, another selected", OLD, lambda: self.select(left=0), False),
                ("boot's kernel, selected itself", OLD, lambda: self.select(release=OLD, confirmed=False), False),
                ("boot not to be read, not confirmed", NEW, lambda: (self.select(confirmed=False), no_boot()), True),
                ("boot not to be read, damaged selection", NEW, lambda: (damaged(), no_boot()), True),
                ("boot not to be read, another selected", OLD, no_boot, False),
                ("boot not to be read, confirmed", NEW, no_boot, False)):
            with self.subTest(name):
                self.setUp()
                self.installed()
                change()
                self.run_kernel(runs)
                self.start()
                mark = self.path("run/mowbite/kernel-trial")
                self.assertEqual(load(mark) if os.path.exists(mark) else None, {"release": runs} if marked else None)

    def test_a_selection_that_cannot_be_read_counts_as_damaged(self):
        self.installed()
        with mock.patch.object(kw, "load_select", side_effect=OSError(5, "Input/output error")):
            self.assertEqual(self.start(), ("boot", "IO", False))
            self.assertEqual(load(self.path("run/mowbite/kernel-trial")), {"release": NEW})
            self.run_kernel(OLD)
            self.assertEqual(self.start(), ("boot", "IO", False))
        self.assertFalse(os.path.exists(self.path("run/mowbite/kernel-trial")))

    def test_a_new_kernel_has_one_start(self):
        self.ok("stage", self.package)
        self.ok("recovery")
        self.assertEqual(self.start(), ("recovery", None, True))
        # It did not come up: a hang and the battery off, or a panic, bring the boot kernel back.
        self.assertEqual(self.start(), ("boot", "COUNT_EXHAUSTED", False))
        self.assertEqual(self.start(), ("boot", "COUNT_EXHAUSTED", False))
        self.refused("NOT_SELECTED", "confirm")
        self.ok("cleanup")
        self.assertIsNone(self.selection())
        self.assertEqual(self.modules(), [OLD])
        self.assertEqual(self.start(), ("boot", "NO_SELECTION", False))

    def test_a_confirmed_kernel_falls_back_after_its_tries(self):
        self.installed()
        self.ok("cleanup")
        self.run_kernel(OLD)
        for left in range(kw.TRIES - 1, -1, -1):
            self.assertEqual(self.start(), ("recovery", None, True))
            self.assertEqual(self.selection()["left"], left)
        self.assertEqual(self.start(), ("boot", "COUNT_EXHAUSTED", False))
        # A start that comes up again counts in full.
        self.select(left=1)
        self.assertEqual(self.start(), ("recovery", None, True))
        self.run_kernel(NEW)
        self.ok("confirm")
        self.assertEqual(self.selection()["left"], kw.TRIES)

    def test_the_count_goes_down_and_the_decision_is_out_before_the_restart(self):
        self.ok("stage", self.package)
        self.ok("recovery")
        seen = []
        # The restart ends the process: what is not printed by then never reaches the journal.
        with mock.patch.object(kw, "restart", lambda into: seen.append(
                (into, self.selection()["left"], json.loads(sys.stdout.getvalue())["decision"]))):
            self.ok("start")
        self.assertEqual(seen, [("recovery", 0, "recovery")])

    def test_status_names_the_boot_kernel_and_the_vendor_exit(self):
        out = self.ok("status")
        self.assertEqual((out["boot"], out["vendor_exit"]), (OLD, True))
        self.ok("stage", self.package)
        self.ok("recovery")
        out = self.ok("status")
        self.assertEqual((out["boot"], out["vendor_exit"]), (OLD, False))
        put(self.dev("mmcblk0p3"), bytes(64))
        put(self.dev("mmcblk0p4"), bytes(64))
        out = self.ok("status")
        self.assertEqual((out["boot"], out["vendor_exit"]), (None, False))

    def test_a_second_update_from_the_selected_kernel(self):
        self.installed()
        self.ok("cleanup")
        newer = fit(NEWER, b"own tree", external=True, filler=800)
        self.write_package(itb=newer, release=NEWER)
        out = self.ok("stage", self.package)
        self.assertEqual(out["state"]["replaced"], NEW)
        self.ok("recovery")
        self.assertEqual(read(self.dev("mmcblk0p4"), len(self.image(newer))), self.image(newer))
        self.assertEqual((self.selection()["release"], self.selection()["left"]), (NEWER, 1))
        self.run_kernel(OLD)  # the restart after the update starts the boot kernel first
        self.assertEqual(self.start(), ("recovery", None, True))
        self.run_kernel(NEWER)
        self.ok("confirm")
        self.ok("cleanup")
        self.assertEqual(self.modules(), [OLD, NEWER])

    def test_an_older_kernel_goes_the_same_way(self):
        older = "6.12.69-10-mowbite"
        self.itb = fit(older, b"own tree", external=True, filler=700)
        self.write_package(release=older)
        self.ok("stage", self.package)
        self.ok("recovery")
        self.assertEqual(self.start(), ("recovery", None, True))
        self.run_kernel(older)
        self.ok("confirm")
        self.ok("cleanup")
        self.assertEqual(self.modules(), [older, OLD])

    def test_every_step_may_run_again_without_writing_again(self):
        real, writes = kw.os.pwrite, []
        kw.os.pwrite = lambda fd, data, at: writes.append(at) or real(fd, data, at)
        self.addCleanup(setattr, kw.os, "pwrite", real)
        for argv in (("stage", self.package), ("recovery",)):
            self.ok(*argv)
            done = len(writes)
            self.ok(*argv)
            self.assertEqual(len(writes), done, argv)
        self.assertEqual(self.selection()["left"], 1)
        self.start()
        self.ok("recovery")
        self.assertEqual(self.selection()["left"], 0)  # running recovery again gives no start back
        self.run_kernel(NEW)
        self.ok("confirm")
        self.ok("confirm")
        self.ok("cleanup")
        self.ok("cleanup")
        self.ok("deselect")
        self.ok("deselect")

    # --- the starter ----------------------------------------------------------------------------------------------

    def test_the_starter_stays_on_the_boot_kernel_at_any_doubt(self):
        self.ok("stage", self.package)
        self.ok("recovery")
        sel = self.selection()
        cases = {
            "SHA_MISMATCH": lambda: put(self.dev("mmcblk0p4"), b"cut off", 1024),
            "NO_MODULES": lambda: shutil.rmtree(self.path(f"usr/lib/modules/{NEW}")),
            "SELECTION_DAMAGED": lambda: put(self.path("userdata/mowbite/kernel-write/select.json"), b"["),
            "NOT_BOOT_KERNEL": lambda: self.run_kernel("5.10.209"),
            "DEVICE": lambda: os.truncate(self.path("sys/class/block/mmcblk0p4/start"), 1),
            "SELECTION_DAMAGED ": lambda: self.select(left=kw.TRIES + 1),
            "SELECTION_DAMAGED  ": lambda: self.select(confirmed="yes"),
        }
        for code, broken in cases.items():
            with self.subTest(code):
                self.setUp()
                self.ok("stage", self.package)
                self.ok("recovery")
                broken()
                decision, reason, restarted = self.start()
                self.assertEqual((reason, restarted), (code.strip(), False))
                self.assertEqual(decision, "other" if code == "NOT_BOOT_KERNEL" else "boot")
                if not code.startswith("SELECTION_DAMAGED"):
                    self.assertEqual(self.selection(), sel)
        self.setUp()
        self.assertEqual(self.start(), ("boot", "NO_SELECTION", False))

    def test_deselect_keeps_the_boot_kernel(self):
        self.installed()
        self.ok("cleanup")
        self.ok("deselect")
        self.run_kernel(OLD)
        self.assertEqual(self.start(), ("boot", "NO_SELECTION", False))
        self.refused("NOT_SELECTED", "confirm")

    def test_confirm_only_under_the_selected_kernel_from_an_unchanged_recovery(self):
        self.ok("stage", self.package)
        self.ok("recovery")
        self.refused("NOT_SELECTED", "confirm")
        self.start()
        self.run_kernel(NEW)
        put(self.dev("mmcblk0p4"), b"someone else", 2048)
        self.refused("CHANGED", "confirm")
        self.assertEqual(self.selection()["left"], 0)

    def test_a_kernel_that_may_not_be_confirmed_keeps_its_mark(self):
        mark = self.path("run/mowbite/kernel-trial")
        self.ok("stage", self.package)
        self.ok("recovery")
        self.start()
        self.run_kernel(NEW)
        self.start()
        put(self.dev("mmcblk0p4"), b"someone else", 2048)
        self.refused("CHANGED", "confirm")
        self.assertEqual(load(mark), {"release": NEW})
        self.ok("deselect")
        self.refused("NOT_SELECTED", "confirm")
        self.assertEqual(load(mark), {"release": NEW})

    # --- the crash record -----------------------------------------------------------------------------------------

    def test_a_crash_of_the_selected_kernel_is_known_in_its_next_start_only(self):
        self.installed()
        self.panic("one")
        self.assertEqual(self.boots(OLD), ("recovery", None, True))
        self.assertEqual(self.boots(NEW), ("selected", None, False))
        self.assertEqual(self.crash(), "Kernel panic - not syncing: one")
        self.assertGreater(int(read(self.path("run/mowbite/crash")).split()[0]), 0)
        self.assertTrue(os.stat(self.path("run/mowbite/crash")).st_mode & 0o004)  # the OS is not root
        self.assertIsNone(self.kept_crash())
        self.ok("confirm")
        self.boots(OLD)
        self.boots(NEW)
        self.assertIsNone(self.crash())

    def test_a_power_cut_between_the_two_starts_keeps_the_crash(self):
        self.installed()
        self.panic("one")
        for left in range(kw.TRIES - 1, -1, -1):
            self.assertEqual(self.boots(OLD), ("recovery", None, True))
            self.assertEqual(self.selection()["left"], left)
        self.assertEqual(self.boots(NEW), ("selected", None, False))
        self.assertEqual(self.crash(), "Kernel panic - not syncing: one")
        # Cut off as often as it has starts, the boot kernel goes on with it.
        self.select(left=1)
        self.panic("two")
        self.assertEqual(self.boots(OLD), ("recovery", None, True))
        self.assertEqual(self.boots(OLD), ("boot", "COUNT_EXHAUSTED", False))
        self.assertEqual(self.crash(), "Kernel panic - not syncing: two")
        self.assertIsNone(self.kept_crash())
        self.boots(OLD)
        self.assertIsNone(self.crash())

    def test_a_crash_in_between_replaces_the_kept_one(self):
        self.installed()
        self.panic("one")
        self.boots(OLD)
        self.panic("and another")
        self.assertEqual(self.boots(OLD), ("recovery", None, True))
        self.assertIn("and another", self.kept_crash())
        self.boots(NEW)
        self.assertEqual(self.crash(), "Kernel panic - not syncing: and another")
        # Also in the start that goes on: its own record is the newer one.
        self.kept_crash("1 older\n")
        self.panic("newest of all")
        self.boots(NEW)
        self.assertEqual(self.crash(), "Kernel panic - not syncing: newest of all")
        self.assertIsNone(self.kept_crash())

    def test_a_crash_that_cannot_be_kept_keeps_the_boot_kernel(self):
        self.installed()
        before = self.selection()
        real = kw.os.replace

        def full(src, dst):
            if dst == self.path("userdata/mowbite/kernel-write/crash"):
                raise OSError(28, "No space left on device")
            real(src, dst)

        self.panic("one")
        with mock.patch.object(kw.os, "replace", full):
            self.assertEqual(self.boots(OLD), ("boot", "IO", False))
        self.assertEqual(self.selection(), before)
        self.assertEqual(self.crash(), "Kernel panic - not syncing: one")
        # Kept, but the start could not be counted: no copy waits for a later start.
        self.panic("two in a row")
        with mock.patch.object(kw, "write_select", side_effect=OSError(28, "No space left on device")):
            self.assertEqual(self.boots(OLD), ("boot", "IO", False))
        self.assertEqual(self.crash(), "Kernel panic - not syncing: two in a row")
        self.assertIsNone(self.kept_crash())

    def test_a_kept_crash_that_cannot_be_read_still_holds(self):
        self.installed()
        self.kept_crash("1 one\n")
        real = kw.read_record

        def broken(path):
            if path.endswith("/kernel-write/crash"):
                raise OSError(5, "Input/output error")
            return real(path)

        with mock.patch.object(kw, "read_record", broken):
            self.assertEqual(self.boots(NEW), ("selected", None, False))
        self.assertEqual(self.crash(), "")
        self.assertIsNone(self.kept_crash())
        # Damaged text comes back as it is.
        self.kept_crash("")
        put(self.path("userdata/mowbite/kernel-write/crash"), b"1 \xff\x00\xfe")
        self.boots(NEW)
        self.assertEqual(read(self.path("run/mowbite/crash")), b"1 \xff\x00\xfe")

    def test_no_kept_crash_outlives_the_selection(self):
        for argv in (("deselect",), ("recovery",)):
            with self.subTest(argv[0]):
                self.setUp()
                self.installed()
                if argv[0] == "recovery":
                    self.ok("cleanup")
                    self.write_package(itb=fit(NEWER, b"own tree", external=True, filler=800), release=NEWER)
                    self.ok("stage", self.package)
                self.kept_crash("1 one\n")
                self.ok(*argv)
                self.assertIsNone(self.kept_crash())

    # --- the deadline ---------------------------------------------------------------------------------------------

    def test_an_unconfirmed_kernel_goes_back_to_boot_at_the_deadline(self):
        self.ok("stage", self.package)
        self.ok("recovery")
        self.start()
        self.run_kernel(NEW)
        self.select(left=1)  # whatever it has left
        before = int(time.time())
        self.assertEqual(self.deadline(), ("boot", "DEADLINE", "boot"))
        self.assertEqual((self.selection()["left"], self.selection()["confirmed"]), (0, False))
        fb = self.fallback()
        self.assertEqual((fb["reason"], fb["release"]), ("DEADLINE", NEW))
        self.assertGreaterEqual(fb["t"], before)
        self.run_kernel(OLD)
        self.assertEqual(self.start(), ("boot", "COUNT_EXHAUSTED", False))

    def test_a_confirmed_kernel_or_none_stays_at_the_deadline(self):
        self.assertEqual(self.deadline(), (None, "NO_SELECTION", None))
        self.installed()
        self.assertEqual(self.deadline(), (None, "CONFIRMED", None))
        self.assertIsNone(self.fallback())

    def test_the_deadline_never_restarts_the_boot_kernel(self):
        self.ok("stage", self.package)
        self.ok("recovery")
        self.start()
        # After the fall back the boot kernel runs with the selection still there.
        self.assertEqual(self.deadline(), (None, "NOT_SELECTED", None))
        # A selection that names boot's own kernel (stage refuses one) must not restart it either.
        self.select(release=OLD, left=0)
        self.assertEqual(self.deadline(), (None, "BOOT_KERNEL", None))
        # Nor when boot cannot be read: the restart would not get away from the kernel that runs.
        self.select(release=NEW)
        self.run_kernel(NEW)
        put(self.dev("mmcblk0p3"), bytes(64))
        self.refused("DEVICE", "deadline")
        self.assertFalse(os.path.exists(self.path("run/mowbite/kernel-write.restart")))
        self.assertIsNone(self.fallback())
        self.assertEqual(self.selection()["left"], 0)

    def test_the_deadline_waits_for_another_kernel_write(self):
        self.ok("stage", self.package)
        self.ok("recovery")
        self.start()
        self.run_kernel(NEW)
        os.makedirs(self.path("run/mowbite"), exist_ok=True)
        fd = os.open(self.path("run/mowbite/kernel-write.lock"), os.O_RDWR | os.O_CREAT)
        fcntl.flock(fd, fcntl.LOCK_EX)
        threading.Timer(0.5, os.close, (fd,)).start()
        self.assertEqual(self.deadline()[1], "DEADLINE")

    def test_units_of_the_starter_and_the_deadline(self):
        def unit(name):
            with open(os.path.join(UNITS, name)) as f:
                return f.read().splitlines()
        # A restart asked for ends the unit by TERM: that is no failure.
        for name in ("mowbite-kernel-start.service", "mowbite-kernel-deadline.service"):
            self.assertIn("SuccessExitStatus=SIGTERM", unit(name), name)
        # The crash record is there before the restart, and a crash loop that switches off cancels the starter.
        starter = {}
        for line in unit("mowbite-kernel-start.service"):
            key, _, value = line.partition("=")
            starter.setdefault(key, []).extend(value.split())
        self.assertIn("mowbite-crash.service", starter["After"])
        self.assertIn("shutdown.target", starter["Conflicts"])
        self.assertIn("shutdown.target", starter["Before"])
        self.assertIn("ExecStart=/usr/lib/mowbite/kernel-write deadline", unit("mowbite-kernel-deadline.service"))
        self.assertIn("OnBootSec=15min", unit("mowbite-kernel-deadline.timer"))
        # The OS starts held while the kernel runs on trial, also without a kernel update from the host.
        self.assertIn("ConditionPathExists=|" + kw.TRIAL_MARK, unit("mowbite-update-recover.service"))
        self.assertEqual(os.readlink(os.path.join(UNITS, "timers.target.wants/mowbite-kernel-deadline.timer")),
                         "../mowbite-kernel-deadline.timer")

    # --- the order ------------------------------------------------------------------------------------------------

    def test_cleanup_waits_for_the_start_and_the_confirm(self):
        self.ok("stage", self.package)
        self.ok("recovery")
        self.refused("ORDER", "cleanup")  # its start is still to come
        self.start()
        self.run_kernel(NEW)
        self.refused("ORDER", "cleanup")  # runs, not confirmed
        self.ok("deselect")
        self.refused("ORDER", "cleanup")  # deselected but still running
        self.assertEqual(self.modules(), [OLD, NEW])
        self.run_kernel(OLD)
        self.ok("cleanup")
        self.assertEqual(self.modules(), [OLD])

    def test_cleanup_never_takes_the_modules_of_a_kernel_here(self):
        self.installed()
        self.ok("cleanup")
        newer = fit(NEWER, b"own tree", external=True, filler=800)
        self.write_package(itb=newer, release=NEWER)
        self.ok("stage", self.package)
        # Given up before recovery was written: NEW stays selected and keeps its modules.
        self.ok("cleanup")
        self.assertEqual(self.modules(), [OLD, NEW])
        self.assertEqual(self.selection()["release"], NEW)
        kw.remove_modules(OLD, NEW)
        self.assertEqual(self.modules(), [OLD, NEW])

    def test_cleanup_takes_the_modules_of_a_kernel_given_up_after_its_update(self):
        vendor = self.path("usr/lib/modules/5.10.209")
        os.makedirs(vendor)
        # Rolled back: deselected, the boot kernel runs, the update was cleaned up long before.
        self.installed()
        self.ok("cleanup")
        self.ok("deselect")
        self.run_kernel(OLD)
        self.ok("cleanup")
        self.assertEqual(self.modules(), ["5.10.209", OLD])
        # Fallen back: a confirmed kernel used up its starts, the host deselects and cleans up.
        self.ok("stage", self.package)
        self.ok("recovery")
        self.start()
        self.run_kernel(NEW)
        self.ok("confirm")
        self.ok("cleanup")
        self.run_kernel(OLD)
        self.select(left=0)
        self.ok("deselect")
        self.ok("cleanup")
        self.assertEqual(self.modules(), ["5.10.209", OLD])
        self.assertTrue(os.path.isdir(vendor))

    def test_a_second_package_waits_for_the_first(self):
        self.ok("stage", self.package)
        other = self.path("other")
        self.write_package(folder=other, itb=fit(NEW, b"own tree", external=True, filler=900))
        self.refused("BUSY", "stage", other)

    def test_removed_state_stays_removed_after_a_power_cut(self):
        self.installed()
        order = []
        real_unlink, real_sync = os.unlink, kw.sync_dir
        with mock.patch.object(kw.os, "unlink", lambda path, **kw_: (
                order.append(("unlink", os.path.basename(path))), real_unlink(path, **kw_))), \
                mock.patch.object(kw, "sync_dir", lambda path: (order.append(("sync", path)), real_sync(path))):
            self.ok("cleanup")
        at = order.index(("unlink", "state.json"))
        self.assertIn(("sync", self.path("userdata/mowbite/kernel-write")), order[at + 1:])

    def test_a_second_writer_is_refused(self):
        os.makedirs(self.path("run/mowbite"), exist_ok=True)
        fd = os.open(self.path("run/mowbite/kernel-write.lock"), os.O_RDWR | os.O_CREAT)
        fcntl.flock(fd, fcntl.LOCK_EX)
        try:
            self.refused("BUSY", "stage", self.package)
            self.ok("status")
        finally:
            os.close(fd)

    # --- the package ----------------------------------------------------------------------------------------------

    def test_a_package_that_is_not_what_kernel_json_names_is_refused(self):
        before = self.flash()
        cases = {
            "modules sha": dict(change=lambda m: m["modules_tar"].update(sha256="0" * 64)),
            "itb size": dict(change=lambda m: m["boot_itb"].update(size=m["boot_itb"]["size"] - 1)),
            "base": dict(change=lambda m: m.update(base=13)),
            "release": dict(change=lambda m: m.update(release="6.12.69-mowbite")),
            "approved empty": dict(change=lambda m: m["approved"].update(fdt=[])),
            "schema": dict(change=lambda m: m.update(schema=2)),
            "outside": dict(modules=modules_tar(NEW, [("etc/passwd", b"x")])),
            "other release": dict(modules=modules_tar(NEW, [(f"lib/modules/{OLD}/x.ko", b"x")])),
            "dot dot": dict(modules=modules_tar(NEW, [(f"lib/modules/{NEW}/../../../etc/x", b"x")])),
            "no dep": dict(modules=modules_tar(NEW, dep=False)),
            "no tar": dict(modules=b"no tar" * 300),
            "itb of another release": dict(itb=fit(NEWER, b"own tree", external=True)),
            "itb no FIT": dict(itb=b"\0" * 4096),
        }
        for name, kwargs in cases.items():
            with self.subTest(name):
                self.write_package(**kwargs)
                self.refused("PACKAGE", "stage", self.package)
                self.assert_untouched(before)

    def test_package_files_only_as_plain_files(self):
        before = self.flash()
        shutil.copy(os.path.join(self.package, "boot.itb"), self.path("elsewhere.itb"))
        os.unlink(os.path.join(self.package, "boot.itb"))
        os.symlink(self.path("elsewhere.itb"), os.path.join(self.package, "boot.itb"))
        self.refused("PACKAGE", "stage", self.package)
        self.assert_untouched(before)
        os.unlink(os.path.join(self.package, "boot.itb"))
        os.mkfifo(os.path.join(self.package, "boot.itb"))
        self.refused("PACKAGE", "stage", self.package)
        self.assert_untouched(before)
        os.unlink(os.path.join(self.package, "boot.itb"))
        os.mkdir(os.path.join(self.package, "boot.itb"))
        self.refused("PACKAGE", "stage", self.package)
        self.assert_untouched(before)
        self.refused("PACKAGE", "stage", self.path("missing"))

    def test_it_writes_its_own_copy_and_refuses_when_that_changed(self):
        self.ok("stage", self.package)
        self.write_package(itb=fit(NEW, b"other tree", external=True))
        with open(self.path("userdata/mowbite/kernel-write/stage/image"), "r+b") as f:
            f.write(b"X")
        before = self.flash()
        self.refused("PACKAGE", "recovery")
        self.assertEqual(self.flash(), before)
        self.setUp()
        self.ok("stage", self.package)
        self.write_package(itb=fit(NEW, b"other tree", external=True))
        self.ok("recovery")
        self.assertEqual(read(self.dev("mmcblk0p4"), len(self.image())), self.image())

    # --- the Tron -------------------------------------------------------------------------------------------------

    def test_only_a_tron_the_kernel_was_tried_on(self):
        before = self.flash()
        for name, change in (("uboot", lambda m: m["approved"].update(uboot=["1" * 64])),
                             ("fdt", lambda m: m["approved"].update(fdt=["1" * 64]))):
            with self.subTest(name):
                self.write_package(change=change)
                self.refused("NOT_APPROVED", "stage", self.package)
                self.assert_untouched(before)

    def test_the_board_is_kept_from_the_vendor_kernel(self):
        self.installed()
        self.ok("cleanup")
        newer = fit(NEWER, b"own tree", external=True, filler=800)
        self.write_package(itb=newer, release=NEWER, change=lambda m: m["approved"].update(fdt=["1" * 64]))
        self.refused("NOT_APPROVED", "stage", self.package)
        os.unlink(self.path("userdata/mowbite/kernel-write/identity.json"))
        self.write_package(itb=newer, release=NEWER)
        out = self.refused("NOT_APPROVED", "stage", self.package)
        self.assertIn("no update kept the board", out["message"])

    def test_only_with_mowbite_kernels_running_and_in_boot(self):
        before = self.flash()
        self.run_kernel("5.10.209")
        self.refused("NOT_MOWBITE_KERNEL", "stage", self.package)
        self.run_kernel(NEW)
        self.refused("SAME_KERNEL", "stage", self.package)
        self.run_kernel(OLD)
        self.write_package(itb=fit(OLD, b"own tree", external=True), release=OLD)
        self.refused("SAME_KERNEL", "stage", self.package)
        self.run_kernel(NEW)  # the selected kernel runs; boot's kernel comes as a package
        self.refused("SAME_KERNEL", "stage", self.package)
        self.run_kernel(OLD)
        self.assert_untouched(before)
        self.write_package()
        put(self.dev("mmcblk0p3"), self.vendor[:256 << 10])
        self.refused("NOT_MOWBITE_KERNEL", "stage", self.package)

    def test_partitions_only_at_their_factory_layout(self):
        for name, broken in (
                ("start", lambda: os.truncate(self.path("sys/class/block/mmcblk0p4/start"), 1)),
                ("label", lambda: (os.unlink(self.path("dev/disk/by-partlabel/recovery")),
                                   os.symlink("../../mmcblk0p3", self.path("dev/disk/by-partlabel/recovery")))),
                ("size", lambda: os.truncate(self.dev("mmcblk0p4"), (4096 + 1) * 512))):
            with self.subTest(name):
                self.setUp()
                broken()
                before = self.flash()
                self.refused("DEVICE", "stage", self.package)
                self.assert_untouched(before)

    def test_a_change_before_the_first_partition_in_uboot_or_in_boot_stops_the_write(self):
        for name, at in (("mmcblk0", 0), ("mmcblk0p1", 0), ("mmcblk0p3", 4096 * 512 - 512)):
            with self.subTest(name):
                self.setUp()
                self.ok("stage", self.package)
                put(self.dev(name), b"changed", at)
                before = self.flash()
                self.refused("DEVICE", "recovery")
                self.assertEqual(self.flash(), before)

    # --- cut off writes -------------------------------------------------------------------------------------------

    def test_no_start_picks_a_recovery_that_is_being_written(self):
        self.installed()
        self.ok("cleanup")
        newer = fit(NEWER, b"own tree", external=True, filler=800)
        self.write_package(itb=newer, release=NEWER)
        self.ok("stage", self.package)
        real = kw.write_image

        def cut_off(name, image_path, want_sha):
            put(self.dev("mmcblk0p4"), read(image_path, 2048))
            raise OSError(5, "power gone")

        kw.write_image = cut_off
        try:
            self.refused("IO", "recovery")
        finally:
            kw.write_image = real
        self.assertIsNone(self.selection())
        self.run_kernel(OLD)
        self.assertEqual(self.start(), ("boot", "NO_SELECTION", False))
        self.ok("recovery")
        self.assertEqual((self.selection()["release"], self.selection()["left"]), (NEWER, 1))
        self.assertEqual(read(self.dev("mmcblk0p4"), len(self.image(newer))), self.image(newer))

    def test_a_cut_off_recovery_write_runs_again(self):
        self.ok("stage", self.package)
        half = self.image()[:len(self.image()) // 1024 * 512]
        put(self.dev("mmcblk0p4"), half)
        self.state(recovery="writing")
        self.assertEqual(self.start(), ("boot", "NO_SELECTION", False))
        self.ok("recovery")
        self.assertEqual(read(self.dev("mmcblk0p4"), len(self.image())), self.image())

    def test_a_write_that_does_not_read_back_is_refused(self):
        self.ok("stage", self.package)
        real = kw.os.pwrite

        def flipped(fd, data, at):
            return real(fd, (bytes([data[0] ^ 1]) + data[1:]) if at == 0 else data, at)

        kw.os.pwrite = flipped
        try:
            self.refused("WRITE", "recovery")
        finally:
            kw.os.pwrite = real
        self.assertIsNone(self.selection())
        self.ok("recovery")
        self.assertEqual(self.selection()["left"], 1)

    def test_a_recovery_someone_wrote_over_is_written_again_with_the_starts_it_had(self):
        self.ok("stage", self.package)
        self.ok("recovery")
        for left in (1, 0):
            if left == 0:
                self.start()
            put(self.dev("mmcblk0p4"), b"someone else", 1024)
            self.ok("recovery")
            self.assertEqual(read(self.dev("mmcblk0p4"), len(self.image())), self.image())
            self.assertEqual(self.selection()["left"], left)

    def test_after_a_fall_back_only_deselect_and_recovery_give_one_more_start(self):
        self.ok("stage", self.package)
        self.ok("recovery")
        self.start()
        self.assertEqual(self.start(), ("boot", "COUNT_EXHAUSTED", False))
        self.ok("recovery")
        self.assertEqual(self.selection()["left"], 0)
        self.ok("deselect")
        self.ok("recovery")
        self.assertEqual(self.selection()["left"], 1)

    # --- the command ----------------------------------------------------------------------------------------------

    def test_command_line(self):
        env = dict(os.environ, KERNEL_WRITE_ROOT=self.root, KERNEL_WRITE_LAYOUT=json.dumps(LAYOUT))

        def run(*argv):
            return subprocess.run([sys.executable, "-I", TOOL, *argv], env=env, capture_output=True, text=True)

        done = run("stage", self.package)
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertEqual(json.loads(done.stdout)["state"]["release"], NEW)
        done = run("start")
        self.assertEqual(json.loads(done.stdout)["reason"], "NO_SELECTION")
        self.assertEqual(load(self.path("run/mowbite/kernel-start.json"))["decision"], "boot")
        done = run("deadline")
        self.assertEqual((done.returncode, json.loads(done.stdout)["reason"]), (0, "NO_SELECTION"))
        self.assertEqual((run("boot", "--idle").returncode, run("start", "now").returncode), (2, 2))


if __name__ == "__main__":
    unittest.main()
