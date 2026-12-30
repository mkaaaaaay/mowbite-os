#!/usr/bin/env python3
"""files/usr/lib/mowbite/kernel-write, the writer of recovery and the starter for a kernel update from the app, on
files that stand in for the flash.
  python3 -I platform/tron/rootfs/test_kernel_write.py
"""
import contextlib
import errno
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


def package_tar(members):
    """A kernel package of {name: data}, data None for a link to /etc/passwd."""
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode="w:gz", format=tarfile.USTAR_FORMAT) as t:
        for name, data in members:
            info = tarfile.TarInfo(name)
            if data is None:
                info.type, info.linkname = tarfile.SYMTYPE, "/etc/passwd"
            else:
                info.size = len(data)
            t.addfile(info, io.BytesIO(data or b""))
    return buf.getvalue()


class Key:
    """An ed25519 key that signs as the release key does."""

    def __init__(self, folder, name):
        self.path = os.path.join(folder, name)
        subprocess.run(["ssh-keygen", "-q", "-t", "ed25519", "-N", "", "-C", "test", "-f", self.path], check=True)

    def signs_for(self, namespaces):
        return f'mowbite namespaces="{namespaces}" {read(self.path + ".pub").decode()}'

    def sign(self, path, namespace="mowbite-kernel"):
        if os.path.lexists(path + ".sig"):
            os.unlink(path + ".sig")
        subprocess.run(["ssh-keygen", "-q", "-Y", "sign", "-f", self.path, "-n", namespace, path], check=True,
                       capture_output=True)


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
    @classmethod
    def setUpClass(cls):
        keys = tempfile.TemporaryDirectory()
        cls.addClassCleanup(keys.cleanup)
        cls.key, cls.stranger = Key(keys.name, "key"), Key(keys.name, "stranger")

    def setUp(self):
        # As root has it on the mower: what a test makes is writable by its owner only.
        self.addCleanup(os.umask, os.umask(0o022))
        self.tmp = tempfile.TemporaryDirectory()
        r = self.root = self.tmp.name
        self.addCleanup(self.tmp.cleanup)
        kw.ROOT, kw.LAYOUT = r, LAYOUT
        for d in ("dev/disk/by-partlabel", f"usr/lib/modules/{OLD}/kernel", "userdata/mowbite", "proc/sys/kernel",
                  "etc/mowbite"):
            os.makedirs(os.path.join(r, d))
        self.signers(self.key.signs_for("mowbite-os,mowbite-kernel"))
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
        self.package = os.path.join(r, "mowbite-kernel.tar.gz")
        self.write_package()

    def dev(self, name):
        return os.path.join(self.root, "dev", name)

    def path(self, *parts):
        return os.path.join(self.root, *parts)

    def run_kernel(self, release):
        with open(self.path("proc/sys/kernel/osrelease"), "w") as f:
            f.write(release + "\n")

    def signers(self, text):
        with open(self.path("etc/mowbite/allowed_signers"), "w") as f:
            f.write(text)

    def write_package(self, itb=None, modules=None, change=None, to=None, release=NEW, members=None):
        """A signed package; members: a function that changes the list of (name, data) in it."""
        to = to or self.package
        itb = self.itb if itb is None else itb
        modules = modules_tar(release) if modules is None else modules
        meta = {"schema": 1, "platform": "tron", "release": release, "inputs": "1" * 64,
                "boot_itb": {"size": len(itb), "sha256": sha(itb)},
                "modules_tar": {"size": len(modules), "sha256": sha(modules)},
                "approved": {"uboot": [sha(self.uboot)], "fdt": [sha(VENDOR_DTB)]}}
        if change:
            change(meta)
        files = [("boot.itb", itb), ("kernel.json", json.dumps(meta).encode()), ("modules.tar", modules)]
        with open(to, "wb") as f:
            f.write(package_tar(members(files) if members else files))
        self.key.sign(to)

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
        path = self.path("userdata/mowbite-kernel/select.json")
        return load(path) if os.path.exists(path) else None

    def select(self, **change):
        sel = self.selection()
        sel.update(change)
        with open(self.path("userdata/mowbite-kernel/select.json"), "w") as f:
            json.dump(sel, f)

    def damage_selection(self):
        put(self.path("userdata/mowbite-kernel/select.json"), b"[")

    def state(self, **change):
        path = self.path("userdata/mowbite-kernel/state.json")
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
        path = self.path("userdata/mowbite-kernel/fallback.json")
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
        path = self.path("userdata/mowbite-kernel/crash")
        if text is not None:
            with open(path, "w") as f:
                f.write(text)
        return read(path).decode() if os.path.exists(path) else None

    def assert_untouched(self, before):
        self.assertEqual(self.flash(), before)
        for name in ("state.json", "stage"):
            self.assertFalse(os.path.lexists(self.path("userdata/mowbite-kernel", name)), name)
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
        self.assertEqual(sorted(os.listdir(self.path("userdata/mowbite-kernel/stage"))),
                         ["image", "package.tar.gz", "package.tar.gz.sig"])
        self.ok("recovery")
        self.assertEqual(read(self.dev("mmcblk0p4"), len(self.image())), self.image())
        self.assertEqual(self.selection(), {"release": NEW, "length": len(self.image()), "sha256": sha(self.image()),
                                            "left": 1, "confirmed": False})
        self.assertEqual(load(self.path("userdata/mowbite-kernel/identity.json")),
                         {"fdt_sha256": sha(VENDOR_DTB)})
        self.assertEqual(self.start(), ("recovery", None, True))
        self.assertEqual(self.selection()["left"], 0)
        self.run_kernel(NEW)
        self.assertEqual(self.start(), ("selected", None, False))
        out = self.ok("confirm")
        self.assertEqual(out["selection"], {"release": NEW, "left": kw.TRIES, "confirmed": True})
        self.ok("cleanup")
        self.assertEqual(self.modules(), [OLD, NEW])
        self.assertEqual(sorted(os.listdir(self.path("userdata/mowbite-kernel"))),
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

        for name, runs, change, marked in (
                ("confirmed", NEW, lambda: None, False),
                ("not confirmed", NEW, lambda: self.select(confirmed=False), True),
                ("damaged selection", NEW, self.damage_selection, True),
                ("fields of a selection missing", NEW, lambda: self.select(left="1"), True),
                ("another kernel selected", NEWER, lambda: None, True),
                ("no selection: a trial of the installer", NEW, lambda: self.ok("deselect"), False),
                ("boot's kernel, damaged selection", OLD, self.damage_selection, False),
                ("boot's kernel, another selected", OLD, lambda: self.select(left=0), False),
                ("boot's kernel, selected itself", OLD, lambda: self.select(release=OLD, confirmed=False), False),
                ("boot not to be read, not confirmed", NEW, lambda: (self.select(confirmed=False), no_boot()), True),
                ("boot not to be read, damaged selection", NEW, lambda: (self.damage_selection(), no_boot()), True),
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
            "SELECTION_DAMAGED": self.damage_selection,
            "NOT_BOOT_KERNEL": lambda: self.run_kernel(NEWER),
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
            if dst == self.path("userdata/mowbite-kernel/crash"):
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
            if path.endswith("/mowbite-kernel/crash"):
                raise OSError(5, "Input/output error")
            return real(path)

        with mock.patch.object(kw, "read_record", broken):
            self.assertEqual(self.boots(NEW), ("selected", None, False))
        self.assertEqual(self.crash(), "")
        self.assertIsNone(self.kept_crash())
        self.kept_crash("1 one\n")
        with mock.patch.object(kw, "check_state", side_effect=OSError(5, "Input/output error")):
            self.assertEqual(self.boots(NEW), ("boot", "IO", False))
        self.assertEqual(self.crash(), "one")
        # Damaged text comes back as it is.
        self.kept_crash("")
        put(self.path("userdata/mowbite-kernel/crash"), b"1 \xff\x00\xfe")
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

    def test_a_full_disk_does_not_keep_the_mower_from_going_back_at_the_deadline(self):
        self.ok("stage", self.package)
        self.ok("recovery")
        self.start()
        self.run_kernel(NEW)
        full = OSError(errno.ENOSPC, "No space left on device")
        with mock.patch.object(kw, "write_file", side_effect=full):
            self.assertEqual(self.deadline(), ("boot", "DEADLINE", "boot"))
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
        for mark in (kw.TRIAL_MARK, kw.PROBE_MARK):
            self.assertIn("ConditionPathExists=|" + mark, unit("mowbite-update-recover.service"))
        # The starter runs for a selection and for the trial start of the installer, the deadline for a selection.
        conditions = {name: [line for line in unit(name) if line.startswith("Condition")] for name in (
            "mowbite-kernel-start.service", "mowbite-kernel-deadline.service", "mowbite-kernel-deadline.timer")}
        select = kw.STATE_DIR + "/select.json"
        self.assertEqual(conditions, {
            "mowbite-kernel-start.service": ["ConditionPathExists=|" + select,
                                             "ConditionPathExists=|" + kw.TRIAL_NOTE],
            "mowbite-kernel-deadline.service": ["ConditionPathExists=" + select],
            "mowbite-kernel-deadline.timer": ["ConditionPathExists=" + select]})
        # Beside the data of the OS, never in a folder of its user.
        with open(os.path.join(HERE, "files/usr/lib/tmpfiles.d/mowbite-os.conf")) as f:
            lines = [line.split() for line in f if line.strip() and not line.startswith("#")]
        self.assertIn(["d", kw.STATE_DIR, "0700", "root", "root", "-"], lines)
        self.assertEqual(os.path.dirname(kw.STATE_DIR), "/userdata")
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
        other = self.path("other.tar.gz")
        self.write_package(to=other, itb=fit(NEW, b"own tree", external=True, filler=900))
        self.refused("BUSY", "stage", other)
        self.ok("stage", self.package)

    def test_removed_state_stays_removed_after_a_power_cut(self):
        self.installed()
        order = []
        real_unlink, real_sync = os.unlink, kw.sync_dir
        with mock.patch.object(kw.os, "unlink", lambda path, **kw_: (
                order.append(("unlink", os.path.basename(path))), real_unlink(path, **kw_))), \
                mock.patch.object(kw, "sync_dir", lambda path: (order.append(("sync", path)), real_sync(path))):
            self.ok("cleanup")
        at = order.index(("unlink", "state.json"))
        self.assertIn(("sync", self.path("userdata/mowbite-kernel")), order[at + 1:])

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

    def test_a_package_holds_its_three_files_and_nothing_else(self):
        before = self.flash()

        def linked(which):
            return lambda files: [(n, None if n == which else d) for n, d in files]

        cases = {
            **{f"{name} is a link": linked(name) for name in kw.PACKAGE_FILES},
            "one missing": lambda files: files[:2],
            "one more": lambda files: [*files, ("z", b"x")],
            "one twice": lambda files: [*files, files[0]],
            "in a folder": lambda files: [("x/" + n, d) for n, d in files],
            "kernel.json no JSON": lambda files: [(n, b"[" if n == "kernel.json" else d) for n, d in files],
            "kernel.json too large": lambda files: [(n, d + b" " * kw.MAX_JSON if n == "kernel.json" else d)
                                                    for n, d in files],
        }
        for name, members in cases.items():
            with self.subTest(name):
                self.write_package(members=members)
                self.refused("PACKAGE", "stage", self.package)
                self.assert_untouched(before)
        for name, data in (("no archive", b"no archive" * 300), ("cut off", package_tar([("boot.itb", b"x")])[:-9])):
            with self.subTest(name):
                with open(self.package, "wb") as f:
                    f.write(data)
                self.key.sign(self.package)
                self.refused("PACKAGE", "stage", self.package)
                self.assert_untouched(before)

    def test_package_and_signature_only_as_plain_files(self):
        before = self.flash()
        for name in (self.package, self.package + ".sig"):
            kept = self.path("elsewhere")
            os.rename(name, kept)
            for kind, make in (("missing", lambda: None), ("link", lambda: os.symlink(kept, name)),
                               ("pipe", lambda: os.mkfifo(name)), ("folder", lambda: os.mkdir(name))):
                with self.subTest(os.path.basename(name) + " " + kind):
                    make()
                    self.refused("PACKAGE", "stage", self.package)
                    self.assert_untouched(before)
                    if kind == "folder":
                        os.rmdir(name)
                    elif kind != "missing":
                        os.unlink(name)
            os.rename(kept, name)
        with mock.patch.object(kw, "MAX_PACKAGE", 100):
            self.refused("PACKAGE", "stage", self.package)
        self.assert_untouched(before)
        self.ok("stage", self.package)

    def test_only_a_package_signed_for_kernels_is_read(self):
        before = self.flash()
        kernels = self.key.signs_for("mowbite-kernel")
        cases = {
            "by another key": lambda: self.stranger.sign(self.package),
            "for another component": lambda: self.key.sign(self.package, "mowbite-os"),
            "another package": lambda: put(self.package, b"other", os.path.getsize(self.package) // 2),
            "a key that signs no kernels": lambda: self.signers(self.key.signs_for("mowbite-os,mowbite-app")),
            "no signers": lambda: os.unlink(self.path("etc/mowbite/allowed_signers")),
        }
        for name, broken in cases.items():
            with self.subTest(name):
                self.signers(kernels)
                self.write_package()
                broken()
                with mock.patch.object(kw.tarfile, "open", side_effect=AssertionError("read before the signature")):
                    self.refused("SIGNATURE", "stage", self.package)
                self.assert_untouched(before)

    def test_no_room_leaves_nothing_staged(self):
        before = self.flash()
        asked = []
        with mock.patch.object(kw, "need_space", lambda *room: asked.append(room)):
            self.ok("stage", self.package)
        self.ok("cleanup")
        state, modules = self.path("userdata/mowbite-kernel"), modules_tar(NEW)
        with tarfile.open(fileobj=io.BytesIO(modules)) as t:
            unpacked = sum(m.size for m in t.getmembers())
        self.assertEqual(asked, [(state + "/stage", os.path.getsize(self.package + ".sig")),
                                 (state + "/stage", os.path.getsize(self.package)),
                                 (state, len(self.image()) + len(modules)), (self.path("usr/lib/modules"), unpacked)])
        real = kw.os.statvfs
        for full in range(len(asked)):
            with self.subTest(full):
                left = [full]

                def statvfs(path):
                    left[0] -= 1
                    return os.statvfs_result([4096, 4096, 0, 0, 0, 0, 0, 0, 0, 255]) if left[0] < 0 else real(path)

                with mock.patch.object(kw.os, "statvfs", statvfs):
                    self.refused("SPACE", "stage", self.package)
                self.assert_untouched(before)
        # Taken by others after it was looked at.
        for code, said in ((errno.ENOSPC, "SPACE"), (errno.EDQUOT, "SPACE"), (errno.EIO, "IO")):
            with mock.patch.object(kw, "take_out", side_effect=OSError(code, os.strerror(code))):
                self.refused(said, "stage", self.package)
            self.assert_untouched(before)

    def test_it_writes_from_its_own_copy(self):
        self.ok("stage", self.package)
        self.write_package(itb=fit(NEW, b"other tree", external=True))
        self.ok("recovery")
        self.assertEqual(read(self.dev("mmcblk0p4"), len(self.image())), self.image())

    def test_recovery_takes_only_the_image_of_the_signed_package(self):
        stage = "userdata/mowbite-kernel/stage/"
        foreign = fit(NEW, b"someone else", external=True, filler=500)
        older = "6.12.69-10-mowbite"

        def own():
            return self.path(stage, "package.tar.gz")

        def image(itb):
            with open(self.path(stage, "image"), "wb") as f:
                f.write(self.image(itb))

        # Whatever state.json says of it: the sums a version of this tool kept there are given too.
        def sums(itb):
            meta = {"size": len(itb), "sha256": sha(itb)}
            self.state(length=len(self.image(itb)), image_sha256=sha(self.image(itb)), boot_itb=meta)

        def signed_older():
            itb = fit(older, b"own tree", external=True, filler=700)
            image(itb)
            self.write_package(to=own(), itb=itb, release=older)

        def signed_other(key, namespace="mowbite-kernel"):
            image(foreign)
            sums(foreign)
            self.write_package(to=own(), itb=foreign)
            key.sign(own(), namespace)

        cases = {
            "another image": ("PACKAGE", lambda: image(foreign)),
            "another image and its sums": ("PACKAGE", lambda: (image(foreign), sums(foreign))),
            "one byte": ("PACKAGE", lambda: put(self.path(stage, "image"), b"X")),
            "more at its end": ("PACKAGE", lambda: put(self.path(stage, "image"), b"\0" * 512, len(self.image()))),
            "no zeros up to the sector": ("PACKAGE", lambda: put(self.path(stage, "image"), b"X",
                                                                 len(self.image()) - 1)),
            "cut off": ("PACKAGE", lambda: os.truncate(self.path(stage, "image"), 1024)),
            "a package by another key": ("SIGNATURE", lambda: signed_other(self.stranger)),
            "a package of another component": ("SIGNATURE", lambda: signed_other(self.key, "mowbite-os")),
            "a signed package of another release": ("PACKAGE", signed_older),
            "the key was taken back": ("SIGNATURE", lambda: self.signers(self.stranger.signs_for("mowbite-kernel"))),
        }
        self.assertTrue(len(self.itb) % 512)
        for name, (code, change) in cases.items():
            with self.subTest(name):
                self.setUp()
                self.ok("stage", self.package)
                change()
                before = self.flash()
                self.refused(code, "recovery")
                self.assertEqual(self.flash(), before)
                self.assertIsNone(self.selection())
                self.assertEqual(self.start(), ("boot", "NO_SELECTION", False))

    def test_a_selection_comes_only_from_the_signed_package(self):
        # Recovery holds another image and state.json names it as the one of the update.
        self.ok("stage", self.package)
        foreign = self.image(fit(NEW, b"someone else", external=True, filler=500))
        put(self.dev("mmcblk0p4"), foreign)
        self.state(recovery="new", length=len(foreign), image_sha256=sha(foreign))
        self.ok("recovery")
        self.assertEqual(read(self.dev("mmcblk0p4"), len(self.image())), self.image())
        self.assertEqual(self.selection()["sha256"], sha(self.image()))

    def test_a_stage_cut_off_leaves_nothing_behind(self):
        before = self.flash()
        steps = ("check_signature", "fit_info", "install_modules", "save")
        for step in steps:
            with self.subTest(step):
                # The power goes: nothing runs after it, also no clean up.
                with mock.patch.object(kw, step, side_effect=KeyboardInterrupt), \
                        mock.patch.object(kw, "drop_staging", lambda: None), self.assertRaises(KeyboardInterrupt):
                    kw.main(["stage", self.package])
                self.ok("cleanup")
                self.assert_untouched(before)
        self.ok("stage", self.package)

    def test_a_damaged_state_counts_as_a_stage_cut_off(self):
        before = self.flash()
        for text in ("", "{", "\0" * 64, "[]", "5", "{}", '{"step": "staged"}', '{"step": []}',
                     '{"step": "staging", "release": 5, "replaced": null}',
                     json.dumps({"step": "staged", "release": NEW, "replaced": None})):
            for step in ("stage", "cleanup"):
                with self.subTest(text, step=step):
                    self.ok("stage", self.package)
                    with open(self.path("userdata/mowbite-kernel/state.json"), "w") as f:
                        f.write(text)
                    self.assertEqual(self.ok("status")["state"]["step"], "staging")
                    self.refused("NO_STAGE", "recovery")
                    if step == "stage":
                        self.assertEqual(self.ok("stage", self.package)["state"]["step"], "staged")
                    self.ok("cleanup")
                    self.assert_untouched(before)

    def test_the_same_package_is_staged_anew_once_its_modules_are_gone(self):
        self.ok("stage", self.package)
        # Installed again in between: a new rootfs without them, /userdata as before.
        shutil.rmtree(self.path("usr/lib/modules", NEW))
        self.assertEqual(self.ok("stage", self.package)["state"]["step"], "staged")
        self.assertEqual(self.modules(), [OLD, NEW])
        self.ok("recovery")
        self.assertEqual(self.start(), ("recovery", None, True))

    # --- the folder of the state ----------------------------------------------------------------------------------

    def test_no_step_goes_on_with_a_state_others_may_change(self):
        def state(*parts):
            return self.path("userdata/mowbite-kernel", *parts)

        def link(name, up="../.."):
            if os.path.lexists(state(name)):
                os.unlink(state(name))
            os.symlink(up + "/etc/fstab", state(name))

        cases = {
            "the folder is a link": lambda: (os.rename(state(), self.path("userdata/mowbite/mine")),
                                             os.symlink("mowbite/mine", state())),
            "the folder is open to a group": lambda: os.chmod(state(), 0o770),
            "the folder is open to all": lambda: os.chmod(state(), 0o707),
            "its parent is open to all": lambda: os.chmod(self.path("userdata"), 0o777),
            "of another user": lambda: mock.patch.object(kw.os, "geteuid", lambda: os.getuid() + 1).start(),
            "a file is open to a group": lambda: os.chmod(state("state.json"), 0o664),
            "a file is a link": lambda: link("select.json"),
            "a link waits for a file": lambda: link("select.json.tmp"),
            "a pipe": lambda: os.mkfifo(state("fallback.json")),
            "a folder for a file": lambda: os.mkdir(state("crash")),
            "the staged image is a link": lambda: link("stage/image", "../../.."),
            "the staged files are open to all": lambda: os.chmod(state("stage"), 0o777),
        }
        self.addCleanup(mock.patch.stopall)
        for name, broken in cases.items():
            with self.subTest(name):
                mock.patch.stopall()
                self.setUp()
                self.installed()
                with open(self.path("etc/fstab"), "w") as f:
                    f.write("the start needs this\n")
                broken()
                before, seen = self.flash(), sorted(os.listdir(state()))
                for argv in (("stage", self.package), ("recovery",), ("confirm",), ("deadline",), ("deselect",),
                             ("cleanup",), ("status",)):
                    self.refused("STATE_UNSAFE", *argv)
                self.assertEqual(self.start(), ("boot", "STATE_UNSAFE", False))
                self.assertEqual(load(self.path("run/mowbite/kernel-trial")), {"release": NEW})
                self.run_kernel(OLD)
                self.assertEqual(self.start(), ("boot", "STATE_UNSAFE", False))
                self.assertFalse(os.path.exists(self.path("run/mowbite/kernel-trial")))
                self.assertEqual((self.flash(), sorted(os.listdir(state()))), (before, seen))
                self.assertEqual(read(self.path("etc/fstab")), b"the start needs this\n")

    def test_no_crash_record_comes_from_a_state_others_may_change(self):
        self.installed()
        with open(self.path("etc/shadow"), "w") as f:
            f.write("root:secret\n")
        os.symlink("../../etc/shadow", self.path("userdata/mowbite-kernel/crash"))
        self.start()
        self.assertFalse(os.path.exists(self.path("run/mowbite/crash")))

    def test_a_file_is_never_written_through_a_link(self):
        victim, path = self.path("etc/fstab"), self.path("etc/note")
        with open(victim, "w") as f:
            f.write("the start needs this\n")
        os.symlink("fstab", path + ".tmp")
        kw.write_file(path, b"new")
        self.assertEqual((read(victim), read(path)), (b"the start needs this\n", b"new"))
        self.assertFalse(os.path.islink(path))

    def test_the_state_needs_no_folder_before_the_first_update(self):
        self.assertFalse(os.path.exists(self.path("userdata/mowbite-kernel")))
        self.assertEqual(self.start(), ("boot", "NO_SELECTION", False))
        for argv in (("status",), ("deselect",), ("cleanup",)):
            self.ok(*argv)
        self.refused("NO_STAGE", "recovery")
        self.ok("stage", self.package)
        self.assertEqual(os.stat(self.path("userdata/mowbite-kernel")).st_mode & 0o777, 0o700)

    def test_the_umask_of_the_caller_opens_nothing(self):
        for mask in (0, 0o077):
            with self.subTest(mask):
                self.setUp()
                os.umask(mask)
                self.installed()
                self.ok("cleanup")
                folder = self.path(f"usr/lib/modules/{NEW}")
                modes = {os.stat(os.path.join(at, name)).st_mode & 0o777 for at, folders, files in os.walk(folder)
                         for name in (*folders, *files)}
                self.assertEqual((os.stat(folder).st_mode & 0o777, modes), (0o755, {0o755, 0o644}))

    # --- the trial start of the installer -------------------------------------------------------------------------

    def test_the_trial_start_of_the_installer_is_marked(self):
        def note(text):
            with open(self.path("etc/mowbite/kernel-trial.json"), "w") as f:
                f.write(text)

        def vendor():
            put(self.dev("mmcblk0p3"), self.vendor)

        def no_boot():
            put(self.dev("mmcblk0p3"), bytes(64))

        ours = json.dumps({"release": NEW, "boot_itb": {"size": 1, "sha256": "0" * 64}})
        # name: what runs, the changes, the mark of the installer's trial, the one of a kernel from the app
        cases = {
            "its kernel runs, boot holds another": (NEW, [lambda: note(ours)], True, False),
            "its kernel runs, boot holds the vendor's": (NEW, [lambda: note(ours), vendor], True, False),
            "its kernel runs, boot cannot be read": (NEW, [lambda: note(ours), no_boot], True, False),
            "before the trial": (OLD, [lambda: note(ours)], False, False),
            "its kernel is in boot": (NEW, [lambda: note(ours), lambda: put(self.dev("mmcblk0p3"), self.image())],
                                      False, False),
            "no note": (NEW, [], False, False),
            "a damaged note": (NEW, [lambda: note("[")], False, False),
            "a note of another shape": (NEW, [lambda: note("[]")], False, False),
            "its kernel runs, an older selection names another": (
                NEW, [self.installed, lambda: self.select(release=NEWER), lambda: note(ours)], True, False),
            "its kernel runs, an older selection names another, boot cannot be read": (
                NEW, [self.installed, lambda: self.select(release=NEWER), lambda: note(ours), no_boot], True, False),
            "its kernel runs, an older selection names it": (
                NEW, [self.installed, lambda: self.select(confirmed=False), lambda: note(ours)], True, False),
            "its kernel runs, an older selection confirms it": (
                NEW, [self.installed, lambda: note(ours), vendor], True, False),
            "its kernel runs, an older selection is damaged": (
                NEW, [self.installed, self.damage_selection, lambda: note(ours)], True, False),
            "another kernel runs, the selection is damaged": (
                NEWER, [self.installed, self.damage_selection, lambda: note(ours)], False, True),
        }
        for name, (runs, changes, probe, trial) in cases.items():
            with self.subTest(name):
                self.setUp()
                for change in changes:
                    change()
                self.run_kernel(runs)
                for _ in range(2):
                    self.start()
                    for mark, there in (("kernel-probe", probe), ("kernel-trial", trial)):
                        path = self.path("run/mowbite", mark)
                        self.assertEqual(load(path) if os.path.exists(path) else None,
                                         {"release": runs} if there else None, mark)

    def test_a_selection_from_before_an_install_starts_nothing(self):
        # Installed again with the kernel the app had selected: the vendor kernel in boot, a new rootfs with the
        # modules of that kernel, recovery and /userdata as before.
        for name, change in (("confirmed", lambda: None), ("damaged", self.damage_selection)):
            with self.subTest(name):
                self.setUp()
                self.installed()
                self.ok("cleanup")
                change()
                put(self.dev("mmcblk0p3"), self.vendor)
                os.unlink(self.path("usr/lib/modules", NEW, kw.FROM_APP))
                with open(self.path("etc/mowbite/kernel-trial.json"), "w") as f:
                    json.dump({"release": NEW}, f)
                self.run_kernel("5.10.209")
                with mock.patch.object(kw, "remove", side_effect=OSError(errno.EROFS, "Read-only file system")):
                    self.assertEqual(self.start(), ("boot", "IO", False))
                self.assertEqual(self.start(), ("boot", "NO_SELECTION", False))
                self.assertFalse(os.path.exists(self.path("userdata/mowbite-kernel/select.json")))
                self.run_kernel(NEW)
                self.assertEqual(self.start(), ("boot", "NO_SELECTION", False))
                self.assertEqual(load(self.path("run/mowbite/kernel-probe")), {"release": NEW})

    def test_the_note_of_the_installer_goes_once_boot_holds_its_kernel(self):
        path = self.path("etc/mowbite/kernel-trial.json")
        with open(path, "w") as f:
            json.dump({"release": NEW}, f)
        # Before the trial, in it and after one that failed the note stays.
        for runs in (OLD, NEW, OLD):
            self.run_kernel(runs)
            self.start()
            self.assertTrue(os.path.exists(path), runs)
        # The installer wrote that kernel into boot.
        put(self.dev("mmcblk0p3"), self.image())
        self.run_kernel(NEW)
        self.assertEqual(self.start(), ("boot", "NO_SELECTION", False))
        self.assertFalse(os.path.exists(path))
        for mark in (kw.PROBE_MARK, kw.TRIAL_MARK):
            self.assertFalse(os.path.exists(kw.p(mark)), mark)

    # --- the Tron -------------------------------------------------------------------------------------------------

    def test_only_a_tron_the_kernel_was_tried_on(self):
        before = self.flash()
        for name, change in (("uboot", lambda m: m["approved"].update(uboot=["1" * 64])),
                             ("fdt", lambda m: m["approved"].update(fdt=["1" * 64]))):
            with self.subTest(name):
                self.write_package(change=change)
                self.refused("NOT_APPROVED", "stage", self.package)
                self.assert_untouched(before)

    def test_status_tells_what_a_kernel_has_to_be_approved_for(self):
        self.assertEqual(self.ok("status")["board"], {"uboot": sha(self.uboot), "fdt": sha(VENDOR_DTB)})
        self.installed()
        # recovery holds no vendor kernel any more: the board as kept.
        self.assertEqual(self.ok("status")["board"], {"uboot": sha(self.uboot), "fdt": sha(VENDOR_DTB)})
        os.unlink(self.path("userdata/mowbite-kernel/identity.json"))
        self.assertIsNone(self.ok("status")["board"])

    def test_the_board_is_kept_from_the_vendor_kernel(self):
        self.installed()
        self.ok("cleanup")
        newer = fit(NEWER, b"own tree", external=True, filler=800)
        self.write_package(itb=newer, release=NEWER, change=lambda m: m["approved"].update(fdt=["1" * 64]))
        self.refused("NOT_APPROVED", "stage", self.package)
        os.unlink(self.path("userdata/mowbite-kernel/identity.json"))
        self.write_package(itb=newer, release=NEWER)
        out = self.refused("NOT_APPROVED", "stage", self.package)
        self.assertIn("no update kept the board", out["message"])

    def with_vendor_boot(self):
        put(self.dev("mmcblk0p3"), self.vendor)
        self.run_kernel("5.10.209")

    def test_the_vendor_kernel_in_boot_starts_the_one_from_the_app(self):
        self.with_vendor_boot()
        before = self.flash()
        self.ok("stage", self.package)
        self.ok("recovery")
        self.assertEqual({k: v for k, v in self.flash().items() if k != "mmcblk0p4"},
                         {k: v for k, v in before.items() if k != "mmcblk0p4"})
        self.assertEqual(self.start(), ("recovery", None, True))
        self.run_kernel(NEW)
        self.assertEqual(self.start(), ("selected", None, False))
        self.assertTrue(os.path.exists(self.path("run/mowbite/kernel-trial")))
        self.ok("confirm")
        self.ok("cleanup")
        self.run_kernel("5.10.209")
        self.assertEqual(self.start(), ("recovery", None, True))
        self.assertEqual(self.selection()["left"], 2)

    def test_back_to_the_vendor_kernel_at_the_deadline(self):
        self.with_vendor_boot()
        self.ok("stage", self.package)
        self.ok("recovery")
        self.start()
        self.run_kernel(NEW)
        self.assertEqual(self.deadline(), ("boot", "DEADLINE", "boot"))
        self.run_kernel("5.10.209")
        self.assertEqual(self.start(), ("boot", "COUNT_EXHAUSTED", False))
        self.assertFalse(os.path.exists(self.path("run/mowbite/kernel-trial")))
        self.assertEqual(self.deadline(), (None, "NOT_SELECTED", None))

    def test_the_restart_into_recovery_takes_no_start_off_the_base(self):
        self.installed()
        path = self.path(".partition/systems/select")
        os.makedirs(os.path.dirname(path))
        for root, runs, after in (("/systems/0123456789ab", OLD, "0123456789ab 1 trial\nfedcba987654 3 kept\n"),
                                  ("/", OLD, "0123456789ab 0 trial\nfedcba987654 3 kept\n"),
                                  ("/systems/0123456789ab", NEW, "0123456789ab 0 trial\nfedcba987654 3 kept\n")):
            with self.subTest(root=root, runs=runs):
                with open(path, "w") as f:
                    f.write("0123456789ab 0 trial\nfedcba987654 3 kept\n")
                os.makedirs(self.path("proc/self"), exist_ok=True)
                with open(self.path("proc/self/mountinfo"), "w") as f:
                    f.write(f"9 1 179:6 / /.partition rw - ext4 /dev/x rw\n1 1 179:6 {root} / rw - ext4 /dev/x rw\n")
                self.select(left=3)
                self.run_kernel(runs)
                self.assertEqual(self.start()[0], "recovery" if runs == OLD else "selected")
                self.assertEqual(read(path).decode(), after)

    def test_a_kernel_here_already_is_not_staged(self):
        before = self.flash()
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
        put(self.dev("mmcblk0p3"), bytes(64))
        self.refused("DEVICE", "stage", self.package)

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
