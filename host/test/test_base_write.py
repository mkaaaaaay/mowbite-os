#!/usr/bin/env python3
"""mowbite_host/programs/base_write.py, the update of the base system of a Tron, on folders that stand in for the mower,
with packages of platform/tron/rootfs/make-update.py.
  python3 -I host/test/test_base_write.py
"""
import contextlib
import importlib.machinery
import importlib.util
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
import unittest
from unittest import mock

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, ".."), os.path.join(HERE, "../boot")]
import support  # noqa: E402
from mowbite_boot import OPT, VAR  # noqa: E402
from mowbite_host import bundle  # noqa: E402
from mowbite_host.paths import PLACES  # noqa: E402

PROGRAMS = os.path.join(HERE, "../mowbite_host/programs")
MAKE = os.path.join(HERE, "../../platform/tron/rootfs/make-update.py")
FILES = os.path.join(HERE, "../../platform/tron/rootfs/files")
KERNEL_WRITE = os.path.join(FILES, "usr/lib/mowbite/kernel-write")
RECOVER = os.path.join(FILES, "etc/systemd/system/mowbite-update-recover.service")


def program(name, path):
    loader = importlib.machinery.SourceFileLoader(name, path)
    module = importlib.util.module_from_spec(importlib.util.spec_from_loader(name, loader))
    loader.exec_module(module)
    return module


bw = program("base_write", os.path.join(PROGRAMS, "base_write.py"))
kw = program("kernel_write", KERNEL_WRITE)

ME, MINE = os.getuid(), os.getgid()
# The numbers of the mower and of the new system differ for mosquitto; the test user owns all files.
PASSWD = f"root:x:{ME}:{MINE}:root:/root:/bin/sh\nmosquitto:x:100:103::/:/bin/false\n"
GROUP = f"root:x:{MINE}:\ndialout:x:20:\nmosquitto:x:103:\n"
NEW_FILES = {
    "etc/passwd": PASSWD.replace(":100:103:", ":101:105:"), "etc/group": GROUP.replace(":103:", ":105:"),
    "etc/shadow": "root:*:20000:0:99999:7:::\nmosquitto:!:20000::::::\n", "etc/gshadow": "root:*::\nmosquitto:!::\n",
    "etc/hostname": "mowbite\n", "etc/mowbite/os.conf": "# new\n", "etc/mowbite/allowed_signers": "new\n",
    "etc/ssh/sshd_config": "new\n", "usr/lib/mowbite/base": "2\n", "usr/lib/systemd/systemd": "new systemd\n",
    "usr/lib/mowbite/vendor-files": "# parts\nvendor/etc/firmware\nusr/lib/librkaiq.so\nusr/lib/modules/5.10.209\n",
    "usr/bin/tool": "new tool\n", "etc/mosquitto/mosquitto.conf": "open\n",
    "usr/lib/mowbite-host/bundle.json": '{"serial": 2000}\n',
}
OLD_FILES = {
    "etc/passwd": PASSWD + "mowbite:x:989:989::/var/lib/mowbite-os:/bin/false\nmowbite-web:x:990:990::/:/bin/false\n",
    "etc/group": GROUP.replace("dialout:x:20:", "dialout:x:20:mowbite") + "mowbite:x:989:\nmowbite-web:x:990:\n",
    "etc/shadow": "root:$6$old$hash:20111:0:99999:7:::\nmowbite:!:20000::::::\nmowbite-web:!:20000::::::\n",
    "etc/gshadow": "root:*::\nmowbite:!::\nmowbite-web:!::\n",
    "etc/hostname": "tron-7\n", "etc/machine-id": "0123\n", "etc/timezone": "Europe/Berlin\n",
    "etc/mowbite/os.conf": "MOWBITE_HARDWARE=true\n", "etc/mowbite/install-id": "abc\n",
    "etc/mowbite/broker/bridge.key": "key\n", "etc/mosquitto/mowbite/external.passwd": "hash\n",
    "etc/mosquitto/mosquitto.conf": "login\n", "usr/lib/mowbite-host/bundle.json": '{"serial": 1000}\n',
    "var/lib/NetworkManager/timestamps": "1\n",
    "etc/ssh/ssh_host_ed25519_key": "private\n", "etc/ssh/ssh_host_ed25519_key.pub": "public\n",
    "etc/ssh/sshd_config": "old\n", "root/.ssh/authorized_keys": "ssh-ed25519 A\n",
    "etc/netplan/90-NM-x.yaml": "wifi\n", "usr/lib/mowbite/base": "1\n", "usr/lib/systemd/systemd": "old systemd\n",
    "vendor/etc/firmware/wifi.bin": "firmware\n", "usr/lib/librkaiq.so": "vendor library\n",
    "usr/lib/modules/5.10.209/a.ko": "module\n", "opt/mowbite/current": "os\n",
    "var/lib/mowbite-host/update.json": "{}\n",
}


def write(root, files):
    for path, text in files.items():
        full = os.path.join(root, path)
        os.makedirs(os.path.dirname(full), exist_ok=True)
        with open(full, "w") as f:
            f.write(text)


def read(*path):
    with open(os.path.join(*path)) as f:
        return f.read()


class Mower(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.shared = tempfile.mkdtemp()
        cls.addClassCleanup(shutil.rmtree, cls.shared)
        cls.key = support.keygen(os.path.join(cls.shared, "key"))
        cls.package = cls.build(NEW_FILES)

    @classmethod
    def build(cls, files, change=None):
        """The signed package of a system with files, its archive changed by change(tar) before make-update.py."""
        folder = tempfile.mkdtemp(dir=cls.shared)
        tree = os.path.join(folder, "tree")
        write(tree, files)
        os.symlink("../lib/systemd/systemd", os.path.join(tree, "usr/lib/init"))
        source = os.path.join(folder, "all.tar")
        with tarfile.open(source, "w", format=tarfile.PAX_FORMAT) as t:
            t.add(tree, ".")
            if change:
                change(t)
        done = subprocess.run([sys.executable, "-I", MAKE, source, folder, "900"], capture_output=True, text=True,
                              check=True)
        package = done.stdout.split(":")[0]
        cls.sign(package)
        return package

    @classmethod
    def sign(cls, package, namespace="mowbite-base"):
        support.sign(package, cls.key, namespace)

    def setUp(self):
        self.root = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.root)
        write(self.root, OLD_FILES)
        self.signers("mowbite-os,mowbite-host")
        os.makedirs(os.path.join(self.root, "usr/sbin"))
        os.symlink("../lib/systemd/systemd", os.path.join(self.root, "usr/sbin/init"))
        self.runs(None)
        for name, value in (("ROOT", self.root), ("SPARE", 0), ("MAX_PACKAGE", 1 << 26), ("LOCK_WAIT_S", 0)):
            patch = mock.patch.object(bw, name, value)
            patch.start()
            self.addCleanup(patch.stop)

    def signers(self, namespaces):
        write(self.root, {"etc/mowbite/allowed_signers":
                          f"# keys\nmowbite namespaces=\"{namespaces}\" {support.public(self.key)} test\n"})

    def runs(self, name, mounts=()):
        """The mount table while the system name runs (None: the one of the partition)."""
        lines = [f"1 1 179:6 {'/systems/' + name if name else '/'} / rw - ext4 /dev/mmcblk0p6 rw"]
        lines += [f"2 1 179:6 /x {m} rw - ext4 /dev/mmcblk0p6 rw" for m in mounts]
        write(self.root, {"proc/self/mountinfo": "\n".join(lines) + "\n"})

    def call(self, *args):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = bw.main(list(args))
        *self.progress, answer = [json.loads(line) for line in out.getvalue().splitlines()]
        self.assertEqual(code, 1 if "error" in answer else 0, answer)
        return answer

    def inside(self, name):
        """From now on the system name runs, with the partition at /.partition."""
        tree = os.path.join(self.root, "systems", name)
        if not os.path.islink(os.path.join(tree, ".partition")):
            os.rmdir(os.path.join(tree, ".partition"))
            os.symlink(self.root, os.path.join(tree, ".partition"))
        write(tree, {"proc/self/mountinfo": f"1 1 179:6 /systems/{name} / rw - ext4 /dev/mmcblk0p6 rw\n"})
        patch = mock.patch.object(bw, "ROOT", tree)
        patch.start()
        self.addCleanup(patch.stop)

    def refused(self, code, *args):
        answer = self.call(*args)
        self.assertEqual(answer.get("error"), code, answer)
        return answer

    def tree(self, *parts):
        return os.path.join(self.root, "systems", self.id, *parts)

    def staged(self, package=None):
        self.id = self.call("stage", package or self.package)["id"]
        return self.id

    def chosen(self, package=None):
        self.assertEqual(self.call("choose", self.staged(package)), {"id": self.id})
        return self.id


class Limits(unittest.TestCase):
    def test_the_host_and_base_write_take_the_same_packages(self):
        self.assertEqual((bw.MAX_PACKAGE, bw.MAX_JSON, bw.MAX_SIGNATURE, tuple(bw.PACKAGE_FILES), bw.ID.pattern),
                         (bundle.MAX_BUNDLE[bundle.BASE], bundle.MAX_JSON, bundle.MAX_SIGNATURE, bundle.BASE_FILES,
                          bundle.BASE_ID.pattern))


class Stage(Mower):
    def test_a_package_becomes_a_system(self):
        self.staged()
        self.assertEqual(read(self.tree("usr/bin/tool")), "new tool\n")
        self.assertEqual(os.readlink(self.tree("usr/lib/init")), "../lib/systemd/systemd")
        self.assertEqual(self.call("status")["fresh"], self.id)
        self.assertIsNone(self.call("status")["selected"])
        self.assertTrue(os.path.islink(os.path.join(self.root, "usr/sbin/init")))

    def test_stage_says_how_far_it_is(self):
        self.staged()
        done = [x["done"] for x in self.progress]
        self.assertEqual({x["total"] for x in self.progress}, {sum(len(x) for x in NEW_FILES.values())})
        self.assertEqual((done, done[-1]), (sorted(done), self.progress[-1]["total"]))
        self.assertGreater(len(done), 5)

    def test_a_wrong_signature_is_refused(self):
        package = shutil.copy(self.package, os.path.join(self.root, "p.tar"))
        self.sign(package, "mowbite-os")
        self.refused("SIGNATURE", "stage", package)
        self.sign(package)
        with open(package, "r+b") as f:
            f.seek(-2000, 2)
            f.write(b"x")
        self.refused("SIGNATURE", "stage", package)
        self.signers("mowbite-os,mowbite-app")
        self.refused("SIGNATURE", "stage", self.package)
        self.assertFalse([n for n in os.listdir(os.path.join(self.root, "systems")) if bw.ID.match(n)])

    def repacked(self, change):
        """The package with its three files changed by change({name: data}), signed anew."""
        with tarfile.open(self.package) as t:
            parts = {m.name: t.extractfile(m).read() for m in t}
        change(parts)
        package = os.path.join(self.root, "p.tar")
        with tarfile.open(package, "w") as t:
            for name, data in parts.items():
                n = tarfile.TarInfo(name)
                n.size = len(data)
                t.addfile(n, io.BytesIO(data))
        self.sign(package)
        return package

    def relisted(self, change):
        """The package with files.list changed line by line and base.json naming the new list."""
        def both(parts):
            rows = change([json.loads(x) for x in parts["files.list"].splitlines()])
            parts["files.list"] = "".join(json.dumps(r) + "\n" for r in rows).encode()
            meta = json.loads(parts["base.json"])
            sha = bw.hashlib.sha256(parts["files.list"]).hexdigest()
            meta.update(id=sha[:12], list={"size": len(parts["files.list"]), "sha256": sha})
            parts["base.json"] = json.dumps(meta).encode()
        return self.repacked(both)

    def test_a_list_that_does_not_fit_is_refused(self):
        def with_path(path):
            return lambda rows: rows + [[path, "file", 0o644, ME, MINE, 0, "0" * 64, ""]]

        for name, change in (
                ("missing in the package", with_path("zz")), ("twice", lambda rows: rows + rows[-1:]),
                ("above", with_path("../zz")), ("absolute", with_path("/zz")), ("no folder", with_path("zz/a")),
                ("not in the list", lambda rows: [r for r in rows if r[0] != "usr/bin/tool"]),
                ("other content", lambda rows: [r[:6] + ["1" * 64, ""] if r[0] == "usr/bin/tool" else r for r in rows]),
                ("through a link", with_path("usr/lib/init/x"))):
            with self.subTest(name):
                self.refused("PACKAGE", "stage", self.relisted(change))
                self.assertIsNone(self.call("status")["fresh"])

    def test_a_list_base_json_does_not_name_is_refused(self):
        self.refused("PACKAGE", "stage", self.repacked(lambda parts: parts.update({"files.list": b"[]\n"})))

    def test_what_the_package_says_of_itself(self):
        self.assertEqual(self.call("stage", self.package), {"id": mock.ANY, "base": 2, "serial": 2000, "host": 900})
        for key in ("base", "serial", "host", "space"):
            for value in (None, 0, "1", True):
                def change(parts):
                    meta = {**json.loads(parts["base.json"]), key: value}
                    parts["base.json"] = json.dumps({k: v for k, v in meta.items() if v is not None}).encode()
                with self.subTest(key=key, value=value):
                    self.refused("PACKAGE", "stage", self.repacked(change))

    def test_the_build_leaves_out_what_only_the_installation_needs(self):
        package = self.build({**NEW_FILES, "etc/mowbite/probezeit": "", "dev/x": "", "var/lib/mowbite/pack": "p"})
        self.staged(package)
        for path in ("etc/mowbite/probezeit", "dev/x", "var/lib/mowbite/pack"):
            self.assertFalse(os.path.lexists(self.tree(path)), path)
        self.assertTrue(os.path.isdir(self.tree("dev")))

    def test_the_build_takes_the_last_of_two_entries_and_follows_hard_links(self):
        def change(t):
            for name, data in (("./usr/bin/tool", b"later\n"), ("./usr/bin/a", b"one\n")):
                n = tarfile.TarInfo(name)
                n.size, n.uid, n.gid = len(data), ME, MINE
                t.addfile(n, io.BytesIO(data))
            n = tarfile.TarInfo("./usr/bin/b")
            n.type, n.linkname, n.uid, n.gid = tarfile.LNKTYPE, "./usr/bin/a", ME, MINE
            t.addfile(n)
        self.staged(self.build(NEW_FILES, change))
        self.assertEqual(read(self.tree("usr/bin/tool")), "later\n")
        self.assertEqual(read(self.tree("usr/bin/b")), "one\n")

    def test_the_trial_of_the_first_installation_may_not_come(self):
        rows = [[path, "dir", 0o755, 0, 0, 0, "", ""] for path in ("etc", "etc/mowbite", "usr", "usr/lib",
                                                                   "usr/lib/systemd")]
        rows += [[path, "file", 0o644, 0, 0, 0, "0" * 64, ""] for path in ("etc/mowbite/probezeit", bw.SYSTEMD)]
        with self.assertRaises(bw.Refused) as refused:
            bw.check_list("".join(json.dumps(row) + "\n" for row in rows).encode())
        self.assertIn("may not come", str(refused.exception))

    def test_too_little_space(self):
        with mock.patch.object(bw, "SPARE", 1 << 60):
            self.refused("SPACE", "stage", self.package)
        # Room for the package, but not for what comes out of it.
        real = os.statvfs(self.root)
        room = mock.Mock(f_bavail=100, f_frsize=1024, f_favail=real.f_favail)
        with mock.patch.object(bw, "MAX_PACKAGE", 90 << 10), mock.patch.object(bw.os, "statvfs", return_value=room), \
                mock.patch.object(bw, "copy_in", lambda path, to, limit: shutil.copy(path, to)):
            self.refused("SPACE", "stage", self.build({**NEW_FILES, "usr/bin/big": "x" * 200000}))

    def test_a_cut_off_stage_is_not_choosable_and_runs_again(self):
        with mock.patch.object(bw.os, "rename", side_effect=KeyboardInterrupt), self.assertRaises(KeyboardInterrupt):
            self.call("stage", self.package)
        part = [n for n in os.listdir(os.path.join(self.root, "systems")) if n.endswith(".part")]
        self.assertEqual(len(part), 1)
        self.refused("NOT_STAGED", "choose", part[0].removesuffix(".part"))
        self.staged()
        self.assertFalse([n for n in os.listdir(os.path.join(self.root, "systems")) if n.endswith(".part")])


class Choose(Mower):
    def test_what_belongs_to_the_mower_comes_along(self):
        self.chosen()
        for path in ("etc/hostname", "etc/machine-id", "etc/timezone", "etc/mowbite/os.conf", "etc/mowbite/install-id",
                     "etc/mowbite/broker/bridge.key", "etc/mosquitto/mowbite/external.passwd",
                     "etc/mosquitto/mosquitto.conf", "var/lib/NetworkManager/timestamps",
                     "etc/ssh/ssh_host_ed25519_key", "root/.ssh/authorized_keys"):
            self.assertEqual(read(self.tree(path)), OLD_FILES[path], path)
        self.assertEqual(read(self.tree("etc/ssh/sshd_config")), "new\n")
        self.assertEqual(read(self.tree("etc/mowbite/allowed_signers")), "new\n")
        self.assertIn("root:$6$old$hash:20111:0:", read(self.tree("etc/shadow")))
        self.assertIn("mowbite:x:989:989:", read(self.tree("etc/passwd")))
        self.assertIn("mosquitto:x:101:105:", read(self.tree("etc/passwd")))
        self.assertEqual(read(self.root, "systems/select"), f"{self.id} 1 trial\n")
        self.assertEqual(read(self.root, "usr/sbin/init"), read(PROGRAMS, "base_init.sh"))
        self.assertEqual(os.readlink(os.path.join(self.root, "etc/init")), "../usr/lib/systemd/systemd")

    def test_shared_folders_and_vendor_parts(self):
        self.chosen()
        self.assertEqual(read(self.tree(bw.SHARED_LIST)).split(), list(bw.SHARED))
        self.assertIn(f'done < "$1/{bw.SHARED_LIST}"', read(PROGRAMS, "base_init.sh"))
        for path in bw.SHARED:
            self.assertTrue(os.path.isdir(self.tree(path)), path)
            self.assertTrue(os.path.isdir(os.path.join(self.root, path)), path)
        self.assertFalse(os.path.exists(self.tree("opt/mowbite/current")))
        self.assertFalse(os.path.exists(self.tree("usr/lib/modules/5.10.209")))
        for path in ("vendor/etc/firmware/wifi.bin", "usr/lib/librkaiq.so"):
            self.assertTrue(os.path.samefile(self.tree(path), os.path.join(self.root, path)), path)

    # A record only one system has counts as a new crash after the way back.
    def test_both_systems_know_the_same_crashes(self):
        crash = read(FILES, "usr/lib/mowbite/crash")
        kept = re.findall(r"^[A-Z]+=\$R/(var/\S+)$", crash, re.M)
        self.assertEqual(len(kept), 3)
        for path in kept:
            self.assertTrue(bw.in_shared(path), path)

    def test_the_switch_of_ssh_comes_along_either_way(self):
        switch = bw.SSH_SWITCH[0]
        for old, new in ((True, False), (False, True)):
            with self.subTest(old=old):
                change = (lambda t: self.add_link(t, switch)) if new else None
                full = os.path.join(self.root, switch)
                if old:
                    os.makedirs(os.path.dirname(full))
                    os.symlink("/usr/lib/systemd/system/ssh.socket", full)
                self.staged(self.build({**NEW_FILES, "etc/systemd/system/sockets.target.wants/a": ""}, change))
                self.call("choose", self.id)
                self.assertEqual(os.path.lexists(self.tree(switch)), old)
                self.call("deselect")
                if old:
                    os.unlink(full)

    @staticmethod
    def add_link(t, path):
        n = tarfile.TarInfo("./" + path)
        n.type, n.linkname, n.uid, n.gid = tarfile.SYMTYPE, "/usr/lib/systemd/system/ssh.socket", ME, MINE
        t.addfile(n)

    def test_nothing_is_chosen_without_what_belongs_to_the_mower(self):
        real = bw.copy_own

        def broken(source, target, owners):
            if not source.endswith("external.passwd"):
                real(source, target, owners)
        self.staged()
        with mock.patch.object(bw, "copy_own", broken):
            self.refused("OWN_MISSING", "choose", self.id)
        self.assertFalse(os.path.exists(os.path.join(self.root, "systems/select")))
        self.assertTrue(os.path.islink(os.path.join(self.root, "usr/sbin/init")))
        self.refused("NOT_STAGED", "choose", self.id)

    def test_a_number_the_new_system_uses_otherwise(self):
        taken = NEW_FILES["etc/passwd"] + "other:x:989:989::/:/bin/false\n"
        self.staged(self.build({**NEW_FILES, "etc/passwd": taken}))
        self.refused("OWN_MISSING", "choose", self.id)

    def test_a_file_changed_since_it_was_unpacked(self):
        for change in (lambda: write(self.tree(), {"usr/bin/tool": "bad tool\n"}),
                       lambda: write(self.tree(), {"usr/bin/more": ""}), lambda: os.unlink(self.tree("usr/bin/tool")),
                       lambda: os.chmod(self.tree("usr/bin/tool"), 0o4755)):
            self.staged()
            change()
            self.refused("PACKAGE", "choose", self.id)
            self.assertFalse(os.path.exists(os.path.join(self.root, "systems/select")))

    def test_not_while_something_else_is_on_trial(self):
        self.staged()
        for path in bw.TRIALS:
            write(self.root, {path.lstrip("/"): ""})
            self.refused("TRIAL_RUNNING", "choose", self.id)
            os.unlink(self.root + path)
        self.call("choose", self.id)

    def test_a_second_choose_changes_nothing(self):
        self.chosen()
        write(self.root, {"etc/hostname": "later\n"})
        self.assertEqual(self.call("choose", self.id), {"id": self.id})
        self.assertEqual(read(self.tree("etc/hostname")), "tron-7\n")
        self.assertEqual(read(self.root, "systems/select"), f"{self.id} 1 trial\n")

    def test_not_from_a_system_nobody_confirmed(self):
        first = self.chosen()
        second = self.staged(self.build({**NEW_FILES, "usr/bin/tool": "newer\n"}))
        write(self.root, {"systems/select": f"{first} 0 trial\n"})
        self.runs(first)
        self.refused("TRIAL_RUNNING", "choose", second)
        self.refused("TRIAL_RUNNING", "choose", first)
        self.call("confirm", first)
        self.call("choose", second)

    def test_a_cut_off_choose_selects_nothing(self):
        self.staged()
        with mock.patch.object(bw, "install_init", side_effect=KeyboardInterrupt), self.assertRaises(KeyboardInterrupt):
            self.call("choose", self.id)
        self.assertFalse(os.path.exists(os.path.join(self.root, "systems/select")))
        self.refused("NOT_STAGED", "choose", self.id)
        self.chosen()


class After(Mower):
    def test_confirm_only_from_the_system_itself(self):
        self.chosen()
        self.refused("NOT_RUNNING", "confirm", self.id)
        self.runs("0" * 12)
        self.refused("NOT_RUNNING", "confirm", self.id)
        self.runs(self.id)
        self.assertEqual(self.call("confirm", self.id), {"id": self.id, "left": 5, "same": True})
        self.assertEqual(read(self.root, "systems/select"), f"{self.id} 5 kept\n")
        self.assertTrue(os.path.exists(self.root + bw.CONFIRMED))

    def test_a_trial_nobody_confirmed_is_noted(self):
        self.chosen()
        write(self.root, {"systems/select": f"{self.id} 0 trial\n"})
        last = self.call("settle")["last"]
        self.assertEqual((last["id"], last["reason"]), (self.id, "UNCONFIRMED"))
        self.assertEqual(read(self.root, "systems/select"), "")
        self.assertIsNone(self.call("status")["trial"])
        self.chosen()

    def test_settle_leaves_the_running_trial(self):
        self.chosen()
        write(self.root, {"systems/select": f"{self.id} 0 trial\n"})
        self.runs(self.id)
        self.assertIsNone(self.call("settle")["last"])
        self.assertEqual(read(self.root, "systems/select"), f"{self.id} 0 trial\n")

    def test_the_kept_system_stays_behind_a_new_trial(self):
        first = self.chosen()
        self.runs(first)
        self.call("confirm", first)
        second = self.staged(self.build({**NEW_FILES, "usr/bin/tool": "newer\n"}))
        self.call("choose", second)
        self.assertEqual(read(self.root, "systems/select"), f"{second} 1 trial\n{first} 5 kept\n")
        self.call("cleanup")
        self.assertTrue(os.path.isdir(os.path.join(self.root, "systems", first)))
        self.assertEqual(self.call("withdraw"), {"id": first})
        self.assertEqual(read(self.root, "systems/select"), f"{first} 5 kept\n")
        self.assertEqual(self.call("cleanup")["removed"], [second])
        # Taken back once more, also with nothing on trial, the confirmed one stays; only the way back leaves it.
        self.assertEqual(self.call("withdraw"), {"id": first})
        self.assertEqual(read(self.root, "systems/select"), f"{first} 5 kept\n")
        self.assertEqual(self.call("deselect"), {"id": None})
        self.assertEqual(read(self.root, "systems/select"), "")

    def test_the_way_back_goes_past_a_trial_that_never_started(self):
        first = self.chosen()
        self.runs(first)
        self.call("confirm", first)
        self.call("choose", self.staged(self.build({**NEW_FILES, "usr/bin/tool": "newer\n"})))
        self.assertIsNone(self.call("status")["back"]["id"])
        self.assertEqual(self.call("deselect"), {"id": None})

    def test_withdraw_before_any_update_and_not_from_the_trial_itself(self):
        self.assertEqual(self.call("withdraw"), {"id": None})
        self.chosen()
        self.assertEqual(self.call("withdraw"), {"id": None})
        self.chosen()
        self.runs(self.id)
        self.refused("TRIAL_RUNNING", "withdraw")

    def test_a_system_on_trial_has_its_mark_until_it_is_confirmed(self):
        self.chosen()
        self.assertTrue(os.path.exists(self.tree(bw.ON_TRIAL.lstrip("/"))))
        self.assertFalse(os.path.lexists(self.root + bw.ON_TRIAL))
        self.inside(self.id)
        # The start that counts comes first: cut off in between, the next confirm takes the mark away.
        with mock.patch.object(bw, "remove", side_effect=KeyboardInterrupt), self.assertRaises(KeyboardInterrupt):
            self.call("confirm", self.id)
        self.assertEqual(read(self.root, "systems/select"), f"{self.id} 5 kept\n")
        self.call("confirm", self.id)
        self.assertFalse(os.path.lexists(self.tree(bw.ON_TRIAL.lstrip("/"))))
        with open(RECOVER) as f:
            self.assertIn(f"ConditionPathExists=|{bw.ON_TRIAL}\n", f.read())

    def test_a_running_or_selected_system_is_not_unpacked_again(self):
        self.chosen()
        self.refused("ALREADY", "stage", self.package)
        self.assertTrue(os.path.isdir(self.tree()))

    def test_cleanup_never_goes_through_a_mount(self):
        self.staged()
        self.runs(None, [self.tree("opt/mowbite")])
        self.refused("BUSY", "cleanup")
        self.assertTrue(os.path.isdir(self.tree("opt")) or os.path.isdir(self.tree()))

    def test_no_cleanup_while_a_trial_runs(self):
        self.chosen()
        self.runs(self.id)
        self.refused("TRIAL_RUNNING", "cleanup")
        self.call("confirm", self.id)
        self.call("cleanup")

    def test_what_the_new_system_brings_itself_is_no_vendor_part(self):
        self.chosen(self.build({**NEW_FILES, "usr/lib/librkaiq.so": "own\n"}))
        self.assertEqual(read(self.tree("usr/lib/librkaiq.so")), "own\n")
        self.assertEqual(read(self.tree("vendor/etc/firmware/wifi.bin")), "firmware\n")

    def test_the_bundles_of_every_component_are_shared(self):
        for folder in (OPT, VAR, *(folder for folder, _ in PLACES.values())):
            self.assertTrue(bw.in_shared(folder.lstrip("/")), folder)

    def test_kernel_write_gives_a_start_back_in_the_same_file(self):
        self.chosen()
        os.symlink(".", os.path.join(self.root, ".partition"))
        self.runs(self.id)
        bw.write_select([(self.id, 4, "kept")])
        with mock.patch.object(kw, "ROOT", self.root):
            kw.give_back_start()
        self.assertEqual(bw.read_select(), [(self.id, 5, "kept")])
        self.assertGreater(bw.TRIES, kw.TRIES)

    def test_the_end_of_a_trial(self):
        self.chosen()
        self.assertIsNone(self.call("status")["probe_until_uptime"])
        self.runs(self.id)
        self.assertEqual(self.call("status")["probe_until_uptime"], 1200)
        write(self.root, {"usr/sbin/init": "#!/bin/sh\nGUARD_S=900\n"})
        self.assertEqual(self.call("status")["probe_until_uptime"], 900)
        self.call("confirm", self.id)
        self.assertIsNone(self.call("status")["probe_until_uptime"])

    def test_every_call_leaves_the_status_for_all_to_read(self):
        path = self.root + bw.STATUS
        self.assertEqual(self.call("settle"), {"last": None})
        self.assertEqual({**json.loads(read(path)), "free": 0}, {**self.call("status"), "free": 0})
        self.assertEqual(os.stat(path).st_mode & 0o777, 0o644)
        self.staged()
        self.assertEqual(json.loads(read(path))["fresh"], self.id)
        self.refused("NOT_STAGED", "choose", "0" * 12)
        self.assertEqual(json.loads(read(path))["fresh"], self.id)

    def test_cleanup(self):
        self.chosen()
        self.assertEqual(self.call("cleanup")["removed"], [])
        self.assertFalse(os.path.exists(os.path.join(self.root, "systems/stage")))
        self.call("deselect")
        self.assertEqual(self.call("cleanup")["removed"], [self.id])
        self.assertEqual(read(self.root, "vendor/etc/firmware/wifi.bin"), "firmware\n")

    def test_status_before_any_update(self):
        status = self.call("status")
        self.assertEqual([status[x] for x in ("running", "base", "serial", "back", "selected")],
                         [None, 1, 1000, None, None])
        self.refused("NOT_STAGED", "cleanup")

    def test_usage(self):
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(bw.main([]), 2)
            self.assertEqual(bw.main(["choose"]), 2)
        self.refused("NOT_STAGED", "choose", "../x")


class Carry(Mower):
    SWITCH = bw.SSH_SWITCH[0]

    def confirmed(self):
        self.chosen()
        self.inside(self.id)
        self.call("confirm", self.id)

    def closed(self):
        """In the running system the owner took back SSH, its password and key, and an account of the login."""
        self.shadow("!$6$old$hash", "20200")
        os.unlink(self.tree(self.SWITCH))
        write(self.tree(), {"etc/mosquitto/mowbite/external.passwd": "", "etc/hostname": "later\n"})
        shutil.rmtree(self.tree("root/.ssh"))

    def shadow(self, value, day):
        text = read(self.tree("etc/shadow"))
        write(self.tree(), {"etc/shadow": text.replace(text.splitlines()[0], f"root:{value}:{day}:0:99999:7:::")})

    def setUp(self):
        super().setUp()
        full = os.path.join(self.root, self.SWITCH)
        os.makedirs(os.path.dirname(full))
        os.symlink("/usr/lib/systemd/system/ssh.socket", full)

    def is_closed(self, root):
        self.assertIn("root:!$6$old$hash:20200:", read(root, "etc/shadow"))
        self.assertIn("mowbite:!:20000:", read(root, "etc/shadow"))
        self.assertFalse(os.path.lexists(os.path.join(root, self.SWITCH)))
        self.assertFalse(os.path.lexists(os.path.join(root, "root/.ssh")))
        self.assertEqual(read(root, "etc/mosquitto/mowbite/external.passwd"), "")
        self.assertEqual(read(root, "etc/hostname"), "later\n")

    def test_what_the_owner_closed_stays_closed_in_the_system_before(self):
        self.confirmed()
        self.closed()
        self.assertFalse(self.call("status")["back"]["same"])
        self.assertEqual(self.call("carry"), {"same": True})
        self.is_closed(self.root)
        self.assertTrue(self.call("status")["back"]["same"])
        self.assertEqual(read(self.root, "etc/ssh/sshd_config"), "old\n")
        self.assertEqual(read(self.root, "etc/passwd"), OLD_FILES["etc/passwd"])

    def test_carry_empties_the_disk_cache_only_after_a_change(self):
        self.confirmed()
        with mock.patch.object(bw.os, "sync") as sync:
            self.call("carry")
            sync.assert_not_called()
            self.closed()
            self.call("carry")
            sync.assert_called_once()

    def test_nothing_goes_back_without_it(self):
        self.confirmed()
        self.closed()
        with mock.patch.object(bw, "set_password"):
            self.refused("OWN_MISSING", "deselect")
        self.assertEqual(read(self.root, "systems/select"), f"{self.id} 5 kept\n")
        self.assertEqual(self.call("deselect"), {"id": None})
        self.is_closed(self.root)

    def test_confirm_carries_and_says_when_it_could_not(self):
        self.chosen()
        self.inside(self.id)
        self.closed()
        with mock.patch.object(bw, "copy_own", side_effect=OSError("disk")):
            self.assertEqual(self.call("confirm", self.id), {"id": self.id, "left": 5, "same": False})
        self.assertEqual(read(self.root, "systems/select"), f"{self.id} 5 kept\n")
        self.assertTrue(self.call("confirm", self.id)["same"])
        self.is_closed(self.root)

    def test_a_file_that_cannot_come_over_holds_nothing_else_back(self):
        self.confirmed()
        self.closed()
        write(self.tree(), {"root/.ssh/authorized_keys": "", "root/.ssh/other": "x\n"})
        real = bw.copy_own

        def broken(source, target, owners):
            if source.endswith(("other", "etc/hostname")):
                raise bw.Refused("OWN_MISSING", "the new system has no owner x")
            real(source, target, owners)
        with mock.patch.object(bw, "copy_own", broken):
            self.refused("OWN_MISSING", "carry")
            self.assertFalse(self.call("status")["back"]["same"])
            self.refused("OWN_MISSING", "deselect")
        self.assertIn("root:!$6$old$hash:20200:", read(self.root, "etc/shadow"))
        self.assertFalse(os.path.lexists(os.path.join(self.root, self.SWITCH)))
        self.assertEqual(read(self.root, "etc/mosquitto/mowbite/external.passwd"), "")
        # The key taken back does not count there either.
        self.assertFalse(os.path.lexists(os.path.join(self.root, "root/.ssh")))
        self.assertEqual(self.call("carry"), {"same": True})
        self.assertEqual(read(self.root, "root/.ssh/other"), "x\n")

    def test_one_system_that_takes_nothing_holds_the_other_not_back(self):
        self.confirmed()
        real, seen = bw.bring, []

        def broken(source, tree, paths):
            seen.append(tree)
            if len(seen) == 1:
                raise OSError("disk")
            return real(source, tree, paths)
        with mock.patch.object(bw, "bring", broken), mock.patch.object(bw, "others", lambda: [self.root, self.root]):
            self.closed()
            self.assertEqual(self.call("carry")["error"], "FAILED")
        self.is_closed(self.root)

    def test_a_number_without_a_name_belongs_to_nobody(self):
        owners = bw.Owners(self.root, self.root)
        info = mock.Mock(st_uid=4711, st_gid=4712)
        self.assertEqual(owners.of(info), (bw.NOBODY, bw.NOBODY))
        self.assertEqual(owners.of(mock.Mock(st_uid=100, st_gid=103)), (100, 103))
        del owners.target[0]["mosquitto"]
        with self.assertRaises(bw.Refused):
            owners.of(mock.Mock(st_uid=100, st_gid=103))

    def test_every_system_that_may_still_start_gets_it(self):
        self.confirmed()
        first = self.tree()
        shutil.copy(os.path.join(self.root, "etc/mowbite/allowed_signers"), self.tree("etc/mowbite/allowed_signers"))
        self.chosen(self.build({**NEW_FILES, "usr/bin/tool": "newer\n"}))
        write(self.root, {"systems/select": read(self.root, "systems/select").replace(" 1 trial", " 0 trial")})
        self.inside(self.id)
        self.assertEqual(self.call("status")["back"],
                         {"id": os.path.basename(first.rstrip("/")), "base": 2, "serial": 2000, "same": True})
        self.closed()
        self.call("carry")
        self.is_closed(self.root)
        self.is_closed(first)

    def test_a_trial_that_ends_early_changes_nothing_in_the_system_before(self):
        self.chosen()
        self.inside(self.id)
        self.closed()
        self.call("deselect")
        self.assertEqual(read(self.root, "etc/hostname"), "tron-7\n")

    def test_cut_off_it_leaves_every_file_whole(self):
        self.confirmed()
        write(self.tree(), {"etc/hostname": "later\n"})
        with mock.patch.object(bw.os, "replace", side_effect=KeyboardInterrupt), self.assertRaises(KeyboardInterrupt):
            bw.carry()
        self.assertEqual(read(self.root, "etc/hostname"), "tron-7\n")
        self.call("carry")
        self.assertEqual(read(self.root, "etc/hostname"), "later\n")
        self.assertFalse(os.path.lexists(os.path.join(self.root, "etc/hostname.new")))

    def test_what_stays_secret_is_never_readable_on_the_way(self):
        self.confirmed()
        write(self.tree(), {"etc/mowbite/broker/bridge.key": "new key\n"})
        os.chmod(self.tree("etc/mowbite/broker/bridge.key"), 0o600)
        modes = []
        with mock.patch.object(bw.os, "fsync", lambda fd: modes.append(os.fstat(fd).st_mode & 0o777)):
            bw.carry()
        self.assertEqual(modes, [0o600])

    def test_back_is_the_system_of_the_partition(self):
        self.confirmed()
        self.assertEqual(self.call("status")["back"], {"id": None, "base": 1, "serial": 1000, "same": True})
        self.assertEqual((self.call("status")["base"], self.call("status")["serial"]), (2, 2000))


if __name__ == "__main__":
    unittest.main()
