"""Tests of mowbite-update under a prefix, with stand-ins for systemctl, dpkg-query and ldd and an OS that only writes
its session file.

  python3 -I platform/tron/bundle/test_update.py
"""
import contextlib
import hashlib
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
import time
import unittest
import zipfile

HERE = os.path.dirname(os.path.realpath(__file__))
TOOL = os.path.join(HERE, "..", "rootfs", "files", "usr", "sbin", "mowbite-update")
HOST_LIB = os.path.join(HERE, "..", "..", "..", "host")
SIGN = os.path.join(HERE, "sign-bundle.sh")
MAKE_APP = os.path.join(HERE, "make-app-bundle.sh")
MAKE_HOST = os.path.join("platform", "tron", "bundle", "make-host-bundle.sh")
PUBLISH = os.path.join(HERE, "publish.py")
sys.path.insert(0, os.path.join(HOST_LIB, "bundle"))
import app_export  # noqa: E402
import planner_meta  # noqa: E402

# systemctl: the state of the service in $PREFIX/state/service. A start writes os-session.json of this boot as the
# logic does, IDLE on the contacts (or $PREFIX/state/os-state), unless state/broken-<revision> of the OS or of the
# planner active names is there; a stop writes it clean.
SYSTEMCTL = """#!/bin/sh
p="$MOWBITE_UPDATE_PREFIX"
s="$p/state/service"
echo "$*" >> "$p/state/systemctl.log"
session() {
  boot=$(cat "$p/proc/sys/kernel/random/boot_id")
  state=$(cat "$p/state/os-state" 2>/dev/null || echo IDLE)
  mkdir -p "$p/userdata/mowbite"
  printf '{"state": "%s", "job_id": "", "boot_id": "%s", "since": 0, "clean": %s, "emergency": false, \
"charging": true}' "$state" "$boot" "$1" > "$p/userdata/mowbite/os-session.json"
}
case "$1" in
  is-active) state=$(cat "$s" 2>/dev/null || echo inactive); [ "$2" = --quiet ] || echo "$state"; [ "$state" = active ];;
  stop) [ "$(cat "$s" 2>/dev/null)" = active ] && session true; echo inactive > "$s";;
  start) echo active > "$s"; date +%s > "$s.since"
    rev=$(readlink "$p/opt/mowbite/current"); planner=$(readlink "$p/opt/mowbite-planner/active" || echo none)
    [ -e "$p/state/broken-$rev" ] || [ -e "$p/state/broken-$planner" ] || session false;;
  show) echo "ActiveState=$(cat "$s" 2>/dev/null || echo inactive)"
    echo "ActiveEnterTimestamp=@$(cat "$s.since" 2>/dev/null || echo 0)";;
  reset-failed) ;;
esac
"""
# dpkg-query: every package is installed except those listed in $PREFIX/state/missing.
DPKG_QUERY = """#!/bin/sh
for p; do :; done
if grep -qx "$p" "$MOWBITE_UPDATE_PREFIX/state/missing" 2>/dev/null; then exit 1; fi
printf 'install ok installed'
"""
# ldd: a file named broken.so misses a library.
LDD = """#!/bin/sh
case "$1" in
  */broken.so) echo "	libgone.so.1 => not found"; exit 0;;
  *) echo "	libc.so.6 => /lib/libc.so.6";;
esac
"""
# The environment of the OS at $1 without ROS.
OS_SETUP = """MOWBITE_OS_REVISION=$(cat "$1/revision")
export MOWBITE_OS_REVISION
"""


# A small web export of the app as a zip, as the release of the app has it.
def probe(zip_path, version="1.5.0", api_min=15, api_max=15, serial=1700000000, api_break=None):
    span = {"min": api_min, **({} if api_max is None else {"max": api_max}),
            **({} if api_break is None else {"break": api_break})}
    app = {"schema": 1, "owner": app_export.OWNER, "version": version, "api": span,
           "commit": "%040x" % serial, "serial": serial}
    page = "<!doctype html><title>MowBite probe</title>" + "<p>probe export</p>" * 40
    entries = {"index.html": page, "404.html": "<!doctype html><title>not found</title>",
               "guide/index.html": page, "version.json": json.dumps({"version": version, "level": 1}),
               "app.json": json.dumps(app), "_next/static/chunks/main.js": "console.log('probe');" * 60}
    with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED) as archive:
        for name, text in entries.items():
            archive.writestr(name, text)


# The tool has no .py name; its bytecode would land in files/ of the rootfs.
# The command line as the rootfs starts it, fresh for each test.
def load_tool():
    sys.dont_write_bytecode = True
    loader = importlib.machinery.SourceFileLoader("mowbite_update", TOOL)
    spec = importlib.util.spec_from_loader("mowbite_update", loader)
    module = importlib.util.module_from_spec(spec)
    loader.exec_module(module)
    return importlib.reload(module.cli)


class Base(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp(prefix="mowbite-update-")
        self.prefix = os.path.join(self.root, "fs")
        bin_dir = os.path.join(self.root, "bin")
        for folder in ("state", "etc/mowbite", "usr/lib/mowbite", "run/mowbite", "opt/mowbite"):
            os.makedirs(os.path.join(self.prefix, folder))
        os.makedirs(bin_dir)
        for name, text in (("systemctl", SYSTEMCTL), ("dpkg-query", DPKG_QUERY), ("ldd", LDD)):
            self.write(os.path.join(bin_dir, name), text, 0o755)
        self.write(os.path.join(self.prefix, "usr/lib/mowbite/os-setup"), OS_SETUP)
        self.write(os.path.join(self.prefix, "usr/lib/mowbite/os.defaults"), "MOWBITE_HARDWARE=false\n")
        self.write(os.path.join(self.prefix, "usr/lib/mowbite/base"), "1\n")
        self.write(os.path.join(self.prefix, "proc/sys/kernel/random/boot_id"), "b1\n")
        self.key = self.make_key("good")
        self.other_key = self.make_key("other")
        with open(self.key + ".pub") as f:
            public = " ".join(f.read().split()[:2])
        self.write(os.path.join(self.prefix, "etc/mowbite/allowed_signers"),
                   f'mowbite namespaces="mowbite-os,mowbite-planner,mowbite-app" {public}\n')
        self.env = dict(os.environ)
        os.environ["MOWBITE_UPDATE_PREFIX"] = self.prefix
        os.environ["MOWBITE_UPDATE_HEALTH_WAIT"] = "0"
        os.environ["MOWBITE_UPDATE_BROKER_WAIT"] = "0"
        os.environ["MOWBITE_HOST_LIB"] = HOST_LIB
        os.environ["MOWBITE_BOOT_LIB"] = os.path.join(HOST_LIB, "boot")
        os.environ["PATH"] = bin_dir + os.pathsep + os.environ["PATH"]
        self.serial = 1000
        self.tool = self.load()

    # The tool with a health check that does not wait and an OS that grants the hold unless state/no-hold is there.
    def load(self):
        tool = load_tool()
        make = tool.make
        hold = os.path.join(self.prefix, "userdata/mowbite/hold.json")

        def quick(prefix, with_broker):
            updater = make(prefix, with_broker)
            updater.installer.health.stable = 0
            updater.installer.health.every = 0
            return updater

        def request_hold(_, seconds):
            if not os.path.exists(self.state("no-hold")):
                now = int(time.time())
                self.write(hold, json.dumps({"until": now + seconds, "set_at": now}))

        tool.make = quick
        tool.updater.HOLD_WAIT = 0.2
        tool.NoBroker.request_hold = request_hold
        tool.NoBroker.release_hold = lambda _: os.path.exists(hold) and os.remove(hold)
        return tool

    def tearDown(self):
        os.environ.clear()
        os.environ.update(self.env)
        shutil.rmtree(self.root)

    def write(self, path, text, mode=0o644):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            f.write(text)
        os.chmod(path, mode)

    def make_key(self, name):
        path = os.path.join(self.root, name)
        subprocess.run(["ssh-keygen", "-q", "-t", "ed25519", "-N", "", "-C", "", "-f", path], check=True)
        return path

    def state(self, name):
        return os.path.join(self.prefix, "state", name)

    # os-session.json as the logic writes it, of boot b1 unless given.
    def session(self, **fields):
        record = {"state": "IDLE", "job_id": "", "boot_id": "b1", "since": 0, "clean": False, "emergency": False,
                  "charging": True, **fields}
        self.write(os.path.join(self.prefix, "userdata/mowbite/os-session.json"), json.dumps(record))

    # A signed bundle of revision rev, each one with a newer serial unless given; extra entries (name -> bytes)
    # beside or instead of the usual ones. Of the planner or the app: only what those bring.
    def bundle(self, rev, key=None, packages=("ros-jazzy-rclcpp",), extra=None, meta=None, serial=None,
               namespace=None, component="os"):
        self.serial += 1
        path = os.path.join(self.root, f"mowbite-{component}-{rev}.tar.gz")
        common = {"format": 2, "component": component, "revision": rev, "commit": rev,
                  "serial": serial or self.serial}
        files = {f"{rev}/revision": f"{rev}\n".encode()}
        if component == "os":
            common.update(base=1, min_app="1.4.0", runtime_packages=list(packages), api=15)
            files.update({f"{rev}/install/lib/libok.so": b"\x7fELF fake", f"{rev}/planner/local_setup.bash": b""})
        elif component == "planner":
            common.update(version="2.0.0", interface=1, files_version=1)
            files[f"{rev}/planner/local_setup.bash"] = b""
        else:
            common.update(version="1.5.0", api={"min": 14, "max": 15})
            files.update({f"{rev}/app/index.html": b"<html></html>",
                          f"{rev}/app/version.json": b'{"version": "1.5.0", "level": 1}'})
        files[f"{rev}/bundle.json"] = json.dumps(meta or common).encode()
        files.update(extra or {})
        with tarfile.open(path, "w:gz") as tar:
            for name, data in files.items():
                info = tarfile.TarInfo(name)
                info.size = len(data)
                info.mode = 0o755 if component == "os" else 0o644
                tar.addfile(info, io.BytesIO(data))
        if os.path.exists(path + ".sig"):
            os.remove(path + ".sig")
        subprocess.run(["ssh-keygen", "-q", "-Y", "sign", "-f", key or self.key, "-n",
                        namespace or f"mowbite-{component}", path],
                       check=True, capture_output=True, stdin=subprocess.DEVNULL, timeout=30)
        return path

    def install(self, path, sig=None):
        return self.tool.main(["mowbite-update", "install", path] + ([sig] if sig else []))

    def last(self):
        with open(os.path.join(self.prefix, "var/lib/mowbite-host/update.json")) as f:
            return json.load(f)["last"]

    def link(self, name, opt="opt/mowbite"):
        try:
            return os.readlink(os.path.join(self.prefix, opt, name))
        except FileNotFoundError:
            return None

    def installed(self, opt="opt/mowbite"):
        return sorted(os.listdir(os.path.join(self.prefix, opt)))

    # What systemctl was asked for since mark (a count of calls), without the questions.
    def calls(self, mark=0):
        with open(self.state("systemctl.log")) as f:
            return [line.split()[0] for line in f if line.split()[0] not in ("is-active", "show")][mark:]

    def service(self):
        with open(self.state("service")) as f:
            return f.read().strip()


class UpdateTest(Base):
    def test_first_install(self):
        self.assertEqual(self.install(self.bundle(A)), 0)
        self.assertEqual(self.link("current"), A)
        self.assertIsNone(self.link("previous"))
        self.assertEqual(self.service(), "active")
        self.assertEqual(self.last()["result"], "installed")

    def test_second_install_keeps_previous(self):
        self.install(self.bundle(A))
        self.assertEqual(self.install(self.bundle(B)), 0)
        self.assertEqual((self.link("current"), self.link("previous")), (B, A))
        # The hold of the update is given back.
        self.assertFalse(os.path.exists(os.path.join(self.prefix, "userdata/mowbite/hold.json")))

    def test_three_kept(self):
        for rev in (A, B, C, D):
            self.assertEqual(self.install(self.bundle(rev)), 0)
        self.assertEqual(self.installed(), [B, "before_previous", C, "current", D, "previous"])

    def test_bad_signature(self):
        self.install(self.bundle(A))
        self.assertEqual(self.install(self.bundle(B, key=self.other_key)), 1)
        self.assertEqual(self.link("current"), A)
        self.assertEqual(self.installed(), [A, "current"])

    def test_signature_of_another_component(self):
        self.assertEqual(self.install(self.bundle(A, namespace="mowbite-planner")), 1)
        self.assertIsNone(self.link("current"))

    # The component is the one the signature holds for; nothing of an unchecked bundle says which.
    def test_signed_as_app_is_never_installed_as_os(self):
        self.install(self.bundle(A))
        self.assertEqual(self.install(self.bundle(B, namespace="mowbite-app")), 1)
        self.assertEqual((self.link("current"), self.installed("opt/mowbite-app")), (A, []))

    def test_app_installs_beside_a_mowing_os(self):
        self.install(self.bundle(A))
        self.session(state="MOWING", emergency=True)
        mark = len(self.calls())
        self.assertEqual(self.install(self.bundle(D, component="app")), 0)
        self.assertEqual((self.link("current", APP), self.link("active", APP)), (D, D))
        self.assertEqual((self.calls(mark), self.service()), ([], "active"))
        self.assertEqual(self.last()["component"], "app")
        self.assertFalse(os.path.exists(os.path.join(self.prefix, "userdata/mowbite/hold.json")))
        # Back without an own one before it: the app of the OS.
        self.assertEqual(self.tool.main(["mowbite-update", "rollback", "app"]), 0)
        self.assertEqual((self.link("current", APP), self.link("active", APP), self.link("previous", APP)),
                         (None, None, D))
        self.assertEqual(self.calls(mark), [])

    # make-app-bundle.sh of the probe export, signed for the app: installed beside the OS, readable for mowbite-web.
    def test_app_bundle_of_the_probe_export(self):
        self.install(self.bundle(A))
        out = os.path.join(self.root, "out")
        os.makedirs(out)
        zip_path = os.path.join(self.root, "MowBite-web.zip")
        probe(zip_path, version="1.5.0", api_min=14, api_max=15)
        made = subprocess.run([MAKE_APP, zip_path, out], capture_output=True, text=True, timeout=60)
        self.assertEqual(made.returncode, 0, made.stderr)
        path = made.stdout.splitlines()[-1].split()[0]
        revision = os.path.basename(path)[len("mowbite-app-"):-len(".tar.gz")]
        with tarfile.open(path) as tar:
            meta = json.load(tar.extractfile(f"{revision}/bundle.json"))
            self.assertTrue(all(m.uid == 0 and m.mode & 0o004 for m in tar.getmembers()))
        self.assertEqual({k: meta[k] for k in ("component", "revision", "version", "api", "serial")},
                         {"component": "app", "revision": revision, "version": "1.5.0", "api": {"min": 14, "max": 15},
                          "serial": 1700000000})
        self.assertEqual(meta["commit"][:12], revision)
        subprocess.run(["ssh-keygen", "-q", "-Y", "sign", "-f", self.key, "-n", "mowbite-app", path], check=True,
                       capture_output=True, stdin=subprocess.DEVNULL, timeout=30)
        self.assertEqual(self.install(path), 0)
        self.assertEqual(self.link("active", APP), revision)
        app = os.path.join(self.prefix, APP, revision, "app")
        self.assertTrue(os.path.isfile(os.path.join(app, "_next/static/chunks/main.js.gz")))

    def test_app_needs_an_os_it_goes_with(self):
        self.assertEqual(self.install(self.bundle(D, component="app")), 1)
        self.assertEqual(self.last()["reason"], "OS_TOO_OLD")
        self.assertEqual(self.installed(APP), [])

    # The planner comes with the OS alone; one a host from before installed goes with the switch of the OS.
    def test_a_planner_of_its_own(self):
        self.install(self.bundle(A))
        self.assertEqual(self.install(self.bundle(D, component="planner")), 1)
        self.assertFalse(os.path.exists(os.path.join(self.prefix, PLANNER)))
        self.assertEqual(self.tool.main(["mowbite-update", "rollback", "planner"]), 2)
        self.write(os.path.join(self.prefix, PLANNER, D, "planner", "local_setup.bash"), "")
        os.symlink(D, os.path.join(self.prefix, PLANNER, "active"))
        self.assertEqual(self.install(self.bundle(B)), 0)
        self.assertEqual(self.installed(PLANNER), [])

    def test_recover_of_every_place(self):
        self.install(self.bundle(A))
        self.install(self.bundle(D, component="app"))
        self.write(os.path.join(self.prefix, APP, "pending"), json.dumps({"to": E, "from": D, "ran": False}))
        os.remove(os.path.join(self.prefix, APP, "current"))
        os.symlink(E, os.path.join(self.prefix, APP, "current"))
        # Nothing switches meanwhile, not even the OS.
        self.assertEqual(self.install(self.bundle(B)), 1)
        self.assertEqual(self.last()["reason"], "UNFINISHED")
        self.assertEqual(self.tool.main(["mowbite-update", "recover"]), 0)
        self.assertEqual((self.link("current", APP), self.link("active", APP)), (D, D))
        self.assertNotIn("pending", self.installed(APP))
        self.assertEqual((self.last()["reason"], self.last()["component"], self.service()),
                         ("INTERRUPTED", "app", "active"))

    def test_status_of_every_place(self):
        self.install(self.bundle(A))
        self.install(self.bundle(D, component="app"))
        out = subprocess.run([sys.executable, "-I", TOOL, "status"], capture_output=True, text=True, timeout=30)
        self.assertEqual(out.returncode, 0, out.stderr)
        for line in (f"os current: {A}", "service: active",
                     f"app current: {D}", "app in use: current"):
            self.assertIn(line, out.stdout.splitlines())

    def unfinished(self):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = self.tool.main(["mowbite-update", "unfinished"])
        return code, out.getvalue().splitlines()

    # The contract with the tools of the rootfs (mowbite-measure): 0 only while no switch of any component is open.
    def test_unfinished_names_every_open_switch(self):
        self.assertEqual(self.unfinished(), (0, []))
        self.install(self.bundle(A))
        self.assertEqual(self.unfinished(), (0, []))
        for component, opt in (("os", "opt/mowbite"), ("app", APP), ("host", HOST)):
            pending = os.path.join(self.prefix, opt, "pending")
            for record in (json.dumps({"to": B, "from": A}), "cut off"):
                self.write(pending, record)
                code, lines = self.unfinished()
                self.assertEqual((code, len(lines)), (1, 1), (component, lines))
                self.assertTrue(lines[0].startswith(f"{component} unfinished update: "), lines)
            os.remove(pending)
        self.assertEqual(self.unfinished(), (0, []))

    def test_unfinished_after_a_cut_switch(self):
        self.install(self.bundle(A))
        self.killed_during_health(B)
        self.assertEqual(self.unfinished()[0], 1)
        self.assertEqual(self.tool.main(["mowbite-update", "recover"]), 0)
        self.assertEqual(self.unfinished(), (0, []))

    def test_usage(self):
        for args in ([], ["rollback", "camera"], ["status", "--reset-jobs"], ["install"], ["recover", "os"],
                     ["unfinished", "os"], ["unfinished", "--reset-jobs"]):
            self.assertEqual(self.tool.main(["mowbite-update", *args]), 2, args)

    def test_signature_missing(self):
        path = self.bundle(A)
        os.remove(path + ".sig")
        self.assertEqual(self.install(path), 1)
        self.assertIsNone(self.link("current"))

    def test_changed_after_signing(self):
        path = self.bundle(A)
        with open(path, "ab") as f:
            f.write(b"\0")
        self.assertEqual(self.install(path), 1)
        self.assertIsNone(self.link("current"))

    def test_link_given_as_bundle(self):
        path = self.bundle(A)
        os.symlink(path, path + ".link.tar.gz")
        os.symlink(path + ".sig", path + ".link.tar.gz.sig")
        self.assertEqual(self.install(path + ".link.tar.gz"), 1)
        self.assertIsNone(self.link("current"))

    def test_old_serial(self):
        self.install(self.bundle(A, serial=2000))
        self.assertEqual(self.install(self.bundle(B, serial=1999)), 1)
        self.assertEqual(self.last()["reason"], "OLD_SERIAL")
        self.assertEqual(self.link("current"), A)

    def test_missing_package(self):
        self.write(self.state("missing"), "ros-jazzy-rclcpp\n")
        self.assertEqual(self.install(self.bundle(A)), 1)
        self.assertEqual(self.last()["reason"], "BASE_TOO_OLD")
        self.assertEqual(self.installed(), [])

    def test_base_too_old(self):
        meta = {"format": 2, "component": "os", "revision": A, "serial": 5, "base": 2, "runtime_packages": []}
        self.assertEqual(self.install(self.bundle(A, meta=meta)), 1)
        self.assertEqual(self.last()["reason"], "BASE_TOO_OLD")

    # An OS bundle of serial 5 for platforms, without platforms when None, on a mower of platform (None: not set).
    def install_on(self, rev, platforms, platform):
        self.write(os.path.join(self.prefix, "usr/lib/mowbite/os.defaults"),
                   "MOWBITE_HARDWARE=false\n" + (f"MOWBITE_PLATFORM={platform}\n" if platform else ""))
        meta = {"format": 2, "component": "os", "revision": rev, "serial": 5, "base": 1, "runtime_packages": [],
                **({} if platforms is None else {"platforms": platforms})}
        return self.install(self.bundle(rev, meta=meta))

    def test_other_platform(self):
        self.assertEqual(self.install_on(A, ["xcore"], "tron"), 1)
        self.assertEqual(self.last()["reason"], self.tool.bundle.PLATFORM_MISMATCH)
        self.assertEqual(self.installed(), [])
        with open(os.path.join(self.prefix, "var/lib/mowbite-host/update.json")) as f:
            self.assertEqual(json.load(f)["components"]["os"]["blocked"][A]["reason"],
                             self.tool.bundle.PLATFORM_MISMATCH)

    def test_own_platform(self):
        self.assertEqual(self.install_on(A, ["xcore", "tron"], "tron"), 0)
        self.assertEqual(self.link("current"), A)

    def test_bundle_without_platforms(self):
        self.assertEqual(self.install_on(A, None, "tron"), 0)
        self.assertEqual(self.link("current"), A)

    def test_mower_without_platform(self):
        self.assertEqual(self.install_on(A, ["xcore"], None), 0)
        self.assertEqual(self.link("current"), A)

    def test_missing_library(self):
        self.install(self.bundle(A))
        self.assertEqual(self.install(self.bundle(B, extra={f"{B}/install/lib/broken.so": b"\x7fELF"})), 1)
        self.assertEqual(self.last()["reason"], "LIBRARY_MISSING")
        self.assertEqual(self.link("current"), A)
        self.assertEqual(self.installed(), [A, "current"])

    def test_unsafe_entry(self):
        self.assertEqual(self.install(self.bundle(A, extra={f"{A}/../../etc/evil": b"x"})), 1)
        self.assertEqual(self.installed(), [])
        self.assertFalse(os.path.exists(os.path.join(self.prefix, "etc/evil")))

    def test_two_directories(self):
        self.assertEqual(self.install(self.bundle(A, extra={"zzz/x": b"x"})), 1)
        self.assertEqual(self.installed(), [])

    def test_revision_not_directory(self):
        meta = {"format": 2, "component": "os", "revision": "0123456789", "serial": 5, "runtime_packages": []}
        self.assertEqual(self.install(self.bundle(A, meta=meta)), 1)

    def test_format_1_refused(self):
        meta = {"format": 1, "revision": A, "runtime_packages": []}
        self.assertEqual(self.install(self.bundle(A, meta=meta)), 1)

    def test_not_idle(self):
        self.install(self.bundle(A))
        self.session(state="MOWING")
        self.assertEqual(self.install(self.bundle(B)), 1)
        self.assertEqual(self.last()["reason"], "BUSY")
        self.assertEqual(self.link("current"), A)
        self.assertEqual(self.service(), "active")

    def test_emergency(self):
        self.install(self.bundle(A))
        self.session(emergency=True)
        self.assertEqual(self.install(self.bundle(B)), 1)
        self.assertEqual(self.last()["reason"], "EMERGENCY")

    def test_not_charging(self):
        self.install(self.bundle(A))
        self.session(charging=False)
        self.assertEqual(self.install(self.bundle(B)), 1)
        self.assertEqual(self.last()["reason"], "NO_DOCK_CONTACT")

    def test_hold_not_granted(self):
        self.install(self.bundle(A))
        self.write(self.state("no-hold"), "")
        self.assertEqual(self.install(self.bundle(B)), 1)
        self.assertEqual(self.last()["reason"], "NO_HOLD")
        self.assertEqual(self.link("current"), A)

    def test_stopped_service_switches(self):
        self.install(self.bundle(A))
        self.session(state="MOWING")
        self.write(self.state("service"), "inactive")
        self.assertEqual(self.install(self.bundle(B)), 0)
        self.assertEqual(self.link("current"), B)

    def test_crash_record(self):
        self.install(self.bundle(A))
        self.write(os.path.join(self.prefix, "run/mowbite/crash"), "1 Kernel panic")
        self.write(os.path.join(self.prefix, "proc/sys/kernel/random/boot_id"), "b2\n")
        # Not judged by the OS of this boot yet: no session, or one of the boot before.
        os.remove(os.path.join(self.prefix, "userdata/mowbite/os-session.json"))
        self.assertEqual(self.install(self.bundle(B)), 1)
        self.session(boot_id="b1")
        self.assertEqual(self.install(self.bundle(B)), 1)
        self.assertEqual(self.last()["reason"], "KERNEL_CRASH")
        self.assertEqual(self.link("current"), A)
        # The OS started in this boot and judged it.
        self.session(boot_id="b2")
        self.assertEqual(self.install(self.bundle(B)), 0)
        self.assertEqual(self.link("current"), B)

    def test_restart_hold(self):
        self.install(self.bundle(A))
        hold = os.path.join(self.prefix, "userdata/mowbite/restart-hold.json")
        self.write(hold, "{}")
        self.assertEqual(self.install(self.bundle(B)), 1)
        self.assertEqual(self.last()["reason"], "EMERGENCY")
        self.assertEqual(self.link("current"), A)
        os.remove(hold)
        self.assertEqual(self.install(self.bundle(B)), 0)

    def test_unhealthy_goes_back(self):
        self.install(self.bundle(A))
        self.install(self.bundle(B))
        self.write(self.state(f"broken-{C}"), "")
        self.assertEqual(self.install(self.bundle(C)), 1)
        self.assertEqual(self.last()["result"], "rolled_back")
        self.assertEqual((self.link("current"), self.link("previous")), (B, A))
        self.assertEqual(self.service(), "active")
        self.assertEqual(self.installed(), [A, B, "current", "previous"])

    def test_halt_is_unhealthy(self):
        self.install(self.bundle(A))
        halt = os.path.join(self.prefix, "run/mowbite-os/halt")
        real_start = self.tool.carrier.Systemd.start

        def start_halted(service):
            ok = real_start(service)
            if os.readlink(os.path.join(self.prefix, "opt/mowbite/current")) == B:
                self.write(halt, "MOWBITE_OS_HALT DATA_NO_SPACE schema 3: no room")
            return ok
        self.tool.carrier.Systemd.start = start_halted
        try:
            self.assertEqual(self.install(self.bundle(B)), 1)
        finally:
            self.tool.carrier.Systemd.start = real_start
        self.assertIn("halted", self.last()["message"])
        self.assertEqual(self.link("current"), A)

    def test_first_install_unhealthy_stays_off(self):
        self.write(self.state(f"broken-{A}"), "")
        self.assertEqual(self.install(self.bundle(A)), 1)
        self.assertEqual(self.last()["result"], "failed")
        self.assertIsNone(self.link("current"))
        self.assertEqual(self.service(), "inactive")
        self.assertEqual(self.installed(), [])

    def test_rollback(self):
        self.install(self.bundle(A))
        self.install(self.bundle(B))
        self.assertEqual(self.tool.main(["mowbite-update", "rollback"]), 0)
        self.assertEqual((self.link("current"), self.link("previous")), (A, B))

    def test_rollback_to_a_kept_revision(self):
        for rev in (A, B, C):
            self.install(self.bundle(rev))
        self.assertEqual(self.tool.main(["mowbite-update", "rollback", "os", A]), 0)
        self.assertEqual([self.link(name) for name in ("current", "previous", "before_previous")], [A, C, B])
        self.assertEqual(self.tool.main(["mowbite-update", "rollback", "os", D]), 1)
        self.assertEqual(self.link("current"), A)

    def test_rollback_without_previous(self):
        self.install(self.bundle(A))
        self.assertEqual(self.tool.main(["mowbite-update", "rollback"]), 1)
        self.assertEqual(self.link("current"), A)

    def test_same_revision_again(self):
        self.install(self.bundle(A))
        path = self.bundle(B)
        self.install(path)
        self.assertEqual(self.install(path), 1)
        self.assertEqual(self.last()["reason"], "OLD_SERIAL")
        self.assertEqual((self.link("current"), self.link("previous")), (B, A))

    def test_leftovers_of_a_power_cut(self):
        self.install(self.bundle(A))
        opt = os.path.join(self.prefix, "opt/mowbite")
        os.makedirs(os.path.join(opt, f".{B}.partial/{B}/install"))
        os.symlink(B, os.path.join(opt, "current.new"))
        self.assertEqual(self.install(self.bundle(B)), 0)
        self.assertEqual((self.link("current"), self.link("previous")), (B, A))
        self.assertEqual(self.installed(), [A, B, "current", "previous"])

    def test_stop_before_switch(self):
        self.install(self.bundle(A))
        self.install(self.bundle(B))
        with open(self.state("systemctl.log")) as f:
            calls = [line.split()[0] for line in f if line.split()[0] not in ("is-active", "show")]
        self.assertEqual(calls[-3:], ["stop", "reset-failed", "start"])

    def test_no_pending_after_switches(self):
        self.install(self.bundle(A))
        self.write(self.state(f"broken-{B}"), "")
        self.install(self.bundle(B))
        self.assertNotIn("pending", self.installed())

    # Killed (or power cut) while it waits for the health of the new installation.
    def killed_during_health(self, rev, path=None):
        def killed(health, since, progress):
            raise SystemExit("killed")
        real = self.tool.installer.Health.wait_healthy
        self.tool.installer.Health.wait_healthy = killed
        try:
            self.install(path or self.bundle(rev))
        finally:
            self.tool.installer.Health.wait_healthy = real
        self.tool = self.load()

    def test_killed_during_health_recovers(self):
        self.install(self.bundle(A))
        self.killed_during_health(B)
        self.assertEqual(self.link("current"), B)
        self.assertIn("pending", self.installed())
        self.assertEqual(self.install(self.bundle(C)), 1)
        self.assertEqual(self.last()["reason"], "UNFINISHED")
        self.assertEqual(self.tool.main(["mowbite-update", "recover"]), 0)
        self.assertEqual(self.link("current"), A)
        self.assertNotIn("pending", self.installed())
        self.assertEqual(self.service(), "active")
        self.assertEqual(self.last()["reason"], "INTERRUPTED")
        self.assertEqual(self.install(self.bundle(C)), 0)
        self.assertEqual(self.installed(), [A, C, "current", "previous"])

    def test_cut_off_twice_blocks(self):
        self.install(self.bundle(A))
        path = self.bundle(B)
        for _ in range(2):
            self.killed_during_health(B, path)
            self.tool.main(["mowbite-update", "recover"])
        with open(os.path.join(self.prefix, "var/lib/mowbite-host/update.json")) as f:
            blocked = json.load(f)["components"]["os"]["blocked"]
        self.assertEqual(blocked[B]["reason"], "INTERRUPTED")
        self.assertEqual(blocked[B]["result"], "failed")

    def test_recover_at_boot_keeps_service_off(self):
        self.install(self.bundle(A))
        self.killed_during_health(B)
        self.write(self.state("service"), "inactive")
        self.assertEqual(self.tool.main(["mowbite-update", "recover"]), 0)
        self.assertEqual(self.link("current"), A)
        self.assertEqual(self.service(), "inactive")

    def test_recover_first_install_turns_off(self):
        self.killed_during_health(A)
        self.assertEqual(self.tool.main(["mowbite-update", "recover"]), 0)
        self.assertIsNone(self.link("current"))
        self.assertEqual(self.service(), "inactive")

    def test_prune_keeps_pending(self):
        self.install(self.bundle(A))
        self.install(self.bundle(B))
        self.killed_during_health(C)
        self.tool.make(self.prefix, False).installer.prune()
        self.assertEqual(self.installed(), [A, B, C, "current", "pending", "previous"])

    def test_recover_without_pending(self):
        self.install(self.bundle(A))
        self.assertEqual(self.tool.main(["mowbite-update", "recover"]), 0)
        self.assertEqual(self.link("current"), A)

    def test_locked_by_the_host(self):
        import fcntl
        os.makedirs(os.path.join(self.prefix, "run"), exist_ok=True)
        with open(os.path.join(self.prefix, "run/mowbite-host.lock"), "w") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            self.assertEqual(self.install(self.bundle(A)), 1)
        self.assertIsNone(self.link("current"))

    # sign-bundle.sh with its state, the signers of this mower and a gate folder in the test folder.
    def sign(self, path, answer="y", yes=False):
        signers = os.path.join(self.prefix, "etc/mowbite/allowed_signers")
        env = {**self.env, "MOWBITE_SIGN_STATE": os.path.join(self.root, "sign"), "MOWBITE_SIGNERS": signers,
               "MOWBITE_GATE": os.path.join(self.root, "gate")}
        return subprocess.run([SIGN, *(["--yes"] if yes else []), path, self.key], input=answer + "\n", env=env,
                              capture_output=True, text=True, timeout=30)

    # --yes asks nothing and signs only with an ok gate result of the commit.
    def test_sign_without_asking_needs_the_gate(self):
        os.makedirs(os.path.join(self.root, "gate"))
        path = self.bundle(B, serial=2000)
        os.remove(path + ".sig")
        self.assertEqual(self.sign(path, "y", yes=True).returncode, 1)
        self.write(os.path.join(self.root, "gate", "bbbbbbb.json"),
                   json.dumps({"commit": B, "ok": False, "updated": "now", "steps": {"gtest": {"ok": False}}}))
        self.assertEqual(self.sign(path, "y", yes=True).returncode, 1)
        self.assertFalse(os.path.exists(path + ".sig"))
        self.write(os.path.join(self.root, "gate", "bbbbbbb.json"),
                   json.dumps({"commit": B, "ok": True, "updated": "now", "steps": {"gtest": {"ok": True}}}))
        signed = self.sign(path, "n", yes=True)
        self.assertEqual(signed.returncode, 0, signed.stderr)
        self.assertEqual(self.install(path), 0)

    # The gate file has as many digits as git needs for the commit; a result of another commit does not count.
    def test_sign_finds_the_gate_by_the_commit(self):
        commit = B + "0123456789abc"
        meta = {"format": 2, "component": "os", "revision": B, "commit": commit, "serial": 2000, "base": 1,
                "min_app": "1.4.0", "runtime_packages": [], "api": 15}
        path = self.bundle(B, meta=meta)
        os.remove(path + ".sig")

        def gate(name, noted, ok):
            self.write(os.path.join(self.root, "gate", name),
                       json.dumps({"commit": noted, "ok": ok, "updated": "now", "steps": {}}))

        gate(B + "0-old.json", B + "0", True)
        gate(B + "1.json", B + "1", True)
        self.assertIn("test gate: NO RESULT for " + B, self.sign(path, yes=True).stdout)
        gate(B + ".json", B + "1", True)
        refused = self.sign(path, yes=True)
        self.assertEqual(refused.returncode, 1)
        self.assertIn(f"NO RESULT, the file is of commit {B}1", refused.stdout)
        # The longer name counts before the shorter one.
        gate(B + ".json", B, True)
        gate(B + "0.json", B + "0", False)
        refused = self.sign(path, yes=True)
        self.assertEqual(refused.returncode, 1)
        self.assertIn("test gate: NOT OK", refused.stdout)
        self.assertFalse(os.path.exists(path + ".sig"))
        gate(B + "0.json", B + "0", True)
        signed = self.sign(path, yes=True)
        self.assertEqual(signed.returncode, 0, signed.stderr)
        self.assertEqual(self.install(path), 0)

    # It shows the bundle and the gate result, signs only on y and refuses a serial not newer than the last.
    def test_sign_newer_serials_only(self):
        os.makedirs(os.path.join(self.root, "gate"))
        self.write(os.path.join(self.root, "gate", "bbbbbbb.json"),
                   json.dumps({"commit": B, "ok": False, "updated": "now", "steps": {"chk:update": {"ok": False}}}))
        path = self.bundle(B, serial=2000)
        os.remove(path + ".sig")
        self.assertEqual(self.sign(path, "n").returncode, 1)
        self.assertFalse(os.path.exists(path + ".sig"))
        signed = self.sign(path)
        self.assertEqual(signed.returncode, 0, signed.stderr)
        self.assertIn("test gate: NOT OK", signed.stdout)
        self.assertIn("FAIL chk:update", signed.stdout)
        self.assertEqual(self.install(path), 0)
        # The same serial again, and an older one, are refused before any question.
        older = self.bundle(A, serial=1999)
        for again in (path, older):
            refused = self.sign(again)
            self.assertEqual(refused.returncode, 1)
            self.assertIn("is not newer than 2000", refused.stderr)
        self.assertIn("test gate: NO RESULT", self.sign(self.bundle(C, serial=2001), "n").stdout)

    # A bundle of the host has no version and no api: its base is shown.
    def test_sign_host_bundle(self):
        meta = {"format": 2, "component": "host", "revision": D, "commit": D, "serial": 3000, "base": 1}
        path = self.bundle(D, component="host", meta=meta, extra={f"{D}/mowbite_host/__init__.py": b""})
        os.remove(path + ".sig")
        signers = os.path.join(self.prefix, "etc/mowbite/allowed_signers")
        with open(signers) as f:
            line = f.read()
        self.write(signers, line.replace('mowbite-app"', 'mowbite-app,mowbite-host"'))
        signed = self.sign(path)
        self.assertEqual(signed.returncode, 0, signed.stderr)
        self.assertIn("component host", signed.stdout)
        self.assertIn("base 1", signed.stdout)
        self.assertTrue(os.path.exists(path + ".sig"))

    # Nothing names mowbite-base in the list of the mowers: the key for mowbite-host signs it, any other does not.
    def test_sign_a_base_system(self):
        said = {"schema": 1, "id": "a" * 12, "platform": "tron", "base": 3, "serial": 4000, "host": 1, "space": 1}
        path = os.path.join(self.root, f"mowbite-base-{said['id']}.tar")
        with tarfile.open(path, "w") as tar:
            for name, data in (("base.json", json.dumps(said).encode()), ("files.list", b"x"), ("root.tar.gz", b"x")):
                info = tarfile.TarInfo(name)
                info.size = len(data)
                tar.addfile(info, io.BytesIO(data))
        refused = self.sign(path)
        self.assertEqual(refused.returncode, 1)
        self.assertIn("does not hold for allowed_signers", refused.stderr)
        self.assertFalse(os.path.exists(os.path.join(self.root, "sign", "base.serial")))
        signers = os.path.join(self.prefix, "etc/mowbite/allowed_signers")
        with open(signers) as f:
            line = f.read()
        self.write(signers, line.replace('mowbite-app"', 'mowbite-app,mowbite-host"'))
        signed = self.sign(path)
        self.assertEqual(signed.returncode, 0, signed.stderr)
        self.assertIn(f"component base, revision {said['id']}", signed.stdout)
        self.assertIn("version 3, platforms tron", signed.stdout)
        with open(os.path.join(self.root, "sign", "base.serial")) as f:
            self.assertEqual(f.read(), "4000\n")


class BundleToolsTest(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp(prefix="mowbite-bundle-")
        self.addCleanup(shutil.rmtree, self.root)

    # The probe export with entries replaced or added, and links.
    def zip(self, entries, links=()):
        path = os.path.join(self.root, "web.zip")
        probe(path)
        with zipfile.ZipFile(path) as archive:
            files = {name: archive.read(name) for name in archive.namelist()}
        with zipfile.ZipFile(path, "w") as archive:
            for name, text in {**files, **entries}.items():
                archive.writestr(name, text)
            for name in links:
                info = zipfile.ZipInfo(name)
                info.external_attr = (0o120777 << 16)
                archive.writestr(info, "index.html")
        return path

    # A zip that leaves its folder, brings links or .gz files, or an app.json not of the app is refused, nothing kept.
    def test_export_refuses(self):
        cases = {"../x": ({"../x": "x"}, ()), "/etc/x": ({"/etc/x": "x"}, ()), "link": ({}, ("guide/a.html",)),
                 ".gz": ({"index.html.gz": "x"}, ()),
                 "owner": ({"app.json": json.dumps({"schema": 1, "owner": "other"})}, ())}
        for case, (entries, links) in cases.items():
            with self.subTest(case), self.assertRaises(app_export.Refused):
                out = os.path.join(self.root, "out")
                try:
                    app_export.export(self.zip(entries, links), out)
                finally:
                    self.assertFalse(os.path.exists(out))
        good = os.path.join(self.root, "good.zip")
        probe(good, version="1.5.0", api_min=14, api_max=15)
        for checks in ({"sha": "0" * 64}, {"version": "1.6.0"}, {"min_app": "1.6.0"}, {"api": 16}, {"api": 13}):
            with self.subTest(checks), self.assertRaises(app_export.Refused):
                app_export.export(good, os.path.join(self.root, "out"), **checks)
        fields = app_export.export(good, os.path.join(self.root, "out"), sha=app_export.sha256(good),
                                   version="1.5.0", min_app="1.4.0-beta.20", api=15)
        self.assertEqual(fields["api"], {"min": 14, "max": 15})

    # With break in app.json the export goes with an OS of that break and api at least min, max is shown only;
    # without, api within min..max whatever the break of the OS.
    def test_app_export_break(self):
        def export(name, os_api, os_break, **app):
            path = os.path.join(self.root, f"{name}.zip")
            probe(path, **app)
            out = os.path.join(self.root, name)
            shutil.rmtree(out, ignore_errors=True)
            return app_export.export(path, out, api=os_api, api_break=os_break)
        with_break = {"api_min": 14, "api_max": 15, "api_break": 1}
        self.assertEqual(export("a", 16, 1, **with_break)["api"], {"min": 14, "max": 15, "break": 1})
        self.assertEqual(export("b", 14, 1, api_min=14, api_max=None, api_break=1)["api"], {"min": 14, "break": 1})
        self.assertEqual(export("c", 15, 2, api_min=14, api_max=15)["api"], {"min": 14, "max": 15})
        # An OS without x-api-break: the range with max.
        self.assertEqual(export("d", 15, None, **with_break)["api"], {"min": 14, "max": 15, "break": 1})
        for api, api_break, app, why in ((13, 1, with_break, "too old"), (16, 2, with_break, "another break"),
                                         (16, None, with_break, "app is too old"),
                                         (15, None, {**with_break, "api_max": None}, "OS that is installed is too old"),
                                         (16, 1, {"api_min": 14, "api_max": 15}, "too old"),
                                         (16, 1, {**with_break, "api_break": "1"}, "missing or wrong"),
                                         (16, 1, {**with_break, "api_max": None, "api_min": None},
                                          "missing or wrong")):
            with self.subTest(api=api, api_break=api_break, app=app):
                with self.assertRaisesRegex(app_export.Refused, why):
                    export("x", api, api_break, **app)
        # The command line takes api and break from x-api and x-api-break of the schema.
        schema = os.path.join(self.root, "api.schema.json")
        path = os.path.join(self.root, "cli.zip")
        probe(path, **with_break)
        for x_break, rc in ((1, 0), (2, 1)):
            with open(schema, "w") as f:
                json.dump({"x-api": 16, "x-api-break": x_break}, f)
            out = os.path.join(self.root, f"cli-{x_break}")
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(app_export.main(["export", path, out, "--api-schema", schema]), rc)

    def planner(self, contract=None, where="python"):
        base = os.path.join(self.root, "install")
        share = os.path.join(base, "mowbite_planner", "share", "mowbite_planner")
        os.makedirs(share)
        with open(os.path.join(share, "package.xml"), "w") as f:
            f.write("<package><name>mowbite_planner</name><version>2.1.0</version></package>")
        if contract is not None:
            folder = share if where == "share" else os.path.join(
                base, "mowbite_planner", "lib", "python3.12", "site-packages", "mowbite_planner")
            os.makedirs(folder, exist_ok=True)
            with open(os.path.join(folder, "contract.json"), "w") as f:
                f.write(json.dumps(contract))
        return base

    def test_planner_meta(self):
        terms = {"interface": 2, "files_version": 1, "requires": {"python": "3.8", "shapely": "2.0.3"}}
        self.assertEqual(planner_meta.read(self.planner(terms)), {"version": "2.1.0", **terms})
        shutil.rmtree(os.path.join(self.root, "install"))
        self.assertEqual(planner_meta.read(self.planner(terms, where="share"))["interface"], 2)
        shutil.rmtree(os.path.join(self.root, "install"))
        base = self.planner()
        self.assertEqual(planner_meta.read(base), {"version": "2.1.0"})
        with self.assertRaises(planner_meta.Refused):
            planner_meta.read(base, contract=True)
        shutil.rmtree(base)
        with self.assertRaises(planner_meta.Refused):
            planner_meta.read(self.planner({"interface": 1, "files_version": 1, "requires": ["numpy>=1.17"]}))


# gh for publish.py: releases as folders of $GH_STORE, .prerelease marks a pre-release.
GH = """#!/bin/sh
s="$GH_STORE"
echo "$*" >> "$s.log"
[ "$1" = release ] || exit 2
cmd=$2; tag=$3; shift 3
case $cmd in
  view) [ -d "$s/$tag" ];;
  create) [ -d "$s/$tag" ] && { echo "release $tag exists" >&2; exit 1; }
    mkdir -p "$s/$tag"; for a; do [ -f "$a" ] && cp "$a" "$s/$tag/"; done
    case " $* " in *" --prerelease "*) touch "$s/$tag/.prerelease";; esac; true;;
  upload) [ -d "$s/$tag" ] || exit 1; for a; do [ -f "$a" ] && cp "$a" "$s/$tag/"; done; true;;
  download) [ -d "$s/$tag" ] || exit 1; d=; p=
    while [ $# -gt 0 ]; do case $1 in -D) d=$2; shift;; -p) p="$p $2"; shift;; esac; shift; done
    for f in $p; do cp "$s/$tag/$f" "$d/" || exit 1; done;;
  edit) [ -d "$s/$tag" ] || exit 1; case " $* " in *" --prerelease=false "*) rm -f "$s/$tag/.prerelease";; esac;;
  *) exit 2;;
esac
"""


# The revision number n of a row that starts with first.
def rev(first, n):
    return f"{first}{n:011x}"


class PublishTest(Base):
    """publish.py against the gh above, then the net origin of mowbite-host reading what it published."""

    def setUp(self):
        super().setUp()
        self.store = os.path.join(self.root, "releases")
        os.makedirs(self.store)
        self.write(os.path.join(self.root, "bin", "gh"), GH, 0o755)
        signers = os.path.join(self.root, "allowed_signers")
        with open(self.key + ".pub") as f:
            public = " ".join(f.read().split()[:2])
        self.write(signers, f'mowbite namespaces="mowbite-os,mowbite-app,mowbite-index" {public}\n')
        os.environ.update(GH_STORE=self.store, MOWBITE_SIGNERS=signers,
                          MOWBITE_PUBLISH_LOCK=os.path.join(self.root, "publish.lock"))

    NOTES = {"de": "Fährt leiser.\nHält kürzer.", "en": "Drives quieter.\nStops for less."}

    def notes(self, notes=None, name="notes.json"):
        path = os.path.join(self.root, name)
        self.write(path, json.dumps(notes or self.NOTES))
        return path

    # publish.py with args; an OS among them gets the notes it needs.
    def publish(self, *args, notes=True):
        system = any(os.path.basename(arg).startswith(("mowbite-os-", "os-")) for arg in args)
        if notes and system and not {"--image", "--base", "--notes"} & set(args):
            args = ("--notes", self.notes(), *args)
        return subprocess.run([sys.executable, "-I", PUBLISH, *args], capture_output=True, text=True)

    def index(self):
        with open(os.path.join(self.store, "index", "index.json")) as f:
            return json.load(f)

    # What the net origin of a mower takes from the published releases in channel.
    def taken(self, channel):
        sys.path.insert(0, HOST_LIB)
        from mowbite_host import net, paths
        where = paths.Paths(os.path.join(self.root, "mower"))
        os.makedirs(os.path.dirname(where.signers), exist_ok=True)
        shutil.copyfile(os.environ["MOWBITE_SIGNERS"], where.signers)

        def fetch(url, path, limit, seconds, progress=None):
            shutil.copyfile(os.path.join(self.store, url[len(net.BASE):]), path)
        origin = net.Net(where, fetch=fetch)
        result = origin.refresh(channel, 0, lambda component: 0)
        return result, sorted((c["component"], c["revision"]) for c in origin.candidates(channel))

    def test_publish_and_take(self):
        os_bundle, app_bundle = self.bundle(A), self.bundle(B, component="app")
        done = self.publish(self.key, os_bundle, app_bundle)
        self.assertEqual(done.returncode, 0, done.stderr)
        index = self.index()
        self.assertEqual(sorted(e["url"] for e in index["bundles"]),
                         [f"app-{B}/mowbite-app-{B}.tar.gz", f"os-{A}/mowbite-os-{A}.tar.gz"])
        self.assertEqual({e["channel"] for e in index["bundles"]}, {"preview"})
        self.assertEqual(sorted(e["release"] for e in index["bundles"]), [f"app-{B}", f"os-{A}"])
        # One bundle per line, each line whole JSON once its comma is gone: the updater reads it without a parser.
        with open(os.path.join(self.store, "index", "index.json")) as f:
            lines = [line.rstrip(",\n") for line in f if line.startswith('{"component"')]
        self.assertEqual(sorted(json.loads(line)["release"] for line in lines), [f"app-{B}", f"os-{A}"])
        self.assertTrue(os.path.exists(os.path.join(self.store, f"os-{A}", ".prerelease")))
        result, taken = self.taken("preview")
        self.assertEqual((result["result"], taken), ("ok", [("app", B), ("os", A)]))
        self.assertEqual(self.taken("stable")[1], [])

    def test_serial_rises_and_twice_is_refused(self):
        a = self.bundle(A)
        self.assertEqual(self.publish(self.key, a).returncode, 0)
        first = self.index()["serial"]
        self.assertNotEqual(self.publish(self.key, a).returncode, 0)
        self.assertEqual(self.index()["serial"], first)
        self.assertEqual(self.publish(self.key, self.bundle(B)).returncode, 0)
        self.assertGreater(self.index()["serial"], first)

    def test_promote(self):
        self.assertEqual(self.publish(self.key, self.bundle(A)).returncode, 0)
        done = self.publish("--promote", self.key, f"os-{A}")
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertEqual([e["channel"] for e in self.index()["bundles"]], ["stable"])
        self.assertFalse(os.path.exists(os.path.join(self.store, f"os-{A}", ".prerelease")))
        self.assertEqual(self.taken("stable")[1], [("os", A)])

    def test_an_os_says_what_it_brings(self):
        a, b = self.bundle(A), self.bundle(B)
        self.assertIn("an OS needs them", self.publish(self.key, a, notes=False).stderr)
        self.assertIn("belong to one OS", self.publish(self.key, a, b).stderr)
        self.assertIn("belong to one OS",
                      self.publish("--notes", self.notes(), self.key, self.bundle(C, component="app")).stderr)
        for bad in ({"de": "Neu."}, {"de": "Neu.", "en": " "}, {"de": "Neu.", "en": "x" * 1001},
                    {"de": "Neu.", "en": "New.", "fr": "Neuf."}, {"de": "Neu.", "en": 5}, {"de": "Neu.", "en": "a\tb"}):
            done = self.publish("--notes", self.notes(bad), self.key, a)
            self.assertEqual(done.returncode, 1, bad)
        self.assertFalse(os.path.exists(os.path.join(self.store, f"os-{A}")))
        self.assertEqual(self.publish(self.key, a).returncode, 0)
        self.assertEqual(self.index()["bundles"][0]["notes"], self.NOTES)
        # Stable users come from an older one: the text is written anew for them.
        self.assertIn("an OS needs them", self.publish("--promote", self.key, f"os-{A}", notes=False).stderr)
        self.assertEqual(self.index()["bundles"][0]["channel"], "preview")
        new = {"de": "Alles seit Mai.", "en": "All since May."}
        done = self.publish("--promote", "--notes", self.notes(new), self.key, f"os-{A}")
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertEqual([(e["channel"], e["notes"]) for e in self.index()["bundles"]], [("stable", new)])

    # Bundles of component of the revisions rev(first, n): one more than the index keeps of a channel.
    def previews(self, component, first):
        return [self.bundle(rev(first, n), component=component) for n in range(11)]

    # An OS that brings an app.
    def os_with_app(self, os_rev, app_rev):
        self.serial += 1
        return self.bundle(os_rev, meta={
            "format": 2, "component": "os", "revision": os_rev, "commit": os_rev, "serial": self.serial, "base": 1,
            "runtime_packages": [], "bundled": {"app": {"revision": app_rev, "version": "1.5.0", "serial": 1}}})

    def listed(self, component):
        return sorted(e["revision"] for e in self.index()["bundles"] if e["component"] == component)

    # The published index with change(entry) applied to each entry, signed again.
    def change_index(self, change):
        index = self.index()
        for entry in index["bundles"]:
            change(entry)
        path = os.path.join(self.store, "index", "index.json")
        self.write(path, json.dumps(index))
        os.remove(path + ".sig")
        subprocess.run(["ssh-keygen", "-q", "-Y", "sign", "-f", self.key, "-n", "mowbite-index", path],
                       check=True, capture_output=True, stdin=subprocess.DEVNULL, timeout=30)

    def test_newer_previews_drop_no_stable_release_and_no_app_an_os_brings(self):
        done = self.publish("--stable", self.key, self.os_with_app(A, rev("a", 1)))
        self.assertEqual(done.returncode, 0, done.stderr)
        for bundles in ([self.bundle(rev("a", n), component="app") for n in (1, 2, 3)],
                        [self.os_with_app(rev("e", 0), rev("a", 3))], *([path] for path in self.previews("os", "b")),
                        [self.os_with_app(B, rev("a", 2))], self.previews("app", "c")):
            done = self.publish(self.key, *bundles)
            self.assertEqual(done.returncode, 0, done.stderr)
        self.assertEqual(self.listed("os"), sorted([A, B, *(rev("b", n) for n in range(2, 11))]))
        self.assertEqual(self.listed("app"), [rev("a", 1), rev("a", 2), *(rev("c", n) for n in range(1, 11))])
        self.assertEqual(self.taken("preview")[1], [("app", rev("c", 10)), ("os", B)])
        self.assertEqual(self.taken("stable")[1], [("os", A)])

    def test_an_os_from_before_names_what_it_brings_once_it_is_stable(self):
        done = self.publish(self.key, self.bundle(rev("a", 1), component="app"), self.os_with_app(A, rev("a", 1)))
        self.assertEqual(done.returncode, 0, done.stderr)
        # The index as it was written before: its entries do not tell.
        self.change_index(lambda entry: entry.pop("brings", None))
        release = os.path.join(self.store, f"os-{A}", f"mowbite-os-{A}.tar.gz")
        os.rename(release, release + ".kept")
        self.write(release, "other")
        self.assertIn(f"release os-{A} holds another", self.publish("--promote", self.key, f"os-{A}").stderr)
        self.assertEqual({e["channel"] for e in self.index()["bundles"]}, {"preview"})
        os.replace(release + ".kept", release)
        done = self.publish("--promote", self.key, f"os-{A}")
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertEqual(self.publish(self.key, *self.previews("app", "c")).returncode, 0)
        self.assertIn(rev("a", 1), self.listed("app"))

    def test_an_index_larger_than_its_readers_take_is_refused(self):
        self.assertEqual(self.publish(self.key, self.bundle(A)).returncode, 0)
        self.change_index(lambda entry: entry.update(version="1" * 262144))
        self.assertIn("more than 262144", self.publish(self.key, self.bundle(B)).stderr)
        self.assertEqual(self.listed("os"), [A])

    def test_listed_takes_a_release_that_is_there_with_the_same_file(self):
        a = self.bundle(A, component="app")
        self.write(os.path.join(self.store, f"app-{A}", f"mowbite-app-{A}.tar.gz"), "other")
        done = self.publish("--listed", self.key, a)
        self.assertNotEqual(done.returncode, 0)
        self.assertIn("another", done.stderr)
        shutil.copy(a, os.path.join(self.store, f"app-{A}"))
        done = self.publish("--listed", self.key, a)
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertEqual([e["release"] for e in self.index()["bundles"]], [f"app-{A}"])
        self.assertNotEqual(self.publish("--listed", self.key, self.bundle(B, component="app")).returncode, 0)
        self.assertNotEqual(self.publish("--listed", self.key, a).returncode, 0)

    def test_an_index_that_broke_off_is_put_up_again(self):
        self.assertIn("no index of a last publish", self.publish("--restore").stderr)
        self.assertEqual(self.publish(self.key, self.bundle(A)).returncode, 0)
        before = os.path.join(self.root, "before")
        shutil.copytree(os.path.join(self.store, "index"), before)
        self.assertEqual(self.publish(self.key, self.bundle(B)).returncode, 0)
        serial = self.index()["serial"]
        # There and as new: nothing to put up.
        self.assertNotEqual(self.publish("--restore").returncode, 0)
        # The new signature is up, the index still the one before.
        shutil.copy(os.path.join(before, "index.json"), os.path.join(self.store, "index"))
        self.assertIn("does not hold", self.publish(self.key, self.bundle(C)).stderr)
        done = self.publish("--restore")
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertEqual(self.index()["serial"], serial)
        self.assertEqual(self.taken("preview")[1], [("os", B)])
        os.remove(os.path.join(self.store, "index", "index.json"))
        self.assertEqual(self.publish("--restore").returncode, 0)
        self.assertEqual(self.index()["serial"], serial)
        self.assertNotEqual(self.publish(self.key).returncode, 0)

    def test_a_base_system_is_listed_for_the_installer_only(self):
        self.assertEqual(self.publish(self.key, self.bundle(A)).returncode, 0)
        for tag, sidecar in (("tron-base-10b", {"platform": "tron", "base": 2}),
                             ("tron-base-bad", {"platform": "tron", "base": 0}),
                             ("other-base-1", {"platform": "tron", "base": 1})):
            os.makedirs(os.path.join(self.store, tag))
            self.write(os.path.join(self.store, tag, "base.json"), json.dumps(sidecar))
            self.write(os.path.join(self.root, tag + ".json"), json.dumps(sidecar))

        def base(tag, built=None):
            return self.publish("--base", self.key, f"{tag}={os.path.join(self.root, (built or tag) + '.json')}")
        # The index signs the sum of the one that was built here, never of whatever the release holds.
        self.write(os.path.join(self.root, "other.json"), json.dumps({"platform": "tron", "base": 2, "more": 1}))
        self.assertIn("another base.json", base("tron-base-10b", "other").stderr)
        self.assertNotEqual(self.publish("--base", self.key, "tron-base-10b").returncode, 0)
        done = base("tron-base-10b")
        self.assertEqual(done.returncode, 0, done.stderr)
        for bad in ("tron-base-bad", "other-base-1", "tron-base-10b", "tron-base-none"):
            self.assertNotEqual(base(bad).returncode, 0, bad)
        base = [e for e in self.index()["bundles"] if e["component"] == "tron-base"]
        self.assertEqual([(e["revision"], e["base"], e["url"]) for e in base], [("10b", 2, "tron-base-10b/base.json")])
        with open(os.path.join(self.store, "index", "index.json")) as f:
            lines = [line.rstrip(",\n") for line in f if line.startswith('{"component"')]
        self.assertEqual(sorted(json.loads(line)["release"] for line in lines), [f"os-{A}", "tron-base-10b"])
        result, taken = self.taken("preview")
        self.assertEqual((result["result"], taken), ("ok", [("os", A)]))

    # An OS for the Tron in the index, docker answering for image as for a list of images (answer: instead of it).
    def os_with_image(self, answer=None):
        meta = {"format": 2, "component": "os", "revision": R, "commit": R + "0" * 28, "serial": 5, "base": 1,
                "runtime_packages": [], "platforms": ["tron"]}
        self.assertEqual(self.publish(self.key, self.bundle(R, meta=meta)).returncode, 0)
        labels = {"org.opencontainers.image.revision": R + "0" * 28, "mowbite.min_app": "1.4.0",
                  "mowbite.xcore.firmware.major": "1", "mowbite.xcore.services": "MowerService:2,3"}
        if answer is None:
            answer = {f"linux/{arch}": {"architecture": arch, "os": "linux", "config": {"Labels": labels}}
                      for arch in ("amd64", "arm64")}
        self.write(os.path.join(self.root, "docker.json"), json.dumps(answer))
        docker = os.path.join(self.root, "bin", "docker")
        self.write(docker, '#!/bin/sh\n[ "$3 $4" = "inspect $IMAGE" ] && cat "$(dirname "$0")/../docker.json"\n', 0o755)
        os.environ.update(DOCKER=docker, IMAGE=IMAGE)
        return labels

    # A copy of the models of the repo with change(folder) applied.
    def models(self, change=lambda folder: None):
        folder = os.path.join(self.root, "models")
        shutil.rmtree(folder, ignore_errors=True)
        shutil.copytree(MODELS, folder)
        change(folder)
        return folder

    def test_an_image_and_its_models_join_the_entry_of_the_os(self):
        self.os_with_image()
        done = self.publish("--image", self.key, f"os-{R}", IMAGE, MODELS)
        self.assertEqual(done.returncode, 0, done.stderr)
        entry, = self.index()["bundles"]
        self.assertEqual((entry["image"], entry["platforms"], entry["channel"]), (IMAGE, ["tron", "nx60i"], "preview"))
        # The line as the MowBite Updater reads it: the OS, its platforms, release, serial and image.
        with open(os.path.join(self.store, "index", "index.json")) as f:
            line, = [line for line in f if re.match(r' *\{"component": *"os"', line)]
        for pattern in (r'"platforms": *\["tron","nx60i"\]', rf'"release": *"os-{R}"', r'"serial": *5[,}]',
                        rf'"image": *"{re.escape(IMAGE)}"'):
            self.assertRegex(line, pattern)
        release = os.path.join(self.store, f"os-{R}")
        with open(os.path.join(release, "models.txt")) as f:
            key, *fields = [line for line in f if not line.startswith("#")][0].split()
        self.assertEqual((key, fields[:2]), ("nx60i", ["platform=nx60i", "confirm=owner"]))
        # A model per line, with the picture of the release.
        with open(os.path.join(release, "models.json")) as f:
            text = f.read()
        line, = [line for line in text.splitlines() if re.match(r'"nx60i": *\{.*\},?$', line)]
        model = json.loads(text)["nx60i"]
        with open(os.path.join(release, "nx60i.svg"), "rb") as f:
            picture = f.read()
        self.assertEqual(model["image"], {"type": "image/svg+xml", "sha256": hashlib.sha256(picture).hexdigest(),
                                          "bytes": len(picture)})
        self.assertTrue(model["texts"]["en"]["name"] and model["texts"]["de"]["name"])
        # The compose file of the mower pulls from the repo the index names.
        with open(os.path.join(MODELS, "..", "nx60i.compose.yaml")) as f:
            self.assertIn(f"image: {IMAGE.split(':')[0]}:", f.read())
        # The Tron still takes the bundle, and the same image and models go once more.
        self.assertEqual(self.taken("preview")[1], [("os", R)])
        self.assertEqual(self.publish("--image", self.key, f"os-{R}", IMAGE, MODELS).returncode, 0)
        self.assertEqual(self.index()["bundles"][0]["platforms"], ["tron", "nx60i"])

    def test_an_image_that_is_not_the_one_of_the_release_is_refused(self):
        labels = self.os_with_image()
        arm64 = {"architecture": "arm64", "os": "linux", "config": {"Labels": labels}}
        other = {**labels, "org.opencontainers.image.revision": "f" * 40}
        for why, answer in (("not from", {"linux/arm64": {**arm64, "config": {"Labels": other}}}),
                            ("linux/arm64", {"linux/amd64": {**arm64, "architecture": "amd64"}}),
                            *((f"label {label}", {**arm64, "config": {"Labels": {k: v for k, v in labels.items()
                                                                                 if k != label}}})
                              for label in labels if label.startswith("mowbite.")),
                            ("cannot be read", "x")):
            self.write(os.path.join(self.root, "docker.json"), json.dumps(answer))
            done = self.publish("--image", self.key, f"os-{R}", IMAGE, MODELS)
            self.assertNotEqual(done.returncode, 0, why)
            self.assertIn(why, done.stderr)
        # Not public, another repo, no digest, an entry that is not there.
        self.write(os.path.join(self.root, "docker.json"), json.dumps(arm64))
        for tag, image in ((f"os-{R}", IMAGE.replace("sha256:1", "sha256:2")),
                           (f"os-{R}", IMAGE.replace("mkaaaaaay", "other")), (f"os-{R}", IMAGE.split("@")[0]),
                           (f"os-{'9' * 12}", IMAGE)):
            self.assertNotEqual(self.publish("--image", self.key, tag, image, MODELS).returncode, 0, image)
        self.assertNotIn("image", self.index()["bundles"][0])
        self.assertNotIn("models.txt", os.listdir(os.path.join(self.store, f"os-{R}")))
        # A single image for arm64 goes; another one for the same release then does not.
        self.assertEqual(self.publish("--image", self.key, f"os-{R}", IMAGE, MODELS).returncode, 0)
        os.environ["IMAGE"] = IMAGE.replace("sha256:1", "sha256:2")
        done = self.publish("--image", self.key, f"os-{R}", os.environ["IMAGE"], MODELS)
        self.assertIn("already", done.stderr)

    def test_models_the_updater_or_the_app_would_leave_out_are_refused(self):
        self.os_with_image()

        def line(text):
            return lambda folder: self.write(os.path.join(folder, "models.txt"), text + "\n")

        def said(texts):
            return lambda folder: self.write(os.path.join(folder, "models.json"), json.dumps(texts))
        good = "nx60i platform=nx60i confirm=owner HARDWARE_PLATFORM=2"
        for why, change in (
                ("fits every mower", line("nx60i platform=nx60i confirm=owner")),
                ("no confirm", line("nx60i platform=nx60i HARDWARE_PLATFORM=2")),
                ("no platform of the tree", line(good.replace("platform=nx60i", "platform=other"))),
                ("no value", line(good + " ll/board")),
                ("no field the updater reads", line(good + " board=YardForce")),
                ("a key the app drops", line(good.replace("nx60i ", "nx_60i ", 1))),
                ("twice", line(good + "\n" + good)),
                ("no model", line("# none")),
                ("no texts", said({})),
                ("no english name", said({"nx60i": {"texts": {"de": {"name": "NX60i"}}}})),
                ("a text that is no string", said({"nx60i": {"texts": {"en": {"name": "NX60i", "text": 1}}}})),
                ("a model without a line", said({"nx60i": {"texts": {"en": {"name": "a"}}},
                                                 "other": {"texts": {"en": {"name": "b"}}}})),
                ("no picture", lambda folder: os.remove(os.path.join(folder, "nx60i.svg"))),
                ("two pictures", lambda folder: self.write(os.path.join(folder, "nx60i.png"), "png")),
                ("a picture too large", lambda folder: self.write(os.path.join(folder, "nx60i.svg"), "x" * 262145))):
            done = self.publish("--image", self.key, f"os-{R}", IMAGE, self.models(change))
            self.assertNotEqual(done.returncode, 0, why)
            self.assertTrue(done.stderr.startswith("publish: "), (why, done.stderr))
        self.assertNotIn("image", self.index()["bundles"][0])
        self.assertEqual(self.publish("--image", self.key, f"os-{R}", IMAGE, self.models()).returncode, 0)

    def test_vendor_files_are_never_published(self):
        for name in ("install/share/models/x.rknn", "install/lib/librknnrt.so"):
            done = self.publish(self.key, self.bundle(A, extra={f"{A}/{name}": b"x"}))
            self.assertNotEqual(done.returncode, 0)
            self.assertIn("never published", done.stderr)
        self.assertEqual(os.listdir(self.store), [])

    def test_signed_by_another_key_publishes_nothing(self):
        done = self.publish(self.key, self.bundle(A, key=self.other_key))
        self.assertNotEqual(done.returncode, 0)
        self.assertEqual(os.listdir(self.store), [])

    # A kernel package as platform/tron/kernel/package.sh makes it, signed for namespace.
    def kernel_package(self, release, namespace="mowbite-kernel", approved=None, itb="0" * 64):
        members = {"boot.itb": b"itb", "modules.tar": b"modules"}
        members["kernel.json"] = json.dumps({
            "schema": 1, "platform": "tron", "release": release, "inputs": "x", "approved": approved or {},
            "boot_itb": {"size": 3, "sha256": itb}, "modules_tar": {"size": 7, "sha256": "0" * 64}}).encode()
        return self.signed(f"mowbite-kernel-{release}.tar.gz", "w:gz", members, namespace)

    # A base system for the app as make-update.py makes it.
    def base_package(self, revision, files=("etc/hostname",), namespace="mowbite-base"):
        said = {"schema": 1, "platform": "tron", "base": 12, "serial": 100, "host": 90, "id": revision, "space": 4096}
        rows = "".join(json.dumps([name, "file", 0o644, 0, 0, 1, "0" * 64, ""]) + "\n" for name in files)
        return self.signed(f"mowbite-base-{revision}.tar", "w", {
            "base.json": json.dumps(said).encode(), "files.list": rows.encode(), "root.tar.gz": b"root"}, namespace)

    def signed(self, name, mode, members, namespace):
        path = os.path.join(self.root, name)
        with tarfile.open(path, mode) as tar:
            for member, data in sorted(members.items()):
                info = tarfile.TarInfo(member)
                info.size = len(data)
                tar.addfile(info, io.BytesIO(data))
        if os.path.exists(path + ".sig"):
            os.remove(path + ".sig")
        subprocess.run(["ssh-keygen", "-q", "-Y", "sign", "-f", self.key, "-n", namespace, path],
                       check=True, capture_output=True, stdin=subprocess.DEVNULL, timeout=30)
        return path

    def test_a_kernel_package_is_published_by_its_release_and_build(self):
        release = "6.12.69-12-mowbite"
        package = self.kernel_package(release)
        # Not with signers that name no key for kernels, nor signed as another component.
        self.assertNotEqual(self.publish(self.key, package).returncode, 0)
        with open(os.environ["MOWBITE_SIGNERS"]) as f:
            signers = f.read()
        self.write(os.environ["MOWBITE_SIGNERS"], signers.replace("mowbite-index", "mowbite-index,mowbite-kernel"))
        self.assertNotEqual(self.publish(self.key, self.kernel_package(release, "mowbite-os")).returncode, 0)
        self.assertEqual(os.listdir(self.store), [])
        done = self.publish(self.key, self.kernel_package(release), self.bundle(A))
        self.assertEqual(done.returncode, 0, done.stderr)
        entry = next(e for e in self.index()["bundles"] if e["component"] == "kernel")
        name = f"mowbite-kernel-{release}.tar.gz"
        self.assertEqual({key: entry[key] for key in ("revision", "serial", "platforms", "url", "release", "file",
                                                      "channel")},
                         {"revision": release, "serial": 12, "platforms": ["tron"], "url": f"kernel-{release}/{name}",
                          "release": f"kernel-{release}", "file": name, "channel": "preview"})
        result, taken = self.taken("preview")
        self.assertEqual((result["result"], taken), ("ok", [("kernel", release), ("os", A)]))
        # A package that is no kernel package under that name is refused.
        other = os.path.join(self.root, "mowbite-kernel-6.12.69-13-mowbite.tar.gz")
        shutil.copyfile(self.bundle(B), other)
        self.assertNotEqual(self.publish(self.key, other).returncode, 0)

    def test_a_kernel_is_approved_for_more_trons_and_nothing_else_of_it_changes(self):
        release = "6.12.69-12-mowbite"
        with open(os.environ["MOWBITE_SIGNERS"]) as f:
            signers = f.read()
        self.write(os.environ["MOWBITE_SIGNERS"], signers.replace("mowbite-index", "mowbite-index,mowbite-kernel"))
        one, two = {"uboot": ["a"], "fdt": ["b"]}, {"uboot": ["a", "c"], "fdt": ["b", "d"]}
        # A kernel that is not published yet cannot be approved for more.
        done = self.publish("--approve", self.key, self.kernel_package(release, approved=two))
        self.assertNotEqual(done.returncode, 0)
        done = self.publish(self.key, self.kernel_package(release, approved=one), self.bundle(A))
        self.assertEqual(done.returncode, 0, done.stderr)
        self.taken("preview")
        before = self.index()

        # Another image, a Tron less, the same Trons, another signature.
        for package in ({"approved": two, "itb": "1" * 64}, {"approved": {"uboot": ["c"], "fdt": ["b", "d"]}},
                        {"approved": one}, {"approved": two, "namespace": "mowbite-os"}):
            done = self.publish("--approve", self.key, self.kernel_package(release, **package))
            self.assertNotEqual(done.returncode, 0, package)
        self.assertEqual(self.index(), before)

        path = self.kernel_package(release, approved=two)
        done = self.publish("--approve", self.key, path)
        self.assertEqual(done.returncode, 0, done.stderr)
        after = self.index()
        self.assertGreater(after["serial"], before["serial"])
        rows = [{e["component"]: e for e in index["bundles"]} for index in (before, after)]
        self.assertEqual(rows[0]["os"], rows[1]["os"])
        with open(path, "rb") as f:
            data = f.read()
        self.assertEqual({**rows[0]["kernel"], "size": len(data), "sha256": hashlib.sha256(data).hexdigest(),
                          "approved": two}, rows[1]["kernel"])
        # The mower that holds the package from before takes the new one.
        result, taken = self.taken("preview")
        self.assertEqual((result["result"], taken), ("ok", [("kernel", release), ("os", A)]))
        with open(os.path.join(self.root, "mower/userdata/mowbite-update/net", os.path.basename(path)), "rb") as f:
            self.assertEqual(f.read(), data)

    def test_a_base_system_is_published_by_its_id(self):
        revision = "0123456789ab"
        # Not with signers that name no key for the host, nor signed as another component.
        self.assertNotEqual(self.publish(self.key, self.base_package(revision)).returncode, 0)
        with open(os.environ["MOWBITE_SIGNERS"]) as f:
            signers = f.read()
        self.write(os.environ["MOWBITE_SIGNERS"], signers.replace("mowbite-index", "mowbite-index,mowbite-host"))
        self.assertNotEqual(self.publish(self.key, self.base_package(revision, namespace="mowbite-host")).returncode, 0)
        done = self.publish(self.key, self.base_package(revision, ("usr/lib/librknnrt.so",)))
        self.assertIn("files of the vendor", done.stderr)
        self.assertEqual(os.listdir(self.store), [])
        done = self.publish(self.key, self.base_package(revision))
        self.assertEqual(done.returncode, 0, done.stderr)
        entry, name = self.index()["bundles"][0], f"mowbite-base-{revision}.tar"
        self.assertEqual({key: entry[key] for key in ("component", "revision", "serial", "version", "host",
                                                      "platforms", "url", "file")},
                         {"component": "base", "revision": revision, "serial": 100, "version": "12", "host": 90,
                          "platforms": ["tron"], "url": f"base-{revision}/{name}", "file": name})
        result, taken = self.taken("preview")
        self.assertEqual((result["result"], taken), ("ok", [("base", revision)]))


@unittest.skipUnless(shutil.which("git"), "needs git")
class HostBundleTest(unittest.TestCase):
    # A mower in an older base system than that of the commit takes the host as well: that one brings the newer one in.
    def test_it_names_the_oldest_base_system_the_host_runs_in(self):
        root, repo = os.path.join(HERE, "..", "..", ".."), tempfile.mkdtemp(prefix="mowbite-host-bundle-")
        self.addCleanup(shutil.rmtree, repo)
        for path in ("LICENSE", "host/mowbite_host", MAKE_HOST, "platform/tron/bundle/pack.sh",
                     *(f"platform/tron/kernel/{name}.json" for name in ("checks", "features", "update"))):
            to = os.path.join(repo, path)
            os.makedirs(os.path.dirname(to), exist_ok=True)
            copy = shutil.copytree if os.path.isdir(os.path.join(root, path)) else shutil.copy
            copy(os.path.join(root, path), to)
        base = os.path.join(repo, "platform/tron/rootfs/files/usr/lib/mowbite/base")
        os.makedirs(os.path.dirname(base))
        with open(base, "w") as f:
            f.write("7\n")
        env = {**os.environ, "HOME": repo, "GIT_CONFIG_NOSYSTEM": "1"}
        for args in (("init", "-q"), ("add", "-A"),
                     ("-c", "user.name=t", "-c", "user.email=t@t", "commit", "-q", "-m", "t")):
            subprocess.run(["git", "-C", repo, *args], env=env, check=True)
        out = tempfile.mkdtemp(dir=repo)
        subprocess.run(["bash", os.path.join(repo, MAKE_HOST), "HEAD", out], env=env, check=True, capture_output=True)
        with tarfile.open(os.path.join(out, os.listdir(out)[0])) as tar:
            name = next(one for one in tar.getnames() if one.endswith("/bundle.json"))
            self.assertEqual(json.load(tar.extractfile(name))["base"], 1)


A, B, C, D, E = "aaaaaaa", "bbbbbbb", "ccccccc", "ddddddd", "eeeeeee"
# An OS release by the twelve places of its commit, with an image for mowers that run it with Docker.
R = "0123456789ab"
IMAGE = "ghcr.io/mkaaaaaay/mowbite-os:0123456@sha256:" + "1" * 64
MODELS = os.path.join(HERE, "..", "..", "..", "docker", "mower", "models")
PLANNER, APP, HOST = "opt/mowbite-planner", "opt/mowbite-app", "opt/mowbite-host"

if __name__ == "__main__":
    unittest.main()
