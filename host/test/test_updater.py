"""Tests of the core of mowbite-host without systemd and broker: an OS stand-in that writes its session file.

  python3 -I host/test/test_updater.py
"""
import hashlib
import http.server
import importlib.util
import io
import itertools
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

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), ".."))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "boot"))
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import support  # noqa: E402
from mowbite_host import Refused, bundle, carrier, compat, files, gate, installer, net, origin, paths, updater  # noqa: E402

A, B, C, D = "aaaaaaa", "bbbbbbb", "ccccccc", "ddddddd"


class FakeOs:
    """The carrier and the broker side of the OS: a start writes os-session.json of this boot, IDLE on the contacts;
    a hold asked for is granted into hold.json unless grant is False or next_start, its planned start, is within 1800 s;
    answer: whether the OS answers system.hold. From api 117 on it renews a hold that stands also then, leaves it where
    it grants nothing and lets only its owner change it; an older one drops it."""

    def __init__(self, where):
        self.paths = where
        self.running = False
        self.api = compat.KERNEL_API
        self.grant = True
        self.answer = False
        self.next_start = None
        self.broken = set()
        self.holds = []
        # How many releases of the hold get lost on their way.
        self.lost_releases = 0
        self.started = None
        self.starts = self.stops = 0
        # The planner the last start took: the revision active named, None for the one of the OS.
        self.planner = None
        # The state of the service when it is neither active nor inactive.
        self.state = None

    def session(self, **fields):
        record = {"state": "IDLE", "job_id": "", "boot_id": "b1", "since": 0, "clean": False, "emergency": False,
                  "charging": True, **fields}
        os.makedirs(os.path.dirname(self.paths.session), exist_ok=True)
        with open(self.paths.session, "w") as f:
            json.dump(record, f)

    def active(self):
        return self.running

    def show(self):
        return self.state or ("active" if self.running else "inactive"), None, self.started

    def restart(self):
        self.stop()
        return self.start()

    # Like os-setup it takes the planner active names, else the one of the OS.
    def start(self):
        self.running, self.state = True, None
        self.started = time.time()
        self.planner = files.link_target(os.path.join(self.paths.own_planner, "active"))
        self.starts += 1
        if not {os.readlink(self.paths.os.current), self.planner} & self.broken:
            self.session()
        return True

    def stop(self):
        if self.running:
            self.session(clean=True)
            self.stops += 1
        self.running = False

    # system.hold of a client that names owner.
    def hold(self, seconds, owner=None):
        now = int(time.time())
        stands = files.read_json(self.paths.hold) or {}
        if stands.get("until", 0) <= now:
            stands = {}
        new = self.api >= compat.KERNEL_API
        soon = self.next_start is not None and self.next_start - now <= 1800 and not (new and stands)
        if not (new and stands.get("owner") not in (None, owner)):
            if seconds > 0 and self.grant and not soon:
                stands = {"until": now + seconds, "set_at": now, **({"owner": owner} if new and owner else {})}
                files.write_json(self.paths.hold, stands)
            elif seconds == 0 or not new:
                stands = {}
                files.remove(self.paths.hold)
        return {"state": "IDLE", "sub_state": "", "is_charging": True, "emergency_reason": 0,
                "hold_until": stands.get("until", 0), "idle": self.grant and not soon, "next_start": self.next_start,
                "scheduled_start": soon}

    def request_hold(self, seconds):
        self.holds.append(seconds)
        answer = self.hold(seconds, compat.HOLD_OWNER)
        return answer if self.answer else None

    def release_hold(self):
        self.holds.append(0)
        if self.lost_releases > 0:
            self.lost_releases -= 1
            return
        self.hold(0, compat.HOLD_OWNER)


class Base(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp(prefix="mowbite-host-")
        self.paths = paths.Paths(os.path.join(self.root, "fs"))
        for folder in (*(place.opt for place in self.paths.places.values()), self.paths.inbox,
                       os.path.dirname(self.paths.signers), os.path.dirname(self.paths.boot_id),
                       os.path.dirname(self.paths.base)):
            os.makedirs(folder)
        self.write(self.paths.boot_id, "b1\n")
        self.write(self.paths.base, "1\n")
        self.write(self.paths.os_setup, "true\n")
        self.key = support.keygen(os.path.join(self.root, "key"))
        namespaces = "mowbite-os,mowbite-planner,mowbite-app,mowbite-host,mowbite-index"
        self.write(self.paths.signers, f'mowbite namespaces="{namespaces}" {support.public(self.key)}\n')
        self.fake = FakeOs(self.paths)
        health = installer.Health(self.paths, self.fake, wait=0, stable=0, every=0)
        self.updater = updater.Updater(self.paths, self.fake, health, origin.Inbox(self.paths), self.fake)
        self.updater.gate_wait = 0
        self.serial = 1000
        # A hold not granted and a closed gate are judged again within a fraction of a second.
        self.waits = updater.HOLD_WAIT, updater.GATE_EVERY, updater.RELEASE_WAIT
        updater.HOLD_WAIT, updater.GATE_EVERY, updater.RELEASE_WAIT = 0.3, 0.05, 0.2

    def tearDown(self):
        updater.HOLD_WAIT, updater.GATE_EVERY, updater.RELEASE_WAIT = self.waits
        shutil.rmtree(self.root)

    def write(self, path, text):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            f.write(text)

    def sign(self, path, namespace):
        support.sign(path, self.key, namespace)

    # A signed bundle of rev in the inbox (or folder), with a newer serial unless given; extra: more files {name:
    # bytes}, modes: {name: mode} for files not 0644.
    def bundle(self, rev, serial=None, folder=None, extra=None, component="os", modes=None, **meta):
        self.serial += 1
        path = os.path.join(folder or self.paths.inbox, f"mowbite-{component}-{rev}.tar.gz")
        common = {"format": 2, "component": component, "revision": rev, "serial": serial or self.serial}
        if component == "os":
            meta = {"base": 1, "min_app": "1.4.0", "runtime_packages": [], **meta}
        members = {f"{rev}/bundle.json": json.dumps({**common, **meta}).encode(), f"{rev}/revision": rev.encode()}
        members.update({f"{rev}/{name}": data for name, data in (extra or {}).items()})
        with tarfile.open(path, "w:gz") as tar:
            for name, data in members.items():
                info = tarfile.TarInfo(name)
                info.size = len(data)
                info.mode = (modes or {}).get(name[len(rev) + 1:], 0o644)
                tar.addfile(info, io.BytesIO(data))
        self.sign(path, f"mowbite-{component}")
        return path

    def run_update(self, *args, **kwargs):
        self.updater.start(*args, **kwargs)
        return self.updater.join()

    def blocked(self):
        return self.updater.state["components"]["os"]["blocked"]


class InboxTest(Base):
    def test_found_and_newest_available(self):
        self.bundle(A)
        self.bundle(B)
        self.updater.check()
        self.assertEqual(self.updater.status()["components"][0]["available"]["revision"], B)

    # update.status names api and api_break of an OS on offer, null when its bundle.json does not.
    def test_available_os_names_its_api(self):
        self.bundle(A)
        self.updater.check()
        self.assertEqual({k: self.updater.status()["components"][0]["available"][k] for k in ("api", "api_break")},
                         {"api": None, "api_break": None})
        self.bundle(B, api=31, api_break=1)
        self.updater.check()
        self.assertEqual({k: self.updater.status()["components"][0]["available"][k] for k in ("api", "api_break")},
                         {"api": 31, "api_break": 1})

    def test_install_from_inbox_and_prune(self):
        self.bundle(A)
        self.updater.check()
        self.assertEqual(self.run_update("os")["result"], "installed")
        self.updater.check()
        # Installed and older ones leave the inbox.
        self.assertEqual(os.listdir(self.paths.inbox), [])
        self.assertIsNone(self.updater.status()["components"][0]["available"])

    def test_at_most_two_per_component(self):
        for rev in (A, B, C):
            self.bundle(rev)
        self.updater.check()
        self.assertEqual(sorted(os.listdir(self.paths.inbox)), sorted(
            [f"mowbite-os-{B}.tar.gz", f"mowbite-os-{B}.tar.gz.sig", f"mowbite-os-{C}.tar.gz",
             f"mowbite-os-{C}.tar.gz.sig"]))

    def test_bad_signature_left_out(self):
        path = self.bundle(A)
        with open(path, "ab") as f:
            f.write(b"\0")
        self.updater.check()
        self.assertIsNone(self.updater.status()["components"][0]["available"])

    # A bundle checked before its .sig arrived is read again with it.
    def test_signature_after_the_bundle(self):
        path = self.bundle(A)
        os.rename(path + ".sig", path + ".later")
        self.updater.check()
        self.assertIsNone(self.updater.status()["components"][0]["available"])
        os.rename(path + ".later", path + ".sig")
        self.updater.check()
        self.assertEqual(self.updater.status()["components"][0]["available"]["revision"], A)

    def test_another_platform_does_not_hide_this_one(self):
        self.write(self.paths.env_files[1], "MOWBITE_PLATFORM=tron\n")
        self.bundle(A, platforms=["tron"])
        self.bundle(B, platforms=["nx60i"])
        self.updater.check()
        self.assertEqual(self.updater.status()["components"][0]["available"]["revision"], A)

    def index(self, entries, namespace="mowbite-index"):
        path = os.path.join(self.paths.inbox, origin.INDEX)
        with open(path, "w") as f:
            json.dump({"bundles": entries}, f)
        self.sign(path, namespace)

    def entry(self, path, **fields):
        with open(path, "rb") as f:
            data = f.read()
        meta = json.loads(tarfile.open(path).extractfile(
            f"{os.path.basename(path)[11:-7]}/bundle.json").read())
        return {"component": "os", "revision": meta["revision"], "serial": meta["serial"], "date": meta["serial"],
                "size": len(data), "sha256": hashlib.sha256(data).hexdigest(), "file": os.path.basename(path),
                **fields}

    def test_index(self):
        a = self.bundle(A)
        self.index([self.entry(a)])
        self.updater.check()
        self.assertEqual(self.run_update("os")["result"], "installed")

    def test_index_with_another_file(self):
        a = self.bundle(A)
        entry = self.entry(a)
        self.bundle(A, serial=entry["serial"], min_app="9.9.9")
        self.index([entry])
        self.updater.check()
        last = self.run_update("os")
        self.assertEqual((last["result"], last["reason"]), ("refused", "BAD_BUNDLE"))

    def test_index_signed_for_os_is_no_index(self):
        a = self.bundle(A)
        self.index([self.entry(a)], namespace="mowbite-os")
        self.updater.check()
        self.assertIsNone(self.updater.status()["components"][0]["available"])

    def test_index_names_no_path(self):
        a = self.bundle(A)
        self.index([self.entry(a, file="../" + os.path.basename(a))])
        self.updater.check()
        self.assertIsNone(self.updater.status()["components"][0]["available"])


class NetTest(Base):
    """The net as a folder of files: fetch copies BASE + <path> from self.served, the way download writes it."""

    def setUp(self):
        super().setUp()
        self.served = os.path.join(self.root, "served")
        os.makedirs(os.path.join(self.served, "index"))
        self.fetched = []
        # Bytes after which the next download of a bundle breaks off.
        self.breaks = []
        self.net = net.Net(self.paths, fetch=self.fetch)
        self.updater = updater.Updater(self.paths, self.fake, self.updater.installers["os"].health,
                                       origin.Inbox(self.paths), self.fake, net=self.net)
        self.updater.gate_wait = 0
        self.index_serial = 100

    def fetch(self, url, path, limit, seconds, progress=None):
        self.assertTrue(url.startswith(net.BASE))
        self.fetched.append(url[len(net.BASE):])
        source = os.path.join(self.served, url[len(net.BASE):])
        if not os.path.isfile(source):
            raise net.Failed("unreachable", f"{url}: 404")
        if os.path.getsize(source) > limit:
            raise net.Failed("too_large", f"{url} has more than {limit} bytes")
        if progress is None:
            shutil.copyfile(source, path)
            return
        with open(source, "rb") as f, open(path, "ab") as g:
            have, size = g.tell(), os.path.getsize(source)
            progress(have, size)
            f.seek(have)
            g.write(f.read(self.breaks[0]) if self.breaks else f.read())
            progress(g.tell(), size)
        if self.breaks:
            self.breaks.pop(0)
            raise net.Failed("unreachable", f"{url} broke off")

    # A signed bundle of rev published as release os-<rev>: its index entry.
    def publish(self, rev, channel="preview", **fields):
        folder = os.path.join(self.served, f"os-{rev}")
        os.makedirs(folder)
        path = self.bundle(rev, folder=folder)
        with open(path, "rb") as f:
            data = f.read()
        meta = json.loads(tarfile.open(path).extractfile(f"{rev}/bundle.json").read())
        name = os.path.basename(path)
        return {"component": "os", "revision": rev, "serial": meta["serial"], "date": meta["serial"],
                "size": len(data), "sha256": hashlib.sha256(data).hexdigest(), "min_app": meta["min_app"],
                "file": name, "url": f"os-{rev}/{name}", "channel": channel, **fields}

    def index(self, entries, serial=None, namespace="mowbite-index"):
        self.index_serial += 1
        path = os.path.join(self.served, "index", origin.INDEX)
        with open(path, "w") as f:
            json.dump({"schema": 1, "serial": serial or self.index_serial, "date": 1, "bundles": entries}, f)
        self.sign(path, namespace)

    # update.check with the net, then what the main loop does once the refresh ended.
    def refresh(self):
        self.updater.check(fetch=True)
        self.assertTrue(self.net.done.wait(10))
        self.updater.poll()
        return self.updater.status()

    def available(self):
        return self.updater.status()["components"][0]["available"]

    # Over the modem without updates_cellular: the index comes, the bundle waits for WLAN.
    def test_bundle_waits_for_wlan(self):
        self.index([self.publish(A, "stable")])
        self.net.may_download = lambda: False
        status = self.refresh()
        self.assertEqual(status["origin"]["result"], "wifi_wait")
        self.assertFalse(any(path.startswith(f"os-{A}/") for path in self.fetched))
        self.assertIsNone(self.available())
        self.net.may_download = lambda: True
        self.assertEqual(self.refresh()["origin"]["result"], "ok")
        self.assertEqual(self.available()["revision"], A)

    # A newer bundle of another platform neither comes down nor hides the one that fits.
    def test_only_bundles_of_this_platform(self):
        self.write(self.paths.env_files[1], "MOWBITE_PLATFORM=tron\n")
        self.index([self.publish(A, "stable", platforms=["tron"]), self.publish(B, "stable", platforms=["nx60i"])])
        self.refresh()
        self.assertEqual(self.available()["revision"], A)
        self.assertFalse(any(path.startswith(f"os-{B}/") for path in self.fetched))

    def test_preview_only_in_preview(self):
        self.index([self.publish(A)])
        status = self.refresh()
        self.assertEqual((status["origin"]["channel"], status["origin"]["result"]), ("stable", "ok"))
        self.assertIsNone(self.available())
        self.assertNotIn(f"os-{A}/mowbite-os-{A}.tar.gz", self.fetched)
        self.updater.set_channel("preview")
        self.assertTrue(self.net.done.wait(10))
        self.updater.poll()
        self.assertEqual((self.available()["revision"], self.available()["from"]), (A, "net"))
        self.assertEqual(self.run_update("os")["result"], "installed")
        self.assertEqual(self.updater.state["origin"]["index_serial"], self.index_serial)

    def test_stable_is_taken_in_both(self):
        self.index([self.publish(A, channel="stable")])
        self.refresh()
        self.assertEqual(self.available()["revision"], A)

    def test_newest_only_and_nothing_twice(self):
        self.updater.set_channel("preview")
        self.assertTrue(self.net.done.wait(10))
        self.index([self.publish(A), self.publish(B)])
        self.fetched = []
        self.refresh()
        self.assertEqual(self.available()["revision"], B)
        self.assertNotIn(f"os-{A}/mowbite-os-{A}.tar.gz", self.fetched)
        self.fetched = []
        self.refresh()
        self.assertEqual(self.fetched, ["index/index.json", "index/index.json.sig"])

    def test_not_newer_than_installed(self):
        self.updater.set_channel("preview")
        self.assertTrue(self.net.done.wait(10))
        self.index([self.publish(A)])
        self.refresh()
        self.assertEqual(self.run_update("os")["result"], "installed")
        self.fetched = []
        self.refresh()
        self.assertEqual(self.fetched, ["index/index.json", "index/index.json.sig"])
        self.assertIsNone(self.available())

    def test_index_badly_signed(self):
        self.index([self.publish(A, channel="stable")], namespace="mowbite-os")
        self.assertEqual(self.refresh()["origin"]["result"], "bad_index")
        self.assertIsNone(self.available())
        self.assertEqual(os.listdir(self.paths.net), [])

    def test_older_index_refused(self):
        self.index([self.publish(A, channel="stable")])
        self.refresh()
        self.index([], serial=self.index_serial - 5)
        self.assertEqual(self.refresh()["origin"]["result"], "bad_index")
        self.assertEqual(self.available()["revision"], A)

    def test_bundle_not_the_one_named(self):
        self.index([self.publish(A, channel="stable", sha256="0" * 64)])
        self.assertEqual(self.refresh()["origin"]["result"], "bad_bundle")
        self.assertIsNone(self.available())
        self.assertNotIn(f"mowbite-os-{A}.tar.gz", os.listdir(self.paths.net))

    # A kept bundle that no longer is the file of its entry, at the same size, comes down again.
    def test_kept_bundle_damaged_comes_down_again(self):
        self.index([self.publish(A, channel="stable")])
        self.refresh()
        kept = os.path.join(self.paths.net, f"mowbite-os-{A}.tar.gz")
        with open(kept, "r+b") as f:
            f.seek(os.path.getsize(kept) // 2)
            f.write(b"\0" * 64)
        self.fetched = []
        self.assertEqual(self.refresh()["origin"]["result"], "ok")
        self.assertIn(f"os-{A}/mowbite-os-{A}.tar.gz", self.fetched)
        self.assertEqual(self.run_update("os")["result"], "installed")

    def test_larger_than_a_bundle_may_be(self):
        entry = self.publish(A, channel="stable")
        self.index([{**entry, "size": bundle.MAX_BUNDLE["os"] + 1}])
        self.assertEqual(self.refresh()["origin"]["result"], "too_large")
        self.assertNotIn(f"os-{A}/mowbite-os-{A}.tar.gz", self.fetched)

    def test_entries_with_a_path_left_out(self):
        entry = self.publish(A, channel="stable")
        bad = [{**entry, "url": "../os-a/" + entry["file"]}, {**entry, "url": "/etc/" + entry["file"]},
               {**entry, "url": "https://example.com/" + entry["file"]}, {**entry, "file": "other.tar.gz"},
               {**entry, "channel": "nightly"}]
        self.index(bad)
        self.assertEqual(self.refresh()["origin"]["result"], "ok")
        self.assertIsNone(self.available())
        self.assertEqual(sorted(os.listdir(self.paths.net)), [origin.INDEX, origin.INDEX + ".sig"])

    def test_files_the_index_drops_leave(self):
        self.index([self.publish(A, channel="stable")])
        self.refresh()
        self.index([])
        self.refresh()
        self.assertEqual(sorted(os.listdir(self.paths.net)), [origin.INDEX, origin.INDEX + ".sig"])
        self.assertIsNone(self.available())

    def test_unreachable_keeps_what_is_there(self):
        self.index([self.publish(A, channel="stable")])
        self.refresh()
        os.remove(os.path.join(self.served, "index", origin.INDEX))
        self.assertEqual(self.refresh()["origin"]["result"], "unreachable")
        self.assertEqual(self.available()["revision"], A)

    # What a download that broke off left; the net folder also holds the index then.
    def parts(self):
        return {name: os.path.getsize(os.path.join(self.paths.net, name)) for name in os.listdir(self.paths.net)
                if name.endswith(net.PART)}

    def test_a_download_that_broke_off_goes_on(self):
        entry = self.publish(A, "stable")
        self.index([entry])
        told = []
        self.updater.on_change = lambda status: told.append(status["origin"]["download"])
        self.breaks = [100, 50]
        status = self.refresh()
        self.assertEqual((status["origin"]["result"], status["origin"]["download"]), ("unreachable", None))
        self.assertNotIn("parts", status["origin"])
        self.assertIsNone(self.available())
        self.assertEqual(self.parts(), {entry["file"] + net.PART: 100})
        self.refresh()
        self.assertEqual(self.parts(), {entry["file"] + net.PART: 150})
        self.assertEqual(self.refresh()["origin"]["result"], "ok")
        self.assertEqual((self.available()["revision"], self.parts()), (A, {}))
        shown = [d for d in told if d is not None]
        self.assertEqual([(d["bytes"], d["resumed"]) for d in shown][:3], [(0, False), (100, True), (150, True)])
        self.assertEqual(shown[-1], {"component": "os", "revision": A, "version": None, "bytes": entry["size"],
                                     "size": entry["size"], "percent": 100, "resumed": True})
        self.assertIsNone(told[-1])
        self.assertEqual(self.run_update("os")["result"], "installed")

    def test_a_part_that_does_not_fit_is_thrown_away(self):
        entry = self.publish(A, "stable")
        self.index([entry])
        os.makedirs(self.paths.net)
        part = os.path.join(self.paths.net, entry["file"] + net.PART)
        with open(part, "w") as f:
            f.write("x" * 100)
        self.assertEqual(self.refresh()["origin"]["result"], "bad_bundle")
        self.assertEqual(self.parts(), {})
        self.assertEqual(self.refresh()["origin"]["result"], "ok")

    def test_parts_do_not_pile_up(self):
        first = self.publish(A, "stable")
        self.index([first])
        self.breaks = [100]
        self.refresh()
        # A newer one of the component takes its place.
        second = self.publish(B, "stable")
        self.index([first, second])
        self.breaks = [100]
        self.refresh()
        self.assertEqual(self.parts(), {second["file"] + net.PART: 100})
        # Without the net it stays and is asked for again soon; an old one goes also then.
        os.remove(os.path.join(self.served, "index", origin.INDEX))
        self.refresh()
        self.assertEqual(len(self.parts()), 1)
        self.assertIsNotNone(self.updater._again)
        old = time.time() - (net.PART_DAYS + 1) * 86400
        os.utime(os.path.join(self.paths.net, second["file"] + net.PART), (old, old))
        self.refresh()
        self.assertEqual(self.parts(), {})

    # ended(result, **parts): a refresh ends that way; s until the net is asked again, None when not within 2 h.
    def ended(self):
        clock = [1000.0]
        real, updater.time.monotonic = updater.time.monotonic, lambda: clock[0]
        self.addCleanup(setattr, updater.time, "monotonic", real)

        def ended(result, **parts):
            self.net.result = {"result": result, "message": "x", "parts": parts, "checked_at": 1}
            self.net.done.set()
            self.updater.poll()
            for seconds in range(15, 7200, 15):
                clock[0] += 15
                if self.updater.search_due():
                    self.assertFalse(self.updater.search_due())
                    return seconds
            return None
        return ended

    def test_the_rest_is_asked_for_soon_and_then_ever_later(self):
        ended = self.ended()
        self.assertEqual(ended("unreachable", a=10), 60)
        self.assertEqual(ended("unreachable", a=20), 60)
        self.assertEqual(ended("unreachable", a=20), 300)
        # Starting over brings nothing more either.
        self.assertEqual(ended("unreachable", a=15), 900)
        self.assertIsNone(ended("unreachable", a=20))
        self.assertEqual(ended("unreachable", a=30), 60)
        self.assertEqual(ended("unreachable", a=30, b=1), 60)
        self.assertIsNone(ended("wifi_wait", a=40))
        self.assertIsNone(ended("ok"))

    # The WLAN comes later than the host: not only with the next look, hours later.
    def test_releases_out_of_reach_are_asked_for_ever_later(self):
        ended = self.ended()
        self.assertEqual([ended("unreachable") for _ in range(7)], [15, 60, 300, 900, 3600, 3600, 3600])
        self.assertIsNone(ended("ok"))
        self.assertEqual(ended("unreachable"), 15)
        for other in ("bad_index", "wifi_wait", "no_space", "too_large", "bad_bundle", "failed"):
            self.assertIsNone(ended(other))
        self.assertEqual(ended("unreachable"), 15)

    def test_what_the_releases_since_the_one_that_runs_bring(self):
        def notes(text):
            return {"de": text + " neu", "en": text + " new"}
        a = self.publish(A, "stable", notes=notes("a"))
        self.index([a])
        self.refresh()
        self.assertTrue(self.available()["news"])
        self.run_update("os")
        self.assertEqual(self.updater.news("os"), {"component": "os", "revision": None, "news": []})
        b = self.publish(B, "stable", notes=notes("b"), version="0.9.1")
        silent = self.publish(C, "stable")
        preview = self.publish("eeeeeee", notes=notes("e"))
        d = self.publish(D, "stable", notes=notes("d"))
        other = {**d, "component": "app", "revision": "f"}
        broken = [{**d, "revision": str(n), "file": str(n), "url": f"os/{n}", "notes": bad} for n, bad in enumerate(
            ({"de": "x"}, "x", {"de": "x", "en": ""}, {"de": "x", "en": "x" * (net.MAX_NOTE + 1)}, {"de": 1, "en": 2}))]
        self.index([a, b, silent, d, preview, other, *broken])
        self.refresh()
        answer = self.updater.news("os")
        self.assertEqual((answer["revision"], [entry["revision"] for entry in answer["news"]]), (D, [D, B]))
        self.assertEqual(answer["news"][1], {"revision": B, "version": "0.9.1", "date": b["date"], "notes": notes("b")})
        self.assertTrue(self.available()["news"])
        # Who asks while the next look reads the index still gets them.
        seen, read = [], self.net.inbox.candidates
        self.net.inbox.candidates = lambda: (seen.append(self.updater.news("os")["news"]), read())[1]
        self.updater.check()
        self.net.inbox.candidates = read
        self.assertEqual([entry["revision"] for entry in seen[0]], [D, B])
        # One that did not come yet is not offered, so nothing is told of it.
        late = self.publish("fffffff", "stable", notes=notes("f"))
        self.index([a, b, silent, d, late])
        self.breaks = [100]
        self.refresh()
        self.assertEqual([entry["revision"] for entry in self.updater.news("os")["news"]], [D, B])
        # Of another platform: none of its business.
        self.write(self.paths.env_files[1], "MOWBITE_PLATFORM=tron\n")
        self.index([a, {**b, "platforms": ["other"]}, silent, d])
        self.refresh()
        self.assertEqual([entry["revision"] for entry in self.updater.news("os")["news"]], [D])
        # Without the index nothing is known of a bundle, and none of the other components.
        self.index([a, silent])
        self.refresh()
        self.assertEqual((self.available()["revision"], self.available()["news"]), (C, False))
        self.assertEqual(self.updater.news("app")["news"], [])
        with self.assertRaises(Refused) as why:
            self.updater.news("kernel")
        self.assertEqual(why.exception.reason, "INVALID")

    def test_no_more_news_than_fit(self):
        entries = [self.publish(f"{n:07d}", "stable", notes={"de": str(n), "en": str(n)}) for n in range(12)]
        self.index(entries)
        self.refresh()
        self.assertEqual([entry["notes"]["en"] for entry in self.updater.news("os")["news"]],
                         [str(n) for n in range(11, 1, -1)])

    def test_the_os_reads_the_channel(self):
        conf = self.paths.env_files[-1]
        self.assertEqual(files.read_env(conf), {"MOWBITE_OS_CHANNEL": "stable"})
        self.write(conf, "MOWBITE_REAR=on\n")
        self.updater.set_channel("preview")
        self.assertEqual(files.read_env(conf), {"MOWBITE_REAR": "on", "MOWBITE_OS_CHANNEL": "preview"})
        # A start of the host puts the channel of update.json back.
        self.write(conf, "MOWBITE_OS_CHANNEL=stable\n")
        updater.Updater(self.paths, self.fake, self.updater.installers["os"].health, origin.Inbox(self.paths), self.fake)
        self.assertEqual(files.read_env(conf), {"MOWBITE_OS_CHANNEL": "preview"})

    def test_channel_is_checked(self):
        with self.assertRaises(Refused):
            self.updater.set_channel("nightly")

    def test_addresses(self):
        for url in ("http://github.com/x", "https://example.com/x", "https://github.com.example.com/x",
                    "https://objects.githubusercontent.com.evil.org/x", "file:///etc/passwd"):
            with self.assertRaises(net.Failed, msg=url):
                net._allowed(url)
        for url in ("https://github.com/mkaaaaaay/mowbite-releases/releases/download/index/index.json",
                    "https://release-assets.githubusercontent.com/x?y=1"):
            net._allowed(url)
        with self.assertRaises(net.Failed):
            net._Redirect().redirect_request(None, None, 302, "Found", {}, "https://example.com/x")


class Serving(http.server.BaseHTTPRequestHandler):
    """GitHub in small: a file with ranges; server.plain ignores them, server.breaks ends an answer after so many bytes,
    server.wrong answers a range from another byte."""

    def do_GET(self):  # noqa: N802 - of BaseHTTPRequestHandler
        data, wanted = self.server.data, self.headers.get("Range")
        self.server.asked.append(wanted)
        start = int(wanted[len("bytes="):-1]) if wanted and not self.server.plain else 0
        if start >= len(data):
            self.send_error(416)
            return
        self.send_response(206 if start else 200)
        if start:
            shown = start - 1 if self.server.wrong else start
            self.send_header("Content-Range", f"bytes {shown}-{len(data) - 1}/{len(data)}")
        self.send_header("Content-Length", str(len(data) - start))
        self.end_headers()
        end = start + self.server.breaks if self.server.breaks else len(data)
        self.wfile.write(data[start:end])

    def log_message(self, *args):
        pass


class DownloadTest(unittest.TestCase):
    """net.download against a server on this machine."""

    def setUp(self):
        self.server = http.server.HTTPServer(("127.0.0.1", 0), Serving)
        self.server.data, self.server.asked = os.urandom(300000), []
        self.server.plain = self.server.wrong = False
        self.server.breaks = 0
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)
        self.addCleanup(setattr, net, "_allowed", net._allowed)
        net._allowed = lambda url: None
        folder = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, folder)
        self.path = os.path.join(folder, "file")
        self.told = []

    def load(self, limit=300000):
        net.download(f"http://127.0.0.1:{self.server.server_port}/f", self.path, limit, 30,
                     lambda done, total: self.told.append((done, total)))

    def failed(self, limit=300000):
        with self.assertRaises(net.Failed) as why:
            self.load(limit)
        return why.exception.result

    def kept(self):
        with open(self.path, "rb") as f:
            return f.read()

    def test_goes_on_after_a_break(self):
        self.server.breaks = 100000
        self.assertEqual(self.failed(), "unreachable")
        self.assertEqual(self.kept(), self.server.data[:100000])
        self.server.breaks, self.told = 0, []
        self.load()
        self.assertEqual(self.kept(), self.server.data)
        self.assertEqual((self.told[0], self.told[-1]), ((100000, 300000), (300000, 300000)))
        self.assertEqual(self.server.asked, [None, "bytes=100000-"])

    def test_a_server_without_ranges_starts_over(self):
        with open(self.path, "wb") as f:
            f.write(b"x" * 5000)
        self.server.plain = True
        self.load()
        self.assertEqual(self.kept(), self.server.data)
        self.assertEqual(self.told[0], (0, 300000))

    def test_an_answer_that_does_not_fit_starts_over_next_time(self):
        for size, wrong in ((300000, False), (5000, True)):
            self.server.wrong = wrong
            with open(self.path, "wb") as f:
                f.write(b"x" * size)
            self.assertEqual(self.failed(), "unreachable")
            self.assertFalse(os.path.exists(self.path))

    def test_the_whole_counts_against_the_limit(self):
        with open(self.path, "wb") as f:
            f.write(self.server.data[:5000])
        self.assertEqual(self.failed(limit=299999), "too_large")


class StageTest(Base):
    # The file in the inbox changes after its signature was checked: only the copy is unpacked.
    def test_swapped_after_check(self):
        good = self.bundle(A)
        staged = bundle.stage(good, good + ".sig", "os", os.path.join(self.paths.stage, "t"), self.paths.signers)
        with open(good, "wb") as f:
            f.write(b"something else")
        partial = bundle.unpack(staged, self.paths.os.opt)
        self.assertTrue(os.path.isfile(os.path.join(partial, A, "bundle.json")))

    def test_platforms_not_a_list_of_names(self):
        for platforms in ("tron", [], ["tron", 1], ["tron", ""], None):
            path = self.bundle(A, platforms=platforms)
            with self.assertRaises(Refused) as caught:
                bundle.stage(path, path + ".sig", "os", os.path.join(self.paths.stage, "t"), self.paths.signers)
            self.assertEqual(caught.exception.reason, "BAD_BUNDLE", platforms)

    def test_fifo_refused(self):
        fifo = os.path.join(self.paths.inbox, "mowbite-os-fifo.tar.gz")
        os.mkfifo(fifo)
        with self.assertRaises(Refused) as caught:
            bundle.copy_in(fifo, os.path.join(self.root, "copy"), 1000)
        self.assertEqual(caught.exception.reason, "BAD_BUNDLE")

    def test_too_large(self):
        path = os.path.join(self.root, "big")
        with open(path, "wb") as f:
            f.write(b"x" * 2000)
        with self.assertRaises(Refused):
            bundle.copy_in(path, os.path.join(self.root, "copy"), 1000)

    def test_not_root_runs_itself(self):
        if os.geteuid() != 0:
            self.assertEqual(bundle.as_user(["ldd", "x"]), ["ldd", "x"])


class GateTest(Base):
    def test_hold_of_before_does_not_count(self):
        now = int(time.time())
        self.write(self.paths.hold, json.dumps({"until": now + 900, "set_at": now - 30}))
        self.assertFalse(gate.hold_granted(self.paths, now, now, 800))
        self.write(self.paths.hold, json.dumps({"until": now + 900, "set_at": now}))
        self.assertTrue(gate.hold_granted(self.paths, now, now, 800))
        self.assertFalse(gate.hold_granted(self.paths, now, now, 1000))

    def test_session_of_another_boot_is_starting(self):
        self.fake.session(boot_id="b0")
        self.assertEqual(gate.before_hold(self.paths, True)[0], "BUSY")
        self.assertIsNone(gate.before_hold(self.paths, False))

    def test_hold_given_back_when_the_gate_stays_closed(self):
        self.bundle(A)
        self.updater.check()
        self.run_update("os")
        self.bundle(B)
        self.updater.check()
        self.fake.grant = False
        self.assertEqual(self.run_update("os")["reason"], "NO_HOLD")
        self.assertEqual(self.fake.holds[-1], 0)

    # The answer took all the time there is for the hold: it was granted all the same.
    def test_a_late_answer_still_counts(self):
        self.bundle(A)
        self.updater.check()
        self.run_update("os")
        self.bundle(B)
        self.updater.check()
        request_hold = self.fake.request_hold

        def late(seconds):
            answer = request_hold(seconds)
            time.sleep(updater.HOLD_WAIT + 0.1)
            return answer
        self.fake.request_hold = late
        self.assertEqual(self.run_update("os")["result"], "installed")

    # The OS holds no mower within 1800 s of a planned start: the gate waits with that reason and the time.
    def test_a_planned_start_soon_is_the_reason_of_the_gate(self):
        self.bundle(A)
        self.updater.check()
        self.run_update("os")
        self.bundle(B)
        self.updater.check()
        self.fake.grant, self.fake.answer = False, True
        self.fake.next_start = int(time.time()) + 600
        phases = []
        self.updater.on_change = lambda status: phases.append((status["phase"], status["reason"], status["at"]))
        last = self.run_update("os")
        self.assertEqual((last["result"], last["reason"]), ("refused", "SCHEDULED_START"))
        self.assertIn(("waiting_gate", "SCHEDULED_START", self.fake.next_start), phases)
        self.assertEqual(self.fake.holds[-1], 0)
        self.assertIsNone(self.updater.status()["at"])
        # The OS names the reason, also for a start that is due; a start beyond the window, none, or no answer stay
        # NO_HOLD.
        for next_start, answer, reason in ((int(time.time()) - 60, True, "SCHEDULED_START"),
                                           (int(time.time()) + 4000, True, "NO_HOLD"), (None, True, "NO_HOLD"),
                                           (int(time.time()) + 600, False, "NO_HOLD")):
            with self.subTest(next_start=next_start, answer=answer):
                self.fake.next_start, self.fake.answer = next_start, answer
                self.assertEqual(self.run_update("os")["reason"], reason)

    # The release of the hold after a switch got lost: asked again until hold.json is gone.
    def test_lost_release_of_the_hold_is_asked_again(self):
        self.bundle(A)
        self.updater.check()
        self.run_update("os")
        self.bundle(B)
        self.updater.check()
        self.fake.lost_releases = 1
        self.assertEqual(self.run_update("os")["result"], "installed")
        self.assertFalse(os.path.lexists(self.paths.hold))
        self.assertEqual(self.fake.holds[-2:], [0, 0])

    # An OS that runs and never gives the hold back keeps its file: its own state would hold on without it.
    def test_hold_never_given_back_stays_with_the_running_os(self):
        self.bundle(A)
        self.updater.check()
        self.run_update("os")
        self.bundle(B)
        self.updater.check()
        self.fake.lost_releases = 100
        self.assertEqual(self.run_update("os")["result"], "installed")
        self.assertTrue(self.fake.running)
        self.assertTrue(os.path.lexists(self.paths.hold))
        self.assertEqual(self.fake.holds[-updater.RELEASE_TRIES:], [0] * updater.RELEASE_TRIES)

    def test_halted_and_down_count_as_stopped(self):
        self.fake.session()
        self.assertIsNone(gate.off(self.paths, None))
        self.write(self.paths.exit_note, json.dumps({"t": 1000.0, "down": True}))
        self.assertEqual(gate.off(self.paths, 1000), "down")
        # A note from before this start of the service says nothing about it.
        self.assertIsNone(gate.off(self.paths, 1002))
        os.remove(self.paths.exit_note)
        self.write(self.paths.halt, "MOWBITE_OS_HALT reason=SCHEMA_NEWER data_schema=9 image_schema=8\n")
        self.assertEqual(gate.off(self.paths, None), "halted")
        self.assertEqual(gate.halt_reason(self.paths), "SCHEMA_NEWER")
        self.fake.session(state="MOWING")
        self.write(self.paths.restart_hold, "{}")
        self.assertEqual(gate.before_hold(self.paths, True)[0], "EMERGENCY")
        self.assertEqual(gate.before_hold(self.paths, False)[0], "EMERGENCY")
        self.assertIsNone(gate.before_hold(self.paths, True, True))
        self.write(self.paths.os.pending, "{}")
        self.assertEqual(gate.before_hold(self.paths, True, True)[0], "UNFINISHED")

    # Files in the folders of the OS user: never read or written through a link, never more than a small text.
    def test_no_link_followed_in_the_folders_of_the_os(self):
        other = os.path.join(self.root, "of-root")
        self.write(other, json.dumps({"boot_id": "b1", "clean": False, "reason": "reason=SECRET"}))
        for path in (self.paths.session, self.paths.halt, self.paths.hold, self.paths.hold + ".tmp"):
            os.makedirs(os.path.dirname(path), exist_ok=True)
            os.symlink(other, path)
        self.assertIsNone(gate.session_of_this_boot(self.paths))
        self.assertEqual(gate.halt_reason(self.paths), "DATA_ERROR")
        files.write_new(self.paths.hold, "{}\n")
        self.assertFalse(os.path.islink(self.paths.hold))
        self.assertIn("SECRET", files.read_text(other))
        self.write(other, "x" * (files.MAX_TEXT + 1))
        self.assertIsNone(files.read_text(other))

    def test_driving_is_busy(self):
        self.bundle(A)
        self.updater.check()
        self.run_update("os")
        self.fake.session(state="DRIVING")
        self.bundle(B)
        self.updater.check()
        self.assertEqual(self.run_update("os")["reason"], "BUSY")


class FlowTest(Base):
    def install(self, rev, **meta):
        self.bundle(rev, **meta)
        self.updater.check()
        return self.run_update("os", rev)

    def test_unhealthy_blocks_for_auto_not_by_hand(self):
        self.install(A)
        self.fake.broken.add(B)
        self.assertEqual(self.install(B)["result"], "rolled_back")
        self.assertEqual(self.blocked()[B]["result"], "rolled_back")
        self.updater.check()
        self.assertEqual(self.updater.status()["components"][0]["available"]["blocked"]["reason"], "UNHEALTHY")
        with self.assertRaises(Refused):
            self.updater.start("os", B, by_hand=False)
        self.fake.broken.clear()
        self.assertEqual(self.run_update("os", B)["result"], "installed")

    # idle is told only once a new update can begin: the worker gave back its hold and ended.
    def test_idle_only_once_another_update_can_begin(self):
        self.install(A)
        self.fake.lost_releases = 1
        seen = []
        self.updater.on_change = lambda status: seen.append((status["phase"], self.updater.busy()))
        self.assertEqual(self.install(B)["result"], "installed")
        self.assertIn(("idle", False), seen)
        self.assertNotIn(("idle", True), seen)

    # The disk fills while the switch ends: it is installed, the state is written with the next save.
    def test_a_full_disk_after_the_switch_keeps_it_installed(self):
        self.install(A)
        switched = self.updater._switched

        def full(entry, revision, ok):
            def no_room():
                raise OSError(28, "No space left on device")
            self.updater._save = no_room
            try:
                switched(entry, revision, ok)
            finally:
                del self.updater._save
        self.updater._switched = full
        last = self.install(B)
        self.assertEqual(last["result"], "installed")
        self.assertEqual(os.readlink(self.paths.os.current), B)

    # Copy and unpacking tell how far they are; the next phase starts without it.
    def test_progress_of_verifying_and_unpacking(self):
        self.install(A)
        seen = []
        self.updater.on_change = lambda status: seen.append((status["phase"], status["percent"], status["bytes"]))
        self.assertEqual(self.install(B)["result"], "installed")
        for phase in ("verifying", "unpacking"):
            with self.subTest(phase):
                told = [(percent, done) for name, percent, done in seen if name == phase and percent is not None]
                self.assertTrue(told)
                self.assertEqual(told[-1][0], 100)
                self.assertGreater(told[-1][1], 0)
        self.assertTrue(all(percent is None for name, percent, _ in seen
                            if name not in ("verifying", "unpacking", "checking")))
        self.assertIsNone(self.updater.status()["percent"])

    # The health of a switch told as (component, percent): on_change of an update whose health answers in steps.
    def told_while(self, health, component="os"):
        seen = []
        self.updater.on_change = lambda status: seen.append(
            (status["phase"], status["component"], status["percent"], status["bytes"]))
        self.updater.installers[component].health.wait_healthy = health
        every, updater.PROGRESS_EVERY = updater.PROGRESS_EVERY, 0
        try:
            last = self.install(B)
        finally:
            updater.PROGRESS_EVERY = every
        self.assertTrue(all(done is None for phase, _, _, done in seen if phase == "checking"))
        told = [percent for phase, name, percent, _ in seen if (phase, name) == ("checking", component)]
        # The result goes out once more in checking.
        return last, [percent for percent, _ in itertools.groupby(told)]

    # percent of checking is the time that is over: none before the first healthy answer, never 100.
    def test_progress_of_checking(self):
        self.install(A)

        def health(since, progress):
            for done in (0, 15, 15.1, 30, 60, 75):
                progress(done, 60)
            return True, "ok"
        last, told = self.told_while(health)
        self.assertEqual(last["result"], "installed")
        self.assertEqual(told, [None, 0, 25, 50, 99])
        self.assertEqual((self.updater.phase(), self.updater.status()["percent"]), ("idle", None))

    # On the way back nothing is told: neither how far the new one came nor how far the one before is.
    def test_no_progress_on_the_way_back(self):
        self.install(A)
        calls = []

        def health(since, progress=None):
            calls.append(progress)
            if progress is None:
                self.assertIsNone(self.updater.status()["percent"])
                return True, "the one before"
            progress(30, 60)
            return False, "no longer healthy"
        last, told = self.told_while(health)
        self.assertEqual((last["result"], len(calls)), ("rolled_back", 2))
        self.assertEqual(told, [None, 50, None])

    # An update does not fail because its progress cannot be told.
    def test_progress_that_cannot_be_told_ends_no_switch(self):
        self.install(A)

        def health(since, progress):
            def broken(status):
                raise OSError("no broker")
            told, self.updater.on_change = self.updater.on_change, broken
            progress(30, 60)
            self.updater.on_change = told
            return True, "ok"
        self.assertEqual(self.told_while(health)[0]["result"], "installed")
        self.assertEqual(os.readlink(self.paths.os.current), B)

    # The OS does not stop: nothing switched and no unfinished update left behind.
    def test_stop_refused_leaves_no_pending(self):
        self.install(A)
        stop = self.fake.stop

        def refuse():
            raise Refused("BUSY", "systemctl stop failed")
        self.fake.stop = refuse
        last = self.install(B)
        self.fake.stop = stop
        self.assertEqual((last["result"], last["reason"]), ("refused", "BUSY"))
        self.assertEqual(os.readlink(self.paths.os.current), A)
        self.assertFalse(os.path.lexists(self.paths.os.pending))

    # An abort the caller got a yes for: no switch after it, although the hold arrives.
    def test_accepted_abort_is_never_switched(self):
        self.install(A)
        self.bundle(B)
        self.updater.check()
        updater.HOLD_WAIT = 5.0
        asked = threading.Event()
        request_hold = self.fake.request_hold
        self.fake.grant = False

        def ask(seconds):
            request_hold(seconds)
            asked.set()
        self.fake.request_hold = ask
        self.updater.start("os", B)
        self.assertTrue(asked.wait(10))
        self.updater.abort()
        self.fake.grant = True
        request_hold(900)
        self.assertEqual(self.updater.join()["result"], "aborted")
        self.assertEqual(os.readlink(self.paths.os.current), A)
        self.assertEqual(self.fake.holds[-1], 0)
        # Also when it comes between the gate and the switch.
        self.updater._abort.set()
        with self.assertRaises(updater.Aborted):
            self.updater._switch("os", B)
        self.assertEqual(self.updater.phase(), "idle")

    def test_no_space_for_the_bundle_leaves_the_os_alone(self):
        self.install(A)
        usage, size = shutil.disk_usage, []
        room = [0]
        shutil.disk_usage = lambda folder: usage(folder)._replace(free=room[0])
        check = bundle.check_space
        bundle.check_space = lambda staged, folder, freed=0: (size.append(staged.size), check(staged, folder, freed))
        try:
            last = self.install(B)
            self.assertEqual((last["result"], last["reason"]), ("refused", "UPDATE_NO_SPACE"))
            self.assertEqual(os.readlink(self.paths.os.current), A)
            self.assertEqual(self.fake.stops, 0)
            room[0] = size[0] + bundle.SPACE_MARGIN - 1
            self.assertEqual(self.run_update("os", B)["reason"], "UPDATE_NO_SPACE")
            room[0] += 1
            self.assertEqual(self.run_update("os", B)["result"], "installed")
        finally:
            shutil.disk_usage, bundle.check_space = usage, check

    # An error after the stop (no memory for a fork, a full disk): back to the one before, no unfinished update.
    def test_error_in_the_switch_goes_back(self):
        self.install(A)
        once, calls = self.updater.installer.health.once, []

        def fail_first(since, entered=None):
            calls.append(since)
            if len(calls) == 1:
                raise OSError(12, "Cannot allocate memory")
            return once(since, entered)
        self.updater.installer.health.once = fail_first
        last = self.install(B)
        self.assertEqual((last["result"], last["reason"]), ("failed", "INTERNAL"))
        self.assertEqual(os.readlink(self.paths.os.current), A)
        self.assertTrue(self.fake.running)
        self.assertFalse(os.path.lexists(self.paths.os.pending))
        self.assertEqual(self.updater.state["components"]["os"]["attempts"], {})
        self.assertEqual(self.install(B)["result"], "installed")

    def test_stop_that_fails_half_starts_the_old_one_again(self):
        self.install(A)
        stop = self.fake.stop

        def half():
            stop()
            raise Refused("BUSY", "systemctl stop mowbite-os.service: timed out")
        self.fake.stop = half
        last = self.install(B)
        self.assertEqual((last["result"], last["reason"]), ("refused", "BUSY"))
        self.assertEqual(os.readlink(self.paths.os.current), A)
        self.assertTrue(self.fake.running)
        self.assertFalse(os.path.lexists(self.paths.os.pending))

    def test_restart_between_two_looks_is_unhealthy(self):
        self.install(A)
        health = self.updater.installer.health
        health.stable, health.every = 0.3, 0.05
        show = self.fake.show
        self.fake.show = lambda: (*show()[:2], time.time())
        last = self.install(B)
        self.assertEqual(last["result"], "rolled_back")
        self.assertTrue(last["message"].startswith("the service started again"), last["message"])
        self.assertEqual(os.readlink(self.paths.os.current), A)

    def test_folder_of_the_revision_from_another_bundle_is_replaced(self):
        self.install(A)
        os.makedirs(self.paths.os.of(B))
        self.write(os.path.join(self.paths.os.of(B), "bundle.json"), "{}")
        self.assertEqual(self.install(B)["result"], "installed")
        with open(os.path.join(self.paths.os.of(B), "revision")) as f:
            self.assertEqual(f.read(), B)

    def test_installed_revision_from_another_bundle_is_refused(self):
        self.install(A)
        last = self.install(A)
        self.assertEqual((last["result"], last["reason"]), ("refused", "BAD_BUNDLE"))
        self.assertEqual(os.readlink(self.paths.os.current), A)

    def test_nothing_half_unpacked_stays_after_an_error(self):
        def slow(component, tree):
            raise subprocess.TimeoutExpired("ldd", 600)
        self.updater._tree_problem = slow
        last = self.install(A)
        self.assertEqual((last["result"], last["reason"]), ("failed", "INTERNAL"))
        self.assertEqual(sorted(os.listdir(self.paths.os.opt)), [])

    def test_stop_that_fails_does_not_keep_the_unhealthy_one(self):
        self.install(A)
        self.fake.broken.add(B)
        stop, calls = self.fake.stop, []

        def refuse_second():
            calls.append(1)
            if len(calls) == 2:
                raise Refused("BUSY", "systemctl stop failed")
            stop()
        self.fake.stop = refuse_second
        self.assertEqual(self.install(B)["result"], "rolled_back")
        self.assertEqual(os.readlink(self.paths.os.current), A)
        self.assertFalse(os.path.lexists(self.paths.os.pending))
        # A, then B, which went on after the stop that failed.
        self.assertEqual(self.fake.stops, 2)

    # From its stop on the host holds the mower itself, also when the OS was off and nobody granted a hold.
    def test_switch_holds_the_os_it_starts(self):
        self.install(A)
        self.fake.stop()
        start, left = self.fake.start, []

        def start_and_look():
            left.append((files.read_json(self.paths.hold) or {}).get("until", 0) - time.time())
            return start()
        self.fake.start = start_and_look
        self.assertEqual(self.install(B)["result"], "installed")
        self.assertGreater(left[0], installer.HOLD_SECONDS - 60)
        self.assertNotIn(900, self.fake.holds)
        self.assertFalse(os.path.exists(self.paths.hold))

    def test_service_that_starts_or_stops_is_busy(self):
        self.install(A)
        self.bundle(B)
        self.updater.check()
        for state in ("activating", "deactivating", "unknown"):
            self.fake.state = state
            self.assertEqual(self.run_update("os", B)["reason"], "BUSY")
        self.assertNotIn(900, self.fake.holds)

    # The container stays down after its crashes and holds a restart hold nobody can release: the way back is open.
    def test_back_out_of_down(self):
        self.install(A)
        self.install(B)
        self.write(self.paths.exit_note, json.dumps({"t": time.time() - 0.5, "down": True, "restart": 3}))
        self.write(self.paths.restart_hold, "{}")
        self.fake.session(state="MOWING")
        self.fake.grant = False
        asked = len(self.fake.holds)
        self.updater.rollback("os")
        self.assertEqual(self.updater.join()["result"], "installed")
        self.assertEqual(os.readlink(self.paths.os.current), A)
        self.assertNotIn(900, self.fake.holds[asked:])
        self.assertTrue(os.path.exists(self.paths.restart_hold))

    # Given up by systemd after its crashes, with the restart hold no one can release.
    def test_back_out_of_failed(self):
        self.install(A)
        self.install(B)
        self.fake.stop()
        self.fake.state = "failed"
        self.write(self.paths.restart_hold, "{}")
        self.updater.rollback("os")
        self.assertEqual(self.updater.join()["result"], "installed")
        self.assertEqual(os.readlink(self.paths.os.current), A)
        self.assertTrue(os.path.exists(self.paths.restart_hold))

    # The gate opened after the end of the window: no switch.
    def test_no_switch_after_the_window(self):
        self.install(A)
        self.bundle(B)
        self.updater.check()
        last = self.run_update("os", B, by_hand=False, gate_until=time.monotonic() - 1)
        self.assertEqual((last["result"], last["reason"]), ("refused", "BUSY"))
        self.assertEqual(os.readlink(self.paths.os.current), A)

    # A mower that goes on with its job by itself is left to it by the automatic; by hand the update goes.
    def test_the_automatic_waits_for_a_job_that_goes_on(self):
        self.install(A)
        self.bundle(B)
        self.updater.check()
        self.fake.session(waiting=True)
        holds = len(self.fake.holds)
        last = self.run_update("os", B, by_hand=False, gate_until=time.monotonic() + 0.3)
        self.assertEqual((last["result"], last["reason"]), ("refused", "BUSY"))
        self.assertEqual(len(self.fake.holds), holds)
        self.assertEqual(self.run_update("os", B)["result"], "installed")

    # An OS that halts for want of room in data_dir goes back without blocking its revision.
    def test_no_room_does_not_block(self):
        self.install(A)
        start = self.fake.start

        def halting():
            started = start()
            self.write(self.paths.halt, "MOWBITE_OS_HALT reason=DATA_NO_SPACE data_schema=3 image_schema=3 No room.\n")
            return started
        self.fake.start = halting
        last = self.install(B)
        self.assertEqual((last["result"], last["reason"]), ("rolled_back", "UNHEALTHY"))
        self.assertNotIn(B, self.blocked())

    # mowbite-host judges a switch over the broker: without it no OS switches.
    def test_no_switch_without_the_broker(self):
        self.install(A)
        self.updater.judges_by_broker = True
        self.updater.connected = lambda: False
        last = self.install(B)
        self.assertEqual((last["result"], last["reason"]), ("refused", "BUSY"))
        self.assertEqual(os.readlink(self.paths.os.current), A)

    def test_library_missing_blocks(self):
        self.write(self.paths.os_setup, "return 1\n")
        self.bundle(A, extra={"lib/x.so": b"\x7fELF" + bytes(60)})
        self.updater.check()
        self.assertEqual(self.run_update("os", A)["reason"], "LIBRARY_MISSING")
        self.assertEqual(self.blocked()[A]["reason"], "LIBRARY_MISSING")
        with self.assertRaises(Refused):
            self.updater.start("os", A, by_hand=False)

    def test_base_too_old_blocks(self):
        last = self.install(A, base=7)
        self.assertEqual((last["result"], last["reason"]), ("refused", "BASE_TOO_OLD"))
        self.assertEqual(self.blocked()[A]["reason"], "BASE_TOO_OLD")
        self.assertNotIn("result", self.blocked()[A])

    def test_other_platform_blocks(self):
        self.write(self.paths.env_files[0], "MOWBITE_PLATFORM=tron\n")
        last = self.install(A, platforms=["xcore", "yardforce"])
        self.assertEqual((last["result"], last["reason"]), ("refused", bundle.PLATFORM_MISMATCH))
        self.assertIn("xcore, yardforce", last["message"])
        self.assertIn("tron", last["message"])
        self.assertEqual(self.blocked()[A]["reason"], bundle.PLATFORM_MISMATCH)
        self.assertNotIn("result", self.blocked()[A])
        self.assertFalse(os.path.isdir(self.paths.os.of(A)))
        with self.assertRaises(Refused):
            self.updater.start("os", A, by_hand=False)

    def test_own_platform_installs(self):
        self.write(self.paths.env_files[0], "MOWBITE_PLATFORM=xcore\n")
        self.write(self.paths.env_files[1], "MOWBITE_PLATFORM=tron\n")
        self.assertEqual(self.install(A, platforms=["xcore", "tron"])["result"], "installed")

    # A mower without MOWBITE_PLATFORM is of the platform its running OS is built for alone.
    def test_platform_of_the_running_os(self):
        self.write(self.paths.env_files[0], "MOWBITE_HARDWARE=false\n")
        self.assertEqual(self.install(A, platforms=["tron"])["result"], "installed")
        last = self.install(B, platforms=["xcore"])
        self.assertEqual((last["result"], last["reason"]), ("refused", bundle.PLATFORM_MISMATCH))
        self.assertEqual(self.install(C, platforms=["xcore", "tron"])["result"], "installed")

    # Without MOWBITE_PLATFORM the mower chosen in the app (platform.json of data_dir) counts before the running OS.
    def test_platform_chosen_in_the_app(self):
        self.write(self.paths.env_files[0], "MOWBITE_HARDWARE=false\n")
        self.write(self.paths.platform_note, '{"platform": "xcore", "t": 1}\n')
        last = self.install(A, platforms=["tron"])
        self.assertEqual((last["result"], last["reason"]), ("refused", bundle.PLATFORM_MISMATCH))
        self.assertEqual(self.install(B, platforms=["xcore"])["result"], "installed")

    # Bundles built before platforms and mowers without MOWBITE_PLATFORM take any bundle.
    def test_platform_unknown_installs(self):
        self.write(self.paths.env_files[0], "MOWBITE_PLATFORM=tron\n")
        self.assertEqual(self.install(A)["result"], "installed")
        self.write(self.paths.env_files[0], "MOWBITE_HARDWARE=false\n")
        self.assertEqual(self.install(B, platforms=["xcore"])["result"], "installed")

    def test_rollback_by_hand_blocks_the_newer(self):
        self.install(A)
        self.install(B)
        self.updater.rollback("os")
        self.assertEqual(self.updater.join()["revision"], A)
        self.assertEqual(self.blocked()[B]["reason"], "ROLLED_BACK_BY_HAND")
        status = self.updater.status()["components"][0]
        self.assertEqual((status["running"]["revision"], status["previous"]["revision"]), (A, B))

    def kept(self):
        one = self.updater.status()["components"][0]
        return tuple(one[key] and one[key]["revision"] for key in ("running", "previous", "before_previous"))

    def test_two_versions_back_and_none_of_the_three_is_lost(self):
        self.install(A)
        self.assertEqual(self.kept(), (A, None, None))
        self.install(B)
        self.install(C)
        self.assertEqual(self.kept(), (C, B, A))
        self.updater.rollback("os", A)
        self.assertEqual(self.updater.join()["revision"], A)
        self.assertEqual(self.kept(), (A, C, B))
        self.assertEqual(self.blocked()[C]["reason"], "ROLLED_BACK_BY_HAND")
        self.updater.rollback("os", B)
        self.updater.join()
        self.assertEqual(self.kept(), (B, A, C))
        self.updater.rollback("os")
        self.updater.join()
        self.assertEqual(self.kept(), (A, B, C))
        # An update lets the oldest go.
        self.assertEqual(self.install(D)["result"], "installed")
        self.assertEqual(self.kept(), (D, A, B))
        self.assertFalse(os.path.exists(self.paths.os.of(C)))

    # Else the night takes the skipped one as soon as the one left is gone from the index.
    def test_two_versions_back_keep_the_skipped_one_from_coming_by_itself(self):
        for revision in (A, B, C):
            self.install(revision)
        self.updater.rollback("os", A)
        self.updater.join()
        self.assertEqual({one: why["reason"] for one, why in self.blocked().items()},
                         {B: "ROLLED_BACK_BY_HAND", C: "ROLLED_BACK_BY_HAND"})

    def test_back_only_to_a_kept_version(self):
        self.install(A)
        self.install(B)
        for revision in (B, C, "current", "../x", ""):
            with self.assertRaises(Refused) as caught:
                self.updater.rollback("os", revision)
            self.assertEqual(caught.exception.reason, "UNKNOWN_REVISION", revision)
        self.assertEqual(self.kept(), (B, A, None))

    def test_the_third_version_goes_when_room_is_short(self):
        for revision in (A, B, C):
            self.install(revision)
        usage, room = shutil.disk_usage, [installer.THIRD_ROOM]
        shutil.disk_usage = lambda folder: usage(folder)._replace(free=room[0])
        try:
            self.updater.installer.prune()
            self.assertEqual(self.kept(), (C, B, A))
            room[0] -= 1
            self.updater.installer.prune()
            self.assertEqual(self.kept(), (C, B, None))
            self.assertFalse(os.path.exists(self.paths.os.of(A)))
        finally:
            shutil.disk_usage = usage

    def test_the_third_version_makes_room_for_an_update(self):
        for revision in (A, B, C):
            self.install(revision)
        self.room(short=1)
        self.assertEqual(self.install(D)["result"], "installed")
        self.assertEqual(self.kept(), (D, C, B))

    # Without room even then the update is refused, and nothing is lost for it.
    def test_the_third_version_stays_where_it_would_not_make_room(self):
        for revision in (A, B, C):
            self.install(revision)
        self.room(short=self.updater.installer.third_size() + 1)
        last = self.install(D)
        self.assertEqual((last["result"], last["reason"]), ("refused", "UPDATE_NO_SPACE"), last)
        self.assertEqual(self.kept(), (C, B, A))
        self.assertTrue(os.path.isdir(self.paths.os.of(A)))

    # The disk lacks short bytes for any update while A is there, and what A takes less without it.
    def room(self, short):
        check, usage = bundle.check_space, shutil.disk_usage
        taken = self.updater.installer.third_size()
        self.assertGreater(taken, 0)

        def space(staged, folder, freed=0):
            gone = 0 if os.path.isdir(self.paths.os.of(A)) else taken
            free = staged.size + bundle.SPACE_MARGIN - short + gone
            shutil.disk_usage = lambda _: usage(folder)._replace(free=free)
            try:
                check(staged, folder, freed)
            finally:
                shutil.disk_usage = usage
        bundle.check_space = space
        self.addCleanup(setattr, bundle, "check_space", check)

    def test_a_switch_that_fails_keeps_all_three(self):
        for revision in (A, B, C):
            self.install(revision)
        self.fake.broken.add(A)
        self.updater.rollback("os", A)
        self.assertEqual(self.updater.join()["result"], "failed")
        self.assertEqual(self.kept(), (C, B, A))

    # G58: while the login is armed no switch goes to an OS without it, also not back.
    def test_armed_login_refuses_an_os_without_it(self):
        self.install(A)
        self.install(B)
        seen = []
        self.updater.login_needs = lambda component, folder: seen.append((component, folder)) or "no login there"
        self.bundle(C)
        self.updater.check()
        last = self.run_update("os")
        self.assertEqual((last["result"], last["reason"]), ("refused", "LOGIN_NEEDS_NEWER"))
        self.updater.rollback("os")
        last = self.updater.join()
        self.assertEqual((last["result"], last["reason"]), ("refused", "LOGIN_NEEDS_NEWER"))
        self.assertEqual(self.updater.status()["components"][0]["running"]["revision"], B)
        self.assertEqual([c for c, _ in seen], ["os", "os"])
        self.assertTrue(seen[0][1].endswith(C) and seen[1][1].endswith(A))
        self.updater.login_needs = lambda component, folder: None
        self.assertEqual(self.run_update("os")["result"], "installed")

    def test_status_after_install(self):
        self.install(A)
        status = self.updater.status()
        component = status["components"][0]
        self.assertEqual(status["phase"], "idle")
        self.assertEqual(component["running"]["revision"], A)
        self.assertIsNone(component["previous"])
        self.assertIsInstance(component["installed_at"], int)
        self.assertEqual(component["crashes_since_install"], 0)
        self.assertEqual(status["last"]["result"], "installed")

    def test_abort_while_waiting_for_the_gate(self):
        self.install(A)
        self.fake.session(state="MOWING")
        self.bundle(B)
        self.updater.check()
        self.updater.gate_wait = 30
        phases = []
        seen = threading.Event()

        def changed(status):
            phases.append(status["phase"])
            if status["phase"] == "waiting_gate" and status["reason"] == "BUSY":
                seen.set()
        self.updater.on_change = changed
        updater.GATE_EVERY, every = 0.05, updater.GATE_EVERY
        try:
            self.updater.start("os", B)
            self.assertTrue(seen.wait(10))
            self.updater.abort()
            self.assertEqual(self.updater.join()["result"], "aborted")
        finally:
            updater.GATE_EVERY = every
        self.assertEqual(os.readlink(self.paths.os.current), A)

    # Left by an abort or a power cut: an unused installation and an unpack; current and previous stay.
    def left_behind(self):
        opt = self.paths.os.opt
        for name in (B, C, f".{C}.partial"):
            os.makedirs(os.path.join(opt, name, "x"))
        os.symlink(B, self.paths.os.previous)
        return opt

    def test_recover_removes_what_an_update_left(self):
        self.install(A)
        opt = self.left_behind()
        self.updater.recover()
        self.assertEqual(sorted(os.listdir(opt)), sorted([A, B, "current", "previous"]))

    # The OS stand-in deals with its data like the real one (data_store.py), under the full commit as on the mower.
    def with_data(self):
        spec = importlib.util.spec_from_file_location("data_store", os.path.join(
            os.path.dirname(os.path.realpath(__file__)), "../../src/mowbite_bringup/launch/data_store.py"))
        store = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(store)
        self.assertEqual(os.path.basename(self.paths.data_switch), store.SWITCH_FILE)
        self.settings = os.path.join(self.paths.data, "settings.json")
        self.told, start = [], self.fake.start

        def started():
            revision = os.readlink(self.paths.os.current)
            version = (revision + "0" * 40)[:40]
            os.close(store.prepare(self.paths.data, 1, version=version)[0])
            switch = store.read_switch(self.paths.data, version) or {}
            self.told.append((switch.get("way"), switch.get("from"), revision))
            if revision in self.fake.broken:
                self.write(self.settings, "broken")
            return start()
        self.fake.start = started
        return store

    def test_data_from_before_an_update_that_never_came_up(self):
        self.with_data()
        self.write(self.settings, "mine")
        self.install(A)
        self.assertEqual(self.install(B)["result"], "installed")
        self.fake.broken.add(C)
        self.assertEqual(self.install(C)["result"], "rolled_back")
        self.assertEqual(self.told, [("update", "", A), ("update", A, B), ("update", B, C), ("failed", C, B)])
        self.assertEqual(files.read_text(self.settings), "mine")
        self.assertEqual(files.read_text(os.path.join(self.paths.data, f"backup-of-{C}", "settings.json")), "broken")

    # By hand back to the one before: its data is the one of now; the newer one again is an update again.
    def test_data_of_now_by_hand(self):
        self.with_data()
        self.install(A)
        self.install(B)
        self.write(self.settings, "since")
        self.updater.rollback("os")
        self.assertEqual(self.updater.join()["result"], "installed")
        self.assertEqual(self.run_update("os", B)["result"], "installed")
        self.assertEqual(self.told[2:], [("back", B, A), ("update", A, B)])
        self.assertEqual(files.read_text(self.settings), "since")

    def test_going_back_does_not_need_its_word(self):
        self.install(A)
        self.fake.broken.add(B)
        write_new = files.write_new

        def full(path, text, *args, **kwargs):
            if path == self.paths.data_switch and '"failed"' in text:
                raise OSError(28, "No space left on device")
            return write_new(path, text, *args, **kwargs)
        files.write_new = full
        try:
            self.assertEqual(self.install(B)["result"], "rolled_back")
        finally:
            files.write_new = write_new
        self.assertEqual(os.readlink(self.paths.os.current), A)
        self.assertTrue(self.fake.running)

    # The power goes during the health check of B, after that the host goes back at the next boot.
    def cut_off(self, store, settled):
        self.write(self.settings, "mine")
        self.install(A)
        pending = []
        clear = self.updater.installer._clear_pending
        self.updater.installer._clear_pending = lambda: (pending.append(files.read_json(self.paths.os.pending)), clear())
        self.install(B)
        self.updater.installer._clear_pending = clear
        self.write(self.paths.os.pending, json.dumps(pending[-1]))
        self.write(self.settings, "of B")
        if settled:
            store.settle(self.paths.data)

    def test_data_back_after_a_cut_in_the_update(self):
        for settled, stopped, way, kept in ((False, True, "failed", "mine"), (True, True, "failed", "of B"),
                                            (False, False, "back", "of B")):
            with self.subTest(settled=settled, stopped=stopped):
                self.tearDown()
                self.setUp()
                self.cut_off(self.with_data(), settled)
                if stopped:
                    self.fake.stop()
                self.updater.recover(start_stopped=True)
                self.assertEqual(self.told[-1], (way, B, A))
                self.assertEqual(files.read_text(self.settings), kept)

    # A running OS that mows is not stopped to undo an unfinished switch: that waits for the gate of a switch.
    def test_recover_waits_for_the_gate_of_a_running_os(self):
        self.install(A)
        self.install(B)
        self.write(self.paths.os.pending, json.dumps({"from": A, "to": B}))
        self.fake.session(state="MOWING")
        stops = self.fake.stops
        self.updater.recover()
        self.assertEqual(self.fake.stops, stops)
        self.assertTrue(os.path.lexists(self.paths.os.pending))
        self.assertEqual(os.readlink(self.paths.os.current), B)
        self.fake.session()
        self.updater.recover_due()
        self.assertFalse(os.path.lexists(self.paths.os.pending))
        self.assertEqual(os.readlink(self.paths.os.current), A)
        self.assertTrue(self.fake.running)
        self.assertFalse(os.path.exists(self.paths.hold))

    # The new OS runs but its logic never starts: after HEALTH_WAIT of looks it is undone without its gate (N1).
    def test_recover_undoes_a_running_os_never_healthy(self):
        self.install(A)
        self.install(B)
        self.write(self.paths.os.pending, json.dumps({"from": A, "to": B}))
        os.remove(self.paths.session)
        self.updater.installer.health.wait = 0.3
        self.updater.recover()
        self.assertTrue(os.path.lexists(self.paths.os.pending))
        self.assertEqual(os.readlink(self.paths.os.current), B)
        time.sleep(0.35)
        self.updater.recover_due()
        self.assertFalse(os.path.lexists(self.paths.os.pending))
        self.assertEqual(os.readlink(self.paths.os.current), A)
        self.assertTrue(self.fake.running)
        self.assertEqual(self.updater.status()["last"]["reason"], "INTERRUPTED")

    # Healthy, but an emergency since the update stands that nobody can release: undone as well; one that answered
    # healthy and mows waits for its gate (test above).
    def test_recover_undoes_a_running_os_in_an_emergency_since_the_update(self):
        class Unsettled(installer.FilesOnly):
            def settled(self):
                return False, "emergency since the update: FIRMWARE_INCOMPATIBLE"
        self.install(A)
        self.install(B)
        self.write(self.paths.os.pending, json.dumps({"from": A, "to": B}))
        self.fake.session(emergency=True)
        health = self.updater.installer.health
        health.probe = Unsettled()
        self.updater.recover()
        self.assertFalse(os.path.lexists(self.paths.os.pending))
        self.assertEqual(os.readlink(self.paths.os.current), A)
        health.probe = installer.FilesOnly()
        self.install(B)
        self.write(self.paths.os.pending, json.dumps({"from": A, "to": B}))
        self.fake.session(emergency=True)
        self.updater.recover()
        self.assertTrue(os.path.lexists(self.paths.os.pending))

    # Healthy once, then no robot_state at a connected broker and no hold: after HEALTH_WAIT of looks it is undone
    # without its gate. Without the broker its silence tells nothing.
    def test_recover_undoes_a_running_os_that_fell_silent(self):
        class Quiet(installer.FilesOnly):
            heard = True

            def hears(self):
                return self.heard
        self.install(A)
        self.install(B)
        self.write(self.paths.os.pending, json.dumps({"from": A, "to": B}))
        self.fake.grant = False
        health = self.updater.installer.health
        health.probe, health.wait = Quiet(), 0.3
        self.updater.judges_by_broker = True
        connected = [True]
        self.updater.connected = lambda: connected[0]

        def look(seconds):
            until = time.monotonic() + seconds
            while time.monotonic() < until:
                self.updater.recover_due()
                time.sleep(0.05)
        self.updater.recover()
        look(0.5)
        self.assertEqual(os.readlink(self.paths.os.current), B)
        health.probe.heard, connected[0] = False, False
        look(0.5)
        self.assertEqual(os.readlink(self.paths.os.current), B)
        connected[0] = True
        look(0.2)
        self.assertEqual(os.readlink(self.paths.os.current), B)
        look(0.3)
        self.assertFalse(os.path.lexists(self.paths.os.pending))
        self.assertEqual(os.readlink(self.paths.os.current), A)
        self.assertTrue(self.fake.running)

    # A never healthy OS is looked at also while recover_due waits after a refused hold.
    def test_recover_due_looks_at_the_os_while_it_waits_after_a_refused_hold(self):
        self.install(A)
        self.install(B)
        self.write(self.paths.os.pending, json.dumps({"from": A, "to": B}))
        self.updater._recover_after = time.monotonic() + 3600
        os.remove(self.paths.session)
        self.updater.recover_due()
        self.assertFalse(os.path.lexists(self.paths.os.pending))
        self.assertEqual(os.readlink(self.paths.os.current), A)

    # A probe blocks the loop for up to two answers: a waiting switch probes its OS every BROKEN_PROBE_EVERY with one
    # systemctl per look, and once more before the verdict, so an OS healthy just in time stays.
    def test_a_waiting_switch_probes_its_os_seldom(self):
        self.install(A)
        self.install(B)
        self.write(self.paths.os.pending, json.dumps({"from": A, "to": B}))
        self.updater._recover_after = time.monotonic() + 3600
        health = self.updater.installer.health
        health.wait = 0.3
        probes, shows, show = [], [], self.fake.show
        self.fake.show = lambda: shows.append(1) or show()
        health.answers = lambda since: probes.append(since) or (None, "rpc.methods does not answer")
        for _ in range(3):
            self.updater.recover_due()
        self.assertEqual((len(probes), len(shows)), (1, 3))
        time.sleep(0.35)
        health.answers = lambda since: probes.append(since) or (True, "ok")
        self.updater.recover_due()
        self.assertEqual(len(probes), 2)
        self.assertTrue(os.path.lexists(self.paths.os.pending))
        self.assertEqual(os.readlink(self.paths.os.current), B)

    # Past the verdict an OS that mows is not probed on every look: the last probe comes once.
    def test_past_the_verdict_the_probe_comes_once(self):
        self.install(A)
        self.install(B)
        self.write(self.paths.os.pending, json.dumps({"from": A, "to": B}))
        self.updater._recover_after = time.monotonic() + 3600
        self.fake.session(state="MOWING")
        health = self.updater.installer.health
        health.wait = 0.2
        probes = []
        health.answers = lambda since: probes.append(since) or (None, "rpc.methods does not answer")
        self.updater.recover_due()
        time.sleep(0.25)
        for _ in range(3):
            self.updater.recover_due()
        self.assertEqual(len(probes), 2)
        self.assertTrue(os.path.lexists(self.paths.os.pending))

    # One that waited while the OS stopped is undone at the next look; after a refused hold not before RECOVER_RETRY.
    def test_recover_due_asks_again_only_after_a_refused_hold(self):
        self.install(A)
        self.install(B)
        self.write(self.paths.os.pending, json.dumps({"from": A, "to": B}))
        holds = len(self.fake.holds)
        self.fake.state = "deactivating"
        self.updater.recover()
        self.assertEqual(len(self.fake.holds), holds)
        self.fake.state = None
        self.fake.grant = False
        self.updater.recover_due()
        self.assertTrue(os.path.lexists(self.paths.os.pending))
        holds = len(self.fake.holds)
        self.fake.grant = True
        self.updater.recover_due()
        self.assertEqual(len(self.fake.holds), holds)
        self.updater._recover_after = 0.0
        self.updater.recover_due()
        self.assertFalse(os.path.lexists(self.paths.os.pending))
        self.assertEqual(os.readlink(self.paths.os.current), A)

    def test_left_installations_go_before_the_space_check(self):
        self.install(A)
        self.left_behind()
        self.bundle(D)
        self.updater.check()
        seen, check_space = [], updater.bundle.check_space

        def space(staged, folder):
            seen.append(sorted(os.listdir(folder)))
            check_space(staged, folder)
        updater.bundle.check_space = space
        try:
            self.assertEqual(self.run_update("os", D)["result"], "installed")
        finally:
            updater.bundle.check_space = check_space
        self.assertEqual(seen, [sorted([A, B, "current", "previous"])])

    def test_nothing_is_pruned_while_pending_is_unreadable(self):
        self.install(A)
        opt = self.left_behind()
        self.write(self.paths.os.pending, "{")
        self.updater.installer.prune()
        self.assertIn(C, os.listdir(opt))
        self.assertIn(f".{C}.partial", os.listdir(opt))

    def test_one_at_a_time(self):
        self.install(A)
        self.fake.session(state="MOWING")
        self.bundle(B)
        self.updater.check()
        self.updater.gate_wait = 30
        self.updater.start("os", B)
        with self.assertRaises(Refused) as caught:
            self.updater.start("os", B)
        self.assertEqual(caught.exception.reason, "BUSY")
        self.updater.abort()
        self.updater.join()

    def test_no_newer(self):
        with self.assertRaises(Refused) as caught:
            self.updater.start("os")
        self.assertEqual(caught.exception.reason, "NO_NEWER")


class AutoTest(Base):
    def setUp(self):
        super().setUp()
        self.write(self.paths.prefix + "/run/systemd/timesync/synchronized", "")
        self.updater.set_auto(True, "00:00", "23:59")
        self.updater.remember_app("1.5.0")

    def test_tick_keeps_to_its_window(self):
        self.bundle(A)
        self.updater.check()
        self.run_update("os", A)
        self.bundle(B)
        self.updater.set_auto(True, "02:00", "05:00")
        for clock, busy in (("01:59", False), ("12:00", False), ("05:00", False), ("02:00", True)):
            with self.subTest(clock=clock):
                self.updater.tick(time.mktime(time.strptime(f"2026-07-01 {clock}", "%Y-%m-%d %H:%M")))
                self.assertEqual(self.updater.busy(), busy)
        self.updater.join()
        self.assertEqual(os.readlink(self.paths.os.current), B)

    def test_tick_installs(self):
        self.bundle(A)
        self.updater.tick()
        self.assertEqual(self.updater.join()["result"], "installed")

    def test_gate_given_up_at_the_end_of_the_window(self):
        self.bundle(A)
        given = {}
        self.updater.start = lambda *args, **kwargs: given.update(kwargs)
        now = time.time()
        self.updater.tick(now)
        left = updater.window_left(time.localtime(now), "23:59")
        self.assertAlmostEqual(given["gate_until"] - time.monotonic(), left, delta=2)

    def test_no_sure_clock(self):
        os.remove(self.paths.prefix + "/run/systemd/timesync/synchronized")
        self.bundle(A)
        self.updater.tick()
        self.assertFalse(self.updater.busy())
        self.assertIsNone(self.updater.state["last"])

    def test_app_too_old(self):
        self.updater.remember_app("1.3.9")
        self.bundle(A)
        self.updater.tick()
        self.assertIsNone(self.updater.state["last"])

    def test_blocked_not_again(self):
        self.fake.broken.add(A)
        self.bundle(A)
        self.updater.tick()
        self.assertEqual(self.updater.join()["result"], "failed")
        self.updater.state["last"] = None
        self.updater.tick()
        self.assertIsNone(self.updater.state["last"])

    # An OS that halted for want of room is not switched to again each night, only once data_dir has more room.
    def test_no_room_not_again_until_there_is_more(self):
        self.bundle(A)
        self.updater.tick()
        self.updater.join()
        start, free = self.fake.start, [10 ** 9]
        self.updater._data_free = lambda: free[0]

        def halting():
            started = start()
            self.write(self.paths.halt, "MOWBITE_OS_HALT reason=DATA_NO_SPACE data_schema=3 image_schema=3 No room.\n")
            return started
        self.fake.start = halting
        self.bundle(B)
        now = time.time()
        self.updater.tick(now)
        self.assertEqual(self.updater.join()["reason"], "UNHEALTHY")
        self.fake.start = start
        os.remove(self.paths.halt)
        self.updater.state["last"] = None
        later = now + updater.AUTO_AGAIN + 1
        self.updater.tick(later)
        self.assertFalse(self.updater.busy())
        self.assertIsNone(self.updater.state["last"])
        free[0] += updater.NO_SPACE_MORE
        self.updater.tick(later)
        self.assertEqual(self.updater.join()["result"], "installed")
        self.assertIsNone(self.updater.state["no_space"])

    # A gate that stays closed is not tried again every few minutes with a copy of the bundle each time.
    def test_each_revision_once_a_night(self):
        self.bundle(A)
        self.updater.tick()
        self.updater.join()
        self.fake.session(charging=False)
        self.bundle(B)
        now = time.time()
        self.updater.tick(now)
        self.assertEqual(self.updater.join()["reason"], "NO_DOCK_CONTACT")
        self.updater.state["last"] = None
        self.updater.tick(now + 600)
        self.assertFalse(self.updater.busy())
        self.assertIsNone(self.updater.state["last"])
        self.fake.session()
        self.updater.set_auto(True, "00:00", "23:59")
        later = now + updater.AUTO_AGAIN + 1
        # 23:59 is outside the window of this test.
        later += 120 if time.localtime(later)[3:5] == (23, 59) else 0
        self.updater.tick(later)
        self.assertEqual(self.updater.join()["result"], "installed")

    def test_os_stopped_by_hand_is_left_alone(self):
        self.bundle(A)
        self.updater.tick()
        self.updater.join()
        self.fake.stop()
        self.bundle(B)
        self.updater.state["last"] = None
        self.updater.tick()
        self.assertFalse(self.updater.busy())
        self.assertIsNone(self.updater.state["last"])
        self.assertFalse(self.fake.running)
        # After a crash loop the update may be the way out.
        self.fake.state = "failed"
        self.updater.tick()
        self.assertEqual(self.updater.join()["result"], "installed")

    def test_set_auto_checked(self):
        with self.assertRaises(Refused):
            self.updater.set_auto(True, "25:00", "05:00")
        with self.assertRaises(Refused):
            self.updater.set_auto("yes", "02:00", "05:00")


class ProcessCarrierTest(unittest.TestCase):
    """The carrier for tests and compose: one session, found again by its pid file, stopped as a whole."""

    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.dir, True)
        self.ran = os.path.join(self.dir, "ran")
        self.pid_file = os.path.join(self.dir, "run/os.pid")

    def carrier(self, script):
        command = os.path.join(self.dir, "run-os")
        with open(command, "w") as f:
            f.write(f"#!/bin/sh\necho $$ >> {self.ran}\n{script}\n")
        os.chmod(command, 0o755)
        process = carrier.Process(command, self.pid_file, dict(os.environ), stop_wait=2.0)
        self.addCleanup(process.stop)
        return process

    def wait_for(self, check, seconds=5.0):
        deadline = time.monotonic() + seconds
        while not check() and time.monotonic() < deadline:
            time.sleep(0.02)
        return check()

    def test_found_by_its_pid_file_and_stopped(self):
        process = self.carrier("exec sleep 60")
        self.assertTrue(process.start())
        self.assertTrue(self.wait_for(lambda: os.path.exists(self.ran)))
        again = carrier.Process(process.command, self.pid_file, {})
        self.assertTrue(again.active())
        self.assertTrue(again.start())
        again.stop()
        self.assertFalse(process.active())
        self.assertFalse(os.path.exists(self.pid_file))
        with open(self.ran) as f:
            self.assertEqual(1, len(f.read().split()))

    def test_session_without_its_leader_still_runs(self):
        process = self.carrier("sleep 60 &\nexit 0")
        self.assertTrue(process.start())
        self.assertTrue(self.wait_for(lambda: process._child.poll() is not None))
        self.assertTrue(process.active())
        self.assertTrue(process.start())
        with open(self.ran) as f:
            self.assertEqual(1, len(f.read().split()), "a second OS beside the rest of the first")
        process.stop()
        self.assertFalse(process.active())

    def test_nothing_runs_when_the_pid_file_was_not_written(self):
        child = subprocess.Popen(["/bin/sh", "-c", carrier.Process.GO, "/bin/sh", "-c", f"echo x > {self.ran}"],
                                 stdin=subprocess.PIPE)
        child.stdin.close()
        self.assertEqual(1, child.wait(5))
        self.assertFalse(os.path.exists(self.ran))

    def test_stop_of_a_session_already_gone(self):
        process = self.carrier("exit 0")
        self.assertTrue(process.start())
        self.assertTrue(self.wait_for(lambda: not process.active()))
        process.stop()
        process.stop()

    def test_a_session_that_does_not_end_is_refused(self):
        process = self.carrier("exec sleep 60")
        self.assertTrue(process.start())
        self.assertTrue(self.wait_for(lambda: os.path.exists(self.ran)))
        process.stop_wait, process.KILL_WAIT = 0.1, 0.1
        stays = process._pid
        process._pid = lambda: stays() or 1
        with self.assertRaises(Refused):
            process.stop()
        process._pid = stays


class HealthTest(unittest.TestCase):
    class Running:
        def active(self):
            return True

        def show(self):
            return "active", None, 1

    def health(self, answers, seen=None):
        root = tempfile.mkdtemp(prefix="mowbite-host-")
        self.addCleanup(shutil.rmtree, root)
        check = installer.Health(paths.Paths(root), self.Running(), wait=10, stable=0.05, every=0.01)

        def once(since, entered):
            if seen is not None:
                seen.append(since)
            return (*next(answers), 1)
        check.once = once
        return check

    # One late answer within the stable time is no verdict; HEALTH_MISSES in a row are.
    def test_one_miss_is_no_verdict(self):
        ok, late = (True, "ok"), (None, "rpc.methods does not answer")
        answers = itertools.chain([ok, late], itertools.repeat(ok))
        self.assertEqual(self.health(answers).wait_healthy(time.time()), (True, "ok"))
        answers = itertools.chain([ok], itertools.repeat(late))
        self.assertEqual(self.health(answers).wait_healthy(time.time()),
                         (False, "no longer healthy: rpc.methods does not answer"))
        # Every other look missed: never three in a row, but too many in all.
        check = self.health(itertools.cycle([ok, late]))
        check.stable = 1.0
        self.assertEqual(check.wait_healthy(time.time()), (False, "no longer healthy: rpc.methods does not answer"))

    # The stable time is told from the first healthy answer on.
    def test_progress_from_the_first_healthy_answer(self):
        told = []
        answers = itertools.chain([(None, "the logic has not started")] * 3, itertools.repeat((True, "ok")))
        check = self.health(answers)
        self.assertEqual(check.wait_healthy(time.time(), lambda *step: told.append(step)), (True, "ok"))
        self.assertEqual(told[0], (0, 0.05))
        self.assertEqual(told, sorted(told))
        self.assertLess(told[-1][0], 0.05)
        told.clear()
        check = self.health(itertools.repeat((None, "the logic has not started")))
        check.wait = 0.05
        self.assertFalse(check.wait_healthy(time.time(), lambda *step: told.append(step))[0])
        self.assertEqual(told, [])

    # A clock set back while it waits moves the start along with it.
    def test_clock_set_back(self):
        seen = []
        check = self.health(itertools.repeat((True, "ok")), seen)
        since = time.time()
        real = time.time
        try:
            installer.time.time = lambda: real() - 3600
            self.assertTrue(check.wait_healthy(since)[0])
        finally:
            installer.time.time = real
        self.assertLess(seen[-1], since - 3000)


class HelpersTest(unittest.TestCase):
    # A platforms that is no list of names fits no mower; none or an empty list fits every one.
    def test_fits_platform(self):
        for platforms, fits in ((None, True), ([], True), (["tron"], True), (["nx60i"], False), ("tron", False),
                                ("nx60i", False), (["tron", 1], False), (["tron", ""], False), ({"tron": 1}, False)):
            meta = {} if platforms is None else {"platforms": platforms}
            self.assertEqual(bundle.fits_platform(meta, "tron"), fits, platforms)

    # Tools of the rootfs take the lock by this path (mowbite-measure); a bundle of the host does not renew them.
    def test_the_lock_keeps_its_path(self):
        self.assertEqual(paths.Paths().lock, "/run/mowbite-host.lock")

    # The environment files as systemd reads them: quotes, blanks and both kinds of comments.
    def test_env_as_systemd_reads_it(self):
        root = tempfile.mkdtemp(prefix="mowbite-host-")
        self.addCleanup(shutil.rmtree, root)
        where = paths.Paths(root)
        os.makedirs(os.path.dirname(where.env_files[1]))
        with open(where.env_files[1], "w") as f:
            f.write('MOWBITE_MQTT_PORT="1884"\n; note\n# note\n MOWBITE_PLATFORM = \'tron\'\nA="x\nB=""\n')
        self.assertEqual(where.env(), {"MOWBITE_MQTT_PORT": "1884", "MOWBITE_PLATFORM": "tron", "A": '"x', "B": ""})

    def test_window_left(self):
        at = time.struct_time((2026, 11, 11, 4, 59, 30, 2, 315, 0))
        self.assertEqual(updater.window_left(at, "05:00"), 30)
        at = time.struct_time((2026, 11, 11, 23, 0, 0, 2, 315, 0))
        self.assertEqual(updater.window_left(at, "02:00"), 3 * 3600)

    def test_versions(self):
        self.assertTrue(updater.app_suffices("1.4.0", "1.4.0"))
        self.assertTrue(updater.app_suffices("1.10.0", "1.9.3"))
        self.assertFalse(updater.app_suffices("1.4.0-beta.1", "1.4.0"))
        self.assertTrue(updater.app_suffices("v1.4.1", "1.4.0"))
        # Among pre-releases as well: the oldest app for an OS is often one of them.
        order = ("1.4.9", "1.5.0-beta.5", "1.5.0-beta.5-dev.42", "1.5.0-beta.40", "1.5.0-preview.4", "1.5.0-preview.34",
                 "1.5.0", "1.5.1-beta.1")
        for i, app in enumerate(order):
            for k, need in enumerate(order):
                self.assertEqual(updater.app_suffices(app, need), i >= k, (app, need))
        self.assertFalse(updater.app_suffices(None, "1.4.0"))
        self.assertTrue(updater.app_suffices(None, None))

    def test_window(self):
        at = time.struct_time((2026, 11, 10, 3, 0, 0, 1, 314, 0))
        self.assertTrue(updater.in_window(at, "02:00", "05:00"))
        self.assertTrue(updater.in_window(at, "23:00", "04:00"))
        self.assertFalse(updater.in_window(at, "04:00", "23:00"))


if __name__ == "__main__":
    unittest.main()
