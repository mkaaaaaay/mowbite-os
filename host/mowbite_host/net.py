"""Bundles from the net: a signed index.json at a fixed HTTPS address and, per component, its newest fitting bundle
downloaded into a folder of their own, which is then read like the inbox.

Only HTTPS with a checked certificate, redirects only to github.com and *.githubusercontent.com. The index is at most
origin.MAX_INDEX and signed for mowbite-index, has schema 1 and a serial that never goes back; each entry names its
release file as url (<tag>/<file>, relative to BASE) and its channel, stable or preview (preview takes both). A bundle
is downloaded when it is newer than what is installed, no larger than its entry and bundle.MAX_BUNDLE of its component,
with SPARE left free beside it, one at a time; it is kept only when size and sha256 are those of its entry, and its
signature is checked again when it is installed. A download that broke off leaves its part (PART), at most one per
component and PART_DAYS old, and the next one goes on from there. Downloading never installs.
"""
import hashlib
import http.client
import json
import math
import os
import re
import shutil
import ssl
import threading
import time
import urllib.error
import urllib.parse
import urllib.request

from mowbite_host import Refused, bundle, origin

BASE = "https://github.com/mkaaaaaay/mowbite-releases/releases/download/"
INDEX_URL = BASE + "index/" + origin.INDEX
SCHEMA = 1
# notes of an entry: what a release brings for its users, one thing a line, in each of these languages.
LANGUAGES = ("de", "en")
MAX_NOTE = 1000
CHANNELS = {"stable": ("stable",), "preview": ("stable", "preview")}
HOSTS = re.compile(r"github\.com|[a-z0-9-]+\.githubusercontent\.com")
URL = re.compile(r"[A-Za-z0-9._-]+/[A-Za-z0-9._-]+")
CONNECT_S = 15.0
INDEX_S = 60.0
BUNDLE_S = 30 * 60.0
SPARE = 500 * 1024 * 1024
NEW = ".new"
PART = ".part"
PART_DAYS = 7
# A progress is told at most this often and at the end.
PROGRESS_EVERY = 1.0


class Failed(Exception):
    """result: unreachable, bad_index, too_large, no_space, bad_bundle or wifi_wait."""

    def __init__(self, result, message):
        super().__init__(message)
        self.result = result


def _allowed(url):
    parts = urllib.parse.urlsplit(url)
    if parts.scheme != "https" or not HOSTS.fullmatch(parts.hostname or ""):
        raise Failed("unreachable", f"{url} is no allowed address")


class _Redirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        _allowed(newurl)
        return super().redirect_request(req, fp, code, msg, headers, newurl)


# Writes url into path: at most limit bytes within seconds. What path holds already is kept when the server goes on
# from there, else it starts over. progress(done, total) from the first answer on, its first done being what was kept.
def download(url, path, limit, seconds, progress=lambda done, total: None):
    _allowed(url)
    have = os.path.getsize(path) if os.path.exists(path) else 0
    request = urllib.request.Request(url, headers={"Range": f"bytes={have}-"} if have else {})
    opener = urllib.request.build_opener(urllib.request.HTTPSHandler(context=ssl.create_default_context()),
                                         _Redirect())
    deadline = time.monotonic() + seconds
    try:
        with opener.open(request, timeout=CONNECT_S) as answer:
            goes_on = answer.status == 206 and str(answer.headers.get("Content-Range")).startswith(f"bytes {have}-")
            if answer.status != 200 and not goes_on:
                os.remove(path)
                raise Failed("unreachable", f"{url}: {answer.status} from byte {have}")
            got = have if goes_on else 0
            length = answer.headers.get("Content-Length")
            total = got + int(length) if length is not None and length.isdigit() else None
            if total is not None and total > limit:
                raise Failed("too_large", f"{url} has {total} bytes, more than {limit}")
            with open(path, "ab" if goes_on else "wb") as f:
                progress(got, total)
                while chunk := answer.read(1 << 16):
                    got += len(chunk)
                    if got > limit:
                        raise Failed("too_large", f"{url} has more than {limit} bytes")
                    if time.monotonic() > deadline:
                        raise Failed("unreachable", f"{url} took longer than {seconds:.0f} s")
                    f.write(chunk)
                    progress(got, total)
            # A connection that breaks ends the reading like the end of the file does.
            if total is not None and got < total:
                raise Failed("unreachable", f"{url} broke off after {got} of {total} bytes")
    except urllib.error.HTTPError as error:
        # What is there does not fit the file any more (416): the next one starts over.
        if error.code == 416 and have:
            os.remove(path)
        raise Failed("unreachable", f"{url}: {error}")
    except (urllib.error.URLError, http.client.HTTPException, OSError, ValueError) as error:
        raise Failed("unreachable", f"{url}: {error}")


def _sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as f:
        while chunk := f.read(1 << 20):
            digest.update(chunk)
    return digest.hexdigest()


def _entry_ok(entry):
    if not isinstance(entry, dict) or entry.get("component") not in bundle.MAX_BUNDLE:
        return False
    url = entry.get("url")
    if not isinstance(url, str) or not URL.fullmatch(url) or entry.get("file") != url.split("/")[1]:
        return False
    if entry["file"].startswith(".") or entry.get("channel") not in CHANNELS["preview"]:
        return False
    return (all(isinstance(entry.get(key), str) for key in ("revision", "sha256")) and
            all(isinstance(entry.get(key), int) and entry[key] > 0 for key in ("serial", "size")))


# The notes of an entry as {language: text}, None without them or with others than publish.py writes.
def notes_of(entry):
    notes = entry.get("notes")
    if not isinstance(notes, dict) or not all(isinstance(notes.get(name), str) and notes[name].strip()
                                              and len(notes[name]) <= MAX_NOTE for name in LANGUAGES):
        return None
    return {name: notes[name] for name in LANGUAGES}


# The net origin, None when the environment files of the OS say MOWBITE_UPDATE_NET=off.
def of(paths):
    return None if paths.env().get("MOWBITE_UPDATE_NET", "on") == "off" else Net(paths)


class Net:
    """The folder paths.net, filled by a thread of its own. fetch(url, path, limit, seconds, progress) is download, a
    stand-in in tests, progress only given for a bundle. on_progress: called after every change of download. The other
    methods are those of origin.Inbox for the updater, each under the lock the thread takes to
    change the folder."""

    def __init__(self, paths, fetch=download):
        self.paths, self.fetch = paths, fetch
        self.folder = paths.net
        self.inbox = origin.Inbox(paths, self.folder)
        self.lock = threading.Lock()
        self.done = threading.Event()
        self.result = None
        self._thread = None
        # False while data go over the modem and the owner keeps updates off it (cellular.downloads_allowed).
        self.may_download = lambda: True
        # The bundle that is being downloaded, as origin.download of update.status tells it; None without one.
        self.download = None
        self.on_progress = lambda: None
        # The entries of the index in the channel of the last candidates(), downloaded or not.
        self.listed = []

    def busy(self):
        return bool(self._thread and self._thread.is_alive())

    # Starts a refresh unless one runs; done is set when it ended, with its result in result.
    def start(self, channel, index_serial, serial_of, platform=None):
        if self.busy():
            return
        # A result not taken yet is replaced by the one of this refresh.
        self.done.clear()
        self._thread = threading.Thread(target=self._run, args=(channel, index_serial, serial_of, platform),
                                        daemon=True)
        self._thread.start()

    def _run(self, *args):
        try:
            self.result = self.refresh(*args)
        except Exception as error:  # noqa: BLE001 - the status has to say it, the host goes on
            self.result = {"result": "failed", "message": f"{type(error).__name__}: {error}"}
        self.result["checked_at"] = int(time.time())
        self.done.set()

    # Index, then the newest bundle per component newer than serial_of(component) in channel; {result, message,
    # index_serial, index_date, parts after a failure (_part_sizes)}.
    def refresh(self, channel, index_serial, serial_of, platform=None):
        os.makedirs(self.folder, mode=0o700, exist_ok=True)
        new = os.path.join(self.folder, NEW)
        shutil.rmtree(new, ignore_errors=True)
        os.mkdir(new, mode=0o700)
        self._drop_parts(lambda part: time.time() - os.lstat(part).st_mtime < PART_DAYS * 86400)
        try:
            index = self._index(new, index_serial)
            failure = None
            wanted = self._wanted(index["bundles"], channel, serial_of, platform)
            names = {entry["file"] + PART for entry in wanted}
            self._drop_parts(lambda part: os.path.basename(part) in names)
            for entry in wanted:
                try:
                    self._bundle(new, entry)
                except Failed as why:
                    failure = failure or why
            self._place(new, index["bundles"])
            result = {"result": "ok", "message": None}
            if failure:
                result = {"result": failure.result, "message": str(failure), "parts": self._part_sizes()}
            return {**result, "index_serial": index["serial"], "index_date": index.get("date")}
        except Failed as why:
            return {"result": why.result, "message": str(why), "parts": self._part_sizes()}
        finally:
            shutil.rmtree(new, ignore_errors=True)

    def _parts(self):
        return [os.path.join(self.folder, name) for name in os.listdir(self.folder) if name.endswith(PART)]

    def _drop_parts(self, keep):
        for part in self._parts():
            if not keep(part):
                os.remove(part)

    # The bundles that came only in part: {name: bytes}.
    def _part_sizes(self):
        return {os.path.basename(part): os.path.getsize(part) for part in self._parts()}

    # progress of download for the bundle of entry, into self.download.
    def _progress(self, entry):
        told, resumed = -math.inf, None

        def tell(done, total):
            nonlocal told, resumed
            now, size = time.monotonic(), entry["size"]
            if resumed is None:
                resumed = done > 0
            elif done < size and now - told < PROGRESS_EVERY:
                return
            told = now
            self.download = {"component": entry["component"], "revision": entry["revision"],
                             "version": entry.get("version"), "bytes": done, "size": size,
                             "percent": min(100, done * 100 // size), "resumed": resumed}
            self.on_progress()
        return tell

    def _index(self, new, index_serial):
        path = os.path.join(new, origin.INDEX)
        self.fetch(INDEX_URL, path, origin.MAX_INDEX, INDEX_S)
        self.fetch(INDEX_URL + ".sig", path + ".sig", bundle.MAX_SIGNATURE, INDEX_S)
        try:
            bundle.verify(path, path + ".sig", "index", self.paths.signers)
            with open(path) as f:
                index = json.load(f)
        except (Refused, OSError, ValueError) as error:
            raise Failed("bad_index", f"the index cannot be used: {error}")
        if (not isinstance(index, dict) or index.get("schema") != SCHEMA or not isinstance(index.get("serial"), int)
                or not isinstance(index.get("bundles"), list)):
            raise Failed("bad_index", "the index lacks schema 1, serial or bundles")
        if index["serial"] < index_serial:
            raise Failed("bad_index", f"index serial {index['serial']} is older than the {index_serial} seen")
        index["bundles"] = [entry for entry in index["bundles"] if _entry_ok(entry)]
        return index

    @staticmethod
    def _wanted(entries, channel, serial_of, platform=None):
        best = {}
        for entry in entries:
            component = entry["component"]
            if (entry["channel"] in CHANNELS[channel] and entry["serial"] > serial_of(component)
                    and bundle.fits_platform(entry, platform)):
                if component not in best or entry["serial"] > best[component]["serial"]:
                    best[component] = entry
        return list(best.values())

    def _bundle(self, new, entry):
        kept = os.path.join(self.folder, entry["file"])
        if (os.path.isfile(kept) and os.path.isfile(kept + ".sig") and os.path.getsize(kept) == entry["size"]
                and _sha256(kept) == entry["sha256"]):
            return
        if entry["size"] > bundle.MAX_BUNDLE[entry["component"]]:
            raise Failed("too_large", f"{entry['file']} has {entry['size']} bytes, more than a bundle may")
        part = kept + PART
        have = os.path.getsize(part) if os.path.isfile(part) else 0
        if shutil.disk_usage(self.folder).free < entry["size"] - have + SPARE:
            raise Failed("no_space", f"{entry['file']} needs {entry['size'] - have + SPARE} bytes free")
        if not self.may_download():
            raise Failed("wifi_wait", f"{entry['file']} waits for WLAN: updates over the modem are off")
        try:
            if have != entry["size"]:
                self.fetch(BASE + entry["url"], part, entry["size"], BUNDLE_S, self._progress(entry))
            if os.path.getsize(part) != entry["size"] or _sha256(part) != entry["sha256"]:
                raise Failed("bad_bundle", f"{entry['file']} is not the file its index names")
        except Failed as why:
            # Nothing of a wrong file is gone on with.
            if why.result in ("bad_bundle", "too_large") and os.path.exists(part):
                os.remove(part)
            raise
        finally:
            if self.download is not None:
                self.download = None
                self.on_progress()
        signature = os.path.join(new, entry["file"] + ".sig")
        self.fetch(BASE + entry["url"] + ".sig", signature, bundle.MAX_SIGNATURE, INDEX_S)
        with self.lock:
            os.replace(signature, kept + ".sig")
            os.replace(part, kept)

    # The new index in place; files it does not name leave.
    def _place(self, new, entries):
        names = {origin.INDEX, origin.INDEX + ".sig", NEW}
        for entry in entries:
            names |= {entry["file"], entry["file"] + ".sig", entry["file"] + PART}
        with self.lock:
            # Signature first: a reader between the two sees a mismatch and no candidates, never an unsigned index.
            os.replace(os.path.join(new, origin.INDEX + ".sig"), os.path.join(self.folder, origin.INDEX + ".sig"))
            os.replace(os.path.join(new, origin.INDEX), os.path.join(self.folder, origin.INDEX))
            for name in os.listdir(self.folder):
                path = os.path.join(self.folder, name)
                if name not in names:
                    shutil.rmtree(path) if os.path.isdir(path) and not os.path.islink(path) else os.remove(path)

    # The candidates of channel: [{... like origin.Inbox, from "net"}].
    def candidates(self, channel):
        with self.lock:
            if not os.path.isfile(os.path.join(self.folder, origin.INDEX)):
                self.listed = []
                return []
            found = self.inbox.candidates()
            self.listed = [entry for entry in self.inbox.indexed if entry.get("channel") in CHANNELS[channel]]
        return [{**c, "from": "net"} for c in found if c.get("channel") in CHANNELS[channel]]

    def prune(self, candidates, serial_of):
        with self.lock:
            return self.inbox.prune(candidates, serial_of)

    # Under the lock: the folder does not change while the bundle is copied out.
    def stage(self, candidate, progress=None):
        with self.lock:
            return self.inbox.stage(candidate, progress)

    def install_stage(self):
        return self.inbox.install_stage()
