"""The updater of MowBite OS for its components os and app: what is there, one update at a time, by hand or at night.

Phases: idle, verifying, unpacking, waiting_gate, switching, checking. The last result {result installed|rolled_back|
refused|aborted|failed, reason, message, revision, t} stays until the next one. A revision that ended rolled_back or
failed, that was taken back by hand or that cannot run on this mower is blocked: never installed by itself again, only
by hand (rule P4). By itself a revision is tried once a night, and an OS stopped by hand is left alone.

The OS switches through its gate and starts again. The app switches at any time: only files change, nothing that runs
is touched. The host switches at any time as well and ends; its result comes from the new one once it confirmed
itself, or from the note of mowbite_boot when it went back. An own app that does not go with the installed OS is not
installed; one already installed is left aside (installer.settle). The planner comes with the OS alone: a bundle of
it, for hosts from before, is left out.

The kernel and the base system of a Tron are no components of the list: kernel and base of the status, each with a way
of its own (kernel_update.py, base_update.py).
"""
import json
import os
import re
import shutil
import threading
import time

import mowbite_host
from mowbite_host import (Aborted, Refused, bundle, carrier as carriers, compat, files, firmware_hold, gate, kernel,
                          net, origin, trial)
from mowbite_host.compat import app_suffices
from mowbite_host.installer import HOLD_SECONDS, AppFiles, HostInstaller, Installer, drop_own_planner, os_meta, skipped
from mowbite_host.base_update import BASE, NAME as BASE_NAME, BaseUpdates
from mowbite_host.firmware_update import FirmwareUpdates
from mowbite_host.kernel_update import KERNEL, NAME as KERNEL_NAME, KernelUpdates
from mowbite_host.update_chain import UpdateChain

COMPONENTS = {"os": "MowBite OS", "app": "MowBite App", "host": "MowBite Host"}
NAMES = {**COMPONENTS, KERNEL: KERNEL_NAME, BASE: BASE_NAME}
# The order the automatic takes them in: a new host may be needed for the bundles after it.
AUTO_ORDER = ("host", "app", "os")
# What a mower without an OS takes from the inbox at once, and how often it looks.
FIRST_ORDER = ("os", "app")
FIRST_EVERY = 30.0
# The first installation waits this long at a closed gate, then pauses twice as long each time and gives up after
# FIRST_TRIES tries without success: the mower stays reachable for host.usb_mode and its trial period decides.
FIRST_GATE = 120.0
# How long host.usb_mode waits for an update that gives way.
GIVE_WAY_WAIT = 10.0
FIRST_TRIES = 3
# The folder of the library this process runs: an installation of the host or its seed.
RUNNING_HOST = os.path.dirname(os.path.dirname(os.path.realpath(mowbite_host.__file__)))
# How long an update waits for the gate before it gives up, and how often it looks.
GATE_WAIT = 30 * 60.0
GATE_EVERY = 5.0
HOLD_WAIT = 10.0
# A hold the OS still shows in hold.json is given back this often, each time waiting this long for the file to go.
RELEASE_TRIES = 3
RELEASE_WAIT = 3.0
# The automatic tries a revision again at the earliest this long after its last try: once a night.
AUTO_AGAIN = 20 * 3600.0
# States of the service in which the gate judges; in any other it starts or stops, or nobody knows.
SETTLED = ("active", "inactive", "failed")
# A revision cut off this often during its switch (power cut) is blocked.
MAX_ATTEMPTS = 2
# An unfinished switch whose hold the OS refused is undone at the earliest this long after.
RECOVER_RETRY = 5 * 60.0
# How often the health of an OS that runs while its switch waits is probed (s).
BROKEN_PROBE_EVERY = 10.0
AUTO_DEFAULT = {"enabled": False, "from": "02:00", "to": "05:00"}
ORIGIN_DEFAULT = {"channel": "stable", "index_serial": 0, "last": None}
# What each new phase starts without.
FRESH = {"reason": None, "at": None, "percent": None, "bytes": None}
# Beside reason BATTERY_LOW only: the charge and what the gate asks for, in %.
BATTERY_FIELDS = ("battery_percentage", "limit")
IDLE = {"phase": "idle", "component": None, "revision": None, **FRESH}
# percent and bytes of verifying and unpacking and percent of checking are told at most this often.
PROGRESS_EVERY = 1.0
# s after a download that broke off until the next one.
PART_AGAIN = (60.0, 300.0, 900.0)
# s after a search that did not reach the releases until the next one, the last again and again: at the start of a
# mower the WLAN comes later than the host.
SEARCH_AGAIN = (15.0, 60.0, 300.0, 900.0, 3600.0)
# Releases in one answer of update.news.
MAX_NEWS = 10
HHMM = re.compile(r"([01][0-9]|2[0-3]):[0-5][0-9]")
MAX_APP_VERSION = 64
# The line of the health check for an OS that halted since data_dir has no room for its backup.
NO_SPACE = "halted: DATA_NO_SPACE"
# After such a halt the automatic leaves the OS alone until data_dir has this much more room.
NO_SPACE_MORE = 256 * 1024 * 1024


# Why the OS gave no hold, from its answer to system.hold (None without one): a planned start soon, with its time.
def _why_no_hold(answer):
    if isinstance(answer, dict) and answer.get("scheduled_start") is True and compat.whole(answer.get("next_start")):
        start = answer["next_start"]
        return "SCHEDULED_START", f"a plan of the schedule starts at {start} (unix s)", start
    return "NO_HOLD", "MowBite OS did not grant the hold of the update"


# Minute of the day of HH:MM.
def _minutes(hhmm):
    return int(hhmm[:2]) * 60 + int(hhmm[3:])


def in_window(now_local, start, end):
    minute = now_local.tm_hour * 60 + now_local.tm_min
    a, b = _minutes(start), _minutes(end)
    return a <= minute < b if a <= b else minute >= a or minute < b


# Seconds from now_local until the window ends at end.
def window_left(now_local, end):
    left = (_minutes(end) - now_local.tm_hour * 60 - now_local.tm_min) % (24 * 60)
    return left * 60 - now_local.tm_sec


class Restarting(Exception):
    """The host switched itself and ends; the new one gives the result."""


class Updater(KernelUpdates, BaseUpdates, FirmwareUpdates, UpdateChain):
    """os_rpc: request_hold(seconds) and release_hold() over the broker; the gate reads the files, the answer of
    request_hold (None without one) only tells why no hold came. on_change(status) after every change of the
    status. net: net.Net, None without bundles from the net."""

    def __init__(self, paths, carrier, health, inbox, os_rpc, on_change=None, net=None):
        self.paths, self.carrier, self.inbox, self.os_rpc, self.net = paths, carrier, inbox, os_rpc, net
        places = paths.places
        self.installers = {"os": Installer(paths, places["os"], carrier, health),
                           "app": Installer(paths, places["app"], carriers.Nothing(), AppFiles(places["app"])),
                           "host": HostInstaller(paths)}
        self.installers["app"].hold = False
        self.installer = self.installers["os"]
        self.on_change = on_change or (lambda status: None)
        # Ends this process after a switch of the host; whether the broker is connected, for its confirmation.
        self.restart_self = lambda: None
        self.connected = lambda: False
        # Whether the boards tell the OS their inputs (probe.Probe.boards_heard).
        self.boards_heard = lambda: False
        # Why the installation of component in folder cannot run behind the armed login, None when it can (auth.py).
        self.login_needs = lambda component, folder: None
        # Whether the health of a switch is judged over the broker (mowbite-host): then no OS switches without it.
        self.judges_by_broker = False
        self._lock = threading.RLock()
        self._abort = threading.Event()
        self._worker = None
        # From the start of a worker until it gave back its hold, before it tells idle.
        self._working = False
        self._phase = dict(IDLE)
        # When check_progress told last (time.monotonic).
        self._progress_at = -PROGRESS_EVERY
        self._candidates = []
        # The attempts in a row that brought nothing more, the most bytes so far of each bundle that came only in part
        # and when the net is asked again (time.monotonic), None for the next look of every few hours.
        self._fails, self._part_most, self._again = 0, {}, None
        if net is not None:
            net.on_progress = self._changed
        # Whether a hold of this updater may stand: asked for at the gate or written by the switch.
        self._holding = False
        # Monotonic time before which recover_due does not ask the OS for its hold again; why each component waits.
        self._recover_after = 0.0
        self._recover_waits = {}
        # The running OS while an unfinished switch of it waits: started of its service, since when it is looked at
        # (monotonic), whether it answered healthy once and the last line.
        self._judged = None
        self._bad_app_logged = False
        self._first_at = 0.0
        # The first installation: what it started last, refusals in a row, whether it gave up in this start of the host.
        self._first_started = None
        self._first_fails = 0
        self._first_given_up = False
        self.gate_wait = GATE_WAIT
        self.state = self._load()
        self._kernel_init()
        self._base_init()
        self._firmware_init()
        self._chain_init()
        # Taken up again by kernel_due and base_due; until the result nothing else begins.
        if self._kernel_waits is not None:
            self._phase = {**IDLE, "phase": "checking", "component": KERNEL,
                           "revision": self._kernel_waits.get("release")}
        elif self._base_waits is not None:
            self._phase = {**IDLE, "phase": "checking", "component": BASE,
                           "revision": self._base_waits.get("revision")}
        # This host is on trial: until confirm_host nothing else begins.
        elif os.path.lexists(self.paths.host.pending):
            self._phase = {**IDLE, "phase": "checking", "component": "host",
                           "revision": (self.installers["host"].pending() or {}).get("to") or None}
        self._tell_os_channel()

    # update.json: {auto, origin {channel, index_serial, last}, app_version, last, components {id: {serial,
    # installed_at, crashes_since_install, last_crash, blocked {revision: {reason, result?, t}}, attempts {revision: n},
    # auto_tried {revision, t}}}, no_space {free, t} | None, first, kernel {installed_at, crashes_since_install,
    # crash_boot, blocked, fallback {reason, release, t, told} | None}, base {confirmed {revision: t}, blocked, last_t,
    # fallback {reason, revision, t, told} | None}, chain (update_chain.py) | None}; no_space: room in data_dir
    # when an OS halted for the want of it in a switch; first: a first install from the inbox is under way.
    def _load(self):
        state = files.read_json(self.paths.state) or {}
        state.setdefault("auto", dict(AUTO_DEFAULT))
        state["origin"] = {**ORIGIN_DEFAULT, **state.get("origin", {})}
        if not self._app_ok(state.setdefault("app_version", None)):
            state["app_version"] = None
        state.setdefault("last", None)
        state.setdefault("no_space", None)
        state.setdefault("first", False)
        components = state.setdefault("components", {})
        for component in COMPONENTS:
            entry = components.setdefault(component, {})
            for key, value in (("installed_at", None), ("crashes_since_install", 0), ("last_crash", None),
                               ("blocked", {}), ("attempts", {}), ("auto_tried", None)):
                entry.setdefault(key, value)
        return state

    def _save(self):
        os.makedirs(self.paths.var, mode=0o700, exist_ok=True)
        files.write_json(self.paths.state, self.state)

    def _changed(self):
        self.on_change(self.status())

    def _entry(self, component):
        return self.state[component] if component in (KERNEL, BASE) else self.state["components"][component]

    def _running_meta(self):
        return os_meta(self.paths)

    # The platform of this mower: MOWBITE_PLATFORM of the device, else the one chosen in the app (platform.json of
    # data_dir), else the one its running OS is built for alone; None when none names one.
    def platform(self):
        named = self.paths.env().get("MOWBITE_PLATFORM")
        if named:
            return named
        chosen = files.read_json(self.paths.platform_note)
        if isinstance(chosen, dict) and isinstance(chosen.get("platform"), str) and chosen["platform"]:
            return chosen["platform"]
        platforms = self._running_meta().get("platforms")
        return platforms[0] if isinstance(platforms, list) and len(platforms) == 1 else None

    # The api the running installation names, None without one.
    def running_api(self):
        return self._running_meta().get("api")

    # Whether a switch of component stops and starts the OS.
    def _stops_os(self, component):
        return self.installers[component].carrier is self.carrier

    # Whether the OS is in a switch.
    def os_switching(self):
        phase, component = self._phase["phase"], self._phase["component"]
        return phase in ("switching", "checking") and component in self.installers and self._stops_os(component)

    # The serial a bundle of component has to be newer than: the one of its installation, for the app also the one
    # the OS brings along. No bundle is newer for a component that is not installed on its own.
    def serial_of(self, component):
        if component == KERNEL:
            return self._kernel_serial()
        if component == BASE:
            return self._base_serial()
        if component not in self.installers:
            return float("inf")
        installer = self.installers[component]
        meta = installer.meta_of(installer.current()) or {}
        serial = compat.serial(meta) if meta.get("format") == bundle.FORMAT else 0
        return max(serial, compat.serial(installer.bundled()))

    @staticmethod
    def _info(revision, meta):
        return {"revision": revision, "date": meta.get("date", meta.get("serial")), "version": meta.get("version")}

    def _revision_info(self, component, revision):
        if not revision:
            return None
        return self._info(revision, self.installers[component].meta_of(revision) or {})

    # The app the OS brings along, the seed of the host; None when there is none.
    def _bundled_info(self, component):
        return self._meta_info(self.installers[component].bundled())

    def _meta_info(self, meta):
        meta = meta or {}
        return self._info(meta["revision"], meta) if isinstance(meta.get("revision"), str) else None

    # The newest candidate that is newer than what runs, None without one.
    def _newest(self, component, platform, inbox_only=False):
        have = self.serial_of(component)
        return max((c for c in self._candidates if c["component"] == component and c["serial"] > have and
                    bundle.fits_platform(c, platform) and not (inbox_only and c.get("from") == "net")),
                   key=lambda c: c["serial"], default=None)

    # What the releases after the one that runs up to best bring, newest first.
    def _news(self, component, platform, best):
        have = self.serial_of(component)
        found = [(entry, net.notes_of(entry)) for entry in (self.net.listed if self.net else [])
                 if entry["component"] == component and have < entry["serial"] <= best["serial"]
                 and bundle.fits_platform(entry, platform)]
        found.sort(key=lambda pair: pair[0]["serial"], reverse=True)
        return [{"revision": entry["revision"], "version": entry.get("version"),
                 "date": entry.get("date", entry["serial"]), "notes": notes}
                for entry, notes in found if notes][:MAX_NEWS]

    def news(self, component):
        """update.news: revision, the one available now (None without one), and news, what it brings."""
        if component not in COMPONENTS:
            raise Refused("INVALID", f"component is one of {', '.join(COMPONENTS)}")
        with self._lock:
            platform = self.platform()
            best = self._newest(component, platform)
            return {"component": component, "revision": best["revision"] if best else None,
                    "news": self._news(component, platform, best) if best else []}

    def _available(self, component, platform, inbox_only=False):
        best = self._newest(component, platform, inbox_only)
        if best is None:
            return None
        blocked = self._entry(component)["blocked"].get(best["revision"])
        if blocked is None:
            # Not kept: after an update of the OS it may fit.
            why = self._unfit(component, best)
            blocked = {"reason": why, "t": None} if why else None
        available = {"revision": best["revision"], "date": best.get("date", best["serial"]),
                     "min_app": best.get("min_app"), "version": best.get("version"), "blocked": blocked,
                     "from": best.get("from", "inbox"), "news": bool(self._news(component, platform, best))}
        if component == "os":
            available.update(api=best.get("api"), api_break=best.get("api_break"))
        return available

    def _target_info(self, component, target):
        try:
            to = target()
        except Refused:
            return None
        return self._revision_info(component, to) if to else self._bundled_info(component)

    # running, previous (where a rollback goes), before_previous (where it may go too) and for the app source (own while
    # active names their installation, else bundled) and own_skipped {revision, reason} for an own installation left
    # aside.
    def _installed(self, component):
        installer = self.installers[component]
        place, own = installer.place, installer.current()
        previous = self._target_info(component, installer.back_target)
        third = self._target_info(component, installer.third_target)
        if component == "host":
            return {"running": self._meta_info(files.read_json(os.path.join(RUNNING_HOST, "bundle.json"))),
                    "previous": previous, "before_previous": third}
        if not place.overlay:
            return {"running": self._revision_info(component, own), "previous": previous,
                    "before_previous": third}
        used = own is not None and files.link_target(place.active) == own
        return {"running": self._revision_info(component, own) if used else self._bundled_info(component),
                "previous": previous, "before_previous": third, "source": "own" if used else "bundled",
                "own_skipped": None if used or own is None else {"revision": own,
                                                                 "reason": skipped(self.paths, place)}}

    def status(self):
        with self._lock:
            components = []
            platform = self.platform()
            for component, name in COMPONENTS.items():
                entry = self._entry(component)
                components.append({
                    "id": component, "name": name, **self._installed(component),
                    "available": self._available(component, platform),
                    "installed_at": entry["installed_at"], "crashes_since_install": entry["crashes_since_install"],
                    "auto": self.state["auto"]["enabled"]})
            origin = self.state["origin"]
            return {**self._phase, "components": components, "kernel": self._kernel_shown(),
                    "kernel_trial_hold": self._kernel_trial_hold(),
                    "base": self._base_shown(), "base_trial_hold": self._base_trial_hold(),
                    "chain": self._chain_shown(),
                    "auto": dict(self.state["auto"]), "last": self.state["last"],
                    "origin": {"channel": origin["channel"], "url": net.INDEX_URL if self.net else None,
                               "downloading": bool(self.net and self.net.busy()),
                               "download": self.net.download if self.net else None, **(origin["last"] or {})}}

    def _set_phase(self, phase, reason=None, **extra):
        with self._lock:
            self._phase_to(phase, reason=reason, **extra)
        self._changed()

    # A new phase without what the last one told; called with the lock held.
    def _phase_to(self, phase, **fields):
        kept = {key: value for key, value in self._phase.items() if key not in BATTERY_FIELDS}
        self._phase = {**kept, **FRESH, "phase": phase, **fields}

    # Blocks revision: with result when an attempt ended so, without one for an obstacle like BASE_TOO_OLD.
    def _block(self, component, revision, reason, result=None):
        with self._lock:
            blocked = {"reason": reason, "t": int(time.time())}
            if result:
                blocked["result"] = result
            self._entry(component)["blocked"][revision] = blocked
            self._save_or_log()

    # The state kept in memory when it cannot be written (a full disk); the next save takes it along.
    def _save_or_log(self):
        try:
            self._save()
        except OSError as error:
            print(f"{self.paths.state} cannot be written: {error}", flush=True)

    # extra: fields of the gate that go with reason (BATTERY_FIELDS).
    def _finish(self, result, reason, message, component, revision, block=False, extra=None):
        if block and revision:
            self._block(component, revision, reason, result)
        with self._lock:
            self.state["last"] = {"result": result, "reason": reason, "message": message[:500],
                                  "revision": revision, "component": component,
                                  "name": NAMES[component], "t": int(time.time()),
                                  **(extra or {})}
            self._save_or_log()
        self._changed()

    def phase(self):
        return self._phase["phase"]

    def last_crash(self, component):
        return self._entry(component)["last_crash"]

    # An end of the component at unix time t, from its exit note: counted once, since its install.
    def note_crash(self, component, t):
        with self._lock:
            entry = self._entry(component)
            if entry["last_crash"] is not None and t <= entry["last_crash"]:
                return
            entry["last_crash"] = t
            if entry["installed_at"] is None or t >= entry["installed_at"]:
                entry["crashes_since_install"] += 1
            # Counted in memory when the disk does not take it: the state of the OS stays visible.
            try:
                self._save()
            except OSError as error:
                print(f"update.json: {error}", flush=True)
        self._changed()

    # None, or a version of up to MAX_APP_VERSION characters that compares; another is logged once.
    def _app_ok(self, app_version):
        if app_version is None:
            return True
        if isinstance(app_version, str) and len(app_version) <= MAX_APP_VERSION and compat.version_tuple(app_version):
            return True
        if not self._bad_app_logged:
            self._bad_app_logged = True
            print(f"app_version {str(app_version)[:MAX_APP_VERSION]!r} is no version: ignored", flush=True)
        return False

    def remember_app(self, app_version):
        if not isinstance(app_version, str) or not self._app_ok(app_version):
            return
        if app_version != self.state["app_version"]:
            with self._lock:
                self.state["app_version"] = app_version
                self._save_or_log()

    # A candidate from elsewhere than the inbox (mowbite-update install <file>).
    def offer(self, candidate):
        with self._lock:
            self._candidates = [candidate]

    # Waits for the update or rollback that runs; the last result.
    def join(self):
        if self._worker is not None:
            self._worker.join()
        return self.state["last"]

    # Also while the update of a kernel or a base system waits for its result over a restart.
    def busy(self):
        return self._working or self._waits_for_restart() or self.firmware_writing()

    def _waits_for_restart(self):
        return self._kernel_waits is not None or self._base_waits is not None

    # Reads the inbox and the net folder again; the candidates and both folders within their limits. fetch: also
    # asks the net for a newer index in the background, poll takes its result.
    def check(self, fetch=False):
        self._kernel_look(fresh=fetch)
        self._base_look(fresh=fetch)
        candidates = []
        for name, source, read in (("inbox", self.inbox, self.inbox.candidates),
                                   ("net", self.net, lambda: self.net.candidates(self.state["origin"]["channel"]))):
            if source is None:
                continue
            try:
                found = read()
            except Refused as why:
                print(f"{name}: {why}", flush=True)
                found = []
            with self._lock:
                # A kernel or a base system on a mower that takes none stays where it is.
                none = [name for name, there in ((KERNEL, self._kernel_there()), (BASE, self._base_there()))
                        if there is None]
                candidates += source.prune([c for c in found if c["component"] not in none], self.serial_of)
        with self._lock:
            self._candidates = candidates
        if fetch and self.net:
            self.net.start(self.state["origin"]["channel"], self.state["origin"]["index_serial"], self.serial_of,
                           self.platform())
        self._changed()

    # From the main loop: the result of a refresh from the net that ended, then its bundles as candidates.
    def poll(self):
        if not self.net or not self.net.done.is_set():
            return
        self.net.done.clear()
        result = dict(self.net.result)
        # A wait for WLAN has its own look (service.py).
        self._plan_again(result["result"], {} if result["result"] == "wifi_wait" else result.pop("parts", {}))
        result.pop("parts", None)
        with self._lock:
            origin = self.state["origin"]
            if isinstance(result.get("index_serial"), int):
                origin["index_serial"] = max(origin["index_serial"], result["index_serial"])
            origin["last"] = result
            self._save_or_log()
        if result["result"] != "ok":
            print(f"net: {result['result']}: {result.get('message')}", flush=True)
        self.check()

    # A bundle that broke off soon again as long as more of it comes, then ever later (PART_AGAIN), then with the next
    # look; releases out of reach ever later (SEARCH_AGAIN).
    def _plan_again(self, result, parts):
        most = self._part_most
        self._part_most = {name: max(size, most.get(name, 0)) for name, size in parts.items()}
        waits = None
        if parts:
            more = any(size > most.get(name, 0) for name, size in parts.items())
            self._fails = 0 if more else self._fails + 1
            waits = PART_AGAIN[self._fails] if self._fails < len(PART_AGAIN) else None
        elif result == "unreachable":
            waits = SEARCH_AGAIN[min(self._fails, len(SEARCH_AGAIN) - 1)]
            self._fails += 1
        else:
            self._fails = 0
        self._again = None if waits is None else time.monotonic() + waits

    # Whether the net is to be asked again now; once per plan.
    def search_due(self):
        if self._again is None or time.monotonic() < self._again:
            return False
        self._again = None
        return True

    def set_channel(self, channel):
        if channel not in net.CHANNELS:
            raise Refused("INVALID", f"channel is one of {', '.join(net.CHANNELS)}")
        with self._lock:
            self.state["origin"]["channel"] = channel
            self._save()
        self._tell_os_channel()
        self.check(fetch=True)

    # MOWBITE_OS_CHANNEL in os.conf for the count of the OS, read at its next start.
    def _tell_os_channel(self):
        conf, channel = self.paths.env_files[-1], self.state["origin"]["channel"]
        try:
            if (files.read_env(conf) or {}).get("MOWBITE_OS_CHANNEL") != channel:
                files.set_env(conf, "MOWBITE_OS_CHANNEL", channel)
                self.base_changed()
        except OSError as e:
            print(f"channel for the OS: {e}", flush=True)

    def set_auto(self, enabled, start, end):
        if not isinstance(enabled, bool) or not all(isinstance(t, str) and HHMM.fullmatch(t) for t in (start, end)):
            raise Refused("INVALID", "set_auto needs enabled true|false and from, to as HH:MM")
        with self._lock:
            self.state["auto"] = {"enabled": enabled, "from": start, "to": end}
            self._save()
        self._changed()

    # The candidate to install: the given revision, or the newest one that is newer than what runs.
    def _pick(self, component, revision):
        if component not in NAMES:
            raise Refused("INVALID", f"no component {component}")
        if revision is None:
            available = self._available(component, self.platform())
            if available is None:
                raise Refused("NO_NEWER", "no newer revision found in the inbox or from the net")
            revision = available["revision"]
        for candidate in self._candidates:
            if candidate["component"] == component and candidate["revision"] == revision:
                return candidate
        raise Refused("UNKNOWN_REVISION", f"revision {revision} of {component} was not found")

    def _run(self, name, work):
        if self.busy():
            raise Refused("BUSY", "an update runs")
        # A host on trial installs nothing: going back would cut it off.
        if os.path.lexists(self.paths.host.pending):
            raise Refused("BUSY", "the new host has not confirmed itself yet")
        self._begin(name, work)

    def _begin(self, name, work):
        self._abort.clear()
        self._working = True
        self._worker = threading.Thread(target=self._work, args=(work,), name=name, daemon=True)
        try:
            self._worker.start()
        except BaseException:
            self._working = False
            raise

    # Idle only once the worker has given back its hold and ended: from then on another update can begin. A switch of
    # the host stays checking, the new host gives the result; the update of a kernel or a base system that waits for its
    # result keeps its phase as well.
    def _work(self, work):
        try:
            work()
        finally:
            with self._lock:
                restarting = ((self._phase["phase"] == "checking" and self._phase["component"] == "host")
                              or self._waits_for_restart())
                if not restarting:
                    self._phase = dict(IDLE)
                # An abort counts for this run only.
                self._abort.clear()
                self._working = False
            if not restarting:
                self._changed()

    # update.start: runs in its own thread; Refused right away when it cannot begin. gate_until: the monotonic time the
    # gate is given up at the latest.
    def start(self, component, revision=None, by_hand=True, gate_until=None):
        with self._lock:
            if component == KERNEL:
                raise Refused("KERNEL_CONFIRM_NEEDED", "a kernel is installed over the app only (start_kernel)")
            if component == BASE:
                raise Refused("BASE_CONFIRM_NEEDED", "a base system is installed over the app only (start_base)")
            candidate = self._pick(component, revision)
            blocked = self._entry(component)["blocked"].get(candidate["revision"])
            if blocked and not by_hand:
                raise Refused("BLOCKED", f"{candidate['revision']} ended {blocked.get('result')} before")
            self._run("update", lambda: self._install(candidate, gate_until))

    # Under the lock the switch begins under: an abort that is accepted is never followed by the switch.
    def abort(self):
        with self._lock:
            if self._chain_abort():
                return
            if not self.busy():
                raise Refused("NOT_UPDATING", "no update runs")
            if self.firmware_writing():
                raise Refused("BUSY", "the firmware of a board is being written")
            if self._phase["phase"] in ("switching", "checking"):
                raise Refused("BUSY", "the switch has begun; its health check decides")
            self._abort.set()

    # host.usb_mode: an update that has not begun its switch ends now (the owner wants the USB mode); one that switches
    # stays and the answer is HOLD.
    def give_way(self, timeout=GIVE_WAY_WAIT):
        if not self.busy():
            return
        try:
            self.abort()
        except Refused as why:
            if why.reason != "NOT_UPDATING":
                raise Refused("HOLD", f"an update runs: {why}") from None
        if self._worker is not None:
            self._worker.join(timeout)
        if self.busy():
            raise Refused("HOLD", "an update runs")

    # Back to the previous installation, or to revision of the kept ones; the app without one goes back to the one
    # of the OS.
    def rollback(self, component, revision=None):
        with self._lock:
            if component not in COMPONENTS:
                raise Refused("INVALID", f"no component {component}")
            previous = self.installers[component].target_of(revision)
            self._refuse_blind(component, previous)
            self._run("rollback", lambda: self._roll_back(component, previous))

    # Refused when the installed OS may not run under the firmware hold that stands.
    def refuse_blind_os(self):
        self.installers["os"].refuse_blind(self.installers["os"].current())

    # Under the firmware hold neither an OS that does not look at it nor a host that would let such an OS come back.
    def _refuse_blind(self, component, revision):
        self.installers["os"].refuse_blind(revision if component == "os" else None)
        if component != "host" or not firmware_hold.closed(self.paths):
            return
        place = self.paths.host
        folder = place.of(revision) if revision else self.paths.host_seed
        if not firmware_hold.known_to(folder):
            raise Refused("FIRMWARE_LOCKED", "the firmware of a board is not finished, and that host does not know it")

    # Nothing that starts the mower anew while a board is not finished: only its firmware and MowBite OS go on.
    def _refuse_firmware_hold(self):
        if firmware_hold.closed(self.paths):
            raise Refused("FIRMWARE_LOCKED", "the firmware of a board is not finished")

    def _check_abort(self):
        if self._abort.is_set():
            raise Aborted()

    # gate.before_hold; with jobs an unfinished mowing job closes the gate as well.
    def _closed(self, jobs, active, still=False, recovering=False, contacts=True):
        if active and still and gate.crash_open(self.paths, still):
            self._hold_for_crash()
        if firmware_hold.closed(self.paths):
            return gate.under_firmware_hold(self.paths, active, still, recovering, contacts, self.boards_heard())
        no_os = not active and self.installer.current() is None
        why = gate.before_hold(self.paths, active, still, recovering, contacts, no_os)
        if why is None and jobs and gate.job_open(self.paths):
            why = "JOB_OPEN", "a mowing job is unfinished: finish or reset it"
        return why

    # A crash of the kernel that an OS which is halted or down will not judge: restart-hold.json as MowBite OS writes it
    # (RestartHoldText), so the one that starts next is held until someone releases it.
    def _hold_for_crash(self):
        crashed_at, _, detail = (files.read_text(self.paths.crash) or "").strip().partition(" ")
        hold = {"cause": "KERNEL_CRASH", "detail": detail or "The kernel crashed",
                "crashed_at": int(crashed_at) if crashed_at.isdecimal() else None, "state_before": "",
                "job_id_before": "", "since": int(time.time())}
        try:
            files.write_new(self.paths.restart_hold, json.dumps(hold) + "\n")
        except OSError as error:
            print(f"{self.paths.restart_hold}: {error}", flush=True)

    # Waits until the gate opens: an OS that moves the mower granted its hold, any other needs none. The app needs no
    # gate, only no unfinished switch.
    def _wait_gate(self, component, until=None):
        if not self._stops_os(component):
            if gate.unfinished(self.paths):
                raise Refused("UNFINISHED", "an update did not finish: recover first")
            return
        deadline = min(time.monotonic() + self.gate_wait, until or float("inf"))
        while True:
            self._check_abort()
            state, _, started = self.carrier.show()
            if state not in SETTLED:
                why = ("BUSY", "MowBite OS is starting or stopping")
            else:
                active = state == "active"
                # Given up by systemd after its crashes it is down as well: nobody could release a restart hold.
                still = state == "failed" or (active and gate.off(self.paths, started) is not None)
                why = self._closed(False, active, still)
                # until: a switch of the automatic.
                if why is None and active and not still and until is not None and gate.goes_on_later(self.paths):
                    why = "BUSY", "the mower goes on with its mowing job by itself later"
                if why is None and active and not still:
                    why = self._ask_hold(False)
                if why is None:
                    if until is not None and time.monotonic() >= until:
                        raise Refused("BUSY", "the time for this switch ended before the gate opened")
                    return
            self._set_phase("waiting_gate", why[0], at=why[2] if len(why) > 2 else None)
            if time.monotonic() >= deadline:
                raise Refused(why[0], f"the gate stayed closed: {why[1]}")
            self._gate_pause()

    # Until the gate is judged again, or an abort.
    def _gate_pause(self):
        self._abort.wait(GATE_EVERY)

    # host.reboot: refused while the next start counts for a system or a kernel on trial, or a board is not finished.
    def refuse_restart(self):
        self._refuse_firmware_hold()
        if trial.active(self.paths):
            raise Refused("BUSY", "the first installation is still on trial", state="INSTALL_TRIAL")
        self._refuse_on_trial(self._kernel_look(fresh=True) or {})

    # The gate of host.usb_mode, judged once without waiting: an OS that runs idles without an emergency, on its
    # contacts or not, and grants the hold, so nothing starts the wheels or the blade until the reboot. The hold stays;
    # release_hold() gives it back when the reboot fails. off: the mower stays off after it (host.power_off).
    def hold_for_reboot(self, off=False):
        active, still = self._settled()
        running = active and not still
        why = self._closed(False, active, still, contacts=False)
        if why is None and off:
            why = self._stays_on(running)
        if why is None and running:
            why = self._ask_hold(False, contacts=False)
        if why is not None:
            raise Refused(why[0], why[1], **self._told_with(why))

    # Whether the OS is active and whether it is halted or down there; no update runs and nothing starts or stops it.
    def _settled(self):
        if self.busy():
            raise Refused("HOLD", "an update runs")
        state, _, started = self.carrier.show()
        if state not in SETTLED:
            raise Refused("BUSY", "MowBite OS is starting or stopping")
        active = state == "active"
        return active, state == "failed" or (active and gate.off(self.paths, started) is not None)

    def on_station(self):
        return (gate.session_of_this_boot(self.paths) or {}).get("charging") is True

    # The gate of host.power_off before the mower leaves its station for it: that of host.reboot, with an OS that runs
    # and no start of the schedule ahead. The OS takes the hold itself once the mower stands in front of the station.
    def may_leave(self):
        active, still = self._settled()
        if not active or still:
            raise Refused("NOT_RUNNING", "MowBite OS does not run: only it drives the mower off the station")
        why = self._closed(False, active, still, contacts=False)
        if why is None:
            soon = _why_no_hold(self.os_rpc.call("system.hold", {}))
            why = soon if soon[0] == "SCHEDULED_START" else None
        if why is not None:
            raise Refused(why[0], why[1], **self._told_with(why))

    # After it left: None once hold.json has the hold of the OS for it and the files say that it idles off the contacts.
    # An emergency meanwhile ends it at once.
    def held_in_front(self, since):
        self._holding = True
        until = time.monotonic() + HOLD_WAIT
        while True:
            try:
                active, still = self._settled()
                why = self._closed(False, active, still, contacts=False) or self._stays_on(active and not still)
            except Refused as refused:
                why = refused.reason, str(refused)
            if why is None and not gate.hold_granted(self.paths, since, time.time(), HOLD_SECONDS - 60):
                why = "NO_HOLD", "MowBite OS does not hold the mower in front of its station"
            if why is None:
                return None
            if why[0] == "EMERGENCY" or time.monotonic() >= until:
                return why
            time.sleep(0.2)

    # Why the mower may not go off where it stands, None when it may: the station starts boards without their battery
    # over and over, and only an OS that runs tells the contacts.
    def _stays_on(self, running):
        if not running:
            return "NOT_RUNNING", "MowBite OS does not run: only it tells whether the mower is on the station"
        if (gate.session_of_this_boot(self.paths) or {}).get("charging") is not False:
            return "ON_DOCK", "the mower is on its charging contacts"
        return None

    # The fields of the catalog for a closed gate: when the plan starts, what MowBite OS does.
    def _told_with(self, why):
        if len(why) > 2:
            return {"at": why[2]}
        session = gate.session_of_this_boot(self.paths) if why[0] == "BUSY" else None
        return {"state": session["state"]} if session and gate.unrest(session) and session.get("state") else {}

    def release_hold(self):
        self._release_hold()

    # Asks the OS for its hold: None once hold.json shows it and the files still open the gate, else why not, with
    # the hold given back.
    def _ask_hold(self, jobs, recovering=False, contacts=True):
        # It holds the mower by itself, and the OS grants none in the emergency of a silent board.
        if firmware_hold.closed(self.paths):
            return None
        asked = time.time()
        until = time.monotonic() + HOLD_WAIT
        self._holding = True
        why = _why_no_hold(self.os_rpc.request_hold(HOLD_SECONDS))
        # At least one look, also when the answer took all the time.
        while True:
            if gate.hold_granted(self.paths, asked, time.time(), HOLD_SECONDS - 60):
                # Granted only in IDLE; the files must still say so after it.
                why = self._closed(jobs, self.carrier.active(), recovering=recovering, contacts=contacts)
                if why is None:
                    return None
                break
            if time.monotonic() >= until or self._abort.wait(0.5):
                break
        # No switch now: the mower is not held for nothing.
        self._release_hold()
        self._check_abort()
        return why

    # An OS that runs ends its hold itself and keeps it in memory: it is asked until hold.json is gone, the file is
    # not taken from under it. A hold it never gave back ends in the OS when its time runs out. In the trial start of
    # the installer's kernel nobody gives the hold back.
    def _release_hold(self):
        if not self._holding or self._kernel_probe():
            return
        self._holding = False
        for _ in range(RELEASE_TRIES):
            if not self._os_answers():
                files.remove(self.paths.hold)
                return
            self.os_rpc.release_hold()
            until = time.monotonic() + RELEASE_WAIT
            while os.path.lexists(self.paths.hold) and time.monotonic() < until:
                time.sleep(0.05)
            if not os.path.lexists(self.paths.hold):
                return
        print("hold: MowBite OS did not give it back, it ends there when its time runs out", flush=True)

    # revision None: to the app the OS brings along, to the seed of the host. by_hand_from: a rollback
    # by hand away from that revision.
    def _switch(self, component, revision, by_hand_from=None):
        entry = self._entry(component)
        if component == "host":
            self._switch_host(revision, by_hand_from)
        with self._lock:
            # An abort accepted until here wins; from here on the health check decides.
            self._check_abort()
            if self.judges_by_broker and self._stops_os(component) and not self.connected():
                raise Refused("BUSY", "the broker of the OS is not connected: the health of a switch cannot be judged")
            if revision:
                entry["attempts"][revision] = entry["attempts"].get(revision, 0) + 1
                self._save()
            self._phase_to("switching", component=component, revision=revision)
        self._changed()
        # The switch writes the hold itself once the OS is stopped; a switch of the app holds nothing.
        if self._stops_os(component):
            self._holding = True
        try:
            ok, line = self.installers[component].switch(
                revision, on_started=lambda: self._set_phase("checking"),
                progress=lambda done, total: self.check_progress(component, done, total))
        except Exception:
            self._switched(entry, revision, False)
            raise
        self._switched(entry, revision, ok)
        return ok, line

    def _switch_host(self, revision, by_hand_from):
        with self._lock:
            self._check_abort()
            self.installers["host"].switch(revision, broker=self.connected(), by_hand_from=by_hand_from)
            self._phase_to("checking", component="host", revision=revision)
        self._changed()
        self.restart_self()
        raise Restarting()

    # At the start: the result of a switch of the host that mowbite_boot took back.
    def host_went_back(self):
        note = files.read_json(self.paths.host_back)
        if note is None:
            return
        revision = note.get("to") if isinstance(note.get("to"), str) else None
        message = f"{note.get('message', '')}; back to {note.get('from') or 'the seed'}"
        self._finish("rolled_back", "UNHEALTHY", message, "host", revision, block=bool(revision))
        files.remove(self.paths.host_back)

    # Whether the new host waits for the broker before it confirms itself: the one before it was connected.
    def host_needs_broker(self):
        return bool((self.installers["host"].pending() or {}).get("broker"))

    # Called once the host ran long enough: ends the switch to it as installed. True when there was one.
    def confirm_host(self):
        installer = self.installers["host"]
        pending = installer.confirm(RUNNING_HOST)
        if pending is None:
            return False
        revision = pending.get("to") or None
        with self._lock:
            entry = self._entry("host")
            entry["installed_at"] = int(time.time())
            entry["crashes_since_install"] = 0
        if pending.get("by_hand_from"):
            self._block("host", pending["by_hand_from"], "ROLLED_BACK_BY_HAND", "rolled_back")
        self._finish("installed", None, "the new host confirmed itself", "host", revision)
        # Idle only after the result, as in _work.
        with self._lock:
            if self._phase["component"] == "host":
                self._phase = dict(IDLE)
        self._changed()
        installer.prune()
        return True

    # The switch ended by itself, healthy or back at the one before: no cut to count.
    def _switched(self, entry, revision, ok):
        with self._lock:
            entry["attempts"].pop(revision, None)
            if ok:
                entry["installed_at"] = int(time.time())
                entry["crashes_since_install"] = 0
            # A full disk does not turn a switch that ended into a failed one.
            self._save_or_log()

    # Why a bundle with this meta does not go with the installed OS or this host, None when it does.
    def _unfit(self, component, meta):
        if (meta.get("host") or 0) > self.serial_of("host"):
            return "HOST_TOO_OLD"
        if component == "os" and firmware_hold.refuses(self.paths, meta):
            return "FIRMWARE_LOCKED"
        if component == KERNEL and kernel.not_approved(meta, self._kernel_look()):
            return "KERNEL_NOT_APPROVED"
        return compat.reason(component, meta, self._running_meta())

    def _check_unfit(self, component, meta):
        why = self._unfit(component, meta)
        if why:
            raise Refused(why, firmware_hold.BLIND if why == "FIRMWARE_LOCKED" else compat.EXPLAIN[why])

    # Nothing that starts the mower anew begins before the switches under way ended. kernels: what kernel-write tells.
    def _refuse_open_switches(self, kernels):
        if trial.active(self.paths):
            raise Refused("BUSY", "the first installation is still on trial")
        if kernel.trial_open(self.paths, kernels):
            raise Refused("BUSY", "a kernel on trial of the installer waits in recovery")
        if os.path.lexists(self.paths.os.pending):
            raise Refused("BUSY", "the switch of MowBite OS has not ended yet")

    # Refused when the staged bundle does not go with the installed OS (not kept: another OS may take it) or with
    # this mower and its rootfs (blocked).
    def _check_fits(self, component, staged):
        self._check_unfit(component, staged.meta)
        try:
            bundle.check_platform(staged, self.platform())
            bundle.check_base(staged, self.paths.base)
        except Refused as refused:
            self._block(component, staged.revision, refused.reason)
            raise

    # Why the tree unpacked from a bundle of component is not installed: (reason, text), None when it is good. The OS
    # has to find its libraries; the app and the host bring no machine code.
    def _tree_problem(self, component, tree):
        if component == "os":
            problems = bundle.unresolved_libraries(tree, self.paths.os_setup, self._env())
            return ("LIBRARY_MISSING", "libraries not found:\n  " + "\n  ".join(problems[:20])) if problems else None
        machine = [os.path.relpath(path, tree) for path in bundle.elf_files(tree)]
        if machine:
            return "BAD_BUNDLE", f"machine code in a bundle of {component}: " + ", ".join(machine[:20])
        broken = bundle.unparsable_python(tree, self._env()) if component == "host" else []
        if broken:
            return "BAD_BUNDLE", "python that does not parse:\n  " + "\n  ".join(broken[:20])
        return None

    # A folder of the revision that the bundle did not give (an earlier, broken unpack) goes, unless it is in use.
    def _replace_stale(self, installer, revision):
        if revision in installer.in_use():
            raise Refused("BAD_BUNDLE", f"{revision} is installed with another bundle.json than this bundle")
        shutil.rmtree(installer.place.of(revision))
        print(f"{installer.place.component}: removed {revision}, it did not match its bundle", flush=True)

    # done of the total s that component has to stay healthy are over: percent of checking, told at most every
    # PROGRESS_EVERY s. At most 99, only the result ends the check; done None: nothing to tell (any more).
    def check_progress(self, component, done, total):
        percent = None if done is None else min(99, int(done * 100 / total)) if total > 0 else 99
        now = time.monotonic()
        with self._lock:
            if (self._phase["phase"], self._phase["component"]) != ("checking", component):
                return
            if percent == self._phase["percent"]:
                return
            if percent is not None and now - self._progress_at < PROGRESS_EVERY:
                return
            self._progress_at = now
            self._phase = {**self._phase, "percent": percent}
        try:
            self._changed()
        except Exception as error:  # noqa: BLE001 - no switch and no trial fails because it cannot be told
            print(f"progress of {component}: {type(error).__name__}: {error}", flush=True)

    # progress(done, total) for the phase that runs: percent and bytes, told at most every PROGRESS_EVERY s and at the
    # end.
    def _progress(self):
        told = -PROGRESS_EVERY

        def tell(done, total):
            nonlocal told
            now = time.monotonic()
            if done < total and now - told < PROGRESS_EVERY:
                return
            told = now
            with self._lock:
                self._phase = {**self._phase, "percent": min(100, done * 100 // total) if total > 0 else None,
                               "bytes": done}
            self._changed()
        return tell

    # The third installations go before the room for an update runs out, but only where that is enough for it.
    def _make_room(self, staged, place):
        try:
            bundle.check_space(staged, place.opt)
        except Refused:
            disk = os.stat(place.opt).st_dev
            there = [one for one in self.installers.values()
                     if os.path.isdir(one.place.opt) and os.stat(one.place.opt).st_dev == disk]
            bundle.check_space(staged, place.opt, sum(one.third_size() for one in there))
            for one in there:
                one.drop_third()
            bundle.check_space(staged, place.opt)

    # Unpacks next to the installations and renames when the tree is good; nothing half stays behind.
    def _unpack(self, component, staged, place):
        partial = bundle.unpack(staged, place.opt, self._progress())
        try:
            problem = self._tree_problem(component, os.path.join(partial, staged.revision))
            if problem:
                self._block(component, staged.revision, problem[0])
                raise Refused(*problem)
            os.rename(os.path.join(partial, staged.revision), place.of(staged.revision))
        finally:
            shutil.rmtree(partial, ignore_errors=True)
        files.sync_dir(place.opt)

    def _install(self, candidate, gate_until=None):
        component, revision = candidate["component"], candidate["revision"]
        installer = self.installers[component]
        place = installer.place
        try:
            self._set_phase("verifying", component=component, revision=revision)
            staged = (self.net if candidate.get("from") == "net" else self.inbox).stage(candidate, self._progress())
            if staged.serial <= self.serial_of(component):
                raise Refused("OLD_SERIAL", f"serial {staged.serial} is not newer than the installed "
                                            f"{self.serial_of(component)}")
            self._check_fits(component, staged)
            target = place.of(revision)
            if os.path.isdir(target) and installer.meta_of(revision) != staged.meta:
                self._replace_stale(installer, revision)
            if not os.path.isdir(target):
                self._check_abort()
                self._set_phase("unpacking")
                installer.prune()
                self._make_room(staged, place)
                self._unpack(component, staged, place)
            self._refuse_without_login(component, target)
            self._set_phase("waiting_gate")
            self._wait_gate(component, gate_until)
            ok, line = self._switch(component, revision)
            installer.prune()
            # An OS that halted for want of room in data_dir says nothing about the revision.
            block = not line.startswith(NO_SPACE)
            with self._lock:
                self.state["no_space"] = None if block else {"free": self._data_free(), "t": int(time.time())}
            if ok:
                self._finish("installed", None, line, component, revision)
            elif component == "os" and installer.current() == revision:
                # The one before may not run under the firmware hold.
                self._finish("failed", "UNHEALTHY", line, component, revision)
            elif installer.current() or place.overlay:
                self._finish("rolled_back", "UNHEALTHY", line, component, revision, block=block)
            else:
                self._finish("failed", "UNHEALTHY", line, component, revision, block=block)
        except Aborted:
            self._finish("aborted", None, "aborted before the switch", component, revision)
        except Restarting:
            pass
        except Refused as why:
            self._finish("refused", why.reason, str(why), component, revision)
        except Exception as error:  # noqa: BLE001 - the result has to say it, the host goes on
            self._finish("failed", "INTERNAL", f"{type(error).__name__}: {error}", component, revision)
        finally:
            shutil.rmtree(self.inbox.install_stage(), ignore_errors=True)
            self._release_hold()

    def _roll_back(self, component, previous):
        installer = self.installers[component]
        current = installer.current()
        to = compat.serial((installer.meta_of(previous) if previous else installer.bundled()) or {})
        passed = [one for one in (installer.previous(), installer.before_previous())
                  if one and one != previous and compat.serial(installer.meta_of(one) or {}) > to]
        try:
            if component in ("os", "host"):
                self._refuse_older_base(component, previous)
                place = self.installers[component].place
                self._refuse_without_login(component, place.of(previous) if previous else self.paths.host_seed)
            self._set_phase("waiting_gate", component=component, revision=previous)
            self._wait_gate(component)
            ok, line = self._switch(component, previous, by_hand_from=current)
            if ok:
                # Taken back by hand: neither the newer one nor one skipped on the way comes back by itself.
                for left in {current, *passed} - {None}:
                    self._block(component, left, "ROLLED_BACK_BY_HAND", "rolled_back")
                runs = previous
                if installer.place.overlay and previous and files.link_target(installer.place.active) != previous:
                    # The OS brings a newer one along or does not take this one: that of the OS runs, told as None.
                    runs = None
                    line = f"{line}; {previous} is left aside: {skipped(self.paths, installer.place)}"
                self._finish("installed", None, line, component, runs)
            else:
                self._finish("failed", "UNHEALTHY", line, component, previous)
        except Aborted:
            self._finish("aborted", None, "aborted before the switch", component, previous)
        except Restarting:
            pass
        except Refused as why:
            self._finish("refused", why.reason, str(why), component, previous)
        except Exception as error:  # noqa: BLE001
            self._finish("failed", "INTERNAL", f"{type(error).__name__}: {error}", component, previous)
        finally:
            self._release_hold()

    # An OS or a host that needs a newer base system than the one that runs would only halt or not start. The host of
    # the base system itself has no revision.
    def _refuse_older_base(self, component, revision):
        need = (self.installers[component].meta_of(revision) or {}).get("base") if revision else None
        have = bundle.base_version(self.paths.base)
        if compat.whole(need) and need > have:
            raise Refused("BASE_TOO_OLD", f"{revision} needs base {need}, this mower has {have}")

    # While the login is armed no switch goes to an OS or host that cannot run behind it (G58).
    def _refuse_without_login(self, component, folder):
        why = self.login_needs(component, folder)
        if why is not None:
            raise Refused("LOGIN_NEEDS_NEWER", why)

    def _env(self):
        return {**self.paths.env(), "PATH": os.environ.get("PATH", "/usr/sbin:/usr/bin:/sbin:/bin"),
                "HOME": "/nonexistent"}

    # Whether an unfinished switch of component may be undone now, None when it may, else why not: an OS that runs may
    # mow by now, so it is stopped only at rest on the station with the hold granted, as for a switch.
    def _recover_gate(self, component):
        if not self._stops_os(component):
            return None
        state, _, started = self.carrier.show()
        if state not in SETTLED:
            return "BUSY", "MowBite OS is starting or stopping"
        if not self._runs_gated(state, started):
            return None
        broken = self._broken(started)
        if broken is not None:
            print(f"{component}: the running OS is undone without its gate: {broken}", flush=True)
            return None
        why = self._closed(False, True, recovering=True)
        if why is not None:
            return why
        if self.judges_by_broker and not self.connected():
            return "NO_BROKER", "the broker is not connected"
        why = self._ask_hold(False, recovering=True)
        if why is not None:
            self._recover_after = time.monotonic() + RECOVER_RETRY
        return why

    # Why the OS that runs while an unfinished switch waits is undone without its gate, None while it is not: it did
    # not answer healthy once in HEALTH_WAIT of looks, or an emergency since the update stands after them (rule M5),
    # or it answered healthy and then sent no robot_state for HEALTH_WAIT of looks at a connected broker, and its
    # files say it does not move the mower. Nobody could bring such an OS to its gate.
    # A probe waits up to two answers, so it runs every BROKEN_PROBE_EVERY and once more before the verdict.
    # Silence counts while it is looked at: a look after a gap adds at most BROKEN_PROBE_EVERY, and without the broker
    # it tells nothing.
    def _broken(self, started):
        health = self.installer.health
        judged = self._judged
        now = time.monotonic()
        if judged is None or judged["started"] != started:
            judged = self._judged = {"started": started, "t": now, "healthy": False, "line": "", "next": now,
                                     "last_probe": False, "looked": now, "silent": 0.0}
        quiet = self.judges_by_broker and self.connected() and not health.probe.hears()
        judged["silent"] = judged["silent"] + min(now - judged["looked"], BROKEN_PROBE_EVERY) if quiet else 0.0
        judged["looked"] = now
        due = now - judged["t"] >= health.wait
        if not judged["healthy"] and (now >= judged["next"] or (due and not judged["last_probe"])):
            ok, judged["line"] = health.answers(started or 0.0)
            judged["healthy"] = ok is True
            judged["next"] = time.monotonic() + BROKEN_PROBE_EVERY
            judged["last_probe"] = due
        if not due:
            return None
        if judged["healthy"]:
            settled, why = health.probe.settled()
            if settled:
                if not quiet or judged["silent"] < health.wait:
                    return None
                why = f"healthy once, then no robot_state for {judged['silent']:.0f} s"
        else:
            why = f"never healthy: {judged['line'] or 'no answer'}"
        working = gate.unrest(gate.session_of_this_boot(self.paths))
        return None if working is not None and working.working else why

    # _broken for the OS that runs now, also while recover_due does not ask for its hold.
    def _running_broken(self):
        if not any(self._stops_os(component) and os.path.lexists(installer.place.pending)
                   for component, installer in self.installers.items()):
            self._judged = None
            return None
        state, _, started = self.carrier.show()
        return self._broken(started) if self._runs_gated(state, started) else None

    # Whether an OS runs that can grant a hold or give it back: not one that halted or stays down.
    def _os_answers(self):
        state, _, started = self.carrier.show()
        return self._runs_gated(state, started)

    # Whether the OS runs with its gate, so that stopping it needs the gate or a verdict of _broken.
    def _runs_gated(self, state, started):
        return state == "active" and gate.off(self.paths, started) is None

    # At the start of the host: every component back from a switch that was cut off; a revision cut off MAX_ATTEMPTS
    # times is blocked.
    def recover(self, start_stopped=False):
        # An own planner cut off in its switch by a host from before is not taken up by the OS that starts next.
        if os.path.lexists(os.path.join(self.paths.own_planner, "pending")) and not self.carrier.active():
            drop_own_planner(self.paths)
        for component, installer in self.installers.items():
            if os.path.lexists(installer.place.pending):
                why = self._recover_gate(component)
                if why is not None:
                    if self._recover_waits.get(component) != why:
                        print(f"{component}: an unfinished update waits for the gate: {why[1]}", flush=True)
                    self._recover_waits[component] = why
                    continue
            self._recover_waits.pop(component, None)
            try:
                pending = installer.recover(start_stopped)
            finally:
                # The hold of the update of a kernel or a base system that waits stays: its check gives it back.
                if not self._waits_for_restart():
                    self._release_hold()
            installer.prune()
            if pending is None:
                continue
            if self._stops_os(component):
                self._judged = None
            revision = pending.get("to") or None
            attempts = self._entry(component)["attempts"]
            stays = component == "os" and revision is not None and installer.current() == revision
            message = (f"the switch to {revision} was cut off; "
                       + ("it stays" if stays else f"back to {pending.get('from') or 'none'}"))
            blocked = bool(revision) and not stays and attempts.get(revision, 0) >= MAX_ATTEMPTS
            if blocked:
                attempts.pop(revision)
            self._finish("failed", "INTERRUPTED", message, component, revision, block=blocked)

    # From the main loop: an unfinished switch that waits for the gate is undone once it opens or the OS is broken.
    def recover_due(self):
        if self.busy() or not gate.unfinished(self.paths):
            return
        if time.monotonic() < self._recover_after and self._running_broken() is None:
            return
        self.recover()

    def clock_ok(self):
        return os.path.exists(self.paths.prefix + "/run/systemd/timesync/synchronized")

    def _data_free(self):
        try:
            return shutil.disk_usage(self.paths.data).free
        except OSError:
            return 0

    # Whether the automatic leaves a component that restarts the OS alone: the last switch halted for want of room in
    # data_dir and it has not got NO_SPACE_MORE since, else the same stop, switch and way back came every night.
    def _wants_room(self, component):
        no_space = self.state["no_space"]
        return (bool(no_space) and self._stops_os(component) and
                self._data_free() < no_space.get("free", 0) + NO_SPACE_MORE)

    # From the main loop: a mower whose OS was never installed (a system just written by the installer) takes os, then
    # app from the inbox at once, without the window, a sure clock or a known app; the checks of each bundle stay. A
    # revision that failed is blocked as always; a failed first start is up to the probation of the system. state first
    # stays set until no first component is left.
    def first_install(self):
        if (self.busy() or self._first_given_up or
                (not self.state.get("first") and self.installer.current())):
            return
        now = time.monotonic()
        started, self._first_started = self._first_started, None
        if started is not None:
            last = self.state.get("last") or {}
            if (last.get("component"), last.get("revision")) != started or last.get("result") == "installed":
                self._first_fails = 0
            else:
                self._first_fails += 1
                if self._first_fails >= FIRST_TRIES:
                    print(f"first install: gave up after {self._first_fails} tries: {last.get('message')}",
                          flush=True)
                    self._first_given_up = True
                    with self._lock:
                        self.state["first"] = False
                        self._save_or_log()
                    return
                self._first_at = now + FIRST_EVERY * 2 ** self._first_fails
        if now < self._first_at:
            return
        self._first_at = now + FIRST_EVERY
        self.check()
        platform = self.platform()
        # Only what the installer brought: the inbox, never the net.
        for component in FIRST_ORDER:
            available = self._available(component, platform, inbox_only=True)
            if not available or available["blocked"]:
                continue
            with self._lock:
                self.state["first"] = True
                self._save_or_log()
            try:
                self.start(component, available["revision"], by_hand=False,
                           gate_until=time.monotonic() + FIRST_GATE)
                self._first_started = (component, available["revision"])
            except Refused as why:
                print(f"first install: {why}", flush=True)
            return
        if self.state.get("first"):
            with self._lock:
                self.state["first"] = False
                self._save_or_log()

    # Called every few minutes: starts one available update at night when auto is on, the clock is sure and the app
    # the user has is new enough for it; each revision once a night, then the next component has its turn.
    def tick(self, now=None):
        auto = self.state["auto"]
        if not auto["enabled"] or self.busy() or self.chain_runs() or not self.clock_ok():
            return
        now = time.time() if now is None else now
        if not in_window(time.localtime(now), auto["from"], auto["to"]):
            return
        # An OS stopped by hand stays as it is; one that gave up after crashes gets its update, as does one that was
        # never installed. The app and the host do not touch the OS.
        runs = self.carrier.show()[0] in ("active", "failed")
        os_left_alone = bool(self.installer.current()) and not runs
        self.check()
        platform = self.platform()
        for component in AUTO_ORDER:
            available = self._available(component, platform)
            if ((component == "os" and os_left_alone) or not available or available["blocked"] or
                    self._wants_room(component) or
                    not app_suffices(self.state["app_version"], available.get("min_app"))):
                continue
            entry = self._entry(component)
            tried = entry["auto_tried"] or {}
            if tried.get("revision") == available["revision"] and 0 <= now - tried.get("t", 0) < AUTO_AGAIN:
                continue
            with self._lock:
                entry["auto_tried"] = {"revision": available["revision"], "t": int(now)}
                self._save_or_log()
            try:
                # The switch begins within the window or not at all.
                self.start(component, available["revision"], by_hand=False,
                           gate_until=time.monotonic() + window_left(time.localtime(now), auto["to"]))
            except Refused as why:
                print(f"auto: {why}", flush=True)
            return
