"""The mower as repeater of the home WLAN on its second WLAN interface: the access point sends the home WLAN on under
its own name and key, devices that join get their address from the router and are in the home WLAN in both
directions. Off unless the owner switches it on in the box of the login.

The platform says in a file whether the mower can do this, and brings the unit that runs the access point and its
helper (programs/repeater.py: hands DHCP on to the router, answers for the devices in the home WLAN, sets a route to
each). This service decides: the unit holds the access point up only while a lease stands, and the lease is written
only after the rules for it (nftables.py) were set and read back, every few seconds anew. To switch off, the rules
close first, then the lease goes. A service that hangs or ends lets the lease run out.

The mower comes first: no repeater without a login that has a password (a login that is opened switches it off for
good), while the mower is not at rest, above a temperature of its processor or without the rules. Name and key of the
home WLAN stay with the unit; nothing about the devices but their number is kept or shown.

While the access point is up the router is asked (router.py): when it goes silent the devices would hang on a mower
without a way out, so the repeater goes off for a while, at least until the router answers again: they go back to the
home WLAN, and the mower connects anew. The second time within a day it stays off until the owner switches it on.

One thread does the periodic work (run); set() and status() come from the main loop of the service.
"""
import collections
import glob
import os
import re
import threading
import time

from mowbite_host import Refused, command, files, nftables, router

MODES = ("off", "repeater")
# The lease is renewed and the rules and the unit are checked this often while the repeater is wanted; the lease
# holds LEASE_S, and the unit takes none that ends later than 120 s from now.
TICK_S = 5.0
LEASE_S = 30
# While the repeater is off or held its rules are looked at this often.
OFF_CHECK_S = 60.0
# The unit writes its state at least every 5 s; older than this it counts as dead, the first time this long after
# its start.
STATE_FRESH_S = 15
STATE_GRACE_S = 20.0
# After the temperature or a dead unit switched the repeater off it stays off this long; after the setup WLAN took
# the interface it is tried again this often.
LOCK_S = 600.0
SETUP_RETRY_S = 60.0
# After a silent router took the repeater off the access point gets this long to go before the home WLAN is connected
# anew; a second silence within SILENT_AGAIN_S switches the repeater off.
RECONNECT_S = 10.0
SILENT_AGAIN_S = 86400.0
# Why the service itself switches the mode off, until the owner sets it again.
OFF_REASONS = ("LOGIN", "ROUTER_SILENT")
# Until the measurements on the device give a value of a platform, a cautious one: the temperature in degrees Celsius
# above which the repeater goes off. hotspot.conf may name another.
HOT_C = 70
UNIT_REASONS = ("SETUP_AP", "RADAR_CHANNEL", "NO_UPLINK", "AP_FAILED", "HELPER_FAILED", "KEY_UNSUPPORTED")
UNIT = re.compile(r"[A-Za-z0-9@_.-]{1,64}\.service")

Platform = collections.namedtuple("Platform", "unit iface uplink_wifi hot")


class Invalid(Refused):
    """A value of host.hotspot_set that does not fit; data names the field."""

    def __init__(self, field, text):
        super().__init__("INVALID", text)
        self.data = {"field": field}


def platform(paths):
    """What the file of the platform says about its repeater; None without the file or with one that does not fit
    (told once on the console): this mower has none."""
    env = files.read_env(paths.hotspot_conf)
    if env is None:
        return None
    try:
        for name in (env["iface"], env["uplink_wifi"]):
            if not nftables.INTERFACE.fullmatch(name):
                raise ValueError(name)
        if env["iface"] == env["uplink_wifi"] or not UNIT.fullmatch(env["unit"]):
            raise ValueError("unit or interfaces")
        hot = int(env.get("hot_c", HOT_C))
        if not 40 <= hot <= 100:
            raise ValueError(hot)
        return Platform(env["unit"], env["iface"], env["uplink_wifi"], hot)
    except (KeyError, ValueError) as error:
        print(f"hotspot: {paths.hotspot_conf} does not fit ({type(error).__name__}: {error}): no repeater", flush=True)
        return None


def boottime():
    return time.clock_gettime(time.CLOCK_BOOTTIME)


def temperature(paths):
    """The hottest thermal zone of the kernel in degrees Celsius, None when none can be read."""
    values = []
    for path in glob.glob(paths.prefix + "/sys/class/thermal/thermal_zone*/temp"):
        text = (files.read_text(path) or "").strip()
        if text.lstrip("-").isdigit():
            values.append(int(text) / 1000.0)
    return max(values) if values else None


class Hotspot:
    """paths: Paths; platform: Platform; table: nftables.Table of the service; login_state(): "open", "unset" or "set"
    of the login, None while the broker does not run its configuration; at_rest(): the mower is at rest;
    setup_open(): the setup WLAN is open on the interface; watch: router.Watch of the home WLAN; clock, boot: tests
    give their own."""

    def __init__(self, paths, platform, table, login_state, at_rest, setup_open=lambda: False, run=command.run,
                 watch=None, clock=time.monotonic, boot=boottime):
        self.paths, self.platform, self.table = paths, platform, table
        self.login_state, self.at_rest, self.setup_open, self.command = login_state, at_rest, setup_open, run
        self.watch = watch or router.Watch(paths, platform.uplink_wifi)
        self._clock, self._boot = clock, boot
        self.config = os.path.join(paths.hotspot_dir, "config.json")
        self._lock = threading.RLock()
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._thread = None
        cfg = files.read_json(self.config) or {}
        # A mode of an older version (its own WLAN for guests) is off: the repeater is switched on anew.
        self._mode = cfg.get("mode") if cfg.get("mode") in MODES else "off"
        self._off_reason = cfg.get("off_reason") if self._mode == "off" else None
        if self._off_reason not in OFF_REASONS:
            self._off_reason = None
        if set(cfg) - {"mode", "off_reason"}:
            self._save()
        # What the status shows: (state, reason, devices).
        self._shown = ("off" if self._mode == "off" else "held", self._off_reason, 0)
        # The rules of an open repeater are set; the lease is written; the unit was asked to stop since; the rules of
        # the closed one are looked at again from this time on.
        self._open = False
        self._leased = False
        self._stopped = False
        self._closed_check = 0.0
        self._started_at = None
        self._locked = None
        # When the router was found silent last, and when the home WLAN is to be connected anew for it.
        self._silent_at = None
        self._reconnect_at = None
        self._due = True
        self._said = None

    # ---- what the service reads and sets ---------------------------------------------------------------------

    def status(self):
        """repeater of mowbite/host/status, and the answer of host.hotspot_get and host.hotspot_set."""
        with self._lock:
            state, reason, devices = self._shown
            return {"mode": self._mode, "state": state, "reason": reason, "devices": devices}

    def set(self, params):
        """host.hotspot_set, in the box only: {mode}. Anything but switching off needs the armed login. Raises
        Invalid or Refused; answers status()."""
        unknown = sorted(set(params) - {"mode"})
        if unknown:
            raise Invalid(unknown[0], f"host.hotspot_set takes mode, not {', '.join(unknown)}")
        if params.get("mode") not in MODES:
            raise Invalid("mode", f"mode is one of {', '.join(MODES)}")
        with self._lock:
            mode = params["mode"]
            if mode != "off" and self.login_state() != "set":
                raise Refused("LOGIN_OPEN", "the repeater needs the login of the mower with a password")
            self._mode = mode
            self._off_reason = None
            # The owner asked: a time the repeater was kept off for ends, and a silent router is the first one again.
            self._locked = None
            self._silent_at = None
            self._save()
            self._due = True
        self._wake.set()
        return self.status()

    def _save(self):
        os.makedirs(os.path.dirname(self.config), mode=0o700, exist_ok=True)
        files.write_json(self.config, {"mode": self._mode, "off_reason": self._off_reason})

    # ---- the thread ---------------------------------------------------------------------------------------------

    def start(self):
        self._thread = threading.Thread(target=self.run, name="hotspot", daemon=True)
        self._thread.start()

    def stop(self):
        """The end of the service: the repeater goes off, its rules close; the settings stay."""
        self._stop.set()
        self._wake.set()
        if self._thread is not None:
            self._thread.join(30)
        self._close("the service stops", check=True)

    def run(self):
        next_tick = 0.0
        while not self._stop.is_set():
            now = self._clock()
            with self._lock:
                due, self._due = self._due, False
            try:
                # Between two ticks only what switches an open repeater off at once is looked at.
                if due or now >= next_tick or (self._open and self._why_not(now, quick=True)) \
                        or self.ask_router():
                    next_tick = now + TICK_S
                    self.tick()
            except Exception as error:  # noqa: BLE001 - the service goes on; without a lease the repeater ends
                self._say(f"error {type(error).__name__}: {error}")
            self._wake.wait(1.0)
            self._wake.clear()

    def _say(self, text):
        if text != self._said:
            self._said = text
            print(f"hotspot: {text}", flush=True)

    def _show(self, state, reason=None, devices=0):
        with self._lock:
            self._shown = (state, reason, devices)

    def _lock_for(self, reason, seconds):
        self._locked = (reason, self._clock() + seconds)

    # Why the repeater may not run now: (reason, text) or None. quick: without what costs a program or a sensor.
    def _why_not(self, now, quick=False):
        if self._mode == "off":
            return "OFF", "switched off"
        login = self.login_state()
        if login != "set":
            return ("LOGIN_OPENED" if login == "open" else "LOGIN"), "no login with a password"
        if self._locked is not None:
            if now < self._locked[1]:
                return self._locked[0], "kept off for a while"
            self._locked = None
        if not self.at_rest():
            return "MOWING", "the mower is not at rest"
        if quick:
            return None
        if self.setup_open():
            return "SETUP_AP", "the setup WLAN is open"
        hot = temperature(self.paths)
        if hot is None:
            return "HOT", "no temperature can be read"
        if hot >= self.platform.hot:
            self._lock_for("HOT", LOCK_S)
            return "HOT", f"{hot:.0f} degrees Celsius"
        return None

    def ask_router(self):
        """Once a second: True when the router went silent under an open repeater, which goes off with the next tick."""
        now, locked = self._clock(), self._locked
        held = locked is not None and locked[0] == "ROUTER_SILENT"
        if self._shown[0] != "on" and not held and self._reconnect_at is None:
            self.watch.close()
            return False
        silent = self.watch.look(now)
        if not silent:
            self._reconnect_at = None
        elif self._reconnect_at is not None and now >= self._reconnect_at and self.at_rest():
            # Only at rest: others in the home WLAN may still reach a mower whose router is silent.
            self._reconnect_at = None
            self._reconnect()
        if held and silent and locked[1] < now + 2 * TICK_S:
            # Not up again to a router that is still silent: that would count as the second time.
            self._lock_for("ROUTER_SILENT", 2 * TICK_S)
        if self._shown[0] != "on" or not silent:
            return False
        again = self._silent_at is not None and now - self._silent_at < SILENT_AGAIN_S
        self._silent_at = now
        self._reconnect_at = now + RECONNECT_S
        if again:
            self._switch_off("ROUTER_SILENT")
        else:
            self._lock_for("ROUTER_SILENT", LOCK_S)
        return True

    # The home WLAN of the mower once more, as it is.
    def _reconnect(self):
        way = self.platform.uplink_wifi
        self._say("the router is silent: the home WLAN is connected anew")
        try:
            code, out, err = self.command(["nmcli", "-g", "GENERAL.CON-UUID", "device", "show", way], timeout=15)
            if code == 0 and out.strip():
                code, _, err = self.command(["nmcli", "-w", "0", "connection", "up", "uuid", out.strip(),
                                             "ifname", way], timeout=15)
        except OSError as error:
            code, err = 127, type(error).__name__
        if code != 0:
            self._say(f"the home WLAN was not connected anew: {err or code}")

    def _switch_off(self, reason):
        with self._lock:
            if self._mode != "off":
                self._mode, self._off_reason = "off", reason
                self._save()

    def tick(self):
        """One round: the repeater stays or goes up when nothing speaks against it, else it goes or stays down."""
        now = self._clock()
        why = self._why_not(now)
        if why is None:
            why = self._hold_open(now)
        if why is None:
            return
        reason, text = why
        self._close(text)
        if reason == "LOGIN_OPENED":
            # Opening the login takes every account away: the owner switches the repeater on again behind a new one.
            self._switch_off("LOGIN")
        if self._mode == "off":
            self._show("off", self._off_reason)
        else:
            self._show("held", reason)

    # The rules, the lease and the unit of an open repeater; None while it may stay, else why it goes down.
    def _hold_open(self, now):
        p = self.platform
        try:
            self.table.hold(nftables.REPEATER, nftables.repeater_on(p.iface, p.uplink_wifi))
        except (nftables.Unavailable, OSError, ValueError) as error:
            return "NO_FIREWALL", f"no rules for the repeater: {error}"
        self._open = True
        self._write_lease(p.uplink_wifi)
        # Every round: the unit ends by itself when it saw no lease for a while, a start of a running one does nothing.
        self._systemctl("start")
        if self._started_at is None:
            self._started_at = now
        self._stopped = False
        state = self._unit_state()
        if state is None:
            if now - self._started_at < STATE_GRACE_S:
                self._show("held")
                return None
            self._lock_for("AP_FAILED", LOCK_S)
            return "AP_FAILED", "the unit of the repeater tells no state"
        kind, reason, devices = state
        if kind == "held" and reason == "SETUP_AP":
            # The setup WLAN has the interface: its devices have to reach the mower, the rules of the repeater go.
            self._lock_for("SETUP_AP", SETUP_RETRY_S)
            return "SETUP_AP", "the setup WLAN has the interface"
        self._say(f"{kind} {reason or ''}".strip())
        self._show("on" if kind == "up" else "held", reason if kind == "held" else None, devices if kind == "up" else 0)
        return None

    # First the rules close, then the lease goes, then the unit is asked to stop. Rules that are closed are looked at
    # again every OFF_CHECK_S (check: now).
    def _close(self, text, check=False):
        p = self.platform
        now = self._clock()
        was_open, self._open = self._open, False
        if was_open or check or now >= self._closed_check:
            try:
                self.table.hold(nftables.REPEATER, nftables.repeater_off(p.iface))
                self._closed_check = now + OFF_CHECK_S
            except (nftables.Unavailable, OSError, ValueError) as error:
                self._closed_check = 0.0
                self._say(f"the rules of the closed repeater are not set: {error}")
        if was_open or self._leased:
            self._say(f"off: {text}")
        files.remove(self.paths.hotspot_lease)
        self._leased = False
        self._started_at = None
        if not self._stopped:
            self._stopped = True
            self._systemctl("stop")

    def _write_lease(self, way):
        os.makedirs(os.path.dirname(self.paths.hotspot_lease), exist_ok=True)
        files.write_new(self.paths.hotspot_lease, f"{int(self._boot()) + LEASE_S} {way}\n")
        self._leased = True

    def _systemctl(self, verb):
        try:
            code, _, err = self.command(["systemctl", "--no-block", verb, self.platform.unit], timeout=15)
        except OSError as error:
            code, err = 127, type(error).__name__
        if code != 0:
            self._say(f"systemctl {verb} {self.platform.unit}: {err or code}")

    # (up|held|down, reason, devices) as the unit wrote it within STATE_FRESH_S, else None.
    def _unit_state(self):
        fields = dict(line.split("=", 1) for line in (files.read_text(self.paths.hotspot_state) or "").splitlines()
                      if "=" in line)
        try:
            age = self._boot() - int(fields["at"])
            devices = max(0, int(fields.get("devices") or 0))
        except (KeyError, ValueError):
            return None
        kind = fields.get("state")
        if kind not in ("up", "held", "down") or not -2 <= age <= STATE_FRESH_S:
            return None
        reason = fields.get("reason") or None
        if kind == "held" and reason not in UNIT_REASONS:
            reason = "AP_FAILED"
        return kind, reason, devices
