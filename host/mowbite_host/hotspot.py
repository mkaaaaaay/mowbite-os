"""The WLAN the mower opens for other devices on its second WLAN interface (hotspot): their way to the internet over
the WLAN of the mower. Off unless the owner switches it on in the box of the login, with a name and a password of
its own.

The platform says in a file whether the mower can do this, and brings the unit that runs the access point and a tool
that keeps its profile. This service decides: the unit holds the access point up only while a lease stands, and the
lease is written only after the rules for the guests (nftables.py) were set and read back, every few seconds anew. To
switch off, the rules close first, then the lease goes. A service that hangs or ends lets the lease run out.

The mower comes first: no hotspot without a login that has a password (a login that is opened switches it off for
good), while the mower is not at rest, above a temperature of its processor or without the rules. Nothing about the
guests but their number is kept or shown. The password lives in the profile of the tool only.

One thread does the periodic work (run); set() and get() come from the main loop of the service.
"""
import collections
import glob
import ipaddress
import os
import re
import secrets
import threading
import time

from mowbite_host import Refused, command, files, nftables

MODES = ("off", "extender", "extender_cellular")
# Not before the measurements of its hazards: the hotspot over the mobile connection, and any hotspot while mowing.
NOT_YET_MODES = ("extender_cellular",)
OFFERED_MODES = [mode for mode in MODES if mode not in NOT_YET_MODES]
SSID_MAX = 32
PASSWORD = range(12, 64)
PASSWORD_MADE = 16
PASSWORD_LETTERS = "abcdefghijkmnpqrstuvwxyzABCDEFGHJKLMNPQRSTUVWXYZ23456789"
# MB of the hotspot over the mobile connection per day and month: (default, least, most).
LIMIT_DAY = (200, 10, 10000)
LIMIT_MONTH = (1000, 10, 100000)
# The lease is renewed and the rules and the unit are checked this often while the hotspot is wanted; the lease
# holds LEASE_S, and the unit takes none that ends later than 120 s from now.
TICK_S = 5.0
LEASE_S = 30
# While the hotspot is off or held its rules are looked at this often.
OFF_CHECK_S = 60.0
# The unit writes its state at least every 5 s; older than this it counts as dead, the first time this long after
# its start.
STATE_FRESH_S = 15
STATE_GRACE_S = 20.0
# After the temperature or a dead unit switched the hotspot off it stays off this long; after the setup WLAN took
# the interface it is tried again this often.
LOCK_S = 600.0
SETUP_RETRY_S = 60.0
# Until the measurements on the device (M3, M4) give values of a platform, cautious ones: Mbit/s forwarded each way
# and the temperature in degrees Celsius above which the hotspot goes off. hotspot.conf may name others.
RATE_MBIT = 10
HOT_C = 70
UNIT_REASONS = ("SETUP_AP", "RADAR_CHANNEL", "NO_UPLINK", "AP_FAILED", "ADDRESS_CLASH")
UNIT = re.compile(r"[A-Za-z0-9@_.-]{1,64}\.service")

Platform = collections.namedtuple("Platform", "unit tool iface uplink_wifi max_devices net rate hot")


class Invalid(Refused):
    """A value of host.hotspot_set that does not fit; data names the field."""

    def __init__(self, field, text):
        super().__init__("INVALID", text)
        self.data = {"field": field}


def _number(text, low, high):
    value = int(text)
    if not low <= value <= high:
        raise ValueError(text)
    return value


def platform(paths):
    """What the file of the platform says about its hotspot; None without the file or with one that does not fit
    (told once on the console): this mower has none."""
    env = files.read_env(paths.hotspot_conf)
    if env is None:
        return None
    try:
        net = ipaddress.ip_network(env["net"])
        if net.version != 4 or net.prefixlen != 24 or not net.is_private:
            raise ValueError(env["net"])
        for name in (env["iface"], env["uplink_wifi"]):
            if not nftables.INTERFACE.fullmatch(name):
                raise ValueError(name)
        if env["iface"] == env["uplink_wifi"] or not UNIT.fullmatch(env["unit"]) or not os.path.isabs(env["tool"]):
            raise ValueError("unit, tool or interfaces")
        return Platform(env["unit"], paths.prefix + env["tool"], env["iface"], env["uplink_wifi"],
                        _number(env["max_devices"], 1, 32), str(net),
                        # kbytes/s; 125 per Mbit/s is never a multiple of 1024 below 1024 Mbit/s (nftables.guests_on).
                        125 * _number(env.get("rate_mbit", RATE_MBIT), 1, 1000),
                        _number(env.get("hot_c", HOT_C), 40, 100))
    except (KeyError, ValueError) as error:
        print(f"hotspot: {paths.hotspot_conf} does not fit ({type(error).__name__}: {error}): no hotspot", flush=True)
        return None


def _printable(text):
    return all(0x20 <= ord(c) <= 0x7e for c in text)


def check_ssid(ssid):
    if not isinstance(ssid, str) or not 1 <= len(ssid) <= SSID_MAX or not _printable(ssid) or ssid != ssid.strip():
        raise Invalid("ssid", f"ssid has to be 1 to {SSID_MAX} printable ASCII characters without blanks at its ends")
    return ssid


def check_password(password):
    if not isinstance(password, str) or len(password) not in PASSWORD or not _printable(password):
        raise Invalid("password", f"password has to be {PASSWORD.start} to {PASSWORD.stop - 1} printable ASCII "
                                  "characters")
    return password


def _check_limit(field, value, bounds):
    _, low, high = bounds
    if type(value) is not int or not low <= value <= high:
        raise Invalid(field, f"{field} has to be a whole number from {low} to {high}")
    return value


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
    """paths: Paths; platform: Platform; table: nftables.Table of the service; doors: {port of the app: port of its
    guest listener}; login_state(): "open", "unset" or "set" of the login, None while the broker does not run its
    configuration; at_rest(): the mower is at rest; setup_open(): the setup WLAN is open on the interface; run:
    command.run; clock, boot: tests give their own."""

    def __init__(self, paths, platform, table, doors, login_state, at_rest, setup_open=lambda: False,
                 run=command.run, clock=time.monotonic, boot=boottime):
        self.paths, self.platform, self.table, self.doors = paths, platform, table, dict(doors)
        self.login_state, self.at_rest, self.setup_open, self.command = login_state, at_rest, setup_open, run
        self._clock, self._boot = clock, boot
        self.config = os.path.join(paths.hotspot_dir, "config.json")
        # The mower in its WLAN: the first address of the network, as the unit sets it.
        self.address = str(ipaddress.ip_network(platform.net)[1])
        self._lock = threading.RLock()
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._thread = None
        cfg = files.read_json(self.config) or {}
        self._mode = cfg.get("mode") if cfg.get("mode") in MODES and cfg.get("mode") not in NOT_YET_MODES else "off"
        self._ssid = self._kept(cfg.get("ssid"), check_ssid)
        self._access = cfg.get("access") if cfg.get("access") in nftables.ACCESS else "app"
        self._limits = {}
        for field, bounds in (("limit_day_mb", LIMIT_DAY), ("limit_month_mb", LIMIT_MONTH)):
            self._limits[field] = self._kept(cfg.get(field), lambda v, f=field, b=bounds: _check_limit(f, v, b),
                                             bounds[0])
        # Why the service itself switched the mode off (LOGIN), until the owner sets it again.
        self._off_reason = cfg.get("off_reason") if cfg.get("off_reason") == "LOGIN" and self._mode == "off" else None
        # What the status shows: (state, reason, devices).
        self._shown = ("off" if self._mode == "off" else "held", self._off_reason, 0)
        # The rules of an open hotspot are set; the lease is written; the unit was asked to stop since; the rules of
        # the closed one are looked at again from this time on.
        self._open = False
        self._leased = False
        self._stopped = False
        self._closed_check = 0.0
        self._started_at = None
        self._locked = None
        self._due = True
        self._said = None

    @staticmethod
    def _kept(value, check, default=None):
        try:
            return check(value)
        except Invalid:
            return default

    # ---- what the service reads and sets ---------------------------------------------------------------------

    def status(self):
        """For mowbite/host/status: everything but the password."""
        with self._lock:
            state, reason, devices = self._shown
            return {"state": state, "reason": reason, "devices": devices, "used_day_mb": 0, "used_month_mb": 0,
                    "mode": self._mode, "ssid": self._ssid, "access": self._access, "while_mowing": False,
                    **self._limits, "max_devices": self.platform.max_devices, "address": self.address,
                    "modes": list(OFFERED_MODES)}

    def get(self):
        """host.hotspot_get, in the box only: the status with the password and what host.hotspot_set takes."""
        devices = self.platform.max_devices
        return {**self.status(), "password": self._password(),
                "limits": {"ssid_max": SSID_MAX, "password_min": PASSWORD.start, "password_max": PASSWORD.stop - 1,
                           "password_made": PASSWORD_MADE,
                           "modes": list(OFFERED_MODES),
                           "limit_day_mb": list(LIMIT_DAY[1:]), "limit_month_mb": list(LIMIT_MONTH[1:]),
                           "max_devices": [devices, devices]}}

    def set(self, params):
        """host.hotspot_set, in the box only: the fields given change, the others stay. Anything but switching off
        needs the armed login. Raises Invalid or Refused; answers get()."""
        fields = ("mode", "ssid", "password", "access", "while_mowing", "limit_day_mb", "limit_month_mb",
                  "max_devices")
        unknown = sorted(set(params) - set(fields))
        if unknown:
            raise Invalid(unknown[0], f"host.hotspot_set takes {', '.join(fields)}, not {', '.join(unknown)}")
        with self._lock:
            mode = params.get("mode", self._mode)
            if mode not in MODES:
                raise Invalid("mode", f"mode is one of {', '.join(MODES)}")
            if mode in NOT_YET_MODES:
                raise self._refused("NOT_YET", "mode", "the hotspot over the mobile connection is not released yet")
            if params.get("while_mowing", False) is not False:
                if params["while_mowing"] is not True:
                    raise Invalid("while_mowing", "while_mowing has to be true or false")
                raise self._refused("NOT_YET", "while_mowing", "the hotspot while mowing is not released yet")
            if params.get("max_devices", self.platform.max_devices) != self.platform.max_devices:
                raise Invalid("max_devices", f"max_devices is {self.platform.max_devices} on this mower")
            access = params.get("access", self._access)
            if access not in nftables.ACCESS:
                raise Invalid("access", f"access is one of {', '.join(nftables.ACCESS)}")
            limits = {field: _check_limit(field, params.get(field, self._limits[field]), bounds)
                      for field, bounds in (("limit_day_mb", LIMIT_DAY), ("limit_month_mb", LIMIT_MONTH))}
            ssid = check_ssid(params["ssid"]) if "ssid" in params else self._ssid
            password = check_password(params["password"]) if "password" in params else None
            if set(params) != {"mode"} or mode != "off":
                if self.login_state() != "set":
                    raise Refused("LOGIN_OPEN", "the hotspot needs the login of the mower with a password")
            # The profile is written when the name or the password change, and before the first switching on.
            current = None if password else self._password()
            if password or ssid != self._ssid or (mode != "off" and current is None):
                ssid = ssid or "MowBite-" + "".join(secrets.choice("ABCDEFGHJKLMNPQRSTUVWXYZ23456789")
                                                    for _ in range(4))
                password = password or current or "".join(secrets.choice(PASSWORD_LETTERS)
                                                         for _ in range(PASSWORD_MADE))
                self._write_profile(ssid, password)
            self._mode, self._ssid, self._access, self._limits = mode, ssid, access, limits
            self._off_reason = None
            # The owner asked: a time the hotspot was kept off for ends.
            self._locked = None
            self._save()
            self._due = True
        self._wake.set()
        return self.get()

    @staticmethod
    def _refused(reason, field, text):
        why = Refused(reason, text)
        why.data = {"field": field}
        return why

    def _save(self):
        os.makedirs(os.path.dirname(self.config), mode=0o700, exist_ok=True)
        files.write_json(self.config, {"mode": self._mode, "ssid": self._ssid, "access": self._access,
                                       **self._limits, "off_reason": self._off_reason})

    # The password of the profile, None without a profile or a tool that tells it.
    def _password(self):
        try:
            code, out, _ = self.command([self.platform.tool, "password"], timeout=15)
        except OSError:
            return None
        password = out.strip("\n")
        return password if code == 0 and len(password) in PASSWORD and _printable(password) else None

    # The name and the password go to the tool over stdin only.
    def _write_profile(self, ssid, password):
        try:
            code, _, err = self.command([self.platform.tool, "profile"], timeout=30, input=f"{ssid}\n{password}\n")
        except OSError as error:
            code, err = 127, type(error).__name__
        if code != 0:
            raise Refused("INTERNAL", f"the profile of the hotspot was not written ({code}): "
                                      f"{str(err).replace(password, '***')[:200]}")

    # ---- the thread ---------------------------------------------------------------------------------------------

    def start(self):
        self._thread = threading.Thread(target=self.run, name="hotspot", daemon=True)
        self._thread.start()

    def stop(self):
        """The end of the service: the hotspot goes off, its rules close; the settings stay."""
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
                # Between two ticks only what switches an open hotspot off at once is looked at.
                if due or now >= next_tick or (self._open and self._why_not(now, quick=True)):
                    next_tick = now + TICK_S
                    self.tick()
            except Exception as error:  # noqa: BLE001 - the service goes on; without a lease the hotspot ends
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

    # Why the hotspot may not run now: (reason, text) or None. quick: without what costs a program or a sensor.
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

    def tick(self):
        """One round: the hotspot stays or goes up when nothing speaks against it, else it goes or stays down."""
        now = self._clock()
        why = self._why_not(now)
        if why is None:
            why = self._hold_open(now)
        if why is None:
            return
        reason, text = why
        self._close(text)
        if reason == "LOGIN_OPENED":
            # Opening the login takes every account away: the owner switches the hotspot on again behind a new one.
            with self._lock:
                self._mode, self._off_reason = "off", "LOGIN"
                self._save()
        if self._mode == "off":
            self._show("off", self._off_reason)
        else:
            self._show("held", reason)

    # The rules, the lease and the unit of an open hotspot; None while it may stay, else why it goes down.
    def _hold_open(self, now):
        p = self.platform
        try:
            part = nftables.guests_on(p.iface, p.uplink_wifi, p.net, self._access, p.rate, self.doors)
            self.table.hold("guests", part)
        except (nftables.Unavailable, OSError, ValueError) as error:
            return "NO_FIREWALL", f"no rules for the guests: {error}"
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
            return "AP_FAILED", "the unit of the hotspot tells no state"
        kind, reason, devices = state
        if kind == "held" and reason == "SETUP_AP":
            # The setup WLAN has the interface: its devices have to reach the mower, the rules of the guests go.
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
                self.table.hold("guests", nftables.guests_off(p.iface, self.doors))
                self._closed_check = now + OFF_CHECK_S
            except (nftables.Unavailable, OSError, ValueError) as error:
                self._closed_check = 0.0
                self._say(f"the rules of the closed hotspot are not set: {error}")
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
