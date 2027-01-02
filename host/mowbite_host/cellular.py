"""The mobile connection of the mower (Quectel modem with an eSIM): power, the AT port, data over usb0 behind the WLAN,
a firewall that lets nothing in from outside, the profiles of the eSIM (lpac), SMS to send, a watchdog and the data
used.

Rules: Over the mobile interface nothing connects from outside (rules in nf_tables, nftables.py; fail closed: without
them no modem), IPv4 only (no IPv6 asked for, IPv6 off on the interface) and data only with a private address from
the network (NAT of the operator as a second wall); checked before every job and every few seconds.
The activation code of an eSIM profile is a secret: it goes to lpac over stdin only, never into argv, a file, the log or
a status. SMS only go out; what comes in is read, counted and deleted, never executed. Changes that cut the connection
(switching or deleting a profile, restart) wait while a mowing job runs (may_change).

One thread does all the work (run); the calls of the service only queue a job or read the last state. The modem stays
on when the service stops; its next start takes it over (adopt).
"""
import contextlib
import glob
import ipaddress
import json
import os
import queue
import re
import secrets
import socket
import threading
import time
import uuid

from mowbite_host import Refused, command, files, modem, nftables
from mowbite_host.modem import AtError, AtPort, AtTimeout

MODES = ("off", "always", "no_wifi")
# Which way the NTRIP corrections take: auto goes over the modem when none came over the WLAN for NTRIP_STALL and back
# once the WLAN was up for NTRIP_BACK (doubled when it fails again soon, up to an hour).
NTRIP_WAYS = ("wifi", "cellular", "auto")
NTRIP_STALL = 10.0
NTRIP_BACK = 300.0
NTRIP_BACK_MAX = 3600.0
# The modem comes up after the WLAN was gone this long, and goes down after it was back this long.
WIFI_GONE_FOR = 60.0
WIFI_BACK_FOR = 120.0
WIFI_CHECK_EVERY = 10.0
# How long the OS may ask for the modem at once; it asks anew while an alarm stands.
NEED_MAX = 120.0
WATCH_EVERY = 30.0
# The protection of the interface (rules, IPv6, name) is checked this often while the modem is on.
GUARD_EVERY = 5.0
INBOX_EVERY = 600.0
FAILS_BEFORE_RESTART = 3
RESTARTS_PER_HOUR = 3
UNREGISTERED_RESTART = 900.0
# A fault of starts and restarts is tried anew after this time, doubled with each fault up to FAULT_RETRY_MAX and
# back to it once the modem finds a network or the owner tries again; one of the protection stays until the owner.
FAULT_RETRY = 3600.0
FAULT_RETRY_MAX = 86400.0
REGISTER_WAIT = 120.0
DATA_RETRY = 60.0
# Without an address from the network the wait doubles up to this; a new start of the modem or APN resets it.
NO_ADDRESS_RETRY_MAX = 3600.0
EXPOSED_RETRY = 3600.0
# The EC200A (by its USB id) starts anew by itself 4 to 5 minutes after its start while it is hardly used. An answer
# from the network every 30 s keeps it up, one every 2 minutes does not (measured on a Tron).
RESTLESS = ("2c7c", "6005")
ALIVE_EVERY = 30.0
ALIVE_WAIT = 2.0
MAX_JOBS = 8
LPAC_TIMEOUT = {"add": 900, "enable": 180, "disable": 180, "delete": 180, "rename": 60, "list": 120,
                "notification": 120}
ESIM_JOBS = ("add", "enable", "disable", "delete", "rename")
# Jobs that cut the connection: not while a mowing job runs.
CUTTING = ("enable", "disable", "delete", "restart")
CONNECTION = "mowbite-cellular"
CONNECTION_UUID = str(uuid.uuid5(uuid.NAMESPACE_DNS, "mowbite-cellular"))
# Behind the WLAN (NetworkManager: 600) and the cable (100).
METRIC = 900
ACTIVATION = re.compile(r"(?:LPA:)?1\$[A-Za-z0-9.\-]{1,100}\$[A-Za-z0-9\-]{0,100}(?:\$[0-9.]{0,40})?(?:\$1)?", re.I)
CONFIRMATION = re.compile(r"[\x21-\x7e]{1,32}")
ICCID = re.compile(r"[0-9]{18,20}")
APN = re.compile(r"[A-Za-z0-9._\-]{0,63}")
ADDRESS = re.compile(r"(?:[0-9]{1,3}\.){3}[0-9]{1,3}")
# Addresses behind the NAT of an operator; any other address means the mower is reachable from the internet.
PRIVATE = [ipaddress.ip_network(n) for n in ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16", "100.64.0.0/10")]
PORTS = (32768, 60999)
# Switches of the owner, all off from the start: updates and the live picture over the modem, networks abroad.
SWITCHES = ("updates_cellular", "live_cellular", "roaming")
# With the modem off, s until the rules that could not be set are tried again.
FIREWALL_RETRY = 600.0
# Warnings at these shares of limit_mb, each once a month (CELLULAR_LIMIT).
LIMIT_LEVELS = (80, 100)
EID = re.compile(r"[0-9]{32}")


class Invalid(Exception):
    pass


def check_mode(mode):
    if mode not in MODES:
        raise Invalid(f"mode has to be one of {', '.join(MODES)}")
    return mode


def check_apn(apn):
    if not isinstance(apn, str) or not APN.fullmatch(apn):
        raise Invalid("apn has to be up to 63 letters, digits, dots, dashes or underscores")
    return apn


def check_code(code, confirmation=None):
    if not isinstance(code, str) or not ACTIVATION.fullmatch(code.strip()):
        raise Invalid("this is not an activation code of an eSIM profile")
    if confirmation is not None and not (isinstance(confirmation, str) and CONFIRMATION.fullmatch(confirmation)):
        raise Invalid("the confirmation code has to be 1 to 32 printable characters")
    return code.strip(), confirmation or None


def check_iccid(iccid):
    if not isinstance(iccid, str) or not ICCID.fullmatch(iccid):
        raise Invalid("an ICCID has 18 to 20 digits")
    return iccid


# "" takes the own name of a profile away.
def check_name(name):
    if not isinstance(name, str) or len(name) > 32 or any(ord(c) < 0x20 for c in name) or name.startswith("-"):
        raise Invalid("a name has up to 32 characters without control characters and does not start with -")
    return name


def check_ntrip(way):
    if way not in NTRIP_WAYS:
        raise Invalid(f"ntrip has to be one of {', '.join(NTRIP_WAYS)}")
    return way


def check_switch(name, value):
    if not isinstance(value, bool):
        raise Invalid(f"{name} is true or false")
    return value


def check_limit(limit):
    if limit is not None and (not isinstance(limit, int) or isinstance(limit, bool) or not 1 <= limit <= 10_000_000):
        raise Invalid("limit_mb is a whole number of MB from 1, or null")
    return limit


def connection_profile(net, metric=METRIC):
    return "\n".join(["[connection]", f"id={CONNECTION}", f"uuid={CONNECTION_UUID}", "type=ethernet",
                      f"interface-name={net}", "autoconnect=false", "", "[ethernet]", "",
                      "[ipv4]", "method=auto", f"route-metric={metric}", "", "[ipv6]", "method=disabled", ""])


def ask_network(net, server):
    """A small question to the name server of the network over net (who keeps the root of the names), for its answer to
    come in; what it says does not matter."""
    question = secrets.token_bytes(2) + bytes((1, 0, 0, 1, 0, 0, 0, 0, 0, 0)) + bytes((0, 0, 6, 0, 1))
    with contextlib.suppress(OSError), socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, net.encode())
        s.settimeout(ALIVE_WAIT)
        s.connect((server, 53))
        s.send(question)
        s.recv(512)


# Whether the default route with the lowest metric goes over net (/proc/net/route: Iface, Destination, Gateway, Flags,
# RefCnt, Use, Metric, Mask, all hex but the names and counts).
def default_over(table, net):
    best = None
    for line in table.splitlines()[1:]:
        fields = line.split()
        if len(fields) < 8 or fields[1] != "00000000" or fields[7] != "00000000":
            continue
        try:
            up, metric = int(fields[3], 16) & 1, int(fields[6])
        except ValueError:
            continue
        if up and (best is None or metric < best[0]):
            best = (metric, fields[0])
    return best is not None and best[1] == net


def profile_view(item):
    cls = item.get("profileClass")
    state = item.get("profileState") == "enabled"
    return {"iccid": str(item.get("iccid") or ""),
            "name": item.get("profileNickname") or item.get("profileName") or item.get("serviceProviderName"),
            "provider": item.get("serviceProviderName"), "class": cls, "enabled": state,
            # The profile of the maker (provisioning) stays; an enabled profile has to be switched off first.
            "deletable": cls != "provisioning" and not state}


class Cellular:
    """paths: Paths; run: command.run; hardware: modem.Hardware; wifi_up: whether a WLAN connection is up now;
    may_change: whether the mower is at rest; on_change(get()) when state, job or way change (event CELLULAR);
    on_route(interface or None): where NTRIP binds its socket (host/route, SO_BINDTODEVICE); on_limit(percent, month,
    used_mb, limit_mb) once a month per level of LIMIT_LEVELS (event CELLULAR_LIMIT); on_cellular({route,
    live_cellular}) at the first tick and on each change of either (host/cellular, for the camera); sleep and clock:
    tests give their own."""

    def __init__(self, paths, run=command.run, hardware=modem.TRON, wifi_up=None, may_change=lambda: True,
                 sleep=time.sleep, clock=time.monotonic, wall=time.time, gpio_write=None, at_scale=1.0,
                 on_change=None, on_route=None, firewall=None, on_limit=None, on_cellular=None):
        self.paths, self.command, self.hw = paths, run, hardware
        self.firewall = firewall or nftables.Table()
        self.wifi_up = wifi_up or (lambda: True)
        self.may_change = may_change
        self.on_change = on_change or (lambda status: None)
        self.on_route = on_route or (lambda address: None)
        self.on_limit = on_limit or (lambda percent, month, used_mb, limit_mb: None)
        self.on_cellular = on_cellular or (lambda flags: None)
        self._sleep, self._clock, self._wall = sleep, clock, wall
        self.at_scale = at_scale
        self.dir = paths.cellular_dir
        self.log = modem.Log(os.path.join(self.dir, "cellular.log"), wall)
        self.gpio = modem.Gpio(paths.gpio, gpio_write)
        self.port_path = paths.prefix + hardware.at_port
        self._lock = threading.RLock()
        self._jobs = queue.Queue(MAX_JOBS)
        self._stop = threading.Event()
        self._thread = None
        cfg = files.read_json(os.path.join(self.dir, "config.json")) or {}
        self._mode = cfg.get("mode") if cfg.get("mode") in MODES else "off"
        self._apn = cfg.get("apn") if isinstance(cfg.get("apn"), str) and APN.fullmatch(cfg["apn"]) else ""
        try:
            self._limit_mb = check_limit(cfg.get("limit_mb"))
        except Invalid:
            self._limit_mb = None
        self._ntrip = cfg.get("ntrip") if cfg.get("ntrip") in NTRIP_WAYS else "auto"
        self._switches = {name: cfg.get(name) is True for name in SWITCHES}
        self._over_modem = False
        self._flags_published = None
        # The EID names the device: only in memory and in host.esim_list, never in the log.
        self._eid = None
        self._via = "wifi"
        self._stalled_since = None
        self._back_after = NTRIP_BACK
        self._went_back = None
        self._route_ready = False
        self._published = None
        self._shown = None
        self._powered = False
        self._data = False
        self._fault = None
        self._fault_retry_at = None
        self._fault_wait = FAULT_RETRY
        self._message = None
        # NO_FIREWALL while the rules for the mobile interface cannot be set, and when they are tried again.
        self._firewall_reason = None
        self._firewall_next = 0.0
        self._seen = {}
        # In a network at all, which is enough for an SMS, and in one with data.
        self._registered = False
        self._packet = False
        self._profiles = None
        # Profiles whose notifications did not go out yet.
        self._unsent = set()
        self._op = None
        self._fails = 0
        self._restarts = []
        self._keep = False
        self._list_queued = False
        self._redial = False
        self._retry_at = 0.0
        self._next_usage = 0.0
        self._next_watch = 0.0
        self._next_guard = 0.0
        self._pdp_address = None
        self._next_inbox = 0.0
        self._next_data = 0.0
        self._no_address_wait = DATA_RETRY
        self._wifi_state = (True, self._clock())
        self._wifi_checked = -WIFI_CHECK_EVERY
        self._needed_until = 0.0
        self._unregistered_since = None
        self._usage = self._load_usage()
        self._usage_saved = 0.0
        # What had come in when the network was asked last, None to ask at once.
        self._alive_rx = None
        self._next_alive = 0.0
        self.ask = ask_network

    # ---- what the service reads (host.cellular_get, host.esim_list) -----------------------------------------

    def get(self):
        with self._lock:
            profile = next((p for p in self._profiles or [] if p["enabled"]), None)
            return {"mode": self._mode, "state": self._state(), "message": self._fault or self._message,
                    "reason": self._firewall_reason,
                    "operator": self._seen.get("operator"), "tech": self._seen.get("tech"),
                    "signal": {key: self._seen.get(key) for key in ("rssi", "rsrp", "rsrq")},
                    "apn": self._apn or None,
                    "profile": {"name": profile["name"], "iccid_tail": profile["iccid"][-4:]} if profile else None,
                    # An own profile is set up and on: the app offers settings that need the SIM only then.
                    "esim_ready": bool(profile and profile["class"] == "operational"),
                    "route": self._route(), **self._switches,
                    "ntrip": self._ntrip, "ntrip_via": self._via, "usage": self._usage_view(),
                    "job": dict(self._op) if self._op else None, "restarts_last_hour": len(self._recent())}

    # Data go over the modem now: its connection is up and the default route takes it (not the WLAN or the cable).
    def _route(self):
        return self._data and self._over_modem

    # Whether an update may download now: not over the modem unless updates_cellular.
    def downloads_allowed(self):
        with self._lock:
            return not self._route() or self._switches["updates_cellular"]

    def _state(self):
        return ("fault" if self._fault else "off" if not self._powered else "data" if self._data
                else "registered" if self._registered else "searching")

    def config(self):
        with self._lock:
            return {"mode": self._mode, "apn": self._apn, "limit_mb": self._limit_mb, "ntrip": self._ntrip,
                    **self._switches}

    def _usage_view(self):
        with self._lock:
            u = self._usage
            return {"month": u["month"], "rx": u["rx"], "tx": u["tx"], "limit_mb": self._limit_mb,
                    "over": self._over_limit()}

    def _over_limit(self):
        return self._limit_mb is not None and self._usage["rx"] + self._usage["tx"] >= self._limit_mb * 1_000_000

    # The EID and the profiles last read; None before the first read (a job reads them, the call does not wait).
    def esim_list(self, refresh=False):
        if (refresh or self._profiles is None or self._eid is None) and not self._list_queued:
            self._list_queued = True
            try:
                self._submit("esim_list")
            except Refused:
                self._list_queued = False
                raise
        with self._lock:
            return {"eid": self._eid,
                    "profiles": [dict(p) for p in self._profiles] if self._profiles is not None else None}

    # ---- what the service asks for -------------------------------------------------------------------------

    _UNSET = object()

    # host.cellular_set; limit_mb None takes the limit away, apn None or "" gives the one of the profile.
    def set(self, mode=None, apn=_UNSET, limit_mb=_UNSET, ntrip=None, **switches):
        with self._lock:
            unknown = set(switches) - set(SWITCHES)
            if unknown:
                raise Invalid(f"unknown setting {', '.join(sorted(unknown))}")
            switches = {name: check_switch(name, value) for name, value in switches.items()}
            roaming_before = self._switches["roaming"]
            mode = check_mode(mode) if mode is not None else None
            apn = check_apn("" if apn is None else apn) if apn is not self._UNSET else None
            ntrip = check_ntrip(ntrip) if ntrip is not None else None
            limit = check_limit(limit_mb) if limit_mb is not self._UNSET else self._UNSET
            if ntrip is not None:
                self._ntrip = ntrip
            if mode is not None:
                self._mode = mode
                # Setting the mode is how the owner tries again after a fault.
                self._clear_fault()
            if apn is not None:
                self._apn = apn
            if limit is not self._UNSET:
                self._limit_mb = limit
            self._switches.update(switches)
            self._save_config()
        self.log.line(f"config mode={self._mode} apn={'set' if self._apn else 'modem'} limit={self._limit_mb} "
                      f"ntrip={self._ntrip} " + " ".join(f"{k}={v}" for k, v in self._switches.items()))
        if apn is not None and self._powered:
            self._submit("apn")
        if self._switches["roaming"] != roaming_before and self._powered:
            self._submit("roaming")
        return self.get()

    def _save_config(self):
        os.makedirs(self.dir, 0o700, exist_ok=True)
        files.write_json(os.path.join(self.dir, "config.json"),
                         {"mode": self._mode, "apn": self._apn, "limit_mb": self._limit_mb, "ntrip": self._ntrip,
                          **self._switches})

    def restart(self):
        self._submit("restart")
        return {"accepted": True}

    def esim_add(self, code, confirmation=None):
        code, confirmation = check_code(code, confirmation)
        self._submit("add", code=code, confirmation=confirmation)
        return {"accepted": True}

    def esim_enable(self, iccid):
        self._submit("enable", iccid=check_iccid(iccid))
        return {"accepted": True}

    def esim_disable(self, iccid):
        self._submit("disable", iccid=check_iccid(iccid))
        return {"accepted": True}

    def esim_delete(self, iccid):
        self._submit("delete", iccid=check_iccid(iccid))
        return {"accepted": True}

    def esim_rename(self, iccid, name):
        self._submit("rename", iccid=check_iccid(iccid), name=check_name(name))
        return {"accepted": True}

    # From the status of mowbite_ntrip: whether corrections come in over the way they take now.
    def corrections(self, receiving):
        with self._lock:
            if receiving:
                self._stalled_since = None
            elif self._stalled_since is None:
                self._stalled_since = self._clock()

    # The OS needs the modem for so many seconds more (an alarm), whatever the WLAN does; 0 ends it. Mode off stays off.
    def need(self, seconds):
        with self._lock:
            self._needed_until = self._clock() + min(seconds, NEED_MAX)

    # An SMS to number (mowbite_net and the gate of alerts.py decide who and how often); it goes out once the modem
    # is registered.
    # done(ok, reason, detail): told once the job ended, from the thread of the service; without ok a
    # reason of the event SMS and what the modem said, or None.
    def sms_send(self, number, text, kind="message", done=None):
        self._submit("sms", number=modem.check_number(number), text=modem.sms_text(text), kind=str(kind)[:24],
                     done=done or (lambda ok, reason=None, detail=None: None))
        return {"accepted": True}

    def _submit(self, job, **args):
        if job in CUTTING and not self.may_change():
            raise Refused("NOT_AT_REST", "the mower is not at rest; the connection is not changed now")
        if job in ESIM_JOBS and self._op and self._op["state"] == "running":
            raise Refused("BUSY", f"the eSIM is busy with {self._op['op']}")
        try:
            self._jobs.put_nowait((job, args))
        except queue.Full:
            raise Refused("BUSY", "the modem has too much to do") from None

    # ---- the thread ------------------------------------------------------------------------------------------

    def start(self):
        self._thread = threading.Thread(target=self.run, name="cellular", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(60)

    def run(self):
        self.adopt()
        while not self._stop.is_set():
            try:
                if not self.tick():
                    self._stop.wait(1.0)
            except Exception as error:  # noqa: BLE001 - the service goes on, the log tells
                self.log.line(f"error {type(error).__name__}")
                self._stop.wait(5.0)

    # One step: a job if one waits, else the periodic work. True when it did a job.
    def tick(self):
        self._guard()
        try:
            kind, args = self._jobs.get_nowait()
        except queue.Empty:
            self._periodic()
            self._tell()
            return False
        self._do(kind, args)
        self._tell()
        return True

    # The event on a change of state, job, way, limit or switch, the interface on host/route and host/cellular.
    def _tell(self):
        with self._lock:
            shown = (self._state(), self._op and self._op["state"], self._op and self._op["op"], self._route(),
                     self._via, self._over_limit(), tuple(self._switches.values()), self._firewall_reason)
            flags = {"route": self._route(), "live_cellular": self._switches["live_cellular"]}
            interface = self.hw.net if self._via == "cellular" and self._route_ready else None
        if flags != self._flags_published:
            self._flags_published = flags
            with contextlib.suppress(Exception):
                self.on_cellular(flags)
        if interface != self._published:
            self._published = interface
            with contextlib.suppress(Exception):
                self.on_route(interface)
        if shown != self._shown:
            self._shown = shown
            with contextlib.suppress(Exception):
                self.on_change(self.get())

    # A start of the service finds the pins as they were left: modem up and port there → carry on, else free them.
    def adopt(self):
        claimed = [pin for pin in self._pins() if self.gpio.claimed(pin)]
        if claimed and len(claimed) == len(self._pins()) and os.path.exists(self.port_path):
            self._powered = True
            self.log.line("adopt: modem was on")
            self._next_watch = 0.0
            if not self._firewall():
                self._shutdown("no firewall")
        else:
            for pin in claimed:
                self.gpio.release(pin)

    # ---- periodic work ---------------------------------------------------------------------------------------

    # (up, seconds in that state) of the WLAN, asked at most every WIFI_CHECK_EVERY.
    def _wifi(self):
        up, since = self._wifi_state
        if self._clock() >= self._wifi_checked + WIFI_CHECK_EVERY:
            self._wifi_checked = self._clock()
            now_up = bool(self.wifi_up())
            if now_up != up:
                self._wifi_state = up, since = now_up, self._clock()
        return up, self._clock() - since

    def _wanted(self):
        if self._mode == "off":
            return False
        if self._mode == "always" or self._ntrip in ("cellular", "auto"):
            return True
        if self._clock() < self._needed_until:
            return True
        up, held = self._wifi()
        if up:
            return self._powered and held < WIFI_BACK_FOR
        return self._powered or held >= WIFI_GONE_FOR

    # The way of the NTRIP corrections; over the modem only while its data, address and gateway are there.
    def _choose_way(self):
        now = self._clock()
        ready = self._data and self._route_ready
        stalled = self._stalled_since is not None and now - self._stalled_since >= NTRIP_STALL
        way = self._via
        if self._ntrip == "wifi" or not ready:
            way = "wifi"
        elif self._ntrip == "cellular":
            way = "cellular"
        elif self._via == "wifi" and stalled:
            if self._went_back is not None and now - self._went_back < 2 * NTRIP_BACK:
                self._back_after = min(NTRIP_BACK_MAX, self._back_after * 2)
            else:
                self._back_after = NTRIP_BACK
            way = "cellular"
        elif self._via == "cellular":
            up, held = self._wifi()
            if (up and held >= self._back_after) or (stalled and up):
                way = "wifi"
                self._went_back = now
        if way != self._via:
            self.log.line(f"ntrip: over {way}")
            with self._lock:
                self._via, self._stalled_since = way, None

    def _periodic(self):
        now = self._clock()
        # Also while the modem is off: the owner learns before switching it on that it cannot run.
        if not self._powered and now >= self._firewall_next:
            self._firewall()
        if self._fault and self._fault_retry_at is not None and now >= self._fault_retry_at:
            self.log.line("fault: trying anew")
            with self._lock:
                self._clear_fault(by_owner=False)
        if self._fault:
            if self._powered:
                self._shutdown("fault")
            return
        want = self._wanted()
        if want and not self._powered:
            if now >= self._retry_at:
                self._bring_up()
        elif not want and self._powered:
            self._shutdown("not wanted")
            return
        if not self._powered:
            self._choose_way()
            return
        if now >= self._next_watch:
            self._next_watch = now + WATCH_EVERY
            self._watch()
        with self._lock:
            self._roll_month()
        if self._data and self._over_limit():
            self.log.line("data limit reached: data off, SMS go on")
            self._undial()
            with self._lock:
                self._message = "the data limit of the month is reached"
        if self._powered and want and not self._data and self._packet and now >= self._next_data and \
                not self._over_limit():
            self._next_data = now + DATA_RETRY
            self._dial()
        if self._powered and self._redial and self.may_change():
            self._redial = False
            self._undial()
            with contextlib.suppress(AtTimeout, AtError, Refused):
                with self._exclusive(), self._port() as at:
                    self._set_apn(at)
            self._next_data = 0.0
            self._no_address_wait = DATA_RETRY
        if self._powered and self._data and now >= self._next_usage:
            self._next_usage = now + 10.0
            self._count_usage()
        if self._powered and self._data and now >= self._next_alive:
            self._next_alive = now + ALIVE_EVERY
            self._stay_alive()
        self._check_default()
        self._check_limit()
        self._choose_way()

    def _watch(self):
        try:
            with self._exclusive(), self._port() as at:
                at.command("AT", 3.0)
                self._read_state(at)
                if self._data:
                    self._read_address(at)
                if self._wall() >= self._next_inbox:
                    self._next_inbox = self._wall() + INBOX_EVERY
                    self._read_inbox(at)
            self._fails = 0
        except (AtTimeout, AtError, Refused):
            self._fails += 1
            self._check_data()
            self.log.line(f"watch: no answer ({self._fails})")
            if self._fails >= FAILS_BEFORE_RESTART:
                self._restart_modem("no answer to AT")
            return
        self._check_data()
        if self._registered:
            self._unregistered_since = None
            self._fault_wait = FAULT_RETRY
        elif self._unregistered_since is None:
            self._unregistered_since = self._clock()
        elif self._clock() - self._unregistered_since > UNREGISTERED_RESTART:
            self._restart_modem("no network for a long time")

    # Which way the default route takes; read each tick while the data connection is up.
    def _check_default(self):
        over = False
        if self._data:
            with contextlib.suppress(OSError):
                with open(self.paths.prefix + "/proc/net/route") as f:
                    over = default_over(f.read(), self.hw.net)
        if over != self._over_modem:
            self.log.line(f"default route over {self.hw.net if over else 'another interface'}")
        with self._lock:
            self._over_modem = over

    # The data connection counts while NetworkManager holds it up on the interface.
    def _check_data(self):
        if not self._data:
            return
        code, out, _ = self._nmcli("-t", "-f", "DEVICE,STATE", "device", timeout=15)
        if code == 0 and f"{self.hw.net}:connected" not in out.splitlines():
            self.log.line("data lost")
            self._clear_route()
            with self._lock:
                self._data = False
            return
        if not self._refused_exposed():
            self._check_route()

    # (address, gateway) of the interface from NetworkManager; None while it has none.
    def _address(self):
        code, out, _ = self._nmcli("-g", "IP4.ADDRESS,IP4.GATEWAY", "device", "show", self.hw.net, timeout=15)
        if code != 0:
            return None
        lines = [line.strip() for line in out.splitlines()]
        address = next((line.split("|")[0].split("/")[0] for line in lines if "/" in line), None)
        gateway = next((line for line in lines if line and "/" not in line), None)
        if not (address and gateway and ADDRESS.fullmatch(address) and ADDRESS.fullmatch(gateway)):
            return None
        return address, gateway

    # A socket bound to the interface goes out by its default route (metric 900 in the main table), so the
    # interface needs an address and a gateway.
    def _check_route(self):
        ready = self._address() is not None
        if ready != self._route_ready:
            self.log.line(f"route for ntrip {'ready' if ready else 'gone'}")
        with self._lock:
            self._route_ready = ready

    def _clear_route(self):
        with self._lock:
            self._route_ready = False

    def _read_state(self, at):
        seen, packet, network = {}, False, False
        # Without LTE the modem falls back to GSM or UMTS: an SMS goes there too, where data may not.
        for kind in ("CEREG", "CGREG", "CREG"):
            with contextlib.suppress(AtError):
                state = modem.parse_registration(at.command(f"AT+{kind}?", 3.0), kind)
                packet = kind != "CREG" and modem.registered(state)
                network = packet or kind == "CREG" and modem.registered(state, sms=True)
            if network:
                break
        if network:
            with contextlib.suppress(AtError):
                seen.update(modem.parse_cops(at.command("AT+COPS?", 5.0)))
            with contextlib.suppress(AtError):
                seen.update(modem.parse_qcsq(at.command("AT+QCSQ", 3.0)))
            if "rssi" not in seen:
                with contextlib.suppress(AtError):
                    rssi = modem.parse_csq(at.command("AT+CSQ", 3.0))
                    if rssi is not None:
                        seen["rssi"] = rssi
        with self._lock:
            self._registered, self._packet, self._seen = network, packet, seen
            if not packet:
                self._data = False
            self._message = None if self._registered else "searching for a network"

    # Reads the messages that came in, counts them and deletes them; nothing of them is kept or acted on.
    def _read_inbox(self, at):
        # PDU mode: a message is one line of hex digits, so no text can look like a result code.
        with contextlib.suppress(AtError):
            at.command("AT+CMGF=0", 3.0)
            messages = modem.parse_cmgl(at.command("AT+CMGL=4", 15.0, label="AT+CMGL"))
            for message in messages:
                with contextlib.suppress(AtError):
                    at.command(f"AT+CMGD={message['index']}", 5.0)
            if messages:
                self.log.line(f"sms: {len(messages)} received and deleted, none acted on")

    # ---- power and the AT port -------------------------------------------------------------------------------

    def _pins(self):
        return list(self.hw.hold) + [pin for pin, _, _ in self.hw.pulses]

    @contextlib.contextmanager
    def _exclusive(self):
        with modem.file_lock(self.paths.cellular_lock, sleep=self._sleep, clock=self._clock):
            yield

    def _port(self):
        return AtPort(self.port_path, self.log, scale=self.at_scale)

    def _wait(self, condition, timeout, step=1.0):
        end = self._clock() + timeout
        while self._clock() < end:
            if condition():
                return True
            self._sleep(step)
        return condition()

    def _power_on(self):
        if not self._firewall():
            raise Refused("UNSUPPORTED", "no firewall for the mobile interface: the modem stays off")
        pins = self._pins()
        claimed = []
        try:
            for pin in pins:
                self.gpio.claim(pin)
                claimed.append(pin)
            for pin in self.hw.hold:
                self.gpio.out(pin, 1)
            self._sleep(self.hw.settle)
            for pin, level, seconds in self.hw.pulses:
                self.gpio.out(pin, 1 - level)
                self.gpio.set(pin, level)
                self._sleep(seconds)
                self.gpio.set(pin, 1 - level)
                self._sleep(self.hw.settle)
        except (Refused, OSError):
            for pin in claimed:
                self.gpio.release(pin)
            raise
        self.log.line("power on: pins set")
        if not self._wait(lambda: os.path.exists(self.port_path), self.hw.boot_wait):
            self._release_pins()
            raise Refused("MODEM_FAILED", "the modem did not show its AT port")
        self._sleep(3.0)

    def _release_pins(self):
        for pin in self._pins():
            self.gpio.release(pin)

    def _power_off(self):
        with contextlib.suppress(Refused, AtTimeout, AtError):
            with self._exclusive(), self._port() as at:
                with contextlib.suppress(AtTimeout):
                    at.command("AT+QPOWD=1", 5.0)
            self._wait(lambda: not os.path.exists(self.port_path), 15.0)
        self._release_pins()
        self.log.line("power off")

    # True when the modem is on and set up. A failed start frees the pins, waits longer each time and after
    # RESTARTS_PER_HOUR of them in an hour stops trying (fault).
    def _bring_up(self):
        self._message = "starting"
        try:
            self._power_on()
            try:
                with self._exclusive(), self._port() as at:
                    self._init(at)
            except (AtTimeout, AtError):
                self._power_off()
                raise
        except (Refused, AtTimeout, AtError) as error:
            self._start_failed(str(error))
            return False
        with self._lock:
            self._powered, self._fails = True, 0
        self._next_watch = 0.0
        self._no_address_wait = DATA_RETRY
        self.log.line("modem on")
        self._wait_registered()
        return True

    def _start_failed(self, why):
        self._release_pins()
        self._restarts.append(self._clock())
        failures = len(self._recent())
        self.log.line(f"start failed ({failures}): {why}")
        with self._lock:
            self._message = why
            self._powered = self._data = False
            if failures >= RESTARTS_PER_HOUR and not self._fault:
                self._set_fault(f"the modem did not start {failures} times within an hour: {why}")
            self._retry_at = self._clock() + min(900.0, 60.0 * 2 ** (failures - 1))

    def _init(self, at):
        at.command("ATE0", 3.0)
        at.command("AT+CMEE=1", 3.0)
        at.command("AT+CFUN=1", 10.0)
        self._set_apn(at)
        self._set_roaming(at)

    # Quectel: roamservice 1 off, 2 on; the last 1 takes effect at once.
    def _set_roaming(self, at):
        on = self._switches["roaming"]
        try:
            at.command(f'AT+QCFG="roamservice",{2 if on else 1},1', 5.0)
        except AtError as error:
            self.log.line(f"roaming not set: {error}")
            with self._lock:
                self._message = "the modem did not take the roaming setting"

    def _set_apn(self, at):
        apn = self._apn
        if not apn:
            apn = modem.auto_apn(modem.parse_cgdcont(at.command("AT+CGDCONT?", 5.0)))
        # IPv4 only (the rules drop IPv6 over the interface); without a known APN the network gives its default.
        at.command(f'AT+CGDCONT=1,"IP","{apn or ""}"', 5.0, label="AT+CGDCONT=1")

    def _wait_registered(self, timeout=REGISTER_WAIT):
        def registered():
            try:
                with self._exclusive(), self._port() as at:
                    self._read_state(at)
            except (AtTimeout, AtError, Refused):
                return False
            return self._registered

        return self._wait(registered, timeout, 5.0)

    def _shutdown(self, why):
        self.log.line(f"shutdown: {why}")
        self._undial()
        self._power_off()
        with self._lock:
            self._powered = self._data = False
            self._registered, self._packet, self._seen = False, False, {}
            self._fails, self._unregistered_since, self._redial = 0, None, False

    def _recent(self):
        now = self._clock()
        self._restarts = [t for t in self._restarts if now - t < 3600]
        return self._restarts

    # A restart of the modem; counted ones at most RESTARTS_PER_HOUR, then the service stops trying (fault). Uncounted:
    # the restart after a switch of profile, which the eSIM job already allowed.
    def _restart_modem(self, why, counted=True):
        if counted:
            if len(self._recent()) >= RESTARTS_PER_HOUR:
                self.log.line(f"fault: {RESTARTS_PER_HOUR} restarts within an hour ({why})")
                with self._lock:
                    self._set_fault(f"the modem was restarted {RESTARTS_PER_HOUR} times within an hour: {why}")
                self._shutdown("fault")
                return
            self._restarts.append(self._clock())
        self.log.line(f"restart: {why}")
        self._shutdown(why)
        if self._fault is None and (self._keep or self._wanted()):
            self._bring_up()

    # ---- data ------------------------------------------------------------------------------------------------

    # Turns the modem off when the interface is not protected; before every job and every GUARD_EVERY.
    def _guard(self):
        if not self._powered or self._clock() < self._next_guard:
            return
        self._next_guard = self._clock() + GUARD_EVERY
        try:
            why = self._unguarded()
        except Exception as error:  # noqa: BLE001 - an unknown state counts as unprotected
            why = f"the check of the protection failed ({type(error).__name__})"
        if not why:
            return
        self.log.line(f"{why}: modem off")
        # A cause that stays ends in a fault after RESTARTS_PER_HOUR rounds, not a new start every minute.
        if len(self._recent()) >= RESTARTS_PER_HOUR:
            with self._lock:
                self._fault = f"the modem was turned off {RESTARTS_PER_HOUR} times within an hour: {why}"
        else:
            self._restarts.append(self._clock())
        try:
            self._shutdown(why)
        except Exception:  # noqa: BLE001 - the pins at least go back
            self._release_pins()
            self._powered = False
            raise
        finally:
            with self._lock:
                self._message = why
            self._retry_at = self._clock() + 60.0

    def _unguarded(self):
        if not self._firewall():
            return "no firewall for the mobile interface"
        if not self._no_ipv6():
            return f"IPv6 stays on over {self.hw.net}"
        other = self._renamed()
        if other:
            return f"the interface of the modem is called {other}, the rules hold {self.hw.net}"
        return None

    # Another interface of the modem's driver: the rules and NetworkManager would not know it.
    def _renamed(self):
        root = self.paths.prefix + "/sys/class/net"
        if not self.hw.driver or not os.path.isdir(root):
            return None
        for name in sorted(os.listdir(root)):
            driver = os.path.basename(os.path.realpath(os.path.join(root, name, "device", "driver")))
            if name != self.hw.net and driver == self.hw.driver:
                return name
        return None

    def _read_address(self, at):
        try:
            cids = modem.data_cids(modem.parse_cgdcont(at.command("AT+CGDCONT?", 5.0)))
            address = modem.parse_cgpaddr(at.command("AT+CGPADDR", 5.0), cids)
        except AtError:
            address = None
        with self._lock:
            self._pdp_address = address

    # The range of ports the kernel hands out to outgoing sockets: answers over UDP come back to these.
    def _ports(self):
        try:
            with open(self.paths.prefix + "/proc/sys/net/ipv4/ip_local_port_range") as f:
                low, high = (int(x) for x in f.read().split())
            return low, high
        except (OSError, ValueError):
            return PORTS

    # Loads the rules unless they are there and checks them; False (and no data, no modem) when that does not work.
    def _firewall(self):
        try:
            if self.firewall.hold("mobile", nftables.mobile(self.hw.net, self._ports())):
                self.log.line("firewall loaded")
            self._firewall_reason, self._firewall_next = None, float("inf")
            return True
        except (nftables.Unavailable, OSError, ValueError) as error:
            if self._firewall_reason is None:
                self.log.line(f"firewall: {error}")
            self._firewall_reason, self._firewall_next = "NO_FIREWALL", self._clock() + FIREWALL_RETRY
            return False

    # No IPv6 over the interface (the rules drop it as well): NetworkManager switches it off, this checks and insists.
    def _no_ipv6(self):
        path = f"{self.paths.prefix}/proc/sys/net/ipv6/conf/{self.hw.net}/disable_ipv6"
        if not os.path.exists(path):
            return True
        with contextlib.suppress(OSError):
            with open(path) as f:
                if f.read().strip() == "1":
                    return True
            with open(path, "w") as f:
                f.write("1")
            with open(path) as f:
                return f.read().strip() == "1"
        return False

    # Takes the data connection down when it is exposed; tries again in an hour.
    def _refused_exposed(self):
        why, retry = self._exposed()
        if not why:
            return False
        self.log.line(f"data off: {why}")
        self._undial()
        with self._lock:
            self._message = f"no data: {why}"
        self._next_data = self._clock() + retry
        return True

    # (why the data connection that came up must not stay, seconds until the next try), why None when it may. The
    # address that counts is the one the network gave the modem (usb0 only has one of the modem's own network): it has
    # to be behind the NAT of the operator.
    def _exposed(self):
        if not self._no_ipv6():
            return f"IPv6 stays on over {self.hw.net}", DATA_RETRY
        address = self._pdp_address
        if address is None:
            return "the network did not tell the address of the modem", DATA_RETRY
        try:
            private = any(ipaddress.ip_address(address) in net for net in PRIVATE)
        except ValueError:
            private = False
        if not private:
            return f"the network gave the address {address}, reachable from the internet", EXPOSED_RETRY
        return None, 0

    def _nmcli(self, *args, timeout=60):
        try:
            return self.command(["nmcli", *args], timeout=timeout)
        except FileNotFoundError:
            return 127, "", "no NetworkManager"

    def _dial(self):
        if not self._firewall():
            self._shutdown("no firewall")
            with self._lock:
                self._message = "no firewall for the mobile interface"
            self._retry_at = self._clock() + 60.0
            return
        try:
            with self._exclusive(), self._port() as at:
                self._read_address(at)
                if self._pdp_address is None:
                    for text in self.hw.dial:
                        at.command(text, 150.0)
                    self._read_address(at)
        except (AtTimeout, AtError, Refused) as error:
            self._message = f"no data connection: {error}"
            self.log.line(f"dial failed: {error}")
            return
        if self._pdp_address is None:
            self._no_address(self._no_address_wait)
            self._no_address_wait = min(NO_ADDRESS_RETRY_MAX, self._no_address_wait * 2)
            return
        self._no_address_wait = DATA_RETRY
        directory = self.paths.nm_connections
        if not os.path.isdir(directory):
            self._message = "NetworkManager keeps no profiles on this mower"
            return
        path = os.path.join(directory, CONNECTION + ".nmconnection")
        files.write_new(path, connection_profile(self.hw.net), 0o600)
        self._nmcli("connection", "load", path)
        code, _, err = self._nmcli("--wait", "45", "connection", "up", "id", CONNECTION, timeout=60)
        if code != 0:
            self._message = f"no address over {self.hw.net}: {err or code}"
            self.log.line(f"nmcli up failed: {err or code}")
            return
        if self._refused_exposed():
            return
        with self._lock:
            self._data, self._message = True, None
        self._alive_rx, self._next_alive = None, 0.0
        self._base_usage()
        self._check_route()
        self.log.line("data up")

    # The context came up without an address: hung up in the modem, NetworkManager is not asked.
    def _no_address(self, wait):
        self.log.line(f"data off: the network did not tell the address of the modem, next try in {wait:.0f} s")
        self._hangup()
        with self._lock:
            self._pdp_address = None
            self._message = "no data: the network did not tell the address of the modem"
        self._next_data = self._clock() + wait

    def _hangup(self):
        with contextlib.suppress(Refused, AtTimeout, AtError):
            if os.path.exists(self.port_path):
                with self._exclusive(), self._port() as at:
                    for text in self.hw.hangup:
                        with contextlib.suppress(AtError):
                            at.command(text, 40.0)

    def _undial(self):
        self._clear_route()
        with self._lock:
            self._pdp_address = None
        if os.path.exists(os.path.join(self.paths.nm_connections, CONNECTION + ".nmconnection")):
            self._nmcli("connection", "down", "id", CONNECTION, timeout=30)
        self._hangup()
        with self._lock:
            self._data = False

    # ---- data used -------------------------------------------------------------------------------------------

    def _usage_path(self):
        return os.path.join(self.dir, "usage.json")

    def _load_usage(self):
        saved = files.read_json(self._usage_path()) or {}

        def number(key):
            value = saved.get(key)
            return value if isinstance(value, int) and not isinstance(value, bool) and value >= 0 else None

        month = saved.get("month") if isinstance(saved.get("month"), str) else self._month()
        warned = saved.get("warned") if isinstance(saved.get("warned"), list) else []
        return {"month": month, "rx": number("rx") or 0, "tx": number("tx") or 0, "last_rx": number("last_rx"),
                "last_tx": number("last_tx"), "warned": [level for level in LIMIT_LEVELS if level in warned]}

    def _month(self):
        return time.strftime("%Y-%m", time.localtime(self._wall()))

    # A new month starts the count at 0, with data on or off (under the lock).
    def _roll_month(self):
        u, month = self._usage, self._month()
        if u["month"] != month:
            u["month"], u["rx"], u["tx"], u["warned"] = month, 0, 0, []
            os.makedirs(self.dir, 0o700, exist_ok=True)
            files.write_json(self._usage_path(), u)

    def _counters(self):
        base = os.path.join(self.paths.prefix, "sys/class/net", self.hw.net, "statistics")
        try:
            return (int(files.read_text(os.path.join(base, "rx_bytes"), 64)), int(files.read_text(
                os.path.join(base, "tx_bytes"), 64)))
        except (TypeError, ValueError):
            return None

    # The counters of the interface start at 0 when it appears: a new interface counts from its first reading.
    def _base_usage(self):
        counters = self._counters()
        with self._lock:
            self._usage["last_rx"], self._usage["last_tx"] = counters if counters else (None, None)

    def _count_usage(self):
        counters = self._counters()
        if counters is None:
            return
        with self._lock:
            u = self._usage
            self._roll_month()
            for key, now in (("rx", counters[0]), ("tx", counters[1])):
                last = u[f"last_{key}"]
                delta = now - last if last is not None and now >= last else now
                u[key] += delta
                u[f"last_{key}"] = now
            if self._clock() - self._usage_saved >= 60:
                self._usage_saved = self._clock()
                os.makedirs(self.dir, 0o700, exist_ok=True)
                files.write_json(self._usage_path(), u)

    def _restless(self):
        for path in glob.glob(os.path.join(self.paths.prefix, "sys/bus/usb/devices/*/idProduct")):
            vendor = files.read_text(os.path.join(os.path.dirname(path), "idVendor"), 16) or ""
            if (vendor.strip(), (files.read_text(path, 16) or "").strip()) == RESTLESS:
                return True
        return False

    # Asks the network only when nothing else came in since the last look.
    def _stay_alive(self):
        seen = self._counters()
        if seen is None or not self._restless():
            return
        if self._alive_rx in (None, seen[0]):
            code, out, _ = self._nmcli("-g", "IP4.DNS", "device", "show", self.hw.net, timeout=15)
            server = next((one for one in re.split(r"[\s|]+", out) if ADDRESS.fullmatch(one)), None)
            if code == 0 and server:
                self.ask(self.hw.net, server)
                seen = self._counters() or seen
        self._alive_rx = seen[0]

    # CELLULAR_LIMIT once a month per level reached; a level the data fall below again (a higher limit) is armed again.
    def _check_limit(self):
        reached = []
        with self._lock:
            u, limit = self._usage, self._limit_mb
            used = u["rx"] + u["tx"]
            changed = False
            for level in LIMIT_LEVELS:
                over = limit is not None and used * 100 >= limit * 1_000_000 * level
                if over and level not in u["warned"]:
                    u["warned"].append(level)
                    reached.append(level)
                    changed = True
                elif not over and level in u["warned"]:
                    u["warned"].remove(level)
                    changed = True
            if changed:
                os.makedirs(self.dir, 0o700, exist_ok=True)
                files.write_json(self._usage_path(), u)
            month = u["month"]
        for level in reached:
            self.log.line(f"data limit: {level} % reached")
            with contextlib.suppress(Exception):
                self.on_limit(level, month, used // 1_000_000, limit)

    # ---- jobs ------------------------------------------------------------------------------------------------

    def _do(self, kind, args):
        try:
            getattr(self, f"_job_{kind}")(**args)
        except Refused as why:
            self._finish(kind, "failed", str(why), why.reason)
        except Exception as error:  # noqa: BLE001 - the status tells, the service goes on
            self._finish(kind, "failed", type(error).__name__, "FAILED")
        finally:
            args.clear()

    # reason: a name of UPDATE_REFUSED when the job failed, else None.
    def _finish(self, kind, state, message=None, reason=None):
        message = self.log.clean(message) if message else None
        if kind not in ("sms", "apn", "roaming", "esim_list"):
            with self._lock:
                self._op = {"op": kind, "state": state, "message": message, "reason": reason,
                            "t": int(self._wall())}
        self.log.line(f"{kind}: {state}" + (f": {message}" if message else ""))

    @contextlib.contextmanager
    def _modem(self, despite_fault=False):
        """The modem is on while the job runs (and stays on when the mode wants it). despite_fault: also during the
        wait of a fault of starts and restarts (not of the protection), one start; with a network that fault ends."""
        started = not self._powered
        trying = despite_fault and self._fault is not None and self._fault_retry_at is not None
        if started:
            if self._fault and not trying:
                raise Refused("MODEM_FAILED", "the modem is in a fault state; set the mode again to try anew")
            self._keep = True
            self._bring_up()
        if trying and self._powered and self._registered:
            self.log.line("fault: ended, the modem found a network")
            with self._lock:
                self._clear_fault()
        if not self._powered or self._fault:
            self._keep = False
            raise Refused("MODEM_FAILED", self._message or "the modem does not start")
        try:
            yield
        finally:
            self._keep = False
            if started and self._powered and not self._wanted():
                self._shutdown("job done")

    # Under self._lock. A fault of starts and restarts, tried anew after the current wait, which then doubles.
    def _set_fault(self, text):
        self._fault = text
        self._fault_retry_at = self._clock() + self._fault_wait
        self.log.line(f"fault: next try in {self._fault_wait:.0f} s")
        self._fault_wait = min(FAULT_RETRY_MAX, self._fault_wait * 2)

    # Under self._lock. Tried anew: the budget of starts begins anew; by_owner (the owner, or a network found by an
    # SMS during the wait) also the wait of the next fault.
    def _clear_fault(self, by_owner=True):
        if by_owner:
            self._fault_wait = FAULT_RETRY
        if self._fault:
            self._fault, self._fails, self._restarts, self._retry_at = None, 0, [], 0.0
            self._fault_retry_at = None
            return True
        return False

    def _job_restart(self):
        with self._lock:
            cleared = self._clear_fault()
        if cleared:
            # The modem is off after a fault; the loop starts it again when the mode wants it.
            self._finish("restart", "done", "fault cleared")
            return
        self._may_cut()
        if len(self._recent()) >= RESTARTS_PER_HOUR:
            raise Refused("BUSY", f"the modem was restarted {RESTARTS_PER_HOUR} times within an hour")
        if self._powered:
            self._restart_modem("asked for")
        self._finish("restart", "done")

    # The new APN goes into the modem when the data connection is dialed again, which waits while a mowing job runs
    # (the modem may refuse a change of an active context).
    def _job_apn(self):
        self._redial = self._powered
        self._finish("apn", "done")

    def _job_roaming(self):
        if self._powered:
            with self._exclusive(), self._port() as at:
                self._set_roaming(at)
        self._finish("roaming", "done")

    def _may_cut(self):
        if not self.may_change():
            raise Refused("NOT_AT_REST", "the mower is not at rest; the connection is not changed now")

    def _job_sms(self, number, text, kind, done):
        try:
            self._send_sms(number, text, kind)
        except Refused as why:
            done(False, self._firewall_reason or why.reason, why.fields.get("detail"))
            raise
        except Exception:
            done(False, "MODEM_FAILED")
            raise
        done(True)

    # An SMS of an alarm may start the modem also during the wait of a fault.
    def _send_sms(self, number, text, kind):
        with self._modem(despite_fault=True):
            if not self._registered and not self._wait_registered(REGISTER_WAIT):
                raise Refused("SMS_NO_NETWORK", "no network for an SMS")
            last = None
            for attempt in range(3):
                try:
                    with self._exclusive(), self._port() as at:
                        at.command("AT+CMGF=1", 3.0)
                        at.command('AT+CSCS="IRA"', 3.0)
                        at.send_text(f'AT+CMGS="{number}"', text, label="AT+CMGS")
                    self.log.line(f"sms {kind} to {modem.tail(number)}: sent ({len(text)} characters)")
                    return
                except (AtTimeout, AtError, Refused) as error:
                    last = error
                    self.log.line(f"sms {kind} to {modem.tail(number)}: try {attempt + 1} failed")
                    if attempt < 2:
                        self._sleep(20.0)
            rejected = isinstance(last, AtError)
            raise Refused("SMS_REJECTED" if rejected else "MODEM_FAILED", f"the SMS did not go out: {last}",
                          detail=last.answer[:80] if rejected else None)

    # ---- lpac ------------------------------------------------------------------------------------------------

    # lpac of the running OS where its bundle brings one (root's, as the host unpacked it), else the one of the base.
    def _lpac_dir(self):
        bundled = os.path.join(self.paths.os.current, "lpac")
        return bundled if os.path.isfile(os.path.join(bundled, "bin", "lpac")) else self.paths.lpac

    def _lpac(self, *args, stdin=None, kind="list"):
        folder = self._lpac_dir()
        binary = os.path.join(folder, "bin", "lpac")
        # Its whole environment: no debug switch of the service's own may make it print what it sends.
        env = {"PATH": "/usr/sbin:/usr/bin:/sbin:/bin", "LPAC_APDU": "at_csim", "LPAC_APDU_AT_DEVICE": self.port_path,
               "LD_LIBRARY_PATH": os.path.join(folder, "lib")}
        with self._exclusive():
            try:
                code, out, err = self.command([binary, *args], timeout=LPAC_TIMEOUT[kind], input=stdin, env=env)
            except FileNotFoundError:
                raise Refused("UNSUPPORTED", "lpac is not on this mower") from None
        payload = None
        for line in out.splitlines():
            try:
                row = json.loads(line)
            except ValueError:
                continue
            if isinstance(row, dict) and row.get("type") == "lpa" and isinstance(row.get("payload"), dict):
                payload = row["payload"]
        if payload is None:
            raise Refused("ESIM_FAILED", self.log.clean(err or f"lpac ended with {code}"))
        if payload.get("code") != 0:
            detail = payload.get("data")
            raise Refused("ESIM_FAILED", self.log.clean(f"{payload.get('message')}: {detail}" if detail
                                                         else payload.get("message")))
        return payload.get("data")

    def _read_profiles(self):
        data = self._lpac("profile", "list", kind="list")
        profiles = [profile_view(item) for item in data or [] if isinstance(item, dict)]
        with self._lock:
            self._profiles = profiles
        return profiles

    # Sends the notifications of these profiles to their server and removes them. Those of other profiles stay on the
    # chip: a switch would else tell the server of the profile switched off (the maker's) as well.
    # The change on the chip is done already: a failure only returns a note, and the next change sends them as well.
    def _notifications(self, iccids):
        iccids = set(iccids) | self._unsent
        try:
            data = self._lpac("notification", "list", kind="notification") or []
            for item in data:
                number = item.get("seqNumber") if isinstance(item, dict) else None
                if isinstance(number, int) and item.get("iccid") in iccids:
                    self._lpac("notification", "process", "-r", str(number), kind="notification")
                    self.log.line(f"esim: notification {number} sent")
        except Refused as why:
            self._unsent = iccids
            self.log.line(f"esim: notifications not sent: {why}")
            return "the operator was not told yet; that is tried again with the next change of a profile"
        self._unsent = set()
        return None

    def _profile(self, iccid):
        profiles = self._read_profiles()
        found = next((p for p in profiles if p["iccid"] == iccid), None)
        if found is None:
            raise Refused("NOT_FOUND", "there is no such profile on the eSIM")
        return found

    def _job_esim_list(self):
        self._list_queued = False
        with self._modem():
            if self._eid is None:
                self._read_eid()
            self._read_profiles()

    def _read_eid(self):
        try:
            data = self._lpac("chip", "info", kind="list")
        except Refused as why:
            self.log.line(f"esim: no EID: {why}")
            return
        eid = data.get("eidValue") if isinstance(data, dict) else None
        if isinstance(eid, str) and EID.fullmatch(eid):
            with self._lock:
                self._eid = eid

    def _job_add(self, code, confirmation):
        with self.log.hiding(code, confirmation, *code.split("$")[1:3]):
            self._finish("add", "running")
            stdin = code + "\n" + (confirmation + "\n" if confirmation else "")
            args = ["profile", "download", "-a", "-"] + (["-c", "-"] if confirmation else [])
            with self._modem():
                before = {p["iccid"] for p in self._read_profiles()}
                try:
                    self._lpac(*args, stdin=stdin, kind="add")
                finally:
                    code = confirmation = stdin = None
                note = self._notifications({p["iccid"] for p in self._read_profiles()} - before)
        self._finish("add", "done", note)

    def _switch(self, kind, iccid):
        self._may_cut()
        self._finish(kind, "running")
        with self._modem():
            found = self._profile(iccid)
            if kind == "enable" and found["enabled"]:
                raise Refused("INVALID", "this profile is on already")
            if kind == "disable" and not found["enabled"]:
                raise Refused("INVALID", "this profile is off already")
            self._may_cut()
            self._lpac("profile", kind, iccid, kind=kind)
            self.log.line(f"esim: profile {kind}d ({found['iccid'][-4:]})")
            note = self._notifications({iccid})
            # The modem reads the SIM only when it starts; the APN of the old operator is not taken over.
            with self._lock:
                self._apn = ""
                self._save_config()
            # The profile is switched already: the restart that makes the modem read it does not wait for the mowing.
            self._restart_modem(f"profile {kind}d", counted=False)
            if self._powered:
                self._read_profiles()
        self._finish(kind, "done", note)

    def _job_enable(self, iccid):
        self._switch("enable", iccid)

    def _job_disable(self, iccid):
        self._switch("disable", iccid)

    def _job_delete(self, iccid):
        self._may_cut()
        self._finish("delete", "running")
        with self._modem():
            found = self._profile(iccid)
            if found["class"] == "provisioning":
                raise Refused("PROTECTED", "the profile of the maker stays on the eSIM")
            if found["enabled"]:
                raise Refused("INVALID", "an enabled profile cannot be deleted; switch it off first")
            self._may_cut()
            self._lpac("profile", "delete", iccid, kind="delete")
            note = self._notifications({iccid})
            self._read_profiles()
        self._finish("delete", "done", note)

    def _job_rename(self, iccid, name):
        self._finish("rename", "running")
        with self._modem():
            self._profile(iccid)
            self._lpac("profile", "nickname", iccid, *([name] if name else []), kind="rename")
            self._read_profiles()
        self._finish("rename", "done")
