"""The mower from away: a tunnel of its own (Tailscale) into the network of the owner's account. Off unless the owner
switches it on and signs the mower in on the page host.remote_login names.

The programs tailscale and tailscaled come with the bundle of the OS. tailscaled runs in a unit of its own, started by
this service and bound to it (BindsTo): with the service it ends, and only a service that knows the rules starts it.
Its interface is mowbite0. The rules for it (nftables.py) are set and read back before it starts and at every later
look; without them it is stopped. From the tunnel a device reaches the app, the pictures and the listener of the broker
for away from home, nothing else; tailscaled gets no say over names, routes or rules of the mower, and opens no shell.

The state of the account (the key of the mower in it) lies in a folder only root reads. The page for signing in lets
whoever opens it take the mower into their network: it goes only into the answer of the call, never into a topic, a file
or the log.

One thread does the periodic work (run); set(), login() and forget() come from the main loop of the service.
"""
import http.client
import json
import os
import shutil
import socket
import threading
import time
from datetime import datetime

from mowbite_host import Refused, command, files, nftables

# The interface of the tunnel, and what a device reaches of the mower over it: the app and its pictures (mowbite-web,
# mowbite_camera: WebRTC, MJPEG and its UDP port) and the listener for away from home (auth.REMOTE_PORT).
INTERFACE = "mowbite0"
PORT = 9002
TCP = (80, PORT, 8889, 8890)
UDP = (8189,)
UNIT = "mowbite-remote.service"
NAME = "mowbite"
# The folder of the programs in the bundle of the OS.
PROGRAMS = "tailscale"
TICK_S = 15.0
# While it connects or waits for the owner on the page.
SOON_S = 3.0
# A unit that ended is started again after this long at the earliest.
START_AGAIN_S = 60.0
# Where the page for signing in lies; the app opens no other.
PAGES = "https://login.tailscale.com/"
# How long host.remote_login waits for the page.
PAGE_S = 20.0
# What the unit takes at most; measured 37 MB with nobody signed in.
MEMORY = "160M"
# Days before the end of the sign-in it is told (REMOTE_ACCESS_EXPIRES), each once.
TELL_DAYS = (14, 3)
# Within this time before its end the sign-in is renewed by host.remote_login. Until its owner is through with the page
# the account takes the mower for offline; one not used in this time brings the sign-in from before back.
RENEW_S = 30 * 86400
RENEW_WAIT_S = 600.0
STATES = {"Running": "on", "NeedsLogin": "needs_login", "NeedsMachineAuth": "needs_approval"}


class Unreached(Exception):
    """tailscaled gives no answer."""


class _Connection(http.client.HTTPConnection):
    def __init__(self, path, timeout):
        super().__init__("local-tailscaled.sock", timeout=timeout)
        self._path = path

    def connect(self):
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.settimeout(self.timeout)
        self.sock.connect(self._path)


def ask_status(path, timeout=3.0):
    """The state of tailscaled as "tailscale status --json" shows it, without the other devices."""
    connection = _Connection(path, timeout)
    try:
        connection.request("GET", "/localapi/v0/status?peers=false")
        answer = connection.getresponse()
        data = json.loads(answer.read(1 << 20))
    except (OSError, http.client.HTTPException, ValueError) as error:
        raise Unreached(type(error).__name__) from None
    finally:
        connection.close()
    if answer.status != 200 or not isinstance(data, dict):
        raise Unreached(f"answer {answer.status}")
    return data


def _unix(text):
    """Unix time of a time of tailscaled (RFC 3339), None without one."""
    try:
        when = datetime.fromisoformat(str(text).replace("Z", "+00:00"))
        return int(when.timestamp()) if when.year > 1 and when.tzinfo else None
    except (ValueError, OverflowError):
        return None


def _page(seen):
    """The page to sign in of what ask_status() gave, None without one of PAGES."""
    url = (seen or {}).get("AuthURL")
    return url if isinstance(url, str) and url.startswith(PAGES) else None


class Remote:
    """paths: Paths; table: nftables.Table of the service; ready(): the broker has the listener for away; event(dict):
    an event to send; ask: ask_status; clock, wall: tests give their own."""

    def __init__(self, paths, table, ready, event, run=command.run, ask=ask_status, clock=time.monotonic,
                 wall=time.time):
        self.paths, self.table, self.ready, self.event = paths, table, ready, event
        self.command, self.ask, self._clock, self._wall = run, ask, clock, wall
        self.config = os.path.join(paths.remote_dir, "config.json")
        self.state_dir = os.path.join(paths.remote_dir, "state")
        self.socket = os.path.join(paths.remote_run, "tailscaled.sock")
        self._lock = threading.RLock()
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._thread = None
        cfg = files.read_json(self.config)
        cfg = cfg if isinstance(cfg, dict) else {}
        self._enabled = cfg.get("enabled") is True
        # The device in the account that REMOTE_ACCESS_ON told of, and the last of TELL_DAYS told for the end of its
        # sign-in: [end, days].
        self._node = cfg.get("node") if isinstance(cfg.get("node"), str) else None
        told = cfg.get("told")
        self._told = told if isinstance(told, list) and [type(entry) for entry in told] == [int, int] else None
        self._shown = self._blank("held" if self._enabled else "off")
        self._started_at = None
        # The folder of the programs the running unit was started from.
        self._running = None
        self._stopped = False
        # A renewal that waits for its owner: (the last moment for the page, the end of the sign-in before it).
        self._renewal = None
        self._said = None

    # ---- what the service reads and sets ---------------------------------------------------------------------------

    @staticmethod
    def _blank(state, reason=None):
        return {"state": state, "reason": reason, "name": None, "address": None, "expires": None}

    def status(self):
        """mowbite/host/remote and the answer of host.remote_*. Without the lock, which a login or a unit that does not
        stop holds for long: _shown is only ever replaced as a whole."""
        missing = self._missing()
        shown = dict(self._shown)
        if missing and shown["state"] in ("off", "held"):
            shown["reason"] = missing[0]
        return {"available": missing is None, "enabled": self._enabled, **shown, "port": PORT}

    def set(self, params):
        """host.remote_set {enabled}: the sign-in stays when it is switched off."""
        if set(params) != {"enabled"} or not isinstance(params["enabled"], bool):
            raise Refused("INVALID", "host.remote_set takes enabled, true or false")
        if params["enabled"]:
            self._refuse_missing()
        with self._lock:
            self._enabled = params["enabled"]
            self._save()
            self._started_at = None
            self.tick()
        self._wake.set()
        return self.status()

    def login(self, params):
        """host.remote_login: switches it on and answers with the page (url) where the owner signs the mower in; url is
        null when it is signed in already and its end is not near."""
        if params:
            raise Refused("INVALID", "host.remote_login takes nothing")
        self._refuse_missing()
        with self._lock:
            if not self._enabled:
                self._enabled = True
                self._save()
            self._started_at = None
            self.tick()
            if self._shown["state"] == "held":
                raise Refused(self._shown["reason"] or "FAILED", "the tunnel does not run")
            until = self._clock() + PAGE_S
            asked = False
            while True:
                seen = self._look()
                state, expires = self._shown["state"], self._shown["expires"]
                renew = state == "on" and expires is not None and expires - self._wall() < RENEW_S
                if state in ("on", "needs_approval") and not renew:
                    return {**self.status(), "url": None}
                url = _page(seen)
                if url and (asked or self._renewal):
                    self._wake.set()
                    return {**self.status(), "url": url}
                if seen is not None and not asked:
                    asked = True
                    if renew:
                        self._renewal = (self._clock() + RENEW_WAIT_S, expires)
                    self._up(renew)
                    continue
                if self._clock() >= until:
                    raise Refused("NO_INTERNET", "no page to sign in came: does the mower reach the internet?")
                time.sleep(0.5)

    def forget(self, params):
        """host.remote_forget: signs the mower out, switches it off and deletes its key."""
        if params:
            raise Refused("INVALID", "host.remote_forget takes nothing")
        with self._lock:
            if self._unit_runs():
                # Without the internet the account keeps the device until its owner deletes it; the key goes anyway.
                self._tailscale("logout", timeout=10)
            self._enabled, self._node, self._told = False, None, None
            self._save()
            self.tick()
            shutil.rmtree(self.state_dir, ignore_errors=True)
        return self.status()

    def _save(self):
        os.makedirs(self.paths.remote_dir, mode=0o700, exist_ok=True)
        os.chmod(self.paths.remote_dir, 0o700)
        files.write_json(self.config, {"enabled": self._enabled, "node": self._node, "told": self._told})

    # ---- the thread ------------------------------------------------------------------------------------------------

    def start(self):
        self._thread = threading.Thread(target=self.run, name="remote", daemon=True)
        self._thread.start()

    # The unit ends with the service (BindsTo).
    def stop(self):
        self._stop.set()
        self._wake.set()
        if self._thread is not None:
            self._thread.join(2)

    def run(self):
        while not self._stop.is_set():
            with self._lock:
                try:
                    self.tick()
                except Exception as error:  # noqa: BLE001 - the service goes on; a tunnel nobody can judge ends
                    self._say(f"error {type(error).__name__}: {error}")
                    self._end("an error")
                    self._shown = self._blank("held", "FAILED")
                soon = self._shown["state"] in ("connecting", "needs_login", "needs_approval")
            self._wake.wait(SOON_S if soon else TICK_S)
            self._wake.clear()

    def _say(self, text):
        if text != self._said:
            self._said = text
            print(f"remote: {text}", flush=True)

    def _programs(self):
        """The folder of the programs of the OS installed now, None without them."""
        folder = os.path.join(os.path.realpath(self.paths.os.current), PROGRAMS)
        whole = all(os.access(os.path.join(folder, name), os.X_OK) for name in ("tailscale", "tailscaled"))
        return folder if whole else None

    def _missing(self):
        """What this mower lacks for a tunnel: (reason, text), None when it has all."""
        if not os.path.exists(self.paths.tun):
            return "NO_TUN", "the kernel of the mower has no tunnel"
        if self._programs() is None and self._running is None:
            return "NOT_IN_OS", "the installed MowBite OS does not bring the tunnel"
        return None

    def _refuse_missing(self):
        missing = self._missing()
        if missing:
            raise Refused(*missing)

    def tick(self):
        """One round: the tunnel stays or goes up when nothing speaks against it, else it goes or stays down."""
        if not self._enabled:
            self._end("switched off")
            self._shown = self._blank("off")
            return
        why = self._missing()
        if why is None and not self.ready():
            why = "NO_BROKER", "the broker has no listener for away yet"
        if why is None:
            try:
                self.table.hold(nftables.TUNNEL, nftables.tunnel(INTERFACE, TCP, UDP))
            except (nftables.Unavailable, OSError, ValueError) as error:
                why = "NO_FIREWALL", f"no rules for the tunnel: {error}"
        if why is not None:
            self._end(why[1])
            self._shown = self._blank("held", why[0])
            return
        if self._renewal and self._clock() >= self._renewal[0]:
            # Started anew it goes on with the sign-in from before.
            self._started_at = None
            self._end("the page of the renewal was not used")
        if not self._up_unit():
            self._shown = self._blank("held", "FAILED")
            return
        self._look()

    # The unit runs, from the programs of the OS installed now; one that ended is started again, not at every look.
    def _up_unit(self):
        folder = self._programs()
        runs = self._unit_runs()
        # An OS without the programs (an older one) leaves the running tunnel: nobody away is locked out.
        if runs and (folder is None or folder == self._running):
            return True
        now = self._clock()
        if runs:
            self._end("another version of the OS brings its own")
        elif self._started_at is not None and now - self._started_at < START_AGAIN_S:
            return False
        if folder is None:
            return False
        self._started_at = now
        self._stopped = False
        os.makedirs(self.state_dir, mode=0o700, exist_ok=True)
        code, err = self._run(self._unit_argv(folder))
        if code != 0:
            self._say(f"the unit does not start: {err or code}")
            return False
        self._running = folder
        self._say("started")
        return True

    def _unit_argv(self, folder):
        daemon = os.path.join(folder, "tailscaled")
        properties = (
            "Description=The tunnel of the mower for away from home", "BindsTo=mowbite-host.service",
            "After=mowbite-host.service",
            f"ExecStopPost={daemon} --cleanup --tun={INTERFACE}",
            # Less than the mower itself in every respect.
            f"MemoryMax={MEMORY}", "MemorySwapMax=0", "CPUWeight=20", "Nice=10", "OOMScoreAdjust=500", "TasksMax=64",
            # tailscaled writes the page for signing in to its log: nobody keeps that. _look() tells what is wrong.
            "StandardOutput=null", "StandardError=null",
            "CapabilityBoundingSet=CAP_NET_ADMIN CAP_NET_RAW", "NoNewPrivileges=yes", "ProtectSystem=strict",
            f"ReadWritePaths={self.state_dir}", "ProtectHome=yes", "PrivateTmp=yes", "DevicePolicy=closed",
            f"DeviceAllow={self.paths.tun} rw", "ProtectKernelModules=yes", "ProtectKernelLogs=yes",
            "ProtectControlGroups=yes", "RestrictSUIDSGID=yes", "LockPersonality=yes", "RestrictNamespaces=yes",
            "RestrictAddressFamilies=AF_UNIX AF_INET AF_INET6 AF_NETLINK",
            f"RuntimeDirectory={os.path.basename(self.paths.remote_run)}", "RuntimeDirectoryMode=0700", "UMask=0077")
        return ["systemd-run", "--quiet", "--collect", "--no-block", f"--unit={UNIT}",
                *(f"--property={entry}" for entry in properties),
                f"--setenv=TS_LOGS_DIR={self.state_dir}", "--setenv=GOMEMLIMIT=100MiB",
                daemon, f"--statedir={self.state_dir}", f"--socket={self.socket}", f"--tun={INTERFACE}", "--port=0",
                "--no-logs-no-support"]

    def _run(self, argv, timeout=15):
        try:
            code, _, err = self.command(argv, timeout=timeout)
        except OSError as error:
            return 127, type(error).__name__
        return code, err

    def _unit_runs(self):
        return self._run(["systemctl", "is-active", "--quiet", UNIT])[0] == 0

    # The unit is asked to stop once; a service that starts anew asks as well, a unit it did not start is not its own.
    def _end(self, text):
        if self._stopped:
            return
        if self._running is not None:
            self._say(f"stopped: {text}")
        code, err = self._run(["systemctl", "stop", UNIT], timeout=30)
        self._running = self._renewal = None
        # Exit code 5: no such unit.
        self._stopped = code in (0, 5)
        if not self._stopped:
            self._say(f"the unit does not stop: {err or code}")

    # tailscale of the OS with the socket of the unit. Its output may hold the page: it is not logged.
    def _tailscale(self, *args, timeout=15):
        folder = self._running or self._programs()
        if folder is None:
            return 127
        return self._run([os.path.join(folder, "tailscale"), f"--socket={self.socket}", *args], timeout=timeout)[0]

    # Every setting is named and the rest reset, so nothing an owner of the account or an older version set stays. It
    # ends with an error while nobody signed in: the page comes in the status.
    def _up(self, renew):
        self._tailscale("up", "--reset", "--netfilter-mode=off", "--accept-dns=false", "--accept-routes=false",
                        "--ssh=false", "--advertise-exit-node=false", "--advertise-routes=", "--shields-up=false",
                        f"--hostname={NAME}", "--timeout=2s", *(["--force-reauth"] if renew else []))

    def _look(self):
        """What tailscaled says now, into what is shown; None without an answer."""
        try:
            seen = self.ask(self.socket)
        except Unreached:
            self._shown = self._blank("connecting")
            return None
        own = seen.get("Self") if isinstance(seen.get("Self"), dict) else {}
        state = STATES.get(seen.get("BackendState"), "connecting")
        addresses = own.get("TailscaleIPs") if isinstance(own.get("TailscaleIPs"), list) else []
        signed_in = state in ("on", "connecting") and bool(addresses)
        expires = _unix(own.get("KeyExpiry")) if signed_in else None
        if state == "on" and own.get("Online") is not True:
            # A renewal has a page and waits for the owner, otherwise the way out is missing.
            state = "needs_login" if self._renewal and _page(seen) else "connecting"
        elif state == "on" and self._renewal and expires != self._renewal[1]:
            self._renewal = None
        # In its own words why it does not get on, without an address in it.
        self._say(": ".join([state, *(t for t in seen.get("Health") or [] if isinstance(t, str) and "://" not in t)]))
        self._shown = {**self._blank(state),
                       "name": (str(own.get("DNSName") or "").rstrip(".") or None) if signed_in else None,
                       "address": next((a for a in addresses if isinstance(a, str) and "." in a), None)
                       if signed_in else None,
                       "expires": expires}
        if state == "on":
            self._tell(own)
        return seen

    # A device that is new in an account, and an end of the sign-in that comes near: each told once, over restarts too.
    def _tell(self, own):
        node, expires = own.get("ID"), self._shown["expires"]
        changed = False
        if isinstance(node, str) and node and node != self._node:
            self._node, changed = node, True
            self.event({"type": "REMOTE_ACCESS_ON", "name": self._shown["name"] or NAME, "severity": "info",
                        "resume": "auto"})
        if expires is None or (self._told and self._told[0] != expires):
            changed = changed or self._told is not None
            self._told = None
        if expires is not None:
            left = (expires - self._wall()) / 86400
            due = [days for days in TELL_DAYS if left <= days]
            if due and (self._told is None or self._told[1] > min(due)):
                self._told, changed = [expires, min(due)], True
                self.event({"type": "REMOTE_ACCESS_EXPIRES", "until": expires, "days": max(0, int(left)),
                            "severity": "warning", "resume": "user"})
        if changed:
            try:
                self._save()
            except OSError as error:
                # Told once more after a restart then; no reason to end the tunnel.
                self._say(f"what was told is not kept: {type(error).__name__}")
