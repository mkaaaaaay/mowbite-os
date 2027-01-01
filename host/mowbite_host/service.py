"""The service mowbite-host: answers update.* and host.* on the broker of the OS, also while the OS is off, and keeps
mowbite/host/status and mowbite/update/status retained.

Only the methods of METHODS are answered, each request once: the bridge stays silent on the methods the host lists in
its status. A request with a response topic the bridge refuses (not rpc/response/<token>) is left to the bridge.
Requests from away (rpc/remote) come from the bridge, which knows what goes only at home, on
mowbite/host/remote/request.
Refusals are -32600 with data {reason, message}, wrong params -32602 with reason INVALID.
"""
import functools
import json
import os
import queue
import re
import threading
import time

from mowbite_host import (Refused, alerts, auth, cellular, command, files, gate, gesture, kernel, leaving,
                          login_default, ssh, trial, wifi)
from mowbite_host.auth import APP_BOX_HOST
from mowbite_host.kernel_update import REBOOT
from mowbite_host.login import AWAY
from mowbite_host.updater import BASE, KERNEL, NAMES

SCHEMA = 1
HOST_STATUS = "mowbite/host/status"
UPDATE_STATUS = "mowbite/update/status"
METHODS = ("firmware.get", "firmware.stop_test", "firmware.update", "host.confirm_start", "host.hardware",
           "host.kernel_probe", "host.reboot", "host.restart_os", "host.ssh", "host.usb_mode", "host.wifi_scan",
           "host.wifi_set", "update.abort", "update.check", "update.news", "update.rollback", "update.set_auto",
           "update.set_channel", "update.start", "update.start_all", "update.status")
# Only where the base cuts the power of the boards too (power_off_tool).
POWER_OFF_METHODS = ("host.power_off",)
# Only on a mower with a modem (modem.HARDWARE of its platform).
CELLULAR_METHODS = ("host.cellular_get", "host.cellular_restart", "host.cellular_set", "host.esim_add",
                    "host.esim_delete", "host.esim_disable", "host.esim_enable", "host.esim_list", "host.esim_rename")
# Only where the host has the broker of the mower, with its listener for away.
REMOTE_METHODS = ("host.remote_forget", "host.remote_get", "host.remote_login", "host.remote_set")
# Retained: the answer of host.remote_get, the way to the mower from away.
HOST_REMOTE = "mowbite/host/remote"
# The firmware of the boards (firmware_update.py), retained; only where the mower takes firmware over the app.
HOST_FIRMWARE = "mowbite/host/firmware"
CELLULAR_KEYS = ("mode", "apn", "limit_mb", "ntrip") + cellular.SWITCHES
# Retained for the camera: {"route": data over the modem now, "live_cellular": the owner allows the live picture there}.
HOST_CELLULAR = "mowbite/host/cellular"
# Where NTRIP binds its socket: {"interface": "usb0"} while the corrections go over the modem, else null.
HOST_ROUTE = "mowbite/host/route"
# From the OS, retained: {"receiving": bool} of the corrections over the way NTRIP takes now (mowbite_ntrip).
CORRECTIONS = "mowbite/host/corrections"
# From the OS: {number, kind, phase?, text, position?, owner?, id?}, one SMS of an alarm (notify of mowbite_net). What
# became of it is the event SMS, with that id.
SMS = "mowbite/host/sms"
# {"seconds": n}: the OS needs the modem that long, during an alarm.
NEED = "mowbite/host/modem"
# What the host listens to besides rpc/request on a mower with a modem.
CELLULAR_TOPICS = (CORRECTIONS, SMS, NEED)
OFFLINE = json.dumps({"schema": SCHEMA, "online": False})
TICK_EVERY = 5 * 60.0
CHECK_EVERY = 6 * 3600.0
# A bundle that waited for WLAN is asked for again this long after the way allows it at the earliest.
WIFI_WAIT_RETRY = 60.0
# How often the state of the OS is read from its files.
LOOK_EVERY = 2.0
# How often the trial period is held while the first installation runs; the tool lets it go after 30 min.
HOLD_EVERY = 60.0
# host.reboot, host.power_off, host.usb_mode and host.kernel_probe answer first and go down this much later.
REBOOT_AFTER = 2.0
# What starts something of its own: not while the mower leaves its station to go off.
NOT_WHILE_LEAVING = ("firmware.stop_test", "firmware.update", "host.hardware", "host.kernel_probe", "host.power_off",
                     "host.reboot", "host.restart_os", "host.usb_mode", "update.rollback", "update.start")
# What the app waits by: a restart takes as long as the one into a new kernel, also when it comes back by itself.
REBOOT_TIMES = ("expected_s", "guide_after_s", "battery_after_s")
POWER_OFF = ("systemctl", "--no-block", "poweroff")
LOADER_REBOOT = ("systemctl", "--no-block", "--reboot-argument=loader", "reboot")
# One start of the kernel on recovery: U-Boot sets the mode back to normal before the kernel starts, so any later
# start (a panic, the watchdog, power off and on) comes from boot, the vendor's kernel, again.
RECOVERY_REBOOT = ("systemctl", "--no-block", "--reboot-argument=recovery", "reboot")
RESPONSE_TOPIC = re.compile(r"rpc/response/[A-Za-z0-9._-]{1,64}")
# {request, response_topic} of a call from away, from the bridge.
REMOTE_CALL = "mowbite/host/remote/request"
REMOTE_RESPONSE = re.compile(r"rpc/remote/[A-Za-z0-9._-]{1,64}/response(?:/[A-Za-z0-9._-]{1,64})?")
MAX_CORRELATION = 1024
# Requests beyond this many waiting are dropped.
MAX_WAITING = 64
INVALID_REQUEST = -32600
INVALID_PARAMS = -32602
INTERNAL_ERROR = -32603


CHALLENGE = re.compile(r"[0-9a-f]{32,128}")


class Invalid(Exception):
    pass


def _text(params, key, required=True):
    value = params.get(key)
    if value is None and not required:
        return None
    if not isinstance(value, str) or not value:
        raise Invalid(f"{key} has to be a text")
    return value


def _flag(params, key):
    value = params.get(key, False)
    if not isinstance(value, bool):
        raise Invalid(f"{key} has to be true or false")
    return value


def _component(params):
    component = _text(params, "component")
    if component not in NAMES:
        raise Invalid(f"component is one of {', '.join(NAMES)}")
    return component


# reset_jobs was for a planner of its own: true is for no component any more.
def _no_reset_jobs(params):
    if params.get("reset_jobs", False) is not False:
        raise Invalid("reset_jobs is for a planner of its own, and the planner comes with MowBite OS")


class Host:
    """updater: updater.Updater; watch: os_state.OsWatch; carrier: what runs the OS; publish(topic, text, retain,
    correlation=None) sends when connected; run: command.run; cellular: cellular.Cellular of a mower with a modem;
    hotspot: hotspot.Hotspot of a mower that can repeat the home WLAN; remote: remote.Remote where the host has the broker
    of the mower."""

    def __init__(self, paths, updater, watch, carrier, publish, run=command.run, auth=None, cellular=None,
                 hotspot=None, remote=None, login_failed=False):
        self.paths, self.updater, self.watch, self.carrier, self.publish = paths, updater, watch, carrier, publish
        # The login on the broker (auth.Auth), None where the host has no broker of its own.
        self.auth = auth
        # Called once the broker took its configuration after a migration: the host starts again to connect anew.
        self.restart_self = lambda: None
        # With login_failed: prepares the login again when it is due (auth.Auth.prepare_again).
        self.login_again = lambda at_rest: False
        self.run_command = run
        self.wifi = wifi.Wifi(paths, run)
        self.gesture = gesture.Gesture(paths, run)
        self.ssh = ssh.Ssh(paths, run, on_change=updater.base_changed)
        # The login that comes on by itself, None where the host has no broker of its own.
        self.login_default = login_default.LoginDefault(
            paths, auth, self.ssh, updater, key=lambda: self.gesture.config is not None,
            key_there=self.gesture.key_there, os_state=lambda: (self._os or {}).get("state"), rest=self.login_rest,
            wifi_changes=self.wifi.changing, next_start=self._next_start) if auth else None
        # The mower has a broker of its own, but its login did not start: SSH does not come on then.
        self.login_failed = login_failed
        self.cellular = cellular
        self.sms_gate = alerts.SmsGate(cellular.sms_send) if cellular else None
        self.hotspot = hotspot
        self.remote = remote
        self._remote_text = self._firmware_text = None
        self.methods = (METHODS + (POWER_OFF_METHODS if os.access(paths.power_off_tool, os.X_OK) else ()) +
                        (CELLULAR_METHODS if cellular else ()) + (REMOTE_METHODS if remote else ()))
        self._setup_until = None
        self.requests = queue.Queue(maxsize=MAX_WAITING)
        self.rebooting = False
        # The last try of each that failed: {t, error}, None after a new one.
        self.reboot_failed = {"usb_mode": None, "kernel_probe": None, "reboot": None, "power_off": None}
        # {step, since} of host.power_off: leaving its station, then off; None without one.
        self.power_off = None
        self.leaving = leaving.Leaving(paths, updater, self._left, self._leave_failed)
        self._os = None
        self._shown = None
        self._update_text = None
        self._complaints = {}
        # Monotonic time of the last hold of the trial period, None when this host holds none.
        self._trial_held = None
        # None: the answer is update.status.
        self._methods = {
            "update.status": lambda p: None,
            "update.start": self._update_start,
            "update.start_all": self._update_start_all,
            "update.abort": lambda p: self.updater.abort(),
            "update.rollback": self._update_rollback,
            "update.check": lambda p: self.updater.check(fetch=True),
            "update.news": lambda p: self.updater.news(_text(p, "component")),
            "update.set_auto": self._set_auto,
            "update.set_channel": self._set_channel,
            "firmware.get": self._firmware_get,
            "firmware.update": self._firmware_update,
            "firmware.stop_test": self._firmware_stop_test,
            "host.restart_os": self._restart_os,
            "host.hardware": self._hardware,
            "host.confirm_start": self._confirm_start,
            "host.wifi_scan": lambda p: self.wifi.scan(),
            "host.wifi_set": lambda p: self.wifi.set(p.get("ssid"), p.get("password"), p.get("hidden", False)),
            "host.reboot": self._reboot_mower,
            "host.usb_mode": self._usb_mode,
            "host.kernel_probe": self._kernel_probe,
            "host.ssh": self._ssh,
            "host.hotspot_get": lambda p: self._hotspot().status(),
            "host.hotspot_set": lambda p: self._hotspot().set(p),
        }
        if remote:
            self._methods.update({
                "host.remote_get": lambda p: remote.status(),
                "host.remote_set": lambda p: self._shown_remote(remote.set(p)),
                "host.remote_login": lambda p: self._shown_remote(remote.login(p)),
                "host.remote_forget": lambda p: self._shown_remote(remote.forget(p)),
            })
        if cellular:
            self._methods.update({
                "host.cellular_get": lambda p: cellular.get(),
                "host.cellular_set": self._cellular_set,
                "host.cellular_restart": lambda p: cellular.restart(),
                "host.esim_list": lambda p: cellular.esim_list(_flag(p, "refresh")),
                "host.esim_add": lambda p: cellular.esim_add(p.get("code"), p.get("confirmation")),
                "host.esim_enable": lambda p: cellular.esim_enable(p.get("iccid")),
                "host.esim_disable": lambda p: cellular.esim_disable(p.get("iccid")),
                "host.esim_delete": lambda p: cellular.esim_delete(p.get("iccid")),
                "host.esim_rename": lambda p: cellular.esim_rename(p.get("iccid"), p.get("name")),
            })

    def host_status(self):
        return {"schema": SCHEMA, "online": True, "t": int(time.time()), "boot_id": gate.boot_id(self.paths),
                "reboot_times": {key: kernel.limits(self.paths)[key] for key in REBOOT_TIMES},
                "methods": list(self.methods), "os": self._os,
                "trial": trial.active(self.paths), "wifi": self.wifi.status(),
                "setup_wifi": {"until": self._setup_until} if self._setup_until else None,
                "setup_wifi_gesture": self.gesture.describe(), "ssh": self.ssh.status(),
                "hardware": self._drivers_on(), "repeater": self.hotspot.status() if self.hotspot else None,
                "power_off": self.power_off, "updates_open": self.updater.updates_open(),
                **{f"{name}_failed": failed for name, failed in self.reboot_failed.items()}, **self._kernel_shown()}

    # The kernel and what of the hardware came up under it, and the features it lacks; only on a Tron. The rules of the
    # checks name the drivers of the MowBite kernel: under that of the vendor they say nothing.
    def _kernel_shown(self):
        if not self._tron():
            return {"kernel": None, "kernel_checks": {}, "features_off": {}}
        shown = kernel.report(self.paths)
        return {"kernel": shown["kernel"],
                "kernel_checks": shown["checks"] if shown["kernel"]["kind"] == "mowbite" else {},
                "features_off": kernel.features_off(self.paths, shown["kernel"]["kind"])}

    # As run-os reads MOWBITE_HARDWARE: only false keeps the drivers off.
    def _drivers_on(self):
        return self.paths.env().get("MOWBITE_HARDWARE") != "false"

    # Sends mowbite/host/status when the OS, the trial period, the WLAN change, the setup WLAN, a failed restart into
    # the USB mode, SSH, the drivers, the repeater or updates_open changed.
    def look(self):
        self._os = self.watch.read()
        if self.gesture.take():
            self._on_gesture()
        if self.auth is not None:
            if self.gesture.take_single():
                self.auth.press()
            self.auth.look()
            if self.auth.migrate_due(self.login_rest() is None):
                print("login: the broker runs its configuration now, the host starts again", flush=True)
                self.restart_self()
            self._step("login default", self.login_default.look)
        elif self.login_failed and not self.updater.busy() and self.login_again(self.login_rest() is None):
            print("login: prepared now, the host starts again", flush=True)
            self.restart_self()
        self._setup_until = self.gesture.until()
        self._show()

    # Before the first look there is nothing to show.
    def _show(self):
        if self._os is None:
            return
        shown = (self._os, trial.active(self.paths), self.wifi.status(), self._setup_until,
                 tuple(self.reboot_failed.values()), self.power_off, self.ssh.status(), self._drivers_on(),
                 self._kernel_shown(), self.hotspot.status() if self.hotspot else None, self.updater.updates_open())
        if shown != self._shown:
            self._shown = shown
            self.publish(HOST_STATUS, json.dumps(self.host_status()), True)
        self._shown_remote()
        self._step("firmware state", lambda: self.firmware_changed(self.updater.firmware()))

    # The way from away as it is now to the topic when it changed; the page for signing in never goes there.
    def _shown_remote(self, answer=None):
        if self.remote is not None:
            text = json.dumps(self.remote.status())
            if text != self._remote_text:
                self._remote_text = text
                self.publish(HOST_REMOTE, text, True)
        return answer

    # None when the mower is at rest for the login (the OS off, or idle; an emergency does not count), else why not.
    def login_rest(self):
        if (self._os or {}).get("state") != "running":
            return None
        session = gate.session_of_this_boot(self.paths)
        if session is None or session.get("clean") is not False:
            return "MowBite OS is starting or stopping"
        if session.get("state") != "IDLE":
            return f"MowBite OS is {session.get('state')}"
        return None

    # The gesture of the buttons: the setup WLAN, with a tone whether it opened.
    def _on_gesture(self):
        why = self.gesture.refusal(self._os) or self.gesture.open()
        print(f"setup WLAN not opened: {why}" if why else "setup WLAN opened by the buttons", flush=True)
        self.gesture.tone(why is None)

    def update_changed(self, status):
        text = json.dumps(status)
        if text != self._update_text:
            self._update_text = text
            self.publish(UPDATE_STATUS, text, True)

    # state None: this mower takes none, a message kept from another time goes.
    def firmware_changed(self, state):
        text = "" if state is None else json.dumps(state)
        if text != self._firmware_text:
            self._firmware_text = text
            self.publish(HOST_FIRMWARE, text, True)

    # After every connect: both statuses again, the broker may have lost them.
    def connected(self):
        if self._os is None:
            self._os = self.watch.read()
        self.publish(HOST_STATUS, json.dumps(self.host_status()), True)
        if self.auth is not None:
            self.auth.connected_again()
        self._remote_text = self._firmware_text = None
        self._shown_remote()
        self._step("firmware state", lambda: self.firmware_changed(self.updater.firmware()))
        self.publish(UPDATE_STATUS, self._update_text or json.dumps(self.updater.status()), True)

    # From the thread of the broker client: requests for the host go to the queue of the main loop.
    def on_request(self, message):
        if message.retained:
            return
        if self.auth is not None:
            routed = self.auth.routed(message)
            if routed is not None:
                # A device with a login reaches the mower over the network it is on now as well; from away it may come
                # over the modem and tells nothing about the WLAN.
                if routed[2] != AWAY:
                    self.wifi.reached()
                try:
                    call = functools.partial(self.host_call, away=routed[2] == AWAY)
                    self.requests.put_nowait(lambda: self.auth.handle(*routed, call))
                except queue.Full:
                    pass
                return
        if message.topic == REMOTE_CALL:
            self._on_remote(message)
            return
        if message.topic != "rpc/request":
            return
        # Whoever sends a request reaches the mower, over the network it is on now.
        self.wifi.reached()
        try:
            request = json.loads(message.payload)
        except (ValueError, UnicodeDecodeError, RecursionError):
            return
        if not isinstance(request, dict) or request.get("method") not in self.methods:
            return
        to, correlation = "rpc/response", None
        if message.response_topic is not None:
            if not RESPONSE_TOPIC.fullmatch(message.response_topic):
                return
            if message.correlation is not None and len(message.correlation) > MAX_CORRELATION:
                return
            to, correlation = message.response_topic, message.correlation
        call_id = request.get("id")
        if call_id is None and to == "rpc/response":
            to = None
        try:
            self.requests.put_nowait((request, to, correlation, call_id))
        except queue.Full:
            pass

    def _on_remote(self, message):
        try:
            data = json.loads(message.payload)
        except (ValueError, UnicodeDecodeError, RecursionError):
            return
        request = data.get("request") if isinstance(data, dict) else None
        to = data.get("response_topic") if isinstance(data, dict) else None
        if not isinstance(request, dict) or request.get("method") not in self.methods \
                or not isinstance(to, str) or not REMOTE_RESPONSE.fullmatch(to):
            return
        if message.correlation is not None and len(message.correlation) > MAX_CORRELATION:
            return
        call_id = request.get("id")
        # Without an id only a topic of its own tells the client which call the answer belongs to.
        if call_id is None and to.endswith("/response"):
            to = None
        try:
            self.requests.put_nowait((request, to, message.correlation, call_id, True))
        except queue.Full:
            pass

    # Everything the broker delivers besides the topics of the login.
    def on_message(self, message):
        if message.topic not in CELLULAR_TOPICS:
            self.on_request(message)
            return
        if self.cellular is None:
            return
        try:
            data = json.loads(message.payload)
        except (ValueError, UnicodeDecodeError, RecursionError):
            return
        if not isinstance(data, dict):
            return
        if message.topic == CORRECTIONS and isinstance(data.get("receiving"), bool):
            self.cellular.corrections(data["receiving"])
        elif message.topic == NEED and not message.retained:
            seconds = data.get("seconds")
            if isinstance(seconds, (int, float)) and not isinstance(seconds, bool) and 0 <= seconds < float("inf"):
                self.cellular.need(seconds)
        elif message.topic == SMS and not message.retained:
            # Kept by the broker from earlier it would go out again at every connect.
            try:
                outcome = self.sms_gate.sms(data.get("number"), data.get("kind"), str(data.get("text", "")),
                                            data.get("position"), data.get("owner") is True, data.get("phase", ""),
                                            tell=self._sms_told(data))
            except (alerts.Invalid, Refused) as why:
                outcome = f"invalid: {why}"
            if outcome != "queued":
                print(f"SMS of kind {data.get('kind')} not sent: {outcome}", flush=True)

    # The event of the SMS of data for its result; without the number, which is personal.
    def _sms_told(self, data):
        def tell(result, reason, detail):
            event = {"type": "SMS", "kind": data["kind"], "result": result,
                     "severity": "info" if result == "sent" else "warning", "resume": "auto"}
            if isinstance(data.get("id"), str):
                event["sms_id"] = data["id"][:40]
            if reason:
                event["reason"] = reason
            if detail:
                event["detail"] = detail
            self.publish(auth.EVENT, json.dumps(event), False)
        return tell

    def handle(self, request, to, correlation, call_id, away=False):
        method = request["method"]
        params = request.get("params")
        # As the bridge: an empty list is JSON-RPC by position without arguments.
        if params is None or params == []:
            params = {}
        refusal = self.auth.refusal(method) if self.auth is not None else None
        try:
            if refusal is not None:
                reply = {"jsonrpc": "2.0", "id": call_id, "error": refusal}
            else:
                reply = {"jsonrpc": "2.0", "id": call_id, "result": self._call(method, params, away)}
        except (Invalid, wifi.Invalid, cellular.Invalid) as why:
            reply = self._error(call_id, INVALID_PARAMS, str(why), "INVALID")
        except Refused as why:
            code = INVALID_PARAMS if why.reason == "INVALID" else INVALID_REQUEST
            reply = self._error(call_id, code, str(why), why.reason, why.fields)
        except Exception as error:  # noqa: BLE001 - the caller gets an answer, the host goes on
            reply = self._error(call_id, INTERNAL_ERROR, f"{type(error).__name__}: {error}", "INTERNAL")
        if to is not None:
            self.publish(to, json.dumps(reply), False, correlation)

    # away: over the remote access.
    def _call(self, method, params, away=False):
        if not isinstance(params, dict):
            raise Invalid("params has to be an object")
        if self.rebooting:
            raise Refused("BUSY", "the mower restarts")
        if method in NOT_WHILE_LEAVING and self.leaving.busy():
            raise Refused("BUSY", "the mower leaves its station to go off")
        if method.startswith("update.") and isinstance(params.get("app_version"), str):
            self.updater.remember_app(params["app_version"])
        result = self._power_off(params, away) if method == "host.power_off" else self._methods[method](params)
        return self.updater.status() if result is None else result

    # A method of the host for the login: host.confirm_start in the anteroom, host.* in the box (inside: also those
    # that exist only there); a refusal as Refused.
    def host_call(self, method, params, inside=False, away=False):
        if method not in self.methods and not (inside and method in APP_BOX_HOST):
            raise Refused("INVALID", f'method "{method}" not found')
        try:
            return self._call(method, params, away)
        except (Invalid, wifi.Invalid, cellular.Invalid) as why:
            raise Refused("INVALID", str(why)) from None

    @staticmethod
    def _error(call_id, code, message, reason, fields=None):
        return {"jsonrpc": "2.0", "id": call_id,
                "error": {"code": code, "message": message,
                          "data": {"event": "UPDATE_REFUSED", "reason": reason, "message": message,
                                   **(fields or {})}}}

    # A bundle of the net waits for WLAN (wifi_wait) and the way allows it now.
    def _download_waits(self):
        if self.cellular is None or self.updater.net is None or self.updater.net.busy():
            return False
        last = self.updater.state["origin"].get("last") or {}
        return last.get("result") == "wifi_wait" and self.cellular.downloads_allowed()

    def _hotspot(self):
        if self.hotspot is None:
            raise Refused("UNSUPPORTED", "this mower cannot repeat the home WLAN")
        return self.hotspot

    def _cellular_set(self, params):
        unknown = set(params) - set(CELLULAR_KEYS)
        if unknown:
            raise Invalid(f"host.cellular_set takes {', '.join(CELLULAR_KEYS)}, not {', '.join(sorted(unknown))}")
        return self.cellular.set(**params)

    # The kernel and the base system only with confirm, which the other components do not look at.
    def _update_start(self, params):
        component, revision = _component(params), _text(params, "revision", required=False)
        _no_reset_jobs(params)
        confirm = _flag(params, "confirm")
        if component == KERNEL:
            self.updater.start_kernel(revision, confirm)
        elif component == BASE:
            self.updater.start_base(revision, confirm)
        else:
            self.updater.start(component, revision)

    def _update_start_all(self, params):
        _no_reset_jobs(params)
        self.updater.start_chain(_flag(params, "confirm"))

    def _update_rollback(self, params):
        component, revision = _component(params), _text(params, "revision", required=False)
        _no_reset_jobs(params)
        confirm = _flag(params, "confirm")
        if component == KERNEL:
            if revision is not None:
                raise Refused("INVALID", "the kernel goes back to the fixed one alone")
            self.updater.rollback_kernel(confirm)
        elif component == BASE:
            if revision is not None:
                raise Refused("INVALID", "the base system goes back to the one before alone")
            self.updater.rollback_base(confirm)
        else:
            self.updater.rollback(component, revision)

    def _firmware_get(self, params):
        state = self.updater.firmware()
        if state is None:
            raise Refused("UNSUPPORTED", "the boards of this mower take no firmware over the app")
        return state

    # Both answer at once, the rest comes in mowbite/host/firmware.
    def _firmware_update(self, params):
        self.updater.update_firmware(_text(params, "board"), _flag(params, "confirm"))
        return {}

    def _firmware_stop_test(self, params):
        self.updater.test_firmware()
        return {}

    def _set_auto(self, params):
        auto = self.updater.state["auto"]
        enabled = params.get("enabled", auto["enabled"])
        self.updater.set_auto(enabled, params.get("from", auto["from"]), params.get("to", auto["to"]))

    # Decision (N): stopped, down or halted always; a running OS only in IDLE without an emergency or restart hold;
    # never during an update.
    def _restart_os(self, params):
        self._may_restart()
        return self._restart()

    # The drivers of the platform on or off: MOWBITE_HARDWARE in os.conf, then the restart of host.restart_os. Without
    # drivers the OS shows the emergency of its missing inputs and nothing can move: switching them on ignores it.
    def _hardware(self, params):
        on = params.get("on")
        if not isinstance(on, bool):
            raise Invalid("on has to be true or false")
        self._may_restart(emergency_ok=on and not self._drivers_on())
        files.set_env(self.paths.env_files[-1], "MOWBITE_HARDWARE", "true" if on else "false")
        self.updater.base_changed()
        return self._restart()

    def _may_restart(self, emergency_ok=False):
        if self.updater.busy():
            raise Refused("HOLD", "an update runs")
        state = self.watch.read()["state"]
        if state not in ("stopped", "down", "halted"):
            if os.path.lexists(self.paths.restart_hold):
                raise Refused("EMERGENCY", "the restart hold stands: release it first")
            session = gate.session_of_this_boot(self.paths)
            why = gate.unrest(session)
            if why is not None and why.code == "EMERGENCY" and emergency_ok and session.get("state") == "IDLE":
                why = None
            if why is not None:
                raise Refused(why.code, why.why)
            if state != "running":
                raise Refused("BUSY", f"MowBite OS is {state}")

    def _restart(self):
        self.updater.refuse_blind_os()
        if not self.carrier.restart():
            raise Refused("INTERNAL", "the OS did not start")
        self.look()
        return self._os

    def _confirm_start(self, params):
        challenge = _text(params, "challenge", required=False)
        if challenge is not None and not CHALLENGE.fullmatch(challenge):
            raise Invalid("challenge has to be 32 to 128 hex digits")
        if challenge is not None and self._tron():
            kernel.wait_for_drivers(self.paths)
        result = trial.confirm(self.paths, self.run_command, self.watch.read(),
                               self.updater.state.get("first") is True, challenge)
        if self._tron():
            shown = kernel.report(self.paths)
            result.update(shown)
            signed = kernel.proof(self.paths, challenge, shown)
            if signed is not None:
                result["kernel_proof"] = signed
        self._installer_called()
        self.look()
        return result

    def _set_channel(self, params):
        self._installer_called()
        return self.updater.set_channel(_text(params, "channel"))

    def _installer_called(self):
        if self.login_default:
            self.login_default.installer_called()

    # The next start of the schedule: (whether the OS answered, unix s or None).
    def _next_start(self):
        answer = self.auth.rpc.answer("schedule.get") if self.auth.rpc else None
        result = (answer or {}).get("result")
        if not isinstance(result, dict) or "next_start" not in result:
            return False, None
        start = result["next_start"]
        return True, start if isinstance(start, (int, float)) else None

    # SSH of the owner on or off (ssh.py); host/status shows it at once.
    def _ssh(self, params):
        allowed = self.login_default.ssh_allowed() if self.login_default else not self.login_failed
        if params.get("enabled") is True and not allowed:
            raise Refused("LOGIN_OPEN", "SSH needs the login with a password")
        self.ssh.set(params)
        if self.login_default:
            self.login_default.ssh_set()
        result = self.ssh.status()
        self.look()
        return result

    def _tron(self):
        return kernel.is_tron(self.paths, self.updater.platform())

    # The whole mower anew, through the gate of host.usb_mode. The host gives the hold back once the OS runs again.
    def _reboot_mower(self, params):
        self.updater.refuse_restart()
        self._reboot_soon("reboot", REBOOT)
        return {"rebooting": True}

    # The whole mower off, its boards too: only its button switches it on again. Never on the station; with
    # leave_station it drives off that first (leaving.py).
    def _power_off(self, params, away):
        leave = _flag(params, "leave_station")
        self.updater.refuse_restart()
        if not leave or not self.updater.on_station():
            self._reboot_soon("power_off", POWER_OFF, off=True)
            self._power_off_at("off")
            return {"powering_off": True, "leaving": False}
        self.updater.give_way()
        self.updater.may_leave()
        answer = self.leaving.begin(away)
        self.reboot_failed["power_off"] = None
        self._power_off_at("leaving")
        self.leaving.follow()
        return {"powering_off": True, "leaving": True,
                **{key: answer[key] for key in ("announced_s",) if key in answer}}

    def _power_off_at(self, step):
        self.power_off = {"step": step, "since": int(time.time())}
        self._show()

    # From the thread of leaving.py: the mower stands in front of its station, held.
    def _left(self):
        self.rebooting = True
        self._power_off_at("off")
        time.sleep(REBOOT_AFTER)
        self._reboot("power_off", POWER_OFF)

    def _leave_failed(self, reason, text):
        print(f"power_off: {reason}: {text}", flush=True)
        self.reboot_failed["power_off"] = {"t": int(time.time()), "error": text, "reason": reason}
        self.power_off = None
        self._show()

    # Tron only: through the gate (hold_for_reboot), then a reboot into the loader mode of U-Boot, where the PC program
    # reaches the mower over USB. The answer goes out before the reboot.
    def _usb_mode(self, params):
        if not self._tron():
            raise Refused("UNSUPPORTED", "only a Tron has the USB mode")
        self._reboot_soon("usb_mode", LOADER_REBOOT)
        return {"rebooting": True}

    # Tron only: the one trial start of the kernel the installer wrote to recovery (kernel.check_probe), through the
    # gate like host.usb_mode; its report comes in host.confirm_start of that start.
    def _kernel_probe(self, params):
        if not self._tron():
            raise Refused("UNSUPPORTED", "only a Tron has a kernel on trial")
        self.updater.refuse_probe()
        kernel.check_probe(self.paths)
        self._reboot_soon("kernel_probe", RECOVERY_REBOOT)
        return {"rebooting": True}

    def _reboot_soon(self, name, reboot, off=False):
        self.updater.give_way()
        self.updater.hold_for_reboot(off)
        self.reboot_failed[name] = None
        self.rebooting = True
        timer = threading.Timer(REBOOT_AFTER, self._reboot, (name, reboot))
        timer.daemon = True
        timer.start()

    def _reboot(self, name, reboot):
        try:
            code, _, err = self.run_command(list(reboot))
        except OSError as error:
            code, err = 1, str(error)
        if code != 0:
            print(f"{name}: failed: {err or code}", flush=True)
            self.updater.release_hold()
            # The next look of the main loop sends it in mowbite/host/status.
            self.reboot_failed[name] = {"t": int(time.time()), "error": str(err or f"exit code {code}")}
            if name == "power_off":
                self.reboot_failed[name]["reason"] = None
                self.power_off = None
            self.rebooting = False

    # A step of the main loop that fails (a full or read-only disk) is logged once per text; the host goes on.
    def _step(self, name, call):
        try:
            call()
            self._complaints.pop(name, None)
        except Exception as error:  # noqa: BLE001
            text = f"{type(error).__name__}: {error}"
            if self._complaints.get(name) != text:
                self._complaints[name] = text
                print(f"{name}: {text}", flush=True)

    # The trial period stands still while the first installation runs; ended without a running OS, it runs again.
    def _hold_trial(self):
        if not trial.active(self.paths):
            self._trial_held = None
            return
        now = time.monotonic()
        if self.updater.state.get("first") is True:
            if self._trial_held is None or now - self._trial_held >= HOLD_EVERY:
                self._trial_held = now
                trial.hold(self.paths, self.run_command)
        elif self._trial_held is not None:
            self._trial_held = None
            if self.watch.read()["state"] != "running":
                trial.again(self.paths, self.run_command)

    def run(self, alive=lambda: None, stop=lambda: False):
        self.updater.on_change = self.update_changed
        self.updater.on_firmware = self.firmware_changed
        self.gesture.start()
        self.leaving.restore()
        next_tick = time.monotonic() + TICK_EVERY
        next_check = time.monotonic()
        next_look = 0.0
        next_wifi_wait = 0.0
        while not stop():
            alive()
            now = time.monotonic()
            if self.rebooting:
                next_check = next_tick = next_look = now + LOOK_EVERY
            if self.leaving.busy():
                next_check = next_tick = now + LOOK_EVERY
            if now >= next_check:
                next_check = now + CHECK_EVERY
                self._step("check", lambda: self.updater.check(fetch=True))
            if now >= next_tick:
                next_tick = now + TICK_EVERY
                self._step("tick", self.updater.tick)
            if now >= next_look:
                next_look = now + LOOK_EVERY
                self._step("look", self.look)
                self._step("recover", self.updater.recover_due)
                self._step("kernel", self.updater.kernel_due)
                self._step("base", self.updater.base_due)
                self._step("firmware", self.updater.firmware_due)
                if not self.rebooting and not self.leaving.busy():
                    self._step("chain", self.updater.chain_due)
                self._step("net", self.updater.poll)
                self._step("first", self.updater.first_install)
                self._step("trial", self._hold_trial)
                self._step("wifi", self.wifi.look)
                if self.updater.search_due():
                    self._step("check", lambda: self.updater.check(fetch=True))
                if now >= next_wifi_wait and self._download_waits():
                    next_wifi_wait = now + WIFI_WAIT_RETRY
                    self._step("check", lambda: self.updater.check(fetch=True))
            try:
                item = self.requests.get(timeout=max(0.05, min(next_look, next_tick) - time.monotonic()))
            except queue.Empty:
                continue
            if callable(item):
                self._step("auth", item)
            else:
                self.handle(*item)
