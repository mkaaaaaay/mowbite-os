"""The WLAN of the mower over NetworkManager: host.wifi_scan lists what the mower sees, host.wifi_set tries a network
in the background and keeps it only once it connected and a request reached the host over it within REACH_WAIT (a
guest WLAN may connect and still cut the mower off); else the connection before comes back, also after a restart
meanwhile.

The key of a network goes only into the profile file of NetworkManager (root, 0600), never into an answer, the status,
a log line or the command line of a program.
"""
import glob
import os
import re
import threading
import time
import uuid

from mowbite_host import Refused, files
from mowbite_host.command import nmcli_fields

PREFIX = "mowbite-wifi-"
MAX_NETWORKS = 64
CONNECT_WAIT = 45
REACH_WAIT = 300.0
HEX_KEY = re.compile(r"[0-9A-Fa-f]{64}")


class Invalid(Exception):
    pass


def check_ssid(ssid):
    if not isinstance(ssid, str) or not 1 <= len(ssid.encode()) <= 32 or any(ord(c) < 0x20 for c in ssid):
        raise Invalid("ssid has to be a name of 1 to 32 bytes without control characters")
    return ssid


def link_up(paths):
    """Whether a WLAN interface of the kernel is up (associated): cheap enough to ask every few seconds."""
    for net in glob.glob(paths.prefix + "/sys/class/net/*"):
        state = files.read_text(os.path.join(net, "operstate")) or ""
        if os.path.isdir(os.path.join(net, "wireless")) and state.strip() == "up":
            return True
    return False


# None for an open network.
def check_key(key):
    if key is None:
        return None
    if not isinstance(key, str) or not (HEX_KEY.fullmatch(key) or (
            8 <= len(key) <= 63 and all(0x20 <= ord(c) <= 0x7e for c in key))):
        raise Invalid("password has to be 8 to 63 printable ASCII characters or 64 hex digits")
    return key


# A value of a key file of GLib: backslash and a leading blank escaped (control characters never get here).
def _keyfile_text(text):
    text = text.replace("\\", "\\\\")
    return "\\s" + text[1:] if text.startswith(" ") else text


# True when every entry of the scan for a network offers WPA3 and none WPA1 or WPA2 (SECURITY of nmcli: "WPA3",
# "WPA2 WPA3", ...). Such a network gets SAE with PMF required; any other keeps wpa-psk.
def only_wpa3(securities):
    kinds = [set(security.split()) for security in securities]
    return bool(kinds) and all("WPA3" in kind and not kind & {"WPA1", "WPA2"} for kind in kinds)


def profile(ssid, key, connection_id, hidden=False, sae=False):
    # The SSID as its bytes, which a key file of NetworkManager takes for any name.
    lines = ["[connection]", f"id={PREFIX}{connection_id[:8]}", f"uuid={connection_id}", "type=wifi",
             "autoconnect-priority=10", "", "[wifi]", "mode=infrastructure",
             "ssid=" + "".join(f"{byte};" for byte in ssid.encode())]
    lines += ["hidden=true", ""] if hidden else [""]
    if key is not None:
        lines += ["[wifi-security]"] + (["key-mgmt=sae", "pmf=3"] if sae else ["key-mgmt=wpa-psk"])
        lines += ["psk=" + _keyfile_text(key), ""]
    # The name servers of the router over IPv4 only, as in every profile of the image (make-image.sh).
    lines += ["[ipv4]", "method=auto", "", "[ipv6]", "method=auto", "ignore-auto-dns=true", ""]
    return "\n".join(lines)


# [] while a WLAN device is connected, else why not. run: command.run.
def problems(run):
    try:
        code, out, _ = run(["nmcli", "-t", "-f", "TYPE,STATE", "device"])
    except FileNotFoundError:
        return ["no NetworkManager"]
    if code == 0 and any(nmcli_fields(line)[:2] == ["wifi", "connected"] for line in out.splitlines()):
        return []
    return ["no WLAN connection"]


class Wifi:
    """run: command.run; status() is None until the first host.wifi_set of this start of the host or while none waits
    from before it."""

    def __init__(self, paths, run):
        self.paths, self.run = paths, run
        self._status = None
        self._worker = None
        self._lock = threading.Lock()
        # A network that connected and waits to be reached: {ssid, before, path, others, until}.
        self._pending = None
        self._reached = threading.Event()
        self._resume()

    # A change the host or the mower ended in: the network counts only once reached, from now on.
    def _resume(self):
        note = files.read_json(self.paths.wifi_change) or {}
        name, before, ssid = note.get("profile"), note.get("before"), note.get("ssid")
        if not (isinstance(name, str) and name.startswith(PREFIX) and "/" not in name and isinstance(before, str)
                and isinstance(ssid, str) and os.path.exists(os.path.join(self.paths.nm_connections, name))):
            files.remove(self.paths.wifi_change)
            return
        path = os.path.join(self.paths.nm_connections, name)
        self._pending = {"ssid": ssid, "before": before, "path": path,
                         "others": [p for p in self._own_profiles() if p != path],
                         "until": time.monotonic() + REACH_WAIT}
        self._set("connected", ssid)

    def status(self):
        with self._lock:
            return dict(self._status) if self._status else None

    def _set(self, state, ssid, reason=None, message=None):
        with self._lock:
            self._status = {"state": state, "ssid": ssid, "reason": reason, "message": message,
                            "t": int(time.time())}

    def _nmcli(self, *args, timeout=30):
        try:
            return self.run(["nmcli", *args], timeout=timeout)
        except FileNotFoundError:
            raise Refused("UNSUPPORTED", "NetworkManager is not on this mower") from None

    def _device(self):
        code, out, err = self._nmcli("-t", "-f", "DEVICE,TYPE", "device")
        if code != 0:
            raise Refused("WIFI_FAILED", f"nmcli: {err or code}")
        for line in out.splitlines():
            fields = nmcli_fields(line)
            if len(fields) >= 2 and fields[1] == "wifi":
                return fields[0]
        raise Refused("UNSUPPORTED", "the mower has no WLAN device")

    # Lines of IN-USE, SSID, SIGNAL, SECURITY; rescan "yes" or "auto" (only when the list is older than 30 s).
    def _list(self, rescan):
        fields = ("-t", "-f", "IN-USE,SSID,SIGNAL,SECURITY", "device", "wifi", "list")
        code, out, err = self._nmcli(*fields, "--rescan", rescan)
        if code != 0:
            # Right after a scan NetworkManager refuses a new one; its list is fresh then.
            code, out, err = self._nmcli(*fields, "--rescan", "no")
        if code != 0:
            raise Refused("WIFI_FAILED", f"the scan failed: {err or code}")
        return [(nmcli_fields(line) + ["", "", "", ""])[:4] for line in out.splitlines()]

    def scan(self):
        self._device()
        networks = {}
        for in_use, ssid, signal, security in self._list("yes"):
            if not ssid:
                continue
            seen = networks.get(ssid)
            signal = int(signal) if signal.isdigit() else 0
            if seen is None or signal > seen["signal"]:
                networks[ssid] = {"ssid": ssid, "signal": signal, "secure": security not in ("", "--"),
                                  "in_use": in_use.strip() == "*" or bool(seen and seen["in_use"])}
            elif in_use.strip() == "*":
                seen["in_use"] = True
        ordered = sorted(networks.values(), key=lambda n: (not n["in_use"], -n["signal"], n["ssid"]))
        return {"networks": ordered[:MAX_NETWORKS]}

    # From the thread of the broker client: a request came in, after a change over the new network.
    def reached(self):
        self._reached.set()

    # From the main loop: keeps a network that was reached, or after REACH_WAIT goes back to the one before.
    def look(self, now=None):
        pending = self._pending
        if pending is None or (self._worker is not None and self._worker.is_alive()):
            return
        if self._reached.is_set():
            self._pending = None
            files.remove(self.paths.wifi_change)
            self._drop(pending["others"])
            return
        if (time.monotonic() if now is None else now) >= pending["until"]:
            self._pending = None
            self._worker = threading.Thread(target=self._back, args=(pending,), daemon=True)
            self._worker.start()

    def changing(self):
        """A change runs or was not confirmed over the new network yet."""
        return self._pending is not None or (self._worker is not None and self._worker.is_alive())

    # Starts the change and answers at once: the caller may be on the network the mower leaves.
    def set(self, ssid, key, hidden=False):
        ssid, key = check_ssid(ssid), check_key(key)
        if not isinstance(hidden, bool):
            raise Invalid("hidden has to be true or false")
        if not os.path.isdir(self.paths.nm_connections):
            raise Refused("UNSUPPORTED", "NetworkManager keeps no profiles on this mower")
        self.look()
        if self.changing():
            raise Refused("BUSY", "a change of the WLAN runs")
        device = self._device()
        self._set("trying", ssid)
        self._worker = threading.Thread(target=self._change, args=(device, ssid, key, hidden), daemon=True)
        # Before the change begins, which may be through before the answer.
        answer = self.status()
        self._worker.start()
        return answer

    def join(self):
        if self._worker is not None:
            self._worker.join()

    # A failed scan keeps wpa-psk: the change goes on as before.
    def _only_wpa3(self, ssid):
        try:
            securities = [security for _, name, _, security in self._list("auto") if name == ssid]
        except Refused:
            return False
        if only_wpa3(securities):
            print(f"wifi: {ssid!r} offers only WPA3, the profile uses SAE", flush=True)
            return True
        return False

    def _active_on(self, device):
        code, out, _ = self._nmcli("-t", "-f", "UUID,DEVICE", "connection", "show", "--active")
        if code == 0:
            for line in out.splitlines():
                fields = nmcli_fields(line)
                if len(fields) >= 2 and fields[1] == device:
                    return fields[0]
        return None

    def _own_profiles(self):
        return sorted(glob.glob(os.path.join(self.paths.nm_connections, PREFIX + "*.nmconnection")))

    def _drop(self, paths):
        for path in paths:
            files.remove(path)
        self._nmcli("connection", "reload")

    def _back(self, pending):
        ssid = pending["ssid"]
        try:
            files.remove(pending["path"])
            files.remove(self.paths.wifi_change)
            self._nmcli("connection", "reload")
            again, _, _ = self._nmcli("--wait", str(CONNECT_WAIT), "connection", "up", "uuid", pending["before"],
                                      timeout=CONNECT_WAIT + 15)
            back = "the connection before is back" if again == 0 else "the connection before did not come back"
            self._set("failed", ssid, "WIFI_FAILED", f"nothing reached the mower over {ssid}; {back}")
        except Exception as error:  # noqa: BLE001 - the status tells, the host goes on
            self._set("failed", ssid, "INTERNAL", type(error).__name__)
        print(f"wifi: back from {ssid!r}: {self.status()['message']}", flush=True)

    def _change(self, device, ssid, key, hidden=False):
        try:
            self._try(device, ssid, key, hidden)
        except Refused as why:
            self._set("failed", ssid, why.reason, str(why))
        except Exception as error:  # noqa: BLE001 - the status tells, the host goes on
            self._set("failed", ssid, "INTERNAL", type(error).__name__)
        status = self.status()
        print(f"wifi: {status['state']} for {ssid!r}" + (f": {status['message']}" if status["message"] else ""),
              flush=True)

    def _try(self, device, ssid, key, hidden=False):
        before = self._active_on(device)
        connection_id = str(uuid.uuid4())
        path = os.path.join(self.paths.nm_connections, f"{PREFIX}{connection_id[:8]}.nmconnection")
        others = [p for p in self._own_profiles() if p != path]
        # SAE takes a password only, not the 64 hex digits of a key.
        sae = key is not None and not HEX_KEY.fullmatch(key) and not hidden and self._only_wpa3(ssid)
        if before is not None:
            # Before the profile, which NetworkManager takes by itself after a restart.
            os.makedirs(self.paths.var, exist_ok=True)
            files.write_json(self.paths.wifi_change,
                             {"ssid": ssid, "before": before, "profile": os.path.basename(path)})
        files.write_new(path, profile(ssid, key, connection_id, hidden, sae), 0o600)
        code, _, err = self._nmcli("connection", "load", path)
        if code == 0:
            code, _, err = self._nmcli("--wait", str(CONNECT_WAIT), "connection", "up", "uuid", connection_id,
                                       "ifname", device, timeout=CONNECT_WAIT + 15)
        if code == 0:
            if before is None:
                self._drop(others)
            else:
                # The profiles before stay until the new network has shown it reaches the mower.
                self._reached.clear()
                self._pending = {"ssid": ssid, "before": before, "path": path, "others": others,
                                 "until": time.monotonic() + REACH_WAIT}
            self._set("connected", ssid)
            return
        files.remove(path)
        files.remove(self.paths.wifi_change)
        self._nmcli("connection", "reload")
        back = ""
        if before is not None:
            again, _, _ = self._nmcli("--wait", str(CONNECT_WAIT), "connection", "up", "uuid", before,
                                      timeout=CONNECT_WAIT + 15)
            back = "; the connection before is back" if again == 0 else "; the connection before did not come back"
        raise Refused("WIFI_FAILED", f"no connection to {ssid}: {err or code}{back}")
