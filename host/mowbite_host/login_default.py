"""The login on from the start: a mower that is open arms its login once by itself, like auth.arm, and the owner sets
the password after a press at the mower. Turned off later it stays off. SSH goes with it: arming turns it off and locks
the password of root, and it only comes on while the login has a password.

It waits for a mower at rest without a job, a wait for going on or a start of the schedule soon, for an update, a first
start, a kernel and a change of the WLAN that are confirmed, and until the installer had time for its last calls, which
carry no login. A mower without a key for the press stays open, and its SSH as it is.

The note (paths.login_default) is a file of its own beside the list, so an older host does not lose it: {schema, done,
tried: unix s of the last try, why, kernel: unix s a kernel of the installer was first seen waiting, ssh_off: the owner
was not told yet that SSH went off}. A mower whose login has a password has it done. So has one whose note is there but
cannot be read: better open than on again after the owner turned it off.
"""
import json
import os
import time

from mowbite_host import files, gate, trial

SCHEMA = 1
LOOK_S = 60.0
AGAIN_S = 24 * 3600
# How long a trial start of the installer that never came keeps the login off.
KERNEL_S = 24 * 3600
# After the last call the installer makes without a login.
INSTALLER_S = 60.0
# No start of the schedule within this time, as system.hold wants it before an update (kHoldBeforeStartS).
BEFORE_START_S = 1800


class LoginDefault:
    """auth: auth.Auth; ssh: ssh.Ssh; updater: updater.Updater; key(): the platform names a key for the press;
    key_there(): its device is there now; os_state(): state of the OS; rest(): None at rest, else why not;
    wifi_changes(): a change of the WLAN is not confirmed; next_start(): (whether the OS answered, unix s or None)."""

    def __init__(self, paths, auth, ssh, updater, key, key_there, os_state, rest, wifi_changes, next_start,
                 clock=time.time, monotonic=time.monotonic):
        self.paths, self.auth, self.ssh, self.updater = paths, auth, ssh, updater
        self.key, self.key_there, self.os_state, self.rest = key, key_there, os_state, rest
        self.wifi_changes, self.next_start = wifi_changes, next_start
        self.clock, self.monotonic = clock, monotonic
        self._installer = monotonic()
        self._next = 0.0
        self._why = None
        # SSH was on when the login came on, and when it is turned off again after that failed.
        self._ssh_was_on = False
        self._off_at = 0.0
        self.note = self._read()
        self._show()

    def _read(self):
        if not os.path.lexists(self.paths.login_default):
            return None
        note = files.read_json(self.paths.login_default)
        if not isinstance(note, dict) or note.get("schema") != SCHEMA or not isinstance(note.get("done"), bool):
            print("login: the note of its first start cannot be read, it does not come on by itself", flush=True)
            return {"done": True}
        return note

    def _write(self, **changes):
        note = {**(self.note or {}), "schema": SCHEMA, **changes}
        os.makedirs(os.path.dirname(self.paths.login_default), mode=0o700, exist_ok=True)
        files.write_new(self.paths.login_default, json.dumps(note, sort_keys=True) + "\n", mode=0o600)
        self.note = note
        self._show()

    # What the owner is told: why the login has no password yet, and that SSH went off.
    def _show(self):
        note = self.note or {}
        self.auth.login.why = note.get("why")
        self.ssh.turned_off = "update" if note.get("ssh_off") is True else None

    # The installer talked to the mower, which only an open one answers.
    def installer_called(self):
        self._installer = self.monotonic()

    # Whether SSH may come on.
    def ssh_allowed(self):
        return self.auth.mode == "none" or not self.key() or self.auth.login.state == "set"

    # The owner turned SSH on or off, so they know.
    def ssh_set(self):
        if (self.note or {}).get("ssh_off"):
            self._write(ssh_off=False)

    def look(self):
        """From the main loop."""
        if self.auth.mode != "login" or self.auth.login.busy:
            return
        state = self.auth.login.state
        if self.note is None:
            self._write(done=state == "set", tried=None, why=None, kernel=None, ssh_off=False)
        if self.note["done"]:
            if state != "set" and self.key():
                self._ssh_off()
            if state != "unset" and self.note.get("why"):
                self._write(why=None)
        elif state == "set":
            # An older host set it up meanwhile.
            self._write(done=True, why=None)
        elif state == "unset":
            self._ssh_off(first=True)
        elif self.note.get("why"):
            # The last try failed; the owner may arm it now.
            self._write(why=None)
        elif self.monotonic() >= self._next:
            self._next = self.monotonic() + LOOK_S
            why = self._waits()
            if why != self._why:
                self._why = why
                print(f"login: not on yet: {why}" if why else "login: it comes on now", flush=True)
            if why is None:
                self._write(tried=int(self.clock()), why=self._reason())
                self.auth.arm()

    # setup on a mower whose OS and host are those of its first installation.
    def _reason(self):
        updated = any(os.path.lexists(place.previous) for place in (self.paths.os, self.paths.host))
        return "update" if updated else "setup"

    # first: the login was armed, by this or by the owner, and SSH from the time without one ends, also when the note
    # cannot be written. After a failure only every LOOK_S.
    def _ssh_off(self, first=False):
        if self.monotonic() < self._off_at:
            return
        self._off_at = self.monotonic() + LOOK_S
        self._ssh_was_on = self._ssh_was_on or bool((self.ssh.status() or {}).get("enabled"))
        try:
            if first:
                self._write(done=True, ssh_off=self._ssh_was_on)
        finally:
            self.ssh.turn_off(sure=first)
        self._off_at = 0.0

    # Why the login does not come on yet, None when it may.
    def _waits(self):
        tried = self.note.get("tried")
        if isinstance(tried, int) and abs(self.clock() - tried) < AGAIN_S:
            return "the last try failed, the next one comes a day after it"
        if not self.key():
            return "the mower has no key for the press"
        if not self.key_there():
            return "the key for the press is not there"
        login = self.auth.login
        if login.request or login.window:
            return "the owner is at it"
        if trial.active(self.paths) or self.updater.state.get("first") is True:
            return "the first start is not confirmed yet"
        if self.updater.busy() or gate.unfinished(self.paths) or os.path.lexists(self.paths.host.pending):
            return "an update runs"
        if self.updater.kernel_on_trial():
            return "a kernel runs on trial"
        if self.updater.base_on_trial():
            return "a base system runs on trial"
        if self.wifi_changes():
            return "a change of the WLAN is not confirmed yet"
        if self.monotonic() - self._installer < INSTALLER_S:
            return "the installer may still call"
        if self.os_state() != "running":
            return "MowBite OS does not run"
        why = self.rest() or self.auth.armable()
        if why:
            return why
        if gate.goes_on_later(self.paths) or gate.job_open(self.paths):
            return "a mowing job is open"
        if self._kernel_waits():
            return "a kernel of the installer waits for its trial start"
        answered, start = self.next_start()
        if not answered:
            return "the schedule did not answer"
        if start is not None and start - self.clock() <= BEFORE_START_S:
            return "the schedule starts soon"
        # The answer took a moment.
        return self.rest()

    def _kernel_waits(self):
        if not self.updater.installer_kernel_waits():
            return False
        since = self.note.get("kernel")
        if not isinstance(since, int) or since > self.clock():
            since = int(self.clock())
            self._write(kernel=since)
        return self.clock() - since < KERNEL_S
