"""The part of updater.Updater for the kernel of a Tron: offered beside the components as kernel of update.status,
installed only on update.start with confirm, never by itself.

boot keeps the fixed kernel, of the vendor or the installer; kernel-write puts the kernel of the app into recovery and
selects it with one start. The update: verifying (signature for mowbite-kernel, platform), unpacking (kernel-write
stage), waiting_gate (MowBite OS idles on its charging contacts and charges, no mowing job is open, the battery holds
battery_min, the hold is granted), switching (kernel-write recovery, then the restart), checking under the new kernel
until the host confirmed it or the mower is back on the fixed one. A rollback deselects and restarts through the same
gate; nothing is written for it.

From the switch until the result the update waits in kernel.json beside update.json: the host of every start takes it
up again, and MowBite OS stays held meanwhile (hold.json, written anew before each start of the OS by mowbite-update
recover and asked for again while the host checks), so no plan, job or blade starts before the result, nor after it
as long as a kernel runs that is neither the fixed one nor confirmed.

The kernel of the installer in its trial start (host.kernel_probe) is no update: the installer judges it and ends it
with a restart. The host only holds MowBite OS for as long as it runs, whatever becomes of the installer.

A kernel on trial is healthy once every check of the kernel is ok and MowBite OS answered healthy for the stable time
of a switch. Not healthy check_s after the start, the host notes UNHEALTHY and restarts the mower, and only then: the
kernel runs unconfirmed, selected or not, and this update waits for it. It never restarts the mower on the fixed
kernel, nor on a kernel confirmed before; such a one is confirmed again at each healthy start, and the starter counts
its starts down by itself when it never gets that far.
"""
import json
import os
import shutil
import threading
import time

from mowbite_host import Aborted, Refused, bundle, command, compat, files, gate, installer, kernel

KERNEL = bundle.KERNEL
NAME = "MowBite Kernel"
# The hold over the restarts: the longest MowBite OS keeps one. Asked for again once less than HOLD_LEFT is left, at
# most every HOLD_ASK_EVERY.
HOLD_SECONDS = 1800
HOLD_LEFT = 900
HOLD_ASK_EVERY = 10.0
# restart of the status goes out this long before the mower restarts.
RESTART_AFTER = 3.0
REBOOT = ("systemctl", "--no-block", "reboot")
# A restart the host asked for has this long to come; then it is asked for once more, and after that the update ends.
RESTART_GRACE = 90.0
# The host restarts the mower only while MowBite OS does not run or its hold stands at least this long (s).
HOLD_FOR_RESTART = 60
# How long a host that finds the fixed kernel waits for the starter to decide, and how often it asks.
START_WAIT = 120.0
START_EVERY = 5.0
# While a kernel on trial stays selected the host tries again to take it back: first after START_EVERY, then less
# often, up to this (s).
TRIAL_EVERY = 60.0
# A kernel-write that tells nothing at the start of the host is asked again this often (s), this many times.
LOOK_AGAIN = 60.0
LOOK_TRIES = 5
# A kernel confirmed before is confirmed again once healthy; not looked at any more after this uptime (s).
CONFIRM_UNTIL = 1800.0


class Failed(Exception):
    """The switch itself failed: nothing is selected and the mower does not restart."""

    def __init__(self, reason, text):
        super().__init__(text)
        self.reason = reason


class KernelUpdates:
    def _kernel_init(self):
        # command.run for kernel-write and the restart; (charge in %, charging) of the mower or None
        # (probe.Probe.power); an event of the host to send.
        self.run = command.run
        self.power = lambda: None
        self.on_event = lambda event: None
        self.writer = kernel.Writer(self.paths, lambda *args, **kwargs: self.run(*args, **kwargs))
        # The last answer of kernel-write, None on a mower that takes no kernel; whether it was asked yet.
        self._kernel_seen = None
        self._kernel_asked = False
        # The last answer kernel-write gave this process at all.
        self._kernel_told = None
        # The update that waits for its result over the restarts: {op install|rollback, release, from, boot, done,
        # again, ended}; boot: the boot of the switch, then of the last restart asked for; done once kernel-write
        # selected the kernel or dropped the selection; again: the boot the restart was asked for a second time in;
        # ended: the result is given and the kernel still runs on trial.
        self._kernel_waits = files.read_json(self.paths.kernel_pending)
        # restart of the status, and whether this process has asked for the restart.
        self._kernel_restart = None
        self._kernel_leaving = False
        self._kernel_left = 0.0
        self._kernel_again = 0.0
        self._kernel_pause = START_EVERY
        self._kernel_looked = False
        self._kernel_look_at = 0.0
        self._kernel_look_tries = 0
        self._kernel_born = time.monotonic()
        self._kernel_hold_asked = 0.0
        self._hold_back_at = 0.0
        self.state["kernel"] = {"installed_at": None, "crashes_since_install": 0, "crash_boot": None, "blocked": {},
                                "fallback": None, **(self.state.get("kernel") or {})}

    def _tron(self):
        return kernel.is_tron(self.paths, self.platform())

    # What kernel-write tells is there. Its status reads both kernel partitions, so it is asked once and then only
    # fresh: at update.check and the check every 6 h, before a start, a rollback or a probe, and while an update waits.
    def _kernel_look(self, fresh=False):
        if self._kernel_asked and not fresh:
            return self._kernel_seen
        seen = None
        if self._tron() and kernel.takes_updates(self.paths):
            try:
                seen = self.writer.call("status")
            except Refused as why:
                print(f"kernel: {why}", flush=True)
        self._kernel_seen, self._kernel_asked = seen, True
        if seen is not None:
            self._kernel_told = seen
        return seen

    # A step of kernel-write; its answer is what is there now.
    def _kernel_call(self, step, *args):
        self._kernel_seen = self._kernel_told = self.writer.call(step, *args)
        self._kernel_asked = True
        return self._kernel_seen

    # The same, for a step whose refusal changes nothing in what the host does next.
    def _kernel_try(self, step):
        try:
            return self._kernel_call(step)
        except Refused as why:
            print(f"kernel: {why}", flush=True)
            return None

    # What kernel-write told last when the app may offer kernels here: boot names a kernel to go back to. Else None.
    def _kernel_there(self):
        seen = self._kernel_look()
        return seen if seen is not None and seen.get("boot") else None

    # The build the kernel of a bundle has to be newer than, 0 with the one of the vendor alone; no bundle is on a
    # mower that takes none.
    def _kernel_serial(self):
        seen = self._kernel_there()
        if seen is None:
            return float("inf")
        return max(bundle.kernel_build(seen.get(slot)) or 0 for slot in ("running", "boot"))

    # kernel of update.status, None where no kernel comes over the app.
    def _kernel_shown(self):
        seen = self._kernel_there()
        if seen is None:
            return None
        entry = self.state["kernel"]
        limits = kernel.limits(self.paths)
        on_boot = kernel.slot(seen) == "boot"
        fallback = entry["fallback"]
        return {"id": KERNEL, "name": NAME, "running": self._info(seen.get("running"), {}),
                "available": self._available(KERNEL, self.platform()),
                "previous": None if on_boot else self._info(seen["boot"], {}),
                "previous_features_off": {} if on_boot else kernel.features_off(self.paths,
                                                                                kernel.kind_of(seen["boot"])),
                "installed_at": entry["installed_at"], "crashes_since_install": entry["crashes_since_install"],
                "auto": False, "kind": kernel.kernel(self.paths)["kind"], "slot": kernel.slot(seen),
                "vendor_exit": seen.get("vendor_exit") is True,
                "fallback": fallback and {key: fallback.get(key) for key in ("reason", "release", "t")},
                "times": {key: limits[key] for key in kernel.TIMES}, "restart": self._kernel_restart}

    # Whether the kernel that runs is the one of the installer in its trial start, by the mark of the starter.
    def _kernel_probe(self):
        mark = files.read_json(self.paths.kernel_probe_mark)
        running = kernel.kernel(self.paths)["release"]
        return bool(running) and isinstance(mark, dict) and mark.get("release") == running and self._tron()

    def kernel_on_trial(self):
        return self._kernel_trial_hold()

    # A kernel the installer wrote waits for its trial start.
    def installer_kernel_waits(self):
        return kernel.trial_open(self.paths, self._kernel_there() or {})

    # kernel_trial_hold of update.status: the hold stands for a kernel that is not confirmed. Not while
    # recovery is still written, nor on the way back to the fixed kernel, which is never on trial.
    def _kernel_trial_hold(self):
        waits = self._kernel_waits
        if self._kernel_probe():
            return True
        return (waits is not None and waits.get("op") == "install"
                and (waits.get("done") is True or kernel.kernel(self.paths)["release"] == waits.get("release")))

    def _kernel_note(self, record):
        with self._lock:
            self._kernel_waits = record
            if record is None:
                files.remove(self.paths.kernel_pending)
                if os.path.isdir(self.paths.var):
                    files.sync_dir(self.paths.var)
            else:
                os.makedirs(self.paths.var, mode=0o700, exist_ok=True)
                files.write_json(self.paths.kernel_pending, record)

    # update.start of the kernel: only with confirm, which the app sends from its dialog.
    def start_kernel(self, revision=None, confirm=False):
        with self._lock:
            seen = self._kernel_ready(confirm)
            if seen.get("running") not in (seen["boot"], kernel.selected(seen)):
                raise Refused("BUSY", f"the kernel {seen.get('running')} runs on trial: start the mower again first")
            self._refuse_open_switches(seen)
            candidate = self._pick(KERNEL, revision)
            self._run("update", lambda: self._install_kernel(candidate, seen.get("running")))

    # update.rollback of the kernel: back to the fixed kernel in boot.
    def rollback_kernel(self, confirm=False):
        with self._lock:
            seen = self._kernel_ready(confirm)
            if kernel.slot(seen) == "boot":
                raise Refused("NO_PREVIOUS", "the fixed kernel runs already")
            self._run("rollback", lambda: self._roll_back_kernel(seen["boot"], seen.get("running")))

    def _kernel_ready(self, confirm):
        self._kernel_look(fresh=True)
        seen = self._kernel_there()
        if seen is None:
            raise Refused("UNSUPPORTED", "this mower takes no kernel over the app")
        if self._kernel_probe():
            raise Refused("BUSY", "the kernel of the installer is on trial")
        self._refuse_firmware_hold()
        if confirm is not True:
            raise Refused("KERNEL_CONFIRM_NEEDED", "a change of the kernel restarts the mower: only with confirm")
        return seen

    # host.kernel_probe shares recovery with the kernel of the app: refused while one is selected or on its way.
    def refuse_probe(self):
        seen = self._kernel_look(fresh=True) or {}
        if self._kernel_waits is not None or seen.get("selection") is not None:
            raise Refused("BUSY", "a kernel of the app is selected or on its way")

    # Why the gate of an update that restarts the mower is closed before the hold, None when it is open: (reason, text)
    # or (reason, text, fields of the status).
    def _restart_closed(self, limit=None):
        state, _, started = self.carrier.show()
        if state not in ("active", "inactive", "failed"):
            return "BUSY", "MowBite OS is starting or stopping"
        if state != "active" or gate.off(self.paths, started) is not None:
            return "NO_HOLD", "MowBite OS does not run: it has to hold the mower over the restart"
        why = self._closed(True, True)
        if why is not None:
            return why
        if not self.connected():
            return "BUSY", "the broker of the OS is not connected: the health after the restart cannot be judged"
        power = self.power()
        if power is None:
            return "BUSY", "MowBite OS has not told the charge of the battery"
        return self._power_closed(power, kernel.limits(self.paths)["battery_min"] if limit is None else limit)

    @staticmethod
    def _power_closed(power, limit):
        percent, charging = power
        if not charging:
            return "NOT_CHARGING", "the mower does not charge"
        if percent < limit:
            return ("BATTERY_LOW", f"the battery has {percent:.0f} %, the update needs {limit} %",
                    {"battery_percentage": int(percent), "limit": limit})
        return None

    # Waits until the gate opens and MowBite OS granted its hold; Refused with the last reason when it stays closed.
    # closed: another judge of the gate; tell(reason, at, fields): where its reason goes, the status without one.
    def _wait_restart_gate(self, closed=None, tell=None):
        closed = closed or (lambda: self._restart_closed() or self._ask_hold(True))
        tell = tell or (lambda reason, at, fields: self._set_phase("waiting_gate", reason, at=at, **fields))
        deadline = time.monotonic() + self.gate_wait
        while True:
            self._check_abort()
            why = closed()
            if why is None:
                return
            fields = why[2] if len(why) > 2 and isinstance(why[2], dict) else {}
            at = why[2] if len(why) > 2 and not fields else None
            tell(why[0], at, fields)
            if time.monotonic() >= deadline:
                raise Refused(why[0], f"the gate stayed closed: {why[1]}", **fields)
            self._gate_pause()

    def _install_kernel(self, candidate, before):
        release = candidate["revision"]
        self._restart_steps(KERNEL, release, lambda: self._prepare_kernel(candidate),
                            lambda: self._switch_kernel("install", release, before), self._undo_kernel)

    def _roll_back_kernel(self, fixed, current):
        self._restart_steps(KERNEL, fixed, lambda: self._set_phase("waiting_gate", component=KERNEL, revision=fixed),
                            lambda: self._switch_kernel("rollback", fixed, current), self._undo_kernel)

    def _undo_kernel(self):
        self._kernel_note(None)
        self._kernel_try("cleanup")

    def _prepare_kernel(self, candidate):
        self._set_phase("verifying", component=KERNEL, revision=candidate["revision"])
        self._check_unfit(KERNEL, candidate)
        source = self.net if candidate.get("from") == "net" else self.inbox
        staged = source.stage(candidate, self._progress())
        bundle.check_platform(staged, self.platform())
        self._check_abort()
        self._set_phase("unpacking")
        try:
            self._kernel_call("stage", staged.path)
        except Refused as why:
            # Not offered again: what this Tron is does not change.
            if why.reason == "KERNEL_NOT_APPROVED":
                self._block(KERNEL, candidate["revision"], why.reason, "refused")
            raise
        self._set_phase("waiting_gate")

    # prepare, the gate (closed as for _wait_restart_gate), switch; every end but the restart gives the hold back and
    # leaves nothing staged (undo).
    def _restart_steps(self, component, revision, prepare, switch, undo, closed=None):
        leaving = False
        try:
            prepare()
            self._wait_restart_gate(closed)
            switch()
            leaving = True
        except Aborted:
            self._finish("aborted", None, "aborted before the switch", component, revision)
        except Refused as why:
            self._finish("refused", why.reason, str(why), component, revision, extra=why.fields)
        except Failed as why:
            self._finish("failed", why.reason, str(why), component, revision)
        except Exception as error:  # noqa: BLE001 - the result has to say it, the host goes on
            self._finish("failed", "INTERNAL", f"{type(error).__name__}: {error}", component, revision)
        finally:
            shutil.rmtree(self.inbox.install_stage(), ignore_errors=True)
            if not leaving:
                undo()
                self._release_hold()

    # The switch: the update is noted before anything is selected, so every later start of the host knows of it. The
    # hold with its owner shows that the OS that runs keeps it, whatever its files say.
    def _switch_kernel(self, op, release, before):
        if op == "install":
            self._check_unfit(KERNEL, {})
            if (files.read_json(self.paths.hold) or {}).get("owner") != compat.HOLD_OWNER:
                raise Refused("OS_TOO_OLD", "the hold of MowBite OS names no owner")
        with self._lock:
            # An abort accepted until here wins.
            self._check_abort()
            self._kernel_note({"op": op, "release": release, "from": before or "", "boot": self._boot()})
            self._phase_to("switching", component=KERNEL, revision=release)
        self._changed()
        # A note of an earlier fall back would speak for this update.
        kernel.forget_fallback(self.paths)
        try:
            try:
                self._kernel_call("recovery" if op == "install" else "deselect")
            except Refused as why:
                raise Failed("KERNEL_WRITE_FAILED", str(why)) from None
            self._kernel_note({**self._kernel_waits, "done": True})
            if not self._kernel_restart_now("recovery" if op == "install" else "boot"):
                raise Failed("INTERNAL", "the restart failed" if op == "install" else
                             "the restart failed: the fixed kernel starts at the next restart")
        except Exception:
            # Selected without a restart to follow, the kernel would start unwatched at the next one; kernel-write
            # may have selected it before it failed.
            if op == "install":
                self._kernel_try("deselect")
            raise

    # Tells restart, sees to the hold and restarts the mower; False when the restart failed or MowBite OS does not
    # hold the mower. Back to the fixed kernel a hold that lasts for the restart is not asked for again, and a note
    # that cannot be written keeps nothing from it.
    def _kernel_restart_now(self, slot):
        try:
            self._kernel_note({**self._kernel_waits, "boot": self._boot()})
        except OSError as error:
            if slot != "boot":
                raise
            print(f"kernel: {self.paths.kernel_pending}: {error}", flush=True)
        with self._lock:
            self._kernel_restart = {"at": int(time.time() + RESTART_AFTER), "slot": slot}
        self._changed()
        failed = self._restart_held(force=slot != "boot" or not self._held())
        if failed is None:
            self._kernel_left = time.monotonic()
            self._kernel_leaving = True
            return True
        print(f"kernel: the restart failed: {failed}", flush=True)
        with self._lock:
            self._kernel_restart = None
        return False

    # Restarts the mower RESTART_AFTER from now, only while MowBite OS holds it; None, or why it failed. force: the hold
    # is asked for anew; last: called just before, its answer keeps the mower from the restart.
    def _restart_held(self, force, last=lambda: None):
        self._keep_hold(force=force)
        time.sleep(RESTART_AFTER)
        why = last()
        if why is not None:
            return why
        if not self._held():
            return "MowBite OS does not hold the mower"
        try:
            code, _, err = self.run(list(REBOOT))
        except OSError as error:
            return str(error)
        return None if code == 0 else str(err or code)

    # From mowbite-update recover, before MowBite OS starts: a kernel or a base system on trial without an update is
    # taken up, and the OS starts held while an update waits. What fails here does not keep the recovery of the OS from
    # running.
    def kernel_at_boot(self):
        for step in (lambda: self._kernel_adopt(self._kernel_look()), self._base_adopt, self.kernel_hold_at_boot):
            try:
                step()
            except OSError as error:
                print(f"kernel: at boot: {error}", flush=True)

    # A kernel on trial that runs with no update waiting for it (a switch that could not take its selection back,
    # kernel-write by hand) is judged like the one of an update: MowBite OS held, then confirmed or restarted back.
    # Told by kernel-write (seen, None without an answer) or by the mark its starter left for the kernel that runs.
    def _kernel_adopt(self, seen):
        running = kernel.kernel(self.paths)["release"]
        if not self._tron() or not running or not kernel.unconfirmed(seen, running) or self._kernel_probe():
            return False
        if self._trial_over():
            return False
        selection = (seen or {}).get("selection")
        mark = files.read_json(self.paths.kernel_trial_mark)
        if not (isinstance(selection, dict) and selection.get("confirmed") is False
                and selection.get("release") == running or isinstance(mark, dict) and mark.get("release") == running):
            return False
        with self._lock:
            if self._working or self._kernel_waits is not None:
                return False
            self._kernel_note({"op": "install", "release": running, "from": (seen or {}).get("boot") or "",
                               "boot": "", "done": True})
        print(f"kernel: {running} runs on trial with no update that waits for it", flush=True)
        return True

    # hold.json for the OS that starts next, while the update of a kernel or a base system waits or the kernel of the
    # installer is on trial.
    def kernel_hold_at_boot(self):
        waits = self._kernel_waits or self._base_waits
        if waits is None and not self._kernel_probe() or not self._write_hold():
            return
        why = (f"the update to {waits.get('release') or waits.get('revision')} waits" if waits else
               "the kernel of the installer is on trial")
        print(f"kernel: MowBite OS starts held, {why}", flush=True)

    # Whether hold.json could be written: the driver goes by the file at once, MowBite OS from its next start on.
    def _write_hold(self):
        if not os.path.isdir(os.path.dirname(self.paths.hold)):
            return False
        now = int(time.time())
        hold = {"until": now + HOLD_SECONDS, "set_at": now, "owner": compat.HOLD_OWNER}
        files.write_new(self.paths.hold, json.dumps(hold) + "\n")
        return True

    # Under the kernel of the installer nothing may start, also where MowBite OS gives no new hold (a start of the
    # schedule is near), takes the one that stands away or does not answer: then the host writes it for the driver.
    def _hold_probe(self):
        self._keep_hold()
        if self._hold_left() < HOLD_LEFT and self._write_hold():
            print("hold: none from MowBite OS under the kernel of the installer, written for the driver", flush=True)

    # The hold stands as long as the update waits or the kernel of the installer is on trial: asked for again before
    # it runs out, written while no OS runs.
    def _keep_hold(self, force=False):
        self._holding = True
        now = time.monotonic()
        if not force and now - self._kernel_hold_asked < HOLD_ASK_EVERY:
            return
        if not force and self._hold_left() >= HOLD_LEFT:
            return
        self._kernel_hold_asked = now
        if self._os_answers():
            self.os_rpc.request_hold(HOLD_SECONDS)
        else:
            self.kernel_hold_at_boot()

    # A hold of the host that nothing here wants any more: its release was lost while MowBite OS started, or the host
    # started again. Asked again until the file is gone, else the mower stands for the rest of its time. Not under a
    # kernel nobody confirmed: its hold runs out by itself.
    def _give_back_left_hold(self):
        now = time.monotonic()
        if (self.busy() or self._holding or not self._kernel_looked or not self._base_looked
                or now < self._hold_back_at):
            return
        if (files.read_json(self.paths.hold) or {}).get("owner") != compat.HOLD_OWNER or not self.carrier.active():
            return
        seen = self._kernel_look()
        if seen is not None and kernel.unconfirmed(seen, kernel.kernel(self.paths)["release"]):
            return
        if self._base_on_trial():
            return
        self._hold_back_at = now + HOLD_ASK_EVERY
        if not self._os_answers():
            print("hold: left over from the host, removed: MowBite OS does not run its nodes", flush=True)
            files.remove(self.paths.hold)
            return
        print("hold: left over from the host, given back to MowBite OS", flush=True)
        self.os_rpc.release_hold()

    # Nothing moves over a restart: MowBite OS does not run, or its hold stands for a while yet.
    def _held(self):
        if not self.carrier.active():
            return True
        return self._hold_left() >= HOLD_FOR_RESTART

    # Seconds left in hold.json; 0 also for more than a hold can last: the clock was set back, and the OS counts on its
    # own one.
    def _hold_left(self):
        until = (files.read_json(self.paths.hold) or {}).get("until")
        left = until - time.time() if isinstance(until, int) else 0
        return left if 0 < left <= HOLD_SECONDS + HOLD_ASK_EVERY else 0

    def _boot(self):
        return (files.read_text(self.paths.boot_id) or "").strip()

    def _uptime(self):
        up = kernel.uptime(self.paths)
        return time.monotonic() - self._kernel_born if up is None else up

    # Whether the kernel that runs and MowBite OS on it came up: (True, line) once every check of the kernel is ok
    # and the OS answered healthy for the stable time of a switch without starting again, (False, why) once over()
    # says the time is up. hold: the kernel is on trial, so the hold of the update is kept meanwhile and the OS has to
    # be one that keeps it. needed: only these checks of the kernel count, all of them without it.
    def _healthy_since_restart(self, over, hold=False, needed=None):
        health = self.installer.health
        first_ok = entered = None
        misses = 0
        while True:
            if hold:
                self._keep_hold()
            state, _, started = self.carrier.show()
            checks = kernel.checks(self.paths)
            missing = [name for name, seen in checks.items() if seen != "ok" and (needed is None or name in needed)]
            if not checks and needed is None or missing:
                ok, line = False, f"of the kernel missing: {', '.join(missing) or 'the rules of its checks'}"
            elif hold and compat.reason(KERNEL, {}, self._running_meta()):
                ok, line = False, "MowBite OS is too old to hold the mower for a trial"
            elif state != "active" or started is None:
                ok, line = False, "MowBite OS does not run"
            else:
                ok, line = health.answers(started)
            now = time.monotonic()
            if ok and (first_ok is None or started == entered):
                misses = 0
                if first_ok is None:
                    first_ok, entered = now, started
                if now - first_ok >= health.stable:
                    settled, why = health.probe.settled()
                    if settled:
                        return True, line
                    first_ok, line = None, why
            elif first_ok is not None:
                # One answer that comes late is no verdict; a crash, a halt or a new start begins anew.
                misses += 1
                if ok is not None or misses >= installer.HEALTH_MISSES:
                    first_ok = None
            if over():
                return False, line
            time.sleep(health.every)

    # From the main loop: takes up the update that waits; else, once per start of the host, a fall back outside an
    # update is told and a kernel confirmed before is confirmed again; then the event that still waits goes out.
    def kernel_due(self):
        probe = self._kernel_probe()
        if probe:
            # Also while a component is updated: that may take longer than a hold lasts.
            self._hold_probe()
        # An update of the app that waits is judged under the fixed kernel, once the installer is done.
        if self._working or probe and self._kernel_waits is not None or self._base_waits is not None:
            return
        if self._kernel_leaving:
            # The hold stands until the mower goes down; a restart that does not come is taken up by _check_kernel.
            self._keep_hold()
            if time.monotonic() - self._kernel_left < RESTART_GRACE:
                return
            print("kernel: the restart did not come", flush=True)
            self._kernel_leaving = False
            with self._lock:
                self._kernel_restart = None
        if self._kernel_waits is not None:
            if time.monotonic() >= self._kernel_again:
                self._begin("kernel", self._check_kernel)
            else:
                self._keep_hold()
            return
        if not self._kernel_looked and time.monotonic() >= self._kernel_look_at:
            self._kernel_look_tries += 1
            asked = self._tron() and kernel.takes_updates(self.paths)
            if self._kernel_look(fresh=True) is None and asked and self._kernel_look_tries < LOOK_TRIES:
                self._kernel_look_at = time.monotonic() + LOOK_AGAIN
            else:
                self._kernel_looked = True
                self._kernel_at_start()
        self._kernel_tell()
        self._give_back_left_hold()

    def _kernel_at_start(self):
        if self._kernel_adopt(self._kernel_look()):
            # Asked for first: kernel_trial_hold tells a hold that stands.
            self._keep_hold()
            self._changed()
            return
        seen = self._kernel_there()
        if seen is None:
            return
        self._count_kernel_crash()
        selection, start = seen.get("selection"), seen.get("start")
        if selection is None and seen.get("state") is not None:
            self._drop_staged()
        if kernel.slot(seen) == "boot":
            decided = isinstance(start, dict) and start.get("decision") != "recovery"
            # A note of this start about another selection, or one told in this boot already, tells nothing new.
            stale = decided and (kernel.selected(seen) not in (None, start.get("selected"))
                                 or (self.state["kernel"]["fallback"] or {}).get("boot") == self._boot())
            if selection is not None and seen.get("vendor_exit") is True:
                # The installer put the kernel of the vendor back into recovery: nothing fell back.
                self._drop_staged("deselect")
            elif selection is not None and decided and not stale and start.get("reason") not in (None, "NO_SELECTION"):
                release = kernel.selected(seen) or start.get("selected") or ""
                reason = self._kernel_back(seen, release)
                print(f"kernel: {release or 'the selected kernel'} did not start, {reason}: the fixed kernel runs",
                      flush=True)
                self._changed()
        elif (seen.get("running") == kernel.selected(seen) and not self._kernel_probe() and
              self._uptime() < CONFIRM_UNTIL):
            threading.Thread(target=self._confirm_again, name="kernel-confirm", daemon=True).start()

    # What an update had staged when the power went at its gate: nothing goes on with it.
    def _drop_staged(self, *before):
        with self._lock:
            if self.busy():
                return
            self._working = True
        try:
            for step in (*before, "cleanup"):
                self._kernel_try(step)
        finally:
            self._working = False

    # A healthy start of the selected kernel gives it all its starts again; what an update left staged goes then.
    def _confirm_again(self):
        ok, line = self._healthy_since_restart(lambda: self._uptime() >= CONFIRM_UNTIL or self.busy())
        with self._lock:
            if not ok or self.busy():
                if not ok:
                    print(f"kernel: not confirmed again: {line}", flush=True)
                return
            self._working = True
        try:
            self._confirm_kernel()
        except Refused as why:
            print(f"kernel: not confirmed again: {why}", flush=True)
        finally:
            self._working = False
        self._changed()

    def _confirm_kernel(self):
        self._hold_on()
        seen = self._kernel_call("confirm")
        selection = seen.get("selection")
        if not (isinstance(selection, dict) and selection.get("confirmed") is True
                and seen.get("running") == selection.get("release")):
            raise Refused("KERNEL_WRITE_FAILED", "kernel-write did not confirm the kernel that runs")
        # The mark lasts until the next restart: without a selection later on it would tell this kernel on trial again.
        try:
            files.remove(self.paths.kernel_trial_mark)
        except OSError as error:
            print(f"kernel: {self.paths.kernel_trial_mark}: {error}", flush=True)
        if seen.get("state") is not None:
            self._hold_on()
            self._kernel_try("cleanup")

    # A step of kernel-write may take WRITER_TIMEOUT: the hold of an update that waits is kept before each.
    def _hold_on(self):
        if self._kernel_waits is not None:
            self._keep_hold()

    # The selected kernel release fell back to the fixed one: why (KERNEL_FALLBACK), kept as fallback of the status
    # and for the event; the selection and what it left go, and the release is not offered by itself again.
    def _kernel_back(self, seen, release):
        reason = kernel.fallback_reason(self.paths, seen, release)
        self._hold_on()
        self._kernel_try("deselect")
        self._hold_on()
        self._kernel_try("cleanup")
        kernel.forget_fallback(self.paths)
        with self._lock:
            entry = self.state["kernel"]
            entry["fallback"] = {"reason": reason, "release": release, "t": int(time.time()), "told": False,
                                 "boot": self._boot()}
            entry["installed_at"] = None
            self._save_or_log()
        if release:
            self._block(KERNEL, release, "KERNEL_FELL_BACK", "rolled_back")
        return reason

    # KERNEL_FELL_BACK once, when MowBite OS is heard: its bridge passes the events of the host on.
    def _kernel_tell(self):
        fallback = self.state["kernel"]["fallback"]
        if not fallback or fallback.get("told") is not False:
            return
        if not self.connected() or not self.installer.health.probe.hears():
            return
        self.on_event({"type": "KERNEL_FELL_BACK", "reason": fallback["reason"], "release": fallback["release"],
                       "severity": "warning", "resume": "auto"})
        with self._lock:
            fallback["told"] = True
            self._save_or_log()

    # A crash of the kernel before this boot (the record of mowbite-crash) counts once.
    def _count_kernel_crash(self):
        boot = self._boot()
        entry = self.state["kernel"]
        if not boot or not os.path.exists(self.paths.crash) or entry["crash_boot"] == boot:
            return
        with self._lock:
            entry["crash_boot"] = boot
            entry["crashes_since_install"] += 1
            self._save_or_log()

    # The worker of a host that starts while a kernel update waits: its result, or the restart back to the fixed
    # kernel.
    def _check_kernel(self):
        waits = self._kernel_waits
        release = waits.get("release") or ""
        self._holding = True
        self._count_kernel_crash()
        leaving = False
        try:
            if waits.get("ended") is True and kernel.kernel(self.paths)["release"] == release:
                leaving = self._trial_back(release)
                return
            if waits.get("boot") and waits["boot"] == self._boot():
                leaving = self._restart_again(waits)
                return
            seen = self._kernel_decided(waits.get("op") == "install"
                                        and kernel.kernel(self.paths)["release"] == release)
            if waits.get("op") == "rollback":
                self._rolled_back(seen, waits)
            elif seen.get("running") == release == kernel.selected(seen):
                # This start of the kernel is judged here, not once more by _kernel_at_start.
                self._kernel_looked = True
                leaving = self._judge_kernel(seen, release)
            elif waits.get("op") == "install" and seen.get("running") == release:
                # It runs and kernel-write does not tell it selected: nothing to confirm, so back to the fixed kernel.
                line = f"{release} runs and kernel-write does not tell it selected"
                leaving = self._restart_unhealthy(release, line) is True
                if not leaving:
                    self._finish("failed", "KERNEL_WRITE_FAILED", line, KERNEL, release)
            elif waits.get("done") is not True and kernel.selected(seen) != release:
                # Cut off while recovery was written: nothing was selected, nothing fell back.
                self._kernel_try("cleanup")
                self._finish("failed", "INTERRUPTED", f"the switch to {release} was cut off", KERNEL, release)
            else:
                self._kernel_looked = True
                reason = self._kernel_back(seen, release)
                self._finish("rolled_back", "KERNEL_FELL_BACK",
                             f"{release} did not stay, {reason}: the fixed kernel {seen.get('running')} runs",
                             KERNEL, release)
        except Refused as why:
            self._finish("failed", why.reason, str(why), KERNEL, release)
        except Exception as error:  # noqa: BLE001 - the update ends with a result, the host goes on
            self._finish("failed", "INTERNAL", f"{type(error).__name__}: {error}", KERNEL, release)
        finally:
            if leaving:
                pass
            elif self._trial_stands(waits):
                # Whatever ended the check: the deadline of the platform may still restart the mower, so the hold
                # stays. The result is given once; from here on the host only tries to take the kernel back.
                self._trial_ended()
                self._kernel_again = time.monotonic() + self._trial_pause()
            else:
                self._kernel_pause = START_EVERY
                self._kernel_note(None)
                self._release_hold()

    # Whether the kernel of an update still runs unconfirmed, selected or not: the hold is never given back then.
    # Where kernel-write does not tell now, what it told this process last counts, and with nothing told ever: yes.
    # The fixed kernel a rollback goes to is never on trial.
    def _trial_stands(self, waits):
        release = waits.get("release") or ""
        if waits.get("op") != "install" or kernel.kernel(self.paths)["release"] != release or self._trial_over():
            return False
        return kernel.unconfirmed(self._kernel_look(fresh=True) or self._kernel_told, release)

    # Whether nobody judges the kernel that runs any more: the rootfs has no kernel-write (the mower went back to an
    # older base system), so there is nothing to confirm, and the deadline of the platform would have come by now.
    def _trial_over(self):
        return not kernel.writes(self.paths) and self._uptime() >= kernel.limits(self.paths)["battery_after_s"]

    def _trial_ended(self):
        waits = self._kernel_waits
        if waits is None or waits.get("ended") is True:
            return
        try:
            self._kernel_note({**waits, "ended": True})
        except OSError as error:
            print(f"kernel: {self.paths.kernel_pending}: {error}", flush=True)

    def _trial_pause(self):
        pause, self._kernel_pause = self._kernel_pause, min(self._kernel_pause * 2, TRIAL_EVERY)
        return pause

    # The update has its result and its kernel still runs on trial: back to the fixed kernel where that can be done
    # (True: the mower restarts).
    def _trial_back(self, release):
        self._keep_hold()
        return self._restart_unhealthy(release, "the update ended and the kernel is not confirmed") is True

    # What kernel-write tells once the starter of this start decided; under the fixed kernel with a start into
    # recovery still to come the host waits, the mower restarts under it.
    # on_trial: the kernel of the update runs; while kernel-write tells nothing of it the host keeps asking, held, for
    # as long as it can be on trial.
    def _kernel_decided(self, on_trial):
        until = time.monotonic() + START_WAIT
        while True:
            self._keep_hold()
            seen = self._kernel_look(fresh=True)
            if seen is None:
                if time.monotonic() >= until and (not on_trial or self._trial_over()):
                    raise Refused("KERNEL_WRITE_FAILED", "kernel-write does not answer")
            else:
                start = seen.get("start")
                waiting = seen.get("selection") is not None and (start is None or start.get("decision") == "recovery")
                if kernel.slot(seen) != "boot" or not waiting or time.monotonic() >= until:
                    return seen
            time.sleep(START_EVERY)

    # The mower has not restarted since the switch began: the host started again or the restart did not come, and
    # the start note of the starter is an old one that tells nothing. After the selection the restart is asked for
    # once more (True); else, and when that fails too, the update ends with nothing selected.
    def _restart_again(self, waits):
        release, install, done = waits.get("release"), waits.get("op") == "install", waits.get("done") is True
        if done and waits.get("again") != self._boot():
            self._kernel_note({**waits, "again": self._boot()})
            seen = self._kernel_look(fresh=True)
            to_recovery = (install and kernel.kernel(self.paths)["release"] != release
                           and (seen is None or kernel.selected(seen) == release))
            if self._kernel_restart_now("recovery" if to_recovery else "boot"):
                return True
        if install:
            self._keep_hold()
            self._kernel_try("deselect")
            self._keep_hold()
            self._kernel_try("cleanup")
        self._finish("failed", "INTERRUPTED", f"the restart for {release} did not come" if done else
                     f"the switch to {release} was cut off", KERNEL, release)
        return False

    def _rolled_back(self, seen, waits):
        fixed, left = waits.get("release"), waits.get("from") or None
        if seen.get("running") != fixed:
            reason = "INTERNAL" if waits.get("done") is True else "INTERRUPTED"
            self._finish("failed", reason, f"{seen.get('running')} runs, not the fixed kernel {fixed}", KERNEL, fixed)
            return
        self._kernel_try("cleanup")
        with self._lock:
            self.state["kernel"]["installed_at"] = None
        if left:
            self._block(KERNEL, left, "ROLLED_BACK_BY_HAND", "rolled_back")
        self._finish("installed", None, f"back on the fixed kernel {fixed}", KERNEL, fixed)

    # The selected kernel runs: confirmed once healthy. On trial and not healthy in time the mower restarts to the
    # fixed kernel (True); the result comes from the host of that start.
    def _judge_kernel(self, seen, release):
        selection = seen["selection"]
        on_trial = selection.get("confirmed") is False
        limit = kernel.limits(self.paths)["check_s"] if on_trial else CONFIRM_UNTIL
        ok, line = self._healthy_since_restart(lambda: self._uptime() >= limit, hold=True)
        if ok:
            try:
                self._confirm_kernel()
            except Refused as why:
                ok, line = False, str(why)
        if ok:
            with self._lock:
                entry = self.state["kernel"]
                entry.update(installed_at=int(time.time()), crashes_since_install=0, fallback=None)
            self._finish("installed", None, line, KERNEL, release)
            return False
        # Left selected on trial, the deadline of the platform restarts the mower. The hold stays as long as the kernel
        # runs, also past the result (_check_kernel).
        while True:
            left = self._restart_unhealthy(release, line)
            if left is not None:
                break
            self._keep_hold()
            time.sleep(self._trial_pause())
        if left:
            return True
        self._finish("failed", "UNHEALTHY", f"{release} runs and is not healthy: {line}", KERNEL, release)
        return False

    # The restart of a kernel on trial that is not healthy: only while kernel-write says that the kernel runs and is
    # not confirmed, selected or not, and boot holds another one to go back to. The note tells the next start why. True:
    # the mower restarts. False: it does not. None: the selection may still stand.
    def _restart_unhealthy(self, release, line):
        seen = self._kernel_look(fresh=True)
        if seen is None:
            return None
        fixed = seen.get("boot")
        if not (seen.get("running") == release and kernel.unconfirmed(seen, release) and fixed):
            return False
        # Taken back only with a restart to follow: without the hold the selection stays for the deadline.
        self._keep_hold()
        if not self._held():
            return None
        print(f"kernel: {release} is not healthy, back to the fixed kernel {fixed}: {line}", flush=True)
        try:
            files.write_json(self.paths.kernel_unhealthy,
                             {"release": release, "t": int(time.time()), "message": line[:500]})
        except OSError as error:
            print(f"kernel: {self.paths.kernel_unhealthy}: {error}", flush=True)
        gone = seen if seen.get("selection") is None else self._kernel_try("deselect")
        if gone is None or gone.get("selection") is not None:
            files.remove(self.paths.kernel_unhealthy)
            return None
        # Deselected the fixed kernel starts next, whoever restarts the mower: the note stays for it.
        return self._kernel_restart_now("boot")
