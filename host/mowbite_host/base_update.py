"""The part of updater.Updater for the base system of a Tron: offered beside the components as base of update.status,
installed only on update.start with confirm, never by itself. Its gate, the hold over the restarts and the judgement of
the health are those of a kernel update (kernel_update.py); only one of the two runs at a time.

base_write.py puts the package beside the system that runs and selects it with one start (base.py). The update:
verifying, unpacking (stage), waiting_gate, switching (choose, then the restart), checking in the new system until the
host confirmed it or the mower is back in the system before. From the switch until the result the update waits in
base.json beside update.json, and MowBite OS stays held. A switch that fails takes back only its own choice (withdraw):
the system that runs stays the one that starts.

A system on trial that is not healthy check_s after its start gets a note and a restart: its one start is used, so the
system before starts. base_init.sh does the same without the host. A confirmed system is confirmed again at each start
the host lives through, which gives it all its starts back; whether MowBite OS runs says nothing about it.

What the owner closes stays closed over every way back: base_changed() is called after each change of SSH, the password
of root and the files of the broker, and carry brings them into every system that may still start, again and again until
it worked. A system on trial brings nothing over by itself, only what the owner changes meanwhile.
"""
import os
import threading
import time

from mowbite_host import Refused, base, bundle, compat, files, gate, kernel, kernel_update
from mowbite_host.kernel_update import CONFIRM_UNTIL, RESTART_GRACE, Failed

BASE = bundle.BASE
NAME = "MowBite Base"
# A carry that failed is tried again this much later.
CARRY_AGAIN = 30.0
# The program of a system that must be there for the kernel of the app to go on running under it.
KERNEL_WRITE = "usr/lib/mowbite/kernel-write"


class BaseUpdates:
    def _base_init(self):
        self.base_writer = base.Writer(self.paths, lambda *args, **kwargs: self.run(*args, **kwargs))
        # The last status of base_write, None on a mower without; whether it was asked yet.
        self._base_seen = None
        self._base_asked = False
        # The update that waits for its result over the restarts: {op install|rollback, revision, from, checks, boot,
        # done, again, ended} as in kernel_update.py; checks: those of the kernel that were ok before the switch.
        self._base_waits = files.read_json(self.paths.base_pending)
        self._base_restart = None
        self._base_leaving = False
        self._base_left = 0.0
        self._base_again = 0.0
        # Once per start of the host: base_write settled what the last starts left, and a fall back was looked for.
        self._base_settled = self._base_looked = not base.second_system(self.paths)
        # Set while nothing of an earlier update is being cleaned up: an update waits for it before it unpacks.
        self._base_tidy = threading.Event()
        self._base_tidy.set()
        self._base_carry = False
        self._base_carry_at = 0.0
        self._base_carrier = None
        # confirmed: when, by revision; last_t: when base_write noted the last end of a system this host has told.
        self.state["base"] = {"confirmed": {}, "blocked": {}, "fallback": None, "last_t": None,
                              **(self.state.get("base") or {})}

    def _base_look(self, fresh=False):
        if self._base_asked and not fresh:
            return self._base_seen
        seen = None
        if self._tron() and (base.takes_updates(self.paths) or base.second_system(self.paths)):
            seen = self._base_try("status")
        self._base_seen, self._base_asked = seen, True
        return seen

    # A step of base_write; what is there is asked anew after it.
    def _base_call(self, step, *args, **how):
        try:
            return self.base_writer.call(step, *args, **how)
        finally:
            if step != "status":
                self._base_asked = False

    # The same, for a step whose refusal changes nothing in what the host does next.
    def _base_try(self, step, *args):
        try:
            return self._base_call(step, *args)
        except Refused as why:
            print(f"base: {why}", flush=True)
            return None

    # The status of base_write where the app may offer base systems. Else None.
    def _base_there(self):
        return self._base_look() if base.takes_updates(self.paths) else None

    # The serial a package has to be newer than; none is on a mower that takes none.
    def _base_serial(self):
        seen = self._base_there()
        if seen is None:
            return float("inf")
        return max(compat.serial(seen), compat.serial(seen.get("back") or {}))

    # Whether the system that runs is on trial, as far as base_write told last.
    def _base_on_trial(self):
        seen = self._base_seen or {}
        return seen.get("running") is not None and seen.get("trial") == seen["running"]

    def base_on_trial(self):
        return self._base_trial_hold() or self._base_on_trial()

    # base_trial_hold of update.status: the hold stands for a system that is not confirmed, from the switch on.
    def _base_trial_hold(self):
        waits = self._base_waits
        return waits is not None and waits.get("op") == "install" and waits.get("done") is True

    # base of update.status, None where no base system comes over the app.
    def _base_shown(self):
        seen = self._base_there()
        if seen is None:
            return None
        entry, back = self.state["base"], seen.get("back")
        fallback = entry["fallback"]
        return {"id": BASE, "name": NAME, "running": base.info(seen.get("running"), seen),
                "available": self._available(BASE, self.platform()),
                "previous": back and base.info(back.get("id"), back),
                "installed_at": entry["confirmed"].get(base.revision(seen.get("running"))), "auto": False,
                "fallback": fallback and {key: fallback.get(key) for key in ("reason", "revision", "t")},
                "times": dict(base.TIMES), "restart": self._base_restart}

    def _base_note(self, record):
        with self._lock:
            self._base_waits = record
            if record is None:
                files.remove(self.paths.base_pending)
                if os.path.isdir(self.paths.var):
                    files.sync_dir(self.paths.var)
            else:
                os.makedirs(self.paths.var, mode=0o700, exist_ok=True)
                files.write_json(self.paths.base_pending, record)

    # update.start of the base system: only with confirm, which the app sends from its dialog.
    def start_base(self, revision=None, confirm=False):
        with self._lock:
            seen = self._base_ready(confirm, halted=self._halted_for_base())
            candidate = self._pick(BASE, revision)
            self._run("update", lambda: self._install_base(candidate, base.revision(seen.get("running"))))

    # update.rollback of the base system: back to the one before.
    def rollback_base(self, confirm=False):
        with self._lock:
            seen = self._base_ready(confirm)
            back = seen.get("back")
            if back is None:
                raise Refused("NO_PREVIOUS", "the base system of the installer runs already")
            needs = self._base_needed_by(back)
            if needs is not None:
                raise Refused("BASE_STILL_NEEDED", f"{needs} needs the base system that runs", component=needs)
            self._run("rollback", lambda: self._roll_back_base(base.revision(back.get("id")),
                                                               base.revision(seen.get("running"))))

    # Whether MowBite OS halted for want of a newer base system. Then that one goes in without the hold of the OS, and
    # under the firmware hold as well: only an OS that runs can end it.
    def _halted_for_base(self):
        return not self._os_answers() and gate.halt_reason(self.paths) == gate.NEEDS_BASE

    # A restart would use up a start of the base system or the kernel on trial. kernels: what kernel-write tells.
    def _refuse_on_trial(self, kernels):
        if self._base_on_trial():
            raise Refused("BUSY", "the base system that runs is on trial", state="BASE_TRIAL")
        selection = kernels.get("selection")
        if self._kernel_probe() or isinstance(selection, dict) and selection.get("confirmed") is False:
            raise Refused("BUSY", "a kernel is on trial", state="KERNEL_TRIAL")

    def _base_ready(self, confirm, halted=False):
        seen = self._base_look(fresh=True) if base.takes_updates(self.paths) else None
        if seen is None:
            raise Refused("UNSUPPORTED", "this mower takes no base system over the app")
        kernels = self._kernel_look(fresh=True) or {}
        self._refuse_on_trial(kernels)
        self._refuse_open_switches(kernels)
        if not halted:
            self._refuse_firmware_hold()
        if confirm is not True:
            raise Refused("BASE_CONFIRM_NEEDED", "a change of the base system restarts the mower: only with confirm")
        return seen

    # The installation that could not run in the system back any more, None without one.
    def _base_needed_by(self, back):
        for component, installer in self.installers.items():
            meta = installer.meta_of(installer.current()) or {}
            if compat.whole(meta.get("base")) and meta["base"] > (back.get("base") or 0):
                return component
        seen = self._kernel_look()
        root = os.path.join(self.paths.systems[1], back["id"]) if back.get("id") else os.path.dirname(
            self.paths.systems[1])
        if (seen is not None and kernel.slot(seen) != "boot"
                and not os.access(os.path.join(root, KERNEL_WRITE), os.X_OK)):
            return bundle.KERNEL
        return None

    def _install_base(self, candidate, before):
        revision = candidate["revision"]
        self._restart_steps(BASE, revision, lambda: self._prepare_base(candidate),
                            lambda: self._switch_base("install", revision, before), self._undo_base,
                            closed=self._base_closed)

    # The gate of a new base system. An OS that halted for want of it drives nothing, but tells no charge and grants no
    # hold either: the host writes the hold for the OS that starts next. Otherwise only a cable would help.
    def _base_closed(self):
        if not self._halted_for_base():
            return self._restart_closed() or self._ask_hold(True)
        why = self._closed(False, True, still=True)
        if why is not None:
            return why
        if not self.connected():
            return "BUSY", "the broker of the OS is not connected: the health after the restart cannot be judged"
        self._holding = True
        return None if self._write_hold() else ("NO_HOLD", f"{self.paths.hold} cannot be written")

    def _roll_back_base(self, revision, current):
        self._restart_steps(BASE, revision, lambda: self._set_phase("waiting_gate", component=BASE, revision=revision),
                            lambda: self._switch_base("rollback", revision, current), self._undo_base)

    def _undo_base(self):
        self._base_note(None)
        self._base_try("cleanup")

    # base_write copies the package itself and reads nothing of it before the signature holds.
    def _prepare_base(self, candidate):
        self._set_phase("verifying", component=BASE, revision=candidate["revision"])
        self._check_unfit(BASE, candidate)
        self._check_abort()
        self._base_tidy.wait()
        self._set_phase("unpacking")
        staged = self._base_call("stage", candidate["path"], on_progress=self._progress())
        if (staged.get("id"), staged.get("serial")) != (candidate["revision"], candidate["serial"]):
            raise Refused("BAD_BUNDLE", f"{candidate['path']} holds {staged.get('id')} serial {staged.get('serial')}, "
                                        f"not what the inbox named")
        self._check_unfit(BASE, staged)
        self._set_phase("waiting_gate")

    # The switch: noted before anything is selected, so every later start of the host knows of it.
    def _switch_base(self, op, revision, before):
        if op == "install" and (files.read_json(self.paths.hold) or {}).get("owner") != compat.HOLD_OWNER:
            raise Refused("OS_TOO_OLD", "the hold of MowBite OS names no owner")
        ok = sorted(name for name, seen in kernel.checks(self.paths).items() if seen == "ok")
        with self._lock:
            # An abort accepted until here wins.
            self._check_abort()
            self._base_note({"op": op, "revision": revision, "from": before, "checks": ok, "boot": self._boot()})
            self._phase_to("switching", component=BASE, revision=revision)
        self._changed()
        # A note of an earlier trial would speak for this update.
        files.remove(self.paths.base_unhealthy)
        try:
            try:
                self._base_call("choose", revision) if op == "install" else self._base_call("deselect")
            except Refused as why:
                raise Failed("BASE_WRITE_FAILED", str(why)) from None
            self._base_note({**self._base_waits, "done": True})
            if not self._base_restart_now("new" if op == "install" else "before"):
                raise Failed("INTERNAL", "the restart failed" if op == "install" else
                             "the restart failed: the base system before starts at the next restart")
        except Exception:
            # Selected without a restart to follow, the new system would start unwatched at the next one.
            if op == "install":
                self._base_try("withdraw")
            raise

    # Tells restart, sees to the hold and restarts the mower into system (new or before); False when it failed.
    def _base_restart_now(self, system):
        try:
            self._base_note({**self._base_waits, "boot": self._boot()})
        except OSError as error:
            if system == "new":
                raise
            print(f"base: {self.paths.base_pending}: {error}", flush=True)
        with self._lock:
            self._base_restart = {"at": int(time.time() + kernel_update.RESTART_AFTER), "system": system}
        self._changed()
        failed = self._restart_held(force=system == "new" or not self._held(), last=lambda: self._carry_last(system))
        if failed is None:
            self._base_left = time.monotonic()
            self._base_leaving = True
            return True
        print(f"base: the restart failed: {failed}", flush=True)
        with self._lock:
            self._base_restart = None
        return False

    # Something of the owner changed: the other systems get it (_carry_due).
    def base_changed(self):
        self._base_carry = True

    def _carry_due(self):
        if not self._base_carry or time.monotonic() < self._base_carry_at:
            return
        if self._base_carrier is not None and self._base_carrier.is_alive():
            return
        # Before the call: what changes meanwhile is brought over by the next one.
        self._base_carry = False
        if base.second_system(self.paths):
            self._base_carrier = threading.Thread(target=self._carry, name="base-carry", daemon=True)
            self._base_carrier.start()

    def _carry(self):
        if self._base_try("carry") is None:
            self._base_carry_at = time.monotonic() + CARRY_AGAIN
            self._base_carry = True

    # What the owner changed since the choice goes into the system that starts next, before the restart. A new one is
    # not started without it; the way back does not wait for it, base_init.sh would go it anyway.
    def _carry_last(self, system):
        if self._base_carrier is not None:
            self._base_carrier.join()
        if not self._base_carry:
            return None
        self._base_carry = False
        self._carry()
        return "what the owner changed is not in the new system" if self._base_carry and system == "new" else None

    # From the main loop, after kernel_due: takes up the update that waits; else, once per start of the host, a system
    # that used up its starts is told and a confirmed one is confirmed again.
    def base_due(self):
        if not self._tron():
            return
        if not self._base_settled:
            self._base_settled = True
            self._base_try("settle")
            self._base_look(fresh=True)
            self._base_carry = self._base_carry or not self._base_on_trial()
        self._carry_due()
        if self._working or self._kernel_waits is not None or self._kernel_probe():
            return
        if self._base_leaving:
            # The hold stands until the mower goes down; a restart that does not come is taken up by _check_base.
            self._keep_hold()
            if time.monotonic() - self._base_left < RESTART_GRACE:
                return
            print("base: the restart did not come", flush=True)
            self._base_leaving = False
            with self._lock:
                self._base_restart = None
        if self._base_waits is not None:
            if time.monotonic() >= self._base_again:
                self._begin("base", self._check_base)
            else:
                self._keep_hold()
            return
        if not self._base_looked:
            self._base_looked = True
            self._base_at_start()
        self._base_tell()

    # A system on trial with no update waiting for it (chosen by hand, or left by a switch that could not take it back)
    # is judged like the one of an update. True when it is taken up now.
    def _base_adopt(self):
        if self._base_waits is not None or not base.second_system(self.paths):
            return False
        seen = self._base_look()
        if not self._base_on_trial():
            return False
        self._base_note({"op": "install", "revision": seen["running"],
                         "from": base.revision((seen.get("back") or {}).get("id")), "checks": [], "boot": "",
                         "done": True})
        print(f"base: {seen['running']} runs on trial with no update that waits for it", flush=True)
        return True

    # Whether base_write noted an end of a system that this host has not told yet.
    def _base_ended_anew(self, seen):
        last = seen.get("last")
        return isinstance(last, dict) and last.get("t") != self.state["base"]["last_t"]

    def _base_at_start(self):
        seen = self._base_look()
        if seen is None:
            return
        if self._base_adopt():
            self._keep_hold()
            self._changed()
            return
        last = seen.get("last")
        if self._base_ended_anew(seen):
            reason = self._base_back(seen, last.get("id") or "")
            print(f"base: {last.get('id')} used up its starts, {reason}: {base.revision(seen.get('running'))} runs",
                  flush=True)
            self._changed()
        self._base_tidy.clear()
        threading.Thread(target=self._base_started, args=(seen,), name="base-start", daemon=True).start()

    # Beside the main loop, a whole system may have to be removed: what earlier updates left goes, also what the power
    # cut off while it was unpacked. Then a confirmed system gets all its starts again.
    def _base_started(self, seen):
        try:
            self._base_try("cleanup")
        finally:
            self._base_tidy.set()
        if seen.get("running") is not None and seen.get("kept") == seen["running"]:
            self._confirm_base_again(seen["running"])

    # The host ran for the stable time: this start of the system went well. MowBite OS counts for nothing here, it may
    # be off or halted for days. As work of its own, so that no update chooses another system meanwhile.
    def _confirm_base_again(self, revision):
        time.sleep(self.installer.health.stable)
        while True:
            with self._lock:
                free = not self.busy()
                self._working = self._working or free
            if free:
                try:
                    self._base_try("confirm", revision)
                finally:
                    self._working = False
                return
            if self._uptime() >= CONFIRM_UNTIL:
                print("base: not confirmed again: an update runs", flush=True)
                return
            time.sleep(kernel_update.START_EVERY)

    # The system revision did not stay: why (KERNEL_FALLBACK), kept as fallback of the status and for the event; what it
    # left goes, and the revision is not offered by itself again.
    def _base_back(self, seen, revision):
        noted = (files.read_json(self.paths.base_unhealthy) or {}).get("revision")
        reason = "UNHEALTHY" if noted == revision else "COUNT_EXHAUSTED"
        files.remove(self.paths.base_unhealthy)
        with self._lock:
            self.state["base"].update(
                fallback={"reason": reason, "revision": revision, "t": int(time.time()), "told": False},
                last_t=(seen.get("last") or {}).get("t"))
            self._save_or_log()
        self._block(BASE, revision, "BASE_FELL_BACK", "rolled_back")
        return reason

    # BASE_FELL_BACK once, when MowBite OS is heard: its bridge passes the events of the host on.
    def _base_tell(self):
        fallback = self.state["base"]["fallback"]
        if not fallback or fallback.get("told") is not False:
            return
        if not self.connected() or not self.installer.health.probe.hears():
            return
        self.on_event({"type": "BASE_FELL_BACK", "reason": fallback["reason"], "revision": fallback["revision"],
                       "severity": "warning", "resume": "auto"})
        with self._lock:
            fallback["told"] = True
            self._save_or_log()

    # The worker of a host that starts while the update of a base system waits: its result, or the restart back.
    def _check_base(self):
        waits = self._base_waits
        revision = waits.get("revision") or ""
        self._holding = True
        leaving = False
        try:
            if waits.get("boot") and waits["boot"] == self._boot():
                leaving = self._base_restart_again(waits)
                return
            seen = self._base_answers()
            running, last = base.revision(seen.get("running")), seen.get("last") or {}
            if waits.get("op") == "rollback":
                self._base_rolled_back(running, waits)
            elif running == revision and waits.get("ended") is True and self._base_on_trial():
                leaving = self._base_send_back(revision, "the update ended and the system is not confirmed")
            elif running == revision:
                self._base_looked = True
                leaving = self._judge_base(revision, waits.get("checks") or ())
            elif waits.get("done") is not True and not (last.get("id") == revision and self._base_ended_anew(seen)):
                # Cut off before the new system was selected: nothing fell back.
                self._base_try("withdraw")
                self._base_try("cleanup")
                self._finish("failed", "INTERRUPTED", f"the switch to {revision} was cut off", BASE, revision)
            else:
                self._base_looked = True
                reason = self._base_back(seen, revision)
                self._base_try("cleanup")
                self._finish("rolled_back", "BASE_FELL_BACK", f"{revision} did not stay, {reason}: {running} runs",
                             BASE, revision)
        except Refused as why:
            self._finish("failed", why.reason, str(why), BASE, revision)
        except Exception as error:  # noqa: BLE001 - the update ends with a result, the host goes on
            self._finish("failed", "INTERNAL", f"{type(error).__name__}: {error}", BASE, revision)
        finally:
            if leaving:
                pass
            elif self._base_trial_stands(waits):
                # base_init.sh still restarts the mower: the hold stays, the result is given once, and the host tries
                # to go back until then.
                self._base_ended()
                self._base_again = time.monotonic() + kernel_update.TRIAL_EVERY
            else:
                self._base_note(None)
                self._release_hold()

    # Whether the new system runs unconfirmed. Without an answer of base_write: yes, as long as base_init.sh may still
    # restart the mower.
    def _base_trial_stands(self, waits):
        if waits.get("op") != "install":
            return False
        if self._base_look(fresh=True) is None:
            return waits.get("done") is True and self._uptime() < base.TIMES["battery_after_s"]
        return self._base_on_trial()

    def _base_ended(self):
        waits = self._base_waits
        if waits is None or waits.get("ended") is True:
            return
        try:
            self._base_note({**waits, "ended": True})
        except OSError as error:
            print(f"base: {self.paths.base_pending}: {error}", flush=True)

    def _base_answers(self):
        until = time.monotonic() + kernel_update.START_WAIT
        while True:
            self._keep_hold()
            seen = self._base_look(fresh=True)
            if seen is not None:
                return seen
            if time.monotonic() >= until:
                raise Refused("BASE_WRITE_FAILED", "base_write does not answer")
            time.sleep(kernel_update.START_EVERY)

    # The mower has not restarted since the switch began: after the selection the restart is asked for once more (True);
    # else, and when that fails too, the update ends with nothing new selected.
    def _base_restart_again(self, waits):
        revision, install, done = waits.get("revision"), waits.get("op") == "install", waits.get("done") is True
        if done and waits.get("again") != self._boot():
            self._base_note({**waits, "again": self._boot()})
            if self._base_restart_now("new" if install else "before"):
                return True
        if install:
            self._keep_hold()
            self._base_try("withdraw")
            self._base_try("cleanup")
        self._finish("failed", "INTERRUPTED", f"the restart for {revision} did not come" if done else
                     f"the switch to {revision} was cut off", BASE, revision)
        return False

    def _base_rolled_back(self, running, waits):
        target, left = waits.get("revision"), waits.get("from")
        if running != target:
            reason = "INTERNAL" if waits.get("done") is True else "INTERRUPTED"
            self._finish("failed", reason, f"{running} runs, not {target}", BASE, target)
            return
        self._base_try("cleanup")
        if left:
            self._block(BASE, left, "ROLLED_BACK_BY_HAND", "rolled_back")
        self._finish("installed", None, f"back in the base system {target}", BASE, target)

    # The new system runs: confirmed once healthy, else back to the one before (True: the mower restarts); the result
    # comes from the host of that start then.
    def _judge_base(self, revision, checks):
        limit = base.TIMES["check_s"] if self._base_on_trial() else CONFIRM_UNTIL
        ok, line = self._healthy_since_restart(lambda: self._uptime() >= limit, hold=True, needed=checks)
        if ok:
            try:
                self._confirm_base(revision)
            except Refused as why:
                ok, line = False, str(why)
        if ok:
            with self._lock:
                entry, before = self.state["base"], (self._base_waits or {}).get("from")
                entry["confirmed"] = {**{key: t for key, t in entry["confirmed"].items() if key == before},
                                      revision: int(time.time())}
                entry["fallback"] = None
            self._finish("installed", None, line, BASE, revision)
            return False
        if self._base_on_trial() and self._base_send_back(revision, line):
            return True
        self._finish("failed", "UNHEALTHY", f"{revision} runs and is not healthy: {line}", BASE, revision)
        return False

    def _confirm_base(self, revision):
        self._keep_hold()
        self._base_call("confirm", revision)
        if self._base_look(fresh=True) is None or self._base_on_trial():
            raise Refused("BASE_WRITE_FAILED", "base_write did not confirm the system that runs")
        self.base_changed()
        self._keep_hold()
        self._base_try("cleanup")

    # The restart out of a system on trial. Its one start is used, so the system before starts next, whoever restarts
    # the mower; the note tells it why.
    def _base_send_back(self, revision, line):
        self._keep_hold()
        if not self._held():
            return False
        print(f"base: {revision} is not healthy, back to the system before: {line}", flush=True)
        try:
            files.write_json(self.paths.base_unhealthy,
                             {"revision": revision, "t": int(time.time()), "message": line[:500]})
        except OSError as error:
            print(f"base: {self.paths.base_unhealthy}: {error}", flush=True)
        return self._base_restart_now("before")
