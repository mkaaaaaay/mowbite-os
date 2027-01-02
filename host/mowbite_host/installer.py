"""Switching an installed component: <opt>/<revision> with the links current and previous, the OS under /opt/mowbite,
the app in a folder of its own.

A power cut leaves current on the old or the new installation, never half; pending says that a switch has not been
confirmed healthy, and recover goes back to the one before. Two installations are kept, and with room on the disk a
third one, before_previous: the one that was previous before, also when a way back skipped it. From the stop of the
old OS until the updater lets go, hold.json holds whichever OS runs.

The OS brings an app along (<os>/app). An own installation of it is used only while the link active names it: settle
sets the link after every change of a current and takes it away when the own installation does not go with the OS or
is not newer than the one the OS brings along. The web server follows active and else takes what the OS brings along;
without a current, back is that one as well. The planner comes with the OS alone (<os>/planner).
"""
import json
import os
import secrets
import shutil
import stat
import time

from mowbite_host import Refused, carrier, compat, files, firmware_hold, gate

HEALTH_WAIT = 240.0
# After the first healthy answer the OS has to stay healthy this long (rule M5 of the updater contract).
HEALTH_STABLE = 60.0
HEALTH_EVERY = 2.0
# Looks without a healthy answer after the first one before the OS counts as no longer healthy: in a row, and in all
# of the stable time.
HEALTH_MISSES = 3
HEALTH_MISSES_IN_ALL = 4
# The hold of a switch covers the stop, the health checks of the new OS and of the one before it when it goes back;
# the OS ends a hold at most after 1800 s.
HOLD_SECONDS = 900
# File times run on a coarse clock, up to a tick behind time.time().
CLOCK_SLACK = 0.1
# before_previous stays only while this much of its disk is free beside it.
THIRD_ROOM = 1024 * 1024 * 1024


def log(text):
    print(text, flush=True)


def meta_of(place, revision):
    return files.read_json(os.path.join(place.of(revision), "bundle.json")) if revision else None


# bundle.json of the installed OS, {} without one.
def os_meta(paths):
    return meta_of(paths.os, files.link_target(paths.os.current)) or {}


# Why the own installation at place is not the one to use, None when it is or when there is none.
def skipped(paths, place):
    revision = files.link_target(place.current)
    if revision is None:
        return None
    return compat.skip_own(place.component, meta_of(place, revision) or {}, os_meta(paths))


# active of the app: on its current while that one is to be used, else gone. Only the host writes it, within pending
# and before the OS starts; the same files give the same links.
def settle(paths):
    for place in paths.places.values():
        if not place.overlay:
            continue
        revision = files.link_target(place.current)
        if revision and skipped(paths, place) is None:
            if files.link_target(place.active) != revision:
                files.set_link(place.active, revision)
                log(f"{place.component}: active -> {revision}")
        elif os.path.lexists(place.active):
            files.remove(place.active)
            files.sync_dir(place.opt)
            log(f"{place.component}: no active, the one of the OS is used")


# A planner of its own that a host from before installed goes, only while no OS runs: the one that runs may use it, and
# os-setup takes it while its active is there. active first: a cut leaves no half planner in use.
def drop_own_planner(paths):
    left = os.listdir(paths.own_planner) if os.path.isdir(paths.own_planner) else []
    try:
        for name in sorted(left, key=lambda name: name != "active"):
            path = os.path.join(paths.own_planner, name)
            if os.path.isdir(path) and not os.path.islink(path):
                shutil.rmtree(path, ignore_errors=True)
            else:
                files.remove(path)
                files.sync_dir(paths.own_planner)
    except OSError as error:
        log(f"the planner of its own stays: {error}")
        return
    if left:
        log("the planner of its own is gone, the one of the OS is used")


class FilesOnly:
    """The probe without a broker: the files alone decide."""

    def begin(self):
        pass

    def __call__(self, since):
        return True, ""

    def hears(self):
        return True

    def settled(self):
        return True, ""


class Health:
    """Whether the OS that started at wall time since came up: the service runs, no halt, no crash of the container,
    the logic wrote its session in this boot, and probe() (the answers over the broker) agrees; probe.settled() has the
    last word at the end of the stable time, probe.begin() runs before the switch."""

    def __init__(self, paths, carrier, probe=None, wait=HEALTH_WAIT, stable=HEALTH_STABLE, every=HEALTH_EVERY):
        self.paths, self.carrier = paths, carrier
        self.probe = probe or FilesOnly()
        self.wait, self.stable, self.every = wait, stable, every

    def begin(self):
        self.probe.begin()

    def _since(self, path, since):
        try:
            return os.lstat(path).st_mtime >= since - CLOCK_SLACK
        except OSError:
            return False

    # (False, why) when it failed for sure, (True, line) when it answers healthy, (None, why) while it comes up; with
    # the time the service became active. entered: that time from the first look, a later one is a restart.
    def once(self, since, entered=None):
        state, _, now_entered = self.carrier.show()
        if state != "active":
            return False, "the service does not run", now_entered
        if entered is not None and now_entered != entered:
            return False, "the service started again", now_entered
        return (*self.answers(since), now_entered)

    # Of an OS known to run: True healthy, False failed, None not yet, with the line why.
    def answers(self, since):
        if self._since(self.paths.halt, since):
            return False, f"halted: {gate.halt_reason(self.paths)}"
        note = files.read_json(self.paths.exit_note)
        if note and isinstance(note.get("t"), (int, float)) and note["t"] >= since - CLOCK_SLACK:
            return False, f"the container ended with exit code {note.get('exit_code')}"
        session = gate.session_of_this_boot(self.paths)
        if session is None or session.get("clean") is not False or not self._since(self.paths.session, since):
            return None, "the logic has not started"
        ok, line = self.probe(since)
        return (True, line) if ok else (None, line)

    # progress(done, total): how many s of the stable time are over, from the first healthy answer on.
    def wait_healthy(self, since, progress=lambda done, total: None):
        start = time.monotonic()
        deadline = start + self.wait
        first_ok = None
        misses = 0
        misses_in_all = 0
        line = ""
        entered = None
        while True:
            # A clock set back meanwhile moves the start with it: files of the new OS stay newer than it.
            since = min(since, time.time() - (time.monotonic() - start))
            ok, line, now_entered = self.once(since, entered)
            entered = entered or now_entered
            if ok is False:
                return False, line
            now = time.monotonic()
            if ok:
                misses = 0
                first_ok = now if first_ok is None else first_ok
            elif first_ok is not None:
                # One answer that comes late is no verdict; the stable time ends only on a healthy answer.
                misses += 1
                misses_in_all += 1
                if misses >= HEALTH_MISSES or misses_in_all >= HEALTH_MISSES_IN_ALL:
                    return False, f"no longer healthy: {line}"
            if ok and now - first_ok >= self.stable:
                settled, why = self.probe.settled()
                return (True, line) if settled else (False, why)
            if first_ok is not None:
                progress(now - first_ok, self.stable)
            if first_ok is None and now >= deadline:
                return False, line or "no answer"
            time.sleep(self.every)


class AppFiles:
    """Health of the app, which nothing on the mower runs: the own installation current names has its page and the
    version of its bundle, and the web server, another user, can read all of it. Without a current the app of the OS
    is served."""

    def __init__(self, place):
        self.place = place

    def begin(self):
        pass

    def wait_healthy(self, since, progress=lambda done, total: None):
        revision = files.link_target(self.place.current)
        if revision is None:
            return True, "the app of the OS"
        root = self.place.of(revision)
        app = os.path.join(root, "app")
        version = (files.read_json(os.path.join(app, "version.json")) or {}).get("version")
        bundled = (meta_of(self.place, revision) or {}).get("version")
        if version is None or version != bundled:
            return False, f"version.json says {version}, the bundle {bundled}"
        if not files.regular(os.path.join(app, "index.html")):
            return False, "index.html is missing or no file"
        closed = _closed_to_others(root, app)
        if closed:
            return False, f"not readable for the web server: {os.path.relpath(closed, root)}"
        return True, f"app {version}"


# The first of root and the folders and files under tree that others cannot read; None when they can read all.
def _closed_to_others(root, tree):
    def closed(path):
        mode = os.lstat(path).st_mode
        need = 0o005 if stat.S_ISDIR(mode) else 0o004
        return not stat.S_ISLNK(mode) and mode & need != need
    if closed(root) or closed(tree):
        return root if closed(root) else tree
    for folder, folders, names in os.walk(tree):
        for name in folders + names:
            if closed(os.path.join(folder, name)):
                return os.path.join(folder, name)
    return None


# Health as the entry points use it; MOWBITE_UPDATE_HEALTH_WAIT and _STABLE (s) shorten it for tests.
def health_of(paths, carrier, probe=None):
    return Health(paths, carrier, probe, wait=float(os.environ.get("MOWBITE_UPDATE_HEALTH_WAIT", HEALTH_WAIT)),
                  stable=float(os.environ.get("MOWBITE_UPDATE_HEALTH_STABLE", HEALTH_STABLE)))


class Installer:
    """The installations at place. carrier is what the switch stops and starts: the OS for itself, carrier.Nothing for
    the app. A revision of None is the installation the OS brings along (app only)."""

    def __init__(self, paths, place, carrier, health):
        self.paths, self.place, self.carrier, self.health = paths, place, carrier, health
        # False for a caller without the broker: it could not end the hold in the OS it started. False as well when
        # the switch stops no OS.
        self.hold = True

    def current(self):
        return files.link_target(self.place.current)

    def previous(self):
        return files.link_target(self.place.previous)

    def before_previous(self):
        return files.link_target(self.place.before_previous)

    def pending(self):
        return files.read_json(self.place.pending)

    def meta_of(self, revision):
        return meta_of(self.place, revision)

    # bundle.json of what runs without an own installation: the app the OS brings along, {} for the OS.
    def bundled(self):
        return compat.bundled(os_meta(self.paths), self.place.component) if self.place.overlay else {}

    # Whether something runs without an own installation, where a rollback of the first one goes: the app the OS
    # brings along, the seed of the host.
    def has_base(self):
        return self.place.overlay

    # The revisions current, previous, before_previous and pending name.
    def in_use(self):
        return {self.current(), self.previous(), self.before_previous(), *(self.pending() or {}).values()}

    # ran: whether the OS ran before the switch, so that a host started again after a cut starts it again.
    # Its id names the switch to the OS.
    def _write_pending(self, to, before, ran):
        switch = secrets.token_hex(8)
        files.write_json(self.place.pending, {"to": to or "", "from": before or "", "ran": ran, "id": switch})
        return switch

    def _clear_pending(self):
        files.remove(self.place.pending)
        files.sync_dir(self.place.opt)

    # The line of a switch that did not finish; none without one.
    def unfinished_lines(self):
        if not os.path.lexists(self.place.pending):
            return []
        return [f"{self.place.component} unfinished update: {json.dumps(self.pending())}"]

    # current -> revision, or no current for None; then active of the app follows. The OS is stopped for its own.
    def _set_current(self, revision):
        if self.place.component == "os":
            drop_own_planner(self.paths)
        if revision:
            files.set_link(self.place.current, revision)
        else:
            files.remove(self.place.current)
            files.sync_dir(self.place.opt)
        settle(self.paths)

    def _start(self):
        if not self.carrier.start():
            return False, "the service did not start"
        return None, ""

    # hold.json for the OS that starts next, written while none runs: nothing starts the wheels or the blade until the
    # updater lets go, whatever the broker carried meanwhile. Without the data folder there is no OS to hold yet.
    def _hold(self):
        if not self.hold or not os.path.isdir(os.path.dirname(self.paths.hold)):
            return
        now = int(time.time())
        files.write_new(self.paths.hold, json.dumps({"until": now + HOLD_SECONDS, "set_at": now}) + "\n")

    # Tells the OS that starts next which switch brings it up (SWITCH_FILE in data_store.py of the OS): an update
    # keeps a copy of the data first, after a failed one the OS before it takes that copy back.
    def _tell_data(self, switch, before, to, way, **more):
        if self.place.component == "os" and to and os.path.isdir(self.paths.data):
            told = {"id": switch, "from": before or "", "to": to, "way": way, **more}
            files.write_new(self.paths.data_switch, json.dumps(told) + "\n")

    # The same for the way back out of the switch pending names; going back never fails over it.
    def _tell_data_back(self, before, pending, way):
        try:
            self._tell_data(secrets.token_hex(8), pending.get("to"), before, way, undoes=str(pending.get("id", "")))
        except OSError as error:
            log(f"the data stays as {pending.get('to')} left it: {error}")

    def _serial(self, revision):
        return compat.serial(self.meta_of(revision) or {})

    # The third installation besides these two: the one that was previous until now, else the third one until now.
    def _keep_third(self, revision, before):
        for kept in (self.previous(), self.before_previous()):
            if kept and kept not in (revision, before) and os.path.isdir(self.place.of(kept)):
                files.set_link(self.place.before_previous, kept)
                return
        files.remove(self.place.before_previous)

    # Bytes on disk that drop_third would free.
    def third_size(self):
        third = self.before_previous()
        if not self._there(third) or third in {self.current(), self.previous(), *(self.pending() or {}).values()}:
            return 0
        return sum(os.lstat(os.path.join(folder, name)).st_blocks * 512
                   for folder, _, names in os.walk(self.place.of(third)) for name in names)

    # Lets the third installation go; whether there was one.
    def drop_third(self):
        if not os.path.lexists(self.place.before_previous):
            return False
        files.remove(self.place.before_previous)
        self.prune()
        return True

    # Whether revision is an OS that may not run now: it does not look at the firmware hold that stands.
    def _blind(self, revision):
        return (self.place.component == "os" and bool(revision)
                and firmware_hold.refuses(self.paths, self.meta_of(revision)))

    def refuse_blind(self, revision):
        if self._blind(revision):
            raise Refused("FIRMWARE_LOCKED", firmware_hold.BLIND)

    # Lets the kept installations go that may not run now: a host from before the firmware hold would go back to them.
    def drop_blind(self):
        kept = [one for one in (self.previous(), self.before_previous()) if one]
        seeing = [one for one in kept if not self._blind(one)]
        if seeing == kept:
            return
        if not seeing:
            files.remove(self.place.previous)
        elif seeing[0] != self.previous():
            files.set_link(self.place.previous, seeing[0])
        files.remove(self.place.before_previous)
        # On the disk before the first byte: after a power cut they would be there again.
        files.sync_dir(self.place.opt)
        self.prune()

    # Instead of going back to before, which may not run now: the installation there is now stays, and the record of
    # the switch ends. start: it is started when it does not run. One that may not run either stays off.
    def _stay(self, before, start=True):
        current = self.current()
        if current != before:
            files.set_link(self.place.previous, before)
        self._clear_pending()
        if current is None or self._blind(current):
            if self.carrier.active():
                self.carrier.stop()
            line = f"{before} does not know the firmware hold that stands: the OS stays off"
        else:
            if start and not self.carrier.active():
                self.carrier.start()
            line = f"{before} does not know the firmware hold that stands: {current} stays"
        log(line)
        return line

    # current -> revision, previous -> the one before. (True, line) when the OS came up healthy; else it goes back to
    # the one before and gives (False, why). An error on the way goes back as well and is raised after that.
    # progress(done, total): as of wait_healthy, for the new installation only; (None, None) once it goes back.
    def switch(self, revision, on_started=lambda: None, progress=lambda done, total: None):
        self.refuse_blind(revision)
        before = self.current()
        if before == revision:
            before = self.previous()
        self.health.begin()
        ran = self.carrier.active()
        # Written before the stop: a cut while the OS stops is recovered as well.
        switch = self._write_pending(revision, before, ran)
        try:
            self.carrier.stop()
        except Refused:
            self._clear_pending()
            if ran and not self.carrier.active():
                log(f"the stop failed half: {self.place.component} stays on {before or 'the one of the OS'}, "
                    f"starting again")
                self.carrier.start()
            raise
        try:
            self._hold()
            older = self._serial(revision) < self._serial(before)
            self._tell_data(switch, before, revision, "back" if older else "update")
            self._set_current(revision)
            log(f"{self.place.component}: current -> {revision or 'none'}, starting")
            since = time.time()
            ok, line = self._start()
            if ok is None:
                on_started()
                ok, line = self.health.wait_healthy(since, progress)
            if ok:
                log(f"healthy: {line}")
                self._keep_third(revision, before)
                if before:
                    files.set_link(self.place.previous, before)
                elif self.place.overlay:
                    # The one of the OS ran before: nothing own is the previous one.
                    files.remove(self.place.previous)
                self._clear_pending()
                return True, line
        except Exception as error:
            log(f"error in the switch: {type(error).__name__}: {error}")
            progress(None, None)
            self._back(before)
            raise
        log(f"not healthy: {line}")
        progress(None, None)
        back = self._back(before)
        return False, line if back is None else f"{line}; {back}"

    # Back to the installation before the switch; without one the OS stays off, the app is the one of the OS again. A
    # stop that fails does not keep current on the new one. What went wrong going back, None when the one before came up
    # healthy or there is none to start.
    def _back(self, before):
        if self._blind(before):
            return self._stay(before)
        try:
            self.carrier.stop()
        except Exception as error:  # noqa: BLE001 - going back goes on
            log(f"stop before going back: {type(error).__name__}: {error}")
        try:
            self._set_current(before)
        except OSError as error:
            # A full disk: the OS stays off with pending, recover goes back at the next start of the host.
            log(f"current cannot be set back to {before or 'none'}: {error}")
            return f"current cannot be set back: {error}"
        self._tell_data_back(before, self.pending() or {}, "failed")
        if before or self.place.overlay:
            log(f"back to {before or 'the one of the OS'}")
            try:
                since = time.time()
                # A start leaves the one that failed running where its stop failed.
                if self.carrier.active() and not self.carrier.restart():
                    raise OSError("the service did not start again")
                back, back_line = self._start()
                if back is None:
                    back, back_line = self.health.wait_healthy(since)
            except Exception as error:  # noqa: BLE001 - current points back, the record of the switch ends
                back, back_line = False, f"{type(error).__name__}: {error}"
            log(f"{'healthy' if back else 'NOT HEALTHY'} after going back: {back_line}")
            problem = None if back else f"not healthy after going back either: {back_line}"
        else:
            log("no installation before this one: the OS stays off")
            problem = None
        self._clear_pending()
        return problem

    # An update that ended before its health was confirmed (power cut, killed): back to the installation before it,
    # started again when it ran (start_stopped: also when it ran before the switch; never at boot, where the service
    # starts after this). The pending record, None without one.
    def recover(self, start_stopped=False):
        pending = self.pending()
        if pending is None:
            if os.path.lexists(self.place.pending):
                pending = {}
            else:
                return None
        was_active = self.carrier.active()
        before = pending.get("from")
        if not before or not os.path.isdir(self.place.of(before)):
            before = None
        if self._blind(before):
            self._stay(before, start=start_stopped and pending.get("ran") is True)
            return pending
        if was_active:
            self.carrier.stop()
        self._set_current(before)
        # An OS that runs may have mowed since, and its map may have changed: that stays.
        self._tell_data_back(before, pending, "back" if was_active else "failed")
        what = f"{self.place.component}: unfinished update to {pending.get('to') or 'the one of the OS'}"
        if before:
            log(f"{what}: back to {before}")
        elif self.place.overlay:
            log(f"{what} without an installation before it: back to the one of the OS")
        else:
            log(f"{what} without an installation before it: the OS stays off")
        self._clear_pending()
        if (before or self.place.overlay) and (was_active or (start_stopped and pending.get("ran") is True)):
            self.carrier.start()
        return pending

    # Keeps current, previous, what pending names and with room before_previous, everything while pending is
    # unreadable; removes the rest.
    def prune(self):
        if not os.path.isdir(self.place.opt) or (os.path.lexists(self.place.pending) and self.pending() is None):
            return
        if os.path.lexists(self.place.before_previous) and shutil.disk_usage(self.place.opt).free < THIRD_ROOM:
            files.remove(self.place.before_previous)
        keep = self.in_use()
        for name in os.listdir(self.place.opt):
            path = self.place.of(name)
            if name in ("current", "previous", "before_previous", "pending") or name in keep or os.path.islink(path):
                continue
            if os.path.isdir(path):
                shutil.rmtree(path, ignore_errors=True)
            else:
                files.remove(path)
            log(f"removed {name}")

    def status_lines(self):
        name = self.place.component
        lines = [f"{name} current: {self.current() or '-'}", f"{name} previous: {self.previous() or '-'}",
                 f"{name} before_previous: {self.before_previous() or '-'}"]
        if self.place.overlay:
            why = skipped(self.paths, self.place)
            lines.append(f"{name} in use: {'the one of the OS' if why or not self.current() else 'current'}"
                         f"{f' ({why})' if why else ''}")
        else:
            lines.append(f"service: {'active' if self.carrier.active() else 'inactive'}")
            if os.path.exists(self.paths.crash):
                lines.append(f"crash record: {self.paths.crash}")
            if os.path.lexists(self.paths.restart_hold):
                lines.append(f"restart hold: {self.paths.restart_hold}")
        return lines + self.unfinished_lines()

    def _there(self, revision):
        return bool(revision) and revision != self.current() and os.path.isdir(self.place.of(revision))

    # Where a rollback goes: the previous installation, or None for the one of the OS when an own one is installed
    # with none before it.
    def back_target(self):
        if self._there(self.previous()):
            return self.previous()
        if self.has_base() and self.current():
            return None
        raise Refused("NO_PREVIOUS", "no previous installation")

    # Where a rollback may go besides back_target, as there.
    def third_target(self):
        third = self.before_previous()
        if self._there(third) and third != self.previous():
            return third
        if self.has_base() and self.current() and self._there(self.previous()):
            return None
        raise Refused("NO_PREVIOUS", "no installation before the previous one")

    # back_target, or with revision the one of the two targets it names.
    def target_of(self, revision=None):
        if revision is None:
            return self.back_target()
        for target in (self.back_target, self.third_target):
            try:
                to = target()
            except Refused:
                continue
            if revision == (to or self.bundled().get("revision")):
                return to
        raise Refused("UNKNOWN_REVISION", f"no kept installation {revision} of {self.place.component}")


class HostInstaller(Installer):
    """The host itself under /opt/mowbite-host, the seed in the rootfs without current. A switch only writes pending
    and current; the process ends after it and mowbite_boot tries the new one at the next start, going back when it
    does not confirm itself (confirm). The command line takes what is confirmed."""

    def __init__(self, paths):
        super().__init__(paths, paths.host, carrier.Nothing(), None)
        self.hold = False

    # revision None: back to the seed. broker: the new one confirms only once connected. by_hand_from: a rollback
    # by hand away from that revision.
    def switch(self, revision, broker=False, by_hand_from=None):
        before = self.current()
        files.write_json(self.place.pending, {"to": revision or "", "from": before or "", "broker": broker,
                                              "by_hand_from": by_hand_from or "", "tried": False})
        if revision:
            files.set_link(self.place.current, revision)
        else:
            files.remove(self.place.current)
            files.sync_dir(self.place.opt)
        log(f"host: current -> {revision or 'the seed'}, it starts at the next start of mowbite-host")

    # mowbite_boot goes back before the host starts.
    def recover(self, start_stopped=False):
        return None

    # The pending record when the switch to the running library ends well here (previous -> the one before), else
    # None. running: the folder of the library this process runs.
    def confirm(self, running):
        pending = self.pending()
        to = (pending or {}).get("to") or None
        if pending is None or to != self.current() or running != (self.place.of(to) if to else self.paths.host_seed):
            return None
        before = pending.get("from") or None
        if before and before != to:
            files.set_link(self.place.previous, before)
        elif os.path.lexists(self.place.previous):
            files.remove(self.place.previous)
        self._clear_pending()
        return pending

    def has_base(self):
        return True

    # mowbite_boot knows two installations.
    def third_target(self):
        raise Refused("NO_PREVIOUS", "the host keeps no third installation")

    # The seed in the rootfs.
    def bundled(self):
        return files.read_json(os.path.join(self.paths.host_seed, "bundle.json")) or {}

    def status_lines(self):
        lines = [f"host current: {self.current() or '- (the seed)'}", f"host previous: {self.previous() or '-'}"]
        return lines + self.unfinished_lines()
