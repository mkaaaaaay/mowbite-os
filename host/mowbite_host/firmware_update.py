"""The part of updater.Updater for the firmware of the boards of a Tron: one board per firmware.update, only with
confirm, never by itself.

programs/mcu_flash.py alone knows and writes the firmware. A board cut off while it is written has no program, so the
host never ends that program: it runs in a unit of its own, and only its status tells how it goes and whether the
boards are whole (intact). What the exit code or the last flash says counts for nothing beside that.

A flash: the gate (as for a kernel), the firmware hold (firmware_hold.py) on the disk, a kept MowBite OS that does not
know it removed, MowBite OS stopped, the flash, MowBite OS started again. The mower stays held until the OS has seen
the new firmware work: every board tells its version, the link carries no errors, STOP was pressed and released once;
for the RTK board positions come instead of STOP. Only then the host removes the hold. A flash that failed removes one
it closed itself when the boards are whole.

The job is kept in firmware.json over a restart of the host or the mower: {board, to, before {board: version}, own,
run, stage, reason, prior, t}. stage write: mcu_flash.py is on its way; settle: it listens which boards are whole, after
a state of it that could not be read; test: the OS judges the new firmware; locked: the hold stands for reason, until
the same board is written again or the test is asked for again.
"""
import json
import os
import re
import sys
import time

from mowbite_host import Aborted, Refused, compat, files, firmware_hold, gate

UNIT = "mowbite-firmware"
# The charge a flash needs (%).
BATTERY_MIN = 50
# mcu_flash.py is asked this often while it writes (s).
FOLLOW_EVERY = 1.0
# How long its unit has to begin, and how many answers in a row may fail before the board counts as cut off.
BEGIN_WAIT = 15.0
LOST_TRIES = 30
# How long the OS has to come up and tell of the boards after a flash, and then each step of the test (s).
START_WAIT = 300.0
TEST_WAIT = 180.0
# For positions the mower may have to be carried outdoors first.
POSITION_WAIT = 600.0
# The errors of mcu_flash.py as reasons for the app; every other one is WRITE_FAILED.
REASONS = {"NO_IMAGE": "NO_FIRMWARE", "BAD_IMAGE": "NO_FIRMWARE", "HALF_WRITTEN": "FIRMWARE_LOCKED",
           "UNKNOWN_LINE": "BOARD_SILENT", "NO_ANSWER": "BOARD_SILENT", "NO_VERSION": "BOARD_SILENT"}
# The driver knows the firmware by its list or by the measurement of the owner (firmware_source of hw/capabilities).
SOURCES = ("listed", "measured")
# Boards the driver of the mower tells of; the RTK board comes from its own driver.
DRIVER_BOARDS = ("chassis", "cutter")
BOARDS = ("rtk", *DRIVER_BOARDS)
# Where the installed OS lists the firmware its driver drives with, and that line; an empty list takes every one.
PLATFORM_PATH = "install/platform_tron/share/platform_tron/platform.yaml"
LISTED = r"^ *{}_firmware: *\[(.*)\]"


def _number(version):
    try:
        return tuple(int(part) for part in version.split("."))
    except (AttributeError, ValueError):
        return ()


class FirmwareUpdates:
    def _firmware_init(self):
        # Called with the state for the app after every change.
        self.on_firmware = lambda state: None
        self._firmware_job = files.read_json(self.paths.firmware_pending)
        self._firmware_last = self.state.setdefault("firmware", None)
        # {phase, percent, round, reason, ends_at} while a job moves; the last answer of status and scan.
        self._firmware_phase = None
        self._firmware_status = None
        self._firmware_offers = None
        # The state file of mcu_flash.py as it was when status was asked last.
        self._firmware_looked = None
        # When the test began to wait, and since when for which step once the OS told of the boards (monotonic).
        self._test_from = None
        self._test_seen = None
        self._test_step = None
        # The start of the step the app was told last.
        self._test_told = None
        # Answers of status in a row that failed while the last one said running.
        self._firmware_lost = 0

    def _firmware_there(self):
        return self._tron() and os.path.isfile(self.paths.mcu_flash)

    # An answer of mcu_flash.py, None without one.
    def _mcu(self, step):
        try:
            _, out, err = self.run([sys.executable, "-I", self.paths.mcu_flash, step], timeout=60)
            answer = json.loads(out.strip().splitlines()[-1])
        except (OSError, ValueError, IndexError) as error:
            print(f"firmware: {step}: {error}", flush=True)
            return None
        if not isinstance(answer, dict) or "error" in answer and "intact" not in answer and step != "status":
            print(f"firmware: {step}: {err or answer}", flush=True)
            return None
        return answer

    # The answer of status, None for one that does not say whether the boards are whole.
    def _mcu_status(self):
        answer = self._mcu("status")
        if answer is None or not isinstance(answer.get("intact"), bool):
            return None
        self._firmware_status = answer
        return answer

    def firmware_writing(self):
        job, status = self._firmware_job, self._firmware_status
        if job and job.get("stage") in ("write", "settle"):
            return True
        return bool(status) and status.get("state") == "running"

    def _firmware_note(self, job):
        with self._lock:
            self._firmware_job = job
            if job is None:
                files.remove(self.paths.firmware_pending)
                files.sync_dir(self.paths.var)
            else:
                os.makedirs(self.paths.var, mode=0o700, exist_ok=True)
                files.write_json(self.paths.firmware_pending, job)

    def _firmware_tell(self, phase=None, percent=None, round=None, reason=None,  # noqa: A002 - as the app names it
                       ends_at=None):
        self._firmware_phase = phase and {"phase": phase, "percent": percent, "round": round, "reason": reason,
                                          "ends_at": ends_at}
        self.on_firmware(self.firmware())

    # The result of a flash for the app, and its event.
    def _firmware_end(self, job, result, reason=None):
        status = self._firmware_status or {}
        before = (job.get("before") or {}).get(job["board"]) or status.get("from")
        self._firmware_last = {"board": job["board"], "from": before, "to": job["to"], "result": result,
                               "reason": reason, "t": int(time.time())}
        with self._lock:
            self.state["firmware"] = self._firmware_last
            self._save_or_log()
        if result == "done":
            self.on_event({"type": "FIRMWARE_UPDATED", "board": job["board"], "from": before, "to": job["to"],
                           "severity": "info", "resume": "auto"})
        elif result == "failed":
            self.on_event({"type": "FIRMWARE_FAILED", "board": job["board"], "reason": reason, "severity": "error",
                           "resume": "user"})

    # --- the state for the app ---

    # firmware.get and mowbite/host/firmware; None on a mower without mcu_flash.py.
    def firmware(self):
        if not self._firmware_there():
            return None
        if self._firmware_offers is None:
            self._firmware_offers = (self._mcu("scan") or {}).get("boards") or []
        told = firmware_hold.seen(self.paths).get("boards")
        told = told if isinstance(told, dict) else {}
        boards = []
        for board in BOARDS:
            running = told.get(board) if isinstance(told.get(board), str) else None
            newer = self._offer(board, running)
            boards.append({"board": board, "running": running,
                           "offered": newer["version"] if newer and newer.get("found") else None,
                           "missing": bool(newer) and not newer.get("found")})
        job, moves = self._firmware_job, self._firmware_phase
        return {"boards": boards,
                "job": {"board": job["board"], "to": job["to"], **moves} if job and moves else None,
                "locked": self._firmware_locked(), "last": self._firmware_last}

    # locked: board null when any of them may be the one that is not whole.
    def _firmware_locked(self):
        if not firmware_hold.closed(self.paths):
            return None
        job = self._firmware_job or {}
        return {"board": firmware_hold.read(self.paths).get("board"), "reason": job.get("reason")}

    # The entry of scan to offer the board that runs running: a newer one, under the hold also the same once more. A
    # silent board gets one only under the hold, and of several lines the one that was on its way or that it ran last.
    def _offer(self, board, running):
        there = [one for one in self._firmware_offers or [] if one.get("board") == board]
        again = firmware_hold.closed(self.paths) and self._firmware_may(board)
        if running is not None:
            there = [one for one in there if not one.get("series") or running.startswith(one["series"] + ".")]
        elif len(there) > 1:
            hold = firmware_hold.read(self.paths)
            ran = hold.get("board") == board and hold.get("to") or (self.state.get("boards") or {}).get(board)
            there = [one for one in there if one.get("series") and str(ran).startswith(one["series"] + ".")]
        if len(there) != 1 or not again and (running is None or _number(there[0]["version"]) <= _number(running)):
            return None
        return there[0]

    # The last version each board told, over the time in which it tells none.
    def _remember_boards(self):
        told = firmware_hold.seen(self.paths).get("boards")
        told = {board: version for board, version in told.items() if board in BOARDS and version
                and isinstance(version, str)} if isinstance(told, dict) else {}
        with self._lock:
            known = self.state.get("boards") or {}
            if {**known, **told} != known:
                self.state["boards"] = {**known, **told}
                self._save_or_log()

    # Whether the hold that stands, if any, leaves this board to be written.
    def _firmware_may(self, board):
        return not firmware_hold.closed(self.paths) or firmware_hold.read(self.paths).get("board") in (None, board)

    # Whether the driver of the installed OS drives with version on board: with one it does not know the mower would
    # stand until another OS comes. The RTK board has no list.
    def _os_drives(self, board, version):
        if board not in DRIVER_BOARDS:
            return True
        try:
            with open(os.path.join(self.paths.os.current, PLATFORM_PATH), encoding="utf-8") as f:
                line = re.search(LISTED.format(board), f.read(), re.MULTILINE)
        except (OSError, ValueError):
            return False
        listed = re.findall(r"[0-9.]+", line[1]) if line else None
        return listed is not None and (not listed or version in listed)

    # --- firmware.update ---

    def update_firmware(self, board, confirm=False):
        with self._lock:
            if not self._firmware_there():
                raise Refused("UNSUPPORTED", "the boards of this mower take no firmware over the app")
            if board not in BOARDS:
                raise Refused("INVALID", f"board is one of {', '.join(BOARDS)}")
            if confirm is not True:
                raise Refused("FIRMWARE_CONFIRM_NEEDED", "the mower stands meanwhile: only with confirm")
            if not self._firmware_may(board):
                raise Refused("FIRMWARE_LOCKED", "the firmware of another board is not finished")
            if self.busy():
                raise Refused("BUSY", "an update runs")
            if not compat.knows_firmware_hold(self._running_meta()):
                raise Refused("OS_TOO_OLD", "MowBite OS does not know the firmware hold")
            # The host of the base system runs when the installed one does not start. A board not finished yet is
            # written all the same.
            if not firmware_hold.closed(self.paths) and not firmware_hold.known_to(self.paths.host_seed):
                raise Refused("BASE_TOO_OLD", "the host of the base system does not know the firmware hold")
            self._refuse_open_switches(self._kernel_look(fresh=True) or {})
            if self._kernel_probe() or self._base_on_trial() or self.kernel_on_trial():
                raise Refused("BUSY", "a kernel or a base system is on trial")
            self._firmware_offers = None
            entry = next(one for one in self.firmware()["boards"] if one["board"] == board)
            to = entry["offered"]
            if entry["missing"]:
                raise Refused("NO_FIRMWARE", "the file of the newer firmware is not on this mower")
            if to is None:
                if entry["running"] is None:
                    raise Refused("BOARD_SILENT", f"{board} does not tell its version")
                raise Refused("FIRMWARE_NEWEST", f"{board} runs the newest firmware")
            if not self._os_drives(board, to):
                raise Refused("OS_TOO_OLD", f"the driver of MowBite OS does not know {board} {to}")
            before = {one["board"]: one["running"] for one in self.firmware()["boards"] if one["running"]}
            if firmware_hold.closed(self.paths) and not firmware_hold.proof_of(
                    self.paths, firmware_hold.read(self.paths).get("id")):
                # Told before the last flash: no longer what the boards have to tell.
                before = {}
            self._run("firmware", lambda: self._flash(board, to, before))

    # Why the gate of a flash is closed. Under the firmware hold nothing moves: what the OS cannot tell of a silent
    # board does not close it, what is known and speaks against it does.
    def _firmware_closed(self):
        if not firmware_hold.closed(self.paths):
            return self._restart_closed(BATTERY_MIN) or self._ask_hold(True)
        state, _, started = self.carrier.show()
        if state not in ("active", "inactive", "failed"):
            return "BUSY", "MowBite OS is starting or stopping"
        why = self._closed(False, state == "active", gate.off(self.paths, started) is not None, contacts=False)
        power = self.power()
        if why is None and state == "active" and power is not None and self.boards_heard():
            return self._power_closed(power, BATTERY_MIN)
        return why

    def _flash(self, board, to, before):
        prior = self._firmware_job
        job = {"board": board, "to": to, "before": before, "own": False, "run": None, "stage": "write", "reason": None,
               "prior": None, "t": int(time.time())}
        held = None
        try:
            with self._lock:
                self._firmware_job = {**job, "stage": "gate"}
            self._firmware_tell("gate")
            self._wait_restart_gate(self._firmware_closed, lambda reason, at, fields:
                                    self._firmware_tell("gate", reason=reason))
            with self._lock:
                self._check_abort()
                job["own"] = not firmware_hold.closed(self.paths)
                if prior and not job["own"] and prior["stage"] != "write":
                    job["prior"] = {**prior, "prior": None}
                status = self._mcu_status() or {}
                job["run"] = status.get("run")
                if job["run"] is None:
                    raise Refused("INTERNAL", "mcu_flash.py does not answer")
                held = firmware_hold.read(self.paths)
                firmware_hold.close(self.paths, board, to, status.get("unsure") is not False)
                self._firmware_note(job)
            self._drop_blind(job)
        except (Refused, Aborted, OSError) as why:
            self._flash_not_begun(job, prior, why, held)
            return
        # The firmware hold stands: that of the update would only outlast it.
        self._firmware_tell("stopping")
        try:
            self.carrier.stop()
            files.remove(self.paths.hold)
            self._holding = False
            self._begin_flash(board)
        except (Refused, OSError) as why:
            print(f"firmware: {board} is not written: {why}", flush=True)
        self._follow_flash()

    # Without them gone no board is written, but one that is not finished yet: that OS was there before as well.
    def _drop_blind(self, job):
        try:
            self.installer.drop_blind()
        except OSError as why:
            if job["own"]:
                raise
            print(f"firmware: an older MowBite OS stays: {why}", flush=True)

    # Nothing was written: the hold and the job are as before. held: what the hold said, None when it was not touched.
    def _flash_not_begun(self, job, prior, why, held):
        reason = "ABORTED" if isinstance(why, Aborted) else getattr(why, "reason", "INTERNAL")
        print(f"firmware: {job['board']}: {reason}: {why}", flush=True)
        if job["own"]:
            firmware_hold.open_again(self.paths)
        try:
            if held is not None and not job["own"]:
                firmware_hold.close(self.paths, held.get("board"), held.get("to"))
            self._firmware_note(prior)
        except OSError as error:
            print(f"firmware: {self.paths.firmware_pending}: {error}", flush=True)
        self._release_hold()
        self._firmware_end(job, "refused", reason)
        self._firmware_tell()

    # In a unit of its own, which a restart of the host leaves alone and a stop of the mower waits for.
    def _begin_flash(self, board):
        code, _, err = self.run(["systemd-run", f"--unit={UNIT}", "--collect", "-p", "TimeoutStopSec=300",
                                 "-p", "RequiresMountsFor=/userdata", sys.executable, "-I", self.paths.mcu_flash,
                                 "flash", board])
        if code != 0:
            raise Refused("INTERNAL", f"systemd-run: {err or code}")

    # Until mcu_flash.py has ended, however long it takes; then what became of the board. Also the way on of a host that
    # starts while it writes.
    def _follow_flash(self):
        job = self._firmware_job
        begin = time.monotonic() + BEGIN_WAIT
        lost = 0
        while True:
            status = self._mcu_status()
            lost = 0 if status else lost + 1
            if status and status["state"] == "running":
                total, done = status.get("total"), status.get("done")
                percent = min(100, done * 100 // total) if total and done is not None else None
                self._firmware_tell(status.get("phase") or "connect", percent, status.get("round"))
            elif status and status.get("run") != job["run"]:
                break
            elif (time.monotonic() >= begin if status else lost >= LOST_TRIES) and self._unit_ended():
                # Not begun, or without an answer: then only its unit tells whether something is on the port still.
                break
            time.sleep(FOLLOW_EVERY)
        if status is None:
            self._firmware_status = None
        try:
            self._flash_ended(job, status)
        except Exception as error:
            # A full disk: the hold from before the flash stands. The next start of the host looks at the flash again.
            print(f"firmware: {type(error).__name__}: {error}", flush=True)
            self._firmware_job = {**job, "stage": "locked", "reason": "INTERNAL"}
            self._start_after_flash()
            self._firmware_tell()

    # Inactive or unknown; a systemctl that does not answer says neither.
    def _unit_ended(self):
        return self.run(["systemctl", "is-active", "--quiet", UNIT])[0] in (3, 4)

    # intact alone decides whether the hold may go; mcu_flash.py names the board that is not whole. MowBite OS starts
    # before the job changes: a host that ends in between comes here again.
    def _flash_ended(self, job, status):
        ran = bool(status) and status.get("run") != job["run"]
        intact = bool(status) and status["intact"]
        done = ran and status["state"] == "done"
        if done and intact:
            job.update(stage="test", reason=None)
            self._firmware_test(job)
            return
        if done:
            reason = "BOARD_SILENT"
        elif not ran:
            reason = "INTERNAL"
        else:
            reason = REASONS.get(status.get("error") if status else None, "WRITE_FAILED")
        if status:
            print(f"firmware: {job['board']}: {status['state']}, {status.get('error')}: {status.get('message')}",
                  flush=True)
        if intact and job["own"]:
            firmware_hold.open_again(self.paths)
            after = None
        elif intact and job.get("prior"):
            # As before this flash: what was open then is still to be tested.
            after = {**job["prior"], "stage": "locked"}
            firmware_hold.close(self.paths, after["board"], after["to"])
        else:
            if status and not intact:
                board = status.get("half")
            else:
                board = None if firmware_hold.every(self.paths) else job["board"]
            firmware_hold.close(self.paths, board, job["to"] if board == job["board"] else None, board != job["board"])
            # Whole and not written: which version the board has to tell is not known.
            after = {**job, "to": None if intact else job["to"], "stage": "locked", "reason": reason, "prior": None}
        self._start_after_flash()
        self._firmware_note(after)
        self._firmware_end(job, "failed", reason)
        self._firmware_tell()

    # The OS judges the firmware from now on: a new id, so that nothing it saw before counts.
    def _firmware_test(self, job):
        firmware_hold.close(self.paths, job["board"], job["to"])
        self._firmware_tell("starting")
        self._start_after_flash()
        self._test_from, self._test_seen, self._test_step = time.monotonic(), None, None
        self._firmware_note({**job, "stage": "test", "reason": None})

    def _start_after_flash(self):
        if firmware_hold.refuses(self.paths, self._running_meta()):
            print(f"firmware: {firmware_hold.BLIND}: it stays off", flush=True)
        elif not self.carrier.active() and not self.carrier.start():
            print("firmware: MowBite OS did not start", flush=True)

    # --- the main loop ---

    def firmware_due(self):
        if not self._firmware_there():
            return
        if firmware_hold.closed(self.paths) and self.carrier.active() and firmware_hold.refuses(
                self.paths, self._running_meta()) and not self._working:
            print("firmware: the OS that runs does not know the firmware hold that stands: stopped", flush=True)
            self.carrier.stop()
        if self._working:
            return
        self._remember_boards()
        self._look_at_boards()
        job = self._firmware_job
        if job and job["stage"] != "write" and not firmware_hold.closed(self.paths):
            # Cut off after the hold went, before the job did.
            self._firmware_note(None)
            if job["stage"] == "test":
                self._firmware_end(job, "done")
            self._firmware_tell()
        elif job and job["stage"] == "write":
            self._begin("firmware", self._follow_flash)
        elif job and job["stage"] == "settle":
            self._begin("firmware", self._settle)
        elif job and job["stage"] == "test":
            self._judge_firmware(job)

    # A flash by hand counts like one of the host: the hold closes as soon as a board is not whole.
    def _look_at_boards(self):
        try:
            looked = os.stat(self.paths.mcu_state).st_mtime_ns
        except OSError:
            looked = 0
        running = (self._firmware_status or {}).get("state") == "running"
        settled = self._firmware_status and (self._firmware_status["intact"] or firmware_hold.closed(self.paths))
        if looked == self._firmware_looked and not running and settled:
            return
        status = self._mcu_status()
        self._firmware_lost = 0 if status else self._firmware_lost + 1
        if status is None:
            if self._firmware_lost >= LOST_TRIES:
                # What it said last holds no longer: a running for good would close every update.
                self._firmware_status = None
            return
        if not status["intact"]:
            half = status.get("half")
            if not firmware_hold.closed(self.paths):
                print(f"firmware: {half or 'a board'} is not whole: the mower is held", flush=True)
                firmware_hold.close(self.paths, half, status.get("to") if half == status.get("board") else None, True)
            elif not (self._firmware_may(half) if half else firmware_hold.every(self.paths)):
                # Another board than the hold names, or any: all have to be left to be written.
                firmware_hold.close(self.paths, None, None)
        self._firmware_looked = looked
        self._firmware_tell(**self._firmware_phase or {})

    # firmware.stop_test: the test once more, also for a hold whose job is lost; not while a board is not whole. When
    # only a state of mcu_flash.py that could not be read speaks against it, that is settled first.
    def test_firmware(self):
        with self._lock:
            if not self._firmware_there():
                raise Refused("UNSUPPORTED", "the boards of this mower take no firmware over the app")
            if not firmware_hold.closed(self.paths):
                raise Refused("FIRMWARE_NOT_LOCKED", "no firmware waits for its test")
            if self.busy():
                raise Refused("BUSY", "an update runs")
            status = self._mcu_status()
            unsure = status is not None and status.get("unsure") is True
            if status is None or not status["intact"] and not unsure:
                raise Refused("FIRMWARE_LOCKED", "a board is not whole: write its firmware again")
            job = {"board": firmware_hold.read(self.paths).get("board"), "to": None, "before": {}, "own": True,
                   "run": None, "prior": None, "t": int(time.time())}
            if not unsure:
                self._firmware_test(self._firmware_job or job)
                return
            state, _, started = self.carrier.show()
            if state not in ("active", "inactive", "failed"):
                raise Refused("BUSY", "MowBite OS is starting or stopping")
            why = self._closed(False, state == "active", gate.off(self.paths, started) is not None, contacts=False)
            if why:
                raise Refused(*why)
            # Any board may have been written, and with anything.
            firmware_hold.close(self.paths, None, None)
            self._firmware_note({**job, "board": None, "stage": "settle", "reason": None})
            self._begin("firmware", self._settle)

    # Nothing is written: with MowBite OS stopped mcu_flash.py listens whether every board tells its version. Then the
    # whole test, for a board nobody knows.
    def _settle(self):
        job = self._firmware_job
        heard = status = None
        try:
            self._firmware_tell("stopping")
            self.carrier.stop()
            self._firmware_tell("connect")
            heard = self._mcu("settle")
            status = self._mcu_status()
        except Exception as why:
            print(f"firmware: the boards are not listened to: {type(why).__name__}: {why}", flush=True)
        try:
            if heard and heard.get("intact") is True and status and status["intact"]:
                self._firmware_test(job)
                return
            reason = "BOARD_SILENT" if heard and heard.get("silent") else "INTERNAL"
            print(f"firmware: not settled: {heard}", flush=True)
            job = {**job, "stage": "locked", "reason": reason}
            self._start_after_flash()
            self._firmware_note(job)
        except Exception as error:
            # Never again and again with MowBite OS stopped.
            print(f"firmware: {type(error).__name__}: {error}", flush=True)
            job = self._firmware_job = {**job, "stage": "locked", "reason": "INTERNAL"}
            self._start_after_flash()
        self._firmware_end(job, "failed", job["reason"])
        self._firmware_tell()

    def _judge_firmware(self, job):
        now = time.monotonic()
        if self._test_from is None:
            self._test_from = now
        proof = firmware_hold.proof_of(self.paths, firmware_hold.read(self.paths).get("id"))
        why, reason, waits = self._unproven(job, proof, firmware_hold.every(self.paths))
        if why is None:
            # The OS cannot see a flash that was cut: the last word is that of mcu_flash.py.
            status = self._mcu_status()
            if status is None:
                why, reason, waits = "mcu_flash.py does not answer", "INTERNAL", "check"
            elif not status["intact"]:
                why, reason, waits = "a board is not whole", "WRITE_FAILED", None
        if why is None:
            firmware_hold.open_again(self.paths)
            self._firmware_note(None)
            self._firmware_end(job, "done")
            self._firmware_tell()
            return
        # Only once every board tells its version there is something for the owner to press; each step has its time.
        limit = POSITION_WAIT if reason == "NO_POSITION" else TEST_WAIT
        if waits != "starting" and self._test_step != reason:
            self._test_step, self._test_seen = reason, now
        late = now - self._test_from >= START_WAIT if self._test_seen is None else now - self._test_seen >= limit
        if waits is None or late:
            print(f"firmware: {job['board']} is not proven: {why}", flush=True)
            self._firmware_note({**job, "stage": "locked", "reason": reason})
            self._firmware_end(job, "failed", reason)
            self._firmware_tell()
            return
        # What keeps the step from going on, for the app.
        hint = "NO_POSITION" if reason == "NO_POSITION" else None
        if waits == "stop_test" and proof.get("stop") == "waiting":
            hint = "EMERGENCY"
        shown = self._firmware_phase or {}
        if (shown.get("phase"), shown.get("reason"), self._test_told) != (waits, hint, self._test_seen):
            self._test_told = self._test_seen
            ends_at = None if waits == "starting" else int(time.time() + self._test_seen + limit - now)
            self._firmware_tell(waits, reason=hint, ends_at=ends_at)

    # What is missing of the proof: (text, the reason once its time is over, the phase it waits in, None when no waiting
    # mends it); three times None when it is whole. every: as in firmware_hold.py.
    @staticmethod
    def _unproven(job, proof, every):
        boards = proof.get("boards") if isinstance(proof.get("boards"), dict) else {}
        before = job.get("before") or {}
        # Others the driver tells of, like that of the battery, take no firmware here and may be silent.
        needed = {*DRIVER_BOARDS, *(one for one in BOARDS if one in boards), *before,
                  *(one for one in (job["board"],) if one)}
        silent = sorted(one for one in needed if not isinstance(boards.get(one), str) or not boards[one])
        if silent:
            return f"{', '.join(silent)} tells no version", "BOARD_SILENT", "starting"
        for board in needed:
            expected = job["to"] if board == job["board"] else before.get(board)
            if expected and boards[board] != expected:
                return f"{board} tells {boards[board]}, not {expected}", "WRITE_FAILED", None
        if proof.get("source") not in SOURCES:
            return f"the driver does not know the firmware: {proof.get('source')}", "WRITE_FAILED", "check"
        if (every or job["board"] != "rtk") and proof.get("stop") != "released":
            return "STOP was not pressed and released", "STOP_TEST", "stop_test"
        if (every or job["board"] == "rtk") and proof.get("positions") is not True:
            return "the RTK board tells no positions", "NO_POSITION", "check"
        if proof.get("link") is not True:
            return f"the link has errors: {proof.get('link_fault')}", "WRITE_FAILED", "check"
        return None, None, None
