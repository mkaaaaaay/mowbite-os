"""host.power_off with leave_station: MowBite OS drives the mower off its station (undocking.start) and holds it there,
then the mower goes off. Whatever stops it before that drops it for good: it is never taken up again."""
import os
import threading
import time

from mowbite_host import Refused, compat, files
from mowbite_host.installer import HOLD_SECONDS

# s from the answer until the mower stands in front of the station at most, the announcement and a person who holds the
# way out for two minutes among them.
LEAVE_WAIT = 300.0
# An OS that tells nothing for so long (s) does not lead the way any more: restarted, or the broker is gone.
SILENT = 10.0
LOOK_EVERY = 0.5
# How long an OS that came back is asked to give up what it still has of it.
DROP_WAIT = 60.0


class Leaving:
    """updater: updater.Updater with its os_rpc; left() switches the mower off, held in front of the station;
    failed(reason, text) once it is dropped."""

    def __init__(self, paths, updater, left, failed):
        self.paths, self.updater, self.left, self.failed = paths, updater, left, failed
        self._thread = None
        self._since = 0.0

    # Until the mower goes off or MowBite OS has nothing of it any more.
    def busy(self):
        return self._thread is not None and self._thread.is_alive()

    # The answer of undocking.start, which began it; its refusal as Refused. follow() goes on from there.
    def begin(self, away):
        self._since = time.time()
        # Before the call: a host that ends in between drops it at its next start.
        os.makedirs(os.path.dirname(self.paths.leaving), exist_ok=True)
        files.write_new(self.paths.leaving, "")
        answer = self.updater.os_rpc.answer("undocking.start", {"client": "host", "owner": compat.HOLD_OWNER,
                                                                "hold_s": HOLD_SECONDS, "away": away})
        if answer is None:
            # It may have come through.
            self._start(self._drop)
            raise Refused("NOT_RUNNING", "MowBite OS does not answer")
        if "result" not in answer:
            files.remove(self.paths.leaving)
            error = answer.get("error") or {}
            data = error.get("data") or {}
            fields = {key: data[key] for key in ("state", "at") if key in data}
            raise Refused(data.get("reason") or "UNSUPPORTED", error.get("message") or "MowBite OS refused it",
                          **fields)
        return answer["result"]

    def follow(self):
        self._start(self._watch)

    # After a start of the host: what the one before had begun is dropped.
    def restore(self):
        if os.path.lexists(self.paths.leaving):
            self.failed("NOT_RUNNING", "mowbite-host started again while the mower left its station")
            self._start(self._drop)

    def _start(self, call):
        self._thread = threading.Thread(target=call, daemon=True)
        self._thread.start()

    def _watch(self):
        why = self._wait() or self.updater.held_in_front(self._since)
        if why is None:
            files.remove(self.paths.leaving)
            self.left()
            return
        self.failed(*why[:2])
        self._drop()

    # None once the mower stands in front of the station, else why it will not.
    def _wait(self):
        until = time.monotonic() + LEAVE_WAIT
        heard = time.monotonic()
        while time.monotonic() < until:
            time.sleep(LOOK_EVERY)
            state = self._asked()
            if state is None:
                if time.monotonic() - heard > SILENT:
                    return "NOT_RUNNING", "MowBite OS stopped answering while the mower left its station"
                continue
            heard = time.monotonic()
            leave = self._own(state)
            if leave is None:
                return "NOT_RUNNING", "MowBite OS started again while the mower left its station"
            if leave.get("step") == "left":
                return None
            if leave.get("step") != "leaving":
                return leave.get("reason") or "STOPPED", leave.get("message") or "The mower did not leave its station"
        return "TIMEOUT", f"the mower did not leave its station within {LEAVE_WAIT:.0f} s"

    def _asked(self):
        state = self.updater.os_rpc.call("system.hold", {})
        return state if isinstance(state, dict) else None

    # leave of system.hold where the host asked for it.
    @staticmethod
    def _own(state):
        leave = state.get("leave")
        return leave if isinstance(leave, dict) and leave.get("owner") == compat.HOLD_OWNER else None

    # Asks MowBite OS until it neither leaves nor holds for it any more.
    def _drop(self):
        until = time.monotonic() + DROP_WAIT
        while time.monotonic() < until:
            state = self._asked()
            if state is not None:
                if (self._own(state) or {}).get("step") == "leaving":
                    self.updater.os_rpc.call("undocking.abort", {"client": "host"})
                elif state.get("owner") == compat.HOLD_OWNER:
                    self.updater.os_rpc.release_hold()
                else:
                    break
            time.sleep(LOOK_EVERY)
        files.remove(self.paths.leaving)
