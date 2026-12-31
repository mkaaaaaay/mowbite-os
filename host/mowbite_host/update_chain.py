"""All updates one after the other (update.start_all): the app asks once, then the host goes on by itself, over its own
restart and those of the mower, whether an app is open or not. Each part goes the way of update.start, with its gate."""
import os
import time

from mowbite_host import Refused, gate
from mowbite_host.base_update import BASE
from mowbite_host.kernel_update import KERNEL

# A new host may be needed for what comes after it, a new base system for the kernel. What does not fit yet is looked
# at again after each part: an OS that needs a newer base system goes in after that one.
ORDER = ("host", "app", "os", BASE, KERNEL)
# Reasons of a gate that stayed closed for its whole wait: it would for the parts after it as well.
CLOSED = ("BATTERY_LOW", "BUSY", "EMERGENCY", "FIRMWARE_LOCKED", "JOB_OPEN", "KERNEL_CRASH", "NOT_CHARGING",
          "NO_DOCK_CONTACT", "NO_HOLD", "SCHEDULED_START", "UNFINISHED")
# A part cut off without a result (power cut) begins again this often in all.
MAX_TRIES = 2
# s after its last step a chain is over: a mower switched on again days later installs nothing by itself.
FORGET = 24 * 3600.0


class UpdateChain:
    # chain of update.json: {t, step_t, before, reason, ended, parts [{id, revision, state, reason, tries}]}; before:
    # the last result when the running part began. None without one.
    def _chain_init(self):
        self.state.setdefault("chain", None)
        # Since when (monotonic) the next part is refused with BUSY.
        self._chain_busy = None

    def chain_runs(self):
        chain = self.state["chain"]
        return chain is not None and not chain["ended"]

    # chain of update.status.
    def _chain_shown(self):
        chain = self.state["chain"]
        return chain and {"running": not chain["ended"], "t": chain["t"], "reason": chain["reason"],
                          "parts": [{key: part[key] for key in ("id", "revision", "state", "reason")}
                                    for part in chain["parts"]]}

    # Whether something is left to install, None while nobody knows: the last search did not reach the releases. A
    # blocked revision does not count, nothing would come of it.
    def updates_open(self):
        with self._lock:
            if self.chain_runs() or self.busy():
                return True
            found = [self._chain_available(component) for component in ORDER]
            if any(available and not available["blocked"] for available in found):
                return True
            searching = self.net is not None and self.net.busy()
            known = (self.state["origin"]["last"] or {}).get("result") == "ok"
            return False if known and not searching else None

    def start_chain(self, confirm=False):
        with self._lock:
            if self.chain_runs() or self.busy() or os.path.lexists(self.paths.host.pending):
                raise Refused("BUSY", "an update runs")
            self._refuse_firmware_hold()
            chain = {"t": int(time.time()), "step_t": int(time.time()), "before": None, "reason": None, "ended": False,
                     "parts": []}
            self._chain_add(chain)
            if not chain["parts"] and not (self.net and self.net.busy()):
                raise Refused("NO_NEWER", "no newer revision found in the inbox or from the net")
            if confirm is not True and self._tron():
                raise Refused("KERNEL_CONFIRM_NEEDED", "the updates restart the mower: only with confirm")
            self._chain_busy = None
            before, self.state["chain"] = self.state["chain"], chain
            try:
                # Only a chain on the disk outlasts the restarts.
                self._save()
            except BaseException:
                self.state["chain"] = before
                raise
        self._changed()

    # The parts there are now and were not before. A blocked revision stays out, one that only does not fit yet has no
    # time in blocked.
    def _chain_add(self, chain):
        known = {part["id"] for part in chain["parts"]}
        for component in ORDER:
            available = self._chain_available(component) if component not in known else None
            if available and not (available["blocked"] and available["blocked"].get("t")):
                chain["parts"].append({"id": component, "revision": available["revision"], "state": "waiting",
                                       "reason": None, "tries": 0})
        chain["parts"].sort(key=lambda part: ORDER.index(part["id"]))

    def _chain_available(self, component):
        if component == KERNEL and self._kernel_there() is None or component == BASE and self._base_there() is None:
            return None
        return self._available(component, self.platform())

    # Under the lock; reason: why it ends before its last part.
    def _chain_end(self, reason=None):
        self.state["chain"].update(ended=True, reason=reason)
        self._chain_noted()

    def _chain_noted(self):
        self.state["chain"]["step_t"] = int(time.time())
        self._save_or_log()

    # update.abort between two parts; whether there was a chain to end.
    def _chain_abort(self):
        if not self.chain_runs() or self.busy():
            return False
        self._chain_end("ABORTED")
        return True

    # From the main loop: the result of the part that ended, then the next one.
    def chain_due(self):
        if not self.chain_runs():
            return
        with self._lock:
            if self.busy() or gate.unfinished(self.paths) or self._kernel_probe():
                return
            chain = self.state["chain"]
            before = _seen(chain)
            self._chain_step(chain)
            changed = _seen(chain) != before
        if changed:
            self._changed()

    def _chain_step(self, chain):
        running = next((part for part in chain["parts"] if part["state"] == "running"), None)
        if running is not None:
            self._chain_result(chain, running)
            return
        if self.clock_ok() and time.time() - chain["step_t"] > FORGET:
            self._chain_end("INTERRUPTED")
            return
        # What is still on its way belongs to it.
        if self.net and self.net.busy():
            return
        self._chain_add(chain)
        left = [(part, self._chain_available(part["id"])) for part in chain["parts"] if part["state"] == "waiting"]
        for part, available in left:
            if available and not available["blocked"]:
                self._chain_begin(chain, part, available["revision"])
                return
        # Without a revision that is still newer there is nothing to tell of it.
        chain["parts"] = [part for part in chain["parts"] if part["state"] != "waiting"
                          or self._chain_available(part["id"])]
        for part, available in left:
            if available:
                part.update(state="refused", reason=available["blocked"]["reason"])
        self._chain_end()

    def _chain_begin(self, chain, part, revision):
        # On the disk before it begins, so its result is found after a restart.
        part.update(revision=revision, state="running", tries=part["tries"] + 1)
        chain["before"] = self.state["last"]
        self._chain_noted()
        try:
            if part["id"] == KERNEL:
                self.start_kernel(revision, confirm=True)
            elif part["id"] == BASE:
                self.start_base(revision, confirm=True)
            else:
                self.start(part["id"], revision)
            self._chain_busy = None
        except Refused as why:
            if why.reason != "BUSY":
                part.update(state="refused", reason=why.reason)
                self._chain_noted()
                return
            # A trial or a switch that ends by itself.
            part.update(state="waiting", tries=part["tries"] - 1)
            now = time.monotonic()
            self._chain_busy = self._chain_busy or now
            if now - self._chain_busy >= self.gate_wait:
                self._chain_end("BUSY")
            else:
                self._save_or_log()

    def _chain_result(self, chain, part):
        last = self.state["last"]
        if last is None or last == chain["before"] or last["component"] != part["id"]:
            again = part["tries"] < MAX_TRIES
            part.update(state="waiting" if again else "failed", reason=None if again else "INTERRUPTED")
            self._chain_noted()
            return
        part.update(state=last["result"], reason=last["reason"], revision=last["revision"])
        if last["result"] == "aborted":
            self._chain_end("ABORTED")
        elif last["result"] == "refused" and last["reason"] in CLOSED:
            self._chain_end(last["reason"])
        else:
            self._chain_noted()


# What the app sees of a chain, to tell a change of it.
def _seen(chain):
    return repr([(part["id"], part["revision"], part["state"]) for part in chain["parts"]] + [chain["ended"]])
