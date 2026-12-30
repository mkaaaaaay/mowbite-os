"""The kernel of a Tron: which one runs, whether the hardware MowBite OS needs came up under it, the
features only the MowBite kernel brings, and the one trial start into a MowBite kernel the installer wrote to recovery.
The rules come with the host (platform/tron/kernel/checks.json, features.json and update.json, copied in by pack.sh).

Kernel updates over the app go through kernel-write of the rootfs (Writer): boot keeps the fixed kernel the installer
wrote, recovery takes the one of the app, and a starter early in each start restarts into it while its selection
holds. The host never writes a partition itself.
"""
import functools
import json
import os

from mowbite_host import Refused, bundle, command, files, origin, trial

KINDS = ("mowbite", "vendor")
# What update.json of the platform sets when it is there; the same names go out as kernel.times of update.status.
# battery_min: the charge in % the gate of a kernel update asks for. expected_s: how long the restart into a new
# kernel takes. guide_after_s: from when the app says that the mower goes back by itself. battery_after_s: from when
# it asks for the battery to be taken off. check_s: how long after its start a kernel on trial has to be healthy.
LIMITS = {"battery_min": 50, "expected_s": 60, "guide_after_s": 180, "battery_after_s": 1080, "check_s": 600}
# Until this uptime (s) a missing check may be a driver that is still coming up.
SETTLE_S = 60
TIMES = ("expected_s", "guide_after_s", "battery_after_s", "check_s")
# Why the starter kept the fixed kernel, as KERNEL_FALLBACK names it; any other code of it is STARTER_ERROR.
STARTER_REASONS = {"SHA_MISMATCH": "SHA_MISMATCH", "COUNT_EXHAUSTED": "COUNT_EXHAUSTED", "NO_MODULES": "NO_MODULES",
                   "SELECTION_DAMAGED": "SELECTION_DAMAGED", "NOT_BOOT_KERNEL": "NOT_BOOT_KERNEL",
                   "DEVICE": "STARTER_DEVICE", "IO": "STARTER_IO"}
# A refusal of kernel-write as a reason of UPDATE.
WRITER_REASONS = {"PACKAGE": "BAD_BUNDLE", "SIGNATURE": "BAD_SIGNATURE", "SPACE": "UPDATE_NO_SPACE",
                  "NOT_APPROVED": "KERNEL_NOT_APPROVED", "BUSY": "BUSY"}
# kernel-write reads recovery back and unpacks modules: its longest step by far stays below this (s).
WRITER_TIMEOUT = 600
# status only reads; it is asked for before MowBite OS starts and from the main loop of the host.
STATUS_TIMEOUT = 30


# Whether this mower is a Tron: its board and the platform it runs as.
def is_tron(paths, platform):
    try:
        with open(paths.device_tree, "rb") as f:
            return b"rockchip,rk3588" in f.read() and platform == "tron"
    except OSError:
        return False


def kind_of(release):
    return "mowbite" if release.endswith("-mowbite") else "vendor"


def kernel(paths):
    release = (files.read_text(paths.osrelease) or "").strip()
    return {"release": release, "kind": kind_of(release)}


# The rule files come with the host and stay until its next start.
@functools.lru_cache(maxsize=4)
def _rules(path):
    rules = files.read_json(path)
    if not isinstance(rules, dict):
        return None
    if not all(isinstance(rule, dict) and isinstance(rule.get("all"), list) and rule["all"]
               and all(isinstance(p, str) and p.startswith("/") for p in rule["all"]) for rule in rules.values()):
        return None
    return rules


# {check: ok | missing}: ok once every path of its rule exists; none without readable rules.
def checks(paths):
    rules = _rules(paths.kernel_checks)
    if rules is None:
        return {}
    return {name: "ok" if all(os.path.lexists(paths.prefix + p) for p in rule["all"]) else "missing"
            for name, rule in sorted(rules.items())}


def report(paths):
    return {"kernel": kernel(paths), "checks": checks(paths)}


# Seconds since the start of the kernel, None when unreadable.
def uptime(paths):
    try:
        return float((files.read_text(paths.uptime) or "").split()[0])
    except (ValueError, IndexError):
        return None


# The installer judges a MowBite kernel by the first report it gets: BUSY, so that it asks again, while a check is
# missing shortly after the start.
def wait_for_drivers(paths):
    up = uptime(paths)
    if up is None or up >= SETTLE_S or kernel(paths)["kind"] != "mowbite":
        return
    missing = [name for name, state in checks(paths).items() if state == "missing"]
    if missing:
        raise Refused("BUSY", f"the kernel still brings up: {', '.join(missing)}")


@functools.lru_cache(maxsize=4)
def _features(path):
    listed = files.read_json(path)
    return listed if isinstance(listed, dict) else {}


# JSON as the installer proves it: keys sorted, no spaces, ASCII only.
def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=True)


# trial.proof of challenge, ":" and the canonical report, so no report can be swapped in beside a genuine proof; None
# without a challenge or an install id.
def proof(paths, challenge, shown):
    return None if challenge is None else trial.proof(paths, f"{challenge}:{canonical(shown)}")


# {feature: reason} of the features a kernel of that kind lacks, for the app to leave out.
def features_off(paths, kind):
    return {name: need["reason"] for name, need in sorted(_features(paths.kernel_features).items())
            if isinstance(need, dict) and need.get("kernel") in KINDS and need["kernel"] != kind
            and isinstance(need.get("reason"), str)}


def _trial(paths):
    meta = files.read_json(paths.kernel_trial)
    if meta is None:
        return None
    itb = meta.get("boot_itb")
    good = (isinstance(meta.get("release"), str) and isinstance(itb, dict) and isinstance(itb.get("size"), int)
            and itb["size"] > 0 and isinstance(itb.get("sha256"), str) and len(itb["sha256"]) == 64)
    return meta if good else None


# host.kernel_probe before its reboot: INVALID while the kernel on trial already runs, NO_TRIAL_KERNEL unless recovery
# carries the boot.itb the installer wrote (/etc/mowbite/kernel-trial.json); recovery is only read.
def check_probe(paths):
    meta = _trial(paths)
    if meta is not None and kernel(paths)["release"] == meta["release"]:
        raise Refused("INVALID", f"the kernel {meta['release']} runs already")
    if meta is None:
        raise Refused("NO_TRIAL_KERNEL", "no kernel on trial was written to this mower")
    try:
        seen = origin.sha256(paths.recovery, meta["boot_itb"]["size"])
    except OSError as error:
        raise Refused("NO_TRIAL_KERNEL", f"recovery cannot be read: {error.strerror or error}") from None
    if seen != meta["boot_itb"]["sha256"].lower():
        raise Refused("NO_TRIAL_KERNEL", "recovery does not carry the kernel on trial")


@functools.lru_cache(maxsize=4)
def _limits(path):
    said = files.read_json(path) or {}
    return {key: said[key] if isinstance(said.get(key), int) and not isinstance(said[key], bool) and said[key] > 0
            else default for key, default in LIMITS.items()}


# LIMITS with what the platform sets of them.
def limits(paths):
    return dict(_limits(paths.kernel_update))


# Whether this mower takes kernels over the app: a Tron (told by the caller) whose rootfs trusts a signer for
# mowbite-kernel and brings kernel-write, also with the kernel of the vendor in boot.
def takes_updates(paths):
    return writes(paths) and bool(bundle.keys_for(files.read_text(paths.signers) or "", bundle.KERNEL))


# Whether the rootfs that runs brings kernel-write.
def writes(paths):
    return os.access(paths.kernel_write, os.X_OK)


class Writer:
    """kernel-write of the rootfs: one JSON line per call, exit 0 done, 1 refused {error, message}. Every answer but a
    refusal tells {running, boot, vendor_exit, state, selection, start}."""

    name = "kernel-write"
    # A refusal as a reason of UPDATE, and the one of every other.
    reasons = WRITER_REASONS
    failed = "KERNEL_WRITE_FAILED"

    def __init__(self, paths, run=command.run):
        self.paths, self.run = paths, run

    def argv(self, step, *args):
        return [self.paths.kernel_write, step, *args]

    # The answer to step; Refused with its code as far as UPDATE names it, the code itself in code. on_progress(done,
    # total): for a step that tells how far it is, in lines {done, total} before its answer.
    def call(self, step, *args, on_progress=None):
        follow = {"on_line": lambda line: _tell(line, on_progress)} if on_progress else {}
        try:
            code, out, err = self.run(self.argv(step, *args),
                                      timeout=STATUS_TIMEOUT if step == "status" else WRITER_TIMEOUT, **follow)
        except OSError as error:
            code, out, err = 127, "", str(error)
        try:
            answer = json.loads(out.strip().splitlines()[-1]) if out.strip() else None
        except ValueError:
            answer = None
        if code == 0 and isinstance(answer, dict) and "error" not in answer:
            return answer
        said = answer if isinstance(answer, dict) else {}
        refused = Refused(self.reasons.get(said.get("error"), self.failed),
                          f"{self.name} {step}: {said.get('error') or f'exit code {code}'}: "
                          f"{said.get('message') or err or 'no answer'}")
        refused.code = said.get("error")
        raise refused


def _tell(line, on_progress):
    try:
        said = json.loads(line)
    except ValueError:
        return
    if isinstance(said, dict) and isinstance(said.get("done"), int) and isinstance(said.get("total"), int):
        on_progress(said["done"], said["total"])


# Whether the kernel of meta (its approved) was not tried on this Tron, by the U-Boot and board kernel-write tells;
# False as long as either is not known: kernel-write checks it again before it writes.
def not_approved(meta, seen):
    approved, board = meta.get("approved"), (seen or {}).get("board")
    if not isinstance(approved, dict) or not isinstance(board, dict):
        return False
    return any(isinstance(approved.get(key), list) and isinstance(board.get(key), str)
               and board[key] not in approved[key] for key in ("uboot", "fdt"))


# The release the selection of kernel-write names, None without a readable one.
def selected(seen):
    selection = seen.get("selection")
    return selection.get("release") if isinstance(selection, dict) else None


# boot or recovery: where the kernel that runs came from. Only the fixed kernel starts from boot; one from recovery
# stays there when its selection is gone already.
def slot(seen):
    return "boot" if seen.get("running") == seen.get("boot") else "recovery"


# Whether release, the kernel that runs, is on trial as far as kernel-write tells (seen, None without an answer): no
# only for the fixed kernel and for a selection that names it as confirmed.
def unconfirmed(seen, release):
    seen = seen or {}
    selection = seen.get("selection")
    return seen.get("boot") != release and not (isinstance(selection, dict) and selection.get("release") == release
                                                and selection.get("confirmed") is True)


# Why the fixed kernel runs although release was selected: UNHEALTHY when the note of the host or of the platform's
# deadline says so for it, else the reason of the starter.
def fallback_reason(paths, seen, release):
    if any((files.read_json(note) or {}).get("release") == release for note in _fallback_notes(paths)):
        return "UNHEALTHY"
    start = seen.get("start")
    code = start.get("reason") if isinstance(start, dict) else None
    return STARTER_REASONS.get(code, "STARTER_ERROR")


def forget_fallback(paths):
    for note in _fallback_notes(paths):
        files.remove(note)


def _fallback_notes(paths):
    return paths.kernel_unhealthy, paths.kernel_fallback


# Whether a kernel on trial of the installer waits in recovery (kernel-trial.json names what recovery holds) that is
# not the fixed kernel yet: the installer and the app share recovery.
def trial_open(paths, seen):
    meta = _trial(paths)
    if meta is None or meta["release"] == seen.get("boot"):
        return False
    try:
        return origin.sha256(paths.recovery, meta["boot_itb"]["size"]) == meta["boot_itb"]["sha256"].lower()
    except OSError:
        return False
