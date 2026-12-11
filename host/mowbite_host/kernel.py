"""The kernel of a Tron: which one runs, whether the hardware MowBite OS needs came up under it, the
features only the MowBite kernel brings, and the one trial start into a MowBite kernel the installer wrote to recovery.
The rules come with the host (platform/tron/kernel/checks.json and features.json, copied in by pack.sh).
"""
import functools
import json
import os

from mowbite_host import Refused, files, origin, trial

KINDS = ("mowbite", "vendor")


def kernel(paths):
    release = (files.read_text(paths.osrelease) or "").strip()
    return {"release": release, "kind": "mowbite" if release.endswith("-mowbite") else "vendor"}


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


# {feature: reason} of the features the running kernel lacks, for the app to leave out.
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
