"""Whether an installation of the app, a kernel or a base system goes with an OS: pure functions over what
their bundle says of itself.

The OS names api, api_break, min_app and what it brings along (bundled {app, planner: {revision, version, serial}});
the app names version and api {min, max, break}. The reasons are those of UPDATE in the catalog. A value that is
missing or no whole number never fits.
"""
import re


# From this api on a hold of the OS is renewed at any time and only its owner lets it go. Nothing less keeps the mower
# still for as long as a kernel or a base system is on trial.
KERNEL_API = 117
# From this api on the messages inside the OS hold out a clock that is set back. A base system over the app starts the
# OS while the clock is being set: an older one could stop answering the app until its next start.
BASE_API = 147
# From this api on the OS looks at the firmware hold (firmware_hold.py).
FIRMWARE_API = 133
# The number of the oldest base system this host runs in, which its bundle names. Not that of its commit: a mower that
# fell back to an older base system gets the newer one from a host installed there.
HOST_BASE = 1
# The owner of the holds the host asks for.
HOLD_OWNER = "host"


def version_tuple(text):
    """1.4.0 -> ((1, 4, 0), 1, ()); a pre-release sorts before its release and among its like as in the app:
    1.4.0-beta.2 < 1.4.0-beta.2-dev.7 < 1.4.0-beta.10 < 1.4.0-preview.1."""
    if not isinstance(text, str):
        return None
    core, _, pre = text.lstrip("v").partition("-")
    numbers = []
    for part in core.split("."):
        if not part.isdigit():
            return None
        numbers.append(int(part))
    # A number sorts before a word.
    parts = tuple((0, int(p), "") if p.isdecimal() else (1, 0, p) for p in re.split("[.-]", pre))
    return tuple(numbers), 0 if pre else 1, parts if pre else ()


def app_suffices(app_version, min_app):
    need = version_tuple(min_app)
    if need is None:
        return True
    have = version_tuple(app_version)
    return have is not None and have >= need


def whole(value):
    return isinstance(value, int) and not isinstance(value, bool) and value >= 0


# Whether api {min, max, break} of an app is as the app writes it: with break, max is shown only and may be missing.
def valid_span(span):
    if not isinstance(span, dict) or not whole(span.get("min")):
        return False
    if "max" not in span:
        return "break" in span and whole(span["break"])
    return whole(span["max"]) and span["min"] <= span["max"] and ("break" not in span or whole(span["break"]))


# How api {min, max, break} of an app reads in a message.
def span_text(span):
    text = f"{span['min']}..{span.get('max', '')}"
    return f"{text} break {span['break']}" if "break" in span else text


# Why an app of api span does not go with an OS of api and api_break, None when it does. Both with break: the same
# break and api at least min. Else (an app from before the break, or an OS of api 30 or older): api within min..max,
# max a hard limit; an app without max needs an OS with api_break.
def api_fits(span, api, api_break):
    if not valid_span(span):
        return "APP_TOO_OLD"
    if not whole(api):
        return "OS_TOO_OLD"
    if "break" in span and whole(api_break):
        if span["break"] != api_break:
            return "APP_API_BREAK"
    elif "max" not in span:
        return "OS_TOO_OLD"
    elif api > span["max"]:
        return "APP_TOO_OLD"
    return "OS_TOO_OLD" if api < span["min"] else None


def app_with_os(app, os_meta):
    if not app_suffices(app.get("version"), os_meta.get("min_app")):
        return "APP_TOO_OLD"
    return api_fits(app.get("api"), os_meta.get("api"), os_meta.get("api_break"))


def _from_api(least):
    def check(_, os_meta):
        api = os_meta.get("api")
        return None if whole(api) and api >= least else "OS_TOO_OLD"
    return check


def knows_firmware_hold(os_meta):
    api = os_meta.get("api")
    return whole(api) and api >= FIRMWARE_API


CHECKS = {"app": app_with_os, "kernel": _from_api(KERNEL_API), "base": _from_api(BASE_API)}
# English text for the log, by reason.
EXPLAIN = {"APP_TOO_OLD": "the app is too old for the OS that is installed",
           "APP_API_BREAK": "the app was built for another break of the api than the OS that is installed",
           "OS_TOO_OLD": "the OS that is installed is too old for it",
           "HOST_TOO_OLD": "mowbite-host is too old for it",
           "KERNEL_NOT_APPROVED": "the kernel was not tried on this Tron"}


# Why meta of component does not go with the OS of os_meta ({} without an OS); None when it does, and for the OS.
def reason(component, meta, os_meta):
    check = CHECKS.get(component)
    return check(meta, os_meta) if check else None


def serial(meta):
    return meta["serial"] if whole(meta.get("serial")) else 0


# What the OS of os_meta brings along of component: {revision, version, serial}, {} without it.
def bundled(os_meta, component):
    entry = os_meta.get("bundled")
    entry = entry.get(component) if isinstance(entry, dict) else None
    return entry if isinstance(entry, dict) else {}


# Why the own installation of component (meta) is not the one to use beside the OS of os_meta, None when it is:
# it has to go with that OS and be newer than the one the OS brings along.
def skip_own(component, meta, os_meta):
    why = reason(component, meta, os_meta)
    if why is None and serial(meta) <= serial(bundled(os_meta, component)):
        why = "OLD_SERIAL"
    return why
