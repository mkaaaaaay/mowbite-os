"""Alarms of the mower as SMS: who gets which alarm, quiet hours and how many SMS may go out.

Each recipient names the kinds of alarm they get and may have quiet hours (local time of the mower); theft and the
emergency stop go out in quiet hours as well. A position (as a link to a map, no account behind it) goes only to a
recipient marked as owner. SMS only go out: nothing that comes in is acted on (cellular.py).
"""
import os
import re
import threading
import time

from mowbite_host import Refused, files, modem

KINDS = ("theft", "estop", "stuck", "rain", "test")
# Alarms that wake a recipient in quiet hours.
URGENT = ("theft", "estop")
# The same kind to the same recipient again only after this many seconds: theft repeats as the position moves.
COOLDOWN = {"theft": 300, "estop": 900, "stuck": 1800, "rain": 3600, "test": 60}
MAX_RECIPIENTS = 5
MAX_PER_DAY = 40
MAP_LINK = "https://maps.google.com/?q={lat:.6f},{lon:.6f}"
HOUR_MINUTE = re.compile(r"([01][0-9]|2[0-3]):([0-5][0-9])")


class Invalid(Exception):
    pass


def _minutes(text):
    match = HOUR_MINUTE.fullmatch(text) if isinstance(text, str) else None
    if match is None:
        raise Invalid("a time of the quiet hours is HH:MM")
    return int(match.group(1)) * 60 + int(match.group(2))


def check_recipient(item):
    if not isinstance(item, dict):
        raise Invalid("a recipient is an object")
    try:
        number = modem.check_number(item.get("number"))
    except Refused as why:
        raise Invalid(str(why)) from None
    kinds = item.get("kinds", list(KINDS))
    if not isinstance(kinds, list) or any(kind not in KINDS for kind in kinds):
        raise Invalid(f"kinds are some of {', '.join(KINDS)}")
    quiet = item.get("quiet")
    if quiet is not None:
        if not isinstance(quiet, dict):
            raise Invalid("quiet is {from, to}")
        _minutes(quiet.get("from"))
        _minutes(quiet.get("to"))
        quiet = {"from": quiet["from"], "to": quiet["to"]}
    owner = item.get("owner", False)
    if not isinstance(owner, bool):
        raise Invalid("owner is true or false")
    name = item.get("name", "")
    if not isinstance(name, str) or len(name) > 40 or any(ord(c) < 0x20 for c in name):
        raise Invalid("a name has up to 40 characters")
    return {"number": number, "name": name, "kinds": sorted(set(kinds), key=KINDS.index), "quiet": quiet,
            "owner": owner}


def check_recipients(items):
    if not isinstance(items, list) or len(items) > MAX_RECIPIENTS:
        raise Invalid(f"up to {MAX_RECIPIENTS} recipients")
    recipients = [check_recipient(item) for item in items]
    if len({r["number"] for r in recipients}) != len(recipients):
        raise Invalid("a number is there twice")
    return recipients


# Whether the minute of the day lies in the quiet hours (which may go over midnight).
def in_quiet(quiet, minute):
    if not quiet:
        return False
    start, end = _minutes(quiet["from"]), _minutes(quiet["to"])
    if start == end:
        return False
    return start <= minute < end if start < end else minute >= start or minute < end


def check_position(position):
    if position is None:
        return None
    try:
        lat, lon = float(position["lat"]), float(position["lon"])
    except (TypeError, KeyError, ValueError):
        raise Invalid("a position is {lat, lon}") from None
    if not (-90 <= lat <= 90 and -180 <= lon <= 180):
        raise Invalid("the position is out of range")
    return lat, lon


# The text of the SMS: with the link at its end when there is a position, cut so that the link stays whole.
def compose(text, position):
    if position is None:
        return modem.sms_text(text)
    link = MAP_LINK.format(lat=position[0], lon=position[1])
    room = modem.SMS_MAX - len(link) - 1
    body = modem.sms_text(text)
    if len(body) > room:
        body = body[:room - 3] + "..."
    return f"{body} {link}"


class Alerts:
    """send: cellular.Cellular.sms_send; the list of recipients lies in folder (root only)."""

    def __init__(self, folder, send, wall=time.time, local=time.localtime):
        self.path = os.path.join(folder, "alerts.json")
        self.folder, self.send, self.wall, self.local = folder, send, wall, local
        self._lock = threading.Lock()
        saved = files.read_json(self.path) or {}
        try:
            self._recipients = check_recipients(saved.get("recipients", []))
        except Invalid:
            self._recipients = []
        self._last = {}
        self._sent = []

    def recipients(self):
        with self._lock:
            return [dict(r) for r in self._recipients]

    # The list shown without the full numbers (for a status that others may read).
    def summary(self):
        with self._lock:
            return [{"name": r["name"], "number": modem.tail(r["number"]), "kinds": r["kinds"], "quiet": r["quiet"],
                     "owner": r["owner"]} for r in self._recipients]

    def set_recipients(self, items):
        recipients = check_recipients(items)
        with self._lock:
            self._recipients = recipients
            os.makedirs(self.folder, 0o700, exist_ok=True)
            files.write_json(self.path, {"recipients": recipients})
        return self.summary()

    # Queues the SMS of an alarm; the answer counts recipients by what happened: queued, skipped in quiet hours,
    # waiting for the cooldown of the kind, over the limit of a day, refused by the modem service.
    def alert(self, kind, text, position=None):
        if kind not in KINDS:
            raise Invalid(f"kind is one of {', '.join(KINDS)}")
        point = check_position(position)
        now = self.wall()
        local = self.local(now)
        minute = local.tm_hour * 60 + local.tm_min
        result = {"queued": 0, "quiet": 0, "waiting": 0, "limit": 0, "refused": 0}
        with self._lock:
            self._sent = [t for t in self._sent if now - t < 86400]
            for recipient in self._recipients:
                if kind not in recipient["kinds"]:
                    continue
                if kind not in URGENT and in_quiet(recipient["quiet"], minute):
                    result["quiet"] += 1
                    continue
                key = (recipient["number"], kind)
                if now - self._last.get(key, -1e12) < COOLDOWN[kind]:
                    result["waiting"] += 1
                    continue
                if len(self._sent) >= MAX_PER_DAY:
                    result["limit"] += 1
                    continue
                body = compose(text, point if recipient["owner"] else None)
                try:
                    self.send(recipient["number"], body, kind)
                except Refused:
                    result["refused"] += 1
                    continue
                self._last[key] = now
                self._sent.append(now)
                result["queued"] += 1
        return result
