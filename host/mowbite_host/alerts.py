"""The last gate before an SMS of an alarm leaves the mower: a cooldown per recipient and kind, at most MAX_PER_DAY a
day, and a position (its numbers and a link to a map) only for a recipient marked as owner.

Who gets which alarm and the quiet hours are kept by notify in mowbite_net; it hands each SMS to the host. SMS only go
out: nothing that comes in is acted on (cellular.py).
"""
import re
import threading
import time

from mowbite_host import Refused, modem

# The same kind (an event of notify) in the same phase to the same recipient again only after this many seconds, so
# the clear of a problem and taken after moved get through. An alarm that stays taken repeats every 300 s from
# notify, so its cooldown stays below that.
COOLDOWN = {"alarm": 270, "emergency": 900}
DEFAULT_COOLDOWN = 600
MAX_PER_DAY = 40
# Of those, the last ones only for an emergency and the clear of a problem.
RESERVED = 5
MAP_LINK = "https://maps.google.com/?q={lat:.6f},{lon:.6f}"
KIND = re.compile(r"[a-z_]{1,24}")
PHASES = ("", "new", "again", "clear")


class Invalid(Exception):
    pass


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


# The text of the SMS; with a position its numbers and the link at the end, the text cut so that both stay whole.
def compose(text, position):
    if position is None:
        return modem.sms_text(text)
    place = f"{position[0]:.6f},{position[1]:.6f} " + MAP_LINK.format(lat=position[0], lon=position[1])
    room = modem.SMS_MAX - len(place) - 1
    body = modem.sms_text(text)
    if len(body) > room:
        body = body[:room - 3] + "..."
    return f"{body} {place}"


class SmsGate:
    """send: cellular.Cellular.sms_send. An SMS counts for the cooldown and the day from when it is queued; one the
    modem service could not send gives both back. tell(result, reason, detail) of sms: once, sent, failed or held."""

    def __init__(self, send, wall=time.time):
        self.send, self.wall = send, wall
        self._lock = threading.Lock()
        self._last = {}
        self._sent = []

    # "queued", or why not: "waiting" (cooldown of the kind and phase), "limit" (of the day), "refused" (by the modem
    # service).
    def sms(self, number, kind, text, position=None, owner=False, phase="", tell=lambda result, reason, detail: None):
        number = modem.check_number(number)
        if not isinstance(kind, str) or not KIND.fullmatch(kind):
            raise Invalid("kind is a name of lower case letters")
        if phase not in PHASES:
            raise Invalid("phase is new, again, clear or empty")
        point = check_position(position) if owner else None
        now = self.wall()
        with self._lock:
            self._sent = [t for t in self._sent if now - t < 86400]
            if now - self._last.get((number, kind, phase), -1e12) < COOLDOWN.get(kind, DEFAULT_COOLDOWN):
                tell("held", "SMS_COOLDOWN", None)
                return "waiting"
            reserved = kind == "emergency" or phase == "clear"
            if len(self._sent) >= MAX_PER_DAY - (0 if reserved else RESERVED):
                tell("held", "SMS_LIMIT", None)
                return "limit"
            key = (number, kind, phase)
            before = self._last.get(key)
            self._last[key] = now
            self._sent.append(now)

        def done(ok, reason=None, detail=None):
            if not ok:
                self._give_back(key, before, now)
            tell("sent" if ok else "failed", None if ok else reason or "MODEM_FAILED", detail)

        try:
            self.send(number, compose(text, point), kind, done=done)
        except Refused as why:
            done(False, why.reason)
            return "refused"
        return "queued"

    def _give_back(self, key, before, t):
        with self._lock:
            if self._last.get(key) == t:
                if before is None:
                    del self._last[key]
                else:
                    self._last[key] = before
            if t in self._sent:
                self._sent.remove(t)
