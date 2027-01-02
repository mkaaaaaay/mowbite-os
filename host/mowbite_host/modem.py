"""The mobile modem of the mower at its lowest level: its pins, its AT port, the log of the service and the readings of
its answers. cellular.py puts them to use.

What the log may hold: names of commands and result codes, never the payload of an answer (numbers, ICCID, texts), and
never an activation code (scrub, Log.hiding).
"""
import contextlib
import fcntl
import os
import re
import select
import termios
import threading
import time
import tty

from mowbite_host import Refused, files

LOG_DAYS = 7
LOG_BYTES = 5 * 1024 * 1024
STAMP = "%Y-%m-%dT%H:%M:%SZ"
# A row of the log begins with its stamp; stamps of this form sort like their times.
STAMP_ROW = re.compile(r"[0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9]{2}:[0-9]{2}:[0-9]{2}Z")

# An activation code of an eSIM profile (LPA:1$server$id[$oid[$1]]) wherever it shows up in a text.
CODE = re.compile(r"(?:LPA:)?1\$[^\s\"'$]*\$[^\s\"'$]*(?:\$[^\s\"'$]*)*", re.IGNORECASE)


def scrub(text):
    return CODE.sub("[code]", str(text))


class Log:
    """One line per event, newest at the end; goes by days and bytes: a line is kept LOG_DAYS days, the file at most
    LOG_BYTES."""

    def __init__(self, path, clock=time.time):
        self.path, self.clock = path, clock
        self._hidden = []
        self._lock = threading.Lock()
        self._added = 0
        self._trimmed = None

    @contextlib.contextmanager
    def hiding(self, *values):
        values = [v for v in values if v]
        self._hidden += values
        try:
            yield
        finally:
            for value in values:
                self._hidden.remove(value)

    def clean(self, text):
        text = scrub(text)
        for value in self._hidden:
            text = text.replace(value, "***")
        return " ".join(text.split())[:300]

    # Never raises: a full or broken disk loses the line, not the work around it (pins, the thread).
    def line(self, text):
        now = self.clock()
        row = f"{time.strftime(STAMP, time.gmtime(now))} {self.clean(text)}\n"
        with self._lock:
            try:
                os.makedirs(os.path.dirname(self.path), 0o700, exist_ok=True)
                fd = os.open(self.path, os.O_WRONLY | os.O_CREAT | os.O_APPEND | os.O_NOFOLLOW, 0o600)
                with os.fdopen(fd, "w") as f:
                    f.write(row)
                self._added += len(row)
                if self._trimmed is None or self._added > 64 * 1024 or now - self._trimmed > 3600:
                    self._trim(now)
            except OSError:
                pass

    def _trim(self, now):
        self._added, self._trimmed = 0, now
        text = files.read_text(self.path, LOG_BYTES * 2)
        if text is None:
            return
        cutoff = time.strftime(STAMP, time.gmtime(now - LOG_DAYS * 86400))
        kept = [row for row in text.splitlines(keepends=True) if STAMP_ROW.fullmatch(row[:20]) and row[:20] >= cutoff]
        size = sum(len(row) for row in kept)
        while size > LOG_BYTES * 0.8:
            cut = len(kept) // 4 + 1
            size -= sum(len(row) for row in kept[:cut])
            kept = kept[cut:]
        if len(kept) != len(text.splitlines()):
            files.write_new(self.path, "".join(kept), 0o600)

    def read(self):
        return files.read_text(self.path, LOG_BYTES * 2) or ""


class Hardware:
    """What differs between mowers: the pins that switch the modem on, the port of its AT commands, its network
    interface and what to send for a data connection. pulses: (pin, level of the pulse, seconds); the pin rests at
    the other level. driver: the kernel driver of the network interface, to find it under another name."""

    def __init__(self, name, at_port, net, hold, pulses, settle, boot_wait, dial, hangup, driver=None):
        self.name, self.at_port, self.net, self.driver = name, at_port, net, driver
        self.hold, self.pulses = hold, pulses
        self.settle, self.boot_wait = settle, boot_wait
        self.dial, self.hangup = dial, hangup


# Measured 25.11. and 09./10.12. on the Tron (EG25-G): 130 and 59 held high, 142 pulsed high for 1 s, 139 pulsed low for
# 1 s; the port shows after about 10 s. AT+QIACT=1 activated the context in the modem; that the host gets its address
# over usb0 (RNDIS, DHCP of the modem) after it is not measured yet.
TRON = Hardware("tron", "/dev/ttyUSB2", "usb0", hold=(130, 59), pulses=((142, 1, 1.0), (139, 0, 1.0)), settle=1.0,
                boot_wait=40.0, dial=("AT+QIACT=1",), hangup=("AT+QIDEACT=1",), driver="rndis_host")
HARDWARE = {"tron": TRON}


class Gpio:
    """The pins as the kernel shows them in sysfs. write: what writes a value to a file of it (tests give their own)."""

    def __init__(self, root, write=None):
        self.root = root
        self._write = write or self._file_write

    @staticmethod
    def _file_write(path, value):
        with open(path, "w") as f:
            f.write(str(value))

    def _pin(self, pin, name):
        return os.path.join(self.root, f"gpio{pin}", name)

    def claimed(self, pin):
        return os.path.isdir(os.path.join(self.root, f"gpio{pin}"))

    def claim(self, pin):
        if self.claimed(pin):
            raise Refused("BUSY", f"pin {pin} is in use")
        try:
            self._write(os.path.join(self.root, "export"), pin)
        except OSError as error:
            raise Refused("MODEM_FAILED", f"pin {pin} cannot be claimed: {error.strerror}") from None
        if not self.claimed(pin):
            raise Refused("MODEM_FAILED", f"pin {pin} did not appear")

    # An output at its first level (high or low).
    def out(self, pin, level):
        self._write(self._pin(pin, "direction"), "high" if level else "low")

    def set(self, pin, level):
        self._write(self._pin(pin, "value"), 1 if level else 0)

    def release(self, pin):
        if self.claimed(pin):
            with contextlib.suppress(OSError):
                self._write(self._pin(pin, "direction"), "in")
            with contextlib.suppress(OSError):
                self._write(os.path.join(self.root, "unexport"), pin)


class AtError(Exception):
    """The modem answered ERROR, +CME ERROR or +CMS ERROR; answer is that line."""

    def __init__(self, answer):
        super().__init__(answer)
        self.answer = answer


class AtTimeout(Exception):
    pass


FINALS = ("OK", "ERROR", "NO CARRIER", "NO ANSWER", "BUSY")


class AtPort:
    """The AT port of the modem, opened raw without echo. One command at a time: command() answers with the lines
    before the result code. The port is opened by one caller at a time (cellular.py holds the lock)."""

    def __init__(self, path, log, clock=time.monotonic, scale=1.0):
        self.path, self.log, self.clock, self.scale = path, log, clock, scale
        self.fd = None
        self._buffer = b""

    def open(self):
        try:
            self.fd = os.open(self.path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except OSError as error:
            raise AtTimeout(f"the AT port cannot be opened: {error.strerror}") from None
        try:
            tty.setraw(self.fd, termios.TCSANOW)
            attrs = termios.tcgetattr(self.fd)
            attrs[2] |= termios.CLOCAL | termios.CREAD
            attrs[4] = attrs[5] = termios.B115200
            attrs[6][termios.VMIN], attrs[6][termios.VTIME] = 0, 0
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            termios.tcflush(self.fd, termios.TCIOFLUSH)
        except termios.error as error:
            self.close()
            raise AtTimeout(f"the AT port cannot be set up: {error}") from None
        self._buffer = b""

    def close(self):
        if self.fd is not None:
            with contextlib.suppress(OSError):
                os.close(self.fd)
            self.fd = None

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, *_):
        self.close()

    def _fill(self, deadline):
        wait = deadline - self.clock()
        if wait <= 0:
            raise AtTimeout("no answer in time")
        try:
            ready, _, _ = select.select([self.fd], [], [], min(wait, 0.2))
            if ready:
                data = os.read(self.fd, 4096)
                if not data:
                    raise AtTimeout("the AT port closed")
                self._buffer += data
        except OSError as error:
            raise AtTimeout(f"the AT port failed: {error.strerror}") from None

    # The complete lines received so far (a line without its end may still grow, as "O" into "OK").
    def _lines(self):
        text = self._buffer.decode(errors="replace").replace("\r", "")
        return [line for line in text.split("\n")[:-1] if line.strip()]

    def write(self, text):
        try:
            os.write(self.fd, text.encode())
        except OSError as error:
            raise AtTimeout(f"the AT port failed: {error.strerror}") from None

    # The lines of the answer without the echo and the result code; AtError for an error code.
    def command(self, text, timeout=5.0, label=None):
        name = label or text.split("=")[0].split("?")[0]
        with contextlib.suppress(termios.error):
            termios.tcflush(self.fd, termios.TCIFLUSH)
        self._buffer = b""
        self.write(text + "\r")
        deadline = self.clock() + timeout * self.scale
        try:
            while True:
                self._fill(deadline)
                lines = [line.strip() for line in self._lines() if line.strip() != text.strip()]
                if lines and (lines[-1] in FINALS or lines[-1].startswith(("+CME ERROR", "+CMS ERROR"))):
                    break
        except AtTimeout:
            self.log.line(f"at {name} -> no answer")
            raise
        final = lines[-1]
        self.log.line(f"at {name} -> {final} ({len(lines) - 1} lines)")
        if final != "OK":
            raise AtError(final)
        return lines[:-1]

    # Waits for the prompt "> " that asks for the text of an SMS, writes the text and Ctrl-Z, waits for the result.
    # Any way out before the result sends ESC, so the modem does not stay waiting for text.
    def send_text(self, first, body, timeout=60.0, label="AT+CMGS"):
        with contextlib.suppress(termios.error):
            termios.tcflush(self.fd, termios.TCIFLUSH)
        self._buffer = b""
        try:
            self.write(first + "\r")
            deadline = self.clock() + 10.0 * self.scale
            while b"> " not in self._buffer:
                self._fill(deadline)
                if b"ERROR" in self._buffer:
                    self.log.line(f"at {label} -> refused")
                    raise AtError("ERROR")
            self._buffer = b""
            self.write(body + "\x1a")
            deadline = self.clock() + timeout * self.scale
            while True:
                self._fill(deadline)
                lines = [line.strip() for line in self._lines()]
                final = next((i for i, line in enumerate(lines)
                              if line in FINALS or line.startswith(("+CME ERROR", "+CMS ERROR"))), None)
                if final is not None:
                    break
        except (AtTimeout, AtError):
            with contextlib.suppress(AtTimeout):
                self.write("\x1b")
            raise
        self.log.line(f"at {label} -> {lines[final]}")
        if lines[final] != "OK":
            raise AtError(lines[final])
        return lines[:final]


@contextlib.contextmanager
def file_lock(path, timeout=30.0, sleep=time.sleep, clock=time.monotonic):
    """The lock file other programs take as well (flock) before they use the AT port."""
    os.makedirs(os.path.dirname(path), 0o755, exist_ok=True)
    fd = os.open(path, os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
    deadline = clock() + timeout
    try:
        while True:
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except BlockingIOError:
                if clock() >= deadline:
                    raise Refused("BUSY", "another program uses the modem") from None
                sleep(0.2)
        yield
    finally:
        os.close(fd)


def _fields(text):
    out, current, quoted = [], [], False
    for char in text:
        if char == '"':
            quoted = not quoted
        elif char == "," and not quoted:
            out.append("".join(current).strip())
            current = []
        else:
            current.append(char)
    out.append("".join(current).strip())
    return out


def _value(lines, prefix):
    for line in lines:
        if line.startswith(prefix):
            return _fields(line[len(prefix):].lstrip(": ").strip())
    return None


def _int(text):
    try:
        return int(text)
    except (TypeError, ValueError):
        return None


# The state of a registration, None when the answer has none. kind: CEREG in LTE, CGREG for data and CREG for SMS in
# GSM and UMTS.
def parse_registration(lines, kind):
    fields = _value(lines, "+" + kind)
    if not fields:
        return None
    return _int(fields[1]) if len(fields) > 1 else _int(fields[0])


# 1 or 5 (home, roaming) is registered; sms: also 6 or 7, for SMS only.
def registered(state, sms=False):
    return state in ((1, 5, 6, 7) if sms else (1, 5))


TECHNIQUES = {0: "GSM", 2: "UMTS", 3: "GSM", 4: "UMTS", 5: "UMTS", 6: "UMTS", 7: "LTE", 9: "LTE", 10: "5G", 11: "5G",
              12: "5G", 13: "5G"}


# {"operator", "tech"}; empty when the modem is not registered.
def parse_cops(lines):
    fields = _value(lines, "+COPS")
    if not fields or len(fields) < 3:
        return {}
    name = fields[2]
    half = len(name) // 2
    if len(name) % 2 == 1 and name[:half] == name[half + 1:] and name[half] == " ":
        name = name[:half]
    result = {"operator": name}
    if len(fields) > 3 and _int(fields[3]) in TECHNIQUES:
        result["tech"] = TECHNIQUES[_int(fields[3])]
    return result


# {"tech", "rssi", "rsrp", "rsrq"} in dBm or dB; the modem gives the RSSI of LTE without its sign.
def parse_qcsq(lines):
    fields = _value(lines, "+QCSQ")
    if not fields or fields[0] == "NOSERVICE":
        return {}
    result = {"tech": fields[0]}
    if fields[0] in ("LTE", "CAT-M", "CAT-NB") and len(fields) >= 5:
        for key, text in (("rssi", fields[1]), ("rsrp", fields[2]), ("rsrq", fields[4])):
            value = _int(text)
            if value is not None:
                result[key] = -abs(value) if key == "rssi" else value
    elif len(fields) >= 2 and _int(fields[1]) is not None:
        result["rssi"] = -abs(_int(fields[1]))
    return result


# RSSI in dBm from +CSQ, None when unknown.
def parse_csq(lines):
    fields = _value(lines, "+CSQ")
    value = _int(fields[0]) if fields else None
    return -113 + 2 * value if value is not None and 0 <= value <= 31 else None


# [(context, type, apn)]
def parse_cgdcont(lines):
    rows = []
    for line in lines:
        if line.startswith("+CGDCONT"):
            fields = _fields(line.split(":", 1)[1])
            if len(fields) >= 3 and _int(fields[0]) is not None:
                rows.append((_int(fields[0]), fields[1], fields[2]))
    return rows


NO_DATA_APN = ("ims", "hos", "sos", "xcap", "mms", "emergency")


# The APN of the first context that is a data context (not IMS, SOS, MMS), "" without one.
def auto_apn(rows):
    for _, _, apn in sorted(rows):
        if apn and apn.lower() not in NO_DATA_APN:
            return apn
    return ""


# The contexts that carry the internet: 1 (ours) and those with its APN. On LTE the network activates its default
# bearer at the attach, often on another context with the same APN in other letters (INTERNET.TELEKOM).
def data_cids(rows):
    apn = next((row[2] for row in rows if row[0] == 1), "")
    return {1} | {row[0] for row in rows if apn and row[2].lower() == apn.lower()}


# The IPv4 address of the lowest of these contexts that has one (+CGPADDR: 2,"10.1.2.3,<IPv6>"), or None.
def parse_cgpaddr(lines, cids=(1,)):
    for line in lines:
        found = re.match(r'\+CGPADDR:\s*(\d+),"?((?:[0-9]{1,3}\.){3}[0-9]{1,3})(?=[",]|$)', line.strip())
        if found and int(found.group(1)) in cids and found.group(2) != "0.0.0.0":
            return found.group(2)
    return None


# [{"index", "length"}] of the messages in the store, from the answer to AT+CMGL=4 in PDU mode
# (+CMGL: <index>,<stat>,[<alpha>],<length>, then the PDU); nothing of the message itself is kept.
def parse_cmgl(lines):
    messages = []
    for line in lines:
        if line.startswith("+CMGL"):
            fields = _fields(line.split(":", 1)[1])
            if len(fields) >= 4 and _int(fields[0]) is not None:
                messages.append({"index": _int(fields[0]), "length": _int(fields[3]) or 0})
    return messages


NUMBER = re.compile(r"\+[1-9][0-9]{6,14}")


def check_number(number):
    if not isinstance(number, str) or not NUMBER.fullmatch(number):
        raise Refused("INVALID", "a phone number has to start with + and the country code, 7 to 15 digits")
    return number


def tail(number, count=3):
    return "***" + number[-count:] if number else ""


UMLAUTS = {"ä": "ae", "ö": "oe", "ü": "ue", "Ä": "Ae", "Ö": "Oe", "Ü": "Ue", "ß": "ss", "€": "EUR", "–": "-",
           "—": "-", "„": '"', "“": '"', "”": '"', "’": "'", "°": " Grad"}
SMS_ALLOWED = re.compile(r"[A-Za-z0-9 \n.,:;!?+\-_/@()%'\"=<>#*&]")
SMS_MAX = 160


# Text for an SMS in the ASCII subset every modem sends unchanged, at most SMS_MAX characters.
def sms_text(text):
    if not isinstance(text, str) or not text.strip():
        raise Refused("INVALID", "the text of an SMS must not be empty")
    text = "".join(UMLAUTS.get(c, c) for c in text.replace("\r", ""))
    text = "".join(c if SMS_ALLOWED.fullmatch(c) else "?" for c in text)
    return text if len(text) <= SMS_MAX else text[:SMS_MAX - 3] + "..."
