#!/usr/bin/python3 -I
"""The firmware of the boards of a Tron, written through their bootloaders. Run as root, flash in a unit of its own that
nobody ends while it writes: a board cut off in between has no program until the same flash went through.
  mcu_flash.py scan             the firmware this mower can be offered, and whether its file is on the mower
  mcu_flash.py flash <board>    write the offered firmware. MowBite OS is stopped before: one program per port
  mcu_flash.py flash <board> <version>   another one of IMAGES, to measure it
  mcu_flash.py status           the last flash, also while it runs; the only word for the host, which sees no exit code
                                of the unit
  mcu_flash.py settle           ends the doubt after a state that could not be read, without a flash: writes no board,
                                only listens whether each tells its version. MowBite OS is stopped before
The bootloaders take any file: the board does not check that it is meant for it. So a caller names the board and never a
file, port or address; what goes where stands in IMAGES alone, and only bytes with that sha256 are sent.
half in the state names the board that got the first byte and no end yet. It is on the disk before that byte and goes
only with a flash of that board that ends with the board telling the new version; until then no other board is written
and status says intact false: the mower must not drive. intact alone decides that, not how the last flash ended.
A state that cannot be read may hide any board: half stays unsure until settle, or a flash and then the other boards,
heard every version. unsure in status says that no board is named and settle may help, half names the board.
Answer: the last line on stdout, JSON; exit 0 done, 1 refused or failed ({"error": CODE, "message": ...}), 2 usage.
"""
import contextlib
import fcntl
import glob
import hashlib
import json
import os
import re
import select
import signal
import sys
import termios
import time
from typing import NamedTuple

# Tests only: a folder that stands in for /.
ROOT = os.environ.get("MCU_FLASH_ROOT", "")
# Both for root alone: the state survives a loss of power, the progress ends with it.
HOME = "/userdata/mowbite-mcu"
RUN = "/run/mowbite-mcu"
# The vendor's updates leave the firmware of the boards on the mower.
FILES = "/userdata/RobotData/upgrade/*/mcu_bin"


class Board(NamedTuple):
    port: str
    type: int
    folder: str


# The cutter board tells the version of the chassis board too: of two silent ones it is named.
BOARDS = {"rtk": Board("/dev/ttyS4", 21, "rtk_rover"),
          "cutter": Board("/dev/ttyS9", 0, "cutter"),
          "chassis": Board("/dev/ttyS9", 1, "chassis")}


class Image(NamedTuple):
    board: str
    # The versions of a board it is for: the RTK boards of 0.8 and 0.9 are other hardware with an address each. None:
    # every one.
    series: str | None
    address: int
    version: str
    size: int
    sha256: str
    # The one the host may offer, one per board and series: its flash was measured on a Tron and the driver knows it
    # (platform.yaml). None is yet; by hand, flash takes each with its version.
    offer: bool


IMAGES = (
    Image("rtk", "0.8", 1, "0.8.32", 22384, "f8b0d2d185e6b2b515163f7ec71909bf483a6714df6e1a02bcedc796644a6de1", False),
    Image("rtk", "0.9", 2, "0.9.50", 37560, "d267d14191f178c4e777eb3ccf25b09e59698c6727080d0d31d1bf39481eae08", False),
    Image("rtk", "0.9", 2, "0.9.57", 43148, "013e679c3f93acc13a6b16ec9676ae95e05b58f361950ec36277c6a825e7ff3b", False),
    Image("chassis", None, 0, "0.6.34", 39268,
          "fa1060908f270fe99833efa91ed7594fdd99aba7304df29fab895764c765965a", False),
    Image("cutter", None, 0, "0.6.36", 22604,
          "a3fb62f34fe3d803b1397919f5b9a909fde7e807251c57790081d50271f5185b", False),
)

# --- the link: A5 | length | {length | type | module | payload}+ | sum | 5A, the bytes A5, 5A and F5 escaped inside ---
START, END, ESCAPE = 0xA5, 0x5A, 0xF5
ESCAPED = {START: b"\xf5\x01", END: b"\xf5\x02", ESCAPE: b"\xf5\x03"}
UNESCAPED = {0x01: START, 0x02: END, 0x03: ESCAPE}
MAX_FRAME = 600
MAX_LINE = 400
# The bootloaders and the versions of cutter and chassis, which the cutter board tells about once a second.
BOOT, VERSIONS = 37, 12
CONNECT, INFO, BLOCK, CHECK, JUMP = 0x01, 0x02, 0x04, 0x08, 0x10
OK = 0x00
# Sent with the length of the image and only told back by the board: the same for every image, as the vendor does.
INFO_VERSION = bytes((0, 6, 0, 0, 6, 0))
BLOCK_SIZE = 168

# With corrections from the network on, the RTK board hands every byte to its receiver and reads commands only once none
# came for 6 s. MowBite OS was sending them until right before.
RTK_QUIET_S = 8.0
# How long the board that runs has for its version, before and after.
VERSION_WAIT_S = 5.0
START_WAIT_S = 60.0
# Without the new version by then the board is told to start once more.
START_AGAIN_S = 15.0
CONNECT_TRIES, CONNECT_EVERY_S = 12, 1.0
INFO_TRIES, CHECK_TRIES, ANSWER_S = 5, 5, 3.0
# After connect and info the board gets time, it erases its flash then. Between blocks the pace of the vendor's tool.
SETTLE_S, BREATH_S = 1.0, 0.05
BLOCK_ANSWER_S = 1.0
# After a fault, for an answer that is only late: else each block is answered with the one before from then on.
QUIET_S = 0.2
# Blocks sent again in a round, and the same one in a row.
MAX_AGAIN, MAX_SAME = 20, 5
# No new round after this: with the wait for the start the whole flash stays below the 300 s its unit has to end.
ROUNDS, LAST_ROUND_S = 3, 90.0
LOCK_WAIT_S = 2.0
PROGRESS_S = 1.0

# Raised when half means something else than before: a state of another format counts as one that cannot be read.
FORMAT = 1
NOTHING = {"format": FORMAT, "run": 0, "state": "idle", "board": None, "from": None, "to": None, "error": None,
           "message": None, "seconds": None, "half": None}
UNKNOWN = {"board": None, "address": None, "unsure": True}


class Refused(Exception):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


def p(path):
    return ROOT + path


def say(text):
    """For the journal; a flash goes on without it."""
    with contextlib.suppress(OSError):
        print(text, flush=True)


# --- state ---------------------------------------------------------------------------------------------------------

def sync_dir(path):
    fd = os.open(path, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def write_file(path, data, sync):
    tmp = path + ".new"
    with open(tmp, "wb") as f:
        f.write(data)
        if sync:
            f.flush()
            os.fsync(f.fileno())
    os.replace(tmp, path)
    if sync:
        sync_dir(os.path.dirname(path))


def half_in(st):
    """half of a state as it was read, UNKNOWN unless it is clear."""
    if st["half"] is None:
        return None
    half = {k: st["half"][k] for k in UNKNOWN}
    clear = half["board"] in tuple(BOARDS) and type(half["address"]) is int and type(half["unsure"]) is bool
    return half if clear else UNKNOWN


def load():
    """The state on the disk, with keys missing or more as another version leaves it. One whose half cannot be read
    counts as a flash cut off, of a board nobody knows."""
    try:
        with open(p(HOME + "/state.json")) as f:
            found = json.load(f)
        if not isinstance(found, dict) or found.get("format", FORMAT) != FORMAT:
            raise ValueError
        st = {**NOTHING, **{k: v for k, v in found.items() if k in NOTHING}, "half": half_in(found)}
    except FileNotFoundError:
        return dict(NOTHING)
    except (KeyError, TypeError, ValueError):
        return {**NOTHING, "state": "running", "half": UNKNOWN}
    if type(st["run"]) is not int:
        st["run"] = 0
    return st


def save(st):
    write_file(p(HOME + "/state.json"), (json.dumps(st, sort_keys=True) + "\n").encode(), True)


def lock_file():
    os.makedirs(p(RUN), 0o700, exist_ok=True)
    return open(p(RUN + "/lock"), "a")


@contextlib.contextmanager
def locked():
    with lock_file() as f:
        # status holds it for a moment to look.
        until = time.monotonic() + LOCK_WAIT_S
        while True:
            try:
                fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except BlockingIOError:
                if time.monotonic() > until:
                    raise Refused("BUSY", "another flash runs") from None
                time.sleep(0.05)
        yield


def runs():
    with lock_file() as f:
        try:
            fcntl.flock(f, fcntl.LOCK_SH | fcntl.LOCK_NB)
        except BlockingIOError:
            return True
    return False


class Progress:
    """How far the flash is, for status: at each change of the phase and once a second."""

    def __init__(self, clock):
        self.clock = clock
        self.now = {"phase": None, "done": 0, "total": 0, "round": 1}
        self.at = None

    def __call__(self, phase, done=0, **more):
        changed = phase != self.now["phase"]
        self.now.update(phase=phase, done=done, **more)
        if not changed and self.clock() - self.at < PROGRESS_S:
            return
        self.at = self.clock()
        if changed:
            say(f"{phase}, round {self.now['round']}")
        with contextlib.suppress(OSError):
            write_file(p(RUN + "/progress.json"), json.dumps(self.now).encode(), False)


def forget_progress():
    """Of the flash before."""
    with contextlib.suppress(FileNotFoundError):
        os.unlink(p(RUN + "/progress.json"))


def progress_now():
    with contextlib.suppress(OSError, ValueError), open(p(RUN + "/progress.json")) as f:
        return json.load(f)
    return {}


def status():
    # The lock tells whether a flash runs, the text in the state only whether the last one came to its end. A flash that
    # just begins or ends is looked at again. It writes the state before its progress, so here the other way round.
    for _ in range(40):
        before, progress, st, after = runs(), progress_now(), load(), runs()
        if before == after and (not after or st["state"] == "running"):
            break
        time.sleep(0.05)
    out = {k: st[k] for k in NOTHING if k not in ("format", "half")}
    out.update(phase=None, done=None, total=None, round=None, intact=st["half"] is None, unsure=st["half"] == UNKNOWN,
               half=st["half"] and st["half"]["board"])
    if after:
        out.update(progress, state="running")
    elif st["state"] == "running":
        out["state"] = "cut"
    return out


# --- the link ------------------------------------------------------------------------------------------------------

class Serial:
    """A port of the mower at 115200 baud 8N1, as the bytes come."""

    def __init__(self, path):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            control = termios.CS8 | termios.CREAD | termios.CLOCAL
            chars = termios.tcgetattr(self.fd)[6]
            chars[termios.VMIN], chars[termios.VTIME] = 1, 0
            termios.tcsetattr(self.fd, termios.TCSANOW,
                              [0, 0, control, 0, termios.B115200, termios.B115200, chars])
            self.flush()
        except BaseException:
            os.close(self.fd)
            raise

    clock = staticmethod(time.monotonic)
    sleep = staticmethod(time.sleep)

    def flush(self):
        termios.tcflush(self.fd, termios.TCIFLUSH)

    def read(self, seconds):
        """What came, after at most seconds; empty when nothing did."""
        if not select.select([self.fd], [], [], max(0.0, seconds))[0]:
            return b""
        try:
            data = os.read(self.fd, 4096)
        except BlockingIOError:
            return b""
        if not data:
            raise OSError("the port is gone")
        return data

    def write(self, data):
        while data:
            if not select.select([], [self.fd], [], 2.0)[1]:
                raise OSError("the port takes no bytes")
            with contextlib.suppress(BlockingIOError):
                data = data[os.write(self.fd, data):]

    def close(self):
        os.close(self.fd)


def encode(kind, module, payload):
    inner = bytes((len(payload) + 3, len(payload), kind, module)) + payload
    inner += bytes((sum(inner) & 0xFF,))
    return bytes((START,)) + b"".join(ESCAPED.get(b, bytes((b,))) for b in inner) + bytes((END,))


def decode(raw):
    """[(module, payload)] of what stood between start and end, empty for a frame that is not whole."""
    inner, escaped = bytearray(), False
    for b in raw:
        if escaped:
            if b not in UNESCAPED:
                return []
            inner.append(UNESCAPED[b])
            escaped = False
        elif b == ESCAPE:
            escaped = True
        else:
            inner.append(b)
    if escaped or len(inner) < 2 or inner[0] != len(inner) - 2 or sum(inner[:-1]) & 0xFF != inner[-1]:
        return []
    out, at, end = [], 1, len(inner) - 1
    while at < end:
        size = inner[at]
        if at + 3 + size > end:
            return []
        out.append((inner[at + 2], bytes(inner[at + 3:at + 3 + size])))
        at += 3 + size
    return out


def crc16(data):
    """CRC-16/MODBUS."""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = crc >> 1 ^ 0xA001 if crc & 1 else crc >> 1
    return crc


class Link:
    """Frames and lines of text on one port, which may carry both."""

    def __init__(self, port):
        self.port = port
        self.forget()

    def forget(self):
        self.port.flush()
        # Read and not looked at yet, the open frame, the open line.
        self.rest, self.frame, self.line = iter(b""), None, bytearray()

    def events(self, seconds):
        """(module, payload) of each packet and (None, line) of each line that comes within seconds."""
        until = self.port.clock() + seconds
        while (left := until - self.port.clock()) > 0:
            for b in self.rest:
                if b == START:
                    self.frame = bytearray()
                elif self.frame is None:
                    if b == 0x0A:
                        yield None, bytes(self.line).strip()
                        self.line.clear()
                    elif len(self.line) < MAX_LINE:
                        self.line.append(b)
                elif b == END:
                    raw, self.frame = self.frame, None
                    yield from decode(raw)
                elif len(self.frame) < MAX_FRAME:
                    self.frame.append(b)
                else:
                    self.frame = None
            self.rest = iter(self.port.read(left))

    def ask(self, image, command, body=b""):
        """command to the bootloader of the board of image, without waiting for an answer."""
        self.port.write(encode(BOARDS[image.board].type, BOOT, bytes((0, image.address, command)) + body))

    def answers(self, image, command, size, seconds):
        """What the board says to command, at least size bytes each, as long as seconds last."""
        head = bytes((image.address | 0x80, command))
        for module, payload in self.events(seconds):
            if module == BOOT and payload[:2] == head and len(payload) >= 2 + size:
                yield payload[2:]


def opened(open_port, path):
    """The port at path, its boards ready for commands."""
    port = open_port(path)
    if path == p(BOARDS["rtk"].port):
        port.sleep(RTK_QUIET_S)
    return port


# --- the version a board tells -------------------------------------------------------------------------------------

def version_in(board, module, data):
    """The version of board in a packet or line, None without one."""
    if board == "rtk":
        # $GNVER,000950*sum: two digits each.
        found = re.fullmatch(rb"\$(GNVER,(\d\d)(\d\d)(\d\d))\*([0-9A-Fa-f]{2})", data) if module is None else None
        if not found:
            return None
        check = 0
        for b in found[1]:
            check ^= b
        if check != int(found[5], 16):
            return None
        parts = [int(x) for x in found.groups()[1:4]]
    elif module == VERSIONS and len(data) == 9:
        parts = data[0:3] if board == "cutter" else data[3:6]
    else:
        return None
    return ".".join(str(x) for x in parts) if any(parts) else None


def heard(link, board, seconds):
    """The version board tells within seconds, None if it stays silent."""
    clock = link.port.clock
    until = clock() + seconds
    while (left := until - clock()) > 0:
        if board == "rtk":
            link.port.write(b"$GNVER\r\n")
        for module, data in link.events(min(left, 1.0)):
            if found := version_in(board, module, data):
                return found
    return None


# --- the image -----------------------------------------------------------------------------------------------------

def choose(board, version, tells, half):
    """The entry of IMAGES for the board that tells the version tells, or that an earlier flash left without one."""
    of_board = [i for i in IMAGES if i.board == board]
    if any(i.series for i in of_board):
        if tells:
            of_board = [i for i in of_board if tells.startswith(i.series + ".")]
        elif half and half["board"] == board:
            of_board = [i for i in of_board if i.address == half["address"]]
        else:
            raise Refused("UNKNOWN_LINE", f"{board} does not tell its version: which hardware it is stays unknown")
    found = [i for i in of_board if (i.version == version if version else i.offer)]
    if len(found) != 1:
        raise Refused("NO_IMAGE", f"no firmware {version or 'to offer'} for {board} {tells or 'without a version'}")
    return found[0]


def places(image):
    return sorted(glob.glob(os.path.join(p(FILES), BOARDS[image.board].folder, image.version + ".bin")))


def content(image):
    """The bytes of image, read once: what was checked is what is sent."""
    seen = places(image)
    for path in seen:
        with contextlib.suppress(OSError), open(path, "rb") as f:
            data = f.read(image.size + 1)
            if len(data) == image.size and hashlib.sha256(data).hexdigest() == image.sha256:
                return data
    if seen:
        raise Refused("BAD_IMAGE", f"{seen[0]} is not the firmware {image.version} of {image.board}")
    raise Refused("NO_IMAGE", f"the firmware {image.version} of {image.board} is not on this mower")


def scan():
    def there(image):
        try:
            return bool(content(image))
        except Refused:
            return False
    return {"boards": [{"board": i.board, "series": i.series, "version": i.version, "size": i.size, "found": there(i)}
                       for i in IMAGES if i.offer]}


# --- writing -------------------------------------------------------------------------------------------------------

def users(port):
    """The processes that have port open."""
    real, found = os.path.realpath(port), set()
    for fd in glob.glob("/proc/[0-9]*/fd/*"):
        with contextlib.suppress(OSError):
            if os.readlink(fd) == real:
                found.add(int(fd.split("/")[2]))
    return found - {os.getpid()}


def free(path):
    if found := users(path):
        raise Refused("PORT_BUSY", f"{path} is open in process {', '.join(map(str, sorted(found)))}")


def connect(link, image):
    """Whether the bootloader answers; the program of the board gives way to it."""
    clock, sleep = link.port.clock, link.port.sleep
    for _ in range(CONNECT_TRIES):
        at = clock()
        link.ask(image, CONNECT)
        for said in link.answers(image, CONNECT, 0, CONNECT_EVERY_S):
            say(f"{image.board} answers {said.hex()}")
            sleep(SETTLE_S)
            return True
        sleep(max(0.0, at + CONNECT_EVERY_S - clock()))
    return False


def write_info(link, image):
    body = image.size.to_bytes(4, "big") + INFO_VERSION
    for _ in range(INFO_TRIES):
        link.ask(image, INFO, body)
        for said in link.answers(image, INFO, len(body), ANSWER_S):
            if said[:len(body)] == body:
                link.port.sleep(SETTLE_S)
                return
    raise Refused("WRITE_FAILED", f"{image.board} does not take the length of the image")


def write_blocks(link, image, data, progress):
    blocks = [data[at:at + BLOCK_SIZE] for at in range(0, len(data), BLOCK_SIZE)]
    n = again = same = 0
    while n < len(blocks):
        progress("write", n * BLOCK_SIZE)
        body = n.to_bytes(2, "big") + crc16(blocks[n]).to_bytes(2, "big") + blocks[n]
        link.ask(image, BLOCK, body)
        go_to = n
        for said in link.answers(image, BLOCK, 3, BLOCK_ANSWER_S):
            number = int.from_bytes(said[:2], "big")
            # Another number is the block the board waits for, one after the last when it has them all.
            go_to = n + 1 if number == n and said[2] == OK else number
            break
        if go_to == n + 1:
            n, same = go_to, 0
            link.port.sleep(BREATH_S)
            continue
        again, same = again + 1, same + 1 if go_to == n else 1
        if go_to > len(blocks) or again > MAX_AGAIN or same > MAX_SAME:
            raise Refused("WRITE_FAILED", f"{image.board} does not take block {n} of {len(blocks)}")
        n = go_to
        link.port.sleep(QUIET_S)
        link.forget()


def check(link, image, crc):
    for _ in range(CHECK_TRIES):
        link.ask(image, CHECK)
        for said in link.answers(image, CHECK, 7, ANSWER_S):
            if said[:7] == crc.to_bytes(2, "big") + image.size.to_bytes(4, "big") + bytes((OK,)):
                return
            raise Refused("VERIFY_FAILED", f"{image.board} holds something else than was sent: {said[:7].hex()}")
    raise Refused("VERIFY_FAILED", f"{image.board} does not tell what it holds")


def write(link, image, data, progress):
    """data into the board, from the start again after a fault."""
    clock = link.port.clock
    began, crc, failed = clock(), crc16(data), None
    for n in range(1, ROUNDS + 1):
        if n > 1 and clock() - began > LAST_ROUND_S:
            break
        progress("connect", round=n)
        try:
            if not connect(link, image):
                if n == 1:
                    raise Refused("NO_ANSWER", f"the bootloader of {image.board} does not answer")
                raise Refused("WRITE_FAILED", f"{image.board} does not answer any more")
            progress("write")
            write_info(link, image)
            write_blocks(link, image, data, progress)
            progress("verify", len(data))
            check(link, image, crc)
            return
        except Refused as e:
            if e.code == "NO_ANSWER":
                raise
            say(f"round {n}: {e}")
            failed = e
    raise failed


def start(link, image, progress):
    """Out of the bootloader; done once the board tells the version of image."""
    clock = link.port.clock
    progress("start", image.size)
    link.ask(image, JUMP, bytes((OK,)))
    # What the cutter board told of the chassis board before the start does not count.
    link.forget()
    progress("wait", image.size)
    until, again, last = clock() + START_WAIT_S, clock() + START_AGAIN_S, None
    while (left := until - clock()) > 0:
        tells = heard(link, image.board, min(left, VERSION_WAIT_S))
        if tells == image.version:
            return
        last = tells or last
        if clock() >= again:
            link.ask(image, JUMP, bytes((OK,)))
            again = clock() + START_AGAIN_S
    if last:
        raise Refused("OTHER_VERSION", f"{image.board} tells {last}, not {image.version}")
    raise Refused("NO_VERSION", f"{image.board} tells no version after its start")


def silent(open_port, link=None, board=None):
    """A board that does not tell its version, None when all do. board has told it already, on the open link."""
    def first(link, boards):
        return next((b for b in boards if not heard(link, b, VERSION_WAIT_S)), None)

    for path in dict.fromkeys(where.port for where in BOARDS.values()):
        boards = [b for b, where in BOARDS.items() if where.port == path and b != board]
        if board and path == BOARDS[board].port:
            missing = first(link, boards)
        else:
            # Until the port says otherwise.
            missing = boards[0]
            if not users(p(path)):
                with contextlib.suppress(OSError), contextlib.closing(opened(open_port, p(path))) as port:
                    missing = first(Link(port), boards)
        if missing:
            return missing
    return None


def flash_board(st, board, version, open_port):
    """The whole way of one board; st goes to the disk before the first byte to its bootloader."""
    if board not in BOARDS:
        raise Refused("UNKNOWN_BOARD", f"no board {board}")
    before = st["half"]
    if before and before["board"] not in (None, board):
        raise Refused("HALF_WRITTEN", f"{before['board']} is half written and comes first")
    path = p(BOARDS[board].port)
    free(path)
    port = opened(open_port, path)
    try:
        link = Link(port)
        progress = Progress(port.clock)
        st["from"] = heard(link, board, VERSION_WAIT_S)
        image = choose(board, version, st["from"], before)
        data = content(image)
        unsure = bool(before and before["unsure"])
        st["to"], st["half"] = image.version, {"board": board, "address": image.address, "unsure": unsure}
        # From here on only a loss of power ends it early.
        for number in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
            signal.signal(number, signal.SIG_IGN)
        save(st)
        progress("connect", total=image.size)
        try:
            write(link, image, data, progress)
        except Refused as e:
            # Nothing was written: the board is as before if it still says so, or if it was silent before.
            if e.code == "NO_ANSWER" and (st["from"] is None or heard(link, board, VERSION_WAIT_S)):
                st["half"] = before
            raise
        start(link, image, progress)
        if unsure and (other := silent(open_port, link, board)):
            st["half"], st["message"] = UNKNOWN, f"{other} does not tell its version and may be half written"
        else:
            st["half"] = None
    finally:
        port.close()


def flash(board, version=None, open_port=Serial):
    if not os.path.isdir(p(HOME)):
        os.makedirs(p(HOME), 0o700)
        sync_dir(os.path.dirname(p(HOME)))
    with locked():
        st = {**NOTHING, **{k: v for k, v in load().items() if k in ("run", "half")}}
        st.update(run=st["run"] + 1, state="running", board=board)
        forget_progress()
        save(st)
        began, failed = time.monotonic(), None
        try:
            flash_board(st, board, version, open_port)
        except Refused as e:
            failed = e
        except OSError as e:
            failed = Refused("PORT", f"{type(e).__name__}: {e}")
        st.update(state="failed" if failed else "done", seconds=round(time.monotonic() - began))
        if failed:
            st.update(error=failed.code, message=str(failed))
        save(st)
        if failed:
            raise failed
        return {k: st[k] for k in ("board", "from", "to", "seconds")}


def settle(open_port=Serial):
    """Whether the boards are whole after a state that could not be read: a half written one has no program and tells no
    version. A board named in the state needs its flash all the same."""
    with locked():
        st = load()
        if st["half"] is None:
            return {"intact": True, "silent": None}
        if st["half"] != UNKNOWN:
            raise Refused("HALF_WRITTEN", f"{st['half']['board']} is half written, only its flash helps")
        forget_progress()
        for path in sorted({p(where.port) for where in BOARDS.values()}):
            free(path)
        missing = silent(open_port)
        if missing is None:
            save({**NOTHING, "run": st["run"]})
        return {"intact": missing is None, "silent": missing}


def main(args):
    calls = {("scan", 1): scan, ("flash", 2): flash, ("flash", 3): flash, ("status", 1): status, ("settle", 1): settle}
    call = calls.get((args[0] if args else "", len(args)))
    if call is None:
        print(__doc__, file=sys.stderr)
        return 2
    try:
        answer = call(*args[1:])
    except Refused as e:
        say(json.dumps({"error": e.code, "message": str(e)}))
        return 1
    except OSError as e:
        say(json.dumps({"error": "STATE", "message": f"{type(e).__name__}: {e}"}))
        return 1
    say(json.dumps(answer))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
