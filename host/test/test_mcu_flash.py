#!/usr/bin/env python3
"""mowbite_host/programs/mcu_flash.py, the firmware of the boards of a Tron, against boards that stand in for them.
  python3 -I host/test/test_mcu_flash.py
"""
import contextlib
import importlib.machinery
import importlib.util
import hashlib
import io
import json
import os
import pty
import random
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time
import tty
import unittest
from unittest import mock

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
PROGRAM = os.path.join(HERE, "../mowbite_host/programs/mcu_flash.py")
PLATFORM = os.path.join(HERE, "../../src/platform_tron/platform.yaml")


def program():
    loader = importlib.machinery.SourceFileLoader("mcu_flash", PROGRAM)
    module = importlib.util.module_from_spec(importlib.util.spec_from_loader("mcu_flash", loader))
    loader.exec_module(module)
    return module


mf = program()
FOLDER = "userdata/RobotData/upgrade/v1/mcu_bin"


def bytes_of(name, size):
    """The firmware of the tests: every byte value, so the escaped ones as well."""
    return bytes(random.Random(name).randrange(256) for _ in range(size))


FIRMWARE = {("rtk", "0.8", 1, "0.8.32", True): 1200, ("rtk", "0.9", 2, "0.9.50", True): 1900,
            ("rtk", "0.9", 2, "0.9.57", False): 2100, ("chassis", None, 0, "0.6.34", True): 168 * 9,
            ("cutter", None, 0, "0.6.36", True): 1500}
DATA = {(k[0], k[3]): bytes_of(f"{k[0]} {k[3]}", size) for k, size in FIRMWARE.items()}
IMAGES = tuple(mf.Image(b, s, a, v, size, hashlib.sha256(DATA[b, v]).hexdigest(), offer)
               for (b, s, a, v, offer), size in FIRMWARE.items())


class PowerCut(BaseException):
    pass


class Unit:
    """A board: its program, or the bootloader alone."""

    def __init__(self, board, version, address=0):
        self.board, self.version, self.address = board, version, address
        self.runs, self.flash, self.expect, self.size = version is not None, b"", 0, None
        # No bootloader; no program after a start; a flash that keeps other bytes this many times.
        self.deaf = self.stillborn = False
        self.bad = 0
        # Blocks refused once each, as if they came broken.
        self.refuses = set()
        self.connects = 0

    def got(self, payload):
        """The answer to a request, None for none."""
        address, command, body = payload[1], payload[2], payload[3:]
        if address != self.address or self.deaf:
            return None
        head = bytes((address | 0x80, command))
        if command == 0x01:
            self.connects += 1
            self.runs = False
            return head + bytes((0, 6, 0, 0, 6, 0))
        if self.runs:
            return None
        if command == 0x02:
            self.version, self.flash, self.expect = None, b"", 0
            self.size = int.from_bytes(body[:4], "big")
            return head + body
        if command == 0x04:
            number, crc, data = int.from_bytes(body[:2], "big"), int.from_bytes(body[2:4], "big"), body[4:]
            if number != self.expect:
                return head + self.expect.to_bytes(2, "big") + b"\xff"
            if crc != mf.crc16(data) or number in self.refuses:
                self.refuses.discard(number)
                return head + body[:2] + b"\xff"
            self.flash += data
            self.expect += 1
            return head + body[:2] + b"\0"
        if command == 0x08:
            held = self.flash
            if self.bad:
                self.bad -= 1
                held = b"\0" + held[1:]
            return head + mf.crc16(held).to_bytes(2, "big") + len(held).to_bytes(4, "big") + b"\0"
        if command == 0x10 and not self.stillborn:
            found = [v for (b, v), data in DATA.items() if b == self.board and data == self.flash]
            self.runs, self.version = bool(found), found[0] if found else None
        return None


class Wire:
    """The port, with time of its own that only passes while the program waits."""

    def __init__(self, *units, real=False):
        self.units = units
        self.time, self.real = 1000.0, real
        self.out, self.next_tell, self.next_noise, self.noise = [], self.clock(), self.clock(), 0
        self.writes, self.cut_at = 0, None
        # Corrections from the network are on: when the last byte for the receiver came, None when they are off.
        self.network, self.next_version = None, self.clock() + 2.0
        # What happens to the answer of this number: "lose", "break" (a wrong byte), "late" (s).
        self.answers, self.faults = 0, {}
        self.requests = []
        # The first board says nothing after its flash until this is set, None: it speaks at once.
        self.may_start = None

    def clock(self):
        return time.monotonic() if self.real else self.time

    def sleep(self, seconds):
        self.time += seconds

    def flush(self):
        self.out = [x for x in self.out if x[0] > self.clock()]

    def close(self):
        pass

    def tell(self, now):
        """What the programs of the boards say by themselves."""
        first = self.units[0]
        if first.board == "rtk":
            if now >= self.next_tell:
                self.out.append((now, b"$GNGGA,1*00\r\n"))
                self.next_tell = now + 1.0
            if self.network is not None and first.runs and now >= self.next_version:
                self.out.append((now, self.version_line(first)))
                self.next_version = now + 5.0
        elif first.runs and (self.may_start is None or self.may_start.is_set() or not first.flash):
            if now >= self.next_noise:
                # Another module, with bytes like the answers of the bootloaders.
                self.out.append((now, mf.encode(8, 4, bytes((0x80, (1, 2, 4, 8)[self.noise % 4])) + b"\xee" * 12)))
                self.next_noise, self.noise = now + 0.05, self.noise + 1
            if now >= self.next_tell:
                parts = [[int(x) for x in (u.version if u.runs else "0.0.0").split(".")] for u in self.units]
                self.out.append((now, mf.encode(8, 12, bytes(sum(parts, []) + [0, 0, 0]))))
                self.next_tell = now + 1.0

    @staticmethod
    def version_line(unit):
        text = "GNVER," + "".join(f"{int(x):02d}" for x in unit.version.split("."))
        check = 0
        for b in text.encode():
            check ^= b
        return f"${text}*{check:02X}\r\n".encode()

    def read(self, seconds):
        until = self.clock() + seconds
        while True:
            now = self.clock()
            self.tell(now)
            due = b"".join(data for at, data in sorted(self.out, key=lambda x: x[0]) if at <= now)
            if due or now >= until:
                self.out = [x for x in self.out if x[0] > now]
                return due
            self.time = min([until, now + 0.05] + [at for at, _ in self.out])

    def write(self, data):
        if self.writes == self.cut_at:
            raise PowerCut
        self.writes += 1
        now = self.clock()
        if self.network is not None and now - self.network <= 6.0:
            self.network = now
            return
        self.network = None
        if data == b"$GNVER\r\n":
            if self.units[0].runs:
                self.out.append((now + 0.01, self.version_line(self.units[0])))
            return
        assert data[0] == 0xA5 and data[-1] == 0x5A
        assert not set(data[1:-1]) & {0xA5, 0x5A}
        (module, payload), = mf.decode(data[1:-1])
        assert module == 37 and payload[0] == 0
        kind = data[3]
        unit = next((u for u in self.units if mf.BOARDS[u.board].type == kind), None)
        self.requests.append((unit and unit.board, payload[2]))
        # The cutter board passes on what is for the others, while its program runs.
        if unit is None or unit is not self.units[0] and not self.units[0].runs:
            return
        said = unit.got(payload)
        if said is None:
            return
        fault = self.faults.get(self.answers)
        self.answers += 1
        frame = mf.encode(kind, 37, said)
        if fault == "break":
            frame = frame[:4] + bytes((frame[4] ^ 1,)) + frame[5:]
        if fault != "lose":
            self.out.append((now + (fault if isinstance(fault, float) else 0.005), frame))


class Tests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = folder.name
        for name in ("userdata", "run", "dev"):
            os.mkdir(os.path.join(self.root, name))
        for (board, version), data in DATA.items():
            self.put(f"{FOLDER}/{mf.BOARDS[board].folder}/{version}.bin", data)
        self.signals = {}
        for patch in (mock.patch.object(mf, "ROOT", self.root), mock.patch.object(mf, "IMAGES", IMAGES),
                      mock.patch.object(mf.signal, "signal", self.signals.__setitem__),
                      mock.patch.object(mf, "say", lambda text: None)):
            patch.start()
            self.addCleanup(patch.stop)

    def put(self, path, data):
        path = os.path.join(self.root, path)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "wb") as f:
            f.write(data)

    def flash(self, wire, *args, other=None):
        """wire is the port of the board, other the one a flash may only listen on, None where it has no business."""
        def port(path):
            if path == os.path.join(self.root, mf.BOARDS[args[0]].port[1:]):
                return wire
            self.assertIsNotNone(other, path)
            if isinstance(other, OSError):
                raise other
            return other
        try:
            return mf.flash(*args, open_port=port)
        finally:
            if isinstance(other, Wire):
                self.assertEqual(other.requests, [])

    def refused(self, code, wire, *args):
        with self.assertRaises(mf.Refused) as caught:
            self.flash(wire, *args)
        self.assertEqual(caught.exception.code, code, str(caught.exception))
        said = mf.status()
        self.assertEqual((said["state"], said["error"]), ("failed", code))
        return said

    @staticmethod
    def ttyS9(cutter="0.6.35", chassis="0.6.31"):
        return Wire(Unit("cutter", cutter), Unit("chassis", chassis))

    @staticmethod
    def ttyS4(version="0.9.42", address=2):
        return Wire(Unit("rtk", version, address))

    # --- frames ---

    def test_frames(self):
        self.assertEqual(mf.encode(0, 37, b"\0\0\x01"), bytes.fromhex("a506030025000001 2f5a"))
        payload = bytes(range(150, 252)) + b"\x5a"
        raw = mf.encode(1, 37, payload)
        self.assertEqual(mf.decode(raw[1:-1]), [(37, payload)])
        self.assertEqual(mf.decode(raw[1:-2]), [])
        self.assertEqual(mf.decode(raw[1:8] + bytes((raw[8] ^ 1,)) + raw[9:-1]), [])
        self.assertEqual(mf.decode(b"\xf5\x04\0"), [])
        self.assertEqual(mf.crc16(b"123456789"), 0x4B37)

    def test_versions(self):
        self.assertEqual(mf.version_in("rtk", None, b"$GNVER,000950*68"), "0.9.50")
        for line in (b"$GNVER,000950*69", b"$GNVER,000950", b"$GNVER,950*58", b"$GNVER,000000*64"):
            self.assertIsNone(mf.version_in("rtk", None, line), line)
        data = bytes((0, 6, 36, 0, 6, 34, 0, 0, 0))
        self.assertEqual([mf.version_in(b, 12, data) for b in ("cutter", "chassis", "rtk")], ["0.6.36", "0.6.34", None])
        self.assertIsNone(mf.version_in("cutter", 13, data))
        self.assertIsNone(mf.version_in("cutter", 12, data[:6]))
        self.assertIsNone(mf.version_in("chassis", 12, bytes((0, 6, 36, 0, 0, 0, 0, 0, 0))))

    # --- the list ---

    def test_the_list(self):
        images = program().IMAGES
        offered = [(i.board, i.series) for i in images if i.offer]
        self.assertEqual(len(offered), len(set(offered)))
        self.assertEqual({i.board for i in images}, set(mf.BOARDS))
        self.assertEqual(len({i.sha256 for i in images}), len(images))
        for i in images:
            self.assertRegex(i.sha256, r"\A[0-9a-f]{64}\Z")
            # The address of an RTK board is its hardware: 0.7, 0.8 and 0.9 are 0, 1 and 2.
            self.assertEqual(i.address, int(i.series[-1]) - 7 if i.board == "rtk" else 0)
            self.assertEqual(i.series, i.version[:3] if i.board == "rtk" else None)
        # The driver locks the mower with firmware it does not know.
        with open(PLATFORM) as f:
            platform = f.read()
        for board in ("cutter", "chassis"):
            known = json.loads(re.search(rf"^    {board}_firmware: (\[.*\])$", platform, re.M)[1])
            self.assertLessEqual({i.version for i in images if i.board == board and i.offer}, set(known))

    def test_scan(self):
        os.unlink(f"{self.root}/{FOLDER}/chassis/0.6.34.bin")
        self.put(f"{FOLDER}/cutter/0.6.36.bin", b"other")
        # A second package with the right one.
        self.put("userdata/RobotData/upgrade/v2/mcu_bin/cutter/0.6.36.bin", DATA["cutter", "0.6.36"])
        self.assertEqual([(b["board"], b["series"], b["version"], b["found"]) for b in mf.scan()["boards"]],
                         [("rtk", "0.8", "0.8.32", True), ("rtk", "0.9", "0.9.50", True),
                          ("chassis", None, "0.6.34", False), ("cutter", None, "0.6.36", True)])
        self.assertEqual(mf.status()["state"], "idle")

    # --- a flash that goes through ---

    def test_each_board(self):
        for board, wire, old, new in (("cutter", self.ttyS9(), "0.6.35", "0.6.36"),
                                      ("chassis", self.ttyS9(), "0.6.31", "0.6.34"),
                                      ("rtk", self.ttyS4(), "0.9.42", "0.9.50"),
                                      ("rtk", self.ttyS4("0.8.30", 1), "0.8.30", "0.8.32")):
            with self.subTest(board, new=new):
                others = {u.board: u.version for u in wire.units if u.board != board}
                answer = self.flash(wire, board)
                self.assertEqual((answer["board"], answer["from"], answer["to"]), (board, old, new))
                unit = next(u for u in wire.units if u.board == board)
                self.assertEqual((unit.runs, unit.version, unit.flash), (True, new, DATA[board, new]))
                self.assertEqual({u.board: u.version for u in wire.units if u.board != board}, others)
                self.assertEqual({b for b, _ in wire.requests}, {board})
                said = mf.status()
                self.assertEqual((said["state"], said["intact"], said["error"]), ("done", True, None))
                self.assertLess(wire.time - 1000.0, 15.0)

    def test_the_same_and_a_named_version(self):
        wire = self.ttyS9("0.6.36", "0.6.34")
        self.assertEqual(self.flash(wire, "chassis")["from"], "0.6.34")
        wire = self.ttyS4("0.9.50")
        self.assertEqual(self.flash(wire, "rtk", "0.9.57")["to"], "0.9.57")
        self.assertEqual(self.flash(wire, "rtk")["to"], "0.9.50")
        self.assertEqual(mf.status()["run"], 3)

    def test_signals_end_no_flash(self):
        self.flash(self.ttyS9(), "cutter")
        self.assertEqual(self.signals, dict.fromkeys((signal.SIGTERM, signal.SIGINT, signal.SIGHUP), signal.SIG_IGN))

    # --- refused before the first byte ---

    def test_refused_before_the_first_byte(self):
        def nothing_sent(code, wire, *args):
            said = self.refused(code, wire, *args)
            self.assertTrue(said["intact"])
            self.assertEqual(wire.requests, [])
            self.assertEqual(self.signals, {})
        nothing_sent("UNKNOWN_LINE", self.ttyS4(None), "rtk")
        nothing_sent("NO_IMAGE", self.ttyS4("0.7.32", 0), "rtk")
        nothing_sent("NO_IMAGE", self.ttyS4(), "rtk", "0.8.32")
        nothing_sent("NO_IMAGE", self.ttyS9(), "cutter", "0.6.35")
        self.put(f"{FOLDER}/cutter/0.6.36.bin", DATA["cutter", "0.6.36"][:-1] + b"\0")
        nothing_sent("BAD_IMAGE", self.ttyS9(), "cutter")
        os.unlink(f"{self.root}/{FOLDER}/cutter/0.6.36.bin")
        nothing_sent("NO_IMAGE", self.ttyS9(), "cutter")
        with self.assertRaises(mf.Refused) as caught:
            mf.flash("battery")
        self.assertEqual(caught.exception.code, "UNKNOWN_BOARD")

    def test_a_board_without_a_bootloader(self):
        wire = self.ttyS9()
        wire.units[0].deaf = True
        said = self.refused("NO_ANSWER", wire, "cutter")
        self.assertTrue(said["intact"])
        self.assertEqual(set(wire.requests), {("cutter", 0x01)})

        # Silent since the request: it may hang in its bootloader.
        wire = self.ttyS9()
        got = wire.units[0].got

        def gone(payload):
            got(payload)
            wire.units[0].runs = False
        wire.units[0].got = gone
        self.assertFalse(self.refused("NO_ANSWER", wire, "cutter")["intact"])
        # Silent before and after: that flash changed nothing about it.
        wire = self.ttyS9(None, None)
        wire.units[0].deaf = True
        self.assertFalse(self.refused("NO_ANSWER", wire, "cutter")["intact"])
        self.flash(self.ttyS9(), "cutter")
        wire = self.ttyS9(None, None)
        wire.units[0].deaf = True
        self.assertTrue(self.refused("NO_ANSWER", wire, "cutter")["intact"])

    # --- faults on the line ---

    def test_answers_lost_broken_or_late(self):
        count = self.ttyS9()
        self.flash(count, "cutter")
        for fault in ("lose", "break", 1.003, 1.1, 1.3, 1.5):
            for n in range(count.answers):
                with self.subTest(fault=fault, answer=n):
                    wire = self.ttyS9()
                    wire.faults = {n: fault}
                    self.flash(wire, "cutter")
                    self.assertEqual(wire.units[0].flash, DATA["cutter", "0.6.36"])
                    self.assertEqual(wire.units[0].connects, 2 if n == 0 else 1)
                    # One fault does not make the program and the board talk past each other from then on.
                    self.assertLessEqual(len(wire.requests), len(count.requests) + 3)

    def test_many_faults(self):
        for seed in range(30):
            with self.subTest(seed=seed):
                chance = random.Random(seed)
                wire = self.ttyS9()
                wire.faults = {n: chance.choice(("lose", "break", 0.5, 1.2)) for n in range(400)
                               if chance.random() < 0.25}
                try:
                    self.flash(wire, "chassis")
                except mf.Refused as e:
                    self.assertIn(e.code, ("WRITE_FAILED", "VERIFY_FAILED"))
                    self.assertFalse(mf.status()["intact"])
                    self.flash(self.ttyS9("0.6.36", None), "chassis")
                else:
                    self.assertEqual(wire.units[1].flash, DATA["chassis", "0.6.34"])
                self.assertTrue(mf.status()["intact"])
                self.assertLess(wire.time - 1000.0, 290.0)

    def test_blocks_the_board_refuses(self):
        wire = self.ttyS9()
        wire.units[0].refuses = {0, 3, 8}
        self.flash(wire, "cutter")
        self.assertEqual((wire.units[0].connects, wire.units[0].flash), (1, DATA["cutter", "0.6.36"]))

    def test_a_board_that_never_takes_a_block(self):
        # Always block 4; back and forth between two, every other time one on.
        for wants, most in ((lambda n: 4, mf.MAX_SAME + 2), (lambda n: 3 - n % 2, 2 * (mf.MAX_AGAIN + 1))):
            wire = self.ttyS9()
            got, sent = wire.units[0].got, []

            def answer(payload):
                number = int.from_bytes(payload[3:5], "big")
                if payload[2] != 0x04 or number < 2:
                    return got(payload)
                sent.append(number)
                return bytes((0x80, 0x04)) + wants(number).to_bytes(2, "big") + b"\xff"
            wire.units[0].got = answer
            with mock.patch.object(mf, "ROUNDS", 1):
                self.assertFalse(self.refused("WRITE_FAILED", wire, "cutter")["intact"])
            self.assertLessEqual(len(sent), most)

    def test_a_board_that_takes_another_length(self):
        wire = self.ttyS9()
        got = wire.units[0].got

        def other(payload):
            said = got(payload)
            return said[:5] + bytes((said[5] ^ 1,)) + said[6:] if payload[2] == 0x02 else said
        wire.units[0].got = other
        self.assertFalse(self.refused("WRITE_FAILED", wire, "cutter")["intact"])
        self.assertNotIn(("cutter", 0x04), wire.requests)

    def test_wrong_bytes_in_the_flash(self):
        wire = self.ttyS9()
        wire.units[0].bad = 2
        self.flash(wire, "cutter")
        self.assertEqual(wire.units[0].connects, 3)
        wire = self.ttyS9()
        wire.units[0].bad = 9
        self.assertFalse(self.refused("VERIFY_FAILED", wire, "cutter")["intact"])
        self.assertNotIn(("cutter", 0x10), wire.requests)

    def test_no_or_another_version_after_the_start(self):
        wire = self.ttyS9()
        wire.units[0].stillborn = True
        self.assertFalse(self.refused("NO_VERSION", wire, "cutter")["intact"])
        wire = self.ttyS9("0.6.36", None)
        with mock.patch.dict(DATA, {("cutter", "0.6.36"): b"", ("cutter", "0.6.35"): DATA["cutter", "0.6.36"]}):
            self.assertFalse(self.refused("OTHER_VERSION", wire, "cutter")["intact"])
        self.flash(self.ttyS9(None, None), "cutter")
        self.assertTrue(mf.status()["intact"])

    def test_a_version_from_before_the_start_does_not_count(self):
        wire = self.ttyS9()
        wire.units[0].stillborn = True
        write = wire.write

        def tells(data):
            write(data)
            if wire.requests[-1:] == [("cutter", 0x08)]:
                wire.out.append((wire.time + 0.005, mf.encode(8, 12, bytes((0, 6, 36, 0, 6, 34, 0, 0, 0)))))
        wire.write = tells
        self.refused("NO_VERSION", wire, "cutter")

    def test_a_lost_start_is_said_again(self):
        wire = self.ttyS9()
        unit, got = wire.units[0], wire.units[0].got
        starts = []

        def deaf_once(payload):
            if payload[2] == 0x10:
                starts.append(wire.time)
                if len(starts) == 1:
                    return None
            return got(payload)
        unit.got = deaf_once
        self.flash(wire, "cutter")
        self.assertEqual(len(starts), 2)

    def test_the_longest_flash_ends_before_its_unit_is_killed(self):
        size = max(i.size for i in program().IMAGES)
        # A block took the vendor's tool 0.1 s.
        a_round = (mf.CONNECT_TRIES * mf.CONNECT_EVERY_S + 2 * mf.SETTLE_S + mf.INFO_TRIES * mf.ANSWER_S
                   + size / mf.BLOCK_SIZE * 0.15 + mf.MAX_AGAIN * (mf.BLOCK_ANSWER_S + mf.QUIET_S)
                   + mf.CHECK_TRIES * mf.ANSWER_S)
        listens = mf.RTK_QUIET_S + len(mf.BOARDS) * mf.VERSION_WAIT_S
        longest = mf.LOCK_WAIT_S + listens + mf.LAST_ROUND_S + a_round + mf.START_WAIT_S
        self.assertLess(longest, 290.0)
        wire = self.ttyS9()
        wire.units[0].bad = 9
        with mock.patch.object(mf, "LAST_ROUND_S", 1.0):
            self.refused("VERIFY_FAILED", wire, "cutter")
        self.assertEqual(wire.units[0].connects, 1)

    # MowBite OS was stopped right before, with corrections on their way: until 6 s without a byte the board hands all
    # to its receiver.
    def test_the_rtk_board_takes_commands_after_corrections(self):
        wire = self.ttyS4()
        wire.network = wire.clock()
        self.assertEqual(self.flash(wire, "rtk")["to"], "0.9.50")
        self.assertEqual(wire.units[0].connects, 1)

    # --- the power goes ---

    def test_power_cut_at_every_write(self):
        for board, make, again in (("cutter", self.ttyS9, lambda: self.ttyS9(None, None)),
                                   ("rtk", self.ttyS4, lambda: self.ttyS4(None))):
            whole = make()
            self.flash(whole, board)
            for n in range(whole.writes):
                with self.subTest(board, write=n):
                    wire = make()
                    wire.cut_at = n
                    with self.assertRaises(PowerCut):
                        self.flash(wire, board)
                    said = mf.status()
                    self.assertEqual((said["state"], said["board"]), ("cut", board))
                    # The first write of the RTK board asks for its version.
                    self.assertEqual(said["intact"], board == "rtk" and n == 0)
                    if said["intact"]:
                        continue
                    other = "chassis" if board == "cutter" else "cutter"
                    waiting = self.ttyS9()
                    self.assertFalse(self.refused("HALF_WRITTEN", waiting, other)["intact"])
                    self.assertEqual(waiting.requests, [])
                    # Refused for another reason it stays half as well.
                    with mock.patch.object(mf, "users", lambda path: {7}):
                        self.assertFalse(self.refused("PORT_BUSY", again(), board)["intact"])
                    wire = again()
                    self.flash(wire, board)
                    self.assertTrue(wire.units[0].runs)
                    self.assertEqual(mf.status()["intact"], True)

    def test_the_state_is_on_the_disk_before_the_first_byte(self):
        wire = self.ttyS9()
        got, seen = wire.units[0].got, []

        def look(payload):
            with open(f"{self.root}{mf.HOME}/state.json") as f:
                seen.append(json.load(f)["half"])
            return got(payload)
        wire.units[0].got = look
        synced = []
        with mock.patch.object(mf, "sync_dir", synced.append):
            self.flash(wire, "cutter")
        self.assertEqual(seen[0], {"board": "cutter", "address": 0, "unsure": False})
        # The new folder and each state.
        self.assertEqual(synced, [f"{self.root}/userdata"] + [f"{self.root}{mf.HOME}"] * 3)

    def test_a_state_that_cannot_be_read(self):
        self.flash(self.ttyS9(), "cutter")
        half = {**mf.load(), "half": {"board": "cutter"}}
        for text in ("", "{", "[]", '{"run": 1}', json.dumps(half)):
            self.put("userdata/mowbite-mcu/state.json", text.encode())
            said = mf.status()
            self.assertEqual((said["state"], said["board"], said["intact"]), ("cut", None, False))
        self.flash(self.ttyS9(), "chassis", other=self.ttyS4())
        self.assertTrue(mf.status()["intact"])

    def test_after_a_state_that_cannot_be_read_every_board_has_to_tell(self):
        def lost():
            self.put("userdata/mowbite-mcu/state.json", b"")
        silent = (("chassis", self.ttyS9(), self.ttyS4(None)), ("chassis", self.ttyS9(), OSError(5, "gone")),
                  ("cutter", self.ttyS9(chassis=None), self.ttyS4()), ("rtk", self.ttyS4(), self.ttyS9(chassis=None)),
                  ("rtk", self.ttyS4(), self.ttyS9(None, None)))
        os.makedirs(f"{self.root}{mf.HOME}")
        for board, wire, other in silent:
            with self.subTest(board, other=other):
                lost()
                self.flash(wire, board, other=other)
                said = mf.status()
                self.assertEqual((said["state"], said["error"], said["intact"]), ("done", None, False))
                # Any board may follow, and with the last silent one back all is well.
                self.flash(self.ttyS9(), "cutter", other=self.ttyS4())
                self.assertTrue(mf.status()["intact"])
        # Another program at the port of the other board.
        lost()
        with mock.patch.object(mf, "users", lambda path: {7} if path.endswith("ttyS4") else set()):
            self.flash(self.ttyS9(), "cutter")
        self.assertFalse(mf.status()["intact"])

    def state(self, **more):
        """A state on the disk that says nothing but more."""
        self.put("userdata/mowbite-mcu/state.json", json.dumps({**mf.NOTHING, **more}).encode())

    def test_a_state_with_other_keys_is_read(self):
        # As another version of the program may leave it.
        self.state(run=7, state="done", board="rtk", later={"a": 1})
        said = mf.status()
        self.assertEqual((said["run"], said["state"], said["intact"], said["unsure"]), (7, "done", True, False))
        self.assertNotIn("later", said)
        self.put("userdata/mowbite-mcu/state.json", b'{"half": null}')
        said = mf.status()
        self.assertEqual((said["run"], said["state"], said["intact"]), (0, "idle", True))
        self.state(run="x", half={"board": "cutter", "address": 0, "unsure": False, "later": 1})
        said = mf.status()
        self.assertEqual((said["run"], said["intact"], said["unsure"], said["half"]), (0, False, False, "cutter"))
        self.refused("HALF_WRITTEN", self.ttyS9(), "chassis")
        self.flash(self.ttyS9(None), "cutter")
        self.assertTrue(mf.status()["intact"])

    def test_a_half_that_is_not_clear_is_a_doubt(self):
        whole = {"board": "cutter", "address": 0, "unsure": False}
        for half in ({}, [], "", 0, False, "cutter", {"board": "cutter"}, {**whole, "board": "battery"},
                     {**whole, "board": ["cutter"]}, {**whole, "address": "0"}, {**whole, "unsure": None},
                     {**whole, "board": None}):
            with self.subTest(half=half):
                self.state(half=half)
                self.assertEqual(mf.load()["half"], mf.UNKNOWN)
                self.assertEqual((mf.status()["intact"], mf.status()["unsure"]), (False, True))
                self.assertIsNone(mf.status()["half"])
        for number in (0, 2, None, "1"):
            with self.subTest(format=number):
                self.state(format=number)
                self.assertEqual(mf.load()["half"], mf.UNKNOWN)

    # --- settle ---

    def settle(self, ttyS4, ttyS9):
        wires = {f"{self.root}/dev/ttyS4": ttyS4, f"{self.root}/dev/ttyS9": ttyS9}

        def port(path):
            if isinstance(wires[path], OSError):
                raise wires[path]
            return wires[path]
        try:
            return mf.settle(open_port=port)
        finally:
            for wire in wires.values():
                if isinstance(wire, Wire):
                    self.assertEqual(wire.requests, [])

    def test_settle(self):
        self.put("userdata/mowbite-mcu/state.json", b"{")
        self.put("run/mowbite-mcu/progress.json", b'{"phase": "write", "done": 5}')
        self.assertEqual((mf.status()["intact"], mf.status()["unsure"]), (False, True))
        ttyS9 = self.ttyS9()
        self.assertEqual(self.settle(self.ttyS4(), ttyS9), {"intact": True, "silent": None})
        self.assertEqual(ttyS9.writes, 0)
        self.assertFalse(os.path.exists(f"{self.root}{mf.RUN}/progress.json"))
        said = mf.status()
        self.assertEqual((said["state"], said["intact"], said["unsure"], said["error"]), ("idle", True, False, None))
        self.assertIsNone(said["half"])
        # The next flash asks no other board.
        self.flash(self.ttyS9(), "cutter")
        self.assertTrue(mf.status()["intact"])

    def test_settle_with_a_silent_board(self):
        for silent, ttyS4, ttyS9 in (
                ("rtk", self.ttyS4(None), self.ttyS9()), ("rtk", OSError(5, "gone"), self.ttyS9()),
                ("chassis", self.ttyS4(), self.ttyS9(chassis=None)),
                # Without the cutter board nobody tells of the chassis board either.
                ("cutter", self.ttyS4(), self.ttyS9(None)), ("cutter", self.ttyS4(), OSError(5, "gone"))):
            with self.subTest(silent):
                self.put("userdata/mowbite-mcu/state.json", b"{")
                self.assertEqual(self.settle(ttyS4, ttyS9), {"intact": False, "silent": silent})
                self.assertEqual((mf.status()["intact"], mf.status()["unsure"]), (False, True))
        ttyS4 = self.ttyS4()
        ttyS4.network, ttyS4.next_version = ttyS4.clock(), ttyS4.clock() + 20.0
        self.assertEqual(self.settle(ttyS4, self.ttyS9()), {"intact": True, "silent": None})

    def test_settle_refused(self):
        def refused(code, *wires):
            with self.assertRaises(mf.Refused) as caught:
                self.settle(*wires)
            self.assertEqual(caught.exception.code, code)
        nothing = AssertionError("no port to open")
        self.assertEqual(mf.settle(open_port=mock.Mock(side_effect=nothing)), {"intact": True, "silent": None})
        # A board that is known to be half written needs its flash, whatever it tells.
        for unsure in (False, True):
            self.state(half={"board": "cutter", "address": 0, "unsure": unsure})
            refused("HALF_WRITTEN", self.ttyS4(), self.ttyS9())
            self.assertEqual((mf.status()["intact"], mf.status()["unsure"]), (False, False))
        self.put("userdata/mowbite-mcu/state.json", b"{")
        for busy in ("ttyS4", "ttyS9"):
            with mock.patch.object(mf, "users", lambda path, busy=busy: {7} if path.endswith(busy) else set()):
                refused("PORT_BUSY", self.ttyS4(), self.ttyS9())
        with mf.locked(), mock.patch.object(mf, "LOCK_WAIT_S", 0.0):
            refused("BUSY", self.ttyS4(), self.ttyS9())
        self.assertEqual((mf.status()["intact"], mf.status()["unsure"]), (False, True))

    def test_a_cut_after_a_state_that_cannot_be_read_forgets_no_board(self):
        os.makedirs(f"{self.root}{mf.HOME}")
        for ends in ("cut", "failed"):
            with self.subTest(ends):
                self.put("userdata/mowbite-mcu/state.json", b"")
                wire = self.ttyS9()
                if ends == "cut":
                    wire.cut_at = 5
                    with self.assertRaises(PowerCut):
                        self.flash(wire, "cutter")
                else:
                    wire.units[0].stillborn = True
                    self.refused("NO_VERSION", wire, "cutter")
                self.refused("HALF_WRITTEN", self.ttyS9(), "chassis")
                self.flash(self.ttyS9(None), "cutter", other=self.ttyS4(None))
                self.assertFalse(mf.status()["intact"])
                self.flash(self.ttyS9(), "cutter", other=self.ttyS4())
                self.assertTrue(mf.status()["intact"])

    def test_a_port_that_goes(self):
        wire = self.ttyS9()
        write = wire.write

        def gone(data):
            if wire.writes > 5:
                raise OSError(5, "gone")
            write(data)
        wire.write = gone
        self.assertFalse(self.refused("PORT", wire, "cutter")["intact"])

    # --- status while it runs ---

    def test_status_while_it_runs(self):
        wire = self.ttyS9()
        got, seen = wire.units[0].got, []

        def look(payload):
            seen.append(mf.status())
            with self.assertRaises(mf.Refused) as caught, mock.patch.object(mf, "LOCK_WAIT_S", 0.0):
                mf.flash("chassis")
            self.assertEqual(caught.exception.code, "BUSY")
            return got(payload)
        wire.units[0].got = look
        with mock.patch.object(mf, "PROGRESS_S", 0.0):
            self.flash(wire, "cutter")
        self.assertEqual({(s["state"], s["board"], s["from"], s["to"], s["run"], s["intact"]) for s in seen},
                         {("running", "cutter", "0.6.35", "0.6.36", 1, False)})
        self.assertEqual(list(dict.fromkeys(s["phase"] for s in seen)), ["connect", "write", "verify", "start"])
        self.assertEqual([s["done"] for s in seen if s["phase"] == "write"], [0] + list(range(0, 1500, 168)))
        self.assertEqual({(s["total"], s["round"]) for s in seen}, {(1500, 1)})
        after = mf.status()
        self.assertEqual((after["state"], after["phase"], after["done"], after["round"]), ("done", None, None, None))

    def test_status_of_a_flash_that_begins_or_ends(self):
        self.flash(self.ttyS9(), "cutter")
        # The lock of the next one is there before its state, and a while longer than its end.
        after = {**mf.load(), "run": 2, "state": "running", "board": "chassis", "to": None}
        with mf.locked(), mock.patch.object(mf.time, "sleep", lambda seconds: mf.save(after)):
            said = mf.status()
        self.assertEqual((said["state"], said["board"], said["run"]), ("running", "chassis", 2))

    # --- the program itself, on a terminal ---

    def run_program(self, *args, **how):
        code = ("import importlib.machinery as m, importlib.util as u, sys, json\n"
                f"l = m.SourceFileLoader('mcu_flash', {PROGRAM!r})\n"
                "x = u.module_from_spec(u.spec_from_loader('mcu_flash', l)); l.exec_module(x)\n"
                f"x.IMAGES = tuple(x.Image(*i) for i in {[tuple(i) for i in IMAGES]!r})\n"
                "sys.exit(x.main(sys.argv[1:]))\n")
        return subprocess.Popen([sys.executable, "-I", "-B", "-c", code, *args], stdout=subprocess.PIPE, text=True,
                                env={**os.environ, "MCU_FLASH_ROOT": self.root}, **how)

    def said(self, *args):
        with self.run_program(*args) as done:
            out = done.communicate(timeout=60)[0]
        return done.returncode, json.loads(out.splitlines()[-1])

    def terminal(self, name):
        """(ours, theirs) of a terminal that stands for the port name."""
        ours, theirs = pty.openpty()
        tty.setraw(theirs)
        os.symlink(os.ttyname(theirs), f"{self.root}/dev/{name}")
        return ours, theirs

    @contextlib.contextmanager
    def boards_at(self, *ends):
        """The boards of each (ours, wire) answer in the time of the clock; closes ours."""
        over = threading.Event()

        def boards(ours, wire):
            os.set_blocking(ours, False)
            said = bytearray()
            while not over.is_set():
                with contextlib.suppress(OSError):
                    for b in os.read(ours, 4096):
                        said.append(b)
                        if b == (0x5A if said[0] == 0xA5 else 0x0A):
                            wire.write(bytes(said))
                            said.clear()
                with contextlib.suppress(OSError):
                    os.write(ours, wire.read(0))
                time.sleep(0.002)
        threads = [threading.Thread(target=boards, args=end) for end in ends]
        for thread in threads:
            thread.start()
        try:
            yield
        finally:
            over.set()
            for thread in threads:
                thread.join()
            for ours, _ in ends:
                os.close(ours)

    def test_settle_on_terminals(self):
        ends = []
        for name, *units in (("ttyS4", Unit("rtk", "0.9.42", 2)),
                             ("ttyS9", Unit("cutter", "0.6.35"), Unit("chassis", "0.6.31"))):
            ours, theirs = self.terminal(name)
            os.close(theirs)
            ends.append((ours, Wire(*units, real=True)))
        self.put("userdata/mowbite-mcu/state.json", b"")
        with self.boards_at(*ends):
            self.assertEqual(self.said("settle"), (0, {"intact": True, "silent": None}))
        self.assertEqual([wire.requests for _, wire in ends], [[], []])
        self.assertTrue(self.said("status")[1]["intact"])

    def test_the_program_on_a_terminal(self):
        ours, theirs = self.terminal("ttyS9")
        # The other program at the port.
        code, answer = self.said("flash", "cutter")
        self.assertEqual((code, answer["error"]), (1, "PORT_BUSY"))
        self.assertIn(str(os.getpid()), answer["message"])
        os.close(theirs)

        wire = Wire(Unit("cutter", "0.6.35"), Unit("chassis", "0.6.31"), real=True)
        # The flash does not end before the second one was refused, however slow this computer is.
        wire.may_start = threading.Event()
        with self.boards_at((ours, wire)), self.run_program("flash", "cutter") as flash:
            while not (seen := self.said("status")[1])["phase"]:
                self.assertIsNone(flash.poll())
            self.assertEqual((seen["state"], seen["board"], seen["to"]), ("running", "cutter", "0.6.36"))
            self.assertEqual(self.said("flash", "chassis")[1]["error"], "BUSY")
            flash.send_signal(signal.SIGTERM)
            wire.may_start.set()
            out = flash.communicate(timeout=60)[0]
        self.assertEqual(flash.returncode, 0, out)
        self.assertEqual(json.loads(out.splitlines()[-1])["to"], "0.6.36")
        self.assertEqual(wire.units[0].version, "0.6.36")
        code, status = self.said("status")
        self.assertEqual((code, status["state"], status["intact"], status["run"]), (0, "done", True, 2))
        self.assertEqual(os.stat(f"{self.root}{mf.HOME}").st_mode & 0o777, 0o700)
        self.assertEqual(os.stat(f"{self.root}{mf.RUN}").st_mode & 0o777, 0o700)

    def test_usage(self):
        for args in ([], ["flash"], ["flash", "a", "b", "c"], ["scan", "x"], ["settle", "rtk"], ["erase"]):
            with contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(mf.main(args), 2)


if __name__ == "__main__":
    unittest.main()
