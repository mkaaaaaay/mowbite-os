"""The watch over the router of the home WLAN (router.py): when its silence counts, and real pings in a kernel where a
test may have network namespaces.

  python3 -I host/test/test_router.py
"""
import json
import os
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import unittest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "boot"))
from mowbite_host import paths, router  # noqa: E402

ROUTER, OTHER = "192.168.2.1", "192.168.2.9"
MAC = "0c:00:00:00:00:01"


def reply(ident, sender=ROUTER, kind=router.ECHO_REPLY):
    body = struct.pack("!BBHHH", kind, 0, 0, ident, 1)
    return struct.pack("!BBHHHBBH4s4s", 0x45, 0, 28, 1, 0, 64, 1, 0, socket.inet_aton(sender),
                       socket.inet_aton("192.168.2.61")) + body


class Packets(unittest.TestCase):
    def test_a_ping_is_an_echo_with_a_right_checksum(self):
        packet = router.echo(0x1234, 7)
        self.assertEqual(struct.unpack("!BBxxHH", packet), (router.ECHO, 0, 0x1234, 7))
        self.assertEqual(router.checksum(packet), 0)

    def test_only_a_whole_reply_is_an_answer(self):
        self.assertEqual(router.answer(reply(5)), (ROUTER, 5))
        self.assertIsNone(router.answer(reply(5, kind=router.ECHO)))
        for length in range(28):
            self.assertIsNone(router.answer(reply(5)[:length]), length)
        self.assertIsNone(router.answer(b"\x60" + reply(5)[1:]))
        self.assertIsNone(router.answer(reply(5)[:9] + b"\x11" + reply(5)[10:]))
        self.assertIsNone(router.answer(b"\x41" + reply(5)[1:]))


class FakePing:
    """Answers while the router does; every ping made is one more."""

    def __init__(self, home):
        self.home = home
        home.opened += 1

    def ask(self, address):
        if self.home.fails:
            raise OSError(100, "Network is down")
        self.home.asked.append(address)
        self.waits = self.home.answers

    def answered(self, address):
        waits, self.waits = getattr(self, "waits", False), False
        return waits

    def close(self):
        self.home.closed += 1


class PingTest(unittest.TestCase):
    def answered(self, *packets):
        waiting = list(packets)

        class Socket:
            def recv(self, size):
                if not waiting:
                    raise BlockingIOError
                return waiting.pop(0)

        ping = object.__new__(router.Ping)
        ping.ident, ping.socket = 5, Socket()
        found = ping.answered(ROUTER)
        self.assertEqual(waiting, [])
        return found

    def test_only_the_router_answers_and_only_this_ping(self):
        self.assertFalse(self.answered())
        self.assertFalse(self.answered(reply(6), reply(5, sender=OTHER), reply(5, kind=router.ECHO), b""))
        self.assertTrue(self.answered(reply(6), reply(5), reply(5, sender=OTHER)))


class WatchTest(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.root)
        os.makedirs(self.root + "/proc/net")
        os.makedirs(self.root + "/sys/class/net/wlan0")
        self.carrier("1")
        self.now = 1000.0
        self.answers, self.fails = True, False
        # What the kernel tells of the address of the router: confirmed, only known, or there is no ip (None).
        self.confirmed, self.neighs, self.probes = False, 0, 0
        self.asked, self.opened, self.closed = [], 0, 0
        self.route(ROUTER)
        self.arp(MAC)
        self.watch = self.make()

    def make(self):
        return router.Watch(paths.Paths(self.root), "wlan0", ping=lambda iface: FakePing(self), run=self.neigh)

    def neigh(self, argv, timeout):
        if argv[3] == "change":
            self.assertEqual(argv, ["ip", "-4", "neigh", "change", ROUTER, "lladdr", MAC, "dev", "wlan0", "nud",
                                    "probe"])
            self.probes += 1
            self.probed = self.now
            return 0, "", ""
        self.assertEqual(argv, ["ip", "-4", "neigh", "show", ROUTER, "dev", "wlan0", "nud", "reachable"])
        # what the kernel says counts only a little after it asked
        self.assertEqual(self.now - self.probed, router.PROBE_S)
        self.neighs += 1
        if self.confirmed is None:
            raise FileNotFoundError(2, "No such file", "ip")
        return 0, f"{ROUTER} lladdr {MAC} \n" if self.confirmed else "", ""

    def write(self, name, text):
        with open(f"{self.root}/proc/net/{name}", "w") as f:
            f.write(text)

    def carrier(self, value):
        with open(self.root + "/sys/class/net/wlan0/carrier", "w") as f:
            f.write(value + "\n")

    def route(self, *gateways, iface="wlan0"):
        rows = ["wlan0\t0002A8C0\t00000000\t0001\t0\t0\t600\t00FFFFFF\t0\t0\t0\n"]
        for address in gateways:
            number = struct.unpack("=I", socket.inet_aton(address))[0]
            rows.append(f"{iface}\t00000000\t{number:08X}\t0003\t0\t0\t600\t00000000\t0\t0\t0\n")
        self.write("route", "Iface\tDestination\tGateway \tFlags\tRefCnt\tUse\tMetric\tMask\tMTU\tWindow\tIRTT\n"
                   + "".join(rows))

    def arp(self, mac, flags="0x2", iface="wlan0"):
        self.write("arp", "IP address       HW type     Flags       HW address            Mask     Device\n"
                   f"{ROUTER}      0x1         {flags}         {mac}     *        {iface}\n")

    def seconds(self, count):
        """The seconds until the router counts as silent, None when it does not."""
        for second in range(1, count + 1):
            self.now += 1
            if self.watch.look(self.now):
                return second
        return None

    def test_an_answering_router_is_asked_now_and_then(self):
        self.assertIsNone(self.seconds(60))
        self.assertAlmostEqual(len(self.asked), 60 / (router.ASK_S + 1), delta=2)
        self.assertEqual((set(self.asked), self.opened), ({ROUTER}, 1))

    def test_a_router_that_answered_and_goes_silent(self):
        self.seconds(20)
        self.answers = False
        before = len(self.asked)
        found = self.seconds(60)
        self.assertTrue(router.SILENT_S <= found <= router.SILENT_S + router.ASK_S + 1, found)
        self.assertGreaterEqual(len(self.asked) - before, router.SILENT_S / router.RETRY_S - 1)
        # it stays silent until it answers
        self.assertEqual(self.seconds(1), 1)
        self.answers = True
        self.seconds(2)
        self.assertIsNone(self.seconds(30))

    def test_a_single_answer_in_between_is_enough(self):
        self.seconds(20)
        for _ in range(5):
            self.answers = False
            self.assertIsNone(self.seconds(int(router.SILENT_S) - 1))
            self.answers = True
            self.assertIsNone(self.seconds(2))

    def test_a_router_that_never_answers_a_ping_does_not_count(self):
        self.answers = False
        self.assertIsNone(self.seconds(600))
        self.assertLess(len(self.asked), 200)

    def test_a_router_that_answers_no_arp_either_counts_at_once(self):
        self.answers = False
        for write in (lambda: self.arp("00:00:00:00:00:00", flags="0x0"), lambda: self.write("arp", "")):
            write()
            self.watch = self.make()
            self.assertIsNotNone(self.seconds(int(router.SILENT_S) + 2))

    def test_a_router_that_answers_pings_no_more_but_arp_is_not_silent_for_good(self):
        self.seconds(20)
        self.answers, self.confirmed = False, True
        self.assertIsNotNone(self.seconds(30))
        for _ in range(int(router.ARP_S - router.SILENT_S) - 2):
            self.now += 1
            self.assertTrue(self.watch.look(self.now))
        self.assertEqual((self.probes, self.neighs), (0, 0))
        for _ in range(4 + int(router.PROBE_S)):
            self.now += 1
            silent = self.watch.look(self.now)
        self.assertFalse(silent)
        self.assertIsNone(self.seconds(600))
        self.assertEqual((self.probes, self.neighs), (1, 1))
        # once it answers pings again they count again
        self.answers = True
        self.seconds(int(router.UNKNOWN_S) + 2)
        self.answers = False
        self.assertIsNotNone(self.seconds(30))

    def test_broadcasts_of_a_router_are_no_answer(self):
        # its address stays known all along, and is never confirmed
        for confirmed in (False, None):
            self.watch, self.answers, self.confirmed, self.neighs = self.make(), True, confirmed, 0
            self.seconds(20)
            self.answers = False
            self.assertIsNotNone(self.seconds(30))
            for second in range(1800):
                self.now += 1
                self.assertTrue(self.watch.look(self.now), second)
            self.assertAlmostEqual(self.neighs, 1800 / (router.CONFIRM_S + router.PROBE_S), delta=15)

    def test_an_address_the_kernel_loses_in_between_is_asked_for_anew(self):
        self.seconds(20)
        self.answers, self.confirmed = False, True
        while not self.probes:
            self.now += 1
            self.watch.look(self.now)
        self.arp("00:00:00:00:00:00", flags="0x0")
        for _ in range(10):
            self.now += 1
            self.assertTrue(self.watch.look(self.now))
        self.assertEqual((self.probes, self.neighs), (1, 0))
        self.arp(MAC)
        self.now += 1
        self.watch.look(self.now)
        self.assertEqual((self.probes, self.neighs), (2, 0))

    def test_without_a_connection_nobody_is_silent(self):
        self.seconds(20)
        self.answers = False
        self.seconds(10)
        # the route stays a while; the interface may also be gone
        for value in ("0", ""):
            self.carrier(value)
            self.assertIsNone(self.seconds(60))
        os.remove(self.root + "/sys/class/net/wlan0/carrier")
        self.assertIsNone(self.seconds(60))
        self.carrier("1")
        self.assertGreaterEqual(self.seconds(60), router.SILENT_S)

    def test_another_router_starts_anew(self):
        self.seconds(20)
        self.answers = False
        self.arp("0c:00:00:00:00:02")
        self.assertIsNone(self.seconds(60))
        # the one known goes silent even when it was not looked at for a while
        self.arp(MAC)
        self.watch.close()
        self.assertIsNotNone(self.seconds(int(router.SILENT_S) + 2))

    def test_a_pause_between_two_looks_is_no_silence(self):
        self.seconds(20)
        self.answers = False
        self.seconds(8)
        self.now += 600
        self.answers = True
        self.assertIsNone(self.seconds(10))

    def test_without_a_default_route_there_is_nobody_to_ask(self):
        self.route()
        self.assertIsNone(self.seconds(30))
        self.route(ROUTER, iface="usb0")
        self.assertIsNone(self.seconds(30))
        os.remove(self.root + "/proc/net/route")
        self.assertIsNone(self.seconds(30))
        self.write("route", "Iface\nwlan0\nwlan0\tx\ty\tz\nwlan0 00000000 1FFFFFFFF 0003\n")
        self.assertIsNone(self.seconds(30))
        self.assertEqual(self.asked, [])

    def test_a_ping_that_cannot_be_sent_is_one_without_an_answer(self):
        self.seconds(20)
        self.fails = True
        self.assertIsNotNone(self.seconds(int(router.SILENT_S + router.ASK_S) + 2))
        self.assertGreater(self.opened, 5)
        self.assertGreaterEqual(self.closed, self.opened - 1)
        self.fails = False
        self.seconds(2)
        self.assertIsNone(self.seconds(30))


class Kernel(unittest.TestCase):
    def test_real_pings(self):
        probe = os.path.join(HERE, "router_probe.py")
        try:
            done = subprocess.run(["unshare", "-rn", sys.executable, "-I", probe], capture_output=True, text=True,
                                  timeout=120)
        except (FileNotFoundError, subprocess.TimeoutExpired) as error:
            self.skipTest(f"no unshare: {error}")
        if done.returncode == 3 or done.stderr.startswith("unshare:"):
            self.skipTest(done.stderr.strip().splitlines()[-1])
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertEqual(json.loads(done.stdout), {
            "without a route": None, "router": "192.168.77.1", "answers": None, "hardware": "02:00:00:00:00:01",
            "confirmed": True, "only known": ["02:00:00:00:00:01", False],
            "goes silent": True, "answers ARP only": None, "never answered": None, "no connection": None, "down": None,
            "back": None, "an older connection": True, "asked": False,
            "mute": ["02:00:00:00:00:01", False]})


if __name__ == "__main__":
    unittest.main()
