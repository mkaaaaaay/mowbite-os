"""Whether the router of the home WLAN still answers the mower. A WLAN chip may stay connected and hand up nothing but
broadcasts: nothing else comes in, neither for the mower nor for the devices on its repeater, and only an ordinary
packet that stays without an answer tells.

Plain pings ask, so silence counts only of a router that answered one before, or that answers no ARP either; some
routers answer no ping at all. Which one answered is known by its hardware address, in memory only, and forgotten once
it answers ARP and no ping. Without a connection to the home WLAN nobody is silent.
"""
import os
import socket
import struct

from mowbite_host import command, files

# Asked this often, every RETRY_S while an answer is missing; without one for SILENT_S the router is silent.
ASK_S = 5.0
RETRY_S = 1.0
SILENT_S = 15.0
# A router that may just not answer pings is asked again this much later.
UNKNOWN_S = 60.0
# One that answered before and still answers ARP this long after the first ping without an answer does not answer pings
# any more. The kernel is made to ask for its address (nud probe) this often, and a little later it is confirmed (nud
# reachable) only by an answer: neither by a broadcast of the router nor by an older packet of a connection over it.
ARP_S = 60.0
CONFIRM_S = 5.0
PROBE_S = 2.0
# Longer than this without a look: what was asked before counts no more.
GAP_S = 10.0

ECHO_REPLY, ECHO = 0, 8
# linux/icmp.h: a raw socket with this filter gets only the types whose bit is 0.
SOL_RAW, ICMP_FILTER = 255, 1
RTF_GATEWAY = 0x2
ATF_COM = 0x2


def checksum(data):
    total = sum(struct.unpack(f"!{len(data) // 2}H", data))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return ~total & 0xFFFF


def echo(ident, number):
    head = struct.pack("!BBHHH", ECHO, 0, 0, ident, number)
    return struct.pack("!BBHHH", ECHO, 0, checksum(head), ident, number)


def answer(packet):
    """(sender, ident) of an echo reply in an IPv4 packet, else None."""
    if len(packet) < 20 or packet[0] >> 4 != 4 or packet[9] != socket.IPPROTO_ICMP:
        return None
    at = (packet[0] & 0x0F) * 4
    if at < 20 or len(packet) < at + 8 or packet[at] != ECHO_REPLY:
        return None
    return socket.inet_ntoa(packet[12:16]), struct.unpack("!H", packet[at + 4:at + 6])[0]


class Ping:
    """Pings over one interface that wait for nothing."""

    def __init__(self, iface):
        self.ident = struct.unpack("!H", os.urandom(2))[0]
        self.number = 0
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_RAW, socket.IPPROTO_ICMP)
        self.socket.setsockopt(SOL_RAW, ICMP_FILTER, struct.pack("I", 0xFFFFFFFF & ~(1 << ECHO_REPLY)))
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, iface.encode())
        self.socket.setblocking(False)

    def ask(self, address):
        self.number = (self.number + 1) & 0xFFFF
        self.socket.sendto(echo(self.ident, self.number), (address, 0))

    def answered(self, address):
        """Whether an answer of the address came in since the last call."""
        found = False
        while True:
            try:
                found = answer(self.socket.recv(2048)) == (address, self.ident) or found
            except BlockingIOError:
                return found

    def close(self):
        self.socket.close()


class Watch:
    """paths: Paths; iface: the interface of the home WLAN; ping, run: tests give their own."""

    def __init__(self, paths, iface, ping=Ping, run=command.run):
        self.paths, self.iface, self._open, self._run = paths, iface, ping, run
        self._ping = None
        # The router that is asked, when it was looked at last, the first ping since its last answer and the next one.
        self._router, self._looked, self._since, self._next = None, 0.0, None, 0.0
        # When the kernel is asked next whether the address is confirmed.
        self._confirm_at, self._probed = 0.0, None
        # The hardware address of the router that answered last.
        self._answers = None

    def look(self, now):
        """To be called about every second while it matters: True while the router is silent."""
        router = self.gateway() if self.connected() else None
        if router is None:
            self.close()
            return False
        if router != self._router or now - self._looked > GAP_S:
            self._router, self._since, self._next = router, None, now
        self._looked = now
        if self._answered(router):
            self._since, self._next = None, now + ASK_S
            self._answers = self.hardware(router) or self._answers
        if self._since is not None and now - self._since >= SILENT_S:
            hardware = self.hardware(router)
            if hardware is None or hardware != self._answers or now - self._since < ARP_S:
                self._probed = None
            elif self._probed is not None and now - self._probed >= PROBE_S:
                self._probed, self._confirm_at = None, now + CONFIRM_S
                if self.confirmed(router):
                    self._answers = None
            elif self._probed is None and now >= self._confirm_at:
                self.probe(router, hardware)
                self._probed = now
            if hardware is not None and hardware != self._answers:
                self._since, self._next = None, now + UNKNOWN_S
        if now >= self._next:
            self._ask(router)
            self._since = now if self._since is None else self._since
            self._next = now + RETRY_S
        return self._since is not None and now - self._since >= SILENT_S

    def close(self):
        if self._ping is not None:
            self._ping.close()
        self._ping, self._router = None, None

    # A ping that cannot be sent is one without an answer; the socket is made anew, its interface may be another now.
    def _ask(self, router):
        try:
            if self._ping is None:
                self._ping = self._open(self.iface)
            self._ping.ask(router)
        except OSError:
            self._drop()

    def _answered(self, router):
        try:
            return self._ping is not None and self._ping.answered(router)
        except OSError:
            self._drop()
            return False

    def _drop(self):
        if self._ping is not None:
            self._ping.close()
            self._ping = None

    def connected(self):
        """Whether the interface has its connection; its route may stay a while without."""
        return (files.read_text(f"{self.paths.prefix}/sys/class/net/{self.iface}/carrier") or "").strip() == "1"

    def gateway(self):
        """The address of the default route over the interface, None without one."""
        for line in (files.read_text(self.paths.prefix + "/proc/net/route") or "").splitlines()[1:]:
            fields = line.split()
            try:
                if fields[0] == self.iface and int(fields[1], 16) == 0 and int(fields[3], 16) & RTF_GATEWAY:
                    return socket.inet_ntoa(struct.pack("=I", int(fields[2], 16)))
            except (IndexError, ValueError, struct.error):
                continue
        return None

    def probe(self, address, hardware):
        """Makes the kernel ask a neighbour for its hardware address, which counts as not confirmed until it answers."""
        self._neigh("change", address, "lladdr", hardware, "dev", self.iface, "nud", "probe")

    def confirmed(self, address):
        """Whether the kernel takes the hardware address of a neighbour for confirmed; False when nothing tells."""
        return bool(self._neigh("show", address, "dev", self.iface, "nud", "reachable").strip())

    def _neigh(self, *args):
        try:
            code, out, _ = self._run(["ip", "-4", "neigh", *args], timeout=5)
        except OSError:
            return ""
        return out if code == 0 else ""

    def hardware(self, address):
        """The hardware address of a neighbour, None while it answers no ARP."""
        for line in (files.read_text(self.paths.prefix + "/proc/net/arp") or "").splitlines()[1:]:
            fields = line.split()
            try:
                if fields[0] == address and fields[-1] == self.iface and int(fields[2], 16) & ATF_COM:
                    return fields[3]
            except (IndexError, ValueError):
                continue
        return None
