"""What the rules of nftables.py let through, tried with real packets in a kernel. test_cellular.py runs this in a
network namespace of its own, it refuses to run in one that has interfaces:

  unshare -rn python3 -I host/test/firewall_probe.py

Three namespaces joined by veth pairs: the mower in the middle, usb0 to "outside" (the mobile network) and lan0 to
"home". Every probe runs once without the rules and once with them. Prints {"open": {probe: answer}, "loaded":
[bool, bool], "held": {probe: answer}}; exit code 3 with the reason where the namespaces or libnftables are missing.
"""
import json
import os
import socket
import struct
import subprocess
import sys

HOST = os.path.join(os.path.dirname(os.path.realpath(__file__)), "..")
sys.path[:0] = [HOST, os.path.join(HOST, "boot")]
from mowbite_host import nftables  # noqa: E402

MOWER, OUTSIDE = "10.99.0.2", "10.99.0.1"
MOWER_LAN, HOME = "10.98.0.2", "10.98.0.1"
MOWER6, OUTSIDE6 = "fd99::2", "fd99::1"
PORTS = (32768, 60999)
WAIT = 0.4
SYN, FIN, RST, PSH, ACK, URG = 0x02, 0x01, 0x04, 0x08, 0x10, 0x20
OPEN, SILENT = "open", "silent"


class Spaces:
    """The three namespaces; the process stays in the one of the mower except while it opens a socket or runs ip in
    another."""

    def __init__(self):
        self.fds = {"mower": os.open("/proc/self/ns/net", os.O_RDONLY)}
        for name in ("outside", "home"):
            os.unshare(os.CLONE_NEWNET)
            self.fds[name] = os.open("/proc/self/ns/net", os.O_RDONLY)
        self._enter("mower")

    def _enter(self, name):
        os.setns(self.fds[name], os.CLONE_NEWNET)

    def path(self, name):
        return f"/proc/{os.getpid()}/fd/{self.fds[name]}"

    def ip(self, name, *args):
        self._enter(name)
        try:
            subprocess.run(["ip", *args], check=True, capture_output=True, text=True, timeout=10)
        finally:
            self._enter("mower")

    def socket(self, name, *args):
        self._enter(name)
        try:
            sock = socket.socket(*args)
        finally:
            self._enter("mower")
        sock.settimeout(WAIT)
        return sock


def build(ns):
    ns.ip("mower", "link", "add", "usb0", "type", "veth", "peer", "name", "out0", "netns", ns.path("outside"))
    ns.ip("mower", "link", "add", "lan0", "type", "veth", "peer", "name", "home0", "netns", ns.path("home"))
    for name, dev, address in (("mower", "usb0", MOWER), ("outside", "out0", OUTSIDE), ("mower", "lan0", MOWER_LAN),
                               ("home", "home0", HOME)):
        ns.ip(name, "address", "add", address + "/24", "dev", dev)
        ns.ip(name, "link", "set", dev, "up")
        ns.ip(name, "link", "set", "lo", "up")
    ns.ip("mower", "address", "add", MOWER6 + "/64", "dev", "usb0", "nodad")
    ns.ip("outside", "address", "add", OUTSIDE6 + "/64", "dev", "out0", "nodad")
    ns.ip("outside", "route", "add", "10.98.0.0/24", "via", MOWER)
    ns.ip("home", "route", "add", "10.99.0.0/24", "via", MOWER_LAN)


def forwarding():
    """Whether the mower forwards IPv4; switched on where the namespace lets it be written."""
    path = "/proc/sys/net/ipv4/ip_forward"
    try:
        with open(path, "w") as f:
            f.write("1")
    except OSError:
        pass
    with open(path) as f:
        return f.read().strip() == "1"


def tcp_in(ns, source, family, address, port):
    """A connection from source to a listener of the mower."""
    with ns.socket("mower", family, socket.SOCK_STREAM) as server, \
            ns.socket(source, family, socket.SOCK_STREAM) as client:
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((address, port))
        server.listen(1)
        try:
            client.connect((address, port))
        except TimeoutError:
            return SILENT
        except OSError as error:
            return f"refused ({error.strerror})"
        return OPEN


def tcp_out(ns):
    """A connection of the mower to a listener outside, with data both ways."""
    with ns.socket("outside", socket.AF_INET, socket.SOCK_STREAM) as server, \
            ns.socket("mower", socket.AF_INET, socket.SOCK_STREAM) as client:
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((OUTSIDE, 443))
        server.listen(1)
        try:
            client.connect((OUTSIDE, 443))
            peer, _ = server.accept()
            with peer:
                peer.settimeout(WAIT)
                client.sendall(b"ask")
                if peer.recv(16) != b"ask":
                    return "no data out"
                peer.sendall(b"answer")
                return OPEN if client.recv(16) == b"answer" else "no data in"
        except TimeoutError:
            return SILENT
        except OSError as error:
            return f"refused ({error.strerror})"


def udp(ns, source, sport, to, address, dport):
    """A datagram from the port sport in source to a socket on dport in the namespace to."""
    with ns.socket(to, socket.AF_INET, socket.SOCK_DGRAM) as receiver, \
            ns.socket(source, socket.AF_INET, socket.SOCK_DGRAM) as sender:
        receiver.bind(("0.0.0.0", dport))
        sender.bind(("0.0.0.0", sport))
        sender.sendto(b"datagram", (address, dport))
        try:
            return OPEN if receiver.recv(64) == b"datagram" else "other data"
        except TimeoutError:
            return SILENT


def checksum(data):
    data += b"\0" * (len(data) % 2)
    total = sum(struct.unpack(f"!{len(data) // 2}H", data))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return ~total & 0xFFFF


def ping(ns, source, address):
    """An echo request from source and the reply to it."""
    with ns.socket(source, socket.AF_INET, socket.SOCK_RAW, socket.IPPROTO_ICMP) as sock:
        ident = 0x4D42
        body = struct.pack("!BBHHH", 8, 0, 0, ident, 1) + b"probe"
        sock.sendto(body[:2] + struct.pack("!H", checksum(body)) + body[4:], (address, 0))
        try:
            while True:
                packet, sender = sock.recvfrom(256)
                header = (packet[0] & 0x0F) * 4
                kind, _, _, got = struct.unpack_from("!BBHH", packet, header)
                if sender[0] == address and kind == 0 and got == ident:
                    return OPEN
        except TimeoutError:
            return SILENT


def flags(ns, bits):
    """A TCP segment with these flags from outside to a port of the mower nothing listens on: the kernel refuses
    with RST what reaches it."""
    sport, dport = 45000 + bits, 9
    with ns.socket("outside", socket.AF_INET, socket.SOCK_RAW, socket.IPPROTO_TCP) as sock:
        segment = struct.pack("!HHIIBBHHH", sport, dport, 1000, 2000 if bits & ACK else 0, 5 << 4, bits, 1024, 0, 0)
        pseudo = socket.inet_aton(OUTSIDE) + socket.inet_aton(MOWER) + struct.pack("!BBH", 0, 6, len(segment))
        segment = segment[:16] + struct.pack("!H", checksum(pseudo + segment)) + segment[18:]
        sock.sendto(segment, (MOWER, 0))
        try:
            while True:
                packet, sender = sock.recvfrom(256)
                header = (packet[0] & 0x0F) * 4
                source, target, _, _, _, got = struct.unpack_from("!HHIIBB", packet, header)
                if sender[0] == MOWER and (source, target) == (dport, sport) and got & RST:
                    return "refused"
        except TimeoutError:
            return SILENT


def probes(ns):
    low, high = PORTS
    out = {
        "tcp in, service port": tcp_in(ns, "outside", socket.AF_INET, MOWER, 1883),
        "tcp in, high port": tcp_in(ns, "outside", socket.AF_INET, MOWER, 40000),
        "tcp in, ipv6": tcp_in(ns, "outside", socket.AF_INET6, MOWER6, 1883),
        "tcp out": tcp_out(ns),
        "tcp in from home": tcp_in(ns, "home", socket.AF_INET, MOWER_LAN, 1883),
        "udp in, service port": udp(ns, "outside", 40001, "mower", MOWER, 5353),
        "udp in, high ports": udp(ns, "outside", 40001, "mower", MOWER, 40000),
        "udp dns answer": udp(ns, "outside", 53, "mower", MOWER, 40000),
        "udp dns answer, lowest port": udp(ns, "outside", 53, "mower", MOWER, low),
        "udp dns answer, highest port": udp(ns, "outside", 53, "mower", MOWER, high),
        "udp from 53 below the range": udp(ns, "outside", 53, "mower", MOWER, low - 1),
        "udp from 53 above the range": udp(ns, "outside", 53, "mower", MOWER, high + 1),
        "udp from 53 to a service port": udp(ns, "outside", 53, "mower", MOWER, 5353),
        "udp ntp answer": udp(ns, "outside", 123, "mower", MOWER, 40000),
        "udp dhcp answer": udp(ns, "outside", 67, "mower", MOWER, 68),
        "udp from 67 to a high port": udp(ns, "outside", 67, "mower", MOWER, 40000),
        "ping in": ping(ns, "outside", MOWER),
        "ping out": ping(ns, "mower", OUTSIDE),
        "forward from outside": udp(ns, "outside", 40001, "home", HOME, 40000),
    }
    for name, bits in (("syn", SYN), ("fin", FIN), ("null", 0), ("xmas", FIN | PSH | URG), ("ack", ACK)):
        out[f"tcp {name} to a closed port"] = flags(ns, bits)
    return out


def main():
    if [name for _, name in socket.if_nameindex()] != ["lo"]:
        print("not in a network namespace of its own", file=sys.stderr)
        return 2
    try:
        ns = Spaces()
        build(ns)
    except (OSError, subprocess.SubprocessError) as error:
        print(f"no namespaces: {getattr(error, 'stderr', '') or error}".strip(), file=sys.stderr)
        return 3
    result = {"forwarding": forwarding(), "open": probes(ns)}
    table = nftables.Table()
    try:
        result["loaded"] = [table.hold("usb0", PORTS), table.hold("usb0", PORTS)]
    except nftables.Unavailable as error:
        print(error, file=sys.stderr)
        return 3
    result["held"] = probes(ns)
    print(json.dumps(result))
    return 0


if __name__ == "__main__":
    sys.exit(main())
