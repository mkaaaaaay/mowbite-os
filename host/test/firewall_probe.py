"""What the rules of nftables.py let through, tried with real packets in a kernel. test_cellular.py runs this in a
network namespace of its own, it refuses to run in one that has interfaces:

  unshare -rn python3 -I host/test/firewall_probe.py [guests]

Four namespaces joined by veth pairs: the mower in the middle, usb0 to "outside" (the mobile network), wlan0 to
"home" (the WLAN of the mower, with an address of the internet behind it) and wlan1 to "guest" (a device in the WLAN
the mower opens). The probes run without the rules ("open") and with the part of the mobile interface ("held"); with
the argument guests the probes of the guest run as well, and all of them also with the guests' WLAN off ("off"), on
with access to the app ("app") and, without the mobile part, on for the internet only ("internet"). Prints
{"forwarding": bool, "loaded": [bool, bool], <state>: {probe: answer}} and with guests "kept": bool; exit code 3
with the reason where the namespaces or libnftables are missing.
"""
import json
import os
import socket
import struct
import subprocess
import sys
import time

HOST = os.path.join(os.path.dirname(os.path.realpath(__file__)), "..")
sys.path[:0] = [HOST, os.path.join(HOST, "boot")]
from mowbite_host import nftables  # noqa: E402

MOWER, OUTSIDE = "10.99.0.2", "10.99.0.1"
MOWER_LAN, HOME = "10.98.0.2", "10.98.0.1"
MOWER6, OUTSIDE6 = "fd99::2", "fd99::1"
# Addresses of the internet: one behind the WLAN of the mower, one behind the mobile network.
PUBLIC, FAR = "203.0.113.1", "198.51.100.1"
GUEST_NET, MOWER_GUEST, GUEST = "10.88.7.0/24", "10.88.7.1", "10.88.7.2"
MOWER_GUEST6, GUEST6 = "fd88::1", "fd88::2"
# A second address of the guest that is not of the guests' network.
STRAY = "10.77.0.5"
DOORS = {1883: 1885, 9001: 9002}
# kbytes/s of the guests in the probe, and the datagrams of 1000 bytes one flood sends.
RATE, FLOOD = 125, 1000
PORTS = (32768, 60999)
WAIT = 0.4
SYN, FIN, RST, PSH, ACK, URG = 0x02, 0x01, 0x04, 0x08, 0x10, 0x20
OPEN, SILENT = "open", "silent"


class Spaces:
    """The three namespaces; the process stays in the one of the mower except while it opens a socket or runs ip in
    another."""

    def __init__(self):
        self.fds = {"mower": os.open("/proc/self/ns/net", os.O_RDONLY)}
        for name in ("outside", "home", "guest"):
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
    ns.ip("mower", "link", "add", "wlan0", "type", "veth", "peer", "name", "home0", "netns", ns.path("home"))
    ns.ip("mower", "link", "add", "wlan1", "type", "veth", "peer", "name", "guest0", "netns", ns.path("guest"))
    for name, dev, address in (("mower", "usb0", MOWER), ("outside", "out0", OUTSIDE), ("mower", "wlan0", MOWER_LAN),
                               ("home", "home0", HOME), ("mower", "wlan1", MOWER_GUEST), ("guest", "guest0", GUEST)):
        ns.ip(name, "address", "add", address + "/24", "dev", dev)
        ns.ip(name, "link", "set", dev, "up")
        ns.ip(name, "link", "set", "lo", "up")
    for name, dev, address in (("mower", "usb0", MOWER6), ("outside", "out0", OUTSIDE6),
                               ("mower", "wlan1", MOWER_GUEST6), ("guest", "guest0", GUEST6)):
        ns.ip(name, "address", "add", address + "/64", "dev", dev, "nodad")
    ns.ip("home", "address", "add", PUBLIC + "/32", "dev", "lo")
    ns.ip("outside", "address", "add", FAR + "/32", "dev", "lo")
    ns.ip("guest", "address", "add", STRAY + "/32", "dev", "guest0")
    ns.ip("guest", "route", "add", "default", "via", MOWER_GUEST)
    ns.ip("mower", "route", "add", PUBLIC + "/32", "via", HOME)
    ns.ip("mower", "route", "add", FAR + "/32", "via", OUTSIDE)
    ns.ip("mower", "route", "add", STRAY + "/32", "dev", "wlan1")
    for network in ("10.98.0.0/24", GUEST_NET):
        ns.ip("outside", "route", "add", network, "via", MOWER)
    for network in ("10.99.0.0/24", GUEST_NET, STRAY + "/32"):
        ns.ip("home", "route", "add", network, "via", MOWER_LAN)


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


def udp(ns, source, sport, to, address, dport, bind="0.0.0.0"):
    """A datagram from the port sport in source (of its address bind) to a socket on dport in the namespace to."""
    with ns.socket(to, socket.AF_INET, socket.SOCK_DGRAM) as receiver, \
            ns.socket(source, socket.AF_INET, socket.SOCK_DGRAM) as sender:
        receiver.bind(("0.0.0.0", dport))
        sender.bind((bind, sport))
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
        "forward to outside": udp(ns, "home", 40001, "outside", OUTSIDE, 40000),
    }
    for name, bits in (("syn", SYN), ("fin", FIN), ("null", 0), ("xmas", FIN | PSH | URG), ("ack", ACK)):
        out[f"tcp {name} to a closed port"] = flags(ns, bits)
    return out


def talk(ns, source, to, address, port, family=socket.AF_INET, bind=None):
    """A connection from source (of its address bind) to a listener on port in the namespace to, with data both
    ways: "open from <address the listener saw>"."""
    with ns.socket(to, family, socket.SOCK_STREAM) as server, ns.socket(source, family, socket.SOCK_STREAM) as client:
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(("::" if family == socket.AF_INET6 else "0.0.0.0", port))
        server.listen(1)
        try:
            if bind:
                client.bind((bind, 0))
            client.connect((address, port))
            peer, seen = server.accept()
            with peer:
                peer.settimeout(WAIT)
                client.sendall(b"ask")
                if peer.recv(16) != b"ask":
                    return "no data out"
                peer.sendall(b"answer")
                return f"{OPEN} from {seen[0]}" if client.recv(16) == b"answer" else "no data in"
        except TimeoutError:
            return SILENT
        except OSError as error:
            return f"refused ({error.strerror})"


def lands(ns, address, port, tries=1):
    """Connections of the guest to a port of the app on the mower, where listeners wait on that port and on its guest
    listener: the ports the connections came in on, as text."""
    servers = {}
    try:
        for listen in (port, DOORS[port]):
            servers[listen] = ns.socket("mower", socket.AF_INET, socket.SOCK_STREAM)
            servers[listen].setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            servers[listen].bind(("0.0.0.0", listen))
            servers[listen].listen(tries)
            servers[listen].settimeout(0.05)
        got = []
        for _ in range(tries):
            with ns.socket("guest", socket.AF_INET, socket.SOCK_STREAM) as client:
                try:
                    client.connect((address, port))
                except OSError:
                    continue
                for listen, server in servers.items():
                    try:
                        server.accept()[0].close()
                        got.append(str(listen))
                    except TimeoutError:
                        pass
        return " ".join(got) or SILENT
    finally:
        for server in servers.values():
            server.close()


def flood(ns, back):
    """FLOOD datagrams of 1000 bytes from the guest to the internet, or back to the guest as answers to one of its
    own: how many arrived."""
    with ns.socket("home", socket.AF_INET, socket.SOCK_DGRAM) as far, \
            ns.socket("guest", socket.AF_INET, socket.SOCK_DGRAM) as near:
        far.bind((PUBLIC, 40100))
        near.sendto(b"ask", (PUBLIC, 40100))
        try:
            _, seen = far.recvfrom(64)
        except TimeoutError:
            return 0
        sender, to, receiver = (far, seen, near) if back else (near, (PUBLIC, 40100), far)
        receiver.setblocking(False)
        count = 0

        def drain():
            nonlocal count
            try:
                while True:
                    count += len(receiver.recv(2048)) == 1000
            except BlockingIOError:
                pass
        for _ in range(FLOOD // 20):
            for _ in range(20):
                sender.sendto(bytes(1000), to)
            drain()
        time.sleep(0.1)
        drain()
        return count


def guest_probes(ns):
    return {
        "guest dhcp": udp(ns, "guest", 68, "mower", MOWER_GUEST, 67),
        "guest dhcp without an address of the network": udp(ns, "guest", 68, "mower", MOWER_GUEST, 67, bind=STRAY),
        "guest dns over udp": udp(ns, "guest", 40001, "mower", MOWER_GUEST, 53),
        "guest dns over tcp": talk(ns, "guest", "mower", MOWER_GUEST, 53),
        "guest dns from another network": udp(ns, "guest", 40001, "mower", MOWER_GUEST, 53, bind=STRAY),
        "guest to the app": lands(ns, MOWER_LAN, 1883),
        "guest to the app over websocket": lands(ns, MOWER_GUEST, 9001),
        "guest to the guest listener": talk(ns, "guest", "mower", MOWER_LAN, DOORS[1883]),
        "guest to ssh": talk(ns, "guest", "mower", MOWER_GUEST, 22),
        "guest to the internal listener": talk(ns, "guest", "mower", MOWER_LAN, 1884),
        "guest to a service over udp": udp(ns, "guest", 40001, "mower", MOWER_GUEST, 5353),
        "guest pings the mower": ping(ns, "guest", MOWER_GUEST),
        "guest over ipv6": talk(ns, "guest", "mower", MOWER_GUEST6, 53, family=socket.AF_INET6),
        "guest to the internet": talk(ns, "guest", "home", PUBLIC, 443),
        "guest to the internet over udp": udp(ns, "guest", 40001, "home", PUBLIC, 40000),
        "guest pings the internet": ping(ns, "guest", PUBLIC),
        "guest from another network to the internet": talk(ns, "guest", "home", PUBLIC, 443, bind=STRAY),
        "guest to the home network": talk(ns, "guest", "home", HOME, 445),
        "guest to the mobile network": talk(ns, "guest", "outside", FAR, 443),
        # One way is enough to cost data there or to reach a guest from there.
        "guest to the mobile network over udp": udp(ns, "guest", 40001, "outside", FAR, 40000),
        "mobile network to a guest over udp": udp(ns, "outside", 40001, "guest", GUEST, 40000),
        "home to a guest": talk(ns, "home", "guest", GUEST, 8080),
        "home to a guest over udp": udp(ns, "home", 40001, "guest", GUEST, 40000),
        "home to the guest listener": talk(ns, "home", "mower", MOWER_LAN, DOORS[1883]),
        "home to the app": talk(ns, "home", "mower", MOWER_LAN, 1883),
        "guest connections to the app at once": lands(ns, MOWER_LAN, 1883, tries=7),
        "guest sends": flood(ns, back=False),
        "guest receives": flood(ns, back=True),
    }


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
    guests = sys.argv[1:] == ["guests"]
    result = {"forwarding": forwarding(), "open": {**probes(ns), **(guest_probes(ns) if guests else {})}}
    table = nftables.Table()
    mobile = nftables.mobile("usb0", PORTS)
    on = {access: nftables.guests_on("wlan1", "wlan0", GUEST_NET, access, RATE, DOORS)
          for access in nftables.ACCESS}
    try:
        result["loaded"] = [table.hold("mobile", mobile), table.hold("mobile", mobile)]
        result["held"] = probes(ns)
        if not guests:
            print(json.dumps(result))
            return 0
        table.hold("guests", nftables.guests_off("wlan1", DOORS))
        result["off"] = {**probes(ns), **guest_probes(ns)}
        table.hold("guests", on["app"])
        result["app"] = {**probes(ns), **guest_probes(ns)}
        # The addresses the set of tries holds now are no difference.
        result["kept"] = not table.hold("guests", on["app"])
        nftables.Table().hold("guests", on["internet"])
        result["internet"] = guest_probes(ns)
    except nftables.Unavailable as error:
        print(error, file=sys.stderr)
        return 3
    print(json.dumps(result))
    return 0


if __name__ == "__main__":
    sys.exit(main())
