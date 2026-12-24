"""What the rules of nftables.py let through, tried with real packets in a kernel. test_cellular.py runs this in a
network namespace of its own, it refuses to run in one that has interfaces:

  unshare -rn python3 -I host/test/firewall_probe.py [repeater | tunnel]

Namespaces joined by veth pairs: the mower in the middle, usb0 to "outside" (the mobile network), wlan0 to "home"
(the home WLAN, with its router and an address of the internet behind it) and wlan1 to "ap", a bridge whose ports to
"device" and "other" are isolated from each other like stations of an access point with isolation. As the helper of
the repeater does, the mower has no IPv4 address on wlan1, a route to each device over wlan1 and answers for the
devices in the home WLAN (proxy entries on wlan0) and for the home WLAN at the access point (proxy_arp and
proxy_arp_pvlan on wlan1). The probes run without the rules ("open") and with the part of the mobile interface
("held"); with the argument repeater the probes of the devices run as well, and all of them also with the repeater
off ("off") and on ("on"). With tunnel usb0 is the tunnel: its probes run without the rules ("open") and with them
("held"). Prints {"forwarding": bool, "loaded": [bool, bool], <state>: {probe: answer}} and with
repeater "kept": bool; exit code 3 with the reason where the namespaces or libnftables are missing.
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
MOWER_LAN6, HOME6 = "fd98::2", "fd98::1"
# The devices at the access point, with addresses of the home WLAN; a second address of the device that the helper
# took for no device.
DEVICE, OTHER, FORGED = "10.98.0.50", "10.98.0.51", "10.98.0.77"
MOWER_AP6, DEVICE6 = "fd88::1", "fd88::50"
PORTS = (32768, 60999)
WAIT = 0.4
SYN, FIN, RST, PSH, ACK, URG = 0x02, 0x01, 0x04, 0x08, 0x10, 0x20
OPEN, SILENT = "open", "silent"


class Spaces:
    """The namespaces; the process stays in the one of the mower except while it opens a socket or runs ip in
    another."""

    def __init__(self):
        self.fds = {"mower": os.open("/proc/self/ns/net", os.O_RDONLY)}
        for name in ("outside", "home", "ap", "device", "other"):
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
    ns.ip("mower", "link", "add", "wlan1", "type", "veth", "peer", "name", "ap0", "netns", ns.path("ap"))
    ns.ip("ap", "link", "add", "br0", "type", "bridge")
    ns.ip("ap", "link", "set", "ap0", "master", "br0")
    for name in ("device", "other"):
        ns.ip("ap", "link", "add", name, "type", "veth", "peer", "name", "sta0", "netns", ns.path(name))
        ns.ip("ap", "link", "set", name, "master", "br0")
        ns.ip("ap", "link", "set", "dev", name, "type", "bridge_slave", "isolated", "on")
    for name, dev in (("ap", "br0"), ("ap", "ap0"), ("ap", "device"), ("ap", "other"), ("mower", "wlan1")):
        ns.ip(name, "link", "set", dev, "up")
    for name, dev, address in (("mower", "usb0", MOWER), ("outside", "out0", OUTSIDE), ("mower", "wlan0", MOWER_LAN),
                               ("home", "home0", HOME), ("device", "sta0", DEVICE), ("other", "sta0", OTHER)):
        ns.ip(name, "address", "add", address + "/24", "dev", dev)
        ns.ip(name, "link", "set", dev, "up")
        ns.ip(name, "link", "set", "lo", "up")
    for name, dev, address in (("mower", "usb0", MOWER6), ("outside", "out0", OUTSIDE6), ("mower", "wlan0", MOWER_LAN6),
                               ("home", "home0", HOME6), ("mower", "wlan1", MOWER_AP6), ("device", "sta0", DEVICE6)):
        ns.ip(name, "address", "add", address + "/64", "dev", dev, "nodad")
    ns.ip("home", "address", "add", PUBLIC + "/32", "dev", "lo")
    ns.ip("outside", "address", "add", FAR + "/32", "dev", "lo")
    ns.ip("device", "address", "add", FORGED + "/32", "dev", "sta0")
    for name in ("device", "other"):
        ns.ip(name, "route", "add", "default", "via", HOME)
    ns.ip("device", "-6", "route", "add", "default", "via", MOWER_AP6)
    ns.ip("home", "-6", "route", "add", "fd88::/64", "via", MOWER_LAN6)
    ns.ip("mower", "route", "add", PUBLIC + "/32", "via", HOME)
    ns.ip("mower", "route", "add", FAR + "/32", "via", OUTSIDE)
    for address in (DEVICE, OTHER):
        ns.ip("mower", "route", "add", address + "/32", "dev", "wlan1")
        ns.ip("mower", "neigh", "add", "proxy", address, "dev", "wlan0")
    # Without its own check of the source the kernel lets through what the rules have to stop; on wlan1 without an
    # IPv4 address it would drop a forged one already.
    for path, value in (("ipv4/conf/wlan1/proxy_arp", 1), ("ipv4/conf/wlan1/proxy_arp_pvlan", 1),
                        ("ipv4/neigh/wlan0/proxy_delay", 0), ("ipv4/neigh/wlan1/proxy_delay", 0),
                        ("ipv4/conf/all/rp_filter", 0), ("ipv4/conf/wlan1/rp_filter", 0)):
        with open("/proc/sys/net/" + path, "w") as f:
            f.write(str(value))
    ns.ip("outside", "route", "add", "10.98.0.0/24", "via", MOWER)
    ns.ip("home", "route", "add", "10.99.0.0/24", "via", MOWER_LAN)
    # Neighbour discovery waits for the link-local addresses to leave their tentative state.
    deadline = time.monotonic() + 10
    for name in ns.fds:
        ns._enter(name)
        try:
            while time.monotonic() < deadline and subprocess.run(
                    ["ip", "-6", "-o", "addr", "show", "tentative"], capture_output=True, text=True).stdout.strip():
                time.sleep(0.1)
        finally:
            ns._enter("mower")


def forwarding():
    """Whether the mower forwards IPv4 and IPv6; switched on where the namespace lets it be written."""
    paths = ("/proc/sys/net/ipv4/ip_forward", "/proc/sys/net/ipv6/conf/all/forwarding")
    for path in paths:
        try:
            with open(path, "w") as f:
                f.write("1")
        except OSError:
            pass
    return all(open(path).read().strip() == "1" for path in paths)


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
        "tcp in, encrypted door": tcp_in(ns, "outside", socket.AF_INET, MOWER, 8443),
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


def device_probes(ns):
    return {
        "device to home": talk(ns, "device", "home", HOME, 8080),
        "device to the mower": talk(ns, "device", "mower", MOWER_LAN, 8080),
        "home to the device": talk(ns, "home", "device", DEVICE, 8080),
        "device to the other device": talk(ns, "device", "other", OTHER, 8080),
        "other device to the device": talk(ns, "other", "device", DEVICE, 8081),
        "forged source to home": udp(ns, "device", 40001, "home", HOME, 40000, bind=FORGED),
        "forged source to the mower": udp(ns, "device", 40001, "mower", MOWER_LAN, 40000, bind=FORGED),
        "forged source to the other device": udp(ns, "device", 40001, "other", OTHER, 40000, bind=FORGED),
        "device over ipv6 to home": talk(ns, "device", "home", HOME6, 8080, family=socket.AF_INET6),
        "home to the device over ipv6": talk(ns, "home", "device", DEVICE6, 8080, family=socket.AF_INET6),
        "device to the mobile network": talk(ns, "device", "outside", FAR, 443),
    }


def tunnel_probes(ns, tcp, udp_ports):
    out = {f"tcp {port}": tcp_in(ns, "outside", socket.AF_INET, MOWER, port)
           for port in (*tcp, 22, 53, 1883, 1884, 8443, 9001, 9003, 9997, 40000)}
    out.update({f"tcp {port}, ipv6": tcp_in(ns, "outside", socket.AF_INET6, MOWER6, port) for port in tcp})
    out.update({f"udp {port}": udp(ns, "outside", 40001, "mower", MOWER, port)
                for port in (*udp_ports, 53, 5353, 40000)})
    return {**out, "udp dns answer": udp(ns, "outside", 53, "mower", MOWER, 40000), "tcp out": tcp_out(ns),
            "ping in": ping(ns, "outside", MOWER),
            "tcp in from home": tcp_in(ns, "home", socket.AF_INET, MOWER_LAN, 1883),
            "forward from the tunnel": udp(ns, "outside", 40001, "home", HOME, 40000),
            "forward to the tunnel": udp(ns, "home", 40001, "outside", OUTSIDE, 40000)}


def tunnel(ns):
    from mowbite_host import remote
    result = {"forwarding": forwarding(), "open": tunnel_probes(ns, remote.TCP, remote.UDP)}
    # As the service has it: the rules stand as soon as any part sets the table.
    table = nftables.Table(always={"tunnel": nftables.tunnel("usb0", remote.TCP, remote.UDP)})
    try:
        table.hold("repeater", nftables.repeater_off("wlan1"))
        result["held"] = tunnel_probes(ns, remote.TCP, remote.UDP)
    except nftables.Unavailable as error:
        print(error, file=sys.stderr)
        return 3
    print(json.dumps(result))
    return 0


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
    if sys.argv[1:] == ["tunnel"]:
        return tunnel(ns)
    repeater = sys.argv[1:] == ["repeater"]
    result = {"forwarding": forwarding(), "open": {**probes(ns), **(device_probes(ns) if repeater else {})}}
    table = nftables.Table()
    mobile = nftables.mobile("usb0", PORTS)
    on = nftables.repeater_on("wlan1", "wlan0")
    try:
        result["loaded"] = [table.hold("mobile", mobile), table.hold("mobile", mobile)]
        result["held"] = probes(ns)
        if not repeater:
            print(json.dumps(result))
            return 0
        table.hold("repeater", nftables.repeater_off("wlan1"))
        result["off"] = {**probes(ns), **device_probes(ns)}
        table.hold("repeater", on)
        result["on"] = {**probes(ns), **device_probes(ns)}
        result["kept"] = not table.hold("repeater", on)
    except nftables.Unavailable as error:
        print(error, file=sys.stderr)
        return 3
    print(json.dumps(result))
    return 0


if __name__ == "__main__":
    sys.exit(main())
