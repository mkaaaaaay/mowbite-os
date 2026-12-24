"""The repeater helper with real frames in a kernel. test_repeater.py runs this in a network namespace of its own:

  unshare -rn python3 -I host/test/repeater_probe.py

Namespaces joined by veth pairs: the mower with wlan0 to "home" (the router with a busybox udhcpd) and wlan1 to "air",
a bridge that stands in for the radio, with "phone" (busybox udhcpc) and "laptop" (a fixed address) on it. The
helper runs as in the unit, only its station list is fixed. Prints {probe: answer} as JSON; exit code 3 with the
reason where namespaces or busybox are missing.

  repeater_probe.py helper <state file>   the helper itself, started by the probe in the namespace of the mower
"""
import ipaddress
import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time

PROGRAMS = os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "mowbite_host", "programs")
sys.path.insert(0, PROGRAMS)
import repeater as r  # noqa: E402

NET = ipaddress.IPv4Network("192.168.77.0/24")
ROUTER, MOWER, LAPTOP = "192.168.77.1", "192.168.77.61", "192.168.77.177"
MAC = {"wlan0": "02:00:00:00:0a:01", "wlan1": "02:00:00:00:0b:01", "home0": "0c:00:00:00:00:01",
       "phone0": "0a:1b:2c:3d:4e:01", "laptop0": "0a:1b:2c:3d:4e:02"}
INTRUDER, STRANGER = "0a:1b:2c:3d:4e:03", "0c:00:00:00:00:99"
STATIONS = {r.mac_bytes(MAC["phone0"]), r.mac_bytes(MAC["laptop0"]), r.mac_bytes(INTRUDER)}
UDHCPC_SCRIPT = """#!/bin/sh
case "$1" in
  bound|renew)
    ip addr flush dev "$interface"
    ip addr add "$ip/$mask" dev "$interface"
    ip route add default via "$router" dev "$interface";;
esac
"""


class ProbeSystem(r.System):
    def stations(self):
        return set(STATIONS)


class Spaces:
    """The namespaces; the process stays in the one of the mower except while it runs something in another."""

    NAMES = ("home", "air", "phone", "laptop")

    def __init__(self):
        self.fds = {"mower": os.open("/proc/self/ns/net", os.O_RDONLY)}
        for name in self.NAMES:
            os.unshare(os.CLONE_NEWNET)
            self.fds[name] = os.open("/proc/self/ns/net", os.O_RDONLY)
        self.enter("mower")

    def enter(self, name):
        os.setns(self.fds[name], os.CLONE_NEWNET)

    def path(self, name):
        return f"/proc/{os.getpid()}/fd/{self.fds[name]}"

    def run(self, name, *args, check=True, timeout=15):
        self.enter(name)
        try:
            return subprocess.run(args, check=check, capture_output=True, text=True, timeout=timeout)
        finally:
            self.enter("mower")

    def popen(self, name, *args, **kw):
        self.enter(name)
        try:
            return subprocess.Popen(args, **kw)
        finally:
            self.enter("mower")

    def ip(self, name, *args):
        return self.run(name, "ip", *args)

    def write(self, name, path, value):
        self.enter(name)
        try:
            with open(path, "w") as f:
                f.write(value)
        finally:
            self.enter("mower")

    def raw(self, name, ifname, frame):
        self.enter(name)
        try:
            with socket.socket(socket.AF_PACKET, socket.SOCK_RAW) as s:
                s.bind((ifname, 0))
                s.send(frame)
        finally:
            self.enter("mower")


def build(ns):
    for name in ("mower", *Spaces.NAMES):
        ns.ip(name, "link", "set", "lo", "up")
    ns.ip("mower", "link", "add", "wlan0", "address", MAC["wlan0"], "type", "veth", "peer", "name", "home0",
          "address", MAC["home0"], "netns", ns.path("home"))
    ns.ip("mower", "link", "add", "wlan1", "address", MAC["wlan1"], "type", "veth", "peer", "name", "air0",
          "netns", ns.path("air"))
    ns.ip("air", "link", "add", "br0", "type", "bridge")
    for port, peer, space in (("air1", "phone0", "phone"), ("air2", "laptop0", "laptop")):
        ns.ip("air", "link", "add", port, "type", "veth", "peer", "name", peer, "address", MAC[peer], "netns",
              ns.path(space))
    for port in ("air0", "air1", "air2"):
        ns.ip("air", "link", "set", port, "master", "br0")
        ns.ip("air", "link", "set", port, "up")
    ns.ip("air", "link", "set", "br0", "up")
    ns.ip("home", "addr", "add", f"{ROUTER}/24", "dev", "home0")
    ns.ip("home", "link", "set", "home0", "up")
    ns.ip("mower", "addr", "add", f"{MOWER}/24", "dev", "wlan0")
    ns.ip("mower", "link", "set", "wlan0", "up")
    ns.ip("mower", "link", "set", "wlan1", "up")
    ns.ip("mower", "route", "add", "default", "via", ROUTER, "dev", "wlan0")
    for name in ("phone", "laptop"):
        ns.ip(name, "link", "set", f"{name}0", "up")
    # What the unit sets around the helper.
    for path, value in (("ipv4/ip_forward", "1"), ("ipv4/conf/wlan1/proxy_arp", "1"),
                        ("ipv4/conf/wlan1/proxy_arp_pvlan", "1"), ("ipv4/neigh/wlan0/proxy_delay", "0")):
        ns.write("mower", f"/proc/sys/net/{path}", value)


def proxies(ns):
    out = ns.ip("mower", "-4", "neigh", "show", "proxy").stdout
    return sorted(line.split()[0] for line in out.splitlines() if line.strip())


def host_routes(ns):
    out = ns.ip("mower", "-4", "route", "show", "dev", "wlan1").stdout
    return sorted(line.split()[0] for line in out.splitlines() if line.strip())


def ping(ns, name, address, tries=4):
    for _ in range(tries):
        if ns.run(name, "busybox", "ping", "-c", "1", "-W", "1", address, check=False).returncode == 0:
            return "ok"
    return "silent"


class Ear:
    """The ARP frames that come in on an interface of a namespace."""

    def __init__(self, ns, name, ifname):
        ns.enter(name)
        try:
            self.socket = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(r.ETH_P_ARP))
            self.socket.bind((ifname, r.ETH_P_ARP))
        finally:
            ns.enter("mower")
        self.socket.setblocking(False)

    def heard(self):
        out = []
        while True:
            try:
                frame, address = self.socket.recvfrom(4096)
            except BlockingIOError:
                return out
            if address[2] != r.PACKET_OUTGOING:
                out.append(frame[:42])


def until(test, seconds=4.0):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if test():
            return True
        time.sleep(0.1)
    return test()


def arp_frame(src_mac, sender_ip, target_ip, op=r.ARP_REQUEST):
    mac = r.mac_bytes(src_mac)
    return r.build_arp(r.BROADCAST_MAC, mac, op, mac, ipaddress.IPv4Address(sender_ip).packed, b"\0" * 6,
                       ipaddress.IPv4Address(target_ip).packed)


def probe(work):
    ns = Spaces()
    build(ns)
    result = {}
    conf = os.path.join(work, "udhcpd.conf")
    with open(conf, "w") as f:
        f.write(f"start 192.168.77.100\nend 192.168.77.150\ninterface home0\nlease_file {work}/leases\n"
                f"pidfile {work}/udhcpd.pid\noption subnet 255.255.255.0\noption router {ROUTER}\n"
                "option lease 120\n")
    open(os.path.join(work, "leases"), "w").close()
    script = os.path.join(work, "udhcpc.sh")
    with open(script, "w") as f:
        f.write(UDHCPC_SCRIPT)
    os.chmod(script, 0o755)
    state = os.path.join(work, "repeater.json")
    server = ns.popen("home", "busybox", "udhcpd", "-f", conf, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    helper_log = open(os.path.join(work, "helper.log"), "w")
    helper = ns.popen("mower", sys.executable, "-I", os.path.realpath(__file__), "helper", state,
                      stdout=helper_log, stderr=subprocess.STDOUT)
    try:
        if not until(lambda: os.path.exists(state)):
            raise RuntimeError("helper did not start")
        home, air = Ear(ns, "home", "home0"), Ear(ns, "phone", "phone0")
        # 1. DHCP through the helper: the address comes from the router.
        got = ns.run("phone", "busybox", "udhcpc", "-i", "phone0", "-f", "-q", "-n", "-t", "4", "-T", "1", "-s",
                     script, check=False, timeout=30)
        addr = [a["local"] for i in json.loads(ns.ip("phone", "-j", "-4", "addr", "show", "dev", "phone0").stdout)
                for a in i.get("addr_info", [])]
        phone = addr[0] if addr else None
        result["dhcp"] = "router" if phone and ipaddress.IPv4Address(phone) in NET and got.returncode == 0 else "none"
        until(lambda: phone in proxies(ns))
        result["phone entries"] = phone in proxies(ns) and f"{phone}" in host_routes(ns)
        with open(state) as f:
            result["state"] = json.load(f)
        # The hints to the home network and to the phone, whole frames as the helper built them.
        up, ap, me, router = (r.mac_bytes(MAC["wlan0"]), r.mac_bytes(MAC["wlan1"]), r.mac_bytes(MAC["phone0"]),
                              ipaddress.IPv4Address(ROUTER).packed)
        at = ipaddress.IPv4Address(phone or "0.0.0.0").packed
        result["hints"] = [
            r.build_arp(r.BROADCAST_MAC, up, r.ARP_REQUEST, up, at, b"\0" * 6, at) in home.heard(),
            r.build_arp(me, ap, r.ARP_REPLY, ap, router, me, at) in air.heard()]
        # 2. Both ways through the mower, without NAT.
        result["router to phone"] = ping(ns, "home", phone) if phone else "silent"
        result["phone to router"] = ping(ns, "phone", ROUTER)
        # 3. A device that brings its address along comes in after the probe.
        ns.ip("laptop", "addr", "add", f"{LAPTOP}/24", "dev", "laptop0")
        ns.ip("laptop", "route", "add", "default", "via", ROUTER)
        ping(ns, "laptop", ROUTER, tries=1)
        until(lambda: LAPTOP in proxies(ns))
        result["probe"] = r.build_arp(r.BROADCAST_MAC, up, r.ARP_REQUEST, up, r.ZERO_IP, b"\0" * 6,
                                      ipaddress.IPv4Address(LAPTOP).packed) in home.heard()
        result["laptop to router"] = ping(ns, "laptop", ROUTER)
        result["router to laptop"] = ping(ns, "home", LAPTOP)
        # 4. A station claiming the router, the mower, the broadcast address or the phone gets nothing.
        for target in (ROUTER, MOWER, "192.168.77.255", phone):
            ns.raw("laptop", "laptop0", arp_frame(INTRUDER, target, ROUTER))
        time.sleep(r.PROBE_S + 0.8)
        result["claims"] = proxies(ns)
        # 5. The laptop's address answers from another sender in the home network: let go at once.
        ns.raw("home", "home0", arp_frame(STRANGER, LAPTOP, ROUTER, op=r.ARP_REPLY))
        result["let go"] = until(lambda: LAPTOP not in proxies(ns), 2.0)
        result["after let go"] = proxies(ns)
        # 6. The helper ends: nothing of it stays.
        helper.send_signal(signal.SIGTERM)
        result["exit"] = helper.wait(timeout=10)
        result["left"] = proxies(ns) + host_routes(ns)
        result["phone"] = phone
    finally:
        if helper.poll() is None:
            helper.kill()
        server.kill()
        server.wait()
        helper_log.close()
    return result


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "helper":
        stop = []
        signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
        return r.run(ProbeSystem("wlan0", "wlan1"), sys.argv[2], stop)
    if not shutil.which("busybox"):
        print("no busybox", file=sys.stderr)
        return 3
    links = subprocess.run(["ip", "-o", "link"], capture_output=True, text=True).stdout.splitlines()
    if len(links) != 1:
        print("run in a network namespace of its own: unshare -rn", file=sys.stderr)
        return 3
    with tempfile.TemporaryDirectory() as work:
        try:
            result = probe(work)
        except PermissionError as error:
            print(f"no namespaces: {error}", file=sys.stderr)
            return 3
        print(json.dumps(result))
    return 0


if __name__ == "__main__":
    sys.exit(main())
