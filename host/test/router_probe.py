"""The watch over the router with real packets in a kernel. test_router.py runs this in a network namespace of its own:

  unshare -rn python3 -I host/test/router_probe.py

A veth pair joins the mower (wlan0) and the router. Prints {probe: answer} as JSON; exit code 3 with the reason where
the kernel lets a test have no namespaces.
"""
import json
import os
import socket
import struct
import subprocess
import sys
import tempfile
import time

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "boot"))
from mowbite_host import paths, router  # noqa: E402

ROUTER, MOWER, MAC, FAR = "192.168.77.1", "192.168.77.2", "02:00:00:00:00:01", "10.9.9.9"


def sh(line):
    subprocess.run(line, shell=True, check=True)


def broadcast(raw):
    """The router asks everybody for the address of somebody else."""
    mac = bytes.fromhex(MAC.replace(":", ""))
    raw.send(b"\xff" * 6 + mac + b"\x08\x06" + struct.pack("!HHBBH", 1, 0x800, 6, 4, 1) + mac
             + socket.inet_aton(ROUTER) + bytes(6) + socket.inet_aton("192.168.77.200"))


def main():
    if len(subprocess.run(["ip", "-o", "link"], capture_output=True, text=True).stdout.splitlines()) != 1:
        print("run in a network namespace of its own: unshare -rn", file=sys.stderr)
        return 3
    here = os.open("/proc/self/ns/net", os.O_RDONLY)
    try:
        os.unshare(os.CLONE_NEWNET)
    except PermissionError as error:
        print(f"no namespaces: {error}", file=sys.stderr)
        return 3
    home = os.open("/proc/self/ns/net", os.O_RDONLY)
    os.setns(here, os.CLONE_NEWNET)
    sh(f"ip link add wlan0 type veth peer name home0 address {MAC} netns /proc/{os.getpid()}/fd/{home}")
    sh(f"ip addr add {MOWER}/24 dev wlan0; ip link set wlan0 up")
    os.setns(home, os.CLONE_NEWNET)
    sh(f"ip addr add {ROUTER}/24 dev home0; ip link set home0 up; ip link set lo up")
    os.setns(here, os.CLONE_NEWNET)
    result = {}
    # Only /proc/net of the namespace is read, /sys shows another one; the clock runs faster than the packets need.
    with tempfile.TemporaryDirectory() as root:
        where = paths.Paths(root)
        os.makedirs(root + "/proc/net")
        os.makedirs(root + "/sys/class/net/wlan0")

        def tables():
            link = subprocess.run(["ip", "-o", "link", "show", "wlan0"], capture_output=True, text=True, check=True)
            with open(root + "/sys/class/net/wlan0/carrier", "w") as f:
                f.write("1\n" if "LOWER_UP" in link.stdout else "0\n")
            for name in ("route", "arp"):
                with open(f"/proc/thread-self/net/{name}") as f, open(f"{root}/proc/net/{name}", "w") as copy:
                    copy.write(f.read())

        def look(watch, now):
            tables()
            return watch.look(now)

        def silent_after(watch, now, seconds=90):
            for second in range(seconds):
                if look(watch, now + second):
                    return second
                time.sleep(0.05)
            return None

        watch = router.Watch(where, "wlan0")
        tables()
        result["without a route"] = watch.gateway()
        sh(f"ip route add default via {ROUTER} dev wlan0")
        tables()
        result["router"] = watch.gateway()
        result["answers"] = silent_after(watch, 1000.0)
        result["hardware"] = watch.hardware(ROUTER)
        result["confirmed"] = watch.confirmed(ROUTER)
        # As after a broadcast of the router: known, not confirmed.
        sh(f"ip neigh change {ROUTER} lladdr {MAC} nud stale dev wlan0")
        tables()
        result["only known"] = [watch.hardware(ROUTER), watch.confirmed(ROUTER)]
        sh(f"ip neigh change {ROUTER} lladdr {MAC} nud reachable dev wlan0")
        os.setns(home, os.CLONE_NEWNET)
        with open("/proc/sys/net/ipv4/icmp_echo_ignore_all", "w") as f:
            f.write("1")
        os.setns(here, os.CLONE_NEWNET)
        # Connected, ARP answers, nothing else comes in.
        result["goes silent"] = silent_after(watch, 1090.0) is not None
        for second in range(120):
            silent = look(watch, 1120.0 + second)
            time.sleep(0.02)
        result["answers ARP only"] = silent or silent_after(watch, 1240.0)
        result["never answered"] = silent_after(router.Watch(where, "wlan0"), 1000.0)
        # The other side is gone: address and route stay.
        gone = router.Watch(where, "wlan0")
        os.setns(home, os.CLONE_NEWNET)
        sh("ip link set home0 down")
        os.setns(here, os.CLONE_NEWNET)
        result["no connection"] = silent_after(gone, 1000.0)
        os.setns(home, os.CLONE_NEWNET)
        sh("ip link set home0 up")
        os.setns(here, os.CLONE_NEWNET)
        # The interface goes and comes back.
        sh("ip link set wlan0 down")
        result["down"] = silent_after(watch, 1400.0)
        os.setns(home, os.CLONE_NEWNET)
        with open("/proc/sys/net/ipv4/icmp_echo_ignore_all", "w") as f:
            f.write("0")
        os.setns(here, os.CLONE_NEWNET)
        sh(f"ip link set wlan0 up; ip route add default via {ROUTER} dev wlan0")
        time.sleep(0.3)
        result["back"] = silent_after(watch, 1600.0)
        # A connection over the router whose last answer came before it went mute sends again: that alone makes the
        # kernel take the address for confirmed.
        os.setns(home, os.CLONE_NEWNET)
        sh(f"ip addr add {FAR}/32 dev lo")
        server, raw = socket.create_server((FAR, 5000)), socket.socket(socket.AF_PACKET, socket.SOCK_RAW)
        raw.bind(("home0", 0))
        os.setns(here, os.CLONE_NEWNET)
        with socket.create_connection((FAR, 5000), timeout=5) as mower, server.accept()[0] as far:
            mower.sendall(b"x")
            far.recv(1)
            time.sleep(0.5)
            os.setns(home, os.CLONE_NEWNET)
            sh("ip link set home0 arp off; ip link set home0 address 02:00:00:00:00:99")
            os.setns(here, os.CLONE_NEWNET)
            sh(f"ip neigh change {ROUTER} lladdr {MAC} nud stale dev wlan0")
            # Another packet makes the kernel wait 5 s for a confirmation before it asks itself.
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as other:
                other.sendto(b"z", (ROUTER, 9))
            time.sleep(2)
            mower.sendall(b"y")
            time.sleep(4)
            result["an older connection"] = watch.confirmed(ROUTER)
            watch.probe(ROUTER, MAC)
            time.sleep(router.PROBE_S)
            result["asked"] = watch.confirmed(ROUTER)
            broadcast(raw)
            tables()
            result["mute"] = [watch.hardware(ROUTER), watch.confirmed(ROUTER)]
        watch.close()
    print(json.dumps(result))
    return 0


if __name__ == "__main__":
    sys.exit(main())
