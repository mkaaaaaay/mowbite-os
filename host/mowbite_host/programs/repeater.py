"""Lets the devices on the access point of the mower live in the home network, as a repeater without WDS would.

  repeater.py --uplink wlan0 --ap wlan1 [--state <file>] [--debug]

A program of its own, run as long as the access point is up; it never changes kernel switches (forwarding, proxy_arp)
or firewall rules, those belong to whoever starts it.

- DHCP: broadcast requests of a station on the access point go to the home network unchanged but for the broadcast
  bit and the sender address of the frame; the answers to the same xid and client address go back to that station.
  The router hands out the addresses, this program never offers one and never acts as a relay agent (giaddr stays 0).
- Per device (at most MAX_DEVICES): host route to the access point, fixed neighbour entry, proxy entry on the uplink so
  the mower answers ARP for it in the home network, and an ARP hint each way. A device comes in by a DHCPACK of the
  router, or, when it brings an address along, after an ARP probe in the home network went unanswered.
- An address is never taken for the router, the mower, the network or broadcast address or outside the uplink net.
  When an address the mower stands in for shows up in the home network from another sender, it is let go at once.
  A device goes when its station leaves, its lease runs out or the router takes the address back.
- Each station gets RELAY_BURST DHCP broadcasts at once, then one every RELAY_EVERY_S. The station list (iw) is read
  every STATIONS_S and at most that often for an unknown sender.
- Logs carry only the number of devices; addresses only with --debug. The number goes to --state as JSON.

Exit 0 on SIGTERM or SIGINT, 3 when the uplink changed its address, gateway or hardware address, 4 when an entry
could not be set; all entries are removed on the way out.
"""
import argparse
import ctypes
import ipaddress
import json
import logging
import os
import select
import signal
import socket
import struct
import subprocess
import sys
import time

MAX_DEVICES = 16
MAX_PENDING = 64
PENDING_S = 30.0
PROBE_S = 1.0
BLOCKED_S = 30.0
LEASE_GRACE_S = 30.0
STATIONS_S = 2.0
UPLINK_S = 5.0
# DHCP broadcasts passed on per station: a burst, then one every RELAY_EVERY_S.
RELAY_BURST = 6
RELAY_EVERY_S = 2.0

ETH_P_IP = 0x0800
ETH_P_ARP = 0x0806
BROADCAST_MAC = b"\xff" * 6
ZERO_IP = b"\0" * 4
BROADCAST_IP = b"\xff" * 4
DHCP_SERVER_PORT = 67
DHCP_CLIENT_PORT = 68
BOOTP_MIN = 240
MAGIC = b"\x63\x82\x53\x63"
FLAG_BROADCAST = 0x8000
DISCOVER, OFFER, REQUEST, DECLINE, ACK, NAK, RELEASE, INFORM = 1, 2, 3, 4, 5, 6, 7, 8
RELAYED = (DISCOVER, REQUEST, DECLINE, INFORM)
OPT_LEASE, OPT_TYPE = 51, 53
LEASE_INFINITE = 0xFFFFFFFF
ARP_REQUEST, ARP_REPLY = 1, 2

PACKET_OUTGOING = 4
SO_ATTACH_FILTER = 26


class UplinkChanged(Exception):
    pass


class EntryFailed(Exception):
    pass


def checksum(data):
    if len(data) % 2:
        data += b"\0"
    total = sum(struct.unpack(f"!{len(data) // 2}H", data))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return ~total & 0xFFFF


def mac_text(mac):
    return ":".join(f"{b:02x}" for b in mac)


def mac_bytes(text):
    parts = text.split(":")
    if len(parts) != 6:
        raise ValueError(text)
    return bytes(int(p, 16) for p in parts)


class Dhcp:
    """A DHCP message in an Ethernet frame, checked field by field before use."""

    def __init__(self, eth_dst, eth_src, ip_src, ip_dst, ip_id, sport, dport, bootp, options):
        self.eth_dst, self.eth_src = eth_dst, eth_src
        self.ip_src, self.ip_dst, self.ip_id = ip_src, ip_dst, ip_id
        self.sport, self.dport = sport, dport
        self.bootp = bootp
        self.options = options

    op = property(lambda self: self.bootp[0])
    xid = property(lambda self: self.bootp[4:8])
    flags = property(lambda self: struct.unpack("!H", self.bootp[10:12])[0])
    ciaddr = property(lambda self: self.bootp[12:16])
    yiaddr = property(lambda self: self.bootp[16:20])
    giaddr = property(lambda self: self.bootp[24:28])
    chaddr = property(lambda self: self.bootp[28:34])
    kind = property(lambda self: self.options.get(OPT_TYPE, b"\0")[0])

    def lease(self):
        value = self.options.get(OPT_LEASE)
        if value is None or len(value) != 4:
            return None
        seconds = struct.unpack("!I", value)[0]
        return None if seconds == LEASE_INFINITE else seconds

    def with_flags(self, flags):
        return self.bootp[:10] + struct.pack("!H", flags) + self.bootp[12:]


def parse_options(data):
    options = {}
    i = 0
    while i < len(data):
        code = data[i]
        if code == 0:
            i += 1
            continue
        if code == 255:
            break
        if i + 1 >= len(data):
            return None
        length = data[i + 1]
        if i + 2 + length > len(data):
            return None
        options.setdefault(code, data[i + 2:i + 2 + length])
        i += 2 + length
    if OPT_TYPE in options and len(options[OPT_TYPE]) != 1:
        return None
    return options


def parse_dhcp(frame):
    if len(frame) < 14 + 20 + 8 + BOOTP_MIN or struct.unpack("!H", frame[12:14])[0] != ETH_P_IP:
        return None
    ip = frame[14:]
    if ip[0] >> 4 != 4:
        return None
    ihl = (ip[0] & 0x0F) * 4
    total = struct.unpack("!H", ip[2:4])[0]
    if ihl < 20 or total < ihl + 8 or total > len(ip) or ip[9] != 17:
        return None
    if struct.unpack("!H", ip[6:8])[0] & 0x3FFF:
        return None
    udp = ip[ihl:total]
    sport, dport, ulen = struct.unpack("!HHH", udp[:6])
    if ulen < 8 + BOOTP_MIN or ulen > len(udp):
        return None
    bootp = udp[8:ulen]
    if bootp[1] != 1 or bootp[2] != 6 or bootp[236:240] != MAGIC or bootp[0] not in (1, 2):
        return None
    options = parse_options(bootp[240:])
    if options is None or OPT_TYPE not in options:
        return None
    return Dhcp(frame[0:6], frame[6:12], ip[12:16], ip[16:20], struct.unpack("!H", ip[4:6])[0], sport, dport,
                bytes(bootp), options)


def build_udp_frame(eth_dst, eth_src, ip_src, ip_dst, ip_id, sport, dport, payload):
    ulen = 8 + len(payload)
    pseudo = ip_src + ip_dst + struct.pack("!BBH", 0, 17, ulen)
    udp = struct.pack("!HHHH", sport, dport, ulen, 0) + payload
    csum = checksum(pseudo + udp) or 0xFFFF
    udp = udp[:6] + struct.pack("!H", csum) + udp[8:]
    header = struct.pack("!BBHHHBBH4s4s", 0x45, 0, 20 + ulen, ip_id, 0, 64, 17, 0, ip_src, ip_dst)
    header = header[:10] + struct.pack("!H", checksum(header)) + header[12:]
    return eth_dst + eth_src + struct.pack("!H", ETH_P_IP) + header + udp


def parse_arp(frame):
    """(op, sender mac, sender ip, target mac, target ip, frame source mac) or None."""
    if len(frame) < 14 + 28 or struct.unpack("!H", frame[12:14])[0] != ETH_P_ARP:
        return None
    htype, ptype, hlen, plen, op = struct.unpack("!HHBBH", frame[14:22])
    if htype != 1 or ptype != ETH_P_IP or hlen != 6 or plen != 4 or op not in (ARP_REQUEST, ARP_REPLY):
        return None
    return op, frame[22:28], frame[28:32], frame[32:38], frame[38:42], frame[6:12]


def build_arp(eth_dst, eth_src, op, sender_mac, sender_ip, target_mac, target_ip):
    return (eth_dst + eth_src + struct.pack("!HHHBBH", ETH_P_ARP, 1, ETH_P_IP, 6, 4, op) + sender_mac + sender_ip
            + target_mac + target_ip)


def udp_port_filter(port):
    """Classic BPF: IPv4, UDP, not a fragment, destination port `port`."""
    return [
        (0x28, 0, 0, 12),          # ldh [12]
        (0x15, 0, 8, ETH_P_IP),    # jeq IPv4
        (0x30, 0, 0, 23),          # ldb [23]
        (0x15, 0, 6, 17),          # jeq UDP
        (0x28, 0, 0, 20),          # ldh [20]
        (0x45, 4, 0, 0x3FFF),      # jset MF or offset
        (0xB1, 0, 0, 14),          # ldxb 4*([14]&0xf)
        (0x48, 0, 0, 16),          # ldh [x+16]
        (0x15, 0, 1, port),        # jeq port
        (0x06, 0, 0, 0xFFFF),      # ret all
        (0x06, 0, 0, 0),           # ret nothing
    ]


class Uplink:
    def __init__(self, ip, prefix, mac, gateway, others=()):
        self.ip = ipaddress.IPv4Address(ip)
        self.net = ipaddress.IPv4Network(f"{ip}/{prefix}", strict=False)
        self.mac = mac
        self.gateway = ipaddress.IPv4Address(gateway)
        self.own = {self.ip, *(ipaddress.IPv4Address(o) for o in others)}

    def key(self):
        return self.net, self.mac, self.gateway, frozenset(self.own)

    def allowed(self, ip):
        """An address the mower may stand in for."""
        return (ip in self.net and ip not in (self.net.network_address, self.net.broadcast_address, self.gateway)
                and ip not in self.own)


class Device:
    def __init__(self, mac, ip, expires):
        self.mac, self.ip, self.expires = mac, ip, expires


class Repeater:
    """The decisions, apart from sockets and commands (system) and the clock, so tests can drive them."""

    def __init__(self, system, clock, state_path=None):
        self.system, self.clock, self.state_path = system, clock, state_path
        self.uplink = system.uplink()
        self.ap_mac = system.ap_mac()
        self.devices = {}       # mac -> Device
        self.pending = {}       # xid -> (mac, client flags, time)
        self.probes = {}        # ip -> (mac, deadline)
        self.blocked = {}       # ip -> until
        self.buckets = {}       # mac -> (tokens, time)
        self.stations = set()
        self.next_stations = self.next_uplink = clock()
        self.refresh_stations()
        self.reported = None
        self.report()

    # Addresses

    def owner(self, ip):
        return next((d for d in self.devices.values() if d.ip == ip), None)

    def add(self, mac, ip, lease):
        old = self.devices.get(mac)
        if old is not None and old.ip == ip:
            old.expires = self.expiry(lease)
            return
        if old is not None:
            self.remove(mac)
        other = self.owner(ip)
        if other is not None:
            self.remove(other.mac)
        self.devices[mac] = Device(mac, ip, self.expiry(lease))
        try:
            self.system.route_add(ip)
            self.system.neigh_add(ip, mac)
            self.system.proxy_add(ip)
        except EntryFailed:
            self.remove(mac)
            raise
        self.system.send_uplink(build_arp(BROADCAST_MAC, self.uplink.mac, ARP_REQUEST, self.uplink.mac, ip.packed,
                                          b"\0" * 6, ip.packed))
        self.system.send_ap(build_arp(mac, self.ap_mac, ARP_REPLY, self.ap_mac, self.uplink.gateway.packed, mac,
                                      ip.packed))
        logging.debug("device %s at %s", mac_text(mac), ip)
        self.report()

    def remove(self, mac):
        device = self.devices.pop(mac, None)
        if device is None:
            return
        self.system.proxy_del(device.ip)
        self.system.neigh_del(device.ip)
        self.system.route_del(device.ip)
        logging.debug("device %s left %s", mac_text(mac), device.ip)
        self.report()

    def expiry(self, lease):
        return None if lease is None else self.clock() + lease + LEASE_GRACE_S

    def report(self):
        if self.reported == len(self.devices):
            return
        self.reported = len(self.devices)
        logging.info("devices: %d", self.reported)
        if self.state_path:
            tmp = self.state_path + ".tmp"
            try:
                with open(tmp, "w") as f:
                    json.dump({"devices": self.reported}, f)
                os.replace(tmp, self.state_path)
            except OSError as error:
                logging.warning("state file: %s", error)

    def station(self, mac):
        if mac not in self.stations and self.clock() >= self.next_stations:
            self.refresh_stations()
        return mac in self.stations

    def refresh_stations(self):
        self.next_stations = self.clock() + STATIONS_S
        self.stations = set(self.system.stations())
        for mac in [m for m in self.devices if m not in self.stations]:
            self.remove(mac)
        for mac in [m for m in self.buckets if m not in self.stations]:
            del self.buckets[mac]

    def may_relay(self, mac):
        now = self.clock()
        tokens, then = self.buckets.get(mac, (RELAY_BURST, now))
        tokens = min(RELAY_BURST, tokens + (now - then) / RELAY_EVERY_S)
        if tokens < 1:
            self.buckets[mac] = (tokens, now)
            return False
        self.buckets[mac] = (tokens - 1, now)
        return True

    # Frames

    def from_ap_dhcp(self, frame):
        m = parse_dhcp(frame)
        if m is None or m.op != 1 or m.sport != DHCP_CLIENT_PORT or m.dport != DHCP_SERVER_PORT:
            return
        if m.eth_src != m.chaddr or m.giaddr != ZERO_IP or not self.station(m.chaddr):
            return
        kind = m.kind
        if kind in (RELEASE, DECLINE):
            self.remove(m.chaddr)
        if m.ip_dst != BROADCAST_IP and m.eth_dst != BROADCAST_MAC:
            return              # unicast to the server: the kernel forwards it
        if kind not in RELAYED:
            return
        if m.chaddr not in self.devices and len(self.devices) >= MAX_DEVICES:
            return
        if m.ciaddr != ZERO_IP:
            ip = ipaddress.IPv4Address(m.ciaddr)
            holder = self.owner(ip)
            if not self.uplink.allowed(ip) or (holder is not None and holder.mac != m.chaddr):
                return
        held = self.pending.get(m.xid)
        if held is not None and held[0] != m.chaddr:
            return
        if held is None and len(self.pending) >= MAX_PENDING:
            return
        if not self.may_relay(m.chaddr):
            return
        self.pending[m.xid] = (m.chaddr, m.flags, self.clock())
        self.system.send_uplink(build_udp_frame(
            BROADCAST_MAC, self.uplink.mac, m.ciaddr, BROADCAST_IP, m.ip_id, DHCP_CLIENT_PORT, DHCP_SERVER_PORT,
            m.with_flags(m.flags | FLAG_BROADCAST)))

    def from_uplink_dhcp(self, frame):
        m = parse_dhcp(frame)
        if m is None or m.op != 2 or m.sport != DHCP_SERVER_PORT or m.dport != DHCP_CLIENT_PORT:
            return
        kind = m.kind
        entry = self.pending.get(m.xid)
        if entry is None or entry[0] != m.chaddr:
            # A renewal went unicast through the kernel: only the new lease time counts.
            device = self.devices.get(m.chaddr)
            if kind == ACK and device is not None and m.yiaddr == device.ip.packed and m.ip_dst == device.ip.packed:
                device.expires = self.expiry(m.lease())
            return
        mac, client_flags, _ = entry
        if not self.station(mac):
            return
        if kind == NAK:
            self.remove(mac)
        elif kind == ACK and m.yiaddr != ZERO_IP:
            ip = ipaddress.IPv4Address(m.yiaddr)
            if not self.uplink.allowed(ip):
                logging.warning("router handed out an address the mower may not stand in for")
                return
            if mac not in self.devices and len(self.devices) >= MAX_DEVICES:
                return
            self.add(mac, ip, m.lease())
        elif kind not in (OFFER, ACK):
            return
        broadcast = client_flags & FLAG_BROADCAST or m.yiaddr == ZERO_IP
        self.system.send_ap(build_udp_frame(
            BROADCAST_MAC if broadcast else mac, self.ap_mac, m.ip_src, BROADCAST_IP if broadcast else m.yiaddr,
            m.ip_id, DHCP_SERVER_PORT, DHCP_CLIENT_PORT, m.with_flags(client_flags)))

    def from_uplink_arp(self, frame):
        a = parse_arp(frame)
        if a is None:
            return
        op, sender_mac, sender_ip, _, target_ip, src = a
        if src == self.uplink.mac or sender_mac == self.uplink.mac:
            return
        # Someone else in the home network uses or probes for the address: it is not ours to hold.
        claimed = sender_ip if sender_ip != ZERO_IP else (target_ip if op == ARP_REQUEST else None)
        if claimed is None:
            return
        ip = ipaddress.IPv4Address(claimed)
        if ip in self.probes:
            del self.probes[ip]
            self.blocked[ip] = self.clock() + BLOCKED_S
        holder = self.owner(ip)
        if holder is not None:
            self.remove(holder.mac)
            self.blocked[ip] = self.clock() + BLOCKED_S

    def from_ap_arp(self, frame):
        a = parse_arp(frame)
        if a is None:
            return
        _, sender_mac, sender_ip, _, _, src = a
        if src != sender_mac or sender_ip == ZERO_IP or sender_mac in self.devices:
            return
        ip = ipaddress.IPv4Address(sender_ip)
        if (not self.uplink.allowed(ip) or self.owner(ip) is not None or ip in self.probes
                or self.blocked.get(ip, 0) > self.clock() or len(self.devices) + len(self.probes) >= MAX_DEVICES
                or not self.station(sender_mac)):
            return
        # Without the question no silence tells that the address is free.
        if self.system.send_uplink(build_arp(BROADCAST_MAC, self.uplink.mac, ARP_REQUEST, self.uplink.mac, ZERO_IP,
                                             b"\0" * 6, ip.packed)):
            self.probes[ip] = (sender_mac, self.clock() + PROBE_S)

    # Time

    def tick(self):
        now = self.clock()
        if now >= self.next_uplink:
            self.next_uplink = now + UPLINK_S
            if self.system.uplink().key() != self.uplink.key():
                raise UplinkChanged()
        if now >= self.next_stations:
            self.refresh_stations()
        for mac in [m for m, d in self.devices.items() if d.expires is not None and d.expires <= now]:
            self.remove(mac)
        for xid in [x for x, e in self.pending.items() if e[2] + PENDING_S <= now]:
            del self.pending[xid]
        for ip in [i for i, until in self.blocked.items() if until <= now]:
            del self.blocked[ip]
        for ip, (mac, deadline) in list(self.probes.items()):
            if deadline > now:
                continue
            del self.probes[ip]
            if mac in self.stations and mac not in self.devices and self.owner(ip) is None:
                self.add(mac, ip, None)

    def shutdown(self):
        for mac in list(self.devices):
            try:
                self.remove(mac)
            except Exception as error:  # the next device still goes
                logging.error("removing a device: %s", error)


class System:
    """Sockets and commands on the mower."""

    def __init__(self, uplink, ap):
        self.uplink_if, self.ap_if = uplink, ap
        self.sockets = {
            "ap_dhcp": self.open(ap, ETH_P_IP, udp_port_filter(DHCP_SERVER_PORT)),
            "uplink_dhcp": self.open(uplink, ETH_P_IP, udp_port_filter(DHCP_CLIENT_PORT)),
            "ap_arp": self.open(ap, ETH_P_ARP),
            "uplink_arp": self.open(uplink, ETH_P_ARP),
        }
        self.arp_out = socket.socket(socket.AF_PACKET, socket.SOCK_DGRAM, 0)
        self.arp_out.setblocking(False)

    @staticmethod
    def open(ifname, proto, program=None):
        # Protocol 0 until the filter sits, so nothing unfiltered is queued.
        s = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, 0)
        if program:
            code = b"".join(struct.pack("HBBI", *i) for i in program)
            buf = ctypes.create_string_buffer(code)
            s.setsockopt(socket.SOL_SOCKET, SO_ATTACH_FILTER, struct.pack("HP", len(program), ctypes.addressof(buf)))
        s.bind((ifname, proto))
        s.setblocking(False)
        return s

    def close(self):
        for s in (*self.sockets.values(), self.arp_out):
            s.close()

    def receive(self, s):
        try:
            frame, address = s.recvfrom(4096)
        except BlockingIOError:
            return None
        return None if address[2] == PACKET_OUTGOING else frame

    def send(self, side, frame):
        """Whether the frame went out."""
        try:
            if frame[12:14] == struct.pack("!H", ETH_P_ARP):
                # The kernel writes the header, with the address of the interface as sender: a raw frame it takes only
                # from the header size of the driver on, and some WLAN drivers ask for more than a whole ARP frame.
                self.arp_out.sendto(frame[14:], ({"uplink": self.uplink_if, "ap": self.ap_if}[side], ETH_P_ARP, 0, 0,
                                                 frame[:6]))
            else:
                self.sockets[side + "_dhcp"].send(frame)
        except OSError as error:
            logging.warning("send on %s: %s", side, error)
            return False
        return True

    def send_uplink(self, frame):
        return self.send("uplink", frame)

    def send_ap(self, frame):
        return self.send("ap", frame)

    @staticmethod
    def run(*args, check=True):
        try:
            result = subprocess.run(args, capture_output=True, text=True, timeout=10)
        except (OSError, subprocess.TimeoutExpired) as error:
            if check:
                raise EntryFailed(f"{' '.join(args[:4])}: {error}") from error
            logging.warning("%s: %s", " ".join(args[:4]), error)
            return None
        if check and result.returncode != 0:
            raise EntryFailed(" ".join(args[:4]))
        return result

    def ip_json(self, *args):
        return json.loads(self.run("ip", "-j", *args).stdout or "[]")

    def uplink(self):
        addr = [a for i in self.ip_json("-4", "addr", "show", "dev", self.uplink_if) for a in i.get("addr_info", [])]
        link = self.ip_json("link", "show", "dev", self.uplink_if)
        route = self.ip_json("-4", "route", "show", "default", "dev", self.uplink_if)
        if not addr or not link or not route or "gateway" not in route[0]:
            raise UplinkChanged()
        return Uplink(addr[0]["local"], addr[0]["prefixlen"], mac_bytes(link[0]["address"]), route[0]["gateway"],
                      [a["local"] for a in addr[1:]])

    def ap_mac(self):
        return mac_bytes(self.ip_json("link", "show", "dev", self.ap_if)[0]["address"])

    def stations(self):
        out = self.run("iw", "dev", self.ap_if, "station", "dump").stdout
        return {mac_bytes(line.split()[1]) for line in out.splitlines() if line.startswith("Station ")}

    def route_add(self, ip):
        self.run("ip", "-4", "route", "replace", f"{ip}/32", "dev", self.ap_if)

    def neigh_add(self, ip, mac):
        self.run("ip", "-4", "neigh", "replace", str(ip), "lladdr", mac_text(mac), "dev", self.ap_if, "nud",
                 "permanent")

    def proxy_add(self, ip):
        self.run("ip", "-4", "neigh", "replace", "proxy", str(ip), "dev", self.uplink_if)

    def route_del(self, ip):
        self.run("ip", "-4", "route", "del", f"{ip}/32", "dev", self.ap_if, check=False)

    def neigh_del(self, ip):
        self.run("ip", "-4", "neigh", "del", str(ip), "dev", self.ap_if, check=False)

    def proxy_del(self, ip):
        self.run("ip", "-4", "neigh", "del", "proxy", str(ip), "dev", self.uplink_if, check=False)


HANDLERS = {"ap_dhcp": "from_ap_dhcp", "uplink_dhcp": "from_uplink_dhcp", "ap_arp": "from_ap_arp",
            "uplink_arp": "from_uplink_arp"}


def run(system, state_path, stop):
    """The loop until stop is not empty; the exit code as in the module text. Clears all entries on the way out."""
    repeater = None
    code = 0
    try:
        repeater = Repeater(system, time.monotonic, state_path)
        by_socket = {s: getattr(repeater, HANDLERS[name]) for name, s in system.sockets.items()}
        while not stop:
            ready, _, _ = select.select(list(by_socket), [], [], 0.5)
            for s in ready:
                frame = system.receive(s)
                if frame is not None:
                    by_socket[s](frame)
            repeater.tick()
    except UplinkChanged:
        logging.warning("uplink changed")
        code = 3
    except EntryFailed as error:
        logging.error("entry failed: %s", error)
        code = 4
    finally:
        if repeater is not None:
            repeater.shutdown()
        system.close()
    return code


def main(argv=None):
    parser = argparse.ArgumentParser(description="Devices on the access point of the mower in the home network.")
    parser.add_argument("--uplink", required=True)
    parser.add_argument("--ap", required=True)
    parser.add_argument("--state")
    parser.add_argument("--debug", action="store_true")
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.DEBUG if args.debug else logging.INFO, format="%(message)s")
    stop = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    return run(System(args.uplink, args.ap), args.state, stop)


if __name__ == "__main__":
    sys.exit(main())
