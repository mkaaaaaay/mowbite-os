"""The repeater helper: DHCP passed on, devices stood in for, addresses it must never take, mangled frames.

  python3 -I host/test/test_repeater.py
"""
import ipaddress
import json
import os
import random
import struct
import subprocess
import sys
import tempfile
import unittest

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "mowbite_host", "programs"))
import repeater as r  # noqa: E402

UP_MAC = bytes.fromhex("020000000a01")
AP_MAC = bytes.fromhex("020000000b01")
PHONE = bytes.fromhex("0a1b2c3d4e01")
LAPTOP = bytes.fromhex("0a1b2c3d4e02")
ROUTER_MAC = bytes.fromhex("0c0000000001")
OTHER_MAC = bytes.fromhex("0c0000000099")
ROUTER = ipaddress.IPv4Address("192.168.2.1")
MOWER = ipaddress.IPv4Address("192.168.2.61")
XID = b"\x11\x22\x33\x44"


class Clock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


class FakeSystem:
    def __init__(self):
        self.up = r.Uplink(str(MOWER), 24, UP_MAC, str(ROUTER))
        self.station_set = {PHONE, LAPTOP}
        self.commands = []
        self.uplink_frames = []
        self.ap_frames = []
        self.fail = False
        self.sends = True
        self.station_reads = 0

    def uplink(self):
        return self.up

    def ap_mac(self):
        return AP_MAC

    def stations(self):
        self.station_reads += 1
        return set(self.station_set)

    def send_uplink(self, frame):
        self.uplink_frames.append(frame)
        return self.sends

    def send_ap(self, frame):
        self.ap_frames.append(frame)
        return self.sends

    def route_add(self, ip):
        if self.fail:
            raise r.EntryFailed("route")
        self.commands.append(("route+", ip))

    def neigh_add(self, ip, mac):
        self.commands.append(("neigh+", ip, mac))

    def proxy_add(self, ip):
        self.commands.append(("proxy+", ip))

    def route_del(self, ip):
        self.commands.append(("route-", ip))

    def neigh_del(self, ip):
        self.commands.append(("neigh-", ip))

    def proxy_del(self, ip):
        self.commands.append(("proxy-", ip))

    def entries(self):
        """Addresses that have route, neighbour and proxy entry right now."""
        live = {}
        for c in self.commands:
            kind, ip = c[0], c[1]
            live.setdefault(ip, set())
            (live[ip].add if kind.endswith("+") else live[ip].discard)(kind[:-1])
        return {ip for ip, k in live.items() if k == {"route", "neigh", "proxy"}}


def options(kind, lease=None, extra=b""):
    o = bytes([53, 1, kind])
    if lease is not None:
        o += bytes([51, 4]) + struct.pack("!I", lease)
    return r.MAGIC + o + extra + b"\xff"


def bootp(op, chaddr, kind, flags=0, ciaddr=r.ZERO_IP, yiaddr=r.ZERO_IP, giaddr=r.ZERO_IP, xid=XID, lease=None):
    body = (bytes([op, 1, 6, 0]) + xid + struct.pack("!HH", 0, flags) + ciaddr + yiaddr + r.ZERO_IP + giaddr
            + chaddr + b"\0" * 10 + b"\0" * 192)
    return (body + options(kind, lease)).ljust(300, b"\0")


def client_frame(kind, mac=PHONE, eth_dst=r.BROADCAST_MAC, ip_dst=r.BROADCAST_IP, ip_src=r.ZERO_IP, **kw):
    return r.build_udp_frame(eth_dst, mac, ip_src, ip_dst, 7, 68, 67, bootp(1, kw.pop("chaddr", mac), kind, **kw))


def server_frame(kind, mac=PHONE, yiaddr="192.168.2.50", ip_dst=r.BROADCAST_IP, eth_dst=r.BROADCAST_MAC, **kw):
    return r.build_udp_frame(eth_dst, ROUTER_MAC, ROUTER.packed, ip_dst, 9, 67, 68,
                             bootp(2, mac, kind, yiaddr=ipaddress.IPv4Address(yiaddr).packed, **kw))


def arp(op, sender_mac, sender_ip, target_ip, src=None, target_mac=b"\0" * 6):
    return r.build_arp(r.BROADCAST_MAC, src or sender_mac, op, sender_mac, ipaddress.IPv4Address(sender_ip).packed,
                       target_mac, ipaddress.IPv4Address(target_ip).packed)


def ip_ok(frame):
    return r.checksum(frame[14:34]) == 0


def udp_ok(frame):
    ip = frame[14:34]
    udp = frame[34:]
    pseudo = ip[12:16] + ip[16:20] + struct.pack("!BBH", 0, 17, len(udp))
    return r.checksum(pseudo + udp) == 0


def run_bpf(program, frame):
    """The few classic BPF instructions udp_port_filter uses."""
    a = x = 0
    pc = 0
    while True:
        code, jt, jf, k = program[pc]
        if code == 0x28:
            if k + 2 > len(frame):
                return 0
            a = struct.unpack("!H", frame[k:k + 2])[0]
        elif code == 0x30:
            if k + 1 > len(frame):
                return 0
            a = frame[k]
        elif code == 0xB1:
            if k + 1 > len(frame):
                return 0
            x = 4 * (frame[k] & 0xF)
        elif code == 0x48:
            if x + k + 2 > len(frame):
                return 0
            a = struct.unpack("!H", frame[x + k:x + k + 2])[0]
        elif code == 0x15:
            pc += jt if a == k else jf
        elif code == 0x45:
            pc += jt if a & k else jf
        elif code == 0x06:
            return k
        else:
            raise AssertionError(f"unknown code {code:#x}")
        pc += 1


class Base(unittest.TestCase):
    def setUp(self):
        self.sys = FakeSystem()
        self.clock = Clock()
        self.rep = r.Repeater(self.sys, self.clock)

    def lease(self, mac=PHONE, ip="192.168.2.50", lease=3600, xid=XID):
        self.rep.from_ap_dhcp(client_frame(r.DISCOVER, mac=mac, xid=xid))
        self.rep.from_uplink_dhcp(server_frame(r.OFFER, mac=mac, yiaddr=ip, xid=xid))
        self.rep.from_ap_dhcp(client_frame(r.REQUEST, mac=mac, xid=xid))
        self.rep.from_uplink_dhcp(server_frame(r.ACK, mac=mac, yiaddr=ip, lease=lease, xid=xid))


class DhcpTest(Base):
    def test_discover_goes_to_the_uplink_with_broadcast_bit_and_own_sender(self):
        self.rep.from_ap_dhcp(client_frame(r.DISCOVER))
        self.assertEqual(len(self.sys.uplink_frames), 1)
        out = self.sys.uplink_frames[0]
        m = r.parse_dhcp(out)
        self.assertEqual(m.eth_src, UP_MAC)
        self.assertEqual(m.eth_dst, r.BROADCAST_MAC)
        self.assertEqual(m.chaddr, PHONE)
        self.assertTrue(m.flags & r.FLAG_BROADCAST)
        self.assertEqual(m.giaddr, r.ZERO_IP)
        self.assertEqual(m.ip_dst, r.BROADCAST_IP)
        self.assertTrue(ip_ok(out) and udp_ok(out))

    def test_answers_go_back_with_the_flags_of_the_client(self):
        self.rep.from_ap_dhcp(client_frame(r.DISCOVER))
        self.rep.from_uplink_dhcp(server_frame(r.OFFER))
        out = self.sys.ap_frames[-1]
        m = r.parse_dhcp(out)
        self.assertEqual((m.eth_dst, m.eth_src), (PHONE, AP_MAC))
        self.assertEqual(m.ip_dst, ipaddress.IPv4Address("192.168.2.50").packed)
        self.assertEqual(m.flags, 0)
        self.assertTrue(ip_ok(out) and udp_ok(out))

    def test_client_asking_for_broadcast_gets_broadcast(self):
        self.rep.from_ap_dhcp(client_frame(r.DISCOVER, flags=r.FLAG_BROADCAST))
        self.rep.from_uplink_dhcp(server_frame(r.OFFER))
        m = r.parse_dhcp(self.sys.ap_frames[-1])
        self.assertEqual((m.eth_dst, m.ip_dst), (r.BROADCAST_MAC, r.BROADCAST_IP))
        self.assertEqual(m.flags, r.FLAG_BROADCAST)

    def test_ack_sets_entries_and_hints_before_the_answer(self):
        self.lease()
        ip = ipaddress.IPv4Address("192.168.2.50")
        self.assertEqual(self.sys.entries(), {ip})
        self.assertIn(("neigh+", ip, PHONE), self.sys.commands)
        # Gratuitous ARP in the home network: the address now at the mower.
        hint = r.parse_arp(self.sys.uplink_frames[-1])
        self.assertEqual(hint[0:3], (r.ARP_REQUEST, UP_MAC, ip.packed))
        self.assertEqual(hint[4], ip.packed)
        # To the device: the router now at the mower; then the ACK.
        hint = r.parse_arp(self.sys.ap_frames[-2])
        self.assertEqual(hint[0:5], (r.ARP_REPLY, AP_MAC, ROUTER.packed, PHONE, ip.packed))
        self.assertEqual(r.parse_dhcp(self.sys.ap_frames[-1]).kind, r.ACK)

    def test_unicast_from_the_client_is_left_to_the_kernel(self):
        self.lease()
        before = len(self.sys.uplink_frames)
        self.rep.from_ap_dhcp(client_frame(r.REQUEST, eth_dst=AP_MAC, ip_dst=ROUTER.packed,
                                           ip_src=ipaddress.IPv4Address("192.168.2.50").packed,
                                           ciaddr=ipaddress.IPv4Address("192.168.2.50").packed, xid=b"rnew"))
        self.assertEqual(len(self.sys.uplink_frames), before)

    def test_unicast_renewal_ack_extends_the_lease(self):
        self.lease(lease=100)
        ip = ipaddress.IPv4Address("192.168.2.50")
        self.clock.now += 90
        self.rep.from_uplink_dhcp(server_frame(r.ACK, eth_dst=UP_MAC, ip_dst=ip.packed, lease=100, xid=b"rnew"))
        self.clock.now += 100
        self.rep.tick()
        self.assertEqual(self.sys.entries(), {ip})
        self.clock.now += 31
        self.rep.tick()
        self.assertEqual(self.sys.entries(), set())

    def test_lease_runs_out(self):
        self.lease(lease=60)
        self.clock.now += 60 + r.LEASE_GRACE_S
        self.rep.tick()
        self.assertEqual(self.sys.entries(), set())

    def test_frame_sender_must_be_the_client(self):
        self.rep.from_ap_dhcp(client_frame(r.DISCOVER, mac=LAPTOP, chaddr=PHONE))
        self.assertEqual(self.sys.uplink_frames, [])

    def test_only_stations_of_the_access_point(self):
        self.sys.station_set = {LAPTOP}
        self.rep.stations = set()
        self.rep.from_ap_dhcp(client_frame(r.DISCOVER))
        self.assertEqual(self.sys.uplink_frames, [])

    def test_never_a_relay_agent(self):
        self.rep.from_ap_dhcp(client_frame(r.DISCOVER, giaddr=ROUTER.packed))
        self.assertEqual(self.sys.uplink_frames, [])

    def test_answer_for_another_xid_or_client_is_dropped(self):
        self.rep.from_ap_dhcp(client_frame(r.DISCOVER))
        self.rep.from_uplink_dhcp(server_frame(r.ACK, xid=b"\0\0\0\1"))
        self.rep.from_uplink_dhcp(server_frame(r.ACK, mac=LAPTOP))
        self.assertEqual(self.sys.ap_frames, [])
        self.assertEqual(self.sys.entries(), set())

    def test_xid_of_another_station_is_not_taken_over(self):
        self.rep.from_ap_dhcp(client_frame(r.DISCOVER))
        self.rep.from_ap_dhcp(client_frame(r.DISCOVER, mac=LAPTOP))
        self.assertEqual(len(self.sys.uplink_frames), 1)

    def test_addresses_never_stood_in_for(self):
        for bad in ("192.168.2.1", "192.168.2.61", "192.168.2.0", "192.168.2.255", "10.0.0.5"):
            with self.subTest(bad=bad):
                self.setUp()
                self.lease(ip=bad)
                self.assertEqual(self.sys.entries(), set())
                self.assertFalse(any(r.parse_dhcp(f) and r.parse_dhcp(f).kind == r.ACK for f in self.sys.ap_frames))

    def test_nak_release_decline_let_go(self):
        for kind in (r.NAK, r.RELEASE, r.DECLINE):
            with self.subTest(kind=kind):
                self.setUp()
                self.lease()
                if kind == r.NAK:
                    self.rep.from_ap_dhcp(client_frame(r.REQUEST, xid=b"nak1"))
                    self.rep.from_uplink_dhcp(server_frame(r.NAK, yiaddr="0.0.0.0", xid=b"nak1"))
                elif kind == r.RELEASE:
                    self.rep.from_ap_dhcp(client_frame(r.RELEASE, eth_dst=AP_MAC, ip_dst=ROUTER.packed))
                else:
                    self.rep.from_ap_dhcp(client_frame(r.DECLINE))
                self.assertEqual(self.sys.entries(), set())

    def test_device_moves_to_a_new_address(self):
        self.lease()
        self.lease(ip="192.168.2.51", xid=b"2nd!")
        self.assertEqual(self.sys.entries(), {ipaddress.IPv4Address("192.168.2.51")})

    def test_router_gives_an_address_to_another_device(self):
        self.lease()
        self.lease(mac=LAPTOP, xid=b"lapt")
        self.assertEqual(len(self.rep.devices), 1)
        self.assertIn(LAPTOP, self.rep.devices)

    def test_at_most_max_devices(self):
        macs = [bytes([0x0a, 0, 0, 0, 1, i]) for i in range(r.MAX_DEVICES + 2)]
        self.sys.station_set = set(macs)
        self.clock.now += r.STATIONS_S
        self.rep.tick()
        for i, mac in enumerate(macs):
            self.lease(mac=mac, ip=f"192.168.2.{100 + i}", xid=struct.pack("!I", i + 1))
        self.assertEqual(len(self.sys.entries()), r.MAX_DEVICES)

    def test_at_most_max_devices_also_when_answers_come_late(self):
        macs = [bytes([0x0a, 0, 0, 0, 1, i]) for i in range(r.MAX_DEVICES + 2)]
        self.sys.station_set = set(macs)
        self.clock.now += r.STATIONS_S
        self.rep.tick()
        for i, mac in enumerate(macs):
            self.rep.from_ap_dhcp(client_frame(r.REQUEST, mac=mac, xid=struct.pack("!I", i + 1)))
        for i, mac in enumerate(macs):
            self.rep.from_uplink_dhcp(server_frame(r.ACK, mac=mac, yiaddr=f"192.168.2.{100 + i}", lease=60,
                                                   xid=struct.pack("!I", i + 1)))
        self.assertEqual(len(self.sys.entries()), r.MAX_DEVICES)

    def test_dhcp_broadcasts_per_station_are_limited(self):
        for i in range(r.RELAY_BURST + 4):
            self.rep.from_ap_dhcp(client_frame(r.DISCOVER, xid=struct.pack("!I", i)))
        self.assertEqual(len(self.sys.uplink_frames), r.RELAY_BURST)
        self.rep.from_ap_dhcp(client_frame(r.DISCOVER, mac=LAPTOP, xid=b"lapt"))
        self.assertEqual(len(self.sys.uplink_frames), r.RELAY_BURST + 1)
        self.clock.now += r.RELAY_EVERY_S
        self.rep.from_ap_dhcp(client_frame(r.DISCOVER, xid=b"late"))
        self.rep.from_ap_dhcp(client_frame(r.DISCOVER, xid=b"lat2"))
        self.assertEqual(len(self.sys.uplink_frames), r.RELAY_BURST + 2)

    def test_unknown_senders_read_the_station_list_at_most_every_stations_s(self):
        reads = self.sys.station_reads
        for i in range(50):
            mac = bytes([0x0a, 0, 0, 0, 2, i])
            self.rep.from_ap_dhcp(client_frame(r.DISCOVER, mac=mac, xid=struct.pack("!I", i)))
            self.rep.from_ap_arp(arp(r.ARP_REQUEST, mac, f"192.168.2.{100 + i}", "192.168.2.1"))
        self.assertEqual(self.sys.station_reads, reads)
        self.assertEqual(self.sys.uplink_frames, [])
        # A station that just came is found at the next read.
        newcomer = bytes([0x0a, 0, 0, 0, 3, 1])
        self.sys.station_set.add(newcomer)
        self.clock.now += r.STATIONS_S
        self.rep.from_ap_dhcp(client_frame(r.DISCOVER, mac=newcomer))
        self.assertEqual(self.sys.station_reads, reads + 1)
        self.assertEqual(len(self.sys.uplink_frames), 1)

    def test_second_own_address_is_never_stood_in_for(self):
        self.sys.up = r.Uplink(str(MOWER), 24, UP_MAC, str(ROUTER), ["192.168.2.62"])
        self.rep = r.Repeater(self.sys, self.clock)
        self.lease(ip="192.168.2.62")
        self.assertEqual(self.sys.entries(), set())

    def test_state_file_that_cannot_be_written_changes_nothing(self):
        self.rep = r.Repeater(self.sys, self.clock, "/nonexistent-dir/repeater.json")
        self.lease()
        self.assertEqual(len(self.sys.entries()), 1)
        self.rep.shutdown()
        self.assertEqual(self.sys.entries(), set())

    def test_shutdown_goes_on_after_a_failing_device(self):
        self.lease()
        self.lease(mac=LAPTOP, ip="192.168.2.51", xid=b"lapt")
        calls = []

        def broken(ip):
            calls.append(ip)
            if len(calls) == 1:
                raise RuntimeError("ip hangs")
            self.sys.commands.append(("proxy-", ip))
        self.sys.proxy_del = broken
        self.rep.shutdown()
        self.assertEqual(len(calls), 2)
        self.assertEqual(self.rep.devices, {})

    def test_failed_entry_is_undone_and_raised(self):
        self.sys.fail = True
        with self.assertRaises(r.EntryFailed):
            self.lease()
        self.assertEqual(self.rep.devices, {})

    def test_station_leaving_takes_its_entries(self):
        self.lease()
        self.sys.station_set = {LAPTOP}
        self.clock.now += r.STATIONS_S
        self.rep.tick()
        self.assertEqual(self.sys.entries(), set())

    def test_shutdown_clears_everything(self):
        self.lease()
        self.lease(mac=LAPTOP, ip="192.168.2.51", xid=b"lapt")
        self.rep.shutdown()
        self.assertEqual(self.sys.entries(), set())

    def test_uplink_change_ends_the_helper(self):
        self.sys.up = r.Uplink("192.168.2.62", 24, UP_MAC, str(ROUTER))
        self.clock.now += r.UPLINK_S
        with self.assertRaises(r.UplinkChanged):
            self.rep.tick()

    def test_state_file_carries_only_the_number(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "repeater.json")
            self.rep = r.Repeater(self.sys, self.clock, path)
            self.lease()
            with open(path) as f:
                self.assertEqual(f.read(), '{"devices": 1}')


class ArpTest(Base):
    def test_address_seen_from_another_sender_in_the_home_network_is_let_go(self):
        self.lease()
        self.rep.from_uplink_arp(arp(r.ARP_REPLY, OTHER_MAC, "192.168.2.50", "192.168.2.1"))
        self.assertEqual(self.sys.entries(), set())

    def test_probe_for_the_address_in_the_home_network_lets_it_go(self):
        self.lease()
        self.rep.from_uplink_arp(arp(r.ARP_REQUEST, OTHER_MAC, "0.0.0.0", "192.168.2.50"))
        self.assertEqual(self.sys.entries(), set())

    def test_own_frames_and_other_addresses_change_nothing(self):
        self.lease()
        self.rep.from_uplink_arp(arp(r.ARP_REQUEST, UP_MAC, "192.168.2.50", "192.168.2.50"))
        self.rep.from_uplink_arp(arp(r.ARP_REQUEST, ROUTER_MAC, "192.168.2.1", "192.168.2.50"))
        self.assertEqual(len(self.sys.entries()), 1)

    def test_device_with_an_address_comes_in_after_an_unanswered_probe(self):
        self.rep.from_ap_arp(arp(r.ARP_REQUEST, PHONE, "192.168.2.77", "192.168.2.1"))
        probe = r.parse_arp(self.sys.uplink_frames[-1])
        self.assertEqual(probe[0:3], (r.ARP_REQUEST, UP_MAC, r.ZERO_IP))
        self.assertEqual(probe[4], ipaddress.IPv4Address("192.168.2.77").packed)
        self.rep.tick()
        self.assertEqual(self.sys.entries(), set())
        self.clock.now += r.PROBE_S
        self.rep.tick()
        self.assertEqual(self.sys.entries(), {ipaddress.IPv4Address("192.168.2.77")})

    def test_a_probe_that_did_not_go_out_takes_no_address(self):
        self.sys.sends = False
        self.rep.from_ap_arp(arp(r.ARP_REQUEST, PHONE, "192.168.2.77", "192.168.2.1"))
        self.clock.now += r.PROBE_S
        self.rep.tick()
        self.assertEqual(self.sys.entries(), set())
        # The next frame of the device asks again.
        self.sys.sends = True
        self.rep.from_ap_arp(arp(r.ARP_REQUEST, PHONE, "192.168.2.77", "192.168.2.1"))
        self.clock.now += r.PROBE_S
        self.rep.tick()
        self.assertEqual(self.sys.entries(), {ipaddress.IPv4Address("192.168.2.77")})

    def test_station_gone_during_the_probe_stays_out(self):
        self.rep.from_ap_arp(arp(r.ARP_REQUEST, PHONE, "192.168.2.77", "192.168.2.1"))
        self.sys.station_set = {LAPTOP}
        self.clock.now += r.STATIONS_S
        self.rep.tick()
        self.assertEqual(self.sys.entries(), set())

    def test_answered_probe_keeps_the_device_out(self):
        self.rep.from_ap_arp(arp(r.ARP_REQUEST, PHONE, "192.168.2.77", "192.168.2.1"))
        self.rep.from_uplink_arp(r.build_arp(UP_MAC, OTHER_MAC, r.ARP_REPLY, OTHER_MAC,
                                             ipaddress.IPv4Address("192.168.2.77").packed, UP_MAC, r.ZERO_IP))
        self.clock.now += r.PROBE_S
        self.rep.tick()
        self.assertEqual(self.sys.entries(), set())
        self.rep.from_ap_arp(arp(r.ARP_REQUEST, PHONE, "192.168.2.77", "192.168.2.1"))
        self.assertEqual(len(self.rep.probes), 0)

    def test_arp_never_claims_forbidden_or_held_addresses(self):
        self.lease(mac=LAPTOP, ip="192.168.2.50")
        for bad in ("192.168.2.1", "192.168.2.61", "192.168.2.255", "192.168.2.0", "172.16.0.9", "192.168.2.50"):
            self.rep.from_ap_arp(arp(r.ARP_REQUEST, PHONE, bad, "192.168.2.1"))
        self.assertEqual(self.rep.probes, {})

    def test_arp_sender_must_be_the_frame_sender_and_a_station(self):
        self.rep.from_ap_arp(arp(r.ARP_REQUEST, PHONE, "192.168.2.77", "192.168.2.1", src=LAPTOP))
        self.sys.station_set = {LAPTOP}
        self.rep.stations = set()
        self.rep.from_ap_arp(arp(r.ARP_REQUEST, PHONE, "192.168.2.78", "192.168.2.1"))
        self.assertEqual(self.rep.probes, {})


class SystemTest(unittest.TestCase):
    def test_commands_that_hang_or_are_missing_count_as_failed_entries(self):
        real = subprocess.run
        for error in (subprocess.TimeoutExpired("ip", 10), FileNotFoundError("ip")):
            with self.subTest(error=type(error).__name__):
                def fake(*args, **kw):
                    raise error
                subprocess.run = fake
                try:
                    with self.assertRaises(r.EntryFailed):
                        r.System.run("ip", "route", "replace", "x")
                    self.assertIsNone(r.System.run("ip", "route", "del", "x", check=False))
                finally:
                    subprocess.run = real

    def test_no_arp_frame_goes_out_raw(self):
        # The kernel refuses a raw frame shorter than the header size of the driver (over 60 bytes on the Tron).
        sent = []

        class Raw:
            def send(self, frame):
                if len(frame) < 80:
                    raise OSError(22, "Invalid argument")
                sent.append(("raw", frame))

        class Cooked:
            def sendto(self, data, address):
                sent.append((address, data))

        system = object.__new__(r.System)
        system.uplink_if, system.ap_if = "wlan0", "wlan1"
        system.sockets = dict.fromkeys(("ap_dhcp", "uplink_dhcp", "ap_arp", "uplink_arp"), Raw())
        system.arp_out = Cooked()
        hint = arp(r.ARP_REQUEST, UP_MAC, "192.168.2.50", "192.168.2.50")
        self.assertTrue(system.send_uplink(hint))
        self.assertTrue(system.send_ap(hint))
        self.assertEqual(sent, [(("wlan0", r.ETH_P_ARP, 0, 0, r.BROADCAST_MAC), hint[14:]),
                                (("wlan1", r.ETH_P_ARP, 0, 0, r.BROADCAST_MAC), hint[14:])])
        request = client_frame(r.DISCOVER)
        self.assertTrue(system.send_uplink(request))
        self.assertEqual(sent[-1], ("raw", request))
        with self.assertLogs(level="WARNING"):
            self.assertFalse(system.send_uplink(request[:60]))

    def test_uplink_takes_every_own_address(self):
        answers = {
            ("-4", "addr"): [{"addr_info": [{"local": "192.168.2.61", "prefixlen": 24},
                                            {"local": "192.168.2.62", "prefixlen": 24}]}],
            ("link", "show"): [{"address": "02:00:00:00:0a:01"}],
            ("-4", "route"): [{"gateway": "192.168.2.1"}],
        }
        system = object.__new__(r.System)
        system.uplink_if = "wlan0"
        system.ip_json = lambda *args: answers[args[:2]]
        up = system.uplink()
        self.assertFalse(up.allowed(ipaddress.IPv4Address("192.168.2.62")))
        self.assertTrue(up.allowed(ipaddress.IPv4Address("192.168.2.63")))


class FrameTest(unittest.TestCase):
    def test_filter_takes_only_unfragmented_udp_to_the_port(self):
        prog = r.udp_port_filter(67)
        good = client_frame(r.DISCOVER)
        self.assertEqual(run_bpf(prog, good), 0xFFFF)
        self.assertEqual(run_bpf(r.udp_port_filter(68), good), 0)
        tcp = bytearray(good)
        tcp[23] = 6
        self.assertEqual(run_bpf(prog, bytes(tcp)), 0)
        frag = bytearray(good)
        frag[20] = 0x20     # more fragments
        self.assertEqual(run_bpf(prog, bytes(frag)), 0)
        arp_frame = arp(r.ARP_REQUEST, PHONE, "192.168.2.5", "192.168.2.1")
        self.assertEqual(run_bpf(prog, arp_frame), 0)
        # IP options move the UDP header; the filter follows the header length.
        with_options = bytearray(good[:14]) + bytes([0x46]) + good[15:34] + b"\x01\x01\x01\x00" + good[34:]
        self.assertEqual(run_bpf(prog, bytes(with_options)), 0xFFFF)

    def test_parse_reads_options_with_ip_options(self):
        good = client_frame(r.DISCOVER)
        ip = bytearray(good[14:34])
        ip[0] = 0x46
        total = struct.unpack("!H", ip[2:4])[0] + 4
        ip[2:4] = struct.pack("!H", total)
        frame = good[:14] + bytes(ip) + b"\x01\x01\x01\x00" + good[34:]
        self.assertEqual(r.parse_dhcp(frame).chaddr, PHONE)

    def test_truncated_and_broken_frames_are_ignored(self):
        good = client_frame(r.DISCOVER)
        for n in range(len(good)):
            r.parse_dhcp(good[:n])
            r.parse_arp(good[:n])
        broken = {
            "cookie": good[:14 + 20 + 8 + 236] + b"\0\0\0\0" + good[14 + 20 + 8 + 240:],
            "option overrun": good[:14 + 20 + 8 + 240] + bytes([53, 200]),
            "no type": good[:14 + 20 + 8 + 240] + b"\xff",
            "type too long": good[:14 + 20 + 8 + 240] + bytes([53, 2, 1, 1, 255]),
        }
        for name, frame in broken.items():
            with self.subTest(name=name):
                self.assertIsNone(r.parse_dhcp(frame))

    def test_mangled_frames_never_raise(self):
        rng = random.Random(7)
        system, clock = FakeSystem(), Clock()
        rep = r.Repeater(system, clock)
        seeds = [client_frame(r.DISCOVER), client_frame(r.REQUEST, lease=10), server_frame(r.ACK, lease=10),
                 server_frame(r.OFFER), arp(r.ARP_REQUEST, PHONE, "192.168.2.77", "192.168.2.1"),
                 arp(r.ARP_REPLY, OTHER_MAC, "192.168.2.50", "192.168.2.61")]
        handlers = (rep.from_ap_dhcp, rep.from_uplink_dhcp, rep.from_ap_arp, rep.from_uplink_arp)
        for _ in range(4000):
            frame = bytearray(rng.choice(seeds))
            for _ in range(rng.randint(1, 8)):
                frame[rng.randrange(len(frame))] = rng.randrange(256)
            if rng.random() < 0.2:
                frame = frame[:rng.randrange(len(frame))]
            for handle in handlers:
                handle(bytes(frame))
            clock.now += 0.3
            rep.tick()
        rep.shutdown()
        self.assertEqual(system.entries(), set())
        for ip in {c[1] for c in system.commands if c[0] == "route+"}:
            self.assertTrue(system.up.allowed(ip), ip)


class ProbeTest(unittest.TestCase):
    def test_real_frames_in_namespaces(self):
        # DHCP, both ways through the mower, a device with its own address, claims and letting go, in a kernel.
        probe = os.path.join(os.path.dirname(os.path.realpath(__file__)), "repeater_probe.py")
        try:
            done = subprocess.run(["unshare", "-rn", sys.executable, "-I", probe], capture_output=True, text=True,
                                  timeout=120)
        except (FileNotFoundError, subprocess.TimeoutExpired) as error:
            self.skipTest(f"no unshare: {error}")
        if done.returncode == 3 or done.stderr.startswith("unshare:"):
            self.skipTest(done.stderr.strip().splitlines()[-1])
        self.assertEqual(done.returncode, 0, done.stderr)
        result = json.loads(done.stdout)
        phone = result.pop("phone")
        self.assertEqual(result, {
            "dhcp": "router", "phone entries": True, "state": {"devices": 1},
            "hints": [True, True], "probe": True,
            "router to phone": "ok", "phone to router": "ok", "laptop to router": "ok", "router to laptop": "ok",
            "claims": sorted([phone, "192.168.77.177"]), "let go": True, "after let go": [phone],
            "exit": 0, "left": []})


if __name__ == "__main__":
    unittest.main()
