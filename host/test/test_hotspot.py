"""The repeater of the home WLAN (hotspot.py) and its rules (nftables.py): what a device at the access point may
reach, with real packets where the kernel lets a test have network namespaces; the order of rules, lease and unit;
what switches the repeater off.

  python3 -I host/test/test_hotspot.py
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
import unittest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "boot"))
sys.path.insert(0, HERE)
from mowbite_host import Refused, hotspot, nftables, paths, router  # noqa: E402
from test_cellular import FakeNft  # noqa: E402

CONF = "unit=mowbite-hotspot.service\niface=wlan1\nuplink_wifi=wlan0\n"


def on():
    return nftables.repeater_on("wlan1", "wlan0")


def off():
    return nftables.repeater_off("wlan1")


def match(left, right, op="=="):
    return {"match": {"op": op, "left": left, "right": right}}


FROM_AP = match({"meta": {"key": "iifname"}}, "wlan1")
TO_AP = match({"meta": {"key": "oifname"}}, "wlan1")
FROM_WAY = match({"meta": {"key": "iifname"}}, "wlan0")
TO_WAY = match({"meta": {"key": "oifname"}}, "wlan0")
DROP, ACCEPT = {"drop": None}, {"accept": None}
JUMP = {"jump": {"target": "repeater"}}


class Rules(unittest.TestCase):
    def test_off_forwards_nothing_and_leaves_what_comes_in(self):
        # what comes in from the interface stays free for the setup WLAN
        self.assertEqual(off(), {"forward": [[FROM_AP, DROP], [TO_AP, DROP]]})

    def test_on_forwards_ipv4_between_the_access_point_and_the_home_wlan(self):
        chains = on()
        self.assertEqual(sorted(chains), ["forward", "input", "repeater"])
        # every packet from the access point passes the checks first, to the mower as well
        self.assertEqual(chains["input"], [[FROM_AP, JUMP]])
        self.assertEqual(chains["forward"],
                         [[FROM_AP, JUMP], [FROM_AP, TO_WAY, ACCEPT], [FROM_AP, TO_AP, ACCEPT], [FROM_AP, DROP],
                          [FROM_WAY, TO_AP, match({"meta": {"key": "nfproto"}}, "ipv4"), ACCEPT], [TO_AP, DROP],
                          [FROM_WAY, TO_WAY, DROP]])
        # no NAT, no other base chain
        self.assertNotIn("masquerade", json.dumps(chains))

    def test_a_source_counts_only_with_its_route_back_over_the_access_point(self):
        self.assertEqual(on()["repeater"],
                         [[match({"meta": {"key": "nfproto"}}, "ipv4", "!="), DROP],
                          [match({"fib": {"result": "oif", "flags": ["saddr", "iif"]}}, False), DROP]])

    def test_bad_values(self):
        for iface, way in (("wlan1; accept", "wlan0"), ("wlan1", "wlan1"), ("wlan1", ""), ("", "wlan0")):
            with self.assertRaises(ValueError, msg=(iface, way)):
                nftables.repeater_on(iface, way)
        with self.assertRaises(ValueError):
            nftables.repeater_off("wlan 1")

    def test_parts_share_the_base_chains_mobile_first(self):
        mobile = nftables.mobile("usb0", (32768, 60999))
        whole = nftables.merged({"repeater": on(), "mobile": mobile})
        self.assertEqual(list(whole), ["input", "forward", "mobile", "repeater"])
        for base in ("input", "forward"):
            self.assertEqual(whole[base], mobile[base] + on()[base])
        self.assertEqual(nftables.merged({"mobile": mobile}), mobile)
        # a chain of its own belongs to one part
        with self.assertRaises(ValueError):
            nftables.merged({"mobile": mobile, "repeater": {"mobile": [[DROP]]}})
        cmds = nftables.commands(whole)
        kinds = [next(iter(cmd["add"])) for cmd in cmds[3:]]
        self.assertEqual(kinds[:4], ["chain"] * 4)
        self.assertEqual(set(kinds[4:]), {"rule"})

    def test_table_holds_each_part_beside_the_other(self):
        nft = FakeNft()
        table = nftables.Table(nft)
        mobile = nftables.mobile("usb0", (32768, 60999))
        self.assertTrue(table.hold("repeater", off()))
        self.assertTrue(table.hold("mobile", mobile))
        self.assertFalse(table.hold("repeater", off()))
        self.assertEqual(nftables.normalized(nft.table),
                         nftables.expected(nftables.merged({"mobile": mobile, "repeater": off()})))
        self.assertTrue(table.hold("repeater", on()))
        self.assertFalse(table.hold("mobile", mobile))
        # a set left in the table, as an older version had one, is a difference
        nft.table.append({"set": {"family": "inet", "table": "mowbite", "name": "tries", "type": "ipv4_addr"}})
        self.assertTrue(table.hold("repeater", on()))
        # a part that cannot be set does not count as held: the next hold of the other part keeps the old one
        nft.forgets = off()["forward"][-1]
        with self.assertRaisesRegex(nftables.Unavailable, "read back differ"):
            table.hold("repeater", off())
        nft.forgets = None
        self.assertTrue(table.hold("mobile", mobile))
        self.assertEqual(nftables.normalized(nft.table),
                         nftables.expected(nftables.merged({"mobile": mobile, "repeater": on()})))

    def test_rules_hold_against_packets(self):
        probe = os.path.join(HERE, "firewall_probe.py")
        try:
            done = subprocess.run(["unshare", "-rn", sys.executable, "-I", probe, "repeater"], capture_output=True,
                                  text=True, timeout=300)
        except (FileNotFoundError, subprocess.TimeoutExpired) as error:
            self.skipTest(f"no unshare: {error}")
        if done.returncode == 3 or done.stderr.startswith("unshare:"):
            self.skipTest(done.stderr.strip().splitlines()[-1])
        self.assertEqual(done.returncode, 0, done.stderr)
        result = json.loads(done.stdout)
        if not result["forwarding"]:
            self.skipTest("the namespace does not forward")
        self.assertTrue(result["kept"])
        mobile = list(result["held"])
        names = [name for name in result["on"] if name not in mobile]
        self.assertEqual(len(names), 11)
        # the mobile interface is held as without the repeater, whatever the repeater does
        for state in ("off", "on"):
            self.assertEqual({name: result[state][name] for name in mobile}, result["held"], state)
        seen = {state: {name: result[state][name] for name in names} for state in ("open", "off", "on")}
        device, other, home = "open from 10.98.0.50", "open from 10.98.0.51", "open from 10.98.0.1"
        # without rules the forged and the IPv6 ones get through as well, and to the mobile network
        self.assertEqual(seen["open"], {
            "device to home": device, "device to the mower": device, "home to the device": home,
            "device to the other device": device, "other device to the device": other,
            "forged source to home": "open", "forged source to the mower": "open",
            "forged source to the other device": "open", "device over ipv6 to home": "open from fd88::50",
            "home to the device over ipv6": "open from fd98::1", "device to the mobile network": device})
        # off: nothing forwarded from or to the access point; what comes in to the mower stays free (setup WLAN)
        wanted = {name: "silent" for name in names}
        wanted.update({"device to the mower": device, "forged source to the mower": "open"})
        self.assertEqual(seen["off"], wanted)
        # on: IPv4 of the devices the helper took, both ways and between them; nothing forged, no IPv6
        wanted = {name: "silent" for name in names}
        wanted.update({"device to home": device, "device to the mower": device, "home to the device": home,
                       "device to the other device": device, "other device to the device": other})
        self.assertEqual(seen["on"], wanted)


class Contract(unittest.TestCase):
    def test_every_reason_shown_is_one_of_the_interface(self):
        with open(os.path.join(HERE, "..", "..", "src", "mowbite_api", "api.schema.json")) as f:
            reasons = set(json.load(f)["x-reasons"]["HOTSPOT"])
        self.assertEqual(reasons, {*hotspot.UNIT_REASONS, "LOGIN", "MOWING", "HOT", "NO_FIREWALL", "ROUTER_SILENT"})


class Watch:
    """router.Watch as the repeater sees it."""

    def __init__(self):
        self.silent, self.looks, self.closed = False, 0, 0

    def look(self, now):
        self.looks += 1
        return self.silent

    def close(self):
        self.closed += 1


class Run:
    """systemctl and nmcli as the host calls them."""

    def __init__(self, events):
        self.events = events
        self.uuid = "0f1e2d3c-4b5a-6978-8796-a5b4c3d2e1f0"

    def __call__(self, argv, timeout=30, input=None, env=None):  # noqa: A002 - as command.run
        if argv == ["nmcli", "-g", "GENERAL.CON-UUID", "device", "show", "wlan0"]:
            return 0, self.uuid + "\n", ""
        if argv[0] == "nmcli":
            self.events.append(" ".join(argv))
            return 0, "", ""
        assert argv[0] == "systemctl", argv
        self.events.append(" ".join(argv[1:]))
        return 0, "", ""


class Table:
    """nftables.Table as the repeater sees it: which part it holds."""

    def __init__(self, events, lease):
        self.events, self.lease = events, lease
        self.part = None
        self.down = False

    def hold(self, name, part):
        assert name == "repeater"
        if self.down:
            raise nftables.Unavailable("libnftables (2): no libnftables.so.1")
        kind = "rules on" if "repeater" in part else "rules off"
        changed = part != self.part
        self.part = part
        if changed:
            # whether the lease stood while the rules changed
            self.events.append(f"{kind}, lease {'there' if os.path.exists(self.lease) else 'gone'}")
        return changed


class Base(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.root)
        self.paths = paths.Paths(self.root)
        os.makedirs(os.path.dirname(self.paths.hotspot_conf))
        with open(self.paths.hotspot_conf, "w") as f:
            f.write(CONF)
        self.zone = os.path.join(self.root, "sys/class/thermal/thermal_zone0")
        os.makedirs(self.zone)
        self.heat(40)
        self.events = []
        self.run = Run(self.events)
        self.table = Table(self.events, self.paths.hotspot_lease)
        self.watch = Watch()
        self.login, self.rest, self.setup = "set", True, False
        self.now, self.boot = 1000.0, 50000.0
        # What the unit tells while it runs: (state, reason, devices), written anew as time goes on.
        self.alive = None
        self.spot = self.make()

    def make(self):
        return hotspot.Hotspot(self.paths, hotspot.platform(self.paths), self.table,
                               login_state=lambda: self.login, at_rest=lambda: self.rest,
                               setup_open=lambda: self.setup, run=self.run, watch=self.watch,
                               clock=lambda: self.now, boot=lambda: self.boot)

    def heat(self, degrees, zone=None):
        with open(os.path.join(zone or self.zone, "temp"), "w") as f:
            f.write(f"{degrees * 1000}\n")

    def unit(self, state, reason="", devices=0, age=1):
        if age == 1:
            self.alive = (state, reason, devices)
        os.makedirs(os.path.dirname(self.paths.hotspot_state), exist_ok=True)
        with open(self.paths.hotspot_state, "w") as f:
            f.write(f"state={state}\nreason={reason}\ndevices={devices}\nsince=49000\nat={int(self.boot - age)}\n")

    def later(self, seconds):
        self.now += seconds
        self.boot += seconds
        if self.alive:
            self.unit(*self.alive)

    def lease(self):
        try:
            with open(self.paths.hotspot_lease) as f:
                return f.read()
        except FileNotFoundError:
            return None

    def shown(self):
        status = self.spot.status()
        return status["state"], status["reason"], status["devices"]

    def switch_on(self):
        self.spot.set({"mode": "repeater"})
        self.unit("up", devices=2)
        self.spot.tick()


class Platform(Base):
    def test_the_file_of_the_platform(self):
        self.assertEqual(hotspot.platform(self.paths), ("mowbite-hotspot.service", "wlan1", "wlan0", hotspot.HOT_C))
        with open(self.paths.hotspot_conf, "a") as f:
            f.write("hot_c=65\n")
        self.assertEqual(hotspot.platform(self.paths).hot, 65)
        # other lines are no matter of the host
        with open(self.paths.hotspot_conf, "a") as f:
            f.write("other=1\n")
        self.assertEqual(hotspot.platform(self.paths).hot, 65)

    def test_no_file_or_one_that_does_not_fit_means_no_repeater(self):
        for line in ("iface=wlan0", "iface=wlan1;x", "uplink_wifi=", "unit=x.timer", "hot_c=20", "hot_c=warm"):
            with open(self.paths.hotspot_conf, "w") as f:
                f.write(CONF + line + "\n")
            self.assertIsNone(hotspot.platform(self.paths), line)
        with open(self.paths.hotspot_conf, "w") as f:
            f.write(CONF.replace("uplink_wifi=", "#uplink_wifi="))
        self.assertIsNone(hotspot.platform(self.paths))
        os.remove(self.paths.hotspot_conf)
        self.assertIsNone(hotspot.platform(self.paths))

    def test_the_hottest_zone_counts(self):
        self.assertEqual(hotspot.temperature(self.paths), 40.0)
        other = self.zone[:-1] + "1"
        os.makedirs(other)
        self.heat(55, other)
        self.assertEqual(hotspot.temperature(self.paths), 55.0)
        shutil.rmtree(self.zone)
        shutil.rmtree(other)
        self.assertIsNone(hotspot.temperature(self.paths))


class Switch(Base):
    def test_off_until_the_owner_switches_it_on(self):
        self.spot.tick()
        self.assertEqual(self.events, ["rules off, lease gone", "--no-block stop mowbite-hotspot.service"])
        self.assertEqual(self.shown(), ("off", None, 0))
        self.assertIsNone(self.lease())
        # later rounds ask the unit no more and look at the rules once a minute
        self.table.part = None
        self.later(5)
        self.spot.tick()
        self.assertEqual(len(self.events), 2)
        self.later(60)
        self.spot.tick()
        self.assertEqual(self.events[2:], ["rules off, lease gone"])

    def test_on_rules_first_then_the_lease_then_the_unit(self):
        self.spot.tick()
        del self.events[:]
        answer = self.spot.set({"mode": "repeater"})
        self.assertEqual(answer, {"mode": "repeater", "state": "off", "reason": None, "devices": 0})
        self.spot.tick()
        self.assertEqual(self.events, ["rules on, lease gone", "--no-block start mowbite-hotspot.service"])
        self.assertEqual(self.lease(), f"{int(self.boot) + 30} wlan0\n")
        # the unit has not told its state yet
        self.assertEqual(self.shown(), ("held", None, 0))
        self.unit("up", devices=3)
        self.later(5)
        self.spot.tick()
        self.assertEqual(self.shown(), ("on", None, 3))
        # every round a new lease and a start, which a running unit ignores
        self.assertEqual(self.lease(), f"{int(self.boot) + 30} wlan0\n")
        self.assertEqual(self.events[2:], ["--no-block start mowbite-hotspot.service"])
        self.assertEqual(self.table.part, on())

    def test_off_rules_first_then_the_lease_then_the_unit(self):
        self.switch_on()
        del self.events[:]
        self.spot.set({"mode": "off"})
        self.spot.tick()
        self.assertEqual(self.events, ["rules off, lease there", "--no-block stop mowbite-hotspot.service"])
        self.assertIsNone(self.lease())
        self.assertEqual(self.shown(), ("off", None, 0))

    def test_no_rules_no_hotspot(self):
        self.table.down = True
        self.spot.set({"mode": "repeater"})
        self.unit("up")
        self.spot.tick()
        self.assertEqual(self.shown(), ("held", "NO_FIREWALL", 0))
        self.assertIsNone(self.lease())
        self.assertNotIn("--no-block start mowbite-hotspot.service", self.events)
        self.table.down = False
        self.later(5)
        self.spot.tick()
        self.assertEqual(self.shown()[0], "on")
        # the rules fail while it is on: the lease goes at once
        self.table.down = True
        self.later(5)
        self.spot.tick()
        self.assertEqual(self.shown(), ("held", "NO_FIREWALL", 0))
        self.assertIsNone(self.lease())
        self.assertEqual(self.events[-1], "--no-block stop mowbite-hotspot.service")

    def test_not_while_the_mower_is_not_at_rest(self):
        self.switch_on()
        self.rest = False
        self.later(1)
        self.assertEqual(self.spot._why_not(self.now, quick=True)[0], "MOWING")
        self.spot.tick()
        self.assertEqual(self.shown(), ("held", "MOWING", 0))
        self.assertIsNone(self.lease())
        self.assertEqual(self.events[-2:], ["rules off, lease there", "--no-block stop mowbite-hotspot.service"])
        # back at rest it comes again by itself
        self.rest = True
        self.later(5)
        self.spot.tick()
        self.assertEqual(self.shown(), ("on", None, 2))

    def test_the_thread_takes_it_down_within_seconds(self):
        self.spot._clock, self.spot._boot = time.monotonic, hotspot.boottime
        self.boot = hotspot.boottime()
        self.spot.set({"mode": "repeater"})
        self.unit("up")
        self.spot.start()
        self.addCleanup(self.spot.stop)
        deadline = time.monotonic() + 5
        while self.shown()[0] != "on" and time.monotonic() < deadline:
            time.sleep(0.05)
        self.assertEqual(self.shown()[0], "on")
        self.rest = False
        started = time.monotonic()
        while self.lease() is not None and time.monotonic() < started + 5:
            time.sleep(0.05)
        self.assertLess(time.monotonic() - started, 2.5)
        # the state follows the lease within the same round
        while self.shown()[0] == "on" and time.monotonic() < started + 5:
            time.sleep(0.05)
        self.assertEqual(self.shown(), ("held", "MOWING", 0))

    def test_too_hot_keeps_it_off_for_a_while(self):
        self.switch_on()
        self.heat(hotspot.HOT_C)
        self.later(5)
        self.spot.tick()
        self.assertEqual(self.shown(), ("held", "HOT", 0))
        self.assertIsNone(self.lease())
        self.heat(40)
        self.later(hotspot.LOCK_S - 10)
        self.spot.tick()
        self.assertEqual(self.shown(), ("held", "HOT", 0))
        self.later(15)
        self.spot.tick()
        self.assertEqual(self.shown()[0], "on")
        # a temperature that cannot be read is no reason to go on
        os.remove(os.path.join(self.zone, "temp"))
        self.later(5)
        self.spot.tick()
        self.assertEqual(self.shown(), ("held", "HOT", 0))
        self.heat(40)
        self.later(5)
        self.spot.tick()
        self.assertEqual(self.shown()[0], "on")

    def seconds(self, count):
        """The seconds of the thread; a round every fifth, and at once when the router went silent."""
        for second in range(1, count + 1):
            self.later(1)
            if self.spot.ask_router() or second % 5 == 0:
                self.spot.tick()

    CONNECT = "nmcli -w 0 connection up uuid 0f1e2d3c-4b5a-6978-8796-a5b4c3d2e1f0 ifname wlan0"

    def test_a_silent_router_takes_it_off_for_a_while(self):
        self.switch_on()
        self.watch.silent = True
        del self.events[:]
        self.seconds(1)
        self.assertEqual(self.shown(), ("held", "ROUTER_SILENT", 0))
        self.assertIsNone(self.lease())
        self.assertEqual(self.events, ["rules off, lease there", "--no-block stop mowbite-hotspot.service"])
        # still silent with the access point gone: the home WLAN is connected anew, once
        self.seconds(int(hotspot.RECONNECT_S) + 60)
        self.assertEqual(self.events.count(self.CONNECT), 1)
        self.watch.silent = False
        self.seconds(int(hotspot.LOCK_S - hotspot.RECONNECT_S) - 70)
        self.assertEqual(self.shown(), ("held", "ROUTER_SILENT", 0))
        self.seconds(15)
        self.assertEqual(self.shown(), ("on", None, 2))
        self.assertEqual(self.spot.status()["mode"], "repeater")

    def test_a_router_that_answers_with_the_access_point_gone_needs_no_new_connection(self):
        self.switch_on()
        self.watch.silent = True
        self.seconds(1)
        self.watch.silent = False
        self.seconds(60)
        self.assertNotIn(self.CONNECT, self.events)

    def test_the_home_wlan_is_connected_anew_only_at_rest(self):
        self.switch_on()
        self.watch.silent = True
        self.seconds(1)
        # a start between the silence and the new connection
        self.rest = False
        self.seconds(60)
        self.assertNotIn(self.CONNECT, self.events)
        self.rest = True
        self.seconds(2)
        self.assertEqual(self.events.count(self.CONNECT), 1)

    def test_it_waits_for_a_router_that_stays_silent(self):
        self.switch_on()
        self.watch.silent = True
        self.seconds(3 * int(hotspot.LOCK_S))
        self.assertEqual(self.shown(), ("held", "ROUTER_SILENT", 0))
        self.assertEqual(self.events.count(self.CONNECT), 1)
        self.watch.silent = False
        self.seconds(20)
        self.assertEqual(self.shown(), ("on", None, 2))

    def test_the_second_silence_within_a_day_switches_it_off(self):
        self.switch_on()
        self.watch.silent = True
        self.seconds(1)
        self.watch.silent = False
        self.seconds(int(hotspot.LOCK_S) + 5)
        self.assertEqual(self.shown()[0], "on")
        self.watch.silent = True
        self.seconds(1)
        self.assertEqual(self.shown(), ("off", "ROUTER_SILENT", 0))
        self.assertEqual(self.spot.status()["mode"], "off")
        self.assertIsNone(self.lease())
        # the mower itself still gets its own connection back
        self.seconds(int(hotspot.RECONNECT_S))
        self.assertEqual(self.events.count(self.CONNECT), 1)
        self.watch.silent = False
        self.seconds(int(hotspot.LOCK_S) + 5)
        self.assertEqual(self.shown(), ("off", "ROUTER_SILENT", 0))
        # a new service keeps it
        self.assertEqual(self.make().status()["reason"], "ROUTER_SILENT")
        # the owner switches it on again: the next silence is the first one
        self.switch_on()
        self.assertEqual(self.shown(), ("on", None, 2))
        self.watch.silent = True
        self.seconds(1)
        self.assertEqual(self.shown(), ("held", "ROUTER_SILENT", 0))

    def test_a_silence_a_day_later_is_the_first_one(self):
        self.switch_on()
        self.watch.silent = True
        self.seconds(1)
        self.watch.silent = False
        self.later(hotspot.SILENT_AGAIN_S)
        self.seconds(10)
        self.assertEqual(self.shown()[0], "on")
        self.watch.silent = True
        self.seconds(1)
        self.assertEqual(self.shown(), ("held", "ROUTER_SILENT", 0))

    def test_the_router_is_asked_only_while_the_access_point_is_up(self):
        self.seconds(10)
        self.assertEqual(self.watch.looks, 0)
        self.switch_on()
        self.watch.silent, self.rest = True, False
        self.spot.tick()
        self.seconds(10)
        self.assertEqual((self.watch.looks, self.shown()), (0, ("held", "MOWING", 0)))
        self.assertGreater(self.watch.closed, 0)

    def test_an_opened_login_switches_it_off_for_good(self):
        self.switch_on()
        self.login = "open"
        self.later(1)
        self.assertIsNotNone(self.spot._why_not(self.now, quick=True))
        self.spot.tick()
        self.assertEqual(self.shown(), ("off", "LOGIN", 0))
        self.assertIsNone(self.lease())
        self.assertEqual(self.table.part, off())
        # a new login does not bring it back, a new service neither
        self.login = "set"
        self.later(5)
        self.spot.tick()
        self.assertEqual(self.shown(), ("off", "LOGIN", 0))
        self.spot = self.make()
        self.assertEqual(self.shown(), ("off", "LOGIN", 0))
        self.spot.set({"mode": "repeater"})
        self.spot.tick()
        self.assertEqual(self.shown(), ("on", None, 2))

    def test_a_login_that_is_not_there_holds_it(self):
        self.switch_on()
        for state in (None, "unset"):
            self.login = state
            self.later(5)
            self.spot.tick()
            self.assertEqual(self.shown(), ("held", "LOGIN", 0), state)
            self.assertIsNone(self.lease())
            self.login = "set"
            self.later(5)
            self.spot.tick()
            self.assertEqual(self.shown()[0], "on")

    def test_a_unit_that_tells_nothing_counts_as_dead(self):
        self.spot.set({"mode": "repeater"})
        self.spot.tick()
        self.later(hotspot.STATE_GRACE_S - 1)
        self.spot.tick()
        self.assertEqual(self.shown(), ("held", None, 0))
        self.assertIsNotNone(self.lease())
        self.later(5)
        self.spot.tick()
        self.assertEqual(self.shown(), ("held", "AP_FAILED", 0))
        self.assertIsNone(self.lease())
        self.assertEqual(self.table.part, off())
        self.assertEqual(self.events[-1], "--no-block stop mowbite-hotspot.service")
        # kept off for a while, then tried again
        self.unit("up")
        self.later(hotspot.LOCK_S - 10)
        self.spot.tick()
        self.assertEqual(self.shown(), ("held", "AP_FAILED", 0))
        self.later(15)
        self.unit("up")
        self.spot.tick()
        self.assertEqual(self.shown()[0], "on")
        # a state that grew old, one from the future and one that is none
        for write in (lambda: self.unit("up", age=hotspot.STATE_FRESH_S + 1), lambda: self.unit("up", age=-30),
                      lambda: self.unit("sideways")):
            self.spot._locked = None
            self.unit("up")
            self.later(30)
            self.unit("up")
            self.spot.tick()
            self.assertEqual(self.shown()[0], "on")
            self.later(30)
            write()
            self.spot.tick()
            self.assertEqual(self.shown(), ("held", "AP_FAILED", 0))

    def test_what_the_unit_holds_for_is_shown(self):
        self.switch_on()
        for reason in ("NO_UPLINK", "RADAR_CHANNEL", "AP_FAILED", "HELPER_FAILED", "KEY_UNSUPPORTED"):
            self.later(5)
            self.unit("held", reason, devices=4)
            self.spot.tick()
            self.assertEqual(self.shown(), ("held", reason, 0))
            # the unit tries on: the lease and the rules stay
            self.assertIsNotNone(self.lease())
            self.assertEqual(self.table.part, on())
        self.later(5)
        self.unit("held", "ADDRESS_CLASH")
        self.spot.tick()
        self.assertEqual(self.shown(), ("held", "AP_FAILED", 0))
        self.later(5)
        self.unit("down")
        self.spot.tick()
        self.assertEqual(self.shown(), ("held", None, 0))

    def test_the_setup_wlan_goes_first(self):
        self.switch_on()
        # the unit gave the interface to the setup WLAN: its devices must reach the mower, the rules of the repeater go
        self.later(5)
        self.unit("held", "SETUP_AP")
        self.spot.tick()
        self.assertEqual(self.shown(), ("held", "SETUP_AP", 0))
        self.assertEqual(self.table.part, off())
        self.assertIsNone(self.lease())
        self.later(hotspot.SETUP_RETRY_S - 5)
        self.spot.tick()
        self.assertEqual(self.table.part, off())
        self.later(10)
        self.unit("up")
        self.spot.tick()
        self.assertEqual(self.shown()[0], "on")
        # the setup WLAN the service knows of: not even tried
        self.setup = True
        self.later(5)
        self.spot.tick()
        self.assertEqual(self.shown(), ("held", "SETUP_AP", 0))
        self.assertIsNone(self.lease())

    def test_the_end_of_the_service_closes(self):
        self.switch_on()
        self.spot.stop()
        self.assertEqual(self.table.part, off())
        self.assertIsNone(self.lease())
        self.assertEqual(self.events[-1], "--no-block stop mowbite-hotspot.service")
        # the settings stay for the next start
        again = self.make()
        self.assertEqual(again.status()["mode"], "repeater")


class Settings(Base):
    def test_status(self):
        status = {"mode": "off", "state": "off", "reason": None, "devices": 0}
        self.assertEqual(self.spot.status(), status)

    def test_only_the_mode_is_kept(self):
        self.switch_on()
        with open(self.spot.config) as f:
            self.assertEqual(json.load(f), {"mode": "repeater", "off_reason": None})
        self.assertEqual(os.stat(os.path.dirname(self.spot.config)).st_mode & 0o777, 0o700)

    def test_an_older_hotspot_is_off_and_its_fields_go(self):
        os.makedirs(os.path.dirname(self.spot.config), exist_ok=True)
        for mode in ("extender", "extender_cellular", "repeater"):
            with open(self.spot.config, "w") as f:
                json.dump({"mode": mode, "ssid": "Garten", "access": "app", "limit_day_mb": 200,
                           "limit_month_mb": 1000, "off_reason": None}, f)
            self.assertEqual(self.make().status()["mode"], "off" if mode != "repeater" else "repeater", mode)
            with open(self.spot.config) as f:
                self.assertEqual(set(json.load(f)), {"mode", "off_reason"})

    def test_values_that_do_not_fit(self):
        for params, field in (({"mode": "on"}, "mode"), ({"mode": None}, "mode"), ({}, "mode"),
                              ({"mode": "extender"}, "mode"), ({"mode": "repeater", "ssid": "Garten"}, "ssid"),
                              ({"mode": "repeater", "password": "x" * 12}, "password"), ({"color": "green"}, "color")):
            with self.assertRaises(hotspot.Invalid, msg=params) as refused:
                self.spot.set(params)
            self.assertEqual((refused.exception.reason, refused.exception.data), ("INVALID", {"field": field}))
        self.assertEqual(self.spot.status()["mode"], "off")
        self.assertEqual(self.events, [])

    def test_only_switching_off_goes_without_the_login(self):
        self.switch_on()
        for state in ("open", "unset", None):
            self.login = state
            with self.assertRaises(Refused, msg=state) as refused:
                self.spot.set({"mode": "repeater"})
            self.assertEqual(refused.exception.reason, "LOGIN_OPEN")
        self.assertEqual(self.spot.status()["mode"], "repeater")
        self.assertEqual(self.spot.set({"mode": "off"})["mode"], "off")

    def test_a_set_ends_the_time_it_was_kept_off(self):
        self.switch_on()
        self.heat(90)
        self.later(5)
        self.spot.tick()
        self.heat(40)
        self.spot.set({"mode": "repeater"})
        self.spot.tick()
        self.assertEqual(self.shown()[0], "on")

    def test_set_wakes_the_thread(self):
        self.assertFalse(self.spot._wake.is_set())
        self.spot.set({"mode": "off"})
        self.assertTrue(self.spot._wake.is_set() and self.spot._due)


if __name__ == "__main__":
    unittest.main()
