"""The WLAN for other devices (hotspot.py) and its rules (nftables.py): what a guest may reach, with real packets where
the kernel lets a test have network namespaces; the order of rules, lease and unit; what switches the hotspot off.

  python3 -I host/test/test_hotspot.py
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import unittest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "boot"))
sys.path.insert(0, HERE)
from mowbite_host import Refused, hotspot, nftables, paths  # noqa: E402
from test_cellular import FakeNft  # noqa: E402

DOORS = {1883: 1885, 9001: 9002}
NET = "10.88.7.0/24"
CONF = "unit=mowbite-hotspot.service\ntool=/usr/lib/mowbite/hotspot\niface=wlan1\nuplink_wifi=wlan0\n" \
       f"max_devices=8\nnet={NET}\n"
SECRET = "correct horse 42"


def on(access="app", rate=1250):
    return nftables.guests_on("wlan1", "wlan0", NET, access, rate, DOORS)


def match(left, right, op="=="):
    return {"match": {"op": op, "left": left, "right": right}}


FROM_GUESTS = match({"meta": {"key": "iifname"}}, "wlan1")
TO_GUESTS = match({"meta": {"key": "oifname"}}, "wlan1")
TO_DOORS = match({"payload": {"protocol": "tcp", "field": "dport"}}, {"set": [1885, 9002]})
DROP, ACCEPT = {"drop": None}, {"accept": None}


class Rules(unittest.TestCase):
    def test_off_forwards_nothing_and_shuts_the_guest_listeners(self):
        chains, sets = nftables.guests_off("wlan1", DOORS)
        self.assertEqual(sets, {})
        # what comes in from the interface stays free for the setup WLAN, but for the guest listeners
        self.assertEqual(chains, {"input": [[TO_DOORS, DROP]], "forward": [[FROM_GUESTS, DROP], [TO_GUESTS, DROP]]})

    def test_on_lets_a_guest_to_dhcp_dns_and_the_guest_listeners_only(self):
        chains, sets = on()
        self.assertEqual(sorted(chains), ["forward", "guests", "guests_back", "guests_out", "input", "postrouting",
                                          "prerouting"])
        # the guest listeners only through the chain of the guests
        self.assertEqual(chains["input"], [[FROM_GUESTS, {"jump": {"target": "guests"}}], [TO_DOORS, DROP]])
        guests = chains["guests"]
        self.assertEqual([list(rule[-1]) for rule in guests],
                         [["drop"], ["accept"], ["drop"], ["accept"], ["accept"], ["drop"], ["accept"], ["drop"]])
        self.assertEqual(guests[-1], [DROP])
        self.assertTrue(all(len(rule) >= 2 for rule in guests[:-1]))
        self.assertEqual(guests[0][0], match({"meta": {"key": "nfproto"}}, "ipv4", "!="))
        # DHCP before the source is looked at, everything after it only from the network of the guests
        self.assertEqual([m["match"]["right"] for m in guests[1][:-1]], [68, 67])
        self.assertEqual(guests[2][0], match({"payload": {"protocol": "ip", "field": "saddr"}},
                                             {"prefix": {"addr": "10.88.7.0", "len": 24}}, "!="))
        self.assertEqual([(r[0]["match"]["left"]["payload"]["protocol"], r[0]["match"]["right"]) for r in guests[3:5]],
                         [("udp", 53), ("tcp", 53)])
        # new connections to the listeners are counted per address before they are taken
        tries = guests[5][2]["set"]
        self.assertEqual((guests[5][0], guests[6]), (TO_DOORS, [TO_DOORS, ACCEPT]))
        self.assertEqual((tries["op"], tries["set"], tries["elem"]),
                         ("update", "@tries", {"payload": {"protocol": "ip", "field": "saddr"}}))
        self.assertEqual(tries["stmt"], [{"limit": {"rate": 10, "per": "minute", "burst": 5, "inv": True}}])
        # room for every address of the network: a full set would let the rule pass
        self.assertEqual(sets["tries"]["size"], 256)
        self.assertEqual(chains["prerouting"],
                         [[FROM_GUESTS, match({"payload": {"protocol": "tcp", "field": "dport"}}, port),
                           {"redirect": {"port": door}}] for port, door in DOORS.items()])

    def test_on_forwards_guests_to_the_way_and_answers_back(self):
        chains, _ = on()
        from_way = match({"meta": {"key": "iifname"}}, "wlan0")
        to_way = match({"meta": {"key": "oifname"}}, "wlan0")
        self.assertEqual(chains["forward"], [[FROM_GUESTS, to_way, {"jump": {"target": "guests_out"}}],
                                             [from_way, TO_GUESTS, {"jump": {"target": "guests_back"}}],
                                             [FROM_GUESTS, DROP], [TO_GUESTS, DROP], [from_way, to_way, DROP]])
        out, back = chains["guests_out"], chains["guests_back"]
        for chain in (out, back):
            self.assertEqual(chain[0], [match({"meta": {"key": "nfproto"}}, "ipv4", "!="), DROP])
            self.assertEqual(chain[-1], [DROP])
            # one rule accepts, after the limit
            self.assertEqual([list(rule[-1]) for rule in chain].count("accept"), 0)
            self.assertEqual(sum(rule[-1] == ACCEPT for rule in chain), 1)
            limit = chain[-3][0]["limit"]
            self.assertEqual((limit["rate"], limit["rate_unit"], limit["per"], limit["inv"]),
                             (1250, "kbytes", "second", True))
            self.assertEqual(chain[-3][1], DROP)
        private = out[1][0]["match"]["right"]["set"]
        self.assertEqual([f"{p['prefix']['addr']}/{p['prefix']['len']}" for p in private], list(nftables.PRIVATE))
        self.assertEqual(out[1][1], DROP)
        self.assertEqual(out[3][1]["match"]["right"], ["established", "new"])
        self.assertEqual(back[2][0]["match"]["right"], ["established", "related"])
        self.assertEqual(chains["postrouting"],
                         [[to_way, match({"payload": {"protocol": "ip", "field": "saddr"}},
                                         {"prefix": {"addr": "10.88.7.0", "len": 24}}), {"masquerade": None}]])

    def test_internet_only_opens_no_listener(self):
        chains, sets = on("internet")
        self.assertEqual(sets, {})
        self.assertNotIn("prerouting", chains)
        self.assertNotIn(json.dumps(TO_DOORS), json.dumps(chains["guests"]))
        self.assertEqual(chains["input"][1], [TO_DOORS, DROP])
        self.assertEqual({name: rules for name, rules in chains.items() if name not in ("guests", "prerouting")},
                         {name: rules for name, rules in on().chains.items() if name not in ("guests", "prerouting")})

    def test_bad_values(self):
        good = ("wlan1", "wlan0", NET, "app", 1250, DOORS)
        for at, value in ((0, "wlan1; accept"), (1, "wlan1"), (1, ""), (2, "8.8.8.0/24"), (2, "10.88.0.0/16"),
                          (2, "fd88::/64"), (3, "all"), (4, 0), (4, 2048), (4, 12.5), (5, {}), (5, {1883: 70000})):
            args = list(good)
            args[at] = value
            with self.assertRaises(ValueError, msg=value):
                nftables.guests_on(*args)
        for iface, doors in (("wlan 1", DOORS), ("wlan1", {})):
            with self.assertRaises(ValueError):
                nftables.guests_off(iface, doors)

    def test_parts_share_the_base_chains_mobile_first(self):
        mobile = nftables.mobile("usb0", (32768, 60999))
        whole = nftables.merged({"guests": on(), "mobile": mobile})
        self.assertEqual(list(whole.chains), ["input", "forward", "prerouting", "postrouting", "mobile", "guests",
                                              "guests_out", "guests_back"])
        for base in ("input", "forward"):
            self.assertEqual(whole.chains[base], mobile.chains[base] + on().chains[base])
        self.assertEqual(list(whole.sets), ["tries"])
        self.assertEqual(nftables.merged({"mobile": mobile}), mobile)
        # a chain of its own belongs to one part
        with self.assertRaises(ValueError):
            nftables.merged({"mobile": mobile, "guests": nftables.Part({"mobile": [[DROP]]}, {})})
        cmds = nftables.commands(whole)
        kinds = [next(iter(cmd["add"])) for cmd in cmds[3:]]
        self.assertEqual(kinds[:9], ["set"] + ["chain"] * 8)
        self.assertEqual(set(kinds[9:]), {"rule"})
        hooks = {cmd["add"]["chain"]["name"]: cmd["add"]["chain"] for cmd in cmds[4:12]}
        self.assertEqual({key: hooks["prerouting"][key] for key in ("type", "hook", "prio")},
                         {"type": "nat", "hook": "prerouting", "prio": -100})
        self.assertEqual({key: hooks["postrouting"][key] for key in ("type", "hook", "prio")},
                         {"type": "nat", "hook": "postrouting", "prio": 100})

    def test_table_holds_each_part_beside_the_other(self):
        nft = FakeNft()
        table = nftables.Table(nft)
        mobile = nftables.mobile("usb0", (32768, 60999))
        off = nftables.guests_off("wlan1", DOORS)
        self.assertTrue(table.hold("guests", off))
        self.assertTrue(table.hold("mobile", mobile))
        self.assertFalse(table.hold("guests", off))
        self.assertEqual(nftables.normalized(nft.table), nftables.expected(nftables.merged({"mobile": mobile,
                                                                                            "guests": off})))
        self.assertTrue(table.hold("guests", on()))
        self.assertFalse(table.hold("mobile", mobile))
        # the addresses the set holds at the moment are no difference, another size of it is one
        tries = next(item["set"] for item in nft.table if "set" in item)
        tries["elem"] = [{"elem": {"val": "10.88.7.2", "expires": 100}}]
        self.assertFalse(table.hold("guests", on()))
        tries["size"] = 8
        self.assertTrue(table.hold("guests", on()))
        # a part that cannot be set does not count as held: the next hold of the other part keeps the old one
        nft.forgets = on("internet").chains["guests"][-1]
        with self.assertRaisesRegex(nftables.Unavailable, "read back differ"):
            table.hold("guests", on("internet"))
        nft.forgets = None
        self.assertTrue(table.hold("mobile", mobile))
        self.assertEqual(nftables.normalized(nft.table),
                         nftables.expected(nftables.merged({"mobile": mobile, "guests": on()})))

    def test_rules_hold_against_packets(self):
        probe = os.path.join(HERE, "firewall_probe.py")
        try:
            done = subprocess.run(["unshare", "-rn", sys.executable, "-I", probe, "guests"], capture_output=True,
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
        guest, home, mower = "open from 10.88.7.2", "open from 10.98.0.1", "open from 10.98.0.2"
        names = [name for name in result["internet"]]
        self.assertEqual(len(names), 28)
        mobile = [name for name in result["held"]]
        # the mobile interface is held as without the guests, whatever their WLAN does
        for state in ("off", "app"):
            self.assertEqual({name: result[state][name] for name in mobile}, result["held"], state)
        seen = {state: {name: result[state][name] for name in names} for state in ("open", "off", "app", "internet")}
        counted = ("guest connections to the app at once", "guest sends", "guest receives")
        # without rules a guest reaches everything, the listeners on the ports asked for
        wanted = {name: "open" for name in names if name not in counted}
        wanted.update({name: guest for name in names if "over udp" not in name and "dhcp" not in name
                       and "pings" not in name and "another network" not in name and name not in counted})
        wanted.update({"guest dns from another network": "open", "guest to the app": "1883",
                       "guest to the app over websocket": "9001",
                       "guest from another network to the internet": "open from 10.77.0.5", "home to a guest": home,
                       "guest over ipv6": "open from fd88::2",
                       "home to the guest listener": home, "home to the app": home})
        self.assertEqual({name: seen["open"][name] for name in wanted}, wanted)
        self.assertEqual(seen["open"]["guest connections to the app at once"], " ".join(["1883"] * 7))
        self.assertGreater(min(seen["open"]["guest sends"], seen["open"]["guest receives"]), 900)

        # off: as before for what comes in (the setup WLAN), nothing forwarded, the guest listeners shut for all
        through = [name for name in names if "internet" in name or "network" in name and "dns" not in name
                   and "dhcp" not in name or name.startswith("home to a guest")]
        wanted = {name: "silent" if name in through else seen["open"][name] for name in names if name not in counted}
        wanted.update({"guest to the guest listener": "silent", "home to the guest listener": "silent"})
        self.assertEqual({name: seen["off"][name] for name in wanted}, wanted)
        self.assertEqual((seen["off"]["guest sends"], seen["off"]["guest receives"]), (0, 0))

        # on: DHCP, DNS and the internet as the mower; with access app the ports of the app land on the guest listeners
        still = {"guest dhcp": "open", "guest dhcp without an address of the network": "open",
                 "guest dns over udp": "open", "guest dns over tcp": guest, "guest to the internet": mower,
                 "guest to the internet over udp": "open", "guest pings the internet": "open", "home to the app": home}
        for state, doors in (("app", {"guest to the app": "1885", "guest to the app over websocket": "9002",
                                      "guest to the guest listener": guest}), ("internet", {})):
            wanted = {name: "silent" for name in names if name not in counted}
            wanted.update(still)
            wanted.update(doors)
            self.assertEqual({name: seen[state][name] for name in wanted}, wanted, state)
            # the rate of the probe is 125 kbytes/s with as much at once: far less than was sent arrives
            for name in counted[1:]:
                self.assertTrue(100 <= seen[state][name] <= 450, (state, name, seen[state][name]))
        # five new connections of an address at once, two of them were used before; then one per 6 s
        landed = seen["app"]["guest connections to the app at once"].split()
        self.assertTrue(set(landed) == {"1885"} and 1 <= len(landed) <= 5, landed)
        self.assertEqual(seen["internet"]["guest connections to the app at once"], "silent")


class Run:
    """The tool of the platform and systemctl as the host calls them."""

    def __init__(self, events):
        self.events = events
        self.password = None
        self.ssid = None
        self.fail = None
        self.argv = []

    def __call__(self, argv, timeout=30, input=None, env=None):  # noqa: A002 - as command.run
        self.argv.append(list(argv))
        if argv[0] == "systemctl":
            self.events.append(" ".join(argv[1:]))
            return 0, "", ""
        if argv[1] == "password":
            return (0, self.password + "\n", "") if self.password else (1, "", "no profile")
        if self.fail:
            return 1, "", self.fail
        self.ssid, self.password = input.split("\n")[:2]
        self.events.append("profile")
        return 0, "", ""


class Table:
    """nftables.Table as the hotspot sees it: which part of the guests it holds."""

    def __init__(self, events, lease):
        self.events, self.lease = events, lease
        self.part = None
        self.down = False

    def hold(self, name, part):
        assert name == "guests"
        if self.down:
            raise nftables.Unavailable("libnftables (2): no libnftables.so.1")
        kind = "rules on" if "guests" in part.chains else "rules off"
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
        self.login, self.rest, self.setup = "set", True, False
        self.now, self.boot = 1000.0, 50000.0
        # What the unit tells while it runs: (state, reason, devices), written anew as time goes on.
        self.alive = None
        self.spot = self.make()

    def make(self):
        return hotspot.Hotspot(self.paths, hotspot.platform(self.paths), self.table, DOORS,
                               login_state=lambda: self.login, at_rest=lambda: self.rest,
                               setup_open=lambda: self.setup, run=self.run, clock=lambda: self.now,
                               boot=lambda: self.boot)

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

    def switch_on(self, **more):
        self.spot.set({"mode": "extender", "password": SECRET, **more})
        self.unit("up", devices=2)
        self.spot.tick()


class Platform(Base):
    def test_the_file_of_the_platform(self):
        p = hotspot.platform(self.paths)
        self.assertEqual(p, ("mowbite-hotspot.service", self.root + "/usr/lib/mowbite/hotspot", "wlan1", "wlan0", 8,
                             NET, 125 * hotspot.RATE_MBIT, hotspot.HOT_C))
        with open(self.paths.hotspot_conf, "a") as f:
            f.write("rate_mbit=50\nhot_c=65\n")
        self.assertEqual(hotspot.platform(self.paths)[-2:], (6250, 65))

    def test_no_file_or_one_that_does_not_fit_means_no_hotspot(self):
        for line in ("net=8.8.8.0/24", "net=10.88.0.0/16", "iface=wlan0", "iface=wlan1;x", "unit=x.timer",
                     "tool=hotspot", "max_devices=0", "max_devices=many", "rate_mbit=0", "rate_mbit=1024", "hot_c=20"):
            with open(self.paths.hotspot_conf, "w") as f:
                f.write(CONF + line + "\n")
            self.assertIsNone(hotspot.platform(self.paths), line)
        with open(self.paths.hotspot_conf, "w") as f:
            f.write(CONF.replace("net=", "#net="))
        self.assertIsNone(hotspot.platform(self.paths))
        os.remove(self.paths.hotspot_conf)
        self.assertIsNone(hotspot.platform(self.paths))

    def test_every_rate_of_the_file_makes_rules(self):
        for mbit in range(1, 1001):
            nftables.guests_on("wlan1", "wlan0", NET, "app", 125 * mbit, DOORS)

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
        answer = self.spot.set({"mode": "extender", "ssid": "Garten", "password": SECRET})
        self.assertEqual((answer["mode"], answer["ssid"], answer["password"]), ("extender", "Garten", SECRET))
        self.spot.tick()
        self.assertEqual(self.events, ["profile", "rules on, lease gone", "--no-block start mowbite-hotspot.service"])
        self.assertEqual(self.lease(), f"{int(self.boot) + 30} wlan0\n")
        # the unit has not told its state yet
        self.assertEqual(self.shown(), ("held", None, 0))
        self.unit("up", devices=3)
        self.later(5)
        self.spot.tick()
        self.assertEqual(self.shown(), ("on", None, 3))
        # every round a new lease and a start, which a running unit ignores
        self.assertEqual(self.lease(), f"{int(self.boot) + 30} wlan0\n")
        self.assertEqual(self.events[3:], ["--no-block start mowbite-hotspot.service"])
        self.assertEqual(self.table.part, on())

    def test_off_rules_first_then_the_lease_then_the_unit(self):
        self.switch_on()
        del self.events[:]
        self.spot.set({"mode": "off"})
        self.spot.tick()
        self.assertEqual(self.events, ["rules off, lease there", "--no-block stop mowbite-hotspot.service"])
        self.assertIsNone(self.lease())
        self.assertEqual(self.shown(), ("off", None, 0))

    def test_the_rules_follow_the_access(self):
        self.switch_on(access="internet")
        self.assertEqual(self.table.part, on("internet"))
        self.spot.set({"access": "app"})
        self.spot.tick()
        self.assertEqual(self.table.part, on())

    def test_no_rules_no_hotspot(self):
        self.table.down = True
        self.spot.set({"mode": "extender", "password": SECRET})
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
        self.spot.set({"mode": "extender", "password": SECRET})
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

    def test_an_opened_login_switches_it_off_for_good(self):
        self.switch_on()
        self.login = "open"
        self.later(1)
        self.assertIsNotNone(self.spot._why_not(self.now, quick=True))
        self.spot.tick()
        self.assertEqual(self.shown(), ("off", "LOGIN", 0))
        self.assertIsNone(self.lease())
        self.assertEqual(self.table.part, nftables.guests_off("wlan1", DOORS))
        # a new login does not bring it back, a new service neither
        self.login = "set"
        self.later(5)
        self.spot.tick()
        self.assertEqual(self.shown(), ("off", "LOGIN", 0))
        self.spot = self.make()
        self.assertEqual(self.shown(), ("off", "LOGIN", 0))
        self.spot.set({"mode": "extender"})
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
        self.spot.set({"mode": "extender", "password": SECRET})
        self.spot.tick()
        self.later(hotspot.STATE_GRACE_S - 1)
        self.spot.tick()
        self.assertEqual(self.shown(), ("held", None, 0))
        self.assertIsNotNone(self.lease())
        self.later(5)
        self.spot.tick()
        self.assertEqual(self.shown(), ("held", "AP_FAILED", 0))
        self.assertIsNone(self.lease())
        self.assertEqual(self.table.part, nftables.guests_off("wlan1", DOORS))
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
        for reason in ("NO_UPLINK", "RADAR_CHANNEL", "ADDRESS_CLASH", "AP_FAILED"):
            self.later(5)
            self.unit("held", reason, devices=4)
            self.spot.tick()
            self.assertEqual(self.shown(), ("held", reason, 0))
            # the unit tries on: the lease and the rules stay
            self.assertIsNotNone(self.lease())
            self.assertEqual(self.table.part, on())
        self.later(5)
        self.unit("held", "SOMETHING_NEW")
        self.spot.tick()
        self.assertEqual(self.shown(), ("held", "AP_FAILED", 0))
        self.later(5)
        self.unit("down")
        self.spot.tick()
        self.assertEqual(self.shown(), ("held", None, 0))

    def test_the_setup_wlan_goes_first(self):
        self.switch_on()
        # the unit gave the interface to the setup WLAN: its devices must reach the mower, the rules of the guests go
        self.later(5)
        self.unit("held", "SETUP_AP")
        self.spot.tick()
        self.assertEqual(self.shown(), ("held", "SETUP_AP", 0))
        self.assertEqual(self.table.part, nftables.guests_off("wlan1", DOORS))
        self.assertIsNone(self.lease())
        self.later(hotspot.SETUP_RETRY_S - 5)
        self.spot.tick()
        self.assertEqual(self.table.part, nftables.guests_off("wlan1", DOORS))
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
        self.assertEqual(self.table.part, nftables.guests_off("wlan1", DOORS))
        self.assertIsNone(self.lease())
        self.assertEqual(self.events[-1], "--no-block stop mowbite-hotspot.service")
        # the settings stay for the next start
        again = self.make()
        self.assertEqual(again.status()["mode"], "extender")


class Settings(Base):
    def test_status_and_get(self):
        status = self.spot.status()
        self.assertEqual(status, {"state": "off", "reason": None, "devices": 0, "used_day_mb": 0, "used_month_mb": 0,
                                  "mode": "off", "ssid": None, "access": "app", "while_mowing": False,
                                  "limit_day_mb": 200, "limit_month_mb": 1000, "max_devices": 8,
                                  "address": "10.88.7.1", "modes": ["off", "extender"]})
        got = self.spot.get()
        self.assertIsNone(got["password"])
        self.assertEqual(got["limits"], {"ssid_max": 32, "password_min": 12, "password_max": 63, "password_made": 16,
                                         "modes": ["off", "extender"],
                                         "limit_day_mb": [10, 10000], "limit_month_mb": [10, 100000],
                                         "max_devices": [8, 8]})
        self.assertEqual({k: v for k, v in got.items() if k not in ("password", "limits")}, status)

    def test_name_and_password_are_made_when_none_is_given(self):
        got = self.spot.set({"mode": "extender"})
        self.assertRegex(got["ssid"], r"^MowBite-[A-Z2-9]{4}$")
        self.assertRegex(got["password"], r"^[A-Za-z2-9]{16}$")
        self.assertEqual((self.run.ssid, self.run.password), (got["ssid"], got["password"]))
        # switching on again writes no profile, a new name keeps the password
        self.spot.set({"mode": "off"})
        self.spot.set({"mode": "extender"})
        self.assertEqual(self.events.count("profile"), 1)
        password = got["password"]
        self.assertEqual(self.spot.set({"ssid": "Garten"})["password"], password)
        self.assertEqual((self.run.ssid, self.events.count("profile")), ("Garten", 2))
        self.assertEqual(self.spot.set({"ssid": "Garten", "limit_day_mb": 50})["limit_day_mb"], 50)
        self.assertEqual(self.events.count("profile"), 2)

    def test_the_password_stays_in_the_profile(self):
        self.switch_on(ssid="Garten")
        with open(self.spot.config) as f:
            kept = f.read()
        self.assertNotIn(SECRET, kept)
        self.assertEqual(json.loads(kept), {"mode": "extender", "ssid": "Garten", "access": "app",
                                            "limit_day_mb": 200, "limit_month_mb": 1000, "off_reason": None})
        self.assertNotIn(SECRET, json.dumps(self.spot.status()))
        # to the tool over stdin, never as an argument
        self.assertNotIn(SECRET, json.dumps(self.run.argv))
        self.assertEqual(os.stat(os.path.dirname(self.spot.config)).st_mode & 0o777, 0o700)

    def test_values_that_do_not_fit(self):
        for field, value in (("mode", "on"), ("mode", None), ("ssid", ""), ("ssid", "x" * 33), ("ssid", " Garten"),
                             ("ssid", "Gärten"), ("ssid", 5), ("password", "short"), ("password", "x" * 64),
                             ("password", "zwölf zeichen!"), ("password", None), ("access", "all"),
                             ("while_mowing", "yes"), ("limit_day_mb", 5), ("limit_day_mb", "200"),
                             ("limit_day_mb", True), ("limit_month_mb", 100001), ("max_devices", 4),
                             ("color", "green")):
            with self.assertRaises(hotspot.Invalid, msg=(field, value)) as refused:
                self.spot.set({"mode": "extender", field: value})
            self.assertEqual((refused.exception.reason, refused.exception.data), ("INVALID", {"field": field}))
        self.assertEqual(self.spot.status()["mode"], "off")
        self.assertEqual(self.events, [])
        # the number of devices is the one of the platform
        self.assertEqual(self.spot.set({"max_devices": 8})["max_devices"], 8)

    def test_not_yet(self):
        for params, field in (({"mode": "extender_cellular"}, "mode"), ({"while_mowing": True}, "while_mowing")):
            with self.assertRaises(Refused) as refused:
                self.spot.set(params)
            self.assertEqual((refused.exception.reason, refused.exception.data), ("NOT_YET", {"field": field}))
        self.assertFalse(self.spot.set({"while_mowing": False})["while_mowing"])
        # a mode kept from a later version is not taken either
        with open(self.spot.config, "w") as f:
            json.dump({"mode": "extender_cellular"}, f)
        self.assertEqual(self.make().status()["mode"], "off")

    def test_only_switching_off_goes_without_the_login(self):
        self.switch_on()
        for state in ("open", "unset", None):
            self.login = state
            for params in ({"mode": "extender"}, {"ssid": "Garten"}, {"access": "internet"}, {},
                           {"mode": "off", "password": SECRET + "!"}):
                with self.assertRaises(Refused, msg=(state, params)) as refused:
                    self.spot.set(params)
                self.assertEqual(refused.exception.reason, "LOGIN_OPEN")
        self.assertEqual((self.spot.status()["mode"], self.run.password), ("extender", SECRET))
        self.assertEqual(self.spot.set({"mode": "off"})["mode"], "off")

    def test_a_profile_that_is_not_written_changes_nothing(self):
        self.run.fail = f"nmcli: bad secret {SECRET}"
        with self.assertRaises(Refused) as refused:
            self.spot.set({"mode": "extender", "password": SECRET})
        self.assertEqual(refused.exception.reason, "INTERNAL")
        self.assertNotIn(SECRET, str(refused.exception))
        self.assertEqual(self.spot.status()["mode"], "off")
        self.assertFalse(os.path.exists(self.spot.config))

    def test_a_set_ends_the_time_it_was_kept_off(self):
        self.switch_on()
        self.heat(90)
        self.later(5)
        self.spot.tick()
        self.heat(40)
        self.spot.set({"mode": "extender"})
        self.spot.tick()
        self.assertEqual(self.shown()[0], "on")

    def test_set_wakes_the_thread(self):
        self.assertFalse(self.spot._wake.is_set())
        self.spot.set({"mode": "off"})
        self.assertTrue(self.spot._wake.is_set() and self.spot._due)


if __name__ == "__main__":
    unittest.main()
