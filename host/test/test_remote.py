"""The mower from away (remote.py): the rules of the tunnel, also against real packets, its unit, signing in and out.

  python3 -I host/test/test_remote.py
"""
import contextlib
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import unittest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "boot"))
sys.path.insert(0, HERE)
from mowbite_host import Refused, nftables, paths, remote  # noqa: E402
from test_cellular import FakeNft  # noqa: E402


def rules():
    return nftables.tunnel(remote.INTERFACE, remote.TCP, remote.UDP)


class Rules(unittest.TestCase):
    def test_only_the_named_ports_come_in(self):
        chains = rules()
        self.assertEqual(sorted(chains), ["forward", "input", "tunnel"])
        ports = [(rule[0]["match"]["left"]["payload"]["protocol"], rule[0]["match"]["right"])
                 for rule in chains["tunnel"] if "payload" in rule[0].get("match", {}).get("left", {})]
        self.assertEqual(ports, [("tcp", 80), ("tcp", 9002), ("tcp", 8889), ("tcp", 8890), ("udp", 8189),
                                 ("icmp", "echo-request"), ("icmp", "destination-unreachable")])
        self.assertEqual(chains["tunnel"][0][1], {"drop": None})
        self.assertEqual(chains["tunnel"][-1], [{"drop": None}])
        self.assertEqual([rule[-1] for rule in chains["forward"]], [{"drop": None}] * 2)

    def test_bad_values(self):
        for net, tcp, udp in (("tun 0", (80,), ()), ("tun0", (), ()), ("tun0", (0,), ()), ("tun0", (80,), (32768,)),
                              ("tun0", (True,), ()), ("tun0", ("80",), ())):
            with self.assertRaises(ValueError, msg=(net, tcp, udp)):
                nftables.tunnel(net, tcp, udp)

    # Whoever sets the table first, the rules of the tunnel are in it: a tunnel that runs is never without them.
    def test_the_rules_stand_from_the_first_time_on(self):
        nft = FakeNft()
        table = nftables.Table(nft, always={"tunnel": rules()})
        self.assertTrue(table.hold("repeater", nftables.repeater_off("wlan1")))
        self.assertEqual(nftables.normalized(nft.table), nftables.expected(nftables.merged(
            {"repeater": nftables.repeater_off("wlan1"), "tunnel": rules()})))
        self.assertFalse(table.hold("tunnel", rules()))

    def test_rules_hold_against_packets(self):
        probe = os.path.join(HERE, "firewall_probe.py")
        try:
            done = subprocess.run(["unshare", "-rn", sys.executable, "-I", probe, "tunnel"], capture_output=True,
                                  text=True, timeout=300)
        except (FileNotFoundError, subprocess.TimeoutExpired) as error:
            self.skipTest(f"no unshare: {error}")
        if done.returncode == 3 or done.stderr.startswith("unshare:"):
            self.skipTest(done.stderr.strip().splitlines()[-1])
        self.assertEqual(done.returncode, 0, done.stderr)
        result = json.loads(done.stdout)
        # Without the rules everything gets through, so what stays silent below is held by them.
        self.assertEqual({name: answer for name, answer in result["open"].items() if answer != "open"},
                         {} if result["forwarding"] else {"forward from the tunnel": "silent",
                                                          "forward to the tunnel": "silent"})
        allowed = {*(f"tcp {port}" for port in remote.TCP), *(f"udp {port}" for port in remote.UDP), "ping in",
                   "tcp in from home"}
        self.assertEqual({name for name, answer in result["held"].items() if answer == "open"}, allowed)
        self.assertEqual({answer for name, answer in result["held"].items() if name not in allowed}, {"silent"})


PAGE = "https://login.tailscale.com/a/1a2b3c"
DAY = 86400
NOW = 1_800_000_000


def iso(when):
    from datetime import datetime, timezone
    return datetime.fromtimestamp(when, timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


class Tunnel:
    """systemd and tailscaled as the service sees them: the commands of the first, the state of the second."""

    def __init__(self):
        self.calls, self.runs, self.answers = [], False, True
        self.state, self.page, self.pages = "NeedsLogin", "", True
        self.own = {"ID": "n1", "Online": True, "DNSName": "mowbite.tail1.ts.net.",
                    "TailscaleIPs": ["fd7a:115c::1", "100.101.102.103"], "KeyExpiry": iso(NOW + 180 * DAY)}
        self.starts_fail = self.stops_fail = self.renews = False
        # Still online at this many looks after a renewal began, as tailscaled is for a moment.
        self.late = 1
        self.health = []

    def __call__(self, argv, timeout=30, input=None, env=None):  # noqa: A002 - as command.run
        self.calls.append(argv)
        name = os.path.basename(argv[0])
        if name == "systemd-run":
            if self.starts_fail:
                return 1, "", "no"
            self.runs = True
            if self.renews:
                self.renews, self.page = False, ""
        elif argv[:2] == ["systemctl", "is-active"]:
            return (0 if self.runs else 3), "", ""
        elif argv[:2] == ["systemctl", "stop"]:
            if self.stops_fail:
                return 1, "", "no"
            was, self.runs = self.runs, False
            return (0 if was else 5), "", ""
        elif name == "tailscale" and argv[2] == "up":
            if self.pages:
                self.page = PAGE
            self.renews = "--force-reauth" in argv
            return 1, "", "timeout"
        elif name == "tailscale" and argv[2] == "logout":
            self.state = "NeedsLogin"
        return 0, "", ""

    def ask(self, path):
        if not self.runs or not self.answers:
            raise remote.Unreached("ConnectionRefusedError")
        if self.state != "Running":
            return {"BackendState": self.state, "AuthURL": self.page, "Self": {"TailscaleIPs": None},
                    "Health": self.health}
        if not self.renews:
            return {"BackendState": self.state, "AuthURL": "", "Self": self.own}
        if self.late > 0:
            self.late -= 1
            return {"BackendState": self.state, "AuthURL": "", "Self": self.own}
        return {"BackendState": self.state, "AuthURL": self.page, "Self": {**self.own, "Online": False}}

    def renewed(self, end):
        self.renews, self.page, self.own["KeyExpiry"] = False, "", end

    def of(self, name):
        return [argv for argv in self.calls if os.path.basename(argv[0]) == name]


class Base(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.root)
        self.paths = paths.Paths(self.root)
        self.write(self.paths.tun)
        self.os("a")
        self.tunnel, self.nft, self.events = Tunnel(), FakeNft(), []
        self.ready, self.now, self.wall = True, 1000.0, float(NOW)
        self.table = nftables.Table(self.nft)
        self.remote = self.make()
        self.addCleanup(setattr, remote.time, "sleep", remote.time.sleep)
        remote.time.sleep = self.sleep

    def sleep(self, seconds):
        self.now += seconds

    def make(self):
        return remote.Remote(self.paths, self.table, ready=lambda: self.ready, event=self.events.append,
                             run=self.tunnel, ask=self.tunnel.ask, clock=lambda: self.now, wall=lambda: self.wall)

    def write(self, path, mode=0o644):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w"):
            pass
        os.chmod(path, mode)

    # An OS of this version is installed now, with the programs or without.
    def os(self, version, programs=True):
        folder = os.path.join(self.root, "versions", version)
        os.makedirs(folder, exist_ok=True)
        for name in ("tailscale", "tailscaled") if programs else ():
            self.write(os.path.join(folder, "tailscale", name), 0o755)
        os.makedirs(os.path.dirname(self.paths.os.current), exist_ok=True)
        if os.path.islink(self.paths.os.current):
            os.unlink(self.paths.os.current)
        os.symlink(folder, self.paths.os.current)
        return os.path.join(folder, "tailscale")

    def tick(self, seconds=remote.TICK_S):
        self.now += seconds
        self.remote.tick()
        return self.remote.status()

    def refused(self, call, *args):
        with self.assertRaises(Refused) as caught:
            call(*args)
        return caught.exception.reason

    def sign_in(self):
        self.remote.login({})
        self.tunnel.state, self.tunnel.page = "Running", ""
        return self.tick()


class Unit(Base):
    def test_off_until_the_owner_switches_it_on(self):
        self.assertEqual(self.remote.status(), {
            "available": True, "enabled": False, "state": "off", "reason": None, "name": None, "address": None,
            "expires": None, "port": 9002})
        for _ in range(3):
            self.tick()
        self.assertEqual(self.tunnel.of("systemd-run"), [])
        # A unit left over is stopped, once.
        self.assertEqual(self.tunnel.calls, [["systemctl", "stop", remote.UNIT]])
        self.assertEqual(self.nft.loads, [])

    def test_the_unit_ends_with_the_service_and_is_bounded(self):
        self.remote.set({"enabled": True})
        argv, = self.tunnel.of("systemd-run")
        given = {a[len("--property="):].partition("=")[0]: a[len("--property="):].partition("=")[2]
                 for a in argv if a.startswith("--property=")}
        self.assertEqual(given["BindsTo"], "mowbite-host.service")
        self.assertEqual(given["MemoryMax"], remote.MEMORY)
        self.assertEqual(given["CapabilityBoundingSet"], "CAP_NET_ADMIN CAP_NET_RAW")
        self.assertEqual((given["ProtectSystem"], given["ReadWritePaths"]), ("strict", self.remote.state_dir))
        self.assertEqual(os.stat(self.paths.remote_dir).st_mode & 0o777, 0o700)
        self.assertEqual(os.stat(self.remote.state_dir).st_mode & 0o777, 0o700)
        daemon = argv.index(os.path.join(os.path.realpath(self.paths.os.current), "tailscale", "tailscaled"))
        self.assertIn("--tun=mowbite0", argv[daemon:])
        self.assertIn("--no-logs-no-support", argv[daemon:])
        # Its own words hold the page for signing in.
        self.assertEqual((given["StandardOutput"], given["StandardError"]), ("null", "null"))
        # Started once, whatever comes after.
        self.tick()
        self.tick()
        self.assertEqual(len(self.tunnel.of("systemd-run")), 1)

    # First the rules, then the unit; without them no tunnel, and one that runs is stopped.
    def test_no_tunnel_without_its_rules(self):
        self.nft.down = True
        self.assertEqual(self.remote.set({"enabled": True})["reason"], "NO_FIREWALL")
        self.assertEqual(self.tunnel.of("systemd-run"), [])
        self.nft.down = False
        self.assertEqual(self.tick()["state"], "needs_login")
        self.assertEqual(nftables.normalized(self.nft.table), nftables.expected(rules()))
        self.nft.table = None
        self.tick()
        self.assertEqual(nftables.normalized(self.nft.table), nftables.expected(rules()))
        self.nft.down = True
        status = self.tick()
        self.assertEqual((status["state"], status["reason"], self.tunnel.runs), ("held", "NO_FIREWALL", False))

    def test_a_unit_that_does_not_stop_is_asked_again(self):
        self.remote.set({"enabled": True})
        self.tunnel.stops_fail = True
        self.remote.set({"enabled": False})
        self.assertTrue(self.tunnel.runs)
        self.tunnel.stops_fail = False
        self.tick()
        self.assertFalse(self.tunnel.runs)

    def test_what_the_mower_lacks(self):
        os.unlink(self.paths.tun)
        for _ in range(2):
            status = self.remote.status()
            self.assertEqual((status["available"], status["reason"]), (False, "NO_TUN"))
            self.assertEqual(self.refused(self.remote.set, {"enabled": True}), "NO_TUN")
            self.assertEqual(self.refused(self.remote.login, {}), "NO_TUN")
            self.assertFalse(self.remote.status()["enabled"])
            self.tick()
        self.write(self.paths.tun)
        self.os("b", programs=False)
        self.assertEqual(self.remote.status()["reason"], "NOT_IN_OS")
        self.assertEqual(self.refused(self.remote.set, {"enabled": True}), "NOT_IN_OS")
        self.assertEqual(self.remote.set({"enabled": False})["state"], "off")
        self.assertEqual(self.tunnel.of("systemd-run"), [])

    def test_no_tunnel_before_the_broker_has_its_listener(self):
        self.ready = False
        self.assertEqual(self.remote.set({"enabled": True})["reason"], "NO_BROKER")
        self.assertEqual(self.tunnel.of("systemd-run"), [])
        self.ready = True
        self.assertEqual(self.tick()["state"], "needs_login")

    # The OS brings the programs: a newer one is taken, one without them leaves the running tunnel.
    def test_the_programs_follow_the_os(self):
        self.remote.set({"enabled": True})
        self.sign_in()
        self.os("b", programs=False)
        self.assertEqual(self.tick()["state"], "on")
        self.assertEqual(len(self.tunnel.of("systemd-run")), 1)
        newer = self.os("c")
        self.assertEqual(self.tick()["state"], "on")
        self.assertIn(os.path.join(os.path.realpath(newer), "tailscaled"), self.tunnel.of("systemd-run")[-1])
        self.assertEqual(len(self.tunnel.of("systemd-run")), 2)

    def test_a_unit_that_ends_is_not_started_at_every_look(self):
        self.remote.set({"enabled": True})
        self.tunnel.runs = False
        for _ in range(3):
            self.assertEqual(self.tick()["reason"], "FAILED")
        self.assertEqual(len(self.tunnel.of("systemd-run")), 1)
        self.assertEqual(self.tick()["state"], "needs_login")
        self.assertEqual(len(self.tunnel.of("systemd-run")), 2)

    # The service was started anew: what ran under the one before is not trusted, and what was wanted comes back.
    def test_after_a_restart_of_the_service(self):
        self.remote.set({"enabled": True})
        self.sign_in()
        self.remote = self.make()
        self.assertEqual((self.remote.status()["enabled"], self.remote.status()["state"]), (True, "held"))
        self.tunnel.calls.clear()
        self.assertEqual(self.tick()["state"], "on")
        names = [argv[1] if argv[0] == "systemctl" else argv[0] for argv in self.tunnel.calls]
        self.assertLess(names.index("stop"), names.index("systemd-run"))
        self.assertEqual([event["type"] for event in self.events], ["REMOTE_ACCESS_ON"])


class SignIn(Base):
    def test_the_page_comes_only_in_the_answer(self):
        self.tunnel.health = [f"You are logged out. Visit {PAGE}", "no way out", 5]
        said = io.StringIO()
        with contextlib.redirect_stdout(said):
            answer = self.remote.login({})
        self.assertIn("remote: needs_login: no way out\n", said.getvalue())
        self.assertNotIn("http", said.getvalue())
        self.assertEqual((answer["url"], answer["state"], answer["enabled"]), (PAGE, "needs_login", True))
        self.assertNotIn(PAGE, json.dumps(self.remote.status()))
        for folder, _, names in os.walk(self.paths.remote_dir):
            for name in names:
                with open(os.path.join(folder, name)) as f:
                    self.assertNotIn(PAGE, f.read())
        up, = [argv for argv in self.tunnel.of("tailscale") if argv[2] == "up"]
        for flag in ("--reset", "--netfilter-mode=off", "--accept-dns=false", "--accept-routes=false", "--ssh=false"):
            self.assertIn(flag, up)
        self.assertNotIn("--force-reauth", up)

    def test_signed_in(self):
        status = self.sign_in()
        self.assertEqual(status, {
            "available": True, "enabled": True, "state": "on", "reason": None, "name": "mowbite.tail1.ts.net",
            "address": "100.101.102.103", "expires": NOW + 180 * DAY, "port": 9002})
        self.assertEqual(self.events, [{"type": "REMOTE_ACCESS_ON", "name": "mowbite.tail1.ts.net",
                                        "severity": "info", "resume": "auto"}])
        self.tick()
        self.assertEqual(len(self.events), 1)
        # Asked again while it is on: no page, nothing set anew.
        ups = len(self.tunnel.of("tailscale"))
        self.assertIsNone(self.remote.login({})["url"])
        self.assertEqual(len(self.tunnel.of("tailscale")), ups)
        # Another account: told again.
        self.tunnel.own["ID"] = "n2"
        self.tick()
        self.assertEqual(len(self.events), 2)

    def test_other_states(self):
        self.sign_in()
        self.tunnel.own["Online"] = False
        said = io.StringIO()
        with contextlib.redirect_stdout(said):
            self.assertEqual(self.tick()["state"], "connecting")
        self.assertEqual(said.getvalue(), "remote: connecting\n")
        self.tunnel.own["Online"] = True
        for backend, state in (("NeedsMachineAuth", "needs_approval"), ("Starting", "connecting"),
                               ("NoState", "connecting"), ("NeedsLogin", "needs_login")):
            self.tunnel.state = backend
            status = self.tick()
            self.assertEqual((status["state"], status["address"], status["expires"]), (state, None, None))
        self.tunnel.state = "NeedsMachineAuth"
        self.assertIsNone(self.remote.login({})["url"])
        self.tunnel.answers = False
        self.assertEqual(self.tick()["state"], "connecting")

    def test_without_the_internet_no_page(self):
        self.tunnel.pages = False
        self.assertEqual(self.refused(self.remote.login, {}), "NO_INTERNET")
        self.assertEqual(len([argv for argv in self.tunnel.of("tailscale") if argv[2] == "up"]), 1)
        self.tunnel.answers = False
        self.assertEqual(self.refused(self.remote.login, {}), "NO_INTERNET")
        # A page that is none is not passed on.
        self.tunnel.answers = True
        for page in ("javascript:alert(1)", "http://login.tailscale.com/a/1", "https://login.tailscale.com.example/1",
                     5):
            self.tunnel.page = page
            self.assertEqual(self.refused(self.remote.login, {}), "NO_INTERNET", page)

    def test_the_state_is_told_while_a_login_waits_for_its_page(self):
        self.tunnel.pages = False
        seen = []

        def sleep(seconds):
            self.now += max(seconds, remote.PAGE_S / 2)
            asked = threading.Thread(target=lambda: seen.append(self.remote.status()["state"]), daemon=True)
            asked.start()
            asked.join(2)
        remote.time.sleep = sleep
        self.assertEqual(self.refused(self.remote.login, {}), "NO_INTERNET")
        self.assertEqual(seen, ["needs_login"] * 2)

    def test_a_unit_that_does_not_start_is_told(self):
        self.tunnel.starts_fail = True
        self.assertEqual(self.refused(self.remote.login, {}), "FAILED")

    # Its end is told twice, each once, also over a restart of the service; then the owner signs in anew.
    def test_the_end_of_the_sign_in_is_told(self):
        self.sign_in()
        self.events.clear()
        seen = []
        for left in (20, 14, 13, 3.5, 3, 2, 0.5):
            self.wall = NOW + (180 - left) * DAY
            self.tick()
            self.remote = self.make()
            self.tick()
            seen += [(left, event["type"], event["days"]) for event in self.events]
            self.events.clear()
        self.assertEqual(seen, [(14, "REMOTE_ACCESS_EXPIRES", 14), (3, "REMOTE_ACCESS_EXPIRES", 3)])
        self.assertEqual(self.remote.login({})["url"], PAGE)
        self.assertIn("--force-reauth", [argv for argv in self.tunnel.of("tailscale") if argv[2] == "up"][-1])
        self.tunnel.renewed(iso(self.wall + 180 * DAY))
        self.assertEqual(self.tick()["state"], "on")
        # The time for the page is over: nothing is started anew, it was used.
        starts = len(self.tunnel.of("systemd-run"))
        self.tick(2 * remote.RENEW_WAIT_S)
        self.assertEqual(len(self.tunnel.of("systemd-run")), starts)
        self.wall += 170 * DAY
        self.tick()
        self.assertEqual([event["days"] for event in self.events], [10])

    # While a renewal waits the account takes the mower for offline: one not used brings the sign-in from before back.
    def test_a_renewal_left_alone_ends_by_itself(self):
        self.sign_in()
        self.wall = NOW + 170 * DAY
        self.assertEqual(self.remote.login({})["url"], PAGE)
        status = self.tick()
        self.assertEqual((status["state"], status["address"]), ("needs_login", "100.101.102.103"))
        # Asked again it is the same page, and the time goes on.
        self.assertEqual(self.remote.login({})["url"], PAGE)
        self.assertEqual(len([argv for argv in self.tunnel.of("tailscale") if "--force-reauth" in argv]), 1)
        self.tick(remote.RENEW_WAIT_S - 60)
        self.assertEqual(self.remote.status()["state"], "needs_login")
        self.assertEqual(self.tick(60)["state"], "on")
        self.assertEqual(len(self.tunnel.of("systemd-run")), 2)

    # Neither a file someone broke nor a full disk ends a tunnel that is signed in.
    def test_the_settings_cannot_be_read_or_kept(self):
        self.sign_in()
        self.wall += 170 * DAY
        for kept in ({"enabled": True, "node": 5, "told": [NOW + 180 * DAY, "x"]}, {"enabled": True, "told": 3},
                     {"enabled": True, "told": [1]}):
            with open(self.remote.config, "w") as f:
                json.dump(kept, f)
            self.remote = self.make()
            self.assertEqual(self.tick()["state"], "on", kept)
        for text in ("[]", "5", "{"):
            with open(self.remote.config, "w") as f:
                f.write(text)
            self.assertFalse(self.make().status()["enabled"], text)
        self.remote._save = self.full
        self.tunnel.own["ID"] = "n2"
        self.assertEqual(self.tick()["state"], "on")
        self.assertTrue(self.tunnel.runs)

    @staticmethod
    def full():
        raise OSError(28, "No space left on device")

    # An error nobody thought of ends the tunnel, not the service; the next look starts it again.
    def test_an_error_ends_the_tunnel(self):
        self.sign_in()
        looks = []

        def look():
            looks.append(1)
            if len(looks) == 1:
                raise RuntimeError("x")
            self.remote._stop.set()

        seen, self.remote._look = self.remote._look, look
        self.remote._wake.wait = lambda wait: looks.append((wait, self.remote.status()["state"], self.tunnel.runs))
        self.now += remote.START_AGAIN_S
        self.remote.run()
        self.assertEqual(looks[1], (remote.TICK_S, "held", False))
        self.assertTrue(self.tunnel.runs)
        self.remote._look = seen

    def test_an_account_without_an_end(self):
        for value in (None, "0001-01-01T00:00:00Z", "later", 5):
            self.tunnel.own["KeyExpiry"] = value
            self.assertIsNone(self.sign_in()["expires"], value)

    def test_forgotten(self):
        self.sign_in()
        self.write(os.path.join(self.remote.state_dir, "tailscaled.state"))
        self.remote.forget({})
        status = self.remote.status()
        self.assertEqual((status["state"], status["enabled"], self.tunnel.runs), ("off", False, False))
        self.assertFalse(os.path.exists(self.remote.state_dir))
        order = [argv[2] if "tailscale" in argv[0] else argv[1] for argv in self.tunnel.calls]
        self.assertLess(order.index("logout"), len(order) - 1 - order[::-1].index("stop"))
        self.events.clear()
        self.sign_in()
        self.assertEqual([event["type"] for event in self.events], ["REMOTE_ACCESS_ON"])

    def test_switched_off_the_sign_in_stays(self):
        self.sign_in()
        self.write(os.path.join(self.remote.state_dir, "tailscaled.state"))
        self.assertEqual(self.remote.set({"enabled": False})["state"], "off")
        self.assertFalse(self.tunnel.runs)
        self.assertTrue(os.path.exists(os.path.join(self.remote.state_dir, "tailscaled.state")))
        self.assertEqual(self.remote.set({"enabled": True})["state"], "on")

    def test_bad_params(self):
        for call, params in ((self.remote.set, {}), (self.remote.set, {"enabled": 1}),
                             (self.remote.set, {"enabled": True, "x": 1}), (self.remote.login, {"x": 1}),
                             (self.remote.forget, {"x": 1})):
            self.assertEqual(self.refused(call, params), "INVALID")
        self.assertEqual(self.tunnel.calls, [])


class Contract(unittest.TestCase):
    def setUp(self):
        with open(os.path.join(HERE, "..", "..", "src", "mowbite_api", "api.schema.json")) as f:
            self.schema = json.load(f)

    def fields(self, method):
        return set(self.schema["$defs"][f"{method}.result"]["properties"])

    def test_the_interface_has_what_is_shown(self):
        shown = {"available", "enabled", "port", *remote.Remote._blank("off")}
        self.assertEqual(self.fields("host.remote_get"), shown)
        self.assertEqual(self.fields("host.remote_login"), {*shown, "url"})
        self.assertIn("mowbite/host/remote", self.schema["x-topics"])
        url = self.schema["$defs"]["host.remote_login.result"]["properties"]["url"]["pattern"]
        self.assertTrue(re.search(url, PAGE) and re.search(url, remote.PAGES))
        self.assertFalse(re.search(url, "https://login.tailscale.com.example/a/1"))
        states = self.schema["$defs"]["host.remote_get.result"]["properties"]["state"]["enum"]
        self.assertEqual(set(states), {"off", "held", "connecting", *remote.STATES.values()})

    def test_every_reason_is_one_of_the_interface(self):
        with open(os.path.join(HERE, "..", "mowbite_host", "remote.py")) as f:
            source = f.read()
        used = set(re.findall(r'"([A-Z][A-Z_]{2,})"', source)) - {"GET", "REMOTE_ACCESS_ON", "REMOTE_ACCESS_EXPIRES"}
        states = {"NO_TUN", "NOT_IN_OS", "NO_BROKER", "NO_FIREWALL", "FAILED"}
        self.assertEqual(used, states | {"INVALID", "NO_INTERNET"})
        self.assertEqual(set(self.schema["x-reasons"]["REMOTE_ACCESS"]), states)
        self.assertLessEqual(used, set(self.schema["x-reasons"]["UPDATE_REFUSED"]))


if __name__ == "__main__":
    unittest.main()
