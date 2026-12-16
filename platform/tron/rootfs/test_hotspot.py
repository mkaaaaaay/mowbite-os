#!/usr/bin/env python3
"""files/usr/lib/mowbite/hotspot against stand-ins for nmcli, iw and ip: the access point is up only while the lease
of the host runs and its way out is there, the setup access point comes first, an overlapping network, a radar channel
and a failing access point hold it, forwarding follows the access point, the report is fresh and names no guest, and
the profile takes a name and a password without printing them.
  python3 -I platform/tron/rootfs/test_hotspot.py
"""
import os
import re
import signal
import stat
import subprocess
import tempfile
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
FILES = os.path.join(HERE, "files")
TOOL = os.path.join(FILES, "usr", "lib", "mowbite", "hotspot")
CONF = os.path.join(FILES, "usr", "lib", "mowbite", "hotspot.conf")
UP = "-w 8 connection up mowbite-hotspot ifname wlan1"
DOWN = "connection down mowbite-hotspot"
# Notes every call that changes something. Reads the state of wlan0 and the profile active on wlan1 from files; an
# access point coming up becomes the active profile and switches IPv4 forwarding on, as NetworkManager does with a
# shared profile. A loaded key file is read back the way NetworkManager reads it: a name of numbers and semicolons
# as bytes, backslash escapes in the password, blanks at the edge dropped.
NMCLI = r'''#!/usr/bin/env python3
import os, re, sys
d = os.path.dirname(os.path.abspath(__file__))
a = sys.argv[1:]
def read(name):
    try:
        return open(os.path.join(d, name)).read()
    except OSError:
        return ""
def write(name, text):
    with open(os.path.join(d, name), "w") as f:
        f.write(text)
def value(section, key):
    m = re.search(r"^\[%s\]$(.*?)(?=^\[|\Z)" % section, read("loaded"), re.M | re.S)
    m = m and re.search(r"^%s=(.*)$" % key, m.group(1), re.M)
    return m.group(1).strip() if m else ""
if a == ["-t", "-g", "GENERAL.STATE", "device", "show", "wlan0"]:
    print(read("state").strip()); sys.exit(0)
if a == ["-t", "-g", "GENERAL.CONNECTION", "device", "show", "wlan1"]:
    print(read("active").strip()); sys.exit(0)
if a[:4] == ["-s", "-e", "no", "-g"] and a[5:] == ["connection", "show", "mowbite-hotspot"]:
    if not read("loaded"):
        sys.exit(10)
    if a[4] == "802-11-wireless.ssid":
        raw = value("wifi", "ssid")
        if os.path.exists(os.path.join(d, "other_name")):
            print("other")
        elif re.fullmatch(r"[0-9; ]+", raw):
            print(bytes(int(n) for n in raw.split(";") if n.strip()).decode())
        else:
            print(raw)
    else:
        print(re.sub(r"\\(.)", lambda m: {"s": " ", "\\": "\\"}[m.group(1)], value("wifi-security", "psk")))
    sys.exit(0)
with open(os.path.join(d, "calls"), "a") as f:
    f.write(" ".join(a[:3] if a[:2] == ["connection", "load"] else a) + "\n")
if a[:2] == ["connection", "load"]:
    write("loaded", open(a[2]).read())
elif a[:2] == ["connection", "delete"]:
    write("loaded", "")
elif a[2:4] == ["connection", "up"]:
    if os.path.exists(os.path.join(d, "fail_up")):
        sys.exit(4)
    write("active", a[4] + "\n")
    if os.path.isfile(os.path.join(d, "net/ipv4/ip_forward")):
        write("net/ipv4/ip_forward", "1\n")
elif a[:2] == ["connection", "down"]:
    write("active", "")
'''
IW = """#!/bin/bash
dir=$(dirname "$0")
case "$*" in
    "dev wlan0 link") printf 'Connected to 00:00:00:00:00:00 (on wlan0)\\n\\tfreq: %s\\n' "$(cat "$dir/freq")" ;;
    "dev wlan1 station dump") cat "$dir/stations" 2>/dev/null ;;
    list) printf '\\t\\t\\t* %s\\n' "5240.0 MHz [48] (30.0 dBm)" "5260.0 MHz [52] (20 dBm) (no IR, radar detection)" ;;
esac
"""
IP = """#!/bin/bash
dir=$(dirname "$0")
if [ "$*" = "-4 -o addr show" ]; then cat "$dir/addrs"
elif [ "$1 $2 $3 $4 $5" = "-4 -o addr show dev" ]; then grep " $6 " "$dir/addrs"
fi
"""
ADDRS = """1: lo    inet 127.0.0.1/8 scope host lo
2: wlan0    inet 192.168.2.61/24 brd 192.168.2.255 scope global dynamic wlan0
"""
MODEM = "4: usb0    inet 192.168.225.26/24 brd 192.168.225.255 scope global usb0\n"
GUEST = "aa:bb:cc:dd:ee:01"


class Case(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        d = self.dir.name
        for name, text in (("nmcli", NMCLI), ("iw", IW), ("ip", IP)):
            self.put(name, text)
            os.chmod(os.path.join(d, name), 0o755)
        self.run_dir = os.path.join(d, "run")
        self.nm = os.path.join(d, "nm")
        self.net = os.path.join(d, "net")
        self.trial = os.path.join(d, "probezeit")
        os.makedirs(self.run_dir)
        os.makedirs(self.nm)
        os.makedirs(os.path.join(self.net, "ipv4"))
        os.makedirs(os.path.join(self.net, "ipv6", "conf", "all"))
        self.put("net/ipv4/ip_forward", "0\n")
        self.put("net/ipv6/conf/all/forwarding", "0\n")
        self.put("state", "100 (connected)\n")
        self.put("freq", "5240.0\n")
        self.put("addrs", ADDRS)
        self.put("nm/mowbite-hotspot.nmconnection", "")
        self.clock(1000)
        self.env = dict(os.environ, PATH=f"{d}:/usr/bin:/bin", HOTSPOT_CONF=CONF, HOTSPOT_RUN=self.run_dir,
                        HOTSPOT_NM_DIR=self.nm, HOTSPOT_SYS_NET=self.net, HOTSPOT_UPTIME=os.path.join(d, "uptime"),
                        HOTSPOT_TRIAL=self.trial, HOTSPOT_POLL_S="1", HOTSPOT_RETRY_S="3", HOTSPOT_IDLE_S="30")

    def tearDown(self):
        self.dir.cleanup()

    def put(self, name, text):
        with open(os.path.join(self.dir.name, name), "w") as f:
            f.write(text)

    def get(self, name):
        try:
            with open(os.path.join(self.dir.name, name)) as f:
                return f.read()
        except FileNotFoundError:
            return ""

    def clock(self, seconds):
        self.put("uptime.new", f"{seconds}.25 1.00\n")
        os.replace(os.path.join(self.dir.name, "uptime.new"), os.path.join(self.dir.name, "uptime"))

    def lease(self, end, way="wlan0"):
        self.put("run/hotspot.lease.new", f"{end} {way}\n")
        os.replace(os.path.join(self.run_dir, "hotspot.lease.new"), os.path.join(self.run_dir, "hotspot.lease"))

    def calls(self):
        return self.get("calls").splitlines()

    def report(self):
        return dict(line.split("=", 1) for line in self.get("run/hotspot.state").splitlines())

    def forward(self):
        return self.get("net/ipv4/ip_forward").strip()

    def start(self, **env):
        p = subprocess.Popen([TOOL, "run"], env=dict(self.env, **env), stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, text=True)
        self.addCleanup(self.end, p)
        return p

    def end(self, p):
        p.kill()
        p.wait()
        p.stdout.close()

    def wait(self, what, seconds=10):
        deadline = time.time() + seconds
        while time.time() < deadline:
            if what():
                return
            time.sleep(0.1)
        self.fail(f"not within {seconds} s; report {self.report()}, calls {self.calls()}")

    def wait_report(self, state, reason=""):
        self.wait(lambda: (self.report().get("state"), self.report().get("reason")) == (state, reason))

    def up(self, **env):
        self.lease(1030)
        p = self.start(**env)
        self.wait_report("up")
        return p


class TestLease(Case):
    def test_without_a_lease_nothing_is_touched_and_the_unit_ends(self):
        p = self.start(HOTSPOT_IDLE_S="2")
        self.assertEqual(p.wait(timeout=10), 0)
        self.assertEqual(self.calls(), [])
        self.assertEqual(self.report()["state"], "down")
        self.assertEqual(self.forward(), "0")

    def test_up_with_the_lease_and_down_within_a_poll_when_it_is_gone(self):
        self.put("stations", f"Station {GUEST} (on wlan1)\n\tinactive time:\t10 ms\n"
                             "Station aa:bb:cc:dd:ee:02 (on wlan1)\n")
        p = self.up()
        self.assertEqual(self.calls(), ["device set wlan1 managed yes", UP])
        self.assertEqual(self.forward(), "1")
        self.wait(lambda: self.report().get("devices") == "2")
        os.remove(os.path.join(self.run_dir, "hotspot.lease"))
        self.wait_report("down")
        self.assertEqual(self.calls()[2:], [DOWN, "device set wlan1 managed no"])
        self.assertEqual(self.forward(), "0")
        self.assertEqual(self.report()["devices"], "0")
        p.terminate()
        out, _ = p.communicate(timeout=10)
        # Nothing of a guest in the journal or the report.
        self.assertNotIn("aa:bb", out + self.get("run/hotspot.state"))

    def test_a_lease_ends_by_the_boot_clock(self):
        self.up()
        self.clock(1029)
        time.sleep(2.5)
        self.assertEqual(self.report()["state"], "up")
        self.clock(1030)
        self.wait_report("down")
        self.assertEqual(self.forward(), "0")
        # Renewed: up again.
        self.lease(1060)
        self.wait_report("up")

    def test_an_end_far_away_or_a_broken_line_is_no_lease(self):
        p = self.start()
        for line in (f"{int(time.time()) + 30} wlan0\n", "1030\n", "1030 wlan0 more\n", "1030 wlan1\n", "x wlan0\n",
                     "1030 ../x\n", ""):
            self.put("run/hotspot.lease", line)
            time.sleep(1.5)
            self.assertEqual(self.report()["state"], "down", line)
        self.assertEqual(self.calls(), [])
        self.assertIsNone(p.poll())

    def test_the_report_is_written_new_every_poll(self):
        self.up()
        since = self.report()["since"]
        self.assertEqual(since, "1000")
        self.clock(1007)
        self.wait(lambda: self.report().get("at") == "1007")
        self.assertEqual(self.report()["since"], since)
        self.assertEqual(sorted(self.report()), ["at", "devices", "reason", "since", "state"])

    def test_a_stop_takes_it_down(self):
        p = self.up()
        p.send_signal(signal.SIGTERM)
        self.assertEqual(p.wait(timeout=10), 0)
        self.assertEqual(self.calls()[2:], [DOWN, "device set wlan1 managed no"])
        self.assertEqual(self.forward(), "0")
        self.assertEqual(self.report()["state"], "down")

    def test_down_after_a_killed_unit(self):
        p = self.up()
        p.kill()
        p.wait()
        self.assertEqual(self.forward(), "1")
        r = subprocess.run([TOOL, "down"], env=self.env, capture_output=True, text=True, timeout=20)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertEqual(self.calls()[2:], [DOWN, "device set wlan1 managed no"])
        self.assertEqual(self.forward(), "0")
        self.assertEqual(self.report()["state"], "down")


class TestHeld(Case):
    def test_no_way_out(self):
        self.put("state", "30 (disconnected)\n")
        self.lease(1030)
        self.start()
        self.wait_report("held", "NO_UPLINK")
        self.assertEqual(self.calls(), [])
        self.put("state", "100 (connected)\n")
        self.wait_report("up")
        # The home WLAN goes: the access point with it.
        self.put("state", "30 (disconnected)\n")
        self.wait_report("held", "NO_UPLINK")
        self.assertEqual(self.calls()[2:], [DOWN, "device set wlan1 managed no"])
        self.assertEqual(self.forward(), "0")

    def test_the_way_of_the_modem_needs_its_address(self):
        self.put("state", "30 (disconnected)\n")
        self.lease(1030, "usb0")
        self.start()
        self.wait_report("held", "NO_UPLINK")
        self.put("addrs", ADDRS + MODEM)
        self.wait_report("up")

    def test_the_setup_access_point_comes_first(self):
        self.put("run/setup-ap.until", f"{int(time.time()) + 60}\n")
        self.lease(1030)
        self.start()
        self.wait_report("held", "SETUP_AP")
        self.assertEqual(self.calls(), [])
        # A deadline that passed counts as none.
        self.put("run/setup-ap.until", f"{int(time.time()) - 1}\n")
        self.wait_report("up")

    def test_in_the_trial_period_without_the_home_wlan_the_setup_access_point_comes_first(self):
        open(self.trial, "w").close()
        self.put("state", "30 (disconnected)\n")
        self.put("addrs", ADDRS + MODEM)
        self.lease(1030, "usb0")
        self.start()
        self.wait_report("held", "SETUP_AP")
        self.assertEqual(self.calls(), [])
        os.remove(self.trial)
        self.wait_report("up")

    def test_the_setup_access_point_takes_the_interface_over(self):
        self.up()
        self.put("active", "mowbite-setup\n")
        self.wait_report("held", "SETUP_AP")
        # Its profile and its interface are left alone.
        self.assertEqual(self.calls(), ["device set wlan1 managed yes", UP])
        self.assertEqual(self.forward(), "0")
        self.put("active", "")
        self.wait_report("up")

    def test_an_overlapping_network_holds_it(self):
        for other in ("10.88.7.20/24", "10.88.0.1/16", "10.88.7.129/25"):
            with self.subTest(other=other):
                self.put("addrs", ADDRS + f"4: usb0    inet {other} scope global usb0\n")
                self.lease(1030)
                p = self.start()
                self.wait_report("held", "ADDRESS_CLASH")
                self.end(p)
                os.remove(os.path.join(self.run_dir, "hotspot.state"))
        self.assertEqual(self.calls(), [])
        self.put("addrs", ADDRS + "4: usb0    inet 10.88.8.1/24 scope global usb0\n")
        self.start()
        self.wait_report("up")

    def test_a_radar_channel_of_the_home_wlan_holds_it(self):
        self.put("freq", "5260.0\n")
        self.lease(1030)
        self.start()
        self.wait_report("held", "RADAR_CHANNEL")
        self.assertEqual(self.calls(), [])
        self.put("freq", "5240.0\n")
        self.wait_report("up")
        self.put("freq", "5260.0\n")
        self.wait_report("held", "RADAR_CHANNEL")
        self.assertEqual(self.forward(), "0")

    def test_the_channel_does_not_count_on_the_way_of_the_modem(self):
        self.put("freq", "5260.0\n")
        self.put("addrs", ADDRS + MODEM)
        self.lease(1030, "usb0")
        self.start()
        self.wait_report("up")

    def test_a_failing_access_point_is_tried_again_later(self):
        self.put("fail_up", "")
        self.lease(1030)
        self.start()
        self.wait_report("held", "AP_FAILED")
        self.assertEqual(self.calls(), ["device set wlan1 managed yes", UP, "device set wlan1 managed no"])
        self.assertEqual(self.forward(), "0")
        os.remove(os.path.join(self.dir.name, "fail_up"))
        time.sleep(1.5)
        self.assertEqual(len(self.calls()), 3)
        self.clock(1003)
        self.wait_report("up")

    def test_without_a_profile_no_access_point(self):
        os.remove(os.path.join(self.nm, "mowbite-hotspot.nmconnection"))
        self.lease(1030)
        self.start()
        self.wait_report("held", "AP_FAILED")
        self.assertEqual(self.calls(), [])

    def test_an_access_point_that_went_comes_back(self):
        self.up()
        self.put("active", "")
        self.wait(lambda: self.calls().count(UP) == 2)
        self.wait_report("up")
        self.assertEqual(self.forward(), "1")

    def test_forwarding_follows_the_access_point(self):
        self.put("net/ipv6/conf/all/forwarding", "1\n")
        self.up()
        self.assertEqual(self.get("net/ipv6/conf/all/forwarding").strip(), "0")
        # Switched off under it: on again at the next poll.
        self.put("net/ipv4/ip_forward", "0\n")
        self.wait(lambda: self.forward() == "1")
        self.assertEqual(self.report()["state"], "up")

    def test_forwarding_that_cannot_be_switched_takes_it_down(self):
        os.remove(os.path.join(self.net, "ipv4", "ip_forward"))
        self.lease(1030)
        p = self.start()
        self.wait_report("held", "AP_FAILED")
        self.assertEqual(self.calls(), ["device set wlan1 managed yes", UP, DOWN, "device set wlan1 managed no"])
        p.terminate()
        out, _ = p.communicate(timeout=10)
        self.assertIn("hotspot: no ", out)

    def test_forwarding_that_does_not_take_the_value_takes_it_down(self):
        os.remove(os.path.join(self.net, "ipv4", "ip_forward"))
        os.mkdir(os.path.join(self.net, "ipv4", "ip_forward"))
        self.lease(1030)
        p = self.start()
        self.wait_report("held", "AP_FAILED")
        self.assertEqual(self.calls(), ["device set wlan1 managed yes", UP, DOWN, "device set wlan1 managed no"])
        p.terminate()
        out, _ = p.communicate(timeout=10)
        self.assertIn("hotspot: forwarding is not 1", out)


class TestProfile(Case):
    def setUp(self):
        super().setUp()
        self.file = os.path.join(self.nm, "mowbite-hotspot.nmconnection")
        os.remove(self.file)

    def tool(self, command, text=""):
        return subprocess.run([TOOL, command], env=self.env, input=text, capture_output=True, text=True, timeout=20)

    def test_name_and_password_go_into_the_profile_unprinted(self):
        for name, password in (("Garten", "apfelbaum-2026"), ("123", r"a \b; c#d=e  "), ("4;5", " zwoelf zeichen"),
                               ("a b", "x" * 63)):
            with self.subTest(name=name):
                r = self.tool("profile", f"{name}\n{password}\n")
                self.assertEqual((r.returncode, r.stdout, r.stderr), (0, "", ""))
                self.assertEqual(stat.S_IMODE(os.stat(self.file).st_mode), 0o600)
                self.assertEqual(self.calls()[-1], f"connection load {self.file}")
                r = self.tool("password")
                self.assertEqual((r.returncode, r.stdout), (0, password + "\n"))
        text = self.get("nm/mowbite-hotspot.nmconnection")
        for line in ("id=mowbite-hotspot", "interface-name=wlan1", "autoconnect=false", "mode=ap", "ap-isolation=1",
                     "key-mgmt=wpa-psk", "method=shared", "address1=10.88.7.1/24", "method=disabled"):
            self.assertIn(line + "\n", text)
        # The chip puts the access point on the channel of the home WLAN: the profile names none.
        self.assertNotRegex(text, r"(?m)^(band|channel)=")

    def test_refused_without_a_trace(self):
        secret = "geheim-geheim-1"
        for text in (f"\n{secret}\n", f" rand\n{secret}\n", f"rand \n{secret}\n", f"{'n' * 33}\n{secret}\n",
                     f"Gärten\n{secret}\n", f"name\r\n{secret}\n", "name\nzu-kurz-11\n", f"name\n{'p' * 64}\n",
                     "name\npasswört-zwölf\n", f"name\n{secret}\nmehr\n", f"name\n{secret}\r\n", "name\n", ""):
            with self.subTest(text=text):
                r = self.tool("profile", text)
                self.assertEqual(r.returncode, 1)
                self.assertEqual(r.stdout, "")
                self.assertEqual(len(r.stderr.splitlines()), 1)
                self.assertNotIn(secret, r.stderr)
                self.assertFalse(os.path.exists(self.file))
        self.assertEqual(self.calls(), [])
        self.assertEqual(self.tool("password").returncode, 1)

    def test_a_profile_networkmanager_reads_differently_is_removed(self):
        self.put("other_name", "")
        r = self.tool("profile", "Garten\napfelbaum-2026\n")
        self.assertEqual(r.returncode, 1)
        self.assertNotIn("apfelbaum", r.stdout + r.stderr)
        self.assertFalse(os.path.exists(self.file))
        self.assertEqual(self.calls()[-1], "connection delete mowbite-hotspot")

    def test_a_new_profile_brings_a_running_access_point_back_with_it(self):
        self.assertEqual(self.tool("profile", "Garten\napfelbaum-2026\n").returncode, 0)
        self.up()
        self.assertEqual(self.tool("profile", "Garten\nbirnbaum-2026-neu\n").returncode, 0)
        self.wait(lambda: self.calls().count(UP) == 2)
        self.wait_report("up")
        self.assertEqual(self.tool("password").stdout, "birnbaum-2026-neu\n")


class TestFiles(unittest.TestCase):
    def conf(self):
        with open(CONF) as f:
            return dict(line.strip().split("=", 1) for line in f if line.strip() and not line.startswith("#"))

    def test_the_platform_file_names_what_the_host_needs(self):
        conf = self.conf()
        self.assertEqual(sorted(conf), ["iface", "max_devices", "net", "tool", "unit", "uplink_wifi"])
        self.assertTrue(os.access(os.path.join(FILES, conf["tool"].lstrip("/")), os.X_OK))
        self.assertRegex(conf["net"], r"^\d+\.\d+\.\d+\.0/24$")
        with open(os.path.join(FILES, "etc", "NetworkManager", "dnsmasq-shared.d", "mowbite.conf")) as f:
            self.assertIn(f"dhcp-lease-max={conf['max_devices']}\n", f.read())

    def test_the_unit_runs_the_tool_and_only_the_host_starts_it(self):
        conf = self.conf()
        with open(os.path.join(FILES, "etc", "systemd", "system", conf["unit"])) as f:
            unit = f.read()
        self.assertIn(f"ExecStart={conf['tool']} run\n", unit)
        self.assertIn(f"ExecStopPost={conf['tool']} down\n", unit)
        self.assertNotIn("[Install]", unit)
        wants = os.path.join(FILES, "etc", "systemd", "system", "multi-user.target.wants", conf["unit"])
        self.assertFalse(os.path.lexists(wants))


if __name__ == "__main__":
    unittest.main()
