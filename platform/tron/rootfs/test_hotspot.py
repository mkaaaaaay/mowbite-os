#!/usr/bin/env python3
"""files/usr/lib/mowbite/hotspot against stand-ins for nmcli, iw, ip and systemctl: the repeater is up only while the
lease of the host runs over the home WLAN, the setup access point comes first, a key it cannot repeat, a radar channel
and a failing access point or helper hold it, the switches follow it and are read back, the band of the home WLAN is
bound for a radar channel and given back, and name and key of the home WLAN go only into the profile.
  python3 -I platform/tron/rootfs/test_hotspot.py
"""
import contextlib
import json
import os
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
SYSTEMD = os.path.join(FILES, "etc", "systemd", "system")
UUID = "0f1e2d3c-4b5a-6978-8796-a5b4c3d2e1f0"
UP = "-w 8 connection up mowbite-hotspot ifname wlan1"
DOWN = "connection down mowbite-hotspot"
START = "start mowbite-repeater.service"
STOP = "stop mowbite-repeater.service"
SSID = "Garten 7"
PSK = "apfel baum\\2026"
# Notes every call that changes something. The home WLAN (profile UUID) is in files home_*; the access point coming up
# becomes the active profile of wlan1. A loaded key file is read back the way NetworkManager reads it: a name of
# numbers and semicolons as bytes, backslash escapes in the password. Connecting the home WLAN moves it to 2.4 GHz
# when it is bound there and seen there (file seen24), or loses it (file no_return). A number in file busy fails that
# many reads, a counter in file flaky fails every other read, a number in file empty_psk hands out that many empty
# passwords of the home WLAN. A number in file late keeps wlan1 unavailable for that many reads.
NMCLI = r'''#!/usr/bin/env python3
import os, re, sys
d = os.path.dirname(os.path.abspath(__file__))
a = sys.argv[1:]
UUID = "%s"
def read(name):
    try:
        return open(os.path.join(d, name)).read()
    except OSError:
        return ""
def write(name, text):
    with open(os.path.join(d, name), "w") as f:
        f.write(text)
def value(section, key):
    m = re.search(r"^\[%%s\]$(.*?)(?=^\[|\Z)" %% section, read("loaded"), re.M | re.S)
    m = m and re.search(r"^%%s=(.*)$" %% key, m.group(1), re.M)
    return m.group(1) if m else ""
home = {"802-11-wireless.ssid": "home_ssid", "802-11-wireless-security.psk": "home_psk",
        "802-11-wireless-security.key-mgmt": "home_mgmt", "802-11-wireless.band": "home_band",
        "802-11-wireless.hidden": "home_hidden"}
busy = read("busy").strip()
if busy and int(busy) > 0 and "show" in a:
    write("busy", str(int(busy) - 1)); sys.exit(8)
flaky = read("flaky").strip()
if flaky and "show" in a:
    write("flaky", str(int(flaky) + 1))
    if int(flaky) %% 2 == 0:
        sys.exit(8)
if a[:2] == ["-t", "-g"] and a[3:] == ["device", "show", "wlan0"]:
    uplink = {"GENERAL.STATE": read("state").strip(),
              "GENERAL.CON-UUID": UUID if read("state").startswith("100") else ""}
    print("\n".join(uplink[f] for f in a[2].split(","))); sys.exit(0)
if a == ["-t", "-g", "GENERAL.CONNECTION", "device", "show", "wlan1"]:
    print(read("active").strip()); sys.exit(0)
if a == ["-t", "-g", "GENERAL.STATE", "device", "show", "wlan1"]:
    late = int(read("late").strip() or 0)
    write("late", str(max(late - 1, 0)))
    print("20 (unavailable)" if late else "30 (disconnected)"); sys.exit(0)
if a[:4] == ["-s", "-e", "no", "-g"] and a[5:] == ["connection", "show", "uuid", UUID]:
    empty = read("empty_psk").strip()
    blank = "802-11-wireless-security.psk" in a[4].split(",") and empty and int(empty) > 0
    if blank:
        write("empty_psk", str(int(empty) - 1))
    print("\n".join("" if blank and f.endswith(".psk") else read(home[f]).rstrip("\n") for f in a[4].split(",")))
    sys.exit(0)
if a[:4] == ["-s", "-e", "no", "-g"] and a[5:] == ["connection", "show", "mowbite-hotspot"]:
    if not read("loaded"):
        sys.exit(10)
    if a[4] == "802-11-wireless.ssid":
        raw = value("wifi", "ssid")
        print(bytes(int(n) for n in raw.split(";") if n.strip()).decode() if re.fullmatch(r"[0-9;]+", raw) else raw)
    else:
        print(re.sub(r"\\(.)", lambda m: {"s": " ", "\\": "\\"}[m.group(1)], value("wifi-security", "psk")))
    sys.exit(0)
if a == ["-t", "-f", "SSID,FREQ", "device", "wifi", "list", "ifname", "wlan0"]:
    print(read("scan"), end=""); sys.exit(0)
with open(os.path.join(d, "calls"), "a") as f:
    f.write(" ".join(a[:3] if a[:2] == ["connection", "load"] else a) + "\n")
if a[:2] == ["connection", "load"]:
    write("loaded", open(a[2]).read())
elif a[:2] == ["connection", "delete"]:
    write("loaded", "")
elif a[:3] == ["connection", "modify", "uuid"]:
    write("home_band", a[5] + "\n")
elif a[2:5] == ["connection", "up", "uuid"]:
    if os.path.exists(os.path.join(d, "no_return")):
        write("state", "30 (disconnected)\n")
    elif read("home_band").strip() == "bg" and os.path.exists(os.path.join(d, "seen24")):
        write("freq", "2437.0\n"); write("chan", "6\n")
elif a[2:4] == ["connection", "up"]:
    if os.path.exists(os.path.join(d, "fail_up")) or int(read("late").strip() or 0):
        sys.exit(4)
    write("active", a[4] + "\n")
elif a[:2] == ["connection", "down"]:
    write("active", "")
''' % UUID
IW = """#!/bin/bash
dir=$(dirname "$0")
case "$*" in
    "dev wlan0 link") printf 'Connected to %s (on wlan0)\\n\\tfreq: %s\\n' "$(cat "$dir/bssid")" "$(cat "$dir/freq")" ;;
    "dev wlan0 info") printf '\\tchannel %s (%s MHz), width: 80 MHz\\n' "$(cat "$dir/chan")" "$(cat "$dir/freq")" ;;
    list) printf '\\t\\t\\t* %s\\n' "2437.0 MHz [6] (20.0 dBm)" "5240.0 MHz [48] (30.0 dBm)" \\
        "5260.0 MHz [52] (20 dBm) (no IR, radar detection)" ;;
esac
"""
IP = """#!/bin/bash
dir=$(dirname "$0")
case "$*" in
    "-4 route show dev wlan1") cat "$dir/routes" 2>/dev/null ;;
    "-4 neigh show nud permanent dev wlan1") cat "$dir/neigh" 2>/dev/null ;;
    "-4 neigh show proxy dev wlan0") cat "$dir/proxy" 2>/dev/null ;;
    *) echo "ip $*" >> "$dir/calls" ;;
esac
"""
# The helper unit: started and stopped by the tool, active while the file helper says so.
SYSTEMCTL = """#!/bin/bash
dir=$(dirname "$0")
case "$*" in
    "start mowbite-repeater.service")
        echo "$*" >> "$dir/calls"
        [ -e "$dir/helper_fail" ] && exit 1
        echo active > "$dir/helper" ;;
    "stop mowbite-repeater.service") echo "$*" >> "$dir/calls"; rm -f "$dir/helper" ;;
    "-q is-active mowbite-repeater.service") [ -e "$dir/helper" ] ;;
    "show -p ExecMainStatus --value mowbite-repeater.service") cat "$dir/helper_code" 2>/dev/null || echo 0 ;;
    *) exit 1 ;;
esac
"""
# Switches of the kernel the tool sets (relative to net/) and their values before.
SWITCHES = {"ipv4/ip_forward": "0", "ipv6/conf/all/forwarding": "0", "ipv4/conf/all/proxy_arp": "0",
            "ipv4/conf/wlan0/proxy_arp": "0", "ipv4/conf/wlan1/proxy_arp": "0", "ipv4/conf/wlan1/proxy_arp_pvlan": "0",
            "ipv4/neigh/wlan0/proxy_delay": "80"}
SWITCHES_UP = {"ipv4/ip_forward": "1", "ipv6/conf/all/forwarding": "0", "ipv4/conf/all/proxy_arp": "0",
               "ipv4/conf/wlan0/proxy_arp": "0", "ipv4/conf/wlan1/proxy_arp": "1",
               "ipv4/conf/wlan1/proxy_arp_pvlan": "1", "ipv4/neigh/wlan0/proxy_delay": "0"}
AP_MAC = "02:00:00:00:00:01"


class Case(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        # A cleanup, not tearDown: those of start() come first and end what still writes there.
        self.addCleanup(self.dir.cleanup)
        d = self.dir.name
        for name, text in (("nmcli", NMCLI), ("iw", IW), ("ip", IP), ("systemctl", SYSTEMCTL)):
            self.put(name, text)
            os.chmod(os.path.join(d, name), 0o755)
        self.run_dir = os.path.join(d, "run")
        self.nm = os.path.join(d, "nm")
        self.net = os.path.join(d, "net")
        self.trial = os.path.join(d, "probezeit")
        self.band_file = os.path.join(d, "var", "hotspot-band")
        self.file = os.path.join(self.nm, "mowbite-hotspot.nmconnection")
        os.makedirs(self.run_dir)
        os.makedirs(os.path.join(d, "class", "wlan1"))
        for path, v in SWITCHES.items():
            os.makedirs(os.path.join(self.net, os.path.dirname(path)), exist_ok=True)
            self.put("net/" + path, v + "\n")
        self.put("class/wlan1/address", AP_MAC + "\n")
        self.put("state", "100 (connected)\n")
        self.put("bssid", "00:00:00:00:00:aa")
        self.put("freq", "5240.0\n")
        self.put("chan", "48\n")
        self.put("home_ssid", SSID + "\n")
        self.put("home_psk", PSK + "\n")
        self.put("home_mgmt", "wpa-psk\n")
        self.put("home_band", "\n")
        self.put("home_hidden", "no\n")
        self.clock(1000)
        self.env = dict(os.environ, PATH=f"{d}:/usr/bin:/bin", HOTSPOT_CONF=CONF, HOTSPOT_RUN=self.run_dir,
                        HOTSPOT_NM_DIR=self.nm, HOTSPOT_SYS_NET=self.net, HOTSPOT_UPTIME=os.path.join(d, "uptime"),
                        HOTSPOT_SYS_CLASS_NET=os.path.join(d, "class"), HOTSPOT_TRIAL=self.trial,
                        HOTSPOT_BAND_FILE=self.band_file, HOTSPOT_HELPER_STATE=os.path.join(d, "helper.json"),
                        HOTSPOT_POLL_S="1", HOTSPOT_RETRY_S="3", HOTSPOT_IDLE_S="30", HOTSPOT_BAND_WAIT_S="10")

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

    def changes(self):
        """The calls after the cleanup at the start of the unit."""
        calls = self.calls()
        return calls[calls.index("device set wlan1 managed no") + 1:] if "device set wlan1 managed no" in calls \
            else calls

    def report(self):
        return dict(line.split("=", 1) for line in self.get("run/hotspot.state").splitlines())

    def switches(self):
        return {path: self.get("net/" + path).strip() for path in SWITCHES}

    def start(self, **env):
        # Whatever the tool calls inherits the pipe: it reads as ended once the last of them is gone.
        alive, held = os.pipe()
        p = subprocess.Popen([TOOL, "run"], env=dict(self.env, **env), stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, text=True, pass_fds=(held,), start_new_session=True)
        os.close(held)
        p.alive = open(alive)
        self.addCleanup(self.end, p)
        return p

    def end(self, p):
        if p.alive.closed:
            return
        with contextlib.suppress(ProcessLookupError):
            os.killpg(p.pid, signal.SIGKILL)
        p.wait()
        p.alive.read()
        p.alive.close()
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

    def assert_closed(self):
        self.assertEqual(self.switches(), SWITCHES)
        self.assertFalse(os.path.exists(self.file))
        self.assertEqual(self.get("loaded"), "")
        self.assertEqual(self.get("helper"), "")


class TestLease(Case):
    def test_without_a_lease_nothing_opens_and_the_unit_ends(self):
        p = self.start(HOTSPOT_IDLE_S="2")
        self.assertEqual(p.wait(timeout=10), 0)
        self.assertNotIn(UP, self.calls())
        self.assertNotIn(START, self.calls())
        self.assertEqual(self.report()["state"], "down")
        self.assert_closed()

    def test_up_with_the_lease_and_down_within_a_poll_when_it_is_gone(self):
        p = self.up()
        self.assertEqual(self.changes(), ["connection load " + self.file, "device set wlan1 managed yes", UP, START])
        self.assertEqual(self.switches(), SWITCHES_UP)
        self.put("helper.json", json.dumps({"devices": 2}))
        self.wait(lambda: self.report().get("devices") == "2")
        os.remove(os.path.join(self.run_dir, "hotspot.lease"))
        self.wait_report("down")
        self.assertEqual(self.changes()[4:7], [STOP, DOWN, "connection delete mowbite-hotspot"])
        self.assert_closed()
        self.assertEqual(self.report()["devices"], "0")
        p.terminate()
        out, _ = p.communicate(timeout=10)
        # Name and key of the home WLAN nowhere but in the profile.
        for secret in (SSID, "apfel", "Garten"):
            self.assertNotIn(secret, out + self.get("run/hotspot.state") + self.get("calls"))

    def test_the_profile_repeats_the_home_wlan_on_its_channel(self):
        self.up()
        text = self.get("loaded")
        self.assertEqual(stat.S_IMODE(os.stat(self.file).st_mode), 0o600)
        name = ";".join(str(b) for b in SSID.encode()) + ";"
        for line in ("id=mowbite-hotspot", "interface-name=wlan1", "autoconnect=false", "mode=ap", f"ssid={name}",
                     "hidden=false", "band=a", "channel=48", "ap-isolation=1", "key-mgmt=wpa-psk",
                     "psk=apfel\\sbaum\\\\2026"):
            self.assertIn(line + "\n", text)
        self.assertEqual(text.count("method=disabled\n"), 2)
        self.assertNotIn("address1", text)

    def test_names_and_keys_of_all_kinds_come_through(self):
        for ssid, psk in (("123", "a;b#c=d  e "), ("Gärten:\\x", " " * 3 + "x" * 5), ("a b", "x" * 63),
                          ("h", "0123456789abcdef" * 4)):
            with self.subTest(ssid=ssid):
                self.put("home_ssid", ssid + "\n")
                self.put("home_psk", psk + "\n")
                p = self.up()
                self.end(p)
                os.remove(os.path.join(self.run_dir, "hotspot.state"))
                self.put("active", "")

    def test_a_hidden_home_wlan_stays_hidden(self):
        self.put("home_hidden", "yes\n")
        self.up()
        self.assertIn("hidden=true\n", self.get("loaded"))

    def test_a_lease_ends_by_the_boot_clock(self):
        self.up()
        self.clock(1029)
        time.sleep(2.5)
        self.assertEqual(self.report()["state"], "up")
        self.clock(1030)
        self.wait_report("down")
        self.assert_closed()
        self.lease(1060)
        self.wait_report("up")

    def test_an_end_far_away_or_a_broken_line_is_no_lease(self):
        p = self.start()
        for line in (f"{int(time.time()) + 30} wlan0\n", "1030\n", "1030 wlan0 more\n", "1030 wlan1\n", "x wlan0\n",
                     "1030 ../x\n", ""):
            self.put("run/hotspot.lease", line)
            time.sleep(1.5)
            self.assertEqual(self.report()["state"], "down", line)
        self.assertNotIn(UP, self.calls())
        self.assertIsNone(p.poll())

    def test_the_way_of_the_modem_is_never_taken(self):
        self.lease(1030, "usb0")
        self.start()
        self.wait_report("held", "NO_UPLINK")
        time.sleep(1.5)
        self.assertNotIn(UP, self.calls())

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
        self.assert_closed()
        self.assertEqual(self.report()["state"], "down")

    def test_down_after_a_killed_unit_removes_the_entries_of_the_helper(self):
        p = self.up()
        p.kill()
        p.wait()
        self.put("routes", "192.168.2.50 scope link\n10.42.0.0/24 proto kernel scope link src 10.42.0.1\n")
        self.put("neigh", "192.168.2.50 lladdr aa:bb:cc:dd:ee:01 PERMANENT\n")
        self.put("proxy", "192.168.2.50 proxy\n192.168.2.51 proxy\n")
        r = subprocess.run([TOOL, "down"], env=self.env, capture_output=True, text=True, timeout=20)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        calls = self.calls()
        for call in ("ip -4 route del 192.168.2.50/32 dev wlan1", "ip -4 neigh del 192.168.2.50 dev wlan1",
                     "ip -4 neigh del proxy 192.168.2.50 dev wlan0", "ip -4 neigh del proxy 192.168.2.51 dev wlan0"):
            self.assertIn(call, calls)
        # The network of the setup access point stays.
        self.assertFalse([c for c in calls if "10.42" in c])
        self.assert_closed()
        self.assertEqual(self.report()["state"], "down")

    def test_a_profile_left_by_a_crash_is_gone_at_the_start(self):
        os.makedirs(self.nm)
        self.put("nm/mowbite-hotspot.nmconnection", "[wifi-security]\npsk=old\n")
        self.start(HOTSPOT_IDLE_S="2").wait(timeout=10)
        self.assertFalse(os.path.exists(self.file))
        self.assertIn("connection delete mowbite-hotspot", self.calls())


class TestHeld(Case):
    def test_no_home_wlan(self):
        self.put("state", "30 (disconnected)\n")
        self.lease(1030)
        self.start()
        self.wait_report("held", "NO_UPLINK")
        self.assertNotIn(UP, self.calls())
        self.put("state", "100 (connected)\n")
        self.wait_report("up")
        self.put("state", "30 (disconnected)\n")
        self.wait_report("held", "NO_UPLINK")
        self.assert_closed()

    def test_the_setup_access_point_comes_first(self):
        self.put("run/setup-ap.until", f"{int(time.time()) + 60}\n")
        self.lease(1030)
        self.start()
        self.wait_report("held", "SETUP_AP")
        self.assertNotIn(UP, self.calls())
        self.put("run/setup-ap.until", f"{int(time.time()) - 1}\n")
        self.wait_report("up")

    def test_in_the_trial_period_without_the_home_wlan_the_setup_access_point_comes_first(self):
        open(self.trial, "w").close()
        self.put("state", "30 (disconnected)\n")
        self.lease(1030)
        self.start()
        self.wait_report("held", "SETUP_AP")
        os.remove(self.trial)
        self.wait_report("held", "NO_UPLINK")

    def test_the_setup_access_point_takes_the_interface_over(self):
        self.up()
        self.put("active", "mowbite-setup\n")
        self.wait_report("held", "SETUP_AP")
        # Its interface is left managed.
        self.assertNotIn("device set wlan1 managed no", self.changes())
        self.assertEqual(self.switches(), SWITCHES)
        self.put("active", "")
        self.wait_report("up")

    def test_a_key_the_access_point_cannot_repeat(self):
        for mgmt, psk in (("sae", PSK), ("", ""), ("wpa-eap", ""), ("wpa-psk", ""), ("wpa-psk", "kurz"),
                          ("wpa-psk", "x" * 64)):
            with self.subTest(mgmt=mgmt, psk=psk):
                self.put("home_mgmt", mgmt + "\n")
                self.put("home_psk", psk + "\n")
                self.lease(1030)
                p = self.start()
                self.wait_report("held", "KEY_UNSUPPORTED")
                self.end(p)
                os.remove(os.path.join(self.run_dir, "hotspot.state"))
        self.assertNotIn(UP, self.calls())

    def test_the_refused_key_is_named_once_without_the_key(self):
        self.put("home_psk", "kurz\n")
        self.lease(1030)
        p = self.start()
        self.wait_report("held", "KEY_UNSUPPORTED")
        time.sleep(2.5)
        p.kill()
        out = p.communicate()[0]
        self.assertEqual(out.count("home WLAN key not 8-63 printable or 64 hex"), 1)
        self.assertNotIn("kurz", out)

    def test_a_failing_access_point_is_tried_again_later(self):
        self.put("fail_up", "")
        self.lease(1030)
        self.start()
        self.wait_report("held", "AP_FAILED")
        self.assert_closed()
        os.remove(os.path.join(self.dir.name, "fail_up"))
        time.sleep(1.5)
        self.assertEqual(self.calls().count(UP), 1)
        self.clock(1003)
        self.wait_report("up")

    def test_it_opens_once_the_interface_is_offered(self):
        self.put("late", "3")
        self.up()
        self.assertEqual(self.calls().count(UP), 1)

    def test_an_interface_never_offered_is_tried_again_later(self):
        self.put("late", "1000")
        self.lease(1030)
        self.start()
        self.wait_report("held", "AP_FAILED")
        self.assertNotIn(UP, self.calls())
        self.put("late", "0")
        self.clock(1010)
        self.wait_report("up")

    def test_an_access_point_that_went_comes_back(self):
        self.up()
        self.put("active", "")
        self.wait_report("held", "AP_FAILED")
        self.clock(1003)
        self.wait(lambda: self.calls().count(UP) == 2)
        self.wait_report("up")

    def test_a_read_that_fails_twice_keeps_it_up(self):
        self.up()
        self.put("busy", "2")
        self.wait(lambda: self.get("busy").strip() == "0")
        time.sleep(2.5)
        self.assertEqual(self.report()["state"], "up")
        self.assertEqual(self.calls().count(UP), 1)

    def test_an_empty_password_now_and_then_keeps_it_up(self):
        self.up()
        for _ in range(2):
            self.put("empty_psk", "2")
            self.wait(lambda: self.get("empty_psk").strip() == "0")
            time.sleep(2.5)
        self.assertEqual(self.report()["state"], "up")
        self.assertEqual(self.calls().count(UP), 1)

    def test_reads_that_answer_late_keep_the_report_fresh(self):
        self.up()
        self.put("flaky", "0")
        state = os.path.join(self.run_dir, "hotspot.state")
        seen = []
        end = time.time() + 15
        while time.time() < end:
            m = os.stat(state).st_mtime
            if not seen or m != seen[-1]:
                seen.append(m)
            time.sleep(0.05)
        os.remove(os.path.join(self.dir.name, "flaky"))
        self.assertLess(max(b - a for a, b in zip(seen, seen[1:])), 5.5)
        self.assertEqual(self.report()["state"], "up")
        self.assertEqual(self.calls().count(UP), 1)

    def test_without_a_lease_it_goes_down_while_networkmanager_does_not_answer(self):
        self.up()
        self.put("busy", "1000")
        os.remove(os.path.join(self.run_dir, "hotspot.lease"))
        self.wait(lambda: self.report().get("state") == "down", 8)
        self.assert_closed()
        self.put("busy", "0")

    def test_a_read_that_keeps_failing_holds_it(self):
        self.up()
        self.put("busy", "1000")
        self.wait(lambda: self.report()["state"] == "held", 15)
        self.put("busy", "0")

    def test_a_new_key_or_channel_of_the_home_wlan_opens_it_again_at_once(self):
        self.up()
        self.put("home_psk", "birnbaum-2026-neu\n")
        self.wait(lambda: self.calls().count(UP) == 2)
        self.wait_report("up")
        self.assertIn("psk=birnbaum-2026-neu\n", self.get("loaded"))
        # The channel is taken right after the helper starts.
        self.wait(lambda: self.calls().count(START) == 2)
        time.sleep(0.5)
        self.put("chan", "44\n")
        self.wait(lambda: self.calls().count(UP) == 3)
        self.wait_report("up")
        self.assertIn("channel=44\n", self.get("loaded"))

    def test_the_home_wlan_on_the_own_access_point_takes_it_down(self):
        self.up()
        self.put("bssid", AP_MAC)
        self.wait_report("held", "NO_UPLINK")
        self.assert_closed()


class TestSwitches(Case):
    def test_switched_off_under_it_on_again_at_the_next_poll(self):
        self.put("net/ipv6/conf/all/forwarding", "1\n")
        self.up()
        self.assertEqual(self.switches(), SWITCHES_UP)
        self.put("net/ipv4/conf/wlan1/proxy_arp", "0\n")
        self.put("net/ipv4/conf/all/proxy_arp", "1\n")
        self.wait(lambda: self.switches() == SWITCHES_UP)
        self.assertEqual(self.report()["state"], "up")

    def test_a_switch_that_is_missing_holds_it(self):
        for path in ("ipv4/ip_forward", "ipv4/conf/wlan1/proxy_arp_pvlan", "ipv4/neigh/wlan0/proxy_delay"):
            with self.subTest(path=path):
                os.remove(os.path.join(self.net, path))
                self.lease(1030)
                p = self.start()
                self.wait_report("held", "HELPER_FAILED")
                self.assertNotIn(UP, self.calls())
                p.terminate()
                out, _ = p.communicate(timeout=10)
                self.assertIn(f"hotspot: no {self.net}/{path}", out)
                self.put("net/" + path, SWITCHES[path] + "\n")
                os.remove(os.path.join(self.run_dir, "hotspot.state"))

    def test_a_switch_that_does_not_take_the_value_holds_it(self):
        os.remove(os.path.join(self.net, "ipv4", "conf", "wlan1", "proxy_arp"))
        os.mkdir(os.path.join(self.net, "ipv4", "conf", "wlan1", "proxy_arp"))
        self.lease(1030)
        p = self.start()
        self.wait_report("held", "HELPER_FAILED")
        self.assertNotIn(UP, self.calls())
        p.terminate()
        out, _ = p.communicate(timeout=10)
        self.assertIn("hotspot: ipv4/conf/wlan1/proxy_arp is not 1", out)


class TestHelper(Case):
    def test_a_helper_that_does_not_start_holds_it(self):
        self.put("helper_fail", "")
        self.lease(1030)
        self.start()
        self.wait_report("held", "HELPER_FAILED")
        self.assert_closed()
        os.remove(os.path.join(self.dir.name, "helper_fail"))
        self.clock(1003)
        self.wait_report("up")

    def test_a_helper_that_ends_takes_it_down_and_is_tried_again_later(self):
        self.up()
        self.put("helper_code", "4\n")
        os.remove(os.path.join(self.dir.name, "helper"))
        self.wait_report("held", "HELPER_FAILED")
        self.assert_closed()
        time.sleep(1.5)
        self.assertEqual(self.calls().count(START), 1)
        self.clock(1003)
        self.wait_report("up")

    def test_a_helper_that_saw_the_uplink_change_is_started_again_at_once(self):
        self.up()
        self.put("helper_code", "3\n")
        os.remove(os.path.join(self.dir.name, "helper"))
        self.wait(lambda: self.calls().count(START) == 2)
        self.wait_report("up")

    def test_a_helper_that_keeps_ending_stays_down(self):
        self.up()
        self.put("helper_code", "3\n")
        for n in (2, 3):
            os.remove(os.path.join(self.dir.name, "helper"))
            self.wait(lambda: self.calls().count(START) == n)
            # Up for a poll before it ends again.
            self.wait_report("up")
            time.sleep(1.2)
        os.remove(os.path.join(self.dir.name, "helper"))
        self.wait_report("held", "HELPER_FAILED")
        time.sleep(2)
        self.assertEqual(self.calls().count(START), 3)
        # Out of the window: tried again.
        self.clock(1700)
        self.lease(1730)
        self.wait_report("up")


class TestBand(Case):
    def setUp(self):
        super().setUp()
        self.put("freq", "5260.0\n")
        self.put("chan", "52\n")

    def test_a_radar_channel_binds_the_home_wlan_to_24_ghz_and_down_gives_it_back(self):
        self.put("seen24", "")
        self.put("scan", "Nachbar:2412 MHz\nGarten 7:5260 MHz\nGarten 7:2437 MHz\n")
        self.up()
        self.assertEqual(self.changes()[:2], [f"connection modify uuid {UUID} 802-11-wireless.band bg",
                                              f"-w 0 connection up uuid {UUID} ifname wlan0"])
        self.assertIn("band=bg\nchannel=6\n", self.get("loaded"))
        with open(self.band_file) as f:
            self.assertEqual(f.read(), f"{UUID} -\n")
        os.remove(os.path.join(self.run_dir, "hotspot.lease"))
        self.wait_report("down")
        self.assertEqual(self.calls()[-1], f"connection modify uuid {UUID} 802-11-wireless.band ")
        self.assertFalse(os.path.exists(self.band_file))
        # Given back without cutting the home WLAN.
        self.assertEqual(self.calls().count(f"-w 0 connection up uuid {UUID} ifname wlan0"), 1)

    def test_a_name_with_a_colon_is_found_in_the_scan(self):
        self.put("home_ssid", "a:b\\c\n")
        self.put("seen24", "")
        self.put("scan", "a\\:b\\\\c:2437 MHz\n")
        self.up()

    def test_not_seen_on_24_ghz_it_stays_held(self):
        self.put("scan", "Garten 7:5260 MHz\nGarten 77:2437 MHz\n")
        self.lease(1030)
        self.start()
        self.wait_report("held", "RADAR_CHANNEL")
        time.sleep(1.5)
        self.assertFalse([c for c in self.calls() if "modify" in c or c == UP])

    def test_a_home_wlan_that_does_not_come_back_gets_its_band_back(self):
        self.put("home_band", "a\n")
        self.put("no_return", "")
        self.put("scan", "Garten 7:2437 MHz\n")
        self.lease(1030)
        self.start()
        self.wait(lambda: os.path.exists(self.band_file))
        self.wait_report("held", "RADAR_CHANNEL")
        # The wait for the home WLAN counts from the end of the bind.
        self.wait(lambda: f"-w 0 connection up uuid {UUID} ifname wlan0" in self.calls())
        time.sleep(0.5)
        os.remove(os.path.join(self.dir.name, "no_return"))
        self.clock(1010)
        self.wait(lambda: not os.path.exists(self.band_file))
        self.assertEqual(self.calls()[-2:], [f"connection modify uuid {UUID} 802-11-wireless.band a",
                                             f"-w 0 connection up uuid {UUID} ifname wlan0"])
        self.assertEqual(self.get("home_band"), "a\n")
        self.wait_report("held", "RADAR_CHANNEL")
        # Not bound again while the unit runs.
        time.sleep(2)
        self.assertEqual(len([c for c in self.calls() if "band bg" in c]), 1)

    def test_a_band_left_by_a_crash_goes_back_at_the_start(self):
        os.makedirs(os.path.dirname(self.band_file))
        with open(self.band_file, "w") as f:
            f.write(f"{UUID} a\n")
        self.put("home_band", "bg\n")
        self.start(HOTSPOT_IDLE_S="2").wait(timeout=10)
        self.assertEqual(self.get("home_band"), "a\n")
        self.assertFalse(os.path.exists(self.band_file))

    def test_a_broken_band_file_is_dropped_untouched(self):
        os.makedirs(os.path.dirname(self.band_file))
        for text in ("x a\n", f"{UUID} 5ghz\n", f"{UUID} a more\n", ""):
            with open(self.band_file, "w") as f:
                f.write(text)
            self.start(HOTSPOT_IDLE_S="1").wait(timeout=10)
            self.assertFalse(os.path.exists(self.band_file))
        self.assertFalse([c for c in self.calls() if "modify" in c])


class TestFiles(unittest.TestCase):
    def conf(self):
        with open(CONF) as f:
            return dict(line.strip().split("=", 1) for line in f if line.strip() and not line.startswith("#"))

    def unit(self, name):
        with open(os.path.join(SYSTEMD, name)) as f:
            return f.read()

    def test_the_platform_file_names_what_the_host_needs(self):
        conf = self.conf()
        self.assertEqual(sorted(conf), ["iface", "unit", "uplink_wifi"])
        self.assertTrue(os.access(os.path.join(FILES, "usr/lib/mowbite/hotspot"), os.X_OK))

    def test_the_unit_runs_the_tool_and_only_the_host_starts_it(self):
        conf = self.conf()
        unit = self.unit(conf["unit"])
        self.assertIn("ExecStart=/usr/lib/mowbite/hotspot run\n", unit)
        self.assertIn("ExecStopPost=/usr/lib/mowbite/hotspot down\n", unit)
        for name in (conf["unit"], "mowbite-repeater.service"):
            self.assertNotIn("[Install]", self.unit(name))
            self.assertFalse(os.path.lexists(os.path.join(SYSTEMD, "multi-user.target.wants", name)))

    def test_the_helper_runs_without_root_with_two_capabilities(self):
        unit = self.unit("mowbite-repeater.service")
        for line in ("PartOf=mowbite-hotspot.service", "DynamicUser=yes", "NoNewPrivileges=yes",
                     "AmbientCapabilities=CAP_NET_RAW CAP_NET_ADMIN", "CapabilityBoundingSet=CAP_NET_RAW CAP_NET_ADMIN",
                     "ProtectSystem=strict", "ProtectKernelTunables=yes", "Restart=no",
                     "RestrictAddressFamilies=AF_PACKET AF_NETLINK AF_UNIX AF_INET"):
            self.assertIn(line + "\n", unit)
        self.assertIn("--uplink ${uplink_wifi} --ap ${iface}", unit)
        self.assertIn("--state /run/mowbite-repeater/state.json", unit)
        self.assertNotIn("--debug", unit)
        self.assertTrue(os.access(os.path.join(FILES, "usr", "lib", "mowbite", "repeater"), os.X_OK))

    def test_the_tool_reads_the_state_where_the_helper_writes_it(self):
        with open(TOOL) as f:
            self.assertIn("HELPER_STATE=${HOTSPOT_HELPER_STATE:-/run/mowbite-repeater/state.json}", f.read())

    def test_the_wlan_driver_runs_without_its_flow_control(self):
        with open(os.path.join(FILES, "etc", "modprobe.d", "mowbite-wlan.conf")) as f:
            lines = [line.strip() for line in f if line.strip() and not line.startswith("#")]
        self.assertEqual(lines, ["options bcmdhd disable_proptx=1"])


if __name__ == "__main__":
    unittest.main()
