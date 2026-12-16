#!/usr/bin/env python3
"""files/usr/lib/mowbite/setup-ap against a stand-in nmcli: no access point next to a connected wlan0, up when wlan0
stays without network in the trial period, down again once wlan0 connects; after the trial period only up with the
deadline of the gesture, and down when it passed; forwarding off while it is up, down when that fails.
  python3 -I platform/tron/rootfs/test_setup_ap.py
"""
import os
import subprocess
import tempfile
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
TOOL = os.path.join(HERE, "files", "usr", "lib", "mowbite", "setup-ap")
# Answers GENERAL.STATE of wlan0 from the file state and notes every other call; a shared profile coming up switches
# IPv4 forwarding on, as NetworkManager does.
NMCLI = """#!/bin/bash
dir=$(dirname "$0")
if [ "$*" = "-t -g GENERAL.STATE device show wlan0" ]; then cat "$dir/state"; exit 0; fi
echo "$*" >> "$dir/calls"
if [ "$1 $2" = "connection up" ] && [ -f "$dir/net/ipv4/ip_forward" ]; then echo 1 > "$dir/net/ipv4/ip_forward"; fi
"""


class TestSetupAp(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        d = self.dir.name
        with open(os.path.join(d, "nmcli"), "w") as f:
            f.write(NMCLI)
        os.chmod(os.path.join(d, "nmcli"), 0o755)
        self.trial = os.path.join(d, "probezeit")
        self.until = os.path.join(d, "setup-ap.until")
        open(self.trial, "w").close()
        self.net = os.path.join(d, "net")
        os.makedirs(os.path.join(self.net, "ipv4"))
        os.makedirs(os.path.join(self.net, "ipv6", "conf", "all"))
        self.write("ipv4/ip_forward", "0")
        self.write("ipv6/conf/all/forwarding", "0")
        self.env = dict(os.environ, PATH=f"{d}:/usr/bin:/bin", SETUP_AP_WAIT_S="1", SETUP_AP_POLL_S="1",
                        SETUP_AP_TRIAL=self.trial, SETUP_AP_UNTIL=self.until, SETUP_AP_SYS_NET=self.net)

    def tearDown(self):
        self.dir.cleanup()

    def write(self, name, value):
        with open(os.path.join(self.net, name), "w") as f:
            f.write(value + "\n")

    def read(self, name):
        with open(os.path.join(self.net, name)) as f:
            return f.read().strip()

    def wait_up(self):
        deadline = time.time() + 10
        while "connection up mowbite-setup ifname wlan1" not in self.calls() and time.time() < deadline:
            time.sleep(0.1)

    def state(self, value):
        with open(os.path.join(self.dir.name, "state"), "w") as f:
            f.write(value + "\n")

    def deadline(self, offset):
        with open(self.until, "w") as f:
            f.write(f"{int(time.time()) + offset}\n")

    def calls(self):
        try:
            with open(os.path.join(self.dir.name, "calls")) as f:
                return f.read().splitlines()
        except FileNotFoundError:
            return []

    def test_a_connected_wlan0_gets_no_access_point(self):
        self.state("100 (connected)")
        r = subprocess.run([TOOL], env=self.env, capture_output=True, text=True, timeout=20)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertEqual(self.calls(), [])

    def test_the_access_point_comes_and_goes_with_wlan0(self):
        self.state("30 (disconnected)")
        p = subprocess.Popen([TOOL], env=self.env, stdout=subprocess.PIPE, text=True)
        deadline = time.time() + 10
        while "connection up mowbite-setup ifname wlan1" not in self.calls() and time.time() < deadline:
            time.sleep(0.1)
        self.assertEqual(self.calls(), ["device set wlan1 managed yes", "connection up mowbite-setup ifname wlan1"])
        self.state("100 (connected)")
        self.assertEqual(p.wait(timeout=10), 0)
        self.assertEqual(self.calls()[2:], ["connection down mowbite-setup", "device set wlan1 managed no"])

    def test_a_stop_takes_the_access_point_down(self):
        self.state("30 (disconnected)")
        p = subprocess.Popen([TOOL], env=self.env, stdout=subprocess.PIPE, text=True)
        deadline = time.time() + 10
        while len(self.calls()) < 2 and time.time() < deadline:
            time.sleep(0.1)
        p.terminate()
        self.assertEqual(p.wait(timeout=10), 0)
        self.assertEqual(self.calls()[-2:], ["connection down mowbite-setup", "device set wlan1 managed no"])

    def test_after_the_trial_period_nothing_without_the_gesture(self):
        os.remove(self.trial)
        self.state("30 (disconnected)")
        r = subprocess.run([TOOL], env=self.env, capture_output=True, text=True, timeout=20)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertEqual(self.calls(), [])
        # A deadline that passed counts as none.
        self.deadline(-1)
        r = subprocess.run([TOOL], env=self.env, capture_output=True, text=True, timeout=20)
        self.assertEqual(self.calls(), [])

    def test_the_gesture_opens_at_once_until_its_deadline(self):
        os.remove(self.trial)
        self.state("30 (disconnected)")
        self.deadline(+3)
        started = time.monotonic()
        p = subprocess.Popen([TOOL], env=dict(self.env, SETUP_AP_WAIT_S="60"), stdout=subprocess.PIPE, text=True)
        deadline = time.time() + 10
        while len(self.calls()) < 2 and time.time() < deadline:
            time.sleep(0.1)
        self.assertLess(time.monotonic() - started, 5)
        self.assertEqual(self.calls(), ["device set wlan1 managed yes", "connection up mowbite-setup ifname wlan1"])
        out, _ = p.communicate(timeout=15)
        self.assertEqual(p.returncode, 0)
        self.assertIn("time is up", out)
        self.assertEqual(self.calls()[2:], ["connection down mowbite-setup", "device set wlan1 managed no"])
        self.assertFalse(os.path.exists(self.until))

    def test_the_gesture_next_to_a_connected_wlan0_opens_nothing(self):
        os.remove(self.trial)
        self.state("100 (connected)")
        self.deadline(+60)
        r = subprocess.run([TOOL], env=self.env, capture_output=True, text=True, timeout=20)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertEqual(self.calls(), [])
        self.assertFalse(os.path.exists(self.until))

    def test_a_later_deadline_keeps_it_open_and_the_trial_leaves_the_file(self):
        os.remove(self.trial)
        self.state("30 (disconnected)")
        self.deadline(2)
        p = subprocess.Popen([TOOL], env=self.env, stdout=subprocess.PIPE, text=True)
        self.deadline(5)
        time.sleep(3.5)
        self.assertIsNone(p.poll())
        out, _ = p.communicate(timeout=15)
        self.assertIn("time is up", out)
        # In the trial period the unit leaves a deadline the host writes alone.
        open(self.trial, "w").close()
        self.deadline(-1)
        self.state("100 (connected)")
        subprocess.run([TOOL], env=self.env, capture_output=True, timeout=20)
        self.assertTrue(os.path.exists(self.until))

    def test_forwarding_goes_off_with_the_access_point_and_stays_off(self):
        self.state("30 (disconnected)")
        self.write("ipv6/conf/all/forwarding", "1")
        p = subprocess.Popen([TOOL], env=self.env, stdout=subprocess.PIPE, text=True)
        self.addCleanup(p.kill)
        self.wait_up()
        time.sleep(0.5)
        self.assertEqual(self.read("ipv4/ip_forward"), "0")
        self.assertEqual(self.read("ipv6/conf/all/forwarding"), "0")
        # Switched on again while the access point is up: off again at the next poll.
        self.write("ipv4/ip_forward", "1")
        time.sleep(2.5)
        self.assertEqual(self.read("ipv4/ip_forward"), "0")
        self.assertIsNone(p.poll())
        self.state("100 (connected)")
        out, _ = p.communicate(timeout=10)
        self.assertEqual(p.returncode, 0)
        self.assertEqual(out.count("forwarding off in"), 3, out)

    def test_forwarding_that_stays_on_takes_the_access_point_down(self):
        self.state("30 (disconnected)")
        os.remove(os.path.join(self.net, "ipv4", "ip_forward"))
        os.mkdir(os.path.join(self.net, "ipv4", "ip_forward"))
        r = subprocess.run([TOOL], env=self.env, capture_output=True, text=True, timeout=20)
        self.assertEqual(r.returncode, 1, r.stdout + r.stderr)
        self.assertIn("forwarding stays on", r.stdout)
        self.assertEqual(self.calls(), ["device set wlan1 managed yes", "connection up mowbite-setup ifname wlan1",
                                        "connection down mowbite-setup", "device set wlan1 managed no"])
        # Without the switch of IPv4 at all forwarding does not count as off.
        os.rmdir(os.path.join(self.net, "ipv4", "ip_forward"))
        os.remove(os.path.join(self.dir.name, "calls"))
        r = subprocess.run([TOOL], env=self.env, capture_output=True, text=True, timeout=20)
        self.assertEqual(r.returncode, 1, r.stdout + r.stderr)
        self.assertIn("setup-ap: no ", r.stdout)
        self.assertEqual(self.calls(), ["device set wlan1 managed yes", "connection up mowbite-setup ifname wlan1",
                                        "connection down mowbite-setup", "device set wlan1 managed no"])


if __name__ == "__main__":
    unittest.main()
