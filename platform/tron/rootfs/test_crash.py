#!/usr/bin/env python3
"""files/usr/lib/mowbite/crash on a stand-in tree (CRASH_ROOT): the crash record names the site of the oops that led
to the panic, not of a warning before it, and stays without a site when the record shows none; the third crash within
an hour switches the mower off (outside the trial period), and the next start counts no crash; the flag comes also
when the rootfs takes no write.
  python3 -I platform/tron/rootfs/test_crash.py
"""
import os
import subprocess
import tempfile
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
TOOL = os.path.join(HERE, "files", "usr", "lib", "mowbite", "crash")

WARNING = "[   12.10] WARNING: CPU: 2 PID: 1 at drivers/x.c:10 rkcif_probe+0x10/0x20\n" \
          "[   12.11] pc : rkcif_probe+0x10/0x20\n[   12.11] lr : platform_probe+0x6c/0xd4\n"
OOPS = "[46322.26] Unable to handle kernel access to user memory outside uaccess routines\n" \
       "[46322.27] pc : bluesleep_read_proc_btwrite+0x18/0x30\n" \
       "[46322.27] lr : proc_reg_read+0xa8/0xfc\n"
PANIC = "[46322.30] Kernel panic - not syncing: Oops: Fatal exception\n"


class TestCrash(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.root = self.dir.name
        self.pstore = os.path.join(self.root, "var/lib/systemd/pstore")
        os.makedirs(self.pstore)

    def tearDown(self):
        self.dir.cleanup()

    def record(self, name, text):
        with open(os.path.join(self.pstore, name), "w") as f:
            f.write(text)

    def run_tool(self):
        # A systemctl on PATH that only leaves a mark: the tool must never call it on a stand-in tree.
        bin_dir = os.path.join(self.root, "test-bin")
        os.makedirs(bin_dir, exist_ok=True)
        fake = os.path.join(bin_dir, "systemctl")
        with open(fake, "w") as f:
            f.write("#!/bin/sh\necho \"$@\" >> %s/systemctl-called\n" % self.root)
        os.chmod(fake, 0o755)
        env = dict(os.environ, CRASH_ROOT=self.root, PATH=bin_dir + ":" + os.environ["PATH"])
        r = subprocess.run(["sh", TOOL], env=env, capture_output=True, text=True, timeout=20)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertFalse(os.path.exists(os.path.join(self.root, "systemctl-called")))
        return r.stdout

    def run_crash(self):
        self.run_tool()
        with open(os.path.join(self.root, "run/mowbite/crash")) as f:
            return f.read().split(" ", 1)[1].rstrip("\n")

    def earlier_crashes(self, *ages):
        path = os.path.join(self.root, "var/lib/mowbite/crashes")
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            for age in ages:
                f.write("%d Kernel panic - not syncing: earlier\n" % (time.time() - age))

    def test_site_of_the_oops_before_the_panic(self):
        self.record("console-ramoops-0", WARNING + OOPS + PANIC + "[46322.31] pc : later_line+0x1/0x2\n")
        self.assertEqual(self.run_crash(),
                         "Kernel panic - not syncing: Oops: Fatal exception at bluesleep_read_proc_btwrite")

    def test_no_site_without_a_pc_line(self):
        self.record("console-ramoops-0", "[  350.49] Kernel panic - not syncing: RCU Stall\n")
        self.assertEqual(self.run_crash(), "Kernel panic - not syncing: RCU Stall")

    def test_dmesg_record_without_panic_line_takes_its_last_site(self):
        self.record("dmesg-ramoops-0", "Oops#1 Part1\n" + WARNING + OOPS)
        self.assertEqual(self.run_crash(), "Oops#1 Part1 at bluesleep_read_proc_btwrite")


    def test_third_crash_within_an_hour_switches_off_once(self):
        self.earlier_crashes(1800, 600)
        self.record("console-ramoops-0", PANIC)
        self.assertIn("3 crashes within an hour, the mower switches off", self.run_tool())
        # Switched on by hand: the record is seen, no new crash, no switching off.
        self.assertEqual(self.run_tool(), "")

    # A rootfs that takes no write still leaves the flag: it lies in /run.
    @unittest.skipIf(os.geteuid() == 0, "root writes into a read-only directory")
    def test_flag_without_a_writable_rootfs(self):
        state = os.path.join(self.root, "var/lib/mowbite")
        for seen in (False, True):
            os.makedirs(state, exist_ok=True)
            if seen:
                open(os.path.join(state, "pstore-seen"), "w").close()
            self.record("console-ramoops-0", PANIC)
            os.chmod(state, 0o555)
            try:
                env = dict(os.environ, CRASH_ROOT=self.root)
                r = subprocess.run(["sh", TOOL], env=env, capture_output=True, text=True, timeout=20)
            finally:
                os.chmod(state, 0o755)
            self.assertNotEqual(r.returncode, 0)
            flag = os.path.join(self.root, "run/mowbite/crash")
            with open(flag) as f:
                self.assertTrue(f.read().endswith(" Kernel panic - not syncing: Oops: Fatal exception\n"))
            os.remove(flag)

    def test_crashes_older_than_an_hour_do_not_count(self):
        self.earlier_crashes(7200, 600)
        self.record("console-ramoops-0", PANIC)
        self.assertNotIn("switches off", self.run_tool())

    def test_trial_period_keeps_rebooting(self):
        os.makedirs(os.path.join(self.root, "etc/mowbite"))
        open(os.path.join(self.root, "etc/mowbite/probezeit"), "w").close()
        self.earlier_crashes(1800, 600)
        self.record("console-ramoops-0", PANIC)
        out = self.run_tool()
        self.assertIn("trial period: it keeps rebooting", out)
        self.assertNotIn("switches off", out)


if __name__ == "__main__":
    unittest.main()
