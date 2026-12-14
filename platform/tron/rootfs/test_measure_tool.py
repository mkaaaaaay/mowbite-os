#!/usr/bin/env python3
"""files/usr/sbin/mowbite-measure on a stand-in tree, with stand-ins for systemctl, mowbite-update, ros2 and
measure.py: it stops the OS only out of IDLE as it is right before the stop, not without a terminal, and it starts
mowbite-host again when its output is gone at the end.
  python3 -I platform/tron/rootfs/test_measure_tool.py
"""
import fcntl
import os
import pty
import select
import subprocess
import tempfile
import termios
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
TOOL = os.path.join(HERE, "files", "usr", "sbin", "mowbite-measure")
# Every absolute path the tool names lies under one of these; the copy under test has them in the stand-in tree.
ROOTS = ("/run/", "/userdata", "/var/lib/", "/usr/lib/", "/etc/mowbite", "/opt/mowbite", "/sys/block", "/dev/mmcblk0")
PROMPT = "[y/N]"

SYSTEMCTL = """#!/bin/sh
echo "$@" >> "$FAKE/systemctl.log"
unit() { for a in "$@"; do last=$a; done; echo "$FAKE/state-$last"; }
case $1 in
    show) cat "$(unit "$@")" ;;
    is-active) [ "$2" = --quiet ] || cat "$(unit "$@")"; [ "$(cat "$(unit "$@")")" = active ] ;;
    stop) echo inactive > "$(unit "$@")" ;;
    start) echo active > "$(unit "$@")" ;;
esac
"""
FAKES = {
    "systemctl": SYSTEMCTL,
    "id": "#!/bin/sh\necho 0\n",
    "mowbite-update": "#!/bin/sh\n[ \"$1\" != status ] || echo 'os current: test'\n",
    "ros2": "#!/bin/sh\ncat \"$FAKE/health\"\n",
    "df": "#!/bin/sh\necho 'Filesystem 1M-blocks Used Available'\necho 'x 20000 1000 9999'\n",
    "logger": "#!/bin/sh\n",
    "chown": "#!/bin/sh\n",
    "pkill": "#!/bin/sh\nexit 1\n",
    "pgrep": "#!/bin/sh\nexit 1\n",
}
# The measurement: tells that it runs, then ends when the test lets it (or after a while).
MEASURE = """import os, sys, time
fake = os.environ["FAKE"]
open(os.path.join(fake, "measure-started"), "w").close()
for _ in range(100):
    if os.path.exists(os.path.join(fake, "measure-go")):
        break
    time.sleep(0.1)
"""


class TestMeasureTool(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.root = self.dir.name
        self.fake = os.path.join(self.root, "fake")
        bin_dir = os.path.join(self.fake, "bin")
        os.makedirs(bin_dir)
        for name, text in FAKES.items():
            path = os.path.join(bin_dir, name)
            with open(path, "w") as f:
                f.write(text)
            os.chmod(path, 0o755)
        for rel, text in (("usr/lib/mowbite/os.defaults", ""), ("usr/lib/mowbite/os-setup", ""),
                          ("opt/mowbite/releases/test/tools/measure.py", MEASURE),
                          ("sys/block/mmcblk0/mmcblk0p1/start", "8\n"), ("dev/mmcblk0", "\0" * 4096)):
            path = os.path.join(self.root, rel)
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, "w") as f:
                f.write(text)
        for rel in ("run/mowbite", "userdata/mowbite", "var/lib/mowbite", "etc/mowbite"):
            os.makedirs(os.path.join(self.root, rel))
        os.symlink("releases/test", os.path.join(self.root, "opt/mowbite/current"))
        self.state("mowbite-os.service", "active")
        self.state("mowbite-host.service", "active")
        self.health("ok IDLE")
        with open(TOOL) as f:
            text = f.read()
        for prefix in ROOTS:
            text = text.replace(prefix, self.root + prefix)
        self.tool = os.path.join(self.fake, "mowbite-measure")
        with open(self.tool, "w") as f:
            f.write(text)
        self.env = dict(os.environ, FAKE=self.fake, PATH=bin_dir + ":" + os.environ["PATH"])
        self.master = None
        self.proc = None

    def tearDown(self):
        if self.proc and self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait()
        if self.proc and self.proc.stdout:
            self.proc.stdout.close()
        if self.master is not None:
            os.close(self.master)
        self.dir.cleanup()

    def state(self, unit, value=None):
        path = os.path.join(self.fake, "state-" + unit)
        if value is None:
            with open(path) as f:
                return f.read().strip()
        with open(path, "w") as f:
            f.write(value + "\n")
        return value

    def health(self, text):
        with open(os.path.join(self.fake, "health"), "w") as f:
            f.write(text + "\n")

    def calls(self):
        path = os.path.join(self.fake, "systemctl.log")
        if not os.path.exists(path):
            return []
        with open(path) as f:
            return f.read().splitlines()

    def start(self, stdout_pipe=False):
        """The tool on a terminal of its own, as under ssh -t; its output on the terminal or on a pipe."""
        self.master, slave = pty.openpty()
        self.proc = subprocess.Popen(
            ["bash", self.tool], env=self.env, stdin=slave, stdout=subprocess.PIPE if stdout_pipe else slave,
            stderr=slave, start_new_session=True, preexec_fn=lambda: fcntl.ioctl(0, termios.TIOCSCTTY, 0))
        os.close(slave)

    def read_until(self, mark, seconds=30):
        """What the terminal showed until `mark` came or the tool ended."""
        shown = b""
        end = time.monotonic() + seconds
        while mark.encode() not in shown and time.monotonic() < end:
            if not select.select([self.master], [], [], 0.1)[0]:
                if self.proc.poll() is not None:
                    break
                continue
            try:
                piece = os.read(self.master, 4096)
            except OSError:
                break
            if not piece:
                break
            shown += piece
        return shown.decode(errors="replace")

    def answer_yes(self):
        os.write(self.master, b"y\n")

    def wait_for(self, name, seconds=30):
        path = os.path.join(self.fake, name)
        end = time.monotonic() + seconds
        while not os.path.exists(path) and time.monotonic() < end:
            time.sleep(0.05)
        return os.path.exists(path)

    def let_end(self):
        open(os.path.join(self.fake, "measure-go"), "w").close()
        return self.proc.wait(timeout=30)

    def test_a_measurement_stops_and_starts_the_os_and_the_host(self):
        self.start()
        self.assertIn(PROMPT, self.read_until(PROMPT))
        self.answer_yes()
        self.assertTrue(self.wait_for("measure-started"), self.calls())
        self.assertEqual((self.state("mowbite-os.service"), self.state("mowbite-host.service")),
                         ("inactive", "inactive"))
        self.assertEqual(self.let_end(), 0)
        self.assertEqual((self.state("mowbite-os.service"), self.state("mowbite-host.service")), ("active", "active"))

    def test_without_a_terminal_nothing_stops(self):
        r = subprocess.run(["bash", self.tool], env=self.env, input="y\n", capture_output=True, text=True,
                           timeout=60)
        self.assertEqual(r.returncode, 1, r.stderr)
        self.assertIn("terminal", r.stderr)
        self.assertIn("== T0", r.stdout)
        self.assertFalse([c for c in self.calls() if c.startswith("stop ")], self.calls())

    def test_an_os_that_left_idle_during_the_question_stays(self):
        self.start()
        self.assertIn(PROMPT, self.read_until(PROMPT))
        self.health("ok MOWING")
        self.answer_yes()
        shown = self.read_until("\0never", 30)
        self.assertEqual(self.proc.wait(timeout=30), 1, shown)
        self.assertIn("not idle", shown)
        self.assertNotIn("stop mowbite-os.service", self.calls())
        self.assertFalse(os.path.exists(os.path.join(self.fake, "measure-started")))
        self.assertEqual((self.state("mowbite-os.service"), self.state("mowbite-host.service")), ("active", "active"))

    def test_the_host_starts_again_when_the_output_is_gone(self):
        self.start(stdout_pipe=True)
        self.assertIn(PROMPT, self.read_until(PROMPT))
        self.answer_yes()
        self.assertTrue(self.wait_for("measure-started"), self.calls())
        self.proc.stdout.close()
        self.proc.stdout = None
        self.let_end()
        self.assertIn("start mowbite-os.service", self.calls())
        self.assertIn("start mowbite-host.service", self.calls())
        self.assertEqual((self.state("mowbite-os.service"), self.state("mowbite-host.service")), ("active", "active"))


if __name__ == "__main__":
    unittest.main()
