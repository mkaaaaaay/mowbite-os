"""The login that comes on by itself (login_default.py): each thing it waits for, the note over restarts and failed
switches, and SSH, which only goes with a login that has a password.

  python3 -I host/test/test_login_default.py
"""
import json
import os
import sys
import unittest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
from mowbite_host import Refused, files, login_default, ssh  # noqa: E402
import test_auth  # noqa: E402

DAY = 24 * 3600


class Updater:
    def __init__(self):
        self.state = {"first": False}
        self.works = self.trial = self.base = self.kernel = False

    def busy(self):
        return self.works

    def kernel_on_trial(self):
        return self.trial

    def base_on_trial(self):
        return self.base

    def installer_kernel_waits(self):
        return self.kernel


class Base(test_auth.Base):
    def setUp(self):
        super().setUp()
        self.now, self.mono = 1_800_000_000.0, 1000.0
        self.enabled, self.locked, self.broken = True, [], False
        self.write(self.paths.sshd_mowbite, "")
        self.write(self.paths.shadow, "root:$6$x$y:20000::::::\n")
        self.write(self.paths.boot_id, "b1")
        self.session()
        self.key, self.key_there, self.os, self.schedule = True, True, "running", (True, None)
        self.wifi, self.disabled = False, 0
        self.updater = Updater()
        self.boot()

    def write(self, path, text):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            f.write(text)

    def session(self, **fields):
        self.write(self.paths.session, json.dumps({"boot_id": "b1", "clean": False, "state": "IDLE", **fields}))

    def command(self, argv, timeout=30, input=None):  # noqa: A002
        if argv[:2] == ["systemctl", "is-enabled"]:
            return (0, "enabled\n", "") if self.enabled else (1, "disabled\n", "")
        if argv[:2] == ["systemctl", "disable"]:
            self.disabled += 1
            if self.broken:
                return 1, "", "no bus"
            self.enabled = False
        if argv[:2] == ["systemctl", "enable"]:
            self.enabled = True
        if argv[0] == "passwd":
            self.locked.append(argv)
            self.write(self.paths.shadow, "root:!$6$x$y:20000::::::\n")
        if argv[0] == "chpasswd":
            self.write(self.paths.shadow, "root:$6$z$z:20000::::::\n")
        return 0, "", ""

    # The host starts.
    def boot(self):
        self.auth = self.make()
        self.auth.monotonic = lambda: self.mono
        self.auth.prepare(at_rest=True)
        self.ssh = ssh.Ssh(self.paths, self.command)
        self.default = login_default.LoginDefault(
            self.paths, self.auth, self.ssh, self.updater, key=lambda: self.key,
            key_there=lambda: self.key_there, os_state=lambda: self.os, rest=lambda: self.rest,
            wifi_changes=lambda: self.wifi, next_start=lambda: self.schedule, clock=lambda: self.now,
            monotonic=lambda: self.mono)
        self.default.look()

    # The next look that counts, and the switch it began.
    def later(self, seconds=61.0):
        self.now += seconds
        self.mono += seconds
        self.default.look()
        self.wait_switch()
        self.default.look()
        return self.auth.login.state

    def note(self):
        return files.read_json(self.paths.login_default)


class ArmTest(Base):
    def test_an_open_mower_arms_once(self):
        self.assertEqual((self.auth.login.state, self.note()["done"]), ("open", False))
        self.assertEqual(self.later(), "unset")
        self.assertTrue(self.note()["done"])
        self.auth._after()
        self.assertEqual((self.status()["state"], self.status()["why"]), ("unset", "setup"))
        # Turned off by the owner it stays off, also over a restart of the host.
        self.auth.login.state = "open"
        self.auth.login._save()
        self.assertEqual(self.later(2 * DAY), "open")
        self.boot()
        self.assertEqual(self.later(2 * DAY), "open")

    def test_an_updated_mower_says_so_until_it_has_a_password(self):
        os.makedirs(os.path.dirname(self.paths.os.previous), exist_ok=True)
        os.symlink("a", self.paths.os.previous)
        self.later()
        self.boot()
        self.auth._after()
        self.assertEqual(self.status()["why"], "update")
        self.auth.login.state = "set"
        self.later()
        self.auth.login.state = "unset"
        self.auth._after()
        self.assertIsNone(self.status()["why"])

    def test_a_mower_with_a_login_stays_as_it_is(self):
        os.remove(self.paths.login_default)
        for state in ("set", "unset"):
            with self.subTest(state=state):
                self.auth.login.state = state
                self.auth.login.password = {}
                self.auth.login._save()
                self.boot()
                self.assertTrue(self.note()["done"])
                self.assertIsNone(self.auth.login.why)
                # Without a password SSH goes, and the owner is told.
                self.assertEqual((self.enabled, self.ssh.status()["turned_off"]),
                                 (True, None) if state == "set" else (False, "update"))
                os.remove(self.paths.login_default)

    # Everything it waits for, one at a time; it comes on once that is over.
    def test_what_it_waits_for(self):
        def flag(target, name, value):
            before = getattr(target, name)
            setattr(target, name, value)
            return lambda: setattr(target, name, before)

        def file(path, text="{}"):
            self.write(path, text)
            return lambda: os.remove(path)

        def session(**fields):
            self.session(**fields)
            return self.session
        for name, begin in {
                "no key": lambda: flag(self, "key", False),
                "key not there": lambda: flag(self, "key_there", False),
                "WLAN changes": lambda: flag(self, "wifi", True),
                "asked for": lambda: flag(self.auth.login, "request", {"until": self.now + 9e9, "commit": "x"}),
                "window": lambda: flag(self.auth.login, "window", {"until": self.now + 9e9, "commit": "x"}),
                "trial period": lambda: file(self.paths.trial),
                "first installation": lambda: flag(self.updater, "state", {"first": True}),
                "update": lambda: flag(self.updater, "works", True),
                "unfinished": lambda: file(self.paths.os.pending),
                "host on trial": lambda: file(self.paths.host.pending),
                "kernel on trial": lambda: flag(self.updater, "trial", True),
                "base system on trial": lambda: flag(self.updater, "base", True),
                "kernel of the installer": lambda: flag(self.updater, "kernel", True),
                "no OS": lambda: flag(self, "os", "stopped"),
                "not at rest": lambda: flag(self, "rest", "MowBite OS is MOWING"),
                "OS without login": lambda: flag(self.auth, "read_topics", lambda: []),
                "goes on later": lambda: session(waiting=True),
                "job": lambda: file(self.paths.checkpoint, '{"version": 1, "area": 1, "path": 0, "index": 5}'),
                "schedule soon": lambda: flag(self, "schedule", (True, self.now + 61 + 1800)),
                "schedule silent": lambda: flag(self, "schedule", (False, None))}.items():
            with self.subTest(name):
                end = begin()
                self.assertEqual(self.later(), "open")
                self.assertIsNone(self.note()["tried"])
                end()
        self.schedule = (True, self.now + 7200)
        self.assertEqual(self.later(), "unset")

    def test_the_installer_calls_a_minute_longer(self):
        self.mono += 59
        self.default.installer_called()
        self.assertEqual(self.later(59.0), "open")
        self.assertEqual(self.later(61.0), "unset")

    # Its trial start failed and the kernel stays there for good.
    def test_a_kernel_that_waits_for_a_day_no_longer_counts(self):
        self.updater.kernel = True
        self.assertEqual(self.later(), "open")
        self.assertEqual(self.later(DAY - 100), "open")
        self.boot()
        self.mono += 61
        self.assertEqual(self.later(100), "unset")

    def test_a_switch_that_failed_is_tried_again_a_day_later(self):
        self.run.fail = True
        self.assertEqual(self.later(), "open")
        self.assertEqual(self.auth.login.failure["reason"], "ARMING_FAILED")
        self.assertFalse(self.note()["done"])
        self.assertTrue(self.enabled)
        self.run.fail = False
        self.boot()
        self.assertEqual(self.later(DAY - 100), "open")
        self.assertEqual(self.later(200), "unset")

    # The power went in the middle of it: open as before, and not again and again.
    def test_a_start_in_the_middle_of_the_switch(self):
        self.default._write(tried=int(self.now), why="update")
        self.boot()
        self.assertEqual((self.auth.login.state, self.later()), ("open", "open"))
        self.assertEqual(self.later(DAY), "unset")

    # The owner may have turned it off: it does not come on again. The note of a newer host stays as it is.
    def test_a_note_that_cannot_be_read_counts_as_done(self):
        for text in ("", "[]", '{"schema": 2, "done": false}', '{"schema": 1}'):
            with self.subTest(text):
                self.write(self.paths.login_default, text)
                self.boot()
                self.assertEqual(self.later(2 * DAY), "open")
                self.assertEqual(files.read_text(self.paths.login_default), text)

    def test_a_drive_that_begins_while_the_schedule_answers(self):
        def answers():
            self.rest = "MowBite OS is MOWING"
            return True, None
        self.default.next_start = answers
        self.assertEqual(self.later(), "open")
        self.assertIsNone(self.note()["tried"])

    # The owner arms it after a try of the mower failed: it did not come on by itself.
    def test_the_owner_arms_after_a_failed_try(self):
        self.run.fail = True
        self.later()
        self.run.fail = False
        self.auth.login.state = "unset"
        self.default.look()
        self.auth._after()
        self.assertIsNone(self.status()["why"])

    def test_a_host_update_makes_it_an_update(self):
        os.makedirs(os.path.dirname(self.paths.host.previous), exist_ok=True)
        os.symlink("a", self.paths.host.previous)
        self.later()
        self.assertEqual(self.auth.login.why, "update")

    # An older host in between, whose owner set up the login and SSH.
    def test_a_login_set_up_by_an_older_host_keeps_its_ssh(self):
        self.auth.login.state = "set"
        self.default.look()
        self.assertEqual((self.note()["done"], self.enabled, self.locked), (True, True, []))


class SshTest(Base):
    def test_ssh_of_an_open_mower_ends_with_it(self):
        self.assertTrue(self.ssh.status()["enabled"])
        self.later()
        self.assertEqual(self.ssh.status(), {"enabled": False, "password": False, "turned_off": "update"})
        self.assertEqual(self.locked, [["passwd", "-l", "root"]])
        # The note holds over a restart until the owner turns it on or off.
        self.boot()
        self.assertEqual(self.ssh.status()["turned_off"], "update")
        self.default.ssh_set()
        self.boot()
        self.assertIsNone(self.ssh.status()["turned_off"])

    def test_ssh_that_was_off_is_no_news(self):
        self.enabled = False
        self.boot()
        self.later()
        self.assertEqual(self.ssh.status(), {"enabled": False, "password": False, "turned_off": None})

    def test_also_when_the_owner_arms_first(self):
        self.auth.login.state = "unset"
        self.default.look()
        self.assertEqual((self.enabled, self.note()["done"], self.auth.login.why), (False, True, None))

    def test_ssh_that_does_not_go_off_is_tried_again(self):
        self.broken = True
        with self.assertRaises(Refused):
            self.later()
        # The password no longer holds, and SSH is on: no word of having turned it off.
        self.assertEqual(self.ssh.status(), {"enabled": True, "password": False, "turned_off": None})
        written, tries = os.stat(self.paths.login_default).st_mtime_ns, self.disabled
        for _ in range(30):
            self.mono += 1
            self.default.look()
        self.assertEqual((os.stat(self.paths.login_default).st_mtime_ns, self.disabled), (written, tries))
        self.broken = False
        self.mono += 61
        self.default.look()
        self.assertEqual(self.ssh.status(), {"enabled": False, "password": False, "turned_off": "update"})

    def test_a_password_that_is_not_locked_leaves_the_login_done(self):
        command = self.command
        self.ssh.run = lambda argv, **how: (1, "", "full") if argv[0] == "passwd" else command(argv, **how)
        with self.assertRaises(Refused):
            self.later()
        self.assertEqual((self.enabled, self.note()["done"]), (False, True))

    # A full disk: SSH goes all the same, and what is told comes with the note once it can be written.
    def test_a_note_that_cannot_be_written(self):
        write = self.default._write
        self.default._write = lambda **changes: write(**changes) if "tried" in changes else self.fail_to_write()
        with self.assertRaises(OSError):
            self.later()
        self.assertEqual((self.enabled, len(self.locked)), (False, 1))
        tries = self.disabled
        self.default.look()
        self.assertEqual(self.disabled, tries)
        self.default._write = write
        self.mono += 61
        self.default.look()
        self.assertEqual((self.note()["done"], self.ssh.status()["turned_off"]), (True, "update"))

    def fail_to_write(self):
        raise OSError(28, "No space left on device")

    # The first question whether it is on failed: it goes off all the same.
    def test_ssh_whose_state_was_not_known_goes_off(self):
        self.ssh._enabled = False
        self.later()
        self.assertFalse(self.enabled)

    def test_ssh_goes_with_the_password_of_the_login(self):
        self.assertFalse(self.default.ssh_allowed())
        self.later()
        self.assertFalse(self.default.ssh_allowed())
        self.auth.login.state = "set"
        self.assertTrue(self.default.ssh_allowed())
        self.ssh.set({"enabled": True, "password": "garden-mower"})
        self.default.look()
        self.assertTrue(self.enabled)
        self.auth.login.state = "open"
        self.default.look()
        self.assertEqual((self.enabled, self.ssh.status()["password"]), (False, False))

    # Such a mower could never turn it on again.
    def test_a_mower_without_a_key_keeps_its_ssh(self):
        self.key = False
        self.later(2 * DAY)
        self.assertTrue(self.enabled)
        self.assertTrue(self.default.ssh_allowed())
        # Also once it had a login, by a press with the command.
        self.default._write(done=True)
        self.default.look()
        self.assertTrue(self.enabled)


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]] + sys.argv[1:])
