"""The STOP check of measure.py without a mower: what hw/status has to show of each STOP button before a step may turn
a motor, what ends it, and that neither a wheel command nor blade on goes out before it passed in this run.

Run in a sourced workspace (measure.py imports rclpy): python3 -m unittest tools/yf/test/test_measure_stop.py
"""
import os
import sys
import tempfile
import threading
import time
import types
import unittest
from unittest import mock

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import measure as m  # noqa: E402


class Board:
    """Stands in for Mower: hw/status follows the flags, an emergency latches until the release with stop free; with
    `keeps` stop stays after the flags until the release, as on the Tron."""

    def __init__(self, emergency=True, stale=False, keeps=False):
        self.stop_checked = False
        self.flags = set()
        self.latched = False
        self.with_emergency = emergency
        self.stale = stale
        self.keeps = keeps
        self.kept = False
        self.releases = 0

    def snapshot(self):
        self.kept = self.keeps and (self.kept or bool(self.flags))
        stop = bool(self.flags) or self.kept
        self.latched = self.with_emergency and (self.latched or stop)
        status = types.SimpleNamespace(stop=stop, emergency=self.latched, emergency_latched=self.latched,
                                       emergency_reason=4 if self.latched else 0, telemetry_ok=True, lift=False,
                                       bumper=False, blade_motor=types.SimpleNamespace(rpm=0))
        return status, 5.0 if self.stale else 0.0, (0.0, 0.0), 0.0

    def wheel_speeds(self, v, w):
        return v, v

    def tripped(self):
        return None

    def release(self):
        self.releases += 1
        self.kept = False
        if not self.flags:
            self.latched = False
        return types.SimpleNamespace(success=not self.flags, message="", code=0)


class Hand:
    """Stands in for Person: presses each button `after` s after the request for `hold` s, or not at all."""

    def __init__(self, board, after=0.05, hold=0.1, answer=True):
        self.board, self.after, self.hold, self.answer = board, after, hold, answer
        self.fake = True
        self.asked = []

    def ask(self, text):
        self.asked.append(text)
        return self.answer

    def act_later(self, text, fake=None, after=1.0, hold=1.0):
        if self.after is None:
            return

        def press():
            time.sleep(self.after)
            self.board.flags.update(fake)
            if self.hold is not None:
                time.sleep(self.hold)
                self.board.flags.difference_update(fake)
        threading.Thread(target=press, daemon=True).start()


def programme(kind=m.Measurement, **hand):
    board = Board(**{k: hand.pop(k) for k in ("emergency", "stale", "keeps") if k in hand})
    run = kind.__new__(kind)
    run.findings, run.written = [], []
    run.rec = types.SimpleNamespace(write=lambda kind, **fields: run.written.append((kind, fields)), over=lambda: False)
    run.keys = types.SimpleNamespace(pressed=lambda: False)
    run.mower = board
    run.person = Hand(board, **hand)
    run.ready = lambda step: None
    return run


def checks(run):
    return [fields for kind, fields in run.written if kind == "stop_check"]


@mock.patch.object(m, "STOP_CHECK_S", 1.0)
@mock.patch.object(m, "STOP_EMERGENCY_S", 1.0)
@mock.patch.object(m, "STOP_LET_GO_S", 0.2)
@mock.patch.object(m, "STOP_FREE_S", 0.2)
class TestStopCheck(unittest.TestCase):
    def test_every_button_pressed_and_let_go(self):
        run = programme()
        self.assertTrue(run.stop_check("M3"))
        self.assertTrue(run.mower.stop_checked)
        self.assertEqual(run.findings, [])
        self.assertEqual([c["button"] for c in checks(run)], ["STOP top", "STOP rear"])
        for check in checks(run):
            self.assertTrue(check["let_go"] and check["released"] and check["free"] and check["latched"])
            self.assertEqual(check["reason"], 4)
            self.assertAlmostEqual(check["pressed_after_s"], 0.05, delta=0.05)
            self.assertAlmostEqual(check["held_s"], 0.1, delta=0.05)
        self.assertEqual(run.mower.releases, 2)
        self.assertIn("before M3", run.person.asked[0])

    def test_the_tron_has_one_button_kept_until_the_release(self):
        run = programme(m.TronMeasurement, keeps=True)
        self.assertTrue(run.stop_check("T2"))
        self.assertEqual(run.findings, [])
        check, = checks(run)
        self.assertEqual(check["button"], "STOP")
        self.assertIsNone(check["let_go"])
        self.assertTrue(check["released"] and check["free"])
        self.assertAlmostEqual(check["held_s"], 0.2, delta=0.05)
        self.assertEqual(run.mower.releases, 1)

    def test_the_tron_button_held_through_the_release_ends_it(self):
        run = programme(m.TronMeasurement, keeps=True, hold=None)
        with self.assertRaises(m.Abort):
            run.stop_check("T2")
        self.assertFalse(run.mower.stop_checked)
        self.assertEqual(run.findings[0], "STOP: no release within 5 s")
        self.assertIn("stays after the release: STOP stuck or held", run.findings[1])
        check, = checks(run)
        self.assertFalse(check["released"] or check["free"])

    def test_stop_back_after_the_release_ends_it(self):
        run = programme(m.TronMeasurement, keeps=True)
        release = run.mower.release

        def back():
            threading.Timer(0.05, run.mower.flags.add, ["stop"]).start()
            return release()
        run.mower.release = back
        with self.assertRaises(m.Abort):
            run.stop_check("T2")
        self.assertFalse(run.mower.stop_checked)
        finding, = run.findings
        self.assertIn("stays after the release: STOP stuck or held", finding)
        check, = checks(run)
        self.assertTrue(check["released"])
        self.assertFalse(check["free"])

    def test_a_passed_check_is_not_asked_again(self):
        run = programme()
        run.mower.stop_checked = True
        self.assertTrue(run.stop_check("M4"))
        self.assertEqual(run.person.asked, [])

    def test_a_button_that_never_shows_ends_it(self):
        run = programme(after=None)
        with self.assertRaises(m.Abort):
            run.stop_check("M3")
        self.assertFalse(run.mower.stop_checked)
        self.assertEqual(len(run.findings), 1)
        self.assertIn("did not show stop within 1 s for STOP top: is the button plugged in?", run.findings[0])
        self.assertEqual(checks(run), [])

    def test_the_second_button_counts_as_well(self):
        run = programme()
        act = run.person.act_later
        run.person.act_later = lambda text, fake=None, **_: act(text, fake) if "top" in text else None
        with self.assertRaises(m.Abort):
            run.stop_check("M3")
        self.assertFalse(run.mower.stop_checked)
        self.assertEqual([c["button"] for c in checks(run)], ["STOP top"])
        self.assertIn("for STOP rear", run.findings[0])

    def test_stop_before_the_press_ends_it(self):
        run = programme()
        run.mower.flags.add("stop")
        with self.assertRaises(m.Abort):
            run.stop_check("M3")
        self.assertFalse(run.mower.stop_checked)
        self.assertIn("shows stop before STOP top was pressed", run.findings[0])

    def test_an_emergency_before_the_press_ends_it(self):
        run = programme()
        run.mower.latched = True
        with self.assertRaises(m.Abort):
            run.stop_check("M3")
        self.assertFalse(run.mower.stop_checked)
        self.assertIn("shows an emergency before STOP top was pressed", run.findings[0])
        self.assertEqual(checks(run), [])

    def test_without_a_fresh_status_nothing_counts(self):
        run = programme(stale=True)
        with self.assertRaises(m.Abort):
            run.stop_check("M3")
        self.assertFalse(run.mower.stop_checked)
        self.assertIn("shows nothing before STOP top was pressed", run.findings[0])

    def test_stop_without_an_emergency_ends_it(self):
        run = programme(emergency=False)
        with self.assertRaises(m.Abort):
            run.stop_check("M3")
        self.assertFalse(run.mower.stop_checked)
        self.assertIn("no emergency within 1 s of STOP top", run.findings[0])

    def test_a_button_that_stays_down_ends_it(self):
        run = programme(hold=None)
        with self.assertRaises(m.Abort):
            run.stop_check("M3")
        self.assertFalse(run.mower.stop_checked)
        finding, = run.findings
        self.assertIn("still shows stop", finding)
        check, = checks(run)
        self.assertFalse(check["let_go"] or check["released"] or check["free"])
        self.assertEqual(run.mower.releases, 0)

    def test_an_emergency_that_stays_ends_it(self):
        run = programme()
        run.release = lambda step: False
        with self.assertRaises(m.Abort):
            run.stop_check("M3")
        self.assertFalse(run.mower.stop_checked)
        self.assertIn("stays after the release: STOP top stuck or held", run.findings[0])
        check, = checks(run)
        self.assertTrue(check["let_go"])
        self.assertFalse(check["released"] or check["free"])

    def test_skipped_by_the_person(self):
        run = programme(answer=False)
        self.assertFalse(run.stop_check("M3"))
        self.assertFalse(run.mower.stop_checked)
        self.assertEqual(run.written, [])


def locked_mower():
    """A Mower without its node: what it would send lands in `sent`."""
    mower = m.Mower.__new__(m.Mower)
    mower.stop_checked = False
    mower.wheel_limit, mower.wheel_distance = 0.1, 0.4
    mower.sent = []
    mower.rec = types.SimpleNamespace(write=lambda kind, **fields: None)
    mower.cmd_vel = types.SimpleNamespace(publish=mower.sent.append)
    mower.blade = None
    mower.call = lambda client, request, timeout=3.0: mower.sent.append(request)
    return mower


class TestMotorLock(unittest.TestCase):
    def test_no_wheel_command_before_the_check(self):
        mower = locked_mower()
        with self.assertRaises(m.Abort) as abort:
            mower.drive(0.05, 0.0)
        self.assertIn("before the STOP check", abort.exception.args[0])
        self.assertEqual(mower.sent, [])
        mower.stop_checked = True
        mower.drive(0.05, 0.0)
        self.assertEqual(len(mower.sent), 1)

    def test_no_blade_on_before_the_check_but_off(self):
        mower = locked_mower()
        with self.assertRaises(m.Abort):
            mower.set_blade(True, 2.0)
        self.assertEqual(mower.sent, [])
        mower.set_blade(False)
        self.assertFalse(mower.sent[0].on)
        mower.stop_checked = True
        mower.set_blade(True, 2.0)
        self.assertTrue(mower.sent[1].on)

    def test_a_new_mower_is_locked(self):
        with mock.patch.object(m.rclpy, "create_node"), mock.patch.object(m.threading, "Thread"):
            self.assertFalse(m.Mower(None, 0.1, 0.4).stop_checked)


class Steps(m.Measurement):
    STANDSTILL_STEPS = ("M1",)

    def still(self):
        self.ran.append("M1")

    def turn(self):
        self.ran.append("M3")
        self.mower.drive(0.05, 0.0)

    STEPS = {"M1": still, "M3": turn, "M4": turn}


class TestRun(unittest.TestCase):
    def run_steps(self, steps, check):
        run = Steps.__new__(Steps)
        run.ran, run.findings, run.checked, run.stopped = [], [], [], []
        run.args = types.SimpleNamespace(fast=False)
        run.rec = types.SimpleNamespace(write=lambda kind, **fields: None)
        run.person = types.SimpleNamespace(assume_yes=True)
        run.mower = locked_mower()
        run.mower.max_linear_speed = 0.3
        run.safe_stop = run.stopped.append

        def stop_check(before):
            run.checked.append(before)
            return check(run)
        run.stop_check = stop_check
        return run, run.run(steps)

    @staticmethod
    def passed(run):
        run.mower.stop_checked = True
        return True

    def test_the_check_comes_before_the_first_motor_step(self):
        run, complete = self.run_steps(["M1", "M3"], self.passed)
        self.assertTrue(complete)
        self.assertEqual(run.ran, ["M1", "M3"])
        self.assertEqual(run.checked, ["M3"])
        self.assertEqual(len(run.mower.sent), 1)

    def test_a_skipped_check_skips_every_motor_step(self):
        run, complete = self.run_steps(["M3", "M1", "M4"], lambda run: False)
        self.assertTrue(complete)
        self.assertEqual(run.ran, ["M1"])
        self.assertEqual(run.checked, ["M3", "M4"])
        self.assertEqual(run.mower.sent, [])

    def test_a_failed_check_ends_the_run_without_a_command(self):
        def failed(run):
            raise m.Abort()
        run, complete = self.run_steps(["M3", "M4"], failed)
        self.assertFalse(complete)
        self.assertEqual(run.ran, [])
        self.assertEqual(run.mower.sent, [])
        self.assertEqual(len(run.stopped), 1)

    def test_a_step_that_gets_past_the_check_is_stopped_at_the_command(self):
        run, complete = self.run_steps(["M3"], lambda run: True)
        self.assertFalse(complete)
        self.assertEqual(run.mower.sent, [])
        self.assertEqual(run.findings, ["M3: a wheel command before the STOP check"])


class Wheels:
    """A mower whose odometry is (v, w) of the given age."""

    wheel_distance = 0.4

    def __init__(self, v, age):
        self.v, self.age = v, age

    def snapshot(self):
        return None, 0.0, (self.v, 0.0), self.age

    def wheel_speeds(self, v, w):
        return v - w * self.wheel_distance / 2, v + w * self.wheel_distance / 2


class TestStandstill(unittest.TestCase):
    def measurement(self, v, age):
        run = m.Measurement.__new__(m.Measurement)
        run.mower, run.findings = Wheels(v, age), []
        run.check_keys = lambda: None
        run.finding = lambda step, text: run.findings.append(f"{step}: {text}")
        return run

    def test_old_or_broken_odometry_shows_neither_turning_nor_standing(self):
        for v, age, state in ((0.3, 0.1, True), (0.0, 0.1, False), (0.3, 0.6, None), (0.0, 0.6, None),
                              (float("nan"), 0.1, None)):
            run = self.measurement(v, age)
            self.assertIs(run.wheels_state(), state, (v, age))
            self.assertEqual(run.wheels_turn(), state is True)
            self.assertEqual(run.wheels_stand(), state is False)

    def test_no_motion_needs_fresh_odometry(self):
        run = self.measurement(0.0, 0.1)
        run.no_motion("M5", 0.1, "after the release")
        self.assertEqual(run.findings, [])
        # The wheels turn while the odometry stands still: not passed.
        run = self.measurement(0.0, 0.6)
        with self.assertRaises(m.Abort):
            run.no_motion("M5", 0.1, "after the release")
        self.assertEqual(run.findings, ["M5: no fresh wheel odometry after the release: standing wheels not shown"])
        run = self.measurement(0.3, 0.1)
        with self.assertRaises(m.Abort):
            run.no_motion("M5", 0.1, "after the release")
        self.assertEqual(run.findings, ["M5: wheels turned after the release"])


    # What the wheels did between the return of the driver and the watch counts as well.
    def test_no_motion_looks_back_to_the_return_of_the_driver(self):
        run = self.measurement(0.0, 0.1)
        now = time.monotonic()
        run.mower.odometry = lambda: [(now - 2.0, 0.1, 0.0), (now - 1.2, 0.1, 0.0), (now - 0.5, 0.0, 0.0)]
        run.no_motion("M4", 0.1, "after the driver came back", since=now - 1.0)
        self.assertEqual(run.findings, [])
        with self.assertRaises(m.Abort):
            run.no_motion("M4", 0.1, "after the driver came back", since=now - 1.5)
        self.assertEqual(len(run.findings), 1)
        self.assertIn("M4: wheels turned after the driver came back", run.findings[0])
        self.assertIsNone(m.turned_after([(1.0, 0.0, 0.0)], 0.0, 0.4, 0.02))
        self.assertEqual(m.turned_after([(1.0, 0.0, 0.0), (2.0, float("nan"), 0.0)], 0.0, 0.4, 0.02), 2.0)

    # M4 hands the watch the time from which the odometry is the returned driver's: SIGCONT and what the thawed
    # driver still reads of before, or the end of the wait after a kill.
    def test_m4_watches_from_the_return_of_the_driver(self):
        run = self.measurement(0.0, 0.1)
        run.args = types.SimpleNamespace(repeats=1, restart_wait=1.0)
        run.ask = lambda text: True
        run.ready = run.mark = run.show = run.release = run.link_down = lambda *a: None
        run.drive = lambda *a, **k: False
        run.wait = lambda *a, **k: False
        signals, watches = [], []
        run.signal_driver = lambda step, sig: signals.append(time.monotonic()) or 1
        run.thaw = lambda step, pid: signals.append(time.monotonic())
        run.wait_for_driver = lambda *a: True
        run.no_motion = lambda step, s, why, since=None: watches.append(since)
        run.m4()
        freeze, kill, sigint = watches[0], watches[2], watches[4]
        self.assertAlmostEqual(freeze - signals[1], m.THAW_STALE_S, delta=0.05)
        self.assertAlmostEqual(kill - signals[2], m.DRIVER_GONE_S, delta=0.05)
        self.assertAlmostEqual(sigint - signals[3], m.DRIVER_GONE_S, delta=0.05)
        self.assertEqual([watches[1], watches[3], watches[5]], [None, None, None])


    def test_blade_rose_after_tells_a_new_start_from_running_down(self):
        down = [(1.0, 2800, True), (2.0, 1600, True), (3.0, 300, True), (4.0, 0, True)]
        self.assertIsNone(m.blade_rose_after(down, 0.0, 100))
        up = down + [(5.0, 900, True), (6.0, 2800, True)]
        self.assertEqual(m.blade_rose_after(up, 0.0, 100), 5.0)
        self.assertIsNone(m.blade_rose_after(up, 7.0, 100))
        # A report that is not ok tells nothing; the one before since is the reference.
        self.assertEqual(m.blade_rose_after([(1.0, 0, True), (2.0, 0, False), (3.0, 2800, True)], 2.5, 100), 3.0)
        self.assertEqual(m.first_still([(1.0, 0.2, 0.0), (2.0, 0.0, 0.0), (3.0, 0.2, 0.0)], 0.0, 0.4), 2.0)
        self.assertIsNone(m.first_still([(1.0, 0.2, 0.0)], 0.0, 0.4))

    def m7_run(self, rpm_after_return):
        """M7 with only the frozen driver: the blade log as rpm at offsets from the return of the driver."""
        run = self.measurement(0.0, 0.1)
        run.args = types.SimpleNamespace(blade=True, restart_wait=1.0)
        run.ask = lambda text: "frozen" in text
        run.ready = run.mark = run.show = run.release = lambda *a: None
        run.in_emergency = lambda: True
        run.wait = lambda *a, **k: False
        run.status = lambda: None
        run.person = types.SimpleNamespace(fake=True)
        returned = []
        run.signal_driver = lambda step, sig: 1
        run.thaw = lambda step, pid: returned.append(time.monotonic() + m.THAW_STALE_S)
        run.mower.blade_log = lambda: [(returned[0] - 0.2, 2800, True)] + [
            (returned[0] + 0.5 + k, rpm, True) for k, rpm in enumerate(rpm_after_return)]
        run.mower.set_blade = lambda *a: None
        return run

    # M7: a blade the returned driver drives up again without a new command is a finding, running down is not.
    def test_m7_blade_driven_up_after_the_driver_returned(self):
        run = self.m7_run([1500, 400, 0])
        run.m7()
        self.assertEqual(run.findings, [])
        run = self.m7_run([1500, 400, 2600])
        with self.assertRaises(m.Abort):
            run.m7()
        self.assertEqual(len(run.findings), 1)
        self.assertIn("M7: blade driven up again", run.findings[0])

    # M8 after a kill: the look back starts when the board has stopped the wheels; otherwise when they first stood.
    def test_ground_run_looks_back_from_the_stop(self):
        for how, expected in (("kill", m.DRIVER_GONE_S), ("quiet", 0.5)):
            with self.subTest(how):
                run = self.measurement(0.0, 0.1)
                run.args = types.SimpleNamespace(restart_wait=1.0)
                run.ready = run.mark = run.release = lambda *a: None
                run.wait = lambda *a, **k: False
                run.drive = lambda *a, **k: False
                run.signal_driver = lambda step, sig: 1
                run.wait_for_driver = lambda *a: True
                run.person = types.SimpleNamespace(fake=True, number=lambda text: None)
                run.rec = types.SimpleNamespace(write=lambda *a, **k: None)
                now = time.monotonic()
                run.mower.last_cmd_at = now
                run.mower.travelled = lambda since: 0.1
                run.mower.odometry = lambda: [(now + 0.2, 0.2, 0.0), (now + 0.5, 0.0, 0.0), (now + 1.0, 0.0, 0.0)]
                watches = []
                run.no_motion = lambda step, s, why, since=None: watches.append(since)
                run.ground_run("M8", "test", 0.3, 0.0, None, how)
                cause = watches[0] - expected
                self.assertLess(abs(cause - now), 0.2)

    # Without the host: the look back starts at the end of the window, when the new driver is the only one.
    def test_host_gone_run_looks_back_from_the_end_of_the_window(self):
        run = m.TronMeasurement.__new__(m.TronMeasurement)
        run.mower, run.findings = Wheels(0.0, 0.1), []
        run.finding = lambda step, text: run.findings.append(f"{step}: {text}")
        run.ready = run.mark = run.show = run.release = lambda *a: None
        run.drive = lambda *a, **k: False
        run.wheels_turn = lambda: True
        run.turn_speed = 0.2
        run.rec = types.SimpleNamespace(write=lambda *a, **k: None)
        run.without_host = lambda step, way, sig, label, window: (100.0, "capture")
        run.start = types.SimpleNamespace(decode=lambda capture: ([], {}, 0))
        watches = []
        run.no_motion = lambda step, s, why, since=None: watches.append(since)
        result = {"stand_s": 0.8, "turning_at_start": True, "lift_s": None, "stop_s": None, "rpm_last_s": None,
                  "samples": 10}
        with mock.patch.object(m, "host_gone_result", return_value=result):
            run.host_gone_run("T2", "kill", 9, 1)
        self.assertEqual(watches[0], 100.0 + m.HOST_GONE_WINDOW_S)


class TestStartRefusal(unittest.TestCase):
    def test_yes_and_a_start_without_terminal_only_in_a_rehearsal(self):
        self.assertIsNone(m.start_refusal(False, None, True))
        self.assertIn("--fake-flags", m.start_refusal(True, None, True))
        self.assertIn("terminal", m.start_refusal(False, None, False))
        self.assertIsNone(m.start_refusal(True, "/tmp/flags.json", False))

    def test_the_program_ends_before_anything_starts(self):
        import subprocess
        measure = os.path.join(os.path.dirname(os.path.abspath(m.__file__)), "measure.py")
        with tempfile.TemporaryDirectory() as folder:
            for argv in (["--yes", "--steps", "M3"], ["--steps", "M3"]):
                done = subprocess.run([sys.executable, measure, "--record-dir", folder, *argv],
                                      stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=60)
                self.assertEqual(done.returncode, 1, done.stderr)
                self.assertEqual(os.listdir(folder), [], argv)
            self.assertIn("terminal", done.stderr)


class CtrlC(unittest.TestCase):
    """Ctrl+C during a step: the stops of the cleanup still go out."""

    def test_publish_after_sigint(self):
        import signal
        from std_msgs.msg import Empty
        saved = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
        m.start_ros()
        try:
            node = m.rclpy.create_node("measure_ctrl_c")
            pub = node.create_publisher(Empty, "measure_ctrl_c", 1)
            with self.assertRaises(KeyboardInterrupt):
                os.kill(os.getpid(), signal.SIGINT)
                time.sleep(1.0)
            pub.publish(Empty())
            node.destroy_node()
        finally:
            m.rclpy.try_shutdown()
            for sig, handler in saved.items():
                signal.signal(sig, handler)


if __name__ == "__main__":
    unittest.main()
