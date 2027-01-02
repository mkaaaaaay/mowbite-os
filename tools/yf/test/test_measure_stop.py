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
        run.wait = lambda *a, **k: False
        run.person = types.SimpleNamespace(fake=True)
        returned = []
        run.signal_driver = lambda step, sig: 1
        run.thaw = lambda step, pid: returned.append(time.monotonic() + m.THAW_STALE_S)
        run.mower.blade_log = lambda: [(returned[0] - 0.2, 2800, True)] + [
            (returned[0] + 0.5 + k, rpm, True) for k, rpm in enumerate(rpm_after_return)]
        run.blade_turning = run.blade_stands = run.blade_stays_off = lambda *a: None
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


class Clock:
    """Stands in for the module time: it goes on only while the programme sleeps."""

    def __init__(self):
        self.now = 1000.0

    def monotonic(self):
        self.now += 1e-4
        return self.now

    def sleep(self, seconds):
        self.now += seconds

    def time(self):
        return self.now


class Bench:
    """Stands in for Mower: the wheels follow the last command for 0.5 s, the blade motor the lease, and STOP latches.
    Faults: deaf (STOP brings no emergency), blade_refused, blade_dead (it does not turn), blade_unknown (its reports
    are not ok), blade_runs_on (also without lease, off or in the emergency), wheels_run_on (in the emergency),
    emergency_at (of its own, s after the first command), gone_for (s without an answer or a report after SIGKILL)."""
    wheel_distance = 0.4
    stop_checked = True

    def __init__(self, clock, **faults):
        self.clock, self.faults = clock, faults
        self.presses, self.log, self.blade_reports, self.calls = [], [], [], []
        self.command, self.last_cmd_at, self.lease_until = 0.0, None, 0.0
        self.first_cmd_at = self.emergency_since = self.emergency_cause = None
        self.turned, self.gone_until = False, 0.0
        self.wheel_limit = self.max_linear_speed = m.GROUND_WHEEL_SPEED

    def snapshot(self):
        now = self.clock.now
        stop = any(start <= now < end for start, end in self.presses) and not self.faults.get("deaf")
        own = self.faults.get("emergency_at")
        own = own is not None and self.first_cmd_at is not None and now >= self.first_cmd_at + own
        if (stop or own) and self.emergency_since is None:
            self.emergency_since, self.emergency_cause = now, "STOP" if stop else "its own"
        latched = self.emergency_since is not None
        if latched:
            self.lease_until = 0.0
        driven = self.last_cmd_at is not None and now - self.last_cmd_at < 0.5
        v = self.command if driven and (not latched or self.faults.get("wheels_run_on")) else 0.0
        on = now < self.lease_until and not latched and not self.faults.get("blade_dead")
        self.turned = self.turned or on
        rpm = 2800 if on or (self.turned and self.faults.get("blade_runs_on")) else 0
        ok = not self.faults.get("blade_unknown")
        self.log.append((now, v, 0.0))
        self.blade_reports.append((now, rpm, ok))
        status = types.SimpleNamespace(stop=stop, emergency=latched, emergency_latched=latched, telemetry_ok=True,
                                       emergency_reason=4 if latched else 0, lift=False, bumper=False,
                                       blade_motor=types.SimpleNamespace(rpm=rpm, ok=ok))
        age = max(0.0, self.gone_until - now)
        return status, age, (v, 0.0), age

    def wheel_speeds(self, v, w):
        return v - w * self.wheel_distance / 2, v + w * self.wheel_distance / 2

    def clamp(self, v, w):
        return max(-self.wheel_limit, min(self.wheel_limit, v)), w

    def drive(self, v, w):
        self.command, self.last_cmd_at = self.clamp(v, w)[0], self.clock.now
        self.first_cmd_at = self.first_cmd_at or self.clock.now
        self.calls.append(("drive", self.command))

    def stop_wheels(self):
        if not (self.faults.get("wheels_run_on") and self.emergency_since):
            self.command = 0.0
        self.calls.append(("stop",))

    def set_blade(self, on, lease_s=2.0, percent=0, height_mm=0, timeout=3.0):
        self.calls.append(("blade", on))
        self.snapshot()
        good = not on or not (self.faults.get("blade_refused") or self.emergency_since)
        if good:
            self.lease_until = self.clock.now + lease_s if on else 0.0
        return types.SimpleNamespace(success=good, message="" if good else "refused")

    def latch(self, why, timeout=3.0):
        self.calls.append(("latch", why))
        if self.clock.now < self.gone_until:
            self.clock.sleep(timeout)
            return None
        self.emergency_since = self.emergency_since or self.clock.now
        return types.SimpleNamespace(success=True)

    def release(self):
        self.calls.append(("release",))
        self.emergency_since = None
        return types.SimpleNamespace(success=True, message="", code="")

    def odometry(self):
        return list(self.log)

    def blade_log(self):
        return list(self.blade_reports)

    def travelled(self, since):
        return sum(abs(v) * (b - a) for (a, v, _), (b, _, _) in zip(self.log, self.log[1:]) if a >= since)

    def tripped(self):
        # Asked all the time while the programme waits: the reports go on.
        self.snapshot()

    def set_guard(self, guard):
        pass


class Hands:
    """Stands in for Person at a mower (not a rehearsal): answers y to the questions that hold `steps`, presses in time
    and notes what it was asked, with the calls of the mower up to then."""
    fake, assume_yes, chalk = False, True, None

    def __init__(self, bench, steps):
        self.bench, self.steps, self.asked, self.acts, self.numbers = bench, steps, [], [], []

    def ask(self, text):
        self.asked.append(text)
        return self.steps in text

    def act(self, text, fake=None, hold=0.0):
        self.acts.append(text)
        self.bench.presses.clear()
        return True

    def act_later(self, text, fake=None, after=1.0, hold=1.0):
        if fake is not None:
            self.bench.presses.append((self.bench.clock.now + after, self.bench.clock.now + after + hold))

    def number(self, text):
        self.numbers.append(text)
        return self.chalk


class TestWithoutEffect(unittest.TestCase):
    """What M5, M7 and M8 do at a mower where a way to stop has no effect: the step ends, and nothing of it counts."""

    def measure(self, name, steps="", chalk=(), **faults):
        clock = Clock()
        for patch in (mock.patch.object(m, "time", clock), mock.patch("builtins.print")):
            patch.start()
            self.addCleanup(patch.stop)
        bench = Bench(clock, **faults)
        if steps == "fast":
            bench.max_linear_speed = m.FAST_WHEEL_SPEED
        args = types.SimpleNamespace(blade=True, ground=True, fast=True, repeats=1, input_wait=10.0, restart_wait=1.0)
        rec = types.SimpleNamespace(written=[], over=lambda: False)
        rec.write = lambda kind, **fields: rec.written.append((kind, fields))
        keys = types.SimpleNamespace(pressed=lambda: False)
        hands = Hands(bench, steps)
        if chalk:
            hands.assume_yes, hands.chalk = False, chalk[0]
        run = m.Measurement(args, rec, bench, hands, keys)
        run.stop_check = lambda before: True

        def signal_driver(step, sig):
            bench.calls.append(("signal", sig, bench.command))
            bench.gone_until = clock.now + faults.get("gone_for", 0.0)
            return bench.set_blade(False) and 1
        run.signal_driver = signal_driver
        run.thaw = run.wait_for_driver = lambda *a: True
        run.complete = run.run([name])
        return run

    def assert_stopped(self, run, text):
        """One finding with `text`, one more if the abort did not show; the last calls are the abort's, and neither a
        release nor a new command came."""
        self.assertFalse(run.complete)
        shown, = [fields["missing"] for kind, fields in run.rec.written if kind == "abort_shown"]
        findings = [f for f in run.findings if "NOT CONFIRMED" not in f]
        self.assertEqual((len(findings), len(run.findings)), (1, 2 if shown else 1), run.findings)
        self.assertIn(text, findings[0])
        calls = [c for c in run.mower.calls if c != ("blade", False)]
        self.assertEqual(calls[-2:], [("stop",), ("latch", "measurement aborted")])
        self.assertNotIn(("release",), run.mower.calls)

    def test_m5_ends_without_an_emergency(self):
        run = self.measure("M5", "press STOP top", deaf=True)
        self.assert_stopped(run, "no emergency within 10 s: press STOP top")
        self.assertEqual({v for kind, v in [c for c in run.mower.calls if c[0] == "drive"]}, {0.1})
        self.assertEqual(run.person.acts, [])

    def test_m5_passes_with_one(self):
        run = self.measure("M5", "press STOP top")
        self.assertTrue(run.complete, run.findings)
        self.assertEqual(run.findings, [])

    def test_m5_asks_for_nothing_while_the_wheels_turn(self):
        with mock.patch.object(Bench, "snapshot", self.rolling(Bench.snapshot)):
            run = self.measure("M5", "press STOP top", wheels_run_on=True)
        self.assert_stopped(run, "wheels turned in the emergency")
        self.assertEqual(run.person.acts, [])

    @staticmethod
    def rolling(snapshot):
        """Wheels that never stop once they turned."""
        def rolls(bench):
            if bench.first_cmd_at is not None:
                bench.last_cmd_at = bench.clock.now
            return snapshot(bench)
        return rolls

    def test_m8_fast_stays_at_the_first_speed_without_an_emergency(self):
        run = self.measure("M8", "fast", deaf=True)
        self.assert_stopped(run, "no emergency within 10 s: fast 0.40 m/s")
        self.assertEqual(max(c[1] for c in run.mower.calls if c[0] == "drive"), m.FAST_FIRST_SPEED)

    def test_m8_fast_goes_on_to_the_top_speed_with_one(self):
        run = self.measure("M8", "fast")
        self.assertEqual(run.findings, [])
        self.assertTrue(run.complete)
        self.assertEqual(max(c[1] for c in run.mower.calls if c[0] == "drive"), m.FAST_WHEEL_SPEED)

    def test_m8_an_emergency_nobody_caused_ends_it(self):
        for steps in ("then no command (driver stops)", "then the driver killed"):
            with self.subTest(steps):
                self.assert_stopped(self.measure("M8", steps, emergency_at=1.0), "an emergency nobody caused")

    def test_m8_the_chalk_line_waits_for_standing_wheels(self):
        with mock.patch.object(Bench, "snapshot", self.rolling(Bench.snapshot)):
            run = self.measure("M8", "0.3 m/s straight, press STOP", wheels_run_on=True)
        self.assert_stopped(run, "wheels turned after the stop")
        self.assertEqual((run.person.numbers, run.person.acts), ([], []))
        run = self.measure("M8", "0.3 m/s straight, press STOP")
        self.assertEqual((len(run.person.numbers), run.findings), (1, []))

    def kills(self, run):
        return [c[2] for c in run.mower.calls if c[0] == "signal"]

    def test_m8_fast_kills_the_driver_at_the_first_speed_first(self):
        run = self.measure("M8", "fast", chalk=(0.55,))
        self.assertEqual(run.findings, [])
        self.assertEqual(self.kills(run), [m.FAST_FIRST_SPEED, m.FAST_WHEEL_SPEED])
        question, = [text for text in run.person.asked if "did M4" in text]
        self.assertLess(run.person.asked.index(question),
                        min(i for i, text in enumerate(run.person.asked) if "then the driver killed;" in text))
        for text in run.person.asked:
            if "then the driver killed;" in text:
                self.assertIn("press STOP", text)

    def test_m8_fast_ends_after_a_kill_that_went_too_far(self):
        for chalk in (0.81, None, float("nan")):
            with self.subTest(chalk):
                run = self.measure("M8", "fast", chalk=(chalk,))
                self.assertEqual(self.kills(run), [m.FAST_FIRST_SPEED])
                finding, = run.findings
                self.assertIn("at the chalk line, limit 0.80 m", finding)
                self.assertEqual(run.mower.calls[-1], ("latch", "measurement aborted"))

    def test_m8_fast_kills_nothing_without_the_slower_runs(self):
        with mock.patch.object(Hands, "ask", lambda hands, text: "did M4" not in text):
            run = self.measure("M8", "fast")
        self.assertEqual((self.kills(run), run.findings, run.complete), ([], [], True))

    def test_an_abort_tells_what_it_did_not_reach(self):
        for gone_for, seconds, missing in ((0.0, 1.0, []), (4.0, 6.0, []),
                                           (60.0, 12.0, ["the emergency is not shown latched",
                                                         "the wheels are not shown standing"])):
            with self.subTest(gone_for):
                run = self.measure("M8", "nothing")
                bench = run.mower
                bench.gone_until = bench.clock.now + gone_for
                since = bench.clock.now
                run.safe_stop("test")
                self.assertLess(bench.clock.now - since, seconds)
                shown, = [fields["missing"] for kind, fields in run.rec.written if kind == "abort_shown"]
                self.assertEqual(shown, missing)
                self.assertEqual(["NOT CONFIRMED" in f and "Press STOP now" in f for f in run.findings],
                                 [True] if missing else [])
                # Back in time it takes the latch of a later attempt.
                self.assertEqual(run.latched(), not missing)

    def test_an_abort_with_a_blade_that_runs_on_says_so(self):
        run = self.measure("M7", "then off", blade_runs_on=True)
        self.assertIn("the blade motor is not shown standing", run.findings[-1])

    def test_m7_every_item_says_disc_off_and_passes(self):
        run = self.measure("M7")
        self.assertEqual(run.findings, [])
        self.assertTrue(run.complete)
        self.assertEqual(len(run.person.asked), 7)
        self.assertTrue(all("disc OFF" in text for text in run.person.asked))

    def test_m7_ends_without_an_emergency(self):
        run = self.measure("M7", "press STOP top", deaf=True)
        self.assert_stopped(run, "no emergency within 10 s: blade motor on, press STOP top")
        self.assertEqual(run.mower.blade_reports[-1][1], 0)

    def test_m7_ends_with_a_refused_request(self):
        self.assert_stopped(self.measure("M7", "then off", blade_refused=True), "hw/blade refused: refused")

    def test_m7_proves_nothing_with_a_motor_that_stands_or_does_not_report(self):
        for fault, rpm in (("blade_dead", 0), ("blade_unknown", None)):
            with self.subTest(fault):
                self.assert_stopped(self.measure("M7", "press STOP top", **{fault: True}),
                                    f"the blade motor reports {rpm} rpm")

    def test_m7_ends_with_a_motor_that_runs_on(self):
        for steps in ("then off", "the lease runs out", "press STOP top", "driver frozen", "driver killed"):
            with self.subTest(steps):
                run = self.measure("M7", steps, blade_runs_on=True)
                self.assert_stopped(run, "the blade motor reports 2800 rpm 5 s after")
                # Nobody is asked to do or confirm anything before the stops went out.
                self.assertEqual(run.person.acts, [])


class TestTheWayToStandstill(unittest.TestCase):
    """Stops, blade off and latch go out whatever else fails."""

    def measurement(self, **broken):
        calls = []

        def step(name):
            def call(*a, **fields):
                calls.append(name)
                if name in broken:
                    raise broken[name]
            return call
        mower = types.SimpleNamespace(stop_wheels=step("stop"), set_blade=step("blade"), latch=step("latch"))
        rec = types.SimpleNamespace(write=lambda kind, **fields: step("write")())
        run = m.Measurement(None, rec, mower, None, None)
        run.blade_used = True
        run.confirm_stop = step("confirm")
        return run, calls

    def test_an_error_in_one_keeps_none_of_the_others(self):
        for name, error in (("stop", RuntimeError("no publisher")), ("blade", KeyboardInterrupt()),
                            ("latch", OSError(5, "input/output")), ("write", OSError(28, "no space"))):
            with self.subTest(name), mock.patch("builtins.print"):
                run, calls = self.measurement(**{name: error})
                run.safe_stop("test")
                self.assertEqual(calls, ["stop", "blade", "latch", "write", "confirm"])

    def test_a_lost_terminal_keeps_none(self):
        run, calls = self.measurement()
        with mock.patch("builtins.print", side_effect=OSError(5, "input/output")):
            run.safe_stop("test")
        self.assertEqual(calls[:3], ["stop", "blade", "latch"])

    def test_a_full_disk_ends_the_recording_not_the_programme(self):
        with tempfile.TemporaryDirectory() as folder:
            rec = m.Recorder(os.path.join(folder, "r.jsonl"), 10000, 60.0, 1)
            rec.write("mark", step="M5")
            self.assertFalse(rec.over())
            rec.file.close()
            rec.file = open("/dev/full", "w")
            rec.write("cmd", v=0.1, w=0.0)
            self.assertTrue(rec.over())
            self.assertIn("28", rec.error)
            rec.write("cmd", v=0.0, w=0.0)
            m.attempt(rec.close)

    def test_an_error_in_a_step_stops_and_latches(self):
        calls = []
        mower = mock.MagicMock()
        mower.stop_wheels.side_effect = lambda: calls.append("stop")
        mower.latch.side_effect = lambda why, timeout: calls.append("latch")
        mower.snapshot.return_value = (None, 0.0, (0.0, 0.0), 0.0)
        mower.wheel_speeds.return_value = (0.0, 0.0)
        with tempfile.TemporaryDirectory() as folder, mock.patch("builtins.print"), \
                mock.patch.multiple(m, start_ros=mock.DEFAULT, Keys=mock.DEFAULT, Mower=lambda *a: mower,
                                    start_refusal=lambda *a: None, ABORT_CONFIRM_S=0.0), \
                mock.patch.object(m.rclpy, "shutdown"), \
                mock.patch.object(m.Measurement, "run", side_effect=ZeroDivisionError("a bug")):
            with self.assertRaises(ZeroDivisionError):
                m.main(["--steps", "M3", "--record-dir", folder])
        self.assertEqual(calls, ["stop", "latch", "stop"])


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
