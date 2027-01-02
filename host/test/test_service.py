"""Tests of the service of mowbite-host: its RPC, the state of the OS, the health probe, and over a private mosquitto
(when installed) the statuses, the last will and an answer to a response topic.

  python3 -I host/test/test_service.py
"""
import array
import hashlib
import hmac
import json
import os
import shutil
import socket
import sys
import tempfile
import threading
import time
import unittest
import wave
from contextlib import redirect_stdout
from io import BytesIO, StringIO

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), ".."))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "boot"))
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from mowbite_host import Refused, auth, cellular, files, gesture, installer, kernel, main, os_state, probe  # noqa: E402
from mowbite_host import leaving, service, updater, wifi  # noqa: E402
from mowbite_host import paths as paths_mod  # noqa: E402
from mowbite_host.command import nmcli_fields  # noqa: E402
from mowbite_host.broker import Message  # noqa: E402
import support  # noqa: E402
from test_components import X, ComponentBase  # noqa: E402
from test_kernel_update import FakeTron  # noqa: E402
from test_updater import A, B, Base  # noqa: E402


class Published:
    def __init__(self):
        self.sent = []

    def __call__(self, topic, text, retain, correlation=None):
        # An empty message takes a retained one away.
        self.sent.append((topic, json.loads(text) if text else None, retain, correlation))
        return True

    def last(self, topic):
        for sent in reversed(self.sent):
            if sent[0] == topic:
                return sent
        return None


class HostBase(Base):
    def setUp(self):
        super().setUp()
        self.published = Published()
        self.watch = os_state.OsWatch(self.paths, self.fake, self.updater)
        self.host = service.Host(self.paths, self.updater, self.watch, self.fake, self.published)
        self.updater.on_change = self.host.update_changed

    def ask(self, method, params=None, call_id="1", response_topic=None, correlation=None, retained=False):
        request = {"jsonrpc": "2.0", "id": call_id, "method": method}
        if params is not None:
            request["params"] = params
        self.published.sent.clear()
        self.host.on_request(Message("rpc/request", json.dumps(request).encode(), retained, response_topic,
                                     correlation))
        while not self.host.requests.empty():
            self.host.handle(*self.host.requests.get())
        answers = [s for s in self.published.sent if s[0].startswith("rpc/response")]
        return answers

    def answer(self, method, params=None):
        answers = self.ask(method, params)
        self.assertEqual(len(answers), 1)
        return answers[0][1]

    def install(self, rev=A):
        self.bundle(rev)
        self.updater.check()
        self.assertEqual(self.run_update("os")["result"], "installed")


class RemoteTest(HostBase):
    """What the bridge hands on of rpc/remote, after it took out what goes only at home."""

    def remote(self, method, to="rpc/remote/phone/response", call_id="1", correlation=None, retained=False, **more):
        call = {"request": {"jsonrpc": "2.0", "id": call_id, "method": method, **more}, "response_topic": to}
        return self.raw(json.dumps(call).encode(), correlation, retained)

    def raw(self, payload, correlation=None, retained=False):
        self.published.sent.clear()
        self.host.on_message(Message(service.REMOTE_CALL, payload, retained, None, correlation))
        while not self.host.requests.empty():
            self.host.handle(*self.host.requests.get())
        return [s for s in self.published.sent if s[0].startswith("rpc/")]

    def test_the_answer_goes_back_the_same_way(self):
        for to in ("rpc/remote/phone/response", "rpc/remote/d-abcdefghij/response/call-1"):
            (topic, answer, retain, correlation), = self.remote("update.status", to, correlation=b"c1")
            self.assertEqual((topic, retain, correlation), (to, False, b"c1"))
            self.assertEqual((answer["id"], answer["result"]["phase"]), ("1", "idle"))
        self.assertEqual(self.remote("update.status", params=[1])[0][1]["error"]["data"]["reason"], "INVALID")
        self.assertEqual(self.remote("update.status", call_id=None), [])
        self.assertEqual(len(self.remote("update.status", "rpc/remote/phone/response/x", call_id=None)), 1)

    def test_nothing_else_is_answered(self):
        self.assertEqual(self.remote("mowing.start"), [])
        self.assertEqual(self.remote("update.status", retained=True), [])
        self.assertEqual(self.remote("update.status", correlation=b"x" * 1025), [])
        for to in (None, 5, "rpc/response", "rpc/response/a", "robot_state/json", "rpc/remote/a/b/response",
                   "rpc/remote/+/response", "rpc/remote/a/request", "rpc/remote/a/response/", "rpc/app/a/response"):
            self.assertEqual(self.remote("update.status", to), [], to)
        for payload in (b"{", b"\xff", b"[]", b"5", b'{"request": 5}', b'{"request": {"method": "update.status"}}',
                        b"[" * 100000):
            self.assertEqual(self.raw(payload), [], payload[:40])

    # A new WLAN is kept once someone reached the mower over it; from away it may be the modem.
    def test_a_call_from_away_tells_nothing_about_the_wlan(self):
        reached = []
        self.host.wifi.reached = lambda: reached.append(1)
        self.assertEqual(len(self.remote("update.status")), 1)
        self.assertEqual(reached, [])
        self.host.auth = auth.Auth(self.paths, None, at_rest=lambda: None, quiet=lambda: False, info=lambda: {})
        self.host.auth.mode = "login"
        request = json.dumps({"method": "auth.start", "client": "phone"}).encode()
        self.host.on_message(Message(auth.REMOTE_REQUEST, request, False))
        self.assertEqual((reached, self.host.requests.qsize()), ([], 1))
        self.host.on_message(Message(auth.REQUEST, request, False))
        self.assertEqual((reached, self.host.requests.qsize()), ([1], 2))


class RequestTest(HostBase):
    def test_only_its_methods_and_each_once(self):
        self.assertEqual(self.ask("rpc.methods"), [])
        self.assertEqual(self.ask("update.statusx"), [])
        self.assertEqual(len(self.ask("update.status")), 1)
        # Kept by the broker from earlier: never.
        self.assertEqual(self.ask("update.status", retained=True), [])

    def test_answer_goes_where_the_request_wants_it(self):
        topic, answer, retain, correlation = self.ask("update.status", response_topic="rpc/response/app-1",
                                                      correlation=b"c1")[0]
        self.assertEqual((topic, retain, correlation), ("rpc/response/app-1", False, b"c1"))
        self.assertEqual(answer["id"], "1")
        # The bridge refuses these: the host stays silent.
        self.assertEqual(self.ask("update.status", response_topic="robot_state/json"), [])
        self.assertEqual(self.ask("update.status", response_topic="rpc/response/app-1", correlation=b"x" * 1025), [])

    def test_unreadable_requests_are_dropped(self):
        for payload in (b"{", b"\xff", b"[" * 100000):
            self.host.on_request(Message("rpc/request", payload, False))
        self.assertTrue(self.host.requests.empty())

    def test_without_id_only_to_a_response_topic(self):
        self.assertEqual(self.ask("update.status", call_id=None), [])
        self.assertEqual(len(self.ask("update.status", call_id=None, response_topic="rpc/response/a")), 1)

    # As the bridge: an empty list is a call without arguments, any other list is wrong.
    def test_params_an_empty_list_is_none(self):
        self.assertEqual(self.answer("update.status", [])["result"]["phase"], "idle")
        self.assertEqual(self.answer("update.status", [1])["error"]["data"]["reason"], "INVALID")

    def test_status_and_app_version(self):
        answer = self.answer("update.status", {"app_version": "1.5.0"})
        self.assertEqual(answer["result"]["phase"], "idle")
        self.assertEqual(answer["result"]["components"][0]["id"], "os")
        self.assertEqual(self.updater.state["app_version"], "1.5.0")

    def test_only_an_app_version_that_compares_is_kept(self):
        self.answer("update.status", {"app_version": "1.5.0-beta.2"})
        for bad in ("latest", "", "1." * 40 + "0", "1.5.0-" + "x" * 60):
            self.assertIn("result", self.answer("update.status", {"app_version": bad}))
            self.updater.remember_app(bad)
        self.assertEqual(self.updater.state["app_version"], "1.5.0-beta.2")

    def test_a_stored_app_version_that_is_no_version_is_dropped(self):
        os.makedirs(self.paths.var, exist_ok=True)
        for stored, kept in (("1.5.0", "1.5.0"), ("x" * 65, None), ("latest", None), (5, None)):
            files.write_json(self.paths.state, {"app_version": stored})
            again = updater.Updater(self.paths, self.fake, None, None, self.fake)
            self.assertEqual(again.state["app_version"], kept, stored)

    def test_refusals_name_their_reason(self):
        error = self.answer("update.start", {"component": "os"})["error"]
        self.assertEqual((error["code"], error["data"]), (-32600, {"event": "UPDATE_REFUSED", "reason": "NO_NEWER",
                                                                    "message": error["message"]}))
        self.bundle(A)
        self.updater.check()
        error = self.answer("update.start", {"component": "os", "revision": "fffffff"})["error"]
        self.assertEqual(error["data"]["reason"], "UNKNOWN_REVISION")
        self.assertEqual(self.answer("update.abort")["error"]["data"]["reason"], "NOT_UPDATING")
        self.assertEqual(self.answer("update.rollback", {"component": "os"})["error"]["data"]["reason"],
                         "NO_PREVIOUS")
        for method, params in (("update.start", {"component": "camera"}), ("update.start", {}),
                               ("update.start", [1]), ("update.set_auto", {"from": "25:00"}),
                               ("update.set_auto", {"enabled": "yes"}),
                               ("update.start", {"component": "os", "reset_jobs": True}),
                               ("update.rollback", {"component": "app", "reset_jobs": True}),
                               ("update.rollback", {"component": "os", "reset_jobs": "yes"}),
                               ("update.start", {"component": "planner"}),
                               ("update.rollback", {"component": "planner"})):
            error = self.answer(method, params)["error"]
            self.assertEqual((error["code"], error["data"]["reason"]), (-32602, "INVALID"), (method, params))

    def test_start_check_and_auto(self):
        self.bundle(A)
        result = self.answer("update.check")["result"]
        self.assertEqual(result["components"][0]["available"]["revision"], A)
        self.assertEqual(self.answer("update.news", {"component": "os"})["result"],
                         {"component": "os", "revision": A, "news": []})
        self.assertEqual(self.answer("update.news")["error"]["code"], -32602)
        result = self.answer("update.set_auto", {"enabled": True, "from": "01:00"})["result"]
        self.assertEqual(result["auto"], {"enabled": True, "from": "01:00", "to": "05:00"})
        self.answer("update.start", {"component": "os", "app_version": "1.4.0"})
        self.assertEqual(self.updater.join()["result"], "installed")
        status = self.published.last(service.UPDATE_STATUS)
        self.assertEqual((status[1]["phase"], status[2]), ("idle", True))
        self.assertEqual(status[1]["last"]["revision"], A)


class ComponentsTest(ComponentBase, HostBase):
    def test_three_components(self):
        components = self.answer("update.status")["result"]["components"]
        self.assertEqual([(c["id"], c["name"]) for c in components],
                         [("os", "MowBite OS"), ("app", "MowBite App"), ("host", "MowBite Host")])
        self.assertEqual([c.get("source") for c in components], [None, "bundled", None])

    def test_rollback_of_each_component(self):
        self.installed("os", A)
        self.installed("app", X)
        self.assertEqual(self.answer("update.rollback", {"component": "app", "revision": X})["error"]["data"]["reason"],
                         "UNKNOWN_REVISION")
        self.assertIn("result", self.answer("update.rollback", {"component": "app"}))
        last = self.updater.join()
        self.assertEqual((last["result"], last["component"], last["revision"]), ("installed", "app", None))
        self.assertEqual(self.published.last(service.UPDATE_STATUS)[1]["components"][1]["source"], "bundled")


class RestartTest(HostBase):
    def restart(self):
        return self.answer("host.restart_os")

    def test_stopped_always(self):
        self.install()
        self.fake.stop()
        self.fake.session(emergency=True)
        self.assertEqual(self.restart()["result"]["state"], "running")
        self.assertTrue(self.fake.running)

    def test_running_only_in_idle_without_emergency(self):
        self.install()
        self.assertEqual(self.restart()["result"]["state"], "running")
        self.fake.session(state="MOWING")
        self.assertEqual(self.restart()["error"]["data"]["reason"], "BUSY")
        self.fake.session(emergency=True)
        self.assertEqual(self.restart()["error"]["data"]["reason"], "EMERGENCY")
        self.fake.session()
        files.write_json(self.paths.restart_hold, {"cause": "OS_CRASH"})
        self.assertEqual(self.restart()["error"]["data"]["reason"], "EMERGENCY")

    def test_down_or_halted_always(self):
        self.install()
        self.fake.session(emergency=True)
        files.write_json(self.paths.exit_note, {"t": time.time(), "restart": 3, "down": True})
        self.assertEqual(self.watch.read()["state"], "down")
        self.assertIsNone(self.restart().get("error"))
        # The start by hand removes the note; the fake does not.
        os.remove(self.paths.exit_note)
        self.fake.session(emergency=True)
        self.write(self.paths.halt, "MOWBITE_OS_HALT reason=SCHEMA_NEWER data_schema=3 image_schema=2 Newer.\n")
        self.assertEqual(self.watch.read()["state"], "halted")
        self.assertIsNone(self.restart().get("error"))

    def test_never_during_an_update(self):
        self.install()
        self.fake.grant = False
        self.updater.gate_wait = 30
        self.bundle(B)
        self.updater.check()
        self.updater.start("os")
        time.sleep(0.3)
        self.assertEqual(self.restart()["error"]["data"]["reason"], "HOLD")
        self.updater.abort()
        self.updater.join()


class HardwareTest(HostBase):
    def conf(self):
        with open(self.paths.env_files[-1]) as f:
            return f.read()

    def test_on_writes_os_conf_and_restarts(self):
        self.install()
        os.makedirs(os.path.dirname(self.paths.env_files[-1]), exist_ok=True)
        self.write(self.paths.env_files[0], "MOWBITE_HARDWARE=false\n")
        self.write(self.paths.env_files[-1], "# kept\n#MOWBITE_HARDWARE=true\nMOWBITE_REAR=on\n")
        self.fake.stop()
        answer = self.answer("host.hardware", {"on": True})
        self.assertEqual(answer["result"]["state"], "running", answer)
        self.assertTrue(self.fake.running)
        self.assertEqual(self.conf(), "# kept\n#MOWBITE_HARDWARE=true\nMOWBITE_REAR=on\nMOWBITE_HARDWARE=true\n")
        self.assertTrue(self.published.last(service.HOST_STATUS)[1]["hardware"])
        # Off again: the line takes the new value, a second one of the key goes.
        self.write(self.paths.env_files[-1], "MOWBITE_HARDWARE=true\nMOWBITE_HARDWARE=read\n")
        self.assertIn("result", self.answer("host.hardware", {"on": False}))
        self.assertEqual(self.conf(), "MOWBITE_HARDWARE=false\n")
        self.assertFalse(self.published.last(service.HOST_STATUS)[1]["hardware"])

    def test_the_rule_of_the_restart_and_its_params(self):
        self.install()
        os.makedirs(os.path.dirname(self.paths.env_files[-1]), exist_ok=True)
        self.assertEqual(self.answer("host.hardware", {"on": "yes"})["error"]["data"]["reason"], "INVALID")
        self.assertEqual(self.answer("host.hardware")["error"]["data"]["reason"], "INVALID")
        self.fake.session(state="MOWING")
        self.assertEqual(self.answer("host.hardware", {"on": True})["error"]["data"]["reason"], "BUSY")
        # Refused before anything is written.
        self.assertNotIn("MOWBITE_HARDWARE", files.read_env(self.paths.env_files[-1]) or {})
        # With the drivers on an emergency refuses as for host.restart_os.
        self.fake.session(emergency=True)
        self.assertEqual(self.answer("host.hardware", {"on": False})["error"]["data"]["reason"], "EMERGENCY")
        self.assertEqual(self.answer("host.hardware", {"on": True})["error"]["data"]["reason"], "EMERGENCY")

    def test_without_drivers_their_missing_inputs_do_not_hold_it(self):
        self.install()
        self.write(self.paths.env_files[0], "MOWBITE_HARDWARE=false\n")
        os.makedirs(os.path.dirname(self.paths.env_files[-1]), exist_ok=True)
        # The OS without drivers: IDLE with the emergency of the inputs that never came.
        self.fake.session(emergency=True)
        self.assertEqual(self.answer("host.hardware", {"on": False})["error"]["data"]["reason"], "EMERGENCY")
        self.assertEqual(self.answer("host.hardware", {"on": True})["result"]["state"], "running")
        self.assertEqual(files.read_env(self.paths.env_files[-1]),
                         {"MOWBITE_OS_CHANNEL": "stable", "MOWBITE_HARDWARE": "true"})
        # Not while it does anything else, and not past the restart hold.
        self.write(self.paths.env_files[-1], "MOWBITE_HARDWARE=false\n")
        self.fake.session(state="RECORDING", emergency=True)
        self.assertEqual(self.answer("host.hardware", {"on": True})["error"]["data"]["reason"], "EMERGENCY")
        self.fake.session(emergency=True)
        files.write_json(self.paths.restart_hold, {"cause": "OS_CRASH"})
        self.assertEqual(self.answer("host.hardware", {"on": True})["error"]["data"]["reason"], "EMERGENCY")


class OsStateTest(HostBase):
    def read(self):
        return self.watch.read()

    def test_states(self):
        self.assertEqual(self.read()["state"], "stopped")
        self.install()
        os_now = self.read()
        self.assertEqual((os_now["state"], os_now["reason"], os_now["revision"], os_now["restarts"]),
                         ("running", None, A, 0))
        # Written before this start of the service: still starting.
        self.fake.started = int(time.time()) + 5
        self.assertEqual(self.read()["state"], "starting")
        self.fake.started = int(time.time())
        self.write(self.paths.halt, "MOWBITE_OS_HALT reason=DATA_NO_SPACE data_schema=3 image_schema=3 No room.\n")
        self.assertEqual((self.read()["state"], self.read()["reason"]), ("halted", "DATA_NO_SPACE"))
        os.remove(self.paths.halt)
        self.fake.show = lambda: ("failed", 1, None)
        self.assertEqual((self.read()["state"], self.read()["reason"]), ("down", "CRASH_LOOP"))
        self.fake.show = lambda: ("activating", 1, None)
        self.assertEqual(self.read()["state"], "starting")
        # An unreadable state of the service is not a stopped OS.
        self.fake.show = lambda: ("unknown", None, None)
        self.assertEqual(self.read()["state"], "starting")

    def test_since_changes_with_the_state(self):
        self.fake.show = lambda: ("inactive", 1000, None)
        self.assertEqual(self.read()["since"], 1000)
        self.fake.show = type(self.fake).show.__get__(self.fake)
        self.install()
        self.assertGreater(self.read()["since"], 1000)

    def test_crashes_restarts_and_stalled(self):
        self.install()
        now = time.time()
        stalled = {"node": "mowbite_bridge", "seconds": 10.2, "limit": 10.0}
        files.write_json(self.paths.exit_note, {"t": now, "restart": 2, "exit_code": -9, "stalled": stalled,
                                                "down": False, "stable_s": 600})
        os_now = self.read()
        self.assertEqual((os_now["state"], os_now["restarts"], os_now["last_crash"], os_now["stalled"]),
                         ("running", 2, int(now), stalled))
        # The same end counts once.
        self.read()
        entry = self.updater.status()["components"][0]
        self.assertEqual(entry["crashes_since_install"], 1)
        # After a stable run the count is 0 again, the last crash stays.
        files.write_json(self.paths.exit_note, {"t": now - 700, "restart": 2, "stable_s": 600})
        self.assertEqual(self.watch.read(now)["restarts"], 0)
        files.write_json(self.paths.exit_note, {"t": now + 1, "restart": 3, "down": True, "stalled": None})
        os_now = self.read()
        self.assertEqual((os_now["state"], os_now["reason"], os_now["restarts"], os_now["stalled"]),
                         ("down", "CRASH_LOOP", 3, None))
        self.assertEqual(self.updater.status()["components"][0]["crashes_since_install"], 2)

    def test_updating_while_it_switches(self):
        self.install()
        for component, state in (("os", "updating"), ("app", "running")):
            self.updater._phase = {**self.updater._phase, "phase": "checking", "component": component}
            self.assertEqual(self.read()["state"], state)

    def test_host_status_on_change_and_connect(self):
        self.host.look()
        self.host.look()
        sent = [s for s in self.published.sent if s[0] == service.HOST_STATUS]
        self.assertEqual(len(sent), 1)
        status = sent[0][1]
        self.assertEqual((status["schema"], status["online"], status["methods"], sent[0][2]),
                         (1, True, list(service.METHODS), True))
        self.assertEqual(set(status["os"]), {"state", "reason", "since", "restarts", "last_crash", "revision",
                                             "stalled"})
        self.published.sent.clear()
        self.host.connected()
        self.assertEqual([s[0] for s in self.published.sent], [service.HOST_STATUS, service.HOST_FIRMWARE,
                                                                service.UPDATE_STATUS])

    # A disk that takes no writes: the step is logged once and the crash still counts, the host goes on.
    def test_failing_step_does_not_end_the_host(self):
        calls = []

        def fail():
            calls.append(1)
            raise OSError(30, "Read-only file system")
        self.host._step("check", fail)
        self.host._step("check", fail)
        self.assertEqual(len(calls), 2)
        self.assertEqual(self.host._complaints, {"check": "OSError: [Errno 30] Read-only file system"})
        self.host._step("check", lambda: None)
        self.assertEqual(self.host._complaints, {})
        self.updater._save = fail
        self.updater.note_crash("os", 5)
        self.assertEqual(self.updater.last_crash("os"), 5)


class FakeRpc:
    def __init__(self):
        self.answers = {"rpc.methods": ["system.hold", "rpc.methods"], "system.info": {"api": 14}}

    def call(self, method, params=None):
        return self.answers.get(method)


class Commands:
    """command.run of the tests: handlers by the first words of argv, each (code, stdout, stderr) or a callable of
    argv; every call is kept. A program without a handler is not there."""

    def __init__(self):
        self.calls = []
        self.inputs = []
        self.handlers = {}

    def on(self, words, answer):
        self.handlers[tuple(words)] = answer

    def __call__(self, argv, timeout=30, input=None):  # noqa: A002 - as command.run
        self.calls.append(list(argv))
        self.inputs.append(input)
        for length in range(len(argv), 0, -1):
            answer = self.handlers.get(tuple(argv[:length]))
            if answer is not None:
                return answer(argv) if callable(answer) else answer
        raise FileNotFoundError(argv[0])

    def ran(self, *words):
        return [call for call in self.calls if call[:len(words)] == list(words)]


class CallsBase(HostBase):
    def setUp(self):
        super().setUp()
        self.commands = Commands()
        self.host = service.Host(self.paths, self.updater, self.watch, self.fake, self.published, self.commands)


class ConfirmStartTest(CallsBase):
    def setUp(self):
        super().setUp()
        self.install()
        self.write(self.paths.trial, "")
        self.commands.on([self.paths.trial_tool, "ssh"], (0, "", ""))
        self.commands.on([self.paths.trial_tool, "end"], lambda argv: (os.remove(self.paths.trial), (0, "", ""))[1])
        self.commands.on(["systemctl", "--failed"], (0, "", ""))
        self.commands.on(["nmcli"], (0, "ethernet:unavailable\nwifi:connected\nloopback:unmanaged\n", ""))

    def confirm(self):
        return self.answer("host.confirm_start")

    def test_without_a_trial_period_nothing_to_do(self):
        os.remove(self.paths.trial)
        self.assertEqual(self.confirm()["result"], {"trial": False})
        self.assertEqual(self.commands.calls, [])

    def test_a_good_start_ends_it(self):
        self.assertTrue(self.host.host_status()["trial"])
        self.assertEqual(self.confirm()["result"], {"trial": False})
        self.assertEqual(len(self.commands.ran(self.paths.trial_tool, "ssh")), 1)
        self.assertEqual(len(self.commands.ran(self.paths.trial_tool, "end")), 1)
        self.assertFalse(self.published.last(service.HOST_STATUS)[1]["trial"])

    # A bad start does not count as reaching the mower: asked again and again it still goes back on its own.
    def test_a_bad_start_is_not_counted(self):
        self.commands.on(["systemctl", "--failed"], (0, "mowbite-unpack.service loaded failed failed Pack\n"
                                                        "tron-hwinit.service loaded failed failed Tron\n", ""))
        self.commands.on(["nmcli"], (0, "wifi:disconnected\n", ""))
        self.fake.stop()
        for _ in range(3):
            error = self.confirm()["error"]["data"]
        self.assertEqual(error["reason"], "START_NOT_OK")
        for part in ("mowbite-unpack.service", "tron-hwinit.service", "no WLAN connection", "MowBite OS is stopped"):
            self.assertIn(part, error["message"])
        self.assertEqual(self.commands.ran(self.paths.trial_tool, "ssh"), [])
        self.assertEqual(self.commands.ran(self.paths.trial_tool, "end"), [])
        self.assertTrue(os.path.exists(self.paths.trial))

    # Only the units that put the pack in place count; another failed one is a note.
    def test_a_failed_camera_unit_is_a_note(self):
        self.commands.on(["systemctl", "--failed"], (0, "mowbite-tron-stereo-gain.service loaded failed failed S\n",
                                                        ""))
        self.assertEqual(self.confirm()["result"],
                         {"trial": False, "notes": ["failed: mowbite-tron-stereo-gain.service"]})
        self.assertEqual(len(self.commands.ran(self.paths.trial_tool, "ssh")), 1)

    # The installer proves it talks to the mower it wrote: HMAC of its challenge under the id of the pack.
    def test_proof_of_the_mower(self):
        challenge = "ab" * 16
        self.assertNotIn("proof", self.answer("host.confirm_start", {"challenge": challenge})["result"])
        self.write(self.paths.install_id, "00112233445566778899aabbccddeeff\n")
        result = self.answer("host.confirm_start", {"challenge": challenge})["result"]
        want = hmac.new(b"00112233445566778899aabbccddeeff", challenge.encode(), hashlib.sha256).hexdigest()
        self.assertEqual(result, {"trial": False, "proof": want})
        self.assertEqual(self.confirm()["result"], {"trial": False})
        for bad in ("ab", "x" * 32, 5):
            reason = self.answer("host.confirm_start", {"challenge": bad})["error"]["data"]["reason"]
            self.assertEqual(reason, "INVALID", bad)

    # While the first installation runs the period stands still, but the boot counts as not confirmed.
    def test_waits_for_the_first_installation(self):
        self.commands.on([self.paths.trial_tool, "hold"], (0, "", ""))
        self.updater.state["first"] = True
        self.assertEqual(self.confirm()["error"]["data"]["reason"], "BUSY")
        self.assertEqual(len(self.commands.ran(self.paths.trial_tool, "hold")), 1)
        self.assertEqual(self.commands.ran(self.paths.trial_tool, "ssh"), [])

    def test_a_rootfs_without_the_tool(self):
        del self.commands.handlers[(self.paths.trial_tool, "ssh")]
        self.assertEqual(self.confirm()["error"]["data"]["reason"], "INTERNAL")


class TrialHoldTest(CallsBase):
    def setUp(self):
        super().setUp()
        self.install()
        self.write(self.paths.trial, "")
        for verb in ("hold", "again"):
            self.commands.on([self.paths.trial_tool, verb], (0, "", ""))

    def ran(self, verb):
        return len(self.commands.ran(self.paths.trial_tool, verb))

    # Also without an installer at the PC that asks host.confirm_start.
    def test_held_while_the_first_installation_runs(self):
        self.updater.state["first"] = True
        self.host._hold_trial()
        self.host._hold_trial()
        self.assertEqual(self.ran("hold"), 1)
        self.host._trial_held -= service.HOLD_EVERY
        self.host._hold_trial()
        self.assertEqual((self.ran("hold"), self.ran("again")), (2, 0))

    def test_runs_again_when_the_first_installation_ends_without_an_os(self):
        self.updater.state["first"] = True
        self.host._hold_trial()
        self.fake.stop()
        self.updater.state["first"] = False
        self.host._hold_trial()
        self.host._hold_trial()
        self.assertEqual(self.ran("again"), 1)

    # The installer confirms a running OS; until then the tool lets the hold go by itself.
    def test_stays_held_when_the_os_runs(self):
        self.updater.state["first"] = True
        self.host._hold_trial()
        self.updater.state["first"] = False
        self.host._hold_trial()
        self.assertEqual((self.ran("hold"), self.ran("again")), (1, 0))

    def test_nothing_without_a_trial_period_or_a_first_installation(self):
        self.host._hold_trial()
        os.remove(self.paths.trial)
        self.updater.state["first"] = True
        self.host._hold_trial()
        self.assertEqual(self.commands.calls, [])

    # A rootfs whose tool knows no hold: one complaint, the next try a minute later.
    def test_an_old_tool(self):
        self.commands.on([self.paths.trial_tool, "hold"], (2, "", "usage"))
        self.updater.state["first"] = True
        out = StringIO()
        with redirect_stdout(out):
            for _ in range(3):
                self.host._step("trial", self.host._hold_trial)
        self.assertEqual(self.ran("hold"), 1)
        self.assertIn("the trial period was not held", out.getvalue())


class UsbModeTest(CallsBase):
    def setUp(self):
        super().setUp()
        self.install()
        self.write(self.paths.device_tree, "airseekers,tron\0rockchip,rk3588\0")
        self.write(self.paths.env_files[1], "MOWBITE_PLATFORM=tron\n")
        self.commands.on(list(service.LOADER_REBOOT), (0, "", ""))
        # Holds of the update before.
        self.fake.holds.clear()
        self.after = service.REBOOT_AFTER
        service.REBOOT_AFTER = 0.05

    def tearDown(self):
        service.REBOOT_AFTER = self.after
        super().tearDown()

    def usb(self):
        return self.answer("host.usb_mode")

    def rebooted(self):
        time.sleep(0.3)
        return self.commands.ran(*service.LOADER_REBOOT) != []

    def test_idle_with_the_hold_also_off_the_contacts(self):
        self.fake.session(charging=False)
        self.assertEqual(self.usb()["result"], {"rebooting": True})
        self.assertTrue(self.rebooted())
        self.assertTrue(os.path.exists(self.paths.hold))
        self.assertEqual(self.answer("update.status")["error"]["data"]["reason"], "BUSY")

    def test_a_stopped_os_needs_no_hold(self):
        self.fake.stop()
        self.assertEqual(self.usb()["result"], {"rebooting": True})
        self.assertTrue(self.rebooted())
        self.assertEqual(self.fake.holds, [])

    def test_refused_while_it_works_or_without_the_hold(self):
        for session, reason in (({"state": "MOWING"}, "BUSY"), ({"emergency": True}, "EMERGENCY")):
            self.fake.session(**session)
            self.assertEqual(self.usb()["error"]["data"]["reason"], reason)
        self.fake.session()
        self.fake.grant = False
        self.assertEqual(self.usb()["error"]["data"]["reason"], "NO_HOLD")
        self.assertFalse(self.rebooted())
        self.assertFalse(self.host.rebooting)

    # An update that waits at its gate (here for the charging contacts) gives way; the owner wants the USB mode.
    def test_an_update_at_its_gate_gives_way(self):
        self.fake.session(charging=False)
        self.updater.gate_wait = 30
        self.bundle(B)
        self.updater.check()
        self.updater.start("os")
        time.sleep(0.3)
        self.assertEqual(self.usb()["result"], {"rebooting": True})
        self.assertEqual(self.updater.state["last"]["result"], "aborted")
        self.assertTrue(self.rebooted())

    def test_not_during_a_switch(self):
        self.updater._working = True
        self.updater._phase = {**self.updater._phase, "phase": "switching", "component": "os"}
        try:
            self.assertEqual(self.usb()["error"]["data"]["reason"], "HOLD")
        finally:
            self.updater._working = False
        self.assertFalse(self.rebooted())

    # An abort counts for its run only: later the hold is asked for as always.
    def test_after_an_aborted_update(self):
        self.fake.grant = False
        self.updater.gate_wait = 30
        self.bundle(B)
        self.updater.check()
        self.updater.start("os")
        time.sleep(0.3)
        self.answer("update.abort")
        self.updater.join()
        # Granted a little later, as by the OS.
        self.fake.grant = True
        updater.HOLD_WAIT = 2.0
        request_hold = self.fake.request_hold
        self.fake.request_hold = lambda seconds: threading.Timer(0.2, request_hold, (seconds,)).start()
        self.assertEqual(self.usb()["result"], {"rebooting": True})

    def test_only_a_tron(self):
        self.write(self.paths.env_files[1], "MOWBITE_PLATFORM=nx60i\n")
        self.assertEqual(self.usb()["error"]["data"]["reason"], "UNSUPPORTED")
        self.write(self.paths.env_files[1], "MOWBITE_PLATFORM=tron\n")
        os.remove(self.paths.device_tree)
        self.assertEqual(self.usb()["error"]["data"]["reason"], "UNSUPPORTED")
        self.assertEqual(self.fake.holds, [])

    def test_a_failed_reboot_gives_the_hold_back(self):
        self.commands.on(list(service.LOADER_REBOOT), (1, "", "Access denied"))
        with redirect_stdout(StringIO()):
            self.assertEqual(self.usb()["result"], {"rebooting": True})
            self.assertTrue(self.rebooted())
        self.assertFalse(os.path.exists(self.paths.hold))
        self.assertFalse(self.host.rebooting)
        self.host.look()
        failed = self.published.last(service.HOST_STATUS)[1]["usb_mode_failed"]
        self.assertEqual(failed["error"], "Access denied")
        self.assertLessEqual(abs(failed["t"] - time.time()), 5)
        # A new try clears it.
        self.commands.on(list(service.LOADER_REBOOT), (0, "", ""))
        self.assertEqual(self.usb()["result"], {"rebooting": True})
        self.assertIsNone(self.host.host_status()["usb_mode_failed"])

    def test_no_failure_without_a_try(self):
        self.assertIsNone(self.host.host_status()["usb_mode_failed"])


class RebootTest(CallsBase):
    """host.reboot: the whole mower anew, through the gate of host.usb_mode."""

    def setUp(self):
        super().setUp()
        self.install()
        self.commands.on(list(service.REBOOT), (0, "", ""))
        self.fake.holds.clear()
        self.after = service.REBOOT_AFTER
        service.REBOOT_AFTER = 0.05

    def tearDown(self):
        service.REBOOT_AFTER = self.after
        super().tearDown()

    def reboot(self):
        return self.answer("host.reboot")

    def rebooted(self):
        time.sleep(0.3)
        return self.commands.ran(*service.REBOOT) != []

    def refused(self, reason, **fields):
        data = self.reboot()["error"]["data"]
        self.assertEqual((data["reason"], {k: v for k, v in data.items() if k in ("state", "at")}), (reason, fields))
        self.assertFalse(self.rebooted())
        self.assertFalse(self.host.rebooting)

    # The app tells a restart from a loss of the WLAN by it.
    def test_the_status_names_the_start(self):
        self.write(self.paths.boot_id, "b1\n")
        self.assertEqual(self.host.host_status()["boot_id"], "b1")
        self.write(self.paths.boot_id, "b2\n")
        self.assertEqual(self.host.host_status()["boot_id"], "b2")

    def test_the_status_tells_how_long_a_restart_takes(self):
        self.paths.kernel_update = os.path.join(self.root, "update.json")
        self.write(self.paths.kernel_update, '{"expected_s": 45}')
        self.assertEqual(self.host.host_status()["reboot_times"],
                         {"expected_s": 45, "guide_after_s": 180, "battery_after_s": 1080})

    def test_a_plan_that_starts_soon_is_named(self):
        self.fake.grant = False
        self.fake.request_hold = lambda seconds: {"scheduled_start": True, "next_start": 1700000000}
        self.refused("SCHEDULED_START", at=1700000000)

    def test_idle_with_the_hold_also_off_the_contacts_and_on_any_platform(self):
        self.write(self.paths.env_files[1], "MOWBITE_PLATFORM=nx60i\n")
        self.fake.session(charging=False)
        self.assertEqual(self.reboot()["result"], {"rebooting": True})
        self.assertTrue(self.rebooted())
        self.assertTrue(os.path.exists(self.paths.hold))
        self.assertEqual(self.answer("update.status")["error"]["data"]["reason"], "BUSY")

    def test_refused_while_it_works_in_an_emergency_or_without_the_hold(self):
        self.fake.session(state="MOWING")
        self.refused("BUSY", state="MOWING")
        self.fake.session(emergency=True)
        self.refused("EMERGENCY")
        self.fake.session()
        self.fake.grant = False
        self.refused("NO_HOLD")

    def test_refused_during_the_first_installation(self):
        self.write(self.paths.trial, "")
        self.refused("BUSY", state="INSTALL_TRIAL")
        self.assertEqual(self.fake.holds, [])

    # Its next start would go back to the system before.
    def test_refused_while_a_base_system_is_on_trial(self):
        self.updater._base_seen = {"running": {"id": "a"}, "trial": {"id": "a"}}
        self.refused("BUSY", state="BASE_TRIAL")
        self.assertEqual(self.fake.holds, [])

    def test_refused_while_a_kernel_is_on_trial(self):
        selection = {"release": "6.12.1-mowbite", "confirmed": False}
        self.updater._kernel_look = lambda fresh=False: {"selection": selection}
        self.refused("BUSY", state="KERNEL_TRIAL")
        self.assertEqual(self.fake.holds, [])
        selection["confirmed"] = True
        self.assertEqual(self.reboot()["result"], {"rebooting": True})

    def test_refused_while_a_board_is_not_finished(self):
        self.write(self.paths.firmware_hold, "{}")
        self.refused("FIRMWARE_LOCKED")

    def test_a_failure_gives_the_hold_back_and_is_shown(self):
        self.assertIsNone(self.host.host_status()["reboot_failed"])
        self.commands.on(list(service.REBOOT), (1, "", "Access denied"))
        with redirect_stdout(StringIO()):
            self.assertEqual(self.reboot()["result"], {"rebooting": True})
            self.assertTrue(self.rebooted())
        self.assertFalse(os.path.exists(self.paths.hold))
        self.assertFalse(self.host.rebooting)
        self.host.look()
        self.assertEqual(self.published.last(service.HOST_STATUS)[1]["reboot_failed"]["error"], "Access denied")


class PowerOffTest(CallsBase):
    """host.power_off: the whole mower off, through the gate of host.reboot and never on the station."""

    def setUp(self):
        super().setUp()
        self.install()
        self.tool()
        self.commands.on(list(service.POWER_OFF), (0, "", ""))
        self.fake.session(charging=False)
        self.fake.holds.clear()
        self.after = service.REBOOT_AFTER
        service.REBOOT_AFTER = 0.05

    def tearDown(self):
        service.REBOOT_AFTER = self.after
        super().tearDown()

    def tool(self, mode=0o755):
        self.write(self.paths.power_off_tool, "")
        os.chmod(self.paths.power_off_tool, mode)
        self.host = service.Host(self.paths, self.updater, self.watch, self.fake, self.published, self.commands)

    def power_off(self):
        return self.answer("host.power_off")

    def went_off(self):
        time.sleep(0.3)
        return self.commands.ran(*service.POWER_OFF) != []

    def refused(self, reason, **fields):
        data = self.power_off()["error"]["data"]
        self.assertEqual((data["reason"], {k: v for k, v in data.items() if k in ("state", "at")}), (reason, fields))
        self.assertFalse(self.went_off())
        self.assertFalse(self.host.rebooting)

    # Without it Linux alone would go off and the boards and wheel motors stay on.
    def test_only_where_the_base_cuts_the_power_of_the_boards(self):
        self.assertIn("host.power_off", self.host.host_status()["methods"])
        self.tool(mode=0o644)
        self.assertNotIn("host.power_off", self.host.host_status()["methods"])
        self.assertEqual(self.ask("host.power_off"), [])
        os.remove(self.paths.power_off_tool)
        self.host = service.Host(self.paths, self.updater, self.watch, self.fake, self.published, self.commands)
        self.assertNotIn("host.power_off", self.host.host_status()["methods"])
        self.assertIn("host.reboot", self.host.host_status()["methods"])

    def test_off_the_station_with_the_hold(self):
        self.host.look()
        self.assertEqual(self.power_off()["result"], {"powering_off": True, "leaving": False})
        self.assertTrue(self.went_off())
        self.assertEqual(self.published.last(service.HOST_STATUS)[1]["power_off"]["step"], "off")
        self.assertTrue(os.path.exists(self.paths.hold))
        self.assertEqual(self.answer("update.status")["error"]["data"]["reason"], "BUSY")

    def test_refused_on_the_station_without_asking_for_the_hold(self):
        self.fake.session(charging=True)
        self.refused("ON_DOCK")
        self.assertEqual(self.fake.holds, [])

    def test_refused_while_the_os_does_not_run_and_so_tells_no_contacts(self):
        self.fake.running = False
        self.refused("NOT_RUNNING")

    def test_refused_while_it_works_in_an_emergency_or_without_the_hold(self):
        self.fake.session(state="MOWING", charging=False)
        self.refused("BUSY", state="MOWING")
        self.fake.session(emergency=True, charging=False)
        self.refused("EMERGENCY")
        self.fake.session(charging=False)
        self.fake.grant = False
        self.refused("NO_HOLD")

    # The next start would count for what is on trial.
    def test_refused_while_something_is_on_trial_or_a_board_is_not_finished(self):
        self.write(self.paths.trial, "")
        self.refused("BUSY", state="INSTALL_TRIAL")
        os.remove(self.paths.trial)
        self.updater._base_seen = {"running": {"id": "a"}, "trial": {"id": "a"}}
        self.refused("BUSY", state="BASE_TRIAL")
        self.updater._base_seen = None
        self.write(self.paths.firmware_hold, "{}")
        self.refused("FIRMWARE_LOCKED")
        self.assertEqual(self.fake.holds, [])

    def test_a_failure_gives_the_hold_back_and_is_shown(self):
        self.assertIsNone(self.host.host_status()["power_off_failed"])
        self.commands.on(list(service.POWER_OFF), (1, "", "Access denied"))
        with redirect_stdout(StringIO()):
            self.assertEqual(self.power_off()["result"], {"powering_off": True, "leaving": False})
            self.assertTrue(self.went_off())
        self.assertFalse(os.path.exists(self.paths.hold))
        self.assertFalse(self.host.rebooting)
        self.host.look()
        self.assertEqual(self.published.last(service.HOST_STATUS)[1]["power_off_failed"]["error"], "Access denied")


class LeavingOs:
    """The OS over the broker while the mower leaves its station: what undocking.start answers, and leave of
    system.hold; None answers nothing."""

    def __init__(self, fake):
        self.fake = fake
        self.reply = {"result": {"state": "IDLE", "sub_state": ""}}
        self.silent = False
        self.leave = None
        self.asked = []
        self.request_hold = fake.request_hold

    def answer(self, method, params=None, wait=0):
        self.asked.append((method, params))
        if self.silent:
            return None
        if method == "undocking.start":
            if "result" in self.reply:
                self.step("leaving")
            return self.reply
        if method == "undocking.abort" and self.leave and self.leave["step"] == "leaving":
            self.step("failed", "STOPPED")
        return {"result": {}}

    def call(self, method, params=None, wait=0):
        if method != "system.hold":
            return self.answer(method, params).get("result")
        if self.silent:
            return None
        hold = files.read_json(self.fake.paths.hold) or {}
        return {**self.fake.hold(0, "nobody"), "leave": self.leave, "owner": hold.get("owner")}

    def release_hold(self):
        self.fake.release_hold()

    def step(self, step, reason=None):
        self.leave = {"owner": "host", "step": step, "reason": reason, "message": reason and "why"}

    # In front of the station with the hold of the OS.
    def left(self, charging=False, hold=True, **session):
        self.fake.session(charging=charging, **session)
        if hold:
            self.fake.hold(900, "host")
        self.step("left")

    def called(self, method):
        return [params for name, params in self.asked if name == method]


class LeaveAndOffTest(PowerOffTest):
    """host.power_off with leave_station: off only once the mower stands in front of its station, held."""

    TIMES = {"LOOK_EVERY": 0.02, "SILENT": 0.2, "LEAVE_WAIT": 5.0, "DROP_WAIT": 2.0}

    def setUp(self):
        super().setUp()
        self.times = {name: getattr(leaving, name) for name in self.TIMES}
        for name, value in self.TIMES.items():
            setattr(leaving, name, value)
        self.fake.session(charging=True)
        self.os = LeavingOs(self.fake)
        self.updater.os_rpc = self.os
        self.host.look()

    def tearDown(self):
        self.host.leaving._thread and self.host.leaving._thread.join(5)
        for name, value in self.times.items():
            setattr(leaving, name, value)
        super().tearDown()

    def power_off(self):
        return self.answer("host.power_off", {"leave_station": True})

    def begin(self):
        self.assertEqual(self.power_off()["result"], {"powering_off": True, "leaving": True})
        self.assertEqual(self.status()["power_off"]["step"], "leaving")
        self.assertIsNone(self.status()["power_off_failed"])
        self.assertTrue(os.path.exists(self.paths.leaving))

    def status(self):
        return self.published.last(service.HOST_STATUS)[1]

    def ended(self):
        self.host.leaving._thread.join(10)
        self.assertFalse(self.host.leaving.busy())

    # It never goes off, holds nothing and is told once.
    def dropped(self, reason):
        with redirect_stdout(StringIO()):
            self.ended()
        self.assertFalse(self.went_off())
        self.assertIsNone(self.status()["power_off"])
        self.assertEqual(self.status()["power_off_failed"]["reason"], reason)
        self.assertFalse(os.path.exists(self.paths.leaving))
        self.assertFalse(os.path.exists(self.paths.hold))
        self.assertFalse(self.host.rebooting)

    # Those of the base class that differ with leave_station.
    def test_off_the_station_with_the_hold(self):
        self.fake.session(charging=False)
        self.assertEqual(self.power_off()["result"], {"powering_off": True, "leaving": False})
        self.assertTrue(self.went_off())
        self.assertEqual(self.os.called("undocking.start"), [])

    def test_refused_on_the_station_without_asking_for_the_hold(self):
        self.assertEqual(self.answer("host.power_off")["error"]["data"]["reason"], "ON_DOCK")
        self.assertEqual(self.answer("host.power_off", {"leave_station": 1})["error"]["data"]["reason"], "INVALID")
        self.assertEqual(self.os.asked, [])

    def test_refused_while_it_works_in_an_emergency_or_without_the_hold(self):
        self.fake.session(state="MOWING", charging=True)
        self.refused("BUSY", state="MOWING")
        self.fake.session(emergency=True, charging=True)
        self.refused("EMERGENCY")
        self.fake.session(charging=True)
        self.fake.next_start = int(time.time()) + 600
        self.refused("SCHEDULED_START", at=self.fake.next_start)
        self.assertEqual(self.os.called("undocking.start"), [])

    def test_a_failure_gives_the_hold_back_and_is_shown(self):
        self.commands.on(list(service.POWER_OFF), (1, "", "Access denied"))
        self.begin()
        self.os.left()
        with redirect_stdout(StringIO()):
            self.ended()
        self.assertFalse(os.path.exists(self.paths.hold))
        self.assertFalse(self.host.rebooting)
        self.host.look()
        self.assertIsNone(self.status()["power_off"])
        failed = self.status()["power_off_failed"]
        self.assertEqual((failed["error"], failed["reason"]), ("Access denied", None))

    def test_goes_off_in_front_of_the_station_only(self):
        self.begin()
        self.assertFalse(self.went_off())
        self.os.left()
        self.ended()
        self.assertTrue(self.went_off())
        self.assertEqual(self.status()["power_off"]["step"], "off")
        self.assertTrue(os.path.exists(self.paths.hold))
        self.assertFalse(os.path.exists(self.paths.leaving))
        self.assertEqual(self.os.called("undocking.start"),
                         [{"client": "host", "owner": "host", "hold_s": 900, "away": False}])
        self.assertEqual(self.os.called("undocking.abort"), [])

    def test_from_away_it_is_announced(self):
        self.os.reply = {"result": {"state": "IDLE", "sub_state": "", "announced_s": 10}}
        self.published.sent.clear()
        payload = json.dumps({"request": {"jsonrpc": "2.0", "id": "1", "method": "host.power_off",
                                          "params": {"leave_station": True}},
                              "response_topic": "rpc/remote/phone/response"}).encode()
        self.host.on_message(Message(service.REMOTE_CALL, payload, False, None, None))
        self.host.handle(*self.host.requests.get())
        self.assertEqual(self.published.last("rpc/remote/phone/response")[1]["result"],
                         {"powering_off": True, "leaving": True, "announced_s": 10})
        self.assertIs(self.os.called("undocking.start")[0]["away"], True)
        self.os.step("failed", "STOPPED")
        self.dropped("STOPPED")

    def test_what_the_os_refuses_is_told_and_nothing_begins(self):
        self.os.reply = {"error": {"code": -32600, "message": "The mower is busy",
                                   "data": {"event": "DRIVE_REFUSED", "reason": "BUSY", "state": "UNDOCKING"}}}
        self.refused("BUSY", state="UNDOCKING")
        # An OS that does not know it.
        self.os.reply = {"error": {"code": -32601, "message": "Method not found"}}
        self.refused("UNSUPPORTED")
        self.assertFalse(os.path.exists(self.paths.leaving))
        self.assertFalse(self.host.leaving.busy())

    # It may have come through: the way out is stopped once the OS answers again.
    def test_without_an_answer_it_is_dropped(self):
        self.os.silent = True
        self.updater.may_leave = lambda: None
        self.refused("NOT_RUNNING")
        self.os.step("leaving")
        self.os.silent = False
        self.ended()
        self.assertEqual(len(self.os.called("undocking.abort")), 1)
        self.assertFalse(self.went_off())
        self.assertFalse(os.path.exists(self.paths.leaving))

    def test_a_stop_a_way_out_that_fails_and_a_restart_of_the_os_drop_it(self):
        for reason in ("STOPPED", "EMERGENCY", "path_failed", "NO_POSITION", "NOT_RUNNING"):
            with self.subTest(reason):
                self.begin()
                if reason == "NOT_RUNNING":
                    self.os.leave = None
                else:
                    self.os.step("failed", reason)
                self.dropped(reason)

    # Another client asked for it meanwhile: not the one the host waits for.
    def test_the_way_out_of_another_client_is_not_its_own(self):
        self.begin()
        self.os.left()
        self.os.leave["owner"] = "other"
        self.fake.hold(0, "host")
        self.dropped("NOT_RUNNING")

    def test_an_os_that_falls_silent_is_stopped_when_it_comes_back(self):
        self.begin()
        self.os.silent = True
        with redirect_stdout(StringIO()):
            until = time.monotonic() + 3
            while self.status()["power_off"] and time.monotonic() < until:
                time.sleep(0.02)
        self.assertEqual(self.status()["power_off_failed"]["reason"], "NOT_RUNNING")
        self.os.silent = False
        self.dropped("NOT_RUNNING")
        self.assertEqual(len(self.os.called("undocking.abort")), 1)

    def test_it_does_not_wait_for_ever(self):
        leaving.LEAVE_WAIT = 0.2
        self.begin()
        self.dropped("TIMEOUT")
        self.assertEqual(len(self.os.called("undocking.abort")), 1)

    def test_in_front_of_the_station_the_gate_judges_once_more(self):
        for reason, how in (("NO_HOLD", {"hold": False}), ("ON_DOCK", {"charging": True}),
                            ("EMERGENCY", {"emergency": True}), ("BUSY", {"state": "MOWING"})):
            with self.subTest(reason):
                self.fake.session(charging=True)
                self.begin()
                self.os.left(**how)
                self.dropped(reason)

    # An emergency that is over again a moment later ends it as well.
    def test_an_emergency_in_front_of_the_station_is_not_waited_out(self):
        updater.HOLD_WAIT = 5
        self.begin()
        self.os.left(emergency=True)
        with redirect_stdout(StringIO()):
            until = time.monotonic() + 3
            while self.status()["power_off"] and time.monotonic() < until:
                time.sleep(0.01)
        self.fake.session(charging=False)
        self.dropped("EMERGENCY")

    # The files may lag behind the answer of the OS.
    def test_the_session_may_come_a_moment_later(self):
        updater.HOLD_WAIT = 5
        self.begin()
        self.os.left(charging=True)
        time.sleep(0.3)
        self.assertFalse(self.went_off())
        self.fake.session(charging=False)
        self.ended()
        self.assertTrue(self.went_off())

    def test_nothing_else_starts_meanwhile(self):
        self.begin()
        for method in service.NOT_WHILE_LEAVING:
            self.assertEqual(self.answer(method)["error"]["data"]["reason"], "BUSY", method)
        self.assertIn("result", self.answer("update.status"))
        self.os.step("failed", "STOPPED")
        self.dropped("STOPPED")

    def test_a_host_that_starts_again_drops_it(self):
        for step in ("leaving", "left"):
            with self.subTest(step):
                self.write(self.paths.leaving, "")
                self.os.asked.clear()
                self.os.step(step)
                if step == "left":
                    self.os.left()
                self.host = service.Host(self.paths, self.updater, self.watch, self.fake, self.published,
                                         self.commands)
                self.host.look()
                self.assertIsNone(self.status()["power_off"])
                with redirect_stdout(StringIO()):
                    self.host.leaving.restore()
                self.dropped("NOT_RUNNING")
                self.assertEqual(len(self.os.called("undocking.abort")), int(step == "leaving"))

    def test_a_start_without_one_drops_nothing(self):
        self.host.leaving.restore()
        self.assertFalse(self.host.leaving.busy())
        self.assertIsNone(self.host.host_status()["power_off_failed"])


KERNEL_RULES = os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "platform", "tron", "kernel")
ITB = b"FIT image of the kernel on trial" * 100


class KernelTest(CallsBase):
    def setUp(self):
        super().setUp()
        self.install()
        self.write(self.paths.device_tree, "airseekers,tron\0rockchip,rk3588\0")
        self.write(self.paths.env_files[1], "MOWBITE_PLATFORM=tron\n")
        self.paths.kernel_checks = os.path.join(KERNEL_RULES, "checks.json")
        self.paths.kernel_features = os.path.join(KERNEL_RULES, "features.json")
        with open(self.paths.kernel_checks) as f:
            self.rules = json.load(f)
        for rule in self.rules.values():
            for path in rule["all"]:
                self.write(self.paths.prefix + path, "")
        self.write(self.paths.osrelease, "5.10.209\n")
        self.commands.on(list(service.RECOVERY_REBOOT), (0, "", ""))
        self.fake.holds.clear()
        self.after = service.REBOOT_AFTER
        service.REBOOT_AFTER = 0.05

    def tearDown(self):
        service.REBOOT_AFTER = self.after
        super().tearDown()

    def on_trial(self, release="6.12.69-10-mowbite", itb=ITB):
        self.write(self.paths.kernel_trial, json.dumps(
            {"release": release, "boot_itb": {"size": len(itb), "sha256": hashlib.sha256(itb).hexdigest()}}))
        os.makedirs(os.path.dirname(self.paths.recovery), exist_ok=True)
        with open(self.paths.recovery, "wb") as f:
            f.write(ITB + b"\0" * 4096)

    def probe(self):
        return self.answer("host.kernel_probe")

    def rebooted(self):
        time.sleep(0.3)
        return self.commands.ran(*service.RECOVERY_REBOOT) != []

    # The vector of the installer (net.rs): the same report gives the same proof on both sides.
    def test_the_proof_of_the_installer(self):
        self.write(self.paths.install_id, "0123456789abcdef0123456789abcdef\n")
        shown = {"kernel": {"release": "6.12.69-10-mowbite", "kind": "mowbite"},
                 "checks": {"wlan": "ok", "mcu": "ok", "cameras": "ok", "npu": "unknown", "modem": "missing",
                            "watchdog": "ok"}}
        self.assertEqual(kernel.proof(self.paths, "c1", shown),
                         "71dae8b1f2470e4fd4d2d7dff1848b5cee1340ab2fb688689d67257bf746ff7d")
        self.assertIsNone(kernel.proof(self.paths, None, shown))

    def test_confirm_start_tells_the_kernel_proven(self):
        self.write(self.paths.osrelease, "6.12.69-10-mowbite\n")
        os.remove(self.paths.prefix + self.rules["watchdog"]["all"][0])
        self.write(self.paths.install_id, "00112233445566778899aabbccddeeff\n")
        challenge = "cd" * 16
        result = self.answer("host.confirm_start", {"challenge": challenge})["result"]
        self.assertEqual(result["kernel"], {"release": "6.12.69-10-mowbite", "kind": "mowbite"})
        self.assertEqual(result["checks"], {name: "missing" if name == "watchdog" else "ok" for name in self.rules})
        report = json.dumps({"kernel": result["kernel"], "checks": result["checks"]}, sort_keys=True,
                            separators=(",", ":"))
        want = hmac.new(b"00112233445566778899aabbccddeeff", f"{challenge}:{report}".encode(),
                        hashlib.sha256).hexdigest()
        self.assertEqual(result["kernel_proof"], want)
        self.assertNotIn("kernel_proof", self.answer("host.confirm_start")["result"])

    # A camera that comes up late does not fail the kernel: the installer asks again, the trial period goes on.
    def test_confirm_start_waits_for_late_drivers(self):
        camera = self.paths.prefix + self.rules["cameras"]["all"][0]
        challenge = {"challenge": "cd" * 16}
        self.write(self.paths.osrelease, "6.12.123-13-mowbite\n")
        self.write(self.paths.uptime, "10.50 20.00\n")
        self.write(self.paths.trial, "")
        os.remove(camera)
        error = self.answer("host.confirm_start", challenge)["error"]["data"]
        self.assertEqual((error["reason"], error["message"]), ("BUSY", "the kernel still brings up: cameras"))
        self.assertTrue(os.path.exists(self.paths.trial))
        os.remove(self.paths.trial)
        self.write(self.paths.uptime, "60.00 100.00\n")
        result = self.answer("host.confirm_start", challenge)["result"]
        self.assertEqual(result["checks"]["cameras"], "missing")
        self.write(self.paths.uptime, "12.00 20.00\n")
        self.write(camera, "")
        self.assertEqual(self.answer("host.confirm_start", challenge)["result"]["checks"]["cameras"], "ok")
        # Neither without a challenge nor for the kernel of the vendor.
        os.remove(camera)
        self.assertIn("result", self.answer("host.confirm_start"))
        self.write(self.paths.osrelease, "5.10.209\n")
        self.assertIn("result", self.answer("host.confirm_start", challenge))

    # A name alone (ttyS9, watchdog0) can belong to another device: these rules name the device bound to its driver.
    def test_the_rules_name_devices_bound_to_their_drivers(self):
        for name in ("cameras", "imu", "mcu", "npu", "watchdog"):
            for path in self.rules[name]["all"]:
                self.assertRegex(path, r"^/sys/bus/\w+/drivers/[\w-]+/[\w.:-]+", name)
        self.assertTrue(self.rules["mcu"]["all"][0].endswith("/tty/ttyS9"))
        self.assertTrue(self.rules["watchdog"]["all"][0].endswith("/watchdog/watchdog0"))

    # The access point of the setup is the second interface of the WLAN driver.
    def test_the_rules_ask_for_the_setup_interface(self):
        self.assertEqual(self.rules["wlan_setup"]["all"], ["/sys/class/net/wlan1/device/driver"])

    # A check is ok only with every path of its rule.
    def test_one_camera_missing(self):
        os.remove(self.paths.prefix + self.rules["cameras"]["all"][1])
        self.assertEqual(kernel.checks(self.paths)["cameras"], "missing")

    def test_the_status_of_the_vendor_kernel_and_of_ours(self):
        status = self.host.host_status()
        self.assertEqual(status["kernel"], {"release": "5.10.209", "kind": "vendor"})
        with open(self.paths.kernel_features) as f:
            listed = json.load(f)
        self.assertEqual(status["features_off"], {name: "KERNEL_VENDOR" for name in listed})
        # Its drivers have other paths than the rules name: no hardware is reported missing.
        self.assertEqual(status["kernel_checks"], {})
        self.write(self.paths.osrelease, "6.12.69-10-mowbite\n")
        status = self.host.host_status()
        self.assertEqual(status["features_off"], {})
        self.assertEqual(status["kernel_checks"]["wlan"], "ok")

    def test_nothing_of_the_kernel_on_other_mowers(self):
        self.write(self.paths.env_files[1], "MOWBITE_PLATFORM=nx60i\n")
        status = self.host.host_status()
        self.assertEqual((status["kernel"], status["kernel_checks"], status["features_off"]), (None, {}, {}))
        self.assertNotIn("kernel", self.answer("host.confirm_start")["result"])
        self.assertEqual(self.probe()["error"]["data"]["reason"], "UNSUPPORTED")

    def test_without_rules_no_checks(self):
        self.paths.kernel_checks = self.paths.prefix + "/missing.json"
        self.assertEqual(kernel.checks(self.paths), {})

    def test_the_probe_restarts_into_recovery(self):
        self.on_trial()
        self.fake.session(charging=False)
        self.assertEqual(self.probe()["result"], {"rebooting": True})
        self.assertTrue(self.rebooted())
        self.assertTrue(os.path.exists(self.paths.hold))

    def test_no_probe_without_the_kernel_on_recovery(self):
        self.assertEqual(self.probe()["error"]["data"]["reason"], "NO_TRIAL_KERNEL")
        self.on_trial(itb=ITB[:-1] + b"!")
        self.assertEqual(self.probe()["error"]["data"]["reason"], "NO_TRIAL_KERNEL")
        self.on_trial(itb=ITB + b"\0" * 8192)
        self.assertEqual(self.probe()["error"]["data"]["reason"], "NO_TRIAL_KERNEL")
        os.remove(self.paths.recovery)
        self.on_trial()
        os.remove(self.paths.recovery)
        self.assertEqual(self.probe()["error"]["data"]["reason"], "NO_TRIAL_KERNEL")
        self.assertFalse(self.rebooted())
        self.assertEqual(self.fake.holds, [])

    def test_no_probe_while_that_kernel_runs(self):
        self.on_trial()
        self.write(self.paths.osrelease, "6.12.69-10-mowbite\n")
        self.assertEqual(self.probe()["error"]["data"]["reason"], "INVALID")
        self.assertFalse(self.rebooted())

    def test_refused_while_it_works(self):
        self.on_trial()
        self.fake.session(state="MOWING")
        self.assertEqual(self.probe()["error"]["data"]["reason"], "BUSY")
        self.assertFalse(self.rebooted())

    def test_a_failed_reboot_gives_the_hold_back(self):
        self.on_trial()
        self.commands.on(list(service.RECOVERY_REBOOT), (1, "", "Access denied"))
        with redirect_stdout(StringIO()):
            self.assertEqual(self.probe()["result"], {"rebooting": True})
            self.assertTrue(self.rebooted())
        self.assertFalse(os.path.exists(self.paths.hold))
        status = self.host.host_status()
        self.assertEqual(status["kernel_probe_failed"]["error"], "Access denied")
        self.assertIsNone(status["usb_mode_failed"])


KEY = "Geheim:Schl\\uessel 42"
SCAN = ("*:Heim\\:netz:70:WPA2\n:Heim\\:netz:40:WPA2\n:Gast:90:--\n:::\n:Nachbar:55:WPA1 WPA2\n"
        ":Gast:20:--\n")


class KernelUpdateTest(CallsBase):
    """update.* of the kernel as the app calls it; the way itself is in test_kernel_update.py."""

    def setUp(self):
        super().setUp()
        self.install()
        self.tron = FakeTron()
        self.write(self.paths.device_tree, "airseekers,tron\0rockchip,rk3588\0")
        self.write(self.paths.env_files[1], "MOWBITE_PLATFORM=tron\n")
        self.write(self.paths.osrelease, self.tron.running + "\n")
        self.write(self.paths.kernel_write, "#!/bin/sh\n")
        os.chmod(self.paths.kernel_write, 0o755)
        self.paths.base_write = os.path.join(self.root, "base_write.py")
        with open(self.paths.signers) as f:
            signers = f.read()
        self.write(self.paths.signers, signers.replace("mowbite-index", "mowbite-index,mowbite-kernel"))
        self.updater.run = self.tron
        self.updater.check(fetch=True)
        self.tron.calls.clear()

    def refusal(self, method, params):
        error = self.answer(method, params)["error"]
        return error["code"], error["data"]["event"], error["data"]["reason"]

    def test_the_status_tells_the_kernel_beside_the_components(self):
        status = self.answer("update.status")["result"]
        self.assertEqual((status["kernel"]["id"], status["kernel"]["slot"], status["kernel"]["auto"]),
                         ("kernel", "boot", False))
        self.assertNotIn("kernel", [component["id"] for component in status["components"]])

    def test_no_kernel_on_another_mower(self):
        self.write(self.paths.env_files[1], "MOWBITE_PLATFORM=nx60i\n")
        self.updater.check(fetch=True)
        self.assertIsNone(self.answer("update.status")["result"]["kernel"])
        self.assertEqual(self.refusal("update.start", {"component": "kernel", "confirm": True}),
                         (-32600, "UPDATE_REFUSED", "UNSUPPORTED"))
        self.assertEqual(self.tron.calls, [])

    def test_the_base_system_goes_the_same_way(self):
        for method in ("update.start", "update.rollback"):
            self.assertEqual(self.refusal(method, {"component": "base", "confirm": True}),
                             (-32600, "UPDATE_REFUSED", "UNSUPPORTED"))
            self.assertEqual(self.refusal(method, {"component": "base", "confirm": 1}),
                             (-32602, "UPDATE_REFUSED", "INVALID"))
        self.assertEqual(self.refusal("update.rollback", {"component": "base", "confirm": True, "revision": "x"}),
                         (-32602, "UPDATE_REFUSED", "INVALID"))
        asked = []

        def needed(confirm):
            asked.append(confirm)
            raise Refused("BASE_STILL_NEEDED", "the kernel needs it", component="kernel")
        self.updater.rollback_base = needed
        self.assertEqual(self.answer("update.rollback", {"component": "base"})["error"]["data"],
                         {"event": "UPDATE_REFUSED", "reason": "BASE_STILL_NEEDED", "message": "the kernel needs it",
                          "component": "kernel"})
        self.assertEqual(asked, [False])

    def test_start_and_rollback_of_the_kernel_need_confirm(self):
        for method in ("update.start", "update.rollback"):
            for params in ({"component": "kernel"}, {"component": "kernel", "confirm": False}):
                self.assertEqual(self.refusal(method, params), (-32600, "UPDATE_REFUSED", "KERNEL_CONFIRM_NEEDED"))
            if method == "update.rollback":
                self.assertEqual(self.refusal(method, {"component": "kernel", "confirm": True, "revision": "abc1234"}),
                                 (-32602, "UPDATE_REFUSED", "INVALID"))
            for params in ({"component": "kernel", "confirm": "true"}, {"component": "kernel", "confirm": 1},
                           {"component": "kernel", "confirm": True, "reset_jobs": True}):
                self.assertEqual(self.refusal(method, params), (-32602, "UPDATE_REFUSED", "INVALID"))
        self.assertEqual(self.refusal("update.rollback", {"component": "kernel", "confirm": True}),
                         (-32600, "UPDATE_REFUSED", "NO_PREVIOUS"))
        self.assertEqual(self.refusal("update.start", {"component": "kernel", "confirm": True}),
                         (-32600, "UPDATE_REFUSED", "NO_NEWER"))
        self.assertEqual((self.tron.reboots, self.tron.selection), (0, None))

    def test_confirm_changes_nothing_for_the_components(self):
        self.bundle(B)
        self.updater.check()
        self.assertIn("result", self.answer("update.start", {"component": "os", "confirm": True}))
        self.assertEqual(self.updater.join()["result"], "installed")

    def test_the_probe_of_the_installer_is_busy_while_a_kernel_of_the_app_is_selected(self):
        self.tron.selection = {"release": "6.12.69-12-mowbite", "left": 3, "confirmed": True}
        self.assertEqual(self.refusal("host.kernel_probe", None), (-32600, "UPDATE_REFUSED", "BUSY"))
        self.assertEqual(self.tron.reboots, 0)


class WifiTest(CallsBase):
    def setUp(self):
        super().setUp()
        os.makedirs(self.paths.nm_connections)
        self.old = os.path.join(self.paths.nm_connections, wifi.PREFIX + "0ld.nmconnection")
        self.foreign = os.path.join(self.paths.nm_connections, "hersteller.nmconnection")
        self.write(self.old, "[connection]\n")
        self.write(self.foreign, "[connection]\n")
        self.commands.on(["nmcli", "-t", "-f", "DEVICE,TYPE", "device"],
                         (0, "wlan0:wifi\nwlan1:wifi\nlo:loopback\n", ""))
        self.commands.on(["nmcli", "-t", "-f", "UUID,DEVICE"], (0, "1111-old:wlan0\n2222:lo\n", ""))
        self.commands.on(["nmcli", "-t", "-f", "IN-USE,SSID,SIGNAL,SECURITY"], (0, SCAN, ""))
        self.commands.on(["nmcli", "connection", "load"], (0, "", ""))
        self.commands.on(["nmcli", "connection", "reload"], (0, "", ""))
        self.commands.on(["nmcli", "--wait"], (0, "", ""))
        self.out = StringIO()

    def set(self, params):
        with redirect_stdout(self.out):
            answer = self.answer("host.wifi_set", params)
            self.host.wifi.join()
            self.host.look()
        return answer

    def profiles(self):
        return sorted(os.listdir(self.paths.nm_connections))

    # Nowhere but in the profile: answers, statuses, log lines, the command lines of nmcli.
    def assert_key_kept(self):
        seen = json.dumps([sent[1] for sent in self.published.sent]) + self.out.getvalue() + json.dumps(
            self.commands.calls) + json.dumps(self.host.host_status())
        self.assertNotIn(KEY, seen)
        self.assertNotIn("Geheim", seen)

    def test_scan(self):
        networks = self.answer("host.wifi_scan")["result"]["networks"]
        self.assertEqual(networks, [
            {"ssid": "Heim:netz", "signal": 70, "secure": True, "in_use": True},
            {"ssid": "Gast", "signal": 90, "secure": False, "in_use": False},
            {"ssid": "Nachbar", "signal": 55, "secure": True, "in_use": False}])

    def test_scan_right_after_a_scan(self):
        self.commands.on(["nmcli", "-t", "-f", "IN-USE,SSID,SIGNAL,SECURITY"],
                         lambda argv: (0, SCAN, "") if argv[-1] == "no" else (1, "", "Error: Scanning not allowed"))
        self.assertEqual(len(self.answer("host.wifi_scan")["result"]["networks"]), 3)

    def own(self):
        return [name for name in self.profiles() if name.startswith(wifi.PREFIX)]

    def test_a_network_that_connects_is_kept_once_reached(self):
        answer = self.set({"ssid": "Heim:netz", "password": KEY})
        self.assertEqual(answer["result"]["state"], "trying")
        status = self.published.last(service.HOST_STATUS)[1]["wifi"]
        self.assertEqual((status["state"], status["ssid"], status["reason"]), ("connected", "Heim:netz", None))
        self.assertEqual(len(self.own()), 2)
        self.answer("host.wifi_scan")
        self.host.wifi.look()
        own = self.own()
        self.assertEqual(len(own), 1)
        self.assertNotIn(os.path.basename(self.old), own)
        self.assertIn(os.path.basename(self.foreign), self.profiles())
        path = os.path.join(self.paths.nm_connections, own[0])
        self.assertEqual(os.stat(path).st_mode & 0o777, 0o600)
        with open(path) as f:
            text = f.read()
        self.assertIn("psk=Geheim:Schl\\\\uessel 42\n", text)
        self.assertIn("ssid=" + "".join(f"{b};" for b in b"Heim:netz") + "\n", text)
        up = self.commands.ran("nmcli", "--wait")
        self.assertEqual(up[0][3:6], ["connection", "up", "uuid"])
        self.assertEqual(up[0][-2:], ["ifname", "wlan0"])
        self.assert_key_kept()

    def test_a_network_that_does_not_connect_goes_back(self):
        self.commands.on(["nmcli", "--wait"], lambda argv: (
            (4, "", "Error: Connection activation failed: Secrets were required") if argv[6] != "1111-old"
            else (0, "", "")))
        self.set({"ssid": "Heim", "password": KEY})
        status = self.published.last(service.HOST_STATUS)[1]["wifi"]
        self.assertEqual((status["state"], status["reason"]), ("failed", "WIFI_FAILED"))
        self.assertIn("the connection before is back", status["message"])
        self.assertEqual(self.profiles(), sorted([os.path.basename(self.old), os.path.basename(self.foreign)]))
        self.assertEqual(self.commands.ran("nmcli", "--wait")[-1][3:7], ["connection", "up", "uuid", "1111-old"])
        self.assert_key_kept()

    # Connected, but nothing reaches the mower over it (a guest WLAN): back to the network before.
    def test_a_network_not_reached_goes_back(self):
        self.set({"ssid": "Gast"})
        new = [name for name in self.own() if name != os.path.basename(self.old)]
        self.host.wifi.look(now=time.monotonic() + wifi.REACH_WAIT - 1)
        self.assertEqual(len(self.own()), 2)
        with redirect_stdout(self.out):
            self.host.wifi.look(now=time.monotonic() + wifi.REACH_WAIT + 1)
            self.host.wifi.join()
        self.assertEqual(self.own(), [os.path.basename(self.old)])
        self.assertNotIn(new[0], self.profiles())
        self.assertEqual(self.commands.ran("nmcli", "--wait")[-1][3:7], ["connection", "up", "uuid", "1111-old"])
        status = self.host.wifi.status()
        self.assertEqual((status["state"], status["reason"]), ("failed", "WIFI_FAILED"))
        self.assertIn("nothing reached the mower over Gast", status["message"])
        self.assertEqual(self.answer("host.wifi_set", {"ssid": "Gast"})["result"]["state"], "trying")
        with redirect_stdout(self.out):
            self.host.wifi.join()

    # The mower or the host starts again before anything reached it: still back to the network before.
    def test_a_network_not_reached_goes_back_after_a_restart(self):
        self.set({"ssid": "Gast"})
        again = wifi.Wifi(self.paths, self.commands)
        self.assertTrue(again.changing())
        self.assertEqual(again.status()["state"], "connected")
        with redirect_stdout(self.out):
            again.look(now=time.monotonic() + wifi.REACH_WAIT + 1)
            again.join()
        self.assertEqual(self.own(), [os.path.basename(self.old)])
        self.assertEqual(self.commands.ran("nmcli", "--wait")[-1][3:7], ["connection", "up", "uuid", "1111-old"])
        self.assertFalse(wifi.Wifi(self.paths, self.commands).changing())
        # Reached after it: that network stays, and so it does after the next start.
        self.set({"ssid": "Gast"})
        again = wifi.Wifi(self.paths, self.commands)
        again.reached()
        again.look()
        self.assertNotIn(os.path.basename(self.old), self.own())
        self.assertEqual(len(self.own()), 1)
        last = wifi.Wifi(self.paths, self.commands)
        self.assertFalse(last.changing())
        self.assertIsNone(last.status())

    def test_a_change_that_is_over_leaves_no_note(self):
        self.commands.on(["nmcli", "--wait"], (4, "", "Error"))
        self.set({"ssid": "Gast"})
        self.assertFalse(os.path.exists(self.paths.wifi_change))
        os.makedirs(self.paths.var, exist_ok=True)
        for note in ("{", '{"ssid": "x", "before": "1", "profile": "../hersteller.nmconnection"}'):
            self.write(self.paths.wifi_change, note)
            self.assertFalse(wifi.Wifi(self.paths, self.commands).changing())
            self.assertIn(os.path.basename(self.foreign), self.profiles())

    # Without a connection before there is nothing to go back to.
    def test_without_a_connection_before(self):
        self.commands.on(["nmcli", "-t", "-f", "UUID,DEVICE"], (0, "2222:lo\n", ""))
        self.set({"ssid": "Gast"})
        self.assertEqual(len(self.own()), 1)
        self.assertNotIn(os.path.basename(self.old), self.own())

    def test_one_change_until_reached(self):
        self.assertFalse(self.host.wifi.changing())
        self.set({"ssid": "Gast"})
        self.assertTrue(self.host.wifi.changing())
        self.host.wifi.reached()
        self.assertEqual(self.set({"ssid": "Heim", "password": KEY})["result"]["state"], "trying")

    def test_hidden_and_the_name_servers(self):
        self.set({"ssid": "Versteckt", "hidden": True})
        new = [name for name in self.own() if name != os.path.basename(self.old)]
        with open(os.path.join(self.paths.nm_connections, new[0])) as f:
            text = f.read()
        self.assertIn("hidden=true\n", text)
        self.assertIn("[ipv6]\nmethod=auto\nignore-auto-dns=true\n", text)
        self.assertEqual(self.set({"ssid": "Gast", "hidden": "ja"})["error"]["data"]["reason"], "INVALID")

    def test_an_open_network(self):
        self.set({"ssid": "Gast"})
        new = [name for name in self.own() if name != os.path.basename(self.old)]
        with open(os.path.join(self.paths.nm_connections, new[0])) as f:
            self.assertNotIn("wifi-security", f.read())

    def new_profile(self):
        new = [name for name in self.own() if name != os.path.basename(self.old)]
        with open(os.path.join(self.paths.nm_connections, new[0])) as f:
            return f.read()

    def scan_shows(self, lines):
        self.commands.on(["nmcli", "-t", "-f", "IN-USE,SSID,SIGNAL,SECURITY"], (0, lines, ""))

    def test_only_wpa3_gets_sae_with_pmf_required(self):
        self.scan_shows(":Neu:70:WPA3\n:Neu:40:WPA3\n:Heim\\:netz:60:WPA2\n")
        self.set({"ssid": "Neu", "password": KEY})
        text = self.new_profile()
        self.assertIn("[wifi-security]\nkey-mgmt=sae\npmf=3\npsk=Geheim:Schl\\\\uessel 42\n", text)
        self.assertIn("'Neu' offers only WPA3", self.out.getvalue())
        self.assertEqual(self.commands.ran("nmcli", "-t", "-f", "IN-USE,SSID,SIGNAL,SECURITY")[0][-2:],
                         ["--rescan", "auto"])
        self.assert_key_kept()

    def test_wpa2_anywhere_keeps_wpa_psk(self):
        # No connection before: each change is kept at once and drops the profile of the one before.
        self.commands.on(["nmcli", "-t", "-f", "UUID,DEVICE"], (0, "2222:lo\n", ""))
        for lines in (":Neu:70:WPA2 WPA3\n", ":Neu:70:WPA3\n:Neu:40:WPA2\n", ":Neu:70:WPA1 WPA3\n",
                      ":Anders:70:WPA3\n"):
            with self.subTest(lines=lines):
                self.scan_shows(lines)
                self.set({"ssid": "Neu", "password": KEY})
                self.assertIn("[wifi-security]\nkey-mgmt=wpa-psk\npsk=", self.new_profile())

    def test_hidden_keeps_wpa_psk(self):
        self.scan_shows(":Versteckt:70:WPA3\n")
        self.set({"ssid": "Versteckt", "password": KEY, "hidden": True})
        self.assertIn("key-mgmt=wpa-psk\n", self.new_profile())

    def test_a_hex_key_keeps_wpa_psk(self):
        self.scan_shows(":Neu:70:WPA3\n")
        self.set({"ssid": "Neu", "password": "ab" * 32})
        self.assertIn("key-mgmt=wpa-psk\n", self.new_profile())

    def test_a_failed_scan_keeps_wpa_psk_and_goes_on(self):
        self.commands.on(["nmcli", "-t", "-f", "IN-USE,SSID,SIGNAL,SECURITY"], (1, "", "Error: NetworkManager"))
        self.set({"ssid": "Neu", "password": KEY})
        self.assertIn("key-mgmt=wpa-psk\n", self.new_profile())
        self.assertEqual(self.host.wifi.status()["state"], "connected")

    def test_only_wpa3(self):
        self.assertTrue(wifi.only_wpa3(["WPA3"]))
        self.assertTrue(wifi.only_wpa3(["WPA3", "WPA3"]))
        for securities in ([], ["WPA2 WPA3"], ["WPA3", "WPA2"], ["WPA1 WPA3"], ["--"], [""], ["WPA2"]):
            self.assertFalse(wifi.only_wpa3(securities), securities)

    def test_invalid(self):
        for params in ({"ssid": ""}, {"ssid": "x" * 33}, {"ssid": "a\nb"}, {"ssid": "Heim", "password": "kurz"},
                       {"ssid": "Heim", "password": "Geheim\nzeile"}, {"ssid": "Heim", "password": 12345678}):
            self.assertEqual(self.set(params)["error"]["data"]["reason"], "INVALID", params)
        self.assertEqual(self.commands.calls, [])
        self.assert_key_kept()

    def test_one_change_at_a_time(self):
        gate = threading.Event()
        self.commands.on(["nmcli", "--wait"], lambda argv: (gate.wait(5), (0, "", ""))[1])
        self.assertEqual(self.answer("host.wifi_set", {"ssid": "Heim", "password": KEY})["result"]["state"], "trying")
        self.assertEqual(self.answer("host.wifi_set", {"ssid": "Gast"})["error"]["data"]["reason"], "BUSY")
        gate.set()
        with redirect_stdout(self.out):
            self.host.wifi.join()

    def test_without_network_manager(self):
        self.commands.handlers.clear()
        self.assertEqual(self.answer("host.wifi_scan")["error"]["data"]["reason"], "UNSUPPORTED")
        self.assertEqual(self.set({"ssid": "Heim", "password": KEY})["error"]["data"]["reason"], "UNSUPPORTED")

    def test_nmcli_fields(self):
        self.assertEqual(nmcli_fields("a\\:b:c\\\\:"), ["a:b", "c\\", ""])


# Key events as the input device gives them: (code, value), type EV_KEY.
def key_events(*keys):
    return b"".join(gesture.EVENT.pack(0, 0, gesture.EV_KEY, code, value) for code, value in keys)


PRESS = ((25, 1), (25, 0))
DEVICES = """I: Bus=0019 Vendor=0001 Product=0001 Version=0100
N: Name="gpio-keys"
H: Handlers=kbd event2

I: Bus=0019 Vendor=0001 Product=0001 Version=0100
N: Name="key input"
H: Handlers=kbd event5
"""


class SinglePressTest(unittest.TestCase):
    """A press alone opens the window of the login; a burst of presses does not."""

    def take(self, downs, now):
        g = gesture.Gesture(None, None)
        g._downs = list(downs)
        return g.take_single(clock=lambda: now)

    def test_single(self):
        self.assertTrue(self.take([10.0], 12.0))

    def test_judged_only_after_the_gap(self):
        self.assertFalse(self.take([10.0], 11.0))

    def test_burst_is_no_single(self):
        self.assertFalse(self.take([10.0, 11.0], 20.0))
        self.assertFalse(self.take([10.0, 10.5, 11.0, 11.5, 12.0], 20.0))

    def test_single_after_a_burst(self):
        self.assertTrue(self.take([10.0, 10.5, 15.0], 20.0))


class LoginServiceTest(CallsBase):
    """The login inside the service: auth topics go to the login, host.ssh needs the box once a password is set."""

    def setUp(self):
        super().setUp()
        from mowbite_host import auth
        self.auth_mod = auth
        os.makedirs(os.path.dirname(self.paths.mosquitto_unit), exist_ok=True)
        self.write(self.paths.mosquitto_unit, "")
        os.makedirs(os.path.dirname(self.paths.mosquitto_conf), exist_ok=True)
        self.commands.on(["systemctl"], (0, "", ""))
        self.auth = auth.Auth(self.paths, self.commands, at_rest=lambda: None, quiet=lambda: False,
                              info=lambda: {"name": None, "platform": "tron"}, read_topics=lambda: ["robot_state/json"])
        self.auth.prepare(at_rest=True)
        self.auth.publish = lambda topic, text, retain: self.published(topic, text or "null", retain)
        self.auth.connected = lambda: True
        self.host = service.Host(self.paths, self.updater, self.watch, self.fake, self.published, self.commands,
                                 auth=self.auth)

    def test_auth_request_through_the_queue(self):
        request = {"jsonrpc": "2.0", "id": "1", "method": "auth.request_window", "params": {"commit": "x"},
                   "client": "c1"}
        self.host.on_request(Message(self.auth_mod.REQUEST, json.dumps(request).encode(), False))
        item = self.host.requests.get_nowait()
        self.assertTrue(callable(item))
        item()
        answer = self.published.last(self.auth_mod.RESPONSE + "c1")[1]
        self.assertEqual(answer["error"]["data"]["reason"], "INVALID")

    def test_a_request_through_the_login_reaches_the_mower(self):
        request = {"jsonrpc": "2.0", "id": "1", "method": "auth.request_window", "params": {"commit": "x"},
                   "client": "c1"}
        self.host.wifi._reached.clear()
        self.host.on_request(Message(self.auth_mod.REQUEST, json.dumps(request).encode(), False))
        self.assertTrue(self.host.wifi._reached.is_set())

    def test_auth_topic_never_runs_host_methods(self):
        request = {"jsonrpc": "2.0", "id": "1", "method": "host.ssh", "params": {}, "client": "c1"}
        self.host.on_request(Message(self.auth_mod.REQUEST, json.dumps(request).encode(), False))
        self.host.requests.get_nowait()()
        answer = self.published.last(self.auth_mod.RESPONSE + "c1")[1]
        self.assertEqual(answer["error"]["code"], -32601)

    def test_host_ssh_needs_the_box_once_set(self):
        self.auth.login.state = "set"
        answers = self.ask("host.ssh", {"on": True})
        self.assertEqual(answers[0][1]["error"]["data"]["reason"], "AUTH_CONFIRM_NEEDED")
        self.assertEqual(answers[0][1]["error"]["code"], -32001)
        self.auth.login.state = "unset"
        self.assertNotIn("AUTH_CONFIRM_NEEDED", json.dumps(self.ask("host.ssh", {"on": True})))

    # Without a password of the login SSH only goes off; a mower without a key for the press keeps its SSH as it is.
    def test_ssh_needs_a_login_with_a_password(self):
        self.write(self.paths.sshd_mowbite, "")
        self.write(self.paths.shadow, "root:$6$x$y:20000::::::\n")
        self.assertIn("result", self.answer("host.ssh", {"enabled": True}))
        self.host.gesture.config = {"button": "home"}
        for state in ("open", "unset"):
            self.auth.login.state = state
            self.assertEqual(self.answer("host.ssh", {"enabled": True})["error"]["data"]["reason"], "LOGIN_OPEN")
            self.assertIn("result", self.answer("host.ssh", {"enabled": False}))
        self.auth.login.state = "set"
        self.assertIn("enabled", self.host.host_call("host.ssh", {"enabled": True}))

    # The broker of the mower is there but its login did not start.
    def test_no_ssh_while_the_login_did_not_start(self):
        self.write(self.paths.sshd_mowbite, "")
        self.write(self.paths.shadow, "root:$6$x$y:20000::::::\n")
        self.host = service.Host(self.paths, self.updater, self.watch, self.fake, self.published, self.commands,
                                 login_failed=True)
        self.assertEqual(self.answer("host.ssh", {"enabled": True})["error"]["data"]["reason"], "LOGIN_OPEN")
        self.assertIn("result", self.answer("host.ssh", {"enabled": False}))

    # It is prepared again at rest and while no update runs; the host then starts anew.
    def test_a_login_that_did_not_start_is_prepared_again(self):
        self.host = service.Host(self.paths, self.updater, self.watch, self.fake, self.published, self.commands,
                                 login_failed=True)
        restarts, asked, busy = [], [], [True]
        self.host.restart_self = lambda: restarts.append(True)
        self.host.login_again = lambda at_rest: asked.append(at_rest) or len(asked) > 1
        self.updater.busy = lambda: busy[0]
        self.host.look()
        self.assertEqual((asked, restarts), ([], []))
        busy[0] = False
        self.host.look()
        self.assertEqual((asked, restarts), ([True], []))
        self.host.look()
        self.assertEqual((len(asked), restarts), (2, [True]))

    def test_the_login_waits_for_the_installer_and_the_schedule(self):
        calls = []
        self.host.login_default.installer_called = lambda: calls.append(True)
        self.answer("update.set_channel", {"channel": "preview"})
        self.answer("host.confirm_start", {})
        self.assertEqual(len(calls), 2)

        class Rpc:
            reply = None

            def answer(self, method):
                return self.reply if method == "schedule.get" else None
        self.assertEqual(self.host._next_start(), (False, None))
        self.auth.rpc = Rpc()
        for reply, wanted in ((None, (False, None)), ({"error": {}}, (False, None)), ({"result": {}}, (False, None)),
                              ({"result": {"next_start": None}}, (True, None)),
                              ({"result": {"next_start": 1800000000}}, (True, 1800000000))):
            Rpc.reply = reply
            self.assertEqual(self.host._next_start(), wanted)

    def test_status_tells_the_branches(self):
        self.host.connected()
        self.assertIs(self.published.last(self.auth_mod.STATUS)[1]["app_rpc"], True)

    def test_status_names_the_calls_of_the_box(self):
        self.host.connected()
        confirm = self.published.last(self.auth_mod.STATUS)[1]["confirm"]
        self.assertIn("host.wifi_set", confirm)
        # The activation code of an eSIM is a secret like the key of a WLAN.
        self.assertIn("host.esim_add", confirm)
        self.assertIn("ntrip.set", confirm)
        self.assertNotIn("notify.get", confirm)


class FakeHotspot:
    def __init__(self):
        self.calls = []
        self.state = "off"

    def status(self):
        return {"mode": "off", "state": self.state, "reason": None, "devices": 0}

    def set(self, params):
        self.calls.append(params)
        if "color" in params:
            from mowbite_host import hotspot
            raise hotspot.Invalid("color", "host.hotspot_set takes no color")
        return self.status()


class FakeRemote:
    """remote.Remote as the service sees it."""
    PAGE = "https://login.example/a/1"

    def __init__(self):
        self.enabled, self.state, self.calls = False, "off", []

    def status(self):
        return {"enabled": self.enabled, "state": self.state}

    def set(self, params):
        self.calls.append(("set", params))
        self.enabled = params["enabled"]
        self.state = "connecting" if self.enabled else "off"
        return self.status()

    def login(self, params):
        self.calls.append(("login", params))
        self.enabled, self.state = True, "needs_login"
        return {**self.status(), "url": self.PAGE}

    def forget(self, params):
        self.calls.append(("forget", params))
        return self.set({"enabled": False})


class TunnelTest(HostBase):
    """The way from away in the service: its methods, its topic, the page for signing in only in the answer."""

    def with_tunnel(self):
        away = FakeRemote()
        self.host = service.Host(self.paths, self.updater, self.watch, self.fake, self.published, remote=away)
        return away

    def shown(self):
        return [(payload, retain) for topic, payload, retain, *_ in self.published.sent
                if topic == service.HOST_REMOTE]

    def test_a_host_without_the_broker_offers_nothing(self):
        for method in service.REMOTE_METHODS:
            self.assertNotIn(method, self.host.host_status()["methods"])
            self.assertEqual(self.ask(method, {}), [])
        self.host.look()
        self.host.connected()
        self.assertEqual(self.shown(), [])

    def test_the_topic_follows_the_calls_and_the_tunnel(self):
        away = self.with_tunnel()
        self.assertLessEqual(set(service.REMOTE_METHODS), set(self.host.host_status()["methods"]))
        self.host.connected()
        self.assertEqual(self.shown(), [({"enabled": False, "state": "off"}, True)])
        self.host.look()
        self.assertEqual(len(self.shown()), 1)
        self.assertEqual(self.host.host_call("host.remote_login", {})["url"], away.PAGE)
        self.assertEqual(self.shown()[-1], ({"enabled": True, "state": "needs_login"}, True))
        self.assertNotIn(away.PAGE, json.dumps([str(s) for s in self.published.sent]))
        away.state = "on"
        self.host.look()
        self.assertEqual(self.shown()[-1][0]["state"], "on")
        self.host.host_call("host.remote_forget", {})
        self.assertEqual(self.shown()[-1][0], {"enabled": False, "state": "off"})
        self.assertEqual(self.host.host_call("host.remote_get", {}), away.status())
        # A broker that started anew gets it again.
        before = len(self.shown())
        self.host.connected()
        self.assertEqual(len(self.shown()), before + 1)
        self.assertEqual([name for name, _ in away.calls], ["login", "forget", "set"])

    # They go from away too, and what hands over the mower asks for the password once more.
    def test_what_the_interface_says(self):
        here = os.path.dirname(os.path.realpath(__file__))
        with open(os.path.join(here, "..", "..", "src", "mowbite_api", "api.schema.json")) as f:
            methods = json.load(f)["x-methods"]
        for name in service.REMOTE_METHODS:
            self.assertIs(methods[name]["home_only"], False, name)
        self.assertEqual(set(service.REMOTE_METHODS) - set(auth.CONFIRM_HOST), {"host.remote_get"})


class HotspotTest(HostBase):
    """The repeater in the service: its state in the status, its calls only from the box."""

    def test_without_one_the_status_says_null_and_the_box_unsupported(self):
        self.assertIsNone(self.host.host_status()["repeater"])
        self.assertNotIn("hotspot", self.host.host_status())
        for method in ("host.hotspot_get", "host.hotspot_set"):
            with self.assertRaises(Refused) as refused:
                self.host.host_call(method, {}, inside=True)
            self.assertEqual(refused.exception.reason, "UNSUPPORTED")

    def test_status_and_calls(self):
        spot = FakeHotspot()
        self.host = service.Host(self.paths, self.updater, self.watch, self.fake, self.published, hotspot=spot)
        self.assertEqual(self.host.host_status()["repeater"], spot.status())
        # the status goes out again when the repeater changes
        self.host.look()
        sent = len(self.published.sent)
        self.host.look()
        self.assertEqual(len(self.published.sent), sent)
        spot.state = "on"
        self.host.look()
        self.assertEqual(self.published.last(service.HOST_STATUS)[1]["repeater"]["state"], "on")
        # not offered on rpc/request: the host stays silent and lists neither
        for method in ("host.hotspot_get", "host.hotspot_set"):
            self.assertNotIn(method, self.host.host_status()["methods"])
            self.assertEqual(self.ask(method, {}), [])
            with self.assertRaises(Refused) as refused:
                self.host.host_call(method, {})
            self.assertEqual(refused.exception.reason, "INVALID")
        # from the box
        self.assertEqual(self.host.host_call("host.hotspot_get", {}, inside=True), spot.status())
        self.host.host_call("host.hotspot_set", {"mode": "repeater"}, inside=True)
        self.assertEqual(spot.calls, [{"mode": "repeater"}])
        with self.assertRaises(Refused) as refused:
            self.host.host_call("host.hotspot_set", {"color": "green"}, inside=True)
        self.assertEqual((refused.exception.reason, refused.exception.data), ("INVALID", {"field": "color"}))
        # inside opens nothing else
        with self.assertRaises(Refused):
            self.host.host_call("host.no_such", {}, inside=True)


class FakeCellular:
    def __init__(self):
        self.calls = []
        self.allowed = True

    def get(self):
        return {"state": "off", "mode": "off"}

    def set(self, **changes):
        self.calls.append(("set", changes))
        if changes.get("mode") == "sometimes":
            raise cellular.Invalid("mode has to be one of off, always, no_wifi")
        return self.get()

    def restart(self):
        raise Refused("NOT_AT_REST", "the mower is not at rest; the connection is not changed now")

    def esim_list(self, refresh=False):
        self.calls.append(("list", refresh))
        return {"profiles": []}

    def esim_add(self, code, confirmation=None):
        self.calls.append(("add", code, confirmation))
        return {"accepted": True}

    def esim_rename(self, iccid, name):
        self.calls.append(("rename", iccid, name))
        return {"accepted": True}

    def corrections(self, receiving):
        self.calls.append(("corrections", receiving))

    def need(self, seconds):
        self.calls.append(("need", seconds))

    def downloads_allowed(self):
        return self.allowed

    def sms_send(self, number, text, kind="message", done=None):
        self.calls.append(("sms", number, text, kind))
        self.sms_done = done
        if done:
            done(True)
        return {"accepted": True}


class CellularTest(HostBase):
    def setUp(self):
        super().setUp()
        self.mobile = FakeCellular()
        self.host = service.Host(self.paths, self.updater, self.watch, self.fake, self.published, cellular=self.mobile)

    def test_only_with_a_modem(self):
        without = service.Host(self.paths, self.updater, self.watch, self.fake, self.published)
        self.assertFalse(set(service.CELLULAR_METHODS) & set(without.host_status()["methods"]))
        self.assertLessEqual(set(service.CELLULAR_METHODS), set(self.host.host_status()["methods"]))
        self.assertEqual(self.answer("host.cellular_get")["result"]["state"], "off")
        self.host = without
        self.assertEqual(self.ask("host.cellular_get"), [])

    def test_set_takes_only_its_keys_and_passes_null(self):
        self.answer("host.cellular_set", {"mode": "always", "limit_mb": None})
        self.assertEqual(self.mobile.calls[-1], ("set", {"mode": "always", "limit_mb": None}))
        error = self.answer("host.cellular_set", {"mode": "always", "pin": "1234"})["error"]
        self.assertEqual((error["code"], error["data"]["reason"]), (-32602, "INVALID"))
        error = self.answer("host.cellular_set", {"mode": "sometimes"})["error"]
        self.assertEqual((error["code"], error["data"]["reason"]), (-32602, "INVALID"))
        switches = {"updates_cellular": True, "live_cellular": False, "roaming": True}
        self.answer("host.cellular_set", switches)
        self.assertEqual(self.mobile.calls[-1], ("set", switches))

    # A bundle that waited for WLAN is asked for again once the way allows it, not while the net works.
    def test_a_waiting_download_is_asked_again(self):
        class Net:
            working = False

            def busy(self):
                return self.working
        self.updater.net = Net()
        self.assertFalse(self.host._download_waits())
        self.updater.state["origin"]["last"] = {"result": "wifi_wait", "message": "x"}
        self.mobile.allowed = False
        self.assertFalse(self.host._download_waits())
        self.mobile.allowed = True
        self.assertTrue(self.host._download_waits())
        self.updater.net.working = True
        self.assertFalse(self.host._download_waits())
        self.host.cellular = None
        self.updater.net.working = False
        self.assertFalse(self.host._download_waits())

    def test_refusals_and_calls(self):
        error = self.answer("host.cellular_restart")["error"]
        self.assertEqual((error["code"], error["data"]["reason"]), (-32600, "NOT_AT_REST"))
        self.assertEqual(self.answer("host.esim_list", {"refresh": True})["result"], {"profiles": []})
        self.assertEqual(self.mobile.calls[-1], ("list", True))
        self.assertEqual(self.answer("host.esim_list", {"refresh": "yes"})["error"]["data"]["reason"], "INVALID")
        self.answer("host.esim_rename", {"iccid": "8949000000000000001", "name": "Garten"})
        self.assertEqual(self.mobile.calls[-1], ("rename", "8949000000000000001", "Garten"))


class CellularTopicsTest(CellularTest):
    def message(self, topic, data, retained=False):
        payload = data if isinstance(data, bytes) else json.dumps(data).encode()
        self.host.on_message(Message(topic, payload, retained))

    def test_corrections_of_the_os(self):
        self.message(service.CORRECTIONS, {"receiving": False}, retained=True)
        self.message(service.CORRECTIONS, {"receiving": "no"})
        self.message(service.CORRECTIONS, b"{")
        self.assertEqual(self.mobile.calls, [("corrections", False)])

    def test_the_os_asks_for_the_modem(self):
        self.message(service.NEED, {"seconds": 60})
        self.message(service.NEED, {"seconds": 0})
        # Kept by the broker it would ask again at every connect.
        self.message(service.NEED, {"seconds": 60}, retained=True)
        for bad in (True, "60", None, -1, float("nan"), float("inf")):
            self.message(service.NEED, {"seconds": bad})
        self.message(service.NEED, {})
        self.assertEqual(self.mobile.calls, [("need", 60), ("need", 0)])

    def test_sms_through_the_gate(self):
        alarm = {"number": "+491701234567", "kind": "alarm", "text": "Mower taken", "owner": True,
                 "position": {"lat": 52.1, "lon": 7.6}}
        self.message(service.SMS, alarm)
        # Kept by the broker: never again; the cooldown of the kind holds the second.
        self.message(service.SMS, alarm, retained=True)
        self.message(service.SMS, alarm)
        sent = [c for c in self.mobile.calls if c[0] == "sms"]
        self.assertEqual(len(sent), 1)
        self.assertEqual(sent[0][1], "+491701234567")
        self.assertIn("maps.google.com/?q=52.100000,7.600000", sent[0][2])
        # Without owner no position; a bad number is dropped.
        self.message(service.SMS, {**alarm, "number": "+491709999999", "owner": False})
        self.assertNotIn("maps", [c for c in self.mobile.calls if c[0] == "sms"][-1][2])
        with redirect_stdout(StringIO()):
            self.message(service.SMS, {**alarm, "number": "0170"})
        self.assertEqual(len([c for c in self.mobile.calls if c[0] == "sms"]), 2)

    def test_the_event_tells_what_became_of_an_sms(self):
        self.message(service.SMS, {"number": "+491701234567", "kind": "alarm", "text": "x", "id": "7"})
        self.message(service.SMS, {"number": "+491701234567", "kind": "alarm", "text": "x"})
        self.mobile.sms_done(False, "SMS_REJECTED", "+CMS ERROR: 350")
        events = [sent[1] for sent in self.published.sent if sent[0] == auth.EVENT]
        self.assertEqual(events, [
            {"type": "SMS", "kind": "alarm", "result": "sent", "severity": "info", "resume": "auto", "sms_id": "7"},
            {"type": "SMS", "kind": "alarm", "result": "held", "severity": "warning", "resume": "auto",
             "reason": "SMS_COOLDOWN"},
            {"type": "SMS", "kind": "alarm", "result": "failed", "severity": "warning", "resume": "auto", "sms_id": "7",
             "reason": "SMS_REJECTED", "detail": "+CMS ERROR: 350"}])

    def test_without_a_modem_nothing(self):
        self.host = service.Host(self.paths, self.updater, self.watch, self.fake, self.published)
        self.message(service.SMS, {"number": "+491701234567", "kind": "alarm", "text": "x"})
        self.assertEqual(self.mobile.calls, [])


class MobileOfTest(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.root)
        self.paths = paths_mod.Paths(self.root, os.path.join(self.root, "data"))
        self.sent = Published()

    def test_only_the_platforms_with_a_modem(self):
        self.assertIsNone(main.mobile_of(self.paths, "nx60i", self.sent, lambda: True))
        self.assertIsInstance(main.mobile_of(self.paths, "tron", self.sent, lambda: True), cellular.Cellular)
        # the table of rules of the service is the one the modem holds its part in
        table = object()
        self.assertIs(main.mobile_of(self.paths, "tron", self.sent, lambda: True, table).firewall, table)

    def test_event_and_route(self):
        mobile = main.mobile_of(self.paths, "tron", self.sent, lambda: True)
        mobile.on_change({"state": "fault", "mode": "always"})
        mobile.on_route("usb0")
        mobile.on_route(None)
        self.assertEqual(self.sent.sent[0][:3], (auth.EVENT, {"type": "CELLULAR", "severity": "warning", "resume": "auto",
                                                              "cellular": {"state": "fault", "mode": "always"}},
                                                 False))
        self.assertEqual(self.sent.sent[1][:3], (service.HOST_ROUTE, {"interface": "usb0"}, True))
        self.assertEqual(self.sent.sent[2][:3], (service.HOST_ROUTE, {"interface": None}, True))

    def test_wifi_link_from_the_kernel(self):
        net = os.path.join(self.root, "sys/class/net")
        for name, wireless, state in (("eth0", False, "up"), ("wlan0", True, "dormant")):
            os.makedirs(os.path.join(net, name, "wireless") if wireless else os.path.join(net, name))
            with open(os.path.join(net, name, "operstate"), "w") as f:
                f.write(state + "\n")
        self.assertFalse(wifi.link_up(self.paths))
        with open(os.path.join(net, "wlan0", "operstate"), "w") as f:
            f.write("up\n")
        self.assertTrue(wifi.link_up(self.paths))


class GestureTest(CallsBase):
    def setUp(self):
        super().setUp()
        self.profile = os.path.join(self.paths.nm_connections, "mowbite-setup.nmconnection")
        self.write(self.paths.wifi_gesture, f"# key\ndevice=key input\ncode=25\ntone_device=plughw:CARD=x\n"
                                            f"unit=ap.service\nprofile={self.profile}\nbutton=on_ok\n")
        self.write(self.paths.input_devices, DEVICES)
        self.write(self.profile, "[connection]\n")
        self.commands.on(["nmcli", "-t", "-f", "TYPE,STATE", "device"],
                         (0, "wifi:disconnected\nwifi:unavailable\n", ""))
        self.commands.on(["systemctl", "--no-block", "restart", "ap.service"], (0, "", ""))
        self.commands.on(["aplay"], (0, "", ""))
        self.host = service.Host(self.paths, self.updater, self.watch, self.fake, self.published, self.commands)
        # As start() reads it, without the thread that reads the device.
        self.host.gesture.config = gesture.read_config(self.paths.wifi_gesture)
        self.out = StringIO()

    def press(self, events, clock=lambda: 0.0):
        os.makedirs(self.paths.dev_input, exist_ok=True)
        with open(os.path.join(self.paths.dev_input, "event5"), "wb") as f:
            f.write(events)
        self.host.gesture.read(self.counter, clock)

    def gesture(self):
        self.counter = gesture.Counter()
        self.press(key_events(*PRESS * gesture.PRESSES))
        with redirect_stdout(self.out):
            self.host.look()
        self.host.gesture.player.join(5)

    def test_counts_short_presses_of_its_key_within_the_window(self):
        self.counter = gesture.Counter()
        # Four presses, other keys and the code of a long press do not count.
        self.press(key_events(*PRESS * 4, (38, 1), (38, 0), (31, 1), (31, 0)))
        self.assertFalse(self.host.gesture.take())
        self.press(key_events(*PRESS))
        self.assertTrue(self.host.gesture.take())
        self.assertFalse(self.host.gesture.take())
        # Spread over more than the window: never five within it (the clock is read at down and at up).
        times = iter([t for t in (0.0, 1.5, 3.0, 4.5, 6.0, 7.5) for _ in range(2)])
        self.counter = gesture.Counter()
        self.press(key_events(*PRESS * 6), clock=lambda: next(times))
        self.assertFalse(self.host.gesture.take())

    def test_a_held_key_never_counts(self):
        # Four short presses as gpio-keys sends them, then the key held for switching off: no gesture.
        times = iter([0.0, 0.2, 0.5, 0.7, 1.0, 1.2, 1.5, 1.7, 2.0, 2.0 + gesture.LONG_PRESS_S])
        self.counter = gesture.Counter()
        self.press(key_events(*PRESS * 5), clock=lambda: next(times))
        self.assertFalse(self.host.gesture.take())
        # A repeat (value 2) or a release without a press counts nothing either.
        self.counter = gesture.Counter()
        self.press(key_events((25, 0), *(((25, 1), (25, 2), (25, 0)) * 4)))
        self.assertFalse(self.host.gesture.take())
        self.press(key_events(*PRESS))
        self.assertTrue(self.host.gesture.take())

    def test_opens_the_setup_wlan_with_the_rising_tone(self):
        before = time.time()
        self.gesture()
        until = int(files.read_text(self.paths.setup_ap_until))
        self.assertTrue(before + gesture.OPEN_S - 1 <= until <= time.time() + gesture.OPEN_S)
        self.assertEqual(self.commands.ran("systemctl"), [["systemctl", "--no-block", "restart", "ap.service"]])
        self.assertEqual(self.host.host_status()["setup_wifi"], {"until": until})
        self.assertEqual(self.published.last(service.HOST_STATUS)[1]["setup_wifi"], {"until": until})
        self.assertEqual(self.commands.ran("aplay"), [["aplay", "-q", "-D", "plughw:CARD=x", self.paths.tone_opened]])
        with open(self.paths.tone_opened, "rb") as f:
            self.assertEqual(f.read(4), b"RIFF")
        self.assertIn("setup WLAN opened by the buttons", self.out.getvalue())

        # Again while open, where the access point counts as a connected WLAN: the deadline moves, no restart.
        self.commands.on(["nmcli", "-t", "-f", "TYPE,STATE", "device"], (0, "wifi:connected\n", ""))
        self.write(self.paths.setup_ap_until, f"{until - 600}\n")
        self.gesture()
        # The second may have turned since the first gesture.
        self.assertLessEqual(abs(int(files.read_text(self.paths.setup_ap_until)) - until), 1)
        self.assertEqual(len(self.commands.ran("systemctl")), 1)
        self.assertEqual(self.commands.ran("aplay")[-1][-1], self.paths.tone_opened)

        # The unit removed the file when it ended (wlan0 connected): closed.
        os.remove(self.paths.setup_ap_until)
        self.host.look()
        self.assertIsNone(self.host.host_status()["setup_wifi"])
        self.assertFalse(os.path.exists(self.paths.setup_ap_until))

    def test_the_tones_are_low_and_a_file_of_another_level_is_written_anew(self):
        wav = gesture.tone_wav(gesture.OPENED)
        with wave.open(BytesIO(wav)) as w:
            peak = max(abs(v) for v in array.array("h", w.readframes(w.getnframes())))
        self.assertTrue(3000 < peak <= 4000, peak)
        # The file of the host before lies in /run until the next boot.
        os.makedirs(os.path.dirname(self.paths.tone_opened), exist_ok=True)
        with open(self.paths.tone_opened, "wb") as f:
            f.write(b"RIFF of the host before")
        self.gesture()
        with open(self.paths.tone_opened, "rb") as f:
            self.assertEqual(f.read(), wav)

    def test_the_sounds_of_the_login_are_drops_that_ring_out(self):
        for chime in (auth.Tones.REQUEST, auth.Tones.OPENED, auth.Tones.CLOSED, auth.Tones.REFUSED):
            with wave.open(BytesIO(gesture.chime_wav(chime))) as w:
                samples = array.array("h", w.readframes(w.getnframes()))
            self.assertEqual(max(abs(v) for v in samples), gesture.TONE_LEVEL, chime.name)
            self.assertLess(abs(samples[-1]), 20, chime.name)
            self.assertLess(len(samples) / gesture.TONE_RATE, 0.6, chime.name)
        self.host.gesture.play(auth.Tones.OPENED)
        self.host.gesture.player.join(5)
        path = os.path.join(os.path.dirname(self.paths.tone_opened), "tone-login-opened.wav")
        self.assertEqual(self.commands.ran("aplay"), [["aplay", "-q", "-D", "plughw:CARD=x", path]])
        with open(path, "rb") as f:
            self.assertEqual(f.read(), gesture.chime_wav(auth.Tones.OPENED))

    def test_a_deadline_that_passed_closes_it(self):
        self.gesture()
        self.write(self.paths.setup_ap_until, f"{int(time.time()) - 1}\n")
        self.host.look()
        self.assertIsNone(self.host.host_status()["setup_wifi"])

    def refused(self, why, restarts=0):
        self.gesture()
        self.assertEqual(len(self.commands.ran("systemctl")), restarts)
        self.assertFalse(os.path.exists(self.paths.setup_ap_until))
        self.assertIsNone(self.host.host_status()["setup_wifi"])
        self.assertEqual(self.commands.ran("aplay"), [["aplay", "-q", "-D", "plughw:CARD=x", self.paths.tone_refused]])
        self.assertIn(f"setup WLAN not opened: {why}", self.out.getvalue())

    def test_an_os_that_runs_has_to_idle(self):
        self.install()
        self.fake.session(state="MOWING")
        self.refused("the OS is not at rest: MowBite OS is MOWING")

    def test_an_idle_os_lets_it_open(self):
        self.install()
        self.gesture()
        self.assertEqual(len(self.commands.ran("systemctl")), 1)

    def test_not_next_to_a_connected_wlan(self):
        self.commands.on(["nmcli", "-t", "-f", "TYPE,STATE", "device"], (0, "wifi:connected\n", ""))
        self.refused("the mower has a WLAN connection")

    def test_not_without_the_setup_profile(self):
        os.remove(self.profile)
        self.refused("no setup profile")

    def test_a_failed_restart_leaves_it_closed(self):
        self.commands.on(["systemctl", "--no-block", "restart", "ap.service"], (1, "", "Unit not found"))
        self.refused("systemctl: Unit not found", restarts=1)

    def test_without_the_file_of_the_platform_no_gesture(self):
        os.remove(self.paths.wifi_gesture)
        host = service.Host(self.paths, self.updater, self.watch, self.fake, self.published, self.commands)
        host.gesture.start()
        self.assertIsNone(host.gesture._thread)
        self.assertIsNone(host.host_status()["setup_wifi"])
        self.assertIsNone(host.host_status()["setup_wifi_gesture"])

    def test_the_app_learns_the_gesture(self):
        self.assertEqual(self.host.host_status()["setup_wifi_gesture"],
                         {"button": "on_ok", "presses": 5, "within_s": 5.0, "open_s": 1800})
        self.host.gesture.config.pop("button")
        self.assertIsNone(self.host.host_status()["setup_wifi_gesture"]["button"])

    def test_the_device_is_found_by_its_name(self):
        self.assertEqual(gesture.find_device(self.paths, "key input"), os.path.join(self.paths.dev_input, "event5"))
        self.assertIsNone(gesture.find_device(self.paths, "key"))
        spot = gesture.Gesture(self.paths, self.commands)
        self.assertFalse(spot.key_there())
        for device, there in (("key input", True), ("key", False)):
            spot.config = {"device": device}
            self.assertIs(spot.key_there(), there)
        self.assertEqual(gesture.read_config(self.paths.wifi_gesture),
                         {"device": "key input", "code": 25, "tone_device": "plughw:CARD=x", "unit": "ap.service",
                          "profile": self.profile, "button": "on_ok"})
        for broken in ("code=x", "unit="):
            self.write(self.paths.wifi_gesture, files.read_text(self.paths.wifi_gesture) + broken + "\n")
            self.assertIsNone(gesture.read_config(self.paths.wifi_gesture))


class SshTest(CallsBase):
    def setUp(self):
        super().setUp()
        self.write(self.paths.sshd_mowbite, "PermitRootLogin prohibit-password\n")
        self.write(self.paths.shadow, "root:*:20000:0:99999:7:::\nmkay:!:20000::::::\n")
        self.enabled = "disabled"
        self.commands.on(["systemctl", "is-enabled", "ssh.socket"],
                         lambda argv: (0 if self.enabled == "enabled" else 1, self.enabled + "\n", ""))
        self.commands.on(["systemctl", "enable"], lambda argv: (setattr(self, "enabled", "enabled"), (0, "", ""))[1])
        self.commands.on(["systemctl", "disable"], lambda argv: (setattr(self, "enabled", "disabled"), (0, "", ""))[1])
        self.commands.on(["chpasswd"], lambda argv: (self.write(self.paths.shadow, "root:$6$x$y:20000::::::\n"),
                                                     (0, "", ""))[1])

    def test_off_from_the_start_and_on_with_a_password(self):
        self.assertEqual(self.host.host_status()["ssh"], {"enabled": False, "password": False, "turned_off": None})
        answer = self.answer("host.ssh", {"enabled": True, "password": "garden-mower"})
        self.assertEqual(answer["result"], {"enabled": True, "password": True, "turned_off": None})
        self.assertEqual(self.commands.ran("systemctl", "enable"), [["systemctl", "enable", "--now", "ssh.socket"]])
        # The password only over stdin, never in argv.
        self.assertIn("root:garden-mower\n", self.commands.inputs)
        self.assertFalse(any("garden-mower" in " ".join(call) for call in self.commands.calls))
        self.assertEqual(self.published.last(service.HOST_STATUS)[1]["ssh"], answer["result"])

    def test_off_and_on_again_keeps_the_password_and_a_new_one_needs_no_old(self):
        self.answer("host.ssh", {"enabled": True, "password": "garden-mower"})
        off = self.answer("host.ssh", {"enabled": False})["result"]
        self.assertEqual(off, {"enabled": False, "password": True, "turned_off": None})
        self.assertEqual(self.commands.ran("systemctl", "disable"),
                         [["systemctl", "disable", "--now", "ssh.socket", "ssh.service"]])
        self.assertEqual(self.answer("host.ssh", {"enabled": True})["result"], {**off, "enabled": True})
        self.assertIn("result", self.answer("host.ssh", {"enabled": True, "password": "another-one"}))
        self.assertEqual(len(self.commands.ran("chpasswd")), 2)

    def test_on_without_any_password_is_refused(self):
        error = self.answer("host.ssh", {"enabled": True})["error"]
        self.assertEqual(error["data"]["reason"], "NO_PASSWORD")
        self.assertEqual(self.commands.ran("systemctl", "enable"), [])

    def test_bad_params(self):
        for params in ({}, {"enabled": "yes"}, {"enabled": True, "password": "short"},
                       {"enabled": True, "password": "x" * 129}, {"enabled": True, "password": "line\nbreak!"},
                       {"enabled": False, "password": "garden-mower"}):
            error = self.answer("host.ssh", params)["error"]
            self.assertEqual((error["code"], error["data"]["reason"]), (service.INVALID_PARAMS, "INVALID"), params)
        self.assertEqual(self.commands.ran("chpasswd"), [])

    def test_a_failure_is_told_and_the_status_stays_true(self):
        self.commands.on(["systemctl", "enable"], (1, "", "Unit ssh.socket not found."))
        error = self.answer("host.ssh", {"enabled": True, "password": "garden-mower"})["error"]
        self.assertEqual(error["data"]["reason"], "FAILED")
        self.assertEqual(self.host.host_status()["ssh"], {"enabled": False, "password": True, "turned_off": None})

    def test_not_on_a_mower_without_the_sshd_config_of_mowbite(self):
        os.remove(self.paths.sshd_mowbite)
        self.assertIsNone(self.host.host_status()["ssh"])
        self.assertEqual(self.answer("host.ssh", {"enabled": True})["error"]["data"]["reason"], "UNSUPPORTED")


class ProbeTest(unittest.TestCase):
    def test_answers_and_bits(self):
        rpc = FakeRpc()
        check = probe.Probe(rpc, api_of_running=lambda: 14)
        self.assertFalse(check.hears())
        check.on_robot_state(json.dumps({"current_state": "IDLE", "emergency_reason": 1 << 1}))
        self.assertTrue(check.hears())
        check._state_t -= probe.STATE_FRESH
        self.assertFalse(check.hears())
        check.on_robot_state(json.dumps({"current_state": "IDLE", "emergency_reason": 1 << 1}))
        check.begin()
        time.sleep(0.01)
        since = time.time()
        # The robot_state of the old OS does not count for the new one.
        self.assertEqual(check(since), (False, "no robot_state from the new OS"))
        check.on_robot_state(json.dumps({"current_state": "IDLE", "emergency_reason": 1 << 1}))
        self.assertEqual(check(since), (True, "api 14, IDLE"))
        # A bit that stood before does not fail it; a new one does.
        self.assertEqual(check.settled()[0], True)
        check.on_robot_state(json.dumps({"current_state": "IDLE", "emergency_reason": (1 << 1) | (1 << 12)}))
        self.assertEqual(check.settled(), (False, "emergency since the update: FIRMWARE_INCOMPATIBLE"))
        check.on_robot_state(json.dumps({"current_state": "IDLE", "emergency_reason": 1 << 2}))
        self.assertEqual(check.settled()[0], True)
        rpc.answers["system.info"] = {"api": 13}
        self.assertEqual(check(since), (False, "system.info says api 13, the bundle 14"))
        # The charge for the gate of a kernel update: only from a fresh robot_state that tells it.
        self.assertIsNone(check.power())
        for level in (None, True, "0.5", -0.1, 1.5):
            check.on_robot_state(json.dumps({"battery_percentage": level, "is_charging": 1}))
            self.assertIsNone(check.power(), level)
        check.on_robot_state(json.dumps({"battery_percentage": 0.5, "is_charging": 1}))
        self.assertEqual(check.power(), (50.0, True))
        check.on_robot_state(json.dumps({"battery_percentage": 1, "is_charging": 0}))
        self.assertEqual(check.power(), (100.0, False))
        check._state_t -= probe.STATE_FRESH + 1
        self.assertIsNone(check.power())
        rpc.answers["rpc.methods"] = ["rpc.methods"]
        self.assertFalse(check(since)[0])

    # A first installation with hardware off: no driver, TIMEOUT_INPUTS and FIRMWARE_INCOMPATIBLE stand from the start.
    def test_without_hardware_only_service_not_ready_fails(self):
        hardware = [False]
        check = probe.Probe(FakeRpc(), hardware=lambda: hardware[0])
        check.begin()
        check.on_robot_state(json.dumps({"current_state": "IDLE", "emergency_reason": (1 << 1) | (1 << 12)}))
        self.assertEqual(check.settled(), (True, ""))
        check.on_robot_state(json.dumps({"current_state": "IDLE", "emergency_reason": (1 << 1) | (1 << 8)}))
        self.assertEqual(check.settled(), (False, "emergency since the update: SERVICE_NOT_READY"))
        hardware[0] = True
        check.on_robot_state(json.dumps({"current_state": "IDLE", "emergency_reason": 1 << 1}))
        self.assertEqual(check.settled(), (False, "emergency since the update: TIMEOUT_INPUTS"))

    # The probe of the host reads MOWBITE_HARDWARE as run-os does: the last file wins, only false is off.
    def test_the_host_probe_follows_the_environment_files(self):
        from mowbite_host import broker
        from mowbite_host.paths import Paths
        prefix = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, prefix)
        paths = Paths(prefix)
        for path in paths.env_files:
            os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(paths.env_files[0], "w") as f:
            f.write("MOWBITE_HARDWARE=false\n")
        check = broker.attach(paths, "probe-test", [])[2]
        self.assertFalse(check.hardware())
        with open(paths.env_files[1], "w") as f:
            f.write("MOWBITE_HARDWARE=true\n")
        self.assertTrue(check.hardware())
        os.remove(paths.env_files[0])
        os.remove(paths.env_files[1])
        self.assertTrue(check.hardware())

    def test_unreadable_payloads_are_dropped(self):
        check = probe.Probe(FakeRpc())
        check.on_robot_state(json.dumps({"current_state": "IDLE", "emergency_reason": 1 << 1}))
        check.on_robot_state(b"[" * 100000)
        self.assertEqual(check.bits(), 1 << 1)
        probe.OsRpc(None).on_answer(b"[" * 100000)

    def test_health_takes_the_last_word_of_settled(self):
        class Settles:
            def __init__(self):
                self.begun = 0

            def begin(self):
                self.begun += 1

            def __call__(self, since):
                return True, "ok"

            def settled(self):
                return False, "emergency since the update: SERVICE_NOT_READY"

        class Running:
            def active(self):
                return True

            def show(self):
                return "active", None, 1

        root = tempfile.mkdtemp()
        try:
            from mowbite_host import paths
            where = paths.Paths(root)
            checker = Settles()
            health = installer.Health(where, Running(), checker, wait=0, stable=0, every=0)
            health.once = lambda since, entered: (True, "ok", 1)
            health.begin()
            self.assertEqual(health.wait_healthy(0), (False, "emergency since the update: SERVICE_NOT_READY"))
            self.assertEqual(checker.begun, 1)
        finally:
            shutil.rmtree(root)


@unittest.skipUnless(shutil.which("mosquitto"), "no mosquitto")
class BrokerTest(unittest.TestCase):
    """mowbite-host against a private mosquitto: answers with correlation, statuses, last will."""

    def setUp(self):
        from mowbite_host import broker
        self.broker = broker
        self.dir = tempfile.mkdtemp()
        self.port = support.free_port()
        self.mosquitto = support.mosquitto(self.dir, self.port)

    def tearDown(self):
        support.end(self.mosquitto)
        shutil.rmtree(self.dir)

    def client(self, name, subscriptions, will=None):
        got = []
        arrived = threading.Condition()

        def on_message(message):
            with arrived:
                got.append(message)
                arrived.notify_all()
        c = self.broker.Broker("127.0.0.1", self.port, name, subscriptions, on_message, will=will)
        c.start()
        deadline = time.time() + 5
        while not c.connected and time.time() < deadline:
            time.sleep(0.02)
        self.assertTrue(c.connected)
        return c, got, arrived

    def test_a_client_id_nobody_can_know(self):
        ids = {self.broker.Broker("127.0.0.1", self.port, "host", [], None).client._client_id for _ in range(2)}
        self.assertEqual(len(ids), 2)

    def wait_for(self, got, arrived, test):
        with arrived:
            arrived.wait_for(lambda: any(test(m) for m in got), timeout=5)
        return [m for m in got if test(m)]

    def test_answer_status_and_last_will(self):
        os_side, os_got, os_arrived = self.client("os", [("rpc/request", 1)])
        host, host_got, host_arrived = self.client(
            "host", [("rpc/request", 1)], will=(service.HOST_STATUS, service.OFFLINE))
        rpc = probe.OsRpc(host)
        host._on_message = lambda m: rpc.on_answer(m.payload) if m.topic == host.answers else host_got.append(m)
        # A call of the host to the OS goes out with its own response topic and comes back.
        def answer_os(message):
            request = json.loads(message.payload)
            if request["method"] == "system.hold":
                hear(message)
            os_side.publish(message.response_topic, json.dumps({"jsonrpc": "2.0", "id": request["id"],
                                                                "result": ["system.hold"]}))
        hear = os_side._on_message
        os_side._on_message = answer_os
        self.assertEqual(rpc.call("rpc.methods"), ["system.hold"])
        rpc.request_hold(600)
        rpc.release_hold()
        self.assertTrue(self.wait_for(os_got, os_arrived, lambda m: json.loads(m.payload)["params"]["seconds"] == 0))
        self.assertEqual([json.loads(m.payload)["params"] for m in os_got],
                         [{"seconds": 600, "owner": "host"}, {"seconds": 0, "owner": "host"}])
        # Retained status for the bridge and the app, then the last will when the host dies.
        host.publish(service.HOST_STATUS, json.dumps({"schema": 1, "online": True}), True)
        watcher, got, arrived = self.client("app", [(service.HOST_STATUS, 1)])
        self.assertTrue(self.wait_for(got, arrived, lambda m: json.loads(m.payload).get("online") is True))
        host.client._sock.close()
        host.client.loop_stop()
        offline = self.wait_for(got, arrived, lambda m: json.loads(m.payload) == {"schema": 1, "online": False})
        self.assertTrue(offline)
        watcher.stop()
        os_side.stop()

    # A request of the host to the OS that came back to the host would count as one that reached the mower.
    def test_the_hosts_own_request_does_not_come_back(self):
        os_side, os_got, os_arrived = self.client("os", [("rpc/request", 1)])
        host, got, arrived = self.client("host", [("rpc/request", 1)])
        app, _, _ = self.client("app", [])

        def call(m):
            return json.loads(m.payload)["id"]
        self.assertTrue(host.request(json.dumps({"jsonrpc": "2.0", "id": "own", "method": "system.hold"})))
        self.assertTrue(self.wait_for(os_got, os_arrived, lambda m: call(m) == "own"))
        app.publish("rpc/request", json.dumps({"jsonrpc": "2.0", "id": "app", "method": "host.status"}))
        self.assertTrue(self.wait_for(got, arrived, lambda m: call(m) == "app"))
        self.assertEqual([call(m) for m in got], ["app"])
        for client in (app, host, os_side):
            client.stop()

    def test_an_error_in_a_handler_does_not_end_the_loop(self):
        host, got, arrived = self.client("host", [("rpc/request", 1)])
        on_message = host._on_message

        def fails_once(message):
            if message.payload == b"first":
                raise RuntimeError("handler failed")
            on_message(message)
        host._on_message = fails_once
        sender, _, _ = self.client("app", [])
        sender.publish("rpc/request", b"first")
        sender.publish("rpc/request", b"second")
        self.assertTrue(self.wait_for(got, arrived, lambda m: m.payload == b"second"))
        sender.stop()
        host.stop()

    def test_request_with_correlation_answered_by_the_host(self):
        app, got, arrived = self.client("app", [("rpc/response/app-1", 1)])
        try:
            from paho.mqtt.packettypes import PacketTypes
            from paho.mqtt.properties import Properties

            class Answers:
                def status(self):
                    return {"phase": "idle"}

                def remember_app(self, version):
                    pass

                def base_changed(self):
                    pass

            host = None

            def route(message):
                host.on_request(message)
            client = self.broker.Broker("127.0.0.1", self.port, "host", [("rpc/request", 1)], route)
            host = service.Host(paths_mod.Paths(self.dir), Answers(), None, None, client.publish)
            client.start()
            deadline = time.time() + 5
            while not client.connected and time.time() < deadline:
                time.sleep(0.02)
            props = Properties(PacketTypes.PUBLISH)
            props.ResponseTopic = "rpc/response/app-1"
            props.CorrelationData = b"\x01corr"
            app.client.publish("rpc/request", json.dumps({"jsonrpc": "2.0", "id": 7, "method": "update.status"}),
                               qos=1, properties=props)
            host.handle(*host.requests.get(timeout=5))
            answer = self.wait_for(got, arrived, lambda m: m.topic == "rpc/response/app-1")[0]
            self.assertEqual(json.loads(answer.payload), {"jsonrpc": "2.0", "id": 7, "result": {"phase": "idle"}})
            self.assertEqual(answer.correlation, b"\x01corr")
            client.stop()
        finally:
            app.stop()


@unittest.skipUnless(shutil.which("mosquitto"), "no mosquitto")
class ArmedBrokerTest(CallsBase):
    """mowbite-host as main.py runs it behind an armed login: the broker with the files the host writes, the host on
    the internal listener with its main loop, a device account of the app on the outer one with MQTT 5."""

    DEVICE = {"id": "abcdefghij", "kind": "device", "name": "Phone", "created": 0}
    APP_ID = "mb_qd9G7J9z2gDj4oCAt-kkmA"

    def setUp(self):
        super().setUp()
        import signal
        import subprocess
        import paho.mqtt.client as mqtt
        from mowbite_host import broker
        self.mqtt = mqtt
        os.makedirs(os.path.dirname(self.paths.mosquitto_unit), exist_ok=True)
        self.write(self.paths.mosquitto_unit, "")
        os.makedirs(os.path.dirname(self.paths.mosquitto_conf), exist_ok=True)
        # mosquitto reads its files as the user mosquitto once it gave up root.
        os.chmod(self.root, 0o755)
        self.process = None

        def start_broker():
            if self.process:
                support.end(self.process)
            self.process = subprocess.Popen(["mosquitto", "-c", self.paths.mosquitto_conf],
                                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            deadline = time.time() + 5
            while time.time() < deadline:
                try:
                    socket.create_connection(("127.0.0.1", outer), 0.2).close()
                    return
                except OSError:
                    time.sleep(0.05)

        def systemctl(argv):
            if argv[1] == "restart":
                start_broker()
            elif argv[1] == "kill" and self.process:
                self.process.send_signal(signal.SIGHUP)
                time.sleep(0.3)
            return 0, "", ""
        self.commands.on(["systemctl"], systemctl)
        self.auth = auth.Auth(self.paths, self.commands, at_rest=lambda: None, quiet=lambda: False,
                              info=lambda: {"name": None, "platform": "tron"},
                              read_topics=lambda: [service.HOST_STATUS, service.HOST_FIRMWARE,
                                                                service.UPDATE_STATUS])
        self.auth.files.ports = tuple(support.free_port() for _ in range(5))
        internal, outer, *_ = self.auth.files.ports
        self.device_key = "devicekey"
        self.auth.login.state = "unset"
        self.auth.login._accounts.append({**self.DEVICE, "key_hash": auth.key_line(self.device_key)})
        self.assertEqual(self.auth.prepare(at_rest=True), "login")

        host = None
        # The routing of broker.attach and main.run, on the port of this broker.
        self.client = broker.Broker("127.0.0.1", internal, "mowbite-host",
                                    [("rpc/request", 1), *self.auth.subscriptions()],
                                    on_message=lambda m: host and host.on_message(m),
                                    on_connect=lambda: host and host.connected(),
                                    will=(service.HOST_STATUS, service.OFFLINE), login=("host", self.auth.host_key))
        self.auth.publish = self.client.publish
        self.auth.connected = lambda: self.client.connected
        host = self.host = service.Host(self.paths, self.updater, self.watch, self.fake, self.client.publish,
                                        self.commands, auth=self.auth, cellular=FakeCellular())
        self.updater.on_change = self.host.update_changed
        self.client.start()
        self.stopping = threading.Event()
        self.loop = threading.Thread(target=self.host.run, kwargs={"stop": self.stopping.is_set}, daemon=True)
        self.loop.start()
        self.app = self.device()

    def tearDown(self):
        self.app.loop_stop()
        self.app.disconnect()
        self.stopping.set()
        self.loop.join(5)
        self.client.stop()
        if self.process:
            support.end(self.process)
        super().tearDown()

    # The app as it connects once signed in: its client id, MQTT 5, its own response topic and the retained statuses.
    def device(self):
        self.got = {}
        self.arrived = threading.Condition()

        def message(client, userdata, m):
            with self.arrived:
                self.got.setdefault(m.topic, []).append(json.loads(m.payload))
                self.arrived.notify_all()
        app = self.mqtt.Client(client_id=self.APP_ID, protocol=self.mqtt.MQTTv5)
        app.username_pw_set("d-" + self.DEVICE["id"], self.device_key)
        app.on_message = message
        app.on_connect = lambda c, *_: c.subscribe([("rpc/response", 0), ("rpc/response/" + self.APP_ID, 0),
                                                    (service.HOST_STATUS, 0), (service.UPDATE_STATUS, 0)])
        app.connect("127.0.0.1", self.auth.files.ports[1])
        app.loop_start()
        return app

    def wait(self, topic, test=lambda payload: True):
        with self.arrived:
            self.arrived.wait_for(lambda: any(test(p) for p in self.got.get(topic, [])), timeout=8)
            return [p for p in self.got.get(topic, []) if test(p)]

    def call(self, method, params):
        from paho.mqtt.packettypes import PacketTypes
        from paho.mqtt.properties import Properties
        props = Properties(PacketTypes.PUBLISH)
        props.ResponseTopic = "rpc/response/" + self.APP_ID
        self.app.publish("rpc/request", json.dumps({"jsonrpc": "2.0", "method": method, "params": params,
                                                    "id": "app-" + method}), properties=props)
        answers = self.wait("rpc/response/" + self.APP_ID, lambda p: p.get("id") == "app-" + method)
        self.assertTrue(answers, f"{method} not answered")
        return answers[0]

    def test_host_answers_a_signed_in_device(self):
        self.assertTrue(self.wait(service.HOST_STATUS, lambda p: p.get("online") is True))
        self.assertTrue(self.wait(service.UPDATE_STATUS))
        version = {"app_version": "1.5.0-preview.27"}
        self.assertIn("components", self.call("update.status", version)["result"])
        self.assertIn("components", self.call("update.check", version)["result"])
        self.assertEqual(self.call("host.cellular_get", {})["result"]["mode"], "off")

    def test_only_the_account_uses_its_branch(self):
        # The bridge's side: the internal account that may read and write everything.
        seen, arrived = [], threading.Condition()

        def message(client, userdata, m):
            with arrived:
                seen.append(m.topic)
                arrived.notify_all()
        bridge = self.mqtt.Client(client_id="bridge-test", protocol=self.mqtt.MQTTv5)
        bridge.username_pw_set("host", self.auth.host_key)
        bridge.on_message = message
        subscribed = threading.Event()
        bridge.on_subscribe = lambda *_: subscribed.set()
        bridge.on_connect = lambda c, *_: c.subscribe("rpc/app/#")
        bridge.connect("127.0.0.1", self.auth.files.ports[0])
        bridge.loop_start()
        try:
            self.assertTrue(subscribed.wait(5))
            own, other = "rpc/app/d-" + self.DEVICE["id"], "rpc/app/d-zzzzzzzzzz"
            self.app.subscribe([(own + "/response/#", 0), (other + "/response/#", 0)])
            time.sleep(0.3)
            self.app.publish(other + "/request", "{}")
            self.app.publish(own + "/request", "{}")
            with arrived:
                arrived.wait_for(lambda: own + "/request" in seen, timeout=5)
            self.assertEqual(seen, [own + "/request"])
            bridge.publish(other + "/response/" + self.APP_ID, "{}")
            bridge.publish(own + "/response/" + self.APP_ID, "{}")
            self.assertTrue(self.wait(own + "/response/" + self.APP_ID))
            self.assertNotIn(other + "/response/" + self.APP_ID, self.got)
        finally:
            bridge.loop_stop()
            bridge.disconnect()

    def test_an_os_without_branches_behind_these_rights(self):
        # New host, old OS: nobody takes the branch, the calls over rpc/request go on as before.
        self.assertTrue(self.wait(service.HOST_STATUS, lambda p: p.get("online") is True))
        own = "rpc/app/d-" + self.DEVICE["id"]
        self.app.subscribe(own + "/response/#")
        self.app.publish(own + "/request", json.dumps({"jsonrpc": "2.0", "method": "update.status", "id": "b"}))
        self.assertIn("components", self.call("update.status", {"app_version": "1.5.0-preview.27"})["result"])
        self.assertFalse([t for t in self.got if t.startswith(own)])
        self.assertFalse([p for p in self.got.get("rpc/response/" + self.APP_ID, []) if p.get("id") == "b"])


if __name__ == "__main__":
    unittest.main(verbosity=1)
