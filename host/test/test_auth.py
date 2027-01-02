"""The login on the broker (auth.py): the files and the start modes, auth.* over the topics of the service, a call that
needs the box, arming with its broker switch, and (with mosquitto installed) the rights against a real broker.

  python3 -I host/test/test_auth.py
"""
import hashlib
import json
import os
import secrets
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "boot"))
sys.path.insert(0, HERE)
from mowbite_host import Refused, auth, box, cli, files, login, paths, remote, srp  # noqa: E402
from mowbite_host.broker import Message  # noqa: E402
import support  # noqa: E402
from test_login import KDF, PASSWORD, key_line, new_secret  # noqa: E402

TOPICS = ["robot_state/json", "events/json", "sensors/#"]
# The API schema of the OS in this tree.
SCHEMA = os.path.join(HERE, "..", "..", "src", "mowbite_api", "api.schema.json")


class Run:
    """systemctl and the rest as the host calls them; reload and restart act on a real mosquitto when one is given."""

    def __init__(self):
        self.ran = []
        self.process = None
        self.start = None
        # True: systemctl restart fails.
        self.fail = False
        # True: systemctl kill finds no process.
        self.stopped = False

    def __call__(self, argv, timeout=30, input=None):  # noqa: A002
        self.ran.append(argv)
        if argv[:2] == ["systemctl", "kill"] and self.stopped:
            return 1, "", "no process"
        if argv[:2] == ["systemctl", "kill"] and self.process:
            self.process.send_signal(signal.SIGHUP)
            time.sleep(0.3)
        if argv[:2] == ["systemctl", "restart"] and self.fail:
            return 1, "", "failed"
        if argv[:2] == ["systemctl", "restart"] and self.start:
            self.start()
        return 0, "", ""

    def count(self, verb):
        return sum(1 for argv in self.ran if argv[:2] == ["systemctl", verb])


class Base(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp()
        self.paths = paths.Paths(self.root)
        os.makedirs(os.path.dirname(self.paths.mosquitto_unit))
        open(self.paths.mosquitto_unit, "w").close()
        os.makedirs(os.path.dirname(self.paths.mosquitto_conf))
        self.run = Run()
        self.rest = None
        self.sent = []
        self.auth = self.make()

    def tearDown(self):
        shutil.rmtree(self.root)

    def make(self):
        a = auth.Auth(self.paths, self.run, at_rest=lambda: self.rest, quiet=lambda: False,
                      info=lambda: {"name": None, "platform": "tron"}, read_topics=lambda: TOPICS)
        a.publish = lambda topic, text, retain: self.sent.append((topic, text, retain)) or True
        a.connected = lambda: True
        return a

    def answers(self, client):
        return [json.loads(text) for topic, text, _ in self.sent if topic == auth.RESPONSE + client]

    def ask(self, method, params=None, user=None, client="c1", host_call=None, remote=False, tls=False):
        topic = auth.REQUEST if user is None else auth.SESSION + user
        if remote:
            topic = auth.REMOTE_REQUEST if user is None else auth.REMOTE_SESSION + user
        if tls:
            topic = auth.TLS_REQUEST if user is None else auth.TLS_SESSION + user
        request = {"jsonrpc": "2.0", "id": "7", "method": method, "params": params or {}, "client": client}
        routed = self.auth.routed(Message(topic, json.dumps(request).encode(), False))
        self.assertIsNotNone(routed)
        self.auth.handle(*routed, host_call or (lambda m, p: {"host": m}))
        return self.answers(client)[-1]

    def status(self):
        return json.loads([text for topic, text, _ in self.sent if topic == auth.STATUS][-1])

    def wait_switch(self):
        deadline = time.time() + 10
        while self.auth.login.busy and time.time() < deadline:
            self.auth.look()
            time.sleep(0.05)
        self.auth.look()


class Files(Base):
    # Cut off between the name and the group, a file stayed of root alone and the broker never read it.
    def test_each_file_has_its_group_before_its_name_and_at_every_start(self):
        before, after = [], []
        group = mock.Mock(gr_gid=4711)

        def fchown(fd, _uid, gid):
            before.append((os.readlink(f"/proc/self/fd/{fd}"), gid))

        with mock.patch("os.geteuid", return_value=0), mock.patch("grp.getgrnam", return_value=group), \
                mock.patch("os.fchown", side_effect=fchown), \
                mock.patch("os.chown", side_effect=lambda path, uid, gid: after.append((path, gid))):
            self.auth.files.internal("key")
            named = {os.path.basename(path) for path, gid in before if gid == 4711}
            self.assertLessEqual({"bridge.key.tmp", "internal.passwd.tmp", "internal.acl.tmp"}, named)
            after.clear()
            self.auth.files.internal("key")
        self.assertIn((self.paths.bridge_key, 4711), after)
        self.assertIn((self.auth.files.path("internal.acl"), 4711), after)

    # A message and the connections of each outer listener are bounded, the internal listener is not; the
    # configuration of the compose carrier names the same bounds.
    def test_conf_bounds_messages_and_outer_connections(self):
        conf = self.auth.files.conf()
        common, inner, mqtt, ws, remote, tls = conf.split("\nlistener ")
        bounds = (f"message_size_limit {auth.MESSAGE_LIMIT}\nmax_packet_size {auth.PACKET_LIMIT}\n"
                  f"memory_limit {auth.MEMORY_LIMIT}\n")
        self.assertIn(bounds, common)
        self.assertNotIn("max_connections", inner)
        for outer in (mqtt, ws, remote, tls):
            self.assertIn(f"max_connections {auth.OUTER_CONNECTIONS}\n", outer)
        with open(os.path.join(HERE, "..", "..", "docker", "mower", "mosquitto.conf")) as f:
            carrier = f.read()
        self.assertIn(bounds, carrier.split("\nlistener ")[0])
        self.assertEqual(carrier.count(f"max_connections {auth.OUTER_CONNECTIONS}\n"), 2)

    # Only the listener for away has the rights for away, and it has no other.
    def test_the_listener_for_away_has_rights_of_its_own(self):
        listeners = self.auth.files.conf().split("\nlistener ")[1:]
        self.assertEqual([part.split()[0] for part in listeners], ["1884", "1883", "9001", "9002", "9003"])
        self.assertIn(auth.REMOTE_PORT, remote.TCP)
        for part in listeners:
            self.assertEqual("remote.acl" in part, part.startswith("9002"), part)
        self.assertIn("protocol websockets", listeners[3])
        self.assertNotIn("external.acl", listeners[3])

    def rights(self, name="remote.acl"):
        with open(os.path.join(self.paths.broker_files, name)) as f:
            return f.read().splitlines()

    # An older OS put in while the login comes on would find the broker shut.
    def test_no_os_from_before_the_login_while_it_comes_on(self):
        folder = os.path.join(self.root, "old")
        self.assertIsNone(self.auth.target_refusal("os", folder))
        self.auth.mode, self.auth.login.busy = "login", "arming"
        self.assertIn("cannot run behind the login", self.auth.target_refusal("os", folder))

    # Another OS may name other topics: the broker takes them at the next look, without a restart.
    def test_topics_follow_the_installed_os(self):
        named = [["robot_state/json"]]
        self.auth.read_topics = lambda: named[0]
        for version in ("a", "b"):
            os.makedirs(os.path.join(self.root, version))
        os.makedirs(os.path.dirname(self.paths.os.current), exist_ok=True)
        os.symlink(os.path.join(self.root, "a"), self.paths.os.current)
        self.auth.prepare(at_rest=True)
        self.assertIn("topic read robot_state/json", self.rights())
        named[0] = ["robot_state/json", "extra/json"]
        self.auth.look()
        self.assertNotIn("topic read extra/json", self.rights())
        os.unlink(self.paths.os.current)
        os.symlink(os.path.join(self.root, "b"), self.paths.os.current)
        reloads = self.run.count("kill")
        self.auth.look()
        self.auth.look()
        self.assertIn("topic read extra/json", self.rights())
        self.assertEqual(self.run.count("kill"), reloads + 1)

    # A topic that takes in requests of others: nothing is allowed from away, at home the open login stays open.
    def test_a_topic_that_reads_along_closes_the_way_from_away(self):
        for topic in ("#", "rpc/#", "rpc/remote/+/request", "mowbite/host/remote/#", "mowbite/remote/#"):
            self.auth.read_topics = lambda t=topic: ["robot_state/json", t]
            self.auth.prepare(at_rest=True)
            self.assertFalse([line for line in self.rights() if not line.startswith("#")], topic)
            self.assertIn("topic readwrite #", self.rights("external.acl"))

    def test_open_until_the_owner_arms(self):
        self.assertEqual(self.auth.prepare(at_rest=True), "login")
        with open(self.paths.mosquitto_conf) as f:
            conf = f.read()
        self.assertIn("per_listener_settings true", conf)
        self.assertIn("listener 1884 127.0.0.1", conf)
        self.assertNotIn("allow_anonymous true\npassword_file", conf.split("listener 1883")[0])
        with open(os.path.join(self.paths.broker_files, "external.acl")) as f:
            self.assertIn("topic readwrite #", f.read())
        self.assertEqual(self.run.count("restart"), 1)

    def test_files_are_not_world_readable(self):
        self.auth.prepare(at_rest=True)
        for name in ("internal.passwd", "external.passwd", "external.acl", "accounts.passwd", "remote.acl", "tls.acl"):
            mode = os.stat(os.path.join(self.paths.broker_files, name)).st_mode & 0o777
            self.assertEqual(mode, 0o640, name)
        self.assertEqual(os.stat(self.paths.bridge_key).st_mode & 0o777, 0o640)

    def test_bridge_keeps_its_key_host_takes_a_new_one(self):
        self.auth.prepare(at_rest=True)
        with open(self.paths.bridge_key) as f:
            bridge = f.read()
        first = self.auth.host_key
        again = self.make()
        self.assertEqual(again.prepare(at_rest=True), "login")
        with open(self.paths.bridge_key) as f:
            self.assertEqual(f.read(), bridge)
        self.assertNotEqual(again.host_key, first)
        # The same configuration: a reload for the new host key, no restart.
        self.assertEqual(self.run.count("restart"), 1)
        self.assertEqual(self.run.count("kill"), 1)

    def test_prepare_starts_a_broker_that_does_not_run(self):
        self.auth.prepare(at_rest=True)
        again = self.make()
        self.run.stopped = True
        self.assertEqual(again.prepare(at_rest=True), "login")
        self.assertEqual(self.run.count("restart"), 2)

    def test_a_preparation_that_failed_is_tried_again_at_rest(self):
        now = [0.0]
        self.auth.monotonic = lambda: now[0]
        self.auth._started = 0.0
        self.run.fail = True
        self.assertRaises(OSError, self.auth.prepare, at_rest=True)
        self.assertEqual(self.auth.connection(), None)
        self.assertFalse(self.auth.prepare_again(True), "at once")
        now[0] = auth.UNREACHED_S + 1
        self.assertFalse(self.auth.prepare_again(True))
        tries = self.run.count("restart")
        self.assertEqual(tries, 2)
        # It fails once more: twice the wait, then only at rest.
        self.run.fail = False
        now[0] += auth.UNREACHED_S + 1
        self.assertFalse(self.auth.prepare_again(True))
        now[0] += auth.UNREACHED_S
        self.assertFalse(self.auth.prepare_again(False))
        self.assertEqual(self.run.count("restart"), tries)
        self.assertTrue(self.auth.prepare_again(True))
        self.assertIsNotNone(self.auth.connection())
        # Prepared, there is nothing to try.
        now[0] += auth.UNREACHED_MAX_S
        self.assertFalse(self.auth.prepare_again(True))

    def test_migrate_waits_for_rest(self):
        with open(self.paths.mosquitto_conf, "w") as f:
            f.write("allow_anonymous true\nlistener 1883\n")
        self.assertEqual(self.auth.prepare(at_rest=False), "migrate")
        self.assertEqual(self.run.count("restart"), 0)
        self.assertEqual(self.auth.connection(), None)
        self.assertFalse(self.auth.migrate_due(False))
        self.assertTrue(self.auth.migrate_due(True))
        self.assertEqual(self.run.count("restart"), 1)

    def test_a_host_that_starts_anew_still_owes_the_broker_its_restart(self):
        with open(self.paths.mosquitto_conf, "w") as f:
            f.write("allow_anonymous true\nlistener 1883\n")
        self.assertEqual(self.auth.prepare(at_rest=False), "migrate")
        again = self.make()
        self.assertEqual(again.prepare(at_rest=False), "migrate")
        self.assertEqual((self.run.count("restart"), self.run.count("kill")), (0, 0))
        # A restart that fails is owed as well.
        self.run.fail = True
        self.assertRaises(OSError, again.migrate_due, True)
        self.run.fail = False
        self.assertEqual(self.make().prepare(at_rest=True), "login")
        self.assertEqual(self.run.count("restart"), 2)
        self.assertEqual(self.make().prepare(at_rest=False), "login")
        self.assertEqual((self.run.count("restart"), self.run.count("kill")), (2, 1))

    def test_armed_list_restarts_at_once(self):
        self.auth.prepare(at_rest=True)
        self.auth.login.state = "unset"
        self.auth.login._save()
        with open(self.paths.mosquitto_conf, "w") as f:
            f.write("allow_anonymous true\nlistener 1883\n")
        self.assertEqual(self.make().prepare(at_rest=False), "login")

    def test_no_broker_of_the_mower(self):
        os.remove(self.paths.mosquitto_unit)
        self.assertEqual(self.auth.prepare(at_rest=True), "none")
        self.assertEqual(self.run.ran, [])


class Reload(Base):
    # The files are the same at the next try: that the broker has not taken them is kept apart.
    def test_files_the_broker_did_not_take_are_tried_again(self):
        self.auth.prepare(at_rest=True)
        self.auth.login.state = "set"
        self.run.stopped, self.run.fail = True, True
        with self.assertRaises(OSError):
            self.auth._apply([])
        self.run.stopped, self.run.fail = False, False
        reloads = self.run.count("kill")
        self.auth._apply([])
        self.assertEqual(self.run.count("kill"), reloads + 1)
        self.auth._apply([])
        self.assertEqual(self.run.count("kill"), reloads + 1)


class Flow(Base):
    def setUp(self):
        super().setUp()
        self.auth.prepare(at_rest=True)
        self.auth.connected_again()

    def arm(self):
        s, commit = new_secret()
        self.assertIn("result", self.ask("auth.request_window", {"commit": commit}))
        self.assertEqual(self.auth.press(), "opened")
        answer = self.ask("auth.arm")
        self.assertEqual(answer["result"]["busy"], "arming")
        self.wait_switch()
        self.assertEqual(self.status()["state"], "unset")
        return s

    def set_password(self):
        s = self.arm()
        salt = secrets.token_bytes(16)
        x = srp.password_x(PASSWORD, salt, KDF["n"], 8, 1)
        answer = self.ask("auth.set_password", {"salt": box.b64(salt), "kdf": KDF, "s": s,
                                                "verifier": box.b64(srp.PROFILE.pad(srp.PROFILE.verifier(x)))})
        self.assertEqual(answer["result"]["state"], "set")

    def test_status_retained_and_answers_carry_now(self):
        status = self.status()
        self.assertEqual((status["state"], status["platform"]), ("open", "tron"))
        self.assertTrue(any(topic == auth.STATUS and retain for topic, _, retain in self.sent))
        answer = self.ask("auth.request_window", {"commit": "x"})
        self.assertEqual(answer["error"]["data"]["reason"], "INVALID")
        self.assertIn("now", answer["error"]["data"])
        answer = self.ask("auth.request_window", {"commit": new_secret()[1]})
        self.assertIn("now", answer["result"])
        self.assertEqual(answer["id"], "7")

    def test_clients_from_outside_while_open(self):
        self.assertIsNone(self.status()["clients"])
        self.assertIsNone(self.auth.routed(Message(auth.CLIENTS, b"5", True)))
        self.assertIsNone(self.auth.routed(Message(auth.BRIDGE_STATUS, b'{"online":true}', True)))
        self.auth.look()
        self.assertEqual(self.status()["clients"], 3)
        self.auth.routed(Message(auth.BRIDGE_STATUS, b'{"online":false}', True))
        self.auth.routed(Message(auth.CLIENTS, b"x", False))
        self.auth.look()
        self.assertEqual(self.status()["clients"], 4)

    def test_a_broker_that_stays_unreached_restarts_ever_less_often(self):
        self.assertEqual(self.auth.prepare(at_rest=True), "login")
        now = [0.0]
        self.auth.monotonic = lambda: now[0]
        self.auth.connected = lambda: False
        self.auth._started = 0.0
        restarts = self.run.count("restart")
        while now[0] < 3600:
            now[0] += 2
            self.auth.look()
        # 30 s, then twice as long each time up to UNREACHED_MAX_S: 7 in the first hour instead of 120.
        self.assertEqual(self.run.count("restart") - restarts, 7)
        # Connected again, the next loss starts over with 30 s; a restart that fails is told, not raised.
        self.auth.connected = lambda: True
        self.auth.look()
        self.auth.connected = lambda: False
        self.run.fail = True
        restarts = self.run.count("restart")
        for _ in range(20):
            now[0] += 2
            self.auth.look()
        self.assertEqual(self.run.count("restart") - restarts, 1)

    def test_drops_what_is_not_a_request(self):
        for topic, payload in ((auth.REQUEST, b"{}"), (auth.REQUEST, b'{"method":"auth.start","client":"a/b"}'),
                               (auth.REQUEST, b"no json"), (auth.SESSION + "root", b'{"method":"x","client":"c"}'),
                               ("rpc/request", b'{"method":"auth.start","client":"c"}')):
            self.assertIsNone(self.auth.routed(Message(topic, payload, False)), (topic, payload))
        self.assertIsNone(self.auth.routed(Message(auth.REQUEST, b'{"method":"x","client":"c"}', True)))

    def test_arming_switches_the_broker(self):
        restarts = self.run.count("restart")
        self.arm()
        self.assertEqual(self.run.count("restart"), restarts + 1)
        with open(os.path.join(self.paths.broker_files, "external.acl")) as f:
            acl = f.read()
        self.assertNotIn("topic readwrite #", acl)
        self.assertIn("topic read mowbite/auth/status", acl)
        self.assertNotIn("clients", self.status())

    # The broker restarts only once the answer to auth.arm had time to reach the client.
    def test_the_answer_to_arming_is_out_before_the_restart(self):
        _, commit = new_secret()
        self.ask("auth.request_window", {"commit": commit})
        self.auth.press()
        restarted = []
        self.run.start = lambda: restarted.append(time.monotonic())
        answered = []
        self.auth.publish = lambda topic, text, retain: (
            answered.append(time.monotonic()) if topic == auth.RESPONSE + "c1" else None,
            self.sent.append((topic, text, retain))) and True
        self.assertEqual(self.ask("auth.arm")["result"]["busy"], "arming")
        self.wait_switch()
        self.assertEqual(self.status()["state"], "unset")
        self.assertGreaterEqual(restarted[0] - answered[-1], auth.ANSWER_OUT_S)

    def test_arming_that_fails_goes_back(self):
        s, commit = new_secret()
        self.ask("auth.request_window", {"commit": commit})
        self.auth.press()
        self.auth.os_ready = lambda since: False
        auth_switch = auth.SWITCH_S
        auth.SWITCH_S = 0.3
        try:
            self.ask("auth.arm")
            self.wait_switch()
        finally:
            auth.SWITCH_S = auth_switch
        status = self.status()
        self.assertEqual((status["state"], status["failure"]["reason"]), ("open", "ARMING_FAILED"))
        with open(os.path.join(self.paths.broker_files, "external.acl")) as f:
            self.assertIn("topic readwrite #", f.read())

    def test_arming_needs_an_os_that_names_its_topics(self):
        self.auth.read_topics = lambda: []
        s, commit = new_secret()
        self.ask("auth.request_window", {"commit": commit})
        self.auth.press()
        self.assertEqual(self.ask("auth.arm")["error"]["data"]["reason"], "LOGIN_NEEDS_NEWER")

    def test_console_press(self):
        _, commit = new_secret()
        self.ask("auth.request_window", {"commit": commit})
        os.makedirs(os.path.dirname(self.paths.login_press), exist_ok=True)
        open(self.paths.login_press, "w").close()
        self.auth.look()
        self.assertEqual(self.status()["window"]["proof"], "console")
        self.assertFalse(os.path.exists(self.paths.login_press))

    def test_a_drop_falls_evenly_while_a_request_waits_and_more_slowly_with_the_window_open(self):
        now = [time.time()]
        self.auth.clock = lambda: now[0]
        played = []
        self.auth.play = played.append

        def looks(seconds):
            del played[:]
            for _ in range(seconds // 2):
                now[0] += 2.0
                self.auth.look()
            return played

        self.assertEqual(looks(10), [])
        self.ask("auth.request_window", {"commit": new_secret()[1]})
        self.assertEqual(looks(10), [auth.Tones.REQUEST] * 5)
        self.assertEqual(self.auth.press(), "opened")
        self.assertEqual(looks(30), [auth.Tones.REQUEST] * 3)
        self.assertEqual(self.auth.press(), "closed")
        self.assertEqual(looks(10), [])

    def test_in_the_quiet_time_a_request_goes_without_drops_and_a_press_still_sounds(self):
        now = [time.time()]
        self.auth.clock = lambda: now[0]
        played = []
        self.auth.play = played.append
        self.auth.quiet = lambda: True
        self.ask("auth.request_window", {"commit": new_secret()[1]})
        self.assertIsNotNone(self.status()["request"])
        self.assertFalse(self.status()["tone"])
        for _ in range(5):
            now[0] += 2.0
            self.auth.look()
        self.assertEqual(played, [])
        self.assertEqual(self.auth.press(), "opened")
        self.assertEqual(played, [auth.Tones.OPENED])
        self.auth.quiet = lambda: False
        self.auth.look()
        self.assertTrue(self.status()["tone"])
        self.auth.speaker = lambda: False
        self.auth.look()
        self.assertFalse(self.status()["tone"])

    def test_os_sound_reads_the_list_seldom_and_plays_on_the_board(self):
        class Rpc:
            def __init__(self):
                self.calls, self.told = 0, []

            def call(self, method):
                self.calls += 1
                return {"quiet_now": True, "speaker": "present"}

            def tell(self, method, params):
                self.told.append((method, params))

        rpc, now = Rpc(), [0.0]
        sound = auth.OsSound(lambda: rpc, clock=lambda: now[0])
        self.assertTrue(sound.quiet() and sound.speaker())
        now[0] += auth.SOUND_FRESH - 1
        sound.quiet()
        self.assertEqual(rpc.calls, 1)
        now[0] += 1
        sound.quiet()
        self.assertEqual(rpc.calls, 2)
        sound.play(auth.Tones.REQUEST)
        self.assertEqual(rpc.told, [("sound.login_tone", {"tone": "login-request"})])
        self.assertFalse(auth.OsSound(lambda: None).speaker())

    def test_a_press_with_the_window_open_closes_it_with_its_own_tone(self):
        self.ask("auth.request_window", {"commit": new_secret()[1]})
        played = []
        self.auth.play = played.append
        self.assertEqual(self.auth.press(), "opened")
        self.assertEqual(self.auth.press(), "closed")
        self.assertIsNone(self.status()["window"])
        self.assertEqual(played, [auth.Tones.OPENED, auth.Tones.CLOSED])
        self.assertNotIn(auth.Tones.CLOSED, (auth.Tones.OPENED, auth.Tones.REFUSED, auth.Tones.REQUEST))
        events = [json.loads(text) for topic, text, _ in self.sent if topic == auth.EVENT]
        self.assertEqual(events[-1], {"type": "AUTH_WINDOW_CLOSED", "severity": "info", "resume": "auto"})

    def test_events_go_to_the_bridge(self):
        self.ask("auth.request_window", {"commit": new_secret()[1]})
        events = [json.loads(text) for topic, text, _ in self.sent if topic == auth.EVENT]
        self.assertEqual(events[-1]["type"], "AUTH_WINDOW_REQUESTED")

    def test_signed_in_and_the_box(self):
        self.set_password()
        self.assertEqual(self.auth.refusal("host.ssh")["data"]["reason"], "AUTH_CONFIRM_NEEDED")
        self.assertEqual(self.auth.refusal("host.ssh")["code"], auth.CONFIRM_NEEDED)
        self.assertIsNone(self.auth.refusal("update.status"))
        # Sign in over the topics.
        a = srp.secret()
        start = self.ask("auth.start", {"a": box.b64(srp.PROFILE.pad(srp.PROFILE.public_a(a)))})["result"]
        x = srp.password_x(PASSWORD, box.unb64(start["salt"]), KDF["n"], 8, 1)
        client = srp.PROFILE.client_session(x, a, box.unb64(start["b"]))
        grant = box.b64(json.dumps({"kind": "device", "name": "Phone", "key_hash": key_line(b"k" * 32)}).encode())
        done = self.ask("auth.finish", {"session": start["session"], "m1": box.b64(client.m1), "grant": grant,
                                        "mac": box.grant_mac(client.K, start["session"], grant)})["result"]
        user = done["user"]
        with open(os.path.join(self.paths.broker_files, "external.passwd")) as f:
            self.assertTrue(f.read().startswith(user + ":"))
        # A confirmation, then host.ssh in the box reaches the host.
        a = srp.secret()
        start = self.ask("auth.confirm_start", {"a": box.b64(srp.PROFILE.pad(srp.PROFILE.public_a(a)))},
                         user=user)["result"]
        client = srp.PROFILE.client_session(x, a, box.unb64(start["b"]))
        self.ask("auth.confirm_finish", {"session": start["session"], "m1": box.b64(client.m1)}, user=user)
        keys = box.keys(client.K)
        seen = []
        sealed = box.seal(keys.call, "call", start["session"], 1, {"method": "host.ssh", "params": {"on": False}})
        answer = self.ask("auth.confirmed", {"session": start["session"], "n": 1, "box": sealed}, user=user,
                          host_call=lambda m, p: seen.append((m, p)) or {"ssh": "off"})["result"]
        inner = box.open_box(keys.result, "result", start["session"], 1, answer["box"])
        self.assertEqual(inner, {"result": {"ssh": "off"}})
        self.assertEqual(seen, [("host.ssh", {"on": False})])
        # A refusal of the host comes back inside the box.
        sealed = box.seal(keys.call, "call", start["session"], 2, {"method": "host.usb_mode", "params": {}})

        def refuse(m, p):
            raise Refused("UNSUPPORTED", "only a Tron has the USB mode")
        answer = self.ask("auth.confirmed", {"session": start["session"], "n": 2, "box": sealed}, user=user,
                          host_call=refuse)["result"]
        inner = box.open_box(keys.result, "result", start["session"], 2, answer["box"])
        self.assertEqual(inner["error"]["data"]["reason"], "UNSUPPORTED")
        # An OS call goes to the bridge's confirmed topic.
        calls = []

        class Rpc:
            def answer(self, method, params=None, wait=0, topic=None):
                calls.append((method, topic))
                return {"result": {"has_password": True}}
        self.auth.rpc = Rpc()
        sealed = box.seal(keys.call, "call", start["session"], 3, {"method": "ntrip.set", "params": {}})
        answer = self.ask("auth.confirmed", {"session": start["session"], "n": 3, "box": sealed}, user=user)["result"]
        self.assertEqual(box.open_box(keys.result, "result", start["session"], 3, answer["box"]),
                         {"result": {"has_password": True}})
        self.assertEqual(calls, [("ntrip.set", auth.CONFIRMED)])
        # A test to one number may go in the box as well, outside too.
        test = {"method": "notify.test", "params": {"channel": "sms", "number": "+491701234567"}}
        sealed = box.seal(keys.call, "call", start["session"], 4, test)
        self.ask("auth.confirmed", {"session": start["session"], "n": 4, "box": sealed}, user=user)
        self.assertEqual(calls, [("ntrip.set", auth.CONFIRMED), ("notify.test", auth.CONFIRMED)])
        self.assertNotIn("notify.test", auth.CONFIRM_OS)
        calls.pop()
        # Not in the list: nowhere.
        sealed = box.seal(keys.call, "call", start["session"], 5, {"method": "mowing.start", "params": {}})
        answer = self.ask("auth.confirmed", {"session": start["session"], "n": 5, "box": sealed}, user=user)["result"]
        inner = box.open_box(keys.result, "result", start["session"], 5, answer["box"])
        self.assertEqual(inner["error"]["code"], login.NOT_FOUND)
        self.assertEqual(calls, [("ntrip.set", auth.CONFIRMED)])


class AppBox(Flow):
    """Calls of the host that exist in the box only and only for a device of the app."""

    def sign_in(self):
        a = srp.secret()
        start = self.ask("auth.start", {"a": box.b64(srp.PROFILE.pad(srp.PROFILE.public_a(a)))})["result"]
        x = srp.password_x(PASSWORD, box.unb64(start["salt"]), KDF["n"], 8, 1)
        client = srp.PROFILE.client_session(x, a, box.unb64(start["b"]))
        grant = box.b64(json.dumps({"kind": "device", "name": "Phone", "key_hash": key_line(b"k" * 32)}).encode())
        done = self.ask("auth.finish", {"session": start["session"], "m1": box.b64(client.m1), "grant": grant,
                                        "mac": box.grant_mac(client.K, start["session"], grant)})["result"]
        return done["user"], x

    def box_of(self, user, x):
        a = srp.secret()
        start = self.ask("auth.confirm_start", {"a": box.b64(srp.PROFILE.pad(srp.PROFILE.public_a(a)))},
                         user=user)["result"]
        client = srp.PROFILE.client_session(x, a, box.unb64(start["b"]))
        self.ask("auth.confirm_finish", {"session": start["session"], "m1": box.b64(client.m1)}, user=user)
        return start["session"], box.keys(client.K)

    def call(self, user, held, n, method, params, host_call):
        session, keys = held
        sealed = box.seal(keys.call, "call", session, n, {"method": method, "params": params})
        answer = self.ask("auth.confirmed", {"session": session, "n": n, "box": sealed}, user=user,
                          host_call=host_call)["result"]
        return box.open_box(keys.result, "result", session, n, answer["box"])

    def test_hotspot_calls_only_for_a_device_in_the_box(self):
        self.set_password()
        device, x = self.sign_in()
        self.assertTrue(device.startswith("d-"))
        seen = []

        def host_call(method, params, **how):
            seen.append((method, params, how))
            if params.get("mode") == "fast":
                why = Refused("INVALID", "mode is one of off, repeater")
                why.data = {"field": "mode"}
                raise why
            return {"mode": "off", "state": "off", "reason": None, "devices": 0}
        held = self.box_of(device, x)
        inner = self.call(device, held, 1, "host.hotspot_get", {}, host_call)
        self.assertEqual(inner, {"result": {"mode": "off", "state": "off", "reason": None, "devices": 0}})
        self.call(device, held, 2, "host.hotspot_set", {"mode": "repeater"}, host_call)
        # the service is told that the call came in the box
        self.assertEqual(seen, [("host.hotspot_get", {}, {"inside": True}),
                                ("host.hotspot_set", {"mode": "repeater"}, {"inside": True})])
        # what does not fit names its field
        inner = self.call(device, held, 3, "host.hotspot_set", {"mode": "fast"}, host_call)
        self.assertEqual((inner["error"]["code"], inner["error"]["data"]["reason"], inner["error"]["data"]["field"]),
                         (login.INVALID_PARAMS, "INVALID", "mode"))
        # outside the box the methods do not exist: not on the session topic, not in the anteroom
        self.assertEqual(self.ask("host.hotspot_get", user=device, host_call=host_call)["error"]["code"],
                         login.NOT_FOUND)
        self.assertEqual(self.ask("host.hotspot_get", host_call=host_call)["error"]["code"], login.NOT_FOUND)
        self.assertNotIn("host.hotspot_get", self.status()["confirm"])
        # Home Assistant has a box of its own, but not these calls
        granted = self.call(device, held, 4, "auth.grant_ha", {"name": "HA", "key_hash": key_line(b"h" * 32)},
                            host_call)["result"]["user"]
        self.assertTrue(granted.startswith("ha-"))
        del seen[:]
        for n, method in enumerate(auth.APP_BOX_HOST, 1):
            inner = self.call(granted, self.box_of(granted, x), n, method, {}, host_call)
            self.assertEqual(inner["error"]["data"]["reason"], "NOT_APP")
        self.assertEqual(seen, [])

    # From away (G103) the box is without what goes only at home.
    def box_with_os(self, schema):
        self.set_password()
        user, x = self.sign_in()
        if schema is not None:
            place = os.path.join(self.paths.os.current, auth.SCHEMA_PATH)
            os.makedirs(os.path.dirname(place))
            with open(place, "w") as f:
                f.write(schema)
        return user, self.box_of(user, x)

    def outcome(self, user, held, n, method, remote):
        session, keys = held
        sealed = box.seal(keys.call, "call", session, n, {"method": method, "params": {}})
        seen = []

        class Rpc:
            def answer(self, method, params=None, wait=0, topic=None):
                seen.append(method)
                return {"result": {}}
        self.auth.rpc = Rpc()
        answer = self.ask("auth.confirmed", {"session": session, "n": n, "box": sealed}, user=user, remote=remote,
                          host_call=lambda m, p, inside=False: seen.append(m) or {})["result"]
        inner = box.open_box(keys.result, "result", session, n, answer["box"])
        return seen, inner.get("error", {}).get("data", {}).get("reason")

    def test_what_goes_only_at_home(self):
        with open(SCHEMA) as f:
            schema = f.read()
        due = {m for m, entry in json.loads(schema)["x-methods"].items() if entry["home_only"]}
        user, held = self.box_with_os(schema)
        methods = (*auth.CONFIRM_HOST, *auth.APP_BOX_HOST, *auth.IN_BOX_OS)
        self.assertLessEqual({"host.ssh", "host.wifi_set", "host.hotspot_set"}, due & set(methods))
        self.assertIn("HOME_ONLY", json.loads(schema)["x-reasons"]["AUTH_REFUSED"])
        n = 0
        for method in methods:
            for remote in (False, True):
                n += 1
                refused = remote and method in due
                self.assertEqual(self.outcome(user, held, n, method, remote),
                                 ([], "HOME_ONLY") if refused else ([method], None), (method, remote))

    def test_what_carries_a_secret_goes_in_the_box(self):
        with open(SCHEMA) as f:
            schema = json.load(f)
        names = {"code", "key", "password", "token"}
        secret = {method for method in schema["x-methods"]
                  if names & set(schema["$defs"][f"{method}.params"].get("properties", {}))}
        # The token of a drive by hand is no secret of the user: it ends with the drive.
        secret.discard("manual_mowing.alive")
        self.assertIn("alarm.code.set", secret)
        self.assertLessEqual(secret, {*auth.CONFIRM_HOST, *auth.CONFIRM_OS})

    # An OS that does not say it, or none that can be read: from away the box takes nothing.
    def test_an_os_that_does_not_say_it(self):
        for schema in (None, "no json", "{}", '{"x-methods": []}', '{"x-methods": {"host.ssh": {}}}',
                       '{"x-methods": {"host.ssh": {"home_only": 0}}}'):
            self.tearDown()
            self.setUp()
            user, held = self.box_with_os(schema)
            self.assertEqual(self.outcome(user, held, 1, "host.ssh", True), ([], "HOME_ONLY"), schema)
            self.assertEqual(self.outcome(user, held, 2, "host.ssh", False), (["host.ssh"], None), schema)

    # The anteroom answers from away on the same topic as at home.
    def test_the_anteroom_answers_from_away(self):
        answer = self.ask("host.confirm_start", remote=True, client="phone", host_call=lambda m, p: {"done": m})
        self.assertEqual(answer["result"]["done"], "host.confirm_start")
        self.assertEqual(self.ask("auth.request_window", {"commit": "x"}, remote=True)["error"]["data"]["reason"],
                         "INVALID")
        for topic in (auth.REMOTE_REQUEST + "/x", auth.REMOTE_SESSION, auth.REMOTE_SESSION + "x",
                      auth.REMOTE_SESSION + "d-abcdefghij/x"):
            self.assertIsNone(self.auth.routed(Message(topic, b'{"method": "auth.start", "client": "c"}', False)))


class Targets(Base):
    """The updater asks whether an OS or host can run behind the login before it switches to it."""

    def test_open_takes_anything(self):
        self.auth.prepare(at_rest=True)
        self.assertIsNone(self.auth.target_refusal("os", os.path.join(self.root, "old")))

    def test_armed_needs_both_to_know_the_login(self):
        self.auth.prepare(at_rest=True)
        self.auth.login.state = "unset"
        old = os.path.join(self.root, "old")
        new, schema = self.os_folder("new")
        with open(schema, "w") as f:
            json.dump({"x-topics": TOPICS}, f)
        os.makedirs(os.path.join(new, "mowbite_host"))
        open(os.path.join(new, "mowbite_host", "auth.py"), "w").close()
        self.assertIsNotNone(self.auth.target_refusal("os", old))
        self.assertIsNotNone(self.auth.target_refusal("host", old))
        self.assertIsNone(self.auth.target_refusal("os", new))
        self.assertIsNone(self.auth.target_refusal("host", new))
        self.assertIsNone(self.auth.target_refusal("app", old))

    def os_folder(self, name):
        """A new folder of an OS and the path of its API schema in it."""
        folder = os.path.join(self.root, name)
        schema = os.path.join(folder, auth.SCHEMA_PATH)
        os.makedirs(os.path.dirname(schema))
        return folder, schema

    def test_the_schema_of_the_os_is_read_whole(self):
        folder, schema = self.os_folder("os")
        with open(schema, "w") as f:
            json.dump({"x-topics": TOPICS, "properties": {"filler": "x" * 2 * files.MAX_TEXT}}, f)
        self.assertEqual(auth.topics_of_os(self.auth.paths, folder), TOPICS)

    @unittest.skipUnless(os.path.exists(SCHEMA), "the tree of the OS is not beside the host")
    def test_the_schema_of_this_os_gives_its_topics(self):
        folder, schema = self.os_folder("os")
        shutil.copy(SCHEMA, schema)
        self.assertIn("robot_state/json", auth.topics_of_os(self.auth.paths, folder))


class BrokerBase(Base):
    """A real mosquitto with the files the host writes."""

    def setUp(self):
        super().setUp()
        import paho.mqtt.client as mqtt
        self.mqtt = mqtt
        self.auth.files.ports = tuple(support.free_port() for _ in range(5))
        self.internal, self.outer, self.app, self.remote, self.tls = self.auth.files.ports
        # mosquitto reads its files as the user mosquitto, after it gave up root.
        os.chmod(self.root, 0o755)
        self.process = None
        self.run.start = self.start_broker
        self.clients = []
        self.auth.prepare(at_rest=True)

    def tearDown(self):
        for c in self.clients:
            c.loop_stop()
            c.disconnect()
        self.stop_broker()
        super().tearDown()

    def stop_broker(self):
        if self.process:
            support.end(self.process)

    def start_broker(self):
        self.stop_broker()
        self.process = subprocess.Popen(["mosquitto", "-c", self.paths.mosquitto_conf], stdout=subprocess.DEVNULL,
                                        stderr=subprocess.DEVNULL)
        self.run.process = self.process
        deadline = time.time() + 15
        import socket
        while time.time() < deadline and self.process.poll() is None:
            try:
                socket.create_connection(("127.0.0.1", self.outer), 0.2).close()
                return
            except OSError:
                time.sleep(0.05)
        self.fail(f"the broker does not run: exit code {self.process.poll()}")

    def connect(self, port, user=None, password=None, client_id=None, subscribe=()):
        got = []
        state = {"rc": None, "gone": False}
        c = self.mqtt.Client(client_id=client_id or "t" + secrets.token_hex(4), protocol=self.mqtt.MQTTv311,
                             transport="websockets" if port in (self.remote, self.tls) else "tcp")
        if user:
            c.username_pw_set(user, password)
        c.on_connect = lambda cl, u, f, rc: state.update(rc=rc)
        c.on_disconnect = lambda cl, u, rc: state.update(gone=True)
        c.on_message = lambda cl, u, m: got.append((m.topic, m.payload))
        c.reconnect_delay_set(10, 10)
        c.connect("127.0.0.1", port)
        c.loop_start()
        self.clients.append(c)
        deadline = time.time() + 3
        while state["rc"] is None and time.time() < deadline:
            time.sleep(0.02)
        for topic in subscribe:
            c.subscribe(topic, 1)
        time.sleep(0.3)
        return c, got, state

    def bridge(self):
        with open(self.paths.bridge_key) as f:
            return self.connect(self.internal, "bridge", f.read().strip(), subscribe=["#"])

    def publish(self, c, topic, text="x"):
        c.publish(topic, text, qos=1)
        time.sleep(0.3)

    def arm(self, accounts=()):
        self.auth.login.state = "unset"
        for account in accounts:
            self.auth.login._accounts.append(account)
        self.auth.files.external("unset", self.auth.login.accounts(), TOPICS)
        self.start_broker()

    def test_open_is_as_without_a_login(self):
        _, bridge_got, _ = self.bridge()
        anon, got, _ = self.connect(self.outer, subscribe=["#"])
        self.publish(anon, "rpc/request")
        self.assertIn("rpc/request", [t for t, _ in bridge_got])
        self.assertIn("rpc/request", [t for t, _ in got])



@unittest.skipUnless(shutil.which("mosquitto"), "mosquitto is not installed")
class RealBroker(BrokerBase):
    """Who reads and writes what."""

    def test_host_reads_the_count_of_clients(self):
        self.connect(self.outer)
        _, got, state = self.connect(self.internal, "host", self.auth.host_key, subscribe=[auth.CLIENTS])
        self.assertEqual(state["rc"], 0)
        # mosquitto tells it every 10 s (sys_interval); the retained value may be from before both connected.
        deadline = time.time() + 15
        while not any(int(p) >= 2 for _, p in got) and time.time() < deadline:
            time.sleep(0.2)
        self.assertTrue(any(int(p) >= 2 for _, p in got), got)

    def test_a_reload_keeps_the_broker_while_clients_come_and_go(self):
        # Some versions of mosquitto do not: eclipse-mosquitto/mosquitto#3499.
        done = threading.Event()
        # The broker takes connections before it catches the signal, so the first reload waits for an answer.
        answered = threading.Event()

        def visit():
            while not done.is_set():
                c = self.mqtt.Client(protocol=self.mqtt.MQTTv311, transport="websockets")
                c.on_connect = lambda *_: answered.set()
                try:
                    c.connect("127.0.0.1", self.app)
                except (OSError, ValueError):
                    time.sleep(0.05)
                    continue
                end = time.time() + secrets.randbelow(20) / 1000
                while time.time() < end and c.loop(0.01) == self.mqtt.MQTT_ERR_SUCCESS:
                    pass
                c.disconnect()

        visitors = [threading.Thread(target=visit, daemon=True) for _ in range(4)]
        for t in visitors:
            t.start()
        try:
            self.assertTrue(answered.wait(5), "no client got in")
            for reloads in range(1, 31):
                self.auth.files.reload()
                self.assertIsNone(self.process.poll(), f"the broker ended after {reloads} reloads")
        finally:
            done.set()
            for t in visitors:
                t.join(5)

    def test_mowbite_update_reaches_the_os_behind_the_login(self):
        self.arm([{"id": "abcdefghij", "kind": "device", "name": "P", "created": 0,
                   "key_hash": auth.key_line("devicekey")}])
        _, got, _ = self.bridge()
        with mock.patch.object(auth, "INTERNAL_PORT", self.internal), \
                mock.patch.object(type(self.paths), "env", lambda _: {"MOWBITE_MQTT_PORT": str(self.outer)}):
            rpc, check = cli.connect(self.paths)
        self.addCleanup(lambda: rpc.broker.stop())
        self.assertIsNotNone(check)
        rpc.tell("system.hold", {"seconds": 60})
        time.sleep(0.5)
        self.assertEqual([json.loads(p)["method"] for t, p in got if t == "rpc/request"], ["system.hold"])

    def test_internal_needs_its_key(self):
        _, _, state = self.connect(self.internal)
        self.assertNotEqual(state["rc"], 0)
        _, _, state = self.connect(self.internal, "bridge", "wrong")
        self.assertNotEqual(state["rc"], 0)
        _, _, state = self.connect(self.internal, "host", self.auth.host_key)
        self.assertEqual(state["rc"], 0)
        # The key of an outer account does not count inside.
        self.arm([{"id": "abcdefghij", "kind": "device", "name": "P", "created": 0,
                   "key_hash": auth.key_line("devicekey")}])
        _, _, state = self.connect(self.internal, "d-abcdefghij", "devicekey")
        self.assertNotEqual(state["rc"], 0)

    def test_armed_anteroom_only(self):
        self.arm()
        bridge, bridge_got, _ = self.bridge()
        anon, got, _ = self.connect(self.outer, client_id="anon1",
                                    subscribe=["#", "robot_state/json", auth.STATUS, auth.RESPONSE + "anon1",
                                               auth.RESPONSE + "other", "mowbite/stop/response/anon1"])
        for topic in ("robot_state/json", auth.STATUS, auth.RESPONSE + "anon1", auth.RESPONSE + "other",
                      "rpc/request", "mowbite/stop/response/anon1"):
            self.publish(bridge, topic)
        topics = [t for t, _ in got]
        self.assertEqual(sorted(set(topics)), sorted([auth.STATUS, auth.RESPONSE + "anon1",
                                                      "mowbite/stop/response/anon1"]))
        for topic in ("rpc/request", "action", auth.REQUEST, auth.SESSION + "d-abcdefghij", auth.STATUS,
                      "mowbite/host/status", auth.CONFIRMED, auth.EVENT):
            self.publish(anon, topic, "from anon " + topic)
        self.assertEqual(sorted(t for t, p in bridge_got if p.startswith(b"from anon")), [auth.REQUEST])

    def test_device_and_ha(self):
        self.arm([{"id": "abcdefghij", "kind": "device", "name": "P", "created": 0,
                   "key_hash": auth.key_line("devicekey")},
                  {"id": "klmnopqrst", "kind": "ha", "name": "H", "created": 0, "key_hash": auth.key_line("hakey")}])
        bridge, bridge_got, _ = self.bridge()
        dev, got, state = self.connect(self.outer, "d-abcdefghij", "devicekey", client_id="dev1",
                                       subscribe=["#", "rpc/request", "robot_state/json", "rpc/response/dev1",
                                                  "rpc/response/other", "mowbite/stop", "mowbite/stop/#"])
        self.assertEqual(state["rc"], 0)
        for topic in ("robot_state/json", "rpc/request", "rpc/response/dev1", "rpc/response/other", "sensors/imu",
                      "mowbite/stop", "mowbite/stop/response/other"):
            self.publish(bridge, topic)
        self.assertEqual(sorted(set(t for t, _ in got)), ["robot_state/json", "rpc/response/dev1", "sensors/imu"])
        for topic in ("rpc/request", "action", "teleop", auth.SESSION + "d-abcdefghij",
                      auth.SESSION + "d-klmnopqrst", "robot_state/json", auth.CONFIRMED):
            self.publish(dev, topic, "from dev " + topic)
        self.assertEqual(sorted(t for t, p in bridge_got if p.startswith(b"from dev")),
                         sorted(["rpc/request", "action", "teleop", auth.SESSION + "d-abcdefghij"]))
        ha, _, state = self.connect(self.outer, "ha-klmnopqrst", "hakey")
        self.assertEqual(state["rc"], 0)
        for topic in ("teleop", "action"):
            self.publish(ha, topic, "from ha " + topic)
        self.assertEqual([t for t, p in bridge_got if p.startswith(b"from ha")], ["action"])
        _, _, state = self.connect(self.outer, "d-abcdefghij", "wrong")
        self.assertNotEqual(state["rc"], 0)

    ACCOUNTS = ({"id": "abcdefghij", "kind": "device", "name": "P", "created": 0},
                {"id": "klmnopqrst", "kind": "ha", "name": "H", "created": 0})

    def keyed(self):
        return [{**a, "key_hash": auth.key_line(a["id"])} for a in self.ACCOUNTS]

    # Behind the encrypted door the same goes as on 1883, but for the topics of the login.
    def test_the_door_has_the_rights_of_home(self):
        self.arm(self.keyed())
        bridge, bridge_got, _ = self.bridge()
        reached = {}
        for user, password in ((None, None), ("d-abcdefghij", "abcdefghij"), ("ha-klmnopqrst", "klmnopqrst")):
            for port in (self.outer, self.tls):
                client, got, state = self.connect(port, user, password, client_id="own")
                self.assertEqual(state["rc"], 0, (user, port))
                del bridge_got[:]
                reached[port] = [set(t) for t in self.reach(client, got, bridge, bridge_got, "own")]
                client.disconnect()
            home, door = reached[self.outer], reached[self.tls]
            for there, here in ((auth.REQUEST, auth.TLS_REQUEST),
                                *((auth.SESSION + u, auth.TLS_SESSION + u) for u in ("d-abcdefghij", "ha-klmnopqrst"))):
                self.assertEqual(there in home[1], here in door[1], (user, there))
                self.assertFalse({here} & home[1] or {there} & door[1], (user, there))
                home[1].discard(there)
                door[1].discard(here)
            self.assertEqual(home, door, user)
            self.assertIn("mowbite/stop", door[1])
            self.assertEqual("rpc/request" in door[1], user is not None)
        _, _, state = self.connect(self.tls, "d-abcdefghij", "wrong")
        self.assertNotEqual(state["rc"], 0)

    # auth.tls_only: no account on the open listeners, whoever is there is dropped; STOP and the anteroom stay.
    def test_only_encrypted(self):
        accounts = self.keyed()
        self.arm(accounts)
        bridge, bridge_got, _ = self.bridge()
        plain, _, before = self.connect(self.outer, "d-abcdefghij", "abcdefghij")
        inside = [self.connect(port, "d-abcdefghij", "abcdefghij") for port in (self.tls, self.remote)]
        self.assertTrue(self.auth.files.external("set", self.auth.login.accounts(), TOPICS, tls_only=True))
        self.auth.files.reload()
        time.sleep(0.5)
        self.assertTrue(before["gone"])
        for port, user in ((self.outer, "d-abcdefghij"), (self.outer, "ha-klmnopqrst")):
            self.assertNotEqual(self.connect(port, user, user.partition("-")[2])[2]["rc"], 0)
        for port in (self.tls, self.remote):
            self.assertEqual(self.connect(port, "d-abcdefghij", "abcdefghij")[2]["rc"], 0)
        self.assertEqual([state["gone"] for _, _, state in inside], [False, False])
        anon, got, state = self.connect(self.outer, client_id="anon1",
                                        subscribe=["mowbite/stop/response/anon1", auth.STATUS, "robot_state/json"])
        self.assertEqual(state["rc"], 0)
        for topic in ("mowbite/stop/response/anon1", auth.STATUS, "robot_state/json"):
            self.publish(bridge, topic)
        self.assertEqual({t for t, _ in got}, {"mowbite/stop/response/anon1", auth.STATUS})
        for topic in ("mowbite/stop", auth.REQUEST, "rpc/request", auth.TLS_REQUEST):
            self.publish(anon, topic, "from anon")
        self.assertEqual({t for t, p in bridge_got if p == b"from anon"}, {"mowbite/stop", auth.REQUEST})

    # Only the mower itself reaches the listener behind the door.
    def test_the_listener_behind_the_door_is_local(self):
        with open(self.paths.mosquitto_conf) as f:
            conf = f.read()
        self.assertIn(f"\nlistener {self.tls} 127.0.0.1\n", conf)
        self.assertIn(f"\nlistener {self.internal} 127.0.0.1\n", conf)

    # What a client on a listener reads and writes of everything there is.
    def reach(self, client, got, bridge, bridge_got, own):
        topics = [*TOPICS[:2], "sensors/imu", "rpc/request", "rpc/response", "action", "teleop", "mowbite/stop",
                  "mowbite/stop/response/" + own, "mowbite/stop/response/other", auth.STATUS, auth.REQUEST,
                  auth.SESSION + "d-abcdefghij", auth.RESPONSE + own, auth.RESPONSE + "other", auth.REMOTE_REQUEST,
                  auth.REMOTE_SESSION + "d-abcdefghij", auth.REMOTE_SESSION + "d-klmnopqrst", auth.CONFIRMED,
                  auth.SESSION + "ha-klmnopqrst", auth.TLS_REQUEST, auth.TLS_SESSION + "d-abcdefghij",
                  auth.TLS_SESSION + "ha-klmnopqrst",
                  auth.EVENT, "mowbite/host/status", "mowbite/host/remote/request"]
        for who in (own, "other", "d-abcdefghij", "d-klmnopqrst"):
            topics += [f"rpc/{way}/{who}/{end}" for way in ("remote", "app") for end in ("request", "response/x")]
            topics += [f"rpc/response/{who}", f"rpc/remote/{who}/response"]
        topics = sorted(set(topics))
        for topic in ("#", *topics):
            client.subscribe(topic, 1)
        time.sleep(0.5)
        for topic in topics:
            bridge.publish(topic, "from bridge", qos=1)
            client.publish(topic, "from away " + topic, qos=1)
        time.sleep(1)
        return (sorted({t for t, p in got if p == b"from bridge"}),
                sorted({t for t, p in bridge_got if p.startswith(b"from away")}))

    # G103: with the login open anyone who reaches the listener sends requests as from away and stops, and reads what
    # the OS names; never what others send, and never over the ways of home.
    def test_away_with_the_login_open(self):
        bridge, bridge_got, _ = self.bridge()
        away, got, state = self.connect(self.remote, client_id="phone")
        self.assertEqual(state["rc"], 0)
        reads, writes = self.reach(away, got, bridge, bridge_got, "phone")
        self.assertEqual(reads, sorted([
            "events/json", "robot_state/json", "sensors/imu", auth.STATUS, auth.RESPONSE + "phone",
            "mowbite/stop/response/phone", "rpc/remote/phone/response", "rpc/remote/phone/response/x"]))
        self.assertEqual(writes, sorted(["mowbite/stop", auth.REMOTE_REQUEST, "rpc/remote/phone/request"]))

    def test_away_with_the_login_armed(self):
        self.arm([{"id": "abcdefghij", "kind": "device", "name": "P", "created": 0,
                   "key_hash": auth.key_line("devicekey")},
                  {"id": "klmnopqrst", "kind": "ha", "name": "H", "created": 0, "key_hash": auth.key_line("hakey")}])
        anteroom = [auth.STATUS, auth.RESPONSE + "phone", "mowbite/stop/response/phone"]
        cases = (
            (None, None, anteroom, []),
            ("ha-klmnopqrst", "hakey", anteroom, []),
            ("d-abcdefghij", "devicekey",
             [*anteroom, "events/json", "robot_state/json", "sensors/imu", "rpc/remote/d-abcdefghij/response",
              "rpc/remote/d-abcdefghij/response/x"],
             ["rpc/remote/d-abcdefghij/request", auth.REMOTE_SESSION + "d-abcdefghij"]))
        for user, key, reads_due, writes_due in cases:
            bridge, bridge_got, _ = self.bridge()
            away, got, state = self.connect(self.remote, user, key, client_id="phone")
            self.assertEqual(state["rc"], 0)
            reads, writes = self.reach(away, got, bridge, bridge_got, "phone")
            self.assertEqual(reads, sorted(reads_due), user)
            self.assertEqual(writes, sorted(["mowbite/stop", auth.REMOTE_REQUEST, *writes_due]), user)
            away.disconnect()
        _, _, state = self.connect(self.remote, "d-abcdefghij", "wrong")
        self.assertNotEqual(state["rc"], 0)

    # A client id that is a filter opens the branch of nobody else.
    def test_away_a_client_id_is_no_filter(self):
        bridge, bridge_got, _ = self.bridge()
        for client_id in ("+", "#", "a/b"):
            away, got, _ = self.connect(self.remote, client_id=client_id, subscribe=["rpc/remote/+/response/#"])
            bridge.publish("rpc/remote/phone/response", "of phone", qos=1)
            away.publish("rpc/remote/phone/request", "from " + client_id, qos=1)
            time.sleep(0.4)
            self.assertFalse(got, client_id)
        self.assertFalse([p for _, p in bridge_got if p.startswith(b"from")])

    def test_revoke_drops_the_connection(self):
        self.arm([{"id": "abcdefghij", "kind": "device", "name": "P", "created": 0,
                   "key_hash": auth.key_line("devicekey")},
                  {"id": "klmnopqrst", "kind": "device", "name": "Q", "created": 0,
                   "key_hash": auth.key_line("otherkey")}])
        self.auth.mode = "login"
        _, _, gone = self.connect(self.outer, "d-abcdefghij", "devicekey")
        _, _, stays = self.connect(self.outer, "d-klmnopqrst", "otherkey")
        self.assertEqual((gone["rc"], stays["rc"]), (0, 0))
        self.auth.login._drop(self.auth.login._accounts[0])
        self.auth._apply(self.auth.login.accounts())
        time.sleep(0.5)
        self.assertTrue(gone["gone"])
        self.assertFalse(stays["gone"])
        _, _, again = self.connect(self.outer, "d-abcdefghij", "devicekey")
        self.assertNotEqual(again["rc"], 0)


@unittest.skipUnless(shutil.which("mosquitto"), "mosquitto is not installed")
class EndToEnd(BrokerBase):
    """The whole way over a real broker: a device in the WLAN that reads along and sends its own secret gets
    neither the window nor the password (FP56 finding 4), and the probe over auth/request tells open from armed
    (finding 2)."""

    def setUp(self):
        super().setUp()
        import queue
        from mowbite_host.broker import Broker
        self.inbox = queue.Queue()
        self.auth.mode = "login"
        self.auth.os_ready = lambda since: True
        self.host = Broker("127.0.0.1", self.internal, "mowbite-host", self.auth.subscriptions(),
                           on_message=self.inbox.put, login=("host", self.auth.host_key))
        self.host.client.reconnect_delay_set(min_delay=1, max_delay=1)
        self.host.start()
        self.auth.publish = lambda topic, text, retain: self.host.publish(topic, text, retain)
        self.auth.connected = lambda: self.host.connected
        self.wait(lambda: self.host.connected)
        self.auth.connected_again()

    def tearDown(self):
        self.host.stop()
        super().tearDown()

    def wait(self, test, seconds=10):
        deadline = time.time() + seconds
        while time.time() < deadline:
            self.pump()
            if test():
                return True
            time.sleep(0.05)
        return False

    def pump(self):
        while not self.inbox.empty():
            routed = self.auth.routed(self.inbox.get())
            if routed:
                self.auth.handle(*routed, lambda m, p: {})
        self.auth.look()

    def client(self, client_id, subscribe=(), user=None, password=None):
        c, got, state = self.connect(self.outer, user, password, client_id=client_id,
                                     subscribe=[auth.RESPONSE + client_id, *subscribe])
        c.reconnect_delay_set(1, 1)
        c.on_connect = lambda cl, u, f, rc: (state.update(rc=rc), [cl.subscribe(s, 1) for s in
                                                                     [auth.RESPONSE + client_id, *subscribe]])
        return c, got

    def call(self, c, got, client_id, method, params=None, topic=auth.REQUEST):
        before = len(got)
        c.publish(topic, json.dumps({"jsonrpc": "2.0", "id": method, "method": method, "params": params or {},
                                     "client": client_id}), qos=1)
        self.assertTrue(self.wait(lambda: any(t == auth.RESPONSE + client_id for t, _ in got[before:])), method)
        return json.loads([p for t, p in got[before:] if t == auth.RESPONSE + client_id][-1])

    def test_a_device_that_reads_along_gets_nothing(self):
        owner, owner_got = self.client("owner1")
        evil, evil_got = self.client("evil1", ["#"])
        # Open: the probe comes back, anyone reads anything.
        probe, probe_got = self.client("probe1", [auth.REQUEST])
        probe.publish(auth.REQUEST, '{"probe":1}', qos=1)
        self.assertTrue(self.wait(lambda: any(t == auth.REQUEST for t, _ in probe_got)))
        s, commit = new_secret()
        self.assertIn("result", self.call(owner, owner_got, "owner1", "auth.request_window", {"commit": commit}))
        self.assertEqual(self.auth.press(), "opened")
        self.assertEqual(self.call(owner, owner_got, "owner1", "auth.arm")["result"]["busy"], "arming")
        self.assertTrue(self.wait(lambda: self.auth.login.state == "unset", 20))
        self.assertTrue(self.wait(lambda: self.host.connected, 10))
        # Armed: the probe does not come back, the reader sees no request of the owner.
        time.sleep(1.5)
        probe_got.clear()
        evil_got.clear()
        probe.publish(auth.REQUEST, '{"probe":2}', qos=1)
        time.sleep(1)
        self.assertFalse(any(t == auth.REQUEST for t, _ in probe_got))
        salt = secrets.token_bytes(16)
        verifier = srp.PROFILE.pad(srp.PROFILE.verifier(srp.password_x(PASSWORD, salt, KDF["n"], 8, 1)))
        theirs, _ = new_secret()
        refused = self.call(evil, evil_got, "evil1", "auth.set_password",
                            {"salt": box.b64(salt), "verifier": box.b64(verifier), "kdf": KDF, "s": theirs})
        self.assertEqual(refused["error"]["data"]["reason"], "AUTH_NOT_YOURS")
        answer = self.call(owner, owner_got, "owner1", "auth.set_password",
                           {"salt": box.b64(salt), "verifier": box.b64(verifier), "kdf": KDF, "s": s})
        self.assertEqual(answer["result"]["state"], "set")
        topics = {t for t, _ in evil_got}
        self.assertNotIn(auth.REQUEST, topics)
        self.assertNotIn(auth.RESPONSE + "owner1", topics)
        self.assertFalse(any(s.encode() in p for _, p in evil_got))
        # The owner signs in and reads; the reader stays in the anteroom.
        a = srp.secret()
        start = self.call(owner, owner_got, "owner1", "auth.start",
                          {"a": box.b64(srp.PROFILE.pad(srp.PROFILE.public_a(a)))})["result"]
        x = srp.password_x(PASSWORD, box.unb64(start["salt"]), KDF["n"], 8, 1)
        proof = srp.PROFILE.client_session(x, a, box.unb64(start["b"]))
        key = box.b64(secrets.token_bytes(32))
        grant = box.b64(json.dumps({"kind": "device", "name": "Phone", "key_hash": key_line(key.encode())}).encode())
        done = self.call(owner, owner_got, "owner1", "auth.finish",
                         {"session": start["session"], "m1": box.b64(proof.m1), "grant": grant,
                          "mac": box.grant_mac(proof.K, start["session"], grant)})["result"]
        self.assertTrue(proof.check_m2(box.unb64(done["m2"])))
        _, device_got, state = self.connect(self.outer, done["user"], key, client_id="owner1d",
                                            subscribe=["robot_state/json"])
        self.assertEqual(state["rc"], 0)
        evil_got.clear()
        self.host.publish("robot_state/json", '{"x":1}')
        self.assertTrue(self.wait(lambda: any(t == "robot_state/json" for t, _ in device_got)))
        time.sleep(0.5)
        self.assertFalse(any(t == "robot_state/json" for t, _ in evil_got))


if __name__ == "__main__":
    unittest.main()
