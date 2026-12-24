"""The bridge behind an armed login (FP56 L3): mosquitto with the files mowbite-host writes, the bridge on the internal
listener with its key, a signed-in device and an anonymous client outside.

The host itself is stood in for by a client with its internal key: it sends the status of the login, a confirmed call
and an event. Checked: the bridge connects inside; the device reads every topic of x-topics and gets its answers, the
anonymous client reads none of it and reaches no method; a call of the box is refused outside once a password is set
and goes through from the host; an event of the host comes out on events/json. The bridge reaches the broker through
two doors: a connect that ends before its answer keeps it at the internal listener, and from the outer port an armed
login brings it back inside.
Run in a sourced workspace with mosquitto installed: launch_test /ws/src/mowbite_sim/test/test_login_bridge.py
"""
import json
import os
import socket
import sys
import tempfile
import threading
import time
import unittest

import launch
import launch_testing.actions
import launch_testing.asserts
import paho.mqtt.client as mqtt
from ament_index_python.packages import get_package_share_directory
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "host"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "host", "boot"))
from sim_common import wait_until  # noqa: E402
from mowbite_host import auth, login, paths  # noqa: E402

WORK = tempfile.mkdtemp(prefix="mowbite_login_")
# mosquitto reads its files as the user mosquitto when it started as root.
os.chmod(WORK, 0o755)
INTERNAL, OUTER, WS, AWAY, TLS = 18871, 18872, 18873, 18876, 18878
# The ports of the bridge: doors in front of the two listeners.
INSIDE, OUTSIDE = 18874, 18875
DEVICE = {"id": "abcdefghij", "kind": "device", "name": "Phone", "created": 0, "key_hash": auth.key_line("devicekey")}
CONFIRM = ["ntrip.set", "notify.set"]
with open(os.path.join(get_package_share_directory("mowbite_api"), "api.schema.json")) as f:
    TOPICS = json.load(f)["x-topics"]


class Runs:
    """systemctl as the host calls it; nothing runs here, the broker starts with the launch."""

    def __call__(self, argv, timeout=30, input=None):  # noqa: A002
        return 0, "", ""


def files():
    where = paths.Paths(WORK)
    os.makedirs(os.path.dirname(where.mosquitto_unit))
    open(where.mosquitto_unit, "w").close()
    os.makedirs(os.path.dirname(where.mosquitto_conf))
    broker = auth.BrokerFiles(where, Runs())
    broker.ports = (INTERNAL, OUTER, WS, AWAY, TLS)
    host_key = auth.new_key()
    broker.internal(host_key)
    broker.external("unset", [dict(DEVICE, user=login.user_of(DEVICE))], TOPICS)
    broker.write_conf()
    for folder, _, names in os.walk(WORK):
        os.chmod(folder, 0o755)
        for name in names:
            os.chmod(os.path.join(folder, name), 0o644)
    with open(where.bridge_key) as f:
        return where, host_key, f.read().strip()


WHERE, HOST_KEY, BRIDGE_KEY = files()


class Door:
    """A port in front of a listener of the broker: shut, or open; open it passes connections on, after ending the
    next `drop` of them unanswered. Passed counts the connections that sent something, not a mere probe of the port."""

    def __init__(self, port, target):
        self.port, self.target = port, target
        self.lock = threading.Lock()
        self.drop = self.dropped = self.passed = 0
        self.sockets = []
        self.thread = None
        self.open()

    def open(self):
        server = socket.create_server(("127.0.0.1", self.port))
        server.settimeout(0.1)
        self.is_open = True
        self.thread = threading.Thread(target=self._accept, args=(server,), daemon=True)
        self.thread.start()

    def _accept(self, server):
        while self.is_open:
            try:
                near = server.accept()[0]
            except socket.timeout:
                continue
            with self.lock:
                if self.drop:
                    self.drop -= 1
                    self.dropped += 1
                    near.close()
                    continue
                far = socket.create_connection(("127.0.0.1", self.target))
                self.sockets += [near, far]
            for source, sink in ((near, far), (far, near)):
                threading.Thread(target=self._pump, args=(source, sink, source is near), daemon=True).start()
        server.close()

    def _pump(self, source, sink, count):
        try:
            while data := source.recv(65536):
                if count:
                    with self.lock:
                        self.passed += 1
                    count = False
                sink.sendall(data)
        except OSError:
            pass
        self._end(source, sink)

    @staticmethod
    def _end(*sockets):
        for s in sockets:
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass

    def cut(self, drop=0):
        """Ends the connections through the door; the next `drop` new ones end unanswered."""
        with self.lock:
            self.drop = drop
            sockets, self.sockets = self.sockets, []
        self._end(*sockets)
        for s in sockets:
            s.close()

    def shut(self):
        self.is_open = False
        self.thread.join()
        self.cut()

    def count(self, name):
        with self.lock:
            return getattr(self, name)


DOOR_INSIDE, DOOR_OUTSIDE = Door(INSIDE, INTERNAL), Door(OUTSIDE, OUTER)


def generate_test_description():
    bridge = Node(package="mowbite_bridge", executable="mowbite_bridge_node", output="screen",
                  parameters=[{"mqtt_host": "127.0.0.1", "mqtt_port": OUTSIDE, "mqtt_internal_port": INSIDE,
                               "mqtt_key_file": WHERE.bridge_key, "software_version": "login-test",
                               "data_dir": os.path.join(WORK, "bridge")}])
    return launch.LaunchDescription([
        ExecuteProcess(cmd=["mosquitto", "-c", WHERE.mosquitto_conf], output="screen"),
        TimerAction(period=1.0, actions=[bridge, launch_testing.actions.ReadyToTest()]),
    ]), {"bridge": bridge}


class Client:
    """A client of 3.1.1 that keeps what it gets; rc is the answer to its connect."""

    def __init__(self, name, port, user=None, password=None, subscribe=("#",)):
        try:
            self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1, name)
        except AttributeError:
            self.c = mqtt.Client(name)
        if user:
            self.c.username_pw_set(user, password)
        self.got, self.rc, self.lock = [], None, threading.Lock()
        self.c.on_connect = lambda c, u, f, rc: (setattr(self, "rc", rc), [c.subscribe(t, 1) for t in subscribe])
        self.c.on_message = self._message
        self.c.connect("127.0.0.1", port)
        self.c.loop_start()
        wait_until(lambda: self.rc is not None, 10)
        time.sleep(0.3)

    def _message(self, c, u, m):
        with self.lock:
            self.got.append((m.topic, m.payload))

    def topics(self):
        with self.lock:
            return {t for t, _ in self.got}

    def answer(self, rid, topic="rpc/response"):
        with self.lock:
            for t, p in self.got:
                if t == topic:
                    try:
                        j = json.loads(p)
                    except ValueError:
                        continue
                    if j.get("id") == rid:
                        return j
        return None

    def ask(self, method, rid, topic="rpc/request", params=None):
        self.c.publish(topic, json.dumps({"jsonrpc": "2.0", "method": method, "id": rid, "params": params or {}}), 1)

    def stop(self):
        self.c.loop_stop()
        self.c.disconnect()


class LoginBridge(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.host = Client("mowbite-host-test", INTERNAL, "host", HOST_KEY, subscribe=["rpc/response", "events/json"])
        cls.device = Client("dev1", OUTER, "d-abcdefghij", "devicekey",
                            subscribe=["#", "rpc/response", "rpc/response/dev1", "rpc/request"])
        cls.anonymous = Client("anon1", OUTER, subscribe=["#", "robot_state/json", "rpc/response", "events/json"])

    @classmethod
    def tearDownClass(cls):
        for c in (cls.host, cls.device, cls.anonymous):
            c.stop()

    def test_1_bridge_inside_device_reads_anonymous_does_not(self):
        self.assertEqual(self.host.rc, 0)
        self.assertEqual(self.device.rc, 0)
        # The bridge is online only if it got in with its key: the anonymous outside may write nothing it reads.
        self.assertTrue(wait_until(lambda: "mowbite/bridge/status" in self.device.topics(), 30),
                        "the bridge did not come online inside")
        concrete = [t.replace("#", "x") for t in TOPICS]
        for topic in concrete:
            self.host.c.publish(topic, '{"from":"host"}', 1)
        self.assertTrue(wait_until(lambda: set(concrete) <= self.device.topics(), 10),
                        sorted(set(concrete) - self.device.topics()))
        time.sleep(0.5)
        self.assertFalse(set(concrete) & self.anonymous.topics(), sorted(set(concrete) & self.anonymous.topics()))

    def test_2_answers_to_the_device_none_for_anonymous(self):
        self.device.ask("rpc.ping", "p1")
        self.assertTrue(wait_until(lambda: self.device.answer("p1") is not None, 10))
        self.anonymous.ask("rpc.ping", "a1")
        time.sleep(1.5)
        self.assertIsNone(self.anonymous.answer("a1"))
        self.assertIsNone(self.device.answer("a1"))
        # The device reads no request of another.
        self.assertNotIn("rpc/request", self.device.topics())

    def test_3_with_a_password_the_box_only(self):
        status = {"schema": 1, "state": "set", "confirm": CONFIRM}
        self.host.c.publish(auth.STATUS, json.dumps(status), 1, retain=True)
        time.sleep(0.5)
        self.device.ask("ntrip.set", "n1", params={"password": "secret"})
        self.assertTrue(wait_until(lambda: self.device.answer("n1") is not None, 10))
        error = self.device.answer("n1")["error"]
        self.assertEqual((error["code"], error["data"]["reason"]), (auth.CONFIRM_NEEDED, "AUTH_CONFIRM_NEEDED"))
        # From the host it passes the refusal: no node has ntrip.set here, so it is not found.
        self.host.ask("ntrip.set", "h1", topic=auth.CONFIRMED)
        self.assertTrue(wait_until(lambda: self.host.answer("h1") is not None, 10))
        self.assertEqual(self.host.answer("h1")["error"]["code"], -32601)
        # Written by the device it does not count.
        self.device.ask("ntrip.set", "d2", topic=auth.CONFIRMED)
        time.sleep(1.5)
        self.assertIsNone(self.device.answer("d2"))
        self.assertIsNone(self.host.answer("d2"))
        self.host.c.publish(auth.STATUS, json.dumps({"schema": 1, "state": "unset", "confirm": CONFIRM}), 1,
                            retain=True)

    def test_3b_the_branch_of_the_device(self):
        own, other = "rpc/app/d-abcdefghij", "rpc/app/d-zzzzzzzzzz"
        status = {"schema": 1, "state": "set", "confirm": CONFIRM, "app_rpc": True}
        self.host.c.publish(auth.STATUS, json.dumps(status), 1, retain=True)
        time.sleep(0.5)
        self.device.ask("rpc.app_methods", "m1")
        self.assertTrue(wait_until(lambda: self.device.answer("m1") is not None, 10))
        self.assertEqual(self.device.answer("m1")["result"], [])
        # Only app methods go over the branch; the answer stays on it, the anonymous client does not see it.
        self.device.ask("rpc.ping", "b1", topic=own + "/request")
        self.assertTrue(wait_until(lambda: self.device.answer("b1", own + "/response") is not None, 10))
        self.assertEqual(self.device.answer("b1", own + "/response")["error"]["code"], -32601)
        self.assertNotIn(own + "/response", self.anonymous.topics())
        # The branch of another account takes nothing of this device.
        self.device.ask("rpc.ping", "b2", topic=other + "/request")
        time.sleep(1.5)
        self.assertFalse({t for t in self.device.topics() if t.startswith(other)})
        # Without a password the branch is refused.
        self.host.c.publish(auth.STATUS, json.dumps({**status, "state": "unset"}), 1, retain=True)
        time.sleep(0.5)
        self.device.ask("rpc.ping", "b3", topic=own + "/request")
        self.assertTrue(wait_until(lambda: self.device.answer("b3", own + "/response") is not None, 10))
        self.assertEqual(self.device.answer("b3", own + "/response")["error"]["data"]["reason"], "LOGIN_OPEN")
        # New OS, old host (no app_rpc): no app methods, the branch takes nothing.
        self.host.c.publish(auth.STATUS, json.dumps({"schema": 1, "state": "set", "confirm": CONFIRM}), 1, retain=True)
        time.sleep(0.5)
        self.device.ask("rpc.app_methods", "m2")
        self.assertTrue(wait_until(lambda: self.device.answer("m2") is not None, 10))
        self.assertEqual(self.device.answer("m2")["result"], [])
        self.device.ask("rpc.ping", "b4", topic=own + "/request")
        time.sleep(1.5)
        self.assertIsNone(self.device.answer("b4", own + "/response"))
        self.host.c.publish(auth.STATUS, json.dumps({"schema": 1, "state": "unset", "confirm": CONFIRM}), 1,
                            retain=True)

    def test_4_events_of_the_host(self):
        event = {"type": "AUTH_WINDOW_OPENED", "severity": "warning", "resume": "auto"}
        self.host.c.publish(auth.EVENT, json.dumps(event), 1)

        def seen():
            with self.device.lock:
                return any(t == "events/json" and b"AUTH_WINDOW_OPENED" in p for t, p in self.device.got)
        self.assertTrue(wait_until(seen, 10))
        # Sent by the device, an event of the host does not come out.
        self.device.c.publish(auth.EVENT, json.dumps({**event, "type": "AUTH_DISARMED"}), 1)
        time.sleep(1.5)
        with self.device.lock:
            self.assertFalse(any(b"AUTH_DISARMED" in p for _, p in self.device.got))

    def bridge_online(self):
        """Online of the last status of the bridge the device read; only inside the bridge may write it."""
        with self.device.lock:
            status = [p for t, p in self.device.got if t == "mowbite/bridge/status"]
        return json.loads(status[-1]).get("online") if status else None

    def test_5_a_connect_without_answer_stays_inside(self):
        inside, outside = DOOR_INSIDE, DOOR_OUTSIDE
        # Without a status of the login nothing calls the bridge back from the outer port.
        self.host.c.publish(auth.STATUS, "", 1, retain=True)
        time.sleep(0.5)
        inside.cut(drop=1)
        self.assertTrue(wait_until(lambda: self.bridge_online() is False, 10),
                        "the bridge did not lose its connection")
        self.assertTrue(wait_until(self.bridge_online, 20), "the bridge did not come back inside")
        self.assertEqual((inside.count("dropped"), outside.count("passed")), (1, 0))

    def test_6_an_armed_login_calls_it_back_from_the_outer_port(self):
        inside, outside = DOOR_INSIDE, DOOR_OUTSIDE
        # Without the internal listener the bridge takes the outer port, as at a broker before the login.
        inside.shut()
        self.assertTrue(wait_until(lambda: outside.count("passed") == 1, 20), "the bridge did not take the outer port")
        self.host.c.publish(auth.STATUS, json.dumps({"schema": 1, "state": "unset", "confirm": CONFIRM}), 1,
                            retain=True)
        time.sleep(3.0)
        self.assertFalse(self.bridge_online())
        self.assertEqual(outside.count("passed"), 1, "the bridge left the outer port with nowhere to go")
        inside.open()
        self.assertTrue(wait_until(self.bridge_online, 20), "the bridge did not come back inside")


@launch_testing.post_shutdown_test()
class AfterShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
