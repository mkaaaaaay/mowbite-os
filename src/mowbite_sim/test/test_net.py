"""mowbite_net and mowbite_stats in the simulation (FP22 B4): the whole stack of sim.launch.py on a private mosquitto,
and one HTTP server on the loopback that plays the ntfy server, two phones (one no longer signed up), Telegram and
open-meteo. notify.* over MQTT as the app does, a push of a change to the targets of before (G13), a test push that
drops the phone gone, a push of an event, the reports of an alarm to a phone and to the chat of a bot, the weather for
the schedule, stats.*, the way back to OpenMower through an updater the server plays (openmower.*); at the end no token
is in any output of a process and in no file but notify.json, which only the owner may read.

Run in a sourced workspace with mosquitto installed: launch_test /ws/src/mowbite_sim/test/test_net.py
"""
import base64
import json
import os
import stat
import sys
import tempfile
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import launch
import launch_testing
import launch_testing.actions
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch.actions import TimerAction
from mowbite_msgs.msg import MqttPublish, Weather, WeatherRequest
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from sim_common import mosquitto, mqtt_connect, mqtt_rpc, sim_files, sim_stack, store_answer, wait_until  # noqa: E402

MQTT_PORT = 18879
HTTP_PORT = 18891
BASE = f"http://127.0.0.1:{HTTP_PORT}"
TOKEN = "tk_sim_7f3a9c"
BOT_TOKEN = "123456789:sim_7f3a9c_sim_7f3a9c_sim"
KEY = base64.b64encode(b"k" * 32).decode()
SECRETS = (TOKEN, BOT_TOKEN, KEY)
PICTURE = b"\xff\xd8 a picture of the garden \xff\xd9"
PHONE = BASE + "/up/phone"
GONE = BASE + "/up/gone"
WORK = tempfile.mkdtemp(prefix="mowbite_net_")
STATE, FLAGS, RX, DATA = sim_files(WORK)
CONFIG = os.path.join(WORK, "net.yaml")
WEATHER = {"current": {"precipitation": 0.4, "temperature_2m": 6.5},
           "minutely_15": {"precipitation": [0.1] * 12}}

REQUESTS = []
# What was written to the bot, for its next getUpdates.
UPDATES = []
LOCK = threading.Lock()
UPDATER = "/cgi-bin/updater"
# The status of the updater as its GET gives it; MowBite OS runs in OpenMower's place.
UPDATER_STATUS = {"os_switch": "on 1796900000", "os": "switched 1796900000 kept start", "os_at": "1796900100",
                  "switch_os": "", "progress": ""}


class Handler(BaseHTTPRequestHandler):
    def _record(self, body):
        with LOCK:
            REQUESTS.append({"method": self.command, "path": self.path, "auth": self.headers.get("Authorization"),
                             "body": body})

    def do_GET(self):  # noqa: N802
        self._record(None)
        if self.path == UPDATER:
            with LOCK:
                self._text(json.dumps({"conf": {}, "parts": [], "status": UPDATER_STATUS}), "application/json")
            return
        data = json.dumps(WEATHER).encode() if self.path.startswith("/v1/forecast") else b"{}"
        self.send_response(200 if self.path.startswith("/v1/forecast") else 404)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _text(self, text, kind):
        data = text.encode()
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_POST(self):  # noqa: N802
        length = int(self.headers.get("Content-Length", "0"))
        data = self.rfile.read(length)
        if self.headers.get("Content-Type") != "application/json":
            self._record(data)
            if self.path.startswith("/bot"):
                self._text(json.dumps({"ok": True, "result": {"message_id": 1}}), "application/json")
            else:
                self._text(json.dumps({"id": "x", "attachment": {"url": BASE + "/file/x.bin"}}), "application/json")
            return
        self._record(json.loads(data or b"null"))
        if self.path.startswith("/bot"):
            self._telegram(self.path)
            return
        if self.path == UPDATER + "?switch=openmower":
            # As the updater: ok on the OS without a switch on its way and with the JSON header, the switch begins.
            with LOCK:
                took = (UPDATER_STATUS["os_switch"].startswith("on") and not UPDATER_STATUS["switch_os"]
                        and self.headers.get("Content-Type") == "application/json")
                if took:
                    UPDATER_STATUS.update(switch_os="openmower export", progress="os back 10 1796900500")
            self._text("ok\n" if took else "bad\n", "text/plain")
            return
        self.send_response(410 if self.path == "/up/gone" else 200)
        self.send_header("Content-Length", "0")
        self.end_headers()

    def _telegram(self, path):
        if not path.startswith(f"/bot{BOT_TOKEN}/"):
            self.send_response(401)
            self.send_header("Content-Length", "0")
            self.end_headers()
            return
        with LOCK:
            updates = UPDATES[:]
            if path.endswith("/getUpdates"):
                UPDATES.clear()
        results = {"getMe": {"username": "sim_bot"}, "getUpdates": updates}
        result = results.get(path.rsplit("/", 1)[1], {"message_id": 77})
        self._text(json.dumps({"ok": True, "result": result}), "application/json")

    def log_message(self, *args):
        pass


def generate_test_description():
    with open(os.path.join(get_package_share_directory("mowbite_sim"), "config", "sim.yaml")) as f:
        text = f.read()
    with open(CONFIG, "w") as f:
        f.write(text + f"\nmowbite_net:\n  ros__parameters:\n    weather_server: {BASE}\n"
                f"    telegram_server: {BASE}\n"
                f"    updater_url: {BASE}{UPDATER}\n")
    return launch.LaunchDescription([mosquitto(WORK, MQTT_PORT),
                                     TimerAction(period=1.0, actions=[sim_stack(WORK, MQTT_PORT,
                                                                                extra_config=CONFIG)]),
                                     launch_testing.actions.ReadyToTest()]), {}


def posts(since, path=None):
    with LOCK:
        return [r for r in REQUESTS[since:] if r["method"] == "POST" and (path is None or r["path"] == path)]


class TestNet(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.server = ThreadingHTTPServer(("127.0.0.1", HTTP_PORT), Handler)
        threading.Thread(target=cls.server.serve_forever, daemon=True).start()
        cls.answers, cls.lock = {}, threading.Lock()
        cls.client = mqtt_connect("test_net", MQTT_PORT,
                                  lambda c, u, m: store_answer(cls.answers, cls.lock, m.payload), "rpc/response")
        rclpy.init()
        cls.node = rclpy.create_node("test_net_probe")
        cls.weather = []
        cls.node.create_subscription(Weather, "net/weather", cls.weather.append, 10)
        cls.ask_weather = cls.node.create_publisher(WeatherRequest, "net/weather/request", 10)
        cls.publish = cls.node.create_publisher(MqttPublish, "bridge/publish", 100)
        cls.host_event = cls.node.create_publisher(String, "host/event", 50)
        cls.picture = cls.node.create_publisher(CompressedImage, "camera/alarm_report", 1)
        cls.events = []
        cls.modem = []
        cls.node.create_subscription(
            MqttPublish, "bridge/publish",
            lambda m: cls.events.append(json.loads(m.payload)) if m.topic == "events/json" else
            cls.modem.append(json.loads(m.payload)) if m.topic == "mowbite/host/modem" else None, 100)
        cls.spin = threading.Thread(target=rclpy.spin, args=(cls.node,), daemon=True)
        cls.spin.start()

    @classmethod
    def tearDownClass(cls):
        cls.client.loop_stop()
        cls.client.disconnect()
        cls.server.shutdown()
        cls.node.destroy_node()
        rclpy.try_shutdown()

    def rpc(self, method, params=None):
        answer = mqtt_rpc(self.client, self.answers, self.lock, method, params)
        self.assertIsNotNone(answer, method)
        for secret in SECRETS:
            self.assertNotIn(secret, json.dumps(answer))
        return answer

    def result(self, method, params=None):
        answer = self.rpc(method, params)
        self.assertIn("result", answer, answer)
        return answer["result"]

    def test_net(self):
        def offered():
            answer = mqtt_rpc(self.client, self.answers, self.lock, "rpc.methods") or {}
            return {"notify.get", "stats.get"} <= set(answer.get("result", []))

        self.assertTrue(wait_until(offered, 60), "notify.* and stats.* in rpc.methods")
        first = self.result("notify.get")
        self.assertFalse(first["stored"])
        self.assertFalse(first["has_token"])

        # Saved for the first time: no push, there was no target before.
        mark = len(REQUESTS)
        got = self.result("notify.set", {"server": BASE, "topic": "sim_topic", "token": TOKEN, "lang": "en",
                                         "name": "Simi", "url": "http://mower.sim",
                                         "events": ["done", "emergency"]})
        self.assertTrue(got["has_token"])
        self.assertTrue(got["stored"])
        bad = self.rpc("notify.set", {"topic": "a/b"})
        self.assertEqual(bad["error"]["code"], -32602)
        self.assertEqual(bad["error"]["data"], {"field": "topic", "reason": "format"})

        # A phone added: the targets of before (the topic) hear of it, with the token.
        self.result("notify.push_add", {"address": PHONE})
        sent = wait_until(lambda: posts(mark, "/"), 20)
        self.assertTrue(sent, "push of the change to the topic")
        self.assertEqual(sent[0]["auth"], "Bearer " + TOKEN)
        self.assertEqual(sent[0]["body"]["topic"], "sim_topic")
        self.assertEqual(sent[0]["body"]["title"], "Notifications changed")
        self.assertEqual(posts(mark, "/up/phone"), [], "the new phone is not a target of before")
        mark = len(REQUESTS)
        self.result("notify.push_add", {"address": GONE})
        self.assertTrue(wait_until(lambda: posts(mark, "/up/phone"), 20), "the phone hears of the second")

        # The test push to all; the phone no longer signed up drops out.
        mark = len(REQUESTS)
        self.assertEqual(self.result("notify.test"), {"result": "sent"})
        phone = posts(mark, "/up/phone")
        self.assertEqual(len(phone), 1)
        self.assertEqual(phone[0]["body"]["kind"], "test")
        self.assertIsNone(phone[0]["auth"])
        self.assertNotIn(TOKEN, json.dumps(phone[0]["body"]))
        self.assertEqual(self.result("notify.get")["pushes"], [PHONE])
        log = self.result("notify.log", {"limit": 5})
        self.assertEqual(log[0]["kind"], "test")
        self.assertTrue(log[0]["sent"])

        # An SMS the network refused, as the host tells: in the log, and once as a push.
        self.result("notify.sms_add", {"number": "+4915111111111", "events": ["alarm"]})
        self.assertEqual(self.result("notify.test", {"channel": "sms"}), {"result": "sent"})
        entry = self.result("notify.log", {"limit": 1})[0]
        self.assertEqual((entry["channel"], entry["result"], entry["sent"]), ("sms", "handed", True))
        mark = len(REQUESTS)
        self.host_event.publish(String(data=json.dumps(
            {"type": "SMS", "kind": "test", "result": "failed", "reason": "SMS_REJECTED", "sms_id": entry["sms_id"]})))
        failed = wait_until(lambda: posts(mark, "/up/phone"), 20)
        self.assertEqual([push["body"]["kind"] for push in failed], ["sms_failed"])
        log = self.result("notify.log", {"limit": 5})
        entry = next(e for e in log if e.get("sms_id") == entry["sms_id"])
        self.assertEqual((entry["result"], entry["reason"], entry["sent"]), ("failed", "SMS_REJECTED", False))

        # An event of the logic: done is picked.
        mark = len(REQUESTS)
        event = MqttPublish(topic="events/json", payload=json.dumps({"type": "JOB_COMPLETE", "t": time.time(), "x": 0.0, "y": 0.0}))
        self.publish.publish(event)
        done = wait_until(lambda: posts(mark, "/up/phone"), 20)
        self.assertTrue(done)
        self.assertEqual(done[0]["body"]["title"], "Done mowing")
        self.assertEqual(done[0]["body"]["api"], "http://mower.sim")

        self.alarm_reports()

        # The weather for the schedule, twice: the second from the store.
        for i in (1, 2):
            self.ask_weather.publish(WeatherRequest(id=i, latitude=52.12, longitude=9.99, hours=2))
            self.assertTrue(wait_until(lambda: any(w.id == i for w in self.weather), 20), f"weather {i}")
        first, second = [next(w for w in self.weather if w.id == i) for i in (1, 2)]
        self.assertTrue(first.ok)
        self.assertTrue(first.has_rain)
        self.assertAlmostEqual(first.rain_hour_mm[1], 0.4)
        self.assertAlmostEqual(first.temp_c, 6.5)
        self.assertGreater(second.age_s, 0)
        with LOCK:
            self.assertEqual(sum(r["path"].startswith("/v1/forecast") for r in REQUESTS), 1)

        # stats.*
        stats = self.result("stats.get")
        self.assertEqual(stats["schema"], 1)
        self.assertEqual([p["key"] for p in stats["parts"]], ["blade", "clean"])
        due = self.result("stats.part_due", {"part": "blade", "hours": 5})
        self.assertEqual(due["parts"][0]["due_h"], 5)
        self.assertEqual(self.rpc("stats.part_done", {"part": "wheels"})["error"]["data"]["reason"], "unknown")

        # count.*: on from the start, off is stored; the simulation reports nothing (count_url empty).
        self.assertEqual(self.result("count.get"), {"enabled": True})
        self.assertEqual(self.result("count.set", {"enabled": False}), {"enabled": False})
        bad = self.rpc("count.set", {"enabled": "no"})
        self.assertEqual(bad["error"]["data"], {"field": "enabled", "reason": "type"})
        self.assertEqual(self.rpc("count.get", {"x": 1})["error"]["code"], -32602)
        self.assertEqual(self.result("count.get"), {"enabled": False})
        count = os.path.join(DATA, "count.json")
        self.assertTrue(wait_until(lambda: os.path.exists(count), 5))
        with open(count) as f:
            self.assertEqual(json.load(f), {"schema": 1, "enabled": False, "id": None, "day": None})
        with LOCK:
            self.assertFalse([r for r in REQUESTS if "count" in r["path"]], REQUESTS)

        self.way_back()

        # The files: the token only in notify.json, readable by the owner alone.
        path = os.path.join(DATA, "notify.json")
        self.assertTrue(wait_until(lambda: os.path.exists(path), 5))
        self.assertEqual(stat.S_IMODE(os.stat(path).st_mode), 0o600)
        for root, _, files in os.walk(DATA):
            for name in files:
                path = os.path.join(root, name)
                try:
                    if name in ("notify.json", "notify.json.tmp"):
                        self.assertEqual(stat.S_IMODE(os.stat(path).st_mode), 0o600, name)
                        continue
                    with open(path, "rb") as f:
                        text = f.read()
                    for secret in SECRETS:
                        self.assertNotIn(secret.encode(), text, name)
                except FileNotFoundError:
                    # A temp file renamed in the meantime.
                    continue

    def alarm_reports(self):
        """A bot linked to a chat, a phone with a key: both get the picture and the place of an alarm."""
        def telegram(method, since=0):
            return posts(since, f"/bot{BOT_TOKEN}/{method}")

        refused = self.rpc("notify.telegram_begin", {"token": "123456789:another_token_of_a_bot"})["error"]
        self.assertEqual((refused["code"], refused["data"]["event"], refused["data"]["reason"]),
                         (-32600, "TELEGRAM_REFUSED", "TELEGRAM_TOKEN"), refused)
        self.assertIsNone(self.result("notify.get")["telegram"])
        begun = self.result("notify.telegram_begin", {"token": BOT_TOKEN})
        self.assertEqual(begun["bot"], "sim_bot")
        self.assertEqual(self.result("notify.get")["telegram"],
                         {"bot": "sim_bot", "chat": None, "until": begun["until"]})
        code = begun["link"].split("https://t.me/sim_bot?start=")[1]
        with LOCK:
            UPDATES.extend({"update_id": i, "message": {"text": text, "chat": {"id": i, "type": "private",
                                                                              "first_name": f"Jo {i}"}}}
                           for i, text in ((5, "/start guess"), (6, "/start " + code)))
        hello = wait_until(lambda: telegram("sendMessage"), 15)
        self.assertTrue(hello, "no word to the chat")
        self.assertEqual((hello[0]["body"]["chat_id"], hello[0]["body"]["text"].split("\n")[0]),
                         ("6", "Connected with Simi"))
        self.assertEqual(self.result("notify.get")["telegram"], {"bot": "sim_bot", "chat": "Jo 6", "until": None})
        self.assertEqual(self.result("notify.test", {"channel": "telegram"}), {"result": "sent"})
        self.assertEqual(len(telegram("sendMessage")), 2)
        self.assertEqual(self.result("notify.push_add", {"address": PHONE, "key": KEY})["sealed"], [PHONE])

        mark = len(REQUESTS)
        self.assertEqual(self.modem, [], "the modem is for an alarm only")
        self.result("alarm.settings.set", {"photos": True, "report_photos": True})
        self.assertEqual(self.result("alarm.raise", {"siren": False}), {"raised": True})

        def reports():
            return [r for r in posts(mark, "/up/phone") if r["body"]["kind"] == "alarm_report"]

        def told():
            self.picture.publish(CompressedImage(format="jpeg", data=PICTURE))
            return reports() and telegram("sendLocation")

        self.assertTrue(wait_until(told, 30, poll=0.5), REQUESTS[mark:])
        self.assertEqual(self.modem[0], {"seconds": 90})
        report = reports()[0]["body"]
        self.assertEqual((report["kind"], report["v"]), ("alarm_report", 1))
        self.assertEqual(sorted(report), ["box", "kind", "v"])
        self.assertGreater(len(base64.b64decode(report["box"], validate=True)), 200)
        with LOCK:
            pictures = [r for r in REQUESTS[mark:] if isinstance(r["body"], bytes)]
        photo = next(r for r in pictures if r["path"].endswith("/sendPhoto"))
        upload = next(r for r in pictures if not r["path"].startswith("/bot"))
        self.assertEqual(upload["auth"], "Bearer " + TOKEN)
        self.assertEqual(len(upload["body"]), len(PICTURE) + 28)
        self.assertNotIn(b"garden", upload["body"])
        self.assertIn(PICTURE, photo["body"])
        place = telegram("sendLocation")[0]["body"]
        got = self.result("alarm.get")
        self.assertAlmostEqual(place["latitude"], got["position"]["lat"], places=3)
        self.assertEqual(got["report"], {"seconds": 300, "position": True, "photos": True})
        self.assertIn("alarm_report", [e["kind"] for e in self.result("notify.log", {"limit": 5})])

        # Over: the place moves no more, and the modem may go.
        self.assertEqual(self.result("alarm.clear"), {"cleared": True})
        ended = wait_until(lambda: telegram("stopMessageLiveLocation"), 15)
        self.assertTrue(ended)
        self.assertEqual(ended[0]["body"]["message_id"], 77)
        self.assertTrue(wait_until(lambda: self.modem[-1] == {"seconds": 0}, 15), self.modem)
        self.assertIsNone(self.result("notify.telegram_remove")["telegram"])

    def way_back(self):
        """openmower.*: offered while the updater says on; back checks the mower before it asks the updater."""
        def methods():
            return set((mqtt_rpc(self.client, self.answers, self.lock, "rpc.methods") or {}).get("result", []))

        self.assertTrue(wait_until(lambda: {"openmower.status", "openmower.back"} <= methods(), 60), methods())
        self.assertEqual(self.result("openmower.status"),
                         {"state": "ready", "reason": None, "progress": None, "t": 1796900100, "last_back": None})
        self.assertEqual(self.rpc("openmower.status", {"x": 1})["error"]["code"], -32602)
        # Off the station: refused, the updater is not asked.
        mark = len(REQUESTS)
        refused = self.rpc("openmower.back")
        self.assertEqual(refused["error"]["code"], -32600, refused)
        self.assertEqual((refused["error"]["data"]["event"], refused["error"]["data"]["reason"]),
                         ("OPENMOWER_REFUSED", "NOT_DOCKED"), refused)
        self.assertEqual(posts(mark, UPDATER + "?switch=openmower"), [])
        # On the contacts: taken, OPENMOWER_SWITCH, then the switch shows running.
        with open(FLAGS, "w") as f:
            json.dump({"dock": 1}, f)
        since = len(self.events)

        def back():
            answer = self.rpc("openmower.back")
            return answer if answer.get("error", {}).get("data", {}).get("reason") != "NOT_DOCKED" else None

        taken = wait_until(back, 20, poll=0.5)
        self.assertIsNotNone(taken)
        self.assertEqual(taken.get("result"), {"accepted": True}, taken)
        self.assertEqual(len(posts(mark, UPDATER + "?switch=openmower")), 1)
        switch = wait_until(lambda: next((e for e in self.events[since:] if e["type"] == "OPENMOWER_SWITCH"), None), 5)
        self.assertEqual((switch["reason"], switch["severity"], switch["resume"]), ("BACK", "info", "auto"), switch)
        def running():
            status = self.result("openmower.status")
            return status if status["state"] == "running" else None

        running = wait_until(running, 15)
        self.assertIsNotNone(running)
        self.assertEqual(running["progress"], {"step": "back", "percent": 10, "since": 1796900500}, running)
        self.assertEqual(self.rpc("openmower.back")["error"]["data"]["reason"], "SWITCHING")
        # OpenMower runs again: no longer offered.
        with LOCK:
            UPDATER_STATUS.update(os_switch="yes 900 keep import", switch_os="", progress="")
        self.assertTrue(wait_until(lambda: "openmower.status" not in methods(), 15), methods())
        with open(FLAGS, "w") as f:
            json.dump({}, f)


@launch_testing.post_shutdown_test()
class TestOutput(unittest.TestCase):
    def test_the_token_is_in_no_output(self, proc_output):
        for process in proc_output.processes():
            text = "".join(o.text.decode(errors="replace") for o in proc_output[process])
            for secret in SECRETS:
                self.assertNotIn(secret, text, process)
            self.assertNotIn("/up/phone", text, process)
