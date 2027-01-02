"""The login of MowBite OS on the broker (FP56): mowbite-host writes the configuration of mosquitto and its password
and rights files from the login list (login.py), answers auth.* on the anteroom and the session topics, and switches
the broker when the login is armed or disarmed.

The configuration never changes with the state: an internal listener on 127.0.0.1:1884 for the bridge and the host,
each with a key of its own, the outer listeners 1883 and 9001, which allow everything anonymously while the login is
open and only the anteroom once it is armed, 9002 for away from home (login.remote_rights_file), which never allows more
than rpc/remote and STOP, and 9003 on 127.0.0.1 behind the encrypted door (door.py), with the rights of 1883. With
auth.tls_only 1883 and 9001 know no accounts: the anteroom and STOP stay. Accounts change by a reload (SIGHUP), which
drops a client whose account is gone; arming and disarming restart the broker, which drops every connection.

A mower whose broker still runs another configuration is migrated: the host writes this one and restarts the broker
once the mower is at rest (at once when the list is armed), then starts again itself to connect internally.
"""
import base64
import grp
import hashlib
import json
import os
import re
import threading
import time

from mowbite_host import Refused, box, door, files, gesture, login

STATUS = "mowbite/auth/status"
REQUEST = "mowbite/auth/request"
RESPONSE = "mowbite/auth/response/"
SESSION = "mowbite/auth/session/"
# The same from away: only the listener 9002 allows them, and it does not allow the ones above.
REMOTE_REQUEST = "mowbite/remote/auth/request"
REMOTE_SESSION = "mowbite/remote/auth/session/"
# And behind the encrypted door: only its listener allows them once the login is armed. While the login is open anyone
# may write them, but then there are no accounts.
TLS_REQUEST = "mowbite/tls/auth/request"
TLS_SESSION = "mowbite/tls/auth/session/"
WAYS = ((login.TLS, TLS_REQUEST, TLS_SESSION), (login.AWAY, REMOTE_REQUEST, REMOTE_SESSION),
        (login.HOME, REQUEST, SESSION))
# What the broker takes at most, so that nobody in the network fills its memory: bytes of a message (the bridge reads
# requests up to 4 MB and answers with up to 1 MB), of its packet (topic and head on top; who announces a larger one is
# disconnected before the broker reads it), of all it holds at once, and connections of each outer listener.
MESSAGE_LIMIT = 16000000
PACKET_LIMIT = MESSAGE_LIMIT + 100000
MEMORY_LIMIT = 256000000
OUTER_CONNECTIONS = 100
# The bridge runs what the host sends here as a confirmed call; only the internal accounts may write it.
CONFIRMED = "mowbite/host/confirmed"
# Events of the login, sent on by the bridge as events of the OS.
EVENT = "mowbite/host/event"
CLIENT = re.compile(r"[A-Za-z0-9._-]{1,64}")
INTERNAL_PORT = 1884
REMOTE_PORT = 9002
INTERNAL_USERS = ("bridge", "host")
# How many clients the broker has; with the status of the bridge the count of clients from outside while open.
CLIENTS = "$SYS/broker/clients/connected"
BRIDGE_STATUS = "mowbite/bridge/status"
# Calls only in the box once a password is set: of the host itself and of the OS. notify.get goes both ways, outside
# without the topic, the phones and the chat (the bridge holds them back); so does notify.test, whose address or number
# is personal.
CONFIRM_HOST = ("firmware.update", "host.esim_add", "host.kernel_probe", "host.remote_forget", "host.remote_login",
                "host.remote_set", "host.ssh", "host.usb_mode", "host.wifi_set")
CONFIRM_OS = ("alarm.code.set", "ntrip.set", "notify.set", "notify.push_add", "notify.push_remove",
              "notify.sms_add", "notify.sms_remove", "notify.telegram_begin", "notify.telegram_remove")
# Calls of the host that exist in the box only, and only for a device of the app (not Home Assistant).
APP_BOX_HOST = ("host.hotspot_get", "host.hotspot_set")
IN_BOX_OS = (*CONFIRM_OS, "notify.get", "notify.test")
CONFIRM_NEEDED = -32001
# How long the broker and the OS may take to come back after a restart of arming or disarming.
SWITCH_S = 30.0
# s an answer has to reach the client before the broker drops it or restarts.
ANSWER_OUT_S = 0.2
# The OS answers a confirmed call within this time.
OS_ANSWER_S = 10.0
# A drop falls this often while a request waits for the press, and this often while the window is open (s). The
# service looks every 2 s: a time counts as passed one second early, so each is met at the look it falls on.
REQUEST_EVERY = 2.0
WINDOW_EVERY = 10.0
# s that sound.list of the OS is taken as it was.
SOUND_FRESH = 10.0
# Not connected this long after the start while the configuration is in place: the broker runs another one. Each
# restart that does not help doubles the wait for the next, up to UNREACHED_MAX_S; a connection starts it over. So
# long as well until a preparation that failed is tried again.
UNREACHED_S = 30.0
UNREACHED_MAX_S = 900.0
# Where the installed OS names the topics a signed-in client may read (x-topics of its API schema).
SCHEMA_PATH = "install/mowbite_api/share/mowbite_api/api.schema.json"
# The schema is far bigger than the small files of files.MAX_TEXT.
SCHEMA_MAX = 16 * 1024 * 1024
# The first api with mowbite/stop.
STOP_API = 77
KEY_BYTES = 32
ROUNDS = 101


def key_line(key, salt=None):
    """The password line of mosquitto for a key: PBKDF2-HMAC-SHA512, salt 12 bytes, as mosquitto_passwd writes it."""
    salt = salt or os.urandom(12)
    digest = hashlib.pbkdf2_hmac("sha512", key.encode(), salt, ROUNDS)
    return f"$7${ROUNDS}${base64.b64encode(salt).decode()}${base64.b64encode(digest).decode()}"


# The topic filters a signed-in client may read, from the schema of the OS installed in folder (the current one by
# default); [] when it names none (an OS from before the login).
def topics_of_os(paths, folder=None):
    schema = files.read_json(os.path.join(folder or paths.os.current, SCHEMA_PATH), SCHEMA_MAX)
    topics = (schema or {}).get("x-topics")
    if not isinstance(topics, list) or not all(isinstance(t, str) and t for t in topics):
        return []
    return topics


def stops(paths):
    """Whether the installed OS stops on mowbite/stop, which needs no login."""
    schema = files.read_json(os.path.join(paths.os.current, SCHEMA_PATH), SCHEMA_MAX)
    api = (schema or {}).get("x-api")
    return isinstance(api, int) and api >= STOP_API


def home_only(paths, method):
    """Whether the installed OS allows the method only at home (home_only of x-methods); True where it does not say."""
    schema = files.read_json(os.path.join(paths.os.current, SCHEMA_PATH), SCHEMA_MAX)
    methods = (schema or {}).get("x-methods")
    entry = methods.get(method) if isinstance(methods, dict) else None
    return not (isinstance(entry, dict) and entry.get("home_only") is False)


def new_key():
    return box.b64(os.urandom(KEY_BYTES))


class BrokerFiles:
    """The configuration of mosquitto and the files it names. run: command.run."""

    def __init__(self, paths, run):
        self.paths, self.run = paths, run
        # Called after each file that changed.
        self.on_change = lambda: None
        self.folder = paths.broker_files
        # internal, MQTT, WebSocket, WebSocket for away from home, WebSocket behind the encrypted door
        self.ports = (INTERNAL_PORT, 1883, 9001, REMOTE_PORT, door.BROKER_PORT)

    def path(self, name):
        return os.path.join(self.folder, name)

    def available(self):
        return os.path.isdir(os.path.dirname(self.paths.mosquitto_conf)) and os.path.exists(self.paths.mosquitto_unit)

    def conf(self):
        f = self.folder
        internal, mqtt, ws, remote, tls = self.ports
        return ("# Broker of MowBite OS, written by mowbite-host at every start; changes here are lost.\n"
                "# Internal listener for the bridge and the host; the outer ones anonymous only as far as the login\n"
                "# allows. Nothing is kept over a restart.\n"
                "per_listener_settings true\npersistence false\nlog_dest stdout\n"
                "log_type error\nlog_type warning\nlog_type notice\n"
                f"message_size_limit {MESSAGE_LIMIT}\nmax_packet_size {PACKET_LIMIT}\n"
                f"memory_limit {MEMORY_LIMIT}\n\n"
                f"listener {internal} 127.0.0.1\nallow_anonymous false\n"
                f"password_file {f}/internal.passwd\nacl_file {f}/internal.acl\n\n"
                f"listener {mqtt}\nmax_connections {OUTER_CONNECTIONS}\nallow_anonymous true\n"
                f"password_file {f}/external.passwd\nacl_file {f}/external.acl\n\n"
                f"listener {ws}\nprotocol websockets\nmax_connections {OUTER_CONNECTIONS}\nallow_anonymous true\n"
                f"password_file {f}/external.passwd\nacl_file {f}/external.acl\n\n"
                f"listener {remote}\nprotocol websockets\nmax_connections {OUTER_CONNECTIONS}\nallow_anonymous true\n"
                f"password_file {f}/accounts.passwd\nacl_file {f}/remote.acl\n\n"
                f"listener {tls} 127.0.0.1\nprotocol websockets\nmax_connections {OUTER_CONNECTIONS}\n"
                f"allow_anonymous true\npassword_file {f}/accounts.passwd\nacl_file {f}/tls.acl\n")

    def _write(self, path, text, mode=0o640):
        old = files.read_text(path)
        if old == text:
            # One written before the power went may still be of root alone.
            self._group(path, "mosquitto")
            return False
        files.write_new(path, text, mode=mode, group=self._gid("mosquitto"))
        self.on_change()
        return True

    @staticmethod
    def _gid(name):
        if os.geteuid() != 0:
            return None
        try:
            return grp.getgrnam(name).gr_gid
        except KeyError:
            return None

    def _group(self, path, name):
        group = self._gid(name)
        if group is not None and os.stat(path).st_gid != group:
            os.chown(path, 0, group)

    def internal(self, host_key):
        """The internal accounts: the bridge keeps its key while the file is there, the host takes a new one."""
        os.makedirs(self.folder, exist_ok=True)
        os.chmod(self.folder, 0o750)
        self._group(self.folder, "mosquitto")
        bridge_key = (files.read_text(self.paths.bridge_key) or "").strip()
        if not bridge_key:
            bridge_key = new_key()
            folder = os.path.dirname(self.paths.bridge_key)
            os.makedirs(folder, exist_ok=True)
            os.chmod(folder, 0o750)
            self._group(folder, "mowbite")
            files.write_new(self.paths.bridge_key, bridge_key + "\n", mode=0o640, group=self._gid("mowbite"))
        self._group(self.paths.bridge_key, "mowbite")
        lines = files.read_text(self.path("internal.passwd")) or ""
        bridge_line = next((line.split(":", 1)[1] for line in lines.splitlines() if line.startswith("bridge:")), None)
        if bridge_line is None or not self._fits(bridge_key, bridge_line):
            bridge_line = key_line(bridge_key)
        self._write(self.path("internal.passwd"), f"bridge:{bridge_line}\nhost:{key_line(host_key)}\n")
        # '#' takes in no $SYS topic: the host reads the count of clients there.
        self._write(self.path("internal.acl"), "user bridge\ntopic readwrite #\n\n"
                                               "user host\ntopic readwrite #\ntopic read $SYS/broker/clients/#\n")

    @staticmethod
    def _fits(key, line):
        parts = line.split("$")
        try:
            return key_line(key, base64.b64decode(parts[3])) == line
        except (IndexError, ValueError):
            return False

    def external(self, state, accounts, read_topics, tls_only=False):
        """The files of the outer listeners for the state; True when one changed. tls_only: 1883 and 9001 without
        accounts."""
        if state == "open":
            passwd = everyone = ""
            acl = tls = "# The login is open: anyone may do anything, as without a login.\ntopic readwrite #\n"
        else:
            everyone, tls = login.password_file(accounts), login.rights_file(accounts, read_topics, tls=True)
            plain = [] if tls_only else accounts
            passwd, acl = login.password_file(plain), login.rights_file(plain, read_topics)
        try:
            remote = login.remote_rights_file(state, accounts, read_topics)
        except ValueError as error:
            print(f"login: nothing is allowed from away: {error}", flush=True)
            remote = "# Nothing: the topics of the OS would let a client read requests of others.\n"
        changed = [self._write(self.path(name), text) for name, text in
                   (("external.passwd", passwd), ("external.acl", acl), ("accounts.passwd", everyone),
                    ("remote.acl", remote), ("tls.acl", tls))]
        return any(changed)

    def bridge_account(self):
        """(port, user, password) of the bridge for a tool of root while the host is stopped; None where the broker has
        no internal listener."""
        key = (files.read_text(self.paths.bridge_key) or "").strip()
        listener = f"listener {self.ports[0]} 127.0.0.1\n"
        if not key or listener not in (files.read_text(self.paths.mosquitto_conf) or ""):
            return None
        return self.ports[0], "bridge", key

    def write_conf(self):
        """True when the broker has to start again to take the configuration: it changed now, or before the host ended
        while it waited for the mower to rest."""
        if files.read_text(self.paths.mosquitto_conf) == self.conf():
            return os.path.exists(self.paths.broker_due)
        os.makedirs(os.path.dirname(self.paths.broker_due), exist_ok=True)
        files.write_new(self.paths.broker_due, "")
        files.write_new(self.paths.mosquitto_conf, self.conf(), mode=0o644)
        self.on_change()
        return True

    def reload(self):
        """The broker reads its files again; one that does not run (the signal finds no process) is started."""
        code, _, err = self.run(["systemctl", "kill", "--kill-whom=main", "-s", "HUP", "mosquitto.service"])
        if code != 0:
            print(f"login: reload of the broker failed ({err or code}), starting it", flush=True)
            self.restart()

    def restart(self):
        code, _, err = self.run(["systemctl", "restart", "mosquitto.service"], timeout=60)
        if code != 0:
            raise OSError(f"restart of the broker: {err or code}")
        files.remove(self.paths.broker_due)


class Tones:
    """The sounds of the login over the player of the gesture, drops of water: one for a request and an open window,
    two that rise when the window opens, two that fall when it closes, two dull ones for a refusal. Never the pattern
    of STOP."""
    REQUEST = gesture.Chime("login-request", gesture.drop(0.0, 800, 2000, 0.035))
    OPENED = gesture.Chime("login-opened", gesture.drop(0.0, 800, 2000, 0.032) + gesture.drop(0.19, 1050, 2600, 0.038))
    REFUSED = gesture.Chime("login-refused", gesture.drop(0.0, 480, 900, 0.04, splash=False) +
                            gesture.drop(0.26, 480, 900, 0.04, splash=False))
    CLOSED = gesture.Chime("login-closed", gesture.drop(0.0, 1050, 2600, 0.032) + gesture.drop(0.19, 700, 1700, 0.042))


class OsSound:
    """The sounds of the OS as the login needs them, for a mower whose speaker the OS plays (the board of an xCore).
    rpc(): probe.OsRpc or None."""

    def __init__(self, rpc, clock=time.monotonic):
        self.rpc, self.clock = rpc, clock
        self._list, self._read = {}, None

    def _sounds(self):
        if self._read is None or self.clock() - self._read >= SOUND_FRESH:
            rpc = self.rpc()
            listed = rpc.call("sound.list") if rpc else None
            self._list, self._read = listed if isinstance(listed, dict) else {}, self.clock()
        return self._list

    def quiet(self):
        return bool(self._sounds().get("quiet_now"))

    def speaker(self):
        return self._sounds().get("speaker") == "present"

    def play(self, chime):
        rpc = self.rpc()
        if rpc:
            rpc.tell("sound.login_tone", {"tone": chime.name})


class Auth:
    """The login on the broker for the service. paths: paths.Paths; run: command.run; publish(topic, text, retain);
    rpc: probe.OsRpc of the internal connection; at_rest(): None or why not; quiet(): within the quiet time of the
    sounds; speaker(): the login has a speaker to play on; info(); read_topics(); play(notes);
    os_ready(since): the OS is not running or its robot_state came after since; connected()."""

    def __init__(self, paths, run, at_rest, quiet, info, read_topics=None, play=lambda notes: None,
                 speaker=lambda: True, clock=time.time):
        read_topics = read_topics or (lambda: topics_of_os(paths))
        self.paths, self.run = paths, run
        self.files = BrokerFiles(paths, run)
        self.read_topics, self.play, self.clock = read_topics, play, clock
        self.quiet, self.speaker = quiet, speaker
        self.door = door.Door(paths, run)
        self.publish = lambda topic, text, retain: False
        self.rpc = None
        self.os_ready = lambda since: True
        self.connected = lambda: False
        self.mode = "none"
        self.host_key = None
        self._shown = None
        self._sys_clients = None
        self._bridge_online = False
        self._beeped = 0.0
        self.monotonic = time.monotonic
        self._started = self.monotonic()
        self._unreached_wait = UNREACHED_S
        self._switching = None
        self._reload_due = False
        self._done = []
        self._events = []
        # The folder of the OS whose topics the files of the broker carry.
        self._os_folder = None
        self._stops_of = (None, False)
        self.login = login.Login(paths.login, at_rest=at_rest, note=self._events.append,
                                 apply_accounts=self._apply, info=info, clock=clock, armable=self.armable,
                                 tls=self.door.offer)

    # Start ---------------------------------------------------------------------------------------------------------

    def prepare(self, at_rest):
        """Before the host connects: the files from the list. mode: "none" without a broker of the mower, "login"
        with the configuration in place, "migrate" while the broker still runs another one."""
        if not self.files.available():
            self.mode = "none"
            return self.mode
        self.door.prepare()
        self.host_key = new_key()
        self.files.internal(self.host_key)
        self._external(self.login.state, self.login.accounts())
        if not self.files.write_conf():
            self.files.reload()
            self.mode = "login"
        elif self.login.state != "open" or at_rest:
            self.files.restart()
            self.mode = "login"
        else:
            self.mode = "migrate"
        return self.mode

    def prepare_again(self, at_rest):
        """After a prepare that failed at the start of the host, at rest and with the waits of UNREACHED_S: True once
        it worked; the host then starts again to connect with it."""
        now = self.monotonic()
        if self.mode != "none" or not at_rest or now - self._started <= self._unreached_wait:
            return False
        self._started = now
        self._unreached_wait = min(2 * self._unreached_wait, UNREACHED_MAX_S)
        try:
            return self.prepare(at_rest=True) == "login"
        except Exception as error:  # noqa: BLE001 - as at the start
            print(f"login: {type(error).__name__}: {error} (next try in {self._unreached_wait:.0f} s)", flush=True)
            return False

    def connection(self):
        """(port, user, password) of the host's own connection, None for the one of the environment."""
        return (INTERNAL_PORT, "host", self.host_key) if self.mode == "login" else None

    def subscriptions(self):
        if self.mode != "login":
            return []
        return [*((topic, 1) for _, request, session in WAYS for topic in (request, session + "+")), (CLIENTS, 0),
                (BRIDGE_STATUS, 0)]

    def _external(self, state, accounts):
        self._os_folder = os.path.realpath(self.paths.os.current)
        return self.files.external(state, accounts, self.read_topics(), self.login.tls_only())

    def _apply(self, accounts):
        if self.mode == "none":
            return
        # Until the broker took them: the files are the same at the next try.
        self._reload_due = self._external(self.login.state, accounts) or self._reload_due
        if self._reload_due:
            self.files.reload()
            self._reload_due = False
            # The broker takes the files within a moment; the answer waits for it.
            time.sleep(0.2)

    # Messages ------------------------------------------------------------------------------------------------------

    def routed(self, message):
        """(user or None, request, way) of a message on an auth topic, None for any other or one to drop; way: HOME, TLS
        or AWAY of login.py. The count of clients is taken in passing."""
        if self._counted(message):
            return None
        if self.mode != "login" or message.retained:
            return None
        for way, anteroom, session in WAYS:
            if message.topic == anteroom:
                user = None
                break
            if message.topic.startswith(session) and login.USER.fullmatch(message.topic[len(session):]):
                user = message.topic[len(session):]
                break
        else:
            return None
        try:
            request = json.loads(message.payload)
        except (ValueError, UnicodeDecodeError, RecursionError):
            return None
        if not isinstance(request, dict) or not isinstance(request.get("client"), str) \
                or not CLIENT.fullmatch(request["client"]) or not isinstance(request.get("method"), str):
            return None
        return user, request, way

    def _counted(self, message):
        try:
            if message.topic == CLIENTS:
                self._sys_clients = int(message.payload)
            elif message.topic == BRIDGE_STATUS:
                self._bridge_online = json.loads(message.payload).get("online") is True
            else:
                return False
        except (ValueError, AttributeError, UnicodeDecodeError, RecursionError):
            pass
        return True

    def clients(self):
        """Clients connected from outside: all but the host and the bridge; None before the broker told."""
        if self._sys_clients is None:
            return None
        return max(0, self._sys_clients - 1 - (1 if self._bridge_online else 0))

    def handle(self, user, request, way, host_call):
        """Answers on the client's own topic; host_call(method, params) runs host.* of the service. From away the box
        takes no call the OS allows only at home."""
        params = request.get("params")
        params = {} if params is None else params
        try:
            if not isinstance(params, dict):
                raise login.invalid("params has to be an object")
            method = request["method"]
            if user is None and method == "host.confirm_start":
                result = self._host(host_call, method, params)
            elif user is None:
                result = self.login.anteroom(method, params)
            else:
                result = self.login.session(method, params, user,
                                            call=lambda m, p, u: self._inside(host_call, m, p, u, way), way=way)
            reply = {"result": {**result, "now": int(self.clock())}}
        except login.AuthRefused as why:
            reply = {"error": self.login.error_of(why)}
        except Exception as error:  # noqa: BLE001 - the caller gets an answer, the host goes on
            reply = {"error": {"code": -32603, "message": f"{type(error).__name__}: {error}",
                               "data": {"reason": "INTERNAL", "now": int(self.clock())}}}
        self.publish(RESPONSE + request["client"], json.dumps({"jsonrpc": "2.0", "id": request.get("id"), **reply}),
                     False)
        if self.login.due():
            # The caller of auth.rekey gets its answer before the broker drops it.
            time.sleep(ANSWER_OUT_S)
            self.login.settle()
        self._after()

    @staticmethod
    def _host(host_call, method, params, **how):
        try:
            result = host_call(method, params, **how)
        except Refused as why:
            raise login.AuthRefused(why.reason, str(why), data=getattr(why, "data", None),
                                    code=login.INVALID_PARAMS if why.reason == "INVALID" else -32600) from None
        return result if isinstance(result, dict) else {"result": result}

    def _inside(self, host_call, method, params, user, way):
        if way == login.AWAY and method in (*CONFIRM_HOST, *APP_BOX_HOST, *IN_BOX_OS) and home_only(self.paths, method):
            raise login.AuthRefused("HOME_ONLY", f"{method} goes only at home, in the network of the mower")
        if method in CONFIRM_HOST:
            return self._host(host_call, method, params)
        if method in APP_BOX_HOST:
            if not user.startswith("d-"):
                raise login.AuthRefused("NOT_APP", "only a device of the app may do this")
            return self._host(host_call, method, params, inside=True)
        if method in IN_BOX_OS:
            if self.rpc is None:
                raise login.AuthRefused("BUSY", "the OS cannot be reached")
            answer = self.rpc.answer(method, params, wait=OS_ANSWER_S, topic=CONFIRMED)
            if answer is None:
                raise login.AuthRefused("BUSY", "the OS did not answer")
            if "error" in answer:
                error = answer["error"] if isinstance(answer["error"], dict) else {}
                data = error.get("data") if isinstance(error.get("data"), dict) else {}
                raise login.AuthRefused(data.get("reason") or "INTERNAL", error.get("message"),
                                        data={k: v for k, v in data.items() if k not in ("reason", "now")},
                                        code=error.get("code", -32600))
            return answer.get("result")
        raise login.AuthRefused("INVALID", f'method "{method}" not found', code=login.NOT_FOUND)

    def refusal(self, method):
        """The answer of a call on rpc/request that only goes in the box, None when it may go there."""
        if self.mode != "login" or self.login.state != "set" or method not in CONFIRM_HOST:
            return None
        return self.login.error_of(login.AuthRefused("AUTH_CONFIRM_NEEDED", "this call needs the password again",
                                                     code=CONFIRM_NEEDED))

    # Main loop -----------------------------------------------------------------------------------------------------

    def look(self):
        """From the main loop: press by console, time, the end of a switch, events and the status."""
        if self.mode == "migrate":
            return
        if self.mode == "login":
            self._restart_unreached()
        if files.regular(self.paths.login_press):
            files.remove(self.paths.login_press)
            self.press("console")
        self.login.tick()
        # A newer or older OS names other topics; the broker takes them without a restart of the host.
        if self._switching is None and not self._done \
                and os.path.realpath(self.paths.os.current) != self._os_folder:
            self.door.prepare()
            self._apply(self.login.accounts())
        while self._done:
            ok, why = self._done.pop(0)
            self._switching = None
            self.login.switched(ok, why)
            self._apply(self.login.accounts())
        if self.mode == "login":
            self.door.tick()
        self._after()
        self._beep()

    def _restart_unreached(self):
        if self.connected():
            self._unreached_wait = UNREACHED_S
            return
        now = self.monotonic()
        if now - self._started <= self._unreached_wait or self._switching is not None \
                or (self.login.state == "open" and self.login.at_rest() is not None):
            return
        self._started = now
        self._unreached_wait = min(2 * self._unreached_wait, UNREACHED_MAX_S)
        print(f"login: the broker cannot be reached internally, it starts again (next in {self._unreached_wait:.0f} s)",
              flush=True)
        try:
            self.files.restart()
        except OSError as error:
            print(f"login: {error}", flush=True)

    def migrate_due(self, at_rest):
        """In migrate: True once the broker was restarted with this configuration; the host then starts again."""
        if self.mode != "migrate" or not at_rest:
            return False
        self.files.restart()
        return True

    def arm(self):
        """The mower arms its login by itself (login_default.py)."""
        self.login.arm()
        self._after()

    def press(self, proof="button"):
        what = self.login.press(proof)
        self.play({"opened": Tones.OPENED, "refused": Tones.REFUSED, "closed": Tones.CLOSED}.get(what, Tones.REQUEST))
        self._after()
        return what

    def _beep(self):
        every = WINDOW_EVERY if self.login.window else REQUEST_EVERY if self.login.request else None
        if every is None or self.clock() - self._beeped < every - 1.0 or not self.tone():
            return
        self._beeped = self.clock()
        self.play(Tones.REQUEST)

    # Whether the drops of a request and an open window can be heard now; a press always gets its tone.
    def tone(self):
        return bool(self.speaker()) and not self.quiet()

    def _after(self):
        """Events out, a switch begun, the status when it changed."""
        while self._events:
            # Every event of the login goes on by itself.
            self.publish(EVENT, json.dumps({**self._events.pop(0), "resume": "auto"}), False)
        if self.login.busy and self._switching is None:
            self._switching = self.login.busy
            thread = threading.Thread(target=self._switch, args=(self.login.busy,), daemon=True)
            thread.start()
        if self.mode != "login":
            return
        # The bridge refuses these outside the box once a password is set; retained, so it holds without the host.
        # app_rpc: the rights file has the branch of each account of the app (login.app_rights).
        status = {**self.login.status(), "tone": self.tone(), "confirm": [*CONFIRM_HOST, *CONFIRM_OS],
                  "app_rpc": True, "stop": self._stops()}
        if status["state"] == "open":
            status["clients"] = self.clients()
        shown = json.dumps({k: v for k, v in status.items() if k != "t"}, sort_keys=True)
        if shown != self._shown and self.publish(STATUS, json.dumps(status), True):
            self._shown = shown

    # stops() of the installed OS, read once.
    def _stops(self):
        folder = os.path.realpath(self.paths.os.current)
        if self._stops_of[0] != folder:
            self._stops_of = (folder, stops(self.paths))
        return self._stops_of[1]

    def connected_again(self):
        """After every connect: the status again, the broker may have lost it."""
        self._shown = None
        if self.mode == "login":
            self._after()
        else:
            self.publish(STATUS, "", True)

    def _switch(self, doing):
        """In a thread of its own: the broker restarted with the files of the state after arming or disarming; on a
        failure the files of before again."""
        before = self.login.state
        after = "unset" if doing == "arming" else "open"
        why = ""
        try:
            self._external(after, [] if after == "open" else self.login.accounts())
            # The caller of auth.arm or auth.disarm gets its answer first.
            time.sleep(ANSWER_OUT_S)
            since = self.clock()
            self.files.restart()
            deadline = time.monotonic() + SWITCH_S
            while time.monotonic() < deadline and not (self.connected() and self.os_ready(since)):
                time.sleep(0.5)
            if self.connected() and self.os_ready(since):
                self._done.append((True, ""))
                return
            why = "the broker or the OS did not come back"
        except Exception as error:  # noqa: BLE001
            why = f"{type(error).__name__}: {error}"
        try:
            self._external(before, self.login.accounts())
            self.files.restart()
        except Exception as error:  # noqa: BLE001
            why += f"; going back: {type(error).__name__}: {error}"
        self._done.append((False, why))

    def target_refusal(self, component, folder):
        """For the updater: why the OS or host in folder cannot run behind this login, None when it can or the
        login is open."""
        if self.mode == "none" or (self.login.state == "open" and self.login.busy != "arming"):
            return None
        if component == "os" and not topics_of_os(self.paths, folder):
            return "this OS cannot run behind the login: turn the login off first or take a newer one"
        if component == "host" and not os.path.exists(os.path.join(folder, "mowbite_host", "auth.py")):
            return "this host knows no login: turn the login off first or take a newer one"
        return None

    def armable(self):
        """Why the login cannot be armed on this mower now, None when it can."""
        if self.mode != "login":
            return "the broker does not run the configuration of the login yet"
        if not self.read_topics():
            return "the installed OS cannot run behind a login"
        return None
