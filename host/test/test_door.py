"""The encrypted door (door.py): its key, the copy of its program, its unit; with mosquitto and the built program
(MOWBITE_DOOR=<mowbite-door of host/door/compile.sh>) the whole way of a device through it.

  python3 -I host/test/test_door.py
"""
import hashlib
import json
import os
import re
import shutil
import socket
import ssl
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
from cryptography import x509  # noqa: E402
from cryptography.hazmat.primitives import serialization  # noqa: E402
from mowbite_host import auth, box, door, files, login, paths, remote  # noqa: E402
import support  # noqa: E402
import test_auth  # noqa: E402

PROGRAM = os.environ.get("MOWBITE_DOOR", "")


class Units:
    """systemd as the host sees it: the state of each unit, "" for one it does not know."""

    def __init__(self):
        self.calls, self.state, self.fails = [], {}, False

    def __call__(self, argv, timeout=30, input=None):  # noqa: A002 - as command.run
        self.calls.append(argv)
        if argv[0] == "systemd-run":
            if self.fails:
                return 1, "", "no"
            self.state[next(a[len("--unit="):] for a in argv if a.startswith("--unit="))] = "active"
        elif argv[:2] == ["systemctl", "is-active"]:
            state = self.state.get(argv[2], "inactive")
            return (0 if state == "active" else 3), state + "\n", ""
        elif argv[:2] == ["systemctl", "stop"]:
            self.state.pop(argv[2], None)
        return 0, "", ""

    def of(self, *what):
        return [argv for argv in self.calls if tuple(argv[:len(what)]) == what]

    def starts(self, unit=door.UNIT):
        return [argv for argv in self.of("systemd-run") if f"--unit={unit}" in argv]


class Base(test_auth.Base):
    def setUp(self):
        super().setUp()
        self.units, self.now = Units(), 1000.0
        self.sees = {door.PORT: door.OPEN, door.TRIAL_PORT: door.OPEN}
        self.os("a", b"program a")
        self.door = self.make_door()
        self.settle()

    def make_door(self):
        made = door.Door(self.paths, self.units, clock=lambda: self.now,
                         look=lambda port, pin, through: self.sees[port])
        made.prepare()
        return made

    # An OS of this version is installed now, with this program or without.
    def os(self, version, program=None):
        folder = os.path.join(self.root, "versions", version)
        os.makedirs(os.path.join(folder, "door"), exist_ok=True)
        if program is not None:
            with open(os.path.join(folder, "door", "mowbite-door"), "wb") as f:
                f.write(program)
        os.makedirs(os.path.dirname(self.paths.os.current), exist_ok=True)
        if os.path.islink(self.paths.os.current):
            os.unlink(self.paths.os.current)
        os.symlink(folder, self.paths.os.current)

    def tick(self, seconds=door.TICK_S):
        self.now += seconds
        self.door.tick()

    # Long enough for a trial and what follows.
    def settle(self, times=5):
        for _ in range(times):
            self.tick()

    def program(self):
        with open(self.door.program, "rb") as f:
            return f.read()

    def given(self, unit=door.UNIT):
        argv = self.units.starts(unit)[-1] if self.units.starts(unit) else self.door._unit_argv(unit, "", "")
        given = {}
        for name, _, value in (a[len("--property="):].partition("=") for a in argv if a.startswith("--property=")):
            given.setdefault(name, []).append(value)
        return argv, given


class Key(Base):
    def test_one_key_for_good(self):
        offer = self.door.offer()
        self.assertEqual(offer["port"], 8443)
        self.assertRegex(offer["pin"], r"^[A-Za-z0-9_-]{43}$")
        self.assertEqual(self.make_door().offer(), offer)
        # A certificate that is gone or of another key comes anew, the key stays.
        with open(self.paths.tls_cert) as f:
            before = f.read()
        for text in (None, "", "no certificate"):
            os.unlink(self.paths.tls_cert)
            if text is not None:
                with open(self.paths.tls_cert, "w") as f:
                    f.write(text)
            self.assertEqual(self.make_door().offer(), offer)
        os.unlink(self.paths.tls_key)
        self.assertNotEqual(self.make_door().offer(), offer)
        other = self.make_door().offer()
        with open(self.paths.tls_cert, "w") as f:
            f.write(before)
        self.assertEqual(self.make_door().offer(), other)
        self.assertEqual(self.pin_of_certificate(), other["pin"])

    def pin_of_certificate(self):
        with open(self.paths.tls_cert, "rb") as f:
            made = x509.load_pem_x509_certificate(f.read())
        spki = made.public_key().public_bytes(serialization.Encoding.DER,
                                              serialization.PublicFormat.SubjectPublicKeyInfo)
        return box.b64(hashlib.sha256(spki).digest())

    def test_the_vector(self):
        with open(os.path.join(HERE, "tls_vectors.json")) as f:
            v = json.load(f)
        key = serialization.load_der_public_key(box.unb64(v["key"]))
        self.assertEqual(door.pin_of(key), v["pin"])

    def test_nobody_else_reads_it(self):
        folder = os.path.dirname(self.paths.tls_key)
        self.assertEqual([os.stat(p).st_mode & 0o777 for p in (folder, self.paths.tls_key, self.paths.tls_cert)],
                         [0o700, 0o600, 0o600])
        # Neither the answers nor a command name it.
        with open(self.paths.tls_key) as f:
            secret = f.read().splitlines()[1]
        self.tick()
        self.assertNotIn(secret, json.dumps([self.units.calls, self.door.offer()]))

    def test_a_file_without_a_key_is_put_aside(self):
        offer = self.door.offer()
        for text in ("", "no key", "-----BEGIN PRIVATE KEY-----\nAAAA\n-----END PRIVATE KEY-----\n",
                     "x" * (door.KEY_MAX + 1)):
            with open(self.paths.tls_key, "w") as f:
                f.write(text)
            new = self.make_door().offer()
            self.assertNotEqual(new, offer)
            self.assertEqual(self.pin_of_certificate(), new["pin"])
            with open(self.paths.tls_key + ".unusable") as f:
                self.assertEqual(f.read(), text)
            offer = new

    # A new key costs every device its sign-in: a disk that does not give it for the moment is no reason.
    def test_a_key_that_cannot_be_read_now_stays(self):
        offer = self.door.offer()
        for what in ("lstat", "open"):
            real = {"lstat": os.lstat, "open": open}[what]

            def fails(path, *args, **kwargs):
                if path == self.paths.tls_key:
                    raise OSError(5, "Input/output error")
                return real(path, *args, **kwargs)
            with mock.patch("os.lstat" if what == "lstat" else "builtins.open", fails):
                self.units.calls.clear()
                self.door = self.make_door()
                self.tick()
                # The mower is known by its pin all the while: "no door" would undo what the owner locked.
                self.assertEqual(self.door.offer(), offer)
                self.assertEqual(self.units.starts(), [])
            self.tick()
            self.assertEqual(self.door.offer(), offer)
            self.assertEqual(len(self.units.starts()), 1)

    def test_a_full_disk_takes_no_door_away(self):
        offer = self.door.offer()
        real = files.write_new

        def full(path, *args, **kwargs):
            if path == self.paths.tls_cert:
                raise OSError(28, "No space left on device")
            return real(path, *args, **kwargs)
        os.unlink(self.paths.tls_cert)
        with mock.patch.object(files, "write_new", full):
            self.units.calls.clear()
            self.door = self.make_door()
            self.tick()
            self.assertEqual(self.door.offer(), offer)
            self.assertEqual(self.units.starts(), [])
        self.tick()
        self.assertEqual(self.pin_of_certificate(), offer["pin"])
        self.assertEqual(len(self.units.starts()), 1)

    # Python and browsers check more than the pin before they show it.
    def test_the_certificate_holds_whatever_the_clock_says(self):
        with open(self.paths.tls_cert, "rb") as f:
            made = x509.load_pem_x509_certificate(f.read())
        self.assertEqual((made.not_valid_before.year, made.not_valid_after.year), (2026, 2126))
        self.assertFalse(made.extensions.get_extension_for_class(x509.BasicConstraints).value.ca)
        ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER).load_cert_chain(self.paths.tls_cert, self.paths.tls_key)


class Program(Base):
    def files(self):
        return sorted(os.listdir(self.paths.door_dir))

    def test_the_copy_stays_without_the_os(self):
        self.assertEqual((self.program(), os.stat(self.door.program).st_mode & 0o777), (b"program a", 0o755))
        offer = self.door.offer()
        self.os("old")
        self.door.prepare()
        self.assertEqual((self.program(), self.door.offer(), self.make_door().offer()), (b"program a", offer, offer))
        self.os("b", b"program b")
        self.door.prepare()
        self.settle()
        self.assertEqual((self.program(), self.door.offer(), self.files()), (b"program b", offer, ["mowbite-door"]))

    def test_no_door_without_a_program(self):
        shutil.rmtree(self.paths.door_dir)
        self.units.calls.clear()
        self.os("old")
        self.door = self.make_door()
        self.assertIsNone(self.door.offer())
        self.tick()
        self.assertEqual(self.units.calls, [])

    def test_what_is_no_program_is_not_taken(self):
        self.os("b")
        place = os.path.join(self.paths.os.current, "door", "mowbite-door")
        os.symlink("/etc/passwd", place)
        self.door.prepare()
        self.settle()
        self.assertEqual(self.program(), b"program a")
        os.unlink(place)
        with open(place, "wb") as f:
            f.truncate(door.PROGRAM_MAX + 1)
        self.door.prepare()
        self.settle()
        self.assertEqual((self.program(), self.door.offer() is None), (b"program a", False))

    # Nobody moves to a door that never opened.
    def test_offered_once_it_has_shown_what_it_can(self):
        shutil.rmtree(self.paths.door_dir)
        self.sees[door.TRIAL_PORT] = door.SHUT
        self.door = self.make_door()
        for _ in range(3):
            self.tick()
            self.assertIsNone(self.door.offer())
        self.sees[door.TRIAL_PORT] = door.OPEN
        self.tick()
        self.assertEqual((self.program(), self.door.offer()["port"]), (b"program a", 8443))
        self.assertNotIn(door.TRIAL_UNIT, self.units.state)

    # In the same unit as later, on 127.0.0.1 only, while the one in use goes on.
    def test_a_trial_changes_nothing_for_the_devices(self):
        self.os("b", b"program b")
        self.door.prepare()
        self.units.calls.clear()
        self.sees[door.TRIAL_PORT] = door.SHUT
        self.tick()
        trial, = self.units.starts(door.TRIAL_UNIT)
        self.assertEqual(trial[-3:], [self.door.new, "-listen=127.0.0.1:9004", "-mqtt=127.0.0.1:9003"])
        self.assertEqual([a for a in trial if a.startswith("--property=")],
                         [a for a in self.given()[0] if a.startswith("--property=")])
        self.assertEqual((self.program(), self.units.starts(), self.units.of("systemctl", "stop", door.UNIT)),
                         (b"program a", [], []))

    def refused(self, stays):
        self.assertEqual((self.program(), self.files()), (stays, ["mowbite-door"]))
        self.assertEqual((self.units.state.get(door.TRIAL_UNIT), self.units.state[door.UNIT]), (None, "active"))
        self.assertIsNotNone(self.door.offer())

    def test_one_that_shows_nothing_is_not_taken(self):
        self.sees[door.TRIAL_PORT] = door.SHUT
        self.os("b", b"broken")
        self.door.prepare()
        self.settle()
        self.refused(b"program a")
        # Not again before the next start of the host; the program of an OS without a door is the good one.
        starts = len(self.units.starts(door.TRIAL_UNIT))
        self.door.prepare()
        self.settle()
        self.assertEqual(len(self.units.starts(door.TRIAL_UNIT)), starts)
        self.os("old")
        self.door.prepare()
        self.settle()
        self.refused(b"program a")
        self.assertEqual(len(self.units.starts()), 1)

    # The broker starts anew or systemd is busy: that says nothing about the program.
    def test_a_trial_waits_for_the_broker(self):
        self.sees[door.TRIAL_PORT] = door.NO_BROKER
        self.os("b", b"program b")
        self.door.prepare()
        self.settle(20)
        self.assertEqual(self.program(), b"program a")
        self.units.fails = True
        self.door.prepare()
        self.settle(20)
        self.units.fails = False
        self.sees[door.TRIAL_PORT] = door.OPEN
        self.settle()
        self.assertEqual(self.program(), b"program b")

    # It passed the trial and does not answer on the port of the door: the one before comes back, also over a new start
    # of the host and with an OS that has no door.
    def test_back_to_the_one_before(self):
        for new_start, rolled_back in ((False, False), (True, False), (False, True)):
            self.sees = {door.PORT: door.SHUT, door.TRIAL_PORT: door.OPEN}
            self.os("b", b"broken" + bytes([new_start, rolled_back]))
            self.door.prepare()
            for _ in range(3):
                self.tick()
            self.assertEqual(self.files(), ["mowbite-door", "mowbite-door.before"])
            self.assertNotEqual(self.program(), b"program a")
            self.assertIsNotNone(self.door.offer())
            if rolled_back:
                self.os("old")
                self.door.prepare()
            if new_start:
                # The minute begins anew.
                self.door = self.make_door()
                self.tick()
            self.tick(door.SILENT_S - 3 * door.TICK_S)
            self.assertNotEqual(self.program(), b"program a")
            self.tick(4 * door.TICK_S)
            self.tick()
            self.refused(b"program a")
            self.sees[door.PORT] = door.OPEN
            self.settle()
            self.refused(b"program a")

    # The one before that was seen open is kept, not one that never was.
    def test_two_new_ones_in_a_row(self):
        self.sees[door.PORT] = door.SHUT
        for text in (b"broken 1", b"broken 2"):
            self.os("b", text)
            self.door.prepare()
            for _ in range(3):
                self.tick()
            self.assertEqual(self.program(), text)
        self.tick(door.SILENT_S)
        self.refused(b"program a")

    def test_one_that_hangs_later_starts_again(self):
        starts = len(self.units.starts())
        self.sees[door.PORT] = door.SHUT
        for _ in range(5):
            self.tick()
        self.assertEqual(len(self.units.starts()), starts)
        self.tick()
        self.tick()
        self.assertEqual((len(self.units.starts()), self.program()), (starts + 1, b"program a"))
        self.assertIsNotNone(self.door.offer())

    # The main loop does not wait for one that takes the connection and says nothing.
    def test_the_main_loop_goes_on(self):
        go = threading.Event()
        self.door._look = lambda *args: go.wait(20) and door.OPEN
        self.now += door.TICK_S
        begun = time.monotonic()
        self.door.tick()
        self.assertLess(time.monotonic() - begun, 2)
        go.set()

    # The host of an older version would refuse a bundle of the host with machine code: the door comes with the OS.
    def test_the_bundle_of_the_os_brings_it(self):
        with open(os.path.join(HERE, "..", "..", "platform", "tron", "bundle", "make-bundle.sh")) as f:
            made = f.read()
        self.assertIn('docker cp -q "$container:/opt/door" "$work/$revision/door"\n', made)
        self.assertIn('test -x "$work/$revision/door/mowbite-door"', made)


class Unit(Base):
    def test_it_has_no_rights_and_ends_with_the_service(self):
        self.tick()
        argv, given = self.given()
        self.assertEqual(given["BindsTo"], ["mowbite-host.service"])
        self.assertEqual(given["DynamicUser"], ["yes"])
        self.assertEqual(given["CapabilityBoundingSet"], [""])
        self.assertEqual(given["MemoryMax"], [door.MEMORY])
        self.assertEqual(given["LoadCredential"], ["cert:" + self.paths.tls_cert, "key:" + self.paths.tls_key])
        self.assertEqual(argv[argv.index(self.door.program):],
                         [self.door.program, "-listen=:8443", "-mqtt=127.0.0.1:9003"])

    @unittest.skipUnless(shutil.which("systemd-analyze"), "systemd-analyze is not installed")
    def test_systemd_knows_all_of_it(self):
        self.tick()
        shutil.copy("/bin/true", self.door.program)
        argv, given = self.given()
        unit = os.path.join(self.root, "door-check.service")
        of_unit = ("Description", "BindsTo", "After", "StartLimitIntervalSec")
        with open(unit, "w") as f:
            f.write("[Unit]\n" + "".join(f"{n}={v}\n" for n in of_unit for v in given[n] if n != "BindsTo"))
            f.write("[Service]\n" + "".join(f"{n}={v}\n" for n in given if n not in of_unit for v in given[n]))
            f.write("ExecStart=" + " ".join(argv[argv.index(self.door.program):]) + "\n")
        done = subprocess.run(["systemd-analyze", "verify", "--man=no", unit], capture_output=True, text=True,
                              timeout=60)
        self.assertEqual([line for line in done.stderr.splitlines() if "door-check" in line], [])

    def test_started_once_and_again_when_it_is_gone(self):
        self.settle()
        self.assertEqual(len(self.units.starts()), 1)
        # One that ended by itself is started by systemd.
        self.units.state[door.UNIT] = "activating"
        self.tick()
        self.assertEqual(len(self.units.starts()), 1)
        del self.units.state[door.UNIT]
        self.tick(1)
        self.assertEqual(len(self.units.starts()), 1)
        self.tick()
        self.assertEqual(len(self.units.starts()), 2)
        # Down for the moment it is still offered: nobody goes back to an open connection for it.
        del self.units.state[door.UNIT]
        self.units.fails = True
        self.tick()
        self.assertIsNotNone(self.door.offer())
        self.units.fails = False
        self.tick()
        self.assertIn(door.UNIT, self.units.state)

    def test_a_new_program_starts_it_anew(self):
        self.os("b", b"program b")
        self.door.prepare()
        self.settle()
        self.assertEqual(len(self.units.starts()), 2)
        self.door.prepare()
        self.settle()
        self.assertEqual(len(self.units.starts()), 2)

    # One of a service that ended without it may run an earlier program or key.
    def test_one_left_over_starts_anew(self):
        self.units.calls.clear()
        self.door = self.make_door()
        self.tick()
        self.assertEqual([c[:3] for c in self.units.calls],
                         [["systemctl", "stop", door.UNIT], ["systemd-run", "--quiet", "--collect"]])

    # At home only: the tunnel has encryption and a listener of its own.
    def test_not_from_away(self):
        self.assertNotIn(door.PORT, remote.TCP)
        self.assertNotIn(door.BROKER_PORT, remote.TCP)
        self.assertNotIn(door.TRIAL_PORT, remote.TCP)

    # The address of a picture behind the door comes from the camera node.
    def test_the_camera_names_the_same_port(self):
        with open(os.path.join(HERE, "..", "..", "src", "mowbite_camera", "include", "mowbite_camera",
                               "camera_service.h")) as f:
            self.assertEqual(re.search(r"constexpr uint16_t kDoorPort = (\d+);", f.read()).group(1), str(door.PORT))


@unittest.skipUnless(PROGRAM and shutil.which("mosquitto"), "no MOWBITE_DOOR or mosquitto")
class Through(test_auth.EndToEnd):
    """A device through the built program and a real broker."""

    test_a_device_that_reads_along_gets_nothing = test_open_is_as_without_a_login = None
    USER, OLD, NEW = "d-abcdefghij", "old key", "new key"

    def setUp(self):
        super().setUp()
        folder = os.path.join(self.root, "os")
        os.makedirs(os.path.join(folder, "door"))
        os.makedirs(os.path.dirname(self.paths.os.current), exist_ok=True)
        shutil.copy(PROGRAM, os.path.join(folder, "door", "mowbite-door"))
        os.symlink(folder, self.paths.os.current)
        self.auth.door.prepare()
        os.replace(self.auth.door.new, self.auth.door.program)
        credentials = os.path.join(self.root, "credentials")
        os.mkdir(credentials)
        shutil.copy(self.paths.tls_cert, os.path.join(credentials, "cert"))
        shutil.copy(self.paths.tls_key, os.path.join(credentials, "key"))
        self.credentials = credentials
        self.port, self.program = self.run_door(self.auth.door.program)
        self.assertTrue(self.wait(self.pin))
        self.auth.login.state = "set"
        self.auth.login._accounts.append({"id": self.USER[2:], "kind": "device", "name": "P", "created": 0,
                                          "key_hash": test_auth.key_line(self.OLD.encode())})
        self.auth._apply(self.auth.login.accounts())

    def run_door(self, *argv, broker=None):
        port = support.free_port()
        program = subprocess.Popen([*argv, f"-listen=127.0.0.1:{port}", f"-mqtt=127.0.0.1:{broker or self.tls}"],
                                   env={"CREDENTIALS_DIRECTORY": self.credentials}, stderr=subprocess.DEVNULL)
        self.addCleanup(support.end, program)
        return port, program

    # What the trial of a program and the watch over the door go by.
    def test_look(self):
        pin = self.auth.door.offer()["pin"]

        def seen(port, through=True, pin=pin, broker=self.tls):
            return door.look(port, pin, through, broker=broker, timeout=1.5)
        self.assertEqual((seen(self.port), seen(self.port, False)), (door.OPEN, door.OPEN))
        self.assertEqual(seen(self.port, pin="x" * 43), door.SHUT)
        # No broker there, and one there that the program does not reach.
        nobody = support.free_port()
        lost, _ = self.run_door(self.auth.door.program, broker=nobody)
        self.assertTrue(self.wait(lambda: seen(lost, False) == door.OPEN))
        self.assertEqual((seen(lost, broker=nobody), seen(lost)), (door.NO_BROKER, door.SHUT))
        # Ends at once, takes connections and says nothing, speaks without TLS, opens with another key.
        listens = ("import socket,sys,time; s = socket.create_server((sys.argv[1][8:].split(':')[0], "
                   "int(sys.argv[1].split(':')[1]))); ")
        for code in ("", listens + "time.sleep(60)",
                     listens + "[c.sendall(b'HTTP/1.1 101 x\\r\\n\\r\\n') for c, _ in iter(s.accept, None)]"):
            port, _ = self.run_door(sys.executable, "-c", code)
            time.sleep(0.3)
            self.assertEqual((seen(port), seen(port, False)), (door.SHUT, door.SHUT), code)

    # What the device compares with the pin the login vouches for.
    def pin(self):
        context = ssl.create_default_context()
        context.check_hostname, context.verify_mode = False, ssl.CERT_NONE
        try:
            with socket.create_connection(("127.0.0.1", self.port), 2) as raw, context.wrap_socket(raw) as c:
                made = x509.load_der_x509_certificate(c.getpeercert(True))
        except OSError:
            return None
        return door.pin_of(made.public_key())

    def device(self, key, client_id="own"):
        got, state = [], {"rc": None, "gone": False}
        c = self.mqtt.Client(client_id=client_id, protocol=self.mqtt.MQTTv311, transport="websockets")
        c.ws_set_options(path="/mqtt")
        c.tls_set_context(ssl._create_unverified_context())
        if key is not None:
            c.username_pw_set(self.USER, key)
        c.on_connect = lambda cl, u, f, rc: (state.update(rc=rc), cl.subscribe(auth.RESPONSE + client_id, 1))
        c.on_disconnect = lambda cl, u, rc: state.update(gone=True)
        c.on_message = lambda cl, u, m: got.append((m.topic, m.payload))
        c.reconnect_delay_set(30, 30)
        c.connect("127.0.0.1", self.port)
        c.loop_start()
        self.clients.append(c)
        self.assertTrue(self.wait(lambda: state["rc"] is not None))
        time.sleep(0.3)
        return c, got, state

    def test_the_way_of_a_device(self):
        self.assertEqual(self.pin(), self.auth.login.status()["tls"]["pin"])
        c, got, state = self.device(self.OLD)
        self.assertEqual(state["rc"], 0)
        session = auth.TLS_SESSION + self.USER
        self.assertEqual(self.call(c, got, "own", "auth.link", {"kind": "pinned"}, session)["result"].keys(), {"now"})
        line = test_auth.key_line(self.NEW.encode())
        self.assertIn("result", self.call(c, got, "own", "auth.rekey", {"key_hash": line}, session))
        self.assertTrue(self.wait(lambda: state["gone"]))
        self.assertNotEqual(self.device(self.OLD)[2]["rc"], 0)
        c, got, state = self.device(self.NEW)
        self.assertEqual(state["rc"], 0)
        # The answer was lost: the same once more.
        self.assertIn("result", self.call(c, got, "own", "auth.rekey", {"key_hash": line}, session))
        time.sleep(0.5)
        self.assertFalse(state["gone"])
        devices = self.call(c, got, "own", "auth.devices", {}, session)["result"]["devices"]
        self.assertEqual([(d["name"], d["link"], d["self"]) for d in devices], [("P", "pinned", True)])

    # Without an account a device signs in, and STOP goes, as on 9001.
    def test_the_anteroom(self):
        bridge, bridge_got, _ = self.bridge()
        c, got, state = self.device(None)
        self.assertEqual(state["rc"], 0)
        nonce = box.b64(os.urandom(32))
        answer = self.call(c, got, "own", "auth.mower_proof", {"user": self.USER, "nonce": nonce}, auth.TLS_REQUEST)
        self.assertEqual(answer["result"]["tls"], self.auth.door.offer())
        for topic in ("mowbite/stop", "rpc/request"):
            self.publish(c, topic, "from outside")
        self.assertEqual([t for t, p in bridge_got if p == b"from outside"], ["mowbite/stop"])

    # STOP never hangs on the door: it is down, accounts come in over it only, and the open listener still takes it.
    def test_stop_without_the_door(self):
        self.auth.login._account(self.USER)["link"] = "pinned"
        self.auth.login._tls_only = True
        self.auth._apply(self.auth.login.accounts())
        support.end(self.program)
        self.assertEqual(self.auth.login.status()["tls_only"], True)
        self.assertIsNotNone(self.auth.login.status()["tls"])
        bridge, bridge_got, _ = self.bridge()
        self.assertNotEqual(self.connect(self.outer, self.USER, self.OLD)[2]["rc"], 0)
        c, _, state = self.connect(self.outer)
        self.assertEqual(state["rc"], 0)
        self.publish(c, "mowbite/stop", "from outside")
        self.assertEqual([t for t, p in bridge_got if p == b"from outside"], ["mowbite/stop"])


@unittest.skipUnless(os.environ.get("MOWBITE_SYSTEMD") and os.geteuid() == 0, "only as root with MOWBITE_SYSTEMD=1")
class Systemd(unittest.TestCase):
    """The units under the systemd of a throwaway machine, on the ports of the mower."""

    BROKEN = {
        "ends at once": "#!/bin/sh\nexit 1\n",
        "says nothing": "#!/usr/bin/python3 -I\nimport socket, sys, time\n"
                        "host, _, port = sys.argv[1][8:].rpartition(':')\n"
                        "s = socket.create_server((host, int(port)))\ntime.sleep(1000)\n",
    }

    def setUp(self):
        for name, value in (("TRIAL_S", 6.0), ("SILENT_S", 10.0), ("TICK_S", 1.0), ("SOON_S", 0.5), ("LOOK_S", 2.0)):
            patched = mock.patch.object(door, name, value)
            patched.start()
            self.addCleanup(patched.stop)
        self.root = tempfile.mkdtemp(prefix="mowbite-door-", dir="/var/lib")
        self.addCleanup(shutil.rmtree, self.root)
        os.chmod(self.root, 0o755)
        self.paths = paths.Paths(self.root)
        self.real = os.path.join(self.root, "real")
        shutil.copy(PROGRAM, self.real)
        with open(os.path.join(self.root, "broker.conf"), "w") as f:
            f.write(f"listener {door.BROKER_PORT} 127.0.0.1\nprotocol websockets\nallow_anonymous true\n")
        broker = subprocess.Popen(["mosquitto", "-c", f.name], stderr=subprocess.DEVNULL)
        self.addCleanup(support.end, broker)
        self.addCleanup(self.systemctl, "stop", door.UNIT, door.TRIAL_UNIT, "mowbite-host.service")
        subprocess.run(["systemd-run", "--quiet", "--collect", "--unit=mowbite-host.service", "sleep", "1000"],
                       check=True)

    @staticmethod
    def systemctl(*argv):
        return subprocess.run(["systemctl", *argv], capture_output=True, text=True).stdout.strip()

    # An OS with this program, taken by a host that starts now or by the one that runs.
    def os(self, version, text, made=None):
        folder = os.path.join(self.root, "versions", version, "door")
        os.makedirs(folder)
        os.makedirs(os.path.dirname(self.paths.os.current), exist_ok=True)
        with open(os.path.join(folder, "mowbite-door"), "wb") as f:
            f.write(text)
        if os.path.islink(self.paths.os.current):
            os.unlink(self.paths.os.current)
        os.symlink(os.path.dirname(folder), self.paths.os.current)
        made = made or door.Door(self.paths)
        made.prepare()
        return made

    # Ticks until what() holds; the door has to be open all the while when always is set.
    def until(self, made, what, always=False, limit=40):
        end = time.monotonic() + limit
        while not what():
            self.assertLess(time.monotonic(), end, made._said)
            made.tick()
            if always:
                self.assertEqual(self.seen(made), door.OPEN)
            time.sleep(0.2)

    @staticmethod
    def seen(made):
        return door.look(door.PORT, made._pin, True)

    def test_the_way_of_a_program(self):
        with open(PROGRAM, "rb") as f:
            good = f.read()
        made = self.os("good", good)
        self.assertIsNone(made.offer())
        self.until(made, lambda: made.offer() and self.seen(made) == door.OPEN)
        # Without rights, and the key only from the unit.
        pid = self.systemctl("show", "-p", "MainPID", "--value", door.UNIT)
        with open(f"/proc/{pid}/status") as f:
            status = dict(line.split(":", 1) for line in f.read().splitlines())
        self.assertNotIn("0", status["Uid"].split())
        self.assertEqual({status[n].strip() for n in ("CapEff", "CapPrm", "CapBnd")}, {"0" * 16})
        self.assertEqual(status["NoNewPrivs"].strip(), "1")
        self.assertNotEqual(self.systemctl("is-active", door.TRIAL_UNIT), "active")
        for version, text in self.BROKEN.items():
            with self.subTest(version):
                self.os(version, text.encode(), made)
                self.until(made, lambda: not os.path.exists(made.new), always=True)
                with open(made.program, "rb") as f:
                    self.assertEqual(f.read(), good)
        # Open in the trial, silent on the port of the door.
        half = f'#!/bin/sh\ncase "$1" in *:9004) exec {self.real} "$@";; esac\nexec sleep 1000\n'
        self.os("half", half.encode(), made)
        self.until(made, lambda: os.path.exists(made.before))
        self.until(made, lambda: not os.path.exists(made.before) and self.seen(made) == door.OPEN)
        with open(made.program, "rb") as f:
            self.assertEqual(f.read(), good)
        # systemd starts it again by itself, and ends it with the host.
        self.systemctl("kill", "-s", "KILL", door.UNIT)
        end = time.monotonic() + 10
        while self.seen(made) != door.OPEN:
            self.assertLess(time.monotonic(), end)
            time.sleep(0.2)
        self.systemctl("stop", "mowbite-host.service")
        self.assertEqual(self.seen(made), door.SHUT)


if __name__ == "__main__":
    unittest.main()
