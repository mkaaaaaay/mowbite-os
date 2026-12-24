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
import time
import unittest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "boot"))
sys.path.insert(0, HERE)
from cryptography import x509  # noqa: E402
from cryptography.hazmat.primitives import serialization  # noqa: E402
from mowbite_host import auth, box, door, login, remote  # noqa: E402
import support  # noqa: E402
import test_auth  # noqa: E402

PROGRAM = os.environ.get("MOWBITE_DOOR", "")


class Units:
    """systemd as the host sees it."""

    def __init__(self):
        self.calls, self.runs, self.fails = [], False, False

    def __call__(self, argv, timeout=30, input=None):  # noqa: A002 - as command.run
        self.calls.append(argv)
        if argv[0] == "systemd-run":
            self.runs = not self.fails
            return (1, "", "no") if self.fails else (0, "", "")
        if argv[:2] == ["systemctl", "is-active"]:
            return (0 if self.runs else 3), "", ""
        if argv[:2] == ["systemctl", "stop"]:
            self.runs = False
        return 0, "", ""

    def of(self, *what):
        return [argv for argv in self.calls if tuple(argv[:len(what)]) == what]


class Base(test_auth.Base):
    def setUp(self):
        super().setUp()
        self.units, self.now = Units(), 1000.0
        self.os("a", b"program a")
        self.door = self.make_door()

    def make_door(self):
        made = door.Door(self.paths, self.units, clock=lambda: self.now)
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

    def program(self):
        with open(self.door.program, "rb") as f:
            return f.read()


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

    def test_a_key_that_cannot_be_read_is_replaced(self):
        offer = self.door.offer()
        for text in ("", "no key", "-----BEGIN PRIVATE KEY-----\nAAAA\n-----END PRIVATE KEY-----\n"):
            with open(self.paths.tls_key, "w") as f:
                f.write(text)
            new = self.make_door().offer()
            self.assertNotEqual(new, offer)
            self.assertEqual(self.pin_of_certificate(), new["pin"])
            offer = new

    # Python and browsers check more than the pin before they show it.
    def test_the_certificate_holds_whatever_the_clock_says(self):
        with open(self.paths.tls_cert, "rb") as f:
            made = x509.load_pem_x509_certificate(f.read())
        self.assertEqual((made.not_valid_before.year, made.not_valid_after.year), (2026, 2126))
        self.assertFalse(made.extensions.get_extension_for_class(x509.BasicConstraints).value.ca)
        ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER).load_cert_chain(self.paths.tls_cert, self.paths.tls_key)


class Program(Base):
    def test_the_copy_stays_without_the_os(self):
        self.assertEqual((self.program(), os.stat(self.door.program).st_mode & 0o777), (b"program a", 0o755))
        offer = self.door.offer()
        self.os("old")
        self.door.prepare()
        self.assertEqual((self.program(), self.door.offer(), self.make_door().offer()), (b"program a", offer, offer))
        self.os("b", b"program b")
        self.door.prepare()
        self.assertEqual((self.program(), self.door.offer()), (b"program b", offer))

    def test_no_door_without_a_program(self):
        shutil.rmtree(self.paths.door_dir)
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
        self.assertEqual(self.program(), b"program a")
        os.unlink(place)
        with open(place, "wb") as f:
            f.truncate(door.PROGRAM_MAX + 1)
        self.door.prepare()
        self.assertEqual((self.program(), self.door.offer() is None), (b"program a", False))

    # The host of an older version would refuse a bundle of the host with machine code: the door comes with the OS.
    def test_the_bundle_of_the_os_brings_it(self):
        with open(os.path.join(HERE, "..", "..", "platform", "tron", "bundle", "make-bundle.sh")) as f:
            made = f.read()
        self.assertIn('docker cp -q "$container:/opt/door" "$work/$revision/door"\n', made)
        self.assertIn('test -x "$work/$revision/door/mowbite-door"', made)


class Unit(Base):
    def given(self):
        argv = self.units.of("systemd-run")[-1]
        given = {}
        for name, _, value in (a[len("--property="):].partition("=") for a in argv if a.startswith("--property=")):
            given.setdefault(name, []).append(value)
        return argv, given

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
        for _ in range(3):
            self.tick()
        self.assertEqual(len(self.units.of("systemd-run")), 1)
        self.units.runs = False
        self.tick(1)
        self.assertEqual(len(self.units.of("systemd-run")), 1)
        self.tick()
        self.assertEqual(len(self.units.of("systemd-run")), 2)
        # Down for the moment it is still offered: nobody goes back to an open connection for it.
        self.units.runs, self.units.fails = False, True
        self.tick()
        self.assertIsNotNone(self.door.offer())
        self.units.fails = False
        self.tick()
        self.assertTrue(self.units.runs)

    def test_a_new_program_or_key_starts_it_anew(self):
        self.tick()
        self.os("b", b"program b")
        self.door.prepare()
        self.tick()
        self.assertEqual((len(self.units.of("systemctl", "stop")), len(self.units.of("systemd-run"))), (1, 2))
        self.door.prepare()
        self.tick()
        self.assertEqual(len(self.units.of("systemd-run")), 2)
        os.unlink(self.paths.tls_key)
        self.door.prepare()
        self.tick()
        self.assertEqual((len(self.units.of("systemctl", "stop")), len(self.units.of("systemd-run"))), (2, 3))

    # One of a service that ended without it may run an earlier program.
    def test_one_left_over_starts_anew(self):
        self.units.runs = True
        self.tick()
        self.assertEqual([c[:2] for c in self.units.calls],
                         [["systemctl", "is-active"], ["systemctl", "stop"], ["systemd-run", "--quiet"]])

    # At home only: the tunnel has encryption and a listener of its own.
    def test_not_from_away(self):
        self.assertNotIn(door.PORT, remote.TCP)
        self.assertNotIn(door.BROKER_PORT, remote.TCP)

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
        credentials = os.path.join(self.root, "credentials")
        os.mkdir(credentials)
        shutil.copy(self.paths.tls_cert, os.path.join(credentials, "cert"))
        shutil.copy(self.paths.tls_key, os.path.join(credentials, "key"))
        self.port = support.free_port()
        self.program = subprocess.Popen([self.auth.door.program, f"-listen=127.0.0.1:{self.port}",
                                         f"-mqtt=127.0.0.1:{self.tls}"], env={"CREDENTIALS_DIRECTORY": credentials},
                                        stderr=subprocess.DEVNULL)
        self.addCleanup(support.end, self.program)
        self.assertTrue(self.wait(self.pin))
        self.auth.login.state = "set"
        self.auth.login._accounts.append({"id": self.USER[2:], "kind": "device", "name": "P", "created": 0,
                                          "key_hash": test_auth.key_line(self.OLD.encode())})
        self.auth._apply(self.auth.login.accounts())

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


if __name__ == "__main__":
    unittest.main()
