"""The encrypted door of the mower: TLS on port 8443 for the app and Home Assistant, passed on by path to the broker,
the pictures and the app on 127.0.0.1. Its program is host/door, a unit of its own without rights, started by this
service and bound to it (BindsTo).

The program comes with the bundle of the OS. The host runs a copy of its own, so that an OS from before the door leaves
the mower with it: devices that came over TLS once never go back to an open connection by themselves. For the same
reason a new program has to show first, on another port of 127.0.0.1 and in the same unit, that it opens with the key of
the mower and reaches the broker, and the one before stays until the new one has answered on the port of the door. A
mower whose first program shows nothing has no door.

The key of the mower lies beside the list of the login, readable by root only; the unit gets it as a credential. Clients
know the mower by pin, the hash of its public key, never by the certificate. It is made once and stays.
"""
import datetime
import hashlib
import os
import socket
import ssl
import stat
import threading
import time

from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.x509.oid import ExtendedKeyUsageOID, NameOID

from mowbite_host import box, command, files

PORT = 8443
# The listener of the broker behind it, on 127.0.0.1 only.
BROKER_PORT = 9003
UNIT = "mowbite-door.service"
PROGRAM = "mowbite-door"
# A new program shows what it can here, on 127.0.0.1 only.
TRIAL_PORT = 9004
TRIAL_UNIT = "mowbite-door-trial.service"
TRIAL_S = 30.0
# A door that does not answer for this long starts again, a new one goes for the one before.
SILENT_S = 60.0
LOOK_S = 5.0
# <os>/door/mowbite-door in the bundle of the OS.
FOLDER = "door"
PROGRAM_MAX = 32 * 1024 * 1024
KEY_MAX = 16 * 1024
# What the unit takes at most.
MEMORY = "128M"
TICK_S = 10.0
# While a new program shows what it can.
SOON_S = 2.0
NAME = "MowBite"
# Fixed, so the certificate holds on a mower whose clock is wrong.
BEGIN, END = datetime.datetime(2026, 1, 1), datetime.datetime(2126, 1, 1)


def certificate(key):
    """The self-signed certificate of key, PEM."""
    name = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, NAME)])
    made = (x509.CertificateBuilder().subject_name(name).issuer_name(name).public_key(key.public_key())
            .serial_number(x509.random_serial_number()).not_valid_before(BEGIN).not_valid_after(END)
            .add_extension(x509.BasicConstraints(ca=False, path_length=None), critical=True)
            .add_extension(x509.SubjectAlternativeName([x509.DNSName("mowbite.local")]), critical=False)
            .add_extension(x509.ExtendedKeyUsage([ExtendedKeyUsageOID.SERVER_AUTH]), critical=False)
            .sign(key, hashes.SHA256()))
    return made.public_bytes(serialization.Encoding.PEM).decode()


def pin_of(public_key):
    """b64 of SHA-256 over the public key (SPKI, DER)."""
    return box.b64(hashlib.sha256(public_key.public_bytes(
        serialization.Encoding.DER, serialization.PublicFormat.SubjectPublicKeyInfo)).digest())


# What look() saw: the door open with the key of the mower (and the broker behind it), the door with no broker to pass
# on to, or no door.
OPEN, NO_BROKER, SHUT = "open", "no broker", "shut"
UPGRADE = ("Connection: Upgrade\r\nUpgrade: websocket\r\nSec-WebSocket-Version: 13\r\nSec-WebSocket-Protocol: mqtt\r\n"
           "Sec-WebSocket-Key: bW93Yml0ZS1ob3N0LWxvb2s=\r\n")


def look(port, pin, through, broker=BROKER_PORT, timeout=LOOK_S):
    """What a device finds on port of 127.0.0.1; through: up to the broker, else the door alone (426 on /mqtt)."""
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
    context.check_hostname, context.verify_mode = False, ssl.CERT_NONE
    until = time.monotonic() + timeout
    try:
        with socket.create_connection(("127.0.0.1", port), timeout) as raw, context.wrap_socket(raw) as c:
            if pin_of(x509.load_der_x509_certificate(c.getpeercert(True)).public_key()) != pin:
                return SHUT
            c.sendall(f"GET /mqtt HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\n{UPGRADE if through else ''}\r\n".encode())
            head = b""
            while b"\r\n" not in head and len(head) < 1024:
                c.settimeout(max(0.01, until - time.monotonic()))
                part = c.recv(1024)
                if not part:
                    return SHUT
                head += part
    except (OSError, ValueError):
        return SHUT
    if head.startswith(b"HTTP/1.1 101 " if through else b"HTTP/1.1 426 "):
        return OPEN
    if through:
        try:
            socket.create_connection(("127.0.0.1", broker), timeout).close()
        except OSError:
            return NO_BROKER
    return SHUT


class Door:
    """paths: Paths; run: command.run; clock and look: tests give their own.

    Files of door_dir: PROGRAM in use; .new, the one of the OS until it has shown what it can on TRIAL_PORT; .before,
    the one in use before until the new one was seen open on PORT."""

    def __init__(self, paths, run=command.run, clock=time.monotonic, look=look):
        self.paths, self.run, self._clock, self._look = paths, run, clock, look
        self.program = os.path.join(paths.door_dir, PROGRAM)
        self.new, self.before = self.program + ".new", self.program + ".before"
        self._pin = None
        # Whether key and certificate lie there as the unit needs them.
        self._keyed = False
        # Whether the unit runs the program that lies there now, and when it was last seen open.
        self._runs = False
        self._seen_open = None
        self._trial_since = None
        # Hash of the program that showed nothing: not again before the next start of the host.
        self._refused = None
        self._sights = {}
        self._ticked = None
        self._said = None

    def _say(self, text):
        if text != self._said:
            self._said = text
            print(f"door: {text}", flush=True)

    def prepare(self):
        """The program of the OS installed now and the key of the mower; again after each switch of the OS."""
        try:
            self._take_program()
        except OSError as error:
            self._say(f"the program of the OS is not taken: {error}")
        self._ready()

    def _ready(self):
        """Whether there is a program and the key of the mower with its certificate. What the disk does not give or take
        is tried again; until then the mower keeps the pin it is known by, or its devices would take it for one that has
        no door any more."""
        if not self._keyed and (self._there(self.program) or self._there(self.new)):
            try:
                key = self._key()
                self._pin = pin_of(key.public_key())
                self._certify(key)
                self._keyed = True
            except Exception as error:  # noqa: BLE001 - without a door the mower is reached as before
                self._say(f"no key: {type(error).__name__}: {error}")
                self._pin = self._pin or self._certified()
        return self._keyed

    @staticmethod
    def _there(program):
        return os.access(program, os.X_OK)

    def offer(self):
        """The field tls: {"port", "pin"}, None on a mower without a door that ever opened. One that is down for the
        moment is still offered, so nobody takes the mower for one that never had it."""
        return {"port": PORT, "pin": self._pin} if self._pin and self._there(self.program) else None

    def _take_program(self):
        """Lays the program of the OS down as the new one, unless it is the one in use or showed nothing."""
        self._end_trial()
        program = self._read(os.path.join(os.path.realpath(self.paths.os.current), FOLDER, PROGRAM))
        if program is None or hashlib.sha256(program).digest() == self._refused or program == self._read(self.program):
            files.remove(self.new)
            return
        os.makedirs(self.paths.door_dir, mode=0o755, exist_ok=True)
        os.chmod(self.paths.door_dir, 0o755)
        self._write(self.new, program)

    @staticmethod
    def _write(path, program):
        files.write_new(path, program, mode=0o755)
        os.chmod(path, 0o755)

    @staticmethod
    def _read(path):
        if not files.regular(path):
            return None
        with open(path, "rb") as f:
            data = f.read(PROGRAM_MAX + 1)
        if len(data) > PROGRAM_MAX:
            raise OSError(f"{path} is too big")
        return data

    def _key(self):
        """The key on the disk. A new one is made only where there is none or the file holds none: every device has to
        sign in again after it. A disk that does not give it raises OSError."""
        key = self._read_key()
        if key is None:
            key = ec.generate_private_key(ec.SECP256R1())
            folder = os.path.dirname(self.paths.tls_key)
            os.makedirs(folder, mode=0o700, exist_ok=True)
            os.chmod(folder, 0o700)
            files.write_new(self.paths.tls_key, key.private_bytes(
                serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8,
                serialization.NoEncryption()).decode(), mode=0o600)
        return key

    def _certify(self, key):
        if self._certified() != pin_of(key.public_key()):
            files.write_new(self.paths.tls_cert, certificate(key), mode=0o600)

    def _read_key(self):
        path = self.paths.tls_key
        try:
            there = os.lstat(path)
        except FileNotFoundError:
            return None
        key = None
        if stat.S_ISREG(there.st_mode):
            with open(path, "rb") as f:
                text = f.read(KEY_MAX + 1)
            try:
                key = serialization.load_pem_private_key(text, password=None) if len(text) <= KEY_MAX else None
            except (ValueError, TypeError):
                key = None
        if isinstance(key, ec.EllipticCurvePrivateKey):
            return key
        os.replace(path, path + ".unusable")
        self._say("the file of the key holds none, a new one is made: every device has to sign in again")
        return None

    def _certified(self):
        """The pin of the certificate on the disk, None without a good one."""
        try:
            there = x509.load_pem_x509_certificate((files.read_text(self.paths.tls_cert) or "").encode())
            return pin_of(there.public_key())
        except (OSError, ValueError):
            return None

    def tick(self):
        """From the main loop while the broker has the listener: the unit runs with the program and key of now, and a
        new program shows what it can."""
        now = self._clock()
        every = SOON_S if self._there(self.new) or self._there(self.before) else TICK_S
        if self._ticked is not None and now - self._ticked < every:
            return
        self._ticked = now
        if not self._ready():
            return
        try:
            if self._there(self.new):
                self._try_new(now)
            if self._there(self.program):
                self._keep_open(now)
        except Exception as error:  # noqa: BLE001 - the main loop goes on whatever the door does
            self._say(f"{type(error).__name__}: {error}")

    def _try_new(self, now):
        if self._trial_since is None:
            # A unit systemd does not take says nothing about the program either.
            if self._start(TRIAL_UNIT, self.new, f"127.0.0.1:{TRIAL_PORT}"):
                self._trial_since = now
            return
        seen = self._see(TRIAL_PORT, True)
        if seen == NO_BROKER:
            self._trial_since = now
        if seen != OPEN and now - self._trial_since < TRIAL_S:
            return
        self._end_trial()
        if seen == OPEN:
            if self._there(self.program) and not self._there(self.before):
                self._write(self.before, self._read(self.program))
            os.replace(self.new, self.program)
            files.sync_dir(self.paths.door_dir)
            self._runs, self._seen_open = False, None
            return
        self._refuse(self.new)
        files.remove(self.new)
        self._say("the program of the OS does not open, " +
                  ("the one before stays" if self._there(self.program) else "the mower has no encrypted door"))

    def _refuse(self, program):
        self._refused = hashlib.sha256(self._read(program) or b"").digest()

    def _end_trial(self):
        if self._trial_since is not None:
            self._call(["systemctl", "stop", TRIAL_UNIT], timeout=30)
        self._trial_since = None

    def _keep_open(self, now):
        if self._seen_open is None:
            self._seen_open = now
        on_trial = self._there(self.before)
        # One that ends is started by systemd; one that is gone is not.
        if not self._runs or self._call(["systemctl", "is-active", UNIT])[1] in ("inactive", "failed", "unknown"):
            # stop first: an earlier program, or one of a host that ended without its unit.
            self._runs, seen = self._start(UNIT, self.program, f":{PORT}"), None
        else:
            seen = self._see(PORT, on_trial)
        if seen in (OPEN, NO_BROKER):
            self._seen_open = now
            self._say("open")
            if seen == OPEN and on_trial:
                files.remove(self.before)
        elif now - self._seen_open >= SILENT_S:
            self._runs, self._seen_open = False, None
            if on_trial:
                self._refuse(self.program)
                os.replace(self.before, self.program)
                files.sync_dir(self.paths.door_dir)
                self._say("the new program does not answer, the one before is back")
            else:
                self._say("does not answer, it starts again")

    def _see(self, port, through):
        """What look() saw on port, None while it still looks: it may take LOOK_S, the main loop does not wait."""
        if port not in self._sights:
            got = []
            thread = threading.Thread(target=lambda: got.append(self._look(port, self._pin, through)), daemon=True)
            thread.start()
            self._sights[port] = thread, got
        thread, got = self._sights[port]
        thread.join(0.2)
        if thread.is_alive():
            return None
        del self._sights[port]
        return got[0] if got else None

    def _start(self, unit, program, listen):
        """unit anew with program; whether systemd took it."""
        self._sights.pop(PORT if unit == UNIT else TRIAL_PORT, None)
        self._call(["systemctl", "stop", unit], timeout=30)
        code, _, err = self._call(self._unit_argv(unit, program, listen))
        if code:
            self._say(f"{unit} does not start: {err or code}")
        return code == 0

    def _call(self, argv, timeout=15):
        try:
            code, out, err = self.run(argv, timeout=timeout)
        except OSError as error:
            return 127, "", type(error).__name__
        return code, out.strip(), err

    def _unit_argv(self, unit, program, listen):
        properties = (
            "Description=The encrypted door of the mower", "BindsTo=mowbite-host.service", "After=mowbite-host.service",
            "Restart=always", "RestartSec=2", "StartLimitIntervalSec=0", "TimeoutStopSec=3",
            "DynamicUser=yes", f"LoadCredential=cert:{self.paths.tls_cert}", f"LoadCredential=key:{self.paths.tls_key}",
            f"MemoryMax={MEMORY}", "MemorySwapMax=0", "CPUWeight=50", "Nice=5", "OOMScoreAdjust=300", "TasksMax=64",
            "LimitNOFILE=1024", "CapabilityBoundingSet=", "NoNewPrivileges=yes", "ProtectSystem=strict",
            "ProtectHome=yes", "PrivateTmp=yes", "PrivateDevices=yes", "DevicePolicy=closed", "ProtectClock=yes",
            "ProtectHostname=yes", "ProtectKernelTunables=yes", "ProtectKernelModules=yes", "ProtectKernelLogs=yes",
            "ProtectControlGroups=yes", "ProtectProc=invisible", "RestrictSUIDSGID=yes", "RestrictRealtime=yes",
            "LockPersonality=yes", "MemoryDenyWriteExecute=yes", "RestrictNamespaces=yes",
            "RestrictAddressFamilies=AF_INET AF_INET6", "SystemCallArchitectures=native",
            "SystemCallFilter=@system-service", "UMask=0077")
        return ["systemd-run", "--quiet", "--collect", "--no-block", f"--unit={unit}",
                *(f"--property={entry}" for entry in properties), "--setenv=GOMEMLIMIT=64MiB",
                program, f"-listen={listen}", f"-mqtt=127.0.0.1:{BROKER_PORT}"]
