"""The encrypted door of the mower: TLS on port 8443 for the app and Home Assistant, passed on by path to the broker,
the pictures and the app on 127.0.0.1. Its program is host/door, a unit of its own without rights, started by this
service and bound to it (BindsTo).

The program comes with the bundle of the OS. The host runs a copy of its own, so that an OS from before the door leaves
the mower with it: devices that came over TLS once never go back to an open connection by themselves.

The key of the mower lies beside the list of the login, readable by root only; the unit gets it as a credential. Clients
know the mower by pin, the hash of its public key, never by the certificate. It is made once and stays.
"""
import datetime
import hashlib
import os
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
# <os>/door/mowbite-door in the bundle of the OS.
FOLDER = "door"
PROGRAM_MAX = 32 * 1024 * 1024
# What the unit takes at most; measured 11 MB with 20 clients and two pictures.
MEMORY = "96M"
TICK_S = 10.0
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


class Door:
    """paths: Paths; run: command.run; clock: tests give their own."""

    def __init__(self, paths, run=command.run, clock=time.monotonic):
        self.paths, self.run, self._clock = paths, run, clock
        self.program = os.path.join(paths.door_dir, PROGRAM)
        self._pin = None
        # Whether the unit runs the program that lies there now.
        self._current = False
        self._looked = None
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
        try:
            self._pin = self._key() if os.access(self.program, os.X_OK) else None
        except Exception as error:  # noqa: BLE001 - without a door the mower is reached as before
            self._pin = None
            self._say(f"no key: {type(error).__name__}: {error}")

    def offer(self):
        """The field tls: {"port", "pin"}, None on a mower without the door. A door that is down for the moment is still
        offered, so nobody takes the mower for one that never had it."""
        return {"port": PORT, "pin": self._pin} if self._pin else None

    def _take_program(self):
        new = self._read(os.path.join(os.path.realpath(self.paths.os.current), FOLDER, PROGRAM))
        if new is None or new == self._read(self.program):
            return
        os.makedirs(self.paths.door_dir, mode=0o755, exist_ok=True)
        os.chmod(self.paths.door_dir, 0o755)
        files.write_new(self.program, new, mode=0o755)
        os.chmod(self.program, 0o755)
        self._current = False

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
        """The pin of the key on the disk, which is made when there is none."""
        text = files.read_text(self.paths.tls_key)
        key = None
        if text is not None:
            try:
                key = serialization.load_pem_private_key(text.encode(), password=None)
            except ValueError:
                key = None
            if not isinstance(key, ec.EllipticCurvePrivateKey):
                key = None
        if key is None:
            if os.path.lexists(self.paths.tls_key):
                self._say("the key cannot be read, a new one is made: every device has to sign in again")
            key = ec.generate_private_key(ec.SECP256R1())
            folder = os.path.dirname(self.paths.tls_key)
            os.makedirs(folder, mode=0o700, exist_ok=True)
            os.chmod(folder, 0o700)
            files.remove(self.paths.tls_cert)
            files.write_new(self.paths.tls_key, key.private_bytes(
                serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8,
                serialization.NoEncryption()).decode(), mode=0o600)
            self._current = False
        if not self._fits(key):
            files.write_new(self.paths.tls_cert, certificate(key), mode=0o600)
            self._current = False
        return pin_of(key.public_key())

    def _fits(self, key):
        try:
            there = x509.load_pem_x509_certificate((files.read_text(self.paths.tls_cert) or "").encode())
            return pin_of(there.public_key()) == pin_of(key.public_key())
        except ValueError:
            return False

    def tick(self):
        """From the main loop while the broker has the listener: the unit runs, with the program and key of now."""
        now = self._clock()
        if self._pin is None or (self._looked is not None and now - self._looked < TICK_S):
            return
        self._looked = now
        runs = self._call(["systemctl", "is-active", "--quiet", UNIT])[0] == 0
        if runs and self._current:
            return
        if runs:
            # Of an earlier program or key, or of a host that ended without its unit.
            self._call(["systemctl", "stop", UNIT], timeout=30)
        code, err = self._call(self._unit_argv())
        self._current = code == 0
        self._say("open" if code == 0 else f"the unit does not start: {err or code}")

    def _call(self, argv, timeout=15):
        try:
            code, _, err = self.run(argv, timeout=timeout)
        except OSError as error:
            return 127, type(error).__name__
        return code, err

    def _unit_argv(self):
        properties = (
            "Description=The encrypted door of the mower", "BindsTo=mowbite-host.service", "After=mowbite-host.service",
            "Restart=always", "RestartSec=2", "StartLimitIntervalSec=0",
            "DynamicUser=yes", f"LoadCredential=cert:{self.paths.tls_cert}", f"LoadCredential=key:{self.paths.tls_key}",
            f"MemoryMax={MEMORY}", "MemorySwapMax=0", "CPUWeight=50", "Nice=5", "OOMScoreAdjust=300", "TasksMax=64",
            "LimitNOFILE=1024", "CapabilityBoundingSet=", "NoNewPrivileges=yes", "ProtectSystem=strict",
            "ProtectHome=yes", "PrivateTmp=yes", "PrivateDevices=yes", "DevicePolicy=closed", "ProtectClock=yes",
            "ProtectHostname=yes", "ProtectKernelTunables=yes", "ProtectKernelModules=yes", "ProtectKernelLogs=yes",
            "ProtectControlGroups=yes", "ProtectProc=invisible", "RestrictSUIDSGID=yes", "RestrictRealtime=yes",
            "LockPersonality=yes", "MemoryDenyWriteExecute=yes", "RestrictNamespaces=yes",
            "RestrictAddressFamilies=AF_INET AF_INET6", "SystemCallArchitectures=native",
            "SystemCallFilter=@system-service", "UMask=0077")
        return ["systemd-run", "--quiet", "--collect", "--no-block", f"--unit={UNIT}",
                *(f"--property={entry}" for entry in properties), "--setenv=GOMEMLIMIT=64MiB",
                self.program, f"-listen=:{PORT}", f"-mqtt=127.0.0.1:{BROKER_PORT}"]
