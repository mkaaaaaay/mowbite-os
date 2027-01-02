"""The login of MowBite OS (FP56) as mowbite-host keeps it: the states open, unset and set, the window at the mower,
SRP sign-in, the accounts of devices and Home Assistant, confirmed calls in a box, and the broker files made from it.

The list lives in one root-only file outside the data of the OS, so a rollback of the OS data never brings back an
account that was taken back. A list that cannot be read counts as unset: the broker stays shut and the owner sets a
new password at the mower. Only this module writes it; the broker's password and rights files are made from it.

The window binds to whoever asked for it: auth.request_window carries commit = b64(SHA-256(s)) of a secret s of 32
bytes, auth.set_password must bring s. One request at a time: a second one with another commit before the press lets
both lapse. Requests are throttled to REQUESTS_PER_HOUR; a press at the mower without a request lifts that throttle.

Not thread safe: the service calls it from its main loop only.
"""
import hashlib
import hmac
import json
import os
import re
import secrets
import time
import unicodedata

from mowbite_host import Refused, box, files, srp

SCHEMA = 1
REQUEST_S = 120
WINDOW_S = 600
START_S = 60
CONFIRM_S = 300
ACCOUNTS = 32
REQUESTS_PER_HOUR = 3
# Failed proofs before each further try waits WAIT_S, per bucket: all anonymous clients share one, each account has
# its own for confirmations.
TRIES = 5
WAIT_S = 30
# Proofs begun but not finished, and confirmations, kept at most; the oldest goes first.
MAX_STARTS = 16
MAX_CONFIRMATIONS = 16
SALT_BYTES = range(16, 65)
SECRET_BYTES = 32
NAME_MAX = 64
ID_LETTERS = "abcdefghijklmnopqrstuvwxyz0123456789"
ID_LENGTH = 10
COMMIT = re.compile(r"[A-Za-z0-9_-]{43}")
USER = re.compile(r"(?:d|ha)-[a-z0-9]{10}")
# The ways a call comes in: the open listeners at home, the encrypted door, the tunnel.
HOME, TLS, AWAY = "home", "tls", "away"
# How a device checks the mower at the door (auth.link): the pin of its key, or only what a browser does.
LINKS = ("pinned", "browser")
SRP_PROFILE = {"group": "rfc5054-2048", "hash": "sha256"}
INVALID_PARAMS = -32602
NOT_FOUND = -32601

# What every client may do, signed in or not.
ANTEROOM_RIGHTS = ("topic read mowbite/auth/status", "topic write mowbite/auth/request", "topic write mowbite/stop")
PATTERNS = ("pattern read mowbite/auth/response/%c", "pattern read mowbite/stop/response/%c",
            "pattern read rpc/response/%c", "pattern write mowbite/auth/session/%u")
TLS_ANTEROOM = ("topic read mowbite/auth/status", "topic write mowbite/tls/auth/request", "topic write mowbite/stop")
TLS_PATTERNS = (*PATTERNS[:-1], "pattern write mowbite/tls/auth/session/%u")
DEVICE_WRITES = ("rpc/request", "action", "teleop")
HA_WRITES = ("rpc/request", "action")
# No topic a client may read may take in these: requests of others, which carry their client ids, and what only the
# host and the bridge speak.
UNREADABLE = ("rpc/request", "mowbite/auth/request", "mowbite/auth/session/x", "mowbite/stop",
              "mowbite/host/confirmed", "mowbite/host/event", "rpc/app/x/request", "rpc/app/x/response",
              "rpc/remote/x/request", "rpc/remote/x/response", "mowbite/host/remote/request",
              "mowbite/remote/auth/request", "mowbite/remote/auth/session/x", "mowbite/tls/auth/request",
              "mowbite/tls/auth/session/x")
# The listener for away from home (G103): the login has topics of its own there, so the host knows the way, and every
# request goes over rpc/remote. No rpc/request, no action, no teleop.
REMOTE_ANTEROOM = ("topic read mowbite/auth/status", "topic write mowbite/remote/auth/request",
                   "topic write mowbite/stop")
REMOTE_PATTERNS = ("pattern read mowbite/auth/response/%c", "pattern read mowbite/stop/response/%c",
                   "pattern write mowbite/remote/auth/session/%u")


class AuthRefused(Refused):
    """data: what the answer carries besides reason and now; code: of the JSON-RPC error."""

    def __init__(self, reason, text=None, data=None, code=-32600):
        super().__init__(reason, text or reason.lower().replace("_", " "))
        self.data = data or {}
        self.code = code


def invalid(text="invalid params"):
    return AuthRefused("INVALID", text, code=INVALID_PARAMS)


def _bytes(value, sizes=None):
    try:
        raw = box.unb64(value)
    except srp.Refused:
        raise invalid() from None
    if sizes is not None and len(raw) not in sizes:
        raise invalid()
    return raw


def checked_password(params):
    """salt, verifier and kdf of auth.set_password and auth.change_password, as the list keeps them."""
    salt = _bytes(params.get("salt"), SALT_BYTES)
    try:
        srp.PROFILE.verifier_of(_bytes(params.get("verifier")))
        srp.check_kdf(params.get("kdf"))
    except srp.Refused:
        raise invalid() from None
    kdf = params["kdf"]
    return {"salt": box.b64(salt), "verifier": params["verifier"],
            "kdf": {"name": "scrypt", "n": kdf["n"], "r": kdf["r"], "p": kdf["p"]}}


def checked_name(name):
    """1 to 64 code points in NFC, no control or other unassigned characters (Unicode class C)."""
    if (not isinstance(name, str) or not 0 < len(name) <= NAME_MAX or unicodedata.normalize("NFC", name) != name
            or any(unicodedata.category(c).startswith("C") for c in name)):
        raise invalid("name")
    return name


def checked_key(line):
    try:
        box.check_key_hash(line)
    except srp.Refused:
        raise invalid("key_hash") from None
    return line


def user_of(account):
    return ("ha-" if account["kind"] == "ha" else "d-") + account["id"]


def _matches(topic_filter, topic):
    """Whether an MQTT topic filter takes in the topic."""
    parts, levels = topic_filter.split("/"), topic.split("/")
    for i, part in enumerate(parts):
        if part == "#":
            return True
        if i >= len(levels) or (part != "+" and part != levels[i]):
            return False
    return len(parts) == len(levels)


def app_rights(account):
    """The branch of an account of the app (the bridge's rpc/app/<account>/request): only it writes the requests and
    reads the answers, so the account in the topic is who sent them. None for Home Assistant."""
    if account["kind"] == "ha":
        return []
    user = user_of(account)
    return [f"topic write rpc/app/{user}/request", f"topic read rpc/app/{user}/response/#"]


def password_file(accounts):
    return "".join(f"{user_of(a)}:{a['key_hash']}\n" for a in accounts)


def _check_topics(read_topics):
    for topic in read_topics:
        if any(_matches(topic, closed) for closed in UNREADABLE) or topic.startswith("mowbite/auth/"):
            raise ValueError(f"{topic} would let a client read requests of others")


def remote_rights_file(state, accounts, read_topics):
    """The rights of the listener for away from home: what is read are read_topics and the own answers, also while the
    login is open. Then anyone sends requests on the branch of its client id, else each account of the app on its own;
    Home Assistant has the anteroom only."""
    _check_topics(read_topics)
    lines = ["# Made by mowbite-host at every start, for away from home; changes here are lost.",
             *REMOTE_ANTEROOM, *REMOTE_PATTERNS]
    reads = [f"topic read {t}" for t in read_topics]
    if state == "open":
        lines += [*reads, "pattern write rpc/remote/%c/request", "pattern read rpc/remote/%c/response/#"]
    for account in accounts if state != "open" else ():
        user = user_of(account)
        lines += ["", f"user {user}", *REMOTE_ANTEROOM]
        if account["kind"] != "ha":
            lines += [*reads, f"topic write rpc/remote/{user}/request", f"topic read rpc/remote/{user}/response/#"]
    return "\n".join(lines) + "\n"


def rights_file(accounts, read_topics, tls=False):
    """The rights of the outer listeners at home: anonymous only the anteroom, d-* and ha-* the topics of read_topics.
    tls: of the listener behind the encrypted door, the same but for the topics of the login, which are its own there,
    so the host knows the way. No deny lines: in mosquitto a deny also stops writing."""
    _check_topics(read_topics)
    anteroom, patterns = (TLS_ANTEROOM, TLS_PATTERNS) if tls else (ANTEROOM_RIGHTS, PATTERNS)
    lines = ["# Made by mowbite-host from its list of accounts at every start; changes here are lost.",
             *anteroom, *patterns]
    for account in accounts:
        writes = HA_WRITES if account["kind"] == "ha" else DEVICE_WRITES
        lines += ["", f"user {user_of(account)}", *anteroom, "topic read rpc/response",
                  *(f"topic read {t}" for t in read_topics), *(f"topic write {t}" for t in writes),
                  *app_rights(account)]
    return "\n".join(lines) + "\n"


class Login:
    """path: the list (its folder root only); at_rest(): None at rest, else why not; note(event): an event to send;
    apply_accounts(accounts): the broker takes the list, raises when it did not; info(): name and platform for the
    status; clock: unix s; armable(): None when the OS can run behind an armed broker, else why not; tls(): the
    encrypted door of the mower {"port", "pin"}, None without one."""

    def __init__(self, path, at_rest, note, apply_accounts, info, clock=time.time, armable=lambda: None,
                 tls=lambda: None):
        self.path, self.at_rest, self.note, self.armable, self.tls = path, at_rest, note, armable, tls
        self.apply_accounts, self.info, self.clock = apply_accounts, info, clock
        self.busy = None
        self.request = None
        self.window = None
        # How the last window ended, shown for WINDOW_S: {"reason": "key" | "moved" | "expired" | "used", "t": unix s}.
        self.closed = None
        self.failure = None
        # Why the login has no password yet when the mower armed it by itself: update, setup, else None.
        self.why = None
        # Times of the requests of the last hour and of the proofs of the last minute.
        self._asked = []
        # After two devices asked at once no request is taken until then, so a press cannot open the other's.
        self._conflict_until = 0
        # bucket ("" anonymous, else the user) -> [fails, retry_at]
        self._buckets = {}
        self._starts = {}
        self._confirmations = {}
        self._last_seen = {}
        self._applied = self._saved = True
        self._load()

    # The list ------------------------------------------------------------------------------------------------------

    def _load(self):
        text = files.read_text(self.path)
        if text is None and os.path.lexists(self.path):
            # There but not readable (too big, no regular file, no access): unset, and the file stays as it is.
            print("login: the list cannot be read, the login counts as unset", flush=True)
            self._take({"mower_id": self._new_mower_id(), "state": "unset"})
            return
        value = None
        if text is not None:
            try:
                value = json.loads(text)
            except ValueError:
                value = None
        if text is not None and not self._valid(value):
            print("login: the list cannot be read, the login counts as unset", flush=True)
            value = {"mower_id": self._new_mower_id(), "state": "unset"}
            self._take(value)
            self._save()
            return
        if value is None:
            self._take({"mower_id": self._new_mower_id(), "state": "open"})
            self._save()
            return
        self._take(value)
        if value.get("decoy") != self._decoy:
            try:
                self._save()
            except OSError as error:
                print(f"login: the list cannot be written: {error}", flush=True)

    @staticmethod
    def _new_mower_id():
        return box.b64(secrets.token_bytes(16))[:22]

    @staticmethod
    def _valid(value):
        if not isinstance(value, dict) or value.get("schema") != SCHEMA:
            return False
        if not isinstance(value.get("mower_id"), str) or value.get("state") not in ("open", "unset", "set"):
            return False
        if value["state"] == "set" and not isinstance(value.get("password"), dict):
            return False
        return all(isinstance(a, dict) and isinstance(a.get("id"), str) and a.get("kind") in ("device", "ha")
                   and isinstance(a.get("key_hash"), str) for a in value.get("accounts", []))

    def _take(self, value):
        self.mower_id = value["mower_id"]
        # What the proof for an unknown account is made from: the same over restarts, or it would tell which there are.
        self._decoy = value.get("decoy")
        if not isinstance(self._decoy, str) or not COMMIT.fullmatch(self._decoy):
            self._decoy = box.b64(secrets.token_bytes(SECRET_BYTES))
        self.state = value["state"]
        self.password = value.get("password") if self.state == "set" else None
        self._accounts = [] if self.state == "open" else list(value.get("accounts", []))
        self._tls_only = self.state == "set" and value.get("tls_only") is True

    def tls_only(self):
        """Accounts come in over the encrypted door only (and the tunnel); never on a mower without that door."""
        return self._tls_only and self.tls() is not None

    def _save(self):
        folder = os.path.dirname(self.path)
        os.makedirs(folder, mode=0o700, exist_ok=True)
        os.chmod(folder, 0o700)
        files.write_new(self.path, json.dumps(
            {"schema": SCHEMA, "mower_id": self.mower_id, "state": self.state, "password": self.password,
             "accounts": self._accounts, "decoy": self._decoy, "tls_only": self._tls_only},
            indent=1, sort_keys=True) + "\n", mode=0o600)
        self._saved = True

    def _drop_now(self):
        """Who was dropped from the list is out at the broker also when the disk does not take it: the caller hears of
        it, and settle writes the list again."""
        self._saved = False
        try:
            self._save()
        finally:
            self._apply()

    def _apply(self):
        self._applied = False
        self.apply_accounts(self.accounts())
        self._applied = True

    def accounts(self):
        """The accounts with their broker user, key_hash included: for the broker files only."""
        return [dict(a, user=user_of(a)) for a in self._accounts]

    def _listed(self, self_user=None):
        listed = []
        for a in self._accounts:
            entry = {"id": a["id"], "kind": a["kind"], "name": a["name"], "created": a["created"],
                     "last_seen": self._last_seen.get(user_of(a)), "link": a.get("link")}
            if self_user is not None:
                entry["self"] = user_of(a) == self_user
            listed.append(entry)
        return listed

    def _add(self, kind, name, key_hash):
        taken = {a["id"] for a in self._accounts}
        while True:
            new_id = "".join(secrets.choice(ID_LETTERS) for _ in range(ID_LENGTH))
            if new_id not in taken:
                break
        account = {"id": new_id, "kind": kind, "name": name, "created": int(self.clock()), "key_hash": key_hash}
        self._accounts.append(account)
        self.note({"type": "AUTH_DEVICE_ADDED", "severity": "info", "device_id": new_id, "kind": kind, "name": name})
        return account

    def _drop(self, account):
        self._accounts.remove(account)
        user = user_of(account)
        self._last_seen.pop(user, None)
        self._buckets.pop(user, None)
        for table in (self._starts, self._confirmations):
            for key in [k for k, v in table.items() if v["user"] == user]:
                del table[key]
        self.note({"type": "AUTH_DEVICE_REVOKED", "severity": "info", "device_id": account["id"],
                   "kind": account["kind"], "name": account["name"]})

    def _account(self, user):
        return next((a for a in self._accounts if user_of(a) == user), None)

    # Status and time -----------------------------------------------------------------------------------------------

    def status(self):
        now = self.clock()
        retry = self._buckets.get("")
        info = self.info()
        closed = self.closed if self.closed and self.closed["t"] + WINDOW_S > now else None
        return {"schema": SCHEMA, "mower_id": self.mower_id, "name": info.get("name"),
                "platform": info.get("platform"), "state": self.state, "busy": self.busy,
                "why": self.why if self.state == "unset" else None,
                "request": dict(self.request) if self.request else None,
                "window": dict(self.window) if self.window else None,
                "closed": dict(closed) if closed else None,
                "retry_at": retry[1] if retry and retry[1] > now else None, "failure": self.failure,
                "tls": self.tls(), "tls_only": self.tls_only(),
                "srp": dict(SRP_PROFILE), "t": int(now)}

    def tick(self):
        """From the main loop: lapsed requests and windows, the window closes away from rest, old proofs go."""
        now = self.clock()
        if self.request and self.request["until"] <= now:
            self.request = None
            self.note({"type": "AUTH_REQUEST_EXPIRED", "severity": "info"})
        if self.window and self.window["until"] <= now:
            self._close("expired", self.window["until"])
        if self.busy is None and (self.request or self.window) and self.at_rest() is not None:
            if self.window:
                self._close("moved", now)
            self.request = None
        for table in (self._starts, self._confirmations):
            for key in [k for k, v in table.items() if v["until"] <= now]:
                del table[key]
        self.settle()

    def due(self):
        """Whether the broker or the disk has not taken the list as it is now."""
        return not self._applied or not self._saved

    def settle(self):
        if not self._saved:
            try:
                self._save()
                print("login: the list is on the disk now", flush=True)
            except OSError:
                pass  # tried again on the next tick
        if self._applied:
            return
        try:
            self._apply()
        except Exception as error:  # noqa: BLE001 - tried again on the next tick
            print(f"login: the broker did not take the list: {error}", flush=True)

    def press(self, proof="button"):
        """A short press of the key (proof "button") or its stand-in on a mower without one ("console"): closes an
        open window, whoever asked for it ("closed"), else opens the window of the open request ("opened") or refuses
        it away from rest ("refused"), and without either lifts the throttle of the requests ("reset")."""
        now = self.clock()
        if self._window_open():
            self._close("key", now)
            self.note({"type": "AUTH_WINDOW_CLOSED", "severity": "info"})
            return "closed"
        if self.request and self.request["until"] > now:
            if self.at_rest() is not None:
                return "refused"
            self.window = {"until": int(now) + WINDOW_S, "proof": proof, "commit": self.request["commit"]}
            self.request = self.closed = None
            self.note({"type": "AUTH_WINDOW_OPENED", "severity": "warning"})
            return "opened"
        self._asked = []
        return "reset"

    def _window_open(self):
        return self.window is not None and self.window["until"] > self.clock()

    def _close(self, reason, t):
        """The window ends; the status names no one, only why and when."""
        self.window = None
        self.closed = {"reason": reason, "t": int(t)}

    def _rest(self):
        why = self.at_rest()
        if why is not None:
            raise AuthRefused("AUTH_NOT_AT_REST", why)

    # Throttles -----------------------------------------------------------------------------------------------------

    def _throttled(self, bucket):
        entry = self._buckets.get(bucket)
        if entry and entry[1] > self.clock():
            raise AuthRefused("AUTH_THROTTLED", data={"retry_at": entry[1]})

    def _failed(self, bucket):
        entry = self._buckets.setdefault(bucket, [0, 0])
        entry[0] += 1
        if entry[0] >= TRIES:
            entry[1] = int(self.clock()) + WAIT_S

    # The anteroom --------------------------------------------------------------------------------------------------

    def anteroom(self, method, params):
        call = {"auth.request_window": self._request_window, "auth.arm": self._arm,
                "auth.set_password": self._set_password, "auth.start": lambda p: self._start(p, None),
                "auth.finish": self._finish, "auth.mower_proof": self._mower_proof}.get(method)
        if call is None:
            raise AuthRefused("INVALID", f'method "{method}" not found', code=NOT_FOUND)
        return call(params)

    def _mower_proof(self, params):
        """Shows an app or Home Assistant that this is its mower before it sends its key: at the address of the mower
        may be another device by now; and vouches for the encrypted door. An account that is not there gets an answer
        of the same form. No throttle: a refusal costs as much as the answer, a random key cannot be guessed, and any
        device at home could hold up every app."""
        user, nonce = params.get("user"), params.get("nonce")
        if not isinstance(user, str) or not USER.fullmatch(user):
            raise invalid("user")
        if not isinstance(nonce, str) or not COMMIT.fullmatch(nonce):
            raise invalid("nonce has to be b64 of 32 bytes")
        seed = hmac.new(self._decoy.encode(), user.encode(), hashlib.sha512).digest()
        rounds, salt, digest = 1, hashlib.sha256(seed).digest()[:12], seed
        account = self._account(user)
        if account is not None:
            rounds, salt, digest = box.key_parts(account["key_hash"])
        tls = self.tls()
        return {"salt": box.b64(salt), "rounds": rounds, "proof": box.mower_proof(digest, self.mower_id, user, nonce),
                "tls": tls, "tls_proof": box.tls_proof(digest, self.mower_id, user, nonce, tls)}

    def _request_window(self, params):
        commit = params.get("commit")
        if not isinstance(commit, str) or not COMMIT.fullmatch(commit):
            raise invalid("commit has to be b64 of 32 bytes")
        self._rest()
        if self.busy:
            raise AuthRefused("BUSY")
        if self._window_open():
            if hmac.compare_digest(self.window["commit"], commit):
                return {"request": None, "window": dict(self.window)}
            raise AuthRefused("BUSY", "a window is open")
        now = self.clock()
        pending = self.request if self.request and self.request["until"] > now else None
        if pending and hmac.compare_digest(pending["commit"], commit):
            return {"request": dict(pending)}
        if now < self._conflict_until:
            raise AuthRefused("AUTH_REQUEST_CONFLICT",
                              f"another device asked at the same time: no request for {REQUEST_S} s")
        self._asked = [t for t in self._asked if t > now - 3600]
        if len(self._asked) >= REQUESTS_PER_HOUR:
            raise AuthRefused("AUTH_THROTTLED", data={"retry_at": int(self._asked[0]) + 3600})
        self._asked.append(now)
        if pending:
            self.request = None
            self._conflict_until = int(now) + REQUEST_S
            self.note({"type": "AUTH_REQUEST_EXPIRED", "severity": "info"})
            raise AuthRefused("AUTH_REQUEST_CONFLICT", "another device asked at the same time: both lapsed")
        self.request = {"until": int(now) + REQUEST_S, "commit": commit}
        self.note({"type": "AUTH_WINDOW_REQUESTED", "severity": "info"})
        return {"request": dict(self.request)}

    def _arm(self, params):
        if not self._window_open():
            raise AuthRefused("AUTH_NO_WINDOW")
        if self.busy:
            raise AuthRefused("BUSY")
        if self.state != "open":
            raise AuthRefused("AUTH_ARMED")
        self._rest()
        why = self.armable()
        if why is not None:
            raise AuthRefused("LOGIN_NEEDS_NEWER", why)
        self.arm()
        return {"state": self.state, "busy": self.busy}

    def arm(self):
        """Begins the switch from open to unset; whoever calls it has checked that the mower may."""
        self.busy, self.failure = "arming", None

    def _set_password(self, params):
        if not self._window_open():
            raise AuthRefused("AUTH_NO_WINDOW")
        if self.state == "open":
            raise AuthRefused("AUTH_NOT_ARMED")
        if self.busy:
            raise AuthRefused("BUSY")
        try:
            s = box.unb64(params.get("s"))
        except srp.Refused:
            s = b""
        if len(s) != SECRET_BYTES or not hmac.compare_digest(box.b64(hashlib.sha256(s).digest()),
                                                              self.window["commit"]):
            raise AuthRefused("AUTH_NOT_YOURS", "the window was asked for by another device")
        password = checked_password(params)
        if self.state == "set":
            # Forgotten: every device signs in again, Home Assistant stays.
            for account in [a for a in self._accounts if a["kind"] == "device"]:
                self._drop(account)
        self._new_password(password)
        self.state = "set"
        self._tls_only = False
        self._close("used", self.clock())
        self._drop_now()
        return {"state": "set"}

    def _new_password(self, password):
        self.password = password
        self._buckets.clear()
        self._starts.clear()
        self.note({"type": "AUTH_PASSWORD_SET", "severity": "warning"})

    def _start(self, params, user):
        if self.state != "set":
            raise AuthRefused("AUTH_NOT_SET")
        bucket = user or ""
        self._throttled(bucket)
        try:
            server = srp.PROFILE.server_session(_bytes(params.get("a")),
                                                srp.PROFILE.verifier_of(box.unb64(self.password["verifier"])),
                                                srp.secret())
        except srp.Refused:
            raise invalid() from None
        session = box.b64(secrets.token_bytes(16))
        until = int(self.clock()) + START_S
        self._starts[session] = {"server": server, "until": until, "user": user}
        while len(self._starts) > MAX_STARTS:
            del self._starts[next(iter(self._starts))]
        return {"session": session, "salt": self.password["salt"], "b": box.b64(server.B),
                "kdf": dict(self.password["kdf"]), "expires": until}

    def _proof(self, params, user):
        session = params.get("session")
        begun = self._starts.pop(session, None) if isinstance(session, str) else None
        if begun is None or begun["until"] <= self.clock() or begun["user"] != user:
            raise AuthRefused("AUTH_EXPIRED")
        bucket = user or ""
        self._throttled(bucket)
        try:
            m2 = begun["server"].check_m1(box.unb64(params.get("m1")))
        except srp.Refused:
            self._failed(bucket)
            raise AuthRefused("AUTH_FAILED") from None
        self._buckets.pop(bucket, None)
        return session, begun["server"].K, m2

    def _finish(self, params):
        session, K, m2 = self._proof(params, None)
        grant_text = params.get("grant")
        if not box.grant_ok(K, session, grant_text, params.get("mac")):
            raise invalid("grant")
        try:
            grant = json.loads(_bytes(grant_text).decode())
        except (UnicodeDecodeError, ValueError):
            raise invalid("grant") from None
        if not isinstance(grant, dict) or grant.get("kind") != "device":
            raise invalid("grant")
        name, key_hash = checked_name(grant.get("name")), checked_key(grant.get("key_hash"))
        replace = grant.get("replace")
        if replace is not None:
            gone = next((a for a in self._accounts if a["id"] == replace and a["kind"] == "device"), None)
            if gone is None:
                raise invalid("replace")
            self._drop(gone)
        elif len(self._accounts) >= ACCOUNTS:
            raise AuthRefused("AUTH_FULL", data={"m2": box.b64(m2), "devices": self._listed()})
        account = self._add("device", name, key_hash)
        self._seen(user_of(account))
        self._save()
        self._apply()
        tls = self.tls()
        return {"m2": box.b64(m2), "user": user_of(account), "device_id": account["id"], "tls": tls,
                "tls_mac": box.tls_mac(K, session, tls)}

    def _seen(self, user):
        """last_seen of the account: its sign-in or a call on its session topic, to the minute, until the host
        restarts."""
        self._last_seen[user] = int(self.clock()) // 60 * 60

    # Signed in -----------------------------------------------------------------------------------------------------

    def session(self, method, params, user, call=None, way=HOME):
        """A call on the session topic of user; call(method, params, user) runs what a box holds besides auth.*; way:
        HOME, TLS or AWAY."""
        account = self._account(user)
        if self.state == "open" or account is None:
            raise AuthRefused("AUTH_EXPIRED", "no such account")
        self._seen(user)
        if way == HOME and account.get("link") is not None:
            account["link"] = None
            self._save()
        if way == TLS and method == "auth.rekey":
            return self._rekey(params, account)
        if way == TLS and method == "auth.link":
            return self._link(params, account)
        if method == "auth.devices":
            return {"devices": self._listed(user)}
        if method == "auth.logout":
            self._drop(account)
            self._drop_now()
            return {}
        if method == "auth.confirm_start":
            return self._start(params, user)
        if method == "auth.confirm_finish":
            session, K, m2 = self._proof(params, user)
            until = int(self.clock()) + CONFIRM_S
            self._confirmations[session] = {"user": user, "keys": box.keys(K), "until": until, "n": 0}
            while len(self._confirmations) > MAX_CONFIRMATIONS:
                del self._confirmations[next(iter(self._confirmations))]
            return {"m2": box.b64(m2), "until": until}
        if method == "auth.confirmed":
            return self._confirmed(params, user, call, way)
        raise AuthRefused("INVALID", f'method "{method}" not found', code=NOT_FOUND)

    def _rekey(self, params, account):
        """A new key for the account of the caller, whose old one may have been read along before the door. It is on the
        disk before the answer goes out; the broker takes it after that (settle), as it drops the caller then."""
        key_hash = checked_key(params.get("key_hash"))
        if key_hash != account["key_hash"]:
            before, account["key_hash"] = account["key_hash"], key_hash
            try:
                self._save()
            except OSError:
                account["key_hash"] = before
                raise
            self._applied = False
        return {}

    def _link(self, params, account):
        kind = params.get("kind")
        if kind not in LINKS:
            raise invalid("kind has to be pinned or browser")
        if account.get("link") != kind:
            account["link"] = kind
            self._save()
        return {}

    def _set_tls_only(self, params, account, way):
        """From a device that checks the key of the mower only: it reaches the mower afterwards for sure."""
        on = params.get("on")
        if not isinstance(on, bool):
            raise invalid("on has to be true or false")
        if way != TLS or account.get("link") != "pinned" or self.tls() is None:
            raise AuthRefused("TLS_NEEDED", "only a device that checks the key of the mower over TLS may do this")
        before, self._tls_only = self._tls_only, on
        try:
            self._save()
        except OSError:
            self._tls_only = before
            raise
        self._apply()
        return {"tls_only": self.tls_only()}

    def _confirmed(self, params, user, call, way):
        session = params.get("session")
        held = self._confirmations.get(session) if isinstance(session, str) else None
        if held is None or held["user"] != user or held["until"] <= self.clock():
            raise AuthRefused("AUTH_EXPIRED")
        n = params.get("n")
        if type(n) is not int or n < 1:
            raise invalid("n")
        if n <= held["n"]:
            raise AuthRefused("AUTH_REPLAY")
        try:
            inner = box.open_box(held["keys"].call, "call", session, n, params.get("box"))
        except srp.Refused:
            raise invalid("box") from None
        held["n"] = n
        keys = held["keys"]
        try:
            if not isinstance(inner, dict) or not isinstance(inner.get("method"), str):
                raise invalid("box")
            inner_params = inner.get("params") or {}
            if not isinstance(inner_params, dict):
                raise invalid("params has to be an object")
            answer = {"result": self._inside(inner["method"], inner_params, user, call, way)}
        except AuthRefused as why:
            answer = {"error": self.error_of(why)}
        return {"box": box.seal(keys.result, "result", session, n, answer)}

    def error_of(self, why):
        return {"code": why.code, "message": str(why), "data": {**why.data, "reason": why.reason,
                                                                "now": int(self.clock())}}

    def _inside(self, method, params, user, call, way):
        if method == "auth.tls_only":
            return self._set_tls_only(params, self._account(user), way)
        if method == "auth.revoke":
            gone = next((a for a in self._accounts if a["id"] == params.get("id")), None)
            if gone is None:
                raise invalid("id")
            self._drop(gone)
            self._drop_now()
            return {}
        if method == "auth.grant_ha":
            name, key_hash = checked_name(params.get("name")), checked_key(params.get("key_hash"))
            if len(self._accounts) >= ACCOUNTS:
                raise AuthRefused("AUTH_FULL", data={"devices": self._listed()})
            account = self._add("ha", name, key_hash)
            self._save()
            self._apply()
            return {"user": user_of(account)}
        if method == "auth.change_password":
            keep = params.get("keep_devices")
            if not isinstance(keep, bool):
                raise invalid("keep_devices has to be true or false")
            password = checked_password(params)
            if not keep:
                for account in [a for a in self._accounts if a["kind"] == "device" and user_of(a) != user]:
                    self._drop(account)
            self._new_password(password)
            self._drop_now()
            return {}
        if method == "auth.disarm":
            self._rest()
            if self.busy:
                raise AuthRefused("BUSY")
            self.busy, self.failure = "disarming", None
            return {"state": self.state, "busy": self.busy}
        if call is None:
            raise AuthRefused("INVALID", f'method "{method}" not found', code=NOT_FOUND)
        return call(method, params, user)

    # Arming and disarming end --------------------------------------------------------------------------------------

    def switched(self, ok, message=""):
        """The broker switch of auth.arm or auth.disarm ended; ok: the broker came back as it should."""
        doing, self.busy = self.busy, None
        if doing == "arming":
            if ok:
                self.state = "unset"
                self._save()
            else:
                self.failure = {"reason": "ARMING_FAILED", "message": message, "t": int(self.clock())}
        elif doing == "disarming":
            if ok:
                self.state, self.password, self._accounts, self._tls_only = "open", None, [], False
                self._starts.clear()
                self._confirmations.clear()
                self._buckets.clear()
                self._last_seen.clear()
                self._save()
                self.note({"type": "AUTH_DISARMED", "severity": "warning"})
            else:
                self.failure = {"reason": "DISARMING_FAILED", "message": message, "t": int(self.clock())}
