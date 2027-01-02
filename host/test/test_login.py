"""The login on the host (login.py): states, the window bound to whoever asked for it, the throttles, SRP sign-in,
accounts and the box of confirmed calls, against a fake clock and a fake broker.

  python3 -I host/test/test_login.py
"""
import base64
import hashlib
import hmac
import json
import os
import secrets
import stat
import sys
import tempfile
import unittest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from mowbite_host import box, login, srp  # noqa: E402

PASSWORD = "a long enough password"
KDF = {"name": "scrypt", "n": 2 ** 14, "r": 8, "p": 1}


def b64(raw):
    return box.b64(raw)


def key_line(key, salt=b"twelve bytes"):
    digest = hashlib.pbkdf2_hmac("sha512", key, salt, 1)
    return f"$7$1${base64.b64encode(salt).decode()}${base64.b64encode(digest).decode()}"


def new_secret():
    s = secrets.token_bytes(32)
    return b64(s), b64(hashlib.sha256(s).digest())


class Clock:
    def __init__(self):
        self.t = 1_800_000_000.0

    def __call__(self):
        return self.t


class World:
    """What the login sees of the mower: rest, events, the broker's list of accounts."""

    def __init__(self):
        self.rest = None
        self.events = []
        self.accounts = None
        self.broker_fails = False

    def apply(self, accounts):
        if self.broker_fails:
            raise OSError("the broker did not take the list")
        self.accounts = [a["user"] for a in accounts]

    def types(self):
        return [e["type"] for e in self.events]


class Base(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.path = os.path.join(self.dir.name, "login", "login.json")
        self.clock = Clock()
        self.world = World()
        self.salt = secrets.token_bytes(16)
        x = srp.password_x(PASSWORD, self.salt, KDF["n"], KDF["r"], KDF["p"])
        self.verifier = srp.PROFILE.pad(srp.PROFILE.verifier(x))
        self.x = x
        self.login = self.make()

    def tearDown(self):
        self.dir.cleanup()

    def make(self):
        return login.Login(self.path, at_rest=lambda: self.world.rest,
                           note=self.world.events.append, apply_accounts=self.world.apply,
                           info=lambda: {"name": "Tron", "platform": "tron"}, clock=self.clock)

    def refused(self, reason, call, *args):
        with self.assertRaises(login.AuthRefused) as caught:
            call(*args)
        self.assertEqual(caught.exception.reason, reason)
        return caught.exception

    def anteroom(self, method, params=None):
        return self.login.anteroom(method, params or {})

    def window(self, s_commit=None):
        s, commit = s_commit or new_secret()
        self.anteroom("auth.request_window", {"commit": commit})
        self.assertEqual(self.login.press(), "opened")
        return s

    def password_params(self, s):
        return {"salt": b64(self.salt), "verifier": b64(self.verifier), "kdf": KDF, "s": s}

    def arm(self):
        self.window_s = self.window()
        self.anteroom("auth.arm")
        self.login.switched(True)
        self.assertEqual(self.login.status()["state"], "unset")

    def set(self):
        self.arm()
        self.anteroom("auth.set_password", self.password_params(self.window_s))
        self.assertEqual(self.login.status()["state"], "set")

    def proof(self, start, password=PASSWORD):
        x = srp.password_x(password, box.unb64(start["salt"]), start["kdf"]["n"], 8, 1)
        return srp.PROFILE.client_session(x, self.a, box.unb64(start["b"]))

    def begin(self, method="auth.start", user=None, way=login.HOME):
        self.a = srp.secret()
        A = b64(srp.PROFILE.pad(srp.PROFILE.public_a(self.a)))
        if user is None:
            return self.anteroom(method, {"a": A})
        return self.login.session(method, {"a": A}, user, way=way)

    def sign_in(self, name="Phone", password=PASSWORD, replace=None):
        start = self.begin()
        client = self.proof(start, password)
        key = secrets.token_bytes(32)
        grant = {"kind": "device", "name": name, "key_hash": key_line(key)}
        if replace is not None:
            grant["replace"] = replace
        grant_text = b64(json.dumps(grant).encode())
        result = self.anteroom("auth.finish", {"session": start["session"], "m1": b64(client.m1), "grant": grant_text,
                                               "mac": box.grant_mac(client.K, start["session"], grant_text)})
        self.assertTrue(client.check_m2(box.unb64(result["m2"])))
        return result

    def confirm(self, user, way=login.HOME):
        start = self.begin("auth.confirm_start", user, way)
        client = self.proof(start)
        result = self.login.session("auth.confirm_finish", {"session": start["session"], "m1": b64(client.m1)}, user,
                                    way=way)
        self.assertTrue(client.check_m2(box.unb64(result["m2"])))
        return start["session"], box.keys(client.K)

    def confirmed(self, user, session, keys, n, method, params=None, call=None):
        sealed = box.seal(keys.call, "call", session, n, {"method": method, "params": params or {}})
        result = self.login.session("auth.confirmed", {"session": session, "n": n, "box": sealed}, user,
                                    call=call or (lambda m, p, u: {"called": m}))
        return box.open_box(keys.result, "result", session, n, result["box"])


class Status(Base):
    def test_open_without_a_file(self):
        status = self.login.status()
        self.assertEqual(status["schema"], 1)
        self.assertEqual(status["state"], "open")
        self.assertRegex(status["mower_id"], r"^[A-Za-z0-9_-]{22}$")
        self.assertEqual(status["srp"], {"group": "rfc5054-2048", "hash": "sha256"})
        self.assertIsNone(status["request"])
        self.assertIsNone(status["window"])
        self.assertIsNone(status["busy"])
        self.assertEqual(status["name"], "Tron")
        self.assertEqual(status["t"], int(self.clock.t))

    def test_mower_id_kept(self):
        first = self.login.status()["mower_id"]
        self.assertEqual(self.make().status()["mower_id"], first)

    def test_file_is_root_only(self):
        self.set()
        self.assertEqual(stat.S_IMODE(os.stat(self.path).st_mode), 0o600)
        self.assertEqual(stat.S_IMODE(os.stat(os.path.dirname(self.path)).st_mode), 0o700)

    def test_no_secret_in_status(self):
        self.set()
        text = json.dumps(self.login.status())
        self.assertNotIn(b64(self.verifier), text)
        self.assertNotIn(b64(self.salt), text)

    def test_state_survives_a_restart(self):
        self.set()
        user = self.sign_in()["user"]
        again = self.make()
        self.assertEqual(again.status()["state"], "set")
        self.assertEqual([a["user"] for a in again.accounts()], [user])

    def test_broken_file_is_not_open(self):
        self.set()
        with open(self.path, "w") as f:
            f.write("{broken")
        # A list that cannot be read never opens the broker: the state is unset, the owner sets a new password.
        self.assertEqual(self.make().status()["state"], "unset")

    def test_unreadable_list_counts_as_unset(self):
        self.set()
        with open(self.path) as f:
            text = f.read()
        padded = text.rstrip()[:-1] + ', "pad": "' + "x" * 70000 + '"}\n'
        with open(self.path, "w") as f:
            f.write(padded)
        self.assertEqual(self.make().status()["state"], "unset")
        with open(self.path) as f:
            self.assertEqual(f.read(), padded)


class Window(Base):
    def test_request_carries_the_commit(self):
        s, commit = new_secret()
        result = self.anteroom("auth.request_window", {"commit": commit})
        self.assertEqual(result["request"], {"until": int(self.clock.t) + login.REQUEST_S, "commit": commit})
        self.assertEqual(self.login.status()["request"]["commit"], commit)
        self.assertIn("AUTH_WINDOW_REQUESTED", self.world.types())

    def test_commit_must_be_a_hash(self):
        self.refused("INVALID", self.anteroom, "auth.request_window", {})
        self.refused("INVALID", self.anteroom, "auth.request_window", {"commit": "short"})

    def test_same_commit_again_is_the_same_request(self):
        s, commit = new_secret()
        first = self.anteroom("auth.request_window", {"commit": commit})
        self.clock.t += 10
        self.assertEqual(self.anteroom("auth.request_window", {"commit": commit}), first)

    def test_second_request_lets_both_lapse(self):
        _, mine = new_secret()
        _, theirs = new_secret()
        self.anteroom("auth.request_window", {"commit": mine})
        self.refused("AUTH_REQUEST_CONFLICT", self.anteroom, "auth.request_window", {"commit": theirs})
        self.assertIsNone(self.login.status()["request"])
        # A press then opens nothing for anyone.
        self.assertNotEqual(self.login.press(), "opened")
        self.assertIsNone(self.login.status()["window"])

    def test_press_after_a_conflict_opens_no_request_of_one_side(self):
        _, mine = new_secret()
        _, theirs = new_secret()
        self.anteroom("auth.request_window", {"commit": theirs})
        self.refused("AUTH_REQUEST_CONFLICT", self.anteroom, "auth.request_window", {"commit": mine})
        # The other side asks again at once: not taken until the conflict lapsed, so the press only resets.
        self.clock.t += 5
        self.refused("AUTH_REQUEST_CONFLICT", self.anteroom, "auth.request_window", {"commit": theirs})
        self.assertEqual(self.login.press(), "reset")
        self.assertIsNone(self.login.status()["window"])
        self.clock.t += login.REQUEST_S
        self.assertIsNotNone(self.anteroom("auth.request_window", {"commit": mine})["request"])

    def test_press_opens_the_window_of_the_request(self):
        s, commit = new_secret()
        self.anteroom("auth.request_window", {"commit": commit})
        self.assertEqual(self.login.press(), "opened")
        window = self.login.status()["window"]
        self.assertEqual(window, {"until": int(self.clock.t) + login.WINDOW_S, "proof": "button", "commit": commit})
        self.assertIsNone(self.login.status()["request"])
        self.assertIn("AUTH_WINDOW_OPENED", self.world.types())

    def test_a_second_press_closes_the_window_of_another_device(self):
        # Someone else asked, a press opened the window for them: the next press takes it away again.
        theirs = self.window()
        self.assertEqual(self.login.press(), "closed")
        self.assertIsNone(self.login.status()["window"])
        self.assertEqual(self.world.types()[-1], "AUTH_WINDOW_CLOSED")
        self.refused("AUTH_NO_WINDOW", self.anteroom, "auth.arm")
        # Armed and without a password it is the same: no window, no password.
        self.arm()
        self.assertEqual(self.login.press(), "closed")
        self.refused("AUTH_NO_WINDOW", self.anteroom, "auth.set_password", self.password_params(self.window_s))
        self.assertEqual(self.login.status()["state"], "unset")
        # A press after that is the usual one without a request, and a new request gets its window as before.
        self.assertEqual(self.login.press(), "reset")
        s = self.window()
        self.anteroom("auth.set_password", self.password_params(s))
        self.assertEqual(self.login.status()["state"], "set")

    def test_request_while_a_window_is_open_takes_nothing(self):
        s = self.window()
        _, theirs = new_secret()
        self.refused("BUSY", self.anteroom, "auth.request_window", {"commit": theirs})
        self.assertIsNotNone(self.login.status()["window"])
        self.anteroom("auth.arm")
        self.login.switched(True)
        self.anteroom("auth.set_password", self.password_params(s))

    def test_request_expires(self):
        _, commit = new_secret()
        self.anteroom("auth.request_window", {"commit": commit})
        self.clock.t += login.REQUEST_S + 1
        self.login.tick()
        self.assertIsNone(self.login.status()["request"])
        self.assertIn("AUTH_REQUEST_EXPIRED", self.world.types())
        self.assertNotEqual(self.login.press(), "opened")

    def test_window_expires(self):
        self.window()
        self.clock.t += login.WINDOW_S + 1
        self.login.tick()
        self.assertIsNone(self.login.status()["window"])
        self.refused("AUTH_NO_WINDOW", self.anteroom, "auth.arm")

    def test_status_names_why_the_last_window_ended(self):
        self.assertIsNone(self.login.status()["closed"])
        self.window()
        self.assertIsNone(self.login.status()["closed"])
        self.clock.t += 5
        self.login.press()
        self.assertEqual(self.login.status()["closed"], {"reason": "key", "t": int(self.clock.t)})
        # The next window empties it.
        self.window()
        self.assertIsNone(self.login.status()["closed"])
        self.world.rest = "the mower mows"
        self.login.tick()
        self.assertEqual(self.login.status()["closed"], {"reason": "moved", "t": int(self.clock.t)})
        self.world.rest = None
        self.window()
        until = self.login.status()["window"]["until"]
        self.clock.t += login.WINDOW_S + 3
        # Away from rest as well by then: the time ended it first.
        self.world.rest = "the mower mows"
        self.login.tick()
        self.assertEqual(self.login.status()["closed"], {"reason": "expired", "t": until})
        self.world.rest = None
        self.assertEqual(self.login.press(), "reset")
        self.arm()
        self.clock.t += 7
        self.anteroom("auth.set_password", self.password_params(self.window_s))
        self.assertEqual(self.login.status()["closed"], {"reason": "used", "t": int(self.clock.t)})

    def test_why_the_window_ended_lapses(self):
        self.window()
        self.login.press()
        self.clock.t += login.WINDOW_S - 1
        self.login.tick()
        self.assertEqual(self.login.status()["closed"]["reason"], "key")
        self.clock.t += 1
        self.assertIsNone(self.login.status()["closed"])
        # A restart of the host forgets it as well.
        self.window()
        self.login.press()
        self.assertIsNone(self.make().status()["closed"])

    def test_a_request_that_ends_names_nothing(self):
        _, commit = new_secret()
        self.anteroom("auth.request_window", {"commit": commit})
        self.world.rest = "the mower mows"
        self.login.tick()
        self.assertIsNone(self.login.status()["closed"])
        self.world.rest = None
        self.anteroom("auth.request_window", {"commit": new_secret()[1]})
        self.clock.t += login.REQUEST_S + 1
        self.login.tick()
        self.assertIsNone(self.login.status()["closed"])

    def test_only_at_rest(self):
        self.world.rest = "the mower mows"
        self.refused("AUTH_NOT_AT_REST", self.anteroom, "auth.request_window", {"commit": new_secret()[1]})

    def test_leaving_rest_closes_request_and_window(self):
        self.window()
        self.world.rest = "the mower mows"
        self.login.tick()
        self.assertIsNone(self.login.status()["window"])
        _, commit = new_secret()
        self.world.rest = None
        self.anteroom("auth.request_window", {"commit": commit})
        self.world.rest = "the mower mows"
        self.login.tick()
        self.assertIsNone(self.login.status()["request"])

    def test_press_away_from_rest_opens_nothing(self):
        _, commit = new_secret()
        self.anteroom("auth.request_window", {"commit": commit})
        self.world.rest = "the mower mows"
        self.assertEqual(self.login.press(), "refused")
        self.assertIsNone(self.login.status()["window"])


class Throttle(Base):
    def test_three_requests_an_hour(self):
        for _ in range(login.REQUESTS_PER_HOUR):
            _, commit = new_secret()
            self.anteroom("auth.request_window", {"commit": commit})
            self.clock.t += login.REQUEST_S + 1
            self.login.tick()
        error = self.refused("AUTH_THROTTLED", self.anteroom, "auth.request_window", {"commit": new_secret()[1]})
        self.assertGreater(error.data["retry_at"], self.clock.t)

    def test_conflicts_use_up_the_hour(self):
        for _ in range(login.REQUESTS_PER_HOUR // 2 + 1):
            self.anteroom("auth.request_window", {"commit": new_secret()[1]})
            try:
                self.anteroom("auth.request_window", {"commit": new_secret()[1]})
            except login.AuthRefused:
                pass
            self.clock.t += login.REQUEST_S
        self.refused("AUTH_THROTTLED", self.anteroom, "auth.request_window", {"commit": new_secret()[1]})

    def test_press_without_request_lifts_it(self):
        for _ in range(login.REQUESTS_PER_HOUR):
            self.anteroom("auth.request_window", {"commit": new_secret()[1]})
            self.clock.t += login.REQUEST_S + 1
            self.login.tick()
        self.assertEqual(self.login.press(), "reset")
        s, commit = new_secret()
        self.anteroom("auth.request_window", {"commit": commit})
        self.assertEqual(self.login.press(), "opened")

    def test_an_hour_later_again(self):
        for _ in range(login.REQUESTS_PER_HOUR):
            self.anteroom("auth.request_window", {"commit": new_secret()[1]})
            self.clock.t += login.REQUEST_S + 1
            self.login.tick()
        self.clock.t += 3600
        self.anteroom("auth.request_window", {"commit": new_secret()[1]})


class MowerProof(Base):
    """auth.mower_proof: an app sees that it is its mower before it sends its key."""

    def setUp(self):
        super().setUp()
        self.nonce = b64(secrets.token_bytes(32))
        self.key = secrets.token_bytes(32)

    def ask(self, user, nonce=None):
        return self.anteroom("auth.mower_proof", {"user": user, "nonce": nonce or self.nonce})

    def holds(self, answer, user, key):
        """What the app does with the answer."""
        self.assertEqual((sorted(answer), answer["rounds"]), (["proof", "rounds", "salt", "tls", "tls_proof"], 1))
        salt = box.unb64(answer["salt"])
        self.assertEqual((len(salt), len(box.unb64(answer["proof"]))), (12, 32))
        digest = hashlib.pbkdf2_hmac("sha512", key, salt, 1)
        said = f"mowbite-auth-1 mower {self.login.mower_id} {user} {self.nonce}"
        return b64(hmac.new(digest, said.encode(), hashlib.sha256).digest()) == answer["proof"]

    def device(self, kind="device"):
        account = self.login._add(kind, "Phone", key_line(self.key))
        self.login._save()
        return account

    def test_the_vectors(self):
        with open(os.path.join(HERE, "mower_vectors.json")) as f:
            vectors = json.load(f)["ok"]
        self.set()
        for vector in vectors:
            with self.subTest(vector["name"]):
                self.assertEqual(key_line(vector["key"].encode(), box.unb64(vector["salt"])), vector["key_hash"])
                self.login.mower_id = vector["mower_id"]
                self.login._accounts = [{"id": vector["user"][2:], "kind": "device", "name": "Phone", "created": 0,
                                         "key_hash": vector["key_hash"]}]
                answer = self.ask(vector["user"], vector["nonce"])
                self.assertEqual({key: answer[key] for key in ("salt", "rounds", "proof")},
                                 {key: vector[key] for key in ("salt", "rounds", "proof")})

    def test_the_mower_knows_the_key_of_an_account(self):
        self.set()
        user = login.user_of(self.device())
        self.assertTrue(self.holds(self.ask(user), user, self.key))
        self.assertFalse(self.holds(self.ask(user), user, secrets.token_bytes(32)))
        self.assertNotEqual(self.ask(user)["proof"], self.ask(user, b64(secrets.token_bytes(32)))["proof"])
        # moving, with a window open and while the sign-in is throttled all the same
        self.world.rest = "the mower is mowing"
        self.login._buckets[""] = [login.TRIES, int(self.clock()) + 30]
        self.assertTrue(self.holds(self.ask(user), user, self.key))
        self.assertEqual(self.login._buckets[""][0], login.TRIES)

    def test_an_account_that_is_not_there_is_answered_alike(self):
        self.set()
        ha, gone = self.device("ha"), self.device()
        users = ["d-" + ha["id"], login.user_of(gone), "d-abcdefghij"]
        was = self.ask(users[1])
        self.login._drop(gone)
        before = [self.ask(user) for user in users]
        for user, answer in zip(users, before):
            self.assertFalse(self.holds(answer, user, self.key))
        self.assertNotEqual(before[1]["salt"], was["salt"])
        self.assertEqual(len({answer["salt"] for answer in before}), 3)
        # the salt stays over a restart, also in the other states of the login
        self.login._save()
        self.login = self.make()
        self.assertEqual([self.ask(user) for user in users], before)
        self.login.state = "open"
        self.login._accounts = []
        self.login._save()
        self.login = self.make()
        self.assertEqual([self.ask(user) for user in users], before)

    def test_a_list_of_a_host_before_gets_its_secret_once(self):
        self.set()
        with open(self.path) as f:
            value = json.load(f)
        del value["decoy"]
        with open(self.path, "w") as f:
            json.dump(value, f)
        self.login = self.make()
        answer = self.ask("d-abcdefghij")
        self.login = self.make()
        self.assertEqual(self.ask("d-abcdefghij"), answer)
        self.assertEqual(self.login.status()["state"], "set")

    def test_what_does_not_fit_is_refused(self):
        self.set()
        for user in (None, 1, "", "bridge", "host", "ha-abc", "x-abcdefghij", "d-abc", "d-ABCDEFGHIJ",
                     "d-abcdefghij x", "d-abcdefghij\n"):
            self.refused("INVALID", self.anteroom, "auth.mower_proof", {"user": user, "nonce": self.nonce})
        for nonce in (None, 1, "", "short", self.nonce + "=", self.nonce[:-1] + " ", self.nonce + "\n"):
            self.refused("INVALID", self.anteroom, "auth.mower_proof", {"user": "d-abcdefghij", "nonce": nonce})

    def test_no_other_device_can_use_it_up(self):
        self.set()
        for _ in range(2000):
            self.ask("d-abcdefghij")
        self.ask("d-abcdefghij")
        self.sign_in()

    def test_it_leaves_no_trace(self):
        self.set()
        events, status = len(self.world.events), self.login.status()
        self.ask("d-abcdefghij")
        self.assertEqual((len(self.world.events), self.login.status()), (events, status))


class Arming(Base):
    def test_arm_needs_the_window(self):
        self.refused("AUTH_NO_WINDOW", self.anteroom, "auth.arm")

    def test_arm_then_unset(self):
        self.window()
        result = self.anteroom("auth.arm")
        self.assertEqual(result["state"], "open")
        self.assertEqual(result["busy"], "arming")
        self.assertEqual(self.login.status()["busy"], "arming")
        self.refused("BUSY", self.anteroom, "auth.arm")
        self.login.switched(True)
        status = self.login.status()
        self.assertEqual((status["state"], status["busy"], status["failure"]), ("unset", None, None))
        # The window stays for the password.
        self.assertIsNotNone(status["window"])

    def test_arming_failed(self):
        self.window()
        self.anteroom("auth.arm")
        self.login.switched(False, "the bridge did not come back")
        status = self.login.status()
        self.assertEqual(status["state"], "open")
        self.assertEqual(status["failure"]["reason"], "ARMING_FAILED")
        self.assertEqual(status["failure"]["message"], "the bridge did not come back")

    def test_armed_twice(self):
        self.arm()
        self.refused("AUTH_ARMED", self.anteroom, "auth.arm")

    def test_window_does_not_close_while_arming(self):
        self.window()
        self.anteroom("auth.arm")
        self.world.rest = "the OS is starting"
        self.login.tick()
        self.assertIsNotNone(self.login.status()["window"])

    def test_arming_writes_the_file(self):
        self.arm()
        self.assertEqual(self.make().status()["state"], "unset")


class SetPassword(Base):
    def test_set_with_s(self):
        self.arm()
        result = self.anteroom("auth.set_password", self.password_params(self.window_s))
        self.assertEqual(result["state"], "set")
        status = self.login.status()
        self.assertEqual(status["state"], "set")
        self.assertIsNone(status["window"])
        self.assertIn("AUTH_PASSWORD_SET", self.world.types())

    def test_foreign_client_with_its_own_s_does_nothing(self):
        self.arm()
        theirs, _ = new_secret()
        self.refused("AUTH_NOT_YOURS", self.anteroom, "auth.set_password", self.password_params(theirs))
        self.assertEqual(self.login.status()["state"], "unset")
        self.assertIsNotNone(self.login.status()["window"])
        # The owner still sets the password in the same window.
        self.anteroom("auth.set_password", self.password_params(self.window_s))
        self.assertEqual(self.login.status()["state"], "set")

    def test_without_s(self):
        self.arm()
        params = self.password_params(self.window_s)
        del params["s"]
        self.refused("AUTH_NOT_YOURS", self.anteroom, "auth.set_password", params)

    def test_foreign_client_in_the_forgot_window(self):
        self.set()
        user = self.sign_in()["user"]
        self.window()
        theirs, _ = new_secret()
        self.refused("AUTH_NOT_YOURS", self.anteroom, "auth.set_password", self.password_params(theirs))
        self.assertEqual([a["user"] for a in self.login.accounts()], [user])

    def test_not_while_open(self):
        s = self.window()
        self.refused("AUTH_NOT_ARMED", self.anteroom, "auth.set_password", self.password_params(s))

    def test_no_window(self):
        self.arm()
        self.anteroom("auth.set_password", self.password_params(self.window_s))
        self.refused("AUTH_NO_WINDOW", self.anteroom, "auth.set_password", self.password_params(self.window_s))

    def test_verifier_checked(self):
        self.arm()
        for verifier in (b"\x00" * 255 + b"\x01", srp.PROFILE.pad(srp.PROFILE.N - 1)[:255], b"\x00" * 256):
            params = self.password_params(self.window_s)
            params["verifier"] = b64(verifier)
            self.refused("INVALID", self.anteroom, "auth.set_password", params)
        for salt in (b"x" * 15, b"x" * 65):
            params = self.password_params(self.window_s)
            params["salt"] = b64(salt)
            self.refused("INVALID", self.anteroom, "auth.set_password", params)
        params = self.password_params(self.window_s)
        params["kdf"] = {"name": "scrypt", "n": 2 ** 17, "r": 8, "p": 1}
        self.refused("INVALID", self.anteroom, "auth.set_password", params)
        self.assertEqual(self.login.status()["state"], "unset")

    def test_forgot_drops_devices_keeps_ha(self):
        self.set()
        device = self.sign_in()["user"]
        session, keys = self.confirm(device)
        answer = self.confirmed(device, session, keys, 1, "auth.grant_ha", {"name": "Home", "key_hash": key_line(b"k")})
        ha = answer["result"]["user"]
        self.window()
        self.anteroom("auth.set_password", self.password_params(self.window_s_last))
        users = [a["user"] for a in self.login.accounts()]
        self.assertEqual(users, [ha])
        self.assertEqual(self.world.accounts, [ha])

    def window(self, s_commit=None):
        s = super().window(s_commit)
        self.window_s_last = s
        return s


class SignIn(Base):
    def test_sign_in(self):
        self.set()
        result = self.sign_in()
        self.assertRegex(result["user"], r"^d-[a-z0-9]{10}$")
        self.assertEqual(result["user"], "d-" + result["device_id"])
        self.assertEqual(self.world.accounts, [result["user"]])
        self.assertIn("AUTH_DEVICE_ADDED", self.world.types())
        added = next(e for e in self.world.events if e["type"] == "AUTH_DEVICE_ADDED")
        self.assertEqual((added["device_id"], added["kind"], added["name"]), (result["device_id"], "device", "Phone"))

    def test_not_set(self):
        self.refused("AUTH_NOT_SET", self.begin)
        self.arm()
        self.refused("AUTH_NOT_SET", self.begin)

    def test_wrong_password(self):
        self.set()
        start = self.begin()
        client = self.proof(start, "another password here")
        self.refused("AUTH_FAILED", self.anteroom, "auth.finish",
                     {"session": start["session"], "m1": b64(client.m1), "grant": "", "mac": ""})

    def test_one_try_per_session(self):
        self.set()
        start = self.begin()
        params = {"session": start["session"], "m1": b64(b"\x00" * 32), "grant": "", "mac": ""}
        self.refused("AUTH_FAILED", self.anteroom, "auth.finish", params)
        self.refused("AUTH_EXPIRED", self.anteroom, "auth.finish", params)

    def test_session_expires(self):
        self.set()
        start = self.begin()
        client = self.proof(start)
        self.clock.t += login.START_S + 1
        self.refused("AUTH_EXPIRED", self.anteroom, "auth.finish",
                     {"session": start["session"], "m1": b64(client.m1), "grant": "", "mac": ""})

    def test_grant_with_a_wrong_mac(self):
        self.set()
        start = self.begin()
        client = self.proof(start)
        grant = b64(json.dumps({"kind": "device", "name": "P", "key_hash": key_line(b"k")}).encode())
        self.refused("INVALID", self.anteroom, "auth.finish",
                     {"session": start["session"], "m1": b64(client.m1), "grant": grant, "mac": b64(b"\x00" * 32)})
        self.assertEqual(self.login.accounts(), [])

    def test_names(self):
        self.set()
        for name in ("", "x" * 65, "tab\there", "é"):
            with self.subTest(name=name):
                self.assertRaises(login.AuthRefused, self.sign_in, name)
        self.assertEqual(self.sign_in("Ünïcödé phone ✓")["user"][:2], "d-")

    def test_bad_a(self):
        self.set()
        self.refused("INVALID", self.anteroom, "auth.start", {"a": b64(b"\x00" * 256)})
        self.refused("INVALID", self.anteroom, "auth.start", {"a": b64(srp.PROFILE.pad(srp.PROFILE.N))})

    def test_throttle_after_five_fails(self):
        self.set()
        for _ in range(login.TRIES):
            start = self.begin()
            self.refused("AUTH_FAILED", self.anteroom, "auth.finish",
                         {"session": start["session"], "m1": b64(b"\x00" * 32), "grant": "", "mac": ""})
        error = self.refused("AUTH_THROTTLED", self.begin)
        self.assertEqual(error.data["retry_at"], int(self.clock.t) + login.WAIT_S)
        self.assertEqual(self.login.status()["retry_at"], int(self.clock.t) + login.WAIT_S)
        self.clock.t += login.WAIT_S
        self.sign_in()

    def test_full(self):
        self.set()
        first = self.sign_in("first")
        for i in range(login.ACCOUNTS - 1):
            self.sign_in(f"phone {i}")
        start = self.begin()
        client = self.proof(start)
        grant = b64(json.dumps({"kind": "device", "name": "one more", "key_hash": key_line(b"k")}).encode())
        error = self.refused("AUTH_FULL", self.anteroom, "auth.finish",
                             {"session": start["session"], "m1": b64(client.m1), "grant": grant,
                              "mac": box.grant_mac(client.K, start["session"], grant)})
        self.assertTrue(client.check_m2(box.unb64(error.data["m2"])))
        self.assertEqual(len(error.data["devices"]), login.ACCOUNTS)
        self.assertNotIn("key_hash", json.dumps(error.data))
        result = self.sign_in("one more", replace=first["device_id"])
        users = [a["user"] for a in self.login.accounts()]
        self.assertIn(result["user"], users)
        self.assertNotIn(first["user"], users)


class Session(Base):
    def test_devices_and_logout(self):
        self.set()
        one = self.sign_in("one")["user"]
        two = self.sign_in("two")["user"]
        devices = self.login.session("auth.devices", {}, one)["devices"]
        self.assertEqual({d["name"]: d["self"] for d in devices}, {"one": True, "two": False})
        self.assertNotIn("key_hash", json.dumps(devices))
        self.login.session("auth.logout", {}, one)
        self.assertEqual(self.world.accounts, [two])

    def test_last_seen_from_the_sign_in_and_each_call(self):
        self.set()
        start = int(self.clock.t)
        one = self.sign_in("one")["user"]
        self.clock.t += 600
        two = self.sign_in("two")["user"]
        self.clock.t += 615
        devices = self.login.session("auth.devices", {}, two)["devices"]
        self.assertEqual({d["name"]: d["last_seen"] for d in devices}, {"one": start, "two": start + 1200})
        self.clock.t += 600
        devices = self.login.session("auth.devices", {}, one)["devices"]
        self.assertEqual({d["name"]: d["last_seen"] for d in devices}, {"one": start + 1800, "two": start + 1200})

    def test_unknown_user(self):
        self.set()
        self.refused("AUTH_EXPIRED", self.login.session, "auth.devices", {}, "d-0123456789")

    def test_confirmed_call(self):
        self.set()
        user = self.sign_in()["user"]
        session, keys = self.confirm(user)
        seen = []
        answer = self.confirmed(user, session, keys, 1, "host.ssh", {"on": True},
                                call=lambda m, p, u: seen.append((m, p, u)) or {"ok": 1})
        self.assertEqual(answer, {"result": {"ok": 1}})
        self.assertEqual(seen, [("host.ssh", {"on": True}, user)])

    def test_replay(self):
        self.set()
        user = self.sign_in()["user"]
        session, keys = self.confirm(user)
        self.confirmed(user, session, keys, 2, "host.ssh")
        self.refused("AUTH_REPLAY", self.confirmed, user, session, keys, 2, "host.ssh")
        self.refused("AUTH_REPLAY", self.confirmed, user, session, keys, 1, "host.ssh")
        self.confirmed(user, session, keys, 3, "host.ssh")

    def test_box_of_another_session(self):
        self.set()
        user = self.sign_in()["user"]
        session, keys = self.confirm(user)
        other, _ = self.confirm(user)
        sealed = box.seal(keys.call, "call", session, 1, {"method": "host.ssh", "params": {}})
        self.refused("INVALID", self.login.session, "auth.confirmed", {"session": other, "n": 1, "box": sealed}, user)

    def test_confirmation_of_another_account(self):
        self.set()
        one = self.sign_in("one")["user"]
        two = self.sign_in("two")["user"]
        session, keys = self.confirm(one)
        self.refused("AUTH_EXPIRED", self.confirmed, two, session, keys, 1, "host.ssh")

    def test_confirmation_expires(self):
        self.set()
        user = self.sign_in()["user"]
        session, keys = self.confirm(user)
        self.clock.t += login.CONFIRM_S + 1
        self.refused("AUTH_EXPIRED", self.confirmed, user, session, keys, 1, "host.ssh")

    def test_error_inside_the_box(self):
        self.set()
        user = self.sign_in()["user"]
        session, keys = self.confirm(user)
        answer = self.confirmed(user, session, keys, 1, "auth.revoke", {"id": "nobody0000"})
        self.assertEqual(answer["error"]["data"]["reason"], "INVALID")

    def test_revoke_and_its_confirmations(self):
        self.set()
        one = self.sign_in("one")
        two = self.sign_in("two")["user"]
        s_one, k_one = self.confirm(one["user"])
        session, keys = self.confirm(two)
        self.confirmed(two, session, keys, 1, "auth.revoke", {"id": one["device_id"]})
        self.assertEqual(self.world.accounts, [two])
        self.assertIn("AUTH_DEVICE_REVOKED", self.world.types())
        self.refused("AUTH_EXPIRED", self.confirmed, one["user"], s_one, k_one, 1, "host.ssh")

    def test_a_full_disk_leaves_nobody_in_whom_the_list_dropped(self):
        for method in ("auth.revoke", "auth.change_password"):
            self.login = self.make()
            self.set()
            one = self.sign_in("one")
            two = self.sign_in("two")["user"]
            session, keys = self.confirm(two)
            save, self.login._save = self.login._save, lambda: (_ for _ in ()).throw(OSError("full"))
            params = {"id": one["device_id"], "keep_devices": False, "salt": b64(self.salt),
                      "verifier": b64(self.verifier), "kdf": KDF}
            with self.assertRaises(OSError):
                self.confirmed(two, session, keys, 1, method, params)
            self.assertEqual(self.world.accounts, [two])
            self.login.settle()
            self.assertTrue(self.login.due())
            self.login._save = save
            self.login.settle()
            self.assertFalse(self.login.due())
            self.assertEqual([a["user"] for a in self.make().accounts()], [two])
            os.remove(self.path)

    def test_confirm_throttle_is_per_account(self):
        self.set()
        one = self.sign_in("one")["user"]
        two = self.sign_in("two")["user"]
        for _ in range(login.TRIES):
            start = self.begin("auth.confirm_start", one)
            self.refused("AUTH_FAILED", self.login.session, "auth.confirm_finish",
                         {"session": start["session"], "m1": b64(b"\x00" * 32)}, one)
        self.refused("AUTH_THROTTLED", self.begin, "auth.confirm_start", one)
        self.confirm(two)
        self.sign_in("three")

    def test_change_password(self):
        self.set()
        me = self.sign_in("me")["user"]
        other = self.sign_in("other")["user"]
        session, keys = self.confirm(me)
        salt = secrets.token_bytes(16)
        x = srp.password_x("another long password", salt, KDF["n"], 8, 1)
        params = {"salt": b64(salt), "verifier": b64(srp.PROFILE.pad(srp.PROFILE.verifier(x))), "kdf": KDF,
                  "keep_devices": False}
        self.confirmed(me, session, keys, 1, "auth.change_password", params)
        self.assertEqual(self.world.accounts, [me])
        self.assertNotIn(other, self.world.accounts)
        self.assertRaises(login.AuthRefused, self.sign_in, "again")

    def test_disarm(self):
        self.set()
        user = self.sign_in()["user"]
        session, keys = self.confirm(user)
        answer = self.confirmed(user, session, keys, 1, "auth.disarm")
        self.assertEqual(answer["result"], {"state": "set", "busy": "disarming"})
        self.assertEqual(self.login.status()["busy"], "disarming")
        self.login.switched(True)
        status = self.login.status()
        self.assertEqual(status["state"], "open")
        self.assertEqual(self.login.accounts(), [])
        self.assertIn("AUTH_DISARMED", self.world.types())
        self.assertEqual(self.make().status()["state"], "open")

    def test_disarm_failed(self):
        self.set()
        user = self.sign_in()["user"]
        session, keys = self.confirm(user)
        self.confirmed(user, session, keys, 1, "auth.disarm")
        self.login.switched(False, "the broker did not come back")
        status = self.login.status()
        self.assertEqual(status["state"], "set")
        self.assertEqual(status["failure"]["reason"], "DISARMING_FAILED")
        self.assertEqual([a["user"] for a in self.login.accounts()], [user])

    def test_disarm_only_at_rest(self):
        self.set()
        user = self.sign_in()["user"]
        session, keys = self.confirm(user)
        self.world.rest = "the mower mows"
        answer = self.confirmed(user, session, keys, 1, "auth.disarm")
        self.assertEqual(answer["error"]["data"]["reason"], "AUTH_NOT_AT_REST")


class BrokerFiles(Base):
    def test_password_lines(self):
        self.set()
        user = self.sign_in()["user"]
        lines = login.password_file(self.login.accounts())
        self.assertRegex(lines, rf"^{user}:\$7\$1\$")

    def test_rights(self):
        self.set()
        device = self.sign_in()["user"]
        session, keys = self.confirm(device)
        ha = self.confirmed(device, session, keys, 1, "auth.grant_ha",
                            {"name": "Home", "key_hash": key_line(b"k")})["result"]["user"]
        acl = login.rights_file(self.login.accounts(), ["robot_state/#", "events/json"])
        self.assertNotIn("deny", acl)
        self.assertNotIn("read #", acl)
        blocks = {block.splitlines()[0]: block for block in acl.split("\n\n")}
        anonymous = acl.split("\nuser ")[0]
        self.assertIn("topic read mowbite/auth/status", anonymous)
        self.assertIn("topic write mowbite/auth/request", anonymous)
        self.assertIn("pattern read mowbite/auth/response/%c", anonymous)
        self.assertIn("pattern write mowbite/auth/session/%u", anonymous)
        self.assertNotIn("robot_state", anonymous)
        self.assertNotIn("rpc/request", anonymous)
        dev = blocks[f"user {device}"]
        for line in ("topic read robot_state/#", "topic read events/json", "topic write rpc/request",
                     "topic write action", "topic write teleop", "topic read mowbite/auth/status"):
            self.assertIn(line, dev)
        self.assertNotIn("topic read rpc/request", dev)
        self.assertNotIn("teleop", blocks[f"user {ha}"])
        self.assertIn("topic write rpc/request", blocks[f"user {ha}"])
        # The branch of the app only for the device itself; Home Assistant has none.
        self.assertIn(f"topic write rpc/app/{device}/request", dev)
        self.assertIn(f"topic read rpc/app/{device}/response/#", dev)
        self.assertNotIn("rpc/app/", blocks[f"user {ha}"])
        self.assertNotIn("rpc/app/", anonymous)

    def test_rights_refuse_a_wildcard_into_the_requests(self):
        for topics in (["#"], ["rpc/#"], ["+/request"], ["mowbite/#"], ["mowbite/auth/+"], ["mowbite/stop"],
                       ["mowbite/+"], ["mowbite/host/#"], ["rpc/app/#"], ["rpc/app/+/response/#"]):
            with self.subTest(topics=topics):
                self.assertRaises(ValueError, login.rights_file, [], topics)


class Tls(Base):
    """What the login says of the encrypted door, and what a device may do only there."""

    TLS = {"port": 8443, "pin": "p" * 43}

    def setUp(self):
        self.door = dict(self.TLS)
        super().setUp()

    def make(self):
        made = super().make()
        made.tls = lambda: self.door
        return made

    def over(self, method, params, user, way=login.TLS):
        return self.login.session(method, params, user, way=way)

    def boxed(self, user, method, params, way=login.TLS):
        session, keys = self.confirm(user, way)
        sealed = box.seal(keys.call, "call", session, 1, {"method": method, "params": params})
        answer = self.over("auth.confirmed", {"session": session, "n": 1, "box": sealed}, user, way)
        return box.open_box(keys.result, "result", session, 1, answer["box"])

    def listed(self, user):
        return next(d for d in self.over("auth.devices", {}, user, login.AWAY)["devices"] if d["self"])

    def pinned(self):
        self.set()
        user = self.sign_in()["user"]
        self.over("auth.link", {"kind": "pinned"}, user)
        return user

    def test_the_vectors(self):
        with open(os.path.join(HERE, "tls_vectors.json")) as f:
            v = json.load(f)
        K, tls = bytes.fromhex(v["K_hex"]), {"port": 8443, "pin": v["pin"]}
        self.assertEqual(box.tls_mac(K, v["session"], tls), v["tls_mac"])
        self.assertEqual(box.tls_mac(K, v["session"], None), v["tls_mac_none"])
        line = key_line(v["device_key"].encode(), box.unb64(v["salt"]))
        digest = box.key_parts(line)[2]
        self.assertEqual(box.tls_proof(digest, v["mower_id"], v["user"], v["nonce"], tls), v["tls_proof"])
        self.assertEqual(box.tls_proof(digest, v["mower_id"], v["user"], v["nonce"], None), v["tls_proof_none"])

    def test_a_sign_in_vouches_for_the_door(self):
        self.set()
        for door in (dict(self.TLS), None):
            self.door = door
            start = self.begin()
            client = self.proof(start)
            grant = b64(json.dumps({"kind": "device", "name": "Phone", "key_hash": key_line(b"k")}).encode())
            answer = self.anteroom("auth.finish", {"session": start["session"], "m1": b64(client.m1), "grant": grant,
                                                   "mac": box.grant_mac(client.K, start["session"], grant)})
            self.assertEqual((answer["tls"], self.login.status()["tls"]), (door, door))
            said = f"mowbite-auth-1 tls {start['session']} " + (f"8443 {'p' * 43}" if door else "0 -")
            self.assertEqual(answer["tls_mac"], b64(hmac.new(client.K, said.encode(), hashlib.sha256).digest()))

    # Also for Home Assistant; an account that is not there is answered alike.
    def test_the_proof_vouches_for_the_door(self):
        self.set()
        nonce, key = b64(secrets.token_bytes(32)), b"key"
        for kind in ("device", "ha"):
            user = login.user_of(self.login._add(kind, "One", key_line(key)))
            other = user[:-10] + "abcdefghij"
            for door in (dict(self.TLS), None):
                self.door = door
                for who, right in ((user, True), (other, False)):
                    with self.subTest(who=who, door=door):
                        answer = self.anteroom("auth.mower_proof", {"user": who, "nonce": nonce})
                        self.assertEqual(sorted(answer), ["proof", "rounds", "salt", "tls", "tls_proof"])
                        self.assertEqual(answer["tls"], door)
                        digest = hashlib.pbkdf2_hmac("sha512", key, box.unb64(answer["salt"]), 1)
                        said = (f"mowbite-auth-1 mower-tls {self.login.mower_id} {who} {nonce} " +
                                (f"8443 {'p' * 43}" if door else "0 -"))
                        self.assertEqual(answer["tls_proof"] ==
                                         b64(hmac.new(digest, said.encode(), hashlib.sha256).digest()), right)

    def test_a_new_key_is_on_the_disk_before_the_answer(self):
        self.set()
        user = self.sign_in()["user"]
        given = []
        self.login.apply_accounts = lambda accounts: given.append(accounts[0]["key_hash"])
        new = key_line(b"new", b"another salt")
        self.assertEqual(self.over("auth.rekey", {"key_hash": new}, user), {})
        with open(self.path) as f:
            self.assertEqual(json.load(f)["accounts"][0]["key_hash"], new)
        # The broker takes it after the answer, once.
        self.assertEqual((given, self.login.due()), ([], True))
        self.login.settle()
        self.assertEqual((given, self.login.due()), ([new], False))
        # The answer was lost: the same again.
        self.assertEqual(self.over("auth.rekey", {"key_hash": new}, user), {})
        self.assertEqual((given, self.login.due()), ([new], False))
        self.assertEqual(self.listed(user)["name"], "Phone")
        self.assertEqual(self.login.status()["retry_at"], None)

    def test_a_new_key_the_broker_did_not_take_comes_with_the_next_tick(self):
        self.set()
        user = self.sign_in()["user"]
        self.world.broker_fails = True
        self.over("auth.rekey", {"key_hash": key_line(b"new")}, user)
        self.login.settle()
        self.assertTrue(self.login.due())
        self.world.broker_fails = False
        self.login.tick()
        self.assertFalse(self.login.due())

    def test_a_new_key_that_cannot_be_kept_changes_nothing(self):
        self.set()
        user = self.sign_in()["user"]
        was = self.login.accounts()
        save, self.login._save = self.login._save, lambda: (_ for _ in ()).throw(OSError("full"))
        with self.assertRaises(OSError):
            self.over("auth.rekey", {"key_hash": key_line(b"new")}, user)
        self.login._save = save
        self.assertEqual((self.login.accounts(), self.login.due()), (was, False))

    def test_a_new_key_only_over_the_door_and_for_the_own_account(self):
        self.set()
        user = self.sign_in()["user"]
        was = self.login.accounts()
        for way in (login.HOME, login.AWAY):
            for method, params in (("auth.rekey", {"key_hash": key_line(b"new")}), ("auth.link", {"kind": "pinned"})):
                self.assertEqual(self.refused("INVALID", self.over, method, params, user, way).code, login.NOT_FOUND)
        for value in (None, "", "x", key_line(b"new") + "\n"):
            self.refused("INVALID", self.over, "auth.rekey", {"key_hash": value}, user)
        self.refused("AUTH_EXPIRED", self.over, "auth.rekey", {"key_hash": key_line(b"new")}, "d-abcdefghij")
        self.assertEqual(self.login.accounts(), was)

    # While the login is open anyone may write the topics of the door.
    def test_nobody_has_an_account_while_the_login_is_open(self):
        for method, params in (("auth.rekey", {"key_hash": key_line(b"new")}), ("auth.link", {"kind": "pinned"}),
                               ("auth.devices", {})):
            self.refused("AUTH_EXPIRED", self.over, method, params, "d-abcdefghij")

    def test_how_a_device_checks_the_mower(self):
        self.set()
        user = self.sign_in()["user"]
        self.assertIsNone(self.listed(user)["link"])
        for kind in ("browser", "pinned"):
            self.assertEqual(self.over("auth.link", {"kind": kind}, user), {})
            self.assertEqual(self.listed(user)["link"], kind)
        for kind in (None, "", "x", ["pinned"]):
            self.refused("INVALID", self.over, "auth.link", {"kind": kind}, user)
        self.login = self.make()
        # The tunnel is no open connection; one at home is.
        self.assertEqual(self.listed(user)["link"], "pinned")
        self.over("auth.devices", {}, user)
        self.assertEqual(self.listed(user)["link"], "pinned")
        self.over("auth.devices", {}, user, login.HOME)
        self.assertIsNone(self.listed(user)["link"])

    def test_only_encrypted(self):
        user = self.pinned()
        answer = self.boxed(user, "auth.tls_only", {"on": True})
        self.assertTrue(answer["result"]["tls_only"])
        self.login = self.make()
        self.assertTrue(self.login.tls_only())
        # A mower whose door is gone takes its devices as before; back with the door.
        self.door = None
        self.assertEqual((self.login.tls_only(), self.login.status()["tls_only"]), (False, False))
        self.door = dict(self.TLS)
        self.assertTrue(self.login.tls_only())
        self.assertFalse(self.boxed(user, "auth.tls_only", {"on": False})["result"]["tls_only"])

    def test_only_encrypted_that_cannot_be_kept_changes_nothing(self):
        user = self.pinned()
        save, self.login._save = self.login._save, lambda: (_ for _ in ()).throw(OSError("full"))
        with self.assertRaises(OSError):
            self.boxed(user, "auth.tls_only", {"on": True})
        self.login._save = save
        self.assertFalse(self.login.tls_only())
        self.assertEqual(self.boxed(user, "auth.tls_only", {"on": True})["result"], {"tls_only": True})

    def test_only_encrypted_needs_a_device_that_checks_the_key(self):
        self.set()
        user = self.sign_in()["user"]
        for link in (None, "browser"):
            if link:
                self.over("auth.link", {"kind": link}, user)
            self.assertEqual(self.boxed(user, "auth.tls_only", {"on": True})["error"]["data"]["reason"], "TLS_NEEDED")
        self.over("auth.link", {"kind": "pinned"}, user)
        self.assertEqual(self.boxed(user, "auth.tls_only", {"on": True}, login.AWAY)["error"]["data"]["reason"],
                         "TLS_NEEDED")
        for on in (None, 1, "true"):
            self.assertEqual(self.boxed(user, "auth.tls_only", {"on": on})["error"]["data"]["reason"], "INVALID")
        # Not without the box.
        self.assertEqual(self.refused("INVALID", self.over, "auth.tls_only", {"on": True}, user).code, login.NOT_FOUND)
        self.assertFalse(self.login.tls_only())

    def test_only_encrypted_ends_at_the_mower(self):
        user = self.pinned()
        self.assertTrue(self.boxed(user, "auth.tls_only", {"on": True})["result"]["tls_only"])
        s = self.window()
        self.anteroom("auth.set_password", self.password_params(s))
        self.assertFalse(self.login.tls_only())
        user = self.sign_in()["user"]
        self.over("auth.link", {"kind": "pinned"}, user)
        self.assertTrue(self.boxed(user, "auth.tls_only", {"on": True})["result"]["tls_only"])
        self.assertEqual(self.boxed(user, "auth.disarm", {})["result"]["busy"], "disarming")
        self.login.switched(True)
        self.assertFalse(self.login.tls_only())
        self.arm()
        self.anteroom("auth.set_password", self.password_params(self.window_s))
        self.assertFalse(self.login.tls_only())


if __name__ == "__main__":
    unittest.main()
