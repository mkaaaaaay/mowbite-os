"""The box of confirmed calls and the MAC of a grant, against box_vectors.json.

  python3 -I host/test/test_box.py   (needs python3-cryptography)
"""
import base64
import hashlib
import json
import os
import sys
import unittest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from mowbite_host import box, srp  # noqa: E402

with open(os.path.join(HERE, "box_vectors.json")) as f:
    VECTORS = json.load(f)


def unb64(text):
    return base64.urlsafe_b64decode(text + "=" * (-len(text) % 4))


class Hkdf(unittest.TestCase):
    def test_rfc_5869_case_3(self):
        # RFC 5869, A.3: SHA-256, empty salt and info, which the keys of the box use but for the info.
        ikm = bytes([0x0b]) * 22
        okm = ("8da4e775a563c18f715f802a063c5a31b8a11f5c5ee1879ec3454e5f3c738d2d"
               "9d201395faa4b61a96c8")
        self.assertEqual(box.hkdf(ikm, b"", 42).hex(), okm)


class Vectors(unittest.TestCase):
    def test_keys(self):
        for v in VECTORS["ok"]:
            with self.subTest(v["name"]):
                keys = box.keys(unb64(v["K"]))
                self.assertEqual(box.b64(keys.call), v["K_call"])
                self.assertEqual(box.b64(keys.result), v["K_result"])

    def test_seal_and_open(self):
        for v in VECTORS["ok"]:
            with self.subTest(v["name"]):
                keys = box.keys(unb64(v["K"]))
                key = keys.call if v["kind"] == "call" else keys.result
                sealed = box.seal(key, v["kind"], v["session"], v["n"], v["plain"], unb64(v["nonce"]))
                self.assertEqual(sealed, v["box"])
                self.assertEqual(box.open_box(key, v["kind"], v["session"], v["n"], v["box"]), v["plain"])

    def test_grant_mac(self):
        g = VECTORS["grant"]
        K = unb64(g["K"])
        self.assertEqual(box.grant_mac(K, g["session"], g["grant"]), g["mac"])
        self.assertTrue(box.grant_ok(K, g["session"], g["grant"], g["mac"]))

    def test_key_hash(self):
        # The line was taken by eclipse-mosquitto 2.0.18 with the key as password, and refused with one more letter.
        k = VECTORS["key_hash"]
        self.assertEqual(len(k["key"]), 43)
        salt = base64.b64decode(k["salt"])
        digest = hashlib.pbkdf2_hmac("sha512", k["key"].encode(), salt, 1, 64)
        self.assertEqual("$7$1$" + k["salt"] + "$" + base64.b64encode(digest).decode(), k["line"])
        box.check_key_hash(k["line"])

    def test_key_hash_refusals(self):
        line = VECTORS["key_hash"]["line"]
        _, _, _, salt, digest = line.split("$")
        for name, bad in (("101 rounds", line.replace("$7$1$", "$7$101$")), ("6", line.replace("$7$", "$6$")),
                          ("salt short", "$7$1$" + salt[1:] + "$" + digest), ("no padding", line[:-2]),
                          ("urlsafe", line.replace("+", "-").replace("/", "_") if "+" in line or "/" in line else 3),
                          ("colon", line + ":"), ("newline", line + "\n"), ("empty", ""), ("none", None)):
            with self.subTest(name), self.assertRaises(srp.Refused):
                box.check_key_hash(bad)

    def test_refusals(self):
        self.assertTrue(VECTORS["refuse"])
        for v in VECTORS["refuse"]:
            with self.subTest(v["name"]):
                K = unb64(v["K"])
                if "grant" in v:
                    self.assertFalse(box.grant_ok(K, v["session"], v["grant"], v["mac"]))
                    continue
                keys = box.keys(K)
                key = keys.call if v["key"] == "call" else keys.result
                with self.assertRaises(srp.Refused):
                    box.open_box(key, v["kind"], v["session"], v["n"], v["box"])


class Box(unittest.TestCase):
    def setUp(self):
        self.keys = box.keys(b"k" * 32)

    def test_fresh_nonce(self):
        a = box.seal(self.keys.call, "call", "s", 1, {"method": "host.ssh", "params": {}})
        b = box.seal(self.keys.call, "call", "s", 1, {"method": "host.ssh", "params": {}})
        self.assertNotEqual(a[:16], b[:16])

    def test_two_keys(self):
        self.assertNotEqual(self.keys.call, self.keys.result)
        sealed = box.seal(self.keys.call, "call", "s", 1, {"x": 1})
        with self.assertRaises(srp.Refused):
            box.open_box(self.keys.result, "call", "s", 1, sealed)

    def test_bound_to_session_number_and_direction(self):
        sealed = box.seal(self.keys.call, "call", "s", 4, {"x": 1})
        for kind, session, n in (("result", "s", 4), ("call", "t", 4), ("call", "s", 5)):
            with self.subTest(kind=kind, session=session, n=n), self.assertRaises(srp.Refused):
                box.open_box(self.keys.call, kind, session, n, sealed)

    def test_bad_shapes(self):
        for sealed in ("", "AAAA", box.b64(b"\0" * 27), "not base64 !", 5, None):
            with self.subTest(sealed), self.assertRaises(srp.Refused):
                box.open_box(self.keys.call, "call", "s", 1, sealed)

    def test_not_json_inside(self):
        nonce = b"\1" * 12
        raw = box.aead(self.keys.call).encrypt(nonce, b"\xff not json", box.aad("call", "s", 1))
        with self.assertRaises(srp.Refused):
            box.open_box(self.keys.call, "call", "s", 1, box.b64(nonce + raw))

    def test_grant_mac_is_over_the_bytes(self):
        K = b"q" * 32
        mac = box.grant_mac(K, "s", "eyJhIjoxfQ")
        self.assertFalse(box.grant_ok(K, "s", "eyJhIjogMX0", mac))
        for bad in ("", None, 3, mac[:-1]):
            self.assertFalse(box.grant_ok(K, "s", "eyJhIjoxfQ", bad))


if __name__ == "__main__":
    unittest.main()
