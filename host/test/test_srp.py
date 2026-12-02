"""SRP-6a of the login: the arithmetic against RFC 5054 appendix B, the profile against srp_vectors.json.

  python3 -I host/test/test_srp.py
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
from mowbite_host import srp  # noqa: E402


def num(text):
    return int("".join(text.split()), 16)


# RFC 5054, appendix A (1024-bit group) and appendix B, which hashes with SHA-1.
RFC_N = num("""EEAF0AB9 ADB38DD6 9C33F80A FA8FC5E8 60726187 75FF3C0B 9EA2314C 9C256576 D674DF74 96EA81D3 383B4813
D692C6E0 E0D5D8E2 50B98BE4 8E495C1D 6089DAD1 5DC7D7B4 6154D6B6 CE8EF4AD 69B15D49 82559B29 7BCF1885 C529F566
660E57EC 68EDBC3C 05726CC0 2FD4CBF4 976EAA9A FD5138FE 8376435B 9FC61D2F C0EB06E3""")
RFC_SALT = bytes.fromhex("BEB25379D1A8581EB5A727673A2441EE")
RFC = {
    "k": num("7556AA04 5AEF2CDD 07ABAF0F 665C3E81 8913186F"),
    "x": num("94B7555A ABE9127C C58CCF49 93DB6CF8 4D16C124"),
    "v": num("""7E273DE8 696FFC4F 4E337D05 B4B375BE B0DDE156 9E8FA00A 9886D812 9BADA1F1 822223CA 1A605B53 0E379BA4
729FDC59 F105B478 7E5186F5 C671085A 1447B52A 48CF1970 B4FB6F84 00BBF4CE BFBB1681 52E08AB5 EA53D15C 1AFF87B2
B9DA6E04 E058AD51 CC72BFC9 033B564E 26480D78 E955A5E2 9E7AB245 DB2BE315 E2099AFB"""),
    "a": num("60975527 035CF2AD 1989806F 0407210B C81EDC04 E2762A56 AFD529DD DA2D4393"),
    "b": num("E487CB59 D31AC550 471E81F0 0F6928E0 1DDA08E9 74A004F4 9E61F5D1 05284D20"),
    "A": num("""61D5E490 F6F1B795 47B0704C 436F523D D0E560F0 C64115BB 72557EC4 4352E890 3211C046 92272D8B 2D1A5358
A2CF1B6E 0BFCF99F 921530EC 8E393561 79EAE45E 42BA92AE ACED8251 71E1E8B9 AF6D9C03 E1327F44 BE087EF0 6530E69F
66615261 EEF54073 CA11CF58 58F0EDFD FE15EFEA B349EF5D 76988A36 72FAC47B 0769447B"""),
    "B": num("""BD0C6151 2C692C0C B6D041FA 01BB152D 4916A1E7 7AF46AE1 05393011 BAF38964 DC46A067 0DD125B9 5A981652
236F99D9 B681CBF8 7837EC99 6C6DA044 53728610 D0C6DDB5 8B318885 D7D82C7F 8DEB75CE 7BD4FBAA 37089E6F 9C6059F3
88838E7A 00030B33 1EB76840 910440B1 B27AAEAE EB4012B7 D7665238 A8E3FB00 4B117B58"""),
    "u": num("CE38B959 3487DA98 554ED47D 70A7AE5F 462EF019"),
    "S": num("""B0DC82BA BCF30674 AE450C02 87745E79 90A3381F 63B387AA F271A10D 233861E3 59B48220 F7C4693C 9AE12B0A
6F67809F 0876E2D0 13800D6C 41BB59B6 D5979B5C 00A172B4 A2A5903A 0BDCAF8A 709585EB 2AFAFA8F 3499B200 210DCC1F
10EB3394 3CD67FC8 8A2F39A4 BE5BEC4E C0A3212D C346D7E4 74B29EDE 8A469FFE CA686E5A"""),
}
RFC_GROUP = srp.Group(RFC_N, 2, hashlib.sha1)

# RFC 5054, appendix A, 2048-bit group: the one of the profile.
N2048 = num("""AC6BDB41 324A9A9B F166DE5E 1389582F AF72B665 1987EE07 FC319294 3DB56050 A37329CB B4A099ED 8193E075
7767A13D D52312AB 4B03310D CD7F48A9 DA04FD50 E8083969 EDB767B0 CF609517 9A163AB3 661A05FB D5FAAAE8 2918A996
2F0B93B8 55F97993 EC975EEA A80D740A DBF4FF74 7359D041 D5C33EA7 1D281E44 6B14773B CA97B43A 23FB8016 76BD207A
436C6481 F1D2B907 8717461A 5B9D32E6 88F87748 544523B5 24B0D57D 5EA77A27 75D2ECFA 032CFBDB F52FB378 61602790
04E57AE6 AF874E73 03CE5329 9CCC041C 7BC308D8 2A5698F3 A8D0C382 71AE35F8 E9DBFBB6 94B5C803 D89F7AE4 35DE236D
525F5475 9B65E372 FCD68EF2 0FA7111F 9E4AFF73""")

with open(os.path.join(HERE, "srp_vectors.json")) as f:
    VECTORS = json.load(f)


def b64(data):
    return base64.urlsafe_b64encode(data).rstrip(b"=").decode()


def unb64(text):
    return base64.urlsafe_b64decode(text + "=" * (-len(text) % 4))


class Rfc5054(unittest.TestCase):
    def test_appendix_b(self):
        g = RFC_GROUP
        inner = hashlib.sha1(b"alice:password123").digest()
        x = int.from_bytes(hashlib.sha1(RFC_SALT + inner).digest(), "big")
        self.assertEqual(x, RFC["x"])
        self.assertEqual(g.k, RFC["k"])
        self.assertEqual(g.verifier(x), RFC["v"])
        self.assertEqual(g.public_a(RFC["a"]), RFC["A"])
        self.assertEqual(g.public_b(RFC["v"], RFC["b"]), RFC["B"])
        self.assertEqual(g.scramble(RFC["A"], RFC["B"]), RFC["u"])
        self.assertEqual(g.server_secret(RFC["A"], RFC["B"], RFC["v"], RFC["b"]), RFC["S"])
        self.assertEqual(g.client_secret(x, RFC["a"], RFC["A"], RFC["B"]), RFC["S"])


class Profile(unittest.TestCase):
    def test_group_is_the_2048_bit_one_of_rfc_5054(self):
        self.assertEqual(srp.PROFILE.N, N2048)
        self.assertEqual(srp.PROFILE.g, 2)
        self.assertEqual(srp.PROFILE.size, 256)

    def test_vectors(self):
        g = srp.PROFILE
        self.assertTrue(VECTORS["ok"])
        for v in VECTORS["ok"]:
            with self.subTest(v["name"]):
                kdf = v["kdf"]
                salt = unb64(v["salt"])
                x = srp.password_x(v["password"], salt, kdf["n"], kdf["r"], kdf["p"])
                self.assertEqual(b64(x.to_bytes(32, "big")), v["x"])
                ver = g.verifier(x)
                self.assertEqual(b64(g.pad(ver)), v["verifier"])
                a, b = int.from_bytes(unb64(v["a"]), "big"), int.from_bytes(unb64(v["b"]), "big")
                A, B = g.public_a(a), g.public_b(ver, b)
                self.assertEqual(b64(g.pad(A)), v["A"])
                self.assertEqual(b64(g.pad(B)), v["B"])
                self.assertEqual(b64(g.scramble(A, B).to_bytes(32, "big")), v["u"])
                server = g.server_session(g.pad(A), ver, b)
                self.assertEqual(b64(server.K), v["K"])
                client = g.client_session(x, a, g.pad(B))
                self.assertEqual(client.K, server.K)
                self.assertEqual(b64(client.m1), v["m1"])
                m2 = server.check_m1(unb64(v["m1"]))
                self.assertEqual(b64(m2), v["m2"])
                self.assertTrue(client.check_m2(m2))

    def test_nfkc(self):
        same = [v for v in VECTORS["ok"] if v.get("same_x_as")]
        self.assertTrue(same)
        by_name = {v["name"]: v for v in VECTORS["ok"]}
        for v in same:
            self.assertNotEqual(v["password"], by_name[v["same_x_as"]]["password"])
            self.assertEqual(v["x"], by_name[v["same_x_as"]]["x"])


class Refusals(unittest.TestCase):
    """The host stops at a value that would let anyone in; the client at one that would give K away."""

    def setUp(self):
        self.g = srp.PROFILE
        self.x = srp.password_x("correct horse", b"s" * 16, 2 ** 14, 8, 1)
        self.v = self.g.verifier(self.x)

    def test_bad_a(self):
        g, N = self.g, self.g.N
        for name, A in (("0", b"\0" * 256), ("N", g.pad(N)), ("short", b"\1" * 255), ("long", b"\0" + g.pad(5)),
                        ("2N", (2 * N).to_bytes(257, "big")), ("above N", g.pad(N + 1)), ("ones", b"\xff" * 256)):
            with self.subTest(name), self.assertRaises(srp.Refused):
                g.server_session(A, self.v, 7)

    def test_refuse_vectors(self):
        self.assertTrue(VECTORS["refuse"])
        for v in VECTORS["refuse"]:
            with self.subTest(v["name"]), self.assertRaises(srp.Refused):
                if v["side"] == "host":
                    self.g.server_session(unb64(v["A"]), self.v, 7)
                else:
                    self.g.client_session(self.x, 9, unb64(v["B"]))

    def test_a_of_one_still_needs_the_password(self):
        session = self.g.server_session(self.g.pad(1), self.v, 12345)
        with self.assertRaises(srp.Refused):
            session.check_m1(b"\0" * 32)

    def test_bad_b(self):
        g, N = self.g, self.g.N
        for name, B in (("0", b"\0" * 256), ("N", g.pad(N)), ("above N", g.pad(N + 3)), ("short", b"\1" * 32)):
            with self.subTest(name), self.assertRaises(srp.Refused):
                g.client_session(self.x, 9, B)

    def test_wrong_m1(self):
        g = self.g
        a, b = 0x1234, 0x5678
        server = g.server_session(g.pad(g.public_a(a)), self.v, b)
        client = g.client_session(self.x + 1, a, g.pad(g.public_b(self.v, b)))
        for m1 in (client.m1, b"", b"\0" * 32, client.m1[:31]):
            with self.assertRaises(srp.Refused):
                server.check_m1(m1)

    def test_one_finish_per_session(self):
        g = self.g
        a, b = 0x1234, 0x5678
        server = g.server_session(g.pad(g.public_a(a)), self.v, b)
        client = g.client_session(self.x, a, g.pad(g.public_b(self.v, b)))
        with self.assertRaises(srp.Refused):
            server.check_m1(b"\0" * 32)
        with self.assertRaises(srp.Refused):
            server.check_m1(client.m1)

    def test_m2_once_and_right(self):
        g = self.g
        a, b = 0x1234, 0x5678
        server = g.server_session(g.pad(g.public_a(a)), self.v, b)
        client = g.client_session(self.x, a, g.pad(g.public_b(self.v, b)))
        m2 = server.check_m1(client.m1)
        with self.assertRaises(srp.Refused):
            server.check_m1(client.m1)
        self.assertFalse(client.check_m2(m2[:-1] + bytes([m2[-1] ^ 1])))

    def test_verifier_range(self):
        g = self.g
        for v in (0, 1, g.N, g.N + 1, -1):
            with self.subTest(v), self.assertRaises(srp.Refused):
                g.server_session(g.pad(g.public_a(3)), v, 5)

    def test_verifier_off_the_wire(self):
        g = self.g
        self.assertEqual(g.verifier_of(g.pad(self.v)), self.v)
        for v in VECTORS["refuse_verifier"]:
            with self.subTest(v["name"]), self.assertRaises(srp.Refused):
                g.verifier_of(unb64(v["verifier"]))

    def test_one_is_no_verifier(self):
        # g^0 = 1: with v = 1 anyone would log in with x = 0.
        g = self.g
        a, b = 0x1234, 0x5678
        with self.assertRaises(srp.Refused):
            g.server_session(g.pad(g.public_a(a)), g.verifier(0), b)

    def test_kdf_bounds(self):
        for n, r, p in ((2 ** 13, 8, 1), (2 ** 17, 8, 1), (3 * 2 ** 14, 8, 1), (2 ** 15, 4, 1), (2 ** 15, 8, 2)):
            with self.subTest(n=n, r=r, p=p), self.assertRaises(srp.Refused):
                srp.check_kdf({"name": "scrypt", "n": n, "r": r, "p": p})
        for kdf in ({"name": "pbkdf2", "n": 2 ** 15, "r": 8, "p": 1}, {"n": 2 ** 15, "r": 8, "p": 1},
                    {"name": "scrypt", "n": True, "r": 8, "p": 1}, {"name": "scrypt", "n": 2.0 ** 15, "r": 8, "p": 1}):
            with self.subTest(kdf), self.assertRaises(srp.Refused):
                srp.check_kdf(kdf)
        for n in (2 ** 14, 2 ** 15, 2 ** 16):
            srp.check_kdf({"name": "scrypt", "n": n, "r": 8, "p": 1})

    def test_secret_exponents_are_fresh(self):
        seen = {srp.secret() for _ in range(8)}
        self.assertEqual(len(seen), 8)
        self.assertTrue(all(0 < s < 2 ** 256 for s in seen))


if __name__ == "__main__":
    unittest.main()
