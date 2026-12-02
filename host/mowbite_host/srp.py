"""SRP-6a as RFC 5054 names it, in the profile of the login: 2048-bit group, g 2, SHA-256, x from scrypt.

Numbers on the wire are big-endian and padded to the size of N; the host takes A only in exactly that length and in
1..N-1, the client B likewise, both stop at u = 0. A verifier must lie in 2..N-1: v = 1 = g^0 would let in anyone
who sends x = 0. A session takes one m1, right or wrong. Python's pow is not constant
time; the secret exponents are fresh for every session, the verifier lives only on the host.
"""
import hashlib
import hmac
import secrets
import unicodedata

KDF_N = (2 ** 14, 2 ** 15, 2 ** 16)
KDF_R = 8
KDF_P = 1
X_BYTES = 32


class Refused(Exception):
    pass


class Group:
    def __init__(self, N, g, hash):
        self.N = N
        self.g = g
        self.hash = hash
        self.size = (N.bit_length() + 7) // 8
        self.k = self.number_of(self.pad(N), self.pad(g))

    def pad(self, n):
        return n.to_bytes(self.size, "big")

    def digest(self, *parts):
        return self.hash(b"".join(parts)).digest()

    def number_of(self, *parts):
        return int.from_bytes(self.digest(*parts), "big")

    def element(self, raw):
        """A or B off the wire: exactly the size of N, 1..N-1."""
        if not isinstance(raw, bytes) or len(raw) != self.size:
            raise Refused("length")
        n = int.from_bytes(raw, "big")
        if not 0 < n < self.N:
            raise Refused("range")
        return n

    def verifier_of(self, raw):
        """A verifier off the wire: exactly the size of N, 2..N-1."""
        v = self.element(raw)
        if v == 1:
            raise Refused("verifier")
        return v

    def verifier(self, x):
        return pow(self.g, x, self.N)

    def public_a(self, a):
        return pow(self.g, a, self.N)

    def public_b(self, v, b):
        return (self.k * v + pow(self.g, b, self.N)) % self.N

    def scramble(self, A, B):
        return self.number_of(self.pad(A), self.pad(B))

    def server_secret(self, A, B, v, b):
        return pow(A * pow(v, self.scramble(A, B), self.N), b, self.N)

    def client_secret(self, x, a, A, B):
        base = (B - self.k * pow(self.g, x, self.N)) % self.N
        return pow(base, a + self.scramble(A, B) * x, self.N)

    def proofs(self, A, B, S):
        K = self.digest(self.pad(S))
        m1 = self.digest(self.pad(A), self.pad(B), K)
        return K, m1, self.digest(self.pad(A), m1, K)

    def server_session(self, A_raw, v, b):
        return ServerSession(self, A_raw, v, b)

    def client_session(self, x, a, B_raw):
        return ClientSession(self, x, a, B_raw)


class ServerSession:
    """The host's half: B to send, then one check of m1 that yields m2."""

    def __init__(self, group, A_raw, v, b):
        if not 1 < v < group.N:
            raise Refused("verifier")
        A = group.element(A_raw)
        B = group.public_b(v, b)
        if B == 0 or group.scramble(A, B) == 0:
            raise Refused("u")
        self.B = group.pad(B)
        self.K, self._m1, self._m2 = group.proofs(A, B, group.server_secret(A, B, v, b))
        self._used = False

    def check_m1(self, m1):
        if self._used:
            raise Refused("used")
        self._used = True
        if not isinstance(m1, bytes) or not hmac.compare_digest(m1, self._m1):
            raise Refused("m1")
        return self._m2


class ClientSession:
    """The device's half, here for the vectors and the tests: A and m1 to send, then the check of m2."""

    def __init__(self, group, x, a, B_raw):
        B = group.element(B_raw)
        A = group.public_a(a)
        if group.scramble(A, B) == 0:
            raise Refused("u")
        self.A = group.pad(A)
        self.K, self.m1, self._m2 = group.proofs(A, B, group.client_secret(x, a, A, B))

    def check_m2(self, m2):
        return isinstance(m2, bytes) and hmac.compare_digest(m2, self._m2)


def check_kdf(kdf):
    """The scrypt costs the password was set with: n 2^14..2^16, r 8, p 1, nothing else."""
    if not isinstance(kdf, dict) or kdf.get("name") != "scrypt":
        raise Refused("kdf")
    n, r, p = kdf.get("n"), kdf.get("r"), kdf.get("p")
    if any(type(value) is not int for value in (n, r, p)) or n not in KDF_N or r != KDF_R or p != KDF_P:
        raise Refused("kdf")
    return n, r, p


def password_x(password, salt, n, r, p):
    check_kdf({"name": "scrypt", "n": n, "r": r, "p": p})
    data = unicodedata.normalize("NFKC", password).encode()
    raw = hashlib.scrypt(data, salt=salt, n=n, r=r, p=p, maxmem=128 * r * (n + p + 2) + 2 ** 20, dklen=X_BYTES)
    return int.from_bytes(raw, "big")


def secret():
    """A fresh secret exponent a or b: 32 random bytes, never 0."""
    while True:
        n = secrets.randbits(256)
        if n:
            return n


PROFILE = Group(int(
    "AC6BDB41324A9A9BF166DE5E1389582FAF72B6651987EE07FC3192943DB56050A37329CBB4A099ED8193E0757767A13DD52312AB4B03310D"
    "CD7F48A9DA04FD50E8083969EDB767B0CF6095179A163AB3661A05FBD5FAAAE82918A9962F0B93B855F97993EC975EEAA80D740ADBF4FF74"
    "7359D041D5C33EA71D281E446B14773BCA97B43A23FB801676BD207A436C6481F1D2B9078717461A5B9D32E688F87748544523B524B0D57D"
    "5EA77A2775D2ECFA032CFBDBF52FB3786160279004E57AE6AF874E7303CE53299CCC041C7BC308D82A5698F3A8D0C38271AE35F8E9DBFBB6"
    "94B5C803D89F7AE435DE236D525F54759B65E372FCD68EF20FA7111F9E4AFF73", 16), 2, hashlib.sha256)
