"""The box of a confirmed call and the MAC of a grant, both keyed by K of an SRP session, and the proof of the mower,
keyed by the hash of a key the broker keeps. Each of the two also vouches for the encrypted door of the mower: port and
pin of its key, "0 -" for none.

A call goes in with K_call, its answer comes back with K_result (HKDF-SHA256 of K, empty salt, 32 bytes each), so
neither side ever seals with the other's key. Each box is nonce 12 | ChaCha20-Poly1305 of the JSON, the nonce random
on both sides, the session and the number n bound in through the associated data.
"""
import base64
import collections
import hashlib
import hmac
import json
import os
import re

from cryptography.exceptions import InvalidTag
from cryptography.hazmat.primitives import hashes
from cryptography.hazmat.primitives.ciphers.aead import ChaCha20Poly1305
from cryptography.hazmat.primitives.kdf.hkdf import HKDF

from .srp import Refused

PREFIX = "mowbite-auth-1 "
NONCE = 12
B64 = re.compile("[A-Za-z0-9_-]*")
# The password line of the broker for a key of 32 random bytes: one round of PBKDF2-HMAC-SHA512, salt 12, hash 64.
KEY_HASH = re.compile(r"\$7\$1\$[A-Za-z0-9+/]{16}\$[A-Za-z0-9+/]{86}==")

Keys = collections.namedtuple("Keys", "call result")


def b64(data):
    return base64.urlsafe_b64encode(data).rstrip(b"=").decode()


def unb64(text):
    if not isinstance(text, str) or len(text) % 4 == 1 or not B64.fullmatch(text):
        raise Refused("b64")
    return base64.urlsafe_b64decode(text + "=" * (-len(text) % 4))


def hkdf(K, info, length=32):
    return HKDF(algorithm=hashes.SHA256(), length=length, salt=None, info=info).derive(K)


def keys(K):
    return Keys(hkdf(K, (PREFIX + "call").encode()), hkdf(K, (PREFIX + "result").encode()))


def aead(key):
    return ChaCha20Poly1305(key)


def aad(kind, session, n):
    return f"{PREFIX}{kind} {session} {n}".encode()


def seal(key, kind, session, n, value, nonce=None):
    nonce = os.urandom(NONCE) if nonce is None else nonce
    plain = json.dumps(value, ensure_ascii=False, separators=(",", ":")).encode()
    return b64(nonce + aead(key).encrypt(nonce, plain, aad(kind, session, n)))


def open_box(key, kind, session, n, sealed):
    raw = unb64(sealed)
    try:
        plain = aead(key).decrypt(raw[:NONCE], raw[NONCE:], aad(kind, session, n))
        return json.loads(plain.decode())
    except (InvalidTag, UnicodeDecodeError, ValueError):
        raise Refused("box") from None


def grant_mac(K, session, grant):
    return b64(hmac.new(K, f"{PREFIX}grant {session} {grant}".encode(), hashlib.sha256).digest())


def grant_ok(K, session, grant, mac):
    return isinstance(mac, str) and isinstance(grant, str) and hmac.compare_digest(
        mac.encode(), grant_mac(K, session, grant).encode())


def check_key_hash(line):
    if not isinstance(line, str) or not KEY_HASH.fullmatch(line):
        raise Refused("key_hash")


def key_parts(line):
    """Rounds, salt and hash of a password line of the broker."""
    check_key_hash(line)
    _, _, rounds, salt, digest = line.split("$")
    return int(rounds), base64.b64decode(salt), base64.b64decode(digest)


def mower_proof(digest, mower_id, user, nonce):
    """That who answers knows the hash of the key of user and is the mower mower_id; the fields hold no spaces."""
    return b64(hmac.new(digest, f"{PREFIX}mower {mower_id} {user} {nonce}".encode(), hashlib.sha256).digest())


def _door(tls):
    return f"{tls['port']} {tls['pin']}" if tls else "0 -"


def tls_mac(K, session, tls):
    return b64(hmac.new(K, f"{PREFIX}tls {session} {_door(tls)}".encode(), hashlib.sha256).digest())


def tls_proof(digest, mower_id, user, nonce, tls):
    return b64(hmac.new(digest, f"{PREFIX}mower-tls {mower_id} {user} {nonce} {_door(tls)}".encode(),
                        hashlib.sha256).digest())
