"""The firmware hold: a file in the data of the OS that stands from before the first byte to a board until the board has
proven its new firmware. While it is there the drivers and the safety node of the OS keep the mower still, whatever it
says; one that cannot be read holds as well. Only the host writes and removes it.

An OS from before FIRMWARE_API does not look at it, so none of them may run while it stands, whichever way it came:
an update, a rollback, the way back of an update that failed. The proof of the OS (firmware-proof.json) carries the id
of the hold it belongs to.
"""
import json
import os
import re
import secrets
import time

from mowbite_host import compat, files

# English text for the log.
BLIND = "the firmware of a board is not finished, and this OS does not know that it holds the mower"
ID = re.compile(r"[0-9a-f]{16}")


def closed(paths):
    return os.path.lexists(paths.firmware_hold)


# {id, board, to, every, since}, {} for one that cannot be read or is not there.
def read(paths):
    hold = files.read_json(paths.firmware_hold)
    if not isinstance(hold, dict) or not isinstance(hold.get("id"), str) or not ID.fullmatch(hold["id"]):
        return {}
    return hold


# Whether under the hold that stands any board may have been written, so that each has to prove itself: STOP and
# positions, whichever board comes last. Also of one that cannot be read or names no board.
def every(paths):
    hold = read(paths)
    return closed(paths) and (hold.get("board") is None or hold.get("every") is not False)


# Closes it, or gives the one that stands a new id, so that no proof from before counts. board None: any may be the
# one. every stays until the hold goes. The id.
def close(paths, board, to, any_board=False):
    since = read(paths).get("since")
    hold = {"id": secrets.token_hex(8), "board": board, "to": to, "every": any_board or every(paths),
            "since": since or int(time.time())}
    files.write_new(paths.firmware_hold, json.dumps(hold) + "\n")
    return hold["id"]


# The proof stays: the OS writes it again without an id, and an old one belongs to no later hold.
def open_again(paths):
    files.remove(paths.firmware_hold)
    files.sync_dir(os.path.dirname(paths.firmware_hold))


# What the OS saw of the boards (firmware-proof.json), {} without it; proof_of: only the one of the hold with this id.
def seen(paths):
    seen = files.read_json(paths.firmware_proof)
    return seen if isinstance(seen, dict) else {}


def proof_of(paths, hold_id):
    proof = seen(paths)
    return proof if hold_id and proof.get("id") == hold_id else {}


# Whether the host in this folder knows the hold. One that does not lets an older OS come back while it stands.
def known_to(folder):
    return os.path.exists(os.path.join(folder, "mowbite_host", "firmware_hold.py"))


# Whether an OS with this bundle.json may not run now.
def refuses(paths, meta):
    return closed(paths) and not compat.knows_firmware_hold(meta or {})
