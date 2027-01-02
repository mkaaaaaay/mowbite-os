"""data_dir before any node of MowBite OS starts (stack.py, updater contract 3.5).

One number, the data schema, stands for the formats of everything in data_dir, planner/ and calibration/ included.
<data_dir>/data_schema.json holds the number of the data, data_schema.json of mowbite_bridge the one of the image.
Data from before the file counts as schema 1. On start:
  1. flock on <data_dir>/.lock for the life of the launch: a second OS on the same data_dir waits, then halts.
  2. Leftovers of a crash go: *.tmp; backup-N.old comes back when backup-N is missing, else it goes.
  3. An operation the crash cut off (pending in data_schema.json) starts over from the backup it made first.
  4. Data older than the image: backup-D, then the steps D -> D+1 -> ... -> S. Newer data with backup-S of an earlier
     update: backup-D of it, then backup-S back, and a note for the logic and the bridge. Newer data without backup-S:
     halt. A note that waits for the user's confirmation stays until it comes, also over an update; one that does
     not wait goes with the next update.
  5. At most two backups, the lowest number goes first, but never the one just made (needed to go back).
  6. An update within a schema: backup-of-<the version before> before any node writes, the last two of them stay.
     mowbite-host names each switch in backup-switch.json. Without room for the backup the update halts, so the host
     goes back; no other start halts for it. When the update never came up healthy, the version before it gets that
     backup back, unless the update ran for SETTLED_AFTER; what is thrown away stays as a backup, and a map changed
     since waits for the confirmation of rule 4.
Every change is a copy made to a .tmp first and renamed when complete, so a crash at any point leaves data the next
start can go on from. data_schema.json is written last.

Run as a script to compare the FILES_VERSION of the installed planner with the table of data_schema.json:
  python3 data_store.py --check-planner
"""
import ast
import contextlib
import errno
import fcntl
import hashlib
import importlib.util
import json
import math
import os
import re
import shutil
import stat
import subprocess
import sys
import time

SCHEMA_FILE = "data_schema.json"
LOCK_FILE = ".lock"
# Written by the logic for system.hold; it outlives an update and a way back.
HOLD_FILE = "hold.json"
# For the logic and the bridge: a way back took the data since the update away and left it in a backup; with confirm
# the logic mows only after the user confirmed the map (data.rollback.confirm).
ROLLBACK_NOTE = "data_rollback.json"
# The datum the map was recorded in, written by mowbite_map.
MAP_DATUM_FILE = "map_datum.json"
# What the mower mows by: their digests at the end of an update tell whether a way back loses a change of them.
MAP_FILES = ("map.json", MAP_DATUM_FILE, os.path.join("planner", "mowbite_planner_settings.json"), "geometry.json",
             os.path.join("calibration", "result.json"), "schedule.json")
# Without those digests a backup older than this (s) asks for the confirmation.
CONFIRM_AGE = 3600
# Written by the logic (mowbite_hold/restart.h): the restart hold and the session it is judged from outlive an update
# and a way back.
RESTART_HOLD_FILE = "restart-hold.json"
SESSION_FILE = "os-session.json"
# Written by tron_mcu before STOP is cleared on the MCU during an emergency, removed once it is released; a start with
# it latches. It outlives an update and a way back.
STOP_CLEAR_MARK_FILE = "stop-clear-mark"
# Written by the setup program (mowbite_hold/lock.h): a lock closed under a newer image stays closed after a way back.
SAFETY_LOCK_FILE = "safety_lock.json"
# The firmware hold of mowbite-host and the proof of the setup program for it (mowbite_hold/firmware.h): what a board
# holds does not change with the data.
FIRMWARE_FILES = ("firmware-hold.json", "firmware-proof.json")
# Photos of emergencies by mowbite_obstacles (EmergencyPhotos): never in a backup, so a way back neither brings old
# ones back nor takes new ones away.
EMERGENCY_PHOTOS = "emergency_photos"
# Those of alarms by mowbite_camera (AlarmPhotos), likewise.
ALARM_PHOTOS = "alarm_photos"
BACKUP = "backup-"
# backup-of-<version>: the data as that version left it, with the same schema.
LEFT_BY = "of-"
# Written by mowbite-host before it starts the OS of a switch: its id, from and to (folder names, the first digits of
# the versions), way: update, back (by hand, or from an OS that went on), failed (from the switch undoes, whose OS
# never came up healthy).
SWITCH_FILE = BACKUP + "switch.json"
# An update that ran this long (s) keeps its data; longer than the health check of the host takes.
SETTLED_AFTER = 600.0
TEMP = ".tmp"
OLD = ".old"
KEEP_BACKUPS = 2
# Free space a backup leaves at least.
ROOM_MARGIN = 50 * 1024 * 1024
LOCK_WAIT = 30.0
# A step of a program of its own (s).
STEP_TIMEOUT = 60.0
# Where the halt line waits for mowbite_health, in the container and not in data_dir; MOWBITE_HALT_FILE for both.
HALT_FILE = "/tmp/mowbite_os_halt"

class Halt(Exception):
    """No node may start: reason (DATA_DIR_LOCKED, DATA_NO_SPACE, SCHEMA_NEWER, DATA_ERROR, DDS_PROFILE,
    BASE_TOO_OLD, PLATFORM_CONFIG) and one sentence."""

    def __init__(self, reason, text, data_schema=None):
        super().__init__(text)
        self.reason = reason
        self.text = text
        self.data_schema = data_schema

    def line(self, image_schema):
        data = "-" if self.data_schema is None else self.data_schema
        return (f"MOWBITE_OS_HALT reason={self.reason} data_schema={data} image_schema={image_schema} "
                f"{self.text}")


def turn_to_grid(data_dir):
    """Schema 1 to 2: the places on the map go from true north to grid north (mowbite_map frame_files.h)."""
    from ament_index_python.packages import get_package_prefix
    try:
        tool = os.path.join(get_package_prefix("mowbite_map"), "lib", "mowbite_map", "mowbite_map_frame")
        result = subprocess.run([tool, data_dir], capture_output=True, text=True, timeout=STEP_TIMEOUT)
    except (OSError, LookupError, subprocess.SubprocessError) as error:
        raise Halt("DATA_ERROR", f"The map cannot be turned to grid north: {error}.", 1)
    text = (result.stdout or result.stderr).strip()
    if result.returncode != 0:
        raise Halt("DATA_ERROR", f"The map cannot be turned to grid north: {text or 'no answer'}.", 1)
    print(f"The map is turned to grid north: {text}", flush=True)


# Steps from schema n to n + 1, each a function of data_dir that can run again on a copy cut off half way.
STEPS = {1: turn_to_grid}


def image_schema():
    """The schema of this image and the planner table, from the share folder of mowbite_bridge."""
    from ament_index_python.packages import get_package_share_directory
    with open(os.path.join(get_package_share_directory("mowbite_bridge"), SCHEMA_FILE)) as f:
        table = json.load(f)
    return table["schema"], {int(k): v for k, v in table["planner_files_version"].items()}


def kept_out(name):
    """Not data: never backed up, never replaced by a way back."""
    return (name in (LOCK_FILE, HOLD_FILE, SCHEMA_FILE, ROLLBACK_NOTE, RESTART_HOLD_FILE, SESSION_FILE,
                     STOP_CLEAR_MARK_FILE, SAFETY_LOCK_FILE, EMERGENCY_PHOTOS, ALARM_PHOTOS, *FIRMWARE_FILES)
            or name.startswith(BACKUP) or name.endswith(TEMP))


def data_names(folder):
    return sorted(name for name in os.listdir(folder) if not kept_out(name))


def has_data(folder, besides=()):
    """Whether folder holds data beyond the names in besides (the file of the device, put there before the first
    start, is no data of an earlier schema yet)."""
    return any(name not in besides for name in data_names(folder))


def backup_path(data_dir, number):
    return os.path.join(data_dir, f"{BACKUP}{number}")


def backups(data_dir):
    numbers = []
    for name in os.listdir(data_dir):
        rest = name[len(BACKUP):]
        if name.startswith(BACKUP) and rest.isdigit() and os.path.isdir(os.path.join(data_dir, name)):
            numbers.append(int(rest))
    return sorted(numbers)


def sync_folder(path):
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def remove(path):
    if os.path.isdir(path) and not os.path.islink(path):
        shutil.rmtree(path)
    elif os.path.lexists(path):
        os.remove(path)


def copy_entry(source, target):
    """Copies a file, folder or link with its mode bits and syncs every file and folder it writes."""
    info = os.lstat(source)
    if stat.S_ISLNK(info.st_mode):
        os.symlink(os.readlink(source), target)
    elif stat.S_ISDIR(info.st_mode):
        os.mkdir(target, 0o700)
        for name in sorted(os.listdir(source)):
            copy_entry(os.path.join(source, name), os.path.join(target, name))
        os.chmod(target, stat.S_IMODE(info.st_mode))
        sync_folder(target)
    elif stat.S_ISREG(info.st_mode):
        # Created for the owner only and opened up afterwards, so ntrip.yaml is never readable by others on the way.
        fd = os.open(target, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        try:
            with open(source, "rb") as src, os.fdopen(os.dup(fd), "wb") as dst:
                shutil.copyfileobj(src, dst, 1024 * 1024)
                dst.flush()
            os.fchmod(fd, stat.S_IMODE(info.st_mode))
            os.fsync(fd)
        finally:
            os.close(fd)
        os.utime(target, ns=(info.st_atime_ns, info.st_mtime_ns), follow_symlinks=False)


def disk_size(path):
    """Bytes a copy of path takes at most, in 4 KiB blocks."""
    def blocks(size):
        return (size + 4095) // 4096 * 4096
    info = os.lstat(path)
    if not stat.S_ISDIR(info.st_mode):
        return blocks(info.st_size)
    return 4096 + sum(disk_size(os.path.join(path, name)) for name in os.listdir(path))


def data_size(folder):
    return sum(disk_size(os.path.join(folder, name)) for name in data_names(folder))


def free_space(path):
    info = os.statvfs(path)
    return info.f_bavail * info.f_frsize


def map_digests(data_dir):
    """sha256 of each of MAP_FILES, None for one that is missing."""
    digests = {}
    for name in MAP_FILES:
        try:
            with open(os.path.join(data_dir, name), "rb") as f:
                digests[name] = hashlib.sha256(f.read()).hexdigest()
        except FileNotFoundError:
            digests[name] = None
    return digests


def needs_confirm(data_dir, state, backup_of, to):
    """Whether a way back to backup-<to> loses a change of the map since the update that made that backup; by the age
    of the backup when no update left digests for it or they cannot be read."""
    maps = state.get("maps") if state else None
    if isinstance(maps, dict):
        at_update = maps.get(str(to))
    else:
        # Written before the digests were kept per backup: those of the last update.
        at_update = state.get("map") if state else None
    try:
        # An image before the dimensions, the calibration and the schedule counted left the first three alone: a change
        # of the others is not known then, the age decides.
        if isinstance(at_update, dict) and at_update and set(at_update) <= set(MAP_FILES):
            now = map_digests(data_dir)
            if any(now[name] != digest for name, digest in at_update.items()):
                return True
            if len(at_update) == len(MAP_FILES):
                return False
    except OSError:
        pass
    return time.time() - backup_of > CONFIRM_AGE


def read_note(data_dir):
    """The note of an earlier way back, None without one or when it cannot be read."""
    try:
        with open(os.path.join(data_dir, ROLLBACK_NOTE)) as f:
            note = json.load(f)
    except (OSError, ValueError):
        return None
    return note if isinstance(note, dict) else None


def write_json(data_dir, name, value):
    path = os.path.join(data_dir, name)
    temp = path + TEMP
    with open(temp, "w") as f:
        json.dump(value, f)
        f.flush()
        os.fsync(f.fileno())
    os.replace(temp, path)
    sync_folder(data_dir)


# The datum of the garden, kept by mowbite_map: the origin of the GNSS poses (schema as map_datum.json).
GARDEN_DATUM_FILE = "datum.json"
DATUM_KEYS = ("datum_lat", "datum_long", "datum_height")
DATUM_SCHEMA = 1


def valid_datum(values):
    """{datum_lat, datum_long, datum_height} as floats from numbers or texts, None unless all three are finite and in
    range."""
    try:
        datum = {key: float(values[key]) for key in DATUM_KEYS}
    except (KeyError, TypeError, ValueError):
        return None
    if not all(map(math.isfinite, datum.values())):
        return None
    if abs(datum["datum_lat"]) > 90 or abs(datum["datum_long"]) > 180:
        return None
    return datum


def read_datum(path):
    """The datum of a file in the schema of mowbite_map, None when it is missing; ValueError when it is unusable."""
    try:
        with open(path) as f:
            content = json.load(f)
    except FileNotFoundError:
        return None
    except (OSError, ValueError) as error:
        raise ValueError(f"{os.path.basename(path)} cannot be read: {error}")
    datum = valid_datum(content) if isinstance(content, dict) and content.get("schema") == DATUM_SCHEMA else None
    if datum is None:
        raise ValueError(f"{os.path.basename(path)} holds no valid datum")
    return datum


def garden_datum(data_dir, given, logger):
    """The datum the GNSS drivers start in: datum.json of mowbite_map. Without it the datum given (MOWBITE_DATUM_* of
    os.conf or of the compose file), else the one the map was recorded in, is written there once. None without any:
    the setup measures one for an empty map. Without data_dir the one given."""
    given = valid_datum(given)
    if not data_dir:
        return given
    path = os.path.join(data_dir, GARDEN_DATUM_FILE)
    try:
        stored = read_datum(path)
    except ValueError as error:
        logger.error(f"{error}: the GNSS starts without a datum")
        return None
    if stored is not None:
        if given is not None and given != stored:
            logger.warning(f"MOWBITE_DATUM_* differ from {GARDEN_DATUM_FILE}, which counts")
        return stored
    taken, source = given, "MOWBITE_DATUM_*"
    if taken is None:
        try:
            taken, source = read_datum(os.path.join(data_dir, MAP_DATUM_FILE)), MAP_DATUM_FILE
        except ValueError:
            pass
    if taken is None:
        return None
    write_json(data_dir, GARDEN_DATUM_FILE, {"schema": DATUM_SCHEMA, **taken})
    logger.info(f"The datum of the garden comes from {source} into {GARDEN_DATUM_FILE}")
    return taken


def read_schema(data_dir):
    """The content of data_schema.json, None without it."""
    path = os.path.join(data_dir, SCHEMA_FILE)
    try:
        with open(path) as f:
            state = json.load(f)
    except FileNotFoundError:
        return None
    except (OSError, ValueError) as error:
        raise Halt("DATA_ERROR", f"{path} cannot be read: {error}.")
    if not isinstance(state, dict) or type(state.get("schema")) is not int or state["schema"] < 1:
        raise Halt("DATA_ERROR", f"{path} has no schema number.")
    return state


def lock(data_dir, wait):
    """The lock on data_dir, held until the file descriptor closes."""
    fd = os.open(os.path.join(data_dir, LOCK_FILE), os.O_RDWR | os.O_CREAT | os.O_CLOEXEC, 0o600)
    deadline = time.monotonic() + wait
    while True:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            return fd
        except OSError as error:
            if error.errno not in (errno.EWOULDBLOCK, errno.EAGAIN) or time.monotonic() >= deadline:
                os.close(fd)
                raise Halt("DATA_DIR_LOCKED", f"Another MowBite OS holds {data_dir} for more than {wait:g} s.")
        time.sleep(0.2)


def clean(data_dir):
    names = os.listdir(data_dir)
    for name in names:
        if name.endswith(TEMP):
            remove(os.path.join(data_dir, name))
    for name in names:
        if name.startswith(BACKUP) and name.endswith(OLD):
            old = os.path.join(data_dir, name)
            current = old[:-len(OLD)]
            if os.path.lexists(current):
                remove(old)
            else:
                os.rename(old, current)
    sync_folder(data_dir)


def make_backup(data_dir, number):
    """backup-<number> from the data now, in place of an older one of that number only once it is complete."""
    final = backup_path(data_dir, number)
    temp = final + TEMP
    remove(temp)
    os.mkdir(temp, 0o700)
    os.chmod(temp, 0o700)
    for name in data_names(data_dir):
        copy_entry(os.path.join(data_dir, name), os.path.join(temp, name))
    sync_folder(temp)
    if os.path.lexists(final):
        remove(final + OLD)
        os.rename(final, final + OLD)
    os.rename(temp, final)
    sync_folder(data_dir)
    remove(final + OLD)
    sync_folder(data_dir)


def restore(data_dir, number):
    """The data of backup-<number> in place of the data now; the backup stays."""
    source = backup_path(data_dir, number)
    for name in data_names(data_dir):
        remove(os.path.join(data_dir, name))
    sync_folder(data_dir)
    for name in data_names(source):
        copy_entry(os.path.join(source, name), os.path.join(data_dir, name))
    sync_folder(data_dir)


def open_note(data_dir):
    """The note whose map waits for the user to confirm it, None without one."""
    note = read_note(data_dir)
    return note if waits(note) else None


def spare(data_dir, number):
    """Makes room for a new backup-<number>: the one an open note names holds the map the user drew and goes on
    under a name of its own; write_copies takes it away once the note is confirmed."""
    note = open_note(data_dir)
    final = backup_path(data_dir, number)
    if not note or note.get("backup") != os.path.basename(final) or not os.path.isdir(final):
        return
    kept = backup_path(data_dir, f"{LEFT_BY}schema-{number}-map")
    remove(kept)
    os.rename(final, kept)
    sync_folder(data_dir)
    write_json(data_dir, ROLLBACK_NOTE, {**note, "backup": os.path.basename(kept)})


def prune(data_dir, keep):
    """At most KEEP_BACKUPS backups, the lowest number first, but never backup-<keep> just made."""
    numbers = [n for n in backups(data_dir) if n != keep]
    for number in numbers[:max(0, len(numbers) + 1 - KEEP_BACKUPS)]:
        remove(backup_path(data_dir, number))
    sync_folder(data_dir)


def read_switch(data_dir, version):
    """What the host says about the switch to this version, None without a word about it."""
    try:
        with open(os.path.join(data_dir, SWITCH_FILE)) as f:
            switch = json.load(f)
    except (OSError, ValueError):
        return None
    if not isinstance(switch, dict) or not all(isinstance(switch.get(key), str) for key in ("id", "from", "to", "way")):
        return None
    return switch if switch["id"] and switch["to"] and version.startswith(switch["to"]) else None


def carried(data_dir, version, state):
    """What a new data_schema.json keeps for rule 6: the switch that is dealt with and the backups."""
    switch = read_switch(data_dir, version)
    kept = {"switch": switch["id"]} if switch else {}
    if state and state.get("copies"):
        kept["copies"] = state["copies"]
    return kept


def left_by(version):
    return LEFT_BY + (re.sub(r"[^0-9A-Za-z_-]", "_", version)[:12] or "unknown")


def keep_left(data_dir, name, schema):
    """The backup <name> of the data as it is, for backup_path."""
    need_room(data_dir, data_size(data_dir), schema)
    make_backup(data_dir, name)
    return name


def waits(note):
    """Whether this note waits for the user to confirm the map."""
    return bool(note) and note.get("confirm") is True


def write_copies(data_dir, state, *names):
    """state, naming these backups as the last ones; the ones it no longer names go, but not the one with the map
    that the user has not confirmed yet."""
    before = [name for name in state.get("copies", []) if name not in names]
    state = {**state, "copies": [*before, *names][-KEEP_BACKUPS:]}
    write_json(data_dir, SCHEMA_FILE, state)
    named = {f"{BACKUP}{name}" for name in state["copies"]}
    note = read_note(data_dir)
    if waits(note):
        named.add(note.get("backup"))
    for name in os.listdir(data_dir):
        if name.startswith(BACKUP + LEFT_BY) and name not in named:
            remove(os.path.join(data_dir, name))
    sync_folder(data_dir)
    return state


def change_version(data_dir, state, version, say):
    """Rule 6 for data of the schema of this image; the note when its map waits for the confirmation then."""
    switch = read_switch(data_dir, version)
    if state.get("by") == version if switch is None else state.get("switch") == switch["id"]:
        return None
    left = state.get("left")
    last = switch["from"] if switch else str(state.get("by", ""))
    way = switch["way"] if switch else "unknown"
    took_over = switch and str(state.get("by", "")).startswith(last)
    state = {**{key: value for key, value in state.items() if key != "left"}, "by": version}
    if switch:
        state["switch"] = switch["id"]
    if way == "update" and last:
        name = keep_left(data_dir, left_by(last), state["schema"])
        write_copies(data_dir, {**state, "left": {"switch": switch["id"], "copy": name}}, name)
        return None
    note = None
    try:
        if way == "failed" and left and left["switch"] == switch.get("undoes"):
            source = backup_path(data_dir, left["copy"])
            need_room(data_dir, max(data_size(data_dir), data_size(source)), state["schema"])
            try:
                changed = map_digests(data_dir) != map_digests(source)
            except OSError:
                changed = True
            # An open note keeps its backup, with the map the user drew first; no later update writes over that one.
            changed = changed and not waits(read_note(data_dir))
            thrown = keep_left(data_dir, left_by(last) + ("-map" if changed else ""), state["schema"])
            if changed:
                note = {"from": state["schema"], "to": state["schema"], "backup": f"{BACKUP}{thrown}",
                        "t": time.time(), "backup_of": int(os.path.getmtime(source)), "confirm": True}
            state = {**state, "pending": {"to": state["schema"], "backup": left["copy"], "note": note}}
            state = write_copies(data_dir, state, left["copy"], thrown)
        elif way in ("update", "unknown"):
            write_copies(data_dir, state, keep_left(data_dir, left_by(last), state["schema"]))
        else:
            write_copies(data_dir, state)
            if way == "failed" and took_over:
                say(f"The data stays as {last} left it: that version ran on after its update.")
    except (OSError, Halt) as error:
        if "pending" in (read_schema(data_dir) or {}):
            raise
        # Nothing here keeps the mower from its start. Without a word of the host no later start takes this up again.
        say(f"The data stays as {last or 'the version before'} left it, without a backup: {error}")
        with contextlib.suppress(OSError):
            remove(os.path.join(data_dir, SWITCH_FILE))
        return None
    if "pending" in state:
        take_back(data_dir, state)
        say(f"The update to {last} never came up healthy: the data from before it is back.")
    return note


def take_back(data_dir, state):
    """The backup that pending names in place of the data, with its note; the state without pending."""
    pending = state["pending"]
    restore(data_dir, pending.get("backup", state["schema"]))
    if pending.get("note"):
        write_json(data_dir, ROLLBACK_NOTE, pending["note"])
    state = {key: value for key, value in state.items() if key != "pending"}
    write_json(data_dir, SCHEMA_FILE, state)
    return state


def settle(data_dir):
    """This version ran for SETTLED_AFTER: its data never goes back to the one from before its update by itself."""
    state = read_schema(data_dir)
    if state and "left" in state:
        write_json(data_dir, SCHEMA_FILE, {key: value for key, value in state.items() if key != "left"})


def need_room(data_dir, needed, schema):
    free = free_space(data_dir)
    if free < needed + ROOM_MARGIN:
        raise Halt("DATA_NO_SPACE", f"A backup needs {(needed + ROOM_MARGIN) // 1048576} MB free in {data_dir}, "
                   f"there are {free // 1048576} MB; nothing was changed.", schema)


def prepare(data_dir, schema, version="unknown", steps=None, wait=LOCK_WAIT, besides=(), say=lambda text: None):
    """Brings data_dir to schema and returns the file descriptor of its lock, to keep open while the OS runs, and
    the note of a way back, if there was one; besides as in has_data; say takes a line for the log. Raises Halt when
    no node may start."""
    steps = STEPS if steps is None else steps
    os.makedirs(data_dir, 0o700, exist_ok=True)
    fd = lock(data_dir, wait)
    try:
        return fd, _prepare(data_dir, schema, version, steps, besides, say)
    except OSError as error:
        os.close(fd)
        raise Halt("DATA_ERROR", f"{data_dir} cannot be prepared: {error}.")
    except BaseException:
        os.close(fd)
        raise


def _prepare(data_dir, schema, version, steps, besides, say):
    clean(data_dir)
    state = read_schema(data_dir)
    cut_off = False
    if state and "pending" in state:
        # An update or a way back was cut off after its backup was complete: back to that backup, then on as usual.
        start = state["schema"]
        backup = state["pending"].get("backup", start)
        if not os.path.isdir(backup_path(data_dir, backup)):
            raise Halt("DATA_ERROR", f"An operation on {data_dir} was cut off and {BACKUP}{backup} is missing.", start)
        state = take_back(data_dir, state)
        # That backup-<start> is of the operation that goes on now, also where the note names it already.
        cut_off = backup == start
    if state is None:
        current = 1 if has_data(data_dir, besides) else schema
    else:
        current = state["schema"]
    note = None
    if current < schema:
        missing = [n for n in range(current, schema) if n not in steps]
        if missing:
            raise Halt("DATA_ERROR", f"This image has no step from schema {missing[0]}.", current)
        need_room(data_dir, data_size(data_dir), current)
        if not cut_off:
            spare(data_dir, current)
        make_backup(data_dir, current)
        write_json(data_dir, SCHEMA_FILE, {"schema": current, "by": state.get("by", "unknown") if state else "unknown",
                                           "pending": {"to": schema}})
        for n in range(current, schema):
            steps[n](data_dir)
        # The data taken forward is the map of then: a note not confirmed yet stays open.
        earlier = read_note(data_dir)
        if not waits(earlier):
            remove(os.path.join(data_dir, ROLLBACK_NOTE))
    elif current > schema:
        if schema not in backups(data_dir):
            raise Halt("SCHEMA_NEWER", f"The data is newer than this image and there is no {BACKUP}{schema} "
                       "to go back to.", current)
        need_room(data_dir, max(data_size(data_dir), data_size(backup_path(data_dir, schema))), current)
        # When the backup that comes back was made: it may be months old, with the map of then.
        backup_of = int(os.path.getmtime(backup_path(data_dir, schema)))
        # A note not confirmed yet stays open with its backup: the map of then is still the one in data_dir.
        if not cut_off:
            spare(data_dir, current)
        earlier = open_note(data_dir)
        confirm = needs_confirm(data_dir, state, backup_of, schema) or earlier is not None
        make_backup(data_dir, current)
        write_json(data_dir, SCHEMA_FILE, {**state, "pending": {"to": schema}})
        restore(data_dir, schema)
        # Before the schema, so that a cut in between does the way back once more, note included.
        backup = (earlier or {}).get("backup") or f"{BACKUP}{current}"
        note = {"from": current, "to": schema, "backup": backup, "t": time.time(), "backup_of": backup_of,
                "confirm": confirm}
        write_json(data_dir, ROLLBACK_NOTE, note)
    if current < schema:
        # Per backup the map right after the update that made it: a way back to it loses what changed since.
        before = state.get("maps") if state and isinstance(state.get("maps"), dict) else {}
        maps = {key: value for key, value in before.items() if key.isdigit() and int(key) in backups(data_dir)}
        maps[str(current)] = map_digests(data_dir)
        write_json(data_dir, SCHEMA_FILE, {"schema": schema, "by": version, "maps": maps,
                                           **carried(data_dir, version, state)})
    elif state is None or current != schema:
        write_json(data_dir, SCHEMA_FILE, {"schema": schema, "by": version, **carried(data_dir, version, state)})
    elif version != "unknown":
        note = change_version(data_dir, state, version, say)
    if current != schema:
        prune(data_dir, current)
    return note


def write_halt(path, line):
    """The halt line for mowbite_health, written whole or not at all."""
    temp = path + TEMP
    with open(temp, "w") as f:
        f.write(line + "\n")
    os.replace(temp, path)


def planner_files_version():
    """FILES_VERSION of the installed planner, read without importing it (shapely); 1 for a planner without it."""
    spec = importlib.util.find_spec("mowbite_planner")
    if spec is None or not spec.origin:
        raise RuntimeError("mowbite_planner is not installed")
    with open(spec.origin) as f:
        tree = ast.parse(f.read(), spec.origin)
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "FILES_VERSION"
                                                for t in node.targets):
            return ast.literal_eval(node.value)
    return 1


def check_planner():
    schema, table = image_schema()
    found = planner_files_version()
    if table.get(schema) != found:
        print(f"Planner FILES_VERSION {found}, but data schema {schema} of the image expects {table.get(schema)}: "
              "a new FILES_VERSION needs a new data schema and a step for it", file=sys.stderr)
        return 1
    print(f"data schema {schema}, planner FILES_VERSION {found}")
    return 0


if __name__ == "__main__":
    if sys.argv[1:] != ["--check-planner"]:
        print(__doc__, file=sys.stderr)
        sys.exit(2)
    sys.exit(check_planner())
