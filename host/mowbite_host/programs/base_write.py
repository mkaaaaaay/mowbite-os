#!/usr/bin/python3 -I
"""A second base system beside the one a Tron runs, put there from the app, run as root. The rootfs partition keeps the
system the installer wrote, untouched but for /sbin/init and what carry brings back: /sbin/init becomes base_init.sh,
which starts the system named in /systems/select and comes back to the one before when its starts are used up. Nothing
is written to a block device.
It trusts no caller: stage copies the package (platform/tron/rootfs/make-update.py: base.json, files.list, root.tar.gz)
and the signature beside it (<package>.sig) to its own place and reads nothing of it before that signature holds for
mowbite-base. The keys are those the mower takes for mowbite-host, which runs as root as well: the list of the systems
out there does not name mowbite-base. Every file is compared with the signed list when it is unpacked and again right
before the system is chosen.
  base_write.py stage <package>  copy, check and unpack it to /systems/<id>; a half one is never choosable. Lines
                                 {"done": bytes, "total": bytes} come before the answer
  base_write.py choose <id>      check it again, bring over what belongs to this mower, select it with one start; one
                                 that was refused or cut off needs stage again; done already, it changes nothing
  base_write.py confirm <id>     only from that system while it runs: TRIES starts, set anew by every call; carries, too
  base_write.py carry            what the owner sets (SETTINGS, SSH, the password of root) from the running system into
                                 every other one that may still start: going back never opens what was closed since.
                                 Call it after each change; status tells whether they are the same
  base_write.py withdraw         takes back a choose: the system on trial starts no more, the confirmed one stays
  base_write.py deselect         the way back: the next start is in the system before the one that runs (back of
                                 status); from a confirmed one only once carry is done
  base_write.py cleanup          drop the package and every system but the running, the kept and the selected one;
                                 not while a trial runs
  base_write.py settle           early in each start: note a system whose trial nobody confirmed
  base_write.py status           only reads; every other call leaves the same in /run/mowbite/base.json for all to read
What a mower has of its own: SHARED folders exist once and both systems use them; OWN files, the password of root, the
switch of SSH and the numbers of the users in USERS are copied and compared, and without one of them nothing is chosen
(OWN_MISSING), so a new system never starts more open than the one before. The vendor parts are hard links.
Answer: the last line on stdout, JSON; exit 0 done, 1 refused ({"error": CODE, "message": ...}), 2 usage.
"""
import contextlib
import fcntl
import hashlib
import json
import os
import posixpath
import re
import shutil
import stat
import subprocess
import sys
import tarfile
import time

# Tests only: a folder that stands in for /, and the system that runs in it.
ROOT = os.environ.get("BASE_WRITE_ROOT", "")
CHUNK = 1 << 20
MAX_PACKAGE = 600 << 20
MAX_LIST = 32 << 20
MAX_JSON = 64 << 10
MAX_SIGNATURE = 64 << 10
# What stays free on the partition beside a new system.
SPARE = 1 << 30
# More than kernel-write gives a kernel: one that fails in all its starts leaves the system some.
TRIES = 5
LOCK_WAIT_S = 60
PACKAGE_FILES = ["base.json", "files.list", "root.tar.gz"]
META_KEYS = {"schema", "platform", "base", "serial", "host", "id", "list", "root", "space"}
ID = re.compile(r"[0-9a-f]{12}")
SHA256 = re.compile(r"[0-9a-f]{64}")
SIGNERS = "/etc/mowbite/allowed_signers"
SIGNER = re.compile(r'mowbite namespaces="([^"]*)" (ssh-ed25519 [A-Za-z0-9+/=]+)(?: .*)?')
SYSTEMD = "usr/lib/systemd/systemd"
INIT = os.path.join(os.path.dirname(os.path.realpath(__file__)), "base_init.sh")
INSTALLED = "usr/sbin/init"
CONFIRMED = "/run/mowbite/base-confirmed"
# In a chosen system until it is confirmed: mowbite-update-recover lets MowBite OS start held.
ON_TRIAL = "/etc/mowbite/base-trial"
STATUS = "/run/mowbite/base.json"
# A first installation or a kernel still on its trial: its way back needs the system that runs now.
TRIALS = ("/etc/mowbite/probezeit", "/etc/mowbite/kernel-trial.json", "/run/mowbite/kernel-trial")
# In a package the one would send the mower into the loader after a few starts, the other hold it after each.
FORBIDDEN = ("etc/mowbite/probezeit", ON_TRIAL.lstrip("/"))
SHARED = ("opt/mowbite", "opt/mowbite-planner", "opt/mowbite-app", "opt/mowbite-host", "var/lib/mowbite",
          "var/lib/mowbite-host", "var/lib/mowbite-os", "var/lib/mowbite-vision", "var/lib/systemd/pstore",
          "usr/lib/modules", "etc/NetworkManager/system-connections", "etc/netplan")
# In each second system: the folders base_init.sh mounts into it. A later host may share more than this one.
SHARED_LIST = "usr/lib/mowbite/shared"
KEYS = "root/.ssh"
# What the owner or the host changes while the mower runs, the same in every system that may start.
SETTINGS = ("etc/hostname", "etc/localtime", "etc/timezone", "etc/mowbite/os.conf", "etc/mowbite/broker",
            "etc/mosquitto/mosquitto.conf", "etc/mosquitto/mowbite", KEYS)
OWN = SETTINGS + ("etc/machine-id", "etc/mowbite/install-id")
# Changes at any time by itself: copied once, not compared.
STATE = ("var/lib/NetworkManager", "var/lib/systemd/timesync")
HOST_KEYS = re.compile(r"ssh_host_[a-z0-9]+_key(\.pub)?")
SSH_SWITCH = ("etc/systemd/system/sockets.target.wants/ssh.socket",
              "etc/systemd/system/ssh.service.requires/ssh.socket",
              "etc/systemd/system/multi-user.target.wants/ssh.service")
# They own data in shared folders and on /userdata, so their numbers stay; systemd-sysusers adds their groups.
USERS = ("mowbite", "mowbite-web")
CAPABILITY = "security.capability"
PASSWORD = "the password of root"
# Of a file whose owner has no name: root would make a key count that sshd refused before.
NOBODY = 65534


class Refused(Exception):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


def p(path):
    return ROOT + path


def partition():
    """Where the rootfs partition itself is: / of the installer's system, /.partition inside a second one."""
    return p("/.partition") if os.path.isdir(p("/.partition/systems")) else p("/")


def systems(*parts):
    return os.path.join(partition(), "systems", *parts)


def running():
    """The id of the system that runs, None for the one of the partition."""
    with open(p("/proc/self/mountinfo")) as f:
        roots = [line.split()[3] for line in f if line.split()[4] == "/"]
    found = re.fullmatch(r"/systems/([0-9a-f]{12})", roots[-1]) if roots else None
    return found[1] if found else None


def sync_dir(path):
    fd = os.open(path, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def write_file(path, data, mode=0o600):
    """data as the file path, whole or not at all and never through a link."""
    tmp = path + ".new"
    if os.path.lexists(tmp):
        os.unlink(tmp)
    with open(tmp, "xb") as f:
        os.fchmod(f.fileno(), mode)
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)
    sync_dir(os.path.dirname(path))


def read_state():
    try:
        with open(systems("state.json")) as f:
            st = json.load(f)
    except FileNotFoundError:
        st = {}
    except ValueError:
        raise Refused("STATE", "state.json cannot be read") from None
    return {"fresh": st.get("fresh"), "last": st.get("last")}


def write_state(st):
    write_file(systems("state.json"), (json.dumps(st, sort_keys=True) + "\n").encode())


def read_select():
    """[(id, starts left, trial or kept)] in the order base_init.sh tries them."""
    try:
        with open(systems("select")) as f:
            lines = [line.split() for line in f]
    except FileNotFoundError:
        return []
    return [(i, int(n), s) for i, n, s in (x for x in lines if len(x) == 3)
            if ID.fullmatch(i) and n.isdigit() and s in ("trial", "kept")]


def write_select(rows):
    write_file(systems("select"), "".join(f"{i} {n} {s}\n" for i, n, s in rows).encode())


def selected(state):
    """The id of the system that is selected as state (trial or kept), or None."""
    return next((i for i, _, s in read_select() if s == state), None)


def drop(path):
    """The folder path with all in it, never through a mount: a shared folder below it is the data of the mower."""
    path = os.path.realpath(path)
    if os.path.dirname(path) != os.path.realpath(systems()):
        raise Refused("STATE", f"{path} is no system")
    with open(p("/proc/self/mountinfo")) as f:
        mounts = [line.split()[4] for line in f]
    if any(m == path or m.startswith(path + "/") for m in mounts):
        raise Refused("BUSY", f"{path} has mounts in it")
    if os.path.lexists(path):
        shutil.rmtree(path)


def refuse_in_trial():
    trial = selected("trial")
    if trial is not None and trial == running():
        raise Refused("TRIAL_RUNNING", f"{trial} runs and is not confirmed")


# --- the package --------------------------------------------------------------------------------------------------

def copy_in(path, to, limit):
    """The file path of a caller, which may change at any time, as the new file to."""
    try:
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    except OSError as e:
        raise Refused("PACKAGE", f"{path}: {e.strerror}") from None
    with open(fd, "rb") as src, open(to, "xb") as dst:
        if not stat.S_ISREG(os.fstat(fd).st_mode):
            raise Refused("PACKAGE", f"{path} is no plain file")
        left = limit
        while block := src.read(CHUNK):
            left -= len(block)
            if left < 0:
                raise Refused("PACKAGE", f"{path} is too large")
            dst.write(block)
        dst.flush()
        os.fsync(dst.fileno())


def check_signature(package):
    with open(p(SIGNERS)) as f:
        found = [SIGNER.fullmatch(line.strip()) for line in f]
    keys = [m[2] for m in found if m and "mowbite-host" in m[1].split(",")]
    signers = systems("stage", "signers")
    write_file(signers, "".join(f'mowbite namespaces="mowbite-base" {key}\n' for key in keys).encode())
    with open(package, "rb") as data:
        done = subprocess.run(["/usr/bin/ssh-keygen", "-Y", "verify", "-f", signers, "-I", "mowbite", "-n",
                               "mowbite-base", "-s", package + ".sig"], stdin=data, capture_output=True)
    if done.returncode != 0:
        raise Refused("SIGNATURE", f"bad signature: {done.stderr.decode(errors='replace').strip()}")


def is_named(value):
    return (isinstance(value, dict) and set(value) == {"size", "sha256"} and type(value["size"]) is int
            and value["size"] > 0 and isinstance(value["sha256"], str) and SHA256.fullmatch(value["sha256"]))


def check_meta(meta):
    if not isinstance(meta, dict) or set(meta) != META_KEYS or meta["schema"] != 1 or meta["platform"] != "tron":
        raise Refused("PACKAGE", "base.json is not of schema 1 for the tron")
    if not all(type(meta[k]) is int and meta[k] > 0 for k in ("base", "serial", "host", "space")):
        raise Refused("PACKAGE", "base.json: base, serial, host and space have to be numbers")
    if not is_named(meta["list"]) or not is_named(meta["root"]) or meta["list"]["size"] > MAX_LIST:
        raise Refused("PACKAGE", "base.json: list and root need size and sha256")
    if meta["id"] != meta["list"]["sha256"][:12]:
        raise Refused("PACKAGE", "base.json: the id is not the one of the list")


def plain(path):
    return not path.startswith("/") and path == posixpath.normpath(path) and path.split("/")[0] not in ("..", ".")


def check_list(data):
    """{path: (kind, mode, uid, gid, size, sha256 or link, capability as hex)} of files.list, folders before what is
    in them."""
    out = {}
    try:
        for line in data.decode().splitlines():
            path, kind, mode, uid, gid, size, what, cap = json.loads(line)
            parent = posixpath.dirname(path)
            if not plain(path) or path in out or kind not in ("dir", "file", "link"):
                raise ValueError(f"{path!r} may not be in it")
            if parent and (parent not in out or out[parent][0] != "dir"):
                raise ValueError(f"{path!r} comes before its folder")
            if kind == "file" and not SHA256.fullmatch(what) or not 0 <= mode <= 0o7777:
                raise ValueError(f"{path!r} has no sha256 or mode")
            bytes.fromhex(cap)
            out[path] = (kind, mode, uid, gid, size, what, cap)
    except (ValueError, TypeError) as e:
        raise Refused("PACKAGE", f"files.list: {e}") from None
    for path in FORBIDDEN:
        if path in out:
            raise Refused("PACKAGE", f"{path} may not come with an update")
    if out.get(SYSTEMD, ("",))[0] != "file":
        raise Refused("PACKAGE", "files.list names no systemd")
    return out


@contextlib.contextmanager
def opened(package):
    """The own copy package, once its signature holds: (archive, base.json, the entries of files.list)."""
    check_signature(package)
    try:
        with tarfile.open(package, "r:") as t:
            members = t.getmembers()
            if [m.name for m in members] != PACKAGE_FILES or not all(m.isfile() for m in members):
                raise Refused("PACKAGE", f"a base package holds the files {', '.join(PACKAGE_FILES)} only")
            if members[0].size > MAX_JSON:
                raise Refused("PACKAGE", "base.json is too large")
            meta = json.loads(t.extractfile("base.json").read())
            check_meta(meta)
            listed = b""
            if members[1].size == meta["list"]["size"]:
                listed = t.extractfile("files.list").read()
            if hashlib.sha256(listed).hexdigest() != meta["list"]["sha256"] or members[2].size != meta["root"]["size"]:
                raise Refused("PACKAGE", "the package is not the one base.json names")
            yield t, meta, check_list(listed)
    except (tarfile.TarError, EOFError, ValueError) as e:
        raise Refused("PACKAGE", f"the package cannot be read: {e}") from None


def put(to, member, source, entry):
    """One entry of the list as the new path to, its content from the open file source."""
    kind, mode, uid, gid, size, what, cap = entry
    if kind == "dir":
        os.mkdir(to)
    elif kind == "link":
        os.symlink(what, to)
    else:
        h, left = hashlib.sha256(), size
        with open(to, "xb") as dst:
            while block := source.read(CHUNK):
                h.update(block)
                left -= dst.write(block)
        if left or h.hexdigest() != what:
            raise Refused("PACKAGE", f"{member.name} is not the one of the list")
    os.lchown(to, uid, gid)
    if kind != "link":
        os.chmod(to, mode)
        os.utime(to, (member.mtime, member.mtime))
    if cap:
        os.setxattr(to, CAPABILITY, bytes.fromhex(cap), follow_symlinks=False)


def unpack(t, entries, tree):
    """root.tar.gz of the package t into the empty folder tree, entry by entry as in the list."""
    want = set(entries)
    done, said, total = 0, 0, sum(x[4] for x in entries.values())
    with tarfile.open(fileobj=t.extractfile("root.tar.gz"), mode="r|gz") as root:
        for m in root:
            if m.name not in want:
                raise Refused("PACKAGE", f"{m.name} is not in the list, or twice in the package")
            want.discard(m.name)
            kind = "dir" if m.isdir() else "link" if m.issym() else "file" if m.isfile() else None
            if kind != entries[m.name][0] or kind == "link" and m.linkname != entries[m.name][5]:
                raise Refused("PACKAGE", f"{m.name} is not of the kind in the list")
            parent = posixpath.dirname(m.name)
            if parent in want:
                raise Refused("PACKAGE", f"{m.name} comes before its folder")
            put(os.path.join(tree, m.name), m, root.extractfile(m) if kind == "file" else None, entries[m.name])
            done += entries[m.name][4]
            if done - said >= total / 100:
                said = done
                print(json.dumps({"done": done, "total": total}), flush=True)
    if want:
        raise Refused("PACKAGE", f"{sorted(want)[0]} is missing in the package")


def capability(path):
    try:
        return os.getxattr(path, CAPABILITY, follow_symlinks=False).hex()
    except OSError:
        return ""


def sha256_file(path):
    with open(path, "rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def compare(tree, entries):
    """The first path under tree that is not as in the list, or None."""
    seen = set()
    for folder, dirs, files in os.walk(tree):
        for name in dirs + files:
            full = os.path.join(folder, name)
            path = os.path.relpath(full, tree)
            info = os.lstat(full)
            if path not in entries:
                return path
            kind, mode, uid, gid, size, what, cap = entries[path]
            ok = (info.st_uid, info.st_gid) == (uid, gid) and capability(full) == cap
            if kind == "link":
                ok = ok and stat.S_ISLNK(info.st_mode) and os.readlink(full) == what
            else:
                ok = ok and stat.S_IMODE(info.st_mode) == mode
                ok = ok and (stat.S_ISDIR(info.st_mode) if kind == "dir" else
                             stat.S_ISREG(info.st_mode) and info.st_size == size and sha256_file(full) == what)
            if not ok:
                return path
            seen.add(path)
    return next((x for x in entries if x not in seen), None)


# --- what belongs to the mower ------------------------------------------------------------------------------------

def table(root, name):
    """The lines of etc/<name> under root, split at the colons."""
    with open(os.path.join(root, "etc", name)) as f:
        return [line.split(":") for line in f.read().splitlines() if line]


def numbers(root):
    """({user: uid}, {group: gid}) of the system under root."""
    return ({x[0]: int(x[2]) for x in table(root, "passwd")}, {x[0]: int(x[2]) for x in table(root, "group")})


class Owners:
    """The owner of a file of one system by name in another one, NOBODY for a number without a name."""

    def __init__(self, source, target):
        self.source, self.target = numbers(source), numbers(target)

    def of(self, info):
        out = []
        for which, number in ((0, info.st_uid), (1, info.st_gid)):
            name = next((n for n, x in self.source[which].items() if x == number), None)
            if name is not None and name not in self.target[which]:
                raise Refused("OWN_MISSING", f"the new system has no owner {name}")
            out.append(NOBODY if name is None else self.target[which][name])
        return tuple(out)


def rewrite(path, text):
    info = os.stat(path)
    write_file(path, text.encode(), stat.S_IMODE(info.st_mode))
    os.chown(path, info.st_uid, info.st_gid)


def carry_accounts(source, tree):
    """The users in USERS with their numbers."""
    old = {name: {x[0]: x for x in table(source, name)} for name in ("passwd", "group", "shadow", "gshadow")}
    new = {name: table(tree, name) for name in old}
    for user in USERS:
        if user not in old["passwd"]:
            continue
        for name, lines in new.items():
            line = old[name].get(user)
            if line is None:
                raise Refused("OWN_MISSING", f"{user} is not in {name}")
            if name == "group":
                line = line[:3] + [""]
            clash = [x for x in lines if x[0] == user or name in ("passwd", "group") and x[2] == line[2]]
            if clash:
                raise Refused("OWN_MISSING", f"{name} of the new system already has {clash[0][0]} or its number")
            lines.append(line)
    for name, lines in new.items():
        write_table(tree, name, lines)


def write_table(root, name, lines):
    rewrite(os.path.join(root, "etc", name), "".join(":".join(x) + "\n" for x in lines))


def password(root):
    """The password of root in shadow and the day it was set."""
    return next(x[1:3] for x in table(root, "shadow") if x[0] == "root")


def set_password(root, value):
    lines = table(root, "shadow")
    for line in lines:
        if line[0] == "root":
            line[1:3] = value
    write_table(root, "shadow", lines)


def remove(path):
    if os.path.isdir(path) and not os.path.islink(path):
        shutil.rmtree(path)
    elif os.path.lexists(path):
        os.unlink(path)


def each(call, items):
    """call(item) for every one of items; one that fails holds no other back, the first failure is raised at the end."""
    failed = None
    for item in items:
        try:
            call(item)
        except (Refused, OSError) as e:
            failed = failed or e
    if failed:
        raise failed


def copy_own(source, target, owners):
    """source, a file, link or folder with all in it, as target with the same owners by name; each file and link takes
    the place of the one before whole or not at all."""
    info = os.lstat(source)
    if stat.S_ISDIR(info.st_mode):
        os.makedirs(target, exist_ok=True)
        for name in os.listdir(target):
            if not os.path.lexists(os.path.join(source, name)):
                remove(os.path.join(target, name))
        each(lambda name: copy_own(os.path.join(source, name), os.path.join(target, name), owners), os.listdir(source))
        to = target
    else:
        os.makedirs(os.path.dirname(target), exist_ok=True)
        to = target + ".new"
        remove(to)
        if stat.S_ISLNK(info.st_mode):
            os.symlink(os.readlink(source), to)
        elif stat.S_ISREG(info.st_mode):
            with open(source, "rb") as src, open(os.open(to, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "wb") as dst:
                shutil.copyfileobj(src, dst)
                dst.flush()
                os.fsync(dst.fileno())
        else:
            return
    os.lchown(to, *owners.of(info))
    if not stat.S_ISLNK(info.st_mode):
        os.chmod(to, stat.S_IMODE(info.st_mode))
        os.utime(to, ns=(info.st_atime_ns, info.st_mtime_ns))
    if to != target:
        os.replace(to, target)


def same(source, target, owners):
    a, b = os.lstat(source), os.lstat(target)
    if a.st_mode != b.st_mode or owners.of(a) != (b.st_uid, b.st_gid):
        return False
    if stat.S_ISLNK(a.st_mode):
        return os.readlink(source) == os.readlink(target)
    if stat.S_ISDIR(a.st_mode):
        names = [n for n in os.listdir(source) if stat.S_IFMT(os.lstat(os.path.join(source, n)).st_mode)
                 in (stat.S_IFREG, stat.S_IFDIR, stat.S_IFLNK)]
        return sorted(names) == sorted(os.listdir(target)) and all(
            same(os.path.join(source, n), os.path.join(target, n), owners) for n in names)
    return sha256_file(source) == sha256_file(target)


def is_same(source, tree, path, owners):
    a, b = os.path.join(source, path), os.path.join(tree, path)
    if not os.path.lexists(a) or not os.path.lexists(b):
        return os.path.lexists(a) == os.path.lexists(b)
    try:
        return same(a, b, owners)
    except Refused:
        return False


def different(source, tree, paths):
    """What of the password of root, the switch of SSH and paths is not the same in both systems."""
    owners = Owners(source, tree)
    out = [PASSWORD] * (password(source) != password(tree))
    return out + [x for x in (*SSH_SWITCH, *paths) if not is_same(source, tree, x, owners)]


def bring(source, tree, paths):
    """The password of root, the switch of SSH and paths as they are in the system source into tree, then compared.
    Whether anything had to come over."""
    owners, wanted = Owners(source, tree), different(source, tree, paths)

    def take(path):
        if path == PASSWORD:
            set_password(tree, password(source))
        elif os.path.lexists(os.path.join(source, path)):
            try:
                copy_own(os.path.join(source, path), os.path.join(tree, path), owners)
            except (Refused, OSError):
                # Rather no key than one the owner took back.
                if path == KEYS:
                    remove(os.path.join(tree, path))
                raise
        else:
            remove(os.path.join(tree, path))

    each(take, wanted)
    if wanted and (left := different(source, tree, paths)):
        raise Refused("OWN_MISSING", f"{left[0]} did not come over")
    return bool(wanted)


def move_in(source, tree):
    """All that belongs to this mower from the running system source into the new one tree."""
    carry_accounts(source, tree)
    keys = [f"etc/ssh/{n}" for n in os.listdir(os.path.join(source, "etc/ssh")) if HOST_KEYS.fullmatch(n)]
    bring(source, tree, [x for x in OWN if os.path.lexists(os.path.join(source, x))] + sorted(keys))
    owners = Owners(source, tree)
    for path in STATE:
        with contextlib.suppress(FileNotFoundError):
            copy_own(os.path.join(source, path), os.path.join(tree, path), owners)


def in_shared(path):
    return any(path == x or path.startswith(x + "/") for x in SHARED)


def link_vendor(source, tree):
    """The vendor parts as hard links: the same data, no space. source, the first system, has all of them and lies on
    the same mount as tree."""
    with open(os.path.join(tree, "usr/lib/mowbite/vendor-files")) as f:
        parts = [x for x in (line.split("#")[0].strip().strip("/") for line in f) if x]

    def folder(path):
        if path and not os.path.isdir(os.path.join(tree, path)):
            folder(posixpath.dirname(path))
            info = os.lstat(os.path.join(source, path))
            os.mkdir(os.path.join(tree, path))
            os.chown(os.path.join(tree, path), info.st_uid, info.st_gid)
            os.chmod(os.path.join(tree, path), stat.S_IMODE(info.st_mode))

    def take(path):
        full = os.path.join(source, path)
        if os.path.isdir(full) and not os.path.islink(full):
            folder(path)
            for name in os.listdir(full):
                take(posixpath.join(path, name))
        elif not os.path.lexists(os.path.join(tree, path)):
            folder(posixpath.dirname(path))
            os.link(full, os.path.join(tree, path), follow_symlinks=False)

    for part in parts:
        if not in_shared(part) and os.path.lexists(os.path.join(source, part)):
            take(part)


def share(tree):
    """The folders both systems use: once on the partition, a place to mount them in tree."""
    for path in SHARED:
        for root in (partition(), tree):
            os.makedirs(os.path.join(root, path), exist_ok=True)
    os.makedirs(os.path.join(tree, ".partition"), exist_ok=True)
    write_file(os.path.join(tree, SHARED_LIST), "".join(x + "\n" for x in SHARED).encode())


def install_init():
    """base_init.sh in the place of /sbin/init on the partition. The kernel takes /etc/init when it cannot be run."""
    fallback = os.path.join(partition(), "etc/init")
    if not os.path.islink(fallback):
        os.symlink("../" + SYSTEMD, fallback)
        sync_dir(os.path.dirname(fallback))
    with open(INIT, "rb") as f:
        data = f.read()
    path = os.path.join(partition(), INSTALLED)
    if os.path.islink(path) or sha256_file(path) != hashlib.sha256(data).hexdigest():
        write_file(path, data, 0o755)


# --- the calls ----------------------------------------------------------------------------------------------------

def settle():
    """A system whose starts are used up without a confirm is noted and no longer selected."""
    st, now, rows = read_state(), running(), read_select()
    for name, left, state in rows:
        if left == 0 and name != now:
            st["last"] = {"id": name, "reason": "UNCONFIRMED" if state == "trial" else "NOT_HEALTHY",
                          "t": int(time.time())}
            write_state(st)
    left = [x for x in rows if x[1] > 0 or x[0] == now]
    if left != rows:
        write_select(left)
    return {"last": st["last"]}


def stage(package):
    os.makedirs(systems(), mode=0o700, exist_ok=True)
    info = os.lstat(systems())
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.geteuid() or info.st_mode & 0o022:
        raise Refused("STATE", "/systems is not a folder only root may change")
    settle()
    st = read_state()
    st["fresh"] = None
    write_state(st)
    drop(systems("stage"))
    for name in os.listdir(systems()):
        if name.endswith(".part"):
            drop(systems(name))
    os.mkdir(systems("stage"), 0o700)
    own = systems("stage", "package.tar")
    copy_in(package + ".sig", own + ".sig", MAX_SIGNATURE)
    free = os.statvfs(systems())
    if free.f_bavail * free.f_frsize < MAX_PACKAGE + SPARE:
        raise Refused("SPACE", "too little space for the package")
    copy_in(package, own, MAX_PACKAGE)
    with opened(own) as (t, meta, entries):
        free = os.statvfs(systems())
        if free.f_bavail * free.f_frsize < meta["space"] + SPARE or free.f_favail < 2 * len(entries):
            raise Refused("SPACE", f"{(meta['space'] + SPARE) >> 20} MiB have to be free")
        name = meta["id"]
        if name in {running(), *(x[0] for x in read_select())}:
            raise Refused("ALREADY", f"{name} runs or is selected")
        drop(systems(name))
        part = systems(name + ".part")
        os.mkdir(part, 0o755)
        unpack(t, entries, part)
    os.sync()
    os.rename(part, systems(name))
    sync_dir(systems())
    st["fresh"] = name
    write_state(st)
    return {"id": name, **{key: meta[key] for key in ("base", "serial", "host")}}


def choose(name):
    st = read_state()
    refuse_in_trial()
    if (name, 1, "trial") in read_select():
        return {"id": name}
    if st["fresh"] != name:
        raise Refused("NOT_STAGED", f"{name} is not freshly unpacked")
    for path in TRIALS:
        if os.path.lexists(p(path)):
            raise Refused("TRIAL_RUNNING", "the installation or the kernel of this mower is still on trial")
    tree = systems(name)
    with opened(systems("stage", "package.tar")) as (_, _, entries):
        wrong = compare(tree, entries)
    if wrong is not None:
        raise Refused("PACKAGE", f"{wrong} changed since it was unpacked")
    st["fresh"] = None
    write_state(st)
    move_in(p("/"), tree)
    link_vendor(partition(), tree)
    share(tree)
    write_file(os.path.join(tree, ON_TRIAL.lstrip("/")), b"")
    install_init()
    os.sync()
    write_select([(name, 1, "trial")] + [x for x in read_select() if x[2] == "kept"])
    return {"id": name}


def confirm(name):
    if running() != name:
        raise Refused("NOT_RUNNING", f"{name} does not run")
    write_select([(name, TRIES, "kept")])
    remove(p(ON_TRIAL))
    os.makedirs(os.path.dirname(p(CONFIRMED)), exist_ok=True)
    write_file(p(CONFIRMED), b"")
    try:
        return {"id": name, "left": TRIES, **carry()}
    except (Refused, OSError):
        return {"id": name, "left": TRIES, "same": False}


def others():
    """The roots of the systems beside the running one that may still start."""
    now = running()
    return [systems(x[0]) for x in read_select() if x[1] > 0 and x[0] != now] + ([partition()] if now else [])


def carry():
    brought = []
    try:
        each(lambda tree: brought.append(bring(p("/"), tree, SETTINGS)), others())
    except (Refused, OSError):
        os.sync()
        raise
    if any(brought):
        os.sync()
    return {"same": True}


def all_same():
    try:
        return not any(different(p("/"), tree, SETTINGS) for tree in others())
    except (Refused, OSError):
        return False


def withdraw():
    refuse_in_trial()
    rows = read_select()
    left = [x for x in rows if x[2] != "trial"]
    if left != rows:
        write_select(left)
    return {"id": left[0][0] if left else None}


def deselect():
    now, rows = running(), read_select()
    if now and now == selected("kept"):
        carry()
    before = [x for x in rows if x[2] == "kept" and x[0] != now]
    write_select(before)
    return {"id": before[0][0] if before else None}


def cleanup():
    refuse_in_trial()
    keep = {running(), *(x[0] for x in read_select())}
    gone = [n for n in os.listdir(systems()) if ID.fullmatch(n.removesuffix(".part")) and n not in keep]
    write_state({**read_state(), "fresh": None})
    for name in gone + ["stage"]:
        drop(systems(name))
    return {"removed": sorted(gone)}


def guard_s():
    """After how many seconds of /proc/uptime base_init.sh ends a trial nobody confirmed."""
    with open(os.path.join(partition(), INSTALLED)) as f:
        return int(re.search(r"^GUARD_S=(\d+)$", f.read(), re.M)[1])


def version(root):
    """What the system under root is: the number bundles go by and the serial of its seed of mowbite-host, the commit
    time of the image."""
    with open(os.path.join(root, "usr/lib/mowbite/base")) as f:
        base = int(f.read())
    with open(os.path.join(root, "usr/lib/mowbite-host/bundle.json")) as f:
        return {"base": base, "serial": json.load(f)["serial"]}


def back():
    """The system the mower goes back to from the running one, id None for the one of the partition, and whether carry
    left nothing to do; None where there is none."""
    now = running()
    if now is None:
        return None
    name = next((x[0] for x in read_select() if x[2] == "kept" and x[1] > 0 and x[0] != now), None)
    return {"id": name, **version(systems(name) if name else partition()), "same": all_same()}


def status():
    st, rows, free = read_state(), read_select(), os.statvfs(p("/"))
    now, trial = running(), selected("trial")
    first = next((x for x in rows if x[1] > 0), None)
    return {"running": now, **version(p("/")), "back": back(),
            "selected": first and {"id": first[0], "left": first[1], "state": first[2]},
            "fresh": st["fresh"], "trial": trial, "kept": selected("kept"), "last": st["last"],
            "probe_until_uptime": guard_s() if now and now == trial else None,
            "free": free.f_bavail * free.f_frsize, "watchdog": os.path.exists(p("/dev/watchdog0"))}


CALLS = {"stage": (stage, 1), "choose": (choose, 1), "confirm": (confirm, 1), "carry": (carry, 0),
         "withdraw": (withdraw, 0), "deselect": (deselect, 0), "cleanup": (cleanup, 0), "settle": (settle, 0),
         "status": (status, 0)}


@contextlib.contextmanager
def locked():
    path = p("/run/mowbite/base-write.lock")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        until = time.monotonic() + LOCK_WAIT_S
        while True:
            try:
                fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except BlockingIOError:
                if time.monotonic() > until:
                    raise Refused("BUSY", "another call runs") from None
                time.sleep(0.2)
        yield


def main(args):
    if not args or args[0] not in CALLS or len(args) - 1 != CALLS[args[0]][1]:
        print(__doc__, file=sys.stderr)
        return 2
    call = CALLS[args[0]][0]
    os.umask(0o022)
    try:
        if args[0] in ("choose", "confirm") and not ID.fullmatch(args[1]):
            raise Refused("NOT_STAGED", "that is no id")
        if args[0] == "status":
            out = call()
        elif not os.path.isdir(systems()) and args[0] not in ("stage", "settle", "withdraw"):
            raise Refused("NOT_STAGED", "there is no second system")
        else:
            with locked():
                try:
                    out = call(*args[1:])
                finally:
                    write_file(p(STATUS), (json.dumps(status()) + "\n").encode(), 0o644)
    except Refused as e:
        print(json.dumps({"error": e.code, "message": str(e)}))
        return 1
    except OSError as e:
        print(json.dumps({"error": "FAILED", "message": str(e)}))
        return 1
    print(json.dumps(out))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
