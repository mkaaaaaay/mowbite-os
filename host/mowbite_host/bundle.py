"""A signed bundle: a root-owned copy of it, its signature, its bundle.json and what it needs before a switch.

A bundle is a tar.gz of one directory <revision>/ with bundle.json (format 2: component, revision, commit, serial,
date) beside what the component brings: os with base, platforms (the mowers it is built for, any without it), api,
api_break, min_app, runtime_packages, planner_interface, planner_files_version and bundled beside install/, planner/,
app/ and tools/; planner with version, interface, files_version and requires beside planner/; app with version and
api {min, max, break} beside app/; host with base beside mowbite_host/. Only the copy in the stage folder is checked
and unpacked: the file in the inbox may change after its signature was checked. What comes out of a bundle is never
run as root, but the host itself, and a bundle of the planner, the app or the host holds no machine code.

The kernel of a Tron comes as the package of platform/tron/kernel/package.sh, the same file the installer takes: a
tar.gz of kernel.json, boot.itb and modules.tar without a folder, signed for mowbite-kernel. Its revision is the
release of the kernel, its serial the build number in it. The host hands it on as it is; kernel-write of the rootfs
checks its signature again, unpacks and writes it.
"""
import json
import os
import re
import shutil
import stat
import subprocess
import sys
import tarfile

from mowbite_host import Refused, compat

FORMAT = 2
# The largest bundle of each component, checked before its signature.
MAX_BUNDLE = {"os": 300 * 1024 * 1024, "planner": 20 * 1024 * 1024, "app": 50 * 1024 * 1024,
              "host": 5 * 1024 * 1024, "kernel": 100 * 1024 * 1024, "base": 600 * 1024 * 1024}
# What a bundle of the component has to hold beside bundle.json.
NEEDS = {"planner": "planner/local_setup.bash", "app": "app/index.html", "host": "mowbite_host/__init__.py"}
MAX_SIGNATURE = 64 * 1024
# What the unpacked bundle may take of the free space beside it.
SPACE_MARGIN = 100 * 1024 * 1024
PRINCIPAL = "mowbite"
REVISION = re.compile(r"[0-9a-f]{7,40}")
KERNEL = "kernel"
# The release of a MowBite kernel as uname -r tells it; its second part is the build number, raised with every build.
KERNEL_RELEASE = re.compile(r"[0-9][0-9.]*-([0-9]+)-mowbite")
KERNEL_FILES = ("boot.itb", "kernel.json", "modules.tar")
BASE = "base"
BASE_FILES = ("base.json", "files.list", "root.tar.gz")
BASE_ID = re.compile(r"[0-9a-f]{12}")
MAX_JSON = 64 * 1024
# The reason of a bundle built for other platforms than the one of this mower.
PLATFORM_MISMATCH = "PLATFORM_MISMATCH"
# The user that runs the OS; the libraries of a bundle are checked as this user.
USER = "mowbite"


def namespace(component):
    return f"mowbite-{component}"


def run(args, **kwargs):
    return subprocess.run(args, capture_output=True, **{"text": True, **kwargs})


# args as USER when this process is root, else as itself (tests).
def as_user(args):
    if os.geteuid() != 0:
        return args
    return ["setpriv", f"--reuid={USER}", f"--regid={USER}", "--init-groups", "--no-new-privs", "--", *args]


# Copies src (a regular file, not a link, at most limit bytes) to dst in a folder only root writes; progress(done,
# total) after each MB.
def copy_in(src, dst, limit, progress=None):
    try:
        fd = os.open(src, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    except OSError as error:
        raise Refused("BAD_BUNDLE", f"{src} cannot be opened: {error.strerror}")
    with os.fdopen(fd, "rb") as source:
        info = os.fstat(source.fileno())
        if not stat.S_ISREG(info.st_mode):
            raise Refused("BAD_BUNDLE", f"{src} is no regular file")
        if info.st_size > limit:
            raise Refused("BAD_BUNDLE", f"{src} is larger than {limit // 1048576} MB")
        os.makedirs(os.path.dirname(dst), mode=0o700, exist_ok=True)
        with open(dst, "wb") as target:
            copied = 0
            while chunk := source.read(1 << 20):
                copied += len(chunk)
                if copied > limit:
                    raise Refused("BAD_BUNDLE", f"{src} grew past {limit // 1048576} MB while it was copied")
                target.write(chunk)
                if progress:
                    progress(copied, info.st_size)
            target.flush()
            os.fsync(target.fileno())


# [the end of each line of allowed_signers, from its key on, whose namespaces take in component].
def keys_for(signers, component):
    found = []
    for line in signers.splitlines():
        if line.lstrip().startswith("#") or 'namespaces="' not in line:
            continue
        spaces, _, key = line.split('namespaces="', 1)[1].partition('"')
        if namespace(component) in spaces.split(","):
            found.append(key.strip())
    return found


# signers for component. The lists out there do not name mowbite-base: a key for mowbite-host holds for it, both run as
# root. The list made of them goes beside the copy in folder.
def _signers_for(component, signers, folder):
    if component != BASE:
        return signers
    path = os.path.join(folder, "signers")
    with open(signers) as source, open(path, "w") as out:
        for key in keys_for(source.read(), "host"):
            out.write(f'{PRINCIPAL} namespaces="{namespace(BASE)}" {key}\n')
    return path


def verify(path, signature, component, signers):
    signers = _signers_for(component, signers, os.path.dirname(path))
    with open(path, "rb") as data:
        result = run(["ssh-keygen", "-Y", "verify", "-f", signers, "-I", PRINCIPAL, "-n", namespace(component),
                      "-s", signature], stdin=data, text=False)
    if result.returncode != 0:
        raise Refused("BAD_SIGNATURE", f"bad signature: {result.stderr.decode(errors='replace').strip()}")


class Bundle:
    """A copy in the stage folder whose signature holds for its component."""

    def __init__(self, path, meta, size):
        self.path = path
        self.meta = meta
        # Bytes once unpacked.
        self.size = size

    @property
    def revision(self):
        return self.meta["revision"]

    @property
    def serial(self):
        return self.meta["serial"]


def _copies(src, signature, stage_dir, limit, progress=None):
    shutil.rmtree(stage_dir, ignore_errors=True)
    os.makedirs(stage_dir, mode=0o700)
    path = os.path.join(stage_dir, "bundle.tar.gz")
    copy_in(signature, path + ".sig", MAX_SIGNATURE)
    copy_in(src, path, limit, progress)
    return path


# (meta, unpacked size) of a bundle of component.
def read(path, component):
    return {KERNEL: read_kernel_meta, BASE: read_base_meta}.get(component, read_meta)(path)


def _checked(path, component):
    meta, size = read(path, component)
    if meta["component"] != component:
        raise Refused("BAD_BUNDLE", f"the bundle is of {meta['component']}, not of {component}")
    return Bundle(path, meta, size)


# Copies src and its signature into stage, checks the signature for component and reads bundle.json.
def stage(src, signature, component, stage_dir, signers, progress=None):
    if component not in MAX_BUNDLE:
        raise Refused("BAD_BUNDLE", f"no component {component}")
    path = _copies(src, signature, stage_dir, MAX_BUNDLE[component], progress)
    verify(path, path + ".sig", component, signers)
    return _checked(path, component)


# As stage for a bundle given by hand: its component is the one whose namespace the signature holds for, nothing of
# the bundle is read before that.
def stage_any(src, signature, stage_dir, signers):
    path = _copies(src, signature, stage_dir, max(MAX_BUNDLE.values()))
    for component, limit in MAX_BUNDLE.items():
        try:
            verify(path, path + ".sig", component, signers)
        except Refused:
            continue
        if os.path.getsize(path) > limit:
            raise Refused("BAD_BUNDLE", f"{src} is larger than {limit // 1048576} MB")
        return _checked(path, component)
    raise Refused("BAD_SIGNATURE", f"the signature of {src} holds for no component")


def _integer(meta, key, default=None):
    value = meta.get(key, default)
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        raise Refused("BAD_BUNDLE", f"{key} in bundle.json is {value!r}, not a whole number")
    return value


# bundle.json of a signed bundle and the bytes it takes unpacked.
def read_meta(path):
    try:
        with tarfile.open(path) as tar:
            members = tar.getmembers()
            tops = {member.name.split("/", 1)[0] for member in members}
            if len(tops) != 1:
                raise Refused("BAD_BUNDLE", f"the bundle has to hold one directory, it holds {sorted(tops)}")
            top = tops.pop()
            if any(not member.name.isprintable() for member in members):
                raise Refused("BAD_BUNDLE", "a name in the bundle has a control character")
            member = tar.extractfile(f"{top}/bundle.json")
            meta = json.load(member)
    except (tarfile.TarError, KeyError, OSError, ValueError, AttributeError) as error:
        raise Refused("BAD_BUNDLE", f"the bundle cannot be read: {error}")
    if not isinstance(meta, dict) or meta.get("format") != FORMAT:
        raise Refused("BAD_BUNDLE", f"bundle format {meta.get('format') if isinstance(meta, dict) else '?'}, "
                                    f"this host reads {FORMAT}")
    if meta.get("revision") != top or not REVISION.fullmatch(top):
        raise Refused("BAD_BUNDLE", f"revision {meta.get('revision')} does not match the directory {top}")
    if not isinstance(meta.get("component"), str) or not isinstance(meta.get("runtime_packages", []), list):
        raise Refused("BAD_BUNDLE", "component or runtime_packages in bundle.json are missing or wrong")
    platforms = meta.get("platforms")
    if "platforms" in meta and (not platforms or not _names(platforms)):
        raise Refused("BAD_BUNDLE", f"platforms in bundle.json is {platforms!r}, not a list of names")
    if _integer(meta, "serial") == 0:
        raise Refused("BAD_BUNDLE", "serial in bundle.json is 0")
    _integer(meta, "base", 0)
    _check_fields(meta, {member.name for member in members if member.isfile()})
    return meta, sum(member.size for member in members)


# The build number of the MowBite kernel release, by which kernels are ordered; None for any other text.
def kernel_build(release):
    match = KERNEL_RELEASE.fullmatch(release) if isinstance(release, str) else None
    return int(match.group(1)) if match else None


def _sized(entry):
    return (isinstance(entry, dict) and isinstance(entry.get("size"), int) and not isinstance(entry["size"], bool)
            and entry["size"] > 0 and isinstance(entry.get("sha256"), str))


# What a signed kernel package says of itself, as the meta of a bundle (kernel: its kernel.json), and its bytes
# unpacked. Sizes and sums of its files are checked by kernel-write, which alone writes them.
def read_kernel_meta(path):
    try:
        with tarfile.open(path) as tar:
            members = tar.getmembers()
            if sorted(member.name for member in members) != list(KERNEL_FILES) or not all(
                    member.isfile() for member in members):
                raise Refused("BAD_BUNDLE", f"a kernel package holds the files {', '.join(KERNEL_FILES)} only")
            sizes = {member.name: member.size for member in members}
            if sizes["kernel.json"] > MAX_JSON:
                raise Refused("BAD_BUNDLE", "kernel.json is too large")
            said = json.load(tar.extractfile("kernel.json"))
    except (tarfile.TarError, KeyError, OSError, ValueError, AttributeError) as error:
        raise Refused("BAD_BUNDLE", f"the kernel package cannot be read: {error}")
    if not isinstance(said, dict) or said.get("schema") != 1:
        raise Refused("BAD_BUNDLE", "kernel.json is not of schema 1")
    build = kernel_build(said.get("release"))
    if not build:
        raise Refused("BAD_BUNDLE", f"release {said.get('release')!r} in kernel.json is no MowBite kernel with a build")
    if not _names([said.get("platform")]):
        raise Refused("BAD_BUNDLE", "kernel.json names no platform")
    for name, key in (("boot.itb", "boot_itb"), ("modules.tar", "modules_tar")):
        if not _sized(said.get(key)) or said[key]["size"] != sizes[name]:
            raise Refused("BAD_BUNDLE", f"{name} is not the size kernel.json names")
    meta = {"format": FORMAT, "component": KERNEL, "revision": said["release"], "serial": build, "date": None,
            "platforms": [said["platform"]], "kernel": said}
    return meta, sum(sizes.values())


# The same of a signed base system: its base.json. The files are checked by base_write.py, which alone writes them.
def read_base_meta(path):
    try:
        with tarfile.open(path, "r:") as tar:
            members = tar.getmembers()
            if [member.name for member in members] != list(BASE_FILES) or not all(m.isfile() for m in members):
                raise Refused("BAD_BUNDLE", f"a base system holds the files {', '.join(BASE_FILES)} only")
            if members[0].size > MAX_JSON:
                raise Refused("BAD_BUNDLE", "base.json is too large")
            said = json.load(tar.extractfile(members[0]))
    except (tarfile.TarError, OSError, ValueError) as error:
        raise Refused("BAD_BUNDLE", f"the base system cannot be read: {error}")
    if not isinstance(said, dict) or said.get("schema") != 1 or not _names([said.get("platform")]):
        raise Refused("BAD_BUNDLE", "base.json is not of schema 1 or names no platform")
    if not isinstance(said.get("id"), str) or not BASE_ID.fullmatch(said["id"]):
        raise Refused("BAD_BUNDLE", f"id {said.get('id')!r} in base.json is no id")
    if not all(compat.whole(said.get(key)) and said[key] > 0 for key in ("base", "serial", "host", "space")):
        raise Refused("BAD_BUNDLE", "base, serial, host or space in base.json is no number above 0")
    meta = {"format": FORMAT, "component": BASE, "revision": said["id"], "serial": said["serial"],
            "version": str(said["base"]), "platforms": [said["platform"]], "host": said["host"]}
    return meta, said["space"]


# What bundle.json of the planner and the app has to name, and the file the component is used through.
def _check_fields(meta, names):
    component = meta["component"]
    if component == "app":
        if compat.version_tuple(meta.get("version")) is None or not compat.valid_span(meta.get("api")):
            raise Refused("BAD_BUNDLE", "version or api {min, max, break} in bundle.json are missing or wrong")
    elif component == "planner":
        requires = meta.get("requires", {})
        if (not isinstance(meta.get("version"), str) or not compat.whole(meta.get("interface")) or
                not compat.whole(meta.get("files_version")) or not isinstance(requires, dict) or
                not all(isinstance(need, str) for need in requires.values())):
            raise Refused("BAD_BUNDLE", "version, interface, files_version or requires in bundle.json are missing "
                                        "or wrong")
    need = NEEDS.get(component)
    if need and f"{meta['revision']}/{need}" not in names:
        raise Refused("BAD_BUNDLE", f"the bundle has no {need}")


# The version of the rootfs or base image at path, 0 without one.
def base_version(path):
    try:
        with open(path) as f:
            return int(f.read().strip())
    except (OSError, ValueError):
        return 0


def missing_packages(packages):
    missing = []
    for package in packages:
        result = run(["dpkg-query", "-W", "-f", "${Status}", "--", str(package)])
        if result.returncode != 0 or result.stdout.strip() != "install ok installed":
            missing.append(str(package))
    return missing


# Whether a bundle.json (or a candidate or index entry from it) goes with the platform of this mower; one without
# platforms goes with any, and so does every one while the platform is unknown.
def fits_platform(meta, platform):
    platforms = meta.get("platforms")
    # Missing or empty: for every platform. Anything but a list of names fits none.
    if platforms is None or platforms == []:
        return True
    return _names(platforms) and (not platform or platform in platforms)


# Whether platforms is a list of names.
def _names(platforms):
    return isinstance(platforms, list) and all(isinstance(name, str) and name for name in platforms)


# Refused PLATFORM_MISMATCH when the bundle does not fit platform, the one of this mower.
def check_platform(bundle, platform):
    if not fits_platform(bundle.meta, platform):
        platforms = bundle.meta["platforms"]
        names = ", ".join(map(str, platforms)) if isinstance(platforms, list) else repr(platforms)
        raise Refused(PLATFORM_MISMATCH, f"the bundle is built for {names}, this mower is {platform}")


# Refused BASE_TOO_OLD when the rootfs is older than the bundle needs or misses a package it runs on.
def check_base(bundle, base_file):
    have = base_version(base_file)
    need = bundle.meta.get("base", 0)
    if need > have:
        raise Refused("BASE_TOO_OLD", f"the bundle needs base {need}, this mower has {have}")
    missing = missing_packages(bundle.meta.get("runtime_packages", []))
    if missing:
        raise Refused("BASE_TOO_OLD", f"runtime packages missing: {' '.join(missing)}")


# Prints each entry of requires {name: oldest version} on stdin that this python does not meet: python itself, any
# other name as an installed distribution.
REQUIRES_SCRIPT = """
import json, sys
from importlib import metadata

def numbers(text):
    found = []
    for part in text.split("."):
        digits = part[:len(part) - len(part.lstrip("0123456789"))]
        if not digits:
            break
        found.append(int(digits))
    return found

for name, need in sorted(json.load(sys.stdin).items()):
    if name == "python":
        have = ".".join(str(n) for n in sys.version_info[:3])
    else:
        try:
            have = metadata.version(name)
        except metadata.PackageNotFoundError:
            have = None
    if have is None or numbers(have) < numbers(need):
        print(f"{name} {need} (found {have or 'none'})")
"""


# Refused BASE_TOO_OLD when the python of the rootfs, asked as USER, misses what the bundle requires.
def check_requires(bundle, env):
    requires = bundle.meta.get("requires")
    if not requires:
        return
    result = run(as_user([sys.executable, "-I", "-c", REQUIRES_SCRIPT]), input=json.dumps(requires), env=env,
                 timeout=60)
    if result.returncode != 0:
        raise Refused("BASE_TOO_OLD", f"what the bundle requires cannot be checked: {result.stderr.strip()[-300:]}")
    if result.stdout.strip():
        raise Refused("BASE_TOO_OLD", "the bundle requires " + ", ".join(result.stdout.splitlines()))


# freed: bytes that could be let go there before it.
def check_space(bundle, folder, freed=0):
    free = shutil.disk_usage(folder).free + freed
    if bundle.size + SPACE_MARGIN > free:
        raise Refused("UPDATE_NO_SPACE", f"the bundle needs {(bundle.size + SPACE_MARGIN) // 1048576} MB in {folder}, "
                                  f"{free // 1048576} MB are free")


# The members of tar; progress(bytes, bundle.size) after each one is unpacked.
def _counted(tar, total, progress):
    done = 0
    for member in tar:
        yield member
        done += member.size
        progress(done, total)


# Unpacks into <opt>/.<revision>.partial, then renames it to <opt>/<revision>; owned by root, writable only by it.
def unpack(bundle, opt, progress=None):
    revision = bundle.revision
    partial = os.path.join(opt, f".{revision}.partial")
    shutil.rmtree(partial, ignore_errors=True)
    os.makedirs(partial)
    try:
        with tarfile.open(bundle.path) as tar:
            tar.extractall(partial, members=_counted(tar, bundle.size, progress) if progress else None,
                           filter="data")
    except (tarfile.TarError, OSError) as error:
        shutil.rmtree(partial, ignore_errors=True)
        raise Refused("BAD_BUNDLE", f"the bundle cannot be unpacked: {error}")
    os.sync()
    return partial


def _is_elf(path):
    try:
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    except OSError:
        return False
    with os.fdopen(fd, "rb") as f:
        return stat.S_ISREG(os.fstat(f.fileno()).st_mode) and f.read(4) == b"\x7fELF"


# Sources os-setup for the tree and runs ldd on each file named on stdin, as USER.
LDD_SCRIPT = 'set -eu; source "$1" "$2"; while IFS= read -r f; do echo "== $f"; ldd "$f" 2>&1 || true; done'


# The files of machine code in the tree at root.
def elf_files(root):
    files = []
    for folder, _, names in os.walk(root):
        files += [os.path.join(folder, name) for name in names if _is_elf(os.path.join(folder, name))]
    return files


# Files of the tree at root whose libraries are not found in the environment of the OS: [text].
def unresolved_libraries(root, os_setup, env):
    files = elf_files(root)
    if not files:
        return []
    result = run(as_user(["bash", "-c", LDD_SCRIPT, "ldd-check", os_setup, root]), input="\n".join(files) + "\n",
                 env=env, timeout=600)
    if result.returncode != 0:
        return [f"the environment of {root} cannot be set up: {result.stderr.strip()}"]
    problems, path, bad = [], None, []

    def close():
        if path and bad:
            problems.append(f"{os.path.relpath(path, root)}: {'; '.join(bad)}")
    for line in result.stdout.splitlines():
        if line.startswith("== "):
            close()
            path, bad = line[3:], []
        elif "not found" in line or "error while loading" in line:
            bad.append(line.strip())
    close()
    return problems


PARSE_SCRIPT = """
import ast, sys
for path in sys.stdin.read().splitlines():
    try:
        with open(path, "rb") as f:
            ast.parse(f.read(), path)
    except (OSError, SyntaxError, ValueError) as error:
        print(f"{path}: {error}")
"""


# Python files of the tree at root that do not parse, checked as the user mowbite: [text].
def unparsable_python(root, env):
    paths = [os.path.join(folder, name) for folder, _, names in os.walk(root) for name in names if name.endswith(".py")]
    result = run(as_user([sys.executable, "-I", "-c", PARSE_SCRIPT]), input="\n".join(paths) + "\n", env=env,
                 timeout=120)
    if result.returncode != 0:
        return [f"the files of {root} cannot be read: {result.stderr.strip()[-300:]}"]
    return [line.replace(root + os.sep, "", 1) for line in result.stdout.splitlines()]
