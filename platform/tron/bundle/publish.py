"""Publishes signed bundles for the updater of mowbite-host (host/mowbite_host/net.py): each bundle as release
<component>-<revision> of the release repo with its .sig, then index.json with a new serial, signed for mowbite-index.

  python3 -I publish.py [--stable] [--notes <notes.json>] <private key> <bundle.tar.gz>...
  python3 -I publish.py --listed [--stable] [--notes <notes.json>] <private key> <bundle.tar.gz>...
  python3 -I publish.py --base [--stable] <private key> <platform>-base-<revision>=<base.json built here>...
  python3 -I publish.py --promote [--notes <notes.json>] <private key> <component>-<revision>
  python3 -I publish.py --approve <private key> <mowbite-kernel package>
  python3 -I publish.py --image <private key> os-<revision> <image> <folder of models>
  python3 -I publish.py --restore

preview by default, --stable and --promote (preview to stable) only on the owner's word. Each bundle of any component
has to hold for allowed_signers of the rootfs (or MOWBITE_SIGNERS); one with a model or the NPU runtime of the vendor
in it, or a revision the index names already, is refused. Signing (sign-bundle.sh, with the test gate of the
component) comes before. One publish at a time on this PC (LOCK). The index keeps the newest KEEP entries per
component and channel, and the planner and the app a kept OS brings (brings of its entry): the installer needs them
beside it. An OS needs --notes, what it brings for its users as {"de": text, "en": text}, one thing a line, at most
net.MAX_NOTE characters each: since the release before for a preview, since the last stable one for --promote and
--stable. The app shows them before the update (update.news). Releases stay. Needs gh logged in with write access to
the repo; GH runs another gh (tests).
--listed names bundles whose release is already there with the same file. --base names base systems of the installer
by their release with the base.json that was built here, which the one of the release has to equal: the index signs its
sum (<platform>-base, base number); updaters take no such entry, the installer takes the newest base an OS bundle fits
from it.
A kernel package of the installer (mowbite-kernel-<release>.tar.gz of platform/tron/kernel/package.sh, signed for
mowbite-kernel) is published like a bundle: component kernel, its release as revision, its build number as serial. So
is a base system for the app (mowbite-base-<id>.tar of platform/tron/rootfs/make-image.sh --update, signed for
mowbite-base with a key that holds for mowbite-host): component base, its id as revision.
--approve replaces the package of a kernel in the index by one that differs in nothing but its approved lists, which
only grow: the same kernel for more Trons. Its entry keeps the channel. A mower that has the old package loads the
new one.
--image adds the container image of an OS in the index (IMAGE, by its digest) to its entry, for mowers that run the
OS with Docker: the MowBite Updater of a mower on OpenMower offers it to the mowers models.txt of the folder names
(docker/mower/models). The image has to be public, built from the commit of the entry and for arm64; the files of the
folder go into the release first (models.json with each picture's type, sum and size), then the entry gets image and
the platforms of the models. A stable entry with an image is offered to every such mower.
--restore puts up the index of the last publish again, which is kept on this PC (KEPT): one that broke off between
index.json.sig and index.json leaves a pair no mower takes. Not over an index that holds and is as new.
"""
import argparse
import collections
import fcntl
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
import time
import urllib.parse

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "host"))
from mowbite_host import Refused, bundle, net, origin  # noqa: E402

REPO = "/".join(urllib.parse.urlsplit(net.BASE).path.strip("/").split("/")[:2])
SIGNERS = os.environ.get("MOWBITE_SIGNERS") or os.path.join(HERE, "..", "rootfs", "files", "etc", "mowbite",
                                                            "allowed_signers")
INDEX_TAG = net.INDEX_URL[len(net.BASE):].split("/")[0]
KEEP = 10
# What the installer and the MowBite Updater read of the index, in bytes; the mower takes more.
MAX_INDEX = 256 * 1024
LOCK = os.path.expanduser(os.environ.get("MOWBITE_PUBLISH_LOCK", "~/.local/state/mowbite-sign/publish.lock"))
KEPT = os.path.join(os.path.dirname(LOCK), "index")
# Never published: models and the NPU runtime of the vendor.
VENDOR = re.compile(r"\.rknn$|librknnrt", re.IGNORECASE)
# The image of an OS release and the name of the release as the MowBite Updater reads them from the index.
IMAGE = re.compile(r"ghcr\.io/mkaaaaaay/mowbite-os:[A-Za-z0-9][A-Za-z0-9._-]*@sha256:[0-9a-f]{64}")
OS_RELEASE = re.compile(r"os-[0-9a-f]{12}")
# What the MowBite Updater takes of a release, in bytes: models.txt, models.json, a picture, the pictures together.
MAX_MODELS_TXT, MAX_MODELS_JSON, MAX_PICTURE, MAX_PICTURES = 16384, 65536, 262144, 1048576
PICTURES = {".svg": "image/svg+xml", ".png": "image/png"}
MODEL_KEY = re.compile(r"[a-z0-9-]{1,32}")
MODEL_VALUE = re.compile(r"[A-Za-z0-9._-]+(,[A-Za-z0-9._-]+)*")
# What a model is told by: a key of OpenMower's .env or a path of mower_params.yaml.
MODEL_FACT = re.compile(r"[A-Z][A-Z0-9_]{0,63}|[a-z0-9_]+(/[a-z0-9_]+)+")
SRC = os.path.join(HERE, "..", "..", "..", "src")


class Stop(Exception):
    pass


def gh(*args, check=True):
    result = subprocess.run([os.environ.get("GH", "gh"), *args, "-R", REPO], capture_output=True, text=True)
    if check and result.returncode != 0:
        raise Stop(f"gh {' '.join(args)}: {result.stderr.strip()}")
    return result


def sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as f:
        while chunk := f.read(1 << 20):
            digest.update(chunk)
    return digest.hexdigest()


# The index of the release repo, an empty one before the first.
def current_index(work):
    if gh("release", "view", INDEX_TAG, check=False).returncode != 0:
        return {"schema": net.SCHEMA, "serial": 0, "bundles": []}
    gh("release", "download", INDEX_TAG, "-p", origin.INDEX, "-p", origin.INDEX + ".sig", "-D", work, "--clobber")
    path = os.path.join(work, origin.INDEX)
    try:
        bundle.verify(path, path + ".sig", "index", SIGNERS)
    except Refused as why:
        raise Stop(f"the index of {REPO} does not hold: {why}")
    with open(path) as f:
        return json.load(f)


# file of the release tag, downloaded.
def fetched(tag, file, work):
    folder = os.path.join(work, "releases", tag)
    os.makedirs(folder, exist_ok=True)
    gh("release", "download", tag, "-p", file, "-D", folder, "--clobber")
    return os.path.join(folder, file)


# The bundle of an entry from its release.
def fetched_bundle(entry, work):
    path = fetched(entry["release"], entry["file"], work)
    if sha256(path) != entry["sha256"]:
        raise Stop(f"release {entry['release']} holds another {entry['file']}")
    return path


# Of an OS, for its entry: the releases of the planner and the app it brings.
def brings(meta):
    parts = meta.get("bundled") or {}
    return {"brings": sorted(f"{component}-{part['revision']}" for component, part in parts.items())} if parts else {}


# What path says an OS brings for its users.
def notes_from(path):
    try:
        with open(path) as f:
            notes = json.load(f)
    except (OSError, ValueError) as why:
        raise Stop(f"{path}: {why}")
    if not isinstance(notes, dict) or set(notes) != set(net.LANGUAGES) or net.notes_of({"notes": notes}) is None:
        raise Stop(f"{path} is no {{{', '.join(net.LANGUAGES)}}} with texts of at most {net.MAX_NOTE} characters")
    notes = {name: text.strip() for name, text in notes.items()}
    if any(ord(char) < 32 and char != "\n" for text in notes.values() for char in text):
        raise Stop(f"{path} holds control characters")
    return notes


# Gives notes to the OS among entries, which has to have some; one OS at a time, as they are of one.
def put_notes(entries, notes):
    systems = [entry for entry in entries if entry["component"] == "os"]
    if len(systems) != (1 if notes else 0):
        raise Stop("--notes belong to one OS and an OS needs them")
    for entry in systems:
        entry["notes"] = notes


# The files in the bundle at path; of a base system those of its files.list.
def names_in(path, component):
    with tarfile.open(path) as tar:
        if component != bundle.BASE:
            return tar.getnames()
        return [json.loads(line)[0] for line in tar.extractfile("files.list")]


# The index entry of a signed bundle.
def entry_of(path, channel):
    try:
        meta, _ = bundle.read(path, origin.component_of(os.path.basename(path)))
        bundle.verify(path, path + ".sig", meta["component"], SIGNERS)
    except (Refused, KeyError) as why:
        raise Stop(f"{path}: {why}")
    component, size = meta["component"], os.path.getsize(path)
    if component not in bundle.MAX_BUNDLE or size > bundle.MAX_BUNDLE[component]:
        raise Stop(f"{path}: component {component}, {size} bytes: no bundle the updater takes")
    vendor = [name for name in names_in(path, component) if VENDOR.search(name)]
    if vendor:
        raise Stop(f"{path} holds files of the vendor that are never published: {', '.join(vendor[:5])}")
    name = os.path.basename(path)
    wanted = f"mowbite-{component}-{meta['revision']}.tar{'' if component == bundle.BASE else '.gz'}"
    if name != wanted:
        raise Stop(f"{path}: the name is not {wanted}")
    return {"component": component, "revision": meta["revision"], "serial": meta["serial"],
            "date": meta.get("date", meta["serial"]), "size": size, "sha256": sha256(path), "file": name,
            "url": f"{component}-{meta['revision']}/{name}", "release": f"{component}-{meta['revision']}",
            "channel": channel,
            **{key: meta[key] for key in origin.FIELDS if key in meta}, **brings(meta)}


# The index entry of the kernel package at path in place of old, its entry so far.
def approved_entry_of(path, named, work):
    entry = entry_of(path, "preview")
    old = named.get(entry["release"])
    if entry["component"] != bundle.KERNEL or old is None:
        raise Stop(f"{entry['release']} is no kernel in the index")
    entry["channel"] = old["channel"]
    was, now = (dict(bundle.read(p, bundle.KERNEL)[0]["kernel"]) for p in (fetched_bundle(old, work), path))
    before, after = was.pop("approved"), now.pop("approved")
    if was != now:
        raise Stop(f"{path} holds another kernel than {entry['release']}")
    if set(before) != set(after) or any(not set(before[key]) <= set(after[key]) for key in before) or before == after:
        raise Stop(f"{path} approves no more Trons than {entry['release']}, or no longer all of them")
    return entry


# The index entry of a release that holds path as it is.
def listed_entry_of(path, channel, work):
    entry = entry_of(path, channel)
    if gh("release", "view", entry["release"], check=False).returncode != 0:
        raise Stop(f"there is no release {entry['release']}")
    fetched_bundle(entry, work)
    return entry


# The index entry of a base system of the installer, from base.json of its release <platform>-base-<revision>.
def base_entry_of(item, channel, work):
    tag, _, built = item.partition("=")
    if not os.path.isfile(built):
        raise Stop(f"{tag} needs the base.json that was built here: {tag}=<base.json>")
    path = fetched(tag, "base.json", work)
    if sha256(path) != sha256(built):
        raise Stop(f"release {tag} holds another base.json than {built}")
    try:
        with open(path) as f:
            sidecar = json.load(f)
        platform, number = sidecar["platform"], sidecar["base"]
    except (OSError, ValueError, KeyError, TypeError) as why:
        raise Stop(f"base.json of {tag}: {why}")
    component = f"{platform}-base"
    revision = tag[len(component) + 1:]
    if not tag.startswith(component + "-") or not re.fullmatch(r"[a-z0-9][a-z0-9.]*", revision):
        raise Stop(f"{tag} is no {component}-<revision>")
    if not isinstance(number, int) or isinstance(number, bool) or number < 1:
        raise Stop(f"base.json of {tag}: base is no number from 1 on")
    now = int(time.time())
    return {"component": component, "revision": revision, "serial": now, "date": now,
            "size": os.path.getsize(path), "sha256": sha256(path), "file": "base.json", "url": f"{tag}/base.json",
            "release": tag, "channel": channel, "base": number}


# Stops unless image is public, has a linux/arm64 part and was built from the commit revision names.
def check_image(image, revision):
    if not IMAGE.fullmatch(image):
        raise Stop(f"{image} is no {IMAGE.pattern}")
    result = subprocess.run([os.environ.get("DOCKER", "docker"), "buildx", "imagetools", "inspect", image,
                             "--format", "{{json .Image}}"], capture_output=True, text=True)
    if result.returncode != 0:
        raise Stop(f"{image} cannot be read without a login: {result.stderr.strip()}")
    try:
        found = json.loads(result.stdout)
        # A list of images answers with one entry per platform, a single image with its own.
        one = found.get("linux/arm64", found)
        built_for = (one.get("os"), one.get("architecture"))
        labels = (one["config"].get("Labels") or {}) if built_for == ("linux", "arm64") else None
    except (ValueError, AttributeError, KeyError, TypeError) as why:
        raise Stop(f"{image}: its configuration cannot be read: {why!r}")
    if labels is None:
        raise Stop(f"{image} has no image for linux/arm64")
    commit = labels.get("org.opencontainers.image.revision", "")
    if not commit.startswith(revision):
        raise Stop(f"{image} is built from {commit or 'an unknown commit'}, not from {revision}")
    for label in ("mowbite.min_app", "mowbite.xcore.firmware.major", "mowbite.xcore.services"):
        if not labels.get(label):
            raise Stop(f"{image} has no label {label}")


# The files of folder for a release, written to work: models.txt as it is, models.json with a line per model (its
# texts and its picture's type, sum and size) and the pictures. Returns their paths and the platforms of the models.
# What the updater or the app would leave out stops here.
def models_of(folder, work):
    try:
        with open(os.path.join(folder, "models.txt")) as f:
            lines = f.read().splitlines()
        with open(os.path.join(folder, "models.json")) as f:
            texts = json.load(f)
    except (OSError, ValueError) as why:
        raise Stop(f"{folder}: {why}")
    rows, pictures, platforms = [], [], []
    for line in lines:
        fields = line.split()
        if not fields or fields[0].startswith("#"):
            continue
        key = fields.pop(0)
        pairs = [field.partition("=") for field in fields]
        names = [name for name, _, _ in pairs]
        facts = {name: value for name, _, value in pairs}
        if not MODEL_KEY.fullmatch(key) or any(key == row[0] for row in rows):
            raise Stop(f"models.txt: {key} is no key or there twice")
        if len(set(names)) != len(names) or not all(MODEL_VALUE.fullmatch(value) for value in facts.values()):
            raise Stop(f"models.txt: {key} has a field twice or one without <name>=<value[,value]>")
        platform = facts.pop("platform", "")
        if not os.path.isdir(os.path.join(SRC, "platform_" + platform)):
            raise Stop(f"models.txt: {key} names no platform of this tree")
        if facts.pop("confirm", "") != "owner" or not facts or not all(map(MODEL_FACT.fullmatch, facts)):
            raise Stop(f"models.txt: {key} needs confirm=owner and values of the mower to fit, by .env key or path")
        said = texts.get(key) if isinstance(texts, dict) else None
        try:
            ok = bool(said["texts"]["en"]["name"]) and all(
                isinstance(text, str) for language in said["texts"].values() for text in language.values())
        except (KeyError, TypeError, AttributeError):
            ok = False
        if not ok:
            raise Stop(f"models.json: {key} needs texts of strings per language, at least en with name")
        found = [key + ending for ending in PICTURES if os.path.isfile(os.path.join(folder, key + ending))]
        if len(found) != 1:
            raise Stop(f"{folder}: {key} needs one picture, {' or '.join(key + ending for ending in PICTURES)}")
        picture = os.path.join(folder, found[0])
        size = os.path.getsize(picture)
        if size > MAX_PICTURE:
            raise Stop(f"{picture} has more than {MAX_PICTURE} bytes")
        pictures.append(picture)
        rows.append((key, {"texts": said["texts"],
                           "image": {"type": PICTURES[os.path.splitext(picture)[1]], "sha256": sha256(picture),
                                     "bytes": size}}))
        if platform not in platforms:
            platforms.append(platform)
    if not rows or set(texts) != {key for key, _ in rows}:
        raise Stop("models.txt and models.json do not name the same models, at least one")
    if sum(model["image"]["bytes"] for _, model in rows) > MAX_PICTURES:
        raise Stop(f"the pictures have more than {MAX_PICTURES} bytes together")
    out = os.path.join(work, "models")
    os.makedirs(out)
    written = [os.path.join(out, "models.txt"), os.path.join(out, "models.json")]
    with open(written[0], "w") as f:
        f.write("\n".join(lines) + "\n")
    # A model per line: the updater reads it without a parser.
    with open(written[1], "w") as f:
        f.write("{\n" + ",\n".join(f"{json.dumps(key)}: {json.dumps(model)}" for key, model in rows) + "\n}\n")
    for path, limit in zip(written, (MAX_MODELS_TXT, MAX_MODELS_JSON)):
        if os.path.getsize(path) > limit:
            raise Stop(f"{os.path.basename(path)} has more than {limit} bytes")
    return written + pictures, platforms


# The newest KEEP per component and channel, and what a kept OS brings.
def keep_newest(entries):
    count, kept = collections.Counter(), set()
    for entry in sorted(entries, key=lambda e: e["serial"], reverse=True):
        row = entry["component"], entry["channel"]
        count[row] += 1
        if count[row] <= KEEP:
            kept |= {entry["release"], *entry.get("brings", ())}
    return sorted((e for e in entries if e["release"] in kept), key=lambda e: (e["component"], -e["serial"]))


# The index with one bundle per line, each line a whole JSON value: the MowBite Updater reads it with busybox only.
def index_text(index):
    head = [f"{json.dumps(key)}: {json.dumps(value)}," for key, value in index.items() if key != "bundles"]
    bundles = [json.dumps(entry, separators=(",", ":")) for entry in index["bundles"]]
    return "\n".join(["{", *head, '"bundles": [', ",\n".join(bundles), "]", "}", ""])


def write_index(work, index, key):
    bundles = keep_newest([{**entry, "release": entry["url"].split("/")[0]} for entry in index["bundles"]])
    index = {**index, "schema": net.SCHEMA, "serial": max(index["serial"] + 1, int(time.time())),
             "date": int(time.time()), "bundles": bundles}
    path = os.path.join(work, "new", origin.INDEX)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write(index_text(index))
    if os.path.getsize(path) > MAX_INDEX:
        raise Stop(f"the index has {os.path.getsize(path)} bytes, more than {MAX_INDEX}")
    subprocess.run(["ssh-keygen", "-q", "-Y", "sign", "-f", key, "-n", bundle.namespace("index"), path],
                   check=True, stdin=subprocess.DEVNULL)
    try:
        bundle.verify(path, path + ".sig", "index", SIGNERS)
    except Refused as why:
        raise Stop(f"the new index does not hold for allowed_signers: {why}")
    return path, index["serial"]


# Kept before the upload, for --restore.
def keep_index(path):
    os.makedirs(KEPT, exist_ok=True)
    for name in (origin.INDEX, origin.INDEX + ".sig"):
        shutil.copyfile(os.path.join(os.path.dirname(path), name), os.path.join(KEPT, name + ".new"))
    for name in (origin.INDEX, origin.INDEX + ".sig"):
        os.replace(os.path.join(KEPT, name + ".new"), os.path.join(KEPT, name))


def restore_index(work):
    path = os.path.join(KEPT, origin.INDEX)
    try:
        bundle.verify(path, path + ".sig", "index", SIGNERS)
        with open(path) as f:
            serial = json.load(f)["serial"]
    except (Refused, OSError, ValueError, KeyError) as why:
        raise Stop(f"no index of a last publish that holds in {KEPT}: {why}")
    try:
        live = current_index(work)["serial"]
    except Stop:
        live = 0
    if live >= serial:
        raise Stop(f"the index of {REPO} holds and has serial {live}, the kept one {serial}")
    upload_index(path, fresh=False)
    return serial


def upload_index(path, fresh):
    files = (path + ".sig", path)
    if fresh:
        gh("release", "create", INDEX_TAG, *files, "--title", INDEX_TAG, "--notes", "Index of the releases",
           "--latest=false")
    else:
        gh("release", "upload", INDEX_TAG, *files, "--clobber")


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--stable", action="store_true")
    parser.add_argument("--promote", action="store_true")
    parser.add_argument("--listed", action="store_true")
    parser.add_argument("--base", action="store_true")
    parser.add_argument("--image", action="store_true")
    parser.add_argument("--approve", action="store_true")
    parser.add_argument("--restore", action="store_true")
    parser.add_argument("--notes")
    parser.add_argument("key", nargs="?")
    parser.add_argument("items", nargs="*")
    args = parser.parse_args(argv)
    if args.restore != (not args.key) or args.restore != (not args.items):
        parser.error("the private key and what to publish, or --restore alone")
    if args.promote + args.listed + args.base + args.image + args.approve > 1:
        parser.error("one of --promote, --listed, --base, --image and --approve")
    if args.approve and (args.stable or args.notes or len(args.items) != 1):
        parser.error("--approve takes one kernel package, no --stable and no --notes")
    if args.image and len(args.items) != 3:
        parser.error("--image takes os-<revision>, the image and the folder of models")
    if args.notes and (args.image or args.base):
        parser.error("--image and --base take no --notes")
    os.makedirs(os.path.dirname(LOCK), exist_ok=True)
    try:
        with open(LOCK, "w") as lock, tempfile.TemporaryDirectory(prefix="mowbite-publish-") as work:
            fcntl.flock(lock, fcntl.LOCK_EX)
            if args.restore:
                print(f"index serial {restore_index(work)} is up again")
                return 0
            notes = notes_from(args.notes) if args.notes else None
            index = current_index(work)
            fresh = index["serial"] == 0 and not index["bundles"]
            named = {f"{e['component']}-{e['revision']}": e for e in index["bundles"]}
            if args.promote:
                missing = [tag for tag in args.items if tag not in named]
                if missing:
                    raise Stop(f"{missing[0]} is not in the index")
                put_notes([named[tag] for tag in args.items], notes)
                for tag in args.items:
                    entry = named[tag]
                    entry["channel"] = "stable"
                    # An OS listed before its entry told what it brings.
                    if entry["component"] == "os" and "brings" not in entry:
                        entry.update(brings(bundle.read_meta(fetched_bundle(entry, work))[0]))
                    gh("release", "edit", tag, "--prerelease=false", "--latest=false")
            elif args.image:
                tag, image, folder = args.items
                entry = named.get(tag)
                if not OS_RELEASE.fullmatch(tag) or entry is None or not entry.get("platforms"):
                    raise Stop(f"{tag} is no OS with platforms in the index")
                if entry.get("image", image) != image:
                    raise Stop(f"{tag} names the image {entry['image']} already")
                check_image(image, entry["revision"])
                files, platforms = models_of(folder, work)
                gh("release", "upload", tag, *files, "--clobber")
                entry["image"] = image
                entry["platforms"] += [name for name in platforms if name not in entry["platforms"]]
            elif args.approve:
                entry = approved_entry_of(args.items[0], named, work)
                gh("release", "upload", entry["release"], args.items[0] + ".sig", args.items[0], "--clobber")
                index["bundles"][index["bundles"].index(named[entry["release"]])] = entry
            elif args.listed or args.base:
                channel = "stable" if args.stable else "preview"
                entries = [listed_entry_of(item, channel, work) if args.listed else base_entry_of(item, channel, work)
                           for item in args.items]
                put_notes(entries, notes)
                for entry in entries:
                    if entry["release"] in named:
                        raise Stop(f"{entry['release']} is in the index already")
                    named[entry["release"]] = entry
                    index["bundles"].append(entry)
            else:
                channel = "stable" if args.stable else "preview"
                entries = [entry_of(path, channel) for path in args.items]
                put_notes(entries, notes)
                for path, entry in zip(args.items, entries):
                    tag = entry["url"].split("/")[0]
                    if tag in named:
                        raise Stop(f"{tag} is in the index already")
                    flags = ["--prerelease"] if channel == "preview" else []
                    gh("release", "create", tag, path + ".sig", path, "--title", tag, "--notes",
                       f"{entry['component']} {entry['revision']}, serial {entry['serial']}, {channel}",
                       "--latest=false", *flags)
                    index["bundles"].append(entry)
            path, serial = write_index(work, index, args.key)
            keep_index(path)
            upload_index(path, fresh)
            print(f"index serial {serial}: {', '.join(args.items)}")
    except Stop as why:
        print(f"publish: {why}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
