#!/usr/bin/python3 -I
"""The base system as an update for the app: <out dir>/mowbite-base-<id>.tar with base.json, files.list and root.tar.gz,
taken from the tar make-image.sh --update puts together. files.list names every folder, file and link with mode,
owner, size, sha256 and capability; its sha256 gives the id. serial is the one of the seed of mowbite-host in it (the
commit time), host the oldest serial of mowbite-host that may put it on a mower. base_write.py unpacks it there.
Left out: what only the first installation needs, device files and what a running system fills. Unsigned; sign with
  ssh-keygen -Y sign -f <private key> -n mowbite-base <package>
  make-update.py <all .tar> <out dir> <host serial>
"""
import gzip
import hashlib
import io
import json
import os
import re
import sys
import tarfile
import tempfile

# The trial of the first installation would send a mower without a cable into the loader.
LEFT_OUT = re.compile(r"etc/mowbite/probezeit|var/lib/mowbite/pack|lost\+found|(dev|proc|sys|run|tmp)/.*")
CAPABILITY = "SCHILY.xattr.security.capability"
KINDS = {tarfile.DIRTYPE: "dir", tarfile.SYMTYPE: "link", tarfile.REGTYPE: "file", tarfile.AREGTYPE: "file",
         tarfile.LNKTYPE: "file"}


def name_of(member):
    return os.path.normpath(member.name).lstrip("/")


def collect(t):
    """{path: member} of the archive t; later entries replace earlier ones, as mke2fs takes them."""
    out = {}
    for m in t:
        name = name_of(m)
        if name != "." and not LEFT_OUT.fullmatch(name):
            if m.type not in KINDS:
                raise SystemExit(f"{name} is neither folder, file nor link")
            out[name] = m
    return out


def data_of(t, found, name):
    m = found[name]
    while m.islnk():
        m = found[os.path.normpath(m.linkname)]
    return t.extractfile(m).read()


def main(source, folder, host):
    rows, space = [], 0
    with tarfile.open(source, "r:", errors="surrogateescape") as t, \
            tempfile.NamedTemporaryFile(dir=folder, suffix=".root") as root:
        found = collect(t)
        with gzip.GzipFile(filename="", fileobj=root, mode="wb", compresslevel=9, mtime=0) as z, \
                tarfile.open(fileobj=z, mode="w", format=tarfile.PAX_FORMAT) as out:
            for name in sorted(found, key=lambda x: x.split("/")):
                m, kind = found[name], KINDS[found[name].type]
                data = data_of(t, found, name) if kind == "file" else b""
                what = hashlib.sha256(data).hexdigest() if kind == "file" else m.linkname if kind == "link" else ""
                cap = m.pax_headers.get(CAPABILITY, "").encode("utf-8", "surrogateescape").hex()
                rows.append([name, kind, m.mode & 0o7777, m.uid, m.gid, len(data), what, cap])
                space += -(-len(data) // 4096) * 4096 + (4096 if kind == "dir" else 0)
                n = tarfile.TarInfo(name)
                n.type = {"dir": tarfile.DIRTYPE, "link": tarfile.SYMTYPE, "file": tarfile.REGTYPE}[kind]
                n.mode, n.uid, n.gid, n.mtime, n.size = m.mode & 0o7777, m.uid, m.gid, int(m.mtime), len(data)
                n.linkname = m.linkname if kind == "link" else ""
                out.addfile(n, io.BytesIO(data))
        root.flush()
        listed = "".join(json.dumps(r) + "\n" for r in rows).encode()
        base = int(data_of(t, found, "usr/lib/mowbite/base"))
        serial = json.loads(data_of(t, found, "usr/lib/mowbite-host/bundle.json"))["serial"]
        with open(root.name, "rb") as f:
            named = {"size": os.path.getsize(root.name), "sha256": hashlib.file_digest(f, "sha256").hexdigest()}
        sha = hashlib.sha256(listed).hexdigest()
        meta = {"schema": 1, "platform": "tron", "base": base, "serial": serial, "host": int(host), "id": sha[:12],
                "list": {"size": len(listed), "sha256": sha}, "root": named, "space": space}
        package = os.path.join(folder, f"mowbite-base-{sha[:12]}.tar")
        with open(package, "xb") as f, tarfile.open(fileobj=f, mode="w", format=tarfile.USTAR_FORMAT) as out:
            for name, data in (("base.json", json.dumps(meta, indent=1, sort_keys=True).encode()),
                               ("files.list", listed)):
                n = tarfile.TarInfo(name)
                n.size = len(data)
                out.addfile(n, io.BytesIO(data))
            n = tarfile.TarInfo("root.tar.gz")
            n.size = named["size"]
            with open(root.name, "rb") as r:
                out.addfile(n, r)
    print(f"{package}: base {base}, serial {serial}, host {host}, {len(rows)} entries, {space >> 20} MiB unpacked,"
          f" {os.path.getsize(package) >> 20} MiB")


if __name__ == "__main__":
    if len(sys.argv) != 4:
        print(__doc__, file=sys.stderr)
        sys.exit(2)
    main(*sys.argv[1:])
