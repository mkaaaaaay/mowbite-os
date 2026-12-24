"""The base system of a Tron beside the one the installer wrote: programs/base_write.py puts it into /systems,
base_init.sh starts it and comes back to the one before by itself. Its settings, limits and what the host reads of it.
"""
import os
import sys

from mowbite_host import bundle, files, kernel

# What update.status calls the system of the rootfs partition, which has no package.
INSTALLER = "installer"
# The times of base.times in update.status, as LIMITS of kernel.py. base_init.sh ends a trial nobody confirmed 1200 s
# after its start.
TIMES = {"expected_s": 90, "guide_after_s": 240, "battery_after_s": 1500, "check_s": 900}


# Whether this mower takes base systems over the app: a Tron (told by the caller) with the mark of its owner, the
# writer of this host and a key for mowbite-host, which holds for a base system as well.
def takes_updates(paths):
    return (os.path.exists(paths.base_updates) and os.path.isfile(paths.base_write)
            and bool(bundle.keys_for(files.read_text(paths.signers) or "", "host")))


# Whether there ever was a second system; without one the writer has nothing to tell apart.
def second_system(paths):
    return any(os.path.isdir(folder) for folder in paths.systems)


class Writer(kernel.Writer):
    """base_write.py of this host: as kernel-write, one JSON line per call at the end of its output."""

    name = "base_write"
    failed = "BASE_WRITE_FAILED"
    reasons = {"PACKAGE": "BAD_BUNDLE", "SIGNATURE": "BAD_SIGNATURE", "SPACE": "UPDATE_NO_SPACE", "BUSY": "BUSY",
               "TRIAL_RUNNING": "BUSY", "ALREADY": "BUSY"}

    def argv(self, step, *args):
        return [sys.executable, "-I", self.paths.base_write, step, *args]


# The name of a system as revision: the id of its package, INSTALLER for the one of the partition (None).
def revision(system):
    return system or INSTALLER


# {revision, date, version} of a system of status, its number as version and the commit time of its image as date.
def info(system, told):
    return {"revision": revision(system), "date": told.get("serial"),
            "version": str(told["base"]) if told.get("base") is not None else None}
