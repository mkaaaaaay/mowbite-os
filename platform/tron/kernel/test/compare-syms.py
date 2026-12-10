#!/usr/bin/env python3
"""Code symbols of the vendor kernel that the own kernel lacks, and the other way round.

compare-syms.py <vendor list> <System.map>
The vendor list holds "<type> <name>" lines from /proc/kallsyms of the running vendor kernel (no addresses). Only code
symbols (t, T, W) count; compiler suffixes (.isra.0, .constprop.0, .part.0, .cold) and the counters of __UNIQUE_ID_
names are cut off, so inlining choices and numbering do not show up. Prints the vendor-only names first (each must be
explained), then the count of own-only names.
"""
import re
import sys

SUFFIX = re.compile(r'\.(isra|constprop|part|cold|llvm)\.?\d*.*$|(?<=^__UNIQUE_ID_)(.*?)\d+$')


def strip(name):
    return SUFFIX.sub(lambda m: m.group(2) or '', name)


def names(path, has_address):
    out = set()
    for line in open(path):
        fields = line.split()
        if has_address:
            if len(fields) < 3:
                continue
            kind, name = fields[1], fields[2]
        else:
            if len(fields) < 2:
                continue
            kind, name = fields[0], fields[1]
        if kind in ('t', 'T', 'W', 'w'):
            out.add(strip(name))
    return out


def main():
    vendor = names(sys.argv[1], has_address=False)
    own = names(sys.argv[2], has_address=True)
    only_vendor = sorted(vendor - own)
    only_own = sorted(own - vendor)
    print(f'vendor {len(vendor)}, own {len(own)}, only vendor {len(only_vendor)}, only own {len(only_own)}')
    print('only vendor:')
    for name in only_vendor:
        print(' ', name)


if __name__ == '__main__':
    main()
