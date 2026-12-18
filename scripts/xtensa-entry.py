#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Resolve Xtensa -d pcall lines using matching ROM and application ELFs."""
import argparse
import re
import subprocess
import sys

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("elf", nargs="+", help="ELFs in order of increasing priority")
parser.add_argument("--nm", default="nm", help="path to GNU nm")
args = parser.parse_args()
symbols = {}
for path in args.elf:
    output = subprocess.check_output([args.nm, "-n", "--defined-only", path], text=True)
    for line in output.splitlines():
        fields = line.split(maxsplit=2)
        if len(fields) == 3 and fields[1] in ("t", "T", "W"):
            symbols[int(fields[0], 16)] = fields[2]

entry = re.compile(r"^ENTRY cpu=\d+ pc=0x([0-9a-f]+)")
try:
    for line in sys.stdin:
        match = entry.match(line)
        if match:
            name = symbols.get(int(match[1], 16), "")
            print((line.rstrip() + " " + name).rstrip(), flush=True)
        elif line.startswith(("BT_RX ", "BT_ET ", "BT_ADV ", "BT_SLOT ")):
            print(line.rstrip(), flush=True)
except BrokenPipeError:
    sys.stdout.close()
