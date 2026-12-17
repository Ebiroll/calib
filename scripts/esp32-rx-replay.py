#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Check Grey Classic RX edges and optionally replay metadata through QEMU qtest."""
import argparse
from collections import Counter
import os
from pathlib import Path
import statistics
import subprocess
import tempfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("log", type=Path)
parser.add_argument("--qemu", type=Path, help="qemu-system-xtensa executable")
args = parser.parse_args()
base = 0x2382
stride = 14
links = [base + stride * ((i + 1) % 4) for i in range(4)]
state = links.copy()
rises = Counter()
falls = Counter()
status = Counter()
durations = []
commands = []
expected = []
lost = gaps = 0
last = None


def write_link(slot, before, after, word2, word4):
    addr = 0x3ffb0000 + base + stride * slot
    for offset, word in ((2, word2), (4, word4), (0, after)):
        commands.append(f"writew {addr + offset:#x} {word:#x}")
    commands.append(f"readw {addr:#x}")
    expected.append(f"BT_RX slot={slot} link={before:04x}->{after:04x} "
                    f"next={after & 0x7fff:04x} done={after >> 15} "
                    f"word2={word2:04x} word4={word4:04x}")


for i, link in enumerate(links):
    write_link(i, 0, link, 0, 0)
for line in args.log.read_text().splitlines():
    if line.startswith("RX_WINDOW "):
        lost += int(line.split("unstable_or_full=")[1])
    if not line.startswith("RX_EDGE "):
        continue
    _, us, index, *words = line.split()
    t, i = int(us), int(index)
    old, new, w2, w4 = (int(x, 16) for x in words)
    if not (0 <= i < 4 and old ^ new == 0x8000 and new & 0x7fff == links[i]):
        raise ValueError(f"Unexpected RX link transition: {line}")
    if state[i] != old:
        # The sampler has blind intervals. Do not invent a missing edge.
        gaps += 1
    else:
        write_link(i, old, new, w2, w4)
    state[i] = new
    if new & 0x8000:
        rises[i] += 1
        status[w2, w4] += 1
    else:
        falls[i] += 1
        if last and last[1] == i and last[2] == old and 0 <= t-last[0] < 1000:
            durations.append(t-last[0])
    last = t, i, new

if not rises:
    raise SystemExit("No RX rises found")
print("Rises", sorted(rises.items()), "falls", sorted(falls.items()))
print("Unstable/full samples", lost, "observed state gaps", gaps)
if durations:
    print("Adjacent same-slot pulses under 1 ms", len(durations),
          "median us", statistics.median(durations))
for (w2, w4), count in status.most_common(8):
    print(f"+2={w2:04x} +4={w4:04x} rises={count}")
if args.qemu:
    with tempfile.TemporaryDirectory() as tmp:
        log = Path(tmp) / "trace"
        cmd = [str(args.qemu.resolve()), "-machine", "esp32", "-accel", "qtest",
               "-nic", "none", "-display", "none", "-qtest", "stdio", "-D", str(log)]
        with subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              stderr=subprocess.DEVNULL, text=True,
                              env=dict(os.environ, ESP32_BT_TRACE="1")) as proc:
            try:
                for command in commands:
                    print(command, file=proc.stdin, flush=True)
                    reply = proc.stdout.readline().split()
                    if not reply or reply[0] != "OK":
                        raise RuntimeError((command, reply))
                    if command.startswith("readw") and int(reply[1], 0) != value:
                        raise RuntimeError((command, reply, value))
                    if command.startswith("writew"):
                        value = int(command.split()[2], 0)
            finally:
                proc.terminate()
                proc.wait(timeout=5)
        actual = [x for x in log.read_text().splitlines() if x.startswith("BT_RX ")]
        if actual != expected:
            raise RuntimeError(f"RX trace mismatch ({len(actual)} vs {len(expected)} lines)")
        print("Verified", len(actual)-4, "replayed transitions and four initial links")
