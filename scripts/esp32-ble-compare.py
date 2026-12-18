#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Compare dewhitened legacy beacon records from QEMU and btle_rx."""
import argparse
from pathlib import Path
import struct

HEADER = struct.pack(">IHHIIII", 0xa1b2c3d4, 2, 4, 0, 0, 1500, 256)


def records(path):
    with path.open("rb") as f:
        if f.read(24) != HEADER:
            raise ValueError(f"{path}: expected big-endian linktype 256, snaplen 1500")
        while record := f.read(16):
            sec, usec, size, orig = struct.unpack(">IIII", record)
            if not 19 <= size <= 1500 or size != orig:
                raise ValueError(f"{path}: invalid packet length")
            packet = f.read(size)
            if (len(packet) != size or not packet[8] & 1 or
                    packet[10:14] != bytes.fromhex("d6be898e") or
                    packet[15] + 19 != size):
                raise ValueError(f"{path}: expected complete dewhitened advertising packet")
            yield record, packet


def valid(packet, crc):
    for byte in packet[14:-3]:
        for bit in range(8):
            feedback = (crc >> 23) ^ (byte >> bit)
            crc = (crc << 1) & 0xffffff
            if feedback & 1:
                crc ^= 0x65b
    return crc == int(f"{int.from_bytes(packet[-3:], 'little'):024b}"[::-1], 2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--crc-init", type=lambda s: int(s, 0), default=0x555555,
                        help="24-bit seed for both captures (default 0x555555)")
    parser.add_argument("qemu", type=Path)
    parser.add_argument("radio", nargs="+", type=Path)
    parser.add_argument("--merge-radio", type=Path, help="combine in input order, including bad CRCs")
    args = parser.parse_args()
    if not 0 <= args.crc_init <= 0xffffff:
        parser.error("CRCInit must fit in 24 bits")
    reference = {packet for _, packet in records(args.qemu)}
    if not reference or not all(valid(p, args.crc_init) for p in reference):
        parser.error("empty or invalid QEMU capture")
    merged = bytearray(HEADER)
    failed = False
    for path in args.radio:
        matches = errors = differences = 0
        for record, packet in records(path):
            if args.merge_radio:
                merged.extend(record + packet)
            if not valid(packet, args.crc_init):
                errors += 1
            elif packet in reference:
                matches += 1
            else:
                differences += 1
        print(f"{path}: exact={matches} bad_crc={errors} valid_unmatched={differences}")
        failed |= not matches or bool(differences)
    if args.merge_radio:
        with args.merge_radio.open("xb") as f:
            f.write(merged)
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
