#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Run the ESPeranto Grey beacon command test on a disposable QEMU flash."""
import argparse
import os
from pathlib import Path
import selectors
import subprocess
import tempfile
import time

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("build", type=Path, help="single-core ESP-IDF ble_beacon build directory")
parser.add_argument("--qemu", default="build/qemu-system-xtensa")
parser.add_argument("--trace", default="adv.trace")
parser.add_argument("--switch", action="store_true", help="also switch channels and stop")
parser.add_argument("--lab", action="store_true", help="select the test beacon static random address")
parser.add_argument("--pcap", help="write simulated BLE packets to this file")
args = parser.parse_args()
rom = Path(__file__).resolve().parents[1] / "pc-bios"
elf = args.build / "ble_beacon.elf"
symbols = {"command", "receive", "beacon_init", "beacon_start", "beacon_stop",
           "r_ea_elt_insert", "r_lld_adv_start", "r_lld_adv_stop_hack",
           "hci_le_set_adv_data_cmd_handler", "hci_le_set_adv_en_cmd_handler",
           "hci_le_set_adv_param_cmd_handler", "r_vhci_isr", "vhci_set_interrupt",
           "r_lld_evt_end", "r_rwble_isr", "r_lld_evt_end_isr", "r_lld_evt_schedule", "r_hci_reset_hack", "esp_vhci_host_send_packet", "ea_prog_timer"}
ranges = []
for line in subprocess.check_output(["nm", "-n", str(elf)], text=True).splitlines():
    fields = line.split()
    if len(fields) == 3 and fields[2] in symbols:
        ranges.append(f"0x{fields[0]}..0x{fields[0]}")
if not ranges:
    parser.error("No beacon symbols found")

with tempfile.TemporaryDirectory() as tmp:
    image = Path(tmp) / "flash.bin"
    with image.open("wb") as flash:
        flash.write(b"\xff" * 4194304)
        for line in (args.build / "flash_args").read_text().splitlines():
            if line.startswith("0x"):
                offset, name = line.split()
                flash.seek(int(offset, 16))
                flash.write((args.build / name).read_bytes())
    machine = "esp32"
    if args.pcap:
        machine += ",ble-pcap=" + args.pcap.replace(",", ",,")
    cmd = [args.qemu, "-L", str(rom), "-M", machine, "-display", "none",
           "-nic", "none", "-drive", f"file={image},if=mtd,format=raw",
           "-icount", "shift=4,max-slice=48", "-global",
           "driver=timer.esp32.timg,property=wdt_disable,value=true",
           "-global", "driver=esp32.gpio,property=strap_mode,value=0x13",
           "-serial", "stdio", "-monitor", "none", "-d", "pcall",
           "-dfilter", ",".join(ranges), "-D", args.trace]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          env=dict(os.environ, ESP32_BT_TRACE="1")) as proc:
        try:
            with selectors.DefaultSelector() as sel:
                sel.register(proc.stdout, selectors.EVENT_READ)
                keys = ["", "F"]
                if args.lab:
                    keys.extend(["L", "1"])
                if args.switch:
                    keys.extend(["2", "4", "7", "0"])
                for key in keys:
                    expected = ("FREQ " + bytes([*range(0, 80, 2), *range(1, 80, 2)]).hex()
                                if key == "F" else "LAB D6:3A:7B:52:91:C4" if key == "L"
                                else "STOPPED" if key == "0"
                                else f"READY {key or '1'} 13 Grey-A74")
                    if key == "F":
                        deadline = time.monotonic() + 10
                        with open(args.trace) as trace:
                            completed = 0
                            while completed < 2:
                                completed += trace.read().count("BT_ET complete ")
                                if time.monotonic() >= deadline:
                                    raise SystemExit("Advertising did not repeat")
                                time.sleep(0.05)
                    required = [expected.encode()]
                    if args.lab and key == "1":
                        required.append(b"BLEBDADDRL=7b5291c4")
                    if key:
                        proc.stdin.write(key.encode())
                        proc.stdin.flush()
                    deadline = time.monotonic() + 15
                    buf = b""
                    while time.monotonic() < deadline:
                        if not sel.select(0.5):
                            continue
                        chunk = os.read(proc.stdout.fileno(), 4096)
                        if not chunk:
                            break
                        buf += chunk
                        if b"ESP_ERROR_CHECK failed" in buf:
                            raise SystemExit(buf[-800:])
                        if all(item in buf for item in required):
                            print(expected, flush=True)
                            break
                    if not all(item in buf for item in required):
                        raise SystemExit(f"Missing response {required}, UART start {buf[:900]!r}")
        finally:
            proc.terminate()
            proc.wait(timeout=5)
    with open(args.trace) as trace:
        for line in trace:
            if line.startswith("BT_ET ") and "word=03e00002 " in line:
                print(line.strip())
                break
        else:
            raise SystemExit("Missing expected Grey advertising exchange entry")
