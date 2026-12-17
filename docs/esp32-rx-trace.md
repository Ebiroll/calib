# ESP32 controller traces

Build the Grey beacon in esp32_bt/ant/ble_beacon using ESP-IDF 5.5.3.

```sh
idf.py -B build-qemu -DIDF_TARGET=esp32 -DSDKCONFIG="$PWD/build-qemu/sdkconfig" \
  -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.qemu" build
```

From the QEMU root, use a temporary 4 MiB image made from flash_args.

```sh
fw=../esp32_bt/ant/ble_beacon/build-qemu
python3 scripts/esp32-adv-check.py "$fw" --switch --lab --trace build/adv.trace
python3 scripts/xtensa-entry.py ~/.platformio/packages/tool-esp-rom-elfs/esp32_rev300_rom.elf \
  "$fw/ble_beacon.elf" < build/adv.trace
```

For live output run the resolver in a second terminal with
`tail -n +1 -F build/adv.trace |` before python3 and omit the input redirection.
The test uses -d pcall with -dfilter ranges from the firmware ELF. ENTRY
records windowed Xtensa prologues at runtime. Functions using CALL0 or
other paths without ENTRY are invisible. Check ROM revision before relying
on symbol names. ESP32_BT_TRACE=1 adds controller logging including BT_ET
(exchange table stores) and BT_RX (changed RX link words).

## Legacy advertising completion

The single-core build reached Grey-A74 READY and returned the expected
80 bytes. The earlier dual-core run stalled at the first HCI command.
The trace showed r_lld_evt_schedule programming 03e00002 in varying slots,
then no r_lld_evt_end_isr. The high half matches EM+03e0.

QEMU now tracks 16 entries independently. When enabled, a low word of
0002 with a plausible control offset schedules completion at the end of
the corresponding virtual 625 us slot. Rewriting the entry cancels the
previous timer. Completion sets bit 4 (03e00012) and raises the masked
0x08 event on RWBLE source 7 until acknowledged. This is a timing model
for the observed advertising path. Actual airtime, scanning, connections
and RF delivery are outside this model.

The check waits for repeated completions. --switch exercises maps 2, 4,
7 and stop following startup on 1. --lab also selects the nonconnectable
Grey lab beacon address and checks BLEBDADDRL against hardware readback
7b5291c4. Both options passed together. The guest now enters
r_lld_evt_end_isr and schedules subsequent events.

## Classic RX replay

```sh
python3 scripts/esp32-rx-replay.py build/grey-radio/rxprobe.log --qemu build/qemu-system-xtensa
```

Use a Grey speaker RX_EDGE serial log. The four 14-byte records begin at
0x3ffb2382. Their link offsets cycle through 2390, 239e, 23ac and 2382.
The ROM ld_acl_rx path tests bit 15 of the first word at 0x40032ab6.
In the playback run, 4018 rises and 4017 falls preserved the lower 15 bits.
4003 adjacent same-slot pulses under 1 ms had a median sampled width of
18 microseconds. The sampler reported 4717 unstable or full observations.
Replay checks the memory and logging path with guest-style writes. It skips
discontinuous transitions and does not recreate radio timing or autonomous DMA.

The RSL10 exchange table is a useful comparison. Its SNIFF label does
not establish an ESP32 bit position. Classic Sniff Mode schedules idle link
activity. Observe HCI Mode Change on the paired endpoint with Wireshark
filter `bthci_evt.code == 0x14`. The RSL10 Cortex-M3 SCB and interrupt
priority registers do not describe the ESP32 Xtensa interrupt matrix.
