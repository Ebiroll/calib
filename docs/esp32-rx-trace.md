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

## Capture legacy BLE advertising in Wireshark

Use `-machine esp32,ble-pcap=advertising.pcap` in place of `-machine esp32`.
The option is off by default. Opening a capture truncates the named file.
For the single-core ESPeranto build described above, run

```sh
python3 scripts/esp32-adv-check.py "$fw" --lab --switch \
  --trace build/adv.trace --pcap build/advertising.pcap
```

QEMU emits one record per selected primary channel at exchange completion.
This covers the original ESP32 legacy ADV_NONCONN_IND layout. It follows
the control structure and TX descriptor in exchange RAM, takes the address
and TxAdd from BLEBDADDRL/U, applies BLEADVCHMAP, and calculates CRC24.
The descriptor length includes the six address bytes. The buffer starts at
the AD fields. All records from one event share a virtual microsecond
timestamp. QEMU neither samples RF power nor models sub-slot airtime.
The capture omits Classic traffic, received packets and other PDU layouts.

Both capture tools use big-endian pcap 2.4, snaplen 1500, linktype 256
(LINKTYPE_BLUETOOTH_LE_LL_WITH_PHDR). The ten-byte pseudo-header uses
physical RF index (MHz - 2402) / 2. The dewhitened packet includes access
address, header, payload and CRC. There is no separate whitening channel
field. Keep filenames or sidecar logs when overriding the tuner.

### Grey and HackRF comparison

On the Grey select L, then 1, 2 or 4 for one channel at a time. Wait for
READY before each capture. Use the fixed lab address with only one transmitter.
For a normal channel 37 window, run

```sh
btle_rx -c 37 -F d6:3a:7b:52:91:c4 -l 16 -g 8 -s ch37.pcap
```

Stop with Ctrl-C. Repeat on 38 and 39 with corresponding filenames.
Compare each complete record body against the set generated by the emulator.

```sh
python3 scripts/esp32-ble-compare.py build/advertising.pcap \
  ch37.pcap ch38.pcap ch39.pcap --merge-radio hackrf.pcap
```

The optional merged file preserves all radio records in input order,
including failed CRCs. The check compares the entire pseudo-header and LL
bytes, ignoring timestamps, order and repetition count. Use default signal
metadata without RSSI estimation. QEMU starts with a public address before
the lab command. Only the lab address was included in the radio filter.

For the Grey-T42 experiment all 80 frequency bytes contained 0x18. QEMU
reads the three primary channel entries described below. With the
flat test active, keep the receiver at 2426 MHz and change only -c.

```sh
btle_rx -c 37 -f 2426000000 -F d6:3a:7b:52:91:c4 -l 16 -g 8 -s flat37.pcap
```

In separate five-second windows the normal test matched 44, 43 and 43
packets. The fixed-frequency test matched 44, 48 and 43. Across both runs,
seven additional packets failed CRC and zero valid packets differed.

### Register and exchange RAM verification

Enable ESP32_BT_TRACE=1 with ble-pcap and -D to see BT_ADV lines. Each
line gives the control structure and descriptor offsets, address, TxAdd,
CRCInit, channel mask, logical channel and MHz offset for one record.

| Source on original ESP32 | Captured field |
|---|---|
| BLEBDADDRL at 0x3ff71224 | First four AdvA bytes, little-endian |
| BLEBDADDRU at 0x3ff71228 | Low 16 bits finish AdvA, bit 16 supplies TxAdd |
| BLEADVCHMAP at 0x3ff71290 | Bits 0 through 2 enable logical channels 37 through 39 |
| CS + 6 | Advertising access address |
| CS + 10 | Three little-endian CRCInit bytes |
| CS + 22 | TX descriptor offset in exchange memory |
| TX + 2, TX + 3, TX + 4 | PDU type, payload length and AD buffer offset |
| 0x3ffb0040, 0x3ffb004c, 0x3ffb0067 | Carrier offsets for logical channels 37, 38, 39 |

The public and static-random runs had identical TX descriptor bytes
20 06 02 13 70 0b 00 00. The hardware header changed from 02 to 42.
The emulator's default public address differs from the Grey's. Replaying
the recorded public registers offline gave 26 matching packets. The
fixed lab address gave 27 matches with a normal QEMU firmware boot.

Changing only the low seed byte from 55 to 56 changed the Grey-A74 CRC
from 3b 47 30 to ca eb 37. The latter fails the standard advertising CRC.
Compare isolated captures of that test using
`scripts/esp32-ble-compare.py --crc-init 0x555556 sim-crc.pcap crc.pcap`
with Python 3. All 27 matched using the experimental seed.

Rotating just the three frequency bytes from 0,24,78 to 24,78,0 moved
channels 37,38,39 to 2426,2480,2402 MHz respectively. Each yielded 28
exact matches. The receiver whitening channel stayed logical. RF index
is the selected byte divided by two for even offsets through 78. The
capture uses 0xff for offsets outside this grid. These observations
cover legacy nonconnectable advertising on the original ESP32 only.
