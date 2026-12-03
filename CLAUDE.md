# AVB16 — 16x16 USB Audio (UAC2) <-> AVB/Milan bridge on an ESP32-P4

A Waveshare ESP32-P4-ETH that shows up on a computer as a 16-in / 16-out USB
sound card and on the network as an AVB/Milan entity: 2 x 8-channel AAF
talker streams + CRF out, 2 x 8-channel listener inputs (AAF or legacy
IEC 61883-6 AM824) + CRF in. 24 bit, 48 or 96 kHz (one per boot). Started
2026-12-03 as a copy of `../esp32p4-aoip-usb16` (USB side, Ethernet tuning,
audio task) with the network side of `../esp32p4-avb-rx` (gPTP, SRP, AVDECC),
extended to a talker.

Talk to the user in **Dutch**. Code, comments and docs are English. No
"dante" in names. Not affiliated with Audinate or Avnu; bench and research use.

`README.md` is the overview for people; this file is the working notebook.
`../esp32p4-aoip-usb16/CLAUDE.md` holds the paid-for rules of everything this
project inherited (tasks/priorities, P4 cache, EMAC, USB) — they all apply
here and are not repeated. Read its "Rules that were paid for" first.

---

## Build, flash, watch

```bash
. ~/esp/esp-idf-v5.5.6/export.sh
idf.py build
idf.py -p /dev/ttyACM0 flash
python3 tools/monitor.py --seconds 30 [--send s] [--send "c 0 <eid> 0"]
```

- Never `idf.py monitor` (holds the board in reset). `tools/monitor.py` opens
  the port without touching DTR/RTS; `--send` types console commands.
- **Do not `pkill -f tools/monitor.py`** from a shell whose own command line
  contains that string: it kills the shell (exit 144). `pkill -f "python3 tools/monitor"`
  with a pattern the shell line does not contain, or nothing.
- Console 115200. `?` lists commands: `s` stats, `e` entities heard on ADP,
  `c <in> <eid> <idx>` bind an input like a controller's BIND_RX, `C <n>`
  timeline source (bench), `R <hz>` rate (stored, reboots), `o <us>` output
  presentation offset, `y` PHY timestamp latency, `D [n]` dump MSRP PDUs.
- The NVS still holds USB16 keys from before (latency 500 us was one: set
  `l 0`). Rate is in NVS too: `R 48000` / `R 96000`.
- One board (the USB16 one, now running this). The USB16 firmware is safe in
  its own git repo. This project is NOT in git yet.

### The bench (2026-12-03)
- The AoIP network on `enxc8a362edce63` now has an AVB bridge: gPTP
  grandmaster `d0699efffe04e912` (bridge MAC d0:69:9e:04:e9:16). It packs the
  class B and class A SR domains in ONE MSRP vector (`05 02 0002`, two values).
- Entities heard: `000e55fffe0906e9` **Auvitran** (Milan caps, 5 talkers / 5
  listeners), `0001f2fffe00d369` MOTU 16A (legacy AVB, not Milan).
- Auvitran talker stream 0 = **IEC 61883-6 AM824, 8 ch, 48 kHz**, 6 blocks per
  packet, its media clock on its own crystal: **-4.27 ppm** against gPTP.
  It sends digital silence (no input signal).
- PC: no raw-socket capture (no root, tcpdump/dumpcap without caps). Hive
  (`~/Hive/_build_linux_x64_makefiles_release/src/Hive`) has cap_net_raw.
  `~/avdecc/.../EntityDumper` also has the cap but is built against an older
  lib interface and exits at once.
- **Ask before changing anything on the Auvitran or MOTU** (binding their
  inputs, their formats or clock source). Binding OUR inputs is fine.

---

## How it works

```
        core 0                                   core 1
 EMAC ──emac_rx (23, pinned)──► receive ring ──► USB IN hook: cut a capture packet
        zero-copy peek: AAF / AM824             at now - extra latency (0)
        placed at round(PT x timeline)         USB OUT hook: file host packets in
        other L2 ──► gptp (20) / avb queue       the TX ring at the clock's index ─┐
                                                 avtp_tx (24), every 250 us:        │
 gptp disciplines the EMAC clock                  pump + fast clock + timeline,   ◄─┘
                                                  then AAF x2 + CRF that are due
                                                 avb task (6): AVDECC, SRP, MAAP
```

- **The timeline** (`media_clock.c`): sample index = f(gPTP ns), fixed point
  (step Q44, anchor moved every 250 us). Internal clock source: exactly
  gPTP x fs (the USB16 design). Clock source = CRF input or Input 1-8: a
  servo (feed-forward = the talker's rate from its timestamps, P on the phase
  error, ~5 s) moves the timeline's rate until the talker's samples land on
  our integer indices. Everything follows: ring placement, our TX timestamps
  (`mclk_ns_of_idx`), the USB hooks and so the host (feedback). Verified
  against the Auvitran: converges to -4273 ppb in ~25 s, phase error 0, no
  more resyncs; USB both ways ran on it.
- **Receive** (`avtp_rx.c`): AAF INT32 and 61883-6 AM824 straight from the DMA
  buffer (non-cached view, each word read once) into the ring. Index = the
  frame count, re-derived from the presentation time only when the two
  differ by > 1 frame (`resync`). For AM824 the timestamp belongs to the block
  whose DBC is a multiple of the SYT interval (8 at 48k, 16 at 96k); packets
  without that block have tv = 0. The capture side reads at the presentation
  time itself (extra latency 0): AVB carries WHEN to present.
- **Transmit** (`avtp_tx.c`): the USB16 audio task and TX ring. A packet
  stamped T (clock index) carries ring frames T - TX_DELAY (0.625 ms) and
  avtp_timestamp = ns(T) + presentation offset (2 ms default, Milan class A;
  settable per output from the controller: SET_STREAM_INFO msrp_acc_lat or
  SET_MAX_TRANSIT_TIME, stored in NVS). AAF INT32 bit_depth 32 (24 bits used),
  VLAN tag from the bridge's class A domain. CRF: 48 kHz base, interval 96,
  1 stamp (0x041060010000BB80 — the only CRF value Hive calls Milan), 500/s.
  Sends only while configured and on.
- **Talker rules** (`avdecc.c talker_update`): destination MAC from MAAP;
  declared on MSRP while a PROBE_TX came in the last 15 s or a Listener is
  registered; STREAMING only while that Listener registration is Ready /
  ReadyFailed (no unreserved multicast: the FPGA flooded the bridge once).
- **SRP** (`srp.c`): Domain (class A from the bridge's vector, every value
  decoded), Listener and TalkerAdvertise declarations, MVRP VID 2. Listener
  registrations for OUR streams are decoded per value (FirstValue + k, 3- and
  4-packed events) with a 5 s leave timer after Lv / LeaveAll.
- **AVDECC** model: see `avdecc.h`. ACQUIRE -> NOT_IMPLEMENTED (Hive drops the
  Milan flag otherwise — the DAC8 still has that bug), LOCK_ENTITY with owner
  and 60 s timeout, Identify control (sync LED blinks), static audio maps,
  GET_TX_STATE connection_count 0, GET_STREAM_INFO with Milan extension both
  ways, STREAM_OUTPUT counters in the Milan 1.2 layout, SET_SAMPLING_RATE
  stores and reboots. Not implemented: GET_DYNAMIC_INFO (Hive then calls it
  Milan 1.0), MVU media clock reference info, Milan 1.3 BIND_STREAM.

## Measured (2026-12-03, 48 kHz, listening to the Auvitran's AM824 stream)
- gPTP: locks in ~10 s, offset within +-100 ns, link delay 455-475 ns (no PHY
  latency correction yet; threshold 800).
- Receive: 8000 packets/s, 0 sequence errors, 0 late, packets arrive >= 1.56 ms
  before their presentation time. emac_rx ~17-19 % of core 0.
- Audio task (pump + sender, no streams out yet): 12-16 % of core 1, wake gap
  <= 290 us.

## Measured (2026-12-03, 96 kHz, full loop through the Auvitran)
The user patched it in Hive: our Output 1-8 / 9-16 -> Auvitran -> its AAF
streams 0/1 -> our Input 1-8 / 9-16; its CRF (stream 2) -> our CRF input, our
clock source = Media Clock Input (Auvitran is master, -4.4..-5.2 ppm vs gPTP,
drifting as it warms; we follow, phase error 0).
- `looptest.py` + `loopan.py`: 60 s and 300 s, all 16 channels bit-exact,
  0 bad samples of 460.8 million, 0 dropouts, 0 slips.
- Both directions 8150 packets/s per stream, 0 seq errors, 0 late, packets
  arrive >= 1.64 ms before presentation. Output underruns only at the start
  of host playback (~13 per start).
- CPU in full duplex: emac_rx 41 % of core 0, avtp_tx 40 % of core 1; wake
  gap <= 300 us, rescued 0.
- Loop test runs: use the scratchpad `soak.sh` pattern (fresh mktemp run dir,
  delete only play.raw / rec.raw inside it) -- the user objected to
  `rm -f $D/*.raw` with a variable path.

## Hive, 32 bit, round-trip latency (2026-12-03, later)
- Hive shows **Milan 1.2** after two fixes from its log: Identify control
  value type must be 0x0001 (LINEAR_UINT8; 0x0000 is INT8), and GET_COUNTERS
  on the ENTITY must not answer NO_SUCH_DESCRIPTOR (IEEE error, which also
  removes Milan) -> NOT_IMPLEMENTED. Hive logs land in the project dir
  (`*.log`, ignored by git).
- USB is **S32_LE** now; both rings hold 32-bit samples; AAF carries all 32
  bits. 60 s of random 32-bit audio bit-exact through the Auvitran loop.
- `tools/rtl.c` (gcc ... -lasound): RTL from ONE process, linked streams.
  Through the Auvitran at 96 kHz: **533 frames = 5.55 ms** device-to-device
  (stream positions; a DAW adds its buffers). = our presentation offset 2 ms
  + the Auvitran's 2 ms + our TX_DELAY 0.625 ms + ~0.9 ms USB and the rest.
  32-frame periods xrun on this PC (no SCHED_FIFO), so 256x2 is the reference.
- Lowering OUR output offset (console `o`): 1.0 / 0.75 ms stay bit-exact but
  the Auvitran re-adjusts its own buffer within seconds and the RTL goes back
  to ~533; at 0.5 ms it jumps ~100 frames every 1.8 s. The remaining
  reduction is on the Auvitran's side (its presentation time / input buffer),
  which needs the user. The MU16's quoted 1.8 ms RTL (32-sample buffers)
  cannot include two Milan hops at 2 ms each.

## Not yet tested
1. ~~Transmit on the wire~~ (works, see above). Hive's Milan badge itself.
2. Hive's view: enumeration, Milan badge, the descriptors (clusters, maps,
   identify control layout).
3. CRF input as clock source (code path exists, never had a CRF stream);
   CRF output never received by anyone.
4. 96 kHz on the network (the Auvitran runs 48k); AAF reception (only AM824
   seen so far).
5. Software pacing: two AAF packets per stream per 250 us wake (class A
   nominally one per 125 us). If a bridge drops them, go to a 125 us tick.

## Files
| file | role |
|---|---|
| `main/media_clock.c` | the timeline (index <-> gPTP), its servo, fast clock, anchor |
| `main/avtp_rx.c` | AAF + AM824 receive into the ring, CRF observed, talker rate/phase |
| `main/avtp_tx.c` | audio task (pump + sender), TX ring, AAF + CRF talker |
| `main/avdecc.c` | entity model, AECP, ACMP listener (Milan probing) + talker, MVU |
| `main/srp.c` | MSRP/MVRP talker + listener |
| `main/maap.c` | destination address range |
| `main/avb.c` | L2 dispatcher, AVB control task, bind glue |
| `main/gptp.c`, `ptp_servo.c` | 802.1AS slave (from the AVB DAC8) |
| `main/eth_ts.c` | EMAC (USB16 tuning), zero-copy AAF peek, gPTP-only timestamping |
| `main/audio_out.c`, `jitterbuf.c` | USB side and receive ring (USB16) |
| `components/esp_eth`, `components/espressif__tinyusb` | patched copies (USB16) |

## Rules learned here
- Timestamp ONLY gPTP event messages (SNAPTYPSEL 01, TSEVNTENA 1): the DAC8's
  en_ts4all is the mode that hung the RX FIFO on USB16.
- A bridge's SR domain vector can carry several values; decode each.
- Real Milan gear is not always on gPTP-derived media clocks: the Auvitran's
  crystal is 4 ppm off. Without following its clock (clock source) every
  ~10 s a sample slips.
- What a stream "looks like" is in its first bytes: subtype 0x00 = 61883,
  0x02 = AAF. Check the subtype before blaming the format parser.
