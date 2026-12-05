# AVB16 — 16x16 USB Audio (UAC2) <-> AVB/Milan bridge on an ESP32-P4

A Waveshare ESP32-P4-ETH that is a 16-in / 16-out USB sound card (UAC2,
**32 bit**, 48 or 96 kHz) on one side and an **AVB/Milan entity** on the
other: 2 x 8-channel AAF talker streams + CRF out, 2 x 8-channel listener
inputs (AAF or legacy IEC 61883-6 AM824) + CRF in. Hive shows it as
**Milan 1.2**. Started 2026-12-03 from `../esp32p4-aoip-usb16` (USB side,
Ethernet tuning, audio task) and `../esp32p4-avb-rx` (gPTP, SRP, AVDECC),
extended to a talker, MAAP, a following media clock and 32-bit audio.

Talk to the user in **Dutch**. Code, comments and docs are English. No
"dante" in names. Not affiliated with Avnu, Audinate or the makers of the
gear named here; bench and research use.

**What decides trade-offs: low latency**, then determinism. The user compares
with the Joyned MU16 (Milan USB interface; quoted RTL 1.8 ms at 96 kHz with
32-sample buffers in LiveProfessor on macOS, measured *network in -> host ->
network out*, i.e. one device, not a loop through a second one).

`README.md` is for people; this file is the working notebook. The USB16
notebook `../esp32p4-aoip-usb16/CLAUDE.md` has the long history behind the
inherited rules summarised below — read it when touching tasks, EMAC or USB.

---

## Build, flash, watch

```bash
. ~/esp/esp-idf-v5.5.6/export.sh
idf.py build
idf.py -p /dev/ttyACM0 flash                       # CH343 on the USB-C port
python3 tools/monitor.py --seconds 30 --send s     # console 115200, never resets the board
```

- **Never `idf.py monitor`**: it holds this board in reset. `tools/monitor.py`
  opens the port without touching DTR/RTS; `--send "<cmd>"` (repeatable) types
  console commands after opening.
- **Never `pkill -f tools/monitor.py`** from a shell whose own command line
  contains that string: it kills the shell itself (exit 144). Old monitors end
  on their own (`--seconds`).
- After a flash wait ~50 s before testing: gPTP lock ~10 s, MAAP ~2 s, then the
  Auvitran re-probes our outputs and our inputs re-probe it from the saved
  bindings — all streams come back by themselves.
- After changing `sdkconfig.defaults`: `rm sdkconfig`, build, check the value
  in the new `sdkconfig` (Kconfig silently drops out-of-range values).
- The IDF Python has no numpy: run analysis tools with `/usr/bin/python3`.
- **Web page and update** (since 1.1.0, `main/web.c`, from the AoIP USB16):
  `http://169.254.3.29/` on the bench. Update without USB:
  `curl -X POST --data-binary @dist/avbusb16/N-Series-AVB16-<v>.fw http://169.254.3.29/api/update`
  (v1.3 chip: product `avbusb16`, not `v3`). Accepts `avb-usb16` and
  `aoip-usb16` images signed with the DAC8/USB16 key (`.secrets/`, copied from
  the AoIP tree); the page's AoIP / AVB choice fetches either from the update
  server. Trial: confirmed after 60 s AND one `/api/status` request -- poll it
  after an upload. Tested 2026-12-04: USB flash 1.1.0 -> web to AoIP 1.0.3 ->
  web to AVB 1.1.0 -> "Go back" to AoIP; a DAC8 image is refused (400).
  `avtp_tx_get_out_counts` / `audio_out_peek_usb_stats` read without
  resetting the console's maxima.
- Page: `http://n-series-usb16-e41d02.local/` (1.2.2+; was `n-series-avb16-...`).
  mDNS host name fixed per board, the same under AoIP and AVB (2026-12-05):
  `n-series-usb16-xxxxxx.local` / `n-series-dac8-xxxxxx.local` (the MAC's last
  three bytes); it does not follow a rename. In the AoIP firmwares the device
  name is the services' instance name (what Dante Controller shows) -- a
  Prodigy's host is `DANTE-IO-xxxxxx.local` too -- and `_http` is advertised.
- **USB network adapter** (1.2.0, `main/usbnic.c`): CDC-NCM function next
  to UAC2 (interfaces 3+4, EPs 0x83 notif / 0x03 / 0x84, PID 0x4017; 0x4016
  without it). Passes AVDECC (untagged AVTP 0xFA-0xFC) and ARP/IPv4 that is
  unicast, broadcast or 224.0.0.251; refuses the rest (`refused`, and the
  first bytes of the last one in `/api/status`). Hairpin: frames for us go to
  the AVB control queue (`avb_inject_control`) or lwIP (`eth_ts_stack_inject`);
  ours go to the computer from `avdecc.c send_frame` and from a tap on lwIP's
  transmit (`esp_eth_netif_glue.c` patch); wire frames from `avb.c
  l2_dispatch` (AVDECC) and the ARP/IPv4 tap in `eth_ts.c`. Two 6 KiB ring
  buffers (queues of 1.5 KiB frames cost 40 KB of heap), 10 Mbit/s token
  bucket each way. TinyUSB's NCM state is touched only in the USB task
  (`usbd_defer_func`). Setting: NVS `usbnic/on` (default 1), web button.
  Bench PC: interface renamed `avb16-usb` (systemd .link), Hive on it;
  Flatpak Chrome needed `MulticastDNS=resolve` + NM `connection.mdns
  resolve` for `.local`. Tested 2026-12-05: Hive sees and controls every
  entity, both web pages, a 769 KB firmware update over it (11 s), audio
  untouched (0 underruns).
  1.2.1: the rings are created in `usbnic_init()` (before USB starts) -- the
  AoIP port, whose `usbnic_start()` runs after the IP address, asserted in
  xRingbufferSend on a frame the computer sent before the rings existed.
- **EMAC address filters** (1.2.0): 8 entries, no hash filter. 1.1.0 used
  all 8 with one bound stream (224.0.0.1 and mDNS twice from lwIP's join) --
  a second bound stream would not have been received. Now two GROUP entries
  (`eth_ts_mac_group_add`, masked bytes): 01:00:5e:00:00:xx and
  91:e0:f0:00:xx:xx (MAAP + all streams); the esp_eth patch skips addresses a
  group covers. In use: 6 of 8.
- **One board** (the former USB16 board; its firmware is safe in its own repo).
  Subagents must not flash, build into this tree or open `/dev/ttyACM0`.
- Git: `origin` = `git@github.com:Nickster90s/ESP32-P4-AVB-MILAN-usb16.git`,
  branch `main`, author `Nickster90s <Nickster90s@users.noreply.github.com>`
  (a push with the private address is refused). Hive logs the user drops in
  the project dir are `*.log`, ignored.

### Console (`?` lists it)
| cmd | what |
|---|---|
| `s` | everything: gPTP, timeline, ring, SRP, MAAP, AVDECC, every input/output, diagnostics |
| `e` | AVDECC entities heard on ADP |
| `c <in> <eid16hex> <idx>` | bind OUR input 0..2 to a talker stream, as a controller's BIND_RX |
| `u` | forget all input bindings |
| `C <0\|1\|2>` | clock source internal / CRF input / input 1-8 — goes through AVDECC: stored, controllers notified |
| `R <48000\|96000>` | sample rate: stored, reboots |
| `o <us>` | presentation offset of all outputs — stored and controllers notified, as SET_MAX_TRANSIT_TIME (since 2026-12-04) |
| `l <us>` | extra receive latency on top of the presentation time (default 0, stored) |
| `T <delay> [lead]` | TX_DELAY / send lead in us (bench; defaults 625 / 250, not stored) |
| `L <0\|1>` | local loopback: our AAF outputs into our inputs at presentation time, network inputs ignored (device-only RTL) |
| `y <rx> <tx>` | PHY timestamp latency, ns |
| `D [n]` | dump the next n MSRP PDUs both ways |
| `n <name>`, `m`, `r`, `E`, `b` | name, mute capture, re-anchor, EMAC restart, reboot |

### NVS (survives flashing; `idf.py erase-flash` clears it)
`rate/hz` sample rate · `latency/us` extra receive latency (set `l 0` if a
USB16 value of 500 is still there) · `avdecc/`: `name`, `group`, `b0..b2`
input bindings, `o0..o2` output offsets, `clk` clock source, `suid` system
unique ID · `usbnic/on` USB network adapter (default 1). **On the bench board `o0/o1` = 500 us** (set over AVDECC, probably
from Hive) — with the Auvitran that value glitches (see Latency); `o 2000`
fixes it until the next reboot.

### The bench (2026-12-03)
- AVB bridge on `enxc8a362edce63` (also the AoIP network): gPTP grandmaster
  `d0699efffe04e912`, bridge MAC d0:69:9e:04:e9:16. It packs SR class B and
  class A domains into ONE MSRP vector (`05 02 0002`, 2 values).
- **Auvitran** `000e55fffe0906e9` (Milan; 5 talkers / 5 listeners). Patched by
  the user in Hive: our Output 1-8/9-16 -> Auvitran -> its AAF streams 0/1 ->
  our Input 1-8/9-16 (it loops), its CRF (stream 2) -> our CRF input, our clock
  source = Media Clock Input. Its media clock is its own crystal,
  **-4.3..-5.2 ppm** against gPTP (drifts as it warms). At first its streams
  were AM824 48 kHz; Hive switched them to AAF when the user patched.
- MOTU 16A `0001f2fffe00d369` (legacy AVB, AM824, not Milan).
- **Ask the user before changing anything on the Auvitran or MOTU** (their
  bindings, formats, clock, presentation times). Our own inputs are fine.
- PC: no root, no packet capture. **Hive** (`~/Hive/_build_linux_x64_makefiles_release/src/Hive`,
  has cap_net_raw, interface already set) is the only controller; start it
  detached with `setsid nohup ./Hive ... &` from its directory. The avdecc
  `EntityDumper` there exits at once (built against another lib version).
- ALSA card "N-Series AVB16" = `hw:3,0` (check `/proc/asound/cards`), S32_LE,
  16 ch, one rate.

### Test tools (`tools/`)
| tool | what it proves |
|---|---|
| `looptest.py <secs> hw:3,0 <dir> [rate] [bits]` | plays random audio on 16 channels and records 16 (`play.raw`, `rec.raw`); 32 bit by default, every bit random |
| `loopan.py <dir> <secs> [chans\|all] [rate] [bits]` | compares them in 5 s blocks: dropouts, bad samples, **slips** |
| `rtl.c` (`gcc -O2 -o rtl tools/rtl.c -lasound`) | round-trip latency from ONE process, linked playback + capture: `rtl hw:3,0 96000 256 2 1 S32_LE [secs] [v]` (`v` prints every marker) |
| `capcheck.py` | levels / zero runs of a raw capture (24-bit layout, old) |
| `monitor.py` | console, see above |

- A loop run writes ~2 x 330 MB per minute at 96 kHz/32 bit. **Never
  `rm -f $D/*.raw`** with a variable path (the user stopped that): use a fresh
  `mktemp -d` run directory, `set -eu`, `${RUN:?}`, delete only the two fixed
  names inside it, or nothing (the session's `soak.sh` did exactly this).
- `aplay` + `arecord` as two processes have NO defined alignment: their "loop
  delay" is not latency. Only `rtl.c` measures latency.
- `rtl.c`: the first marker after a stream start can be off (the host and the
  placement settle within ~0.5 s); read the steady value, not the mean of a
  4-s run. Periods below 256 xrun on this PC (no SCHED_FIFO) and Linux's
  snd-usb-audio queues differently per period size (128x2 measured ~240 frames
  more than 256x2) — host-side, not ours.
- Acceptance: `looptest` + `loopan` 60-300 s, 0 dropouts / 0 slips, and the
  console's tx `underruns` and `rescued` not moving during the run.

---

## How it works

```
        core 0                                   core 1
 EMAC ──emac_rx (23, pinned)──► receive ring ──► USB IN hook: cut 11/12/13 frames
        zero-copy peek: AAF / AM824              at now - extra latency (0)
        placed at round(PT on the timeline)     USB OUT hook: file host frames in
        other L2 ──► gptp (20) / avb queue       the TX ring at the clock's index ─┐
        IP/ARP ──► net_in (19) ──► lwIP          avtp_tx (24), GPTimer 125 us:      │
                                                  USB pump + fast clock + timeline ◄┘
 gptp disciplines the EMAC's PTP clock           then the AAF x2 + CRF packets due
                                                 avb task (6): AVDECC, SRP, MAAP
```

- **gPTP** (`gptp.c`, from the DAC8): 802.1AS slave, Pdelay requester +
  responder, Sync/Follow_Up; disciplines the EMAC clock. Timestamps only on
  gPTP event messages (see rules).
- **The timeline** (`media_clock.c`): sample index = f(gPTP ns), fixed point
  (step Q44, anchor moved to "now" every 250 us by the audio task, spinlock,
  usable from ISRs). Internal clock source: exactly gPTP x fs. Clock source CRF
  input or Input 1-8: a servo at 10 Hz — feed-forward = the reference's rate
  measured from its own timestamps (2 s windows), plus P on the phase error
  (~5 s) — moves the timeline's rate until the talker's samples land on our
  integer indices; holdover when it goes away. Everything follows: ring
  placement, our TX timestamps (`mclk_ns_of_idx`), the USB hooks and so the
  USB host (feedback endpoint). There is no sample-rate converter anywhere.
- **Receive** (`avtp_rx.c`): AAF INT32 and AM824 straight from the EMAC DMA
  buffer (non-cached view, each word read once, `jb_write_aaf_words`) into the
  ring as S32_LE; AM824 keeps 24 bits (low byte 0). Index = the frame count,
  re-derived from the presentation time when they differ by > 1 frame
  (`resync`). AM824: the timestamp is the block whose DBC is a multiple of the
  SYT interval (8 at 48k, 16 at 96k). Input n -> USB capture 8n+1..8n+8. The
  capture side reads at the presentation time itself (extra latency 0).
- **Transmit** (`avtp_tx.c`): the USB16 audio task. The OUT hook files host
  frames (byte-swapped to big endian) in the TX ring at the clock's index; a
  packet stamped T (clock index) carries ring frames T - TX_DELAY and
  avtp_timestamp = ns(T) + presentation offset; sent when now + lead >= T +
  fpp, in rounds (one packet per stream per round, burst cap). AAF INT32,
  bit_depth 32, all 32 bits; VLAN/PCP from the bridge's class A domain. CRF:
  48 kHz base, interval 96, 1 stamp (0x041060010000BB80 — the only CRF value
  Hive calls Milan, also right at 96 kHz audio), 500/s. A stream sends only
  while configured AND on.
- **Talker rules** (`avdecc.c talker_update`): destination MAC from MAAP;
  declared on MSRP while a PROBE_TX came in the last 15 s or a Listener is
  registered; STREAMING only while that Listener is Ready / ReadyFailed (never
  unreserved multicast — the FPGA flooded a bridge once).
- **SRP** (`srp.c`): Domain (class A taken from the bridge's vector, every
  value decoded), Listener + TalkerAdvertise declarations (NEW twice, then
  JoinIn), MVRP VID 2, re-declare 100 ms after a LeaveAll. Listener
  registrations for OUR streams decoded per value (FirstValue + k, 3- and
  4-packed events), 5 s leave timer after Lv / LeaveAll.
- **MAAP** (`maap.c`): one range of 3 addresses from the dynamic pool, 3
  probes, announce every ~30 s, defend, re-pick on conflict.
- **AVDECC** (`avdecc.c`, model in `avdecc.h`): inputs 0/1 AAF (+AM824
  formats), 2 CRF; outputs 0/1 AAF 8 ch, 2 CRF; 32 one-channel clusters, two
  static audio maps; clock sources Internal / Media Clock Input / Input 1-8;
  Identify control (sync LED blinks); ACQUIRE -> NOT_IMPLEMENTED; LOCK_ENTITY
  with owner + 60 s timeout; GET_STREAM_INFO with Milan extension both ways;
  STREAM_OUTPUT counters in the Milan 1.2 layout; SET_STREAM_INFO
  (msrp_acc_lat) and SET/GET_MAX_TRANSIT_TIME set the output offset (stored);
  SET_SAMPLING_RATE stores and reboots; GET_TX_STATE connection_count 0;
  MVU GET_MILAN_INFO (1.2), SYSTEM_UNIQUE_ID, GET_STREAM_INPUT_INFO_EX.
  Stream IDs = our MAC + output index. **Bump `AP_ENTITY_MODEL_ID` whenever
  the descriptors change** (now ...56 04): controllers cache models by ID.
- **USB** (`audio_out.c`, TinyUSB patched copy): direct path, no USB FIFO
  while streaming; feedback = PI on (write head - clock). AVB16 change: the
  write head is re-placed when > 6 frames off the clock and the capture read
  position steps at > 6 frames off (USB16 used 96 / 48), see Latency.

### Numbers (96 kHz)
| | value | where |
|---|---|---|
| AAF packet | 12 frames (6 at 48k), 8000/s per stream | `rate.c` |
| Presentation offset of our outputs | 2 ms default; 0.125..50 ms | `AVTP_TX_OFFSET_NS_*` |
| TX_DELAY / send lead | 0.625 ms / 0.25 ms | `avtp_tx.c` |
| Extra receive latency | 0 | `AP_LATENCY_US_DEFAULT` |
| Receive ring / TX ring | 2048 / 1024 frames, 32-bit samples (128 + 64 KiB internal RAM) | `AP_RING_FRAMES`, `TXR_FRAMES` |
| USB packet | 16 ch x 4 B x 12 (+1) frames = 832 B max per microframe | `audio_format.h` |
| Priorities | avtp_tx 24 (core 1) > emac_rx 23 > gptp 20 > net_in 19 (core 0); avb 6, console 4 (core 1) | `app_config.h` |
| EMAC address filters | 6 of 8: groups 224.0.0.x and 91:e0:f0:00:xx:xx (MAAP, streams), nearest-bridge, MVRP, AVDECC, the USB adapter's computer | `main.c`, `avb.c`, `usbnic.c` |
| Internal heap free | ~132 KB (min seen 71 KB) | status line |

---

## Measured (2026-12-03)

**gPTP / clock**: lock in ~10 s, offset within +-100 ns, link delay
435-475 ns (no PHY latency correction; bridge threshold 800 ns). Following the
Auvitran's CRF: timeline -4.4..-5.2 ppm, phase error 0, converges in ~25 s.

**Loop through the Auvitran, 96 kHz, 16 channels**: 60 s and 300 s bit-exact
(0 of 460.8 M samples), 32-bit random signal bit-exact (the Auvitran passes all
32 bits). Both directions 8150 packets/s per stream, 0 seq errors, 0 late;
the Auvitran's packets arrive >= 1.64 ms before presentation. CPU in full
duplex: emac_rx ~42 % of core 0, avtp_tx ~37-40 % of core 1, wake gap <= 300 us.

### Latency (rtl.c, 96 kHz, host period 256x2, stream positions — a DAW adds its own buffers, ~0.67 ms at 2 x 32)
| path | frames | ms |
|---|---|---|
| loop through the Auvitran, 2 ms both ways (steady, after the first 0.5 s) | 534 | 5.56 |
| device only (local loopback `L 1`), our offset 2 ms | ~274-299 | ~2.9 |
| device only, offset 1 ms | ~177 | ~1.85 |
| device only, offset 0.5 ms | ~129 | ~1.35 (+ DAW 0.67 = ~2.0 vs MU16 1.8) |

- Device only = presentation offset + TX_DELAY (0.625) + ~0.2-0.3 ms USB both
  ways (Linux). The loop through the Auvitran double-counts: it adds the
  Auvitran's own presentation time and buffer.
- Lowering OUR offset with the Auvitran listening: 1.0 / 0.75 ms stay
  bit-exact but the Auvitran re-adjusts its own buffer within seconds and the
  loop RTL goes back to ~533; at **0.5 ms it jumps ~100 frames every ~1.8 s**
  (dropouts in every loop run). Further reduction through a loop needs the
  Auvitran's settings (the user).
- Below 0.5 ms offset with the default TX_DELAY our own packets can leave
  after their presentation time (loopback becomes unstable at 0.25 ms).
  TX_DELAY 0.375-0.5 ms looked possible in loopback but the runs were not
  clean enough to make it the default (still open).
- **Determinism fix**: at a stream start the Linux host fell up to ~70
  frames behind; the feedback took ~1 s to pull back and the RTL differed by
  up to 90 frames from start to start (and the talker sent silence). Now the
  write head is re-placed beyond 6 frames (empty host packets count as a
  nominal slot, the feedback integral is kept) and the capture position steps
  beyond 6 frames; a step clears only the skipped frames. After that: one
  settling within ~0.5 s of a start, then constant (48 markers in a row equal).

---

## Rules that were paid for

### Inherited from USB16 (details in its notebook)
- **The audio task (avtp_tx, core 1) is priority 24, strictly above every
  task on EITHER core.** IDF's SMP kernel can miss a reschedule after
  priority disinheritance through lwIP's mutex; highest-on-its-core is not
  enough. Any new task that uses sockets stays below it. `rescued` on the
  audio-task line must stay 0.
- **emac_rx is pinned to core 0** and **never calls lwIP**: IP frames go
  through the `net_in` task (19). Unpinned at high priority it hopped to core 1
  and held the audio task off.
- The 250 us tick is a **GPTimer**, not an esp_timer (an ISR-dispatch esp_timer
  lost an alarm for 100 ms). No separate pump task.
- **Read the (PTP, esp_timer) pair with interrupts masked**; a reading 1 s off
  (seconds and sub-seconds read separately) is ignored until 8 in a row agree;
  `eth_ts_get_time` reads twice.
- **Never `cache_hal_invalidate_addr()`** (cores share the sync registers); use
  the non-cached alias (+0x40000000) and read each DMA word once.
- **Transmit store-and-forward** (`tx_str_fwd`, threshold 256) and RX flush
  disabled; flow control off; EEE off; RX interrupt coalescing; ETH descriptor
  range raised in the driver copy (`N-Series USB16 PATCH`).
- USB: buffer DMA + PTI; re-arm the OUT endpoint BEFORE processing; feedback
  is our PI, not TinyUSB's FIFO_COUNT; FIFO < 32768 B; `uxTaskGetSystemState`
  is forbidden in the status task (it stalled the pump 9 ms).
- A periodic fault whose period moves from boot to boot: compute the beat of
  the two clocks involved first. When a counter says 0 but audio is wrong,
  check every exit of the code that counts.

### Learned here
- **A flash erase while the host streams killed USB playback** (until
  2026-12-05): the erase (~13 ms for 4 KiB) keeps the USB interrupt off; the
  RX FIFO is then left without room for one isochronous packet
  (GINTSTS.ISOODRP), every later OUT packet is dropped (PTI reports it as a
  failed transfer) and control transfers time out a minute later -- the host
  loses the device. It struck when a new firmware confirmed itself (rollback
  otadata write) during playback. Fix in `dcd_dwc2.c` (`N-Series AVB16
  PATCH`): 16 drops in a row with ISOODRP set -> flush the RX FIFO; ~2 ms of
  audio lost. Short flash writes (NVS) never broke it. Waiting for "USB idle"
  is no answer: PipeWire's loopback keeps the device open for good.
  Console: `F` erases a spare sector (0xF00000, outside the partitions) to
  repeat the test; `U` dumps the OUT completions (ok / zero / failed), RX FIFO
  flushes and the DWC2 endpoint registers.
- **The audio task once stopped for good** ~13 s after a boot (1.1.1 first
  boot, 2026-12-05): tick "rescued" it 8000/s, core 1 idle, nothing sent;
  not seen again in the next 4 boots. Cause unknown (it shares the EMAC transmit mutex
  with lwIP). Since 1.1.1 `tx_stall` logs `AUDIO TASK STALLED` with its state
  and the mutex holder, and reboots after 2 s; `audio_stall_reboots` in
  /api/status counts it across reboots. If it shows up, that log line is the
  lead.
- **Timestamp ONLY gPTP event messages** (SNAPTYPSEL 01, TSEVNTENA 1,
  TSMSTRENA 0 = Sync, Pdelay_Req, Pdelay_Resp). The DAC8's `en_ts4all` is the
  mode that hung the RX FIFO on USB16.
- A bridge's SR domain vector can carry several values (class B + A); decode
  each and take class 6 only.
- Real Milan gear is not always on a gPTP-derived media clock (Auvitran: a few
  ppm off). Without following it (clock source) a sample slips every ~10 s.
- A stream's format is in its first bytes: subtype 0x00 = 61883 (AM824),
  0x02 = AAF. Look at the raw bytes (`s` shows the last tagged frame and the
  first payload words) before blaming a parser.
- Hive's log is the Milan checklist: Identify control value type is 0x0001
  (LINEAR_UINT8; 0x0000 = INT8). Any IEEE error (e.g. NO_SUCH_DESCRIPTOR to
  GET_COUNTERS on the ENTITY — answer NOT_IMPLEMENTED) also removes Milan.
  ACQUIRE must be NOT_IMPLEMENTED.
- A clock-source change made outside AVDECC leaves the controller showing the
  wrong source: every such setting goes through AVDECC (`C` does).
- Work in the USB interrupt must be bounded: a 128 KiB ring clear there held
  core 1 off (124 rescues).
- Settings a controller can store (output offset) may differ from what you
  set on the console: check `s` after every reboot.

---

## Send tick 125 us (2026-12-04)

The sender wakes every 125 us (GPTimer, `TX_TICK_US`); the USB pump and
the fast-clock publish still run every second wake (250 us). Why: a packet
is due at T + fpp - lead = T - 125 us, and with a 250 us wake it left
anywhere from 125 us before T to 125 us after it -- measured at the AVB DAC8
(`../esp32p4-avb-rx`, `/api/transit`) as a 275 us wide arrival spread that
a listener's presentation margin had to absorb. Now packets leave 0-125 us
before T: spread 125 us. With the DAC8's own fixes, a 0.5 ms presentation
offset runs clean into it (0.20-0.425 ms before presentation, 494 000
packets, 0 lost). Cost: avtp_tx 41-43 % of core 1 (was 37-40), wake gap
max ~170 us, `rescued` 3 at boot and not rising, 0 underruns. The Auvitran's
glitches at our 0.5 ms (Latency above) predate this; not re-tested.

## Open work
1. **Latency**: settle TX_DELAY / lead below 0.625 / 0.25 ms with clean
   loopback + network runs (125 us tick done 2026-12-04). Then lower the Auvitran's presentation time with the user and
   re-measure the loop.
2. **Measure on macOS** with the user (LiveProfessor, 32-sample buffers) — the
   only fair comparison with the MU16. Windows too.
3. **Our offset**: the stored 500 us (from Hive) glitches with the Auvitran;
   decide the default with the user.
4. CRF OUTPUT (us as media clock master) never received by anyone.
5. Milan extras: GET_DYNAMIC_INFO (Hive drops to 1.0 rules without it, still
   shows 1.2 now), MVU media clock reference info, Milan 1.3 BIND_STREAM;
   redundancy no.
6. Soaks of hours; 48 kHz with AAF; 100 Mbit only (2 x 8 ch at 96 kHz uses
   ~58 of the 75 Mbit/s AVB may reserve).
7. Clean-up: bring-up diagnostics in the console stats (frame kinds, last
   tagged frame, raw words) and the `D` MSRP dump can go once stable;
   `capcheck.py` is still 24-bit; USB VID/PID are TinyUSB test IDs.

## Files
| file | role |
|---|---|
| `main/media_clock.c` | the timeline (index <-> gPTP), its servo, fast clock, anchor, latency |
| `main/avtp_rx.c` | AAF + AM824 receive into the ring, CRF observed, talker rate/phase |
| `main/avtp_tx.c` | audio task (USB pump + sender), TX ring, AAF + CRF talker, loopback |
| `main/avdecc.c` / `.h` | entity model, AECP, ACMP listener (Milan probing) + talker, MVU |
| `main/srp.c` | MSRP/MVRP talker + listener |
| `main/maap.c` | destination address range |
| `main/avb.c` | L2 dispatcher, AVB control task, bind glue, MAC filters |
| `main/gptp.c`, `ptp_servo.c` | 802.1AS slave (from the AVB DAC8) |
| `main/eth_ts.c` | EMAC bring-up and tuning, zero-copy AAF/AM824 peek, gPTP-only timestamping, raw TX |
| `main/audio_out.c` | TinyUSB glue, the two packet hooks, feedback, pump |
| `main/usbnic.c` | USB network adapter (CDC-NCM): AVDECC + IPv4 bridge with hairpin |
| `main/jitterbuf.c` | receive ring (S32_LE) |
| `main/console.c`, `main.c` | console; start order and the 5 s status lines |
| `main/app_config.h`, `audio_format.h`, `tusb_config.h` | geometry, priorities, identity, USB sizes |
| `components/esp_eth`, `components/espressif__tinyusb` | patched copies (from USB16) |
| `tools/` | monitor, looptest/loopan, rtl.c |

## Related trees
- `../esp32p4-aoip-usb16` — the AoIP (Dante-compatible) version of this bridge
  and the origin of the USB side; its notebook has the history.
- `../esp32p4-avb-rx` — AVB DAC8 listener; origin of gPTP/SRP/AVDECC. It still
  grants ACQUIRE (Hive drops Milan) and timestamps all frames.
- `~/GenAVB_TSN-7_3` (NXP), `~/Hive/3rdparty/avdecc` (the avdecc 4.3.1 Hive
  runs: its controller checks decide the Milan badge; Milan 1.3 template in
  `tests/data/ChannelConnection/Entity_0x01.json`).
- `../FPGA/dante-usb/_avb_reference/firmware` — the user's avb-aes3 FPGA AVB code.
