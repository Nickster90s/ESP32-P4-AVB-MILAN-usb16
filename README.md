# AVB16 — 16x16 USB audio <-> AVB/Milan on an ESP32-P4

A Waveshare ESP32-P4-ETH as a 16-in / 16-out USB (UAC2) sound card that is an
AVB/Milan entity on the network:

- **Talker:** USB playback 1-8 and 9-16 as two 8-channel AAF streams
  (INT32, 24 bits used, class A), plus a CRF media-clock stream.
- **Listener:** two 8-channel inputs (AAF, or legacy IEC 61883-6 AM824 as
  MOTU and some Auvitran setups send) to USB capture 1-8 and 9-16, plus a CRF
  input. Milan binding (BIND_RX + probing), saved across reboots.
- **Clock:** gPTP slave (802.1AS). The media clock is gPTP itself (clock
  source Internal), or follows the CRF input or input 1-8 (clock source in the
  controller). The USB host follows through the feedback endpoint; there is
  no sample-rate converter anywhere.
- 48 or 96 kHz, chosen in the controller (stored; the device restarts).
- Presentation time offset of the outputs (max transit time) settable from
  the controller; 2 ms by default.

Status (2026-12-03): gPTP, MSRP/MVRP, MAAP, AVDECC discovery and listener
binding work against an AVB bridge and an Auvitran; receive verified (no loss,
clock following). Transmit and the Hive/Milan view are not tested yet. See
`CLAUDE.md` for the details, the measurements and what is open.

Derived from `../esp32p4-aoip-usb16` (USB side, Ethernet tuning, audio task)
and `../esp32p4-avb-rx` (gPTP, SRP, AVDECC). Not affiliated with Avnu,
Audinate or the makers of the equipment named here.

```bash
. ~/esp/esp-idf-v5.5.6/export.sh
idf.py build && idf.py -p /dev/ttyACM0 flash
python3 tools/monitor.py --seconds 30 --send s
```
