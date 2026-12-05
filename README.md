# AVB16 — 16x16 USB audio <-> AVB/Milan on an ESP32-P4

A Waveshare ESP32-P4-ETH as a 16-in / 16-out USB (UAC2) sound card that is an
AVB/Milan entity on the network:

- **USB:** 16 in / 16 out, UAC2, 32 bit (S32_LE), asynchronous with feedback.
- **Talker:** USB playback 1-8 and 9-16 as two 8-channel AAF streams
  (INT32, all 32 bits, class A), plus a CRF media-clock stream.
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

Status (2026-12-03): Hive shows it as Milan 1.2. Against an AVB bridge and an
Auvitran at 96 kHz: 16 channels each way bit-exact over 5 minutes (also with
random 32-bit audio), following the Auvitran's media clock. Round-trip
latency of the device alone is about the presentation offset + 0.9 ms
(1.35 ms at a 0.5 ms offset, Linux host). Not yet tested: macOS/Windows,
CRF output, hours-long soaks. See `CLAUDE.md` for the details.

**Web page** (since 1.1.0): `http://<its link-local address>/` or
`http://n-series-avb16-XXXXXX.local/` -- gPTP, USB, clock source, every
stream, capture mute, and the signed firmware update: from the update server
(products `avbusb16` / `avbusb16v3`) or a `.fw` file. The page also offers the
AoIP USB16 firmware (`usb16` / `usb16v3`, `../esp32p4-aoip-usb16`): the same
board switches between AoIP and AVB/Milan without USB, and the AoIP page
switches back. A new image runs on trial until it has run 60 s and its page
has been opened once; a reset before that boots the previous one again.
Releases: `echo x.y.z > version.txt && tools/release.sh "notes"` (needs the
DAC8/USB16 signing key in `.secrets/fw-sign-key.pem`, not in git).

**USB network adapter** (since 1.2.0, on by default; switch on the web page,
which restarts the device): next to the sound card the computer gets a network
adapter (CDC-NCM, the operating system's own driver), so a controller such as
Hive and the web pages work through the USB cable alone, like the MU16's
built-in adapter. It carries only:

- AVDECC (ADP, AECP, ACMP) -- this device's own entity included;
- ARP and IPv4 that is unicast, broadcast or mDNS -- the web pages of this
  device (also its firmware update) and of the others, `.local` names.

No audio streams, gPTP, SRP, other multicast or IPv6, and at most 10 Mbit/s
each way: the audio network never sees the computer's own traffic. The
computer's address on it is this device's MAC with the locally administered
bit set (`ea:...` for `e8:...`). With the adapter on, the USB product id is
0x4017 (0x4016 without). Linux names the interface `enx<mac>`; a fixed name:

```
# /etc/systemd/network/10-avb16.link
[Match]
MACAddress=ea:f6:0a:e4:1d:02
[Link]
Name=avb16-usb
```

Hive on Linux shows interface names only. A Flatpak browser resolves `.local`
through systemd-resolved: `MulticastDNS=resolve` in resolved and
`nmcli connection modify <conn> connection.mdns resolve` on the adapter's
connection.

Derived from `../esp32p4-aoip-usb16` (USB side, Ethernet tuning, audio task)
and `../esp32p4-avb-rx` (gPTP, SRP, AVDECC). Not affiliated with Avnu,
Audinate or the makers of the equipment named here.

```bash
. ~/esp/esp-idf-v5.5.6/export.sh
idf.py build && idf.py -p /dev/ttyACM0 flash
python3 tools/monitor.py --seconds 30 --send s
```
