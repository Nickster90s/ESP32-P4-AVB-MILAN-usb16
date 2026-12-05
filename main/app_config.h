// Board, stream geometry and tunables for the 16x16 USB (UAC2) <-> AVB/Milan
// bridge ("AVB16").
//
// Target: Waveshare ESP32-P4-ETH. No DAC, no I2S: the audio clock is gPTP
// time and the host follows it through the USB feedback endpoint.
//
// This file started as the AoIP bridge's (../esp32p4-aoip-usb16), which
// started as the DAC8 receiver's. Values that cite a bench were learned
// there. Do not "tidy" a value without reading its comment first.

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

// ---------------------------------------------------------------------------
// Stream geometry
// ---------------------------------------------------------------------------

#define AP_NCH              16          // 16 receive channels -> USB capture, 16 USB playback -> transmit
#define AP_BITS_PER_SAMPLE  24          // significant bits; AAF carries them in 32-bit slots

// AVB streams: two 8-channel AAF streams each way, plus CRF each way.
#define AP_AAF_STREAMS      2
#define AP_AAF_CH           8           // channels per AAF stream (Milan base format maximum)

// ---------------------------------------------------------------------------
// SAMPLE RATE -- one per boot
// ---------------------------------------------------------------------------
//
// 48 or 96 kHz, the same for the network and for USB (the USB descriptor
// offers exactly the rate the device is running at). Precedence at boot:
//
//     -DSAMPLE_RATE=... (pins it)  >  NVS "rate" (set from the controller,
//     takes effect after the restart it triggers)  >  AP_RATE_DEFAULT
//
// A rate change tears down every subscription and re-anchors the media clock
// anyway, and devices in different clock domains cannot subscribe to each
// other at all, so "one rate per boot" costs nothing.

#define AP_RATE_48K         48000
#define AP_RATE_96K         96000

#ifndef AP_RATE_DEFAULT
# ifdef AP_SAMPLE_RATE
#  define AP_RATE_DEFAULT   AP_SAMPLE_RATE      // -DSAMPLE_RATE pins it
#  define AP_RATE_PINNED    1
# else
#  define AP_RATE_DEFAULT   AP_RATE_96K
# endif
#endif
#ifndef AP_RATE_PINNED
# define AP_RATE_PINNED     0
#endif

// Sync LED (sync_led.c): GPIO -> resistor (~1 k) -> LED -> GND. On = PTP and
// media clock locked. -1 = no LED. Keep it off the strapping pins (GPIO34..38)
// and the Ethernet pins (28..31, 34, 35, 49, 50, 52).
#define AP_PIN_SYNC_LED     15

// ---------------------------------------------------------------------------
// Buffers are sized for the FASTEST rate and under-filled at the slower one
// ---------------------------------------------------------------------------

#define AP_RATE_MAX         AP_RATE_96K

// Class A: one AAF packet per stream every 125 us -> 6 frames at 48 kHz,
// 12 at 96 kHz.
#define AP_CLASS_A_PPS      8000
// (runtime: rate.h, rate_get()->fpp = hz / 8000)
#define AP_BLOCKS_PER_S     AP_CLASS_A_PPS

// ---------------------------------------------------------------------------
// Latency
// ---------------------------------------------------------------------------

// Extra receive latency on top of the talker's presentation time. AVB says
// WHEN a sample is presented (avtp_timestamp = capture + max transit time,
// 2 ms for class A by default): the capture side reads the ring at exactly
// that index, so 0 is the right value. A positive value delays everything
// received by that much more (bench knob, NVS).
#define AP_LATENCY_US_DEFAULT   0
#define AP_LATENCY_US_MAX       10000

// ---------------------------------------------------------------------------
// Jitter buffer
// ---------------------------------------------------------------------------

// Ring depth in frames. MUST be a power of two.
//
// 2048 frames: 16 ch x 3 B = 96 KiB, 21 ms at 96 kHz, the same at both rates.
// It must stay in internal SRAM (jitterbuf.c asks for MALLOC_CAP_INTERNAL):
// PSRAM access latency in the USB interrupt is jitter this design avoids.
#define AP_RING_FRAMES      2048
#define AP_RING_MASK        (AP_RING_FRAMES - 1)

// A packet whose timestamp is further ahead than this is rejected rather than
// written. Without it a single corrupt timestamp scribbles over the whole ring.
#define AP_FUTURE_GUARD_FRAMES  (AP_RING_FRAMES / 2)

// ---------------------------------------------------------------------------
// Pins -- Waveshare ESP32-P4-ETH
// ---------------------------------------------------------------------------

// Ethernet -- see sdkconfig.defaults. IP101 on RMII, MDC/MDIO below.
#define AP_PIN_ETH_MDC      31
#define AP_PIN_ETH_MDIO     52
#define AP_PIN_ETH_REF_CLK  50      // 50 MHz IN from the board's oscillator
#define AP_PIN_ETH_PHY_RST  -1      // not wired on this board
#define AP_ETH_PHY_ADDR     1

// ---------------------------------------------------------------------------
// Timestamp latency (eth_ts.h)
// ---------------------------------------------------------------------------
//
// MAC-to-wire latency of the IP101 at 100 Mbit/s, applied to every hardware
// stamp. UNMEASURED: 0 until a bench number exists. If the bridge reports our
// link delay above 800 ns and stops sending Sync, this is where it is fixed;
// the console 'y' command sets it live.
#define AP_TS_RX_LATENCY_NS 0
#define AP_TS_TX_LATENCY_NS 0

// ---------------------------------------------------------------------------
// Media clock
// ---------------------------------------------------------------------------

// How often the media clock is looked after (anchor, PTP steps), per second.
#define AP_MCLK_UPDATE_HZ       10

// Bound on the crystal error taken from the PTP servo (media_clock.c): a
// crystal further off than 200 ppm is broken, not trimmed.
#define AP_MCLK_FF_PPB_MAX      200000

// ---------------------------------------------------------------------------
// Identity
// ---------------------------------------------------------------------------

#define AP_DEFAULT_NAME     "N-Series AVB16"
#define AP_VENDOR_NAME      "N-Series"
#define AP_MODEL_NAME       "ESP32-P4 AVB16 USB"
#define AP_FIRMWARE_VERSION "0.1.0"
// Entity model ID: identifies the PRODUCT, same on every unit. Locally
// administered OUI placeholder | "NSAV" | 0x03 (FPGA endpoint 0x01, DAC8 0x02).
// A NEW MODEL ID IS NEEDED WHENEVER THE DESCRIPTOR TREE CHANGES: Hive caches
// the model by this ID and does not re-read descriptors it believes it knows.
#define AP_ENTITY_MODEL_ID  { 0x02, 0xFF, 0xEE, 0x4E, 0x53, 0x41, 0x56, 0x04 }

// ---------------------------------------------------------------------------
// Task layout
// ---------------------------------------------------------------------------
// Core 0: Ethernet receive (emac_rx decodes AAF in place), gPTP, and the
//         hand-over of other frames to lwIP.
// Core 1: the audio task (USB clock + AAF/CRF transmit), the USB interrupt,
//         the AVB control task (AVDECC, MSRP/MVRP, MAAP), lwIP, console.
//
// Do not move a control-plane task to core 0.

#define AP_CORE_AUDIO       0
#define AP_CORE_CONTROL     1

// The audio/transmit task (core 1) must be STRICTLY above every task on either
// core, and the Ethernet receive task above everything else on core 0: a task
// on core 1 that inherits a core-0 task's priority through an lwIP mutex must
// still be below the audio task. See aoip_tx_start() for what happens if not.
#define AP_PRIO_TX          24      // avtp_tx, core 1
#define AP_PRIO_EMAC_RX     23      // emac_rx, core 0
#define AP_PRIO_PTP         20      // gptp, core 0
#define AP_PRIO_NET_IN      19      // hands IP frames to lwIP for emac_rx (core 0), just above tcpip
#define AP_PRIO_AVB         6       // AVB control task (AVDECC, SRP, MAAP), core 1
#define AP_PRIO_CONTROL     5
#define AP_PRIO_USBNIC      5       // USB network adapter (usbnic.c), core 1


// ---------------------------------------------------------------------------
// Compile-time sanity
// ---------------------------------------------------------------------------
#include <assert.h>

// jitterbuf.c masks with AP_RING_MASK; a non-power-of-two silently corrupts.
static_assert((AP_RING_FRAMES & (AP_RING_FRAMES - 1)) == 0,
              "AP_RING_FRAMES must be a power of two");

#endif // APP_CONFIG_H
