// IEEE 1722.1 AVDECC entity for a Milan talker + listener: ADP, AECP (AEM +
// Milan vendor unique), ACMP with Milan binding and probing (listener) and
// PROBE_TX answering (talker).
//
// Entity model:
//
//   ENTITY "N-Series AVB16"
//   CONFIGURATION 0
//     AUDIO_UNIT 0 (48 / 96 kHz, one per boot)
//       STREAM_PORT_INPUT 0   16 AUDIO_CLUSTERs (0..15),  AUDIO_MAP 0
//       STREAM_PORT_OUTPUT 0  16 AUDIO_CLUSTERs (16..31), AUDIO_MAP 1
//     STREAM_INPUT 0   "Input 1-8"           AAF 1/2/4/6/8 ch, 32-bit  -> USB capture 1-8
//     STREAM_INPUT 1   "Input 9-16"          AAF                       -> USB capture 9-16
//     STREAM_INPUT 2   "Media Clock Input"   CRF 48 kHz
//     STREAM_OUTPUT 0  "Output 1-8"          AAF 8 ch, 32-bit          <- USB playback 1-8
//     STREAM_OUTPUT 1  "Output 9-16"         AAF                       <- USB playback 9-16
//     STREAM_OUTPUT 2  "Media Clock Output"  CRF 48 kHz
//     AVB_INTERFACE 0
//     CLOCK_SOURCE 0   Internal (gPTP-derived)
//     CLOCK_SOURCE 1   Media Clock Input stream (CRF)
//     CLOCK_SOURCE 2   Input 1-8 stream (AAF / AM824)
//     CLOCK_DOMAIN 0
//     CONTROL 0        Identify
//     LOCALE 0 / STRINGS 0
//
// Why CRF in AND out: Hive's Milan checks want a CRF input in the clock
// domain of an AAF talker, and a CRF output too once there are two or more
// AAF inputs (avdecc controller, Milan 7.2.2).
//
// MILAN BINDING (Milan 5.5, listener): a controller's BIND_RX names only the
// talker entity and stream index. We answer at once, store the binding (it
// survives reboot), and PROBE the talker ourselves to learn stream_id and
// destination MAC.
//
// TALKER (Milan 5.3.7): an output's destination MAC comes from MAAP. It is
// declared on MSRP while a listener has probed it in the last 15 s or a
// Listener attribute is registered for it, and SENDS only while that Listener
// registration is Ready or ReadyFailed.

#ifndef AVDECC_H
#define AVDECC_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#define AVDECC_N_INPUTS     3
#define AVDECC_N_AAF        2
#define AVDECC_INPUT_CRF    2
#define AVDECC_N_OUTPUTS    3
#define AVDECC_OUTPUT_CRF   2

#define AVDECC_CLK_INTERNAL 0
#define AVDECC_CLK_CRF      1
#define AVDECC_CLK_AAF0     2

// Milan probing status (GET_STREAM_INFO / GET_STREAM_INPUT_INFO_EX)
#define PROBING_DISABLED    0
#define PROBING_PASSIVE     1
#define PROBING_ACTIVE      2
#define PROBING_COMPLETED   3

typedef struct {
    bool     bound;                 // a controller bound this input to a talker
    uint8_t  talker_id[8];
    uint16_t talker_uid;
    bool     talker_present;        // talker currently advertised on ADP
    uint8_t  probing;
    uint8_t  acmp_status;           // of the last probe
    bool     connected;             // stream identity known, stream bound
    uint8_t  stream_id[8];
    uint8_t  dest_mac[6];
    uint16_t vlan_id;
    uint32_t probes_sent, probe_timeouts;
    uint32_t media_locked, media_unlocked, interrupted;
} avdecc_input_info_t;

typedef struct {
    uint8_t  stream_id[8];
    bool     dest_valid;            // MAAP has given us an address
    uint8_t  dest_mac[6];
    bool     declared;              // TalkerAdvertise on MSRP
    uint8_t  listener;              // MSRP_LISTENER_* registered for it
    bool     streaming;
    uint32_t probes_rx;             // PROBE_TX received
    uint32_t offset_ns;             // presentation time offset (max transit time)
} avdecc_output_info_t;

typedef struct {
    uint32_t adp_tx, adp_rx, aecp_rx, aecp_tx, acmp_rx, acmp_tx;
    uint32_t unsol_tx;
    uint16_t clock_source;
    bool     clock_locked;
    uint8_t  unsol_controllers;
    bool     identify;
} avdecc_stats_t;

// Bind / unbind a received stream on the data path. AVB control task.
typedef void (*avdecc_stream_cb_t)(int input, const uint8_t *stream_id, const uint8_t *dest_mac);

esp_err_t avdecc_init(const uint8_t mac[6], avdecc_stream_cb_t on_bind, avdecc_stream_cb_t on_unbind);

void avdecc_rx(const uint8_t *frame, uint32_t len);   // whole frame, AVTP control subtype
void avdecc_poll(void);                                // every ~10 ms from the AVB task

// SRP saw a TalkerAdvertise: refresh MSRP-derived stream info.
void avdecc_talker_advertised(const uint8_t *stream_id, const uint8_t *dest_mac);
// SRP: the Listener registration for one of our outputs changed.
void avdecc_listener_changed(int output, uint8_t decl);
// MAAP: our destination addresses became valid / were lost.
void avdecc_maap_changed(bool valid);

void avdecc_get_input(int input, avdecc_input_info_t *out);
void avdecc_get_output(int output, avdecc_output_info_t *out);
void avdecc_get_stats(avdecc_stats_t *out);
const uint8_t *avdecc_entity_id(void);
const char *avdecc_entity_name(void);
void avdecc_set_entity_name(const char *name);

// Bind input `input` to a talker stream, as a controller's BIND_RX would (console).
void avdecc_bind_input(int input, const uint8_t talker_id[8], uint16_t talker_uid);

// Clock source 0..2, as a controller's SET_CLOCK_SOURCE would (console).
void avdecc_set_clock_source(int src);

// Presentation offset (max transit time) of every output, as a controller's
// SET_MAX_TRANSIT_TIME would: stored, controllers notified (console).
void avdecc_set_output_offset_us(uint32_t us);

// Print the other entities heard on ADP (console).
void avdecc_print_entities(void);

// Forget all bindings (console escape hatch for a stale saved state).
void avdecc_unbind_all(void);

#endif // AVDECC_H
