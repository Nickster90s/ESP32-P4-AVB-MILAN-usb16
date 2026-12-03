// AVTP stream reception: two AAF audio inputs into the receive ring, and the
// CRF media-clock input (observed and counted).
//
// AAF runs on the EMAC receive task (core 0), straight from the driver's DMA
// buffer (eth_ts.c, zero-copy peek): 16 000 packets a second at 2 x 8000. No
// allocation, no logging, no blocking, no copy of the frame.
//
// PLACEMENT. An AAF packet says "the first sample in me is presented at gPTP
// time PT". Our timeline is sample index = gPTP time x fs (media_clock.c), so
// the packet's index is round(PT x fs) and the capture side reads the ring at
// now (+ the optional extra latency): a sample leaves for the host at its
// presentation time. Between packets the index advances by the frame count;
// it is re-derived from PT only when the two disagree by more than one frame
// (talker restart, or a talker whose media clock is not gPTP-derived: then
// one frame slips each time the drift accumulates a frame -- counted as
// MEDIA_RESET / resyncs).
//
// Input n carries USB capture channels 8n+1 .. 8n+8. A stream with fewer than
// 8 channels fills the first ones; more than 8 are ignored.

#ifndef AVTP_RX_H
#define AVTP_RX_H

#include <stdint.h>
#include <stdbool.h>
#include "eth_ts.h"
#include "app_config.h"

#define AVTP_RX_N_AAF   AP_AAF_STREAMS      // inputs 0, 1
#define AVTP_RX_CRF     AP_AAF_STREAMS      // input 2
#define AVTP_RX_N       (AP_AAF_STREAMS + 1)

typedef struct {
    uint32_t packets;          // for our bound stream
    uint32_t seq_errors;
    uint32_t bad_format;       // format / rate / length we cannot take
    uint32_t tv_clear;         // timestamp not valid
    uint32_t tu;               // talker flagged timestamp uncertain
    uint32_t resyncs;          // re-placed on PT (media reset)
    uint32_t late;             // arrived after its presentation time had been read
    uint32_t early;            // beyond the ring's future guard
    uint8_t  channels, bit_depth, format;
    uint16_t frames_per_pkt;
    int32_t  transit_us;       // PT - arrival, last packet (how early it came)
    int32_t  transit_min_us;   // smallest since bind
    int32_t  talker_ppb;       // the talker's media clock against gPTP, from its timestamps
    bool     talker_ppb_valid;
} avtp_rx_in_stats_t;

typedef struct {
    avtp_rx_in_stats_t in[AVTP_RX_N];
    uint32_t aaf_other_stream; // AAF for a stream we are not bound to
    uint32_t crf_base_hz;
    uint16_t crf_ts_interval;
    int32_t  crf_ppb;          // CRF media clock against gPTP, last window
} avtp_rx_stats_t;

void avtp_rx_init(void);

// Bind / unbind input `in` (0..AVTP_RX_N-1) to a stream ID. Control task.
void avtp_rx_bind(int in, const uint8_t *stream_id);
void avtp_rx_unbind(int in);

// From eth_ts (AAF, non-cached DMA view) and from the L2 dispatcher (CRF,
// `pdu` = AVTP subtype byte, cached copy).
void avtp_rx_aaf_peek(const volatile uint32_t *w, uint32_t len, uint32_t h);
void avtp_rx_crf(const uint8_t *pdu, uint32_t len, const eth_ts_time_t *ts);

// Receiving right now (a packet within the last 100 ms)?
bool avtp_rx_active(int in);

void avtp_rx_get_stats(avtp_rx_stats_t *out);

// Peak |sample| per capture channel since the last call, 24-bit magnitude.
void avtp_rx_take_peaks(uint32_t *out);           // AP_NCH entries

#endif // AVTP_RX_H
