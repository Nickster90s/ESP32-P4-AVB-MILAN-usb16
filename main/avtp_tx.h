// Transmit: host playback (USB) -> AVB talker streams, and the audio task.
//
//   USB OUT hook (audio_out.c) --avtp_tx_write_at--> transmit ring --audio task--> EMAC
//
// Three stream outputs, as the AVDECC model has them:
//   0, 1  AAF, 8 channels each (playback channels 1-8, 9-16), INT_32BIT, all
//         32 bits of the host's S32_LE samples, 6 frames/packet at 48 kHz or 12 at
//         96 kHz: one packet per stream every 125 us (class A).
//   2     CRF, audio-sample type, 48 kHz base, one timestamp every 96 base
//         samples (Milan's 0x041060010000BB80): 500 packets/s.
//
// TIMESTAMPS. Frames are filed in the ring at the clock index the USB hook
// read when the host packet came in. A packet stamped T (clock index of its
// first frame) carries ring frames T - TX_DELAY..., and its avtp_timestamp is
// T/fs + presentation offset: a listener presents the sample `offset` after
// we sent it (2 ms by default, Milan class A), and our own share of the
// latency, USB -> wire, is TX_DELAY (0.625 ms).
//
// The audio task (core 1, priority 24, woken every 250 us by a GPTimer) also
// runs the USB pump and publishes the fast clock -- the USB16 design, see
// that project's CLAUDE.md for why each of those choices is what it is.

#ifndef AVTP_TX_H
#define AVTP_TX_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "app_config.h"

#define AP_NTX              AP_NCH          // transmit channels = USB playback channels
#define AVTP_TX_N_AAF       AP_AAF_STREAMS  // outputs 0, 1
#define AVTP_TX_CRF         AP_AAF_STREAMS  // output 2
#define AVTP_TX_N           (AP_AAF_STREAMS + 1)

#define AVTP_TX_OFFSET_NS_DEFAULT   2000000     // class A max transit time
#define AVTP_TX_OFFSET_NS_MIN       125000
#define AVTP_TX_OFFSET_NS_MAX       50000000

typedef struct {
    uint32_t packets;          // sent
    uint32_t send_errors;      // the EMAC refused
    uint32_t underruns;        // packets sent as silence: ring had no data yet
    uint32_t resyncs;          // the stream re-placed on the timeline (MEDIA_RESET)
    uint32_t starts, stops;    // STREAM_START / STREAM_STOP (Milan counters)
} avtp_tx_out_stats_t;

typedef struct {
    avtp_tx_out_stats_t out[AVTP_TX_N];
    uint32_t ring_jumps;        // USB blocks that did not continue the previous one
    uint32_t send_us_sum, send_us_n;
    uint32_t wake_gap_max_us;   // longest time between two wakes (nominal 250)
    uint32_t isr_gap_max_us;
    uint32_t wake_latency_max_us;
    uint32_t wake_rescues;      // wakes still unanswered one period later (must stay 0)
    uint32_t pass_max_us;
    uint32_t send_max_us;
    uint32_t burst_max;
} avtp_tx_stats_t;

esp_err_t avtp_tx_start(void);          // the audio task (pump + sender)

// USB side (audio_out.c).
void avtp_tx_silence_to(uint64_t now);                                       // host not playing
void avtp_tx_write_at(const uint8_t *le32, uint32_t nframes, int64_t idx);   // from the USB ISR

// Control side (AVB task). A stream sends only while it is configured AND on.
void avtp_tx_configure(int out, const uint8_t stream_id[8], const uint8_t dest_mac[6],
                       uint16_t vlan_id, uint8_t pcp);
void avtp_tx_set_on(int out, bool on);
bool avtp_tx_is_on(int out);
void avtp_tx_set_offset_ns(int out, uint32_t ns);
uint32_t avtp_tx_get_offset_ns(int out);

void avtp_tx_get_stats(avtp_tx_stats_t *out);     // resets the *_max fields
void avtp_tx_get_out_counts(int out, avtp_tx_out_stats_t *c);
uint32_t avtp_tx_stall_reboots(void);   // audio task found stalled -> reboot, across reboots   // one output's counters, resets nothing (web page)

// Peak per transmit channel (what the host plays) since the last call, 24-bit.
void avtp_tx_take_peaks(uint32_t out[AP_NTX]);

// How far ahead of nominal packets are sent. Bench knob.
void     avtp_tx_set_lead_us(uint32_t us);
// TX_DELAY: how far behind the clock the data a packet carries is (bench knob).
void     avtp_tx_set_delay_us(uint32_t us);
uint32_t avtp_tx_get_delay_us(void);
uint32_t avtp_tx_get_lead_us(void);

#endif // AVTP_TX_H
