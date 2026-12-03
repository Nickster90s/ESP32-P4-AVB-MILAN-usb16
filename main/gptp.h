// IEEE 802.1AS (gPTP) slave: layer 2, peer-to-peer delay, two-step.
//
// SLAVE ONLY. We never send Sync or Announce, so we never take part in BMCA
// and can never become grandmaster -- right for a DAC. The bridge port we are
// attached to is our master; it forwards the grandmaster's time with its own
// residence time folded into the Follow_Up correctionField, which is exactly
// what PTPv1 lacked on the AoIP receiver (its offset outliers were switch
// queueing that nothing could correct).
//
// What a gPTP end station owes the bridge, and what this module does:
//
//   Pdelay requester   Pdelay_Req every second (4 Hz until measured); the
//                      responses give our link delay and neighborRateRatio.
//   Pdelay responder   the bridge measures US the same way. If we do not
//                      answer, or answer with a delay over its threshold
//                      (800 ns default), the bridge marks the port not
//                      asCapable and STOPS SENDING SYNC. See eth_ts.h on
//                      timestamp latency.
//   Sync / Follow_Up   offset = t2 - (preciseOrigin + FU correction) - delay.
//   Announce           grandmaster identity and quality, for AVDECC.
//
// Wire details carried over from the FPGA (firmware/gptp.c), each of which
// cost a bench session there:
//   - transportSpecific MUST be 1 in byte 0, or gPTP peers drop the frame.
//   - ptpTimescale on every message; twoStep on Pdelay_Resp.
//   - Use the Follow_Up correctionField alone; adding Sync's double-counts
//     bridge residence time (matches GenAVB md_sync_rcv).
//   - Announce body starts with a 10-byte originTimestamp before the GM
//     fields; missing it shifts every field and yields a bogus GM id.

#ifndef GPTP_H
#define GPTP_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "eth_ts.h"

typedef struct {
    // Identity
    uint8_t  clock_id[8];

    // State
    bool     have_master;          // Sync seen within the receipt timeout
    bool     locked;               // servo locked
    bool     as_capable;           // our Pdelay to the bridge is valid
    int64_t  offset_ns;            // last raw offset (slave - master)
    int64_t  filtered_ns;          // after the servo's median
    int64_t  mean_path_delay_ns;
    int32_t  nrr_ppb;              // neighborRateRatio - 1, ppb
    int32_t  rate_ppb;             // servo integral only -- the crystal error
    int32_t  out_ppb;              // last P+I command to the PTP clock
    int8_t   log_sync_interval;    // from the bridge's Sync header

    // Any step moves absolute time out from under anything anchored to it.
    // media_clock.c re-anchors when this moves.
    uint32_t step_count;
    uint32_t phase_shifts;         // small steps taken while locked (no re-anchor)

    // Master port (the bridge) and grandmaster (from Announce)
    uint8_t  master_port_id[10];
    bool     gm_valid;
    uint8_t  gm_id[8];
    uint8_t  gm_priority1, gm_class, gm_accuracy, gm_priority2;
    uint16_t gm_variance;
    uint16_t gm_steps_removed;
    uint32_t gm_changes;
    // Path trace TLV from Announce (802.1AS 10.6.3.3.2): GM first, then each
    // bridge. GET_AS_PATH reports it.
    uint8_t  path_n;
    uint8_t  path[4][8];

    // Counters
    uint32_t rx_sync, rx_followup, rx_announce;
    uint32_t rx_pdelay_req, rx_pdelay_resp, rx_pdelay_resp_fup;
    uint32_t rx_not_gptp, rx_wrong_domain, rx_dropped;
    uint32_t lost_followup, orphan_followup, no_hw_ts;
    uint32_t tx_pdelay_req, tx_pdelay_resp, tx_failed;
    uint32_t pdelay_timeouts, pdelay_rejected;
    uint32_t servo_updates, sync_timeouts;
} gptp_state_t;

extern gptp_state_t g_gptp;

esp_err_t gptp_start(void);

// From the L2 dispatcher, on the EMAC receive task. Copies and returns.
void gptp_rx(const uint8_t *frame, uint32_t len, const eth_ts_time_t *ts);

// gPTP now, in ns. 0 if the clock cannot be read.
static inline int64_t gptp_now_ns(void) { return eth_ts_now_ns(); }

#endif // GPTP_H
