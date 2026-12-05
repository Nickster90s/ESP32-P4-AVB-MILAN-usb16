// AVB glue: the L2 frame dispatcher and the AVB control task.
//
//   EMAC receive task (core 0)              AVB control task (core 1)
//   --------------------------              -------------------------
//   AAF   0x22F0  -> receive ring (peek)
//   gPTP  0x88F7  -> gptp queue
//   CRF   0x22F0  -> rate / lock            AVDECC (ADP/AECP/ACMP), MSRP, MVRP, MAAP
//   ADP/AECP/ACMP, MAAP, MSRP, MVRP ------>   <- queue of whole frames
//   IP / ARP -> lwIP (net_in task)          binding -> avtp_rx + srp + MAC filter
//                                           talker  -> srp + avtp_tx
//
// The audio data path never leaves the receive task (in) or the audio task
// (out); the control plane never runs on the receive core.

#ifndef AVB_H
#define AVB_H

#include <stdint.h>
#include "esp_err.h"

typedef struct {
    uint32_t ptp, crf, aaf_copied, control, msrp, maap, other_avtp, vlan_tagged;
    uint32_t control_dropped;
} avb_rx_stats_t;

esp_err_t avb_start(void);
// An untagged AVDECC/MAAP/SRP frame from elsewhere than the wire (the USB
// network adapter): into the control queue as if received. One caller task.
void avb_inject_control(const uint8_t *frame, uint32_t len);
void avb_get_rx_stats(avb_rx_stats_t *out);

#endif // AVB_H
