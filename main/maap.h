// MAAP (IEEE 1722-2016 Annex B): dynamic allocation of the multicast
// destination addresses our talker streams are sent to.
//
// One range of AVTP_TX_N consecutive addresses, picked at random from the
// dynamic pool 91:E0:F0:00:00:00 - 91:E0:F0:00:FD:FF, probed three times
// (~0.5 s apart), then announced every ~30 s and defended against probes.
// A conflicting announce or defend makes us pick a new range. Milan talkers
// use MAAP (GenAVB acmp_milan.c declares a stream only with a valid MAAP
// address); a talker without a valid address answers PROBE_TX with
// TALKER_DEST_MAC_FAIL.
//
// Runs on the AVB control task.

#ifndef MAAP_H
#define MAAP_H

#include <stdint.h>
#include <stdbool.h>

// `on_change` is called when the range becomes valid, or is lost.
typedef void (*maap_cb_t)(bool valid);

void maap_init(const uint8_t mac[6], uint16_t count, maap_cb_t on_change);
void maap_rx(const uint8_t *frame, uint32_t len);   // whole frame, subtype 0xFE
void maap_poll(void);

bool maap_valid(void);
void maap_addr(uint16_t k, uint8_t out[6]);          // k-th address of the range

typedef struct { uint32_t probes_tx, announces_tx, defends_tx, conflicts, rx; } maap_stats_t;
void maap_get_stats(maap_stats_t *out);

#endif // MAAP_H
