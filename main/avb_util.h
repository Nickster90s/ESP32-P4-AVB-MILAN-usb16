// Byte order, identifiers and the one monotonic clock every AVB module shares.
//
// THE MONOTONIC CLOCK IS esp_timer, NOT gPTP. On the FPGA every *_ms age was
// derived from the TSU, so a gPTP step moved "now" under every stored stamp
// and the ages underflowed -- the source of the sync-timeout / registration
// flapping bugs recorded as gptp-time-base-consistency-when-computing-ages.
// Here the PTP clock is only ever used for protocol timestamps; ages, timers
// and timeouts come from avb_ms(), which a PTP step cannot touch.

#ifndef AVB_UTIL_H
#define AVB_UTIL_H

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "esp_timer.h"

static inline uint16_t rd16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }
static inline uint32_t rd32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
static inline uint64_t rd48(const uint8_t *p) { return ((uint64_t)rd16(p) << 32) | rd32(p + 2); }
static inline uint64_t rd64(const uint8_t *p) { return ((uint64_t)rd32(p) << 32) | rd32(p + 4); }

static inline void wr16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static inline void wr32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v;
}
static inline void wr48(uint8_t *p, uint64_t v) { wr16(p, (uint16_t)(v >> 32)); wr32(p + 2, (uint32_t)v); }
static inline void wr64(uint8_t *p, uint64_t v) { wr32(p, (uint32_t)(v >> 32)); wr32(p + 4, (uint32_t)v); }

// Kept for the files carried over from esp32p4-aoip-rx.
#define dw_rd16 rd16
#define dw_rd32 rd32
#define dw_wr16 wr16
#define dw_wr32 wr32

static inline uint32_t avb_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static inline bool id_is_zero(const uint8_t *p, int n)
{
    uint8_t v = 0;
    for (int i = 0; i < n; i++) v |= p[i];
    return v == 0;
}

// EUI-48 -> EUI-64 by inserting FF:FE. Used for BOTH the gPTP clockIdentity
// and the AVDECC entity_id, as the FPGA does (matches MOTU's format).
static inline void eui64_from_mac(uint8_t out[8], const uint8_t mac[6])
{
    out[0] = mac[0]; out[1] = mac[1]; out[2] = mac[2];
    out[3] = 0xFF;   out[4] = 0xFE;
    out[5] = mac[3]; out[6] = mac[4]; out[7] = mac[5];
}

#define ETHERTYPE_VLAN   0x8100
#define ETHERTYPE_PTP    0x88F7
#define ETHERTYPE_AVTP   0x22F0
#define ETHERTYPE_MSRP   0x22EA
#define ETHERTYPE_MVRP   0x88F5

#define AVTP_SUBTYPE_AAF 0x02
#define AVTP_SUBTYPE_CRF 0x04
// Control PDUs: cd bit SET, so 0xFA/0xFB/0xFC on the wire, not 0x7A/B/C.
// Hive drops cd=0 control frames as malformed (FPGA feedback_avdecc_cd_bit).
#define AVTP_SUBTYPE_ADP  0xFA
#define AVTP_SUBTYPE_AECP 0xFB
#define AVTP_SUBTYPE_ACMP 0xFC

// 01:80:C2:00:00:0E -- gPTP and MSRP (nearest-bridge group).
static const uint8_t MAC_NEAREST_BRIDGE[6] = { 0x01, 0x80, 0xC2, 0x00, 0x00, 0x0E };
// 01:80:C2:00:00:21 -- MVRP.
static const uint8_t MAC_MVRP[6]           = { 0x01, 0x80, 0xC2, 0x00, 0x00, 0x21 };
// 91:E0:F0:01:00:00 -- AVDECC ADP/ACMP.
static const uint8_t MAC_AVDECC[6]         = { 0x91, 0xE0, 0xF0, 0x01, 0x00, 0x00 };

#endif // AVB_UTIL_H
