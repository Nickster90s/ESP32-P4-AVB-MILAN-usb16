// IEEE 802.1Qat SRP for a talker + listener end station: MSRP Domain,
// Listener and Talker Advertise declarations, MVRP membership of the SR class
// VLAN, a registrar table of the TalkerAdvertise attributes the bridge
// propagates to us, and the Listener registrations it propagates for OUR
// streams (which is what tells a talker to start sending).
//
// From the AVB DAC8 (../esp32p4-avb-rx), which took it from the FPGA
// (firmware/srp.c), keeping every interop fix they paid for:
//   - AttributeListLength INCLUDES the inner EndMark.
//   - NEW for the first two declarations after attach, then JoinIn.
//   - Listener declares READY at enable time, not AskingFailed: Milan talkers
//     (Auvitran, MOTU) hold the stream back from an AskingFailed listener.
//   - MVRP carries no AttributeListLength (unlike MSRP).
//   - The Domain we declare follows the bridge's (priority remaps otherwise
//     end in failure 0x13, SR class priority mismatch); so do the talker's
//     VLAN and priority.
//   - A received LeaveAll triggers an immediate re-declaration.
// New here: talker declarations, and Listener attributes decoded per value
// (a bridge packs consecutive stream IDs -- ours are -- into one vector).

#ifndef SRP_H
#define SRP_H

#include <stdint.h>
#include <stdbool.h>

#define SRP_MAX_LISTENERS       3       // our stream inputs
#define SRP_MAX_TALKERS         3       // our stream outputs
#define SRP_MAX_REMOTE_TALKERS  12

// Listener declaration types (the 4-packed event).
#define MSRP_LISTENER_NONE      0       // (ignore / not registered)
#define MSRP_LISTENER_ASKFAILED 1
#define MSRP_LISTENER_READY     2
#define MSRP_LISTENER_READYFAIL 3

typedef struct {
    bool     valid;
    uint8_t  stream_id[8];
    uint8_t  dest_mac[6];
    uint16_t vlan_id;
    uint16_t max_frame_size;
    uint16_t max_interval_frames;
    uint8_t  priority_and_rank;
    uint32_t accumulated_latency_ns;
    bool     failed;                // last seen as TalkerFailed
    uint8_t  failure_code;
    uint8_t  failure_bridge[8];
    uint32_t last_seen_ms;
} srp_talker_t;

typedef struct {
    bool     domain_received;
    uint8_t  sr_class, sr_prio;
    uint16_t sr_vid;
    uint32_t tx_pdus, rx_pdus, rx_leaveall;
    uint32_t rx_talker_adv, rx_talker_failed, rx_listener, rx_domain;
    uint32_t rx_listener_ours;      // Listener values for one of our talker streams
} srp_stats_t;

// Called (on the AVB control task) for every TalkerAdvertise heard.
typedef void (*srp_talker_cb_t)(const uint8_t *stream_id, const uint8_t *dest_mac);
// Called when the Listener registration for our talker slot changes.
typedef void (*srp_listener_cb_t)(int slot, uint8_t decl);

void srp_init(const uint8_t mac[6], srp_talker_cb_t on_talker, srp_listener_cb_t on_listener);

// Listener: declare (stream_id non-NULL) or withdraw (NULL) slot `slot`.
void srp_listener_set(int slot, const uint8_t *stream_id);

// Talker: declare (stream_id non-NULL) or withdraw (NULL) slot `slot`. The
// VLAN and priority follow the bridge's domain (default VID 2, PCP 3).
void srp_talker_set(int slot, const uint8_t *stream_id, const uint8_t *dest_mac,
                    uint16_t max_frame_size);
bool srp_talker_declared(int slot);
// The registered Listener declaration for talker slot `slot` (MSRP_LISTENER_*).
uint8_t srp_talker_listener(int slot);

void srp_rx(const uint8_t *frame, uint32_t len);   // MSRP or MVRP, whole frame
void srp_poll(void);

// Copy of the registrar entry for `stream_id`; false if not heard / aged out.
bool srp_find_talker(const uint8_t *stream_id, srp_talker_t *out);
// True once a TalkerAdvertise matching listener `slot` has been seen.
bool srp_listener_talker_seen(int slot);

// SR class A as the bridge maps it: VLAN and priority for our streams.
uint16_t srp_class_a_vid(void);
uint8_t  srp_class_a_prio(void);

void srp_get_stats(srp_stats_t *out);

#endif // SRP_H
