// Ethernet bring-up plus the IEEE-1588 timestamp shim.
//
// EVERY ESP-IDF call whose exact spelling is version- or target-dependent lives
// in eth_ts.c and nowhere else.
//
// AVB is layer 2 end to end: gPTP (0x88F7), AVTP audio/clock and AVDECC
// (0x22F0), MSRP (0x22EA) and MVRP (0x88F5) are raw Ethernet frames that lwIP
// never sees. AAF audio is decoded from the DMA buffer without a copy (the
// AAF callback); every other non-IP frame goes to one L2 callback WITH its
// hardware receive timestamp. Raw frames go out directly, optionally
// returning the hardware transmit timestamp. IP and ARP still go to lwIP.

#ifndef ETH_TS_H
#define ETH_TS_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "esp_netif.h"

typedef struct {
    uint32_t seconds;
    uint32_t nanoseconds;
} eth_ts_time_t;

static inline int64_t eth_ts_to_ns(const eth_ts_time_t *t)
{
    return (int64_t)t->seconds * 1000000000LL + t->nanoseconds;
}

// Every non-IP frame, on the EMAC receive task, before lwIP. `ts` is NULL when
// the descriptor carried no stamp. Return true to consume the frame.
typedef bool (*eth_ts_l2_cb_t)(const uint8_t *frame, uint32_t len, const eth_ts_time_t *ts);
void eth_ts_register_l2_cb(eth_ts_l2_cb_t cb);

// AAF frames, seen in the driver's DMA buffer through the NON-CACHED alias
// (every load is a bus access: read each word once). `w` is the frame as
// words, `h` the offset of the AVTP header (14, or 18 when VLAN tagged).
// Runs on the EMAC receive task; must not block.
typedef void (*eth_ts_aaf_cb_t)(const volatile uint32_t *w, uint32_t len, uint32_t h);
void eth_ts_register_aaf_cb(eth_ts_aaf_cb_t cb);

esp_err_t eth_ts_init(void);
esp_err_t eth_ts_start(void);

// Receive watchdog counters (see eth_ts.c).
uint32_t eth_ts_rx_kicks(void);
uint32_t eth_ts_rx_frames(void);
uint32_t eth_ts_rx_restarts(void);
void eth_ts_force_restart(void);
uint32_t eth_ts_fifo_hang_reboots(void);   // RX FIFO hang -> reboot, across reboots
uint32_t eth_ts_phy_resets(void);
// RX DMA state now, and cumulative missed / FIFO-overflow frame counts.
void eth_ts_mac_dump(void);
void eth_ts_rx_diag(uint32_t *dma_state_now, uint32_t *missed, uint32_t *fifo_ovf);
bool      eth_ts_link_up(void);
uint32_t  eth_ts_link_changes(void);
// Every software restart goes through this, never esp_restart(): see eth_ts.c.
void      eth_ts_reboot(void);
esp_err_t eth_ts_mac_group_add(const uint8_t mac[6], uint8_t mask);   // mask bit n: byte n not compared
void     *eth_ts_tx_holder(void);
// USB network adapter (usbnic.c): a tap on ARP/IPv4 received (true = consumed,
// not for lwIP), and frames into lwIP as if received.
void      eth_ts_register_ip_tap(bool (*tap)(const uint8_t *f, uint32_t len));
bool      eth_ts_stack_inject(const uint8_t *f, uint32_t len);   // TaskHandle_t holding the driver's transmit mutex, or NULL
const uint8_t *eth_ts_mac(void);
void eth_ts_link_info(int *mbit, bool *full_duplex);
esp_err_t eth_ts_raw_tx(const void *frame, uint32_t len);   // a complete Ethernet frame
esp_netif_t   *eth_ts_netif(void);


// --- PTP hardware clock ----------------------------------------------------

esp_err_t eth_ts_get_time(eth_ts_time_t *t);
esp_err_t eth_ts_set_time(const eth_ts_time_t *t);

// Coarse step and fine rate. The servo in ptp_servo.c drives these.
esp_err_t eth_ts_step_time(int64_t delta_ns);
esp_err_t eth_ts_set_rate_ppb(int32_t ppb);
int32_t   eth_ts_get_rate_ppb(void);

int64_t   eth_ts_now_ns(void);                // 0 on failure

// Where the MAC stamps is not where the wire is: the IP101 sits between.
// These move every stamp to the wire (rx earlier, tx later). The bridge
// declares us not asCapable -- and stops sending Sync -- if our link delay
// measures above 800 ns, so uncorrected PHY latency matters here.
void eth_ts_set_latency_ns(int32_t rx_ns, int32_t tx_ns);
void eth_ts_get_latency_ns(int32_t *rx_ns, int32_t *tx_ns);

// --- Raw transmit ----------------------------------------------------------

// One complete Ethernet frame (no FCS). With `tx_ts` the call waits for and
// returns the hardware TX stamp (ESP_ERR_TIMEOUT if the MAC produced none).
esp_err_t eth_ts_send_raw(const uint8_t *frame, uint32_t len, eth_ts_time_t *tx_ts);

// --- Receive filtering -----------------------------------------------------

// The EMAC's perfect destination-address filters. Removing is by value.
esp_err_t eth_ts_mac_filter_add(const uint8_t mac[6]);
esp_err_t eth_ts_mac_filter_del(const uint8_t mac[6]);
esp_err_t eth_ts_mcast_allow(uint32_t group_ip);

// Non-audio frames go to lwIP through a low-priority task (see eth_ts.c).
uint32_t eth_ts_net_in_dropped(void);
uint32_t eth_ts_net_in_take_max_us(void);

// A batch of raw frames under one take of the transmit mutex: begin() (ESP_OK
// = mutex held), any number of _locked(), end().
esp_err_t eth_ts_raw_tx_begin(void);
esp_err_t eth_ts_raw_tx_locked(const void *frame, uint32_t len);
void      eth_ts_raw_tx_end(void);

#endif // ETH_TS_H
