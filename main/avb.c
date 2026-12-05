#include "avb.h"
#include "usbnic.h"
#include "app_config.h"
#include "avb_util.h"
#include "eth_ts.h"
#include "gptp.h"
#include "srp.h"
#include "maap.h"
#include "avdecc.h"
#include "avtp_rx.h"
#include "avtp_tx.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "avb";

#define AVTP_SUBTYPE_MAAP 0xFE

// Whole control frames, VLAN tag removed. MSRP PDUs from a bridge with many
// streams can approach a full frame, so the item is sized for one (the queue
// lands in PSRAM: control plane only).
typedef struct {
    uint16_t len;
    uint8_t  frame[1518];
} ctl_item_t;

static QueueHandle_t  s_ctl_q;
static avb_rx_stats_t s_rx;
static uint8_t        s_dmac[AVDECC_N_INPUTS][6];
static bool           s_dmac_set[AVDECC_N_INPUTS];

// ---------------------------------------------------------------------------
// L2 dispatcher -- EMAC receive task, every non-IP frame the peek did not take
// ---------------------------------------------------------------------------

static void to_control(const uint8_t *frame, uint32_t hdr, uint32_t len, uint16_t et)
{
    static ctl_item_t it;          // receive task only: one at a time
    uint32_t body = len - hdr;
    if (body + 14 > sizeof(it.frame)) body = sizeof(it.frame) - 14;
    memcpy(it.frame, frame, 12);                 // dst + src
    wr16(it.frame + 12, et);
    memcpy(it.frame + 14, frame + hdr, body);
    it.len = (uint16_t)(14 + body);
    if (xQueueSend(s_ctl_q, &it, 0) != pdTRUE) s_rx.control_dropped++;
}

void avb_inject_control(const uint8_t *frame, uint32_t len)
{
    static ctl_item_t it;          // usbnic task only
    if (!s_ctl_q || len < 15 || len > sizeof(it.frame)) return;
    memcpy(it.frame, frame, len);
    it.len = (uint16_t)len;
    if (xQueueSend(s_ctl_q, &it, 0) != pdTRUE) s_rx.control_dropped++;
}

static bool l2_dispatch(const uint8_t *f, uint32_t len, const eth_ts_time_t *ts)
{
    if (len < 14) return false;
    uint32_t hdr = 14;
    uint16_t et = rd16(f + 12);
    if (et == ETHERTYPE_VLAN) {
        if (len < 18) return false;
        et = rd16(f + 16);
        hdr = 18;
        s_rx.vlan_tagged++;
    }

    switch (et) {
    case ETHERTYPE_PTP:
        s_rx.ptp++;
        if (hdr == 14) gptp_rx(f, len, ts);
        return true;

    case ETHERTYPE_AVTP: {
        if (len < hdr + 4) return true;
        const uint8_t *pdu = f + hdr;
        switch (pdu[0]) {
        case AVTP_SUBTYPE_AAF:
            // Normally taken by the zero-copy peek; this is a frame the
            // driver delivered the slow way. The buffer is word aligned.
            s_rx.aaf_copied++;
            avtp_rx_aaf_peek((const volatile uint32_t *)f, len, hdr);
            break;
        case AVTP_SUBTYPE_CRF:
            s_rx.crf++;
            avtp_rx_crf(pdu, len - hdr, ts);
            break;
        case AVTP_SUBTYPE_ADP:
        case AVTP_SUBTYPE_AECP:
        case AVTP_SUBTYPE_ACMP:
            s_rx.control++;
            // The controller on the USB network adapter: its copy, and an
            // answer addressed to it is not ours to read.
            if (hdr == 14) usbnic_from_wire(f, len);
            if (!usbnic_is_host(f)) to_control(f, hdr, len, et);
            break;
        case AVTP_SUBTYPE_MAAP:
            s_rx.maap++;
            to_control(f, hdr, len, et);
            break;
        default:
            s_rx.other_avtp++;
            break;
        }
        return true;
    }

    case ETHERTYPE_MSRP:
    case ETHERTYPE_MVRP:
        s_rx.msrp++;
        to_control(f, hdr, len, et);
        return true;

    default:
        return false;                           // to lwIP
    }
}

// ---------------------------------------------------------------------------
// Binding: AVDECC decided which stream an input plays
// ---------------------------------------------------------------------------

static bool dmac_used_by_other(int input, const uint8_t *dmac)
{
    for (int i = 0; i < AVDECC_N_INPUTS; i++)
        if (i != input && s_dmac_set[i] && memcmp(s_dmac[i], dmac, 6) == 0) return true;
    return false;
}

static void on_bind(int input, const uint8_t *sid, const uint8_t *dmac)
{
    avtp_rx_bind(input, sid);
    srp_listener_set(input, sid);
    // The stream's multicast address into the EMAC's perfect filter. The
    // bridge forwards it to us only once our Listener declaration lands.
    if (!dmac_used_by_other(input, dmac)) eth_ts_mac_filter_add(dmac);
    memcpy(s_dmac[input], dmac, 6);
    s_dmac_set[input] = true;
}

static void on_unbind(int input, const uint8_t *sid, const uint8_t *dmac)
{
    (void)sid; (void)dmac;
    avtp_rx_unbind(input);
    srp_listener_set(input, NULL);
    if (s_dmac_set[input]) {
        if (!dmac_used_by_other(input, s_dmac[input])) eth_ts_mac_filter_del(s_dmac[input]);
        s_dmac_set[input] = false;
    }
}

static void on_talker_advertise(const uint8_t *sid, const uint8_t *dmac) { avdecc_talker_advertised(sid, dmac); }
static void on_listener(int slot, uint8_t decl) { avdecc_listener_changed(slot, decl); }
static void on_maap(bool valid) { avdecc_maap_changed(valid); }

// ---------------------------------------------------------------------------
// AVB control task -- core 1
// ---------------------------------------------------------------------------

static void handle(const ctl_item_t *it)
{
    const uint16_t et = rd16(it->frame + 12);
    if (et == ETHERTYPE_AVTP) {
        if (it->frame[14] == AVTP_SUBTYPE_MAAP) maap_rx(it->frame, it->len);
        else avdecc_rx(it->frame, it->len);
    } else {
        srp_rx(it->frame, it->len);
    }
}

static void avb_task(void *arg)
{
    (void)arg;
    static ctl_item_t it;
    for (;;) {
        if (xQueueReceive(s_ctl_q, &it, pdMS_TO_TICKS(10)) == pdTRUE) {
            handle(&it);
            // Drain what else is queued before the timers run.
            while (xQueueReceive(s_ctl_q, &it, 0) == pdTRUE) handle(&it);
        }
        srp_poll();
        maap_poll();
        avdecc_poll();
    }
}

esp_err_t avb_start(void)
{
    const uint8_t *mac = eth_ts_mac();
    avtp_rx_init();
    srp_init(mac, on_talker_advertise, on_listener);
    ESP_ERROR_CHECK(avdecc_init(mac, on_bind, on_unbind));
    maap_init(mac, AVTP_TX_N, on_maap);

    // 3 of the EMAC's 8 address filters. MAAP's address and every received
    // stream's are in the 91:e0:f0:00:xx:xx group entry (main.c).
    eth_ts_mac_filter_add(MAC_NEAREST_BRIDGE);   // gPTP, MSRP
    eth_ts_mac_filter_add(MAC_MVRP);
    eth_ts_mac_filter_add(MAC_AVDECC);

    s_ctl_q = xQueueCreate(16, sizeof(ctl_item_t));
    if (!s_ctl_q) return ESP_ERR_NO_MEM;
    eth_ts_register_l2_cb(l2_dispatch);
    eth_ts_register_aaf_cb(avtp_rx_aaf_peek);

    BaseType_t ok = xTaskCreatePinnedToCore(avb_task, "avb", 6144, NULL,
                                            AP_PRIO_AVB, NULL, AP_CORE_CONTROL);
    ESP_LOGI(TAG, "AVB control task up");
    return ok == pdPASS ? ESP_OK : ESP_FAIL;
}

void avb_get_rx_stats(avb_rx_stats_t *out) { *out = s_rx; }
