// 802.1AS slave. See gptp.h for what it owes the bridge and why.

#include "gptp.h"
#include "ptp_servo.h"
#include "avb_util.h"
#include "app_config.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "gptp";

gptp_state_t g_gptp;

// --- PTP message layout ------------------------------------------------------

#define MSG_SYNC            0x0
#define MSG_PDELAY_REQ      0x2
#define MSG_PDELAY_RESP     0x3
#define MSG_FOLLOW_UP       0x8
#define MSG_PDELAY_RESP_FUP 0xA
#define MSG_ANNOUNCE        0xB

#define HDR_LEN             34
#define OFF_TYPE            0
#define OFF_LENGTH          2
#define OFF_DOMAIN          4
#define OFF_FLAGS           6
#define OFF_CORRECTION      8
#define OFF_SRC_PORT        20
#define OFF_SEQ             30
#define OFF_CONTROL         32
#define OFF_LOG_INTERVAL    33

#define FLAG_TWO_STEP       0x0200
#define FLAG_PTP_TIMESCALE  0x0008

#define GPTP_DOMAIN         0

// --- Timing ------------------------------------------------------------------

#define PDELAY_MS           1000    // logPdelayReqInterval 0
#define PDELAY_FAST_MS      250     // until the link delay is measured
#define PDELAY_MIN_SAMPLES  4
#define PDELAY_RESP_WAIT_MS 900     // a request without both replies by now is lost
#define PDELAY_LOST_MAX     3       // 802.1AS allowedLostResponses
// 802.1AS neighborPropDelayThresh default. Our own asCapable judgement uses
// the same number the bridge will apply to us.
#define PDELAY_THRESH_NS    800
// Above this a sample is a bridge queueing hiccup or a stale pairing.
#define PDELAY_REJECT_NS    20000
#define SYNC_TIMEOUT_MS     1000    // 8 Syncs at the 125 ms gPTP default
#define ANNOUNCE_TIMEOUT_MS 4000
#define SMALL_STEP_NS       100000  // below this a step does not re-anchor the audio

// --- Queue item: one received PTP message and its stamp ------------------------

typedef struct {
    uint8_t       msg[128];
    uint16_t      len;
    uint8_t       src_mac[6];
    bool          ts_valid;
    eth_ts_time_t ts;
} rx_item_t;

static QueueHandle_t s_q;
static ptp_servo_t   s_servo;
static uint8_t       s_our_mac[6];

// Sync / Follow_Up
static bool     s_awaiting_fup;
static uint16_t s_sync_seq;
static int64_t  s_t2;
static bool     s_snapped;
static uint32_t s_last_sync_ms, s_last_announce_ms;

// Pdelay requester
static uint16_t s_pd_seq;
static int64_t  s_pd_t1, s_pd_t2, s_pd_t4;
static bool     s_pd_have_t1, s_pd_have_resp;
static uint32_t s_pd_sent_ms;
static uint32_t s_pd_lost;
static uint32_t s_pd_samples;
static int64_t  s_pd_prev_t3, s_pd_prev_t4;
static bool     s_pd_have_prev;

static inline int64_t ptp_ts_ns(const uint8_t *p)      // 48-bit s + 32-bit ns
{
    return (int64_t)rd48(p) * 1000000000LL + rd32(p + 6);
}

static void put_ptp_ts(uint8_t *p, const eth_ts_time_t *t)
{
    wr48(p, t->seconds);
    wr32(p + 6, t->nanoseconds);
}

// ---------------------------------------------------------------------------
// TX
// ---------------------------------------------------------------------------

static uint8_t *build(uint8_t *f, uint8_t type, uint16_t body_len, uint16_t seq,
                      int8_t log_interval, uint8_t control)
{
    memcpy(f, MAC_NEAREST_BRIDGE, 6);
    memcpy(f + 6, s_our_mac, 6);
    wr16(f + 12, ETHERTYPE_PTP);

    uint8_t *p = f + 14;
    memset(p, 0, HDR_LEN + body_len);
    p[OFF_TYPE] = 0x10 | type;                   // transportSpecific = 1 (gPTP)
    p[1] = 0x02;                                 // versionPTP 2
    wr16(p + OFF_LENGTH, HDR_LEN + body_len);
    p[OFF_DOMAIN] = GPTP_DOMAIN;
    uint16_t flags = FLAG_PTP_TIMESCALE;
    if (type == MSG_PDELAY_RESP) flags |= FLAG_TWO_STEP;
    wr16(p + OFF_FLAGS, flags);
    memcpy(p + OFF_SRC_PORT, g_gptp.clock_id, 8);
    wr16(p + OFF_SRC_PORT + 8, 1);               // port number 1
    wr16(p + OFF_SEQ, seq);
    p[OFF_CONTROL] = control;
    p[OFF_LOG_INTERVAL] = (uint8_t)log_interval;
    return p + HDR_LEN;
}

static void send_pdelay_req(void)
{
    uint8_t f[14 + HDR_LEN + 20];
    build(f, MSG_PDELAY_REQ, 20, s_pd_seq, 0, 0x05);

    eth_ts_time_t tx;
    s_pd_have_t1 = false;
    s_pd_have_resp = false;
    s_pd_sent_ms = avb_ms();
    if (eth_ts_send_raw(f, sizeof(f), &tx) == ESP_OK) {
        s_pd_t1 = eth_ts_to_ns(&tx);
        s_pd_have_t1 = true;
        g_gptp.tx_pdelay_req++;
    } else {
        g_gptp.tx_failed++;
    }
}

// Answer the bridge's Pdelay_Req: Resp carrying our receive stamp t2, then
// Resp_Follow_Up carrying the hardware transmit stamp t3 of that Resp.
static void answer_pdelay_req(const rx_item_t *it)
{
    if (!it->ts_valid) { g_gptp.no_hw_ts++; return; }
    const uint8_t *req = it->msg;
    uint16_t seq = rd16(req + OFF_SEQ);

    uint8_t f[14 + HDR_LEN + 20];
    uint8_t *b = build(f, MSG_PDELAY_RESP, 20, seq, 0x7F, 0x05);
    put_ptp_ts(b, &it->ts);                          // requestReceiptTimestamp
    memcpy(b + 10, req + OFF_SRC_PORT, 10);          // requestingPortIdentity

    eth_ts_time_t t3;
    if (eth_ts_send_raw(f, sizeof(f), &t3) != ESP_OK) { g_gptp.tx_failed++; return; }

    b = build(f, MSG_PDELAY_RESP_FUP, 20, seq, 0x7F, 0x05);
    put_ptp_ts(b, &t3);                              // responseOriginTimestamp
    memcpy(b + 10, req + OFF_SRC_PORT, 10);
    if (eth_ts_send_raw(f, sizeof(f), NULL) != ESP_OK) { g_gptp.tx_failed++; return; }
    g_gptp.tx_pdelay_resp++;
}

// ---------------------------------------------------------------------------
// Servo
// ---------------------------------------------------------------------------

// Every step invalidates stamps taken before it: an in-flight Pdelay pairs a
// pre-step t1 with a post-step t4, and the rate-ratio pair straddles it.
static void on_step(int64_t step_ns)
{
    s_pd_have_t1 = false;
    s_pd_have_resp = false;
    s_pd_have_prev = false;
    if (step_ns > SMALL_STEP_NS || step_ns < -SMALL_STEP_NS) {
        g_gptp.step_count++;                         // media clock re-anchors on this
        ESP_LOGW(TAG, "step %lld ns (#%u)", (long long)step_ns, (unsigned)g_gptp.step_count);
    } else {
        // Under 100 us is < 5 samples: the audio absorbs it as phase error.
        g_gptp.phase_shifts++;
        ESP_LOGI(TAG, "phase shift %lld ns, lock kept (#%u)",
                 (long long)step_ns, (unsigned)g_gptp.phase_shifts);
    }
}

static void apply_servo(int64_t offset_ns)
{
    int64_t step_ns = 0;
    int32_t ppb = ptp_servo_update(&s_servo, offset_ns, s_t2, &step_ns);
    if (step_ns) {
        eth_ts_step_time(step_ns);
        on_step(step_ns);
    }
    g_gptp.out_ppb = ppb;
    eth_ts_set_rate_ppb(ppb);

    static bool was_est, was_locked;
    if (s_servo.est_done && !was_est)
        ESP_LOGI(TAG, "freq estimate: %d ppb", (int)s_servo.rate_ppb);
    if (s_servo.locked && !was_locked)
        ESP_LOGI(TAG, "LOCKED  offset %lld ns  rate %d ppb  path %lld ns",
                 (long long)offset_ns, (int)s_servo.rate_ppb,
                 (long long)g_gptp.mean_path_delay_ns);
    if (!s_servo.locked && was_locked) ESP_LOGW(TAG, "lock lost");
    was_est = s_servo.est_done; was_locked = s_servo.locked;

    g_gptp.locked        = s_servo.locked;
    g_gptp.offset_ns     = s_servo.offset_ns;
    g_gptp.filtered_ns   = s_servo.filtered_ns;
    g_gptp.rate_ppb      = s_servo.rate_ppb;
    g_gptp.servo_updates = s_servo.updates;

}

// ACQUISITION ORDER, as on the AoIP receiver, each stage as early as it can:
//  1. Step on the first Sync/Follow_Up pair.
//  2. Frequency estimate on the offset WITHOUT the path delay: the delay is a
//     constant and drops out of the slope, and a delay arriving mid-window
//     would otherwise read as a rate error.
//  3. Once the link delay is measured, snap the phase with one small step.
//  4. Servo.
// Unlike PTPv1's Delay_Req, Pdelay does not depend on our offset (only on our
// rate), so the link delay is valid from its first samples.
static void on_sync_pair(int64_t t1_ns)
{
    int64_t raw = s_t2 - t1_ns;
    bool path_known = s_pd_samples >= PDELAY_MIN_SAMPLES;

    if (!s_servo.est_done) {
        s_snapped = false;
        apply_servo(raw);
        return;
    }
    int64_t offset = raw - g_gptp.mean_path_delay_ns;
    if (!path_known) {
        g_gptp.offset_ns = offset;       // coast on the estimate
        return;
    }
    if (!s_snapped) {
        s_snapped = true;
        if (offset > 5000 || offset < -5000) {
            eth_ts_step_time(-offset);
            s_servo.median_count = 0;
            s_servo.median_pos = 0;
            on_step(-offset);
            ESP_LOGI(TAG, "phase snap %lld ns", (long long)-offset);
            return;
        }
    }
    apply_servo(offset);
}

// ---------------------------------------------------------------------------
// RX handlers
// ---------------------------------------------------------------------------

static void handle_sync(const rx_item_t *it)
{
    const uint8_t *m = it->msg;
    g_gptp.rx_sync++;
    if (g_gptp.rx_sync == 1) ESP_LOGI(TAG, "first Sync");

    if (s_awaiting_fup) g_gptp.lost_followup++;

    memcpy(g_gptp.master_port_id, m + OFF_SRC_PORT, 10);
    g_gptp.log_sync_interval = (int8_t)m[OFF_LOG_INTERVAL];
    g_gptp.have_master = true;
    s_last_sync_ms = avb_ms();

    if (!it->ts_valid) { g_gptp.no_hw_ts++; s_awaiting_fup = false; return; }
    s_t2 = eth_ts_to_ns(&it->ts);
    s_sync_seq = rd16(m + OFF_SEQ);

    if (rd16(m + OFF_FLAGS) & FLAG_TWO_STEP) {
        s_awaiting_fup = true;
    } else if (it->len >= HDR_LEN + 10) {
        // One-step: origin in the Sync itself. Not what gPTP bridges send,
        // but costs nothing to accept.
        s_awaiting_fup = false;
        int64_t corr = (int64_t)rd64(m + OFF_CORRECTION) >> 16;
        on_sync_pair(ptp_ts_ns(m + HDR_LEN) + corr);
    }
}

static void handle_followup(const rx_item_t *it)
{
    const uint8_t *m = it->msg;
    g_gptp.rx_followup++;
    if (it->len < HDR_LEN + 10) return;
    if (!s_awaiting_fup || rd16(m + OFF_SEQ) != s_sync_seq) {
        g_gptp.orphan_followup++;
        return;
    }
    s_awaiting_fup = false;
    // correctionField is scaled ns (2^-16). Follow_Up's alone -- see gptp.h.
    int64_t corr = (int64_t)rd64(m + OFF_CORRECTION) >> 16;
    on_sync_pair(ptp_ts_ns(m + HDR_LEN) + corr);
}

static void handle_pdelay_resp(const rx_item_t *it)
{
    const uint8_t *m = it->msg;
    g_gptp.rx_pdelay_resp++;
    if (it->len < HDR_LEN + 20) return;
    if (rd16(m + OFF_SEQ) != s_pd_seq || !s_pd_have_t1) return;
    if (memcmp(m + HDR_LEN + 10, g_gptp.clock_id, 8) != 0) return;   // not ours
    if (!it->ts_valid) { g_gptp.no_hw_ts++; return; }

    s_pd_t2 = ptp_ts_ns(m + HDR_LEN);               // requestReceiptTimestamp
    s_pd_t4 = eth_ts_to_ns(&it->ts);
    s_pd_have_resp = true;
}

static void handle_pdelay_resp_fup(const rx_item_t *it)
{
    const uint8_t *m = it->msg;
    g_gptp.rx_pdelay_resp_fup++;
    if (it->len < HDR_LEN + 20) return;
    if (rd16(m + OFF_SEQ) != s_pd_seq || !s_pd_have_resp) return;
    if (memcmp(m + HDR_LEN + 10, g_gptp.clock_id, 8) != 0) return;

    int64_t t3 = ptp_ts_ns(m + HDR_LEN);            // responseOriginTimestamp
    s_pd_have_resp = false;
    s_pd_have_t1 = false;
    s_pd_lost = 0;
    s_pd_seq++;

    // neighborRateRatio from consecutive exchanges (802.1AS 11.2.19),
    // smoothed 7/8 as on the FPGA.
    if (s_pd_have_prev) {
        int64_t dt3 = t3 - s_pd_prev_t3, dt4 = s_pd_t4 - s_pd_prev_t4;
        if (dt4 > 100000000LL) {
            int64_t inst = (dt3 - dt4) * 1000000000LL / dt4;
            if (inst > -200000 && inst < 200000)
                g_gptp.nrr_ppb = (int32_t)((g_gptp.nrr_ppb * 7LL + inst) / 8);
        }
    }
    s_pd_prev_t3 = t3; s_pd_prev_t4 = s_pd_t4; s_pd_have_prev = true;

    // meanLinkDelay = ((t4 - t1) * nrr - (t3 - t2)) / 2
    int64_t rt = s_pd_t4 - s_pd_t1;
    rt += rt * g_gptp.nrr_ppb / 1000000000LL;
    int64_t d = (rt - (t3 - s_pd_t2)) / 2;

    if (d < -1000 || d > PDELAY_REJECT_NS) {
        g_gptp.pdelay_rejected++;
        return;
    }
    if (d < 0) d = 0;
    if (s_pd_samples == 0) g_gptp.mean_path_delay_ns = d;
    else g_gptp.mean_path_delay_ns = (g_gptp.mean_path_delay_ns * 7 + d) / 8;
    s_pd_samples++;
    if (s_pd_samples == PDELAY_MIN_SAMPLES)
        ESP_LOGI(TAG, "link delay %lld ns (nrr %d ppb)%s",
                 (long long)g_gptp.mean_path_delay_ns, (int)g_gptp.nrr_ppb,
                 g_gptp.mean_path_delay_ns > PDELAY_THRESH_NS
                   ? " -- OVER 800 ns: the bridge may not treat us as asCapable; "
                     "check eth_ts timestamp latency" : "");
    g_gptp.as_capable = g_gptp.mean_path_delay_ns <= PDELAY_THRESH_NS;
}

static void handle_announce(const rx_item_t *it)
{
    const uint8_t *m = it->msg;
    g_gptp.rx_announce++;
    if (it->len < HDR_LEN + 30) return;
    const uint8_t *b = m + HDR_LEN;
    s_last_announce_ms = avb_ms();

    if (!g_gptp.gm_valid || memcmp(g_gptp.gm_id, b + 19, 8) != 0) {
        if (g_gptp.gm_valid) g_gptp.gm_changes++;
        ESP_LOGI(TAG, "grandmaster %02x%02x%02x%02x%02x%02x%02x%02x  prio %u/%u  class %u",
                 b[19], b[20], b[21], b[22], b[23], b[24], b[25], b[26],
                 b[13], b[18], b[14]);
    }
    g_gptp.gm_priority1 = b[13];
    g_gptp.gm_class     = b[14];
    g_gptp.gm_accuracy  = b[15];
    g_gptp.gm_variance  = rd16(b + 16);
    g_gptp.gm_priority2 = b[18];
    memcpy(g_gptp.gm_id, b + 19, 8);
    g_gptp.gm_steps_removed = rd16(b + 27);
    g_gptp.gm_valid = true;

    // Path trace TLV right after the 30-byte body: type 0x0008, length, ids.
    g_gptp.path_n = 0;
    const uint8_t *tlv = b + 30, *end = m + it->len;
    if (tlv + 4 <= end && rd16(tlv) == 0x0008) {
        uint16_t n = rd16(tlv + 2) / 8;
        for (uint16_t i = 0; i < n && i < 4 && tlv + 4 + 8 * (i + 1) <= end; i++) {
            memcpy(g_gptp.path[i], tlv + 4 + 8 * i, 8);
            g_gptp.path_n++;
        }
    }
}

// ---------------------------------------------------------------------------

void gptp_rx(const uint8_t *frame, uint32_t len, const eth_ts_time_t *ts)
{
    // Runs on the EMAC receive task. Copy and get out.
    if (!s_q || len < 14 + HDR_LEN) return;
    rx_item_t it;
    uint32_t n = len - 14;
    if (n > sizeof(it.msg)) n = sizeof(it.msg);
    memcpy(it.msg, frame + 14, n);
    it.len = (uint16_t)n;
    memcpy(it.src_mac, frame + 6, 6);
    it.ts_valid = ts != NULL;
    if (ts) it.ts = *ts;
    if (xQueueSend(s_q, &it, 0) != pdTRUE) g_gptp.rx_dropped++;
}

static void gptp_task(void *arg)
{
    (void)arg;
    rx_item_t it;
    uint32_t next_pd_ms = avb_ms() + 200;

    for (;;) {
        if (xQueueReceive(s_q, &it, pdMS_TO_TICKS(20)) == pdTRUE) {
            const uint8_t *m = it.msg;
            if ((m[OFF_TYPE] >> 4) != 1) {
                g_gptp.rx_not_gptp++;             // plain 1588, not ours
            } else if (m[OFF_DOMAIN] != GPTP_DOMAIN) {
                g_gptp.rx_wrong_domain++;
            } else if (memcmp(m + OFF_SRC_PORT, g_gptp.clock_id, 8) != 0) {
                switch (m[OFF_TYPE] & 0x0F) {
                case MSG_SYNC:            handle_sync(&it);            break;
                case MSG_FOLLOW_UP:       handle_followup(&it);        break;
                case MSG_PDELAY_REQ:      g_gptp.rx_pdelay_req++;
                                          answer_pdelay_req(&it);      break;
                case MSG_PDELAY_RESP:     handle_pdelay_resp(&it);     break;
                case MSG_PDELAY_RESP_FUP: handle_pdelay_resp_fup(&it); break;
                case MSG_ANNOUNCE:        handle_announce(&it);        break;
                default: break;
                }
            }
        }

        uint32_t now = avb_ms();

        if (!eth_ts_link_up()) {
            next_pd_ms = now + 200;
            continue;
        }

        if ((int32_t)(now - next_pd_ms) >= 0) {
            if (s_pd_have_t1 || s_pd_have_resp) {
                // The previous request never completed.
                g_gptp.pdelay_timeouts++;
                if (++s_pd_lost > PDELAY_LOST_MAX && g_gptp.as_capable) {
                    g_gptp.as_capable = false;
                    ESP_LOGW(TAG, "Pdelay: %u lost in a row -- not asCapable",
                             (unsigned)s_pd_lost);
                }
                s_pd_seq++;
            }
            send_pdelay_req();
            next_pd_ms = now + (s_pd_samples >= PDELAY_MIN_SAMPLES ? PDELAY_MS : PDELAY_FAST_MS);
        }
        (void)PDELAY_RESP_WAIT_MS;

        if (g_gptp.have_master && now - s_last_sync_ms > SYNC_TIMEOUT_MS) {
            g_gptp.have_master = false;
            g_gptp.locked = false;
            g_gptp.sync_timeouts++;
            s_awaiting_fup = false;
            ptp_servo_reset(&s_servo);
            ESP_LOGW(TAG, "Sync timeout -- no master");
        }
        if (g_gptp.gm_valid && now - s_last_announce_ms > ANNOUNCE_TIMEOUT_MS) {
            g_gptp.gm_valid = false;
            ESP_LOGW(TAG, "Announce timeout");
        }
    }
}

esp_err_t gptp_start(void)
{
    memset(&g_gptp, 0, sizeof(g_gptp));
    memcpy(s_our_mac, eth_ts_mac(), 6);
    eui64_from_mac(g_gptp.clock_id, s_our_mac);
    g_gptp.log_sync_interval = -3;
    // Median 5: gPTP offsets through AVB bridges are clean (correctionField),
    // and at 8 Hz a 7-sample median is nearly a second of lag.
    ptp_servo_init(&s_servo, 5);

    s_q = xQueueCreate(24, sizeof(rx_item_t));
    if (!s_q) return ESP_ERR_NO_MEM;

    ESP_LOGI(TAG, "clockIdentity %02x%02x%02x%02x%02x%02x%02x%02x",
             g_gptp.clock_id[0], g_gptp.clock_id[1], g_gptp.clock_id[2], g_gptp.clock_id[3],
             g_gptp.clock_id[4], g_gptp.clock_id[5], g_gptp.clock_id[6], g_gptp.clock_id[7]);

    BaseType_t ok = xTaskCreatePinnedToCore(gptp_task, "gptp", 4096, NULL,
                                            AP_PRIO_PTP, NULL, AP_CORE_AUDIO);
    return ok == pdPASS ? ESP_OK : ESP_FAIL;
}
