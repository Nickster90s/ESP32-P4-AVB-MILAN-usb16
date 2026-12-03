// MAAP, see maap.h. Layout (GenAVB maap/maap.h, struct maap_pdu):
//   0 subtype 0xFE  1 sv|version|message_type  2..3 maap_version(5)=1 | cdl(11)=16
//   4..11 stream_id (0)  12..17 requested_start_address  18..19 requested_count
//  20..25 conflict_start_address  26..27 conflict_count

#include "maap.h"
#include "eth_ts.h"
#include "avb_util.h"
#include "esp_log.h"
#include "esp_random.h"
#include <string.h>

static const char *TAG = "maap";

#define MAAP_PROBE      1
#define MAAP_DEFEND     2
#define MAAP_ANNOUNCE   3

#define PROBE_N         3
#define PROBE_MS        500         // + up to 100 random
#define ANNOUNCE_MS     30000       // + up to 2000 random
#define POOL_BASE       0x91E0F0000000ULL
#define POOL_SIZE       0xFE00u     // 00:00 .. FD:FF

static const uint8_t MAAP_MCAST[6] = { 0x91, 0xE0, 0xF0, 0x00, 0xFF, 0x00 };

enum { ST_IDLE, ST_PROBE, ST_DEFEND };

static uint8_t   s_mac[6];
static uint16_t  s_count;
static uint64_t  s_start;
static int       s_state;
static int       s_probes_left;
static uint32_t  s_next_ms;
static maap_cb_t s_cb;
static maap_stats_t s_st;

static uint64_t mac64(const uint8_t *m) { return rd48(m); }

static void send(uint8_t type, const uint8_t *dst, uint64_t conflict_start, uint16_t conflict_count)
{
    uint8_t f[60] = {0};
    memcpy(f, dst, 6);
    memcpy(f + 6, s_mac, 6);
    wr16(f + 12, ETHERTYPE_AVTP);
    uint8_t *p = f + 14;
    p[0] = 0xFE;
    p[1] = type & 0x0F;
    wr16(p + 2, (uint16_t)(1 << 11 | 16));
    wr48(p + 12, s_start);
    wr16(p + 18, s_count);
    if (conflict_count) { wr48(p + 20, conflict_start); wr16(p + 26, conflict_count); }
    eth_ts_send_raw(f, 60, NULL);
}

static void pick(void)
{
    s_start = POOL_BASE + esp_random() % (POOL_SIZE - s_count);
    s_state = ST_PROBE;
    s_probes_left = PROBE_N;
    s_next_ms = avb_ms();
    ESP_LOGI(TAG, "probing %012llx + %u", (unsigned long long)s_start, (unsigned)s_count);
}

static void lose(const char *why)
{
    const bool was = s_state == ST_DEFEND;
    s_st.conflicts++;
    ESP_LOGW(TAG, "range %012llx lost (%s) -- picking another", (unsigned long long)s_start, why);
    pick();
    if (was && s_cb) s_cb(false);
}

void maap_rx(const uint8_t *f, uint32_t len)
{
    if (len < 14 + 28 || s_state == ST_IDLE) return;
    const uint8_t *p = f + 14;
    if (p[0] != 0xFE || memcmp(f + 6, s_mac, 6) == 0) return;
    s_st.rx++;
    const uint8_t type = p[1] & 0x0F;
    const uint64_t rs = rd48(p + 12);
    const uint16_t rc = rd16(p + 18);
    // Overlap of [rs, rs + rc) with ours.
    const uint64_t lo = rs > s_start ? rs : s_start;
    const uint64_t hi = (rs + rc < s_start + s_count) ? rs + rc : s_start + s_count;
    if (!rc || lo >= hi) return;

    if (s_state == ST_PROBE) {
        // Someone else wants or holds part of it: we give way (1722 B.3.6.2,
        // simplified: a probing station never contests).
        lose(type == MAAP_PROBE ? "probe" : type == MAAP_DEFEND ? "defend" : "announce");
        return;
    }
    if (type == MAAP_PROBE) {
        send(MAAP_DEFEND, f + 6, lo, (uint16_t)(hi - lo));
        s_st.defends_tx++;
    } else {
        // An announce or defend for our addresses: they were there first, or
        // won. Lower MAC keeps it (B.3.6.2), the other gives up.
        if (mac64(f + 6) < mac64(s_mac)) lose(type == MAAP_DEFEND ? "defend" : "announce");
    }
}

void maap_poll(void)
{
    if (s_state == ST_IDLE || !eth_ts_link_up()) return;
    const uint32_t now = avb_ms();
    if ((int32_t)(now - s_next_ms) < 0) return;
    if (s_state == ST_PROBE) {
        if (s_probes_left > 0) {
            send(MAAP_PROBE, MAAP_MCAST, 0, 0);
            s_st.probes_tx++;
            s_probes_left--;
            s_next_ms = now + PROBE_MS + esp_random() % 100;
        } else {
            s_state = ST_DEFEND;
            send(MAAP_ANNOUNCE, MAAP_MCAST, 0, 0);
            s_st.announces_tx++;
            s_next_ms = now + ANNOUNCE_MS + esp_random() % 2000;
            ESP_LOGI(TAG, "range %012llx + %u acquired", (unsigned long long)s_start, (unsigned)s_count);
            if (s_cb) s_cb(true);
        }
    } else {
        send(MAAP_ANNOUNCE, MAAP_MCAST, 0, 0);
        s_st.announces_tx++;
        s_next_ms = now + ANNOUNCE_MS + esp_random() % 2000;
    }
}

void maap_init(const uint8_t mac[6], uint16_t count, maap_cb_t on_change)
{
    memcpy(s_mac, mac, 6);
    s_count = count;
    s_cb = on_change;
    pick();
    s_next_ms = avb_ms() + 1000;             // let the link settle
}

bool maap_valid(void) { return s_state == ST_DEFEND; }
void maap_addr(uint16_t k, uint8_t out[6]) { wr48(out, s_start + k); }
void maap_get_stats(maap_stats_t *out) { *out = s_st; }
