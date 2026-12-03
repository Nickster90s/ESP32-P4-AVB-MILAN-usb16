#include "avtp_rx.h"
#include "rate.h"
#include "jitterbuf.h"
#include "media_clock.h"
#include "gptp.h"
#include "avb_util.h"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

// AAF header (IEEE 1722-2016 7.2), offsets from the subtype byte:
//   0 subtype  1 sv|ver|mr|rsv|tv  2 seq  3 rsv|tu  4..11 stream_id
//  12..15 avtp_timestamp  16 format  17..18 nsr(4)|rsv(2)|channels(10)
//  19 bit_depth  20..21 stream_data_length  22 rsv|sp|evt  23 rsv  24.. data
#define AAF_HDR_LEN         24
#define AAF_FMT_INT_32BIT   0x02
#define AAF_NSR_48K         0x05
#define AAF_NSR_96K         0x07

// CRF header (IEEE 1722-2016 10.4):
//   0 subtype  1 sv|ver|mr|rsv|fs|tu  2 seq  3 type  4..11 stream_id
//  12..15 pull(3)|base_frequency(29)  16..17 crf_data_length
//  18..19 timestamp_interval  20.. 64-bit timestamps
#define CRF_HDR_LEN         20

#define ACTIVE_MS           100

typedef struct {
    volatile bool bound;
    uint8_t  sid[8];
    volatile uint32_t gen;            // bumps on every (re)bind
} binding_t;

typedef struct {                      // receive-task state, reset on rebind
    uint32_t gen_seen;
    bool     started;
    uint8_t  last_seq;
    uint64_t next_idx;
    // Talker rate window: its timestamps against the frames it sent.
    bool     rw_open;
    uint64_t rw_idx0;                 // continuity index (frames), not re-derived
    int64_t  rw_pt0;
} aaf_state_t;

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static binding_t s_bind[AVTP_RX_N];
static aaf_state_t s_aaf[AVTP_RX_N_AAF];
static avtp_rx_stats_t s_st;
static volatile uint32_t s_rx_ms[AVTP_RX_N];
static uint32_t s_peak[AP_NCH];
uint32_t g_rx_raw[8];

// CRF
static uint32_t s_crf_gen_seen;
static bool     s_crf_started;
static uint8_t  s_crf_last_seq;
static int64_t  s_crf_win_ts0;
static uint64_t s_crf_win_n;

void avtp_rx_init(void)
{
    memset(&s_st, 0, sizeof(s_st));
    for (int i = 0; i < AVTP_RX_N; i++) s_st.in[i].transit_min_us = INT32_MAX;
}

void avtp_rx_bind(int in, const uint8_t *sid)
{
    if (in < 0 || in >= AVTP_RX_N) return;
    taskENTER_CRITICAL(&s_mux);
    memcpy(s_bind[in].sid, sid, 8);
    s_bind[in].bound = true;
    s_bind[in].gen++;
    taskEXIT_CRITICAL(&s_mux);
    s_st.in[in].transit_min_us = INT32_MAX;
}

void avtp_rx_unbind(int in)
{
    if (in < 0 || in >= AVTP_RX_N) return;
    taskENTER_CRITICAL(&s_mux);
    s_bind[in].bound = false;
    s_bind[in].gen++;
    taskEXIT_CRITICAL(&s_mux);
}

// Which input is bound to this stream ID? Returns -1, or the input with its
// binding generation in *gen. `first`..`last` limit the search.
static inline int IRAM_ATTR match(const uint8_t *sid, int first, int last, uint32_t *gen)
{
    int r = -1;
    portENTER_CRITICAL_SAFE(&s_mux);
    for (int i = first; i <= last; i++) {
        if (s_bind[i].bound && memcmp(s_bind[i].sid, sid, 8) == 0) { r = i; *gen = s_bind[i].gen; break; }
    }
    portEXIT_CRITICAL_SAFE(&s_mux);
    return r;
}

// The low 32 bits of gPTP ns, extended to 64 against a time within ~2 s.
static inline int64_t extend_pt(uint32_t pt32, int64_t ref_ns)
{
    return ref_ns + (int32_t)(pt32 - (uint32_t)ref_ns);
}

// Our sample index of gPTP time `ns` (the media clock's timeline, which is
// gPTP x fs unless we follow a stream), rounded, and the same in Q8 for the
// clock servo's phase error. AAF timestamps are the talker's sample instants
// rounded to the ns, so rounding recovers its index when its grid is ours.
static inline bool IRAM_ATTR map_ns(int64_t ns, uint64_t *idx_round, int64_t *idx_q8)
{
    uint64_t idx; uint32_t frac;
    if (!mclk_idx_of_ns(ns, &idx, &frac)) return false;
    *idx_round = idx + (frac >= 0x80000000u);
    *idx_q8 = (int64_t)(idx << 8) + (frac >> 24);
    return true;
}

void IRAM_ATTR avtp_rx_aaf_peek(const volatile uint32_t *w, uint32_t len, uint32_t h)
{
    // The header: nine words from the one holding byte h (h = 14 or 18, so
    // the header starts at byte 2 of word h/4), into cached memory once:
    // the 24-byte AVTP header plus, for 61883, the 8-byte CIP header.
    uint32_t hw[9];
    const volatile uint32_t *hp = w + (h >> 2);
    for (int i = 0; i < 9; i++) hw[i] = hp[i];
    const uint8_t *p = (const uint8_t *)hw + (h & 3);
    if (len < h + AAF_HDR_LEN) return;

    uint32_t gen = 0;
    const int in = match(p + 4, 0, AVTP_RX_N_AAF - 1, &gen);
    if (in < 0) { s_st.aaf_other_stream++; return; }
    avtp_rx_in_stats_t *st = &s_st.in[in];
    aaf_state_t *a = &s_aaf[in];
    st->packets++;
    s_rx_ms[in] = avb_ms();
    if (gen != a->gen_seen) { a->gen_seen = gen; a->started = false; }

    const uint32_t fs = rate_hz();
    const bool am824 = p[0] == 0x00;
    uint32_t nch, nframes, k = 0;                 // k: the frame the timestamp belongs to
    bool tv = p[1] & 0x01;
    const volatile uint32_t *wd;
    uint32_t dlen = rd16(p + 20);

    if (!am824) {
        const uint8_t  format = p[16];
        const uint16_t nsr_ch = rd16(p + 17);
        const uint8_t  nsr = nsr_ch >> 12;
        nch = nsr_ch & 0x3FF;
        const uint32_t room = len - h - AAF_HDR_LEN;
        if (dlen > room) dlen = room;
        // INT_32BIT only: the Milan base formats are 32-bit, and a 24-bit
        // stream would need a byte-wise path the DMA view makes expensive.
        // The rate must be the one we run at: a 48 kHz stream in a 96 kHz
        // ring plays at double speed.
        if (format != AAF_FMT_INT_32BIT || nch == 0 || nch > 64 ||
            nsr != (fs == 96000 ? AAF_NSR_96K : AAF_NSR_48K) || dlen % (nch * 4)) {
            st->bad_format++;
            st->format = format; st->bit_depth = nsr; st->channels = (uint8_t)nch;   // for the console
            return;
        }
        nframes = dlen / (nch * 4);
        st->bit_depth = p[19]; st->format = format;
        wd = w + ((h + 22) >> 2);                 // byte h + 24 is byte 2 of word (h + 22) / 4
    } else {
        // IEC 61883-6 over AVTP (1722-2016 clause 6): the 24-byte header
        // (gateway_info, stream_data_length, tag/channel, tcode/sy), then the
        // CIP header -- DBS (quadlets per data block), DBC (block counter),
        // FMT 0x10 AM824, FDF with the SFC -- then AM824 quadlets. The
        // timestamp, when valid, is the presentation time of the block whose
        // DBC is a multiple of the SYT interval (8 at 48 kHz, 16 at 96 kHz).
        const uint8_t *cip = p + 24;
        const uint32_t dbs = cip[1], dbc = cip[3];
        const uint8_t fmt = cip[4] & 0x3F, sfc = cip[5] & 0x07;
        const uint32_t room = len - h - 24;
        if (dlen > room) dlen = room;
        if (fmt != 0x10 || dbs == 0 || dbs > 64 || dlen < 8 ||
            sfc != (fs == 96000 ? 4 : 2) || (dlen - 8) % (dbs * 4)) {
            st->bad_format++;
            // What it was, for the console: format = FMT, bit_depth = SFC.
            st->format = fmt; st->bit_depth = sfc; st->channels = (uint8_t)dbs;
            st->frames_per_pkt = (uint16_t)(dlen >= 8 ? (dlen - 8) / (dbs ? dbs * 4 : 4) : 0);
            return;
        }
        nch = dbs;
        nframes = (dlen - 8) / (dbs * 4);
        const uint32_t syt = fs == 96000 ? 16 : 8;
        k = (syt - dbc % syt) % syt;
        if (k >= nframes) tv = false;             // no SYT event in this packet
        st->bit_depth = 24; st->format = 0x10;
        wd = w + ((h + 30) >> 2);                 // byte h + 32 is byte 2 of word (h + 30) / 4
    }
    if (!nframes) { st->bad_format++; return; }
    st->channels = (uint8_t)nch;
    st->frames_per_pkt = (uint16_t)nframes;

    const uint8_t seq = p[2];
    if (p[3] & 0x01) st->tu++;
    if (!tv) { st->tv_clear++; if (!a->started) { a->last_seq = seq; return; } }

    int64_t ref;
    if (!mclk_ref_ns(&ref)) return;                  // no timeline yet
    uint64_t idx, want = 0;
    int64_t want_q8 = 0;
    if (tv) {
        if (!map_ns(extend_pt(rd32(p + 12), ref), &want, &want_q8)) return;
        want -= k; want_q8 -= (int64_t)k << 8;
    }
    if (!a->started) {
        idx = want;
        a->started = true;
        a->rw_open = false;
    } else {
        const uint8_t gap = (uint8_t)(seq - a->last_seq);
        if (gap != 1) st->seq_errors++;
        // A duplicate, or "ahead" by more than half the sequence space -- an
        // old, reordered packet. Its samples were placed or played already.
        if (gap == 0 || gap > 128) return;
        idx = a->next_idx + (uint64_t)(gap - 1) * nframes;
        if (tv) {
            const int64_t d = (int64_t)(want - idx);
            if (d > 1 || d < -1) { idx = want; st->resyncs++; a->rw_open = false; }
            // Phase of this talker against our timeline, for the clock servo
            // when input 0 is the clock source: where our timeline puts its
            // sample, minus where its frame count says it is.
            else if (in == 0) mclk_ref_phase(MCLK_SRC_AAF0, (int32_t)(want_q8 - (int64_t)(idx << 8)));
        }
    }
    a->last_seq = seq;
    a->next_idx = idx + nframes;

    if (tv) {
        const int64_t pt = extend_pt(rd32(p + 12), ref);
        // The talker's media clock rate: over >= 2 s, the gPTP time its
        // timestamps advanced against what the same number of frames takes
        // at nominal rate. A gPTP-derived talker reads ~0.
        const uint64_t fidx = a->next_idx - nframes + k;     // this timestamp's frame
        if (!a->rw_open) { a->rw_open = true; a->rw_idx0 = fidx; a->rw_pt0 = pt; }
        else if (pt - a->rw_pt0 >= 2000000000LL) {
            const int64_t elapsed = pt - a->rw_pt0;
            const int64_t nominal = (int64_t)((fidx - a->rw_idx0) * 1000000000ULL / fs);
            const int64_t ppb = (nominal - elapsed) * 1000000000LL / elapsed;
            if (ppb > -300000 && ppb < 300000) {
                st->talker_ppb = (int32_t)ppb; st->talker_ppb_valid = true;
                if (in == 0) mclk_ref_rate(MCLK_SRC_AAF0, (int32_t)ppb);
            }
            a->rw_idx0 = fidx; a->rw_pt0 = pt;
        }
        const int32_t transit = (int32_t)((pt - ref) / 1000);
        st->transit_us = transit;
        if (transit < st->transit_min_us) st->transit_min_us = transit;
    }

    {   // diagnostic for the console: the first payload words of the last packet
        extern uint32_t g_rx_raw[8];
        for (int i = 0; i < 8; i++) g_rx_raw[i] = wd[i];
    }
    extern volatile bool g_avtp_loopback;
    if (g_avtp_loopback) return;                  // bench: the ring carries our own streams
    if (!jb_write_aaf_words(idx, nframes, nch, (uint32_t)in * AP_AAF_CH,
                            nch < AP_AAF_CH ? nch : AP_AAF_CH, wd,
                            s_peak + in * AP_AAF_CH, am824)) {
        // Dropped whole: before the ring's read position, or beyond its guard.
        if ((int64_t)(idx + nframes) <= (int64_t)jb_play_peek()) st->late++;
        else st->early++;
    }
}

void avtp_rx_crf(const uint8_t *p, uint32_t len, const eth_ts_time_t *ts)
{
    (void)ts;
    if (len < CRF_HDR_LEN + 8) return;
    uint32_t gen = 0;
    if (match(p + 4, AVTP_RX_CRF, AVTP_RX_CRF, &gen) < 0) return;
    avtp_rx_in_stats_t *st = &s_st.in[AVTP_RX_CRF];
    st->packets++;
    s_rx_ms[AVTP_RX_CRF] = avb_ms();
    if (gen != s_crf_gen_seen) { s_crf_gen_seen = gen; s_crf_started = false; }

    const uint32_t pb = rd32(p + 12);
    const uint32_t base = pb & 0x1FFFFFFF;
    const uint16_t dlen = rd16(p + 16);
    const uint16_t interval = rd16(p + 18);
    uint32_t n = dlen / 8;
    if ((len - CRF_HDR_LEN) / 8 < n) n = (len - CRF_HDR_LEN) / 8;
    if (!n || !base || !interval) { st->bad_format++; return; }
    s_st.crf_base_hz = base;
    s_st.crf_ts_interval = interval;
    if (p[1] & 0x01) st->tu++;

    const uint8_t seq = p[2];
    if (s_crf_started && (uint8_t)(seq - s_crf_last_seq) != 1) {
        st->seq_errors++;
        s_crf_started = false;                   // restart the rate window
    }
    s_crf_last_seq = seq;

    // Rate of the CRF media clock against gPTP: timestamps are `interval`
    // media samples apart, so over a window the elapsed gPTP time against the
    // nominal one is the talker clock's error. Pull must be 1/1 for this.
    const int64_t last = (int64_t)rd64(p + CRF_HDR_LEN + 8 * (n - 1));
    {   // Phase against our timeline, for the clock servo when CRF is the
        // source: the stamps mark every `interval` base samples, which is a
        // period of P of ours; put them on a multiple of P.
        const uint64_t P = (uint64_t)interval * rate_hz() / base;
        uint64_t ir; int64_t q8;
        if (P && (pb >> 29) == 0 && map_ns(last, &ir, &q8)) {
            const int64_t Pq8 = (int64_t)P << 8;
            int64_t e = q8 % Pq8;
            if (e > Pq8 / 2) e -= Pq8;
            mclk_ref_phase(MCLK_SRC_CRF, (int32_t)e);
        }
    }
    if (!s_crf_started) {
        s_crf_started = true;
        s_crf_win_ts0 = last;
        s_crf_win_n = 0;
        return;
    }
    s_crf_win_n += n;
    const int64_t elapsed = last - s_crf_win_ts0;
    if (elapsed >= 2000000000LL && (pb >> 29) == 0) {
        const int64_t nominal = (int64_t)(s_crf_win_n * interval * 1000000000ULL / base);
        if (nominal > 0) {
            s_st.crf_ppb = (int32_t)((nominal - elapsed) * 1000000000LL / elapsed);
            mclk_ref_rate(MCLK_SRC_CRF, s_st.crf_ppb);
        }
        s_crf_win_ts0 = last;
        s_crf_win_n = 0;
    }
}

bool avtp_rx_active(int in)
{
    return in >= 0 && in < AVTP_RX_N && s_bind[in].bound && s_st.in[in].packets &&
           avb_ms() - s_rx_ms[in] < ACTIVE_MS;
}

void avtp_rx_get_stats(avtp_rx_stats_t *out) { *out = s_st; }

void avtp_rx_take_peaks(uint32_t *out)
{
    for (int c = 0; c < AP_NCH; c++) { out[c] = s_peak[c]; s_peak[c] = 0; }
}
