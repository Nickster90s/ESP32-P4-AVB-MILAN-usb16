#include "avtp_tx.h"
#include "rate.h"
#include "eth_ts.h"
#include "media_clock.h"
#include "audio_out.h"
#include "jitterbuf.h"
#include "avb_util.h"

#include <string.h>
#include <stdio.h>
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gptimer.h"
#include "esp_private/crosscore_int.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "avtp_tx";

// ---------------------------------------------------------------------------
// Transmit ring: wire order (32-bit big endian, AAF INT32), AP_NTX channels
// per frame, addressed by absolute sample index like the receive ring. A
// packet is then a straight copy of 32 bytes per frame and stream.
// ---------------------------------------------------------------------------
#define TXR_FRAMES   1024                       // 10.7 ms at 96 kHz
#define TXR_MASK     (TXR_FRAMES - 1)
#define FRAME_BYTES  (AP_NTX * 4)

static uint8_t (*s_ring)[FRAME_BYTES];
static volatile int64_t s_w;                    // next index the USB hook writes; one writer
static bool s_have_w;
static uint32_t s_ring_jumps;

// HOW FAR BEHIND THE CLOCK THE DATA IS (USB16): a packet stamped T carries the
// frames filed under T - TX_DELAY. It must exceed the send lead plus one USB
// packet plus a late USB interrupt.
static volatile int32_t s_delay_frames;          // 0: default below; bench-settable (console 'T')
static uint32_t tx_delay_frames(void) { return s_delay_frames ? (uint32_t)s_delay_frames : rate_hz() * 5 / 8000; }   // 0.625 ms
void avtp_tx_set_delay_us(uint32_t us) { s_delay_frames = (int32_t)((uint64_t)us * rate_hz() / 1000000); }
uint32_t avtp_tx_get_delay_us(void) { return (uint32_t)((uint64_t)tx_delay_frames() * 1000000 / rate_hz()); }

// Host not playing: the streams carry silence. Zero everything up to `now`.
void avtp_tx_silence_to(uint64_t now)
{
    if (!s_ring) return;
    int64_t w = s_w;
    if (!s_have_w || (int64_t)now - w > TXR_FRAMES || (int64_t)now < w - TXR_FRAMES) { w = (int64_t)now - 64; s_have_w = true; }
    for (; w < (int64_t)now; w++) memset(s_ring[(uint64_t)w & TXR_MASK], 0, FRAME_BYTES);
    s_w = w;
}

static volatile uint16_t s_tx_peak[AP_NTX];

// The USB packet hook files each host packet where the clock says it belongs
// (audio_out.c). ISR context.
void IRAM_ATTR avtp_tx_write_at(const uint8_t *le32, uint32_t nframes, int64_t idx)
{
    if (!s_ring) return;
    int64_t w = s_w;
    if (!s_have_w) { w = idx; s_have_w = true; }
    if (idx != w) {
        const int64_t gap = idx - w;
        if (gap > 0 && gap < TXR_FRAMES)
            for (int64_t i = w; i < idx; i++) memset(s_ring[(uint64_t)i & TXR_MASK], 0, FRAME_BYTES);
        s_ring_jumps++;
    }
    for (uint32_t f = 0; f < nframes; f++) {
        uint32_t *row = (uint32_t *)s_ring[(uint64_t)(idx + f) & TXR_MASK];
        const uint32_t *s = (const uint32_t *)(le32 + (size_t)f * FRAME_BYTES);   // USB buffers are 4-byte aligned
        for (int c = 0; c < AP_NTX; c++) row[c] = __builtin_bswap32(s[c]);
    }
    s_w = idx + nframes;

    static uint32_t n;                          // meters: one packet in sixteen
    if ((++n & 15) == 0) {
        for (uint32_t f = 0; f < nframes; f++) {
            const uint8_t *s = le32 + (size_t)f * FRAME_BYTES;
            for (int c = 0; c < AP_NTX; c++, s += 4) {
                const int32_t v = (int16_t)((uint16_t)s[3] << 8 | s[2]);
                const uint16_t m = (uint16_t)(v < 0 ? (v == -32768 ? 32767 : -v) : v);
                if (m > s_tx_peak[c]) s_tx_peak[c] = m;
            }
        }
    }
}

void avtp_tx_take_peaks(uint32_t out[AP_NTX])
{
    for (int c = 0; c < AP_NTX; c++) { out[c] = (uint32_t)s_tx_peak[c] << 8; s_tx_peak[c] = 0; }
}

// ---------------------------------------------------------------------------
// Streams
// ---------------------------------------------------------------------------
#define ETH_VLAN_HDR    18
#define AAF_HDR         24
#define CRF_HDR         20
#define AAF_MAX_FRAMES  12                      // 96 kHz
#define PKT_MAX         (ETH_VLAN_HDR + AAF_HDR + AAF_MAX_FRAMES * AP_AAF_CH * 4)

// CRF (Milan): audio-sample, 48 kHz base, timestamp_interval 96, one stamp.
#define CRF_BASE_HZ     48000
#define CRF_INTERVAL    96

typedef struct {                                // set by the control task
    bool     configured, on;
    uint8_t  sid[8], dmac[6];
    uint16_t tci;                               // PCP << 13 | VID
    uint32_t offset_ns;
    uint32_t gen;                               // bumps on every change
} out_cfg_t;

typedef struct {                                // audio task only
    uint32_t gen;
    bool     on, started;
    uint8_t  hdr[ETH_VLAN_HDR + AAF_HDR];       // template (CRF uses the first 38 bytes)
    uint32_t offset_ns;
    uint8_t  seq;
    int64_t  next_ts;                           // clock index of the next packet
    uint32_t sec, sub;                          // the same as seconds + samples
} out_rt_t;

static portMUX_TYPE s_cfg_mux = portMUX_INITIALIZER_UNLOCKED;
static out_cfg_t s_cfg[AVTP_TX_N];
static out_rt_t  s_rt[AVTP_TX_N];
static avtp_tx_stats_t s_st;
static TaskHandle_t s_tx_task;
static volatile int32_t s_lead_frames;
// LOCAL LOOPBACK (bench, console 'L'): every AAF packet we build is also
// written into our own receive ring at its presentation index -- what an
// ideal listener plays -- and the network inputs are ignored. The RTL meter
// then measures this device alone (USB -> talker -> presentation -> USB),
// the path a "network in -> host -> network out" figure is about.
volatile bool g_avtp_loopback;

void avtp_tx_configure(int out, const uint8_t sid[8], const uint8_t dmac[6], uint16_t vid, uint8_t pcp)
{
    if (out < 0 || out >= AVTP_TX_N) return;
    taskENTER_CRITICAL(&s_cfg_mux);
    out_cfg_t *c = &s_cfg[out];
    memcpy(c->sid, sid, 8);
    memcpy(c->dmac, dmac, 6);
    c->tci = (uint16_t)((pcp & 7) << 13 | (vid & 0x0FFF));
    c->configured = true;
    c->gen++;
    taskEXIT_CRITICAL(&s_cfg_mux);
}

void avtp_tx_set_on(int out, bool on)
{
    if (out < 0 || out >= AVTP_TX_N) return;
    taskENTER_CRITICAL(&s_cfg_mux);
    const bool was = s_cfg[out].on;
    s_cfg[out].on = on;
    s_cfg[out].gen++;
    taskEXIT_CRITICAL(&s_cfg_mux);
    if (on && !was) s_st.out[out].starts++;
    if (!on && was) s_st.out[out].stops++;
    if (on != was) ESP_LOGI(TAG, "output %d %s", out, on ? "STREAMING" : "stopped");
}

bool avtp_tx_is_on(int out) { return out >= 0 && out < AVTP_TX_N && s_cfg[out].on; }

void avtp_tx_set_offset_ns(int out, uint32_t ns)
{
    if (out < 0 || out >= AVTP_TX_N) return;
    if (ns < AVTP_TX_OFFSET_NS_MIN) ns = AVTP_TX_OFFSET_NS_MIN;
    if (ns > AVTP_TX_OFFSET_NS_MAX) ns = AVTP_TX_OFFSET_NS_MAX;
    taskENTER_CRITICAL(&s_cfg_mux);
    s_cfg[out].offset_ns = ns;
    s_cfg[out].gen++;
    taskEXIT_CRITICAL(&s_cfg_mux);
}

uint32_t avtp_tx_get_offset_ns(int out) { return out >= 0 && out < AVTP_TX_N ? s_cfg[out].offset_ns : 0; }

void avtp_tx_set_lead_us(uint32_t us)
{
    if (us > 300) us = 300;                     // beyond TX_DELAY minus the pump's run time every packet is silence
    s_lead_frames = (int32_t)((uint64_t)us * rate_hz() / 1000000);
}
uint32_t avtp_tx_get_lead_us(void) { return (uint32_t)((uint64_t)s_lead_frames * 1000000 / rate_hz()); }

void avtp_tx_get_out_counts(int out, avtp_tx_out_stats_t *c)
{
    if (out >= 0 && out < AVTP_TX_N) *c = s_st.out[out];
    else memset(c, 0, sizeof(*c));
}

void avtp_tx_get_stats(avtp_tx_stats_t *out)
{
    *out = s_st;
    out->ring_jumps = s_ring_jumps;
    s_st.burst_max = 0; s_st.wake_gap_max_us = 0; s_st.send_max_us = 0; s_st.isr_gap_max_us = 0;
    s_st.pass_max_us = 0; s_st.wake_latency_max_us = 0;
}

// Pull a changed configuration into the task's own copy and rebuild the
// header template. Returns whether the output should send.
static bool refresh(int i)
{
    out_rt_t *r = &s_rt[i];
    out_cfg_t c;
    taskENTER_CRITICAL(&s_cfg_mux);
    const bool changed = s_cfg[i].gen != r->gen;
    if (changed) c = s_cfg[i];
    taskEXIT_CRITICAL(&s_cfg_mux);
    if (!changed) return r->on;

    r->gen = c.gen;
    const bool was = r->on;
    r->on = c.configured && c.on;
    r->offset_ns = c.offset_ns;
    if (r->on && !was) r->started = false;      // place it on the timeline afresh

    uint8_t *h = r->hdr;
    memset(h, 0, sizeof(r->hdr));
    memcpy(h, c.dmac, 6);
    memcpy(h + 6, eth_ts_mac(), 6);
    wr16(h + 12, 0x8100);
    wr16(h + 14, c.tci);
    wr16(h + 16, 0x22F0);
    uint8_t *p = h + ETH_VLAN_HDR;
    const uint32_t fs = rate_hz();
    if (i < AVTP_TX_N_AAF) {
        p[0] = 0x02;                            // AAF
        p[1] = 0x81;                            // sv, tv
        memcpy(p + 4, c.sid, 8);
        p[16] = 0x02;                           // INT_32BIT
        wr16(p + 17, (uint16_t)((fs == 96000 ? 0x7 : 0x5) << 12 | AP_AAF_CH));
        p[19] = 32;                             // bit_depth (Milan base format)
        wr16(p + 20, (uint16_t)(rate_get()->fpp * AP_AAF_CH * 4));
        p[22] = 0x00;                           // sp = normal, evt 0
    } else {
        p[0] = 0x04;                            // CRF
        p[1] = 0x80;                            // sv
        p[3] = 0x01;                            // type: audio sample
        memcpy(p + 4, c.sid, 8);
        wr32(p + 12, CRF_BASE_HZ);              // pull 0 (x1.0) | base frequency
        wr16(p + 16, 8);                        // crf_data_length: one timestamp
        wr16(p + 18, CRF_INTERVAL);
    }
    return r->on;
}

// avtp_timestamp of clock index (sec, sub): sub samples into second sec.
static inline uint64_t ts_ns(uint32_t sec, uint32_t sub, uint32_t fs)
{
    return (uint64_t)sec * 1000000000ULL + ((uint64_t)sub * 1000000000ULL + fs / 2) / fs;
}

// ---------------------------------------------------------------------------
// The audio task: every 125 us send what is due; every second wake (250 us)
// run the USB pump first.
//
// 125 us, NOT 250 (2026-12-04, measured at the AVB DAC8's decoder): a packet
// becomes due at T + fpp - lead = T - 125 us and was sent at the next 250 us
// wake, i.e. anywhere from 125 us before T to 125 us after it. That 250 us of
// spread is what a listener's presentation margin pays for: at a 0.5 ms
// offset packets reached the DAC8 0.125-0.400 ms before presentation, and it
// needs 0.25. With a 125 us wake a packet leaves 0-125 us before T.
#define TX_TICK_US  125
// ---------------------------------------------------------------------------
static volatile int64_t s_isr_t;
static volatile uint32_t s_isr_seq, s_task_seq;

static bool IRAM_ATTR tx_timer_cb(gptimer_handle_t tm, const gptimer_alarm_event_data_t *ev, void *arg)
{
    (void)tm; (void)ev; (void)arg;
    static int64_t last;
    const int64_t t = esp_timer_get_time();
    if (last && (uint32_t)(t - last) > s_st.isr_gap_max_us) s_st.isr_gap_max_us = (uint32_t)(t - last);
    last = t;
    s_isr_t = t;
    // SAFETY NET (USB16): the previous wake still unanswered a whole period
    // later means core 1 runs something else while this task is ready.
    if (s_isr_seq != s_task_seq) { s_st.wake_rescues++; esp_crosscore_int_send_yield(1); }
    s_isr_seq++;
    BaseType_t hp = pdFALSE;
    vTaskNotifyGiveFromISR(s_tx_task, &hp);
    return hp == pdTRUE;
}

static int64_t s_pass_end;

static void tx_task(void *arg)
{
    (void)arg;
    static uint8_t pkt[PKT_MAX] __attribute__((aligned(4)));
    const uint32_t rate = rate_hz();

    const uint32_t fpp_aaf = rate_get()->fpp;
    const uint32_t fpp_crf = rate / (CRF_BASE_HZ / CRF_INTERVAL);       // 96 base samples = 2 ms
    s_lead_frames = (int32_t)(rate / 4000);                             // 0.25 ms (two wakes of 125 us)
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        s_task_seq = s_isr_seq;
        {
            static int64_t last;
            const int64_t t = esp_timer_get_time();
            if (last && (uint32_t)(t - last) > s_st.wake_gap_max_us) s_st.wake_gap_max_us = (uint32_t)(t - last);
            if (s_pass_end && (uint32_t)(s_pass_end - last) > s_st.pass_max_us) s_st.pass_max_us = (uint32_t)(s_pass_end - last);
            const uint32_t lat = (uint32_t)(t - s_isr_t);
            if (lat > s_st.wake_latency_max_us && lat < 100000) s_st.wake_latency_max_us = lat;
            last = t;
        }
        static uint32_t wake;
        if ((++wake & 1) == 0)                  // every 250 us: the pump keeps its 4000/s rhythm
            audio_out_pump();                   // USB <-> rings, one block; also publishes the fast clock
        const int64_t delay = tx_delay_frames();
        uint64_t now_u;
        if (!s_have_w || !mclk_now_samples(&now_u)) continue;
        const int64_t now = (int64_t)now_u;

        // (Re)place each stream on the timeline.
        bool any = false;
        uint32_t burst[AVTP_TX_N] = {0};
        for (int i = 0; i < AVTP_TX_N; i++) {
            out_rt_t *r = &s_rt[i];
            if (!refresh(i)) { r->started = false; continue; }
            any = true;
            const int64_t fpp = i < AVTP_TX_N_AAF ? fpp_aaf : fpp_crf;
            const int64_t lag = now - r->next_ts;
            if (!r->started || lag > (int64_t)rate / 50 || lag < -(int64_t)rate / 50) {
                if (r->started) s_st.out[i].resyncs++;
                r->next_ts = now - now % fpp;    // packets start on multiples of fpp
                r->sec = (uint32_t)(r->next_ts / rate);
                r->sub = (uint32_t)(r->next_ts % rate);
                r->started = true;
            }
        }
        if (!any) { s_pass_end = esp_timer_get_time(); continue; }

        // SEND IN ROUNDS, one packet per stream per round, at most one wake's
        // worth + 1 per stream (USB16: a burst of catch-up packets is worse
        // than late packets). The streams interleave on the wire.
        bool more = true, batch = false;
        for (int round = 0; more && round < 4; round++) {
            more = false;
            for (int i = 0; i < AVTP_TX_N; i++) {
                out_rt_t *r = &s_rt[i];
                if (!r->on || !r->started) continue;
                const bool aaf = i < AVTP_TX_N_AAF;
                const int64_t fpp = aaf ? fpp_aaf : fpp_crf;
                const uint32_t cap = (uint32_t)((rate / (1000000 / TX_TICK_US) + fpp - 1) / fpp) + 1;
                if (burst[i] >= cap || now + s_lead_frames - (r->next_ts + fpp) < 0) continue;

                uint32_t len;
                int64_t t_ns;                   // our timeline's gPTP time of this packet's first frame
                if (!mclk_ns_of_idx((uint64_t)r->next_ts, &t_ns)) t_ns = (int64_t)ts_ns(r->sec, r->sub, rate);
                const uint64_t pt = (uint64_t)t_ns + r->offset_ns;
                if (aaf) {
                    memcpy(pkt, r->hdr, ETH_VLAN_HDR + AAF_HDR);
                    uint8_t *p = pkt + ETH_VLAN_HDR;
                    p[2] = r->seq;
                    wr32(p + 12, (uint32_t)pt);
                    uint8_t *d = p + AAF_HDR;
                    const int64_t src = r->next_ts - delay;
                    int64_t w; do { w = s_w; } while (w != s_w);
                    if (src + fpp > w || w - src > TXR_FRAMES) {
                        memset(d, 0, (size_t)fpp * AP_AAF_CH * 4);   // not written yet, or overwritten
                        s_st.out[i].underruns++;
                    } else {
                        const uint32_t c0 = (uint32_t)i * AP_AAF_CH * 4;
                        for (int64_t f = 0; f < fpp; f++, d += AP_AAF_CH * 4)
                            memcpy(d, s_ring[(uint64_t)(src + f) & TXR_MASK] + c0, AP_AAF_CH * 4);
                    }
                    len = ETH_VLAN_HDR + AAF_HDR + (uint32_t)fpp * AP_AAF_CH * 4;
                    if (g_avtp_loopback) {
                        uint64_t pidx; uint32_t frac;
                        if (mclk_idx_of_ns((int64_t)t_ns + r->offset_ns, &pidx, &frac))
                            jb_write_be32(pidx + (frac >= 0x80000000u), (uint32_t)fpp, (uint32_t)i * AP_AAF_CH,
                                          AP_AAF_CH, p + AAF_HDR);
                    }
                } else {
                    memcpy(pkt, r->hdr, ETH_VLAN_HDR + CRF_HDR);
                    uint8_t *p = pkt + ETH_VLAN_HDR;
                    p[2] = r->seq;
                    wr64(p + CRF_HDR, pt);
                    len = ETH_VLAN_HDR + CRF_HDR + 8;
                    memset(pkt + len, 0, 60 - len);
                    len = 60;
                }

                if (!batch) {
                    if (eth_ts_raw_tx_begin() != ESP_OK) { s_st.out[i].send_errors++; goto pass_done; }
                    batch = true;
                }
                static uint32_t nsend;
                const bool timed = (++nsend & 15) == 0;         // one send in sixteen is timed
                const int64_t t0 = timed ? esp_timer_get_time() : 0;
                if (eth_ts_raw_tx_locked(pkt, len) == ESP_OK) s_st.out[i].packets++;
                else s_st.out[i].send_errors++;
                if (timed) {
                    const uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);
                    s_st.send_us_sum += dt; s_st.send_us_n++;
                    if (dt > s_st.send_max_us) s_st.send_max_us = dt;
                }

                r->seq++;
                r->next_ts += fpp;
                r->sub += (uint32_t)fpp;
                if (r->sub >= rate) { r->sub -= rate; r->sec++; }
                if (++burst[i] > s_st.burst_max) s_st.burst_max = burst[i];
                more = true;
            }
        }
    pass_done:
        if (batch) eth_ts_raw_tx_end();
        s_pass_end = esp_timer_get_time();
    }
}

// STALL WATCH. 2026-12-05, AVB16 1.1.1 (first boot after a web update): the
// audio task stopped ~13 s after boot and never ran again -- the tick kept
// "rescuing" it 8000 times a second, core 1 sat idle, nothing was sent. The
// task shares the Ethernet driver's transmit mutex with lwIP (web page,
// mDNS). This says what it waits on, and reboots: audio is gone anyway, and
// a reboot brings it back in ~10 s. The count survives the reboot.
static RTC_NOINIT_ATTR uint32_t s_stall_magic, s_stall_reboots;
uint32_t avtp_tx_stall_reboots(void) { return s_stall_magic == 0x5354414cu ? s_stall_reboots : 0; }

static const char *state_name(eTaskState s)
{
    static const char *n[] = { "running", "ready", "blocked", "suspended", "deleted", "invalid" };
    return (unsigned)s < 6 ? n[s] : "?";
}

static void stall_task(void *arg)
{
    (void)arg;
    if (s_stall_magic != 0x5354414cu) { s_stall_magic = 0x5354414cu; s_stall_reboots = 0; }
    bool told = false;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(200));
        const uint32_t behind = s_isr_seq - s_task_seq;      // ticks the task has not answered
        if (behind < 4000) { told = false; continue; }        // < 0.5 s
        if (!told || behind >= 16000) {
            TaskHandle_t h = (TaskHandle_t)eth_ts_tx_holder();
            ESP_LOGE(TAG, "AUDIO TASK STALLED %u ms: %s, prio %u (own 24) | tx mutex held by %s%s%s prio %u",
                     (unsigned)(behind / 8), state_name(eTaskGetState(s_tx_task)),
                     (unsigned)uxTaskPriorityGet(s_tx_task),
                     h ? pcTaskGetName(h) : "nobody", h ? ", " : "", h ? state_name(eTaskGetState(h)) : "",
                     h ? (unsigned)uxTaskPriorityGet(h) : 0u);
            told = true;
        }
        if (behind >= 16000) {                                // 2 s
            s_stall_reboots++;
            ESP_LOGE(TAG, "audio task stalled 2 s -- reboot (#%u)", (unsigned)s_stall_reboots);
            eth_ts_reboot();
        }
    }
}

esp_err_t avtp_tx_start(void)
{
    s_ring = heap_caps_calloc(TXR_FRAMES, FRAME_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!s_ring) return ESP_ERR_NO_MEM;
    for (int i = 0; i < AVTP_TX_N; i++)
        if (!s_cfg[i].offset_ns) s_cfg[i].offset_ns = AVTP_TX_OFFSET_NS_DEFAULT;

    // Core 1, priority 24: ABOVE EVERY TASK ON EITHER CORE (USB16: a task
    // that inherits a core-0 priority through lwIP's mutex must still be below
    // this one, or IDF's SMP kernel can miss the reschedule when it gives the
    // mutex back -- wake gaps of 0.5-0.9 ms).
    if (xTaskCreatePinnedToCore(tx_task, "avtp_tx", 4096, NULL, AP_PRIO_TX, &s_tx_task, AP_CORE_CONTROL) != pdPASS)
        return ESP_ERR_NO_MEM;
    // The 125 us tick is a GPTimer of its own, not an esp_timer: the
    // ISR-dispatch esp_timer lost an alarm outright in 2 of 7 boots (USB16).
    const gptimer_config_t tc = { .clk_src = GPTIMER_CLK_SRC_DEFAULT, .direction = GPTIMER_COUNT_UP,
                                  .resolution_hz = 1000000, .intr_priority = 3 };
    gptimer_handle_t tm;
    ESP_ERROR_CHECK(gptimer_new_timer(&tc, &tm));
    const gptimer_event_callbacks_t cb = { .on_alarm = tx_timer_cb };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(tm, &cb, NULL));
    const gptimer_alarm_config_t ac = { .alarm_count = TX_TICK_US, .reload_count = 0, .flags.auto_reload_on_alarm = true };
    ESP_ERROR_CHECK(gptimer_set_alarm_action(tm, &ac));
    ESP_ERROR_CHECK(gptimer_enable(tm));
    xTaskCreatePinnedToCore(stall_task, "tx_stall", 3072, NULL, 2, NULL, AP_CORE_AUDIO);
    ESP_LOGI(TAG, "audio task up: %u frames/AAF packet, TX_DELAY %u frames",
             (unsigned)rate_get()->fpp, (unsigned)tx_delay_frames());
    return gptimer_start(tm);
}
