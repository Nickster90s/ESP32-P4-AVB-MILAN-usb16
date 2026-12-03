#include "media_clock.h"
#include "rate.h"
#include "mclk_hw.h"
#include "jitterbuf.h"
#include "gptp.h"
#include "eth_ts.h"
#include "app_config.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "nvs.h"

static const char *TAG = "mclk";

mclk_state_t g_mclk;

static uint32_t s_latency_us = AP_LATENCY_US_DEFAULT;   // effective
static uint32_t s_cfg_us     = AP_LATENCY_US_DEFAULT;   // configured
static uint32_t s_floor_us;

#define LAT_NVS_NS   "latency"
#define LAT_NVS_KEY  "us"

static uint32_t s_force_us;                            // bench override, 0 = off

static uint32_t effective_us(void)
{
    if (s_force_us) {
        uint32_t f = s_force_us;
        if (f < rate_get()->latency_min_us) f = rate_get()->latency_min_us;
        return f;
    }
    uint32_t us = s_cfg_us > s_floor_us ? s_cfg_us : s_floor_us;
    if (us < rate_get()->latency_min_us) us = rate_get()->latency_min_us;
    if (us > AP_LATENCY_US_MAX) us = AP_LATENCY_US_MAX;
    return us;
}
static uint32_t s_last_ptp_steps;

// ---------------------------------------------------------------------------
// THE TIMELINE: sample index as a function of gPTP time.
//
//   idx(ns) = idx_a + frac_a + (ns - ns_a) x step         step = fs (1 + ppb) / 1e9
//
// Everything is placed on it: the receive ring (AAF presentation times), the
// transmit ring and our own timestamps, the USB hooks (through the fast
// clock). With the Internal clock source ppb = 0 and it is gPTP x fs exactly
// -- the USB16 design. With an input stream as the clock source a servo moves
// ppb so that the talker's samples land on our integer indices: our media
// clock then IS the talker's, and so is the USB host's (feedback endpoint).
//
// Fixed point: step in samples per ns, Q44 (6e-10 relative resolution);
// the anchor (ns_a, idx_a, frac_a Q32) is moved to "now" every 250 us by the
// audio task, so every evaluation is within a few ms of it and nothing
// overflows. A spinlock guards it: it is read on both cores and in ISRs.
// ---------------------------------------------------------------------------
static portMUX_TYPE s_tl_mux = portMUX_INITIALIZER_UNLOCKED;
static int64_t  s_tl_ns;
static uint64_t s_tl_idx;
static uint32_t s_tl_frac;
static int64_t  s_tl_step;          // Q44
static int32_t  s_tl_ppb;
static bool     s_tl_valid;

static int64_t step_q44(int32_t ppb)
{
    const double st = (double)rate_hz() * (1.0 + (double)ppb * 1e-9) / 1e9 * 17592186044416.0;
    return (int64_t)(st + 0.5);
}

// gPTP x fs exactly, as idx + Q32 fraction.
static void identity(int64_t ns, uint64_t *idx, uint32_t *frac)
{
    const uint64_t fs = rate_hz();
    const uint64_t s = (uint64_t)ns / 1000000000ULL, r = (uint64_t)ns % 1000000000ULL;
    *idx = s * fs + r * fs / 1000000000ULL;
    const uint64_t rem = (r * fs) % 1000000000ULL;
    *frac = (uint32_t)((rem << 32) / 1000000000ULL);
}

static inline void IRAM_ATTR tl_eval_locked(int64_t ns, uint64_t *idx, uint32_t *frac)
{
    const int64_t d = ns - s_tl_ns;
    const int64_t q32 = (int64_t)s_tl_frac + ((d * s_tl_step) >> 12);
    *idx = s_tl_idx + (uint64_t)(q32 >> 32);
    *frac = (uint32_t)q32;
}

bool IRAM_ATTR mclk_idx_of_ns(int64_t ns, uint64_t *idx, uint32_t *frac)
{
    portENTER_CRITICAL_SAFE(&s_tl_mux);
    const bool ok = s_tl_valid;
    if (ok) tl_eval_locked(ns, idx, frac);
    portEXIT_CRITICAL_SAFE(&s_tl_mux);
    return ok;
}

bool IRAM_ATTR mclk_ns_of_idx(uint64_t idx, int64_t *ns)
{
    portENTER_CRITICAL_SAFE(&s_tl_mux);
    const bool ok = s_tl_valid;
    if (ok) {
        const int64_t dq32 = ((int64_t)(idx - s_tl_idx) << 32) - (int64_t)s_tl_frac;
        // (dq32 << 12) / step, rounded; |idx - idx_a| is a few thousand at most.
        const int64_t num = dq32 * 4096;
        *ns = s_tl_ns + (num >= 0 ? (num + s_tl_step / 2) / s_tl_step : (num - s_tl_step / 2) / s_tl_step);
    }
    portEXIT_CRITICAL_SAFE(&s_tl_mux);
    return ok;
}

// Move the anchor to `ns` (and apply a new rate from there on).
static void tl_advance(int64_t ns, int32_t ppb)
{
    const int64_t st = ppb != s_tl_ppb ? step_q44(ppb) : 0;   // soft double: outside the lock
    portENTER_CRITICAL_SAFE(&s_tl_mux);
    if (s_tl_valid) {
        uint64_t idx; uint32_t frac;
        tl_eval_locked(ns, &idx, &frac);
        s_tl_ns = ns; s_tl_idx = idx; s_tl_frac = frac;
        if (st) { s_tl_ppb = ppb; s_tl_step = st; }
    }
    portEXIT_CRITICAL_SAFE(&s_tl_mux);
}

static void tl_reset(int64_t ns)
{
    uint64_t idx; uint32_t frac;
    identity(ns, &idx, &frac);
    const int64_t st = step_q44(0);
    portENTER_CRITICAL_SAFE(&s_tl_mux);
    s_tl_ns = ns; s_tl_idx = idx; s_tl_frac = frac;
    s_tl_ppb = 0; s_tl_step = st;
    s_tl_valid = true;
    portEXIT_CRITICAL_SAFE(&s_tl_mux);
}

int32_t mclk_timeline_ppb(void) { return s_tl_ppb; }

// ---------------------------------------------------------------------------
// Following a stream (clock source = an input stream)
// ---------------------------------------------------------------------------
static volatile int s_source;                 // MCLK_SRC_*
static portMUX_TYPE s_ref_mux = portMUX_INITIALIZER_UNLOCKED;
static int64_t  s_ref_err_q8_sum;             // phase error (our idx - talker idx), frames << 8
static uint32_t s_ref_err_n;
static int32_t  s_ref_ppb;                    // the reference's measured rate against gPTP
static bool     s_ref_ppb_valid;
static uint32_t s_ref_ms;

void mclk_set_source(int src)
{
    if (src == s_source) return;
    s_source = src;
    portENTER_CRITICAL(&s_ref_mux);
    s_ref_err_q8_sum = 0; s_ref_err_n = 0; s_ref_ppb_valid = false;
    portEXIT_CRITICAL(&s_ref_mux);
    ESP_LOGI(TAG, "clock source -> %s", src == MCLK_SRC_INTERNAL ? "internal (gPTP)" :
             src == MCLK_SRC_CRF ? "CRF input" : "AAF input 1-8");
}
int mclk_get_source(void) { return s_source; }

void IRAM_ATTR mclk_ref_phase(int src, int32_t err_q8)
{
    if (src != s_source) return;
    portENTER_CRITICAL_SAFE(&s_ref_mux);
    s_ref_err_q8_sum += err_q8;
    s_ref_err_n++;
    portEXIT_CRITICAL_SAFE(&s_ref_mux);
}

void mclk_ref_rate(int src, int32_t ppb)
{
    if (src != s_source) return;
    portENTER_CRITICAL_SAFE(&s_ref_mux);
    s_ref_ppb = ppb; s_ref_ppb_valid = true;
    s_ref_ms = (uint32_t)(esp_timer_get_time() / 1000);
    portEXIT_CRITICAL_SAFE(&s_ref_mux);
}

static int32_t s_cmd_ppb;                     // what the servo wants the timeline at
static int32_t s_err_q8_last;
static bool    s_ref_locked;

bool mclk_ref_locked(void) { return s_source == MCLK_SRC_INTERNAL ? g_gptp.locked : s_ref_locked; }
int32_t mclk_ref_error_q8(void) { return s_err_q8_last; }

// 10 Hz: feed-forward = the reference's measured rate, plus a P term on the
// averaged phase error that pulls the talker's samples onto our integers in
// ~5 s. Holds the last rate when the reference goes away (holdover).
static void servo(void)
{
    if (s_source == MCLK_SRC_INTERNAL) { s_cmd_ppb = 0; s_ref_locked = g_gptp.locked; return; }
    int64_t sum; uint32_t n; int32_t ff; bool ffv; uint32_t ms;
    portENTER_CRITICAL(&s_ref_mux);
    sum = s_ref_err_q8_sum; n = s_ref_err_n; ff = s_ref_ppb; ffv = s_ref_ppb_valid; ms = s_ref_ms;
    s_ref_err_q8_sum = 0; s_ref_err_n = 0;
    portEXIT_CRITICAL(&s_ref_mux);
    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    if (!n || !ffv || now_ms - ms > 5000) { s_ref_locked = false; return; }   // holdover
    const int32_t err_q8 = (int32_t)(sum / (int64_t)n);
    s_err_q8_last = err_q8;
    // P: err frames -> err / (fs x 5 s) relative. err_q8 / 256 frames.
    const int64_t p = -(int64_t)err_q8 * 1000000000LL / ((int64_t)rate_hz() * 5 * 256);
    int64_t cmd = (int64_t)ff + p;
    if (cmd >  AP_MCLK_FF_PPB_MAX) cmd =  AP_MCLK_FF_PPB_MAX;
    if (cmd < -AP_MCLK_FF_PPB_MAX) cmd = -AP_MCLK_FF_PPB_MAX;
    s_cmd_ppb = (int32_t)cmd;
    s_ref_locked = err_q8 < 2 * 256 && err_q8 > -2 * 256;
}

// ---------------------------------------------------------------------------

esp_err_t mclk_init(uint32_t dma_depth_frames)
{
    g_mclk.dma_depth_frames = dma_depth_frames;
    nvs_handle_t h; uint32_t v;
    if (nvs_open(LAT_NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_u32(h, LAT_NVS_KEY, &v) == ESP_OK) s_cfg_us = v;
        nvs_close(h);
    }
    s_latency_us = effective_us();
    g_mclk.latency_frames = (uint32_t)((uint64_t)s_latency_us * rate_hz() / 1000000);
    return mclk_hw_init();
}

bool mclk_now_samples(uint64_t *out)
{
    eth_ts_time_t t;
    if (!g_gptp.have_master || !s_tl_valid) return false;
    if (eth_ts_get_time(&t) != ESP_OK) return false;
    uint32_t frac;
    return mclk_idx_of_ns((int64_t)t.seconds * 1000000000LL + t.nanoseconds, out, &frac);
}

static void apply_latency(void)
{
    uint32_t us = effective_us();
    if (us == s_latency_us) return;          // no re-anchor, no glitch
    s_latency_us = us;
    g_mclk.latency_frames = (uint32_t)((uint64_t)us * rate_hz() / 1000000);
    ESP_LOGI(TAG, "latency -> %u us (%u frames; configured %u, floor %u)",
             (unsigned)us, (unsigned)g_mclk.latency_frames,
             (unsigned)s_cfg_us, (unsigned)s_floor_us);
    mclk_anchor();
}

void mclk_set_latency_us(uint32_t us)
{
    if (us > AP_LATENCY_US_MAX) us = AP_LATENCY_US_MAX;
    if (us != s_cfg_us) {
        s_cfg_us = us;
        nvs_handle_t h;
        if (nvs_open(LAT_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
            nvs_set_u32(h, LAT_NVS_KEY, us);
            nvs_commit(h);
            nvs_close(h);
        }
    }
    apply_latency();
}

void mclk_set_latency_floor_us(uint32_t us) { s_floor_us = us; apply_latency(); }
uint32_t mclk_get_config_latency_us(void) { return s_cfg_us; }

void mclk_force_latency_us(uint32_t us)
{
    s_force_us = us;
    ESP_LOGW(TAG, "latency override %s %u us", us ? "ON" : "off", (unsigned)us);
    apply_latency();
}

uint32_t mclk_get_latency_us(void) { return s_latency_us; }

void mclk_anchor(void)
{
    uint64_t now;
    if (!jb_ready()) return;
    if (!g_gptp.have_master) return;
    if (!s_tl_valid) {
        eth_ts_time_t t;
        if (eth_ts_get_time(&t) != ESP_OK) return;
        tl_reset((int64_t)t.seconds * 1000000000LL + t.nanoseconds);
    }
    if (!mclk_now_samples(&now)) return;

    // The capture side reads the ring at now - latency.
    uint64_t playout = now - g_mclk.latency_frames + g_mclk.dma_depth_frames;
    jb_reset(playout);

    g_mclk.integral = 0;
    g_mclk.anchored = true;
    g_mclk.anchors++;
    s_last_ptp_steps = g_gptp.step_count;
    ESP_LOGI(TAG, "anchor #%u at sample %llu (latency %u frames)",
             (unsigned)g_mclk.anchors, (unsigned long long)playout,
             (unsigned)g_mclk.latency_frames);
}

void mclk_arm(bool on)
{
    g_mclk.armed = on;
    ESP_LOGI(TAG, "discipline %s", on ? "ARMED" : "disarmed");
}

bool mclk_is_armed(void) { return g_mclk.armed; }

void mclk_tick(void)
{
    if (!g_gptp.locked) return;           // gPTP is the base of the timeline

    // A gPTP phase step moved absolute time out from under the anchor: start
    // the timeline afresh (identity) and re-place the rings.
    if (g_gptp.step_count != s_last_ptp_steps) {
        ESP_LOGW(TAG, "gPTP stepped (%u -> %u) -- re-anchoring",
                 (unsigned)s_last_ptp_steps, (unsigned)g_gptp.step_count);
        portENTER_CRITICAL(&s_tl_mux); s_tl_valid = false; portEXIT_CRITICAL(&s_tl_mux);
        mclk_anchor();
        return;
    }
    if (!g_mclk.anchored) { mclk_anchor(); return; }
    servo();
    g_mclk.ppb_target = s_cmd_ppb;
    g_mclk.ppb_applied = s_tl_ppb;
    g_mclk.error_frames = s_err_q8_last / 256;
}

// ---------------------------------------------------------------------------
// FAST CLOCK for interrupt context (the USB packet hooks in audio_out.c).
//
// mclk_now_samples() reads the EMAC through the driver and is not for ISRs.
// Instead the audio task publishes, every 250 us, how far the sample timeline
// is ahead of esp_timer; an ISR then needs only esp_timer_get_time(). The two
// differ by the gPTP servo's correction and the timeline's rate (tens of
// ppm), which the 16-sample average of the offset tracks.
// ---------------------------------------------------------------------------
static portMUX_TYPE s_fast_mux = portMUX_INITIALIZER_UNLOCKED;
static int64_t s_fast_off_q8;       // (timeline samples - timer samples) << 8
static int64_t s_fast_pub_us;       // when it was last published
static int64_t s_fast_ref_ns;       // the gPTP time read then
static bool    s_fast_have;
static int     s_fast_persist;
uint32_t g_mclk_fast_skips, g_mclk_fast_jumps; int32_t g_mclk_fast_last_jump;

static inline int64_t timer_samples_q8(int64_t t_us)
{
    const int64_t hz = rate_hz();
    return (t_us / 1000000) * hz * 256 + (t_us % 1000000) * hz * 256 / 1000000;
}

void mclk_fast_publish(void)
{
    // THE PAIR IS READ WITH INTERRUPTS MASKED (USB16: read open and thrown
    // away when the USB interrupt landed in it, the clock went invalid in the
    // beat rhythm of the two clocks and the hooks dropped packets for ms).
    eth_ts_time_t t;
    if (!g_mclk.anchored || !g_gptp.have_master || !s_tl_valid) return;
    static portMUX_TYPE pair_mux = portMUX_INITIALIZER_UNLOCKED;
    portENTER_CRITICAL(&pair_mux);
    const int64_t t0 = esp_timer_get_time();
    const esp_err_t rd = eth_ts_get_time(&t);
    const int64_t t1 = esp_timer_get_time();
    portEXIT_CRITICAL(&pair_mux);
    if (rd != ESP_OK) return;
    if (t1 - t0 > 20) { g_mclk_fast_skips++; return; }
    const int64_t ns = (int64_t)t.seconds * 1000000000LL + t.nanoseconds;

    // The timeline's anchor moves here, with the servo's rate.
    tl_advance(ns, s_cmd_ppb);
    uint64_t idx; uint32_t frac;
    if (!mclk_idx_of_ns(ns, &idx, &frac)) return;
    const int64_t s_q8 = (int64_t)(idx << 8) + (frac >> 24);
    const int64_t off = s_q8 - timer_samples_q8((t0 + t1) / 2);
    portENTER_CRITICAL(&s_fast_mux);
    int64_t d = off - s_fast_off_q8;
    if (!s_fast_have) {
        s_fast_off_q8 = off;
    } else if (d > 256 * 8 || d < -256 * 8) {
        // A jump. ONE such reading is not a moved timeline (a read across
        // the second boundary is a second off): believe it after 8 readings.
        if (++s_fast_persist >= 8) {
            s_fast_off_q8 = off; s_fast_persist = 0;
            g_mclk_fast_jumps++; g_mclk_fast_last_jump = (int32_t)(d >> 8);
        } else {
            g_mclk_fast_skips++;
        }
    } else {
        s_fast_off_q8 += d / 16;
        s_fast_persist = 0;
    }
    s_fast_pub_us = t1;
    s_fast_ref_ns = ns;
    s_fast_have = true;
    portEXIT_CRITICAL(&s_fast_mux);
}

bool IRAM_ATTR mclk_fast_now_q8(int64_t *out)
{
    const int64_t t = esp_timer_get_time();
    portENTER_CRITICAL_SAFE(&s_fast_mux);
    const int64_t off = s_fast_off_q8, pub = s_fast_pub_us;
    const bool have = s_fast_have;
    portEXIT_CRITICAL_SAFE(&s_fast_mux);
    if (!have || t - pub > 100000) return false;
    *out = off + timer_samples_q8(t);
    return true;
}

// gPTP time to within ~250 us, without touching the EMAC: for extending the
// 32-bit AVTP timestamps (avtp_rx.c). False if nothing was published lately.
bool IRAM_ATTR mclk_ref_ns(int64_t *out)
{
    const int64_t t = esp_timer_get_time();
    portENTER_CRITICAL_SAFE(&s_fast_mux);
    const int64_t ref = s_fast_ref_ns, pub = s_fast_pub_us;
    const bool have = s_fast_have;
    portEXIT_CRITICAL_SAFE(&s_fast_mux);
    if (!have || t - pub > 100000) return false;
    *out = ref + (t - pub) * 1000;
    return true;
}
