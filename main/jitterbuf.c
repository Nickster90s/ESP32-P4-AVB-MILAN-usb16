#include "jitterbuf.h"
#include "avb_util.h"
#include "rate.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <assert.h>
#include "esp_heap_caps.h"
#include "esp_attr.h"

#define FRAME_BYTES (AP_NCH * 4)          // S32_LE, as the USB side wants it

// 2048 frames x 16 ch x 4 bytes = 128 KiB of internal SRAM.
// On the heap: it does not fit the linker's .bss region next to TinyUSB's FIFOs.
static uint8_t (*s_ring)[FRAME_BYTES];
#define RING_BYTES ((size_t)AP_RING_FRAMES * FRAME_BYTES)

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile int64_t  s_play;   // absolute index of the next frame the pump takes
static bool     s_anchored;
static uint64_t s_rx_head;
static jb_stats_t s_st;
static volatile bool s_mute;

// Volume belongs to the host on a USB interface; only mute is kept (the web
// page mutes during a firmware update).
void jb_set_gain_db(int db) { (void)db; }
int  jb_get_gain_db(void) { return 0; }
void jb_set_mute(bool on) { s_mute = on; }
bool jb_get_mute(void) { return s_mute; }
uint32_t jb_take_isr_max_us(void) { return 0; }

void jb_init(void)
{
    s_ring = heap_caps_calloc(1, RING_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    assert(s_ring);
    memset(&s_st, 0, sizeof(s_st));
    s_rx_head = 0;
}

bool jb_ready(void) { return true; }

void jb_reset(uint64_t playout_idx)
{
    portENTER_CRITICAL(&s_mux);
    s_play = (int64_t)playout_idx;
    s_rx_head = playout_idx;
    s_anchored = true;
    portEXIT_CRITICAL(&s_mux);
    memset(s_ring, 0, RING_BYTES);
}

uint64_t jb_playout_idx(void)
{
    portENTER_CRITICAL_SAFE(&s_mux);
    int64_t v = s_play;
    portEXIT_CRITICAL_SAFE(&s_mux);
    return (uint64_t)v;
}

uint64_t jb_rx_head(void)
{
    portENTER_CRITICAL(&s_mux);
    uint64_t v = s_rx_head;
    portEXIT_CRITICAL(&s_mux);
    return v;
}

// Move the read position. Called from the USB interrupt, so it must be short:
// stepping BACK re-reads slots that were zeroed when read (silence); stepping
// FORWARD skips slots that may hold audio written for them, which would come
// round again a ring later -- only those are cleared. Only a jump of half the
// ring or more clears it all.
void IRAM_ATTR jb_step_playout(int64_t delta_frames)
{
    portENTER_CRITICAL_SAFE(&s_mux);
    const int64_t from = s_play;
    s_play += delta_frames;
    s_st.playout_steps++;
    portEXIT_CRITICAL_SAFE(&s_mux);
    if (delta_frames <= 0) return;
    if (delta_frames >= AP_RING_FRAMES / 2) { memset(s_ring, 0, RING_BYTES); return; }
    for (int64_t i = from; i < from + delta_frames; i++)
        memset(s_ring[(uint64_t)i & AP_RING_MASK], 0, FRAME_BYTES);
}

int64_t IRAM_ATTR jb_play_peek(void)
{
    int64_t a;
    do { a = s_play; } while (a != s_play);      // one writer: two equal readings are a whole value
    return a;
}

// AAF (and AM824), STRAIGHT FROM THE ETHERNET DMA BUFFER (eth_ts.c, avtp_rx.c).
//
// AAF samples are 32-bit big endian. They start 24 bytes after the AVTP
// header, which sits at byte 14 or 18 of the frame, so every sample starts at
// byte 2 of a word: sample b0 b1 b2 b3 (b0 = MSB) is the top half of word k
// and the bottom half of word k+1:
//
//     word k   = [ x  x  b0 b1 ]  (bytes 0..3 of the word, little-endian load)
//     word k+1 = [ b2 b3 y  y  ]
//
// The ring (USB, S32_LE) wants b3 b2 b1 b0: all 32 bits go through.
// AM824 (IEC 61883-6) quadlets are [label s0 | s1 s2] (8 bytes further on, the
// CIP header): 24 bits, stored with a zero low byte. `wd` points at word k of
// the first sample; each word is loaded exactly once (non-cached memory: every
// load is a bus access). `nch_wire` channels per frame on the wire, the first
// `nch_use` go to ring channels ch0.. . Returns false if the packet was
// dropped whole (late / future).
bool IRAM_ATTR jb_write_aaf_words(uint64_t first_idx, uint32_t nframes, uint32_t nch_wire,
                                  uint32_t ch0, uint32_t nch_use, const volatile uint32_t *wd,
                                  uint32_t *peaks, bool am824)
{
    if (!s_anchored || !nframes || !nch_wire) return false;
    const int64_t read_a = jb_play_peek();
    const int64_t ahead = (int64_t)first_idx - read_a;
    if (ahead + (int64_t)nframes <= 0) { s_st.pkt_late++; return false; }
    if (ahead + (int64_t)nframes > AP_FUTURE_GUARD_FRAMES) { s_st.pkt_future++; return false; }
    if (ch0 + nch_use > AP_NCH) nch_use = ch0 < AP_NCH ? AP_NCH - ch0 : 0;

    uint32_t a = *wd++;
    for (uint32_t f = 0; f < nframes; f++) {
        const int64_t ix = (int64_t)first_idx + f;
        if (ix < read_a) {                          // already read: skip, keep the carry word
            s_st.frames_part_late++;
            wd += nch_wire;
            a = wd[-1];
            continue;
        }
        uint32_t *row = (uint32_t *)s_ring[(uint64_t)ix & AP_RING_MASK] + ch0;
        for (uint32_t c = 0; c < nch_wire; c++) {
            const uint32_t b = *wd++;
            if (c < nch_use) {
                uint32_t v;
                if (am824) v = (a >> 24) << 24 | (b & 0xff) << 16 | (b & 0xff00);            // s0 s1 s2 0
                else       v = (a >> 16 & 0xff) << 24 | (a >> 24) << 16 | (b & 0xff) << 8 | (b >> 8 & 0xff);
                row[c] = v;
                if (peaks && f == 0) {
                    const int32_t sv = (int32_t)v >> 8;
                    const uint32_t m = (uint32_t)(sv < 0 ? -sv : sv);
                    if (m > peaks[c]) peaks[c] = m;
                }
            }
            a = b;
        }
    }

    const uint64_t end = first_idx + nframes;
    if ((int64_t)end - (int64_t)s_rx_head > 0) s_rx_head = end;
    s_st.pkt_written++;
    return true;
}

// LOCAL LOOPBACK (avtp_tx.c, bench): a packet we send, written where a
// listener would play it. `be32` is `nframes` x `nch` 32-bit big-endian
// samples (the AAF payload), into ring channels ch0.. .
bool jb_write_be32(uint64_t first_idx, uint32_t nframes, uint32_t ch0, uint32_t nch, const uint8_t *be32)
{
    if (!s_anchored || ch0 + nch > AP_NCH) return false;
    const int64_t read_a = jb_play_peek();
    const int64_t ahead = (int64_t)first_idx - read_a;
    if (ahead + (int64_t)nframes <= 0) { s_st.pkt_late++; return false; }
    if (ahead + (int64_t)nframes > AP_FUTURE_GUARD_FRAMES) { s_st.pkt_future++; return false; }
    const uint32_t *src = (const uint32_t *)be32;
    for (uint32_t f = 0; f < nframes; f++, src += nch) {
        const int64_t ix = (int64_t)first_idx + f;
        if (ix < read_a) { s_st.frames_part_late++; continue; }
        uint32_t *row = (uint32_t *)s_ring[(uint64_t)ix & AP_RING_MASK] + ch0;
        for (uint32_t c = 0; c < nch; c++) row[c] = __builtin_bswap32(src[c]);
    }
    const uint64_t end = first_idx + nframes;
    if ((int64_t)end - (int64_t)s_rx_head > 0) s_rx_head = end;
    s_st.pkt_written++;
    return true;
}

void IRAM_ATTR jb_read(uint8_t *le32, uint32_t nframes, uint32_t *peaks)
{
    // Called from the audio task OR from the USB interrupt (never both at
    // once: audio_out.c hands over on the capture stream's state).
    portENTER_CRITICAL_SAFE(&s_mux);
    const int64_t from = s_play;
    const int64_t head = (int64_t)s_rx_head;
    s_play = from + nframes;                     // writers now skip this span
    if (head < from + (int64_t)nframes)
        s_st.frames_underrun += (uint32_t)(from + nframes - (head > from ? head : from));
    portEXIT_CRITICAL_SAFE(&s_mux);

    uint32_t done = 0;
    while (done < nframes) {
        uint32_t at = (uint32_t)((uint64_t)(from + done) & AP_RING_MASK);
        uint32_t run = AP_RING_FRAMES - at;
        if (run > nframes - done) run = nframes - done;
        memcpy(le32 + (size_t)done * FRAME_BYTES, s_ring[at], (size_t)run * FRAME_BYTES);
        memset(s_ring[at], 0, (size_t)run * FRAME_BYTES);
        done += run;
    }

    if (peaks) {
        const int32_t *p = (const int32_t *)le32;
        for (uint32_t f = 0; f < nframes; f++) {
            for (int c = 0; c < AP_NCH; c++, p++) {
                const int32_t v = *p >> 8;
                const uint32_t a = (uint32_t)(v < 0 ? -v : v);
                if (a > peaks[c]) peaks[c] = a;
            }
        }
    }
    if (s_mute) memset(le32, 0, (size_t)nframes * FRAME_BYTES);
}

void jb_get_stats(jb_stats_t *out)
{
    portENTER_CRITICAL(&s_mux);
    *out = s_st;
    out->rx_head     = s_rx_head;
    out->playout_idx = (uint64_t)s_play;
    portEXIT_CRITICAL(&s_mux);
    out->level_frames = (int32_t)((int64_t)out->rx_head - (int64_t)out->playout_idx);
}
