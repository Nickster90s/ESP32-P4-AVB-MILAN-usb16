#include "eth_ts.h"
#include "hal/emac_ll.h"
#include "esp_timer.h"
#include "app_config.h"
#include "avb_util.h"
#include "esp_cpu.h"
#include "esp_rom_sys.h"
#include "esp_eth.h"
#include "esp_eth_driver.h"
#include "esp_event.h"
#include "esp_log.h"
#include "freertos/task.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_mac.h"
#include "soc/soc_caps.h"
#if SOC_EMAC_IEEE1588V2_SUPPORTED
#include "soc/emac_ptp_struct.h"
#endif
#include "lwip/ip4_addr.h"
#include "lwip/sockets.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

static const char *TAG = "eth_ts";

static esp_eth_handle_t  s_eth;
static esp_eth_mac_t    *s_mac;
static esp_eth_phy_t    *s_phy;
static esp_netif_t      *s_netif;
static uint8_t           s_our_mac[6];
static volatile bool     s_link_up;
static volatile uint32_t s_link_changes;
static int32_t           s_rate_ppb;

// ---------------------------------------------------------------------------
// RX path
// ---------------------------------------------------------------------------
//
// AVB is layer 2 end to end. Two ways in:
//
//   1. ZERO-COPY PEEK (components/esp_eth, "N-Series USB16 PATCH"): the driver
//      shows us each frame in its DMA buffer, through the NON-CACHED alias,
//      before copying it. AAF audio (16 000 packets/s at 2 x 8000) is decoded
//      from there straight into the receive ring and never copied, allocated
//      or queued (avtp_rx.c). Everything else returns false and is copied.
//   2. The input hook, for every other frame, WITH its hardware timestamp:
//      gPTP, CRF, AVDECC, MSRP/MVRP and MAAP go to the L2 callback (avb.c);
//      IP and ARP go to lwIP through the net_in task.

static int32_t s_rx_lat_ns = AP_TS_RX_LATENCY_NS;
static int32_t s_tx_lat_ns = AP_TS_TX_LATENCY_NS;
static eth_ts_l2_cb_t s_l2_cb;

static void ts_shift(eth_ts_time_t *t, int32_t delta_ns)
{
    int64_t ns = eth_ts_to_ns(t) + delta_ns;
    if (ns < 0) ns = 0;
    t->seconds     = (uint32_t)(ns / 1000000000LL);
    t->nanoseconds = (uint32_t)(ns % 1000000000LL);
}

static volatile uint32_t s_rx_frames;      // every frame the EMAC delivered
uint32_t eth_ts_rx_frames(void) { return s_rx_frames; }
static uint32_t s_rx_kicks, s_rx_restarts, s_phy_resets;
static uint32_t s_rx_dma_state, s_rx_missed, s_rx_fifo_ovf;

extern bool (*g_emac_rx_peek_cb)(const uint8_t *frame, uint32_t len);

uint16_t g_rx_gaps[16]; uint32_t g_rx_gap_i;

static eth_ts_aaf_cb_t s_aaf_cb;

static bool aaf_peek(const uint8_t *frame, uint32_t len)
{
    if (len < 14 + 24 || len > 1600) return false;
    // Bytes 12..15 in one non-cached load: the EtherType, or the VLAN TPID.
    const volatile uint32_t *w = (const volatile uint32_t *)frame;
    const uint32_t w3 = w[3];
    uint32_t h;
    // Subtype 0x02 (AAF) or 0x00 (IEC 61883-6 / AM824, legacy AVB), cd = 0.
    if ((w3 & 0xffff) == 0x0081) {                       // 81 00: 802.1Q tag (class A streams)
        const uint32_t w4 = w[4];
        if ((w4 & 0xffff) != 0xF022 || (((w4 >> 16) & 0xff) != 0x02 && ((w4 >> 16) & 0xff) != 0x00)) return false;
        h = 18;
    } else if ((w3 & 0xffffff) == 0x02F022 || (w3 & 0xffffff) == 0x00F022) {   // untagged
        h = 14;
    } else {
        return false;
    }
    s_rx_frames++;
    {   // frame spacing as this task gets to them (late-packet diagnosis): cycle counter, not esp_timer
        static uint32_t prev;
        const uint32_t c = esp_cpu_get_cycle_count();
        const uint32_t g = (c - prev) / esp_rom_get_cpu_ticks_per_us(); prev = c;
        g_rx_gaps[g_rx_gap_i++ & 15] = (uint16_t)(g > 65535 ? 65535 : g);
    }
    extern uint32_t g_rx_kind[5];
    g_rx_kind[4]++;
    if (s_aaf_cb) s_aaf_cb(w, len, h);
    return true;                                         // AAF never goes to lwIP
}

typedef struct { uint8_t *buf; uint32_t len; } net_in_t;
static QueueHandle_t s_net_in_q;
static uint32_t s_net_in_dropped, s_net_in_max_us;
static bool (*s_ip_tap)(const uint8_t *f, uint32_t len);
void eth_ts_register_ip_tap(bool (*tap)(const uint8_t *f, uint32_t len)) { s_ip_tap = tap; }

// A frame for lwIP from elsewhere than the wire (the USB network adapter).
bool eth_ts_stack_inject(const uint8_t *f, uint32_t len)
{
    uint8_t *b = malloc(len);
    if (!b) return false;
    memcpy(b, f, len);
    const net_in_t m = { b, len };
    if (xQueueSend(s_net_in_q, &m, 0) != pdTRUE) { free(b); s_net_in_dropped++; return false; }
    return true;
}

// Frames by kind (console 's'): IPv4, ARP, VLAN-tagged, other non-IP, AAF by peek.
uint32_t g_rx_kind[5];
uint8_t  g_rx_last_other[20];

static esp_err_t stack_input_info(esp_eth_handle_t eth, uint8_t *buffer,
                                  uint32_t length, void *priv, void *info)
{
    (void)eth; (void)priv;
    s_rx_frames++;
    if (length >= 14) {
        const uint16_t et = (uint16_t)(buffer[12] << 8 | buffer[13]);
        g_rx_kind[et == 0x0800 ? 0 : et == 0x0806 ? 1 : et == 0x8100 ? 2 : 3]++;
        if (et == 0x8100) memcpy(g_rx_last_other, buffer, 20);
        if (et != 0x0800 && et != 0x0806 && s_l2_cb) {
            // IDF 5.5: `info` is an eth_mac_time_t*; 0 s / 0 ns means "no stamp".
            eth_ts_time_t ts, *pts = NULL;
            const eth_mac_time_t *t = (const eth_mac_time_t *)info;
            if (t && (t->seconds || t->nanoseconds)) {
                ts.seconds = t->seconds; ts.nanoseconds = t->nanoseconds;
                ts_shift(&ts, -s_rx_lat_ns);
                pts = &ts;
            }
            if (s_l2_cb(buffer, length, pts)) { free(buffer); return ESP_OK; }
        }
    }
    // The USB network adapter's computer: its copy of ARP / IPv4 it should
    // see; true = addressed to it alone, not to lwIP.
    if (s_ip_tap && length >= 14 && s_ip_tap(buffer, length)) { free(buffer); return ESP_OK; }
    // NOT esp_netif_receive() FROM HERE. That allocates a pbuf under lwIP's
    // pool mutex, shared with every socket user; a priority-5 holder on core 1
    // blocked this task until it got to run (USB16, 2026-12-02: audio frames
    // behind it arrived 0.5 ms late). The frame goes to a low-priority task.
    const net_in_t m = { buffer, length };
    if (xQueueSend(s_net_in_q, &m, 0) != pdTRUE) { free(buffer); s_net_in_dropped++; }
    return ESP_OK;
}

static void net_in_task(void *arg)
{
    (void)arg;
    net_in_t m;
    for (;;) {
        if (xQueueReceive(s_net_in_q, &m, portMAX_DELAY) != pdTRUE) continue;
        const int64_t t0 = esp_timer_get_time();
        esp_netif_receive(s_netif, m.buf, m.len, NULL);         // takes ownership of the buffer
        const uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);
        if (dt > s_net_in_max_us) s_net_in_max_us = dt;
    }
}

uint32_t eth_ts_net_in_dropped(void) { return s_net_in_dropped; }
uint32_t eth_ts_net_in_take_max_us(void) { const uint32_t v = s_net_in_max_us; s_net_in_max_us = 0; return v; }

// ---------------------------------------------------------------------------
// Events
// ---------------------------------------------------------------------------

void eth_ts_log_eee(void);

static void eth_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg; (void)base; (void)data;
    switch (id) {
    case ETHERNET_EVENT_CONNECTED:
        s_link_up = true;
        s_link_changes++;
        ESP_LOGI(TAG, "link up");
        eth_ts_log_eee();
        break;
    case ETHERNET_EVENT_DISCONNECTED:
        s_link_up = false;
        s_link_changes++;
        ESP_LOGW(TAG, "link down");
        break;
    default: break;
    }
}

// ---------------------------------------------------------------------------
// Init
// ---------------------------------------------------------------------------

// HOLD, don't FLUSH, a frame that finds no free RX descriptor.
//
// IDF enables flushing (emac_hal_init_dma_default). A flow start makes the
// transmitter burst at line rate; 64 descriptors fill in ~1.6 ms whatever the
// CPU does, and a PTP Sync in the FIFO at that moment -- a TIMESTAMPED frame
// -- hung the MTL RX read controller in "reading frame status / timestamp"
// with the FIFO full (EMACDEBUG 0x340): receive dead until a reboot. Seen at
// every flow start once 96 kHz ran 6000 DMA blocks/s. With flushing disabled
// the frame waits in the FIFO for a descriptor (the driver issues a receive
// poll demand as it returns them) and newer frames overflow at the FIFO
// instead -- a counted, recoverable drop.
#include "soc/emac_dma_struct.h"
static uint32_t s_riwt_readback;
uint32_t eth_ts_riwt(void) { return s_riwt_readback; }

static void rx_hold_not_flush(void)
{
    EMAC_DMA.dmaoperation_mode.dis_flush_recv_frames = 1;

    // TRANSMIT: BUFFER THE WHOLE FRAME BEFORE SENDING IT (USB16).
    //
    // IDF starts a frame onto the wire once 64 bytes are in the transmit FIFO
    // (store-and-forward off, threshold 64) and counts on the DMA delivering
    // the rest in time. The receive and transmit DMAs share the bus 1:1, so
    // with 24 000 audio frames/s arriving the transmit side came up short
    // mid-frame: the frame was cut off, transmission stopped until the next
    // send, and the 20-descriptor ring backed up. Measured 2026-12-01: 17 % of
    // transmit attempts refused ("no free descriptor") from the second the
    // receive flows started, 0 before; a Prodigy heard it as dropouts.
    // Whole-frame buffering makes the wire independent of the DMA's timing;
    // the threshold is raised too, in case a frame is larger than the FIFO.
    EMAC_DMA.dmaoperation_mode.tx_thresh_ctrl = 3;      // 256 bytes
    EMAC_DMA.dmaoperation_mode.tx_str_fwd = 1;

    // RECEIVE INTERRUPT WATCHDOG (USB16): with "disable interrupt on
    // completion" set on 7 descriptors in 8 (components/esp_eth), a received
    // frame raises the receive interrupt after this long instead of at once.
    // Units of 256 system-clock cycles; 88 is ~125 us if that clock is
    // 180 MHz. Hardware timestamps are taken in the descriptor, so PTP does
    // not see the delay; audio sees up to one period more latency.
    EMAC_DMA.dmarintwdtimer.val = 44;    // ~62 us: 88 (~125 us) made a 0.5 ms receive latency too tight
    s_riwt_readback = EMAC_DMA.dmarintwdtimer.val;
}

esp_err_t eth_ts_init(void)
{
    eth_mac_config_t mac_cfg = ETH_MAC_DEFAULT_CONFIG();
    // EMAC RECEIVE TASK ABOVE EVERYTHING ON ITS CORE. IDF's default is 15, unpinned --
    // below the I2S (23), audio RX (22) and PTP (21) tasks on core 0. Starved
    // during a burst (two flows overlapping in a make-before-break repatch),
    // the RX DMA ran out of descriptors and suspended, and since IDF wakes
    // this task only on "frame received", receive never restarted: bench, RX
    // dead for good while TX (heartbeats) carried on. It only copies frames
    // out; running it first costs nothing.
    // One below the audio task on core 1 (app_config.h, AP_PRIO_TX).
    mac_cfg.rx_task_prio = AP_PRIO_EMAC_RX;
    // PINNED (USB16). Without this flag the receive task is free to run on
    // either core, and at priority 24 it displaces the audio task (23) on
    // core 1 whenever core 0 is briefly busy: the audio task was seen overdue
    // by up to 1 ms with emac_rx as the task running on core 1 at that moment.
    // The driver pins to the core that creates it; eth_ts_init() runs in
    // app_main, on core 0.
    mac_cfg.flags |= ETH_MAC_FLAG_PIN_TO_CORE;
    eth_phy_config_t phy_cfg = ETH_PHY_DEFAULT_CONFIG();
    phy_cfg.phy_addr    = AP_ETH_PHY_ADDR;
    phy_cfg.reset_gpio_num = AP_PIN_ETH_PHY_RST;

    eth_esp32_emac_config_t esp32_cfg = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    esp32_cfg.smi_gpio.mdc_num  = AP_PIN_ETH_MDC;
    esp32_cfg.smi_gpio.mdio_num = AP_PIN_ETH_MDIO;
    // EXTERNAL 50 MHz into GPIO50. If this were EMAC_CLK_OUT the RMII clock
    // would be generated from the internal APLL, the APLL would be unavailable
    // as the media clock, and mclk_hw.c would have nothing to trim. The
    // Waveshare ESP32-P4-ETH wires an external oscillator, which is why this
    // design is possible on this board.
    esp32_cfg.clock_config.rmii.clock_mode = EMAC_CLK_EXT_IN;
    // On the P4 this is set here, not in Kconfig: CONFIG_ETH_RMII_CLK_* is
    // ESP32-only in IDF 5.5 and silently absent on this target.
    esp32_cfg.clock_config.rmii.clock_gpio = (emac_rmii_clock_gpio_t)AP_PIN_ETH_REF_CLK;

    s_mac = esp_eth_mac_new_esp32(&esp32_cfg, &mac_cfg);
    if (!s_mac) return ESP_FAIL;
    s_phy = esp_eth_phy_new_ip101(&phy_cfg);
    if (!s_phy) return ESP_FAIL;

    esp_eth_config_t cfg = ETH_DEFAULT_CONFIG(s_mac, s_phy);
    ESP_ERROR_CHECK(esp_eth_driver_install(&cfg, &s_eth));

    ESP_ERROR_CHECK(esp_read_mac(s_our_mac, ESP_MAC_ETH));
    ESP_ERROR_CHECK(esp_eth_ioctl(s_eth, ETH_CMD_S_MAC_ADDR, s_our_mac));

    // --- IEEE 1588 ---------------------------------------------------------
    //
    // IDF 5.5 has no Kconfig switch for this; the capability is
    // SOC_EMAC_IEEE1588V2_SUPPORTED and the API is esp_eth_ioctl().
    //
    // Stamping ALL frames is the part that matters for AoIP. IDF's
    // emac_hal_ptp_start() enables only PTP-over-Ethernet (L2) and PTPv2
    // parsing, and never sets en_proc_ptp_ipv4_udp or en_ts4all -- so as
    // shipped, PTPv1 over UDP 319/320 is never stamped and every Sync would
    // land in ptp_no_hw_ts. IDF exposes no ioctl for it, so we set TSENALL in
    // the register directly, after the driver has finished its own setup.
#if SOC_EMAC_IEEE1588V2_SUPPORTED
    {
        bool on = true;
        esp_err_t err = esp_eth_ioctl(s_eth, ETH_MAC_ESP_CMD_PTP_ENABLE, &on);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "PTP timestamping unavailable (%s). Without hardware "
                          "timestamps this device cannot hold a media clock.",
                     esp_err_to_name(err));
            return err;
        }
        // Stamp ONLY the gPTP event messages, NOT every frame.
        //
        // The AVB receiver set en_ts4all. On the AoIP bridge that mode hung
        // the MTL RX FIFO read controller in "reading frame status /
        // timestamp" under bursts (EMACDEBUG 0x340: receive dead, only a
        // reboot recovers), and this bridge takes 16 000 audio frames/s.
        // 802.1AS needs stamps on Sync (we are slave) and on Pdelay_Req /
        // Pdelay_Resp (we measure the link and answer the bridge's
        // measurement): PTP over Ethernet, v2 format, SNAPTYPSEL = 01 with
        // TSEVNTENA = 1 and TSMSTRENA = 0 selects exactly those three
        // (Synopsys GMAC, "Timestamp snapshot dependency on register bits").
        typeof(EMAC_PTP.timestamp_ctrl) tc = EMAC_PTP.timestamp_ctrl;
        tc.en_ts4all                    = 0;
        tc.en_ptp_pkg_proc_ver2_fmt     = 1;
        tc.en_proc_ptp_ether_frm        = 1;
        tc.en_proc_ptp_ipv6_udp         = 0;
        tc.en_proc_ptp_ipv4_udp         = 0;
        tc.en_ts_snap_event_msg         = 1;
        tc.en_snap_msg_relevant_master  = 0;
        tc.sel_snap_type                = 1;
        EMAC_PTP.timestamp_ctrl = tc;
        ESP_LOGI(TAG, "IEEE 1588 timestamping: gPTP Sync, Pdelay_Req, Pdelay_Resp");
    }
#else
#error "This target's EMAC has no IEEE 1588 unit -- a software timestamp is not good enough for a media clock."
#endif

    // 802.3x flow control: OFF.
    //
    // It was on, because the AES67 work on this chip measured multicast frame
    // loss without it. But with IDF's hardware flow control the MAC sends
    // PAUSE whenever its RX FIFO fills, and a receive stall during a burst
    // (flow changes: two flows overlapping, a flow stopped while packets are
    // still in flight) became a DEADLOCK: the MAC kept pausing the switch, the
    // switch forwarded nothing to this port, nothing drained the FIFO. On the
    // bench every patch change could kill receive for good -- transmit still
    // working, and no EMAC or PHY reset on our side recovering it. Without
    // flow control an overload drops frames instead, which the jitter buffer
    // and the flow liveness check handle.
    bool fc = false;
    esp_eth_ioctl(s_eth, ETH_CMD_S_FLOW_CTRL, &fc);
    rx_hold_not_flush();

    esp_netif_config_t netif_cfg = ESP_NETIF_DEFAULT_ETH();
    s_netif = esp_netif_new(&netif_cfg);
    ESP_ERROR_CHECK(esp_netif_attach(s_netif, esp_eth_new_netif_glue(s_eth)));

    s_net_in_q = xQueueCreate(64, sizeof(net_in_t));
    xTaskCreatePinnedToCore(net_in_task, "net_in", 4096, NULL, AP_PRIO_NET_IN, NULL, AP_CORE_AUDIO);
    // Take over the input path so PTP frames can be seen with their timestamps.
    ESP_ERROR_CHECK(esp_eth_update_input_path_info(s_eth, stack_input_info, s_netif));

    ESP_ERROR_CHECK(esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID,
                                               eth_event_handler, NULL));
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// ENERGY-EFFICIENT ETHERNET OFF.
//
// With EEE (802.3az) the link drops into low-power idle between frames and the
// next frame pays a ~30 us wake-up. On a link carrying only PTP that is every
// Sync; once audio flows at 1500 pps the link never sleeps and the penalty
// vanishes. Bench trace: t2 - t1 fell by 36 us the moment the flow came up,
// the boot-time path delay (39 us, measured idle) no longer matched, lock was
// lost -- and before the servo fix, the kick from it froze the servo into the
// "71 s step". A PTP slave wants a link whose delay does not depend on load.
//
// MMD 7 register 60 is our EEE advertisement; 61 is the partner's. Clause-22
// indirect access through registers 13 (control) and 14 (address/data).
// ---------------------------------------------------------------------------

static esp_err_t phy_rd(uint32_t reg, uint32_t *v)
{
    esp_eth_phy_reg_rw_data_t d = { .reg_addr = reg, .reg_value_p = v };
    return esp_eth_ioctl(s_eth, ETH_CMD_READ_PHY_REG, &d);
}
static esp_err_t phy_wr(uint32_t reg, uint32_t v)
{
    esp_eth_phy_reg_rw_data_t d = { .reg_addr = reg, .reg_value_p = &v };
    return esp_eth_ioctl(s_eth, ETH_CMD_WRITE_PHY_REG, &d);
}
static esp_err_t mmd_rd(uint16_t dev, uint16_t reg, uint32_t *v)
{
    phy_wr(13, dev); phy_wr(14, reg); phy_wr(13, 0x4000 | dev);
    return phy_rd(14, v);
}
static esp_err_t mmd_wr(uint16_t dev, uint16_t reg, uint16_t v)
{
    phy_wr(13, dev); phy_wr(14, reg); phy_wr(13, 0x4000 | dev);
    return phy_wr(14, v);
}

static void eee_disable(void)
{
    uint32_t adv = 0xFFFF, lp = 0xFFFF;
    mmd_rd(7, 60, &adv);
    mmd_rd(7, 61, &lp);
    mmd_wr(7, 60, 0);
    uint32_t now = 0xFFFF;
    mmd_rd(7, 60, &now);
    ESP_LOGI(TAG, "EEE advert 0x%04x -> 0x%04x (partner last 0x%04x)",
             (unsigned)adv, (unsigned)now, (unsigned)lp);
}

// ---------------------------------------------------------------------------
// RECEIVE WATCHDOG. PTP alone brings ~8 frames/s, so a second with none while
// the link is up means receive has stalled. First try a KICK: wake IDF's
// emac_rx task so it drains whatever descriptors it is sitting on, and poke
// the DMA's receive-poll register so a suspended DMA looks again. If that
// does not bring frames back, restart the EMAC (which also drops and
// re-acquires the IP -- ~10 s -- but beats a dead device).
// ---------------------------------------------------------------------------
#include "soc/emac_dma_struct.h"
#include "soc/emac_mac_struct.h"

#include "esp_attr.h"
#include "esp_system.h"
// Survives the reboot it counts (not zeroed at a software reset).
static RTC_NOINIT_ATTR uint32_t s_fifo_hang_reboots;
static RTC_NOINIT_ATTR uint32_t s_fifo_hang_magic;
uint32_t eth_ts_fifo_hang_reboots(void) { return s_fifo_hang_reboots; }

static void rx_watchdog_task(void *arg)
{
    (void)arg;
    if (s_fifo_hang_magic != 0x46494630u) { s_fifo_hang_magic = 0x46494630u; s_fifo_hang_reboots = 0; }
    uint32_t last = s_rx_frames;
    int idle_ms = 0;
    bool quiet = false;
    TaskHandle_t emac_rx = NULL;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(250));
        uint32_t now = s_rx_frames;
        if (now != last || !s_link_up) { last = now; idle_ms = 0; quiet = false; continue; }
        idle_ms += 250;
        if (idle_ms == 1000) {
            // What does the MAC see? RX DMA state + frames it had to drop.
            uint32_t st = EMAC_DMA.dmastatus.recv_proc_state;
            uint32_t mf = EMAC_DMA.dmamissedfr.missed_fc;       // read clears
            uint32_t of = EMAC_DMA.dmamissedfr.overflow_fc;
            s_rx_dma_state = st; s_rx_missed += mf; s_rx_fifo_ovf += of;
            ESP_LOGW(TAG, "RX idle 1 s: dma state %u (3 wait, 4 SUSPENDED no-desc), "
                          "missed %u, fifo overflow %u", (unsigned)st, (unsigned)mf, (unsigned)of);
            // QUIET, NOT STUCK: DMA waiting for a frame and nothing dropped
            // means nothing arrived. That is normal right after a link comes
            // back -- no PTP until the join, a switch port still learning --
            // and an EMAC restart then only made it worse: esp_eth_stop()
            // takes the netif down, lwIP frees every IGMP group and mDNS
            // stops, so the board stayed deaf and invisible (bench,
            // 2026-10-10: audio gone after a cable pull, some pulls only).
            quiet = (st == 3 && mf == 0 && of == 0);
        }
        if (quiet && idle_ms > 2000) {
            if (idle_ms == 2250) ESP_LOGW(TAG, "RX quiet but healthy (DMA waiting, nothing dropped) -- no restart");
            continue;
        }
        if (idle_ms == 1000 || idle_ms == 2000) {
            if (!emac_rx) emac_rx = xTaskGetHandle("emac_rx");
            if (emac_rx) xTaskNotifyGive(emac_rx);
            EMAC_DMA.dmarxpolldemand = 1;
            s_rx_kicks++;
            ESP_LOGW(TAG, "no RX for %d ms -- kicked emac_rx (#%u)", idle_ms,
                     (unsigned)s_rx_kicks);
        } else if (idle_ms == 3000 && EMAC_MAC.emacdebug.mtlrfrcs == 2 &&
                   EMAC_MAC.emacdebug.mtlrffls == 3) {
            // THE RX FIFO HANG: read controller stuck on a frame's status /
            // timestamp, FIFO full (EMACDEBUG 0x340). Neither esp_eth_stop/
            // start nor a PHY reset clears it -- measured, 19 restarts in a
            // row -- only a MAC software reset does, and that is a reboot's
            // worth of state (PTP clock, filters, flows). So reboot: audio
            // is back in ~25 s instead of never.
            s_fifo_hang_reboots++;
            ESP_LOGE(TAG, "RX FIFO hang (EMACDEBUG %08x) -- rebooting (#%u)",
                     (unsigned)EMAC_MAC.emacdebug.val, (unsigned)s_fifo_hang_reboots);
            vTaskDelay(pdMS_TO_TICKS(100));
            eth_ts_reboot();
        } else if (idle_ms == 4000) {
            s_rx_restarts++;
            ESP_LOGE(TAG, "RX still dead -- restarting EMAC (#%u)", (unsigned)s_rx_restarts);
            esp_eth_stop(s_eth);
            esp_eth_start(s_eth);
            rx_hold_not_flush();
        } else if (idle_ms >= 8000) {
            // Even an EMAC restart did not help: the silence is below the MAC.
            // Soft-reset the PHY (BMCR bit 15), put EEE back off, renegotiate.
            s_phy_resets++;
            ESP_LOGE(TAG, "RX dead after EMAC restart -- PHY soft reset (#%u)",
                     (unsigned)s_phy_resets);
            phy_wr(0, 0x8000);
            vTaskDelay(pdMS_TO_TICKS(50));
            mmd_wr(7, 60, 0);
            phy_wr(0, 0x1200);                 // AN enable + restart
            idle_ms = 0;
        }
    }
}

// Console 'E': the watchdog's EMAC restart on demand, to test what a real
// one does to IGMP, mDNS and the flows.
void eth_ts_force_restart(void)
{
    s_rx_restarts++;
    ESP_LOGE(TAG, "forced EMAC restart (#%u)", (unsigned)s_rx_restarts);
    esp_eth_stop(s_eth);
    esp_eth_start(s_eth);
    rx_hold_not_flush();
}

uint32_t eth_ts_rx_kicks(void)    { return s_rx_kicks; }
uint32_t eth_ts_rx_restarts(void) { return s_rx_restarts; }
uint32_t eth_ts_phy_resets(void)  { return s_phy_resets; }
// Raw MAC receive-side registers, healthy vs dead.
void eth_ts_mac_dump(void)
{
    printf("  mac       config %08x  frame-filter %08x  debug %08x\n",
           (unsigned)EMAC_MAC.gmacconfig.val, (unsigned)EMAC_MAC.gmacff.val,
           (unsigned)EMAC_MAC.emacdebug.val);
    printf("  mac addr0 %08x %08x\n", (unsigned)EMAC_MAC.emacaddr0high.val,
           (unsigned)EMAC_MAC.emacaddr0low);
    for (int i = 0; i < 15; i++) {
        if (EMAC_MAC.emacaddr[i].emacaddrhigh.address_enable)
            printf("  mac addr%-2d %08x %08x\n", i + 1,
                   (unsigned)EMAC_MAC.emacaddr[i].emacaddrhigh.val,
                   (unsigned)EMAC_MAC.emacaddr[i].emacaddrlow);
    }
}

void eth_ts_rx_diag(uint32_t *dma_state_now, uint32_t *missed, uint32_t *fifo_ovf)
{
    *dma_state_now = EMAC_DMA.dmastatus.recv_proc_state;
    uint32_t mf = EMAC_DMA.dmamissedfr.missed_fc, of = EMAC_DMA.dmamissedfr.overflow_fc;
    s_rx_missed += mf; s_rx_fifo_ovf += of;
    *missed = s_rx_missed; *fifo_ovf = s_rx_fifo_ovf;
}

esp_err_t eth_ts_start(void)
{
    eee_disable();                   // before autonegotiation starts
    esp_err_t err = esp_eth_start(s_eth);
    rx_hold_not_flush();
    xTaskCreatePinnedToCore(rx_watchdog_task, "rx_wdog", 3072, NULL, 10, NULL, 1);
    return err;
}

// Log the partner's EEE ability once the link is up (diagnostic).
void eth_ts_log_eee(void)
{
    uint32_t adv = 0xFFFF, lp = 0xFFFF;
    mmd_rd(7, 60, &adv);
    mmd_rd(7, 61, &lp);
    ESP_LOGI(TAG, "EEE after link: ours 0x%04x, partner 0x%04x -> %s", (unsigned)adv,
             (unsigned)lp, (adv & lp & 0x0006) ? "EEE ACTIVE" : "EEE off");
}
bool eth_ts_link_up(void)    { return s_link_up; }
uint32_t eth_ts_link_changes(void) { return s_link_changes; }
const uint8_t *eth_ts_mac(void) { return s_our_mac; }

// Negotiated link, for the status line: Mbit/s, and whether it is full duplex.
void eth_ts_link_info(int *mbit, bool *full_duplex)
{
    eth_speed_t sp = ETH_SPEED_10M; eth_duplex_t dx = ETH_DUPLEX_HALF;
    esp_eth_ioctl(s_eth, ETH_CMD_G_SPEED, &sp);
    esp_eth_ioctl(s_eth, ETH_CMD_G_DUPLEX_MODE, &dx);
    *mbit = sp == ETH_SPEED_100M ? 100 : 10;
    *full_duplex = dx == ETH_DUPLEX_FULL;
}

// A complete Ethernet frame, straight to the EMAC (aoip_tx.c: audio flows).
esp_err_t eth_ts_raw_tx(const void *frame, uint32_t len) { return esp_eth_transmit(s_eth, (void *)frame, len); }
// Several frames under one take of the driver's transmit mutex (components/esp_eth patch).
esp_err_t esp_eth_transmit_begin(esp_eth_handle_t hdl);
esp_err_t esp_eth_transmit_locked(esp_eth_handle_t hdl, void *buf, size_t length);
void      esp_eth_transmit_end(esp_eth_handle_t hdl);
esp_err_t eth_ts_raw_tx_begin(void) { return esp_eth_transmit_begin(s_eth); }
esp_err_t eth_ts_raw_tx_locked(const void *frame, uint32_t len) { return esp_eth_transmit_locked(s_eth, (void *)frame, len); }
void      eth_ts_raw_tx_end(void) { esp_eth_transmit_end(s_eth); }
TaskHandle_t esp_eth_transmit_holder(esp_eth_handle_t hdl);
void *eth_ts_tx_holder(void) { return esp_eth_transmit_holder(s_eth); }
esp_netif_t *eth_ts_netif(void) { return s_netif; }
void eth_ts_register_l2_cb(eth_ts_l2_cb_t cb) { s_l2_cb = cb; }
void eth_ts_register_aaf_cb(eth_ts_aaf_cb_t cb) { s_aaf_cb = cb; g_emac_rx_peek_cb = aaf_peek; }
void eth_ts_set_latency_ns(int32_t rx_ns, int32_t tx_ns) { s_rx_lat_ns = rx_ns; s_tx_lat_ns = tx_ns; }
void eth_ts_get_latency_ns(int32_t *rx_ns, int32_t *tx_ns) { *rx_ns = s_rx_lat_ns; *tx_ns = s_tx_lat_ns; }

// ---------------------------------------------------------------------------
// PTP clock
// ---------------------------------------------------------------------------

// THE MAC'S TIME IS TWO REGISTERS, READ ONE AFTER THE OTHER (seconds, then
// sub-seconds; emac_hal_ptp_get_sys_time). A read that straddles the second
// boundary comes back a whole second early. Seen about once per 40 minutes at
// 4000 reads/s: the sender then re-placed every flow one second back and
// forward again, and a Prodigy reported a flow latency of 1000 ms and a missed
// packet on each flow. So: read twice, and take the second reading only if it
// is in the same second as the first and not before it.
uint32_t g_eth_ts_torn_reads;

esp_err_t eth_ts_get_time(eth_ts_time_t *t)
{
    eth_mac_time_t a, b;
    esp_err_t err = esp_eth_ioctl(s_eth, ETH_MAC_ESP_CMD_G_PTP_TIME, &a);
    if (err != ESP_OK) return err;
    for (int tries = 0; ; tries++) {
        err = esp_eth_ioctl(s_eth, ETH_MAC_ESP_CMD_G_PTP_TIME, &b);
        if (err != ESP_OK) return err;
        if ((b.seconds == a.seconds && b.nanoseconds >= a.nanoseconds) || tries == 3) break;
        g_eth_ts_torn_reads++;
        a = b;
    }
    t->seconds     = b.seconds;
    t->nanoseconds = b.nanoseconds;
    return ESP_OK;
}

esp_err_t eth_ts_set_time(const eth_ts_time_t *t)
{
    eth_mac_time_t mt = { .seconds = t->seconds, .nanoseconds = t->nanoseconds };
    return esp_eth_ioctl(s_eth, ETH_MAC_ESP_CMD_S_PTP_TIME, &mt);
}

esp_err_t eth_ts_step_time(int64_t delta_ns)
{
    eth_ts_time_t t;
    esp_err_t err = eth_ts_get_time(&t);
    if (err != ESP_OK) return err;

    int64_t now = (int64_t)t.seconds * 1000000000LL + t.nanoseconds + delta_ns;
    if (now < 0) now = 0;
    t.seconds     = (uint32_t)(now / 1000000000LL);
    t.nanoseconds = (uint32_t)(now % 1000000000LL);
    return eth_ts_set_time(&t);
}

// Fine rate control: the MAC's addend register. This is the same actuator the
// FPGA's gPTP servo drove (gptp.c, the 52-bit TSU addend) -- note that it
// disciplines the PTP TIME BASE, not the audio clock. Two separate actuators,
// two separate loops, and they must not be crossed: pointing the media clock
// at the PTP phase term broke audio twice on the FPGA.
esp_err_t eth_ts_set_rate_ppb(int32_t ppb)
{
    s_rate_ppb = ppb;
    // ETH_MAC_ESP_CMD_ADJ_PTP_TIME, not ..._ADJ_PTP_FREQ: in IDF 5.5 the former
    // (emac_hal_ptp_adj_inc) sets the addend to base * 1e9 / (1e9 - ppb) --
    // ABSOLUTE ppb against the addend captured at first call, which is what
    // the servo emits. ADJ_PTP_FREQ multiplies the CURRENT addend by a double,
    // so calling it every update would compound. Positive ppb = faster, which
    // matches ptp_servo's sign (offset = slave - master, output = -gain * offset).
    return esp_eth_ioctl(s_eth, ETH_MAC_ESP_CMD_ADJ_PTP_TIME, &ppb);
}

int32_t eth_ts_get_rate_ppb(void) { return s_rate_ppb; }

// ---------------------------------------------------------------------------
// Raw transmit with optional hardware TX timestamp (gPTP), and the filter
// ---------------------------------------------------------------------------

esp_err_t eth_ts_send_raw(const uint8_t *frame, uint32_t len, eth_ts_time_t *tx_ts)
{
    if (!s_link_up) return ESP_ERR_INVALID_STATE;
    if (!tx_ts) return esp_eth_transmit(s_eth, (void *)frame, len);
    // IDF 5.5: `ctrl` is an eth_mac_time_t* the driver fills after polling the
    // descriptor (outside the transmit mutex, components/esp_eth); on timeout
    // it writes 0/0 and still returns ESP_OK, so a zero stamp is a failure.
    eth_mac_time_t ts = {0};
    esp_err_t err = esp_eth_transmit_ctrl_vargs(s_eth, &ts, 2, (void *)frame, len);
    if (err == ESP_OK && ts.seconds == 0 && ts.nanoseconds == 0) err = ESP_ERR_TIMEOUT;
    if (err == ESP_OK) {
        tx_ts->seconds     = ts.seconds;
        tx_ts->nanoseconds = ts.nanoseconds;
        ts_shift(tx_ts, s_tx_lat_ns);
    }
    return err;
}

int64_t eth_ts_now_ns(void)
{
    eth_ts_time_t t;
    if (eth_ts_get_time(&t) != ESP_OK) return 0;
    return eth_ts_to_ns(&t);
}

// The EMAC's destination filters (8 on this MAC, no hash filter). In use
// (1.2.0): two GROUP entries (main.c: 224.0.0.x and 91:e0:f0:00:xx:xx, which
// covers MAAP and every received stream), nearest-bridge (gPTP, MSRP), MVRP,
// AVDECC and the USB network adapter's computer: 6. An address a group
// covers takes no entry (components/esp_eth patch).
esp_err_t eth_ts_mac_filter_add(const uint8_t mac[6])
{
    uint8_t m[6]; memcpy(m, mac, 6);
    esp_err_t err = esp_eth_ioctl(s_eth, ETH_CMD_ADD_MAC_FILTER, m);
    ESP_LOGI(TAG, "mac filter += %02x:%02x:%02x:%02x:%02x:%02x%s",
             m[0], m[1], m[2], m[3], m[4], m[5], err == ESP_OK ? "" : "  FAILED (table full?)");
    return err;
}

esp_err_t eth_ts_mac_filter_del(const uint8_t mac[6])
{
    uint8_t m[6]; memcpy(m, mac, 6);
    esp_err_t err = esp_eth_ioctl(s_eth, ETH_CMD_DEL_MAC_FILTER, m);
    ESP_LOGI(TAG, "mac filter -= %02x:%02x:%02x:%02x:%02x:%02x", m[0], m[1], m[2], m[3], m[4], m[5]);
    return err;
}

// A GROUP entry: one of the 8, with the bytes in `mask` (bit n = byte n)
// not compared. Addresses it covers then take no entry of their own
// (components/esp_eth patch). Call before anything joins those addresses.
esp_err_t eth_ts_mac_group_add(const uint8_t mac[6], uint8_t mask)
{
    for (uint8_t i = 1; i <= EMAC_LL_MAX_MAC_ADDR_NUM; i++) {
        if (emac_ll_get_addr_filter(&EMAC_MAC, i, NULL, NULL, NULL)) continue;
        emac_ll_add_addr_filter(&EMAC_MAC, i, mac, mask, false);
        ESP_LOGI(TAG, "mac filter += %02x:%02x:%02x:%02x:%02x:%02x mask %02x (group)",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], mask);
        return ESP_OK;
    }
    ESP_LOGE(TAG, "mac group filter: table full");
    return ESP_FAIL;
}

// ---------------------------------------------------------------------------

esp_err_t eth_ts_mcast_allow(uint32_t group_ip)
{
    uint8_t mac[6] = { 0x01, 0x00, 0x5e,
                       (uint8_t)((group_ip >> 16) & 0x7F),
                       (uint8_t)((group_ip >> 8) & 0xFF),
                       (uint8_t)(group_ip & 0xFF) };
    // *** PORTING POINT *** -- ESP-IDF's per-group MAC filter ioctl. If the
    // build has none, the EMAC will pass all multicast and the software filter
    // carries the whole flood. That is survivable at 8 channels but it is
    // exactly the condition RX_GATE.md measured as 21% control-plane loss.
    ESP_LOGI(TAG, "mcast filter += %02x:%02x:%02x:%02x:%02x:%02x",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    return esp_eth_ioctl(s_eth, ETH_CMD_ADD_MAC_FILTER, mac);
}

// ---------------------------------------------------------------------------
// REBOOT WITH THE EMAC IDLE. esp_restart() on the P4 resets only the CPUs
// (rst:0xc SW_CPU_RESET): the EMAC's DMA keeps running and the AXI bus is
// not reset. Caught in the middle of a transfer -- at 12000 packets/s it
// always is -- the next boot's RX DMA stayed in "fetching descriptor" (state
// 1) for good: no frame received, and neither an EMAC restart nor a PHY
// reset nor esp_eth's own reset at init cleared it; only a power-on reset
// did (bench 2026-10-16, 2 of 3 restarts from the web page). So: stop both
// DMA directions, wait until neither is mid-transfer, then reset the whole
// system, bus included (rst:0x3), as a watchdog would.
// ---------------------------------------------------------------------------
#include "esp_rom_sys.h"
#include "esp_rom_uart.h"
void eth_ts_reboot(void)
{
    ESP_LOGW(TAG, "reboot: stopping EMAC DMA, then system reset");
    esp_rom_output_tx_wait_idle(0);
    emac_ll_receive_enable(&EMAC_MAC, false);
    emac_ll_transmit_enable(&EMAC_MAC, false);
    emac_ll_start_stop_dma_receive(&EMAC_DMA, false);
    emac_ll_start_stop_dma_transmit(&EMAC_DMA, false);
    for (int i = 0; i < 200; i++) {                 // <= 20 ms
        if (EMAC_DMA.dmastatus.recv_proc_state == 0 &&
            EMAC_DMA.dmastatus.trans_proc_state == 0) break;
        esp_rom_delay_us(100);
    }
    esp_rom_software_reset_system();
}
