// 16x16 USB (UAC2) <-> AVB/Milan bridge ("AVB16") on a Waveshare ESP32-P4-ETH.
// Derived from the AoIP bridge (esp32p4-aoip-usb16): the USB side, the
// Ethernet tuning and the audio task are that project's; the network side is
// the AVB DAC8's (esp32p4-avb-rx) gPTP, SRP and AVDECC, extended to a talker.
//
// Bring-up order:
//   1. Ethernet, because everything else needs a MAC address and a link.
//   2. USB and the rings.
//   3. gPTP, because the media clock has no timeline without it.
//   4. The audio task, which idles on silence until anchored.
//   5. The AVB control plane (AVDECC, SRP, MAAP).
// AVB is layer 2: nothing here waits for an IP address.

#include <string.h>
#include "app_config.h"
#include "rate.h"
#include "eth_ts.h"
#include "gptp.h"
#include "media_clock.h"
#include "audio_out.h"
#include "jitterbuf.h"
#include "avtp_rx.h"
#include "avtp_tx.h"
#include "avb.h"
#include "avdecc.h"
#include "srp.h"
#include "maap.h"
#include "console.h"
#include "sync_led.h"
#include "web.h"
#include "usbnic.h"
#include "mdns.h"

#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "main";

// Status lines every 5 s: USB, gPTP, streams, CPU.
static void status_task(void *arg)
{
    (void)arg;
    audio_usb_stats_t b;
    avtp_rx_stats_t r0 = {0};
    avtp_tx_stats_t t0 = {0};
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        audio_out_get_usb_stats(&b);
        jb_stats_t jb; jb_get_stats(&jb);
        ESP_LOGI(TAG, "usb %s  cap %s  play %s (underruns %u, steps %u, lvl %d..%d fr, fb %+d ppm)  pump max %u us | "
                 "gptp %s%s offset %lld ns  path %lld ns  rate %d ppb  steps %u | timeline %+d ppb (src %d, err %d/256) | ring late %u  part-late %u  underrun %u fr | heap %u",
                 b.mounted ? (b.high_speed ? "HS" : "FS") : "--",
                 b.cap_on ? "on" : "off", b.play_on ? "on" : "off", (unsigned)b.play_underruns,
                 (unsigned)b.play_steps, (int)(b.play_lvl_min == 9999 ? 0 : b.play_lvl_min), (int)(b.play_lvl_max == -9999 ? 0 : b.play_lvl_max),
                 (int)((int64_t)b.fb_adj * 1000000 / (int64_t)((rate_hz() / 8000) << 16)),
                 (unsigned)b.pump_max_us,
                 g_gptp.locked ? "LOCKED" : g_gptp.have_master ? "master" : "no master",
                 g_gptp.as_capable ? "" : " (not asCapable)",
                 (long long)g_gptp.offset_ns, (long long)g_gptp.mean_path_delay_ns,
                 (int)g_gptp.rate_ppb, (unsigned)g_gptp.step_count,
                 (int)mclk_timeline_ppb(), mclk_get_source(), (int)mclk_ref_error_q8(),
                 (unsigned)jb.pkt_late, (unsigned)jb.frames_part_late, (unsigned)jb.frames_underrun,
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));

        avtp_rx_stats_t r; avtp_rx_get_stats(&r);
        for (int i = 0; i < AVTP_RX_N; i++) {
            avdecc_input_info_t in; avdecc_get_input(i, &in);
            const avtp_rx_in_stats_t *s = &r.in[i], *p = &r0.in[i];
            if (!in.bound && s->packets == p->packets) continue;
            ESP_LOGI(TAG, "in%d %s %u pkt/s  %uch x%u  seq err %u  resync %u  late %u  early %u  bad fmt %u  transit min %d us  talker clock %+d ppb",
                     i, in.connected ? "connected" : in.bound ? "bound" : "--",
                     (unsigned)((s->packets - p->packets) / 5), s->channels, s->frames_per_pkt,
                     (unsigned)s->seq_errors, (unsigned)s->resyncs, (unsigned)s->late, (unsigned)s->early,
                     (unsigned)s->bad_format, (int)(s->transit_min_us == INT32_MAX ? 0 : s->transit_min_us),
                     (int)s->talker_ppb);
        }
        r0 = r;

        avtp_tx_stats_t t; avtp_tx_get_stats(&t);
        for (int i = 0; i < AVTP_TX_N; i++) {
            avdecc_output_info_t o; avdecc_get_output(i, &o);
            if (!o.declared && t.out[i].packets == t0.out[i].packets) continue;
            ESP_LOGI(TAG, "out%d %s%s listener %u  %u pkt/s  underruns %u  errors %u  resync %u  offset %u us",
                     i, o.declared ? "declared" : "--", o.streaming ? " STREAMING" : "", o.listener,
                     (unsigned)((t.out[i].packets - t0.out[i].packets) / 5), (unsigned)t.out[i].underruns,
                     (unsigned)t.out[i].send_errors, (unsigned)t.out[i].resyncs, (unsigned)(o.offset_ns / 1000));
        }
        ESP_LOGI(TAG, "audio task: wake gap max %u us (isr gap %u, isr->task %u, pass %u) rescued %u  send max %u us  burst max %u  ring jumps %u",
                 (unsigned)t.wake_gap_max_us, (unsigned)t.isr_gap_max_us, (unsigned)t.wake_latency_max_us,
                 (unsigned)t.pass_max_us, (unsigned)t.wake_rescues, (unsigned)t.send_max_us,
                 (unsigned)t.burst_max, (unsigned)t.ring_jumps);
        t0 = t;

        // CPU, WITHOUT uxTaskGetSystemState() (it held the audio task off
        // ~9 ms per call on USB16): one task at a time.
        static const char *names[] = { "emac_rx", "avtp_tx", "tusb", "avb", "gptp", "net_in", "status" };
        enum { NT = sizeof(names) / sizeof(names[0]) + 2 };
        static TaskHandle_t th[NT]; static configRUN_TIME_COUNTER_TYPE prev[NT]; static int64_t prev_us; static bool looked;
        if (!looked) {
            for (int i = 0; i < NT - 2; i++) th[i] = xTaskGetHandle(names[i]);
            th[NT - 2] = xTaskGetIdleTaskHandleForCore(0);
            th[NT - 1] = xTaskGetIdleTaskHandleForCore(1);
            looked = true;
        }
        const int64_t now_us = esp_timer_get_time();
        char line[256]; int o = 0;
        for (int i = 0; i < NT; i++) {
            if (!th[i]) continue;
            TaskStatus_t ts;
            vTaskGetInfo(th[i], &ts, pdFALSE, eRunning);
            const configRUN_TIME_COUNTER_TYPE c = ts.ulRunTimeCounter;
            const double pct = prev_us ? 100.0 * (double)(configRUN_TIME_COUNTER_TYPE)(c - prev[i]) / (double)(now_us - prev_us) : 0;
            prev[i] = c;
            o += snprintf(line + o, sizeof(line) - o, "%s %.1f  ",
                          i < NT - 2 ? names[i] : (i == NT - 2 ? "idle0" : "idle1"), pct);
        }
        prev_us = now_us;
        ESP_LOGI(TAG, "cpu %% of one core: %s", line);
    }
}

// mDNS, only so that the web page can be found without knowing the address:
// http://n-series-usb16-XXXXXX.local/ (XXXXXX = the end of the MAC).
static void mdns_up(void)
{
    if (mdns_init() != ESP_OK) { ESP_LOGW(TAG, "mDNS did not start"); return; }
    const uint8_t *m = eth_ts_mac();
    char host[40];
    snprintf(host, sizeof(host), "n-series-usb16-%02x%02x%02x", m[3], m[4], m[5]);
    // Same host name as the AoIP firmware on this board (n-series-<board>-xxxxxx):
    // a page address survives a switch between them.
    mdns_hostname_set(host);
    mdns_instance_name_set(AP_DEFAULT_NAME);
    mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0);
    ESP_LOGI(TAG, "web page: http://%s.local/", host);
}

void app_main(void)
{
    // FIRST: which rate are we? Everything downstream derives from it.
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(rate_select());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    // 1. Ethernet
    ESP_ERROR_CHECK(eth_ts_init());
    // Two GROUP entries of the EMAC's 8 address filters, before anything
    // joins: all link-local IP multicast (224.0.0.x: all-hosts, mDNS, which
    // lwIP joins itself) and all AVB stream addresses (91:e0:f0:00:xx:xx,
    // MAAP's range, MAAP included). A received stream then takes no entry of
    // its own (1.1.0 ran out of entries at the second bound stream), and the
    // USB network adapter's computer address fits (usbnic.c).
    static const uint8_t IP_LL_MCAST[6] = { 0x01, 0x00, 0x5e, 0x00, 0x00, 0x00 };
    static const uint8_t AVB_STREAMS[6] = { 0x91, 0xe0, 0xf0, 0x00, 0x00, 0x00 };
    eth_ts_mac_group_add(IP_LL_MCAST, 0x20);
    eth_ts_mac_group_add(AVB_STREAMS, 0x30);
    ESP_ERROR_CHECK(eth_ts_start());

    // 2. USB and the rings
    usbnic_init();                    // picks the USB descriptor: with or without the network adapter
    ESP_ERROR_CHECK(audio_out_init());
    jb_init();
    ESP_ERROR_CHECK(mclk_init(audio_out_dma_depth_frames()));

    // 3. gPTP, 4. the audio task (USB pump + talker streams)
    ESP_ERROR_CHECK(gptp_start());
    ESP_ERROR_CHECK(audio_out_start());
    ESP_ERROR_CHECK(avtp_tx_start());
    mclk_arm(true);

    // 5. AVB control plane
    ESP_ERROR_CHECK(avb_start());
    if (usbnic_start() != ESP_OK) ESP_LOGW(TAG, "USB network adapter did not start");

    ESP_ERROR_CHECK(console_start());
    mdns_up();
    if (web_start() != ESP_OK) ESP_LOGW(TAG, "web page did not start");
    if (sync_led_start() != ESP_OK) ESP_LOGW(TAG, "sync LED did not start");
    xTaskCreatePinnedToCore(status_task, "status", 4096, NULL, 1, NULL, AP_CORE_CONTROL);

    ESP_LOGI(TAG, "up: %d channels each way, %s, %u frames per AAF packet",
             AP_NCH, rate_get()->label, (unsigned)rate_get()->fpp);
}
