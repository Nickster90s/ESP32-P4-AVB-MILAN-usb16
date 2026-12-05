#include "eth_ts.h"
#include "esp_heap_caps.h"
// UART console.
//
// The escape hatch. RX_GATE.md's third safety layer was "the console is the
// escape hatch -- a MAC filter cannot lock it out"; the same reasoning applies
// to anything here that can take the device off the network. Keep every
// dangerous knob reachable from this file.

#include "console.h"
#include "rate.h"
#include "app_config.h"
#include "media_clock.h"
#include "mclk_hw.h"
#include "gptp.h"
#include "srp.h"
#include "maap.h"
#include "avb.h"
#include "avdecc.h"
#include "avtp_rx.h"
#include "avtp_tx.h"
#include "jitterbuf.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_flash.h"
#include "esp_timer.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

static const char *TAG = "console";

static void help(void)
{
    printf(
      "\n"
      "  s            stats summary\n"
      "  l <us>       extra receive latency on top of presentation time, %u..%u us\n"
      "  o <us>       presentation time offset of all outputs (max transit time; stored, as SET_MAX_TRANSIT_TIME)\n"
      "  y <rx> <tx>  PHY timestamp latency, ns (gPTP link delay correction)\n"
      "  r            re-anchor the playout pointer now\n"
      "  n <name>     entity name\n"
      "  e            AVDECC entities heard on the network\n"
      "  T <d> [l]    transmit delay / send lead, us (bench; defaults 625 / 250)\n"
      "  L <0|1>      local loopback: our outputs into our inputs at presentation time (bench, RTL)\n"
      "  c <in> <eid> <idx>  bind input 0..2 to talker <eid> stream <idx> (as BIND_RX)\n"
      "  u            forget all input bindings\n"
      "  E            restart the EMAC (as the RX watchdog does)\n"
      "  m [0|1]      mute the capture (USB in) side\n"
      "  b            reboot\n"
      "  U            USB: OUT completions, RX FIFO flushes, DWC2 endpoint registers\n"
      "  F            erase a spare flash sector (0xF00000) and show the USB before/after\n"
      "  C <n>        clock source: 0 internal (gPTP), 1 CRF input, 2 input 1-8 (as the controller would)\n"
      "  R <hz>       sample rate (48000 / 96000), stored, then reboot\n"
      "  ?            this help\n\n",
      (unsigned)rate_get()->latency_min_us, AP_LATENCY_US_MAX);
}

static void health(void)
{
    // Where receive-side stalls have to be diagnosed from: heap (IDF mallocs
    // every received frame from internal DMA-capable RAM) and the state of
    // IDF's emac_rx task.
    TaskHandle_t rx = xTaskGetHandle("emac_rx");
    static const char *states[] = { "running", "ready", "BLOCKED", "suspended", "deleted", "invalid" };
    eTaskState ts = rx ? eTaskGetState(rx) : eInvalid;
    eth_ts_mac_dump();
    uint32_t dst, mf, of; eth_ts_rx_diag(&dst, &mf, &of);
    printf("  rx dma    state %u (3 waiting, 4 SUSPENDED no-desc, 0 stopped)  missed %u  fifo overflow %u\n",
           (unsigned)dst, (unsigned)mf, (unsigned)of);
    printf("  heap      internal free %u  min %u  largest %u | dma free %u largest %u\n"
           "  emac_rx   %s  stack hwm %u   rx kicks %u  emac restarts %u  phy resets %u\n",
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA),
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA),
           rx ? states[ts < 6 ? ts : 5] : "not found",
           rx ? (unsigned)uxTaskGetStackHighWaterMark(rx) : 0,
           (unsigned)eth_ts_rx_kicks(), (unsigned)eth_ts_rx_restarts(), (unsigned)eth_ts_phy_resets());
}

static void usb_dump(void)
{
    extern volatile uint32_t g_ns_out_ok, g_ns_out_zero, g_ns_out_fail;
    extern void dcd_dwc2_dump(uint8_t rhport);
    printf("  usb out completions: ok %lu  zero %lu  failed %lu\n",
           (unsigned long)g_ns_out_ok, (unsigned long)g_ns_out_zero, (unsigned long)g_ns_out_fail);
    dcd_dwc2_dump(1);
}

static void stats(void)
{
    health();
    jb_stats_t jb; jb_get_stats(&jb);
    const rate_profile_t *r = rate_get();
    int32_t lrx, ltx; eth_ts_get_latency_ns(&lrx, &ltx);
    printf("\n"
           "  rate      %s, %u frames per AAF packet  %s\n"
           "  gptp      %s%s  offset %lld ns  path %lld ns  nrr %d ppb  rate %d ppb  steps %u  phase shifts %u\n"
           "            sync %u fup %u ann %u  pdelay req rx %u / tx %u  resp rx %u / tx %u  timeouts %u  no hw ts %u\n"
           "            gm %02x%02x%02x%02x%02x%02x%02x%02x  ts latency rx %d tx %d ns\n"
           "  timeline  %+d ppb against gPTP  source %d  ref error %d/256 frames  %s\n"
           "  ring      level %d frames  underruns %u  late %u  part-late %u  future %u  steps %u  extra latency %u us\n",
           r->label, r->fpp, rate_is_pinned() ? "pinned at build time" : "from NVS or default",
           g_gptp.locked ? "LOCKED" : g_gptp.have_master ? "master, not locked" : "NO MASTER",
           g_gptp.as_capable ? "" : " (not asCapable)",
           (long long)g_gptp.offset_ns, (long long)g_gptp.mean_path_delay_ns, (int)g_gptp.nrr_ppb,
           (int)g_gptp.rate_ppb, (unsigned)g_gptp.step_count, (unsigned)g_gptp.phase_shifts,
           (unsigned)g_gptp.rx_sync, (unsigned)g_gptp.rx_followup, (unsigned)g_gptp.rx_announce,
           (unsigned)g_gptp.rx_pdelay_req, (unsigned)g_gptp.tx_pdelay_req,
           (unsigned)g_gptp.rx_pdelay_resp, (unsigned)g_gptp.tx_pdelay_resp,
           (unsigned)g_gptp.pdelay_timeouts, (unsigned)g_gptp.no_hw_ts,
           g_gptp.gm_id[0], g_gptp.gm_id[1], g_gptp.gm_id[2], g_gptp.gm_id[3],
           g_gptp.gm_id[4], g_gptp.gm_id[5], g_gptp.gm_id[6], g_gptp.gm_id[7], (int)lrx, (int)ltx,
           (int)mclk_timeline_ppb(), mclk_get_source(), (int)mclk_ref_error_q8(), mclk_ref_locked() ? "locked" : "NOT locked",
           (int)jb.level_frames, (unsigned)jb.frames_underrun, (unsigned)jb.pkt_late,
           (unsigned)jb.frames_part_late, (unsigned)jb.pkt_future, (unsigned)jb.playout_steps,
           (unsigned)mclk_get_latency_us());

    srp_stats_t sp; srp_get_stats(&sp);
    maap_stats_t mp; maap_get_stats(&mp);
    avb_rx_stats_t ar; avb_get_rx_stats(&ar);
    avdecc_stats_t ad; avdecc_get_stats(&ad);
    printf("  srp       domain %s class %u prio %u vid %u  tx %u rx %u  leaveall %u  talker adv %u failed %u  listener %u (ours %u)\n"
           "  maap      %s  probes %u announces %u defends %u conflicts %u\n"
           "  avdecc    adp tx %u rx %u  aecp rx %u tx %u  acmp rx %u tx %u  unsol %u to %u controllers  clock %s %s\n"
           "  l2 rx     ptp %u crf %u control %u msrp %u maap %u  aaf (slow path) %u  dropped %u\n",
           sp.domain_received ? "from bridge" : "default", sp.sr_class, srp_class_a_prio(), srp_class_a_vid(),
           (unsigned)sp.tx_pdus, (unsigned)sp.rx_pdus, (unsigned)sp.rx_leaveall,
           (unsigned)sp.rx_talker_adv, (unsigned)sp.rx_talker_failed, (unsigned)sp.rx_listener,
           (unsigned)sp.rx_listener_ours,
           maap_valid() ? "VALID" : "probing", (unsigned)mp.probes_tx, (unsigned)mp.announces_tx,
           (unsigned)mp.defends_tx, (unsigned)mp.conflicts,
           (unsigned)ad.adp_tx, (unsigned)ad.adp_rx, (unsigned)ad.aecp_rx, (unsigned)ad.aecp_tx,
           (unsigned)ad.acmp_rx, (unsigned)ad.acmp_tx, (unsigned)ad.unsol_tx, ad.unsol_controllers,
           ad.clock_source == 1 ? "CRF input" : ad.clock_source == 2 ? "input 1-8" : "internal", ad.clock_locked ? "locked" : "UNLOCKED",
           (unsigned)ar.ptp, (unsigned)ar.crf, (unsigned)ar.control, (unsigned)ar.msrp, (unsigned)ar.maap,
           (unsigned)ar.aaf_copied, (unsigned)ar.control_dropped);

    avtp_rx_stats_t rx; avtp_rx_get_stats(&rx);
    for (int i = 0; i < AVDECC_N_INPUTS; i++) {
        avdecc_input_info_t in; avdecc_get_input(i, &in);
        const avtp_rx_in_stats_t *s = &rx.in[i];
        printf("  in%d       %s  talker %02x%02x%02x%02x%02x%02x%02x%02x[%u] %s  probing %u (acmp %u, %u probes, %u timeouts)%s\n",
               i, in.connected ? "CONNECTED" : in.bound ? "bound" : "unbound",
               in.talker_id[0], in.talker_id[1], in.talker_id[2], in.talker_id[3],
               in.talker_id[4], in.talker_id[5], in.talker_id[6], in.talker_id[7],
               (unsigned)in.talker_uid, in.talker_present ? "present" : "not seen",
               in.probing, in.acmp_status, (unsigned)in.probes_sent, (unsigned)in.probe_timeouts,
               srp_listener_talker_seen(i) ? "  msrp talker registered" : "");
        printf("            fmt 0x%02x depth/sfc/nsr %u  ", s->format, s->bit_depth);
        printf("pkts %u  %uch x%u  seq err %u  resync %u  late %u  early %u  bad fmt %u  tv clear %u  transit %d (min %d) us\n",
               (unsigned)s->packets, s->channels, s->frames_per_pkt, (unsigned)s->seq_errors,
               (unsigned)s->resyncs, (unsigned)s->late, (unsigned)s->early, (unsigned)s->bad_format,
               (unsigned)s->tv_clear, (int)s->transit_us, (int)(s->transit_min_us == INT32_MAX ? 0 : s->transit_min_us));
    }
    { extern uint32_t g_rx_kind[5]; extern uint8_t g_rx_last_other[20];
      printf("  aaf       for other streams %u  | eth frames total %u: ip %u arp %u vlan %u other %u aaf-peek %u\n",
             (unsigned)rx.aaf_other_stream, (unsigned)eth_ts_rx_frames(), (unsigned)g_rx_kind[0], (unsigned)g_rx_kind[1],
             (unsigned)g_rx_kind[2], (unsigned)g_rx_kind[3], (unsigned)g_rx_kind[4]);
      printf("  last tagged:"); for (int i = 0; i < 20; i++) printf(" %02x", g_rx_last_other[i]); printf("\n"); }
    { extern uint32_t g_rx_raw[8]; uint32_t pk[AP_NCH]; avtp_rx_take_peaks(pk);
      printf("  raw words (LE loads):"); for (int i = 0; i < 8; i++) printf(" %08x", (unsigned)g_rx_raw[i]);
      printf("\n  rx peaks:"); for (int i = 0; i < AP_NCH; i++) printf(" %u", (unsigned)pk[i]); printf("\n"); }
    if (rx.crf_base_hz)
        printf("  crf in    base %u Hz  interval %u  rate %d ppb against gPTP\n",
               (unsigned)rx.crf_base_hz, rx.crf_ts_interval, (int)rx.crf_ppb);
    avtp_tx_stats_t tx; avtp_tx_get_stats(&tx);
    for (int i = 0; i < AVDECC_N_OUTPUTS; i++) {
        avdecc_output_info_t o; avdecc_get_output(i, &o);
        printf("  out%d      %s%s  -> %02x:%02x:%02x:%02x:%02x:%02x%s  listener %u  probes rx %u  offset %u us | sent %u  underruns %u  errors %u  start %u stop %u\n",
               i, o.declared ? "declared" : "not declared", o.streaming ? " STREAMING" : "",
               o.dest_mac[0], o.dest_mac[1], o.dest_mac[2], o.dest_mac[3], o.dest_mac[4], o.dest_mac[5],
               o.dest_valid ? "" : " (no address)", o.listener, (unsigned)o.probes_rx,
               (unsigned)(o.offset_ns / 1000), (unsigned)tx.out[i].packets, (unsigned)tx.out[i].underruns,
               (unsigned)tx.out[i].send_errors, (unsigned)tx.out[i].starts, (unsigned)tx.out[i].stops);
    }
    printf("\n");
}

static void console_task(void *arg)
{
    (void)arg;
    char line[96];
    printf("\nAVB16 -- '?' for help\n");

    for (;;) {
        if (!fgets(line, sizeof(line), stdin)) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        char *p = line;
        while (*p == ' ') p++;
        char cmd = *p++;
        while (*p == ' ') p++;
        char *arg = p;
        arg[strcspn(arg, "\r\n")] = 0;

        switch (cmd) {
        case 's': stats(); break;
        case 'U': usb_dump(); break;
        case 'F': {                                  // F: erase a spare flash sector (0xF00000) -- the USB-vs-flash test
            const int64_t t0 = esp_timer_get_time();
            esp_err_t e = esp_flash_erase_region(NULL, 0xF00000, 4096);
            printf("flash erase 4 KiB at 0xF00000: %s, %lld us\n", esp_err_to_name(e), (long long)(esp_timer_get_time() - t0));
            usb_dump();
            vTaskDelay(pdMS_TO_TICKS(500));
            usb_dump();
            break;
        }
        case '?': help(); break;
        case 'l':
            if (*arg) mclk_set_latency_us((uint32_t)atoi(arg));
            printf("latency %u us\n", (unsigned)mclk_get_latency_us());
            break;
        case 'r': mclk_anchor(); break;
        case 'n':
            if (*arg) { avdecc_set_entity_name(arg); printf("name -> %s\n", arg); }
            break;
        case 'e': avdecc_print_entities(); break;
        case 'T': {                                  // T <delay us> [lead us]
            unsigned d = 0, l = 0; int n = sscanf(arg, "%u %u", &d, &l);
            if (n >= 1) avtp_tx_set_delay_us(d);
            if (n >= 2) avtp_tx_set_lead_us(l);
            printf("tx delay %u us, lead %u us\n", (unsigned)avtp_tx_get_delay_us(), (unsigned)avtp_tx_get_lead_us());
            break;
        }
        case 'L': { extern volatile bool g_avtp_loopback; g_avtp_loopback = atoi(arg) != 0;
                    printf("local loopback %s (outputs 1-16 -> inputs 1-16 at presentation time; network inputs ignored)\n",
                           g_avtp_loopback ? "ON" : "off"); break; }
        case 'D': { extern volatile int g_srp_dump; g_srp_dump = *arg ? atoi(arg) : 10; break; }
        case 'c': {                                  // c <input> <talker entity id, 16 hex> <talker stream index>
            int in = -1; char hex[20] = {0}; unsigned uid = 0;
            if (sscanf(arg, "%d %16s %u", &in, hex, &uid) == 3 && strlen(hex) == 16) {
                uint8_t tid[8];
                for (int i = 0; i < 8; i++) { char b[3] = { hex[2 * i], hex[2 * i + 1], 0 }; tid[i] = (uint8_t)strtoul(b, NULL, 16); }
                avdecc_bind_input(in, tid, (uint16_t)uid);
                printf("binding input %d to %s[%u]\n", in, hex, uid);
            } else printf("c <input 0..2> <talker entity id, 16 hex digits> <stream index>\n");
            break;
        }
        case 'u': avdecc_unbind_all(); printf("bindings cleared\n"); break;
        case 'o':
            if (*arg) { avdecc_set_output_offset_us((uint32_t)atoi(arg)); vTaskDelay(pdMS_TO_TICKS(50)); }
            printf("offset %u us (stored, controllers notified)\n", (unsigned)(avtp_tx_get_offset_ns(0) / 1000));
            break;
        case 'y': {
            int rxl = 0, txl = 0;
            if (sscanf(arg, "%d %d", &rxl, &txl) == 2) eth_ts_set_latency_ns(rxl, txl);
            int32_t a, b; eth_ts_get_latency_ns(&a, &b);
            printf("ts latency rx %d tx %d ns\n", (int)a, (int)b);
            break;
        }
        case 'b': eth_ts_reboot(); break;
        case 'C':                                    // C <0|1|2>: clock source, as SET_CLOCK_SOURCE (stored, controllers told)
            avdecc_set_clock_source(atoi(arg));
            break;
        case 'R':                                    // R <hz>: sample rate for the next boot, then reboot
            if (*arg && rate_request((uint32_t)atoi(arg)) == ESP_OK) { printf("rate -> %s Hz, rebooting\n", arg); vTaskDelay(pdMS_TO_TICKS(100)); eth_ts_reboot(); }
            else printf("R 48000 | R 96000\n");
            break;
        case 'E': eth_ts_force_restart(); break;
        case 'm': jb_set_mute(*arg ? (atoi(arg) != 0) : true); break;
        case '\n': case '\r': case 0: break;
        default: printf("? '%c'\n", cmd); break;
        }
    }
}

esp_err_t console_start(void)
{
    setvbuf(stdin, NULL, _IONBF, 0);
    BaseType_t ok = xTaskCreatePinnedToCore(console_task, "console", 4096, NULL,
                                            AP_PRIO_CONTROL - 1, NULL, AP_CORE_CONTROL);
    (void)TAG;
    return ok == pdPASS ? ESP_OK : ESP_FAIL;
}
