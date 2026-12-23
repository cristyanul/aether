// 802.15.4 fake Zigbee PAN decoys.
//
// Periodically broadcasts well-formed IEEE 802.15.4 beacon frames carrying a
// Zigbee beacon payload, each with a fresh random PAN id / source address /
// extended PAN id, hopping across the configured channels. To a Zigbee/802.15.4
// sniffer this looks like a churning crowd of nearby PANs — the 802.15.4 analog
// of the BLE decoy flood.
//
// Runs at lower task priority than the BLE decoy task and paces itself with a
// configurable inter-beacon delay, and transmits with CCA (clear channel
// assessment) so it stays polite and never stomps on real traffic. The effect on
// BLE performance is not measured on hardware for this version.

#include "decoys_154.h"
#include "hw_caps.h"

#if AETHER_HAS_154

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_ieee802154.h"

#include "config.h"
#include "profiles.h"
#include "decoys_thread.h"
#include "jam_core.h"
#include "airtime_arb.h"
#include "detector.h"
#include "jam_detect.h"
#include "sentinel_uart.h"
#include "world_sensor.h"

static const char *TAG = "aether-154";

static volatile uint32_t s_done = 0;       // confirmed on-air frames (this second, via callback)
static volatile uint32_t s_skip = 0;       // frames skipped (CCA busy / arbitration)
static volatile uint32_t s_zig_sub = 0;    // Zigbee beacons submitted (this second)
static volatile uint32_t s_thr_sub = 0;    // Thread frames submitted (this second)
static volatile uint32_t s_rate = 0;       // last-second Zigbee beacons/s
static volatile uint32_t s_thread_rate = 0;// last-second Thread frames/s

static volatile int8_t   s_ed_power;     // last ED reading (dBm)
static volatile uint8_t  s_ed_chan;      // channel of last ED reading
static volatile uint8_t  s_ed_fresh;     // 1 if a fresh ED result since last drain
static volatile uint8_t  s_ed_pending;   // 1 while a started ED has not reported
// Per-interval TX-health for the jam detector. Incremented alongside s_skip/s_done,
// reset ONLY by decoys_154_drain_ed (NOT by the task's 1-second log reset) so the
// drain sees a clean interval regardless of the log cadence.
static volatile uint16_t s_cca_busy_iv;  // CCA-busy / TX-skip events since last drain
static volatile uint16_t s_tx_done_iv;   // TX-confirmed events since last drain

// Coherent fake Thread/Matter home(s). Initialized lazily once the radio is up
// and persisted thereafter, so the "home" stays the same place across toggles.
static thread_home_t s_thread_homes[THREAD_HOME_COUNT];
static bool          s_thread_ready = false;

uint32_t decoys_154_rate(void)        { return s_rate; }
uint32_t decoys_154_thread_rate(void) { return s_thread_rate; }

// TX result callbacks (weak in the driver; defined here). Kept trivial — they
// run in driver context.
void esp_ieee802154_transmit_done(const uint8_t *frame, const uint8_t *ack,
                                  esp_ieee802154_frame_info_t *ack_frame_info)
{
    s_done++;
    if (s_tx_done_iv < 0xFFFF) s_tx_done_iv++;
}

void esp_ieee802154_transmit_failed(const uint8_t *frame, esp_ieee802154_tx_error_t error)
{
    // CCA-busy etc. — drop this beacon; the next picks another channel.
    s_skip++;
    if (s_cca_busy_iv < 0xFFFF) s_cca_busy_iv++;
}

void esp_ieee802154_energy_detect_done(int8_t power)
{
    s_ed_power = power;
    s_ed_fresh = 1;
    s_ed_pending = 0;
}

// Start an energy measurement and wait for it: esp_ieee802154_sleep() and the next transmission
// cancel a running one. A wait under one tick is no wait, and the first tick may end at once.
static bool measure_energy(uint8_t ch, uint32_t symbols)
{
    s_ed_pending = 1;
    if (esp_ieee802154_energy_detect(symbols) != ESP_OK) return false;
    s_ed_chan = ch;
    vTaskDelay(2);                      // at least one full tick
    if (s_ed_pending) vTaskDelay(1);
    return true;
}

// Lock-free ring buffer for promiscuously sniffed 802.15.4 PAN IDs (ISR -> task).
#define RX_PAN_RING_SZ 16u
static volatile uint16_t s_rx_pans[RX_PAN_RING_SZ];
static volatile uint32_t s_rx_pan_head = 0;
static volatile uint32_t s_rx_pan_tail = 0;

void esp_ieee802154_receive_done(uint8_t *frame, esp_ieee802154_frame_info_t *frame_info)
{
    (void)frame_info;
    if (frame && frame[0] >= 7) {
        uint16_t fcf = (uint16_t)frame[1] | ((uint16_t)frame[2] << 8);
        uint8_t dst_mode = (uint8_t)((fcf >> 10) & 3u);
        uint8_t src_mode = (uint8_t)((fcf >> 14) & 3u);
        if (dst_mode >= 2u || src_mode >= 2u) {
            uint16_t pan_id = (uint16_t)frame[4] | ((uint16_t)frame[5] << 8);
            if (pan_id != 0xFFFFu && pan_id != 0x0000u) {
                uint32_t h = s_rx_pan_head;
                uint32_t next = (h + 1u) % RX_PAN_RING_SZ;
                if (next != s_rx_pan_tail) {
                    s_rx_pans[h] = pan_id;
                    s_rx_pan_head = next;
                }
            }
        }
    }
    if (frame) {
        esp_ieee802154_receive_handle_done(frame);
    }
}

static void drain_rx_pans(void)
{
    uint32_t tail = s_rx_pan_tail;
    while (tail != s_rx_pan_head) {
        uint16_t pan = s_rx_pans[tail];
        tail = (tail + 1u) % RX_PAN_RING_SZ;
        s_rx_pan_tail = tail;
        world_sensor_on_154_pan(pan);
    }
}

static uint8_t pick_channel(uint32_t mask)
{
    uint8_t chans[16];
    int n = 0;
    for (int c = 11; c <= 26; c++) {
        if (mask & (1u << c)) {
            chans[n++] = (uint8_t)c;
        }
    }
    if (n == 0) {
        return 15; // sane fallback
    }
    return chans[esp_random() % n];
}

// Build a beacon frame into buf (buf[0] = PHR length incl. 2-byte FCS, which the
// radio fills). Returns total bytes written (PHR + PSDU).
static int build_beacon(uint8_t *buf, uint8_t seq)
{
    int i = 1; // leave buf[0] for the PHR length byte

    // MHR: Frame Control = beacon, no dest, short source, frame version 0 -> 0x8000
    buf[i++] = 0x00;            // FCF low
    buf[i++] = 0x80;            // FCF high (src addr mode = short)
    buf[i++] = seq;             // sequence number

    uint16_t pan = (uint16_t)(esp_random() & 0xFFFF);
    if (pan == 0xFFFF) pan = 0x1AAA;          // 0xFFFF is broadcast; avoid it
    buf[i++] = pan & 0xFF;
    buf[i++] = pan >> 8;

    uint16_t saddr = (uint16_t)(esp_random() & 0xFFFF);
    buf[i++] = saddr & 0xFF;
    buf[i++] = saddr >> 8;

    // MAC payload: Superframe Spec (BO=SO=15, FinalCAP=15, PANCoord+AssocPermit)
    buf[i++] = 0xFF;            // superframe spec low
    buf[i++] = 0xCF;            // superframe spec high
    buf[i++] = 0x00;            // GTS specification (none)
    buf[i++] = 0x00;            // pending address spec (none)

    // Zigbee beacon payload (15 bytes)
    buf[i++] = 0x00;            // protocol id (Zigbee)
    buf[i++] = 0x22;            // stack profile (PRO=2) | nwk protocol version (2)
    buf[i++] = 0x84;            // router capacity / depth / end-device capacity
    for (int k = 0; k < 8; k++) {
        buf[i++] = (uint8_t)(esp_random() & 0xFF); // extended PAN id
    }
    buf[i++] = 0xFF; buf[i++] = 0xFF; buf[i++] = 0xFF; // tx offset (unknown)
    buf[i++] = (uint8_t)(esp_random() & 0xFF);         // beacon update id

    // FCS placeholder (filled by hardware)
    buf[i++] = 0x00;
    buf[i++] = 0x00;

    buf[0] = (uint8_t)(i - 1); // PHR = PSDU length, including FCS
    return i;
}

static volatile bool s_paused_154 = false;

void decoys_154_set_paused(bool paused)
{
    s_paused_154 = paused;
}

static void task_154(void *arg)
{
    bool radio_up = false;
    uint8_t frame[THREAD_FRAME_MAX];   // sized for Thread data frames (Zigbee beacon fits too)
    uint8_t seq = 0;
    uint32_t step = 0;                  // paces the Zigbee/Thread interleave
    uint32_t t0 = esp_log_timestamp();

    for (;;) {
        const aether_cfg_t *cfg = config_get();

        // Live toggle: bring the 802.15.4 radio up on first enable and power it
        // back down when disabled, so the web UI switch takes effect without a
        // reboot and frees the radio (and its coex slot) while off.
        if (!cfg->ieee154_enabled || s_paused_154) {
            if (radio_up) {
                esp_ieee802154_sleep();
                esp_ieee802154_set_rx_when_idle(false);
                esp_ieee802154_disable();
                radio_up = false;
                s_rate = 0;
                ESP_LOGW(TAG, "802.15.4 %s; radio down",
                         s_paused_154 ? "paused for SoftAP" : "decoys disabled");
            }
            vTaskDelay(pdMS_TO_TICKS(s_paused_154 ? 200 : 500));
            continue;
        }

        if (!radio_up) {
            esp_err_t err = esp_ieee802154_enable();
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "esp_ieee802154_enable failed: %s", esp_err_to_name(err));
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
            esp_ieee802154_set_promiscuous(true);
#if CONFIG_ESP_COEX_SW_COEXIST_ENABLE
            // Keep 802.15.4 polite (LOW priority) so Wi-Fi promiscuous beacon RX
            // and BLE passive scanning win airtime on the single 2.4 GHz radio.
            esp_ieee802154_coex_config_t coex = {
                .idle    = IEEE802154_IDLE,
                .txrx    = IEEE802154_LOW,
                .txrx_at = IEEE802154_LOW,
            };
            esp_ieee802154_set_coex_config(coex);
#endif
            esp_ieee802154_set_rx_when_idle(false);
            ESP_LOGW(TAG, "802.15.4 sensor/decoy radio starting (promisc RX + ED, respond=%d)", cfg->ieee154_respond);
            t0 = esp_log_timestamp();
            radio_up = true;
        }

        drain_rx_pans();

        uint8_t last_ch = 0;
        airtime_budget_t ab = airtime_compute_posture((aether_posture_t)cfg->posture,
                                                      cfg->airtime_adaptive,
                                                      jam_detect_alert(),
                                                      detector_alert(),
                                                      sentinel_lte_anomaly(),
                                                      world_sensor_drone_active());
        if (!ab.allow_tx || ab.pause_nonessential_tx) {
            // Silent Sensor / jam pause: skip ALL 802.15.4 decoy TX; take a polite
            // 40 ms promiscuous RX slice per channel, then sleep 460 ms so Wi-Fi
            // and BLE get >90% of the shared 2.4 GHz radio.
            s_rate = 0;
            s_thread_rate = 0;
            static uint8_t s_rx_ch = 11;
            static uint32_t s_ed_idle_last = 0;
            last_ch = s_rx_ch;
            esp_ieee802154_set_channel(last_ch);
            esp_ieee802154_receive();
            vTaskDelay(pdMS_TO_TICKS(40));
            drain_rx_pans();
            // The channel moves on once per energy measurement, so every one gets measured.
            bool next_ch = !cfg->jam_detect_enabled;
            if (cfg->jam_detect_enabled) {
                uint32_t nowt = esp_log_timestamp();
                if (nowt - s_ed_idle_last >= 1000u) {
                    if (measure_energy(last_ch, 16)) s_ed_idle_last = nowt;
                    next_ch = true;
                }
            }
            if (next_ch) s_rx_ch = (s_rx_ch >= 26) ? 11 : (uint8_t)(s_rx_ch + 1);
            esp_ieee802154_sleep();
            vTaskDelay(pdMS_TO_TICKS(460));
            continue;
        }

        bool sent_thread = false;

        // ---- Coherent Thread/Matter home ----
        // When enabled, ~2 of every 3 frames carry the Thread home: a periodic
        // beacon (the recognizable network advertisement) plus secured mesh data
        // frames (encrypted-looking chatter), with occasional broadcasts shaped
        // like MLE advertisements. Transmitted with CCA, never jamming.
        if (cfg->thread_enabled) {
            if (!s_thread_ready) {
                uint8_t ent[40];
                for (int i = 0; i < (int)sizeof(ent); i++) ent[i] = (uint8_t)(esp_random() & 0xff);
                thread_home_init(s_thread_homes, THREAD_HOME_COUNT,
                                 cfg->ieee154_chan_mask, ent, sizeof(ent));
                s_thread_ready = true;
                ESP_LOGW(TAG, "Thread home '%s' on ch %u (%u nodes)",
                         s_thread_homes[0].network_name, s_thread_homes[0].channel,
                         s_thread_homes[0].nnodes);
            }
            if ((step % 3) != 0) {
                thread_home_t *home = &s_thread_homes[0];
                last_ch = home->channel;
                esp_ieee802154_set_channel(last_ch);
                int n;
                if ((step % 30) == 1) {
                    n = thread_build_beacon(frame, home, seq++);  // network advertisement
                } else {
                    int src = (int)(esp_random() % home->nnodes);
                    int dst = ((step % 17) == 0) ? -1 : (int)(esp_random() % home->nnodes);
                    uint8_t pl[48];
                    uint8_t plen = (uint8_t)(16 + (esp_random() % 24));
                    for (int i = 0; i < plen; i++) pl[i] = (uint8_t)(esp_random() & 0xff);
                    n = thread_build_data(frame, home, src, dst, seq++,
                                          home->frame_counter++, pl, plen);
                }
                if (n > 0 && esp_ieee802154_transmit(frame, true) == ESP_OK) s_thr_sub++;
                else { s_skip++; if (s_cca_busy_iv < 0xFFFF) s_cca_busy_iv++; }
                sent_thread = true;
            }
        }

        // ---- Fake Zigbee PAN beacon (existing churn) ----
        if (!sent_thread) {
            last_ch = pick_channel(cfg->ieee154_chan_mask);
            esp_ieee802154_set_channel(last_ch);
            build_beacon(frame, seq++);
            if (esp_ieee802154_transmit(frame, true /* CCA: stay polite */) == ESP_OK) s_zig_sub++;
            else { s_skip++; if (s_cca_busy_iv < 0xFFFF) s_cca_busy_iv++; }
        }
        step++;

        uint32_t now = esp_log_timestamp();
        if (now - t0 >= 1000) {
            s_rate = s_zig_sub;
            s_thread_rate = s_thr_sub;
            ESP_LOGW(TAG, "154: %lu Zigbee + %lu Thread frames/sec on-air (%lu skipped, %lu cfm) last_ch=%u ED=%ddBm@ch%u",
                     (unsigned long)s_zig_sub, (unsigned long)s_thr_sub,
                     (unsigned long)s_skip, (unsigned long)s_done, last_ch,
                     (int)s_ed_power, s_ed_chan);
            s_zig_sub = 0;
            s_thr_sub = 0;
            s_done = 0;
            s_skip = 0;
            t0 = now;
        }

        // Base inter-beacon delay, modulated by breathing density and adaptive RF coexistence.
        uint32_t d = profiles_scale_interval(cfg->ieee154_beacon_ms, 10);
        d = airtime_scale_ms(d, ab.ieee154_scale_pct, 10, 60000);
        vTaskDelay(pdMS_TO_TICKS(d));

        // Passive jam sensing: occasional Energy-Detect dwell on the channel we just
        // beaconed on. Issued HERE — after the inter-beacon delay — so the radio is
        // idle (this iteration's async TX has completed during the delay) and ED is
        // not rejected for a busy radio. ~1/sec normally; ~4/sec while the Wi-Fi side
        // reports a trip, to cross-confirm. Only advance the timer when ED actually
        // started, then settle briefly so ED finishes before the next iteration's TX.
        if (cfg->jam_detect_enabled && last_ch) {
            extern bool jam_detect_wifi_trip(void);   // defined in jam_detect.c
            static uint32_t s_ed_last = 0;
            uint32_t nowt = esp_log_timestamp();
            uint32_t period = jam_detect_wifi_trip() ? 250u : 1000u;
            if (nowt - s_ed_last >= period) {
                esp_ieee802154_set_channel(last_ch);
                if (measure_energy(last_ch, 128)) s_ed_last = nowt;
            }
        }
    }
}

void decoys_154_start(void)
{
    // Priority 4: below the BLE decoy task (5) so BLE always wins CPU contention.
    xTaskCreate(task_154, "aether154", 4096, NULL, 4, NULL);
}

void decoys_154_drain_ed(jam_ed_sample_t *out)
{
    out->channel  = s_ed_chan;
    out->energy   = s_ed_power;
    out->ed_valid = s_ed_fresh;
    out->cca_busy = s_cca_busy_iv;
    out->tx_done  = s_tx_done_iv;
    s_ed_fresh = 0;
    s_cca_busy_iv = 0;
    s_tx_done_iv = 0;
}

#else  /* !AETHER_HAS_154 — chip has no 802.15.4 radio: no-op stubs */

#include "esp_log.h"
#include <string.h>

void decoys_154_start(void) {
    ESP_LOGI("aether-154", "802.15.4 radio not present on this chip; skipping");
}
void decoys_154_set_paused(bool paused) { (void)paused; }
uint32_t decoys_154_rate(void) { return 0; }
uint32_t decoys_154_thread_rate(void) { return 0; }
void decoys_154_drain_ed(jam_ed_sample_t *out) {
    if (out) { memset(out, 0, sizeof(*out)); out->ed_valid = 0; }
}

#endif /* AETHER_HAS_154 */
