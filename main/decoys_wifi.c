// Wi-Fi decoys: a churning crowd of fake 802.11 probe requests.
//
// Realism is the point. Rather than spraying a fresh random MAC with one fixed
// Information-Element fingerprint on every frame (which a fingerprinter spots
// instantly — thousands of one-shot MACs that all share one signature), we keep
// a small POOL of virtual devices. Each has a stable identity for a while: a MAC
// (mostly locally-administered/randomized like modern phones, sometimes a real
// vendor OUI), a vendor PROFILE that drives its IE fingerprint and rates, and an
// optional "saved" SSID it occasionally probes for. Identities rotate on their
// own randomized lifetimes, the way real MAC randomization churns.
//
// With swarm mode on, a unit broadcasts one of its virtual devices so peers
// reproduce the exact same fake (MAC + profile + channel + SSID) — one coherent
// device seen from several vantage points.

#include "decoys_wifi.h"
#include "decoys_awdl.h"
#include "swarm.h"
#include "swarm_plan.h"
#include "profiles.h"
#include "persona.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "config.h"
#include "remote_alert.h"
#include "hw_caps.h"
#include "chan_plan.h"
#include "airtime_arb.h"
#include "detector.h"
#include "jam_detect.h"
#include "sentinel_uart.h"
#include "world_sensor.h"

static const char *TAG = "aether-wifi";
static volatile uint32_t s_rate = 0;
static volatile uint32_t s_awdl_rate = 0;     // last-second AWDL MIFs/s
static volatile bool s_paused = false;   // held true during a Wi-Fi mode switch

uint32_t decoys_wifi_rate(void) { return s_rate; }
uint32_t decoys_wifi_awdl_rate(void) { return s_awdl_rate; }
void decoys_wifi_set_paused(bool paused) { s_paused = paused; }

// ----------------------------------------------------------- AWDL cast
// A coherent cast of fake Apple devices. Each emits a broadcast Master
// Indication Frame (advertising AirDrop) on the 2.4 GHz AWDL social channel (6)
// about once per second; the cast is staggered so one MIF goes out every
// AWDL_PERIOD_MS / AWDL_CAST_SIZE. Driven from task_wifi because it owns the
// radio (same reason the swarm rendezvous lives here).
#define AWDL_SOCIAL_CHANNEL 6
#define AWDL_PERIOD_MS      1000
static awdl_device_t s_awdl_cast[AWDL_CAST_SIZE];
static bool          s_awdl_ready = false;

static void awdl_ensure_cast(void) {
    if (s_awdl_ready) return;
    uint8_t ent[32];
    for (int i = 0; i < (int)sizeof(ent); i++) ent[i] = (uint8_t)(esp_random() & 0xff);
    awdl_cast_init(s_awdl_cast, AWDL_CAST_SIZE, ent, sizeof(ent));
    s_awdl_ready = true;
}

// Swarm rendezvous: how often to park on SWARM_CHANNEL to exchange personas,
// and how long to dwell there listening for peers each time.
#define SWARM_RENDEZVOUS_MS 1000
#define SWARM_DWELL_MS      60

static void make_random_mac(uint8_t out[6]) {
    for (int i = 0; i < 6; i++) out[i] = (uint8_t)(esp_random() & 0xff);
    out[0] = (out[0] | 0x02) & 0xfe; // locally-administered, unicast
}

// Real 2.4 GHz scans land mostly on the non-overlapping channels 1/6/11, with
// the rest of the band seen far less often. Weight our picks the same way.
static uint8_t weighted_channel(void) {
    uint32_t r = esp_random() % 100;
    if (r < 30) return 1;
    if (r < 60) return 6;
    if (r < 85) return 11;
    return 1 + (esp_random() % 13); // 15%: spread across the whole band
}

// On a 5 GHz-capable chip (C5) occasionally hop to a 5 GHz channel so the probe
// flood and the promiscuous detector cover the upper band too; 2.4 GHz keeps its
// realistic 1/6/11 weighting. NOT HIL-verified — no C5 hardware; build- and
// host-logic-tested only (see chan_plan + test/chan_plan_test.c).
static uint8_t band_channel(void)
{
#if AETHER_HAS_WIFI_5G
    if ((esp_random() % 100) < 20) {
        uint8_t plan[32];
        size_t n = chan_plan_get(plan, sizeof(plan), 1);
        uint8_t five[16];
        size_t m = 0;
        for (size_t i = 0; i < n && m < sizeof(five); i++)
            if (chan_is_5ghz(plan[i])) five[m++] = plan[i];
        if (m) return five[esp_random() % m];
    }
#endif
    return weighted_channel();
}

// Every channel in turn, while an alert waits for its network: a rare one is heard soon too.
static uint8_t sweep_channel(void)
{
    static uint8_t n;
    return (uint8_t)(1 + n++ % 13);
}

// With several swarm nodes in range, bias this node's channel toward its assigned
// coverage subset ~half the time, so the fleet collectively watches the whole band
// (the promiscuous detector rides this channel). Falls back to realistic 1/6/11
// weighting when solo or swarm is off.
static uint8_t coverage_channel(const aether_cfg_t *cfg) {
    // Only every 4th hop sweeps: a flood or deauth is still found on the usual channels.
    static uint8_t hop;
    if (remote_alert_listening() && hop++ % 4 == 0) return sweep_channel();
    if (cfg->swarm_enabled) {
        int nodes = swarm_node_count();
        if (nodes > 1 && (esp_random() % 100) < 50) {
            uint8_t plan[16];
            int np = swarm_channel_plan(swarm_my_slot(), nodes, plan, sizeof(plan));
            if (np > 0) return plan[esp_random() % np];
        }
    }
    return band_channel();
}

// A plausible mix of carrier, venue and home-router-default SSIDs across a few
// regions, so directed probes don't all look American or all look like one ISP.
static const char *COMMON_SSIDS[] = {
    "Starbucks WiFi", "xfinitywifi", "attwifi", "McDonalds Free WiFi",
    "Guest", "Hilton Honors", "Marriott_Guest", "DeltaWifi",
    "Google Starbucks", "eduroam", "NETGEAR", "Linksys",
    "TP-Link_2.4GHz", "XFINITY", "HOME-WiFi", "AndroidAP",
    "CableWiFi", "Boingo Hotspot", "Telekom", "FRITZ!Box 7530",
    "BTWiFi-with-FON", "VM1234567", "SKY1A2B3", "Vodafone-A1B2",
};
#define NUM_COMMON_SSIDS (sizeof(COMMON_SSIDS) / sizeof(COMMON_SSIDS[0]))

// ----------------------------------------------------------- vendor profiles
// Each profile fixes the device-fingerprinting surface: the Supported-Rates set
// and a "tail" of Information Elements (Extended Rates, HT Capabilities, Extended
// Capabilities, vendor-specific tags) appended after the mandatory SSID / rates /
// DS-parameter elements. The internal IE length bytes are hand-checked to match.
typedef struct {
    const char    *name;
    const uint8_t *rates;     // Supported-Rates IE body (<= 8 bytes)
    uint8_t        rates_len;
    const uint8_t *tail;      // extra IEs appended verbatim
    uint8_t        tail_len;
    uint8_t        oui[3];    // vendor OUI used when this device isn't randomized
    uint8_t        oui_prob;  // % chance a device of this profile uses the real OUI
} wifi_profile_t;

// 1, 2, 5.5, 11 (basic) + a profile-specific OFDM tail.
static const uint8_t RATES_APPLE[]   = {0x82, 0x84, 0x8b, 0x96, 0x0c, 0x12, 0x18, 0x24};
static const uint8_t RATES_SAMSUNG[] = {0x82, 0x84, 0x8b, 0x96, 0x24, 0x30, 0x48, 0x6c};
static const uint8_t RATES_INTEL[]   = {0x82, 0x84, 0x8b, 0x96, 0x0c, 0x18, 0x30, 0x60};
static const uint8_t RATES_GENERIC[] = {0x82, 0x84, 0x8b, 0x96};

static const uint8_t TAIL_APPLE[] = {
    0x32, 0x04, 0x0c, 0x12, 0x18, 0x60,                         // Ext Supported Rates (4)
    0x2d, 0x1a, 0xef, 0x01, 0x1b, 0xff, 0xff, 0xff,             // HT Capabilities (26)
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x7f, 0x08, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x40, // Ext Capabilities (8)
    0xdd, 0x07, 0x00, 0x17, 0xf2, 0x0a, 0x00, 0x01, 0x04,       // Vendor: Apple (7)
};

static const uint8_t TAIL_SAMSUNG[] = {
    0x32, 0x04, 0x30, 0x48, 0x60, 0x6c,                         // Ext Supported Rates (4)
    0x2d, 0x1a, 0xad, 0x01, 0x17, 0xff, 0xff, 0xff,             // HT Capabilities (26)
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x7f, 0x08, 0x04, 0x00, 0x0a, 0x02, 0x01, 0x00, 0x00, 0x40, // Ext Capabilities (8)
    0xdd, 0x09, 0x00, 0x10, 0x18, 0x02, 0x00, 0x00, 0x10, 0x00, 0x00, // Vendor: Broadcom (9)
};

static const uint8_t TAIL_INTEL[] = {
    0x32, 0x04, 0x30, 0x48, 0x60, 0x6c,                         // Ext Supported Rates (4)
    0x2d, 0x1a, 0x2c, 0x01, 0x03, 0xff, 0xff, 0x00,             // HT Capabilities (26)
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x7f, 0x0a, 0x04, 0x00, 0x08, 0x84, 0x00, 0x00,             // Ext Capabilities (10)
    0x00, 0x40, 0x00, 0x40,
};

static const wifi_profile_t PROFILES[] = {
    { "apple",   RATES_APPLE,   sizeof(RATES_APPLE),   TAIL_APPLE,   sizeof(TAIL_APPLE),   {0xac, 0xbc, 0x32}, 15 },
    { "samsung", RATES_SAMSUNG, sizeof(RATES_SAMSUNG), TAIL_SAMSUNG, sizeof(TAIL_SAMSUNG), {0x5c, 0x0a, 0x5b}, 15 },
    { "intel",   RATES_INTEL,   sizeof(RATES_INTEL),   TAIL_INTEL,   sizeof(TAIL_INTEL),   {0x5c, 0x51, 0x4f}, 25 },
    { "generic", RATES_GENERIC, sizeof(RATES_GENERIC), NULL,         0,                    {0x3c, 0x5a, 0xb4}, 65 },
};
#define NUM_PROFILES (sizeof(PROFILES) / sizeof(PROFILES[0]))

// ------------------------------------------------------- virtual device pool
#define WIFI_POOL_SIZE 8

typedef struct {
    uint8_t  mac[6];
    uint8_t  profile;
    char     ssid[32];
    uint8_t  ssid_len;   // 0 = no saved network (wildcard probes only)
    uint32_t born_ms;
    uint32_t life_ms;    // identity lifetime before the MAC/profile rotates
} vdev_t;

static vdev_t s_pool[WIFI_POOL_SIZE];
static bool   s_pool_ready = false;

// Shared coherent persona roster: one stable population that BOTH the Wi-Fi vendor
// mix (below) and the AWDL cast draw from, so a passive logger correlating radios
// sees a consistent crowd (Apple personas probe with Apple IEs AND do AirDrop).
static persona_t s_roster[WIFI_POOL_SIZE];

static void roster_init_once(void) {
    uint8_t ent[WIFI_POOL_SIZE];
    for (int i = 0; i < WIFI_POOL_SIZE; i++) ent[i] = (uint8_t)(esp_random() & 0xff);
    persona_roster_init(s_roster, WIFI_POOL_SIZE, ent, sizeof(ent));
    // Guarantee at least one Apple persona so the (always-on) AWDL cast keeps a
    // coherent home even on an unlucky all-non-Apple draw.
    bool apple = false;
    for (int i = 0; i < WIFI_POOL_SIZE; i++) if (s_roster[i].does_awdl) { apple = true; break; }
    if (!apple) {
        s_roster[0].klass = PERSONA_APPLE_PHONE;
        s_roster[0].wifi_profile = 0;
        s_roster[0].does_awdl = true;
    }
}

static bool roster_has_apple(void) {
    for (int i = 0; i < WIFI_POOL_SIZE; i++) if (s_roster[i].does_awdl) return true;
    return false;
}

static void vdev_spawn(vdev_t *d, uint32_t now) {
    // Draw this device's vendor from the shared persona roster so the Wi-Fi mix
    // coheres with the AWDL cast (both sourced from the same personas).
    const persona_t *pp = &s_roster[esp_random() % WIFI_POOL_SIZE];
    d->profile = (uint8_t)(pp->wifi_profile % NUM_PROFILES);
    const wifi_profile_t *p = &PROFILES[d->profile];

    if ((esp_random() % 100) < p->oui_prob) {
        memcpy(d->mac, p->oui, 3);                           // real globally-administered OUI
        for (int i = 3; i < 6; i++) d->mac[i] = (uint8_t)(esp_random() & 0xff);
    } else {
        make_random_mac(d->mac);                             // randomized like a modern phone
    }

    if ((esp_random() % 100) < 45) {                         // ~45% "remember" a network
        const char *s = COMMON_SSIDS[esp_random() % NUM_COMMON_SSIDS];
        d->ssid_len = (uint8_t)strlen(s);
        memcpy(d->ssid, s, d->ssid_len);
    } else {
        d->ssid_len = 0;
    }

    d->born_ms = now;
    d->life_ms = 60000 + (esp_random() % 240000);            // 1..5 min identity
}

static void vdev_age(vdev_t *d, uint32_t now) {
    if (now - d->born_ms >= d->life_ms) vdev_spawn(d, now);
}

static void vdev_pool_init(uint32_t now) {
    if (s_pool_ready) return;
    roster_init_once();                                       // build the shared roster first
    for (int i = 0; i < WIFI_POOL_SIZE; i++) vdev_spawn(&s_pool[i], now);
    s_pool_ready = true;
}

// ----------------------------------------------------------- frame assembly
// Builds a probe request for `mac`/`prof` on `ch`, optionally directed at `ssid`.
// Returns the frame length (always <= ~140 bytes, well within `frame[256]`).
static int build_probe(uint8_t *frame, const uint8_t mac[6], const wifi_profile_t *prof,
                       const char *ssid, uint8_t ssid_len, uint8_t ch) {
    memset(frame, 0, 256);
    frame[0] = 0x40; // FC: Probe Request
    frame[1] = 0x00;
    memset(&frame[4], 0xff, 6);  // Dest: broadcast
    memcpy(&frame[10], mac, 6);  // Src
    memset(&frame[16], 0xff, 6); // BSSID: broadcast
    // frame[22..23] sequence: left 0; esp_wifi_80211_tx(en_sys_seq=true) fills it

    int idx = 24;

    frame[idx++] = 0x00;          // Tag: SSID
    frame[idx++] = ssid_len;
    if (ssid_len > 0) {
        memcpy(&frame[idx], ssid, ssid_len);
        idx += ssid_len;
    }

    frame[idx++] = 0x01;          // Tag: Supported Rates
    frame[idx++] = prof->rates_len;
    memcpy(&frame[idx], prof->rates, prof->rates_len);
    idx += prof->rates_len;

    frame[idx++] = 0x03;          // Tag: DS Parameter Set
    frame[idx++] = 0x01;
    frame[idx++] = ch;

    if (prof->tail_len > 0) {     // profile fingerprint (HT caps, vendor tags, ...)
        memcpy(&frame[idx], prof->tail, prof->tail_len);
        idx += prof->tail_len;
    }

    return idx;
}

static void task_wifi(void *arg) {
    ESP_LOGW(TAG, "Wi-Fi decoys starting (%u profiles, %d virtual devices)",
             (unsigned)NUM_PROFILES, WIFI_POOL_SIZE);
    uint8_t frame[256];
    uint32_t t0 = esp_log_timestamp();
    uint32_t sent = 0;
    uint32_t last_rendezvous = 0;
    uint32_t rr = 0; // round-robin cursor over the device pool
    uint32_t last_awdl = 0;     // last AWDL MIF emission (ms)
    uint32_t awdl_cursor = 0;   // round-robin over the AWDL cast
    uint32_t awdl_sent = 0;     // AWDL MIFs sent this second

    for (;;) {
        const aether_cfg_t *cfg = config_get();
        if (!cfg->wifi_enabled) {
            s_rate = 0;
            // Nothing else changes the channel now, and the alert network must be heard before it is joined.
            // 300 ms in every 2 s: each second still hears `home`, where the jam detector learned its quiet
            // level. 0: the sniffer is there; a session or the web UI may delay the way back.
            static uint8_t home;
            wifi_second_chan_t second;
            if (!s_paused && !home && remote_alert_listening() && esp_wifi_get_channel(&home, &second) == ESP_OK) {
                esp_wifi_set_channel(sweep_channel(), WIFI_SECOND_CHAN_NONE);
                vTaskDelay(pdMS_TO_TICKS(300));
            }
            if (!s_paused && home && esp_wifi_set_channel(home, WIFI_SECOND_CHAN_NONE) == ESP_OK) home = 0;
            vTaskDelay(pdMS_TO_TICKS(1700));
            continue;
        }
        if (s_paused) {                      // Wi-Fi mode switch in progress — keep off the radio
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        uint32_t now = esp_log_timestamp();
        vdev_pool_init(now);

        wifi_mode_t mode;
        bool ap_active = (esp_wifi_get_mode(&mode) == ESP_OK && mode == WIFI_MODE_APSTA);

        airtime_budget_t ab = airtime_compute_posture((aether_posture_t)cfg->posture,
                                                      cfg->airtime_adaptive,
                                                      jam_detect_alert(),
                                                      detector_alert(),
                                                      sentinel_lte_anomaly(),
                                                      world_sensor_drone_active());
        bool can_tx = ab.allow_tx && !ab.pause_nonessential_tx;

        // ---- Swarm rendezvous ----
        // Park briefly on the shared channel to announce one of our virtual
        // devices and listen for peers, so ESP-NOW frames land. Skipped while
        // the maintenance AP pins us to channel 1.
        if (cfg->swarm_enabled && !ap_active) {
            if (now - last_rendezvous >= SWARM_RENDEZVOUS_MS) {
                esp_wifi_set_channel(SWARM_CHANNEL, WIFI_SECOND_CHAN_NONE);

                vdev_t *d = &s_pool[esp_random() % WIFI_POOL_SIZE];
                vdev_age(d, now);

                swarm_persona_t mine = {0};
                mine.type    = SWARM_MSG_WIFI_PROBE;
                memcpy(mine.mac, d->mac, 6);
                mine.profile = d->profile;
                mine.channel = 1 + (esp_random() % 13);
                if (d->ssid_len > 0) {
                    mine.ssid_len    = d->ssid_len;
                    memcpy(mine.ssid, d->ssid, d->ssid_len);
                    mine.is_directed = 1;
                }
                if (can_tx) swarm_broadcast_persona(&mine);

                vTaskDelay(pdMS_TO_TICKS(SWARM_DWELL_MS)); // catch peers' broadcasts
                last_rendezvous = now;
            }
        }

        // ---- Apple AWDL (AirDrop) cast ----
        // Park on the AWDL social channel and emit one cast member's broadcast
        // Master Indication Frame. Skipped while the maintenance AP pins channel 1.
        if (can_tx && cfg->awdl_enabled && !ap_active && roster_has_apple()) {
            awdl_ensure_cast();
            if (now - last_awdl >= AWDL_PERIOD_MS / AWDL_CAST_SIZE) {
                awdl_device_t *d = &s_awdl_cast[awdl_cursor++ % AWDL_CAST_SIZE];
                esp_wifi_set_channel(AWDL_SOCIAL_CHANNEL, WIFI_SECOND_CHAN_NONE);
                uint32_t ts = now * 1000;   // monotonic-ish timestamp (us-ish)
                int alen = awdl_build_mif(frame, d, s_awdl_cast[0].mac, ts, ts + 2000);
                if (alen > 0 && esp_wifi_80211_tx(WIFI_IF_STA, frame, alen, true) == ESP_OK) {
                    awdl_sent++;
                }
                d->aw_seq++;
                last_awdl = now;
            }
        }

        if (!can_tx) {
            // Nothing is on air, so the reported rates must not stay at their last value.
            s_rate = 0;
            s_awdl_rate = 0;
            sent = 0;
            awdl_sent = 0;
            t0 = now;
            // Silent Sensor / pause mode: keep hopping channels gently for passive
            // beacon / RemoteID / Evil-Twin sniffing without emitting any TX.
            if (!ap_active) {
                esp_wifi_set_channel(coverage_channel(cfg), WIFI_SECOND_CHAN_NONE);
            }
            vTaskDelay(pdMS_TO_TICKS(250));
            continue;
        }

        // ---- Pick this probe's identity ----
        // Mirror a peer's persona if one is queued (so the fleet reproduces the
        // same fake across locations), else use one of our own virtual devices.
        const wifi_profile_t *prof;
        const char *ssid = NULL;
        uint8_t ssid_len = 0;
        uint8_t mac[6];
        uint8_t ch = 0;   // a mirrored probe's channel; ours are picked for each probe below
        bool mirrored = false;

        swarm_persona_t rp;
        if (cfg->swarm_enabled && swarm_receive_persona(&rp)) {
            mirrored = true;
            memcpy(mac, rp.mac, 6);
            prof = &PROFILES[rp.profile % NUM_PROFILES];
            ch = rp.channel ? rp.channel : 1;
            if (rp.is_directed && rp.ssid_len > 0 && rp.ssid_len <= sizeof(rp.ssid)) {
                ssid = rp.ssid;
                ssid_len = rp.ssid_len;
            }
        } else {
            vdev_t *d = &s_pool[rr++ % WIFI_POOL_SIZE];
            vdev_age(d, now);
            memcpy(mac, d->mac, 6);
            prof = &PROFILES[d->profile];
            // A real device mostly sends wildcard probes; occasionally it asks
            // for a saved network by name.
            if (d->ssid_len > 0 && (esp_random() % 100) < 35) {
                ssid = d->ssid;
                ssid_len = d->ssid_len;
            }
        }

        // A real device doing an active scan fires a few probes across several
        // channels back-to-back, then goes quiet. Mirror/AP probes stay single
        // (their channel is fixed); our own devices burst ~30% of the time.
        int burst = 1;
        if (!ap_active && !mirrored && (esp_random() % 100) < 30) {
            burst = 2 + (esp_random() % 2); // 2-3 probes in the sweep
        }

        for (int b = 0; b < burst; b++) {
            uint8_t bch = ap_active ? 1 : (mirrored ? ch : coverage_channel(cfg));
            esp_wifi_set_channel(bch, WIFI_SECOND_CHAN_NONE);
            int len = build_probe(frame, mac, prof, ssid, ssid_len, bch);
            if (esp_wifi_80211_tx(WIFI_IF_STA, frame, len, true) == ESP_OK) {
                sent++;
            }
            if (b + 1 < burst) {
                vTaskDelay(pdMS_TO_TICKS(5 + (esp_random() % 10))); // 5-14 ms intra-burst gap
            }
        }

        if (now - t0 >= 1000) {
            s_rate = sent;
            s_awdl_rate = awdl_sent;
            ESP_LOGW(TAG, "Wi-Fi: %lu probe requests/sec + %lu AWDL MIFs/sec on-air",
                     (unsigned long)sent, (unsigned long)awdl_sent);
            sent = 0;
            awdl_sent = 0;
            t0 = now;
        }

        // Base pacing, modulated by breathing density and adaptive RF coexistence.
        uint32_t delay = profiles_scale_interval(cfg->wifi_interval_ms, 10);
        delay = airtime_scale_ms(delay, ab.wifi_scale_pct, 10, 60000);

        // +/- 15% random jitter to mimic human/OS timing variation
        int32_t jitter = (int32_t)delay * 15 / 100;
        if (jitter > 0) {
            int32_t offset = (esp_random() % (jitter * 2 + 1)) - jitter;
            delay = (uint32_t)((int32_t)delay + offset);
        }

        vTaskDelay(pdMS_TO_TICKS(delay));
    }
}

void decoys_wifi_start(void) {
    // Priority 4 (same as 154) so it's below BLE. Swarm/ESP-NOW is initialized
    // once at boot in app_main, independent of whether Wi-Fi decoys run.
    xTaskCreate(task_wifi, "aether_wifi", 4096, NULL, 4, NULL);
}
