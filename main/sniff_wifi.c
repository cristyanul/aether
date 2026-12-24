#include "sniff_wifi.h"
#include "detector.h"
#include "config.h"
#include "jam_core.h"
#include "fingerprint.h"
#include "pcap_capture.h"
#include "drone_detect.h"
#include "world_sensor.h"
#include "finder.h"
#include "nearby.h"
#include "esp_wifi.h"
#include "esp_log.h"
#include <string.h>

_Static_assert(sizeof(wifi_pkt_rx_ctrl_t) + WIFI_FRAME_MAX <= 1600, "drone parsers would read past the buffer");

static const char *TAG = "aether-snwifi";

// Wi-Fi jam sensing counts MGMT frames per interval (a flood = an attack). The
// ESP32-C6 reports a constant rx_ctrl.noise_floor (claimed for an earlier version), so RF-energy
// jamming is left to the 802.15.4 ED path; here we only count frames.
static volatile uint32_t s_good;        // all MGMT frames this interval
static volatile uint32_t s_deauth;      // deauth (0xC0) + disassoc (0xA0) this interval
static volatile uint8_t  s_last_ch;     // last channel a frame arrived on

static void rx_cb(void *buf, wifi_promiscuous_pkt_type_t type)
{
    if (type != WIFI_PKT_MGMT && type != WIFI_PKT_DATA) return;
    const wifi_promiscuous_pkt_t *p = (const wifi_promiscuous_pkt_t *)buf;
    if (p->rx_ctrl.sig_len < 24) return;   // shorter than a full 802.11 MGMT header — malformed
    const uint8_t *f = p->payload;
    finder_heard(DC_RADIO_WIFI, &f[10], p->rx_ctrl.rssi, p->rx_ctrl.channel);
    nearby_wifi(f, p->rx_ctrl.sig_len, p->rx_ctrl.rssi, p->rx_ctrl.channel);
    // Data frames tell who is around, no more: everything below judges and counts management frames.
    if (type == WIFI_PKT_DATA) return;
    // Jam-sensing health stats — for ALL mgmt frames, independent of follower detection.
    // Runs before the detect_enabled gate so the jam detector keeps sensing the Wi-Fi
    // band even when follower detection is toggled off. Beacons (0x80) counted too.
    // Atomic increments: rx_cb runs in the Wi-Fi driver task, drained concurrently
    // by the jam-detect task; a plain ++ would lose counts under a flood — exactly
    // when the numbers matter most.
    __atomic_fetch_add(&s_good, 1, __ATOMIC_RELAXED);
    s_last_ch = p->rx_ctrl.channel;
    if (f[0] == 0xC0 || f[0] == 0xA0) {
        __atomic_fetch_add(&s_deauth, 1, __ATOMIC_RELAXED); // deauth / disassoc
        // Unicast (non-broadcast) deauth/disassoc -> targeted client kickoff
        if (memcmp(&f[4], "\xff\xff\xff\xff\xff\xff", 6) != 0) {
            world_sensor_on_targeted_deauth();
        }
        pcap_capture_push(f, (uint16_t)(p->rx_ctrl.sig_len > 256 ? 256 : p->rx_ctrl.sig_len));
    }

    // A camera that has joined a network sends no beacons, but now and then another management frame.
    if (f[0] != 0x80 && f[0] != 0x50) world_sensor_on_wifi_sender(&f[10], p->rx_ctrl.rssi);

    // Passive World-of-Tech & Drone/RemoteID/Evil-Twin beacon & probe-resp sensing (always on).
    if (f[0] == 0x80) detector_report_ap(&f[16], p->rx_ctrl.rssi);
    if ((f[0] == 0x80 || f[0] == 0x50) && p->rx_ctrl.sig_len >= 36 + 4) {
        const uint8_t *bssid = &f[16];
        uint16_t cap = (uint16_t)f[34] | ((uint16_t)f[35] << 8);
        bool encrypted = (cap & 0x0010u) != 0;
        size_t ies_len = drone_wifi_body_len(p->rx_ctrl.sig_len, 36);   // Remote ID can come last
        const uint8_t *ies = (ies_len > 0) ? &f[36] : NULL;
        const char *ssid = NULL;
        size_t ssid_len = 0;
        if (ies && ies_len >= 2 && ies[0] == 0x00 && 2u + ies[1] <= ies_len) {
            ssid = (const char *)&ies[2];
            ssid_len = ies[1];
        }
        world_sensor_on_wifi_beacon(bssid, p->rx_ctrl.rssi, p->rx_ctrl.channel,
                                    encrypted, ssid, ssid_len, ies, ies_len);
    } else if (f[0] == 0xD0 && p->rx_ctrl.sig_len >= 24 + 6 + 4) {
        // Wi-Fi Action frame (NAN Service Discovery RemoteID)
        world_sensor_on_wifi_action(&f[10], p->rx_ctrl.rssi, p->rx_ctrl.channel,
                                    &f[24], drone_wifi_body_len(p->rx_ctrl.sig_len, 24));
        pcap_capture_push(f, (uint16_t)(p->rx_ctrl.sig_len > 256 ? 256 : p->rx_ctrl.sig_len));
    }

    // Follower detection (probe-only) — gated by its own flag.
    if (!config_get()->detect_enabled) return;   // detection toggled off — drop
    // Probe Request only: frame-control byte 0 == 0x40 (type=mgmt, subtype=probe-req).
    if (f[0] != 0x40) return;
    const uint8_t *src = &f[10]; // addr2 = transmitter
    int ies_len = p->rx_ctrl.sig_len - 24 - 4; // minus header and FCS
    if (ies_len > 256) ies_len = 256;
    const uint8_t *ies = (ies_len > 0) ? &f[24] : NULL;

    dc_sighting_t s = {0};
    s.radio   = DC_RADIO_WIFI;
    memcpy(s.id, src, 6);
    s.rotating = (src[0] & 0x02) != 0;   // locally administered = randomised
    s.rssi    = p->rx_ctrl.rssi;
    s.channel = p->rx_ctrl.channel;
    s.fp      = ies ? fp_wifi_probe(ies, ies_len) : 0;
    s.tracker_kind = DC_TRK_NONE;
    detector_report_sighting(&s);
}

void sniff_wifi_drain_health(jam_wifi_sample_t *out)
{
    // Atomic read-and-clear so an increment landing between the read and the reset
    // isn't silently dropped.
    uint32_t good   = __atomic_exchange_n(&s_good, 0, __ATOMIC_RELAXED);
    uint32_t deauth = __atomic_exchange_n(&s_deauth, 0, __ATOMIC_RELAXED);
    uint8_t  ch     = s_last_ch;

    out->good_frames   = (good   > 0xFFFF) ? 0xFFFF : (uint16_t)good;
    out->deauth_frames = (deauth > 0xFFFF) ? 0xFFFF : (uint16_t)deauth;
    out->channel       = ch;
    bool on = false;   // off while the web page is served or a scan runs
    out->sniffing      = esp_wifi_get_promiscuous(&on) == ESP_OK && on;
    out->sent          = false;   // jam_detect knows whether Aether may transmit
}

void sniff_wifi_start(void)
{
    // Data frames too: a camera that has joined a network sends little else.
    wifi_promiscuous_filter_t filt = {
        .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA,
    };
    esp_wifi_set_promiscuous_filter(&filt);
    esp_wifi_set_promiscuous_rx_cb(rx_cb);
    esp_wifi_set_promiscuous(true);
    ESP_LOGW(TAG, "Wi-Fi sniffer on (rides decoy channel hopping)");
}
