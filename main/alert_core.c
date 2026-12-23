// Pure alert rate-limit + formatting. No FreeRTOS/esp_* — host-tested (see
// test/alert_core_test.c). remote_alert.c drives it and does the esp_http_client POST.
#include "alert_core.h"
#include <stdio.h>
#include <string.h>

void alert_init(alert_state_t *s) { memset(s, 0, sizeof(*s)); }

bool alert_should_send(alert_state_t *s, uint8_t kind, uint32_t now_ms, uint32_t cooldown_ms)
{
    if (kind >= ALERT_KIND_COUNT) return false;
    // Wraparound-safe: (now - (last + cooldown)) < 0 means still cooling down.
    if (s->sent[kind] && (int32_t)(now_ms - (s->last_ms[kind] + cooldown_ms)) < 0)
        return false;
    s->sent[kind]    = true;
    s->last_ms[kind] = now_ms;
    return true;
}

void alert_clean_text(char *s)
{
    for (; *s; s++) {
        if ((unsigned char)*s < 0x20 || *s == 0x7F) *s = '?';
    }
}

int alert_format_follower(char *buf, size_t n, const char *kind_name,
                          int radio_wifi, int rssi, int minutes)
{
    return snprintf(buf, n, "aether: follower detected (%s, %s, %d dBm, %d min)",
                    radio_wifi ? "Wi-Fi" : "BLE", kind_name ? kind_name : "device",
                    rssi, minutes);
}

int alert_format_jam(char *buf, size_t n, unsigned band, int peak_dbm,
                     unsigned rate, unsigned dur_s)
{
    // Band mask (jam_core.h), with the same names as the web page.
    static const char *const names[8] = {
        "unknown", "Wi-Fi flood or deauth", "802.15.4", "Wi-Fi flood or deauth + 802.15.4",
        "SDR", "Wi-Fi flood or deauth + SDR", "802.15.4 + SDR", "Wi-Fi flood or deauth + 802.15.4 + SDR",
    };
    const char *b = names[band & 7u];
    return snprintf(buf, n, "aether: RF jam detected (%s, %d dBm, %u/s, %us)",
                    b, peak_dbm, rate, dur_s);
}

int alert_format_cell(char *buf, size_t n, unsigned band, unsigned pci,
                      unsigned flags, int sig_dbm)
{
    return snprintf(buf, n, "aether: LTE anomaly B%u PCI %u (flags=0x%02x, %d dB)",
                    band, pci, flags, sig_dbm);
}

int alert_format_drone(char *buf, size_t n, const char *src, const char *label,
                       unsigned freq_mhz, int rssi)
{
    int len = snprintf(buf, n, "aether: drone/VTX (%s, %s, %u MHz, %d dBm)",
                       src ? src : "RF", label ? label : "unknown", freq_mhz, rssi);
    if (n) alert_clean_text(buf);
    return len;
}

int alert_format_rogue_ap(char *buf, size_t n, const char *ssid,
                          unsigned channel, int rssi)
{
    int len = snprintf(buf, n, "aether: rogue AP / Evil Twin ('%s', ch %u, %d dBm)",
                       ssid ? ssid : "", channel, rssi);
    if (n) alert_clean_text(buf);
    return len;
}
