// Remote alerting glue: the pure alert_core (rate-limit + format) plus an
// esp_http_client POST to the user's webhook. Gated by config; off by default.
#include "remote_alert.h"
#include "alert_core.h"
#include "config.h"
#include "detect_core.h"   // dc_tracker_t / dc_radio_t
#include "sentinel_uart.h"
#include "esp_http_client.h"
#include "esp_timer.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "aether-alert";
#define ALERT_COOLDOWN_MS 60000u

static alert_state_t s_alert;
static bool          s_init;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static alert_state_t *state(void)
{
    if (!s_init) { alert_init(&s_alert); s_init = true; }
    return &s_alert;
}

static const char *trk_name(uint8_t k)
{
    switch (k) {
        case DC_TRK_APPLE_FINDMY: return "Apple Find My";
        case DC_TRK_SAMSUNG:      return "Samsung SmartTag";
        case DC_TRK_TILE:         return "Tile";
        case DC_TRK_GOOGLE_FMDN:  return "Google Find My";
        default:                  return "device";
    }
}

// POST the message body to the configured webhook. Best-effort: fails cleanly if
// the STA has no upstream connectivity (see remote_alert.h).
static void post(const char *msg)
{
    aether_cfg_t cfg;
    config_snapshot(&cfg);
    bool delivered = false;
    if (cfg.alert_webhook[0] != '\0') {
        esp_http_client_config_t hcfg = {
            .url        = cfg.alert_webhook,
            .method     = HTTP_METHOD_POST,
            .timeout_ms = 5000,
        };
        esp_http_client_handle_t cl = esp_http_client_init(&hcfg);
        if (cl) {
            esp_http_client_set_header(cl, "Content-Type", "text/plain");
            esp_http_client_set_post_field(cl, msg, (int)strlen(msg));
            esp_err_t err = esp_http_client_perform(cl);
            if (err == ESP_OK) delivered = true;
            else ESP_LOGW(TAG, "alert POST failed: %s", esp_err_to_name(err));
            esp_http_client_cleanup(cl);
        }
    }
    if (!delivered && sentinel_can_relay_alert()) {
        sentinel_relay_alert(msg);
    }
}

static bool enabled(void)
{
    aether_cfg_t cfg;
    config_snapshot(&cfg);
    return cfg.alert_enabled && (cfg.alert_webhook[0] != '\0' || sentinel_can_relay_alert());
}

void remote_alert_follower(uint8_t radio, uint8_t tracker_kind, int8_t rssi, uint16_t minutes)
{
    if (!enabled()) return;
    if (!alert_should_send(state(), ALERT_FOLLOWER, now_ms(), ALERT_COOLDOWN_MS)) return;
    char msg[160];
    alert_format_follower(msg, sizeof(msg), trk_name(tracker_kind),
                          radio == DC_RADIO_WIFI, rssi, minutes);
    post(msg);
}

void remote_alert_jam(uint8_t band, int8_t peak_energy, uint16_t rate, uint16_t dur_s)
{
    if (!enabled()) return;
    if (!alert_should_send(state(), ALERT_JAM, now_ms(), ALERT_COOLDOWN_MS)) return;
    char msg[160];
    alert_format_jam(msg, sizeof(msg), band, peak_energy, rate, dur_s);
    post(msg);
}

void remote_alert_cell(uint8_t band, uint16_t pci, uint8_t flags, int16_t sig_dbm)
{
    if (!enabled()) return;
    if (!alert_should_send(state(), ALERT_CELL, now_ms(), ALERT_COOLDOWN_MS)) return;
    char msg[160];
    alert_format_cell(msg, sizeof(msg), band, pci, flags, sig_dbm);
    post(msg);
}

void remote_alert_drone(const char *src, const char *label, uint16_t freq_mhz, int8_t rssi)
{
    if (!enabled()) return;
    if (!alert_should_send(state(), ALERT_DRONE, now_ms(), ALERT_COOLDOWN_MS)) return;
    char msg[160];
    alert_format_drone(msg, sizeof(msg), src, label, freq_mhz, rssi);
    post(msg);
}

void remote_alert_rogue_ap(const char *ssid, uint8_t channel, int8_t rssi)
{
    if (!enabled()) return;
    if (!alert_should_send(state(), ALERT_ROGUE_AP, now_ms(), ALERT_COOLDOWN_MS)) return;
    char msg[160];
    alert_format_rogue_ap(msg, sizeof(msg), ssid, channel, rssi);
    post(msg);
}
