// world_sensor.c — Thread-safe glue for passive Drone/VTX & World-of-Tech sensing.

#include "world_sensor.h"

#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "config.h"
#include "events.h"
#include "remote_alert.h"
#include "alert_core.h"   // alert_clean_text, alert_ssid_same
#include "swarm.h"

static const char *TAG = "aether-world";

static SemaphoreHandle_t s_lock;
static drone_state_t     s_drones;
static tech_state_t      s_tech;
static bool              s_frozen = false;
static uint32_t          s_frozen_ms = 0;

static portMUX_TYPE s_net_mux = portMUX_INITIALIZER_UNLOCKED;
static struct { char ssid[33]; uint8_t bssid[6]; uint8_t channel; uint32_t ms; } s_net;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

void world_sensor_set_frozen(bool frozen)
{
    if (!s_lock) { s_frozen = frozen; return; }
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        if (frozen && !s_frozen) s_frozen_ms = now_ms();
        s_frozen = frozen;
        xSemaphoreGive(s_lock);
    }
}

// Runs in the Wi-Fi task. An open access point with the right name is never joined, so it is not noted
// either: it must not replace the real one.
static void note_alert_net(const uint8_t bssid[6], uint8_t heard_on, bool encrypted,
                           const char *ssid, size_t ssid_len, const uint8_t *ies, size_t ies_len)
{
    const char *want = config_get()->sta_ssid;
    if (!want[0] || !encrypted || !ssid || ssid_len > 32 || memchr(ssid, 0, ssid_len) ||
        !alert_ssid_same(want, ssid, ssid_len)) return;
    uint8_t channel = alert_beacon_channel(ies, ies_len, heard_on);
    if (!channel) return;
    uint32_t t = now_ms();
    taskENTER_CRITICAL(&s_net_mux);
    memcpy(s_net.ssid, ssid, ssid_len);
    s_net.ssid[ssid_len] = '\0';
    memcpy(s_net.bssid, bssid, 6);
    s_net.channel = channel;
    s_net.ms = t;
    taskEXIT_CRITICAL(&s_net_mux);
}

bool world_sensor_alert_net(uint8_t bssid[6], uint8_t *channel, uint32_t *heard_ms, char ssid[33])
{
    taskENTER_CRITICAL(&s_net_mux);
    bool heard = s_net.ssid[0] && alert_ssid_same(config_get()->sta_ssid, s_net.ssid, strlen(s_net.ssid));
    if (ssid) memcpy(ssid, s_net.ssid, sizeof(s_net.ssid));
    memcpy(bssid, s_net.bssid, 6);
    *channel = s_net.channel;
    *heard_ms = s_net.ms;
    taskEXIT_CRITICAL(&s_net_mux);
    return heard;
}

void world_sensor_start(void)
{
    if (s_lock) return;
    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) { ESP_LOGE(TAG, "alloc failed"); return; }
    drone_init(&s_drones);
    tech_init(&s_tech);
    ESP_LOGI(TAG, "world sensor started (drones/VTX + ecosystem census + evil-twin)");
}

void world_sensor_on_ble(const uint8_t mac[6], int8_t rssi,
                         const uint8_t *adv, uint8_t len)
{
    if (!s_lock || !mac || !adv || len == 0) return;
    bool new_drone = false;
    drone_rec_t rec = {0};
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
        uint32_t t = now_ms();
        tech_classify_ble(&s_tech, mac, rssi, adv, len, t);
        new_drone = drone_ingest_ble(&s_drones, mac, rssi, adv, len, t);
        if (new_drone && s_drones.ntracks > 0) {
            drone_rec_t tmp[1];
            if (drone_get_active(&s_drones, tmp, 1, t) > 0) rec = tmp[0];
        }
        xSemaphoreGive(s_lock);
    }
    if (new_drone) {
        events_record_drone(DRONE_SRC_BLE_RID, rssi, rec.freq_mhz ? rec.freq_mhz : 2402);
        remote_alert_drone(drone_src_name(DRONE_SRC_BLE_RID),
                           rec.label[0] ? rec.label : "RemoteID",
                           rec.freq_mhz ? rec.freq_mhz : 2402, rssi);
        swarm_intel_t si = {0};
        si.kind = SWARM_INTEL_DRONE;
        si.rssi = rssi;
        si.freq_or_band = rec.freq_mhz ? rec.freq_mhz : 2402;
        si.aux = DRONE_SRC_BLE_RID;
        strncpy(si.label, rec.label[0] ? rec.label : "BLE-RID", sizeof(si.label) - 1);
        swarm_broadcast_intel(&si);
    }
}

void world_sensor_on_wifi_beacon(const uint8_t bssid[6], int8_t rssi,
                                 uint8_t channel, bool encrypted,
                                 const char *ssid, size_t ssid_len,
                                 const uint8_t *ies, size_t ies_len)
{
    if (!s_lock || !bssid) return;
    bool evil_raised = false;
    bool new_drone = false;
    uint16_t drone_freq = 0;
    uint8_t drone_src = DRONE_SRC_WIFI_OUI;
    char label[24] = "WiFi-Drone";
    char evil_ssid[33] = {0};

    note_alert_net(bssid, channel, encrypted, ssid, ssid_len, ies, ies_len);

    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
        uint32_t t = now_ms();
        tech_classify_wifi_beacon_ex(&s_tech, bssid, rssi, channel, encrypted,
                                     ssid, ssid_len, ies, ies_len, t, &evil_raised);
        if (evil_raised && ssid && ssid_len > 0) {
            size_t cp = ssid_len > 32 ? 32 : ssid_len;
            memcpy(evil_ssid, ssid, cp);
            evil_ssid[cp] = '\0';
        }
        new_drone = drone_ingest_wifi(&s_drones, bssid, rssi, channel, ies, ies_len, t);
        if (new_drone) {
            drone_rec_t tmp[1];
            if (drone_get_active(&s_drones, tmp, 1, t) > 0) {
                drone_freq = tmp[0].freq_mhz;
                drone_src = tmp[0].src;
                if (tmp[0].label[0]) {
                    strncpy(label, tmp[0].label, sizeof(label) - 1);
                    label[sizeof(label) - 1] = '\0';
                }
            }
        }
        xSemaphoreGive(s_lock);
    }

    // SSIDs from the air: no control characters into the serial log, the event log or an alert.
    alert_clean_text(evil_ssid);
    alert_clean_text(label);

    if (evil_raised) {
        ESP_LOGW(TAG, "Evil-Twin AP detected: '%s' ch=%u rssi=%d", evil_ssid, channel, rssi);
        events_record_rogue_ap(channel, rssi, evil_ssid);
        remote_alert_rogue_ap(evil_ssid, channel, rssi);
    }
    if (new_drone) {
        events_record_drone(drone_src, rssi, drone_freq);
        remote_alert_drone(drone_src_name(drone_src), label, drone_freq, rssi);
        swarm_intel_t si = {0};
        si.kind = SWARM_INTEL_DRONE;
        si.rssi = rssi;
        si.freq_or_band = drone_freq;
        si.aux = drone_src;
        strncpy(si.label, label, sizeof(si.label) - 1);
        swarm_broadcast_intel(&si);
    }
}

void world_sensor_on_wifi_action(const uint8_t src[6], int8_t rssi,
                                 uint8_t channel, const uint8_t *body,
                                 size_t body_len)
{
    if (!s_lock || !src || !body || body_len == 0) return;
    bool new_drone = false;
    uint16_t drone_freq = 0;
    char label[24] = "WiFi-NAN";

    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
        uint32_t t = now_ms();
        new_drone = drone_ingest_wifi_nan(&s_drones, src, rssi, channel, body, body_len, t);
        if (new_drone) {
            drone_rec_t tmp[1];
            if (drone_get_active(&s_drones, tmp, 1, t) > 0) {
                drone_freq = tmp[0].freq_mhz;
                if (tmp[0].label[0]) {
                    strncpy(label, tmp[0].label, sizeof(label) - 1);
                    label[sizeof(label) - 1] = '\0';
                }
            }
        }
        xSemaphoreGive(s_lock);
    }

    alert_clean_text(label);

    if (new_drone) {
        events_record_drone(DRONE_SRC_WIFI_NAN, rssi, drone_freq);
        remote_alert_drone(drone_src_name(DRONE_SRC_WIFI_NAN), label, drone_freq, rssi);
    }
}

void world_sensor_on_vtx(uint16_t freq_mhz, uint8_t bw_mhz,
                         int8_t peak_dbm, uint8_t kind)
{
    if (!s_lock) return;
    bool is_new = false;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(20)) == pdTRUE) {
        is_new = drone_ingest_vtx(&s_drones, freq_mhz, bw_mhz, peak_dbm, kind, now_ms());
        xSemaphoreGive(s_lock);
    }
    if (is_new) {
        events_record_drone(DRONE_SRC_SDR_VTX, peak_dbm, freq_mhz);
        remote_alert_drone(drone_src_name(DRONE_SRC_SDR_VTX), "VTX", freq_mhz, peak_dbm);
    }
}

void world_sensor_on_spec(const sentinel_spec_t *sp)
{
    if (!s_lock || !sp) return;
    bool is_new = false;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(20)) == pdTRUE) {
        is_new = drone_ingest_spec(&s_drones, sp, now_ms());
        xSemaphoreGive(s_lock);
    }
    if (is_new) {
        events_record_drone(DRONE_SRC_SDR_VTX, sp->peak_dbm, sp->center_mhz);
        remote_alert_drone(drone_src_name(DRONE_SRC_SDR_VTX), "WidebandVTX", sp->center_mhz, sp->peak_dbm);
    }
}

void world_sensor_on_154_pan(uint16_t pan_id)
{
    if (!s_lock) return;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
        tech_note_154_pan(&s_tech, pan_id, now_ms());
        xSemaphoreGive(s_lock);
    }
}

void world_sensor_on_targeted_deauth(void)
{
    if (!s_lock) return;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
        tech_note_targeted_deauth(&s_tech, now_ms());
        xSemaphoreGive(s_lock);
    }
}

void world_sensor_on_matter(void)
{
    if (!s_lock) return;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
        tech_note_matter(&s_tech, now_ms());
        xSemaphoreGive(s_lock);
    }
}

void world_sensor_get_summary(tech_summary_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!s_lock) return;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        tech_get_summary(&s_tech, out, s_frozen ? s_frozen_ms : now_ms());
        xSemaphoreGive(s_lock);
    }
}

int world_sensor_get_drones(drone_rec_t *out, int max)
{
    if (!s_lock || !out || max <= 0) return 0;
    int n = 0;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        n = drone_get_active(&s_drones, out, max, s_frozen ? s_frozen_ms : now_ms());
        xSemaphoreGive(s_lock);
    }
    return n;
}

bool world_sensor_drone_active(void)
{
    if (!s_lock) return false;
    bool a = false;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(20)) == pdTRUE) {
        a = drone_any_active(&s_drones, now_ms());
        xSemaphoreGive(s_lock);
    }
    return a;
}
