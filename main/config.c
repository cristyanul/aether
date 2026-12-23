#include "config.h"

#include <string.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_random.h"
#include "nvs.h"
#include "hw_caps.h"

static const char *TAG = "aether-cfg";
static const char *NS  = "aether";

// Config is stored as one NVS key per field (not a single blob). This is
// forward/backward compatible: adding a field in a new firmware just means its
// key is absent on an upgraded device, so it keeps its compile-time default
// instead of wiping everything. "ver" marks that the per-key store exists;
// LEGACY_BLOB_KEY is the old single-blob key, migrated once on first boot.
#define CFG_KEY_VERSION   "ver"
static const char *LEGACY_BLOB_KEY = "cfg";

static aether_cfg_t s_cfg;
static SemaphoreHandle_t s_cfg_mtx;

// Built-in default fleet secret. Overridable at runtime via the web UI (stored
// in NVS). CHANGE THIS (or set a per-fleet key in the UI) before deploying more
// than one unit so only your own aethers can inject swarm personas.
static const uint8_t SWARM_KEY_DEFAULT[AETHER_SWARM_KEY_LEN] = {
    0x53, 0x70, 0x6c, 0x69, 0x6e, 0x74, 0x65, 0x72,
    0x2d, 0x53, 0x77, 0x61, 0x72, 0x6d, 0x21, 0x5f,
};

static uint16_t clamp_u16(uint16_t v, uint16_t lo, uint16_t hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

uint32_t config_new_pin(void)
{
    return 100000u + esp_random() % 900000u;
}

void config_sanitize(aether_cfg_t *c)
{
    // BLE advertising interval: legal minimum is 20 ms; the field feeds a
    // uint16 controller param scaled by 1000/625, so keep it well under the
    // wrap point. 0 (e.g. an empty UI field) would otherwise silently kill BLE.
    c->ble_adv_ms = clamp_u16(c->ble_adv_ms, 20, 10000);
    if (c->ble_name_prob > 100) c->ble_name_prob = 100;
    if (c->ble_mfg_prob  > 100) c->ble_mfg_prob  = 100;
    // Pacing intervals: 0 would busy-loop the decoy tasks. Floors mirror the
    // per-engine profiles_scale_interval() minimums; ceiling is a sane cap.
    c->ble_refresh_ms    = clamp_u16(c->ble_refresh_ms, 1, 60000);
    c->ieee154_beacon_ms = clamp_u16(c->ieee154_beacon_ms, 10, 60000);
    c->wifi_interval_ms  = clamp_u16(c->wifi_interval_ms, 10, 60000);
    // Keep only valid 802.15.4 channel bits (11..26); never leave an empty mask.
    c->ieee154_chan_mask &= 0x07FFF800u;
    if (c->ieee154_chan_mask == 0) c->ieee154_chan_mask = 0x07FFF800u;
    // Capability gating: never leave a radio the chip lacks marked enabled, so a
    // stale NVS value (or a config carried from another board) can't start a
    // missing engine. Radio presence is fixed by silicon (see hw_caps.h).
#if !AETHER_HAS_154
    c->ieee154_enabled = false;
    c->thread_enabled  = false;
#endif
    // Guarantee NUL termination for the string fields.
    c->softap_ssid[sizeof(c->softap_ssid) - 1] = '\0';
    c->softap_pass[sizeof(c->softap_pass) - 1] = '\0';
    c->alert_webhook[sizeof(c->alert_webhook) - 1] = '\0';
    c->sta_ssid[sizeof(c->sta_ssid) - 1] = '\0';
    c->sta_pass[sizeof(c->sta_pass) - 1] = '\0';
    if (!c->sta_ssid[0]) c->sta_pass[0] = '\0';
    if (c->posture > 3) c->posture = 0;
    if (c->companion_pin < 100000u || c->companion_pin > 999999u) c->companion_pin = config_new_pin();
    if (c->lte_region > 2) c->lte_region = 0;
    if (c->recorder_alert > 2) c->recorder_alert = 1;
}

void config_set_defaults(aether_cfg_t *c)
{
    memset(c, 0, sizeof(*c));
    c->version = AETHER_CFG_VERSION;

    c->ble_enabled    = true;
    c->ble_adv_ms     = 100;   // matches the original AETHER_ADV_MS
    c->ble_name_prob  = 60;    // AETHER_NAME_PROB
    c->ble_mfg_prob   = 85;    // AETHER_MFG_PROB
    c->ble_refresh_ms = 20;    // AETHER_EXT_REFRESH_MS

    c->ieee154_enabled   = true;
    c->ieee154_chan_mask = 0x07FFF800u; // channels 11..26 inclusive
    c->ieee154_beacon_ms = 100;
    c->thread_enabled    = true;        // coherent fake Thread/Matter home

    c->wifi_enabled      = true;
    c->wifi_interval_ms  = 200;
    c->awdl_enabled      = true;        // coherent Apple AWDL/AirDrop cast

    c->profiles_enabled  = true;
    c->swarm_enabled     = false;
    memcpy(c->swarm_key, SWARM_KEY_DEFAULT, sizeof(c->swarm_key));

    c->detect_enabled     = true;
    c->jam_detect_enabled = true;
    c->sentinel_enabled   = true;
    c->s3_ism_tx_enabled  = true;
    c->airtime_adaptive   = true;
    c->posture            = 0;   // POSTURE_SILENT_SENSOR by default
    c->lte_region         = 0;   // EU (B3/B1/B7)
    c->companion_ble_enabled = false;
    c->companion_pin         = config_new_pin();
    c->recorder_alert        = 1;
    c->sentry_mode           = false;

    // Per-device SoftAP SSID derived from the MAC; WPA2 password is randomly
    // generated on first boot using the hardware RNG (never derived from the
    // broadcast BSSID), persisted to NVS, and logged once on serial.
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);   // eFuse read; valid this early in boot
    snprintf(c->softap_ssid, sizeof(c->softap_ssid), "Aether-%02X%02X", mac[4], mac[5]);

    static const char alnum[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789";
    uint8_t rnd[12];
    esp_fill_random(rnd, sizeof(rnd));
    char suffix[13];
    for (size_t i = 0; i < 12; i++) {
        suffix[i] = alnum[rnd[i] % (sizeof(alnum) - 1)];
    }
    suffix[12] = '\0';
    snprintf(c->softap_pass, sizeof(c->softap_pass), "aether-%s", suffix);
}

// Read a bool stored as u8; leave *v untouched (default) if the key is absent.
static void load_bool(nvs_handle_t h, const char *k, bool *v)
{
    uint8_t b;
    if (nvs_get_u8(h, k, &b) == ESP_OK) *v = (b != 0);
}

// Overlay any stored fields onto the already-defaulted s_cfg. Missing keys (new
// fields on a freshly upgraded device) simply keep their defaults.
static void config_load_keys(nvs_handle_t h)
{
    load_bool  (h, "ble_en",   &s_cfg.ble_enabled);
    nvs_get_u16(h, "ble_adv",  &s_cfg.ble_adv_ms);
    nvs_get_u8 (h, "ble_name", &s_cfg.ble_name_prob);
    nvs_get_u8 (h, "ble_mfg",  &s_cfg.ble_mfg_prob);
    nvs_get_u16(h, "ble_ref",  &s_cfg.ble_refresh_ms);

    load_bool  (h, "g_en",     &s_cfg.ieee154_enabled);
    nvs_get_u32(h, "g_mask",   &s_cfg.ieee154_chan_mask);
    nvs_get_u16(h, "g_beac",   &s_cfg.ieee154_beacon_ms);
    load_bool  (h, "thr_en",   &s_cfg.thread_enabled);

    load_bool  (h, "wifi_en",  &s_cfg.wifi_enabled);
    nvs_get_u16(h, "wifi_int", &s_cfg.wifi_interval_ms);
    load_bool  (h, "awdl_en",  &s_cfg.awdl_enabled);

    load_bool  (h, "prof_en",  &s_cfg.profiles_enabled);
    load_bool  (h, "swarm_en", &s_cfg.swarm_enabled);
    load_bool  (h, "det_en",   &s_cfg.detect_enabled);
    load_bool  (h, "jam_en",   &s_cfg.jam_detect_enabled);

    // Fleet secret: absent on an upgraded device -> keeps the built-in default.
    // A stored blob of the wrong size is ignored (nvs_get_blob leaves the buffer
    // untouched and returns an error), so the default survives that too.
    size_t klen = sizeof(s_cfg.swarm_key);
    nvs_get_blob(h, "swarm_key", s_cfg.swarm_key, &klen);

    size_t n;
    n = sizeof(s_cfg.softap_ssid);
    nvs_get_str(h, "ssid", s_cfg.softap_ssid, &n);
    n = sizeof(s_cfg.softap_pass);
    nvs_get_str(h, "pass", s_cfg.softap_pass, &n);

    load_bool(h, "alrt_en", &s_cfg.alert_enabled);
    n = sizeof(s_cfg.alert_webhook);
    nvs_get_str(h, "alrt_url", s_cfg.alert_webhook, &n);
    n = sizeof(s_cfg.sta_ssid);
    nvs_get_str(h, "sta_ssid", s_cfg.sta_ssid, &n);
    n = sizeof(s_cfg.sta_pass);
    nvs_get_str(h, "sta_pass", s_cfg.sta_pass, &n);
    load_bool(h, "sent_en", &s_cfg.sentinel_enabled);
    load_bool(h, "s3_tx",   &s_cfg.s3_ism_tx_enabled);
    load_bool(h, "air_adp", &s_cfg.airtime_adaptive);
    nvs_get_u8(h, "posture", &s_cfg.posture);
    nvs_get_u8(h, "lte_reg", &s_cfg.lte_region);
    load_bool(h, "ble_cmp",  &s_cfg.companion_ble_enabled);
    nvs_get_u32(h, "ble_pin", &s_cfg.companion_pin);
    nvs_get_u8(h, "rec_alrt", &s_cfg.recorder_alert);
    load_bool(h, "sentry",   &s_cfg.sentry_mode);
}

void config_init(void)
{
    if (!s_cfg_mtx) s_cfg_mtx = xSemaphoreCreateMutex();
    config_set_defaults(&s_cfg);

    nvs_handle_t h;
    esp_err_t err = nvs_open(NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_open failed (%s); using defaults", esp_err_to_name(err));
        return;
    }

    uint8_t ver;
    if (nvs_get_u8(h, CFG_KEY_VERSION, &ver) == ESP_OK) {
        uint32_t pin;
        bool have_pin = nvs_get_u32(h, "ble_pin", &pin) == ESP_OK;
        config_load_keys(h);
        nvs_close(h);
        config_sanitize(&s_cfg);
        // Without this an updated device would have another PIN after every restart.
        if (!have_pin) config_save();
        ESP_LOGI(TAG, "loaded config (per-key store, ver %u); SoftAP SSID='%s'", ver, s_cfg.softap_ssid);
        return;
    }

    // First boot on the per-key store. If a same-version legacy blob is present,
    // migrate it so the user keeps their settings; otherwise stay on defaults.
    aether_cfg_t legacy;
    size_t sz = sizeof(legacy);
    bool migrated = false;
    if (nvs_get_blob(h, LEGACY_BLOB_KEY, &legacy, &sz) == ESP_OK &&
        sz == sizeof(legacy) && legacy.version == AETHER_CFG_VERSION) {
        s_cfg = legacy;
        migrated = true;
        ESP_LOGI(TAG, "migrated legacy config blob -> per-key store");
    } else {
        ESP_LOGI(TAG, "no compatible stored config; writing defaults");
    }
    nvs_erase_key(h, LEGACY_BLOB_KEY); // best effort; ignore if absent
    nvs_commit(h);
    nvs_close(h);

    config_sanitize(&s_cfg);
    config_save(); // persist in the per-key format (also writes "ver")
    if (!migrated) {
        ESP_LOGW(TAG, "Generated initial SoftAP credentials: SSID='%s' PASS='%s' (save this password!)",
                 s_cfg.softap_ssid, s_cfg.softap_pass);
    }
}

aether_cfg_t *config_get(void)
{
    return &s_cfg;
}

void config_snapshot(aether_cfg_t *out)
{
    if (!out) return;
    if (s_cfg_mtx && xSemaphoreTake(s_cfg_mtx, portMAX_DELAY) == pdTRUE) {
        *out = s_cfg;
        xSemaphoreGive(s_cfg_mtx);
    } else {
        *out = s_cfg;
    }
}

esp_err_t config_apply_and_save(const aether_cfg_t *next)
{
    if (!next) return ESP_ERR_INVALID_ARG;
    esp_err_t err;
    if (s_cfg_mtx && xSemaphoreTake(s_cfg_mtx, portMAX_DELAY) == pdTRUE) {
        s_cfg = *next;
        config_sanitize(&s_cfg);
        err = config_save();
        xSemaphoreGive(s_cfg_mtx);
    } else {
        s_cfg = *next;
        config_sanitize(&s_cfg);
        err = config_save();
    }
    return err;
}

bool config_swarm_key_is_default(void)
{
    return memcmp(s_cfg.swarm_key, SWARM_KEY_DEFAULT, sizeof(s_cfg.swarm_key)) == 0;
}

esp_err_t config_save(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    s_cfg.version = AETHER_CFG_VERSION;

    // A full store fails a write and still commits: keep the first error.
#define KEEP(call) do { esp_err_t e_ = (call); if (err == ESP_OK) err = e_; } while (0)
    KEEP(nvs_set_u8 (h, CFG_KEY_VERSION, AETHER_CFG_VERSION));
    KEEP(nvs_set_u8 (h, "ble_en",   s_cfg.ble_enabled));
    KEEP(nvs_set_u16(h, "ble_adv",  s_cfg.ble_adv_ms));
    KEEP(nvs_set_u8 (h, "ble_name", s_cfg.ble_name_prob));
    KEEP(nvs_set_u8 (h, "ble_mfg",  s_cfg.ble_mfg_prob));
    KEEP(nvs_set_u16(h, "ble_ref",  s_cfg.ble_refresh_ms));
    KEEP(nvs_set_u8 (h, "g_en",     s_cfg.ieee154_enabled));
    KEEP(nvs_set_u32(h, "g_mask",   s_cfg.ieee154_chan_mask));
    KEEP(nvs_set_u16(h, "g_beac",   s_cfg.ieee154_beacon_ms));
    KEEP(nvs_set_u8 (h, "thr_en",   s_cfg.thread_enabled));
    KEEP(nvs_set_u8 (h, "wifi_en",  s_cfg.wifi_enabled));
    KEEP(nvs_set_u16(h, "wifi_int", s_cfg.wifi_interval_ms));
    KEEP(nvs_set_u8 (h, "awdl_en",  s_cfg.awdl_enabled));
    KEEP(nvs_set_u8 (h, "prof_en",  s_cfg.profiles_enabled));
    KEEP(nvs_set_u8 (h, "swarm_en", s_cfg.swarm_enabled));
    KEEP(nvs_set_u8 (h, "det_en",   s_cfg.detect_enabled));
    KEEP(nvs_set_u8 (h, "jam_en",   s_cfg.jam_detect_enabled));
    KEEP(nvs_set_blob(h, "swarm_key", s_cfg.swarm_key, sizeof(s_cfg.swarm_key)));
    KEEP(nvs_set_str(h, "ssid",     s_cfg.softap_ssid));
    KEEP(nvs_set_str(h, "pass",     s_cfg.softap_pass));
    KEEP(nvs_set_u8 (h, "alrt_en",  s_cfg.alert_enabled));
    KEEP(nvs_set_str(h, "alrt_url", s_cfg.alert_webhook));
    KEEP(nvs_set_str(h, "sta_ssid", s_cfg.sta_ssid));
    KEEP(nvs_set_str(h, "sta_pass", s_cfg.sta_pass));
    KEEP(nvs_set_u8 (h, "sent_en",  s_cfg.sentinel_enabled));
    KEEP(nvs_set_u8 (h, "s3_tx",    s_cfg.s3_ism_tx_enabled));
    KEEP(nvs_set_u8 (h, "air_adp",  s_cfg.airtime_adaptive));
    KEEP(nvs_set_u8 (h, "posture",  s_cfg.posture));
    KEEP(nvs_set_u8 (h, "lte_reg",  s_cfg.lte_region));
    KEEP(nvs_set_u8 (h, "ble_cmp",  s_cfg.companion_ble_enabled));
    KEEP(nvs_set_u32(h, "ble_pin",  s_cfg.companion_pin));
    KEEP(nvs_set_u8 (h, "rec_alrt", s_cfg.recorder_alert));
    KEEP(nvs_set_u8 (h, "sentry",   s_cfg.sentry_mode));
#undef KEEP
    esp_err_t committed = nvs_commit(h);
    if (err == ESP_OK) err = committed;
    nvs_close(h);
    return err;
}
