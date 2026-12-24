// Web UI: Wi-Fi SoftAP + HTTP server for live config editing and OTA firmware
// upload, the page built into the app image. Toggled on/off at runtime via the
// BOOT button (webui_start / webui_stop) WITHOUT rebooting — the BLE / 802.15.4
// / Wi-Fi decoys keep running underneath. Bringing the UI up switches Wi-Fi to
// AP+STA and raises the SoftAP; taking it down returns Wi-Fi to STA-only.

#include "maintenance.h"

#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#if CONFIG_ESP_COEX_SW_COEXIST_ENABLE
#include "esp_coexist.h"
#endif
#include "esp_http_server.h"
#include "esp_ota_ops.h"
#include "esp_app_format.h"
#include "esp_app_desc.h"
#include "cJSON.h"

#include "config.h"
#include "hw_caps.h"
#include "status_led.h"
#include "decoys_ble.h"
#include "decoys_154.h"
#include "decoys_wifi.h"
#include "detector.h"
#include "jam_detect.h"
#include "swarm.h"
#include "events.h"
#include "airtime_arb.h"
#include "sentinel_uart.h"
#include "world_sensor.h"
#include "pcap_capture.h"
#include "sniff_ble.h"
#include "web_core.h"
#include "remote_alert.h"
#include "ble_companion.h"
#include "wifi_uplink.h"
#include "walk_store.h"
#include "finder.h"
#include "nearby.h"
#include "ring_tag.h"

static const char *TAG = "aether-maint";

// Browser-assisted wall-clock sync: epoch_s - (esp_log_timestamp() / 1000).
// Zero until a client POSTs to /api/time.
static int64_t s_epoch_offset_s = 0;

// httpd_req_recv times out after recv_wait_timeout (5s default). Cap the number of
// CONSECUTIVE timeouts (reset on any progress) so a stalled client cannot wedge the
// single httpd worker task — and thus every endpoint — until a power cycle.
#define RECV_MAX_TIMEOUTS 6   // ~30s of no data before we abandon the request
// And a total limit: a client sending a byte now and then would otherwise hold the server, and with
// it webui_stop and the BOOT button.
#define BODY_DEADLINE_MS  10000u
#define OTA_DEADLINE_MS  180000u
#define OTA_REFUSED_READ_MS 30000u

static volatile bool s_close_requested;
// Whether a jam alarm was up when the page was opened: while it is served, Aether cannot tell.
static bool s_jam_at_open;

// For the large replies, too big for the stack. Only the server task runs handlers, so one is enough.
static char s_resp[5120];

// ---------------------------------------------------------------- Wi-Fi SoftAP
static bool wifi_softap_start(void)
{
    aether_cfg_t cfg;
    config_snapshot(&cfg);

    wifi_config_t wc = { 0 };
    size_t slen = strnlen(cfg.softap_ssid, sizeof(wc.ap.ssid));
    memcpy(wc.ap.ssid, cfg.softap_ssid, slen);
    wc.ap.ssid_len = slen;
    wc.ap.channel = 1;
    wc.ap.ssid_hidden = 0;
    wc.ap.beacon_interval = 100;
    wc.ap.max_connection = 4;
    if (web_password_wpa2(cfg.softap_pass)) {
        memcpy(wc.ap.password, cfg.softap_pass, strnlen(cfg.softap_pass, sizeof(wc.ap.password)));
        wc.ap.authmode = WIFI_AUTH_WPA2_PSK;
    } else {
        wc.ap.authmode = WIFI_AUTH_OPEN; // nothing WPA2 would take
    }

    esp_err_t err;
    bool retried = false;
    while ((err = esp_wifi_set_config(WIFI_IF_AP, &wc)) != ESP_OK) {
        ESP_LOGE(TAG, "SoftAP configuration failed: %s", esp_err_to_name(err));
        web_ap_next_t next = web_ap_after_error(err == ESP_ERR_WIFI_PASSWORD,
                                                wc.ap.authmode == WIFI_AUTH_OPEN, retried);
        if (next == WEB_AP_GIVE_UP) return false;
        if (next == WEB_AP_RETRY) {
            retried = true;
        } else {
            memset(wc.ap.password, 0, sizeof(wc.ap.password));
            wc.ap.authmode = WIFI_AUTH_OPEN;
        }
    }

    ESP_LOGW(TAG, "SoftAP up: SSID='%s' auth=%s  ->  http://192.168.4.1/",
             cfg.softap_ssid,
             wc.ap.authmode == WIFI_AUTH_OPEN ? "open" : "wpa2");
    return true;
}

// The running access point, not the stored password: a new password applies only at the next webui_start.
static bool ap_is_open(void)
{
    wifi_config_t wc = { 0 };
    return esp_wifi_get_config(WIFI_IF_AP, &wc) != ESP_OK || wc.ap.authmode == WIFI_AUTH_OPEN;
}

// --------------------------------------------------------------- HTTP helpers
// One read of the request body, within `limit_ms` of `start_ms` and the stall cap.
// Returns the bytes read, 0 when the body is complete, negative to give up.
static int recv_some(httpd_req_t *req, char *buf, size_t want, uint32_t start_ms, uint32_t limit_ms)
{
    int timeouts = 0;
    for (;;) {
        if (esp_log_timestamp() - start_ms >= limit_ms) return -1;
        int r = httpd_req_recv(req, buf, want);
        if (r != HTTPD_SOCK_ERR_TIMEOUT || ++timeouts > RECV_MAX_TIMEOUTS) return r;
    }
}

// Read and drop the rest of a body, so that closing the socket does not reset the connection before
// the client has the answer. True when nothing is left.
static bool drain(httpd_req_t *req, uint32_t start_ms, uint32_t limit_ms)
{
    char junk[256];
    int r;
    while ((r = recv_some(req, junk, sizeof(junk), start_ms, limit_ms)) > 0) {}
    return r == 0;
}

static int recv_body(httpd_req_t *req, char *buf, size_t maxlen)
{
    size_t total = 0;
    uint32_t start = esp_log_timestamp();
    while (total < req->content_len && total + 1 < maxlen) {
        size_t want = req->content_len - total;
        if (want > maxlen - 1 - total) want = maxlen - 1 - total;
        int r = recv_some(req, buf + total, want, start, BODY_DEADLINE_MS);
        if (r <= 0) return -1;
        total += r;
    }
    buf[total] = '\0';
    return (int)total;
}

// --------------------------------------------------------------- JSON helpers
static int hexval(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static bool cjson_get_bool(const cJSON *obj, const char *key, bool dflt) {
    const cJSON *it = cJSON_GetObjectItemCaseSensitive(obj, key);
    return cJSON_IsBool(it) ? cJSON_IsTrue(it) : dflt;
}

static bool cjson_get_uint(const cJSON *obj, const char *key, uint32_t *out) {
    const cJSON *it = cJSON_GetObjectItemCaseSensitive(obj, key);
    if (!cJSON_IsNumber(it) || it->valuedouble < 0) return false;
    *out = (uint32_t)it->valuedouble;
    return true;
}

static esp_err_t send_cjson(httpd_req_t *req, cJSON *root) {
    if (!root) return httpd_resp_send_500(req);
    char *json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!json) return httpd_resp_send_500(req);
    httpd_resp_set_type(req, "application/json");
    esp_err_t err = httpd_resp_sendstr(req, json);
    cJSON_free(json);
    return err;
}

static esp_err_t save_failed(httpd_req_t *req) {
    httpd_resp_set_status(req, "500 Internal Server Error");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req,
        "{\"status\":\"Not saved: these settings can be lost at the next restart.\"}");
}

// ------------------------------------------------------------------- handlers
// The page, gzipped into the app image by main/CMakeLists.txt.
#define EMBEDDED(sym, file) \
    extern const char sym##_start[] asm("_binary_" file "_start"); \
    extern const char sym##_end[] asm("_binary_" file "_end")
EMBEDDED(index_gz, "index_html_gz");
EMBEDDED(css_gz, "app_css_gz");
EMBEDDED(js_gz, "app_js_gz");

static esp_err_t send_gz(httpd_req_t *req, const char *type, const char *start, const char *end)
{
    httpd_resp_set_type(req, type);
    httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, start, end - start);
}

static esp_err_t index_get(httpd_req_t *req) { return send_gz(req, "text/html", index_gz_start, index_gz_end); }
static esp_err_t css_get(httpd_req_t *req)   { return send_gz(req, "text/css", css_gz_start, css_gz_end); }
static esp_err_t js_get(httpd_req_t *req)    { return send_gz(req, "application/javascript", js_gz_start, js_gz_end); }

static esp_err_t api_config_get(httpd_req_t *req) {
    aether_cfg_t c;
    config_snapshot(&c);
    aether_caps_t caps = aether_caps();

    cJSON *root = cJSON_CreateObject();
    if (!root) return httpd_resp_send_500(req);

    cJSON_AddBoolToObject(root, "ble_enabled", c.ble_enabled);
    cJSON_AddBoolToObject(root, "ieee154_enabled", c.ieee154_enabled);
    cJSON_AddBoolToObject(root, "wifi_enabled", c.wifi_enabled);
    cJSON_AddBoolToObject(root, "profiles_enabled", c.profiles_enabled);
    cJSON_AddBoolToObject(root, "swarm_enabled", c.swarm_enabled);
    cJSON_AddBoolToObject(root, "thread_enabled", c.thread_enabled);
    cJSON_AddBoolToObject(root, "awdl_enabled", c.awdl_enabled);
    cJSON_AddNumberToObject(root, "ble_adv_ms", c.ble_adv_ms);
    cJSON_AddNumberToObject(root, "ble_name_prob", c.ble_name_prob);
    cJSON_AddNumberToObject(root, "ble_mfg_prob", c.ble_mfg_prob);
    cJSON_AddNumberToObject(root, "ble_refresh_ms", c.ble_refresh_ms);
    cJSON_AddNumberToObject(root, "ieee154_chan_mask", c.ieee154_chan_mask);
    cJSON_AddNumberToObject(root, "ieee154_beacon_ms", c.ieee154_beacon_ms);
    cJSON_AddNumberToObject(root, "wifi_interval_ms", c.wifi_interval_ms);
    cJSON_AddStringToObject(root, "softap_ssid", c.softap_ssid);
    // softap_pass is deliberately redacted (never leaked to API callers).
    cJSON_AddStringToObject(root, "softap_pass", "");
    cJSON_AddBoolToObject(root, "jam_detect_enabled", c.jam_detect_enabled);
    cJSON_AddBoolToObject(root, "alert_enabled", c.alert_enabled);
    cJSON_AddStringToObject(root, "alert_webhook", c.alert_webhook);
    cJSON_AddStringToObject(root, "sta_ssid", c.sta_ssid);
    cJSON_AddBoolToObject(root, "sta_pass_set", c.sta_pass[0] != '\0');
    cJSON_AddBoolToObject(root, "sentinel_enabled", c.sentinel_enabled);
    cJSON_AddBoolToObject(root, "s3_ism_tx_enabled", c.s3_ism_tx_enabled);
    cJSON_AddBoolToObject(root, "airtime_adaptive", c.airtime_adaptive);
    cJSON_AddBoolToObject(root, "companion_ble_enabled", c.companion_ble_enabled);
    cJSON_AddBoolToObject(root, "sentry_mode", c.sentry_mode);
    cJSON_AddNumberToObject(root, "recorder_alert", c.recorder_alert);
    cJSON_AddNumberToObject(root, "posture", c.posture);
    cJSON_AddNumberToObject(root, "lte_region", c.lte_region);

    cJSON *cj = cJSON_AddObjectToObject(root, "caps");
    if (cj) {
        cJSON_AddBoolToObject(cj, "wifi", caps.wifi);
        cJSON_AddBoolToObject(cj, "wifi5g", caps.wifi_5g);
        cJSON_AddBoolToObject(cj, "ble", caps.ble);
        cJSON_AddBoolToObject(cj, "ble_extadv", caps.ble_ext_adv);
        cJSON_AddBoolToObject(cj, "ieee154", caps.ieee154);
        cJSON_AddBoolToObject(cj, "companion", ble_companion_supported());
        cJSON_AddStringToObject(cj, "chip", caps.chip);
    }
    return send_cjson(req, root);
}

// `text` holds no quote or backslash.
static esp_err_t refuse_config(httpd_req_t *req, const char *text) {
    httpd_resp_set_status(req, "400 Bad Request");
    httpd_resp_set_type(req, "application/json");
    char reply[96];
    snprintf(reply, sizeof(reply), "{\"status\":\"%s\"}", text);
    return httpd_resp_sendstr(req, reply);
}

#define CONFIG_BODY_MAX 2048

static esp_err_t api_config_post(httpd_req_t *req) {
    // Too big for the stack; only the server task runs handlers, and no reply is being built here.
    char *body = s_resp;
    _Static_assert(CONFIG_BODY_MAX <= sizeof(s_resp), "body does not fit");
    if (recv_body(req, body, CONFIG_BODY_MAX) < 0) return httpd_resp_send_500(req);

    cJSON *root = cJSON_Parse(body);
    if (!cJSON_IsObject(root) ||
        cJSON_GetObjectItemCaseSensitive(root, "ble_enabled") == NULL) {
        cJSON_Delete(root);
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, "{\"status\":\"bad request\"}");
    }

    // The page never gets the stored password and sends "" to keep it, so only a newly typed one is
    // checked: a stored short password does not block the other settings.
    const cJSON *pw = cJSON_GetObjectItemCaseSensitive(root, "softap_pass");
    if (cJSON_IsString(pw) && pw->valuestring && pw->valuestring[0] != '\0') {
        const char *bad = web_password_error(pw->valuestring);
        if (bad) {
            cJSON_Delete(root);
            return refuse_config(req, bad);
        }
    }

    aether_cfg_t c;
    config_snapshot(&c);

    const cJSON *net = cJSON_GetObjectItemCaseSensitive(root, "sta_ssid");
    const cJSON *net_pw = cJSON_GetObjectItemCaseSensitive(root, "sta_pass");
    const char *sta_ssid = cJSON_IsString(net) ? net->valuestring : NULL;
    const char *sta_pass = cJSON_IsString(net_pw) ? net_pw->valuestring : "";
    if (sta_ssid) {
        const char *bad = web_sta_error(sta_ssid, sta_pass, c.sta_ssid);
        if (bad) {
            cJSON_Delete(root);
            return refuse_config(req, bad);
        }
        // config_sanitize drops the password of an emptied name.
        strlcpy(c.sta_ssid, sta_ssid, sizeof(c.sta_ssid));
        if (sta_pass[0]) strlcpy(c.sta_pass, sta_pass, sizeof(c.sta_pass));
    }
    uint8_t prev_region = c.lte_region;

    c.ble_enabled        = cjson_get_bool(root, "ble_enabled", c.ble_enabled);
    c.ieee154_enabled    = cjson_get_bool(root, "ieee154_enabled", c.ieee154_enabled);
    c.wifi_enabled       = cjson_get_bool(root, "wifi_enabled", c.wifi_enabled);
    c.profiles_enabled   = cjson_get_bool(root, "profiles_enabled", c.profiles_enabled);
    c.swarm_enabled      = cjson_get_bool(root, "swarm_enabled", c.swarm_enabled);
    c.thread_enabled     = cjson_get_bool(root, "thread_enabled", c.thread_enabled);
    c.awdl_enabled       = cjson_get_bool(root, "awdl_enabled", c.awdl_enabled);
    c.jam_detect_enabled = cjson_get_bool(root, "jam_detect_enabled", c.jam_detect_enabled);
    c.alert_enabled      = cjson_get_bool(root, "alert_enabled", c.alert_enabled);
    c.sentinel_enabled   = cjson_get_bool(root, "sentinel_enabled", c.sentinel_enabled);
    c.s3_ism_tx_enabled  = cjson_get_bool(root, "s3_ism_tx_enabled", c.s3_ism_tx_enabled);
    c.airtime_adaptive   = cjson_get_bool(root, "airtime_adaptive", c.airtime_adaptive);
    c.companion_ble_enabled = cjson_get_bool(root, "companion_ble_enabled", c.companion_ble_enabled);
    c.sentry_mode           = cjson_get_bool(root, "sentry_mode", c.sentry_mode);

    uint32_t u;
    if (cjson_get_uint(root, "recorder_alert", &u) && u <= 2) c.recorder_alert = (uint8_t)u;
    if (cjson_get_uint(root, "ble_adv_ms", &u))        c.ble_adv_ms        = (uint16_t)u;
    if (cjson_get_uint(root, "ble_name_prob", &u))     c.ble_name_prob     = (uint8_t)u;
    if (cjson_get_uint(root, "ble_mfg_prob", &u))      c.ble_mfg_prob      = (uint8_t)u;
    if (cjson_get_uint(root, "ble_refresh_ms", &u))    c.ble_refresh_ms    = (uint16_t)u;
    if (cjson_get_uint(root, "ieee154_chan_mask", &u)) c.ieee154_chan_mask = u;
    if (cjson_get_uint(root, "ieee154_beacon_ms", &u)) c.ieee154_beacon_ms = (uint16_t)u;
    if (cjson_get_uint(root, "wifi_interval_ms", &u))  c.wifi_interval_ms  = (uint16_t)u;
    if (cjson_get_uint(root, "posture", &u))           c.posture           = (uint8_t)u;
    if (cjson_get_uint(root, "lte_region", &u))        c.lte_region        = (uint8_t)u;

    const cJSON *it;
    // Ignore an empty SSID so a blank field can't knock out the AP name.
    it = cJSON_GetObjectItemCaseSensitive(root, "softap_ssid");
    if (cJSON_IsString(it) && it->valuestring && it->valuestring[0] != '\0') {
        strlcpy(c.softap_ssid, it->valuestring, sizeof(c.softap_ssid));
    }
    // Only change the password when a non-empty value is supplied.
    it = cJSON_GetObjectItemCaseSensitive(root, "softap_pass");
    if (cJSON_IsString(it) && it->valuestring && it->valuestring[0] != '\0') {
        strlcpy(c.softap_pass, it->valuestring, sizeof(c.softap_pass));
    }
    // Fleet key: accept only a full 32-hex-char (16-byte) value.
    it = cJSON_GetObjectItemCaseSensitive(root, "swarm_key");
    if (cJSON_IsString(it) && it->valuestring &&
        strlen(it->valuestring) == 2 * AETHER_SWARM_KEY_LEN) {
        const char *hex = it->valuestring;
        uint8_t key[AETHER_SWARM_KEY_LEN];
        bool okhex = true;
        for (int i = 0; i < AETHER_SWARM_KEY_LEN && okhex; i++) {
            int hi = hexval(hex[i * 2]), lo = hexval(hex[i * 2 + 1]);
            if (hi < 0 || lo < 0) okhex = false;
            else key[i] = (uint8_t)((hi << 4) | lo);
        }
        if (okhex) memcpy(c.swarm_key, key, sizeof(c.swarm_key));
    }
    // Webhook URL: an empty value is honored so the field can be cleared.
    it = cJSON_GetObjectItemCaseSensitive(root, "alert_webhook");
    if (cJSON_IsString(it) && it->valuestring) {
        strlcpy(c.alert_webhook, it->valuestring, sizeof(c.alert_webhook));
    }

    cJSON_Delete(root);

    esp_err_t err = config_apply_and_save(&c);
    ESP_LOGW(TAG, "config saved via API (%s)", esp_err_to_name(err));

    // As saved: config_apply_and_save turns a region above 2 into 0.
    uint8_t region = c.lte_region <= 2 ? c.lte_region : 0;
    if (region != prev_region) sentinel_region_changed();
    if (c.sentinel_enabled && region != prev_region) {
        char reg_arg[4];
        snprintf(reg_arg, sizeof(reg_arg), "%u", (unsigned)region);
        sentinel_send_cmd("REGION", reg_arg);
    }
    // The settings are in use either way, but they are gone after a restart if the save failed.
    if (err != ESP_OK) return save_failed(req);

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
}

static esp_err_t api_status_get(httpd_req_t *req) {
    char *buf = s_resp;
    uint32_t pair_end_s;
    const char *pair_end = ble_companion_pair_end(&pair_end_s);
    uint32_t uptime = esp_log_timestamp() / 1000;
    int64_t epoch_s = s_epoch_offset_s > 0 ? (s_epoch_offset_s + (int64_t)uptime) : 0;
    uint32_t heap = esp_get_free_heap_size();
    aether_cfg_t cfg;
    config_snapshot(&cfg);
    jam_status_t js;
    jam_detect_get_status(&js);
    sentinel_status_t ss;
    sentinel_get_status(&ss);
    bool drone_act = world_sensor_drone_active();
    airtime_budget_t ab = airtime_compute_posture((aether_posture_t)cfg.posture,
                                                  cfg.airtime_adaptive,
                                                  js.jammed, detector_alert() != 0,
                                                  ss.lte_anomaly, drone_act);
    uint32_t find_silent_s;
    find_t find = finder_get(&find_silent_s);
    bool learn_keep;
    uint32_t learn_s = detector_learn_left_s(&learn_keep);
    uint32_t walk_bytes, walk_dropped;
    bool walk_armed, walk_running;
    walk_store_status(&walk_bytes, &walk_dropped, &walk_armed, &walk_running);
    snprintf(buf, sizeof(s_resp),
        "{\"uptime\":%lu,\"epoch_s\":%lld,\"free_heap\":%lu,"
        "\"ble_rate\":%lu,\"ieee154_rate\":%lu,\"wifi_rate\":%lu,"
        "\"thread_rate\":%lu,\"awdl_rate\":%lu,"
        "\"threats\":%lu,\"swarm_default_key\":%u,"
        "\"jam_active\":%u,\"jam_band\":%u,\"jam_peak\":%d,\"jam_rate\":%u,\"jam_dur\":%u,"
        "\"sentinel_connected\":%u,\"lte_anomaly\":%u,\"airtime_mode\":\"%s\","
        "\"posture\":%u,\"drones\":%u,\"swarm_intel\":%lu,\"ap_open\":%u,\"version\":\"%s\","
        "\"jam_at_open\":%u,\"jam_on\":%u,\"learn_jam\":%u,\"learn_s\":%lu,\"learn_keep\":%u,\"learn_towers\":%u,"
        "\"alert_state\":\"%s\",\"companion_state\":\"%s\",\"companion_phones\":%u,"
        "\"pair_end\":\"%s\",\"pair_end_s\":%lu,"
        "\"walk_armed\":%u,\"walk_running\":%u,\"walk_bytes\":%lu,\"walk_dropped\":%lu,\"walk_end\":\"%s\",\"ring\":\"%s\","
        "\"find\":{\"state\":%u,\"id\":\"%02x%02x%02x%02x%02x%02x\",\"heard\":%u,\"best\":%d,\"silent_s\":%lu}}",
        (unsigned long)uptime, (long long)epoch_s, (unsigned long)heap,
        (unsigned long)decoys_ble_rate(),
        (unsigned long)decoys_154_rate(),
        (unsigned long)decoys_wifi_rate(),
        (unsigned long)decoys_154_thread_rate(),
        (unsigned long)decoys_wifi_awdl_rate(),
        (unsigned long)detector_threat_count(),
        (unsigned)(cfg.swarm_enabled && swarm_using_default_key()),
        (unsigned)js.jammed, (unsigned)js.band, (int)js.peak_energy,
        (unsigned)js.peak_rate, (unsigned)js.duration_s,
        (unsigned)ss.connected, (unsigned)ss.lte_anomaly, airtime_mode_name(ab.mode),
        (unsigned)cfg.posture, (unsigned)drone_act,
        (unsigned long)swarm_peer_intel_count(), (unsigned)ap_is_open(),
        esp_app_get_description()->version,
        (unsigned)s_jam_at_open, (unsigned)cfg.jam_detect_enabled,
        (unsigned)(cfg.jam_detect_enabled && jam_detect_learning()),
        (unsigned long)learn_s, (unsigned)learn_keep, (unsigned)sentinel_lte_learning(),
        remote_alert_state(), ble_companion_state(), ble_companion_phones(), pair_end,
        (unsigned long)pair_end_s,
        (unsigned)walk_armed, (unsigned)walk_running, (unsigned long)walk_bytes, (unsigned long)walk_dropped,
        walk_store_end(), ring_tag_state(), (unsigned)find.mode,
        find.id[0], find.id[1], find.id[2], find.id[3], find.id[4], find.id[5],
        (unsigned)find.heard, (int)find.best, (unsigned long)find_silent_s);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, buf);
}

static esp_err_t api_alert_test_post(httpd_req_t *req) {
    httpd_resp_set_type(req, "application/json");
    bool web = remote_alert_ready(), on = ble_companion_wanted();
    unsigned phones = ble_companion_phones();
    if (!web && !(on && phones)) {
        httpd_resp_set_status(req, "409 Conflict");
        // Phones are paired but the companion is off: pairing another one would not help.
        return httpd_resp_sendstr(req, phones
            ? "{\"status\":\"Nobody can receive alerts yet: switch on the phone companion or set up a webhook.\"}"
            : "{\"status\":\"Nobody can receive alerts yet: set up a webhook or pair a phone.\"}");
    }
    remote_alert_test();
    char reply[64];
    snprintf(reply, sizeof(reply), "{\"status\":\"queued\",\"webhook\":\"%s\",\"phone\":\"%s\"}",
             web ? "queued" : "off",
             !on ? "off" : ble_companion_linked() ? "connected" : phones ? "away" : "none");
    return httpd_resp_sendstr(req, reply);
}

// "Pair a phone": each time with a new PIN, which the page shows before it is closed.
static esp_err_t api_companion_pair_post(httpd_req_t *req) {
    httpd_resp_set_type(req, "application/json");
    bool failed = !strcmp(ble_companion_state(), "failed");
    if (failed || !ble_companion_wanted()) {
        httpd_resp_set_status(req, "409 Conflict");
        return httpd_resp_sendstr(req, failed ? "{\"status\":\"Could not start, see the log.\"}"
                                              : "{\"status\":\"Switch the phone companion on and save first.\"}");
    }
    aether_cfg_t c;
    config_snapshot(&c);
    c.companion_pin = config_new_pin();
    if (config_apply_and_save(&c) != ESP_OK) return save_failed(req);
    ble_companion_pair();
    char reply[64];
    snprintf(reply, sizeof(reply), "{\"status\":\"ok\",\"companion_pin\":%lu}", (unsigned long)c.companion_pin);
    return httpd_resp_sendstr(req, reply);
}

static esp_err_t api_companion_forget_post(httpd_req_t *req) {
    httpd_resp_set_type(req, "application/json");
    if (!ble_companion_forget_all()) {
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, "{\"status\":\"The phones were not removed. Try again.\"}");
    }
    return httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
}

static esp_err_t api_reboot_post(httpd_req_t *req) {
    httpd_resp_sendstr(req, "{\"status\":\"rebooting\"}");
    ESP_LOGW(TAG, "reboot to normal requested via API");
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
    return ESP_OK;
}

// The main loop does the closing, as for the BOOT button. The wait lets the answer leave before Wi-Fi does.
static esp_err_t api_close_post(httpd_req_t *req) {
    httpd_resp_set_type(req, "application/json");
    esp_err_t err = httpd_resp_sendstr(req, "{\"status\":\"closing\"}");
    vTaskDelay(pdMS_TO_TICKS(500));
    s_close_requested = true;
    return err;
}

bool webui_close_requested(void)
{
    if (!s_close_requested) return false;
    s_close_requested = false;
    return true;
}

// Bytes of image we must buffer before we can read the app descriptor:
// image header + first segment header + app description.
#define OTA_HEADER_NEED (sizeof(esp_image_header_t) + \
                         sizeof(esp_image_segment_header_t) + \
                         sizeof(esp_app_desc_t))

// Every refusal and failure of an upload: the page must get the text, so the rest is read before closing.
static esp_err_t ota_fail(httpd_req_t *req, httpd_err_code_t code, const char *msg)
{
    httpd_resp_send_err(req, code, msg);
    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    // Longer than any image can be: not worth the server's time.
    if (!part || req->content_len <= part->size) drain(req, esp_log_timestamp(), OTA_REFUSED_READ_MS);
    return ESP_FAIL;
}

// Streams a raw firmware image (POST body) into the inactive OTA slot, then sets
// it bootable and reboots. Hardened: rejects empty/oversized uploads, validates
// the image + app-descriptor magic before committing, requires the full
// declared length to arrive, and lets esp_ota_end() verify the image checksum.
static esp_err_t api_ota_post(httpd_req_t *req)
{
    // Refuse OTA while the SoftAP is open: anyone in range could reflash the device,
    // so require a WPA2 key first. Config writes stay allowed — that's how the
    // user sets a password to close the AP.
    uint32_t start = esp_log_timestamp();
    if (ap_is_open()) {
        ESP_LOGW(TAG, "OTA rejected: SoftAP is open (set a WPA2 password first)");
        return ota_fail(req, HTTPD_403_FORBIDDEN,
            "OTA is disabled on an open access point. Set a SoftAP password of 8 to 63 "
            "characters, switch the web UI off and on with the BOOT button, then retry.");
    }

    status_led_set(LED_STATE_OTA);

    int total = req->content_len;
    if (total <= 0) {
        status_led_set(LED_STATE_ERROR);
        return ota_fail(req, HTTPD_400_BAD_REQUEST, "empty upload");
    }

    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (!part) {
        status_led_set(LED_STATE_ERROR);
        return ota_fail(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no OTA partition");
    }
    if ((uint32_t)total > part->size) {
        status_led_set(LED_STATE_ERROR);
        ESP_LOGE(TAG, "OTA image %d > partition %s (%lu)", total, part->label, (unsigned long)part->size);
        return ota_fail(req, HTTPD_400_BAD_REQUEST, "image too large for partition");
    }
    ESP_LOGW(TAG, "OTA -> %s (%d bytes incoming)", part->label, total);

    esp_ota_handle_t h;
    if (esp_ota_begin(part, total, &h) != ESP_OK) {
        status_led_set(LED_STATE_ERROR);
        return ota_fail(req, HTTPD_500_INTERNAL_SERVER_ERROR, "ota_begin failed");
    }

    char    buf[1024];
    char    head[OTA_HEADER_NEED];
    int     head_len = 0;
    int     received = 0;
    int     next_pct = 10;
    bool    ok = true;
    bool    too_slow = false;
    bool    header_ok = false;

    while (received < total) {
        int want = (total - received) < (int)sizeof(buf) ? (total - received) : (int)sizeof(buf);
        // Bail on a stalled or endless upload instead of blocking the httpd worker.
        int r = recv_some(req, buf, want, start, OTA_DEADLINE_MS);
        if (r <= 0) {
            ESP_LOGE(TAG, "OTA recv error %d at %d/%d", r, received, total);
            too_slow = r == HTTPD_SOCK_ERR_TIMEOUT || esp_log_timestamp() - start >= OTA_DEADLINE_MS;
            ok = false;
            break;
        }

        // Validate the firmware header once enough bytes have arrived, before
        // we trust the rest of the stream.
        if (!header_ok) {
            int copy = r;
            if (head_len + copy > (int)sizeof(head)) copy = (int)sizeof(head) - head_len;
            memcpy(head + head_len, buf, copy);
            head_len += copy;
            if (head_len >= (int)sizeof(head)) {
                if ((uint8_t)head[0] != ESP_IMAGE_HEADER_MAGIC) {
                    ESP_LOGE(TAG, "bad image magic 0x%02x", (uint8_t)head[0]);
                    ok = false;
                    break;
                }
                esp_app_desc_t newd;
                memcpy(&newd, head + sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t),
                       sizeof(newd));
                if (newd.magic_word != ESP_APP_DESC_MAGIC_WORD) {
                    ESP_LOGE(TAG, "bad app descriptor magic 0x%08lx", (unsigned long)newd.magic_word);
                    ok = false;
                    break;
                }
                const esp_app_desc_t *cur = esp_app_get_description();
                if (strncmp(newd.project_name, cur->project_name, sizeof(newd.project_name)) != 0) {
                    ESP_LOGW(TAG, "OTA project '%s' != running '%s' (flashing anyway)",
                             newd.project_name, cur->project_name);
                }
                ESP_LOGW(TAG, "OTA image OK: project='%s' version='%s'", newd.project_name, newd.version);
                header_ok = true;
            }
        }

        if (esp_ota_write(h, buf, r) != ESP_OK) {
            ESP_LOGE(TAG, "esp_ota_write failed at %d/%d", received, total);
            ok = false;
            break;
        }
        received += r;

        int pct = (int)((int64_t)received * 100 / total);
        if (pct >= next_pct) {
            ESP_LOGW(TAG, "OTA %d%% (%d/%d)", pct, received, total);
            next_pct += 10;
        }
    }

    // Require: no error, the full declared length, and a validated header.
    if (ok && received == total && header_ok &&
        esp_ota_end(h) == ESP_OK && esp_ota_set_boot_partition(part) == ESP_OK) {
        httpd_resp_sendstr(req, "OK — rebooting into new firmware. Press BOOT on Aether to open this page again.");
        ESP_LOGW(TAG, "OTA complete (%d bytes), rebooting", received);
        vTaskDelay(pdMS_TO_TICKS(800));
        esp_restart();
    } else {
        esp_ota_abort(h);
        status_led_set(LED_STATE_ERROR);
        ESP_LOGE(TAG, "OTA aborted (received %d/%d, ok=%d, header_ok=%d)",
                 received, total, ok, header_ok);
        if (too_slow) {
            return ota_fail(req, HTTPD_408_REQ_TIMEOUT, "The upload was too slow. Move closer to Aether "
                            "and try again; the old version is still installed.");
        }
        return ota_fail(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OTA failed");
    }
    return ESP_OK;
}

static esp_err_t api_threats_get(httpd_req_t *req) {
    dc_threat_t t[16];
    int n = detector_threats(t, 16);
    char buf[1024];
    int o = snprintf(buf, sizeof(buf), "{\"threats\":[");
    for (int i = 0; i < n; i++) {
        if (o > (int)sizeof(buf) - 160) break;   // ensure room for one entry + "]}"
        o += snprintf(buf + o, sizeof(buf) - o,
            "%s{\"id\":\"%02x%02x%02x%02x%02x%02x\",\"radio\":\"%s\",\"kind\":\"%s\","
            "\"rssi\":%d,\"minutes\":%u,\"scenes\":%u}",
            i ? "," : "",
            t[i].id[0], t[i].id[1], t[i].id[2], t[i].id[3], t[i].id[4], t[i].id[5],
            t[i].radio == DC_RADIO_BLE ? "ble" : "wifi",
            evlog_tracker_name(t[i].tracker_kind), t[i].rssi, t[i].minutes, t[i].scenes);
    }
    if (o > (int)sizeof(buf) - 3) o = (int)sizeof(buf) - 3;
    o += snprintf(buf + o, sizeof(buf) - o, "]}");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, buf);
}

static void hex(char *out, const uint8_t *b, size_t n) {
    for (size_t i = 0; i < n; i++) sprintf(out + 2 * i, "%02x", b[i]);
    out[2 * n] = '\0';
}

// What was heard around before the page was opened. Names are any bytes from the air, so they go out as hex.
static esp_err_t api_near_get(httpd_req_t *req) {
    httpd_resp_set_type(req, "application/json");
    int o = snprintf(s_resp, sizeof(s_resp), "{\"devices\":[");
    bool first = true;
    for (int i = 0; i < NEAR_MAX; i++) {
        near_dev_t d;
        uint32_t age_s;
        if (!nearby_get(i, &d, &age_s)) continue;
        if (o > (int)sizeof(s_resp) - 256) {   // room for one entry + "]}"
            if (httpd_resp_send_chunk(req, s_resp, o) != ESP_OK) return ESP_FAIL;
            o = 0;
        }
        char id[13], net[13], name[2 * sizeof(d.name) + 1];
        hex(id, d.id, 6);
        hex(net, d.net, 6);
        hex(name, d.name, d.name_len);
        o += snprintf(s_resp + o, sizeof(s_resp) - o,
            "%s{\"id\":\"%s\",\"radio\":\"%s\",\"ap\":%d,\"net\":\"%s\",\"name\":\"%s\","
            "\"rssi\":%d,\"bytes\":%lu,\"age_s\":%lu}",
            first ? "" : ",", id, d.kind == NEAR_BLE ? "ble" : "wifi", d.kind == NEAR_AP, net, name,
            d.rssi, (unsigned long)d.bytes, (unsigned long)age_s);
        first = false;
    }
    o += snprintf(s_resp + o, sizeof(s_resp) - o, "]}");
    if (httpd_resp_send_chunk(req, s_resp, o) != ESP_OK) return ESP_FAIL;
    return httpd_resp_send_chunk(req, NULL, 0);
}

static bool json_id(const cJSON *root, uint8_t id[6]) {
    const cJSON *it = cJSON_IsObject(root) ? cJSON_GetObjectItemCaseSensitive(root, "id") : NULL;
    if (!cJSON_IsString(it) || !it->valuestring || strlen(it->valuestring) != 12) return false;
    for (int i = 0; i < 6; i++) {
        int hi = hexval(it->valuestring[i * 2]), lo = hexval(it->valuestring[i * 2 + 1]);
        if (hi < 0 || lo < 0) return false;
        id[i] = (uint8_t)((hi << 4) | lo);
    }
    return true;
}

static esp_err_t bad_id(httpd_req_t *req) {
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_status(req, "400 Bad Request");
    return httpd_resp_sendstr(req, "{\"status\":\"bad id\"}");
}

// Find it: {"id","radio"} starts a search when the page closes, {"on":false} forgets it, and a ringing too.
static esp_err_t api_find_post(httpd_req_t *req) {
    char body[96];
    if (recv_body(req, body, sizeof(body)) < 0) return httpd_resp_send_500(req);
    cJSON *root = cJSON_Parse(body);
    uint8_t id[6];
    bool on = cJSON_IsObject(root) && cjson_get_bool(root, "on", true);
    const cJSON *radio = cJSON_IsObject(root) ? cJSON_GetObjectItemCaseSensitive(root, "radio") : NULL;
    bool wifi = cJSON_IsString(radio) && !strcmp(radio->valuestring, "wifi");
    bool off = cJSON_IsObject(root) && !on;
    bool ok = off || json_id(root, id);
    cJSON_Delete(root);
    if (!ok) return bad_id(req);
    httpd_resp_set_type(req, "application/json");
    if (off) {
        finder_cancel();
        ring_tag_forget();
        return httpd_resp_sendstr(req, "{\"status\":\"off\"}");
    }
#if CONFIG_AETHER_STATUS_LED_NONE
    httpd_resp_set_status(req, "409 Conflict");
    return httpd_resp_sendstr(req, "{\"status\":\"This board has no status light to show the way with.\"}");
#else
    finder_ask(wifi ? DC_RADIO_WIFI : DC_RADIO_BLE, id, wifi ? nearby_channel(id) : 0);
    return httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
#endif
}

// Make it ring: {"id"} of a tag on the radar, once the page is closed.
static esp_err_t api_ring_post(httpd_req_t *req) {
    char body[64];
    if (recv_body(req, body, sizeof(body)) < 0) return httpd_resp_send_500(req);
    cJSON *root = cJSON_Parse(body);
    uint8_t id[6];
    bool ok = json_id(root, id);
    cJSON_Delete(root);
    if (!ok) return bad_id(req);
    httpd_resp_set_type(req, "application/json");
    bool random_addr;
    if (!detector_ring_target(id, &random_addr)) {
        httpd_resp_set_status(req, "409 Conflict");
        return httpd_resp_sendstr(req, "{\"status\":\"Aether does not know how to make this one ring, or it is gone.\"}");
    }
    if (!ring_tag_ask(id, random_addr)) {
        httpd_resp_set_status(req, "409 Conflict");
        return httpd_resp_sendstr(req, "{\"status\":\"Not possible just now. Try again in a few seconds.\"}");
    }
    return httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
}

static esp_err_t api_allow_post(httpd_req_t *req) {
    char body[128];
    if (recv_body(req, body, sizeof(body)) < 0) return httpd_resp_send_500(req);
    cJSON *root = cJSON_Parse(body);
    uint8_t id[6];
    if (!json_id(root, id)) {
        cJSON_Delete(root);
        return bad_id(req);
    }
    bool on = cjson_get_bool(root, "on", true); // default add
    cJSON_Delete(root);
    dc_allow_result_t r = detector_allow(id, on);
    httpd_resp_set_type(req, "application/json");
    switch (r) {
    case DC_ALLOW_OK:      return httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    case DC_ALLOW_SESSION: return httpd_resp_sendstr(req, "{\"status\":\"session\"}");
    case DC_ALLOW_FULL:
        httpd_resp_set_status(req, "409 Conflict");
        return httpd_resp_sendstr(req, "{\"status\":\"full\"}");
    default:
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, "{\"status\":\"not saved\"}");
    }
}

static esp_err_t api_safe_post(httpd_req_t *req) {
    detector_begin_safe();
    sentinel_begin_safe();
    ESP_LOGW(TAG, "safe/learning window started via API");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"status\":\"learning\"}");
}

// Radar feed: currently-heard followers + trusted devices (blips), plus the
// full allowlist (the trusted-device management list).
static esp_err_t api_radar_get(httpd_req_t *req) {
    dc_radar_t dev[20];
    int nd = detector_radar(dev, 20);
    uint8_t trust[32][6];
    int nt = detector_allowlist(trust, 32);

    // Kind-level tracker alerts: an unexplained number of one tracker kind has
    // stayed close across scene changes (rotation-proof).
    dc_kind_alert_t ka[DC_TRK_COUNT];
    int nk = detector_kind_alerts(ka, DC_TRK_COUNT);
    web_radar_json(s_resp, sizeof(s_resp), dev, nd, detector_threat_count(), trust, nt, ka, nk);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, s_resp);
}

static esp_err_t api_threatlog_get(httpd_req_t *req) {
    threat_log_t log[24];
    int n = detector_threatlog(log, 24);
    char *buf = s_resp;
    int o = snprintf(buf, sizeof(s_resp), "{\"log\":[");
    for (int i = 0; i < n; i++) {
        if (o > (int)sizeof(s_resp) - 160) break;
        o += snprintf(buf + o, sizeof(s_resp) - o,
            "%s{\"boot\":%u,\"uptime_min\":%u,\"kind\":\"%s\","
            "\"id\":\"%02x%02x%02x%02x%02x%02x\",\"rssi\":%d,\"minutes\":%u,\"scenes\":%u}",
            i ? "," : "", log[i].boot, log[i].uptime_min, evlog_tracker_name(log[i].kind),
            log[i].id[0], log[i].id[1], log[i].id[2], log[i].id[3], log[i].id[4], log[i].id[5],
            log[i].rssi, log[i].minutes, log[i].scenes);
    }
    o += snprintf(buf + o, sizeof(s_resp) - o, "]}");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, buf);
}

static esp_err_t api_jamlog_get(httpd_req_t *req) {
    jam_event_t log[16];
    int n = jam_detect_journal(log, 16);
    char buf[1024];
    int o = snprintf(buf, sizeof(buf), "{\"log\":[");
    for (int i = 0; i < n; i++) {
        if (o > (int)sizeof(buf) - 80) break;
        o += snprintf(buf + o, sizeof(buf) - o,
            "%s{\"boot\":%u,\"uptime_min\":%u,\"band\":%u,\"peak\":%d,\"rate\":%u,\"dur\":%u}",
            i ? "," : "", log[i].boot, log[i].uptime_min, (unsigned)log[i].band,
            (int)log[i].peak_energy, (unsigned)log[i].peak_rate, (unsigned)log[i].duration_s);
    }
    o += snprintf(buf + o, sizeof(buf) - o, "]}");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, buf);
}

// Unified forensic timeline: jam episodes, confirmed followers, kind-level tracker
// alerts and boots, newest-first. (The jam-only /api/jamlog and follower-only
// /api/threatlog remain as per-feature detail views.)
static esp_err_t api_events_get(httpd_req_t *req) {
    evlog_entry_t log[EVLOG_CAP];
    int n = events_read(log, EVLOG_CAP);
    uint16_t cur_boot = 0;
    for (int i = 0; i < n; i++) {
        if (log[i].boot > cur_boot) cur_boot = log[i].boot;
    }

    cJSON *root = cJSON_CreateObject();
    cJSON *arr = root ? cJSON_AddArrayToObject(root, "log") : NULL;
    if (!arr) { cJSON_Delete(root); return httpd_resp_send_500(req); }

    for (int i = 0; i < n; i++) {
        const evlog_entry_t *e = &log[i];
        cJSON *it = cJSON_CreateObject();
        if (!it) break;
        cJSON_AddStringToObject(it, "kind", evlog_kind_name(e->kind));
        cJSON_AddNumberToObject(it, "boot", e->boot);
        cJSON_AddNumberToObject(it, "uptime_min", e->uptime_min);
        if (s_epoch_offset_s > 0 && e->boot == cur_boot) {
            cJSON_AddNumberToObject(it, "epoch_s",
                (double)(s_epoch_offset_s + (int64_t)e->uptime_min * 60));
        }
        switch (e->kind) {
            case EVLOG_JAM:
                cJSON_AddNumberToObject(it, "band", e->d.jam.band);
                cJSON_AddNumberToObject(it, "peak", e->d.jam.peak_energy);
                cJSON_AddNumberToObject(it, "rate", e->d.jam.peak_rate);
                cJSON_AddNumberToObject(it, "dur", e->d.jam.duration_s);
                break;
            case EVLOG_FOLLOWER:
                cJSON_AddNumberToObject(it, "radio", e->d.follower.radio);
                cJSON_AddStringToObject(it, "tracker", evlog_tracker_name(e->d.follower.tracker_kind));
                cJSON_AddNumberToObject(it, "rssi", e->d.follower.rssi);
                cJSON_AddNumberToObject(it, "minutes", e->d.follower.minutes);
                break;
            case EVLOG_KIND_ALERT:
                cJSON_AddStringToObject(it, "tracker", evlog_tracker_name(e->d.kind_alert.tracker_kind));
                cJSON_AddNumberToObject(it, "present", e->d.kind_alert.present);
                cJSON_AddNumberToObject(it, "baseline", e->d.kind_alert.baseline);
                break;
            case EVLOG_CELL_ANOMALY:
                cJSON_AddNumberToObject(it, "band", e->d.cell.band);
                cJSON_AddNumberToObject(it, "flags", e->d.cell.flags);
                cJSON_AddNumberToObject(it, "pci", e->d.cell.pci);
                cJSON_AddNumberToObject(it, "sig_x10", e->d.cell.sig_x10);
                break;
            case EVLOG_DRONE:
                cJSON_AddStringToObject(it, "src", drone_src_name(e->d.drone.src));
                cJSON_AddNumberToObject(it, "rssi", e->d.drone.rssi);
                cJSON_AddNumberToObject(it, "freq", e->d.drone.freq_mhz);
                break;
            case EVLOG_ROGUE_AP:
                cJSON_AddNumberToObject(it, "ch", e->d.rogue_ap.channel);
                cJSON_AddNumberToObject(it, "rssi", e->d.rogue_ap.rssi);
                cJSON_AddStringToObject(it, "ssid", e->d.rogue_ap.ssid);
                break;
            case EVLOG_RECORDER:
                cJSON_AddStringToObject(it, "maker", rec_maker_name(e->d.recorder.maker));
                cJSON_AddStringToObject(it, "what", rec_what(e->d.recorder.maker));
                cJSON_AddStringToObject(it, "sure", rec_sure_name(e->d.recorder.sure));
                cJSON_AddNumberToObject(it, "rssi", e->d.recorder.rssi);
                break;
            default: break;
        }
        cJSON_AddItemToArray(arr, it);
    }

    uint32_t drone_dropped, rogue_dropped, rec_dropped;
    events_dropped(&drone_dropped, &rogue_dropped, &rec_dropped);
    cJSON *dropped = cJSON_AddObjectToObject(root, "dropped");
    if (dropped) {
        cJSON_AddNumberToObject(dropped, "follower", detector_unreported());
        cJSON_AddNumberToObject(dropped, "drone", drone_dropped);
        cJSON_AddNumberToObject(dropped, "rogue_ap", rogue_dropped);
        cJSON_AddNumberToObject(dropped, "recorder", rec_dropped);
    }
    return send_cjson(req, root);
}

static esp_err_t api_sentinel_get(httpd_req_t *req) {
    sentinel_status_t ss;
    sentinel_get_status(&ss);
    sentinel_spec_t sp;
    bool has_spec = sentinel_get_spec(&sp);
    static lte_cell_rec_t cells[12];   // server task only, like s_resp
    int nc = sentinel_get_cells(cells, 12);
    char selftest[128], ping[128];
    web_test_json(selftest, sizeof(selftest), &ss.selftest, esp_log_timestamp());
    web_test_json(ping, sizeof(ping), &ss.ping, esp_log_timestamp());

    char *buf = s_resp;
    int o = snprintf(buf, sizeof(s_resp),
        "{\"connected\":%s,\"lte_ready\":%s,\"lte_anomaly\":%s,"
        "\"mode\":%u,\"xtal_ppb\":%ld,\"temp_c\":%d,\"uptime_s\":%lu,"
        "\"rx_frames\":%lu,\"crc_errors\":%lu,"
        "\"tx_caps\":%u,\"tx_pkts\":%lu,\"tx_cfo\":%lu,\"tx_bistatic\":%lu,"
        "\"cfo_window_ms\":%lu,\"cfo_hits\":%lu,\"old_fw\":%s,"
        "\"bistatic\":{\"tx\":%lu,\"rx\":%lu,\"rssi\":%d,\"base_x10\":%d,\"delta_x10\":%d,\"prr\":%u,\"motion\":%s},"
        "\"selftest\":%s,\"ping\":%s,\"spec\":",
        ss.connected?"true":"false", ss.lte_ready?"true":"false", ss.lte_anomaly?"true":"false",
        (unsigned)ss.mode, (long)ss.xtal_ppb, (int)ss.temp_c, (unsigned long)ss.uptime_s,
        (unsigned long)ss.rx_frames, (unsigned long)ss.crc_errors,
        (unsigned)ss.tx_caps, (unsigned long)ss.tx_pkts,
        (unsigned long)ss.tx_cfo_cnt, (unsigned long)ss.tx_bistatic_cnt,
        (unsigned long)ss.cfo_window_ms, (unsigned long)ss.cfo_hits, ss.old_fw?"true":"false",
        (unsigned long)ss.bistatic.tx_count, (unsigned long)ss.bistatic.rx_count,
        (int)ss.bistatic.last_rssi, (int)ss.bistatic.baseline_rssi_x10,
        (int)ss.bistatic.delta_db_x10, (unsigned)ss.bistatic.prr_pct,
        ss.bistatic.motion_detected?"true":"false",
        selftest, ping);
    if (has_spec) {
        o += snprintf(buf + o, sizeof(s_resp) - o,
            "{\"center_mhz\":%u,\"bw_mhz\":%u,\"peak_dbm\":%d,\"floor_dbm\":%d,\"bins\":[",
            (unsigned)sp.center_mhz, (unsigned)sp.bw_mhz, (int)sp.peak_dbm, (int)sp.floor_dbm);
        for (int i = 0; i < sp.nbins && o < (int)sizeof(s_resp) - 128; i++) {
            o += snprintf(buf + o, sizeof(s_resp) - o, "%s%d", i ? "," : "", (int)sp.bins[i]);
        }
        o += snprintf(buf + o, sizeof(s_resp) - o, "]}");
    } else {
        o += snprintf(buf + o, sizeof(s_resp) - o, "null");
    }
    o += snprintf(buf + o, sizeof(s_resp) - o, ",\"cells\":[");
    for (int i = 0; i < nc && o < (int)sizeof(s_resp) - 140; i++) {
        o += snprintf(buf + o, sizeof(s_resp) - o,
            "%s{\"band\":%u,\"mhz\":%.1f,\"pci\":%u,\"plmn\":%lu,\"tac\":%u,\"sig\":%.1f,\"snr\":%.1f,\"anom\":%u}",
            i ? "," : "", (unsigned)cells[i].band, cells[i].mhz_x10 / 10.0,
            (unsigned)cells[i].pci, (unsigned long)cells[i].plmn, (unsigned)cells[i].tac,
            cells[i].sig_x10 / 10.0, cells[i].snr_x10 / 10.0, (unsigned)cells[i].anom_flags);
    }
    if (o > (int)sizeof(s_resp) - 3) o = (int)sizeof(s_resp) - 3;
    o += snprintf(buf + o, sizeof(s_resp) - o, "]}");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, buf);
}

static esp_err_t api_sentinel_cmd_post(httpd_req_t *req) {
    char body[128];
    if (recv_body(req, body, sizeof(body)) < 0) return httpd_resp_send_500(req);
    cJSON *root = cJSON_Parse(body);
    const cJSON *cmd_it = cJSON_IsObject(root) ? cJSON_GetObjectItemCaseSensitive(root, "cmd") : NULL;
    if (!cJSON_IsString(cmd_it) || !cmd_it->valuestring || cmd_it->valuestring[0] == '\0') {
        cJSON_Delete(root);
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"status\":\"bad cmd\"}");
    }
    const char *cmd = cmd_it->valuestring;
    bool allowed = (strcmp(cmd, "SCAN_LTE") == 0) ||
                   (strcmp(cmd, "SCAN_SPEC") == 0) ||
                   (strcmp(cmd, "SAFE") == 0) ||
                   (strcmp(cmd, "BISTATIC") == 0) ||
                   (strcmp(cmd, "SELFTEST") == 0);
    if (!allowed) {
        cJSON_Delete(root);
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"status\":\"unsupported cmd\"}");
    }
    // The C6 hears the answer to these two with its Bluetooth scan, which is off while the page is served:
    // they are only noted here and run after it is closed.
    bool test = strcmp(cmd, "BISTATIC") == 0 || strcmp(cmd, "SELFTEST") == 0;
    const char *blocked = test ? sentinel_test_blocked() : NULL;
    if (blocked) {
        cJSON_Delete(root);
        httpd_resp_set_status(req, "409 Conflict");
        httpd_resp_set_type(req, "application/json");
        char reply[80];
        snprintf(reply, sizeof(reply), "{\"status\":\"Blocked: %s\"}", blocked);
        return httpd_resp_sendstr(req, reply);
    }
    if (test)                          sentinel_test_ask(strcmp(cmd, "SELFTEST") == 0);
    else if (strcmp(cmd, "SAFE") == 0) sentinel_begin_safe();
    else                               sentinel_send_cmd(cmd, NULL);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, test ? "{\"status\":\"asked\"}" : "{\"status\":\"sent\"}");
}

static esp_err_t api_world_get(httpd_req_t *req) {
    tech_summary_t sum;
    world_sensor_get_summary(&sum);
    drone_rec_t drones[10];
    int nd = world_sensor_get_drones(drones, 10);

    cJSON *root = cJSON_CreateObject();
    cJSON *sj = root ? cJSON_AddObjectToObject(root, "summary") : NULL;
    cJSON *dj = root ? cJSON_AddArrayToObject(root, "drones") : NULL;
    if (!sj || !dj) { cJSON_Delete(root); return httpd_resp_send_500(req); }

    cJSON_AddNumberToObject(sj, "cameras", sum.counts[TECH_CAT_CAMERA]);
    cJSON_AddNumberToObject(sj, "smarthome", sum.counts[TECH_CAT_SMARTHOME]);
    cJSON_AddNumberToObject(sj, "personal", sum.counts[TECH_CAT_PERSONAL]);
    cJSON_AddNumberToObject(sj, "trackers", sum.counts[TECH_CAT_TRACKER]);
    cJSON_AddNumberToObject(sj, "drones", sum.counts[TECH_CAT_DRONE]);
    cJSON_AddNumberToObject(sj, "infra", sum.counts[TECH_CAT_INFRA]);
    cJSON_AddNumberToObject(sj, "aps", sum.ap_count);
    cJSON_AddNumberToObject(sj, "evil_twins", sum.evil_twin_count);
    cJSON_AddNumberToObject(sj, "karma_aps", sum.karma_count);
    cJSON_AddNumberToObject(sj, "downgrades", sum.downgrade_count);
    cJSON_AddNumberToObject(sj, "deauth_targeted", sum.deauth_targeted_count);
    cJSON_AddNumberToObject(sj, "matter_devices", sum.matter_count);
    cJSON_AddStringToObject(sj, "last_evil_ssid", sum.last_evil_ssid);
    cJSON_AddNumberToObject(sj, "ieee154_pans", sum.ieee154_pans);

    for (int i = 0; i < nd; i++) {
        cJSON *it = cJSON_CreateObject();
        if (!it) break;
        cJSON_AddStringToObject(it, "src", drone_src_name(drones[i].src));
        cJSON_AddStringToObject(it, "label", drones[i].label[0] ? drones[i].label : "unknown");
        cJSON_AddNumberToObject(it, "rssi", drones[i].rssi);
        cJSON_AddNumberToObject(it, "freq", drones[i].freq_mhz);
        cJSON_AddBoolToObject(it, "has_loc", drones[i].has_loc);
        cJSON_AddNumberToObject(it, "lat", drones[i].lat_e7 / 1e7);
        cJSON_AddNumberToObject(it, "lon", drones[i].lon_e7 / 1e7);
        cJSON_AddNumberToObject(it, "alt", drones[i].alt_m);
        cJSON_AddItemToArray(dj, it);
    }
    static rec_state_t recs;   // server task only, like s_resp
    uint32_t at_ms;
    world_sensor_get_recorders(&recs, &at_ms);
    cJSON *rj = cJSON_AddArrayToObject(root, "recorders");
    for (uint8_t m = 1; rj && m < REC_M_COUNT; m++) {
        if (!rec_around(&recs, m, at_ms)) continue;
        const rec_seen_t *r = &recs.m[m];
        cJSON *it = cJSON_CreateObject();
        if (!it) break;
        char id[13];
        snprintf(id, sizeof(id), "%02x%02x%02x%02x%02x%02x", r->id[0], r->id[1], r->id[2], r->id[3], r->id[4], r->id[5]);
        cJSON_AddStringToObject(it, "id", id);
        cJSON_AddStringToObject(it, "radio", r->radio == DC_RADIO_BLE ? "ble" : "wifi");
        cJSON_AddStringToObject(it, "maker", rec_maker_name(m));
        cJSON_AddStringToObject(it, "what", rec_what(m));
        cJSON_AddStringToObject(it, "sure", rec_sure_name(r->sure));
        cJSON_AddNumberToObject(it, "rssi", r->rssi);
        cJSON_AddNumberToObject(it, "age_s", (at_ms - r->last_ms) / 1000);
        cJSON_AddItemToArray(rj, it);
    }
    return send_cjson(req, root);
}

static esp_err_t api_posture_post(httpd_req_t *req) {
    char body[64];
    if (recv_body(req, body, sizeof(body)) < 0) return httpd_resp_send_500(req);
    cJSON *root = cJSON_Parse(body);
    uint32_t p = 0;
    bool ok = cJSON_IsObject(root) && cjson_get_uint(root, "posture", &p) && p <= 3;
    cJSON_Delete(root);
    if (!ok) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"status\":\"bad posture\"}");
    }
    aether_cfg_t c;
    config_snapshot(&c);
    c.posture = (uint8_t)p;
    if (config_apply_and_save(&c) != ESP_OK) return save_failed(req);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
}

static esp_err_t api_time_post(httpd_req_t *req) {
    char body[64];
    if (recv_body(req, body, sizeof(body)) < 0) return httpd_resp_send_500(req);
    cJSON *root = cJSON_Parse(body);
    const cJSON *ep = cJSON_IsObject(root) ? cJSON_GetObjectItemCaseSensitive(root, "epoch_s") : NULL;
    if (!cJSON_IsNumber(ep) || ep->valuedouble < 1700000000.0) {
        cJSON_Delete(root);
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"status\":\"bad epoch\"}");
    }
    int64_t epoch_s = (int64_t)ep->valuedouble;
    cJSON_Delete(root);
    int64_t up_s = (int64_t)(esp_log_timestamp() / 1000);
    s_epoch_offset_s = epoch_s - up_s;
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
}

static esp_err_t api_pcap_get(httpd_req_t *req) {
    enum { PCAP_OUT_MAX = 12288 };
    uint8_t *buf = malloc(PCAP_OUT_MAX);
    if (!buf) return httpd_resp_send_500(req);
    size_t n = pcap_capture_export(buf, PCAP_OUT_MAX);
    httpd_resp_set_type(req, "application/octet-stream");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"aether-capture.pcapng\"");
    esp_err_t err = httpd_resp_send(req, (const char *)buf, (ssize_t)n);
    free(buf);
    return err;
}

// Both event files, one after the other; every line carries its boot and uptime.
static esp_err_t api_events_jsonl_get(httpd_req_t *req) {
    static const char *const paths[] = { EVENTS_JSONL_PATH, EVENTS_AIR_JSONL_PATH };
    httpd_resp_set_type(req, "application/x-ndjson");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"aether-events.jsonl\"");
    char chunk[1024];
    for (int i = 0; i < 2; i++) {
        FILE *f = fopen(paths[i], "rb");
        if (!f) continue;   // nothing of this sort recorded yet
        size_t n;
        while ((n = fread(chunk, 1, sizeof(chunk), f)) > 0) {
            if (httpd_resp_send_chunk(req, chunk, n) != ESP_OK) {
                fclose(f);
                return ESP_FAIL;
            }
        }
        fclose(f);
    }
    return httpd_resp_send_chunk(req, NULL, 0);
}

// {"on":true|false} asks for a recording of the next walk; {"delete":true} removes the one stored.
static esp_err_t api_walk_post(httpd_req_t *req) {
    char body[64];
    if (recv_body(req, body, sizeof(body)) < 0) return httpd_resp_send_500(req);
    cJSON *root = cJSON_Parse(body);
    const cJSON *on = cJSON_IsObject(root) ? cJSON_GetObjectItemCaseSensitive(root, "on") : NULL;
    bool del = cJSON_IsObject(root) && cjson_get_bool(root, "delete", false);
    bool ok = del || cJSON_IsBool(on);
    bool arm = cJSON_IsTrue(on);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    if (!ok) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"status\":\"bad request\"}");
    }
    if (!del) {
        walk_store_arm(arm);
    } else if (!walk_store_delete()) {
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, "{\"status\":\"The recording was not deleted. Try again.\"}");
    }
    return httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
}

// Recording is stopped while the page is served, so the file is whole.
static esp_err_t api_walk_get(httpd_req_t *req) {
    FILE *f = fopen(WALK_PATH, "rb");
    if (!f) return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "No recording");
    httpd_resp_set_type(req, "application/octet-stream");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"aether-walk.bin\"");
    char chunk[1024];
    size_t n;
    while ((n = fread(chunk, 1, sizeof(chunk), f)) > 0) {
        if (httpd_resp_send_chunk(req, chunk, n) != ESP_OK) {
            fclose(f);
            return ESP_FAIL;
        }
    }
    fclose(f);
    return httpd_resp_send_chunk(req, NULL, 0);
}

static httpd_handle_t srv = NULL;
static TaskHandle_t   s_ws_task = NULL;
static int            s_ws_fds[2] = { -1, -1 };

static esp_err_t api_ws_get(httpd_req_t *req) {
    if (req->method == HTTP_GET) {
        int fd = httpd_req_to_sockfd(req);
        if (fd >= 0) {
            bool known = (s_ws_fds[0] == fd || s_ws_fds[1] == fd);
            if (!known) {
                if (s_ws_fds[0] < 0) s_ws_fds[0] = fd;
                else if (s_ws_fds[1] < 0) s_ws_fds[1] = fd;
                else s_ws_fds[0] = fd;
            }
        }
        return ESP_OK;
    }
    return ESP_OK;
}

static void ws_push_task(void *arg) {
    (void)arg;
    for (;;) {
        // webui_stop notifies: end now, while the server still exists.
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000))) break;
        if (s_ws_fds[0] < 0 && s_ws_fds[1] < 0) continue;

        sentinel_spec_t sp;
        bool has_spec = sentinel_get_spec(&sp);
        sentinel_status_t ss;
        sentinel_get_status(&ss);
        char msg[512];
        int o = snprintf(msg, sizeof(msg),
            "{\"type\":\"tick\",\"threats\":%lu,\"drones\":%u,\"jam\":%u,"
            "\"sent\":%u,\"lte_anom\":%u,\"tx_caps\":%u,\"motion\":%u,\"spec\":",
            (unsigned long)detector_threat_count(),
            (unsigned)world_sensor_drone_active(),
            (unsigned)jam_detect_alert(),
            (unsigned)ss.connected,
            (unsigned)ss.lte_anomaly,
            (unsigned)ss.tx_caps,
            (unsigned)ss.bistatic.motion_detected);
        if (has_spec) {
            o += snprintf(msg + o, sizeof(msg) - o,
                "{\"center_mhz\":%u,\"bw_mhz\":%u,\"peak_dbm\":%d,\"floor_dbm\":%d,\"bins\":[",
                (unsigned)sp.center_mhz, (unsigned)sp.bw_mhz, (int)sp.peak_dbm, (int)sp.floor_dbm);
            for (int i = 0; i < sp.nbins && o < (int)sizeof(msg) - 16; i++) {
                o += snprintf(msg + o, sizeof(msg) - o, "%s%d", i ? "," : "", (int)sp.bins[i]);
            }
            o += snprintf(msg + o, sizeof(msg) - o, "]}");
        } else {
            o += snprintf(msg + o, sizeof(msg) - o, "null");
        }
        o += snprintf(msg + o, sizeof(msg) - o, "}");

        httpd_ws_frame_t pkt = {
            .type = HTTPD_WS_TYPE_TEXT,
            .payload = (uint8_t *)msg,
            .len = (size_t)o,
            .final = true,
        };
        // shortcut: the server task can close a socket and reuse its number between the check and the send;
        // sending from the server task would close that window, but a dead client would then stall it for
        // up to the send timeout. Move it if a stray frame is ever seen.
        for (int i = 0; i < 2; i++) {
            if (s_ws_fds[i] >= 0) {
                // A closed socket's number can come back as a plain HTTP client: never send frames into that.
                if (httpd_ws_get_fd_info(srv, s_ws_fds[i]) != HTTPD_WS_CLIENT_WEBSOCKET ||
                    httpd_ws_send_frame_async(srv, s_ws_fds[i], &pkt) != ESP_OK) {
                    s_ws_fds[i] = -1;
                }
            }
        }
    }
    s_ws_task = NULL;
    vTaskDelete(NULL);
}

// NULL when the request has no such header; "" for one that does not fit, which matches nothing.
static const char *req_hdr(httpd_req_t *req, const char *name, char *buf, size_t n)
{
    esp_err_t err = httpd_req_get_hdr_value_str(req, name, buf, n);
    if (err == ESP_ERR_NOT_FOUND) return NULL;
    return err == ESP_OK ? buf : "";
}

static void refuse(httpd_req_t *req)
{
    static uint32_t logged_ms;
    uint32_t now = esp_log_timestamp();
    if (!logged_ms || now - logged_ms >= 10000u) {
        logged_ms = now;
        ESP_LOGW(TAG, "request refused: wrong Host or Origin");
    }
    // The server answers a web socket handshake before the handler runs: then closing is all that is left.
    if (httpd_ws_get_fd_info(req->handle, httpd_req_to_sockfd(req)) == HTTPD_WS_CLIENT_WEBSOCKET) return;
    httpd_resp_set_status(req, "403 Forbidden");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"Request refused: open Aether at http://192.168.4.1\"}");
    // Only a small body is read; a large one from another site is not worth the server's time.
    if (req->content_len <= 1024) drain(req, now, BODY_DEADLINE_MS);
}

// Every route goes through here, with its own handler in user_ctx.
static esp_err_t guarded(httpd_req_t *req)
{
    esp_err_t (*handler)(httpd_req_t *) = (esp_err_t (*)(httpd_req_t *))req->user_ctx;
    // Web socket frames after the handshake come here too: neither GET nor POST, and no headers left.
    if (req->method != HTTP_GET && req->method != HTTP_POST) return handler(req);

    char host[24], origin[24];
    // A browser sends Origin with every POST and web socket handshake; a plain GET of ours has none.
    bool needs_origin = req->method == HTTP_POST || handler == api_ws_get;
    if (!web_request_allowed(req_hdr(req, "Host", host, sizeof(host)),
                             needs_origin ? req_hdr(req, "Origin", origin, sizeof(origin)) : NULL)) {
        refuse(req);
        return ESP_FAIL;   // closes the socket
    }
    esp_err_t err = handler(req);
    // The server would read what a handler left of the body with no time limit: do it here instead.
    if (err == ESP_OK && req->content_len && !drain(req, esp_log_timestamp(), BODY_DEADLINE_MS)) err = ESP_FAIL;
    return err;
}

static void http_start(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.lru_purge_enable = true;
    cfg.stack_size = 8192;
    cfg.max_uri_handlers = 36; // default is 8; we register 32 and want headroom
    cfg.send_wait_timeout = 10;
    cfg.recv_wait_timeout = 10;
    if (httpd_start(&srv, &cfg) != ESP_OK) {
        ESP_LOGE(TAG, "http server start failed");
        return;
    }
    httpd_uri_t routes[] = {
        { .uri = "/",           .method = HTTP_GET,  .handler = index_get },
        { .uri = "/app.css",    .method = HTTP_GET,  .handler = css_get },
        { .uri = "/app.js",     .method = HTTP_GET,  .handler = js_get },
        { .uri = "/api/config", .method = HTTP_GET,  .handler = api_config_get },
        { .uri = "/api/config", .method = HTTP_POST, .handler = api_config_post },
        { .uri = "/api/status", .method = HTTP_GET,  .handler = api_status_get },
        { .uri = "/api/reboot", .method = HTTP_POST, .handler = api_reboot_post },
        { .uri = "/api/alert/test", .method = HTTP_POST, .handler = api_alert_test_post },
        { .uri = "/api/companion/pair",    .method = HTTP_POST, .handler = api_companion_pair_post },
        { .uri = "/api/companion/forget",  .method = HTTP_POST, .handler = api_companion_forget_post },
        { .uri = "/api/close",  .method = HTTP_POST, .handler = api_close_post },
        { .uri = "/api/ota",    .method = HTTP_POST, .handler = api_ota_post },
        { .uri = "/api/threats", .method = HTTP_GET,  .handler = api_threats_get },
        { .uri = "/api/allow",   .method = HTTP_POST, .handler = api_allow_post },
        { .uri = "/api/near",    .method = HTTP_GET,  .handler = api_near_get },
        { .uri = "/api/find",    .method = HTTP_POST, .handler = api_find_post },
        { .uri = "/api/ring",    .method = HTTP_POST, .handler = api_ring_post },
        { .uri = "/api/safe",    .method = HTTP_POST, .handler = api_safe_post },
        { .uri = "/api/radar",   .method = HTTP_GET,  .handler = api_radar_get },
        { .uri = "/api/threatlog", .method = HTTP_GET, .handler = api_threatlog_get },
        { .uri = "/api/jamlog",       .method = HTTP_GET,  .handler = api_jamlog_get },
        { .uri = "/api/events",       .method = HTTP_GET,  .handler = api_events_get },
        { .uri = "/api/sentinel",     .method = HTTP_GET,  .handler = api_sentinel_get },
        { .uri = "/api/sentinel/cmd", .method = HTTP_POST, .handler = api_sentinel_cmd_post },
        { .uri = "/api/world",        .method = HTTP_GET,  .handler = api_world_get },
        { .uri = "/api/posture",      .method = HTTP_POST, .handler = api_posture_post },
        { .uri = "/api/time",         .method = HTTP_POST, .handler = api_time_post },
        { .uri = "/api/pcap",         .method = HTTP_GET,  .handler = api_pcap_get },
        { .uri = "/api/events.jsonl", .method = HTTP_GET,  .handler = api_events_jsonl_get },
        { .uri = "/api/walk",         .method = HTTP_POST, .handler = api_walk_post },
        { .uri = "/api/walk.bin",     .method = HTTP_GET,  .handler = api_walk_get },
        { .uri = "/api/ws",           .method = HTTP_GET,  .handler = api_ws_get, .is_websocket = true },
    };
    for (size_t i = 0; i < sizeof(routes) / sizeof(routes[0]); i++) {
        routes[i].user_ctx = (void *)routes[i].handler;
        routes[i].handler = guarded;
        httpd_register_uri_handler(srv, &routes[i]);
    }
    s_ws_fds[0] = -1;
    s_ws_fds[1] = -1;
    if (!s_ws_task) xTaskCreate(ws_push_task, "aether_ws", 3072, NULL, 3, &s_ws_task);
    ESP_LOGW(TAG, "http server up with %d routes", (int)(sizeof(routes) / sizeof(routes[0])));
}

// Wi-Fi back to STA and everything webui_start paused running again.
static void back_to_sensing(void)
{
#if CONFIG_ESP_COEX_SW_COEXIST_ENABLE
    esp_coex_preference_set(ESP_COEX_PREFER_BALANCE);
#endif
    ESP_ERROR_CHECK(esp_wifi_stop());
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    swarm_init();
    esp_wifi_set_promiscuous(true);
    decoys_wifi_set_paused(false);
    decoys_154_set_paused(false);
    sniff_ble_start();
    world_sensor_set_frozen(false);
    jam_detect_set_paused(false);
    detector_set_paused(false);
    finder_page(false);
    ble_companion_set_page_open(false);   // pairing mode, if asked for, starts now
    wifi_uplink_hold(false);   // sniffing is back: waiting alerts may leave now
}

bool webui_start(void)
{
    if (srv != NULL) return true;
    ESP_LOGW(TAG, "Starting Web UI...");
    // First: ends an alert session, if one runs, and keeps the radio until sensing is back.
    wifi_uplink_hold(true);
    ble_companion_set_page_open(true);   // paired phones stay; pairing mode ends

    // Before anything stops: the page shows it, since no verdict is made while it is served.
    s_jam_at_open = config_get()->jam_detect_enabled && jam_detect_alert();
    jam_detect_set_paused(true);
    detector_set_paused(true);
    ring_tag_cut();   // before the scan is stopped: the end of a link starts it again
    s_close_requested = false;   // one that came in as BOOT closed the page must not close this one

    // Give the SoftAP uncontested RF on the C6's single 2.4 GHz radio.
    world_sensor_set_frozen(true);
    decoys_wifi_set_paused(true);
    decoys_154_set_paused(true);
    sniff_ble_stop();
    esp_wifi_set_promiscuous(false);
    vTaskDelay(pdMS_TO_TICKS(250)); // let task_154 cleanly sleep & disable 802.15.4

    // Tear down ESP-NOW before stopping Wi-Fi, then start clean pure AP matching IDF example.
    swarm_transport_stop();
    ESP_ERROR_CHECK(esp_wifi_stop());
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    if (!wifi_softap_start()) {
        back_to_sensing();
        return false;
    }
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_max_tx_power(78); // 19.5 dBm (matches IDF softAP example)
    esp_wifi_set_ps(WIFI_PS_NONE);
#if CONFIG_ESP_COEX_SW_COEXIST_ENABLE
    esp_coex_preference_set(ESP_COEX_PREFER_WIFI);
#endif

    uint8_t ch = 0;
    wifi_second_chan_t sec = WIFI_SECOND_CHAN_NONE;
    esp_wifi_get_channel(&ch, &sec);
    int8_t pwr = 0;
    esp_wifi_get_max_tx_power(&pwr);
    wifi_config_t chk = {0};
    esp_wifi_get_config(WIFI_IF_AP, &chk);
    ESP_LOGW(TAG, "SoftAP active: ssid='%.*s' ch=%u pwr=%d auth=%d",
             (int)chk.ap.ssid_len, (const char *)chk.ap.ssid,
             ch, (int)pwr, (int)chk.ap.authmode);
    http_start();
    if (!srv) {
        back_to_sensing();
        return false;
    }
    // Only now that the page is up: after a failed start a recording goes on, and a test still waits.
    walk_store_ui(true);     // the recording ends here, with the walk's last records
    finder_page(true);
    sentinel_tests_cut();    // their answer cannot be heard any more
    return true;
}

void webui_stop(void)
{
    if (srv == NULL) return;
    ESP_LOGW(TAG, "Stopping Web UI...");

    // The push task uses the server: wait for it to end before the server goes.
    if (s_ws_task) {
        xTaskNotifyGive(s_ws_task);
        while (s_ws_task) vTaskDelay(pdMS_TO_TICKS(20));
    }
    s_ws_fds[0] = -1;
    s_ws_fds[1] = -1;
    httpd_stop(srv);
    srv = NULL;
    back_to_sensing();
}
