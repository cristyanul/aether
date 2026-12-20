// Web UI: Wi-Fi SoftAP + HTTP server for live config editing and OTA firmware
// upload, served from a LittleFS partition. Toggled on/off at runtime via the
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
#include "esp_http_server.h"
#include "esp_ota_ops.h"
#include "esp_app_format.h"
#include "esp_app_desc.h"
#include "esp_littlefs.h"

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
#include "locate.h"
#include "airtime_arb.h"
#include "sentinel_uart.h"
#include "world_sensor.h"

static const char *TAG = "aether-maint";

// httpd_req_recv times out after recv_wait_timeout (5s default). Cap the number of
// CONSECUTIVE timeouts (reset on any progress) so a stalled client cannot wedge the
// single httpd worker task — and thus every endpoint — until a power cycle.
#define RECV_MAX_TIMEOUTS 6   // ~30s of no data before we abandon the request

// ---------------------------------------------------------------- Wi-Fi SoftAP
static void wifi_softap_start(void)
{
    aether_cfg_t *cfg = config_get();

    wifi_config_t wc = { 0 };
    size_t slen = strnlen(cfg->softap_ssid, sizeof(wc.ap.ssid));
    memcpy(wc.ap.ssid, cfg->softap_ssid, slen);
    wc.ap.ssid_len = slen;
    wc.ap.channel = 1;
    wc.ap.max_connection = 4;
    if (strnlen(cfg->softap_pass, 64) >= 8) {
        memcpy(wc.ap.password, cfg->softap_pass, strnlen(cfg->softap_pass, sizeof(wc.ap.password)));
        wc.ap.authmode = WIFI_AUTH_WPA2_PSK;
    } else {
        wc.ap.authmode = WIFI_AUTH_OPEN; // password too short for WPA2
    }

    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wc));

    ESP_LOGW(TAG, "SoftAP up: SSID='%s' auth=%s  ->  http://192.168.4.1/",
             cfg->softap_ssid,
             wc.ap.authmode == WIFI_AUTH_OPEN ? "open" : "wpa2");
}

// --------------------------------------------------------------- HTTP helpers
static int recv_body(httpd_req_t *req, char *buf, size_t maxlen)
{
    size_t total = 0;
    int timeouts = 0;
    while (total < req->content_len && total + 1 < maxlen) {
        size_t want = req->content_len - total;
        if (want > maxlen - 1 - total) want = maxlen - 1 - total;
        int r = httpd_req_recv(req, buf + total, want);
        if (r <= 0) {
            if (r == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts <= RECV_MAX_TIMEOUTS) continue;
            return -1;   // hard error, or a client that stalled past the cap
        }
        timeouts = 0;    // progress resets the stall counter
        total += r;
    }
    buf[total] = '\0';
    return (int)total;
}

static esp_err_t serve_file(httpd_req_t *req, const char *filepath, const char *content_type) {
    FILE *f = fopen(filepath, "rb");
    if (!f) {
        ESP_LOGE(TAG, "Failed to open file: %s", filepath);
        return httpd_resp_send_404(req);
    }
    httpd_resp_set_type(req, content_type);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    if (fseek(f, 0, SEEK_END) == 0) {
        long sz = ftell(f);
        if (sz > 0 && sz <= 32768 && fseek(f, 0, SEEK_SET) == 0) {
            char *buf = malloc((size_t)sz);
            if (buf) {
                size_t got = fread(buf, 1, (size_t)sz, f);
                fclose(f);
                esp_err_t err = httpd_resp_send(req, buf, (ssize_t)got);
                free(buf);
                return err;
            }
        }
        fseek(f, 0, SEEK_SET);
    }
    char chunk[2048];
    size_t chunksize;
    do {
        chunksize = fread(chunk, 1, sizeof(chunk), f);
        if (chunksize > 0) {
            if (httpd_resp_send_chunk(req, chunk, chunksize) != ESP_OK) {
                fclose(f);
                return ESP_FAIL;
            }
        }
    } while (chunksize != 0);
    fclose(f);
    return httpd_resp_send_chunk(req, NULL, 0); // End of stream
}

// ------------------------------------------------------- tiny JSON extractors
// The config/allow bodies are small, flat JSON objects. These locate a value by
// key and tolerate whitespace around ':' (so a reformatted or pretty-printed
// body parses the same), replacing the earlier fixed-offset atoi()/substring
// matching that broke on any spacing change.
static int hexval(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

// Return a pointer to the first char of "key"'s value, or NULL if the key is
// absent / not followed by a colon.
static const char *json_val(const char *body, const char *key) {
    char pat[40];
    int m = snprintf(pat, sizeof(pat), "\"%s\"", key);
    if (m <= 0 || m >= (int)sizeof(pat)) return NULL;
    const char *p = strstr(body, pat);
    if (!p) return NULL;
    p += m;
    while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') p++;
    if (*p != ':') return NULL;
    p++;
    while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') p++;
    return p;
}

// Present-and-true / present-and-false / absent -> keep `dflt`.
static bool json_bool(const char *body, const char *key, bool dflt) {
    const char *p = json_val(body, key);
    if (!p) return dflt;
    if (strncmp(p, "true", 4) == 0)  return true;
    if (strncmp(p, "false", 5) == 0) return false;
    return dflt;
}

// Parse an unsigned number value. Returns false (leaving *out) if the key is
// absent or its value isn't a decimal number (e.g. JSON null from an empty UI field).
static bool json_uint(const char *body, const char *key, uint32_t *out) {
    const char *p = json_val(body, key);
    if (!p || *p < '0' || *p > '9') return false;
    *out = (uint32_t)strtoul(p, NULL, 10);
    return true;
}

// Copy a string value (without surrounding quotes) into out. Returns its length,
// or -1 if the key is absent or not a JSON string. Does not handle escapes — the
// config strings (SSID / password / hex key) never contain them.
static int json_str(const char *body, const char *key, char *out, size_t outsz) {
    const char *p = json_val(body, key);
    if (!p || *p != '"') return -1;
    p++;
    size_t n = 0;
    while (*p && *p != '"' && n + 1 < outsz) out[n++] = *p++;
    out[n] = '\0';
    return (int)n;
}

// ------------------------------------------------------------------- handlers
static esp_err_t index_get(httpd_req_t *req) { return serve_file(req, "/littlefs/index.html", "text/html"); }
static esp_err_t css_get(httpd_req_t *req)   { return serve_file(req, "/littlefs/app.css", "text/css"); }
static esp_err_t js_get(httpd_req_t *req)    { return serve_file(req, "/littlefs/app.js", "application/javascript"); }

static esp_err_t api_config_get(httpd_req_t *req) {
    aether_cfg_t *c = config_get();
    aether_caps_t caps = aether_caps();
    char buf[1024];
    snprintf(buf, sizeof(buf),
        "{\"ble_enabled\":%s,\"ieee154_enabled\":%s,\"wifi_enabled\":%s,\"profiles_enabled\":%s,\"swarm_enabled\":%s,"
        "\"thread_enabled\":%s,\"awdl_enabled\":%s,"
        "\"ble_adv_ms\":%u,\"ble_name_prob\":%u,\"ble_mfg_prob\":%u,\"ble_refresh_ms\":%u,"
        "\"ieee154_chan_mask\":%lu,\"ieee154_beacon_ms\":%u,\"ieee154_respond\":%s,"
        // softap_pass is deliberately NOT returned (it would leak the AP key to
        // anyone on the network); the UI sends a new one only to change it.
        "\"wifi_interval_ms\":%u,\"softap_ssid\":\"%s\",\"softap_pass\":\"\","
        "\"jam_detect_enabled\":%s,\"alert_enabled\":%s,\"alert_webhook\":\"%s\","
        "\"sentinel_enabled\":%s,\"airtime_adaptive\":%s,\"posture\":%u,"
        "\"caps\":{\"wifi\":%s,\"wifi5g\":%s,\"ble\":%s,\"ble_extadv\":%s,\"ieee154\":%s,\"chip\":\"%s\"}}",
        c->ble_enabled?"true":"false", c->ieee154_enabled?"true":"false", c->wifi_enabled?"true":"false",
        c->profiles_enabled?"true":"false", c->swarm_enabled?"true":"false",
        c->thread_enabled?"true":"false", c->awdl_enabled?"true":"false",
        c->ble_adv_ms, c->ble_name_prob, c->ble_mfg_prob, c->ble_refresh_ms,
        (unsigned long)c->ieee154_chan_mask, c->ieee154_beacon_ms, c->ieee154_respond?"true":"false",
        c->wifi_interval_ms, c->softap_ssid, c->jam_detect_enabled?"true":"false",
        c->alert_enabled?"true":"false", c->alert_webhook,
        c->sentinel_enabled?"true":"false", c->airtime_adaptive?"true":"false",
        (unsigned)c->posture,
        caps.wifi?"true":"false", caps.wifi_5g?"true":"false", caps.ble?"true":"false",
        caps.ble_ext_adv?"true":"false", caps.ieee154?"true":"false", caps.chip);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, buf);
}

static esp_err_t api_config_post(httpd_req_t *req) {
    char body[1024];
    if (recv_body(req, body, sizeof(body)) < 0) return httpd_resp_send_500(req);

    // Sanity-gate: the booleans below are derived from key presence, so an empty
    // or non-JSON body would silently disable every decoy. Require a known key
    // before mutating anything.
    if (strstr(body, "\"ble_enabled\"") == NULL) {
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, "{\"status\":\"bad request\"}");
    }

    aether_cfg_t *c = config_get();
    // Booleans default to the CURRENT value when the key is absent, so a partial
    // body never silently disables an engine.
    c->ble_enabled        = json_bool(body, "ble_enabled", c->ble_enabled);
    c->ieee154_enabled    = json_bool(body, "ieee154_enabled", c->ieee154_enabled);
    c->wifi_enabled       = json_bool(body, "wifi_enabled", c->wifi_enabled);
    c->profiles_enabled   = json_bool(body, "profiles_enabled", c->profiles_enabled);
    c->swarm_enabled      = json_bool(body, "swarm_enabled", c->swarm_enabled);
    c->ieee154_respond    = json_bool(body, "ieee154_respond", c->ieee154_respond);
    c->thread_enabled     = json_bool(body, "thread_enabled", c->thread_enabled);
    c->awdl_enabled       = json_bool(body, "awdl_enabled", c->awdl_enabled);
    c->jam_detect_enabled = json_bool(body, "jam_detect_enabled", c->jam_detect_enabled);
    c->alert_enabled      = json_bool(body, "alert_enabled", c->alert_enabled);
    c->sentinel_enabled   = json_bool(body, "sentinel_enabled", c->sentinel_enabled);
    c->airtime_adaptive   = json_bool(body, "airtime_adaptive", c->airtime_adaptive);

    uint32_t u;
    if (json_uint(body, "ble_adv_ms", &u))        c->ble_adv_ms        = (uint16_t)u;
    if (json_uint(body, "ble_name_prob", &u))     c->ble_name_prob     = (uint8_t)u;
    if (json_uint(body, "ble_mfg_prob", &u))      c->ble_mfg_prob      = (uint8_t)u;
    if (json_uint(body, "ble_refresh_ms", &u))    c->ble_refresh_ms    = (uint16_t)u;
    if (json_uint(body, "ieee154_chan_mask", &u)) c->ieee154_chan_mask = u;
    if (json_uint(body, "ieee154_beacon_ms", &u)) c->ieee154_beacon_ms = (uint16_t)u;
    if (json_uint(body, "wifi_interval_ms", &u))  c->wifi_interval_ms  = (uint16_t)u;
    if (json_uint(body, "posture", &u))           c->posture           = (uint8_t)u;

    char sbuf[65];
    // Ignore an empty SSID so a blank field can't knock out the AP name.
    int sn = json_str(body, "softap_ssid", sbuf, sizeof(c->softap_ssid));
    if (sn > 0) memcpy(c->softap_ssid, sbuf, (size_t)sn + 1);
    // Only change the password when a non-empty value is supplied, so the
    // redacted (blank) field from the UI leaves the current key intact.
    sn = json_str(body, "softap_pass", sbuf, sizeof(c->softap_pass));
    if (sn > 0) memcpy(c->softap_pass, sbuf, (size_t)sn + 1);
    // Fleet key: accept only a full 32-hex-char (16-byte) value; a blank field
    // (the redacted default from the UI) leaves the current key intact.
    sn = json_str(body, "swarm_key", sbuf, sizeof(sbuf));
    if (sn == 2 * AETHER_SWARM_KEY_LEN) {
        uint8_t key[AETHER_SWARM_KEY_LEN];
        bool okhex = true;
        for (int i = 0; i < AETHER_SWARM_KEY_LEN && okhex; i++) {
            int hi = hexval(sbuf[i * 2]), lo = hexval(sbuf[i * 2 + 1]);
            if (hi < 0 || lo < 0) okhex = false;
            else key[i] = (uint8_t)((hi << 4) | lo);
        }
        if (okhex) memcpy(c->swarm_key, key, sizeof(c->swarm_key));
    }

    // Webhook URL: a separate buffer (URLs exceed sbuf's 65 bytes). An empty value
    // is honored so the field can be cleared to disable alerting.
    char wbuf[128];
    int wn = json_str(body, "alert_webhook", wbuf, sizeof(c->alert_webhook));
    if (wn >= 0) memcpy(c->alert_webhook, wbuf, (size_t)wn + 1);

    config_sanitize(c);   // clamp everything to safe ranges before persisting

    esp_err_t err = config_save();
    ESP_LOGW(TAG, "config saved via API (%s)", esp_err_to_name(err));

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
}

static esp_err_t api_status_get(httpd_req_t *req) {
    char buf[512];
    uint32_t uptime = esp_log_timestamp() / 1000;
    uint32_t heap = esp_get_free_heap_size();
    jam_status_t js;
    jam_detect_get_status(&js);
    sentinel_status_t ss;
    sentinel_get_status(&ss);
    bool drone_act = world_sensor_drone_active();
    airtime_budget_t ab = airtime_compute_posture((aether_posture_t)config_get()->posture,
                                                  config_get()->airtime_adaptive,
                                                  js.jammed, detector_alert() != 0,
                                                  ss.lte_anomaly, drone_act);
    snprintf(buf, sizeof(buf),
        "{\"uptime\":%lu,\"free_heap\":%lu,"
        "\"ble_rate\":%lu,\"ieee154_rate\":%lu,\"wifi_rate\":%lu,"
        "\"thread_rate\":%lu,\"awdl_rate\":%lu,"
        "\"threats\":%lu,\"swarm_default_key\":%u,"
        "\"jam_active\":%u,\"jam_band\":%u,\"jam_peak\":%d,\"jam_rate\":%u,\"jam_dur\":%u,"
        "\"sentinel_connected\":%u,\"lte_anomaly\":%u,\"airtime_mode\":\"%s\","
        "\"posture\":%u,\"drones\":%u}",
        (unsigned long)uptime, (unsigned long)heap,
        (unsigned long)decoys_ble_rate(),
        (unsigned long)decoys_154_rate(),
        (unsigned long)decoys_wifi_rate(),
        (unsigned long)decoys_154_thread_rate(),
        (unsigned long)decoys_wifi_awdl_rate(),
        (unsigned long)detector_threat_count(),
        (unsigned)(config_get()->swarm_enabled && swarm_using_default_key()),
        (unsigned)js.jammed, (unsigned)js.band, (int)js.peak_energy,
        (unsigned)js.peak_rate, (unsigned)js.duration_s,
        (unsigned)ss.connected, (unsigned)ss.lte_anomaly, airtime_mode_name(ab.mode),
        (unsigned)config_get()->posture, (unsigned)drone_act);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, buf);
}

static esp_err_t api_reboot_post(httpd_req_t *req) {
    httpd_resp_sendstr(req, "{\"status\":\"rebooting\"}");
    ESP_LOGW(TAG, "reboot to normal requested via API");
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
    return ESP_OK;
}

// Bytes of image we must buffer before we can read the app descriptor:
// image header + first segment header + app description.
#define OTA_HEADER_NEED (sizeof(esp_image_header_t) + \
                         sizeof(esp_image_segment_header_t) + \
                         sizeof(esp_app_desc_t))

// Streams a raw firmware image (POST body) into the inactive OTA slot, then sets
// it bootable and reboots. Hardened: rejects empty/oversized uploads, validates
// the image + app-descriptor magic before committing, requires the full
// declared length to arrive, and lets esp_ota_end() verify the image checksum.
static esp_err_t api_ota_post(httpd_req_t *req)
{
    // Refuse OTA while the SoftAP is open (password < 8 chars => WIFI_AUTH_OPEN in
    // wifi_softap_start). On an open AP anyone in range could reflash the device,
    // so require a WPA2 key first. Config writes stay allowed — that's how the
    // user sets a password to close the AP.
    const aether_cfg_t *cfg = config_get();
    if (strnlen(cfg->softap_pass, sizeof(cfg->softap_pass)) < 8) {
        ESP_LOGW(TAG, "OTA rejected: SoftAP is open (set a WPA2 password first)");
        httpd_resp_send_err(req, HTTPD_403_FORBIDDEN,
            "OTA is disabled on an open access point. Set a SoftAP password "
            "(>= 8 chars) in the config, then retry.");
        return ESP_FAIL;
    }

    status_led_set(LED_STATE_OTA);

    int total = req->content_len;
    if (total <= 0) {
        status_led_set(LED_STATE_ERROR);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "empty upload");
        return ESP_FAIL;
    }

    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (!part) {
        status_led_set(LED_STATE_ERROR);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no OTA partition");
        return ESP_FAIL;
    }
    if ((uint32_t)total > part->size) {
        status_led_set(LED_STATE_ERROR);
        ESP_LOGE(TAG, "OTA image %d > partition %s (%lu)", total, part->label, (unsigned long)part->size);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "image too large for partition");
        return ESP_FAIL;
    }
    ESP_LOGW(TAG, "OTA -> %s (%d bytes incoming)", part->label, total);

    esp_ota_handle_t h;
    if (esp_ota_begin(part, total, &h) != ESP_OK) {
        status_led_set(LED_STATE_ERROR);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "ota_begin failed");
        return ESP_FAIL;
    }

    char    buf[1024];
    char    head[OTA_HEADER_NEED];
    int     head_len = 0;
    int     received = 0;
    int     next_pct = 10;
    int     timeouts = 0;
    bool    ok = true;
    bool    header_ok = false;

    while (received < total) {
        int want = (total - received) < (int)sizeof(buf) ? (total - received) : (int)sizeof(buf);
        int r = httpd_req_recv(req, buf, want);
        if (r <= 0) {
            // Bail on a stalled upload instead of blocking the httpd worker forever
            // (consecutive-timeout cap; any received byte resets it below).
            if (r == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts <= RECV_MAX_TIMEOUTS) continue;
            ESP_LOGE(TAG, "OTA recv error %d at %d/%d", r, received, total);
            ok = false;
            break;
        }
        timeouts = 0;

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
        httpd_resp_sendstr(req, "OK — rebooting into new firmware");
        ESP_LOGW(TAG, "OTA complete (%d bytes), rebooting", received);
        vTaskDelay(pdMS_TO_TICKS(800));
        esp_restart();
    } else {
        esp_ota_abort(h);
        status_led_set(LED_STATE_ERROR);
        ESP_LOGE(TAG, "OTA aborted (received %d/%d, ok=%d, header_ok=%d)",
                 received, total, ok, header_ok);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OTA failed");
    }
    return ESP_OK;
}

static const char *trk_name(uint8_t k) {
    switch (k) {
        case DC_TRK_APPLE_FINDMY: return "Apple Find My";
        case DC_TRK_SAMSUNG:      return "Samsung tag";
        case DC_TRK_TILE:         return "Tile";
        default:                  return "device";
    }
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
            trk_name(t[i].tracker_kind), t[i].rssi, t[i].minutes, t[i].scenes);
    }
    if (o > (int)sizeof(buf) - 3) o = (int)sizeof(buf) - 3;
    o += snprintf(buf + o, sizeof(buf) - o, "]}");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, buf);
}

static esp_err_t api_allow_post(httpd_req_t *req) {
    char body[128];
    if (recv_body(req, body, sizeof(body)) < 0) return httpd_resp_send_500(req);
    char *p = strstr(body, "\"id\":\"");
    if (!p) { httpd_resp_set_status(req, "400 Bad Request");
              return httpd_resp_sendstr(req, "{\"status\":\"bad id\"}"); }
    p += 6;
    // Ensure 12 hex chars are actually present before parsing so the loop below
    // (which reads p[0]..p[11]) cannot run past the NUL terminator of a short body.
    if (strnlen(p, 12) < 12) { httpd_resp_set_status(req, "400 Bad Request");
                               return httpd_resp_sendstr(req, "{\"status\":\"bad id\"}"); }
    uint8_t id[6];
    for (int i = 0; i < 6; i++) {
        int hi = hexval(p[i*2]), lo = hexval(p[i*2+1]);
        if (hi < 0 || lo < 0) { httpd_resp_set_status(req, "400 Bad Request");
                                return httpd_resp_sendstr(req, "{\"status\":\"bad id\"}"); }
        id[i] = (uint8_t)((hi << 4) | lo);
    }
    bool on = (strstr(body, "\"on\":false") == NULL); // default add
    detector_allow(id, on);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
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

    char buf[3072];
    int o = snprintf(buf, sizeof(buf), "{\"devices\":[");
    for (int i = 0; i < nd; i++) {
        if (o > (int)sizeof(buf) - 160) break;
        o += snprintf(buf + o, sizeof(buf) - o,
            "%s{\"id\":\"%02x%02x%02x%02x%02x%02x\",\"radio\":\"%s\",\"kind\":\"%s\","
            "\"rssi\":%d,\"dist_dm\":%d,\"minutes\":%u,\"scenes\":%u,\"cat\":\"%s\"}",
            i ? "," : "",
            dev[i].id[0], dev[i].id[1], dev[i].id[2], dev[i].id[3], dev[i].id[4], dev[i].id[5],
            dev[i].radio == DC_RADIO_BLE ? "ble" : "wifi",
            trk_name(dev[i].tracker_kind), dev[i].rssi,
            locate_distance_dm(dev[i].rssi, -50), dev[i].minutes, dev[i].scenes,
            dev[i].category == DC_CAT_THREAT ? "threat" :
            dev[i].category == DC_CAT_PEER   ? "peer" : "trusted");
    }
    o += snprintf(buf + o, sizeof(buf) - o, "],\"trusted\":[");
    for (int i = 0; i < nt; i++) {
        if (o > (int)sizeof(buf) - 24) break;
        o += snprintf(buf + o, sizeof(buf) - o, "%s\"%02x%02x%02x%02x%02x%02x\"",
            i ? "," : "",
            trust[i][0], trust[i][1], trust[i][2], trust[i][3], trust[i][4], trust[i][5]);
    }
    // Kind-level tracker alerts: an unexplained number of one tracker kind has
    // stayed close across scene changes (rotation-proof).
    dc_kind_alert_t ka[DC_TRK_COUNT];
    int nk = detector_kind_alerts(ka, DC_TRK_COUNT);
    o += snprintf(buf + o, sizeof(buf) - o, "],\"kinds\":[");
    for (int i = 0; i < nk; i++) {
        if (o > (int)sizeof(buf) - 96) break;
        o += snprintf(buf + o, sizeof(buf) - o,
            "%s{\"kind\":\"%s\",\"present\":%u,\"baseline\":%u,\"scenes\":%u}",
            i ? "," : "", trk_name(ka[i].kind), ka[i].present, ka[i].baseline, ka[i].scenes);
    }
    if (o > (int)sizeof(buf) - 4) o = (int)sizeof(buf) - 4;
    o += snprintf(buf + o, sizeof(buf) - o, "]}");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, buf);
}

static esp_err_t api_threatlog_get(httpd_req_t *req) {
    threat_log_t log[24];
    int n = detector_threatlog(log, 24);
    char buf[2560];
    int o = snprintf(buf, sizeof(buf), "{\"log\":[");
    for (int i = 0; i < n; i++) {
        if (o > (int)sizeof(buf) - 160) break;
        o += snprintf(buf + o, sizeof(buf) - o,
            "%s{\"boot\":%u,\"uptime_min\":%u,\"kind\":\"%s\","
            "\"id\":\"%02x%02x%02x%02x%02x%02x\",\"rssi\":%d,\"minutes\":%u,\"scenes\":%u}",
            i ? "," : "", log[i].boot, log[i].uptime_min, trk_name(log[i].kind),
            log[i].id[0], log[i].id[1], log[i].id[2], log[i].id[3], log[i].id[4], log[i].id[5],
            log[i].rssi, log[i].minutes, log[i].scenes);
    }
    o += snprintf(buf + o, sizeof(buf) - o, "]}");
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

static const char *evt_kind_name(uint8_t k) {
    switch (k) {
        case EVLOG_JAM:        return "jam";
        case EVLOG_FOLLOWER:   return "follower";
        case EVLOG_KIND_ALERT: return "kind_alert";
        case EVLOG_BOOT:       return "boot";
        case EVLOG_CELL_ANOMALY: return "cell_anomaly";
        case EVLOG_DRONE:        return "drone";
        case EVLOG_ROGUE_AP:     return "rogue_ap";
        default:                 return "none";
    }
}

// Unified forensic timeline: jam episodes, confirmed followers, kind-level tracker
// alerts and boots, newest-first. (The jam-only /api/jamlog and follower-only
// /api/threatlog remain as per-feature detail views.)
static esp_err_t api_events_get(httpd_req_t *req) {
    evlog_entry_t log[EVLOG_CAP];
    int n = events_read(log, EVLOG_CAP);
    char buf[4096];
    int o = snprintf(buf, sizeof(buf), "{\"log\":[");
    for (int i = 0; i < n; i++) {
        if (o > (int)sizeof(buf) - 220) break;
        const evlog_entry_t *e = &log[i];
        o += snprintf(buf + o, sizeof(buf) - o,
            "%s{\"kind\":\"%s\",\"boot\":%u,\"uptime_min\":%u",
            i ? "," : "", evt_kind_name(e->kind), e->boot, e->uptime_min);
        switch (e->kind) {
            case EVLOG_JAM:
                o += snprintf(buf + o, sizeof(buf) - o,
                    ",\"band\":%u,\"peak\":%d,\"rate\":%u,\"dur\":%u",
                    (unsigned)e->d.jam.band, (int)e->d.jam.peak_energy,
                    (unsigned)e->d.jam.peak_rate, (unsigned)e->d.jam.duration_s);
                break;
            case EVLOG_FOLLOWER:
                o += snprintf(buf + o, sizeof(buf) - o,
                    ",\"radio\":%u,\"tracker\":\"%s\",\"rssi\":%d,\"minutes\":%u",
                    (unsigned)e->d.follower.radio, trk_name(e->d.follower.tracker_kind),
                    (int)e->d.follower.rssi, (unsigned)e->d.follower.minutes);
                break;
            case EVLOG_KIND_ALERT:
                o += snprintf(buf + o, sizeof(buf) - o,
                    ",\"tracker\":\"%s\",\"present\":%u,\"baseline\":%u",
                    trk_name(e->d.kind_alert.tracker_kind),
                    (unsigned)e->d.kind_alert.present, (unsigned)e->d.kind_alert.baseline);
                break;
            case EVLOG_CELL_ANOMALY:
                o += snprintf(buf + o, sizeof(buf) - o,
                    ",\"band\":%u,\"flags\":%u,\"pci\":%u,\"sig_x10\":%d",
                    (unsigned)e->d.cell.band, (unsigned)e->d.cell.flags,
                    (unsigned)e->d.cell.pci, (int)e->d.cell.sig_x10);
                break;
            case EVLOG_DRONE:
                o += snprintf(buf + o, sizeof(buf) - o,
                    ",\"src\":\"%s\",\"rssi\":%d,\"freq\":%u",
                    drone_src_name(e->d.drone.src), (int)e->d.drone.rssi,
                    (unsigned)e->d.drone.freq_mhz);
                break;
            case EVLOG_ROGUE_AP:
                o += snprintf(buf + o, sizeof(buf) - o,
                    ",\"ch\":%u,\"rssi\":%d,\"ssid\":\"%s\"",
                    (unsigned)e->d.rogue_ap.channel, (int)e->d.rogue_ap.rssi,
                    e->d.rogue_ap.ssid);
                break;
            default: break;
        }
        o += snprintf(buf + o, sizeof(buf) - o, "}");
    }
    o += snprintf(buf + o, sizeof(buf) - o, "]}");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, buf);
}

static esp_err_t api_sentinel_get(httpd_req_t *req) {
    sentinel_status_t ss;
    sentinel_get_status(&ss);
    sentinel_spec_t sp;
    bool has_spec = sentinel_get_spec(&sp);
    lte_cell_rec_t cells[12];
    int nc = sentinel_get_cells(cells, 12);

    char buf[2048];
    int o = snprintf(buf, sizeof(buf),
        "{\"connected\":%s,\"lte_ready\":%s,\"lte_anomaly\":%s,"
        "\"mode\":%u,\"xtal_ppb\":%ld,\"temp_c\":%d,\"uptime_s\":%lu,"
        "\"rx_frames\":%lu,\"crc_errors\":%lu,\"spec\":",
        ss.connected?"true":"false", ss.lte_ready?"true":"false", ss.lte_anomaly?"true":"false",
        (unsigned)ss.mode, (long)ss.xtal_ppb, (int)ss.temp_c, (unsigned long)ss.uptime_s,
        (unsigned long)ss.rx_frames, (unsigned long)ss.crc_errors);
    if (has_spec) {
        o += snprintf(buf + o, sizeof(buf) - o,
            "{\"center_mhz\":%u,\"bw_mhz\":%u,\"peak_dbm\":%d,\"floor_dbm\":%d,\"bins\":[",
            (unsigned)sp.center_mhz, (unsigned)sp.bw_mhz, (int)sp.peak_dbm, (int)sp.floor_dbm);
        for (int i = 0; i < sp.nbins && o < (int)sizeof(buf) - 128; i++) {
            o += snprintf(buf + o, sizeof(buf) - o, "%s%d", i ? "," : "", (int)sp.bins[i]);
        }
        o += snprintf(buf + o, sizeof(buf) - o, "]}");
    } else {
        o += snprintf(buf + o, sizeof(buf) - o, "null");
    }
    o += snprintf(buf + o, sizeof(buf) - o, ",\"cells\":[");
    for (int i = 0; i < nc && o < (int)sizeof(buf) - 140; i++) {
        o += snprintf(buf + o, sizeof(buf) - o,
            "%s{\"band\":%u,\"mhz\":%.1f,\"pci\":%u,\"plmn\":%lu,\"tac\":%u,\"sig\":%.1f,\"snr\":%.1f,\"anom\":%u}",
            i ? "," : "", (unsigned)cells[i].band, cells[i].mhz_x10 / 10.0,
            (unsigned)cells[i].pci, (unsigned long)cells[i].plmn, (unsigned)cells[i].tac,
            cells[i].sig_x10 / 10.0, cells[i].snr_x10 / 10.0, (unsigned)cells[i].anom_flags);
    }
    if (o > (int)sizeof(buf) - 3) o = (int)sizeof(buf) - 3;
    o += snprintf(buf + o, sizeof(buf) - o, "]}");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, buf);
}

static esp_err_t api_sentinel_cmd_post(httpd_req_t *req) {
    char body[128];
    if (recv_body(req, body, sizeof(body)) < 0) return httpd_resp_send_500(req);
    char cmd[24] = {0};
    if (json_str(body, "cmd", cmd, sizeof(cmd)) <= 0) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"status\":\"bad cmd\"}");
    }
    bool allowed = (strcmp(cmd, "SCAN_LTE") == 0) ||
                   (strcmp(cmd, "SCAN_SPEC") == 0) ||
                   (strcmp(cmd, "SAFE") == 0);
    if (!allowed) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"status\":\"unsupported cmd\"}");
    }
    if (strcmp(cmd, "SAFE") == 0) sentinel_begin_safe();
    else sentinel_send_cmd(cmd, NULL);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"status\":\"sent\"}");
}

static esp_err_t api_world_get(httpd_req_t *req) {
    tech_summary_t sum;
    world_sensor_get_summary(&sum);
    drone_rec_t drones[10];
    int nd = world_sensor_get_drones(drones, 10);

    char buf[2048];
    int o = snprintf(buf, sizeof(buf),
        "{\"summary\":{\"cameras\":%u,\"smarthome\":%u,\"personal\":%u,\"trackers\":%u,"
        "\"drones\":%u,\"infra\":%u,\"aps\":%u,\"evil_twins\":%u,"
        "\"last_evil_ssid\":\"%s\",\"ieee154_pans\":%u},\"drones\":[",
        (unsigned)sum.counts[TECH_CAT_CAMERA], (unsigned)sum.counts[TECH_CAT_SMARTHOME],
        (unsigned)sum.counts[TECH_CAT_PERSONAL], (unsigned)sum.counts[TECH_CAT_TRACKER],
        (unsigned)sum.counts[TECH_CAT_DRONE], (unsigned)sum.counts[TECH_CAT_INFRA],
        (unsigned)sum.ap_count, (unsigned)sum.evil_twin_count,
        sum.last_evil_ssid, (unsigned)sum.ieee154_pans);
    for (int i = 0; i < nd && o < (int)sizeof(buf) - 180; i++) {
        o += snprintf(buf + o, sizeof(buf) - o,
            "%s{\"src\":\"%s\",\"label\":\"%s\",\"rssi\":%d,\"freq\":%u,"
            "\"has_loc\":%s,\"lat\":%.5f,\"lon\":%.5f,\"alt\":%d}",
            i ? "," : "", drone_src_name(drones[i].src),
            drones[i].label[0] ? drones[i].label : "unknown",
            (int)drones[i].rssi, (unsigned)drones[i].freq_mhz,
            drones[i].has_loc ? "true" : "false",
            drones[i].lat_e7 / 1e7, drones[i].lon_e7 / 1e7, (int)drones[i].alt_m);
    }
    if (o > (int)sizeof(buf) - 3) o = (int)sizeof(buf) - 3;
    o += snprintf(buf + o, sizeof(buf) - o, "]}");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, buf);
}

static esp_err_t api_posture_post(httpd_req_t *req) {
    char body[64];
    if (recv_body(req, body, sizeof(body)) < 0) return httpd_resp_send_500(req);
    uint32_t p = 0;
    if (!json_uint(body, "posture", &p) || p > 3) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"status\":\"bad posture\"}");
    }
    aether_cfg_t *c = config_get();
    c->posture = (uint8_t)p;
    config_sanitize(c);
    config_save();
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
}

static httpd_handle_t srv = NULL;

static void http_start(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.lru_purge_enable = true;
    cfg.stack_size = 8192;
    cfg.max_uri_handlers = 22; // default is 8; we register 19 and want headroom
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
        { .uri = "/api/ota",    .method = HTTP_POST, .handler = api_ota_post },
        { .uri = "/api/threats", .method = HTTP_GET,  .handler = api_threats_get },
        { .uri = "/api/allow",   .method = HTTP_POST, .handler = api_allow_post },
        { .uri = "/api/safe",    .method = HTTP_POST, .handler = api_safe_post },
        { .uri = "/api/radar",   .method = HTTP_GET,  .handler = api_radar_get },
        { .uri = "/api/threatlog", .method = HTTP_GET, .handler = api_threatlog_get },
        { .uri = "/api/jamlog",       .method = HTTP_GET,  .handler = api_jamlog_get },
        { .uri = "/api/events",       .method = HTTP_GET,  .handler = api_events_get },
        { .uri = "/api/sentinel",     .method = HTTP_GET,  .handler = api_sentinel_get },
        { .uri = "/api/sentinel/cmd", .method = HTTP_POST, .handler = api_sentinel_cmd_post },
        { .uri = "/api/world",        .method = HTTP_GET,  .handler = api_world_get },
        { .uri = "/api/posture",      .method = HTTP_POST, .handler = api_posture_post },
    };
    for (size_t i = 0; i < sizeof(routes) / sizeof(routes[0]); i++) {
        httpd_register_uri_handler(srv, &routes[i]);
    }
    ESP_LOGW(TAG, "http server up with %d routes", (int)(sizeof(routes) / sizeof(routes[0])));
}

static void littlefs_mount_once(void)
{
    static bool mounted = false;
    if (mounted) return;

    esp_vfs_littlefs_conf_t conf = {
        .base_path = "/littlefs",
        .partition_label = "ui",
        .format_if_mount_failed = false,
        .dont_mount = false,
    };
    esp_err_t err = esp_vfs_littlefs_register(&conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LittleFS mount failed: %s", esp_err_to_name(err));
        return;
    }
    mounted = true;
}

// The ONE guarded way to change Wi-Fi mode while the radios are live. It
// quiesces the decoy TX + promiscuous sniffer, waits for in-flight ops to drain,
// switches mode, then resumes. A bare esp_wifi_set_mode() concurrent with active
// TX/RX can hard-hang the Wi-Fi driver — so once the engines are running, mode
// changes MUST go through here, never esp_wifi_set_mode() directly.
static esp_err_t wifi_set_mode_safe(wifi_mode_t mode)
{
    decoys_wifi_set_paused(true);
    esp_wifi_set_promiscuous(false);
    vTaskDelay(pdMS_TO_TICKS(60));            // let in-flight TX/RX drain
    esp_err_t err = esp_wifi_set_mode(mode);
    esp_wifi_set_promiscuous(true);           // restore the always-on sniffer
    decoys_wifi_set_paused(false);
    return err;
}

void webui_start(void)
{
    if (srv != NULL) return;
    ESP_LOGW(TAG, "Starting Web UI...");

    littlefs_mount_once();

    ESP_ERROR_CHECK(wifi_set_mode_safe(WIFI_MODE_APSTA));
    wifi_softap_start();
    http_start();
}

void webui_stop(void)
{
    if (srv == NULL) return;
    ESP_LOGW(TAG, "Stopping Web UI...");

    httpd_stop(srv);
    srv = NULL;
    ESP_ERROR_CHECK(wifi_set_mode_safe(WIFI_MODE_STA));
}
