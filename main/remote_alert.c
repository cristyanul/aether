// Remote alerting glue: the pure alert_core (rate limit, format, queue, session) plus the task that posts
// with esp_http_client over wifi_uplink. The webhook may carry a secret topic: it is in no log or status.
#include "remote_alert.h"
#include "alert_core.h"
#include "ble_companion.h"
#include "config.h"
#include "detect_core.h"   // dc_tracker_t / dc_radio_t
#include "wifi_uplink.h"
#include "world_sensor.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_timer.h"
#include "esp_log.h"
#include <string.h>
#include <strings.h>

static const char *TAG = "aether-alert";
#define ALERT_COOLDOWN_MS 60000u
// What one HTTPS request needs: in one piece, and in all. The emulated peak was 33 KB, plus 10 KB of
// margin. Not measured on hardware.
#define TLS_MIN_BLOCK     (20 * 1024)
#define TLS_MIN_FREE      (43 * 1024)

static StaticSemaphore_t  s_lock_mem;
static SemaphoreHandle_t  s_lock;    // the cooldowns, the queue, the task handle
static alert_state_t      s_alert;
static alert_queue_t      s_queue;
static TaskHandle_t       s_task;
static alert_outcome_t    s_last;
static volatile bool      s_listening;
static aether_cfg_t       s_cfg;     // the delivery task's copy

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }
static void lock(void)   { xSemaphoreTake(s_lock, portMAX_DELAY); }
static void unlock(void) { xSemaphoreGive(s_lock); }

// Read in place: alerts are raised on small stacks.
bool remote_alert_ready(void)
{
    const aether_cfg_t *c = config_get();
    return c->alert_enabled && c->alert_webhook[0] && c->sta_ssid[0] && c->sta_pass[0];
}

// A paired phone is a path of its own, beside the webhook.
static bool any_path(void) { return remote_alert_ready() || ble_companion_wanted(); }

// How long ago the network was heard. While the web UI has the radio nothing is heard: as it was then.
static uint32_t network_age_ms(void)
{
    uint8_t bssid[6], channel;
    uint32_t heard;
    if (!world_sensor_alert_net(bssid, &channel, &heard, NULL)) return ALERT_NEVER;
    return alert_beacon_age(wifi_uplink_held() ? wifi_uplink_held_at_ms() : now_ms(), heard);
}

// ---------------------------------------------------------------- the session

// Asked once the address has arrived: the station's own buffers are taken by then.
static bool room_to_post(void)
{
    if (strncasecmp(s_cfg.alert_webhook, "https:", 6) != 0) return true;
    size_t block = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT), all = heap_caps_get_free_size(MALLOC_CAP_8BIT);
    if (block >= TLS_MIN_BLOCK && all >= TLS_MIN_FREE) return true;
    ESP_LOGW(TAG, "not enough memory for HTTPS (%u free, largest block %u): alerts wait", (unsigned)all,
             (unsigned)block);
    return false;
}

static alert_link_result_t link_open(uint32_t timeout_ms)
{
    if (!wifi_uplink_open(timeout_ms)) {
        return wifi_uplink_tried() && !wifi_uplink_aborted() ? ALERT_LINK_FAILED : ALERT_LINK_NOT_STARTED;
    }
    if (room_to_post()) return ALERT_LINK_UP;
    wifi_uplink_close();
    return ALERT_LINK_NO_ROOM;
}

static int link_post(const char *msg)
{
    esp_http_client_config_t hcfg = {
        .url                   = s_cfg.alert_webhook,
        .method                = HTTP_METHOD_POST,
        .timeout_ms            = ALERT_POST_MS,
        .crt_bundle_attach     = esp_crt_bundle_attach,
        .disable_auto_redirect = true,       // only the configured server gets the message
        .user_agent            = "client",   // the default names the chip maker
    };
    esp_http_client_handle_t cl = esp_http_client_init(&hcfg);
    if (!cl) return -1;
    esp_http_client_set_header(cl, "Content-Type", "text/plain");
    esp_http_client_set_post_field(cl, msg, (int)strlen(msg));
    wifi_uplink_limit(ALERT_POST_MS);   // timeout_ms is per socket call, this is for all of them
    esp_err_t err = esp_http_client_perform(cl);
    wifi_uplink_limit(0);
    int status = err == ESP_OK ? esp_http_client_get_status_code(cl) : -1;
    esp_http_client_cleanup(cl);
    if (status < 200 || status >= 300) {
        ESP_LOGW(TAG, "alert POST failed: %s, status %d", esp_err_to_name(err), status);
    }
    return status;
}

static const alert_link_t LINK = {
    .open = link_open, .post = link_post, .ok = wifi_uplink_ok, .aborted = wifi_uplink_aborted,
    .close = wifi_uplink_close, .now_ms = now_ms, .lock = lock, .unlock = unlock,
};

static void delivery_task(void *arg)
{
    (void)arg;
    bool had_session = false;
    uint32_t session_ms = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        bool ready = remote_alert_ready(), held = wifi_uplink_held();
        uint32_t age = network_age_ms();
        uint32_t since = had_session ? now_ms() - session_ms : ALERT_NEVER;
        lock();
        if (!ready) memset(&s_queue, 0, sizeof(s_queue));   // switched off: what waited is not sent later
        // The user is at the device and may be changing the password: try again as soon as the page closes.
        if (held) s_queue.join_at_ms = now_ms();
        // Another name or password than the last join used: its failures say nothing about this one.
        if (s_queue.join_fails && (strcmp(config_get()->sta_ssid, s_cfg.sta_ssid) ||
                                   strcmp(config_get()->sta_pass, s_cfg.sta_pass))) {
            s_queue.join_fails = 0;
            had_session = false;   // no minute between sessions either: the next try comes at once
        }
        s_listening = s_queue.n && !held && age > ALERT_BEACON_AGE_MS && !alert_join_waiting(&s_queue, now_ms());
        bool due = alert_session_due(&s_queue, now_ms(), held, age, since);
        unlock();
        if (!due) continue;

        had_session = true;
        session_ms = now_ms();
        config_snapshot(&s_cfg);
        uint8_t failed = s_queue.join_fails;   // only this task changes it
        alert_session_run(&s_queue, &LINK, &s_last);
        // Once in a series of failed joins, when the page starts to say so: the page need not be open.
        if (failed < ALERT_JOIN_FAILS_SHOWN && s_queue.join_fails >= ALERT_JOIN_FAILS_SHOWN &&
            ble_companion_wanted()) {
            ble_companion_notify("Aether could not join your Wi-Fi");
        }
    }
}

// ---------------------------------------------------------------- raising

void remote_alert_init(void)
{
    s_lock = xSemaphoreCreateMutexStatic(&s_lock_mem);
    alert_init(&s_alert);
    // These two can print the URL or its host.
    esp_log_level_set("HTTP_CLIENT", ESP_LOG_NONE);
    esp_log_level_set("esp-tls", ESP_LOG_NONE);
}

// Hands `msg` to the companion at once and queues it for the webhook, unless its kind is cooling down.
// ALERT_KIND_COUNT (the test) has no cooldown, but waits only once, so that pressing the button again cannot
// push real alerts out.
static void raise_alert(uint8_t kind, const char *msg)
{
    uint32_t now = now_ms();
    bool web = remote_alert_ready();
    lock();
    bool send = kind == ALERT_KIND_COUNT || alert_should_send(&s_alert, kind, now, ALERT_COOLDOWN_MS);
    if (kind == ALERT_KIND_COUNT) {
        for (int i = 0; i < s_queue.n; i++) if (s_queue.q[i].kind == kind) web = false;
    }
    if (send && web) {
        if (!alert_queue_push(&s_queue, kind, msg, now)) ESP_LOGW(TAG, "queue full: an older alert dropped");
        if (!s_task && xTaskCreate(delivery_task, "aether_alert", 8192, NULL, 3, &s_task) != pdPASS) {
            s_task = NULL;
            ESP_LOGE(TAG, "no memory for the delivery task");
        }
    }
    unlock();
    if (send && ble_companion_wanted()) ble_companion_notify(msg);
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

void remote_alert_follower(uint8_t radio, uint8_t tracker_kind, int8_t rssi, uint16_t minutes)
{
    if (!any_path()) return;
    char msg[160];
    alert_format_follower(msg, sizeof(msg), trk_name(tracker_kind),
                          radio == DC_RADIO_WIFI, rssi, minutes);
    raise_alert(ALERT_FOLLOWER, msg);
}

void remote_alert_jam(uint8_t band, int8_t peak_energy, uint16_t rate, uint16_t dur_s)
{
    if (!any_path()) return;
    char msg[160];
    alert_format_jam(msg, sizeof(msg), band, peak_energy, rate, dur_s);
    raise_alert(dur_s ? ALERT_JAM_END : ALERT_JAM, msg);
}

void remote_alert_cell(uint8_t band, uint16_t pci, uint8_t flags, int16_t sig_dbm)
{
    if (!any_path()) return;
    char msg[160];
    alert_format_cell(msg, sizeof(msg), band, pci, flags, sig_dbm);
    raise_alert(ALERT_CELL, msg);
}

void remote_alert_drone(const char *src, const char *label, uint16_t freq_mhz, int8_t rssi)
{
    if (!any_path()) return;
    char msg[160];
    alert_format_drone(msg, sizeof(msg), src, label, freq_mhz, rssi);
    raise_alert(ALERT_DRONE, msg);
}

void remote_alert_rogue_ap(const char *ssid, uint8_t channel, int8_t rssi)
{
    if (!any_path()) return;
    char msg[160];
    alert_format_rogue_ap(msg, sizeof(msg), ssid, channel, rssi);
    raise_alert(ALERT_ROGUE_AP, msg);
}

void remote_alert_test(void)
{
    if (any_path()) raise_alert(ALERT_KIND_COUNT, "aether: test alert");
}

const char *remote_alert_state(void)
{
    bool near = network_age_ms() <= ALERT_BEACON_AGE_MS;
    lock();
    int n = s_queue.n;
    bool no_join = s_queue.join_fails >= ALERT_JOIN_FAILS_SHOWN, no_room = s_queue.room_fails;
    alert_outcome_t last = s_last;
    unlock();
    if (n && no_join) return "no_join";
    if (n && no_room) return "no_memory";
    if (n) return near ? "queued" : "waiting";
    return last == ALERT_SENT ? "sent" : last == ALERT_FAILED ? "failed" : "idle";
}

bool remote_alert_listening(void) { return s_listening; }
