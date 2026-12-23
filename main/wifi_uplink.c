#include "wifi_uplink.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "mbedtls/md.h"
#include "nvs.h"

#include "alert_core.h"   // ALERT_BEACON_AGE_MS
#include "config.h"
#include "decoys_wifi.h"
#include "detector.h"
#include "jam_detect.h"
#include "swarm.h"
#include "world_sensor.h"

static const char *TAG = "aether-uplink";

#define GOT_IP  BIT0
#define LOST    BIT1
#define ABORT   BIT2

// Long enough for a decoy burst or swarm dwell under way to end. Also the longest the web UI waits here,
// apart from Wi-Fi itself restarting.
#define SETTLE_MS 200

// Without a one-channel country the join may call the name out on other channels too: then the beacon has to
// be this fresh, so that the network very likely answers on the first one.
#define FRESH_BEACON_MS 10000u

static SemaphoreHandle_t  s_radio;     // whoever holds it may change the radio mode
static EventGroupHandle_t s_ev;
static esp_timer_handle_t s_limit;
static volatile bool      s_up, s_held, s_aborted, s_tried;
static uint32_t           s_held_at;

// The state before a session.
static uint8_t        s_mac[6], s_channel;
static wifi_country_t s_country;
static bool           s_promiscuous;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg; (void)id; (void)data;
    xEventGroupSetBits(s_ev, base == IP_EVENT ? GOT_IP : LOST);
}

static void on_limit(void *arg)
{
    (void)arg;
    xEventGroupSetBits(s_ev, LOST);
    (void)esp_wifi_disconnect();   // the address goes, and with it lwIP aborts the connection
}

void wifi_uplink_init(void)
{
    s_radio = xSemaphoreCreateMutex();
    s_ev = xEventGroupCreate();
    const esp_timer_create_args_t limit = { .callback = on_limit, .name = "uplink" };
    ESP_ERROR_CHECK(s_radio && s_ev ? esp_timer_create(&limit, &s_limit) : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, on_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL));
    // DHCP would otherwise tell the router "espressif". An empty name is not sent at all.
    esp_netif_t *sta = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (!sta || esp_netif_set_hostname(sta, "") != ESP_OK) ESP_LOGW(TAG, "DHCP host name not cleared");
}

// A private address, the same each time for one network, so its router sees one device and never the chip's
// own. Keyed with a random secret: the chip's address could otherwise be found again by trying them all.
static void private_mac(const uint8_t chip[6], const char *ssid, uint8_t out[6])
{
    uint8_t key[16];
    size_t len = sizeof(key);
    nvs_handle_t h;
    bool open = nvs_open("aether", NVS_READWRITE, &h) == ESP_OK;
    if (!open || nvs_get_blob(h, "sta_salt", key, &len) != ESP_OK || len != sizeof(key)) {
        esp_fill_random(key, sizeof(key));
        if (open && (nvs_set_blob(h, "sta_salt", key, sizeof(key)) != ESP_OK || nvs_commit(h) != ESP_OK)) {
            ESP_LOGW(TAG, "address key not stored: the router will see a new device next time");
        }
    }
    if (open) nvs_close(h);

    uint8_t in[6 + 32], hash[32];
    size_t n = strnlen(ssid, 32);
    memcpy(in, chip, 6);
    memcpy(in + 6, ssid, n);
    // Without a hash, a random address; never the chip's.
    if (mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), key, sizeof(key), in, 6 + n, hash) != 0) {
        esp_fill_random(hash, sizeof(hash));
    }
    memcpy(out, hash, 6);
    out[0] = (uint8_t)((out[0] | 0x02) & 0xFE);   // locally administered, unicast
}

// Back to sensing. Mutex held.
static void teardown(void)
{
    s_up = false;
    (void)esp_timer_stop(s_limit);
    (void)esp_wifi_disconnect();
    (void)esp_wifi_stop();
    wifi_config_t none = { 0 };
    (void)esp_wifi_set_config(WIFI_IF_STA, &none);
    esp_err_t mac = esp_wifi_set_mac(WIFI_IF_STA, s_mac);
    esp_err_t country = esp_wifi_set_country(&s_country);
    if (mac != ESP_OK || country != ESP_OK) {
        ESP_LOGE(TAG, "not restored: address %s, country %s", esp_err_to_name(mac), esp_err_to_name(country));
    }
    ESP_ERROR_CHECK(esp_wifi_start());
    (void)esp_wifi_set_channel(s_channel, WIFI_SECOND_CHAN_NONE);
    swarm_init();
    esp_wifi_set_promiscuous(s_promiscuous);
    decoys_wifi_set_paused(false);
    jam_detect_set_paused(false);
    detector_wifi_busy();   // the scene in which it ends, too
}

// Takes the radio and starts joining. Mutex held; on false the radio is as before.
static bool join(void)
{
    static aether_cfg_t cfg;   // only the delivery task gets here
    config_snapshot(&cfg);
    uint8_t bssid[6], channel;
    uint32_t heard;
    char ssid[33];   // as the network writes it
    if (!cfg.sta_ssid[0] || !cfg.sta_pass[0] || !world_sensor_alert_net(bssid, &channel, &heard, ssid) ||
        now_ms() - heard > ALERT_BEACON_AGE_MS) return false;

    wifi_second_chan_t second;
    if (esp_wifi_get_mac(WIFI_IF_STA, s_mac) != ESP_OK || esp_wifi_get_country(&s_country) != ESP_OK ||
        esp_wifi_get_channel(&s_channel, &second) != ESP_OK ||
        esp_wifi_get_promiscuous(&s_promiscuous) != ESP_OK) return false;

    wifi_config_t wc = { 0 };
    memcpy(wc.sta.ssid, ssid, strnlen(ssid, sizeof(wc.sta.ssid)));
    memcpy(wc.sta.password, cfg.sta_pass, strnlen(cfg.sta_pass, sizeof(wc.sta.password)));
    memcpy(wc.sta.bssid, bssid, 6);
    wc.sta.bssid_set = true;
    wc.sta.channel = channel;
    wc.sta.scan_method = WIFI_FAST_SCAN;
    wc.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;   // never open, WEP or WPA; PMF is used when offered
    wc.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;

    // The join scans, with a probe request that carries the network's name. When the access point does not
    // answer on `channel` the driver goes on to the other channels, unless there are none.
    wifi_country_t one = s_country;
    if (channel > 11) memcpy(one.cc, "DE", 3);   // the default code ends at 11
    one.schan = channel;
    one.nchan = 1;
    one.policy = WIFI_COUNTRY_POLICY_MANUAL;

    uint8_t mac[6];
    private_mac(s_mac, cfg.sta_ssid, mac);

    s_tried = true;
    detector_wifi_busy();
    jam_detect_set_paused(true);
    decoys_wifi_set_paused(true);
    esp_wifi_set_promiscuous(false);
    vTaskDelay(pdMS_TO_TICKS(SETTLE_MS));
    swarm_transport_stop();

    esp_err_t err = esp_wifi_stop();
    if (err == ESP_OK) err = esp_wifi_set_mac(WIFI_IF_STA, mac);
    if (err == ESP_OK) {
        err = esp_wifi_set_country(&one);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "joining on channel %u only", channel);
        } else if (now_ms() - heard <= FRESH_BEACON_MS) {
            ESP_LOGI(TAG, "joining with a scan that starts on channel %u (%s)", channel, esp_err_to_name(err));
            err = ESP_OK;
        } else {
            s_tried = false;   // nothing was called out: not a failed join
        }
    }
    if (err == ESP_OK) err = esp_wifi_set_config(WIFI_IF_STA, &wc);
    if (err == ESP_OK) err = esp_wifi_start();
    if (err == ESP_OK) {
        xEventGroupClearBits(s_ev, GOT_IP | LOST);   // nothing from an earlier session
        err = esp_wifi_connect();
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "join not started: %s", esp_err_to_name(err));
        teardown();
        return false;
    }
    s_up = true;
    return true;
}

bool wifi_uplink_open(uint32_t timeout_ms)
{
    s_tried = false;
    s_aborted = s_held;
    if (s_held) return false;
    xSemaphoreTake(s_radio, portMAX_DELAY);
    s_aborted = s_held;
    bool joining = !s_held && join();
    xSemaphoreGive(s_radio);   // not kept while waiting: the web UI must not wait with us
    if (!joining) return false;

    EventBits_t got = xEventGroupWaitBits(s_ev, GOT_IP | LOST | ABORT, pdFALSE, pdFALSE,
                                          pdMS_TO_TICKS(timeout_ms));
    if ((got & GOT_IP) && wifi_uplink_ok()) return true;
    if (got & ABORT) s_aborted = true;   // the web UI may not have taken the mutex yet
    wifi_uplink_close();
    return false;
}

void wifi_uplink_close(void)
{
    if (!s_up) return;   // nothing to leave, and the web UI may hold the mutex
    xSemaphoreTake(s_radio, portMAX_DELAY);
    if (s_up) teardown();
    xSemaphoreGive(s_radio);
}

void wifi_uplink_hold(bool hold)
{
    if (hold == s_held) return;
    if (hold) {
        s_held_at = now_ms();
        s_held = true;
        xEventGroupSetBits(s_ev, ABORT);
        xSemaphoreTake(s_radio, portMAX_DELAY);
        if (s_up) {
            s_aborted = true;
            teardown();
        }
    } else {
        s_held = false;
        xEventGroupClearBits(s_ev, ABORT);
        xSemaphoreGive(s_radio);
    }
}

bool wifi_uplink_held(void)          { return s_held; }
uint32_t wifi_uplink_held_at_ms(void) { return s_held_at; }
bool wifi_uplink_ok(void)            { return s_up && !(xEventGroupGetBits(s_ev) & (LOST | ABORT)); }
bool wifi_uplink_aborted(void)       { return s_aborted; }
bool wifi_uplink_tried(void)         { return s_tried; }

void wifi_uplink_limit(uint32_t ms)
{
    (void)esp_timer_stop(s_limit);
    if (ms) (void)esp_timer_start_once(s_limit, (uint64_t)ms * 1000u);
}
