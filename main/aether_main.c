// aether — top-level: init and wiring.
//
// One runtime mode. At boot the BLE, 802.15.4 and Wi-Fi decoy engines start
// (each gated by its config flag), Wi-Fi is brought up in STA so the Wi-Fi
// decoys / ESP-NOW swarm can transmit, and the dynamic "breathing" profile and
// swarm transport are initialized.
//
// Pressing BOOT (GPIO9) toggles the maintenance Web UI (SoftAP + HTTP config /
// OTA) on and off live, WITHOUT rebooting — only the BLE decoys keep running
// while it is served. The page can also close itself. Note: with Wi-Fi up, all three radios share the single RF front-end via
// IDF software coexistence; disabling the Wi-Fi decoys stops the probe flood
// and returns the airtime budget to BLE / 802.15.4.

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_ota_ops.h"
#include "nvs_flash.h"
#include "driver/gpio.h"

#include "config.h"
#include "status_led.h"
#include "decoys_ble.h"
#include "decoys_154.h"
#include "decoys_wifi.h"
#include "profiles.h"
#include "swarm.h"
#include "detector.h"
#include "jam_detect.h"
#include "sniff_wifi.h"
#include "pcap_capture.h"
#include "events.h"
#include "storage.h"
#include "airtime_arb.h"
#include "sentinel_uart.h"
#include "world_sensor.h"
#include "maintenance.h"
#include "remote_alert.h"
#include "wifi_uplink.h"
#include "walk_store.h"
#include "finder.h"
#include "ring_tag.h"
static const char *TAG = "aether";

// BOOT button GPIO comes from menuconfig (per-board default in Kconfig.projbuild).
// Active-low; on many boards it is also a strapping pin, so we only read it after
// boot (never held during reset).
#define BTN_GPIO CONFIG_AETHER_BOOT_BUTTON_GPIO

// What was asked for on the page runs this long after sensing has resumed.
#define AFTER_PAGE_MS 5000u

static void button_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << BTN_GPIO,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
}

static bool button_pressed(void)
{
    if (gpio_get_level(BTN_GPIO) == 0) {
        vTaskDelay(pdMS_TO_TICKS(30)); // debounce
        if (gpio_get_level(BTN_GPIO) == 0) {
            // wait for release so it doesn't trigger multiple times
            while(gpio_get_level(BTN_GPIO) == 0) {
                vTaskDelay(pdMS_TO_TICKS(10));
            }
            return true;
        }
    }
    return false;
}

// If we booted a freshly OTA'd image (PENDING_VERIFY), reaching this point means
// init succeeded — mark it valid so the bootloader keeps it. If the new image
// had instead crashed before here, the bootloader rolls back to the previous
// good app on reset (requires CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE).
// True when no rollback can follow any more.
static bool ota_confirm_healthy(void)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t state;
    esp_err_t err = esp_ota_get_state_partition(running, &state);
    if (err == ESP_ERR_NOT_FOUND || err == ESP_ERR_NOT_SUPPORTED) return true;   // not installed by an update
    if (err != ESP_OK) return false;
    if (state != ESP_OTA_IMG_PENDING_VERIFY) return true;
    ESP_LOGW(TAG, "new OTA image booted cleanly; marking valid");
    return esp_ota_mark_app_valid_cancel_rollback() == ESP_OK;
}

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    config_init();
    status_led_init();

    // Centralized Wi-Fi Initialization (AP + STA)
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init_cfg));
    // Nothing reads a Wi-Fi configuration back after a restart (config.c keeps Aether's own), so the
    // driver need not store one: fewer flash writes and no NVS errors from Wi-Fi.
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());

    // ESP-NOW swarm transport (needs Wi-Fi started). Init once; it stays idle
    // until swarm_enabled is toggled on, so it's safe to set up unconditionally.
    swarm_init();
    wifi_uplink_init();
    remote_alert_init();   // before the producers below can raise one

    ESP_LOGI(TAG, "starting decoy engines");
    // Every engine starts unconditionally and self-gates on its config flag, so
    // each enable toggle in the web UI takes effect live (no reboot). When
    // disabled an engine idles cheaply; BLE stops advertising and 802.15.4
    // powers its radio down, while Wi-Fi parks its probe flood.
    storage_init();   // the event files, from the first event on
    events_start();   // forensic timeline; ready before the producers below record into it
    pcap_capture_init();
    decoys_ble_start();
    decoys_154_start();
    decoys_wifi_start();
    profiles_start();
    detector_start();
    jam_detect_start();
    world_sensor_start();
    sniff_wifi_start();
    sentinel_uart_start();
    status_led_set(LED_STATE_RUNNING);

    // Keep this image (or let the bootloader roll back). A rolled-back firmware still serves the old page
    // from storage, so it goes only once the image is confirmed.
    if (ota_confirm_healthy()) storage_remove_old_page();

    button_init();
    bool ui_active = false;
    bool ps_active = false;
    uint32_t last_maint_log = 0;
    bool ui_failed = false;      // the LED shows for a moment that the web UI did not start
    uint32_t ui_failed_at = 0;
    uint32_t resumed_ms = 0;     // when the page was last left
    for (;;) {
        // The page's close button does exactly what the BOOT button does.
        if ((ui_active && webui_close_requested()) || button_pressed()) {
            ui_active = !ui_active;
            if (ui_active) {
                if (ps_active) { esp_wifi_set_ps(WIFI_PS_NONE); ps_active = false; }
                ui_active = webui_start();
                status_led_set(ui_active ? LED_STATE_MAINTENANCE : LED_STATE_RUNNING);
                ui_failed = !ui_active;
                ui_failed_at = resumed_ms = esp_log_timestamp();
                last_maint_log = 0;
            } else {
                webui_stop();
                status_led_set(LED_STATE_RUNNING);
                resumed_ms = esp_log_timestamp();
            }
        }
        // Asked for on the page: the self-test, the ping, a tag's sound, then the recording, so that the tests are not part
        // of the walk. Requests are in RAM: a restart forgets them.
        if (!ui_active && esp_log_timestamp() - resumed_ms >= AFTER_PAGE_MS && !sentinel_tests_step() &&
            !ring_tag_step()) {
            walk_store_ui(false);
        }
        uint32_t delay_ms = 50;
        aether_cfg_t c;
        config_snapshot(&c);
        bool jam = c.jam_detect_enabled && jam_detect_alert();
        // Runs with the web UI open too: the S3 goes silent without fresh POSTUREs.
        // A switched-off sentinel is told so at once, not left to run until its permission expires.
        airtime_budget_t ab = airtime_compute_posture(
            (aether_posture_t)c.posture, c.airtime_adaptive,
            jam, c.detect_enabled && detector_alert(),
            sentinel_lte_anomaly(), world_sensor_drone_active());
        sentinel_sync_posture(c.posture,
                              c.sentinel_enabled && ab.allow_tx && !ab.pause_nonessential_tx,
                              c.sentinel_enabled && c.s3_ism_tx_enabled);
        if (ui_active) {
            uint32_t now = esp_log_timestamp();
            if (now - last_maint_log >= 3000) {
                wifi_mode_t wm = WIFI_MODE_NULL;
                uint8_t ch = 0;
                wifi_second_chan_t sec = WIFI_SECOND_CHAN_NONE;
                wifi_config_t chk = {0};
                esp_wifi_get_mode(&wm);
                esp_wifi_get_channel(&ch, &sec);
                esp_wifi_get_config(WIFI_IF_AP, &chk);
                ESP_LOGW(TAG, "MAINT ACTIVE: mode=%d ch=%u ssid='%.*s'",
                         (int)wm, ch, (int)chk.ap.ssid_len, (const char *)chk.ap.ssid);
                last_maint_log = now;
            }
        } else {
            led_state_t st = LED_STATE_RUNNING;
            bool alert = (c.detect_enabled && detector_alert()) ||
                         (c.sentinel_enabled && sentinel_lte_anomaly()) ||
                         world_sensor_drone_active();
            // Jam (active spectrum attack) takes visual priority over a follower alert.
            if (jam)        st = LED_STATE_JAM;
            else if (alert) st = LED_STATE_ALERT;
            if (finder_running()) st = LED_STATE_FIND;   // the wearer asked for it and is looking at the light
            if (ui_failed && esp_log_timestamp() - ui_failed_at >= 2000) ui_failed = false;
            if (ui_failed) st = LED_STATE_ERROR;
            status_led_set(st);

            bool want_ps = c.sentry_mode && !jam && !alert;
            if (want_ps && !ps_active) {
                esp_wifi_set_ps(WIFI_PS_MAX_MODEM);
                ps_active = true;
            } else if (!want_ps && ps_active) {
                esp_wifi_set_ps(WIFI_PS_NONE);
                ps_active = false;
            }
            if (ps_active) delay_ms = 250;
        }
        vTaskDelay(pdMS_TO_TICKS(delay_ms));
    }
}
