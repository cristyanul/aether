// sentinel_uart.c — ESP-IDF UART1 transport & telemetry fusion for the S3 Sentinel.

#include "sentinel_uart.h"

#include <string.h>

#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "config.h"
#include "detector.h"
#include "events.h"
#include "jam_detect.h"
#include "remote_alert.h"
#include "world_sensor.h"

static const char *TAG = "aether-sent";

#define SENT_UART_NUM      ((uart_port_t)CONFIG_AETHER_SENTINEL_UART_PORT)
#define SENT_RX_BUF_SIZE   1024
#define SENT_LINE_MAX      256
#define SENT_LINK_TTL_MS   15000u
#define SENT_SAFE_MS       180000u

static SemaphoreHandle_t s_lock;
static lte_state_t       s_lte;
static sentinel_spec_t   s_spec;
static bool              s_spec_valid;
static sentinel_hb_t     s_hb;
static uint32_t          s_last_rx_ms;
static bool              s_ever_rx;
static uint32_t          s_rx_frames;
static uint32_t          s_crc_errors;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static bool is_connected_unlocked(uint32_t t)
{
    return s_ever_rx && ((uint32_t)(t - s_last_rx_ms) <= SENT_LINK_TTL_MS);
}

void sentinel_get_status(sentinel_status_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!s_lock) return;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        uint32_t t = now_ms();
        out->connected   = is_connected_unlocked(t);
        out->lte_ready   = s_hb.lte_ready;
        out->lte_anomaly = lte_has_anomaly(&s_lte);
        out->mode        = s_hb.mode;
        out->xtal_ppb    = s_hb.xtal_ppb;
        out->temp_c      = s_hb.temp_c;
        out->uptime_s    = s_hb.uptime_s;
        out->rx_frames   = s_rx_frames;
        out->crc_errors  = s_crc_errors;
        xSemaphoreGive(s_lock);
    }
}

int sentinel_get_cells(lte_cell_rec_t *out, int max)
{
    if (!s_lock || !out || max <= 0) return 0;
    int n = 0;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        n = lte_get_cells(&s_lte, out, max);
        xSemaphoreGive(s_lock);
    }
    return n;
}

bool sentinel_get_spec(sentinel_spec_t *out)
{
    if (!s_lock || !out) return false;
    bool ok = false;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        if (s_spec_valid) { *out = s_spec; ok = true; }
        xSemaphoreGive(s_lock);
    }
    return ok;
}

bool sentinel_lte_anomaly(void)
{
    if (!s_lock || !config_get()->sentinel_enabled) return false;
    bool anom = false;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(20)) == pdTRUE) {
        anom = lte_has_anomaly(&s_lte);
        xSemaphoreGive(s_lock);
    }
    return anom;
}

bool sentinel_can_relay_alert(void)
{
    if (!s_lock || !config_get()->sentinel_enabled) return false;
    bool ok = false;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(20)) == pdTRUE) {
        ok = is_connected_unlocked(now_ms()) && s_hb.lte_ready;
        xSemaphoreGive(s_lock);
    }
    return ok;
}

bool sentinel_send_cmd(const char *cmd, const char *arg)
{
    if (!s_lock || !cmd || !*cmd) return false;
    char buf[SENT_LINE_MAX];
    int len = sentinel_format_cmd(buf, sizeof(buf), cmd, arg);
    if (len <= 0) return false;
    int w = uart_write_bytes(SENT_UART_NUM, buf, (size_t)len);
    return w == len;
}

bool sentinel_relay_alert(const char *msg)
{
    return sentinel_send_cmd("ALERT", msg);
}

void sentinel_begin_safe(void)
{
    if (!s_lock) return;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        lte_begin_safe(&s_lte, now_ms(), SENT_SAFE_MS);
        xSemaphoreGive(s_lock);
    }
    if (config_get()->sentinel_enabled) {
        sentinel_send_cmd("SAFE", NULL);
    }
}

void sentinel_on_scene_change(void)
{
    if (!s_lock || !config_get()->sentinel_enabled) return;
    uint8_t flags = 0;
    lte_cell_rec_t top = {0};
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        flags = lte_on_scene_change(&s_lte, now_ms());
        if (flags) top = s_lte.top_anom;
        xSemaphoreGive(s_lock);
    }
    if (flags) {
        events_record_cell_anomaly(top.band, flags, top.pci, top.sig_x10);
        remote_alert_cell(top.band, top.pci, flags, top.sig_x10 / 10);
    }
}

static void handle_msg(const sentinel_msg_t *m, uint32_t t)
{
    bool macro_move = false;
    uint8_t new_anom = 0;
    lte_cell_rec_t top = {0};

    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        s_last_rx_ms = t;
        s_ever_rx = true;
        s_rx_frames++;
        switch (m->kind) {
            case SENT_MSG_HB:
                s_hb = m->d.hb;
                break;
            case SENT_MSG_CELL:
                new_anom = lte_ingest_cell(&s_lte, &m->d.cell, t);
                macro_move = lte_take_macro_move(&s_lte);
                if (new_anom) top = s_lte.top_anom;
                break;
            case SENT_MSG_SPEC:
                s_spec = m->d.spec;
                s_spec_valid = true;
                break;
            case SENT_MSG_CFO:
            case SENT_MSG_VTX:
                break;
            default:
                break;
        }
        xSemaphoreGive(s_lock);
    }

    // Dispatch outside s_lock to avoid lock ordering issues.
    if (m->kind == SENT_MSG_CELL) {
        if (macro_move) detector_hint_macro_move();
        if (new_anom) {
            ESP_LOGW(TAG, "LTE anomaly: B%u PCI=%u flags=0x%02x sig=%.1fdB",
                     top.band, top.pci, new_anom, top.sig_x10 / 10.0);
            events_record_cell_anomaly(top.band, new_anom, top.pci, top.sig_x10);
            remote_alert_cell(top.band, top.pci, new_anom, top.sig_x10 / 10);
        }
    } else if (m->kind == SENT_MSG_SPEC) {
        jam_sdr_sample_t r = {
            .center_mhz = m->d.spec.center_mhz,
            .peak_dbm   = m->d.spec.peak_dbm,
            .floor_dbm  = m->d.spec.floor_dbm,
            .valid      = true,
        };
        jam_detect_feed_sdr(&r);
        world_sensor_on_spec(&m->d.spec);
    } else if (m->kind == SENT_MSG_VTX) {
        world_sensor_on_vtx(m->d.vtx.mhz, m->d.vtx.bw_mhz, m->d.vtx.peak_dbm, m->d.vtx.kind);
    } else if (m->kind == SENT_MSG_CFO) {
        detector_report_cfo((dc_radio_t)m->d.cfo.radio, m->d.cfo.mac, m->d.cfo.cfo_hz);
    }
}

static void sentinel_rx_task(void *arg)
{
    (void)arg;
    char line[SENT_LINE_MAX];
    size_t pos = 0;
    uint8_t chunk[64];
    uint32_t raw_bytes = 0;
    uint32_t last_log_ms = now_ms();

    for (;;) {
        uint32_t t = now_ms();
        if (t - last_log_ms >= 3000u) {
            ESP_LOGD(TAG, "sent: en=%d rx=%lu crc_err=%lu raw=%lu conn=%d",
                     (int)config_get()->sentinel_enabled,
                     (unsigned long)s_rx_frames,
                     (unsigned long)s_crc_errors,
                     (unsigned long)raw_bytes,
                     (int)is_connected_unlocked(t));
            last_log_ms = t;
        }
        if (!config_get()->sentinel_enabled) {
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }
        int n = uart_read_bytes(SENT_UART_NUM, chunk, sizeof(chunk), pdMS_TO_TICKS(200));
        if (n <= 0) continue;
        raw_bytes += (uint32_t)n;

        for (int i = 0; i < n; i++) {
            char c = (char)chunk[i];
            if (c == '\n' || c == '\r') {
                if (pos > 0) {
                    line[pos] = '\0';
                    sentinel_msg_t msg;
                    if (sentinel_parse_line(line, &msg)) {
                        handle_msg(&msg, now_ms());
                    } else if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
                        s_crc_errors++;
                        xSemaphoreGive(s_lock);
                    }
                    pos = 0;
                }
            } else if (pos + 1 < sizeof(line)) {
                line[pos++] = c;
            } else {
                // Overflow: discard until next newline.
                pos = 0;
            }
        }
    }
}

void sentinel_uart_start(void)
{
    if (s_lock) return;
    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) { ESP_LOGE(TAG, "alloc failed"); return; }
    lte_init(&s_lte);
    lte_begin_safe(&s_lte, now_ms(), SENT_SAFE_MS);

    uart_config_t ucfg = {
        .baud_rate  = CONFIG_AETHER_SENTINEL_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_driver_install(SENT_UART_NUM, SENT_RX_BUF_SIZE, 0, 0, NULL, 0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "uart_driver_install failed: %s", esp_err_to_name(err));
        return;
    }
    uart_param_config(SENT_UART_NUM, &ucfg);
    uart_set_pin(SENT_UART_NUM,
                 CONFIG_AETHER_SENTINEL_UART_TX_GPIO,
                 CONFIG_AETHER_SENTINEL_UART_RX_GPIO,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    xTaskCreate(sentinel_rx_task, "aether_sent", 4096, NULL, 4, NULL);
    ESP_LOGI(TAG, "S3 Sentinel UART%d ready (TX=%d RX=%d @ %d)",
             (int)SENT_UART_NUM,
             CONFIG_AETHER_SENTINEL_UART_TX_GPIO,
             CONFIG_AETHER_SENTINEL_UART_RX_GPIO,
             CONFIG_AETHER_SENTINEL_UART_BAUD);
}
