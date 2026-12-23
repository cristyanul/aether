// sentinel_uart.c — ESP-IDF UART1 transport & telemetry fusion for the S3 Sentinel.

#include "sentinel_uart.h"

#include <string.h>

#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "airtime_arb.h"   // POSTURE_SILENT_SENSOR
#include "config.h"
#include "detector.h"
#include "events.h"
#include "jam_detect.h"
#include "own_decoys.h"
#include "remote_alert.h"
#include "swarm.h"
#include "walk_store.h"
#include "world_sensor.h"

static const char *TAG = "aether-sent";

#define SENT_UART_NUM      ((uart_port_t)CONFIG_AETHER_SENTINEL_UART_PORT)
#define SENT_RX_BUF_SIZE   1024
#define SENT_LINE_MAX      256
#define SENT_LINK_TTL_MS   15000u
#define SENT_SAFE_MS       180000u
#define LTE_NVS_NS         "aether_lte"
#define LTE_NVS_BASE_KEY   "base2"
#define LTE_NVS_OLD_KEY    "base"   // same records, without a frequency
#define LTE_NVS_SUSP_KEY   "susp"

static SemaphoreHandle_t s_lock;
static lte_state_t       s_lte;
static volatile bool     s_region_changed;
static sentinel_spec_t   s_spec;
static bool              s_spec_valid;
static uint32_t          s_spec_ms;
static sentinel_hb_t     s_hb;
static uint32_t          s_last_rx_ms;
static bool              s_ever_rx;
static bool              s_region_synced;
static uint32_t          s_rx_frames;
static uint32_t          s_crc_errors;

// Symbiosis state: ISM TX counters, bistatic RF sense, closed-loop self-test, posture sync
static uint32_t          s_tx_cfo_cnt;
static uint32_t          s_tx_bistatic_cnt;
static bistatic_state_t  s_bistatic;
static web_test_t        s_selftest, s_ping;
static bool              s_posture_synced;
static uint8_t           s_last_posture;
static bool              s_last_allow_tx;
static bool              s_last_s3_tx_en;

// Written by the UART task, read by the NimBLE host task.
static portMUX_TYPE      s_decoy_mux = portMUX_INITIALIZER_UNLOCKED;
static own_decoys_t      s_decoys;

// Self-test frames can still arrive this long after the test began, and must not pass for a drone.
#define SELFTEST_ECHO_MS    (WEB_TEST_TIMEOUT_MS + 5000u)
// Older firmware stored up to 24 records; a smaller buffer would not load them at all.
#define LTE_STORED_MAX      24

static bool s_base_stored;   // flash holds a baseline

static void lte_save_suspects_unlocked(void)
{
    lte_baseline_rec_t recs[LTE_MAX_SUSPECTS] = {0};
    int n = lte_export_suspects(&s_lte, recs, LTE_MAX_SUSPECTS);
    nvs_handle_t h;
    if (nvs_open(LTE_NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    if (n > 0) nvs_set_blob(h, LTE_NVS_SUSP_KEY, recs, (size_t)n * sizeof(recs[0]));
    else       nvs_erase_key(h, LTE_NVS_SUSP_KEY);
    nvs_commit(h);
    nvs_close(h);
}

static void lte_save_baseline_unlocked(void)
{
    lte_baseline_rec_t recs[LTE_MAX_BASELINE] = {0};
    int n = lte_export_baseline(&s_lte, recs, LTE_MAX_BASELINE);
    if (n <= 0) return;
    nvs_handle_t h;
    if (nvs_open(LTE_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, LTE_NVS_BASE_KEY, recs, (size_t)n * sizeof(lte_baseline_rec_t));
        nvs_commit(h);
        nvs_close(h);
        s_base_stored = true;
    }
}

static int lte_load_baseline_unlocked(uint32_t t)
{
    nvs_handle_t h;
    if (nvs_open(LTE_NVS_NS, NVS_READONLY, &h) != ESP_OK) return 0;
    lte_baseline_rec_t recs[LTE_STORED_MAX];
    size_t sz = sizeof(recs);
    esp_err_t err = nvs_get_blob(h, LTE_NVS_BASE_KEY, recs, &sz);
    bool old = (err == ESP_ERR_NVS_NOT_FOUND);
    if (old) {
        sz = sizeof(recs);
        err = nvs_get_blob(h, LTE_NVS_OLD_KEY, recs, &sz);
    }
    lte_baseline_rec_t susp[LTE_MAX_SUSPECTS];
    size_t susp_sz = sizeof(susp);
    if (nvs_get_blob(h, LTE_NVS_SUSP_KEY, susp, &susp_sz) != ESP_OK) susp_sz = 0;
    nvs_close(h);
    if (err != ESP_OK || sz < sizeof(lte_baseline_rec_t)) return 0;
    int count = (int)(sz / sizeof(lte_baseline_rec_t));
    // In older records the frequency's place was padding, so it holds anything.
    for (int i = 0; old && i < count; i++) recs[i].mhz_x10 = 0;
    lte_import_baseline(&s_lte, recs, count, t);
    lte_import_suspects(&s_lte, susp, (int)(susp_sz / sizeof(susp[0])));
    s_base_stored = true;
    return count;
}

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
        out->tx_caps     = s_hb.tx_caps;
        out->tx_pkts     = s_hb.tx_pkts;
        out->cfo_window_ms = s_hb.cfo_window_ms;
        out->cfo_hits    = s_hb.cfo_hits;
        out->old_fw      = s_hb.old_fw;
        out->tx_cfo_cnt  = s_tx_cfo_cnt;
        out->tx_bistatic_cnt = s_tx_bistatic_cnt;
        bistatic_get_snapshot(&s_bistatic, &out->bistatic);
        out->selftest    = s_selftest;
        out->ping        = s_ping;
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
        // Older than 15 s (the S3 reports about every 3 s) is not the present: the page shows none.
        if (s_spec_valid && now_ms() - s_spec_ms <= 15000u) { *out = s_spec; ok = true; }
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

void sentinel_sync_posture(uint8_t posture, bool allow_tx, bool s3_tx_en)
{
    if (!s_lock) return;
    bool send = false;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(20)) == pdTRUE) {
        if (!s_posture_synced ||
            s_last_posture != posture ||
            s_last_allow_tx != allow_tx ||
            s_last_s3_tx_en != s3_tx_en) {
            s_posture_synced = true;
            s_last_posture   = posture;
            s_last_allow_tx  = allow_tx;
            s_last_s3_tx_en  = s3_tx_en;
            send = true;
        }
        xSemaphoreGive(s_lock);
    }
    if (send) {
        char arg[16];
        snprintf(arg, sizeof(arg), "%u,%u,%u",
                 (unsigned)(posture <= 3 ? posture : 0),
                 allow_tx ? 1u : 0u,
                 s3_tx_en ? 1u : 0u);
        sentinel_send_cmd("POSTURE", arg);
    }
}

const char *sentinel_test_blocked(void)
{
    const aether_cfg_t *cfg = config_get();
    if (!cfg->sentinel_enabled) return "the S3 sentinel is switched off";
    if (cfg->posture == POSTURE_SILENT_SENSOR) return "Silent posture does not transmit";
    if (!cfg->s3_ism_tx_enabled) return "S3 transmit is switched off";
    return NULL;
}

void sentinel_test_ask(bool selftest)
{
    if (!s_lock || xSemaphoreTake(s_lock, portMAX_DELAY) != pdTRUE) return;
    web_test_ask(selftest ? &s_selftest : &s_ping);
    xSemaphoreGive(s_lock);
}

bool sentinel_tests_step(void)
{
    if (!s_lock) return false;
    bool allowed = !sentinel_test_blocked();
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(20)) != pdTRUE) return true;   // the next turn
    web_test_t *t = web_test_next(&s_selftest, &s_ping);
    bool self = t == &s_selftest;
    bool send = t && web_test_step(t, now_ms(), self ? WEB_HEARD_PILOT | WEB_HEARD_RID : WEB_HEARD_PILOT, allowed);
    xSemaphoreGive(s_lock);
    // The ping goes on advertising channel 37 at gain 3; the self-test's pilots have gain 0.
    if (send) sentinel_send_cmd(self ? "SELFTEST" : "BISTATIC", self ? NULL : "37,3");
    return t != NULL;
}

void sentinel_tests_cut(void)
{
    if (!s_lock || xSemaphoreTake(s_lock, portMAX_DELAY) != pdTRUE) return;
    web_test_cut(&s_selftest, now_ms());
    web_test_cut(&s_ping, now_ms());
    xSemaphoreGive(s_lock);
}

void sentinel_on_bistatic_pilot(uint16_t seq, uint8_t gain, int8_t rssi)
{
    if (!s_lock) return;
    uint32_t t = now_ms();
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
        if (gain) {
            bistatic_on_rx(&s_bistatic, seq, rssi, t);
            web_test_heard(&s_ping, WEB_HEARD_PILOT, rssi);
        } else {   // a self-test pilot: weaker on purpose, so it would read as motion
            web_test_heard(&s_selftest, WEB_HEARD_PILOT, rssi);
        }
        xSemaphoreGive(s_lock);
    }
}

bool sentinel_on_selftest_rid(int8_t rssi)
{
    if (!s_lock) return false;
    bool consumed = false;
    uint32_t t = now_ms();
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
        if (s_selftest.start_ms && t - s_selftest.start_ms <= SELFTEST_ECHO_MS) {
            web_test_heard(&s_selftest, WEB_HEARD_RID, rssi);
            consumed = true;
        }
        xSemaphoreGive(s_lock);
    }
    return consumed;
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

void sentinel_region_changed(void)
{
    s_region_changed = true;   // the UART task applies it: a busy lock must not lose it
}

void sentinel_begin_safe(void)
{
    if (!s_lock) return;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        // Without the S3 the window would learn whatever it reports first, wherever that is then.
        uint32_t t = now_ms();
        if (is_connected_unlocked(t)) lte_begin_safe(&s_lte, t, SENT_SAFE_MS);
        xSemaphoreGive(s_lock);
    }
    if (config_get()->sentinel_enabled) {
        sentinel_send_cmd("SAFE", NULL);
    }
}

bool sentinel_lte_learning(void)
{
    if (!s_lock || xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) != pdTRUE) return false;
    bool learning = s_lte.learning;
    xSemaphoreGive(s_lock);
    return learning;
}

bool sentinel_is_own_decoy(const uint8_t addr[6])
{
    portENTER_CRITICAL(&s_decoy_mux);
    // Clock read inside the lock, so it can never be older than a stored time.
    bool own = own_decoys_match(&s_decoys, addr, now_ms());
    portEXIT_CRITICAL(&s_decoy_mux);
    return own;
}

// What was done to the LTE state besides cells and scan ends, for the walk recording.
static void walk_lte(walk_lte_op_t op, uint32_t t, uint32_t left_ms)
{
    walk_rec_t r = { .type = WALK_LTE, .t_ms = t, .d.lte = { .op = (uint8_t)op, .left_ms = left_ms } };
    walk_store_put(&r);
}

static void handle_msg(const sentinel_msg_t *m, uint32_t t)
{
    bool macro_move = false;
    bool save_base = false;
    int32_t ppb_delta = 0;
    uint8_t new_anom = 0;
    lte_cell_rec_t top = {0};

    // Outside s_lock: a lock timeout must not leave one of our decoys looking like a stranger.
    if (m->kind == SENT_MSG_TX && m->d.tx.has_mac &&
        (m->d.tx.kind == SDR_TX_KIND_CFO_DECOY || m->d.tx.kind == SENT_TX_KIND_DECOY_ID)) {
        uint8_t addr[6];
        sentinel_mac_to_addr(m->d.tx.mac, addr);
        portENTER_CRITICAL(&s_decoy_mux);
        own_decoys_note(&s_decoys, addr, t);
        portEXIT_CRITICAL(&s_decoy_mux);
    }

    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        static uint32_t walk_seen;
        uint32_t walk = walk_store_session();
        if (walk && walk != walk_seen) {   // a new recording starts from what the guard holds
            walk_snapshot_lte(&s_lte, t, walk_store_put);
            walk_seen = walk;
        }
        // The link was lost: what comes now may be from another place, so no window stays open. Except
        // the first one: with nothing stored yet there is nothing to protect, so it starts again.
        if (s_ever_rx && !is_connected_unlocked(t)) {
            s_lte.learning = s_lte.scan_learning = false;
            walk_lte(WALK_LTE_LINK_LOST, t, 0);
            if (!s_base_stored) {
                lte_begin_safe(&s_lte, t, SENT_SAFE_MS);
                walk_lte(WALK_LTE_LEARN, t, SENT_SAFE_MS);
            }
        }
        s_last_rx_ms = t;
        s_ever_rx = true;
        s_rx_frames++;
        if (s_region_changed) {   // before anything of the new bands is taken in
            s_region_changed = false;
            lte_new_region(&s_lte);
            walk_lte(WALK_LTE_REGION, t, 0);
        }
        switch (m->kind) {
            case SENT_MSG_HB:
                // The first HB has nothing to compare with: what we hold was measured under it.
                if (s_region_synced) ppb_delta = m->d.hb.xtal_ppb - s_hb.xtal_ppb;
                // Uptime going backwards means the S3 rebooted.
                if (!s_region_synced || m->d.hb.uptime_s < s_hb.uptime_s) {
                    s_region_synced = true;
                    s_lte.has_progress = false;   // its count started over
                    walk_lte(WALK_LTE_REBOOT, t, 0);
                }
                s_hb = m->d.hb;
                // Resend POSTURE after every HB: the S3 lets it expire (S3_TX_PERM_TTL_MS).
                s_posture_synced = false;
                break;
            case SENT_MSG_CELL:
                lte_ingest_cell(&s_lte, &m->d.cell, t);
                walk_store_put(&(walk_rec_t){ .type = WALK_CELL, .t_ms = t, .d.cell = m->d.cell });
                break;
            case SENT_MSG_SCAN_END:
                // This scan added to the baseline. SCAN,0 does not: a window waiting for cells would
                // write the same one to flash every few minutes.
                save_base = s_lte.scan_learning && s_lte.frames;
                if (m->d.scan_end.has_progress) lte_scan_progress(&s_lte, m->d.scan_end.progress);
                new_anom = lte_on_scan_end(&s_lte, m->d.scan_end.ncells, t);
                // Before the move it may cause, which the detector records.
                walk_store_put(&(walk_rec_t){ .type = WALK_SCAN_END, .t_ms = t, .d.scan = m->d.scan_end });
                macro_move = lte_take_macro_move(&s_lte);
                if (new_anom) top = s_lte.top_anom;
                break;
            case SENT_MSG_SPEC:
                s_spec = m->d.spec;
                s_spec_valid = true;
                s_spec_ms = t;
                break;
            case SENT_MSG_CFO:
            case SENT_MSG_VTX:
                break;
            case SENT_MSG_TX:
                if (m->d.tx.kind == SDR_TX_KIND_CFO_DECOY) s_tx_cfo_cnt++;
                else if (m->d.tx.kind == SDR_TX_KIND_SELFTEST) {
                    if (s_selftest.state == WEB_TEST_RUNNING) s_selftest.sent = true;
                }
                else if (m->d.tx.kind == SDR_TX_KIND_BISTATIC) {
                    s_tx_bistatic_cnt++;
                    bistatic_on_tx(&s_bistatic, t);
                    bistatic_on_tx(&s_bistatic, t);
                    bistatic_on_tx(&s_bistatic, t);
                    if (s_ping.state == WEB_TEST_RUNNING) s_ping.sent = true;
                }
                break;
            default:
                break;
        }
        if (save_base) lte_save_baseline_unlocked();
        if (m->kind == SENT_MSG_SCAN_END && lte_suspects_due(&s_lte, t)) lte_save_suspects_unlocked();
        xSemaphoreGive(s_lock);
    }

    // Dispatch outside s_lock to avoid lock ordering issues.
    if (m->kind == SENT_MSG_HB) {   // after every one, as a line can get lost: the S3 ignores the region it has
        uint8_t region = config_get()->lte_region;
        char reg_arg[4];
        snprintf(reg_arg, sizeof(reg_arg), "%u", (unsigned)(region <= 2 ? region : 0));
        sentinel_send_cmd("REGION", reg_arg);
    }
    if (ppb_delta) detector_shift_cfo(ppb_delta);
    if (m->kind == SENT_MSG_SCAN_END) {
        if (macro_move) detector_hint_macro_move();
        if (new_anom) {
            ESP_LOGW(TAG, "LTE anomaly: B%u PCI=%u flags=0x%02x sig=%.1fdB",
                     top.band, top.pci, new_anom, top.sig_x10 / 10.0);
            events_record_cell_anomaly(top.band, new_anom, top.pci, top.sig_x10);
            remote_alert_cell(top.band, top.pci, new_anom, top.sig_x10 / 10);
            swarm_intel_t si = {0};
            si.kind = SWARM_INTEL_CELL;
            si.rssi = (int8_t)(top.sig_x10 / 10);
            si.freq_or_band = top.band;
            si.aux = top.pci;
            snprintf(si.label, sizeof(si.label), "B%u:%u", top.band, top.pci);
            swarm_broadcast_intel(&si);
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
        uint8_t id[6];
        sentinel_cfo_id(&m->d.cfo, id);
        detector_report_cfo((dc_radio_t)m->d.cfo.radio, id, m->d.cfo.cfo_hz, m->d.cfo.sigma_hz);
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
            // Flags end after their hour even when the S3 sends no more scans.
            if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
                lte_expire(&s_lte, t);
                xSemaphoreGive(s_lock);
            }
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
    bistatic_init(&s_bistatic);
    int loaded = lte_load_baseline_unlocked(now_ms());
    if (loaded > 0) {
        ESP_LOGI(TAG, "Loaded %d persisted LTE baseline cell(s) from NVS", loaded);
    } else {
        lte_begin_safe(&s_lte, now_ms(), SENT_SAFE_MS);
    }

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

    xTaskCreate(sentinel_rx_task, "aether_sent", 5120, NULL, 4, NULL);
    ESP_LOGI(TAG, "S3 Sentinel UART%d ready (TX=%d RX=%d @ %d)",
             (int)SENT_UART_NUM,
             CONFIG_AETHER_SENTINEL_UART_TX_GPIO,
             CONFIG_AETHER_SENTINEL_UART_RX_GPIO,
             CONFIG_AETHER_SENTINEL_UART_BAUD);
}
