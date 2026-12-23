#include "jam_detect.h"
#include "window_hold.h"
#include "config.h"
#include "sniff_wifi.h"
#include "decoys_154.h"
#include "events.h"
#include "remote_alert.h"
#include "airtime_arb.h"
#include "detector.h"
#include "sentinel_uart.h"
#include "world_sensor.h"
#include "walk_store.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "nvs.h"
#include <string.h>

static const char *TAG = "aether-jam";
#define SAFE_WINDOW_MS 180000u
#define JAM_NS  "aether-jam"
#define LOG_KEY "jlog"
#define BOOT_KEY "jboot"
#define JLOG_CAP 16
// After a pause, the seconds of samples a standing alarm gets before it is judged again: energy alone
// needs 60 hot seconds to show a jam (jam_core.c), with decoding 12.
#define JAM_RESUME_SECS 60

static jam_state_t       s_state;
static SemaphoreHandle_t s_lock;
static volatile bool     s_wifi_trip;   // mirror for the lock-free ED cadence reader
static volatile bool     s_paused;

typedef struct { uint8_t count; uint8_t head; jam_event_t e[JLOG_CAP]; } jlog_t;
static jlog_t   s_log;
static uint16_t s_boot;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static void journal_load(void)
{
    nvs_handle_t h;
    if (nvs_open(JAM_NS, NVS_READWRITE, &h) != ESP_OK) return;
    size_t sz = sizeof(s_log);
    if (nvs_get_blob(h, LOG_KEY, &s_log, &sz) != ESP_OK || sz != sizeof(s_log)) memset(&s_log, 0, sizeof(s_log));
    s_boot = 0; nvs_get_u16(h, BOOT_KEY, &s_boot); s_boot++;
    nvs_set_u16(h, BOOT_KEY, s_boot); nvs_commit(h); nvs_close(h);
}

static void journal_append(const jam_status_t *st, uint32_t uptime_ms)
{
    jam_event_t *e = &s_log.e[s_log.head];
    memset(e, 0, sizeof(*e));
    e->boot = s_boot; e->uptime_min = (uint16_t)(uptime_ms / 60000u);
    e->band = st->band; e->peak_energy = st->peak_energy;
    e->peak_rate = st->peak_rate; e->duration_s = st->duration_s;
    s_log.head = (uint8_t)((s_log.head + 1) % JLOG_CAP);
    if (s_log.count < JLOG_CAP) s_log.count++;
    nvs_handle_t h;
    if (nvs_open(JAM_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, LOG_KEY, &s_log, sizeof(s_log)); nvs_commit(h); nvs_close(h);
    }
}

// A new walk recording starts from what the analyzer holds. Called under s_lock, before anything is fed.
static void walk_begin(uint32_t t)
{
    static uint32_t seen;
    uint32_t walk = walk_store_session();
    if (walk && walk != seen) {
        walk_snapshot_jam(&s_state, t, walk_store_put);
        seen = walk;
    }
}

bool jam_detect_wifi_trip(void) { return s_wifi_trip; }
void jam_detect_set_paused(bool paused) { s_paused = paused; }

bool jam_detect_learning(void)
{
    if (!s_lock || xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) != pdTRUE) return false;
    // Also over when its time ran out while detection was off and no tick closed it.
    bool learning = s_state.learning && (int32_t)(s_state.learn_until_ms - now_ms()) > 0;
    xSemaphoreGive(s_lock);
    return learning;
}

void jam_detect_feed_sdr(const jam_sdr_sample_t *sample)
{
    if (!s_lock || !sample || !sample->valid) return;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        walk_rec_t r = { .type = WALK_JAM, .t_ms = now_ms(), .d.jam = { .kind = WALK_JAM_SWEEP, .sdr = *sample } };
        walk_begin(r.t_ms);
        jam_feed_sdr(&s_state, sample, r.t_ms);
        walk_store_put(&r);
        xSemaphoreGive(s_lock);
    }
}

bool jam_detect_alert(void)
{
    if (!s_lock) return false;
    bool a = false;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) { a = jam_active(&s_state); xSemaphoreGive(s_lock); }
    return a;
}

void jam_detect_get_status(jam_status_t *out)
{
    memset(out, 0, sizeof(*out));
    if (!s_lock) return;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) { jam_get_status(&s_state, out); xSemaphoreGive(s_lock); }
}

int jam_detect_journal(jam_event_t *out, int max)
{
    if (!s_lock) return 0;
    int n = 0;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        int cnt = s_log.count;
        for (int i = 0; i < cnt && n < max; i++) {
            int idx = (s_log.head - 1 - i + 2 * JLOG_CAP) % JLOG_CAP;
            out[n++] = s_log.e[idx];
        }
        xSemaphoreGive(s_lock);
    }
    return n;
}

// Start and end of an alarm, as a pair. `st` is the alarm's latest status.
static void log_verdict(jam_log_t *log, bool jammed, const jam_status_t *st, uint32_t t)
{
    jam_log_act_t act = jam_log_step(log, jammed, st->band, t);
    if (act == JAM_LOG_START) {
        // An alarm that never ends must be in the log too. Duration 0 marks the start.
        events_record_jam(st->band, st->peak_energy, st->peak_rate, 0);
        remote_alert_jam(st->band, st->peak_energy, st->peak_rate, 0);
    } else if (act == JAM_LOG_END) {
        // The end entry carries the episode's real peak energy/rate and duration
        // (at the rising edge duration is just 1 s).
        journal_append(st, t);
        events_record_jam(st->band, st->peak_energy, st->peak_rate, st->duration_s);
        // From here, so that no "ended" leaves without its "started". None when the user switched the
        // detection off: the jammer may still be on.
        if (config_get()->jam_detect_enabled) {
            remote_alert_jam(st->band, st->peak_energy, st->peak_rate, st->duration_s);
        }
    }
}

static void jam_task(void *arg)
{
    bool was_jammed = false;
    bool abnormal_logged = false;
    static jam_log_t log;
    jam_status_t episode_st = {0};   // latest status of the in-progress episode
    int resume_secs = 0;
    bool was_off = false;
    uint32_t last_ms = now_ms();
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        // Drained even while off, so nothing counted then reaches the first tick after it.
        jam_wifi_sample_t w; jam_ed_sample_t e;
        sniff_wifi_drain_health(&w);
        decoys_154_drain_ed(&e);

        uint32_t since_ms = last_ms;
        last_ms = now_ms();
        // Nothing is measured while paused: ten silent seconds would read, and be logged, as a jam that ended.
        if (s_paused) {
            if (xSemaphoreTake(s_lock, portMAX_DELAY) == pdTRUE) {
                if (s_state.learning) s_state.learn_until_ms = window_held(s_state.learn_until_ms, since_ms, last_ms);
                xSemaphoreGive(s_lock);
            }
            s_wifi_trip = false;
            resume_secs = JAM_RESUME_SECS;
            continue;
        }

        const aether_cfg_t *cfg = config_get();
        if (!cfg->jam_detect_enabled) {
            // Toggled off: no verdict stays on the UI/LED, and nothing fed meanwhile is kept.
            s_wifi_trip = false;
            was_jammed = false;
            was_off = true;
            log_verdict(&log, false, &episode_st, now_ms());
            if (xSemaphoreTake(s_lock, portMAX_DELAY) == pdTRUE) { jam_reset(&s_state); xSemaphoreGive(s_lock); }
            continue;
        }

        // The same gate the decoy engines transmit behind.
        airtime_budget_t ab = airtime_compute_posture((aether_posture_t)cfg->posture, cfg->airtime_adaptive,
                                                      was_jammed, detector_alert(), sentinel_lte_anomaly(),
                                                      world_sensor_drone_active());
        w.sent = ab.allow_tx && !ab.pause_nonessential_tx;

        if (xSemaphoreTake(s_lock, portMAX_DELAY) != pdTRUE) continue;
        uint32_t t = now_ms();
        // Switched on with no quiet level learned since the start: learn one now, or there is never one.
        if (was_off && s_state.learning) jam_begin_safe(&s_state, t, SAFE_WINDOW_MS);
        was_off = false;
        walk_begin(t);
        jam_feed_wifi(&s_state, &w, t);
        jam_feed_ed(&s_state, &e, t);
        bool held = resume_secs && jam_active(&s_state);
        if (held) {
            resume_secs--;
        } else {
            resume_secs = 0;
            jam_tick(&s_state, t);
        }
        walk_rec_t r = { .type = WALK_JAM, .t_ms = t,
                         .d.jam = { .kind = WALK_JAM_C6, .tick = !held, .wifi = w, .ed = e } };
        walk_store_put(&r);
        s_wifi_trip = jam_wifi_trip(&s_state);
        bool now_jammed = jam_active(&s_state);
        jam_status_t st; jam_get_status(&s_state, &st);
        xSemaphoreGive(s_lock);

        // Surface an untrustworthy baseline once. The heuristic still runs (the trip
        // tests clamp to a sane floor), but the operator should know it learned hot.
        if (st.abnormal && !abnormal_logged) {
            ESP_LOGW(TAG, "baseline learned under abnormal RF (possible jam at boot); using sane-floor fallback");
            abnormal_logged = true;
        }

        if (now_jammed) episode_st = st;   // track the live episode (max duration/peak)

        if (now_jammed && !was_jammed) {
            ESP_LOGW(TAG, "JAMMING detected: band=%u ED_peak=%ddBm wifi_rate=%u/s",
                     st.band, st.peak_energy, st.peak_rate);
        } else if (!now_jammed && was_jammed) {
            ESP_LOGW(TAG, "jamming cleared (band=%u ED_peak=%ddBm wifi_rate=%u/s dur=%us)",
                     episode_st.band, episode_st.peak_energy, episode_st.peak_rate, episode_st.duration_s);
        }
        log_verdict(&log, now_jammed, &episode_st, t);
        was_jammed = now_jammed;
    }
}

void jam_detect_start(void)
{
    if (s_lock) return;
    jam_init(&s_state);
    journal_load();
    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) { ESP_LOGE(TAG, "alloc failed"); return; }
    jam_begin_safe(&s_state, now_ms(), SAFE_WINDOW_MS);
    xTaskCreate(jam_task, "aether_jam", 4096, NULL, 4, NULL);
    ESP_LOGW(TAG, "jam detection started (learning %lus)", (unsigned long)(SAFE_WINDOW_MS / 1000));
}
