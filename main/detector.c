#include "detector.h"
#include "window_hold.h"
#include "config.h"
#include "swarm.h"
#include "events.h"
#include "remote_alert.h"
#include "walk_store.h"
#include "finder.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "nvs.h"
#include <stdlib.h>
#include <string.h>

static const char *TAG = "aether-detect";
static volatile bool s_paused;   // the web page is open

#define SAFE_WINDOW_MS   180000u   // 3 min learning window (boot + on demand)

#define DET_NS    "aether-det"
#define DET_KEY   "allow2"   // dc_allow_ent_t[]
#define OLD_KEY   "allow"    // 6-byte MACs, imported once

static dc_state_t       s_state;
static QueueHandle_t    s_queue;
static SemaphoreHandle_t s_lock;   // guards s_state and s_log for UI reads
static SemaphoreHandle_t s_save;   // one writer of the trust list at a time; taken before s_lock

// Reads the whole blob whatever its size, so a damaged list is not dropped whole.
static esp_err_t allow_read(nvs_handle_t h, const char *key, size_t stride)
{
    size_t sz = 0;
    esp_err_t err = nvs_get_blob(h, key, NULL, &sz);
    if (err != ESP_OK) return err;
    uint8_t *buf = malloc(sz ? sz : 1);
    if (!buf) return ESP_ERR_NO_MEM;
    err = nvs_get_blob(h, key, buf, &sz);
    if (err == ESP_OK) dc_allow_load(&s_state, buf, sz, stride);
    free(buf);
    return err;
}

// Never under s_lock: a flash write takes long. s_save keeps an older copy from being written last.
static bool allow_save(void)
{
    dc_allow_ent_t list[DC_ALLOW_MAX];
    xSemaphoreTake(s_save, portMAX_DELAY);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    size_t n = (size_t)s_state.nallow * sizeof(list[0]);
    memcpy(list, s_state.allow, n);
    xSemaphoreGive(s_lock);
    nvs_handle_t h;
    esp_err_t err = nvs_open(DET_NS, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_blob(h, DET_KEY, list, n);
        if (err == ESP_OK) err = nvs_commit(h);
        nvs_close(h);
    }
    xSemaphoreGive(s_save);
    if (err != ESP_OK) ESP_LOGE(TAG, "trust list not saved: %s", esp_err_to_name(err));
    return err == ESP_OK;
}

static void allow_load(void)
{
    nvs_handle_t h;
    if (nvs_open(DET_NS, NVS_READWRITE, &h) != ESP_OK) return;
    // The old key counts only while the new one does not exist, so a power cut
    // before the erase cannot bring removed entries back.
    esp_err_t err = allow_read(h, DET_KEY, sizeof(dc_allow_ent_t));
    if (err == ESP_ERR_NVS_NOT_FOUND && allow_read(h, OLD_KEY, 6) == ESP_OK && allow_save()) {
        err = ESP_OK;
    }
    // Retried every boot: removed addresses must not stay in flash after a power
    // cut or a failed erase. Erasing an absent key writes nothing.
    if (err == ESP_OK && nvs_erase_key(h, OLD_KEY) == ESP_OK) nvs_commit(h);
    nvs_close(h);
}

// ---- threat journal: a persisted ring buffer of confirmed followers ----
#define LOG_CAP  24
#define LOG_KEY  "log"
#define BOOT_KEY "boot"
typedef struct { uint8_t count; uint8_t head; threat_log_t e[LOG_CAP]; } log_blob_t;
static log_blob_t s_log;
static uint16_t   s_boot;

// Load the journal and bump the boot counter (orders events across reboots).
static void journal_load(void)
{
    nvs_handle_t h;
    if (nvs_open(DET_NS, NVS_READWRITE, &h) != ESP_OK) return;
    size_t sz = sizeof(s_log);
    if (nvs_get_blob(h, LOG_KEY, &s_log, &sz) != ESP_OK || sz != sizeof(s_log)) {
        memset(&s_log, 0, sizeof(s_log));
    }
    s_boot = 0;
    nvs_get_u16(h, BOOT_KEY, &s_boot);
    s_boot++;
    nvs_set_u16(h, BOOT_KEY, s_boot);
    nvs_commit(h);
    nvs_close(h);
}

// Append a confirmed follower to the ring. Under s_lock; journal_save writes it.
static void journal_append(const dc_threat_t *t, uint32_t uptime_ms)
{
    threat_log_t *e = &s_log.e[s_log.head];
    memset(e, 0, sizeof(*e));
    e->boot       = s_boot;
    e->uptime_min = (uint16_t)(uptime_ms / 60000u);
    e->kind       = t->tracker_kind;
    memcpy(e->id, t->id, 6);
    e->rssi       = t->rssi;
    e->minutes    = t->minutes;
    e->scenes     = t->scenes;
    s_log.head = (uint8_t)((s_log.head + 1) % LOG_CAP);
    if (s_log.count < LOG_CAP) s_log.count++;
}

// Without s_lock: only the detector task changes s_log, and only it calls this.
static void journal_save(void)
{
    nvs_handle_t h;
    if (nvs_open(DET_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, LOG_KEY, &s_log, sizeof(s_log));
        nvs_commit(h);
        nvs_close(h);
    }
}

// The access points around. Its own lock: beacons come from the Wi-Fi task, which must not wait for s_lock.
static place_state_t s_place;
static portMUX_TYPE  s_place_mux = portMUX_INITIALIZER_UNLOCKED;

void detector_report_ap(const uint8_t bssid[6], int8_t rssi)
{
    taskENTER_CRITICAL(&s_place_mux);
    place_heard(&s_place, bssid, rssi);
    taskEXIT_CRITICAL(&s_place_mux);
}

void detector_wifi_busy(void)
{
    taskENTER_CRITICAL(&s_place_mux);
    place_spoil(&s_place);
    taskEXIT_CRITICAL(&s_place_mux);
}

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

// The walk recording gets what the core got, with the core's time. Called under s_lock, right after.
static void walk_mark(walk_type_t type, uint32_t t)
{
    walk_rec_t r = { .type = (uint8_t)type, .t_ms = t };
    walk_store_put(&r);
}

void detector_report_sighting(const dc_sighting_t *s)
{
    if (s_queue) xQueueSend(s_queue, s, 0);
}

void detector_hint_macro_move(void)
{
    if (!s_lock) return;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        dc_hint_macro_move(&s_state);
        walk_mark(WALK_MOVE, now_ms());
        xSemaphoreGive(s_lock);
    }
}

// Called with the lock held, when an address was found to go on under a new one.
static void follow_search(void)
{
    uint32_t silent_s;
    find_t f = finder_get(&silent_s);
    const dc_dev_t *d = f.mode == FIND_RUNNING ? dc_find(&s_state, f.id) : NULL;
    if (!d || d->radio != f.radio || !d->heir) return;
    while (d->heir) d = &s_state.dev[d->heir - 1];
    finder_moved(d->id);
}

void detector_report_cfo(dc_radio_t radio, const uint8_t id[6], int32_t cfo_hz, uint16_t sigma_hz)
{
    if (!s_lock || !id) return;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        uint32_t t = now_ms();
        bool linked = dc_ingest_cfo(&s_state, radio, id, cfo_hz, sigma_hz, t);
        // The record holds what the core holds now; an address it does not know changed nothing.
        const dc_dev_t *d = dc_find(&s_state, id);
        if (d && d->radio == (uint8_t)radio) {
            walk_rec_t r = { .type = WALK_CFO, .t_ms = t,
                             .d.cfo = { .radio = (uint8_t)radio, .cfo_hz = d->cfo_hz,
                                        .sigma_hz = d->cfo_sigma_hz, .linked = linked } };
            memcpy(r.d.cfo.id, id, 6);
            walk_store_put(&r);
        }
        if (linked) follow_search();
        xSemaphoreGive(s_lock);
    }
}

bool detector_ring_target(const uint8_t id[6], bool *random_addr)
{
    if (!s_lock || xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) != pdTRUE) return false;
    const dc_dev_t *d = dc_find(&s_state, id);
    bool ok = d && dc_can_ring(d->radio, d->tracker_kind, d->separated);
    if (ok) *random_addr = d->random_addr;
    xSemaphoreGive(s_lock);
    return ok;
}

void detector_shift_cfo(int32_t delta_ppb)
{
    // Waits as long as it takes: a lost shift would leave every stored offset wrong.
    if (!s_lock || xSemaphoreTake(s_lock, portMAX_DELAY) != pdTRUE) return;
    dc_shift_cfo(&s_state, delta_ppb);
    walk_rec_t r = { .type = WALK_SHIFT, .t_ms = now_ms(), .d.shift_ppb = delta_ppb };
    walk_store_put(&r);
    xSemaphoreGive(s_lock);
}

int detector_threats(dc_threat_t *out, int max)
{
    if (!s_lock) return 0;
    int n = 0;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        n = dc_threats(&s_state, out, max);
        xSemaphoreGive(s_lock);
    }
    return n;
}

int detector_radar(dc_radar_t *out, int max)
{
    if (!s_lock) return 0;
    int n = 0;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        n = dc_radar(&s_state, out, max);
        xSemaphoreGive(s_lock);
    }
    return n;
}

int detector_allowlist(uint8_t (*out)[6], int max)
{
    if (!s_lock) return 0;
    int n = 0;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        n = dc_allowlist(&s_state, out, max);
        xSemaphoreGive(s_lock);
    }
    return n;
}

int detector_kind_alerts(dc_kind_alert_t *out, int max)
{
    if (!s_lock) return 0;
    int n = 0;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        n = dc_kind_alerts(&s_state, out, max);
        xSemaphoreGive(s_lock);
    }
    return n;
}

int detector_threatlog(threat_log_t *out, int max)
{
    if (!s_lock) return 0;
    int n = 0;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        int cnt = s_log.count;
        for (int i = 0; i < cnt && n < max; i++) {
            int idx = (s_log.head - 1 - i + 2 * LOG_CAP) % LOG_CAP; // newest-first
            out[n++] = s_log.e[idx];
        }
        xSemaphoreGive(s_lock);
    }
    return n;
}

bool detector_alert(void)
{
    if (!s_lock) return false;
    bool a = false;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        // Local threat OR a live peer report — the latter makes the alert fire
        // swarm-wide so one node's detection lights every node.
        a = (dc_threat_count(&s_state) > 0) || (s_state.npeer > 0);
        xSemaphoreGive(s_lock);
    }
    return a;
}

uint32_t detector_threat_count(void)
{
    if (!s_lock) return 0;
    uint32_t n = 0;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        n = dc_threat_count(&s_state);
        xSemaphoreGive(s_lock);
    }
    return n;
}

uint32_t detector_unreported(void) { return s_state.unreported; }

dc_allow_result_t detector_allow(const uint8_t id[6], bool on)
{
    if (!s_lock || xSemaphoreTake(s_lock, portMAX_DELAY) != pdTRUE) return DC_ALLOW_NOT_SAVED;
    dc_allow_result_t r = dc_allow(&s_state, id, on);
    xSemaphoreGive(s_lock);
    // SESSION and FULL leave the stored list as it was.
    if (r == DC_ALLOW_OK && !allow_save()) r = DC_ALLOW_NOT_SAVED;
    return r;
}

void detector_begin_safe(void)
{
    if (!s_lock) return;
    if (xSemaphoreTake(s_lock, portMAX_DELAY) == pdTRUE) {
        dc_begin_safe(&s_state, now_ms(), SAFE_WINDOW_MS, true);
        xSemaphoreGive(s_lock);
    }
}

void detector_set_paused(bool paused) { s_paused = paused; }

uint32_t detector_learn_left_s(bool *keep)
{
    *keep = false;
    if (!config_get()->detect_enabled) return 0;   // nothing is learned while it is off
    if (!s_lock || xSemaphoreTake(s_lock, portMAX_DELAY) != pdTRUE) return 0;
    int32_t left = (int32_t)(s_state.safe_until_ms - now_ms());
    *keep = s_state.safe_keep;
    xSemaphoreGive(s_lock);
    return left > 0 ? ((uint32_t)left + 999u) / 1000u : 0;
}

static void detector_task(void *arg)
{
    dc_sighting_t sg;
    static uint8_t kind_reported[DC_TRK_COUNT] = {0};   // kind-alert rising-edge guard
    uint32_t last_ms = now_ms();
    uint32_t walk_seen = 0;
    for (;;) {
        // Wait up to 1s for a sighting; either way fall through to scene/score.
        bool got = (xQueueReceive(s_queue, &sg, pdMS_TO_TICKS(1000)) == pdTRUE);
        if (xSemaphoreTake(s_lock, portMAX_DELAY) != pdTRUE) continue;
        uint32_t t = now_ms();
        if (s_paused) {
            detector_wifi_busy();
            s_state.safe_until_ms = window_held(s_state.safe_until_ms, last_ms, t);
        }
        last_ms = t;
        uint32_t walk = walk_store_session();
        if (walk && walk != walk_seen) {   // a new recording starts from what the core holds
            walk_snapshot_det(&s_state, t, walk_store_put);
            walk_seen = walk;
        }
        if (got) {
            dc_ingest(&s_state, &sg, t);
            walk_rec_t r = { .type = WALK_SIGHTING, .t_ms = t, .d.sight = sg };
            walk_store_put(&r);
        }

        // Swarm: ingest peer threat reports so they corroborate local sightings.
        swarm_threat_t pt;
        while (swarm_receive_threat(&pt)) {
            dc_ingest_peer(&s_state, pt.id, pt.tracker_kind, pt.fp, pt.rssi, t);
            walk_rec_t r = { .type = WALK_PEER, .t_ms = t,
                             .d.sight = { .tracker_kind = pt.tracker_kind, .fp = pt.fp, .rssi = pt.rssi } };
            memcpy(r.d.sight.id, pt.id, 6);
            walk_store_put(&r);
        }

        bool scene_due = dc_due_scene(&s_state, t);
        if (scene_due) {
            taskENTER_CRITICAL(&s_place_mux);
            place_t place = place_judge(&s_place);
            place_next(&s_place, place == PLACE_NEW || s_state.macro_move_hint);
            taskEXIT_CRITICAL(&s_place_mux);
            dc_hint_place(&s_state, place);
            dc_scene_tick(&s_state, t);
            walk_rec_t r = { .type = WALK_SCENE, .t_ms = t, .d.place = (uint8_t)place };
            walk_store_put(&r);
        }
        dc_score(&s_state, t);

        dc_threat_t rep[DC_REPORT_BURST];
        int nrep = dc_report(&s_state, t, rep, DC_REPORT_BURST);
        for (int i = 0; i < nrep; i++) journal_append(&rep[i], t);
        dc_kind_alert_t ka[DC_TRK_COUNT];
        int nka = dc_kind_alerts(&s_state, ka, DC_TRK_COUNT);
        // "I'm safe" grows the allowlist in RAM; persist it so the learned home
        // baseline survives a reboot or reflash. Only on the scene tick: in a crowd
        // the list changes on almost every sighting, and each save is a flash write.
        // The tick after the window closes catches the rest.
        bool learned = scene_due && s_state.allow_learned;
        if (learned) s_state.allow_learned = false;
        xSemaphoreGive(s_lock);

        // The flash writes and messages, with the lock free.
        if (nrep) journal_save();
        for (int i = 0; i < nrep; i++) {
            events_record_follower(rep[i].radio, rep[i].tracker_kind, rep[i].rssi, rep[i].minutes);
            remote_alert_follower(&rep[i]);
            // Loop guard: never re-broadcast a threat a peer reported.
            if (!rep[i].from_peer) {
                swarm_threat_t out = {0};
                memcpy(out.id, rep[i].id, 6);
                out.tracker_kind = rep[i].tracker_kind;
                out.rssi = rep[i].rssi;
                out.fp = rep[i].fp;
                swarm_broadcast_threat(&out);
            }
        }

        // Kind-level tracker alerts (rotation-proof): record each on its rising
        // edge (first raise), not every scoring tick.
        uint8_t kflag[DC_TRK_COUNT];
        memset(kflag, 0, sizeof(kflag));
        for (int i = 0; i < nka; i++) {
            uint8_t k = ka[i].kind;
            if (k < DC_TRK_COUNT) {
                kflag[k] = 1;
                if (!kind_reported[k])
                    events_record_kind_alert(k, ka[i].present, ka[i].baseline);
            }
        }
        memcpy(kind_reported, kflag, sizeof(kind_reported));

        if (learned) allow_save();
    }
}

void detector_start(void)
{
    if (s_queue) return;
    dc_init(&s_state);
    s_save = xSemaphoreCreateMutex();
    s_lock = xSemaphoreCreateMutex();
    if (!s_save || !s_lock) {   // neither: every other call checks s_lock alone
        if (s_save) vSemaphoreDelete(s_save);
        if (s_lock) vSemaphoreDelete(s_lock);
        s_save = s_lock = NULL;
        ESP_LOGE(TAG, "alloc failed");
        return;
    }
    allow_load();
    journal_load();
    s_queue = xQueueCreate(32, sizeof(dc_sighting_t));
    if (!s_queue) { ESP_LOGE(TAG, "alloc failed"); return; }
    s_state.scene_started_ms = now_ms();
    dc_begin_safe(&s_state, now_ms(), SAFE_WINDOW_MS, false); // learn at boot, for this session only
    xTaskCreate(detector_task, "aether_det", 5120, NULL, 4, NULL);
    ESP_LOGW(TAG, "follower detection started (learning %lus)",
             (unsigned long)(SAFE_WINDOW_MS / 1000));
}
