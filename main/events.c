// Firmware glue for the forensic event log: owns the pure event_log, persists it
// to NVS, and stamps each entry with the boot counter + uptime. Mirrors the
// journal shape in jam_detect.c / detector.c but generalized across features.
#include "events.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "nvs.h"
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

#define EVT_JSONL_PATH "/littlefs/events.jsonl"
#define EVT_JSONL_MAX  32768u

static void jsonl_append(const evlog_entry_t *e)
{
    struct stat st;
    if (stat("/littlefs", &st) != 0) return; // LittleFS not mounted yet
    const char *mode = "a";
    if (stat(EVT_JSONL_PATH, &st) == 0 && (size_t)st.st_size >= EVT_JSONL_MAX) {
        mode = "w"; // simple rotation at 32 KB
    }
    FILE *f = fopen(EVT_JSONL_PATH, mode);
    if (!f) return;
    fprintf(f, "{\"boot\":%u,\"uptime_min\":%u,\"kind\":%u",
            (unsigned)e->boot, (unsigned)e->uptime_min, (unsigned)e->kind);
    // A jam's start and end differ only in this: 0 marks the start.
    if (e->kind == EVLOG_JAM) fprintf(f, ",\"dur\":%u", (unsigned)e->d.jam.duration_s);
    fputs("}\n", f);
    fclose(f);
}

static const char *TAG = "aether-evt";
#define EVT_NS   "aether-evt"
#define LOG_KEY  "evlog"
#define BOOT_KEY "eboot"

static evlog_t           s_log;
static SemaphoreHandle_t s_lock;
static uint16_t          s_boot;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static void store_load(void)
{
    evlog_init(&s_log);
    nvs_handle_t h;
    if (nvs_open(EVT_NS, NVS_READWRITE, &h) != ESP_OK) return;
    size_t sz = sizeof(s_log);
    // A stored blob of a different size (older layout) is discarded, not trusted.
    if (nvs_get_blob(h, LOG_KEY, &s_log, &sz) != ESP_OK || sz != sizeof(s_log)) evlog_init(&s_log);
    s_boot = 0; nvs_get_u16(h, BOOT_KEY, &s_boot); s_boot++;
    nvs_set_u16(h, BOOT_KEY, s_boot); nvs_commit(h); nvs_close(h);
}

static void store_commit(void)
{
    nvs_handle_t h;
    if (nvs_open(EVT_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, LOG_KEY, &s_log, sizeof(s_log)); nvs_commit(h); nvs_close(h);
    }
}

// Stamp boot+uptime onto a caller-built entry, append, and persist. Producers are
// all edge-triggered (a jam clearing, a follower confirming), so this is a rare
// write, not a hot path.
static void record(const evlog_entry_t *tmpl)
{
    if (!s_lock) return;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(100)) != pdTRUE) return;
    evlog_entry_t e = *tmpl;
    e.boot       = s_boot;
    e.uptime_min = (uint16_t)(now_ms() / 60000u);
    evlog_append(&s_log, &e);
    store_commit();
    jsonl_append(&e);
    xSemaphoreGive(s_lock);
}

void events_start(void)
{
    if (s_lock) return;
    store_load();
    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) { ESP_LOGE(TAG, "alloc failed"); return; }
    evlog_entry_t e = {0}; e.kind = EVLOG_BOOT;
    record(&e);
    ESP_LOGW(TAG, "event log started (boot #%u, %d entries)", s_boot, evlog_count(&s_log));
}

void events_record_jam(uint8_t band, int8_t peak_energy, uint16_t peak_rate, uint16_t duration_s)
{
    evlog_entry_t e = {0};
    e.kind = EVLOG_JAM;
    e.d.jam.band = band; e.d.jam.peak_energy = peak_energy;
    e.d.jam.peak_rate = peak_rate; e.d.jam.duration_s = duration_s;
    record(&e);
}

void events_record_follower(uint8_t radio, uint8_t tracker_kind, int8_t rssi, uint16_t minutes)
{
    evlog_entry_t e = {0};
    e.kind = EVLOG_FOLLOWER;
    e.d.follower.radio = radio; e.d.follower.tracker_kind = tracker_kind;
    e.d.follower.rssi = rssi; e.d.follower.minutes = minutes;
    record(&e);
}

void events_record_kind_alert(uint8_t tracker_kind, uint8_t present, uint8_t baseline)
{
    evlog_entry_t e = {0};
    e.kind = EVLOG_KIND_ALERT;
    e.d.kind_alert.tracker_kind = tracker_kind;
    e.d.kind_alert.present = present; e.d.kind_alert.baseline = baseline;
    record(&e);
}

void events_record_cell_anomaly(uint8_t band, uint8_t flags, uint16_t pci, int16_t sig_x10)
{
    evlog_entry_t e = {0};
    e.kind = EVLOG_CELL_ANOMALY;
    e.d.cell.band = band; e.d.cell.flags = flags;
    e.d.cell.pci = pci;   e.d.cell.sig_x10 = sig_x10;
    record(&e);
}

void events_record_drone(uint8_t src, int8_t rssi, uint16_t freq_mhz)
{
    evlog_entry_t e = {0};
    e.kind = EVLOG_DRONE;
    e.d.drone.src = src; e.d.drone.rssi = rssi; e.d.drone.freq_mhz = freq_mhz;
    record(&e);
}

void events_record_rogue_ap(uint8_t channel, int8_t rssi, const char *ssid)
{
    evlog_entry_t e = {0};
    e.kind = EVLOG_ROGUE_AP;
    e.d.rogue_ap.channel = channel; e.d.rogue_ap.rssi = rssi;
    if (ssid) {
        strncpy(e.d.rogue_ap.ssid, ssid, sizeof(e.d.rogue_ap.ssid) - 1);
        e.d.rogue_ap.ssid[sizeof(e.d.rogue_ap.ssid) - 1] = '\0';
    }
    record(&e);
}

int events_read(evlog_entry_t *out, int max)
{
    if (!s_lock) return 0;
    int n = 0;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(100)) == pdTRUE) {
        n = evlog_read(&s_log, out, max);
        xSemaphoreGive(s_lock);
    }
    return n;
}
