// The glue between the detection tasks and the walk file. The producers only pack into a block in RAM; a
// task of the lowest priority writes it out in blocks of 4 KB. While flash is erased or written, the cache is
// off: tasks and interrupts outside IRAM wait (ESP-IDF "Concurrency Constraints for Flash on SPI1").
#include "walk_store.h"
#include "events.h"
#include "remote_alert.h"   // TLS_MIN_FREE, remote_alert_ready

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#include "esp_heap_caps.h"
#include "esp_littlefs.h"
#include "esp_log.h"
#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "aether-walk";

#define LOGS_MAX   65536u    // the two event logs, 32 KB each
#define JOIN_FREE  16384u    // always left free, for joining a Wi-Fi among others; not measured on hardware
#define FS_SLACK   16384u    // LittleFS writes a block anew before it frees the old one

// Only while a recording runs: the packer with its numbers, and two blocks, one filling while the other is
// written. About 35 KB of heap with 512 numbers, 22 KB with 256.
typedef struct {
    walk_pack_t pack;
    uint8_t block[2][WALK_BLOCK_LEN];
    walk_slot_t slot[];
} mem_t;

// One lock over numbering, encoding and storing, so that records stand in the order their numbers were given.
static SemaphoreHandle_t s_lock;
static mem_t         *s_mem;
static uint8_t       *volatile s_full;    // a block that waits for the writer
static volatile bool s_running, s_armed;
static volatile bool s_new, s_stop;       // asked of the writer
static uint32_t      s_written, s_busy, s_dropped, s_session;
static const char   *volatile s_end = "";
static TaskHandle_t  s_task;

static size_t file_size(const char *path)
{
    struct stat st;
    return stat(path, &st) == 0 ? (size_t)st.st_size : 0;
}

static void finish(const char *why)
{
    s_running = false;
    s_end = why;
    ESP_LOGW(TAG, "recording ended: %s", why);
}

static bool write_file(const void *p, size_t n, const char *mode)
{
    FILE *f = fopen(WALK_PATH, mode);
    if (!f) return false;
    bool ok = fwrite(p, 1, n, f) == n;
    if (fclose(f) != 0) ok = false;   // the close is what LittleFS commits
    return ok;
}

// Appends one block of whole records, so that the file is valid wherever it ends.
static void write_block(const uint8_t *p, size_t n)
{
    if (!n || s_end[0]) return;
    size_t total = 0, used = 0;
    if (esp_littlefs_info("ui", &total, &used) != ESP_OK) {
        finish("error");
        return;
    }
    // The recording gives way, not the event logs: what they may still grow by stays free.
    size_t logs = file_size(EVENTS_JSONL_PATH) + file_size(EVENTS_AIR_JSONL_PATH);
    size_t keep = (logs < LOGS_MAX ? LOGS_MAX - logs : 0) + FS_SLACK;
    if (s_written + n > WALK_LIMIT || total - used < keep + n) finish("full");
    else if (!write_file(p, n, "ab")) finish("error");
    else s_written += (uint32_t)n;
}

// Called with the lock held, by the packer.
static uint8_t *next_block(void *ctx, uint8_t *full)
{
    (void)ctx;
    if (s_full) return NULL;
    s_full = full;
    xTaskNotifyGive(s_task);
    return full == s_mem->block[0] ? s_mem->block[1] : s_mem->block[0];
}

// The salt and the addresses the numbers stand for go with the recording.
static void release(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_running = false;
    if (s_mem) {
        s_dropped = s_busy + s_mem->pack.dropped;
        size_t n = sizeof(*s_mem) + (size_t)s_mem->pack.nslot * sizeof(walk_slot_t);
        explicit_bzero(s_mem, n);
        free(s_mem);
        s_mem = NULL;
    }
    s_full = NULL;
    xSemaphoreGive(s_lock);
}

static void writer(void *arg)
{
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        bool stop = s_stop;   // read first: nothing is added once it is set
        if (s_new) {
            static const uint8_t header[WALK_HEADER_LEN] = WALK_MAGIC;
            // "wb" replaces the recording before.
            if (!write_file(header, sizeof(header), "wb")) finish("error");
            s_new = false;
        }
        if (s_full) {
            write_block(s_full, WALK_BLOCK_LEN);
            s_full = NULL;
        }
        if (stop && s_mem) write_block(s_mem->pack.block, s_mem->pack.fill);
        if (stop || s_end[0]) release();
        if (stop) s_stop = false;
    }
}

void walk_store_put(const walk_rec_t *r)
{
    if (!s_running) return;
    // The lock is held for microseconds: a producer waits two ticks at most, and drops after that.
    if (xSemaphoreTake(s_lock, 2) != pdTRUE) {
        s_busy++;
        return;
    }
    // Addresses are scrambled in the packer, before anything goes into a block.
    if (s_running) walk_pack(&s_mem->pack, r);
    xSemaphoreGive(s_lock);
}

// The buffers for `slots` numbers, only if JOIN_FREE is left beside them. With an alert webhook in use an HTTPS
// alert must have room too: an alert matters more than a recording.
static mem_t *take_buffers(int slots)
{
    mem_t *m = malloc(sizeof(*m) + (size_t)slots * sizeof(walk_slot_t));
    bool web = remote_alert_ready();
    if (m && (heap_caps_get_free_size(MALLOC_CAP_8BIT) < JOIN_FREE + (web ? TLS_MIN_FREE : 0) ||
              (web && heap_caps_get_largest_free_block(MALLOC_CAP_8BIT) < TLS_MIN_BLOCK))) {
        free(m);
        m = NULL;
    }
    return m;
}

static void start(void)
{
    if (s_stop || s_mem) return;   // the last one is still being written: the next turn tries again
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    mem_t *m = NULL;
    int slots = WALK_SLOTS_MAX;
    // The task first: its stack is part of what a recording takes.
    if (s_lock && (s_task || xTaskCreate(writer, "aether_walk", 5120, NULL, 1, &s_task) == pdPASS)) {
        m = take_buffers(slots);
        if (!m) m = take_buffers(slots /= 2);
    }
    if (!m) {
        s_armed = false;
        s_end = "memory";
        return;
    }
    uint8_t salt[16];               // in RAM only, and new for each recording
    esp_fill_random(salt, sizeof(salt));
    walk_pack_init(&m->pack, salt, m->slot, slots, m->block[0], next_block, NULL);
    explicit_bzero(salt, sizeof(salt));
    s_mem = m;
    s_written = WALK_HEADER_LEN;
    s_busy = s_dropped = 0;
    s_end = "";
    s_session++;
    s_new = true;
    s_armed = false;
    s_running = true;
    xTaskNotifyGive(s_task);
    ESP_LOGW(TAG, "recording the walk");
}

void walk_store_arm(bool on) { s_armed = on; }

void walk_store_ui(bool open)
{
    if (!open) {
        if (s_armed) start();
        return;
    }
    if (!s_running) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_running) walk_pack_stop(&s_mem->pack);
    s_running = false;
    xSemaphoreGive(s_lock);
    s_stop = true;
    xTaskNotifyGive(s_task);
    // The page may ask for the file at once.
    for (int i = 0; i < 150 && s_stop; i++) vTaskDelay(pdMS_TO_TICKS(20));
}

uint32_t walk_store_session(void) { return s_running ? s_session : 0; }

void walk_store_status(uint32_t *bytes, uint32_t *dropped, bool *armed, bool *running)
{
    *armed = s_armed;
    *running = false;
    *dropped = s_dropped;
    *bytes = (uint32_t)file_size(WALK_PATH);
    if (!s_running) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_running) {
        *running = true;
        *dropped = s_busy + s_mem->pack.dropped;
        *bytes = s_written + (uint32_t)s_mem->pack.fill;
    }
    xSemaphoreGive(s_lock);
}

const char *walk_store_end(void) { return s_end; }

bool walk_store_delete(void)
{
    if (s_running || s_stop) return false;
    if (remove(WALK_PATH) != 0 && errno != ENOENT) return false;
    s_end = "";
    s_dropped = 0;
    return true;
}
