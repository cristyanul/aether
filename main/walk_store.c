// The glue between the detection tasks and the walk file. The producers only append to a buffer in RAM; a
// task of the lowest priority writes it out in blocks of 4 KB. While flash is erased or written, the cache is
// off: tasks and interrupts outside IRAM wait (ESP-IDF "Concurrency Constraints for Flash on SPI1").
#include "walk_store.h"
#include "events.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

#include "esp_littlefs.h"
#include "esp_log.h"
#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "aether-walk";

#define BLOCK      4096u
#define LOGS_MAX   65536u    // the two event logs, 32 KB each
#define FS_SLACK   16384u    // LittleFS writes a block anew before it frees the old one

static portMUX_TYPE  s_mux = portMUX_INITIALIZER_UNLOCKED;
static walk_pack_t   s_pack;
// Two blocks: one fills while the other is written.
static uint8_t       s_block[2][BLOCK];
static size_t        s_fill, s_full_len;
static int           s_cur;
static volatile bool s_full;      // s_block[!s_cur] waits for the writer
static volatile bool s_running, s_armed;
static volatile bool s_new, s_stop;   // asked of the writer
static uint32_t      s_written, s_dropped, s_session;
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
            write_block(s_block[s_cur ^ 1], s_full_len);
            s_full = false;
        }
        if (stop) {
            write_block(s_block[s_cur], s_fill);
            s_fill = 0;
            s_stop = false;
        }
    }
}

void walk_store_put(const walk_rec_t *r)
{
    if (!s_running) return;
    uint8_t rec[WALK_REC_MAX];
    // Addresses are scrambled here, before anything is stored. Only the detector task sends sightings, so
    // only it touches the thinning table.
    size_t n = walk_pack(&s_pack, r, rec, sizeof(rec));
    if (!n) return;
    bool wake = false;
    portENTER_CRITICAL(&s_mux);
    if (s_running) {
        if (s_fill + n > BLOCK && !s_full) {
            s_full_len = s_fill;
            s_full = true;
            s_cur ^= 1;
            s_fill = 0;
            wake = true;
        }
        if (s_fill + n <= BLOCK) {
            memcpy(s_block[s_cur] + s_fill, rec, n);
            s_fill += n;
        } else {
            s_dropped++;
        }
    }
    portEXIT_CRITICAL(&s_mux);
    if (wake) xTaskNotifyGive(s_task);
}

static void start(void)
{
    if (s_stop || s_full) return;   // the last one is still being written: the next turn tries again
    if (!s_task && xTaskCreate(writer, "aether_walk", 5120, NULL, 1, &s_task) != pdPASS) {
        s_task = NULL;
        s_armed = false;
        s_end = "error";
        return;
    }
    uint8_t salt[16];               // in RAM only, and new for each recording
    esp_fill_random(salt, sizeof(salt));
    walk_pack_init(&s_pack, salt);
    memset(salt, 0, sizeof(salt));
    s_fill = 0;
    s_written = WALK_HEADER_LEN;
    s_dropped = 0;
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
    portENTER_CRITICAL(&s_mux);
    s_running = false;
    portEXIT_CRITICAL(&s_mux);
    s_stop = true;
    xTaskNotifyGive(s_task);
    // The page may ask for the file at once.
    for (int i = 0; i < 150 && s_stop; i++) vTaskDelay(pdMS_TO_TICKS(20));
}

uint32_t walk_store_session(void) { return s_running ? s_session : 0; }

void walk_store_status(uint32_t *bytes, uint32_t *dropped, bool *armed, bool *running)
{
    *running = s_running;
    *armed = s_armed;
    *dropped = s_dropped;
    *bytes = s_running ? s_written + (uint32_t)s_fill : (uint32_t)file_size(WALK_PATH);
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
