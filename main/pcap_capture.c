// pcap_capture.c — Mutex-guarded ESP-IDF owner of the rolling PCAPng ring.

#include "pcap_capture.h"
#include "pcap_ring.h"

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static SemaphoreHandle_t s_mtx;
static pcap_ring_t       s_ring;

void pcap_capture_init(void)
{
    if (s_mtx) return;
    s_mtx = xSemaphoreCreateMutex();
    pcap_ring_init(&s_ring);
}

void pcap_capture_push(const uint8_t *frame, uint16_t len)
{
    if (!s_mtx || !frame || len == 0) return;
    if (xSemaphoreTake(s_mtx, pdMS_TO_TICKS(5)) == pdTRUE) {
        pcap_ring_push(&s_ring, frame, len, (uint32_t)(esp_timer_get_time() / 1000));
        xSemaphoreGive(s_mtx);
    }
}

size_t pcap_capture_export(uint8_t *out, size_t max)
{
    if (!s_mtx || !out || max == 0) return 0;
    size_t n = 0;
    if (xSemaphoreTake(s_mtx, pdMS_TO_TICKS(100)) == pdTRUE) {
        n = pcap_ring_export(&s_ring, out, max);
        xSemaphoreGive(s_mtx);
    }
    return n;
}
