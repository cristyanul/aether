// sdr_cfo.c — Gapless 40 MS/s captures at 2414 MHz, split into BLE 37 (-12 MHz) and 38 (+12 MHz).
//
// Sign convention: with esp_sdr_rx_i as real and esp_sdr_rx_q as imaginary part, a signal above the LO
// has a positive frequency (NoModem's cell scanner and sdr_spec.c read the words the same way).

#include "sdr_cfo.h"

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <esp_sdr/esp_sdr.h>

#define CFO_LO_MHZ  2414u
// Analog low-pass code for +/-16 MHz (vendor rx_bandwidth.h; the channels reach 12.6 MHz out). The
// automatic setting is whatever the PHY calibrated for a 20 MHz Wi-Fi channel.
#define CFO_LPF     16
#define HITS_MAX    4                    // per channel and window of 1.15 ms

_Static_assert(ESP_SDR_RX_SPAN_MAX == CFO_WIN_MAX * 10, "one span fills one window");
_Static_assert(2 * CFO_WIN_MAX * 2 * sizeof(int16_t) <= CFO_RING_WORDS * 4, "both channels fit a bank");

extern int32_t esp_sdr_fofs_khz;

// The heap has no room for the channels or the work area, so they live in the three DAC banks, which
// hold nothing else once a capture is down-converted: every other bank user runs in this task,
// between dwells.
static uint32_t   *s_ring;                       // bank 0, the capture bank
static int16_t    *s_ch37, *s_ch38;              // bank 1
static cfo_work_t *s_work;                       // bank 2
static volatile uint32_t s_window_ms, s_hits;    // written by the SDR task, read by the heartbeat task

int sdr_cfo_init(void)
{
    size_t words = 0;                            // the same for all three
    uint32_t *ring     = esp_sdr_tx_loop_buf(0, &words);
    uint32_t *channels = esp_sdr_tx_loop_buf(1, &words);
    uint32_t *work     = esp_sdr_tx_loop_buf(2, &words);
    if (!ring || !channels || !work) return -1;
    if (words < CFO_RING_WORDS || cfo_work_size() > words * sizeof(uint32_t)) return -1;
    s_ring = ring;
    s_ch37 = (int16_t *)channels;
    s_ch38 = s_ch37 + CFO_WIN_MAX * 2;
    s_work = (cfo_work_t *)work;
    return 0;
}

// Where the words lie, or a copy when they cross into another of the span's runs, which end anywhere.
static const uint32_t *read_span(const void *ctx, size_t from, size_t n, uint32_t *scratch)
{
    const struct esp_sdr_rx_span *span = ctx;
    size_t at = from;
    for (unsigned int s = 0; s < span->segs; s++) {
        if (at < span->seg[s].count) {
            if (at + n <= span->seg[s].count) return span->seg[s].words + at;
            break;
        }
        at -= span->seg[s].count;
    }
    esp_sdr_rx_span_copy(span, from, n, scratch);
    return scratch;
}

void sdr_cfo_dwell(uint32_t budget_ms, sdr_cfo_cb_t cb)
{
    static uint32_t rest_us;             // listened, not yet a whole millisecond
    static bool tuned;                   // the last tune to 2414 MHz succeeded
    if (!s_work) return;
    int64_t end = esp_timer_get_time() + (int64_t)budget_ms * 1000;

    // Every other user of the radio tunes elsewhere, so 2414 MHz still set means gain and filter are
    // ours too. Skipping the two retunes saves several milliseconds of each dwell. The driver records
    // the frequency even when tuning fails, hence the flag.
    if (!tuned || esp_sdr_get_freq() != CFO_LO_MHZ) {
        esp_sdr_fofs_khz = 0;
        tuned = esp_sdr_rx_set_gain(ESP_SDR_RX_GAIN_AUTO) == 0 && esp_sdr_rx_set_lpf(CFO_LPF) == 0 &&
                esp_sdr_set_freq(CFO_LO_MHZ) == 0;
        if (!tuned) {
            vTaskDelay(pdMS_TO_TICKS(budget_ms));                 // nothing to measure: wait it out
            return;
        }
    }
    int32_t lo_err = esp_sdr_get_lo_residual_hz();               // LO minus 2414 MHz
    int32_t xtal_ppb = esp_sdr_get_freq_corr_ppb();

    do {
        struct esp_sdr_rx_span span;
        if (esp_sdr_rx_capture_span_at(ESP_SDR_RATE_40MSPS, ESP_SDR_RX_SPAN_MAX, 0, 0, NULL, NULL,
                                       &span) != 0) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        // The span's first run is in bank 0. Its count can exceed what was asked for.
        size_t n = cfo_ddc_capture(read_span, &span, span.count, s_ring,
                                   (uint32_t)(span.seg[0].words - s_ring), s_ch37, s_ch38);
        rest_us += (uint32_t)(n / (CFO_FS_HZ / 1000000u));       // air time, not time spent here
        s_window_ms += rest_us / 1000u;
        rest_us %= 1000u;

        for (int c = 0; c < 2; c++) {
            cfo_hit_t hit[HITS_MAX];
            int found = cfo_scan_ble(c ? s_ch38 : s_ch37, n, (uint8_t)(37 + c), hit, HITS_MAX, s_work);
            s_hits += (uint32_t)found;
            for (int i = 0; i < found; i++) {
                hit[i].cfo_hz += cfo_rx_correction_hz(hit[i].channel, lo_err, xtal_ppb);
                if (cb) cb(&hit[i]);
            }
        }
    } while (esp_timer_get_time() < end);
}

void sdr_cfo_stats(uint32_t *window_ms, uint32_t *hits)
{
    *window_ms = s_window_ms;
    *hits = s_hits;
}
