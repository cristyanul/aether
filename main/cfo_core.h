// cfo_core.h — Pure-C BLE advertising receiver that measures each transmitter's carrier offset.
//
// Zero FreeRTOS / esp_* dependencies so it compiles and tests on the host and
// is shared directly between Aether (ESP32-C6) and sentinel_s3 (ESP32-S3).
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CFO_IN_HZ     40000000u   // raw capture rate, LO at 2414 MHz
#define CFO_FS_HZ     4000000u    // per-channel rate after down-conversion
#define CFO_WIN_MAX   4608u       // complex samples per channel (46080 raw)
#define CFO_DDC_GAIN  10          // cfo_ddc_words output amplitude over raw capture amplitude
#define CFO_AGG_SLOTS 64
#define CFO_REF_MHZ   2440u       // carrier that cfo_agg_add reports refer to

typedef struct {
    uint8_t  mac[6];      // most significant byte first
    int32_t  cfo_hz;      // transmitter minus receiver LO, before any LO correction; taken at the middle
                          // of the symbols used, which matters when the carrier drifts
    uint16_t sigma_hz;    // 1-sigma error predicted from the fit residual and length
    int8_t   rssi_dbm;
    uint8_t  channel;     // 37, 38 or 39
    bool     crc_ok;      // the whole PDU was inside the window and its CRC-24 matched
} cfo_hit_t;

// Channel 37 sits at -12 MHz and channel 38 at +12 MHz of a 2414 MHz LO. Down-converts n raw capture words
// (n a multiple of 10; I in bits 19:10, Q in bits 9:0, both signed 10-bit, other bits arbitrary) into n/10
// complex samples per channel, at CFO_DDC_GAIN. Keeps no state: callers pass 10-sample aligned blocks.
void cfo_ddc_words(const uint32_t *w, size_t n, int16_t *ch37_iq, int16_t *ch38_iq);
// The portable C form of cfo_ddc_words: the reference the S3's vector code must match bit for bit.
void cfo_ddc_words_c(const uint32_t *w, size_t n, int16_t *ch37_iq, int16_t *ch38_iq);

// cfo_ddc_words for an S3 capture whose memory is the only room left for the result. read() gives words
// [from, from + n) of the capture: where they lie, or copied into scratch (n words). ring is a CFO_RING_WORDS
// buffer that holds the capture's first run from index start; the output is collected there, 2 words for
// every 10 read, so the writing never catches up with the reading. ch37_iq and ch38_iq are written only
// after the last read, so they may lie over later runs. Uses at most 10 * CFO_WIN_MAX of count words and
// returns the complex samples written to each channel.
#define CFO_RING_WORDS 16384u
typedef const uint32_t *(*cfo_read_fn)(const void *ctx, size_t from, size_t n, uint32_t *scratch);
size_t cfo_ddc_capture(cfo_read_fn read, const void *ctx, size_t count, uint32_t *ring, uint32_t start,
                       int16_t *ch37_iq, int16_t *ch38_iq);

// What to add to an offset measured on channel 37 or 38 of cfo_ddc_words to make it relative to the true
// channel centre. lo_err_hz: LO minus 2414 MHz. xtal_ppb: crystal error, positive when fast. Retuning
// corrects the LO only: the 40 MS/s sample clock keeps the error, so the fixed 12 MHz mixers miss by
// 12 MHz * ppb, in opposite directions on the two channels.
int32_t cfo_rx_correction_hz(uint8_t channel, int32_t lo_err_hz, int32_t xtal_ppb);

typedef struct cfo_work cfo_work_t;           // scratch, about CFO_WIN_MAX floats per array; caller allocates once
size_t cfo_work_size(void);

// Finds every BLE advertising packet in a 4 MS/s window. Returns the number of hits written.
// iq: interleaved I,Q at CFO_DDC_GAIN (only rssi_dbm depends on the gain); at most CFO_WIN_MAX
// samples are read. The noise floor is taken from the window itself, so a window that one signal
// fills from end to end yields nothing.
int cfo_scan_ble(const int16_t *iq, size_t n, uint8_t channel, cfo_hit_t *out, int max, cfo_work_t *w);

// Averages what each device sent since its last report. Zeroed or cfo_agg_init'ed before use.
typedef struct {
    struct {
        uint8_t  mac[6];
        bool     used;
        uint32_t seen_ms, report_ms;
        float    sum_w, sum_wv;   // sum of 1/sigma^2 and of cfo/sigma^2, both at CFO_REF_MHZ
    } dev[CFO_AGG_SLOTS];
} cfo_agg_t;

void cfo_agg_init(cfo_agg_t *a);
// Inverse-variance average per MAC. Returns true and fills *out when this device should be reported:
// its first hit, then at most once per 5000 ms. When full, the device seen longest ago is replaced.
// A crystal offset is a fraction of the carrier, so cfo_hz and sigma_hz in *out are scaled to
// CFO_REF_MHZ. That makes values heard on different channels directly comparable.
bool cfo_agg_add(cfo_agg_t *a, const cfo_hit_t *h, uint32_t now_ms, cfo_hit_t *out);

#ifdef __cplusplus
}
#endif
