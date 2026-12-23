// sdr_spec.c — Raw-I/Q 40 MS/s spectrum analyzer (spec_core) and wideband VTX / FHSS burst detector
// for the XIAO ESP32S3 SDR Sentinel.
//
// Levels are compared between sweeps and against fixed limits, so the receive gain is fixed: the driver
// offers the hardware AGC or a forced gain table index, and has no way to read back what the AGC chose.

#include "sdr_spec.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <esp_sdr/esp_sdr.h>
#include "sdr_os.h"
#include "spec_core.h"

extern int32_t esp_sdr_fofs_khz; /* reset kHz sub-offset before whole-MHz sweep */

#define CAPTURES    3           // of a whole bank, 16380 samples each, per sweep centre; cost at sweep()
#define OOB_N       4096        // one capture at each out-of-band spot
#define FHSS_N      512
#define SPEC_BINS   16          // 2400..2480 MHz, 5 MHz per bin
#define OCC_FACTOR  25.1f       // busy: 14 dB above the first capture's floor

// Gain table indices, not dB. That a higher index is more gain, and about 1 dB per step, is an assumption
// about Espressif's table, not measured on hardware. HI is used unless a capture clips, then LO.
#define GAIN_HI     60
#define GAIN_LO     30
#define GAIN_REF    40          // the driver's AGC_DEFAULT_INDEX: the index the dBm constant is meant for
#define GAIN_STEP_DB 1.0f
#define LPF_16MHZ   16          // +/-16 MHz (vendor rx_bandwidth.h), what each centre is used for

// Accumulator and averages, 1.8 KB: too large for the stack and static RAM is short, so they sit in DAC
// bank 1. The bursts here are captured into bank 0, and every other bank user runs in this task, between
// sweeps.
typedef struct {
    spec_acc_t acc;
    float      psd[SPEC_FFT_N];  // bin averages as at gain GAIN_REF
} scratch_t;
static scratch_t *s_scratch;     // set by sdr_spec_sweep before anything reads it

static int8_t pwr_to_dbm(float pwr)
{
    // Rough calibration mapping 10-bit ADC FFT power at gain GAIN_REF to -97..-20 dBm. An estimate, not
    // measured on hardware. -98 is left to mean "not captured": the C6 learns no floor from that.
    if (pwr < 1e-6f) pwr = 1e-6f;
    float db = 10.0f * log10f(pwr) - 96.0f;
    if (db < -97.0f) db = -97.0f;
    if (db > -20.0f) db = -20.0f;
    return (int8_t)lroundf(db);
}

// One burst, its words turned into int16 I,Q where they lie (the capture bank, ours until the next
// capture). NULL when it failed. *clipped: more than 1 sample in 256 at a rail.
static const int16_t *capture(size_t count, size_t *n, bool *clipped)
{
    struct esp_sdr_rx_burst burst = {0};
    if (esp_sdr_rx_capture_at(ESP_SDR_RATE_40MSPS, count, &burst, 0, 0, NULL) != 0) return NULL;
    if (!burst.words || burst.count < SPEC_FFT_N) return NULL;
    size_t rails = 0;
    for (size_t k = 0; k < burst.count; k++) {
        uint32_t w = burst.words[k];
        int i = esp_sdr_rx_i(w), q = esp_sdr_rx_q(w);
        rails += i <= -511 || i >= 511 || q <= -511 || q >= 511;
        burst.words[k] = (uint16_t)i | (uint32_t)(uint16_t)q << 16;
    }
    *n = burst.count;
    *clipped = rails > burst.count / 256;
    return (const int16_t *)burst.words;
}

// The accumulator's averages, brought to gain GAIN_REF, into s_scratch->psd. LO leakage at DC +-dc is
// replaced by what is next to it.
static void read_psd(int gain, int dc)
{
    float *psd = s_scratch->psd;
    float scale = powf(10.0f, (float)(GAIN_REF - gain) * GAIN_STEP_DB / 10.0f);
    for (int i = 0; i < SPEC_FFT_N; i++) psd[i] = spec_acc_avg(&s_scratch->acc, i) * scale;
    int mid = SPEC_FFT_N / 2;
    float edge = 0.5f * (psd[mid - dc - 1] + psd[mid + dc + 1]);
    for (int k = -dc; k <= dc; k++) psd[mid + k] = edge;
}

// `captures` bursts of `count` samples at center_mhz into s_scratch: averages in psd, occupancy in acc. The
// first burst sets the busy threshold, the later ones are judged. -1 when none came.
static int capture_center(uint32_t center_mhz, size_t count, int captures)
{
    esp_sdr_fofs_khz = 0;
    if (esp_sdr_set_freq(center_mhz) != 0) return -1;
    sdr_sleep_ms(2);

    spec_acc_t *acc = &s_scratch->acc;
    spec_acc_init(acc);
    int gain = GAIN_HI, got = 0;
    for (int c = 0; c < captures; c++) {
        size_t n = 0;
        bool clipped = false;
        const int16_t *iq = capture(count, &n, &clipped);
        if (!iq) continue;
        if (clipped && gain == GAIN_HI && esp_sdr_rx_set_gain(GAIN_LO) == 0) {
            gain = GAIN_LO;                  // the whole centre again: one accumulator, one gain
            spec_acc_init(acc);
            got = 0;
            c = -1;
            continue;
        }
        spec_acc_add(acc, iq, n);
        if (got++ == 0) spec_acc_set_thr(acc, OCC_FACTOR);
    }
    if (gain != GAIN_HI && esp_sdr_rx_set_gain(GAIN_HI) != 0) return -1;
    if (got == 0) return -1;
    read_psd(gain, 1);
    return 0;
}

static int cmp_i8(const void *a, const void *b)
{
    int8_t x = *(const int8_t *)a;
    int8_t y = *(const int8_t *)b;
    return (x > y) - (x < y);
}

// Time-spaced narrowband-hop ELRS / FHSS detector.
// Captures 6 bursts spaced 8 ms apart (48 ms total span, covering real 50–500 Hz
// ELRS hops) at 2440 MHz / 40 MS/s. Folds inner ±16 MHz into 16 x 2 MHz sub-bins
// (peak FFT bin per sub-bin) and requires a sharp narrowband spike (>= 18 dB above
// median floor and >= 12 dB above ±4 MHz shoulders, rejecting 20 MHz Wi-Fi) that
// hops across >= 3 distinct sub-bins.
static bool detect_elrs_fhss(sentinel_vtx_t *hit)
{
    if (!hit) return false;
    esp_sdr_fofs_khz = 0;
    if (esp_sdr_set_freq(2440) != 0) return false;
    sdr_sleep_ms(2);

    uint16_t hop_mask = 0;
    int8_t best_dbm = -98;
    uint16_t best_mhz = 2440;
    int gain = GAIN_HI;
    const float *psd = s_scratch->psd;

    for (int b = 0; b < 6; b++) {
        if (b > 0) sdr_sleep_ms(8);
        size_t n = 0;
        bool clipped = false;
        const int16_t *iq = capture(FHSS_N, &n, &clipped);
        // A transmitter this close stays close: low gain for the rest of the window.
        if (iq && clipped && gain == GAIN_HI && esp_sdr_rx_set_gain(GAIN_LO) == 0) {
            gain = GAIN_LO;
            iq = capture(FHSS_N, &n, &clipped);
        }
        if (!iq) continue;
        spec_acc_init(&s_scratch->acc);
        spec_acc_add(&s_scratch->acc, iq, n);
        read_psd(gain, 2);                   // suppresses LO leakage at DC ±2

        // Fold inner ±16 MHz (2424..2456 MHz) into 16 x 2 MHz sub-bins using peak power.
        float sub[16] = {0};
        float df = 40.0f / (float)SPEC_FFT_N;
        for (int i = 0; i < SPEC_FFT_N; i++) {
            float f = 2420.0f + ((float)i + 0.5f) * df;
            if (f < 2424.0f || f >= 2456.0f) continue;
            int bi = (int)((f - 2424.0f) / 2.0f);
            if (bi >= 0 && bi < 16 && psd[i] > sub[bi]) sub[bi] = psd[i];
        }

        int8_t db[16], sorted[16];
        for (int i = 0; i < 16; i++) {
            db[i] = pwr_to_dbm(sub[i]);
            sorted[i] = db[i];
        }
        qsort(sorted, 16, sizeof(int8_t), cmp_i8);
        int8_t floor_dbm = sorted[8];

        // Strongest sub-bin in 2..13 so ±4 MHz shoulders (pk-2, pk+2) are in bounds.
        int pk = 2;
        for (int i = 3; i <= 13; i++) {
            if (db[i] > db[pk]) pk = i;
        }
        if ((int)db[pk] >= (int)floor_dbm + 18 &&
            (int)db[pk] >= (int)db[pk - 2] + 12 &&
            (int)db[pk] >= (int)db[pk + 2] + 12) {
            hop_mask |= (uint16_t)(1u << pk);
            if (db[pk] > best_dbm) {
                best_dbm = db[pk];
                best_mhz = (uint16_t)(2425 + pk * 2);
            }
        }
    }

    if (gain != GAIN_HI) (void)esp_sdr_rx_set_gain(GAIN_HI);

    if (__builtin_popcount(hop_mask) >= 3) {
        hit->mhz      = best_mhz;
        hit->bw_mhz   = 2;
        hit->peak_dbm = best_dbm;
        hit->kind     = 3; // 3 = RC/FHSS (ELRS narrowband hop)
        return true;
    }
    return false;
}

// Cost of one sweep, estimated from instruction counts in QEMU (tools/s3_core_test.sh) at one per cycle and
// 240 MHz, not measured on hardware. spec_acc_add of 16380 samples: 3.75 million instructions, 4.43 with a
// threshold, so the 3 captures of a centre cost 12.6 million and the three centres 158 ms. Out-of-band 8 ms,
// FHSS 3 ms, turning the raw words into I,Q about 11 ms (counted from the loop), retunes and waits about
// 90 ms: about 270 ms a sweep, about 110 ms before. The float unit's stalls come on top; if the device
// needs more than 300 ms, lower CAPTURES to 2. With a sweep about every 3 s the S3 is away from listening
// about 8 % of the time, 3.5 % before.
static int sweep(sentinel_spec_t *spec, sentinel_vtx_t *vtx_out, int vtx_max, int *vtx_count)
{
    memset(spec, 0, sizeof(*spec));
    spec->center_mhz = 2440;
    spec->bw_mhz     = 80;
    spec->nbins      = SPEC_BINS;
    for (int i = 0; i < SPEC_BINS; i++) spec->bins[i] = -98;
    if (vtx_count) *vtx_count = 0;

    float bin_avg[SPEC_BINS] = {0};
    float bin_occ[SPEC_BINS] = {0};
    int   bin_cnt[SPEC_BINS] = {0};

    // Three overlapping 40 MS/s captures covering 2400..2480 MHz cleanly (±16 MHz useful each)
    static const uint32_t centers[3] = { 2415, 2442, 2468 };
    const float *psd = s_scratch->psd;

    for (int c = 0; c < 3; c++) {
        // A lost centre would read as a quiet band: no report at all.
        if (capture_center(centers[c], ESP_SDR_SAMPLES_MAX, CAPTURES) != 0) return -1;
        float f_start = (float)centers[c] - 20.0f;
        float df = 40.0f / (float)SPEC_FFT_N;
        for (int i = 0; i < SPEC_FFT_N; i++) {
            float f = f_start + ((float)i + 0.5f) * df;
            // Use inner ±16 MHz to avoid roll-off edges
            if (fabsf(f - (float)centers[c]) > 16.0f) continue;
            if (f < 2400.0f || f >= 2480.0f) continue;
            int bi = (int)((f - 2400.0f) / 5.0f);
            if (bi < 0 || bi >= SPEC_BINS) continue;
            bin_avg[bi] += psd[i];
            bin_occ[bi] += spec_acc_occupancy(&s_scratch->acc, i);
            bin_cnt[bi]++;
        }
    }

    int8_t sorted[SPEC_BINS];
    int8_t peak = -98;
    for (int i = 0; i < SPEC_BINS; i++) {
        float p = (bin_cnt[i] > 0) ? (bin_avg[i] / (float)bin_cnt[i]) : 0.0f;
        spec->bins[i] = pwr_to_dbm(p);
        sorted[i] = spec->bins[i];
        if (spec->bins[i] > peak) peak = spec->bins[i];
    }
    qsort(sorted, SPEC_BINS, sizeof(int8_t), cmp_i8);
    spec->peak_dbm  = peak;
    spec->floor_dbm = sorted[SPEC_BINS / 4]; // 25th percentile floor

    int found = 0;
    // Detect continuous wideband flat-top VTX / digital video:
    // >= 3 contiguous bins (>= 15 MHz) with avg >= floor + 20 dB AND busy at least 98 % of the time
    // (rejects bursty indoor Wi-Fi traffic while keeping real continuous FPV VTX).
    int run_start = -1, run_len = 0;
    for (int i = 0; i <= SPEC_BINS; i++) {
        bool hot = false;
        if (i < SPEC_BINS && bin_cnt[i] > 0) {
            hot = ((int)spec->bins[i] - (int)spec->floor_dbm >= 20) &&
                  (bin_occ[i] / (float)bin_cnt[i] >= 0.98f);
        }
        if (hot) {
            if (run_start < 0) run_start = i;
            run_len++;
        } else if (run_start >= 0) {
            if (run_len >= 3 && vtx_out && found < vtx_max) {
                int8_t rpeak = -98;
                for (int k = run_start; k < run_start + run_len; k++) {
                    if (spec->bins[k] > rpeak) rpeak = spec->bins[k];
                }
                vtx_out[found].mhz      = (uint16_t)(2400 + (run_start * 5) + (run_len * 5) / 2);
                vtx_out[found].bw_mhz   = (uint8_t)(run_len * 5);
                vtx_out[found].peak_dbm = rpeak;
                vtx_out[found].kind     = (run_len >= 4) ? 2 : 1; // 2=digital, 1=analog
                found++;
            }
            run_start = -1;
            run_len = 0;
        }
    }

    // Detect time-spaced narrowband-hop ELRS / FHSS (6 bursts x 8 ms = 48 ms window).
    if (vtx_out && found < vtx_max) {
        if (detect_elrs_fhss(&vtx_out[found])) {
            found++;
        }
    }

    // Out-of-band FPV spot checks: 2375 MHz (2.3 GHz) and 2505 MHz (2.5 GHz)
    static const uint32_t oob[2] = { 2375, 2505 };
    for (int k = 0; k < 2 && vtx_out && found < vtx_max; k++) {
        if (capture_center(oob[k], OOB_N, 1) != 0) continue;
        float psum = 0.0f;
        int pcnt = 0;
        for (int i = SPEC_FFT_N / 4; i < (3 * SPEC_FFT_N) / 4; i++) {
            psum += psd[i];
            pcnt++;
        }
        int8_t dbm = pwr_to_dbm(pcnt ? psum / (float)pcnt : 0.0f);
        if (dbm >= spec->floor_dbm + 20 && dbm >= -65) {
            vtx_out[found].mhz      = (uint16_t)oob[k];
            vtx_out[found].bw_mhz   = 20;
            vtx_out[found].peak_dbm = dbm;
            vtx_out[found].kind     = 1;
            found++;
        }
    }

    if (vtx_count) *vtx_count = found;
    return 0;
}

int sdr_spec_sweep(sentinel_spec_t *spec,
                   sentinel_vtx_t *vtx_out, int vtx_max, int *vtx_count)
{
    if (!spec) return -1;
    size_t words = 0;
    s_scratch = (scratch_t *)esp_sdr_tx_loop_buf(1, &words);
    if (!s_scratch || words * sizeof(uint32_t) < sizeof(*s_scratch)) return -1;

    int rc = -1;
    if (esp_sdr_rx_set_gain(GAIN_HI) == 0 && esp_sdr_rx_set_lpf(LPF_16MHZ) == 0) {
        rc = sweep(spec, vtx_out, vtx_max, vtx_count);
    } else {
        ESP_LOGE("sdr-spec", "gain index %d refused: no spectrum", GAIN_HI);
    }
    (void)esp_sdr_rx_set_lpf(ESP_SDR_RX_LPF_AUTO);
    (void)esp_sdr_rx_set_gain(ESP_SDR_RX_GAIN_AUTO);
    return rc;
}
