// sdr_spec.c — Raw-I/Q 40 MS/s Hann-windowed 128-pt radix-2 FFT spectrum analyzer
// and wideband VTX / FHSS burst detector for the XIAO ESP32S3 SDR Sentinel.

#include "sdr_spec.h"
#include "cfo_core.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <esp_sdr/esp_sdr.h>
#include "sdr_os.h"

extern int32_t esp_sdr_fofs_khz; /* reset kHz sub-offset before whole-MHz sweep */

#define FFT_N       128
#define NUM_BURSTS  4
#define CAPTURE_N   512   // >= ESP_SDR_SAMPLES_MIN (256), holds FFT_N easily
#define SPEC_BINS   16    // 2400..2480 MHz, 5 MHz per bin
#define PI_F        3.14159265358979323846f

static float s_hann[FFT_N];
static bool  s_hann_init = false;

static void init_hann(void)
{
    if (s_hann_init) return;
    for (int i = 0; i < FFT_N; i++) {
        s_hann[i] = 0.5f * (1.0f - cosf(2.0f * PI_F * (float)i / (float)(FFT_N - 1)));
    }
    s_hann_init = true;
}

// In-place radix-2 Cooley-Tukey FFT on FFT_N complex samples.
static void fft_128(float *re, float *im)
{
    // Bit-reversal permutation
    int j = 0;
    for (int i = 1; i < FFT_N; i++) {
        int bit = FFT_N >> 1;
        while (j & bit) {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if (i < j) {
            float tr = re[i]; re[i] = re[j]; re[j] = tr;
            float ti = im[i]; im[i] = im[j]; im[j] = ti;
        }
    }

    for (int len = 2; len <= FFT_N; len <<= 1) {
        float ang = -2.0f * PI_F / (float)len;
        float wlen_r = cosf(ang);
        float wlen_i = sinf(ang);
        int half = len >> 1;
        for (int i = 0; i < FFT_N; i += len) {
            float wr = 1.0f, wi = 0.0f;
            for (int k = 0; k < half; k++) {
                float ur = re[i + k];
                float ui = im[i + k];
                float vr = re[i + k + half] * wr - im[i + k + half] * wi;
                float vi = re[i + k + half] * wi + im[i + k + half] * wr;
                re[i + k]        = ur + vr;
                im[i + k]        = ui + vi;
                re[i + k + half] = ur - vr;
                im[i + k + half] = ui - vi;
                float nwr = wr * wlen_r - wi * wlen_i;
                wi = wr * wlen_i + wi * wlen_r;
                wr = nwr;
            }
        }
    }
}

static int8_t pwr_to_dbm(float pwr)
{
    // Rough calibration mapping normalized 10-bit ADC FFT power to -98..-20 dBm.
    if (pwr < 1e-6f) pwr = 1e-6f;
    float db = 10.0f * log10f(pwr) - 96.0f;
    if (db < -98.0f) db = -98.0f;
    if (db > -20.0f) db = -20.0f;
    return (int8_t)lroundf(db);
}

// Capture NUM_BURSTS at center_mhz (40 MS/s), compute averaged, min & peak FFT power (fftshifted).
static int capture_center_psd(uint32_t center_mhz, float avg_psd[FFT_N],
                              float min_psd[FFT_N], float max_psd[FFT_N])
{
    esp_sdr_fofs_khz = 0;
    if (esp_sdr_set_freq(center_mhz) != 0) return -1;
    sdr_sleep_ms(2);
    (void)esp_sdr_rx_set_gain(ESP_SDR_RX_GAIN_AUTO);
    (void)esp_sdr_rx_set_lpf(ESP_SDR_RX_LPF_AUTO);

    for (int i = 0; i < FFT_N; i++) {
        avg_psd[i] = 0.0f;
        min_psd[i] = 1e30f;
        max_psd[i] = 0.0f;
    }

    float re[FFT_N], im[FFT_N];
    int got = 0;

    for (int b = 0; b < NUM_BURSTS; b++) {
        struct esp_sdr_rx_burst burst = {0};
        if (esp_sdr_rx_capture_at(ESP_SDR_RATE_40MSPS, CAPTURE_N, &burst, 0, 0, NULL) != 0) {
            continue;
        }
        if (!burst.words || burst.count < FFT_N) continue;

        // Compute mean for DC removal
        float mi = 0.0f, mq = 0.0f;
        for (int i = 0; i < FFT_N; i++) {
            uint32_t w = burst.words[i];
            mi += (float)esp_sdr_rx_i(w);
            mq += (float)esp_sdr_rx_q(w);
        }
        mi /= (float)FFT_N;
        mq /= (float)FFT_N;

        for (int i = 0; i < FFT_N; i++) {
            uint32_t w = burst.words[i];
            re[i] = ((float)esp_sdr_rx_i(w) - mi) * s_hann[i];
            im[i] = ((float)esp_sdr_rx_q(w) - mq) * s_hann[i];
        }

        fft_128(re, im);

        // Store fftshifted power so index FFT_N/2 is DC
        for (int i = 0; i < FFT_N; i++) {
            int s = (i + FFT_N / 2) & (FFT_N - 1);
            float p = re[i] * re[i] + im[i] * im[i];
            avg_psd[s] += p;
            if (p < min_psd[s]) min_psd[s] = p;
            if (p > max_psd[s]) max_psd[s] = p;
        }
        got++;
    }

    if (got == 0) return -1;
    for (int i = 0; i < FFT_N; i++) avg_psd[i] /= (float)got;

    // Suppress LO leakage at DC +-1 by interpolating from neighbors
    int dc = FFT_N / 2;
    float edge = 0.5f * (avg_psd[dc - 2] + avg_psd[dc + 2]);
    float edge_min = 0.5f * (min_psd[dc - 2] + min_psd[dc + 2]);
    float edge_max = 0.5f * (max_psd[dc - 2] + max_psd[dc + 2]);
    for (int k = -1; k <= 1; k++) {
        avg_psd[dc + k] = edge;
        min_psd[dc + k] = edge_min;
        max_psd[dc + k] = edge_max;
    }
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
    (void)esp_sdr_rx_set_gain(ESP_SDR_RX_GAIN_AUTO);
    (void)esp_sdr_rx_set_lpf(ESP_SDR_RX_LPF_AUTO);

    uint16_t hop_mask = 0;
    int8_t best_dbm = -98;
    uint16_t best_mhz = 2440;
    float re[FFT_N], im[FFT_N], psd[FFT_N];

    for (int b = 0; b < 6; b++) {
        if (b > 0) sdr_sleep_ms(8);
        struct esp_sdr_rx_burst burst = {0};
        if (esp_sdr_rx_capture_at(ESP_SDR_RATE_40MSPS, CAPTURE_N, &burst, 0, 0, NULL) != 0) {
            continue;
        }
        if (!burst.words || burst.count < FFT_N) continue;

        float mi = 0.0f, mq = 0.0f;
        for (int i = 0; i < FFT_N; i++) {
            uint32_t w = burst.words[i];
            mi += (float)esp_sdr_rx_i(w);
            mq += (float)esp_sdr_rx_q(w);
        }
        mi /= (float)FFT_N;
        mq /= (float)FFT_N;

        for (int i = 0; i < FFT_N; i++) {
            uint32_t w = burst.words[i];
            re[i] = ((float)esp_sdr_rx_i(w) - mi) * s_hann[i];
            im[i] = ((float)esp_sdr_rx_q(w) - mq) * s_hann[i];
        }
        fft_128(re, im);

        for (int i = 0; i < FFT_N; i++) {
            int s = (i + FFT_N / 2) & (FFT_N - 1);
            psd[s] = re[i] * re[i] + im[i] * im[i];
        }
        // Suppress LO leakage at DC ±2
        int dc = FFT_N / 2;
        float edge = 0.5f * (psd[dc - 3] + psd[dc + 3]);
        for (int k = -2; k <= 2; k++) psd[dc + k] = edge;

        // Fold inner ±16 MHz (2424..2456 MHz) into 16 x 2 MHz sub-bins using peak power.
        float sub[16] = {0};
        float df = 40.0f / (float)FFT_N;
        for (int i = 0; i < FFT_N; i++) {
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

    if (__builtin_popcount(hop_mask) >= 3) {
        hit->mhz      = best_mhz;
        hit->bw_mhz   = 2;
        hit->peak_dbm = best_dbm;
        hit->kind     = 3; // 3 = RC/FHSS (ELRS narrowband hop)
        return true;
    }
    return false;
}

int sdr_spec_sweep(sentinel_spec_t *spec,
                   sentinel_vtx_t *vtx_out, int vtx_max, int *vtx_count)
{
    if (!spec) return -1;
    init_hann();

    memset(spec, 0, sizeof(*spec));
    spec->center_mhz = 2440;
    spec->bw_mhz     = 80;
    spec->nbins      = SPEC_BINS;
    for (int i = 0; i < SPEC_BINS; i++) spec->bins[i] = -98;
    if (vtx_count) *vtx_count = 0;

    float bin_avg[SPEC_BINS] = {0};
    float bin_min[SPEC_BINS] = {0};
    float bin_max[SPEC_BINS] = {0};
    int   bin_cnt[SPEC_BINS] = {0};

    // Three overlapping 40 MS/s captures covering 2400..2480 MHz cleanly (±16 MHz useful each)
    static const uint32_t centers[3] = { 2415, 2442, 2468 };
    float avg_psd[FFT_N], min_psd[FFT_N], max_psd[FFT_N];
    int ok_centers = 0;

    for (int c = 0; c < 3; c++) {
        if (capture_center_psd(centers[c], avg_psd, min_psd, max_psd) != 0) continue;
        ok_centers++;
        float f_start = (float)centers[c] - 20.0f;
        float df = 40.0f / (float)FFT_N;
        for (int i = 0; i < FFT_N; i++) {
            float f = f_start + ((float)i + 0.5f) * df;
            // Use inner ±16 MHz to avoid roll-off edges
            if (fabsf(f - (float)centers[c]) > 16.0f) continue;
            if (f < 2400.0f || f >= 2480.0f) continue;
            int bi = (int)((f - 2400.0f) / 5.0f);
            if (bi < 0 || bi >= SPEC_BINS) continue;
            bin_avg[bi] += avg_psd[i];
            bin_min[bi] += min_psd[i];
            if (max_psd[i] > bin_max[bi]) bin_max[bi] = max_psd[i];
            bin_cnt[bi]++;
        }
    }

    if (ok_centers == 0) return -1;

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
    // >= 3 contiguous bins (>= 15 MHz) with avg >= floor + 20 dB AND min >= floor + 14 dB
    // (rejects bursty indoor Wi-Fi traffic while keeping real continuous FPV VTX).
    int run_start = -1, run_len = 0;
    for (int i = 0; i <= SPEC_BINS; i++) {
        bool hot = false;
        if (i < SPEC_BINS && bin_cnt[i] > 0) {
            int8_t min_dbm = pwr_to_dbm(bin_min[i] / (float)bin_cnt[i]);
            hot = ((int)spec->bins[i] - (int)spec->floor_dbm >= 20) &&
                  ((int)min_dbm - (int)spec->floor_dbm >= 14);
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
        if (capture_center_psd(oob[k], avg_psd, min_psd, max_psd) != 0) continue;
        float psum = 0.0f;
        int pcnt = 0;
        for (int i = FFT_N / 4; i < (3 * FFT_N) / 4; i++) {
            psum += avg_psd[i];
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

int sdr_cfo_sniff(int32_t xtal_ppb, sentinel_cfo_t *out, int max)
{
    if (!out || max <= 0) return 0;

    static const struct { uint8_t ch; uint32_t mhz; } ble_chs[3] = {
        { 37, 2402 },
        { 38, 2426 },
        { 39, 2480 },
    };

    int found = 0;
    // Capture 16384 @ 40 MS/s => ~409 us => ~409 1-MS/s symbols (enough for AA+hdr+AdvA)
    enum { RAW_N = 8192, MAX_SYM = 256 };
    static int16_t s_iq_1m[MAX_SYM * 2];

    for (int i = 0; i < 3 && found < max; i++) {
        esp_sdr_fofs_khz = 0;
        if (esp_sdr_set_freq(ble_chs[i].mhz) != 0) continue;
        sdr_sleep_ms(2);
        (void)esp_sdr_rx_set_gain(ESP_SDR_RX_GAIN_AUTO);
        (void)esp_sdr_rx_set_lpf(ESP_SDR_RX_LPF_AUTO);

        struct esp_sdr_rx_burst burst = {0};
        if (esp_sdr_rx_capture_at(ESP_SDR_RATE_40MSPS, RAW_N, &burst, 0, 0, NULL) != 0) {
            continue;
        }
        if (!burst.words || burst.count < 40 * 120) continue;

        size_t nsym = burst.count / 40u;
        if (nsym > MAX_SYM) nsym = MAX_SYM;
        for (size_t s = 0; s < nsym; s++) {
            int32_t si = 0, sq = 0;
            size_t base = s * 40u;
            for (size_t k = 0; k < 40u; k++) {
                uint32_t w = burst.words[base + k];
                si += (int32_t)esp_sdr_rx_i(w);
                sq += (int32_t)esp_sdr_rx_q(w);
            }
            s_iq_1m[s * 2]     = (int16_t)(si / 40);
            s_iq_1m[s * 2 + 1] = (int16_t)(sq / 40);
        }

        uint8_t mac[6];
        int32_t cfo_hz = 0;
        int8_t  rssi   = -98;
        if (cfo_estimate_ble_adv(s_iq_1m, nsym, 1000000u, ble_chs[i].ch, xtal_ppb,
                                 mac, &cfo_hz, &rssi)) {
            out[found].radio   = 0; // BLE
            memcpy(out[found].mac, mac, 6);
            out[found].cfo_hz  = cfo_hz;
            out[found].rssi    = rssi;
            out[found].channel = ble_chs[i].ch;
            found++;
        }
    }
    return found;
}
