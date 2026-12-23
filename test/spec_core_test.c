// Host tests for spec_core: synthetic 40 MS/s I/Q, fixed seed.
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "spec_core.h"

#define PI     3.14159265358979323846
#define FS     40e6
#define LEN    16380                  // one capture bank
#define SIGMA  8.0                    // noise per I and Q, in ADC steps
#define DC     (SPEC_FFT_N / 2)
#define TAPS   255

static uint64_t s_rng = 0x1234567887654321ull;
static double urand(void)   // (0,1)
{
    s_rng ^= s_rng << 13; s_rng ^= s_rng >> 7; s_rng ^= s_rng << 17;
    return ((double)(s_rng >> 11) + 0.5) / 9007199254740992.0;
}
static double nrand(void) { return sqrt(-2.0 * log(urand())) * cos(2.0 * PI * urand()); }

static int16_t    s_iq[2 * LEN];
static spec_acc_t s_acc;

// White noise, plus a tone of `amp` at `hz`.
static void make_tone(double amp, double hz)
{
    for (int n = 0; n < LEN; n++) {
        double ph = 2.0 * PI * hz * n / FS;
        s_iq[2 * n]     = (int16_t)lround(SIGMA * nrand() + amp * cos(ph));
        s_iq[2 * n + 1] = (int16_t)lround(SIGMA * nrand() + amp * sin(ph));
    }
}

// White noise, plus noise 18 MHz wide whose density is 25 dB above it, silent for the last `gap` of every
// 4000 samples (100 us).
static void make_wide(int gap)
{
    static double h[TAPS], x[2][LEN + TAPS];
    double amp = SIGMA * sqrt(pow(10.0, 2.5));
    for (int k = 0; k < TAPS; k++) {             // 9 MHz low-pass: Hamming-windowed sinc
        double t = k - (TAPS - 1) / 2, fc = 9e6 / FS;
        double sinc = t == 0 ? 2.0 * fc : sin(2.0 * PI * fc * t) / (PI * t);
        h[k] = sinc * (0.54 - 0.46 * cos(2.0 * PI * k / (TAPS - 1)));
    }
    for (int c = 0; c < 2; c++)
        for (int n = 0; n < LEN + TAPS; n++) x[c][n] = amp * nrand();
    for (int n = 0; n < LEN; n++) {
        for (int c = 0; c < 2; c++) {
            double v = 0.0;
            if (n % 4000 < 4000 - gap)
                for (int k = 0; k < TAPS; k++) v += h[k] * x[c][n + k];
            s_iq[2 * n + c] = (int16_t)lround(SIGMA * nrand() + v);
        }
    }
}

static void mean_sd(int from, int to, double *mean, double *sd, double *sum2, int *cnt)
{
    for (int k = from; k <= to; k++) {
        double v = spec_acc_avg(&s_acc, k);
        *mean += v;
        *sum2 += v * v;
        (*cnt)++;
    }
    double m = *mean / *cnt;
    *sd = sqrt(*sum2 / *cnt - m * m);
}

// Mean and standard deviation of the bin averages over [a0,a1] and [b0,b1].
static void stats(int a0, int a1, int b0, int b1, double *mean, double *sd)
{
    double sum = 0.0, sum2 = 0.0;
    int cnt = 0;
    mean_sd(a0, a1, &sum, sd, &sum2, &cnt);
    mean_sd(b0, b1, &sum, sd, &sum2, &cnt);
    *mean = sum / cnt;
}

static void test_noise(void)
{
    double mean, sd;
    make_tone(0, 0);
    spec_acc_init(&s_acc);
    spec_acc_add(&s_acc, s_iq, LEN, 1.0f);
    assert(s_acc.nseg == 254 && s_acc.nseg_thr == 0);
    stats(0, DC - 3, DC + 3, SPEC_FFT_N - 1, &mean, &sd);      // mean removal empties DC
    assert(sd / mean <= 0.08);
    printf("spec: noise, spread of the averages %.1f %%\n", 100.0 * sd / mean);

    assert(spec_acc_occupancy(&s_acc, 10) == 0.0f);            // no threshold yet
    spec_acc_set_thr(&s_acc, 25.1f, 0.0f);
    assert(s_acc.has_thr && s_acc.thr[0] == s_acc.thr[127]);
    assert(s_acc.thr[0] > 0.9 * 25.1 * mean && s_acc.thr[0] < 1.01 * 25.1 * mean);
    spec_acc_add(&s_acc, s_iq, LEN, 1.0f);
    assert(s_acc.nseg == 508 && s_acc.nseg_thr == 254);
    for (int k = 0; k < SPEC_FFT_N; k++) assert(spec_acc_occupancy(&s_acc, k) == 0.0f);
}

static void test_tone(void)
{
    make_tone(100, 10e6);
    spec_acc_init(&s_acc);
    spec_acc_add(&s_acc, s_iq, LEN, 1.0f);
    int best = 0;
    for (int k = 1; k < SPEC_FFT_N; k++)
        if (spec_acc_avg(&s_acc, k) > spec_acc_avg(&s_acc, best)) best = k;
    assert(best == DC + 32);                                   // 10 MHz at 312.5 kHz a bin
}

static void test_weak_tone(void)
{
    // Hann window of 128: sum of squares 47.625, sum 63.5. A bin-centred tone 3 dB below the bin's noise.
    double amp = sqrt(0.501 * 2.0 * SIGMA * SIGMA * 47.625) / 63.5, mean, sd;
    make_tone(amp, 10e6);
    spec_acc_init(&s_acc);
    spec_acc_add(&s_acc, s_iq, LEN, 1.0f);
    stats(DC + 20, DC + 29, DC + 35, DC + 44, &mean, &sd);
    double z = (spec_acc_avg(&s_acc, DC + 32) - mean) / sd;
    printf("spec: tone 3 dB under the noise, %.1f standard deviations above its neighbours\n", z);
    assert(z >= 5.0);
}

// A video link 40 MHz wide fills its capture: only the threshold of the sweep before shows it.
static void test_filled_capture(void)
{
    make_tone(0, 0);                                           // the sweep before: noise
    spec_acc_init(&s_acc);
    spec_acc_add(&s_acc, s_iq, LEN, 1.0f);
    float before = spec_acc_set_thr(&s_acc, 25.1f, 0.0f);
    assert(before > 0 && before == s_acc.thr[0]);

    double amp = SIGMA * sqrt(pow(10.0, 2.5));                 // 25 dB over the noise, edge to edge
    for (int with = 1; with >= 0; with--) {
        spec_acc_init(&s_acc);
        for (int c = 0; c < 3; c++) {
            for (int n = 0; n < 2 * LEN; n++) {
                double v = amp * nrand();
                s_iq[n] = (int16_t)lround(v > 511 ? 511 : v < -511 ? -511 : v);
            }
            spec_acc_add(&s_acc, s_iq, LEN, 1.0f);
            if (c) continue;
            float own = spec_acc_set_thr(&s_acc, 25.1f, with ? before : 0.0f);
            assert(own > 100 * before);                        // its own threshold, whatever caps it
            assert(s_acc.thr[0] == (with ? before : own));
        }
        for (int k = 0; k < SPEC_FFT_N; k++) {
            float o = spec_acc_occupancy(&s_acc, k);
            assert(with ? o >= 0.98f : o == 0.0f);
        }
    }
    spec_acc_set_thr(&s_acc, 25.1f, 1e30f);                    // a higher cap changes nothing
    assert(s_acc.thr[0] > 100 * before);
}

// A capture at a tenth of the amplitude counted a hundredfold reads as the one at full amplitude.
static void test_scale(void)
{
    make_tone(100, 10e6);
    spec_acc_init(&s_acc);
    spec_acc_add(&s_acc, s_iq, LEN, 1.0f);
    float full = spec_acc_avg(&s_acc, DC + 32);
    spec_acc_set_thr(&s_acc, 25.1f, 0.0f);                     // of the noise: the tone is far over it
    for (int n = 0; n < 2 * LEN; n++) s_iq[n] = (int16_t)lround(s_iq[n] / 10.0);
    static spec_acc_t low;
    spec_acc_init(&low);
    spec_acc_add(&low, s_iq, LEN, 100.0f);
    assert(fabsf(spec_acc_avg(&low, DC + 32) / full - 1.0f) < 0.05f);
    spec_acc_add(&s_acc, s_iq, LEN, 100.0f);                   // judged against the threshold set before
    assert(spec_acc_occupancy(&s_acc, DC + 32) == 1.0f && spec_acc_occupancy(&s_acc, DC - 32) == 0.0f);
}

// Occupancy after four captures, the first of which sets the threshold.
static void run_wide(int gap, float *lo, float *hi)
{
    spec_acc_init(&s_acc);
    for (int c = 0; c < 4; c++) {
        make_wide(gap);
        spec_acc_add(&s_acc, s_iq, LEN, 1.0f);
        if (c == 0) spec_acc_set_thr(&s_acc, 25.1f, 0.0f);
    }
    *lo = 1.0f;
    *hi = 0.0f;
    for (int k = DC - 16; k <= DC + 16; k++) {                 // the middle 10 MHz
        float o = spec_acc_occupancy(&s_acc, k);
        if (o < *lo) *lo = o;
        if (o > *hi) *hi = o;
    }
}

static void test_occupancy(void)
{
    float lo, hi;
    run_wide(0, &lo, &hi);
    assert(lo >= 0.98f);
    for (int k = 0; k < 16; k++) {                             // beyond 15 MHz there is only noise
        assert(spec_acc_occupancy(&s_acc, k) < 0.01f);
        assert(spec_acc_occupancy(&s_acc, SPEC_FFT_N - 1 - k) < 0.01f);
    }
    printf("spec: continuous 18 MHz signal, occupancy %.3f..%.3f\n", lo, hi);

    run_wide(400, &lo, &hi);                                   // 90 % duty, 10 us gaps
    printf("spec: the same at 90 %% duty, occupancy %.3f..%.3f\n", lo, hi);
    assert(hi < 0.98f && lo > 0.85f);
}

static void test_edges(void)
{
    for (int n = 0; n < LEN; n++) {                            // a large DC offset is not a signal
        s_iq[2 * n]     = (int16_t)lround(200.0 + SIGMA * nrand());
        s_iq[2 * n + 1] = (int16_t)lround(-200.0 + SIGMA * nrand());
    }
    spec_acc_init(&s_acc);
    spec_acc_add(&s_acc, s_iq, SPEC_FFT_N - 1, 1.0f);                // too short: nothing, and no division by zero
    assert(s_acc.nseg == 0 && spec_acc_avg(&s_acc, 0) == 0.0f);
    spec_acc_add(&s_acc, s_iq, SPEC_FFT_N, 1.0f);
    assert(s_acc.nseg == 1);
    spec_acc_add(&s_acc, s_iq, LEN, 1.0f);
    assert(spec_acc_avg(&s_acc, DC) < spec_acc_avg(&s_acc, DC + 32));
}

int main(void)
{
    test_noise();
    test_tone();
    test_weak_tone();
    test_occupancy();
    test_filled_capture();
    test_scale();
    test_edges();
    printf("OK\n");
    return 0;
}
