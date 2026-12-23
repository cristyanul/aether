// spec_core.c — see spec_core.h. Single precision only: the S3's unit has no double.

#include "spec_core.h"

#include <math.h>
#include <string.h>

#define N      SPEC_FFT_N
#define HOP    (N / 2)
#define NEIGH  16                    // FFT bins to a neighbourhood: 5 MHz
#define PI_F   3.14159265358979323846f

static float   s_hann[N];
static float   s_cos[N / 2], s_sin[N / 2];       // e^(-2 pi i k / N)
static uint8_t s_rev[N];                         // bit-reversed index
static bool    s_ready;

static void build_tables(void)
{
    for (int i = 0; i < N; i++) {
        s_hann[i] = 0.5f * (1.0f - cosf(2.0f * PI_F * (float)i / (float)(N - 1)));
        int r = 0;
        for (int bit = 1, v = i; bit < N; bit <<= 1, v >>= 1) r = r << 1 | (v & 1);
        s_rev[i] = (uint8_t)r;
    }
    for (int k = 0; k < N / 2; k++) {
        float ang = -2.0f * PI_F * (float)k / (float)N;
        s_cos[k] = cosf(ang);
        s_sin[k] = sinf(ang);
    }
    s_ready = true;
}

// Radix-2 FFT of N samples that are already in bit-reversed order. The first two stages need no
// multiplication.
static void fft(float *re, float *im)
{
    for (int i = 0; i < N; i += 4) {
        float ar = re[i] + re[i + 1], ai = im[i] + im[i + 1];
        float br = re[i] - re[i + 1], bi = im[i] - im[i + 1];
        float cr = re[i + 2] + re[i + 3], ci = im[i + 2] + im[i + 3];
        float dr = re[i + 2] - re[i + 3], di = im[i + 2] - im[i + 3];
        re[i]     = ar + cr;  im[i]     = ai + ci;
        re[i + 2] = ar - cr;  im[i + 2] = ai - ci;
        re[i + 1] = br + di;  im[i + 1] = bi - dr;      // (dr + i di) turned by -i
        re[i + 3] = br - di;  im[i + 3] = bi + dr;
    }
    for (int len = 8; len <= N; len <<= 1) {
        int half = len >> 1, step = N / len;
        for (int i = 0; i < N; i += len) {
            float *ar = re + i, *ai = im + i, *br = ar + half, *bi = ai + half;
            for (int k = 0; k < half; k++) {
                float wr = s_cos[k * step], wi = s_sin[k * step];
                float xr = br[k], xi = bi[k], ur = ar[k], ui = ai[k];
                float vr = xr * wr - xi * wi, vi = xr * wi + xi * wr;
                br[k] = ur - vr;
                bi[k] = ui - vi;
                ar[k] = ur + vr;
                ai[k] = ui + vi;
            }
        }
    }
}

// Counts the bins whose neighbourhood, [k - 8, k + 8) cut at the band edges, averages thr[k] or more in
// this segment. p: the segment's power in FFT order. A running sum, in three loops by where the edges cut.
static void count_busy(spec_acc_t *a, const float *p)
{
#define AT(bin) p[((bin) + N / 2) & (N - 1)]             // bins run with DC in the middle
    const int h = NEIGH / 2;
    float sum = 0.0f;
    int k = 0;
    for (int j = 0; j < h - 1; j++) sum += AT(j);
    for (; k <= h; k++) {
        sum += AT(k + h - 1);
        a->busy[k] += sum >= a->thr[k] * (float)(k + h);
    }
    for (; k <= N - h; k++) {
        sum += AT(k + h - 1) - AT(k - h - 1);
        a->busy[k] += sum >= a->thr[k] * (float)NEIGH;
    }
    for (; k < N; k++) {
        sum -= AT(k - h - 1);
        a->busy[k] += sum >= a->thr[k] * (float)(N - k + h);
    }
#undef AT
}

void spec_acc_init(spec_acc_t *a)
{
    memset(a, 0, sizeof(*a));
}

void spec_acc_add(spec_acc_t *a, const int16_t *iq, size_t n, float scale)
{
    if (!s_ready) build_tables();
    float re[N], im[N];
    for (size_t at = 0; at + N <= n; at += HOP) {
        const int16_t *s = iq + 2 * at;
        int32_t si = 0, sq = 0;
        for (int i = 0; i < N; i++) {
            si += s[2 * i];
            sq += s[2 * i + 1];
        }
        float mi = (float)si / (float)N, mq = (float)sq / (float)N;
        for (int i = 0; i < N; i++) {
            int r = s_rev[i];
            re[r] = ((float)s[2 * i] - mi) * s_hann[i];
            im[r] = ((float)s[2 * i + 1] - mq) * s_hann[i];
        }
        fft(re, im);

        for (int i = 0; i < N; i++) {
            re[i] = (re[i] * re[i] + im[i] * im[i]) * scale; // re now holds the power
            a->sum[(i + N / 2) & (N - 1)] += re[i];
        }
        a->nseg++;
        if (!a->has_thr) continue;
        a->nseg_thr++;
        count_busy(a, re);
    }
}

float spec_acc_set_thr(spec_acc_t *a, float factor, float cap)
{
    // thr[] is the sort space, then holds the one threshold.
    for (int k = 0; k < N; k++) {
        float v = spec_acc_avg(a, k);
        int j = k;
        for (; j > 0 && a->thr[j - 1] > v; j--) a->thr[j] = a->thr[j - 1];
        a->thr[j] = v;
    }
    float own = factor * a->thr[N / 4];
    float t = cap > 0.0f && cap < own ? cap : own;
    for (int k = 0; k < N; k++) a->thr[k] = t;
    a->has_thr = true;
    return own;
}

float spec_acc_avg(const spec_acc_t *a, int bin)
{
    return a->nseg ? a->sum[bin] / (float)a->nseg : 0.0f;
}

float spec_acc_occupancy(const spec_acc_t *a, int bin)
{
    return a->nseg_thr ? (float)a->busy[bin] / (float)a->nseg_thr : 0.0f;
}
