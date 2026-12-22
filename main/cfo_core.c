// cfo_core.c — Pure-C BLE advertising receiver and carrier offset estimator.
//
// Search and bit decisions only have to find the bits. The offset itself comes from a least-squares
// fit of the unfiltered samples against the waveform rebuilt from those bits, so no receive filter
// biases it: it is the maximum-likelihood estimate with modulation index, symbol timing and linear
// carrier drift unknown.

#include "cfo_core.h"

#include <math.h>
#include <string.h>

#if defined(__XTENSA__) && __has_include("sdkconfig.h")
#include "sdkconfig.h"             // for the target: only the S3 has the vector instructions
#endif

#define BLE_ADV_AA    0x8E89BED6u
#define AA_ONES       18                    // ones in the access address
#define PI_F          3.14159265358979323846f
#define SPS           4                     // samples per 1 us symbol at CFO_FS_HZ
#define AA_SYM        8                     // symbols of preamble before the access address
#define HDR_SYM       40
#define ADDR_END_SYM  104                   // preamble, access address, header, AdvA
#define MAX_SYM       376                   // ... plus 31 data bytes and the CRC
#define GATE_BLK      64                    // samples per energy gate block
#define GATE_BLOCKS   (CFO_WIN_MAX / GATE_BLK)
#define GATE_RATIO    1.75f
#define FIR_HALF      5
#define TURN_STEPS    512
#define TAIL_MARGIN   0.9f                  // see tail_bits_ok

typedef struct {
    float re[8][3 * SPS], im[8][3 * SPS];   // conjugated waveforms, offset already in them
    int   n0;                               // first sample of symbol 0
} tmpl_t;

struct cfo_work {
    tmpl_t  tmpl;
    float   re[CFO_WIN_MAX], im[CFO_WIN_MAX];   // channel-filtered samples
    float   disc[CFO_WIN_MAX];                  // phase step over one symbol, radians
    float   pwr[GATE_BLOCKS], sorted[GATE_BLOCKS];
    uint8_t active[GATE_BLOCKS];
    uint8_t bit[MAX_SYM];
    int16_t cum[MAX_SYM + 1];                   // sum of +/-1 symbols before index k
    float   ph[MAX_SYM], ref[MAX_SYM], dref[MAX_SYM];   // per fit block
};

size_t cfo_work_size(void) { return sizeof(struct cfo_work); }

// ---- down-conversion -------------------------------------------------------

// 12 MHz is 0.3 cycles per sample: the mixer repeats every 10 samples, the decimation factor, and its
// second half is the negated first half. So one output needs d[k] = x[k] - x[k+5] for k = 0..4 only. The
// 10-sample sum is the low-pass filter; its nulls at multiples of 4 MHz also remove the LO leakage at DC.
// shortcut: images are only 15 dB down, use a longer filter if a strong neighbour 3.4 MHz away matters.
#define DDC_C36 13255            // cos and sin of 36 and 72 degrees, Q14
#define DDC_C72 5063
#define DDC_S72 15582
#define DDC_S36 9630
#define DDC_HALF 8192

static inline int32_t word_i(uint32_t w) { return (int32_t)(w << 12) >> 22; }
static inline int32_t word_q(uint32_t w) { return (int32_t)(w << 22) >> 22; }

// The sums of d[k] * cos(0.6 pi k) and of d[k] * sin(0.6 pi k). d is 11 bits, so nothing here or in the
// sum of two of these leaves 32 bits or, shifted down, 16 bits.
static inline void ddc_sums(int32_t d0, int32_t d1, int32_t d2, int32_t d3, int32_t d4, int32_t *c, int32_t *s)
{
    *c = d0 * 16384 + DDC_C36 * (d3 - d2) + DDC_C72 * (d4 - d1);
    *s = DDC_S72 * (d1 + d4) - DDC_S36 * (d2 + d3);
}

// step: int16 from one output to the next in ch37 and ch38.
static inline void ddc_c(const uint32_t *w, size_t n, int16_t *ch37, int16_t *ch38, size_t step)
{
    for (; n >= 10; n -= 10, w += 10, ch37 += step, ch38 += step) {
        int32_t ic, is, qc, qs;
#define D(f, k) (f(w[k]) - f(w[(k) + 5]))
        ddc_sums(D(word_i, 0), D(word_i, 1), D(word_i, 2), D(word_i, 3), D(word_i, 4), &ic, &is);
        ddc_sums(D(word_q, 0), D(word_q, 1), D(word_q, 2), D(word_q, 3), D(word_q, 4), &qc, &qs);
#undef D
        // The two mixers are conjugates, so both channels share the four sums.
        ch37[0] = (int16_t)((ic - qs + DDC_HALF) >> 14);
        ch37[1] = (int16_t)((is + qc + DDC_HALF) >> 14);
        ch38[0] = (int16_t)((ic + qs + DDC_HALF) >> 14);
        ch38[1] = (int16_t)((qc - is + DDC_HALF) >> 14);
    }
}

#ifdef CONFIG_IDF_TARGET_ESP32S3
void cfo_ddc_pie(const uint32_t *w, size_t pairs, int16_t *ch37, int16_t *ch38, size_t step);   // cfo_ddc_s3.S
#endif

static void ddc(const uint32_t *w, size_t n, int16_t *ch37, int16_t *ch38, size_t step)
{
#ifdef CONFIG_IDF_TARGET_ESP32S3
    // Two outputs a turn. The kernel loads 16-byte lines, so it reads up to 4 words past its last: those
    // are left to the portable code, which keeps every load inside the block.
    size_t pairs = n >= 24 ? (n - 4) / 20 : 0;
    if (pairs) {
        cfo_ddc_pie(w, pairs, ch37, ch38, step);
        w += 20 * pairs;
        n -= 20 * pairs;
        ch37 += 2 * step * pairs;
        ch38 += 2 * step * pairs;
    }
#endif
    ddc_c(w, n, ch37, ch38, step);
}

void cfo_ddc_words_c(const uint32_t *w, size_t n, int16_t *ch37_iq, int16_t *ch38_iq)
{
    ddc_c(w, n, ch37_iq, ch38_iq, 2);
}

// Cost on the S3 per 1.152 ms window, estimated from instruction counts in QEMU (tools/s3_core_test.sh) at one
// per cycle and 240 MHz, not measured on hardware. Per raw sample: this function 4.7 instructions with the
// vector kernel, 12.1 without. cfo_ddc_capture: 7.5 (1.44 ms), portable 13.9 (2.67 ms), float version before
// 33.6 (6.45 ms). With cfo_scan_ble on a quiet window of both channels (0.38 ms) the S3 listens
// 1.152 / (1.152 + processing) = 39 % of the time, up from 14 %; with one packet in the window the scan takes
// 7.5 ms and that falls to 11 %.
void cfo_ddc_words(const uint32_t *w, size_t n, int16_t *ch37_iq, int16_t *ch38_iq)
{
    ddc(w, n, ch37_iq, ch38_iq, 2);
}

size_t cfo_ddc_capture(cfo_read_fn read, const void *ctx, size_t count, uint32_t *ring, uint32_t start,
                       int16_t *ch37_iq, int16_t *ch38_iq)
{
    enum { BLK = 170 };                                       // raw words per step, a multiple of 10
    uint32_t scratch[BLK];
    int16_t *iq = (int16_t *)ring;     // one ring word is one I,Q pair; a block leaves ch37, ch38, ch37, ...
    if (count > 10u * CFO_WIN_MAX) count = 10u * CFO_WIN_MAX;
    count -= count % 10u;
    for (size_t at = 0; at < count; at += BLK) {
        size_t n = count - at < BLK ? count - at : BLK, o = (start + at / 5) % CFO_RING_WORDS;
        const uint32_t *w = read(ctx, at, n, scratch);        // may point into the ring: what is stored
                                                              // over has been read by then
        if (o + n / 5 <= CFO_RING_WORDS) {
            ddc(w, n, &iq[2 * o], &iq[2 * o + 2], 4);
        } else {                                              // the block's output wraps the ring
            int16_t out37[BLK / 5], out38[BLK / 5];
            ddc(w, n, out37, out38, 2);
            for (size_t k = 0; k < n / 10; k++) {
                size_t a = (o + 2 * k) % CFO_RING_WORDS, b = (o + 2 * k + 1) % CFO_RING_WORDS;
                iq[2 * a] = out37[2 * k];
                iq[2 * a + 1] = out37[2 * k + 1];
                iq[2 * b] = out38[2 * k];
                iq[2 * b + 1] = out38[2 * k + 1];
            }
        }
    }
    for (size_t i = 0; i < count / 10; i++) {                 // everything is read: the channels, apart
        size_t a = (start + 2 * i) % CFO_RING_WORDS, b = (start + 2 * i + 1) % CFO_RING_WORDS;
        ch37_iq[2 * i] = iq[2 * a];
        ch37_iq[2 * i + 1] = iq[2 * a + 1];
        ch38_iq[2 * i] = iq[2 * b];
        ch38_iq[2 * i + 1] = iq[2 * b + 1];
    }
    return count / 10;
}

int32_t cfo_rx_correction_hz(uint8_t channel, int32_t lo_err_hz, int32_t xtal_ppb)
{
    int32_t clock = xtal_ppb * 12 / 1000;                     // 12 MHz * ppb / 1e9
    return lo_err_hz + (channel == 37 ? -clock : clock);
}

// ---- tables ----------------------------------------------------------------

// int16 to save static RAM on the S3. The amplitude is never used: derotated sums only give angles and ratios.
static int16_t s_cos[TURN_STEPS];

static void init_cos(void)
{
    if (s_cos[0] != 0) return;
    for (int i = TURN_STEPS - 1; i >= 0; i--) {   // entry 0 last: it is the ready flag
        s_cos[i] = (int16_t)lroundf(32767.0f * cosf(2.0f * PI_F * (float)i / (float)TURN_STEPS));
    }
}

// Gaussian (BT 0.5) filtered unit symbol pulse starting at 0, and its integral up to x.
#define PULSE_SIGMA 0.26501f                // sqrt(ln 2) / (2 pi 0.5), in symbols

static float pulse(float x)
{
    const float k = 1.0f / (1.41421356f * PULSE_SIGMA);
    return 0.5f * (erff(x * k) - erff((x - 1.0f) * k));
}

static float pulse_int(float x)
{
    const float k = 1.0f / (1.41421356f * PULSE_SIGMA);
    const float a = PULSE_SIGMA * 0.79788456f;                  // sigma * sqrt(2/pi)
    float u = x - 1.0f;
    float hi = x * erff(x * k) + a * expf(-x * x * k * k);
    float lo = u * erff(u * k) + a * expf(-u * u * k * k);
    return 0.5f * (hi - lo) + 0.5f;
}

// ---- packet bits -----------------------------------------------------------

static void dewhiten(uint8_t *data, int len, uint8_t channel)
{
    uint8_t lfsr = (uint8_t)(0x40u | (channel & 0x3Fu));    // x^7 + x^4 + 1
    for (int i = 0; i < len * 8; i++) {
        uint8_t out = (lfsr >> 6) & 1u;
        data[i / 8] ^= (uint8_t)(out << (i % 8));
        lfsr = (uint8_t)(((lfsr << 1) & 0x7Fu) | out);
        if (out) lfsr ^= 0x10u;
    }
}

static uint32_t crc24(const uint8_t *data, int len)
{
    uint32_t crc = 0x555555u;
    for (int i = 0; i < len * 8; i++) {
        uint32_t fb = ((data[i / 8] >> (i % 8)) & 1u) ^ ((crc >> 23) & 1u);
        crc = (crc << 1) & 0xFFFFFFu;
        if (fb) crc ^= 0x00065Bu;
    }
    return crc;
}

static void pack_bits(const uint8_t *bit, int nbytes, uint8_t *out)
{
    memset(out, 0, (size_t)nbytes);
    for (int i = 0; i < nbytes * 8; i++) out[i / 8] |= (uint8_t)(bit[i] << (i % 8));
}

// Legacy advertising PDUs that start with AdvA. SCAN_REQ, CONNECT_IND and extended ones do not.
static bool header_ok(uint8_t h0, uint8_t len)
{
    switch (h0 & 0x0Fu) {
    case 0x0: case 0x2: case 0x4: case 0x6: return len >= 6 && len <= 37;
    case 0x1: return len == 12;
    default:  return false;
    }
}

// ---- detection -------------------------------------------------------------

// Marks blocks that stand out from the quietest part of the window. Returns false if none does.
static bool energy_gate(const int16_t *iq, size_t n, cfo_work_t *w)
{
    int nb = (int)((n + GATE_BLK - 1) / GATE_BLK);
    for (int b = 0; b < nb; b++) {
        size_t end = (size_t)(b + 1) * GATE_BLK;
        if (end > n) end = n;
        float sum = 0.0f;
        for (size_t s = (size_t)b * GATE_BLK; s < end; s++) {
            float i = (float)iq[2 * s], q = (float)iq[2 * s + 1];
            sum += i * i + q * q;
        }
        float p = sum / (float)(end - (size_t)b * GATE_BLK);
        w->pwr[b] = p;
        int k = b;
        for (; k > 0 && w->sorted[k - 1] > p; k--) w->sorted[k] = w->sorted[k - 1];
        w->sorted[k] = p;
    }
    float thresh = GATE_RATIO * w->sorted[nb / 16];

    memset(w->active, 0, sizeof(w->active));
    bool any = false;
    for (int b = 0; b < nb; b++) {
        if (w->pwr[b] <= thresh) continue;
        any = true;
        for (int k = b > 0 ? b - 1 : 0; k <= b + 1 && k < nb; k++) w->active[k] = 1;
    }
    return any;
}

// Channel filter (about +/-0.65 MHz) and discriminator, only where the gate is open.
static void filter_active(const int16_t *iq, int n, cfo_work_t *w)
{
    static const float H[FIR_HALF + 1] = {
        -0.00475670f, -0.01092434f, 0.00334822f, 0.09779121f, 0.25026577f, 0.32855167f
    };
    for (int s = 0; s < n; s++) {
        float re = 0.0f, im = 0.0f;
        if (w->active[s / GATE_BLK]) {
            for (int k = -FIR_HALF; k <= FIR_HALF; k++) {
                int m = s + k;
                if (m < 0 || m >= n) continue;
                float h = H[FIR_HALF - (k < 0 ? -k : k)];
                re += h * (float)iq[2 * m];
                im += h * (float)iq[2 * m + 1];
            }
        }
        w->re[s] = re;
        w->im[s] = im;
    }
    for (int s = 0; s < n; s++) {
        float d = 0.0f;
        if (w->active[s / GATE_BLK] && s >= SPS / 2 && s + SPS / 2 < n) {
            int a = s - SPS / 2, b = s + SPS / 2;
            d = atan2f(w->im[b] * w->re[a] - w->re[b] * w->im[a],
                       w->re[b] * w->re[a] + w->im[b] * w->im[a]);
        }
        w->disc[s] = d;
    }
}

// Bit errors of an access address whose first symbol is centred on sample s. The decision level is
// halfway between the mean of the ones and the mean of the zeros, so no offset has to be known.
static int aa_match(const float *disc, int s, float *level, float *contrast)
{
    float one = 0.0f, zero = 0.0f;
    for (int k = 0; k < 32; k++) {
        if ((BLE_ADV_AA >> k) & 1u) one += disc[s + SPS * k];
        else zero += disc[s + SPS * k];
    }
    one *= 1.0f / (float)AA_ONES;            // constants: the compiler folds them, no run-time divide
    zero *= 1.0f / (float)(32 - AA_ONES);
    *contrast = one - zero;
    *level = 0.5f * (one + zero);
    if (*contrast < 1.0f) return 32;          // about 2.6 rad for BLE, near 0 for a plain carrier
    int errs = 0;
    for (int k = 0; k < 32 && errs < 2; k++) {
        errs += (disc[s + SPS * k] > *level) != ((BLE_ADV_AA >> k) & 1u);
    }
    return errs;
}

// Noncoherent decision over three symbols: correlate with all eight neighbour patterns and keep the
// middle bit of the best one. About 2 dB better than the discriminator, which matters for the MAC.
static void make_templates(tmpl_t *t, float t0, float f)
{
    t->n0 = (int)ceilf(t0);
    for (int i = 0; i < 3 * SPS; i++) {
        float u = ((float)(t->n0 - t0) + (float)i) / (float)SPS;
        float q0 = pulse_int(u), q1 = pulse_int(u - 1.0f), q2 = pulse_int(u - 2.0f);
        for (int p = 0; p < 8; p++) {
            float ph = 0.5f * PI_F * ((p & 1 ? q0 : -q0) + (p & 2 ? q1 : -q1) + (p & 4 ? q2 : -q2))
                     + 2.0f * PI_F * f * (float)i / (float)SPS;
            t->re[p][i] = cosf(ph);
            t->im[p][i] = -sinf(ph);
        }
    }
}

static uint8_t decide_bit(const int16_t *iq, int n, const tmpl_t *t, int k)
{
    int first = t->n0 + SPS * (k - 1);
    float best[2] = { -1.0f, -1.0f };
    for (int p = 0; p < 8; p++) {
        float cr = 0.0f, ci = 0.0f;
        for (int i = 0; i < 3 * SPS; i++) {
            int m = first + i;
            if (m < 0 || m >= n) continue;
            float x = (float)iq[2 * m], y = (float)iq[2 * m + 1];
            cr += x * t->re[p][i] - y * t->im[p][i];
            ci += x * t->im[p][i] + y * t->re[p][i];
        }
        float e = cr * cr + ci * ci;
        int mid = (p >> 1) & 1;
        if (e > best[mid]) best[mid] = e;
    }
    return best[1] > best[0];
}

// ---- estimator -------------------------------------------------------------

typedef struct {
    float f;          // carrier offset, cycles per symbol (MHz)
    float g;          // modulation index over 0.5
    float t0;         // sample index where symbol 0 starts
    float var_f;      // predicted variance of f, the offset at the middle of the symbols used
    float res_var;    // residual phase variance, rad^2
    float res_max;    // largest residual, rad
    float power;      // mean |iq|^2 over the samples used
} fit_t;

static float wrap_pi(float a) { return a - 2.0f * PI_F * floorf(a / (2.0f * PI_F) + 0.5f); }

// The waveform seen from a first sample n0. The sample grid repeats every symbol, so the pulse is
// needed at only 4 x 3 points.
typedef struct {
    int   n0;
    int   m0[SPS];                 // symbol in which sample n0 + i falls
    float q[SPS][3], dq[SPS][3];   // pulse integral and pulse of symbols m-1, m, m+1
} grid_t;

static void make_grid(grid_t *g, float t0, int n0)
{
    g->n0 = n0;
    for (int i = 0; i < SPS; i++) {
        float t = ((float)(n0 + i) - t0) / (float)SPS;
        g->m0[i] = (int)floorf(t);
        float frac = t - (float)g->m0[i];
        for (int j = 0; j < 3; j++) {
            g->q[i][j] = pulse_int(frac + 1.0f - (float)j);
            g->dq[i][j] = pulse(frac + 1.0f - (float)j);
        }
    }
}

// Data phase of w->bit at modulation index 0.5, and its slope per symbol, at sample n0 + SPS * b + i.
static void data_phase(const cfo_work_t *w, const grid_t *g, int nsym, int b, int i,
                       float *ph, float *dph)
{
    int m = g->m0[i] + b;
    int lo = m - 1 < 0 ? 0 : m - 1 > nsym ? nsym : m - 1;
    float p = (float)w->cum[lo], d = 0.0f;
    for (int j = 0; j < 3; j++) {
        int k = m - 1 + j;
        if (k < 0 || k >= nsym) continue;
        float a = w->bit[k] ? 1.0f : -1.0f;
        p += a * g->q[i][j];
        d += a * g->dq[i][j];
    }
    *ph = 0.5f * PI_F * p;
    *dph = 0.5f * PI_F * d;
}

// Adds sample s, turned back by the estimated phase, to *yr + j *yi.
static void derotate(const int16_t *iq, int s, const fit_t *ft, float ph, float *yr, float *yi)
{
    float turns = ft->f * (((float)s - ft->t0) / (float)SPS) + ft->g * ph / (2.0f * PI_F);
    int idx = (int)(turns * TURN_STEPS + 1048576.5f);      // the offset makes the cast round
    float c = (float)s_cos[idx & (TURN_STEPS - 1)];
    float sn = (float)s_cos[(idx - TURN_STEPS / 4) & (TURN_STEPS - 1)];
    float x = (float)iq[2 * s], y = (float)iq[2 * s + 1];
    *yr += x * c + y * sn;
    *yi += y * c - x * sn;
}

static void sum_bits(cfo_work_t *w, int nsym)
{
    w->cum[0] = 0;
    for (int k = 0; k < nsym; k++) w->cum[k + 1] = (int16_t)(w->cum[k] + (w->bit[k] ? 1 : -1));
}

// The fit's columns for block b, each centred by mean[]: time, data phase, its slope (symbol timing)
// and time squared (drift). Time runs over -0.5..0.5 to keep float sums well conditioned, and is zero
// in the middle, so the linear coefficient is the offset there whatever the drift.
#define FIT_COLS 4

static void fit_row(const cfo_work_t *w, int b, int nb, const float *mean, float *x)
{
    float t = ((float)b - 0.5f * (float)(nb - 1)) / (float)nb;
    x[0] = t - mean[0];
    x[1] = w->ref[b] - mean[1];
    x[2] = w->dref[b] - mean[2];
    x[3] = t * t - mean[3];
}

// One Gauss-Newton step of phase = c + 2 pi (f t + drift t^2 / 2) + g * data(t - timing). Demodulates
// with the current estimate, sums each symbol (coherently: the leftover rotation is small), fits the
// unwrapped block phases and updates f, g and the timing.
static bool fit_step(const int16_t *iq, int n, int nsym, cfo_work_t *w, fit_t *ft)
{
    // Half a symbol is left out at both ends, where unknown neighbours and the power ramp act.
    int n0 = (int)ceilf(ft->t0 + 0.5f * SPS);
    if (n0 < 0) n0 = 0;
    int end = (int)floorf(ft->t0 + ((float)nsym - 0.5f) * SPS) + 1;
    if (end > n) end = n;
    int nb = (end - n0) / SPS;
    if (nb < 32 || nb > MAX_SYM) return false;

    grid_t g;
    make_grid(&g, ft->t0, n0);

    float prev = 0.0f, power = 0.0f;
    float my = 0.0f;
    for (int b = 0; b < nb; b++) {
        float yr = 0.0f, yi = 0.0f, rsum = 0.0f, dsum = 0.0f;
        for (int i = 0; i < SPS; i++) {
            int s = n0 + SPS * b + i;
            float ph, dph;
            data_phase(w, &g, nsym, b, i, &ph, &dph);
            rsum += ph;
            dsum += dph;
            derotate(iq, s, ft, ph, &yr, &yi);
            float x = (float)iq[2 * s], y = (float)iq[2 * s + 1];
            power += x * x + y * y;
        }
        float arg = atan2f(yi, yr);
        prev = b ? prev + wrap_pi(arg - prev) : arg;
        w->ph[b] = prev;
        w->ref[b] = rsum / (float)SPS;
        w->dref[b] = dsum / (float)SPS;
        my += prev;
    }
    my /= (float)nb;

    float mean[FIT_COLS] = { 0 }, x[FIT_COLS];
    const float zero[FIT_COLS] = { 0 };
    for (int b = 0; b < nb; b++) {
        fit_row(w, b, nb, zero, x);
        for (int i = 0; i < FIT_COLS; i++) mean[i] += x[i] / (float)nb;
    }

    // Normal equations on centred columns, which removes the constant. The two right-hand sides give
    // the coefficients and the time column of the inverse, for the variance.
    float m[FIT_COLS][FIT_COLS + 2] = { { 0 } };
    for (int b = 0; b < nb; b++) {
        fit_row(w, b, nb, mean, x);
        for (int i = 0; i < FIT_COLS; i++) {
            for (int j = 0; j < FIT_COLS; j++) m[i][j] += x[i] * x[j];
            m[i][FIT_COLS] += x[i] * (w->ph[b] - my);
        }
    }
    m[0][FIT_COLS + 1] = 1.0f;
    float diag[FIT_COLS];
    for (int i = 0; i < FIT_COLS; i++) diag[i] = m[i][i];
    for (int i = 0; i < FIT_COLS; i++) {          // Gauss-Jordan, no pivoting: positive definite
        if (!(m[i][i] > 1e-4f * diag[i])) return false;       // a column the others already explain
        for (int r = 0; r < FIT_COLS; r++) {
            if (r == i) continue;
            float k = m[r][i] / m[i][i];
            for (int j = i; j < FIT_COLS + 2; j++) m[r][j] -= k * m[i][j];
        }
    }
    float coef[FIT_COLS];
    for (int i = 0; i < FIT_COLS; i++) coef[i] = m[i][FIT_COLS] / m[i][i];

    float sse = 0.0f, rmax = 0.0f;
    for (int b = 0; b < nb; b++) {
        fit_row(w, b, nb, mean, x);
        float e = w->ph[b] - my;
        for (int i = 0; i < FIT_COLS; i++) e -= coef[i] * x[i];
        sse += e * e;
        if (fabsf(e) > rmax) rmax = fabsf(e);
    }

    float ct = coef[0] / (float)nb, cr = coef[1], cd = coef[2];      // ct: radians per symbol
    ft->res_var = sse / (float)(nb - FIT_COLS - 1);
    ft->res_max = rmax;
    ft->var_f = ft->res_var * (m[0][FIT_COLS + 1] / m[0][0]) / ((float)nb * (float)nb)
                / (4.0f * PI_F * PI_F);
    ft->power = power / (float)(nb * SPS);
    ft->f += ct / (2.0f * PI_F);
    float shift = -cd / (ft->g + cr);             // symbols
    ft->g += cr;
    if (!(fabsf(shift) < 0.5f)) return false;
    ft->t0 += shift * SPS;
    return ft->g > 0.7f && ft->g < 1.3f;          // nominal range is 0.9 to 1.1
}

static bool fit_packet(const int16_t *iq, int n, int nsym, cfo_work_t *w, fit_t *ft)
{
    sum_bits(w, nsym);
    // The first step starts from the coarse estimate, the second removes what it left.
    for (int it = 0; it < 2; it++) {
        if (!fit_step(iq, n, nsym, w, ft)) return false;
    }
    return true;
}

// Correlation of the last 8 symbols, to the very end of the last one, with the waveform of w->bit.
static float tail_match(const int16_t *iq, int n, int nsym, const cfo_work_t *w, const fit_t *ft)
{
    int n0 = (int)ceilf(ft->t0 + (float)((nsym - 8) * SPS));
    int end = (int)floorf(ft->t0 + (float)(nsym * SPS)) + 1;
    if (end > n) end = n;
    grid_t g;
    make_grid(&g, ft->t0, n0);
    float yr = 0.0f, yi = 0.0f;
    for (int s = n0; s < end; s++) {
        float ph, dph;
        data_phase(w, &g, nsym, (s - n0) / SPS, (s - n0) % SPS, &ph, &dph);
        derotate(iq, s, ft, ph, &yr, &yi);
    }
    return yr * yr + yi * yi;
}

// A wrong bit in the middle leaves a phase step that the fit residual shows, one in the last few
// symbols does not. So flip each of those: the waveform as decided must still match clearly better.
static bool tail_bits_ok(const int16_t *iq, int n, int nsym, cfo_work_t *w, const fit_t *ft)
{
    float as_decided = tail_match(iq, n, nsym, w, ft);
    bool ok = true;
    for (int k = nsym - 4; k < nsym && ok; k++) {
        w->bit[k] ^= 1u;
        sum_bits(w, nsym);
        ok = tail_match(iq, n, nsym, w, ft) < TAIL_MARGIN * as_decided;
        w->bit[k] ^= 1u;
    }
    sum_bits(w, nsym);
    return ok;
}

static int8_t power_to_dbm(float avg_pwr)
{
    if (avg_pwr < 1e-3f) avg_pwr = 1e-3f;
    float db = 10.0f * log10f(avg_pwr) - 96.0f;
    if (db < -98.0f) db = -98.0f;
    if (db > -10.0f) db = -10.0f;
    return (int8_t)lroundf(db);
}

// s: centre of the first access address symbol, level: its decision level. Fills *hit and returns
// the sample after the symbols used, or 0 if there is no usable packet here.
static int decode(const int16_t *iq, int n, int s, float level, uint8_t channel,
                  cfo_hit_t *hit, cfo_work_t *w)
{
    // The discriminator at s spans s-2..s+2, the whole of that symbol.
    float t0 = (float)(s - SPS / 2 - AA_SYM * SPS);
    float f = level / (2.0f * PI_F);
    if (t0 + ADDR_END_SYM * SPS > (float)(n + SPS)) return 0;

    for (int k = 0; k < AA_SYM; k++) w->bit[k] = (0xAAu >> k) & 1u;
    for (int k = 0; k < 32; k++) w->bit[AA_SYM + k] = (BLE_ADV_AA >> k) & 1u;

    make_templates(&w->tmpl, t0, f);
    for (int k = HDR_SYM; k < ADDR_END_SYM; k++) w->bit[k] = decide_bit(iq, n, &w->tmpl, k);

    uint8_t pdu[2 + 37 + 3];
    pack_bits(&w->bit[HDR_SYM], 8, pdu);
    dewhiten(pdu, 8, channel);
    if (!header_ok(pdu[0], pdu[1])) return 0;

    int len = pdu[1], nsym = HDR_SYM + 8 * (2 + len + 3);
    // About one sample of slack for the coarse timing. Anything shorter goes the header-only way.
    bool whole = t0 + (float)(nsym * SPS) <= (float)(n + 1);
    if (whole) {
        for (int k = ADDR_END_SYM; k < nsym; k++) w->bit[k] = decide_bit(iq, n, &w->tmpl, k);
        pack_bits(&w->bit[HDR_SYM], 2 + len + 3, pdu);
        dewhiten(pdu, 2 + len + 3, channel);
        uint32_t rx = 0;                          // sent from bit 23 down
        for (int i = 0; i < 24; i++) {
            rx = (rx << 1) | ((pdu[2 + len + i / 8] >> (i % 8)) & 1u);
        }
        // A complete PDU that fails its CRC is dropped, not reported from its header: we know a
        // bit is wrong and not which one, and a wrong MAC is worse than a missed packet.
        if (crc24(pdu, 2 + len) != rx) return 0;
    } else {
        nsym = ADDR_END_SYM;
    }

    fit_t ft = { .f = f, .g = 1.0f, .t0 = t0 };
    if (!fit_packet(iq, n, nsym, w, &ft)) return 0;
    // Without a CRC the fit is the check: one wrong bit leaves a phase step of pi.
    if (!whole && (ft.res_var > 0.1f || ft.res_max > 1.1f || !tail_bits_ok(iq, n, nsym, w, &ft))) {
        return 0;
    }
    if (!(fabsf(ft.f) < 0.25f)) return 0;         // no crystal is 250 kHz off

    for (int i = 0; i < 6; i++) hit->mac[i] = pdu[2 + 5 - i];
    hit->cfo_hz = (int32_t)lroundf(ft.f * 1e6f);
    float sigma = sqrtf(ft.var_f) * 1e6f;
    hit->sigma_hz = sigma >= 65535.0f ? 65535u : sigma > 1.0f ? (uint16_t)lroundf(sigma) : 1u;
    hit->rssi_dbm = power_to_dbm(ft.power / (float)(CFO_DDC_GAIN * CFO_DDC_GAIN));
    hit->channel = channel;
    hit->crc_ok = whole;
    return (int)ft.t0 + nsym * SPS;
}

int cfo_scan_ble(const int16_t *iq, size_t n, uint8_t channel, cfo_hit_t *out, int max, cfo_work_t *w)
{
    if (!iq || !out || !w || max <= 0 || channel < 37 || channel > 39) return 0;
    if (n > CFO_WIN_MAX) n = CFO_WIN_MAX;
    if (n < (ADDR_END_SYM - 1) * SPS || !energy_gate(iq, n, w)) return 0;

    init_cos();
    filter_active(iq, (int)n, w);

    int found = 0;
    int last = (int)n - 31 * SPS;                 // last start with all 32 symbols inside
    for (int s = 0; s < last && found < max; s++) {
        if (!w->active[s / GATE_BLK]) continue;
        float level, contrast;
        int errs = aa_match(w->disc, s, &level, &contrast);
        if (errs > 1) continue;
        // Neighbouring phases match too: take the cleanest of this symbol.
        int best = s;
        for (int k = s + 1; k < s + SPS && k < last; k++) {
            float l, c;
            int e = aa_match(w->disc, k, &l, &c);
            if (e < errs || (e == errs && c > contrast)) {
                best = k; errs = e; level = l; contrast = c;
            }
        }
        int end = decode(iq, (int)n, best, level, channel, &out[found], w);
        if (end > 0) found++;
        s = end > s ? end - 1 : s + 2 * SPS - 1;
    }
    return found;
}

// ---- per-device averaging --------------------------------------------------

#define AGG_PERIOD_MS 5000u

static float channel_mhz(uint8_t ch) { return ch == 37 ? 2402.0f : ch == 38 ? 2426.0f : 2480.0f; }

void cfo_agg_init(cfo_agg_t *a) { memset(a, 0, sizeof(*a)); }

bool cfo_agg_add(cfo_agg_t *a, const cfo_hit_t *h, uint32_t now_ms, cfo_hit_t *out)
{
    int hit = -1, spare = 0;
    for (int i = 0; i < CFO_AGG_SLOTS; i++) {
        if (a->dev[i].used && memcmp(a->dev[i].mac, h->mac, 6) == 0) {
            hit = i;
            break;
        }
        if (a->dev[spare].used &&
            (!a->dev[i].used || now_ms - a->dev[i].seen_ms > now_ms - a->dev[spare].seen_ms)) {
            spare = i;
        }
    }
    bool first = hit < 0;
    if (first) {
        hit = spare;
        memset(&a->dev[hit], 0, sizeof(a->dev[hit]));
        memcpy(a->dev[hit].mac, h->mac, 6);
        a->dev[hit].used = true;
    }

    // A crystal error is a fraction of the carrier: bring every channel to the same one first.
    float scale = (float)CFO_REF_MHZ / channel_mhz(h->channel);
    float sigma = (h->sigma_hz ? (float)h->sigma_hz : 1.0f) * scale;
    float weight = 1.0f / (sigma * sigma);
    a->dev[hit].seen_ms = now_ms;
    a->dev[hit].sum_w += weight;
    a->dev[hit].sum_wv += weight * scale * (float)h->cfo_hz;
    if (!first && now_ms - a->dev[hit].report_ms < AGG_PERIOD_MS) return false;

    *out = *h;
    out->cfo_hz = (int32_t)lroundf(a->dev[hit].sum_wv / a->dev[hit].sum_w);
    float s = sqrtf(1.0f / a->dev[hit].sum_w);
    out->sigma_hz = s >= 65535.0f ? 65535u : s > 1.0f ? (uint16_t)lroundf(s) : 1u;
    a->dev[hit].report_ms = now_ms;
    a->dev[hit].sum_w = 0.0f;       // start over: a crystal drifts with temperature
    a->dev[hit].sum_wv = 0.0f;
    return true;
}
