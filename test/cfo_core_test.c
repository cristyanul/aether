// Host tests for cfo_core: synthetic GFSK BLE advertising packets in white noise, fixed seed.
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "cfo_core.h"

#define PI 3.14159265358979323846
#define MAX_BITS 376
#define AMP 200.0          // raw capture amplitude, 10-bit ADC

static uint64_t s_rng = 0x1234567887654321ull;
static double urand(void)   // (0,1)
{
    s_rng ^= s_rng << 13; s_rng ^= s_rng >> 7; s_rng ^= s_rng << 17;
    return ((double)(s_rng >> 11) + 0.5) / 9007199254740992.0;
}
static double nrand(void) { return sqrt(-2.0 * log(urand())) * cos(2.0 * PI * urand()); }

typedef struct {
    uint8_t bit[MAX_BITS];
    int     nbits;
    uint8_t mac[6];      // most significant byte first
    double  cfo, h, t0;  // Hz, modulation index, start of the first symbol in seconds
    double  rate, mid;   // linear drift in Hz/s; cfo is the offset `mid` seconds after t0
    double  cum[MAX_BITS + 1];
} pkt_t;

static void make_packet(pkt_t *p, uint8_t ch, int data_len)
{
    uint8_t pdu[2 + 37 + 3];
    int n = 0;
    pdu[n++] = 0x42;                         // ADV_NONCONN_IND, TxAdd=1
    pdu[n++] = (uint8_t)(6 + data_len);
    for (int i = 0; i < 6; i++) p->mac[i] = (uint8_t)(urand() * 256);
    for (int i = 0; i < 6; i++) pdu[n++] = p->mac[5 - i];
    for (int i = 0; i < data_len; i++) pdu[n++] = (uint8_t)(urand() * 256);

    // CRC-24 in its reflected form (init 0x555555 reversed), written independently of the receiver.
    uint32_t crc = 0xAAAAAA;
    for (int i = 0; i < n * 8; i++) {
        uint32_t fb = (crc ^ (uint32_t)(pdu[i / 8] >> (i % 8))) & 1u;
        crc >>= 1;
        if (fb) crc ^= 0xDA6000;
    }
    pdu[n++] = (uint8_t)crc; pdu[n++] = (uint8_t)(crc >> 8); pdu[n++] = (uint8_t)(crc >> 16);

    uint8_t lfsr = (uint8_t)(0x40 | ch);     // x^7 + x^4 + 1
    for (int i = 0; i < n * 8; i++) {
        uint8_t out = (lfsr >> 6) & 1u;
        pdu[i / 8] ^= (uint8_t)(out << (i % 8));
        lfsr = (uint8_t)(((lfsr << 1) & 0x7F) | out);
        if (out) lfsr ^= 0x10;
    }

    const uint32_t aa = 0x8E89BED6u;
    int k = 0;
    for (int i = 0; i < 8; i++) p->bit[k++] = (uint8_t)((0xAA >> i) & 1);
    for (int i = 0; i < 32; i++) p->bit[k++] = (uint8_t)((aa >> i) & 1u);
    for (int i = 0; i < n * 8; i++) p->bit[k++] = (uint8_t)((pdu[i / 8] >> (i % 8)) & 1);
    p->nbits = k;
    p->cum[0] = 0;
    for (int i = 0; i < k; i++) p->cum[i + 1] = p->cum[i] + (p->bit[i] ? 1 : -1);
    p->cfo = (urand() * 2 - 1) * 100e3;
    p->h = 0.45 + 0.1 * urand();
    p->rate = p->mid = 0;
}

// Integral of the BT 0.5 Gaussian-filtered unit symbol pulse, from minus infinity to x symbols.
static double pulse_int(double x)
{
    const double sg = sqrt(log(2.0)) / (2 * PI * 0.5);
    double f[2];
    for (int i = 0; i < 2; i++) {
        double u = x - i;
        f[i] = 0.5 * (u + u * erf(u / (sqrt(2.0) * sg)) + sg * sqrt(2 / PI) * exp(-u * u / (2 * sg * sg)));
    }
    return f[0] - f[1];
}

// Adds the packet, seen at `off_hz` from the receiver centre, to n complex samples at fs.
static void add_packet(double *re, double *im, size_t n, double fs, const pkt_t *p, double off_hz, double amp)
{
    double ph0 = 2 * PI * urand();
    for (size_t s = 0; s < n; s++) {
        double t = s / fs, x = (t - p->t0) * 1e6;   // symbols
        if (x < 0 || x >= p->nbits) continue;
        int m = (int)x;
        int first = m >= 2 ? m - 2 : 0;
        double a = p->cum[first];
        for (int k = first; k <= m + 2 && k < p->nbits; k++) a += (p->bit[k] ? 1 : -1) * pulse_int(x - k);
        double tm = t - p->t0 - p->mid;
        double ph = PI * p->h * a + 2 * PI * (p->cfo + off_hz) * t + PI * p->rate * tm * tm + ph0;
        re[s] += amp * cos(ph);
        im[s] += amp * sin(ph);
    }
}

// SNR is defined in 1 MHz of bandwidth.
static void add_noise(double *re, double *im, size_t n, double fs, double amp, double snr_db)
{
    double sd = amp * sqrt(fs / 1e6 / (2 * pow(10, snr_db / 10)));
    for (size_t s = 0; s < n; s++) { re[s] += sd * nrand(); im[s] += sd * nrand(); }
}

static void quantise(const double *re, const double *im, size_t n, int16_t *iq, double limit)
{
    for (size_t s = 0; s < n; s++) {
        double v[2] = { re[s], im[s] };
        for (int k = 0; k < 2; k++) {
            double x = v[k] > limit - 1 ? limit - 1 : v[k] < -limit ? -limit : v[k];
            iq[2 * s + k] = (int16_t)lrint(x);
        }
    }
}

// The S3 receive word of raw sample s, with rubbish in the 12 unused bits. Takes nothing from urand, so
// the other tests keep their random data.
static uint32_t raw_word(int i, int q, size_t s)
{
    return ((uint32_t)(s * 2654435761u) & 0xFFF00000u) | ((uint32_t)(i & 0x3ff) << 10) | (uint32_t)(q & 0x3ff);
}

static double s_re[46080], s_im[46080];
static int16_t s_iq[46080 * 2], s_ch37[CFO_WIN_MAX * 2], s_ch38[CFO_WIN_MAX * 2];
static cfo_work_t *s_work;

static void clear(void) { memset(s_re, 0, sizeof(s_re)); memset(s_im, 0, sizeof(s_im)); }

// Cramer-Rao bound of this packet's offset at p->mid, seen in a window of n samples at 4 MS/s, with
// phase, frequency, modulation index, symbol timing and linear drift all unknown.
static double packet_bound_hz(const pkt_t *p, size_t n, double snr_db)
{
    const double sg = sqrt(log(2.0)) / (2 * PI * 0.5);
    double m[5][6] = { { 0 } };              // Fisher matrix, and the unit vector of the frequency
    m[1][5] = 1;
    for (size_t s = 0; s < n; s++) {
        double t = s / 4.0, x = t - p->t0 * 1e6;            // us, symbols
        if (x < 0 || x >= p->nbits) continue;
        int k0 = (int)x >= 2 ? (int)x - 2 : 0;
        double data = p->cum[k0], slope = 0;
        for (int k = k0; k <= (int)x + 2 && k < p->nbits; k++) {
            int a = p->bit[k] ? 1 : -1;
            data += a * pulse_int(x - k);
            slope += a * 0.5 * (erf((x - k) / (sqrt(2.0) * sg)) - erf((x - k - 1) / (sqrt(2.0) * sg)));
        }
        // derivatives of the phase by: phase, frequency (MHz), index, timing (symbols), drift (MHz/us)
        double tm = x - p->mid * 1e6;
        double d[5] = { 1, 2 * PI * tm, PI * data, -PI * p->h * slope, PI * tm * tm };
        for (int i = 0; i < 5; i++)
            for (int j = 0; j < 5; j++) m[i][j] += d[i] * d[j] * pow(10, snr_db / 10) / 2;   // A^2 / var
    }
    for (int i = 0; i < 5; i++) {            // Gauss-Jordan; the matrix is positive definite
        for (int r = 0; r < 5; r++) {
            if (r == i) continue;
            double f = m[r][i] / m[i][i];
            for (int j = i; j < 6; j++) m[r][j] -= f * m[i][j];
        }
    }
    return sqrt(m[1][5] / m[1][1]) * 1e6;
}

// Tone of known phase pattern: n samples at 1 MS/s. Not the bound for these packets: their modulation
// index is unknown to the receiver, and the trend of the data phase then looks like a carrier offset.
static double bound_known_index_hz(double snr_db, double n)
{
    double s = pow(10, snr_db / 10);
    return sqrt(6 / (4 * PI * PI * s * n * (n * n - 1))) * 1e6;
}

// One packet at a random place in a 4 MS/s window. cut: the window ends right after the address.
// drift: the carrier moves linearly, by up to this many Hz in the 376 us of the longest packet.
static size_t one_window(pkt_t *p, int data_len, double snr, bool cut, double drift)
{
    make_packet(p, 37, data_len);
    p->mid = (cut ? 104 : p->nbits) / 2.0 * 1e-6;     // middle of the symbols the receiver uses
    if (drift > 0) p->rate = (urand() * 2 - 1) * drift / 376e-6;
    double start = 1000 + 4 * urand();      // samples
    p->t0 = start / 4e6;
    size_t n = cut ? (size_t)ceil(start + 104 * 4) : (size_t)ceil(start + p->nbits * 4) + 200;
    double amp = AMP * CFO_DDC_GAIN;
    clear();
    add_packet(s_re, s_im, n, 4e6, p, 0, amp);
    add_noise(s_re, s_im, n, 4e6, amp, snr);
    quantise(s_re, s_im, n, s_iq, 32768);
    return n;
}

static void stat_case(int trials, int data_len, double snr, bool cut, int sym,
                      int min_found, double max_ratio, double drift)
{
    int found = 0;
    double se = 0, sn = 0, sb = 0, sr = 0;
    for (int i = 0; i < trials; i++) {
        pkt_t p;
        size_t n = one_window(&p, data_len, snr, cut, drift);
        cfo_hit_t h[4];
        int nh = cfo_scan_ble(s_iq, n, 37, h, 4, s_work);
        for (int k = 0; k < nh; k++) assert(memcmp(h[k].mac, p.mac, 6) == 0);   // never a wrong MAC
        if (nh != 1 || h[0].crc_ok == cut) continue;
        assert(h[0].channel == 37 && h[0].sigma_hz >= 1);
        assert(fabs(h[0].rssi_dbm - (10 * log10(AMP * AMP) - 96)) <= 2.0);
        double e = h[0].cfo_hz - p.cfo;
        se += e * e;
        sn += e * e / ((double)h[0].sigma_hz * h[0].sigma_hz);
        double b = packet_bound_hz(&p, n, snr);
        sb += b * b;
        sr += e * e / (b * b);
        found++;
    }
    double rmse = sqrt(se / found), norm = sqrt(sn / found);
    double bound = sqrt(sb / found), ratio = sqrt(sr / found);    // ratio: RMS of error / own bound
    printf("cfo: snr=%.0f n=%d rmse=%.1f bound_known_index=%.1f bound=%.1f ratio=%.2f found=%d/%d err/sigma=%.2f"
           " drift=%.0f\n", snr, sym, rmse, bound_known_index_hz(snr, sym), bound, ratio, found, trials, norm, drift);
    assert(found >= min_found);
    assert(ratio <= max_ratio);
    assert(norm >= 0.5 && norm <= 2.0);
}

static void test_noise(void)
{
    cfo_hit_t h[4];
    for (int i = 0; i < 200; i++) {
        double amp = AMP * CFO_DDC_GAIN;
        clear();
        add_noise(s_re, s_im, CFO_WIN_MAX, 4e6, amp, 20);
        quantise(s_re, s_im, CFO_WIN_MAX, s_iq, 32768);
        assert(cfo_scan_ble(s_iq, CFO_WIN_MAX, 37, h, 4, s_work) == 0);
        // Same with a loud stretch of noise, which opens the energy gate and reaches the search.
        for (size_t s = 2000; s < 3500; s++) { s_iq[2 * s] *= 4; s_iq[2 * s + 1] *= 4; }
        assert(cfo_scan_ble(s_iq, CFO_WIN_MAX, 38, h, 4, s_work) == 0);
    }
    printf("cfo: noise windows=200 hits=0\n");
}

static void test_bad_crc_dropped(void)
{
    pkt_t p;
    make_packet(&p, 37, 20);
    p.bit[p.nbits - 30] ^= 1;               // one payload bit
    for (int i = 0; i < p.nbits; i++) p.cum[i + 1] = p.cum[i] + (p.bit[i] ? 1 : -1);
    p.t0 = 500 / 4e6;
    clear();
    add_packet(s_re, s_im, 3000, 4e6, &p, 0, 2000);
    add_noise(s_re, s_im, 3000, 4e6, 2000, 25);
    quantise(s_re, s_im, 3000, s_iq, 32768);
    cfo_hit_t h[4];
    assert(cfo_scan_ble(s_iq, 3000, 37, h, 4, s_work) == 0);
}

// A few samples short of the whole PDU: no CRC to check, so the header and address path takes it.
static void test_just_short(void)
{
    int found = 0;
    for (int i = 0; i < 100; i++) {
        pkt_t p;
        make_packet(&p, 37, i % 32);
        double start = 1000 + 4 * urand();
        p.t0 = start / 4e6;
        size_t n = (size_t)ceil(start + p.nbits * 4) - 4;
        clear();
        add_packet(s_re, s_im, n, 4e6, &p, 0, 2000);
        add_noise(s_re, s_im, n, 4e6, 2000, 20);
        quantise(s_re, s_im, n, s_iq, 32768);
        cfo_hit_t h[4];
        int nh = cfo_scan_ble(s_iq, n, 37, h, 4, s_work);
        for (int k = 0; k < nh; k++) assert(!h[k].crc_ok && memcmp(h[k].mac, p.mac, 6) == 0);
        found += nh == 1;
    }
    printf("cfo: 4 samples short, found=%d/100\n", found);
    assert(found >= 98);
}

// Scans exactly n samples of a buffer of that size, so a sanitiser sees any read past it.
static int scan_exact(size_t n, const pkt_t *p)
{
    int16_t *iq = malloc(n ? n * 2 * sizeof(*iq) : 1);
    assert(iq != NULL);
    memcpy(iq, s_iq, n * 2 * sizeof(*iq));
    cfo_hit_t h[4];
    int nh = cfo_scan_ble(iq, n, 37, h, 4, s_work);
    for (int k = 0; k < nh; k++) assert(memcmp(h[k].mac, p->mac, 6) == 0);
    free(iq);
    return nh;
}

static void test_edges(void)
{
    static const size_t len[] = { 0, 1, 411, 412, 413, 414, 415, 416, 417, 4607, 4608, 4609, 9000 };
    pkt_t p;
    for (size_t i = 0; i < sizeof(len) / sizeof(len[0]); i++) {
        make_packet(&p, 37, 0);
        p.t0 = 2 / 4e6;
        clear();
        add_packet(s_re, s_im, 9000, 4e6, &p, 0, 2000);
        add_noise(s_re, s_im, 9000, 4e6, 2000, 20);
        quantise(s_re, s_im, 9000, s_iq, 32768);
        scan_exact(len[i], &p);
    }

    // The window starts inside the packet: preamble, then access address, then more are gone.
    for (int cut = 1; cut <= 400; cut += 3) {
        make_packet(&p, 37, 5);
        p.t0 = -cut / 4e6;
        clear();
        add_packet(s_re, s_im, 1500, 4e6, &p, 0, 2000);
        add_noise(s_re, s_im, 1500, 4e6, 2000, 20);
        quantise(s_re, s_im, 1500, s_iq, 32768);
        scan_exact(1500, &p);
    }

    // Header byte 0 and length that no AdvA-first legacy PDU has. The window ends a few samples after the
    // address, so no CRC is checked and only header_ok can reject. The first entry is legal: it must be found.
    static const uint8_t bad[][2] = {
        { 0x42, 6 },
        { 0x42, 5 }, { 0x42, 38 }, { 0x42, 63 }, { 0x42, 255 }, { 0x40, 5 },
        { 0x41, 6 }, { 0x41, 13 }, { 0x43, 12 }, { 0x45, 34 }, { 0x47, 20 }, { 0x4F, 20 },
    };
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        make_packet(&p, 37, 0);
        uint16_t flip = (uint16_t)((0x42 ^ bad[i][0]) | ((6 ^ bad[i][1]) << 8));   // whitening is XOR
        for (int k = 0; k < 16; k++) p.bit[40 + k] ^= (flip >> k) & 1u;
        for (int k = 0; k < p.nbits; k++) p.cum[k + 1] = p.cum[k] + (p.bit[k] ? 1 : -1);
        p.t0 = 500 / 4e6;
        clear();
        size_t n = 500 + 104 * 4 + 4;
        add_packet(s_re, s_im, n, 4e6, &p, 0, 2000);
        add_noise(s_re, s_im, n, 4e6, 2000, 20);
        quantise(s_re, s_im, n, s_iq, 32768);
        assert(scan_exact(n, &p) == (i == 0));
    }
    printf("cfo: edges ok\n");
}

static void test_two_in_a_row(void)
{
    pkt_t a, b;
    make_packet(&a, 37, 10);
    make_packet(&b, 37, 25);
    a.t0 = 200.3 / 4e6;
    b.t0 = 2500.9 / 4e6;
    clear();
    add_packet(s_re, s_im, CFO_WIN_MAX, 4e6, &a, 0, 2000);
    add_packet(s_re, s_im, CFO_WIN_MAX, 4e6, &b, 0, 2000);
    add_noise(s_re, s_im, CFO_WIN_MAX, 4e6, 2000, 20);
    quantise(s_re, s_im, CFO_WIN_MAX, s_iq, 32768);
    cfo_hit_t h[4];
    assert(cfo_scan_ble(s_iq, CFO_WIN_MAX, 37, h, 4, s_work) == 2);
    assert(h[0].crc_ok && h[1].crc_ok);
    assert(memcmp(h[0].mac, a.mac, 6) == 0 && memcmp(h[1].mac, b.mac, 6) == 0);
    assert(fabs(h[0].cfo_hz - a.cfo) < 100 && fabs(h[1].cfo_hz - b.cfo) < 100);
    assert(cfo_scan_ble(s_iq, CFO_WIN_MAX, 37, h, 1, s_work) == 1);
    assert(cfo_scan_ble(s_iq, CFO_WIN_MAX, 36, h, 4, s_work) == 0);
    assert(cfo_scan_ble(s_iq, 0, 37, h, 4, s_work) == 0);
}

// s_iq (10-bit values) as capture words, down-converted.
static void ddc_iq(size_t n, int16_t *ch37_iq, int16_t *ch38_iq)
{
    static uint32_t w[46080];
    for (size_t s = 0; s < n; s++) w[s] = raw_word(s_iq[2 * s], s_iq[2 * s + 1], s);
    cfo_ddc_words(w, n, ch37_iq, ch38_iq);
}

// Every output of the fixed point down-converter against the same filter in double.
static void check_ddc(const uint32_t *w, size_t n)
{
    static int16_t g37[2 * 4800 + 2], g38[2 * 4800 + 2];
    memset(g37, 0x55, sizeof(g37));
    memset(g38, 0x55, sizeof(g38));
    cfo_ddc_words(w, n, g37, g38);
    assert(g37[n / 5] == 0x5555 && g38[n / 5] == 0x5555);          // nothing past the end
    for (size_t o = 0; o < n / 10; o++) {
        double want[4] = { 0 };                                    // 37 I, 37 Q, 38 I, 38 Q
        for (int k = 0; k < 10; k++) {
            int i = (int)((w[10 * o + k] >> 10) & 0x3ff), q = (int)(w[10 * o + k] & 0x3ff);
            i -= i >= 512 ? 1024 : 0;
            q -= q >= 512 ? 1024 : 0;
            double c = cos(2 * PI * 0.3 * k), sn = sin(2 * PI * 0.3 * k);
            want[0] += i * c - q * sn;
            want[1] += i * sn + q * c;
            want[2] += i * c + q * sn;
            want[3] += q * c - i * sn;
        }
        const int got[4] = { g37[2 * o], g37[2 * o + 1], g38[2 * o], g38[2 * o + 1] };
        for (int j = 0; j < 4; j++) assert(fabs(got[j] - want[j]) <= 1.0);
    }
}

static void test_ddc_words(void)
{
    static uint32_t w[46080], clean[46080];
    static int16_t a37[2 * CFO_WIN_MAX], a38[2 * CFO_WIN_MAX], b37[2 * CFO_WIN_MAX], b38[2 * CFO_WIN_MAX];
    for (size_t s = 0; s < 46080; s++) {
        clean[s] = (uint32_t)(urand() * 1048576.0);
        w[s] = clean[s] | ((uint32_t)(urand() * 4096.0) << 20);
    }
    check_ddc(w, 46080);
    for (size_t n = 0; n <= 200; n += 10) check_ddc(w + n, n);
    cfo_ddc_words(w, 46080, a37, a38);
    cfo_ddc_words(clean, 46080, b37, b38);
    assert(memcmp(a37, b37, sizeof(a37)) == 0 && memcmp(a38, b38, sizeof(a38)) == 0);

    // Full scale, with the signs that drive each of the four sums and each output to its largest value.
    for (int pat = 0; pat < 16; pat++) {
        for (int k = 0; k < 40; k++) {
            double c = cos(2 * PI * 0.3 * k), sn = sin(2 * PI * 0.3 * k);
            int i = ((pat & 1 ? sn : c) >= 0) == !(pat & 2) ? 511 : -512;
            int q = ((pat & 4 ? sn : c) >= 0) == !(pat & 8) ? 511 : -512;
            w[k] = raw_word(i, q, (size_t)k);
        }
        check_ddc(w, 40);
    }
    printf("cfo: ddc words ok\n");
}

static void test_ddc(void)
{
    pkt_t a, b;
    make_packet(&a, 37, 31);
    make_packet(&b, 38, 31);
    a.t0 = 100e-6;
    b.t0 = 250.13e-6;                        // overlaps a (376 us long)
    double amp = 150;
    clear();
    add_packet(s_re, s_im, 46080, 40e6, &a, -12e6, amp);
    add_packet(s_re, s_im, 46080, 40e6, &b, 12e6, amp);
    add_noise(s_re, s_im, 46080, 40e6, amp, 20);
    quantise(s_re, s_im, 46080, s_iq, 512);
    ddc_iq(46080, s_ch37, s_ch38);

    // Stateless: aligned pieces give the same samples.
    static uint32_t w[46080];
    static int16_t p37[CFO_WIN_MAX * 2], p38[CFO_WIN_MAX * 2];
    for (size_t s = 0; s < 46080; s++) w[s] = raw_word(s_iq[2 * s], s_iq[2 * s + 1], s);
    cfo_ddc_words(w, 1230, p37, p38);
    cfo_ddc_words(w + 1230, 46080 - 1230, p37 + 2 * 123, p38 + 2 * 123);
    assert(memcmp(p37, s_ch37, sizeof(p37)) == 0 && memcmp(p38, s_ch38, sizeof(p38)) == 0);

    cfo_hit_t h[4];
    const int16_t *chan[2] = { s_ch37, s_ch38 };
    const pkt_t *want[2] = { &a, &b };
    for (int c = 0; c < 2; c++) {
        assert(cfo_scan_ble(chan[c], CFO_WIN_MAX, (uint8_t)(37 + c), h, 4, s_work) == 1);
        assert(h[0].crc_ok && h[0].channel == 37 + c);
        assert(memcmp(h[0].mac, want[c]->mac, 6) == 0);
        assert(fabs(h[0].cfo_hz - want[c]->cfo) < 30);
        assert(fabs(h[0].rssi_dbm - (10 * log10(amp * amp) - 96)) <= 2.0);
        printf("cfo: ddc ch%d err=%.1f sigma=%u\n", 37 + c, h[0].cfo_hz - want[c]->cfo, h[0].sigma_hz);
    }
}

// A crystal 10 ppm fast with the LO retuned for it: the sample clock is still fast, and the fixed 12 MHz
// mixers then split one device's offset between the two channels.
static void test_clock_error(void)
{
    const int32_t ppb = 10000;
    const double fs = 40e6 * (1 + ppb * 1e-9);
    enum { TRIALS = 20 };
    double gap = 0, norm = 0;
    for (int i = 0; i < TRIALS; i++) {
        pkt_t a, b;
        make_packet(&a, 37, 31);
        make_packet(&b, 38, 31);
        b.cfo = a.cfo;                       // one crystal
        a.t0 = 100e-6;
        b.t0 = 600.13e-6;
        clear();
        add_packet(s_re, s_im, 46080, fs, &a, -12e6, 150);
        add_packet(s_re, s_im, 46080, fs, &b, 12e6, 150);
        add_noise(s_re, s_im, 46080, fs, 150, 20);
        quantise(s_re, s_im, 46080, s_iq, 512);
        ddc_iq(46080, s_ch37, s_ch38);
        cfo_hit_t h37, h38;
        assert(cfo_scan_ble(s_ch37, CFO_WIN_MAX, 37, &h37, 1, s_work) == 1);
        assert(cfo_scan_ble(s_ch38, CFO_WIN_MAX, 38, &h38, 1, s_work) == 1);
        gap += h37.cfo_hz - h38.cfo_hz;
        double d = h37.cfo_hz + cfo_rx_correction_hz(37, 0, ppb) - h38.cfo_hz - cfo_rx_correction_hz(38, 0, ppb);
        norm += d * d / ((double)h37.sigma_hz * h37.sigma_hz + (double)h38.sigma_hz * h38.sigma_hz);
    }
    gap /= TRIALS;
    norm = sqrt(norm / TRIALS);
    printf("cfo: clock +10 ppm, 37 minus 38 uncorrected=%.1f Hz, corrected err/sigma=%.2f\n", gap, norm);
    assert(fabs(gap - 240) < 15);
    assert(norm <= 1.3);
    assert(cfo_rx_correction_hz(37, -300, ppb) == -420 && cfo_rx_correction_hz(38, -300, ppb) == -180);
    assert(cfo_rx_correction_hz(37, 0, -ppb) == 120 && cfo_rx_correction_hz(38, 0, 0) == 0);
}

// The first run of a capture sits in the ring the output goes back into, as on the S3, so reading a
// word after it was overwritten shows as wrong samples.
typedef struct {
    const uint32_t *ring, *all;
    uint32_t start;
    size_t first;              // words held in the ring
} cap_t;

// Hands out words where they lie, as sdr_cfo.c does, and a copy only across the end of the ring or of the
// ring's part of the capture.
static const uint32_t *cap_read(const void *ctx, size_t from, size_t n, uint32_t *scratch)
{
    const cap_t *c = ctx;
    if (from >= c->first) return c->all + from;
    size_t at = (c->start + from) % CFO_RING_WORDS;
    if (from + n <= c->first && at + n <= CFO_RING_WORDS) return c->ring + at;
    for (size_t k = 0; k < n; k++, from++) {
        scratch[k] = from < c->first ? c->ring[(c->start + from) % CFO_RING_WORDS] : c->all[from];
    }
    return scratch;
}

static void test_ddc_capture(void)
{
    static uint32_t all[48000], ring[CFO_RING_WORDS];
    static int16_t w37[2 * 4800], w38[2 * 4800], g37[2 * CFO_WIN_MAX], g38[2 * CFO_WIN_MAX];
    for (int i = 0; i < 48000; i++) {
        int in = (int)(urand() * 1024) - 512, q = (int)(urand() * 1024) - 512;
        all[i] = raw_word(in, q, (size_t)i);
    }
    static const struct { size_t count; uint32_t start; } k[] = {
        { 46080, 0 }, { 46080, 16000 }, { 47000, 7 }, { 12345, 16383 }, { 161, 200 }, { 9, 0 },
    };
    for (size_t i = 0; i < sizeof(k) / sizeof(k[0]); i++) {
        size_t used = (k[i].count < CFO_WIN_MAX * 10 ? k[i].count : CFO_WIN_MAX * 10) / 10 * 10;
        cap_t c = { ring, all, k[i].start, k[i].count < 15483 ? k[i].count : 15483 };
        for (size_t s = 0; s < c.first; s++) ring[(c.start + s) % CFO_RING_WORDS] = all[s];
        memset(g37, 0, sizeof(g37));
        memset(g38, 0, sizeof(g38));
        assert(cfo_ddc_capture(cap_read, &c, k[i].count, ring, c.start, g37, g38) == used / 10);
        cfo_ddc_words(all, used, w37, w38);
        assert(memcmp(g37, w37, used / 10 * 4) == 0 && memcmp(g38, w38, used / 10 * 4) == 0);
    }
    printf("cfo: capture split ok\n");
}

static cfo_hit_t mk_hit(uint32_t id, int32_t cfo, uint16_t sigma)
{
    cfo_hit_t h = { .cfo_hz = cfo, .sigma_hz = sigma, .rssi_dbm = -60, .channel = 37, .crc_ok = true };
    memcpy(h.mac, &id, sizeof(id));
    return h;
}

static void test_agg(void)
{
    static cfo_agg_t a;
    cfo_agg_init(&a);
    cfo_hit_t h = mk_hit(1, 10000, 40), out;
    assert(cfo_agg_add(&a, &h, 0, &out));
    assert(out.cfo_hz == 10158 && out.sigma_hz == 41 && memcmp(out.mac, h.mac, 6) == 0);
    assert(!cfo_agg_add(&a, &h, 1000, &out));
    assert(cfo_agg_add(&a, &h, 5000, &out));
    assert(out.sigma_hz < 40 && out.cfo_hz == 10158);

    cfo_agg_init(&a);
    h = mk_hit(2, 10000, 40);
    assert(cfo_agg_add(&a, &h, 0, &out));
    assert(!cfo_agg_add(&a, &h, 100, &out));
    h = mk_hit(2, 11000, 400);
    assert(cfo_agg_add(&a, &h, 5000, &out));
    assert(out.cfo_hz >= 10158 && out.cfo_hz <= 10178);

    // One 20 ppm crystal measures differently per channel, and reads the same at the reference.
    cfo_agg_init(&a);
    h = mk_hit(3, 48040, 10);                       // 20 ppm of 2402 MHz
    assert(cfo_agg_add(&a, &h, 0, &out));
    assert(abs(out.cfo_hz - 48800) <= 1);           // 20 ppm of CFO_REF_MHZ
    h = mk_hit(3, 49600, 10); h.channel = 39;       // 20 ppm of 2480 MHz
    assert(cfo_agg_add(&a, &h, 5000, &out));
    assert(out.channel == 39 && abs(out.cfo_hz - 48800) <= 1);

    // Full table: the device seen longest ago goes.
    cfo_agg_init(&a);
    for (uint32_t i = 0; i < CFO_AGG_SLOTS; i++) {
        h = mk_hit(100 + i, 0, 10);
        assert(cfo_agg_add(&a, &h, 1000 + i, &out));
    }
    h = mk_hit(100, 0, 10);
    assert(!cfo_agg_add(&a, &h, 2000, &out));       // device 100 is now the freshest
    h = mk_hit(999, 0, 10);
    assert(cfo_agg_add(&a, &h, 2001, &out));        // replaces 101
    h = mk_hit(100, 0, 10);
    assert(!cfo_agg_add(&a, &h, 2002, &out));       // still known
    h = mk_hit(101, 0, 10);
    assert(cfo_agg_add(&a, &h, 2003, &out));        // forgotten, so a first hit again
    printf("cfo: agg ok\n");
}

int main(void)
{
    s_work = malloc(cfo_work_size());
    assert(s_work != NULL);
    stat_case(500,  0, 20, true,  104, 495, 1.2, 0);
    stat_case(500,  0, 12, true,  104, 450, 1.3, 0);
    stat_case(300, 31, 20, false, 376, 294, 1.2, 0);
    stat_case(300, 31, 20, false, 376, 294, 1.2, 5000);
    stat_case(500,  0, 20, true,  104, 495, 1.2, 5000);
    test_noise();
    test_bad_crc_dropped();
    test_two_in_a_row();
    test_ddc();
    test_ddc_capture();
    test_clock_error();
    test_agg();
    test_just_short();
    test_edges();
    test_ddc_words();
    free(s_work);
    printf("OK\n");
    return 0;
}
