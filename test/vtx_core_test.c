// The drone decisions of the S3 against packet schedules: ELRS control links, Bluetooth, Zigbee, video and phone
// uploads outside 2.4 GHz. What a burst shows comes from the real spectrum code on simulated signals: every kind
// of signal is captured LOOKS times on each channel, and the schedules draw from those. Nothing is measured.
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "drone_detect.h"
#include "spec_core.h"
#include "../sentinel_s3/main/vtx_core.h"

#define RUNS    2000
#define SWEEP_S 3.3
#define SWEEPS  200                         // 11 minutes

static uint64_t s_rnd = 88172645463325252ull;
static double unit(void)
{
    s_rnd ^= s_rnd << 13; s_rnd ^= s_rnd >> 7; s_rnd ^= s_rnd << 17;
    return (double)(s_rnd >> 11) / 9007199254740992.0;
}

// ---- what a burst shows ----

#define PI2     6.283185307
#define BURST   1024                        // FHSS_N in sdr_spec.c
#define LOOKS   60
#define FIRST   2426                        // MHz, the lowest channel that is simulated
#define CHANS   29

// LoRa with 812.5 kHz and spreading factor 5 to 8 (ELRS), GFSK at 1 and 2 Mbit/s (BLE), GFSK with less
// deviation (Bluetooth calls), 8-phase (Bluetooth music), and 802.15.4's 2 Mchip/s.
typedef enum { LORA5, LORA6, LORA7, LORA8, LE1M, LE2M, BR, EDR, ZIGBEE, KINDS } kind_t;

typedef struct { bool ok; int khz; } look_t;
static look_t s_look[KINDS][CHANS][LOOKS];

// Offset from the channel's centre in kHz, for each sample.
static void modulate(kind_t kind, float *khz)
{
    if (kind <= LORA8) {
        double symbol = (32 << kind) / 812.5e3 * 40e6, at = unit() * symbol, start = unit();
        for (int i = 0; i < BURST; i++) {
            double x = start + at / symbol;
            khz[i] = (float)((x - floor(x) - 0.5) * 812.5);
            if (++at >= symbol) { at -= symbol; start = unit(); }
        }
        return;
    }
    double len = kind == LE2M || kind == ZIGBEE ? 20 : 40;          // samples to a symbol
    double dev = (kind == LE1M ? 250 : kind == BR ? 160 : 500) * (0.9 + 0.2 * unit());
    double sigma = 0.53 * len, at = unit() * len;                   // the Gaussian filter, BT = 0.5
    float sym[BURST / 20 + 3];
    for (size_t i = 0; i < sizeof(sym) / sizeof(sym[0]); i++) {
        sym[i] = (float)(kind == EDR ? 125 * ((int)(unit() * 8) - 3) : unit() < 0.5 ? -dev : dev);
    }
    for (int i = 0; i < BURST; i++) {
        double x = i + at;
        int k = (int)(x / len);
        if (kind == ZIGBEE) { khz[i] = sym[k]; continue; }
        double in = x - k * len;
        float before = (float)(0.5 * erfc(in / (sigma * 1.41421)));
        float after = (float)(0.5 * erfc((len - in) / (sigma * 1.41421)));
        khz[i] = (k ? sym[k - 1] : sym[0]) * before + sym[k + 1] * after + sym[k] * (1 - before - after);
    }
}

static look_t look(kind_t kind, double mhz, double snr_db)
{
    static float khz[BURST];
    static int16_t iq[2 * BURST];
    static spec_acc_t acc;
    float psd[SPEC_FFT_N];
    double phase = 0, amp = 4 * sqrt(2) * pow(10, (snr_db - 16) / 20);     // noise of 4 steps over 40 MHz
    modulate(kind, khz);
    for (int i = 0; i < BURST; i++) {
        phase += PI2 * ((mhz - 2440) * 1000 + khz[i]) / 40000;
        double r = 4 * sqrt(-2 * log(unit() + 1e-12)), a = PI2 * unit();
        double v[2] = { amp * cos(phase) + r * cos(a), amp * sin(phase) + r * sin(a) };
        for (int q = 0; q < 2; q++) iq[2 * i + q] = (int16_t)lround(v[q] > 511 ? 511 : v[q] < -512 ? -512 : v[q]);
    }
    spec_acc_init(&acc);
    spec_acc_add(&acc, iq, BURST, 1.0f);
    int mid = SPEC_FFT_N / 2;
    for (int i = 0; i < SPEC_FFT_N; i++) psd[i] = spec_acc_avg(&acc, i);
    float edge = 0.5f * (psd[mid - 3] + psd[mid + 3]);              // read_psd(2) in sdr_spec.c
    for (int i = mid - 2; i <= mid + 2; i++) psd[i] = edge;
    look_t l = { 0 };
    float power;
    l.ok = fhss_peak(psd, &l.khz, &power);
    return l;
}

// snr_db: in 1 MHz.
static void take_looks(double snr_db, int kinds)
{
    for (int k = 0; k < kinds; k++)
        for (int c = 0; c < CHANS; c++)
            for (int i = 0; i < LOOKS; i++) s_look[k][c][i] = look(k, FIRST + c + (k <= LORA8 ? 0.4 : 0), snr_db);
}

// ---- who sends when ----

static int hop(uint32_t x, uint32_t key, int n)
{
    x ^= key; x *= 2654435761u; x ^= x >> 15; x *= 2246822519u; x ^= x >> 13; x *= 3266489917u; x ^= x >> 16;
    return (int)(x % (uint32_t)n);
}

typedef enum { ELRS, CLASSIC, BLE, NET } plan_t;

// ELRS: a packet of `air` s every `period` s, 80 channels from 2400.4 MHz, a hop every `n` packets. Channels,
// rates and hops are those of the ExpressLRS source (FHSS.cpp, common.cpp); packet lengths are estimates.
// CLASSIC: a packet of `air` s, the answer of `more` s in the next free slot, each on one of `n` channels.
// BLE: connection events of `more` s, each on one of 37 channels on even MHz; packets of 2.1 ms every 2.5 ms.
// NET: 802.15.4 on `n` MHz, a packet of `air` s in `more` of all periods.
typedef struct { plan_t plan; kind_t kind; double period, air, more; int n; } link_t;
typedef struct { const char *name; link_t link[4]; } scene_t;      // the strongest first; period 0: no link

// MHz on air at time t, a whole number (ELRS: 0.4 more), 0 for none.
static int on_air(const link_t *l, double t, uint32_t key)
{
    uint32_t n = (uint32_t)(t / l->period);
    double at = t - n * l->period;
    int low = 2402 + (79 - l->n) / 2;
    switch (l->plan) {
    case ELRS:
        return at < l->air ? 2400 + hop(n / (uint32_t)l->n, key, 80) : 0;
    case CLASSIC:
        if (at < l->air) return low + hop(2 * n, key, l->n);
        at -= ceil(l->air / 0.000625 + 0.2) * 0.000625;
        return at >= 0 && at < l->more ? low + hop(2 * n + 1, key, l->n) : 0;
    case BLE: {
        int ch = hop(n, key, 37);
        return at < l->more && fmod(at, 0.0025) < 0.0021 ? ch < 11 ? 2404 + 2 * ch : 2428 + 2 * (ch - 11) : 0;
    }
    default:
        return at < l->air && hop(n, key, 1000) < l->more * 1000 ? l->n : 0;
    }
}

static int cmp(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

typedef struct { uint32_t key[4]; double phase[4]; int off[4]; } air_t;

static air_t new_air(const scene_t *s)
{
    air_t a;
    for (int i = 0; i < 4; i++) {
        a.key[i] = (uint32_t)(unit() * 4294967296.0);
        a.phase[i] = unit() * 3;
        // Both crystals. The Bluetooth specification allows 150 kHz; the S3's own may add about 24.
        a.off[i] = (int)((2 * unit() - 1) * (s->link[i].plan == ELRS ? 50 : 174));
    }
    return a;
}

// One sweep at time t: true when it reports a control link.
static bool sweep(fhss_t *f, const scene_t *s, const air_t *a, double t)
{
    fhss_begin(f);
    for (int b = 0; b < FHSS_BURSTS; b++) {
        double at = t + fhss_at_us[b] * 1e-6 + unit() * 1e-4;
        int i = 0, mhz = 0;
        for (; i < 4 && s->link[i].period > 0; i++) {
            if ((mhz = on_air(&s->link[i], at + a->phase[i], a->key[i]))) break;
        }
        look_t l = {0};
        if (mhz >= FIRST && mhz < FIRST + CHANS) {
            l = s_look[s->link[i].kind][mhz - FIRST][(int)(unit() * LOOKS)];
        }
        if (l.ok) (void)fhss_burst(f, l.khz + a->off[i]);
        else fhss_no_burst(f);
    }
    return fhss_found(f);
}

static double next_sweep(void) { return SWEEP_S - 0.1 + 0.2 * unit(); }

// Runs of 11 minutes with a report, of RUNS. *p95: seconds after which 95 % of all runs had one, 0 if fewer did.
static int runs_found(const scene_t *s, double *p95)
{
    static double after[RUNS];
    int found = 0;
    for (int run = 0; run < RUNS; run++) {
        fhss_t f = {0};
        air_t a = new_air(s);
        double t = 0;
        for (int w = 0; w < SWEEPS; w++, t += next_sweep()) {
            if (sweep(&f, s, &a, t)) {
                after[found++] = t + SWEEP_S;
                break;
            }
        }
    }
    qsort(after, (size_t)found, sizeof(after[0]), cmp);
    int k = RUNS * 95 / 100;
    *p95 = found >= k ? after[k - 1] : 0;
    printf("  %-38s %4d of %d runs", s->name, found, RUNS);
    if (*p95 > 0) printf(", 95 %% within %.0f s", *p95);
    printf("\n");
    return found;
}

#define CALL(n)     { CLASSIC, BR,  .00375, .00054, .00054, n }
#define WIDE(n)     { CLASSIC, EDR, .0075,  .00054, .00054, n }
#define PAD(n)      { CLASSIC, BR,  .0025,  .0016,  .0002,  n }
#define MUSIC(n)    { CLASSIC, EDR, .0131,  .0029,  .00013, n }
#define LE(kind, interval, event)   { BLE, kind, interval, 0, event, 0 }
#define ZB(mhz, busy)               { NET, ZIGBEE, .005, .0042, busy, mhz }

static const scene_t s_elrs[] = {
    { "ELRS 500 Hz", {{ ELRS, LORA5, .002,    .0016, 0, 4 }} },
    { "ELRS 333 Hz", {{ ELRS, LORA5, .003003, .0024, 0, 4 }} },
    { "ELRS 250 Hz", {{ ELRS, LORA6, .004,    .0032, 0, 4 }} },
    { "ELRS 150 Hz", {{ ELRS, LORA7, .006666, .0055, 0, 4 }} },
    { "ELRS 100 Hz", {{ ELRS, LORA7, .010,    .0076, 0, 4 }} },
    { "ELRS 50 Hz",  {{ ELRS, LORA8, .020,    .0095, 0, 2 }} },
};

static const scene_t s_other[] = {
    { "call, 79 channels", { CALL(79) } },
    { "call, 40 channels", { CALL(40) } },
    { "call, 20 channels", { CALL(20) } },
    { "wideband call, 20 channels", { WIDE(20) } },
    { "music, 79 channels", { MUSIC(79) } },
    { "music, 20 channels", { MUSIC(20) } },
    { "three headsets, 40 channels", { CALL(40), CALL(40), MUSIC(40) } },
    { "controller every 2.5 ms, 79 channels", { PAD(79) } },
    { "controller every 2.5 ms, 40 channels", { PAD(40) } },
    { "controller every 2.5 ms, 20 channels", { PAD(20) } },
    { "BLE 1M, 0.5 of 7.5 ms", { LE(LE1M, .0075, .0005) } },
    { "BLE 1M, 5 of 100 ms", { LE(LE1M, .100, .005) } },
    { "BLE 1M, 5 of 30 ms", { LE(LE1M, .030, .005) } },
    { "BLE 1M, 14 of 15 ms", { LE(LE1M, .015, .014) } },
    { "BLE 1M, 15 of 30 ms", { LE(LE1M, .030, .015) } },
    { "BLE 1M, 28 of 30 ms", { LE(LE1M, .030, .028) } },
    { "BLE 1M, 48 of 50 ms", { LE(LE1M, .050, .048) } },
    { "BLE 2M, 14 of 15 ms", { LE(LE2M, .015, .014) } },
    { "BLE 2M, 15 of 30 ms", { LE(LE2M, .030, .015) } },
    { "BLE 2M, 28 of 30 ms", { LE(LE2M, .030, .028) } },
    { "BLE 2M, 48 of 50 ms", { LE(LE2M, .050, .048) } },
    { "three BLE links", { LE(LE2M, .030, .015), LE(LE2M, .030, .015), LE(LE1M, .030, .015) } },
    { "three Zigbee networks, 5 % busy", { ZB(2430, .05), ZB(2440, .05), ZB(2445, .05) } },
    { "three Zigbee networks, 20 % busy", { ZB(2435, .2), ZB(2445, .2), ZB(2450, .2) } },
};

static void test_control_links(void)
{
    static const int limit[] = { 45, 45, 45, 45, 65, 100 };         // seconds; 50 Hz: no target, a guard only
    double p95;
    for (int i = 0; i < 6; i++) {
        assert(runs_found(&s_elrs[i], &p95) == RUNS);
        assert(p95 > 0 && p95 <= limit[i]);
    }
}

// The C6's side: a link that hops for an hour is one drone, and new only once. Slow links (100 and 50 Hz) can go
// unheard for more than DRONE_STALE_MS, and then count as new again: 0.04 and 0.7 times an hour (500 hours each).
static void test_one_link_is_one_drone(void)
{
    static drone_state_t d;
    for (int i = 0; i < 6; i++) {
        fhss_t f = {0};
        air_t a = new_air(&s_elrs[i]);
        int fresh = 0, reports = 0;
        double quiet = 0, last = 0;
        drone_init(&d);
        for (double t = 0; t < 3600; t += next_sweep()) {
            if (!sweep(&f, &s_elrs[i], &a, t)) continue;
            if (reports++ && t - last > quiet) quiet = t - last;
            last = t;
            fresh += drone_ingest_vtx(&d, FHSS_MHZ, 2, -40, 3, (uint32_t)(t * 1000) + 1);
        }
        printf("  %s for an hour: %d reports, %.0f s apart at most, %d drones, %d new\n", s_elrs[i].name, reports,
               quiet, d.ntracks, fresh);
        assert(d.ntracks == 1);
        assert(fresh == 1 || i >= 4);
    }
}

static void test_bluetooth_and_zigbee(void)
{
    double p95;
    for (size_t i = 0; i < sizeof(s_other) / sizeof(s_other[0]); i++) {
        assert(runs_found(&s_other[i], &p95) <= RUNS / 100);
    }
}

// A weak link takes longer, and one next to a phone call or a BLE transfer is still found. Shown, with a guard.
static void test_harder_links(void)
{
    static const scene_t mixed[] = {
        { "ELRS 250 Hz under a call", { CALL(40), { ELRS, LORA6, .004, .0032, 0, 4 } } },
        { "ELRS 250 Hz under BLE, half the time", { LE(LE1M, .030, .015), { ELRS, LORA6, .004, .0032, 0, 4 } } },
    };
    double p95;
    for (int i = 0; i < 2; i++) assert(runs_found(&mixed[i], &p95) >= RUNS / 2);
    take_looks(18, LORA8 + 1);
    printf("18 dB:\n");
    for (int i = 0; i < 6; i++) assert(runs_found(&s_elrs[i], &p95) >= RUNS * 95 / 100);
}

static void test_bursts(void)
{
    for (int b = 1; b < FHSS_BURSTS; b++) assert(fhss_at_us[b] - fhss_at_us[b - 1] > FHSS_GAP_US);

    // Three ELRS channels, each met twice, are a link; the same on whole MHz is not.
    for (int off = 0; off <= 400; off += 400) {
        fhss_t f = {0};
        fhss_begin(&f);
        for (int ch = 0; ch < 3; ch++) {
            assert(!fhss_burst(&f, 2000 * ch + 2000 + off) && fhss_burst(&f, 2000 * ch + 2000 + off));
        }
        assert(fhss_found(&f) == (off != 0));
        fhss_begin(&f);
        assert(!fhss_found(&f));            // not seen in this sweep
    }
    // One loud channel is no hopping, and channels of long ago do not count.
    fhss_t f = {0};
    for (int s = 0; s < 50; s++) {
        fhss_begin(&f);
        for (int b = 0; b < FHSS_BURSTS; b++) fhss_burst(&f, 3400);
        assert(!fhss_found(&f));
    }
    for (int ch = -5; ch < 6; ch++) {
        fhss_begin(&f);
        fhss_burst(&f, 2000 * ch + 1400);
        fhss_burst(&f, 2000 * ch + 1400);
        for (int s = 1; s < 3; s++) fhss_begin(&f);
        assert(!fhss_found(&f));
    }
    // A pause between two bursts, or a lost one, is not "in a row".
    f = (fhss_t){0};
    fhss_begin(&f);
    for (int khz = 1400; khz < 11000; khz += 2000) {
        assert(!fhss_burst(&f, khz));
        fhss_no_burst(&f);
        assert(!fhss_burst(&f, khz));
    }
    assert(!fhss_found(&f));
}

// A phone's upload on LTE band 7 (or anything else that is loud from `from` to `to` s): reports in 11 minutes.
static int spot_reports(double from, double to)
{
    uint8_t run = 0;
    int reports = 0;
    double phase = unit() * SWEEP_S;
    for (int s = 0; s < SWEEPS; s++) {
        double t = phase + s * SWEEP_S;
        reports += spot_steady(&run, t >= from && t < to);
    }
    return reports;
}

static void test_spots(void)
{
    for (int i = 0; i < 1000; i++) {
        double from = unit() * 600;
        assert(spot_reports(from, from + 6.5) == 0);                    // short: two sweeps at most
        assert(spot_reports(from, from + 3 * SWEEP_S + 0.1) > 0);       // video, found at the third sweep
    }
    assert(spot_reports(0, 1e9) == SWEEPS - 2);                         // and reported as long as it lasts
    uint8_t run = 0;
    for (int s = 0; s < 300; s++) assert(!spot_steady(&run, s % 3));    // on and off
}

int main(void)
{
    test_bursts();
    take_looks(25, KINDS);
    printf("25 dB:\n");
    test_control_links();
    test_one_link_is_one_drone();
    test_bluetooth_and_zigbee();
    test_harder_links();
    test_spots();
    printf("OK\n");
    return 0;
}
