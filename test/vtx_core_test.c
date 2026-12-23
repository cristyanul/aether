// The drone decisions of the S3 against packet schedules: ELRS control links, Bluetooth Classic, video and phone
// uploads outside 2.4 GHz. A signal on air is taken to be seen; the radio itself is not simulated.
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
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

static uint32_t s_key;
static int hop(uint32_t x, int n)
{
    x ^= s_key; x *= 2654435761u; x ^= x >> 15; x *= 2246822519u; x ^= x >> 13; x *= 3266489917u; x ^= x >> 16;
    return (int)(x % (uint32_t)n);
}

// ELRS: a packet of `air` s every `period` s, 80 channels from 2400.4 MHz, a hop every `hold` packets. The
// rates and holds are those of the ExpressLRS source, the packet lengths are estimates.
// Bluetooth (hold 0): a packet of `air` s, 0.3 ms later the answer of `reply` s, each on a channel of its own,
// one of `chans` that the link uses (79, or fewer where it avoids Wi-Fi).
typedef struct { const char *name; double period, air, reply; int hold, chans; } link_t;

// MHz on air at time t, 0 for none.
static double on_air(const link_t *l, double t)
{
    uint32_t n = (uint32_t)(t / l->period);
    double at = t - n * l->period;
    if (l->hold) return at < l->air ? 2400.4 + hop(n / (uint32_t)l->hold, 80) : 0;
    int first = (79 - l->chans) / 2;
    if (at < l->air) return 2402 + first + hop(2 * n, l->chans);
    at -= l->air + 0.0003;
    return at >= 0 && at < l->reply ? 2402 + first + hop(2 * n + 1, l->chans) : 0;
}

static int cmp(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

// Runs of 11 minutes with a report. *p95: seconds after which 95 % of all runs had one, 0 if fewer did.
static int runs_found(const link_t *l, double *p95)
{
    double after[RUNS];
    int found = 0;
    for (int run = 0; run < RUNS; run++) {
        fhss_t f = {0};
        s_key = (uint32_t)(unit() * 4294967296.0);
        double phase = unit() * 3;
        for (int s = 0; s < SWEEPS; s++) {
            fhss_begin(&f);
            for (int b = 0; b < FHSS_BURSTS; b++) {
                double mhz = on_air(l, phase + s * SWEEP_S + fhss_at_us[b] * 1e-6 + unit() * 1e-4);
                // sdr_spec.c looks for a peak in 12 channels of 2 MHz, 2428 to 2452 MHz.
                fhss_burst(&f, mhz >= 2428 && mhz < 2452 ? (int)((mhz - 2424) / 2) : -1);
            }
            if (fhss_found(&f)) {
                after[found++] = (s + 1) * SWEEP_S;
                break;
            }
        }
    }
    qsort(after, (size_t)found, sizeof(after[0]), cmp);
    int k = RUNS * 95 / 100;
    *p95 = found >= k ? after[k - 1] : 0;
    printf("%-34s %3d of %d runs, 95 %% within %.0f s\n", l->name, found, RUNS, *p95);
    return found;
}

static void test_control_links(void)
{
    static const link_t elrs[] = {
        { "ELRS 500 Hz", .002,    .0016, 0, 4, 0 },
        { "ELRS 333 Hz", .003003, .0024, 0, 4, 0 },
        { "ELRS 250 Hz", .004,    .0032, 0, 4, 0 },
        { "ELRS 150 Hz", .006666, .0055, 0, 4, 0 },
        { "ELRS 100 Hz", .010,    .0076, 0, 4, 0 },
        { "ELRS 50 Hz",  .020,    .0095, 0, 2, 0 },
    };
    for (int i = 0; i < 6; i++) {
        double p95;
        int found = runs_found(&elrs[i], &p95);
        assert(found == RUNS);
        // 500 to 150 Hz: 95 % within 40 s. 100 Hz misses that, it stays 40 ms on a channel, so a sweep shows
        // only one or two; 50 Hz is off the air half the time on top.
        assert(p95 > 0 && p95 <= (i < 4 ? 40 : i == 4 ? 55 : 100));
    }
}

static void test_bluetooth(void)
{
    static const link_t bt[] = {
        { "Bluetooth music, 23 % on air", .0131,  .0029,  .00013, 0, 79 },
        { "Bluetooth music, 39 % on air", .00777, .0029,  .00013, 0, 79 },
        { "Bluetooth call",               .00375, .00054, .00054, 0, 79 },
        // Known limit, in docs/limits.md: next to busy Wi-Fi a link uses fewer channels, down to 20, and then
        // a call meets the same one twice more often. No assert, only shown.
        { "Bluetooth call, 40 channels",  .00375, .00054, .00054, 0, 40 },
        { "Bluetooth call, 20 channels",  .00375, .00054, .00054, 0, 20 },
    };
    double p95;
    assert(runs_found(&bt[0], &p95) == 0);
    assert(runs_found(&bt[1], &p95) == 0);
    assert(runs_found(&bt[2], &p95) <= RUNS / 100);
    (void)runs_found(&bt[3], &p95);
    (void)runs_found(&bt[4], &p95);
}

static void test_bursts(void)
{
    for (int b = 1; b < FHSS_BURSTS; b++) assert(fhss_at_us[b] - fhss_at_us[b - 1] > FHSS_GAP_US);

    // One loud channel is no hopping, and channels of long ago do not count.
    fhss_t f = {0};
    for (int s = 0; s < 50; s++) {
        fhss_begin(&f);
        for (int b = 0; b < FHSS_BURSTS; b++) fhss_burst(&f, 5);
        assert(!fhss_found(&f));
    }
    for (int ch = 0; ch < 12; ch++) {
        fhss_begin(&f);
        assert(!fhss_burst(&f, ch) && fhss_burst(&f, ch));
        for (int s = 1; s < 3; s++) fhss_begin(&f);
        assert(!fhss_found(&f));
    }
    // A pause between two bursts, or a lost one, is not "in a row".
    f = (fhss_t){0};
    fhss_begin(&f);
    for (int ch = 2; ch < 8; ch++) assert(!fhss_burst(&f, ch) && !fhss_burst(&f, -1) && !fhss_burst(&f, ch));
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
    test_control_links();
    test_bluetooth();
    test_bursts();
    test_spots();
    printf("OK\n");
    return 0;
}
