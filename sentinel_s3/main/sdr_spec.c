// sdr_spec.c — Raw-I/Q 40 MS/s spectrum analyzer (spec_core) and wideband VTX / FHSS burst detector
// for the XIAO ESP32S3 SDR Sentinel.
//
// Levels are compared between sweeps and against fixed limits, so the receive gain is fixed: the driver
// offers the hardware AGC or a forced gain table index, and has no way to read back what the AGC chose.

#include "sdr_spec.h"

#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <esp_sdr/esp_sdr.h>
#include "sdr_os.h"
#include "spec_core.h"
#include "vtx_core.h"

extern int32_t esp_sdr_fofs_khz; /* reset kHz sub-offset before whole-MHz sweep */

#define CAPTURES    3           // of a whole bank, 16380 samples each, per sweep centre; cost at sweep()
#define OOB_N       4096        // one capture at each out-of-band spot
#define FHSS_N      512
#define SPEC_BINS   16          // 2400..2480 MHz, 5 MHz per bin
#define OCC_FACTOR  25.1f       // busy: 14 dB above the first capture's floor

#define FHSS_STAGE  3           // the stages of a sweep, each with its own memory of the gain it needs:
#define OOB_STAGE   4           // 0..2 the centres, 3 the FHSS window, 4 and 5 the out-of-band spots
#define STAGES      6
#define LOST_SWEEPS 5           // a centre lost this often in a row is left out
#define LOOKS_GAP_US 12000000   // drone looks further apart than this do not belong together

// Gain table indices, not dB. That a higher index is more gain, and about 1 dB per step, is an assumption
// about Espressif's table, not measured on hardware. HI is used unless a capture would clip, then LO. A
// refused HI falls back to REF, a refused REF to the hardware AGC, whose levels are not comparable.
// shortcut: GAIN_LO is not measured. On the device, lower it if index 30 still clips next to a strong router,
// and raise it if the converter noise at index 30 is above about 2 steps.
#define GAIN_HI     60
#define GAIN_LO     30
#define GAIN_REF    40          // the driver's AGC_DEFAULT_INDEX: the index the dBm constant is meant for
#define GAIN_STEP_DB 1.0f
// Vendor rx_bandwidth.h: 3 dB down at about +/-16.5 MHz, so the outer bins used of a centre read about 3 dB
// low, not flat.
#define LPF_16MHZ   16

// Accumulator and averages, 1.8 KB: too large for the stack and static RAM is short, so they sit in DAC
// bank 1. The bursts here are captured into bank 0, and every other bank user runs in this task, between
// sweeps.
typedef struct {
    spec_acc_t acc;
    float      psd[SPEC_FFT_N];  // bin averages as at gain GAIN_REF
} scratch_t;
static scratch_t *s_scratch;     // set by sdr_spec_sweep before anything reads it

static int     s_hi;             // this sweep's gain: GAIN_HI, GAIN_REF or ESP_SDR_RX_GAIN_AUTO
static int     s_gain;           // what the radio is set to
static bool    s_lo_next[STAGES];// the stage's signals would have clipped at s_hi the last time
static float   s_thr_last;       // lowest busy threshold of the last sweep's centres, 0 before the first
static float   s_thr_lo;         // lowest ever seen at low gain, where the ADC's own noise sets it; 0 unknown
static uint8_t s_lost[3];        // sweeps in a row without a capture at each centre
static fhss_t  s_fhss;
static uint8_t s_spot[2];        // sweeps in a row that found each out-of-band spot loud

static int8_t pwr_to_dbm(float pwr)
{
    // Rough calibration mapping 10-bit ADC FFT power at gain GAIN_REF to -97..+20 dBm, all the C6 accepts.
    // An estimate, not measured on hardware. -98 is left to mean "not captured": the C6 learns no floor from
    // that.
    if (pwr < 1e-6f) pwr = 1e-6f;
    float db = 10.0f * log10f(pwr) - 96.0f;
    if (db < -97.0f) db = -97.0f;
    // A lower limit would stop a strong peak while the floor still rises: a router would look as flat as a
    // jammer.
    if (db > 20.0f) db = 20.0f;
    return (int8_t)lroundf(db);
}

static bool set_gain(int gain)
{
    if (esp_sdr_rx_set_gain(gain) != 0) return false;
    s_gain = gain;
    return true;
}

// Every change of gain or frequency costs a retune, so only changes are made.
static void stage_gain(int stage)
{
    int want = s_hi != ESP_SDR_RX_GAIN_AUTO && s_lo_next[stage] ? GAIN_LO : s_hi;
    if (want != s_gain) (void)set_gain(want);
}

static bool tune(uint32_t mhz)
{
    esp_sdr_fofs_khz = 0;
    int rc = esp_sdr_set_freq(mhz);
    if (rc != 0 && rc != -ERANGE) return false;      // -ERANGE: tuned, the VCO just outside its window
    sdr_sleep_ms(2);
    return true;
}

// One burst, its words turned into int16 I,Q where they lie (the capture bank, ours until the next
// capture). NULL when it failed. *over: more than 1 sample in 256 would be at a rail at gain s_hi.
static const int16_t *capture(size_t count, size_t *n, bool *over)
{
    struct esp_sdr_rx_burst burst = {0};
    if (esp_sdr_rx_capture_at(ESP_SDR_RATE_40MSPS, count, &burst, 0, 0, NULL) != 0) return NULL;
    if (!burst.words || burst.count < SPEC_FFT_N) return NULL;
    int rail = s_gain == s_hi ? 511 : (int)(511.0f * powf(10.0f, (float)(s_gain - s_hi) * GAIN_STEP_DB / 20.0f));
    size_t rails = 0;
    for (size_t k = 0; k < burst.count; k++) {
        uint32_t w = burst.words[k];
        int i = esp_sdr_rx_i(w), q = esp_sdr_rx_q(w);
        rails += i <= -rail || i >= rail || q <= -rail || q >= rail;
        burst.words[k] = (uint16_t)i | (uint32_t)(uint16_t)q << 16;
    }
    *n = burst.count;
    *over = rails > burst.count / 256;
    return (const int16_t *)burst.words;
}

// One burst of a stage. A burst that clips at high gain is taken again at low gain, where the stage stays. A
// stage that starts at low gain, because it needed it last time, goes back up when its first burst has room:
// at low gain a quiet band reads as the ADC's own noise, not as the band. *stage_over: set when any burst of
// the stage would clip at high gain.
static const int16_t *stage_capture(size_t count, size_t *n, bool *stage_over)
{
    bool over = false;
    const int16_t *iq = capture(count, n, &over);
    if (iq && !over && !*stage_over && s_gain != s_hi && set_gain(s_hi)) iq = capture(count, n, &over);
    if (!iq || !over) return iq;
    *stage_over = true;
    if (s_hi != ESP_SDR_RX_GAIN_AUTO && s_gain == s_hi && set_gain(GAIN_LO)) iq = capture(count, n, &over);
    return iq;
}

// What the power of a capture at the gain in force counts for, to be as at gain GAIN_REF.
static float gain_scale(void)
{
    if (s_gain == ESP_SDR_RX_GAIN_AUTO) return 1.0f;
    return powf(10.0f, (float)(GAIN_REF - s_gain) * GAIN_STEP_DB / 10.0f);
}

// The accumulator's averages into s_scratch->psd. LO leakage at DC +-dc is replaced by what is next to it.
static void read_psd(int dc)
{
    float *psd = s_scratch->psd;
    for (int i = 0; i < SPEC_FFT_N; i++) psd[i] = spec_acc_avg(&s_scratch->acc, i);
    int mid = SPEC_FFT_N / 2;
    float edge = 0.5f * (psd[mid - dc - 1] + psd[mid + dc + 1]);
    for (int k = -dc; k <= dc; k++) psd[mid + k] = edge;
}

static void keep_low(float *low, float own)
{
    if (*low == 0.0f || own < *low) *low = own;
}

// `captures` bursts of `count` samples at center_mhz into s_scratch: averages in psd, occupancy in acc. The
// first burst sets the busy threshold, the later ones are judged. *low (may be NULL) takes this centre's own
// threshold when it is the lowest so far. -1 when no burst came.
static int capture_center(int stage, uint32_t center_mhz, size_t count, int captures, float *low)
{
    stage_gain(stage);
    if (!tune(center_mhz)) return -1;

    spec_acc_t *acc = &s_scratch->acc;
    spec_acc_init(acc);
    bool over = false;
    int got = 0, thr_gain = 0;
    for (int c = 0; c < captures; c++) {
        size_t n = 0;
        const int16_t *iq = stage_capture(count, &n, &over);
        if (!iq) continue;
        bool comparable = s_hi != ESP_SDR_RX_GAIN_AUTO;
        if (got && s_gain != thr_gain) {             // went to low gain: its noise reads higher
            float least = s_thr_lo > 0.0f ? s_thr_lo : 1e30f;
            for (int k = 0; k < SPEC_FFT_N; k++)
                if (acc->thr[k] < least) acc->thr[k] = least;
        }
        spec_acc_add(acc, iq, n, gain_scale());
        if (got++ == 0) {
            thr_gain = s_gain;
            float cap = !comparable ? 0.0f : s_gain == s_hi ? s_thr_last : s_thr_lo;
            float own = spec_acc_set_thr(acc, OCC_FACTOR, cap);
            if (comparable && s_gain != s_hi) keep_low(&s_thr_lo, own);
            else if (comparable && low) keep_low(low, own);
        }
    }
    if (got == 0) return -1;
    s_lo_next[stage] = over;
    read_psd(1);
    return 0;
}

// No capture at high gain shows the ADC's noise at low gain, so the first sweep takes one look at low gain at
// each centre. Uses s_scratch->acc.
static void measure_low_gain(void)
{
    size_t n = 0;
    bool over = false;
    if (!set_gain(GAIN_LO)) return;
    const int16_t *iq = capture(OOB_N, &n, &over);
    if (!iq) return;
    spec_acc_init(&s_scratch->acc);
    spec_acc_add(&s_scratch->acc, iq, n, gain_scale());
    keep_low(&s_thr_lo, spec_acc_set_thr(&s_scratch->acc, OCC_FACTOR, 0.0f));
}

static int cmp_i8(const void *a, const void *b)
{
    int8_t x = *(const int8_t *)a;
    int8_t y = *(const int8_t *)b;
    return (x > y) - (x < y);
}

// Time-spaced narrowband-hop ELRS / FHSS detector.
// Captures 12 bursts at uneven times over 48 ms (vtx_core.c) at 2440 MHz / 40 MS/s. Folds inner ±16 MHz into
// 16 x 2 MHz sub-bins (peak FFT bin per sub-bin) and requires a sharp narrowband spike (>= 18 dB above median
// floor and >= 12 dB above ±4 MHz shoulders, rejecting 20 MHz Wi-Fi) that stays for two bursts in a row, in
// >= 3 distinct sub-bins over the last sweeps. Bluetooth Classic hops too, but leaves a channel sooner.
static bool detect_elrs_fhss(sentinel_vtx_t *hit)
{
    if (!hit) return false;
    stage_gain(FHSS_STAGE);
    if (!tune(2440)) return false;

    fhss_begin(&s_fhss);
    int8_t best_dbm = -98;
    uint16_t best_mhz = 2440;
    bool over = false;
    const float *psd = s_scratch->psd;

    int64_t start = esp_timer_get_time(), last = 0;
    for (int b = 0; b < FHSS_BURSTS; b++) {
        if (b > 0) {
            // A burst taken again at another gain comes late: the next one still keeps its distance.
            int64_t due = start + fhss_at_us[b], now = esp_timer_get_time();
            if (due < last + FHSS_GAP_US) due = last + FHSS_GAP_US;
            if (due > now) sdr_sleep_us((uint32_t)(due - now));
        }
        size_t n = 0;
        const int16_t *iq = stage_capture(FHSS_N, &n, &over);
        last = esp_timer_get_time();
        if (!iq) {
            (void)fhss_burst(&s_fhss, -1);
            continue;
        }
        spec_acc_init(&s_scratch->acc);
        spec_acc_add(&s_scratch->acc, iq, n, gain_scale());
        read_psd(2);                         // suppresses LO leakage at DC ±2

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
        bool sharp = (int)db[pk] >= (int)floor_dbm + 18 &&
                     (int)db[pk] >= (int)db[pk - 2] + 12 &&
                     (int)db[pk] >= (int)db[pk + 2] + 12;
        if (fhss_burst(&s_fhss, sharp ? pk : -1) && db[pk] > best_dbm) {
            best_dbm = db[pk];
            best_mhz = (uint16_t)(2425 + pk * 2);
        }
    }

    s_lo_next[FHSS_STAGE] = over;

    if (fhss_found(&s_fhss)) {
        hit->mhz      = best_mhz;
        hit->bw_mhz   = 2;
        hit->peak_dbm = best_dbm;
        hit->kind     = 3; // 3 = RC/FHSS (ELRS narrowband hop)
        return true;
    }
    return false;
}

// Cost of one sweep, not measured on hardware. Estimated from instruction counts in QEMU
// (tools/s3_core_test.sh) at one per cycle and 240 MHz, with 4.4 ms assumed for every retune. spec_acc_add of
// 16380 samples: 3.9 million instructions, 4.5 with a threshold, so the three centres take 162 ms. Words into
// I,Q 10 ms (counted from the loop), out-of-band and FHSS 11 ms, retunes, waits and air time 95 ms: about
// 280 ms for a quiet sweep and 300 ms next to a router. The FHSS window is 49 ms of that: the work on its 12
// bursts falls into the pauses between them. A gain change costs a retune pair and a retaken
// capture, so the first sweep next to a sudden loud signal takes about 340 ms, and the first after boot about
// 320 ms with its looks at low gain. The float unit's stalls come on top; if the device needs more than
// 350 ms, lower CAPTURES to 2. With a sweep about every 3 s the S3 is away from listening about 9 % of the
// time, 3.5 % before the captures grew.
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

    float low = 0.0f;
    int centres = 0;
    for (int c = 0; c < 3; c++) {
        if (capture_center(c, centers[c], ESP_SDR_SAMPLES_MAX, CAPTURES, &low) != 0) {
            static int64_t logged_us;
            if (!logged_us || esp_timer_get_time() - logged_us >= 60000000) {
                ESP_LOGW("sdr-spec", "no capture at %u MHz", (unsigned)centers[c]);
                logged_us = esp_timer_get_time();
            }
            // A lost centre would read as a quiet band: no report, unless it stays lost.
            if (s_lost[c] < LOST_SWEEPS) s_lost[c]++;
            if (s_lost[c] < LOST_SWEEPS) return -1;
            continue;
        }
        s_lost[c] = 0;
        centres++;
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
        if (s_thr_last == 0.0f && s_hi != ESP_SDR_RX_GAIN_AUTO) measure_low_gain();
    }

    if (low > 0.0f) s_thr_last = low;

    int8_t sorted[SPEC_BINS];
    int8_t peak = -98;
    int measured = 0;                        // bins of a centre that is left out stay at -98 and count nowhere
    for (int i = 0; i < SPEC_BINS; i++) {
        if (bin_cnt[i] == 0) continue;
        spec->bins[i] = pwr_to_dbm(bin_avg[i] / (float)bin_cnt[i]);
        sorted[measured++] = spec->bins[i];
        if (spec->bins[i] > peak) peak = spec->bins[i];
    }
    if (measured == 0) return -1;
    qsort(sorted, (size_t)measured, sizeof(int8_t), cmp_i8);
    spec->peak_dbm  = peak;
    spec->floor_dbm = sorted[measured / 4]; // 25th percentile floor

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

    // What earlier sweeps showed counts only while the sweeps follow each other, about every 3 s.
    static int64_t looked_us;
    int64_t now_us = esp_timer_get_time();
    if (now_us - looked_us > LOOKS_GAP_US) {
        memset(&s_fhss, 0, sizeof(s_fhss));
        memset(s_spot, 0, sizeof(s_spot));
    }
    looked_us = now_us;

    // Detect time-spaced narrowband-hop ELRS / FHSS (12 bursts in 48 ms).
    if (vtx_out && found < vtx_max) {
        if (detect_elrs_fhss(&vtx_out[found])) {
            found++;
        }
    }

    // Out-of-band FPV spot checks: 2375 MHz (2.3 GHz) and 2505 MHz (2.5 GHz). Phones on LTE band 7 send from
    // 2500 MHz up, in bursts: only a spot that stays loud is video.
    static const uint32_t oob[2] = { 2375, 2505 };
    for (int k = 0; k < 2 && vtx_out; k++) {
        if (capture_center(OOB_STAGE + k, oob[k], OOB_N, 1, NULL) != 0) {
            (void)spot_steady(&s_spot[k], false);
            continue;
        }
        float psum = 0.0f;
        int pcnt = 0;
        for (int i = SPEC_FFT_N / 4; i < (3 * SPEC_FFT_N) / 4; i++) {
            psum += psd[i];
            pcnt++;
        }
        int8_t dbm = pwr_to_dbm(pcnt ? psum / (float)pcnt : 0.0f);
        bool loud = dbm >= spec->floor_dbm + 20 && dbm >= -65;
        if (spot_steady(&s_spot[k], loud) && found < vtx_max) {
            vtx_out[found].mhz      = (uint16_t)oob[k];
            vtx_out[found].bw_mhz   = 20;
            vtx_out[found].peak_dbm = dbm;
            vtx_out[found].kind     = 1;
            found++;
        }
    }

    if (vtx_count) *vtx_count = found;
    // Under the AGC the levels are not comparable, and one centre alone is one router's width, not a band: the
    // bins are still shown, but floor and peak read as "no data", which the jam rule neither learns nor judges.
    if (s_hi == ESP_SDR_RX_GAIN_AUTO || centres < 2) spec->floor_dbm = spec->peak_dbm = -98;
    return 0;
}

int sdr_spec_sweep(sentinel_spec_t *spec,
                   sentinel_vtx_t *vtx_out, int vtx_max, int *vtx_count)
{
    if (!spec) return -1;
    size_t words = 0;
    s_scratch = (scratch_t *)esp_sdr_tx_loop_buf(1, &words);
    if (!s_scratch || words * sizeof(uint32_t) < sizeof(*s_scratch)) return -1;

    // No return between here and the sweep's first retune: sdr_cfo.c takes an unchanged 2414 MHz to mean
    // that gain and filter are still its own.
    s_hi = set_gain(GAIN_HI) ? GAIN_HI : set_gain(GAIN_REF) ? GAIN_REF : ESP_SDR_RX_GAIN_AUTO;
    if (s_hi != GAIN_HI) {
        static bool told;
        if (!told) ESP_LOGE("sdr-spec", "gain index %d refused, using %d (-1: AGC)", GAIN_HI, s_hi);
        told = true;
        if (s_hi == ESP_SDR_RX_GAIN_AUTO) (void)set_gain(s_hi);
    }
    (void)esp_sdr_rx_set_lpf(LPF_16MHZ);
    int rc = sweep(spec, vtx_out, vtx_max, vtx_count);
    (void)esp_sdr_rx_set_lpf(ESP_SDR_RX_LPF_AUTO);
    (void)esp_sdr_rx_set_gain(ESP_SDR_RX_GAIN_AUTO);
    return rc;
}
