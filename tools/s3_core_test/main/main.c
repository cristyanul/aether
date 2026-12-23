// Runs main/cfo_core.c and main/spec_core.c on an emulated ESP32-S3: the vector down-converter must match
// the portable one, one synthetic packet must be received, a tone must land in its bin, and the
// instructions all of it costs are counted. QEMU is not cycle accurate: the counts are instructions, not
// time.

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "cfo_core.h"
#include "esp_cpu.h"
#include "spec_core.h"

#define PI_F   3.14159265358979323846f
#define UNIT   15360u                        // raw words per bank in a span capture
#define RAW    (3u * UNIT)
#define LATE   1001u                         // where the later runs start in their banks

// The three banks of sdr_cfo.c: capture ring, then the two channels, then the work area.
static uint32_t s_bank[3][CFO_RING_WORDS] __attribute__((aligned(16)));

static uint32_t rnd(void)
{
    static uint32_t x = 0x12345678u;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    return x;
}

// ---- vector against portable -------------------------------------------------

static void check_block(const uint32_t *w, size_t n)
{
    static int16_t a37[2 * CFO_WIN_MAX + 2], a38[2 * CFO_WIN_MAX + 2], b37[2 * CFO_WIN_MAX + 2],
                   b38[2 * CFO_WIN_MAX + 2];
    memset(a37, 0x55, sizeof(a37)); memset(a38, 0x55, sizeof(a38));
    memset(b37, 0x55, sizeof(b37)); memset(b38, 0x55, sizeof(b38));
    cfo_ddc_words(w, n, a37, a38);
    cfo_ddc_words_c(w, n, b37, b38);
    assert(memcmp(a37, b37, sizeof(a37)) == 0 && memcmp(a38, b38, sizeof(a38)) == 0);
}

// kind: 0 random 10-bit words, 1 full-scale rails, 2 random in all 32 bits.
static void check_input(int kind)
{
    uint32_t *w = s_bank[0];                 // and on into the next bank
    for (size_t i = 0; i < 46080 + 4; i++) {
        uint32_t r = rnd();
        if (kind == 0) r &= 0xFFFFFu;
        if (kind == 1) r = (r & 1 ? 0x200u : 0x1FFu) | (r & 2 ? 0x200u : 0x1FFu) << 10;
        w[i] = r;
    }
    for (int at = 0; at < 4; at++) {         // every word alignment
        for (size_t n = 10; n <= 200; n += 10) check_block(w + at, n);
        check_block(w + at, 46080);
    }
}

// ---- one synthetic packet ----------------------------------------------------

#define MAX_BITS 376                         // preamble, address, header, AdvA, 31 data bytes, CRC

static float pulse_int(float x)              // Gaussian BT 0.5 symbol, integrated; as in the host test
{
    const float sg = 0.26501f, k = 1.0f / (1.41421356f * sg), a = sg * 0.79788456f;
    float u = x - 1.0f;
    return 0.5f * (x * erff(x * k) + a * expf(-x * x * k * k) - u * erff(u * k) - a * expf(-u * u * k * k)) + 0.5f;
}

static int make_bits(const uint8_t *mac, int data, uint8_t *bit)
{
    uint8_t pdu[2 + 37 + 3] = { 0x42, (uint8_t)(6 + data) };
    int n = 8 + data;                        // header, AdvA, data
    for (int i = 0; i < 6; i++) pdu[2 + i] = mac[5 - i];
    for (int i = 0; i < data; i++) pdu[8 + i] = (uint8_t)rnd();
    uint32_t crc = 0xAAAAAA;
    for (int i = 0; i < n * 8; i++) {
        uint32_t fb = (crc ^ (uint32_t)(pdu[i / 8] >> (i % 8))) & 1u;
        crc >>= 1;
        if (fb) crc ^= 0xDA6000;
    }
    pdu[n++] = (uint8_t)crc; pdu[n++] = (uint8_t)(crc >> 8); pdu[n++] = (uint8_t)(crc >> 16);
    uint8_t lfsr = 0x40 | 37;
    for (int i = 0; i < n * 8; i++) {
        uint8_t out = (lfsr >> 6) & 1u;
        pdu[i / 8] ^= (uint8_t)(out << (i % 8));
        lfsr = (uint8_t)(((lfsr << 1) & 0x7F) | out);
        if (out) lfsr ^= 0x10;
    }
    int k = 0;
    for (int i = 0; i < 8; i++) bit[k++] = (0xAA >> i) & 1;
    for (int i = 0; i < 32; i++) bit[k++] = (0x8E89BED6u >> i) & 1u;
    for (int i = 0; i < n * 8; i++) bit[k++] = (pdu[i / 8] >> (i % 8)) & 1;
    return k;
}

// A span capture as esp_sdr leaves it: noise, and at amp a packet on channel 37 (-12 MHz), 50 kHz high.
typedef struct { const uint32_t *words; size_t count; } run_t;
static run_t s_run[4];

static size_t s_start = 2001;                // of the first run in the ring; past 1024 it wraps

static uint32_t *span_word(size_t s)
{
    return s < UNIT ? &s_bank[0][(s_start + s) % CFO_RING_WORDS] : &s_bank[s / UNIT][LATE + s % UNIT];
}

static void make_capture(const uint8_t *mac, int data, float amp)
{
    static uint8_t bit[MAX_BITS];
    int nbits = make_bits(mac, data, bit);
    float sum = 0.0f;                        // of +/-1 over the bits before `from`
    int from = 0;
    for (size_t s = 0; s < RAW; s++) {
        float x = ((float)s - 12000.0f) / 40.0f, re = 0.0f, im = 0.0f;    // symbols of 1 us
        if (x >= 0.0f && x < (float)nbits) {
            while (from < (int)x - 2) sum += bit[from++] ? 1.0f : -1.0f;
            float a = sum;
            for (int k = from; k <= (int)x + 2 && k < nbits; k++) a += (bit[k] ? 1.0f : -1.0f) * pulse_int(x - (float)k);
            // cycles: -12 MHz of 40 MS/s is -0.3 per sample, 50 kHz is 1/800
            float ph = 0.5f * PI_F * a + 2.0f * PI_F * (float)((s * 7u) % 10u) / 10.0f + 2.0f * PI_F * (float)(s % 800u) / 800.0f;
            re = amp * cosf(ph);
            im = amp * sinf(ph);
        }
        uint32_t r = rnd();                  // noise: two 4-bit draws for each of I and Q
        int i = (int)lrintf(re) + (int)((r >> 4) & 15u) + (int)((r >> 8) & 15u) - 15;
        int q = (int)lrintf(im) + (int)((r >> 12) & 15u) + (int)((r >> 16) & 15u) - 15;
        *span_word(s) = (r & 0xFFF00000u) | ((uint32_t)(i & 0x3ff) << 10) | (uint32_t)(q & 0x3ff);
    }
    size_t head = CFO_RING_WORDS - s_start < UNIT ? CFO_RING_WORDS - s_start : UNIT;
    int r = 0;                               // no empty runs, as the driver leaves none
    memset(s_run, 0, sizeof(s_run));
    s_run[r++] = (run_t){ s_bank[0] + s_start, head };
    if (head < UNIT) s_run[r++] = (run_t){ s_bank[0], UNIT - head };
    s_run[r++] = (run_t){ s_bank[1] + LATE, UNIT };
    s_run[r++] = (run_t){ s_bank[2] + LATE, UNIT };
}

// read_span of sdr_cfo.c over the runs above.
static const uint32_t *read_runs(const void *ctx, size_t from, size_t n, uint32_t *scratch)
{
    (void)ctx;
    for (size_t r = 0; r < 4; from -= s_run[r].count, r++) {
        if (from >= s_run[r].count) continue;
        if (from + n <= s_run[r].count) return s_run[r].words + from;
        for (size_t k = 0; k < n; k++) {
            scratch[k] = from < s_run[r].count ? s_run[r].words[from] : s_run[r + 1].words[from - s_run[r].count];
            from++;
        }
        return scratch;
    }
    return scratch;
}

// ---- counting ----------------------------------------------------------------

// QEMU's cycle counter follows the instruction count (-icount): a loop of known length gives the ratio.
static float s_instr_per_tick;

static void calibrate(void)
{
    uint32_t n = 1000000, t0 = esp_cpu_get_cycle_count();
    __asm__ volatile("1: addi %0, %0, -1\n bnez %0, 1b" : "+r"(n));
    s_instr_per_tick = 2e6f / (float)(esp_cpu_get_cycle_count() - t0);
}

static uint32_t instr_since(uint32_t t0)
{
    return (uint32_t)((float)(esp_cpu_get_cycle_count() - t0) * s_instr_per_tick);
}

// A channel as one number, to compare without a second copy of it.
static uint32_t mix_in(uint32_t h, const int16_t *iq, size_t n)
{
    for (size_t i = 0; i < 2 * n; i++) h = (h ^ (uint16_t)iq[i]) * 16777619u;
    return h;
}

// What the portable code makes of the capture, read before cfo_ddc_capture writes into its ring.
static void portable_channels(uint32_t *h37, uint32_t *h38)
{
    uint32_t scratch[160];
    int16_t p37[32], p38[32];
    for (size_t at = 0; at < RAW; at += 160) {
        cfo_ddc_words_c(read_runs(NULL, at, 160, scratch), 160, p37, p38);
        *h37 = mix_in(*h37, p37, 16);
        *h38 = mix_in(*h38, p38, 16);
    }
}

// Both channels of one window, as sdr_cfo.c scans them. Returns the hits on 37.
static int scan_window(const char *name, const int16_t *ch37, const int16_t *ch38, cfo_hit_t *h37)
{
    cfo_work_t *work = (cfo_work_t *)s_bank[2];
    assert(cfo_work_size() <= sizeof(s_bank[2]));
    cfo_hit_t h38[4];
    uint32_t t0 = esp_cpu_get_cycle_count();
    int n37 = cfo_scan_ble(ch37, CFO_WIN_MAX, 37, h37, 4, work);
    int n38 = cfo_scan_ble(ch38, CFO_WIN_MAX, 38, h38, 4, work);
    uint32_t scan = instr_since(t0);
    assert(n38 == 0);
    printf("%s: scan of both channels %lu instr\n", name, (unsigned long)scan);
    return n37;
}

// One dwell step of sdr_cfo.c. amp 0: nothing on air; else a packet with `data` bytes after AdvA.
static void run_window(const char *name, int data, float amp)
{
    static const uint8_t mac[6] = { 0xC0, 0x11, 0x22, 0x33, 0x44, 0x55 };
    int16_t *ch37 = (int16_t *)s_bank[1], *ch38 = ch37 + 2 * CFO_WIN_MAX;
    make_capture(mac, data, amp);
    uint32_t want37 = 0, want38 = 0;
    portable_channels(&want37, &want38);

    uint32_t t0 = esp_cpu_get_cycle_count();
    size_t n = cfo_ddc_capture(read_runs, NULL, RAW, s_bank[0], (uint32_t)s_start, ch37, ch38);
    uint32_t ddc = instr_since(t0);
    assert(n == CFO_WIN_MAX);
    assert(mix_in(0, ch37, n) == want37 && mix_in(0, ch38, n) == want38);   // read in place, written behind
    printf("%s: down-conversion %lu instr (%.2f per raw sample)\n", name, (unsigned long)ddc, (double)ddc / RAW);

    cfo_hit_t h37[4];
    int n37 = scan_window(name, ch37, ch38, h37);
    assert(n37 == (amp > 0.0f));
    if (n37) {
        assert(h37[0].crc_ok && memcmp(h37[0].mac, mac, 6) == 0);
        printf("%s: cfo=%ld Hz sigma=%u\n", name, (long)h37[0].cfo_hz, h37[0].sigma_hz);
    }
}

// Channel noise at about the level a quiet down-converted capture has, without BLE: `loud` blocks of
// 64 samples carry it 20 dB up, as a Wi-Fi frame or another foreign transmitter would.
static void run_burst(const char *name, int first, int blocks, int second)
{
    int16_t *ch37 = (int16_t *)s_bank[1], *ch38 = ch37 + 2 * CFO_WIN_MAX;
    for (int s = 0; s < (int)CFO_WIN_MAX; s++) {
        int b = s / 64, loud = (b >= first && b < first + blocks) || (b >= second && b < second + blocks);
        for (int k = 0; k < 4; k++) {        // I and Q of both channels
            uint32_t r = rnd();
            int v = (int)(r & 31u) + (int)((r >> 8) & 31u) + (int)((r >> 16) & 31u) + (int)(r >> 27) - 62;
            (k < 2 ? ch37 : ch38)[2 * s + (k & 1)] = (int16_t)(v * (k < 2 && loud ? 40 : 4));
        }
    }
    cfo_hit_t h37[4];
    assert(scan_window(name, ch37, ch38, h37) == 0);
}

// One capture bank of spec_core, the accumulator in bank 1 as sdr_spec.c keeps it.
static void run_spec(void)
{
    enum { LEN = 16380 };
    int16_t *iq = (int16_t *)s_bank[0];
    for (int n = 0; n < LEN; n++) {          // a tone at +10 MHz (a quarter of the rate) in noise
        static const int16_t c[4] = { 100, 0, -100, 0 };
        uint32_t r = rnd();
        iq[2 * n]     = (int16_t)(c[n & 3] + (int)(r & 15u) - 8);
        iq[2 * n + 1] = (int16_t)(c[(n + 3) & 3] + (int)((r >> 8) & 15u) - 8);
    }
    spec_acc_t *acc = (spec_acc_t *)s_bank[1];
    spec_acc_init(acc);
    spec_acc_add(acc, iq, SPEC_FFT_N, 1.0f); // builds the tables, as the first capture after boot does
    spec_acc_init(acc);
    uint32_t t0 = esp_cpu_get_cycle_count();
    spec_acc_add(acc, iq, LEN, 1.0f);
    uint32_t plain = instr_since(t0);
    t0 = esp_cpu_get_cycle_count();
    spec_acc_set_thr(acc, 25.1f, 0.0f);
    uint32_t sort = instr_since(t0);
    t0 = esp_cpu_get_cycle_count();
    spec_acc_add(acc, iq, LEN, 1.0f);
    uint32_t busy = instr_since(t0);
    for (int k = 0; k < SPEC_FFT_N; k++) assert(k == 96 || spec_acc_avg(acc, k) <= spec_acc_avg(acc, 96));
    assert(spec_acc_occupancy(acc, 96) == 1.0f && spec_acc_occupancy(acc, 20) == 0.0f);
    printf("spec_acc_add, %d samples: %lu instr, with a threshold %lu; spec_acc_set_thr %lu\n", LEN,
           (unsigned long)plain, (unsigned long)busy, (unsigned long)sort);
}

void app_main(void)
{
    for (int kind = 0; kind < 3; kind++) check_input(kind);
    printf("vector and portable down-conversion agree\n");

    calibrate();
    uint32_t t0 = esp_cpu_get_cycle_count();
    cfo_ddc_words(s_bank[0], RAW, (int16_t *)s_bank[1], (int16_t *)s_bank[1] + 2 * CFO_WIN_MAX);
    uint32_t vector = instr_since(t0);
    t0 = esp_cpu_get_cycle_count();
    cfo_ddc_words_c(s_bank[0], RAW, (int16_t *)s_bank[1], (int16_t *)s_bank[1] + 2 * CFO_WIN_MAX);
    uint32_t portable = instr_since(t0);
    printf("cfo_ddc_words: %.2f instr per raw sample, portable %.2f\n", (double)vector / RAW,
           (double)portable / RAW);
    assert(vector * 2 < portable);           // or the agreement above compared the portable code with itself

    run_window("quiet", 0, 0.0f);
    run_window("short packet", 0, 200.0f);   // builds the cosine table, as the first packet after boot does
    run_window("short packet", 0, 200.0f);
    run_window("full packet", 31, 200.0f);
    run_burst("3 open blocks", 30, 1, -1);               // one loud block opens its neighbours too
    run_burst("2/3 open blocks", 10, 22, 40);            // Wi-Fi-like: 48 of 72

    static const size_t starts[] = { 0, 16383 };         // the ring's ends; 2001 ran above
    for (int i = 0; i < 2; i++) {
        s_start = starts[i];
        printf("ring start %u\n", (unsigned)s_start);
        run_window("full packet", 31, 200.0f);
    }
    run_spec();

    printf("S3_CORE_TEST OK\n");
    fflush(stdout);
    register int call __asm__("a2") = 1, status __asm__("a3") = 0;
    __asm__ volatile("simcall" :: "r"(call), "r"(status));     // semihosting exit: ends QEMU
}
