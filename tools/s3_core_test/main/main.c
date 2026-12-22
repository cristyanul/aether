// Runs main/cfo_core.c on an emulated ESP32-S3: the vector down-converter must match the portable one, one
// synthetic packet must be received, and the instructions both cost are counted. QEMU is not cycle
// accurate: the counts are instructions, not time.

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "cfo_core.h"
#include "esp_cpu.h"

#define PI_F   3.14159265358979323846f
#define UNIT   15360u                        // raw words per bank in a span capture
#define RAW    (3u * UNIT)
#define START  2001u                         // the first run starts anywhere; this one wraps the ring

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

#define MAX_BITS 128                         // preamble, address, header, AdvA, CRC

static float pulse_int(float x)              // Gaussian BT 0.5 symbol, integrated; as in the host test
{
    const float sg = 0.26501f, k = 1.0f / (1.41421356f * sg), a = sg * 0.79788456f;
    float u = x - 1.0f;
    return 0.5f * (x * erff(x * k) + a * expf(-x * x * k * k) - u * erff(u * k) - a * expf(-u * u * k * k)) + 0.5f;
}

static int make_bits(const uint8_t *mac, uint8_t *bit)
{
    uint8_t pdu[2 + 6 + 3] = { 0x42, 6 };
    for (int i = 0; i < 6; i++) pdu[2 + i] = mac[5 - i];
    uint32_t crc = 0xAAAAAA;
    for (int i = 0; i < 8 * 8; i++) {
        uint32_t fb = (crc ^ (uint32_t)(pdu[i / 8] >> (i % 8))) & 1u;
        crc >>= 1;
        if (fb) crc ^= 0xDA6000;
    }
    pdu[8] = (uint8_t)crc; pdu[9] = (uint8_t)(crc >> 8); pdu[10] = (uint8_t)(crc >> 16);
    uint8_t lfsr = 0x40 | 37;
    for (int i = 0; i < 11 * 8; i++) {
        uint8_t out = (lfsr >> 6) & 1u;
        pdu[i / 8] ^= (uint8_t)(out << (i % 8));
        lfsr = (uint8_t)(((lfsr << 1) & 0x7F) | out);
        if (out) lfsr ^= 0x10;
    }
    int k = 0;
    for (int i = 0; i < 8; i++) bit[k++] = (0xAA >> i) & 1;
    for (int i = 0; i < 32; i++) bit[k++] = (0x8E89BED6u >> i) & 1u;
    for (int i = 0; i < 11 * 8; i++) bit[k++] = (pdu[i / 8] >> (i % 8)) & 1;
    return k;
}

// A span capture as esp_sdr leaves it: noise, and at amp a packet on channel 37 (-12 MHz), 50 kHz high.
typedef struct { const uint32_t *words; size_t count; } run_t;
static run_t s_run[4];

static uint32_t *span_word(size_t s)
{
    return s < UNIT ? &s_bank[0][(START + s) % CFO_RING_WORDS] : &s_bank[s / UNIT][START + s % UNIT - 1000u];
}

static void make_capture(const uint8_t *mac, float amp)
{
    static uint8_t bit[MAX_BITS];
    int nbits = make_bits(mac, bit);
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
    s_run[0] = (run_t){ s_bank[0] + START, CFO_RING_WORDS - START };
    s_run[1] = (run_t){ s_bank[0], UNIT - (CFO_RING_WORDS - START) };
    s_run[2] = (run_t){ s_bank[1] + START - 1000u, UNIT };
    s_run[3] = (run_t){ s_bank[2] + START - 1000u, UNIT };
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

// One dwell step of sdr_cfo.c. amp 0: nothing on air.
static void run_window(float amp)
{
    static const uint8_t mac[6] = { 0xC0, 0x11, 0x22, 0x33, 0x44, 0x55 };
    int16_t *ch37 = (int16_t *)s_bank[1], *ch38 = ch37 + 2 * CFO_WIN_MAX;
    make_capture(mac, amp);
    uint32_t want37 = 0, want38 = 0;
    portable_channels(&want37, &want38);

    uint32_t t0 = esp_cpu_get_cycle_count();
    size_t n = cfo_ddc_capture(read_runs, NULL, RAW, s_bank[0], START, ch37, ch38);
    uint32_t ddc = instr_since(t0);
    assert(n == CFO_WIN_MAX);
    assert(mix_in(0, ch37, n) == want37 && mix_in(0, ch38, n) == want38);   // read in place, written behind

    cfo_work_t *work = (cfo_work_t *)s_bank[2];
    assert(cfo_work_size() <= sizeof(s_bank[2]));
    cfo_hit_t h37[4], h38[4];
    t0 = esp_cpu_get_cycle_count();
    int n37 = cfo_scan_ble(ch37, n, 37, h37, 4, work);
    int n38 = cfo_scan_ble(ch38, n, 38, h38, 4, work);
    uint32_t scan = instr_since(t0);

    assert(n38 == 0 && n37 == (amp > 0.0f));
    if (n37) {
        assert(h37[0].crc_ok && memcmp(h37[0].mac, mac, 6) == 0);
        printf("packet: cfo=%ld Hz sigma=%u\n", (long)h37[0].cfo_hz, h37[0].sigma_hz);
    }
    printf("%s window: down-conversion %lu instr (%.2f per raw sample), scan of both channels %lu instr\n",
           amp > 0.0f ? "one-packet" : "empty", (unsigned long)ddc, (double)ddc / RAW, (unsigned long)scan);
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

    run_window(0.0f);
    run_window(200.0f);

    printf("S3_CORE_TEST OK\n");
    fflush(stdout);
    register int call __asm__("a2") = 1, status __asm__("a3") = 0;
    __asm__ volatile("simcall" :: "r"(call), "r"(status));     // semihosting exit: ends QEMU
}
