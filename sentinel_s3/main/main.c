// sentinel_s3 — Dual-Core ESP32-S3 SDR Sentinel for Aether (ESP32-C6).
//
// Integrates:
//   1. NoModem LTE cell scanner (PSS/SSS/PBCH/MIB/SIB1 + xtal cal). LTE is receive-only.
//   2. Raw-I/Q 40 MS/s 128-pt Hann FFT 2.4 GHz spectrum analyzer + VTX/FHSS detector
//      + out-of-band 2375 / 2505 MHz FPV checks.
//   3. BLE carrier offset listening on advertising channels 37 and 38.
//   4. 2.4 GHz transmission (decoys, bistatic ping, self-test), only while the C6's posture and switch
//      allow it. No LTE transmit code may be linked: ism_tx_only.cmake checks the image after the build.
//
// Wiring to ESP32-C6 Aether (UART1, 115200 8N1):
//   Seeed XIAO ESP32S3 D6 / TX (GPIO43) -> C6 RX (GPIO17)
//   Seeed XIAO ESP32S3 D7 / RX (GPIO44) -> C6 TX (GPIO16)
//   GND                                 -> C6 GND
//   5V                                  -> C6 5V (power ONLY ONE board via USB-C!)

#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/temperature_sensor.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include <esp_sdr/esp_sdr.h>

#include "board_xtal.h"
#include "lte_sched.h"
#include "scan.h"
#include "sdr_cfo.h"
#include "sdr_os.h"
#include "sdr_spec.h"
#include "sdr_tx.h"
#include "sdr_tx_core.h"
#include "sentinel_proto.h"

static const char *TAG = "sentinel-s3";

#define LINK_UART_NUM       UART_NUM_1
#define LINK_TX_GPIO        43   // Seeed XIAO ESP32S3 D6 (TX)
#define LINK_RX_GPIO        44   // Seeed XIAO ESP32S3 D7 (RX)
#define LINK_BAUD           115200
#define LINK_RX_BUF_SZ      1024

#define HB_PERIOD_MS        2000
#define SPEC_PERIOD_MS      3000
#define DECOY_PERIOD_MS     1500
#define DECOY_SLOTS         8
#define DECOY_ANNOUNCE_MS   1000    // a new identity reaches the C6 this long before it is on air
#define DECOY_LIFE_MIN_MS   (8u * 60u * 1000u)
#define DECOY_LIFE_MAX_MS   (15u * 60u * 1000u)
#define CFO_DWELL_MS        100     // also the longest a UART request waits for the SDR task
#define CFO_FRAMES_PER_S    20

#define S3_TX_CAPS_MASK (SENT_TX_CAP_ISM | SENT_TX_CAP_CFO | SENT_TX_CAP_BISTATIC)

// Regional LTE FDD downlink band profiles (0=EU, 1=NA, 2=APAC)
static const int32_t s_lte_ranges[3][3][2] = {
    {   // B3 (1800), B1 (2100), B7 (2600)
        { 1840000, 1880000 }, { 2110000, 2170000 }, { 2620000, 2690000 },
    },
    {   // B2 (1900), B4 (AWS), B7 (2600)
        { 1930000, 1990000 }, { 2110000, 2155000 }, { 2620000, 2690000 },
    },
    {   // B1 (2100), B3 (1800), B7 (2600)
        { 2110000, 2170000 }, { 1805000, 1880000 }, { 2620000, 2690000 },
    },
};

static volatile uint8_t s_lte_region = 0;

static void region_save(uint8_t r)
{
    nvs_handle_t h;
    if (nvs_open("sentinel", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "region", r);
        nvs_commit(h);
        nvs_close(h);
    }
}

static uint8_t region_load(void)
{
    nvs_handle_t h;
    uint8_t r = 0;
    if (nvs_open("sentinel", NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u8(h, "region", &r);
        nvs_close(h);
    }
    return (r <= 2) ? r : 0;
}

static void carriers_save(const lte_sched_list_t *list)
{
    nvs_handle_t h;
    if (nvs_open("sentinel", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, "carriers", list, sizeof(*list));
        nvs_commit(h);
        nvs_close(h);
    }
}

static bool carriers_load(lte_sched_list_t *list)
{
    nvs_handle_t h;
    size_t len = sizeof(*list);
    bool ok = false;
    if (nvs_open("sentinel", NVS_READONLY, &h) == ESP_OK) {
        ok = nvs_get_blob(h, "carriers", list, &len) == ESP_OK && len == sizeof(*list);
        nvs_close(h);
    }
    return ok;
}

static const char *region_name(uint8_t r)
{
    switch (r) {
        case 1:  return "NA (B2/B4/B7)";
        case 2:  return "APAC (B1/B3/B7)";
        default: return "EU (B3/B1/B7)";
    }
}

static SemaphoreHandle_t           s_tx_mtx = NULL;
static temperature_sensor_handle_t s_tsens  = NULL;

static volatile bool     s_spec_now     = false;
static volatile bool     s_lte_now      = false;
static volatile bool     s_lte_ready    = false;
static volatile uint8_t  s_mode         = 1;     // 1 = spec only, 2 = LTE + raw-IQ spec
static volatile int32_t  s_xtal_ppb     = 0;
static bool              s_xtal_stored  = false;
static struct cell       s_cells[SCAN_CELLS_MAX];
static lte_sched_t       s_sched;            // used by the SDR task only, as the two below
static struct cell       s_best;             // the pass's strongest cell with a MIB, for the crystal
static bool              s_have_best;

// Symbiosis ISM TX state synced from C6. All zero at boot: silent until the C6 speaks.
static portMUX_TYPE      s_perm_mux     = portMUX_INITIALIZER_UNLOCKED;
static s3_tx_perm_t      s_perm;
static volatile uint32_t s_tx_pkts      = 0;
static volatile bool     s_bistatic_now = false;
static volatile uint8_t  s_bistatic_ch  = 37;
static volatile uint8_t  s_bistatic_g   = 3;
static volatile bool     s_selftest_now = false;
static volatile uint16_t s_tx_seq       = 1;

static void emit_frame(const char *payload)
{
    uint16_t crc = sentinel_crc16((const uint8_t *)payload, strlen(payload));
    char line[256];
    int len = snprintf(line, sizeof(line), "$%s*%04X\n", payload, (unsigned)crc);
    if (len <= 0 || (size_t)len >= sizeof(line)) return;

    if (s_tx_mtx && xSemaphoreTake(s_tx_mtx, pdMS_TO_TICKS(100)) == pdTRUE) {
        uart_write_bytes(LINK_UART_NUM, line, (size_t)len);
        fwrite(line, 1, (size_t)len, stdout);
        fflush(stdout);
        xSemaphoreGive(s_tx_mtx);
    } else if (!s_tx_mtx) {
        uart_write_bytes(LINK_UART_NUM, line, (size_t)len);
        fwrite(line, 1, (size_t)len, stdout);
        fflush(stdout);
    }
}

// The one gate every transmit call goes through.
static bool tx_permitted(bool manual)
{
    portENTER_CRITICAL(&s_perm_mux);
    s3_tx_perm_t p = s_perm;
    portEXIT_CRITICAL(&s_perm_mux);
    // Clock read after the copy, so it can never be older than p.rx_ms.
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    // The age is modular: kept, a dead permission would look fresh again every 49.7 days.
    if (p.valid && (uint32_t)(now - p.rx_ms) > S3_TX_PERM_TTL_MS) {
        portENTER_CRITICAL(&s_perm_mux);
        if (s_perm.rx_ms == p.rx_ms) s_perm.valid = false;   // not if a newer POSTURE landed
        portEXIT_CRITICAL(&s_perm_mux);
    }
    return s3_tx_permitted(&p, now, manual);
}

static int8_t read_temp_c(void)
{
    float t = 35.0f;
    if (s_tsens && temperature_sensor_get_celsius(s_tsens, &t) == ESP_OK) {
        if (t < -40.0f) t = -40.0f;
        if (t > 125.0f) t = 125.0f;
        return (int8_t)t;
    }
    return 0;
}

static void send_hb(void)
{
    uint32_t up_s = (uint32_t)(esp_timer_get_time() / 1000000ULL);
    int8_t temp_c = read_temp_c();
    uint8_t caps = (esp_sdr_ready && tx_permitted(true)) ? S3_TX_CAPS_MASK : 0u;
    uint32_t cfo_ms = 0, cfo_hits = 0;
    sdr_cfo_stats(&cfo_ms, &cfo_hits);
    char payload[128];
    snprintf(payload, sizeof(payload), "HB,%lu,%u,%ld,%d,%u,%u,%lu,%lu,%lu",
             (unsigned long)up_s,
             (unsigned)s_mode,
             (long)s_xtal_ppb,
             (int)temp_c,
             s_lte_ready ? 1u : 0u,
             (unsigned)caps,
             (unsigned long)s_tx_pkts,
             (unsigned long)cfo_ms,
             (unsigned long)cfo_hits);
    emit_frame(payload);
}

// mac: frame order, NULL when the report names no address.
static void emit_tx_evt(uint8_t kind, uint16_t mhz, uint8_t gain, int32_t cfo_hz,
                        const uint8_t *mac)
{
    char payload[96];
    int o = snprintf(payload, sizeof(payload), "TX,%u,%u,%u,%ld",
                     (unsigned)kind, (unsigned)mhz, (unsigned)gain, (long)cfo_hz);
    if (mac) {
        snprintf(payload + o, sizeof(payload) - (size_t)o, ",%02x:%02x:%02x:%02x:%02x:%02x",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    }
    emit_frame(payload);
}

typedef struct {
    uint8_t  mac[6];         // random static, frame order
    int32_t  cfo_hz;         // the crystal: kept when the address changes, as on a real phone
    uint16_t company_id;
    int64_t  born_ms;
    uint32_t life_ms;        // 0 until the first identity, so the slot starts expired
    int64_t  announced_ms;
} decoy_slot_t;

// The address is sent twice because UART frames get lost: the announcement tells
// the C6 before the first advert, and every decoy report repeats it, so one lost
// announcement heals with the first report.
static void decoy_new_identity(decoy_slot_t *s, int64_t now)
{
    esp_fill_random(s->mac, sizeof(s->mac));
    s->mac[0] |= 0xC0;
    s->born_ms = now;
    s->life_ms = DECOY_LIFE_MIN_MS + esp_random() % (DECOY_LIFE_MAX_MS - DECOY_LIFE_MIN_MS + 1u);
    emit_tx_evt(SENT_TX_KIND_DECOY_ID, 0u, 0u, 0, s->mac);
    s->announced_ms = esp_timer_get_time() / 1000LL;
}

static uint8_t nprb_to_mhz(int nprb)
{
    switch (nprb) {
        case 6:   return 1;
        case 15:  return 3;
        case 25:  return 5;
        case 50:  return 10;
        case 75:  return 15;
        case 100: return 20;
        default:  return 0;
    }
}

static void emit_cell(const struct cell *c)
{
    uint32_t mhz_x10 = (c->khz > 0) ? (uint32_t)(c->khz / 100) : 0;
    uint32_t plmn = 0;
    uint32_t tac = 0;
    uint32_t cid = 0;
    if (c->sib1 && c->si.nplmn > 0) {
        plmn = sentinel_plmn(c->si.plmn[0].mcc, c->si.plmn[0].mnc, c->si.plmn[0].mnc_digits);
    }
    if (plmn) {
        tac = (uint32_t)c->si.tac;
        cid = (uint32_t)c->si.cell_id;
    }
    int sig_x10 = (int)lroundf(c->signal_db * 10.0f);
    int snr_x10 = (int)lroundf(c->snr_db * 10.0f);
    uint8_t bw  = nprb_to_mhz(c->nprb);

    char payload[160];
    snprintf(payload, sizeof(payload), "CELL,%lu,%u,%u,%lu,%lu,%lu,%d,%d,%u",
             (unsigned long)mhz_x10,
             (unsigned)(c->band > 0 ? c->band : 0),
             (unsigned)(c->pci > 0 ? c->pci : 0),
             (unsigned long)plmn,
             (unsigned long)tac,
             (unsigned long)cid,
             sig_x10,
             snr_x10,
             (unsigned)bw);
    emit_frame(payload);
}

static void emit_spec(const sentinel_spec_t *sp)
{
    char payload[192];
    int o = snprintf(payload, sizeof(payload), "SPEC,%u,%u,%d,%d,",
                     (unsigned)sp->center_mhz,
                     (unsigned)sp->bw_mhz,
                     (int)sp->peak_dbm,
                     (int)sp->floor_dbm);
    for (int i = 0; i < sp->nbins && o < (int)sizeof(payload) - 8; i++) {
        o += snprintf(payload + o, sizeof(payload) - (size_t)o, "%s%d",
                      i ? ":" : "", (int)sp->bins[i]);
    }
    emit_frame(payload);
}

static void emit_vtx(const sentinel_vtx_t *v)
{
    char payload[96];
    snprintf(payload, sizeof(payload), "VTX,%u,%u,%d,%u",
             (unsigned)v->mhz,
             (unsigned)v->bw_mhz,
             (int)v->peak_dbm,
             (unsigned)v->kind);
    emit_frame(payload);
}

static cfo_agg_t s_cfo_agg;          // zeroed is empty; used by the SDR task only

static void on_cfo(const cfo_hit_t *hit)
{
    cfo_hit_t r;
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    if (!cfo_agg_add(&s_cfo_agg, hit, now, &r)) return;

    // The link runs at 115200 baud, and with more than CFO_AGG_SLOTS devices around the aggregator no
    // longer limits the reports: at most CFO_FRAMES_PER_S in any second, the rest are dropped.
    static uint32_t sent_ms[CFO_FRAMES_PER_S];
    static unsigned oldest;
    if (sent_ms[oldest] && now - sent_ms[oldest] < 1000u) return;
    sent_ms[oldest] = now;
    oldest = (oldest + 1u) % CFO_FRAMES_PER_S;

    char payload[96];
    snprintf(payload, sizeof(payload), "CFO,0,%02x:%02x:%02x:%02x:%02x:%02x,%ld,%d,%u,%u",
             r.mac[0], r.mac[1], r.mac[2], r.mac[3], r.mac[4], r.mac[5],
             (long)r.cfo_hz, (int)r.rssi_dbm, (unsigned)r.channel, (unsigned)r.sigma_hz);
    emit_frame(payload);
}

static void run_spec_once(void)
{
    if (!esp_sdr_ready) return;
    sentinel_spec_t sp;
    sentinel_vtx_t vtx[2];
    int nvtx = 0;
    if (sdr_spec_sweep(&sp, vtx, 2, &nvtx) == 0) {
        emit_spec(&sp);
        for (int i = 0; i < nvtx; i++) emit_vtx(&vtx[i]);
    }
}

// scan.c's console output (see CMakeLists.txt) without the two lines it prints for every call.
int lte_scan_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
int lte_scan_printf(const char *fmt, ...)
{
    if (strncmp(fmt, "scan: %ld.%ld - ", 16) == 0 || strncmp(fmt, "scan: %d points", 15) == 0) return 0;
    va_list ap;
    va_start(ap, fmt);
    int n = sdr_console_vprintf(fmt, ap);
    va_end(ap);
    return n;
}

// The crystal, from the pass's strongest cell. True if it was measured.
static bool measure_crystal(void)
{
    // The measurement searches +-15 kHz only: an unknown crystal starts from the cell's own value.
    if (!s_xtal_stored && labs(s_best.ppb) <= SCAN_XTAL_MAX_PPB) (void)esp_sdr_set_freq_corr_ppb(s_best.ppb);

    int32_t ppb = 0;
    int which = -1;
    if (scan_xtal_measure(&s_best, 1, &ppb, &which) != 0 || labs(ppb) > SCAN_XTAL_MAX_PPB) return false;
    int32_t stored = 0;
    bool have = (board_xtal_load(&stored) == 0);
    if (!have || labs(stored - ppb) > 1000) {
        s_xtal_stored = (board_xtal_store(ppb) == 0);
    } else {
        ppb = stored;
    }
    s_xtal_ppb = ppb;
    (void)esp_sdr_set_freq_corr_ppb(ppb);
    cfo_agg_init(&s_cfo_agg);       // no average may mix the two corrections
    // Before any CFO measured with it: the C6 would shift such a value a second time.
    send_hb();
    ESP_LOGI(TAG, "Crystal calibrated: %ld ppb", (long)ppb);
    return true;
}

// One piece of LTE work, if any is due: a known carrier, some points of the sweep or the end of a pass.
// True while the first sweep runs, which leaves listening to the waits for the spectrum.
static bool lte_step(int64_t last_spec)
{
    uint8_t reg = s_lte_region;
    int64_t now = esp_timer_get_time() / 1000LL;
    if (reg != s_sched.region) {
        lte_sched_region(&s_sched, reg, s_lte_ranges[reg], 3, (uint32_t)now);
        s_have_best = false;
    }
    if (s_lte_now) {
        s_lte_now = false;
        lte_sched_scan_now(&s_sched);
    }
    lte_sched_step_t step = lte_sched_next(&s_sched, (uint32_t)now, (uint32_t)(now - last_spec));
    if (step.kind == LTE_SCHED_IDLE) return false;

    int64_t start = esp_timer_get_time() / 1000LL;
    bool measure = step.kind == LTE_SCHED_PASS_END && s_have_best &&
                   lte_sched_xtal_due(&s_sched, (uint32_t)start);
    // A pass end without a measurement leaves the radio alone: with the frequency still at 2414 MHz the
    // listening takes gain and filter to be its own.
    bool radio = step.kind != LTE_SCHED_PASS_END || measure;
    if (radio) {   // the fixed filter and gain that NoModem's scan_run() expects
        (void)esp_sdr_rx_set_lpf(0);
        (void)esp_sdr_rx_set_gain(40);
    }
    int n = 0;
    if (step.kind == LTE_SCHED_PASS_END) {
        if (measure && measure_crystal()) lte_sched_xtal_done(&s_sched, (uint32_t)start);
        s_have_best = false;
    } else {
        const int32_t range[1][2] = { { step.lo, step.hi } };
        n = scan_run(range, 1, s_xtal_stored ? 3 : CS_SHIFTS_WIDE, s_cells, SCAN_CELLS_MAX);
        for (int i = 0; i < n; i++) {
            const struct cell *c = &s_cells[i];
            if (lte_sched_cell(&s_sched, c->khz, c->pci, (int32_t)lroundf(c->cfo_hz))) emit_cell(c);
            if (step.kind == LTE_SCHED_CARRIER && c->xtal_ok &&
                (!s_have_best || c->signal_db > s_best.signal_db)) {
                s_best = *c;
                s_have_best = true;
            }
        }
    }
    if (radio) {
        // The correction the C6 was told (scan_run changes it for an unknown crystal), and the automatic
        // filter and gain the other users of the radio had before them.
        (void)esp_sdr_set_freq_corr_ppb(s_xtal_ppb);
        (void)esp_sdr_rx_set_lpf(ESP_SDR_RX_LPF_AUTO);
        (void)esp_sdr_rx_set_gain(ESP_SDR_RX_GAIN_AUTO);
    }

    int64_t end = esp_timer_get_time() / 1000LL;
    int32_t sent = lte_sched_done(&s_sched, step, (uint32_t)(end - start), n, (uint32_t)end);
    if (sent >= 0) {
        // The C6 judges the scan as a whole, so it is told where the scan ends, found or not.
        char done[24];
        snprintf(done, sizeof(done), "SCAN,%ld,%u", (long)sent, (unsigned)s_sched.progress);
        emit_frame(done);
        ESP_LOGI(TAG, "LTE pass (%s): %ld cell(s), %d carrier(s)", region_name(reg), (long)sent, s_sched.n);
    }
    lte_sched_list_t list;
    if (lte_sched_save(&s_sched, (uint32_t)end, &list)) carriers_save(&list);
    return lte_sched_first_sweep(&s_sched);
}

static void handle_cmd_line(const char *line)
{
    while (*line == ' ' || *line == '\t' || *line == '\r' || *line == '\n') line++;
    if (*line == '$') line++;

    char buf[256];
    strncpy(buf, line, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';

    char *star = strrchr(buf, '*');
#ifndef SENTINEL_ALLOW_UNFRAMED_CMD
    if (!star) return;
#endif
    if (star) {
        if (strlen(star + 1) != 4) return;
        unsigned got = 0;
        if (sscanf(star + 1, "%4X", &got) != 1) return;
        *star = '\0';
        uint16_t exp = sentinel_crc16((const uint8_t *)buf, (size_t)(star - buf));
        if ((uint16_t)got != exp) return;
    }

    if (strncmp(buf, "CMD,SCAN_SPEC", 13) == 0) {
        s_spec_now = true;
    } else if (strncmp(buf, "CMD,SCAN_LTE", 12) == 0) {
        s_lte_now = true;
    } else if (strncmp(buf, "CMD,REGION,", 11) == 0) {
        int r = atoi(buf + 11);
        if (r >= 0 && r <= 2) {
            uint8_t next = (uint8_t)r;
            if (next != s_lte_region) {
                s_lte_region = next;
                region_save(next);
                ESP_LOGI(TAG, "LTE region switched to %s", region_name(next));
            }
        }
    } else if (strncmp(buf, "CMD,SAFE", 8) == 0) {
        ESP_LOGI(TAG, "SAFE window sync received from C6");
    } else if (strncmp(buf, "CMD,POSTURE,", 12) == 0) {
        int p = 0, allow = 0, en = 0;
        if (sscanf(buf + 12, "%d,%d,%d", &p, &allow, &en) == 3) {
            s3_tx_perm_t next = {
                .valid     = true,
                .posture   = (uint8_t)(p >= 0 && p <= 3 ? p : 0),
                .allow_tx  = (allow != 0),
                .ism_tx_en = (en != 0),
                .rx_ms     = (uint32_t)(esp_timer_get_time() / 1000),
            };
            portENTER_CRITICAL(&s_perm_mux);
            s_perm = next;
            portEXIT_CRITICAL(&s_perm_mux);
        }
    } else if (strncmp(buf, "CMD,BISTATIC", 12) == 0) {
        int ch = 37, g = 3;
        if (buf[12] == ',') {
            (void)sscanf(buf + 13, "%d,%d", &ch, &g);
        }
        if (ch != 37 && ch != 38 && ch != 39) ch = 37;
        if (g < 0) g = 0;
        if (g > 10) g = 10;
        s_bistatic_ch  = (uint8_t)ch;
        s_bistatic_g   = (uint8_t)g;
        s_bistatic_now = true;
    } else if (strncmp(buf, "CMD,SELFTEST", 12) == 0) {
        s_selftest_now = true;
    }
}

static void rx_task(void *arg)
{
    (void)arg;
    char line[256];
    size_t pos = 0;
    uint8_t chunk[64];

    for (;;) {
        int n = uart_read_bytes(LINK_UART_NUM, chunk, sizeof(chunk), pdMS_TO_TICKS(100));
        if (n <= 0) continue;
        for (int i = 0; i < n; i++) {
            char c = (char)chunk[i];
            if (c == '\n' || c == '\r') {
                if (pos > 0) {
                    line[pos] = '\0';
                    handle_cmd_line(line);
                    pos = 0;
                }
            } else if (pos + 1 < sizeof(line)) {
                line[pos++] = c;
            } else {
                pos = 0;
            }
        }
    }
}

static void hb_task(void *arg)
{
    (void)arg;
    for (;;) {
        send_hb();
        vTaskDelay(pdMS_TO_TICKS(HB_PERIOD_MS));
    }
}

static void sdr_task(void *arg)
{
    (void)arg;

    int32_t ppb = 0;
    s_xtal_stored = (board_xtal_load(&ppb) == 0);
    if (s_xtal_stored) s_xtal_ppb = ppb;

    int rc = esp_sdr_set_freq_corr_ppb(ppb);
    if (rc == 0) rc = esp_sdr_init();
    if (rc == 0) rc = esp_sdr_rx_set_lpf(0);
    if (rc == 0) rc = esp_sdr_rx_set_gain(40);
    if (rc == 0) rc = scan_init();

    if (rc == 0) {
        s_lte_ready = true;
        s_mode = 2;
        ESP_LOGI(TAG, "NoModem receive-only LTE + raw-IQ SDR ready (xtal=%ld ppb, stored=%d)",
                 (long)ppb, (int)s_xtal_stored);
    } else {
        s_lte_ready = false;
        s_mode = 1;
        ESP_LOGE(TAG, "SDR/LTE init failed (rc=%d)", rc);
    }

    int64_t last_spec  = 0;
    int64_t last_decoy = 0;
    uint8_t decoy_idx  = 0;

    static const uint16_t k_decoy_cids[DECOY_SLOTS] = {
        0x004C, 0x0075, 0x00E0, 0x0006, 0x000F, 0x0059, 0x0157, 0x02E5
    };
    static const uint8_t k_ble_chs[3] = { 37, 38, 39 };
    static decoy_slot_t slots[DECOY_SLOTS];
    for (int i = 0; i < DECOY_SLOTS; i++) {
        slots[i].cfo_hz     = (int32_t)(esp_random() % 40001u) - 20000;   // +/-20 kHz
        slots[i].company_id = k_decoy_cids[i];
    }

    // Light up the spectrum bars immediately on boot (twice, one period apart)
    // so the C6 catches $SPEC even when booting simultaneously with the S3.
    if (esp_sdr_ready) {
        run_spec_once();
        vTaskDelay(pdMS_TO_TICKS(SPEC_PERIOD_MS));
        run_spec_once();
        last_spec = esp_timer_get_time() / 1000LL;
    }

    if (s_lte_ready) {
        lte_sched_list_t list;
        uint8_t reg = s_lte_region;
        lte_sched_boot(&s_sched, reg, s_lte_ranges[reg], 3, carriers_load(&list) ? &list : NULL,
                       (uint32_t)(esp_timer_get_time() / 1000LL));
    }

    bool cfo_ready = esp_sdr_ready && sdr_cfo_init() == 0;
    if (esp_sdr_ready && !cfo_ready) ESP_LOGE(TAG, "CFO listening setup failed: it stays off");

    for (;;) {
        int64_t now = esp_timer_get_time() / 1000LL;

        if (s_spec_now || (esp_sdr_ready && (now - last_spec >= SPEC_PERIOD_MS))) {
            s_spec_now = false;
            run_spec_once();
            last_spec = esp_timer_get_time() / 1000LL;
        }

        if (esp_sdr_ready && s_selftest_now) {
            s_selftest_now = false;   // a refused request is dropped, not kept pending
            if (tx_permitted(true) && sdr_tx_send_selftest_burst(s_tx_seq++) == 0) {
                s_tx_pkts += 4u;
                emit_tx_evt(SDR_TX_KIND_SELFTEST, 2402u, 0u, 0, NULL);
            }
        }

        if (esp_sdr_ready && s_bistatic_now) {
            s_bistatic_now = false;
            uint8_t ch = s_bistatic_ch;
            uint8_t g  = s_bistatic_g;
            if (tx_permitted(true) && sdr_tx_send_bistatic_burst(ch, s_tx_seq, g) == 0) {
                s_tx_seq += 3u;
                s_tx_pkts += 3u;
                emit_tx_evt(SDR_TX_KIND_BISTATIC, (uint16_t)sdr_tx_ble_ch_to_mhz(ch), g, 0, NULL);
            }
        }

        if (esp_sdr_ready && (now - last_decoy >= DECOY_PERIOD_MS) &&
            tx_permitted(false)) {
            decoy_slot_t *s = &slots[decoy_idx % DECOY_SLOTS];
            int64_t t = esp_timer_get_time() / 1000LL;   // `now` predates the sweep above
            if (t - s->born_ms >= (int64_t)s->life_ms) decoy_new_identity(s, t);
            // A slot just renewed waits: this turn is skipped and it goes out on the next.
            if (esp_timer_get_time() / 1000LL - s->announced_ms >= DECOY_ANNOUNCE_MS) {
                uint8_t ch = k_ble_chs[decoy_idx % 3u];
                if (sdr_tx_send_cfo_decoy(ch, s->mac, s->cfo_hz, s->company_id, 3u) == 0) {
                    s_tx_pkts++;
                    emit_tx_evt(SDR_TX_KIND_CFO_DECOY, (uint16_t)sdr_tx_ble_ch_to_mhz(ch), 3u,
                                s->cfo_hz, s->mac);
                }
                decoy_idx++;
            }
            last_decoy = esp_timer_get_time() / 1000LL;
        }

        // One piece per turn, so that all of the above keeps its time.
        bool hurry = s_lte_ready && lte_step(last_spec);

        // Listen whenever there is nothing else to do. The one tick lets core 1's idle task run.
        if (hurry) {
            vTaskDelay(1);
        } else if (cfo_ready) {
            sdr_cfo_dwell(CFO_DWELL_MS, on_cfo);
            vTaskDelay(1);
        } else {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
}

void app_main(void)
{
    sdr_os_init();

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    s_lte_region = region_load();
    s_tx_mtx = xSemaphoreCreateMutex();

    temperature_sensor_config_t tcfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(10, 80);
    if (temperature_sensor_install(&tcfg, &s_tsens) == ESP_OK) {
        temperature_sensor_enable(s_tsens);
    }

    uart_config_t ucfg = {
        .baud_rate  = LINK_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(LINK_UART_NUM, LINK_RX_BUF_SZ, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(LINK_UART_NUM, &ucfg));
    ESP_ERROR_CHECK(uart_set_pin(LINK_UART_NUM, LINK_TX_GPIO, LINK_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    ESP_LOGI(TAG, "S3 SDR Sentinel starting (UART1 TX=%d RX=%d @ %d -> C6)",
             LINK_TX_GPIO, LINK_RX_GPIO, LINK_BAUD);

    xTaskCreatePinnedToCore(rx_task, "sent_rx", 4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(hb_task, "sent_hb", 4096, NULL, 4, NULL, 0);
    // The large frames on this task's path are in the vendor's LTE code: pdsch_decode 3184 bytes,
    // esp_sdr_cell_regs_build 2944, pdcch_candidate 2592, mib_decode_once 2512. The deepest direct-call
    // path (SIB1 decode) adds up to 7936. CMake's 2 KB frame check covers only the files of this project.
    xTaskCreatePinnedToCore(sdr_task, "sent_sdr", 16384, NULL, 4, NULL, 1);
}
