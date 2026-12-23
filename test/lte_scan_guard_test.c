// The S3's schedule (lte_sim.h) feeding the C6's tower guard through the wire format. 200 runs each,
// fixed seeds. The radio is a model, not a measurement: each tower is heard at its own rate per visit,
// +/-2 dB around its own signal.
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "lte_guard.h"
#include "lte_sim.h"

#define RUNS    200
#define PLMN    22601u
#define ALARMS  (LTE_ANOM_STRONG_UNKNOWN | LTE_ANOM_TAC_MISMATCH | LTE_ANOM_FOLLOWING_CELL)
#define FAKE    450

static uint32_t s_rng;
static uint32_t rnd(void) { s_rng ^= s_rng << 13; s_rng ^= s_rng >> 17; s_rng ^= s_rng << 5; return s_rng; }
static double unit(void) { return rnd() / 4294967296.0; }
static double gauss(void) { double v = -6; for (int i = 0; i < 12; i++) v += unit(); return v; }
static int noise_x10(void) { return (int)(rnd() % 41u) - 20; }
static void seed(int scenario, int run)
{
    s_rng = 0x9E3779B9u * (uint32_t)(scenario * 1000 + run + 1);
    for (int i = 0; i < 8; i++) rnd();
}

static lte_state_t C;                       // the C6
static int      s_sig[MAX_CELLS];
static uint16_t s_tac[MAX_CELLS];
static uint8_t  s_alarms;                   // every flag raised since the last reset
static int      s_moves;
static uint64_t s_fake_first;               // SCAN frame that carried the fake first, counted from 1
static uint64_t s_fake_flagged;             // SCAN frame that raised its alarm
static uint64_t s_flag_el;                  // and when
static lte_baseline_rec_t s_suspects[LTE_MAX_SUSPECTS];   // as the C6's flash holds them
static int      s_nsuspects;
static int      s_fake_alarms;              // STRONG or TAC alarms raised by the fake

static void wire(const char *payload, sentinel_msg_t *m)
{
    char line[192];
    snprintf(line, sizeof(line), "$%s", payload);   // no CRC: a third of the time, and tested on its own
    bool ok = sentinel_parse_line(line, m);
    assert(ok);
}

// As emit_cell in sentinel_s3/main/main.c.
static void send_cell(int32_t khz, int pci, uint16_t tac, uint32_t cell_id, int sig_x10)
{
    int mhz = khz / 1000;
    int band = mhz < 1900 ? 3 : mhz < 2000 ? 2 : mhz < 2400 ? 1 : 7;
    char payload[160];
    snprintf(payload, sizeof(payload), "CELL,%u,%d,%d,%u,%u,%u,%d,%d,%u", (unsigned)(khz / 100), band, pci,
             cell_id ? PLMN : 0u, (unsigned)(cell_id ? tac : 0), (unsigned)cell_id, sig_x10, 100, 10u);
    sentinel_msg_t m;
    wire(payload, &m);
    lte_ingest_cell(&C, &m.d.cell, (uint32_t)W.el);
}

static void on_cell(int i)
{
    send_cell(W.air[i].khz, W.air[i].pci, s_tac[i], 1000u + (uint32_t)W.air[i].pci, s_sig[i] + noise_x10());
}

static void on_scan(uint32_t n)
{
    char payload[24];
    snprintf(payload, sizeof(payload), "SCAN,%u,%u", (unsigned)n, (unsigned)W.s.progress);
    sentinel_msg_t m;
    wire(payload, &m);
    assert(m.d.scan_end.has_progress);
    lte_scan_progress(&C, m.d.scan_end.progress);
    uint8_t newly = lte_on_scan_end(&C, m.d.scan_end.ncells, (uint32_t)W.el);
    s_alarms |= newly & ALARMS;
    if (newly && C.top_anom.pci == FAKE) s_fake_alarms++;
    s_moves += lte_take_macro_move(&C);
    if (lte_suspects_due(&C, (uint32_t)W.el)) s_nsuspects = lte_export_suspects(&C, s_suspects, LTE_MAX_SUSPECTS);
    for (int i = 0; i < W.nair; i++) {
        if (W.air[i].pci == FAKE && W.in_scan[i] && !s_fake_first) s_fake_first = (uint64_t)W.scans;
    }
    for (int i = 0; i < C.ncells && !s_fake_flagged; i++) {
        if (C.cells[i].pci == FAKE && (C.cells[i].anom_flags & (LTE_ANOM_STRONG_UNKNOWN | LTE_ANOM_TAC_MISMATCH))) {
            s_fake_flagged = (uint64_t)W.scans;
            s_flag_el = W.el;
        }
    }
}

static bool hears(const air_t *a) { return (int)(rnd() % 100u) < a->pct; }

static int add_tower(int32_t khz, int pci)
{
    int i = sim_add(khz, pci, 0);
    W.air[i].pct = 60 + (int)(rnd() % 36u);
    s_sig[i] = -550 - (int)(rnd() % 300u);
    s_tac[i] = (uint16_t)(100 + pci / 40);
    return i;
}

// Eight carriers with 1 to 4 towers.
static void add_towers(const int32_t khz[8], int pci)
{
    for (int c = 0; c < 8; c++) {
        for (int i = 0; i <= c % 4; i++) add_tower(khz[c], pci + 10 * c + i);
    }
}

static const int32_t NA_HOME[8] = { 1935000, 1955000, 1975000, 2112000, 2140000, 2625000, 2650000, 2680000 };

static void world(void)
{
    memset(&W, 0, sizeof(W));
    W.hears = hears;
    W.on_cell = on_cell;
    W.on_scan = on_scan;
    s_alarms = 0;
    s_moves = 0;
    s_fake_first = s_fake_flagged = s_flag_el = 0;
    s_nsuspects = 0;
}

// The C6 as after a reboot at home, with the towers it learned there once.
static void boot_c6_at_home(void)
{
    lte_init(&C);
    lte_begin_safe(&C, 0, 180000u);
    for (int i = 0; i < W.nair; i++) on_cell(i);
    lte_on_scan_end(&C, 0, 1000u);
    lte_baseline_rec_t saved[LTE_MAX_BASELINE];
    int n = lte_export_baseline(&C, saved, LTE_MAX_BASELINE);
    assert(n > 0);
    lte_init(&C);
    lte_import_baseline(&C, saved, n, 0);
}

static lte_sched_list_t home_list(void)
{
    lte_sched_list_t l = { .region = 0, .n = 8 };
    memcpy(l.khz, HOME, sizeof(HOME));
    return l;
}

// The S3 has no list yet, after an update, and the C6 knows the place.
static void sim_after_update(void)
{
    int alarmed = 0, moved = 0;
    for (int run = 0; run < RUNS; run++) {
        seed(1, run);
        world();
        add_towers(HOME, 100);
        boot_c6_at_home();
        sim_boot(NULL, 1000);
        sim_run(6 * HOUR);
        alarmed += s_alarms != 0;
        moved += s_moves != 0;
    }
    printf("empty list at home, 6 h:            alarms in %d/200 runs, a move in %d/200\n", alarmed, moved);
    assert(alarmed <= 2);
    assert(moved <= 10);
}

static void sim_elsewhere(bool region)
{
    int alarmed = 0, moved = 0;
    for (int run = 0; run < RUNS; run++) {
        seed(region ? 2 : 3, run);
        world();
        add_towers(HOME, 100);
        boot_c6_at_home();
        lte_sched_list_t l = home_list();
        sim_boot(&l, 1000);
        sim_run(1 * HOUR);
        assert(!s_alarms);
        for (int i = 0; i < W.nair; i++) W.air[i].on = false;
        if (region) {
            add_towers(NA_HOME, 200);
            W.region = 1;
            lte_sched_region(&W.s, 1, NA, 3, W.t);
            lte_new_region(&C);
            W.frames = 0;
            memset(W.sent, 0, sizeof(W.sent));
        } else {
            add_towers(AWAY, 200);
        }
        s_moves = 0;
        sim_run(6 * HOUR);
        alarmed += s_alarms != 0;
        moved += s_moves != 0;
    }
    printf("%-35s alarms in %d/200 runs, a move in %d/200\n",
           region ? "region change, 6 h:" : "another country, 6 h:", alarmed, moved);
    assert(alarmed <= 5);
}

static void sim_fake(int32_t khz)
{
    bool known = khz == HOME[3];
    int flagged = 0;
    for (int run = 0; run < RUNS; run++) {
        seed(known ? 4 : 5, run);
        world();
        add_towers(HOME, 100);
        boot_c6_at_home();
        lte_sched_list_t l = home_list();
        sim_boot(&l, 1000);
        sim_run(3 * HOUR);
        int i = add_tower(khz, FAKE);
        W.air[i].pct = 95;                 // that strong, it is heard about every time
        s_sig[i] = -300;                   // 25 dB over the strongest a tower here can be
        s_tac[i] = 999;
        uint64_t t0 = W.el;
        sim_run(known ? HOUR : 70 * MIN);
        flagged += s_fake_flagged && (known ? s_fake_flagged - s_fake_first <= 2 : s_flag_el - t0 <= 70 * MIN);
    }
    printf("fake on %-27s flagged in %d/200 runs\n", known ? "a known carrier, within 2:" : "an unused one, in 70 min:", flagged);
    assert(flagged >= (known ? 195 : 190));
}

// lte_guard_test.c's town: towers on a jittered grid on three carriers, path loss with exponent 3.5,
// shadowing that changes every 500 m. A scan_run point holds 6 cells.
#define SPACING_KM 2.5
#define TX_DB      (-60)
#define REACH      6
#define FOLLOWER   503

static uint32_t mix(uint32_t a) { a ^= a >> 16; a *= 0x45d9f3bu; a ^= a >> 16; a *= 0x45d9f3bu; return a ^ (a >> 16); }

static uint32_t s_town_seed;
static double   s_x, s_y, s_heading;
static int      s_leg;                      // 3 minute legs walked

static int heard_cell(int32_t khz, int pci, uint16_t tac, uint32_t cell_id, int sig_x10)
{
    if (!lte_sched_cell(&W.s, khz, pci, 0)) return 1;
    W.frames++;
    bool decoded = rnd() % 2u;
    send_cell(khz, pci, tac, decoded ? cell_id : 0, sig_x10);
    return 1;
}

static int town(int32_t khz)
{
    if (khz != 1840000 && khz != 1850000 && khz != 1860000) return 0;
    // 20 scans parked, then 30 km/h with a wandering heading.
    for (int leg = (int)(W.el / 180000u) - 19; s_leg < leg; s_leg++) {
        s_heading += gauss() * 0.3;
        s_x += cos(s_heading) * 1.5;
        s_y += sin(s_heading) * 1.5;
    }
    int n = 0;
    if (khz == 1840000 && W.el >= 5 * 180000u) n += heard_cell(khz, FOLLOWER, 100, 1503, -600 + noise_x10());
    int gx = (int)floor(s_x / SPACING_KM), gy = (int)floor(s_y / SPACING_KM);
    for (int i = -REACH; i <= REACH; i++) {
        for (int j = -REACH; j <= REACH; j++) {
            int a = gx + i, b = gy + j;
            uint32_t h = mix((uint32_t)a * 73856093u ^ (uint32_t)b * 19349663u ^ s_town_seed);
            if (khz != 1840000 + 10000 * (int32_t)((h >> 8) % 3)) continue;
            double tx = (a + (h % 1000) / 1000.0) * SPACING_KM;
            double ty = (b + (h / 1000 % 1000) / 1000.0) * SPACING_KM;
            double dist = hypot(tx - s_x, ty - s_y);
            if (dist < 0.05) dist = 0.05;
            uint32_t cx = (uint32_t)(int)floor(s_x / 0.5), cy = (uint32_t)(int)floor(s_y / 0.5);
            double shadow = 0;
            for (uint32_t k = 0; k < 6; k++) {
                shadow += mix(h * 7919u + cx * 104729u + cy * 1299709u + s_town_seed + k * 31u) / 4294967296.0;
            }
            double db = TX_DB - 35 * log10(dist) + (shadow - 3) / 0.707 * 7 + gauss();
            if (unit() >= 1 / (1 + exp(-(db + 80) / 2)) || n == LTE_SCHED_PCIS) continue;
            n += heard_cell(khz, ((a + 2200) % 22) * 22 + (b + 2200) % 22,
                            (uint16_t)(100 + ((int)floor(tx / 6) & 15) * 16 + ((int)floor(ty / 6) & 15)),
                            1 + (h & 0xffffff), (int)(db * 10));
        }
    }
    return n;
}

static void sim_town_follower(void)
{
    int flagged = 0;
    for (int run = 0; run < RUNS; run++) {
        seed(6, run);
        world();
        W.more = town;
        s_town_seed = rnd();
        s_x = s_y = 0;
        s_heading = unit() * 6.283;
        s_leg = 0;
        lte_init(&C);
        lte_begin_safe(&C, 0, 180000u);
        lte_sched_list_t l = { .region = 0, .n = 3, .khz = { 1840000, 1850000, 1860000 } };
        sim_boot(&l, 1000);
        bool got = false;
        while (W.el < 3 * HOUR) {
            sim_next_scan();
            for (int i = 0; i < C.ncells; i++) {
                got = got || (C.cells[i].pci == FOLLOWER && (C.cells[i].anom_flags & LTE_ANOM_FOLLOWING_CELL));
            }
        }
        flagged += got;
    }
    printf("town drive, follower:               flagged in %d/200 trips\n", flagged);
    assert(flagged >= 190);
}

// Moved within the country: the same eight carriers with other towers, and one more carrier on the air.
// above_x10: how much stronger than the rest its tower is. At most 5 % of the runs with an alarm, 6 % at
// 150 ms; where the rate is so close to that that the seeds of 200 runs decide, 1,000 runs.
static void sim_extra_carrier(uint32_t point_ms, int above_x10, uint16_t tac, int runs)
{
    static const int32_t unused[6] = { 1852000, 1870000, 2130500, 2168000, 2640000, 2670000 };
    int alarmed = 0;
    for (int run = 0; run < runs; run++) {
        seed(7, run);
        world();
        W.point_cost = point_ms;
        add_towers(HOME, 100);
        boot_c6_at_home();
        lte_sched_list_t l = home_list();
        sim_boot(&l, 1000);
        sim_run(1 * HOUR + rnd() % (40 * MIN));
        for (int i = 0; i < W.nair; i++) W.air[i].on = false;
        int first = W.nair, best = -10000;
        add_towers(HOME, 200);
        for (int i = first; i < W.nair; i++) {
            s_tac[i] = 300;
            if (s_sig[i] > best) best = s_sig[i];
        }
        int x = add_tower(unused[rnd() % 6], FAKE);
        W.air[x].pct = 95;
        s_sig[x] = best + above_x10;
        s_tac[x] = tac;
        s_alarms = 0;
        sim_run(4 * HOUR);
        alarmed += s_alarms != 0;
    }
    printf("moved, one more carrier %2d dB up, %s TAC, %3u ms per point: false alarms in %d/%d runs\n",
           above_x10 / 10, tac == 300 ? "same   " : "unknown", (unsigned)point_ms, alarmed, runs);
    assert(alarmed <= runs * (point_ms == 150 ? 6 : 5) / 100);
}

// Rebooted at home: the stored baseline says what was there, so nothing has to be waited for.
static void sim_fake_after_reboot(void)
{
    int flagged = 0;
    for (int run = 0; run < RUNS; run++) {
        seed(8, run);
        world();
        add_towers(HOME, 100);
        boot_c6_at_home();
        lte_sched_list_t l = home_list();
        sim_boot(&l, 1000);
        sim_run(rnd() % HOUR);
        int i = add_tower(1870000, FAKE);
        W.air[i].pct = 95;
        s_sig[i] = -300;
        s_tac[i] = 999;
        uint64_t t0 = W.el;
        sim_run(70 * MIN);
        flagged += s_fake_flagged && s_flag_el - t0 <= 70 * MIN;
    }
    printf("fake in the first hour after a reboot at home: flagged in 70 min in %d/200 runs\n", flagged);
    assert(flagged >= 190);
}

static void all_on(int from, int to, bool on)
{
    for (int i = from; i < to; i++) W.air[i].on = on;
}

// Moved, 18 to 28 minutes later a blackout and a new first sweep, the extra tower on the air all the time.
static void sim_blackout_after_move(void)
{
    static const int32_t unused[6] = { 1852000, 1870000, 2130500, 2168000, 2640000, 2670000 };
    int alarmed = 0, swept = 0;
    for (int run = 0; run < RUNS; run++) {
        seed(10, run);
        world();
        add_towers(HOME, 100);
        boot_c6_at_home();
        lte_sched_list_t l = home_list();
        sim_boot(&l, 1000);
        sim_run(1 * HOUR + rnd() % (40 * MIN));
        all_on(0, W.nair, false);
        int first = W.nair, best = -10000;
        add_towers(HOME, 200);
        for (int i = first; i < W.nair; i++) {
            s_tac[i] = 300;
            if (s_sig[i] > best) best = s_sig[i];
        }
        int x = add_tower(unused[rnd() % 6], FAKE);
        W.air[x].pct = 95;
        s_sig[x] = best + 180;
        s_tac[x] = 300;
        s_alarms = 0;
        sim_run((18 + rnd() % 10) * MIN);
        all_on(first, W.nair, false);
        uint64_t t = W.el;
        while (!lte_sched_first_sweep(&W.s) && W.el < t + 15 * MIN) sim_loop();
        swept += lte_sched_first_sweep(&W.s);
        all_on(first, W.nair, true);
        sim_run(3 * HOUR);
        alarmed += s_alarms != 0;
    }
    printf("moved, blackout, new first sweep (%d/200): false alarms in %d/200 runs\n", swept, alarmed);
    assert(alarmed <= 10);
}

// One home tower 18 dB above the rest, alone on its carrier: learned at the first boot, then both chips
// reboot. It must be in the stored baseline, or at least not be called new. One that was flagged before
// the reboot, having been missed while learning, is meant to be flagged again.
static void sim_strong_home_tower(int towers)
{
    static const int32_t unused[6] = { 1852000, 1870000, 2130500, 2168000, 2640000, 2670000 };
    int alarmed = 0;
    for (int run = 0; run < RUNS; run++) {
        seed(towers, run);
        world();
        add_towers(HOME, 100);
        if (towers == 13) all_on(12, W.nair, false);
        int best = -10000;
        for (int i = 0; i < W.nair; i++) if (s_sig[i] > best) best = s_sig[i];
        int x = add_tower(unused[rnd() % 6], 400);
        W.air[x].pct = 95;
        s_sig[x] = best + 180;
        s_tac[x] = 100;
        lte_init(&C);
        lte_begin_safe(&C, 0, 180000u);
        sim_boot(NULL, 1000);
        sim_run(2 * HOUR);
        lte_baseline_rec_t saved[LTE_MAX_BASELINE];
        int n = lte_export_baseline(&C, saved, LTE_MAX_BASELINE);
        lte_sched_list_t l = W.flash;
        lte_init(&C);
        lte_import_baseline(&C, saved, n, 0);
        lte_import_suspects(&C, s_suspects, s_nsuspects);
        sim_boot(&l, 1000);
        s_alarms = 0;
        sim_run(4 * HOUR);
        alarmed += s_alarms != 0;
    }
    printf("home, %d towers, one 18 dB above, after a reboot: false alarms in %d/200 runs\n", towers, alarmed);
    assert(alarmed <= 2);
}

// Rebooted elsewhere, where one tower repeats the carrier and PCI of a stored one and no identity gets
// decoded: that is not home.
static bool s_was_home;

static void on_scan_home(uint32_t n)
{
    on_scan(n);
    s_was_home = s_was_home || C.at_home;
}

static void on_cell_blind(int i)
{
    send_cell(W.air[i].khz, W.air[i].pci, s_tac[i], 0, s_sig[i] + noise_x10());
}

static void sim_shared_pci(int stored)   // 1, 2 or 16
{
    int home = 0, alarmed = 0;
    for (int run = 0; run < RUNS; run++) {
        seed(40 + stored, run);
        world();
        W.on_cell = on_cell_blind;
        W.on_scan = on_scan_home;
        s_was_home = false;
        if (stored == 16) add_towers(HOME, 100);
        else for (int i = 0; i < stored; i++) add_tower(HOME[i * 3 + 1], 100 + i);
        lte_init(&C);
        lte_begin_safe(&C, 0, 180000u);
        for (int i = 0; i < W.nair; i++) on_cell_blind(i);
        lte_on_scan_end(&C, 0, 1000u);
        lte_baseline_rec_t saved[LTE_MAX_BASELINE];
        int n = lte_export_baseline(&C, saved, LTE_MAX_BASELINE);
        assert(n == stored);
        lte_init(&C);
        lte_import_baseline(&C, saved, n, 0);
        int32_t khz = saved[0].mhz_x10 * 100;
        int first = W.nair;
        all_on(0, first, false);
        add_towers(HOME, 200);
        int i = first;
        while (W.air[i].khz != khz) i++;
        W.air[i].pci = saved[0].pci;
        W.air[i].pct = 90;
        lte_sched_list_t l = home_list();
        sim_boot(&l, 1000);
        s_alarms = 0;
        sim_run(4 * HOUR);
        home += s_was_home;
        alarmed += s_alarms != 0;
    }
    printf("rebooted elsewhere, one PCI shared, %2d stored: taken for home in %d/200 runs, alarms in %d\n", stored,
           home, alarmed);
    // With one stored cell a single PCI match confirms the place (decided), so it is judged by that one.
    assert(home == 0 && (stored == 1 || alarmed <= 15));
}

// Powered on at a new place and "I'm safe" pressed soon: the loaded places' cells make room, and the new
// place is not taken for the loaded one. list: the S3's stored carriers, NULL for none. old_max: how many
// of 16 stored cells may still be the loaded place's, on average. Pressed while the S3 still goes through
// the old carriers, the window waits for a scan with cells, but that one may hold few.
static void sim_safe_elsewhere(const char *name, const int32_t *list, uint32_t from_ms, uint32_t to_ms,
                               int old_max)
{
    static const int32_t unused[6] = { 1852000, 1870000, 2130500, 2168000, 2640000, 2670000 };
    int old = 0, home = 0, alarmed = 0, stored = 0;
    for (int run = 0; run < RUNS; run++) {
        seed(71, run);
        world();
        W.on_scan = on_scan_home;
        s_was_home = false;
        add_towers(HOME, 100);
        boot_c6_at_home();
        int first = W.nair, best = -10000;
        all_on(0, first, false);
        add_towers(AWAY, 200);
        for (int i = first; i < W.nair; i++) {
            s_tac[i] = 300;
            if (s_sig[i] > best) best = s_sig[i];
        }
        int x = add_tower(unused[rnd() % 6], FAKE);
        W.air[x].pct = 95;
        s_sig[x] = best + 180;
        s_tac[x] = 300;
        lte_sched_list_t l = { .region = 0, .n = 8 };
        if (list) memcpy(l.khz, list, sizeof(l.khz));
        sim_boot(list ? &l : NULL, 1000);
        s_alarms = 0;
        sim_run(from_ms + rnd() % (to_ms - from_ms + 1));
        lte_begin_safe(&C, (uint32_t)W.el, 180000u);
        sim_run(30 * MIN);
        lte_baseline_rec_t saved[LTE_MAX_BASELINE];
        int n = lte_export_baseline(&C, saved, LTE_MAX_BASELINE);
        for (int i = 0; i < n; i++) old += saved[i].pci < 200;
        stored += n;
        sim_run(90 * MIN);
        home += s_was_home;
        alarmed += s_alarms != 0;
    }
    printf("new place, S3 list %-13s stored %.1f, %.1f of them old, taken for home %d/200, false alarms %d/200\n",
           name, (double)stored / RUNS, (double)old / RUNS, home, alarmed);
    assert(old <= old_max * RUNS && stored - old >= RUNS && home == 0 && alarmed <= 10);
}

// Only one stored tower is left on air. A fake on its carrier is still found.
static void sim_one_left(int stored)
{
    int flagged = 0;
    for (int run = 0; run < RUNS; run++) {
        seed(90 + stored, run);
        world();
        W.on_cell = on_cell_blind;
        for (int i = 0; i < stored; i++) add_tower(HOME[i * 2], 100 + i);
        lte_init(&C);
        lte_begin_safe(&C, 0, 180000u);
        for (int i = 0; i < W.nair; i++) on_cell_blind(i);
        lte_on_scan_end(&C, 0, 1000u);
        lte_baseline_rec_t saved[LTE_MAX_BASELINE];
        int n = lte_export_baseline(&C, saved, LTE_MAX_BASELINE);
        lte_init(&C);
        lte_import_baseline(&C, saved, n, 0);
        all_on(1, stored, false);
        add_tower(HOME[7], 150);
        lte_sched_list_t l = home_list();
        sim_boot(&l, 1000);
        sim_run(3 * HOUR);
        int x = add_tower(HOME[0], FAKE);
        W.air[x].pct = 95;
        s_sig[x] = -300;
        sim_run(HOUR);
        flagged += s_fake_flagged != 0;
    }
    printf("%d stored, one left on air, a fake on its carrier: flagged in %d/200 runs\n", stored, flagged);
    assert(flagged >= 185);
}

// A fake flagged at home stays one after both chips restart.
static void sim_fake_stays_flagged(void)
{
    int first = 0, again = 0;
    for (int run = 0; run < RUNS; run++) {
        seed(99, run);
        world();
        add_towers(HOME, 100);
        boot_c6_at_home();
        lte_baseline_rec_t saved[LTE_MAX_BASELINE];
        int n = lte_export_baseline(&C, saved, LTE_MAX_BASELINE);
        lte_sched_list_t l = home_list();
        sim_boot(&l, 1000);
        sim_run(2 * HOUR);
        int x = add_tower(1870000, FAKE);
        W.air[x].pct = 95;
        s_sig[x] = -300;
        s_tac[x] = 999;
        sim_run(HOUR);
        first += s_fake_flagged != 0;
        l = W.flash;
        lte_init(&C);
        lte_import_baseline(&C, saved, n, 0);
        lte_import_suspects(&C, s_suspects, s_nsuspects);
        sim_boot(&l, 1000);
        s_fake_flagged = 0;
        sim_run(2 * HOUR);
        again += s_fake_flagged != 0;
    }
    printf("fake flagged at home in %d/200 runs, again after a restart of both chips in %d/200\n", first, again);
    assert(first >= 190 && again >= 190);
}

// Both chips reboot: the C6 has its stored baseline and suspects, the S3 its stored carriers.
static void reboot_both(const lte_baseline_rec_t *saved, int n)
{
    lte_sched_list_t l = W.flash;
    lte_init(&C);
    lte_import_baseline(&C, saved, n, 0);
    lte_import_suspects(&C, s_suspects, s_nsuspects);
    sim_boot(l.n ? &l : NULL, 1000);
}

// A fake flagged at home is flagged again after a restart, whatever the session it was flagged in: the one
// of the first boot, one after a restart and a trip away and back, or one after a restart alone.
static void sim_flagged_in_session(int session)
{
    static const char *name[3] = { "since the first boot", "out and back home", "after a restart" };
    int first = 0, again = 0, moves = 0;
    for (int run = 0; run < RUNS; run++) {
        seed(100 + session, run);
        world();
        add_towers(HOME, 100);
        lte_init(&C);
        lte_begin_safe(&C, 0, 180000u);
        sim_boot(NULL, 1000);
        sim_run(2 * HOUR);
        lte_baseline_rec_t saved[LTE_MAX_BASELINE];
        int n = lte_export_baseline(&C, saved, LTE_MAX_BASELINE);
        if (session) {
            reboot_both(saved, n);
            sim_run(HOUR);
        }
        if (session == 1) {
            int home = W.nair;
            all_on(0, home, false);
            add_towers(AWAY, 200);
            s_moves = 0;
            sim_run(2 * HOUR);
            all_on(home, W.nair, false);
            all_on(0, home, true);
            sim_run(2 * HOUR);
            moves += s_moves >= 2;
        }
        s_fake_flagged = 0;
        int x = add_tower(1870000, FAKE);
        W.air[x].pct = 95;
        s_sig[x] = -300;
        s_tac[x] = 999;
        sim_run(2 * HOUR);
        first += s_fake_flagged != 0;
        reboot_both(saved, n);
        s_fake_flagged = 0;
        sim_run(HOUR);
        again += s_fake_flagged != 0;
    }
    printf("fake flagged %-21s in %d/200 runs, again after a restart in %d/200\n", name[session], first, again);
    assert(first >= 190 && again >= 190 && (session != 1 || moves >= 190));
}

// Puts one more fake on the air, FAKE + 1, and tells whether it is flagged within 2 SCANs of the first
// that carried it.
static bool second_fake_fast(int sig_x10)
{
    int y = add_tower(2168000, FAKE + 1);
    W.air[y].pct = 95;
    s_sig[y] = sig_x10;
    s_tac[y] = 998;
    int scans = W.scans, carried = 0;
    bool flagged = false;
    while (!flagged && W.scans - scans < 40) {
        sim_next_scan();
        if (W.in_scan[y] && !carried) carried = W.scans;
        for (int i = 0; i < C.ncells; i++) {
            flagged = flagged || (C.cells[i].pci == FAKE + 1 && C.cells[i].anom_flags);
        }
    }
    W.air[y].on = false;
    return flagged && W.scans - carried <= 2;
}

// A fake that was flagged is no measure for the next one, whether that is as strong, weaker or stronger.
#define SECOND_RUNS 100
static void sim_second_fake(int pct, int sig_x10)
{
    int fast = 0;
    for (int run = 0; run < SECOND_RUNS; run++) {
        seed(110, run);
        world();
        add_towers(HOME, 100);
        boot_c6_at_home();
        lte_sched_list_t l = home_list();
        sim_boot(&l, 1000);
        sim_run(HOUR);
        int x = add_tower(1870000, FAKE);
        W.air[x].pct = pct;
        s_sig[x] = -300;
        s_tac[x] = 999;
        sim_run(HOUR + rnd() % (6 * HOUR));
        fast += second_fake_fast(sig_x10);
    }
    printf("first fake at -30 dB, heard %d %%; a second at %d dB flagged within 2 SCANs in %d/100 runs\n", pct,
           sig_x10 / 10, fast);
    assert(fast >= 90);
}

// A strong tower heard only now and then is forgotten in between, and must not alarm each time it is back.
// Another one, on another carrier, alarms as fast as ever: within 2 SCANs of the first that carried it. That
// fails about once in 200 runs whatever is on the air, so it gets 100 runs; the first 20 go on for 24 hours.
#define NAG_RUNS 20
#define LATE_RUNS 100
static void sim_nagging(int pct)
{
    static int late[2] = { -1, 0 };             // without the first tower `pct` changes nothing: run once
    int most = 0;
    for (int with = late[0] >= 0; with < 2; with++) {
        late[with] = 0;
        for (int run = 0; run < LATE_RUNS; run++) {
            seed(110, run);
            world();
            add_towers(HOME, 100);
            boot_c6_at_home();
            lte_sched_list_t l = home_list();
            sim_boot(&l, 1000);
            sim_run(HOUR);
            if (with) {
                int x = add_tower(1870000, FAKE);
                W.air[x].pct = pct;
                s_sig[x] = -300;
                s_tac[x] = 999;
            }
            s_fake_alarms = 0;
            uint64_t t0 = W.el;
            sim_run(HOUR + rnd() % (18 * HOUR));
            late[with] += !second_fake_fast(-100);
            if (run >= NAG_RUNS) continue;
            sim_run(t0 + 24 * HOUR - W.el);
            if (s_fake_alarms > most) most = s_fake_alarms;
        }
    }
    printf("strong tower heard %2d %%: at most %d alarms in 24 h; a second one flagged late in %d/100 runs, without "
           "the first %d/100\n", pct, most, late[1], late[0]);
    assert(most >= 1 && most <= 4 && late[0] <= 2 && late[1] <= 2);
}

// The first sweep of an S3 without a list takes longer than the learning window.
static void sim_first_boot(void)
{
    int sum = 0;
    for (int run = 0; run < RUNS; run++) {
        seed(9, run);
        world();
        add_towers(HOME, 100);
        lte_init(&C);
        lte_begin_safe(&C, 0, 180000u);
        sim_boot(NULL, 1000);
        sim_run(1 * HOUR);
        for (int i = 0; i < C.ncells; i++) sum += C.cells[i].baseline;
        assert(!s_alarms);
    }
    printf("first boot with an empty list: %.1f of 20 cells in the stored baseline\n", (double)sum / RUNS);
    assert(sum >= 14 * RUNS);
}

int main(void)
{
    sim_after_update();
    sim_elsewhere(true);
    sim_elsewhere(false);
    sim_fake(HOME[3]);
    sim_fake(1870000);
    sim_town_follower();
    static const uint32_t point_ms[3] = { 50, 150, 500 };
    for (int i = 0; i < 3; i++) {
        int runs = point_ms[i] == 50 ? RUNS : 5 * RUNS;    // 4.4 to 4.6 % over 4,000 seeds
        sim_extra_carrier(point_ms[i], 180, 300, runs);
        sim_extra_carrier(point_ms[i], 50, 999, runs);
    }
    sim_fake_after_reboot();
    sim_first_boot();
    sim_blackout_after_move();
    sim_strong_home_tower(13);
    sim_strong_home_tower(21);
    sim_shared_pci(1);
    sim_shared_pci(2);
    sim_shared_pci(16);
    sim_safe_elsewhere("empty:", NULL, 5000, 10 * MIN, 1);
    sim_safe_elsewhere("of the old:", HOME, 10000, 10000, 15);
    sim_safe_elsewhere("of the old:", HOME, 4 * MIN, 4 * MIN, 1);
    sim_safe_elsewhere("of the old:", HOME, 10 * MIN, 10 * MIN, 1);
    sim_safe_elsewhere("of the new:", AWAY, 5000, 5000, 1);
    for (int m = 2; m <= 4; m++) sim_one_left(m);
    sim_fake_stays_flagged();
    for (int session = 0; session < 3; session++) sim_flagged_in_session(session);
    static const int heard[4] = { 95, 60, 30, 10 };
    for (int i = 0; i < 4; i++) sim_nagging(heard[i]);
    static const int second[3] = { -280, -300, -330 };
    for (int i = 0; i < 3; i++) {
        sim_second_fake(95, second[i]);
        sim_second_fake(30, second[i]);
    }
    printf("OK\n");
    return 0;
}
