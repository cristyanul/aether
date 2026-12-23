// The S3's LTE schedule on a simulated clock and band plan. The loop below is sdr_task's: the spectrum
// when due, one LTE step, then 100 ms of listening. The costs are assumptions, not measurements:
// 0.15 s per raster point (vendor README), 0.8 s per cell found, 0.1 s per spectrum report.
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../sentinel_s3/main/lte_sched.h"

#define SPEC_MS     3000u
#define SPEC_COST   100u
#define DWELL_MS    101u
#define CELL_COST   800u
#define MIN         60000u
#define HOUR        (60u * MIN)
#define MAX_CELLS   128
#define NPOINTS     2003

static const int32_t EU[3][2]   = { {1840000, 1880000}, {2110000, 2200000}, {2620000, 2690000} };
static const int32_t NA[3][2]   = { {1930000, 1990000}, {2110000, 2155000}, {2620000, 2690000} };

typedef struct {
    int32_t khz;
    int     pci, cfo;
    bool    on;
} air_t;

typedef struct {
    lte_sched_t s;
    uint32_t region;
    const int32_t (*ranges)[2];
    air_t    air[MAX_CELLS];
    int      nair;
    uint32_t point_cost;
    uint32_t t;                  // wraps
    uint64_t el;                 // elapsed since boot, does not
    uint64_t last_spec, max_gap;
    uint64_t lte_ms, bg_ms, spec_ms, listen_ms;
    // SCAN frames
    int      scans, frames;
    uint32_t last_n;
    uint64_t scan_el, min_iv, max_iv;
    uint64_t heard[MAX_CELLS];   // when the last CELL frame of this air cell went out
    int      sent[MAX_CELLS];    // CELL frames since the last SCAN
    int      in_scan[MAX_CELLS]; // CELL frames of the last finished SCAN
    uint64_t visit[NPOINTS];
    uint64_t max_unseen;
} sim_t;

static sim_t W;

static int point_of(int32_t khz)
{
    int at = 0;
    for (int r = 0; r < 3; r++) {
        if (khz >= EU[r][0] && khz <= EU[r][1]) return at + (khz - EU[r][0]) / 100;
        at += (EU[r][1] - EU[r][0]) / 100 + 1;
    }
    return -1;
}

static int add(int32_t khz, int pci, int cfo)
{
    W.air[W.nair] = (air_t){ khz, pci, cfo, true };
    return W.nair++;
}

// Eight carriers with 1 to 4 cells, spread over the three bands.
static void add_country(const int32_t khz[8], int pci)
{
    for (int c = 0; c < 8; c++) {
        for (int i = 0; i <= c % 4; i++) add(khz[c], pci + 10 * c + i, 300 + i);
    }
}

static const int32_t HOME[8]  = { 1845000, 1862500, 2120000, 2140000, 2165000, 2630000, 2655000, 2680000 };
static const int32_t AWAY[8]  = { 1855000, 1875000, 2112000, 2152000, 2190000, 2625000, 2645000, 2670000 };

static void boot(const lte_sched_list_t *stored, uint32_t t0)
{
    air_t air[MAX_CELLS];
    int nair = W.nair;
    uint32_t cost = W.point_cost ? W.point_cost : 150u;
    memcpy(air, W.air, sizeof(air));
    memset(&W, 0, sizeof(W));
    memcpy(W.air, air, sizeof(air));
    W.nair = nair;
    W.point_cost = cost;
    W.t = t0;
    W.ranges = EU;
    W.min_iv = UINT64_MAX;
    lte_sched_boot(&W.s, 0, EU, 3, stored, t0);
}

static void reset_world(void)
{
    memset(&W, 0, sizeof(W));
}

static void tick(uint32_t ms)
{
    W.t += ms;
    W.el += ms;
}

static void spec(void)
{
    tick(SPEC_COST);
    W.spec_ms += SPEC_COST;
    if (W.el - W.last_spec > W.max_gap) W.max_gap = W.el - W.last_spec;
    W.last_spec = W.el;
}

// One scan_run over the points lo..hi.
static int scan(lte_sched_step_t step)
{
    uint64_t t0 = W.el;
    int found = 0;
    for (int32_t khz = step.lo; khz <= step.hi; khz += 100) {
        tick(W.point_cost);
        int p = point_of(khz);
        if (W.region == 0) {
            assert(p >= 0);
            if (W.el - W.visit[p] > W.max_unseen) W.max_unseen = W.el - W.visit[p];
            W.visit[p] = W.el;
        }
        for (int i = 0; i < W.nair; i++) {
            if (!W.air[i].on || W.air[i].khz != khz) continue;
            tick(CELL_COST);
            found++;
            if (!lte_sched_cell(&W.s, khz, W.air[i].pci, W.air[i].cfo)) continue;
            W.frames++;
            W.sent[i]++;
            W.heard[i] = W.el;
        }
    }
    W.lte_ms += W.el - t0;
    if (step.kind == LTE_SCHED_RANGE) W.bg_ms += W.el - t0;
    return found;
}

// One pass of sdr_task's loop.
static lte_sched_kind_t loop(void)
{
    if (W.el - W.last_spec >= SPEC_MS) spec();
    lte_sched_step_t step = lte_sched_next(&W.s, W.t);
    if (step.kind != LTE_SCHED_IDLE) {
        if (lte_sched_spec_first(&W.s, step, (uint32_t)(W.el - W.last_spec))) spec();
        uint64_t t0 = W.el;
        int n = 0;
        if (step.kind == LTE_SCHED_PASS_END) {
            if (W.s.n) {             // the crystal measurement: its cell four times over
                tick(W.point_cost + 4 * CELL_COST);
                W.lte_ms += W.el - t0;
            }
        } else {
            n = scan(step);
        }
        uint32_t sent = lte_sched_done(&W.s, step, (uint32_t)(W.el - t0), n, W.t);
        if (step.kind == LTE_SCHED_PASS_END) {
            assert((int)sent == W.frames);
            if (W.scans && W.el - W.scan_el < W.min_iv) W.min_iv = W.el - W.scan_el;
            if (W.scans && W.el - W.scan_el > W.max_iv) W.max_iv = W.el - W.scan_el;
            W.scan_el = W.el;
            W.scans++;
            W.last_n = sent;
            W.frames = 0;
            memcpy(W.in_scan, W.sent, sizeof(W.in_scan));
            memset(W.sent, 0, sizeof(W.sent));
        }
    }
    tick(DWELL_MS);
    W.listen_ms += DWELL_MS;
    return step.kind;
}

static void run_for(uint64_t ms)
{
    for (uint64_t end = W.el + ms; W.el < end; ) loop();
}

static void next_scan(void)
{
    for (int n = W.scans; W.scans == n; ) loop();
}

static bool known(int32_t khz)
{
    for (int i = 0; i < W.s.n; i++) if (W.s.carrier[i].khz == khz) return true;
    return false;
}

static bool all_known(const int32_t khz[8])
{
    for (int c = 0; c < 8; c++) if (!known(khz[c])) return false;
    return true;
}

static uint64_t until_known(const int32_t khz[8], uint64_t limit)
{
    uint64_t t0 = W.el;
    while (!all_known(khz)) {
        loop();
        assert(W.el - t0 <= limit);
    }
    return W.el - t0;
}

static lte_sched_list_t list_of(const int32_t khz[8])
{
    lte_sched_list_t l = { .region = 0, .n = 8 };
    memcpy(l.khz, khz, 8 * sizeof(khz[0]));
    return l;
}

static void test_first_boot(void)
{
    reset_world();
    add_country(HOME, 100);
    boot(NULL, 1000);
    uint64_t took = until_known(HOME, 12 * MIN);
    run_for(30 * MIN);
    printf("first boot: 8 carriers known after %u s, largest spectrum gap %u ms\n",
           (unsigned)(took / 1000), (unsigned)W.max_gap);
    assert(W.max_gap <= 5000);
}

static void test_second_boot(void)
{
    reset_world();
    add_country(HOME, 100);
    lte_sched_list_t l = list_of(HOME);
    boot(&l, 1000);
    spec();                      // the two sweeps at boot
    tick(1500);
    spec();
    next_scan();
    printf("second boot: first SCAN after %u s with %u cells\n", (unsigned)(W.el / 1000), (unsigned)W.last_n);
    assert(W.el <= 40000 && W.last_n == 20);
}

// Also the time wrap: the clock passes 2^32 after ten minutes.
static void test_settled(void)
{
    reset_world();
    add_country(HOME, 100);
    boot(NULL, 0u - 10u * MIN);
    run_for(1 * HOUR);
    W.min_iv = UINT64_MAX;
    W.max_iv = W.max_gap = W.max_unseen = 0;
    uint64_t bg = W.bg_ms, lte = W.lte_ms, spec_ms = W.spec_ms, listen = W.listen_ms, t0 = W.el;
    int scans = W.scans;
    for (int i = 0; i < NPOINTS; i++) W.visit[i] = W.el;
    run_for(6 * HOUR);
    for (int i = 0; i < NPOINTS; i++) {
        if (W.el - W.visit[i] > W.max_unseen) W.max_unseen = W.el - W.visit[i];
    }
    double all = (double)(W.el - t0);
    double bg_pct = 100.0 * (double)(W.bg_ms - bg) / all;
    printf("settled, 6 h: SCAN every %u..%u ms, every point within %u s, background %.1f %%, gap %u ms\n",
           (unsigned)W.min_iv, (unsigned)W.max_iv, (unsigned)(W.max_unseen / 1000), bg_pct,
           (unsigned)W.max_gap);
    assert(W.min_iv >= 175000 && W.max_iv <= 185000 && W.scans - scans >= 119);
    assert(W.max_unseen <= HOUR);
    assert(bg_pct <= 15.0);
    assert(W.max_gap <= 5000);   // the carriers with 4 cells

    // Today: the whole raster in one go (the spectrum once per band), then 180 s of rest.
    double b_lte = NPOINTS * 150.0 + 20 * CELL_COST + 3 * (150.0 + 4 * CELL_COST);
    double b_spec = (3 + 60) * (double)SPEC_COST;
    double b_rest = 180000.0 - 60 * (double)SPEC_COST;
    double b_all = b_lte + b_spec + b_rest + 3 * 250.0;
    printf("assumed: 0.15 s per point, 0.8 s per cell, 0.1 s per spectrum report, 8 carriers, 20 cells\n");
    printf("shares  LTE / spectrum / listening: today %.0f/%.1f/%.0f %%, settled %.1f/%.1f/%.1f %%\n",
           100 * b_lte / b_all, 100 * b_spec / b_all, 100 * b_rest / b_all,
           100.0 * (double)(W.lte_ms - lte) / all, 100.0 * (double)(W.spec_ms - spec_ms) / all,
           100.0 * (double)(W.listen_ms - listen) / all);
}

static void test_new_carrier_and_cell(void)
{
    reset_world();
    add_country(HOME, 100);
    boot(NULL, 1000);
    run_for(1 * HOUR);

    int other = add(2135000, 400, 200);
    uint64_t t0 = W.el;
    while (!W.heard[other]) {
        loop();
        assert(W.el - t0 <= HOUR);
    }
    printf("new carrier: found after %u s\n", (unsigned)((W.el - t0) / 1000));
    assert(known(2135000));
    next_scan();
    assert(W.in_scan[other] >= 1);
    next_scan();
    assert(W.in_scan[other] == 1);

    int cell = add(2140000, 401, 200);
    next_scan();
    assert(W.in_scan[cell] == 1);
}

static void test_other_country(void)
{
    reset_world();
    add_country(HOME, 100);
    boot(NULL, 1000);
    run_for(1 * HOUR);
    for (int i = 0; i < W.nair; i++) W.air[i].on = false;
    add_country(AWAY, 200);
    uint64_t took = until_known(AWAY, HOUR);
    printf("another country: 8 new carriers known after %u s\n", (unsigned)(took / 1000));
    run_for(2 * HOUR);
    assert(W.s.n == 8);          // the old ones are dropped
}

// The same cell at two neighbouring raster points, the better one above or below the other.
static void test_two_points(void)
{
    for (int side = -100; side <= 100; side += 200) {
        reset_world();
        add(2140000, 50, 1000);
        add(2140000 + side, 50, 40000);
        boot(NULL, 1000);
        run_for(1 * HOUR);
        assert(W.s.n == 1 && known(2140000));
        for (int k = 0; k < 20; k++) {
            next_scan();
            assert(W.last_n == 1 && W.in_scan[0] == 1 && W.in_scan[1] == 0);
        }
    }
    // By itself: the other point's cell is known already; a better point takes the carrier over, and
    // one CELL per SCAN stays one.
    lte_sched_t s;
    lte_sched_boot(&s, 0, EU, 3, NULL, 0);
    assert(lte_sched_cell(&s, 2140000, 50, -30000));
    assert(!lte_sched_cell(&s, 2140300, 50, 30000));
    assert(!lte_sched_cell(&s, 2140100, 50, 2000));
    assert(s.n == 1 && s.carrier[0].khz == 2140100);
    assert(lte_sched_cell(&s, 2140100, 51, 0));        // another PCI is another cell
    assert(lte_sched_cell(&s, 2140500, 50, 0));        // 400 kHz away: another cell
    assert(s.n == 2);
    // The point that kept the cell went silent: the other one does not wait for it to be dropped.
    lte_sched_boot(&s, 0, EU, 3, NULL, 0);
    lte_sched_cell(&s, 2140000, 50, 1000);
    lte_sched_done(&s, (lte_sched_step_t){ LTE_SCHED_CARRIER, 2140000, 2140000 }, 1000, 1, 0);
    assert(!lte_sched_cell(&s, 2140200, 50, 9000));
    lte_sched_scan_now(&s);
    lte_sched_step_t step = lte_sched_next(&s, 0);
    assert(step.kind == LTE_SCHED_CARRIER && step.lo == 2140000);
    lte_sched_done(&s, step, 1000, 0, 0);
    lte_sched_cell(&s, 2140200, 50, 9000);
    assert(s.n == 1 && s.carrier[0].khz == 2140200);
}

static void test_region_and_command(void)
{
    reset_world();
    add_country(HOME, 100);
    boot(NULL, 1000);
    run_for(1 * HOUR);

    // Command in the middle of a pass: the running pass answers it, no second SCAN follows.
    while (!W.s.in_pass) loop();
    lte_sched_scan_now(&W.s);
    next_scan();
    assert(W.last_n == 20);
    uint64_t t0 = W.el;
    next_scan();
    assert(W.el - t0 > 170000);
    // Between passes: at once, and the next one 180 s later.
    run_for(20000);
    t0 = W.el;
    lte_sched_scan_now(&W.s);
    next_scan();
    assert(W.el - t0 <= 30000 && W.last_n == 20);
    t0 = W.el;
    next_scan();
    assert(W.el - t0 > 170000 && W.el - t0 < 190000);

    // Region change in the middle of a pass.
    while (!W.s.in_pass) loop();
    loop();
    lte_sched_region(&W.s, 1, NA, 3, W.t);
    W.region = 1;
    W.frames = 0;
    memset(W.sent, 0, sizeof(W.sent));
    assert(W.s.n == 0 && !W.s.in_pass && W.s.sent == 0);
    lte_sched_step_t step = lte_sched_next(&W.s, W.t);
    assert(step.kind == LTE_SCHED_RANGE && step.lo == 1930000);
    lte_sched_done(&W.s, step, 450, 0, W.t + 450);
    t0 = W.el;
    next_scan();
    assert(W.el - t0 > 170000);
}

// Nothing on air: SCAN,0 every 180 s, at half of the time at most.
static void test_nothing_found(void)
{
    reset_world();
    boot(NULL, 1000);
    run_for(2 * HOUR);
    printf("no cells: %d SCANs in 2 h, LTE %.1f %%\n", W.scans, 100.0 * (double)W.lte_ms / (double)W.el);
    assert(W.scans >= 39 && W.last_n == 0 && W.s.n == 0);
    assert(W.min_iv >= 175000 && W.max_iv <= 185000);
    assert(100 * (W.lte_ms - LTE_SCHED_PIECE_MS) <= 50 * W.el);   // the last piece's rest is still to come
    assert(W.max_gap <= 4000);
}

// Twenty passes without a cell end a carrier, no fewer; a cell in between starts the count again.
static void test_drop(void)
{
    reset_world();
    lte_sched_list_t l = { .region = 0, .n = 2, .khz = { 1845000, 2140000 } };
    int a = add(2140000, 7, 0);
    boot(&l, 1000);
    for (int k = 0; k < LTE_SCHED_DROP_PASSES - 1; k++) next_scan();
    assert(known(1845000));
    next_scan();
    assert(!known(1845000) && known(2140000));
    W.air[a].on = false;
    for (int k = 0; k < 19; k++) next_scan();
    W.air[a].on = true;
    next_scan();
    W.air[a].on = false;
    for (int k = 0; k < 19; k++) next_scan();
    assert(known(2140000));
    next_scan();
    assert(!known(2140000));
}

static void test_piece_size(void)
{
    static const struct { uint32_t cost; int points; } k[] = { {20, 5}, {150, 3}, {300, 1}, {900, 1} };
    for (unsigned i = 0; i < sizeof(k) / sizeof(k[0]); i++) {
        reset_world();
        W.point_cost = k[i].cost;
        boot(NULL, 1000);
        run_for(5 * MIN);
        lte_sched_step_t step;
        do {
            step = lte_sched_next(&W.s, W.t);
            W.t += 100;
        } while (step.kind != LTE_SCHED_RANGE);
        assert((step.hi - step.lo) / 100 + 1 == k[i].points);
    }
    reset_world();               // slow points: the spectrum still comes on time
    W.point_cost = 440;
    boot(NULL, 1000);
    run_for(1 * HOUR);
    assert(W.max_gap <= 4000);
}

static void test_list_full(void)
{
    lte_sched_t s;
    lte_sched_boot(&s, 0, EU, 3, NULL, 0);
    for (int i = 0; i < LTE_SCHED_CARRIERS; i++) assert(lte_sched_cell(&s, 2620000 + 1000 * i, i, 0));
    assert(s.n == LTE_SCHED_CARRIERS);
    for (int i = 0; i < s.n; i++) s.carrier[i].missed = i == 5 ? 3 : 1;
    assert(lte_sched_cell(&s, 1845000, 99, 0));
    assert(s.n == LTE_SCHED_CARRIERS && s.carrier[0].khz == 1845000);
    for (int i = 0; i < s.n; i++) assert(s.carrier[i].khz != 2625000);   // the stalest made room
    for (int i = 0; i < 10; i++) assert(lte_sched_cell(&s, 1845000, 200 + i, 0));
    assert(s.carrier[0].ncells == LTE_SCHED_PCIS);
}

static void test_stored_list(void)
{
    lte_sched_t s;
    lte_sched_list_t out;
    // Only raster points of this region, each once; another region's list is not used.
    lte_sched_list_t bad = { .region = 0, .n = 6,
                             .khz = { 2140000, 2140000, 2140050, 100, 2000000, 1840000 } };
    lte_sched_boot(&s, 0, EU, 3, &bad, 0);
    assert(s.n == 2 && s.carrier[0].khz == 1840000 && s.carrier[1].khz == 2140000);
    bad.n = 4000000000u;
    lte_sched_boot(&s, 0, EU, 3, &bad, 0);
    assert(s.n == 0);
    lte_sched_list_t na = { .region = 1, .n = 1, .khz = { 2140000 } };
    lte_sched_boot(&s, 0, EU, 3, &na, 0);
    assert(s.n == 0);

    // Written only when it changed, and at most once per 10 minutes.
    uint32_t t = 0u - 5u * MIN;  // across the time wrap
    lte_sched_boot(&s, 0, EU, 3, NULL, t);
    assert(!lte_sched_save(&s, t, &out));
    lte_sched_cell(&s, 2140000, 1, 0);
    assert(lte_sched_save(&s, t, &out) && out.n == 1 && out.khz[0] == 2140000 && out.region == 0);
    assert(!lte_sched_save(&s, t + HOUR, &out));
    lte_sched_boot(&s, 0, EU, 3, &out, t);
    assert(!lte_sched_save(&s, t, &out));
    lte_sched_cell(&s, 1845000, 2, 0);
    assert(lte_sched_save(&s, t, &out) && out.n == 2);
    lte_sched_cell(&s, 2650000, 3, 0);
    assert(!lte_sched_save(&s, t + 10 * MIN - 1, &out));
    assert(lte_sched_save(&s, t + 10 * MIN, &out) && out.n == 3);
    lte_sched_region(&s, 1, NA, 3, t + 11 * MIN);
    assert(!lte_sched_save(&s, t + 11 * MIN, &out));
    assert(lte_sched_save(&s, t + 20 * MIN, &out) && out.n == 0 && out.region == 1);
}

int main(void)
{
    test_first_boot();
    test_second_boot();
    test_settled();
    test_new_carrier_and_cell();
    test_other_country();
    test_two_points();
    test_region_and_command();
    test_nothing_found();
    test_drop();
    test_piece_size();
    test_list_full();
    test_stored_list();
    printf("OK\n");
    return 0;
}
