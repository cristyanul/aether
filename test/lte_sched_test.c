// The S3's LTE schedule on the simulated clock and band plan of lte_sim.h.
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "lte_sim.h"

static void reset_world(void)
{
    memset(&W, 0, sizeof(W));
}

static bool all_known(const int32_t khz[8])
{
    for (int c = 0; c < 8; c++) if (!sim_known(khz[c])) return false;
    return true;
}

static uint64_t until_known(const int32_t khz[8], uint64_t limit)
{
    uint64_t t0 = W.el;
    while (!all_known(khz)) {
        sim_loop();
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
    sim_add_country(HOME, 100);
    sim_boot(NULL, 1000);
    uint64_t took = until_known(HOME, 12 * MIN);
    assert(W.scans == 0 && !W.s.swept);
    while (!W.s.swept) sim_loop();
    printf("shares  LTE / spectrum / listening in the first sweep: %.1f/%.1f/%.1f %%\n",
           100.0 * (double)W.lte_ms / (double)W.el, 100.0 * (double)W.spec_ms / (double)W.el,
           100.0 * (double)W.listen_ms / (double)W.el);
    assert(W.scans == 0 && 100 * W.lte_ms <= 50 * W.el);
    while (W.scans == 0) sim_loop();   // every CELL frame so far is in its count
    uint64_t first = W.el;
    assert(W.last_n >= 20 && first <= 16 * MIN);
    sim_run(30 * MIN);
    printf("first boot: 8 carriers known after %u s, first SCAN after %u s, spectrum every %u..%u ms\n",
           (unsigned)(took / 1000), (unsigned)(first / 1000), (unsigned)W.min_gap, (unsigned)W.max_gap);
    assert(W.min_gap >= SPEC_MS && W.max_gap <= 5000);
}

static void test_second_boot(void)
{
    reset_world();
    sim_add_country(HOME, 100);
    lte_sched_list_t l = list_of(HOME);
    sim_boot(&l, 1000);
    sim_spec();                      // the two sweeps at boot
    sim_tick(SPEC_MS);
    sim_spec();
    sim_next_scan();
    printf("second boot: first SCAN after %u s with %u cells\n", (unsigned)(W.el / 1000), (unsigned)W.last_n);
    assert(W.el <= 40000 && W.last_n == 20);
}

// Also the time wrap: the clock passes 2^32 after ten minutes.
static void test_settled(void)
{
    reset_world();
    sim_add_country(HOME, 100);
    sim_boot(NULL, 0u - 10u * MIN);
    sim_run(1 * HOUR);
    W.min_iv = UINT64_MAX;
    W.max_iv = W.max_gap = W.max_unseen = 0;
    uint64_t bg = W.bg_ms, lte = W.lte_ms, spec_ms = W.spec_ms, listen = W.listen_ms, t0 = W.el;
    int scans = W.scans;
    for (int i = 0; i < NPOINTS; i++) W.visit[i] = W.el;
    sim_run(6 * HOUR);
    for (int i = 0; i < NPOINTS; i++) {
        if (W.el - W.visit[i] > W.max_unseen) W.max_unseen = W.el - W.visit[i];
    }
    double all = (double)(W.el - t0);
    double bg_pct = 100.0 * (double)(W.bg_ms - bg) / all;
    printf("settled, 6 h: SCAN every %u..%u ms, every point within %u s, background %.1f %%, gap %u ms\n",
           (unsigned)W.min_iv, (unsigned)W.max_iv, (unsigned)(W.max_unseen / 1000), bg_pct,
           (unsigned)W.max_gap);
    assert(W.min_iv >= 175000 && W.max_iv <= 190000 && W.scans - scans >= 119);
    assert(100 * (W.listen_ms - listen) > 65 * (W.el - t0));
    assert(W.max_unseen <= HOUR);
    assert(bg_pct <= 15.0);
    assert(W.min_gap >= SPEC_MS && W.max_gap <= 5000);   // the carriers with 4 cells

    // Today: the whole raster in one go (the spectrum once per band), then 180 s of rest.
    double b_lte = NPOINTS * 150.0 + 20 * CELL_COST + 3 * (150.0 + 4 * CELL_COST);
    double b_spec = (3 + 60) * (double)SPEC_COST;
    double b_rest = 180000.0 - 60 * (double)SPEC_COST;
    double b_all = b_lte + b_spec + b_rest + 3 * 250.0;
    printf("assumed: 0.15 s per point, 0.8 s per cell, 0.35 s per spectrum report, 8 carriers, 20 cells\n");
    printf("shares  LTE / spectrum / listening: today %.0f/%.1f/%.0f %%, settled %.1f/%.1f/%.1f %%\n",
           100 * b_lte / b_all, 100 * b_spec / b_all, 100 * b_rest / b_all,
           100.0 * (double)(W.lte_ms - lte) / all, 100.0 * (double)(W.spec_ms - spec_ms) / all,
           100.0 * (double)(W.listen_ms - listen) / all);
}

static void test_new_carrier_and_cell(void)
{
    reset_world();
    sim_add_country(HOME, 100);
    sim_boot(NULL, 1000);
    sim_run(1 * HOUR);

    int other = sim_add(2135000, 400, 200);
    uint64_t t0 = W.el;
    while (!W.heard[other]) {
        sim_loop();
        assert(W.el - t0 <= HOUR);
    }
    printf("new carrier: found after %u s\n", (unsigned)((W.el - t0) / 1000));
    assert(sim_known(2135000));
    sim_next_scan();
    assert(W.in_scan[other] >= 1);
    sim_next_scan();
    assert(W.in_scan[other] == 1);

    int cell = sim_add(2140000, 401, 200);
    sim_next_scan();
    assert(W.in_scan[cell] == 1);
}

static void test_other_country(void)
{
    reset_world();
    sim_add_country(HOME, 100);
    sim_boot(NULL, 1000);
    sim_run(1 * HOUR);
    for (int i = 0; i < W.nair; i++) W.air[i].on = false;
    sim_add_country(AWAY, 200);
    while (!lte_sched_first_sweep(&W.s)) sim_loop();   // after two passes that hear nothing
    int scans = W.scans;
    for (int c = 0; c < 8; c++) {   // nothing is forgotten for the new ones
        int i = 0;
        while (i < (int)W.flash.n && W.flash.khz[i] != HOME[c]) i++;
        assert(i < (int)W.flash.n);
    }
    uint64_t took = until_known(AWAY, HOUR);
    while (lte_sched_first_sweep(&W.s)) sim_loop();
    assert(W.scans == scans);
    sim_next_scan();
    assert(W.last_n >= 20);
    printf("another country: 8 new carriers known after %u s\n", (unsigned)(took / 1000));
    sim_run(2 * HOUR);
    assert(W.s.n == 8);          // the old ones are dropped
}

// The same cell at two neighbouring raster points, the better one above or below the other.
static void test_two_points(void)
{
    for (int side = -100; side <= 100; side += 200) {
        reset_world();
        sim_add(2140000, 50, 1000);
        sim_add(2140000 + side, 50, 40000);
        sim_boot(NULL, 1000);
        sim_run(1 * HOUR);
        assert(W.s.n == 1 && sim_known(2140000));
        for (int k = 0; k < 20; k++) {
            sim_next_scan();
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
    lte_sched_step_t step = lte_sched_next(&s, 0, 0);
    assert(step.kind == LTE_SCHED_CARRIER && step.lo == 2140000);
    lte_sched_done(&s, step, 1000, 0, 0);
    lte_sched_cell(&s, 2140200, 50, 9000);
    assert(s.n == 1 && s.carrier[0].khz == 2140200);
}

static void test_region_and_command(void)
{
    reset_world();
    sim_add_country(HOME, 100);
    sim_boot(NULL, 1000);
    sim_run(1 * HOUR);

    // Command in the middle of a pass: the running pass answers it, no second SCAN follows.
    while (!W.s.in_pass) sim_loop();
    lte_sched_scan_now(&W.s);
    sim_next_scan();
    assert(W.last_n == 20);
    uint64_t t0 = W.el;
    sim_next_scan();
    assert(W.el - t0 > 170000);
    // Between passes: at once, and the next one 180 s later.
    sim_run(20000);
    t0 = W.el;
    lte_sched_scan_now(&W.s);
    sim_next_scan();
    assert(W.el - t0 <= 30000 && W.last_n == 20);
    t0 = W.el;
    sim_next_scan();
    assert(W.el - t0 > 170000 && W.el - t0 < 190000);

    // Region change in the middle of a pass.
    while (!W.s.in_pass) sim_loop();
    sim_loop();
    lte_sched_region(&W.s, 1, NA, 3, W.t);
    W.region = 1;
    W.frames = 0;
    memset(W.sent, 0, sizeof(W.sent));
    assert(W.s.n == 0 && !W.s.in_pass && W.s.sent == 0);
    lte_sched_step_t step = lte_sched_next(&W.s, W.t, 0);
    assert(step.kind == LTE_SCHED_RANGE && step.lo == 1930000);
    lte_sched_done(&W.s, step, 450, 0, W.t + 450);
    t0 = W.el;
    sim_next_scan();
    assert(W.s.swept && W.el - t0 > 170000);
}

// Nothing on air: one first sweep an hour at half of the time, SCAN,0 every 180 s in between.
static void test_nothing_found(void)
{
    reset_world();
    sim_boot(NULL, 1000);
    int sweeps = 1;
    uint32_t began = W.s.sweep_ms;
    while (W.el < 5 * HOUR) {
        sim_loop();
        if (W.s.sweep_ms != began) {
            assert(W.s.sweep_ms - began >= HOUR);
            began = W.s.sweep_ms;
            sweeps++;
        }
        if (lte_sched_first_sweep(&W.s)) W.scan_el = 0;
        else if (W.scan_el) assert(W.el - W.scan_el <= 185000);
    }
    printf("no cells: %d first sweeps and %d SCANs in 5 h, LTE %.1f %%\n", sweeps, W.scans,
           100.0 * (double)W.lte_ms / (double)W.el);
    assert(sweeps >= 3 && sweeps <= 5 && W.last_n == 0 && W.s.n == 0);
    assert(W.min_iv >= 175000);
    assert(100 * W.lte_ms <= 25 * W.el);
    assert(W.min_gap >= SPEC_MS && W.max_gap <= 4000);
}

// A stored list from somewhere else, and nothing to find: the list stays in flash.
static void test_stored_list_survives(void)
{
    reset_world();
    lte_sched_list_t l = list_of(HOME);
    sim_boot(&l, 1000);
    sim_run(3 * HOUR);
    assert(W.s.n == 0 && W.writes == 0 && W.flash.n == 8);
    sim_add(2112000, 9, 0);
    sim_run(HOUR);
    assert(W.writes == 1 && W.flash.n == 1 && W.flash.khz[0] == 2112000);
}

// The crystal: in the first pass, then every 15 minutes; a failure is tried again in the next pass.
static void test_crystal(void)
{
    reset_world();
    sim_add_country(HOME, 100);
    lte_sched_list_t l = list_of(HOME);
    sim_boot(&l, 0u - 20u * MIN);
    sim_next_scan();
    assert(W.measures == 1);
    sim_run(HOUR);
    assert(W.measures >= 4 && W.measures <= 5);

    lte_sched_t s;
    lte_sched_boot(&s, 0, EU, 3, NULL, 0);
    assert(lte_sched_xtal_due(&s, 0));                   // and stays so until one succeeds
    lte_sched_xtal_done(&s, 0u - MIN);
    assert(!lte_sched_xtal_due(&s, 14 * MIN - 1) && lte_sched_xtal_due(&s, 14 * MIN));
    lte_sched_region(&s, 1, NA, 3, 0);
    assert(!lte_sched_xtal_due(&s, 0));                  // the same crystal
}

// Twenty passes without a cell end a carrier, no fewer; a cell in between starts the count again.
static void test_drop(void)
{
    reset_world();
    lte_sched_list_t l = { .region = 0, .n = 2, .khz = { 1845000, 2140000 } };
    int a = sim_add(2140000, 7, 0);
    sim_boot(&l, 1000);
    for (int k = 0; k < LTE_SCHED_DROP_PASSES - 1; k++) sim_next_pass();
    assert(sim_known(1845000));
    sim_next_pass();
    assert(!sim_known(1845000) && sim_known(2140000));
    W.air[a].on = false;
    for (int k = 0; k < 19; k++) sim_next_pass();
    W.air[a].on = true;
    sim_next_pass();
    W.air[a].on = false;
    for (int k = 0; k < 19; k++) sim_next_pass();
    assert(sim_known(2140000));
    sim_next_pass();
    assert(!sim_known(2140000));
}

static void test_piece_size(void)
{
    static const struct { uint32_t cost; int points; } k[] = { {20, 5}, {150, 3}, {300, 1}, {900, 1} };
    for (unsigned i = 0; i < sizeof(k) / sizeof(k[0]); i++) {
        reset_world();
        W.point_cost = k[i].cost;
        sim_boot(NULL, 1000);
        sim_run(5 * MIN);
        lte_sched_step_t step;
        do {
            step = lte_sched_next(&W.s, W.t, 0);
            W.t += 100;
        } while (step.kind != LTE_SCHED_RANGE);
        assert((step.hi - step.lo) / 100 + 1 == k[i].points);
    }
    reset_world();               // slow points: the spectrum still comes on time
    W.point_cost = 440;
    sim_boot(NULL, 1000);
    sim_run(1 * HOUR);
    assert(W.min_gap >= SPEC_MS && W.max_gap <= 4000);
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
    lte_sched_cell(&s, 2140000, 1, 0);
    assert(!lte_sched_save(&s, t, &out));              // unchanged
    lte_sched_cell(&s, 1845000, 2, 0);
    assert(lte_sched_save(&s, t, &out) && out.n == 2);
    lte_sched_cell(&s, 2650000, 3, 0);
    assert(!lte_sched_save(&s, t + 10 * MIN - 1, &out));
    assert(lte_sched_save(&s, t + 10 * MIN, &out) && out.n == 3);
    lte_sched_region(&s, 1, NA, 3, t + 11 * MIN);
    assert(!lte_sched_save(&s, t + 20 * MIN, &out));   // nothing heard here yet
    lte_sched_cell(&s, 1930000, 4, 0);
    assert(lte_sched_save(&s, t + 20 * MIN, &out) && out.n == 1 && out.region == 1);
}

// One full circle over the raster is 16 sixteenths, the known carriers included.
static void test_progress(void)
{
    reset_world();
    sim_add_country(HOME, 100);
    sim_boot(NULL, 1000);
    while (!W.s.swept) sim_loop();
    assert(W.s.progress == 16);
    sim_run(1 * HOUR);
    uint16_t was = W.s.progress;
    for (int i = 0; i < NPOINTS; i++) W.visit[i] = 0;
    while ((uint16_t)(W.s.progress - was) < 17) sim_loop();   // 17: the first one may be nearly done
    for (int i = 0; i < NPOINTS; i++) assert(W.visit[i]);
    lte_sched_region(&W.s, 1, NA, 3, W.t);
    assert(W.s.progress == (uint16_t)(was + 17));              // since boot, not since the region change
}

// A cell that is gone does not hide its PCI on a neighbour point, though its carrier still has others.
static void test_gone_cell_copy(void)
{
    lte_sched_t s;
    lte_sched_list_t l = { .region = 0, .n = 1, .khz = { 2140000 } };   // no first sweep
    lte_sched_boot(&s, 0, EU, 3, &l, 0);
    lte_sched_cell(&s, 2140000, 50, 100);
    lte_sched_cell(&s, 2140000, 51, 100);
    uint32_t t = 0;
    for (int p = 0; p < LTE_SCHED_DROP_PASSES; p++) {
        lte_sched_scan_now(&s);
        t += LTE_SCHED_PASS_MS;
        lte_sched_step_t step;
        do {
            step = lte_sched_next(&s, t, 0);
            if (step.kind == LTE_SCHED_CARRIER) lte_sched_cell(&s, step.lo, 51, 100);
            lte_sched_done(&s, step, 100, 1, t);
        } while (step.kind != LTE_SCHED_PASS_END);
    }
    assert(lte_sched_cell(&s, 2140200, 50, 5000));
}

static void test_command_flood(void)
{
    reset_world();
    sim_add_country(HOME, 100);
    sim_boot(NULL, 1000);
    sim_run(1 * HOUR);
    uint64_t listen = W.listen_ms, t0 = W.el, next = W.el;
    int scans = W.scans;
    while (W.el - t0 < HOUR) {
        if (W.el >= next) {
            lte_sched_scan_now(&W.s);
            next = W.el + 5000;
        }
        sim_loop();
    }
    double pct = 100.0 * (double)(W.listen_ms - listen) / (double)(W.el - t0);
    printf("SCAN_LTE every 5 s for 1 h: %d passes, listening %.1f %%\n", W.scans - scans, pct);
    // 50, not more: only the web page sends the command, and sensing is paused while it is open.
    assert(W.scans - scans <= 61 && pct >= 50.0);
}

// 24 carriers with 5 cells each: a pass takes long, so they come further apart.
static void test_dense(void)
{
    reset_world();
    lte_sched_list_t l = { .region = 0, .n = LTE_SCHED_CARRIERS };
    for (int c = 0; c < LTE_SCHED_CARRIERS; c++) {
        l.khz[c] = (c < 8 ? 1841000 : c < 16 ? 2111000 : 2621000) + (c % 8) * 5000;
        for (int i = 0; i < 5; i++) sim_add(l.khz[c], 100 + c * 6 + i, 300);
    }
    sim_boot(&l, 1000);
    sim_run(1 * HOUR);
    uint64_t lte = W.lte_ms, listen = W.listen_ms, t0 = W.el;
    W.max_gap = 0;
    sim_run(4 * HOUR);
    double all = (double)(W.el - t0), lte_pct = 100.0 * (double)(W.lte_ms - lte) / all;
    double listen_pct = 100.0 * (double)(W.listen_ms - listen) / all;
    printf("24 carriers x 5 cells: LTE %.1f %%, listening %.1f %%, spectrum gap %u ms\n", lte_pct, listen_pct,
           (unsigned)W.max_gap);
    assert(lte_pct <= 50.0 && listen_pct >= 45.0 && W.last_n == 120);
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
    test_stored_list_survives();
    test_crystal();
    test_drop();
    test_piece_size();
    test_list_full();
    test_stored_list();
    test_progress();
    test_gone_cell_copy();
    test_command_flood();
    test_dense();
    printf("OK\n");
    return 0;
}
