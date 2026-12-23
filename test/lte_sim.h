// The S3 on a simulated clock and band plan. sim_loop() is sdr_task's loop: the spectrum when due, one
// LTE step, then 100 ms of listening, which the first sweep does without. The costs are assumptions,
// not measurements: 0.15 s per raster point (vendor README), 0.8 s per cell found, 0.35 s per spectrum
// report (the estimate in sdr_spec.c, rounded up).
#pragma once

#include <assert.h>
#include <string.h>
#include "../sentinel_s3/main/lte_sched.h"

#define SPEC_MS     3000u
#define SPEC_COST   350u
#define DWELL_MS    101u
#define CELL_COST   800u
#define MIN         60000u
#define HOUR        (60u * MIN)
#define MAX_CELLS   128
#define NPOINTS     1703

static const int32_t EU[3][2]   = { {1840000, 1880000}, {2110000, 2170000}, {2620000, 2690000} };
static const int32_t NA[3][2]   = { {1930000, 1990000}, {2110000, 2155000}, {2620000, 2690000} };

typedef struct {
    int32_t khz;
    int     pci, cfo;
    bool    on;
    int     pct;                 // heard per visit; 0: every time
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
    uint64_t last_spec, max_gap, min_gap;
    uint64_t lte_ms, bg_ms, spec_ms, listen_ms;
    bool     have_best;          // the pass found a cell to measure the crystal on
    int      measures;
    lte_sched_list_t flash;      // as last stored
    int      writes;
    // SCAN frames
    int      scans, frames;
    uint32_t last_n;
    uint64_t scan_el, min_iv, max_iv;
    uint64_t heard[MAX_CELLS];   // when the last CELL frame of this air cell went out
    int      sent[MAX_CELLS];    // CELL frames since the last SCAN
    int      in_scan[MAX_CELLS]; // CELL frames of the last finished SCAN
    uint64_t visit[NPOINTS];
    uint64_t max_unseen;
    // Hooks, all optional.
    bool   (*hears)(const air_t *a);
    void   (*on_cell)(int i);    // a CELL frame for air[i]
    void   (*on_scan)(uint32_t n);
    int    (*more)(int32_t khz); // cells that are not in air[]: reported by the hook, their count
} sim_t;

static sim_t W;

static inline int sim_point_of(int32_t khz)
{
    int at = 0;
    for (int r = 0; r < 3; r++) {
        if (khz >= EU[r][0] && khz <= EU[r][1]) return at + (khz - EU[r][0]) / 100;
        at += (EU[r][1] - EU[r][0]) / 100 + 1;
    }
    return -1;
}

static inline int sim_add(int32_t khz, int pci, int cfo)
{
    assert(W.nair < MAX_CELLS);
    W.air[W.nair] = (air_t){ khz, pci, cfo, true, 0 };
    return W.nair++;
}

// Eight carriers with 1 to 4 cells, spread over the three bands.
static inline void sim_add_country(const int32_t khz[8], int pci)
{
    for (int c = 0; c < 8; c++) {
        for (int i = 0; i <= c % 4; i++) sim_add(khz[c], pci + 10 * c + i, 300 + i);
    }
}

static const int32_t HOME[8]  = { 1845000, 1862500, 2120000, 2140000, 2165000, 2630000, 2655000, 2680000 };
static const int32_t AWAY[8]  = { 1855000, 1875000, 2112000, 2152000, 2157500, 2625000, 2645000, 2670000 };

// Keeps the air, the point cost and the hooks.
static inline void sim_boot(const lte_sched_list_t *stored, uint32_t t0)
{
    sim_t keep = W;
    memset(&W, 0, sizeof(W));
    memcpy(W.air, keep.air, sizeof(W.air));
    W.nair = keep.nair;
    W.point_cost = keep.point_cost ? keep.point_cost : 150u;
    W.hears = keep.hears;
    W.on_cell = keep.on_cell;
    W.on_scan = keep.on_scan;
    W.more = keep.more;
    W.t = t0;
    W.ranges = EU;
    W.min_iv = W.min_gap = UINT64_MAX;
    if (stored) W.flash = *stored;
    lte_sched_boot(&W.s, 0, EU, 3, stored, t0);
}

static inline void sim_tick(uint32_t ms)
{
    W.t += ms;
    W.el += ms;
}

static inline void sim_spec(void)
{
    sim_tick(SPEC_COST);
    W.spec_ms += SPEC_COST;
    if (W.el - W.last_spec > W.max_gap) W.max_gap = W.el - W.last_spec;
    if (W.last_spec && W.el - W.last_spec < W.min_gap) W.min_gap = W.el - W.last_spec;
    W.last_spec = W.el;
}

// One scan_run over the points lo..hi.
static inline int sim_scan(lte_sched_step_t step)
{
    uint64_t t0 = W.el;
    int found = 0;
    for (int32_t khz = step.lo; khz <= step.hi; khz += 100) {
        sim_tick(W.point_cost);
        int p = sim_point_of(khz);
        if (W.region == 0) {
            assert(p >= 0);
            if (W.el - W.visit[p] > W.max_unseen) W.max_unseen = W.el - W.visit[p];
            W.visit[p] = W.el;
        }
        for (int i = 0; i < W.nair; i++) {
            if (!W.air[i].on || W.air[i].khz != khz || (W.hears && !W.hears(&W.air[i]))) continue;
            sim_tick(CELL_COST);
            found++;
            if (!lte_sched_cell(&W.s, khz, W.air[i].pci, W.air[i].cfo)) continue;
            W.frames++;
            W.sent[i]++;
            W.heard[i] = W.el;
            if (W.on_cell) W.on_cell(i);
        }
        int more = W.more ? W.more(khz) : 0;
        sim_tick((uint32_t)more * CELL_COST);
        found += more;
    }
    W.lte_ms += W.el - t0;
    if (step.kind == LTE_SCHED_RANGE) W.bg_ms += W.el - t0;
    else if (found) W.have_best = true;
    return found;
}

// One pass of sdr_task's loop.
static inline lte_sched_kind_t sim_loop(void)
{
    if (W.el - W.last_spec >= SPEC_MS) sim_spec();
    lte_sched_step_t step = lte_sched_next(&W.s, W.t, (uint32_t)(W.el - W.last_spec));
    if (step.kind != LTE_SCHED_IDLE) {
        uint64_t t0 = W.el;
        int n = 0;
        if (step.kind == LTE_SCHED_PASS_END) {
            if (W.have_best && lte_sched_xtal_due(&W.s, W.t)) {
                sim_tick(W.point_cost + 4 * CELL_COST);   // its cell four times over
                W.lte_ms += W.el - t0;
                W.measures++;
                lte_sched_xtal_done(&W.s, W.t);
            }
            W.have_best = false;
        } else {
            n = sim_scan(step);
        }
        int32_t scan = lte_sched_done(&W.s, step, (uint32_t)(W.el - t0), n, W.t);
        if (scan >= 0) {
            assert(step.kind == LTE_SCHED_PASS_END && scan == W.frames);
            if (W.scans && W.el - W.scan_el < W.min_iv) W.min_iv = W.el - W.scan_el;
            if (W.scans && W.el - W.scan_el > W.max_iv) W.max_iv = W.el - W.scan_el;
            W.scan_el = W.el;
            W.scans++;
            W.last_n = (uint32_t)scan;
            W.frames = 0;
            memcpy(W.in_scan, W.sent, sizeof(W.in_scan));
            memset(W.sent, 0, sizeof(W.sent));
            if (W.on_scan) W.on_scan((uint32_t)scan);
        }
        lte_sched_list_t list;
        if (lte_sched_save(&W.s, W.t, &list)) {
            W.flash = list;
            W.writes++;
        }
    }
    if (step.kind != LTE_SCHED_IDLE && lte_sched_first_sweep(&W.s)) {
        sim_tick(1);
    } else {
        sim_tick(DWELL_MS);
        W.listen_ms += DWELL_MS;
    }
    return step.kind;
}

static inline void sim_run(uint64_t ms)
{
    for (uint64_t end = W.el + ms; W.el < end; ) sim_loop();
}

static inline void sim_next_scan(void)
{
    for (int n = W.scans; W.scans == n; ) sim_loop();
}

static inline void sim_next_pass(void)
{
    while (sim_loop() != LTE_SCHED_PASS_END) {}
}

static inline bool sim_known(int32_t khz)
{
    for (int i = 0; i < W.s.n; i++) if (W.s.carrier[i].khz == khz) return true;
    return false;
}
