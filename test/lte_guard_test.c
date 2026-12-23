// Simulations of the LTE guard: one scan per 180 s, fixed seed.
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "lte_guard.h"

#define SCAN_MS 180000u
#define SAFE_MS 180000u
#define PLMN    22601u
#define ANY_FLAG (LTE_ANOM_STRONG_UNKNOWN | LTE_ANOM_TAC_MISMATCH | LTE_ANOM_FOLLOWING_CELL)

static uint32_t s_rng = 0x5EED1234u;
static uint32_t rnd(void) { s_rng ^= s_rng << 13; s_rng ^= s_rng >> 17; s_rng ^= s_rng << 5; return s_rng; }
static bool chance(int pct) { return (int)(rnd() % 100u) < pct; }
static int noise_x10(void) { return (int)(rnd() % 41u) - 20; }   // uniform +/-2 dB

// Cell `id` has its own PCI and cell_id.
static sentinel_cell_t mk_cell(int id, uint16_t tac, int sig_x10)
{
    sentinel_cell_t c = {0};
    c.mhz_x10 = 18400 + (id % 3);
    c.band = 3;
    c.pci = (uint16_t)(id % 504);
    c.plmn = PLMN;
    c.tac = tac;
    c.cell_id = 1000u + (uint32_t)id;
    c.sig_db_x10 = (int16_t)sig_x10;
    c.snr_db_x10 = 100;
    c.width_mhz = 10;
    return c;
}

static void see(lte_state_t *s, int id, uint16_t tac, int sig_x10, uint32_t t)
{
    sentinel_cell_t c = mk_cell(id, tac, sig_x10);
    lte_ingest_cell(s, &c, t);
}

static const lte_cell_rec_t *find(const lte_state_t *s, int id)
{
    for (int i = 0; i < s->ncells; i++) {
        if (s->cells[i].pci == id % 504 && s->cells[i].mhz_x10 == 18400 + (id % 3)) return &s->cells[i];
    }
    return NULL;
}

// The same cell without its system information.
static void see_blind(lte_state_t *s, int id, int sig_x10, uint32_t t)
{
    sentinel_cell_t c = mk_cell(id, 0, sig_x10);
    c.plmn = 0;
    c.cell_id = 0;
    lte_ingest_cell(s, &c, t);
}

static uint8_t flags_of(const lte_state_t *s, int id)
{
    const lte_cell_rec_t *r = find(s, id);
    return r ? r->anom_flags : 0;
}

static uint32_t scan_t(int k) { return (uint32_t)k * SCAN_MS + 1000u; }

// Cells ids first..first+n-1, all detected, 3 dB apart from -55 dB.
static uint8_t scan_place(lte_state_t *s, int k, int first, int n, uint16_t tac)
{
    for (int i = 0; i < n; i++) see(s, first + i, tac, -550 - 30 * i + noise_x10(), scan_t(k));
    return lte_on_scan_end(s, 0, scan_t(k) + 1000u);
}

// Six cells around one spot, the two weakest in the next tracking area.
static void sim_standing(const char *name, int lost_scan_pct)
{
    static const int sig[6] = { -500, -560, -620, -680, -740, -800 };
    int moves = 0, anoms = 0;
    for (int run = 0; run < 200; run++) {
        lte_state_t s;
        lte_init(&s);
        lte_begin_safe(&s, 0, SAFE_MS);
        for (int k = 0; k < 480; k++) {
            for (int i = 0; i < 6; i++) {
                if (chance(80)) see(&s, i + 1, i < 4 ? 100 : 101, sig[i] + noise_x10(), scan_t(k));
            }
            if (chance(lost_scan_pct)) continue;   // the SCAN frame never arrived
            if (lte_on_scan_end(&s, 0, scan_t(k) + 1000u)) anoms++;
            if (lte_take_macro_move(&s)) moves++;
        }
    }
    printf("%-34s 200 x 24 h: %d false moves, %d anomalies\n", name, moves, anoms);
    assert(moves <= 10);
    assert(anoms == 0);
}

static void sim_two_cells(int gap_x10)
{
    int moves = 0, anoms = 0;
    for (int run = 0; run < 200; run++) {
        lte_state_t s;
        lte_init(&s);
        lte_begin_safe(&s, 0, SAFE_MS);
        for (int k = 0; k < 20; k++) {
            see(&s, 1, 100, -600 + noise_x10(), scan_t(k));
            see(&s, 2, 101, -600 - gap_x10 + noise_x10(), scan_t(k));
            if (lte_on_scan_end(&s, 0, scan_t(k) + 1000u)) anoms++;
            if (lte_take_macro_move(&s)) moves++;
        }
    }
    printf("two cells, gap %d.%d dB                200 x 1 h: %d false moves, %d anomalies\n",
           gap_x10 / 10, gap_x10 % 10, moves, anoms);
    assert(moves == 0);
    assert(anoms == 0);
}

static void sim_all_replaced(void)
{
    lte_state_t s;
    lte_init(&s);
    lte_begin_safe(&s, 0, SAFE_MS);
    int k = 0, anoms = 0;
    for (; k < 10; k++) {
        if (scan_place(&s, k, 1, 6, 100)) anoms++;
        assert(!lte_take_macro_move(&s));
    }
    int delay = 0;
    for (; delay == 0 && k < 20; k++) {
        if (scan_place(&s, k, 101, 6, 200)) anoms++;
        if (lte_take_macro_move(&s)) delay = k - 9;
    }
    for (int j = 0; j < 10; j++, k++) {
        if (scan_place(&s, k, 101, 6, 200)) anoms++;
        assert(!lte_take_macro_move(&s));   // one move, not two
    }
    printf("all cells replaced:                 move after %d scan(s), %d anomalies\n", delay, anoms);
    assert(delay == 1);
    assert(anoms == 0);
}

// A window of six cells slides by one every `every` scans; one cell comes along.
static void sim_corridor(int every, int scans, int within)
{
    lte_state_t s;
    lte_init(&s);
    lte_begin_safe(&s, 0, SAFE_MS);
    int moves = 0, delay = 0, others = 0;
    for (int k = 0; k < scans; k++) {
        for (int i = 0; i < 6; i++) see(&s, 1 + k / every + i, 100, -600 + noise_x10(), scan_t(k));
        if (k >= 2) see(&s, 450, 100, -650 + noise_x10(), scan_t(k));   // not in the learning window
        lte_on_scan_end(&s, 0, scan_t(k) + 1000u);
        if (lte_take_macro_move(&s)) moves++;
        if (!delay && (flags_of(&s, 450) & LTE_ANOM_FOLLOWING_CELL)) delay = k - 2 + 1;
        for (int i = 0; i < s.ncells; i++) {
            if (s.cells[i].pci != 450 && s.cells[i].anom_flags) others++;
        }
        assert(!(flags_of(&s, 450) & (LTE_ANOM_STRONG_UNKNOWN | LTE_ANOM_TAC_MISMATCH)));
    }
    printf("corridor, slide every %d, %3d scans:  %d moves, follower flagged after %d scans, %d other flags\n",
           every, scans, moves, delay, others);
    assert(delay > 0 && delay <= within);
    assert(others == 0);
    assert(s.ntold == 0);   // an alarm for FOLLOWING alone mutes nothing
    lte_cell_rec_t out[LTE_MAX_CELLS];
    int n = lte_get_cells(&s, out, LTE_MAX_CELLS);
    for (int i = 0; i < n; i++) assert(!out[i].removed);   // removed cells are not listed
}

// Learns six cells, then stands for a while.
static int settle(lte_state_t *s)
{
    lte_init(s);
    lte_begin_safe(s, 0, SAFE_MS);
    for (int k = 0; k < 10; k++) assert(scan_place(s, k, 1, 6, 100) == 0);
    return 10;
}

static void sim_strong_newcomer(void)
{
    const uint8_t both = LTE_ANOM_STRONG_UNKNOWN | LTE_ANOM_TAC_MISMATCH;
    lte_state_t s;

    // Heard once: nothing. Driving past a mast does that all day.
    int k = settle(&s);
    see(&s, 50, 999, -300, scan_t(k));
    assert(scan_place(&s, k, 1, 6, 100) == 0);
    assert(scan_place(&s, k + 1, 1, 6, 100) == 0 && !lte_has_anomaly(&s));

    // It disappears after two scans.
    k = settle(&s);
    see(&s, 50, 999, -300, scan_t(k));
    assert(scan_place(&s, k, 1, 6, 100) == 0);
    k++;
    see(&s, 50, 999, -300, scan_t(k));
    assert(scan_place(&s, k, 1, 6, 100) == both);
    assert(lte_has_anomaly(&s) && s.top_anom.pci == 50);
    assert(!lte_take_macro_move(&s));
    int gone = 0;
    for (int j = 1; !gone && j < 20; j++) {
        assert(scan_place(&s, k + j, 1, 6, 100) == 0);
        if (!lte_has_anomaly(&s)) gone = j;
    }
    printf("strong newcomer leaves:             flagged at the second scan, clear %d scans later\n", gone);
    assert(gone > 0 && (uint32_t)gone * SCAN_MS <= 10u * 60000u + SCAN_MS);
    assert(!find(&s, 50));

    // It stays.
    k = settle(&s);
    gone = 0;
    for (int j = 0; !gone && j < 40; j++) {
        see(&s, 50, 999, -300, scan_t(k + j));
        assert(scan_place(&s, k + j, 1, 6, 100) == (j == 1 ? both : 0));
        assert(!lte_take_macro_move(&s));
        if (j > 1 && !lte_has_anomaly(&s)) gone = j - 1;
    }
    printf("strong newcomer stays:              clear %d scans after the alarm\n", gone);
    assert((uint32_t)gone * SCAN_MS == 60u * 60000u);
    assert(find(&s, 50) && flags_of(&s, 50) == 0);
}

static void sim_weak_other_tac(void)
{
    lte_state_t s;
    int k = settle(&s), anoms = 0;
    for (int j = 0; j < 40; j++) {
        see(&s, 60, 999, -800 + noise_x10(), scan_t(k + j));
        if (scan_place(&s, k + j, 1, 6, 100)) anoms++;
        assert(!lte_take_macro_move(&s));
    }
    printf("weaker tower, other TAC:            %d anomalies\n", anoms);
    assert(anoms == 0 && !lte_has_anomaly(&s));
}

static void sim_undecoded(void)
{
    lte_state_t s;
    int k = settle(&s), anoms = 0;
    for (int j = 0; j < 20; j++) {
        sentinel_cell_t c = mk_cell(1, 100, -550);
        if (j & 1) { c.cell_id = 0; c.tac = 0; c.plmn = 0; }
        lte_ingest_cell(&s, &c, scan_t(k + j));
        if (lte_on_scan_end(&s, 0, scan_t(k + j) + 1000u)) anoms++;
        lte_take_macro_move(&s);
    }
    int records = 0;
    for (int i = 0; i < s.ncells; i++) records += s.cells[i].pci == 1;
    const lte_cell_rec_t *r = find(&s, 1);
    printf("decoded / not decoded:              %d record, %d anomalies\n", records, anoms);
    assert(records == 1 && anoms == 0 && r->cell_id == 1001 && r->tac == 100 && r->plmn == PLMN);
}

static void sim_boot_elsewhere(void)
{
    lte_state_t s;
    settle(&s);
    lte_baseline_rec_t saved[LTE_MAX_CELLS];
    int n = lte_export_baseline(&s, saved, LTE_MAX_CELLS);
    assert(n == 6);

    lte_init(&s);
    lte_import_baseline(&s, saved, n, 0);
    int anoms = 0, moves = 0;
    for (int k = 0; k < 20; k++) {
        for (int i = 0; i < 6; i++) see(&s, 201 + i, 900, -350 - 30 * i + noise_x10(), scan_t(k));
        if (lte_on_scan_end(&s, 0, scan_t(k) + 1000u)) anoms++;
        if (lte_take_macro_move(&s)) moves++;
    }
    printf("boot in another city:               %d move, %d anomalies\n", moves, anoms);
    assert(moves == 1 && anoms == 0);
}

// Assumption, not a measurement: how often a tower is heard follows from its signal, 2 dB per unit
// of log-odds above a floor, and one that is always heard is 20 dB above it.
#define FLOOR_X10 (-800)
typedef struct { int n; int pct[8]; } place_t;
static const place_t PLACE_A = { 6, { 100, 30, 30, 30, 30, 30 } };
static const place_t PLACE_B = { 4, { 20, 20, 20, 20 } };
static const place_t PLACE_C = { 8, { 95, 95, 50, 50, 50, 50, 50, 50 } };
static const place_t PLACE_6 = { 6, { 80, 80, 80, 80, 80, 80 } };

// The towers' mean signals, each +/-1 dB off the rule.
static void signals(const place_t *p, int sig[8])
{
    for (int i = 0; i < p->n; i++) {
        double r = p->pct[i] / 100.0;
        int above = p->pct[i] == 100 ? 200 : (int)lround(20.0 * log(r / (1.0 - r)));
        sig[i] = FLOOR_X10 + above + (int)(rnd() % 21u) - 10;
    }
}

// One scan of a place whose towers are ids first.., alternating between two tracking areas.
static uint8_t scan_at(lte_state_t *s, int k, const place_t *p, const int sig[8], int first)
{
    for (int i = 0; i < p->n; i++) {
        if (chance(p->pct[i])) see(s, first + i, i % 2 ? 101 : 100, sig[i] + noise_x10(), scan_t(k));
    }
    return lte_on_scan_end(s, 0, scan_t(k) + 1000u);
}

static void stand(const place_t *p, int *moves, int *anoms)
{
    for (int run = 0; run < 200; run++) {
        lte_state_t s;
        lte_init(&s);
        lte_begin_safe(&s, 0, SAFE_MS);
        int sig[8];
        signals(p, sig);
        for (int k = 0; k < 480; k++) {
            if (scan_at(&s, k, p, sig, 1)) (*anoms)++;
            if (lte_take_macro_move(&s)) (*moves)++;
        }
    }
}

static void sim_weak_places(const char *name, const place_t *p)
{
    int moves = 0, anoms = 0;
    stand(p, &moves, &anoms);
    printf("%-34s 200 x 24 h: %d false moves, %d anomalies\n", name, moves, anoms);
    assert(moves <= 10);
    assert(anoms <= 2);
}

// Two hours at one place, then every tower replaced. delays[n] counts moves declared at scan n; [0] never.
static void sim_replaced(const place_t *p, int delays[11])
{
    for (int run = 0; run < 1000; run++) {
        lte_state_t s;
        lte_init(&s);
        lte_begin_safe(&s, 0, SAFE_MS);
        int k = 0, here[8], there[8];
        signals(p, here);
        signals(p, there);
        for (; k < 40; k++) { scan_at(&s, k, p, here, 1); lte_take_macro_move(&s); }
        int d = 0;
        for (int n = 1; n <= 10 && !d; n++, k++) {
            scan_at(&s, k, p, there, 101);
            if (lte_take_macro_move(&s)) d = n;
        }
        delays[d]++;
    }
}

static void sim_moves(const char *name, const place_t *p, int within, int min_of_1000)
{
    int d[11] = {0}, got = 0;
    sim_replaced(p, d);
    for (int n = 1; n <= within; n++) got += d[n];
    printf("%-34s 1000 moves:", name);
    for (int n = 1; n <= 10; n++) printf(" %d", d[n]);
    printf(" by scan 1..10, %d never; %d within %d\n", d[0], got, within);
    assert(got >= min_of_1000);
}

// ---- towns, corridors and many towers ----
// Towers differ in how often they are heard, sit in several tracking areas, and SIB1 is decoded in
// half of the scans. Signals follow from the detection rate, as above.

// A sighting of tower `id`: identity only when SIB1 was decoded.
static void hear(lte_state_t *s, int id, uint16_t tac, int sig_x10, uint32_t t)
{
    sentinel_cell_t c = mk_cell(id, tac, sig_x10 + noise_x10());
    if (!chance(50)) { c.plmn = 0; c.tac = 0; c.cell_id = 0; }
    lte_ingest_cell(s, &c, t);
}

static int sig_for(int pct)
{
    double r = pct / 100.0;
    int above = pct >= 100 ? 200 : (int)lround(20.0 * log(r / (1.0 - r)));
    return FLOOR_X10 + above;
}

static int pct_of(int id)
{
    static const int pct[5] = { 30, 50, 70, 80, 95 };
    return pct[(((uint32_t)id * 2654435761u) >> 16) % 5u];
}

static void tower(lte_state_t *s, int id, uint16_t tac, uint32_t t)
{
    if (chance(pct_of(id))) hear(s, id, tac, sig_for(pct_of(id)) + (id * 7 % 21) - 10, t);
}

#define FOLLOWER 450

static bool follower_flagged(const lte_state_t *s)
{
    for (int i = 0; i < s->ncells; i++) {
        if (s->cells[i].pci == FOLLOWER && (s->cells[i].anom_flags & LTE_ANOM_FOLLOWING_CELL)) return true;
    }
    return false;
}

// `view` towers in sight, one replaced every `slide` scans; 16 baseline cells means leaving home.
static int corridor_runs(int view, int baseline, int slide, bool alternate)
{
    int flagged = 0;
    for (int run = 0; run < 50; run++) {
        lte_state_t s;
        lte_init(&s);
        int k = 0;
        if (baseline) {
            lte_begin_safe(&s, 0, SAFE_MS);
            for (; k < 10; k++) {
                for (int i = 0; i < baseline; i++) tower(&s, 1 + i, (uint16_t)(100 + i / 8), scan_t(k));
                if (k >= 2) hear(&s, FOLLOWER, 100, -650, scan_t(k));
                lte_on_scan_end(&s, 0, scan_t(k) + 1000u);
            }
        }
        bool got = false;
        for (int n = 0; n < 160; n++, k++) {
            for (int i = 0; i < view; i++) {
                int id = 30 + run * 3 + n / slide + i;
                tower(&s, id, (uint16_t)(200 + id / 8), scan_t(k));
            }
            if (!alternate || (n & 1)) hear(&s, FOLLOWER, 100, -650, scan_t(k));
            lte_on_scan_end(&s, 0, scan_t(k) + 1000u);
            lte_take_macro_move(&s);
            got = got || follower_flagged(&s);
        }
        flagged += got;
    }
    return flagged;
}

static void sim_corridors(void)
{
    for (int alternate = 0; alternate <= 1; alternate++) {
        for (int view = 12; view <= 20; view += 8) {
            for (int baseline = 0; baseline <= 16; baseline += 16) {
                for (int slide = 1; slide <= 2; slide++) {
                    int got = corridor_runs(view, baseline, slide, alternate);
                    printf("corridor %2d towers, %2d baseline, slide %d%s: follower flagged %d/50\n",
                           view, baseline, slide, alternate ? ", every other scan" : "", got);
                    assert(got >= (alternate ? 45 : 48));
                }
            }
        }
    }
}

// Home (6 cells), then four places of `towers` towers each, 5 scans at every one.
static void sim_four_places(int towers)
{
    int flagged = 0;
    for (int run = 0; run < 100; run++) {
        lte_state_t s;
        lte_init(&s);
        lte_begin_safe(&s, 0, SAFE_MS);
        int k = 0;
        for (; k < 20; k++) {
            for (int i = 0; i < 6; i++) if (chance(80)) hear(&s, 1 + i, (uint16_t)(100 + i / 4), sig_for(80) - 25 + 10 * i, scan_t(k));
            if (k >= 5) hear(&s, FOLLOWER, 100, -770, scan_t(k));
            lte_on_scan_end(&s, 0, scan_t(k) + 1000u);
            lte_take_macro_move(&s);
        }
        for (int n = 0; n < 20; n++, k++) {
            int place = n / 5;
            for (int i = 0; i < towers; i++) {
                if (chance(80)) hear(&s, 30 + place * 20 + i, (uint16_t)(200 + place * 4 + i / 4),
                                     sig_for(80) - 30 + 60 * i / towers, scan_t(k));
            }
            hear(&s, FOLLOWER, 100, -770, scan_t(k));
            lte_on_scan_end(&s, 0, scan_t(k) + 1000u);
            lte_take_macro_move(&s);
        }
        flagged += follower_flagged(&s);
    }
    printf("four places of %2d towers, 5 scans each: follower flagged %d/100\n", towers, flagged);
    assert(flagged >= 95);
}

// A town: towers on a jittered grid, path loss with exponent 3.5, shadowing that changes every
// 500 m, tracking areas 6 km wide. A model, not a measurement.
static double unit(void) { return rnd() / 4294967296.0; }
static double gauss(void) { double v = -6; for (int i = 0; i < 12; i++) v += unit(); return v; }
static uint32_t mix(uint32_t a) { a ^= a >> 16; a *= 0x45d9f3bu; a ^= a >> 16; a *= 0x45d9f3bu; return a ^ (a >> 16); }

typedef struct {
    double spacing_km, tx_db;   // tx_db: signal 1 km from a tower
    int reach;                  // grid squares looked at each way
    double heard_per_scan;      // result
} town_t;

static void town_scan(lte_state_t *s, town_t *town, double x, double y, uint32_t seed, int k)
{
    int gx = (int)floor(x / town->spacing_km), gy = (int)floor(y / town->spacing_km);
    for (int i = -town->reach; i <= town->reach; i++) {
        for (int j = -town->reach; j <= town->reach; j++) {
            int a = gx + i, b = gy + j;
            uint32_t h = mix((uint32_t)a * 73856093u ^ (uint32_t)b * 19349663u ^ seed);
            double tx = (a + (h % 1000) / 1000.0) * town->spacing_km;
            double ty = (b + (h / 1000 % 1000) / 1000.0) * town->spacing_km;
            double dist = hypot(tx - x, ty - y);
            if (dist < 0.05) dist = 0.05;
            uint32_t cx = (uint32_t)(int)floor(x / 0.5), cy = (uint32_t)(int)floor(y / 0.5);
            double shadow = 0;
            for (uint32_t n = 0; n < 6; n++) {
                shadow += mix(h * 7919u + cx * 104729u + cy * 1299709u + seed + n * 31u) / 4294967296.0;
            }
            double db = town->tx_db - 35 * log10(dist) + (shadow - 3) / 0.707 * 7 + gauss();
            if (unit() >= 1 / (1 + exp(-(db + 80) / 2))) continue;
            town->heard_per_scan++;
            sentinel_cell_t c = {0};
            uint32_t carrier = (h >> 8) % 3;
            c.mhz_x10 = (uint16_t)(18400 + carrier * 100);
            c.band = 3;
            c.pci = (uint16_t)(((a + 2200) % 22) * 22 + (b + 2200) % 22);
            c.sig_db_x10 = (int16_t)(db * 10);
            c.width_mhz = 10;
            if (chance(50)) {
                c.plmn = PLMN + carrier;
                c.tac = (uint16_t)(100 + ((int)floor(tx / 6) & 15) * 16 + ((int)floor(ty / 6) & 15));
                c.cell_id = 1 + (h & 0xffffff);
            }
            lte_ingest_cell(s, &c, scan_t(k));
        }
    }
}

typedef struct { int flagged, flag_scans, following, strong_tac; double moves; } trips_t;

// Trips: 20 scans parked at home, then `hours` at `kmh` with a wandering heading.
static trips_t drive(town_t *town, bool follower, int hours, int trips, int kmh)
{
    trips_t t = {0};
    double scans = 0;
    for (int trip = 0; trip < trips; trip++) {
        uint32_t seed = rnd();
        lte_state_t s;
        lte_init(&s);
        lte_begin_safe(&s, 0, SAFE_MS);
        double x = 0, y = 0, heading = unit() * 6.283;
        int got = 0;
        bool following = false;
        for (int k = 0; k < 20 + 20 * hours; k++) {
            if (k >= 20) {
                heading += gauss() * 0.3;
                x += cos(heading) * (kmh * 0.05);   // a scan every 3 minutes
                y += sin(heading) * (kmh * 0.05);
            }
            town_scan(&s, town, x, y, seed, k);
            scans++;
            if (follower && k >= 5) hear(&s, 503, 100, -600, scan_t(k));
            uint8_t fresh = lte_on_scan_end(&s, 0, scan_t(k) + 1000u);
            bool moved = lte_take_macro_move(&s);
            if (k < 20) continue;
            t.moves += moved;
            t.strong_tac += (fresh & (LTE_ANOM_STRONG_UNKNOWN | LTE_ANOM_TAC_MISMATCH)) != 0;
            for (int i = 0; i < s.ncells; i++) {
                if (!(s.cells[i].anom_flags & LTE_ANOM_FOLLOWING_CELL)) continue;
                if (follower && s.cells[i].pci == 503) { if (!got) got = k - 19; }
                else following = true;
            }
        }
        if (got) { t.flagged++; t.flag_scans += got; }
        t.following += following;
    }
    town->heard_per_scan /= scans;
    return t;
}

static void sim_town(void)
{
    town_t town = { 2.5, -60, 6, 0 };
    trips_t with = drive(&town, true, 2, 300, 30);
    printf("town, %.1f heard/scan, follower: flagged in %d/300 after %d scans, %.1f moves/trip\n",
           town.heard_per_scan, with.flagged, with.flagged ? with.flag_scans / with.flagged : 0,
           with.moves / 300);
    town.heard_per_scan = 0;
    // The limit is a rate, 2 %. 4,800 trips to measure it: 1,200 scatter from 15 to 28 around 17.
    trips_t without = drive(&town, false, 2, 4800, 30);
    printf("town, no follower: FOLLOWING in %d/4800 trips, %.2f STRONG/TAC alarms per trip\n",
           without.following, without.strong_tac / 4800.0);
    assert(with.flagged >= 285);
    assert(without.following <= 96);    // 2 %
    assert(without.strong_tac <= 1440); // 0.3 per trip
}

// A few towers that reach far: one that is heard across several moves is nothing unusual.
static void sim_sparse(void)
{
    town_t sparse = { 8.0, -52, 3, 0 };
    trips_t without = drive(&sparse, false, 2, 300, 30);
    printf("sparse area, %.1f heard/scan, no follower: FOLLOWING in %d/300 trips, %.1f moves/trip\n",
           sparse.heard_per_scan, without.following, without.moves / 300);
    for (int hours = 2; hours <= 4; hours += 2) {   // report only
        trips_t with = drive(&sparse, true, hours, 300, 30);
        printf("sparse area, follower, %d h:          flagged in %d/300 trips\n", hours, with.flagged);
    }
    assert(without.following <= 9);
}

// Report only: about as many towers as where the follow rule changes from 4 moves to 2.
static void sim_edge(void)
{
    town_t edge = { 3.5, -60, 5, 0 };
    trips_t with = drive(&edge, true, 2, 300, 30);
    double heard = edge.heard_per_scan;
    edge.heard_per_scan = 0;
    trips_t without = drive(&edge, false, 2, 300, 30);
    printf("edge, %.1f heard/scan: follower flagged in %d/300 trips, without one FOLLOWING in %d/300\n",
           heard, with.flagged, without.following);
}

// The town at motorway speed: each false STRONG or TAC can send an alert.
static void sim_motorway(void)
{
    town_t town = { 2.5, -60, 6, 0 };
    trips_t without = drive(&town, false, 2, 300, 90);
    printf("motorway, 90 km/h, no follower: %.2f STRONG/TAC alarms per trip\n", without.strong_tac / 300.0);
    assert(without.strong_tac <= 90);   // 0.3 per trip
}

// 10 towers at home, then `lost` of them gone and as many new for 24 h, then a fake: 25 dB
// stronger than any, in a tracking area of its own.
static void sim_moved_a_little(int lost)
{
    int flagged = 0;
    for (int run = 0; run < 500; run++) {
        lte_state_t s;
        lte_init(&s);
        lte_begin_safe(&s, 0, SAFE_MS);
        int k = 0;
        for (; k < 520; k++) {
            int first = k < 40 ? 0 : lost;
            for (int i = first; i < first + 10; i++) {
                if (chance(90)) see(&s, 1 + i, 100, -550 - 20 * i + noise_x10(), scan_t(k));
            }
            lte_on_scan_end(&s, 0, scan_t(k) + 1000u);
        }
        uint8_t f = 0;
        for (int n = 0; n < 2; n++, k++) {   // the second scan end is when it must be told
            for (int i = lost; i < lost + 10; i++) see(&s, 1 + i, 100, -550 - 20 * i, scan_t(k));
            see(&s, 300, 999, -250, scan_t(k));
            f = lte_on_scan_end(&s, 0, scan_t(k) + 1000u);
        }
        flagged += (f & (LTE_ANOM_STRONG_UNKNOWN | LTE_ANOM_TAC_MISMATCH)) != 0;
    }
    printf("%d of 10 towers replaced, 24 h:      strong fake flagged in %d/500 runs\n", lost, flagged);
    assert(flagged >= 475);
}

// Boot far from where 1 to 6 cells were saved.
static void sim_boot_far(int saved)
{
    int alarmed = 0;
    for (int run = 0; run < 2000; run++) {
        lte_baseline_rec_t b[6] = {0};
        for (int i = 0; i < saved; i++) {
            int id = (int)(rnd() % 1500u);
            sentinel_cell_t c = mk_cell(id, 100, sig_for(pct_of(id)));
            b[i] = (lte_baseline_rec_t){ .band = c.band, .pci = c.pci, .tac = c.tac, .plmn = c.plmn,
                                         .cell_id = c.cell_id, .sig_x10 = c.sig_db_x10, .mhz_x10 = c.mhz_x10 };
        }
        lte_state_t s;
        lte_init(&s);
        lte_import_baseline(&s, b, saved, 0);
        int towers = 3 + (int)(rnd() % 10u), first = 2000 + (int)(rnd() % 1500u);
        uint8_t any = 0;
        for (int k = 0; k < 20; k++) {
            for (int i = 0; i < towers; i++) tower(&s, first + i, (uint16_t)(300 + i / 3), scan_t(k));
            any |= lte_on_scan_end(&s, 0, scan_t(k) + 1000u);
            lte_take_macro_move(&s);
        }
        alarmed += any != 0;
    }
    printf("boot elsewhere, %d saved:           %d of 2000 boots with an anomaly\n", saved, alarmed);
    assert(alarmed <= 20);
}

// 24 h without moving, 200 times. `away` first learns a home, then stands somewhere else.
static void sim_stand_many(int towers, bool away)
{
    int moves = 0, anoms = 0;
    for (int run = 0; run < 200; run++) {
        lte_state_t s;
        lte_init(&s);
        lte_begin_safe(&s, 0, SAFE_MS);
        int k = 0;
        if (away) {
            for (; k < 10; k++) {
                for (int i = 0; i < 6; i++) hear(&s, 1 + i, 100, -550 - 30 * i, scan_t(k));
                lte_on_scan_end(&s, 0, scan_t(k) + 1000u);
                lte_take_macro_move(&s);
            }
        }
        for (int n = 0; n < 480; n++, k++) {
            for (int i = 0; i < towers; i++) {
                int id = 30 + run + i;
                tower(&s, id, (uint16_t)(100 + i / 4), scan_t(k));
            }
            uint8_t fresh = lte_on_scan_end(&s, 0, scan_t(k) + 1000u);
            bool moved = lte_take_macro_move(&s);
            if (away && n < 5) continue;   // arriving
            anoms += fresh != 0;
            moves += moved;
        }
    }
    printf("standing %s %2d towers heard:     200 x 24 h: %d false moves, %d anomalies\n",
           away ? "away, " : "still,", towers, moves, anoms);
    assert(moves <= 10);
    assert(anoms <= 2);
}

// ---- single rules ----

static void test_known_cell_changes(void)
{
    lte_state_t s;
    int k = settle(&s);
    sentinel_cell_t c = mk_cell(2, 100, -580);
    c.cell_id = 4242;
    lte_ingest_cell(&s, &c, scan_t(k));
    assert(lte_on_scan_end(&s, 0, scan_t(k) + 1000u) == LTE_ANOM_TAC_MISMATCH);
    assert(s.top_anom.pci == 2);

    k = settle(&s);
    c = mk_cell(2, 555, -580);
    lte_ingest_cell(&s, &c, scan_t(k));
    assert(lte_on_scan_end(&s, 0, scan_t(k) + 1000u) == LTE_ANOM_TAC_MISMATCH);
}

static void test_scan_timing(void)
{
    lte_state_t s;
    int k = settle(&s);

    // An empty scan changes nothing, and nothing is decided before the scan ends.
    lte_state_t before = s;
    assert(lte_on_scan_end(&s, 0, scan_t(k)) == 0);
    assert(!lte_take_macro_move(&s) && s.ncells == before.ncells);
    assert(memcmp(s.cells, before.cells, sizeof(s.cells)) == 0);
    for (int i = 0; i < 6; i++) see(&s, 101 + i, 200, -500, scan_t(k + 1));
    assert(!lte_take_macro_move(&s));

    // Scans seconds apart, one of them with a cell missing.
    k = settle(&s);
    uint32_t t = scan_t(k);
    for (int n = 0; n < 6; n++, t += 5000u) {
        for (int i = 0; i < 6; i++) if (n != 3 || i) see(&s, 1 + i, 100, -550 - 30 * i, t);
        assert(lte_on_scan_end(&s, 0, t + 1000u) == 0);
        assert(!lte_take_macro_move(&s));
    }
}

// Two scans that miss most cells are not a move. Three are, when the missing cells are ones heard
// reliably here, and the full scan after them is not a second move.
static void test_poor_scans(void)
{
    lte_state_t s;
    int k = settle(&s);
    for (int j = 0; j < 2; j++) assert(scan_place(&s, k + j, 1, 1, 100) == 0 && !lte_take_macro_move(&s));
    assert(scan_place(&s, k + 2, 1, 6, 100) == 0 && !lte_take_macro_move(&s));

    k = settle(&s);
    for (int j = 0; j < 2; j++) assert(scan_place(&s, k + j, 1, 1, 100) == 0 && !lte_take_macro_move(&s));
    assert(scan_place(&s, k + 2, 1, 1, 100) == 0 && lte_take_macro_move(&s));
    assert(scan_place(&s, k + 3, 1, 6, 100) == 0 && !lte_take_macro_move(&s));
}

// Learns six cells, then a seventh that is not baseline joins the reference. Returns the next scan.
static int settle_with_guest(lte_state_t *s)
{
    int k = settle(s);
    for (int j = 0; j < 5; j++, k++) {
        see(s, 70, 100, -800, scan_t(k));
        assert(scan_place(s, k, 1, 6, 100) == 0);
    }
    assert(find(s, 70)->in_ref && !find(s, 70)->baseline);
    return k;
}

// A tower that stays away for days: the run of misses stops at its top, and its rate waits.
static void test_long_absence(void)
{
    lte_state_t s;
    int k = settle_with_guest(&s);
    uint16_t p = find(&s, 70)->p;
    for (int j = 0; j < 600; j++) {
        assert(scan_place(&s, k + j, 1, 6, 100) == 0 && !lte_take_macro_move(&s));
        if (j % 7 == 0) assert(lte_on_scan_end(&s, 0, scan_t(k + j) + 2000u) == 0);   // empty: not a miss
    }
    assert(find(&s, 70)->removed && find(&s, 70)->in_ref);
    assert(find(&s, 70)->m == UINT8_MAX && find(&s, 70)->p == p);
    see(&s, 70, 100, -800, scan_t(k + 600));
    assert(scan_place(&s, k + 600, 1, 6, 100) == 0);
    assert(!find(&s, 70)->removed && find(&s, 70)->m == 0 && find(&s, 70)->p < p);
}

// In a full table memories go before an absent reference cell, which is evidence of having left.
static void test_table_full_on_the_way(void)
{
    lte_state_t s;
    int k = settle_with_guest(&s);
    const int once = LTE_MAX_CELLS - 7;
    for (int i = 0; i < once; i++) see(&s, 100 + i, 100, -900, scan_t(k));   // heard once, never part of it
    for (int j = 0; j < 3; j++) assert(scan_place(&s, k + j, 1, 6, 100) == 0);   // and cell 70 leaves
    assert(s.ncells == LTE_MAX_CELLS);
    for (int i = 0; i < once; i++) see(&s, 200 + i, 100, -700, scan_t(k + 3));
    assert(find(&s, 70) && find(&s, 70)->in_ref && find(&s, 70)->m == 3);
    see(&s, 300, 100, -700, scan_t(k + 3));   // no memory left: now it goes
    assert(!find(&s, 70) && find(&s, 300));
}

// A rare cell that was removed and comes back is not a first sighting: no TAC alarm then.
static void test_returning_cell(void)
{
    lte_state_t s;
    int k = settle(&s);
    see(&s, 60, 999, -800, scan_t(k));
    assert(scan_place(&s, k, 1, 6, 100) == 0);
    for (int j = 1; j <= 5; j++) assert(scan_place(&s, k + j, 1, 6, 100) == 0);
    assert(find(&s, 60) && find(&s, 60)->removed);
    see(&s, 60, 999, -500, scan_t(k + 6));   // now the strongest
    assert(scan_place(&s, k + 6, 1, 6, 100) == 0);
}

// Too little evidence for rule B: two new towers heard twice, and none of the old ones, is a move.
static void test_weak_place_move(void)
{
    lte_state_t s;
    lte_init(&s);
    lte_begin_safe(&s, 0, SAFE_MS);
    for (int k = 0; k < 2; k++) assert(scan_place(&s, k, 1, 3, 100) == 0);
    s.cells[0].p = s.cells[1].p = s.cells[2].p = 6000;   // rarely heard
    assert(scan_place(&s, 2, 101, 2, 100) == 0 && !lte_take_macro_move(&s));
    assert(scan_place(&s, 3, 101, 2, 100) == 0 && lte_take_macro_move(&s));
}

// A cell missed by the scan that moved is credited when the next one hears it.
static void test_survivor_credited_late(void)
{
    lte_state_t s;
    int k = settle(&s);
    for (int j = 0; j < 3; j++) { see(&s, 70, 100, -650, scan_t(k + j)); scan_place(&s, k + j, 1, 6, 100); }
    scan_place(&s, k + 3, 101, 6, 100);
    assert(lte_take_macro_move(&s) && find(&s, 70)->moves == 0);
    see(&s, 70, 100, -650, scan_t(k + 4));
    scan_place(&s, k + 4, 101, 6, 100);
    assert(find(&s, 70)->moves == 1);
}

// Nothing is strange just after a move. Then strength counts, and an unknown TAC only once this
// place has had time to hear such a cell.
static void test_tac_needs_history(void)
{
    static const int after[3] = { 1, 5, 12 };
    for (int i = 0; i < 3; i++) {
        int later = after[i];
        lte_state_t s;
        int k = settle(&s);
        scan_place(&s, k, 101, 6, 100);
        assert(lte_take_macro_move(&s));
        for (int j = 1; j < later; j++) assert(scan_place(&s, k + j, 101, 6, 100) == 0);
        see(&s, 50, 999, -300, scan_t(k + later));
        assert(scan_place(&s, k + later, 101, 6, 100) == 0);
        see(&s, 50, 999, -300, scan_t(k + later + 1));
        uint8_t f = scan_place(&s, k + later + 1, 101, 6, 100);
        assert(!(f & LTE_ANOM_STRONG_UNKNOWN) == (later < 5));
        assert(!(f & LTE_ANOM_TAC_MISMATCH) == (later < 12));
    }
}

// A gone cell's frozen rate says nothing about a new cell: the strongest one still here counts.
static void test_tac_ignores_gone_cell(void)
{
    lte_state_t s;
    int k = settle(&s);
    lte_cell_rec_t *strongest = (lte_cell_rec_t *)find(&s, 1);
    strongest->p = 16384;   // rarely heard, and away long enough to be gone
    strongest->m = 30;
    float before = s.tac_evidence;
    assert(scan_place(&s, k, 2, 5, 100) == 0);
    assert(s.tac_evidence - before > 1.5f);   // its own rate would add 0.3
}

// The time runs out before the first SCAN: the window waits for it, and its cells are baseline. Once a
// scan has arrived, the window ends with its time, also between two cells of a scan.
static void test_learning_ends_mid_scan(void)
{
    for (int first_late = 0; first_late <= 2; first_late += 2) {
        lte_state_t s;
        lte_init(&s);
        lte_begin_safe(&s, 0, 10000);
        for (int i = 0; i < 6; i++) {
            see(&s, 1 + i, (uint16_t)(100 + i), -800 + 60 * i, i < first_late ? 9000 : 11000);
        }
        assert(lte_on_scan_end(&s, 0, 12000) == 0);
        assert(!lte_take_macro_move(&s) && !lte_has_anomaly(&s));
        for (int i = 0; i < s.ncells; i++) assert(s.cells[i].baseline);
        // The same cells at the next scan raise nothing either.
        for (int i = 0; i < 6; i++) see(&s, 1 + i, (uint16_t)(100 + i), -800 + 60 * i, 190000);
        assert(lte_on_scan_end(&s, 0, 191000) == 0);
        assert(!lte_take_macro_move(&s));

        lte_init(&s);
        lte_begin_safe(&s, 0, 10000);
        see(&s, 1, 100, -500, 1000);
        assert(lte_on_scan_end(&s, 0, 2000) == 0);
        for (int i = 2; i <= 6; i++) see(&s, i, 100, -800 + 60 * i, i < 4 ? 9000 : 11000);
        assert(lte_on_scan_end(&s, 0, 12000) == 0);
        for (int i = 2; i <= 6; i++) assert(find(&s, i)->baseline == (i < 4));
    }
}

// With no SCAN at all the window ends after an hour.
static void test_learning_gives_up(void)
{
    lte_state_t s;
    lte_init(&s);
    lte_begin_safe(&s, 5000, SAFE_MS);
    see(&s, 1, 100, -500, 5000 + 3600000u - 1);
    assert(find(&s, 1)->baseline);
    see(&s, 2, 100, -500, 5000 + 3600000u);
    assert(!find(&s, 2)->baseline && !s.learning);
}

// A full table gives up, in this order: memories, stored cells away from the reference, absent
// reference cells (least reliable first). Never a flagged cell or one of this scan.
static void test_table_full(void)
{
    lte_state_t s;
    lte_init(&s);
    for (int i = 0; i < LTE_MAX_CELLS; i++) see(&s, 1 + i, 100, -600, 1000);
    assert(s.ncells == LTE_MAX_CELLS);
    see(&s, 200, 100, -300, 1000);   // all of this scan: no room, however strong
    assert(!find(&s, 200));
    s.cells[0].seen = false; s.cells[0].anom_flags = LTE_ANOM_STRONG_UNKNOWN;
    s.cells[1].seen = false; s.cells[1].baseline = true;
    s.cells[2].seen = false; s.cells[2].in_ref = true; s.cells[2].p = 1000;
    s.cells[3].seen = false; s.cells[3].in_ref = true; s.cells[3].p = 50000;
    s.cells[4].seen = false;         // a memory
    static const int gone[4] = { 5, 2, 3, 4 };
    for (int n = 0; n < 4; n++) {
        see(&s, 201 + n, 100, -900, 1000);
        assert(find(&s, 201 + n) && !find(&s, gone[n]));
    }
    see(&s, 210, 100, -300, 1000);
    assert(!find(&s, 210) && find(&s, 1));

    // "I'm safe" in many places: the oldest baseline goes, the stored records stay within theirs.
    lte_init(&s);
    for (int place = 0; place < 6; place++) {
        uint32_t t = (uint32_t)place * 3600000u;
        lte_begin_safe(&s, t, 10000);
        for (int i = 0; i < 6; i++) see(&s, 1 + place * 10 + i, 100, -600, t + 1000u);
        lte_on_scan_end(&s, 0, t + 2000u);
    }
    lte_baseline_rec_t saved[LTE_MAX_CELLS];
    assert(lte_export_baseline(&s, saved, LTE_MAX_CELLS) == LTE_MAX_BASELINE);
    for (int i = 0; i < 6; i++) assert(find(&s, 51 + i) && find(&s, 51 + i)->baseline);
}

// Another tower that reuses a PCI leaves the record of one that is not around alone.
static void test_pci_reuse(void)
{
    lte_state_t s;
    int k = settle(&s);
    scan_place(&s, k, 101, 6, 100);
    assert(lte_take_macro_move(&s));
    sentinel_cell_t c = mk_cell(2, 100, -900);
    c.cell_id = 4242;
    lte_ingest_cell(&s, &c, scan_t(k + 1));
    assert(scan_place(&s, k + 1, 101, 6, 100) == 0);
    int records = 0;
    for (int i = 0; i < s.ncells; i++) records += s.cells[i].pci == 2;
    assert(records == 2 && find(&s, 2)->cell_id == 1002 && !find(&s, 2)->changed);
}

// PLMN + cell_id keeps the record of a cell that is not baseline across PCI and frequency;
// two at once are two records.
static void test_identity_follows_tower(void)
{
    lte_state_t s;
    int k = settle_with_guest(&s);
    sentinel_cell_t c = mk_cell(70, 100, -800);
    c.pci = 300;
    c.mhz_x10 = 8000;
    lte_ingest_cell(&s, &c, scan_t(k));
    assert(s.ncells == 7);
    assert(lte_on_scan_end(&s, 0, scan_t(k) + 1000u) == 0);
    see(&s, 70, 100, -800, scan_t(k + 1));   // back on its old PCI
    assert(s.ncells == 7);
    c.pci = 301;
    lte_ingest_cell(&s, &c, scan_t(k + 1));
    assert(s.ncells == 8);
}

// A cell that copies the identity of a stored tower on its own PCI and frequency is a cell of its
// own: strong at home, and following when it comes along.
static void test_copy_of_home_tower(void)
{
    for (int decoded_pct = 100; decoded_pct >= 0; decoded_pct -= 50) {
        lte_state_t s;
        lte_init(&s);
        lte_begin_safe(&s, 0, SAFE_MS);
        int k = 0;
        for (; k < 20; k++) scan_place(&s, k, 1, 10, 100);
        sentinel_cell_t copy = mk_cell(3, 100, -300);
        copy.pci = 450;
        copy.mhz_x10 = 18100;
        sentinel_cell_t blind = copy;
        blind.plmn = 0;
        blind.tac = 0;
        blind.cell_id = 0;
        lte_ingest_cell(&s, decoded_pct ? &copy : &blind, scan_t(k));
        assert(scan_place(&s, k++, 1, 10, 100) == 0);
        lte_ingest_cell(&s, decoded_pct ? &copy : &blind, scan_t(k));
        assert(scan_place(&s, k++, 1, 10, 100) & LTE_ANOM_STRONG_UNKNOWN);
        if (!decoded_pct) continue;

        lte_init(&s);
        lte_begin_safe(&s, 0, SAFE_MS);
        for (k = 0; k < 20; k++) scan_place(&s, k, 1, 10, 100);
        copy.sig_db_x10 = blind.sig_db_x10 = -560;
        bool following = false;
        for (int place = 1; place <= 5; place++) {
            for (int j = 0; j < 20; j++, k++) {
                lte_ingest_cell(&s, chance(decoded_pct) ? &copy : &blind, scan_t(k));
                scan_place(&s, k, place * 30, 10, 100);
                for (int i = 0; i < s.ncells; i++) {
                    following = following || (s.cells[i].pci == 450 && (s.cells[i].anom_flags & LTE_ANOM_FOLLOWING_CELL));
                }
            }
        }
        assert(following);
    }
}

// One CELL report of every scan never arrives: after three scans that is how scans are.
static void test_cell_never_arrives(void)
{
    lte_state_t s;
    lte_init(&s);
    lte_begin_safe(&s, 0, SAFE_MS);
    int k = 0, moves = 0;
    bool following = false;
    for (int place = 0; place <= 5; place++) {
        for (int j = 0; j < 20; j++, k++) {
            for (int i = 0; i < 10; i++) see(&s, 1 + place * 30 + i, 100, -550 - 20 * i, scan_t(k));
            if (place) see(&s, FOLLOWER, 100, -650, scan_t(k));
            lte_on_scan_end(&s, place ? 12 : 11, scan_t(k) + 1000u);
            moves += lte_take_macro_move(&s);
            following = following || follower_flagged(&s);
        }
    }
    assert(moves >= 5 && following);
}

// Heard now and then: part of the place at the second sighting, the misses counted.
static void test_joins_at_second_sighting(void)
{
    lte_state_t s;
    int k = settle(&s);
    for (int j = 0; j < 5; j++) {
        if (j == 0 || j == 4) see(&s, 70, 100, -800, scan_t(k + j));
        assert(scan_place(&s, k + j, 1, 6, 100) == 0);
        assert(find(&s, 70)->in_ref == (j == 4));
    }
    assert(find(&s, 70)->p < 32768u);   // below what a cell starts with
}

// The old format had no frequency: decoded and not decoded, one tower was often stored twice.
static void test_old_twins_merge(void)
{
    lte_baseline_rec_t old[3] = {
        { .band = 3, .pci = 1, .sig_x10 = -700 },
        { .band = 3, .pci = 1, .tac = 100, .plmn = PLMN, .cell_id = 1001, .sig_x10 = -550 },
        { .band = 3, .pci = 2, .sig_x10 = -580 },
    };
    lte_state_t s;
    lte_init(&s);
    lte_import_baseline(&s, old, 3, 0);
    assert(s.ncells == 2 && s.cells[0].cell_id == 1001 && s.cells[0].sig_x10 == -550);
}

// Other bands after a region change: a new place, without a move or an anomaly.
static void test_new_region(void)
{
    lte_state_t s;
    int k = settle(&s);
    see(&s, 70, 100, -800, scan_t(k));
    scan_place(&s, k++, 1, 6, 100);
    lte_new_region(&s);
    assert(s.ncells == 6);
    for (int j = 0; j < 20; j++, k++) {
        // The first scan end is still of the old bands: the S3 was in the middle of it.
        assert(scan_place(&s, k, j ? 101 : 1, 6, j ? 200 : 100) == 0);
        assert(!lte_take_macro_move(&s));
    }
}

// Frames lost on the UART: what did not arrive may well have been heard. For three scans; a
// report that still does not arrive is not going to.
static void test_incomplete_scan(void)
{
    lte_state_t s;
    int k = settle(&s);
    float evidence = s.tac_evidence;
    for (int j = 0; j < 4; j++) {
        see(&s, 1, 100, -550, scan_t(k + j));
        assert(lte_on_scan_end(&s, 6, scan_t(k + j) + 1000u) == 0 && !lte_take_macro_move(&s));
        if (j < 3) assert(find(&s, 2)->m == 0 && s.tac_evidence == evidence);
    }
    assert(find(&s, 2)->m == 1 && s.tac_evidence > evidence);
}

// SIB1 decoded only later: checked then, against what was known at the first sighting.
static void test_late_tac(void)
{
    for (int move = 0; move <= 1; move++) {
        lte_state_t s;
        int k = settle(&s);
        sentinel_cell_t c = mk_cell(50, 999, -500);   // strongest, under the 15 dB margin
        sentinel_cell_t blind = c;
        blind.plmn = 0;
        blind.tac = 0;
        blind.cell_id = 0;
        lte_ingest_cell(&s, &blind, scan_t(k));
        assert(scan_place(&s, k++, 1, 6, 100) == 0);
        if (move) {
            lte_ingest_cell(&s, &blind, scan_t(k));
            scan_place(&s, k++, 101, 6, 100);
            assert(lte_take_macro_move(&s));
        }
        lte_ingest_cell(&s, &c, scan_t(k));
        uint8_t f = scan_place(&s, k, move ? 101 : 1, 6, 100);
        assert(f == (move ? 0 : LTE_ANOM_TAC_MISMATCH));
    }
}

// Where few towers are in view, one that reaches far outlasts two moves: four are needed.
static void test_follower_moves_by_view(void)
{
    for (int towers = 4; towers <= 10; towers += 6) {
        lte_state_t s;
        lte_init(&s);
        lte_begin_safe(&s, 0, SAFE_MS);
        int k = 0, flagged_at = 0;
        for (int place = 0; place <= 4 && !flagged_at; place++) {
            for (int j = 0; j < 10; j++, k++) {
                if (place || j) see(&s, 450, 100, -600, scan_t(k));   // not in the learning window
                scan_place(&s, k, 1 + place * 30, towers, 100);
                assert(lte_take_macro_move(&s) == (place && !j));
                if (flags_of(&s, 450) & LTE_ANOM_FOLLOWING_CELL) flagged_at = place;
            }
        }
        printf("follower, %2d towers in view:        flagged after %d moves\n", towers, flagged_at);
        assert(flagged_at == (towers < 6 ? 4 : 2));
    }
}

// Between "few" and "many" in view the rule stays as it was.
static void test_view_band(void)
{
    lte_state_t s;
    lte_init(&s);
    lte_begin_safe(&s, 0, SAFE_MS);
    static const struct { int towers; bool many; } step[4] = {
        { 7, false }, { 10, true }, { 7, true }, { 5, false },   // 7 heard: 6 besides the one judged
    };
    int k = 0;
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 40; j++, k++) scan_place(&s, k, 1, step[i].towers, 100);
        assert(s.many_in_view == step[i].many);
    }
}

// Stored cells on other bands: the import says nothing about the new region.
static void test_new_region_after_import(void)
{
    lte_baseline_rec_t saved[6] = {0};
    for (int i = 0; i < 6; i++) {
        saved[i] = (lte_baseline_rec_t){ .band = 3, .pci = (uint16_t)(1 + i), .tac = 100, .plmn = PLMN,
                                         .cell_id = 1001u + (uint32_t)i, .sig_x10 = -600,
                                         .mhz_x10 = (uint16_t)(18400 + (1 + i) % 3) };
    }
    lte_state_t s;
    lte_init(&s);
    lte_import_baseline(&s, saved, 6, 0);
    lte_new_region(&s);
    int k = 0;
    for (; k < 20; k++) assert(scan_place(&s, k, 101, 10, 100) == 0);
    see(&s, 300, 999, -250, scan_t(k));
    assert(scan_place(&s, k, 101, 10, 100) == 0);
    see(&s, 300, 999, -250, scan_t(k + 1));
    assert(scan_place(&s, k + 1, 101, 10, 100) & LTE_ANOM_STRONG_UNKNOWN);
}

// At home after a boot with SIB1 never decoded: two stored cells at once are confirmation enough.
static void test_confirmed_without_decoding(void)
{
    lte_state_t s;
    settle(&s);
    lte_baseline_rec_t saved[LTE_MAX_BASELINE];
    int n = lte_export_baseline(&s, saved, LTE_MAX_BASELINE);
    lte_init(&s);
    lte_import_baseline(&s, saved, n, 0);
    int k = 0;
    for (; k < 5; k++) {
        for (int i = 0; i < 6; i++) see_blind(&s, 1 + i, -550 - 30 * i, scan_t(k));
        assert(lte_on_scan_end(&s, 0, scan_t(k) + 1000u) == 0);
    }
    for (int n = 0; n < 2; n++, k++) {
        for (int i = 0; i < 6; i++) see_blind(&s, 1 + i, -550 - 30 * i, scan_t(k));
        see_blind(&s, 300, -250, scan_t(k));
        assert(lte_on_scan_end(&s, 0, scan_t(k) + 1000u) == (n ? LTE_ANOM_STRONG_UNKNOWN : 0));
    }
}

// The S3 goes quiet after an alarm: the flag still ends after its hour.
static void test_flag_expires_without_scans(void)
{
    lte_state_t s;
    int k = settle(&s);
    see(&s, 50, 999, -300, scan_t(k));
    scan_place(&s, k++, 1, 6, 100);
    see(&s, 50, 999, -300, scan_t(k));
    assert(scan_place(&s, k, 1, 6, 100));
    uint32_t raised = scan_t(k) + 1000u;
    lte_expire(&s, raised + 3599000u);
    assert(lte_has_anomaly(&s));
    lte_expire(&s, raised + 3600000u);
    assert(!lte_has_anomaly(&s));
    printf("alarm, then no more scans:          cleared after 60 min\n");
}

// A strong tower heard once, then gone for 30 or 60 minutes: what was held against it goes too.
static void test_held_flag_ends_with_tower(void)
{
    for (int safe = 0; safe < 2; safe++) {
        lte_state_t s;
        int k = settle(&s);
        see(&s, 50, 999, -300, scan_t(k));
        assert(scan_place(&s, k++, 1, 6, 100) == 0);
        for (int end = k + (safe ? 10 : 20); k < end; k++) assert(scan_place(&s, k, 1, 6, 100) == 0);
        if (safe) lte_begin_safe(&s, scan_t(k), SAFE_MS);
        see(&s, 50, 999, -300, scan_t(k));
        assert(scan_place(&s, k++, 1, 6, 100) == 0);
        if (safe) {
            assert(find(&s, 50)->baseline && !lte_has_anomaly(&s));
            continue;
        }
        see(&s, 50, 999, -300, scan_t(k));
        assert(scan_place(&s, k, 1, 6, 100) == LTE_ANOM_STRONG_UNKNOWN);
    }
}

// A tower first heard on a frequency nobody used here is a first look, not a new tower, until the
// 20th scan since boot or a move. Within 300 kHz of a used frequency it is one at once.
static void test_first_look(void)
{
    static const struct { int scans; uint16_t mhz; bool flagged; } k[] = {
        { 18, 18100, false }, { 19, 18100, true }, { 10, 18405, true }, { 10, 18406, false },
    };
    for (int i = 0; i < 4; i++) {
        lte_state_t s;
        lte_init(&s);
        lte_begin_safe(&s, 0, SAFE_MS);
        int n = 0;
        for (; n < k[i].scans; n++) scan_place(&s, n, 1, 6, 100);
        sentinel_cell_t c = mk_cell(50, 999, -300);
        c.mhz_x10 = k[i].mhz;
        uint8_t got = 0;
        for (int j = 0; j < 4; j++, n++) {
            lte_ingest_cell(&s, &c, scan_t(n));
            got |= scan_place(&s, n, 1, 6, 100);
        }
        assert(got == (k[i].flagged ? (LTE_ANOM_STRONG_UNKNOWN | LTE_ANOM_TAC_MISMATCH) : 0));
    }
}

// With the S3's progress known, a first look lasts one full circle over the raster from where the place
// began: 17 sixteenths, as only whole ones are counted. It starts near the wrap; an S3 reboot (the count goes back) adds nothing.
static void test_first_look_circle(void)
{
    static const struct { int scans, per_step, reboot_at; bool flagged; } k[] = {
        { 17, 1, 0, false },   // 17 complete with this scan: judged against the 16 before
        { 18, 1, 0, true },    // fewer than 20 scans are enough
        { 34, 2, 0, false },   // and 34 are not, when the S3 got only 16 far before them
        { 35, 2, 0, true },
        { 18, 1, 10, false },  // 9 before the reboot, 7 after it
    };
    for (int i = 0; i < 5; i++) {
        lte_state_t s;
        lte_init(&s);
        lte_begin_safe(&s, 0, SAFE_MS);
        int n = 0;
        uint16_t at = 65530;
        #define PROGRESS() lte_scan_progress(&s, (uint16_t)(k[i].reboot_at && n >= k[i].reboot_at \
                                                  ? n - k[i].reboot_at : at + n / k[i].per_step))
        for (; n < k[i].scans; n++) { PROGRESS(); scan_place(&s, n, 1, 6, 100); }
        sentinel_cell_t c = mk_cell(50, 999, -300);
        c.mhz_x10 = 18100;
        uint8_t got = 0;
        for (int j = 0; j < 4; j++, n++) {
            lte_ingest_cell(&s, &c, scan_t(n));
            PROGRESS();
            got |= scan_place(&s, n, 1, 6, 100);
        }
        #undef PROGRESS
        assert(got == (k[i].flagged ? (LTE_ANOM_STRONG_UNKNOWN | LTE_ANOM_TAC_MISMATCH) : 0));
    }
}

// The strongest cell seen twice on a frequency nobody used here, judged in the 2 scans from k.
static uint8_t odd_newcomer(lte_state_t *s, int k, int first, uint16_t tac)
{
    sentinel_cell_t c = mk_cell(50, 999, -300);
    c.mhz_x10 = 18100;
    uint8_t got = 0;
    for (int j = 0; j < 2; j++, k++) {
        lte_ingest_cell(s, &c, scan_t(k));
        got |= scan_place(s, k, first, 6, tac);
    }
    return got;
}

// Where the stored baseline says what was there, no circle is waited for. After a move it is.
static void test_first_look_at_home(void)
{
    lte_state_t s;
    settle(&s);
    lte_baseline_rec_t saved[LTE_MAX_BASELINE];
    int n = lte_export_baseline(&s, saved, LTE_MAX_BASELINE);
    lte_init(&s);
    lte_import_baseline(&s, saved, n, 0);
    int k = 0;
    lte_scan_progress(&s, 0);
    for (; k < 10; k++) assert(scan_place(&s, k, 1, 6, 100) == 0);   // for the TAC rule
    assert(odd_newcomer(&s, k, 1, 100) == (LTE_ANOM_STRONG_UNKNOWN | LTE_ANOM_TAC_MISMATCH));

    // Not yet in the first two scans: a stored tower that was missed while learning shows up there.
    lte_init(&s);
    lte_import_baseline(&s, saved, n, 0);
    lte_scan_progress(&s, 0);
    assert(odd_newcomer(&s, 0, 1, 100) == 0);

    lte_init(&s);
    lte_import_baseline(&s, saved, n, 0);
    k = 0;
    lte_scan_progress(&s, 0);
    for (; k < 3; k++) assert(scan_place(&s, k, 1, 6, 100) == 0);
    assert(scan_place(&s, k++, 101, 6, 200) == 0);
    assert(lte_take_macro_move(&s));
    for (int end = k + 10; k < end; k++) assert(scan_place(&s, k, 101, 6, 200) == 0);
    assert(odd_newcomer(&s, k, 101, 200) == 0);
}

// Home takes half of the stored cells, three or more, in one scan. One cell known by PCI alone does not
// even end the doubt, so it does not stand in the way of a move either; its cell_id would.
static void test_home_needs_half(void)
{
    lte_state_t s;
    settle(&s);
    lte_baseline_rec_t saved[LTE_MAX_BASELINE];
    int n = lte_export_baseline(&s, saved, LTE_MAX_BASELINE);
    assert(n == 6);
    for (int heard = 1; heard <= 3; heard++) {
        lte_init(&s);
        lte_import_baseline(&s, saved, n, 0);
        for (int i = 0; i < heard; i++) see_blind(&s, 1 + i, -550 - 30 * i, scan_t(0));
        lte_on_scan_end(&s, 0, scan_t(0) + 1000u);
        assert(s.unconfirmed == (heard < 2) && s.at_home == (heard >= 3));
    }
    lte_init(&s);
    lte_import_baseline(&s, saved, n, 0);
    see(&s, 1, 100, -550, scan_t(0));
    assert(!s.unconfirmed && !s.at_home);
    // Stored without identity, the case where only the PCI can speak.
    for (int i = 0; i < n; i++) saved[i].cell_id = saved[i].plmn = saved[i].tac = 0;
    lte_init(&s);
    lte_import_baseline(&s, saved, n, 0);
    see_blind(&s, 1, -550, scan_t(0));
    assert(s.unconfirmed);
    lte_init(&s);
    lte_import_baseline(&s, saved, 1, 0);
    see_blind(&s, 1, -550, scan_t(0));
    assert(!s.unconfirmed && !s.at_home);
    // Two stored cells are too few to call any place home.
    lte_init(&s);
    lte_import_baseline(&s, saved, 2, 0);
    for (int i = 0; i < 2; i++) see_blind(&s, 1 + i, -550 - 30 * i, scan_t(0));
    lte_on_scan_end(&s, 0, scan_t(0) + 1000u);
    assert(!s.unconfirmed && !s.at_home);
}

// Pressed before the stored baseline was found here: it is not this place's, so it cannot make it home.
static void test_safe_elsewhere(void)
{
    lte_state_t s;
    settle(&s);
    lte_baseline_rec_t saved[LTE_MAX_BASELINE];
    int n = lte_export_baseline(&s, saved, LTE_MAX_BASELINE);
    lte_init(&s);
    lte_import_baseline(&s, saved, n, 0);
    lte_begin_safe(&s, 0, SAFE_MS);
    for (int i = 0; i < 6; i++) see(&s, 101 + i, 200, -550 - 30 * i, 1000);
    lte_on_scan_end(&s, 6, 2000);
    assert(!s.stored && !s.at_home);
    // At home the same press leaves it home.
    lte_init(&s);
    lte_import_baseline(&s, saved, n, 0);
    scan_place(&s, 0, 1, 6, 100);
    assert(s.at_home);
    lte_begin_safe(&s, scan_t(1), SAFE_MS);
    assert(s.stored && s.at_home);
}

// Loaded cells that were never heard are the first to make room, strong as they are.
static void test_trim_drops_unheard(void)
{
    lte_state_t s;
    lte_baseline_rec_t saved[LTE_MAX_BASELINE];
    for (int i = 0; i < LTE_MAX_BASELINE; i++) {
        saved[i] = (lte_baseline_rec_t){ .band = 3, .pci = (uint16_t)(1 + i), .sig_x10 = -300,
                                         .mhz_x10 = (uint16_t)(18400 + (1 + i) % 3) };
    }
    lte_init(&s);
    lte_import_baseline(&s, saved, LTE_MAX_BASELINE, 0);
    lte_begin_safe(&s, 0, SAFE_MS);
    for (int i = 0; i < LTE_MAX_BASELINE; i++) see(&s, 101 + i, 100, -900, 1000u + (uint32_t)i);
    for (int i = 0; i < LTE_MAX_BASELINE; i++) assert(find(&s, 101 + i)->baseline && !find(&s, 1 + i)->baseline);
}

// One stored cell left of several: it ends the doubt once the S3 has been over the whole raster.
static void test_one_cell_left(void)
{
    lte_state_t s;
    lte_baseline_rec_t saved[3];
    for (int i = 0; i < 3; i++) {
        saved[i] = (lte_baseline_rec_t){ .band = 3, .pci = (uint16_t)(1 + i), .sig_x10 = -550,
                                         .mhz_x10 = (uint16_t)(18400 + (1 + i) % 3) };
    }
    lte_init(&s);
    lte_import_baseline(&s, saved, 3, 0);
    for (int k = 0; k <= 18; k++) {
        lte_scan_progress(&s, (uint16_t)k);
        see_blind(&s, 1, -550, scan_t(k));
        lte_on_scan_end(&s, 1, scan_t(k) + 1000u);
        assert(s.unconfirmed == (k < 18));   // 17 complete with scan 17, counted from the next
    }
}

// SCAN,0 says nothing was heard: the window waits for a scan with cells.
static void test_learning_ignores_empty_scan(void)
{
    lte_state_t s;
    lte_init(&s);
    lte_begin_safe(&s, 0, 10000);
    assert(lte_on_scan_end(&s, 0, 20000) == 0 && s.learning);
    see(&s, 1, 100, -500, 190000);
    lte_on_scan_end(&s, 1, 191000);
    assert(!s.learning && find(&s, 1)->baseline);
}

// A tower flagged at home is remembered for the next boot, 4 at most, until "I'm safe".
static void test_suspects(void)
{
    lte_state_t s;
    settle(&s);
    lte_baseline_rec_t saved[LTE_MAX_BASELINE], sus[LTE_MAX_SUSPECTS];
    int n = lte_export_baseline(&s, saved, LTE_MAX_BASELINE);
    lte_init(&s);
    lte_import_baseline(&s, saved, n, 0);
    int k = 0;
    for (; k < 10; k++) assert(scan_place(&s, k, 1, 6, 100) == 0);
    assert(!lte_suspects_due(&s, scan_t(k)));
    uint32_t wrote = 0;
    for (int f = 0; f < 5; f++) {
        int sig = -300 + 160 * f;   // each one stands out over the one before
        sentinel_cell_t c = mk_cell(50 + f, 100, sig);
        if (f == 4) c.mhz_x10 = 18100;   // a frequency nobody else uses
        lte_ingest_cell(&s, &c, scan_t(k));
        assert(scan_place(&s, k++, 1, 6, 100) == 0);
        lte_ingest_cell(&s, &c, scan_t(k));
        assert(scan_place(&s, k++, 1, 6, 100) == LTE_ANOM_STRONG_UNKNOWN);
        if (f > 1) continue;
        // The first change is written at once, the next one 10 minutes later.
        if (f == 1) assert(!lte_suspects_due(&s, wrote + 600000u - 1));
        wrote = f ? wrote + 600000u : scan_t(k);
        assert(lte_suspects_due(&s, wrote) && !lte_suspects_due(&s, wrote + 600000u));
    }
    assert(lte_export_suspects(&s, sus, LTE_MAX_SUSPECTS) == LTE_MAX_SUSPECTS);
    assert(sus[0].pci == 51 && sus[3].pci == 54);   // the oldest made room

    // After a restart it is judged at the first scan, not taken in by the free scans.
    lte_init(&s);
    lte_import_baseline(&s, saved, n, 0);
    lte_import_suspects(&s, sus, 4);
    sentinel_cell_t c = mk_cell(54, 100, -300);
    c.mhz_x10 = 18100;
    lte_ingest_cell(&s, &c, scan_t(0));
    assert(scan_place(&s, 0, 1, 6, 100) == 0);
    lte_ingest_cell(&s, &c, scan_t(1));
    assert(scan_place(&s, 1, 1, 6, 100) == LTE_ANOM_STRONG_UNKNOWN);

    lte_begin_safe(&s, scan_t(2), SAFE_MS);
    assert(lte_export_suspects(&s, sus, LTE_MAX_SUSPECTS) == 0 && lte_suspects_due(&s, scan_t(2)));
}

// The same cell flagged again within 6 hours says nothing new: the flag is up, no alarm goes out.
static uint8_t flag_again(lte_state_t *s, int *k, int id, int sig)
{
    for (int j = 0; j < 5; j++, (*k)++) assert(scan_place(s, *k, 1, 6, 100) == 0);   // forgotten: 15 min
    uint8_t got = 0;
    for (int j = 0; j < 2; j++, (*k)++) {
        see(s, id, 100, sig, scan_t(*k));
        got |= scan_place(s, *k, 1, 6, 100);
    }
    assert(flags_of(s, id) == LTE_ANOM_STRONG_UNKNOWN);
    return got;
}

static void test_told_once(void)
{
    lte_state_t s;
    int k = settle(&s);
    assert(flag_again(&s, &k, 50, -300) == LTE_ANOM_STRONG_UNKNOWN);
    assert(flag_again(&s, &k, 50, -300) == 0);
    assert(flag_again(&s, &k, 51, -300) == LTE_ANOM_STRONG_UNKNOWN);   // another cell
    assert(flag_again(&s, &k, 50, -300) == 0);
    for (int j = 0; j < 120; j++, k++) assert(scan_place(&s, k, 1, 6, 100) == 0);   // 6 hours
    assert(flag_again(&s, &k, 50, -300) == LTE_ANOM_STRONG_UNKNOWN);
    lte_begin_safe(&s, scan_t(k), 1);
    for (int i = 0; i < s.ncells; i++) if (s.cells[i].pci == 50) s.cells[i].baseline = false;
    k++;
    assert(scan_place(&s, k++, 1, 6, 100) == 0);
    assert(s.ntold == 0);
    // A move clears it too.
    k = settle(&s);
    assert(flag_again(&s, &k, 50, -300) == LTE_ANOM_STRONG_UNKNOWN && s.ntold == 1);
    assert(scan_place(&s, k++, 101, 6, 200) == 0);
    assert(lte_take_macro_move(&s) && s.ntold == 0);
    // A new region clears it.
    k = settle(&s);
    assert(flag_again(&s, &k, 50, -300) == LTE_ANOM_STRONG_UNKNOWN);
    lte_new_region(&s);
    assert(s.ntold == 0);
}

// A tower on the same carrier and PCI that is back far stronger than the one reported alarms again.
static void test_told_louder(void)
{
    lte_state_t s;
    int k = settle(&s);
    assert(flag_again(&s, &k, 50, -300) == LTE_ANOM_STRONG_UNKNOWN);
    assert(flag_again(&s, &k, 50, -190) == 0);                        // 11 dB
    assert(flag_again(&s, &k, 50, -180) == LTE_ANOM_STRONG_UNKNOWN);   // 12 dB
    assert(flag_again(&s, &k, 50, -70) == 0 && s.ntold == 1);          // 11 dB over what is remembered now
}

// Two fakes in one scan raise one alarm, about the stronger: the other one has not been reported yet.
static void test_told_two_at_once(void)
{
    lte_state_t s;
    int k = settle(&s);
    uint8_t got = 0;
    for (int j = 0; j < 2; j++, k++) {
        see(&s, 50, 100, -300, scan_t(k));
        see(&s, 51, 100, -250, scan_t(k));
        got |= scan_place(&s, k, 1, 6, 100);
    }
    assert(got == LTE_ANOM_STRONG_UNKNOWN && s.top_anom.pci == 51);
    assert(flag_again(&s, &k, 51, -250) == 0);
    assert(flag_again(&s, &k, 50, -300) == LTE_ANOM_STRONG_UNKNOWN);
}

// With every reference cell flagged those are the measure: a weaker cell is not strong, one 15 dB above is.
// A foreign area code is told at any strength then.
static void test_no_measure(void)
{
    static const struct { int sig; uint16_t tac; uint8_t want; } c[] = {
        { -900, 100, 0 }, { -300, 100, LTE_ANOM_STRONG_UNKNOWN }, { -900, 999, LTE_ANOM_TAC_MISMATCH },
    };
    for (int n = 0; n < 3; n++) {
        lte_state_t s;
        int k = settle(&s);
        for (int j = 0; j < 12; j++, k++) scan_place(&s, k, 1, 6, 100);   // enough history for the area code
        for (int i = 0; i < s.ncells; i++) {
            s.cells[i].baseline = false;
            s.cells[i].anom_flags = LTE_ANOM_FOLLOWING_CELL;
            s.cells[i].raised_ms[2] = scan_t(k);
        }
        uint8_t got = 0;
        for (int j = 0; j < 2; j++, k++) {
            see(&s, 50, c[n].tac, c[n].sig, scan_t(k));
            got |= scan_place(&s, k, 1, 6, 100);
        }
        assert(got == c[n].want);
    }
}

// Away from home a reported fake stays on the air. Until it is forgotten, 6 hours after its alarm, it is no
// measure for a second one that is hardly stronger.
static void test_second_fake_away(void)
{
    for (int hours = 0; hours <= 7; hours++) {
        lte_state_t s;
        int k = settle(&s);
        for (int i = 0; i < s.ncells; i++) s.cells[i].baseline = false;
        for (int j = 0; j < 25; j++, k++) scan_place(&s, k, 1, 6, 100);   // a first look at every carrier is over
        assert(flag_again(&s, &k, 50, -300) == LTE_ANOM_STRONG_UNKNOWN && s.nsuspects == 0);
        uint8_t got = 0;
        for (int j = 0; j < hours * 20 + 2; j++, k++) {
            see(&s, 50, 100, -300, scan_t(k));
            if (j >= hours * 20) see(&s, 51, 100, -250, scan_t(k));
            got |= scan_place(&s, k, 1, 6, 100);
        }
        assert(got == (hours < 6 ? LTE_ANOM_STRONG_UNKNOWN : 0));
    }
}

// A flagged cell of the baseline still is one: home does not get quieter because a flag is up there.
static void test_baseline_measures(void)
{
    lte_state_t s;
    int k = settle(&s);
    for (int i = 0; i < s.ncells; i++) {
        if (s.cells[i].pci > 2) continue;   // the two strongest
        s.cells[i].anom_flags = LTE_ANOM_FOLLOWING_CELL;
        s.cells[i].raised_ms[2] = scan_t(k);
    }
    for (int j = 0; j < 2; j++, k++) {
        see(&s, 50, 100, -430, scan_t(k));   // 12 dB over the strongest, 18 over the third
        assert(scan_place(&s, k, 1, 6, 100) == 0);
    }
}

// After 6 hours an entry is gone, not only too old: the clock wraps and would make it look new.
static void test_told_expires(void)
{
    lte_state_t s;
    int k = settle(&s);
    assert(flag_again(&s, &k, 50, -300) == LTE_ANOM_STRONG_UNKNOWN);
    uint32_t told = scan_t(k - 1) + 1000u;
    lte_expire(&s, told + 6u * 3600000u - 1);
    assert(s.ntold == 1);
    lte_expire(&s, told + 6u * 3600000u);
    assert(s.ntold == 0);
}

// The memory is about STRONG and TAC: a reported tower that then follows still raises FOLLOWING.
static void test_told_following(void)
{
    lte_state_t s;
    lte_init(&s);
    lte_begin_safe(&s, 0, SAFE_MS);
    uint8_t got = 0;
    for (int k = 0; k < 160 && !got; k++) {
        for (int i = 0; i < 6; i++) see(&s, 1 + k / 2 + i, 100, -600, scan_t(k));
        if (k >= 2) see(&s, 450, 100, -650, scan_t(k));
        const lte_cell_rec_t *r = find(&s, 450);
        if (r) {   // as if reported just now; a move clears the memory, so put it back each time
            s.told[0] = (lte_told_t){ { .band = r->band, .pci = r->pci, .mhz_x10 = r->mhz_x10 }, scan_t(k) };
            s.ntold = 1;
        }
        got = lte_on_scan_end(&s, 0, scan_t(k) + 1000u) & LTE_ANOM_FOLLOWING_CELL;
    }
    assert(got);
}

// More cells than the baseline holds: the weakest go, not the first ones found.
static void test_trim_keeps_strong(void)
{
    lte_state_t s;
    lte_init(&s);
    lte_begin_safe(&s, 0, SAFE_MS);
    see(&s, 1, 100, -300, 1000);   // found first
    for (int i = 2; i <= LTE_MAX_BASELINE + 4; i++) see(&s, i, 100, -600 - 10 * i, 1000u + (uint32_t)i);
    assert(find(&s, 1)->baseline && find(&s, 2)->baseline && !find(&s, LTE_MAX_BASELINE + 4)->baseline);
}

// A baseline saved without its frequency matches on band and PCI, then takes the frequency seen.
static void test_import_without_frequency(void)
{
    lte_baseline_rec_t old[2] = {
        { .band = 3, .pci = 1, .tac = 100, .plmn = PLMN, .cell_id = 1001, .sig_x10 = -550 },
        { .band = 3, .pci = 2, .tac = 100, .plmn = PLMN, .cell_id = 1002, .sig_x10 = -580 },
    };
    lte_state_t s;
    lte_init(&s);
    lte_import_baseline(&s, old, 2, 0);
    for (int k = 0; k < 3; k++) assert(scan_place(&s, k, 1, 2, 100) == 0);
    assert(s.ncells == 2 && find(&s, 1) && find(&s, 2) && find(&s, 1)->baseline);
    assert(!lte_take_macro_move(&s));
}

// A fake at home, 25 dB stronger with an unknown TAC, that the scans do not always catch.
// heard_pct 0 = strictly every other scan.
static void sim_fake_misses_scans(int heard_pct)
{
    int flagged = 0;
    for (int run = 0; run < 500; run++) {
        lte_state_t s;
        lte_init(&s);
        lte_begin_safe(&s, 0, SAFE_MS);
        int k = 0;
        for (; k < 20; k++) scan_place(&s, k, 1, 10, 100);
        bool told = false;
        for (int j = 0; j < 100; j++, k++) {
            if (heard_pct ? chance(heard_pct) : j % 2 == 0) see(&s, 300, 999, -300 + noise_x10(), scan_t(k));
            told = (scan_place(&s, k, 1, 10, 100) & (LTE_ANOM_STRONG_UNKNOWN | LTE_ANOM_TAC_MISMATCH)) || told;
        }
        flagged += told;
    }
    printf("fake heard in %3d%% of scans:        flagged %d of 500\n", heard_pct ? heard_pct : 50, flagged);
    assert(flagged >= 495);
}

// Away from home, a copy of the strongest tower here, 25 dB stronger, on another PCI and
// frequency. A lower frequency is scanned before the original, a higher one after it.
static void sim_copy_away(bool lower, bool turns)
{
    int strong = 0;
    for (int run = 0; run < 200; run++) {
        lte_state_t s;
        lte_init(&s);
        lte_begin_safe(&s, 0, SAFE_MS);
        int k = 0;
        for (; k < 10; k++) scan_place(&s, k, 1, 10, 100);
        for (; k < 30; k++) scan_place(&s, k, 31, 10, 100);
        assert(lte_take_macro_move(&s));   // what follows is not baseline
        sentinel_cell_t copy = mk_cell(31, 100, -300);
        copy.pci = 450;
        copy.mhz_x10 = lower ? 18100 : 18700;
        bool told = false;
        for (int j = 0; j < 40; j++, k++) {
            bool now = !turns || j % 2 == 0;
            copy.sig_db_x10 = (int16_t)(-300 + noise_x10());
            if (now && lower) lte_ingest_cell(&s, &copy, scan_t(k));
            for (int i = turns && now ? 1 : 0; i < 10; i++) see(&s, 31 + i, 100, -550 - 30 * i + noise_x10(), scan_t(k));
            if (now && !lower) lte_ingest_cell(&s, &copy, scan_t(k));
            told = (lte_on_scan_end(&s, 0, scan_t(k) + 1000u) & LTE_ANOM_STRONG_UNKNOWN) || told;
        }
        strong += told;
    }
    printf("copy away, %s frequency, %-9s strong %d of 200\n",
           lower ? "lower " : "higher", turns ? "in turns:" : "both:", strong);
    assert(strong >= 198);
}

// A tower that changes its frequency once, with the same signal, is no news.
static void test_tower_changes_frequency(void)
{
    for (int moving = 0; moving < 10; moving++) {
        lte_state_t s;
        lte_init(&s);
        lte_begin_safe(&s, 0, SAFE_MS);
        int k = 0;
        for (; k < 10; k++) scan_place(&s, k, 1, 10, 100);
        for (; k < 30; k++) scan_place(&s, k, 31, 10, 100);
        for (int j = 0; j < 40; j++, k++) {
            for (int i = 0; i < 10; i++) {
                sentinel_cell_t c = mk_cell(31 + i, 100, -550 - 30 * i + noise_x10());
                if (i == moving && j >= 5) c.mhz_x10 = 18100;
                lte_ingest_cell(&s, &c, scan_t(k));
            }
            assert(lte_on_scan_end(&s, 0, scan_t(k) + 1000u) == 0);
        }
    }
}

int main(void)
{
    sim_standing("standing still, 6 cells", 0);
    sim_standing("standing still, 10% SCAN lost", 10);
    sim_two_cells(5);
    sim_two_cells(10);
    sim_two_cells(30);
    sim_all_replaced();
    sim_corridor(2, 80, 80);
    sim_corridor(1, 160, 40);
    sim_corridor(4, 160, 100);
    sim_strong_newcomer();
    sim_weak_other_tac();
    sim_undecoded();
    sim_boot_elsewhere();
    sim_weak_places("a: 1 x 1.0 + 5 x 0.3", &PLACE_A);
    sim_weak_places("b: 4 x 0.2", &PLACE_B);
    sim_weak_places("c: 2 x 0.95 + 6 x 0.5", &PLACE_C);
    sim_moves("d: 6 x 0.8 to 6 others", &PLACE_6, 2, 990);
    sim_moves("e: a to another a", &PLACE_A, 3, 950);
    sim_moves("f: b to another b", &PLACE_B, 10, 0);
    sim_corridors();
    sim_four_places(6);
    sim_four_places(10);
    sim_four_places(14);
    sim_town();
    sim_sparse();
    sim_edge();
    sim_motorway();
    for (int lost = 1; lost <= 5; lost++) sim_moved_a_little(lost);
    for (int saved = 1; saved <= 6; saved++) sim_boot_far(saved);
    sim_stand_many(5, false);
    sim_stand_many(12, false);
    sim_stand_many(23, false);
    sim_stand_many(5, true);
    sim_stand_many(12, true);
    /* SINGLE RULES */
    test_known_cell_changes();
    test_scan_timing();
    test_poor_scans();
    test_returning_cell();
    test_long_absence();
    test_table_full_on_the_way();
    test_weak_place_move();
    test_survivor_credited_late();
    test_tac_needs_history();
    test_tac_ignores_gone_cell();
    test_learning_ends_mid_scan();
    test_table_full();
    test_import_without_frequency();
    test_pci_reuse();
    test_identity_follows_tower();
    test_joins_at_second_sighting();
    test_old_twins_merge();
    test_new_region();
    test_incomplete_scan();
    test_late_tac();
    test_follower_moves_by_view();
    test_view_band();
    test_copy_of_home_tower();
    test_cell_never_arrives();
    test_new_region_after_import();
    test_confirmed_without_decoding();
    test_flag_expires_without_scans();
    test_tower_changes_frequency();
    test_held_flag_ends_with_tower();
    test_first_look();
    test_first_look_circle();
    test_first_look_at_home();
    test_learning_gives_up();
    test_home_needs_half();
    test_trim_keeps_strong();
    test_safe_elsewhere();
    test_trim_drops_unheard();
    test_one_cell_left();
    test_learning_ignores_empty_scan();
    test_suspects();
    test_told_once();
    test_told_louder();
    test_told_two_at_once();
    test_told_expires();
    test_told_following();
    test_second_fake_away();
    test_no_measure();
    test_baseline_measures();
    sim_fake_misses_scans(95);
    sim_fake_misses_scans(80);
    sim_fake_misses_scans(60);
    sim_fake_misses_scans(0);
    for (int i = 0; i < 4; i++) sim_copy_away(i & 1, i & 2);
    printf("OK\n");
    return 0;
}
