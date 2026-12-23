// lte_sched.c — See lte_sched.h.

#include "lte_sched.h"

#include <stddef.h>
#include <string.h>

// Operators use the same few carriers in a whole country, so a scan of those is short and what is
// left of the time goes to the rest of the raster.
#define FIRST_PCT       50u         // LTE's share during the sweep from an empty list
#define SWEEP_PCT       15u         // the background sweep's share after that
#define CATCHUP_MS      3000u       // one spectrum period: the wait for a report is made up after it
#define POINT_MS_START  150u        // vendor figure, replaced by the measured time
#define SPEC_FRESH_MS   500u        // this soon after a report even a step longer than the window starts
#define SAME_CELL_KHZ   300         // as scan_run within one call

static bool due(uint32_t now_ms, uint32_t at_ms)
{
    return (int32_t)(now_ms - at_ms) >= 0;
}

static int find_carrier(const lte_sched_t *s, int32_t khz)
{
    for (int i = 0; i < s->n; i++) {
        if (s->carrier[i].khz == khz) return i;
    }
    return -1;
}

static int find_pci(const lte_sched_carrier_t *c, int pci)
{
    for (int j = 0; j < c->ncells; j++) {
        if (c->cell[j].pci == pci) return j;
    }
    return -1;
}

static void remove_carrier(lte_sched_t *s, int i)
{
    s->n--;
    memmove(&s->carrier[i], &s->carrier[i + 1], (size_t)(s->n - i) * sizeof(s->carrier[0]));
}

static int insert_carrier(lte_sched_t *s, int32_t khz)
{
    if (s->n == LTE_SCHED_CARRIERS) {
        // shortcut: with more than 24 carriers in reach they take turns, raise the limit if seen.
        int stale = 0;
        for (int i = 1; i < s->n; i++) {
            if (s->carrier[i].missed > s->carrier[stale].missed) stale = i;
        }
        remove_carrier(s, stale);
    }
    int i = 0;
    while (i < s->n && s->carrier[i].khz < khz) i++;
    memmove(&s->carrier[i + 1], &s->carrier[i], (size_t)(s->n - i) * sizeof(s->carrier[0]));
    memset(&s->carrier[i], 0, sizeof(s->carrier[i]));
    s->carrier[i].khz = khz;
    s->n++;
    return i;
}

// Counts raster points the sweep has passed; the known carriers among them are the quick pass's.
static void visited(lte_sched_t *s, uint32_t points)
{
    uint32_t circle = 0;
    for (int r = 0; r < s->nranges; r++) circle += (uint32_t)(s->ranges[r][1] - s->ranges[r][0]) / 100 + 1;
    for (s->progress_part += points * 16; s->progress_part >= circle; s->progress_part -= circle) {
        s->progress++;
    }
}

// Moves the sweep on to a point that is not a known carrier. A band has far more points than that.
static void advance(lte_sched_t *s)
{
    for (;;) {
        if (s->cursor > s->ranges[s->range][1]) {
            if (++s->range == s->nranges) {
                s->range = 0;
                if (lte_sched_first_sweep(s)) s->scan_asked = true;   // its SCAN frame now
                s->swept = true;
            }
            s->cursor = s->ranges[s->range][0];
        } else if (find_carrier(s, s->cursor) >= 0) {
            s->cursor += 100;
            visited(s, 1);
        } else {
            return;
        }
    }
}

bool lte_sched_first_sweep(const lte_sched_t *s)
{
    return !s->swept && s->began_empty;
}

// From the first point again, as after a boot with an empty list.
static void start_sweep(lte_sched_t *s, uint32_t now_ms)
{
    s->swept = false;
    s->began_empty = true;
    s->sweep_ms = now_ms;
    s->empty_passes = 0;
    s->range = 0;
    s->cursor = s->ranges[0][0];
}

static void charge(lte_sched_t *s, uint32_t dur_ms, uint32_t now_ms)
{
    uint32_t earliest = now_ms - dur_ms - CATCHUP_MS;
    if (due(earliest, s->piece_due_ms)) s->piece_due_ms = earliest;
    s->piece_due_ms += dur_ms * 100u / (lte_sched_first_sweep(s) ? FIRST_PCT : SWEEP_PCT);
}

static bool on_raster(const lte_sched_t *s, int32_t khz)
{
    for (int r = 0; r < s->nranges; r++) {
        if (khz >= s->ranges[r][0] && khz <= s->ranges[r][1]) return (khz - s->ranges[r][0]) % 100 == 0;
    }
    return false;
}

void lte_sched_boot(lte_sched_t *s, uint32_t region, const int32_t (*ranges)[2], int nranges,
                    const lte_sched_list_t *stored, uint32_t now_ms)
{
    memset(s, 0, sizeof(*s));
    s->ranges = ranges;
    s->nranges = nranges;
    s->region = region;
    s->cursor = ranges[0][0];
    s->point_ms = POINT_MS_START;
    s->piece_due_ms = now_ms;
    s->saved.region = region;
    if (stored) {
        s->saved = *stored;
        if (stored->region == region && stored->n <= LTE_SCHED_CARRIERS) {
            for (uint32_t i = 0; i < stored->n; i++) {
                int32_t khz = stored->khz[i];
                if (on_raster(s, khz) && find_carrier(s, khz) < 0) insert_carrier(s, khz);
            }
        }
    }
    s->began_empty = s->n == 0;
    s->sweep_ms = s->began_empty ? now_ms : now_ms - LTE_SCHED_RESWEEP_MS;
    s->pass_due_ms = s->n ? now_ms : now_ms + LTE_SCHED_PASS_MS;
    s->cmd_ms = now_ms - LTE_SCHED_CMD_MS;
}

void lte_sched_region(lte_sched_t *s, uint32_t region, const int32_t (*ranges)[2], int nranges,
                      uint32_t now_ms)
{
    lte_sched_list_t saved = s->saved;
    uint32_t saved_ms = s->saved_ms;
    bool wrote = s->wrote, xtal_ok = s->xtal_ok;
    uint32_t xtal_ms = s->xtal_ms, part = s->progress_part;
    uint16_t progress = s->progress;
    lte_sched_boot(s, region, ranges, nranges, NULL, now_ms);
    s->saved = saved;
    s->saved_ms = saved_ms;
    s->wrote = wrote;
    s->xtal_ok = xtal_ok;
    s->xtal_ms = xtal_ms;
    s->progress = progress;
    s->progress_part = part;
}

void lte_sched_scan_now(lte_sched_t *s)
{
    s->cmd_asked = true;
}

lte_sched_step_t lte_sched_next(lte_sched_t *s, uint32_t now_ms, uint32_t spec_age_ms)
{
    lte_sched_step_t step = { LTE_SCHED_IDLE, 0, 0 };
    // A long list takes long: its passes come further apart, also those asked for.
    uint32_t rest = LTE_SCHED_REST * s->pass_len_ms;
    bool rested = rest <= LTE_SCHED_PASS_MS || (uint32_t)(now_ms - s->pass_start_ms) >= rest;
    bool cmd = s->cmd_asked && rested && (uint32_t)(now_ms - s->cmd_ms) >= LTE_SCHED_CMD_MS;
    bool timed = rested && due(now_ms, s->pass_due_ms);
    if (!s->in_pass && (s->scan_asked || timed || cmd)) {
        if (!s->scan_asked && !timed) s->cmd_ms = now_ms;
        s->cmd_asked = false;
        s->pass_start_ms = now_ms;
        s->in_pass = true;
        s->pass_due_ms = now_ms + LTE_SCHED_PASS_MS;
        s->pass_heard = false;
        for (int i = 0; i < s->n; i++) s->carrier[i].visit = true;
    }
    s->scan_asked = false;
    if (s->in_pass) s->cmd_asked = false;

    // How many points end within the window. A carrier or the end of a pass counts as one.
    uint32_t fit = spec_age_ms < LTE_SCHED_WINDOW_MS ? (LTE_SCHED_WINDOW_MS - spec_age_ms) / s->point_ms : 0;
    if (fit == 0) {
        if (spec_age_ms >= SPEC_FRESH_MS) return step;
        fit = 1;
    }

    if (s->in_pass) {
        step.kind = LTE_SCHED_PASS_END;
        for (int i = 0; i < s->n; i++) {
            lte_sched_carrier_t *c = &s->carrier[i];
            if (!c->visit) continue;
            c->visit = false;
            c->heard = false;
            for (int j = 0; j < c->ncells; j++) {
                if (c->cell[j].missed < UINT8_MAX) c->cell[j].missed++;
            }
            step.kind = LTE_SCHED_CARRIER;
            step.lo = step.hi = c->khz;
            break;
        }
    } else if (due(now_ms, s->piece_due_ms)) {
        advance(s);
        uint32_t points = LTE_SCHED_PIECE_MS / s->point_ms;
        if (points > LTE_SCHED_PIECE_POINTS) points = LTE_SCHED_PIECE_POINTS;
        if (points > fit) points = fit;
        step.kind = LTE_SCHED_RANGE;
        step.lo = step.hi = s->cursor;
        while (points-- > 1 && step.hi + 100 <= s->ranges[s->range][1] && find_carrier(s, step.hi + 100) < 0) {
            step.hi += 100;
        }
    }
    return step;
}

bool lte_sched_cell(lte_sched_t *s, int32_t khz, int pci, int32_t cfo_hz)
{
    uint32_t off = cfo_hz < 0 ? 0u - (uint32_t)cfo_hz : (uint32_t)cfo_hz;
    if (off > UINT16_MAX) off = UINT16_MAX;

    // The same PCI this close is one cell. The point nearer its offset 0 keeps it.
    bool told = false;
    for (int i = 0; i < s->n; i++) {
        lte_sched_carrier_t *c = &s->carrier[i];
        int32_t apart = c->khz - khz;
        if (apart == 0 || apart > SAME_CELL_KHZ || apart < -SAME_CELL_KHZ) continue;
        int j = find_pci(c, pci);
        if (j < 0) continue;
        if (off >= c->cell[j].cfo_hz && !c->cell[j].missed) return false;   // unless that one went silent
        told = c->cell[j].sent;
        c->ncells--;
        memmove(&c->cell[j], &c->cell[j + 1], (size_t)(c->ncells - j) * sizeof(c->cell[0]));
        if (c->ncells == 0) remove_carrier(s, i);
        break;
    }

    int i = find_carrier(s, khz);
    bool added = i < 0;
    if (added) i = insert_carrier(s, khz);
    lte_sched_carrier_t *c = &s->carrier[i];
    // Elsewhere the sweep soon finds a carrier of that place: that must not hide that all of the
    // known ones went silent.
    if (added && !s->in_pass) c->young = LTE_SCHED_EMPTY_PASSES;
    int j = find_pci(c, pci);
    if (j < 0) {
        if (c->ncells == LTE_SCHED_PCIS) {   // the first one found makes room
            c->ncells--;
            memmove(&c->cell[0], &c->cell[1], (size_t)c->ncells * sizeof(c->cell[0]));
        }
        j = c->ncells++;
        c->cell[j].pci = (uint16_t)pci;
        c->cell[j].sent = false;
    }
    c->cell[j].cfo_hz = (uint16_t)off;
    c->cell[j].missed = 0;
    c->missed = 0;
    c->heard = true;
    if (!c->young) s->pass_heard = true;
    s->on_air = true;
    if (told) {                              // already sent from the other point
        c->cell[j].sent = true;
        return false;
    }
    c->cell[j].sent = true;
    s->sent++;
    return true;
}

int32_t lte_sched_done(lte_sched_t *s, lte_sched_step_t step, uint32_t dur_ms, int ncells,
                       uint32_t now_ms)
{
    int32_t scan = -1;
    if (step.kind == LTE_SCHED_RANGE) {
        if (ncells == 0) {   // a cell's details take far longer than the point itself
            uint32_t per = dur_ms / (uint32_t)((step.hi - step.lo) / 100 + 1);
            // Slower is believed at once, faster bit by bit.
            s->point_ms = per > s->point_ms ? per : (3u * s->point_ms + per) / 4u;
            if (s->point_ms == 0) s->point_ms = 1;
        }
        visited(s, (uint32_t)(step.hi - step.lo) / 100 + 1);
        s->cursor = step.hi + 100;
        advance(s);
    } else if (step.kind == LTE_SCHED_CARRIER) {
        int i = find_carrier(s, step.lo);
        if (i >= 0 && !s->carrier[i].heard && ++s->carrier[i].missed >= LTE_SCHED_DROP_PASSES) {
            remove_carrier(s, i);
        }
    } else if (step.kind == LTE_SCHED_PASS_END) {
        s->in_pass = false;
        s->pass_len_ms = now_ms - s->pass_start_ms;
        if (!s->pass_heard) s->on_air = false;
        for (int i = 0; i < s->n; i++) {
            if (s->carrier[i].young) s->carrier[i].young--;
        }
        if (!lte_sched_first_sweep(s)) {
            scan = (int32_t)s->sent;
            s->sent = 0;
            for (int i = 0; i < s->n; i++) {
                for (int j = 0; j < s->carrier[i].ncells; j++) s->carrier[i].cell[j].sent = false;
            }
            // Not one of the known carriers: we are somewhere else. Gone towers are not judged by a
            // list that is partly filled, so this is a first sweep again.
            if (s->pass_heard) s->empty_passes = 0;
            else if (s->empty_passes < LTE_SCHED_EMPTY_PASSES) s->empty_passes++;
            if (s->empty_passes >= LTE_SCHED_EMPTY_PASSES &&
                (uint32_t)(now_ms - s->sweep_ms) >= LTE_SCHED_RESWEEP_MS) {
                start_sweep(s, now_ms);
            }
        }
    }
    if (step.kind == LTE_SCHED_RANGE || lte_sched_first_sweep(s)) charge(s, dur_ms, now_ms);
    return scan;
}

bool lte_sched_xtal_due(const lte_sched_t *s, uint32_t now_ms)
{
    return !s->xtal_ok || (uint32_t)(now_ms - s->xtal_ms) >= LTE_SCHED_XTAL_MS;
}

void lte_sched_xtal_done(lte_sched_t *s, uint32_t now_ms)
{
    s->xtal_ok = true;
    s->xtal_ms = now_ms;
}

bool lte_sched_save(lte_sched_t *s, uint32_t now_ms, lte_sched_list_t *out)
{
    if (!s->on_air) return false;
    lte_sched_list_t list = { .region = s->region, .n = (uint32_t)s->n };
    for (int i = 0; i < s->n; i++) list.khz[i] = s->carrier[i].khz;
    if (memcmp(&list, &s->saved, sizeof(list)) == 0) return false;
    if (s->wrote && (uint32_t)(now_ms - s->saved_ms) < LTE_SCHED_SAVE_MS) return false;
    s->saved = list;
    s->saved_ms = now_ms;
    s->wrote = true;
    *out = list;
    return true;
}
