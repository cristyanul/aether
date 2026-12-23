// lte_sched.c — See lte_sched.h.

#include "lte_sched.h"

#include <stddef.h>
#include <string.h>

// Operators use the same few carriers in a whole country, so a scan of those is short and what is
// left of the time goes to the rest of the raster.
#define FAST_PCT        50u         // LTE's share while there is nothing to go by
#define SWEEP_PCT       15u         // the background sweep's share after that
#define CATCHUP_MS      500u        // lateness of the caller's loop that a later piece makes up
#define POINT_MS_START  150u        // vendor figure, replaced by the measured time
#define SPEC_EARLY_MS   1000u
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

// Moves the sweep on to a point that is not a known carrier. A band has far more points than that.
static void advance(lte_sched_t *s)
{
    for (;;) {
        if (s->cursor > s->ranges[s->range][1]) {
            if (++s->range == s->nranges) {
                s->range = 0;
                s->swept = true;
            }
            s->cursor = s->ranges[s->range][0];
        } else if (find_carrier(s, s->cursor) >= 0) {
            s->cursor += 100;
        } else {
            return;
        }
    }
}

static bool fast(const lte_sched_t *s)
{
    return s->n == 0 || (!s->swept && s->began_empty);
}

static void charge(lte_sched_t *s, uint32_t dur_ms, uint32_t now_ms)
{
    uint32_t earliest = now_ms - dur_ms - CATCHUP_MS;
    if (due(earliest, s->piece_due_ms)) s->piece_due_ms = earliest;
    s->piece_due_ms += dur_ms * 100u / (fast(s) ? FAST_PCT : SWEEP_PCT);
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
    s->pass_due_ms = s->n ? now_ms : now_ms + LTE_SCHED_PASS_MS;
}

void lte_sched_region(lte_sched_t *s, uint32_t region, const int32_t (*ranges)[2], int nranges,
                      uint32_t now_ms)
{
    lte_sched_list_t saved = s->saved;
    uint32_t saved_ms = s->saved_ms;
    bool wrote = s->wrote;
    lte_sched_boot(s, region, ranges, nranges, NULL, now_ms);
    s->saved = saved;
    s->saved_ms = saved_ms;
    s->wrote = wrote;
}

void lte_sched_scan_now(lte_sched_t *s)
{
    s->scan_asked = true;
}

lte_sched_step_t lte_sched_next(lte_sched_t *s, uint32_t now_ms)
{
    lte_sched_step_t step = { LTE_SCHED_IDLE, 0, 0 };
    if (!s->in_pass && (s->scan_asked || due(now_ms, s->pass_due_ms))) {
        s->in_pass = true;
        s->pass_due_ms = now_ms + LTE_SCHED_PASS_MS;
        for (int i = 0; i < s->n; i++) s->carrier[i].visit = true;
    }
    s->scan_asked = false;

    if (s->in_pass) {
        step.kind = LTE_SCHED_PASS_END;
        for (int i = 0; i < s->n; i++) {
            lte_sched_carrier_t *c = &s->carrier[i];
            if (!c->visit) continue;
            c->visit = false;
            c->heard = false;
            step.kind = LTE_SCHED_CARRIER;
            step.lo = step.hi = c->khz;
            break;
        }
    } else if (due(now_ms, s->piece_due_ms)) {
        advance(s);
        uint32_t points = LTE_SCHED_PIECE_MS / s->point_ms;
        if (points > LTE_SCHED_PIECE_POINTS) points = LTE_SCHED_PIECE_POINTS;
        step.kind = LTE_SCHED_RANGE;
        step.lo = step.hi = s->cursor;
        while (points-- > 1 && step.hi + 100 <= s->ranges[s->range][1] && find_carrier(s, step.hi + 100) < 0) {
            step.hi += 100;
        }
    }
    return step;
}

bool lte_sched_spec_first(const lte_sched_t *s, lte_sched_step_t step, uint32_t spec_age_ms)
{
    // A carrier, the crystal or a first cell can take seconds: the report then goes out early rather
    // than late. A piece of a settled sweep is short.
    return (step.kind != LTE_SCHED_RANGE || fast(s)) && spec_age_ms >= SPEC_EARLY_MS;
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
        if (off >= c->cell[j].cfo_hz && !c->missed) return false;   // unless that one went silent
        told = c->cell[j].sent;
        c->ncells--;
        memmove(&c->cell[j], &c->cell[j + 1], (size_t)(c->ncells - j) * sizeof(c->cell[0]));
        if (c->ncells == 0) remove_carrier(s, i);
        break;
    }

    int i = find_carrier(s, khz);
    if (i < 0) i = insert_carrier(s, khz);
    lte_sched_carrier_t *c = &s->carrier[i];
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
    c->missed = 0;
    c->heard = true;
    if (told) {                              // already sent from the other point
        c->cell[j].sent = true;
        return false;
    }
    c->cell[j].sent = true;
    s->sent++;
    return true;
}

uint32_t lte_sched_done(lte_sched_t *s, lte_sched_step_t step, uint32_t dur_ms, int ncells,
                        uint32_t now_ms)
{
    uint32_t sent = 0;
    if (step.kind == LTE_SCHED_RANGE) {
        if (ncells == 0) {   // a cell's details take far longer than the point itself
            uint32_t per = dur_ms / (uint32_t)((step.hi - step.lo) / 100 + 1);
            // Slower is believed at once, faster bit by bit.
            s->point_ms = per > s->point_ms ? per : (3u * s->point_ms + per) / 4u;
            if (s->point_ms == 0) s->point_ms = 1;
        }
        s->cursor = step.hi + 100;
        advance(s);
    } else if (step.kind == LTE_SCHED_CARRIER) {
        int i = find_carrier(s, step.lo);
        if (i >= 0 && !s->carrier[i].heard && ++s->carrier[i].missed >= LTE_SCHED_DROP_PASSES) {
            remove_carrier(s, i);
        }
    } else if (step.kind == LTE_SCHED_PASS_END) {
        sent = s->sent;
        s->sent = 0;
        for (int i = 0; i < s->n; i++) {
            for (int j = 0; j < s->carrier[i].ncells; j++) s->carrier[i].cell[j].sent = false;
        }
        s->in_pass = false;
    }
    if (step.kind == LTE_SCHED_RANGE || fast(s)) charge(s, dur_ms, now_ms);
    return sent;
}

bool lte_sched_save(lte_sched_t *s, uint32_t now_ms, lte_sched_list_t *out)
{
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
