// lte_guard.c — Pure-C LTE rogue-base-station heuristic & macro-move anchor.

#include "lte_guard.h"

#include <math.h>
#include <string.h>

_Static_assert(sizeof(lte_baseline_rec_t) == 20, "stored in NVS: older blobs have this stride");

#define LTE_STRONG_MARGIN_X10   150   // +15.0 dB above the strongest reference cell
#define LTE_FOLLOW_MOVES_MIN    2
#define LTE_CELL_STALE_MS       (10u * 60u * 1000u)
#define LTE_FLAG_TTL_MS         (60u * 60u * 1000u)
#define LTE_P_START             32768u   // detection rate of a new reference cell: 0.5
#define LTE_P_CAP               62258u   // 0.95 as evidence: no single miss is proof
#define LTE_P_SLOWEST           8        // p weighs an update 1/(n+2) until that reaches 1/8
#define LTE_GONE_EVIDENCE       6.9f     // a run of misses this unlikely (0.1 %): the cell is gone
#define LTE_MOVE_EVIDENCE       21.0f    // rule A: evidence of all gone cells together
#define LTE_ELSEWHERE_EVIDENCE  2.5f     // rule B: nothing known in one scan
#define LTE_TAC_EVIDENCE        10.0f    // TAC check: how sure we are that we would have heard it
#define LTE_ONE_PLACE_FLAGS     (LTE_ANOM_STRONG_UNKNOWN | LTE_ANOM_TAC_MISMATCH)

void lte_init(lte_state_t *s)
{
    memset(s, 0, sizeof(*s));
}

// Evidence that one missing scan gives about a cell heard with probability p, which is also
// the cell's weight in the reference set.
static float miss_evidence(uint16_t p)
{
    return -logf(1.0f - (float)(p < LTE_P_CAP ? p : LTE_P_CAP) / 65536.0f);
}

static bool is_gone(unsigned missed, float weight)
{
    return missed >= 2 && (float)missed * weight >= LTE_GONE_EVIDENCE;
}

static void update_rate(lte_cell_rec_t *r, bool heard)
{
    if (r->n + 2 < LTE_P_SLOWEST) r->n++;
    int p = r->p + ((heard ? 65536 : 0) - r->p) / (r->n + 2);
    r->p = (uint16_t)p;
}

static void join_ref(lte_cell_rec_t *r)
{
    r->in_ref = true;
    r->p = LTE_P_START;
    r->n = 0;
    r->m = 0;
}

static void recompute_summary(lte_state_t *s)
{
    uint8_t mask = 0;
    int strongest = -1;
    for (int i = 0; i < s->ncells; i++) {
        if (s->cells[i].anom_flags) {
            mask |= s->cells[i].anom_flags;
            if (strongest < 0 || s->cells[i].sig_x10 > s->cells[strongest].sig_x10) {
                strongest = i;
            }
        }
    }
    s->active_anom_mask = mask;
    if (strongest >= 0) s->top_anom = s->cells[strongest];
    else          memset(&s->top_anom, 0, sizeof(s->top_anom));
}

// Keeps room for the cells around here: the baseline seen longest ago goes first.
static void trim_baseline(lte_state_t *s)
{
    for (;;) {
        int n = 0, old = -1;
        for (int i = 0; i < s->ncells; i++) {
            const lte_cell_rec_t *r = &s->cells[i];
            if (!r->baseline) continue;
            n++;
            if (old < 0 || (int32_t)(r->last_ms - s->cells[old].last_ms) < 0 ||
                (r->last_ms == s->cells[old].last_ms && r->sig_x10 < s->cells[old].sig_x10)) {
                old = i;
            }
        }
        if (n <= LTE_MAX_BASELINE) return;
        s->cells[old].baseline = false;
    }
}

void lte_begin_safe(lte_state_t *s, uint32_t now_ms, uint32_t dur_ms)
{
    s->learning = true;
    s->scan_learning = true;
    s->learn_until_ms = now_ms + dur_ms;
    for (int i = 0; i < s->ncells; i++) {
        if (s->cells[i].removed) continue;
        s->cells[i].baseline = true;
        s->cells[i].anom_flags = 0;
        s->cells[i].moves = 0;
    }
    trim_baseline(s);
    recompute_summary(s);
}

static void maybe_end_learning(lte_state_t *s, uint32_t now_ms)
{
    if (s->learning && (int32_t)(now_ms - s->learn_until_ms) >= 0) {
        s->learning = false;
    }
}

static int find_cell(const lte_state_t *s, const sentinel_cell_t *c)
{
    int no_mhz = -1;
    for (int i = 0; i < s->ncells; i++) {
        const lte_cell_rec_t *r = &s->cells[i];
        if (r->band != c->band || r->pci != c->pci) continue;
        if (r->mhz_x10 == c->mhz_x10) return i;
        if (r->mhz_x10 == 0 && (no_mhz < 0 || r->cell_id == c->cell_id)) no_mhz = i;
    }
    return no_mhz;
}

// Higher stays longer in a full table. Memories of cells that were never part of this place go
// first, then absent reference cells, which are the evidence of having left.
static int keep_rank(const lte_cell_rec_t *r)
{
    if (r->anom_flags) return 4;
    if (r->baseline) return 3;
    if (r->seen || r->seen_prev) return 2;
    return r->in_ref ? 1 : 0;
}

// A free slot, or the least worth keeping; NULL when the newcomer is worth less.
static lte_cell_rec_t *alloc_cell(lte_state_t *s, int16_t sig_x10)
{
    if (s->ncells < LTE_MAX_CELLS) return &s->cells[s->ncells++];
    int v = 0;
    for (int i = 1; i < s->ncells; i++) {
        const lte_cell_rec_t *r = &s->cells[i], *w = &s->cells[v];
        int a = keep_rank(r), b = keep_rank(w);
        // Among absent reference cells the least reliable one says the least.
        bool less = a == 1 ? r->p < w->p : r->sig_x10 < w->sig_x10;
        if (a < b || (a == b && less)) v = i;
    }
    int rank = s->learning ? 3 : 2;
    int worst = keep_rank(&s->cells[v]);
    if (worst > rank || (worst == rank && s->cells[v].sig_x10 >= sig_x10)) return NULL;
    return &s->cells[v];
}

void lte_ingest_cell(lte_state_t *s, const sentinel_cell_t *c, uint32_t now_ms)
{
    if (!s || !c) return;
    maybe_end_learning(s, now_ms);

    int idx = find_cell(s, c);
    lte_cell_rec_t *r = idx >= 0 ? &s->cells[idx] : alloc_cell(s, c->sig_db_x10);
    if (!r) return;
    if (idx >= 0 && !r->removed) {
        r->sig_x10 = (int16_t)(r->sig_x10 + (c->sig_db_x10 - r->sig_x10) / 4);
    } else {
        // A removed cell that returns is still the reference cell it was, with its rate and misses.
        lte_cell_rec_t was = {0};
        if (idx >= 0) was = *r;
        memset(r, 0, sizeof(*r));
        r->band     = c->band;
        r->pci      = c->pci;
        r->sig_x10  = c->sig_db_x10;
        r->is_new   = true;
        r->returned = idx >= 0;
        if (was.in_ref) {
            r->in_ref = true;
            r->p = was.p;
            r->n = was.n;
            r->m = was.m;
        }
    }

    // 0 = the S3 found the cell without its system information.
    if (c->plmn) r->plmn = c->plmn;
    if (c->tac) {
        if (r->tac && r->tac != c->tac) r->changed = true;
        r->tac = c->tac;
    }
    if (c->cell_id) {
        if (r->cell_id && r->cell_id != c->cell_id) r->changed = true;
        r->cell_id = c->cell_id;
    }
    r->mhz_x10   = c->mhz_x10;
    r->snr_x10   = c->snr_db_x10;
    r->width_mhz = c->width_mhz;
    r->last_ms   = now_ms;
    r->seen      = true;

    if (s->learning) {
        r->baseline = true;
        trim_baseline(s);
    }
}

static uint8_t raise_flags(lte_cell_rec_t *r, uint8_t flags, uint32_t now_ms)
{
    uint8_t fresh = (uint8_t)(flags & ~r->anom_flags);
    for (int b = 0; b < 3; b++) {
        if (fresh & (1u << b)) r->raised_ms[b] = now_ms;
    }
    r->anom_flags |= fresh;
    return fresh;
}

// Whether this place (baseline or reference) has a cell with this PLMN, and TAC unless 0.
static bool known_here(const lte_state_t *s, uint32_t plmn, uint16_t tac)
{
    for (int i = 0; i < s->ncells; i++) {
        const lte_cell_rec_t *r = &s->cells[i];
        if (r->is_new || !(r->baseline || r->in_ref)) continue;
        if ((!plmn || r->plmn == plmn) && (!tac || r->tac == tac)) return true;
    }
    return false;
}

uint8_t lte_on_scan_end(lte_state_t *s, uint32_t now_ms)
{
    if (!s) return 0;
    maybe_end_learning(s, now_ms);
    // The scan in which the window closed is still a learning scan: no cell of it may alarm.
    bool learning = s->scan_learning;
    s->scan_learning = s->learning;

    int nseen = 0, nref = 0, seen_ref = 0, prev_ref = 0, both_unknown = 0;
    float all = 0, gone_weight = 0, gone_evidence = 0;   // over the reference cells
    int16_t ref_sig = INT16_MIN;
    for (int i = 0; i < s->ncells; i++) {
        lte_cell_rec_t *r = &s->cells[i];
        for (int b = 0; b < 3; b++) {
            if ((r->anom_flags & (1u << b)) && (uint32_t)(now_ms - r->raised_ms[b]) >= LTE_FLAG_TTL_MS) {
                r->anom_flags &= (uint8_t)~(1u << b);
            }
        }
        nseen += r->seen;
        both_unknown += r->seen && r->seen_prev && !r->in_ref;
        if (!r->in_ref) continue;
        nref++;
        seen_ref += r->seen;
        prev_ref += r->seen_prev;
        float w = miss_evidence(r->p);
        all += w;
        unsigned missed = r->seen ? 0 : r->m + 1u;   // this scan included
        if (is_gone(missed, w)) {
            gone_weight += w;
            gone_evidence += (float)missed * w;
        }
        if (r->sig_x10 > ref_sig) ref_sig = r->sig_x10;
    }
    if (nseen == 0) {   // an empty scan says nothing about where we are
        recompute_summary(s);
        return 0;
    }

    // With no reference yet there is nothing to have moved from, or to compare with.
    bool judge = !learning && nref > 0;
    bool moved = judge &&
        ((gone_evidence >= LTE_MOVE_EVIDENCE && gone_weight >= all / 2) ||         // A: they stay away
         (nseen >= 2 && seen_ref == 0 && all >= LTE_ELSEWHERE_EVIDENCE) ||         // B
         (both_unknown >= 2 && seen_ref == 0 && prev_ref == 0));                   // C: weak towers only

    uint8_t newly = 0;
    int top = -1;
    for (int i = 0; i < s->ncells; i++) {
        lte_cell_rec_t *r = &s->cells[i];
        uint8_t flags = 0;
        // Survived a move: in the reference before it, and heard in the scan that moved or the next.
        bool survived = r->owed && r->seen;
        r->owed = false;
        if (moved) {
            r->anom_flags &= (uint8_t)~LTE_ONE_PLACE_FLAGS;
            if (!r->baseline && r->in_ref && !r->removed) {
                if (r->seen) survived = true;
                else         r->owed = true;
            }
        } else if (judge) {
            if (r->is_new && !r->baseline) {
                if (r->sig_x10 >= ref_sig + LTE_STRONG_MARGIN_X10) flags |= LTE_ANOM_STRONG_UNKNOWN;
                if (!r->returned && s->tac_evidence >= LTE_TAC_EVIDENCE && r->sig_x10 > ref_sig &&
                    r->plmn && r->tac &&
                    known_here(s, r->plmn, 0) && !known_here(s, r->plmn, r->tac)) {
                    flags |= LTE_ANOM_TAC_MISMATCH;
                }
            }
            if (r->changed) flags |= LTE_ANOM_TAC_MISMATCH;
        }
        if (survived) {
            if (r->moves < 0xFF) r->moves++;
            if (r->moves >= LTE_FOLLOW_MOVES_MIN) flags |= LTE_ANOM_FOLLOWING_CELL;
        }
        uint8_t fresh = raise_flags(r, flags, now_ms);
        if (fresh && (top < 0 || r->sig_x10 > s->cells[top].sig_x10)) top = i;
        newly |= fresh;
    }
    if (moved) s->macro_moved_pending = true;

    // Only now: the checks above compare with the reference as it was.
    for (int i = 0; i < s->ncells; i++) {
        lte_cell_rec_t *r = &s->cells[i];
        bool joins = !r->in_ref && r->seen && (!judge || r->seen_prev);
        if (moved) {
            r->in_ref = false;
            if (r->seen) join_ref(r);
        } else if (joins) {
            join_ref(r);
        } else if (r->in_ref && r->seen) {
            // It was around all along, so the scans that missed it count against its rate now.
            for (; r->m; r->m--) update_rate(r, false);
            update_rate(r, true);
        } else if (r->in_ref && r->m < UINT8_MAX) {
            r->m++;   // away, perhaps for good: its rate stays as it was
        }
    }
    // A cell stronger than all of these is heard at least as often as the strongest of them, so
    // each scan without it counts as much as a scan without that one. A gone cell says nothing.
    int strongest = -1;
    for (int i = 0; i < s->ncells; i++) {
        const lte_cell_rec_t *r = &s->cells[i];
        if (r->in_ref && !is_gone(r->m, miss_evidence(r->p)) &&
            (strongest < 0 || r->sig_x10 > s->cells[strongest].sig_x10)) {
            strongest = i;
        }
    }
    if (moved) s->tac_evidence = 0;
    if (strongest >= 0) s->tac_evidence += miss_evidence(s->cells[strongest].p);
    // Copied before stale cells are dropped, which reorders the table.
    lte_cell_rec_t raised = {0};
    if (top >= 0) raised = s->cells[top];

    for (int i = 0; i < s->ncells; ) {
        lte_cell_rec_t *r = &s->cells[i];
        if (!r->baseline && !r->seen && (uint32_t)(now_ms - r->last_ms) >= LTE_CELL_STALE_MS) {
            // Kept until a move: a reference cell still counts, or driving slowly would never add
            // up to a move, and a rare cell that returns is no first sighting for the TAC check.
            // A flagged cell leaves altogether: it is no measure for this place.
            if (r->anom_flags || (moved && !r->in_ref)) {
                *r = s->cells[--s->ncells];
                continue;
            }
            r->removed = true;
            r->moves = 0;
        }
        r->seen_prev = r->seen;
        r->seen = r->is_new = r->changed = false;
        i++;
    }
    recompute_summary(s);
    if (top >= 0) s->top_anom = raised;   // report the cell that raised, not just the strongest
    return newly;
}

bool lte_take_macro_move(lte_state_t *s)
{
    if (!s || !s->macro_moved_pending) return false;
    s->macro_moved_pending = false;
    return true;
}

bool lte_has_anomaly(const lte_state_t *s)
{
    return s && s->active_anom_mask != 0;
}

int lte_get_cells(const lte_state_t *s, lte_cell_rec_t *out, int max)
{
    if (!s || !out || max <= 0) return 0;
    int n = 0;
    bool used[LTE_MAX_CELLS] = {0};
    while (n < max) {
        int best = -1;
        for (int i = 0; i < s->ncells; i++) {
            if (used[i] || s->cells[i].removed) continue;
            if (best < 0 || s->cells[i].sig_x10 > s->cells[best].sig_x10) {
                best = i;
            }
        }
        if (best < 0) break;
        used[best] = true;
        out[n++] = s->cells[best];
    }
    return n;
}

int lte_export_baseline(const lte_state_t *s, lte_baseline_rec_t *out, int max)
{
    if (!s || !out || max <= 0) return 0;
    int n = 0;
    for (int i = 0; i < s->ncells && n < max; i++) {
        if (!s->cells[i].baseline) continue;
        out[n].band    = s->cells[i].band;
        out[n].pci     = s->cells[i].pci;
        out[n].tac     = s->cells[i].tac;
        out[n].plmn    = s->cells[i].plmn;
        out[n].cell_id = s->cells[i].cell_id;
        out[n].sig_x10 = s->cells[i].sig_x10;
        out[n].mhz_x10 = s->cells[i].mhz_x10;
        n++;
    }
    return n;
}

void lte_import_baseline(lte_state_t *s, const lte_baseline_rec_t *in, int count, uint32_t now_ms)
{
    if (!s || !in || count <= 0) return;
    for (int i = 0; i < count && s->ncells < LTE_MAX_CELLS; i++) {
        lte_cell_rec_t *r = &s->cells[s->ncells++];
        memset(r, 0, sizeof(*r));
        r->band     = in[i].band;
        r->pci      = in[i].pci;
        r->tac      = in[i].tac;
        r->plmn     = in[i].plmn;
        r->cell_id  = in[i].cell_id;
        r->sig_x10  = in[i].sig_x10;
        r->mhz_x10  = in[i].mhz_x10;
        r->last_ms  = now_ms;
        r->baseline = true;
        join_ref(r);
    }
    trim_baseline(s);
}
