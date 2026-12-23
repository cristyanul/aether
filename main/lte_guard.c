// lte_guard.c — Pure-C LTE rogue-base-station heuristic & macro-move anchor.

#include "lte_guard.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

_Static_assert(sizeof(lte_baseline_rec_t) == 20, "stored in NVS: older blobs have this stride");

#define LTE_STRONG_MARGIN_X10   150   // +15.0 dB above the strongest reference cell
#define LTE_FOLLOW_MOVES_MIN    2
// With few towers in view they are far apart, and one heard across two moves is nothing unusual.
#define LTE_FOLLOW_MOVES_FEW    4
// Cells in view besides the one judged: many from 7, few again below 6. In between nothing changes,
// so one odd scan cannot switch the rule to and fro. Starts as few.
#define LTE_MANY_FROM           7
#define LTE_FEW_BELOW           6
// Scans after a move before rules B and C overlook a follower. Sooner, one tower that is still in
// reach of a reference only a scan or two old would be credited with a second move.
#define LTE_TOLERATE_SCANS      4
#define LTE_QUIET_SCANS         5        // after a move, before a cell can be called strange again
#define LTE_RECENT_SCANS        20       // towers gone longer than this no longer say we are moving
#define LTE_SHORT_SCANS         3        // incomplete in a row: a report that just never arrives
#define LTE_LEARN_MAX_MS        3600000u // a learning window that no SCAN ended
#define LTE_SUSPECT_SAVE_MS     600000u  // the suspects are written at most this often
#define LTE_REPEAT_MS           (6u * 60u * 60u * 1000u)   // before one cell alarms again
#define LTE_LOUDER_X10          120     // over what was reported: it alarms again at once
// A first cell on a frequency where none was heard here is a first look at a carrier, not a new
// tower, until the S3 has been once over the raster since the place began. In sixteenths: whole ones are
// reported, so 16 more may be a little less than one circle. Without that report: after this many scans.
#define LTE_FULL_CIRCLE         17
#define LTE_FIRST_LOOK_SCANS    20
#define LTE_SAME_CARRIER_X10    3        // 300 kHz: as far apart as the S3 takes two points for one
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

// In the reference and still expected to be heard here.
static bool is_live(const lte_state_t *s, const lte_cell_rec_t *r)
{
    // Named: the identity on record was decoded here, not only the PCI it shares with others.
    return r->in_ref && (r->named || r->decoded) && !r->removed && !s->unconfirmed &&
           !is_gone(r->m, miss_evidence(r->p));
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

static lte_baseline_rec_t stored_form(const lte_cell_rec_t *r)
{
    return (lte_baseline_rec_t){ .band = r->band, .pci = r->pci, .tac = r->tac, .plmn = r->plmn,
                                 .cell_id = r->cell_id, .sig_x10 = r->sig_x10, .mhz_x10 = r->mhz_x10 };
}

static bool differs(uint32_t a, uint32_t b) { return a && b && a != b; }

// Carrier and PCI, and identity where both know it.
static bool same_cell(const lte_baseline_rec_t *x, const lte_cell_rec_t *r)
{
    return x->band == r->band && x->pci == r->pci && x->mhz_x10 == r->mhz_x10 &&
           !differs(x->cell_id, r->cell_id) && !differs(x->tac, r->tac) && !differs(x->plmn, r->plmn);
}

static bool is_suspect(const lte_state_t *s, const lte_cell_rec_t *r)
{
    for (int i = 0; i < s->nsuspects; i++) {
        if (same_cell(&s->suspect[i], r)) return true;
    }
    return false;
}

static void add_suspect(lte_state_t *s, const lte_cell_rec_t *r)
{
    if (is_suspect(s, r)) return;
    if (s->nsuspects < LTE_MAX_SUSPECTS) s->nsuspects++;
    else memmove(&s->suspect[0], &s->suspect[1], (LTE_MAX_SUSPECTS - 1) * sizeof(s->suspect[0]));
    s->suspect[s->nsuspects - 1] = stored_form(r);
    s->suspects_dirty = true;
}

static lte_told_t *find_told(lte_state_t *s, const lte_cell_rec_t *r)
{
    for (int i = 0; i < s->ntold; i++) {
        if (same_cell(&s->told[i].cell, r)) return &s->told[i];
    }
    return NULL;
}

// What of `fresh` is news. A tower heard now and then is forgotten in between and judged anew each time:
// its flags show again, but for STRONG and TAC it alarms once per LTE_REPEAT_MS. Another transmitter may
// use the same carrier and PCI, so one far stronger than what was reported alarms.
static uint8_t not_told(lte_state_t *s, const lte_cell_rec_t *r, uint8_t fresh)
{
    const lte_told_t *t = find_told(s, r);
    if (!t || r->sig_x10 >= t->cell.sig_x10 + LTE_LOUDER_X10) return fresh;
    return fresh & (uint8_t)~LTE_ONE_PLACE_FLAGS;
}

// Only for the cell an alarm names: another one flagged with it has not been reported.
static void remember_told(lte_state_t *s, const lte_cell_rec_t *r, uint32_t now_ms)
{
    lte_told_t *t = find_told(s, r);
    if (!t) {
        if (s->ntold == LTE_MAX_TOLD) {
            memmove(&s->told[0], &s->told[1], (LTE_MAX_TOLD - 1) * sizeof(s->told[0]));
            s->ntold--;
        }
        t = &s->told[s->ntold++];
    }
    *t = (lte_told_t){ stored_form(r), now_ms };
}

static int baseline_count(const lte_state_t *s)
{
    int n = 0;
    for (int i = 0; i < s->ncells; i++) n += s->cells[i].baseline;
    return n;
}

// Keeps room for the cells around here: those gone from it or never heard go first, the longest unseen
// before the others, then the weakest.
static void trim_baseline(lte_state_t *s)
{
    for (;;) {
        int n = 0, old = -1;
        bool old_here = false;
        for (int i = 0; i < s->ncells; i++) {
            const lte_cell_rec_t *r = &s->cells[i];
            if (!r->baseline) continue;
            n++;
            // n: a loaded cell joins the reference unheard.
            bool here = r->seen || (r->in_ref && r->n && !is_gone(r->m, miss_evidence(r->p)));
            bool older = old >= 0 && (int32_t)(r->last_ms - s->cells[old].last_ms) < 0;
            if (old < 0 || (here != old_here ? old_here
                            : here && r->sig_x10 != s->cells[old].sig_x10 ? r->sig_x10 < s->cells[old].sig_x10
                            : older)) {
                old = i;
                old_here = here;
            }
        }
        if (n <= LTE_MAX_BASELINE) return;
        s->cells[old].baseline = false;
    }
}

void lte_scan_progress(lte_state_t *s, uint16_t progress)
{
    s->circle_was = s->circle;
    uint16_t on = (uint16_t)(progress - s->progress);
    // Backwards means the S3 rebooted: nothing to add.
    if (s->has_progress && on < 0x8000) {
        s->circle = (uint8_t)(on < LTE_FULL_CIRCLE - s->circle ? s->circle + on : LTE_FULL_CIRCLE);
    }
    s->progress = progress;
    s->has_progress = true;
}

void lte_begin_safe(lte_state_t *s, uint32_t now_ms, uint32_t dur_ms)
{
    s->learning = true;
    s->scan_learning = true;
    s->learn_until_ms = now_ms + dur_ms;
    s->learn_max_ms = now_ms + LTE_LEARN_MAX_MS;
    s->learn_scanned = false;
    // Pressed before the stored baseline was found here: it is another place's, as far as is known.
    if (!s->at_home) s->stored = false;
    if (s->nsuspects) s->suspects_dirty = true;
    s->nsuspects = s->ntold = 0;
    for (int i = 0; i < s->ncells; i++) {
        if (s->cells[i].removed) continue;
        s->cells[i].baseline = true;
        s->cells[i].anom_flags = 0;
        s->cells[i].moves = 0;
        s->cells[i].tac_pending = false;
        s->cells[i].held = 0;
    }
    s->unconfirmed = false;
    trim_baseline(s);
    recompute_summary(s);
}

static void maybe_end_learning(lte_state_t *s, uint32_t now_ms)
{
    // The S3's first sweep outlasts the window, so its end is waited for.
    if (s->learning && (int32_t)(now_ms - s->learn_until_ms) >= 0 &&
        (s->learn_scanned || (int32_t)(now_ms - s->learn_max_ms) >= 0)) {
        s->learning = false;
    }
}

// The record this report belongs to, or -1. A tower keeps its PLMN + cell_id when it changes
// PCI or frequency; another tower that reuses a PCI must not take a record over. A stored tower
// never moves this way: a cell that copies its identity is then a cell of its own, and judged.
static int find_cell(const lte_state_t *s, const sentinel_cell_t *c)
{
    int best = -1, best_rank = 0;
    for (int i = 0; i < s->ncells; i++) {
        const lte_cell_rec_t *r = &s->cells[i];
        bool here = r->band == c->band && r->pci == c->pci && (r->mhz_x10 == c->mhz_x10 || !r->mhz_x10);
        bool same = c->plmn && c->cell_id && r->plmn == c->plmn && r->cell_id == c->cell_id &&
                    !differs(r->tac, c->tac);
        bool clash = differs(r->cell_id, c->cell_id) || differs(r->tac, c->tac) || differs(r->plmn, c->plmn);
        int rank = 0;
        if (here && same)           rank = 5;
        else if (same && !r->seen && !r->baseline) rank = 4;   // heard in this scan already: two towers, two records
        else if (here && !clash)    rank = r->in_ref ? 3 : 2;
        // The one tower expected here says something else about itself: that is for the TAC check.
        else if (here && is_live(s, r)) rank = 1;
        if (!rank) continue;
        rank = rank * 2 + (r->mhz_x10 == c->mhz_x10);
        if (rank > best_rank ||
            (rank == best_rank && (int32_t)(r->last_ms - s->cells[best].last_ms) > 0)) {
            best = i;
            best_rank = rank;
        }
    }
    return best;
}

// Which record a full table gives up first, lowest first; -1 = never.
static int drop_rank(const lte_cell_rec_t *r)
{
    if (r->anom_flags || r->seen) return -1;
    if (r->in_ref) return 2;            // absent reference cells are the evidence of having left
    return r->baseline ? 1 : 0;         // 0: never part of this place
}

// A free slot, or the record least worth keeping; NULL when all are flagged or of this scan.
static lte_cell_rec_t *alloc_cell(lte_state_t *s)
{
    if (s->ncells < LTE_MAX_CELLS) return &s->cells[s->ncells++];
    int v = -1, worst = 3;
    for (int i = 0; i < s->ncells; i++) {
        const lte_cell_rec_t *r = &s->cells[i];
        int rank = drop_rank(r);
        if (rank < 0 || rank > worst) continue;
        // Among absent reference cells the least reliable one says the least; else the oldest goes.
        if (rank < worst || (rank == 2 ? r->p < s->cells[v].p
                                       : (int32_t)(r->last_ms - s->cells[v].last_ms) < 0)) {
            v = i;
            worst = rank;
        }
    }
    return v < 0 ? NULL : &s->cells[v];
}

void lte_ingest_cell(lte_state_t *s, const sentinel_cell_t *c, uint32_t now_ms)
{
    if (!s || !c) return;
    maybe_end_learning(s, now_ms);
    if (s->frames < UINT16_MAX) s->frames++;

    int idx = find_cell(s, c);
    lte_cell_rec_t *r = idx >= 0 ? &s->cells[idx] : alloc_cell(s);
    if (!r) return;
    if (idx < 0) {
        memset(r, 0, sizeof(*r));
        r->sig_x10 = c->sig_db_x10;
        r->is_new  = true;
    } else if (r->removed) {
        // Back again: still the cell it was, with its identity, rate and misses.
        r->removed  = false;
        r->returned = true;
        r->is_new   = true;
        r->sig_x10  = c->sig_db_x10;
    } else {
        r->sig_x10 = (int16_t)(r->sig_x10 + (c->sig_db_x10 - r->sig_x10) / 4);
    }

    // Same identity on another PCI or frequency: the tower changed, or this is a copy. The
    // average so far was the other one's.
    if (idx >= 0 && r->mhz_x10 && (r->pci != c->pci || r->mhz_x10 != c->mhz_x10)) {
        r->hopped  = true;
        r->sig_x10 = c->sig_db_x10;
    }

    uint32_t was_id = idx >= 0 ? r->cell_id : 0;
    // 0 = the S3 found the cell without its system information.
    if (c->plmn) r->plmn = c->plmn;
    if (c->tac) {
        if (r->tac && r->tac != c->tac) r->changed = true;
        r->tac = c->tac;
    }
    if (c->cell_id) {
        if (r->cell_id && r->cell_id != c->cell_id) r->changed = true;
        r->cell_id = c->cell_id;
        r->decoded = true;
    }
    r->band      = c->band;
    r->pci       = c->pci;
    r->mhz_x10   = c->mhz_x10;
    r->snr_x10   = c->snr_db_x10;
    r->width_mhz = c->width_mhz;
    r->last_ms   = now_ms;
    r->seen      = true;
    // Only a stored cell is baseline here: its cell_id says we are where it was stored. Another place
    // may reuse a PCI, so by that alone it takes two, at the scan end; with one stored, that one has to do.
    if (s->unconfirmed && r->baseline &&
        ((c->cell_id && was_id == c->cell_id) ||
         (baseline_count(s) < 2 && (!r->cell_id || r->cell_id == c->cell_id)))) {
        s->unconfirmed = false;
    }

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
static bool known_here(const lte_state_t *s, const lte_cell_rec_t *but, uint32_t plmn, uint16_t tac)
{
    for (int i = 0; i < s->ncells; i++) {
        const lte_cell_rec_t *r = &s->cells[i];
        if (r == but || r->is_new || !(r->baseline || r->in_ref)) continue;
        if ((!plmn || r->plmn == plmn) && (!tac || r->tac == tac)) return true;
    }
    return false;
}

// Whether another cell of this place, gone ones included, was heard on this frequency.
static bool carrier_heard(const lte_state_t *s, const lte_cell_rec_t *but)
{
    for (int i = 0; i < s->ncells; i++) {
        const lte_cell_rec_t *r = &s->cells[i];
        if (r == but || !(r->in_ref || r->sighted) || !r->mhz_x10) continue;
        if (abs(r->mhz_x10 - but->mhz_x10) <= LTE_SAME_CARRIER_X10) return true;
    }
    return false;
}

static void expire_old(lte_state_t *s, uint32_t now_ms)
{
    for (int i = 0; i < s->ncells; i++) {
        lte_cell_rec_t *r = &s->cells[i];
        for (int b = 0; b < 3; b++) {
            if ((r->anom_flags & (1u << b)) && (uint32_t)(now_ms - r->raised_ms[b]) >= LTE_FLAG_TTL_MS) {
                r->anom_flags &= (uint8_t)~(1u << b);
            }
        }
    }
    // Dropped, not only passed over: the clock wraps after 49.7 days and would make an old one look new.
    int n = 0;
    for (int i = 0; i < s->ntold; i++) {
        if ((uint32_t)(now_ms - s->told[i].ms) < LTE_REPEAT_MS) s->told[n++] = s->told[i];
    }
    s->ntold = (uint8_t)n;
}

void lte_expire(lte_state_t *s, uint32_t now_ms)
{
    if (!s) return;
    expire_old(s, now_ms);
    recompute_summary(s);
}

void lte_new_region(lte_state_t *s)
{
    if (!s) return;
    for (int i = 0; i < s->ncells; ) {
        lte_cell_rec_t *r = &s->cells[i];
        if (!r->baseline) {
            *r = s->cells[--s->ncells];
            continue;
        }
        r->in_ref = r->sighted = r->seen = r->seen_prev = r->owed = false;
        r->tac_pending = r->is_new = r->changed = r->named = r->decoded = r->hopped = false;
        r->held = 0;
        r->m = 0;
        i++;
    }
    // Two: the S3 may still be finishing a scan of the old bands.
    s->settling = 2;
    s->unconfirmed = false;   // stored cells on the old bands cannot confirm anything about these
    s->stored = s->at_home = false;
    s->ntold = 0;
    s->circle = 0;
    s->tac_evidence = 0;
    s->macro_moved_pending = false;
    recompute_summary(s);
}

uint8_t lte_on_scan_end(lte_state_t *s, uint16_t ncells, uint32_t now_ms)
{
    if (!s) return 0;
    if (s->frames) s->learn_scanned = true;   // not SCAN,0; first, so a waiting window ends with this scan
    maybe_end_learning(s, now_ms);
    // The scan in which the window closed is still a learning scan: no cell of it may alarm.
    bool learning = s->scan_learning;
    s->scan_learning = s->learning;
    // With frames lost, a cell that was not received may well have been heard.
    bool whole = s->frames >= ncells;
    bool complete = whole || s->short_scans >= LTE_SHORT_SCANS;
    if (whole)                                 s->short_scans = 0;
    else if (s->short_scans < LTE_SHORT_SCANS) s->short_scans++;
    s->frames = 0;
    expire_old(s, now_ms);

    int nseen = 0, nref = 0, strangers = 0, both_unknown = 0;
    int stored = 0, stored_seen = 0;        // all baseline cells; those of them heard now
    int base_seen = 0, base_recent = 0;     // baseline reference cells heard now; now or before
    int other_seen = 0, other_recent = 0;   // the same for the other reference cells
    float all = 0, gone_weight = 0, gone_evidence = 0;   // over the reference cells
    float fresh_gone = 0;   // of those, gone only lately
    float mate = 0;   // weight of the heaviest non-baseline reference cell heard now
    int16_t ref_sig = INT16_MIN, any_sig = INT16_MIN;
    for (int i = 0; i < s->ncells; i++) {
        lte_cell_rec_t *r = &s->cells[i];
        nseen += r->seen;
        strangers += r->seen && !r->in_ref;
        both_unknown += r->seen && r->seen_prev && !r->in_ref;
        stored += r->baseline;
        stored_seen += r->baseline && r->seen;
        if (!r->in_ref) continue;
        nref++;
        if (r->baseline) {
            base_seen += r->seen;
            base_recent += r->seen || r->seen_prev;
        } else {
            other_seen += r->seen;
            other_recent += r->seen || r->seen_prev;
        }
        float w = miss_evidence(r->p);
        all += w;
        if (r->seen && !r->baseline && w > mate) mate = w;
        unsigned missed = r->seen ? 0 : r->m + (complete ? 1u : 0u);   // this scan included
        if (is_gone(missed, w)) {
            gone_weight += w;
            gone_evidence += (float)missed * w;
            // Lately: it was not yet gone that many scans ago.
            if (missed <= LTE_RECENT_SCANS || !is_gone(missed - LTE_RECENT_SCANS, w)) fresh_gone += w;
        }
        // A flagged cell or a suspect is no measure for the next one, unless the baseline has it.
        if (!r->hopped && (r->baseline || !(r->anom_flags || is_suspect(s, r) || find_told(s, r))) && r->sig_x10 > ref_sig) {
            ref_sig = r->sig_x10;
        }
        if (!r->hopped && r->sig_x10 > any_sig) any_sig = r->sig_x10;
    }
    bool no_ref = ref_sig == INT16_MIN;
    if (no_ref) ref_sig = any_sig;   // only flagged ones left: better than no measure
    if (nseen == 0) {   // an empty scan says nothing about where we are
        recompute_summary(s);
        return 0;
    }
    // Two stored cells in one scan, by frequency and PCI alone: SIB1 may never be decoded.
    // Or one, when that is all a whole circle over the raster left: the others may be gone for good.
    if (base_seen >= 2 || (base_seen && s->circle_was >= LTE_FULL_CIRCLE)) s->unconfirmed = false;
    // Home, not a place that shares a few PCIs with it: three stored cells or more, and half of them here.
    if (s->stored && stored >= 3 && stored_seen * 2 >= stored) s->at_home = true;
    if (s->quiet) s->quiet--;
    if (complete) {
        s->view = s->view > 0 ? s->view + ((float)nseen - s->view) / 8 : (float)nseen;
        if (s->view - 1 >= LTE_MANY_FROM)     s->many_in_view = true;
        else if (s->view - 1 < LTE_FEW_BELOW) s->many_in_view = false;
    }

    // With no reference yet there is nothing to have moved from, or to compare with.
    bool judge = !learning && nref > 0 && !s->settling;
    if (s->since_move < UINT8_MAX) s->since_move++;
    // Each rule lets one non-baseline reference cell still be heard: it may be following us.
    int spare = s->since_move >= LTE_TOLERATE_SCANS ? 1 : 0;
    bool moved = judge && complete &&
        ((gone_evidence >= LTE_MOVE_EVIDENCE && gone_weight >= (all - (spare ? mate : 0)) / 2) ||                 // A: they stay away
         (strangers >= 2 && !base_seen && other_seen <= spare && all >= LTE_ELSEWHERE_EVIDENCE) ||   // B
         (both_unknown >= 2 && !base_recent && other_recent <= spare));                        // C: weak towers only
    // While towers are dropping out we may be on the way somewhere: nothing new is strange then.
    bool strange = judge && !s->unconfirmed && !s->quiet;
    bool newcomers = strange && (fresh_gone == 0 || fresh_gone < all / 4);

    // Whether a tower on a frequency not heard here can be told from one that was there all along: the
    // stored baseline says so at home, elsewhere one full circle over the raster does. What remains: at
    // a new place, a fake already on the air at the first look, on a frequency nobody else uses there,
    // is taken as part of the place.
    // At home a stored tower that was missed while learning gets two scans to show up. The scan that
    // completes the circle may itself hold what the sweep found last, so it is not judged yet.
    bool looked = (s->at_home && s->since_move > 2) ||
                  (s->has_progress ? s->circle_was >= LTE_FULL_CIRCLE : s->since_move >= LTE_FIRST_LOOK_SCANS);

    int need = s->many_in_view ? LTE_FOLLOW_MOVES_MIN : LTE_FOLLOW_MOVES_FEW;

    uint8_t newly = 0, top_fresh = 0;
    int top = -1;
    for (int i = 0; i < s->ncells; i++) {
        lte_cell_rec_t *r = &s->cells[i];
        uint8_t flags = 0;
        // Survived a move: in the reference before it, and heard in the scan that moved or the next.
        bool survived = r->owed && r->seen;
        if (survived) r->sighted = true;   // it has proved itself: into the new reference at once
        if (complete || r->seen) r->owed = false;
        // Driving brings cells into reach all the time: a first sighting counts once it is heard
        // again at the same place, whichever scan that is.
        if (!moved && r->seen) flags |= r->held;
        if (r->seen) r->held = 0;
        if (moved) {
            r->anom_flags &= (uint8_t)~LTE_ONE_PLACE_FLAGS;
            r->tac_pending = false;
            r->held = 0;
            if (!r->baseline && r->in_ref && !r->removed) {
                if (r->seen) survived = true;
                else         r->owed = true;
            }
        } else if (newcomers) {
            // A returning cell was heard here on its own frequency. A suspect was flagged here before
            // the restart: it is judged until it is, whatever a first look would excuse.
            bool sus = s->stored && !r->baseline && is_suspect(s, r);
            if ((r->is_new || (sus && r->seen && !r->in_ref && !r->anom_flags)) && !r->baseline &&
                (sus || r->returned || looked || carrier_heard(s, r))) {
                if (ref_sig > INT16_MIN && r->sig_x10 >= ref_sig + LTE_STRONG_MARGIN_X10) {
                    r->held |= LTE_ANOM_STRONG_UNKNOWN;
                }
                if (sus || (!r->returned && s->tac_evidence >= LTE_TAC_EVIDENCE && (no_ref || r->sig_x10 > ref_sig))) {
                    r->tac_pending = true;
                }
            }
            // Changed, it is judged for strength as a new one is, if others are left to compare.
            if (r->hopped && ref_sig > INT16_MIN && r->sig_x10 >= ref_sig + LTE_STRONG_MARGIN_X10) {
                r->held |= LTE_ANOM_STRONG_UNKNOWN;
            }
            if (r->tac_pending && r->plmn && r->tac) {
                r->tac_pending = false;
                if (known_here(s, r, r->plmn, 0) && !known_here(s, r, r->plmn, r->tac)) {
                    if (r->is_new) r->held |= LTE_ANOM_TAC_MISMATCH;
                    else           flags |= LTE_ANOM_TAC_MISMATCH;   // decoded later: heard twice
                }
            }
        }
        if (strange && !moved && r->changed) flags |= LTE_ANOM_TAC_MISMATCH;
        if (survived) {
            if (r->moves < 0xFF) r->moves++;
            if (r->moves >= need) flags |= LTE_ANOM_FOLLOWING_CELL;
        }
        uint8_t fresh = raise_flags(r, flags, now_ms);
        // Two stored cells in this scan say we are where the baseline was stored.
        if ((fresh & LTE_ONE_PLACE_FLAGS) && base_seen >= 2) add_suspect(s, r);
        fresh = not_told(s, r, fresh);
        if (fresh && (top < 0 || r->sig_x10 > s->cells[top].sig_x10)) {
            top = i;
            top_fresh = fresh;
        }
        newly |= fresh;
    }
    if (moved) {
        s->macro_moved_pending = true;
        s->unconfirmed = false;
        s->stored = s->at_home = false;
        s->ntold = 0;
        s->quiet = LTE_QUIET_SCANS;
    }

    // Only now: the checks above compare with the reference as it was.
    bool restart = moved || s->settling;
    if (restart) s->since_move = s->circle = 0;
    for (int i = 0; i < s->ncells; i++) {
        lte_cell_rec_t *r = &s->cells[i];
        if (restart) {
            r->in_ref = r->sighted = r->named = false;
            r->m = 0;
            if (r->seen) join_ref(r);
        } else if (!r->in_ref && r->seen) {
            // A suspect does not become part of the place in a scan that could not judge it.
            if (!newcomers && s->stored && !r->baseline && is_suspect(s, r)) continue;
            if (judge && !r->sighted) {   // the second sighting here makes it part of the place
                r->sighted = true;
                r->m = 0;
                continue;
            }
            unsigned missed = r->sighted ? r->m : 0;
            join_ref(r);
            if (missed) {   // the scans in between count against its rate
                while (missed--) update_rate(r, false);
                update_rate(r, true);
            }
        } else if (r->in_ref && r->seen) {
            // It was around all along, so the scans that missed it count against its rate now.
            for (; r->m; r->m--) update_rate(r, false);
            update_rate(r, true);
        } else if ((r->in_ref || r->sighted) && complete && r->m < UINT8_MAX) {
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
    if (restart) s->tac_evidence = 0;
    if (s->settling) s->settling--;
    if (strongest >= 0 && complete && !s->unconfirmed) {
        s->tac_evidence += miss_evidence(s->cells[strongest].p);
    }
    // Copied before stale cells are dropped, which reorders the table.
    lte_cell_rec_t raised = {0};
    if (top >= 0) raised = s->cells[top];
    if (top_fresh & LTE_ONE_PLACE_FLAGS) remember_told(s, &raised, now_ms);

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
            r->held = 0;
            r->moves = 0;
        }
        r->seen_prev = r->seen || (!complete && r->seen_prev);
        r->named = r->named || r->decoded;
        r->seen = r->decoded = r->is_new = r->changed = r->hopped = false;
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
        if (s->cells[i].baseline) out[n++] = stored_form(&s->cells[i]);
    }
    return n;
}

int lte_export_suspects(const lte_state_t *s, lte_baseline_rec_t *out, int max)
{
    if (!s || !out || max <= 0) return 0;
    int n = s->nsuspects < max ? s->nsuspects : max;
    memcpy(out, s->suspect, (size_t)n * sizeof(out[0]));
    return n;
}

void lte_import_suspects(lte_state_t *s, const lte_baseline_rec_t *in, int count)
{
    if (!s || !in || count <= 0) return;
    s->nsuspects = (uint8_t)(count < LTE_MAX_SUSPECTS ? count : LTE_MAX_SUSPECTS);
    memcpy(s->suspect, in, s->nsuspects * sizeof(s->suspect[0]));
}

bool lte_suspects_due(lte_state_t *s, uint32_t now_ms)
{
    if (!s || !s->suspects_dirty) return false;
    if (s->suspects_written && (uint32_t)(now_ms - s->suspects_ms) < LTE_SUSPECT_SAVE_MS) return false;
    s->suspects_dirty = false;
    s->suspects_written = true;
    s->suspects_ms = now_ms;
    return true;
}

// The stored record this one is a twin of: a record without frequency (the old format) stands
// for any, so the same tower may be in it decoded and not.
static lte_cell_rec_t *twin_of(lte_state_t *s, const lte_baseline_rec_t *in)
{
    for (int i = 0; i < s->ncells; i++) {
        lte_cell_rec_t *r = &s->cells[i];
        if (r->band == in->band && r->pci == in->pci &&
            (r->mhz_x10 == in->mhz_x10 || !r->mhz_x10 || !in->mhz_x10) &&
            !differs(r->cell_id, in->cell_id)) {
            return r;
        }
    }
    return NULL;
}

void lte_import_baseline(lte_state_t *s, const lte_baseline_rec_t *in, int count, uint32_t now_ms)
{
    if (!s || !in || count <= 0) return;
    for (int i = 0; i < count; i++) {
        lte_cell_rec_t *r = twin_of(s, &in[i]);
        if (!r) {
            if (s->ncells >= LTE_MAX_CELLS) continue;
            r = &s->cells[s->ncells++];
            memset(r, 0, sizeof(*r));
            r->band     = in[i].band;
            r->pci      = in[i].pci;
            r->sig_x10  = in[i].sig_x10;
            r->last_ms  = now_ms;
            r->baseline = true;
            join_ref(r);
        }
        if (in[i].tac)     r->tac = in[i].tac;
        if (in[i].plmn)    r->plmn = in[i].plmn;
        if (in[i].cell_id) r->cell_id = in[i].cell_id;
        if (in[i].mhz_x10) r->mhz_x10 = in[i].mhz_x10;
        if (in[i].sig_x10 > r->sig_x10) r->sig_x10 = in[i].sig_x10;
    }
    s->unconfirmed = true;
    s->stored = true;
    s->at_home = false;
    s->circle = 0;
    trim_baseline(s);
}
