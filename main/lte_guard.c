// lte_guard.c — Pure-C LTE rogue-base-station heuristic & macro-move anchor.

#include "lte_guard.h"

#include <string.h>

#define LTE_STRONG_MARGIN_X10   150   // +15.0 dB above baseline serving signal
#define LTE_FOLLOW_SCENES_MIN   2
#define LTE_CELL_STALE_MS       (10u * 60u * 1000u)

void lte_init(lte_state_t *s)
{
    memset(s, 0, sizeof(*s));
}

void lte_begin_safe(lte_state_t *s, uint32_t now_ms, uint32_t dur_ms)
{
    s->learning = true;
    s->learn_until_ms = now_ms + dur_ms;
    s->base_sig_set = false;
    s->base_sig_x10 = -1600;
    s->active_anom_mask = 0;
    memset(&s->top_anom, 0, sizeof(s->top_anom));
    for (int i = 0; i < s->ncells; i++) {
        s->cells[i].baseline = true;
        s->cells[i].anom_flags = 0;
        s->cells[i].scenes_seen = 0;
        if (s->cells[i].sig_x10 > s->base_sig_x10) {
            s->base_sig_x10 = s->cells[i].sig_x10;
            s->base_sig_set = true;
        }
    }
}

static void maybe_end_learning(lte_state_t *s, uint32_t now_ms)
{
    if (s->learning && (int32_t)(now_ms - s->learn_until_ms) >= 0) {
        s->learning = false;
    }
}

static int find_cell(const lte_state_t *s, const sentinel_cell_t *c)
{
    for (int i = 0; i < s->ncells; i++) {
        if (s->cells[i].band == c->band &&
            s->cells[i].pci == c->pci &&
            s->cells[i].cell_id == c->cell_id) {
            return i;
        }
    }
    return -1;
}

static bool has_known_plmn(const lte_state_t *s, uint32_t plmn)
{
    for (int i = 0; i < s->ncells; i++) {
        if (s->cells[i].baseline && s->cells[i].plmn == plmn && plmn != 0) return true;
    }
    return false;
}

static bool has_known_plmn_tac(const lte_state_t *s, uint32_t plmn, uint16_t tac)
{
    for (int i = 0; i < s->ncells; i++) {
        if (s->cells[i].baseline && s->cells[i].plmn == plmn && s->cells[i].tac == tac) {
            return true;
        }
    }
    return false;
}

static int find_serving_idx(const lte_state_t *s)
{
    int best = -1;
    for (int i = 0; i < s->ncells; i++) {
        if (best < 0 || s->cells[i].sig_x10 > s->cells[best].sig_x10) {
            best = i;
        }
    }
    return best;
}

static void recompute_summary(lte_state_t *s)
{
    uint8_t mask = 0;
    int top = -1;
    for (int i = 0; i < s->ncells; i++) {
        if (s->cells[i].anom_flags) {
            mask |= s->cells[i].anom_flags;
            if (top < 0 || s->cells[i].sig_x10 > s->cells[top].sig_x10) {
                top = i;
            }
        }
    }
    s->active_anom_mask = mask;
    if (top >= 0) s->top_anom = s->cells[top];
    else          memset(&s->top_anom, 0, sizeof(s->top_anom));
}

uint8_t lte_ingest_cell(lte_state_t *s, const sentinel_cell_t *c, uint32_t now_ms)
{
    if (!s || !c) return 0;
    maybe_end_learning(s, now_ms);

    int idx = find_cell(s, c);
    bool is_new = (idx < 0);
    if (is_new) {
        if (s->ncells < LTE_MAX_CELLS) {
            idx = s->ncells++;
        } else {
            // Evict oldest non-baseline cell, else oldest overall.
            int evict = 0;
            for (int i = 1; i < s->ncells; i++) {
                bool cand_non_base = !s->cells[i].baseline;
                bool best_non_base = !s->cells[evict].baseline;
                if (cand_non_base && !best_non_base) { evict = i; continue; }
                if (cand_non_base == best_non_base &&
                    (int32_t)(s->cells[i].last_ms - s->cells[evict].last_ms) < 0) {
                    evict = i;
                }
            }
            idx = evict;
        }
        memset(&s->cells[idx], 0, sizeof(s->cells[idx]));
        s->cells[idx].first_ms = now_ms;
        s->cells[idx].baseline = s->learning;
    }

    lte_cell_rec_t *r = &s->cells[idx];
    r->mhz_x10         = c->mhz_x10;
    r->band            = c->band;
    r->pci             = c->pci;
    r->plmn            = c->plmn;
    r->tac             = c->tac;
    r->cell_id         = c->cell_id;
    r->sig_x10         = c->sig_db_x10;
    r->snr_x10         = c->snr_db_x10;
    r->width_mhz       = c->width_mhz;
    r->last_ms         = now_ms;
    r->seen_this_scene = true;

    uint8_t prev_flags = r->anom_flags;

    if (s->learning) {
        r->baseline = true;
        if (!s->base_sig_set || r->sig_x10 > s->base_sig_x10) {
            s->base_sig_x10 = r->sig_x10;
            s->base_sig_set = true;
        }
    } else if (!r->baseline) {
        if (s->base_sig_set && r->sig_x10 >= (int16_t)(s->base_sig_x10 + LTE_STRONG_MARGIN_X10)) {
            r->anom_flags |= LTE_ANOM_STRONG_UNKNOWN;
        }
        if (has_known_plmn(s, r->plmn) && !has_known_plmn_tac(s, r->plmn, r->tac)) {
            r->anom_flags |= LTE_ANOM_TAC_MISMATCH;
        }
    }

    // Track serving-cell handovers for zero-GPS macro-location movement detection.
    int srv = find_serving_idx(s);
    if (srv >= 0) {
        uint32_t srv_id  = s->cells[srv].cell_id;
        uint16_t srv_pci = s->cells[srv].pci;
        if (s->has_serving && (srv_id != s->prev_serving_id || srv_pci != s->prev_serving_pci)) {
            s->macro_moved_pending = true;
        }
        s->prev_serving_id  = srv_id;
        s->prev_serving_pci = srv_pci;
        s->has_serving      = true;
    }

    recompute_summary(s);
    return (uint8_t)(r->anom_flags & ~prev_flags);
}

uint8_t lte_on_scene_change(lte_state_t *s, uint32_t now_ms)
{
    if (!s) return 0;
    maybe_end_learning(s, now_ms);

    uint8_t newly_raised = 0;
    for (int i = 0; i < s->ncells; i++) {
        lte_cell_rec_t *r = &s->cells[i];
        bool fresh = r->seen_this_scene || ((now_ms - r->last_ms) <= LTE_CELL_STALE_MS && r->seen_this_scene);
        if (!r->baseline && !s->learning && fresh) {
            if (r->scenes_seen < 0xFF) r->scenes_seen++;
            if (r->scenes_seen >= LTE_FOLLOW_SCENES_MIN && !(r->anom_flags & LTE_ANOM_FOLLOWING_CELL)) {
                r->anom_flags |= LTE_ANOM_FOLLOWING_CELL;
                newly_raised |= LTE_ANOM_FOLLOWING_CELL;
            }
        }
        r->seen_this_scene = false;
    }
    recompute_summary(s);
    return newly_raised;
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
    while (n < max && n < s->ncells) {
        int best = -1;
        for (int i = 0; i < s->ncells; i++) {
            if (used[i]) continue;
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
        r->first_ms = now_ms;
        r->last_ms  = now_ms;
        r->baseline = true;
        if (!s->base_sig_set || r->sig_x10 > s->base_sig_x10) {
            s->base_sig_x10 = r->sig_x10;
            s->base_sig_set = true;
        }
    }
}
