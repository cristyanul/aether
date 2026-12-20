#include <assert.h>
#include <stdio.h>
#include "lte_guard.h"

static sentinel_cell_t mk_cell(uint8_t band, uint16_t pci, uint32_t plmn,
                               uint16_t tac, uint32_t cid, int16_t sig_x10)
{
    sentinel_cell_t c = {0};
    c.mhz_x10 = (band == 1) ? 21400 : 18625;
    c.band = band;
    c.pci = pci;
    c.plmn = plmn;
    c.tac = tac;
    c.cell_id = cid;
    c.sig_db_x10 = sig_x10;
    c.snr_db_x10 = 100;
    c.width_mhz = 10;
    return c;
}

int main(void)
{
    lte_state_t s;
    lte_init(&s);
    lte_begin_safe(&s, 0, 10000);

    // 1. Baseline learning: normal serving tower at -70.0 dB
    sentinel_cell_t base = mk_cell(1, 37, 22601, 4321, 1001, -700);
    assert(lte_ingest_cell(&s, &base, 1000) == 0);
    assert(!lte_has_anomaly(&s));
    assert(!lte_take_macro_move(&s));

    // Same cell again — no handover
    assert(lte_ingest_cell(&s, &base, 5000) == 0);
    assert(!lte_take_macro_move(&s));

    // 2. Post-learning: strong unknown cell on same PLMN with different TAC
    sentinel_cell_t rogue = mk_cell(1, 404, 22601, 9999, 7777, -450);
    uint8_t flags = lte_ingest_cell(&s, &rogue, 15000);
    assert(flags & LTE_ANOM_STRONG_UNKNOWN);
    assert(flags & LTE_ANOM_TAC_MISMATCH);
    assert(lte_has_anomaly(&s));
    // Strongest serving cell changed -> macro movement hint!
    assert(lte_take_macro_move(&s));
    assert(!lte_take_macro_move(&s)); // cleared on read

    // 3. Sorted strongest-first
    lte_cell_rec_t out[4];
    int n = lte_get_cells(&s, out, 4);
    assert(n == 2);
    assert(out[0].pci == 404);
    assert(out[1].pci == 37);

    // 4. Following cell across >= 2 scene changes (even if not stronger)
    lte_init(&s);
    lte_begin_safe(&s, 0, 5000);
    assert(lte_ingest_cell(&s, &base, 1000) == 0);

    sentinel_cell_t tail = mk_cell(3, 211, 22699, 1111, 2002, -750);
    assert(lte_ingest_cell(&s, &tail, 10000) == 0);
    assert(lte_on_scene_change(&s, 11000) == 0); // 1 scene
    assert(lte_ingest_cell(&s, &tail, 20000) == 0);
    assert(lte_on_scene_change(&s, 21000) & LTE_ANOM_FOLLOWING_CELL); // 2 scenes -> alert!
    assert(lte_has_anomaly(&s));

    // 5. Export / import baseline across reboot
    lte_baseline_rec_t saved[8];
    int nb = lte_export_baseline(&s, saved, 8);
    assert(nb == 1);
    assert(saved[0].pci == 37 && saved[0].plmn == 22601);

    lte_state_t s2;
    lte_init(&s2);
    lte_import_baseline(&s2, saved, nb, 0);
    // Same strong rogue cell immediately flags post-reboot without re-learning
    uint8_t flags2 = lte_ingest_cell(&s2, &rogue, 1000);
    assert(flags2 & LTE_ANOM_STRONG_UNKNOWN);
    assert(flags2 & LTE_ANOM_TAC_MISMATCH);

    printf("OK\n");
    return 0;
}
