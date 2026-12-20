// lte_guard.h — Passive LTE / IMSI-catcher anomaly analyzer and zero-GPS
// macro-location movement anchor, fed by S3 SDR Sentinel CELL messages.
//
// Pure C (no FreeRTOS / esp_*) so it compiles and tests on the host.
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "sentinel_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LTE_MAX_CELLS 24

// Anomaly bitmask flags raised on suspicious LTE cells.
typedef enum {
    LTE_ANOM_STRONG_UNKNOWN = 0x01, // unseen post-learning cell >= +15 dB over baseline
    LTE_ANOM_TAC_MISMATCH   = 0x02, // unseen TAC on a known PLMN
    LTE_ANOM_FOLLOWING_CELL = 0x04, // unseen cell persisting across >= 2 scene changes
} lte_anom_flags_t;

typedef struct {
    uint16_t mhz_x10;
    uint16_t pci;
    uint16_t tac;
    uint8_t  band;
    uint8_t  width_mhz;
    uint8_t  anom_flags;    // lte_anom_flags_t bitmask
    uint8_t  scenes_seen;   // scene changes this non-baseline cell persisted across
    uint32_t plmn;
    uint32_t cell_id;
    uint32_t first_ms;
    uint32_t last_ms;
    int16_t  sig_x10;       // signal in dB * 10 (relative or dBm)
    int16_t  snr_x10;
    bool     baseline;      // true if learned during a safe window
    bool     seen_this_scene;
} lte_cell_rec_t;

typedef struct {
    lte_cell_rec_t cells[LTE_MAX_CELLS];
    int            ncells;

    bool     learning;
    uint32_t learn_until_ms;
    int16_t  base_sig_x10;       // strongest baseline serving signal (dB * 10)
    bool     base_sig_set;

    uint32_t prev_serving_id;
    uint16_t prev_serving_pci;
    bool     has_serving;
    bool     macro_moved_pending;

    uint8_t        active_anom_mask;
    lte_cell_rec_t top_anom;
} lte_state_t;

void lte_init(lte_state_t *s);
void lte_begin_safe(lte_state_t *s, uint32_t now_ms, uint32_t dur_ms);

// Ingest one CELL report from the S3 Sentinel. Returns any NEWLY raised anomaly
// bitmask flags on this cell (0 if none or already flagged).
uint8_t lte_ingest_cell(lte_state_t *s, const sentinel_cell_t *c, uint32_t now_ms);

// Notify the LTE guard that a scene transition occurred. Non-baseline cells seen
// during the scene increment scenes_seen; persisting >= 2 scenes raises
// LTE_ANOM_FOLLOWING_CELL. Returns newly raised anomaly flags across cells.
uint8_t lte_on_scene_change(lte_state_t *s, uint32_t now_ms);

// Consume a pending serving-cell handover (zero-GPS macro-location movement hint).
bool lte_take_macro_move(lte_state_t *s);

bool lte_has_anomaly(const lte_state_t *s);

// Copy up to `max` cells into out, sorted strongest signal first. Returns count.
int lte_get_cells(const lte_state_t *s, lte_cell_rec_t *out, int max);

// Compact POD for persisting learned baseline cells across reboots.
typedef struct {
    uint8_t  band;
    uint16_t pci;
    uint16_t tac;
    uint32_t plmn;
    uint32_t cell_id;
    int16_t  sig_x10;
} lte_baseline_rec_t;

int  lte_export_baseline(const lte_state_t *s, lte_baseline_rec_t *out, int max);
void lte_import_baseline(lte_state_t *s, const lte_baseline_rec_t *in, int count, uint32_t now_ms);

#ifdef __cplusplus
}
#endif
