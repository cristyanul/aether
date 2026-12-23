// lte_guard.h — Passive LTE / IMSI-catcher anomaly analyzer and zero-GPS
// macro-location movement anchor, fed by S3 SDR Sentinel CELL and SCAN messages.
// It judges whole scans: which tower is strongest changes while standing still.
//
// Pure C (no FreeRTOS / esp_*) so it compiles and tests on the host.
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "sentinel_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LTE_MAX_CELLS    96   // 3 bands x 32 cells; the rest of them remembers where we were
#define LTE_MAX_BASELINE 16   // also the size of a buffer for stored records
#define LTE_MAX_SUSPECTS 4    // towers flagged at home that the next boot still doubts
#define LTE_MAX_TOLD     8    // cells the user was told about lately: they do not alarm again yet

// Anomaly bitmask flags raised on suspicious LTE cells.
typedef enum {
    LTE_ANOM_STRONG_UNKNOWN = 0x01, // new cell >= 15 dB over every reference cell
    LTE_ANOM_TAC_MISMATCH   = 0x02, // unknown TAC on a known PLMN, or a known cell changed identity
    LTE_ANOM_FOLLOWING_CELL = 0x04, // non-baseline cell that survived 2 moves, 4 with few in view
} lte_anom_flags_t;

// Identity is PLMN + cell_id when decoded, band + mhz_x10 + PCI when not.
typedef struct {
    uint16_t mhz_x10;       // 0 = baseline stored without it: any frequency, until seen
    uint16_t pci;
    uint16_t tac;           // 0 = not decoded, as cell_id and plmn
    uint8_t  band;
    uint8_t  width_mhz;
    uint8_t  anom_flags;    // lte_anom_flags_t bitmask
    uint8_t  moves;         // moves a non-baseline cell survived
    bool     baseline;      // true if learned during a safe window
    bool     in_ref;        // in the reference set: what belongs to this place
    bool     sighted;       // heard once at this place: the next sighting joins the reference
    bool     seen;          // since the last scan end
    bool     decoded;       // cell_id decoded since the last scan end
    bool     named;         // cell_id decoded at this place
    bool     seen_prev;     // in the scan before
    bool     is_new;        // first seen since the last scan end
    bool     changed;       // decoded cell_id or TAC changed since the last scan end
    bool     hopped;        // same identity on another PCI or frequency since the last scan end
    bool     removed;       // unseen for 10 minutes: not listed, but remembered until a move
    bool     returned;      // was removed and came back: not a first sighting at this place
    bool     owed;          // missed in the scan that moved: the next one may still credit it
    bool     tac_pending;   // new and strong, but its TAC was not decoded yet
    uint8_t  held;          // flags of a first sighting: raised when it is heard again
    // p and n: reference cells. m: also a sighted one.
    uint16_t p;             // how often a scan detects it while it is around, x 65536
    uint8_t  n;             // updates of p since it joined, up to where p stops learning faster
    uint8_t  m;             // scans missed in a row, not yet counted into p
    uint32_t plmn;
    uint32_t cell_id;
    uint32_t last_ms;
    int16_t  sig_x10;       // signal in dB * 10 (relative or dBm), averaged
    int16_t  snr_x10;
    uint32_t raised_ms[3];  // when each anomaly bit was raised
} lte_cell_rec_t;

// Compact POD for persisting learned baseline cells across reboots.
typedef struct {
    uint8_t  band;
    uint16_t pci;
    uint16_t tac;
    uint32_t plmn;
    uint32_t cell_id;
    int16_t  sig_x10;
    uint16_t mhz_x10;   // sits in what was tail padding: 0 it when reading older records
} lte_baseline_rec_t;

typedef struct {
    lte_baseline_rec_t cell;
    uint32_t ms;            // when
} lte_told_t;

typedef struct {
    lte_cell_rec_t cells[LTE_MAX_CELLS];
    int            ncells;

    bool     learning;
    bool     scan_learning;      // learning was on at some time since the last scan end
    uint32_t learn_until_ms;
    uint32_t learn_max_ms;       // the window ends here even without a SCAN
    bool     learn_scanned;      // a SCAN arrived since the window began
    float    tac_evidence;       // that a new strongest cell is really new: see the TAC rule
    uint16_t frames;             // CELL frames since the last scan end
    float    view;               // cells heard per scan, slowly averaged
    bool     many_in_view;       // set and cleared by view, with a band between: see the follow rule
    uint8_t  settling;           // scans left that only rebuild the reference: the region changed
    uint8_t  since_move;         // scans since the reference was started over, up to 255
    bool     has_progress;       // the S3 says how far over the raster it got
    uint16_t progress;           // as last told
    uint8_t  circle;             // sixteenths of the raster visited since the place began, saturating
    uint8_t  circle_was;         // circle before the last progress report
    bool     stored;             // the baseline was loaded, and no move since
    bool     at_home;            // and half of it was on the air in one scan
    lte_baseline_rec_t suspect[LTE_MAX_SUSPECTS];   // oldest first
    uint8_t  nsuspects;
    bool     suspects_dirty;     // changed since it was last handed out to be written
    bool     suspects_written;
    uint32_t suspects_ms;        // when
    lte_told_t told[LTE_MAX_TOLD];                  // in order of first report
    uint8_t  ntold;
    bool     unconfirmed;        // the reference is as loaded: none of it has been heard yet
    uint8_t  quiet;              // scans left after a move in which no cell is called strange
    uint8_t  short_scans;        // incomplete scans in a row
    bool     macro_moved_pending;

    uint8_t        active_anom_mask;
    lte_cell_rec_t top_anom;
} lte_state_t;

void lte_init(lte_state_t *s);
// How far over the raster the S3 got, from a SCAN frame, before lte_on_scan_end().
void lte_scan_progress(lte_state_t *s, uint16_t progress);
void lte_begin_safe(lte_state_t *s, uint32_t now_ms, uint32_t dur_ms);

// Record one CELL report from the S3 Sentinel. Nothing is decided here.
void lte_ingest_cell(lte_state_t *s, const sentinel_cell_t *c, uint32_t now_ms);

// Judge the scan that just ended: moves, anomalies, expiry. `ncells` is the number
// of CELL reports the scan sent; with fewer received, silence proves nothing.
// Returns the newly raised anomaly flags; top_anom is then the strongest cell
// that raised one.
uint8_t lte_on_scan_end(lte_state_t *s, uint16_t ncells, uint32_t now_ms);

// Drop flags older than an hour. Call regularly: scan ends may stop coming.
void lte_expire(lte_state_t *s, uint32_t now_ms);

// The S3 changed LTE region: other bands, so what was heard here starts over.
void lte_new_region(lte_state_t *s);

// Consume a pending move (zero-GPS macro-location movement hint).
bool lte_take_macro_move(lte_state_t *s);

bool lte_has_anomaly(const lte_state_t *s);

// Copy up to `max` cells into out, sorted strongest signal first. Returns count.
int lte_get_cells(const lte_state_t *s, lte_cell_rec_t *out, int max);

int  lte_export_baseline(const lte_state_t *s, lte_baseline_rec_t *out, int max);
void lte_import_baseline(lte_state_t *s, const lte_baseline_rec_t *in, int count, uint32_t now_ms);

// The suspects, stored beside the baseline and loaded after it: a restart must not forgive them.
int  lte_export_suspects(const lte_state_t *s, lte_baseline_rec_t *out, int max);
void lte_import_suspects(lte_state_t *s, const lte_baseline_rec_t *in, int count);
// True when the list changed and is to be written now: at most every 10 minutes.
bool lte_suspects_due(lte_state_t *s, uint32_t now_ms);

#ifdef __cplusplus
}
#endif
