// lte_sched.h — What the S3's LTE scanner does next: known carriers are re-checked in a quick pass, the
// rest of the raster is swept in small pieces in between. Pure C (host-tested): the caller brings the
// time and the scan results. All times are milliseconds and may wrap.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define LTE_SCHED_CARRIERS      24
#define LTE_SCHED_PCIS          6           // scan_run finds up to 6 cells per point
#define LTE_SCHED_DROP_PASSES   20          // passes in a row without a cell end a carrier
#define LTE_SCHED_PASS_MS       180000u     // from the start of one quick pass to the next
#define LTE_SCHED_REST          3u          // and at least this many times what that one took
#define LTE_SCHED_CMD_MS        60000u      // between two passes started by command
#define LTE_SCHED_PIECE_MS      450u        // target length of one background piece
#define LTE_SCHED_PIECE_POINTS  5           // times 6 cells: within the 32 that scan_run's caller holds
#define LTE_SCHED_SAVE_MS       600000u     // the stored list is written at most this often
// A piece's points are done this soon after a spectrum report, so that the details of a cell first found
// there (up to four of them) still leave the next report within 5 s.
#define LTE_SCHED_WINDOW_MS     1550u
#define LTE_SCHED_EMPTY_PASSES  2           // in a row, before the raster is swept from the start again
#define LTE_SCHED_RESWEEP_MS    3600000u    // at most that often
#define LTE_SCHED_XTAL_MS       900000u     // the crystal is measured again after this

typedef enum { LTE_SCHED_IDLE, LTE_SCHED_RANGE, LTE_SCHED_CARRIER, LTE_SCHED_PASS_END } lte_sched_kind_t;

typedef struct {
    lte_sched_kind_t kind;
    int32_t lo, hi;                         // kHz: the points to scan (a carrier: lo == hi)
} lte_sched_step_t;

// The known carriers as stored in flash, by rising frequency. No padding: compared byte by byte.
typedef struct {
    uint32_t region;
    uint32_t n;
    int32_t  khz[LTE_SCHED_CARRIERS];
} lte_sched_list_t;

typedef struct {
    int32_t  khz;
    uint8_t  missed;                        // passes in a row without a cell here
    uint8_t  young;                         // passes until a find of the sweep counts as heard
    uint8_t  ncells;
    bool     visit;                         // still to be visited in this pass
    bool     heard;                         // a cell was found here since the visit began
    struct {
        uint16_t pci;
        uint16_t cfo_hz;                    // |offset| when last found here
        uint8_t  missed;                    // visits of the carrier in a row without this cell
        bool     sent;                      // a CELL frame went out since the last SCAN
    } cell[LTE_SCHED_PCIS];
} lte_sched_carrier_t;

typedef struct {
    const int32_t (*ranges)[2];
    int      nranges;
    lte_sched_carrier_t carrier[LTE_SCHED_CARRIERS];   // by rising khz
    int      n;
    int      range;                         // where the background sweep goes on
    int32_t  cursor;
    bool     swept;                         // the whole raster since this sweep began
    bool     began_empty;                   // no carrier was known to go by then
    uint32_t sweep_ms;                      // when a sweep of that kind last began
    uint8_t  empty_passes;                  // in a row without any cell
    bool     pass_heard;
    bool     on_air;                        // a cell was found since the last pass that found none
    bool     xtal_ok;                       // the crystal has been measured since boot
    uint32_t xtal_ms;                       // when
    bool     in_pass;
    bool     scan_asked;                    // the first sweep is complete: its SCAN
    bool     cmd_asked;
    uint32_t cmd_ms;                        // when a command last started a pass
    uint32_t pass_start_ms;
    uint32_t pass_len_ms;                   // of the last finished pass
    uint16_t progress;                      // sixteenths of the raster visited since boot, wraps
    uint32_t progress_part;                 // the rest: points x 16
    uint32_t pass_due_ms;
    uint32_t piece_due_ms;                  // the background sweep waits until then
    uint32_t point_ms;                      // measured time per raster point
    uint32_t sent;                          // CELL frames since the last SCAN
    uint32_t region;
    lte_sched_list_t saved;                 // what flash holds, as far as this boot knows
    uint32_t saved_ms;
    bool     wrote;
} lte_sched_t;

// stored: the list read from flash, or NULL. It is used only if it belongs to this region.
void lte_sched_boot(lte_sched_t *s, uint32_t region, const int32_t (*ranges)[2], int nranges,
                    const lte_sched_list_t *stored, uint32_t now_ms);
// Starts over with an empty list on other bands.
void lte_sched_region(lte_sched_t *s, uint32_t region, const int32_t (*ranges)[2], int nranges,
                      uint32_t now_ms);
// A quick pass now, or as soon as LTE_SCHED_CMD_MS and the rest after the last one allow. One that is
// already running answers the request.
void lte_sched_scan_now(lte_sched_t *s);
// The next thing to do, spec_age_ms after the last spectrum report: nothing is started that would hold
// the next one back. Every step other than IDLE is reported back with lte_sched_done().
lte_sched_step_t lte_sched_next(lte_sched_t *s, uint32_t now_ms, uint32_t spec_age_ms);
// The sweep from an empty list is running: no SCAN frames until it is complete.
bool lte_sched_first_sweep(const lte_sched_t *s);
// Every cell a scan found, before its step is done. True: send it as a CELL frame.
bool lte_sched_cell(lte_sched_t *s, int32_t khz, int pci, int32_t cfo_hz);
// ncells: what the scan found. After a PASS_END, the number of CELL frames for the SCAN frame, or -1
// for no SCAN frame. Always -1 after other steps.
int32_t lte_sched_done(lte_sched_t *s, lte_sched_step_t step, uint32_t dur_ms, int ncells,
                        uint32_t now_ms);
// Whether this pass measures the crystal, and that it did.
bool lte_sched_xtal_due(const lte_sched_t *s, uint32_t now_ms);
void lte_sched_xtal_done(lte_sched_t *s, uint32_t now_ms);
// True: write *out to flash now. Never while nothing is heard: carriers dropping out then would leave
// next to nothing for the next boot.
bool lte_sched_save(lte_sched_t *s, uint32_t now_ms, lte_sched_list_t *out);
