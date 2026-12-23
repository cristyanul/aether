// walk_rec.h — the record of a walk: what the detection cores were fed, in a file that a computer replays
// through the same cores (tools/replay.sh). Pure C, little-endian, byte by byte.
//
// File: WALK_MAGIC, 4 zero bytes, then blocks of WALK_BLOCK_LEN (the last may be shorter), zero-filled
// behind their last record. A record is: type (with a parity bit), time, body, CRC-8 over all before it; the
// type and the body give its length. A block starts with its number and a time; the other records count from the last time.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "detect_core.h"
#include "jam_core.h"
#include "lte_guard.h"
#include "sentinel_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WALK_MAGIC "AEW3"          // file header: magic, then 4 zero bytes
#define WALK_HEADER_LEN 8
#define WALK_REC_MAX 96            // no encoded record is longer
#define WALK_BLOCK_LEN 4096u
#define WALK_SLOTS_MAX 512         // addresses that can have a number at one time

typedef enum {
    WALK_SIGHTING = 1, WALK_CFO = 2, WALK_CELL = 3, WALK_SCAN_END = 4, WALK_JAM = 5,
    WALK_SCENE = 6,       // the detector closed a scene, with what the access points said
    WALK_MOVE = 7,        // the LTE guard told the detector that we moved
    WALK_SHIFT = 8,       // the S3 changed its crystal correction: dc_shift_cfo
    WALK_PEER = 9,        // a swarm peer's report
    WALK_LTE = 10,        // something else done to the LTE state
    // At the start of a recording: what the cores already held.
    WALK_START_DET = 11, WALK_TRUST = 12, WALK_START_JAM = 13, WALK_BASE = 14,
    // Only in the file; walk_read_next() turns them back into the records above.
    WALK_LINK = 15,       // a CFO report on which the device linked two addresses
    WALK_JAM_DIFF = 16,   // what differs from the C6 sample before
    WALK_BLOCK = 17,      // starts a block: its number and a time
    WALK_TIME = 18,       // a new time for the records that follow to count from
    WALK_SEEN = 32,       // 32 and 33: heard again, by number (the low bit is the number's ninth)
} walk_type_t;

// jam.kind: what jam_detect fed into jam_core.
#define WALK_JAM_C6    1u   // the C6's counters and energy sample of one second
#define WALK_JAM_SWEEP 2u   // an S3 sweep

typedef enum {
    WALK_LTE_START = 1,   // the learning window at record start; the WALK_BASE records before it are loaded here
    WALK_LTE_LEARN,       // lte_begin_safe() for left_ms
    WALK_LTE_LINK_LOST,   // the S3 was gone: no window stays open
    WALK_LTE_REGION,      // lte_new_region()
    WALK_LTE_REBOOT,      // the S3 restarted: its sweep count starts over
} walk_lte_op_t;

#define WALK_LTE_LEARNING  1u
#define WALK_LTE_SCANNING  2u   // scan_learning
#define WALK_LTE_SCANNED   4u   // learn_scanned

typedef struct {
    uint8_t type;       // walk_type_t
    uint32_t t_ms;      // the time the core was given
    uint16_t num;       // in the file: the number that stands for an address
    union {
        dc_sighting_t sight;   // WALK_SIGHTING; WALK_PEER uses id, tracker_kind, fp and rssi
        // cfo_hz and sigma_hz: what the core holds after the report. linked: it linked on this one.
        struct { uint8_t radio; uint8_t id[6]; int32_t cfo_hz; uint16_t sigma_hz; bool linked; } cfo;
        sentinel_cell_t cell;
        sentinel_scan_end_t scan;
        struct {
            uint8_t kind, mask;   // mask: WALK_JAM_DIFF only, the fields that are there
            bool tick;
            jam_wifi_sample_t wifi;
            jam_ed_sample_t ed;
            jam_sdr_sample_t sdr;
        } jam;
        uint16_t seq;          // WALK_BLOCK
        int32_t shift_ppb;
        uint8_t place;         // WALK_SCENE: place_t
        struct { uint8_t op, flags; uint32_t left_ms, max_ms; } lte;
        struct { uint32_t safe_left_ms, scene_age_ms; uint8_t safe_keep, baseline[DC_TRK_COUNT]; } det;
        struct { uint8_t id[6]; uint8_t flags, user, stored; } trust;
        struct {
            bool learning, ed_set[JAM_ED_CHANS], good_set[JAM_WIFI_CHANS], sdr_set, abnormal;
            uint32_t left_ms, base_frames, base_secs;
            float usual;
            uint16_t good_base[JAM_WIFI_CHANS];
            int8_t ed_base[JAM_ED_CHANS], sdr_floor;
        } jstart;
        struct { uint8_t suspect; lte_baseline_rec_t rec; } base;
    } d;
} walk_rec_t;

// `base`: the time of the last WALK_BLOCK or WALK_TIME, from which the record's own time is counted.
size_t walk_encode(const walk_rec_t *r, uint32_t base, uint8_t *buf, size_t n);   // 0: no room, or too far off
int    walk_decode(const uint8_t *buf, size_t n, uint32_t base, walk_rec_t *out); // bytes used, 0 needs more, -1 damaged
void   walk_hash_id(const uint8_t salt[16], const uint8_t id[6], uint8_t out[6]); // keyed hash, same id gives same out

// ---- what stands between a core's input and the file: thinning, numbers, and no address left unscrambled

typedef struct {
    dc_sighting_t last;            // the newest sighting, address in clear: RAM only
    uint32_t heard_ms, kept_ms, full_ms;
    uint32_t close_scene;          // the scene whose first close sighting is stored
    int32_t  cfo_hz, kept_cfo_hz;
    uint16_t sigma_hz;
    int8_t   kept_rssi;
    uint8_t  used, pend, has_cfo;  // pend: the newest input of this address is not stored
} walk_slot_t;

// Hands a finished block over and gives an empty one, or NULL while the writer is still busy.
typedef uint8_t *(*walk_next_t)(void *ctx, uint8_t *full);

typedef struct {
    uint8_t salt[16];
    walk_slot_t *slot;
    int nslot;
    uint8_t *block;                // WALK_BLOCK_LEN bytes, `fill` of them used
    size_t fill;
    walk_next_t next;
    void *ctx;
    uint32_t base, scene, scanned_ms, jam_full_ms, dropped;
    uint16_t seq;
    bool jam_set;
    walk_rec_t jam;                // the last C6 sample that is in the file
} walk_pack_t;

void walk_pack_init(walk_pack_t *p, const uint8_t salt[16], walk_slot_t *slot, int nslot, uint8_t *block,
                    walk_next_t next, void *ctx);
void walk_pack(walk_pack_t *p, const walk_rec_t *r);      // thins; what cannot be stored is counted in `dropped`
void walk_pack_stop(walk_pack_t *p);                      // stores what thinning still held back

// ---- reading

typedef struct {
    const uint8_t *buf;
    size_t n, pos;
    uint32_t base;
    uint16_t seq;
    bool have_seq, jam_set, cut;
    uint32_t damaged, gaps;        // blocks given up, blocks missing
    uint32_t skipped;              // records that needed one that was lost
    struct { bool set; dc_sighting_t sight; } num[WALK_SLOTS_MAX];
    walk_rec_t jam;
} walk_read_t;

bool walk_read_init(walk_read_t *rd, const uint8_t *buf, size_t n);   // false: not a recording of this format
bool walk_read_next(walk_read_t *rd, walk_rec_t *out);                // in the order of the file

// What a core holds when a recording starts, as records. The caller holds that core's lock.
typedef void (*walk_put_t)(const walk_rec_t *r);
void walk_snapshot_det(const dc_state_t *s, uint32_t now_ms, walk_put_t put);
void walk_snapshot_jam(const jam_state_t *s, uint32_t now_ms, walk_put_t put);
void walk_snapshot_lte(const lte_state_t *s, uint32_t now_ms, walk_put_t put);

#ifdef __cplusplus
}
#endif
