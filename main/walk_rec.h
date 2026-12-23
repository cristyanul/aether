// walk_rec.h — the record of a walk: what the detection cores were fed, in a file that a computer replays
// through the same cores (tools/replay.sh). Pure C, little-endian, byte by byte.
//
// File: WALK_MAGIC, 4 zero bytes, then records: type, length, t_ms, body, CRC-8 over all before it.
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

#define WALK_MAGIC "AEW1"          // file header: magic, then 4 zero bytes
#define WALK_HEADER_LEN 8
#define WALK_REC_MAX 96            // no encoded record is longer

typedef enum {
    WALK_SIGHTING = 1, WALK_CFO = 2, WALK_CELL = 3, WALK_SCAN_END = 4, WALK_JAM = 5,
    WALK_SCENE = 6,       // the detector closed a scene
    WALK_MOVE = 7,        // the LTE guard told the detector that we moved
    WALK_SHIFT = 8,       // the S3 changed its crystal correction: dc_shift_cfo
    WALK_PEER = 9,        // a swarm peer's report
    WALK_LTE = 10,        // something else done to the LTE state
    // At the start of a recording: what the cores already held.
    WALK_START_DET = 11, WALK_TRUST = 12, WALK_START_JAM = 13, WALK_BASE = 14,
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
    union {
        dc_sighting_t sight;   // WALK_SIGHTING; WALK_PEER uses id, tracker_kind, fp and rssi
        struct { uint8_t radio; uint8_t id[6]; int32_t cfo_hz; uint16_t sigma_hz; } cfo;
        sentinel_cell_t cell;
        sentinel_scan_end_t scan;
        struct { uint8_t kind; bool tick; jam_wifi_sample_t wifi; jam_ed_sample_t ed; jam_sdr_sample_t sdr; } jam;
        int32_t shift_ppb;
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

size_t walk_encode(const walk_rec_t *r, uint8_t *buf, size_t n);                  // 0 when it does not fit
int    walk_decode(const uint8_t *buf, size_t n, walk_rec_t *out);                // bytes used, 0 needs more, -1 damaged
void   walk_hash_id(const uint8_t salt[16], const uint8_t id[6], uint8_t out[6]); // keyed hash, same id gives same out

typedef struct { uint8_t id[128][6]; uint32_t t[128]; int8_t rssi[128]; int n; } walk_thin_t;
// The first sighting of an address, then one every 5 s, or when its RSSI moved 6 dB or it came close.
bool   walk_thin_keep(walk_thin_t *w, const dc_sighting_t *s, uint32_t now_ms);

// What stands between a core's input and the file: thinning, and no address leaves it unscrambled.
typedef struct { uint8_t salt[16]; walk_thin_t thin; } walk_pack_t;
void   walk_pack_init(walk_pack_t *p, const uint8_t salt[16]);
size_t walk_pack(walk_pack_t *p, const walk_rec_t *r, uint8_t *buf, size_t n);   // 0: thinned out, or no room

// What a core holds when a recording starts, as records. The caller holds that core's lock.
typedef void (*walk_put_t)(const walk_rec_t *r);
void walk_snapshot_det(const dc_state_t *s, uint32_t now_ms, walk_put_t put);
void walk_snapshot_jam(const jam_state_t *s, uint32_t now_ms, walk_put_t put);
void walk_snapshot_lte(const lte_state_t *s, uint32_t now_ms, walk_put_t put);

#ifdef __cplusplus
}
#endif
