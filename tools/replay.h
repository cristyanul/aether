// replay.h — runs a walk recording through the detection cores (tools/replay.c).
#pragma once

#include "walk_rec.h"

typedef enum {
    RP_FOLLOWER = 1, RP_FOLLOWER_END,   // id; a radio, b tracker kind
    RP_KIND, RP_KIND_END,               // a kind, b present, c expected
    RP_CFO_LINK,                        // id takes over `old`
    RP_MOVE,                            // the movement hint the detector got on the device
    RP_LTE_MOVE,                        // the replayed LTE guard saw a move
    RP_LTE,                             // a band, b pci, c flags
    RP_JAM, RP_JAM_END,                 // a band mask, b seconds
} replay_type_t;

typedef struct { uint8_t type; uint32_t t_ms; uint8_t id[6], old[6]; int a, b, c; } replay_ev_t;
typedef void (*replay_sink_t)(void *ctx, const replay_ev_t *e);

// 0 in a field: as on the device.
typedef struct { int persist; int close_dbm; uint32_t scene_ms; } replay_opt_t;

typedef struct {
    uint32_t records, addresses, duration_ms, alert_ms;
    size_t used;       // bytes read
    uint32_t damaged, gaps, skipped;   // blocks given up, blocks missing, records lost with them
    bool cut;          // the file ends inside a record
    bool crowded;      // more close addresses at once than the detector holds,
    uint32_t crowded_ms;   // for the first time then
} replay_sum_t;

// False when the buffer is no recording of this format (or there is no memory for it).
bool replay_run(const uint8_t *buf, size_t n, const replay_opt_t *opt, replay_sink_t sink, void *ctx,
                replay_sum_t *sum);
