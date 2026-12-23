// Recording devices nearby: camera glasses, police cameras, plate readers, surveillance cameras. Told by the
// addresses and ids that the official registries give to their makers; tools/check_ids.py compares the tables
// with those registries. Pure logic, host-tested.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    REC_NONE = 0,
    REC_MAYBE,    // only a name, which anyone can copy, or a maker of many other things
    REC_LIKELY,   // the maker sells mostly recording devices
    REC_SURE,     // the maker sells nothing else. The id itself can still be faked
} rec_sure_t;

// Stored in the event log: add new ones at the end.
typedef enum {
    REC_M_NONE = 0, REC_M_META, REC_M_LUXOTTICA, REC_M_SNAP, REC_M_VUZIX, REC_M_AXON, REC_M_DIGITAL_ALLY,
    REC_M_WATCHGUARD, REC_M_UTILITY, REC_M_MOTOROLA, REC_M_FLOCK, REC_M_REDFLEX, REC_M_ADAPTIVE, REC_M_SHOTSPOTTER,
    REC_M_AXIS, REC_M_VERKADA, REC_M_HIKVISION, REC_M_DAHUA, REC_M_REOLINK, REC_M_ARLO, REC_M_WYZE, REC_M_BLINK,
    REC_M_RING, REC_M_GOPRO, REC_M_INSTA360, REC_M_COUNT
} rec_maker_t;

typedef struct { uint8_t maker, sure; } rec_hit_t;   // rec_maker_t, rec_sure_t

// `mac` in frame order. `random`: a made-up address, which says nothing about the maker.
rec_hit_t   rec_ble(const uint8_t mac[6], bool random, const uint8_t *adv, size_t len);
rec_hit_t   rec_wifi(const uint8_t mac[6], const char *ssid, size_t ssid_len);   // ssid may be NULL

const char *rec_maker_name(uint8_t maker);
const char *rec_what(uint8_t maker);        // "camera glasses"
const char *rec_sure_name(uint8_t sure);    // "sure"

// What is around, one entry per maker: many of these change their address all the time.
#define REC_GONE_MS 600000u                 // heard again after this long, it is new
typedef struct {
    uint8_t  id[6];                         // the address heard last
    uint8_t  radio;                         // dc_radio_t
    uint8_t  sure, told;                    // told: the certainty it was announced with
    int8_t   rssi;
    uint32_t last_ms;
} rec_seen_t;
typedef struct { rec_seen_t m[REC_M_COUNT]; } rec_state_t;   // all zero is a valid start

// True when there is something to tell: a maker that was not around, or a surer sign of it.
bool rec_ingest(rec_state_t *s, rec_hit_t hit, uint8_t radio, const uint8_t id[6], int8_t rssi, uint32_t now_ms);
bool rec_around(const rec_state_t *s, uint8_t maker, uint32_t now_ms);

#ifdef __cplusplus
}
#endif
