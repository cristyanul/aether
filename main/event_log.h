#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define EVLOG_CAP 40   // forensic timeline capacity; oldest overwritten on overflow
// Slots each for drones, rogue access points and recording devices: anyone nearby can fake them, so they may not
// push out the rest.
#define EVLOG_FAKEABLE_CAP 8

typedef enum {
    EVLOG_NONE = 0,
    EVLOG_JAM,          // an RF-jam episode started (duration 0) or ended
    EVLOG_FOLLOWER,     // a device was confirmed a follower
    EVLOG_KIND_ALERT,   // a kind-level tracker alert first raised
    EVLOG_BOOT,         // device booted
    EVLOG_CELL_ANOMALY, // rogue / anomalous LTE cell reported by S3 Sentinel
    EVLOG_DRONE,        // drone RemoteID or FPV VTX hit
    EVLOG_ROGUE_AP,     // open Evil-Twin AP spoofing an encrypted SSID
    EVLOG_RECORDER,     // camera glasses, a police camera, a plate reader...
} evlog_kind_t;

// Fixed-size POD so the whole evlog_t persists as one NVS blob. The device has no
// RTC, so time is (boot counter, uptime minutes) — monotonic and reboot-aware,
// the same scheme the jam journal uses.
typedef struct {
    uint8_t  kind;        // evlog_kind_t
    uint16_t boot;        // NVS-backed boot counter at record time
    uint16_t uptime_min;  // device uptime at record time (minutes)
    union {
        struct { uint8_t band; int8_t peak_energy; uint16_t peak_rate; uint16_t duration_s; } jam;
        struct { uint8_t radio; uint8_t tracker_kind; int8_t rssi; uint16_t minutes; } follower;
        struct { uint8_t tracker_kind; uint8_t present; uint8_t baseline; } kind_alert;
        struct { uint8_t band; uint8_t flags; uint16_t pci; int16_t sig_x10; } cell;
        struct { uint8_t src; int8_t rssi; uint16_t freq_mhz; } drone;
        struct { uint8_t channel; int8_t rssi; char ssid[12]; } rogue_ap;
        struct { uint8_t maker, sure; int8_t rssi; } recorder;   // rec_maker_t, rec_sure_t
    } d;
} evlog_entry_t;

typedef struct {
    uint8_t       count;      // valid entries (<= EVLOG_CAP)
    uint8_t       head;       // next write index
    evlog_entry_t e[EVLOG_CAP];
} evlog_t;

// True for the kinds anyone nearby can fake: capped in the log and kept in their own file.
bool evlog_fakeable(uint8_t kind);

void evlog_init(evlog_t *l);
void evlog_append(evlog_t *l, const evlog_entry_t *e);
// Copy up to `max` entries, newest-first, into out. Returns the number copied.
int  evlog_read(const evlog_t *l, evlog_entry_t *out, int max);
int  evlog_count(const evlog_t *l);

// Keeps one kind of event from flooding the log. Start from EVLOG_RATE_INIT. `dropped` counts since boot.
typedef struct { uint8_t tokens; uint32_t last_ms; uint32_t dropped; } evlog_rate_t;
#define EVLOG_RATE_BURST     4
#define EVLOG_RATE_REFILL_MS 120000u
#define EVLOG_RATE_INIT      { EVLOG_RATE_BURST, 0, 0 }
// Bucket of 4, one token back every 120000 ms. False means drop.
bool evlog_rate_ok(evlog_rate_t *r, uint32_t now_ms);

// Names used in /api/events and events.jsonl.
const char *evlog_kind_name(uint8_t kind);
const char *evlog_tracker_name(uint8_t tracker_kind);
// One JSON object without newline, all fields of the entry's kind, same names as /api/events. SSID bytes outside
// 0x20..0x7E, quotes and backslashes are written as \u00XX. Returns the length, or -1 when buf is too small.
int  evlog_format_json(const evlog_entry_t *e, char *buf, size_t n);

#ifdef __cplusplus
}
#endif
