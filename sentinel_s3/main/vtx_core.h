// vtx_core.h — What counts as a drone in the S3's short looks: a control link that hops (ELRS), and a video
// signal outside 2.4 GHz. Pure C (host-tested): sdr_spec.c brings what each look showed.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define FHSS_BURSTS     12
#define FHSS_GAP_US     3100    // least time between two bursts: longer than any Bluetooth packet (2.9 ms)
#define FHSS_SWEEPS     5       // channels are collected over this many sweeps
#define FHSS_CHANNELS   3       // and this many make a control link
#define SPOT_SWEEPS     3       // loud this often in a row is video

// When the bursts of a sweep start, from the first. Uneven: a spacing that is a multiple of the packet
// interval would meet the same part of every packet, or the same pause.
extern const uint16_t fhss_at_us[FHSS_BURSTS];

// Zeroed is valid: nothing seen yet.
typedef struct {
    uint16_t seen[FHSS_SWEEPS];     // channels (bits) that two bursts in a row showed, per sweep
    uint8_t  sweep;                 // the present one
    int8_t   prev;                  // the burst before showed this channel, -1 none
} fhss_t;

void fhss_begin(fhss_t *f);             // a new sweep, in place of the oldest
bool fhss_burst(fhss_t *f, int ch);     // channel 0..15 or -1; true when the burst before showed it too
bool fhss_found(const fhss_t *f);       // after the last burst: a control link, seen in this sweep too

// One look at a spot outside 2.4 GHz. *run is that spot's memory. A lost look is not a loud one.
bool spot_steady(uint8_t *run, bool loud);
