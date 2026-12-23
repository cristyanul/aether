// vtx_core.h — What counts as a drone in the S3's short looks: a control link that hops (ELRS), and a video
// signal outside 2.4 GHz. Pure C (host-tested): sdr_spec.c brings what each look showed.
#pragma once

#include <stdbool.h>
#include <stdint.h>

// What the S3 is tuned to for the bursts, and what it reports for any control link: the C6 takes another
// frequency for another drone, and a link that hops has none of its own.
#define FHSS_MHZ        2440
#define FHSS_BURSTS     14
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
    uint8_t  hits[FHSS_SWEEPS];     // bursts with a signal
    uint8_t  pairs[FHSS_SWEEPS];    // ... on the channel of the burst before
    uint8_t  between[FHSS_SWEEPS];  // ... that lay between two whole MHz
    uint8_t  sweep;                 // the present one
    int8_t   prev;                  // the burst before showed this channel, -1 none
} fhss_t;

// The narrow signal in a burst's spectrum (SPEC_FFT_N bins of 40 MS/s, DC in the middle), if there is one:
// its centre in kHz from the tuned frequency, and its peak bin's power.
bool fhss_peak(const float *psd, int *khz, float *power);

void fhss_begin(fhss_t *f);                 // a new sweep, in place of the oldest
// A burst with a signal there, tuned to a whole even MHz. True when the burst before showed the channel too.
bool fhss_burst(fhss_t *f, int khz);
void fhss_no_burst(fhss_t *f);              // a burst without
bool fhss_found(const fhss_t *f);           // after the last burst: a control link, seen in this sweep too

// One look at a spot outside 2.4 GHz. *run is that spot's memory. A lost look is not a loud one.
bool spot_steady(uint8_t *run, bool loud);
