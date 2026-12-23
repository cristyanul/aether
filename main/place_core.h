// Whether Aether is still in the same place, judged by the Wi-Fi access points around it: they stay where they
// are, while the phones around a café table come and go. Pure logic, host-tested. One window is one scene.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PLACE_ANCHORS 8   // the strongest access points stand for a place
#define PLACE_LEAST   3   // fewer say nothing

typedef enum { PLACE_UNKNOWN = 0, PLACE_SAME, PLACE_NEW } place_t;

typedef struct { uint8_t id[6]; int8_t rssi; bool heard; } place_ap_t;

typedef struct {
    place_ap_t ref[PLACE_ANCHORS];   // the place we are in; `heard`: in this window
    place_ap_t now[PLACE_ANCHORS];   // the strongest of this window
    uint8_t    nref, nnow;
    bool       spoiled;              // the radio was not free to go through the channels in this window
} place_state_t;                     // all zero is a valid start

void    place_heard(place_state_t *p, const uint8_t bssid[6], int8_t rssi);
void    place_spoil(place_state_t *p);
place_t place_judge(const place_state_t *p);
// Ends the window. `moved`: we did move, whoever found out, so what was heard now is the new place.
void    place_next(place_state_t *p, bool moved);

#ifdef __cplusplus
}
#endif
