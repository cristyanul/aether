// Find it: walk one chosen device down by its signal. The status light blinks faster the stronger it gets; the
// web page is closed meanwhile and sensing goes on. Pure logic, host-tested.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FIND_SILENT_MS  10000u    // not heard for this long: the light says so
#define FIND_GIVE_UP_MS 900000u   // and after this long the search ends
#define FIND_FAR_DBM    (-95)     // the slowest blink
#define FIND_NEAR_DBM   (-40)     // the fastest
#define FIND_SLOW_MS    1500
#define FIND_FAST_MS    120

typedef enum { FIND_OFF = 0, FIND_ASKED, FIND_RUNNING, FIND_DONE } find_mode_t;

typedef struct {
    uint8_t  mode;         // find_mode_t
    uint8_t  radio;        // dc_radio_t
    uint8_t  id[6];        // in frame order
    uint8_t  channel;      // Wi-Fi: where it was heard last, first the one asked with; 0 not known
    bool     heard;
    int16_t  level_x16;    // smoothed dBm
    int8_t   best;
    uint32_t last_ms;      // heard last; the start while it was not heard yet
} find_t;

void find_ask(find_t *f, uint8_t radio, const uint8_t id[6], uint8_t channel);   // Wi-Fi: 0 not known
void find_go(find_t *f, uint32_t now_ms);    // the page was closed: starts what was asked for
void find_stop(find_t *f);                   // the page was opened
void find_heard(find_t *f, uint8_t radio, const uint8_t id[6], int8_t rssi, uint8_t channel, uint32_t now_ms);
void find_moved(find_t *f, const uint8_t id[6]);   // the same device under a new address
bool find_running(find_t *f, uint32_t now_ms);
// How long from one blink to the next, 0 when it was not heard lately.
uint16_t find_blink_ms(const find_t *f, uint32_t now_ms);

#ifdef __cplusplus
}
#endif
