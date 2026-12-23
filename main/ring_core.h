// Make a tag play its sound: what to write where, and what its answers mean. Three ways are known: the common
// one of the IETF draft "Detecting Unwanted Location Trackers" (3.13), an older one of Apple's network, and the
// AirTag's own; the last two as published by the AirGuard project. Pure logic, host-tested.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    RING_NONE = 0,
    RING_CONNECTING, RING_ASKING, RING_PLAYING,   // busy
    RING_DONE,          // it said that it has played, or closed the link as an AirTag does
    RING_NOT_FOUND,     // no connection: out of range, or its address has changed
    RING_UNSUPPORTED,   // none of the three ways
    RING_REFUSED,       // it does not play now: its owner is near, for one
    RING_LOST,          // the link broke
} ring_state_t;

#define RING_CONNECT_MS 15000
#define RING_ASK_MS     15000
#define RING_PLAY_MS    32000   // it plays for 5 to 30 s

typedef struct {
    uint8_t svc[16];            // least significant byte first, as in the air
    uint8_t svc_len;            // 2 or 16
    uint8_t chr[16];
    uint8_t start[3], start_len;
    uint8_t skip;               // bytes in front of the opcode in its answers
    bool    answers;            // tells how it went; the others close the link when done
} ring_way_t;

#define RING_WAYS 3
extern const ring_way_t RING_WAY[RING_WAYS];   // to be tried in this order

const char *ring_state_name(uint8_t s);
bool        ring_busy(uint8_t s);
// The new state after a message from the tag while asking or playing.
ring_state_t ring_answer(const ring_way_t *w, ring_state_t now, const uint8_t *msg, size_t n);

#ifdef __cplusplus
}
#endif
