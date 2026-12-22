// own_decoys.h — Pure-C memory of the addresses our own S3 decoys advertise, so
// the C6 does not count them as other devices. Times are wrapping milliseconds.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OWN_DECOY_MAX    32
#define OWN_DECOY_TTL_MS (20u * 60u * 1000u)

typedef struct {
    uint8_t  addr[OWN_DECOY_MAX][6];
    uint32_t last_ms[OWN_DECOY_MAX];
    int      n;
} own_decoys_t;

// Add or refresh; evicts the oldest when full.
void own_decoys_note(own_decoys_t *t, const uint8_t addr[6], uint32_t now_ms);
bool own_decoys_match(const own_decoys_t *t, const uint8_t addr[6], uint32_t now_ms);

#ifdef __cplusplus
}
#endif
