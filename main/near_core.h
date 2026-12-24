// What is around: every device heard lately, to pick one and walk to it (find_core.h). In RAM only, never
// stored, logged or exported. Pure logic, host-tested.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NEAR_MAX     48
#define NEAR_KEEP_MS 300000u   // not heard for this long: gone

typedef enum { NEAR_NONE = 0, NEAR_AP, NEAR_WIFI, NEAR_BLE } near_kind_t;

typedef struct {
    uint8_t  kind;        // near_kind_t, NEAR_NONE is a free place
    uint8_t  id[6];       // in frame order
    uint8_t  net[6];      // NEAR_WIFI: the access point it uses, zeros when not known
    uint8_t  name[32];    // as sent, any bytes: a network's or a Bluetooth name, not ended by a zero
    uint8_t  name_len;
    uint8_t  channel;     // Wi-Fi: the one a beacon named, else where it was heard strongest
    bool     told;        // `channel` is from a beacon
    int8_t   rssi, best;
    uint32_t bytes;       // heard; stops at the top
    uint32_t last_ms;
} near_dev_t;

typedef struct { near_dev_t dev[NEAR_MAX]; } near_t;

// Who sent a frame, as an entry for near_put. False when it is of no use. `len`: readable bytes, no FCS.
bool near_from_wifi(near_dev_t *d, const uint8_t *f, size_t len, uint8_t heard_on);
void near_from_ble(near_dev_t *d, const uint8_t mac[6], const uint8_t *adv, size_t len);
// `d` with its rssi and bytes set.
void near_put(near_t *t, const near_dev_t *d, uint32_t now_ms);
// The channel to look for a Wi-Fi device on, 0 not known.
uint8_t near_channel(const near_t *t, const uint8_t id[6]);

#ifdef __cplusplus
}
#endif
