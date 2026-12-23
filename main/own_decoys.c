// own_decoys.c — see own_decoys.h.

#include "own_decoys.h"

#include <string.h>

static int find(const own_decoys_t *t, const uint8_t addr[6])
{
    for (int i = 0; i < t->n; i++) {
        if (memcmp(t->addr[i], addr, 6) == 0) return i;
    }
    return -1;
}

void own_decoys_note(own_decoys_t *t, const uint8_t addr[6], uint32_t now_ms)
{
    int i = find(t, addr);
    if (i < 0 && t->n < OWN_DECOY_MAX) i = t->n++;
    if (i < 0) {
        i = 0;
        for (int k = 1; k < t->n; k++) {
            if ((uint32_t)(now_ms - t->last_ms[k]) > (uint32_t)(now_ms - t->last_ms[i])) i = k;
        }
    }
    memcpy(t->addr[i], addr, 6);
    t->last_ms[i] = now_ms;
}

bool own_decoys_match(const own_decoys_t *t, const uint8_t addr[6], uint32_t now_ms)
{
    int i = find(t, addr);
    return i >= 0 && (uint32_t)(now_ms - t->last_ms[i]) <= OWN_DECOY_TTL_MS;
}
