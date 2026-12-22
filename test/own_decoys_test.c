#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "own_decoys.h"

// Distinct address per index.
static const uint8_t *adr(int i)
{
    static uint8_t a[6];
    memcpy(a, (uint8_t[6]){ 0x11, 0x22, 0x33, 0x44, (uint8_t)i, 0xC6 }, 6);
    return a;
}

int main(void)
{
    own_decoys_t t = {0};
    assert(!own_decoys_match(&t, adr(0), 0));

    // 1. Match, byte order, TTL edge
    own_decoys_note(&t, adr(0), 1000);
    assert(own_decoys_match(&t, adr(0), 1000));
    uint8_t rev[6];
    for (int i = 0; i < 6; i++) rev[i] = adr(0)[5 - i];
    assert(!own_decoys_match(&t, rev, 1000));
    assert(own_decoys_match(&t, adr(0), 1000 + OWN_DECOY_TTL_MS));
    assert(!own_decoys_match(&t, adr(0), 1000 + OWN_DECOY_TTL_MS + 1));

    // 2. A full table drops only the oldest
    memset(&t, 0, sizeof(t));
    for (int i = 0; i <= OWN_DECOY_MAX; i++) own_decoys_note(&t, adr(i), 100u + (uint32_t)i);
    assert(t.n == OWN_DECOY_MAX);
    assert(!own_decoys_match(&t, adr(0), 200));
    for (int i = 1; i <= OWN_DECOY_MAX; i++) assert(own_decoys_match(&t, adr(i), 200));

    // 3. A refresh protects an old entry from eviction
    memset(&t, 0, sizeof(t));
    for (int i = 0; i < OWN_DECOY_MAX; i++) own_decoys_note(&t, adr(i), 100u + (uint32_t)i);
    own_decoys_note(&t, adr(0), 500);
    assert(t.n == OWN_DECOY_MAX);
    own_decoys_note(&t, adr(OWN_DECOY_MAX), 501);
    assert(own_decoys_match(&t, adr(0), 600));
    assert(!own_decoys_match(&t, adr(1), 600));

    // 4. Millisecond counter wrap
    memset(&t, 0, sizeof(t));
    own_decoys_note(&t, adr(0), 0xFFFFFF00u);
    assert(own_decoys_match(&t, adr(0), 0x100u));
    assert(!own_decoys_match(&t, adr(0), 0xFFFFFF00u + OWN_DECOY_TTL_MS + 1u));
    // Eviction judges age, not the raw timestamp.
    for (int i = 1; i < OWN_DECOY_MAX; i++) own_decoys_note(&t, adr(i), 0x10u + (uint32_t)i);
    own_decoys_note(&t, adr(OWN_DECOY_MAX), 0x200u);
    assert(!own_decoys_match(&t, adr(0), 0x300u));
    assert(own_decoys_match(&t, adr(1), 0x300u));

    printf("OK\n");
    return 0;
}
