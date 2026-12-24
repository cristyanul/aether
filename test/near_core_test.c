// What is around: who sent a frame and in which network, what is kept, and what gives way when it is full.
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "near_core.h"

static near_t t;

static const near_dev_t *find(uint8_t last)
{
    for (int i = 0; i < NEAR_MAX; i++) if (t.dev[i].kind && t.dev[i].id[5] == last) return &t.dev[i];
    return NULL;
}

static void put(uint8_t kind, uint8_t last, int8_t rssi, uint8_t channel, uint32_t bytes, uint32_t now)
{
    near_dev_t d = { .kind = kind, .id = { 2, 0, 0, 0, 0, last }, .rssi = rssi, .channel = channel, .bytes = bytes };
    near_put(&t, &d, now);
}

int main(void)
{
    static const uint8_t A[6] = { 2, 0, 0, 0, 0, 0xA }, B[6] = { 2, 0, 0, 0, 0, 0xB }, C[6] = { 2, 0, 0, 0, 0, 0xC };
    static const uint8_t none[6] = { 0 };
    near_dev_t d;
    uint8_t f[80] = { 0x08 };
    memcpy(&f[4], A, 6); memcpy(&f[10], B, 6); memcpy(&f[16], C, 6);

    // Data: to the access point, from it, between two, and direct.
    f[1] = 0x41;   // protected
    assert(near_from_wifi(&d, f, 24, 6) && d.kind == NEAR_WIFI && !memcmp(d.id, B, 6) && !memcmp(d.net, A, 6) && d.channel == 6);
    f[1] = 2;
    assert(near_from_wifi(&d, f, 24, 6) && d.kind == NEAR_AP && !memcmp(d.id, B, 6) && !memcmp(d.net, none, 6) && !d.told);
    f[1] = 3;
    assert(near_from_wifi(&d, f, 24, 6) && d.kind == NEAR_WIFI && !memcmp(d.net, none, 6));
    f[0] = 0x88; f[1] = 0;
    assert(near_from_wifi(&d, f, 24, 6) && !memcmp(d.net, C, 6));
    assert(!near_from_wifi(&d, f, 23, 6));
    f[10] |= 1;
    assert(!near_from_wifi(&d, f, 24, 6));         // no device has a group address
    f[10] &= 0xFE;
    f[0] = 0xB4;
    assert(!near_from_wifi(&d, f, 24, 6));         // control
    f[0] = 0x40;                                   // probe request: to every network
    memset(&f[16], 0xFF, 6);
    assert(near_from_wifi(&d, f, 24, 6) && d.kind == NEAR_WIFI && !memcmp(d.net, none, 6));

    // A beacon: its name and its own channel, not the one it was heard on.
    f[0] = 0x80;
    memcpy(&f[36], "\x00\x04" "a\"\xff<" "\x03\x01\x0b", 9);
    assert(near_from_wifi(&d, f, 45, 10) && d.kind == NEAR_AP && d.told && d.channel == 11);
    assert(d.name_len == 4 && !memcmp(d.name, "a\"\xff<", 4));
    assert(near_from_wifi(&d, f, 41, 10) && !d.name_len && d.channel == 10);   // cut inside the name
    assert(near_from_wifi(&d, f, 30, 10) && !d.name_len);
    f[37] = 40;                                    // longer than a name can be
    assert(near_from_wifi(&d, f, 80, 10) && d.name_len == 32);
    memset(&f[36], 0, 44);
    f[37] = 8;                                     // hidden
    assert(near_from_wifi(&d, f, 80, 10) && !d.name_len);

    near_from_ble(&d, B, (const uint8_t *)"\x02\x01\x06\x04\x09Tag", 8);
    assert(d.kind == NEAR_BLE && d.name_len == 3 && !memcmp(d.name, "Tag", 3));
    near_from_ble(&d, B, (const uint8_t *)"\x02\x01\x06\x09\x09Tag", 8);   // says more than there is
    assert(!d.name_len);
    near_from_ble(&d, B, (const uint8_t *)"\x01\x09", 2);
    assert(!d.name_len);
    near_from_ble(&d, B, NULL, 0);
    assert(!memcmp(d.id, B, 6));

    // One entry for each device: the strongest channel until a beacon names it, bytes that stop at the top.
    put(NEAR_WIFI, 1, -60, 5, 100, 0);
    put(NEAR_WIFI, 1, -50, 6, 100, 1);
    put(NEAR_WIFI, 1, -70, 7, 100, 2);
    const near_dev_t *e = find(1);
    assert(e->channel == 6 && e->rssi == -70 && e->best == -50 && e->bytes == 300 && e->last_ms == 2);
    near_dev_t b = { .kind = NEAR_AP, .id = { 2, 0, 0, 0, 0, 1 }, .name = "net", .name_len = 3, .channel = 9,
                     .told = true, .rssi = -80, .bytes = UINT32_MAX };
    near_put(&t, &b, 3);
    put(NEAR_WIFI, 1, -40, 5, 1, 4);               // knows less than the beacon
    assert(e->kind == NEAR_AP && e->channel == 9 && e->name_len == 3 && e->bytes == UINT32_MAX && e->best == -40);
    assert(near_channel(&t, e->id) == 9 && !near_channel(&t, A));
    put(NEAR_BLE, 1, -40, 0, 1, 5);                // the same number on the other radio is another device
    assert(t.dev[1].kind == NEAR_BLE && near_channel(&t, e->id) == 9);

    // Gone after 5 minutes.
    put(NEAR_WIFI, 2, -60, 1, 1, 4 + NEAR_KEEP_MS);
    assert(find(1));
    put(NEAR_WIFI, 2, -60, 1, 1, 6 + NEAR_KEEP_MS);
    assert(!find(1) && find(2));

    // Full: only a stronger one gets in, for the weakest.
    memset(&t, 0, sizeof(t));
    for (int i = 0; i < NEAR_MAX; i++) put(NEAR_WIFI, (uint8_t)(i + 1), (int8_t)(-40 - i), 1, 1, 10);
    put(NEAR_WIFI, 100, -87, 1, 1, 11);
    assert(!find(100) && find(NEAR_MAX));
    put(NEAR_WIFI, 101, -60, 1, 1, 12);
    assert(find(101) && !find(NEAR_MAX) && find(NEAR_MAX - 1));
    put(NEAR_WIFI, NEAR_MAX - 1, -90, 1, 1, 13);   // one that is there stays, weak or not
    assert(find(NEAR_MAX - 1)->rssi == -90);
    put(NEAR_WIFI, 102, -95, 1, 1, 14 + NEAR_KEEP_MS);   // the old ones are gone: there is room
    assert(find(102));
    printf("OK\n");
    return 0;
}
