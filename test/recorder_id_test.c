// Recording devices: by address, by Bluetooth ids, by name, and when there is something to tell.
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "recorder_id.h"

static bool is(rec_hit_t h, int maker, int sure) { return h.maker == maker && h.sure == sure; }

int main(void)
{
    static const uint8_t flock[6] = { 0xB4, 0x1E, 0x52, 1, 2, 3 }, phone[6] = { 0xDA, 0x11, 2, 3, 4, 5 };
    static const uint8_t axis[6] = { 0xAC, 0xCC, 0x8E, 1, 2, 3 };
    assert(is(rec_wifi(flock, NULL, 0), REC_M_FLOCK, REC_SURE));
    assert(is(rec_wifi(axis, "Lobby", 5), REC_M_AXIS, REC_LIKELY));
    assert(is(rec_wifi(phone, "Flock-1A2B3C", 12), REC_M_FLOCK, REC_MAYBE));
    assert(is(rec_wifi(phone, "Flock-of-seagulls", 17), 0, 0) && is(rec_wifi(phone, "flock-", 6), 0, 0));
    assert(is(rec_wifi(phone, NULL, 0), 0, 0));

    // A made-up Bluetooth address may look like a maker's.
    assert(is(rec_ble(flock, true, NULL, 0), 0, 0) && is(rec_ble(flock, false, NULL, 0), REC_M_FLOCK, REC_SURE));
    static const uint8_t meta[] = { 2, 1, 6, 5, 0x16, 0x5F, 0xFD, 1, 2 };
    assert(is(rec_ble(phone, true, meta, sizeof(meta)), REC_M_META, REC_LIKELY));
    static const uint8_t list[] = { 5, 0x03, 0x0A, 0x18, 0x81, 0xFC };
    assert(is(rec_ble(phone, true, list, sizeof(list)), REC_M_AXON, REC_SURE));
    static const uint8_t data[] = { 5, 0x16, 0x0A, 0x18, 0x81, 0xFC };      // 81 FC is data here, no service
    assert(is(rec_ble(phone, true, data, sizeof(data)), 0, 0));
    static const uint8_t taser[] = { 4, 0xFF, 0x4D, 0x03, 9 };
    assert(is(rec_ble(phone, true, taser, sizeof(taser)), REC_M_AXON, REC_SURE));
    // Cut anywhere, from a buffer of its own so that a sanitizer sees a read past the end.
    for (size_t n = 0; n < sizeof(meta); n++) {
        uint8_t cut[sizeof(meta)];
        memcpy(cut, meta, n);
        assert(is(rec_ble(phone, true, cut, n), 0, 0));
    }

    // Told once, again when it is surer, and again after it was gone.
    static rec_state_t s;
    rec_hit_t maybe = { REC_M_FLOCK, REC_MAYBE }, sure = { REC_M_FLOCK, REC_SURE }, none = { 0, 0 };
    assert(!rec_ingest(&s, none, 0, phone, -50, 1000));
    assert(rec_ingest(&s, maybe, 1, phone, -50, 1000) && !rec_ingest(&s, maybe, 1, phone, -60, 2000));
    assert(rec_ingest(&s, sure, 1, flock, -40, 3000) && !rec_ingest(&s, sure, 1, flock, -40, 4000));
    assert(!rec_ingest(&s, maybe, 1, phone, -70, 5000) && s.m[REC_M_FLOCK].sure == REC_SURE);
    assert(rec_around(&s, REC_M_FLOCK, 5000 + REC_GONE_MS) && !rec_around(&s, REC_M_FLOCK, 5001 + REC_GONE_MS));
    assert(!rec_around(&s, REC_M_AXON, 5000));
    assert(rec_ingest(&s, maybe, 1, phone, -50, 5001 + REC_GONE_MS) && s.m[REC_M_FLOCK].sure == REC_MAYBE);

    // One word for all of them that fits an alert.
    for (uint8_t m = 0; m < REC_M_COUNT; m++) assert(rec_maker_name(m) && rec_what(m) && strlen(rec_what(m)) < 32);
    assert(!strcmp(rec_maker_name(255), "unknown") && !strcmp(rec_sure_name(REC_SURE), "sure"));
    printf("OK\n");
    return 0;
}
