// Host unit tests for tracker_classify (tracker_id.c).
//   gcc test/tracker_id_test.c main/tracker_id.c -I main -o /tmp/trk_test && /tmp/trk_test

#include "tracker_id.h"
#include <stdio.h>
#include <string.h>

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static void test_find_my_separated(void)
{
    // AD: len, type=0xFF mfg, company 0x004C, payload type 0x12, len 0x19, + body.
    uint8_t adv[32];
    int i = 0;
    adv[i++] = 0x1e;                 // AD length = 1 + 29
    adv[i++] = 0xFF;                 // Manufacturer Specific Data
    adv[i++] = 0x4C; adv[i++] = 0x00;// Apple
    adv[i++] = 0x12; adv[i++] = 0x19;// Find My separated, len 25
    for (int k = 0; k < 25; k++) adv[i++] = (uint8_t)(0xA0 + k); // opaque key/status
    CHECK(tracker_classify(adv, (uint8_t)i) == DC_TRK_APPLE_FINDMY);
}

static void test_samsung_smarttag(void)
{
    uint8_t adv[] = { 0x03, 0x16, 0x5A, 0xFD };   // Service Data UUID 0xFD5A
    CHECK(tracker_classify(adv, sizeof(adv)) == DC_TRK_SAMSUNG);
}

static void test_tile(void)
{
    uint8_t adv[] = { 0x03, 0x16, 0xED, 0xFE };   // Service Data UUID 0xFEED
    CHECK(tracker_classify(adv, sizeof(adv)) == DC_TRK_TILE);
}

static void test_galaxy_phone_is_not_a_tracker(void)
{
    // Samsung company id 0x0075 with arbitrary payload — a phone/earbud, NOT a tag.
    uint8_t adv[] = { 0x06, 0xFF, 0x75, 0x00, 0x42, 0x01, 0x99 };
    CHECK(tracker_classify(adv, sizeof(adv)) == DC_TRK_NONE);
}

static void test_apple_nearby_is_not_a_tracker(void)
{
    // Apple "nearby" 0x10 (handoff/continuity), not a separated Find My tag.
    uint8_t adv[] = { 0x07, 0xFF, 0x4C, 0x00, 0x10, 0x05, 0x01, 0x02, 0x03 };
    CHECK(tracker_classify(adv, sizeof(adv)) == DC_TRK_NONE);
}

static void test_junk_and_empty(void)
{
    uint8_t junk[] = { 0x02, 0x01, 0x06, 0x05, 0x09, 'h', 'i', '!' }; // flags + name
    CHECK(tracker_classify(junk, sizeof(junk)) == DC_TRK_NONE);
    CHECK(tracker_classify(NULL, 0) == DC_TRK_NONE);
    uint8_t bad[] = { 0xFF, 0x16, 0x01 };   // length byte overruns buffer -> no crash, NONE
    CHECK(tracker_classify(bad, sizeof(bad)) == DC_TRK_NONE);
}

// ---- DULT separated-state (tracker_identify) ----

static void test_identify_apple_separated_flag(void)
{
    uint8_t adv[32];
    int i = 0;
    adv[i++] = 0x1e; adv[i++] = 0xFF; adv[i++] = 0x4C; adv[i++] = 0x00;
    adv[i++] = 0x12; adv[i++] = 0x19;
    for (int k = 0; k < 25; k++) adv[i++] = (uint8_t)(0xA0 + k);
    uint8_t id = tracker_identify(adv, (uint8_t)i);
    CHECK((id & TRK_KIND_MASK) == DC_TRK_APPLE_FINDMY);
    CHECK(id & TRK_F_SEPARATED);                  // offline-finding = separated
}

static void test_identify_samsung_separated_flag(void)
{
    // The low three bits of the first data byte: 2 and 3 are "lost for a while", the rest is with or just off
    // its owner. The higher bits say other things.
    for (int state = 0; state < 8; state++) {
        uint8_t adv[] = { 0x04, 0x16, 0x5A, 0xFD, (uint8_t)(0x10 | state) };
        uint8_t id = tracker_identify(adv, sizeof(adv));
        CHECK((id & TRK_KIND_MASK) == DC_TRK_SAMSUNG);
        CHECK(!!(id & TRK_F_SEPARATED) == (state == 2 || state == 3));
    }
    uint8_t bare[] = { 0x03, 0x16, 0x5A, 0xFD };
    CHECK(tracker_identify(bare, sizeof(bare)) == DC_TRK_SAMSUNG);
}

static void test_identify_tile_not_separated(void)
{
    uint8_t adv[] = { 0x03, 0x16, 0xED, 0xFE };   // Tile — separation not encoded
    uint8_t id = tracker_identify(adv, sizeof(adv));
    CHECK((id & TRK_KIND_MASK) == DC_TRK_TILE);
    CHECK(!(id & TRK_F_SEPARATED));
}

static void test_classify_still_returns_bare_kind(void)
{
    uint8_t adv[] = { 0x03, 0x16, 0x5A, 0xFD };
    CHECK(tracker_classify(adv, sizeof(adv)) == DC_TRK_SAMSUNG);   // no flag bits
}

static void test_google_fmdn_nearby_and_separated(void)
{
    uint8_t nearby[] = { 0x04, 0x16, 0xAA, 0xFE, 0x40 };
    uint8_t sep[]    = { 0x04, 0x16, 0xAA, 0xFE, 0x41 };
    uint8_t id1 = tracker_identify(nearby, sizeof(nearby));
    CHECK((id1 & TRK_KIND_MASK) == DC_TRK_GOOGLE_FMDN);
    CHECK(!(id1 & TRK_F_SEPARATED));
    uint8_t id2 = tracker_identify(sep, sizeof(sep));
    CHECK((id2 & TRK_KIND_MASK) == DC_TRK_GOOGLE_FMDN);
    CHECK(id2 & TRK_F_SEPARATED);
    CHECK(tracker_classify(sep, sizeof(sep)) == DC_TRK_GOOGLE_FMDN);
}

static void test_dult_and_chipolo(void)
{
    // Service 0xFCB2, then the network, then the near-owner bit.
    static const struct { uint8_t net, near, want; } D[] = {
        { 1, 0, DC_TRK_APPLE_FINDMY | TRK_F_SEPARATED }, { 1, 1, DC_TRK_APPLE_FINDMY },
        { 2, 0, DC_TRK_GOOGLE_FMDN | TRK_F_SEPARATED },  { 2, 0xFF, DC_TRK_GOOGLE_FMDN },
        { 9, 0xFE, DC_TRK_OTHER | TRK_F_SEPARATED },
    };
    for (size_t i = 0; i < sizeof(D) / sizeof(D[0]); i++) {
        uint8_t adv[] = { 0x05, 0x16, 0xB2, 0xFC, D[i].net, D[i].near };
        CHECK(tracker_identify(adv, sizeof(adv)) == D[i].want);
    }
    uint8_t cut[] = { 0x04, 0x16, 0xB2, 0xFC, 1 };          // too short to say anything
    CHECK(tracker_identify(cut, sizeof(cut)) == DC_TRK_NONE);
    uint8_t other[]   = { 0x05, 0x16, 0x44, 0xFE, 1, 0 };   // 0xFE44 belongs to a phone company
    CHECK(tracker_identify(other, sizeof(other)) == DC_TRK_NONE);
    uint8_t chipolo[] = { 0x03, 0x16, 0x33, 0xFE };
    CHECK(tracker_identify(chipolo, sizeof(chipolo)) == DC_TRK_CHIPOLO);
    uint8_t tile2[]   = { 0x03, 0x16, 0xEC, 0xFE };
    CHECK(tracker_identify(tile2, sizeof(tile2)) == DC_TRK_TILE);
    // The service named in a list, without data.
    uint8_t tile3[]   = { 0x02, 0x01, 0x06, 0x05, 0x03, 0x0F, 0x18, 0xED, 0xFE };
    CHECK(tracker_identify(tile3, sizeof(tile3)) == DC_TRK_TILE);
}

int main(void)
{
    test_find_my_separated();
    test_samsung_smarttag();
    test_tile();
    test_galaxy_phone_is_not_a_tracker();
    test_apple_nearby_is_not_a_tracker();
    test_junk_and_empty();
    test_identify_apple_separated_flag();
    test_identify_samsung_separated_flag();
    test_identify_tile_not_separated();
    test_classify_still_returns_bare_kind();
    test_google_fmdn_nearby_and_separated();
    test_dult_and_chipolo();
    if (g_fail) { printf("%d CHECK(s) FAILED\n", g_fail); return 1; }
    printf("OK\n");
    return 0;
}
