#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "drone_detect.h"

static void put_le_i32(uint8_t *p, int32_t v)
{
    uint32_t u = (uint32_t)v;
    p[0] = (uint8_t)(u & 0xFF);
    p[1] = (uint8_t)((u >> 8) & 0xFF);
    p[2] = (uint8_t)((u >> 16) & 0xFF);
    p[3] = (uint8_t)((u >> 24) & 0xFF);
}

static void put_le_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
}

// A frame as the driver hands it over: `head` bytes of header, then what the test puts there, then the FCS.
static uint8_t s_frame[2000];

// Remote ID with `msgs` messages in a pack, at `at` in s_frame. Returns its end.
static size_t put_pack(size_t at, int msgs)
{
    uint8_t *p = &s_frame[at];
    p[0] = 0x0D; p[1] = 1; p[2] = 0xF2; p[3] = 25; p[4] = (uint8_t)msgs;
    memcpy(&p[5 + 2], "RID-FAR-BACK", 12);              // Basic ID, then Locations
    for (int i = 1; i < msgs; i++) p[5 + 25 * i] = 0x10;
    return at + 5 + 25 * (size_t)msgs;
}

static bool beacon_found(size_t frame_len)
{
    static const uint8_t mac[6] = { 2, 1, 2, 3, 4, 5 };
    drone_state_t s;
    drone_rec_t r;
    drone_init(&s);
    return drone_ingest_wifi(&s, mac, -60, 6, &s_frame[36], drone_wifi_body_len((uint16_t)frame_len, 36), 1) &&
           drone_get_active(&s, &r, 1, 2) == 1 && r.src == DRONE_SRC_WIFI_RID && !strcmp(r.label, "RID-FAR-BACK");
}

static bool action_found(size_t frame_len)
{
    static const uint8_t mac[6] = { 2, 1, 2, 3, 4, 5 };
    drone_state_t s;
    drone_rec_t r;
    drone_init(&s);
    return drone_ingest_wifi_nan(&s, mac, -60, 6, &s_frame[24], drone_wifi_body_len((uint16_t)frame_len, 24), 1) &&
           drone_get_active(&s, &r, 1, 2) == 1 && !strcmp(r.label, "RID-FAR-BACK");
}

static void test_long_frames(void)
{
    // A beacon of 435 bytes: 160 of other elements, then a pack of 9 messages.
    memset(s_frame, 0, sizeof(s_frame));
    size_t at = 36;
    for (int i = 0; i < 3; i++) {
        s_frame[at] = 0x2D;
        s_frame[at + 1] = i ? 52 : 50;
        at += 2u + s_frame[at + 1];
    }
    size_t rid = at;
    s_frame[at] = 0xDD;
    s_frame[at + 1] = 3 + 5 + 225;
    memcpy(&s_frame[at + 2], "\xFA\x0B\xBC", 3);
    size_t end = put_pack(at + 5, 9);
    size_t len = end + 4;                               // the FCS
    assert(end - rid == 2u + s_frame[rid + 1] && len == 435);
    assert(beacon_found(len));
    // Cut anywhere: found only while the element is whole, and nothing behind the end is read.
    for (size_t n = 0; n < len; n++) assert(!beacon_found(n));
    // Lengths that lie: an element, and one before it, that reach over the end of the frame.
    s_frame[rid + 1]++;
    assert(!beacon_found(len));
    s_frame[rid + 1]--;
    s_frame[36 + 1] = 255;
    assert(!beacon_found(len));
    s_frame[36 + 1] = 50;
    assert(beacon_found(len));
    s_frame[rid + 5 + 4] = 200;                         // more messages than there is room for
    assert(beacon_found(len));

    // A NAN action frame with the service behind another attribute of 300 bytes.
    memset(s_frame, 0, sizeof(s_frame));
    memcpy(&s_frame[24], "\x04\x09\x50\x6F\x9A\x13", 6);
    s_frame[30] = 0x01;
    put_le_u16(&s_frame[31], 300);
    at = 33 + 300;
    s_frame[at] = 0x03;
    put_le_u16(&s_frame[at + 1], 5 + 75);
    len = put_pack(at + 3, 3) + 4;
    assert(action_found(len));
    for (size_t n = 0; n < len; n++) assert(!action_found(n));
    put_le_u16(&s_frame[at + 1], 5 + 75 + 1);
    assert(!action_found(len));
    put_le_u16(&s_frame[31], 65535);
    assert(!action_found(len));

    // The length itself: header and FCS taken off, never below nothing, never over a receive buffer.
    assert(drone_wifi_body_len(435, 36) == 395 && drone_wifi_body_len(40, 36) == 0);
    assert(drone_wifi_body_len(0, 36) == 0 && drone_wifi_body_len(41, 36) == 1);
    assert(drone_wifi_body_len(16383, 36) == WIFI_FRAME_MAX - 40);
}

// Remote ID says 0/0 for a position it does not have, and 0 for such a height.
static void test_unknown_position(void)
{
    drone_state_t s;
    drone_init(&s);
    uint8_t mac[6] = { 2, 0, 0, 0, 0, 1 }, adv[31] = { 30, 0x16, 0xFA, 0xFF, 0x0D, 1, 0x10 };
    drone_ingest_ble(&s, mac, -50, adv, sizeof(adv), 1000);
    assert(!s.tracks[0].has_loc && s.tracks[0].alt_m == 0);
    // The operator's position stands in for it, until the drone knows its own.
    adv[6] = 0x40;
    drone_ingest_ble(&s, mac, -50, adv, sizeof(adv), 1100);
    assert(!s.tracks[0].has_loc);
    put_le_i32(&adv[8], 451000000);
    put_le_i32(&adv[12], 251000000);
    drone_ingest_ble(&s, mac, -50, adv, sizeof(adv), 1200);
    assert(s.tracks[0].has_loc && s.tracks[0].lat_e7 == 451000000 && s.tracks[0].alt_m == 0);
    uint8_t loc[31] = { 30, 0x16, 0xFA, 0xFF, 0x0D, 1, 0x10 };
    drone_ingest_ble(&s, mac, -50, loc, sizeof(loc), 1300);
    assert(s.tracks[0].has_loc && s.tracks[0].lat_e7 == 451000000);
    put_le_i32(&loc[11], 452000000);
    put_le_i32(&loc[15], 252000000);
    drone_ingest_ble(&s, mac, -50, loc, sizeof(loc), 1400);
    assert(s.tracks[0].lat_e7 == 452000000 && s.tracks[0].alt_m == 0);   // height still unknown
    put_le_i32(&loc[11], 1000000000);                                   // 100 degrees north
    drone_ingest_ble(&s, mac, -50, loc, sizeof(loc), 1500);
    assert(s.tracks[0].lat_e7 == 452000000);
}

static void test_newest_and_makers(void)
{
    drone_state_t s;
    drone_init(&s);
    uint8_t near[6] = { 0x60, 0x60, 0x1F, 0, 0, 1 }, far[6] = { 0x38, 0x1D, 0x14, 0, 0, 2 };
    assert(drone_ingest_wifi(&s, near, -40, 6, NULL, 0, 1000));
    assert(drone_ingest_wifi(&s, far, -90, 11, NULL, 0, 1100));
    assert(!memcmp(drone_newest(&s)->id, far, 6) && drone_newest(&s)->freq_mhz == 2462);   // not the strongest
    static const uint8_t NOT[][3] = { { 0xEC, 0x5B, 0x73 }, { 0xE0, 0xB6, 0xF5 }, { 0x18, 0x73, 0x0F } };
    for (int i = 0; i < 3; i++) {
        uint8_t m[6] = { NOT[i][0], NOT[i][1], NOT[i][2], 0x12, 3, 4 };
        assert(!drone_ingest_wifi(&s, m, -50, 6, NULL, 0, 1200));
    }
    uint8_t yuneec[6] = { 0xE0, 0xB6, 0xF5, 0x83, 3, 4 };    // Yuneec has one sixteenth of this block
    assert(drone_ingest_wifi(&s, yuneec, -50, 6, NULL, 0, 1300));
}

int main(void)
{
    test_long_frames();
    drone_state_t s;
    drone_init(&s);
    uint8_t mac[6] = { 0xAA, 0xBB, 0xCC, 0x01, 0x02, 0x03 };

    // 1. BLE ASTM F3411 Basic ID
    uint8_t ble_basic[31] = {0};
    ble_basic[0] = 30; // len
    ble_basic[1] = 0x16;
    ble_basic[2] = 0xFA; ble_basic[3] = 0xFF;
    ble_basic[4] = 0x0D; // app code
    ble_basic[5] = 1;    // msg counter
    ble_basic[6] = 0x00; // Basic ID (type 0)
    memcpy(&ble_basic[8], "UAS-12345", 9);
    assert(drone_ingest_ble(&s, mac, -58, ble_basic, sizeof(ble_basic), 1000));
    // Repeat is NOT a rising edge
    assert(!drone_ingest_ble(&s, mac, -55, ble_basic, sizeof(ble_basic), 2000));

    // 2. BLE ASTM F3411 Location/Vector on same MAC
    uint8_t ble_loc[31] = {0};
    ble_loc[0] = 30;
    ble_loc[1] = 0x16;
    ble_loc[2] = 0xFA; ble_loc[3] = 0xFF;
    ble_loc[4] = 0x0D;
    ble_loc[5] = 2;
    ble_loc[6] = 0x10; // Location (type 1)
    put_le_i32(&ble_loc[11], 457537200); // 45.75372 deg (Timisoara)
    put_le_i32(&ble_loc[15], 212257100); // 21.22571 deg
    put_le_u16(&ble_loc[21], 2240);      // (2240/2)-1000 = 120 m
    assert(!drone_ingest_ble(&s, mac, -52, ble_loc, sizeof(ble_loc), 3000));

    drone_rec_t out[8];
    int n = drone_get_active(&s, out, 8, 4000);
    assert(n == 1);
    assert(strcmp(out[0].label, "UAS-12345") == 0);
    assert(out[0].has_loc);
    assert(out[0].lat_e7 == 457537200);
    assert(out[0].lon_e7 == 212257100);
    assert(out[0].alt_m == 120);

    // 3. Wi-Fi Beacon DJI OUI/SSID detection
    uint8_t dji_mac[6] = { 0x60, 0x60, 0x1F, 0x11, 0x22, 0x33 };
    uint8_t ies[] = { 0x00, 9, 'D','J','I','-','M','A','V','I','C' };
    assert(drone_ingest_wifi(&s, dji_mac, -65, 6, ies, sizeof(ies), 5000));

    // 4. Wi-Fi Beacon RemoteID vendor IE (FA:0B:BC)
    uint8_t rid_mac[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
    uint8_t rid_ie[32] = {0};
    rid_ie[0] = 0xDD; rid_ie[1] = 30;
    rid_ie[2] = 0xFA; rid_ie[3] = 0x0B; rid_ie[4] = 0xBC; rid_ie[5] = 0x0D;
    rid_ie[6] = 1;
    rid_ie[7] = 0x00;
    memcpy(&rid_ie[9], "RID-WIFI-9", 10);
    assert(drone_ingest_wifi(&s, rid_mac, -60, 11, rid_ie, sizeof(rid_ie), 6000));

    // 5. SDR SPEC flat-top 5.8 GHz VTX carrier detection
    sentinel_spec_t sp = {
        .center_mhz = 5800, .bw_mhz = 20, .peak_dbm = -50, .floor_dbm = -95,
        .nbins = 8,
        .bins = { -90, -55, -52, -50, -51, -54, -56, -92 }
    };
    assert(drone_ingest_spec(&s, &sp, 7000));
    assert(drone_get_active(&s, out, 8, 8000) == 4);

    // 6. Direct VTX ingest
    assert(drone_ingest_vtx(&s, 5740, 16, -48, 2, 9000));
    assert(drone_any_active(&s, 10000));

    // 7. OpenDroneID Message Pack (0xF) containing Basic ID (0x0) + Location (0x1)
    uint8_t pack_adv[3 + 3 + 1 + 3 + 50] = {0};
    // Build a Wi-Fi NAN Action frame carrying Message Pack
    uint8_t nan_body[6 + 3 + 2 + 3 + 50] = {0};
    nan_body[0] = 0x04; nan_body[1] = 0x09; // Public Action
    nan_body[2] = 0x50; nan_body[3] = 0x6F; nan_body[4] = 0x9A; nan_body[5] = 0x13; // NAN SDF
    nan_body[6] = 0x03; // Service Descriptor attr
    uint16_t alen = (uint16_t)(2 + 3 + 50);
    put_le_u16(&nan_body[7], alen);
    nan_body[9]  = 0x0D; // OpenDroneID app code
    nan_body[10] = 0x01; // msg counter
    nan_body[11] = 0xF0; // Message Pack (type 0xF)
    nan_body[12] = 25;   // single msg size
    nan_body[13] = 2;    // msg count
    // Msg 0: Basic ID
    nan_body[14] = 0x00;
    memcpy(&nan_body[16], "NAN-DRONE-7", 11);
    // Msg 1: Location
    nan_body[39] = 0x10;
    put_le_i32(&nan_body[44], 457500000);
    put_le_i32(&nan_body[48], 212300000);
    put_le_u16(&nan_body[54], 2160); // 80 m
    (void)pack_adv;
    uint8_t nan_mac[6] = { 0x99, 0x88, 0x77, 0x66, 0x55, 0x44 };
    assert(drone_ingest_wifi_nan(&s, nan_mac, -70, 6, nan_body, sizeof(nan_body), 10500));
    int n_nan = drone_get_active(&s, out, 8, 10600);
    bool found_nan = false;
    for (int i = 0; i < n_nan; i++) {
        if (out[i].src == DRONE_SRC_WIFI_NAN) {
            assert(strcmp(out[i].label, "NAN-DRONE-7") == 0);
            assert(out[i].has_loc);
            assert(out[i].lat_e7 == 457500000);
            assert(out[i].lon_e7 == 212300000);
            assert(out[i].alt_m == 80);
            found_nan = true;
        }
    }
    assert(found_nan);

    test_unknown_position();
    test_newest_and_makers();

    // 8. Staleness expiry (> 120s)
    assert(!drone_any_active(&s, 10500 + 130000));

    printf("OK\n");
    return 0;
}
