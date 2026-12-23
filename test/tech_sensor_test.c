#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "tech_sensor.h"

int main(void)
{
    tech_state_t s;
    tech_init(&s);

    uint8_t bssid_legit[6] = { 0x10, 0x20, 0x30, 0x40, 0x50, 0x60 };
    uint8_t bssid_evil[6]  = { 0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0x01 };
    uint8_t bssid_cam[6]   = { 0xAA, 0x11, 0x22, 0x33, 0x44, 0x55 };
    uint8_t bssid_iot[6]   = { 0xBB, 0x11, 0x22, 0x33, 0x44, 0x55 };

    bool evil = false;
    // 1. Legitimate encrypted AP
    assert(tech_classify_wifi_beacon(&s, bssid_legit, -50, 6, true, "HomeNet", 7, 1000, &evil) == TECH_CAT_INFRA);
    assert(!evil);

    // 2. Open Evil-Twin on different BSSID with same SSID -> raises evil_twin
    assert(tech_classify_wifi_beacon(&s, bssid_evil, -40, 6, false, "HomeNet", 7, 2000, &evil) == TECH_CAT_INFRA);
    assert(evil);
    // Repeat does NOT re-raise
    tech_classify_wifi_beacon(&s, bssid_evil, -40, 6, false, "HomeNet", 7, 3000, &evil);
    assert(!evil);

    // 3. Camera and Smart Home SSIDs
    assert(tech_classify_wifi_beacon(&s, bssid_cam, -60, 1, true, "Ring-Doorbell", 13, 3000, &evil) == TECH_CAT_CAMERA);
    assert(tech_classify_wifi_beacon(&s, bssid_iot, -62, 11, true, "shellyplug-1", 12, 3000, &evil) == TECH_CAT_SMARTHOME);

    // 4. BLE classifications
    uint8_t ble_apple[] = { 4, 0xFF, 0x4C, 0x00, 0x01 };
    uint8_t ble_drone[] = { 4, 0x16, 0xFA, 0xFF, 0x0D };
    uint8_t ble_gopro[] = { 4, 0xFF, 0xF2, 0x02, 0x00 };
    uint8_t m1[6] = {1}, m2[6] = {2}, m3[6] = {3};
    assert(tech_classify_ble(&s, m1, -55, ble_apple, sizeof(ble_apple), 4000) == TECH_CAT_PERSONAL);
    assert(tech_classify_ble(&s, m2, -60, ble_drone, sizeof(ble_drone), 4000) == TECH_CAT_DRONE);
    assert(tech_classify_ble(&s, m3, -65, ble_gopro, sizeof(ble_gopro), 4000) == TECH_CAT_CAMERA);

    // 5. 802.15.4 PAN dedup
    tech_note_154_pan(&s, 0x1234, 4000);
    tech_note_154_pan(&s, 0x1234, 4000);
    tech_note_154_pan(&s, 0x5678, 4000);

    tech_summary_t sum;
    tech_get_summary(&s, &sum, 5000);
    assert(sum.counts[TECH_CAT_CAMERA] == 2);
    assert(sum.counts[TECH_CAT_SMARTHOME] == 1);
    assert(sum.counts[TECH_CAT_PERSONAL] == 1);
    assert(sum.counts[TECH_CAT_DRONE] == 1);
    assert(sum.ap_count == 4);
    assert(sum.evil_twin_count == 1);
    assert(strcmp(sum.last_evil_ssid, "HomeNet") == 0);
    assert(sum.ieee154_pans == 2);

    // 6. Expanded signatures: Flock camera, Sonoff IoT, Flipper Zero BLE
    uint8_t bssid_flock[6]  = { 0xCC, 0x11, 0x22, 0x33, 0x44, 0x55 };
    uint8_t bssid_sonoff[6] = { 0xDD, 0x11, 0x22, 0x33, 0x44, 0x55 };
    uint8_t ble_flipper[]   = { 3, 0x16, 0x82, 0x30 };
    uint8_t m4[6] = {4};
    assert(tech_classify_wifi_beacon(&s, bssid_flock, -65, 6, true, "Flock-A123", 10, 6000, &evil) == TECH_CAT_CAMERA);
    assert(tech_classify_wifi_beacon(&s, bssid_sonoff, -66, 1, true, "sonoff-basic", 12, 6000, &evil) == TECH_CAT_SMARTHOME);
    assert(tech_classify_ble(&s, m4, -50, ble_flipper, sizeof(ble_flipper), 6000) == TECH_CAT_PERSONAL);

    // 7. 802.15.4 PAN aging (stale after 180s) & refresh
    tech_note_154_pan(&s, 0x1234, 185000);
    tech_get_summary(&s, &sum, 190000);
    assert(sum.ieee154_pans == 1); // 0x1234 refreshed, 0x5678 expired

    // 8. Same-BSSID open downgrade raises evil_twin
    uint8_t bssid_down[6] = { 0xEE, 0x11, 0x22, 0x33, 0x44, 0x55 };
    tech_classify_wifi_beacon(&s, bssid_down, -55, 11, true, "CorpNet", 7, 191000, &evil);
    assert(!evil);
    tech_classify_wifi_beacon(&s, bssid_down, -52, 11, false, "CorpNet", 7, 192000, &evil);
    assert(evil);

    // 9. Karma/Mana trap: one BSSID advertising >= 4 distinct SSIDs in 60s
    uint8_t bssid_karma[6] = { 0xFE, 0xED, 0xFA, 0xCE, 0x00, 0x01 };
    tech_classify_wifi_beacon(&s, bssid_karma, -48, 6, false, "FreeWifi1", 9, 200000, &evil);
    tech_classify_wifi_beacon(&s, bssid_karma, -48, 6, false, "Starbucks", 9, 201000, &evil);
    tech_classify_wifi_beacon(&s, bssid_karma, -48, 6, false, "AirportWiFi", 11, 202000, &evil);
    tech_get_summary(&s, &sum, 203000);
    assert(sum.karma_count == 0);
    tech_classify_wifi_beacon(&s, bssid_karma, -48, 6, false, "HotelGuest", 10, 204000, &evil);
    tech_get_summary(&s, &sum, 205000);
    assert(sum.karma_count == 1);

    // 10. WPA3 -> WPA2 downgrade detection + targeted deauth + Matter count
    // RSN IE (0x30): ver=1, group=00:0F:AC:04, pc=1, pairwise=00:0F:AC:04, ac=1, AKM=00:0F:AC:08 (SAE)
    uint8_t rsn_wpa3[] = {
        0x30, 20, 0x01, 0x00,
        0x00, 0x0F, 0xAC, 0x04,
        0x01, 0x00, 0x00, 0x0F, 0xAC, 0x04,
        0x01, 0x00, 0x00, 0x0F, 0xAC, 0x08,
        0x00, 0x00
    };
    uint8_t rsn_wpa2[] = {
        0x30, 20, 0x01, 0x00,
        0x00, 0x0F, 0xAC, 0x04,
        0x01, 0x00, 0x00, 0x0F, 0xAC, 0x04,
        0x01, 0x00, 0x00, 0x0F, 0xAC, 0x02,
        0x00, 0x00
    };
    uint8_t bssid_w3[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
    uint8_t bssid_w2[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x77 };
    assert(tech_parse_rsn_tier(true, rsn_wpa3, sizeof(rsn_wpa3)) == 3);
    assert(tech_parse_rsn_tier(true, rsn_wpa2, sizeof(rsn_wpa2)) == 2);
    tech_classify_wifi_beacon_ex(&s, bssid_w3, -50, 6, true, "OfficeW3", 8, rsn_wpa3, sizeof(rsn_wpa3), 210000, &evil);
    tech_classify_wifi_beacon_ex(&s, bssid_w2, -45, 6, true, "OfficeW3", 8, rsn_wpa2, sizeof(rsn_wpa2), 211000, &evil);
    tech_note_targeted_deauth(&s, 212000);
    // One Matter device that repeats itself is one device.
    uint8_t ble_matter[] = { 11, 0x16, 0xF6, 0xFF, 0, 0, 0, 0, 0, 0, 0, 0 }, m5[6] = {5};
    assert(tech_classify_ble(&s, m5, -50, ble_matter, sizeof(ble_matter), 211500) == TECH_CAT_SMARTHOME);
    assert(tech_classify_ble(&s, m5, -50, ble_matter, sizeof(ble_matter), 212000) == TECH_CAT_SMARTHOME);
    tech_get_summary(&s, &sum, 213000);
    assert(sum.downgrade_count >= 1);
    assert(sum.deauth_targeted_count == 1);
    assert(sum.matter_count == 1);
    tech_get_summary(&s, &sum, 212000 + 181000);
    assert(sum.matter_count == 0);

    // 11. A name counts only as a word: ordinary networks are no cameras, lamps or drones
    static const struct { const char *ssid; tech_cat_t cat; } NAMES[] = {
        { "Campus-WiFi", TECH_CAT_INFRA }, { "Camille", TECH_CAT_INFRA }, { "Hikers Lodge", TECH_CAT_INFRA },
        { "Spring-Guest", TECH_CAT_INFRA }, { "Nestor", TECH_CAT_INFRA }, { "Wizard", TECH_CAT_INFRA },
        { "Hueber", TECH_CAT_INFRA }, { "UniFi", TECH_CAT_INFRA }, { "Threadneedle", TECH_CAT_INFRA },
        { "Taxis Central", TECH_CAT_INFRA }, { "Parrot Cafe", TECH_CAT_INFRA }, { "eSpresso_bar", TECH_CAT_INFRA },
        { "IP-CAM-3", TECH_CAT_CAMERA }, { "cam12", TECH_CAT_CAMERA }, { "HIK-1234", TECH_CAT_CAMERA },
        { "Hikvision_9", TECH_CAT_CAMERA }, { "Wyze_AB12", TECH_CAT_CAMERA }, { "My GoPro", TECH_CAT_CAMERA },
        { "Philips Hue", TECH_CAT_SMARTHOME }, { "WiZ_2A", TECH_CAT_SMARTHOME }, { "ESP_0A1B2C", TECH_CAT_SMARTHOME },
        { "DJI-MINI3-77", TECH_CAT_DRONE }, { "Mavic Air", TECH_CAT_DRONE }, { "Bebop2-1234", TECH_CAT_DRONE },
    };
    for (size_t i = 0; i < sizeof(NAMES) / sizeof(NAMES[0]); i++) {
        uint8_t b[6] = { 0x02, 0x77, 0, 0, 0, (uint8_t)i };
        tech_cat_t got = tech_classify_wifi_beacon(&s, b, -60, 6, true, NAMES[i].ssid, strlen(NAMES[i].ssid),
                                                   400000 + (uint32_t)i, &evil);
        if (got != NAMES[i].cat) printf("%s: %d\n", NAMES[i].ssid, got);
        assert(got == NAMES[i].cat);
    }

    // 12. A plain Eddystone beacon is a fixture of the place, not a tracker; Google's tracker frame is one.
    // A Flipper Zero names its service in a list.
    uint8_t eddy[] = { 5, 0x16, 0xAA, 0xFE, 0x10, 0xEE }, fmdn[] = { 4, 0x16, 0xAA, 0xFE, 0x40 };
    uint8_t flip2[] = { 2, 1, 6, 5, 0x03, 0x0F, 0x18, 0x81, 0x30 }, m6[6] = {6}, m7[6] = {7}, m8[6] = {8};
    assert(tech_classify_ble(&s, m6, -60, eddy, sizeof(eddy), 410000) == TECH_CAT_INFRA);
    assert(tech_classify_ble(&s, m7, -60, fmdn, sizeof(fmdn), 410000) == TECH_CAT_TRACKER);
    assert(tech_classify_ble(&s, m8, -60, flip2, sizeof(flip2), 410000) == TECH_CAT_PERSONAL);

    printf("OK\n");
    return 0;
}
