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

    printf("OK\n");
    return 0;
}
