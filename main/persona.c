// Pure coherent cross-radio persona roster. No FreeRTOS/esp_* — host-tested (see
// test/persona_test.c). decoys_wifi.c builds a roster and sources both the Wi-Fi
// vendor mix and the AWDL cast from it, so the two populations cohere.
#include "persona.h"

// Weighted class pick (Apple-heavy, as wardrive data skews toward Apple).
static uint8_t pick_class(uint8_t r)
{
    uint8_t x = r % 100;
    if (x < 40) return PERSONA_APPLE_PHONE;    // 40%
    if (x < 65) return PERSONA_SAMSUNG_PHONE;   // 25%
    if (x < 75) return PERSONA_INTEL_LAPTOP;    // 10%
    return PERSONA_GENERIC;                     // 25%
}

// Safe non-popup BLE Company IDs matched per persona class.
// IMPORTANT: Never emit Apple Continuity (0x004C), Microsoft Swift Pair (0x0006),
// or Google Fast Pair (0xFE2C).
static uint16_t pick_ble_company(uint8_t klass, uint8_t r)
{
    static const uint16_t APPLE_ACC[]   = { 0x0059, 0x012D, 0x009E }; // Nordic, Sony, Bose
    static const uint16_t SAMSUNG_ACC[] = { 0x0075, 0x0087, 0x009E }; // Samsung, Garmin, Bose
    static const uint16_t INTEL_ACC[]   = { 0x0002, 0x0047, 0x0059 }; // Intel, Logitech-safe, Nordic
    static const uint16_t GENERIC_ACC[] = { 0x0059, 0x0157, 0x02E5 }; // Nordic, Huami, Espressif
    switch (klass) {
        case PERSONA_APPLE_PHONE:   return APPLE_ACC[r % 3];
        case PERSONA_SAMSUNG_PHONE: return SAMSUNG_ACC[r % 3];
        case PERSONA_INTEL_LAPTOP:  return INTEL_ACC[r % 3];
        default:                    return GENERIC_ACC[r % 3];
    }
}

static int8_t pick_tx_pwr(uint8_t r)
{
    static const int8_t LEVELS[] = { -12, -6, 0, 6, 9 };
    return LEVELS[r % 5];
}

void persona_roster_init(persona_t *roster, int n, const uint8_t *entropy, size_t entropy_len)
{
    if (entropy_len == 0) return;
    for (int i = 0; i < n; i++) {
        // Mix the index in so a short entropy buffer still varies per persona.
        uint8_t r = (uint8_t)(entropy[i % entropy_len] ^ (uint8_t)(i * 31 + 7));
        uint8_t r2 = (uint8_t)(entropy[(i + 1) % entropy_len] ^ (uint8_t)(i * 17 + 13));
        uint8_t k = pick_class(r);
        roster[i].klass          = k;
        roster[i].wifi_profile   = k;   // PROFILES[] order matches persona_class_t
        roster[i].does_awdl      = (k == PERSONA_APPLE_PHONE);
        roster[i].ble_company_id = pick_ble_company(k, r2);
        roster[i].ble_tx_pwr_dbm = pick_tx_pwr((uint8_t)(r ^ r2));
        roster[i].ble_name_idx   = (uint8_t)(r2 % 4);
    }
}
