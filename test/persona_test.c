#include "persona.h"
#include <stdio.h>
#include <string.h>

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static const uint8_t ENT[16] = {5, 42, 70, 3, 88, 12, 99, 50, 31, 7, 64, 20, 45, 77, 1, 60};

static void test_deterministic(void) {
    persona_t a[16] = {0}, b[16] = {0};
    persona_roster_init(a, 16, ENT, sizeof(ENT));
    persona_roster_init(b, 16, ENT, sizeof(ENT));
    CHECK(memcmp(a, b, sizeof(a)) == 0);
}

static void test_apple_does_awdl_others_not(void) {
    persona_t r[16] = {0};
    persona_roster_init(r, 16, ENT, sizeof(ENT));
    for (int i = 0; i < 16; i++) {
        CHECK(r[i].does_awdl == (r[i].klass == PERSONA_APPLE_PHONE));
        if (r[i].does_awdl) CHECK(r[i].wifi_profile == 0);   // apple profile index
    }
}

static void test_profile_matches_class(void) {
    persona_t r[16] = {0};
    persona_roster_init(r, 16, ENT, sizeof(ENT));
    for (int i = 0; i < 16; i++) {
        CHECK(r[i].klass < PERSONA_CLASS_COUNT);
        CHECK(r[i].wifi_profile == r[i].klass);   // PROFILES order matches persona_class_t
    }
}

static void test_variety(void) {
    persona_t r[16] = {0};
    persona_roster_init(r, 16, ENT, sizeof(ENT));
    int seen[PERSONA_CLASS_COUNT] = {0}, distinct = 0;
    for (int i = 0; i < 16; i++) if (!seen[r[i].klass]++) distinct++;
    CHECK(distinct >= 2);
}

static void test_zero_entropy_noop(void) {
    persona_t r[4] = {0};
    persona_roster_init(r, 4, ENT, 0);   // len 0 -> no-op
    for (int i = 0; i < 4; i++) {
        CHECK(r[i].klass == 0 && r[i].wifi_profile == 0 && r[i].does_awdl == false);
    }
}

static void test_ble_fields_safe_and_diverse(void) {
    persona_t r[16] = {0};
    persona_roster_init(r, 16, ENT, sizeof(ENT));
    int seen_pwr[32] = {0}, distinct_pwr = 0;
    for (int i = 0; i < 16; i++) {
        CHECK(r[i].ble_company_id != 0x004C); // no Apple Continuity pop-ups
        CHECK(r[i].ble_company_id != 0x0006); // no Microsoft Swift Pair
        CHECK(r[i].ble_company_id != 0xFE2C); // no Google Fast Pair
        CHECK(r[i].ble_tx_pwr_dbm >= -12 && r[i].ble_tx_pwr_dbm <= 9);
        int idx = r[i].ble_tx_pwr_dbm + 12;
        if (!seen_pwr[idx]++) distinct_pwr++;
    }
    CHECK(distinct_pwr >= 2);
}

int main(void) {
    test_deterministic();
    test_apple_does_awdl_others_not();
    test_profile_matches_class();
    test_variety();
    test_zero_entropy_noop();
    test_ble_fields_safe_and_diverse();
    if (g_fail) { printf("%d FAILED\n", g_fail); return 1; }
    printf("OK\n");
    return 0;
}
