#include "fingerprint.h"
#include <stdio.h>
#include <string.h>

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

// Append a Wi-Fi IE [id][len][payload...] to buf at *o.
static void ie(uint8_t *buf, int *o, uint8_t id, const uint8_t *pl, uint8_t len) {
    buf[(*o)++] = id; buf[(*o)++] = len;
    for (int i = 0; i < len; i++) buf[(*o)++] = pl[i];
}
static const uint8_t RATES[] = {0x82, 0x84, 0x8b, 0x96, 0x0c, 0x12, 0x18, 0x24};
static const uint8_t HTCAP[] = {0x2d, 0x40, 0x1b, 0xff, 0xff, 0x00};

// ---- Wi-Fi ----

static void test_wifi_same_structure_diff_ssid_same_fp(void) {
    uint8_t a[128]; int oa = 0;
    uint8_t b[128]; int ob = 0;
    const uint8_t ssid1[] = {'H','o','m','e'};
    const uint8_t ssid2[] = {'C','a','f','e','X'};
    ie(a, &oa, 0x00, ssid1, 4); ie(a, &oa, 0x01, RATES, 8); ie(a, &oa, 0x2d, HTCAP, 6);
    ie(b, &ob, 0x00, ssid2, 5); ie(b, &ob, 0x01, RATES, 8); ie(b, &ob, 0x2d, HTCAP, 6);
    CHECK(fp_wifi_probe(a, oa) == fp_wifi_probe(b, ob));   // re-links across SSID change
}

static void test_wifi_diff_caps_diff_fp(void) {
    uint8_t a[128]; int oa = 0;
    uint8_t b[128]; int ob = 0;
    const uint8_t ssid[] = {'X'};
    const uint8_t ht_a[] = {0x2d, 0x40, 0x1b, 0xff};
    const uint8_t ht_b[] = {0x0c, 0x00, 0x00, 0x00};
    ie(a, &oa, 0x00, ssid, 1); ie(a, &oa, 0x01, RATES, 8); ie(a, &oa, 0x2d, ht_a, 4);
    ie(b, &ob, 0x00, ssid, 1); ie(b, &ob, 0x01, RATES, 8); ie(b, &ob, 0x2d, ht_b, 4);
    CHECK(fp_wifi_probe(a, oa) != fp_wifi_probe(b, ob));
}

static void test_wifi_ds_channel_ignored(void) {
    uint8_t a[64]; int oa = 0;
    uint8_t b[64]; int ob = 0;
    const uint8_t ch1[] = {6}, ch2[] = {11};
    ie(a, &oa, 0x01, RATES, 8); ie(a, &oa, 0x03, ch1, 1);
    ie(b, &ob, 0x01, RATES, 8); ie(b, &ob, 0x03, ch2, 1);
    CHECK(fp_wifi_probe(a, oa) == fp_wifi_probe(b, ob));
}

static void test_wifi_ie_order_matters(void) {
    uint8_t a[64]; int oa = 0;
    uint8_t b[64]; int ob = 0;
    ie(a, &oa, 0x01, RATES, 8); ie(a, &oa, 0x2d, HTCAP, 6);
    ie(b, &ob, 0x2d, HTCAP, 6); ie(b, &ob, 0x01, RATES, 8);
    CHECK(fp_wifi_probe(a, oa) != fp_wifi_probe(b, ob));
}

static void test_wifi_truncated_ie_safe(void) {
    uint8_t buf[16]; int o = 0;
    ie(buf, &o, 0x01, RATES, 4);
    buf[o++] = 0x2d; buf[o++] = 200;   // bogus header claiming 200 bytes with none present
    uint8_t good[8]; int go = 0;
    ie(good, &go, 0x01, RATES, 4);
    CHECK(fp_wifi_probe(buf, o) == fp_wifi_probe(good, go));   // trailing junk ignored, no OOB
}

static void test_wifi_empty_zero(void) {
    CHECK(fp_wifi_probe(NULL, 0) == 0);
    uint8_t x = 0x01;
    CHECK(fp_wifi_probe(&x, 1) == 0);
}

// ---- BLE ----

static void test_ble_rotating_mfg_same_company_same_fp(void) {
    uint8_t a[32]; int oa = 0;
    uint8_t b[32]; int ob = 0;
    a[oa++] = 2; a[oa++] = 0x01; a[oa++] = 0x06;                 // flags
    const uint8_t mfgA[] = {0x4C, 0x00, 0x10, 0x20, 0x30};       // Apple + rolling
    a[oa++] = 1 + 5; a[oa++] = 0xFF; for (int k = 0; k < 5; k++) a[oa++] = mfgA[k];
    b[ob++] = 2; b[ob++] = 0x01; b[ob++] = 0x06;                 // flags
    const uint8_t mfgB[] = {0x4C, 0x00, 0x99, 0x88, 0x77};       // Apple + different rolling
    b[ob++] = 1 + 5; b[ob++] = 0xFF; for (int k = 0; k < 5; k++) b[ob++] = mfgB[k];
    CHECK(fp_ble(a, oa) == fp_ble(b, ob));   // company ID stable, payload ignored
}

static void test_ble_diff_company_diff_fp(void) {
    uint8_t a[16]; int oa = 0;
    uint8_t b[16]; int ob = 0;
    const uint8_t mA[] = {0x4C, 0x00, 0x01};   // Apple
    const uint8_t mB[] = {0x75, 0x00, 0x01};   // Samsung
    a[oa++] = 1 + 3; a[oa++] = 0xFF; for (int k = 0; k < 3; k++) a[oa++] = mA[k];
    b[ob++] = 1 + 3; b[ob++] = 0xFF; for (int k = 0; k < 3; k++) b[ob++] = mB[k];
    CHECK(fp_ble(a, oa) != fp_ble(b, ob));
}

static void test_ble_truncated_safe(void) {
    uint8_t buf[8]; int o = 0;
    buf[o++] = 2; buf[o++] = 0x01; buf[o++] = 0x06;   // valid flags
    buf[o++] = 200; buf[o++] = 0xFF;                  // bogus len beyond buffer
    uint8_t good[3] = {2, 0x01, 0x06};
    CHECK(fp_ble(buf, o) == fp_ble(good, 3));
}

int main(void) {
    test_wifi_same_structure_diff_ssid_same_fp();
    test_wifi_diff_caps_diff_fp();
    test_wifi_ds_channel_ignored();
    test_wifi_ie_order_matters();
    test_wifi_truncated_ie_safe();
    test_wifi_empty_zero();
    test_ble_rotating_mfg_same_company_same_fp();
    test_ble_diff_company_diff_fp();
    test_ble_truncated_safe();
    if (g_fail) { printf("%d FAILED\n", g_fail); return 1; }
    printf("OK\n");
    return 0;
}
