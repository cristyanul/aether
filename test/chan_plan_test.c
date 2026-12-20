#include "chan_plan.h"
#include <stdio.h>

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static void test_24ghz_only(void) {
    uint8_t p[32];
    size_t n = chan_plan_get(p, sizeof(p), 0);
    CHECK(n == 13);                       // channels 1..13
    for (size_t i = 0; i < n; i++) CHECK(!chan_is_5ghz(p[i]));
    CHECK(p[0] == 1);
    CHECK(p[12] == 13);
}

static void test_includes_5ghz(void) {
    uint8_t p[32];
    size_t n = chan_plan_get(p, sizeof(p), 1);
    CHECK(n == 21);                       // 13 (2.4) + 8 (5 GHz)
    int five = 0;
    for (size_t i = 0; i < n; i++) if (chan_is_5ghz(p[i])) five++;
    CHECK(five == 8);
    CHECK(p[13] == 36);                   // first 5 GHz channel appended after 2.4
}

static void test_respects_max(void) {
    uint8_t p[5];
    size_t n = chan_plan_get(p, sizeof(p), 1);
    CHECK(n == 5);                        // truncated to buffer, no overflow
}

int main(void) {
    test_24ghz_only();
    test_includes_5ghz();
    test_respects_max();
    if (g_fail) { printf("chan_plan: %d checks FAILED\n", g_fail); return 1; }
    printf("chan_plan: all passed\n");
    return 0;
}
