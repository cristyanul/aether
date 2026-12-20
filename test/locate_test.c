#include "locate.h"
#include <stdio.h>

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static void test_reference_distance(void) {
    CHECK(locate_distance_dm(-50, -50) == 10);   // rssi == tx_ref -> 1 m == 10 dm
}

static void test_monotonic(void) {
    int near = locate_distance_dm(-40, -50);
    int ref  = locate_distance_dm(-50, -50);
    int far  = locate_distance_dm(-70, -50);
    CHECK(near < ref);
    CHECK(ref < far);
}

static void test_clamped(void) {
    CHECK(locate_distance_dm(0, -50) == 1);           // absurdly strong -> floor 1 dm
    CHECK(locate_distance_dm(-120, -50) <= 20000);    // absurdly weak -> within ceiling
    CHECK(locate_distance_dm(-120, -50) > 0);
}

static void test_closest(void) {
    int8_t r[] = {-70, -45, -60};
    CHECK(locate_closest(r, 3) == 1);   // strongest = closest
    CHECK(locate_closest(r, 0) == -1);
    CHECK(locate_closest(0, 0) == -1);
}

int main(void) {
    test_reference_distance();
    test_monotonic();
    test_clamped();
    test_closest();
    if (g_fail) { printf("%d FAILED\n", g_fail); return 1; }
    printf("OK\n");
    return 0;
}
