#include "swarm_plan.h"
#include <stdio.h>
#include <string.h>

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static int has(const uint8_t *a, int n, uint8_t v) {
    for (int i = 0; i < n; i++) if (a[i] == v) return 1;
    return 0;
}

static void test_single_node_covers_all(void) {
    uint8_t out[16];
    int n = swarm_channel_plan(0, 1, out, 16);
    CHECK(n == 13);
    for (uint8_t c = 1; c <= 13; c++) CHECK(has(out, n, c));   // whole band
}

static void test_three_nodes_partition(void) {
    uint8_t s0[16], s1[16], s2[16];
    int n0 = swarm_channel_plan(0, 3, s0, 16);
    int n1 = swarm_channel_plan(1, 3, s1, 16);
    int n2 = swarm_channel_plan(2, 3, s2, 16);
    // disjoint
    for (int i = 0; i < n0; i++) { CHECK(!has(s1, n1, s0[i])); CHECK(!has(s2, n2, s0[i])); }
    for (int i = 0; i < n1; i++) CHECK(!has(s2, n2, s1[i]));
    // union == all 13
    CHECK(n0 + n1 + n2 == 13);
    for (uint8_t c = 1; c <= 13; c++)
        CHECK(has(s0, n0, c) || has(s1, n1, c) || has(s2, n2, c));
    // each slot gets exactly one of the busy channels 1/6/11
    CHECK(has(s0, n0, 1) && !has(s0, n0, 6) && !has(s0, n0, 11));
    CHECK(has(s1, n1, 6) && !has(s1, n1, 1) && !has(s1, n1, 11));
    CHECK(has(s2, n2, 11) && !has(s2, n2, 1) && !has(s2, n2, 6));
}

static void test_num_nodes_zero_is_one(void) {
    uint8_t a[16], b[16];
    int na = swarm_channel_plan(0, 0, a, 16);
    int nb = swarm_channel_plan(0, 1, b, 16);
    CHECK(na == nb && memcmp(a, b, na) == 0);
}

static void test_slot_modulo(void) {
    uint8_t a[16], b[16];
    int na = swarm_channel_plan(5, 3, a, 16);   // 5 % 3 == 2
    int nb = swarm_channel_plan(2, 3, b, 16);
    CHECK(na == nb && memcmp(a, b, na) == 0);
}

static void test_max_limits(void) {
    uint8_t out[3];
    int n = swarm_channel_plan(0, 1, out, 3);
    CHECK(n == 3);
}

int main(void) {
    test_single_node_covers_all();
    test_three_nodes_partition();
    test_num_nodes_zero_is_one();
    test_slot_modulo();
    test_max_limits();
    if (g_fail) { printf("%d FAILED\n", g_fail); return 1; }
    printf("OK\n");
    return 0;
}
