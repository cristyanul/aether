#include "alert_core.h"
#include <stdio.h>
#include <string.h>

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static void test_first_send_passes(void) {
    alert_state_t s; alert_init(&s);
    CHECK(alert_should_send(&s, ALERT_FOLLOWER, 1000, 60000));
}

static void test_cooldown_blocks(void) {
    alert_state_t s; alert_init(&s);
    CHECK(alert_should_send(&s, ALERT_FOLLOWER, 1000, 60000));
    CHECK(!alert_should_send(&s, ALERT_FOLLOWER, 5000, 60000));   // within cooldown
    CHECK(!alert_should_send(&s, ALERT_FOLLOWER, 60000, 60000));  // still within (61000 needed)
}

static void test_after_cooldown_passes(void) {
    alert_state_t s; alert_init(&s);
    CHECK(alert_should_send(&s, ALERT_FOLLOWER, 1000, 60000));
    CHECK(alert_should_send(&s, ALERT_FOLLOWER, 61001, 60000));   // past cooldown
}

static void test_kinds_independent(void) {
    alert_state_t s; alert_init(&s);
    CHECK(alert_should_send(&s, ALERT_FOLLOWER, 1000, 60000));
    CHECK(alert_should_send(&s, ALERT_JAM, 1000, 60000));         // different kind, not blocked
}

static void test_format_sanity(void) {
    char buf[128];
    int n = alert_format_follower(buf, sizeof(buf), "AirTag", 0, -55, 12);
    CHECK(n > 0 && n < (int)sizeof(buf));
    CHECK(strstr(buf, "AirTag") != NULL);
    int m = alert_format_jam(buf, sizeof(buf), 2, -43, 166, 32);
    CHECK(m > 0 && m < (int)sizeof(buf));
    int j = alert_format_jam(buf, sizeof(buf), 4, -38, 0, 10);
    CHECK(j > 0 && j < (int)sizeof(buf));
    CHECK(strstr(buf, "SDR") != NULL);
    int c = alert_format_cell(buf, sizeof(buf), 3, 404, 3, -45);
    CHECK(c > 0 && c < (int)sizeof(buf));
    CHECK(strstr(buf, "LTE") != NULL && strstr(buf, "404") != NULL);
    int d = alert_format_drone(buf, sizeof(buf), "SDR-VTX", "AnalogVTX 20M", 5800, -48);
    CHECK(d > 0 && d < (int)sizeof(buf) && strstr(buf, "5800") != NULL);
    int r = alert_format_rogue_ap(buf, sizeof(buf), "HomeNet", 6, -40);
    CHECK(r > 0 && r < (int)sizeof(buf) && strstr(buf, "HomeNet") != NULL);
}

static void test_cell_kind_independent(void) {
    alert_state_t s; alert_init(&s);
    CHECK(alert_should_send(&s, ALERT_FOLLOWER, 1000, 60000));
    CHECK(alert_should_send(&s, ALERT_CELL, 1000, 60000));
    CHECK(!alert_should_send(&s, ALERT_CELL, 2000, 60000));
}

static void test_jam_names_and_radio_text(void) {
    static const char *const want[] = { "(Wi-Fi flood or deauth, ", "(802.15.4, ", "(SDR, ", "(802.15.4 + SDR, " };
    static const unsigned band[] = { 1, 2, 4, 6 };
    char buf[160];
    for (int i = 0; i < 4; i++) {
        alert_format_jam(buf, sizeof(buf), band[i], -40, 0, 10);
        CHECK(strstr(buf, want[i]) != NULL);
    }
    alert_format_rogue_ap(buf, sizeof(buf), "a\nb\x1b[2J\x7f\xc4\x83", 6, -40);
    CHECK(strstr(buf, "('a?b?[2J?\xc4\x83', ch 6") != NULL);   // UTF-8 stays
    alert_format_drone(buf, sizeof(buf), "WiFi-RID", "x\r\ny", 2437, -40);
    CHECK(strstr(buf, "x??y") != NULL);
    char s[] = "\x01ok\x02";
    alert_clean_text(s);
    CHECK(strcmp(s, "?ok?") == 0);
}

int main(void) {
    test_first_send_passes();
    test_cooldown_blocks();
    test_after_cooldown_passes();
    test_kinds_independent();
    test_format_sanity();
    test_cell_kind_independent();
    test_jam_names_and_radio_text();
    if (g_fail) { printf("%d FAILED\n", g_fail); return 1; }
    printf("OK\n");
    return 0;
}
