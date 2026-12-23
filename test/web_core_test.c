#include "web_core.h"
#include <stdio.h>
#include <string.h>

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static void test_request_allowed(void) {
    CHECK(web_request_allowed(NULL, NULL));                              // curl without headers
    CHECK(web_request_allowed("192.168.4.1", NULL));
    CHECK(web_request_allowed("192.168.4.1:80", "http://192.168.4.1"));
    static const char *const bad_host[] = { "evil.example", "192.168.4.1:8080", "192.168.4.10",
                                            "192.168.4.1.example.com", "192.168.4", "" /* too long */ };
    for (size_t i = 0; i < sizeof(bad_host) / sizeof(bad_host[0]); i++) CHECK(!web_request_allowed(bad_host[i], NULL));
    static const char *const bad_origin[] = { "http://evil.example", "https://192.168.4.1", "http://192.168.4.1:8080",
        "http://192.168.4.1/", "http://192.168.4.1.example.com", "http://192.168.4", "null", "" };
    for (size_t i = 0; i < sizeof(bad_origin) / sizeof(bad_origin[0]); i++) {
        CHECK(!web_request_allowed("192.168.4.1", bad_origin[i]));
        CHECK(!web_request_allowed(NULL, bad_origin[i]));
    }
}

static void test_passwords(void) {
    static const char *const LENGTH = "Access point password must be 8 to 63 characters";
    static const char *const ASCII = "Access point password must be 8 to 63 characters, without accents";
    char p[80];
    CHECK(web_password_error("12345678") == NULL);
    CHECK(web_password_error("a b~!\"\\<") == NULL);
    CHECK(strcmp(web_password_error("1234567"), LENGTH) == 0);
    memset(p, 'a', 63); p[63] = 0;
    CHECK(web_password_error(p) == NULL && web_password_wpa2(p));
    memset(p, 'a', 64); p[64] = 0;
    CHECK(strcmp(web_password_error(p), LENGTH) == 0);
    CHECK(web_password_wpa2(p));                         // stored 64 hex digits are a key
    p[10] = 'g';
    CHECK(!web_password_wpa2(p));                        // 64 characters that are not hex
    CHECK(strcmp(web_password_error("parol\xc4\x83""12"), ASCII) == 0);
    CHECK(strcmp(web_password_error("tab\there1"), ASCII) == 0);
    CHECK(strcmp(web_password_error("del\x7fhere1"), ASCII) == 0);

    // A stored password keeps working: only what WPA2 itself cannot take opens the access point.
    CHECK(web_password_wpa2("aether-Ab12"));
    CHECK(web_password_wpa2("parol\xc4\x83""1"));       // 8 bytes with an accent
    memset(p, 'a', 61); strcpy(p + 61, "\xc4\x83");
    CHECK(strlen(p) == 63 && web_password_wpa2(p));
    memset(p, 'F', 64); p[64] = 0;
    CHECK(web_password_wpa2(p));
    p[63] = 'x';
    CHECK(!web_password_wpa2(p));
    memset(p, 'a', 65); p[65] = 0;
    CHECK(!web_password_wpa2(p));
    CHECK(!web_password_wpa2("1234567"));
    CHECK(!web_password_wpa2(""));
}

static void test_alert_network(void) {
    static const char *const OPEN = "This network needs a password. Open networks are not used for alerts.";
    static const char *const LEN = "Alert Wi-Fi password must be 8 to 63 characters, or 64 hex digits";
    char p[66];
    CHECK(web_sta_error("Home", "12345678", "") == NULL);
    CHECK(web_sta_error("Home", "", "Home") == NULL);                    // empty keeps the stored one
    CHECK(strcmp(web_sta_error("Home", "", ""), OPEN) == 0);
    CHECK(strcmp(web_sta_error("Other", "", "Home"), OPEN) == 0);
    CHECK(web_sta_error("", "", "Home") == NULL);                        // an emptied name clears both
    CHECK(web_sta_error("", "short", "Home") == NULL);
    CHECK(strcmp(web_sta_error("Home", "1234567", "Home"), LEN) == 0);
    memset(p, 'a', 64); p[64] = '\0';
    CHECK(web_sta_error("Home", p, "") == NULL);                         // 64 hex digits
    p[0] = 'g';
    CHECK(strcmp(web_sta_error("Home", p, ""), LEN) == 0);
    memset(p, 'a', 65); p[65] = '\0';
    CHECK(strcmp(web_sta_error("Home", p, ""), LEN) == 0);
    memset(p, 'n', 33); p[33] = '\0';
    CHECK(strcmp(web_sta_error(p, "12345678", ""), "The network name is longer than 32 bytes") == 0);
}

// Only a refused password opens the access point; anything else is tried once more, then given up.
static void test_ap_after_error(void) {
    CHECK(web_ap_after_error(true, false, false) == WEB_AP_OPEN);
    CHECK(web_ap_after_error(true, false, true) == WEB_AP_OPEN);
    CHECK(web_ap_after_error(false, false, false) == WEB_AP_RETRY);
    CHECK(web_ap_after_error(false, false, true) == WEB_AP_GIVE_UP);
    CHECK(web_ap_after_error(false, true, false) == WEB_AP_RETRY);
    CHECK(web_ap_after_error(false, true, true) == WEB_AP_GIVE_UP);
    CHECK(web_ap_after_error(true, true, false) == WEB_AP_RETRY);    // nothing left to open
    CHECK(web_ap_after_error(true, true, true) == WEB_AP_GIVE_UP);
}

// Just enough of a JSON reader to say whether a reply parses.
static const char *json_value(const char *p) {
    if (*p == '{' || *p == '[') {
        char close = *p == '{' ? '}' : ']';
        if (*++p == close) return p + 1;
        for (;;) {
            if (close == '}') {
                if (*p != '"' || !(p = json_value(p)) || *p++ != ':') return NULL;
            }
            if (!(p = json_value(p))) return NULL;
            if (*p == close) return p + 1;
            if (*p++ != ',') return NULL;
        }
    }
    if (*p == '"') {
        const char *q = strchr(p + 1, '"');
        return q ? q + 1 : NULL;
    }
    const char *q = p;
    if (*q == '-') q++;
    while (*q >= '0' && *q <= '9') q++;
    return q > p && q[-1] != '-' ? q : NULL;
}

static int count(const char *s, const char *what) {
    int n = 0;
    for (; (s = strstr(s, what)); s++) n++;
    return n;
}

static void test_radar_json(void) {
    dc_radar_t dev[20];
    uint8_t trust[32][6];
    dc_kind_alert_t ka[DC_TRK_COUNT - 1];
    for (int i = 0; i < 20; i++) {            // the longest rows the types allow
        memset(dev[i].id, 0xff, 6);
        dev[i].radio = DC_RADIO_WIFI; dev[i].tracker_kind = DC_TRK_GOOGLE_FMDN; dev[i].rssi = -128;
        dev[i].minutes = 65535; dev[i].scenes = 255; dev[i].away = true; dev[i].trend = -1; dev[i].category = DC_CAT_TRUSTED;
    }
    memset(trust, 0xff, sizeof(trust));
    for (int i = 0; i < DC_TRK_COUNT - 1; i++) ka[i] = (dc_kind_alert_t){ DC_TRK_GOOGLE_FMDN, 255, 255, 255, true };

    static char buf[5121];
    int n = web_radar_json(buf, 5120, dev, 20, 384, trust, 32, ka, DC_TRK_COUNT - 1);
    const char *end = json_value(buf);
    CHECK(end && *end == 0 && n == (int)strlen(buf));
    CHECK(strstr(buf, "\"flagged\":384,"));                       // more than the 20 rows
    CHECK(count(buf, "\"present\":") == DC_TRK_COUNT - 1 && count(buf, "\"dist_dm\":") == 20);
    CHECK(count(buf, "\"ffffffffffff\"") == 52);                     // 20 rows and 32 trusted

    // Whatever the size: valid, inside the buffer, and no row goes while an alert is missing.
    for (size_t size = 64; size <= 5120; size++) {
        memset(buf, '#', sizeof(buf));
        n = web_radar_json(buf, size, dev, 20, 384, trust, 32, ka, DC_TRK_COUNT - 1);
        CHECK(n >= 0 && (size_t)n < size && buf[size] == '#');
        end = json_value(buf);
        if (!end || *end) { printf("FAIL radar size %zu: %s\n", size, buf); g_fail++; break; }
        if (count(buf, "\"ffffffffffff\"")) CHECK(count(buf, "\"present\":") == DC_TRK_COUNT - 1);
    }
    web_radar_json(buf, 5120, NULL, 0, 0, NULL, 0, NULL, 0);
    CHECK(strcmp(buf, "{\"flagged\":0,\"kinds\":[],\"devices\":[],\"trusted\":[]}") == 0);
}

static void test_radio_tests(void)
{
    web_test_t self = {0}, ping = {0};
    CHECK(web_test_next(&self, &ping) == NULL);
    web_test_ask(&ping);
    web_test_ask(&self);
    CHECK(web_test_next(&self, &ping) == &self);                   // the self-test first

    CHECK(web_test_step(&self, 5000, 3, true));                    // send
    CHECK(self.state == WEB_TEST_RUNNING);
    CHECK(!web_test_step(&self, 5999, 3, true) && web_test_step(&self, 6000, 3, true));
    web_test_heard(&self, WEB_HEARD_PILOT, -60);
    CHECK(web_test_step(&self, 7000, 3, true));                    // one kind is not an answer
    web_test_heard(&self, WEB_HEARD_RID, -55);
    web_test_heard(&self, WEB_HEARD_PILOT, -70);
    CHECK(!web_test_step(&self, 7100, 3, true));
    CHECK(self.state == WEB_TEST_DONE && self.heard == 3 && self.rssi == -55 && self.done_ms == 7100);
    web_test_heard(&self, WEB_HEARD_PILOT, -10);
    CHECK(self.rssi == -55);                                       // a late frame changes nothing

    CHECK(web_test_next(&self, &ping) == &ping);
    CHECK(web_test_step(&ping, 7200, 1, true));
    CHECK(web_test_step(&ping, 7200 + 14999, 1, true) && ping.state == WEB_TEST_RUNNING);
    CHECK(!web_test_step(&ping, 7200 + 15000, 1, true));
    CHECK(ping.state == WEB_TEST_DONE && ping.heard == 0 && !ping.sent && !ping.cut);
    CHECK(web_test_next(&self, &ping) == NULL);

    web_test_ask(&ping);                                           // transmitting was switched off meanwhile
    CHECK(!web_test_step(&ping, 9000, 1, false));
    CHECK(ping.state == WEB_TEST_DONE && ping.blocked);

    web_test_ask(&ping);
    web_test_cut(&ping, 100);
    CHECK(ping.state == WEB_TEST_ASKED);                           // still waits for the next close
    web_test_step(&ping, 200, 1, true);
    ping.sent = true;
    web_test_cut(&ping, 1200);
    CHECK(ping.state == WEB_TEST_DONE && ping.cut);

    char buf[160];
    int n = web_test_json(buf, sizeof(buf), &ping, 63200);
    CHECK(n == (int)strlen(buf));
    CHECK(strcmp(buf, "{\"state\":\"done\",\"heard\":0,\"sent\":true,\"cut\":true,\"blocked\":false,"
                      "\"rssi\":0,\"age_s\":62}") == 0);
}

int main(void) {
    test_radio_tests();
    test_request_allowed();
    test_passwords();
    test_alert_network();
    test_ap_after_error();
    test_radar_json();
    if (g_fail) { printf("%d FAILED\n", g_fail); return 1; }
    printf("OK\n");
    return 0;
}
