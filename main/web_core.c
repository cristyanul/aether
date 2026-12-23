#include "web_core.h"
#include "event_log.h"  // evlog_tracker_name
#include "locate.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

bool web_request_allowed(const char *host, const char *origin)
{
    if (host && strcmp(host, "192.168.4.1") != 0 && strcmp(host, "192.168.4.1:80") != 0) return false;
    return !origin || strcmp(origin, "http://192.168.4.1") == 0;
}

static bool printable_ascii(const char *s)
{
    for (; *s; s++) if (*s < 0x20 || *s > 0x7E) return false;
    return true;
}

const char *web_password_error(const char *pass)
{
    if (!printable_ascii(pass)) return "Access point password must be 8 to 63 characters, without accents";
    size_t len = strlen(pass);
    return len < 8 || len > 63 ? "Access point password must be 8 to 63 characters" : NULL;
}

bool web_password_wpa2(const char *pass)
{
    size_t len = strlen(pass);
    if (len == 64) return strspn(pass, "0123456789abcdefABCDEF") == 64;
    return len >= 8 && len < 64;
}

const char *web_sta_error(const char *ssid, const char *pass, const char *old_ssid)
{
    if (!ssid[0]) return NULL;
    if (strlen(ssid) > 32) return "The network name is longer than 32 bytes";
    if (!pass[0]) {
        return strcmp(ssid, old_ssid) == 0 && old_ssid[0]
               ? NULL : "This network needs a password. Open networks are not used for alerts.";
    }
    return web_password_wpa2(pass) ? NULL : "Alert Wi-Fi password must be 8 to 63 characters, or 64 hex digits";
}

web_ap_next_t web_ap_after_error(bool password_refused, bool is_open, bool retried)
{
    if (password_refused && !is_open) return WEB_AP_OPEN;
    return retried ? WEB_AP_GIVE_UP : WEB_AP_RETRY;
}

// Appends one piece only if `keep` bytes stay free after it.
static bool put(char *buf, size_t n, size_t *o, size_t keep, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int k = vsnprintf(buf + *o, n - *o, fmt, ap);
    va_end(ap);
    if (k < 0 || *o + (size_t)k + keep >= n) { buf[*o] = '\0'; return false; }
    *o += (size_t)k;
    return true;
}

// Room every row leaves for what must still follow: the two array openings (13 each) and "]}".
#define CLOSE_ROOM 32

int web_radar_json(char *buf, size_t n, const dc_radar_t *dev, int ndev, uint32_t flagged, uint8_t (*trust)[6],
                   int ntrust, const dc_kind_alert_t *kinds, int nkinds)
{
    size_t o = 0;
    put(buf, n, &o, 0, "{\"flagged\":%lu,\"kinds\":[", (unsigned long)flagged);
    for (int i = 0; i < nkinds; i++) {
        if (!put(buf, n, &o, CLOSE_ROOM, "%s{\"kind\":\"%s\",\"present\":%u,\"baseline\":%u,\"scenes\":%u,\"away\":%u}",
                 i ? "," : "", evlog_tracker_name(kinds[i].kind), kinds[i].present, kinds[i].baseline,
                 kinds[i].scenes, kinds[i].away)) {
            ndev = ntrust = 0;   // no short row may slip into the room an alert did not get
            break;
        }
    }
    put(buf, n, &o, 0, "],\"devices\":[");
    for (int i = 0; i < ndev; i++) {
        const uint8_t *id = dev[i].id;
        if (!put(buf, n, &o, CLOSE_ROOM,
                 "%s{\"id\":\"%02x%02x%02x%02x%02x%02x\",\"radio\":\"%s\",\"kind\":\"%s\","
                 "\"rssi\":%d,\"dist_dm\":%d,\"minutes\":%u,\"scenes\":%u,\"sure\":%u,\"away\":%u,\"trend\":%d,\"ring\":%u,\"cat\":\"%s\"}",
                 i ? "," : "", id[0], id[1], id[2], id[3], id[4], id[5],
                 dev[i].radio == DC_RADIO_BLE ? "ble" : "wifi", evlog_tracker_name(dev[i].tracker_kind),
                 dev[i].rssi, locate_distance_dm(dev[i].rssi, -50), dev[i].minutes, dev[i].scenes,
                 dev[i].sure, dev[i].away, dev[i].trend,
                 dev[i].category != DC_CAT_PEER && dc_can_ring(dev[i].radio, dev[i].tracker_kind, dev[i].away),
                 dev[i].category == DC_CAT_THREAT ? "threat" :
                 dev[i].category == DC_CAT_PEER   ? "peer" : "trusted")) break;
    }
    put(buf, n, &o, 0, "],\"trusted\":[");
    for (int i = 0; i < ntrust; i++) {
        if (!put(buf, n, &o, CLOSE_ROOM, "%s\"%02x%02x%02x%02x%02x%02x\"", i ? "," : "",
                 trust[i][0], trust[i][1], trust[i][2], trust[i][3], trust[i][4], trust[i][5])) break;
    }
    put(buf, n, &o, 0, "]}");
    return (int)o;
}

void web_test_ask(web_test_t *t)
{
    *t = (web_test_t){ .state = WEB_TEST_ASKED };
}

web_test_t *web_test_next(web_test_t *selftest, web_test_t *ping)
{
    if (selftest->state == WEB_TEST_ASKED || selftest->state == WEB_TEST_RUNNING) return selftest;
    if (ping->state == WEB_TEST_ASKED || ping->state == WEB_TEST_RUNNING) return ping;
    return NULL;
}

static void test_done(web_test_t *t, uint32_t now_ms)
{
    t->state = WEB_TEST_DONE;
    t->done_ms = now_ms;
}

bool web_test_step(web_test_t *t, uint32_t now_ms, uint8_t need, bool allowed)
{
    if (t->state == WEB_TEST_ASKED) {
        if (!allowed) {
            t->blocked = true;
            test_done(t, now_ms);
            return false;
        }
        t->state = WEB_TEST_RUNNING;
        t->start_ms = t->cmd_ms = now_ms;
        return true;
    }
    if (t->state != WEB_TEST_RUNNING) return false;
    if ((t->heard & need) == need || now_ms - t->start_ms >= WEB_TEST_TIMEOUT_MS) {
        test_done(t, now_ms);
        return false;
    }
    if (!allowed || now_ms - t->cmd_ms < WEB_TEST_AGAIN_MS) return false;
    t->cmd_ms = now_ms;
    return true;
}

void web_test_heard(web_test_t *t, uint8_t what, int8_t rssi)
{
    if (t->state != WEB_TEST_RUNNING) return;
    if (!t->heard || rssi > t->rssi) t->rssi = rssi;
    t->heard |= what;
}

void web_test_cut(web_test_t *t, uint32_t now_ms)
{
    if (t->state != WEB_TEST_RUNNING) return;
    t->cut = true;
    test_done(t, now_ms);
}

int web_test_json(char *buf, size_t n, const web_test_t *t, uint32_t now_ms)
{
    static const char *const states[] = { "none", "asked", "running", "done" };
    return snprintf(buf, n, "{\"state\":\"%s\",\"heard\":%u,\"sent\":%s,\"cut\":%s,\"blocked\":%s,"
                    "\"rssi\":%d,\"age_s\":%lu}",
                    states[t->state & 3], t->heard, t->sent ? "true" : "false", t->cut ? "true" : "false",
                    t->blocked ? "true" : "false", t->rssi,
                    (unsigned long)(t->state == WEB_TEST_DONE ? (now_ms - t->done_ms) / 1000u : 0));
}
