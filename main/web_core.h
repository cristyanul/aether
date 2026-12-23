#pragma once
#include "detect_core.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Pure decisions and formatting behind the web UI (maintenance.c), host-tested.

// Whether a request may be served. `host` and `origin` are the header values: NULL when the header is absent
// (or, for Origin, when this request does not need one), "" when it did not fit, which matches nothing.
// Another web site open in the user's browser can reach the device, but it cannot fake these two.
bool web_request_allowed(const char *host, const char *origin);

// NULL when a new access point password is acceptable, else the text for the page.
const char *web_password_error(const char *pass);
// Whether WPA2 takes a stored password: 8 to 63 bytes of any kind, or 64 hex digits. Looser than what a new
// one must be, so that an older password keeps protecting the access point.
bool web_password_wpa2(const char *pass);

// NULL when the posted alert network is acceptable, else the text for the page. An empty `pass` keeps the
// stored one, which only a network with the stored name has; an empty `ssid` switches the network off.
const char *web_sta_error(const char *ssid, const char *pass, const char *old_ssid);

// What to do when setting the access point's configuration fails. Only a refused password may open it.
typedef enum { WEB_AP_RETRY, WEB_AP_OPEN, WEB_AP_GIVE_UP } web_ap_next_t;
web_ap_next_t web_ap_after_error(bool password_refused, bool is_open, bool retried);

// The /api/radar reply. Tracker alerts come first: in a short buffer only rows are cut, and the result is
// still valid JSON. `flagged`: all followers there are, also those `dev` has no room for. Returns the length.
// n must be at least 64.
int web_radar_json(char *buf, size_t n, const dc_radar_t *dev, int ndev, uint32_t flagged, uint8_t (*trust)[6],
                   int ntrust, const dc_kind_alert_t *kinds, int nkinds);

// A radio test asked for on the page. It runs once the page is closed, because the C6 hears the answer with
// its Bluetooth scan. The result stays in RAM.
#define WEB_TEST_TIMEOUT_MS 15000u
// The scan listens part of the time and on one channel of three: one burst is easily missed.
#define WEB_TEST_AGAIN_MS    1000u
#define WEB_HEARD_PILOT 1u
#define WEB_HEARD_RID   2u

typedef enum { WEB_TEST_NONE, WEB_TEST_ASKED, WEB_TEST_RUNNING, WEB_TEST_DONE } web_test_state_t;

typedef struct {
    uint8_t  state;     // web_test_state_t
    uint8_t  heard;     // WEB_HEARD_*
    bool     sent;      // the S3 said that it transmitted
    bool     cut;       // the page was opened before the end
    bool     blocked;   // transmitting was not allowed when its turn came
    int8_t   rssi;      // strongest heard
    uint32_t start_ms, cmd_ms, done_ms;
} web_test_t;

void web_test_ask(web_test_t *t);
// The one whose turn it is, the self-test first; NULL when nothing waits or runs.
web_test_t *web_test_next(web_test_t *selftest, web_test_t *ping);
// Starts it or carries it on; `need`: the WEB_HEARD_* that make it done. True: send the command to the S3 now.
bool web_test_step(web_test_t *t, uint32_t now_ms, uint8_t need, bool allowed);
void web_test_heard(web_test_t *t, uint8_t what, int8_t rssi);
void web_test_cut(web_test_t *t, uint32_t now_ms);   // the page was opened
int  web_test_json(char *buf, size_t n, const web_test_t *t, uint32_t now_ms);

#ifdef __cplusplus
}
#endif
