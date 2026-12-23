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
// still valid JSON. Returns the length. n must be at least 64.
int web_radar_json(char *buf, size_t n, const dc_radar_t *dev, int ndev, uint8_t (*trust)[6], int ntrust,
                   const dc_kind_alert_t *kinds, int nkinds);

#ifdef __cplusplus
}
#endif
