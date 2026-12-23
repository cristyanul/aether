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
// Whether Wi-Fi takes a stored password as a WPA2 key: 8 to 63 printable ASCII, or 64 hex digits.
bool web_password_wpa2(const char *pass);

// The /api/radar reply. Tracker alerts come first: in a short buffer only rows are cut, and the result is
// still valid JSON. Returns the length. n must be at least 64.
int web_radar_json(char *buf, size_t n, const dc_radar_t *dev, int ndev, uint8_t (*trust)[6], int ntrust,
                   const dc_kind_alert_t *kinds, int nkinds);

#ifdef __cplusplus
}
#endif
