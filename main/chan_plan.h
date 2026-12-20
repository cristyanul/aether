// chan_plan.h — Wi-Fi channel plan for the probe flood / detection hopping.
//
// Pure (no esp_* / FreeRTOS), host-tested. 5 GHz-ness is a runtime argument, not
// a compile macro, so the module builds and tests identically on host and target;
// the caller passes AETHER_HAS_WIFI_5G (see hw_caps.h).
#pragma once
#include <stdint.h>
#include <stddef.h>

// Write the ordered set of channels the hopper may visit into out (up to max),
// returning the count. Always includes 2.4 GHz channels 1..13; when include_5ghz
// is non-zero it appends the common 5 GHz UNII-1/UNII-3 channels.
size_t chan_plan_get(uint8_t *out, size_t max, int include_5ghz);

// A channel number above 14 is in the 5 GHz band.
static inline int chan_is_5ghz(uint8_t ch) { return ch > 14; }
