// hw_caps.h — Aether hardware-capability model (single source of truth).
//
// Radio capabilities are fixed by silicon, so they are derived here once from
// ESP-IDF's SOC_* / target macros and consumed both at compile time
// (#if AETHER_HAS_*) and at runtime (aether_caps(), used to grey the web UI).
// No other file may re-derive a capability from a raw SOC_* macro.
#pragma once

#include <stdbool.h>
#include "sdkconfig.h"
#include "soc/soc_caps.h"

#if defined(SOC_WIFI_SUPPORTED) && SOC_WIFI_SUPPORTED
#define AETHER_HAS_WIFI 1
#else
#define AETHER_HAS_WIFI 0
#endif

// Only the ESP32-C5 has a 5 GHz Wi-Fi radio. (If a future IDF exposes
// SOC_WIFI_SUPPORT_5G, prefer that; the target check is unambiguous for now.)
#if defined(CONFIG_IDF_TARGET_ESP32C5)
#define AETHER_HAS_WIFI_5G 1
#else
#define AETHER_HAS_WIFI_5G 0
#endif

#if defined(SOC_BT_SUPPORTED) && SOC_BT_SUPPORTED
#define AETHER_HAS_BLE 1
#else
#define AETHER_HAS_BLE 0
#endif

// BLE-5 extended advertising (several concurrent instances). Absent on the
// classic ESP32 (BT 4.2), which uses the legacy single-advertiser path in
// decoys_ble.c.
#if defined(CONFIG_BT_NIMBLE_EXT_ADV)
#define AETHER_BLE_EXT_ADV 1
#else
#define AETHER_BLE_EXT_ADV 0
#endif

#if defined(SOC_IEEE802154_SUPPORTED) && SOC_IEEE802154_SUPPORTED
#define AETHER_HAS_154 1
#else
#define AETHER_HAS_154 0
#endif

// A Aether target with no radio at all is a build mistake.
_Static_assert(AETHER_HAS_WIFI || AETHER_HAS_BLE || AETHER_HAS_154,
               "target has no usable radio for Aether");

typedef struct {
    bool wifi;
    bool wifi_5g;
    bool ble;
    bool ble_ext_adv;
    bool ieee154;
    const char *chip;   // e.g. "esp32c6"
} aether_caps_t;

// Runtime snapshot of the compile-time capabilities, for the web-UI map.
aether_caps_t aether_caps(void);
