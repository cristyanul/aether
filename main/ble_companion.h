// ble_companion.h — Minimal NimBLE GATT companion service for silent phone
// posture switching and status reads without bringing up the Wi-Fi SoftAP.
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Register the Aether Companion GATT service (call before nimble_port_freertos_init).
void ble_companion_init(void);

#ifdef __cplusplus
}
#endif
