#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Structure-based Wi-Fi probe-request fingerprint: a 16-bit hash over the ordered
// list of information-element IDs plus the payloads of a stable, device-characteristic
// subset (supported rates, HT/VHT/extended capabilities, vendor IEs). It deliberately
// excludes the SSID content and the DS channel, and never touches the (randomized)
// MAC — so two probes from the same device re-link after MAC rotation and across
// different probed networks.
uint16_t fp_wifi_probe(const uint8_t *ies, int ies_len);

// Structure-based BLE advertising fingerprint: a 16-bit hash over the AD-structure
// type sequence plus stable identifying payloads (manufacturer company ID, service
// UUIDs), excluding rolling manufacturer/service content — more stable across payload
// churn than hashing the raw bytes.
uint16_t fp_ble(const uint8_t *ad, int ad_len);

#ifdef __cplusplus
}
#endif
