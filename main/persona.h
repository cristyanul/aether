#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// A coherent cross-radio device persona: one fake "device" whose vendor/class is
// consistent across the radios a passive logger correlates. So the Wi-Fi vendor
// mix and the AWDL/AirDrop cast are drawn from ONE roster — an Apple persona
// probes with Apple IEs AND does AirDrop, and the two populations track each
// other, instead of being three unrelated crowds.
typedef enum {
    PERSONA_APPLE_PHONE = 0,   // iPhone: Apple Wi-Fi IEs + AWDL/AirDrop
    PERSONA_SAMSUNG_PHONE,     // Galaxy: Samsung Wi-Fi IEs, no AWDL
    PERSONA_INTEL_LAPTOP,      // Intel Wi-Fi IEs, no AWDL
    PERSONA_GENERIC,           // generic Wi-Fi IEs, no AWDL
    PERSONA_CLASS_COUNT
} persona_class_t;

typedef struct {
    uint8_t  klass;          // persona_class_t
    uint8_t  wifi_profile;   // index into decoys_wifi PROFILES[] (== klass by construction)
    bool     does_awdl;      // emits AWDL/AirDrop (Apple personas only)
    uint16_t ble_company_id; // safe non-Continuity/SwiftPair/FastPair BLE Company ID
    int8_t   ble_tx_pwr_dbm; // spatial-depth TX power diversity (-12..9 dBm)
    uint8_t  ble_name_idx;   // index into safe vendor name hint for this persona
} persona_t;

// Deterministically derive a roster of `n` coherent personas from `entropy`
// (entropy_len bytes). Firmware passes esp_random() output; tests pass a fixed
// array for reproducibility. No-op if entropy_len == 0.
void persona_roster_init(persona_t *roster, int n, const uint8_t *entropy, size_t entropy_len);

#ifdef __cplusplus
}
#endif
