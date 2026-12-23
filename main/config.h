// Aether runtime configuration: an in-RAM active copy backed by NVS. All
// modules read the live copy via config_get(); the web UI edits and persists it.
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AETHER_CFG_VERSION  7

// Length of the ESP-NOW swarm fleet secret (see swarm_key below).
#define AETHER_SWARM_KEY_LEN 16

typedef struct {
    uint8_t  version;

    // ---- BLE decoys ----
    bool     ble_enabled;
    uint16_t ble_adv_ms;        // per-decoy on-air advertising interval (ms)
    uint8_t  ble_name_prob;     // % chance a decoy advertises a device name
    uint8_t  ble_mfg_prob;      // % chance a decoy carries vendor mfg data
    uint16_t ble_refresh_ms;    // pacing between ext-adv identity refreshes (ms)

    // ---- 802.15.4 fake Zigbee PAN decoys ----
    bool     ieee154_enabled;
    uint32_t ieee154_chan_mask; // bit c set => use channel c (valid 11..26)
    uint16_t ieee154_beacon_ms; // interval between fake beacons (ms)
    bool     thread_enabled;    // also emit a coherent fake Thread/Matter home (needs ieee154_enabled)

    // ---- Wi-Fi decoys ----
    bool     wifi_enabled;
    uint16_t wifi_interval_ms;  // pacing between Wi-Fi probe requests (ms)
    bool     awdl_enabled;      // also emit a coherent Apple AWDL/AirDrop cast (needs wifi_enabled)

    // ---- Dynamic Profiles ----
    bool     profiles_enabled;  // dynamic "breathing" density mode
    bool     swarm_enabled;     // swarm behavior enabled
    // Shared fleet secret authenticating ESP-NOW swarm frames. Editable at
    // runtime (web UI) so a fleet can be re-keyed without a source edit + reflash.
    uint8_t  swarm_key[AETHER_SWARM_KEY_LEN];

    // ---- Follower detection ----
    bool     detect_enabled;    // passive BLE+Wi-Fi tail detection
    bool     jam_detect_enabled; // passive RF-jamming detection

    // ---- SoftAP (maintenance mode) ----
    char     softap_ssid[33];
    char     softap_pass[65];

    // ---- Remote alerting ----
    bool     alert_enabled;      // POST a notification on a follower/jam
    char     alert_webhook[128]; // destination URL (ntfy/Slack/any); empty = disabled

    // Home network or phone hotspot that alerts leave over; empty name = none. WPA2 or newer only.
    char     sta_ssid[33];
    char     sta_pass[65];

    // ---- S3 SDR Sentinel & Adaptive RF Coexistence ----
    bool     sentinel_enabled;   // listen for paired ESP32-S3 SDR Sentinel over UART
    bool     s3_ism_tx_enabled;  // allow S3 guarded 2.4 GHz ISM TX (CFO decoys, bistatic, self-test)
    bool     airtime_adaptive;   // throttle decoy TX under threat/jam for RX dwell
    uint8_t  posture;            // aether_posture_t (0=silent, 1=reactive, 2=cloak, 3=full)
    uint8_t  lte_region;         // 0=EU (B3/B1/B7), 1=NA (B2/B4/B7), 2=APAC (B1/B3/B7)
    bool     companion_ble_enabled; // the phone companion over BLE (ble_companion.h)
    uint32_t companion_pin;         // its pairing passkey, 100000..999999; random at first boot, never logged
    uint8_t  recorder_alert;        // recording devices: 0 = no alerts, 1 = sure ones, 2 = likely ones too
    bool     sentry_mode;           // duty-cycled low-power mode when idle without alerts
} aether_cfg_t;

// Load config from NVS into the in-RAM active copy; writes defaults if absent or
// stale. Call once at boot (after nvs_flash_init).
void config_init(void);

// Pointer to the live active config; read by all modules.
aether_cfg_t *config_get(void);

// Thread-safe copy of the live active config.
void config_snapshot(aether_cfg_t *out);

// Thread-safe sanitize, update in-RAM copy, and persist to NVS.
esp_err_t config_apply_and_save(const aether_cfg_t *next);

// A random companion PIN, 100000..999999.
uint32_t config_new_pin(void);

// True if the fleet swarm key is still the built-in compile-time default (which is
// public). Swarm authenticity is meaningless until a per-fleet key is set.
bool config_swarm_key_is_default(void);

// Persist the active config to NVS.
esp_err_t config_save(void);

// Populate c with compile-time defaults (does not touch NVS).
void config_set_defaults(aether_cfg_t *c);

// Clamp every field to a safe range in place (called after NVS load and after a
// web-UI edit, so out-of-range or malformed values can't disable an engine or
// produce an illegal radio interval).
void config_sanitize(aether_cfg_t *c);

#ifdef __cplusplus
}
#endif
