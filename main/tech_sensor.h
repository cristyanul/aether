// tech_sensor.h — Pure-C "World of Tech" passive RF census & Evil-Twin detector.
//
// Classifies nearby Wi-Fi APs/beacons, BLE advertisements, and 802.15.4 PANs into
// understandable device ecosystems (Cameras, Smart Home, Personal, Trackers,
// Drones, Infrastructure) and detects open Evil-Twin AP spoofing.
//
// Zero FreeRTOS / esp_* dependencies so it compiles and tests on the host.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TECH_MAX_SEEN 64
#define TECH_MAX_APS  32
#define TECH_MAX_PANS 32

typedef enum {
    TECH_CAT_UNKNOWN   = 0,
    TECH_CAT_CAMERA    = 1,
    TECH_CAT_SMARTHOME = 2,
    TECH_CAT_PERSONAL  = 3,
    TECH_CAT_TRACKER   = 4,
    TECH_CAT_DRONE     = 5,
    TECH_CAT_INFRA     = 6,
    TECH_CAT_COUNT     = 7,
} tech_cat_t;

typedef struct {
    uint8_t  mac[6];
    uint8_t  cat;      // tech_cat_t
    uint32_t last_ms;
} tech_seen_t;

typedef struct {
    char     ssid[33];
    uint8_t  bssid[6];
    uint8_t  channel;
    int8_t   rssi;
    bool     encrypted;
    bool     evil_twin;
    uint32_t last_ms;
} tech_ap_rec_t;

typedef struct {
    uint16_t counts[TECH_CAT_COUNT];
    uint16_t ap_count;
    uint16_t evil_twin_count;
    uint16_t ieee154_pans;
    char     last_evil_ssid[33];
} tech_summary_t;

typedef struct {
    tech_seen_t   seen[TECH_MAX_SEEN];
    int           nseen;
    tech_ap_rec_t aps[TECH_MAX_APS];
    int           naps;
    uint16_t      pans[TECH_MAX_PANS];
    uint32_t      pan_last_ms[TECH_MAX_PANS];
    int           npans;
    char          last_evil_ssid[33];
} tech_state_t;

void tech_init(tech_state_t *s);

tech_cat_t tech_classify_wifi_beacon(tech_state_t *s, const uint8_t bssid[6],
                                     int8_t rssi, uint8_t ch, bool encrypted,
                                     const char *ssid, size_t ssid_len,
                                     uint32_t now_ms, bool *evil_twin_raised);

tech_cat_t tech_classify_ble(tech_state_t *s, const uint8_t mac[6], int8_t rssi,
                             const uint8_t *adv, uint8_t len, uint32_t now_ms);

void tech_note_154_pan(tech_state_t *s, uint16_t pan_id, uint32_t now_ms);

void tech_get_summary(const tech_state_t *s, tech_summary_t *out, uint32_t now_ms);

#ifdef __cplusplus
}
#endif
