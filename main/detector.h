#pragma once
#include "detect_core.h"

#ifdef __cplusplus
extern "C" {
#endif

// A persisted threat-journal entry. Timestamps are relative (no RTC): `boot`
// orders events across reboots, `uptime_min` is minutes since that boot.
typedef struct {
    uint16_t boot;
    uint16_t uptime_min;
    uint8_t  kind;       // dc_tracker_t
    uint8_t  id[6];
    int8_t   rssi;
    uint16_t minutes;    // observed duration at confirmation
    uint8_t  scenes;     // scenes survived
} threat_log_t;

void     detector_start(void);
void     detector_report_sighting(const dc_sighting_t *s); // safe from task ctx
int      detector_threats(dc_threat_t *out, int max);
uint32_t detector_threat_count(void);
uint32_t detector_unreported(void);   // followers since boot that ended before their turn in the log
int      detector_radar(dc_radar_t *out, int max);
int      detector_allowlist(uint8_t (*out)[6], int max);
int      detector_kind_alerts(dc_kind_alert_t *out, int max);
int      detector_threatlog(threat_log_t *out, int max);   // newest-first
bool     detector_alert(void);   // local threat OR live peer report (drives the LED)
// DC_ALLOW_NOT_SAVED: applied until restart, but not written to flash.
dc_allow_result_t detector_allow(const uint8_t id[6], bool on);
void     detector_begin_safe(void);
// Seconds left of the learning window, 0 when it is closed; `keep`: it also stores what it trusts.
uint32_t detector_learn_left_s(bool *keep);
void     detector_set_paused(bool paused);   // while the web page is open: the window stands still
// Whether this device can be asked to play its sound, and the kind of address to reach it by.
bool     detector_ring_target(const uint8_t id[6], bool *random_addr);
void     detector_hint_macro_move(void);
void     detector_report_ap(const uint8_t bssid[6], int8_t rssi);   // a beacon; from any task
void     detector_wifi_busy(void);   // Wi-Fi is on one channel for something else: this scene hears too few beacons
void     detector_report_cfo(dc_radio_t radio, const uint8_t id[6], int32_t cfo_hz, uint16_t sigma_hz);
void     detector_shift_cfo(int32_t delta_ppb);   // the S3 changed its crystal correction

#ifdef __cplusplus
}
#endif
