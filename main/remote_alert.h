#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "detect_core.h"   // dc_threat_t

// Remote alerting: a short notification to the user's webhook when a follower, jam, drone, fake cell, fake
// access point or recording device is confirmed. Raising one only rate-limits it (alert_core.h), hands it to the phone companion
// when that is on (ble_companion.h), and queues it for the webhook when alerting is on and both the webhook
// and the Wi-Fi for alerts are set: one task joins the user's network when its beacon is near and posts what
// waits (wifi_uplink.h). Both paths are off by default. Delivery was not tried on a radio.

// What one HTTPS request needs: in one piece, and in all. The emulated peak was 33 KB, plus 10 KB of
// margin. Not measured on hardware.
#define TLS_MIN_BLOCK     (20 * 1024)
#define TLS_MIN_FREE      (43 * 1024)

void remote_alert_init(void);   // before anything can raise an alert
void remote_alert_follower(const dc_threat_t *t);
void remote_alert_recorder(uint8_t maker, uint8_t sure, uint8_t radio, int8_t rssi);   // rec_maker_t, rec_sure_t
void remote_alert_jam(uint8_t band, int8_t peak_energy, uint16_t rate, uint16_t dur_s);   // 0 s: it started
void remote_alert_cell(uint8_t band, uint16_t pci, uint8_t flags, int16_t sig_dbm);
void remote_alert_drone(const char *src, const char *label, uint16_t freq_mhz, int8_t rssi);
void remote_alert_rogue_ap(const char *ssid, uint8_t channel, int8_t rssi);
bool remote_alert_ready(void);          // switched on and fully configured
void remote_alert_test(void);
const char *remote_alert_state(void);   // "idle", "waiting", "queued", "sent", "failed", "no_join", "no_memory"
bool remote_alert_listening(void);      // an alert waits for its network to be heard
