#pragma once
#include <stdint.h>

// Remote alerting: POST a short notification to the user-configured webhook when a
// follower or jam is confirmed, rate-limited per kind (see alert_core.h). No-op
// unless config alert_enabled and a webhook URL are set. Off by default.
//
// NOTE: delivery requires the STA to have upstream internet; the device does not
// provision/associate to an AP here, so end-to-end delivery needs HIL validation
// (the RF-coexistence with channel-hopping decoys is untested). The alert LOGIC and
// POST path are complete and unit-tested.
void remote_alert_follower(uint8_t radio, uint8_t tracker_kind, int8_t rssi, uint16_t minutes);
void remote_alert_jam(uint8_t band, int8_t peak_energy, uint16_t rate, uint16_t dur_s);
void remote_alert_cell(uint8_t band, uint16_t pci, uint8_t flags, int16_t sig_dbm);
void remote_alert_drone(const char *src, const char *label, uint16_t freq_mhz, int8_t rssi);
void remote_alert_rogue_ap(const char *ssid, uint8_t channel, int8_t rssi);
