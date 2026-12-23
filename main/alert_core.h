#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// Pure rate-limit / dedup + message formatting for remote alerts. Alerts are
// edge-driven by the event producers; this enforces a per-kind cooldown so a
// flapping detector can't spam the user's phone.
typedef enum { ALERT_FOLLOWER = 0, ALERT_JAM, ALERT_CELL, ALERT_DRONE, ALERT_ROGUE_AP, ALERT_KIND_COUNT } alert_kind_t;

typedef struct {
    uint32_t last_ms[ALERT_KIND_COUNT];
    bool     sent[ALERT_KIND_COUNT];
} alert_state_t;

void alert_init(alert_state_t *s);

// True if an alert of `kind` should be sent now: first-ever, or at least
// `cooldown_ms` since the last of that kind. Records the send time. Wraparound-safe.
bool alert_should_send(alert_state_t *s, uint8_t kind, uint32_t now_ms, uint32_t cooldown_ms);

// Control characters in radio text become '?' before it is logged or sent.
void alert_clean_text(char *s);

// Build the notification message into buf (snprintf semantics; returns the would-be
// length). radio_wifi: nonzero = Wi-Fi, 0 = BLE.
int alert_format_follower(char *buf, size_t n, const char *kind_name,
                          int radio_wifi, int rssi, int minutes);
int alert_format_jam(char *buf, size_t n, unsigned band, int peak_dbm,
                     unsigned rate, unsigned dur_s);
int alert_format_cell(char *buf, size_t n, unsigned band, unsigned pci,
                      unsigned flags, int sig_dbm);
int alert_format_drone(char *buf, size_t n, const char *src, const char *label,
                       unsigned freq_mhz, int rssi);
int alert_format_rogue_ap(char *buf, size_t n, const char *ssid,
                          unsigned channel, int rssi);

#ifdef __cplusplus
}
#endif
