#pragma once
#include "event_log.h"
#include <stdint.h>

// Firmware forensic-event recorder: a pure event_log (see event_log.h) persisted
// to NVS, stamped with a boot counter + uptime. Thread-safe. Unifies the
// per-feature journals (jam, follower) into one timeline the operator can read at
// a glance. Call events_start() once at boot; producers call events_record_*.
void events_start(void);

// The same entries as JSON lines on LittleFS. Drones, fake access points and recording devices have their own file, so a
// flood of them cannot rotate everything else away. Each file starts over at 32 KB.
#define EVENTS_JSONL_PATH     "/littlefs/events.jsonl"
#define EVENTS_AIR_JSONL_PATH "/littlefs/events_air.jsonl"

void events_record_jam(uint8_t band, int8_t peak_energy, uint16_t peak_rate, uint16_t duration_s);
void events_record_follower(uint8_t radio, uint8_t tracker_kind, int8_t rssi, uint16_t minutes);
void events_record_kind_alert(uint8_t tracker_kind, uint8_t present, uint8_t baseline);
void events_record_cell_anomaly(uint8_t band, uint8_t flags, uint16_t pci, int16_t sig_x10);
void events_record_drone(uint8_t src, int8_t rssi, uint16_t freq_mhz);
void events_record_rogue_ap(uint8_t channel, int8_t rssi, const char *ssid);
void events_record_recorder(uint8_t maker, uint8_t sure, int8_t rssi);

// How many events of these kinds the rate limit has dropped since boot.
void events_dropped(uint32_t *drone, uint32_t *rogue_ap, uint32_t *recorder);

// Copy up to `max` entries, newest-first, for the API handler. Returns count.
int  events_read(evlog_entry_t *out, int max);
