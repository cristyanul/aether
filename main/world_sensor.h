// world_sensor.h — Thread-safe ESP-IDF owner of drone_detect & tech_sensor.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "drone_detect.h"
#include "recorder_id.h"
#include "tech_sensor.h"

#ifdef __cplusplus
extern "C" {
#endif

void world_sensor_start(void);

void world_sensor_on_ble(const uint8_t mac[6], bool random_addr, int8_t rssi,
                         const uint8_t *adv, uint8_t len);
void world_sensor_on_wifi_sender(const uint8_t mac[6], int8_t rssi);   // of any management frame
void world_sensor_on_wifi_beacon(const uint8_t bssid[6], int8_t rssi,
                                 uint8_t channel, bool encrypted,
                                 const char *ssid, size_t ssid_len,
                                 const uint8_t *ies, size_t ies_len);
// The last beacon (or probe answer) of the user's alert network (config sta_ssid): its access point, channel,
// time and, unless `ssid` is NULL, its name as it writes it. False when none was heard since that name was set.
bool world_sensor_alert_net(uint8_t bssid[6], uint8_t *channel, uint32_t *heard_ms, char ssid[33]);
void world_sensor_on_wifi_action(const uint8_t src[6], int8_t rssi,
                                 uint8_t channel, const uint8_t *body,
                                 size_t body_len);
void world_sensor_on_vtx(uint16_t freq_mhz, uint8_t bw_mhz,
                         int8_t peak_dbm, uint8_t kind);
void world_sensor_on_spec(const sentinel_spec_t *sp);
void world_sensor_on_154_pan(uint16_t pan_id);
void world_sensor_on_targeted_deauth(void);

void world_sensor_get_summary(tech_summary_t *out);
int  world_sensor_get_drones(drone_rec_t *out, int max);
bool world_sensor_drone_active(void);
void world_sensor_get_recorders(rec_state_t *out, uint32_t *at_ms);   // and the time it is to be read with
void world_sensor_set_frozen(bool frozen);

#ifdef __cplusplus
}
#endif
