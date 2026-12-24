// Thread-safe owner of near_core.h.
#pragma once
#include "near_core.h"

void    nearby_wifi(const uint8_t *frame, uint16_t sig_len, int8_t rssi, uint8_t channel);   // Wi-Fi driver task
void    nearby_ble(const uint8_t mac[6], int8_t rssi, const uint8_t *adv, uint8_t len);      // NimBLE host task
uint8_t nearby_channel(const uint8_t id[6]);                       // near_channel
bool    nearby_get(int i, near_dev_t *out, uint32_t *age_s);       // i below NEAR_MAX; false for a free place
