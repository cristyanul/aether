#include "nearby.h"
#include "drone_detect.h"   // drone_wifi_body_len
#include "freertos/FreeRTOS.h"
#include "esp_timer.h"

static near_t s_near;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

// The clock is read inside the lock, as in finder.c.
#define LOCKED(...) do { portENTER_CRITICAL(&s_mux); __VA_ARGS__; portEXIT_CRITICAL(&s_mux); } while (0)

void nearby_wifi(const uint8_t *frame, uint16_t sig_len, int8_t rssi, uint8_t channel)
{
    near_dev_t d;
    if (!near_from_wifi(&d, frame, 24 + drone_wifi_body_len(sig_len, 24), channel)) return;
    d.rssi = rssi;
    d.bytes = sig_len;
    LOCKED(near_put(&s_near, &d, now_ms()));
}

void nearby_ble(const uint8_t mac[6], int8_t rssi, const uint8_t *adv, uint8_t len)
{
    near_dev_t d;
    near_from_ble(&d, mac, adv, len);
    d.rssi = rssi;
    d.bytes = len;
    LOCKED(near_put(&s_near, &d, now_ms()));
}

uint8_t nearby_channel(const uint8_t id[6])
{
    uint8_t ch;
    LOCKED(ch = near_channel(&s_near, id));
    return ch;
}

bool nearby_get(int i, near_dev_t *out, uint32_t *age_s)
{
    LOCKED(*out = s_near.dev[i]; *age_s = (now_ms() - out->last_ms) / 1000);
    return out->kind != NEAR_NONE;
}
