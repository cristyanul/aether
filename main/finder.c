#include "finder.h"
#include "detect_core.h"   // dc_radio_t
#include "freertos/FreeRTOS.h"
#include "esp_timer.h"

static find_t s_find;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

// The clock is read inside the lock: a time from before it can be older than the last frame's, and that age
// would end the search.
#define LOCKED(...) do { portENTER_CRITICAL(&s_mux); __VA_ARGS__; portEXIT_CRITICAL(&s_mux); } while (0)

void finder_ask(uint8_t radio, const uint8_t id[6]) { LOCKED(find_ask(&s_find, radio, id)); }
void finder_cancel(void)                            { LOCKED(s_find = (find_t){ 0 }); }

void finder_page(bool open)
{
    if (open) LOCKED(find_stop(&s_find));
    else LOCKED(find_go(&s_find, now_ms()));
}

void finder_heard(uint8_t radio, const uint8_t id[6], int8_t rssi, uint8_t channel)
{
    if (s_find.mode != FIND_RUNNING) return;   // called for every frame: no lock in the usual case
    LOCKED(find_heard(&s_find, radio, id, rssi, channel, now_ms()));
}

void finder_moved(const uint8_t id[6]) { LOCKED(find_moved(&s_find, id)); }

bool finder_running(void)
{
    bool on;
    LOCKED(on = find_running(&s_find, now_ms()));
    return on;
}

uint16_t finder_blink_ms(void)
{
    uint16_t ms;
    LOCKED(ms = find_blink_ms(&s_find, now_ms()));
    return ms;
}

uint8_t finder_channel(void)
{
    uint8_t ch;
    LOCKED(ch = s_find.mode == FIND_RUNNING && s_find.radio == DC_RADIO_WIFI ? s_find.channel : 0);
    return ch;
}

find_t finder_get(uint32_t *silent_s)
{
    find_t f;
    uint32_t t;
    LOCKED(f = s_find; t = now_ms());
    *silent_s = f.heard ? (t - f.last_ms) / 1000 : 0;
    return f;
}
