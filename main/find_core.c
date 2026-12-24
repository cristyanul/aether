#include "find_core.h"
#include <string.h>

void find_ask(find_t *f, uint8_t radio, const uint8_t id[6], uint8_t channel)
{
    *f = (find_t){ .mode = FIND_ASKED, .radio = radio, .channel = channel };
    memcpy(f->id, id, 6);
}

void find_go(find_t *f, uint32_t now_ms)
{
    if (f->mode != FIND_ASKED) return;
    f->mode = FIND_RUNNING;
    f->last_ms = now_ms;
}

void find_stop(find_t *f)
{
    if (f->mode == FIND_RUNNING) f->mode = FIND_DONE;
}

void find_heard(find_t *f, uint8_t radio, const uint8_t id[6], int8_t rssi, uint8_t channel, uint32_t now_ms)
{
    if (f->mode != FIND_RUNNING || radio != f->radio || memcmp(id, f->id, 6)) return;
    int x = rssi * 16;
    // One reading is worth little: a body or a wall in between costs 10 dB and more. After a silence the old
    // level says nothing about where we are now.
    if (!f->heard || now_ms - f->last_ms > FIND_SILENT_MS) f->level_x16 = (int16_t)x;
    else f->level_x16 = (int16_t)(f->level_x16 + (x - f->level_x16) / 4);
    if (!f->heard || rssi > f->best) f->best = rssi;
    f->heard = true;
    f->channel = channel;
    f->last_ms = now_ms;
}

void find_moved(find_t *f, const uint8_t id[6])
{
    if (f->mode == FIND_RUNNING) memcpy(f->id, id, 6);
}

bool find_running(find_t *f, uint32_t now_ms)
{
    if (f->mode == FIND_RUNNING && now_ms - f->last_ms > FIND_GIVE_UP_MS) f->mode = FIND_DONE;
    return f->mode == FIND_RUNNING;
}

uint16_t find_blink_ms(const find_t *f, uint32_t now_ms)
{
    if (f->mode != FIND_RUNNING || !f->heard || now_ms - f->last_ms > FIND_SILENT_MS) return 0;
    int span = (FIND_NEAR_DBM - FIND_FAR_DBM) * 16, x = f->level_x16 - FIND_FAR_DBM * 16;
    if (x < 0) x = 0;
    if (x > span) x = span;
    return (uint16_t)(FIND_SLOW_MS - (FIND_SLOW_MS - FIND_FAST_MS) * x / span);
}
