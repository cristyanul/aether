// Pure ring-buffer forensic event log. No FreeRTOS, no esp_*/NVS — compiles
// host-side for unit tests (see test/event_log_test.c). The firmware wrapper
// (events.c) owns persistence (NVS) and the clock (boot counter + uptime).
#include "event_log.h"
#include <string.h>

void evlog_init(evlog_t *l)
{
    memset(l, 0, sizeof(*l));
}

void evlog_append(evlog_t *l, const evlog_entry_t *e)
{
    l->e[l->head] = *e;
    l->head = (uint8_t)((l->head + 1) % EVLOG_CAP);
    if (l->count < EVLOG_CAP) l->count++;   // saturate; head wrap overwrites oldest
}

int evlog_read(const evlog_t *l, evlog_entry_t *out, int max)
{
    int n = 0;
    for (int i = 0; i < l->count && n < max; i++) {
        // Walk back from the most recently written slot (head - 1).
        int idx = (l->head - 1 - i + 2 * EVLOG_CAP) % EVLOG_CAP;
        out[n++] = l->e[idx];
    }
    return n;
}

int evlog_count(const evlog_t *l)
{
    return l->count;
}
