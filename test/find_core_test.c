// Find it: starts when the page closes, blinks faster when closer, says when the device is not heard.
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "find_core.h"

int main(void)
{
    static const uint8_t id[6] = { 1, 2, 3, 4, 5, 6 }, other[6] = { 1, 2, 3, 4, 5, 7 };
    find_t f = { 0 };
    find_go(&f, 0);
    assert(!find_running(&f, 0));                      // nobody asked
    find_ask(&f, 0, id, 0);
    find_heard(&f, 0, id, -50, 37, 100);
    assert(!f.heard && !find_running(&f, 100));        // the page is still open
    find_go(&f, 1000);
    assert(find_running(&f, 1000) && !find_blink_ms(&f, 1000));
    find_heard(&f, 0, other, -30, 37, 1100);
    find_heard(&f, 1, id, -30, 6, 1100);               // the same number on the other radio
    assert(!f.heard);

    // Closer is faster, all the way, and always within the limits.
    uint16_t last = 0xFFFF;
    uint32_t t = 2000;
    for (int dbm = -100; dbm <= -30; dbm += 5) {
        for (int i = 0; i < 40; i++) find_heard(&f, 0, id, (int8_t)dbm, 37, t += 100);
        uint16_t ms = find_blink_ms(&f, t);
        assert(ms <= last && ms >= FIND_FAST_MS && ms <= FIND_SLOW_MS);
        last = ms;
    }
    assert(last <= FIND_FAST_MS + 30 && f.best == -30);
    // One bad reading hardly changes it.
    find_heard(&f, 0, id, -70, 37, t);
    assert(find_blink_ms(&f, t) < 500);

    assert(find_blink_ms(&f, t + FIND_SILENT_MS) && !find_blink_ms(&f, t + FIND_SILENT_MS + 1));
    t += FIND_SILENT_MS + 1;
    find_heard(&f, 0, id, -90, 37, t);                 // the old level is forgotten
    assert(f.level_x16 == -90 * 16);
    assert(find_running(&f, t + FIND_GIVE_UP_MS) && !find_running(&f, t + FIND_GIVE_UP_MS + 1));
    assert(f.mode == FIND_DONE && f.best == -30);

    find_ask(&f, 0, id, 0);
    find_go(&f, 0);
    find_moved(&f, other);
    find_heard(&f, 0, id, -30, 37, 1);
    assert(!f.heard);
    find_heard(&f, 0, other, -60, 37, 2);
    assert(f.heard && f.best == -60);

    find_ask(&f, 1, id, 6);
    find_go(&f, 5);
    assert(f.channel == 6);                            // goes straight there, before it is heard
    find_heard(&f, 1, id, -128, 11, 6);
    assert(f.channel == 11 && find_blink_ms(&f, 6) == FIND_SLOW_MS);
    find_stop(&f);
    assert(f.mode == FIND_DONE && !find_blink_ms(&f, 7));
    printf("OK\n");
    return 0;
}
