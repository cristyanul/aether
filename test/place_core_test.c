// The place from the access points around: a walk moves, a café with changing guests does not.
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "place_core.h"

static void ap(place_state_t *p, int n, int rssi)
{
    uint8_t id[6] = { 0x00, 0x1D, 0x7E, (uint8_t)(n >> 8), (uint8_t)n, 0x10 };
    place_heard(p, id, (int8_t)rssi);
}

// One window with the access points first..first+n-1.
static place_t window(place_state_t *p, int first, int n)
{
    for (int i = 0; i < n; i++) ap(p, first + i, -50 - i);
    place_t v = place_judge(p);
    place_next(p, v == PLACE_NEW);
    return v;
}

int main(void)
{
    place_state_t p = {0};
    assert(window(&p, 0, 8) == PLACE_UNKNOWN);         // the first window has nothing to compare with
    for (int i = 0; i < 20; i++) assert(window(&p, 0, 8) == PLACE_SAME);
    assert(window(&p, 0, 5) == PLACE_SAME);            // some are missed now and then
    assert(window(&p, 100, 8) == PLACE_NEW);
    assert(window(&p, 100, 8) == PLACE_SAME);          // arrived

    // A slow walk: one new access point comes and one goes each window. The anchors stay, so it is noticed.
    int moves = 0;
    for (int i = 1; i <= 24; i++) moves += window(&p, 100 + i, 8) == PLACE_NEW;
    assert(moves == 4);

    // The bus brings its own: two of eight go along.
    memset(&p, 0, sizeof(p));
    for (int stop = 0; stop < 5; stop++) {
        ap(&p, 900, -40);
        ap(&p, 901, -41);
        assert(window(&p, 1000 + 10 * stop, 8) == (stop ? PLACE_NEW : PLACE_UNKNOWN));
    }

    // Too few to tell, at either end: open country.
    memset(&p, 0, sizeof(p));
    window(&p, 0, 2);
    assert(window(&p, 50, 8) == PLACE_UNKNOWN);
    assert(window(&p, 200, 2) == PLACE_UNKNOWN && window(&p, 50, 8) == PLACE_SAME);

    // Most of the old ones missed, and hardly a new one: nothing says that we moved.
    ap(&p, 50, -60);
    ap(&p, 51, -60);
    assert(window(&p, 500, 1) == PLACE_UNKNOWN && window(&p, 50, 8) == PLACE_SAME);

    // A window in which the radio stood on one channel says nothing and leaves the anchors alone.
    for (int i = 0; i < 4; i++) ap(&p, 300 + i, -50);
    place_spoil(&p);
    assert(place_judge(&p) == PLACE_UNKNOWN);
    place_next(&p, false);
    assert(window(&p, 50, 8) == PLACE_SAME);
    // If we moved in it, the old anchors are gone and the next window starts anew.
    place_spoil(&p);
    place_next(&p, true);
    assert(window(&p, 400, 8) == PLACE_UNKNOWN && window(&p, 400, 8) == PLACE_SAME);

    // Hotspots do not count, and one box with several networks counts once.
    memset(&p, 0, sizeof(p));
    uint8_t hotspot[6] = { 0x02, 1, 2, 3, 4, 5 }, box[6] = { 0x00, 1, 2, 3, 4, 0x50 };
    place_heard(&p, hotspot, -30);
    assert(p.nnow == 0);
    for (int i = 0; i < 16; i++) { box[5] = (uint8_t)(0x50 + i); place_heard(&p, box, (int8_t)(-60 + i)); }
    assert(p.nnow == 1 && p.now[0].rssi == -45);

    // The strongest eight stand for the place, whatever the order they are heard in.
    memset(&p, 0, sizeof(p));
    for (int i = 0; i < 20; i++) ap(&p, i, -90 + i);
    assert(p.nnow == 8);
    for (int i = 0; i < 8; i++) assert(p.now[i].rssi >= -78);

    printf("OK\n");
    return 0;
}
