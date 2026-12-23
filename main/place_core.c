#include "place_core.h"
#include <string.h>

// One box sends several networks whose addresses differ in the last four bits: it counts once.
static int find(const place_ap_t *a, int n, const uint8_t id[6])
{
    for (int i = 0; i < n; i++) {
        if (memcmp(a[i].id, id, 5) == 0 && (a[i].id[5] ^ id[5]) < 0x10) return i;
    }
    return -1;
}

void place_heard(place_state_t *p, const uint8_t bssid[6], int8_t rssi)
{
    if (bssid[0] & 0x03) return;   // made-up addresses: phone hotspots, which travel along
    int i = find(p->ref, p->nref, bssid);
    if (i >= 0) p->ref[i].heard = true;

    i = find(p->now, p->nnow, bssid);
    if (i < 0) {
        if (p->nnow < PLACE_ANCHORS) {
            i = p->nnow++;
        } else {
            i = 0;
            for (int k = 1; k < PLACE_ANCHORS; k++) if (p->now[k].rssi < p->now[i].rssi) i = k;
            if (p->now[i].rssi >= rssi) return;
        }
        memcpy(p->now[i].id, bssid, 6);
        p->now[i].rssi = rssi;
    } else if (rssi > p->now[i].rssi) {
        p->now[i].rssi = rssi;
    }
}

void place_spoil(place_state_t *p) { p->spoiled = true; }

place_t place_judge(const place_state_t *p)
{
    // Too few now: open country, or a radio that was busy. The devices around decide then.
    if (p->spoiled || p->nref < PLACE_LEAST || p->nnow < PLACE_LEAST) return PLACE_UNKNOWN;
    int kept = 0, fresh = 0;
    for (int i = 0; i < p->nref; i++) kept += p->ref[i].heard;
    for (int i = 0; i < p->nnow; i++) fresh += find(p->ref, p->nref, p->now[i].id) < 0;
    // A quarter may come along: the Wi-Fi of a bus or a car does.
    if (kept * 4 <= p->nref && fresh >= PLACE_LEAST) return PLACE_NEW;
    return kept * 2 > p->nref ? PLACE_SAME : PLACE_UNKNOWN;
}

void place_next(place_state_t *p, bool moved)
{
    // The anchors stay those of the place where we arrived, or a slow walk would lose them one by one unseen.
    if (!p->spoiled && (moved || p->nref < PLACE_LEAST)) {
        memcpy(p->ref, p->now, sizeof(p->ref));
        p->nref = p->nnow;
    } else if (moved) {
        p->nref = 0;
    }
    for (int i = 0; i < p->nref; i++) p->ref[i].heard = false;
    p->nnow = 0;
    p->spoiled = false;
}
