#include "near_core.h"
#include "alert_core.h"   // alert_beacon_channel
#include <string.h>

static void set_name(near_dev_t *d, const uint8_t *s, size_t n)
{
    if (!n || !s[0]) return;   // a hidden network sends no name, or zeros
    d->name_len = (uint8_t)(n > sizeof(d->name) ? sizeof(d->name) : n);
    memcpy(d->name, s, d->name_len);
}

bool near_from_wifi(near_dev_t *d, const uint8_t *f, size_t len, uint8_t heard_on)
{
    if (len < 24) return false;
    uint8_t type = f[0] & 0x0C, ds = f[1] & 0x03;
    if ((type != 0x00 && type != 0x08) || (f[10] & 1)) return false;
    *d = (near_dev_t){ .kind = NEAR_WIFI, .channel = heard_on };
    memcpy(d->id, &f[10], 6);

    if (f[0] == 0x80 || f[0] == 0x50) {   // beacon, probe response
        d->kind = NEAR_AP;
        if (len < 36) return true;
        const uint8_t *ies = &f[36];
        size_t n = len - 36;
        uint8_t ch = alert_beacon_channel(ies, n, heard_on);
        if (ch) {
            d->channel = ch;
            d->told = true;
        }
        if (n >= 2 && ies[0] == 0 && 2u + ies[1] <= n) set_name(d, &ies[2], ies[1]);
        return true;
    }
    if (type == 0x08 && ds == 2) {   // from the access point to one of its devices
        d->kind = NEAR_AP;
        return true;
    }
    if (type == 0x08 && ds == 3) return true;   // between access points: names no network
    const uint8_t *net = type == 0x08 && ds == 1 ? &f[4] : &f[16];
    if (!(net[0] & 1)) memcpy(d->net, net, 6);
    return true;
}

void near_from_ble(near_dev_t *d, const uint8_t mac[6], const uint8_t *adv, size_t len)
{
    *d = (near_dev_t){ .kind = NEAR_BLE };
    memcpy(d->id, mac, 6);
    for (size_t i = 0; adv && i + 1 < len && adv[i] && i + 1u + adv[i] <= len; i += 1u + adv[i]) {
        if (adv[i + 1] == 0x08 || adv[i + 1] == 0x09) set_name(d, &adv[i + 2], adv[i] - 1u);   // short, complete
    }
}

void near_put(near_t *t, const near_dev_t *d, uint32_t now_ms)
{
    near_dev_t *e = NULL, *spare = NULL;
    for (int i = 0; i < NEAR_MAX; i++) {
        near_dev_t *x = &t->dev[i];
        if (x->kind && now_ms - x->last_ms > NEAR_KEEP_MS) x->kind = NEAR_NONE;
        if (x->kind && (x->kind == NEAR_BLE) == (d->kind == NEAR_BLE) && !memcmp(x->id, d->id, 6)) e = x;
        // A free place, else the weakest.
        if (!spare || (spare->kind && (!x->kind || x->rssi < spare->rssi))) spare = x;
    }
    if (!e) {
        if (spare->kind && d->rssi <= spare->rssi) return;
        *spare = *d;
        spare->best = d->rssi;
        spare->last_ms = now_ms;
        return;
    }
    if (d->kind == NEAR_AP) e->kind = NEAR_AP;
    if (d->net[0] | d->net[1] | d->net[2] | d->net[3] | d->net[4] | d->net[5]) memcpy(e->net, d->net, 6);
    if (d->name_len) {
        memcpy(e->name, d->name, sizeof(e->name));
        e->name_len = d->name_len;
    }
    if (d->told || (!e->told && d->rssi >= e->best)) {
        e->channel = d->channel;
        e->told = d->told;
    }
    e->rssi = d->rssi;
    if (d->rssi > e->best) e->best = d->rssi;
    e->bytes = e->bytes > UINT32_MAX - d->bytes ? UINT32_MAX : e->bytes + d->bytes;
    e->last_ms = now_ms;
}

uint8_t near_channel(const near_t *t, const uint8_t id[6])
{
    for (int i = 0; i < NEAR_MAX; i++) {
        const near_dev_t *x = &t->dev[i];
        if (x->kind && x->kind != NEAR_BLE && !memcmp(x->id, id, 6)) return x->channel;
    }
    return 0;
}
