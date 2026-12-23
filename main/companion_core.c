#include "companion_core.h"
#include <stdio.h>
#include <string.h>

static void end_pairing(comp_t *c, comp_end_t how)
{
    if (!c->pairing) return;
    c->pairing = false;
    c->failed = 0;
    c->ended = how;
    c->fresh = true;
}

void comp_arm(comp_t *c) { c->armed = true; }

comp_mode_t comp_step(comp_t *c, bool enabled, bool page_open, bool connected, uint8_t phones, uint32_t now_ms)
{
    // The page's access point needs the radio that pairing needs.
    if (!enabled || page_open) {
        end_pairing(c, COMP_END_STOPPED);
        if (!enabled) c->armed = false;
    } else {
        if (c->armed) {
            c->armed = false;
            c->pairing = true;
            c->failed = 0;
            c->until_ms = now_ms + COMP_PAIR_MS;
        }
        if (c->pairing && (int32_t)(now_ms - c->until_ms) >= 0) end_pairing(c, COMP_END_TIMEOUT);
    }
    if (c->fresh) {
        c->fresh = false;
        c->ended_ms = now_ms;
    }
    if (!enabled) return COMP_OFF;
    if (connected) return COMP_CONNECTED;
    if (c->pairing) return COMP_PAIRING;
    return phones ? COMP_ADVERTISING : COMP_NO_PHONE;
}

void comp_failed(comp_t *c)
{
    if (c->pairing && ++c->failed >= COMP_PAIR_TRIES) end_pairing(c, COMP_END_PINS);
}

void comp_paired(comp_t *c)  { end_pairing(c, COMP_END_PAIRED); }
void comp_unsaved(comp_t *c) { end_pairing(c, COMP_END_UNSAVED); }

const char *comp_end_name(comp_end_t e)
{
    switch (e) {
        case COMP_END_PAIRED:  return "paired";
        case COMP_END_TIMEOUT: return "timeout";
        case COMP_END_PINS:    return "pins";
        case COMP_END_UNSAVED: return "unsaved";
        case COMP_END_STOPPED: return "stopped";
        default:               return "";
    }
}

void comp_alert_add(comp_alerts_t *a, uint8_t kind, const char *msg, uint32_t now_ms)
{
    if (a->n == COMP_ALERTS) {
        int v = alert_victim(a->kept, a->n--);
        memmove(&a->kept[v], &a->kept[v + 1], (size_t)(a->n - v) * sizeof(a->kept[0]));
        memmove(&a->number[v], &a->number[v + 1], (size_t)(a->n - v) * sizeof(a->number[0]));
    }
    a->number[a->n] = ++a->last;
    alert_item_t *it = &a->kept[a->n++];
    it->kind = kind;
    size_t len = strnlen(msg, sizeof(it->msg) - 1);   // no printf: the caller holds a spinlock
    memcpy(it->msg, msg, len);
    it->msg[len] = '\0';
    it->created_ms = now_ms;
}

uint32_t comp_alert_next(const comp_alerts_t *a, uint32_t got)
{
    for (int i = 0; i < a->n; i++) if (a->number[i] > got) return a->number[i];
    return 0;
}

const alert_item_t *comp_alert(const comp_alerts_t *a, uint32_t number)
{
    for (int i = 0; i < a->n; i++) if (a->number[i] == number) return &a->kept[i];
    return NULL;
}

void comp_alert_text(const alert_item_t *it, uint32_t number, uint32_t now_ms, char *out, size_t n)
{
    int at = snprintf(out, n, "#%u ", (unsigned)number);
    if (at > 0 && (size_t)at < n) alert_queue_text(it, now_ms, out + at, n - (size_t)at);
}

uint32_t *comp_phone_got(comp_phone_t p[COMP_PHONES], const uint8_t id[COMP_ID_LEN])
{
    comp_phone_t *vacant = NULL;
    for (int i = 0; i < COMP_PHONES; i++) {
        if (p[i].used && memcmp(p[i].id, id, COMP_ID_LEN) == 0) return &p[i].got;
        if (!p[i].used && !vacant) vacant = &p[i];
    }
    if (!vacant) return NULL;
    vacant->used = true;
    vacant->got = 0;
    memcpy(vacant->id, id, COMP_ID_LEN);
    return &vacant->got;
}

void comp_phones_keep(comp_phone_t p[COMP_PHONES], const uint8_t *ids, int n)
{
    for (int i = 0; i < COMP_PHONES; i++) {
        bool keep = false;
        for (int j = 0; j < n; j++) keep |= memcmp(p[i].id, ids + j * COMP_ID_LEN, COMP_ID_LEN) == 0;
        if (!keep) p[i].used = false;
    }
}

const char *comp_mode_name(comp_mode_t m)
{
    switch (m) {
        case COMP_NO_PHONE:    return "no_phone";
        case COMP_PAIRING:     return "pairing";
        case COMP_ADVERTISING: return "advertising";
        case COMP_CONNECTED:   return "connected";
        default:               return "off";
    }
}

comp_link_t comp_link(const comp_t *c, bool known, bool authenticated, uint32_t age_ms)
{
    // In pairing mode an encrypted link is one paired before (a new phone's pairing ends the mode), and it
    // would hold the only link there is.
    if (c->pairing ? authenticated : !known) return COMP_LINK_DROP;
    if (!authenticated) return age_ms >= COMP_AUTH_MS ? COMP_LINK_DROP : COMP_LINK_KEEP;
    return age_ms >= COMP_SLOW_MS ? COMP_LINK_SLOW : COMP_LINK_KEEP;
}

uint32_t comp_next_rotation(uint32_t now_ms, uint32_t rnd)
{
    return now_ms + COMP_ROTATE_MS - rnd % COMP_ROTATE_SPREAD_MS;
}

bool comp_rpa(const uint8_t irk[16], uint32_t rnd, comp_aes_fn aes, uint8_t addr[6])
{
    uint32_t prand = rnd & 0x3fffffu;
    if (prand == 0 || prand == 0x3fffffu) prand ^= 1;   // the specification forbids both
    prand |= 0x400000u;                                 // 01 in the top bits: resolvable

    uint8_t key[16], in[16] = {0}, out[16];
    for (int i = 0; i < 16; i++) key[i] = irk[15 - i];
    in[13] = (uint8_t)(prand >> 16);
    in[14] = (uint8_t)(prand >> 8);
    in[15] = (uint8_t)prand;
    if (!aes(key, in, out)) return false;

    for (int i = 0; i < 3; i++) {
        addr[i] = out[15 - i];               // the hash
        addr[3 + i] = (uint8_t)(prand >> (8 * i));
    }
    return true;
}
