#include "companion_core.h"
#include <string.h>

static void end_pairing(comp_t *c)
{
    if (c->pairing && (c->failed || c->trying)) c->new_pin = true;
    c->pairing = c->trying = false;
    c->failed = 0;
}

void comp_arm(comp_t *c) { c->armed = true; }

comp_mode_t comp_step(comp_t *c, bool enabled, bool page_open, bool connected, uint8_t phones, uint32_t now_ms)
{
    if (!enabled) {
        end_pairing(c);
        c->armed = false;
        return COMP_OFF;
    }
    // The page's access point needs the radio that pairing needs.
    if (page_open) {
        end_pairing(c);
    } else {
        if (c->armed) {
            c->armed = false;
            c->pairing = true;
            c->until_ms = now_ms + COMP_PAIR_MS;
        }
        if (c->pairing && (int32_t)(now_ms - c->until_ms) >= 0) end_pairing(c);
    }
    if (connected) return COMP_CONNECTED;
    if (c->pairing) return COMP_PAIRING;
    return phones ? COMP_ADVERTISING : COMP_NO_PHONE;
}

void comp_try(comp_t *c)
{
    comp_tried(c, false);   // one that was given up
    if (c->pairing) c->trying = true;
}

void comp_tried(comp_t *c, bool ok)
{
    if (!c->trying) return;
    c->trying = false;
    if (ok) end_pairing(c);
    else if (++c->failed >= COMP_PAIR_TRIES) end_pairing(c);
}

bool comp_take_new_pin(comp_t *c)
{
    bool due = c->new_pin;
    c->new_pin = false;
    return due;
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
