// The companion's state machine and its private address.
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "companion_core.h"

// AES-128 encryption for the host only (the device uses mbedTLS), so that the specification's sample
// data is really computed here.
static uint8_t xtime(uint8_t a) { return (uint8_t)((a << 1) ^ ((a >> 7) * 0x1b)); }

static uint8_t sbox(uint8_t x)
{
    uint8_t p = 1, q = 1, box[256];
    do {   // p runs through the field as q runs through the inverses
        p = (uint8_t)(p ^ xtime(p));
        q ^= (uint8_t)(q << 1); q ^= (uint8_t)(q << 2); q ^= (uint8_t)(q << 4);
        if (q & 0x80) q ^= 0x09;
        uint8_t r = q;
        for (int i = 1; i < 5; i++) r ^= (uint8_t)((q << i) | (q >> (8 - i)));
        box[p] = r ^ 0x63;
    } while (p != 1);
    box[0] = 0x63;
    return box[x];
}

static bool aes128(const uint8_t key[16], const uint8_t in[16], uint8_t out[16])
{
    uint8_t k[16], s[16], t[16], rcon = 1;
    memcpy(k, key, 16);
    for (int i = 0; i < 16; i++) s[i] = in[i] ^ k[i];
    for (int round = 1; round <= 10; round++) {
        for (int i = 0; i < 16; i++) t[i] = sbox(s[(i + 4 * (i % 4)) % 16]);   // SubBytes, ShiftRows
        if (round < 10) {
            for (int c = 0; c < 16; c += 4) {
                uint8_t a = t[c], b = t[c + 1], d = t[c + 2], e = t[c + 3], all = a ^ b ^ d ^ e;
                t[c]     ^= all ^ xtime(a ^ b);
                t[c + 1] ^= all ^ xtime(b ^ d);
                t[c + 2] ^= all ^ xtime(d ^ e);
                t[c + 3] ^= all ^ xtime(e ^ a);
            }
        }
        for (int i = 0; i < 4; i++) k[i] ^= sbox(k[12 + (i + 1) % 4]);
        k[0] ^= rcon;
        rcon = xtime(rcon);
        for (int i = 4; i < 16; i++) k[i] ^= k[i - 4];
        for (int i = 0; i < 16; i++) s[i] = t[i] ^ k[i];
    }
    memcpy(out, s, 16);
    return true;
}

static bool no_aes(const uint8_t key[16], const uint8_t in[16], uint8_t out[16])
{
    (void)key; (void)in; (void)out;
    return false;
}

static void test_address(void)
{
    // Core specification, Vol 3, Part H, D.7: IRK ec0234a3...397d9b and prand 708194 give ah = 0dfbaa.
    // NimBLE holds the key, and the address, least significant byte first.
    const uint8_t irk[16] = { 0x9b, 0x7d, 0x39, 0x0a, 0xa6, 0x10, 0x10, 0x34,
                              0x05, 0xad, 0xc8, 0x57, 0xa3, 0x34, 0x02, 0xec };
    const uint8_t want[6] = { 0xaa, 0xfb, 0x0d, 0x94, 0x81, 0x70 };
    uint8_t addr[6];
    assert(comp_rpa(irk, 0x708194, aes128, addr));
    assert(memcmp(addr, want, 6) == 0);
    // The two top bits mark a resolvable address whatever the random number says.
    assert(comp_rpa(irk, 0xffb08194, aes128, addr));
    assert(memcmp(addr, want, 6) == 0);
    // The 22 random bits are never all zero or all one.
    assert(comp_rpa(irk, 0, aes128, addr));
    assert(addr[3] == 1 && addr[4] == 0 && addr[5] == 0x40);
    assert(comp_rpa(irk, 0x3fffff, aes128, addr));
    assert(addr[3] == 0xfe && addr[4] == 0xff && addr[5] == 0x7f);
    assert(!comp_rpa(irk, 1, no_aes, addr));
}

static void test_rotation(void)
{
    assert(comp_next_rotation(1000, 0) == 1000 + 900000);
    assert(comp_next_rotation(1000, 299999) == 1000 + 600001);
    assert(comp_next_rotation(1000, 300000) == 1000 + 900000);
    assert(comp_next_rotation(0xfffffff0u, 0) == 899984u);   // the clock wraps
}

static void test_modes(void)
{
    comp_t c = {0};
    assert(comp_step(&c, false, false, false, 2, 0) == COMP_OFF);
    assert(comp_step(&c, true, false, false, 0, 0) == COMP_NO_PHONE);   // nothing is advertised
    assert(comp_step(&c, true, false, false, 1, 0) == COMP_ADVERTISING);
    assert(comp_step(&c, true, true, false, 1, 0) == COMP_ADVERTISING);   // the page does not silence it
    assert(comp_step(&c, true, false, true, 1, 0) == COMP_CONNECTED);
    assert(strcmp(comp_mode_name(COMP_NO_PHONE), "no_phone") == 0);
    assert(strcmp(comp_mode_name(COMP_OFF), "off") == 0);
}

static void test_pairing_window(void)
{
    comp_t c = {0};
    comp_arm(&c);   // pressed on the page
    assert(comp_step(&c, true, true, false, 0, 1000) == COMP_NO_PHONE && !c.pairing);
    assert(comp_step(&c, true, true, false, 0, 900000) == COMP_NO_PHONE);   // it waits for the page
    assert(comp_step(&c, true, false, false, 0, 900000) == COMP_PAIRING);   // five minutes from closing
    assert(comp_step(&c, true, false, false, 0, 900000 + 299999) == COMP_PAIRING);
    assert(comp_step(&c, true, false, false, 0, 900000 + 300000) == COMP_NO_PHONE && !c.pairing);
    assert(!comp_take_new_pin(&c));

    // Opening the page again, or switching the companion off, ends it.
    comp_arm(&c);
    assert(comp_step(&c, true, false, false, 0, 0) == COMP_PAIRING);
    assert(comp_step(&c, true, true, false, 0, 1) == COMP_NO_PHONE);
    assert(comp_step(&c, true, false, false, 0, 2) == COMP_NO_PHONE);
    comp_arm(&c);
    assert(comp_step(&c, false, true, false, 0, 3) == COMP_OFF && !c.armed);
    assert(comp_step(&c, true, false, false, 0, 4) == COMP_NO_PHONE);
}

static void test_attempts(void)
{
    comp_t c = {0};
    comp_arm(&c);
    comp_step(&c, true, false, false, 0, 0);
    for (int i = 0; i < 4; i++) {
        comp_try(&c);
        comp_tried(&c, false);
        comp_tried(&c, false);   // one attempt is reported by more than one event
    }
    assert(c.pairing && !comp_take_new_pin(&c));
    comp_try(&c);
    comp_tried(&c, false);
    assert(!c.pairing);
    // A guesser learns bits of the PIN from each wrong one: it is not offered twice.
    assert(comp_take_new_pin(&c) && !comp_take_new_pin(&c));

    // An attempt that is given up counts when the next one starts.
    comp_arm(&c);
    comp_step(&c, true, false, false, 0, 0);
    for (int i = 0; i < 6; i++) comp_try(&c);
    assert(!c.pairing && comp_take_new_pin(&c));

    // Success ends pairing mode; the PIN changes only if somebody had missed.
    comp_arm(&c);
    comp_step(&c, true, false, false, 0, 0);
    comp_try(&c);
    comp_tried(&c, true);
    assert(!c.pairing && !comp_take_new_pin(&c));
    comp_arm(&c);
    comp_step(&c, true, false, false, 0, 0);
    comp_try(&c);
    comp_tried(&c, false);
    comp_try(&c);
    comp_tried(&c, true);
    assert(!c.pairing && comp_take_new_pin(&c));
    comp_tried(&c, true);   // a bonded phone encrypting later is not an attempt
    assert(!comp_take_new_pin(&c));
}

static void test_link(void)
{
    comp_t c = {0};
    assert(comp_link(&c, false, false, 0) == COMP_LINK_DROP);      // unknown phone, not pairing
    assert(comp_link(&c, true, false, 0) == COMP_LINK_KEEP);
    assert(comp_link(&c, true, false, 60000) == COMP_LINK_DROP);   // never proved its key
    assert(comp_link(&c, true, true, 29999) == COMP_LINK_KEEP);
    assert(comp_link(&c, true, true, 30000) == COMP_LINK_SLOW);
    c.pairing = true;
    assert(comp_link(&c, false, false, 0) == COMP_LINK_KEEP);
    // There is one link: a phone that is paired already must not sit on it while another one pairs. One
    // that lost its bond does not get as far as encrypting and can pair again.
    assert(comp_link(&c, true, false, 0) == COMP_LINK_KEEP);
    assert(comp_link(&c, true, true, 0) == COMP_LINK_DROP);
}

int main(void)
{
    test_address();
    test_rotation();
    test_modes();
    test_pairing_window();
    test_attempts();
    test_link();
    printf("OK\n");
    return 0;
}
