// The phone companion's decisions, host-tested: what is on the air, when a new phone may pair, what happens
// to a link, and the private address. ble_companion.c does the Bluetooth.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define COMP_PAIR_MS         300000u   // pairing mode, from the closing of the page
#define COMP_PAIR_TRIES      5         // failed PIN attempts that end it
#define COMP_ROTATE_MS       900000u   // a new address after this long,
#define COMP_ROTATE_SPREAD_MS 300000u  // less a random part, so that the changes have no fixed rhythm
#define COMP_AUTH_MS         60000u    // a link that has not proved its key by then is dropped
#define COMP_SLOW_MS         30000u    // then the link is slowed down, to leave the radio to the scan

typedef enum {
    COMP_OFF = 0,
    COMP_NO_PHONE,      // on, nobody paired: nothing is advertised
    COMP_PAIRING,       // name and service advertised, a new phone may pair
    COMP_ADVERTISING,   // no name: paired phones know the address
    COMP_CONNECTED,
} comp_mode_t;

typedef struct {
    bool     armed;     // "Pair a phone" was pressed; pairing starts once the page is closed
    bool     pairing;
    bool     trying;    // a phone that may be guessing the PIN is on the link
    bool     new_pin;
    uint8_t  failed;
    uint32_t until_ms;
} comp_t;

void        comp_arm(comp_t *c);
comp_mode_t comp_step(comp_t *c, bool enabled, bool page_open, bool connected, uint8_t phones, uint32_t now_ms);
void        comp_try(comp_t *c);             // a phone that is not paired is on the link in pairing mode
void        comp_tried(comp_t *c, bool ok);  // and paired, or did not; ignored when nobody was asked
// True once after a pairing mode with a failed attempt: each one tells a guesser bits of a fixed PIN.
bool        comp_take_new_pin(comp_t *c);
const char *comp_mode_name(comp_mode_t m);

typedef enum { COMP_LINK_KEEP, COMP_LINK_SLOW, COMP_LINK_DROP } comp_link_t;
// `known`: the phone has a bond made with our PIN. `authenticated`: this link is encrypted with it.
// In pairing mode an already paired phone is dropped.
comp_link_t comp_link(const comp_t *c, bool known, bool authenticated, uint32_t age_ms);

uint32_t comp_next_rotation(uint32_t now_ms, uint32_t rnd);

// AES-128 of one block, key and data most significant byte first. False when it could not.
typedef bool (*comp_aes_fn)(const uint8_t key[16], const uint8_t in[16], uint8_t out[16]);
// A resolvable private address from our identity key (function ah, Core specification Vol 3, Part H,
// 2.2.2). `irk` and `addr` are least significant byte first, as NimBLE holds them; `rnd` is random.
bool comp_rpa(const uint8_t irk[16], uint32_t rnd, comp_aes_fn aes, uint8_t addr[6]);

#ifdef __cplusplus
}
#endif
