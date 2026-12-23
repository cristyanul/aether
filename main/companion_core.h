// The phone companion's decisions, host-tested: what is on the air, when a new phone may pair, what happens
// to a link, which alerts a phone still lacks, and the private address. ble_companion.c does the Bluetooth.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "alert_core.h"   // alert_item_t and the text with its age

#ifdef __cplusplus
extern "C" {
#endif

#define COMP_PAIR_MS         300000u   // pairing mode, from the closing of the page
#define COMP_PAIR_TRIES      5         // failed pairings that end it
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

typedef enum {
    COMP_END_NONE = 0,
    COMP_END_PAIRED,
    COMP_END_TIMEOUT,
    COMP_END_PINS,      // too many failed pairings
    COMP_END_UNSAVED,   // paired, but the bond could not be written
    COMP_END_STOPPED,   // the page was opened or the companion switched off
} comp_end_t;

typedef struct {
    bool       armed;     // "Pair a phone" was pressed; pairing starts once the page is closed
    bool       pairing;
    uint8_t    failed;
    uint32_t   until_ms;
    comp_end_t ended;     // how the last pairing mode ended,
    uint32_t   ended_ms;  // and when
    bool       fresh;     // ended, and not yet given its time
} comp_t;

void        comp_arm(comp_t *c);
comp_mode_t comp_step(comp_t *c, bool enabled, bool page_open, bool connected, uint8_t phones, uint32_t now_ms);
// The three are ignored outside pairing mode.
void        comp_failed(comp_t *c);    // a pairing failed; each one counts
void        comp_paired(comp_t *c);    // a new phone paired and its bond is stored
void        comp_unsaved(comp_t *c);   // a new phone paired and its bond is not
const char *comp_mode_name(comp_mode_t m);
const char *comp_end_name(comp_end_t e);   // "" for none

// Alerts for the phones: a few, oldest first, numbered from 1 since the start, in RAM. When full, one gives way
// (alert_victim), never the newest.
#define COMP_ALERTS 4
typedef struct { uint32_t last; int n; uint32_t number[COMP_ALERTS]; alert_item_t kept[COMP_ALERTS]; } comp_alerts_t;

void     comp_alert_add(comp_alerts_t *a, uint8_t kind, const char *msg, uint32_t now_ms);
// The number of the oldest kept alert that a phone which has had `got` still lacks, 0 when none.
uint32_t comp_alert_next(const comp_alerts_t *a, uint32_t got);
const alert_item_t *comp_alert(const comp_alerts_t *a, uint32_t number);   // NULL when not kept
// "#7 text (12 min ago)"; the age is left out up to 2 minutes.
void     comp_alert_text(const alert_item_t *it, uint32_t number, uint32_t now_ms, char *out, size_t n);

// What each bonded phone has had. An id is its identity address with the type.
#define COMP_PHONES 4
#define COMP_ID_LEN 7
typedef struct { bool used; uint8_t id[COMP_ID_LEN]; uint32_t got; } comp_phone_t;

// The number of the last alert `id` has had, 0 for a new record. NULL when all records are taken.
uint32_t *comp_phone_got(comp_phone_t p[COMP_PHONES], const uint8_t id[COMP_ID_LEN]);
// Forgets the phones that are not among the `n` ids.
void      comp_phones_keep(comp_phone_t p[COMP_PHONES], const uint8_t *ids, int n);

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
