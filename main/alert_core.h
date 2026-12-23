#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "detect_core.h"   // dc_threat_t

#ifdef __cplusplus
extern "C" {
#endif

// Pure rate-limit / dedup + message formatting for remote alerts. Alerts are
// edge-driven by the event producers; this enforces a per-kind cooldown so a
// flapping detector can't spam the user's phone.
typedef enum {
    ALERT_FOLLOWER = 0, ALERT_JAM, ALERT_JAM_END, ALERT_CELL, ALERT_DRONE, ALERT_ROGUE_AP,
    ALERT_RECORDER, ALERT_KIND_COUNT
} alert_kind_t;

typedef struct {
    uint32_t last_ms[ALERT_KIND_COUNT];
    bool     sent[ALERT_KIND_COUNT];
    bool     jam_told;   // the last ALERT_JAM went, so its "ended" goes too
} alert_state_t;

void alert_init(alert_state_t *s);

// True if an alert of `kind` should be sent now: first-ever, or at least
// `cooldown_ms` since the last of that kind. Records the send time. Wraparound-safe.
// The jam kinds have no cooldown: ALERT_JAM is paced by the journal, ALERT_JAM_END goes once after one.
bool alert_should_send(alert_state_t *s, uint8_t kind, uint32_t now_ms, uint32_t cooldown_ms);

// Control characters in radio text become '?' before it is logged or sent.
void alert_clean_text(char *s);

// ------------------------------------------------------------------ delivery
// Alerts wait in a short queue until Aether has heard the user's network, then leave in one session.

#define ALERT_QUEUE_LEN     8
#define ALERT_TEXT_LEN      192      // a message with its age
#define ALERT_TRIES         5        // a message is dropped after this many failures
#define ALERT_RETRY_MS      60000u   // wait after the 1st failure, doubled after each further one
#define ALERT_SESSION_GAP_MS 60000u  // at most one session in this time
#define ALERT_BEACON_AGE_MS 60000u   // the network must have been heard this lately
#define ALERT_CONNECT_MS    20000u   // to join and get an address
#define ALERT_POST_MS       10000u
#define ALERT_SESSION_MS    45000u
#define ALERT_JOIN_WAIT_MS     60000u    // wait after a failed join or too little memory, doubled each time
#define ALERT_JOIN_WAIT_MAX_MS 900000u
#define ALERT_JOIN_FAILS_SHOWN 3         // failed joins in a row before the user is told
#define ALERT_NEVER         UINT32_MAX

typedef struct { char msg[160]; uint8_t kind, tries; uint32_t next_ms; uint32_t created_ms; } alert_item_t;
typedef struct {
    alert_item_t q[ALERT_QUEUE_LEN]; int n;   // oldest first
    uint8_t  join_fails;                      // failed joins in a row, counted to 5
    uint8_t  room_fails;                      // joins in a row that left too little memory for TLS, to 5
    uint32_t join_at_ms;                      // no join before this, while either of the two
} alert_queue_t;

// Which of `n` items, oldest first, gives way to a new one: the oldest of the kind with the most of them (at a
// tie, of the kind that waits longest), so that a stream of one kind cannot push out the others. Jam "started" and
// "ended" are one kind here.
int alert_victim(const alert_item_t *it, int n);
// False when the queue was full and a message was dropped (alert_victim).
bool alert_queue_push(alert_queue_t *q, uint8_t kind, const char *msg, uint32_t now_ms);
alert_item_t *alert_queue_due(alert_queue_t *q, uint32_t now_ms);   // oldest item due now, or NULL
// Success removes the item. Failure: retry after 60, 120, 240, 480 s, dropped after the 5th.
void alert_queue_result(alert_queue_t *q, alert_item_t *it, bool ok, uint32_t now_ms);
// The queued item that `copy` was taken from, or NULL when it has been dropped meanwhile.
alert_item_t *alert_queue_find(alert_queue_t *q, const alert_item_t *copy);
// What to send: the message, with its age when it is more than 2 minutes old.
void alert_queue_text(const alert_item_t *it, uint32_t now_ms, char *out, size_t n);

// Whether a failed join, or one with too little memory, is still being waited out.
bool alert_join_waiting(const alert_queue_t *q, uint32_t now_ms);

// Whether a session starts now. `held`: the web UI has the radio. The ages are ALERT_NEVER if there is none.
bool alert_session_due(alert_queue_t *q, uint32_t now_ms, bool held, uint32_t beacon_age_ms,
                       uint32_t since_session_ms);

// No join costs a message a try: only a POST does. NOT_STARTED: the radio was not taken, or the web UI took
// it. NO_ROOM: joined and left again, too little memory to send.
typedef enum { ALERT_LINK_UP, ALERT_LINK_FAILED, ALERT_LINK_NOT_STARTED, ALERT_LINK_NO_ROOM } alert_link_result_t;
typedef enum { ALERT_NONE, ALERT_SENT, ALERT_FAILED } alert_outcome_t;   // FAILED: a message was given up

typedef struct {
    alert_link_result_t (*open)(uint32_t timeout_ms);   // leaves nothing open unless it returns UP
    int      (*post)(const char *msg);                  // the HTTP status, negative without an answer
    bool     (*ok)(void);                               // still connected, and the radio still ours
    bool     (*aborted)(void);                          // the web UI took the radio
    void     (*close)(void);
    uint32_t (*now_ms)(void);
    void     (*lock)(void);                             // guards the queue against alerts being raised
    void     (*unlock)(void);
} alert_link_t;

// One session: join, send everything due, leave. Takes the lock itself and never holds it on the network.
void alert_session_run(alert_queue_t *q, const alert_link_t *l, alert_outcome_t *last);

// How long before `at_ms` the beacon of `heard_ms` came: unsigned, so weeks without one never look recent.
uint32_t alert_beacon_age(uint32_t at_ms, uint32_t heard_ms);

// Whether a network name in the air is the one typed. A curly apostrophe counts as a straight one: phones
// put it into hotspot names, and keyboards type the other.
bool alert_ssid_same(const char *want, const char *got, size_t got_len);

// The channel a beacon names for itself, else the one it was heard on (the two can differ by a channel or
// two). 0 when neither is a 2.4 GHz channel.
uint8_t alert_beacon_channel(const uint8_t *ies, size_t len, uint8_t heard_on);

// Build the notification message into buf (snprintf semantics; returns the would-be
// length). The follower's says what it is, how sure that is, and why.
int alert_format_follower(char *buf, size_t n, const char *kind_name, const dc_threat_t *t);
int alert_format_jam(char *buf, size_t n, unsigned band, int peak_dbm,
                     unsigned rate, unsigned dur_s);
int alert_format_cell(char *buf, size_t n, unsigned band, unsigned pci,
                      unsigned flags, int sig_dbm);
int alert_format_drone(char *buf, size_t n, const char *src, const char *label,
                       unsigned freq_mhz, int rssi);
int alert_format_rogue_ap(char *buf, size_t n, const char *ssid,
                          unsigned channel, int rssi);
int alert_format_recorder(char *buf, size_t n, const char *what, const char *maker, const char *sure,
                          int radio_wifi, int rssi);

#ifdef __cplusplus
}
#endif
