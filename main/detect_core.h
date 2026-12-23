#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "place_core.h"   // place_t

#ifdef __cplusplus
extern "C" {
#endif

// 48 bytes each, all of it static RAM on the C6. 256 already find a follower among 250 devices; the rest is
// room for a place where most of them are close, and for a flood of made-up addresses.
#define DC_MAX_DEVICES 384
#define DC_KEEP_MAX    (DC_MAX_DEVICES / 2)   // records worth keeping that may push newcomers out
#define DC_ALLOW_MAX   32

typedef enum { DC_RADIO_BLE = 0, DC_RADIO_WIFI = 1 } dc_radio_t;
typedef enum { DC_TRK_NONE = 0, DC_TRK_APPLE_FINDMY, DC_TRK_SAMSUNG, DC_TRK_TILE, DC_TRK_GOOGLE_FMDN,
               DC_TRK_CHIPOLO, DC_TRK_OTHER } dc_tracker_t;   // OTHER: speaks the common tracker format, network unknown
#define DC_TRK_COUNT 7   // number of dc_tracker_t values (index by the enum)

// device-record flags
#define DC_F_ALLOW   0x01u   // trusted ("my device")
#define DC_F_THREAT  0x02u   // currently scored as a follower
#define DC_F_KEEP    0x04u   // user-trusted rotating address: the trust lives only in this record
#define DC_F_DENY    0x08u   // user removed trust: learning skips this record
#define DC_F_LINKED  0x10u   // has taken over an earlier address: it takes over only one
#define DC_F_INHERITED 0x20u // ALLOW, KEEP or DENY came through that link, not from the user
#define DC_F_OWN_ALLOW 0x40u // learned trust of its own, read only while DC_F_INHERITED covers it
#define DC_F_REPORTED 0x80u  // dc_report handed this follower out; kept while only its level goes up and down

// One stored trust-list entry. Also the NVS layout.
// A tag that may play its sound for a stranger: away from its owner, and of a network with a known way.
static inline bool dc_can_ring(uint8_t radio, uint8_t kind, uint8_t away)
{
    return radio == DC_RADIO_BLE && away &&
           (kind == DC_TRK_APPLE_FINDMY || kind == DC_TRK_GOOGLE_FMDN || kind == DC_TRK_OTHER);
}

typedef struct { uint8_t id[6]; uint8_t user; } dc_allow_ent_t;   // user 1 = the user tapped Trust

typedef struct {
    dc_radio_t radio;
    uint8_t    id[6];         // in frame order (AA:BB:..) for both radios
    int8_t     rssi;
    uint8_t    channel;
    uint16_t   fp;            // fingerprint (BLE payload / Wi-Fi OUI+IE hash)
    uint8_t    tracker_kind;  // dc_tracker_t
    uint8_t    separated;     // 1 = tracker in DULT separated / offline-finding mode
    uint8_t    rotating;      // 1 = private address that changes: never stored as trusted
    uint8_t    random_addr;   // BLE: 1 = a random address, 0 = a public one; needed to connect to it
} dc_sighting_t;

typedef struct {
    uint8_t  id[6];
    uint8_t  radio;
    uint8_t  tracker_kind;
    uint16_t fp;
    uint16_t heir;            // superseded only: 1 + the slot that took over, 0 if none
    uint32_t first_seen_ms;
    uint32_t last_seen_ms;    // heard by the C6 or the S3
    uint16_t sightings;
    uint8_t  scenes_survived;
    uint8_t  flags;
    uint8_t  separated;       // 1 = seen advertising in DULT separated mode (sticky)
    uint8_t  rotating;        // see dc_sighting_t
    uint8_t  in_prev_scene;   // scene-model scratch: bit 0 present, bit 1 under its own address
    uint8_t  in_curr_scene;
    int32_t  cfo_hz;          // PHY carrier frequency offset from S3 Sentinel (optional)
    uint16_t cfo_sigma_hz;    // one sigma of cfo_hz, at least 40
    bool     has_cfo;
    bool     superseded;      // the device moved to a new address: this record is spent
    int8_t   rssi_ewma;
    int8_t   rssi_then[2];    // rssi_ewma at the end of the last scene and of the one before
    uint8_t  random_addr;     // see dc_sighting_t
    // What scenes_survived and first_seen_ms would be had this record not taken
    // over another: a wrong link is undone by going back to them.
    uint8_t  own_scenes;
    uint8_t  excess;          // of the count this record took over, what was not the old one's own
    bool     missed;          // counted in dc_state_t.unreported
    uint32_t own_first_ms;
} dc_dev_t;

// How sure we are that it follows. MAYBE: only a swarm peer says so.
typedef enum { DC_MAYBE = 0, DC_LIKELY, DC_VERY_LIKELY } dc_sure_t;

typedef struct {
    uint8_t  id[6];
    uint8_t  radio;
    uint8_t  tracker_kind;
    int8_t   rssi;
    uint16_t minutes;   // observed duration, minutes
    uint8_t  scenes;    // moves it stayed through; of a tracker that changes its address: its kind
    uint8_t  sure;      // dc_sure_t
    bool     away;      // a tracker seen away from its owner
    int8_t   trend;     // against a minute ago: 1 closer, -1 farther
    uint16_t fp;        // fingerprint (for kind+fp peer matching across MAC churn)
    bool     from_peer; // a swarm peer reported this address: no need to tell the swarm
} dc_threat_t;

typedef enum { DC_CAT_THREAT = 0, DC_CAT_TRUSTED = 1, DC_CAT_PEER = 2 } dc_category_t;

// A kind-level tracker alert: an unexplained number of trackers of one kind have
// stayed close across scene changes (rotation-proof; survives MAC churn).
typedef struct {
    uint8_t kind;       // dc_tracker_t
    uint8_t present;    // distinct close devices of this kind in the latest scene
    uint8_t baseline;   // learned normal count (yours)
    uint8_t scenes;     // scene changes survived, by the count that raised it
    bool    away;       // raised (also) by trackers away from their owner, whatever the baseline
} dc_kind_alert_t;

// A threat reported by a swarm peer (shared over ESP-NOW). Used to corroborate:
// a local device matching a fresh peer report is confirmed immediately.
#define DC_PEER_MAX 8
typedef struct {
    uint8_t  id[6];
    uint16_t fp;
    uint8_t  tracker_kind;
    int8_t   rssi;
    uint32_t last_ms;     // when this report was last received
    uint8_t  matched;     // scratch: matched a local device in the last dc_score
} dc_peer_t;

// A device to plot on the radar: a currently-heard follower or trusted device.
typedef struct {
    uint8_t  id[6];
    uint8_t  radio;
    uint8_t  tracker_kind;
    int8_t   rssi;
    uint16_t minutes;
    uint8_t  scenes, sure;   // the four as in dc_threat_t
    bool     away;
    int8_t   trend;
    uint8_t  category;  // dc_category_t
} dc_radar_t;

typedef struct {
    dc_dev_t dev[DC_MAX_DEVICES];
    int      ndev;
    dc_allow_ent_t allow[DC_ALLOW_MAX];   // oldest first
    int      nallow;
    bool     safe_keep;       // this safe window also stores what it trusts
    bool     allow_learned;   // learning changed the stored list; the glue saves and clears it
    uint32_t scene_started_ms;
    uint32_t safe_until_ms;
    // tunables (set by dc_init)
    int8_t   rssi_close;      // dBm; >= is "close"
    uint32_t scene_ms;        // scene window length
    uint8_t  persist_scenes;  // scenes_survived threshold to flag a follower
    uint8_t  jaccard_pct;     // < this (intersection/union %) = scene change

    // Kind-level tracker tracking (rotation-proof; indexed by dc_tracker_t).
    // A commercial tracker (AirTag/SmartTag/Tile) rotates its MAC, so per-MAC
    // persistence never accrues. Instead we count distinct CLOSE devices per kind
    // each scene, learn a per-kind baseline (your own) during the safe window, and
    // flag a kind whose close count stays ABOVE baseline across scene changes.
    uint8_t  kind_baseline[DC_TRK_COUNT];
    uint8_t  kind_curr_close[DC_TRK_COUNT];
    uint8_t  kind_prev_close[DC_TRK_COUNT];
    uint8_t  kind_scenes_survived[DC_TRK_COUNT];
    uint8_t  kind_flag[DC_TRK_COUNT];

    // DULT separated-tracker path: a tracker advertising away from its owner is not
    // one of yours, so its persistence across scenes flags the kind independent of
    // the count baseline (below). Counts distinct CLOSE separated trackers per kind.
    uint8_t  kind_sep_prev[DC_TRK_COUNT];
    uint8_t  kind_sep_survived[DC_TRK_COUNT];

    // Swarm peer-reported threats (corroboration across nodes).
    dc_peer_t peer[DC_PEER_MAX];
    int       npeer;
    uint32_t  peer_ttl_ms;    // how long a peer report stays live (set by dc_init)

    uint8_t   report_left;    // dc_report: how many may go out now
    uint8_t   report_turn;    // counts them: every second one is for a device without a tracker kind
    uint32_t  report_ms;      // and when one was last given back
    uint32_t  unreported;     // followers since boot that ended before their turn and were not reported since

    // External macro-location movement hint (e.g. LTE serving-cell handover from S3).
    bool      macro_move_hint;
    uint8_t   place;          // place_t, for the scene that ends next
} dc_state_t;

void      dc_init(dc_state_t *s);
void      dc_ingest(dc_state_t *s, const dc_sighting_t *sg, uint32_t now_ms);
dc_dev_t *dc_find(dc_state_t *s, const uint8_t id[6]);
bool dc_due_scene(const dc_state_t *s, uint32_t now_ms);
void dc_scene_tick(dc_state_t *s, uint32_t now_ms);

void     dc_score(dc_state_t *s, uint32_t now_ms);
// A known tracker and a device of no known kind in turn, of each those that stayed through most scenes first:
// a tracker kind is easily faked, and must not cut off the rest.
int      dc_threats(const dc_state_t *s, dc_threat_t *out, int max);
uint32_t dc_threat_count(const dc_state_t *s);

// Followers not reported yet, in the same order. Each is handed out once; the rest waits for a later call when
// there are more than DC_REPORT_BURST at once or 60000 / DC_REPORT_MS a minute: each costs a few flash writes.
#define DC_REPORT_BURST 10
#define DC_REPORT_MS    6000u
int      dc_report(dc_state_t *s, uint32_t now_ms, dc_threat_t *out, int max);

// NOT_SAVED is never returned by dc_allow; the device glue uses it when the write fails.
typedef enum { DC_ALLOW_FULL = 0, DC_ALLOW_OK, DC_ALLOW_SESSION, DC_ALLOW_NOT_SAVED } dc_allow_result_t;

// The user's Trust / Untrust. A rotating address is trusted until restart only.
// A stable one is stored; a full list gives up its oldest learned entry.
dc_allow_result_t dc_allow(dc_state_t *s, const uint8_t id[6], bool on);

// Devices seen close during a safe window are trusted. `keep` also stores the
// non-rotating ones; on a full list they replace only learned entries whose
// device is not in the table.
void dc_begin_safe(dc_state_t *s, uint32_t now_ms, uint32_t dur_ms, bool keep);

// Replace the trust list with a stored one. `stride` is sizeof(dc_allow_ent_t),
// or 6 for the old MAC-only list (imported as learned). A damaged blob keeps its
// whole entries, up to DC_ALLOW_MAX.
void dc_allow_load(dc_state_t *s, const uint8_t *blob, size_t len, size_t stride);


// Devices for the radar blips, the most important first: flagged ones (as dc_threats), those only a peer
// reported, trusted ones. Returns count (<= max).
int dc_radar(const dc_state_t *s, dc_radar_t *out, int max);

// The full allowlist MACs (0..nallow, capped at max), including devices not in
// the live store. For the trusted-device management list. Returns count.
int dc_allowlist(const dc_state_t *s, uint8_t out[][6], int max);

// Currently-flagged kind-level tracker alerts (count <= max). For the web UI
// summary ("Find My: 2 present, 1 expected").
int dc_kind_alerts(const dc_state_t *s, dc_kind_alert_t *out, int max);

// Ingest a threat reported by a swarm peer. Upserts into the peer table (keyed by
// id) and prunes expired entries. A local device matching a live peer report
// (same id, or same tracker_kind+fp) is confirmed a threat by dc_score.
void dc_ingest_peer(dc_state_t *s, const uint8_t id[6], uint8_t kind,
                    uint16_t fp, int8_t rssi, uint32_t now_ms);

// Hint from an external macro-location anchor (LTE cell handover) that physical
// movement occurred; forces scene_change=true on the next dc_scene_tick().
void dc_hint_macro_move(dc_state_t *s);

// What the access points say about the scene that ends next. PLACE_SAME: devices came and went, but we did not
// move, so nothing followed us. PLACE_NEW counts as movement, like the hint above, which outweighs PLACE_SAME.
void dc_hint_place(dc_state_t *s, place_t place);

// Attach a Carrier Frequency Offset measurement (from the S3 SDR Sentinel) to a
// device. A new device and one that just went silent are linked as one device
// under a changed address when neither has another possible partner. The new one
// takes over the history and removed trust; trust itself only after a quick
// change between rotating addresses. True when this report made such a link.
// A report also counts as hearing the device, and so can prove a link wrong.
bool dc_ingest_cfo(dc_state_t *s, dc_radio_t radio, const uint8_t id[6],
                   int32_t cfo_hz, uint16_t sigma_hz, uint32_t now_ms);

// The S3 changed its crystal correction by delta_ppb: move every stored CFO to
// match what it will measure from now on.
void dc_shift_cfo(dc_state_t *s, int32_t delta_ppb);

#ifdef __cplusplus
}
#endif
