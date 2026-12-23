#include "detect_core.h"
#include "window_hold.h"
#include "sentinel_proto.h"
#include <stdio.h>
#include <assert.h>
#include <string.h>
#include <math.h>

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static dc_sighting_t mk(uint8_t last, int8_t rssi, dc_radio_t r) {
    dc_sighting_t s = {0};
    s.radio = r; s.rssi = rssi; s.channel = 6;
    uint8_t base[6] = {0x02, 0x11, 0x22, 0x33, 0x44, last};
    memcpy(s.id, base, 6);
    return s;
}

// A Find My (separated tracker) BLE sighting with the given MAC tail.
static dc_sighting_t mk_fm(uint8_t last, int8_t rssi) {
    dc_sighting_t s = {0};
    s.radio = DC_RADIO_BLE; s.rssi = rssi; s.channel = 37;
    uint8_t base[6] = {0x0A, 0xFF, 0x00, 0x00, 0x00, last};
    memcpy(s.id, base, 6);
    s.tracker_kind = DC_TRK_APPLE_FINDMY;
    s.fp = 0x1234;
    return s;
}

// Drive `dev` through `n` scene changes so scenes_survived == n. Each round
// swaps in two fresh close decoys and drops the previous pair, turning the
// close-set over >50% (a scene change) while `dev` stays present in both
// scenes. This is how a real follower accrues "survived" credit: it stays with
// you as your surroundings change.
static void survive(dc_state_t *s, const dc_sighting_t *dev, int n) {
    s->scene_ms = 1000;
    uint32_t t = 100;
    dc_ingest(s, dev, t);
    dc_sighting_t a = mk(0x80, -50, DC_RADIO_WIFI); dc_ingest(s, &a, t);
    dc_sighting_t b = mk(0x81, -50, DC_RADIO_WIFI); dc_ingest(s, &b, t);
    dc_scene_tick(s, t + 900);                       // baseline scene, no survival
    for (int i = 0; i < n; i++) {
        t += 1000;
        dc_ingest(s, dev, t);
        dc_sighting_t c = mk((uint8_t)(0x82 + 2 * i), -50, DC_RADIO_WIFI); dc_ingest(s, &c, t);
        dc_sighting_t d = mk((uint8_t)(0x83 + 2 * i), -50, DC_RADIO_WIFI); dc_ingest(s, &d, t);
        dc_scene_tick(s, t + 900);
    }
}

static void test_ingest_adds_and_updates(void) {
    dc_state_t s; dc_init(&s);
    dc_sighting_t a = mk(0x01, -50, DC_RADIO_WIFI);
    dc_ingest(&s, &a, 1000);
    CHECK(s.ndev == 1);
    dc_dev_t *d = dc_find(&s, a.id);
    CHECK(d != NULL);
    CHECK(d->sightings == 1);
    CHECK(d->first_seen_ms == 1000);
    CHECK(d->last_seen_ms == 1000);
    // second sighting of same id updates, does not add
    dc_ingest(&s, &a, 2000);
    CHECK(s.ndev == 1);
    CHECK(d->sightings == 2);
    CHECK(d->last_seen_ms == 2000);
    // a different id adds a new record
    dc_sighting_t b = mk(0x02, -60, DC_RADIO_BLE);
    dc_ingest(&s, &b, 2500);
    CHECK(s.ndev == 2);
}

static void test_scene_survival(void) {
    dc_state_t s; dc_init(&s);
    s.scene_ms = 1000; // shrink for the test
    // Scene 1 @ t=0..1000: devices 1,2,3 all close
    for (uint8_t i = 1; i <= 3; i++) { dc_sighting_t x = mk(i, -50, DC_RADIO_WIFI); dc_ingest(&s, &x, 100); }
    CHECK(dc_due_scene(&s, 1000) == true);
    dc_scene_tick(&s, 1000); // first tick: establishes baseline, no survival yet
    // Scene 2: only device 1 stays; 4,5 are new (big turnover -> scene change)
    dc_sighting_t d1 = mk(1, -50, DC_RADIO_WIFI); dc_ingest(&s, &d1, 1100);
    dc_sighting_t d4 = mk(4, -50, DC_RADIO_WIFI); dc_ingest(&s, &d4, 1100);
    dc_sighting_t d5 = mk(5, -50, DC_RADIO_WIFI); dc_ingest(&s, &d5, 1100);
    dc_scene_tick(&s, 2000);
    CHECK(dc_find(&s, d1.id)->scenes_survived == 1); // survived the move
    CHECK(dc_find(&s, d4.id)->scenes_survived == 0); // newcomer
}

static void test_scoring(void) {
    // A close device that merely sits in range for a long time but never moves
    // with you (scenes_survived == 0) is NOT a follower -> not a threat. This is
    // the stationary-at-home false positive we explicitly reject.
    {
        dc_state_t s; dc_init(&s);
        dc_sighting_t still = mk(0x09, -55, DC_RADIO_WIFI);
        dc_ingest(&s, &still, 0);
        dc_ingest(&s, &still, 3600000);   // present an hour, but 0 scenes survived
        dc_score(&s, 3600000);
        CHECK(!(dc_find(&s, still.id)->flags & DC_F_THREAT));
        CHECK(dc_threat_count(&s) == 0);
    }
    // A close device that stays with you across scene changes -> threat.
    {
        dc_state_t s; dc_init(&s);
        dc_sighting_t f = mk(0x09, -55, DC_RADIO_WIFI);
        survive(&s, &f, 3);
        dc_score(&s, 100000);
        CHECK(dc_find(&s, f.id)->flags & DC_F_THREAT);
        CHECK(dc_threat_count(&s) == 1);
        // Allowlisted identical device -> not a threat
        dc_allow(&s, f.id, true);
        dc_score(&s, 100000);
        CHECK(!(dc_find(&s, f.id)->flags & DC_F_THREAT));
    }
    // A tracker tag that moved with you (survived scenes) but now reads far ->
    // still a threat via the kind path (proximity not required once it has
    // tracked you across scenes).
    {
        dc_state_t s; dc_init(&s);
        dc_sighting_t t = mk(0x0a, -68, DC_RADIO_BLE); t.tracker_kind = DC_TRK_APPLE_FINDMY;
        survive(&s, &t, 3);
        for (int k = 0; k < 6; k++) {     // pull EWMA below "close" without ticking
            dc_sighting_t far = mk(0x0a, -95, DC_RADIO_BLE); far.tracker_kind = DC_TRK_APPLE_FINDMY;
            dc_ingest(&s, &far, 5000 + k);
        }
        dc_dev_t *td = dc_find(&s, t.id);
        CHECK(td->rssi_ewma < s.rssi_close);   // genuinely "far" now
        CHECK(td->scenes_survived >= 3);
        dc_score(&s, 6000);
        CHECK(td->flags & DC_F_THREAT);
    }
    // A far tracker tag that NEVER moved with you (the neighbour's tag through a
    // wall, the exact -97 dBm false positive) -> NOT a threat.
    {
        dc_state_t s; dc_init(&s);
        dc_sighting_t amb = mk(0x0b, -95, DC_RADIO_BLE); amb.tracker_kind = DC_TRK_SAMSUNG;
        dc_ingest(&s, &amb, 0);
        dc_ingest(&s, &amb, 3600000);
        dc_score(&s, 3600000);
        CHECK(!(dc_find(&s, amb.id)->flags & DC_F_THREAT));
        CHECK(dc_threat_count(&s) == 0);
    }
}

static void test_safe_window_autolearn(void) {
    dc_state_t s; dc_init(&s);
    dc_begin_safe(&s, 0, 5000, false);          // safe for 5s
    dc_sighting_t mine = mk(0x20, -40, DC_RADIO_BLE);
    dc_ingest(&s, &mine, 1000);          // close + within window -> auto-trust
    CHECK(dc_find(&s, mine.id)->flags & DC_F_ALLOW);
    // after the window, a new close device is NOT auto-trusted
    dc_sighting_t other = mk(0x21, -40, DC_RADIO_BLE);
    dc_ingest(&s, &other, 6000);
    CHECK(!(dc_find(&s, other.id)->flags & DC_F_ALLOW));
}

static void test_radar_and_allowlist(void) {
    dc_state_t s; dc_init(&s);
    dc_sighting_t f = mk(0x30, -55, DC_RADIO_WIFI);          // follower: close + moved with you
    survive(&s, &f, 3);
    dc_sighting_t t = mk(0x31, -45, DC_RADIO_BLE);           // trusted + present
    dc_ingest(&s, &t, 5000);
    dc_allow(&s, t.id, true);
    uint8_t absent[6] = {0x02, 0x11, 0x22, 0x33, 0x44, 0x99}; // trusted but never seen
    dc_allow(&s, absent, true);
    dc_score(&s, 5000);

    dc_radar_t r[8];
    int n = dc_radar(&s, r, 8);
    CHECK(n == 2);                                           // follower + trusted-present
    int th = 0, tr = 0;
    for (int i = 0; i < n; i++) {
        if (r[i].category == DC_CAT_THREAT)  th++;
        if (r[i].category == DC_CAT_TRUSTED) tr++;
    }
    CHECK(th == 1);
    CHECK(tr == 1);

    uint8_t al[8][6];
    int na = dc_allowlist(&s, al, 8);
    CHECK(na == 2);                                          // both trusted MACs (present + absent)
}

// One scene: ingest the provided Find My MACs (all close) plus two fresh churn
// decoys to force a scene change, then tick. `fm_tail`/`nfm` give the tracker MACs.
static void kind_scene(dc_state_t *s, uint32_t *t, const uint8_t *fm_tail, int nfm, int round) {
    *t += 1000;
    for (int j = 0; j < nfm; j++) { dc_sighting_t f = mk_fm(fm_tail[j], -50); dc_ingest(s, &f, *t); }
    dc_sighting_t c = mk((uint8_t)(0x82 + 2 * round), -50, DC_RADIO_WIFI); dc_ingest(s, &c, *t);
    dc_sighting_t d = mk((uint8_t)(0x83 + 2 * round), -50, DC_RADIO_WIFI); dc_ingest(s, &d, *t);
    dc_scene_tick(s, *t + 900);
}

// Baseline-aware kind detection: your own tracker is learned and NOT flagged; a
// second, unexplained tracker of the same kind IS flagged.
static void test_kind_baseline_owner_aware(void) {
    dc_state_t s; dc_init(&s);
    s.scene_ms = 1000; s.persist_scenes = 3;
    dc_begin_safe(&s, 0, 4000, false);                 // learn window covers the baseline scenes

    uint32_t t = 100;
    dc_sighting_t fm = mk_fm(0x01, -50); dc_ingest(&s, &fm, t);     // your AirTag
    dc_sighting_t a = mk(0x80, -50, DC_RADIO_WIFI); dc_ingest(&s, &a, t);
    dc_sighting_t b = mk(0x81, -50, DC_RADIO_WIFI); dc_ingest(&s, &b, t);
    dc_scene_tick(&s, t + 900);                 // baseline tick inside safe window
    CHECK(s.kind_baseline[DC_TRK_APPLE_FINDMY] == 1);

    // Only your tracker stays close across moves -> count == baseline -> NOT flagged.
    uint8_t one[1] = {0x01};
    for (int i = 0; i < 4; i++) kind_scene(&s, &t, one, 1, i);
    dc_score(&s, t);
    CHECK(!s.kind_flag[DC_TRK_APPLE_FINDMY]);

    // A second, unexplained tracker appears and stays close (past the safe window,
    // so the baseline does not grow) -> count 2 > baseline 1, persists -> flagged.
    uint8_t two[2] = {0x01, 0x02};
    for (int i = 0; i < 4; i++) kind_scene(&s, &t, two, 2, i + 8);
    dc_score(&s, t);
    CHECK(s.kind_flag[DC_TRK_APPLE_FINDMY]);

    dc_kind_alert_t ka[DC_TRK_COUNT];
    int nk = dc_kind_alerts(&s, ka, DC_TRK_COUNT);
    CHECK(nk == 1);
    CHECK(ka[0].kind == DC_TRK_APPLE_FINDMY);
    CHECK(ka[0].baseline == 1);
    CHECK(ka[0].present == 2);
}

// The whole point: a tracker that rotates its MAC every scene is still caught at
// the kind level, even though NO single MAC ever accrues per-MAC persistence.
static void test_kind_survives_mac_rotation(void) {
    dc_state_t s; dc_init(&s);
    s.scene_ms = 1000; s.persist_scenes = 3;    // no safe window -> baseline stays 0

    uint32_t t = 100;
    dc_sighting_t fm0 = mk_fm(0x10, -50); dc_ingest(&s, &fm0, t);
    dc_sighting_t a = mk(0x80, -50, DC_RADIO_WIFI); dc_ingest(&s, &a, t);
    dc_sighting_t b = mk(0x81, -50, DC_RADIO_WIFI); dc_ingest(&s, &b, t);
    dc_scene_tick(&s, t + 900);

    for (int i = 0; i < 4; i++) {
        uint8_t rot[1] = { (uint8_t)(0x20 + i) };   // a different MAC every scene
        kind_scene(&s, &t, rot, 1, i);
    }
    dc_score(&s, t);
    CHECK(s.kind_flag[DC_TRK_APPLE_FINDMY]);         // kind caught despite rotation

    // ...and prove per-MAC persistence would have missed it: no rotated MAC ever
    // survived enough scenes on its own.
    uint8_t last_id[6] = {0x0A, 0xFF, 0x00, 0x00, 0x00, 0x23};
    dc_dev_t *last = dc_find(&s, last_id);
    CHECK(last == NULL || last->scenes_survived < s.persist_scenes);
}

// Your OWN single tracker: learned during the safe window, then its MAC rotates
// (as commercial trackers do ~every 15 min). The rotated MAC is close and accrues
// per-MAC persistence, but the FindMy *count* never exceeds your learned baseline
// of 1 -> it must NOT be flagged. This is the guaranteed daily false positive we
// reject: without owner-aware gating, your own AirTag trips the follower alert
// every rotation once its learned MAC drops off the allowlist.
static void test_own_tracker_not_flagged_after_rotation(void) {
    dc_state_t s; dc_init(&s);
    s.scene_ms = 1000; s.persist_scenes = 3;
    dc_begin_safe(&s, 0, 2000, false);                 // safe window covers only the baseline scene

    uint32_t t = 100;
    dc_sighting_t a0 = mk_fm(0x01, -50); dc_ingest(&s, &a0, t);   // your AirTag, MAC-A
    dc_sighting_t x = mk(0x80, -50, DC_RADIO_WIFI); dc_ingest(&s, &x, t);
    dc_sighting_t y = mk(0x81, -50, DC_RADIO_WIFI); dc_ingest(&s, &y, t);
    dc_scene_tick(&s, t + 900);                 // baseline scene (t=1000 < 2000): learns baseline=1
    CHECK(s.kind_baseline[DC_TRK_APPLE_FINDMY] == 1);

    // After the window your AirTag rotates to MAC-B and stays close across moves.
    // Its per-MAC persistence accrues, but the kind count stays at the baseline.
    // Jump past the safe window so MAC-B is NOT auto-trusted on first sighting.
    t = 2100;
    uint8_t rot[1] = {0x02};
    for (int i = 0; i < 4; i++) kind_scene(&s, &t, rot, 1, i);

    uint8_t bmac[6] = {0x0A, 0xFF, 0x00, 0x00, 0x00, 0x02};
    dc_dev_t *b = dc_find(&s, bmac);
    CHECK(b != NULL);
    CHECK(b->scenes_survived >= s.persist_scenes);   // per-MAC persistence DID accrue
    CHECK(!(b->flags & DC_F_ALLOW));                 // never auto-allowed (post-window)

    dc_score(&s, t);
    CHECK(!s.kind_flag[DC_TRK_APPLE_FINDMY]);         // count within baseline -> kind not flagged
    CHECK(!(b->flags & DC_F_THREAT));                 // and your own rotated tag is NOT a threat
}

// The safe/learning window must survive the uint32 millisecond counter wrapping
// (~49.7 days uptime — realistic for an always-plugged device). Here the window's
// end wraps past zero while "now" has not yet wrapped; an absolute `now < until`
// comparison would read the window as already over and skip auto-trust.
static void test_safe_window_wraparound(void) {
    dc_state_t s; dc_init(&s);
    uint32_t base = 0xFFFFF000u;          // near the u32 wrap point
    dc_begin_safe(&s, base, 8000, false);        // window ends at base+8000, which wraps past 0
    dc_sighting_t mine = mk(0x20, -40, DC_RADIO_BLE);
    dc_ingest(&s, &mine, base + 2000);    // 2s into the window -> should auto-trust
    CHECK(dc_find(&s, mine.id)->flags & DC_F_ALLOW);
}

// A swarm peer's threat report corroborates a locally-seen device immediately,
// shows unmatched peers on the radar, and expires after the TTL.
static void test_peer_corroboration(void) {
    dc_state_t s; dc_init(&s);
    dc_sighting_t f = mk(0x55, -55, DC_RADIO_WIFI);
    dc_ingest(&s, &f, 1000);
    dc_score(&s, 1000);
    CHECK(!(dc_find(&s, f.id)->flags & DC_F_THREAT));    // not yet persistent on its own

    dc_ingest_peer(&s, f.id, DC_TRK_NONE, 0, -55, 1000); // a peer flags this exact id
    dc_score(&s, 1000);
    CHECK(dc_find(&s, f.id)->flags & DC_F_THREAT);        // corroborated -> confirmed

    uint8_t other[6] = {0xAB, 0, 0, 0, 0, 0x01};         // a peer threat we don't see locally
    dc_ingest_peer(&s, other, DC_TRK_APPLE_FINDMY, 0x1234, -60, 1000);
    dc_score(&s, 1000);
    dc_radar_t r[8];
    int nr = dc_radar(&s, r, 8), peercat = 0;
    for (int i = 0; i < nr; i++) if (r[i].category == DC_CAT_PEER) peercat++;
    CHECK(peercat == 1);                                  // unmatched peer shown as its own category

    dc_score(&s, 1000 + s.peer_ttl_ms + 1);              // peer reports expire
    CHECK(!(dc_find(&s, f.id)->flags & DC_F_THREAT));    // no longer corroborated
    CHECK(s.npeer == 0);
}

// Learn baseline=1 for Apple during a safe window (your own, non-separated AirTag
// close), then drive a single Apple tracker (count == baseline) through
// persist_scenes scene changes past the safe window, separated or not.
static void run_separated_scenario(dc_state_t *s, uint8_t follow_sep) {
    dc_init(s);
    s->scene_ms = 1000;
    dc_begin_safe(s, 0, 5000, false);                       // safe window: learn baseline
    uint32_t t = 100;
    dc_sighting_t mine = mk_fm(0x01, -50); mine.separated = 0;   // your own AirTag
    dc_ingest(s, &mine, t);
    dc_sighting_t a = mk(0x80, -50, DC_RADIO_WIFI); dc_ingest(s, &a, t);
    dc_sighting_t b = mk(0x81, -50, DC_RADIO_WIFI); dc_ingest(s, &b, t);
    dc_scene_tick(s, t + 900);                       // learns kind_baseline[APPLE]=1
    t = 6000;                                         // past the safe window
    dc_sighting_t follow = mk_fm(0x02, -50); follow.separated = follow_sep;
    // One appearance scene (establishes presence) + persist_scenes surviving moves.
    for (int i = 0; i < 4; i++) {                    // persist_scenes = 3
        dc_ingest(s, &follow, t);
        dc_sighting_t c = mk((uint8_t)(0x90 + 2 * i), -50, DC_RADIO_WIFI); dc_ingest(s, &c, t);
        dc_sighting_t d = mk((uint8_t)(0x91 + 2 * i), -50, DC_RADIO_WIFI); dc_ingest(s, &d, t);
        dc_scene_tick(s, t + 900);
        t += 1000;
    }
    dc_score(s, t);
}

static void test_separated_tracker_flags_despite_baseline(void) {
    dc_state_t s;
    run_separated_scenario(&s, 1);                   // follower IS separated
    CHECK(s.kind_baseline[DC_TRK_APPLE_FINDMY] == 1);   // count path can't flag (1 !> 1)
    CHECK(s.kind_flag[DC_TRK_APPLE_FINDMY]);            // separated path flags it
    CHECK(dc_threat_count(&s) > 0);
    // The alert carries the count that raised it, not the one that stayed at zero.
    dc_kind_alert_t ka[DC_TRK_COUNT];
    CHECK(dc_kind_alerts(&s, ka, DC_TRK_COUNT) == 1);
    CHECK(ka[0].away && ka[0].scenes == 3);
}

static void test_nonseparated_at_baseline_not_flagged(void) {
    dc_state_t s;
    run_separated_scenario(&s, 0);                   // same, but NOT separated
    CHECK(!s.kind_flag[DC_TRK_APPLE_FINDMY]);           // existing behavior preserved
}

static void test_macro_move_hint_forces_scene_change(void) {
    dc_state_t s; dc_init(&s);
    dc_sighting_t a = mk(0x01, -50, DC_RADIO_WIFI);
    dc_sighting_t b = mk(0x02, -55, DC_RADIO_WIFI);
    // Scene 0: establish prev_scene
    dc_ingest(&s, &a, 100);
    dc_ingest(&s, &b, 100);
    dc_scene_tick(&s, 200);
    // Scene 1: identical devices (Jaccard=100%), would NOT normally advance scenes_survived
    dc_ingest(&s, &a, 1000);
    dc_ingest(&s, &b, 1000);
    dc_hint_macro_move(&s);
    dc_scene_tick(&s, 1100);
    CHECK(dc_find(&s, a.id)->scenes_survived == 1);
}

// Guests come and go around a neighbour who stays: `place` says whether we moved meanwhile.
static int followers_in(place_t place) {
    dc_state_t s; dc_init(&s);
    for (int i = 0; i < 8; i++) {
        uint32_t t = 1000u * (uint32_t)(i + 1);
        dc_sighting_t stays = mk(1, -50, DC_RADIO_WIFI), tag = mk_fm(1, -50), c = mk((uint8_t)(10 + 3 * i), -50, DC_RADIO_WIFI);
        dc_ingest(&s, &stays, t);
        dc_ingest(&s, &tag, t);
        for (int k = 0; k < 3; k++, c.id[5]++) dc_ingest(&s, &c, t);
        dc_hint_place(&s, place);
        dc_scene_tick(&s, t + 900);
        dc_score(&s, t + 900);
    }
    return (int)dc_threat_count(&s);
}

static void test_place(void) {
    CHECK(followers_in(PLACE_UNKNOWN) == 2);
    CHECK(followers_in(PLACE_NEW) == 2);
    CHECK(followers_in(PLACE_SAME) == 0);
    // The verdict holds for one scene, and a cell-tower move outweighs it.
    dc_state_t s; dc_init(&s);
    dc_sighting_t a = mk(1, -50, DC_RADIO_WIFI);
    for (int i = 1; i <= 3; i++) {
        dc_ingest(&s, &a, 1000u * (uint32_t)i);
        if (i == 2) { dc_hint_macro_move(&s); dc_hint_place(&s, PLACE_SAME); }
        dc_scene_tick(&s, 1000u * (uint32_t)i + 900);
    }
    CHECK(dc_find(&s, a.id)->scenes_survived == 1 && s.place == PLACE_UNKNOWN);
}

// What an alert says about why.
static void test_reasons(void) {
    dc_state_t s; dc_init(&s);
    dc_sighting_t f = mk(0x09, -68, DC_RADIO_WIFI);
    survive(&s, &f, 3);
    dc_score(&s, 5000);
    dc_threat_t t;
    CHECK(dc_threats(&s, &t, 1) == 1 && t.scenes == 3 && t.sure == DC_LIKELY && !t.away && t.trend == 0);
    dc_init(&s);
    survive(&s, &f, 6);
    dc_score(&s, 9000);
    CHECK(dc_threats(&s, &t, 1) == 1 && t.sure == DC_VERY_LIKELY);
    // Closer and farther, still told right after the scene has ended.
    for (int k = 0; k < 8; k++) { f.rssi = -40; dc_ingest(&s, &f, 9100); }
    dc_scene_tick(&s, 9900);
    CHECK(dc_threats(&s, &t, 1) == 1 && t.trend == 1);
    for (int k = 0; k < 8; k++) { f.rssi = -66; dc_ingest(&s, &f, 10100); }
    dc_scene_tick(&s, 10900);
    CHECK(dc_threats(&s, &t, 1) == 1 && t.trend == -1);
    dc_scene_tick(&s, 11900);
    CHECK(dc_threats(&s, &t, 1) == 1 && t.trend == 0);

    // A tag that has just changed its address has no scenes of its own: its kind's count is told.
    run_separated_scenario(&s, 1);
    dc_sighting_t again = mk_fm(0x55, -50);
    again.separated = 1;
    dc_ingest(&s, &again, 20000);
    dc_score(&s, 20000);
    dc_radar_t r[8];
    int n = dc_radar(&s, r, 8), i = 0;
    while (i < n && memcmp(r[i].id, again.id, 6)) i++;
    CHECK(i < n && r[i].scenes >= 3 && r[i].away && r[i].sure == DC_VERY_LIKELY);

    // Only another Aether says so.
    dc_init(&s);
    dc_ingest(&s, &f, 1000);
    dc_ingest_peer(&s, f.id, DC_TRK_NONE, 0, -50, 1000);
    dc_score(&s, 1000);
    CHECK(dc_threats(&s, &t, 1) == 1 && t.from_peer && t.sure == DC_MAYBE);
}

static void test_cfo_relinks_rotated_mac(void) {
    dc_state_t s; dc_init(&s);
    dc_sighting_t old_dev = mk(0x10, -55, DC_RADIO_WIFI);
    dc_ingest(&s, &old_dev, 1000);
    dc_find(&s, old_dev.id)->scenes_survived = 2;
    dc_ingest_cfo(&s, DC_RADIO_WIFI, old_dev.id, -1420, 40, 1000);

    // 15 seconds later, brand-new MAC appears with matching crystal CFO (-1300 Hz, diff=120 <= 400)
    dc_sighting_t new_dev = mk(0x11, -54, DC_RADIO_WIFI);
    dc_ingest(&s, &new_dev, 16000);
    dc_ingest_cfo(&s, DC_RADIO_WIFI, new_dev.id, -1300, 40, 16000);
    CHECK(dc_find(&s, new_dev.id)->scenes_survived == 2);
    CHECK(dc_find(&s, old_dev.id)->superseded);
}

// Both radios' ids are in frame order, as the S3 sends them: a CFO report must find that device.
static void test_cfo_frame_finds_ble_device(void) {
    dc_state_t s; dc_init(&s);
    dc_sighting_t sg = mk(0, -55, DC_RADIO_BLE);
    static const uint8_t nimble[6] = { 0x66, 0x55, 0x44, 0x33, 0x22, 0xc1 };   // as the Bluetooth stack has it
    sentinel_mac_swap(nimble, sg.id);
    dc_ingest(&s, &sg, 1000);

    sentinel_msg_t m;
    CHECK(sentinel_parse_line("CFO,0,c1:22:33:44:55:66,-9000,-60,37,80", &m));
    dc_ingest_cfo(&s, (dc_radio_t)m.d.cfo.radio, m.d.cfo.mac, m.d.cfo.cfo_hz, m.d.cfo.sigma_hz, 1100);
    CHECK(dc_find(&s, sg.id)->has_cfo);
    CHECK(dc_find(&s, sg.id)->cfo_hz == -9000);
}

// Stable (non-rotating) ids, numbered.
static dc_sighting_t mk_st(uint8_t last) {
    dc_sighting_t s = mk(last, -40, DC_RADIO_BLE);
    s.id[0] = 0x5a;
    return s;
}

static bool stored(const dc_state_t *s, const uint8_t id[6], uint8_t user) {
    for (int i = 0; i < s->nallow; i++)
        if (memcmp(s->allow[i].id, id, 6) == 0) return s->allow[i].user == user;
    return false;
}

static bool trusted(dc_state_t *s, const uint8_t id[6]) {
    dc_dev_t *d = dc_find(s, id);
    return d && (d->flags & DC_F_ALLOW);
}

// 40 stable devices seen close inside a safe window.
static void learn40(dc_state_t *s, bool keep) {
    dc_init(s);
    dc_begin_safe(s, 0, 5000, keep);
    for (uint8_t i = 0; i < 40; i++) {
        dc_sighting_t x = mk_st(i); dc_ingest(s, &x, 1000);
        CHECK(trusted(s, x.id));
    }
}

static void test_learning_window_storage(void) {
    dc_state_t s;
    learn40(&s, false);                          // boot window: session only
    CHECK(s.nallow == 0);
    learn40(&s, true);                           // "I'm safe": stored, never evicts
    CHECK(s.nallow == DC_ALLOW_MAX);
    for (uint8_t i = 0; i < DC_ALLOW_MAX; i++) CHECK(stored(&s, mk_st(i).id, 0));

    // trusted by the boot window, then "I'm safe": it gets stored after all
    dc_init(&s);
    dc_sighting_t a = mk_st(1);
    dc_begin_safe(&s, 0, 5000, false);
    dc_ingest(&s, &a, 1000);
    dc_begin_safe(&s, 2000, 5000, true);
    dc_ingest(&s, &a, 3000);
    CHECK(stored(&s, a.id, 0));
}

static void test_user_trust_on_full_list(void) {
    dc_state_t s; learn40(&s, true);
    dc_sighting_t mine = mk_st(100);
    CHECK(dc_allow(&s, mine.id, true) == DC_ALLOW_OK);
    CHECK(s.nallow == DC_ALLOW_MAX);
    CHECK(stored(&s, mine.id, 1));
    CHECK(!stored(&s, mk_st(0).id, 0));          // the oldest learned entry is the one gone
    for (uint8_t i = 1; i < DC_ALLOW_MAX; i++) CHECK(stored(&s, mk_st(i).id, 0));

    // an existing learned entry becomes a user entry
    CHECK(dc_allow(&s, mk_st(5).id, true) == DC_ALLOW_OK);
    CHECK(s.nallow == DC_ALLOW_MAX);
    CHECK(stored(&s, mk_st(5).id, 1));

    // 32 user entries: a 33rd is refused and nothing changes
    dc_init(&s);
    for (uint8_t i = 0; i < DC_ALLOW_MAX; i++) CHECK(dc_allow(&s, mk_st(i).id, true) == DC_ALLOW_OK);
    dc_sighting_t extra = mk_st(200); dc_ingest(&s, &extra, 1000);
    static dc_state_t before;
    before = s;
    CHECK(dc_allow(&s, extra.id, true) == DC_ALLOW_FULL);
    CHECK(memcmp(&before, &s, sizeof(s)) == 0);
    CHECK(dc_allow(&s, mk_st(3).id, false) == DC_ALLOW_OK);   // removing always works
    CHECK(dc_allow(&s, extra.id, true) == DC_ALLOW_OK);
}

static void test_rotating_trust_is_session_only(void) {
    dc_state_t s; dc_init(&s);
    dc_sighting_t r = mk_st(1); r.rotating = 1;
    dc_begin_safe(&s, 0, 5000, true);
    dc_ingest(&s, &r, 1000);
    CHECK(trusted(&s, r.id));
    CHECK(s.nallow == 0);

    dc_sighting_t r2 = mk_st(2); r2.rotating = 1;
    dc_ingest(&s, &r2, 6000);                    // after the window
    CHECK(!trusted(&s, r2.id));
    CHECK(dc_allow(&s, r2.id, true) == DC_ALLOW_SESSION);
    CHECK(trusted(&s, r2.id));
    CHECK(s.nallow == 0);

    // the user's session trust is not lost when the device table churns
    for (int i = 0; i < 2 * DC_MAX_DEVICES; i++) {
        dc_sighting_t c = mk((uint8_t)i, -50, DC_RADIO_WIFI); c.id[1] = (uint8_t)(i >> 8);
        dc_ingest(&s, &c, 7000u + (uint32_t)i);
    }
    CHECK(trusted(&s, r2.id));
    CHECK(s.ndev == DC_MAX_DEVICES);

    CHECK(dc_allow(&s, r2.id, false) == DC_ALLOW_OK);       // no list entry, still works
    CHECK(!trusted(&s, r2.id));
}

static void test_untrust_clears_flag_and_entry(void) {
    dc_state_t s; dc_init(&s);
    dc_sighting_t a = mk_st(1); dc_ingest(&s, &a, 1000);
    CHECK(dc_allow(&s, a.id, true) == DC_ALLOW_OK);
    CHECK(trusted(&s, a.id) && s.nallow == 1);
    CHECK(dc_allow(&s, a.id, false) == DC_ALLOW_OK);
    CHECK(!trusted(&s, a.id) && s.nallow == 0);
}

static void test_allow_load(void) {
    dc_state_t s; dc_init(&s);
    static uint8_t blob[40 * 7];
    for (int i = 0; i < 40; i++) {
        uint8_t *e = &blob[i * 7];
        memset(e, 0, 7); e[5] = (uint8_t)i; e[6] = (uint8_t)(i & 1);
    }
    dc_allow_load(&s, blob, 2 * 7 + 3, 7);       // torn tail: whole entries survive
    CHECK(s.nallow == 2);
    CHECK(s.allow[0].user == 0 && s.allow[1].user == 1 && s.allow[1].id[5] == 1);
    dc_allow_load(&s, blob, sizeof(blob), 7);    // oversize: first DC_ALLOW_MAX
    CHECK(s.nallow == DC_ALLOW_MAX);
    CHECK(s.allow[DC_ALLOW_MAX - 1].id[5] == DC_ALLOW_MAX - 1);

    static const uint8_t old[13] = { 1,2,3,4,5,6, 7,8,9,10,11,12, 13 };   // old 6-byte list
    dc_allow_load(&s, old, sizeof(old), 6);
    CHECK(s.nallow == 2);
    CHECK(s.allow[0].user == 0 && s.allow[1].user == 0);
    CHECK(memcmp(s.allow[1].id, old + 6, 6) == 0);
    dc_allow_load(&s, old, 0, 6);
    CHECK(s.nallow == 0);
}

// A window that ended must stay closed however long the device then runs.
static void expired_window_run(uint32_t base) {
    dc_state_t s; dc_init(&s);
    dc_begin_safe(&s, base, 5000, true);
    dc_sighting_t a = mk_st(1);
    uint32_t t = base;
    for (uint32_t i = 0; i < 50u * 24u * 3600u / 45u; i++) {   // 50 days of ticks
        t += 45000u;
        dc_scene_tick(&s, t);
        dc_ingest(&s, &a, t + 1000u);
    }
    CHECK(!trusted(&s, a.id));
    CHECK(s.nallow == 0);
}

static void test_expired_window_stays_closed(void) {
    expired_window_run(0);                       // 50 days also wraps the counter
    expired_window_run(0xFFFFF000u);             // window itself straddles the wrap
}

static void test_untrust_survives_open_window(void) {
    dc_state_t s; dc_init(&s);
    dc_sighting_t a = mk_st(1);
    dc_begin_safe(&s, 0, 60000, true);
    dc_ingest(&s, &a, 1000);
    CHECK(trusted(&s, a.id));
    CHECK(dc_allow(&s, a.id, false) == DC_ALLOW_OK);
    for (uint32_t i = 0; i < 10; i++) dc_ingest(&s, &a, 2000 + i);
    CHECK(!trusted(&s, a.id));
    CHECK(s.nallow == 0);
    CHECK(dc_allow(&s, a.id, true) == DC_ALLOW_OK);
    CHECK(trusted(&s, a.id) && stored(&s, a.id, 1));

    // a new window is a new decision
    dc_allow(&s, a.id, false);
    dc_begin_safe(&s, 3000, 60000, true);
    dc_ingest(&s, &a, 4000);
    CHECK(trusted(&s, a.id) && stored(&s, a.id, 0));
}

// 32 imported learned entries, none of them around.
static void load_old_junk(dc_state_t *s) {
    static uint8_t old[DC_ALLOW_MAX * 6];
    for (int i = 0; i < DC_ALLOW_MAX; i++) memcpy(&old[i * 6], mk_st((uint8_t)(100 + i)).id, 6);
    dc_init(s);
    dc_allow_load(s, old, sizeof(old), 6);
}

static void test_learning_replaces_absent_learned_entries(void) {
    dc_state_t s; load_old_junk(&s);
    CHECK(!s.allow_learned);                     // loading is not a change to save
    dc_begin_safe(&s, 0, 5000, true);
    for (uint8_t i = 1; i <= 3; i++) {
        dc_sighting_t x = mk_st(i); dc_ingest(&s, &x, 1000);
        CHECK(stored(&s, x.id, 0));
    }
    CHECK(s.nallow == DC_ALLOW_MAX);
    CHECK(s.allow_learned);                      // same count, still has to be saved
    for (uint8_t i = 0; i < 3; i++) CHECK(!stored(&s, mk_st((uint8_t)(100 + i)).id, 0));
    CHECK(stored(&s, mk_st(103).id, 0));

    // a learned entry whose device is in the table stays
    load_old_junk(&s);
    dc_sighting_t here = mk_st(100); dc_ingest(&s, &here, 100);
    dc_begin_safe(&s, 200, 5000, true);
    dc_sighting_t x = mk_st(1); dc_ingest(&s, &x, 1000);
    CHECK(stored(&s, here.id, 0));
    CHECK(!stored(&s, mk_st(101).id, 0));
    CHECK(stored(&s, x.id, 0));

    // user entries never give way to learning
    dc_init(&s);
    for (uint8_t i = 0; i < DC_ALLOW_MAX; i++) dc_allow(&s, mk_st((uint8_t)(100 + i)).id, true);
    static dc_allow_ent_t before[DC_ALLOW_MAX];
    memcpy(before, s.allow, sizeof(before));
    dc_begin_safe(&s, 0, 5000, true);
    for (uint8_t i = 1; i <= 3; i++) { dc_sighting_t y = mk_st(i); dc_ingest(&s, &y, 1000); }
    CHECK(s.nallow == DC_ALLOW_MAX);
    CHECK(memcmp(before, s.allow, sizeof(before)) == 0);
    CHECK(!s.allow_learned);
}

// ---- following a device through an address change ----

// A rotating BLE address: heard at time t, then its CFO report. True when that report linked it.
static bool heard_rssi(dc_state_t *s, uint8_t n, int8_t rssi, int32_t cfo, uint32_t t) {
    dc_sighting_t x = mk(n, rssi, DC_RADIO_BLE); x.rotating = 1;
    dc_ingest(s, &x, t);
    return dc_ingest_cfo(s, DC_RADIO_BLE, x.id, cfo, 40, t);
}
static bool heard(dc_state_t *s, uint8_t n, int32_t cfo, uint32_t t) { return heard_rssi(s, n, -55, cfo, t); }
static dc_dev_t *dev(dc_state_t *s, uint8_t n) {
    dc_sighting_t x = mk(n, 0, DC_RADIO_BLE);
    return dc_find(s, x.id);
}

// Address 1 gone after t0, address 2 heard `gap` ms later, `diff` Hz away.
static bool relink(int32_t diff, uint32_t t0, int32_t gap) {
    static dc_state_t s; dc_init(&s);
    heard(&s, 1, -1000, t0);
    dc_sighting_t x = mk(2, -55, DC_RADIO_BLE);
    dc_ingest(&s, &x, t0 + (uint32_t)gap);
    // the report comes once the old address has been silent long enough
    return dc_ingest_cfo(&s, DC_RADIO_BLE, x.id, -1000 + diff, 40, t0 + (uint32_t)(gap < 10000 ? 10000 : gap));
}

static const uint8_t *b_id(uint8_t n) {
    static uint8_t id[6];
    dc_sighting_t x = mk(n, 0, DC_RADIO_BLE);
    memcpy(id, x.id, 6);
    return id;
}
static bool on_radar(dc_state_t *s, const uint8_t id[6]) {
    dc_radar_t r[DC_MAX_DEVICES];
    int n = dc_radar(s, r, DC_MAX_DEVICES);
    for (int i = 0; i < n; i++)
        if (memcmp(r[i].id, id, 6) == 0) return true;
    return false;
}

static void test_link_gate(void) {
    CHECK(relink(150, 1000, 2000));
    CHECK(relink(-150, 1000, 2000));
    CHECK(!relink(500, 1000, 2000));
    CHECK(relink(150, 1000, 120000));
    CHECK(!relink(150, 1000, 121000));
    CHECK(relink(150, 1000, -4000));          // a little overlap is allowed
    CHECK(!relink(150, 1000, -5000));         // heard at the same time: two devices
    CHECK(!relink(150, 1000, -6000));
    CHECK(relink(150, 0xFFFFF000u, 20000));   // the ms counter wraps in between
    CHECK(!relink(150, 0xFFFFF000u, 121000));

    static dc_state_t s; dc_init(&s);         // two candidates inside the gate
    heard(&s, 1, -1000, 1000);
    heard(&s, 2, -800, 1000);
    CHECK(!heard(&s, 3, -900, 20000));
    CHECK(!dev(&s, 1)->superseded && !dev(&s, 2)->superseded);

    dc_init(&s);                              // still being heard: silent under 10 s
    heard(&s, 1, -1000, 1000);
    CHECK(!heard(&s, 2, -1000, 10999));
    CHECK(dc_ingest_cfo(&s, DC_RADIO_BLE, dev(&s, 2)->id, -1000, 40, 11000));

    dc_init(&s);                              // signal strength must be alike
    heard_rssi(&s, 1, -40, -1000, 1000);
    CHECK(!heard_rssi(&s, 2, -56, -1000, 20000));
    CHECK(heard_rssi(&s, 3, -55, -1000, 20000));

    dc_init(&s);                              // only devices new in the last 180 s
    heard(&s, 1, -1000, 100000);
    dc_sighting_t x = mk(2, -55, DC_RADIO_BLE);
    dc_ingest(&s, &x, 120000);
    CHECK(!dc_ingest_cfo(&s, DC_RADIO_BLE, x.id, -1000, 40, 300001));
    CHECK(dc_ingest_cfo(&s, DC_RADIO_BLE, x.id, -1000, 40, 300000));
    CHECK(!dc_ingest_cfo(&s, DC_RADIO_BLE, x.id, -1000, 40, 300000));   // once is enough

    dc_init(&s);                              // another radio is another device
    heard(&s, 1, -1000, 1000);
    dc_sighting_t w = mk(2, -55, DC_RADIO_WIFI);
    dc_ingest(&s, &w, 20000);
    CHECK(!dc_ingest_cfo(&s, DC_RADIO_WIFI, w.id, -1000, 40, 20000));
}

static void test_cfo_fusion(void) {
    dc_state_t s; dc_init(&s);
    dc_sighting_t x = mk(1, -55, DC_RADIO_BLE);
    dc_ingest(&s, &x, 1000);
    dc_dev_t *d = dc_find(&s, x.id);
    dc_ingest_cfo(&s, DC_RADIO_BLE, x.id, 0, 5, 1000);
    CHECK(d->cfo_hz == 0 && d->cfo_sigma_hz == 40);      // floor
    dc_ingest_cfo(&s, DC_RADIO_BLE, x.id, 400, 40, 2000);
    CHECK(d->cfo_hz == 200 && d->cfo_sigma_hz == 40);
    d->cfo_hz = 0; d->cfo_sigma_hz = 80;
    dc_ingest_cfo(&s, DC_RADIO_BLE, x.id, 500, 40, 3000);
    CHECK(d->cfo_hz == 400 && d->cfo_sigma_hz == 40);    // inverse variance: 1 : 4
    d->has_cfo = false;
    dc_ingest_cfo(&s, DC_RADIO_BLE, x.id, -7, 300, 4000);
    CHECK(d->cfo_hz == -7 && d->cfo_sigma_hz == 300);

    dc_init(&s);                                         // a noisy reading widens the gate
    heard(&s, 1, -1000, 1000);
    dc_sighting_t y = mk(2, -55, DC_RADIO_BLE);
    dc_ingest(&s, &y, 20000);
    CHECK(dc_ingest_cfo(&s, DC_RADIO_BLE, y.id, -200, 250, 20000));
}

// The trust decision follows the device; one made on the new address wins.
static void test_link_moves_user_decision(void) {
    static dc_state_t s;
    dc_sighting_t a = mk(1, -55, DC_RADIO_BLE);

    dc_init(&s);                                         // session trust
    heard(&s, 1, -1000, 1000);
    CHECK(dc_allow(&s, a.id, true) == DC_ALLOW_SESSION);
    CHECK(heard(&s, 2, -1000, 20000));
    CHECK((dev(&s, 2)->flags & (DC_F_ALLOW | DC_F_KEEP)) == (DC_F_ALLOW | DC_F_KEEP));
    CHECK(!(dev(&s, 1)->flags & DC_F_THREAT));
    CHECK(dev(&s, 1)->superseded);
    CHECK(on_radar(&s, b_id(2)) && !on_radar(&s, a.id));
    CHECK(s.nallow == 0);

    dc_init(&s);                                         // removed trust, during a learning window
    heard(&s, 1, -1000, 1000);
    dc_allow(&s, a.id, false);
    dc_sighting_t b = mk(2, -55, DC_RADIO_BLE); b.rotating = 1;
    s.safe_until_ms = 100000;
    CHECK(heard(&s, 2, -1000, 20000));                   // learned on sight, then linked
    CHECK(!trusted(&s, b.id) && (dev(&s, 2)->flags & DC_F_DENY));
    dc_ingest(&s, &b, 21000);
    CHECK(!trusted(&s, b.id));

    dc_init(&s);                                         // trusted on the new address first
    heard(&s, 1, -1000, 1000);
    dc_allow(&s, a.id, false);
    dc_ingest(&s, &b, 5000);
    dc_allow(&s, b.id, true);
    CHECK(heard(&s, 2, -1000, 20000));
    CHECK(trusted(&s, b.id) && !(dev(&s, 2)->flags & DC_F_DENY));

    dc_init(&s);                                         // denied on the new address first
    heard(&s, 1, -1000, 1000);
    dc_allow(&s, a.id, true);
    dc_ingest(&s, &b, 5000);
    dc_allow(&s, b.id, false);
    CHECK(heard(&s, 2, -1000, 20000));
    CHECK(!trusted(&s, b.id) && (dev(&s, 2)->flags & DC_F_DENY));

    dc_init(&s);                                         // a stored trust: the list is not written
    dc_sighting_t st = mk(1, -55, DC_RADIO_BLE);
    heard(&s, 1, -1000, 1000);
    dev(&s, 1)->rotating = 0;
    CHECK(dc_allow(&s, st.id, true) == DC_ALLOW_OK);
    static dc_allow_ent_t before[DC_ALLOW_MAX];
    memcpy(before, s.allow, sizeof(before));
    CHECK(heard(&s, 2, -1000, 20000));
    CHECK(!trusted(&s, b.id));                           // a fixed address does not change
    CHECK(s.nallow == 1 && !s.allow_learned && memcmp(before, s.allow, sizeof(before)) == 0);
}

static void test_superseded_record(void) {
    static dc_state_t s; dc_init(&s);
    dc_sighting_t a = mk(1, -55, DC_RADIO_BLE);
    heard(&s, 1, -1000, 1000);
    CHECK(heard(&s, 2, -1000, 20000));
    dc_ingest_peer(&s, a.id, DC_TRK_NONE, 0, -55, 20000);
    dc_score(&s, 20000);
    CHECK(!(dev(&s, 1)->flags & DC_F_THREAT));
    CHECK(heard(&s, 3, -1000, 40000));                   // links to 2 alone: 1 is out

    // a spent record ages like any other: the older one goes first
    dc_init(&s);
    dc_sighting_t first = mk(100, -55, DC_RADIO_WIFI);
    dc_ingest(&s, &first, 500);
    heard(&s, 1, -1000, 1000);
    heard(&s, 2, -1000, 20000);
    for (int i = 0; s.ndev < DC_MAX_DEVICES; i++) {
        dc_sighting_t c = mk((uint8_t)i, -50, DC_RADIO_WIFI);
        c.id[1] = 0x77; c.id[2] = (uint8_t)(i >> 8);
        dc_ingest(&s, &c, 30000);
    }
    dc_sighting_t more = mk(101, -55, DC_RADIO_WIFI);
    dc_ingest(&s, &more, 31000);
    CHECK(dev(&s, 1) && !dc_find(&s, first.id));

    // one device, counted once: a tag and its new address
    dc_init(&s);
    for (uint8_t n = 1; n <= 2; n++) {
        dc_sighting_t x = mk(n, -55, DC_RADIO_BLE); x.tracker_kind = DC_TRK_APPLE_FINDMY;
        dc_ingest(&s, &x, n == 1 ? 1000 : 20000);
        dc_ingest_cfo(&s, DC_RADIO_BLE, x.id, -1000, 40, n == 1 ? 1000 : 20000);
    }
    CHECK(dev(&s, 1)->superseded);
    dc_scene_tick(&s, 30000);
    CHECK(s.kind_curr_close[DC_TRK_APPLE_FINDMY] == 1);
}

// One 30 s scene: the given address and two strangers nobody has seen before.
static void scene(dc_state_t *s, int i, uint8_t who) {
    uint32_t t = 1000u + (uint32_t)i * 30000u;
    heard(s, who, -20000, t);
    heard(s, (uint8_t)(0x80 + 2 * i), 2000 * i, t);
    heard(s, (uint8_t)(0x81 + 2 * i), 2000 * i + 1000, t);
    dc_scene_tick(s, t + 29000u);
    dc_score(s, t + 29000u);
}

static void test_follower_stays_flagged_through_rotation(void) {
    static dc_state_t s; dc_init(&s);
    scene(&s, 0, 1); scene(&s, 1, 1); scene(&s, 2, 1);
    CHECK(dev(&s, 1)->scenes_survived == 2 && dc_threat_count(&s) == 0);
    scene(&s, 3, 2);                                     // third change, under a new address
    CHECK(dev(&s, 2)->scenes_survived == 3);
    CHECK(dev(&s, 2)->flags & DC_F_THREAT);
    CHECK(dc_threat_count(&s) == 1);
}

static void test_trusted_phone_rotating_never_flagged(void) {
    static dc_state_t s; dc_init(&s);
    dc_sighting_t a = mk(1, -55, DC_RADIO_BLE);
    heard(&s, 1, -20000, 500);
    CHECK(dc_allow(&s, a.id, true) == DC_ALLOW_SESSION);
    for (int i = 0; i < 18; i++) {                       // 5 changes of address, every 3 scenes
        uint8_t who = (uint8_t)(1 + i / 3);
        scene(&s, i, who);
        CHECK(dc_threat_count(&s) == 0);
        CHECK(dev(&s, who)->flags & DC_F_ALLOW);
    }
    CHECK(dev(&s, 6)->scenes_survived >= s.persist_scenes);
    CHECK(s.nallow == 0);
}

// A calibration step of the S3 moves every later reading; the stored ones move with it.
static void test_cfo_shift_on_recalibration(void) {
    static dc_state_t s; dc_init(&s);
    heard(&s, 1, 5000, 1000);
    heard(&s, 2, 29400, 1000);                           // looks like 1 will, after the step
    dc_shift_cfo(&s, 10000);
    CHECK(dev(&s, 1)->cfo_hz == 29400 && dev(&s, 2)->cfo_hz == 53800);
    CHECK(heard(&s, 3, 29450, 20000));
    CHECK(dev(&s, 1)->superseded && !dev(&s, 2)->superseded);
    dc_shift_cfo(&s, -10000);
    CHECK(dev(&s, 2)->cfo_hz == 29400);
}

// A tag's history never comes from a phone's.
static void test_link_needs_same_kind(void) {
    static dc_state_t s; dc_init(&s);
    heard(&s, 1, -1000, 1000);
    dc_sighting_t x = mk(2, -55, DC_RADIO_BLE); x.tracker_kind = DC_TRK_APPLE_FINDMY;
    dc_ingest(&s, &x, 3000);
    CHECK(!dc_ingest_cfo(&s, DC_RADIO_BLE, x.id, -1000, 40, 20000));
    dc_sighting_t y = mk(3, -55, DC_RADIO_BLE); y.tracker_kind = DC_TRK_APPLE_FINDMY;
    dc_ingest(&s, &y, 40000);                             // tag 2 gone, tag 3 is new
    CHECK(dc_ingest_cfo(&s, DC_RADIO_BLE, y.id, -1000, 40, 40000));
    CHECK(dev(&s, 2)->superseded && !dev(&s, 1)->superseded);
}

// Old address 1 (session-trusted or denied), new address 2 heard `gap` ms later.
static void hand_over(dc_state_t *s, bool trust, uint8_t old_rot, uint8_t new_rot, uint32_t gap) {
    dc_init(s);
    dc_sighting_t o = mk(1, -55, DC_RADIO_BLE); o.rotating = old_rot;
    dc_ingest(s, &o, 1000);
    dc_ingest_cfo(s, DC_RADIO_BLE, o.id, -1000, 40, 1000);
    dc_allow(s, o.id, true);
    if (!trust) dc_allow(s, o.id, false);
    dc_find(s, o.id)->scenes_survived = 2;
    dc_sighting_t n = mk(2, -55, DC_RADIO_BLE); n.rotating = new_rot;
    dc_ingest(s, &n, 1000 + gap);
    CHECK(dc_ingest_cfo(s, DC_RADIO_BLE, n.id, -1000, 40, 11000 + gap));
    bool moves = !trust || (old_rot && new_rot && gap <= 30000);
    CHECK(dev(s, 2)->scenes_survived == (moves ? 2 : 0) && dev(s, 2)->first_seen_ms == 1000);
}

static void test_trust_needs_a_quick_change_of_a_changing_address(void) {
    static dc_state_t s;
    const uint8_t both = DC_F_ALLOW | DC_F_KEEP;
    hand_over(&s, true, 1, 1, 30000);
    CHECK((dev(&s, 2)->flags & both) == both);
    hand_over(&s, true, 1, 1, 30001);
    CHECK(!(dev(&s, 2)->flags & both));
    CHECK(dev(&s, 1)->flags & DC_F_KEEP);                 // the trust stays where it was
    hand_over(&s, true, 0, 1, 2000);
    CHECK(!(dev(&s, 2)->flags & both));
    hand_over(&s, true, 1, 0, 2000);
    CHECK(!(dev(&s, 2)->flags & both));
    hand_over(&s, false, 0, 0, 60000);                    // removed trust is suspicion: it always moves
    CHECK(dev(&s, 2)->flags & DC_F_DENY);
}

static void test_ambiguity_on_both_sides(void) {
    static dc_state_t s; dc_init(&s);
    heard(&s, 1, -1000, 1000);
    heard(&s, 2, -1100, 2000);
    heard(&s, 3, -900, 2000);                             // both new ones could be 1
    CHECK(!dc_ingest_cfo(&s, DC_RADIO_BLE, b_id(2), -1100, 40, 15000));
    CHECK(!dc_ingest_cfo(&s, DC_RADIO_BLE, b_id(3), -900, 40, 15000));
    CHECK(!dev(&s, 1)->superseded);
    for (uint32_t t = 16000; t < 20000; t += 1000) dc_ingest_cfo(&s, DC_RADIO_BLE, b_id(3), 3000, 40, t);
    CHECK(dc_ingest_cfo(&s, DC_RADIO_BLE, b_id(2), -1100, 40, 21000));   // a later report decides
    CHECK(dev(&s, 1)->superseded);
}

static void test_noisy_reading_does_not_link(void) {
    static dc_state_t s; dc_init(&s);
    dc_sighting_t o = mk(1, -55, DC_RADIO_BLE), n = mk(2, -55, DC_RADIO_BLE);
    dc_ingest(&s, &o, 1000);
    dc_ingest_cfo(&s, DC_RADIO_BLE, o.id, -1000, 301, 1000);  // too noisy to be a candidate
    dc_ingest(&s, &n, 3000);
    CHECK(!dc_ingest_cfo(&s, DC_RADIO_BLE, n.id, -1000, 40, 20000));
    dc_ingest_cfo(&s, DC_RADIO_BLE, o.id, -1000, 40, 4000);   // fusion brings it under 300
    CHECK(dc_ingest_cfo(&s, DC_RADIO_BLE, n.id, -1000, 40, 20000));

    dc_init(&s);                                              // nor does a noisy new one link
    heard(&s, 1, -1000, 1000);
    dc_ingest(&s, &n, 3000);
    CHECK(!dc_ingest_cfo(&s, DC_RADIO_BLE, n.id, -1000, 301, 20000));
    CHECK(dc_ingest_cfo(&s, DC_RADIO_BLE, n.id, -1000, 300, 20000));  // fused: under 300
}

// The old address is heard again: the link was wrong and is taken back.
static void test_revival_takes_the_link_back(void) {
    static dc_state_t s; dc_init(&s);
    dc_sighting_t a = mk(1, -55, DC_RADIO_BLE); a.rotating = 1;
    const uint8_t both = DC_F_ALLOW | DC_F_KEEP;
    heard(&s, 1, -1000, 1000);
    dc_allow(&s, a.id, true);
    dev(&s, 1)->scenes_survived = 2;
    CHECK(heard(&s, 2, -1000, 20000));
    dc_ingest(&s, &a, 25000);
    CHECK(!dev(&s, 1)->superseded && (dev(&s, 1)->flags & both) == both);
    CHECK(dev(&s, 1)->scenes_survived == 2 && dev(&s, 1)->in_curr_scene);
    CHECK(!(dev(&s, 2)->flags & both));
    CHECK(dev(&s, 2)->scenes_survived == 0 && dev(&s, 2)->first_seen_ms == 20000);
    dev(&s, 2)->scenes_survived = s.persist_scenes;
    dc_score(&s, 26000);
    CHECK(dev(&s, 2)->flags & DC_F_THREAT);               // the successor can be flagged

    dc_init(&s);                                          // its own decision stays
    heard(&s, 1, -1000, 1000);
    dc_allow(&s, a.id, true);
    CHECK(heard(&s, 2, -1000, 20000));
    dc_allow(&s, b_id(2), true);
    dc_ingest(&s, &a, 25000);
    CHECK((dev(&s, 2)->flags & both) == both);
    CHECK((dev(&s, 1)->flags & both) == both);

    dc_init(&s);                                          // trust is taken back down a chain
    heard(&s, 1, -1000, 1000);
    dc_allow(&s, a.id, true);
    CHECK(heard(&s, 2, -1000, 20000));
    CHECK(heard(&s, 3, -1000, 40000));
    dc_ingest(&s, &a, 45000);
    CHECK(trusted(&s, a.id));
    CHECK(!trusted(&s, b_id(2)) && !trusted(&s, b_id(3)));
    CHECK(dev(&s, 2)->superseded);                        // 2 to 3 was not disproved

    // an evicted successor leaves nothing behind to undo, and its slot is not mistaken for it
    dc_init(&s);
    heard(&s, 1, -1000, 1000);
    dc_allow(&s, a.id, true);
    CHECK(heard(&s, 2, -1000, 20000));
    for (int i = 0; s.ndev < DC_MAX_DEVICES; i++) {
        dc_sighting_t c = mk((uint8_t)i, -50, DC_RADIO_WIFI);
        c.id[1] = 0x77; c.id[2] = (uint8_t)(i >> 8);
        dc_ingest(&s, &c, 30000);
    }
    dev(&s, 2)->flags &= (uint8_t)~(DC_F_KEEP | DC_F_ALLOW);
    dev(&s, 2)->last_seen_ms = 100;                       // the successor is the one to go
    dc_dev_t *slot = dev(&s, 2);
    dc_sighting_t more = mk(101, -55, DC_RADIO_WIFI);
    dc_ingest(&s, &more, 31000);
    CHECK(!dev(&s, 2) && dc_find(&s, more.id) == slot);
    CHECK(dev(&s, 1)->heir == 0);
}

// A full table: a wrong link can still be taken back after 50 more new addresses, and a spent record
// is not pinned by the trust the user later gave its successor.
static void fill(dc_state_t *s, int from, int n, uint32_t t) {
    for (int i = from; i < from + n; i++) {
        dc_sighting_t c = mk((uint8_t)i, -80, DC_RADIO_WIFI); c.id[1] = (uint8_t)(0x70 + (i >> 8));
        dc_ingest(s, &c, t + (uint32_t)i);
    }
}

static void test_undo_in_a_full_table(void) {
    static dc_state_t s; dc_init(&s);
    dc_sighting_t a = mk(1, -55, DC_RADIO_BLE); a.rotating = 1;
    fill(&s, 0, DC_MAX_DEVICES - 2, 100);
    heard(&s, 1, -1000, 1000000);
    dc_allow(&s, a.id, true);
    CHECK(heard(&s, 2, -1000, 1011000));
    CHECK(s.ndev == DC_MAX_DEVICES);
    fill(&s, DC_MAX_DEVICES, 50, 1012000);
    dc_ingest(&s, &a, 1100000);
    CHECK(trusted(&s, a.id) && !trusted(&s, b_id(2)));


    dc_init(&s);                                          // Trust on the successor pins nothing old
    heard(&s, 1, -1000, 1000);
    dc_allow(&s, a.id, true);
    CHECK(heard(&s, 2, -1000, 20000));
    dc_allow(&s, b_id(2), true);
    dc_scene_tick(&s, 25000); dc_scene_tick(&s, 29000);   // two scenes on, neither counts as close any more
    fill(&s, 0, 2 * DC_MAX_DEVICES, 30000);
    CHECK(!dc_find(&s, a.id) && trusted(&s, b_id(2)));
}

// The S3 hears the address even when the C6 does not.
static void test_cfo_report_is_hearing(void) {
    static dc_state_t s; dc_init(&s);
    dc_sighting_t a = mk(1, -55, DC_RADIO_BLE); a.rotating = 1;
    heard(&s, 1, -1000, 1000);
    dc_allow(&s, a.id, true);
    dc_sighting_t b = mk(2, -55, DC_RADIO_BLE); b.rotating = 1;
    dc_ingest(&s, &b, 2000);
    dc_ingest_cfo(&s, DC_RADIO_BLE, a.id, -1000, 40, 10500);
    CHECK(dev(&s, 1)->last_seen_ms == 10500);
    CHECK(!dc_ingest_cfo(&s, DC_RADIO_BLE, b.id, -1000, 40, 11000));   // not silent
    CHECK(!dc_ingest_cfo(&s, DC_RADIO_BLE, b.id, -1000, 40, 30000));   // and they overlapped

    dc_init(&s);
    heard(&s, 1, -1000, 1000);
    dc_allow(&s, a.id, true);
    CHECK(heard(&s, 2, -1000, 20000));
    dc_ingest_cfo(&s, DC_RADIO_BLE, a.id, -1000, 40, 25000);
    CHECK(!dev(&s, 1)->superseded && trusted(&s, a.id) && !trusted(&s, b.id));
    CHECK(dev(&s, 1)->last_seen_ms == 25000);
}

static void test_undo_keeps_duration_and_suspicion(void) {
    static dc_state_t s; dc_init(&s);
    dc_sighting_t a = mk(1, -55, DC_RADIO_BLE), b = mk(2, -55, DC_RADIO_BLE);
    heard(&s, 1, -1000, 1000);
    dev(&s, 1)->scenes_survived = 2;
    dc_ingest(&s, &b, 2000);
    dev(&s, 2)->scenes_survived = 3;                      // a follower in its own right
    CHECK(dc_ingest_cfo(&s, DC_RADIO_BLE, b.id, -1000, 40, 20000));
    dc_ingest(&s, &b, 302000);
    dc_ingest(&s, &a, 303000);                            // the link was wrong
    dc_score(&s, 303000);
    dc_threat_t th[4];
    CHECK(dc_threats(&s, th, 4) == 1);
    CHECK(memcmp(th[0].id, b.id, 6) == 0 && th[0].scenes == 3 && th[0].minutes == 5);
}

// What count_scene does to a device that stays `n` scenes under its own address.
static void stays(dc_state_t *s, uint8_t n_id, int n) {
    dev(s, n_id)->scenes_survived += (uint8_t)n;
    dev(s, n_id)->own_scenes      += (uint8_t)n;
}

// o was wrongly linked to d, d then really changed to e (and e to f): hearing o again
// must leave the last address the count of d's device alone, however little of it is its own.
static void test_undo_keeps_flag_down_a_chain(void) {
    static dc_state_t s;
    dc_sighting_t o = mk(1, -55, DC_RADIO_BLE); o.rotating = 1;
    for (int len = 3; len <= 4; len++)
    for (int was = 0; was <= 5; was++)                    // o's own count
    for (int kd = 0; kd <= 5; kd++)                       // scenes on d, then e, then f
    for (int ke = 0; ke <= 5; ke++)
    for (int kf = 0; kf <= (len == 4 ? 5 : 0); kf++) {
        int truth = kd + ke + kf;
        if (truth < 3 || truth > 5) continue;
        dc_init(&s);
        heard(&s, 1, -1000, 1000);
        stays(&s, 1, was);
        CHECK(heard(&s, 2, -1000, 20000));
        stays(&s, 2, kd);
        CHECK(heard(&s, 3, -1000, 40000));
        stays(&s, 3, ke);
        uint8_t last = 3;
        if (len == 4) {
            CHECK(heard(&s, 4, -1000, 60000));
            stays(&s, 4, kf);
            last = 4;
        }
        dc_ingest(&s, &o, 70000);
        dc_score(&s, 70000);
        CHECK(dev(&s, last)->scenes_survived == truth && (dev(&s, last)->flags & DC_F_THREAT));
    }

    // e had counted more than d handed over, so it holds nothing of o's: f loses nothing.
    dc_sighting_t e = mk(3, -55, DC_RADIO_BLE); e.rotating = 1;
    dc_init(&s);
    heard(&s, 1, -1000, 1000);
    stays(&s, 1, 3);
    CHECK(heard(&s, 2, -1000, 20000));
    dc_ingest(&s, &e, 30000);
    stays(&s, 3, 4);
    CHECK(dc_ingest_cfo(&s, DC_RADIO_BLE, e.id, -1000, 40, 40000));
    CHECK(heard(&s, 4, -1000, 60000));
    dc_ingest(&s, &o, 70000);
    dc_score(&s, 70000);
    CHECK(dev(&s, 4)->scenes_survived == 4 && (dev(&s, 4)->flags & DC_F_THREAT));
}

// Two wrong links, o to w to x, then a real change to y. Undone one after the other, each takes
// its own share from y once.
static void test_two_undos_do_not_subtract_twice(void) {
    static dc_state_t s; dc_init(&s);
    dc_sighting_t o = mk(1, -55, DC_RADIO_BLE), w = mk(2, -55, DC_RADIO_BLE);
    o.rotating = w.rotating = 1;
    heard(&s, 1, -1000, 1000);
    stays(&s, 1, 3);
    CHECK(heard(&s, 2, -1000, 20000));
    stays(&s, 2, 2);
    CHECK(heard(&s, 3, -1000, 40000));
    stays(&s, 3, 2);
    CHECK(heard(&s, 4, -1000, 60000));
    stays(&s, 4, 1);
    dc_ingest(&s, &o, 70000);
    CHECK(dev(&s, 4)->scenes_survived == 5);              // 2 + 2 + 1
    dc_ingest(&s, &w, 71000);
    CHECK(dev(&s, 4)->scenes_survived == 3);              // 2 + 1
}

// Removed trust on an address that has moved on reaches the successors. Trust never does.
static void test_decision_follows_the_successor(void) {
    static dc_state_t s; dc_init(&s);
    dc_sighting_t a = mk(1, -55, DC_RADIO_BLE); a.rotating = 1;
    heard(&s, 1, -1000, 1000);
    dc_allow(&s, a.id, true);
    CHECK(heard(&s, 2, -1000, 20000));
    CHECK(heard(&s, 3, -1000, 40000));
    CHECK(dc_allow(&s, a.id, false) == DC_ALLOW_OK);
    CHECK(!trusted(&s, b_id(3)) && (dev(&s, 3)->flags & DC_F_DENY));
    CHECK(dc_allow(&s, a.id, true) == DC_ALLOW_SESSION);
    CHECK(!trusted(&s, b_id(3)) && (dev(&s, 3)->flags & DC_F_DENY));
    dc_ingest(&s, &a, 50000);                             // wrong link: the decision was about 1
    CHECK(trusted(&s, a.id) && !trusted(&s, b_id(3)) && !(dev(&s, 3)->flags & DC_F_DENY));
}

// A Trust tap (another node can report an address we saw move on) passes none of the link's
// conditions, so it stays on the tapped address until that one is heard again.
static void trust_tap_stays(uint8_t old_rot, uint32_t gap, bool removed) {
    static dc_state_t s; dc_init(&s);
    dc_sighting_t a = mk(1, -55, DC_RADIO_BLE); a.rotating = old_rot;
    dc_ingest(&s, &a, 1000);
    dc_ingest_cfo(&s, DC_RADIO_BLE, a.id, -1000, 40, 1000);
    CHECK(heard(&s, 2, -1000, 1000 + gap));
    if (removed) dc_allow(&s, b_id(2), false);
    dev(&s, 2)->scenes_survived = 5;
    dc_score(&s, 1000 + gap);
    dc_dev_t before = *dev(&s, 2);
    CHECK(before.flags & DC_F_THREAT);

    CHECK(dc_allow(&s, a.id, true) == (old_rot ? DC_ALLOW_SESSION : DC_ALLOW_OK));
    dc_score(&s, 1000 + gap);
    CHECK(memcmp(&before, dev(&s, 2), sizeof(before)) == 0);
    CHECK(dev(&s, 1)->superseded);
    CHECK(stored(&s, a.id, 1) == !old_rot);

    dc_ingest(&s, &a, 2000 + gap);
    CHECK(trusted(&s, a.id) && !trusted(&s, b_id(2)));
}

static void test_trust_tap_never_travels(void) {
    trust_tap_stays(1, 100000, false);                    // a slow change
    trust_tap_stays(0, 20000, false);                     // a fixed address
    trust_tap_stays(1, 20000, true);                      // the user had removed the successor's trust
}

// Without trust there is nothing to hand over, and a trusted phone's history must not accuse it.
static void test_trusted_history_does_not_accuse(void) {
    static dc_state_t s; dc_init(&s);
    dc_sighting_t a = mk(1, -55, DC_RADIO_BLE); a.rotating = 1;
    heard(&s, 1, -1000, 1000);
    dc_allow(&s, a.id, true);
    dev(&s, 1)->scenes_survived = 20;
    CHECK(heard(&s, 2, -1000, 40000));
    dc_score(&s, 40000);
    CHECK(dc_threat_count(&s) == 0 && dev(&s, 2)->scenes_survived == 0);
}

// Random histories of an address and a later one, run twice: as is, and with the later one barred
// from linking. Once the old address is heard again, both records must be the same in both runs.
// Scene changes come only from the movement hint, so that both runs see the same ones.
static uint32_t rnd(uint32_t *x) { *x ^= *x << 13; *x ^= *x >> 17; *x ^= *x << 5; return *x; }
static dc_state_t undo_a, undo_b;

static void undo_event(uint32_t *x, uint32_t *t, const dc_sighting_t *who, bool decide) {
    *t += 100 + rnd(x) % 1500;
    dc_sighting_t bg = mk(200, -50, DC_RADIO_WIFI), sg = *who;
    uint32_t what = rnd(x) % 16, arg = rnd(x);
    sg.rssi = arg % 4 ? -55 : -75;                        // sometimes too far to count
    dc_state_t *both[2] = { &undo_a, &undo_b };
    for (int i = 0; i < 2; i++) {
        dc_state_t *s = both[i];
        if (what < 7) {
            dc_ingest(s, &sg, *t);
        } else if (what < 13) {
            if (arg % 5) dc_hint_macro_move(s);
            dc_scene_tick(s, *t);
            dc_ingest(s, &bg, *t);
        } else if (what == 13 && decide) {
            dc_allow(s, sg.id, arg % 2);
        } else if (what == 14 && arg % 3 == 0) {
            dc_begin_safe(s, *t, 4000, arg % 2);
        }
    }
}

static void undo_report(const dc_sighting_t *who, uint32_t t, bool *linked_a, bool *linked_b) {
    *linked_a = dc_ingest_cfo(&undo_a, DC_RADIO_BLE, who->id, -1000, 40, t);
    *linked_b = dc_ingest_cfo(&undo_b, DC_RADIO_BLE, who->id, -1000, 40, t);
}

static bool undo_same(const dc_sighting_t *who) {
    const dc_dev_t *a = dc_find(&undo_a, who->id), *b = dc_find(&undo_b, who->id);
    const uint8_t seen = DC_F_ALLOW | DC_F_THREAT | DC_F_KEEP | DC_F_DENY;
    return a && b && a->scenes_survived == b->scenes_survived && a->first_seen_ms == b->first_seen_ms &&
           a->last_seen_ms == b->last_seen_ms && (a->flags & seen) == (b->flags & seen) &&
           a->superseded == b->superseded && a->cfo_hz == b->cfo_hz &&
           (a->in_prev_scene & 1) == (b->in_prev_scene & 1) &&
           (a->in_curr_scene & 1) == (b->in_curr_scene & 1);
}

static void test_undo_is_exact(void) {
    int linked = 0, differ = 0;
    for (uint32_t seed = 1; seed <= 3000; seed++) {
        uint32_t x = seed * 2654435761u, t = 1000;
        dc_init(&undo_a); dc_init(&undo_b);
        undo_a.jaccard_pct = undo_b.jaccard_pct = 0;
        dc_sighting_t o = mk(1, -55, DC_RADIO_BLE), d = mk(2, -55, DC_RADIO_BLE);
        dc_sighting_t bg = mk(200, -50, DC_RADIO_WIFI);
        o.rotating = rnd(&x) % 4 != 0; d.rotating = rnd(&x) % 4 != 0;
        bool a, b;
        dc_ingest(&undo_a, &bg, t); dc_ingest(&undo_b, &bg, t);
        dc_ingest(&undo_a, &o, t);  dc_ingest(&undo_b, &o, t);
        undo_report(&o, t, &a, &b);
        for (uint32_t n = rnd(&x) % 30; n; n--) undo_event(&x, &t, &o, true);
        uint32_t gone = dc_find(&undo_a, o.id)->last_seen_ms;

        t += rnd(&x) % 3 ? rnd(&x) % 20000 : rnd(&x) % 60000;
        dc_ingest(&undo_a, &d, t); dc_ingest(&undo_b, &d, t);
        dc_find(&undo_b, d.id)->flags |= DC_F_LINKED;
        for (uint32_t n = rnd(&x) % 8; n; n--) undo_event(&x, &t, &d, true);
        if (t < gone + 10000) t = gone + 10000;
        undo_report(&d, t, &a, &b);
        CHECK(!b);
        linked += a;
        for (uint32_t n = rnd(&x) % 20; n; n--) undo_event(&x, &t, &d, true);

        t += 500;                                          // the old address is heard again
        if (rnd(&x) % 2) { dc_ingest(&undo_a, &o, t); dc_ingest(&undo_b, &o, t); }
        else undo_report(&o, t, &a, &b);
        for (uint32_t n = rnd(&x) % 10; n; n--) undo_event(&x, &t, rnd(&x) % 2 ? &o : &d, true);
        dc_score(&undo_a, t); dc_score(&undo_b, t);
        bool same = undo_same(&o) && undo_same(&d);
        if (!same && !differ) printf("undo differs first at seed %u\n", seed);
        differ += !same;
    }
    CHECK(linked > 2000);
    CHECK(differ == 0);
}

static float uni(uint32_t *x) { return (float)(rnd(x) >> 8) / 16777216.0f; }
static float gauss(uint32_t *x, float sigma) {
    float u = 1.0f - uni(x), v = uni(x);
    return sigma * sqrtf(-2.0f * logf(u)) * cosf(6.2831853f * v);
}
// What the S3 reports for a transmitter at `hz`: one sigma of 40 Hz.
static int32_t noisy(uint32_t *x, float hz) { return (int32_t)lroundf(hz + gauss(x, 40.0f)); }

// One trusted phone, then five strangers appearing within 60 s, all rotating, no tracker kind, all
// at its signal level. CFOs are uniform in +/-48 kHz, or normal with a 10 kHz standard deviation:
// phones are probably clustered, and that number is an assumption, not a measurement. With `rotates`
// the phone is back under a new address after 0 to 3 s, its crystal drifted by sigma 80 Hz.
// `delay`: each device's first CFO report comes this much later than its first sighting, at most.
static void link_trials(uint32_t seed, bool normal, bool rotates, uint32_t delay, int *right, int *wrong) {
    static dc_state_t s;
    *right = *wrong = 0;
    for (int k = 0; k < 2000; k++) {
        dc_init(&s);
        float cfo[7];                                    // [1] the phone, [2..6] strangers
        uint32_t at[7], from[7];
        for (int n = 1; n <= 6; n++) {
            cfo[n] = normal ? gauss(&seed, 10000.0f) : uni(&seed) * 96000.0f - 48000.0f;
            at[n]  = 1000u + (uint32_t)(uni(&seed) * 60000.0f);
        }
        heard(&s, 1, noisy(&seed, cfo[1]), 1000);
        dc_allow(&s, b_id(1), true);
        cfo[0] = cfo[1] + gauss(&seed, 80.0f);           // [0] the phone's new address
        at[0]  = 1000u + (uint32_t)(uni(&seed) * 3000.0f);
        for (int n = 0; n <= 6; n++) from[n] = at[n] + (delay ? (uint32_t)(uni(&seed) * (float)delay) : 0);
        for (uint32_t t = 1000; t <= 76000 + delay; t += 100)   // present devices stay, a report per 5 s
            for (int n = 0; n <= 6; n++) {
                if (n == 1 || (!n && !rotates) || t < at[n]) continue;
                dc_sighting_t x = mk((uint8_t)(n ? n : 7), -55, DC_RADIO_BLE); x.rotating = 1;
                if ((t - at[n]) % 5000u < 100u) dc_ingest(&s, &x, t);
                if (t >= from[n] && (t - from[n]) % 5000u < 100u)
                    dc_ingest_cfo(&s, DC_RADIO_BLE, x.id, noisy(&seed, cfo[n]), 40, t);
            }
        bool stranger = false;
        for (int n = 2; n <= 6; n++) stranger |= trusted(&s, b_id((uint8_t)n));
        *wrong += stranger;
        if (rotates) *right += trusted(&s, b_id(7));
    }
}

static void test_link_monte_carlo(void) {
    for (uint32_t delay = 0; delay <= 30000; delay += 30000) {
        int none, left_u, left_n, right_u, wrong_u, right_n, wrong_n;
        link_trials(0x12345678u, false, false, delay, &none, &left_u);
        link_trials(0x2468ace1u, true,  false, delay, &none, &left_n);
        link_trials(0x9e3779b9u, false, true,  delay, &right_u, &wrong_u);
        link_trials(0x0badcafeu, true,  true,  delay, &right_n, &wrong_n);
        printf("link Monte Carlo, first CFO up to %u s late (uniform, normal): phone leaves, stranger trusted "
               "%.2f %%, %.2f %%; phone rotates, trust on it %.2f %%, %.2f %%, on a stranger %.2f %%, %.2f %%\n",
               (unsigned)(delay / 1000), left_u / 20.0, left_n / 20.0, right_u / 20.0, right_n / 20.0,
               wrong_u / 20.0, wrong_n / 20.0);
        CHECK(left_u <= 60 && left_n <= 160);
        CHECK(right_u >= 1900 && right_n >= 1800);
        CHECK(wrong_u <= 20 && wrong_n <= 60);
    }
}

// The millisecond counter starts over after 49.7 days. A full table must still give up the record heard longest
// ago, or every new address takes the slot of the one before it.
static void test_full_table_across_the_wrap(void) {
    static dc_state_t s;
    const uint32_t start = 0u - 600000u;   // the wrap comes 10 minutes after the start
    dc_init(&s);
    s.scene_started_ms = start;
    bool flagged = false;
    for (uint32_t sec = 0; sec < 3600; sec++) {
        uint32_t t = start + sec * 1000u;
        if (sec % 2 == 0) {                 // people passing by, a new one every 2 s
            dc_sighting_t p = mk(0, -65, DC_RADIO_BLE);
            p.id[3] = (uint8_t)(sec >> 9); p.id[4] = (uint8_t)(sec >> 1);
            dc_ingest(&s, &p, t);
        }
        dc_sighting_t f = mk(1, -60, DC_RADIO_BLE);
        if (sec >= 1800 && sec % 5 == 0) dc_ingest(&s, &f, t);
        if (dc_due_scene(&s, t)) dc_scene_tick(&s, t);
        dc_score(&s, t);
        dc_threat_t th[16];
        int n = dc_threats(&s, th, 16);
        for (int i = 0; i < n; i++) flagged = flagged || memcmp(th[i].id, f.id, 6) == 0;
    }
    CHECK(s.ndev == DC_MAX_DEVICES);
    CHECK(flagged);

    // The same for the reports of other Aethers.
    dc_init(&s);
    uint8_t id[6] = {0};
    for (int i = 0; i <= DC_PEER_MAX; i++) {
        id[5] = (uint8_t)i;
        dc_ingest_peer(&s, id, 0, 0, -60, 0u - 1000u + (uint32_t)i * 2000u / DC_PEER_MAX);
    }
    bool first = false, last = false;
    for (int i = 0; i < s.npeer; i++) {
        first = first || s.peer[i].id[5] == 0;
        last = last || s.peer[i].id[5] == DC_PEER_MAX - 1;
    }
    CHECK(s.npeer == DC_PEER_MAX && !first && last);
}

// A month at a quiet place with a full table: the old records go first, not the people met afterwards.
static void test_full_table_after_a_month(void) {
    static dc_state_t s;
    dc_init(&s);
    for (int i = 0; i < DC_MAX_DEVICES; i++) {
        dc_sighting_t o = mk((uint8_t)i, -65, DC_RADIO_BLE);
        o.id[2] = (uint8_t)(i >> 8); o.id[3] = 0xEE;
        dc_ingest(&s, &o, 1000);
    }
    const uint32_t start = 1000u + 30u * 86400000u;
    for (uint32_t day = 1; day <= 30; day++) dc_scene_tick(&s, 1000u + day * 86400000u);   // it goes on running
    s.scene_started_ms = start;
    bool flagged = false;
    for (uint32_t sec = 0; sec < 1800; sec++) {
        uint32_t t = start + sec * 1000u;
        dc_sighting_t p = mk(0, -65, DC_RADIO_BLE), f = mk(1, -60, DC_RADIO_BLE);
        p.id[3] = (uint8_t)(sec >> 9); p.id[4] = (uint8_t)(sec >> 1);
        if (sec % 2 == 0) dc_ingest(&s, &p, t);
        if (sec % 5 == 0) dc_ingest(&s, &f, t);
        if (dc_due_scene(&s, t)) dc_scene_tick(&s, t);
        dc_score(&s, t);
        dc_threat_t th[16];
        int n = dc_threats(&s, th, 16);
        for (int i = 0; i < n; i++) flagged = flagged || memcmp(th[i].id, f.id, 6) == 0;
    }
    CHECK(flagged);

    // A record another task stamped a moment after `now` is the newest, not the oldest.
    dc_init(&s);
    for (int i = 0; i < DC_MAX_DEVICES; i++) {
        dc_sighting_t o = mk((uint8_t)i, -65, DC_RADIO_BLE); o.id[2] = (uint8_t)(0x22 + (i >> 8));
        dc_ingest(&s, &o, i == 40 ? 5003 : i == 50 ? 4000 : 4500);
    }
    dc_sighting_t late = mk(40, 0, DC_RADIO_BLE), old = mk(50, 0, DC_RADIO_BLE), add = mk(200, -65, DC_RADIO_BLE);
    add.id[3] = 0xAD;
    dc_ingest(&s, &add, 5000);
    CHECK(dc_find(&s, late.id) && !dc_find(&s, old.id) && dc_find(&s, add.id));
}

// The web page holds learning windows (window_hold.h).
static void test_a_learning_window_stands_still(void) {
    CHECK(window_held(180000, 10000, 70000) == 240000);    // open: moves by the time that passed
    CHECK(window_held(180000, 10000, 600000) == 770000);   // also by more than what was left
    CHECK(window_held(5000, 10000, 70000) == 5000);        // ended: stays ended
    CHECK(window_held(0x100, 0xFFFFFF00u, 0x80u) == 0x280);   // across the counter wrap
}

// ---- a crowd: `n` strangers around, each for `stay` seconds, a third of them close. A follower comes after the
// learning window of the start and stays. `often`, `f_often`: in how many of a hundred seconds one is heard.
// `flood`: from that second on, 50 made-up close addresses a second, each sent again one scene later.
typedef struct { int n, stay, often, f_often, flood; } crowd_t;
#define CROWD_FOLLOWER 1u

static dc_sighting_t mk_who(uint32_t who, int rssi) {
    dc_sighting_t g = {0};
    g.radio = DC_RADIO_BLE; g.rssi = (int8_t)rssi; g.rotating = 1;
    memcpy(g.id, &who, 4); g.id[4] = 0x5A; g.id[5] = (uint8_t)(who * 31);
    return g;
}

static void crowd_hears(dc_state_t *s, uint32_t who, int rssi, uint32_t t) {
    dc_sighting_t g = mk_who(who, rssi);
    dc_ingest(s, &g, t);
    if (dc_due_scene(s, t)) dc_scene_tick(s, t);
}

// Was the follower flagged? *wrong: strangers flagged, counted once a second.
static bool crowd_run(const crowd_t *c, uint32_t seed, int *wrong) {
    static dc_state_t s;
    static dc_threat_t th[DC_MAX_DEVICES];
    uint32_t x = seed * 7919u + (uint32_t)(c->n * 31 + c->stay), made_up = 0x40000000u;
    dc_sighting_t f = mk_who(CROWD_FOLLOWER, 0);
    bool found = false;
    dc_init(&s);
    dc_begin_safe(&s, 0, 90000, false);
    for (int sec = 1; sec <= 400; sec++) {
        uint32_t t = (uint32_t)sec * 1000u;
        for (int k = 0; k < c->n; k++) {
            uint32_t who = 3000u + (uint32_t)((sec + k * c->stay / c->n) / c->stay * c->n + k);
            int level = -60 - (int)(who * 7 % 30) + (int)(rnd(&x) % 7) - 3;
            if ((int)(rnd(&x) % 100) < c->often) crowd_hears(&s, who, level, t + (uint32_t)(k * 700 / c->n));
        }
        for (int j = 0; c->flood && sec >= c->flood && j < 50; j++) {
            crowd_hears(&s, made_up, -50, t + 750 + (uint32_t)j * 4);
            if (made_up - 0x40000000u >= 50 * 45) crowd_hears(&s, made_up - 50 * 45, -50, t + 752 + (uint32_t)j * 4);
            made_up++;
        }
        if (sec > 100 && (int)(rnd(&x) % 100) < c->f_often) {
            crowd_hears(&s, CROWD_FOLLOWER, -58 + (int)(rnd(&x) % 7) - 3, t + 960);
        }
        dc_score(&s, t + 990);
        int n = dc_threats(&s, th, DC_MAX_DEVICES);
        for (int i = 0; i < n; i++) {
            if (memcmp(th[i].id, f.id, 6) == 0) found = true; else (*wrong)++;
        }
    }
    return found;
}

static void crowd_seeds(const crowd_t *c, int seeds) {
    int found = 0, wrong = 0;
    for (int i = 1; i <= seeds; i++) found += crowd_run(c, (uint32_t)i, &wrong);
    printf("%3d around, %2d s each, heard %3d %%, follower %3d %%%s: found %d of %d, wrong %d\n", c->n, c->stay,
           c->often, c->f_often, c->flood ? ", flood" : "", found, seeds, wrong);
    CHECK(found * 100 >= seeds * 95);
    // Nobody but the follower stays through 3 changes. With a table of 96: none wrong at 40 and 80 either.
    if (!c->flood) CHECK(wrong == 0);
}

static void test_follower_in_a_crowd(void) {
    static const int around[] = {40, 80, 250}, stay[] = {25, 40, 60}, often[][2] = {{100, 100}, {10, 10}};
    for (int a = 0; a < 3; a++) {
        for (int b = 0; b < 3; b++) {
            for (int o = 0; o < 2; o++) {
                crowd_seeds(&(crowd_t){around[a], stay[b], often[o][0], often[o][1], 0}, 20);
            }
        }
    }
}

// The follower was there in two scenes when the flood begins (they end at about 136 and 181 s).
static void test_flood_does_not_hide_a_follower(void) {
    for (int stay = 25; stay <= 60; stay += stay == 25 ? 15 : 20) {
        crowd_seeds(&(crowd_t){40, stay, 100, 100, 185}, 20);
        crowd_seeds(&(crowd_t){40, stay, 20, 30, 185}, 20);
    }
}

// What is worth keeping stays through a crowd, but never fills the table.
static void test_what_a_full_table_keeps(void) {
    static dc_state_t s; dc_init(&s);
    s.scene_ms = 1000;
    dc_begin_safe(&s, 0, 5000, false);
    dc_sighting_t own = mk_who(1, -50), heard_twice = mk_who(2, -50);
    for (uint32_t i = 0; i < 3000; i++) {                // a flood in the learning window: all of it is trusted
        dc_sighting_t g = mk_who(1000 + i, -50);
        dc_ingest(&s, &g, 200 + i);
        if (i % 100 == 0) dc_ingest(&s, &own, 200 + i);  // still around, so its trust stays
        CHECK(trusted(&s, own.id));
    }

    // Newcomers have the other half: as many as fit there are all still in the table.
    for (uint32_t i = 0; i < DC_MAX_DEVICES; i++) {
        dc_sighting_t g = mk_who(10000 + i, -50);
        dc_ingest(&s, &g, 6000 + i);
    }
    int kept = 0, fresh = 0;
    for (int i = 0; i < s.ndev; i++) {
        kept += (s.dev[i].flags & DC_F_ALLOW) != 0;
        fresh += s.dev[i].first_seen_ms >= 6000;
    }
    CHECK(trusted(&s, own.id) && kept == DC_KEEP_MAX && fresh == DC_MAX_DEVICES - DC_KEEP_MAX);

    // Heard in two scenes, it takes the place of a trusted one that was never heard again, and stays.
    dc_ingest(&s, &heard_twice, 7000);
    dc_scene_tick(&s, 7100);
    dc_ingest(&s, &heard_twice, 7200);
    for (uint32_t i = 0; i < 3000; i++) {
        dc_sighting_t g = mk_who(20000 + i, -50);
        dc_ingest(&s, &g, 7300 + i);
    }
    CHECK(dc_find(&s, heard_twice.id) && trusted(&s, own.id));   // `own` unheard since the flood

    // One that was never close goes before one that was, however late it was heard.
    dc_init(&s);
    dc_sighting_t near = mk_who(1, -50);
    dc_ingest(&s, &near, 100);
    fill(&s, 0, 2 * DC_MAX_DEVICES, 200);
    CHECK(dc_find(&s, near.id));
}

// The page has 20 rows: what counts must be in them.
static void test_radar_shows_what_counts(void) {
    static dc_state_t s; dc_init(&s);
    dc_radar_t r[20];
    dc_begin_safe(&s, 0, 1000, false);
    for (uint32_t i = 0; i < 40; i++) { dc_sighting_t g = mk_who(100 + i, -50); dc_ingest(&s, &g, 10); }
    dc_sighting_t f = mk_who(1, -50);
    dc_ingest(&s, &f, 2000);
    dc_find(&s, f.id)->scenes_survived = 3;
    dc_score(&s, 2000);
    CHECK(dc_radar(&s, r, 20) == 20 && r[0].category == DC_CAT_THREAT && memcmp(r[0].id, f.id, 6) == 0);
    CHECK(r[1].category == DC_CAT_TRUSTED && r[19].category == DC_CAT_TRUSTED);

    // 30 flagged strangers, one that stayed longer, and a tracker, which goes before all of them
    dc_init(&s);
    for (uint32_t i = 0; i < 32; i++) {
        dc_sighting_t g = mk_who(100 + i, -50);
        if (i == 31) g.tracker_kind = DC_TRK_TILE;
        dc_ingest(&s, &g, 10);
        dc_find(&s, g.id)->scenes_survived = i == 30 ? 9 : 3;
    }
    s.kind_flag[DC_TRK_TILE] = 1;
    dc_score(&s, 20);
    dc_sighting_t longer = mk_who(130, 0), tag = mk_who(131, 0);
    CHECK(dc_threat_count(&s) == 32 && dc_radar(&s, r, 20) == 20);
    CHECK(memcmp(r[0].id, tag.id, 6) == 0 && memcmp(r[1].id, longer.id, 6) == 0);
    for (int i = 0; i < 20; i++) for (int j = 0; j < i; j++) CHECK(memcmp(r[i].id, r[j].id, 6) != 0);
    dc_threat_t th[40];
    CHECK(dc_threats(&s, th, 40) == 32 && memcmp(th[0].id, tag.id, 6) == 0);
    for (int i = 0; i < 30; i++) s.dev[i].tracker_kind = DC_TRK_TILE;      // 31 trackers, one other device
    CHECK(dc_radar(&s, r, 20) == 20 && memcmp(r[1].id, longer.id, 6) == 0);
}

// 45 fixed addresses are flagged first, then a follower comes: each is reported once, and it among them.
static void test_every_follower_is_reported(void) {
    static dc_state_t s;
    for (uint32_t seed = 1; seed <= 20; seed++) {
        dc_init(&s);
        uint32_t x = seed, who = 1000;
        int times[46] = {0}, others = 0, minute = 0;
        uint32_t gone = 0;
        for (int sec = 1; sec <= 900; sec++) {
            uint32_t t = (uint32_t)sec * 1000u;
            for (uint32_t k = 0; k < 45; k++) if (rnd(&x) % 100 < 30) crowd_hears(&s, 100 + k, -50, t);
            for (int k = 0; k < 4; k++) crowd_hears(&s, who++, -50, t + 100);       // passers-by
            if (sec > 300 && rnd(&x) % 100 < 30) crowd_hears(&s, CROWD_FOLLOWER, -55, t + 200);
            dc_score(&s, t + 300);
            dc_threat_t out[DC_REPORT_BURST];
            int n = dc_report(&s, t + 300, out, DC_REPORT_BURST);
            for (int i = 0; i < n; i++) {
                uint32_t id;
                memcpy(&id, out[i].id, 4);
                if (id == CROWD_FOLLOWER) times[45]++;
                else if (id >= 100 && id < 145) times[id - 100]++;
                else others++;
            }
            minute = sec % 60 ? minute + n : n;
            CHECK(minute <= DC_REPORT_BURST + 10);
            gone = s.unreported;
        }
        for (int i = 0; i < 46; i++) CHECK(times[i] == 1);
        CHECK(!others && !gone);
    }

    // Gone before its turn: counted. Reported again when it comes back as a follower.
    dc_init(&s);
    dc_threat_t out[40];
    for (uint32_t i = 0; i < 12; i++) {
        dc_sighting_t g = mk_who(100 + i, -50);
        dc_ingest(&s, &g, 10);
        dc_find(&s, g.id)->scenes_survived = 3;
    }
    dc_ingest_peer(&s, s.dev[0].id, 0, 0, -50, 10);
    dc_score(&s, 20);
    CHECK(dc_report(&s, 20, out, 40) == DC_REPORT_BURST && out[0].from_peer && !out[1].from_peer);
    CHECK(dc_report(&s, 30, out, 40) == 0 && s.unreported == 0);
    for (int i = 0; i < 12; i++) s.dev[i].scenes_survived = 0;
    s.npeer = 0;
    dc_score(&s, 40);
    CHECK(s.unreported == 2);
    s.dev[3].scenes_survived = 3;
    dc_score(&s, 70000);
    CHECK(dc_report(&s, 70000, out, 40) == 1 && dc_report(&s, 70001, out, 40) == 0);

    // One that waits goes and comes: counted once, and not at all once it is reported. Trusted: never counted.
    s.report_left = 0; s.report_ms = 70001;
    dc_dev_t *w = &s.dev[11], *own = &s.dev[4];
    s.unreported = 0; w->missed = false;
    own->scenes_survived = w->scenes_survived = 3;
    for (int i = 0; i < 3; i++) {
        w->rssi_ewma = -50; dc_score(&s, 70010);
        w->rssi_ewma = -90; dc_score(&s, 70020);
    }
    CHECK(s.unreported == 1);
    CHECK(dc_allow(&s, own->id, true) == DC_ALLOW_SESSION);
    dc_score(&s, 70030);
    CHECK(s.unreported == 1);
    w->rssi_ewma = -50;
    dc_score(&s, 200000);
    CHECK(dc_report(&s, 200000, out, 40) == 1 && s.unreported == 0);
}

// Addresses sent to keep a follower out of the log. `fake`: that many tracker addresses at a time, each new after
// 20 s. `fixed`: that many whose level goes up and down. The longest wait from flagged to reported, in seconds.
static int report_wait(uint32_t seed, uint32_t fake, uint32_t fixed) {
    static dc_state_t s; dc_init(&s);
    uint32_t x = seed, who = 1000;
    int flagged = 0;
    const dc_sighting_t f = mk_who(CROWD_FOLLOWER, 0);
    for (int sec = 1; sec <= 900; sec++) {
        uint32_t t = (uint32_t)sec * 1000u;
        for (uint32_t k = 0; k < fake; k++) {
            if (rnd(&x) % 100 >= 30) continue;
            dc_sighting_t g = mk_who(100000 + ((uint32_t)sec + k) / 20 * fake + k, -50);
            g.tracker_kind = DC_TRK_TILE;
            dc_ingest(&s, &g, t);
        }
        for (uint32_t k = 0; k < fixed; k++) {
            if (rnd(&x) % 100 < 80) crowd_hears(&s, 100 + k, ((uint32_t)sec + k) / 10 % 2 ? -50 : -95, t);
        }
        for (int k = 0; k < 4; k++) crowd_hears(&s, who++, -50, t + 100);
        if (sec > 300 && rnd(&x) % 100 < 30) crowd_hears(&s, CROWD_FOLLOWER, -55, t + 200);
        dc_score(&s, t + 300);
        const dc_dev_t *d = dc_find(&s, f.id);
        if (!flagged && d && (d->flags & DC_F_THREAT)) flagged = sec;
        dc_threat_t out[DC_REPORT_BURST];
        int n = dc_report(&s, t + 300, out, DC_REPORT_BURST);
        for (int i = 0; i < n; i++) if (memcmp(out[i].id, f.id, 6) == 0) return sec - flagged;
    }
    return 9999;
}

static void test_nobody_keeps_a_follower_unreported(void) {
    static const uint32_t with[][2] = {{20, 0}, {60, 0}, {400, 0}, {0, 8}, {0, 25}};
    for (int c = 0; c < 5; c++) {
        int worst = 0;
        for (uint32_t seed = 1; seed <= 20; seed++) {
            int w = report_wait(seed, with[c][0], with[c][1]);
            if (w > worst) worst = w;
        }
        printf("%3u faked trackers, %2u fixed: follower reported after at most %d s\n", with[c][0], with[c][1], worst);
        CHECK(worst <= 30);
    }
}

int main(void) {
    test_a_learning_window_stands_still();
    test_full_table_across_the_wrap();
    test_full_table_after_a_month();
    test_undo_keeps_flag_down_a_chain();
    test_two_undos_do_not_subtract_twice();
    test_ingest_adds_and_updates();
    test_scene_survival();
    test_scoring();
    test_safe_window_autolearn();
    test_radar_and_allowlist();
    test_kind_baseline_owner_aware();
    test_kind_survives_mac_rotation();
    test_own_tracker_not_flagged_after_rotation();
    test_safe_window_wraparound();
    test_peer_corroboration();
    test_separated_tracker_flags_despite_baseline();
    test_nonseparated_at_baseline_not_flagged();
    test_macro_move_hint_forces_scene_change();
    test_place();
    test_reasons();
    test_cfo_relinks_rotated_mac();
    test_cfo_frame_finds_ble_device();
    test_learning_window_storage();
    test_user_trust_on_full_list();
    test_rotating_trust_is_session_only();
    test_untrust_clears_flag_and_entry();
    test_allow_load();
    test_expired_window_stays_closed();
    test_untrust_survives_open_window();
    test_learning_replaces_absent_learned_entries();
    test_link_gate();
    test_cfo_fusion();
    test_link_moves_user_decision();
    test_superseded_record();
    test_link_needs_same_kind();
    test_trust_needs_a_quick_change_of_a_changing_address();
    test_ambiguity_on_both_sides();
    test_noisy_reading_does_not_link();
    test_revival_takes_the_link_back();
    test_undo_in_a_full_table();
    test_cfo_report_is_hearing();
    test_undo_keeps_duration_and_suspicion();
    test_decision_follows_the_successor();
    test_trust_tap_never_travels();
    test_trusted_history_does_not_accuse();
    test_undo_is_exact();
    test_follower_stays_flagged_through_rotation();
    test_trusted_phone_rotating_never_flagged();
    test_cfo_shift_on_recalibration();
    test_link_monte_carlo();
    test_what_a_full_table_keeps();
    test_radar_shows_what_counts();
    test_every_follower_is_reported();
    test_nobody_keeps_a_follower_unreported();
    test_flood_does_not_hide_a_follower();
    test_follower_in_a_crowd();
    if (g_fail) { printf("%d CHECK(s) FAILED\n", g_fail); return 1; }
    printf("OK\n"); return 0;
}
