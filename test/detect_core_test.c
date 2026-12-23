#include "detect_core.h"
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

// The S3 sends AA:BB:.. and the C6 sniffer stores NimBLE order: a CFO report must find that device.
static void test_cfo_frame_finds_ble_device(void) {
    dc_state_t s; dc_init(&s);
    dc_sighting_t sg = mk(0, -55, DC_RADIO_BLE);
    static const uint8_t nimble[6] = { 0x66, 0x55, 0x44, 0x33, 0x22, 0xc1 };
    memcpy(sg.id, nimble, 6);
    dc_ingest(&s, &sg, 1000);

    sentinel_msg_t m;
    CHECK(sentinel_parse_line("CFO,0,c1:22:33:44:55:66,-9000,-60,37,80", &m));
    uint8_t id[6];
    sentinel_cfo_id(&m.d.cfo, id);
    dc_ingest_cfo(&s, (dc_radio_t)m.d.cfo.radio, id, m.d.cfo.cfo_hz, m.d.cfo.sigma_hz, 1100);
    CHECK(dc_find(&s, nimble)->has_cfo);
    CHECK(dc_find(&s, nimble)->cfo_hz == -9000);

    // Wi-Fi ids are already in frame order
    CHECK(sentinel_parse_line("CFO,1,c1:22:33:44:55:66,0,-60,6,80", &m));
    sentinel_cfo_id(&m.d.cfo, id);
    CHECK(id[0] == 0xc1 && id[5] == 0x66);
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
    CHECK(!dev(&s, 1)->in_curr_scene && !dev(&s, 1)->in_prev_scene);
    dc_ingest_peer(&s, a.id, DC_TRK_NONE, 0, -55, 20000);
    dc_score(&s, 20000);
    CHECK(!(dev(&s, 1)->flags & DC_F_THREAT));
    CHECK(heard(&s, 3, -1000, 40000));                   // links to 2 alone: 1 is out

    // evicted before an older record
    dc_init(&s);
    dc_sighting_t first = mk(100, -55, DC_RADIO_WIFI);
    dc_ingest(&s, &first, 500);
    heard(&s, 1, -1000, 1000);
    heard(&s, 2, -1000, 20000);
    for (uint8_t i = 0; s.ndev < DC_MAX_DEVICES; i++) {
        dc_sighting_t c = mk(i, -50, DC_RADIO_WIFI); c.id[1] = 0x77; dc_ingest(&s, &c, 30000);
    }
    dc_sighting_t more = mk(101, -55, DC_RADIO_WIFI);
    dc_ingest(&s, &more, 31000);
    CHECK(!dev(&s, 1));
    CHECK(dc_find(&s, first.id) != NULL);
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
    CHECK(dev(s, 2)->scenes_survived == 2 && dev(s, 2)->first_seen_ms == 1000);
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
    dev(&s, 2)->scenes_survived++;                        // its own, since the link
    dc_ingest(&s, &a, 25000);
    CHECK(!dev(&s, 1)->superseded && (dev(&s, 1)->flags & both) == both);
    CHECK(dev(&s, 1)->scenes_survived == 2 && dev(&s, 1)->in_curr_scene);
    CHECK(!(dev(&s, 2)->flags & both));
    CHECK(dev(&s, 2)->scenes_survived == 1 && dev(&s, 2)->first_seen_ms == 25000);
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
    for (uint8_t i = 0; s.ndev < DC_MAX_DEVICES; i++) {
        dc_sighting_t c = mk(i, -50, DC_RADIO_WIFI); c.id[1] = 0x77; dc_ingest(&s, &c, 30000);
    }
    dev(&s, 2)->flags &= (uint8_t)~DC_F_KEEP;
    dev(&s, 1)->last_seen_ms = 29000;                     // the successor is the one to go
    dev(&s, 1)->flags &= (uint8_t)~DC_F_KEEP;
    dc_dev_t *slot = dev(&s, 2);
    slot->superseded = true;
    dc_sighting_t more = mk(101, -55, DC_RADIO_WIFI);
    dc_ingest(&s, &more, 31000);
    CHECK(!dev(&s, 2) && dc_find(&s, more.id) == slot);
    CHECK(dev(&s, 1)->heir == 0);
}

// Trust that did not move lives only in the superseded record: it is not the first to go.
static void test_unmoved_trust_is_not_evicted(void) {
    static dc_state_t s;
    hand_over(&s, true, 1, 1, 60000);
    for (uint8_t i = 0; i < 2 * DC_MAX_DEVICES; i++) {
        dc_sighting_t c = mk(i, -50, DC_RADIO_WIFI); c.id[1] = 0x77; dc_ingest(&s, &c, 80000u + i);
    }
    CHECK(dev(&s, 1) && (dev(&s, 1)->flags & DC_F_KEEP));
}

static uint32_t rnd(uint32_t *x) { *x ^= *x << 13; *x ^= *x >> 17; *x ^= *x << 5; return *x; }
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
static void link_trials(uint32_t seed, bool normal, bool rotates, int *right, int *wrong) {
    static dc_state_t s;
    *right = *wrong = 0;
    for (int k = 0; k < 2000; k++) {
        dc_init(&s);
        float cfo[7];                                    // [1] the phone, [2..6] strangers
        uint32_t at[7];
        for (int n = 1; n <= 6; n++) {
            cfo[n] = normal ? gauss(&seed, 10000.0f) : uni(&seed) * 96000.0f - 48000.0f;
            at[n]  = 1000u + (uint32_t)(uni(&seed) * 60000.0f);
        }
        heard(&s, 1, noisy(&seed, cfo[1]), 1000);
        dc_allow(&s, b_id(1), true);
        cfo[0] = cfo[1] + gauss(&seed, 80.0f);           // [0] the phone's new address
        at[0]  = 1000u + (uint32_t)(uni(&seed) * 3000.0f);
        for (uint32_t t = 1000; t <= 76000; t += 100)    // present devices stay, one report per 5 s
            for (int n = 0; n <= 6; n++)
                if (n != 1 && (n || rotates) && t >= at[n] && (t - at[n]) % 5000u < 100u)
                    heard(&s, (uint8_t)(n ? n : 7), noisy(&seed, cfo[n]), t);
        bool stranger = false;
        for (int n = 2; n <= 6; n++) stranger |= trusted(&s, b_id((uint8_t)n));
        *wrong += stranger;
        if (rotates) *right += trusted(&s, b_id(7));
    }
}

static void test_link_monte_carlo(void) {
    int none, left_u, left_n, right_u, wrong_u, right_n, wrong_n;
    link_trials(0x12345678u, false, false, &none, &left_u);
    link_trials(0x2468ace1u, true,  false, &none, &left_n);
    link_trials(0x9e3779b9u, false, true,  &right_u, &wrong_u);
    link_trials(0x0badcafeu, true,  true,  &right_n, &wrong_n);
    printf("link Monte Carlo (uniform, normal): phone leaves, stranger trusted %.2f %%, %.2f %%; "
           "phone rotates, trust on it %.2f %%, %.2f %%, on a stranger %.2f %%, %.2f %%\n",
           left_u / 20.0, left_n / 20.0, right_u / 20.0, right_n / 20.0, wrong_u / 20.0, wrong_n / 20.0);
    CHECK(left_u <= 60 && left_n <= 160);
    CHECK(right_u >= 1900 && right_n >= 1800);
    CHECK(wrong_u <= 20 && wrong_n <= 60);
}

int main(void) {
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
    test_unmoved_trust_is_not_evicted();
    test_follower_stays_flagged_through_rotation();
    test_trusted_phone_rotating_never_flagged();
    test_cfo_shift_on_recalibration();
    test_link_monte_carlo();
    if (g_fail) { printf("%d CHECK(s) FAILED\n", g_fail); return 1; }
    printf("OK\n"); return 0;
}
