#include "detect_core.h"
#include "sentinel_proto.h"
#include <stdio.h>
#include <assert.h>
#include <string.h>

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
    CHECK(dc_find(&s, old_dev.id)->scenes_survived == 0);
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
    if (g_fail) { printf("%d CHECK(s) FAILED\n", g_fail); return 1; }
    printf("OK\n"); return 0;
}
