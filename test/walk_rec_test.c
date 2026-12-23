// The walk recording: records survive the file, damage is noticed, no address reaches it, and a replay
// decides what the cores decided on the walk.
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define REPLAY_NO_MAIN
#include "../tools/replay.c"

static const uint8_t SALT[16] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 };

// ------------------------------------------------------------------ the codec

static int one_of_each(walk_rec_t *r)
{
    int n = 0;
    memset(r, 0, 20 * sizeof(*r));
#define NEW(T) (r[n].type = (T), r[n].t_ms = 0xA1B2C3D4u + (uint32_t)n, &r[n++])
    walk_rec_t *p = NEW(WALK_SIGHTING);
    p->d.sight = (dc_sighting_t){ .radio = DC_RADIO_WIFI, .id = { 9, 8, 7, 6, 5, 4 }, .rssi = -77, .channel = 11,
                                  .fp = 0xBEEF, .tracker_kind = DC_TRK_TILE, .separated = 1, .rotating = 1 };
    p = NEW(WALK_PEER);
    p->d.sight = (dc_sighting_t){ .id = { 1, 2, 3, 4, 5, 6 }, .rssi = -50, .fp = 0x1234,
                                  .tracker_kind = DC_TRK_SAMSUNG };
    p = NEW(WALK_CFO);
    p->d.cfo.radio = 1; memcpy(p->d.cfo.id, "abcdef", 6); p->d.cfo.cfo_hz = -123456; p->d.cfo.sigma_hz = 40000;
    p = NEW(WALK_CELL);
    p->d.cell = (sentinel_cell_t){ 18350, 3, 503, 22601, 65000, 0xFFFFFFF0u, -950, -35, 20 };
    p = NEW(WALK_SCAN_END);
    p->d.scan = (sentinel_scan_end_t){ 300, 65535, true };
    p = NEW(WALK_JAM);
    p->d.jam.kind = WALK_JAM_C6; p->d.jam.tick = true;
    p->d.jam.wifi = (jam_wifi_sample_t){ 5000, 300, 13, true, true };
    p->d.jam.ed = (jam_ed_sample_t){ 26, -101, 1, 40000, 3 };
    p = NEW(WALK_JAM);
    p->d.jam.kind = WALK_JAM_SWEEP;
    p->d.jam.sdr = (jam_sdr_sample_t){ 2440, -30, -91, true };
    NEW(WALK_SCENE);
    NEW(WALK_MOVE);
    p = NEW(WALK_SHIFT);
    p->d.shift_ppb = -4000;
    p = NEW(WALK_LTE);
    p->d.lte.op = WALK_LTE_START; p->d.lte.flags = 7; p->d.lte.left_ms = 170000; p->d.lte.max_ms = 3500000;
    p = NEW(WALK_START_DET);
    p->d.det.safe_left_ms = 60000; p->d.det.scene_age_ms = 44000; p->d.det.safe_keep = 1;
    for (int k = 0; k < DC_TRK_COUNT; k++) p->d.det.baseline[k] = (uint8_t)(k + 1);
    p = NEW(WALK_TRUST);
    memcpy(p->d.trust.id, "ghijkl", 6); p->d.trust.flags = DC_F_DENY; p->d.trust.user = 1; p->d.trust.stored = 1;
    p = NEW(WALK_START_JAM);
    p->d.jstart.learning = p->d.jstart.sdr_set = p->d.jstart.abnormal = true;
    p->d.jstart.left_ms = 1000; p->d.jstart.base_frames = 90000; p->d.jstart.base_secs = 180;
    p->d.jstart.usual = 11.25f; p->d.jstart.sdr_floor = -92;
    for (int k = 0; k < JAM_WIFI_CHANS; k++) { p->d.jstart.good_set[k] = k & 1; p->d.jstart.good_base[k] = (uint16_t)(300 + k); }
    for (int k = 0; k < JAM_ED_CHANS; k++) { p->d.jstart.ed_set[k] = !(k & 1); p->d.jstart.ed_base[k] = (int8_t)(-100 + k); }
    p = NEW(WALK_BASE);
    p->d.base.suspect = 1;
    p->d.base.rec = (lte_baseline_rec_t){ .band = 7, .pci = 100, .tac = 4321, .plmn = 22610, .cell_id = 0x01020304,
                                          .sig_x10 = -870, .mhz_x10 = 26550 };
#undef NEW
    return n;
}

static void test_codec(void)
{
    static walk_rec_t r[20];
    int n = one_of_each(r);
    for (int i = 0; i < n; i++) {
        uint8_t buf[WALK_REC_MAX];
        size_t len = walk_encode(&r[i], buf, sizeof(buf));
        assert(len > 0 && len <= WALK_REC_MAX);
        assert(walk_encode(&r[i], buf, len - 1) == 0);
        walk_rec_t out;
        assert(walk_decode(buf, len, &out) == (int)len);
        assert(!memcmp(&out, &r[i], sizeof(out)));
        for (size_t cut = 0; cut < len; cut++) assert(walk_decode(buf, cut, &out) == 0);
        for (size_t bit = 0; bit < len * 8; bit++) {
            buf[bit / 8] ^= (uint8_t)(1u << (bit % 8));
            assert(walk_decode(buf, len, &out) <= 0);
            buf[bit / 8] ^= (uint8_t)(1u << (bit % 8));
        }
    }
    walk_rec_t bad = { .type = 99 };
    uint8_t buf[WALK_REC_MAX];
    assert(walk_encode(&bad, buf, sizeof(buf)) == 0);
}

static void test_thin(void)
{
    static walk_thin_t w;
    dc_sighting_t s = { .id = { 1 }, .rssi = -60 };
    assert(walk_thin_keep(&w, &s, 1000));
    assert(!walk_thin_keep(&w, &s, 1000 + 4999));
    assert(walk_thin_keep(&w, &s, 1000 + 5000));
    s.rssi = -65;
    assert(!walk_thin_keep(&w, &s, 6100));
    s.rssi = -66;
    assert(walk_thin_keep(&w, &s, 6100));       // moved 6 dB
    s.rssi = -72;
    assert(walk_thin_keep(&w, &s, 6200));
    s.rssi = -70;
    assert(walk_thin_keep(&w, &s, 6300));       // came close: the core counts that
    assert(!walk_thin_keep(&w, &s, 6400));
    // A full table gives up the address kept longest ago, and every new address is kept.
    for (int i = 2; i < 200; i++) {
        s.id[0] = (uint8_t)i;
        assert(walk_thin_keep(&w, &s, 7000 + (uint32_t)i));
    }
    assert(w.n == 128);
}

static void test_hash(void)
{
    uint8_t other[16], a[6], b[6], c[6], id[6] = { 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF };
    memcpy(other, SALT, 16);
    other[15] ^= 1;
    walk_hash_id(SALT, id, a);
    walk_hash_id(SALT, id, b);
    walk_hash_id(other, id, c);
    assert(!memcmp(a, b, 6) && memcmp(a, c, 6) && memcmp(a, id, 6));
    id[0] ^= 1;
    walk_hash_id(SALT, id, b);
    assert(memcmp(a, b, 6));
}

// ------------------------------------------------------------- a walk, twice

// The device: the cores fed directly, and the same input packed into a file as walk_store does.
static dc_state_t  det;
static jam_state_t jam;
static lte_state_t lte;
static walk_pack_t pack;
static uint8_t     file[1 << 20];
static size_t      file_len;
static bool        recording;

#define MAX_EV 400
static replay_ev_t direct[MAX_EV], replayed[MAX_EV];
static int ndirect, nreplayed;

static void put(const walk_rec_t *r)
{
    if (!recording) return;
    assert(file_len + WALK_REC_MAX <= sizeof(file));
    file_len += walk_pack(&pack, r, file + file_len, sizeof(file) - file_len);
}

static void event(uint8_t type, uint32_t t, const uint8_t *id, const uint8_t *old, int a, int b, int c)
{
    assert(ndirect < MAX_EV);
    replay_ev_t *e = &direct[ndirect++];
    memset(e, 0, sizeof(*e));
    e->type = type; e->t_ms = t; e->a = a; e->b = b; e->c = c;
    if (id) walk_hash_id(SALT, id, e->id);
    if (old) walk_hash_id(SALT, old, e->old);
}

// What the detector task does after an input, and what changed by it.
static void dev_judge(uint32_t t)
{
    static uint8_t was[DC_MAX_DEVICES][6];
    static dc_threat_t th[DC_MAX_DEVICES];
    static int nwas;
    static bool kind_was[DC_TRK_COUNT];
    if (!t) { nwas = 0; memset(kind_was, 0, sizeof(kind_was)); return; }
    dc_score(&det, t);
    int n = dc_threats(&det, th, DC_MAX_DEVICES);
    for (int i = 0; i < n; i++) {
        int j = 0;
        while (j < nwas && memcmp(was[j], th[i].id, 6)) j++;
        if (j == nwas) event(RP_FOLLOWER, t, th[i].id, NULL, th[i].radio, th[i].tracker_kind, 0);
    }
    for (int j = 0; j < nwas; j++) {
        int i = 0;
        while (i < n && memcmp(was[j], th[i].id, 6)) i++;
        if (i == n) event(RP_FOLLOWER_END, t, was[j], NULL, 0, 0, 0);
    }
    for (int i = 0; i < n; i++) memcpy(was[i], th[i].id, 6);
    nwas = n;
    dc_kind_alert_t ka[DC_TRK_COUNT];
    int nk = dc_kind_alerts(&det, ka, DC_TRK_COUNT);
    bool now[DC_TRK_COUNT] = { false };
    for (int i = 0; i < nk; i++) {
        now[ka[i].kind] = true;
        if (!kind_was[ka[i].kind]) event(RP_KIND, t, NULL, NULL, ka[i].kind, ka[i].present, ka[i].baseline);
    }
    for (int k = 1; k < DC_TRK_COUNT; k++) {
        if (kind_was[k] && !now[k]) event(RP_KIND_END, t, NULL, NULL, k, 0, 0);
        kind_was[k] = now[k];
    }
}

static void sight(uint32_t t, uint32_t who, int rssi, uint8_t tracker, uint8_t rotating)
{
    dc_sighting_t s = { .radio = DC_RADIO_BLE, .rssi = (int8_t)rssi, .channel = 37, .tracker_kind = tracker,
                        .separated = 0, .rotating = rotating, .fp = (uint16_t)(who * 7 + 1) };
    memcpy(s.id, &who, 4);
    s.id[4] = 0x5A; s.id[5] = 0xC3;
    dc_ingest(&det, &s, t);
    put(&(walk_rec_t){ .type = WALK_SIGHTING, .t_ms = t, .d.sight = s });
    if (dc_due_scene(&det, t)) {
        dc_scene_tick(&det, t);
        put(&(walk_rec_t){ .type = WALK_SCENE, .t_ms = t });
    }
    dev_judge(t);
}

static void id_of(uint32_t who, uint8_t id[6])
{
    memcpy(id, &who, 4);
    id[4] = 0x5A; id[5] = 0xC3;
}

static void dev_cfo(uint32_t t, uint32_t who, int32_t hz)
{
    walk_rec_t r = { .type = WALK_CFO, .t_ms = t, .d.cfo = { .radio = DC_RADIO_BLE, .cfo_hz = hz, .sigma_hz = 60 } };
    id_of(who, r.d.cfo.id);
    bool linked = dc_ingest_cfo(&det, DC_RADIO_BLE, r.d.cfo.id, hz, 60, t);
    put(&r);
    if (linked) {
        dc_dev_t *d = dc_find(&det, r.d.cfo.id);
        for (int i = 0; i < det.ndev; i++) {
            if (det.dev[i].heir == d - det.dev + 1) event(RP_CFO_LINK, t, d->id, det.dev[i].id, 0, 0, 0);
        }
    }
    dev_judge(t);
}

static void cell(uint32_t t, int pci, uint32_t id, int sig, uint16_t tac)
{
    sentinel_cell_t c = { .mhz_x10 = (uint16_t)(18000 + pci), .band = 3, .pci = (uint16_t)pci, .plmn = 22601,
                          .tac = tac, .cell_id = id, .sig_db_x10 = (int16_t)sig, .snr_db_x10 = 100, .width_mhz = 20 };
    lte_ingest_cell(&lte, &c, t);
    put(&(walk_rec_t){ .type = WALK_CELL, .t_ms = t, .d.cell = c });
}

static void scan_end(uint32_t t, int ncells, uint16_t progress)
{
    lte_scan_progress(&lte, progress);
    uint8_t newly = lte_on_scan_end(&lte, (uint16_t)ncells, t);
    bool moved = lte_take_macro_move(&lte);
    put(&(walk_rec_t){ .type = WALK_SCAN_END, .t_ms = t, .d.scan = { (uint16_t)ncells, progress, true } });
    if (moved) event(RP_LTE_MOVE, t, NULL, NULL, 0, 0, 0);
    if (newly) event(RP_LTE, t, NULL, NULL, lte.top_anom.band, lte.top_anom.pci, newly);
    if (moved) {
        dc_hint_macro_move(&det);
        put(&(walk_rec_t){ .type = WALK_MOVE, .t_ms = t });
        event(RP_MOVE, t, NULL, NULL, 0, 0, 0);
    }
}

static void jam_second(uint32_t t, int good, int deauth, int energy)
{
    static bool was;
    static uint8_t band;
    static uint16_t secs;
    if (!t) { was = false; return; }
    jam_wifi_sample_t w = { .good_frames = (uint16_t)good, .deauth_frames = (uint16_t)deauth, .channel = 6,
                            .sniffing = true };
    jam_ed_sample_t e = { .channel = 15, .energy = (int8_t)energy, .ed_valid = 1, .cca_busy = 2 };
    jam_feed_wifi(&jam, &w, t);
    jam_feed_ed(&jam, &e, t);
    jam_tick(&jam, t);
    put(&(walk_rec_t){ .type = WALK_JAM, .t_ms = t, .d.jam = { .kind = WALK_JAM_C6, .tick = true, .wifi = w, .ed = e } });
    jam_status_t st;
    jam_get_status(&jam, &st);
    if (st.jammed) { band = st.band; secs = st.duration_s; }
    if (st.jammed && !was) event(RP_JAM, t, NULL, NULL, st.band, 0, 0);
    if (!st.jammed && was) event(RP_JAM_END, t, NULL, NULL, band, secs, 0);
    was = st.jammed;
}

static void sweep(uint32_t t, int floor)
{
    jam_sdr_sample_t r = { .center_mhz = 2440, .peak_dbm = (int8_t)(floor + 8), .floor_dbm = (int8_t)floor,
                           .valid = true };
    jam_feed_sdr(&jam, &r, t);
    put(&(walk_rec_t){ .type = WALK_JAM, .t_ms = t, .d.jam = { .kind = WALK_JAM_SWEEP, .sdr = r } });
}

#define FOLLOWER 1000u
#define PHONE    1001u   // trusted until restart before the recording began
#define KEYS     1002u   // on the stored trust list
#define ROTATED  1003u   // the follower's next address
#define TAG      1004u
#define NEIGHBOUR 1005u  // there from the start: learned in the window that was still open

// The state every walk starts from: a trust list, an open learning window, a learned radio level and a
// stored tower baseline.
#define T0 600000u
static void boot(void)
{
    recording = false;
    file_len = WALK_HEADER_LEN;
    memcpy(file, WALK_MAGIC "\0\0\0\0", WALK_HEADER_LEN);
    walk_pack_init(&pack, SALT);
    ndirect = 0;
    dev_judge(0);
    jam_second(0, 0, 0, 0);

    dc_init(&det);
    det.scene_started_ms = T0 - 10000;
    uint8_t id[6];
    id_of(KEYS, id);
    memcpy(det.allow[0].id, id, 6);
    det.allow[0].user = 1;
    det.nallow = 1;
    dc_sighting_t s = { .rssi = -50, .rotating = 1 };
    id_of(PHONE, s.id);
    dc_ingest(&det, &s, T0 - 5000);
    assert(dc_allow(&det, s.id, true) == DC_ALLOW_SESSION);
    dc_begin_safe(&det, T0 - 1000, 61000, false);

    jam_init(&jam);
    jam_begin_safe(&jam, T0 - 200000, 180000);
    for (uint32_t t = T0 - 200000; t < T0; t += 1000) {
        // A busy moment while learning: its ceiling keeps a later burst from counting as a flood.
        jam_wifi_sample_t w = { .good_frames = t == T0 - 100000 ? 60 : 12, .channel = 6, .sniffing = true };
        jam_ed_sample_t e = { .channel = 15, .energy = -100, .ed_valid = 1 };
        jam_feed_wifi(&jam, &w, t);
        jam_feed_ed(&jam, &e, t);
        jam_tick(&jam, t);
    }

    lte_init(&lte);
    lte_baseline_rec_t base[3] = {
        { .band = 3, .pci = 10, .tac = 7, .plmn = 22601, .cell_id = 110, .sig_x10 = -900, .mhz_x10 = 18010 },
        { .band = 3, .pci = 11, .tac = 7, .plmn = 22601, .cell_id = 111, .sig_x10 = -920, .mhz_x10 = 18011 },
        { .band = 3, .pci = 12, .tac = 7, .plmn = 22601, .cell_id = 112, .sig_x10 = -940, .mhz_x10 = 18012 },
    };
    lte_import_baseline(&lte, base, 3, T0 - 100000);

    recording = true;
    walk_snapshot_det(&det, T0, put);
    walk_snapshot_jam(&jam, T0, put);
    walk_snapshot_lte(&lte, T0, put);
}

// Minutes of walking among strangers who change all the time. `more`: every other thing the cores are fed.
static void walk(uint32_t minutes, bool more)
{
    for (uint32_t sec = 1; sec <= minutes * 60; sec++) {
        uint32_t t = T0 + sec * 1000u;
        bool attacked = more && sec >= 400 && sec < 460;      // a deauth storm
        bool jammed = more && sec >= 900 && sec < 990;        // energy, and nothing decodes
        if (more && sec % 3 == 0) sweep(t, jammed ? -55 : -92);
        bool busy = more && sec >= 250 && sec < 280;          // below the learned ceiling times four
        jam_second(t, jammed ? 0 : busy ? 200 : 12, attacked ? 50 : 0, jammed ? -60 : -100);
        if (more && sec % 30 == 0) {
            bool away = sec >= 600;                           // other towers: we left
            int first = away ? 40 : 10;
            int n = 3;
            for (int i = 0; i < 3; i++) cell(t, first + i, (uint32_t)(100 + first + i), -900 - 20 * i, away ? 9 : 7);
            // At home, with the stored towers, a strong new one is judged at once.
            if (sec >= 150 && sec <= 210) { cell(t, 77, 777, -600, 7); n++; }
            if (sec >= 1080) { cell(t, 99, 999, -600, 4444); n++; }   // strong, on a TAC of its own
            scan_end(t, n, (uint16_t)(sec / 30 * 2));
        }
        // Five strangers at a time, each for 20 s.
        for (uint32_t k = 0; k < 5; k++) {
            uint32_t who = 2000 + (sec + k * 4) / 20 * 5 + k;
            sight(t + 1 + k, who, -60 - (int)k, DC_TRK_NONE, 1);
        }
        sight(t + 5, NEIGHBOUR, -64, DC_TRK_NONE, 0);
        if (sec > 90) {                                       // trusted by the list alone
            sight(t + 7, PHONE, -52, DC_TRK_NONE, 1);
            sight(t + 8, KEYS, -55, DC_TRK_NONE, 0);
        }
        uint32_t who = more && sec >= 700 ? ROTATED : FOLLOWER;
        if (sec <= 90) continue;                              // it turns up after the learning window
        if (more && sec == 700) continue;                     // heard by nobody while it changes
        sight(t + 9, who, -58, DC_TRK_NONE, 1);
        // The S3 changes its crystal correction just before the address changes: the link needs the shift.
        if (more && sec == 697) {
            dc_shift_cfo(&det, 1000);
            put(&(walk_rec_t){ .type = WALK_SHIFT, .t_ms = t + 10, .d.shift_ppb = 1000 });
        }
        if (more && sec % 5 == 0) dev_cfo(t + 10, who, sec > 697 ? 14440 : 12000);
        if (more && sec > 120) sight(t + 11, TAG, -63, DC_TRK_APPLE_FINDMY, 1);
        if (more && sec == 1150) {
            uint8_t id[6];
            id_of(PHONE + 500, id);
            sight(t + 12, PHONE + 500, -65, DC_TRK_NONE, 1);
            dc_ingest_peer(&det, id, DC_TRK_NONE, 0, -60, t + 13);
            put(&(walk_rec_t){ .type = WALK_PEER, .t_ms = t + 13,
                               .d.sight = { .id = { id[0], id[1], id[2], id[3], id[4], id[5] }, .rssi = -60 } });
            dev_judge(t + 13);
        }
    }
}

static void sink(void *ctx, const replay_ev_t *e)
{
    (void)ctx;
    assert(nreplayed < MAX_EV);
    replayed[nreplayed++] = *e;
}

static replay_sum_t replay(size_t n, const replay_opt_t *opt)
{
    replay_sum_t sum;
    nreplayed = 0;
    assert(replay_run(file, n, opt, sink, NULL, &sum));
    return sum;
}

static int count(const replay_ev_t *e, int n, int type)
{
    int k = 0;
    for (int i = 0; i < n; i++) k += e[i].type == type;
    return k;
}

static void same_events(void)
{
    for (int i = 0; i < ndirect || i < nreplayed; i++) {
        bool same = i < ndirect && i < nreplayed && !memcmp(&direct[i], &replayed[i], sizeof(direct[i]));
        if (!same) {
            fprintf(stderr, "event %d: device type %d at %u, replay type %d at %u\n", i,
                    i < ndirect ? direct[i].type : 0, i < ndirect ? (unsigned)direct[i].t_ms : 0,
                    i < nreplayed ? replayed[i].type : 0, i < nreplayed ? (unsigned)replayed[i].t_ms : 0);
        }
        assert(same);
    }
}

static bool in_file(const uint8_t id[6])
{
    for (size_t i = 0; i + 6 <= file_len; i++) if (!memcmp(file + i, id, 6)) return true;
    return false;
}

static void test_walk(void)
{
    boot();
    walk(20, false);
    replay_sum_t sum = replay(file_len, &(replay_opt_t){ 0 });
    assert(!sum.cut && !sum.damaged && sum.used == file_len);
    assert(count(replayed, nreplayed, RP_FOLLOWER) == 1);
    uint8_t id[6], h[6];
    id_of(FOLLOWER, id);
    walk_hash_id(SALT, id, h);
    assert(replayed[0].type == RP_FOLLOWER && !memcmp(replayed[0].id, h, 6));
    same_events();
    assert(sum.alert_ms > 10 * 60000u && sum.duration_ms > 19 * 60000u && sum.addresses > 100);
    for (uint32_t who = FOLLOWER; who <= NEIGHBOUR; who++) { id_of(who, id); assert(!in_file(id)); }
    for (uint32_t who = 2000; who < 2320; who++) { id_of(who, id); assert(!in_file(id)); }

    // Cut by an empty battery, anywhere: it replays up to the last whole record.
    sum = replay(file_len / 2, &(replay_opt_t){ 0 });
    assert(!sum.damaged && sum.records > 0 && sum.used <= file_len / 2);
    for (size_t n = WALK_HEADER_LEN; n < 400; n++) {
        sum = replay(n, &(replay_opt_t){ 0 });
        assert(!sum.damaged && sum.cut == (sum.used != n));
    }
    replay_sum_t none;
    assert(replay_run(file, 3, &(replay_opt_t){ 0 }, sink, NULL, &none) && none.cut);
    assert(!replay_run((const uint8_t *)"nonsense", 8, &(replay_opt_t){ 0 }, sink, NULL, &none));
    file[file_len / 2] ^= 0x10;
    sum = replay(file_len, &(replay_opt_t){ 0 });
    assert(sum.damaged || sum.cut);
    file[file_len / 2] ^= 0x10;

    // Other parameters give other decisions.
    replay(file_len, &(replay_opt_t){ .persist = 60 });
    assert(count(replayed, nreplayed, RP_FOLLOWER) == 0);
    replay(file_len, &(replay_opt_t){ .close_dbm = -40 });
    assert(count(replayed, nreplayed, RP_FOLLOWER) == 0);
    replay(file_len, &(replay_opt_t){ .scene_ms = 600000 });
    assert(count(replayed, nreplayed, RP_FOLLOWER) == 0);
    replay(file_len, &(replay_opt_t){ .scene_ms = 30000 });
    assert(count(replayed, nreplayed, RP_FOLLOWER) >= 1);
}

static void test_everything(void)
{
    boot();
    walk(20, true);
    replay(file_len, &(replay_opt_t){ 0 });
    same_events();
    static const int want[] = { RP_FOLLOWER, RP_FOLLOWER_END, RP_KIND, RP_CFO_LINK, RP_MOVE, RP_LTE_MOVE, RP_LTE,
                                RP_JAM, RP_JAM_END };
    for (size_t i = 0; i < sizeof(want) / sizeof(want[0]); i++) assert(count(direct, ndirect, want[i]) > 0);
    assert(count(direct, ndirect, RP_JAM) == 2);
}

int main(void)
{
    test_codec();
    test_thin();
    test_hash();
    test_walk();
    test_everything();
    printf("OK\n");
    return 0;
}
