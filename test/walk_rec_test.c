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

#define BASE 0xA1B2C3D0u

static int one_of_each(walk_rec_t *r)
{
    int n = 0;
    memset(r, 0, 24 * sizeof(*r));
#define NEW(T) (r[n].type = (T), r[n].t_ms = BASE - 20000 + (uint32_t)n * 2000, &r[n++])
    walk_rec_t *p = NEW(WALK_SIGHTING);
    p->num = 511;
    p->d.sight = (dc_sighting_t){ .radio = DC_RADIO_WIFI, .id = { 9, 8, 7, 6, 5, 4 }, .rssi = -77, .channel = 11,
                                  .fp = 0xBEEF, .tracker_kind = DC_TRK_TILE, .separated = 1, .rotating = 1 };
    p = NEW(WALK_PEER);
    p->d.sight = (dc_sighting_t){ .id = { 1, 2, 3, 4, 5, 6 }, .rssi = -50, .fp = 0x1234,
                                  .tracker_kind = DC_TRK_SAMSUNG };
    p = NEW(WALK_CFO);
    p->num = 7; p->d.cfo.cfo_hz = -123456; p->d.cfo.sigma_hz = 40000;
    p = NEW(WALK_LINK);
    p->num = 300; p->d.cfo.cfo_hz = 8000000; p->d.cfo.sigma_hz = 40; p->d.cfo.linked = true;
    p = NEW(WALK_SEEN);
    p->num = 44; p->d.sight.rssi = -81;
    p = NEW(WALK_SEEN + 1);
    p->num = 256 + 44; p->d.sight.rssi = -81;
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
    p = NEW(WALK_JAM_DIFF);
    p->d.jam.mask = 1 | 8 | 32; p->d.jam.tick = true; p->d.jam.wifi.good_frames = 9;
    p->d.jam.wifi.sniffing = true; p->d.jam.ed.energy = -55; p->d.jam.ed.ed_valid = 1;
    p = NEW(WALK_SCENE);
    p->d.place = PLACE_NEW;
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
    p = NEW(WALK_BLOCK);
    p->d.seq = 65535;
    NEW(WALK_TIME);
#undef NEW
    return n;
}

static void test_codec(void)
{
    static walk_rec_t r[24];
    int n = one_of_each(r);
    for (int i = 0; i < n; i++) {
        uint8_t buf[WALK_REC_MAX];
        size_t len = walk_encode(&r[i], BASE, buf, sizeof(buf));
        assert(len > 0 && len <= WALK_REC_MAX);
        assert(walk_encode(&r[i], BASE, buf, len - 1) == 0);
        walk_rec_t out;
        assert(walk_decode(buf, len, BASE, &out) == (int)len);
        assert(!memcmp(&out, &r[i], sizeof(out)));
        for (size_t cut = 0; cut < len; cut++) assert(walk_decode(buf, cut, BASE, &out) == 0);
        for (size_t bit = 0; bit < len * 8; bit++) {
            buf[bit / 8] ^= (uint8_t)(1u << (bit % 8));
            assert(walk_decode(buf, len, BASE, &out) <= 0);
            buf[bit / 8] ^= (uint8_t)(1u << (bit % 8));
        }
    }
    walk_rec_t bad = { .type = 99 }, far = { .type = WALK_SCENE, .t_ms = BASE + 40000 };
    uint8_t buf[WALK_REC_MAX];
    assert(walk_encode(&bad, BASE, buf, sizeof(buf)) == 0);
    assert(walk_encode(&far, BASE, buf, sizeof(buf)) == 0);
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

// ------------------------------------------------------------- what the walk store does with the packer

static walk_pack_t pack;
static walk_slot_t slots[WALK_SLOTS_MAX];
static uint8_t     block[2][WALK_BLOCK_LEN];
static uint8_t     file[1 << 21];
static size_t      file_len;
static bool        busy;         // the writer has not finished the block before

static uint8_t *next_block(void *ctx, uint8_t *full)
{
    (void)ctx;
    if (busy) return NULL;
    assert(file_len + WALK_BLOCK_LEN <= sizeof(file));
    memcpy(file + file_len, full, WALK_BLOCK_LEN);
    file_len += WALK_BLOCK_LEN;
    return full == block[0] ? block[1] : block[0];
}

static void rec_open(int nslots)
{
    file_len = WALK_HEADER_LEN;
    memcpy(file, WALK_MAGIC "\0\0\0\0", WALK_HEADER_LEN);
    busy = false;
    walk_pack_init(&pack, SALT, slots, nslots, block[0], next_block, NULL);
}

static void rec_close(void)
{
    busy = false;
    walk_pack_stop(&pack);
    memcpy(file + file_len, pack.block, pack.fill);
    file_len += pack.fill;
}

static walk_read_t rd;

static void pack_one(uint32_t t, uint32_t who, int rssi, uint8_t tracker, uint8_t separated)
{
    walk_rec_t r = { .type = WALK_SIGHTING, .t_ms = t,
                     .d.sight = { .rssi = (int8_t)rssi, .tracker_kind = tracker, .separated = separated } };
    memcpy(r.d.sight.id, &who, 4);
    walk_pack(&pack, &r);
}

// The stored sightings of the file: how long after t0 each happened.
static int stored(uint32_t t0, uint32_t *at, int *rssi, int max)
{
    walk_rec_t r;
    int n = 0;
    assert(walk_read_init(&rd, file, file_len));
    while (walk_read_next(&rd, &r)) {
        if (r.type != WALK_SIGHTING) continue;
        assert(n < max);
        at[n] = r.t_ms - t0;
        rssi[n++] = r.d.sight.rssi;
    }
    assert(!rd.damaged && !rd.cut && !rd.skipped);
    return n;
}

static void test_thin(void)
{
    uint32_t at[32];
    int rssi[32];
    const uint32_t t = 100000;

    rec_open(8);
    pack_one(t, 1, -60, 0, 0);
    pack_one(t + 8999, 1, -60, 0, 0);        // within 9 s of the one stored
    pack_one(t + 9000, 1, -60, 0, 0);
    pack_one(t + 9100, 1, -51, 0, 0);        // 9 dB
    pack_one(t + 9200, 1, -50, 0, 0);        // 10 dB
    pack_one(t + 9300, 1, -50, DC_TRK_TILE, 0);
    pack_one(t + 9400, 1, -50, 0, 0);        // a kind once seen stays: no news
    pack_one(t + 9500, 1, -50, DC_TRK_TILE, 1);
    rec_close();
    assert(stored(t, at, rssi, 32) == 5);
    assert(at[0] == 0 && at[1] == 9000 && at[2] == 9200 && at[3] == 9300 && at[4] == 9500);

    // Silent for 10 s: the newest sighting is stored after all, with its own time and level.
    rec_open(8);
    pack_one(t, 1, -60, 0, 0);
    pack_one(t + 2000, 1, -62, 0, 0);
    pack_one(t + 3000, 1, -63, 0, 0);
    pack_one(t + 12999, 2, -90, 0, 0);
    assert(pack.slot[0].pend);
    pack_one(t + 14000, 2, -90, 0, 0);
    assert(!pack.slot[0].pend);
    rec_close();
    int n = stored(t, at, rssi, 32);
    int found = 0;
    for (int i = 0; i < n; i++) found += at[i] == 3000 && rssi[i] == -63;
    assert(found == 1);

    // The first close sighting of each scene, though nothing else says to store it.
    rec_open(8);
    pack_one(t, 1, -72, 0, 0);
    pack_one(t + 100, 1, -69, 0, 0);
    pack_one(t + 200, 1, -69, 0, 0);
    walk_pack(&pack, &(walk_rec_t){ .type = WALK_SCENE, .t_ms = t + 300 });
    pack_one(t + 400, 1, -69, 0, 0);
    rec_close();
    assert(stored(t, at, rssi, 32) == 3 && at[1] == 100 && at[2] == 400);

    // All numbers taken: the address silent longest gives up its own, and its newest sighting is kept.
    rec_open(2);
    pack_one(t, 1, -60, 0, 0);
    pack_one(t + 100, 2, -60, 0, 0);
    pack_one(t + 200, 1, -61, 0, 0);
    pack_one(t + 300, 3, -60, 0, 0);         // takes the number of 2, the longest silent
    pack_one(t + 400, 4, -60, 0, 0);         // and this one that of 1
    rec_close();
    assert(stored(t, at, rssi, 32) == 5 && at[3] == 200 && at[4] == 400);

    // A writer that is behind: what cannot be stored changes nothing that says what the file holds.
    rec_open(8);
    pack_one(t, 1, -60, 0, 0);
    busy = true;
    uint32_t who = 100;
    while (!pack.dropped) pack_one(t + 1, ++who, -60, 0, 0);
    int k = 0;
    while (k < pack.nslot && pack.slot[k].used) k++;
    walk_slot_t before[8];
    memcpy(before, pack.slot, sizeof(before));
    size_t fill = pack.fill;
    pack_one(t + 2, 999, -60, 0, 0);
    assert(pack.fill == fill && pack.dropped == 2 && !memcmp(before, pack.slot, sizeof(before)));
}

// Every sighting and CFO report that comes out of a file, however damaged, is one that went in.
#define TRUTH 20000
static struct { uint8_t id[6]; uint32_t t; int8_t rssi; } truth[TRUTH];
static int ntruth;

static uint32_t check_reader(const uint8_t *buf, size_t n)
{
    walk_rec_t r;
    uint32_t got = 0;
    if (!walk_read_init(&rd, buf, n)) return 0;      // a flipped bit in the header
    while (walk_read_next(&rd, &r)) {
        if (r.type != WALK_SIGHTING && r.type != WALK_CFO) continue;
        const uint8_t *id = r.type == WALK_CFO ? r.d.cfo.id : r.d.sight.id;
        int i = 0, hi = ntruth;              // the inputs are in time order
        while (i < hi) {
            int mid = (i + hi) / 2;
            if (truth[mid].t < r.t_ms) i = mid + 1; else hi = mid;
        }
        while (i < ntruth && truth[i].t == r.t_ms && !(!memcmp(truth[i].id, id, 6) &&
                                                       (r.type == WALK_CFO || truth[i].rssi == r.d.sight.rssi))) i++;
        assert(i < ntruth && truth[i].t == r.t_ms);
        got++;
    }
    return got;
}

static uint32_t rnd_state = 1;
static uint32_t rnd(void)
{
    rnd_state ^= rnd_state << 13; rnd_state ^= rnd_state >> 17; rnd_state ^= rnd_state << 5;
    return rnd_state;
}

// Many more addresses than numbers, so that numbers change hands all the time.
static void robust_walk(int inputs, bool writer_stalls)
{
    rec_open(6);
    ntruth = 0;
    uint32_t t = 100000;
    for (int i = 0; i < inputs; i++, t += 700) {
        uint32_t who = 1 + rnd() % 12 + (uint32_t)i / 150 * 3;
        int rssi = -60 - (int)(rnd() % 30);
        if (writer_stalls) busy = (i / 400) % 2 == 1;
        assert(ntruth < TRUTH);
        walk_hash_id(SALT, (uint8_t[6]){ (uint8_t)who, (uint8_t)(who >> 8), 0, 0, 0, 0 }, truth[ntruth].id);
        truth[ntruth].t = t;
        truth[ntruth++].rssi = (int8_t)rssi;
        pack_one(t, who, rssi, 0, 0);
        if (rnd() % 3 == 0) {
            walk_rec_t r = { .type = WALK_CFO, .t_ms = t + 1, .d.cfo = { .cfo_hz = (int32_t)(rnd() % 5000), .sigma_hz = 60 } };
            memcpy(r.d.cfo.id, &who, 4);
            truth[ntruth] = truth[ntruth - 1];
            truth[ntruth++].t = t + 1;
            walk_pack(&pack, &r);
        }
        if (rnd() % 40 == 0) t += 40000;       // a long quiet: a new time has to be said
    }
    rec_close();
}

static void test_robust(void)
{
    robust_walk(900, false);
    assert(file_len > 2 * WALK_BLOCK_LEN);
    uint32_t all = check_reader(file, file_len);
    assert(all > 600 && !rd.damaged && !rd.skipped && !rd.gaps);
    for (size_t n = 0; n <= file_len; n++) check_reader(file, n);          // cut anywhere
    for (size_t i = 0; i < file_len; i++) {                                // one bit of every byte
        uint8_t bit = (uint8_t)(1u << (i % 8));
        file[i] ^= bit;
        check_reader(file, file_len);
        file[i] ^= bit;
    }
    // A damaged block is passed over and the next one is read again.
    file[WALK_HEADER_LEN + 20] ^= 4;
    assert(check_reader(file, file_len) > all / 3 && rd.damaged == 1);
    file[WALK_HEADER_LEN + 20] ^= 4;
    // A block missing altogether.
    static uint8_t less[1 << 16];
    size_t a = WALK_HEADER_LEN + WALK_BLOCK_LEN, rest = file_len - a - WALK_BLOCK_LEN;
    assert(a + rest <= sizeof(less));
    memcpy(less, file, a);
    memcpy(less + a, file + a + WALK_BLOCK_LEN, rest);
    check_reader(less, a + rest);
    assert(rd.gaps == 1);

    robust_walk(1600, true);
    assert(pack.dropped > 0);
    assert(check_reader(file, file_len) > 300 && !rd.damaged && !rd.skipped);
}

// ------------------------------------------------------------- a walk, twice

// The device: the cores fed directly, and the same input packed into a file as walk_store does.
static dc_state_t  det;
static jam_state_t jam;
static lte_state_t lte;
static bool        recording;

#define MAX_EV 400
static replay_ev_t direct[MAX_EV], replayed[MAX_EV];
static int ndirect, nreplayed;

static void put(const walk_rec_t *r)
{
    if (recording) walk_pack(&pack, r);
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

static bool places;   // the access points have a say: now that we moved, now that we did not

static void sight(uint32_t t, uint32_t who, int rssi, uint8_t tracker, uint8_t rotating)
{
    dc_sighting_t s = { .radio = DC_RADIO_BLE, .rssi = (int8_t)rssi, .channel = 37, .tracker_kind = tracker,
                        .separated = 0, .rotating = rotating, .fp = (uint16_t)(who * 7 + 1) };
    memcpy(s.id, &who, 4);
    s.id[4] = 0x5A; s.id[5] = 0xC3;
    dc_ingest(&det, &s, t);
    put(&(walk_rec_t){ .type = WALK_SIGHTING, .t_ms = t, .d.sight = s });
    if (dc_due_scene(&det, t)) {
        uint32_t n = t / 45000u % 6;
        place_t place = !places ? PLACE_UNKNOWN : n == 5 ? PLACE_SAME : n == 3 ? PLACE_NEW : PLACE_UNKNOWN;
        dc_hint_place(&det, place);
        dc_scene_tick(&det, t);
        put(&(walk_rec_t){ .type = WALK_SCENE, .t_ms = t, .d.place = (uint8_t)place });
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
    uint8_t id[6];
    id_of(who, id);
    bool linked = dc_ingest_cfo(&det, DC_RADIO_BLE, id, hz, 60, t);
    const dc_dev_t *k = dc_find(&det, id);
    if (k) {
        walk_rec_t r = { .type = WALK_CFO, .t_ms = t, .d.cfo = { .radio = DC_RADIO_BLE, .cfo_hz = k->cfo_hz,
                                                                  .sigma_hz = k->cfo_sigma_hz, .linked = linked } };
        memcpy(r.d.cfo.id, id, 6);
        put(&r);
    }
    if (linked) {
        dc_dev_t *d = dc_find(&det, id);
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
    rec_open(WALK_SLOTS_MAX);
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
    rec_close();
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

    // Cut by an empty battery: it replays up to the last whole record.
    sum = replay(file_len / 2, &(replay_opt_t){ 0 });
    assert(!sum.damaged && sum.records > 0 && sum.used <= file_len / 2);
    replay_sum_t none;
    assert(replay_run(file, 3, &(replay_opt_t){ 0 }, sink, NULL, &none) && none.cut);
    assert(!replay_run((const uint8_t *)"nonsense", 8, &(replay_opt_t){ 0 }, sink, NULL, &none));
    assert(!replay_run((const uint8_t *)"AEW1\0\0\0\0", 8, &(replay_opt_t){ 0 }, sink, NULL, &none));
    assert(!replay_run((const uint8_t *)"AEW2\0\0\0\0", 8, &(replay_opt_t){ 0 }, sink, NULL, &none));
    file[file_len / 2] ^= 0x10;
    sum = replay(file_len, &(replay_opt_t){ 0 });
    assert(sum.damaged == 1 || sum.cut);
    file[file_len / 2] ^= 0x10;

    // A file made to keep the tool busy: a scene that began 49 days ago, and jumps of days between records.
    static uint8_t bad[64];
    size_t n = WALK_HEADER_LEN;
    memcpy(bad, file, n);
    walk_rec_t r[] = { { .type = WALK_BLOCK, .t_ms = 5000 },
                       { .type = WALK_START_DET, .t_ms = 5000, .d.det.scene_age_ms = 0xF0000000u },
                       { .type = WALK_TIME, .t_ms = 0x70000000u }, { .type = WALK_SCENE, .t_ms = 0x70000000u } };
    uint32_t base = 5000;
    for (int i = 0; i < 4; i++) {
        n += walk_encode(&r[i], base, bad + n, sizeof(bad) - n);
        if (r[i].type == WALK_TIME) base = r[i].t_ms;
    }
    replay_run(bad, n, &(replay_opt_t){ .scene_ms = 1000 }, sink, NULL, &none);
    assert(none.records == 1);                       // the age out of range never reaches the core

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
    places = true;
    walk(20, true);
    places = false;
    rec_close();
    replay(file_len, &(replay_opt_t){ 0 });
    same_events();
    static const int want[] = { RP_FOLLOWER, RP_FOLLOWER_END, RP_KIND, RP_CFO_LINK, RP_MOVE, RP_LTE_MOVE, RP_LTE,
                                RP_JAM, RP_JAM_END };
    for (size_t i = 0; i < sizeof(want) / sizeof(want[0]); i++) assert(count(direct, ndirect, want[i]) > 0);
    assert(count(direct, ndirect, RP_JAM) == 2);
}

// Records that check out and hold the far ends of every number: none may trip anything on the way to a core.
static void test_extremes(void)
{
    static const walk_rec_t r[] = {
        { .type = WALK_BLOCK, .t_ms = 0x7FFFFFFFu },
        { .type = WALK_SIGHTING, .t_ms = 0x7FFFFFFFu, .num = 0,
          .d.sight = { .id = { 1 }, .rssi = -128, .channel = 255, .fp = 0xFFFF } },
        { .type = WALK_CFO, .t_ms = 0x7FFFFFFFu, .num = 0, .d.cfo = { .cfo_hz = 8388607, .sigma_hz = 65535 } },
        { .type = WALK_SHIFT, .t_ms = 0x7FFFFFFFu, .d.shift_ppb = INT32_MAX },
        { .type = WALK_SHIFT, .t_ms = 0x7FFFFFFFu, .d.shift_ppb = INT32_MIN },
        { .type = WALK_SIGHTING, .t_ms = 0x7FFFFFFFu, .num = 511,
          .d.sight = { .id = { 2 }, .rssi = 127, .tracker_kind = 255, .radio = (dc_radio_t)255 } },
        { .type = WALK_CELL, .t_ms = 0x7FFFFFFFu,
          .d.cell = { 65535, 255, 65535, UINT32_MAX, 65535, UINT32_MAX, INT16_MIN, INT16_MAX, 255 } },
        { .type = WALK_CELL, .t_ms = 0x7FFFFFFFu,
          .d.cell = { 65535, 255, 65535, UINT32_MAX, 65535, UINT32_MAX, INT16_MAX, INT16_MIN, 255 } },
        { .type = WALK_SCAN_END, .t_ms = 0x7FFFFFFFu, .d.scan = { 65535, 65535, true } },
        { .type = WALK_START_JAM, .t_ms = 0x7FFFFFFFu,
          .d.jstart = { .base_frames = UINT32_MAX, .base_secs = UINT32_MAX, .sdr_floor = -128, .sdr_set = true } },
        { .type = WALK_JAM, .t_ms = 0x7FFFFFFFu,
          .d.jam = { .kind = WALK_JAM_C6, .tick = true, .wifi = { 65535, 65535, 255, true, true },
                     .ed = { 255, 127, 255, 65535, 65535 } } },
        { .type = WALK_JAM, .t_ms = 0x7FFFFFFFu, .d.jam = { .kind = WALK_JAM_SWEEP, .sdr = { 2440, 127, -128, true } } },
        { .type = WALK_TIME, .t_ms = 0xFFFFFFFFu },                 // as far after the first as 32 bits say
        { .type = WALK_SCENE, .t_ms = 0xFFFFFFFFu },
        { .type = WALK_TIME, .t_ms = 0x00000000u },                 // and as far before it
        { .type = WALK_SCENE, .t_ms = 0x00000000u },
    };
    static uint8_t buf[512];
    size_t n = WALK_HEADER_LEN;
    memcpy(buf, WALK_MAGIC "\0\0\0\0", n);
    uint32_t base = 0;
    for (size_t i = 0; i < sizeof(r) / sizeof(r[0]); i++) {
        size_t k = walk_encode(&r[i], base, buf + n, sizeof(buf) - n);
        assert(k);
        n += k;
        if (r[i].type == WALK_BLOCK || r[i].type == WALK_TIME) base = r[i].t_ms;
    }
    replay_sum_t sum;
    nreplayed = 0;
    assert(replay_run(buf, n, &(replay_opt_t){ 0 }, sink, NULL, &sum));
    assert(!sum.damaged && !sum.cut && sum.duration_ms > 0);
    assert(replay_run(buf, n, &(replay_opt_t){ .persist = 255, .close_dbm = -127, .scene_ms = 1000 }, sink, NULL, &sum));

    // Each shift in range, a thousand of them in a row.
    rec_open(8);
    pack_one(1000, 1, -50, 0, 0);
    walk_rec_t c = { .type = WALK_CFO, .t_ms = 1001, .d.cfo = { .cfo_hz = 8388607, .sigma_hz = 40 } };
    c.d.cfo.id[0] = 1;
    walk_pack(&pack, &c);
    for (int i = 0; i < 1000; i++) {
        walk_pack(&pack, &(walk_rec_t){ .type = WALK_SHIFT, .t_ms = 1002, .d.shift_ppb = 1000000 });
    }
    rec_close();
    replay(file_len, &(replay_opt_t){ 0 });
}

// Two addresses of one radio change, on the air together for `together` seconds, with a noisy level. The
// device links on some runs; a replay must not link on any other.
static void test_links(void)
{
    for (int together = 6; together <= 14; together += 4) {
        int dev = 0, rep = 0;
        for (int run = 0; run < 300; run++) {
            rnd_state = 977u * (uint32_t)run + (uint32_t)together;
            recording = false;
            rec_open(WALK_SLOTS_MAX);
            ndirect = 0;
            dev_judge(0);
            dc_init(&det);
            det.scene_started_ms = T0;
            recording = true;
            walk_snapshot_det(&det, T0, put);
            uint32_t gone = T0 + 40000 + rnd() % 5000, came = gone - (uint32_t)together * 1000u;
            for (uint32_t t = T0; t < came + 30000; t += 700 + rnd() % 300) {
                int noise = (int)(rnd() % 5) + (int)(rnd() % 5) - 4;
                if (t < gone) sight(t, 1100, -60 + noise, DC_TRK_NONE, 1);
                if (t >= came) sight(t + 20, 1101, -60 - noise, DC_TRK_NONE, 1);
                if (t < gone - 9000 && (t / 700) % 7 == 0) dev_cfo(t + 30, 1100, 12000);
                if (t >= came && (t / 700) % 7 == 0) dev_cfo(t + 40, 1101, 12010);
            }
            rec_close();
            replay(file_len, &(replay_opt_t){ 0 });
            bool d = count(direct, ndirect, RP_CFO_LINK) > 0, r = count(replayed, nreplayed, RP_CFO_LINK) > 0;
            assert(d || !r);
            dev += d;
            rep += r;
        }
        printf("on air together %2d s: device linked %d, replay %d of 300\n", together, dev, rep);
        assert(together == 6 ? dev - rep <= 15 : rep <= dev);
        assert(together != 6 || dev > 50);
    }
}

// Strangers around: `n` of them at a time, each for `stay` seconds, and one follower. `often` and `f_often`:
// in how many of a hundred seconds a stranger and the follower are heard.
static void crowd(uint32_t n, uint32_t stay, uint32_t minutes, uint32_t seed, uint32_t often, uint32_t f_often)
{
    rnd_state = seed;
    boot();
    for (uint32_t sec = 1; sec <= minutes * 60; sec++) {
        uint32_t t = T0 + sec * 1000u;
        jam_second(t, 12 + (int)(rnd() % 4), 0, -100);
        for (uint32_t k = 0; k < n; k++) {
            uint32_t who = 3000 + (sec + k * stay / n) / stay * n + k;
            int level = -60 - (int)(who * 7 % 30) + (int)(rnd() % 7) - 3;
            if (rnd() % 100 < often) sight(t + 1 + k * (n > 120 ? 960 / n : 8), who, level, DC_TRK_NONE, 1);
        }
        if (sec > 90 && rnd() % 100 < f_often) sight(t + 999, FOLLOWER, -58 + (int)(rnd() % 7) - 3, DC_TRK_NONE, 1);
    }
    rec_close();
}

static uint32_t raised_at(const replay_ev_t *e, int n, uint32_t who)
{
    uint8_t id[6], h[6];
    id_of(who, id);
    walk_hash_id(SALT, id, h);
    for (int i = 0; i < n; i++) if (e[i].type == RP_FOLLOWER && !memcmp(e[i].id, h, 6)) return e[i].t_ms;
    return 0;
}

static void test_crowd(void)
{
    // Near the detector's 384 it forgets addresses all the time: the follower must not be one of them.
    for (uint32_t n = 80; n <= 320; n += 240) {
        for (uint32_t stay = 25; stay <= 60; stay += stay == 25 ? 15 : 20) {
            for (uint32_t seed = 1; seed <= 5; seed++) {
                crowd(n, stay, 5, seed, 100, 100);
                replay_sum_t s = replay(file_len, &(replay_opt_t){ 0 });
                bool d = raised_at(direct, ndirect, FOLLOWER), r = raised_at(replayed, nreplayed, FOLLOWER);
                if (!d || !r) fprintf(stderr, "%u around, %u s each, seed %u: device %d replay %d\n", n, stay, seed, d, r);
                assert(d && r && !s.damaged);
            }
        }
    }

    // Heard now and then, an address has long gaps between its records, and is around all the same: the replay
    // misses none the device raised. The device itself loses it on some seeds, to addresses that just left.
    int both = 0;
    for (uint32_t seed = 1; seed <= 10; seed++) {
        crowd(360, 40, 5, seed, 20, 30);
        replay_sum_t s = replay(file_len, &(replay_opt_t){ 0 });
        bool d = raised_at(direct, ndirect, FOLLOWER), r = raised_at(replayed, nreplayed, FOLLOWER);
        if ((d && !r) || (d != r && !s.crowded)) fprintf(stderr, "360 sparse, seed %u: device %d replay %d\n", seed, d, r);
        assert((!d || r) && (d == r || s.crowded) && !s.damaged);
        both += d;
    }
    assert(both >= 5);

    // More than the detector holds: the two may differ, but never without the warning. With the addresses that
    // have just left, 360 around are already more.
    for (uint32_t n = 360; n <= 480; n += 40) {
        for (uint32_t seed = 1; seed <= 6; seed++) {
            crowd(n, seed & 1 ? 25 : 40, 5, seed, 20, 30);
            replay_sum_t s = replay(file_len, &(replay_opt_t){ 0 });
            bool d = raised_at(direct, ndirect, FOLLOWER), r = raised_at(replayed, nreplayed, FOLLOWER);
            if (d != r && !s.crowded) fprintf(stderr, "%u around, seed %u: device %d replay %d\n", n, seed, d, r);
            assert(d == r || s.crowded);
        }
    }

    // Far above its 384 the detector must still choose whom to forget by who was heard longest ago. Given one time
    // for all who are around, they push each other out and a follower that the device raised is missing.
    for (uint32_t seed = 1; seed <= 6; seed++) {
        crowd(480, 60, 5, seed, 20, 30);
        replay_sum_t s = replay(file_len, &(replay_opt_t){ 0 });
        bool d = raised_at(direct, ndirect, FOLLOWER), r = raised_at(replayed, nreplayed, FOLLOWER);
        if (d != r) fprintf(stderr, "480 around, seed %u: device %d replay %d\n", seed, d, r);
        assert(d == r && s.crowded);
    }

    // A present address can go this long between two stored sightings: the replay must still count it present.
    rec_open(8);
    pack_one(100000, 1, -60, 0, 0);
    pack_one(100000 + 8999, 1, -60, 0, 0);
    pack_one(100000 + 8999 + 9999, 1, -60, 0, 0);
    rec_close();
    uint32_t at[4];
    int rssi[4];
    assert(stored(100000, at, rssi, 4) == 2 && at[1] == 18998 && STAYS_MS >= at[1] && STAYS_MS - at[1] < 10);

    crowd(80, 60, 8, 5, 100, 100);
    replay_sum_t sum = replay(file_len, &(replay_opt_t){ 0 });
    uint32_t d = raised_at(direct, ndirect, FOLLOWER), r = raised_at(replayed, nreplayed, FOLLOWER);
    assert(d && r && d / 45000 == r / 45000 && !sum.damaged);
    printf("80 around: %.0f B/s\n", (double)file_len / (8 * 60));

    crowd(60, 60, 8, 5, 100, 100);                   // the detector fills up with addresses long gone: no warning
    sum = replay(file_len, &(replay_opt_t){ 0 });
    assert(!sum.crowded && sum.addresses > DC_MAX_DEVICES);

    crowd(480, 60, 1, 5, 100, 100);                  // more than the detector's 384
    sum = replay(file_len, &(replay_opt_t){ 0 });
    assert(sum.crowded && sum.crowded_ms - T0 < 5000);   // told when it was so first

    // 250 around: both hold everyone who matters, and there is nothing to warn of.
    for (uint32_t seed = 1; seed <= 3; seed++) {
        crowd(250, 25, 5, seed, 20, 30);
        sum = replay(file_len, &(replay_opt_t){ 0 });
        assert(raised_at(direct, ndirect, FOLLOWER) && raised_at(replayed, nreplayed, FOLLOWER) && !sum.crowded);
    }

    crowd(250, 60, 3, 5, 100, 100);                  // size and reading only
    sum = replay(file_len, &(replay_opt_t){ 0 });
    assert(!sum.damaged && !sum.skipped && sum.used == file_len && !pack.dropped);
    printf("250 around: %.0f B/s\n", (double)file_len / (3 * 60));
}

int main(void)
{
    test_codec();
    test_hash();
    test_thin();
    test_robust();
    test_walk();
    test_everything();
    test_extremes();
    test_links();
    test_crowd();
    printf("OK\n");
    return 0;
}
