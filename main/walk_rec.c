#include "walk_rec.h"

#include <stdlib.h>
#include <string.h>

#define THIN_MS        5000u
#define THIN_DB        6
#define THIN_CLOSE_DBM (-70)   // dc_init's rssi_close

// ---------------------------------------------------------------- the codec
// One walk over a record's body serves both directions, so they cannot drift apart.
typedef struct { uint8_t *p; size_t n; bool get; } io_t;

static void io8(io_t *c, void *v)
{
    if (c->get) *(uint8_t *)v = c->p[c->n];
    else c->p[c->n] = *(uint8_t *)v;
    c->n++;
}

static void io16(io_t *c, void *v)
{
    uint16_t x;
    memcpy(&x, v, 2);
    uint8_t lo = (uint8_t)x, hi = (uint8_t)(x >> 8);
    io8(c, &lo);
    io8(c, &hi);
    x = (uint16_t)(lo | hi << 8);
    if (c->get) memcpy(v, &x, 2);
}

static void io32(io_t *c, void *v)
{
    uint32_t x;
    memcpy(&x, v, 4);
    uint16_t lo = (uint16_t)x, hi = (uint16_t)(x >> 16);
    io16(c, &lo);
    io16(c, &hi);
    x = lo | (uint32_t)hi << 16;
    if (c->get) memcpy(v, &x, 4);
}

static void iobool(io_t *c, bool *v)
{
    uint8_t x = *v;
    io8(c, &x);
    *v = x != 0;
}

static void ioid(io_t *c, uint8_t id[6])
{
    for (int i = 0; i < 6; i++) io8(c, &id[i]);
}

// Arrays of flags as bits.
static void iobits(io_t *c, bool *v, int n)
{
    uint16_t bits = 0;
    for (int i = 0; i < n; i++) bits |= (uint16_t)((v[i] ? 1u : 0u) << i);
    io16(c, &bits);
    for (int i = 0; i < n; i++) v[i] = bits >> i & 1;
}

static bool body(io_t *c, walk_rec_t *r)
{
    switch (r->type) {
    case WALK_SIGHTING:
    case WALK_PEER: {
        dc_sighting_t *s = &r->d.sight;
        uint8_t radio = (uint8_t)s->radio;
        uint8_t bits = (uint8_t)((s->separated ? 1 : 0) | (s->rotating ? 2 : 0));
        io8(c, &radio);
        ioid(c, s->id);
        io8(c, &s->rssi);
        io8(c, &s->channel);
        io16(c, &s->fp);
        io8(c, &s->tracker_kind);
        io8(c, &bits);
        s->radio = (dc_radio_t)radio;
        s->separated = bits & 1;
        s->rotating = bits >> 1 & 1;
        return true;
    }
    case WALK_CFO:
        io8(c, &r->d.cfo.radio);
        ioid(c, r->d.cfo.id);
        io32(c, &r->d.cfo.cfo_hz);
        io16(c, &r->d.cfo.sigma_hz);
        return true;
    case WALK_CELL: {
        sentinel_cell_t *s = &r->d.cell;
        io16(c, &s->mhz_x10); io8(c, &s->band); io16(c, &s->pci); io32(c, &s->plmn); io16(c, &s->tac);
        io32(c, &s->cell_id); io16(c, &s->sig_db_x10); io16(c, &s->snr_db_x10); io8(c, &s->width_mhz);
        return true;
    }
    case WALK_SCAN_END:
        io16(c, &r->d.scan.ncells);
        io16(c, &r->d.scan.progress);
        iobool(c, &r->d.scan.has_progress);
        return true;
    case WALK_JAM:
        io8(c, &r->d.jam.kind);
        if (r->d.jam.kind == WALK_JAM_C6) {
            jam_wifi_sample_t *w = &r->d.jam.wifi;
            jam_ed_sample_t *e = &r->d.jam.ed;
            iobool(c, &r->d.jam.tick);
            io16(c, &w->good_frames); io16(c, &w->deauth_frames); io8(c, &w->channel);
            iobool(c, &w->sniffing); iobool(c, &w->sent);
            io8(c, &e->channel); io8(c, &e->energy); io8(c, &e->ed_valid); io16(c, &e->cca_busy); io16(c, &e->tx_done);
            return true;
        }
        if (r->d.jam.kind == WALK_JAM_SWEEP) {
            io16(c, &r->d.jam.sdr.center_mhz); io8(c, &r->d.jam.sdr.peak_dbm); io8(c, &r->d.jam.sdr.floor_dbm);
            if (c->get) r->d.jam.sdr.valid = true;   // jam_detect feeds no other
            return true;
        }
        return false;
    case WALK_SCENE:
    case WALK_MOVE:
        return true;
    case WALK_SHIFT:
        io32(c, &r->d.shift_ppb);
        return true;
    case WALK_LTE:
        io8(c, &r->d.lte.op); io8(c, &r->d.lte.flags); io32(c, &r->d.lte.left_ms); io32(c, &r->d.lte.max_ms);
        return true;
    case WALK_START_DET:
        io32(c, &r->d.det.safe_left_ms);
        io32(c, &r->d.det.scene_age_ms);
        io8(c, &r->d.det.safe_keep);
        for (int k = 0; k < DC_TRK_COUNT; k++) io8(c, &r->d.det.baseline[k]);
        return true;
    case WALK_TRUST:
        ioid(c, r->d.trust.id);
        io8(c, &r->d.trust.flags); io8(c, &r->d.trust.user); io8(c, &r->d.trust.stored);
        return true;
    case WALK_START_JAM: {
        uint32_t usual;
        memcpy(&usual, &r->d.jstart.usual, 4);
        iobool(c, &r->d.jstart.learning); iobool(c, &r->d.jstart.sdr_set); iobool(c, &r->d.jstart.abnormal);
        io32(c, &r->d.jstart.left_ms); io32(c, &r->d.jstart.base_frames); io32(c, &r->d.jstart.base_secs);
        io32(c, &usual);
        memcpy(&r->d.jstart.usual, &usual, 4);
        iobits(c, r->d.jstart.good_set, JAM_WIFI_CHANS);
        iobits(c, r->d.jstart.ed_set, JAM_ED_CHANS);
        for (int i = 0; i < JAM_WIFI_CHANS; i++) io16(c, &r->d.jstart.good_base[i]);
        for (int i = 0; i < JAM_ED_CHANS; i++) io8(c, &r->d.jstart.ed_base[i]);
        io8(c, &r->d.jstart.sdr_floor);
        return true;
    }
    case WALK_BASE: {
        lte_baseline_rec_t *b = &r->d.base.rec;
        io8(c, &r->d.base.suspect);
        io8(c, &b->band); io16(c, &b->pci); io16(c, &b->tac); io32(c, &b->plmn); io32(c, &b->cell_id);
        io16(c, &b->sig_x10); io16(c, &b->mhz_x10);
        return true;
    }
    default:
        return false;
    }
}

static uint8_t crc8(const uint8_t *p, size_t n)
{
    uint8_t crc = 0xFF;
    while (n--) {
        crc ^= *p++;
        for (int i = 0; i < 8; i++) crc = (uint8_t)(crc & 0x80 ? crc << 1 ^ 0x07 : crc << 1);
    }
    return crc;
}

size_t walk_encode(const walk_rec_t *r, uint8_t *buf, size_t n)
{
    uint8_t tmp[WALK_REC_MAX];
    walk_rec_t copy = *r;
    io_t c = { tmp + 2, 0, false };
    io32(&c, &copy.t_ms);
    if (!body(&c, &copy)) return 0;
    size_t len = c.n;
    if (len + 3 > n) return 0;
    tmp[0] = r->type;
    tmp[1] = (uint8_t)len;
    tmp[len + 2] = crc8(tmp, len + 2);
    memcpy(buf, tmp, len + 3);
    return len + 3;
}

int walk_decode(const uint8_t *buf, size_t n, walk_rec_t *out)
{
    if (n < 2) return 0;
    memset(out, 0, sizeof(*out));
    out->type = buf[0];
    if (out->type == WALK_JAM) {
        if (n < 7) return 0;
        out->d.jam.kind = buf[6];
    }
    // Every type has one length, so a damaged length or type is seen before the CRC is.
    uint8_t tmp[WALK_REC_MAX];
    walk_rec_t probe = *out;
    io_t want = { tmp, 0, false };
    if (!body(&want, &probe)) return -1;
    size_t len = buf[1];
    if (len != want.n + 4) return -1;
    if (n < len + 3) return 0;
    if (crc8(buf, len + 2) != buf[len + 2]) return -1;
    io_t c = { (uint8_t *)buf + 2, 0, true };
    io32(&c, &out->t_ms);
    body(&c, out);
    return (int)len + 3;
}

// ---------------------------------------------------------------- scrambling: SipHash-2-4
#define ROTL(x, b) (uint64_t)(((x) << (b)) | ((x) >> (64 - (b))))
#define SIPROUND do { \
        v0 += v1; v1 = ROTL(v1, 13); v1 ^= v0; v0 = ROTL(v0, 32); \
        v2 += v3; v3 = ROTL(v3, 16); v3 ^= v2; \
        v0 += v3; v3 = ROTL(v3, 21); v3 ^= v0; \
        v2 += v1; v1 = ROTL(v1, 17); v1 ^= v2; v2 = ROTL(v2, 32); \
    } while (0)

static uint64_t le64(const uint8_t *p, int n)
{
    uint64_t x = 0;
    for (int i = 0; i < n; i++) x |= (uint64_t)p[i] << (8 * i);
    return x;
}

void walk_hash_id(const uint8_t salt[16], const uint8_t id[6], uint8_t out[6])
{
    uint64_t k0 = le64(salt, 8), k1 = le64(salt + 8, 8);
    uint64_t v0 = k0 ^ 0x736f6d6570736575ULL, v1 = k1 ^ 0x646f72616e646f6dULL;
    uint64_t v2 = k0 ^ 0x6c7967656e657261ULL, v3 = k1 ^ 0x7465646279746573ULL;
    uint64_t m = le64(id, 6) | (uint64_t)6 << 56;   // the only and last block: 6 bytes and their count
    v3 ^= m;
    SIPROUND; SIPROUND;
    v0 ^= m;
    v2 ^= 0xff;
    SIPROUND; SIPROUND; SIPROUND; SIPROUND;
    uint64_t h = v0 ^ v1 ^ v2 ^ v3;
    for (int i = 0; i < 6; i++) out[i] = (uint8_t)(h >> (8 * i));
}

// ---------------------------------------------------------------- what is kept
bool walk_thin_keep(walk_thin_t *w, const dc_sighting_t *s, uint32_t now_ms)
{
    int i = 0, old = 0;
    for (; i < w->n && memcmp(w->id[i], s->id, 6); i++) {
        if (now_ms - w->t[i] > now_ms - w->t[old]) old = i;
    }
    if (i < w->n) {
        bool came_close = s->rssi >= THIN_CLOSE_DBM && w->rssi[i] < THIN_CLOSE_DBM;
        if (now_ms - w->t[i] < THIN_MS && abs(s->rssi - w->rssi[i]) < THIN_DB && !came_close) return false;
    } else {
        // shortcut: with more than 128 addresses around, the one kept longest ago is forgotten and its next
        // sighting is kept again, so a crowd fills the file faster; a larger table costs 11 bytes each.
        i = w->n < 128 ? w->n++ : old;
        memcpy(w->id[i], s->id, 6);
    }
    w->t[i] = now_ms;
    w->rssi[i] = s->rssi;
    return true;
}

void walk_pack_init(walk_pack_t *p, const uint8_t salt[16])
{
    memset(p, 0, sizeof(*p));
    memcpy(p->salt, salt, sizeof(p->salt));
}

size_t walk_pack(walk_pack_t *p, const walk_rec_t *r, uint8_t *buf, size_t n)
{
    walk_rec_t c = *r;
    switch (c.type) {
    case WALK_SIGHTING:
        if (!walk_thin_keep(&p->thin, &c.d.sight, c.t_ms)) return 0;
        // fall through
    case WALK_PEER:
        walk_hash_id(p->salt, r->d.sight.id, c.d.sight.id);
        // The fingerprint says what a device advertises: scrambled too, equal ones stay equal.
        if (c.d.sight.fp) {
            uint8_t fp[6] = { (uint8_t)c.d.sight.fp, (uint8_t)(c.d.sight.fp >> 8), 'f', 'p' }, h[6];
            walk_hash_id(p->salt, fp, h);
            c.d.sight.fp = (uint16_t)(h[0] | h[1] << 8);
        }
        break;
    case WALK_CFO:
        walk_hash_id(p->salt, r->d.cfo.id, c.d.cfo.id);
        break;
    case WALK_TRUST:
        walk_hash_id(p->salt, r->d.trust.id, c.d.trust.id);
        break;
    default:
        break;   // no address in any other record
    }
    return walk_encode(&c, buf, n);
}

// ---------------------------------------------------------------- what the cores hold at the start
static uint32_t left(uint32_t until_ms, uint32_t now_ms)
{
    return (int32_t)(until_ms - now_ms) > 0 ? until_ms - now_ms : 0;
}

void walk_snapshot_det(const dc_state_t *s, uint32_t now_ms, walk_put_t put)
{
    walk_rec_t r = { .type = WALK_START_DET, .t_ms = now_ms };
    r.d.det.safe_left_ms = left(s->safe_until_ms, now_ms);
    r.d.det.scene_age_ms = now_ms - s->scene_started_ms;
    r.d.det.safe_keep = s->safe_keep;
    memcpy(r.d.det.baseline, s->kind_baseline, sizeof(r.d.det.baseline));
    put(&r);

    // The stored trust list, then what only the device table knows: trusted or not until restart.
    r = (walk_rec_t){ .type = WALK_TRUST, .t_ms = now_ms };
    r.d.trust.flags = DC_F_ALLOW;
    r.d.trust.stored = 1;
    for (int i = 0; i < s->nallow; i++) {
        memcpy(r.d.trust.id, s->allow[i].id, 6);
        r.d.trust.user = s->allow[i].user;
        put(&r);
    }
    r.d.trust.stored = r.d.trust.user = 0;
    for (int i = 0; i < s->ndev; i++) {
        r.d.trust.flags = s->dev[i].flags & (DC_F_ALLOW | DC_F_KEEP | DC_F_DENY);
        if (!r.d.trust.flags) continue;
        memcpy(r.d.trust.id, s->dev[i].id, 6);
        put(&r);
    }
}

void walk_snapshot_jam(const jam_state_t *s, uint32_t now_ms, walk_put_t put)
{
    walk_rec_t r = { .type = WALK_START_JAM, .t_ms = now_ms };
    r.d.jstart.learning = s->learning;
    r.d.jstart.left_ms = s->learning ? left(s->learn_until_ms, now_ms) : 0;
    r.d.jstart.base_frames = s->base_frames;
    r.d.jstart.base_secs = s->base_secs;
    r.d.jstart.usual = s->usual;
    r.d.jstart.sdr_floor = s->sdr_floor;
    r.d.jstart.sdr_set = s->sdr_floor_set;
    r.d.jstart.abnormal = s->abnormal_boot;
    memcpy(r.d.jstart.good_base, s->good_base, sizeof(r.d.jstart.good_base));
    memcpy(r.d.jstart.good_set, s->good_base_set, sizeof(r.d.jstart.good_set));
    memcpy(r.d.jstart.ed_base, s->ed_base, sizeof(r.d.jstart.ed_base));
    memcpy(r.d.jstart.ed_set, s->ed_base_set, sizeof(r.d.jstart.ed_set));
    put(&r);
}

void walk_snapshot_lte(const lte_state_t *s, uint32_t now_ms, walk_put_t put)
{
    lte_baseline_rec_t recs[LTE_MAX_BASELINE] = {0};
    walk_rec_t r = { .type = WALK_BASE, .t_ms = now_ms };
    int n = lte_export_baseline(s, recs, LTE_MAX_BASELINE);
    for (int i = 0; i < n; i++) {
        r.d.base.rec = recs[i];
        put(&r);
    }
    r.d.base.suspect = 1;
    n = lte_export_suspects(s, recs, LTE_MAX_SUSPECTS);
    for (int i = 0; i < n; i++) {
        r.d.base.rec = recs[i];
        put(&r);
    }
    r = (walk_rec_t){ .type = WALK_LTE, .t_ms = now_ms };
    r.d.lte.op = WALK_LTE_START;
    r.d.lte.flags = (uint8_t)((s->learning ? WALK_LTE_LEARNING : 0) | (s->scan_learning ? WALK_LTE_SCANNING : 0) |
                              (s->learn_scanned ? WALK_LTE_SCANNED : 0));
    r.d.lte.left_ms = left(s->learn_until_ms, now_ms);
    r.d.lte.max_ms = left(s->learn_max_ms, now_ms);
    put(&r);
}
