#include "walk_rec.h"

#include <stdlib.h>
#include <string.h>

// Under the 10 s after which the core takes an address for silent: a replay must not take one that is
// still on the air for gone.
#define THIN_MS        9000u
#define THIN_DB        10
#define THIN_CLOSE_DBM (-70)    // dc_init's rssi_close
#define SILENT_MS      10000u   // then the newest sighting is stored after all, with its own time
#define FULL_MS        90000u   // so often a number is told again with its address
#define JAM_FULL_MS    30000u
#define CFO_MOVED_HZ   150
#define TIME_SPAN_MS   32000    // a record's own time is 16 bits from the last full one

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

static void io24(io_t *c, int32_t *v)
{
    uint32_t x = (uint32_t)*v;
    uint16_t lo = (uint16_t)x;
    uint8_t hi = (uint8_t)(x >> 16);
    io16(c, &lo);
    io8(c, &hi);
    x = lo | (uint32_t)hi << 16;
    if (c->get) *v = (int32_t)(x << 8) >> 8;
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
        io16(c, &r->num);
        // fall through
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
    case WALK_LINK:
        io16(c, &r->num);
        io24(c, &r->d.cfo.cfo_hz);
        io16(c, &r->d.cfo.sigma_hz);
        if (c->get) r->d.cfo.linked = r->type == WALK_LINK;
        return true;
    case WALK_SEEN:
    case WALK_SEEN + 1: {
        uint8_t low = (uint8_t)r->num;
        io8(c, &low);
        io8(c, &r->d.sight.rssi);
        if (c->get) r->num = (uint16_t)((r->type & 1) << 8 | low);
        return true;
    }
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
    case WALK_JAM_DIFF: {
        jam_wifi_sample_t *w = &r->d.jam.wifi;
        jam_ed_sample_t *e = &r->d.jam.ed;
        uint8_t m = r->d.jam.mask;
        io8(c, &m);
        r->d.jam.mask = m;
        if (m & 1) io16(c, &w->good_frames);
        if (m & 2) io16(c, &w->deauth_frames);
        if (m & 4) io8(c, &w->channel);
        if (m & 8) {
            uint8_t f = (uint8_t)((r->d.jam.tick ? 1 : 0) | (w->sniffing ? 2 : 0) | (w->sent ? 4 : 0));
            io8(c, &f);
            r->d.jam.tick = f & 1;
            w->sniffing = f >> 1 & 1;
            w->sent = f >> 2 & 1;
            io8(c, &e->ed_valid);
        }
        if (m & 16) io8(c, &e->channel);
        if (m & 32) io8(c, &e->energy);
        if (m & 64) io16(c, &e->cca_busy);
        if (m & 128) io16(c, &e->tx_done);
        return true;
    }
    case WALK_SCENE:
        io8(c, &r->d.place);
        return true;
    case WALK_MOVE:
    case WALK_TIME:   // its time is all it says
        return true;
    case WALK_BLOCK:
        io16(c, &r->d.seq);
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

// A block start and a time record carry the time itself, the others 16 bits from it.
static bool absolute(uint8_t type) { return type == WALK_BLOCK || type == WALK_TIME; }

// The type byte has an even number of one bits, the top bit making it so: one flipped bit can then never
// turn a record into another kind of record.
static uint8_t wire_type(uint8_t t) { return (uint8_t)(__builtin_parity(t) ? t | 0x80u : t); }

size_t walk_encode(const walk_rec_t *r, uint32_t base, uint8_t *buf, size_t n)
{
    uint8_t tmp[WALK_REC_MAX];
    walk_rec_t copy = *r;
    io_t c = { tmp, 0, false };
    uint8_t wire = wire_type(r->type);
    io8(&c, &wire);
    if (absolute(r->type)) {
        io32(&c, &copy.t_ms);
    } else {
        int32_t off = (int32_t)(r->t_ms - base);
        if (off > TIME_SPAN_MS || off < -TIME_SPAN_MS) return 0;
        uint16_t dt = (uint16_t)off;
        io16(&c, &dt);
    }
    if (!body(&c, &copy) || c.n + 1 > n) return 0;
    tmp[c.n] = crc8(tmp, c.n);
    memcpy(buf, tmp, c.n + 1);
    return c.n + 1;
}

int walk_decode(const uint8_t *buf, size_t n, uint32_t base, walk_rec_t *out)
{
    // Read from a zero-filled copy: the body says its own length, and may ask past the end.
    uint8_t tmp[WALK_REC_MAX] = { 0 };
    if (!n) return 0;
    if (__builtin_parity(buf[0])) return -1;
    memcpy(tmp, buf, n < sizeof(tmp) ? n : sizeof(tmp));
    memset(out, 0, sizeof(*out));
    io_t c = { tmp, 0, true };
    io8(&c, &out->type);
    out->type &= 0x7F;
    if (absolute(out->type)) {
        io32(&c, &out->t_ms);
    } else {
        uint16_t dt = 0;
        io16(&c, &dt);
        out->t_ms = base + (uint32_t)(int32_t)(int16_t)dt;
    }
    if (out->type == WALK_JAM) {
        if (n <= c.n) return 0;
        out->d.jam.kind = tmp[c.n];                  // the body depends on it
    }
    if (!body(&c, out)) return -1;
    if (c.n + 1 > n) return 0;
    if (crc8(tmp, c.n) != tmp[c.n]) return -1;
    return (int)c.n + 1;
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
enum { PEND_NONE, PEND_SIGHT, PEND_CFO };

void walk_pack_init(walk_pack_t *p, const uint8_t salt[16], walk_slot_t *slot, int nslot, uint8_t *block,
                    walk_next_t next, void *ctx)
{
    memset(p, 0, sizeof(*p));
    memcpy(p->salt, salt, sizeof(p->salt));
    memset(slot, 0, (size_t)nslot * sizeof(*slot));
    p->slot = slot;
    p->nslot = nslot;
    p->block = block;
    p->next = next;
    p->ctx = ctx;
}

static size_t block_start(walk_pack_t *p, uint32_t t, uint8_t *buf)
{
    walk_rec_t b = { .type = WALK_BLOCK, .t_ms = t, .d.seq = p->seq };
    return walk_encode(&b, 0, buf, WALK_REC_MAX);
}

// Puts one record into the block. Nothing that says what is in the file may change unless this is true.
static bool emit(walk_pack_t *p, const walk_rec_t *r)
{
    uint8_t buf[3 * WALK_REC_MAX];
    size_t n = 0, k = 0;
    uint32_t base = p->base;
    if (p->fill) {
        k = walk_encode(r, base, buf, WALK_REC_MAX);
        if (!k) {                                   // too far from the last time: say a new one
            walk_rec_t t = { .type = WALK_TIME, .t_ms = r->t_ms };
            n = walk_encode(&t, 0, buf, WALK_REC_MAX);
            base = r->t_ms;
            k = walk_encode(r, base, buf + n, WALK_REC_MAX);
            if (!k) return false;                   // a type that has no encoding
        }
        if (p->fill + n + k > WALK_BLOCK_LEN) {
            memset(p->block + p->fill, 0, WALK_BLOCK_LEN - p->fill);
            uint8_t *empty = p->next(p->ctx, p->block);
            if (!empty) {
                p->dropped++;
                return false;
            }
            p->block = empty;
            p->fill = 0;
        }
    }
    if (!p->fill) {
        n = block_start(p, r->t_ms, buf);
        base = r->t_ms;
        k = walk_encode(r, base, buf + n, WALK_REC_MAX);
        if (!k) return false;
        p->seq++;
    }
    memcpy(p->block + p->fill, buf, n + k);
    p->fill += n + k;
    p->base = base;
    return true;
}

// The fingerprint says what a device advertises: scrambled too, equal ones stay equal.
static void scramble(const walk_pack_t *p, dc_sighting_t *s)
{
    uint8_t clear[6];
    memcpy(clear, s->id, 6);
    walk_hash_id(p->salt, clear, s->id);
    if (s->fp) {
        uint8_t fp[6] = { (uint8_t)s->fp, (uint8_t)(s->fp >> 8), 'f', 'p' }, h[6];
        walk_hash_id(p->salt, fp, h);
        s->fp = (uint16_t)(h[0] | h[1] << 8);
    }
}

// The sighting a slot holds, with its number and, when `full`, its address.
static bool emit_sight(walk_pack_t *p, int num, const dc_sighting_t *s, uint32_t t, bool full)
{
    walk_rec_t w = { .type = WALK_SIGHTING, .t_ms = t, .num = (uint16_t)num };
    if (full) {
        w.d.sight = *s;
        scramble(p, &w.d.sight);
    } else {
        w.type = (uint8_t)(WALK_SEEN + (num >> 8));
        w.d.sight.rssi = s->rssi;
    }
    return emit(p, &w);
}

static bool emit_cfo(walk_pack_t *p, int num, int32_t hz, uint16_t sigma, uint32_t t, bool linked)
{
    walk_rec_t w = { .type = linked ? WALK_LINK : WALK_CFO, .t_ms = t, .num = (uint16_t)num };
    w.d.cfo.cfo_hz = hz;
    w.d.cfo.sigma_hz = sigma;
    return emit(p, &w);
}

// Stores what thinning held back for a slot: its newest input, with its own time.
static void flush(walk_pack_t *p, int i)
{
    walk_slot_t *s = &p->slot[i];
    if (s->pend == PEND_SIGHT) {
        bool full = s->heard_ms - s->full_ms >= FULL_MS;
        if (!emit_sight(p, i, &s->last, s->heard_ms, full)) return;
        if (full) s->full_ms = s->heard_ms;
        s->kept_rssi = s->last.rssi;
    } else if (s->pend == PEND_CFO) {
        if (!emit_cfo(p, i, s->cfo_hz, s->sigma_hz, s->heard_ms, false)) return;
        s->kept_cfo_hz = s->cfo_hz;
    } else {
        return;
    }
    s->kept_ms = s->heard_ms;
    s->pend = PEND_NONE;
}

static void flush_silent(walk_pack_t *p, uint32_t now_ms)
{
    p->scanned_ms = now_ms;
    for (int i = 0; i < p->nslot; i++) {
        if (p->slot[i].pend && (int32_t)(now_ms - p->slot[i].heard_ms) >= (int32_t)SILENT_MS) flush(p, i);
    }
}

void walk_pack_stop(walk_pack_t *p)
{
    for (int i = 0; i < p->nslot; i++) flush(p, i);
}

static int find(const walk_pack_t *p, const uint8_t id[6])
{
    for (int i = 0; i < p->nslot; i++) {
        if (p->slot[i].used && !memcmp(p->slot[i].last.id, id, 6)) return i;
    }
    return -1;
}

static void pack_sighting(walk_pack_t *p, const dc_sighting_t *sg, uint32_t t)
{
    int i = find(p, sg->id);
    bool fresh = i < 0, close = sg->rssi >= THIN_CLOSE_DBM, news = false;
    dc_sighting_t s = *sg;
    if (fresh) {
        for (int k = i = 0; k < p->nslot; k++) {     // a free number, else the longest silent gives up its own
            if (!p->slot[k].used) { i = k; break; }
            if ((int32_t)(p->slot[k].heard_ms - p->slot[i].heard_ms) < 0) i = k;
        }
        flush(p, i);
    } else {
        const dc_sighting_t *was = &p->slot[i].last;
        // As the core keeps them: a tracker kind or the separated mode, once seen, stays.
        news = (s.tracker_kind && s.tracker_kind != was->tracker_kind) || (s.separated && !was->separated) ||
               s.rotating != was->rotating || s.radio != was->radio;
        if (!s.tracker_kind) s.tracker_kind = was->tracker_kind;
        s.separated |= was->separated;
    }
    walk_slot_t *o = &p->slot[i];
    bool full = fresh || news || t - o->full_ms >= FULL_MS;
    bool keep = full || t - o->kept_ms >= THIN_MS || abs(s.rssi - o->kept_rssi) >= THIN_DB ||
                (close && o->close_scene != p->scene + 1);
    if (keep && emit_sight(p, i, &s, t, full)) {
        if (fresh) *o = (walk_slot_t){ .used = 1 };
        if (full) o->full_ms = t;
        o->kept_ms = t;
        o->kept_rssi = s.rssi;
        if (close) o->close_scene = p->scene + 1;
        o->pend = PEND_NONE;
    } else {
        if (fresh) return;                           // no number without its address in the file
        // News that could not be stored are told at the next sighting.
        if (news) return;
        o->pend = PEND_SIGHT;
    }
    o->last = s;
    o->heard_ms = t;
}

static void pack_cfo(walk_pack_t *p, const walk_rec_t *r)
{
    // An address without a number has no sighting in the file: a replay could do nothing with this.
    int i = find(p, r->d.cfo.id);
    if (i < 0) return;
    walk_slot_t *o = &p->slot[i];
    if (r->d.cfo.linked) flush_silent(p, r->t_ms);   // the old address is silent: store its last sighting
    bool keep = r->d.cfo.linked || !o->has_cfo || r->t_ms - o->kept_ms >= THIN_MS ||
                abs((int)(r->d.cfo.cfo_hz - o->kept_cfo_hz)) >= CFO_MOVED_HZ;
    o->cfo_hz = r->d.cfo.cfo_hz;
    o->sigma_hz = r->d.cfo.sigma_hz;
    o->heard_ms = r->t_ms;
    if (keep && emit_cfo(p, i, o->cfo_hz, o->sigma_hz, r->t_ms, r->d.cfo.linked)) {
        o->has_cfo = 1;
        o->kept_cfo_hz = o->cfo_hz;
        o->kept_ms = r->t_ms;
        o->pend = PEND_NONE;
    } else {
        o->pend = PEND_CFO;
    }
}

static uint8_t jam_diff(const walk_rec_t *a, const walk_rec_t *b)
{
    const jam_wifi_sample_t *w = &a->d.jam.wifi, *x = &b->d.jam.wifi;
    const jam_ed_sample_t *e = &a->d.jam.ed, *f = &b->d.jam.ed;
    bool flags = a->d.jam.tick != b->d.jam.tick || w->sniffing != x->sniffing || w->sent != x->sent ||
                 e->ed_valid != f->ed_valid;
    return (uint8_t)((w->good_frames != x->good_frames) | (w->deauth_frames != x->deauth_frames) << 1 |
                     (w->channel != x->channel) << 2 | flags << 3 | (e->channel != f->channel) << 4 |
                     (e->energy != f->energy) << 5 | (e->cca_busy != f->cca_busy) << 6 |
                     (e->tx_done != f->tx_done) << 7);
}

static void pack_jam(walk_pack_t *p, const walk_rec_t *r)
{
    walk_rec_t w = *r;
    bool full = !p->jam_set || r->t_ms - p->jam_full_ms >= JAM_FULL_MS;
    if (!full) {
        w.type = WALK_JAM_DIFF;
        w.d.jam.mask = jam_diff(r, &p->jam);
    }
    if (!emit(p, &w)) return;
    if (full) p->jam_full_ms = r->t_ms;
    p->jam_set = true;
    p->jam = *r;
}

void walk_pack(walk_pack_t *p, const walk_rec_t *r)
{
    if (r->t_ms - p->scanned_ms >= 1000u) flush_silent(p, r->t_ms);
    walk_rec_t c = *r;
    switch (c.type) {
    case WALK_SIGHTING: pack_sighting(p, &r->d.sight, r->t_ms); return;
    case WALK_CFO:      pack_cfo(p, r); return;
    case WALK_JAM:
        if (c.d.jam.kind == WALK_JAM_C6) {
            pack_jam(p, r);
            return;
        }
        break;
    case WALK_SCENE:    p->scene++; break;
    case WALK_PEER:     scramble(p, &c.d.sight); break;
    case WALK_TRUST:    walk_hash_id(p->salt, r->d.trust.id, c.d.trust.id); break;
    default:            break;   // no address in any other record
    }
    emit(p, &c);
}

// ---------------------------------------------------------------- reading
bool walk_read_init(walk_read_t *rd, const uint8_t *buf, size_t n)
{
    static const uint8_t header[WALK_HEADER_LEN] = WALK_MAGIC;
    memset(rd, 0, sizeof(*rd));
    if (memcmp(buf, header, n < WALK_HEADER_LEN ? n : WALK_HEADER_LEN)) return false;
    rd->buf = buf;
    rd->n = n;
    rd->pos = WALK_HEADER_LEN;
    rd->cut = n < WALK_HEADER_LEN;
    return true;
}

// After a loss no number and no sample can be trusted until it is told again in full.
static void forget(walk_read_t *rd)
{
    memset(rd->num, 0, sizeof(rd->num));
    rd->jam_set = false;
}

static void merge_jam(walk_rec_t *to, const walk_rec_t *d)
{
    uint8_t m = d->d.jam.mask;
    jam_wifi_sample_t *w = &to->d.jam.wifi;
    jam_ed_sample_t *e = &to->d.jam.ed;
    if (m & 1) w->good_frames = d->d.jam.wifi.good_frames;
    if (m & 2) w->deauth_frames = d->d.jam.wifi.deauth_frames;
    if (m & 4) w->channel = d->d.jam.wifi.channel;
    if (m & 8) {
        to->d.jam.tick = d->d.jam.tick;
        w->sniffing = d->d.jam.wifi.sniffing;
        w->sent = d->d.jam.wifi.sent;
        e->ed_valid = d->d.jam.ed.ed_valid;
    }
    if (m & 16) e->channel = d->d.jam.ed.channel;
    if (m & 32) e->energy = d->d.jam.ed.energy;
    if (m & 64) e->cca_busy = d->d.jam.ed.cca_busy;
    if (m & 128) e->tx_done = d->d.jam.ed.tx_done;
    to->t_ms = d->t_ms;
}

bool walk_read_next(walk_read_t *rd, walk_rec_t *out)
{
    while (rd->pos < rd->n) {
        size_t in = (rd->pos - WALK_HEADER_LEN) % WALK_BLOCK_LEN;
        size_t next = rd->pos - in + WALK_BLOCK_LEN;
        size_t end = next < rd->n ? next : rd->n;
        walk_rec_t r;
        int k = -1;
        if (!rd->buf[rd->pos] && in) {
            size_t i = rd->pos;                      // the fill behind the last record is all zero
            while (i < end && !rd->buf[i]) i++;
            if (i == end) { rd->pos = next; continue; }
        } else {
            k = walk_decode(rd->buf + rd->pos, end - rd->pos, rd->base, &r);
        }
        if (k == 0 && end == rd->n && next > rd->n) {
            rd->cut = true;                          // the file ends inside a record
            return false;
        }
        if (k <= 0 || (r.type == WALK_BLOCK) != !in) {
            rd->damaged++;
            forget(rd);
            rd->pos = next;                          // the next block starts afresh
            continue;
        }
        rd->pos += (size_t)k;
        switch (r.type) {
        case WALK_BLOCK:
            if (rd->have_seq && r.d.seq != (uint16_t)(rd->seq + 1)) {
                rd->gaps++;
                forget(rd);
            }
            rd->have_seq = true;
            rd->seq = r.d.seq;
            rd->base = r.t_ms;
            continue;
        case WALK_TIME:
            rd->base = r.t_ms;
            continue;
        case WALK_SIGHTING:
            if (r.num < WALK_SLOTS_MAX) {
                rd->num[r.num].set = true;
                rd->num[r.num].sight = r.d.sight;
            }
            break;
        case WALK_SEEN:
        case WALK_SEEN + 1: {
            if (!rd->num[r.num].set) { rd->skipped++; continue; }
            int8_t rssi = r.d.sight.rssi;
            r.type = WALK_SIGHTING;
            r.d.sight = rd->num[r.num].sight;
            r.d.sight.rssi = rssi;
            break;
        }
        case WALK_CFO:
        case WALK_LINK:
            if (r.num >= WALK_SLOTS_MAX || !rd->num[r.num].set) { rd->skipped++; continue; }
            r.type = WALK_CFO;
            r.d.cfo.radio = (uint8_t)rd->num[r.num].sight.radio;
            memcpy(r.d.cfo.id, rd->num[r.num].sight.id, 6);
            break;
        case WALK_JAM:
            if (r.d.jam.kind == WALK_JAM_C6) {
                rd->jam = r;
                rd->jam_set = true;
            }
            break;
        case WALK_JAM_DIFF:
            if (!rd->jam_set) { rd->skipped++; continue; }
            merge_jam(&rd->jam, &r);
            r = rd->jam;
            break;
        default:
            break;
        }
        *out = r;
        return true;
    }
    return false;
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
