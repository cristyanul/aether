// Replays a walk recording (main/walk_rec.h) through the detection cores of the firmware.
// Build and run it with tools/replay.sh.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "replay.h"
#include "event_log.h"   // evlog_tracker_name

typedef struct {
    dc_state_t det;
    jam_state_t jam;
    lte_state_t lte;
    replay_opt_t opt;
    replay_sink_t sink;
    void *ctx;
    uint32_t t;            // the latest time seen: the tasks' records are not strictly in order
    // Trusted until restart on the device: applied when the address is first heard.
    struct { uint8_t id[6], flags; } session[DC_MAX_DEVICES];
    int nsession;
    lte_baseline_rec_t base[LTE_MAX_BASELINE], susp[LTE_MAX_SUSPECTS];
    int nbase, nsusp;
    uint8_t threat[DC_MAX_DEVICES][6];
    int nthreat;
    bool kind[DC_TRK_COUNT], jammed, alert;
    uint8_t jam_band;
    uint16_t jam_secs;
    uint32_t expired_ms;
    bool stays[DC_MAX_DEVICES];   // the address in this slot of the detector is heard again soon
    bool crowded;
    uint32_t crowded_ms;
} replay_t;

static void emit(replay_t *p, uint8_t type, uint32_t t, const uint8_t *id, const uint8_t *old, int a, int b, int c)
{
    replay_ev_t e;
    memset(&e, 0, sizeof(e));
    e.type = type; e.t_ms = t; e.a = a; e.b = b; e.c = c;
    if (id) memcpy(e.id, id, 6);
    if (old) memcpy(e.old, old, 6);
    p->sink(p->ctx, &e);
}

// What the detector task does after an input, and what changed by it.
static void judge(replay_t *p, uint32_t t)
{
    static dc_threat_t th[DC_MAX_DEVICES];
    dc_score(&p->det, t);
    int n = dc_threats(&p->det, th, DC_MAX_DEVICES);
    for (int i = 0; i < n; i++) {
        int j = 0;
        while (j < p->nthreat && memcmp(p->threat[j], th[i].id, 6)) j++;
        if (j == p->nthreat) emit(p, RP_FOLLOWER, t, th[i].id, NULL, th[i].radio, th[i].tracker_kind, 0);
    }
    for (int j = 0; j < p->nthreat; j++) {
        int i = 0;
        while (i < n && memcmp(p->threat[j], th[i].id, 6)) i++;
        if (i == n) emit(p, RP_FOLLOWER_END, t, p->threat[j], NULL, 0, 0, 0);
    }
    for (int i = 0; i < n; i++) memcpy(p->threat[i], th[i].id, 6);
    p->nthreat = n;

    dc_kind_alert_t ka[DC_TRK_COUNT];
    int nk = dc_kind_alerts(&p->det, ka, DC_TRK_COUNT);
    bool now[DC_TRK_COUNT] = { false };
    for (int i = 0; i < nk; i++) {
        now[ka[i].kind] = true;
        if (!p->kind[ka[i].kind]) emit(p, RP_KIND, t, NULL, NULL, ka[i].kind, ka[i].present, ka[i].baseline);
    }
    for (int k = 1; k < DC_TRK_COUNT; k++) {
        if (p->kind[k] && !now[k]) emit(p, RP_KIND_END, t, NULL, NULL, k, 0, 0);
        p->kind[k] = now[k];
    }
}

// How soon the next record of an address follows while it is on the air. walk_rec.c stores one every 9 s
// (THIN_MS) and the newest one once it has been silent for 10 s (SILENT_MS): at most one wait after the other.
#define PACK_THIN_MS   9000
#define PACK_SILENT_MS 10000
#define STAYS_MS       (PACK_THIN_MS + PACK_SILENT_MS)

// A full detector forgets what is worth least, and mostly the one heard longest ago among equals. Thinning
// makes one that is still around look up to 9 s older than on the device, while one that has left keeps its
// exact last time, and would outlast it.
// So an address that is heard again soon counts as heard just now: a thousandth of its age, which puts it
// after every one that has left and keeps the order among those around, as the core needs to choose.
static void take_in(replay_t *p, const dc_sighting_t *s, uint32_t t)
{
    dc_state_t *det = &p->det;
    uint32_t was[DC_MAX_DEVICES];
    bool near[DC_MAX_DEVICES];
    for (int i = 0; i < det->ndev; i++) {
        const dc_dev_t *d = &det->dev[i];
        was[i] = d->last_seen_ms;
        near[i] = d->in_prev_scene || d->in_curr_scene || d->scenes_survived;
        if (p->stays[i]) det->dev[i].last_seen_ms = t - (t - was[i]) / 1000u;
    }
    dc_ingest(det, s, t);
    int slot = (int)(dc_find(det, s->id) - det->dev);
    // One that was close and heard this recently had to go: the device may have forgotten one that is still around
    // in its place. One that was not close is no loss: nothing about it counts towards a follower.
    if (!p->crowded && near[slot] && t - was[slot] <= STAYS_MS) {
        p->crowded = true;
        p->crowded_ms = t;
    }
    p->stays[slot] = false;
    for (int i = 0; i < det->ndev; i++) {
        if (i != slot) det->dev[i].last_seen_ms = was[i];
    }
}

static void sighting(replay_t *p, const dc_sighting_t *s, uint32_t t)
{
    bool fresh = !dc_find(&p->det, s->id);
    if (fresh && p->det.ndev == DC_MAX_DEVICES) take_in(p, s, t);
    else dc_ingest(&p->det, s, t);
    for (int i = 0; fresh && i < p->nsession; i++) {
        if (memcmp(p->session[i].id, s->id, 6)) continue;
        dc_find(&p->det, s->id)->flags |= p->session[i].flags;
        p->session[i] = p->session[--p->nsession];
        break;
    }
}

// The record holds what the core held after the report, so it is taken as it is, not averaged in. And the
// replay links only on a report on which the device linked: what thinning leaves out must not add links.
// shortcut: a looser link rule tried here shows no new links; record every report when that is wanted.
static void cfo(replay_t *p, const walk_rec_t *r)
{
    dc_dev_t *d = dc_find(&p->det, r->d.cfo.id);
    if (!d) return;
    d->has_cfo = false;
    bool hold = !r->d.cfo.linked && !(d->flags & DC_F_LINKED);
    if (hold) d->flags |= DC_F_LINKED;
    bool linked = dc_ingest_cfo(&p->det, (dc_radio_t)r->d.cfo.radio, r->d.cfo.id, r->d.cfo.cfo_hz,
                                r->d.cfo.sigma_hz, r->t_ms);
    if (hold) d->flags &= (uint8_t)~DC_F_LINKED;
    if (!linked) return;
    for (int i = 0; i < p->det.ndev; i++) {
        if (p->det.dev[i].heir == d - p->det.dev + 1) {
            emit(p, RP_CFO_LINK, r->t_ms, d->id, p->det.dev[i].id, 0, 0, 0);
        }
    }
}

static void lte_op(replay_t *p, const walk_rec_t *r)
{
    lte_state_t *l = &p->lte;
    uint32_t t = r->t_ms;
    switch (r->d.lte.op) {
    case WALK_LTE_START:
        lte_import_baseline(l, p->base, p->nbase, t);
        lte_import_suspects(l, p->susp, p->nsusp);
        l->learning      = r->d.lte.flags & WALK_LTE_LEARNING;
        l->scan_learning = r->d.lte.flags & WALK_LTE_SCANNING;
        l->learn_scanned = r->d.lte.flags & WALK_LTE_SCANNED;
        l->learn_until_ms = t + r->d.lte.left_ms;
        l->learn_max_ms   = t + r->d.lte.max_ms;
        break;
    case WALK_LTE_LEARN:     lte_begin_safe(l, t, r->d.lte.left_ms); break;
    case WALK_LTE_LINK_LOST: l->learning = l->scan_learning = false; break;
    case WALK_LTE_REGION:    lte_new_region(l); break;
    case WALK_LTE_REBOOT:    l->has_progress = false; break;
    default: break;
    }
}

static void jam_sample(replay_t *p, const walk_rec_t *r)
{
    if (r->d.jam.kind == WALK_JAM_SWEEP) {
        jam_feed_sdr(&p->jam, &r->d.jam.sdr, r->t_ms);
        return;
    }
    jam_feed_wifi(&p->jam, &r->d.jam.wifi, r->t_ms);
    jam_feed_ed(&p->jam, &r->d.jam.ed, r->t_ms);
    if (!r->d.jam.tick) return;
    jam_tick(&p->jam, r->t_ms);
    jam_status_t st;
    jam_get_status(&p->jam, &st);
    if (st.jammed) { p->jam_band = st.band; p->jam_secs = st.duration_s; }
    if (st.jammed && !p->jammed) emit(p, RP_JAM, r->t_ms, NULL, NULL, st.band, 0, 0);
    if (!st.jammed && p->jammed) emit(p, RP_JAM_END, r->t_ms, NULL, NULL, p->jam_band, p->jam_secs, 0);
    p->jammed = st.jammed;
}

static void jam_start(jam_state_t *s, const walk_rec_t *r)
{
    s->learning       = r->d.jstart.learning;
    s->learn_until_ms = r->t_ms + r->d.jstart.left_ms;
    s->base_frames    = r->d.jstart.base_frames;
    s->base_secs      = r->d.jstart.base_secs;
    s->usual          = r->d.jstart.usual;
    s->sdr_floor      = r->d.jstart.sdr_floor;
    s->sdr_floor_set  = r->d.jstart.sdr_set;
    s->abnormal_boot  = r->d.jstart.abnormal;
    memcpy(s->good_base, r->d.jstart.good_base, sizeof(s->good_base));
    memcpy(s->good_base_set, r->d.jstart.good_set, sizeof(s->good_base_set));
    memcpy(s->ed_base, r->d.jstart.ed_base, sizeof(s->ed_base));
    memcpy(s->ed_base_set, r->d.jstart.ed_set, sizeof(s->ed_base_set));
}

static void det_start(replay_t *p, const walk_rec_t *r)
{
    p->det.safe_until_ms = r->t_ms + r->d.det.safe_left_ms;
    p->det.safe_keep = r->d.det.safe_keep;
    p->det.scene_started_ms = r->t_ms - r->d.det.scene_age_ms;
    memcpy(p->det.kind_baseline, r->d.det.baseline, sizeof(p->det.kind_baseline));
}

static void trust(replay_t *p, const walk_rec_t *r)
{
    if (r->d.trust.stored) {
        if (p->det.nallow == DC_ALLOW_MAX) return;
        memcpy(p->det.allow[p->det.nallow].id, r->d.trust.id, 6);
        p->det.allow[p->det.nallow++].user = r->d.trust.user;
    } else if (p->nsession < DC_MAX_DEVICES) {
        memcpy(p->session[p->nsession].id, r->d.trust.id, 6);
        p->session[p->nsession++].flags = r->d.trust.flags & (DC_F_ALLOW | DC_F_KEEP | DC_F_DENY);
    }
}

static void apply(replay_t *p, const walk_rec_t *r)
{
    uint32_t t = r->t_ms;
    // With another scene length the device's scene ends say nothing: close them on our own clock. After a
    // few empty scenes nothing changes any more, so a jump in time costs no more than that.
    for (int i = 0; p->opt.scene_ms && p->t - p->det.scene_started_ms >= p->opt.scene_ms; i++) {
        if (i == 4) {
            p->det.scene_started_ms = p->t;
            break;
        }
        uint32_t end = p->det.scene_started_ms + p->opt.scene_ms;
        dc_scene_tick(&p->det, end);
        judge(p, end);
    }
    switch (r->type) {
    case WALK_SIGHTING: sighting(p, &r->d.sight, t); break;
    case WALK_CFO:      cfo(p, r); break;
    case WALK_SCENE:
        dc_hint_place(&p->det, (place_t)r->d.place);   // with a scene length of our own: for our next scene
        if (!p->opt.scene_ms) dc_scene_tick(&p->det, t);
        break;
    case WALK_PEER:
        dc_ingest_peer(&p->det, r->d.sight.id, r->d.sight.tracker_kind, r->d.sight.fp, r->d.sight.rssi, t);
        break;
    case WALK_SHIFT:
        dc_shift_cfo(&p->det, r->d.shift_ppb);
        for (int i = 0; i < p->det.ndev; i++) {   // shift after shift must not run past 32 bits
            int32_t *hz = &p->det.dev[i].cfo_hz;
            if (*hz > 1 << 24) *hz = 1 << 24;
            if (*hz < -(1 << 24)) *hz = -(1 << 24);
        }
        break;
    case WALK_MOVE:
        dc_hint_macro_move(&p->det);
        emit(p, RP_MOVE, t, NULL, NULL, 0, 0, 0);
        break;
    case WALK_CELL:     lte_ingest_cell(&p->lte, &r->d.cell, t); break;
    case WALK_SCAN_END: {
        if (r->d.scan.has_progress) lte_scan_progress(&p->lte, r->d.scan.progress);
        uint8_t newly = lte_on_scan_end(&p->lte, r->d.scan.ncells, t);
        if (lte_take_macro_move(&p->lte)) emit(p, RP_LTE_MOVE, t, NULL, NULL, 0, 0, 0);
        if (newly) emit(p, RP_LTE, t, NULL, NULL, p->lte.top_anom.band, p->lte.top_anom.pci, newly);
        break;
    }
    case WALK_LTE:      lte_op(p, r); break;
    case WALK_BASE:
        if (r->d.base.suspect && p->nsusp < LTE_MAX_SUSPECTS) p->susp[p->nsusp++] = r->d.base.rec;
        else if (!r->d.base.suspect && p->nbase < LTE_MAX_BASELINE) p->base[p->nbase++] = r->d.base.rec;
        break;
    case WALK_JAM:       jam_sample(p, r); break;
    case WALK_START_JAM: jam_start(&p->jam, r); break;
    case WALK_START_DET: det_start(p, r); break;
    case WALK_TRUST:     trust(p, r); break;
    default: break;
    }
    judge(p, p->t);
    if (p->t - p->expired_ms >= 3000u) {   // as the device's UART task does
        p->expired_ms = p->t;
        lte_expire(&p->lte, p->t);
    }
}

// What a file may claim is bounded before it reaches a core.
#define DAY_MS 86400000u
static bool in_range(const walk_rec_t *r)
{
    switch (r->type) {
    case WALK_SIGHTING:
    case WALK_PEER:
        return (unsigned)r->d.sight.radio <= DC_RADIO_WIFI && r->d.sight.tracker_kind < DC_TRK_COUNT;
    case WALK_CFO:       return r->d.cfo.radio <= DC_RADIO_WIFI;
    case WALK_SCENE:     return r->d.place <= PLACE_NEW;
    // The core multiplies it by 244; a real correction is a few tens of thousands.
    case WALK_SHIFT:     return r->d.shift_ppb >= -1000000 && r->d.shift_ppb <= 1000000;
    case WALK_LTE:       return r->d.lte.op <= WALK_LTE_REBOOT && r->d.lte.left_ms <= DAY_MS && r->d.lte.max_ms <= DAY_MS;
    case WALK_START_DET: return r->d.det.safe_left_ms <= DAY_MS && r->d.det.scene_age_ms <= DAY_MS;
    case WALK_START_JAM: return r->d.jstart.left_ms <= DAY_MS && r->d.jstart.usual >= 0 && r->d.jstart.usual <= 1e6f;
    default:             return true;
    }
}

typedef struct { walk_rec_t r; int32_t at; uint32_t order; bool stays; } item_t;

static int by_time(const void *a, const void *b)
{
    const item_t *x = a, *y = b;
    if (x->at != y->at) return x->at < y->at ? -1 : 1;
    return x->order < y->order ? -1 : x->order > y->order;
}


typedef struct { uint8_t id[6]; uint32_t i; } heard_t;

static int by_id(const void *a, const void *b)
{
    const heard_t *x = a, *y = b;
    int c = memcmp(x->id, y->id, 6);
    if (c) return c;
    return x->i < y->i ? -1 : x->i > y->i;
}

// The address of a record that hears a device, or NULL.
static const uint8_t *heard_id(const walk_rec_t *r)
{
    if (r->type == WALK_SIGHTING) return r->d.sight.id;
    return r->type == WALK_CFO ? r->d.cfo.id : NULL;
}

bool replay_run(const uint8_t *buf, size_t n, const replay_opt_t *opt, replay_sink_t sink, void *ctx,
                replay_sum_t *sum)
{
    static walk_read_t rd;
    static replay_t p;
    memset(sum, 0, sizeof(*sum));
    if (!walk_read_init(&rd, buf, n)) return false;

    // First all of it, in the order of the file, which is the order the numbers were given in. Then by time:
    // what thinning held back stands later in the file than it happened.
    item_t *item = NULL;
    size_t count = 0, room = 0, nheard = 0;
    walk_rec_t r;
    uint32_t first = 0;
    while (walk_read_next(&rd, &r)) {
        if (!in_range(&r)) continue;
        if (count == room) {
            room = room ? room * 2 : 4096;
            item_t *more = realloc(item, room * sizeof(*item));
            if (!more) {
                free(item);
                return false;
            }
            item = more;
        }
        if (!count) first = r.t_ms;
        item[count] = (item_t){ r, (int32_t)(r.t_ms - first), (uint32_t)count, false };
        count++;
    }
    sum->used = rd.pos < n ? rd.pos : n;
    sum->cut = rd.cut;
    sum->damaged = rd.damaged;
    sum->gaps = rd.gaps;
    sum->skipped = rd.skipped;
    sum->records = (uint32_t)count;
    if (count) qsort(item, count, sizeof(*item), by_time);

    memset(&p, 0, sizeof(p));
    dc_init(&p.det);
    jam_init(&p.jam);
    lte_init(&p.lte);
    p.opt = *opt;
    p.sink = sink;
    p.ctx = ctx;
    if (opt->persist) p.det.persist_scenes = (uint8_t)opt->persist;
    if (opt->close_dbm) p.det.rssi_close = (int8_t)opt->close_dbm;
    if (opt->scene_ms) p.det.scene_ms = opt->scene_ms;

    // Each address's records side by side, to count them and to know which is heard again.
    heard_t *heard = count ? malloc(count * sizeof(*heard)) : NULL;
    if (count && !heard) {
        free(item);
        return false;
    }
    for (size_t i = 0; i < count; i++) {
        const uint8_t *id = heard_id(&item[i].r);
        if (!id) continue;
        memcpy(heard[nheard].id, id, 6);
        heard[nheard++].i = (uint32_t)i;
    }
    if (nheard) qsort(heard, nheard, sizeof(*heard), by_id);
    for (size_t i = 0; i < nheard; i++) {
        sum->addresses += !i || memcmp(heard[i].id, heard[i - 1].id, 6);
        if (i + 1 < nheard && !memcmp(heard[i].id, heard[i + 1].id, 6)) {
            item_t *now = &item[heard[i].i];
            now->stays = (int64_t)item[heard[i + 1].i].at - now->at <= STAYS_MS;
        }
    }
    if (count) p.t = p.expired_ms = p.det.scene_started_ms = item[0].r.t_ms;
    for (size_t i = 0; i < count; i++) {
        const walk_rec_t *w = &item[i].r;
        if ((int32_t)(w->t_ms - p.t) > 0) {
            if (p.alert) sum->alert_ms += w->t_ms - p.t;
            p.t = w->t_ms;
        }
        apply(&p, w);
        const uint8_t *id = heard_id(w);
        const dc_dev_t *d = id ? dc_find(&p.det, id) : NULL;
        if (d) p.stays[d - p.det.dev] = item[i].stays;
        p.alert = p.nthreat || p.jammed || lte_has_anomaly(&p.lte);
        for (int k = 0; k < DC_TRK_COUNT; k++) p.alert = p.alert || p.kind[k];
    }
    sum->crowded = p.crowded;
    sum->crowded_ms = p.crowded_ms;
    if (count) sum->duration_ms = (uint32_t)((int64_t)item[count - 1].at - item[0].at);
    free(heard);
    free(item);
    return true;
}

#ifndef REPLAY_NO_MAIN
static uint32_t s_first;
static bool     s_any;

static void print_id(const uint8_t id[6])
{
    printf("%02x%02x%02x%02x%02x%02x", id[0], id[1], id[2], id[3], id[4], id[5]);
}

static const char *bands(int mask)
{
    static char s[32];
    snprintf(s, sizeof(s), "%s%s%s", mask & JAM_BAND_WIFI ? "wifi " : "", mask & JAM_BAND_154 ? "802.15.4 " : "",
             mask & JAM_BAND_SDR ? "sdr " : "");
    return s;
}

static void print_event(void *ctx, const replay_ev_t *e)
{
    (void)ctx;
    uint32_t s = (e->t_ms - s_first) / 1000u;
    printf("%3u:%02u  ", (unsigned)(s / 60), (unsigned)(s % 60));
    switch (e->type) {
    case RP_FOLLOWER:
        printf("follower raised   ");
        print_id(e->id);
        printf("  %s, tracker %s\n", e->a == DC_RADIO_BLE ? "ble" : "wifi", evlog_tracker_name((uint8_t)e->b));
        break;
    case RP_FOLLOWER_END:
        printf("follower cleared  ");
        print_id(e->id);
        printf("\n");
        break;
    case RP_KIND:
        printf("tracker alert     %s: %d close, %d expected\n", evlog_tracker_name((uint8_t)e->a), e->b, e->c);
        break;
    case RP_KIND_END: printf("tracker alert over  %s\n", evlog_tracker_name((uint8_t)e->a)); break;
    case RP_CFO_LINK:
        printf("cfo link          ");
        print_id(e->id);
        printf(" takes over ");
        print_id(e->old);
        printf("\n");
        break;
    case RP_MOVE:     printf("macro move        (as the device saw it)\n"); break;
    case RP_LTE_MOVE: printf("LTE move          (replayed towers)\n"); break;
    case RP_LTE:
        printf("LTE flags         band %d, pci %d:%s%s%s\n", e->a, e->b,
               e->c & LTE_ANOM_STRONG_UNKNOWN ? " strong-unknown" : "",
               e->c & LTE_ANOM_TAC_MISMATCH ? " tac-mismatch" : "",
               e->c & LTE_ANOM_FOLLOWING_CELL ? " following" : "");
        break;
    case RP_JAM:     printf("jam start         %s\n", bands(e->a)); break;
    case RP_JAM_END: printf("jam end           %safter %d s\n", bands(e->a), e->b); break;
    default: printf("?\n"); break;
    }
}

static int usage(void)
{
    fprintf(stderr, "usage: replay.sh FILE [--persist N] [--close DBM] [--scene MS]\n");
    return 2;
}

int main(int argc, char **argv)
{
    replay_opt_t opt = { 0 };
    const char *path = NULL;
    for (int i = 1; i < argc; i++) {
        if (argv[i][0] != '-') {
            if (path) return usage();
            path = argv[i];
            continue;
        }
        if (i + 1 >= argc) return usage();
        char *end;
        long v = strtol(argv[i + 1], &end, 10);
        if (*end || end == argv[i + 1]) return usage();
        if (!strcmp(argv[i], "--persist") && v >= 1 && v <= 255) opt.persist = (int)v;
        else if (!strcmp(argv[i], "--close") && v >= -127 && v <= -1) opt.close_dbm = (int)v;
        else if (!strcmp(argv[i], "--scene") && v >= 1000 && v <= 3600000) opt.scene_ms = (uint32_t)v;
        else return usage();
        i++;
    }
    if (!path) return usage();
    FILE *f = fopen(path, "rb");
    if (!f) {
        perror(path);
        return 1;
    }
    static uint8_t buf[4u << 20];   // the device writes at most 384 KB
    size_t n = fread(buf, 1, sizeof(buf), f);
    fclose(f);

    if (n >= 4 && (!memcmp(buf, "AEW1", 4) || !memcmp(buf, "AEW2", 4))) {
        fprintf(stderr, "%s: recorded by an older firmware, in a format this tool no longer reads. "
                "Replay it with the source tree of that version.\n", path);
        return 1;
    }
    walk_read_t rd;
    walk_rec_t first;
    if (walk_read_init(&rd, buf, n) && walk_read_next(&rd, &first)) {   // the first block's time
        s_first = first.t_ms;
        s_any = true;
    }
    replay_sum_t sum;
    if (!replay_run(buf, n, &opt, print_event, NULL, &sum)) {
        fprintf(stderr, "%s: not a walk recording\n", path);
        return 1;
    }
    if (sum.cut) printf("The file is cut off after byte %zu; replayed up to there.\n", sum.used);
    if (sum.damaged || sum.gaps) {
        printf("%u damaged and %u missing blocks were passed over; %u records that depended on them were dropped. "
               "Links after this point can be wrong.\n",
               (unsigned)sum.damaged, (unsigned)sum.gaps, (unsigned)sum.skipped);
    }
    if (sum.crowded) {
        uint32_t s = (sum.crowded_ms - s_first) / 1000u;
        printf("Too many close addresses were around within a few seconds, first at %u:%02u: the detector holds %d "
               "addresses, so it forgot some of them. Device and replay can differ from there on: the replay can also "
               "raise a follower that the device had lost.\n", (unsigned)(s / 60), (unsigned)(s % 60), DC_MAX_DEVICES);
    }
    if (!s_any) printf("No records.\n");
    printf("\n%u addresses (a device that changes its address counts more than once), %.1f min, "
           "%.1f min under alert, %u records\n",
           (unsigned)sum.addresses, sum.duration_ms / 60000.0, sum.alert_ms / 60000.0, (unsigned)sum.records);
    printf("A replay starts without the history of the device: devices heard before the recording, the scans "
           "the LTE guard had built up and a jam alarm already standing are not in it.\n");
    printf("Sightings are thinned in the file, so a device near the close limit or a crowded place can be "
           "judged differently than on the device.\n");
    printf("A replay shows only the links between changing addresses that the device made on the walk. Other link "
           "thresholds cannot be tried in a replay.\n");
    return 0;
}
#endif
