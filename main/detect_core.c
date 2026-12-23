#include "detect_core.h"

void dc_init(dc_state_t *s)
{
    memset(s, 0, sizeof(*s));
    s->rssi_close     = -70;
    s->scene_ms       = 45000;
    s->persist_scenes = 3;        // scene changes a device must survive to flag
    s->jaccard_pct    = 50;
    s->peer_ttl_ms    = 60000;    // a swarm peer's threat report stays live 60s
}

// Drop peer reports older than the TTL (compact in place).
static void peer_prune(dc_state_t *s, uint32_t now_ms)
{
    for (int i = 0; i < s->npeer; ) {
        if (now_ms - s->peer[i].last_ms > s->peer_ttl_ms) {
            s->peer[i] = s->peer[--s->npeer];
        } else {
            i++;
        }
    }
}

void dc_ingest_peer(dc_state_t *s, const uint8_t id[6], uint8_t kind,
                    uint16_t fp, int8_t rssi, uint32_t now_ms)
{
    peer_prune(s, now_ms);
    for (int i = 0; i < s->npeer; i++) {           // upsert by id
        if (memcmp(s->peer[i].id, id, 6) == 0) {
            s->peer[i].fp = fp; s->peer[i].tracker_kind = kind;
            s->peer[i].rssi = rssi; s->peer[i].last_ms = now_ms;
            return;
        }
    }
    dc_peer_t *p;
    if (s->npeer < DC_PEER_MAX) {
        p = &s->peer[s->npeer++];
    } else {                                        // evict the stalest
        int o = 0;
        for (int i = 1; i < s->npeer; i++)
            if (s->peer[i].last_ms < s->peer[o].last_ms) o = i;
        p = &s->peer[o];
    }
    memset(p, 0, sizeof(*p));
    memcpy(p->id, id, 6);
    p->fp = fp; p->tracker_kind = kind; p->rssi = rssi; p->last_ms = now_ms;
}

dc_dev_t *dc_find(dc_state_t *s, const uint8_t id[6])
{
    for (int i = 0; i < s->ndev; i++) {
        if (memcmp(s->dev[i].id, id, 6) == 0) return &s->dev[i];
    }
    return NULL;
}

// Evict the stalest record (oldest last_seen) to make room. A DC_F_KEEP record
// goes only when nothing else is left.
static dc_dev_t *evict_one(dc_state_t *s)
{
    int oldest = 0;
    for (int i = 1; i < s->ndev; i++) {
        int keep = s->dev[i].flags & DC_F_KEEP, okeep = s->dev[oldest].flags & DC_F_KEEP;
        if (keep < okeep ||
            (keep == okeep && s->dev[i].last_seen_ms < s->dev[oldest].last_seen_ms)) oldest = i;
    }
    return &s->dev[oldest];
}

static int allow_index(const dc_state_t *s, const uint8_t id[6])
{
    for (int i = 0; i < s->nallow; i++) {
        if (memcmp(s->allow[i].id, id, 6) == 0) return i;
    }
    return -1;
}

static void allow_remove(dc_state_t *s, int i)
{
    // Shift the tail down over this slot, so the order stays oldest first.
    memmove(&s->allow[i], &s->allow[i + 1], (size_t)(s->nallow - i - 1) * sizeof(s->allow[0]));
    s->nallow--;
}

// Caller checks that there is room and that the id is not stored yet.
static void allow_append(dc_state_t *s, const uint8_t id[6], uint8_t user)
{
    memcpy(s->allow[s->nallow].id, id, 6);
    s->allow[s->nallow++].user = user;
}

// Store a learned device. A full list gives up its oldest learned entry that is
// not around any more, so old entries cannot block learning for good.
static void learn_store(dc_state_t *s, const uint8_t id[6])
{
    if (s->nallow == DC_ALLOW_MAX) {
        for (int i = 0; i < s->nallow; i++) {
            if (!s->allow[i].user && !dc_find(s, s->allow[i].id)) {
                allow_remove(s, i);
                break;
            }
        }
        if (s->nallow == DC_ALLOW_MAX) return;
    }
    allow_append(s, id, 0);
    s->allow_learned = true;
}

void dc_ingest(dc_state_t *s, const dc_sighting_t *sg, uint32_t now_ms)
{
    dc_dev_t *d = dc_find(s, sg->id);
    if (!d) {
        if (s->ndev < DC_MAX_DEVICES) {
            d = &s->dev[s->ndev++];
        } else {
            d = evict_one(s);
        }
        memset(d, 0, sizeof(*d));
        memcpy(d->id, sg->id, 6);
        d->radio        = sg->radio;
        d->fp           = sg->fp;
        d->tracker_kind = sg->tracker_kind;
        d->separated    = sg->separated;
        d->rotating     = sg->rotating;
        d->rssi_ewma    = sg->rssi;
        d->first_seen_ms = now_ms;
        if (allow_index(s, sg->id) >= 0) d->flags |= DC_F_ALLOW;
    }
    // EWMA proximity: ewma += (rssi - ewma)/4
    d->rssi_ewma = (int8_t)(d->rssi_ewma + (sg->rssi - d->rssi_ewma) / 4);
    d->last_seen_ms = now_ms;
    if (d->sightings < 0xFFFF) d->sightings++;
    if (sg->tracker_kind != DC_TRK_NONE) d->tracker_kind = sg->tracker_kind;
    if (sg->separated) d->separated = 1;   // sticky: once seen separated, stays separated
    d->in_curr_scene |= (sg->rssi >= s->rssi_close) ? 1 : 0;
    // Auto-learn: trust devices seen close during a safe window. Wraparound-safe
    // (see dc_due_scene / peer_prune): the raw uint32 ms counter wraps every
    // ~49.7 days, so compare via signed subtraction, not an absolute `now < until`.
    if ((int32_t)(now_ms - s->safe_until_ms) < 0 && sg->rssi >= s->rssi_close &&
        !(d->flags & DC_F_DENY)) {
        d->flags |= DC_F_ALLOW;
        if (s->safe_keep && !d->rotating && allow_index(s, d->id) < 0) learn_store(s, d->id);
    }
}

bool dc_due_scene(const dc_state_t *s, uint32_t now_ms)
{
    return (now_ms - s->scene_started_ms) >= s->scene_ms;
}

// Close a scene window: compare the "close" set now vs the previous scene. If
// the set turned over substantially (low Jaccard), treat it as movement and
// credit devices present in both scenes with a survived transition.
void dc_scene_tick(dc_state_t *s, uint32_t now_ms)
{
    // Drag an ended window along, or it reads as open again 2^31 ms later.
    if ((int32_t)(now_ms - s->safe_until_ms) >= 0) s->safe_until_ms = now_ms;

    int prev = 0, curr = 0, both = 0;
    for (int i = 0; i < s->ndev; i++) {
        if (s->dev[i].in_prev_scene) prev++;
        if (s->dev[i].in_curr_scene) curr++;
        if (s->dev[i].in_prev_scene && s->dev[i].in_curr_scene) both++;
    }
    int uni = prev + curr - both;
    // jaccard% = both/union*100; guard the first tick (prev==0 -> baseline only)
    bool scene_change = (prev > 0) && (uni > 0) &&
                        ((both * 100 / uni) < s->jaccard_pct);
    if (s->macro_move_hint) {
        if (prev > 0) scene_change = true;
        s->macro_move_hint = false;
    }
    if (scene_change) {
        for (int i = 0; i < s->ndev; i++) {
            dc_dev_t *d = &s->dev[i];
            if (d->in_prev_scene && d->in_curr_scene) {
                if (d->scenes_survived < 0xFF) d->scenes_survived++;
            } else if (!d->in_curr_scene && d->scenes_survived > 0) {
                d->scenes_survived--; // decay devices that dropped out
            }
        }
    }

    // ---- kind-level tracker tracking (rotation-proof) ----
    // Count distinct CLOSE devices of each tracker kind this scene. The 45s scene
    // window is shorter than the ~15min tracker MAC-rotation period, so distinct
    // close MACs ~= physical device count even as individual MACs churn.
    uint8_t kc[DC_TRK_COUNT] = {0};   // all close trackers per kind
    uint8_t sc[DC_TRK_COUNT] = {0};   // close SEPARATED trackers per kind
    for (int i = 0; i < s->ndev; i++) {
        dc_dev_t *d = &s->dev[i];
        uint8_t k = d->tracker_kind;
        if (k != DC_TRK_NONE && k < DC_TRK_COUNT && d->in_curr_scene) {
            if (kc[k] < 0xFF) kc[k]++;
            if (d->separated && sc[k] < 0xFF) sc[k]++;
        }
    }
    for (int k = 1; k < DC_TRK_COUNT; k++) {
        s->kind_curr_close[k] = kc[k];
        if ((int32_t)(now_ms - s->safe_until_ms) < 0) {  // learn your own baseline (wraparound-safe)
            if (kc[k] > s->kind_baseline[k]) s->kind_baseline[k] = kc[k];
        }
        if (scene_change) {
            if (s->kind_prev_close[k] > s->kind_baseline[k] &&
                kc[k] > s->kind_baseline[k]) {           // stayed above baseline across a move
                if (s->kind_scenes_survived[k] < 0xFF) s->kind_scenes_survived[k]++;
            } else if (kc[k] <= s->kind_baseline[k] && s->kind_scenes_survived[k] > 0) {
                s->kind_scenes_survived[k]--;             // back to normal -> decay
            }
            // DULT separated path: a separated tracker (away from its owner, so not
            // yours) persisting across a move accrues independent of the baseline.
            if (s->kind_sep_prev[k] > 0 && sc[k] > 0) {
                if (s->kind_sep_survived[k] < 0xFF) s->kind_sep_survived[k]++;
            } else if (sc[k] == 0 && s->kind_sep_survived[k] > 0) {
                s->kind_sep_survived[k]--;
            }
        }
        s->kind_flag[k] = (s->kind_scenes_survived[k] >= s->persist_scenes);
        // Separated persistence can only RAISE the flag (never clear the count path's).
        if (s->kind_sep_survived[k] >= s->persist_scenes) s->kind_flag[k] = 1;
        s->kind_prev_close[k] = kc[k];
        s->kind_sep_prev[k]   = sc[k];
    }

    // roll the window
    for (int i = 0; i < s->ndev; i++) {
        s->dev[i].in_prev_scene = s->dev[i].in_curr_scene;
        s->dev[i].in_curr_scene = 0;
    }
    s->scene_started_ms = now_ms;
}

dc_allow_result_t dc_allow(dc_state_t *s, const uint8_t id[6], bool on)
{
    dc_dev_t *d = dc_find(s, id);
    int i = allow_index(s, id);
    if (!on) {
        if (d) d->flags = (uint8_t)((d->flags & ~(DC_F_ALLOW | DC_F_KEEP)) | DC_F_DENY);
        if (i >= 0) allow_remove(s, i);
        return DC_ALLOW_OK;
    }
    if (d && d->rotating) {
        d->flags = (uint8_t)((d->flags & ~DC_F_DENY) | DC_F_ALLOW | DC_F_KEEP);
        return DC_ALLOW_SESSION;
    }
    if (i >= 0) {
        s->allow[i].user = 1;
    } else {
        if (s->nallow == DC_ALLOW_MAX) {
            for (i = 0; i < s->nallow && s->allow[i].user; i++) { }
            if (i == s->nallow) return DC_ALLOW_FULL;
            allow_remove(s, i);
        }
        allow_append(s, id, 1);
    }
    if (d) d->flags = (uint8_t)((d->flags & ~DC_F_DENY) | DC_F_ALLOW);
    return DC_ALLOW_OK;
}

void dc_allow_load(dc_state_t *s, const uint8_t *blob, size_t len, size_t stride)
{
    s->nallow = 0;
    for (size_t off = 0; off + stride <= len && s->nallow < DC_ALLOW_MAX; off += stride) {
        allow_append(s, blob + off, stride > 6 && blob[off + 6]);
    }
}

void dc_begin_safe(dc_state_t *s, uint32_t now_ms, uint32_t dur_ms, bool keep)
{
    s->safe_keep = keep;
    for (int i = 0; i < s->ndev; i++) s->dev[i].flags &= (uint8_t)~DC_F_DENY;
    s->safe_until_ms = now_ms + dur_ms;
    // Re-learning the surroundings re-establishes the per-kind tracker baselines.
    memset(s->kind_baseline, 0, sizeof(s->kind_baseline));
    memset(s->kind_scenes_survived, 0, sizeof(s->kind_scenes_survived));
    memset(s->kind_flag, 0, sizeof(s->kind_flag));
    memset(s->kind_prev_close, 0, sizeof(s->kind_prev_close));
    memset(s->kind_curr_close, 0, sizeof(s->kind_curr_close));
    memset(s->kind_sep_prev, 0, sizeof(s->kind_sep_prev));
    memset(s->kind_sep_survived, 0, sizeof(s->kind_sep_survived));
}

// "Following" means a device stays with you as your surroundings change — not
// merely that it has been in range for a while. A stationary device (yours or a
// neighbour's) sitting near a fixed location racks up duration without ever
// tracking you, so we require survived scene transitions and never a raw
// elapsed duration. No movement in the environment => nothing can be a follower.
static bool persistent(const dc_state_t *s, const dc_dev_t *d)
{
    return d->scenes_survived >= s->persist_scenes;
}

void dc_score(dc_state_t *s, uint32_t now_ms)
{
    peer_prune(s, now_ms);
    for (int j = 0; j < s->npeer; j++) s->peer[j].matched = 0;

    for (int i = 0; i < s->ndev; i++) {
        dc_dev_t *d = &s->dev[i];
        bool threat = false;
        if (!(d->flags & DC_F_ALLOW)) {
            bool close = d->rssi_ewma >= s->rssi_close;
            bool persist = persistent(s, d);
            if (d->tracker_kind != DC_TRK_NONE && d->tracker_kind < DC_TRK_COUNT) {
                // Commercial trackers (AirTag/SmartTag/Tile) rotate their MAC, so
                // per-MAC persistence is unreliable AND would flag your OWN tracker
                // once its learned MAC rotates off the allowlist. Detect trackers
                // only via the owner-aware kind baseline: a kind whose close count
                // stayed ABOVE your learned normal across scene changes. Once the
                // kind is flagged, surface its members — close now, or ones that
                // individually persisted with you even after drifting far.
                if (s->kind_flag[d->tracker_kind] && (close || persist)) threat = true;
            } else {
                // Non-tracker device (phone / laptop / AP probe): a device that is
                // close and stays with you across scene changes is a follower.
                if (close && persist) threat = true;
            }
            // peer corroboration: a swarm peer reported this device (by id, or by
            // tracker kind+fingerprint) -> confirm immediately across vantage points.
            for (int j = 0; j < s->npeer; j++) {
                dc_peer_t *pp = &s->peer[j];
                bool same = (memcmp(pp->id, d->id, 6) == 0) ||
                            (d->tracker_kind != DC_TRK_NONE &&
                             d->tracker_kind == pp->tracker_kind && d->fp == pp->fp);
                if (same) { threat = true; pp->matched = 1; }
            }
        }
        if (threat) d->flags |= DC_F_THREAT; else d->flags &= ~DC_F_THREAT;
    }
}

uint32_t dc_threat_count(const dc_state_t *s)
{
    uint32_t n = 0;
    for (int i = 0; i < s->ndev; i++) if (s->dev[i].flags & DC_F_THREAT) n++;
    return n;
}

int dc_threats(const dc_state_t *s, dc_threat_t *out, int max)
{
    int n = 0;
    for (int i = 0; i < s->ndev && n < max; i++) {
        const dc_dev_t *d = &s->dev[i];
        if (!(d->flags & DC_F_THREAT)) continue;
        memcpy(out[n].id, d->id, 6);
        out[n].radio        = d->radio;
        out[n].tracker_kind = d->tracker_kind;
        out[n].rssi         = d->rssi_ewma;
        out[n].minutes      = (uint16_t)((d->last_seen_ms - d->first_seen_ms) / 60000u);
        out[n].scenes       = d->scenes_survived;
        out[n].fp           = d->fp;
        n++;
    }
    return n;
}

int dc_radar(const dc_state_t *s, dc_radar_t *out, int max)
{
    int n = 0;
    for (int i = 0; i < s->ndev && n < max; i++) {
        const dc_dev_t *d = &s->dev[i];
        uint8_t cat;
        if (d->flags & DC_F_THREAT)     cat = DC_CAT_THREAT;
        else if (d->flags & DC_F_ALLOW) cat = DC_CAT_TRUSTED;
        else continue;
        memcpy(out[n].id, d->id, 6);
        out[n].radio        = d->radio;
        out[n].tracker_kind = d->tracker_kind;
        out[n].rssi         = d->rssi_ewma;
        out[n].minutes      = (uint16_t)((d->last_seen_ms - d->first_seen_ms) / 60000u);
        out[n].scenes       = d->scenes_survived;
        out[n].category     = cat;
        n++;
    }
    // Peer-reported threats not matched to a local device: show as their own
    // category so the user sees "another node flagged this nearby".
    for (int i = 0; i < s->npeer && n < max; i++) {
        if (s->peer[i].matched) continue;
        memcpy(out[n].id, s->peer[i].id, 6);
        out[n].radio        = DC_RADIO_BLE;   // origin radio unknown; default
        out[n].tracker_kind = s->peer[i].tracker_kind;
        out[n].rssi         = s->peer[i].rssi;
        out[n].minutes      = 0;
        out[n].scenes       = 0;
        out[n].category     = DC_CAT_PEER;
        n++;
    }
    return n;
}

int dc_allowlist(const dc_state_t *s, uint8_t out[][6], int max)
{
    int n = s->nallow;
    if (n > max) n = max;
    for (int i = 0; i < n; i++) memcpy(out[i], s->allow[i].id, 6);
    return n;
}

int dc_kind_alerts(const dc_state_t *s, dc_kind_alert_t *out, int max)
{
    int n = 0;
    for (int k = 1; k < DC_TRK_COUNT && n < max; k++) {
        if (!s->kind_flag[k]) continue;
        out[n].kind     = (uint8_t)k;
        out[n].present  = s->kind_curr_close[k];
        out[n].baseline = s->kind_baseline[k];
        out[n].scenes   = s->kind_scenes_survived[k];
        n++;
    }
    return n;
}

void dc_hint_macro_move(dc_state_t *s)
{
    if (s) s->macro_move_hint = true;
}

void dc_ingest_cfo(dc_state_t *s, dc_radio_t radio, const uint8_t id[6],
                   int32_t cfo_hz, uint16_t sigma_hz, uint32_t now_ms)
{
    (void)sigma_hz;   // not weighed yet: the match below is still a fixed window
    if (!s || !id) return;
    dc_dev_t *d = dc_find(s, id);
    if (!d) return;

    d->cfo_hz  = cfo_hz;
    d->has_cfo = true;

    // Hardware-level MAC-rotation re-link: if this device is brand-new (0 scenes),
    // check for a vanished MAC on the same radio with matching crystal CFO (+-400 Hz).
    if (d->scenes_survived == 0) {
        for (int i = 0; i < s->ndev; i++) {
            dc_dev_t *o = &s->dev[i];
            if (o == d || o->radio != (uint8_t)radio || !o->has_cfo) continue;
            if (o->scenes_survived == 0) continue;
            if (memcmp(o->id, d->id, 6) == 0) continue;
            if ((uint32_t)(now_ms - o->last_seen_ms) < 10000u) continue;
            int32_t diff = cfo_hz - o->cfo_hz;
            if (diff < 0) diff = -diff;
            if (diff <= 400) {
                d->scenes_survived = o->scenes_survived;
                d->first_seen_ms   = o->first_seen_ms;
                o->scenes_survived = 0; // transferred to the rotated MAC
                break;
            }
        }
    }
}
