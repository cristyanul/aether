#include "detect_core.h"
#include <math.h>
#include <stdlib.h>

#define CFO_SIGMA_MIN_HZ 40
// The limits for "this is that device under a new address".
#define LINK_NEW_MS      180000u   // only an address first seen this recently
#define LINK_SILENT_MS   10000u    // the old one has not been heard for this long
#define LINK_OVERLAP_MS  5000      // heard together this long: two devices
#define LINK_GAP_MS      120000
#define LINK_RSSI_DB     15
#define LINK_SIGMA_HZ    300       // a noisier offset would let almost anything match
#define LINK_TRUST_GAP_MS 30000    // trust follows only an address that changed this quickly
#define TRUST_FLAGS      (DC_F_ALLOW | DC_F_KEEP | DC_F_DENY)

// Bits of in_prev_scene / in_curr_scene.
#define IN_SCENE 1u                // counts as present, perhaps only through a link
#define IN_OWN   2u                // was heard under this very address

void dc_init(dc_state_t *s)
{
    memset(s, 0, sizeof(*s));
    s->rssi_close     = -70;
    s->scene_ms       = 45000;
    s->persist_scenes = 3;        // scene changes a device must survive to flag
    s->jaccard_pct    = 50;
    s->peer_ttl_ms    = 60000;    // a swarm peer's threat report stays live 60s
    s->report_left    = DC_REPORT_BURST;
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
            if ((int32_t)(s->peer[i].last_ms - s->peer[o].last_ms) < 0) o = i;
        p = &s->peer[o];
    }
    memset(p, 0, sizeof(*p));
    memcpy(p->id, id, 6);
    p->fp = fp; p->tracker_kind = kind; p->rssi = rssi; p->last_ms = now_ms;
}

dc_dev_t *dc_find(dc_state_t *s, const uint8_t id[6])
{
    for (int i = 0; i < s->ndev; i++) {
        // The one byte first: this loop runs for every sighting, and a call for each record is its whole cost.
        if (s->dev[i].id[5] == id[5] && memcmp(s->dev[i].id, id, 6) == 0) return &s->dev[i];
    }
    return NULL;
}

// How long ago a time was. One up to a minute after `now_ms` (another task, a replay) counts as just now.
static uint32_t age_ms(uint32_t then_ms, uint32_t now_ms)
{
    return then_ms - now_ms <= 60000u ? 0 : now_ms - then_ms;
}

// Changes of surroundings a record has survived, with the one it will have when this scene ends.
static int scenes_seen(const dc_dev_t *d)
{
    return d->scenes_survived + (d->in_prev_scene & d->in_curr_scene & IN_SCENE);
}

// What would be lost with a record; the lowest goes first.
enum { WORTH_NOTHING, WORTH_SCENE, WORTH_KEEPING, WORTH_TAP };

static int worth(const dc_dev_t *d)
{
    uint8_t flags = d->superseded ? 0 : d->flags;    // the trust of a spent record pins nothing
    if (flags & DC_F_KEEP) return WORTH_TAP;         // the user's session trust is in this record alone
    if (scenes_seen(d) || (flags & (DC_F_ALLOW | DC_F_THREAT))) return WORTH_KEEPING;
    // Close in this scene or the last: without the record the next one would not count as survived.
    if ((d->in_prev_scene | d->in_curr_scene) & IN_SCENE) return WORTH_SCENE;
    return WORTH_NOTHING;
}

// Among equals the one heard longest ago goes. Not among those that have come through scenes: whoever sends many
// addresses makes all of them fresh. There it is the one with the fewest scenes, then the one that came last, so
// that a device that was here before a flood outlasts it.
static bool goes_before(const dc_dev_t *a, const dc_dev_t *b, int worth, uint32_t now_ms)
{
    int sa = scenes_seen(a), sb = scenes_seen(b);
    if (worth == WORTH_KEEPING && sa != sb) return sa < sb;
    if (worth == WORTH_KEEPING && sa) return age_ms(a->first_seen_ms, now_ms) < age_ms(b->first_seen_ms, now_ms);
    return age_ms(a->last_seen_ms, now_ms) > age_ms(b->last_seen_ms, now_ms);
}

// Evict one record to make room: the least worth, but one worth keeping as soon as there are more than
// DC_KEEP_MAX of them, so that newcomers always have slots to stay in.
static dc_dev_t *evict_one(dc_state_t *s, uint32_t now_ms)
{
    int first[WORTH_TAP + 1] = { -1, -1, -1, -1 }, nkeep = 0;   // per worth, the one to go first
    for (int i = 0; i < s->ndev; i++) {
        int w = worth(&s->dev[i]);
        nkeep += w == WORTH_KEEPING;
        if (first[w] < 0 || goes_before(&s->dev[i], &s->dev[first[w]], w, now_ms)) first[w] = i;
    }
    int out = nkeep > DC_KEEP_MAX ? first[WORTH_KEEPING] : -1;
    for (int w = 0; out < 0; w++) out = first[w];
    for (int i = 0; i < s->ndev; i++) {                 // the slot gets another device
        if (s->dev[i].heir == out + 1) s->dev[i].heir = 0;
    }
    return &s->dev[out];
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

// Take back the trust that reached w through a link and give it its own again.
static void drop_inherited_trust(const dc_state_t *s, dc_dev_t *w)
{
    bool own = (w->flags & DC_F_OWN_ALLOW) || allow_index(s, w->id) >= 0;
    w->flags &= (uint8_t)~(TRUST_FLAGS | DC_F_INHERITED);
    if (own) w->flags |= DC_F_ALLOW;
}

// o's address is heard again, so it did not change: o is itself again, and the
// record that took it over goes back to its own history.
static void unlink_heirs(dc_state_t *s, dc_dev_t *o)
{
    if (o->heir) {
        dc_dev_t *w = &s->dev[o->heir - 1];
        bool inherited = w->flags & DC_F_INHERITED;
        if (inherited) drop_inherited_trust(s, w);
        w->flags &= (uint8_t)~DC_F_LINKED;
        w->scenes_survived = w->own_scenes;
        w->first_seen_ms   = w->own_first_ms;
        w->in_prev_scene   = (w->in_prev_scene & IN_OWN) ? IN_SCENE | IN_OWN : 0;
        w->in_curr_scene   = (w->in_curr_scene & IN_OWN) ? IN_SCENE | IN_OWN : 0;
        // Addresses further down a chain keep their link to w, less what came from o.
        uint8_t excess = 0;
        for (const dc_dev_t *p = w; p->heir; p = &s->dev[p->heir - 1]) {
            dc_dev_t *n = &s->dev[p->heir - 1];
            // Trust stops coming from o at the first record the user decided about.
            inherited = inherited && (n->flags & DC_F_INHERITED);
            if (inherited) drop_inherited_trust(s, n);
            // What w held on top of its own came from o: the chain got it through w's successor.
            if (p == w) excess = n->excess;
            // o's share is gone now: an undo further down must not take it again.
            n->excess = n->excess > excess ? (uint8_t)(n->excess - excess) : 0;
            uint8_t less = n->scenes_survived > excess ? (uint8_t)(n->scenes_survived - excess) : 0;
            n->scenes_survived = less > n->own_scenes ? less : n->own_scenes;
            n->first_seen_ms = w->first_seen_ms;
        }
    }
    o->heir       = 0;
    o->superseded = false;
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

static void end_threat(dc_state_t *s, dc_dev_t *d)
{
    bool trusted = d->flags & DC_F_ALLOW;
    if ((d->flags & (DC_F_THREAT | DC_F_REPORTED)) == DC_F_THREAT && !trusted && !d->missed) {
        s->unreported++;
        d->missed = true;
    }
    d->flags &= (uint8_t)~DC_F_THREAT;
    // One whose level only goes up and down must not take a turn each time it comes back.
    if (trusted || !persistent(s, d)) d->flags &= (uint8_t)~DC_F_REPORTED;
}

void dc_ingest(dc_state_t *s, const dc_sighting_t *sg, uint32_t now_ms)
{
    dc_dev_t *d = dc_find(s, sg->id);
    if (!d) {
        if (s->ndev < DC_MAX_DEVICES) {
            d = &s->dev[s->ndev++];
        } else {
            d = evict_one(s, now_ms);
            end_threat(s, d);
        }
        memset(d, 0, sizeof(*d));
        memcpy(d->id, sg->id, 6);
        d->radio        = sg->radio;
        d->fp           = sg->fp;
        d->tracker_kind = sg->tracker_kind;
        d->separated    = sg->separated;
        d->rotating     = sg->rotating;
        d->rssi_ewma    = d->rssi_then[0] = d->rssi_then[1] = sg->rssi;
        d->random_addr  = sg->random_addr;
        d->first_seen_ms = now_ms;
        if (allow_index(s, sg->id) >= 0) d->flags |= DC_F_ALLOW;
    } else if (d->superseded) {
        unlink_heirs(s, d);
    }
    // EWMA proximity: ewma += (rssi - ewma)/4
    d->rssi_ewma = (int8_t)(d->rssi_ewma + (sg->rssi - d->rssi_ewma) / 4);
    d->last_seen_ms = now_ms;
    if (d->sightings < 0xFFFF) d->sightings++;
    if (sg->tracker_kind != DC_TRK_NONE) d->tracker_kind = sg->tracker_kind;
    if (sg->separated) d->separated = 1;   // sticky: once seen separated, stays separated
    d->in_curr_scene |= (sg->rssi >= s->rssi_close) ? IN_SCENE | IN_OWN : 0;
    // Auto-learn: trust devices seen close during a safe window. Wraparound-safe
    // (see dc_due_scene / peer_prune): the raw uint32 ms counter wraps every
    // ~49.7 days, so compare via signed subtraction, not an absolute `now < until`.
    if ((int32_t)(now_ms - s->safe_until_ms) < 0 && sg->rssi >= s->rssi_close) {
        d->flags |= DC_F_OWN_ALLOW;     // even under an inherited DENY, which may be undone
        if (d->flags & DC_F_DENY) return;
        d->flags |= DC_F_ALLOW;
        if (s->safe_keep && !d->rotating && allow_index(s, d->id) < 0) learn_store(s, d->id);
    }
}

bool dc_due_scene(const dc_state_t *s, uint32_t now_ms)
{
    return (now_ms - s->scene_started_ms) >= s->scene_ms;
}

static void count_scene(uint8_t *survived, bool prev, bool curr)
{
    if (prev && curr) {
        if (*survived < 0xFF) (*survived)++;
    } else if (!curr && *survived > 0) {
        (*survived)--; // decay devices that dropped out
    }
}

// Close a scene window. Where the access points around tell whether we moved, they
// decide. Otherwise compare the "close" set now vs the previous scene: if it turned
// over substantially (low Jaccard), treat it as movement. Movement credits devices
// present in both scenes with a survived transition.
void dc_scene_tick(dc_state_t *s, uint32_t now_ms)
{
    // Drag an ended window along, or it reads as open again 2^31 ms later.
    if ((int32_t)(now_ms - s->safe_until_ms) >= 0) s->safe_until_ms = now_ms;

    int prev = 0, curr = 0, both = 0;
    for (int i = 0; i < s->ndev; i++) {
        if (s->dev[i].superseded) continue;      // its successor stands for the device
        bool p = s->dev[i].in_prev_scene & IN_SCENE, c = s->dev[i].in_curr_scene & IN_SCENE;
        prev += p;
        curr += c;
        both += p && c;
    }
    int uni = prev + curr - both;
    // jaccard% = both/union*100; guard the first tick (prev==0 -> baseline only)
    bool scene_change = (prev > 0) && (uni > 0) &&
                        ((both * 100 / uni) < s->jaccard_pct);
    if (s->place == PLACE_SAME) scene_change = false;
    if (s->place == PLACE_NEW)  scene_change = prev > 0;
    s->place = PLACE_UNKNOWN;
    if (s->macro_move_hint) {
        if (prev > 0) scene_change = true;
        s->macro_move_hint = false;
    }
    if (scene_change) {
        // Spent records too: they age as if never linked, in case the link is wrong.
        for (int i = 0; i < s->ndev; i++) {
            dc_dev_t *d = &s->dev[i];
            count_scene(&d->scenes_survived, d->in_prev_scene & IN_SCENE, d->in_curr_scene & IN_SCENE);
            count_scene(&d->own_scenes, d->in_prev_scene & IN_OWN, d->in_curr_scene & IN_OWN);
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
        if (k != DC_TRK_NONE && k < DC_TRK_COUNT && (d->in_curr_scene & IN_SCENE) && !d->superseded) {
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
        s->dev[i].rssi_then[1] = s->dev[i].rssi_then[0];
        s->dev[i].rssi_then[0] = s->dev[i].rssi_ewma;
    }
    s->scene_started_ms = now_ms;
}

// The user's decision on one record; any inherited one is gone.
static void set_trust(dc_dev_t *d, bool on)
{
    uint8_t want = !on ? DC_F_DENY : d->rotating ? DC_F_ALLOW | DC_F_KEEP : DC_F_ALLOW;
    d->flags = (uint8_t)((d->flags & ~(TRUST_FLAGS | DC_F_INHERITED)) | want);
}

// A superseded address lives on in the records that took it over, so removed
// trust reaches them too, marked as come through the link. Given trust never
// does: a tap meets none of the conditions a link needs to carry it.
static void distrust_heirs(dc_state_t *s, const dc_dev_t *d)
{
    for (; d && d->heir; d = &s->dev[d->heir - 1]) {
        dc_dev_t *n = &s->dev[d->heir - 1];
        if (!(n->flags & DC_F_INHERITED)) {
            n->flags = (uint8_t)((n->flags & ~DC_F_OWN_ALLOW) | (n->flags & DC_F_ALLOW ? DC_F_OWN_ALLOW : 0));
        }
        set_trust(n, false);
        n->flags |= DC_F_INHERITED;
    }
}

dc_allow_result_t dc_allow(dc_state_t *s, const uint8_t id[6], bool on)
{
    dc_dev_t *d = dc_find(s, id);
    int i = allow_index(s, id);
    if (!on) {
        if (d) set_trust(d, false);
        distrust_heirs(s, d);
        if (i >= 0) allow_remove(s, i);
        return DC_ALLOW_OK;
    }
    if (d && d->rotating) {
        set_trust(d, true);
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
    if (d) set_trust(d, true);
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

void dc_score(dc_state_t *s, uint32_t now_ms)
{
    peer_prune(s, now_ms);
    for (int j = 0; j < s->npeer; j++) s->peer[j].matched = 0;

    for (int i = 0; i < s->ndev; i++) {
        dc_dev_t *d = &s->dev[i];
        bool threat = false;
        if (!(d->flags & DC_F_ALLOW) && !d->superseded) {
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
        if (threat) d->flags |= DC_F_THREAT; else end_threat(s, d);
    }
}

uint32_t dc_threat_count(const dc_state_t *s)
{
    uint32_t n = 0;
    for (int i = 0; i < s->ndev; i++) if (s->dev[i].flags & DC_F_THREAT) n++;
    return n;
}

// Is a more important than b? A total order, the slot decides between equals.
static bool matters_more(const dc_dev_t *a, const dc_dev_t *b)
{
    if (a->scenes_survived != b->scenes_survived) return a->scenes_survived > b->scenes_survived;
    return a < b;
}

// The most important follower after `last` (NULL: of all), with none of the `skip` flags. NULL: no more.
static const dc_dev_t *next_of(const dc_state_t *s, bool tracker, const dc_dev_t *last, uint8_t skip)
{
    const dc_dev_t *best = NULL;
    for (int i = 0; i < s->ndev; i++) {
        const dc_dev_t *d = &s->dev[i];
        if (!(d->flags & DC_F_THREAT) || (d->flags & skip) || (d->tracker_kind != DC_TRK_NONE) != tracker ||
            (last && !matters_more(last, d))) continue;
        if (!best || matters_more(d, best)) best = d;
    }
    return best;
}

// The follower for this turn: trackers have the even ones, the others the odd ones, and an empty side gives its
// turn away. last[]: per side the one before it, updated here.
static const dc_dev_t *next_threat(const dc_state_t *s, const dc_dev_t *last[2], uint8_t turn, uint8_t skip)
{
    for (int k = 0; k < 2; k++) {
        int side = (turn + k) % 2;
        const dc_dev_t *d = next_of(s, side == 0, last[side], skip);
        if (d) return last[side] = d;
    }
    return NULL;
}

static uint16_t minutes_of(const dc_dev_t *d)
{
    return (uint16_t)((d->last_seen_ms - d->first_seen_ms) / 60000u);
}

// Alerts go out as a scene ends, so this looks back to the end of the scene before.
#define TREND_DB 6
static int8_t trend_of(const dc_dev_t *d)
{
    int diff = d->rssi_ewma - d->rssi_then[1];
    return diff >= TREND_DB ? 1 : diff <= -TREND_DB ? -1 : 0;
}

static uint8_t moves_of(const dc_state_t *s, const dc_dev_t *d)
{
    uint8_t k = d->tracker_kind, n = d->scenes_survived;
    if (k == DC_TRK_NONE || k >= DC_TRK_COUNT || !s->kind_flag[k]) return n;
    if (s->kind_scenes_survived[k] > n) n = s->kind_scenes_survived[k];
    if (d->separated && s->kind_sep_survived[k] > n) n = s->kind_sep_survived[k];
    return n;
}

static uint8_t sure_of(const dc_state_t *s, const dc_dev_t *d)
{
    int moves = moves_of(s, d);
    if (moves < s->persist_scenes) return DC_MAYBE;
    return d->separated || moves >= 2 * s->persist_scenes ? DC_VERY_LIKELY : DC_LIKELY;
}

static dc_threat_t threat_of(const dc_state_t *s, const dc_dev_t *d)
{
    dc_threat_t t = { .radio = d->radio, .tracker_kind = d->tracker_kind, .rssi = d->rssi_ewma,
                      .minutes = minutes_of(d), .scenes = moves_of(s, d), .sure = sure_of(s, d),
                      .away = d->separated, .trend = trend_of(d), .fp = d->fp };
    memcpy(t.id, d->id, 6);
    for (int i = 0; i < s->npeer; i++) t.from_peer |= memcmp(s->peer[i].id, d->id, 6) == 0;
    return t;
}

int dc_threats(const dc_state_t *s, dc_threat_t *out, int max)
{
    int n = 0;
    const dc_dev_t *last[2] = { NULL, NULL };
    for (const dc_dev_t *d; n < max && (d = next_threat(s, last, (uint8_t)n, 0)); ) out[n++] = threat_of(s, d);
    return n;
}

int dc_report(dc_state_t *s, uint32_t now_ms, dc_threat_t *out, int max)
{
    uint32_t back = (now_ms - s->report_ms) / DC_REPORT_MS;
    if (back >= (uint32_t)(DC_REPORT_BURST - s->report_left)) {
        s->report_left = DC_REPORT_BURST;
        s->report_ms = now_ms;
    } else {
        s->report_left += (uint8_t)back;
        s->report_ms += back * DC_REPORT_MS;
    }
    int n = 0;
    const dc_dev_t *last[2] = { NULL, NULL };
    for (const dc_dev_t *d; n < max && s->report_left && (d = next_threat(s, last, s->report_turn, DC_F_REPORTED)); n++) {
        out[n] = threat_of(s, d);
        dc_dev_t *w = &s->dev[d - s->dev];
        w->flags |= DC_F_REPORTED;
        if (w->missed) {                       // it came back, and is reported after all
            w->missed = false;
            s->unreported--;
        }
        s->report_turn++;
        s->report_left--;
    }
    return n;
}

static dc_radar_t radar_of(const dc_state_t *s, const dc_dev_t *d, uint8_t category)
{
    dc_radar_t r = { .radio = d->radio, .tracker_kind = d->tracker_kind, .rssi = d->rssi_ewma,
                     .minutes = minutes_of(d), .scenes = moves_of(s, d), .sure = sure_of(s, d),
                     .away = d->separated, .trend = trend_of(d), .category = category };
    memcpy(r.id, d->id, 6);
    return r;
}

int dc_radar(const dc_state_t *s, dc_radar_t *out, int max)
{
    int n = 0;
    const dc_dev_t *last[2] = { NULL, NULL };
    for (const dc_dev_t *d; n < max && (d = next_threat(s, last, (uint8_t)n, 0)); ) {
        out[n++] = radar_of(s, d, DC_CAT_THREAT);
    }
    // Peer-reported threats not matched to a local device: show as their own
    // category so the user sees "another node flagged this nearby".
    for (int i = 0; i < s->npeer && n < max; i++) {
        if (s->peer[i].matched) continue;
        out[n] = (dc_radar_t){ .radio = DC_RADIO_BLE };   // origin radio unknown; default
        memcpy(out[n].id, s->peer[i].id, 6);
        out[n].tracker_kind = s->peer[i].tracker_kind;
        out[n].rssi         = s->peer[i].rssi;
        out[n].category     = DC_CAT_PEER;
        n++;
    }
    for (int i = 0; i < s->ndev && n < max; i++) {
        const dc_dev_t *d = &s->dev[i];
        // A superseded one keeps its trust, but is not around.
        if (!d->superseded && (d->flags & (DC_F_THREAT | DC_F_ALLOW)) == DC_F_ALLOW) out[n++] = radar_of(s, d, DC_CAT_TRUSTED);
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
        out[n].away     = s->kind_sep_survived[k] >= s->persist_scenes;
        out[n].scenes   = s->kind_scenes_survived[k] > s->kind_sep_survived[k] ? s->kind_scenes_survived[k]
                                                                               : s->kind_sep_survived[k];
        n++;
    }
    return n;
}

void dc_hint_macro_move(dc_state_t *s)
{
    if (s) s->macro_move_hint = true;
}

void dc_hint_place(dc_state_t *s, place_t place)
{
    if (s->place != PLACE_NEW) s->place = (uint8_t)place;
}

void dc_shift_cfo(dc_state_t *s, int32_t delta_ppb)
{
    // The S3 reports transmitter minus its LO, and the LO goes as 1 / (1 + ppb):
    // a larger correction reads higher, by 2.44 Hz per ppb at 2440 MHz.
    int32_t hz = delta_ppb * 244 / 100;
    for (int i = 0; i < s->ndev; i++) {
        if (s->dev[i].has_cfo) s->dev[i].cfo_hz += hz;
    }
}

// d is o under a new address.
static void take_over(dc_state_t *s, dc_dev_t *d, dc_dev_t *o)
{
    // A wrong suspicion link costs a false alarm, a wrong trust link hides a
    // follower: trust needs two changing addresses and a quick change.
    bool quick = d->rotating && o->rotating &&
                 (int32_t)(d->first_seen_ms - o->last_seen_ms) <= LINK_TRUST_GAP_MS;
    uint8_t handed = o->flags & (quick ? TRUST_FLAGS : DC_F_DENY);
    // What the user already decided about the new address wins. Learning is no decision.
    int i = allow_index(s, d->id);
    bool decided = (d->flags & (DC_F_KEEP | DC_F_DENY)) || (i >= 0 && s->allow[i].user);
    if (!decided && handed) {
        uint8_t own = (d->flags & DC_F_ALLOW) ? DC_F_OWN_ALLOW : 0;
        d->flags = (uint8_t)((d->flags & ~(TRUST_FLAGS | DC_F_OWN_ALLOW)) | own | handed | DC_F_INHERITED);
    }
    d->flags |= DC_F_LINKED;
    d->own_scenes   = d->scenes_survived;
    d->own_first_ms = d->first_seen_ms;
    d->excess = 0;
    // Without trust to go with it, a trusted device's history would only accuse its owner.
    if ((quick || !(o->flags & DC_F_ALLOW)) && o->scenes_survived > d->scenes_survived) {
        d->scenes_survived = o->scenes_survived;
        // What o held on top of its own, for an undo further up. Only what d really took.
        if ((o->flags & DC_F_LINKED) && o->scenes_survived > o->own_scenes) {
            d->excess = (uint8_t)(o->scenes_survived - o->own_scenes);
        }
    }
    d->first_seen_ms = o->first_seen_ms;
    d->in_prev_scene |= o->in_prev_scene & IN_SCENE;   // one device: it stayed
    d->in_curr_scene |= o->in_curr_scene & IN_SCENE;

    // o keeps all it had, out of sight: its own again if it is heard after all.
    o->flags &= (uint8_t)~(DC_F_THREAT | DC_F_REPORTED);   // d is reported in its place
    o->superseded = true;
    o->heir = (uint16_t)(d - s->dev + 1);
}

// An offset good enough to link by, on a record that is not spent.
static bool linkable(const dc_dev_t *d)
{
    return d->has_cfo && d->cfo_sigma_hz <= LINK_SIGMA_HZ && !d->superseded;
}

// A new address that has not taken one over yet.
static bool unlinked_new(const dc_dev_t *d, uint32_t now_ms)
{
    return linkable(d) && !(d->flags & DC_F_LINKED) && now_ms - d->first_seen_ms <= LINK_NEW_MS;
}

// May d be the device of o under a later address?
static bool may_follow(const dc_dev_t *d, const dc_dev_t *o, uint32_t now_ms)
{
    if (d == o || !linkable(o) || o->radio != d->radio || o->tracker_kind != d->tracker_kind) return false;
    if (now_ms - o->last_seen_ms < LINK_SILENT_MS) return false;
    int32_t gap = (int32_t)(d->first_seen_ms - o->last_seen_ms);
    if (gap <= -LINK_OVERLAP_MS || gap > LINK_GAP_MS) return false;
    if (abs(d->rssi_ewma - o->rssi_ewma) > LINK_RSSI_DB) return false;
    // Three sigma of both readings and of the drift with temperature: 100 Hz + 2 Hz/s.
    int64_t diff  = (int64_t)d->cfo_hz - o->cfo_hz;
    int64_t sd    = d->cfo_sigma_hz, so = o->cfo_sigma_hz;
    int64_t drift = 100 + (gap > 0 ? gap / 500 : 0);
    return diff * diff <= 9 * (sd * sd + so * so + drift * drift);
}

bool dc_ingest_cfo(dc_state_t *s, dc_radio_t radio, const uint8_t id[6],
                   int32_t cfo_hz, uint16_t sigma_hz, uint32_t now_ms)
{
    if (!s || !id) return false;
    dc_dev_t *d = dc_find(s, id);
    if (!d || d->radio != (uint8_t)radio) return false;

    // The S3 reports an address only when it has just received it (the offset is an
    // average over up to 5 s), so this is hearing it, whether or not the C6 did.
    if (d->superseded) unlink_heirs(s, d);
    d->last_seen_ms = now_ms;

    // Inverse-variance average. The floor keeps a long average from claiming more
    // than a crystal holds still, and lets a new reading still move it.
    float sigma = sigma_hz;
    if (d->has_cfo) {
        float old2 = (float)d->cfo_sigma_hz * d->cfo_sigma_hz, new2 = sigma * sigma;
        float w = old2 / (old2 + new2);
        cfo_hz = d->cfo_hz + (int32_t)lroundf(w * (float)(cfo_hz - d->cfo_hz));
        sigma  = sqrtf(w * new2);
    }
    d->cfo_hz       = cfo_hz;
    d->cfo_sigma_hz = sigma > CFO_SIGMA_MIN_HZ ? (uint16_t)lroundf(sigma) : CFO_SIGMA_MIN_HZ;
    d->has_cfo      = true;

    if (!unlinked_new(d, now_ms)) return false;

    dc_dev_t *o = NULL;
    for (int i = 0; i < s->ndev; i++) {
        if (!may_follow(d, &s->dev[i], now_ms)) continue;
        if (o) return false;          // two could be it: link neither
        o = &s->dev[i];
    }
    if (!o) return false;
    for (int i = 0; i < s->ndev; i++) {
        const dc_dev_t *n = &s->dev[i];
        // Another new address could be o as well: nothing links until a later report tells.
        if (n != d && unlinked_new(n, now_ms) && may_follow(n, o, now_ms)) return false;
    }
    take_over(s, d, o);
    return true;
}
