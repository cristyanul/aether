// Pure alert rate-limit, formatting, queue and delivery session. No FreeRTOS/esp_* — host-tested (see
// test/alert_core_test.c). remote_alert.c drives it and does the esp_http_client POST.
#include "alert_core.h"
#include <stdio.h>
#include <string.h>

void alert_init(alert_state_t *s) { memset(s, 0, sizeof(*s)); }

bool alert_should_send(alert_state_t *s, uint8_t kind, uint32_t now_ms, uint32_t cooldown_ms)
{
    if (kind >= ALERT_KIND_COUNT) return false;
    if (kind == ALERT_JAM) {   // the journal paces these (jam_log_step): a cooldown here would lose one
        s->jam_told = true;
        return true;
    }
    if (kind == ALERT_JAM_END) {
        bool told = s->jam_told;
        s->jam_told = false;
        return told;
    }
    // The unsigned difference holds across the counter wrap. A signed one would call an alert 25 to 49 days
    // old one that is still to come.
    if (s->sent[kind] && now_ms - s->last_ms[kind] < cooldown_ms)
        return false;
    s->sent[kind]    = true;
    s->last_ms[kind] = now_ms;
    return true;
}

void alert_clean_text(char *s)
{
    for (; *s; s++) {
        if ((unsigned char)*s < 0x20 || *s == 0x7F) *s = '?';
    }
}

int alert_format_follower(char *buf, size_t n, const char *kind_name, const dc_threat_t *t)
{
    static const char *const SURE[] = { "may be", "is likely", "is very likely" };
    char moves[32] = "";
    if (t->scenes) snprintf(moves, sizeof(moves), ", through %u move%s", t->scenes, t->scenes == 1 ? "" : "s");
    return snprintf(buf, n, "aether: %s %s following you: %u min%s%s%s%s (%s, %d dBm)",
                    t->tracker_kind == DC_TRK_NONE || !kind_name ? "a device" : kind_name,
                    SURE[t->sure <= DC_VERY_LIKELY ? t->sure : DC_MAYBE], t->minutes, moves,
                    t->away ? ", away from its owner" : "",
                    t->trend > 0 ? ", getting closer" : t->trend < 0 ? ", getting farther" : "",
                    t->from_peer ? ", another Aether saw it too" : "",
                    t->radio == DC_RADIO_WIFI ? "Wi-Fi" : "Bluetooth", t->rssi);
}

int alert_format_jam(char *buf, size_t n, unsigned band, int peak_dbm,
                     unsigned rate, unsigned dur_s)
{
    // Band mask (jam_core.h), with the same names as the web page.
    static const char *const names[8] = {
        "unknown", "Wi-Fi flood or deauth", "802.15.4", "Wi-Fi flood or deauth + 802.15.4",
        "SDR", "Wi-Fi flood or deauth + SDR", "802.15.4 + SDR", "Wi-Fi flood or deauth + 802.15.4 + SDR",
    };
    const char *b = names[band & 7u];
    if (!dur_s) return snprintf(buf, n, "aether: RF jam started (%s, %d dBm, %u/s)", b, peak_dbm, rate);
    return snprintf(buf, n, "aether: RF jam ended (%s, %d dBm, %u/s, %us)", b, peak_dbm, rate, dur_s);
}

int alert_format_cell(char *buf, size_t n, unsigned band, unsigned pci,
                      unsigned flags, int sig_dbm)
{
    return snprintf(buf, n, "aether: LTE anomaly B%u PCI %u (flags=0x%02x, %d dB)",
                    band, pci, flags, sig_dbm);
}

int alert_format_drone(char *buf, size_t n, const char *src, const char *label,
                       unsigned freq_mhz, int rssi)
{
    int len = snprintf(buf, n, "aether: drone/VTX (%s, %s, %u MHz, %d dBm)",
                       src ? src : "RF", label ? label : "unknown", freq_mhz, rssi);
    if (n) alert_clean_text(buf);
    return len;
}

int alert_format_rogue_ap(char *buf, size_t n, const char *ssid,
                          unsigned channel, int rssi)
{
    int len = snprintf(buf, n, "aether: rogue AP / Evil Twin ('%s', ch %u, %d dBm)",
                       ssid ? ssid : "", channel, rssi);
    if (n) alert_clean_text(buf);
    return len;
}

static void drop(alert_queue_t *q, int i)
{
    q->n--;
    memmove(&q->q[i], &q->q[i + 1], (size_t)(q->n - i) * sizeof(q->q[0]));
}

// A jam's "started" and "ended" come in pairs: counted apart, each would look half as frequent as it is.
static uint8_t stream(uint8_t kind) { return kind == ALERT_JAM_END ? ALERT_JAM : kind; }

int alert_victim(const alert_item_t *it, int n)
{
    int victim = 0, most = 0;
    for (int i = 0; i < n; i++) {   // oldest first, so a tie goes to the kind that waits longest
        int same = 0;
        for (int j = 0; j < n; j++) same += stream(it[j].kind) == stream(it[i].kind);
        if (same > most) { most = same; victim = i; }
    }
    return victim;
}

bool alert_queue_push(alert_queue_t *q, uint8_t kind, const char *msg, uint32_t now_ms)
{
    bool room = q->n < ALERT_QUEUE_LEN;
    if (!room) drop(q, alert_victim(q->q, q->n));
    alert_item_t *it = &q->q[q->n++];
    snprintf(it->msg, sizeof(it->msg), "%s", msg);
    it->kind = kind;
    it->tries = 0;
    it->next_ms = it->created_ms = now_ms;
    return room;
}

alert_item_t *alert_queue_due(alert_queue_t *q, uint32_t now_ms)
{
    // Waiting only while the retry time is within the longest wait ahead: an item that sat for weeks
    // without the network is due too, and the counter may wrap.
    const uint32_t longest = ALERT_RETRY_MS << (ALERT_TRIES - 2);
    for (int i = 0; i < q->n; i++) {
        if (q->q[i].next_ms - now_ms - 1u >= longest) return &q->q[i];
    }
    return NULL;
}

void alert_queue_result(alert_queue_t *q, alert_item_t *it, bool ok, uint32_t now_ms)
{
    if (ok || ++it->tries >= ALERT_TRIES) drop(q, (int)(it - q->q));
    else it->next_ms = now_ms + (ALERT_RETRY_MS << (it->tries - 1));
}

alert_item_t *alert_queue_find(alert_queue_t *q, const alert_item_t *copy)
{
    for (int i = 0; i < q->n; i++) {
        if (q->q[i].created_ms == copy->created_ms && strcmp(q->q[i].msg, copy->msg) == 0) return &q->q[i];
    }
    return NULL;
}

void alert_queue_text(const alert_item_t *it, uint32_t now_ms, char *out, size_t n)
{
    char age[24] = "";
    uint32_t ms = now_ms - it->created_ms;
    if (ms > 120000u) snprintf(age, sizeof(age), " (%u min ago)", (unsigned)(ms / 60000u));
    // The age always fits: the message gives way.
    int room = (int)n - 1 - (int)strlen(age);
    snprintf(out, n, "%.*s%s", room > 0 ? room : 0, it->msg, age);
}

bool alert_session_due(alert_queue_t *q, uint32_t now_ms, bool held, uint32_t beacon_age_ms,
                       uint32_t since_session_ms)
{
    return !held && beacon_age_ms <= ALERT_BEACON_AGE_MS && since_session_ms >= ALERT_SESSION_GAP_MS &&
           !alert_join_waiting(q, now_ms) && alert_queue_due(q, now_ms) != NULL;
}

bool alert_join_waiting(const alert_queue_t *q, uint32_t now_ms)
{
    return (q->join_fails || q->room_fails) && q->join_at_ms - now_ms - 1u < ALERT_JOIN_WAIT_MAX_MS;
}

static void back_off(alert_queue_t *q, uint8_t *fails, uint32_t now_ms)
{
    if (*fails < 5) (*fails)++;
    uint32_t wait = ALERT_JOIN_WAIT_MS << (*fails - 1);
    q->join_at_ms = now_ms + (wait < ALERT_JOIN_WAIT_MAX_MS ? wait : ALERT_JOIN_WAIT_MAX_MS);
}

static void record(alert_queue_t *q, alert_item_t *it, bool ok, uint32_t now_ms, alert_outcome_t *last)
{
    int before = q->n;
    alert_queue_result(q, it, ok, now_ms);
    if (ok) *last = ALERT_SENT;
    else if (q->n < before) *last = ALERT_FAILED;
}

void alert_session_run(alert_queue_t *q, const alert_link_t *l, alert_outcome_t *last)
{
    uint32_t start = l->now_ms();
    alert_link_result_t joined = l->open(ALERT_CONNECT_MS);
    if (joined == ALERT_LINK_NOT_STARTED) return;
    l->lock();
    if (joined == ALERT_LINK_FAILED) back_off(q, &q->join_fails, l->now_ms());
    else q->join_fails = 0;
    if (joined == ALERT_LINK_NO_ROOM) back_off(q, &q->room_fails, l->now_ms());
    else q->room_fails = 0;
    l->unlock();
    if (joined != ALERT_LINK_UP) return;
    // A POST starts only with its full time left; what is left stays queued, without a try used.
    while (l->ok() && l->now_ms() - start + ALERT_POST_MS <= ALERT_SESSION_MS) {
        alert_item_t copy;
        l->lock();
        alert_item_t *it = alert_queue_due(q, l->now_ms());
        if (it) copy = *it;
        l->unlock();
        if (!it) break;

        char text[ALERT_TEXT_LEN];
        alert_queue_text(&copy, l->now_ms(), text, sizeof(text));
        int status = l->post(text);
        bool ok = status >= 200 && status < 300;
        if (!ok && l->aborted()) break;   // cut off by the web UI: not a try

        l->lock();
        it = alert_queue_find(q, &copy);
        if (it) record(q, it, ok, l->now_ms(), last);
        l->unlock();
    }
    l->close();
}

uint32_t alert_beacon_age(uint32_t at_ms, uint32_t heard_ms)
{
    // A beacon can arrive a moment after `at_ms` was taken.
    return heard_ms - at_ms <= 1000u ? 0 : at_ms - heard_ms;
}

bool alert_ssid_same(const char *want, const char *got, size_t got_len)
{
    size_t i = 0;
    for (;;) {
        bool curly_w = strncmp(want, "\xe2\x80\x99", 3) == 0;
        bool curly_g = got_len - i >= 3 && memcmp(got + i, "\xe2\x80\x99", 3) == 0;
        if (i == got_len || !*want) return i == got_len && !*want;
        char w = curly_w ? '\'' : *want, g = curly_g ? '\'' : got[i];
        if (w != g) return false;
        want += curly_w ? 3 : 1;
        i += curly_g ? 3 : 1;
    }
}

uint8_t alert_beacon_channel(const uint8_t *ies, size_t len, uint8_t heard_on)
{
    uint8_t ch = heard_on;
    for (size_t i = 0; ies && i + 2 <= len && i + 2 + ies[i + 1] <= len; i += 2u + ies[i + 1]) {
        if (ies[i] == 3 && ies[i + 1] == 1) { ch = ies[i + 2]; break; }   // DS Parameter Set
    }
    if (ch < 1 || ch > 14) ch = heard_on;
    return ch >= 1 && ch <= 14 ? ch : 0;
}

int alert_format_recorder(char *buf, size_t n, const char *what, const char *maker, const char *sure,
                          int radio_wifi, int rssi)
{
    return snprintf(buf, n, "aether: recording device nearby: %s, %s (%s; %s, %d dBm)", what, maker, sure,
                    radio_wifi ? "Wi-Fi" : "Bluetooth", rssi);
}
