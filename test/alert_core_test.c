#include "alert_core.h"
#include "jam_core.h"   // jam_log_step, which paces the jam alerts
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static void test_first_send_passes(void) {
    alert_state_t s; alert_init(&s);
    CHECK(alert_should_send(&s, ALERT_FOLLOWER, 1000, 60000));
}

static void test_cooldown_blocks(void) {
    alert_state_t s; alert_init(&s);
    CHECK(alert_should_send(&s, ALERT_FOLLOWER, 1000, 60000));
    CHECK(!alert_should_send(&s, ALERT_FOLLOWER, 5000, 60000));   // within cooldown
    CHECK(!alert_should_send(&s, ALERT_FOLLOWER, 60000, 60000));  // still within (61000 needed)
}

static void test_after_cooldown_passes(void) {
    alert_state_t s; alert_init(&s);
    CHECK(alert_should_send(&s, ALERT_FOLLOWER, 1000, 60000));
    CHECK(alert_should_send(&s, ALERT_FOLLOWER, 61001, 60000));   // past cooldown
}

static void test_days_after_the_last(void) {
    static const uint32_t days[] = { 1, 20, 25, 30, 40, 49, 50 };   // the counter wraps after 49.7
    for (int i = 0; i < 7; i++) {
        alert_state_t s; alert_init(&s);
        CHECK(alert_should_send(&s, ALERT_FOLLOWER, 1000, 60000));
        CHECK(alert_should_send(&s, ALERT_FOLLOWER, 1000u + (uint32_t)(days[i] * 86400000ull), 60000));
    }
    alert_state_t s; alert_init(&s);
    CHECK(alert_should_send(&s, ALERT_FOLLOWER, 0u - 30000u, 60000));
    CHECK(!alert_should_send(&s, ALERT_FOLLOWER, 29999, 60000));   // the wrap inside the cooldown
    CHECK(alert_should_send(&s, ALERT_FOLLOWER, 30000, 60000));
}

static void test_kinds_independent(void) {
    alert_state_t s; alert_init(&s);
    CHECK(alert_should_send(&s, ALERT_FOLLOWER, 1000, 60000));
    CHECK(alert_should_send(&s, ALERT_JAM, 1000, 60000));         // different kind, not blocked
}

static void test_format_sanity(void) {
    char buf[128];
    char msg[160];
    dc_threat_t t = { .tracker_kind = DC_TRK_APPLE_FINDMY, .rssi = -55, .minutes = 12, .scenes = 3, .sure = DC_VERY_LIKELY,
                      .away = true, .trend = 1 };
    alert_format_follower(msg, sizeof(msg), "Apple Find My", &t);
    CHECK(!strcmp(msg, "aether: Apple Find My is very likely following you: 12 min, through 3 moves, "
                       "away from its owner, getting closer (Bluetooth, -55 dBm)"));
    alert_format_follower(msg, sizeof(msg), "device", &(dc_threat_t){ .radio = DC_RADIO_WIFI, .rssi = -60, .minutes = 9,
                                                                      .scenes = 1, .sure = DC_LIKELY });
    CHECK(!strcmp(msg, "aether: a device is likely following you: 9 min, through 1 move (Wi-Fi, -60 dBm)"));
    t.rssi = -128; t.minutes = 65535; t.scenes = 255; t.trend = -1;   // the longest there is
    CHECK(alert_format_follower(msg, sizeof(msg), "Google Find My", &t) < (int)sizeof(msg));
    t.sure = DC_MAYBE; t.scenes = 2; t.from_peer = true;
    CHECK(alert_format_follower(msg, sizeof(msg), "Google Find My", &t) < (int)sizeof(msg));
    CHECK(strstr(msg, "may be following you") && strstr(msg, "another Aether saw it too"));
    CHECK(alert_format_recorder(msg, sizeof(msg), "doorbell or home camera", "Ray-Ban or Oakley", "likely", 1, -100) < 160);
    CHECK(!strcmp(msg, "aether: recording device nearby: doorbell or home camera, Ray-Ban or Oakley (likely; Wi-Fi, -100 dBm)"));
    int m = alert_format_jam(buf, sizeof(buf), 2, -43, 166, 32);
    CHECK(m > 0 && m < (int)sizeof(buf));
    int j = alert_format_jam(buf, sizeof(buf), 4, -38, 0, 10);
    CHECK(j > 0 && j < (int)sizeof(buf));
    CHECK(strstr(buf, "SDR") != NULL);
    int c = alert_format_cell(buf, sizeof(buf), 3, 404, 3, -45);
    CHECK(c > 0 && c < (int)sizeof(buf));
    CHECK(strstr(buf, "LTE") != NULL && strstr(buf, "404") != NULL);
    int d = alert_format_drone(buf, sizeof(buf), "SDR-VTX", "AnalogVTX 20M", 5800, -48);
    CHECK(d > 0 && d < (int)sizeof(buf) && strstr(buf, "5800") != NULL);
    int r = alert_format_rogue_ap(buf, sizeof(buf), "HomeNet", 6, -40);
    CHECK(r > 0 && r < (int)sizeof(buf) && strstr(buf, "HomeNet") != NULL);
}

static void test_cell_kind_independent(void) {
    alert_state_t s; alert_init(&s);
    CHECK(alert_should_send(&s, ALERT_FOLLOWER, 1000, 60000));
    CHECK(alert_should_send(&s, ALERT_CELL, 1000, 60000));
    CHECK(!alert_should_send(&s, ALERT_CELL, 2000, 60000));
}

static void test_jam_names_and_radio_text(void) {
    static const char *const want[] = { "(Wi-Fi flood or deauth, ", "(802.15.4, ", "(SDR, ", "(802.15.4 + SDR, " };
    static const unsigned band[] = { 1, 2, 4, 6 };
    char buf[160];
    for (int i = 0; i < 4; i++) {
        alert_format_jam(buf, sizeof(buf), band[i], -40, 0, 10);
        CHECK(strstr(buf, want[i]) != NULL);
    }
    alert_format_rogue_ap(buf, sizeof(buf), "a\nb\x1b[2J\x7f\xc4\x83", 6, -40);
    CHECK(strstr(buf, "('a?b?[2J?\xc4\x83', ch 6") != NULL);   // UTF-8 stays
    alert_format_drone(buf, sizeof(buf), "WiFi-RID", "x\r\ny", 2437, -40);
    CHECK(strstr(buf, "x??y") != NULL);
    char s[] = "\x01ok\x02";
    alert_clean_text(s);
    CHECK(strcmp(s, "?ok?") == 0);
}

static void test_jam_start_and_end(void) {
    char buf[160];
    alert_format_jam(buf, sizeof(buf), 1, -40, 90, 0);    // duration 0 is the start, as in the log
    CHECK(strstr(buf, "jam started") != NULL && strstr(buf, "0s)") == NULL);
    alert_format_jam(buf, sizeof(buf), 1, -40, 90, 32);
    CHECK(strstr(buf, "jam ended") != NULL && strstr(buf, "32s)") != NULL);
}

// ------------------------------------------------------------------ queue

static void test_queue_order_and_overflow(void) {
    alert_queue_t q = {0};
    char m[16];
    for (int i = 0; i < ALERT_QUEUE_LEN; i++) {
        snprintf(m, sizeof(m), "m%d", i);
        CHECK(alert_queue_push(&q, ALERT_FOLLOWER, m, 1000 + i));
    }
    CHECK(q.n == 8 && strcmp(alert_queue_due(&q, 2000)->msg, "m0") == 0);
    CHECK(!alert_queue_push(&q, ALERT_FOLLOWER, "m8", 1100));           // full: the oldest goes
    CHECK(q.n == 8 && strcmp(q.q[0].msg, "m1") == 0 && strcmp(q.q[7].msg, "m8") == 0);
    alert_queue_result(&q, &q.q[0], true, 2000);
    CHECK(q.n == 7 && strcmp(alert_queue_due(&q, 2000)->msg, "m2") == 0);
}

static void test_queue_retries(void) {
    static const uint32_t wait[4] = { 60000, 120000, 240000, 480000 };
    // Also across the wrap of the millisecond counter, and after a month without the network.
    static const uint32_t start[3] = { 1000, UINT32_MAX - 90000u, 0x90000000u };
    for (int s = 0; s < 3; s++) {
        alert_queue_t q = {0};
        alert_queue_push(&q, ALERT_FOLLOWER, "x", start[s]);
        uint32_t now = start[s] + (s == 2 ? 2600000000u : 0);
        for (int i = 0; i < 4; i++) {
            alert_item_t *it = alert_queue_due(&q, now);
            CHECK(it != NULL);
            alert_queue_result(&q, it, false, now);
            CHECK(q.n == 1 && q.q[0].tries == i + 1);
            CHECK(alert_queue_due(&q, now) == NULL);
            CHECK(alert_queue_due(&q, now + wait[i] - 1) == NULL);
            now += wait[i];
        }
        alert_queue_result(&q, alert_queue_due(&q, now), false, now);
        CHECK(q.n == 0);                                // the 5th failure drops it
    }
    // A waiting retry does not hold back a newer message.
    alert_queue_t q = {0};
    alert_queue_push(&q, ALERT_FOLLOWER, "old", 0);
    alert_queue_result(&q, &q.q[0], false, 10);
    alert_queue_push(&q, ALERT_FOLLOWER, "new", 20);
    CHECK(strcmp(alert_queue_due(&q, 30)->msg, "new") == 0);
}

static void test_late_text(void) {
    alert_queue_t q = {0};
    alert_queue_push(&q, ALERT_FOLLOWER, "aether: test alert", UINT32_MAX - 1000u);   // the age survives the wrap
    char out[ALERT_TEXT_LEN];
    alert_queue_text(&q.q[0], q.q[0].created_ms + 120000u, out, sizeof(out));
    CHECK(strcmp(out, "aether: test alert") == 0);
    alert_queue_text(&q.q[0], q.q[0].created_ms + 12u * 60000u + 5000u, out, sizeof(out));
    CHECK(strcmp(out, "aether: test alert (12 min ago)") == 0);

    char longmsg[300];
    memset(longmsg, 'a', sizeof(longmsg) - 1);
    longmsg[sizeof(longmsg) - 1] = '\0';
    alert_queue_push(&q, ALERT_FOLLOWER, longmsg, 0);
    CHECK(strlen(q.q[1].msg) == sizeof(q.q[1].msg) - 1);              // cut to fit
    char small[32];
    alert_queue_text(&q.q[1], 180000u, small, sizeof(small));
    CHECK(strlen(small) == 31 && strcmp(small + 31 - 12, " (3 min ago)") == 0);
}

static void test_session_due(void) {
    alert_queue_t q = {0};
    CHECK(!alert_session_due(&q, 1000, false, 0, ALERT_NEVER));       // nothing to send
    alert_queue_push(&q, ALERT_FOLLOWER, "x", 1000);
    CHECK(alert_session_due(&q, 1000, false, 0, ALERT_NEVER));
    CHECK(alert_session_due(&q, 1000, false, 60000, 60000));
    CHECK(!alert_session_due(&q, 1000, true, 0, ALERT_NEVER));        // web UI has the radio
    CHECK(!alert_session_due(&q, 1000, false, 60001, ALERT_NEVER));   // network not heard lately
    CHECK(!alert_session_due(&q, 1000, false, ALERT_NEVER, ALERT_NEVER));
    CHECK(!alert_session_due(&q, 1000, false, 0, 59999));             // one session a minute
    alert_queue_result(&q, &q.q[0], false, 1000);
    CHECK(!alert_session_due(&q, 2000, false, 0, ALERT_NEVER));       // nothing due yet
}

static void test_beacon_channel(void) {
    static const uint8_t ies[] = { 0, 1, 'a', 1, 1, 0x82, 3, 1, 11 };
    CHECK(alert_beacon_channel(ies, sizeof(ies), 9) == 11);           // the network's own word
    CHECK(alert_beacon_channel(ies, sizeof(ies) - 1, 9) == 9);        // cut element
    CHECK(alert_beacon_channel(NULL, 0, 6) == 6);
    static const uint8_t bad[] = { 3, 1, 200 };
    CHECK(alert_beacon_channel(bad, sizeof(bad), 6) == 6);
    CHECK(alert_beacon_channel(NULL, 0, 36) == 0);                    // 2.4 GHz only
}

// ------------------------------------------------------------- sessions, with a fake uplink

static struct {
    uint32_t now, connect_ms, post_ms;
    int      status;             // what the server answers
    bool     network, held, lost, aborted, up, no_room, abort_in_open;
    int      opens, closes, posts, locked, abort_at_post, lose_at_post;
    char     last[ALERT_TEXT_LEN];
} f;
static alert_queue_t      fq;
static alert_outcome_t    f_last;

static alert_link_result_t f_open(uint32_t timeout_ms) {
    CHECK(timeout_ms == ALERT_CONNECT_MS && !f.up && !f.locked);
    f.opens++;
    f.aborted = f.lost = false;
    if (f.abort_in_open) { f.held = f.aborted = true; f.abort_in_open = false; }   // BOOT during the join
    if (f.held) return ALERT_LINK_NOT_STARTED;
    if (!f.network) { f.now += timeout_ms; return ALERT_LINK_FAILED; }
    f.now += f.connect_ms;
    if (f.no_room) return ALERT_LINK_NO_ROOM;   // joined, then left: too little memory
    f.up = true;
    return ALERT_LINK_UP;
}
static int f_post(const char *msg) {
    CHECK(f.up && !f.locked);    // the network is never waited for with the queue locked
    f.posts++;
    snprintf(f.last, sizeof(f.last), "%s", msg);
    f.now += f.post_ms;
    if (f.posts == f.lose_at_post) f.lost = true;
    if (f.posts == f.abort_at_post) { f.held = f.aborted = true; f.up = false; return -1; }
    return f.status;
}
static bool f_ok(void)      { return f.up && !f.lost && !f.held; }
static bool f_aborted(void) { return f.aborted; }
static void f_close(void)   { f.closes++; f.up = false; }
static uint32_t f_now(void) { return f.now; }
static void f_lock(void)    { CHECK(!f.locked); f.locked = 1; }
static void f_unlock(void)  { CHECK(f.locked); f.locked = 0; }
static const alert_link_t LINK = { f_open, f_post, f_ok, f_aborted, f_close, f_now, f_lock, f_unlock };

static void f_reset(void) {
    memset(&f, 0, sizeof(f));
    memset(&fq, 0, sizeof(fq));
    f_last = ALERT_NONE;
    f.network = true;
    f.status = 200;
    f.connect_ms = 3000;
    f.post_ms = 500;
}

// The delivery task's loop, one turn a second, as remote_alert.c runs it.
static uint32_t f_session_ms;
static bool     f_had_session;
static void f_run_for(uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += 1000) {
        f.now += 1000;
        uint32_t since = f_had_session ? f.now - f_session_ms : ALERT_NEVER;
        if (!alert_session_due(&fq, f.now, f.held, f.network ? 0 : ALERT_NEVER, since)) continue;
        f_had_session = true;
        f_session_ms = f.now;
        alert_session_run(&fq, &LINK, &f_last);
        CHECK(!f.up && !f.locked);
    }
}
static void f_start(void) { f_reset(); f_had_session = false; }

static void test_network_absent_then_appears(void) {
    f_start();
    f.network = false;
    alert_queue_push(&fq, ALERT_FOLLOWER, "a", f.now);
    f_run_for(3600000);
    CHECK(f.opens == 0 && fq.n == 1 && fq.q[0].tries == 0 && f_last == ALERT_NONE);   // waiting costs no try
    f.network = true;
    f_run_for(30000);
    CHECK(f.opens == 1 && f.posts == 1 && fq.n == 0 && f_last == ALERT_SENT);
    CHECK(strcmp(f.last, "a (60 min ago)") == 0);
}

static void test_server_500_then_200(void) {
    f_start();
    f.status = 500;
    alert_queue_push(&fq, ALERT_FOLLOWER, "a", f.now);
    f_run_for(2000);
    CHECK(f.posts == 1 && fq.n == 1 && fq.q[0].tries == 1 && f_last == ALERT_NONE);
    f_run_for(50000);
    CHECK(f.posts == 1);
    f.status = 204;
    f_run_for(20000);
    CHECK(f.posts == 2 && fq.n == 0 && f_last == ALERT_SENT && f.closes == 2);

    // Never a 2xx: five tries, then dropped.
    f_start();
    f.status = 302;
    alert_queue_push(&fq, ALERT_FOLLOWER, "a", f.now);
    f_run_for(3600000);
    CHECK(f.posts == 5 && fq.n == 0 && f_last == ALERT_FAILED);
}

// A failed join is not a try: a fake access point with the network's name empties nothing, and costs
// less and less sensing time.
static void test_join_fails(void) {
    static const uint32_t wait_min[] = { 1, 2, 4, 8, 15, 15, 15 };
    f_start();
    f.network = false;                       // heard, but it does not take us
    alert_queue_push(&fq, ALERT_FOLLOWER, "a", f.now);
    alert_queue_push(&fq, ALERT_DRONE, "b", f.now);
    uint32_t last_open = 0;
    int opens = 0;
    for (int i = 0; i < 7; ) {
        f.now += 1000;
        uint32_t since = opens ? f.now - last_open : ALERT_NEVER;
        if (!alert_session_due(&fq, f.now, false, 0, since)) continue;
        if (opens) {
            uint32_t waited = f.now - last_open - ALERT_CONNECT_MS;
            CHECK(waited >= wait_min[i] * 60000u && waited <= wait_min[i] * 60000u + 1000u);
            i++;
        }
        last_open = f.now;
        opens++;
        alert_session_run(&fq, &LINK, &f_last);
        CHECK(f.posts == 0 && fq.n == 2 && fq.q[0].tries == 0 && fq.q[1].tries == 0 && f_last == ALERT_NONE);
        CHECK(fq.join_fails == (opens < 5 ? opens : 5));
        CHECK(alert_join_waiting(&fq, f.now));
    }
    // A join that works resets it.
    f.network = true;
    f.now += ALERT_JOIN_WAIT_MAX_MS;
    CHECK(!alert_join_waiting(&fq, f.now));
    alert_session_run(&fq, &LINK, &f_last);
    CHECK(f.posts == 2 && fq.n == 0 && fq.join_fails == 0 && f_last == ALERT_SENT);

    // Weeks later the old wait is long over, also across the wrap of the counter.
    fq.join_fails = 5;
    fq.join_at_ms = 1000;
    CHECK(!alert_join_waiting(&fq, 1000u + 30u * 86400000u));
    fq.join_at_ms = 500;
    CHECK(alert_join_waiting(&fq, UINT32_MAX - 1000u));
}

static void test_boot_during_join(void) {
    f_start();
    f.abort_in_open = true;
    alert_queue_push(&fq, ALERT_FOLLOWER, "a", f.now);
    f_run_for(2000);
    CHECK(f.opens == 1 && f.posts == 0 && fq.n == 1 && fq.q[0].tries == 0 && fq.join_fails == 0);
    f.held = false;
    f_run_for(60000);
    CHECK(f.posts == 1 && fq.n == 0);
}

// Too little memory waits longer each time, like a failed join, but is not one.
static void test_no_memory(void) {
    static const uint32_t wait_min[] = { 1, 2, 4, 8, 15, 15 };
    f_start();
    f.no_room = true;
    fq.join_fails = 3;                       // the join itself worked
    fq.join_at_ms = f.now;
    alert_queue_push(&fq, ALERT_FOLLOWER, "a", f.now);
    uint32_t last_open = 0;
    for (int opens = 0; opens < 7; ) {
        f.now += 1000;
        uint32_t since = opens ? f.now - last_open : ALERT_NEVER;
        if (!alert_session_due(&fq, f.now, false, 0, since)) continue;
        if (opens) {
            uint32_t waited = f.now - last_open - f.connect_ms;
            CHECK(waited >= wait_min[opens - 1] * 60000u && waited <= wait_min[opens - 1] * 60000u + 1000u);
        }
        opens++;
        last_open = f.now;
        alert_session_run(&fq, &LINK, &f_last);
        CHECK(f.posts == 0 && f.closes == 0 && fq.n == 1 && fq.q[0].tries == 0 && f_last == ALERT_NONE);
        CHECK(fq.join_fails == 0 && fq.room_fails == (opens < 5 ? opens : 5));
    }
    f.no_room = false;
    f.now += ALERT_JOIN_WAIT_MAX_MS;
    alert_session_run(&fq, &LINK, &f_last);
    CHECK(f.posts == 1 && fq.n == 0 && fq.room_fails == 0 && f_last == ALERT_SENT);

    // A join that fails after that says nothing about memory any more.
    f_start();
    alert_queue_push(&fq, ALERT_FOLLOWER, "a", f.now);
    fq.room_fails = 2;
    f.network = false;
    alert_session_run(&fq, &LINK, &f_last);
    CHECK(fq.room_fails == 0 && fq.join_fails == 1);
}

static void test_follower_survives_drones(void) {
    alert_queue_t q = {0};
    alert_state_t st; alert_init(&st);
    alert_queue_push(&q, ALERT_FOLLOWER, "follower", 0);
    for (uint32_t t = 1000; t <= 36000000u; t += 1000) {
        if (alert_should_send(&st, ALERT_DRONE, t, 60000)) alert_queue_push(&q, ALERT_DRONE, "drone", t);
    }
    CHECK(q.n == ALERT_QUEUE_LEN && strcmp(q.q[0].msg, "follower") == 0 && q.q[1].kind == ALERT_DRONE);
    // Each kind keeps its newest: the one that goes is the oldest of a kind that waits twice.
    alert_queue_push(&q, ALERT_CELL, "cell", 36000001u);
    CHECK(q.n == ALERT_QUEUE_LEN && q.q[0].kind == ALERT_FOLLOWER && q.q[7].kind == ALERT_CELL);
}

// The journal paces the starts (jam_log_step), so each one it writes is sent, and "ended" only after one.
static void test_jam_pairs(void) {
    jam_log_t log = {0};
    alert_state_t s; alert_init(&s);
    int started = 0, ended = 0, sec = 0;
    // A Wi-Fi alarm from 0 to 12 s, an 802.15.4 jam from 40 s to one hour, then the same band again as soon
    // as the journal allows it: within a minute of nothing but its own last start.
    for (; sec <= 3700; sec++) {
        uint32_t t = 1000000u + (uint32_t)sec * 1000u;
        uint8_t band = sec < 12 ? 1 : (sec >= 40 && sec < 3600) || (sec >= 3602 && sec < 3650) ? 2 : 0;
        jam_log_act_t act = jam_log_step(&log, band != 0, band ? band : 2, t);
        if (act == JAM_LOG_START) { CHECK(alert_should_send(&s, ALERT_JAM, t + 5, 60000)); started++; }
        if (act == JAM_LOG_END) { CHECK(alert_should_send(&s, ALERT_JAM_END, t, 60000)); ended++; }
    }
    CHECK(started == 3 && ended == 3);

    // The same band right after its minute, the alert asked for a few ms later than the log was.
    CHECK(alert_should_send(&s, ALERT_JAM, 5000064u, 60000));
    CHECK(alert_should_send(&s, ALERT_JAM, 5060005u, 60000));
    CHECK(alert_should_send(&s, ALERT_JAM_END, 5060006u, 60000));
    CHECK(!alert_should_send(&s, ALERT_JAM_END, 5070000u, 60000));   // one "ended" a "started"
}

// When the queue is full the kind with the most waiting gives way, at a tie the one that waits longest.
static void test_two_followers_survive_drones(void) {
    alert_queue_t q = {0};
    alert_queue_push(&q, ALERT_FOLLOWER, "f1", 0);
    alert_queue_push(&q, ALERT_FOLLOWER, "f2", 1);
    char m[8];
    for (int i = 0; i < 40; i++) { snprintf(m, sizeof(m), "d%d", i); alert_queue_push(&q, ALERT_DRONE, m, 2 + i); }
    CHECK(q.n == 8 && strcmp(q.q[0].msg, "f1") == 0 && strcmp(q.q[1].msg, "f2") == 0);
    CHECK(strcmp(q.q[2].msg, "d34") == 0 && strcmp(q.q[7].msg, "d39") == 0);

    alert_queue_t t = {0};
    static const uint8_t kind[] = { ALERT_CELL, ALERT_DRONE, ALERT_FOLLOWER, ALERT_DRONE,
                                    ALERT_FOLLOWER, ALERT_JAM, ALERT_JAM_END, ALERT_ROGUE_AP };
    for (int i = 0; i < 8; i++) { snprintf(m, sizeof(m), "%d", i); alert_queue_push(&t, kind[i], m, i); }
    alert_queue_push(&t, ALERT_CELL, "new", 9);       // drones and followers two each: the oldest drone
    CHECK(strcmp(t.q[1].msg, "2") == 0 && strcmp(t.q[0].msg, "0") == 0);
}

static void test_beacon_age(void) {
    CHECK(alert_beacon_age(65000, 60000) == 5000);
    CHECK(alert_beacon_age(60000, 60500) == 0);                    // heard just after the radio was taken
    CHECK(alert_beacon_age(1000u + 30u * 86400000u, 1000) > ALERT_BEACON_AGE_MS);
    CHECK(alert_beacon_age(1000u + 49u * 86400000u, 1000) > ALERT_BEACON_AGE_MS);
    CHECK(alert_beacon_age(500, UINT32_MAX - 499u) == 1000);
}

static void test_ssid_same(void) {
    CHECK(alert_ssid_same("Home", "Home", 4));
    CHECK(!alert_ssid_same("Home", "Home2", 5));
    CHECK(!alert_ssid_same("Home2", "Home", 4));
    CHECK(!alert_ssid_same("home", "Home", 4));
    CHECK(alert_ssid_same("Ana's", "Ana\xe2\x80\x99s", 7));      // an iPhone writes the curly one
    CHECK(alert_ssid_same("Ana\xe2\x80\x99s", "Ana's", 5));
    CHECK(!alert_ssid_same("Ana's", "Ana\xe2\x80\x99s", 5));     // cut inside the character
    CHECK(!alert_ssid_same("Ana", "Ana\0x", 5));
}

static void test_eight_at_once(void) {
    f_start();
    char m[8];
    for (int i = 0; i < 8; i++) { snprintf(m, sizeof(m), "m%d", i); alert_queue_push(&fq, ALERT_FOLLOWER, m, f.now); }
    f_run_for(2000);
    CHECK(f.opens == 1 && f.posts == 8 && fq.n == 0 && strcmp(f.last, "m7") == 0);

    // A slow server: the 45 s limit leaves the rest queued, untried, for the next session a minute on.
    f_start();
    f.connect_ms = 15000;
    f.post_ms = 9000;
    for (int i = 0; i < 8; i++) { snprintf(m, sizeof(m), "m%d", i); alert_queue_push(&fq, ALERT_FOLLOWER, m, f.now); }
    f_run_for(1000);
    CHECK(f.posts == 3 && fq.n == 5 && fq.q[0].tries == 0);
    CHECK(f.now - f_session_ms <= ALERT_SESSION_MS);
    f_run_for(120000);
    CHECK(f.posts == 8 && fq.n == 0);

    // The connection drops in the first POST: that one only was tried.
    f_start();
    f.status = -1;
    f.lose_at_post = 1;
    for (int i = 0; i < 3; i++) alert_queue_push(&fq, ALERT_FOLLOWER, "m", f.now + i);
    f_run_for(1000);
    CHECK(f.posts == 1 && fq.n == 3 && fq.q[0].tries == 1 && fq.q[1].tries == 0 && f.closes == 1);
}

static void test_web_ui_in_the_middle(void) {
    f_start();
    f.abort_at_post = 2;
    alert_queue_push(&fq, ALERT_FOLLOWER, "a", f.now);
    alert_queue_push(&fq, ALERT_FOLLOWER, "b", f.now + 1);
    alert_queue_push(&fq, ALERT_FOLLOWER, "c", f.now + 2);
    f_run_for(2000);
    CHECK(f.posts == 2 && fq.n == 2 && fq.q[0].tries == 0 && fq.q[1].tries == 0);
    f_run_for(600000);
    CHECK(f.opens == 1);                                  // held: delivery waits
    f.held = false;
    f_run_for(2000);
    CHECK(f.posts == 4 && fq.n == 0 && f_last == ALERT_SENT);
}

static void test_queue_full_during_post(void) {
    // The message being sent is pushed out of a full queue meanwhile: its result touches no other one.
    f_start();
    alert_queue_push(&fq, ALERT_FOLLOWER, "first", f.now);
    alert_item_t copy = fq.q[0];
    for (int i = 0; i < 8; i++) alert_queue_push(&fq, ALERT_FOLLOWER, "x", f.now + 1);
    CHECK(alert_queue_find(&fq, &copy) == NULL);
    CHECK(alert_queue_find(&fq, &fq.q[3]) != NULL);
}

// Jam "started" and "ended" are one stream: two of each outnumber two follower alerts.
static void test_jam_pairs_push_nothing_out(void) {
    alert_queue_t q = {0};
    static const uint8_t first[] = { ALERT_FOLLOWER, ALERT_FOLLOWER, ALERT_CELL, ALERT_DRONE };
    for (int i = 0; i < 4; i++) alert_queue_push(&q, first[i], "x", 0);
    for (int i = 0; i < 24; i++) alert_queue_push(&q, i % 2 ? ALERT_JAM_END : ALERT_JAM, "jam", 1);
    CHECK(q.n == ALERT_QUEUE_LEN);
    for (int i = 0; i < 8; i++) CHECK(q.q[i].kind == (i < 4 ? first[i] : i % 2 ? ALERT_JAM_END : ALERT_JAM));
}

int main(void) {
    test_first_send_passes();
    test_cooldown_blocks();
    test_after_cooldown_passes();
    test_days_after_the_last();
    test_kinds_independent();
    test_format_sanity();
    test_cell_kind_independent();
    test_jam_names_and_radio_text();
    test_jam_start_and_end();
    test_queue_order_and_overflow();
    test_queue_retries();
    test_late_text();
    test_session_due();
    test_beacon_channel();
    test_network_absent_then_appears();
    test_server_500_then_200();
    test_join_fails();
    test_boot_during_join();
    test_no_memory();
    test_follower_survives_drones();
    test_two_followers_survive_drones();
    test_jam_pairs();
    test_beacon_age();
    test_ssid_same();
    test_eight_at_once();
    test_web_ui_in_the_middle();
    test_queue_full_during_post();
    test_jam_pairs_push_nothing_out();
    if (g_fail) { printf("%d FAILED\n", g_fail); return 1; }
    printf("OK\n");
    return 0;
}
