#include "event_log.h"
#include "recorder_id.h"
#include <stdio.h>
#include <string.h>

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static evlog_entry_t jam_evt(uint8_t band, int8_t peak, uint16_t rate, uint16_t dur) {
    evlog_entry_t e = {0};
    e.kind = EVLOG_JAM;
    e.d.jam.band = band; e.d.jam.peak_energy = peak;
    e.d.jam.peak_rate = rate; e.d.jam.duration_s = dur;
    return e;
}

static void test_empty_log_reads_nothing(void) {
    evlog_t l; evlog_init(&l);
    evlog_entry_t out[EVLOG_CAP];
    CHECK(evlog_count(&l) == 0);
    CHECK(evlog_read(&l, out, EVLOG_CAP) == 0);
}

static void test_append_then_read_newest_first(void) {
    evlog_t l; evlog_init(&l);
    evlog_entry_t a = jam_evt(1, -50, 10, 5);
    evlog_entry_t b = jam_evt(2, -60, 20, 6);
    evlog_entry_t c = jam_evt(3, -70, 30, 7);
    evlog_append(&l, &a); evlog_append(&l, &b); evlog_append(&l, &c);
    CHECK(evlog_count(&l) == 3);
    evlog_entry_t out[EVLOG_CAP];
    int n = evlog_read(&l, out, EVLOG_CAP);
    CHECK(n == 3);
    CHECK(out[0].d.jam.band == 3);   // newest first
    CHECK(out[1].d.jam.band == 2);
    CHECK(out[2].d.jam.band == 1);
}

static void test_wraparound_drops_oldest(void) {
    evlog_t l; evlog_init(&l);
    for (int i = 0; i < EVLOG_CAP + 3; i++) {          // overflow by 3
        evlog_entry_t e = jam_evt((uint8_t)i, 0, 0, (uint16_t)i);
        evlog_append(&l, &e);
    }
    CHECK(evlog_count(&l) == EVLOG_CAP);               // capacity capped
    evlog_entry_t out[EVLOG_CAP];
    int n = evlog_read(&l, out, EVLOG_CAP);
    CHECK(n == EVLOG_CAP);
    CHECK(out[0].d.jam.duration_s == EVLOG_CAP + 2);   // newest = last appended (i = CAP+2)
    CHECK(out[EVLOG_CAP - 1].d.jam.duration_s == 3);   // oldest surviving (i=0,1,2 dropped)
}

static void test_read_honors_max(void) {
    evlog_t l; evlog_init(&l);
    for (int i = 0; i < 10; i++) {
        evlog_entry_t e = jam_evt((uint8_t)i, 0, 0, (uint16_t)i);
        evlog_append(&l, &e);
    }
    evlog_entry_t out[3];
    int n = evlog_read(&l, out, 3);
    CHECK(n == 3);
    CHECK(out[0].d.jam.duration_s == 9);   // newest three, newest-first
    CHECK(out[1].d.jam.duration_s == 8);
    CHECK(out[2].d.jam.duration_s == 7);
}

static void test_detail_round_trips(void) {
    evlog_t l; evlog_init(&l);
    evlog_entry_t e = {0};
    e.kind = EVLOG_FOLLOWER; e.boot = 5; e.uptime_min = 42;
    e.d.follower.radio = 1; e.d.follower.tracker_kind = 2;
    e.d.follower.rssi = -55; e.d.follower.minutes = 12;
    evlog_append(&l, &e);
    evlog_entry_t out[1];
    CHECK(evlog_read(&l, out, 1) == 1);
    CHECK(out[0].kind == EVLOG_FOLLOWER);
    CHECK(out[0].boot == 5 && out[0].uptime_min == 42);
    CHECK(out[0].d.follower.radio == 1 && out[0].d.follower.tracker_kind == 2);
    CHECK(out[0].d.follower.rssi == -55 && out[0].d.follower.minutes == 12);
}

static void test_cell_anomaly_round_trips(void) {
    evlog_t l; evlog_init(&l);
    evlog_entry_t e = {0};
    e.kind = EVLOG_CELL_ANOMALY; e.boot = 7; e.uptime_min = 19;
    e.d.cell.band = 3; e.d.cell.flags = 0x03; e.d.cell.pci = 404; e.d.cell.sig_x10 = -450;
    evlog_append(&l, &e);
    evlog_entry_t out[1];
    CHECK(evlog_read(&l, out, 1) == 1);
    CHECK(out[0].kind == EVLOG_CELL_ANOMALY);
    CHECK(out[0].d.cell.band == 3 && out[0].d.cell.flags == 0x03);
    CHECK(out[0].d.cell.pci == 404 && out[0].d.cell.sig_x10 == -450);
}

static void test_drone_and_rogue_ap_round_trip(void) {
    evlog_t l; evlog_init(&l);
    evlog_entry_t d = {0};
    d.kind = EVLOG_DRONE; d.boot = 2; d.uptime_min = 5;
    d.d.drone.src = 4; d.d.drone.rssi = -50; d.d.drone.freq_mhz = 5800;
    evlog_append(&l, &d);

    evlog_entry_t r = {0};
    r.kind = EVLOG_ROGUE_AP; r.boot = 2; r.uptime_min = 6;
    r.d.rogue_ap.channel = 6; r.d.rogue_ap.rssi = -42;
    strncpy(r.d.rogue_ap.ssid, "EvilNet", sizeof(r.d.rogue_ap.ssid) - 1);
    evlog_append(&l, &r);

    evlog_entry_t out[2];
    CHECK(evlog_read(&l, out, 2) == 2);
    CHECK(out[0].kind == EVLOG_ROGUE_AP && strcmp(out[0].d.rogue_ap.ssid, "EvilNet") == 0);
    CHECK(out[1].kind == EVLOG_DRONE && out[1].d.drone.freq_mhz == 5800);
}

static void test_rate_bucket(void) {
    evlog_rate_t r = EVLOG_RATE_INIT;
    for (int i = 0; i < 4; i++) CHECK(evlog_rate_ok(&r, 1000));
    CHECK(!evlog_rate_ok(&r, 1000));
    CHECK(!evlog_rate_ok(&r, 120999));          // drops do not push the refill back
    CHECK(evlog_rate_ok(&r, 121000));
    CHECK(!evlog_rate_ok(&r, 121000));
    for (int i = 0; i < 4; i++) CHECK(evlog_rate_ok(&r, 10000000));   // a long quiet fills 4, not more
    CHECK(!evlog_rate_ok(&r, 10000000));

    evlog_rate_t w = EVLOG_RATE_INIT;           // across the 32-bit millisecond wrap
    uint32_t t = 0xFFFFFF00u;
    for (int i = 0; i < 4; i++) CHECK(evlog_rate_ok(&w, t));
    CHECK(!evlog_rate_ok(&w, t + 119999u));
    CHECK(evlog_rate_ok(&w, t + 120000u));

    evlog_rate_t c = EVLOG_RATE_INIT;           // what was dropped is counted
    for (int i = 0; i < 7; i++) evlog_rate_ok(&c, 5);
    CHECK(c.dropped == 3);
}

static evlog_entry_t kind_evt(uint8_t kind, uint16_t when) {
    evlog_entry_t e = {0};
    e.kind = kind; e.uptime_min = when;
    return e;
}

static void add(evlog_t *l, uint8_t kind, uint16_t when) {
    evlog_entry_t e = kind_evt(kind, when);
    evlog_append(l, &e);
}

static int of_kind(const evlog_t *l, uint8_t kind) {
    evlog_entry_t out[EVLOG_CAP];
    int n = evlog_read(l, out, EVLOG_CAP), k = 0;
    for (int i = 0; i < n; i++) k += out[i].kind == kind;
    return k;
}

// Newest first means strictly falling times: the order survives a removal from the middle.
static int in_order(const evlog_t *l) {
    evlog_entry_t out[EVLOG_CAP];
    int n = evlog_read(l, out, EVLOG_CAP);
    for (int i = 1; i < n; i++) if (out[i].uptime_min >= out[i - 1].uptime_min) return 0;
    return 1;
}

static void test_which_kinds_anyone_can_fake(void) {
    for (int k = EVLOG_NONE; k <= EVLOG_RECORDER; k++)
        CHECK(evlog_fakeable((uint8_t)k) == (k == EVLOG_DRONE || k == EVLOG_ROGUE_AP || k == EVLOG_RECORDER));
}

static void test_fakeable_kinds_hold_eight_slots(void) {
    evlog_t l; evlog_init(&l);
    uint16_t t = 0;
    add(&l, EVLOG_JAM, t++);
    add(&l, EVLOG_DRONE, t++);                       // time 1: the oldest drone
    add(&l, EVLOG_FOLLOWER, t++);
    for (int i = 0; i < 7; i++) add(&l, EVLOG_DRONE, t++);
    CHECK(of_kind(&l, EVLOG_DRONE) == 8 && evlog_count(&l) == 10);
    add(&l, EVLOG_DRONE, t++);                       // the ninth replaces time 1
    CHECK(of_kind(&l, EVLOG_DRONE) == 8 && evlog_count(&l) == 10 && in_order(&l));
    evlog_entry_t out[EVLOG_CAP];
    int n = evlog_read(&l, out, EVLOG_CAP);
    CHECK(out[0].uptime_min == 10 && out[n - 1].kind == EVLOG_JAM && out[n - 2].kind == EVLOG_FOLLOWER);
    CHECK(out[n - 3].uptime_min == 3);

    for (int i = 0; i < 200; i++) add(&l, i & 1 ? EVLOG_DRONE : EVLOG_ROGUE_AP, t++);
    CHECK(of_kind(&l, EVLOG_DRONE) == 8 && of_kind(&l, EVLOG_ROGUE_AP) == 8);
    CHECK(of_kind(&l, EVLOG_JAM) == 1 && of_kind(&l, EVLOG_FOLLOWER) == 1 && in_order(&l));
}

static void test_full_log_keeps_other_kinds(void) {
    evlog_t l; evlog_init(&l);
    uint16_t t = 0;
    for (int i = 0; i < EVLOG_CAP - 8; i++) add(&l, EVLOG_JAM, t++);
    for (int i = 0; i < 100; i++) add(&l, EVLOG_DRONE, t++);    // wraps the ring many times over
    CHECK(evlog_count(&l) == EVLOG_CAP && of_kind(&l, EVLOG_JAM) == EVLOG_CAP - 8 && in_order(&l));
    for (int i = 0; i < 3; i++) add(&l, EVLOG_JAM, t++);        // other kinds still push out the oldest
    CHECK(evlog_count(&l) == EVLOG_CAP && of_kind(&l, EVLOG_DRONE) == 8 && in_order(&l));
}

static void test_old_log_with_more_than_eight(void) {
    evlog_t l; evlog_init(&l);
    uint16_t t = 0;
    for (int i = 0; i < EVLOG_CAP + 5; i++) {        // as stored by the older firmware: no limit
        l.e[l.head] = kind_evt(EVLOG_DRONE, t++);
        l.head = (uint8_t)((l.head + 1) % EVLOG_CAP);
        if (l.count < EVLOG_CAP) l.count++;
    }
    CHECK(of_kind(&l, EVLOG_DRONE) == EVLOG_CAP);
    add(&l, EVLOG_JAM, t++);
    CHECK(of_kind(&l, EVLOG_DRONE) == EVLOG_CAP - 1 && in_order(&l));
    add(&l, EVLOG_DRONE, t++);
    CHECK(of_kind(&l, EVLOG_DRONE) == 8 && of_kind(&l, EVLOG_JAM) == 1 && in_order(&l));
    CHECK(sizeof(evlog_t) == 2 + EVLOG_CAP * sizeof(evlog_entry_t));   // the stored blob keeps its layout
}

static void check_json(const evlog_entry_t *e, const char *want) {
    char buf[192];
    int n = evlog_format_json(e, buf, sizeof(buf));
    CHECK(n == (int)strlen(want) && strcmp(buf, want) == 0);
    if (n >= 0 && strcmp(buf, want) != 0) printf("got %s\n", buf);
    // Exactly fitting passes; one byte less does not.
    CHECK(evlog_format_json(e, buf, strlen(want) + 1) == (int)strlen(want));
    CHECK(evlog_format_json(e, buf, strlen(want)) == -1);
    CHECK(evlog_format_json(e, buf, 0) == -1);
}

static void test_json_for_every_kind(void) {
    evlog_entry_t e = {0};
    e.boot = 3; e.uptime_min = 9;
    check_json(&e, "{\"kind\":\"none\",\"boot\":3,\"uptime_min\":9}");

    e.kind = EVLOG_BOOT;
    check_json(&e, "{\"kind\":\"boot\",\"boot\":3,\"uptime_min\":9}");

    e = jam_evt(6, -41, 12, 0); e.boot = 3; e.uptime_min = 9;
    check_json(&e, "{\"kind\":\"jam\",\"boot\":3,\"uptime_min\":9,\"band\":6,\"peak\":-41,\"rate\":12,\"dur\":0}");
    e.d.jam.duration_s = 75;
    check_json(&e, "{\"kind\":\"jam\",\"boot\":3,\"uptime_min\":9,\"band\":6,\"peak\":-41,\"rate\":12,\"dur\":75}");

    memset(&e.d, 0, sizeof(e.d));
    e.kind = EVLOG_FOLLOWER;
    e.d.follower.radio = 1; e.d.follower.tracker_kind = 3; e.d.follower.rssi = -55; e.d.follower.minutes = 12;
    check_json(&e, "{\"kind\":\"follower\",\"boot\":3,\"uptime_min\":9,\"radio\":1,\"tracker\":\"Tile\",\"rssi\":-55,\"minutes\":12}");

    memset(&e.d, 0, sizeof(e.d));
    e.kind = EVLOG_KIND_ALERT;
    e.d.kind_alert.tracker_kind = 1; e.d.kind_alert.present = 4; e.d.kind_alert.baseline = 2;
    check_json(&e, "{\"kind\":\"kind_alert\",\"boot\":3,\"uptime_min\":9,\"tracker\":\"Apple Find My\",\"present\":4,\"baseline\":2}");

    memset(&e.d, 0, sizeof(e.d));
    e.kind = EVLOG_CELL_ANOMALY;
    e.d.cell.band = 3; e.d.cell.flags = 3; e.d.cell.pci = 404; e.d.cell.sig_x10 = -450;
    check_json(&e, "{\"kind\":\"cell_anomaly\",\"boot\":3,\"uptime_min\":9,\"band\":3,\"flags\":3,\"pci\":404,\"sig_x10\":-450}");

    memset(&e.d, 0, sizeof(e.d));
    e.kind = EVLOG_DRONE;
    e.d.drone.src = 4; e.d.drone.rssi = -50; e.d.drone.freq_mhz = 5800;
    check_json(&e, "{\"kind\":\"drone\",\"boot\":3,\"uptime_min\":9,\"src\":\"SDR-VTX\",\"rssi\":-50,\"freq\":5800}");

    memset(&e.d, 0, sizeof(e.d));
    e.kind = EVLOG_RECORDER;
    e.d.recorder.maker = REC_M_FLOCK; e.d.recorder.sure = REC_SURE; e.d.recorder.rssi = -61;
    check_json(&e, "{\"kind\":\"recorder\",\"boot\":3,\"uptime_min\":9,\"maker\":\"Flock\",\"what\":\"number plate reader\",\"sure\":\"sure\",\"rssi\":-61}");

    memset(&e.d, 0, sizeof(e.d));
    e.kind = EVLOG_ROGUE_AP;
    e.d.rogue_ap.channel = 6; e.d.rogue_ap.rssi = -42;
    strcpy(e.d.rogue_ap.ssid, "a\"b\\<");
    check_json(&e, "{\"kind\":\"rogue_ap\",\"boot\":3,\"uptime_min\":9,\"ch\":6,\"rssi\":-42,\"ssid\":\"a\\u0022b\\u005c<\"}");
    strcpy(e.d.rogue_ap.ssid, "\x01 ~\x7f\xc3");
    check_json(&e, "{\"kind\":\"rogue_ap\",\"boot\":3,\"uptime_min\":9,\"ch\":6,\"rssi\":-42,\"ssid\":\"\\u0001 ~\\u007f\\u00c3\"}");
    memset(e.d.rogue_ap.ssid, 'x', sizeof(e.d.rogue_ap.ssid));       // no terminator: stays inside the field
    check_json(&e, "{\"kind\":\"rogue_ap\",\"boot\":3,\"uptime_min\":9,\"ch\":6,\"rssi\":-42,\"ssid\":\"xxxxxxxxxxxx\"}");
}

int main(void) {
    test_empty_log_reads_nothing();
    test_append_then_read_newest_first();
    test_wraparound_drops_oldest();
    test_read_honors_max();
    test_detail_round_trips();
    test_cell_anomaly_round_trips();
    test_drone_and_rogue_ap_round_trip();
    test_rate_bucket();
    test_which_kinds_anyone_can_fake();
    test_fakeable_kinds_hold_eight_slots();
    test_full_log_keeps_other_kinds();
    test_old_log_with_more_than_eight();
    test_json_for_every_kind();
    if (g_fail) { printf("%d FAILED\n", g_fail); return 1; }
    printf("OK\n");
    return 0;
}
