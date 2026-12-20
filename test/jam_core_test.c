#include "jam_core.h"
#include <stdio.h>
#include <string.h>

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

// Wi-Fi sample: MGMT good-frame rate + deauth/disassoc rate (noise_floor is a constant
// on real hardware, so it's gone — the Wi-Fi band detects frame floods, not RF energy).
static jam_wifi_sample_t wsamp_ch(uint16_t good, uint16_t deauth, uint8_t ch) {
    jam_wifi_sample_t w = {0};
    w.good_frames = good; w.deauth_frames = deauth; w.channel = ch;
    return w;
}
static jam_wifi_sample_t wsamp(uint16_t good, uint16_t deauth) {
    return wsamp_ch(good, deauth, 6);
}
static jam_ed_sample_t esamp(uint8_t ch, int8_t energy, uint8_t edv, uint16_t busy, uint16_t done) {
    jam_ed_sample_t e = {0};
    e.channel = ch; e.energy = energy; e.ed_valid = edv; e.cca_busy = busy; e.tx_done = done;
    return e;
}

// `secs` seconds of healthy traffic: normal ~10 MGMT/s, 0 deauth, quiet 15.4.
static uint32_t feed_healthy(jam_state_t *s, uint32_t t, int secs) {
    for (int i = 0; i < secs; i++) {
        jam_wifi_sample_t w = wsamp(10, 0);
        jam_ed_sample_t   e = esamp(15, -90, 1, 0, 5);
        jam_feed_wifi(s, &w, t); jam_feed_ed(s, &e, t); jam_tick(s, t); t += 1000;
    }
    return t;
}

// Wi-Fi MGMT flood (beacon spam / mgmt storm), 15.4 healthy.
static uint32_t feed_wifi_flood(jam_state_t *s, uint32_t t, int secs) {
    for (int i = 0; i < secs; i++) {
        jam_wifi_sample_t w = wsamp(300, 0);
        jam_ed_sample_t   e = esamp(15, -90, 1, 0, 5);
        jam_feed_wifi(s, &w, t); jam_feed_ed(s, &e, t); jam_tick(s, t); t += 1000;
    }
    return t;
}

// 802.15.4 jam: ED energy spike + CCA blocking TX; Wi-Fi healthy.
static uint32_t feed_154_jam(jam_state_t *s, uint32_t t, int secs) {
    for (int i = 0; i < secs; i++) {
        jam_wifi_sample_t w = wsamp(10, 0);
        jam_ed_sample_t   e = esamp(15, -60, 1, 30, 0);
        jam_feed_wifi(s, &w, t); jam_feed_ed(s, &e, t); jam_tick(s, t); t += 1000;
    }
    return t;
}

static void test_quiet_never_alerts(void) {
    jam_state_t s; jam_init(&s);
    jam_begin_safe(&s, 0, 5000);
    uint32_t t = feed_healthy(&s, 0, 5);
    t = feed_healthy(&s, t, 30);
    CHECK(!jam_active(&s));
}

static void test_baseline_learns(void) {
    jam_state_t s; jam_init(&s);
    jam_begin_safe(&s, 0, 5000);
    uint32_t t = 0;
    for (int i = 0; i < 5; i++) {
        jam_wifi_sample_t w = wsamp((uint16_t)(10 + i), 0);          // max = 14
        jam_ed_sample_t   e = esamp(15, (int8_t)(-90 + (i % 2)), 1, 0, 5);
        jam_feed_wifi(&s, &w, t); jam_feed_ed(&s, &e, t); jam_tick(&s, t); t += 1000;
    }
    jam_tick(&s, t);
    CHECK(s.good_base[6 - 1] == 14);      // learned MGMT ceiling for the fed channel (6)
    CHECK(s.good_base_set[6 - 1]);
    CHECK(s.ed_base_set[15 - 11]);
    CHECK(s.ed_base[15 - 11] == -90);
    CHECK(!s.abnormal_boot);
}

// abnormal-at-boot is a 15.4 concept now (Wi-Fi noise floor is constant): learning
// under a loud 15.4 channel flags it, and the sane-floor clamp keeps it detectable.
static void test_abnormal_boot_flagged(void) {
    jam_state_t s; jam_init(&s);
    jam_begin_safe(&s, 0, 3000);
    uint32_t t = 0;
    for (int i = 0; i < 3; i++) {
        jam_ed_sample_t e = esamp(15, -55, 1, 30, 0);   // 15.4 loud the whole window
        jam_feed_ed(&s, &e, t); jam_tick(&s, t); t += 1000;
    }
    jam_tick(&s, t);
    CHECK(s.abnormal_boot);
}

static void test_wifi_flood_asserts_then_clears(void) {
    jam_state_t s; jam_init(&s);
    jam_begin_safe(&s, 0, 5000);
    uint32_t t = feed_healthy(&s, 0, 5);
    t = feed_wifi_flood(&s, t, 2);
    CHECK(!jam_active(&s));                // 2s < JAM_ASSERT_SECS
    t = feed_wifi_flood(&s, t, 1);
    CHECK(jam_active(&s));                 // 3rd consecutive -> assert
    CHECK(s.band == JAM_BAND_WIFI);
    jam_status_t st; jam_get_status(&s, &st);
    CHECK(st.peak_rate >= 300);            // flood intensity recorded
    t = feed_healthy(&s, t, 9);
    CHECK(jam_active(&s));
    t = feed_healthy(&s, t, 1);
    CHECK(!jam_active(&s));                // cleared after JAM_CLEAR_SECS
}

static void test_wifi_deauth_storm_asserts(void) {
    jam_state_t s; jam_init(&s);
    jam_begin_safe(&s, 0, 5000);
    uint32_t t = feed_healthy(&s, 0, 5);
    for (int i = 0; i < 3; i++) {          // deauth flood (good rate normal, deauth high)
        jam_wifi_sample_t w = wsamp(15, 40);
        jam_ed_sample_t   e = esamp(15, -90, 1, 0, 5);
        jam_feed_wifi(&s, &w, t); jam_feed_ed(&s, &e, t); jam_tick(&s, t); t += 1000;
    }
    CHECK(jam_active(&s));
    CHECK(s.band & JAM_BAND_WIFI);
}

static void test_wifi_flood_blip_does_not_assert(void) {
    jam_state_t s; jam_init(&s);
    jam_begin_safe(&s, 0, 5000);
    uint32_t t = feed_healthy(&s, 0, 5);
    t = feed_wifi_flood(&s, t, 2);         // 2s blip
    t = feed_healthy(&s, t, 5);
    CHECK(!jam_active(&s));
}

// A merely BUSY environment (high learned ceiling) must not false-positive: the flood
// threshold scales with the learned normal rate.
static void test_busy_env_no_false_positive(void) {
    jam_state_t s; jam_init(&s);
    jam_begin_safe(&s, 0, 5000);
    uint32_t t = 0;
    for (int i = 0; i < 5; i++) {          // learn a busy site: ~50 MGMT/s normal
        jam_wifi_sample_t w = wsamp(50, 0);
        jam_ed_sample_t   e = esamp(15, -90, 1, 0, 5);
        jam_feed_wifi(&s, &w, t); jam_feed_ed(&s, &e, t); jam_tick(&s, t); t += 1000;
    }
    jam_tick(&s, t); t += 1000;
    for (int i = 0; i < 6; i++) {          // 150/s — busy but < 4x the 50/s ceiling
        jam_wifi_sample_t w = wsamp(150, 0);
        jam_ed_sample_t   e = esamp(15, -90, 1, 0, 5);
        jam_feed_wifi(&s, &w, t); jam_feed_ed(&s, &e, t); jam_tick(&s, t); t += 1000;
    }
    CHECK(!jam_active(&s));
}

// A flood on a normally-QUIET channel must trip, judged against THAT channel's
// learned normal — not a global ceiling inherited from the busiest channel. Under
// the old single global good_base (=50 from the busy channel) a 100/s flood on the
// quiet channel needs >= 200 to trip and is missed; per-channel (base 5) it trips.
static void test_wifi_flood_on_quiet_channel_trips(void) {
    jam_state_t s; jam_init(&s);
    jam_begin_safe(&s, 0, 5000);
    uint32_t t = 0;
    for (int i = 0; i < 5; i++) {                 // learn: ch6 busy ~50/s, ch1 quiet ~5/s
        jam_wifi_sample_t w6 = wsamp_ch(50, 0, 6);
        jam_wifi_sample_t w1 = wsamp_ch(5, 0, 1);
        jam_ed_sample_t   e  = esamp(15, -90, 1, 0, 5);
        jam_feed_wifi(&s, &w6, t); jam_feed_wifi(&s, &w1, t);
        jam_feed_ed(&s, &e, t); jam_tick(&s, t); t += 1000;
    }
    for (int i = 0; i < 4; i++) {                 // flood the quiet channel (ch1) at 100/s
        jam_wifi_sample_t w = wsamp_ch(100, 0, 1);
        jam_ed_sample_t   e = esamp(15, -90, 1, 0, 5);
        jam_feed_wifi(&s, &w, t); jam_feed_ed(&s, &e, t); jam_tick(&s, t); t += 1000;
    }
    CHECK(jam_active(&s));
    CHECK(s.band & JAM_BAND_WIFI);
}

// Each channel learns its own ceiling; a channel never fed stays unset.
static void test_per_channel_baseline_learns_independently(void) {
    jam_state_t s; jam_init(&s);
    jam_begin_safe(&s, 0, 5000);
    uint32_t t = 0;
    for (int i = 0; i < 5; i++) {
        jam_wifi_sample_t w6 = wsamp_ch(50, 0, 6);
        jam_wifi_sample_t w1 = wsamp_ch(5, 0, 1);
        jam_ed_sample_t   e  = esamp(15, -90, 1, 0, 5);
        jam_feed_wifi(&s, &w6, t); jam_feed_wifi(&s, &w1, t);
        jam_feed_ed(&s, &e, t); jam_tick(&s, t); t += 1000;
    }
    jam_tick(&s, t);
    CHECK(s.good_base_set[6 - 1] && s.good_base[6 - 1] == 50);
    CHECK(s.good_base_set[1 - 1] && s.good_base[1 - 1] == 5);
    CHECK(!s.good_base_set[11 - 1]);   // a channel never fed stays unset
}

// A channel not seen during learning falls back to the global-max ceiling (today's
// behavior), not to 0 — so a merely-busy burst on it doesn't false-trip. If the
// fallback were 0, 150/s would clear 0*MULT and trip; against the global max (50)
// it needs >= 200 and stays quiet.
static void test_unseen_channel_falls_back_to_global_max(void) {
    jam_state_t s; jam_init(&s);
    jam_begin_safe(&s, 0, 5000);
    uint32_t t = 0;
    for (int i = 0; i < 5; i++) {                 // learn ONLY ch6 @ 50/s
        jam_wifi_sample_t w = wsamp_ch(50, 0, 6);
        jam_ed_sample_t   e = esamp(15, -90, 1, 0, 5);
        jam_feed_wifi(&s, &w, t); jam_feed_ed(&s, &e, t); jam_tick(&s, t); t += 1000;
    }
    for (int i = 0; i < 6; i++) {                 // 150/s on the unlearned ch11
        jam_wifi_sample_t w = wsamp_ch(150, 0, 11);
        jam_ed_sample_t   e = esamp(15, -90, 1, 0, 5);
        jam_feed_wifi(&s, &w, t); jam_feed_ed(&s, &e, t); jam_tick(&s, t); t += 1000;
    }
    CHECK(!jam_active(&s));
}

static void test_154_jam_asserts(void) {
    jam_state_t s; jam_init(&s);
    jam_begin_safe(&s, 0, 5000);
    uint32_t t = feed_healthy(&s, 0, 5);
    t = feed_154_jam(&s, t, 3);
    CHECK(jam_active(&s));
    CHECK(s.band & JAM_BAND_154);
}

static void test_energy_without_tx_block_is_quiet(void) {
    jam_state_t s; jam_init(&s);
    jam_begin_safe(&s, 0, 5000);
    uint32_t t = feed_healthy(&s, 0, 5);
    for (int i = 0; i < 6; i++) {
        jam_wifi_sample_t w = wsamp(10, 0);
        jam_ed_sample_t   e = esamp(15, -55, 1, 2, 5);   // loud but TX completing fine
        jam_feed_wifi(&s, &w, t); jam_feed_ed(&s, &e, t); jam_tick(&s, t); t += 1000;
    }
    CHECK(!jam_active(&s));
}

// HIL-derived: the 15.4 radio transmits only a few frames/sec. A real jam blocks most
// of them (skips dominate confirms) but tx_done rarely hits exactly 0. With strong ED
// energy this must still assert.
static void test_154_low_txrate_jam_asserts(void) {
    jam_state_t s; jam_init(&s);
    jam_begin_safe(&s, 0, 5000);
    uint32_t t = feed_healthy(&s, 0, 5);
    for (int i = 0; i < 4; i++) {
        jam_wifi_sample_t w = wsamp(10, 0);
        jam_ed_sample_t   e = esamp(15, -58, 1, 4, 1);   // loud, 4 skips vs 1 confirm
        jam_feed_wifi(&s, &w, t); jam_feed_ed(&s, &e, t); jam_tick(&s, t); t += 1000;
    }
    CHECK(jam_active(&s));
    CHECK(s.band & JAM_BAND_154);
}

// A 15.4 jammer blasting during the learning window teaches a corrupt (loud) per-channel
// baseline; the sane-floor clamp must keep it detectable and the flag must surface.
static void test_jammer_at_boot_154_still_detected(void) {
    jam_state_t s; jam_init(&s);
    jam_begin_safe(&s, 0, 5000);
    uint32_t t = 0;
    for (int i = 0; i < 5; i++) {
        jam_ed_sample_t e = esamp(15, -60, 1, 30, 0);
        jam_feed_ed(&s, &e, t); jam_tick(&s, t); t += 1000;
    }
    jam_tick(&s, t); t += 1000;
    for (int i = 0; i < 4; i++) {
        jam_ed_sample_t e = esamp(15, -60, 1, 30, 0);
        jam_feed_ed(&s, &e, t); jam_tick(&s, t); t += 1000;
    }
    CHECK(jam_active(&s));
    CHECK(s.band & JAM_BAND_154);
    jam_status_t st; jam_get_status(&s, &st);
    CHECK(st.abnormal);
}

// A jam episode whose bands change mid-ramp must still be labelled with every
// band seen: a 15.4 energy jam for 2s, then a Wi-Fi flood on the 3rd (asserting)
// second while the 15.4 jam stops. Both bands, and the 15.4 peak energy from the
// ramp, must be recorded — not just the band present on the asserting tick.
static void test_mixed_band_ramp_records_both(void) {
    jam_state_t s; jam_init(&s);
    jam_begin_safe(&s, 0, 5000);
    uint32_t t = feed_healthy(&s, 0, 5);        // learn baselines
    t = feed_154_jam(&s, t, 2);                 // et only; assert_secs -> 2, not yet jammed
    CHECK(!jam_active(&s));
    // 3rd trip-second: 15.4 jam stops, a Wi-Fi flood starts -> asserts now.
    jam_wifi_sample_t w = wsamp(300, 0);
    jam_ed_sample_t   e = esamp(15, -90, 1, 0, 5);   // 15.4 back to quiet/healthy
    jam_feed_wifi(&s, &w, t); jam_feed_ed(&s, &e, t); jam_tick(&s, t); t += 1000;
    CHECK(jam_active(&s));
    jam_status_t st; jam_get_status(&s, &st);
    CHECK(st.band == JAM_BAND_BOTH);            // both bands seen across the episode ramp
    CHECK(st.peak_energy >= -60);               // the 15.4 energy from the ramp is remembered
    CHECK(st.peak_rate >= 300);                 // and the Wi-Fi flood intensity
}

// The Wi-Fi flood threshold (learned_ceiling * MULT) must be computed in 32-bit.
// A pathologically high learned ceiling whose *4 overflows a uint16 would collapse
// the threshold to ~0 and false-positive a merely busy channel.
static void test_flood_threshold_no_u16_truncation(void) {
    jam_state_t s; jam_init(&s);
    jam_begin_safe(&s, 0, 3000);
    uint32_t t = 0;
    for (int i = 0; i < 3; i++) {               // learn ceiling 16384 (16384*4 wraps u16 -> 0)
        jam_wifi_sample_t w = wsamp(16384, 0);
        jam_ed_sample_t   e = esamp(15, -90, 1, 0, 5);
        jam_feed_wifi(&s, &w, t); jam_feed_ed(&s, &e, t); jam_tick(&s, t); t += 1000;
    }
    jam_tick(&s, t); t += 1000;
    CHECK(s.good_base[6 - 1] == 16384);
    for (int i = 0; i < 4; i++) {               // 100/s: above the 80 floor, far below 4x ceiling
        jam_wifi_sample_t w = wsamp(100, 0);
        jam_ed_sample_t   e = esamp(15, -90, 1, 0, 5);
        jam_feed_wifi(&s, &w, t); jam_feed_ed(&s, &e, t); jam_tick(&s, t); t += 1000;
    }
    CHECK(!jam_active(&s));                      // must NOT trip (would with a truncated threshold)
}

static void test_status_reports_band_peak_and_duration(void) {
    jam_state_t s; jam_init(&s);
    jam_begin_safe(&s, 0, 5000);
    uint32_t t = feed_healthy(&s, 0, 5);
    t = feed_154_jam(&s, t, 5);
    jam_status_t st; jam_get_status(&s, &st);
    CHECK(st.jammed);
    CHECK(st.band & JAM_BAND_154);
    CHECK(st.duration_s >= 3);
    CHECK(st.peak_energy >= -60);
}

static void test_sdr_cellular_jam_asserts(void) {
    jam_state_t s; jam_init(&s);
    jam_begin_safe(&s, 0, 5000);
    uint32_t t = 0;
    for (int i = 0; i < 5; i++) {
        jam_sdr_sample_t r = { .center_mhz = 1860, .peak_dbm = -88, .floor_dbm = -98, .valid = true };
        jam_feed_sdr(&s, &r, t); jam_tick(&s, t); t += 1000;
    }
    jam_tick(&s, t); t += 1000;
    // Cellular Band 3 barrage jump: -88 -> -42 dBm
    for (int i = 0; i < 3; i++) {
        jam_sdr_sample_t r = { .center_mhz = 1860, .peak_dbm = -42, .floor_dbm = -95, .valid = true };
        jam_feed_sdr(&s, &r, t); jam_tick(&s, t); t += 1000;
    }
    CHECK(jam_active(&s));
    jam_status_t st; jam_get_status(&s, &st);
    CHECK(st.band & JAM_BAND_SDR);
    CHECK(st.peak_energy == -42);
}

int main(void) {
    test_quiet_never_alerts();
    test_baseline_learns();
    test_abnormal_boot_flagged();
    test_wifi_flood_asserts_then_clears();
    test_wifi_deauth_storm_asserts();
    test_wifi_flood_blip_does_not_assert();
    test_busy_env_no_false_positive();
    test_wifi_flood_on_quiet_channel_trips();
    test_per_channel_baseline_learns_independently();
    test_unseen_channel_falls_back_to_global_max();
    test_154_jam_asserts();
    test_energy_without_tx_block_is_quiet();
    test_154_low_txrate_jam_asserts();
    test_jammer_at_boot_154_still_detected();
    test_mixed_band_ramp_records_both();
    test_flood_threshold_no_u16_truncation();
    test_status_reports_band_peak_and_duration();
    test_sdr_cellular_jam_asserts();
    if (g_fail) { printf("%d FAILED\n", g_fail); return 1; }
    printf("OK\n");
    return 0;
}
