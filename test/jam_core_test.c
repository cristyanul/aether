#include "jam_core.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

// Wi-Fi sample: MGMT good-frame rate + deauth/disassoc rate (noise_floor is a constant
// on real hardware, so it's gone — the Wi-Fi band detects frame floods, not RF energy).
static jam_wifi_sample_t wsamp_ch(uint16_t good, uint16_t deauth, uint8_t ch) {
    jam_wifi_sample_t w = {0};
    w.good_frames = good; w.deauth_frames = deauth; w.channel = ch;
    w.sniffing = true;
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

// 802.15.4 jam: ED energy spike + CCA blocking TX; nothing decoded.
static uint32_t feed_154_jam(jam_state_t *s, uint32_t t, int secs) {
    for (int i = 0; i < secs; i++) {
        jam_wifi_sample_t w = wsamp(0, 0);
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
    for (int i = 0; i < 120; i++, t += 1000) {     // TX blocked, Wi-Fi decodes: a busy neighbour
        jam_wifi_sample_t w = wsamp(10, 0);
        jam_ed_sample_t   e = esamp(15, -60, 1, 30, 0);
        jam_feed_wifi(&s, &w, t); jam_feed_ed(&s, &e, t); jam_tick(&s, t);
    }
    CHECK(!jam_active(&s));
    t = feed_154_jam(&s, t, 40);
    CHECK(jam_active(&s));
    CHECK(s.band & JAM_BAND_154);
}

static void test_energy_without_tx_block_is_quiet(void) {
    jam_state_t s; jam_init(&s);
    jam_begin_safe(&s, 0, 5000);
    uint32_t t = feed_healthy(&s, 0, 5);
    for (int i = 0; i < 90; i++) {
        jam_wifi_sample_t w = wsamp(0, 0);
        jam_ed_sample_t   e = esamp(15, -55, 1, 2, 5);   // loud but TX completing fine
        jam_feed_wifi(&s, &w, t); jam_feed_ed(&s, &e, t); jam_tick(&s, t); t += 1000;
    }
    CHECK(!jam_active(&s));
}

// Claimed for an earlier version, not measured for this one: the 15.4 radio transmits only a few frames/sec. A real jam blocks most
// of them (skips dominate confirms) but tx_done rarely hits exactly 0. With strong ED
// energy this must still assert.
static void test_154_low_txrate_jam_asserts(void) {
    jam_state_t s; jam_init(&s);
    jam_begin_safe(&s, 0, 5000);
    uint32_t t = feed_healthy(&s, 0, 5);
    for (int i = 0; i < 30; i++) {
        jam_wifi_sample_t w = wsamp(0, 0);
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
    for (int i = 0; i < 70; i++) {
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
    while (s.assert_secs < 2) t = feed_154_jam(&s, t, 1);   // et only; not yet jammed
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
    t = feed_154_jam(&s, t, 30);
    jam_status_t st; jam_get_status(&s, &st);
    CHECK(st.jammed);
    CHECK(st.band & JAM_BAND_154);
    CHECK(st.duration_s >= 3);
    CHECK(st.peak_energy >= -60);
}

static void test_only_2g4_sweeps_count(void) {
    jam_state_t s; jam_init(&s);
    jam_begin_safe(&s, 0, 5000);
    for (uint32_t t = 0; t < 120000; t += 1000) {
        jam_sdr_sample_t r = { .center_mhz = 1860, .peak_dbm = (int8_t)(t < 5000 ? -88 : -30),
                               .floor_dbm = (int8_t)(t < 5000 ? -98 : -35), .valid = true };
        jam_feed_sdr(&s, &r, t); jam_tick(&s, t);
    }
    CHECK(!jam_active(&s) && !s.sdr_floor_set);
}

// ---- real sample rates, and nothing transmitted ----

// Learn a place for 180 s: `tenths`/10 MGMT frames/s, quiet 15.4, quiet SDR. No own transmissions.
static uint32_t learn_place(jam_state_t *s, int tenths) {
    jam_init(s);
    jam_begin_safe(s, 0, 180000);
    uint32_t t = 0;
    for (int i = 0; i < 180; i++) {
        jam_wifi_sample_t w = wsamp((uint16_t)((i + 1) * tenths / 10 - i * tenths / 10), 0);
        jam_ed_sample_t   e = esamp(15, -90, 1, 0, 0);
        jam_sdr_sample_t  r = { .center_mhz = 2440, .peak_dbm = -88, .floor_dbm = -95, .valid = true };
        jam_feed_wifi(s, &w, t); jam_feed_ed(s, &e, t); jam_feed_sdr(s, &r, t);
        jam_tick(s, t); t += 1000;
    }
    return t;
}

// One second with nothing transmitted.
static void silent_sec(jam_state_t *s, uint32_t *t, uint16_t frames, bool sniffing, int8_t energy) {
    jam_wifi_sample_t w = wsamp(frames, 0); w.sniffing = sniffing;
    jam_ed_sample_t   e = esamp(15, energy, 1, 0, 0);
    jam_feed_wifi(s, &w, *t); jam_feed_ed(s, &e, *t); jam_tick(s, *t); *t += 1000;
}

// The second (1-based) in which the alarm rose, 0 if it never did.
static int silent_run(jam_state_t *s, uint32_t *t, int secs, uint16_t frames, bool sniffing, int8_t energy) {
    int at = 0;
    for (int i = 1; i <= secs; i++) {
        silent_sec(s, t, frames, sniffing, energy);
        if (!at && jam_active(s)) at = i;
    }
    return at;
}

// A tripping sample fed at time t: is it still what the tick `age` ms later sees?
static bool held_at(int source, uint32_t age) {
    jam_state_t s;
    uint32_t t = learn_place(&s, 120);
    jam_wifi_sample_t w = wsamp(300, 0);
    jam_ed_sample_t   e = esamp(15, -30, 1, 0, 0), none = esamp(15, -90, 0, 0, 0);
    jam_sdr_sample_t  r = { .center_mhz = 2440, .peak_dbm = -25, .floor_dbm = -30, .valid = true };
    if (source < 2) {                                     // nothing decoded, the run built up
        for (int i = 0; i < 30; i++, t += 1000) {
            jam_wifi_sample_t lost = wsamp(0, 0);
            jam_feed_wifi(&s, &lost, t);
            if (source == 1) jam_feed_ed(&s, &e, t);
            if (source == 0 && i >= 21 && i % 3 == 0) jam_feed_sdr(&s, &r, t);
            jam_tick(&s, t);
        }
    }
    if (source == 0) jam_feed_sdr(&s, &r, t);
    if (source == 1) jam_feed_ed(&s, &e, t);
    if (source == 2) jam_feed_wifi(&s, &w, t);
    jam_tick(&s, t);
    uint8_t counted = s.assert_secs;
    jam_feed_ed(&s, &none, t + age);                      // no ED result is not a newer sample
    jam_tick(&s, t + age);
    CHECK(counted > 0 && s.assert_secs <= counted);       // a held sample never counts again
    return s.clear_secs == 0;
}

static void test_held_samples_expire(void) {
    CHECK(held_at(0, 7000) && !held_at(0, 7001));         // SDR
    CHECK(held_at(1, 3500) && !held_at(1, 3501));         // ED
    CHECK(held_at(2, 1500) && !held_at(2, 1501));         // Wi-Fi
}

static void test_sdr_every_third_tick_jams(void) {
    for (int ed_on = 0; ed_on < 2; ed_on++) {
        jam_state_t s;
        uint32_t t = learn_place(&s, 120);
        int at = 0;
        for (int i = 1; i <= 120; i++, t += 1000) {
            jam_wifi_sample_t w = wsamp(0, 0);
            jam_ed_sample_t   e = esamp(15, -90, 1, 0, 0);
            jam_sdr_sample_t  r = { .center_mhz = 2440, .peak_dbm = -25, .floor_dbm = -30, .valid = true };
            jam_feed_wifi(&s, &w, t);
            if (ed_on) jam_feed_ed(&s, &e, t);
            if (i % 3 == 1) jam_feed_sdr(&s, &r, t);
            jam_tick(&s, t);
            if (!at && jam_active(&s)) at = i;
        }
        if (ed_on) CHECK(!at);                             // quiet 802.15.4 channels: no jammer
        else CHECK(at >= 10 && at <= 40 && s.band == JAM_BAND_SDR);
    }
}

static void test_one_loud_sdr_sample_never_jams(void) {
    jam_state_t s;
    uint32_t t = learn_place(&s, 120);
    for (int i = 0; i < 60; i++, t += 1000) {
        jam_sdr_sample_t r = { .center_mhz = 2440, .peak_dbm = i ? -88 : -25, .floor_dbm = i ? -98 : -30,
                               .valid = true };
        if (i % 3 == 0) jam_feed_sdr(&s, &r, t);
        jam_tick(&s, t);
        CHECK(!jam_active(&s));
    }
}

static void test_silent_jam_with_decoding_collapsed(void) {
    jam_state_t s;
    uint32_t t = learn_place(&s, 120);
    int at = silent_run(&s, &t, 30, 0, true, -30);
    CHECK(at >= 10 && at <= 40);
    CHECK(s.band == JAM_BAND_154);

    t = learn_place(&s, 120);
    CHECK(!silent_run(&s, &t, 600, 12, true, -30));       // loud, but still decoding
}

static void test_silent_hot_but_decoding_never_jams(void) {
    for (uint32_t seed = 1; seed <= 20; seed++) {
        jam_state_t s;
        uint32_t t = learn_place(&s, 120), x = seed * 2654435761u;
        int jammed = 0;
        for (int i = 0; i < 3600; i++) {
            x ^= x << 13; x ^= x >> 17; x ^= x << 5;
            silent_sec(&s, &t, (uint16_t)(8 + (x >> 8) % 9), true, x % 10 < 6 ? -30 : -90);
            jammed += jam_active(&s);
        }
        CHECK(!jammed);
    }
}

static void test_silent_quiet_place_needs_a_minute(void) {
    jam_state_t s;
    uint32_t t = learn_place(&s, 2);                      // 0.2 frames/s
    int at = silent_run(&s, &t, 90, 0, true, -30);
    CHECK(at >= 60 && at <= 75);
}

static void test_busy_place_going_quiet_at_night_never_jams(void) {
    jam_state_t s;
    uint32_t t = learn_place(&s, 120);
    CHECK(!silent_run(&s, &t, 3600, 1, true, -90));
}

static void test_not_sniffing_is_not_silence(void) {
    jam_state_t s;
    uint32_t t = learn_place(&s, 120);
    CHECK(!silent_run(&s, &t, 30, 0, false, -90));
    t = learn_place(&s, 120);
    CHECK(!silent_run(&s, &t, 30, 0, false, -30));

    jam_init(&s);                                         // nor does it lower the learned mean
    jam_begin_safe(&s, 0, 180000);
    for (t = 0; t < 180000; ) {
        bool on = (t / 1000) % 2;
        silent_sec(&s, &t, on ? 12 : 0, on, -90);
    }
    CHECK(silent_run(&s, &t, 40, 1, true, -30));          // 1 of 12 frames/s is a collapse, 1 of 6 is not
}

// A jam found through blocked transmissions makes Aether stop transmitting: the alarm must hold.
static void test_alarm_holds_when_transmissions_stop(void) {
    jam_state_t s;
    uint32_t t = learn_place(&s, 120);
    for (int i = 0; i < 30; i++, t += 1000) {
        jam_wifi_sample_t w = wsamp(0, 0);
        jam_ed_sample_t   e = esamp(15, -30, 1, 30, 0);
        jam_feed_wifi(&s, &w, t); jam_feed_ed(&s, &e, t); jam_tick(&s, t);
    }
    CHECK(jam_active(&s));
    for (int i = 0; i < 60; i++) {
        silent_sec(&s, &t, 0, true, -30);
        CHECK(jam_active(&s));
    }
}

// ---- places as the radios see them ----

static uint32_t rx;
static uint32_t r32(void) { rx ^= rx << 13; rx ^= rx >> 17; rx ^= rx << 5; return rx; }
static double uni(void) { return (r32() >> 8) / 16777216.0; }
static bool chance(double p) { return uni() < p; }
static int poisson(double m) {
    double l = exp(-m), p = 1;
    int k = 0;
    do { k++; p *= uni(); } while (p > l);
    return k - 1;
}

// One second of the Silent sniffer: four 250 ms dwells on weighted channels (decoys_wifi.c), ten
// beacons a second from each access point. `aps`: 1 = one on channel 6, 3 or 6 = shared by 1, 6, 11.
// `keep`: the share of beacons that still gets through.
// While an alert waits for its network, every 4th hop is one of all channels in turn.
static bool s_alert_waits;
static uint16_t hop_frames(int aps, double keep) {
    static uint32_t hop;
    int n = 0;
    for (int d = 0; d < 4; d++) {
        int r = (int)(r32() % 100), ch = r < 30 ? 1 : r < 60 ? 6 : r < 85 ? 11 : 1 + (int)(r32() % 13);
        if (s_alert_waits && hop++ % 4 == 0) ch = 1 + (int)(hop / 4 % 13);
        int here = aps == 1 ? ch == 6 : ch == 1 || ch == 6 || ch == 11 ? aps / 3 : 0;
        if (here) n += poisson(2.44 * here * keep);
    }
    return (uint16_t)n;
}

// The peak of one S3 sweep: `centres` of its three hear an emitter on air a share `duty` of the
// time, four captures each, which see it independently or all at the same moment.
static int8_t sweep_peak(double duty, int centres, int level, bool same_moment) {
    int best = -90;
    for (int c = 0; c < centres; c++) {
        int hits = 0;
        if (same_moment) hits = chance(duty) ? 4 : 0;
        else for (int b = 0; b < 4; b++) hits += chance(duty);
        int v = hits ? level + (int)lround(10 * log10(hits / 4.0)) : -90;
        if (v > best) best = v;
    }
    return (int8_t)best;
}

// Aether's radios around one jam core: a 1 Hz tick, a sweep every 3.2 s, an ED result every 1.04 s
// on the next 802.15.4 channel each time (idle) or on a random one (transmitting).
typedef struct {
    jam_state_t s;
    uint32_t t, sweep_at, ed_at;
    int ch;
    unsigned unlearned;                     // bit i: channel 11+i gets no ED result while learning
    int alarms;
    bool was;
} sim_t;

typedef struct {
    int frames;                             // this second's decoded frames
    bool sent, txing;                       // decoys allowed; 15.4 transmissions, all blocked
    int sweep;                              // peak dBm, 0 = no S3
    bool wide;                              // across the whole band: the floor is 5 dB under the peak
    int ed;                                 // dBm, 0 = no 15.4
} sec_t;

static void sim_sec(sim_t *m, sec_t a) {
    jam_wifi_sample_t w = wsamp((uint16_t)a.frames, 0);
    w.sent = a.sent;
    jam_feed_wifi(&m->s, &w, m->t);
    if (a.sweep && m->t >= m->sweep_at) {
        jam_sdr_sample_t r = { .center_mhz = 2440, .peak_dbm = (int8_t)a.sweep,
                               .floor_dbm = (int8_t)(a.wide ? a.sweep - 5 : -95), .valid = true };
        jam_feed_sdr(&m->s, &r, m->t);
        m->sweep_at += 3200;
    }
    if (a.ed && m->t >= m->ed_at) {
        int ch = a.txing ? 11 + (int)(r32() % 16) : 11 + (m->ch++ % 16);
        bool none = m->s.learning && (m->unlearned & (1u << (ch - 11)));
        jam_ed_sample_t e = esamp((uint8_t)ch, (int8_t)a.ed, !none, a.txing ? 8 : 0, 0);
        jam_feed_ed(&m->s, &e, m->t);
        m->ed_at += 1040;
    }
    jam_tick(&m->s, m->t);
    bool j = jam_active(&m->s);
    m->alarms += j && !m->was;
    m->was = j;
    m->t += 1000;
}

static void sim_start(sim_t *m, uint32_t seed) {
    memset(m, 0, sizeof(*m));
    rx = seed * 2654435761u + 1;
    jam_init(&m->s);
    jam_begin_safe(&m->s, 0, 180000);
}

// Seconds until the alarm under a full-band jammer: nothing decoded, energy everywhere. 0 = none.
static int jammed_after(sim_t *m, int secs, int ed, int sweep) {
    for (int i = 1; i <= secs; i++) {
        sim_sec(m, (sec_t){ .ed = ed, .sweep = sweep, .wide = true });
        if (jam_active(&m->s)) return i;
    }
    return 0;
}

static void test_healthy_wifi_never_alarms(void) {
    static const struct { double learned, duty; int centres, level; bool sent; } c[] = {
        { .02, .02, 2, -40, false },        // idle router
        { .05, .05, 3, -30, true },         // own transmissions
        { .02, .12, 2, -40, false },        // video call
        { .02, .30, 2, -30, false },        // hotspot
        { .02, .60, 2, -40, false },        // download
    };
    for (int k = 0; k < 5; k++)
    for (int same = 0; same < 2; same++)
    for (int aps = 1; aps <= 6; aps += 5) {
        int runs = 0;
        for (uint32_t run = 1; run <= 100; run++) {
            sim_t m;
            sim_start(&m, run * 97u + (uint32_t)(k * 8 + same * 2 + aps));
            for (int i = 0; i < 180 + 14400; i++) {
                double d = i < 180 ? c[k].learned : c[k].duty;
                sim_sec(&m, (sec_t){ .frames = hop_frames(aps, 1), .sent = c[k].sent,
                                     .sweep = sweep_peak(d, c[k].centres, c[k].level, same) });
            }
            runs += m.alarms > 0;
        }
        if (runs > 1) printf("healthy case %d same=%d aps=%d: %d runs alarm\n", k, same, aps, runs);
        CHECK(runs <= 1);
    }
}

static void test_microwave_never_alarms(void) {
    static const double keep[] = { .5, .3 };
    for (int k = 0; k < 2; k++)
    for (int same = 0; same < 2; same++)
    for (int aps = 1; aps <= 6; aps += 5) {
        int runs = 0;
        for (uint32_t run = 1; run <= 100; run++) {
            sim_t m;
            sim_start(&m, run * 89u + (uint32_t)(k * 8 + same * 2 + aps));
            for (int i = 0; i < 180 + 1800; i++) {
                bool on = i >= 180;
                sim_sec(&m, (sec_t){ .frames = hop_frames(aps, on ? keep[k] : 1),
                                     .sweep = sweep_peak(on ? .5 : .02, 3, -30, same),
                                     .ed = on && chance(.5) ? -40 : -100 });
            }
            runs += m.alarms > 0;
        }
        if (runs > 1) printf("microwave keep=%.1f same=%d aps=%d: %d runs alarm\n", keep[k], same, aps, runs);
        CHECK(runs <= 1);
    }
}

static void test_train_after_the_office_never_alarms(void) {
    int runs = 0;
    for (uint32_t run = 1; run <= 100; run++) {
        sim_t m;
        sim_start(&m, run * 83u);
        for (int i = 0; i < 180 + 3600; i++) {
            bool train = i >= 180;
            sim_sec(&m, (sec_t){ .frames = poisson(train ? 6 : 40),
                                 .sweep = train && chance(.6) ? -40 : -90,
                                 .ed = train && chance(.6) ? -60 : -100 });
        }
        runs += m.alarms > 0;
    }
    if (runs > 1) printf("train: %d runs alarm\n", runs);
    CHECK(runs <= 1);
}

// The scene that sets a lower limit to JAM_DECODE_SECS. Over 10,000 runs 0.09 % alarm, and 0.67 % while an alert
// waits; the limits leave room for other seeds.
static void hopping_sniffer_with_one_ap(uint32_t n, int most) {
    int runs = 0;
    for (uint32_t run = 1; run <= n; run++) {
        sim_t m;
        sim_start(&m, run * 79u);
        for (int i = 0; i < 180 + 3600; i++) {
            bool up = i >= 180;
            sim_sec(&m, (sec_t){ .frames = hop_frames(1, 1), .sweep = up ? -40 : -90, .ed = up ? -30 : -100 });
        }
        runs += m.alarms > 0;
    }
    if (runs > most) printf("one hopping AP, alert waits %d: %d of %u runs alarm\n", s_alert_waits, runs, n);
    CHECK(runs <= most);
}

static void test_hopping_sniffer_with_one_ap_never_alarms(void) {
    hopping_sniffer_with_one_ap(100, 1);
    s_alert_waits = true;
    hopping_sniffer_with_one_ap(1000, 15);
    s_alert_waits = false;
}

static void test_busier_place_then_a_jammer(void) {
    for (uint32_t run = 1; run <= 100; run++)
    for (int stay = 60; stay <= 1860; stay += 1800) {
        sim_t m;
        sim_start(&m, run * 73u);
        for (int i = 0; i < 180 + stay; i++)
            sim_sec(&m, (sec_t){ .frames = poisson(i < 180 ? 6 : 40), .sweep = -90, .ed = -100 });
        CHECK(!m.alarms);
        int at = jammed_after(&m, 60, -30, 0);
        CHECK(at > 0 && at <= 40);
    }
}

// The ED walk alone, then the sweeps alone: each must find a jammer by itself.
static void test_silent_jammer_is_found(void) {
    static const unsigned unlearned[] = { 0, 1u << 6, 0xAAAAu };
    int sum = 0;
    for (int k = 0; k < 3; k++)
    for (uint32_t run = 1; run <= 100; run++) {
        sim_t m;
        sim_start(&m, run * 71u);
        m.unlearned = unlearned[k];
        for (int i = 0; i < 180; i++) sim_sec(&m, (sec_t){ .frames = hop_frames(6, 1), .ed = -100 });
        int at = jammed_after(&m, 60, -30, 0);
        CHECK(at > 0 && at <= 40);
        sum += at;
    }
    CHECK(sum <= 20 * 300);                         // on average
}

static void test_sdr_only_jammer_is_found(void) {
    int sum = 0;
    for (int aps = 1; aps <= 6; aps += 5)
    for (uint32_t run = 1; run <= 100; run++) {
        sim_t m;
        sim_start(&m, run * 67u);
        for (int i = 0; i < 180; i++)
            sim_sec(&m, (sec_t){ .frames = hop_frames(aps, 1), .sweep = sweep_peak(.02, 3, -40, false) });
        int at = jammed_after(&m, 60, 0, -25);
        CHECK(at > 0 && at <= 40);
        sum += at;
    }
    CHECK(sum <= 20 * 200);                         // on average
    sim_t m;                                        // 0.2 frames/s: the long rule
    sim_start(&m, 5);
    for (int i = 0; i < 180; i++) sim_sec(&m, (sec_t){ .frames = i % 5 == 0, .sweep = -90 });
    int at = jammed_after(&m, 120, 0, -25);
    CHECK(at > 60 && at <= 90);

    sim_start(&m, 5);                               // ... which Aether's own transmissions reset
    for (int i = 0; i < 180 + 600; i++)
        sim_sec(&m, (sec_t){ .frames = i < 180 && i % 5 == 0, .sent = i % 30 == 0, .sweep = i < 180 ? -90 : -25,
                             .wide = i >= 180 });
    CHECK(!m.alarms);
}

// Healthy access points on channels 6 (or 1, 6, 11), their energy on 802.15.4, and Aether's own
// ten frames a second, two thirds of them on the Thread home channel.
static void test_healthy_air_with_own_tx_never_alarms(void) {
    static const double duty[] = { .12, .3, .6 };
    for (int aps = 1; aps <= 3; aps += 2)
    for (int k = 0; k < 3; k++)
    for (int home = 18; home <= 25; home += 7)              // under channel 6, and clear of all three
    for (int skips = 0; skips < 2; skips++) {
        int runs = 0;
        for (uint32_t run = 1; run <= 100; run++) {
            sim_t m;
            sim_start(&m, run * 103u + (uint32_t)(k * 16 + aps + home * 2 + skips));
            int walk = 0;
            for (int i = 0; i < 180 + 3600; i++, m.t += 1000) {
                double d = i < 180 ? .02 : duty[k];
                bool tx = !jam_active(&m.s);
                jam_wifi_sample_t w = wsamp(hop_frames(aps, 1), 0);
                w.sent = tx;
                int busy = 0, done = 0, last = home;
                for (int f = 0; tx && f < 10; f++) {
                    last = chance(2. / 3) ? home : 11 + (int)(r32() % 16);
                    bool under = (last >= 16 && last <= 19) || (aps == 3 && ((last <= 14) || (last >= 21 && last <= 24)));
                    if ((under && chance(d)) || (skips && chance(.3))) busy++;
                    else done++;
                }
                int ch = tx ? last : 11 + (walk++ % 16);
                bool under = (ch >= 16 && ch <= 19) || (aps == 3 && (ch <= 14 || (ch >= 21 && ch <= 24)));
                double seen = tx ? 1 - (1 - d) * (1 - d) : d;   // a 2 ms window catches two packets' worth
                jam_ed_sample_t e = esamp((uint8_t)ch, under && chance(seen) ? -55 : -100, 1,
                                          (uint16_t)busy, (uint16_t)done);
                jam_feed_wifi(&m.s, &w, m.t);
                jam_feed_ed(&m.s, &e, m.t);
                if (m.t >= m.sweep_at) {
                    jam_sdr_sample_t r = { .center_mhz = 2440, .peak_dbm = chance(d) ? -40 : -90,
                                           .floor_dbm = -95, .valid = true };
                    jam_feed_sdr(&m.s, &r, m.t);
                    m.sweep_at += 3200;
                }
                jam_tick(&m.s, m.t);
                m.alarms += jam_active(&m.s);
            }
            runs += m.alarms > 0;
        }
        if (runs > 1) printf("healthy air aps=%d duty=%.2f home=%d skips=%d: %d runs alarm\n",
                             aps, duty[k], home, skips, runs);
        CHECK(runs <= 1);
    }
}

// Few frames left to decode, loud sweeps from ordinary traffic, quiet 802.15.4 channels.
static void test_few_frames_left_never_alarms(void) {
    static const struct {
        double learned, away;           // frames/s while learning, then on the way
        int away_s;
        double now, loud, hot;          // then: frames/s, share of loud sweeps and of hot ED samples
        bool web_page;                  // served through all of the learning window
    } c[] = {
        { 40,  0,    0,  3, .97, .35, false },   // dense office, straight to a small home: download
        { 40,  0,    0,  3, .50, .15, false },   // ... video call
        { 40,  5,  600,  3, .97, .35, false },   // ... with a walk between
        { 12,  5,  300,  0, .88, .03, false },   // car or field, Bluetooth headphones
        { 12,  5,  300,  0, .41, .03, false },
        { 12,  5,  300, .2, .88, .03, false },
        { 12,  5, 3600,  0, .88, .03, false },
        { .2,  0,    0,  6, .97, .35, false },   // quiet home, then a cafe
        { .2,  0,    0, 12, .97, .35, false },
        {  0,  0,    0,  3, .97, .35, true },
        {  0,  0,    0, 12, .97, .35, true },
    };
    for (unsigned k = 0; k < sizeof(c) / sizeof(c[0]); k++) {
        int runs = 0;
        for (uint32_t run = 1; run <= 100; run++) {
            sim_t m;
            sim_start(&m, run * 101u + k);
            for (int i = 0; i < 180; i++) {
                if (!c[k].web_page) {
                    sim_sec(&m, (sec_t){ .frames = poisson(c[k].learned), .sweep = -90, .ed = -100 });
                    continue;
                }
                jam_wifi_sample_t w = wsamp(0, 0);
                w.sniffing = false;
                jam_feed_wifi(&m.s, &w, m.t);
                jam_sdr_sample_t r = { .center_mhz = 2440, .peak_dbm = -90, .floor_dbm = -95, .valid = true };
                if (i % 3 == 0) jam_feed_sdr(&m.s, &r, m.t);
                jam_tick(&m.s, m.t);
                m.t += 1000;
                m.sweep_at = m.ed_at = m.t;
            }
            for (int i = 0; i < c[k].away_s; i++)
                sim_sec(&m, (sec_t){ .frames = poisson(c[k].away), .sweep = -90, .ed = -100 });
            for (int i = 0; i < 3600; i++)
                sim_sec(&m, (sec_t){ .frames = poisson(c[k].now), .sweep = chance(c[k].loud) ? -40 : -90,
                                     .ed = chance(c[k].hot) ? -55 : -100 });
            runs += m.alarms > 0;
        }
        if (runs > 1) printf("few frames row %u: %d runs alarm\n", k, runs);
        CHECK(runs <= 1);
    }
}

// Silent, Cloak (the alarm pauses transmissions) and Full (they go on) under a full-band jammer.
static void test_one_steady_jammer_is_one_alarm(void) {
    for (int mode = 0; mode < 3; mode++) {
        int slow = 0, not_one = 0, stuck = 0;
        for (uint32_t run = 1; run <= 100; run++) {
            sim_t m;
            sim_start(&m, run * 61u + (uint32_t)mode);
            int at = 0;
            for (int i = 0; i < 180 + 3600; i++) {
                bool jam = i >= 180, tx = mode == 2 || (mode == 1 && !jam_active(&m.s));
                sim_sec(&m, (sec_t){ .frames = jam ? 0 : hop_frames(6, 1), .sent = tx, .txing = jam && tx,
                                     .sweep = jam ? -25 : -90, .wide = jam,
                                     .ed = jam ? -30 : -100 });
                if (!at && jam_active(&m.s)) at = i - 179;
            }
            slow += !at || at > 40;
            not_one += m.alarms != 1 || !jam_active(&m.s);
            int left = 0;
            while (left < 60 && jam_active(&m.s)) {
                sim_sec(&m, (sec_t){ .frames = hop_frames(6, 1), .sweep = -90, .ed = -100 });
                left++;
            }
            stuck += left > 15;
        }
        if (slow || not_one || stuck) printf("mode %d: slow %d, not one alarm %d, stuck %d\n", mode, slow, not_one, stuck);
        CHECK(!slow && !not_one && !stuck);
    }
}

static void test_jammer_leaving_two_percent_is_found(void) {
    int found = 0;
    for (uint32_t run = 1; run <= 50; run++) {
        sim_t m;
        sim_start(&m, run * 109u);
        for (int i = 0; i < 180 + 300; i++)
            sim_sec(&m, (sec_t){ .frames = hop_frames(6, 1), .sweep = -90, .ed = -100 });
        for (int i = 0; i < 40 && !m.alarms; i++)
            sim_sec(&m, (sec_t){ .frames = hop_frames(6, .02), .sweep = -30, .wide = true, .ed = -40 });
        found += m.alarms > 0;
    }
    CHECK(found >= 48);
}

// A jammer is not flat: each 802.15.4 channel gets it up to 10 dB weaker. The place learned
// -100 dBm, so -65 at the strongest puts the weakest exactly on the 25 dB margin.
static void test_uneven_jammer_is_found(void) {
    for (uint32_t run = 1; run <= 100; run++) {
        sim_t m;
        sim_start(&m, run * 127u);
        for (int i = 0; i < 180; i++) sim_sec(&m, (sec_t){ .frames = hop_frames(6, 1), .ed = -100 });
        int down[16];
        for (int c = 0; c < 16; c++) down[c] = (int)(r32() % 11);
        int at = 0;
        for (int i = 1; i <= 60 && !at; i++) {
            sim_sec(&m, (sec_t){ .ed = -65 - down[m.ch % 16] });
            if (jam_active(&m.s)) at = i;
        }
        CHECK(at > 0 && at <= 40);
    }
}

// A capture the S3 lost reads -98: it must not become the quietest floor learned.
static void test_a_lost_capture_is_not_the_quietest_floor(void) {
    jam_state_t s;
    jam_init(&s);
    jam_begin_safe(&s, 0, 5000);
    jam_sdr_sample_t r = { .center_mhz = 2440, .peak_dbm = -30, .floor_dbm = -98, .valid = true };
    jam_feed_sdr(&s, &r, 1000);
    CHECK(!s.sdr_floor_set);
    r.floor_dbm = -80;
    jam_feed_sdr(&s, &r, 2000);
    CHECK(s.sdr_floor_set && s.sdr_floor == -80);
}

static void test_full_band_jammer_is_found_with_and_without_802154(void) {
    for (int ed_on = 0; ed_on < 2; ed_on++) {
        int found = 0;
        for (uint32_t run = 1; run <= 100; run++) {
            sim_t m;
            sim_start(&m, run * 3u);
            for (int k = 0; k < 180; k++)
                sim_sec(&m, (sec_t){ .frames = hop_frames(6, 1), .sweep = -90, .ed = ed_on ? -100 : 0 });
            for (int k = 0; k < 40 && !jam_active(&m.s); k++)
                sim_sec(&m, (sec_t){ .sweep = -40, .wide = true, .ed = ed_on ? -40 : 0 });
            found += jam_active(&m.s);
        }
        CHECK(found >= 99);
    }
}

// A 40 MHz router close by lifts the floor with its skirts. The 802.15.4 channels stay quiet.
static void test_a_wide_router_never_alarms(void) {
    int runs = 0;
    for (uint32_t run = 1; run <= 100; run++) {
        sim_t m;
        sim_start(&m, run * 149u);
        for (int i = 0; i < 180 + 3600; i++) {
            bool office = i < 180, loud = !office && chance(.85);
            sim_sec(&m, (sec_t){ .frames = poisson(office ? 40 : 3), .sweep = loud ? -40 : -90,
                                 .wide = loud, .ed = -100 });
        }
        runs += m.alarms > 0;
    }
    CHECK(runs <= 1);
}

// Nothing to decode, then the web page: Aether's own AP is all the S3 and the C6 have.
static void test_web_page_with_a_loud_floor_never_alarms(void) {
    for (int learned = 0; learned <= 12; learned += 12) {
        int runs = 0;
        for (uint32_t run = 1; run <= 100; run++) {
            sim_t m;
            sim_start(&m, run * 151u + (uint32_t)learned);
            for (int i = 0; i < 180 + 600; i++)
                sim_sec(&m, (sec_t){ .frames = i < 180 ? poisson(learned) : 0, .sweep = -90, .ed = -100 });
            for (int i = 0; i < 3600; i++, m.t += 1000) {
                jam_wifi_sample_t w = wsamp(0, 0);
                w.sniffing = false;
                jam_feed_wifi(&m.s, &w, m.t);
                if (m.t >= m.sweep_at) {
                    bool loud = chance(.95);
                    jam_sdr_sample_t r = { .center_mhz = 2440, .peak_dbm = loud ? -25 : -90,
                                           .floor_dbm = loud ? -30 : -95, .valid = true };
                    jam_feed_sdr(&m.s, &r, m.t);
                    m.sweep_at += 3200;
                }
                jam_tick(&m.s, m.t);
                m.alarms += jam_active(&m.s);
            }
            runs += m.alarms > 0;
        }
        CHECK(runs <= 1);
    }
}

// An alarm that outlasts the minute is logged late rather than never.
static void test_a_long_alarm_is_always_logged(void) {
    jam_log_t l = {0};
    int starts = 0, ends = 0;
    uint32_t start_at = 0;
    for (uint32_t t = 100; t <= 7400; t++) {
        bool up = t < 105 || (t >= 130 && t < 7330);
        jam_log_act_t a = jam_log_step(&l, up, JAM_BAND_154, t * 1000);
        if (t < 130) continue;                          // the first alarm
        if (a == JAM_LOG_START) { starts++; start_at = t; }
        if (a == JAM_LOG_END) { ends++; CHECK(t == 7330); }
    }
    CHECK(starts == 1 && start_at == 160 && ends == 1);
}

static void test_log_takes_one_start_a_minute(void) {
    jam_log_t l = {0};
    CHECK(jam_log_step(&l, false, 0, 500) == JAM_LOG_NONE);
    CHECK(jam_log_step(&l, true, JAM_BAND_154, 1000) == JAM_LOG_START);
    CHECK(jam_log_step(&l, true, JAM_BAND_154, 2000) == JAM_LOG_NONE);
    CHECK(jam_log_step(&l, false, 0, 30000) == JAM_LOG_END);          // however soon
    CHECK(jam_log_step(&l, true, JAM_BAND_154, 60999) == JAM_LOG_NONE);
    CHECK(jam_log_step(&l, false, 0, 200000) == JAM_LOG_NONE);        // no start, no end
    CHECK(jam_log_step(&l, true, JAM_BAND_154, 210000) == JAM_LOG_START);
    jam_log_step(&l, false, 0, 215000);
    CHECK(jam_log_step(&l, true, JAM_BAND_SDR, 216000) == JAM_LOG_START);     // another kind
    jam_log_step(&l, false, 0, 217000);
    CHECK(jam_log_step(&l, true, JAM_BAND_154 | JAM_BAND_SDR, 218000) == JAM_LOG_NONE);  // the same jam
    jam_log_step(&l, false, 0, 219000);
    CHECK(jam_log_step(&l, true, JAM_BAND_WIFI, 0xFFFFFFF0u) == JAM_LOG_START);
    jam_log_step(&l, false, 0, 0xFFFFFFF8u);
    CHECK(jam_log_step(&l, true, JAM_BAND_WIFI, 10u) == JAM_LOG_NONE);        // across the clock's wrap
}

static void test_log_entries_come_in_pairs(void) {
    jam_log_t l = {0};
    uint32_t t = 0;
    int starts = 0, ends = 0;
    rx = 77;
    for (int i = 0; i < 1000; i++) {
        t += 1000 * (10 + r32() % 81);
        uint8_t band = (uint8_t)(1 + r32() % 7);
        jam_log_act_t a = jam_log_step(&l, true, band, t);
        t += 1000 * (10 + r32() % 81);
        jam_log_act_t b = jam_log_step(&l, false, 0, t);      // cleared, or detection switched off
        CHECK((a == JAM_LOG_START) == (b == JAM_LOG_END));
        starts += a == JAM_LOG_START;
        ends += b == JAM_LOG_END;
    }
    CHECK(starts == ends && starts > 500);
}

// No energy sample to contradict the sweep: it has to be loud across the band by itself.
static void test_without_energy_samples_one_source_never_alarms(void) {
    static const double lost[] = { 0, .3, .5, .7, 1 };
    for (int office = 0; office < 2; office++)
    for (int k = 0; k < 5; k++) {
        int runs = 0;
        for (uint32_t run = 1; run <= 100; run++) {
            sim_t m;
            sim_start(&m, run * 131u + (uint32_t)(k * 2 + office));
            for (int i = 0; i < 180 + 3600; i++) {
                bool learning = i < 180;
                bool gone = chance(lost[k]);                 // refused, or 802.15.4 off
                if (gone && m.t >= m.ed_at) m.ed_at += 1040;
                double loud = office ? .97 : .88, hot = office ? .35 : .03;
                sim_sec(&m, (sec_t){
                    .frames = learning ? poisson(office ? 40 : 12) : office ? poisson(3) : 0,
                    .sweep = !learning && chance(loud) ? -40 : -90,
                    .ed = gone ? 0 : !learning && chance(hot) ? -55 : -100 });
            }
            runs += m.alarms > 0;
        }
        if (runs > 1) printf("%s, %.0f %% of energy samples lost: %d runs alarm\n",
                             office ? "office to home" : "headphones", 100 * lost[k], runs);
        CHECK(runs <= 1);
    }
}

// Three access points can lift the floor between them: every centre of the sweep hears one.
static void test_three_busy_access_points_never_alarm(void) {
    static const double duty[] = { .3, .6 };
    for (int k = 0; k < 2; k++)
    for (int same = 0; same < 2; same++) {
        int runs = 0;
        for (uint32_t run = 1; run <= 100; run++) {
            sim_t m;
            sim_start(&m, run * 137u + (uint32_t)(k * 2 + same));
            for (int i = 0; i < 180 + 3600; i++) {
                double d = i < 180 ? .02 : duty[k];
                bool all = true, any = false;
                for (int c = 0; c < 3; c++) {
                    bool heard = sweep_peak(d, 1, -40, same) > -90;
                    all = all && heard;
                    any = any || heard;
                }
                sim_sec(&m, (sec_t){ .frames = hop_frames(3, 1), .sweep = all ? -40 : any ? -41 : -90,
                                     .wide = all });
            }
            runs += m.alarms > 0;
        }
        if (runs > 1) printf("three APs duty=%.1f same=%d: %d runs alarm\n", duty[k], same, runs);
        CHECK(runs <= 1);
    }
}

// Nothing to decode, then the web page: no sniffing, no energy samples, Aether's own AP beside the S3.
static void test_web_page_where_nothing_is_decodable_never_alarms(void) {
    static const double loud[] = { .1, .3, .5, .8, 1 };
    for (int learned = 0; learned <= 12; learned += 12)
    for (int k = 0; k < 5; k++) {
        int runs = 0;
        for (uint32_t run = 1; run <= 100; run++) {
            sim_t m;
            sim_start(&m, run * 139u + (uint32_t)(learned + k));
            for (int i = 0; i < 180 + 600; i++)
                sim_sec(&m, (sec_t){ .frames = i < 180 ? poisson(learned) : 0, .sweep = -90, .ed = -100 });
            for (int i = 0; i < 3600; i++, m.t += 1000) {
                jam_wifi_sample_t w = wsamp(0, 0);
                w.sniffing = false;
                jam_feed_wifi(&m.s, &w, m.t);
                if (m.t >= m.sweep_at) {
                    jam_sdr_sample_t r = { .center_mhz = 2440, .peak_dbm = chance(loud[k]) ? -25 : -90,
                                           .floor_dbm = -95, .valid = true };
                    jam_feed_sdr(&m.s, &r, m.t);
                    m.sweep_at += 3200;
                }
                jam_tick(&m.s, m.t);
                m.alarms += jam_active(&m.s);
            }
            runs += m.alarms > 0;
        }
        if (runs > 1) printf("web page, learned %d, loud %.1f: %d runs alarm\n", learned, loud[k], runs);
        CHECK(runs <= 1);
    }
}

// Floor and peak of the S3's sweeps in a simulated band: assumed levels and traffic, nothing measured.
// 'A': learned in an office, then a home with little traffic. 'B': nothing decodable. 'J': a jammer
// starts where 12 frames a second were decoded. 'K': as 'J', but one sweep in eight catches the carrier
// lopsided, so 3 runs in 10 take longer than 40 s; on average it takes 36.
// Peaks of -20 were cut there by an older sweep; the true ones are higher, so those sweeps are less flat still.
// The noisy converter row has true peaks: cut at -20 they were flat enough to alarm in every run.
static const struct { char kind; const char *name; int8_t sweep[32][2]; } s_bands[] = {
    { 'A', "router 20 MHz at 1 m", {
     {-54,-20}, {-51,-20}, {-47,-20}, {-49,-20}, {-48,-20}, {-47,-20}, {-47,-20}, {-48,-20}, {-47,-20},
     {-47,-20}, {-48,-20}, {-48,-20}, {-97,-20}, {-51,-21}, {-49,-20}, {-48,-20}, {-47,-20}, {-51,-20},
     {-47,-20}, {-48,-20}, {-51,-20}, {-47,-20}, {-48,-20}, {-51,-20}, {-48,-20}, {-48,-20}, {-52,-23},
     {-48,-20}, {-50,-20}, {-50,-20}, {-53,-20}, {-51,-20} } },
    { 'A', "router 20 MHz at 1 m, noisy converter", {
     {-32,-15}, {-32,-18}, {-32,-15}, {-32,-18}, {-32,-15}, {-32,-18}, {-32,-14}, {-32,-18}, {-32,-18},
     {-32,-18}, {-32,-15}, {-32,-15}, {-32,-15}, {-32,-15}, {-32,-15}, {-32,-15}, {-32,-15}, {-32,-15},
     {-32,-15}, {-32,-17}, {-32,-14}, {-32,-14}, {-32,-15}, {-32,-15}, {-32,-18}, {-32,-15}, {-32,-16},
     {-32,-15}, {-32,-18}, {-32,-16}, {-32,-16}, {-32,-13} } },
    { 'A', "router 20 MHz at 3 m", {
     {-65,-36}, {-65,-30}, {-70,-28}, {-65,-28}, {-65,-30}, {-97,-31}, {-64,-32}, {-66,-28}, {-63,-27},
     {-97,-29}, {-63,-28}, {-64,-29}, {-67,-29}, {-63,-28}, {-63,-29}, {-67,-32}, {-67,-27}, {-65,-29},
     {-65,-29}, {-71,-29}, {-64,-28}, {-62,-28}, {-66,-29}, {-65,-31}, {-64,-29}, {-67,-30}, {-65,-30},
     {-65,-31}, {-68,-30}, {-64,-27}, {-72,-37}, {-72,-40} } },
    { 'A', "router 40 MHz at 3 m, 60 %", {
     {-55,-30}, {-56,-31}, {-55,-30}, {-86,-35}, {-57,-30}, {-60,-32}, {-56,-32}, {-55,-30}, {-56,-31},
     {-59,-33}, {-56,-31}, {-57,-32}, {-58,-33}, {-57,-32}, {-56,-31}, {-57,-32}, {-57,-31}, {-59,-35},
     {-58,-34}, {-58,-32}, {-62,-33}, {-57,-30}, {-56,-30}, {-57,-32}, {-57,-32}, {-55,-30}, {-57,-30},
     {-63,-32}, {-55,-31}, {-97,-31}, {-57,-30}, {-56,-31} } },
    { 'A', "router 40 MHz at 3 m, 30 %", {
     {-63,-31}, {-97,-35}, {-58,-34}, {-64,-35}, {-97,-58}, {-88,-36}, {-86,-35}, {-58,-33}, {-68,-46},
     {-60,-32}, {-97,-86}, {-60,-33}, {-91,-32}, {-86,-35}, {-57,-32}, {-86,-35}, {-86,-35}, {-86,-35},
     {-58,-32}, {-88,-35}, {-86,-35}, {-91,-86}, {-59,-33}, {-67,-39}, {-89,-59}, {-91,-86}, {-97,-42},
     {-97,-86}, {-60,-33}, {-86,-40}, {-97,-61}, {-60,-35} } },
    { 'A', "Bluetooth headphones", {
     {-48,-20}, {-97,-20}, {-49,-20}, {-52,-20}, {-46,-20}, {-52,-20}, {-49,-20}, {-52,-20}, {-36,-20},
     {-50,-20}, {-50,-20}, {-48,-20}, {-97,-20}, {-60,-20}, {-51,-33}, {-72,-20}, {-44,-20}, {-50,-20},
     {-55,-20}, {-46,-20}, {-97,-33}, {-42,-20}, {-50,-20}, {-43,-20}, {-86,-20}, {-55,-22}, {-44,-20},
     {-54,-30}, {-46,-20}, {-47,-20}, {-44,-20}, {-51,-20} } },
    { 'B', "Bluetooth headphones", {
     {-97,-20}, {-44,-20}, {-97,-20}, {-47,-20}, {-47,-20}, {-47,-20}, {-50,-20}, {-46,-20}, {-45,-20},
     {-43,-20}, {-44,-20}, {-86,-20}, {-49,-20}, {-42,-20}, {-86,-20}, {-53,-39}, {-49,-20}, {-45,-20},
     {-91,-20}, {-86,-20}, {-37,-20}, {-54,-30}, {-49,-20}, {-49,-20}, {-49,-20}, {-46,-20}, {-47,-20},
     {-54,-28}, {-45,-20}, {-50,-20}, {-45,-20}, {-47,-20} } },
    { 'B', "microwave oven", {
     {-86,-23}, {-49,-22}, {-54,-22}, {-49,-25}, {-47,-22}, {-53,-21}, {-54,-25}, {-47,-22}, {-86,-25},
     {-54,-25}, {-57,-21}, {-54,-22}, {-97,-21}, {-47,-20}, {-54,-22}, {-44,-20}, {-46,-22}, {-49,-22},
     {-52,-25}, {-57,-22}, {-97,-45}, {-46,-21}, {-49,-25}, {-49,-23}, {-53,-25}, {-56,-25}, {-46,-22},
     {-86,-22}, {-86,-47}, {-52,-22}, {-47,-22}, {-49,-22} } },
    { 'J', "full-band jammer", {
     {-49,-49}, {-49,-49}, {-49,-49}, {-49,-49}, {-49,-49}, {-49,-49}, {-49,-49}, {-49,-49}, {-49,-49},
     {-49,-49}, {-49,-49}, {-49,-49}, {-49,-49}, {-49,-49}, {-49,-49}, {-49,-49}, {-49,-49}, {-49,-49},
     {-49,-49}, {-49,-49}, {-49,-49}, {-49,-49}, {-49,-49}, {-49,-49}, {-49,-49}, {-49,-49}, {-49,-49},
     {-49,-49}, {-49,-49}, {-49,-49}, {-49,-49}, {-49,-49} } },
    { 'J', "carrier swept in 200 us", {
     {-34,-33}, {-34,-34}, {-34,-33}, {-34,-33}, {-34,-34}, {-34,-34}, {-34,-34}, {-34,-34}, {-34,-33},
     {-34,-33}, {-34,-34}, {-34,-34}, {-34,-34}, {-34,-33}, {-34,-34}, {-34,-33}, {-34,-34}, {-34,-34},
     {-34,-34}, {-34,-33}, {-34,-34}, {-34,-34}, {-34,-34}, {-34,-34}, {-34,-34}, {-34,-33}, {-34,-34},
     {-34,-34}, {-34,-34}, {-34,-33}, {-34,-34}, {-34,-34} } },
    { 'K', "carrier swept in 1 ms", {
     {-37,-32}, {-34,-30}, {-35,-31}, {-51,-32}, {-35,-30}, {-35,-30}, {-35,-30}, {-36,-32}, {-36,-33},
     {-35,-30}, {-35,-30}, {-42,-32}, {-53,-32}, {-36,-32}, {-35,-32}, {-40,-32}, {-51,-30}, {-36,-32},
     {-35,-30}, {-35,-30}, {-35,-32}, {-37,-34}, {-35,-30}, {-35,-32}, {-35,-32}, {-35,-32}, {-37,-32},
     {-35,-30}, {-53,-32}, {-39,-32}, {-35,-30}, {-35,-32} } },
};

// Without 802.15.4 the sweep stands alone against the neighbours: it must hear them out and find a jammer.
static void test_only_a_flat_band_is_loud(void) {
    for (size_t c = 0; c < sizeof(s_bands) / sizeof(s_bands[0]); c++) {
        char kind = s_bands[c].kind;
        bool jammer = kind == 'J' || kind == 'K';
        int runs = 0, slowest = 0, sum = 0;
        for (uint32_t run = 1; run <= 100; run++) {
            sim_t m;
            sim_start(&m, run * 77u);
            int first = 0, k = 0;
            for (int i = 0; i < 180 + 3600 && !first; i++) {
                bool learning = i < 180;
                if (i == 180) { m.sweep_at = m.t; k = (int)(r32() % 32); }
                if (m.t >= m.sweep_at) {
                    const int8_t *p = s_bands[c].sweep[k++ % 32];
                    jam_sdr_sample_t r = { .center_mhz = 2440, .floor_dbm = learning ? -86 : p[0],
                                           .peak_dbm = learning ? -86 : p[1], .valid = true };
                    jam_feed_sdr(&m.s, &r, m.t);
                    m.sweep_at += 3200;
                }
                int frames = learning ? (kind == 'B' ? 0 : poisson(jammer ? 12 : 40))
                                      : (kind == 'A' ? poisson(3) : 0);
                sim_sec(&m, (sec_t){ .frames = frames });
                if (jam_active(&m.s)) first = i - 179;
            }
            runs += first > 0;
            sum += first;
            if (first > slowest) slowest = first;
        }
        bool ok = !jammer ? runs <= 1
                  : runs == 100 && (kind == 'J' ? slowest <= 40 : sum <= 40 * 100 && slowest <= 60);
        if (!ok) printf("%c %s: %d runs alarm, slowest after %d s\n", kind, s_bands[c].name, runs, slowest);
        CHECK(ok);
    }
}

// The web page pauses sensing (jam_detect.c): the C6 measures nothing and no tick runs (samples from the S3
// still arrive, and are left out here), and after it a standing alarm is fed for 60 s before it is judged again. A jam that goes on must not read as ended, also where
// decoding says nothing and only 60 hot seconds in a row show it.
static void test_alarm_outlasts_the_web_page(void) {
    jam_state_t s; jam_init(&s);
    jam_begin_safe(&s, 0, 5000);
    uint32_t t = 0;
    for (; t < 5000; t += 1000) {
        jam_ed_sample_t e = esamp(15, -90, 1, 0, 5);
        jam_feed_ed(&s, &e, t); jam_tick(&s, t);
    }
    t = feed_154_jam(&s, t, 90);
    CHECK(jam_active(&s));
    t += 600000;
    for (int i = 0; i < 60; i++, t += 1000) {
        jam_wifi_sample_t w = wsamp(0, 0);
        jam_ed_sample_t   e = esamp(15, -60, 1, 30, 0);
        jam_feed_wifi(&s, &w, t); jam_feed_ed(&s, &e, t);
    }
    t = feed_154_jam(&s, t, 30);
    CHECK(jam_active(&s));
    feed_healthy(&s, t, 10);
    CHECK(!jam_active(&s));
}

int main(void) {
    test_healthy_wifi_never_alarms();
    test_microwave_never_alarms();
    test_train_after_the_office_never_alarms();
    test_hopping_sniffer_with_one_ap_never_alarms();
    test_busier_place_then_a_jammer();
    test_silent_jammer_is_found();
    test_sdr_only_jammer_is_found();
    test_one_steady_jammer_is_one_alarm();
    test_healthy_air_with_own_tx_never_alarms();
    test_few_frames_left_never_alarms();
    test_jammer_leaving_two_percent_is_found();
    test_uneven_jammer_is_found();
    test_a_lost_capture_is_not_the_quietest_floor();
    test_full_band_jammer_is_found_with_and_without_802154();
    test_a_wide_router_never_alarms();
    test_web_page_with_a_loud_floor_never_alarms();
    test_a_long_alarm_is_always_logged();
    test_log_takes_one_start_a_minute();
    test_log_entries_come_in_pairs();
    test_without_energy_samples_one_source_never_alarms();
    test_three_busy_access_points_never_alarm();
    test_web_page_where_nothing_is_decodable_never_alarms();
    test_only_a_flat_band_is_loud();
    test_held_samples_expire();
    test_sdr_every_third_tick_jams();
    test_one_loud_sdr_sample_never_jams();
    test_silent_jam_with_decoding_collapsed();
    test_silent_hot_but_decoding_never_jams();
    test_silent_quiet_place_needs_a_minute();
    test_busy_place_going_quiet_at_night_never_jams();
    test_not_sniffing_is_not_silence();
    test_alarm_holds_when_transmissions_stop();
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
    test_only_2g4_sweeps_count();
    test_alarm_outlasts_the_web_page();
    if (g_fail) { printf("%d FAILED\n", g_fail); return 1; }
    printf("OK\n");
    return 0;
}
