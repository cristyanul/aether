// Pure-logic jam / RF-barrage analyzer. No FreeRTOS, no esp_* — compiles host-side
// for unit tests (see test/jam_core_test.c). Driven at 1 Hz by jam_detect, which
// pulls aggregate health samples from the Wi-Fi sniffer and the 802.15.4 task.
//
// Core signature, per band: ENERGY UP *AND* DECODE DOWN. That separates a jammer
// (lots of RF energy, nothing decodes / TX never completes) from a quiet channel
// (no energy) and a busy-but-healthy channel (energy + decodes fine). A hysteresis
// state machine rides out brief blips and avoids flapping: it asserts on new tripping
// samples, and a sample merely still held neither adds to that nor counts as quiet.

#include "jam_core.h"
#include <string.h>

// ---- tunables (single tuning surface) ----
// HIL data (ESP32-C6, on-air): a quiet 802.15.4 channel reads ~-100..-108 dBm but normal
// readings swing up to ~-89 dBm (≈20 dB span) from ambient 2.4 GHz traffic. A 12 dB margin
// trips inside that normal swing, so the ED margin is 25 dB — only clearly-anomalous energy
// (a real barrage pushes ED to ~-60 dBm) counts as "energy up".
#define JAM_ED_MARGIN_DB   25     // 802.15.4 ED rise over per-channel baseline
// Sane floor must sit >= JAM_ED_MARGIN_DB below a detectable jam (~-60 dBm), so a baseline
// learned under a jam-at-boot (clamped to this floor) still clears the margin.
#define JAM_ED_SANE_DBM   (-90)   // a learned-quiet 15.4 channel louder than this == abnormal at boot
#define JAM_ASSERT_SECS     3     // consecutive trip-seconds to assert jammed
#define JAM_CLEAR_SECS     10     // consecutive quiet-seconds to clear
// HIL data: the 15.4 decoy transmits only ~5-7 frames/s and CCA legitimately reports the
// channel busy often (skipped frequently >= confirmed even when healthy), so the old
// "cca_busy>=5 AND tx_done==0" almost never held. TX-impaired now means "skips dominate
// confirms" — cheap to satisfy under a real jam, while the strong ED margin above is the
// specific gate that keeps normal contention from tripping.
#define JAM_CCA_BUSY_MIN    2     // min CCA-busy events in an interval to consider TX contended
// With nothing transmitted (Silent posture, or the pause a jam alarm causes) there is no TX to
// block: lasting energy while Wi-Fi decoding collapses takes its place. Where too little is
// decoded to collapse, only far longer energy counts.
#define JAM_ED_HOT_MIN      8     // consecutive hot ED samples, with decoding collapsed
#define JAM_ED_HOT_ALONE   60     // ... and where decoding says nothing
// Decoding has collapsed when the recent sniffing seconds hold a tenth of what is usual here.
#define JAM_DECODE_MEAN_MIN 2     // usual frames/s below which decoding says nothing
#define JAM_DECODE_AGE_MS 60000u  // older seconds do not count
#define JAM_DECODE_VALID   12     // fewer seconds than this say nothing
#define JAM_DECODE_PART    10     // collapsed: at most 1/10 of usual
#define JAM_DECODE_TAU    300     // seconds: how fast "usual" follows the place
// Wi-Fi attack detection (ESP32-C6 noise_floor is a constant, HIL-confirmed; see jam_core.h).
// HIL: normal received MGMT is ~6-20 frames/s; a flood reads 60-518/s. A deauth/disassoc
// storm is unambiguous (normal networks emit ~0/s).
#define JAM_WIFI_DEAUTH_MIN  8    // deauth+disassoc/s above this = attack
#define JAM_WIFI_FLOOD_MIN  80    // MGMT good-frames/s floor for a flood (absolute guard)
#define JAM_WIFI_FLOOD_MULT  4    // ...and must exceed the learned normal ceiling by this factor
#define JAM_SDR_MARGIN_DB   20    // SDR peak rise over learned band baseline
#define JAM_SDR_MIN_DBM    (-65)  // absolute SDR peak floor for jamming
#define JAM_SDR_SPAN_DB     25    // peak-over-floor trip when baseline not yet learned
// One loud sweep is ordinary Wi-Fi, so only a run of them counts.
#define JAM_SDR_ISM         2     // the 2.4 GHz band index, where decoding can confirm
#define JAM_SDR_RUN_ISM     3     // loud sweeps in a row, with decoding collapsed
#define JAM_SDR_RUN_ALONE  20     // ... where decoding says nothing, and Aether sent nothing
#define JAM_SDR_RUN_LTE    10     // LTE bands: nothing can confirm
// How long a sample stands for its source: two SDR report periods and a margin, etc.
#define JAM_SDR_HOLD_MS   7000u
#define JAM_ED_HOLD_MS    3500u
#define JAM_WIFI_HOLD_MS  1500u

static int8_t ed_idx(uint8_t ch) { return (ch >= 11 && ch <= 26) ? (int8_t)(ch - 11) : -1; }
static int8_t wifi_idx(uint8_t ch) { return (ch >= 1 && ch <= JAM_WIFI_CHANS) ? (int8_t)(ch - 1) : -1; }
static int8_t sdr_idx(uint16_t mhz) {
    if (mhz >= 1700 && mhz < 2000) return 0; // Band 3 (1800 MHz)
    if (mhz >= 2000 && mhz < 2250) return 1; // Band 1 (2100 MHz)
    if (mhz >= 2250 && mhz < 2520) return 2; // 2.4 GHz ISM
    if (mhz >= 2520 && mhz < 2800) return 3; // Band 7 (2600 MHz)
    return -1;
}

// Effective Wi-Fi flood baseline for a channel: that channel's learned ceiling if
// we saw it during the safe window, else the max learned across all channels
// (today's global behavior) so a channel not sampled during learning is never
// MORE trip-happy than before. 0 only if nothing was ever learned.
static uint16_t wifi_base(const jam_state_t *s, uint8_t ch)
{
    int8_t i = wifi_idx(ch);
    if (i >= 0 && s->good_base_set[i]) return s->good_base[i];
    uint16_t mx = 0;
    for (int k = 0; k < JAM_WIFI_CHANS; k++)
        if (s->good_base_set[k] && s->good_base[k] > mx) mx = s->good_base[k];
    return mx;
}

void jam_init(jam_state_t *s)
{
    memset(s, 0, sizeof(*s));
}

void jam_begin_safe(jam_state_t *s, uint32_t now_ms, uint32_t dur_ms)
{
    s->learning       = true;
    s->learn_until_ms = now_ms + dur_ms;
}

// Close the learning window (once) and run the at-boot sanity check.
static void maybe_end_learning(jam_state_t *s, uint32_t now_ms)
{
    if (!s->learning) return;
    if ((int32_t)(now_ms - s->learn_until_ms) < 0) return;
    s->learning = false;
    s->usual = s->base_secs ? (float)s->base_frames / (float)s->base_secs : 0.0f;
    // If even the quietest 15.4 energy we ever saw on a channel is loud, the band was
    // abnormal the whole window. ed_trip clamps to the sane floor so the jam stays
    // detectable; this flag surfaces that the baseline is untrustworthy. (Wi-Fi has no
    // equivalent — its noise_floor is a constant, so there's no baseline to distrust.)
    for (int i = 0; i < JAM_ED_CHANS; i++)
        if (s->ed_base_set[i] && s->ed_base[i] > JAM_ED_SANE_DBM) s->abnormal_boot = true;
}

void jam_reset(jam_state_t *s)
{
    s->jammed = false;
    s->band = JAM_BAND_NONE;
    s->peak_energy = 0;
    s->peak_rate = 0;
    s->duration_s = 0;
    s->assert_secs = 0;
    s->clear_secs = 0;
    s->wifi_trip_now = false;
    s->wifi_held = s->ed_held = s->sdr_held = false;
    s->wifi_fresh = s->ed_fresh = s->sdr_fresh = false;
    s->recent_n = s->recent_i = 0;
    s->ed_hot = s->sdr_loud = s->sdr_loud_quiet = 0;
}

bool jam_log_due(jam_log_gate_t *g, uint8_t band, uint32_t now_ms)
{
    uint8_t k = band & 7u;
    if ((g->set & (1u << k)) && now_ms - g->at[k] < 60000u) return false;
    g->set |= (uint8_t)(1u << k);
    g->at[k] = now_ms;
    return true;
}

bool jam_active(const jam_state_t *s)    { return s->jammed; }
bool jam_wifi_trip(const jam_state_t *s) { return s->wifi_trip_now; }

void jam_get_status(const jam_state_t *s, jam_status_t *out)
{
    out->jammed      = s->jammed;
    out->band        = s->band;
    out->peak_energy = s->peak_energy;
    out->peak_rate   = s->peak_rate;
    out->duration_s  = s->duration_s;
    out->abnormal    = s->abnormal_boot;
}

void jam_feed_wifi(jam_state_t *s, const jam_wifi_sample_t *w, uint32_t now_ms)
{
    bool learning = s->learning && (int32_t)(now_ms - s->learn_until_ms) < 0;
    // A radio that was not sniffing decoded nothing, which says nothing about the air.
    if (w->sniffing) {
        s->recent[s->recent_i] = w->good_frames;
        s->recent_at[s->recent_i] = now_ms;
        s->recent_i = (uint8_t)((s->recent_i + 1) % JAM_DECODE_SECS);
        if (s->recent_n < JAM_DECODE_SECS) s->recent_n++;
    }
    if (learning) {
        if (!w->sniffing) return;
        s->base_frames += w->good_frames;
        s->base_secs++;
        // Learn the normal MGMT-frame ceiling PER CHANNEL so a flood can be measured
        // against that channel's own normal, not a global max inherited from the
        // busiest channel. A sample with an out-of-range channel is ignored (it can't
        // corrupt any channel's baseline).
        int8_t i = wifi_idx(w->channel);
        if (i >= 0 && (!s->good_base_set[i] || w->good_frames > s->good_base[i])) {
            s->good_base[i] = w->good_frames; s->good_base_set[i] = true;
        }
        return;
    }
    // Not sniffing means serving the web page or scanning, which transmits.
    if (w->sent || !w->sniffing) s->sdr_loud_quiet = 0;
    s->wifi = *w;
    s->wifi_at = now_ms;
    s->wifi_held = s->wifi_fresh = true;
}

// Energy far above what this 802.15.4 channel was learned at.
static bool ed_up(const jam_state_t *s, const jam_ed_sample_t *e)
{
    int8_t i = ed_idx(e->channel);
    if (i < 0) return false;
    // A channel the learning window never measured is taken to be quiet (the sane floor).
    // Same sane-floor clamp as wifi_trip so a jammer present during the learning
    // window can't teach a loud per-channel baseline that hides the ongoing jam.
    int8_t base = (!s->ed_base_set[i] || s->ed_base[i] > JAM_ED_SANE_DBM) ? JAM_ED_SANE_DBM : s->ed_base[i];
    return e->energy - base >= JAM_ED_MARGIN_DB;
}

void jam_feed_ed(jam_state_t *s, const jam_ed_sample_t *e, uint32_t now_ms)
{
    if (s->learning && (int32_t)(now_ms - s->learn_until_ms) < 0) {
        if (e->ed_valid) {
            int8_t i = ed_idx(e->channel);
            if (i >= 0 && (!s->ed_base_set[i] || e->energy < s->ed_base[i])) {
                s->ed_base[i] = e->energy; s->ed_base_set[i] = true;
            }
        }
        return;
    }
    if (!e->ed_valid) return;   // no result this second: the held one stands
    if (!s->ed_held || now_ms - s->ed_at > JAM_ED_HOLD_MS) s->ed_hot = 0;   // a gap ends the run
    // Blocked transmissions and none at all continue one run, so an alarm holds when TX pauses.
    if (ed_up(s, e) && e->cca_busy >= e->tx_done) {
        if (s->ed_hot < 255) s->ed_hot++;
    } else {
        s->ed_hot = 0;
    }
    s->ed = *e;
    s->ed_at = now_ms;
    s->ed_held = s->ed_fresh = true;
}

static bool wifi_trip(const jam_state_t *s)
{
    if (!s->wifi_held) return false;
    // A deauth/disassoc storm is an unambiguous Wi-Fi attack — normal networks emit
    // ~0/s, so any sustained rate is hostile.
    if (s->wifi.deauth_frames >= JAM_WIFI_DEAUTH_MIN) return true;
    // A MGMT-frame flood (beacon spam / mgmt storm) reads far above the learned normal
    // ceiling FOR THIS CHANNEL. The absolute floor guards a small baseline; the multiple
    // keeps a merely busy environment from tripping. (RF-energy jamming is handled by
    // the ED path.)
    uint16_t base = wifi_base(s, s->wifi.channel);
    if (s->wifi.good_frames >= JAM_WIFI_FLOOD_MIN &&
        (uint32_t)s->wifi.good_frames >= (uint32_t)base * JAM_WIFI_FLOOD_MULT)
        return true;
    return false;
}

// Is enough decoded here that its absence means something? Either mean will do: the rules that
// go without decoding alarm on energy alone, so they are only for a place quiet by both.
static bool decodes(const jam_state_t *s)
{
    bool learned = s->base_secs && s->base_frames >= JAM_DECODE_MEAN_MIN * s->base_secs;
    return learned || s->usual >= JAM_DECODE_MEAN_MIN;
}

static bool decode_collapsed(const jam_state_t *s, uint32_t now_ms)
{
    uint32_t sum = 0;
    int n = 0;
    for (int i = 0; i < s->recent_n; i++) {
        if (now_ms - s->recent_at[i] > JAM_DECODE_AGE_MS) continue;
        sum += s->recent[i];
        n++;
    }
    return n >= JAM_DECODE_VALID && (float)(sum * JAM_DECODE_PART) <= s->usual * (float)n;
}

static bool ed_trip(const jam_state_t *s, uint32_t now_ms)
{
    if (!s->ed_held) return false;
    if (!s->ed.cca_busy && !s->ed.tx_done) {
        // An alarm pauses transmissions, so what raised it cannot be tested again, and the decode
        // ring takes longer to empty than the alarm to clear: an unbroken hot run holds it.
        if (s->jammed && (s->band & JAM_BAND_154) && s->ed_hot >= JAM_ED_HOT_MIN) return true;
        return decodes(s) ? s->ed_hot >= JAM_ED_HOT_MIN && decode_collapsed(s, now_ms)
                          : s->ed_hot >= JAM_ED_HOT_ALONE;
    }
    // TX impaired = CCA-busy dominates confirmed TX (skips >= confirms), at the device's
    // low 15.4 TX rate. Paired with the specific energy gate.
    bool tx_down = (s->ed.cca_busy >= JAM_CCA_BUSY_MIN) && (s->ed.cca_busy >= s->ed.tx_done);
    return tx_down && ed_up(s, &s->ed);
}

// Far above what this band was learned at: the quietest peak on 2.4 GHz, where decoding
// confirms, and the loudest on the LTE bands, where towers come and go and nothing does.
static bool sdr_is_loud(const jam_state_t *s, const jam_sdr_sample_t *r)
{
    if (r->peak_dbm < JAM_SDR_MIN_DBM) return false;
    int8_t i = sdr_idx(r->center_mhz);
    if (i >= 0 && s->sdr_base_set[i]) return (int)r->peak_dbm - (int)s->sdr_base[i] >= JAM_SDR_MARGIN_DB;
    return (int)r->peak_dbm - (int)r->floor_dbm >= JAM_SDR_SPAN_DB;
}

void jam_feed_sdr(jam_state_t *s, const jam_sdr_sample_t *r, uint32_t now_ms)
{
    if (!r || !r->valid) return;
    int8_t i = sdr_idx(r->center_mhz);
    if (s->learning && (int32_t)(now_ms - s->learn_until_ms) < 0) {
        if (i >= 0 && (!s->sdr_base_set[i] ||
                       (i == JAM_SDR_ISM ? r->peak_dbm < s->sdr_base[i] : r->peak_dbm > s->sdr_base[i]))) {
            s->sdr_base[i] = r->peak_dbm;
            s->sdr_base_set[i] = true;
        }
        return;
    }
    // A gap or another band ends the run.
    if (!s->sdr_held || now_ms - s->sdr_at > JAM_SDR_HOLD_MS || sdr_idx(s->sdr.center_mhz) != i) {
        s->sdr_loud = s->sdr_loud_quiet = 0;
    }
    if (sdr_is_loud(s, r)) {
        if (s->sdr_loud < 255) s->sdr_loud++;
        if (s->sdr_loud_quiet < 255) s->sdr_loud_quiet++;
    } else {
        s->sdr_loud = s->sdr_loud_quiet = 0;
    }
    s->sdr = *r;
    s->sdr_at = now_ms;
    s->sdr_held = s->sdr_fresh = true;
}

static bool sdr_trip(const jam_state_t *s, uint32_t now_ms)
{
    if (!s->sdr_held) return false;
    if (sdr_idx(s->sdr.center_mhz) != JAM_SDR_ISM) return s->sdr_loud >= JAM_SDR_RUN_LTE;
    if (!decodes(s)) return s->sdr_loud_quiet >= JAM_SDR_RUN_ALONE;
    return s->sdr_loud >= JAM_SDR_RUN_ISM && decode_collapsed(s, now_ms);
}

void jam_tick(jam_state_t *s, uint32_t now_ms)
{
    maybe_end_learning(s, now_ms);
    if (s->learning) { s->wifi_fresh = s->ed_fresh = s->sdr_fresh = false; return; }
    if (now_ms - s->wifi_at > JAM_WIFI_HOLD_MS) s->wifi_held = false;
    if (now_ms - s->ed_at > JAM_ED_HOLD_MS) s->ed_held = false;
    if (now_ms - s->sdr_at > JAM_SDR_HOLD_MS) s->sdr_held = false;

    bool wt = wifi_trip(s);
    bool et = ed_trip(s, now_ms);
    bool st = sdr_trip(s, now_ms);
    s->wifi_trip_now = wt;
    bool trip = wt || et || st;
    bool new_trip = (wt && s->wifi_fresh) || (et && s->ed_fresh) || (st && s->sdr_fresh);

    if (trip) {
        // Start of a fresh trip ramp (not already mid-episode): reset the per-episode
        // accumulators so band/peak reflect THIS episode from its first tripping second.
        if (s->assert_secs == 0 && !s->jammed) {
            s->band = JAM_BAND_NONE; s->peak_energy = -128; s->peak_rate = 0; s->duration_s = 0;
        }
        s->clear_secs = 0;
        if (new_trip && s->assert_secs < 255) s->assert_secs++;
        // Accumulate band + peaks on EVERY tripping second, including the ramp-up
        // seconds before the assert threshold, so an episode that changes bands
        // mid-ramp (e.g. a 15.4 jam that gives way to a Wi-Fi flood) is still
        // labelled and peaked with every band it actually exhibited.
        // peak_energy is the 802.15.4 ED energy (dBm); peak_rate is the Wi-Fi flood
        // intensity (MGMT frames/s) — different units, so they're tracked separately.
        s->band |= (uint8_t)((wt ? JAM_BAND_WIFI : 0) |
                             (et ? JAM_BAND_154 : 0) |
                             (st ? JAM_BAND_SDR : 0));
        if (et && s->ed.energy > s->peak_energy) s->peak_energy = s->ed.energy;
        if (st && s->sdr.peak_dbm > s->peak_energy) s->peak_energy = s->sdr.peak_dbm;
        if (wt && s->wifi.good_frames > s->peak_rate) s->peak_rate = s->wifi.good_frames;
        if (s->assert_secs >= JAM_ASSERT_SECS) s->jammed = true;
    } else {
        s->assert_secs = 0;
        if (s->clear_secs < 255) s->clear_secs++;
        if (s->jammed && s->clear_secs >= JAM_CLEAR_SECS) {
            s->jammed = false; s->band = JAM_BAND_NONE; s->duration_s = 0;
        }
    }
    // Count every second of an active episode exactly once, regardless of which
    // branch ran (a transient quiet second mid-episode still counts toward duration).
    if (s->jammed && s->duration_s < 0xFFFF) s->duration_s++;
    // "Usual" follows the place, but never learns from what looks like an attack.
    if (s->wifi_fresh && s->wifi.sniffing && !s->assert_secs && !s->jammed) {
        s->usual += ((float)s->wifi.good_frames - s->usual) / JAM_DECODE_TAU;
    }
    s->wifi_fresh = s->ed_fresh = s->sdr_fresh = false;
}
