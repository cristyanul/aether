// sdr_tx_core.c — Pure-C 2.4 GHz ISM waveform synthesizer, CSS modem & bistatic RF sense.

#include "sdr_tx_core.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define BLE_ADV_AA   0x8E89BED6u
#define PI_F         3.14159265358979323846f
#define TWO_PI_F     6.28318530717958647692f

bool sdr_tx_ism_freq_valid(uint32_t mhz)
{
    return (mhz >= SDR_TX_ISM_MIN_MHZ && mhz <= SDR_TX_ISM_MAX_MHZ);
}

uint32_t sdr_tx_ble_ch_to_mhz(uint8_t ch)
{
    switch (ch) {
        case 37: return 2402u;
        case 38: return 2426u;
        case 39: return 2480u;
        default: return 0u;
    }
}

static uint8_t ble_whiten_byte(uint8_t b, uint8_t *lfsr)
{
    uint8_t out = 0;
    for (int i = 0; i < 8; i++) {
        uint8_t bit = (uint8_t)(((*lfsr >> 6) & 1u) ^ ((b >> i) & 1u));
        out |= (uint8_t)(bit << i);
        uint8_t fb = (uint8_t)((*lfsr >> 6) & 1u);
        *lfsr = (uint8_t)(((*lfsr << 1) & 0x7Fu) | fb);
        if (fb) *lfsr ^= 0x10u; // x^7 + x^4 + 1
    }
    return out;
}

static uint32_t ble_crc24(const uint8_t *data, size_t len)
{
    uint32_t crc = 0x555555u; // BLE advertising CRC init
    for (size_t i = 0; i < len; i++) {
        uint8_t byte = data[i];
        for (int b = 0; b < 8; b++) {
            uint32_t bit = (byte >> b) & 1u;
            uint32_t msb = (crc >> 23) & 1u;
            crc = (crc << 1) & 0xFFFFFFu;
            if (bit ^ msb) crc ^= 0x00065Bu;
        }
    }
    return crc;
}

bool sdr_tx_build_ble_adv_iq(const sdr_ble_adv_cfg_t *cfg,
                             int16_t *iq_out, size_t max_samples, size_t *out_samples)
{
    if (!cfg || !iq_out || !out_samples) return false;
    if (sdr_tx_ble_ch_to_mhz(cfg->channel) == 0u) return false;
    if (cfg->ad_len > 31u) return false;
    if (cfg->ad_len > 0u && !cfg->ad) return false;
    if (cfg->fs_hz < 1000000u || cfg->fs_hz > 40000000u) return false;

    int32_t cfo = cfg->cfo_hz;
    if (cfo > SDR_TX_MAX_CFO_HZ) cfo = SDR_TX_MAX_CFO_HZ;
    if (cfo < -SDR_TX_MAX_CFO_HZ) cfo = -SDR_TX_MAX_CFO_HZ;

    int16_t amp = cfg->amp;
    if (amp <= 0) amp = SDR_TX_DEFAULT_AMP;
    if (amp > SDR_TX_MAX_AMP) amp = SDR_TX_MAX_AMP;

    // Assemble unwhitened air bytes:
    // [0] preamble (0xAA), [1..4] AA (LSB-first),
    // [5..6] header, [7..12] AdvA (LSB-first), [13..] AD, [..+3] CRC-24
    uint8_t pkt[1 + 4 + 2 + 6 + 31 + 3];
    size_t pos = 0;

    // BLE preamble: alternating starting with LSB of Access Address (0x8E89BED6 LSB=0 -> 0xAA).
    pkt[pos++] = 0xAAu;
    pkt[pos++] = (uint8_t)(BLE_ADV_AA & 0xFFu);
    pkt[pos++] = (uint8_t)((BLE_ADV_AA >> 8) & 0xFFu);
    pkt[pos++] = (uint8_t)((BLE_ADV_AA >> 16) & 0xFFu);
    pkt[pos++] = (uint8_t)((BLE_ADV_AA >> 24) & 0xFFu);

    size_t pdu_start = pos;
    pkt[pos++] = 0x42u; // ADV_NONCONN_IND (0x02) | TxAdd=1 random (0x40)
    pkt[pos++] = (uint8_t)(6u + cfg->ad_len);
    for (int i = 0; i < 6; i++) {
        pkt[pos++] = cfg->mac[5 - i]; // canonical big-endian -> LSB-first on air
    }
    if (cfg->ad_len > 0u) {
        memcpy(&pkt[pos], cfg->ad, cfg->ad_len);
        pos += cfg->ad_len;
    }

    uint32_t crc = ble_crc24(&pkt[pdu_start], pos - pdu_start);
    // BLE CRC-24 is transmitted MSB-first (bit 23 first) into the byte stream LSB-first.
    uint8_t crc_bytes[3] = {0, 0, 0};
    for (int i = 0; i < 24; i++) {
        uint8_t bit = (uint8_t)((crc >> (23 - i)) & 1u);
        crc_bytes[i / 8] |= (uint8_t)(bit << (i % 8));
    }
    pkt[pos++] = crc_bytes[0];
    pkt[pos++] = crc_bytes[1];
    pkt[pos++] = crc_bytes[2];

    // Whiten PDU + CRC (bytes starting after AA).
    uint8_t lfsr = (uint8_t)(0x40u | (cfg->channel & 0x3Fu));
    for (size_t i = pdu_start; i < pos; i++) {
        pkt[i] = ble_whiten_byte(pkt[i], &lfsr);
    }

    size_t sps = cfg->fs_hz / 1000000u; // samples per 1-us symbol
    size_t total_bits = pos * 8u;
    size_t ramp_bits = 4u;
    size_t total_samples = (total_bits + 2u * ramp_bits) * sps;
    if (total_samples > max_samples) return false;

    const float fdev = 250000.0f; // BLE 1M modulation index h=0.5 -> +/-250 kHz
    const float dphi_step_1 = TWO_PI_F * (fdev + (float)cfo) / (float)cfg->fs_hz;
    const float dphi_step_0 = TWO_PI_F * (-fdev + (float)cfo) / (float)cfg->fs_hz;

    float phase = 0.0f;
    size_t idx = 0;

    // Quiet ramp-in (4 bit periods of carrier tone at -250 kHz + cfo or zero envelope)
    size_t ramp_len = ramp_bits * sps;
    for (size_t k = 0; k < ramp_len; k++) {
        float env = (float)k / (float)ramp_len;
        iq_out[idx * 2]     = (int16_t)lroundf((float)amp * env * cosf(phase));
        iq_out[idx * 2 + 1] = (int16_t)lroundf((float)amp * env * sinf(phase));
        phase += dphi_step_0;
        if (phase > PI_F) phase -= TWO_PI_F;
        if (phase < -PI_F) phase += TWO_PI_F;
        idx++;
    }

    // Continuous-phase GFSK body (LSB-first).
    for (size_t bi = 0; bi < pos; bi++) {
        uint8_t byte = pkt[bi];
        for (int b = 0; b < 8; b++) {
            float dp = ((byte >> b) & 1u) ? dphi_step_1 : dphi_step_0;
            for (size_t k = 0; k < sps; k++) {
                iq_out[idx * 2]     = (int16_t)lroundf((float)amp * cosf(phase));
                iq_out[idx * 2 + 1] = (int16_t)lroundf((float)amp * sinf(phase));
                phase += dp;
                if (phase > PI_F) phase -= TWO_PI_F;
                if (phase < -PI_F) phase += TWO_PI_F;
                idx++;
            }
        }
    }

    // Quiet ramp-out
    for (size_t k = 0; k < ramp_len; k++) {
        float env = 1.0f - ((float)k / (float)ramp_len);
        iq_out[idx * 2]     = (int16_t)lroundf((float)amp * env * cosf(phase));
        iq_out[idx * 2 + 1] = (int16_t)lroundf((float)amp * env * sinf(phase));
        phase += dphi_step_0;
        if (phase > PI_F) phase -= TWO_PI_F;
        if (phase < -PI_F) phase += TWO_PI_F;
        idx++;
    }

    *out_samples = idx;
    return true;
}

size_t sdr_tx_fill_cfo_decoy_ad(uint16_t company_id, uint32_t seed, uint8_t out[24])
{
    out[0] = 0x02u; out[1] = 0x01u; out[2] = 0x06u; // Flags: LE Gen Disc | BR/EDR unsupported
    out[3] = 0x07u; out[4] = 0xFFu;                 // Mfg Specific Data (len 7 = type + 2 CID + 4 body)
    out[5] = (uint8_t)(company_id & 0xFFu);
    out[6] = (uint8_t)((company_id >> 8) & 0xFFu);
    out[7]  = (uint8_t)(seed & 0xFFu);
    out[8]  = (uint8_t)((seed >> 8) & 0xFFu);
    out[9]  = (uint8_t)((seed >> 16) & 0xFFu);
    out[10] = (uint8_t)((seed >> 24) & 0xFFu);
    return 11u;
}

size_t sdr_tx_fill_bistatic_ad(uint16_t seq, uint8_t gain, uint8_t flags, uint8_t out[24])
{
    out[0] = 0x02u; out[1] = 0x01u; out[2] = 0x06u;
    out[3] = 0x09u; out[4] = 0xFFu; // len 9 = type + 2 CID + 2 magic + 2 seq + 1 gain + 1 flags
    out[5] = (uint8_t)(SDR_BISTATIC_CID & 0xFFu);
    out[6] = (uint8_t)((SDR_BISTATIC_CID >> 8) & 0xFFu);
    out[7] = (uint8_t)SDR_BISTATIC_MAGIC0;
    out[8] = (uint8_t)SDR_BISTATIC_MAGIC1;
    out[9] = (uint8_t)(seq & 0xFFu);
    out[10] = (uint8_t)((seq >> 8) & 0xFFu);
    out[11] = gain;
    out[12] = flags;
    return 13u;
}

bool sdr_tx_parse_bistatic_ad(const uint8_t *ad, size_t ad_len,
                              uint16_t *seq, uint8_t *gain, uint8_t *flags)
{
    if (!ad || ad_len < 10u) return false;
    size_t i = 0;
    while (i + 1u < ad_len) {
        uint8_t len = ad[i];
        if (len == 0u || i + 1u + len > ad_len) break;
        uint8_t type = ad[i + 1u];
        if (type == 0xFFu && len >= 9u) {
            const uint8_t *p = &ad[i + 2u];
            uint16_t cid = (uint16_t)p[0] | ((uint16_t)p[1] << 8);
            if (cid == SDR_BISTATIC_CID &&
                p[2] == (uint8_t)SDR_BISTATIC_MAGIC0 &&
                p[3] == (uint8_t)SDR_BISTATIC_MAGIC1) {
                if (seq)   *seq   = (uint16_t)p[4] | ((uint16_t)p[5] << 8);
                if (gain)  *gain  = p[6];
                if (flags) *flags = p[7];
                return true;
            }
        }
        i += (size_t)len + 1u;
    }
    return false;
}

static const char SELFTEST_UAS_ID[] = "AETHER-SELFTEST";

size_t sdr_tx_fill_selftest_rid_ad(uint16_t seq, uint8_t out[31])
{
    // ASTM F3411 OpenDroneID BLE Service Data AD:
    //   len(30), type(0x16), UUID(0xFFFA LE), AppCode(0x0D), MsgCnt(1),
    //   BasicID: header(0x00), UAType/IDType(0x12), UAS_ID[20], Reserved[3]
    // Total AD length = 1 + 1 + 2 + 1 + 1 + 25 = 31 bytes.
    memset(out, 0, 31);
    out[0] = 30u;
    out[1] = 0x16u;
    out[2] = 0xFAu;
    out[3] = 0xFFu;
    out[4] = 0x0Du;
    out[5] = (uint8_t)(seq & 0xFFu);
    out[6] = 0x00u; // Basic ID msg type 0, proto version 0
    out[7] = 0x12u; // ID type 1 (serial), UA type 2 (multirotor)
    memcpy(&out[8], SELFTEST_UAS_ID, sizeof(SELFTEST_UAS_ID) - 1u);
    return 31u;
}

bool sdr_tx_is_selftest_rid(const uint8_t *ad, size_t ad_len)
{
    if (!ad || ad_len < 23u) return false;
    size_t i = 0;
    const size_t id_len = sizeof(SELFTEST_UAS_ID) - 1u;
    while (i + 1u < ad_len) {
        uint8_t len = ad[i];
        if (len == 0u || i + 1u + len > ad_len) break;
        uint8_t type = ad[i + 1u];
        if (type == 0x16u && len >= 22u) {
            const uint8_t *p = &ad[i + 2u];
            if (p[0] == 0xFAu && p[1] == 0xFFu && p[2] == 0x0Du &&
                memcmp(&p[6], SELFTEST_UAS_ID, id_len) == 0) {
                return true;
            }
        }
        i += (size_t)len + 1u;
    }
    return false;
}

// =========================================================================
// 2.4 GHz ISM Chirp Spread Spectrum (CSS / LoRa-like) Alert Modem
// =========================================================================

static uint16_t css_crc12(uint32_t data24)
{
    uint16_t crc = 0x0FFFu;
    for (int i = 23; i >= 0; i--) {
        uint16_t bit = (uint16_t)((data24 >> i) & 1u);
        uint16_t msb = (uint16_t)((crc >> 11) & 1u);
        crc = (uint16_t)((crc << 1) & 0x0FFFu);
        if (bit ^ msb) crc ^= 0x080Fu;
    }
    return crc;
}

// Append one CSS symbol (up-chirp with cyclic start s0 if up=true, else down-chirp).
static void css_emit_symbol(int16_t *iq, size_t *idx, size_t n_samp,
                            uint32_t fs_hz, float bw, bool up, uint8_t sym, int16_t amp)
{
    float t_sym = (float)SDR_CSS_CHIPS / bw;
    float s0 = (float)(sym & (SDR_CSS_CHIPS - 1u)) / (float)SDR_CSS_CHIPS;
    float dt = 1.0f / (float)fs_hz;

    for (size_t k = 0; k < n_samp; k++) {
        float u = ((float)k * dt) / t_sym; // 0..1 across symbol
        float f_norm;
        if (up) {
            float pos = s0 + u;
            if (pos >= 1.0f) pos -= 1.0f;
            f_norm = pos - 0.5f; // -0.5..+0.5 of BW
        } else {
            f_norm = 0.5f - u;
        }
        // Continuous phase integral of instantaneous frequency
        float phase;
        if (up) {
            // Handle wrap discontinuity cleanly by integrating sample-by-sample
            static float s_ph_dummy = 0.0f;
            (void)s_ph_dummy;
            float inst_f = f_norm * bw;
            if (k == 0) {
                phase = 0.0f;
            } else {
                // Recompute simple wrap-aware phase
                float pos = s0 + u;
                if (pos < 1.0f) {
                    phase = TWO_PI_F * bw * t_sym * ((s0 - 0.5f) * u + 0.5f * u * u);
                } else {
                    float uw = 1.0f - s0;
                    float u2 = u - uw;
                    float ph1 = TWO_PI_F * bw * t_sym * ((s0 - 0.5f) * uw + 0.5f * uw * uw);
                    phase = ph1 + TWO_PI_F * bw * t_sym * (-0.5f * u2 + 0.5f * u2 * u2);
                }
            }
            (void)inst_f;
        } else {
            phase = TWO_PI_F * bw * t_sym * (0.5f * u - 0.5f * u * u);
        }
        iq[(*idx) * 2]     = (int16_t)lroundf((float)amp * cosf(phase));
        iq[(*idx) * 2 + 1] = (int16_t)lroundf((float)amp * sinf(phase));
        (*idx)++;
    }
}

bool sdr_tx_build_css_alert_iq(uint8_t kind, uint8_t severity, uint16_t code,
                               uint32_t fs_hz,
                               int16_t *iq_out, size_t max_samples, size_t *out_samples)
{
    if (!iq_out || !out_samples || fs_hz < SDR_CSS_BW_HZ || fs_hz > 40000000u) return false;
    size_t spc = fs_hz / SDR_CSS_BW_HZ; // samples per chip
    if (spc == 0u) return false;
    size_t n_sym_samp = spc * SDR_CSS_CHIPS;
    size_t total = n_sym_samp * SDR_CSS_TOTAL_SYMS;
    if (total > max_samples) return false;

    uint32_t data24 = ((uint32_t)(kind & 0x0Fu) << 20) |
                      ((uint32_t)(severity & 0x0Fu) << 16) |
                      (uint32_t)code;
    uint16_t crc = css_crc12(data24);
    uint64_t frame36 = ((uint64_t)data24 << 12) | (uint64_t)(crc & 0x0FFFu);

    const float bw = (float)SDR_CSS_BW_HZ;
    size_t idx = 0;

    // 4x up-chirp preamble (sym=0)
    for (uint32_t s = 0; s < SDR_CSS_PREAMBLE_SYMS; s++) {
        css_emit_symbol(iq_out, &idx, n_sym_samp, fs_hz, bw, true, 0u, SDR_TX_DEFAULT_AMP);
    }
    // 2x down-chirp sync
    for (uint32_t s = 0; s < SDR_CSS_SYNC_SYMS; s++) {
        css_emit_symbol(iq_out, &idx, n_sym_samp, fs_hz, bw, false, 0u, SDR_TX_DEFAULT_AMP);
    }
    // 6x data symbols (6 bits MSB-first per symbol)
    for (uint32_t s = 0; s < SDR_CSS_DATA_SYMS; s++) {
        int shift = (int)((SDR_CSS_DATA_SYMS - 1u - s) * 6u);
        uint8_t sym = (uint8_t)((frame36 >> shift) & 0x3Fu);
        css_emit_symbol(iq_out, &idx, n_sym_samp, fs_hz, bw, true, sym, SDR_TX_DEFAULT_AMP);
    }

    *out_samples = idx;
    return true;
}

static uint8_t css_dechirp_argmax(const int16_t *iq, size_t start_samp, size_t spc,
                                  uint32_t fs_hz, float bw, float *out_snr)
{
    const size_t N = SDR_CSS_CHIPS;
    float xr[SDR_CSS_CHIPS], xi[SDR_CSS_CHIPS];
    float t_sym = (float)N / bw;
    float dt = 1.0f / (float)fs_hz;

    // Down-sample at chip centers and multiply by conjugate base up-chirp (down-chirp)
    for (size_t c = 0; c < N; c++) {
        size_t k = c * spc;
        float u = ((float)k * dt) / t_sym;
        float ph = -TWO_PI_F * bw * t_sym * (-0.5f * u + 0.5f * u * u);
        float dr = cosf(ph);
        float di = sinf(ph);
        float sr = (float)iq[(start_samp + k) * 2];
        float si = (float)iq[(start_samp + k) * 2 + 1];
        xr[c] = sr * dr - si * di;
        xi[c] = sr * di + si * dr;
    }

    // 64-pt DFT bin energy argmax
    float best = -1.0f, sum = 0.0f;
    uint8_t best_bin = 0;
    for (size_t m = 0; m < N; m++) {
        float acc_r = 0.0f, acc_i = 0.0f;
        for (size_t c = 0; c < N; c++) {
            float ang = -TWO_PI_F * (float)(m * c) / (float)N;
            float wr = cosf(ang), wi = sinf(ang);
            acc_r += xr[c] * wr - xi[c] * wi;
            acc_i += xr[c] * wi + xi[c] * wr;
        }
        float p = acc_r * acc_r + acc_i * acc_i;
        sum += p;
        if (p > best) { best = p; best_bin = (uint8_t)m; }
    }
    if (out_snr) {
        float avg = (sum - best) / (float)(N - 1u);
        *out_snr = (avg > 1e-3f) ? (best / avg) : best;
    }
    return best_bin;
}

bool sdr_tx_decode_css_alert_iq(const int16_t *iq_in, size_t nsamples,
                                uint32_t fs_hz,
                                uint8_t *kind, uint8_t *severity, uint16_t *code)
{
    if (!iq_in || fs_hz < SDR_CSS_BW_HZ) return false;
    size_t spc = fs_hz / SDR_CSS_BW_HZ;
    if (spc == 0u) return false;
    size_t n_sym_samp = spc * SDR_CSS_CHIPS;
    if (nsamples < n_sym_samp * SDR_CSS_TOTAL_SYMS) return false;

    const float bw = (float)SDR_CSS_BW_HZ;
    // Verify preamble starts with symbol 0 energy
    float snr0 = 0.0f;
    uint8_t pre = css_dechirp_argmax(iq_in, 0, spc, fs_hz, bw, &snr0);
    if (pre != 0u || snr0 < 4.0f) return false;

    uint64_t frame36 = 0;
    size_t data_base = (SDR_CSS_PREAMBLE_SYMS + SDR_CSS_SYNC_SYMS) * n_sym_samp;
    for (uint32_t s = 0; s < SDR_CSS_DATA_SYMS; s++) {
        float snr = 0.0f;
        uint8_t sym = css_dechirp_argmax(iq_in, data_base + s * n_sym_samp, spc, fs_hz, bw, &snr);
        if (snr < 3.0f) return false;
        frame36 = (frame36 << 6) | (uint64_t)(sym & 0x3Fu);
    }

    uint32_t data24 = (uint32_t)((frame36 >> 12) & 0xFFFFFFu);
    uint16_t got_crc = (uint16_t)(frame36 & 0x0FFFu);
    if (got_crc != css_crc12(data24)) return false;

    if (kind)     *kind     = (uint8_t)((data24 >> 20) & 0x0Fu);
    if (severity) *severity = (uint8_t)((data24 >> 16) & 0x0Fu);
    if (code)     *code     = (uint16_t)(data24 & 0xFFFFu);
    return true;
}

// =========================================================================
// Bistatic RF Sensing State Machine
// =========================================================================

void bistatic_init(bistatic_state_t *st)
{
    if (!st) return;
    memset(st, 0, sizeof(*st));
}

void bistatic_on_tx(bistatic_state_t *st, uint32_t now_ms)
{
    if (!st) return;
    (void)now_ms;
    st->snap.tx_count++;
    if (st->snap.tx_count > 0) {
        uint32_t pct = (st->snap.rx_count * 100u) / st->snap.tx_count;
        st->snap.prr_pct = (pct > 100u) ? 100u : (uint8_t)pct;
    }
}

void bistatic_on_rx(bistatic_state_t *st, uint16_t seq, int8_t rssi, uint32_t now_ms)
{
    if (!st) return;
    st->snap.rx_count++;
    st->snap.last_rssi = rssi;
    st->snap.last_rx_ms = now_ms;
    st->last_seq = seq;
    st->has_seq = true;

    int32_t rssi_x10 = (int32_t)rssi * 10;
    if (!st->snap.has_baseline) {
        st->snap.baseline_rssi_x10 = (int16_t)rssi_x10;
        st->snap.delta_db_x10 = 0;
        st->snap.has_baseline = true;
        st->snap.motion_detected = false;
    } else {
        int32_t delta = rssi_x10 - (int32_t)st->snap.baseline_rssi_x10;
        st->snap.delta_db_x10 = (int16_t)delta;
        st->snap.motion_detected = (delta >= 40 || delta <= -40);
        // Slow EWMA baseline (alpha = 1/8)
        st->snap.baseline_rssi_x10 = (int16_t)(st->snap.baseline_rssi_x10 + (delta / 8));
    }

    if (st->snap.tx_count > 0) {
        uint32_t pct = (st->snap.rx_count * 100u) / st->snap.tx_count;
        st->snap.prr_pct = (pct > 100u) ? 100u : (uint8_t)pct;
    }
}

void bistatic_get_snapshot(const bistatic_state_t *st, bistatic_snap_t *out)
{
    if (!st || !out) return;
    *out = st->snap;
}
