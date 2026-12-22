// sdr_tx_core.c — Pure-C 2.4 GHz ISM waveform synthesizer & bistatic RF sense.

#include "sdr_tx_core.h"
#include "airtime_arb.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define BLE_ADV_AA   0x8E89BED6u
#define PI_F         3.14159265358979323846f
#define TWO_PI_F     6.28318530717958647692f

bool s3_tx_permitted(const s3_tx_perm_t *p, uint32_t now_ms, bool manual)
{
    if (!p || !p->valid || !p->ism_tx_en) return false;
    if ((uint32_t)(now_ms - p->rx_ms) > S3_TX_PERM_TTL_MS) return false;
    // Silence is the safe state, so a posture value we do not know counts as Silent.
    if (p->posture == POSTURE_SILENT_SENSOR || p->posture > POSTURE_FULL_CROWD) return false;
    return manual || p->allow_tx;
}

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
