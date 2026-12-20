// cfo_core.c — Pure-C BLE advertising GFSK demodulator & PHY CFO estimator.

#include "cfo_core.h"

#include <math.h>
#include <string.h>

#define BLE_ADV_AA   0x8E89BED6u
#define PI_F         3.14159265358979323846f

static uint8_t ble_dewhiten_byte(uint8_t b, uint8_t *lfsr)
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

static uint8_t lfsr_init_for_ch(uint8_t ch)
{
    return (uint8_t)(0x40u | (ch & 0x3Fu));
}

static int8_t power_to_dbm(float avg_pwr)
{
    if (avg_pwr < 1e-3f) avg_pwr = 1e-3f;
    float db = 10.0f * log10f(avg_pwr) - 96.0f;
    if (db < -98.0f) db = -98.0f;
    if (db > -10.0f) db = -10.0f;
    return (int8_t)lroundf(db);
}

bool cfo_estimate_ble_adv(const int16_t *iq_interleaved, size_t nsamples,
                          uint32_t fs_hz, uint8_t channel, int32_t xtal_ppb,
                          uint8_t out_mac[6], int32_t *out_cfo_hz, int8_t *out_rssi)
{
    if (!iq_interleaved || !out_mac || !out_cfo_hz || !out_rssi) return false;
    if (fs_hz < 1000000u) return false;
    if (channel != 37 && channel != 38 && channel != 39) return false;

    size_t decim = fs_hz / 1000000u;
    size_t nsym = nsamples / decim;
    // Minimum needed: 8 preamble + 32 AA + 16 hdr + 48 AdvA = 104 bits
    if (nsym < 120) return false;

    // Limit scratch buffer to a safe stack size (up to 1024 1-MS/s samples).
    enum { MAX_SYM = 1024 };
    if (nsym > MAX_SYM) nsym = MAX_SYM;

    float re[MAX_SYM];
    float im[MAX_SYM];
    float pwr[MAX_SYM];
    float max_pwr = 0.0f;

    // Simple boxcar decimation to 1 MS/s + DC offset removal.
    double mi = 0.0, mq = 0.0;
    for (size_t s = 0; s < nsym; s++) {
        double si = 0.0, sq = 0.0;
        size_t base = s * decim;
        for (size_t k = 0; k < decim; k++) {
            si += (double)iq_interleaved[(base + k) * 2];
            sq += (double)iq_interleaved[(base + k) * 2 + 1];
        }
        re[s] = (float)(si / (double)decim);
        im[s] = (float)(sq / (double)decim);
        mi += re[s];
        mq += im[s];
    }
    mi /= (double)nsym;
    mq /= (double)nsym;
    for (size_t s = 0; s < nsym; s++) {
        re[s] -= (float)mi;
        im[s] -= (float)mq;
        pwr[s] = re[s] * re[s] + im[s] * im[s];
        if (pwr[s] > max_pwr) max_pwr = pwr[s];
    }
    if (max_pwr < 25.0f) return false; // pure noise floor

    float thresh = max_pwr * 0.25f;

    // FM discriminator: instantaneous phase diff between consecutive 1-MS/s samples.
    // dphi in radians/us => freq_hz = dphi * 1e6 / (2 * PI).
    float dphi[MAX_SYM];
    dphi[0] = 0.0f;
    for (size_t s = 1; s < nsym; s++) {
        float cr = re[s] * re[s - 1] + im[s] * im[s - 1];
        float ci = im[s] * re[s - 1] - re[s] * im[s - 1];
        dphi[s] = atan2f(ci, cr);
    }

    // Coarse CFO estimate over active burst using mean dphi of balanced transitions.
    // Slide to find Access Address (0x8E89BED6, LSB-first) allowing up to 2 bit errors.
    int best_pos = -1;
    int best_err = 3;
    float best_dphi_off = 0.0f;

    for (size_t start = 8; start + 32 + 16 + 48 <= nsym; start++) {
        if (pwr[start] < thresh || pwr[start + 20] < thresh) continue;

        // Local mean dphi across the 32-bit AA (has 16 zeros and 16 ones? BLE AA has 15 zeros, 17 ones -> close enough)
        float sum = 0.0f;
        for (size_t k = 0; k < 32; k++) sum += dphi[start + k];
        float mean_d = sum / 32.0f;

        // Also refine using equal-weight min/max envelope midpoint.
        float lo = 10.0f, hi = -10.0f;
        for (size_t k = 0; k < 32; k++) {
            float v = dphi[start + k];
            if (v < lo) lo = v;
            if (v > hi) hi = v;
        }
        float mid = 0.5f * (lo + hi);
        // Reject flat carriers / non-GFSK signals.
        if ((hi - lo) < 0.8f) continue;

        int errs = 0;
        for (size_t k = 0; k < 32; k++) {
            uint8_t bit = (dphi[start + k] > mid) ? 1u : 0u;
            uint8_t exp = (uint8_t)((BLE_ADV_AA >> k) & 1u);
            if (bit != exp) {
                errs++;
                if (errs >= best_err) break;
            }
        }
        if (errs < best_err) {
            best_err = errs;
            best_pos = (int)start;
            best_dphi_off = 0.5f * (mid + mean_d);
            // Re-center strictly on midpoint of actual 1/0 clusters for CFO accuracy.
            float s0 = 0.0f, s1 = 0.0f;
            int n0 = 0, n1 = 0;
            for (size_t k = 0; k < 32; k++) {
                if ((BLE_ADV_AA >> k) & 1u) { s1 += dphi[start + k]; n1++; }
                else                          { s0 += dphi[start + k]; n0++; }
            }
            if (n0 > 0 && n1 > 0) {
                best_dphi_off = 0.5f * ((s0 / (float)n0) + (s1 / (float)n1));
            }
            if (errs == 0) break;
        }
    }

    if (best_pos < 0) return false;

    size_t pdu_start = (size_t)best_pos + 32;
    uint8_t lfsr = lfsr_init_for_ch(channel);
    uint8_t raw[8]; // 2-byte header + 6-byte AdvA
    for (int by = 0; by < 8; by++) {
        uint8_t v = 0;
        for (int b = 0; b < 8; b++) {
            size_t idx = pdu_start + (size_t)(by * 8 + b);
            uint8_t bit = (dphi[idx] > best_dphi_off) ? 1u : 0u;
            v |= (uint8_t)(bit << b);
        }
        raw[by] = ble_dewhiten_byte(v, &lfsr);
    }

    // Validate plausible advertising PDU length (6..37 bytes for AdvA + payload).
    uint8_t pdu_len = raw[1] & 0x3Fu;
    if (pdu_len < 6 || pdu_len > 37) return false;

    // AdvA is LSB-first on air -> store big-endian (canonical AA:BB:CC:DD:EE:FF).
    for (int i = 0; i < 6; i++) {
        out_mac[i] = raw[2 + (5 - i)];
    }

    // Average power over AA + header + AdvA for RSSI.
    float psum = 0.0f;
    for (size_t k = 0; k < 32 + 64; k++) {
        psum += pwr[(size_t)best_pos + k];
    }
    *out_rssi = power_to_dbm(psum / 96.0f);

    float cfo_hz = best_dphi_off * (1000000.0f / (2.0f * PI_F));
    // Compensate for known receiver crystal offset at 2.4 GHz (~2.402 GHz).
    float rx_corr_hz = (float)xtal_ppb * 2.402f;
    cfo_hz -= rx_corr_hz;
    if (cfo_hz > 250000.0f || cfo_hz < -250000.0f) return false;

    *out_cfo_hz = (int32_t)lroundf(cfo_hz);
    return true;
}
