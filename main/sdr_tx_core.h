// sdr_tx_core.h — Pure-C 2.4 GHz ISM waveform synthesizer & bistatic RF sense.
//
// Zero FreeRTOS / esp_* dependencies so it compiles and tests on host, C6, and S3.
// All frequencies are strictly gated to the unlicensed 2.4 GHz ISM band (2402..2480 MHz).
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Hard 2.4 GHz ISM limits.
#define SDR_TX_ISM_MIN_MHZ      2402u
#define SDR_TX_ISM_MAX_MHZ      2480u
#define SDR_TX_MAX_CFO_HZ       25000
#define SDR_TX_DEFAULT_AMP      380
#define SDR_TX_MAX_AMP          450

// Bistatic pilot beacon magic (private-use test Company ID 0xFFAE).
#define SDR_BISTATIC_CID        0xFFAEu
#define SDR_BISTATIC_MAGIC0     'A'
#define SDR_BISTATIC_MAGIC1     'S'

// TX event kinds for $TX,<kind>,<mhz>,<gain>,<cfo_hz>[,<mac>] (kind 5 is in sentinel_proto.h)
#define SDR_TX_KIND_CFO_DECOY   1u
#define SDR_TX_KIND_BISTATIC    3u
#define SDR_TX_KIND_SELFTEST    4u

// A POSTURE command older than this is stale: the S3 treats the C6 link as lost.
#define S3_TX_PERM_TTL_MS 10000u

// What the C6 last told the S3 about transmitting. All zero means "never heard".
typedef struct {
    bool     valid;       // at least one POSTURE command arrived
    uint8_t  posture;     // aether_posture_t value
    bool     allow_tx;    // automatic decoys allowed right now
    bool     ism_tx_en;   // user's S3 transmit switch
    uint32_t rx_ms;       // when the last POSTURE command arrived
} s3_tx_perm_t;

// manual: a test the user started from the web UI. Never permitted in Silent posture.
bool s3_tx_permitted(const s3_tx_perm_t *p, uint32_t now_ms, bool manual);

// True iff mhz lies strictly inside the 2.4 GHz ISM band (2402..2480 MHz).
bool     sdr_tx_ism_freq_valid(uint32_t mhz);

// Map BLE advertising channel (37, 38, 39) to center frequency in MHz (0 if invalid).
uint32_t sdr_tx_ble_ch_to_mhz(uint8_t ch);

typedef struct {
    uint8_t        channel;   // 37, 38, or 39
    uint8_t        mac[6];    // canonical big-endian AA:BB:CC:DD:EE:FF
    const uint8_t *ad;        // AD structures (0..31 bytes)
    size_t         ad_len;
    int32_t        cfo_hz;    // synthetic crystal frequency offset (-25000..+25000 Hz)
    uint32_t       fs_hz;     // sample rate (1000000..40000000 Hz)
    int16_t        amp;       // peak I/Q amplitude (default 380, clamped <= 450)
} sdr_ble_adv_cfg_t;

// Synthesize a continuous-phase BLE 1M GFSK ADV_NONCONN_IND frame with synthetic CFO.
// Output is interleaved int16 (I0, Q0, I1, Q1, ...) in iq_out (capacity: max_samples pairs).
bool sdr_tx_build_ble_adv_iq(const sdr_ble_adv_cfg_t *cfg,
                             int16_t *iq_out, size_t max_samples, size_t *out_samples);

// AD payload helpers.
size_t sdr_tx_fill_cfo_decoy_ad(uint16_t company_id, uint32_t seed, uint8_t out[24]);
size_t sdr_tx_fill_bistatic_ad(uint16_t seq, uint8_t gain, uint8_t flags, uint8_t out[24]);
bool   sdr_tx_parse_bistatic_ad(const uint8_t *ad, size_t ad_len,
                                uint16_t *seq, uint8_t *gain, uint8_t *flags);
size_t sdr_tx_fill_selftest_rid_ad(uint16_t seq, uint8_t out[31]);
bool   sdr_tx_is_selftest_rid(const uint8_t *ad, size_t ad_len);

// Bistatic RF sensing (S3 pilot TX -> C6 RX RSSI channel sounding).
typedef struct {
    uint32_t tx_count;
    uint32_t rx_count;
    int8_t   last_rssi;
    int16_t  baseline_rssi_x10;
    int16_t  delta_db_x10;
    uint8_t  prr_pct;
    bool     motion_detected;
    bool     has_baseline;
    uint32_t last_rx_ms;
} bistatic_snap_t;

typedef struct {
    bistatic_snap_t snap;
    uint16_t        last_seq;
    bool            has_seq;
} bistatic_state_t;

void bistatic_init(bistatic_state_t *st);
void bistatic_on_tx(bistatic_state_t *st, uint32_t now_ms);
void bistatic_on_rx(bistatic_state_t *st, uint16_t seq, int8_t rssi, uint32_t now_ms);
void bistatic_get_snapshot(const bistatic_state_t *st, bistatic_snap_t *out);

#ifdef __cplusplus
}
#endif
