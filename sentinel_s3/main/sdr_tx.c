// sdr_tx.c — Guarded 2.4 GHz ISM arbitrary-waveform TX on ESP32-S3 via esp_sdr.

#include "sdr_tx.h"
#include "sdr_tx_core.h"

#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include <esp_sdr/esp_sdr.h>
#include "sdr_os.h"

static const char *TAG = "sdr-tx";

extern int32_t esp_sdr_fofs_khz;

#define TX_GAIN_CAP   10u
#define TX_RESTORE_MHZ 2440u

static int tx_fire_iq(uint32_t mhz, uint8_t gain, const int16_t *iq, size_t nsamples)
{
    if (!esp_sdr_ready || !iq || nsamples == 0) return -1;
    if (!sdr_tx_ism_freq_valid(mhz)) {
        ESP_LOGE(TAG, "BLOCKED non-ISM TX frequency: %lu MHz", (unsigned long)mhz);
        return -2;
    }
    if (gain > TX_GAIN_CAP) gain = TX_GAIN_CAP;

    // Max capacity of 3 DAC banks
    if (nsamples > 3u * ESP_SDR_SAMPLES_MAX) return -3;

    esp_sdr_fofs_khz = 0;
    if (esp_sdr_tx_set_gain((int)gain) != 0) return -4;

    int rc = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, mhz);
    if (rc != 0) {
        ESP_LOGW(TAG, "tx_loop_begin_on(%lu) failed: %d", (unsigned long)mhz, rc);
        return rc;
    }

    esp_sdr_tx_cpu_own();

    size_t counts[3] = {0, 0, 0};
    size_t src = 0;
    const uint32_t zero_word = esp_sdr_tx_word(0, 0);

    for (int b = 0; b < 3; b++) {
        size_t cap = 0;
        uint32_t *buf = esp_sdr_tx_loop_buf(b, &cap);
        if (!buf || cap < ESP_SDR_SAMPLES_MIN) {
            esp_sdr_tx_loop_end_on(TX_RESTORE_MHZ);
            return -5;
        }
        if (cap > ESP_SDR_SAMPLES_MAX) cap = ESP_SDR_SAMPLES_MAX;

        size_t n = 0;
        while (n < cap && src < nsamples) {
            buf[n] = esp_sdr_tx_word(iq[src * 2], iq[src * 2 + 1]);
            n++;
            src++;
        }
        // esp_sdr_tx_fire_frame requires ALL 3 banks >= ESP_SDR_SAMPLES_MIN (256).
        while (n < ESP_SDR_SAMPLES_MIN) {
            buf[n++] = zero_word;
        }
        counts[b] = n;
    }

    uint32_t target = sdr_cycles32() + sdr_us_to_cycles(200);
    rc = esp_sdr_tx_fire_frame(counts, target);
    esp_sdr_tx_loop_end_on(TX_RESTORE_MHZ);
    if (rc != 0) {
        ESP_LOGW(TAG, "tx_fire_frame(%lu MHz) rc=%d", (unsigned long)mhz, rc);
    }
    return rc;
}

int sdr_tx_send_cfo_decoy(uint8_t ch, const uint8_t mac[6], int32_t cfo_hz,
                          uint16_t company_id, uint8_t gain)
{
    uint32_t mhz = sdr_tx_ble_ch_to_mhz(ch);
    if (!mac || mhz == 0) return -1;

    uint8_t ad[24];
    static uint32_t s_seed = 0xA37E0001u;
    s_seed = s_seed * 1664525u + 1013904223u;
    size_t ad_len = sdr_tx_fill_cfo_decoy_ad(company_id, s_seed, ad);

    enum { MAX_BLE_IQ = 16000 };
    int16_t *iq = (int16_t *)malloc((size_t)MAX_BLE_IQ * 2u * sizeof(int16_t));
    if (!iq) return -6;

    sdr_ble_adv_cfg_t cfg = {
        .channel = ch,
        .ad      = ad,
        .ad_len  = ad_len,
        .cfo_hz  = cfo_hz,
        .fs_hz   = 40000000u,
        .amp     = SDR_TX_DEFAULT_AMP,
    };
    memcpy(cfg.mac, mac, 6);

    size_t n = 0;
    int rc = -7;
    if (sdr_tx_build_ble_adv_iq(&cfg, iq, MAX_BLE_IQ, &n)) {
        rc = tx_fire_iq(mhz, gain, iq, n);
    }
    free(iq);
    return rc;
}

int sdr_tx_send_bistatic_burst(uint8_t ch, uint16_t seq, uint8_t gain)
{
    uint32_t mhz = sdr_tx_ble_ch_to_mhz(ch);
    if (mhz == 0) { ch = 37; mhz = 2402u; }

    enum { MAX_BLE_IQ = 16000 };
    int16_t *iq = (int16_t *)malloc((size_t)MAX_BLE_IQ * 2u * sizeof(int16_t));
    if (!iq) return -6;

    static const uint8_t pilot_mac[6] = { 0xAE, 0x74, 0xE2, 0x00, 0x00, 0x01 };
    int last_rc = 0;
    for (int i = 0; i < 3; i++) {
        uint8_t ad[24];
        size_t ad_len = sdr_tx_fill_bistatic_ad((uint16_t)(seq + i), gain, 0x01u, ad);
        sdr_ble_adv_cfg_t cfg = {
            .channel = ch,
            .ad      = ad,
            .ad_len  = ad_len,
            .cfo_hz  = 0,
            .fs_hz   = 40000000u,
            .amp     = SDR_TX_DEFAULT_AMP,
        };
        memcpy(cfg.mac, pilot_mac, 6);

        size_t n = 0;
        if (sdr_tx_build_ble_adv_iq(&cfg, iq, MAX_BLE_IQ, &n)) {
            int rc = tx_fire_iq(mhz, gain, iq, n);
            if (rc != 0) last_rc = rc;
        }
        if (i < 2) sdr_sleep_ms(12);
    }
    free(iq);
    return last_rc;
}

int sdr_tx_send_selftest_burst(uint16_t seq)
{
    enum { MAX_BLE_IQ = 16000 };
    int16_t *iq = (int16_t *)malloc((size_t)MAX_BLE_IQ * 2u * sizeof(int16_t));
    if (!iq) return -6;

    static const uint8_t st_mac[6] = { 0xAE, 0x74, 0xE2, 0x5E, 0x1F, 0x01 };
    int last_rc = 0;

    // 2 low-power bistatic pilots (gain 0) on ch 37 (2402 MHz)
    for (int i = 0; i < 2; i++) {
        uint8_t ad[24];
        size_t ad_len = sdr_tx_fill_bistatic_ad((uint16_t)(seq + i), 0u, 0x02u, ad);
        sdr_ble_adv_cfg_t cfg = {
            .channel = 37, .ad = ad, .ad_len = ad_len,
            .cfo_hz = 0, .fs_hz = 40000000u, .amp = SDR_TX_DEFAULT_AMP,
        };
        memcpy(cfg.mac, st_mac, 6);
        size_t n = 0;
        if (sdr_tx_build_ble_adv_iq(&cfg, iq, MAX_BLE_IQ, &n)) {
            int rc = tx_fire_iq(2402u, 0u, iq, n);
            if (rc != 0) last_rc = rc;
        }
        sdr_sleep_ms(10);
    }

    // 2 ASTM F3411 self-test RemoteID frames (gain 0) on ch 37 (2402 MHz)
    for (int i = 0; i < 2; i++) {
        uint8_t ad[31];
        size_t ad_len = sdr_tx_fill_selftest_rid_ad((uint16_t)(seq + i), ad);
        sdr_ble_adv_cfg_t cfg = {
            .channel = 37, .ad = ad, .ad_len = ad_len,
            .cfo_hz = 0, .fs_hz = 40000000u, .amp = SDR_TX_DEFAULT_AMP,
        };
        memcpy(cfg.mac, st_mac, 6);
        size_t n = 0;
        if (sdr_tx_build_ble_adv_iq(&cfg, iq, MAX_BLE_IQ, &n)) {
            int rc = tx_fire_iq(2402u, 0u, iq, n);
            if (rc != 0) last_rc = rc;
        }
        if (i == 0) sdr_sleep_ms(10);
    }

    free(iq);
    return last_rc;
}

int sdr_tx_send_css_alert(uint8_t kind, uint8_t severity, uint16_t code, uint8_t gain)
{
    enum { MAX_CSS_IQ = 20480 };
    int16_t *iq = (int16_t *)malloc((size_t)MAX_CSS_IQ * 2u * sizeof(int16_t));
    if (!iq) return -6;

    size_t n = 0;
    int rc = -7;
    if (sdr_tx_build_css_alert_iq(kind, severity, code, 40000000u, iq, MAX_CSS_IQ, &n)) {
        rc = tx_fire_iq(SDR_CSS_CENTER_MHZ, gain, iq, n);
    }
    free(iq);
    return rc;
}
