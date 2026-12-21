// sdr_tx.h — Guarded 2.4 GHz ISM TX engine for the XIAO ESP32-S3 SDR Sentinel.
//
// All transmissions are hard-fenced to 2402..2480 MHz (unlicensed 2.4 GHz ISM)
// and capped at gain index <= 10. LTE bands remain strictly receive-only.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Transmit a single BLE 1M GFSK ADV_NONCONN_IND decoy with a synthetic crystal offset.
int sdr_tx_send_cfo_decoy(uint8_t ch, const uint8_t mac[6], int32_t cfo_hz,
                          uint16_t company_id, uint8_t gain);

// Transmit 3 bistatic pilot frames spaced 12 ms apart on BLE adv channel ch.
int sdr_tx_send_bistatic_burst(uint8_t ch, uint16_t seq, uint8_t gain);

// Transmit a low-power closed-loop self-test burst (2 bistatic pilots + 2 RemoteID).
int sdr_tx_send_selftest_burst(uint16_t seq);

// Transmit a 2.4 GHz ISM Chirp Spread Spectrum (CSS) alert burst at 2450 MHz.
int sdr_tx_send_css_alert(uint8_t kind, uint8_t severity, uint16_t code, uint8_t gain);

#ifdef __cplusplus
}
#endif
