// cfo_core.h — Pure-C BLE advertising GFSK demodulator & PHY CFO estimator.
//
// Zero FreeRTOS / esp_* dependencies so it compiles and tests on the host and
// is shared directly between Aether (ESP32-C6) and sentinel_s3 (ESP32-S3).
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Estimate BLE Advertising PDU Carrier Frequency Offset (Hz) and AdvA MAC
// from interleaved raw I/Q samples (I0, Q0, I1, Q1, ...).
//
// channel: BLE advertising channel (37, 38, or 39) for de-whitening.
// fs_hz:   sample rate in Hz (must be an integer multiple >= 1 MS/s, e.g. 40000000).
// xtal_ppb: receiver crystal correction already applied (subtracted from residual).
//
// Returns true if a valid BLE advertising Access Address (0x8E89BED6) and PDU
// header were found, filling out_mac (big-endian wire order), out_cfo_hz, and out_rssi.
bool cfo_estimate_ble_adv(const int16_t *iq_interleaved, size_t nsamples,
                          uint32_t fs_hz, uint8_t channel, int32_t xtal_ppb,
                          uint8_t out_mac[6], int32_t *out_cfo_hz, int8_t *out_rssi);

#ifdef __cplusplus
}
#endif
