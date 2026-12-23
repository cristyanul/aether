// sentinel_uart.h — UART driver & fusion hub for a paired ESP32-S3 SDR Sentinel.
//
// Connects over a dedicated UART (zero Wi-Fi/BLE airtime conflict) using the
// CRC-16 framed ASCII protocol in sentinel_proto.h. Dispatches:
//   - CELL, SCAN -> lte_guard (Stingray heuristics + macro-move hint to detector)
//   - SPEC -> jam_detect (2.4 GHz sweeps only, for jam sensing) + UI sparkline
//   - CFO  -> detector (hardware-level MAC-rotation re-linking)
//   - HB   -> heartbeat / crystal calibration status
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "lte_guard.h"
#include "sdr_tx_core.h"
#include "sentinel_proto.h"
#include "web_core.h"   // web_test_t

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool     connected;
    bool     lte_ready;
    bool     lte_anomaly;
    uint8_t  mode;
    int32_t  xtal_ppb;
    int8_t   temp_c;
    uint32_t uptime_s;
    uint32_t rx_frames;
    uint32_t crc_errors;
    uint8_t  tx_caps;
    uint32_t tx_pkts;
    uint32_t tx_cfo_cnt;
    uint32_t tx_bistatic_cnt;
    uint32_t cfo_window_ms;
    uint32_t cfo_hits;
    bool     old_fw;       // the S3 runs an older firmware than this one expects
    bistatic_snap_t     bistatic;
    web_test_t          selftest, ping;
} sentinel_status_t;

void sentinel_uart_start(void);
void sentinel_get_status(sentinel_status_t *out);
int  sentinel_get_cells(lte_cell_rec_t *out, int max);
bool sentinel_get_spec(sentinel_spec_t *out);
bool sentinel_lte_anomaly(void);
void sentinel_begin_safe(void);
bool sentinel_lte_learning(void);     // the tower learning window is open
void sentinel_region_changed(void);   // the S3 will scan other LTE bands
bool sentinel_send_cmd(const char *cmd, const char *arg);
void sentinel_sync_posture(uint8_t posture, bool allow_tx, bool s3_tx_en);
// The radio tests are asked for on the web page and run after it is closed (web_core.h).
const char *sentinel_test_blocked(void);   // why the S3 may not transmit for a test, or NULL
void sentinel_test_ask(bool selftest);     // else the bistatic ping
// Call while the page is closed: runs what was asked, one after the other. True while one waits or runs.
bool sentinel_tests_step(void);
void sentinel_tests_cut(void);             // the page is being opened
void sentinel_on_bistatic_pilot(uint16_t seq, uint8_t gain, int8_t rssi);
bool sentinel_on_selftest_rid(int8_t rssi);
bool sentinel_is_own_decoy(const uint8_t addr[6]);   // NimBLE byte order; callable from the NimBLE host task

#ifdef __cplusplus
}
#endif
