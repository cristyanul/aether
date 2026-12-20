// sentinel_uart.h — UART driver & fusion hub for a paired ESP32-S3 SDR Sentinel.
//
// Connects over a dedicated UART (zero Wi-Fi/BLE airtime conflict) using the
// CRC-16 framed ASCII protocol in sentinel_proto.h. Dispatches:
//   - CELL -> lte_guard (Stingray heuristics + macro-move hint to detector)
//   - SPEC -> jam_detect (wideband cellular/ISM SDR jam sensing + UI sparkline)
//   - CFO  -> detector (hardware-level MAC-rotation re-linking)
//   - HB   -> heartbeat / crystal calibration status
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "lte_guard.h"
#include "sentinel_proto.h"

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
} sentinel_status_t;

void sentinel_uart_start(void);
void sentinel_get_status(sentinel_status_t *out);
int  sentinel_get_cells(lte_cell_rec_t *out, int max);
bool sentinel_get_spec(sentinel_spec_t *out);
bool sentinel_lte_anomaly(void);
bool sentinel_can_relay_alert(void);
void sentinel_begin_safe(void);
void sentinel_on_scene_change(void);
bool sentinel_send_cmd(const char *cmd, const char *arg);
bool sentinel_relay_alert(const char *msg);

#ifdef __cplusplus
}
#endif
