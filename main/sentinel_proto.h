// sentinel_proto.h — Pure-C line-delimited ASCII wire protocol for pairing
// Aether (ESP32-C6) with an ESP32-S3 SDR Sentinel over UART.
//
// Zero FreeRTOS / esp_* dependencies so it compiles and tests on the host.
//
// Frame format:
//   $<PAYLOAD>*<XXXX>\n
// where <XXXX> is uppercase/lowercase 4-hex-digit CRC-16/CCITT-FALSE over <PAYLOAD>
// (poly 0x1021, init 0xFFFF). On RX, leading '$' is optional and '*<XXXX>' is
// optional for easy bench debugging — if '*' is present, CRC MUST match.
// On TX, '$' and '*<XXXX>\n' are always emitted.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SENTINEL_SPEC_MAX_BINS 16

// TX capability bitmask carried in extended HB frames.
#define SENT_TX_CAP_ISM       (1u << 0)
#define SENT_TX_CAP_CFO       (1u << 1)
#define SENT_TX_CAP_BISTATIC  (1u << 3)

// TX frame kind: a decoy identity announced before first use; nothing was transmitted.
#define SENT_TX_KIND_DECOY_ID 5u

typedef enum {
    SENT_MSG_NONE = 0,
    SENT_MSG_HB,
    SENT_MSG_CELL,
    SENT_MSG_SPEC,
    SENT_MSG_CFO,
    SENT_MSG_VTX,
    SENT_MSG_TX,
    SENT_MSG_SCAN_END,
} sentinel_msg_kind_t;

// HB,<uptime_s>,<mode>,<xtal_ppb>,<temp_c>,<lte_ready>[,<tx_caps>,<tx_pkts>[,<cfo_window_ms>,<cfo_hits>]]
typedef struct {
    uint32_t uptime_s;
    uint8_t  mode;
    int32_t  xtal_ppb;
    int8_t   temp_c;
    bool     lte_ready;
    uint8_t  tx_caps;
    uint32_t tx_pkts;
    uint32_t cfo_window_ms;   // air time listened for CFO since the S3 booted, wrapping
    uint32_t cfo_hits;        // BLE packets measured in it, wrapping
    bool     old_fw;          // sent without all the fields: an older S3 firmware
} sentinel_hb_t;

// CELL,<mhz_x10>,<band>,<pci>,<plmn>,<tac>,<cell_id>,<sig_x10>,<snr_x10>,<width>
typedef struct {
    uint16_t mhz_x10;
    uint8_t  band;
    uint16_t pci;
    uint32_t plmn;
    uint16_t tac;
    uint32_t cell_id;
    int16_t  sig_db_x10;
    int16_t  snr_db_x10;
    uint8_t  width_mhz;
} sentinel_cell_t;

// SCAN,<ncells>[,<progress>]: the S3 finished one LTE scan, after its CELL frames. progress: how much of
// the raster it has visited since boot, in sixteenths of a full circle, wrapping.
typedef struct {
    uint16_t ncells;
    uint16_t progress;
    bool     has_progress;
} sentinel_scan_end_t;

// SPEC,<center_mhz>,<bw_mhz>,<peak_dbm>,<floor_dbm>,<b0>:<b1>:...
typedef struct {
    uint16_t center_mhz;
    uint8_t  bw_mhz;
    int8_t   peak_dbm;
    int8_t   floor_dbm;
    uint8_t  nbins;
    int8_t   bins[SENTINEL_SPEC_MAX_BINS];
} sentinel_spec_t;

// CFO,<radio>,<aa:bb:cc:dd:ee:ff>,<cfo_hz>,<rssi>,<ch>,<sigma_hz>
typedef struct {
    uint8_t radio;     // 0 = BLE, 1 = Wi-Fi (matches dc_radio_t)
    uint8_t mac[6];
    int32_t cfo_hz;
    int8_t  rssi;
    uint8_t channel;
    uint16_t sigma_hz; // 1-sigma error of cfo_hz, 1..65535
} sentinel_cfo_t;

// VTX,<mhz>,<bw_mhz>,<peak_dbm>,<kind>
typedef struct {
    uint16_t mhz;
    uint8_t  bw_mhz;
    int8_t   peak_dbm;
    uint8_t  kind;     // 1=analog, 2=digital, 3=RC/FHSS
} sentinel_vtx_t;

// TX,<kind>,<mhz>,<gain>,<cfo_hz>[,<aa:bb:cc:dd:ee:ff>]
typedef struct {
    uint8_t  kind;     // 1=CFO_DECOY, 3=BISTATIC, 4=SELFTEST, 5=DECOY_ID
    uint16_t mhz;      // 0 only for DECOY_ID
    uint8_t  gain;
    int32_t  cfo_hz;
    bool     has_mac;  // always true for DECOY_ID
    uint8_t  mac[6];   // frame order, most significant byte first
} sentinel_tx_evt_t;

typedef struct {
    sentinel_msg_kind_t kind;
    union {
        sentinel_hb_t     hb;
        sentinel_cell_t   cell;
        sentinel_spec_t   spec;
        sentinel_cfo_t    cfo;
        sentinel_vtx_t    vtx;
        sentinel_tx_evt_t tx;
        sentinel_scan_end_t scan_end;
    } d;
} sentinel_msg_t;

// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF).
uint16_t sentinel_crc16(const uint8_t *data, size_t len);

// PLMN as CELL carries it (MCC then MNC), or 0 when the decoded digits are none: a frame with a
// value out of range would be dropped whole.
uint32_t sentinel_plmn(int mcc, int mnc, int mnc_digits);

// Parse one NUL-terminated line from the S3 Sentinel. Returns true on success.
bool sentinel_parse_line(const char *line, sentinel_msg_t *out);

// Frame order (AA:BB:..) to NimBLE ble_addr_t.val order (least significant byte first).
void sentinel_mac_to_addr(const uint8_t mac[6], uint8_t addr[6]);
// The id the detector knows a CFO report's device by: NimBLE order for BLE, frame order for Wi-Fi.
void sentinel_cfo_id(const sentinel_cfo_t *c, uint8_t id[6]);

// Format a command frame "$CMD,<cmd>[,<arg>]*<XXXX>\n" into buf.
// Returns the number of bytes written (excluding NUL), or -1 on error/truncation.
// Sanitizes '\r', '\n', and '*' from cmd/arg so they cannot break framing.
int sentinel_format_cmd(char *buf, size_t n, const char *cmd, const char *arg);

#ifdef __cplusplus
}
#endif
