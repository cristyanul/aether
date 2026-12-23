// drone_detect.h — Pure-C Drone / RemoteID (ASTM F3411) & FPV VTX detector.
//
// Fuses three passive layers:
//   1. BLE RemoteID (UUID 0xFFFA, OpenDroneID app code 0x0D)
//   2. Wi-Fi Beacon RemoteID (OUI FA:0B:BC) + DJI DroneID (OUI 26:37:12) +
//      known drone/FPV SSIDs & OUIs
//   3. SDR wideband FPV VTX / RC hits (2.4 GHz / 5.8 GHz) via SPEC or VTX frames
//
// Zero FreeRTOS / esp_* dependencies so it compiles and tests on the host.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "sentinel_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DRONE_MAX_TRACKS 16

typedef enum {
    DRONE_SRC_BLE_RID  = 1,
    DRONE_SRC_WIFI_RID = 2,
    DRONE_SRC_WIFI_OUI = 3,
    DRONE_SRC_SDR_VTX  = 4,
    DRONE_SRC_WIFI_NAN = 5,
} drone_source_t;

typedef struct {
    uint8_t  src;       // drone_source_t
    uint8_t  id[6];
    char     label[24];
    int8_t   rssi;
    uint16_t freq_mhz;
    bool     has_loc;
    bool     own_loc;   // the drone's own position, not the operator's
    int32_t  lat_e7;    // latitude * 1e7
    int32_t  lon_e7;    // longitude * 1e7
    int16_t  alt_m;     // geodetic altitude (meters)
    uint32_t first_ms;
    uint32_t last_ms;
} drone_rec_t;

typedef struct {
    drone_rec_t tracks[DRONE_MAX_TRACKS];
    int         ntracks;
    int         newest;     // the track created last
} drone_state_t;

void drone_init(drone_state_t *s);

// A network name that a drone or its remote control sends.
bool drone_ssid(const char *ssid, size_t len);

// The ingest functions return true when a NEW drone track is created (rising edge for alerts/logs):
// drone_newest() is that track.
const drone_rec_t *drone_newest(const drone_state_t *s);
bool drone_ingest_ble(drone_state_t *s, const uint8_t mac[6], int8_t rssi,
                      const uint8_t *adv, uint8_t len, uint32_t now_ms);

// Bytes of a received management frame behind its first `head` bytes, without the FCS: what the two functions
// below may read. sig_len is the driver's length of the frame; more than one receive buffer is not believed.
#define WIFI_FRAME_MAX 1500     // the driver's static receive buffer is 1600, with its own header in front
size_t drone_wifi_body_len(uint16_t sig_len, size_t head);

bool drone_ingest_wifi(drone_state_t *s, const uint8_t mac[6], int8_t rssi,
                       uint8_t channel, const uint8_t *ies, size_t ies_len,
                       uint32_t now_ms);

bool drone_ingest_wifi_nan(drone_state_t *s, const uint8_t mac[6], int8_t rssi,
                           uint8_t channel, const uint8_t *body, size_t body_len,
                           uint32_t now_ms);

bool drone_ingest_vtx(drone_state_t *s, uint16_t freq_mhz, uint8_t bw_mhz,
                      int8_t peak_dbm, uint8_t kind, uint32_t now_ms);

bool drone_ingest_spec(drone_state_t *s, const sentinel_spec_t *sp,
                       uint32_t now_ms);

// Copy up to `max` active tracks (seen within 120s), sorted strongest RSSI first.
int  drone_get_active(const drone_state_t *s, drone_rec_t *out, int max, uint32_t now_ms);
bool drone_any_active(const drone_state_t *s, uint32_t now_ms);
const char *drone_src_name(uint8_t src);

#ifdef __cplusplus
}
#endif
