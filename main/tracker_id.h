// tracker_id.h — classify a BLE advertisement into a commercial-tracker kind.
//
// Pure (no ESP-IDF / NimBLE deps) so it compiles on the host for unit tests,
// mirroring detect_core.c. Used by sniff_ble.c to tag sightings, and the kinds
// feed detect_core's rotation-proof, baseline-aware tracker detection.
#pragma once
#include <stdint.h>
#include "detect_core.h"   // dc_tracker_t

#ifdef __cplusplus
extern "C" {
#endif

// tracker_identify() packs the kind and the DULT separated/unwanted-tracking state
// into one byte: low nibble = dc_tracker_t, TRK_F_SEPARATED set when the device is
// advertising in the away-from-owner (offline-finding) mode that DULT targets.
#define TRK_KIND_MASK   0x0Fu
#define TRK_F_SEPARATED 0x80u

// Walk the advertisement's AD structures ([len][type][value...]) and return the
// first recognized commercial tracker's kind | separated-flag, else DC_TRK_NONE.
// Deliberately tight to avoid false positives (e.g. a Galaxy phone's Samsung
// manufacturer data is NOT a SmartTag).
uint8_t tracker_identify(const uint8_t *adv, uint8_t len);

// Bare-kind classifier (dc_tracker_t only), kept for callers that don't need the
// separated flag. Equivalent to tracker_identify() & TRK_KIND_MASK.
uint8_t tracker_classify(const uint8_t *adv, uint8_t len);

#ifdef __cplusplus
}
#endif
