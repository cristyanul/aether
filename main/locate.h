#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Coarse RSSI-only localization. The device has no position/anchor info (no GPS,
// unknown node coordinates), so true trilateration to coordinates is impossible;
// these give an honest coarse estimate.

// Estimate distance in DECIMETRES from a log-distance path-loss model. `rssi` is the
// observed dBm; `tx_ref_dbm` is the expected RSSI at 1 m (e.g. -50). Clamped to
// [1, 20000] dm (0.1 m .. 2 km). Stronger signal -> smaller distance; rssi == tx_ref
// -> 10 dm (1 m).
int locate_distance_dm(int8_t rssi, int8_t tx_ref_dbm);

// Index of the closest reporter (max RSSI) among `n` reports, or -1 if n <= 0. For
// when several swarm nodes report the same follower — the strongest is physically
// nearest it.
int locate_closest(const int8_t *rssis, int n);

#ifdef __cplusplus
}
#endif
