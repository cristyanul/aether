// airtime_arb.h — Pure-C operating posture & adaptive RF coexistence arbiter.
//
// Controls whether Aether runs silently as a pure RF/tech sensor or activates
// its decoy TX skills, and dynamically budgets the C6's single 2.4 GHz front-end
// between decoys and forensic sniffing under threat or jamming.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    POSTURE_SILENT_SENSOR  = 0, // zero decoy TX; 100% passive sensing
    POSTURE_REACTIVE_CLOAK = 1, // silent until follower/LTE/drone threat triggers TX
    POSTURE_CLOAK          = 2, // organic privacy cloak with adaptive throttling
    POSTURE_FULL_CROWD     = 3, // max decoy density (respects jam pause)
} aether_posture_t;

typedef enum {
    AIRTIME_NORMAL    = 0,
    AIRTIME_DEFENSIVE = 1,
    AIRTIME_UNDER_JAM = 2,
} airtime_mode_t;

typedef struct {
    airtime_mode_t mode;
    uint16_t       ble_scale_pct;
    uint16_t       wifi_scale_pct;
    uint16_t       ieee154_scale_pct;
    bool           pause_nonessential_tx;
    bool           allow_tx;
} airtime_budget_t;

// Compute posture-gated RF airtime budget from live threat signals.
// Priority: UNDER_JAM > DEFENSIVE > NORMAL.
airtime_budget_t airtime_compute_posture(aether_posture_t posture,
                                         bool adaptive_enabled,
                                         bool jammed,
                                         bool follower_alert,
                                         bool lte_anomaly,
                                         bool drone_alert);

// Backward-compatible wrapper assuming POSTURE_CLOAK.
airtime_budget_t airtime_compute(bool adaptive_enabled, bool jammed,
                                 bool follower_alert, bool lte_anomaly);

// Scale a base interval (ms) by scale_pct, clamped to [min_ms, max_ms].
uint32_t airtime_scale_ms(uint32_t base_ms, uint16_t scale_pct,
                          uint32_t min_ms, uint32_t max_ms);

const char *airtime_mode_name(airtime_mode_t m);
const char *airtime_posture_name(aether_posture_t p);

#ifdef __cplusplus
}
#endif
