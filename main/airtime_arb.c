// airtime_arb.c — Pure-C operating posture & adaptive RF coexistence arbiter.

#include "airtime_arb.h"

airtime_budget_t airtime_compute_posture(aether_posture_t posture,
                                         bool adaptive_enabled,
                                         bool jammed,
                                         bool follower_alert,
                                         bool lte_anomaly,
                                         bool drone_alert)
{
    bool any_threat = follower_alert || lte_anomaly || drone_alert;

    airtime_budget_t b = {
        .mode = AIRTIME_NORMAL,
        .ble_scale_pct = 100,
        .wifi_scale_pct = 100,
        .ieee154_scale_pct = 100,
        .pause_nonessential_tx = false,
        .allow_tx = true,
    };

    switch (posture) {
        case POSTURE_SILENT_SENSOR:
            b.allow_tx = false;
            break;
        case POSTURE_REACTIVE_CLOAK:
            b.allow_tx = any_threat;
            break;
        case POSTURE_FULL_CROWD:
            b.allow_tx = true;
            b.ble_scale_pct = 75;
            b.wifi_scale_pct = 75;
            b.ieee154_scale_pct = 75;
            break;
        case POSTURE_CLOAK:
        default:
            b.allow_tx = true;
            break;
    }

    if (adaptive_enabled) {
        if (jammed) {
            b.mode = AIRTIME_UNDER_JAM;
            b.ble_scale_pct = 300;
            b.wifi_scale_pct = 400;
            b.ieee154_scale_pct = 100; // keep 802.15.4 ED running hot
            b.pause_nonessential_tx = true;
        } else if (any_threat) {
            b.mode = AIRTIME_DEFENSIVE;
            b.ble_scale_pct = 175;
            b.wifi_scale_pct = 175;
            b.ieee154_scale_pct = 150;
            b.pause_nonessential_tx = false;
        }
    }

    if (posture == POSTURE_SILENT_SENSOR) {
        b.pause_nonessential_tx = true;
    } else if (posture == POSTURE_REACTIVE_CLOAK && !any_threat) {
        b.pause_nonessential_tx = true;
    }
    return b;
}

airtime_budget_t airtime_compute(bool adaptive_enabled, bool jammed,
                                 bool follower_alert, bool lte_anomaly)
{
    return airtime_compute_posture(POSTURE_CLOAK, adaptive_enabled,
                                   jammed, follower_alert, lte_anomaly, false);
}

uint32_t airtime_scale_ms(uint32_t base_ms, uint16_t scale_pct,
                          uint32_t min_ms, uint32_t max_ms)
{
    if (scale_pct == 0) scale_pct = 100;
    uint32_t v = (base_ms * (uint32_t)scale_pct) / 100u;
    if (v < min_ms) v = min_ms;
    if (v > max_ms) v = max_ms;
    return v;
}

const char *airtime_mode_name(airtime_mode_t m)
{
    switch (m) {
        case AIRTIME_DEFENSIVE: return "defensive";
        case AIRTIME_UNDER_JAM: return "under_jam";
        default:                return "normal";
    }
}

const char *airtime_posture_name(aether_posture_t p)
{
    switch (p) {
        case POSTURE_SILENT_SENSOR:  return "silent";
        case POSTURE_REACTIVE_CLOAK: return "reactive";
        case POSTURE_FULL_CROWD:     return "full";
        case POSTURE_CLOAK:
        default:                     return "cloak";
    }
}
