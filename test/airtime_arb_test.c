#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "airtime_arb.h"

int main(void)
{
    // 1. Disabled adaptive bypasses throttling (POSTURE_CLOAK wrapper)
    airtime_budget_t b = airtime_compute(false, true, true, true);
    assert(b.mode == AIRTIME_NORMAL);
    assert(b.ble_scale_pct == 100 && b.wifi_scale_pct == 100 && b.ieee154_scale_pct == 100);
    assert(!b.pause_nonessential_tx);
    assert(b.allow_tx);

    // 2. Normal
    b = airtime_compute(true, false, false, false);
    assert(b.mode == AIRTIME_NORMAL);
    assert(strcmp(airtime_mode_name(b.mode), "normal") == 0);

    // 3. Defensive on follower or LTE anomaly
    b = airtime_compute(true, false, true, false);
    assert(b.mode == AIRTIME_DEFENSIVE);
    assert(b.ble_scale_pct == 175 && b.wifi_scale_pct == 175 && b.ieee154_scale_pct == 150);
    assert(!b.pause_nonessential_tx);
    assert(strcmp(airtime_mode_name(b.mode), "defensive") == 0);

    b = airtime_compute(true, false, false, true);
    assert(b.mode == AIRTIME_DEFENSIVE);

    // 4. Under jam overrides defensive
    b = airtime_compute(true, true, true, true);
    assert(b.mode == AIRTIME_UNDER_JAM);
    assert(b.ble_scale_pct == 300 && b.wifi_scale_pct == 400 && b.ieee154_scale_pct == 100);
    assert(b.pause_nonessential_tx);
    assert(strcmp(airtime_mode_name(b.mode), "under_jam") == 0);

    // 5. Postures
    b = airtime_compute_posture(POSTURE_SILENT_SENSOR, true, false, true, true, true);
    assert(!b.allow_tx && b.pause_nonessential_tx);
    assert(strcmp(airtime_posture_name(POSTURE_SILENT_SENSOR), "silent") == 0);

    // Reactive stays silent with no threat
    b = airtime_compute_posture(POSTURE_REACTIVE_CLOAK, true, false, false, false, false);
    assert(!b.allow_tx && b.pause_nonessential_tx);
    // Reactive activates TX on drone alert
    b = airtime_compute_posture(POSTURE_REACTIVE_CLOAK, true, false, false, false, true);
    assert(b.allow_tx && !b.pause_nonessential_tx && b.mode == AIRTIME_DEFENSIVE);
    // Reactive pauses TX under active jam
    b = airtime_compute_posture(POSTURE_REACTIVE_CLOAK, true, true, false, false, true);
    assert(b.pause_nonessential_tx && b.mode == AIRTIME_UNDER_JAM);
    assert(strcmp(airtime_posture_name(POSTURE_REACTIVE_CLOAK), "reactive") == 0);

    // Full crowd runs faster (75%) normally, pauses under jam
    b = airtime_compute_posture(POSTURE_FULL_CROWD, true, false, false, false, false);
    assert(b.allow_tx && b.ble_scale_pct == 75 && b.wifi_scale_pct == 75 && b.ieee154_scale_pct == 75);
    b = airtime_compute_posture(POSTURE_FULL_CROWD, true, true, false, false, false);
    assert(b.pause_nonessential_tx && b.mode == AIRTIME_UNDER_JAM);
    assert(strcmp(airtime_posture_name(POSTURE_FULL_CROWD), "full") == 0);

    // 6. Interval scaling & clamping
    assert(airtime_scale_ms(200, 175, 10, 10000) == 350);
    assert(airtime_scale_ms(5000, 400, 10, 10000) == 10000);
    assert(airtime_scale_ms(5, 100, 20, 10000) == 20);

    printf("OK\n");
    return 0;
}
