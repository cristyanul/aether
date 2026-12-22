// sdr_cfo.h — Listens on BLE channels 37 and 38 at once and measures advertisers' carrier offsets.
// Every call must come from the task that owns the radio, except sdr_cfo_stats.
#pragma once

#include <stdint.h>
#include "cfo_core.h"

typedef void (*sdr_cfo_cb_t)(const cfo_hit_t *hit);      // cfo_hz already relative to the true channel centre

int  sdr_cfo_init(void);                                  // sets up its buffers once; 0 or -1
void sdr_cfo_dwell(uint32_t budget_ms, sdr_cfo_cb_t cb);  // captures back to back for about budget_ms
void sdr_cfo_stats(uint32_t *window_ms, uint32_t *hits);  // totals since boot, wrapping
