// sdr_spec.h — Raw-I/Q 40 MS/s FFT spectrum analyzer & VTX/FHSS detector
// built on NoModem's esp_sdr receive path.
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "sentinel_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

// Perform a 3-center overlapping 2.4 GHz raw-I/Q sweep (2400–2480 MHz in 16 x 5 MHz bins)
// plus quick out-of-band FPV spot checks at 2375 MHz and 2505 MHz.
// Returns 0 on success (spec filled; up to vtx_max VTX hits written to vtx_out / *vtx_count), -1 when a
// centre was lost: nothing is to be reported then. A centre lost 5 sweeps in a row is left out instead.
// floor_dbm and peak_dbm are -98 when no fixed gain could be set or only one centre is left.
int sdr_spec_sweep(sentinel_spec_t *spec,
                   sentinel_vtx_t *vtx_out, int vtx_max, int *vtx_count);

#ifdef __cplusplus
}
#endif
