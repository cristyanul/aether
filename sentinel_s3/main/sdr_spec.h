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
// Returns 0 on success (spec filled; up to vtx_max VTX hits written to vtx_out / *vtx_count).
int sdr_spec_sweep(sentinel_spec_t *spec,
                   sentinel_vtx_t *vtx_out, int vtx_max, int *vtx_count);

// Opportunistic raw-I/Q BLE advertising CFO sniff on channels 37/38/39.
// Returns number of decoded CFO fingerprints written to out (0..max).
int sdr_cfo_sniff(int32_t xtal_ppb, sentinel_cfo_t *out, int max);

#ifdef __cplusplus
}
#endif
