// pcap_capture.h — Mutex-guarded ESP-IDF owner of the rolling PCAPng ring.
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void   pcap_capture_init(void);
void   pcap_capture_push(const uint8_t *frame, uint16_t len);
size_t pcap_capture_export(uint8_t *out, size_t max);

#ifdef __cplusplus
}
#endif
