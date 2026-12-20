// pcap_ring.h — Pure-C rolling PCAPng ring buffer for 802.11 management frames.
//
// Zero FreeRTOS / esp_* dependencies so it compiles and tests on the host.
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PCAP_RING_CAP      8192u
#define PCAP_RING_MAX_PKT  256u

typedef struct {
    uint8_t  buf[PCAP_RING_CAP];
    size_t   head;   // next write offset
    size_t   used;   // bytes currently valid (<= PCAP_RING_CAP)
    uint32_t count;  // packets pushed total
} pcap_ring_t;

void pcap_ring_init(pcap_ring_t *r);

// Push one raw IEEE 802.11 frame (capped at PCAP_RING_MAX_PKT). Oldest packets
// are evicted when full.
void pcap_ring_push(pcap_ring_t *r, const uint8_t *frame, uint16_t len, uint32_t ts_ms);

// Export the ring as a valid PCAPng byte stream (SHB + IDB(LINKTYPE_IEEE802_11=105) + EPBs).
// Returns total bytes written into out (0 on error or if out is too small for headers).
size_t pcap_ring_export(const pcap_ring_t *r, uint8_t *out, size_t max);

#ifdef __cplusplus
}
#endif
