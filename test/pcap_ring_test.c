#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "pcap_ring.h"

static uint32_t rd32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

int main(void)
{
    pcap_ring_t r;
    pcap_ring_init(&r);

    uint8_t f1[26] = { 0xC0, 0x00, 0x00, 0x00 }; // fake deauth
    uint8_t f2[40] = { 0x80, 0x00, 0x00, 0x00 }; // fake beacon
    pcap_ring_push(&r, f1, sizeof(f1), 1000);
    pcap_ring_push(&r, f2, sizeof(f2), 2000);

    uint8_t out[512];
    size_t n = pcap_ring_export(&r, out, sizeof(out));
    assert(n > 48);
    // SHB magic
    assert(rd32(out) == 0x0A0D0D0Au);
    assert(rd32(out + 8) == 0x1A2B3C4Du);
    // IDB magic + LINKTYPE_IEEE802_11 (105)
    assert(rd32(out + 28) == 0x00000001u);
    assert((uint16_t)(out[36] | (out[37] << 8)) == 105u);
    // First EPB magic
    assert(rd32(out + 48) == 0x00000006u);

    // Overflow wraparound keeps valid export
    for (int i = 0; i < 80; i++) {
        pcap_ring_push(&r, f2, sizeof(f2), (uint32_t)(3000 + i * 100));
    }
    uint8_t big[16384];
    size_t bn = pcap_ring_export(&r, big, sizeof(big));
    assert(bn > 48 && bn < sizeof(big));
    assert(rd32(big) == 0x0A0D0D0Au);

    printf("OK\n");
    return 0;
}
