// pcap_ring.c — Pure-C rolling PCAPng ring buffer for 802.11 management frames.

#include "pcap_ring.h"

#include <string.h>

typedef struct {
    uint32_t ts_ms;
    uint16_t len;
} __attribute__((packed)) pkt_hdr_t;

static void write_u16_le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void write_u32_le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static void ring_write_bytes(pcap_ring_t *r, const uint8_t *src, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        r->buf[r->head] = src[i];
        r->head = (r->head + 1u) % PCAP_RING_CAP;
    }
    r->used += n;
}

static void ring_read_bytes(const pcap_ring_t *r, size_t pos, uint8_t *dst, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        dst[i] = r->buf[(pos + i) % PCAP_RING_CAP];
    }
}

void pcap_ring_init(pcap_ring_t *r)
{
    if (!r) return;
    memset(r, 0, sizeof(*r));
}

void pcap_ring_push(pcap_ring_t *r, const uint8_t *frame, uint16_t len, uint32_t ts_ms)
{
    if (!r || !frame || len == 0) return;
    if (len > PCAP_RING_MAX_PKT) len = PCAP_RING_MAX_PKT;

    size_t need = sizeof(pkt_hdr_t) + len;
    if (need > PCAP_RING_CAP) return;

    // Evict oldest complete packets until enough room exists.
    while (PCAP_RING_CAP - r->used < need && r->used >= sizeof(pkt_hdr_t)) {
        size_t tail = (r->head + PCAP_RING_CAP - r->used) % PCAP_RING_CAP;
        pkt_hdr_t old;
        ring_read_bytes(r, tail, (uint8_t *)&old, sizeof(old));
        size_t drop = sizeof(pkt_hdr_t) + old.len;
        if (drop > r->used) { r->used = 0; break; }
        r->used -= drop;
    }

    pkt_hdr_t h = { .ts_ms = ts_ms, .len = len };
    ring_write_bytes(r, (const uint8_t *)&h, sizeof(h));
    ring_write_bytes(r, frame, len);
    r->count++;
}

size_t pcap_ring_export(const pcap_ring_t *r, uint8_t *out, size_t max)
{
    if (!r || !out) return 0;
    // SHB (28 bytes) + IDB (20 bytes) = 48 bytes minimum
    if (max < 48) return 0;

    size_t off = 0;

    // Section Header Block (SHB) — 28 bytes
    write_u32_le(out + off + 0,  0x0A0D0D0Au); // Block Type
    write_u32_le(out + off + 4,  28u);         // Block Total Length
    write_u32_le(out + off + 8,  0x1A2B3C4Du); // Byte-Order Magic
    write_u16_le(out + off + 12, 1u);          // Major Version
    write_u16_le(out + off + 14, 0u);          // Minor Version
    write_u32_le(out + off + 16, 0xFFFFFFFFu); // Section Length (unspecified -1)
    write_u32_le(out + off + 20, 0xFFFFFFFFu);
    write_u32_le(out + off + 24, 28u);         // Trailing Block Total Length
    off += 28;

    // Interface Description Block (IDB) — 20 bytes
    write_u32_le(out + off + 0,  0x00000001u); // Block Type
    write_u32_le(out + off + 4,  20u);         // Block Total Length
    write_u16_le(out + off + 8,  105u);        // LinkType: LINKTYPE_IEEE802_11
    write_u16_le(out + off + 10, 0u);          // Reserved
    write_u32_le(out + off + 12, 2048u);       // SnapLen
    write_u32_le(out + off + 16, 20u);         // Trailing Block Total Length
    off += 20;

    // Walk stored packets from oldest to newest and emit Enhanced Packet Blocks (EPB).
    size_t rem = r->used;
    size_t pos = (r->head + PCAP_RING_CAP - r->used) % PCAP_RING_CAP;

    while (rem >= sizeof(pkt_hdr_t)) {
        pkt_hdr_t h;
        ring_read_bytes(r, pos, (uint8_t *)&h, sizeof(h));
        if (sizeof(pkt_hdr_t) + h.len > rem) break;

        size_t padded = (h.len + 3u) & ~3u;
        size_t blk_len = 32u + padded;
        if (off + blk_len > max) break;

        uint64_t ts_us = (uint64_t)h.ts_ms * 1000ULL;
        write_u32_le(out + off + 0,  0x00000006u); // EPB Block Type
        write_u32_le(out + off + 4,  (uint32_t)blk_len);
        write_u32_le(out + off + 8,  0u);          // Interface ID
        write_u32_le(out + off + 12, (uint32_t)(ts_us >> 32));
        write_u32_le(out + off + 16, (uint32_t)(ts_us & 0xFFFFFFFFu));
        write_u32_le(out + off + 20, h.len);       // Captured Packet Length
        write_u32_le(out + off + 24, h.len);       // Original Packet Length
        ring_read_bytes(r, (pos + sizeof(pkt_hdr_t)) % PCAP_RING_CAP, out + off + 28, h.len);
        if (padded > h.len) {
            memset(out + off + 28 + h.len, 0, padded - h.len);
        }
        write_u32_le(out + off + 28 + padded, (uint32_t)blk_len);
        off += blk_len;

        size_t step = sizeof(pkt_hdr_t) + h.len;
        pos = (pos + step) % PCAP_RING_CAP;
        rem -= step;
    }

    return off;
}
